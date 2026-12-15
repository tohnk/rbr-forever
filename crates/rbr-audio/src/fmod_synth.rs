//! Native pure-Rust real-time FMOD Studio `.bank` synthesizer (`rbr-audio`).
//!
//! Evaluates parsed `RIFF/FEV` Studio event graphs (`rbr_formats::fmod_studio::FmodStudioProject`)
//! using decoded FSB5 Vorbis/PCM16 stereo/mono waveforms (`rbr_formats::bnk`) and drives the event
//! & parameter contract recovered from `NgpFmodDaemon.exe`:
//! - Continuous events: `event:/engine_int`, `event:/engine_ext`, `event:/turbo`,
//!   `event:/transmission`, `event:/wind`, `event:/ignition`, and 4× `event:/wheel`
//! - Authored discrete event graphs: `event:/gear_int`, `event:/gear_ext`, `event:/backfire_int`,
//!   `event:/backfire_ext`, `event:/blowoff_int`, `event:/blowoff_ext`, `event:/ignition`
//! - Exact shift-triggered `fluctuation` debounce + linear decay (`0x14000aa00`)
//! - Executable per-track (`GBUS`) -> pre/post-fader sends -> return (`RBUS`) -> master (`MBUS`/`IBUS`)
//!   DSP routing graphs with zero RT allocations after `prepare(sample_rate)`
//! - Finite (`loop_count == 0` / `> 0`) vs infinite (`loop_count < 0`) instrument state machines and
//!   weighted playlist variant selection
//! - Physical telemetry evaluation decoupled from Doppler playback pitch shifting, plus band-limited
//!   downsampling interpolation.
//!
//! Provenance: `ngpfmod_daemon_x64:0x140008200`, `ngpfmod_daemon_x64:0x1400085a0`,
//! `ngpfmod_daemon_x64:0x1400094b0`, `ngpfmod_daemon_x64:0x14000a4f0`,
//! `ngpfmod_daemon_x64:0x14000aa00`, `ngpfmod_daemon_x64:0x14000b310`,
//! `ngpfmod_daemon_x64:0x14000b430`.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::Path;
use std::sync::Arc;

use rbr_formats::bnk::{DecodedFsb5Sample, FmodVorbisCodebookTable, Fsb5Mode};
use rbr_formats::fmod_studio::{
    FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodBusOp, FmodEventGraph,
    FmodEventModulatorBinding, FmodExtraPropCurve, FmodGainPath, FmodGuid, FmodLayerInstrument,
    FmodMap, FmodModulatorKind, FmodPlaylistPlayMode, FmodSamplePropCurve, FmodSendRoute,
    FmodStudioProject, ResolvedFmodBank, topological_sort_returns,
};

use crate::decoder::{AudioClip, blackman_sinc_weight};
use crate::dsp::{StereoBusDspChain, normalize_sample_rate};
use crate::engine_synth::FmodBankSummary;
use crate::mixer::AudioVehicleParams;

const CONTROL_BLOCK_SAMPLES: usize = 16;

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// Continuous and discrete parameter snapshot evaluated by FMOD Studio event graphs.
#[derive(Debug, Clone, Copy, Default)]
pub struct FmodEvalParams {
    pub rpms: f32,
    pub throttle: f32,
    pub brake: f32,
    pub fluctuation: f32,
    pub boost: f32,
    pub wheel_speed_kmh: f32,
    pub car_speed_kmh: f32,
    pub gear: f32,
    pub distance_m: f32,
    pub cone_angle_deg: f32,
    /// Listener-relative horizontal bearing in degrees (`-90° = hard left`, `0° = center`,
    /// `+90° = hard right`; drives `BEFB 27` 3D `Pan` `matrix_3d` per `NgpFmodDaemon.exe!0x1400094b0`).
    pub azimuth_deg: f32,
    pub state: f32,
    pub exhaustpop: f32,
    pub valve: f32,
    pub startup: f32,
    pub battery: f32,
    pub suspension_damage: f32,
}

impl FmodEvalParams {
    #[inline]
    pub fn get(&self, param_name_lower: &str) -> f32 {
        match param_name_lower {
            "rpms" | "rpm" => self.rpms,
            "throttle" => self.throttle,
            "brake" => self.brake,
            "fluctuation" => self.fluctuation,
            "boost" => self.boost,
            "wheel_speed" => self.wheel_speed_kmh,
            // `NgpFmodDaemon.exe!0x140011e20..0x140011ea8` (`A3-O4-3`): daemon updates strictly
            // `"car_speed"` (never `"speed"`, leaving `"Speed"` dead at 0.0 in retail banks).
            "car_speed" => self.car_speed_kmh,
            "gear" => self.gear,
            "distance" => self.distance_m,
            "event cone angle" => self.cone_angle_deg,
            "azimuth" => self.azimuth_deg,
            "state" => self.state,
            "exhaustpop" => self.exhaustpop,
            "valve" => self.valve,
            "startup" => self.startup,
            "battery" => self.battery,
            "suspension_damage" => self.suspension_damage,
            _ => 0.0,
        }
    }
}

/// Decoded, loop-ready stereo/mono PCM buffer for one FSB5 sample.
#[derive(Debug, Clone)]
pub struct FmodPcmLoop {
    pub sample_rate: f32,
    pub samples: Vec<f32>,
    /// Native stereo `[left, right]` frames when source had `>= 2` channels.
    pub stereo: Option<Vec<[f32; 2]>>,
    pub loop_start: f64,
    pub loop_end: f64,
    pub fade_len: f64,
    /// `true` when FSB5 metadata carried explicit `loop_points` (`RA2-2`).
    pub has_explicit_loop_points: bool,
}

impl FmodPcmLoop {
    #[must_use]
    pub fn from_decoded(dec: DecodedFsb5Sample) -> Option<Self> {
        if dec.samples.len() < 16 || dec.sample_rate == 0 {
            return None;
        }
        let samples: Vec<f32> = dec
            .samples
            .into_iter()
            .map(|s| if s.is_finite() { s.clamp(-1.0, 1.0) } else { 0.0 })
            .collect();
        let stereo = dec.stereo_samples.map(|st| {
            st.into_iter()
                .map(|[l, r]| {
                    [
                        if l.is_finite() { l.clamp(-1.0, 1.0) } else { 0.0 },
                        if r.is_finite() { r.clamp(-1.0, 1.0) } else { 0.0 },
                    ]
                })
                .collect::<Vec<[f32; 2]>>()
        });
        let n = samples.len();
        let max_pos = (n - 1) as f64;
        let (l0, l1, has_explicit_loop_points) = match dec.loop_points {
            Some((s, e)) if e > s + 16 && (e as usize) < n => (f64::from(s), f64::from(e), true),
            _ => {
                if n >= 64 {
                    ((n as f64) * 0.08, (n as f64) * 0.92, false)
                } else {
                    (0.0, max_pos.max(1.0), false)
                }
            }
        };
        let span = (l1 - l0).max(1.0);
        let fade_len = (span * 0.12).min(l0).clamp(0.0, 1024.0);
        Some(Self {
            sample_rate: (dec.sample_rate as f32).clamp(8_000.0, 192_000.0),
            samples,
            stereo,
            loop_start: l0.clamp(0.0, max_pos),
            loop_end: l1.clamp(1.0, max_pos.max(1.0)),
            fade_len,
            has_explicit_loop_points,
        })
    }

    /// Returns effective `(loop_start, loop_end)` bounds (`RA2-2`): multi-variant looping `MUIT`
    /// playlists whose FSB5 sample lacks explicit `loop_points` play the full uncropped clip
    /// `0..samples.len()-1` rather than cropping ±8%.
    #[inline]
    pub(crate) fn effective_loop_bounds(&self, is_multi_variant: bool) -> (f64, f64) {
        if is_multi_variant && !self.has_explicit_loop_points {
            (0.0, (self.samples.len().saturating_sub(1) as f64).max(1.0))
        } else {
            (self.loop_start, self.loop_end)
        }
    }

    /// Creates a synthetic `FmodPcmLoop` directly from mono PCM samples (for unit/invariant tests).
    #[must_use]
    pub fn from_mono(sample_rate: u32, samples: Vec<f32>) -> Option<Self> {
        Self::from_decoded(DecodedFsb5Sample {
            name: "synthetic".to_string(),
            sample_rate,
            source_channels: 1,
            loop_points: None,
            samples,
            stereo_samples: None,
        })
    }

    #[inline]
    fn frame_at(&self, idx: usize) -> (f32, f32) {
        if let Some(st) = &self.stereo {
            let [l, r] = st[idx.min(st.len() - 1)];
            (l, r)
        } else {
            let s = self.samples[idx.min(self.samples.len() - 1)];
            (s, s)
        }
    }

    #[inline]
    fn sample_linear_stereo(&self, pos: f64) -> (f32, f32) {
        let max_idx = self.samples.len() - 1;
        let p = pos.clamp(0.0, max_idx as f64);
        let i0 = p.floor() as usize;
        let i1 = (i0 + 1).min(max_idx);
        let frac = (p - i0 as f64) as f32;
        let (l0, r0) = self.frame_at(i0);
        let (l1, r1) = self.frame_at(i1);
        (l0 + (l1 - l0) * frac, r0 + (r1 - r0) * frac)
    }

    /// Band-limited stereo interpolation: uses linear interpolation when `inc <= 1.05` and a
    /// scale-adaptive Blackman-windowed sinc anti-aliasing filter when downsampling (`inc > 1.05`).
    #[inline]
    fn sample_stereo(&self, pos: f64, inc: f64) -> (f32, f32) {
        if inc <= 1.05 {
            return self.sample_linear_stereo(pos);
        }
        let cutoff = 0.40 / inc;
        let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
        let half_w = half_taps as f64;
        let base = pos.floor() as isize;
        let max_i = (self.samples.len() - 1) as isize;
        let mut acc_l = 0.0f64;
        let mut acc_r = 0.0f64;
        let mut wsum = 0.0f64;
        for k in -half_taps..=half_taps {
            let si = (base + k).clamp(0, max_i) as usize;
            let d = pos - (base + k) as f64;
            let w = blackman_sinc_weight(d, cutoff, half_w);
            let (l, r) = self.frame_at(si);
            acc_l += f64::from(l) * w;
            acc_r += f64::from(r) * w;
            wsum += w;
        }
        if wsum.abs() > 1e-12 {
            ((acc_l / wsum) as f32, (acc_r / wsum) as f32)
        } else {
            self.sample_linear_stereo(pos)
        }
    }
}

#[derive(Debug, Clone)]
struct FmodPlaylistVariant {
    sample_idx: usize,
    pcm: Arc<FmodPcmLoop>,
    weight: f32,
    volume_db: f32,
    pitch_semitones: f32,
    fade_curves: Vec<CompiledBoundCurve>,
    volume_db_curves: Vec<CompiledBoundCurve>,
    pitch_semitone_curves: Vec<CompiledBoundCurve>,
}

/// Zero-RT-allocation FMOD `PLST` play-mode selector (`0=Sequential, 1=Random, 2=Shuffle`,
/// `fmodstudio.dll!0x1800ab762`, `A3b-O1-8`).
#[inline]
fn pick_playlist_variant(
    play_mode: FmodPlaylistPlayMode,
    variants: &[FmodPlaylistVariant],
    seq_cursor: &mut usize,
    shuffle_used_mask: &mut u64,
    last_picked: &mut Option<usize>,
    draw_01: f32,
) -> usize {
    let n = variants.len();
    if n <= 1 {
        *last_picked = Some(0);
        return 0;
    }
    let draw = sanitize_f32(draw_01, 0.0).clamp(0.0, 0.999_999);
    match play_mode {
        FmodPlaylistPlayMode::Sequential => {
            let idx = *seq_cursor % n;
            *seq_cursor = (idx + 1) % n;
            *last_picked = Some(idx);
            idx
        }
        FmodPlaylistPlayMode::Random => {
            let total: f32 = variants.iter().map(|v| v.weight.max(0.0)).sum();
            if !total.is_finite() || total <= 0.0 {
                *last_picked = Some(0);
                return 0;
            }
            let mut r = draw * total;
            let mut last_pos = 0usize;
            for (i, v) in variants.iter().enumerate() {
                if v.weight <= 0.0 {
                    continue;
                }
                last_pos = i;
                r -= v.weight;
                if r <= 0.0 {
                    *last_picked = Some(i);
                    return i;
                }
            }
            *last_picked = Some(last_pos);
            last_pos
        }
        FmodPlaylistPlayMode::Shuffle => {
            if n <= 64 {
                let mut pos_mask = 0u64;
                for (i, v) in variants.iter().enumerate() {
                    if v.weight > 0.0 {
                        pos_mask |= 1u64 << i;
                    }
                }
                // Exact `fmodstudio.dll!0x1800f1f43..0x1800f21be` (`R1-A3b-3`): all-zero playlists
                // always return index `0` in both Random and Shuffle.
                if pos_mask == 0 {
                    *last_picked = Some(0);
                    return 0;
                }
                let full_mask = pos_mask;
                if (*shuffle_used_mask & full_mask) == full_mask {
                    *shuffle_used_mask = 0;
                }
                // Avoid immediate repeat across bag refill when >= 2 positive-weight variants exist.
                let mut avail_mask = full_mask & !*shuffle_used_mask;
                if *shuffle_used_mask == 0
                    && let Some(prev) = *last_picked
                    && prev < n
                {
                    let without_prev = avail_mask & !(1u64 << prev);
                    if without_prev != 0 {
                        avail_mask = without_prev;
                    }
                }
                let mut total = 0.0f32;
                for (i, v) in variants.iter().enumerate() {
                    if (avail_mask & (1u64 << i)) != 0 {
                        total += v.weight.max(0.0);
                    }
                }
                let chosen = if total.is_finite() && total > 0.0 {
                    let mut r = draw * total;
                    let mut picked = avail_mask.trailing_zeros() as usize;
                    for (i, v) in variants.iter().enumerate() {
                        if (avail_mask & (1u64 << i)) != 0 && v.weight > 0.0 {
                            picked = i;
                            r -= v.weight;
                            if r <= 0.0 {
                                break;
                            }
                        }
                    }
                    picked
                } else {
                    avail_mask.trailing_zeros() as usize
                };
                *shuffle_used_mask |= 1u64 << chosen;
                if (*shuffle_used_mask & full_mask) == full_mask {
                    *shuffle_used_mask = 0;
                }
                *last_picked = Some(chosen);
                chosen
            } else {
                // > 64 entries fallback (`R1-A3b-3`): weighted draw avoiding immediate repeat and
                // 0-weight entries; if `prev` is the sole positive-weight variant, fall back to it
                // rather than returning zero-weight index `0`.
                let prev = *last_picked;
                let total: f32 = variants
                    .iter()
                    .enumerate()
                    .filter(|(i, v)| Some(*i) != prev && v.weight > 0.0)
                    .map(|(_, v)| v.weight)
                    .sum();
                let picked = if total.is_finite() && total > 0.0 {
                    let mut r = draw * total;
                    let mut out = 0usize;
                    for (i, v) in variants.iter().enumerate() {
                        if Some(i) == prev || v.weight <= 0.0 {
                            continue;
                        }
                        out = i;
                        r -= v.weight;
                        if r <= 0.0 {
                            break;
                        }
                    }
                    out
                } else if let Some(p_idx) = prev
                    && variants.get(p_idx).is_some_and(|v| v.weight > 0.0)
                {
                    p_idx
                } else {
                    variants.iter().position(|v| v.weight > 0.0).unwrap_or(0)
                };
                *last_picked = Some(picked);
                picked
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FinitePlaybackState {
    /// Gate is closed; ready to start from sample 0 on next gate opening.
    Armed,
    /// Currently playing finite repeats (`remaining_plays >= 1`).
    Playing { remaining_plays: u32 },
    /// Finished all repeats while gate remains open; outputs silence until gate closes.
    Exhausted,
}

#[inline]
fn xorshift32(state: &mut u32) -> f32 {
    let mut x = *state;
    if x == 0 {
        x = 0x9E37_79B9;
    }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    (x as f32) / (u32::MAX as f32 + 1.0)
}

/// One active instrument layer inside an FMOD Studio continuous event.
#[derive(Debug, Clone)]
struct FmodVoiceLayer {
    instrument_index: usize,
    /// `true` for `MUIT` playlist instruments regardless of playlist length (`A3b-O4-2`,
    /// `fmodstudio.dll!0x1800f5b40..0x1800f5f4d`): plays uncropped `[0..n-1]` without cosine crossfade.
    is_playlist: bool,
    variants: Vec<FmodPlaylistVariant>,
    play_mode: FmodPlaylistPlayMode,
    seq_cursor: usize,
    shuffle_used_mask: u64,
    last_picked: Option<usize>,
    initial_variant: usize,
    active_variant: usize,
    range_gates: Vec<(String, f32, f32)>,
    loop_count: i32,
    /// FMOD Studio `INST+33` trigger probability percentage (`0.0..=100.0`, default `100.0`).
    probability_pct: f32,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    autopitch_param: Option<String>,
    autopitch_root: f32,
    fade_curves: Vec<CompiledBoundCurve>,
    volume_db_curves: Vec<CompiledBoundCurve>,
    gain_paths: Vec<CompiledGainPath>,
    output_track: Option<usize>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<CompiledBoundCurve>,
    // Real-time playback state
    initial_phase_frac: f64,
    phase: f64,
    finite_state: FinitePlaybackState,
    prev_gate_open: bool,
    prob_passed: bool,
    initial_rng: u32,
    rng: u32,
    last_eval_params: FmodEvalParams,
    mod_parent_rand_vol_db: f32,
    mod_parent_rand_pitch_st: f32,
    mod_rand_vol_db: f32,
    mod_rand_pitch_st: f32,
    smooth_gain: f32,
    target_gain: f32,
    smooth_pitch: f32,
    target_pitch: f32,
}

impl FmodVoiceLayer {
    fn from_instrument(
        inst: &FmodLayerInstrument,
        play_mode: FmodPlaylistPlayMode,
        sample_curves: &[FmodSamplePropCurve],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        track_index: &HashMap<FmodGuid, usize>,
        layer_idx: usize,
    ) -> Option<Self> {
        let mut variants = Vec::with_capacity(inst.samples.len());
        for (sample_idx, sref) in inst.samples.iter().enumerate() {
            if let Some(pcm) = pool.get(&(sref.snd_index, sref.sample_index)) {
                let mut v_fade = Vec::new();
                let mut v_vol = Vec::new();
                let mut v_pitch = Vec::new();
                for sc in sample_curves {
                    if sc.instrument_index == layer_idx && sc.sample_index == sample_idx {
                        let compiled = CompiledBoundCurve::from_bound(sc.curve.clone());
                        match sc.property_id {
                            0 => v_vol.push(compiled),
                            1 => v_pitch.push(compiled),
                            4 => v_fade.push(compiled),
                            _ => {}
                        }
                    }
                }
                variants.push(FmodPlaylistVariant {
                    sample_idx,
                    pcm: Arc::clone(pcm),
                    weight: sanitize_f32(sref.weight, 1.0).max(0.0),
                    volume_db: sanitize_f32(sref.volume_db, 0.0),
                    // `A3b-O7-3` (`fmodstudio.dll!0x180017c93`): suppress static pitch when automated.
                    pitch_semitones: if v_pitch.is_empty() {
                        sanitize_f32(sref.pitch_semitones, 0.0)
                    } else {
                        0.0
                    },
                    fade_curves: v_fade,
                    volume_db_curves: v_vol,
                    pitch_semitone_curves: v_pitch,
                });
            }
        }
        if variants.is_empty() {
            return None;
        }
        // Start with highest-weight variant as initial default for infinite loops; finite & playlists
        // select weighted variants on trigger/repeat.
        let initial_variant = variants
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.weight.total_cmp(&b.weight))
            .map_or(0, |(i, _)| i);

        let is_playlist = inst.is_playlist || variants.len() > 1;
        let initial_phase_frac = (layer_idx as f64 * 0.371) % 1.0;
        let phase = if inst.loop_count < 0 {
            let pcm = &variants[initial_variant].pcm;
            if is_playlist && !pcm.has_explicit_loop_points {
                0.0
            } else {
                let (l0, l1) = pcm.effective_loop_bounds(is_playlist);
                let span = (l1 - l0).max(1.0);
                l0 + initial_phase_frac * span
            }
        } else {
            0.0
        };

        let output_track = if !inst.output_bus.is_zero() {
            track_index.get(&inst.output_bus).copied()
        } else {
            None
        };
        let initial_rng = 0x51A7_9E31u32.wrapping_add((layer_idx as u32).wrapping_mul(0x9E37_79B1));

        Some(Self {
            instrument_index: layer_idx,
            is_playlist,
            variants,
            play_mode,
            seq_cursor: 0,
            shuffle_used_mask: 0,
            last_picked: None,
            initial_variant,
            active_variant: initial_variant,
            range_gates: inst.range_gates.clone(),
            loop_count: inst.loop_count,
            probability_pct: sanitize_f32(inst.probability_pct, 100.0).clamp(0.0, 100.0),
            base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
            base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
            autopitch_param: inst.autopitch_param.clone(),
            autopitch_root: sanitize_f32(inst.autopitch_root, 0.0),
            fade_curves: inst
                .fade_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect(),
            volume_db_curves: inst
                .volume_db_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect(),
            gain_paths: inst
                .gain_paths
                .iter()
                .map(CompiledGainPath::from_path)
                .collect(),
            output_track,
            has_authored_routing: inst.has_authored_routing,
            pitch_semitone_curves: inst
                .pitch_semitone_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect(),
            initial_phase_frac,
            phase,
            finite_state: FinitePlaybackState::Armed,
            prev_gate_open: false,
            prob_passed: true,
            initial_rng,
            rng: initial_rng,
            last_eval_params: FmodEvalParams::default(),
            mod_parent_rand_vol_db: 0.0,
            mod_parent_rand_pitch_st: 0.0,
            mod_rand_vol_db: 0.0,
            mod_rand_pitch_st: 0.0,
            smooth_gain: 0.0,
            target_gain: 0.0,
            smooth_pitch: 1.0,
            target_pitch: 1.0,
        })
    }

    #[inline]
    fn active_sample_idx(&self) -> usize {
        self.variants[self.active_variant].sample_idx
    }

    fn reset(&mut self) {
        self.active_variant = self.initial_variant;
        self.seq_cursor = 0;
        self.shuffle_used_mask = 0;
        self.last_picked = None;
        self.rng = self.initial_rng;
        self.last_eval_params = FmodEvalParams::default();
        self.mod_parent_rand_vol_db = 0.0;
        self.mod_parent_rand_pitch_st = 0.0;
        self.mod_rand_vol_db = 0.0;
        self.mod_rand_pitch_st = 0.0;
        self.finite_state = FinitePlaybackState::Armed;
        self.prev_gate_open = false;
        self.prob_passed = true;
        self.smooth_gain = 0.0;
        self.target_gain = 0.0;
        self.smooth_pitch = 1.0;
        self.target_pitch = 1.0;
        if self.loop_count < 0 {
            let is_playlist = self.is_playlist;
            let pcm = &self.variants[self.active_variant].pcm;
            if is_playlist && !pcm.has_explicit_loop_points {
                self.phase = 0.0;
            } else {
                let (l0, l1) = pcm.effective_loop_bounds(is_playlist);
                let span = (l1 - l0).max(1.0);
                self.phase = l0 + self.initial_phase_frac * span;
            }
        } else {
            self.phase = 0.0;
        }
    }

    fn pick_weighted_variant(&mut self) -> usize {
        let draw = xorshift32(&mut self.rng);
        pick_playlist_variant(
            self.play_mode,
            &self.variants,
            &mut self.seq_cursor,
            &mut self.shuffle_used_mask,
            &mut self.last_picked,
            draw,
        )
    }

    fn recompute_variant_targets(&mut self, p: &FmodEvalParams, snap: bool) {
        let variant = &self.variants[self.active_variant];

        // 2. Fade curves (`PROP pid == 4`, linear 0..1 multiplied, including child sample curves).
        let mut fade_gain = 1.0f32;
        for fc in self.fade_curves.iter().chain(&variant.fade_curves) {
            let fv = sanitize_f32(fc.eval(p.get(fc.param_name())), 0.0).clamp(0.0, 1.0);
            fade_gain *= fv;
            if fade_gain <= 1e-5 {
                self.target_gain = 0.0;
                if snap {
                    self.smooth_gain = 0.0;
                }
                return;
            }
        }

        // 3. Instrument + child sample + event master volume curves (`PROP pid == 0`) + randomizer dB.
        let mut common_db = self.base_volume_db + variant.volume_db + self.mod_rand_vol_db;
        for vc in self.volume_db_curves.iter().chain(&variant.volume_db_curves) {
            let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
            if db <= -79.5 {
                self.target_gain = 0.0;
                if snap {
                    self.smooth_gain = 0.0;
                }
                return;
            }
            common_db += db;
        }
        if common_db <= -79.5 {
            self.target_gain = 0.0;
            if snap {
                self.smooth_gain = 0.0;
            }
            return;
        }

        // 4. Routing gain:
        //    - If routed into an executable `GBUS` track bus, track fader & sends run in the bus graph!
        //    - Else if `has_authored_routing` (track missing/muted), evaluate compiled `gain_paths`
        //      and return `0.0` silence when empty (NEVER unity!).
        //    - Else direct route to master (`1.0`).
        let route_linear = if self.output_track.is_some() {
            1.0
        } else if self.gain_paths.is_empty() {
            if self.has_authored_routing { 0.0 } else { 1.0 }
        } else {
            let mut sum = 0.0f32;
            for path in &self.gain_paths {
                let mut path_db = path.base_volume_db;
                let mut muted = path_db <= -79.5;
                if !muted {
                    for vc in &path.volume_db_curves {
                        let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
                        if db <= -79.5 {
                            muted = true;
                            break;
                        }
                        path_db += db;
                    }
                }
                if !muted && path_db > -79.5 {
                    sum += db_to_linear(path_db.clamp(-80.0, 15.0));
                }
            }
            sum
        };
        if route_linear <= 1e-5 {
            self.target_gain = 0.0;
            if snap {
                self.smooth_gain = 0.0;
            }
            return;
        }
        let lin = db_to_linear(common_db.clamp(-80.0, 15.0)) * route_linear.min(4.0) * fade_gain;
        self.target_gain = if lin.is_finite() { lin } else { 0.0 };

        // 5. Autopitch + static/automated semitone pitch (evaluated from PHYSICAL telemetry).
        let ap_ratio = if let Some(ref ap_param) = self.autopitch_param
            && self.autopitch_root > 1e-3
        {
            (sanitize_f32(p.get(ap_param), self.autopitch_root) / self.autopitch_root)
                .clamp(0.15, 3.5)
        } else {
            1.0
        };
        let mut semitones =
            self.base_pitch_semitones + variant.pitch_semitones + self.mod_rand_pitch_st;
        for pc in self
            .pitch_semitone_curves
            .iter()
            .chain(&variant.pitch_semitone_curves)
        {
            semitones += sanitize_f32(pc.eval(p.get(pc.param_name())), 0.0);
        }
        let ratio = ap_ratio * 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0);
        self.target_pitch = if ratio.is_finite() {
            ratio.clamp(0.15, 4.0)
        } else {
            1.0
        };
        if snap {
            self.smooth_gain = self.target_gain;
            self.smooth_pitch = self.target_pitch;
        }
    }

    fn update_targets(&mut self, p: &FmodEvalParams, modulators: &mut EventModulatorRuntime) {
        self.last_eval_params = *p;
        // 1. Parameter-sheet range gates (`PMLB` `[start, end]`).
        let mut gate_open = true;
        for (pname, start, end) in &self.range_gates {
            let v = p.get(pname);
            if !v.is_finite() || v < *start - 1e-4 || v > *end + 1e-4 {
                gate_open = false;
                break;
            }
        }

        if !gate_open {
            let was_open = self.prev_gate_open;
            let was_prob_passed = self.prob_passed;
            self.prev_gate_open = false;
            self.prob_passed = false;
            // Exact `fmodstudio.dll!0x180013f40..0x180014115` (`A3b-O1-3`, `REG-A3b-2-R2`): when a
            // volume AHDSR with `release_time_ms > 0` is active on an actually-triggered layer
            // (`was_open && was_prob_passed`), enter the AHDSR release ramp instead of resetting
            // immediately. Never trigger a release tail for a layer that failed trigger probability!
            let in_ahdsr_release = if was_open && was_prob_passed {
                modulators.trigger_layer_ahdsr_release(
                    self.instrument_index,
                    self.active_sample_idx(),
                )
            } else if was_open {
                false
            } else {
                modulators.has_active_layer_release(
                    self.instrument_index,
                    self.active_sample_idx(),
                )
            };
            if !in_ahdsr_release {
                self.mod_parent_rand_vol_db = 0.0;
                self.mod_parent_rand_pitch_st = 0.0;
                self.mod_rand_vol_db = 0.0;
                self.mod_rand_pitch_st = 0.0;
                self.target_gain = 0.0;
                modulators.reset_layer_ahdsrs(self.instrument_index);
                if self.loop_count >= 0 {
                    // Re-arm finite instrument whenever gate closes so next open fires one fresh attack.
                    self.finite_state = FinitePlaybackState::Armed;
                    self.phase = 0.0;
                }
            } else {
                // `REG-A3b-2`: keep updating live distance/cone/volume/autopitch curves during
                // AHDSR release tail instead of freezing targets at the gate-close block.
                self.recompute_variant_targets(p, false);
            }
            return;
        }

        // Rising gate edge: evaluate per-instrument `WAIT PROP pid=8/11` curves + `MODB`
        // Randomizers (`pid=0/1/11`, including child `WAIT` inside `MUIT`, `A3-R1-2`, `A1-R1-2`)
        // and roll trigger probability once per gate entry (zero RT allocs).
        let mut start_offset_pct = 0.0f32;
        let rising_edge = !self.prev_gate_open;
        if rising_edge {
            self.prev_gate_open = true;
            modulators.reset_layer_ahdsrs(self.instrument_index);
            // `REG-A3b-2`: always re-arm finite instruments on a fresh rising gate edge
            // (including re-triggers during or right after an AHDSR release tail).
            if self.loop_count >= 0 {
                self.finite_state = FinitePlaybackState::Armed;
                self.phase = 0.0;
            }
            // `REG-A3b-4`: select initial playlist variant on rising edge for both finite and
            // looping multi-variant playlists (`Sequential`/`Shuffle`/`Random`).
            if self.loop_count >= 0 || self.variants.len() > 1 {
                self.active_variant = self.pick_weighted_variant();
            }
            let sample_idx = self.active_sample_idx();
            let (eff_prob_pct, parent_vol_db, parent_pitch_st, child_vol_db, child_pitch_st, so_pct) =
                modulators.sample_layer_trigger_split(
                    self.instrument_index,
                    sample_idx,
                    p,
                    self.probability_pct,
                );
            if eff_prob_pct < 99.999 {
                let draw_pct = xorshift32(&mut self.rng) * 100.0;
                self.prob_passed = draw_pct < eff_prob_pct;
            } else {
                self.prob_passed = true;
            }
            if !self.prob_passed {
                self.mod_parent_rand_vol_db = 0.0;
                self.mod_parent_rand_pitch_st = 0.0;
                self.mod_rand_vol_db = 0.0;
                self.mod_rand_pitch_st = 0.0;
                self.target_gain = 0.0;
                if self.loop_count >= 0 {
                    self.finite_state = FinitePlaybackState::Exhausted;
                }
                return;
            }
            self.mod_parent_rand_vol_db = parent_vol_db;
            self.mod_parent_rand_pitch_st = parent_pitch_st;
            self.mod_rand_vol_db = clamp_mod_vol_db(parent_vol_db + child_vol_db);
            self.mod_rand_pitch_st = (parent_pitch_st + child_pitch_st).clamp(-24.0, 24.0);
            start_offset_pct = so_pct;
        } else if !self.prob_passed {
            self.target_gain = 0.0;
            return;
        }

        // Finite instrument trigger/exhaustion state machine (`loop_count == 0` one-shot, `> 0` repeats).
        let mut snap = false;
        if self.loop_count >= 0 {
            match self.finite_state {
                FinitePlaybackState::Armed => {
                    if !rising_edge {
                        self.active_variant = self.pick_weighted_variant();
                    }
                    let pcm_len = self.variants[self.active_variant].pcm.samples.len();
                    self.phase = if start_offset_pct > 1e-3 && pcm_len > 0 {
                        (f64::from(start_offset_pct) * 0.01 * pcm_len as f64)
                            .clamp(0.0, pcm_len.saturating_sub(1) as f64)
                    } else {
                        0.0
                    };
                    // Exact `fmodstudio.dll!0x1800f762a..0x1800f76aa`, `0x1800f5e76..0x1800f5e85`
                    // (`A3b-O6-1`): `loop_count >= 0` is the repeat count AFTER Play #1
                    // (`0` -> 1 play, `1` -> 2 plays, `2` -> 3 plays).
                    let total_plays = (self.loop_count as u32).saturating_add(1);
                    self.finite_state = FinitePlaybackState::Playing {
                        remaining_plays: total_plays,
                    };
                    snap = true;
                }
                FinitePlaybackState::Playing { .. } => {
                    snap = self.phase == 0.0;
                }
                FinitePlaybackState::Exhausted => {
                    self.target_gain = 0.0;
                    return;
                }
            }
        } else if rising_edge && (start_offset_pct > 1e-3 || self.is_playlist) {
            let is_playlist = self.is_playlist;
            let pcm = &self.variants[self.active_variant].pcm;
            let (l0, l1) = pcm.effective_loop_bounds(is_playlist);
            let span = (l1 - l0).max(1.0);
            self.phase = if start_offset_pct > 1e-3 {
                l0 + (f64::from(start_offset_pct) * 0.01).clamp(0.0, 0.99) * span
            } else {
                l0
            };
        }
        self.recompute_variant_targets(p, snap);
    }

    /// Applies FMOD Studio `PlaylistInstrumentInstance` child-entry re-instantiation
    /// (`fmodstudio.dll!0x1800f8727..0x1800f8875`, `A3b-O3-4` & `A3b-O3-5`): resets child `WAIT`
    /// `AHDSR` modulators on the newly selected variant and re-rolls child `WAIT` `Randomizer`s
    /// (`pid=0/1/11`), returning the child's `start_offset_pct` (`0.0..=99.0`).
    #[inline]
    fn retrigger_child_variant_mods(&mut self, modulators: Option<&mut EventModulatorRuntime>) -> f32 {
        let Some(mods) = modulators else {
            return 0.0;
        };
        let next_si = self.active_sample_idx();
        mods.reset_variant_child_ahdsrs(self.instrument_index, next_si);
        let (child_vol_db, child_pitch_st, child_so_pct) =
            mods.sample_variant_child_randomizers(self.instrument_index, next_si);
        self.mod_rand_vol_db = clamp_mod_vol_db(self.mod_parent_rand_vol_db + child_vol_db);
        self.mod_rand_pitch_st =
            (self.mod_parent_rand_pitch_st + child_pitch_st).clamp(-24.0, 24.0);
        child_so_pct
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn next_stereo_sample_with_mods(
        &mut self,
        out_sample_rate: f32,
        alpha: f32,
        doppler_pitch: f32,
        l_mod_gain: f32,
        l_mod_pitch: f32,
        gate_active: bool,
        mut modulators: Option<&mut EventModulatorRuntime>,
    ) -> (f32, f32) {
        self.smooth_gain += (self.target_gain - self.smooth_gain) * alpha;
        self.smooth_pitch += (self.target_pitch - self.smooth_pitch) * alpha;
        if !self.smooth_gain.is_finite() {
            self.smooth_gain = 0.0;
        }
        if !self.smooth_pitch.is_finite() {
            self.smooth_pitch = 1.0;
        }
        let mut cur_mod_gain = l_mod_gain;
        let mut cur_mod_pitch = l_mod_pitch;

        if self.loop_count >= 0 {
            let FinitePlaybackState::Playing { mut remaining_plays } = self.finite_state else {
                return (0.0, 0.0);
            };
            let len = self.variants[self.active_variant].pcm.samples.len() as f64;
            if self.phase >= len {
                if remaining_plays > 1 {
                    remaining_plays -= 1;
                    self.finite_state = FinitePlaybackState::Playing { remaining_plays };
                    self.active_variant = self.pick_weighted_variant();
                    let child_so_pct = self.retrigger_child_variant_mods(modulators.as_deref_mut());
                    let next_len = self.variants[self.active_variant].pcm.samples.len();
                    self.phase = if child_so_pct > 1e-3 && next_len > 0 {
                        (f64::from(child_so_pct) * 0.01 * next_len as f64)
                            .clamp(0.0, next_len.saturating_sub(1) as f64)
                    } else {
                        (self.phase - len).max(0.0)
                    };
                    if gate_active || self.target_gain > 1e-5 {
                        let eval_p = self.last_eval_params;
                        self.recompute_variant_targets(&eval_p, true);
                    }
                    if let Some(mods) = modulators.as_deref_mut() {
                        let next_si = self.active_sample_idx();
                        (cur_mod_gain, cur_mod_pitch) = mods.step_post_wrap_child_mod(
                            self.instrument_index,
                            next_si,
                            gate_active,
                            out_sample_rate,
                        );
                    }
                } else {
                    self.finite_state = FinitePlaybackState::Exhausted;
                    self.target_gain = 0.0;
                    self.smooth_gain = 0.0;
                    return (0.0, 0.0);
                }
            }
            let pcm = &self.variants[self.active_variant].pcm;
            let inc = f64::from(
                self.smooth_pitch
                    * doppler_pitch
                    * cur_mod_pitch
                    * (pcm.sample_rate / out_sample_rate),
            );
            if !inc.is_finite() || inc <= 0.0 {
                self.finite_state = FinitePlaybackState::Exhausted;
                return (0.0, 0.0);
            }
            let (l, r) = pcm.sample_stereo(self.phase, inc);
            let out = (
                l * self.smooth_gain * cur_mod_gain,
                r * self.smooth_gain * cur_mod_gain,
            );
            self.phase += inc;
            if self.phase >= pcm.samples.len() as f64 {
                if remaining_plays > 1 {
                    self.finite_state = FinitePlaybackState::Playing {
                        remaining_plays: remaining_plays - 1,
                    };
                    self.active_variant = self.pick_weighted_variant();
                    let child_so_pct = self.retrigger_child_variant_mods(modulators.as_deref_mut());
                    let next_len = self.variants[self.active_variant].pcm.samples.len();
                    self.phase = if child_so_pct > 1e-3 && next_len > 0 {
                        (f64::from(child_so_pct) * 0.01 * next_len as f64)
                            .clamp(0.0, next_len.saturating_sub(1) as f64)
                    } else {
                        0.0
                    };
                    // Immediately apply new repeat variant's authored volume & pitch before sample 0!
                    if gate_active || self.target_gain > 1e-5 {
                        let eval_p = self.last_eval_params;
                        self.recompute_variant_targets(&eval_p, true);
                    }
                } else {
                    self.finite_state = FinitePlaybackState::Exhausted;
                    self.target_gain = 0.0;
                }
            }
            return out;
        }

        if self.smooth_gain < 1e-5 && self.target_gain < 1e-5 {
            return (0.0, 0.0);
        }

        let is_playlist = self.is_playlist;
        let (pcm_sr, loop_start, loop_end) = {
            let pcm = &self.variants[self.active_variant].pcm;
            let (l0, l1) = pcm.effective_loop_bounds(is_playlist);
            (pcm.sample_rate, l0, l1)
        };
        let inc = f64::from(
            self.smooth_pitch
                * doppler_pitch
                * cur_mod_pitch
                * (pcm_sr / out_sample_rate),
        );
        if !inc.is_finite() || inc <= 0.0 {
            return (0.0, 0.0);
        }
        let span = (loop_end - loop_start).max(1.0);
        self.phase += inc;
        if !self.phase.is_finite() {
            self.phase = loop_start;
        }
        if self.phase >= loop_end {
            if is_playlist && (gate_active || self.target_gain > 1e-5) {
                // Looping `MUIT` playlist (`loop_count < 0`, `PLST` len >= 1, `A3b-O4-2`): cycle
                // weighted variant on loop wrap while active or in AHDSR release tail (never revive
                // a closed `target_gain == 0.0` voice during its anti-click fade-out, `R2-A3b-1`),
                // re-instantiate child modulators (`A3b-O3-4` & `A3b-O3-5`), snap newly rolled
                // child gain/pitch immediately (`R1-A3b-4`, matching `fmodstudio.dll!0x18006e970`),
                // and step sample 0 of the newly reset child AHDSR before rendering (`R1-A3b-3`).
                let overflow = (self.phase - loop_end).max(0.0);
                let prev_variant = self.active_variant;
                let prev_rand_vol = self.mod_rand_vol_db;
                let prev_rand_pitch = self.mod_rand_pitch_st;
                self.active_variant = self.pick_weighted_variant();
                let child_so_pct = self.retrigger_child_variant_mods(modulators.as_deref_mut());
                let next_pcm = &self.variants[self.active_variant].pcm;
                let (next_l0, next_l1) = next_pcm.effective_loop_bounds(true);
                let next_span = (next_l1 - next_l0).max(1.0);
                let so_offset = if child_so_pct > 1e-3 {
                    (f64::from(child_so_pct) * 0.01).clamp(0.0, 0.99) * next_span
                } else {
                    0.0
                };
                self.phase = next_l0 + (so_offset + overflow).rem_euclid(next_span);
                if self.active_variant != prev_variant
                    || (self.mod_rand_vol_db - prev_rand_vol).abs() > 1e-5
                    || (self.mod_rand_pitch_st - prev_rand_pitch).abs() > 1e-5
                {
                    let eval_p = self.last_eval_params;
                    self.recompute_variant_targets(&eval_p, true);
                }
                if let Some(mods) = modulators {
                    let next_si = self.active_sample_idx();
                    (cur_mod_gain, cur_mod_pitch) = mods.step_post_wrap_child_mod(
                        self.instrument_index,
                        next_si,
                        gate_active,
                        out_sample_rate,
                    );
                }
            } else {
                self.phase = loop_start + (self.phase - loop_start).rem_euclid(span);
            }
        }

        let pcm = &self.variants[self.active_variant].pcm;
        let (cur_l0, cur_l1) = pcm.effective_loop_bounds(is_playlist);
        let eff_inc = f64::from(
            self.smooth_pitch
                * doppler_pitch
                * cur_mod_pitch
                * (pcm.sample_rate / out_sample_rate),
        );
        let (mut l, mut r) = pcm.sample_stereo(self.phase, eff_inc);
        let dist_to_end = (cur_l1 - self.phase).max(0.0);
        if !is_playlist {
            // Single-clip loop: cosine crossfade tail into loop start.
            if pcm.fade_len >= 8.0 && dist_to_end < pcm.fade_len {
                let t = ((pcm.fade_len - dist_to_end) / pcm.fade_len).clamp(0.0, 1.0) as f32;
                let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
                let (ll, lr) = pcm.sample_stereo(pcm.loop_start - dist_to_end, eff_inc);
                l = l * (1.0 - w) + ll * w;
                r = r * (1.0 - w) + lr * w;
            }
        } else if !pcm.has_explicit_loop_points {
            // Multi-variant `MUIT` playlist (`RA2-2`): play full uncropped one-shot bounds and
            // NEVER crossfade clip A's tail into clip A's own start; apply a tiny boundary micro-
            // taper (<= 32 samples) to prevent step clicks on variant handoff.
            let cur_span = (cur_l1 - cur_l0).max(1.0);
            let edge = 32.0f64.min(cur_span * 0.05);
            if edge >= 4.0 {
                let dist_from_start = (self.phase - cur_l0).max(0.0);
                let edge_gain = if dist_from_start < edge {
                    (dist_from_start / edge) as f32
                } else if dist_to_end < edge {
                    (dist_to_end / edge) as f32
                } else {
                    1.0
                };
                l *= edge_gain;
                r *= edge_gain;
            }
        }

        (
            l * self.smooth_gain * cur_mod_gain,
            r * self.smooth_gain * cur_mod_gain,
        )
    }
}

/// Load-time sound upper bound over live listener parameters (`LiveParam::ALL`) for a bus fader
/// or send gate (`DEF-AUDIO-TRIGGER-FIXED-MUTE`).
#[derive(Debug, Clone, Copy, Default)]
struct GateLiveBound {
    has_live_param: bool,
    live_ub: Option<(f64, f64)>,
}

fn collect_live_breakpoints(lp: LiveParam, curves: &[&CompiledBoundCurve]) -> Vec<f32> {
    let (x_min, x_max) = lp.range();
    let mut bps = vec![x_min, x_max];
    for c in curves {
        for pt in &c.inner.curve.points {
            if pt.x.is_finite() && pt.x > x_min && pt.x < x_max {
                bps.push(pt.x);
            }
        }
    }
    bps.sort_unstable_by(f32::total_cmp);
    bps.dedup();
    bps
}

/// Computes a sound load-time `O(K log M)` upper bound `(total_live_ub, total_live_abs)` across
/// all `LiveParam::ALL` volume-dB curves on a bus fader, send route, or unattached `gain_path`.
fn compute_db_curves_live_bound(base_db: f32, curves: &[CompiledBoundCurve]) -> GateLiveBound {
    if base_db <= -79.5 {
        return GateLiveBound {
            has_live_param: false,
            live_ub: None,
        };
    }
    let mut has_live_param = false;
    let mut total_live_ub = 0.0f64;
    let mut total_live_abs = 0.0f64;
    let mut dead = false;
    for lp in LiveParam::ALL {
        let pcurves: Vec<&CompiledBoundCurve> = curves
            .iter()
            .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
            .collect();
        if pcurves.is_empty() {
            continue;
        }
        has_live_param = true;
        let bps = collect_live_breakpoints(lp, &pcurves);
        let rmqs: Vec<Option<MapRangeMax<'_>>> = pcurves
            .iter()
            .map(|c| {
                c.inner
                    .map
                    .as_ref()
                    .map(|m| MapRangeMax::new(m, c.map_sorted, c.map_unsorted.as_ref()))
            })
            .collect();
        let mut lp_alive = false;
        let mut lp_max_db = f64::NEG_INFINITY;
        let mut lp_max_abs = 0.0f64;
        for &bp in &bps {
            let mut db = 0.0f64;
            let mut abs_db = 0.0f64;
            let mut pt_dead = false;
            for vc in &pcurves {
                let v = f64::from(sanitize_f32(vc.eval(bp), -80.0));
                if v <= -79.5 {
                    pt_dead = true;
                    break;
                }
                db += v;
                abs_db += v.abs();
            }
            if !pt_dead {
                lp_alive = true;
                lp_max_db = lp_max_db.max(db);
                lp_max_abs = lp_max_abs.max(abs_db);
            }
        }
        for win in bps.windows(2) {
            let x_lo = next_up_f32(win[0]);
            let x_hi = next_down_f32(win[1]);
            if x_lo > x_hi {
                continue;
            }
            let mut seg_db_ub = 0.0f64;
            let mut seg_abs_db = 0.0f64;
            let mut seg_dead = false;
            for (ci, vc) in pcurves.iter().enumerate() {
                let ub = curve_segment_ub(vc, rmqs[ci].as_ref(), x_lo, x_hi, -80.0);
                let ubc = f64::from(sanitize_f32(ub, -80.0));
                if ubc <= -79.5 {
                    seg_dead = true;
                    break;
                }
                seg_db_ub += ubc;
                seg_abs_db += 79.5f64.max(ubc.max(0.0));
            }
            if !seg_dead {
                lp_alive = true;
                lp_max_db = lp_max_db.max(seg_db_ub);
                lp_max_abs = lp_max_abs.max(seg_abs_db);
            }
        }
        if !lp_alive {
            dead = true;
            break;
        }
        total_live_ub += lp_max_db;
        total_live_abs += lp_max_abs;
    }
    GateLiveBound {
        has_live_param,
        live_ub: (!dead).then_some((total_live_ub, total_live_abs)),
    }
}

/// Evaluates a bus fader or send gate's exact linear gain (bit-identical left-to-right `f32` dB
/// summation) alongside a sound zero-alloc `can_reopen` flag indicating whether live listener
/// updates alone can unmute the gate under the current trigger-fixed parameter values
/// (`DEF-AUDIO-TRIGGER-FIXED-MUTE`).
#[inline]
fn eval_gate_gain_and_reopen(
    base_db: f32,
    curves: &[CompiledBoundCurve],
    bound: GateLiveBound,
    p: &FmodEvalParams,
) -> (f32, bool) {
    let mut total_db = base_db;
    let mut gain_muted = base_db <= -79.5;
    let mut fixed_muted = base_db <= -79.5;
    let mut fixed_db = f64::from(base_db);
    let mut fixed_abs = fixed_db.abs();

    for vc in curves {
        if gain_muted && (fixed_muted || !bound.has_live_param) {
            break;
        }
        let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
        if !gain_muted {
            if db <= -79.5 {
                gain_muted = true;
            } else {
                total_db += db;
            }
        }
        if bound.has_live_param && !fixed_muted && LiveParam::from_name(vc.param_name()).is_none() {
            if db <= -79.5 {
                fixed_muted = true;
            } else {
                let d64 = f64::from(db);
                fixed_db += d64;
                fixed_abs += d64.abs();
            }
        }
    }

    let gain = if gain_muted || total_db <= -79.5 {
        0.0
    } else {
        db_to_linear(total_db.clamp(-80.0, 15.0))
    };
    let can_reopen = if gain > 1e-6 {
        true
    } else if !bound.has_live_param || fixed_muted {
        false
    } else if let Some((lub, labs)) = bound.live_ub {
        let abs_sum = fixed_abs + labs;
        !abs_sum.is_finite()
            || abs_sum > 1.0e30
            || fixed_db + lub + f32_sum_err(1 + curves.len(), abs_sum) > -79.5
    } else {
        false
    };
    (gain, can_reopen)
}

/// Compiled send route with `O(log K)` curve evaluation for both sorted and unsorted curves.
#[derive(Debug, Clone)]
struct CompiledSendRoute {
    level_db: f32,
    volume_db_curves: Vec<CompiledBoundCurve>,
    live_bound: GateLiveBound,
}

impl CompiledSendRoute {
    fn from_send(send: &FmodSendRoute) -> Self {
        let raw_level_db = sanitize_f32(send.level_db, -80.0);
        // Per `fmodstudio.dll!0x180017b40..0x180017d24`, `0x18006a14a` (`A1-O1-2`, `A1-R1-1`):
        // automated `SEFF` sends replace static `level_db` with `0.0 + sum(curves)`.
        let level_db = if !send.volume_db_curves.is_empty() {
            0.0
        } else {
            raw_level_db
        };
        let volume_db_curves: Vec<CompiledBoundCurve> = send
            .volume_db_curves
            .iter()
            .cloned()
            .map(CompiledBoundCurve::from_bound)
            .collect();
        let live_bound = compute_db_curves_live_bound(level_db, &volume_db_curves);
        Self {
            level_db,
            volume_db_curves,
            live_bound,
        }
    }
}

/// One ordered operation inside a track (`GBUS`) or return (`RBUS`) pre/post-fader chain.
#[derive(Debug, Clone)]
enum RuntimeBusOp {
    Dsp(StereoBusDspChain),
    Send {
        target_return: usize,
        route: CompiledSendRoute,
        gain: f32,
        can_reopen: bool,
    },
}

fn compile_bus_ops(
    authored_ops: &[FmodBusOp],
    fallback_effects: &[FmodBusEffect],
    fallback_sends: &[FmodSendRoute],
    return_index: &HashMap<FmodGuid, usize>,
    sample_rate: f32,
) -> Vec<RuntimeBusOp> {
    let mut out = Vec::new();
    if !authored_ops.is_empty() {
        let mut dsp_batch: Vec<FmodBusEffect> = Vec::new();
        for op in authored_ops {
            match op {
                FmodBusOp::Dsp(eff) => dsp_batch.push(eff.clone()),
                FmodBusOp::Send(send) => {
                    if !dsp_batch.is_empty() {
                        out.push(RuntimeBusOp::Dsp(StereoBusDspChain::from_effects_for_sr(
                            &dsp_batch,
                            sample_rate,
                        )));
                        dsp_batch.clear();
                    }
                    if let Some(&target_return) = return_index.get(&send.target_bus) {
                        out.push(RuntimeBusOp::Send {
                            target_return,
                            route: CompiledSendRoute::from_send(send),
                            gain: 0.0,
                            can_reopen: false,
                        });
                    }
                }
            }
        }
        if !dsp_batch.is_empty() {
            out.push(RuntimeBusOp::Dsp(StereoBusDspChain::from_effects_for_sr(
                &dsp_batch,
                sample_rate,
            )));
        }
        return out;
    }

    if !fallback_effects.is_empty() {
        out.push(RuntimeBusOp::Dsp(StereoBusDspChain::from_effects_for_sr(
            fallback_effects,
            sample_rate,
        )));
    }
    for send in fallback_sends {
        if let Some(&target_return) = return_index.get(&send.target_bus) {
            out.push(RuntimeBusOp::Send {
                target_return,
                route: CompiledSendRoute::from_send(send),
                gain: 0.0,
                can_reopen: false,
            });
        }
    }
    out
}

/// Runtime track (`GBUS`) or return (`RBUS`) bus preserving exact authored pre/post-fader DSP & send interleaving.
#[derive(Debug, Clone)]
struct FmodRuntimeBus {
    pre_ops: Vec<RuntimeBusOp>,
    post_ops: Vec<RuntimeBusOp>,
    volume_db: f32,
    volume_db_curves: Vec<CompiledBoundCurve>,
    fader_live_bound: GateLiveBound,
    fader_gain: f32,
    fader_can_reopen: bool,
}

impl FmodRuntimeBus {
    fn has_active_3d_pan(&self) -> bool {
        self.pre_ops
            .iter()
            .chain(self.post_ops.iter())
            .any(|op| matches!(op, RuntimeBusOp::Dsp(dsp) if dsp.has_active_3d_pan()))
    }
}

fn is_foldable_8ch_conv_reverb(eff: &FmodBusEffect) -> bool {
    // `REG-A3b-1`: mirrors `StereoBusDspChain::rebuild_for_sr` (`dsp.rs:2415-2446`) — allows
    // active `dry_db > -79.5` whenever `wet_possible` and `ir_data.channels > 2`.
    !eff.bypassed
        && matches!(
            &eff.kind,
            rbr_formats::fmod_studio::FmodDspEffectKind::ConvolutionReverb {
                ir: Some(ir_data),
                wet_db,
                wet_db_curves,
                ..
            } if ir_data.channels > 2
                && (sanitize_f32(*wet_db, 0.0).clamp(-80.0, 10.0) > -79.5
                    || !wet_db_curves.is_empty())
        )
}

fn is_foldable_surround_channel_mix(eff: &FmodBusEffect) -> bool {
    // `REG-A3b-1` + `A3b-O2-6`: includes `output_grouping = 7` (`ALL7POINT1POINT4`) and excludes
    // `output_grouping = 6` (`ALLLFE`, which mutes all channels to LFE) and automated `ChannelMix`.
    !eff.bypassed
        && eff.param_curves.is_empty()
        && matches!(
            &eff.kind,
            rbr_formats::fmod_studio::FmodDspEffectKind::ChannelMix {
                output_grouping,
                gain_db,
                output_ch,
            } if matches!(*output_grouping, 0 | 3 | 4 | 5 | 7)
                && *output_ch == [0, 1]
                && gain_db.iter().any(|&d| d.is_finite() && d.abs() > 1e-4)
        )
}

impl FmodRuntimeBus {
    fn from_node(
        node: &FmodBusNode,
        return_index: &HashMap<FmodGuid, usize>,
        sample_rate: f32,
    ) -> Self {
        // `A3-R1-3` (`BMW_M1_GrpB.bank`, `BMW_M3_E30.bank`): when a bus places an 8-channel
        // `ConvolutionReverb` (`dry_db <= -79.5`) at the tail of `pre_ops` and a surround-trimming
        // `ChannelMix` at the head of `post_ops` with no sends between them, commute the linear
        // `ChannelMix` across the scalar bus fader into the `pre_ops` DSP chain so
        // `StereoBusDspChain` folds `gain_db[0..8]` into the 8-channel IR downmix.
        let mut folded_pre_ops: Option<Vec<FmodBusOp>> = None;
        let mut post_ops_start = 0usize;
        if !node.pre_ops.is_empty() && !node.post_ops.is_empty() {
            let pre_tail_conv = node
                .pre_ops
                .iter()
                .rev()
                .find(|op| !matches!(op, FmodBusOp::Dsp(e) if e.bypassed))
                .is_some_and(|op| matches!(op, FmodBusOp::Dsp(e) if is_foldable_8ch_conv_reverb(e)));
            if pre_tail_conv
                && let Some((cm_idx, FmodBusOp::Dsp(cm_eff))) = node
                    .post_ops
                    .iter()
                    .enumerate()
                    .find(|(_, op)| !matches!(op, FmodBusOp::Dsp(e) if e.bypassed))
                && is_foldable_surround_channel_mix(cm_eff)
            {
                let mut v = node.pre_ops.clone();
                v.push(FmodBusOp::Dsp(cm_eff.clone()));
                folded_pre_ops = Some(v);
                post_ops_start = cm_idx + 1;
            }
        }
        let mut folded_pre_effects: Option<Vec<FmodBusEffect>> = None;
        let mut post_effects_start = 0usize;
        if folded_pre_ops.is_none()
            && node.pre_ops.is_empty()
            && node.post_ops.is_empty()
            && node.pre_sends.is_empty()
            && !node.pre_effects.is_empty()
            && !node.post_effects.is_empty()
        {
            let pre_tail_conv = node
                .pre_effects
                .iter()
                .rev()
                .find(|e| !e.bypassed)
                .is_some_and(is_foldable_8ch_conv_reverb);
            if pre_tail_conv
                && let Some((cm_idx, cm_eff)) = node
                    .post_effects
                    .iter()
                    .enumerate()
                    .find(|(_, e)| !e.bypassed)
                && is_foldable_surround_channel_mix(cm_eff)
            {
                let mut v = node.pre_effects.clone();
                v.push(cm_eff.clone());
                folded_pre_effects = Some(v);
                post_effects_start = cm_idx + 1;
            }
        }

        let pre_ops = compile_bus_ops(
            folded_pre_ops.as_deref().unwrap_or(&node.pre_ops),
            folded_pre_effects.as_deref().unwrap_or(&node.pre_effects),
            &node.pre_sends,
            return_index,
            sample_rate,
        );
        // When `node.post_ops` was originally authored and its sole leading `ChannelMix` was folded
        // into `pre_ops`, do NOT fall back to `node.post_effects` (`A3-R1-3`).
        let post_ops = if !node.post_ops.is_empty() && post_ops_start >= node.post_ops.len() {
            Vec::new()
        } else {
            compile_bus_ops(
                &node.post_ops[post_ops_start..],
                if folded_pre_ops.is_some() {
                    &[]
                } else {
                    &node.post_effects[post_effects_start..]
                },
                &node.post_sends,
                return_index,
                sample_rate,
            )
        };
        let raw_volume_db = sanitize_f32(node.volume_db, 0.0);
        // Per `fmodstudio.dll!0x180062dd9` (`A1-O1-2`, `A1-R1-1`): automated bus faders replace
        // static `volume_db` with `0.0 + sum(curves)`.
        let volume_db = if !node.volume_db_curves.is_empty() {
            0.0
        } else {
            raw_volume_db
        };
        let volume_db_curves: Vec<CompiledBoundCurve> = node
            .volume_db_curves
            .iter()
            .cloned()
            .map(CompiledBoundCurve::from_bound)
            .collect();
        let fader_live_bound = compute_db_curves_live_bound(volume_db, &volume_db_curves);
        let fader_gain = if volume_db <= -79.5 {
            0.0
        } else {
            db_to_linear(volume_db)
        };
        let fader_can_reopen =
            fader_gain > 1e-6 || (fader_live_bound.has_live_param && fader_live_bound.live_ub.is_some());
        Self {
            pre_ops,
            post_ops,
            volume_db,
            volume_db_curves,
            fader_live_bound,
            fader_gain,
            fader_can_reopen,
        }
    }

    fn prepare(&mut self, sample_rate: f32) {
        for op in self.pre_ops.iter_mut().chain(self.post_ops.iter_mut()) {
            if let RuntimeBusOp::Dsp(chain) = op {
                chain.prepare(sample_rate);
            }
        }
    }

    fn reset(&mut self) {
        for op in self.pre_ops.iter_mut().chain(self.post_ops.iter_mut()) {
            if let RuntimeBusOp::Dsp(chain) = op {
                chain.reset();
            }
        }
    }

    fn stage_count(&self) -> usize {
        self.pre_ops
            .iter()
            .chain(self.post_ops.iter())
            .map(|op| match op {
                RuntimeBusOp::Dsp(chain) => chain.stage_count(),
                RuntimeBusOp::Send { .. } => 0,
            })
            .sum()
    }

    fn has_stateful_stages(&self) -> bool {
        self.pre_ops
            .iter()
            .chain(self.post_ops.iter())
            .any(|op| matches!(op, RuntimeBusOp::Dsp(chain) if chain.has_stateful_stages()))
    }

    /// Conservative ringout span in samples for signal entering this bus under current live
    /// fader/send gains (`return_direct` / `return_delayed` must already hold values for indices
    /// `> min_dst_return`), tracking upstream delay across arbitrary multi-hop return chains
    /// (`DEF-AUDIO-RETURN-DELAY-REOPEN`) while excluding downstream spans past trigger-fixed-muted
    /// gates (`DEF-AUDIO-TRIGGER-FIXED-MUTE`).
    fn live_ringout_samples(
        &self,
        return_direct: &[usize],
        return_delayed: &[usize],
        min_dst_return: Option<usize>,
        master_ringout: usize,
        upstream_delayed: bool,
    ) -> usize {
        let mut dsp_sum = 0usize;
        let mut has_delay = upstream_delayed;
        let mut max_span = 0usize;
        for op in &self.pre_ops {
            match op {
                RuntimeBusOp::Dsp(chain) => {
                    let r = chain.ringout_samples();
                    if r > 0 {
                        dsp_sum = dsp_sum.saturating_add(r);
                        has_delay = true;
                    }
                }
                RuntimeBusOp::Send {
                    target_return,
                    gain,
                    can_reopen,
                    ..
                } => {
                    let send_active = *gain > 1e-6 || (has_delay && *can_reopen);
                    if send_active
                        && *target_return < return_direct.len()
                        && min_dst_return.is_none_or(|min| *target_return > min)
                    {
                        let dst_span = if has_delay {
                            return_delayed[*target_return]
                        } else {
                            return_direct[*target_return]
                        };
                        max_span = max_span.max(dsp_sum.saturating_add(dst_span));
                    }
                }
            }
        }
        max_span = max_span.max(dsp_sum);
        let fader_active = self.fader_gain > 1e-6 || (has_delay && self.fader_can_reopen);
        if fader_active {
            for op in &self.post_ops {
                match op {
                    RuntimeBusOp::Dsp(chain) => {
                        let r = chain.ringout_samples();
                        if r > 0 {
                            dsp_sum = dsp_sum.saturating_add(r);
                            has_delay = true;
                        }
                    }
                    RuntimeBusOp::Send {
                        target_return,
                        gain,
                        can_reopen,
                        ..
                    } => {
                        let send_active = *gain > 1e-6 || (has_delay && *can_reopen);
                        if send_active
                            && *target_return < return_direct.len()
                            && min_dst_return.is_none_or(|min| *target_return > min)
                        {
                            let dst_span = if has_delay {
                                return_delayed[*target_return]
                            } else {
                                return_direct[*target_return]
                            };
                            max_span = max_span.max(dsp_sum.saturating_add(dst_span));
                        }
                    }
                }
            }
            max_span = max_span.max(dsp_sum.saturating_add(master_ringout));
        }
        max_span
    }

    fn max_delay_samples(&self) -> usize {
        self.pre_ops
            .iter()
            .chain(self.post_ops.iter())
            .map(|op| match op {
                RuntimeBusOp::Dsp(chain) => chain.max_delay_samples(),
                RuntimeBusOp::Send { .. } => 0,
            })
            .sum()
    }

    fn update_gains(&mut self, p: &FmodEvalParams) {
        let (fgain, freopen) = eval_gate_gain_and_reopen(
            self.volume_db,
            &self.volume_db_curves,
            self.fader_live_bound,
            p,
        );
        self.fader_gain = fgain;
        self.fader_can_reopen = freopen;

        for op in self.pre_ops.iter_mut().chain(self.post_ops.iter_mut()) {
            match op {
                RuntimeBusOp::Send {
                    route,
                    gain,
                    can_reopen,
                    ..
                } => {
                    let (sgain, sreopen) = eval_gate_gain_and_reopen(
                        route.level_db,
                        &route.volume_db_curves,
                        route.live_bound,
                        p,
                    );
                    *gain = sgain;
                    *can_reopen = sreopen;
                }
                RuntimeBusOp::Dsp(chain) => {
                    chain.update_params(|name| p.get(name));
                }
            }
        }
    }

    #[inline]
    fn process_stereo(
        &mut self,
        l: f32,
        r: f32,
        sr: f32,
        return_acc: &mut [[f32; 2]],
        min_dst_return: Option<usize>,
    ) -> (f32, f32) {
        self.process_stereo_with_activity(l, r, sr, return_acc, min_dst_return)
            .0
    }

    #[inline]
    fn process_stereo_with_activity(
        &mut self,
        mut l: f32,
        mut r: f32,
        sr: f32,
        return_acc: &mut [[f32; 2]],
        min_dst_return: Option<usize>,
    ) -> ((f32, f32), f32) {
        let mut dsp_peak = 0.0f32;
        for op in &mut self.pre_ops {
            match op {
                RuntimeBusOp::Dsp(chain) => {
                    let ((nl, nr), p) = chain.process_stereo_with_state_activity(l, r, sr);
                    l = nl;
                    r = nr;
                    dsp_peak = dsp_peak.max(p);
                }
                RuntimeBusOp::Send {
                    target_return,
                    gain,
                    ..
                } => {
                    let g = *gain;
                    let ri = *target_return;
                    if g > 1e-6
                        && ri < return_acc.len()
                        && min_dst_return.is_none_or(|min| ri > min)
                    {
                        return_acc[ri][0] += l * g;
                        return_acc[ri][1] += r * g;
                    }
                }
            }
        }
        l *= self.fader_gain;
        r *= self.fader_gain;
        for op in &mut self.post_ops {
            match op {
                RuntimeBusOp::Dsp(chain) => {
                    let ((nl, nr), p) = chain.process_stereo_with_state_activity(l, r, sr);
                    l = nl;
                    r = nr;
                    dsp_peak = dsp_peak.max(p);
                }
                RuntimeBusOp::Send {
                    target_return,
                    gain,
                    ..
                } => {
                    let g = *gain;
                    let ri = *target_return;
                    if g > 1e-6
                        && ri < return_acc.len()
                        && min_dst_return.is_none_or(|min| ri > min)
                    {
                        return_acc[ri][0] += l * g;
                        return_acc[ri][1] += r * g;
                    }
                }
            }
        }
        ((l, r), dsp_peak)
    }
}

#[allow(dead_code)]
#[inline]
fn eval_send_gain(send: &CompiledSendRoute, p: &FmodEvalParams) -> f32 {
    eval_gate_gain_and_reopen(send.level_db, &send.volume_db_curves, send.live_bound, p).0
}

/// Pre-compiled, zero-RT-allocation runtime state for `MODU` (`AHDSR`, `Randomizer`, `LFO`)
/// modulators and extra `PROP` curves (`pid = 8, 10, 11`) attached to an FMOD Studio event
/// (`A1-O1-3`, `A1-O1-4`).
#[derive(Debug, Clone)]
struct CompiledAhdsrMod {
    instrument_index: Option<usize>,
    sample_index: Option<usize>,
    property_id: u32,
    /// Envelope points in fader space when `vol_map.is_some()` (`unit == 1`, `A3b-O5-2`),
    /// or raw property units otherwise.
    initial_db: f32,
    peak_db: f32,
    sustain_db: f32,
    final_db: f32,
    vol_map: Option<FmodMap>,
    vol_map_zero: f32,
    is_unit_db: bool,
    base_attack_s: f32,
    attack_s: f32,
    hold_s: f32,
    decay_s: f32,
    release_s: f32,
    attack_k: f32,
    attack_inv: f32,
    decay_k: f32,
    decay_inv: f32,
    release_k: f32,
    release_inv: f32,
    attack_curves: Vec<CompiledBoundCurve>,
    elapsed_s: f32,
    was_active: bool,
    releasing: bool,
    finished_release: bool,
    release_elapsed_s: f32,
    release_start_db: f32,
    last_db: f32,
    /// Exact mapped dB/semitone contribution applied by `step_layer_mod` on the current output sample
    /// (`R2-A3b-2`: preserves exact parent contribution, including `0.0` for inactive `release_s <= 1e-5`
    /// or un-finished pitch AHDSRs, during `step_post_wrap_child_mod`).
    last_step_db: Option<f32>,
}

impl CompiledAhdsrMod {
    /// Exact `fmodstudio.dll!0x1800e8fd0` AHDSR curve precomputation (`6.9521976 * shape`,
    /// linear below `|shape| < 0.00578`).
    fn precompute_shape(shape: f32) -> (f32, f32) {
        if !shape.is_finite() || shape.abs() < 0.005_78 {
            return (0.0, 0.0);
        }
        let k = (6.952_197_6 * shape).clamp(-40.0, 40.0);
        let denom = k.exp() - 1.0;
        if denom.abs() < 1e-6 || !denom.is_finite() {
            (0.0, 0.0)
        } else {
            (k, 1.0 / denom)
        }
    }

    /// Exact `fmodstudio.dll!0x1800e9150` AHDSR curve evaluation: `(exp(k * u) - 1) / (exp(k) - 1)`.
    #[inline]
    fn eval_shaped(u: f32, k: f32, inv: f32) -> f32 {
        let u = u.clamp(0.0, 1.0);
        if k == 0.0 {
            u
        } else {
            (((k * u).exp() - 1.0) * inv).clamp(0.0, 1.0)
        }
    }

    /// Evaluates attack/hold/decay/sustain in internal (fader or raw) space (`A3b-O5-2`).
    #[inline]
    fn eval_raw(&self, elapsed_s: f32) -> f32 {
        let t = elapsed_s.max(0.0);
        if self.attack_s > 1e-5 && t < self.attack_s {
            let u = Self::eval_shaped(t / self.attack_s, self.attack_k, self.attack_inv);
            self.initial_db + (self.peak_db - self.initial_db) * u
        } else if t < self.attack_s + self.hold_s {
            self.peak_db
        } else if self.decay_s > 1e-5 && t < self.attack_s + self.hold_s + self.decay_s {
            let u = Self::eval_shaped(
                (t - self.attack_s - self.hold_s) / self.decay_s,
                self.decay_k,
                self.decay_inv,
            );
            self.peak_db + (self.sustain_db - self.peak_db) * u
        } else {
            self.sustain_db
        }
    }

    /// Converts internal fader-space envelope value back to output dB via `MAP(x) - MAP(0.0)`
    /// and applies FMOD's `-80 dB -> -FLT_MAX (-1000 dB)` silence clamp unconditionally whenever
    /// `is_unit_db` (`unit == 1`), regardless of whether `vol_map` is present
    /// (`fmodstudio.dll!0x1800182cf..0x1800182ec`, `0x1800178a7..0x18001791d`, `A3b-O5-2`, `R1-A3b-1`).
    #[inline]
    fn map_to_output(&self, raw_val: f32) -> f32 {
        let out = if let Some(m) = &self.vol_map {
            m.eval(raw_val) - self.vol_map_zero
        } else {
            raw_val
        };
        if self.is_unit_db && out <= -80.0 {
            -1000.0
        } else {
            out
        }
    }

    #[inline]
    fn eval_db(&self, elapsed_s: f32) -> f32 {
        self.map_to_output(self.eval_raw(elapsed_s))
    }

    /// Evaluates AHDSR release ramp starting from the envelope's value at `release_start_s`
    /// (`fmodstudio.dll!0x1800f6290..0x1800f63b9`, `A3b-O7-1`).
    #[inline]
    fn eval_release_db(&self, release_start_s: f32, release_elapsed_s: f32) -> f32 {
        let start_raw = self.eval_raw(release_start_s);
        let raw = if self.release_s > 1e-5 {
            let u = Self::eval_shaped(
                (release_elapsed_s / self.release_s).clamp(0.0, 1.0),
                self.release_k,
                self.release_inv,
            );
            start_raw + (self.final_db - start_raw) * u
        } else {
            self.final_db
        };
        self.map_to_output(raw)
    }
}

#[derive(Debug, Clone)]
struct CompiledLfoMod {
    instrument_index: Option<usize>,
    sample_index: Option<usize>,
    property_id: u32,
    shape: u32,
    base_rate_hz: f32,
    live_rate_hz: f32,
    /// Depth in fader space (`-MAP_inv(-depth)`) when `vol_map.is_some()` (`A3b-O5-2`),
    /// or raw property units otherwise.
    depth: f32,
    direction: f32,
    vol_map: Option<FmodMap>,
    vol_map_zero: f32,
    is_unit_db: bool,
    initial_phase: f32,
    phase: f32,
    /// Last output value computed by `step_layer_mod` on the current sample (reused by
    /// `step_post_wrap_child_mod` for parent LFOs without double-stepping, `A3b-O5-3`).
    last_step_val: Option<f32>,
    rate_curves: Vec<CompiledBoundCurve>,
}

impl CompiledLfoMod {
    /// Exact `fmodstudio.dll!0x18010c870..0x18010c9c8` waveform table, `0x180014530..0x180014689`
    /// direction/depth scaling, and `0x180013b4e..0x180013b6d` / `0x1800182cf` `MAP` taper
    /// (`A3-R1-1`, `A3b-O5-2`, `A3b-O5-3`).
    #[inline]
    fn sample_value_at_phase(&self, phase: f32) -> f32 {
        let p = phase.rem_euclid(1.0);
        let raw = match self.shape {
            0 => (p * std::f32::consts::TAU).sin(),
            1 => {
                if (p * std::f32::consts::TAU).sin() >= 0.0 {
                    1.0
                } else {
                    -1.0
                }
            }
            2 => 1.0 - 4.0 * ((p + 0.25).rem_euclid(1.0) - 0.5).abs(),
            3 => (2.0 * p + 1.0).rem_euclid(2.0) - 1.0,
            4 => -((2.0 * p + 1.0).rem_euclid(2.0) - 1.0),
            _ => 0.0,
        };
        let fader = (raw + self.direction * 0.01) * self.depth * 0.5;
        let out = if let Some(m) = &self.vol_map {
            m.eval(fader) - self.vol_map_zero
        } else {
            fader
        };
        if self.is_unit_db && out <= -80.0 {
            -1000.0
        } else {
            out
        }
    }

    #[inline]
    fn sample_value(&self) -> f32 {
        self.sample_value_at_phase(self.phase)
    }
}

#[derive(Debug, Clone)]
struct CompiledRandomMod {
    instrument_index: Option<usize>,
    sample_index: Option<usize>,
    property_id: u32,
    vol_map: Option<FmodMap>,
    vol_map_zero: f32,
    is_unit_db: bool,
    min_val: f32,
    max_val: f32,
}

impl CompiledRandomMod {
    fn from_binding(b: &FmodEventModulatorBinding, amt: f32) -> Self {
        if b.modulator.unit == 1 {
            // Exact `fmodstudio.dll!0x180013bce..0x180013c0d` (`A3b-O5-2`):
            // Volume Randomizer draws in fader space `[MAP_inv(-amount), MAP_inv(0.0)]`
            // (or `[-amount, 0.0]` when no `MAP` is present).
            let vol_map = b.map.as_ref().filter(|m| !m.points.is_empty()).cloned();
            let vol_map_zero = vol_map.as_ref().map_or(0.0, |m| m.eval(0.0));
            let min_val = vol_map.as_ref().map_or(-amt, |m| m.eval_inverse(-amt));
            let max_val = vol_map.as_ref().map_or(0.0, |m| m.eval_inverse(0.0));
            Self {
                instrument_index: b.instrument_index,
                sample_index: b.sample_index,
                property_id: b.property_id,
                vol_map,
                vol_map_zero,
                is_unit_db: true,
                min_val,
                max_val,
            }
        } else {
            // Exact `fmodstudio.dll!0x180013c1e..0x180013c67` (`A3b-O5-8`):
            // Non-volume Randomizer (`pid=1` Pitch, `pid=11` StartOffset) draws `[-0.5*amt, +0.5*amt]`.
            Self {
                instrument_index: b.instrument_index,
                sample_index: b.sample_index,
                property_id: b.property_id,
                vol_map: None,
                vol_map_zero: 0.0,
                is_unit_db: false,
                min_val: -0.5 * amt,
                max_val: 0.5 * amt,
            }
        }
    }

    #[inline]
    fn draw_value(&self, u: f32) -> f32 {
        let x = self.min_val + (self.max_val - self.min_val) * u;
        let out = if let Some(m) = &self.vol_map {
            m.eval(x) - self.vol_map_zero
        } else {
            x
        };
        if self.is_unit_db && out <= -80.0 {
            -1000.0
        } else {
            out
        }
    }
}

/// Preserves FMOD Studio's `-FLT_MAX` (`-1000.0`) silence sentinel across Volume Randomizer
/// accumulators without falsely promoting multi-randomizer non-silent sums (e.g., `-40 + -40 = -80 dB`
/// with `+6 dB` base = `-74 dB` audible) into `-1000.0` (`fmodstudio.dll!0x1800178d0..0x18001791d`,
/// `R1-A3b-1`, `R2-A3b-1`).
#[inline]
fn clamp_mod_vol_db(db: f32) -> f32 {
    if db <= -800.0 {
        -1000.0
    } else {
        db.clamp(-799.0, 12.0)
    }
}

#[derive(Debug, Clone)]
struct CompiledExtraProp {
    instrument_index: Option<usize>,
    property_id: u32,
    curve: CompiledBoundCurve,
}

#[derive(Debug, Clone)]
struct EventModulatorRuntime {
    ahdsrs: Vec<CompiledAhdsrMod>,
    lfos: Vec<CompiledLfoMod>,
    randomizers: Vec<CompiledRandomMod>,
    extra_curves: Vec<CompiledExtraProp>,
    rng: u32,
    cont_rand_vol_db: f32,
    cont_rand_pitch_st: f32,
    /// `fmodstudio.dll!0x180071611` (`A3-O4-9`): `EVNT PROP pid=10` `DopplerScale` (`val * 0.01`, default `1.0`).
    doppler_scale: f32,
}

impl Default for EventModulatorRuntime {
    fn default() -> Self {
        Self {
            ahdsrs: Vec::new(),
            lfos: Vec::new(),
            randomizers: Vec::new(),
            extra_curves: Vec::new(),
            rng: 0,
            cont_rand_vol_db: 0.0,
            cont_rand_pitch_st: 0.0,
            doppler_scale: 1.0,
        }
    }
}

impl EventModulatorRuntime {
    fn from_bindings(
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
    ) -> Self {
        let mut rt = Self {
            rng: 0x6A09_E667,
            ..Self::default()
        };
        for b in mod_bindings {
            let pid = b.property_id;
            match b.modulator.kind {
                FmodModulatorKind::Ahdsr {
                    initial_value,
                    peak_value,
                    sustain_value,
                    final_value,
                    attack_time_ms,
                    hold_time_ms,
                    decay_time_ms,
                    release_time_ms,
                    attack_shape,
                    decay_shape,
                    release_shape,
                } => {
                    let (attack_k, attack_inv) = CompiledAhdsrMod::precompute_shape(attack_shape);
                    let (decay_k, decay_inv) = CompiledAhdsrMod::precompute_shape(decay_shape);
                    let (release_k, release_inv) = CompiledAhdsrMod::precompute_shape(release_shape);
                    let base_attack_s = (sanitize_f32(attack_time_ms, 0.0).max(0.0)) * 0.001;
                    // `A3b-O5-2`: Volume (`unit == 1`) AHDSRs with an authored `MAP` interpolate in
                    // fader space (`MAP_inv`) and convert back via `MAP(x) - MAP(0.0)`.
                    let vol_map = if b.modulator.unit == 1 {
                        b.map.as_ref().filter(|m| !m.points.is_empty()).cloned()
                    } else {
                        None
                    };
                    let vol_map_zero = vol_map.as_ref().map_or(0.0, |m| m.eval(0.0));
                    let to_space = |v: f32| match &vol_map {
                        Some(m) => m.eval_inverse(v),
                        None => v,
                    };
                    let init_db = to_space(sanitize_f32(initial_value, -80.0).clamp(-80.0, 20.0));
                    let peak_db = to_space(sanitize_f32(peak_value, 0.0).clamp(-80.0, 20.0));
                    let sustain_db = to_space(sanitize_f32(sustain_value, 0.0).clamp(-80.0, 20.0));
                    let final_db = to_space(sanitize_f32(final_value, -80.0).clamp(-80.0, 20.0));
                    // `A3-R1-2` (`fmodstudio.dll!0x1800139d8`): `MODU/PRPS pid=23` automates AHDSR
                    // attack time in milliseconds (`* 0.001` seconds).
                    let attack_curves: Vec<CompiledBoundCurve> = b
                        .modulator
                        .param_curves
                        .iter()
                        .filter(|(cpid, _)| *cpid == 23)
                        .map(|(_, c)| CompiledBoundCurve::from_bound(c.clone()))
                        .collect();
                    rt.ahdsrs.push(CompiledAhdsrMod {
                        instrument_index: b.instrument_index,
                        sample_index: b.sample_index,
                        property_id: pid,
                        initial_db: init_db,
                        peak_db,
                        sustain_db,
                        final_db,
                        vol_map,
                        vol_map_zero,
                        is_unit_db: b.modulator.unit == 1,
                        base_attack_s,
                        attack_s: base_attack_s,
                        hold_s: (sanitize_f32(hold_time_ms, 0.0).max(0.0)) * 0.001,
                        decay_s: (sanitize_f32(decay_time_ms, 0.0).max(0.0)) * 0.001,
                        release_s: (sanitize_f32(release_time_ms, 0.0).max(0.0)) * 0.001,
                        attack_k,
                        attack_inv,
                        decay_k,
                        decay_inv,
                        release_k,
                        release_inv,
                        attack_curves,
                        elapsed_s: 0.0,
                        was_active: false,
                        releasing: false,
                        finished_release: false,
                        release_elapsed_s: 0.0,
                        release_start_db: init_db,
                        last_db: init_db,
                        last_step_db: None,
                    });
                }
                FmodModulatorKind::Randomizer { amount } => {
                    let amt = sanitize_f32(amount, 0.0);
                    if amt.abs() > 1e-5 {
                        rt.randomizers.push(CompiledRandomMod::from_binding(b, amt));
                    }
                }
                FmodModulatorKind::Lfo {
                    shape,
                    rate_hz,
                    depth,
                    phase_deg,
                    direction,
                } => {
                    let r_hz = sanitize_f32(rate_hz, 0.0).clamp(0.0, 40.0);
                    let d_raw = sanitize_f32(depth, 0.0).clamp(-80.0, 80.0);
                    let vol_map = if b.modulator.unit == 1 {
                        b.map.as_ref().filter(|m| !m.points.is_empty()).cloned()
                    } else {
                        None
                    };
                    let vol_map_zero = vol_map.as_ref().map_or(0.0, |m| m.eval(0.0));
                    // Exact `fmodstudio.dll!0x180013b4e..0x180013b6d` (`A3b-O5-2`):
                    // `depth_fader = -MAP_inv(-depth)` when Volume LFO has a `MAP`.
                    let d = match &vol_map {
                        Some(m) => -m.eval_inverse(-d_raw),
                        None => d_raw,
                    };
                    let initial_phase = (sanitize_f32(phase_deg, 0.0) / 360.0).rem_euclid(1.0);
                    let rate_curves: Vec<CompiledBoundCurve> = b
                        .modulator
                        .param_curves
                        .iter()
                        .filter(|(cpid, _)| *cpid == 27)
                        .map(|(_, c)| CompiledBoundCurve::from_bound(c.clone()))
                        .collect();
                    if d.abs() > 1e-5 {
                        rt.lfos.push(CompiledLfoMod {
                            instrument_index: b.instrument_index,
                            sample_index: b.sample_index,
                            property_id: pid,
                            shape,
                            base_rate_hz: r_hz,
                            live_rate_hz: r_hz,
                            depth: d,
                            direction: sanitize_f32(direction, 0.0),
                            vol_map,
                            vol_map_zero,
                            is_unit_db: b.modulator.unit == 1,
                            initial_phase,
                            phase: initial_phase,
                            last_step_val: None,
                            rate_curves,
                        });
                    }
                }
                FmodModulatorKind::Other { .. } => {}
            }
        }
        for ec in extra_curves {
            rt.extra_curves.push(CompiledExtraProp {
                instrument_index: ec.instrument_index,
                property_id: ec.property_id,
                curve: CompiledBoundCurve::from_bound(ec.curve.clone()),
            });
        }
        rt.draw_continuous_randomizers();
        rt
    }

    fn draw_continuous_randomizers(&mut self) {
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        for r in &self.randomizers {
            if r.instrument_index.is_some() {
                continue;
            }
            let u = xorshift32(&mut self.rng);
            let val = r.draw_value(u);
            match r.property_id {
                0 => vol_db += val,
                1 => pitch_st += val,
                _ => {}
            }
        }
        self.cont_rand_vol_db = clamp_mod_vol_db(vol_db);
        self.cont_rand_pitch_st = pitch_st.clamp(-12.0, 12.0);
    }

    fn reset(&mut self) {
        for a in &mut self.ahdsrs {
            a.elapsed_s = 0.0;
            a.attack_s = a.base_attack_s;
            a.was_active = false;
            a.releasing = false;
            a.finished_release = false;
            a.release_elapsed_s = 0.0;
            a.release_start_db = a.initial_db;
            a.last_db = a.initial_db;
            a.last_step_db = None;
        }
        for l in &mut self.lfos {
            l.live_rate_hz = l.base_rate_hz;
            l.phase = l.initial_phase;
            l.last_step_val = None;
        }
        self.doppler_scale = 1.0;
        self.draw_continuous_randomizers();
    }

    fn update_params(&mut self, p: &FmodEvalParams) {
        for a in &mut self.ahdsrs {
            if a.attack_curves.is_empty() {
                a.attack_s = a.base_attack_s;
            } else {
                let mut sum_ms = 0.0f32;
                for ac in &a.attack_curves {
                    sum_ms += sanitize_f32(ac.eval(p.get(ac.param_name())), a.base_attack_s * 1000.0);
                }
                a.attack_s = (sum_ms * 0.001).clamp(0.0, 60.0);
            }
        }
        for l in &mut self.lfos {
            if l.rate_curves.is_empty() {
                l.live_rate_hz = l.base_rate_hz;
            } else {
                let mut sum = 0.0f32;
                for rc in &l.rate_curves {
                    sum += sanitize_f32(rc.eval(p.get(rc.param_name())), l.base_rate_hz);
                }
                l.live_rate_hz = sum.clamp(0.0, 40.0);
            }
        }
        let mut doppler_scale = 1.0f32;
        let mut has_doppler_curve = false;
        for ec in &self.extra_curves {
            if ec.instrument_index.is_none() && ec.property_id == 10 {
                // `fmodstudio.dll!0x180071611..0x180074fd4` (`A3-O4-9`): `EVNT PROP pid=10` is
                // `DopplerScale` (`xmm2 * 0.01 -> [rcx+0x318]`), NOT volume attenuation in dB.
                let v = sanitize_f32(ec.curve.eval(p.get(ec.curve.param_name())), 100.0);
                doppler_scale = if has_doppler_curve {
                    doppler_scale + v * 0.01
                } else {
                    v * 0.01
                };
                has_doppler_curve = true;
            }
        }
        self.doppler_scale = doppler_scale.clamp(0.0, 5.0);
    }

    #[inline]
    fn step_continuous(&mut self, sr: f32) -> (f32, f32, f32) {
        if self.ahdsrs.is_empty()
            && self.lfos.is_empty()
            && self.cont_rand_vol_db == 0.0
            && self.cont_rand_pitch_st == 0.0
        {
            return (1.0, 1.0, self.doppler_scale);
        }
        let dt = 1.0 / sr.max(1.0);
        let mut vol_db = self.cont_rand_vol_db;
        let mut pitch_st = self.cont_rand_pitch_st;
        for a in &mut self.ahdsrs {
            if a.instrument_index.is_none() {
                // `A3b-O7-4` (`fmodstudio.dll!0x1800138c0..0x180013a37`): honor both `pid=0`
                // (Volume) and `pid=1` (Pitch) event/`MBUS`-level AHDSR modulators.
                match a.property_id {
                    0 => vol_db += a.eval_db(a.elapsed_s),
                    1 => pitch_st += a.eval_db(a.elapsed_s),
                    _ => {}
                }
                a.elapsed_s = (a.elapsed_s + dt).min(3600.0);
            }
        }
        for l in &mut self.lfos {
            // `A3b-O5-3`: Only event-level LFOs (`instrument_index == None`) advance continuously;
            // instrument-scoped LFOs start at `initial_phase` on trigger and advance only while active.
            if l.instrument_index.is_none() {
                let v = l.sample_value();
                match l.property_id {
                    0 => vol_db += v,
                    1 => pitch_st += v,
                    _ => {}
                }
                l.phase = (l.phase + l.live_rate_hz * dt).rem_euclid(1.0);
            }
        }
        let gain = if vol_db <= -79.5 {
            0.0
        } else {
            db_to_linear(vol_db.clamp(-80.0, 12.0))
        };
        let pitch = if pitch_st.abs() > 1e-4 {
            2.0f32.powf(pitch_st.clamp(-24.0, 24.0) / 12.0)
        } else {
            1.0
        };
        (gain, pitch, self.doppler_scale)
    }

    fn reset_layer_ahdsrs(&mut self, inst_idx: usize) {
        for a in &mut self.ahdsrs {
            if a.instrument_index == Some(inst_idx) {
                a.elapsed_s = 0.0;
                a.was_active = false;
                a.releasing = false;
                a.finished_release = false;
                a.release_elapsed_s = 0.0;
                a.release_start_db = a.initial_db;
                a.last_db = a.initial_db;
                a.last_step_db = None;
            }
        }
        // `A3b-O5-3`: Reset instrument-scoped LFO phase to `initial_phase` on gate-open/close.
        for l in &mut self.lfos {
            if l.instrument_index == Some(inst_idx) {
                l.phase = l.initial_phase;
                l.last_step_val = None;
            }
        }
    }

    /// Resets ONLY child `WAIT` `AHDSR` and `LFO` modulators bound to `(inst_idx, sample_idx)` when a
    /// `MUIT` playlist selects a variant while `gate_open == true` (`A3b-O3-5`, `A3b-O5-3`), leaving
    /// parent `MUIT`-scoped modulators (`sample_index == None`) untouched.
    fn reset_variant_child_ahdsrs(&mut self, inst_idx: usize, sample_idx: usize) {
        for a in &mut self.ahdsrs {
            if a.instrument_index == Some(inst_idx) && a.sample_index == Some(sample_idx) {
                a.elapsed_s = 0.0;
                a.was_active = false;
                a.releasing = false;
                a.finished_release = false;
                a.release_elapsed_s = 0.0;
                a.release_start_db = a.initial_db;
                a.last_db = a.initial_db;
                a.last_step_db = None;
            }
        }
        for l in &mut self.lfos {
            if l.instrument_index == Some(inst_idx) && l.sample_index == Some(sample_idx) {
                l.phase = l.initial_phase;
                l.last_step_val = None;
            }
        }
    }

    /// Re-rolls ONLY child `WAIT` `Randomizer`s (`sample_index == Some(sample_idx)`) when a
    /// `MUIT` playlist advances/wraps to a variant (`A3b-O3-4`, `A3b-O5-2`, `A3b-O5-8`).
    fn sample_variant_child_randomizers(&mut self, inst_idx: usize, sample_idx: usize) -> (f32, f32, f32) {
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        let mut start_offset_pct = 0.0f32;
        for r in &self.randomizers {
            if r.instrument_index == Some(inst_idx) && r.sample_index == Some(sample_idx) {
                let u = xorshift32(&mut self.rng);
                let val = r.draw_value(u);
                match r.property_id {
                    0 => vol_db += val,
                    1 => pitch_st += val,
                    11 => start_offset_pct += val,
                    _ => {}
                }
            }
        }
        (
            clamp_mod_vol_db(vol_db),
            pitch_st.clamp(-24.0, 24.0),
            start_offset_pct.clamp(0.0, 99.0),
        )
    }

    /// Transitions active layer AHDSR modulators into release phase (`fmodstudio.dll!0x180013f40`,
    /// `A3b-O1-3`, `A3b-O2-1`). Scopes release to `sample_idx` (resetting inactive variant child
    /// AHDSRs so switching `MUIT` variants never leaves an orphaned releasing AHDSR stalled).
    fn trigger_layer_ahdsr_release(&mut self, inst_idx: usize, sample_idx: usize) -> bool {
        let mut any_releasing = false;
        for a in &mut self.ahdsrs {
            if a.instrument_index == Some(inst_idx) {
                let matches_variant = a.sample_index.is_none_or(|si| si == sample_idx);
                if matches_variant && a.was_active && a.release_s > 1e-5 {
                    if !a.releasing {
                        a.releasing = true;
                        a.finished_release = false;
                        a.release_start_db = a.last_db;
                        a.release_elapsed_s = 0.0;
                    }
                    if a.property_id == 0 {
                        any_releasing = true;
                    }
                } else {
                    a.elapsed_s = 0.0;
                    a.was_active = false;
                    a.releasing = false;
                    a.finished_release = false;
                    a.release_elapsed_s = 0.0;
                    a.last_db = a.final_db;
                    a.last_step_db = None;
                }
            }
        }
        any_releasing
    }

    #[inline]
    fn has_active_layer_release(&self, inst_idx: usize, sample_idx: usize) -> bool {
        self.ahdsrs.iter().any(|a| {
            a.instrument_index == Some(inst_idx)
                && a.sample_index.is_none_or(|si| si == sample_idx)
                && a.property_id == 0
                && a.releasing
                && a.release_s > 1e-5
                && a.release_elapsed_s < a.release_s
        })
    }

    fn sample_layer_trigger_split(
        &mut self,
        inst_idx: usize,
        sample_idx: usize,
        p: &FmodEvalParams,
        base_prob_pct: f32,
    ) -> (f32, f32, f32, f32, f32, f32) {
        let mut parent_vol_db = 0.0f32;
        let mut parent_pitch_st = 0.0f32;
        let mut child_vol_db = 0.0f32;
        let mut child_pitch_st = 0.0f32;
        let mut start_offset_pct = 0.0f32;
        let mut prob_pct = base_prob_pct;
        for ec in &self.extra_curves {
            if ec.instrument_index == Some(inst_idx) {
                let v = sanitize_f32(ec.curve.eval(p.get(ec.curve.param_name())), 0.0);
                match ec.property_id {
                    8 => prob_pct = v.clamp(0.0, 100.0),
                    11 => start_offset_pct += v.clamp(0.0, 100.0),
                    _ => {}
                }
            }
        }
        for r in &self.randomizers {
            if r.instrument_index == Some(inst_idx)
                && r.sample_index.is_none_or(|si| si == sample_idx)
            {
                let u = xorshift32(&mut self.rng);
                let val = r.draw_value(u);
                let is_child = r.sample_index.is_some();
                match r.property_id {
                    0 => {
                        if is_child {
                            child_vol_db += val;
                        } else {
                            parent_vol_db += val;
                        }
                    }
                    1 => {
                        if is_child {
                            child_pitch_st += val;
                        } else {
                            parent_pitch_st += val;
                        }
                    }
                    11 => start_offset_pct += val,
                    _ => {}
                }
            }
        }
        (
            prob_pct,
            clamp_mod_vol_db(parent_vol_db),
            parent_pitch_st.clamp(-24.0, 24.0),
            clamp_mod_vol_db(child_vol_db),
            child_pitch_st.clamp(-24.0, 24.0),
            start_offset_pct.clamp(0.0, 99.0),
        )
    }

    #[allow(dead_code)]
    fn sample_layer_trigger(
        &mut self,
        inst_idx: usize,
        sample_idx: usize,
        p: &FmodEvalParams,
        base_prob_pct: f32,
    ) -> (f32, f32, f32, f32) {
        let (prob, pv, pp, cv, cp, so) =
            self.sample_layer_trigger_split(inst_idx, sample_idx, p, base_prob_pct);
        (
            prob,
            clamp_mod_vol_db(pv + cv),
            (pp + cp).clamp(-24.0, 24.0),
            so,
        )
    }

    fn sample_discrete_trigger(
        &mut self,
        inst_idx: usize,
        sample_idx: usize,
        p: &FmodEvalParams,
        base_prob_pct: f32,
    ) -> (f32, f32, f32, f32) {
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        let mut start_offset_pct = 0.0f32;
        let mut prob_pct = base_prob_pct;
        for ec in &self.extra_curves {
            if ec.instrument_index.is_none() || ec.instrument_index == Some(inst_idx) {
                let v = sanitize_f32(ec.curve.eval(p.get(ec.curve.param_name())), 0.0);
                match ec.property_id {
                    8 => prob_pct = v.clamp(0.0, 100.0),
                    11 => start_offset_pct += v.clamp(0.0, 100.0),
                    _ => {}
                }
            }
        }
        for r in &self.randomizers {
            if (r.instrument_index.is_none() || r.instrument_index == Some(inst_idx))
                && r.sample_index.is_none_or(|si| si == sample_idx)
            {
                let u = xorshift32(&mut self.rng);
                let val = r.draw_value(u);
                match r.property_id {
                    0 => vol_db += val,
                    1 => pitch_st += val,
                    11 => start_offset_pct += val,
                    _ => {}
                }
            }
        }
        (
            prob_pct,
            clamp_mod_vol_db(vol_db),
            pitch_st.clamp(-24.0, 24.0),
            start_offset_pct.clamp(0.0, 99.0),
        )
    }

    #[inline]
    fn step_layer_mod(
        &mut self,
        inst_idx: usize,
        sample_idx: usize,
        gate_open: bool,
        sr: f32,
    ) -> (f32, f32) {
        if self.ahdsrs.is_empty() && self.lfos.is_empty() {
            return (1.0, 1.0);
        }
        let dt = 1.0 / sr.max(1.0);
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        let mut touched = false;
        let mut any_layer_releasing = false;
        for a in &mut self.ahdsrs {
            if a.instrument_index != Some(inst_idx) {
                continue;
            }
            if !a.sample_index.is_none_or(|si| si == sample_idx) {
                // `A3b-O2-1`: Always advance/clear any releasing child AHDSR on an inactive variant
                // so a variant switch mid-release can never leave it stalled open.
                if a.releasing {
                    a.release_elapsed_s += dt;
                    if a.release_elapsed_s >= a.release_s {
                        a.releasing = false;
                        a.was_active = false;
                        a.finished_release = true;
                        a.elapsed_s = 0.0;
                        a.last_db = a.final_db;
                    }
                }
                continue;
            }
            {
                touched = true;
                if gate_open {
                    let raw_v = a.eval_raw(a.elapsed_s);
                    a.last_db = raw_v;
                    let v = a.map_to_output(raw_v);
                    a.last_step_db = Some(v);
                    a.was_active = true;
                    a.releasing = false;
                    a.finished_release = false;
                    match a.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                    a.elapsed_s = (a.elapsed_s + dt).min(3600.0);
                } else if a.releasing && a.release_s > 1e-5 {
                    any_layer_releasing = true;
                    let u = CompiledAhdsrMod::eval_shaped(
                        a.release_elapsed_s / a.release_s,
                        a.release_k,
                        a.release_inv,
                    );
                    let raw_v = a.release_start_db + (a.final_db - a.release_start_db) * u;
                    a.last_db = raw_v;
                    let v = a.map_to_output(raw_v);
                    a.last_step_db = Some(v);
                    match a.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                    a.release_elapsed_s += dt;
                    if a.release_elapsed_s >= a.release_s {
                        a.releasing = false;
                        a.was_active = false;
                        a.finished_release = true;
                        a.elapsed_s = 0.0;
                        a.last_db = a.final_db;
                    }
                } else if a.was_active && a.release_s > 1e-5 {
                    // Gate closed directly (e.g., unit test calling `step_layer_mod(..., false, sr)`).
                    any_layer_releasing = true;
                    a.releasing = true;
                    a.finished_release = false;
                    a.release_start_db = a.last_db;
                    a.release_elapsed_s = 0.0;
                    let v = a.map_to_output(a.release_start_db);
                    a.last_step_db = Some(v);
                    match a.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                    a.release_elapsed_s += dt;
                } else {
                    a.elapsed_s = 0.0;
                    a.was_active = false;
                    a.releasing = false;
                    if a.release_s > 1e-5 && (a.property_id == 0 || a.finished_release) {
                        let v = a.map_to_output(a.final_db);
                        a.last_step_db = Some(v);
                        match a.property_id {
                            0 => vol_db += v,
                            1 => pitch_st += v,
                            _ => {}
                        }
                    } else {
                        a.last_step_db = Some(0.0);
                    }
                }
            }
        }
        let layer_active = gate_open || any_layer_releasing;
        for l in &mut self.lfos {
            if l.instrument_index == Some(inst_idx)
                && l.sample_index.is_none_or(|si| si == sample_idx)
            {
                touched = true;
                let v = l.sample_value();
                l.last_step_val = Some(v);
                match l.property_id {
                    0 => vol_db += v,
                    1 => pitch_st += v,
                    _ => {}
                }
                // `A3b-O5-3`: Instrument-scoped LFOs advance ONLY while this layer is active
                // (`gate_open || any_layer_releasing`), never while gated closed.
                if layer_active {
                    l.phase = (l.phase + l.live_rate_hz * dt).rem_euclid(1.0);
                }
            }
        }
        if !touched {
            return (1.0, 1.0);
        }
        let gain = if vol_db <= -79.5 {
            0.0
        } else {
            db_to_linear(vol_db.clamp(-80.0, 12.0))
        };
        let pitch = if pitch_st.abs() > 1e-4 {
            2.0f32.powf(pitch_st.clamp(-24.0, 24.0) / 12.0)
        } else {
            1.0
        };
        (gain, pitch)
    }

    /// Evaluates sample 0 of newly re-instantiated child `WAIT` modulators (`sample_index == Some(sample_idx)`)
    /// immediately after a `MUIT` playlist variant wrap (`R1-A3b-3`, `A3b-O5-3`), reading parent
    /// (`sample_index == None`) modulators' already-stepped values without double-advancing parent timers.
    #[inline]
    fn step_post_wrap_child_mod(
        &mut self,
        inst_idx: usize,
        sample_idx: usize,
        gate_open: bool,
        sr: f32,
    ) -> (f32, f32) {
        if self.ahdsrs.is_empty() && self.lfos.is_empty() {
            return (1.0, 1.0);
        }
        let dt = 1.0 / sr.max(1.0);
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        let mut touched = false;
        for a in &mut self.ahdsrs {
            if a.instrument_index != Some(inst_idx) {
                continue;
            }
            match a.sample_index {
                None => {
                    // Parent AHDSR already stepped for this output sample in `step_layer_mod`.
                    // Reuse its exact applied contribution (`last_step_db`) so inactive
                    // `release_s <= 1e-5` or un-finished pitch AHDSRs add `0.0` (`R2-A3b-2`).
                    touched = true;
                    let v = if let Some(stepped) = a.last_step_db {
                        stepped
                    } else if gate_open || a.releasing {
                        a.map_to_output(a.last_db)
                    } else if a.release_s > 1e-5 && (a.property_id == 0 || a.finished_release) {
                        a.map_to_output(a.final_db)
                    } else {
                        0.0
                    };
                    match a.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                }
                Some(si) if si == sample_idx => {
                    touched = true;
                    if gate_open {
                        let raw_v = a.eval_raw(a.elapsed_s);
                        a.last_db = raw_v;
                        let v = a.map_to_output(raw_v);
                        a.last_step_db = Some(v);
                        a.was_active = true;
                        a.releasing = false;
                        a.finished_release = false;
                        match a.property_id {
                            0 => vol_db += v,
                            1 => pitch_st += v,
                            _ => {}
                        }
                        a.elapsed_s = (a.elapsed_s + dt).min(3600.0);
                    } else if a.release_s > 1e-5 && (a.property_id == 0 || a.finished_release) {
                        let v = a.map_to_output(a.final_db);
                        a.last_step_db = Some(v);
                        match a.property_id {
                            0 => vol_db += v,
                            1 => pitch_st += v,
                            _ => {}
                        }
                    } else {
                        a.last_step_db = Some(0.0);
                    }
                }
                Some(_) => {}
            }
        }
        for l in &mut self.lfos {
            if l.instrument_index != Some(inst_idx) {
                continue;
            }
            match l.sample_index {
                None => {
                    // Parent LFO already evaluated & stepped on this sample in `step_layer_mod`.
                    touched = true;
                    let v = l.last_step_val.unwrap_or_else(|| l.sample_value());
                    match l.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                }
                Some(si) if si == sample_idx => {
                    touched = true;
                    let v = l.sample_value();
                    l.last_step_val = Some(v);
                    match l.property_id {
                        0 => vol_db += v,
                        1 => pitch_st += v,
                        _ => {}
                    }
                    if gate_open {
                        l.phase = (l.phase + l.live_rate_hz * dt).rem_euclid(1.0);
                    }
                }
                Some(_) => {}
            }
        }
        if !touched {
            return (1.0, 1.0);
        }
        let gain = if vol_db <= -79.5 {
            0.0
        } else {
            db_to_linear(vol_db.clamp(-80.0, 12.0))
        };
        let pitch = if pitch_st.abs() > 1e-4 {
            2.0f32.powf(pitch_st.clamp(-24.0, 24.0) / 12.0)
        } else {
            1.0
        };
        (gain, pitch)
    }

    /// Returns initial per-voice LFO phases packed over LFOs matching `(inst_idx, sample_idx)`
    /// (`A3b-O5-3`, `R1-A3b-2`: zero RT heap allocations and supports >8 total event LFOs cleanly).
    #[inline]
    fn initial_discrete_lfo_phases(
        &self,
        inst_idx: usize,
        sample_idx: usize,
    ) -> [f32; MAX_DISCRETE_VOICE_LFOS] {
        let mut phases = [0.0f32; MAX_DISCRETE_VOICE_LFOS];
        let mut slot = 0usize;
        for l in &self.lfos {
            if (l.instrument_index.is_none() || l.instrument_index == Some(inst_idx))
                && l.sample_index.is_none_or(|si| si == sample_idx)
            {
                if slot < MAX_DISCRETE_VOICE_LFOS {
                    phases[slot] = l.initial_phase;
                    slot += 1;
                } else {
                    break;
                }
            }
        }
        phases
    }

    /// Maximum AHDSR release duration (seconds) bound to `(inst_idx, sample_idx)` (`A3b-O7-1`).
    #[inline]
    fn max_discrete_release_s(&self, inst_idx: usize, sample_idx: usize) -> f32 {
        let mut max_r = 0.0f32;
        for a in &self.ahdsrs {
            if (a.instrument_index.is_none() || a.instrument_index == Some(inst_idx))
                && a.sample_index.is_none_or(|si| si == sample_idx)
            {
                max_r = max_r.max(a.release_s);
            }
        }
        max_r
    }

    /// Evaluates active discrete-voice AHDSR (`pid=0,1`, attack/sustain OR release) and
    /// independent per-voice LFO (`pid=0,1`) modulators (`A3b-O1-2`, `A3b-O5-3`, `A3b-O7-1`).
    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn eval_and_step_discrete_mod_gain_pitch_with_release(
        &self,
        inst_idx: usize,
        sample_idx: usize,
        elapsed_s: f32,
        releasing: bool,
        release_start_s: f32,
        release_elapsed_s: f32,
        voice_lfo_phases: &mut [f32; MAX_DISCRETE_VOICE_LFOS],
        sr: f32,
    ) -> (f32, f32) {
        if self.ahdsrs.is_empty() && self.lfos.is_empty() {
            return (1.0, 1.0);
        }
        let dt = 1.0 / sr.max(1.0);
        let mut vol_db = 0.0f32;
        let mut pitch_st = 0.0f32;
        for a in &self.ahdsrs {
            if (a.instrument_index.is_none() || a.instrument_index == Some(inst_idx))
                && a.sample_index.is_none_or(|si| si == sample_idx)
            {
                let v = if releasing {
                    a.eval_release_db(release_start_s, release_elapsed_s)
                } else {
                    a.eval_db(elapsed_s)
                };
                match a.property_id {
                    0 => vol_db += v,
                    1 => pitch_st += v,
                    _ => {}
                }
            }
        }
        let mut lfo_slot = 0usize;
        for l in &self.lfos {
            if (l.instrument_index.is_none() || l.instrument_index == Some(inst_idx))
                && l.sample_index.is_none_or(|si| si == sample_idx)
            {
                let ph = if lfo_slot < MAX_DISCRETE_VOICE_LFOS {
                    let cur = voice_lfo_phases[lfo_slot];
                    voice_lfo_phases[lfo_slot] = (cur + l.live_rate_hz * dt).rem_euclid(1.0);
                    lfo_slot += 1;
                    cur
                } else {
                    (l.initial_phase + elapsed_s * l.live_rate_hz).rem_euclid(1.0)
                };
                let v = l.sample_value_at_phase(ph);
                match l.property_id {
                    0 => vol_db += v,
                    1 => pitch_st += v,
                    _ => {}
                }
            }
        }
        let gain = if vol_db <= -79.5 {
            0.0
        } else {
            db_to_linear(vol_db.clamp(-80.0, 12.0))
        };
        let pitch = if pitch_st.abs() > 1e-4 {
            2.0f32.powf(pitch_st.clamp(-24.0, 24.0) / 12.0)
        } else {
            1.0
        };
        (gain, pitch)
    }

    #[cfg_attr(not(test), allow(dead_code))]
    #[inline]
    fn eval_and_step_discrete_mod_gain_pitch(
        &self,
        inst_idx: usize,
        sample_idx: usize,
        elapsed_s: f32,
        voice_lfo_phases: &mut [f32; MAX_DISCRETE_VOICE_LFOS],
        sr: f32,
    ) -> (f32, f32) {
        self.eval_and_step_discrete_mod_gain_pitch_with_release(
            inst_idx,
            sample_idx,
            elapsed_s,
            false,
            0.0,
            0.0,
            voice_lfo_phases,
            sr,
        )
    }
}

/// Parameter slot selector for per-event FMOD `PRMB` `seekSpeed` / `seekSpeedDescending` slewing
/// (`fmodstudio.dll!0x180014e74`, `A3-O2-3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlewParamSlot {
    Rpms,
    Throttle,
    Brake,
    Fluctuation,
    Boost,
    WheelSpeedKmh,
    CarSpeedKmh,
    Gear,
    DistanceM,
    ConeAngleDeg,
    State,
    Exhaustpop,
    Valve,
    Startup,
    Battery,
    SuspensionDamage,
}

impl SlewParamSlot {
    fn from_name_lower(name: &str) -> Option<Self> {
        match name {
            "rpms" | "rpm" => Some(Self::Rpms),
            "throttle" => Some(Self::Throttle),
            "brake" => Some(Self::Brake),
            "fluctuation" => Some(Self::Fluctuation),
            "boost" => Some(Self::Boost),
            "wheel_speed" => Some(Self::WheelSpeedKmh),
            // `REG-A3b-6`: `NgpFmodDaemon.exe` only drives `car_speed` (never dead `speed`).
            "car_speed" => Some(Self::CarSpeedKmh),
            "gear" => Some(Self::Gear),
            "distance" => Some(Self::DistanceM),
            "event cone angle" => Some(Self::ConeAngleDeg),
            "state" => Some(Self::State),
            "exhaustpop" => Some(Self::Exhaustpop),
            "valve" => Some(Self::Valve),
            "startup" => Some(Self::Startup),
            "battery" => Some(Self::Battery),
            "suspension_damage" => Some(Self::SuspensionDamage),
            _ => None,
        }
    }

    #[inline]
    fn get(self, p: &FmodEvalParams) -> f32 {
        match self {
            Self::Rpms => p.rpms,
            Self::Throttle => p.throttle,
            Self::Brake => p.brake,
            Self::Fluctuation => p.fluctuation,
            Self::Boost => p.boost,
            Self::WheelSpeedKmh => p.wheel_speed_kmh,
            Self::CarSpeedKmh => p.car_speed_kmh,
            Self::Gear => p.gear,
            Self::DistanceM => p.distance_m,
            Self::ConeAngleDeg => p.cone_angle_deg,
            Self::State => p.state,
            Self::Exhaustpop => p.exhaustpop,
            Self::Valve => p.valve,
            Self::Startup => p.startup,
            Self::Battery => p.battery,
            Self::SuspensionDamage => p.suspension_damage,
        }
    }

    #[inline]
    fn set(self, p: &mut FmodEvalParams, v: f32) {
        match self {
            Self::Rpms => p.rpms = v,
            Self::Throttle => p.throttle = v,
            Self::Brake => p.brake = v,
            Self::Fluctuation => p.fluctuation = v,
            Self::Boost => p.boost = v,
            Self::WheelSpeedKmh => p.wheel_speed_kmh = v,
            Self::CarSpeedKmh => p.car_speed_kmh = v,
            Self::Gear => p.gear = v,
            Self::DistanceM => p.distance_m = v,
            Self::ConeAngleDeg => p.cone_angle_deg = v,
            Self::State => p.state = v,
            Self::Exhaustpop => p.exhaustpop = v,
            Self::Valve => p.valve = v,
            Self::Startup => p.startup = v,
            Self::Battery => p.battery = v,
            Self::SuspensionDamage => p.suspension_damage = v,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct EventParamSlewSlot {
    slot: SlewParamSlot,
    seek_up: f32,
    seek_down: f32,
    current: f32,
    initialized: bool,
}

/// Zero-RT-allocation linear parameter slewer matching FMOD Studio `PRMB` `seekSpeed` and
/// `seekSpeedDescending` (`fmodstudio.dll!0x180014e74`, `0.0` = instant jump).
#[derive(Debug, Clone, Default)]
struct EventParamSlewer {
    slots: Vec<EventParamSlewSlot>,
}

impl EventParamSlewer {
    fn from_event_seek_speeds(speeds: &[(String, f32, f32)]) -> Self {
        let mut slots = Vec::new();
        for (name, up, down) in speeds {
            let seek_up = sanitize_f32(*up, 0.0).max(0.0);
            let seek_down = sanitize_f32(*down, 0.0).max(0.0);
            if seek_up <= 0.0 && seek_down <= 0.0 {
                continue;
            }
            if let Some(slot) = SlewParamSlot::from_name_lower(&name.to_ascii_lowercase())
                && !slots.iter().any(|s: &EventParamSlewSlot| s.slot == slot)
            {
                slots.push(EventParamSlewSlot {
                    slot,
                    seek_up,
                    seek_down,
                    current: 0.0,
                    initialized: false,
                });
            }
        }
        Self { slots }
    }

    fn reset(&mut self) {
        for s in &mut self.slots {
            s.current = 0.0;
            s.initialized = false;
        }
    }

    #[inline]
    fn slew(&mut self, mut p: FmodEvalParams, dt: f32) -> FmodEvalParams {
        if self.slots.is_empty() {
            return p;
        }
        let step_dt = if dt.is_finite() && dt > 0.0 { dt } else { 0.0 };
        for s in &mut self.slots {
            let target = sanitize_f32(s.slot.get(&p), s.current);
            if !s.initialized || step_dt <= 0.0 {
                s.current = target;
                s.initialized = true;
            } else if target > s.current {
                if s.seek_up > 0.0 {
                    s.current = (s.current + s.seek_up * step_dt).min(target);
                } else {
                    s.current = target;
                }
            } else if target < s.current {
                if s.seek_down > 0.0 {
                    s.current = (s.current - s.seek_down * step_dt).max(target);
                } else {
                    s.current = target;
                }
            }
            s.slot.set(&mut p, s.current);
        }
        p
    }

    /// Applies already-initialized slewed values onto `p` (without advancing time), or
    /// initializes cold slots from `p` so standalone triggers without prior ticks use `p`.
    #[inline]
    fn apply_current_or_init(&mut self, mut p: FmodEvalParams) -> FmodEvalParams {
        for s in &mut self.slots {
            if !s.initialized {
                s.current = sanitize_f32(s.slot.get(&p), 0.0);
                s.initialized = true;
            }
            s.slot.set(&mut p, s.current);
        }
        p
    }

    /// Writes currently tracked slewed slot values onto `p` (zero RT allocs).
    #[inline]
    fn apply_current_slots(&self, p: &mut FmodEvalParams) {
        for s in &self.slots {
            if s.initialized {
                s.slot.set(p, s.current);
            }
        }
    }
}

/// Evaluable continuous FMOD Studio event (e.g. `event:/engine_int`, `event:/wheel`, `event:/ignition`).
#[derive(Debug, Clone)]
pub struct FmodContinuousEvent {
    pub fluctuation_length_s: f32,
    pub fluctuation: f32,
    layers: Vec<FmodVoiceLayer>,
    tracks: Vec<FmodRuntimeBus>,
    returns: Vec<FmodRuntimeBus>,
    master_pre_dsp: StereoBusDspChain,
    master_post_dsp: StereoBusDspChain,
    modulators: EventModulatorRuntime,
    param_slewer: EventParamSlewer,
    // Pre-allocated RT bus accumulators (zero per-sample allocations)
    track_acc: Vec<[f32; 2]>,
    return_acc: Vec<[f32; 2]>,
}

impl FmodContinuousEvent {
    /// True iff any bus or master DSP chain on this event contains an active 3D surround `Pan`
    /// (`BEFB 27`, `mode == 2 && pan_blend > 0.0`, `A3b-O6-2`, `R1-A3b-4`).
    #[must_use]
    pub fn has_active_3d_pan(&self) -> bool {
        self.master_pre_dsp.has_active_3d_pan()
            || self.master_post_dsp.has_active_3d_pan()
            || self.tracks.iter().any(FmodRuntimeBus::has_active_3d_pan)
            || self.returns.iter().any(FmodRuntimeBus::has_active_3d_pan)
    }

    /// True iff this event's master bus contains an active `FMOD_DSP_PAN_MODE_MONO` (`mode == 0`)
    /// output panner (`fmodstudio.dll!0x1800649f6`, `R1-A3b-2`).
    #[must_use]
    pub fn has_mono_output_pan(&self) -> bool {
        self.master_pre_dsp.has_mono_output_pan() || self.master_post_dsp.has_mono_output_pan()
    }

    /// Compiles an `FmodEventGraph` into a ready-to-render continuous event with full `GBUS` ->
    /// `RBUS` -> `MBUS`/`IBUS` routing prepared for `sample_rate`.
    #[must_use]
    pub fn from_graph(
        ev: &FmodEventGraph,
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        Self::from_graph_with_modulators(ev, &[], &[], pool, sample_rate)
    }

    /// Compiles an `FmodEventGraph` together with its bank-parsed `MODU` modulators (`A1-O1-3`)
    /// and extra `PROP` curves (`A1-O1-4`), pre-allocating all RT state.
    #[must_use]
    pub fn from_graph_with_modulators(
        ev: &FmodEventGraph,
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        Self::from_graph_with_extras(ev, mod_bindings, extra_curves, &[], &[], pool, sample_rate)
    }

    /// Compiles an `FmodEventGraph` together with modulators, extra curves, `PLST` play modes,
    /// and child sample curves (`A3b-O1-8`).
    #[must_use]
    pub fn from_graph_with_extras(
        ev: &FmodEventGraph,
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
        playlist_modes: &[FmodPlaylistPlayMode],
        sample_curves: &[FmodSamplePropCurve],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        let sr = normalize_sample_rate(sample_rate);
        // Always sort returns topologically so synthetic or bank-parsed acyclic return chains (`A -> B`)
        // execute upstream producers strictly before downstream targets.
        let sorted_returns = topological_sort_returns(ev.return_buses.clone());
        let return_index: HashMap<FmodGuid, usize> = sorted_returns
            .iter()
            .enumerate()
            .map(|(i, b)| (b.guid, i))
            .collect();
        let track_index: HashMap<FmodGuid, usize> = ev
            .track_buses
            .iter()
            .enumerate()
            .map(|(i, b)| (b.guid, i))
            .collect();

        let mut layers = Vec::new();
        for (idx, inst) in ev.instruments.iter().enumerate() {
            let mode = playlist_modes
                .get(idx)
                .copied()
                .unwrap_or(if inst.is_playlist {
                    FmodPlaylistPlayMode::Shuffle
                } else {
                    FmodPlaylistPlayMode::Random
                });
            if let Some(layer) =
                FmodVoiceLayer::from_instrument(inst, mode, sample_curves, pool, &track_index, idx)
            {
                layers.push(layer);
            }
        }
        if layers.is_empty() {
            return None;
        }

        let tracks: Vec<FmodRuntimeBus> = ev
            .track_buses
            .iter()
            .map(|n| FmodRuntimeBus::from_node(n, &return_index, sr))
            .collect();
        let returns: Vec<FmodRuntimeBus> = sorted_returns
            .iter()
            .map(|n| FmodRuntimeBus::from_node(n, &return_index, sr))
            .collect();

        // Support synthetic graphs that only populate `ev.bus_effects` without splitting pre/post.
        let (master_pre_dsp, master_post_dsp) =
            if ev.master_pre_effects.is_empty() && ev.master_post_effects.is_empty() {
                (
                    StereoBusDspChain::default(),
                    StereoBusDspChain::from_effects_for_sr(&ev.bus_effects, sr),
                )
            } else {
                (
                    StereoBusDspChain::from_effects_for_sr(&ev.master_pre_effects, sr),
                    StereoBusDspChain::from_effects_for_sr(&ev.master_post_effects, sr),
                )
            };

        let track_acc = vec![[0.0; 2]; tracks.len()];
        let return_acc = vec![[0.0; 2]; returns.len()];
        let modulators = EventModulatorRuntime::from_bindings(mod_bindings, extra_curves);
        let param_slewer = EventParamSlewer::from_event_seek_speeds(&ev.param_seek_speeds);

        Some(Self {
            fluctuation_length_s: sanitize_f32(ev.fluctuation_length_s, 0.0).max(0.0),
            fluctuation: 0.0,
            layers,
            tracks,
            returns,
            master_pre_dsp,
            master_post_dsp,
            modulators,
            param_slewer,
            track_acc,
            return_acc,
        })
    }

    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        for t in &mut self.tracks {
            t.prepare(sr);
        }
        for r in &mut self.returns {
            r.prepare(sr);
        }
        self.master_pre_dsp.prepare(sr);
        self.master_post_dsp.prepare(sr);
    }

    pub fn reset(&mut self) {
        self.fluctuation = 0.0;
        for layer in &mut self.layers {
            layer.reset();
        }
        for t in &mut self.tracks {
            t.reset();
        }
        for r in &mut self.returns {
            r.reset();
        }
        self.master_pre_dsp.reset();
        self.master_post_dsp.reset();
        self.modulators.reset();
        self.param_slewer.reset();
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
    }

    #[must_use]
    pub fn layer_count(&self) -> usize {
        self.layers.len()
    }

    #[must_use]
    pub fn first_layer_phase(&self) -> f64 {
        self.layers.first().map_or(0.0, |l| l.phase)
    }

    #[must_use]
    pub fn dsp_stage_count(&self) -> usize {
        let bus_stages: usize = self
            .tracks
            .iter()
            .chain(&self.returns)
            .map(FmodRuntimeBus::stage_count)
            .sum();
        bus_stages + self.master_pre_dsp.stage_count() + self.master_post_dsp.stage_count()
    }

    pub fn update_targets(&mut self, p: FmodEvalParams) {
        self.update_targets_with_dt(p, 0.0);
    }

    /// Updates continuous event voice/bus/DSP targets with per-event `PRMB` linear parameter
    /// slewing over elapsed control-block `dt` seconds (`dt <= 0.0` snaps immediately).
    pub fn update_targets_with_dt(&mut self, mut p: FmodEvalParams, dt: f32) {
        p.fluctuation = self.fluctuation;
        let p = self.param_slewer.slew(p, dt);
        self.modulators.update_params(&p);
        for layer in &mut self.layers {
            layer.update_targets(&p, &mut self.modulators);
        }
        for t in &mut self.tracks {
            t.update_gains(&p);
        }
        for r in &mut self.returns {
            r.update_gains(&p);
        }
        self.master_pre_dsp.update_params(|name| p.get(name));
        self.master_post_dsp.update_params(|name| p.get(name));
    }

    /// Renders one stereo sample `(L, R)` through the full track -> return -> master DSP graph.
    pub fn next_stereo_sample(
        &mut self,
        out_sample_rate: f32,
        alpha: f32,
        doppler_pitch: f32,
    ) -> (f32, f32) {
        let sr = normalize_sample_rate(out_sample_rate);
        let (mod_gain, mod_pitch, doppler_scale) = self.modulators.step_continuous(sr);
        let scaled_doppler = (1.0 + (doppler_pitch - 1.0) * doppler_scale).clamp(0.5, 2.0);
        let eff_pitch = scaled_doppler * mod_pitch;
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
        let mut master = [0.0f32; 2];

        for layer in &mut self.layers {
            let gate_active = layer.prev_gate_open && layer.prob_passed;
            let active_si = layer.active_sample_idx();
            let was_releasing = !gate_active
                && self
                    .modulators
                    .has_active_layer_release(layer.instrument_index, active_si);
            let (l_mod_gain, l_mod_pitch) = self.modulators.step_layer_mod(
                layer.instrument_index,
                active_si,
                gate_active,
                sr,
            );
            let still_releasing = self
                .modulators
                .has_active_layer_release(layer.instrument_index, active_si);
            if !gate_active && !still_releasing {
                layer.target_gain = 0.0;
                // `REG-A3b-2`: cut layer cleanly when AHDSR release finishes (even if `final_db > -79.5`)
                // and immediately re-arm finite instruments for the next rising edge.
                if was_releasing {
                    layer.smooth_gain = 0.0;
                    if layer.loop_count >= 0 {
                        layer.finite_state = FinitePlaybackState::Armed;
                        layer.phase = 0.0;
                    }
                }
            }
            let (l, r) = layer.next_stereo_sample_with_mods(
                sr,
                alpha,
                eff_pitch,
                l_mod_gain,
                l_mod_pitch,
                gate_active,
                Some(&mut self.modulators),
            );
            if let Some(ti) = layer.output_track {
                self.track_acc[ti][0] += l;
                self.track_acc[ti][1] += r;
            } else {
                master[0] += l;
                master[1] += r;
            }
        }

        // Execute each track bus (`GBUS`) preserving exact authored pre/post-fader DSP & send order.
        for (ti, track) in self.tracks.iter_mut().enumerate() {
            let (pl, pr) = track.process_stereo(
                self.track_acc[ti][0],
                self.track_acc[ti][1],
                sr,
                &mut self.return_acc,
                None,
            );
            master[0] += pl;
            master[1] += pr;
        }

        // Execute reachable return buses (`RBUS`) in dependency-sorted topological order.
        for (ri, rbus) in self.returns.iter_mut().enumerate() {
            let (pl, pr) = rbus.process_stereo(
                self.return_acc[ri][0],
                self.return_acc[ri][1],
                sr,
                &mut self.return_acc,
                Some(ri),
            );
            master[0] += pl;
            master[1] += pr;
        }

        let (ml, mr) = self.master_pre_dsp.process_stereo(master[0], master[1], sr);
        let (ol, or) = self.master_post_dsp.process_stereo(ml, mr, sr);
        (ol * mod_gain, or * mod_gain)
    }

    pub fn decay_fluctuation(&mut self, dt_s: f32) {
        if self.fluctuation_length_s > 1e-3 && self.fluctuation > 0.0 {
            self.fluctuation = (self.fluctuation - dt_s / self.fluctuation_length_s).max(0.0);
        } else {
            self.fluctuation = 0.0;
        }
    }
}

const MAX_DISCRETE_ACTIVE_VOICES: usize = 8;
/// Relative `f32` rounding safety guard (`4 ppm`) for `O(1)` sound upper-bound rejection:
/// wider than worst-case `f32` `powf`/mul error (`< 1.5 ppm`) so audible cues are never dropped.
const F32_UB_GUARD: f64 = 1.000_004;
/// Exact `f64` representation of `eval_gain`'s `1e-5_f32` hard audibility threshold.
const AUDIBLE_FLOOR_F64: f64 = 1e-5_f32 as f64;

#[inline]
fn f32_mul_guard(factor_count: usize) -> f64 {
    1.0 + (factor_count.saturating_sub(1) as f64) * f64::from(f32::EPSILON)
}

#[inline]
fn f32_sum_err(term_count: usize, abs_sum: f64) -> f64 {
    (term_count.saturating_sub(1) as f64) * f64::from(f32::EPSILON) * abs_sum + 1.0e-12
}

#[derive(Debug, Clone, Copy)]
enum UnsortedInterval {
    Const(f32),
    Seg(u32),
}

/// Exact `O(log K)` evaluation index for unsorted curves or maps (including tables with `NaN` or
/// `±Inf` knot coordinates), built once at load time in `O(K log K)` via a linear prefix-claim
/// sweep over sorted finite knots. Bit-for-bit identical to sequential `FmodCurve::eval` /
/// `FmodMap::eval` on every `f32` input.
#[derive(Debug, Clone)]
struct UnsortedLookup {
    /// Sorted unique finite knot `x` coordinates (`len == M`).
    xs: Vec<f32>,
    /// Exact return value at `x == xs[k]` (`len == M`).
    knot_y: Vec<f32>,
    /// Action on open intervals `(-Inf, xs[0])`, `(xs[0], xs[1])`, ..., `(xs[M-1], +Inf)` (`len == M + 1`).
    open_action: Vec<UnsortedInterval>,
}

impl UnsortedLookup {
    fn for_curve(curve: &rbr_formats::fmod_studio::FmodCurve) -> Option<Self> {
        let pts = &curve.points;
        if pts.len() < 2 {
            return None;
        }
        let first_x = pts[0].x;
        let last_x = pts[pts.len() - 1].x;
        let first_y = pts[0].y;
        let last_y = pts[pts.len() - 1].y;
        // If `first_x == +Inf` or `last_x == -Inf` or finite `first_x > last_x`, one of the two
        // early exits (`x < first_x` / `x > last_x`) always fires for every finite `x`.
        if first_x == f32::INFINITY
            || last_x == f32::NEG_INFINITY
            || (first_x.is_finite() && last_x.is_finite() && first_x > last_x)
        {
            return Some(Self {
                xs: Vec::new(),
                knot_y: Vec::new(),
                open_action: Vec::new(),
            });
        }
        let mut xs: Vec<f32> = pts.iter().filter_map(|p| p.x.is_finite().then_some(p.x)).collect();
        xs.sort_unstable_by(f32::total_cmp);
        xs.dedup();
        let m = xs.len();

        let (mut knot_p, mut open_p) = if first_x.is_finite() {
            let fi = xs.partition_point(|&v| v < first_x);
            (fi, fi + 1)
        } else {
            (0, 0)
        };
        let (last_knot_end, last_open_end) = if last_x.is_finite() {
            let li = xs.partition_point(|&v| v < last_x);
            (li + 1, li + 1)
        } else {
            (m, m + 1)
        };

        let mut knot_y = vec![last_y; m];
        for slot in &mut knot_y[..knot_p.min(m)] {
            *slot = first_y;
        }
        let mut open_action = vec![UnsortedInterval::Const(last_y); m + 1];
        for slot in &mut open_action[..open_p.min(m + 1)] {
            *slot = UnsortedInterval::Const(first_y);
        }

        for i in 0..pts.len() - 1 {
            let p0 = pts[i];
            let p1 = pts[i + 1];
            if p1.x.is_nan() || p1.x == f32::NEG_INFINITY {
                continue;
            }
            let dx = p1.x - p0.x;
            if p1.x == f32::INFINITY {
                if last_open_end > open_p {
                    for slot in &mut open_action[open_p..last_open_end] {
                        *slot = UnsortedInterval::Seg(i as u32);
                    }
                }
                if knot_p < last_knot_end {
                    for k in knot_p..last_knot_end {
                        knot_y[k] = if xs[k] == p0.x {
                            p0.y
                        } else {
                            curve.eval_segment(i, xs[k])
                        };
                    }
                }
                break;
            }

            let r = xs.partition_point(|&v| v < p1.x);
            let open_end = (r + 1).min(last_open_end);
            if open_end > open_p {
                let act = if dx <= 0.0 {
                    UnsortedInterval::Const(p0.y)
                } else {
                    UnsortedInterval::Seg(i as u32)
                };
                for slot in &mut open_action[open_p..open_end] {
                    *slot = act;
                }
                open_p = open_end;
            }

            if r >= knot_p && knot_p < last_knot_end {
                let strict_end = r.min(last_knot_end);
                for k in knot_p..strict_end {
                    knot_y[k] = if dx <= 0.0 || xs[k] == p0.x {
                        p0.y
                    } else {
                        curve.eval_segment(i, xs[k])
                    };
                }
                knot_p = strict_end;
                if r == knot_p && r < last_knot_end {
                    if dx <= 0.0 {
                        let cont = pts
                            .get(i + 2)
                            .is_some_and(|p2| p2.x <= p1.x && xs[r] >= p0.x);
                        if !cont {
                            knot_y[r] = if xs[r] < p0.x { p0.y } else { p1.y };
                            knot_p = r + 1;
                        }
                    } else {
                        let cont = pts.get(i + 2).is_some_and(|p2| p2.x <= p1.x);
                        if !cont {
                            knot_y[r] = p1.y;
                            knot_p = r + 1;
                        }
                    }
                }
            }
        }
        Some(Self {
            xs,
            knot_y,
            open_action,
        })
    }

    fn for_map(map: &rbr_formats::fmod_studio::FmodMap) -> Option<Self> {
        let pts = &map.points;
        if pts.len() < 2 {
            return None;
        }
        let first_x = pts[0].0;
        let last_x = pts[pts.len() - 1].0;
        let first_y = pts[0].1;
        let last_y = pts[pts.len() - 1].1;
        if first_x == f32::INFINITY
            || last_x == f32::NEG_INFINITY
            || (first_x.is_finite() && last_x.is_finite() && first_x > last_x)
        {
            return Some(Self {
                xs: Vec::new(),
                knot_y: Vec::new(),
                open_action: Vec::new(),
            });
        }
        let mut xs: Vec<f32> = pts.iter().filter_map(|&(x, _)| x.is_finite().then_some(x)).collect();
        xs.sort_unstable_by(f32::total_cmp);
        xs.dedup();
        let m = xs.len();

        let (mut knot_p, mut open_p) = if first_x.is_finite() {
            let fi = xs.partition_point(|&v| v < first_x);
            (fi, fi + 1)
        } else {
            (0, 0)
        };
        let (last_knot_end, last_open_end) = if last_x.is_finite() {
            let li = xs.partition_point(|&v| v < last_x);
            (li + 1, li + 1)
        } else {
            (m, m + 1)
        };

        let mut knot_y = vec![last_y; m];
        for slot in &mut knot_y[..knot_p.min(m)] {
            *slot = first_y;
        }
        let mut open_action = vec![UnsortedInterval::Const(last_y); m + 1];
        for slot in &mut open_action[..open_p.min(m + 1)] {
            *slot = UnsortedInterval::Const(first_y);
        }

        for i in 0..pts.len() - 1 {
            let (x0, y0) = pts[i];
            let (x1, y1) = pts[i + 1];
            if x1.is_nan() || x1 == f32::NEG_INFINITY {
                continue;
            }
            let dx = x1 - x0;
            if x1 == f32::INFINITY {
                if last_open_end > open_p {
                    for slot in &mut open_action[open_p..last_open_end] {
                        *slot = UnsortedInterval::Seg(i as u32);
                    }
                }
                if knot_p < last_knot_end {
                    for k in knot_p..last_knot_end {
                        knot_y[k] = if xs[k] == x0 {
                            y0
                        } else {
                            map.eval_segment(i, xs[k])
                        };
                    }
                }
                break;
            }

            let r = xs.partition_point(|&v| v < x1);
            let open_end = (r + 1).min(last_open_end);
            if open_end > open_p {
                let act = if dx <= 0.0 {
                    UnsortedInterval::Const(y0)
                } else {
                    UnsortedInterval::Seg(i as u32)
                };
                for slot in &mut open_action[open_p..open_end] {
                    *slot = act;
                }
                open_p = open_end;
            }

            if r >= knot_p && knot_p < last_knot_end {
                let strict_end = r.min(last_knot_end);
                for k in knot_p..strict_end {
                    knot_y[k] = if dx <= 0.0 || xs[k] == x0 {
                        y0
                    } else {
                        map.eval_segment(i, xs[k])
                    };
                }
                knot_p = strict_end;
                if r == knot_p && r < last_knot_end {
                    if dx <= 0.0 {
                        let cont = pts
                            .get(i + 2)
                            .is_some_and(|&(x2, _)| x2 <= x1 && xs[r] >= x0);
                        if !cont {
                            knot_y[r] = if xs[r] < x0 { y0 } else { y1 };
                            knot_p = r + 1;
                        }
                    } else {
                        let cont = pts.get(i + 2).is_some_and(|&(x2, _)| x2 <= x1);
                        if !cont {
                            knot_y[r] = y1;
                            knot_p = r + 1;
                        }
                    }
                }
            }
        }
        Some(Self {
            xs,
            knot_y,
            open_action,
        })
    }

    #[inline]
    fn eval_curve(&self, curve: &rbr_formats::fmod_studio::FmodCurve, x: f32) -> f32 {
        let pts = &curve.points;
        if pts.is_empty() {
            return 0.0;
        }
        if !x.is_finite() {
            return pts[0].y;
        }
        if pts.len() == 1 || x < pts[0].x {
            return pts[0].y;
        }
        let last = pts[pts.len() - 1];
        if x > last.x {
            return last.y;
        }
        let pos = self.xs.partition_point(|&v| v < x);
        if pos < self.xs.len() && self.xs[pos] == x {
            return self.knot_y[pos];
        }
        let Some(&action) = self.open_action.get(pos) else {
            return last.y;
        };
        match action {
            UnsortedInterval::Const(y) => y,
            UnsortedInterval::Seg(i) => curve.eval_segment(i as usize, x),
        }
    }

    #[inline]
    fn eval_map(&self, map: &rbr_formats::fmod_studio::FmodMap, x: f32) -> f32 {
        let pts = &map.points;
        if pts.is_empty() {
            return if x.is_finite() { x } else { 0.0 };
        }
        if !x.is_finite() {
            return pts[0].1;
        }
        if pts.len() == 1 || x < pts[0].0 {
            return pts[0].1;
        }
        let last = pts[pts.len() - 1];
        if x > last.0 {
            return last.1;
        }
        let pos = self.xs.partition_point(|&v| v < x);
        if pos < self.xs.len() && self.xs[pos] == x {
            return self.knot_y[pos];
        }
        let Some(&action) = self.open_action.get(pos) else {
            return last.1;
        };
        match action {
            UnsortedInterval::Const(y) => y,
            UnsortedInterval::Seg(i) => map.eval_segment(i as usize, x),
        }
    }
}

/// Exact `f32` maximum of `map.eval_segment(i, x)` over the open segment `(x0, x1)` (capturing
/// IEEE-754 `y0 + (y1 - y0) * t` overshoot past `max(y0, y1)` and mixed finite/overflow segments
/// without inflating wholly-overflowing intervals to `f32::MAX`).
#[inline]
fn map_seg_interior_max(map: &rbr_formats::fmod_studio::FmodMap, i: usize) -> f32 {
    let (x0, y0) = map.points[i];
    let (x1, y1) = map.points[i + 1];
    if !x0.is_finite() || !x1.is_finite() || x1 <= x0 || !y0.is_finite() || !y1.is_finite() {
        return f32::NEG_INFINITY;
    }
    let dy = y1 - y0;
    if !dy.is_finite() {
        // When `dy = ±Inf`, `y0 + dy * t` is `NaN` (`t == 0`) or `±Inf` (`t > 0`) — never finite.
        return f32::NEG_INFINITY;
    }
    let x_lo = next_up_f32(x0);
    let x_hi = next_down_f32(x1);
    if x_lo > x_hi {
        return f32::NEG_INFINITY;
    }
    let a = map.eval_segment(i, x_lo);
    let b = map.eval_segment(i, x_hi);
    match (a.is_finite(), b.is_finite()) {
        (true, true) => a.max(b),
        (true, false) => if b == f32::INFINITY { f32::MAX } else { a },
        (false, true) => if a == f32::INFINITY { f32::MAX } else { b },
        (false, false) => f32::NEG_INFINITY,
    }
}

/// Sound global upper bound across all reachable outputs of an `FmodMap` (knots + segment
/// interpolation endpoints).
fn map_global_upper_bound(map: &rbr_formats::fmod_studio::FmodMap) -> f32 {
    let mut best = map
        .points
        .iter()
        .filter_map(|&(_, y)| y.is_finite().then_some(y))
        .fold(f32::NEG_INFINITY, f32::max);
    for i in 0..map.points.len().saturating_sub(1) {
        best = best.max(map_seg_interior_max(map, i));
    }
    best
}

/// Sound global upper bound across all reachable outputs of an unmapped `FmodCurve` (knots +
/// IEEE-754 `p0.y + (p1.y - p0.y) * u` interpolation overshoot/overflow on every finite-y segment).
fn curve_global_upper_bound(curve: &rbr_formats::fmod_studio::FmodCurve) -> f32 {
    let mut best = curve
        .points
        .iter()
        .filter_map(|p| p.y.is_finite().then_some(p.y))
        .fold(f32::NEG_INFINITY, f32::max);
    for w in curve.points.windows(2) {
        let (y0, y1) = (w[0].y, w[1].y);
        if !y0.is_finite() || !y1.is_finite() {
            continue;
        }
        let dy = y1 - y0;
        if !dy.is_finite() {
            if y1 > y0 {
                return f32::MAX;
            }
            continue;
        }
        // For any `u in [0, 1]`, `fl(y0 + fl(dy * u)) <= max(y0, fl(y0 + dy))` by IEEE-754 monotonicity.
        let end = y0 + dy;
        if end.is_finite() {
            best = best.max(end);
        } else if dy > 0.0 {
            return f32::MAX;
        }
    }
    best
}

/// Compiled automation curve evaluating in `O(log K)` for BOTH sorted and unsorted knot tables
/// (including curves/maps with `NaN`/`±Inf` coordinates) while preserving bit-for-bit identical
/// sequential scan semantics (Sol R8 #4, R13 #6, R14 #5).
#[derive(Debug, Clone)]
struct CompiledBoundCurve {
    inner: FmodBoundCurve,
    curve_sorted: bool,
    map_sorted: bool,
    /// `O(1)` fast-path flag: true iff every active segment `pts[i] -> pts[i + 1]` has finite
    /// `(x, y, dx, dy)` and non-NaN `p0.shape` (remember `±Inf` shapes clamp cleanly to `±1.0`).
    all_segments_well_behaved: bool,
    /// Cached global finite upper bound (`f32::NEG_INFINITY` if none), making fallback `O(1)`.
    cached_global_ub: f32,
    curve_unsorted: Option<UnsortedLookup>,
    map_unsorted: Option<UnsortedLookup>,
}

impl CompiledBoundCurve {
    fn from_bound(inner: FmodBoundCurve) -> Self {
        let curve_sorted = inner.curve.is_sorted_x();
        let map_sorted = inner
            .map
            .as_ref()
            .is_some_and(rbr_formats::fmod_studio::FmodMap::is_sorted_x);
        let all_segments_well_behaved = inner.curve.points.windows(2).all(|w| {
            let (p0, p1) = (w[0], w[1]);
            p0.x.is_finite()
                && p1.x.is_finite()
                && p0.y.is_finite()
                && p1.y.is_finite()
                && !p0.shape.is_nan()
                && (p1.x - p0.x).is_finite()
                && (p1.y - p0.y).is_finite()
        });
        let cached_global_ub = if let Some(m) = &inner.map
            && !m.points.is_empty()
        {
            map_global_upper_bound(m)
        } else {
            curve_global_upper_bound(&inner.curve)
        };
        let curve_unsorted = if !curve_sorted {
            UnsortedLookup::for_curve(&inner.curve)
        } else {
            None
        };
        let map_unsorted = if !map_sorted {
            inner.map.as_ref().and_then(UnsortedLookup::for_map)
        } else {
            None
        };
        Self {
            inner,
            curve_sorted,
            map_sorted,
            all_segments_well_behaved,
            cached_global_ub,
            curve_unsorted,
            map_unsorted,
        }
    }

    /// True iff the single active piece evaluated across the knot-free open interval containing
    /// `x_lo` is either constant or a well-behaved segment (finite `(x, y, dx, dy)` and non-NaN
    /// `p0.shape`, matching `apply_fmod_curve_shape`'s `.clamp(-1.0, 1.0)` on `±Inf`), so interior
    /// `NaN` (`point_type == 1` with `shape = NaN`) cannot hide behind finite limits, while unused
    /// terminal `NaN` shapes or clamped `±Inf` shapes never defeat disjoint-support rejection
    /// (Sol R14 #3a, R15 #2, R16 #2). Runs in `O(1)` for well-behaved curves, `O(log K)` otherwise.
    #[inline]
    fn active_piece_well_behaved(&self, x_lo: f32) -> bool {
        if self.all_segments_well_behaved {
            return true;
        }
        let pts = &self.inner.curve.points;
        if pts.len() <= 1 || !x_lo.is_finite() || x_lo < pts[0].x {
            return true;
        }
        let last = pts[pts.len() - 1];
        let seg_idx = if self.curve_sorted {
            if x_lo >= last.x {
                return true;
            }
            let hi = pts.partition_point(|p| p.x <= x_lo);
            if hi == 0 || hi >= pts.len() {
                return true;
            }
            hi - 1
        } else {
            if x_lo > last.x {
                return true;
            }
            let Some(idx) = &self.curve_unsorted else {
                return false;
            };
            let pos = idx.xs.partition_point(|&v| v < x_lo);
            if pos < idx.xs.len() && idx.xs[pos] == x_lo {
                return true;
            }
            match idx.open_action.get(pos) {
                Some(&UnsortedInterval::Seg(i)) => i as usize,
                _ => return true,
            }
        };
        let p0 = pts[seg_idx];
        let p1 = pts[seg_idx + 1];
        p0.x.is_finite()
            && p1.x.is_finite()
            && p0.y.is_finite()
            && p1.y.is_finite()
            && !p0.shape.is_nan()
            && (p1.x - p0.x).is_finite()
            && (p1.y - p0.y).is_finite()
    }

    #[inline]
    fn param_name(&self) -> &str {
        &self.inner.param_name
    }

    #[inline]
    fn eval_raw(&self, x: f32) -> f32 {
        if self.curve_sorted {
            self.inner.curve.eval_sorted(x)
        } else if let Some(idx) = &self.curve_unsorted {
            idx.eval_curve(&self.inner.curve, x)
        } else {
            self.inner.curve.eval(x)
        }
    }

    #[inline]
    fn eval(&self, x: f32) -> f32 {
        let raw = self.eval_raw(x);
        match &self.inner.map {
            Some(m) if self.map_sorted => m.eval_sorted(raw),
            Some(m) => {
                if let Some(idx) = &self.map_unsorted {
                    idx.eval_map(m, raw)
                } else {
                    m.eval(raw)
                }
            }
            None => raw,
        }
    }

    /// Cached `O(1)` sound global upper bound across all finite curve/map outputs (including `f32`
    /// interpolation overshoot on both curves and maps, plus fallback).
    #[inline]
    fn global_upper_bound(&self, fallback: f32) -> f32 {
        if self.cached_global_ub.is_finite() {
            self.cached_global_ub
        } else {
            fallback
        }
    }

    /// If `[x_lo, x_hi]` lies inside a single finite linear (`shape == 0`) piece of a sorted,
    /// unmapped curve, returns `Some((y_lo_exact_f64, y_hi_exact_f64, max_f32_abs_err))` such that
    /// `|eval_f32(x) - (y_lo + (y_hi - y_lo) * s)| <= max_f32_abs_err` for all `x in [x_lo, x_hi]`,
    /// including subnormal ordinates.
    fn linear_segment_f64(&self, x_lo: f32, x_hi: f32) -> Option<(f64, f64, f64)> {
        if !self.curve_sorted || self.inner.map.is_some() {
            return None;
        }
        let pts = &self.inner.curve.points;
        if pts.is_empty() {
            return Some((0.0, 0.0, 0.0));
        }
        if pts.len() == 1 || x_hi < pts[0].x {
            let y = pts[0].y;
            return y.is_finite().then_some((f64::from(y), f64::from(y), 0.0));
        }
        let last = pts[pts.len() - 1];
        if x_lo >= last.x {
            let y = last.y;
            return y.is_finite().then_some((f64::from(y), f64::from(y), 0.0));
        }
        let hi = pts.partition_point(|p| p.x <= x_lo);
        if hi == 0 || hi >= pts.len() {
            return None;
        }
        let p0 = pts[hi - 1];
        let p1 = pts[hi];
        if x_lo < p0.x || x_hi > p1.x || p0.shape.abs() >= 1e-4 || !p0.shape.is_finite() {
            return None;
        }
        let dx_f32 = p1.x - p0.x;
        let dy_f32 = p1.y - p0.y;
        if !dx_f32.is_finite()
            || dx_f32 <= 0.0
            || !p0.y.is_finite()
            || !p1.y.is_finite()
            || !dy_f32.is_finite()
        {
            return None;
        }
        let dx = f64::from(p1.x) - f64::from(p0.x);
        let dy = f64::from(p1.y) - f64::from(p0.y);
        let t0 = ((f64::from(x_lo) - f64::from(p0.x)) / dx).clamp(0.0, 1.0);
        let t1 = ((f64::from(x_hi) - f64::from(p0.x)) / dx).clamp(0.0, 1.0);
        let y0 = f64::from(p0.y) + dy * t0;
        let y1 = f64::from(p0.y) + dy * t1;
        // Exact IEEE-754 worst-case error of `fl(p0.y + fl(fl(p1.y - p0.y) * fl(fl(x - p0.x) / fl(p1.x - p0.x))))`
        // over `t in [0, 1]`, plus `f32::MIN_POSITIVE` to enclose all subnormal ordinates.
        let m = f64::from(p0.y).abs().max(f64::from(p1.y).abs());
        let err = 8.0 * f64::from(f32::EPSILON) * m + f64::from(f32::MIN_POSITIVE);
        Some((y0, y1, err))
    }
}

#[derive(Debug, Clone)]
struct CompiledGainPath {
    base_volume_db: f32,
    volume_db_curves: Vec<CompiledBoundCurve>,
}

impl CompiledGainPath {
    fn from_path(path: &FmodGainPath) -> Self {
        Self {
            base_volume_db: path.base_volume_db,
            volume_db_curves: path
                .volume_db_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect(),
        }
    }
}

#[derive(Debug, Clone)]
struct DiscreteRuntimeInstrument {
    /// Original index inside `FmodEventGraph::instruments` (`A3-R2-1`) so modulator/extra-curve
    /// bindings remain aligned even if an earlier instrument had no decoded PCM in `pool`.
    instrument_index: usize,
    variants: Vec<FmodPlaylistVariant>,
    play_mode: FmodPlaylistPlayMode,
    seq_cursor: usize,
    shuffle_used_mask: u64,
    last_picked: Option<usize>,
    range_gates: Vec<(String, f32, f32, bool)>,
    probability_pct: f32,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    fade_curves: Vec<CompiledBoundCurve>,
    volume_db_curves: Vec<CompiledBoundCurve>,
    gain_paths: Vec<CompiledGainPath>,
    output_track: Option<usize>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<CompiledBoundCurve>,
    /// Authored `INST+24` `loop_count` (`< 0` = infinite, `0` = single pass, `N > 0` = `N` repeats
    /// after Play #1 (`N + 1` total passes); `fmodstudio.dll!0x1800f762a`, `0x1800f5e0c..0x1800f5e8c`, `A3b-O7-1`).
    loop_count: i32,
    /// Authored `INST+28` bit 0 `cut` flag (`fmodstudio.dll!0x1800aa226`, `0x1800f6290..0x1800f63b9`, `A3b-O7-1`).
    cut: bool,
    /// Load-time `O(K log M)` sound upper bounds enabling strict `O(1)`, zero-allocation,
    /// zero-false-negative virtual-voice admission in `FmodDiscreteRuntime::trigger`.
    live_bounds: LiveUpperBounds,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LiveParam {
    Distance,
    ConeAngle,
    CarSpeed,
    Rpms,
}

impl LiveParam {
    const ALL: [Self; 4] = [
        Self::Distance,
        Self::ConeAngle,
        Self::CarSpeed,
        Self::Rpms,
    ];

    #[inline]
    const fn index(self) -> usize {
        match self {
            Self::Distance => 0,
            Self::ConeAngle => 1,
            Self::CarSpeed => 2,
            Self::Rpms => 3,
        }
    }

    #[inline]
    fn from_name(param_name_lower: &str) -> Option<Self> {
        match param_name_lower {
            "distance" => Some(Self::Distance),
            "event cone angle" => Some(Self::ConeAngle),
            // `A3b-O1-9`: `NgpFmodDaemon.exe` only feeds `"car_speed"` (`"speed"` is dead at `0.0`).
            "car_speed" => Some(Self::CarSpeed),
            "rpms" | "rpm" => Some(Self::Rpms),
            _ => None,
        }
    }

    #[inline]
    const fn range(self) -> (f32, f32) {
        match self {
            Self::Distance => (0.0, 1500.0),
            Self::ConeAngle => (0.0, 180.0),
            Self::CarSpeed => (0.0, 500.0),
            Self::Rpms => (0.0, 20_000.0),
        }
    }
}

#[inline]
fn next_up_f32(x: f32) -> f32 {
    if x.is_nan() || x == f32::INFINITY {
        return x;
    }
    if x == 0.0 {
        return f32::from_bits(1);
    }
    let bits = x.to_bits();
    if x > 0.0 {
        f32::from_bits(bits + 1)
    } else {
        f32::from_bits(bits - 1)
    }
}

#[inline]
fn next_down_f32(x: f32) -> f32 {
    -next_up_f32(-x)
}

/// Exact finite maximum of a monotonic evaluator over `[a, b]` on a single knot-free piece:
/// - Both finite -> `va.max(vb)`
/// - One finite and one `+Inf` -> `f32::MAX` (monotone interpolation crossed `f32::MAX`)
/// - Both `+Inf` (wholly overflowing interval, Sol R15 #3 & R16 #3) -> `f32::NEG_INFINITY`.
#[inline]
fn eval_monotone_pair_max<F: Fn(f32) -> f32>(eval: &F, a: f32, b: f32) -> f32 {
    if a > b {
        return f32::NEG_INFINITY;
    }
    let va = eval(a);
    let vb = eval(b);
    match (va.is_finite(), vb.is_finite()) {
        (true, true) => va.max(vb),
        (true, false) => if vb == f32::INFINITY { f32::MAX } else { va },
        (false, true) => if va == f32::INFINITY { f32::MAX } else { vb },
        (false, false) => f32::NEG_INFINITY,
    }
}

/// Temporary load-time `O(log M)` exact `f32` range-maximum index for BOTH sorted and unsorted
/// `FmodMap`s (using `UnsortedLookup` to project unsorted maps onto their exact sorted piecewise-
/// monotone partition, so unreachable unsorted suffixes never pollute bounds; Sol R16 #3).
struct MapRangeMax<'a> {
    map: &'a rbr_formats::fmod_studio::FmodMap,
    sorted: bool,
    unsorted_lookup: Option<&'a UnsortedLookup>,
    seg_size: usize,
    seg_tree: Vec<f32>,
    unsorted_max: f32,
}

impl<'a> MapRangeMax<'a> {
    fn new(
        map: &'a rbr_formats::fmod_studio::FmodMap,
        sorted: bool,
        unsorted_lookup: Option<&'a UnsortedLookup>,
    ) -> Self {
        if map.points.is_empty() {
            return Self {
                map,
                sorted,
                unsorted_lookup,
                seg_size: 0,
                seg_tree: Vec::new(),
                unsorted_max: f32::NEG_INFINITY,
            };
        }
        if sorted {
            let n = map.points.len();
            let seg_size = n.next_power_of_two();
            let mut seg_tree = vec![f32::NEG_INFINITY; seg_size * 2];
            for k in 0..n {
                let is_rightmost = k + 1 == n || map.points[k + 1].0 > map.points[k].0;
                let knot_y = if is_rightmost && map.points[k].1.is_finite() {
                    map.points[k].1
                } else {
                    f32::NEG_INFINITY
                };
                let prev_seg = if k > 0 {
                    map_seg_interior_max(map, k - 1)
                } else {
                    f32::NEG_INFINITY
                };
                seg_tree[seg_size + k] = knot_y.max(prev_seg);
            }
            for i in (1..seg_size).rev() {
                seg_tree[i] = seg_tree[i * 2].max(seg_tree[i * 2 + 1]);
            }
            return Self {
                map,
                sorted: true,
                unsorted_lookup: None,
                seg_size,
                seg_tree,
                unsorted_max: f32::NEG_INFINITY,
            };
        }
        if let Some(idx) = unsorted_lookup {
            let m = idx.xs.len();
            if m == 0 {
                return Self {
                    map,
                    sorted: false,
                    unsorted_lookup: Some(idx),
                    seg_size: 0,
                    seg_tree: Vec::new(),
                    unsorted_max: f32::NEG_INFINITY,
                };
            }
            let seg_size = m.next_power_of_two();
            let mut seg_tree = vec![f32::NEG_INFINITY; seg_size * 2];
            let eval = |x: f32| idx.eval_map(map, x);
            for k in 0..m {
                let kv = eval(idx.xs[k]);
                let knot_y = if kv.is_finite() { kv } else { f32::NEG_INFINITY };
                let prev_seg = if k > 0 {
                    eval_monotone_pair_max(&eval, next_up_f32(idx.xs[k - 1]), next_down_f32(idx.xs[k]))
                } else {
                    f32::NEG_INFINITY
                };
                seg_tree[seg_size + k] = knot_y.max(prev_seg);
            }
            for i in (1..seg_size).rev() {
                seg_tree[i] = seg_tree[i * 2].max(seg_tree[i * 2 + 1]);
            }
            return Self {
                map,
                sorted: false,
                unsorted_lookup: Some(idx),
                seg_size,
                seg_tree,
                unsorted_max: f32::NEG_INFINITY,
            };
        }
        Self {
            map,
            sorted: false,
            unsorted_lookup: None,
            seg_size: 0,
            seg_tree: Vec::new(),
            unsorted_max: map_global_upper_bound(map),
        }
    }

    fn query_range(&self, lo: usize, hi: usize) -> f32 {
        if lo >= hi || self.seg_size == 0 {
            return f32::NEG_INFINITY;
        }
        let mut l = lo + self.seg_size;
        let mut r = hi + self.seg_size;
        let mut best = f32::NEG_INFINITY;
        while l < r {
            if (l & 1) != 0 {
                best = best.max(self.seg_tree[l]);
                l += 1;
            }
            if (r & 1) != 0 {
                r -= 1;
                best = best.max(self.seg_tree[r]);
            }
            l >>= 1;
            r >>= 1;
        }
        best
    }

    fn upper_bound_over_sorted_axis<F: Fn(f32) -> f32, X: Fn(usize) -> f32>(
        &self,
        axis_len: usize,
        axis_x: X,
        idx_range: (usize, usize),
        y_range: (f32, f32),
        eval: F,
    ) -> f32 {
        let (lo_idx, hi_idx) = idx_range;
        let (ymin, ymax) = y_range;
        let mut best = f32::NEG_INFINITY;
        let observe = |best: &mut f32, x: f32| {
            let v = eval(x);
            if v.is_finite() {
                *best = best.max(v);
            }
        };
        observe(&mut best, ymin);
        observe(&mut best, ymax);
        if ymin >= ymax {
            return best;
        }
        if lo_idx == hi_idx || axis_len == 0 {
            best = best.max(eval_monotone_pair_max(&eval, next_up_f32(ymin), next_down_f32(ymax)));
            return best;
        }
        // Left partial segment `(ymin, x_{lo_idx})`.
        best = best.max(eval_monotone_pair_max(
            &eval,
            next_up_f32(ymin),
            next_down_f32(axis_x(lo_idx)),
        ));
        // Exact knot `x_{lo_idx}`.
        observe(&mut best, axis_x(lo_idx));
        // All complete interior segments `(x_{k-1}, x_k)` and knots `x_k` for `lo_idx < k < hi_idx`.
        best = best.max(self.query_range(lo_idx + 1, hi_idx));
        // Right partial segment `(x_{hi_idx - 1}, ymax)`.
        best = best.max(eval_monotone_pair_max(
            &eval,
            next_up_f32(axis_x(hi_idx - 1)),
            next_down_f32(ymax),
        ));
        best
    }

    /// Returns the exact sound `f32` upper bound on `map.eval(y)` for all `y in [ymin, ymax]` in `O(log M)`.
    fn upper_bound(&self, ymin: f32, ymax: f32) -> f32 {
        if self.map.points.is_empty() {
            return ymax;
        }
        if self.sorted {
            let lo_idx = self.map.points.partition_point(|&(mx, _)| mx <= ymin);
            let hi_idx = self.map.points.partition_point(|&(mx, _)| mx <= ymax);
            return self.upper_bound_over_sorted_axis(
                self.map.points.len(),
                |k| self.map.points[k].0,
                (lo_idx, hi_idx),
                (ymin, ymax),
                |x| self.map.eval_sorted(x),
            );
        }
        if let Some(idx) = self.unsorted_lookup {
            let lo_idx = idx.xs.partition_point(|&mx| mx <= ymin);
            let hi_idx = idx.xs.partition_point(|&mx| mx <= ymax);
            return self.upper_bound_over_sorted_axis(
                idx.xs.len(),
                |k| idx.xs[k],
                (lo_idx, hi_idx),
                (ymin, ymax),
                |x| idx.eval_map(self.map, x),
            );
        }
        self.unsorted_max
    }
}

/// Sound per-live-parameter upper bound over all reachable coordinates `[x_min, x_max]` where no
/// individual curve on this parameter forces a hard mute (`fade <= 1e-5` or single `vol <= -79.5`).
#[derive(Debug, Clone, Copy)]
struct LiveParamBound {
    max_fade: f64,
    max_db: f64,
    /// Upper bound on `sum |db_i|` across all curves of this live parameter on any non-dead
    /// coordinate (bounds worst-case `f32` summation reassociation error in `eval_gain`).
    max_abs_db: f64,
    /// Unclamped log-space (`dB`) upper bound on `20 * log10(fade(x)) + db(x)` across all non-dead
    /// segments. Composing in log space prevents transient `f64` underflow/overflow when large
    /// negative and positive dB groups cancel across parameters (Sol R14 #4).
    max_prod_db: f64,
}

impl Default for LiveParamBound {
    fn default() -> Self {
        Self {
            max_fade: 1.0,
            max_db: 0.0,
            max_abs_db: 0.0,
            max_prod_db: 0.0,
        }
    }
}

/// Load-time `O(K log M)` sound upper bounds for virtual-voice admission in `FmodDiscreteRuntime`.
///
/// Matches real FMOD Studio virtual-voice semantics:
/// - **Zero false negatives (sound over-approximation):** every eligible cue that can reach
///   `eval_gain > 1e-5` under any reachable `(distance, cone_angle, car_speed, rpms)` assignment
///   is guaranteed to be admitted as a virtual voice and render exact PCM on listener updates.
/// - **Strict `O(1)` RT admission:** evaluates in ~50 ns with zero heap allocations and zero loops
///   over curve knots or skylines, keeping even 32-command bursts well below the 0.667 ms budget.
/// - **Clean permanent-mute rejection:** rejects static mutes, fixed-parameter mutes, disjoint
///   same-parameter supports, stepped dead maps, and closed-throttle cues provably below `1e-5`.
#[derive(Debug, Clone, Default)]
struct LiveUpperBounds {
    has_any_live_param: bool,
    /// Per-variant combined `(instrument + variant)` live parameter bounds (`REG-A3b-4`):
    /// `None` iff no reachable coordinate on `lp` can pass all curves for that variant.
    variant_inst_bounds: Vec<[Option<LiveParamBound>; 4]>,
    /// For each `gain_paths[pi]`: `Some((sum_lp max_live_db, sum_lp max_live_abs_db))` (never
    /// rejecting finite subtotals `<= -79.5` because fixed curves/base may lift the combined route
    /// above `-79.5`), or `None` iff `base_volume_db <= -79.5` or some live parameter has no
    /// unmuted coordinate.
    path_live_ub: Vec<Option<(f64, f64)>>,
}

#[inline]
fn curve_segment_ub(
    c: &CompiledBoundCurve,
    rmq: Option<&MapRangeMax<'_>>,
    x_lo: f32,
    x_hi: f32,
    fallback: f32,
) -> f32 {
    if !c.active_piece_well_behaved(x_lo) {
        // Non-finite active segment parameters (including `point_type == 1` with `shape = NaN`
        // where endpoints stay finite while the interior yields `NaN`) or `dx`/`dy` overflow fall
        // back in `O(1)` to the precomputed global upper bound.
        return c.global_upper_bound(fallback).max(fallback);
    }
    let y_lo = c.eval_raw(x_lo);
    let y_hi = c.eval_raw(x_hi);
    if !y_lo.is_finite() || !y_hi.is_finite() {
        return c.global_upper_bound(fallback).max(fallback);
    }
    let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
    match rmq {
        Some(r) if ymin < ymax => r.upper_bound(ymin, ymax),
        _ => {
            let a = c.eval(x_lo);
            let b = c.eval(x_hi);
            match (a.is_finite(), b.is_finite()) {
                (true, true) => a.max(b),
                (true, false) => a.max(fallback),
                (false, true) => b.max(fallback),
                (false, false) => fallback,
            }
        }
    }
}

#[inline]
fn prod_db_f64(fade: f64, db: f64) -> f64 {
    if !fade.is_finite() || !db.is_finite() {
        f64::INFINITY
    } else if fade <= 0.0 {
        f64::NEG_INFINITY
    } else {
        20.0 * fade.log10() + db
    }
}

impl DiscreteRuntimeInstrument {
    fn build_live_upper_bounds(
        variants: &[FmodPlaylistVariant],
        fade_curves: &[CompiledBoundCurve],
        volume_db_curves: &[CompiledBoundCurve],
        gain_paths: &[CompiledGainPath],
        output_track: Option<usize>,
        has_authored_routing: bool,
    ) -> LiveUpperBounds {
        let mut bounds = LiveUpperBounds {
            has_any_live_param: false,
            variant_inst_bounds: vec![[Some(LiveParamBound::default()); 4]; variants.len()],
            path_live_ub: Vec::new(),
        };
        if output_track.is_none() && gain_paths.is_empty() && has_authored_routing {
            return bounds;
        }
        for lp in LiveParam::ALL {
            let referenced = fade_curves
                .iter()
                .chain(volume_db_curves)
                .any(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                || variants.iter().any(|v| {
                    v.fade_curves
                        .iter()
                        .chain(&v.volume_db_curves)
                        .any(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                })
                || gain_paths.iter().any(|gp| {
                    gp.volume_db_curves
                        .iter()
                        .any(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                });
            if referenced {
                bounds.has_any_live_param = true;
            }
        }
        if !bounds.has_any_live_param {
            return bounds;
        }

        // 1. Per-variant combined `(instrument + variant)` `O(K log M)` sound upper bounds (`REG-A3b-4`).
        for (vi, variant) in variants.iter().enumerate() {
            for lp in LiveParam::ALL {
                let fades: Vec<&CompiledBoundCurve> = fade_curves
                    .iter()
                    .chain(&variant.fade_curves)
                    .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                    .collect();
                let vols: Vec<&CompiledBoundCurve> = volume_db_curves
                    .iter()
                    .chain(&variant.volume_db_curves)
                    .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                    .collect();
                if fades.is_empty() && vols.is_empty() {
                    continue;
                }
                let mut all_c: Vec<&CompiledBoundCurve> = Vec::with_capacity(fades.len() + vols.len());
                all_c.extend_from_slice(&fades);
                all_c.extend_from_slice(&vols);
                let bps = collect_live_breakpoints(lp, &all_c);
                let fade_rmqs: Vec<Option<MapRangeMax<'_>>> = fades
                    .iter()
                    .map(|c| {
                        c.inner
                            .map
                            .as_ref()
                            .map(|m| MapRangeMax::new(m, c.map_sorted, c.map_unsorted.as_ref()))
                    })
                    .collect();
                let vol_rmqs: Vec<Option<MapRangeMax<'_>>> = vols
                    .iter()
                    .map(|c| {
                        c.inner
                            .map
                            .as_ref()
                            .map(|m| MapRangeMax::new(m, c.map_sorted, c.map_unsorted.as_ref()))
                    })
                    .collect();
                let lp_fade_guard = f32_mul_guard(fades.len());

                let mut any_alive = false;
                let mut max_fade = 0.0f64;
                let mut max_db = f64::NEG_INFINITY;
                let mut max_abs_db = 0.0f64;
                let mut max_prod_db = f64::NEG_INFINITY;

                for &bp in &bps {
                    let mut f = 1.0f64;
                    let mut dead = false;
                    for fc in &fades {
                        let fv = f64::from(sanitize_f32(fc.eval(bp), 0.0).clamp(0.0, 1.0));
                        if fv <= AUDIBLE_FLOOR_F64 {
                            dead = true;
                            break;
                        }
                        f *= fv;
                    }
                    if dead || f * lp_fade_guard <= AUDIBLE_FLOOR_F64 {
                        continue;
                    }
                    let mut db = 0.0f64;
                    let mut abs_db = 0.0f64;
                    for vc in &vols {
                        let v = f64::from(sanitize_f32(vc.eval(bp), -80.0));
                        if v <= -79.5 {
                            dead = true;
                            break;
                        }
                        db += v;
                        abs_db += v.abs();
                    }
                    if !dead {
                        any_alive = true;
                        max_fade = max_fade.max(f);
                        max_db = max_db.max(db);
                        max_abs_db = max_abs_db.max(abs_db);
                        max_prod_db = max_prod_db.max(prod_db_f64(f, db));
                    }
                }

                let single_unmapped_pair = fades.len() == 1
                    && vols.len() == 1
                    && fades[0].inner.map.is_none()
                    && vols[0].inner.map.is_none()
                    && fades[0].curve_sorted
                    && vols[0].curve_sorted;

                for win in bps.windows(2) {
                    let x_lo = next_up_f32(win[0]);
                    let x_hi = next_down_f32(win[1]);
                    if x_lo > x_hi {
                        continue;
                    }
                    let mut seg_fade_ub = 1.0f64;
                    let mut seg_db_ub = 0.0f64;
                    let mut seg_abs_db = 0.0f64;
                    let mut dead = false;
                    for (ci, fc) in fades.iter().enumerate() {
                        let ub = curve_segment_ub(fc, fade_rmqs[ci].as_ref(), x_lo, x_hi, 0.0);
                        let fv = f64::from(sanitize_f32(ub, 0.0).clamp(0.0, 1.0));
                        if fv <= AUDIBLE_FLOOR_F64 {
                            dead = true;
                            break;
                        }
                        seg_fade_ub *= fv;
                    }
                    if dead || seg_fade_ub * lp_fade_guard <= AUDIBLE_FLOOR_F64 {
                        continue;
                    }
                    for (ci, vc) in vols.iter().enumerate() {
                        let ub = curve_segment_ub(vc, vol_rmqs[ci].as_ref(), x_lo, x_hi, -80.0);
                        let ubc = f64::from(sanitize_f32(ub, -80.0));
                        if ubc <= -79.5 {
                            dead = true;
                            break;
                        }
                        seg_db_ub += ubc;
                        // Every non-muting curve evaluation satisfies `-79.5 < db <= ubc`.
                        seg_abs_db += 79.5f64.max(ubc.max(0.0));
                    }
                    if dead {
                        continue;
                    }
                    any_alive = true;
                    max_fade = max_fade.max(seg_fade_ub);
                    max_db = max_db.max(seg_db_ub);
                    max_abs_db = max_abs_db.max(seg_abs_db);

                    // Exact closed-form log-space product bound for a single linear unmapped `(fade, db)`
                    // pair enclosing worst-case IEEE-754 `f32` linear-interpolation rounding directly.
                    let seg_prod_db = if single_unmapped_pair
                        && let Some((f0_ex, f1_ex, f_err)) = fades[0].linear_segment_f64(x_lo, x_hi)
                        && let Some((d0_ex, d1_ex, d_err)) = vols[0].linear_segment_f64(x_lo, x_hi)
                        && (0.0..=1.0).contains(&f0_ex)
                        && (0.0..=1.0).contains(&f1_ex)
                        && (d0_ex + d_err).is_finite()
                        && (d1_ex + d_err).is_finite()
                    {
                        let a0 = (f0_ex + f_err).min(1.0 + f_err);
                        let a1 = (f1_ex + f_err).min(1.0 + f_err);
                        let b0 = d0_ex + d_err;
                        let b1 = d1_ex + d_err;
                        let df = a1 - a0;
                        let dd = b1 - b0;
                        let mut pmax_db = prod_db_f64(a0, b0).max(prod_db_f64(a1, b1));
                        if df.abs() > 1e-12 && dd.abs() > 1e-12 {
                            let u =
                                (-20.0 / (std::f64::consts::LN_10 * dd) - a0 / df).clamp(0.0, 1.0);
                            pmax_db = pmax_db.max(prod_db_f64(a0 + df * u, b0 + dd * u));
                        }
                        pmax_db + 1.0e-9
                    } else {
                        prod_db_f64(seg_fade_ub, seg_db_ub)
                    };
                    max_prod_db = max_prod_db.max(seg_prod_db);
                }

                bounds.variant_inst_bounds[vi][lp.index()] = any_alive.then_some(LiveParamBound {
                    max_fade,
                    max_db,
                    max_abs_db,
                    max_prod_db,
                });
            }
        }

        // 2. Per-`gain_path` `O(K log M)` sound live dB upper bounds (only when unattached).
        //    Never rejects a finite subtotal `<= -79.5`: only individual curves `<= -79.5` mute!
        if output_track.is_none() && !gain_paths.is_empty() {
            bounds.path_live_ub = Vec::with_capacity(gain_paths.len());
            for gp in gain_paths {
                let gbound = compute_db_curves_live_bound(gp.base_volume_db, &gp.volume_db_curves);
                bounds.path_live_ub.push(gbound.live_ub);
            }
        }
        bounds
    }

    /// Sound `O(1)`, zero-allocation upper-bound admission check for virtual voices on
    /// `FmodDiscreteRuntime::trigger`.
    ///
    /// Returns `false` ONLY when it is mathematically impossible for any reachable assignment of
    /// `(distance_m, cone_angle_deg, car_speed_kmh, rpms)` in `[0,1500] x [0,180] x [0,500] x [0,20000]`
    /// to make `self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5`.
    fn can_become_audible_on_listener_update(
        &self,
        variant_idx: usize,
        p: &FmodEvalParams,
        extra_gain: f32,
    ) -> bool {
        if !self.live_bounds.has_any_live_param {
            return false;
        }
        let Some(chosen) = self.variants.get(variant_idx) else {
            return false;
        };
        if self.base_volume_db <= -79.5 || chosen.volume_db <= -79.5 {
            return false;
        }
        let fade_guard = f32_mul_guard(self.fade_curves.len() + chosen.fade_curves.len());
        let mut fixed_fade = 1.0f64;
        for fc in self.fade_curves.iter().chain(&chosen.fade_curves) {
            if LiveParam::from_name(fc.param_name()).is_none() {
                let fv = f64::from(sanitize_f32(fc.eval(p.get(fc.param_name())), 0.0).clamp(0.0, 1.0));
                if fv <= AUDIBLE_FLOOR_F64 {
                    return false;
                }
                fixed_fade *= fv;
            }
        }
        if fixed_fade * fade_guard <= AUDIBLE_FLOOR_F64 {
            return false;
        }
        let mut fixed_db = f64::from(self.base_volume_db) + f64::from(chosen.volume_db);
        let mut abs_db_sum = f64::from(self.base_volume_db).abs() + f64::from(chosen.volume_db).abs();
        for vc in self.volume_db_curves.iter().chain(&chosen.volume_db_curves) {
            if LiveParam::from_name(vc.param_name()).is_none() {
                let db = f64::from(sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0));
                if db <= -79.5 {
                    return false;
                }
                fixed_db += db;
                abs_db_sum += db.abs();
            }
        }

        let mut max_db = fixed_db;
        let mut max_fade = fixed_fade;
        let mut max_prod_db = prod_db_f64(fixed_fade, fixed_db);
        let Some(v_bounds) = self.live_bounds.variant_inst_bounds.get(variant_idx).copied() else {
            return false;
        };
        for bound_opt in v_bounds {
            let Some(b) = bound_opt else {
                return false;
            };
            max_db += b.max_db;
            abs_db_sum += b.max_abs_db;
            max_fade *= b.max_fade;
            if max_prod_db.is_finite() && b.max_prod_db.is_finite() {
                max_prod_db += b.max_prod_db;
            } else {
                max_prod_db = f64::INFINITY;
            }
        }
        if !abs_db_sum.is_finite() || abs_db_sum > 1.0e30 {
            return true;
        }
        // Higham `f32` summation reassociation bound across all `2 + inst + variant` dB terms
        // (encloses any authored vs grouped evaluation order at `-79.5 dB` and in linear gain).
        let inst_db_err = f32_sum_err(
            2 + self.volume_db_curves.len() + chosen.volume_db_curves.len(),
            abs_db_sum,
        );
        let max_db_ub = max_db + inst_db_err;
        let max_fade_ub = (max_fade * fade_guard).min(1.0);
        if max_db_ub <= -79.5 || max_fade_ub <= AUDIBLE_FLOOR_F64 {
            return false;
        }

        let route_ub = if self.output_track.is_some() {
            1.0f64
        } else if self.gain_paths.is_empty() {
            if self.has_authored_routing {
                return false;
            }
            1.0f64
        } else {
            let mut r_ub = 0.0f64;
            for (pi, path) in self.gain_paths.iter().enumerate() {
                let Some((live_ub, live_abs)) =
                    self.live_bounds.path_live_ub.get(pi).copied().flatten()
                else {
                    continue;
                };
                let mut fixed_path_db = f64::from(path.base_volume_db);
                let mut path_abs_sum = fixed_path_db.abs() + live_abs;
                let mut p_muted = path.base_volume_db <= -79.5;
                if !p_muted {
                    for vc in &path.volume_db_curves {
                        if LiveParam::from_name(vc.param_name()).is_none() {
                            let db = f64::from(sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0));
                            if db <= -79.5 {
                                p_muted = true;
                                break;
                            }
                            fixed_path_db += db;
                            path_abs_sum += db.abs();
                        }
                    }
                }
                if !p_muted {
                    if !path_abs_sum.is_finite() || path_abs_sum > 1.0e30 {
                        r_ub = 4.0;
                        break;
                    }
                    let path_err = f32_sum_err(1 + path.volume_db_curves.len(), path_abs_sum);
                    let combined_db = fixed_path_db + live_ub + path_err;
                    if combined_db > -79.5 {
                        r_ub += 10.0f64.powf(combined_db.clamp(-80.0, 15.0) / 20.0);
                    }
                }
            }
            let route_guard = 1.0 + ((self.gain_paths.len() + 4) as f64) * f64::from(f32::EPSILON);
            let r_ub_sound = r_ub * route_guard;
            if r_ub_sound <= AUDIBLE_FLOOR_F64 {
                return false;
            }
            r_ub_sound.min(4.0)
        };

        let eg = f64::from(extra_gain);
        let box_ub = 10.0f64.powf(max_db_ub.clamp(-80.0, 12.0) / 20.0) * max_fade_ub * route_ub * eg;
        let total_prod_db = max_prod_db + inst_db_err + 20.0 * fade_guard.log10() + 1.0e-9;
        let prod_ub = if !total_prod_db.is_finite() || total_prod_db >= 5000.0 {
            f64::INFINITY
        } else if total_prod_db <= -5000.0 {
            0.0
        } else {
            10.0f64.powf(total_prod_db / 20.0) * route_ub * eg
        };
        let gain_ub = if prod_ub.is_finite() {
            box_ub.min(prod_ub)
        } else {
            box_ub
        };
        !gain_ub.is_finite() || gain_ub * F32_UB_GUARD > AUDIBLE_FLOOR_F64
    }

    #[inline]
    fn eval_gain(&self, variant_idx: usize, p: &FmodEvalParams, extra_gain: f32) -> f32 {
        let Some(chosen) = self.variants.get(variant_idx) else {
            return 0.0;
        };
        // Explicit static `-inf dB` mute on the instrument or variant cannot be lifted by curves.
        if self.base_volume_db <= -79.5 || chosen.volume_db <= -79.5 {
            return 0.0;
        }
        let mut fade_gain = 1.0f32;
        for fc in self.fade_curves.iter().chain(&chosen.fade_curves) {
            fade_gain *= sanitize_f32(fc.eval(p.get(fc.param_name())), 0.0).clamp(0.0, 1.0);
        }
        if fade_gain <= 1e-5 {
            return 0.0;
        }
        let mut common_db = self.base_volume_db + chosen.volume_db;
        for vc in self.volume_db_curves.iter().chain(&chosen.volume_db_curves) {
            let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
            if db <= -79.5 {
                return 0.0;
            }
            common_db += db;
        }
        if common_db <= -79.5 {
            return 0.0;
        }
        let route_lin = if self.output_track.is_some() {
            1.0
        } else if self.gain_paths.is_empty() {
            if self.has_authored_routing { 0.0 } else { 1.0 }
        } else {
            let mut sum = 0.0f32;
            for path in &self.gain_paths {
                let mut pdb = path.base_volume_db;
                let mut p_muted = pdb <= -79.5;
                if !p_muted {
                    for vc in &path.volume_db_curves {
                        let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
                        if db <= -79.5 {
                            p_muted = true;
                            break;
                        }
                        pdb += db;
                    }
                }
                if !p_muted && pdb > -79.5 {
                    sum += db_to_linear(pdb.clamp(-80.0, 15.0));
                }
            }
            sum
        };
        if route_lin <= 1e-5 {
            return 0.0;
        }
        let gain = db_to_linear(common_db.clamp(-80.0, 12.0))
            * route_lin.min(4.0)
            * fade_gain
            * extra_gain;
        if gain > 1e-5 && gain.is_finite() {
            gain
        } else {
            0.0
        }
    }
}

const MAX_DISCRETE_VOICE_LFOS: usize = 8;

#[derive(Debug, Clone, Copy)]
struct DiscreteActiveVoice {
    inst_idx: usize,
    variant_idx: usize,
    phase: f64,
    elapsed_s: f32,
    gain: f32,
    extra_gain: f32,
    /// Per-voice trigger-time modulator volume multiplier (`db_to_linear(mod_vol_db)`, `A3b-O1-2`)
    /// preserved across `update_listener_bus_gains_with_dt` recomputations.
    mod_vol_gain: f32,
    pitch: f32,
    output_track: Option<usize>,
    trigger_params: FmodEvalParams,
    trigger_gen: u64,
    /// Independent per-voice LFO phases initialized to `initial_phase` on trigger (`A3b-O5-3`).
    lfo_phases: [f32; MAX_DISCRETE_VOICE_LFOS],
    /// Remaining playlist repeat passes (`-1` = infinite, `0` = final pass, `> 0` = remaining repeats; `A3b-O7-1`).
    remaining_repeats: i32,
    /// Per-voice trigger-time modulator pitch offset in semitones preserved across playlist repeats (`A3b-O7-1`).
    mod_pitch_st: f32,
    /// `true` once trigger-region exit entered AHDSR release (`fmodstudio.dll!0x1800f6290`, `A3b-O7-1`).
    releasing: bool,
    /// `elapsed_s` snapshot when release started (`A3b-O7-1`).
    release_start_s: f32,
    /// Elapsed release seconds (`A3b-O7-1`).
    release_elapsed_s: f32,
    /// Maximum bound AHDSR release duration in seconds (`A3b-O7-1`).
    release_duration_s: f32,
}

/// Full stereo, DSP-routed, zero-RT-allocation runtime for discrete FMOD Studio events
/// (`event:/gear_int`, `event:/gear_ext`, `event:/backfire_int`, `event:/backfire_ext`,
/// `event:/blowoff_int`, `event:/blowoff_ext`). Preserves native FSB5 stereo samples,
/// executable `GBUS -> RBUS -> MBUS` track/return/master DSP (e.g., C2 `gear_int` track reverb),
/// virtual-voice admission for cues that can become audible on listener movement, and
/// view-specific pause lifetime (`ngpfmod_daemon_x64:0x14000a4f0`).
/// Fixed capacity for per-generation in-flight DSP tail tracking (`DEF-AUDIO-GEN-RECLAIM-TAPS`,
/// inline array, zero RT allocations).
const MAX_DISCRETE_GEN_TAILS: usize = 16;

#[derive(Debug, Clone, Copy)]
struct DiscreteGenTail {
    trigger_gen: u64,
    trigger_params: FmodEvalParams,
    remaining: usize,
    samples_since_feed: usize,
    fed_tracks_mask: u64,
    fed_high_tracks: bool,
    fed_master: bool,
}

#[derive(Debug, Clone)]
pub struct FmodDiscreteRuntime {
    instruments: Vec<DiscreteRuntimeInstrument>,
    tracks: Vec<FmodRuntimeBus>,
    returns: Vec<FmodRuntimeBus>,
    master_pre_dsp: StereoBusDspChain,
    master_post_dsp: StereoBusDspChain,
    modulators: EventModulatorRuntime,
    param_slewer: EventParamSlewer,
    track_acc: Vec<[f32; 2]>,
    return_acc: Vec<[f32; 2]>,
    /// Pre-allocated per-bus conservative ringout windows (samples) derived strictly from authored
    /// DSP parameters and live send/fader gains (zero RT allocations).
    track_ringout_samples: Vec<usize>,
    /// Two-regime topological return ringout tables (`direct` = no upstream delay before this
    /// return, `delayed` = nonzero upstream delay ahead of this return; `DEF-AUDIO-RETURN-DELAY-REOPEN`).
    return_ringout_direct: Vec<usize>,
    return_ringout_delayed: Vec<usize>,
    /// Conservative ringout span of `master_pre_dsp + master_post_dsp` (samples) for direct-to-master
    /// voices and post-fader track/return outputs.
    master_ringout_samples: usize,
    /// Feed-driven conservative ringout countdowns (samples) per active generation (`DEF-AUDIO-GEN-RECLAIM-TAPS`)
    /// and global upper bound across any generation; never renewed by mixed survivor output on shared buses.
    gen_tails: [Option<DiscreteGenTail>; MAX_DISCRETE_GEN_TAILS],
    any_tail_remaining: usize,
    active_voices: [Option<DiscreteActiveVoice>; MAX_DISCRETE_ACTIVE_VOICES],
    last_trigger_params: FmodEvalParams,
    next_trigger_gen: u64,
    bus_owner_gen: u64,
    prob_rng: u32,
    built_sr: f32,
    tail_active: bool,
    quiet_samples: usize,
    quiet_window_samples: usize,
    /// True iff any bus (track, return, master pre/post) contains a stateful DSP stage
    /// (filters, echo, reverb, or dynamics `Compressor`/`Limiter`) that must drain/release
    /// while idle before `next_stereo_sample` goes dormant.
    has_stateful_dsp: bool,
}

impl FmodDiscreteRuntime {
    /// True iff any bus or master DSP chain on this discrete runtime contains an active 3D
    /// surround `Pan` (`BEFB 27`, `mode == 2`, `A3b-O6-2`).
    #[must_use]
    pub fn has_active_3d_pan(&self) -> bool {
        self.master_pre_dsp.has_active_3d_pan()
            || self.master_post_dsp.has_active_3d_pan()
            || self.tracks.iter().any(FmodRuntimeBus::has_active_3d_pan)
            || self.returns.iter().any(FmodRuntimeBus::has_active_3d_pan)
    }

    #[must_use]
    pub fn from_graph(
        ev: &FmodEventGraph,
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        Self::from_graph_with_modulators(ev, &[], &[], pool, sample_rate)
    }

    #[must_use]
    pub fn from_graph_with_modulators(
        ev: &FmodEventGraph,
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        Self::from_graph_with_extras(ev, mod_bindings, extra_curves, &[], &[], pool, sample_rate)
    }

    #[must_use]
    pub fn from_graph_with_extras(
        ev: &FmodEventGraph,
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
        playlist_modes: &[FmodPlaylistPlayMode],
        sample_curves: &[FmodSamplePropCurve],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        Self::from_graph_with_cuts(
            ev,
            mod_bindings,
            extra_curves,
            playlist_modes,
            sample_curves,
            &[],
            pool,
            sample_rate,
        )
    }

    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn from_graph_with_cuts(
        ev: &FmodEventGraph,
        mod_bindings: &[FmodEventModulatorBinding],
        extra_curves: &[FmodExtraPropCurve],
        playlist_modes: &[FmodPlaylistPlayMode],
        sample_curves: &[FmodSamplePropCurve],
        instrument_cuts: &[bool],
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        sample_rate: f32,
    ) -> Option<Self> {
        let sr = normalize_sample_rate(sample_rate);
        let sorted_returns = topological_sort_returns(ev.return_buses.clone());
        let return_index: HashMap<FmodGuid, usize> = sorted_returns
            .iter()
            .enumerate()
            .map(|(i, b)| (b.guid, i))
            .collect();
        let track_index: HashMap<FmodGuid, usize> = ev
            .track_buses
            .iter()
            .enumerate()
            .map(|(i, b)| (b.guid, i))
            .collect();

        let mut instruments = Vec::with_capacity(ev.instruments.len());
        for (orig_inst_idx, inst) in ev.instruments.iter().enumerate() {
            let mut variants = Vec::with_capacity(inst.samples.len());
            for (sample_idx, sref) in inst.samples.iter().enumerate() {
                if let Some(pcm) = pool.get(&(sref.snd_index, sref.sample_index)) {
                    let mut v_fade = Vec::new();
                    let mut v_vol = Vec::new();
                    let mut v_pitch = Vec::new();
                    for sc in sample_curves {
                        if sc.instrument_index == orig_inst_idx && sc.sample_index == sample_idx {
                            let compiled = CompiledBoundCurve::from_bound(sc.curve.clone());
                            match sc.property_id {
                                0 => v_vol.push(compiled),
                                1 => v_pitch.push(compiled),
                                4 => v_fade.push(compiled),
                                _ => {}
                            }
                        }
                    }
                    variants.push(FmodPlaylistVariant {
                        sample_idx,
                        pcm: Arc::clone(pcm),
                        weight: sanitize_f32(sref.weight, 1.0).max(0.0),
                        volume_db: sanitize_f32(sref.volume_db, 0.0),
                        // `A3b-O7-3`: suppress static pitch when sample-level pitch curves exist.
                        pitch_semitones: if v_pitch.is_empty() {
                            sanitize_f32(sref.pitch_semitones, 0.0)
                        } else {
                            0.0
                        },
                        fade_curves: v_fade,
                        volume_db_curves: v_vol,
                        pitch_semitone_curves: v_pitch,
                    });
                }
            }
            if variants.is_empty() {
                continue;
            }
            let gates = inst
                .range_gates
                .iter()
                .map(|(pname, start, end)| {
                    let has_upper_adjacent = *end > *start + 1e-4
                        && ev.instruments.iter().any(|other| {
                            other.range_gates.iter().any(|(oname, ostart, oend)| {
                                oname == pname
                                    && (*ostart - *end).abs() < 1e-3
                                    && *oend > *ostart + 1e-4
                            })
                        });
                    (pname.clone(), *start, *end, has_upper_adjacent)
                })
                .collect();
            let output_track = if !inst.output_bus.is_zero() {
                track_index.get(&inst.output_bus).copied()
            } else {
                None
            };
            let fade_curves: Vec<CompiledBoundCurve> = inst
                .fade_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect();
            let volume_db_curves: Vec<CompiledBoundCurve> = inst
                .volume_db_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect();
            let gain_paths: Vec<CompiledGainPath> = inst
                .gain_paths
                .iter()
                .map(CompiledGainPath::from_path)
                .collect();
            let pitch_semitone_curves: Vec<CompiledBoundCurve> = inst
                .pitch_semitone_curves
                .iter()
                .cloned()
                .map(CompiledBoundCurve::from_bound)
                .collect();
            let live_bounds = DiscreteRuntimeInstrument::build_live_upper_bounds(
                &variants,
                &fade_curves,
                &volume_db_curves,
                &gain_paths,
                output_track,
                inst.has_authored_routing,
            );
            let play_mode = playlist_modes
                .get(orig_inst_idx)
                .copied()
                .unwrap_or(if inst.is_playlist {
                    FmodPlaylistPlayMode::Shuffle
                } else {
                    FmodPlaylistPlayMode::Random
                });
            instruments.push(DiscreteRuntimeInstrument {
                instrument_index: orig_inst_idx,
                variants,
                play_mode,
                seq_cursor: 0,
                shuffle_used_mask: 0,
                last_picked: None,
                range_gates: gates,
                probability_pct: sanitize_f32(inst.probability_pct, 100.0).clamp(0.0, 100.0),
                base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
                base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
                fade_curves,
                volume_db_curves,
                gain_paths,
                output_track,
                has_authored_routing: inst.has_authored_routing,
                pitch_semitone_curves,
                loop_count: inst.loop_count,
                cut: instrument_cuts.get(orig_inst_idx).copied().unwrap_or(false),
                live_bounds,
            });
        }
        if instruments.is_empty() {
            return None;
        }

        let tracks: Vec<FmodRuntimeBus> = ev
            .track_buses
            .iter()
            .map(|n| FmodRuntimeBus::from_node(n, &return_index, sr))
            .collect();
        let returns: Vec<FmodRuntimeBus> = sorted_returns
            .iter()
            .map(|n| FmodRuntimeBus::from_node(n, &return_index, sr))
            .collect();
        let (master_pre_dsp, master_post_dsp) =
            if ev.master_pre_effects.is_empty() && ev.master_post_effects.is_empty() {
                (
                    StereoBusDspChain::default(),
                    StereoBusDspChain::from_effects_for_sr(&ev.bus_effects, sr),
                )
            } else {
                (
                    StereoBusDspChain::from_effects_for_sr(&ev.master_pre_effects, sr),
                    StereoBusDspChain::from_effects_for_sr(&ev.master_post_effects, sr),
                )
            };
        let has_stateful_dsp = tracks
            .iter()
            .chain(&returns)
            .any(FmodRuntimeBus::has_stateful_stages)
            || master_pre_dsp.has_stateful_stages()
            || master_post_dsp.has_stateful_stages();
        let max_delay = tracks
            .iter()
            .chain(&returns)
            .map(FmodRuntimeBus::max_delay_samples)
            .sum::<usize>()
            .saturating_add(master_pre_dsp.max_delay_samples())
            .saturating_add(master_post_dsp.max_delay_samples());
        let sr_quiet_floor = ((sr * 0.12).ceil() as usize).max(4096);
        let quiet_window_samples = max_delay.saturating_add(sr_quiet_floor);
        let track_acc = vec![[0.0; 2]; tracks.len()];
        let return_acc = vec![[0.0; 2]; returns.len()];
        let track_ringout_samples = vec![0usize; tracks.len()];
        let return_ringout_direct = vec![0usize; returns.len()];
        let return_ringout_delayed = vec![0usize; returns.len()];
        let mut rt = Self {
            instruments,
            tracks,
            returns,
            master_pre_dsp,
            master_post_dsp,
            modulators: EventModulatorRuntime::from_bindings(mod_bindings, extra_curves),
            param_slewer: EventParamSlewer::from_event_seek_speeds(&ev.param_seek_speeds),
            track_acc,
            return_acc,
            track_ringout_samples,
            return_ringout_direct,
            return_ringout_delayed,
            master_ringout_samples: 0,
            gen_tails: [None; MAX_DISCRETE_GEN_TAILS],
            any_tail_remaining: 0,
            active_voices: [None; MAX_DISCRETE_ACTIVE_VOICES],
            last_trigger_params: FmodEvalParams::default(),
            next_trigger_gen: 0,
            bus_owner_gen: 0,
            prob_rng: 0x3C6E_F372,
            built_sr: sr,
            tail_active: false,
            quiet_samples: 0,
            quiet_window_samples,
            has_stateful_dsp,
        };
        rt.refresh_bus_ringout_windows();
        Some(rt)
    }

    fn compute_has_stateful_dsp(&self) -> bool {
        self.tracks
            .iter()
            .chain(&self.returns)
            .any(FmodRuntimeBus::has_stateful_stages)
            || self.master_pre_dsp.has_stateful_stages()
            || self.master_post_dsp.has_stateful_stages()
    }

    fn compute_quiet_window_samples(&self) -> usize {
        // Scale the quiet floor with sample rate (`>= 120 ms`, floor 4096 samples) so high-rate
        // outputs (96/192 kHz) never reset UPOLS convolvers across IR pre-delay windows.
        let sr_quiet_floor = ((normalize_sample_rate(self.built_sr) * 0.12).ceil() as usize).max(4096);
        self.tracks
            .iter()
            .chain(&self.returns)
            .map(FmodRuntimeBus::max_delay_samples)
            .sum::<usize>()
            .saturating_add(self.master_pre_dsp.max_delay_samples())
            .saturating_add(self.master_post_dsp.max_delay_samples())
            .saturating_add(sr_quiet_floor)
    }

    /// Recomputes per-bus conservative ringout windows (samples) from authored DSP parameters and
    /// current live send/fader gains using pre-allocated buffers (zero RT allocations).
    fn refresh_bus_ringout_windows(&mut self) {
        let master_ringout = self
            .master_pre_dsp
            .ringout_samples()
            .saturating_add(self.master_post_dsp.ringout_samples());
        self.master_ringout_samples = master_ringout;
        // `self.returns` is topologically sorted (every valid send targets `ri_dst > ri`),
        // so reverse iteration computes both direct and upstream-delayed transitive ringout
        // in a single zero-alloc pass (`DEF-AUDIO-RETURN-DELAY-REOPEN`).
        for ri in (0..self.returns.len()).rev() {
            self.return_ringout_direct[ri] = self.returns[ri].live_ringout_samples(
                &self.return_ringout_direct,
                &self.return_ringout_delayed,
                Some(ri),
                master_ringout,
                false,
            );
            self.return_ringout_delayed[ri] = self.returns[ri].live_ringout_samples(
                &self.return_ringout_direct,
                &self.return_ringout_delayed,
                Some(ri),
                master_ringout,
                true,
            );
        }
        for ti in 0..self.tracks.len() {
            self.track_ringout_samples[ti] = self.tracks[ti].live_ringout_samples(
                &self.return_ringout_direct,
                &self.return_ringout_delayed,
                None,
                master_ringout,
                false,
            );
        }
    }

    #[inline]
    fn owner_tail_remaining(&self) -> usize {
        self.gen_tails
            .iter()
            .flatten()
            .find(|gt| gt.trigger_gen == self.bus_owner_gen)
            .map_or(0, |gt| gt.remaining)
    }

    #[inline]
    fn newest_tail_gen(&self) -> Option<(u64, FmodEvalParams)> {
        self.gen_tails
            .iter()
            .flatten()
            .filter(|gt| gt.remaining > 0)
            .max_by_key(|gt| gt.trigger_gen)
            .map(|gt| (gt.trigger_gen, gt.trigger_params))
    }

    fn record_gen_tail(
        &mut self,
        trigger_gen: u64,
        trigger_params: FmodEvalParams,
        ringout: usize,
        output_track: Option<usize>,
    ) {
        if ringout == 0 {
            return;
        }
        self.any_tail_remaining = self.any_tail_remaining.max(ringout);
        let (track_bit, high_track, master_flag) = match output_track {
            Some(ti) if ti < 64 => (1u64 << ti, false, false),
            Some(_) => (0u64, true, false),
            None => (0u64, false, true),
        };
        if let Some(gt) = self
            .gen_tails
            .iter_mut()
            .flatten()
            .find(|gt| gt.trigger_gen == trigger_gen)
        {
            gt.remaining = gt.remaining.max(ringout);
            gt.samples_since_feed = 0;
            gt.fed_tracks_mask |= track_bit;
            gt.fed_high_tracks |= high_track;
            gt.fed_master |= master_flag;
            return;
        }
        let entry = DiscreteGenTail {
            trigger_gen,
            trigger_params,
            remaining: ringout,
            samples_since_feed: 0,
            fed_tracks_mask: track_bit,
            fed_high_tracks: high_track,
            fed_master: master_flag,
        };
        if let Some(slot) = self.gen_tails.iter_mut().find(|s| s.is_none()) {
            *slot = Some(entry);
            return;
        }
        let owner_gen = self.bus_owner_gen;
        if let Some((evict_idx, _)) = self
            .gen_tails
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.map(|gt| (i, gt)))
            .filter(|(_, gt)| gt.trigger_gen != owner_gen && gt.trigger_gen < trigger_gen)
            .min_by_key(|(_, gt)| gt.trigger_gen)
        {
            self.gen_tails[evict_idx] = Some(entry);
        }
    }

    /// Extends active per-generation tail countdowns whenever a bus gain / ownership update opens
    /// downstream return/post-fader/master ringout on a track that still has an in-flight pre-gate
    /// tail (`DEF-AUDIO-GEN-RECLAIM-TAPS`).
    fn reconcile_gen_tails_after_gain_change(&mut self) {
        let track_count = self.track_ringout_samples.len();
        let low_limit = track_count.min(64);
        for gt in self.gen_tails.iter_mut().flatten() {
            if gt.remaining == 0 {
                continue;
            }
            if gt.fed_tracks_mask != 0 {
                let mut mask = gt.fed_tracks_mask;
                while mask != 0 {
                    let ti = mask.trailing_zeros() as usize;
                    mask &= mask - 1;
                    if ti < low_limit {
                        let needed =
                            self.track_ringout_samples[ti].saturating_sub(gt.samples_since_feed);
                        gt.remaining = gt.remaining.max(needed);
                    }
                }
            }
            if gt.fed_high_tracks && track_count > 64 {
                for &span in &self.track_ringout_samples[64..] {
                    let needed = span.saturating_sub(gt.samples_since_feed);
                    gt.remaining = gt.remaining.max(needed);
                }
            }
            if gt.fed_master {
                let needed = self
                    .master_ringout_samples
                    .saturating_sub(gt.samples_since_feed);
                gt.remaining = gt.remaining.max(needed);
            }
            self.any_tail_remaining = self.any_tail_remaining.max(gt.remaining);
        }
    }

    fn reset_dsp_only(&mut self) {
        for t in &mut self.tracks {
            t.reset();
        }
        for r in &mut self.returns {
            r.reset();
        }
        self.master_pre_dsp.reset();
        self.master_post_dsp.reset();
        self.modulators.reset();
        // `A3-R2-3`: do NOT reset `self.param_slewer` on tail drain; `NgpFmodDaemon.exe` keeps
        // discrete event instances started across pops so parameter slew state persists.
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
    }

    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        let sr_changed = (self.built_sr - sr).abs() > 0.5;
        for t in &mut self.tracks {
            t.prepare(sr);
        }
        for r in &mut self.returns {
            r.prepare(sr);
        }
        self.master_pre_dsp.prepare(sr);
        self.master_post_dsp.prepare(sr);
        self.built_sr = sr;
        self.has_stateful_dsp = self.compute_has_stateful_dsp();
        self.quiet_window_samples = self.compute_quiet_window_samples();
        self.refresh_bus_ringout_windows();
        if sr_changed {
            self.gen_tails = [None; MAX_DISCRETE_GEN_TAILS];
            self.any_tail_remaining = 0;
        }
    }

    pub fn reset(&mut self) {
        self.active_voices = [None; MAX_DISCRETE_ACTIVE_VOICES];
        self.last_trigger_params = FmodEvalParams::default();
        self.next_trigger_gen = 0;
        self.bus_owner_gen = 0;
        self.prob_rng = 0x3C6E_F372;
        self.gen_tails = [None; MAX_DISCRETE_GEN_TAILS];
        self.any_tail_remaining = 0;
        self.tail_active = false;
        self.quiet_samples = 0;
        self.param_slewer.reset();
        self.modulators.reset();
        for inst in &mut self.instruments {
            inst.seq_cursor = 0;
            inst.shuffle_used_mask = 0;
            inst.last_picked = None;
        }
        self.reset_dsp_only();
        self.refresh_bus_ringout_windows();
    }

    /// Updates live 3D listener bus/send AND active-voice instrument curves (`distance`,
    /// `event cone angle`, etc.) while an active discrete voice or its DSP tail is playing,
    /// preserving each voice's trigger-time discrete controls (`exhaustpop`/`valve`/`gear`/`state`).
    pub fn update_listener_bus_gains(&mut self, live: &FmodEvalParams) {
        self.update_listener_bus_gains_with_dt(live, 0.0);
    }

    /// Propagates continuous discrete trigger parameter updates (`state`, `exhaustpop`, `valve`,
    /// `gear`) to active voices (`fmodstudio.dll!0x1800f6290..0x1800f63b9`, `A3b-O7-1`):
    /// when a voice's instrument `range_gates` are no longer satisfied:
    /// - `cut == true`: enters AHDSR release if `release_s > 0`, otherwise stops immediately;
    /// - `cut == false` & looping (`loop_count != 0`): stops chaining new repeats and enters AHDSR release;
    /// - `cut == false` & one-shot (`loop_count == 0`): lets the current pass finish naturally.
    pub fn update_discrete_params(&mut self, live: &FmodEvalParams) {
        if !self.is_active() {
            return;
        }
        for slot in &mut self.active_voices {
            let Some(mut v) = *slot else {
                continue;
            };
            let inst = &self.instruments[v.inst_idx];
            let mut still_in_region = true;
            for (pname, start, end, half_open_end) in &inst.range_gates {
                let val = live.get(pname);
                let upper_ok = if *half_open_end {
                    val < *end - 1e-4
                } else {
                    val <= *end + 1e-4
                };
                if !val.is_finite() || val < *start - 1e-4 || !upper_ok {
                    still_in_region = false;
                    break;
                }
            }
            if !still_in_region {
                let sample_idx = inst.variants[v.variant_idx].sample_idx;
                let max_rel = self
                    .modulators
                    .max_discrete_release_s(inst.instrument_index, sample_idx);
                if inst.cut {
                    if max_rel > 1e-5 {
                        if !v.releasing {
                            v.releasing = true;
                            v.release_start_s = v.elapsed_s;
                            v.release_elapsed_s = 0.0;
                            v.release_duration_s = max_rel;
                        }
                        v.remaining_repeats = 0;
                        *slot = Some(v);
                    } else {
                        *slot = None;
                    }
                } else if inst.loop_count != 0 {
                    // `fmodstudio.dll!0x1800f6290`: `cut == 0 && [rbx+0x21d] == 0` (looping/multi-repeat)
                    // stops chaining further repeats and runs AHDSR release if authored.
                    v.remaining_repeats = 0;
                    if max_rel > 1e-5 && !v.releasing {
                        v.releasing = true;
                        v.release_start_s = v.elapsed_s;
                        v.release_elapsed_s = 0.0;
                        v.release_duration_s = max_rel;
                    }
                    *slot = Some(v);
                }
            }
        }
    }

    pub fn update_listener_bus_gains_with_dt(&mut self, live: &FmodEvalParams, dt: f32) {
        // `A3-R2-3`: always advance `param_slewer` even while idle (matching `NgpFmodDaemon.exe`
        // `0x14000b3d6`/`0x14000b143` keeping discrete event instances running and feeding
        // `setParameterByName("throttle", ...)` continuously before, at, and after each pop).
        let slewed_live = self.param_slewer.slew(*live, dt);
        if !self.is_active() {
            return;
        }
        let live = &slewed_live;
        let mut newest_promoted: Option<(u64, FmodEvalParams)> = None;
        let mut newest_audible: Option<(u64, FmodEvalParams)> = None;
        let mut owner_voice_audible = false;
        for v in self.active_voices.iter_mut().flatten() {
            let was_audible = v.gain > 1e-5;
            let mut vp = v.trigger_params;
            vp.distance_m = live.distance_m;
            vp.cone_angle_deg = live.cone_angle_deg;
            vp.azimuth_deg = live.azimuth_deg;
            vp.car_speed_kmh = live.car_speed_kmh;
            vp.rpms = live.rpms;
            self.param_slewer.apply_current_slots(&mut vp);
            // `A3b-O1-2`: preserve per-voice trigger-time randomizer volume (`v.mod_vol_gain`).
            v.gain =
                self.instruments[v.inst_idx].eval_gain(v.variant_idx, &vp, v.extra_gain) * v.mod_vol_gain;
            if v.gain > 1e-5 {
                if v.trigger_gen == self.bus_owner_gen {
                    owner_voice_audible = true;
                }
                if newest_audible.is_none_or(|(g, _)| v.trigger_gen > g) {
                    newest_audible = Some((v.trigger_gen, v.trigger_params));
                }
                if !was_audible && newest_promoted.is_none_or(|(g, _)| v.trigger_gen > g) {
                    newest_promoted = Some((v.trigger_gen, v.trigger_params));
                }
            }
        }
        // Transfer bus ownership when:
        // 1. A newly promoted virtual voice is newer than the current owner, OR
        // 2. Both the owner's voices AND its per-generation conservative ringout countdown have
        //    finished (`!owner_voice_audible && self.owner_tail_remaining() == 0`), handing control
        //    to the newest surviving audible voice OR in-flight generation tail (`DEF-AUDIO-GEN-RECLAIM-TAPS`)
        //    without ever wiping the reclaiming generation's own tail entry.
        let owner_alive = owner_voice_audible || self.owner_tail_remaining() > 0;
        let mut best_fallback = newest_audible;
        if let Some((tgen, tparams)) = self.newest_tail_gen()
            && best_fallback.is_none_or(|(g, _)| tgen > g)
        {
            best_fallback = Some((tgen, tparams));
        }
        if let Some((pgen, pparams)) = newest_promoted
            && pgen > self.bus_owner_gen
        {
            self.bus_owner_gen = pgen;
            self.last_trigger_params = pparams;
        } else if !owner_alive {
            let mut winner = best_fallback;
            if let Some((pgen, pparams)) = newest_promoted
                && winner.is_none_or(|(g, _)| pgen >= g)
            {
                winner = Some((pgen, pparams));
            }
            if let Some((cgen, cparams)) = winner
                && cgen != self.bus_owner_gen
            {
                self.bus_owner_gen = cgen;
                self.last_trigger_params = cparams;
            }
        }
        let mut p = self.last_trigger_params;
        p.distance_m = live.distance_m;
        p.cone_angle_deg = live.cone_angle_deg;
        p.azimuth_deg = live.azimuth_deg;
        p.car_speed_kmh = live.car_speed_kmh;
        p.rpms = live.rpms;
        self.param_slewer.apply_current_slots(&mut p);
        // `REG-A3b-5`: feed merged `(last_trigger_params + 4 live params + slewer)` into discrete
        // modulators so trigger-time parameters (`state`, `exhaustpop`, `valve`) are not clobbered to `0.0`.
        self.modulators.update_params(&p);
        for t in &mut self.tracks {
            t.update_gains(&p);
        }
        for r in &mut self.returns {
            r.update_gains(&p);
        }
        self.master_pre_dsp.update_params(|name| p.get(name));
        self.master_post_dsp.update_params(|name| p.get(name));
        self.refresh_bus_ringout_windows();
        self.reconcile_gen_tails_after_gain_change();
    }

    #[must_use]
    pub fn dsp_stage_count(&self) -> usize {
        self.tracks
            .iter()
            .chain(&self.returns)
            .map(FmodRuntimeBus::stage_count)
            .sum::<usize>()
            + self.master_pre_dsp.stage_count()
            + self.master_post_dsp.stage_count()
    }

    #[must_use]
    pub fn is_active(&self) -> bool {
        self.tail_active || self.active_voices.iter().any(Option::is_some)
    }

    /// Triggers all eligible instruments into the fixed RT stereo voice pool (zero allocs/frees).
    ///
    /// Uses sound `O(1)` conservative virtual-voice admission (`can_become_audible_on_listener_update`):
    /// - Provably silent instruments (static/fixed mutes, dead curves, below-floor bounds) are
    ///   rejected without touching active voices or bus gains.
    /// - Potentially audible silent virtual voices (`gain == 0.0`) are admitted with zero false
    ///   negatives, never evict actively audible voices, and never overwrite an actively audible
    ///   voice's or live DSP tail's shared bus gains.
    pub fn trigger(
        &mut self,
        p: &FmodEvalParams,
        random_draw_01: f32,
        extra_gain: f32,
    ) -> bool {
        let eg = sanitize_f32(extra_gain, 1.0).max(0.0);
        if eg <= 1e-6 {
            return false;
        }
        // `A3-R2-3`: evaluate discrete trigger range gates, modulators, gains, and bus faders
        // using current slewed parameters (initializing cold slots from `p` on first standalone use).
        let p_eff = self.param_slewer.apply_current_or_init(*p);
        let p = &p_eff;
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let had_audible_or_tail = self.any_tail_remaining > 0
            || self
                .active_voices
                .iter()
                .flatten()
                .any(|v| v.gain > 1e-5);
        self.next_trigger_gen = self.next_trigger_gen.wrapping_add(1).max(1);
        let trigger_gen = self.next_trigger_gen;
        let mut triggered = false;
        let mut triggered_audible = false;
        let Self {
            instruments,
            active_voices,
            prob_rng,
            modulators,
            ..
        } = self;
        for (inst_idx, inst) in instruments.iter_mut().enumerate() {
            let mut eligible = true;
            for (pname, start, end, half_open_end) in &inst.range_gates {
                let v = p.get(pname);
                let upper_ok = if *half_open_end {
                    v < *end - 1e-4
                } else {
                    v <= *end + 1e-4
                };
                if !v.is_finite() || v < *start - 1e-4 || !upper_ok {
                    eligible = false;
                    break;
                }
            }
            if !eligible {
                continue;
            }
            let variant_idx = pick_playlist_variant(
                inst.play_mode,
                &inst.variants,
                &mut inst.seq_cursor,
                &mut inst.shuffle_used_mask,
                &mut inst.last_picked,
                draw,
            );
            let sample_idx = inst.variants[variant_idx].sample_idx;
            let (eff_prob_pct, mod_vol_db, mod_pitch_st, start_offset_pct) = modulators
                .sample_discrete_trigger(
                    inst.instrument_index,
                    sample_idx,
                    p,
                    inst.probability_pct,
                );
            if eff_prob_pct < 99.999 {
                let prob_draw = xorshift32(prob_rng) * 100.0;
                if prob_draw >= eff_prob_pct {
                    continue;
                }
            }
            let mod_vol_gain = if mod_vol_db <= -79.5 {
                0.0
            } else {
                db_to_linear(mod_vol_db)
            };
            let gain = inst.eval_gain(variant_idx, p, eg) * mod_vol_gain;
            if gain <= 1e-5
                && !inst.can_become_audible_on_listener_update(variant_idx, p, eg * mod_vol_gain)
            {
                continue;
            }
            let oldest_silent = || {
                active_voices
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| v.is_some_and(|av| av.gain <= 1e-5))
                    .max_by(|(_, a), (_, b)| {
                        let pa = a.map_or(0.0, |v| v.phase);
                        let pb = b.map_or(0.0, |v| v.phase);
                        pa.total_cmp(&pb)
                    })
                    .map(|(i, _)| i)
            };
            let slot = if let Some(empty) = active_voices.iter().position(Option::is_none) {
                Some(empty)
            } else if gain <= 1e-5 {
                oldest_silent()
            } else {
                oldest_silent().or_else(|| {
                    active_voices
                        .iter()
                        .enumerate()
                        .max_by(|(_, a), (_, b)| {
                            let pa = a.map_or(0.0, |v| v.phase);
                            let pb = b.map_or(0.0, |v| v.phase);
                            pa.total_cmp(&pb)
                        })
                        .map(|(i, _)| i)
                })
            };
            let Some(slot) = slot else {
                continue;
            };
            let chosen = &inst.variants[variant_idx];
            let mut semitones = inst.base_pitch_semitones + chosen.pitch_semitones + mod_pitch_st;
            for pc in inst
                .pitch_semitone_curves
                .iter()
                .chain(&chosen.pitch_semitone_curves)
            {
                semitones += sanitize_f32(pc.eval(p.get(pc.param_name())), 0.0);
            }
            let pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
            let start_phase = if start_offset_pct > 1e-3 && !chosen.pcm.samples.is_empty() {
                (f64::from(start_offset_pct) * 0.01 * chosen.pcm.samples.len() as f64)
                    .clamp(0.0, (chosen.pcm.samples.len().saturating_sub(1)) as f64)
            } else {
                0.0
            };
            // Exact `fmodstudio.dll!0x1800f762a..0x1800f780e`, `0x1800f5e0c..0x1800f5e8c`
            // (`A3b-O6-1`/`A3b-O7-1`): `loop_count < 0` = infinite, `>= 0` = repeats after Play #1.
            let remaining_repeats = if inst.loop_count < 0 {
                -1
            } else {
                inst.loop_count
            };
            active_voices[slot] = Some(DiscreteActiveVoice {
                inst_idx,
                variant_idx,
                phase: start_phase,
                elapsed_s: 0.0,
                gain,
                extra_gain: eg,
                mod_vol_gain,
                pitch,
                output_track: inst.output_track,
                trigger_params: *p,
                trigger_gen,
                lfo_phases: modulators
                    .initial_discrete_lfo_phases(inst.instrument_index, sample_idx),
                remaining_repeats,
                mod_pitch_st,
                releasing: false,
                release_start_s: 0.0,
                release_elapsed_s: 0.0,
                release_duration_s: 0.0,
            });
            triggered = true;
            if gain > 1e-5 {
                triggered_audible = true;
            }
        }
        if triggered {
            // Never let silent virtual voices stomp shared bus faders of actively audible voices
            // or any still-draining ringout tail from an earlier generation.
            if triggered_audible || !had_audible_or_tail {
                // `REG-A3b-5`: update discrete modulator curves for overlapping audible triggers
                // (while still preventing silent virtual voices from stomping active bus/modulator state).
                self.modulators.update_params(p);
                for t in &mut self.tracks {
                    t.update_gains(p);
                }
                for r in &mut self.returns {
                    r.update_gains(p);
                }
                self.master_pre_dsp.update_params(|name| p.get(name));
                self.master_post_dsp.update_params(|name| p.get(name));
                self.refresh_bus_ringout_windows();
                self.last_trigger_params = *p;
                self.bus_owner_gen = trigger_gen;
                self.reconcile_gen_tails_after_gain_change();
            }
            if triggered_audible {
                self.quiet_samples = 0;
                if self.has_stateful_dsp {
                    self.tail_active = true;
                }
            }
        }
        triggered
    }

    /// Renders one stereo sample `(L, R)` through the discrete event's full track/return/master DSP graph.
    pub fn next_stereo_sample(&mut self, out_sample_rate: f32, doppler_pitch: f32) -> (f32, f32) {
        let any_voice = self.active_voices.iter().any(Option::is_some);
        if !any_voice && !self.tail_active {
            return (0.0, 0.0);
        }
        let sr = normalize_sample_rate(out_sample_rate);
        if (self.built_sr - sr).abs() > 0.5 {
            self.prepare(sr);
        }
        if self.any_tail_remaining > 0 {
            for slot in &mut self.gen_tails {
                if let Some(gt) = slot {
                    gt.remaining = gt.remaining.saturating_sub(1);
                    gt.samples_since_feed = gt.samples_since_feed.saturating_add(1);
                    if gt.remaining == 0 {
                        *slot = None;
                    }
                }
            }
        }
        self.any_tail_remaining = self.any_tail_remaining.saturating_sub(1);
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
        let mut master = [0.0f32; 2];

        let mut produced_any_voice = false;
        let mut pending_feeds: [(u64, FmodEvalParams, usize, Option<usize>); MAX_DISCRETE_ACTIVE_VOICES] =
            [(0, FmodEvalParams::default(), 0, None); MAX_DISCRETE_ACTIVE_VOICES];
        let mut pending_feed_count = 0usize;
        for slot in &mut self.active_voices {
            let Some(mut v) = *slot else {
                continue;
            };
            let chosen_inst = &self.instruments[v.inst_idx];
            let chosen_sample_idx = chosen_inst.variants[v.variant_idx].sample_idx;
            let (env_gain, env_pitch) = self
                .modulators
                .eval_and_step_discrete_mod_gain_pitch_with_release(
                    chosen_inst.instrument_index,
                    chosen_sample_idx,
                    v.elapsed_s,
                    v.releasing,
                    v.release_start_s,
                    v.release_elapsed_s,
                    &mut v.lfo_phases,
                    sr,
                );
            let pcm = &chosen_inst.variants[v.variant_idx].pcm;
            let inc = f64::from(v.pitch * env_pitch * doppler_pitch * (pcm.sample_rate / sr));
            if !inc.is_finite() || inc <= 0.0 || v.phase >= pcm.samples.len() as f64 {
                *slot = None;
                continue;
            }
            let eff_gain = v.gain * env_gain;
            if eff_gain > 1e-5 {
                let (l, r) = pcm.sample_stereo(v.phase, inc);
                let sl = l * eff_gain;
                let sr_val = r * eff_gain;
                if let Some(ti) = v.output_track {
                    self.track_acc[ti][0] += sl;
                    self.track_acc[ti][1] += sr_val;
                    if sl.abs().max(sr_val.abs()) > 1e-7 {
                        let ringout = self.track_ringout_samples.get(ti).copied().unwrap_or(0);
                        if ringout > 0 && pending_feed_count < MAX_DISCRETE_ACTIVE_VOICES {
                            pending_feeds[pending_feed_count] =
                                (v.trigger_gen, v.trigger_params, ringout, Some(ti));
                            pending_feed_count += 1;
                        }
                    }
                } else {
                    master[0] += sl;
                    master[1] += sr_val;
                    if sl.abs().max(sr_val.abs()) > 1e-7
                        && self.master_ringout_samples > 0
                        && pending_feed_count < MAX_DISCRETE_ACTIVE_VOICES
                    {
                        pending_feeds[pending_feed_count] = (
                            v.trigger_gen,
                            v.trigger_params,
                            self.master_ringout_samples,
                            None,
                        );
                        pending_feed_count += 1;
                    }
                }
                produced_any_voice = true;
            }
            let dt = 1.0 / sr.max(1.0);
            v.phase += inc;
            v.elapsed_s += dt;
            if v.releasing {
                v.release_elapsed_s += dt;
                if v.release_elapsed_s >= v.release_duration_s {
                    *slot = None;
                    continue;
                }
            }
            let pcm_len = self.instruments[v.inst_idx].variants[v.variant_idx].pcm.samples.len() as f64;
            if v.phase >= pcm_len {
                if !v.releasing && v.remaining_repeats != 0 {
                    // Exact `fmodstudio.dll!0x1800f5e0c..0x1800f5e8c` (`A3b-O7-1`): chain next
                    // playlist pass (infinite when `-1`, finite decrement when `> 0`, zero alloc).
                    if v.remaining_repeats > 0 {
                        v.remaining_repeats -= 1;
                    }
                    let draw = xorshift32(&mut self.prob_rng);
                    let inst = &mut self.instruments[v.inst_idx];
                    let next_variant = pick_playlist_variant(
                        inst.play_mode,
                        &inst.variants,
                        &mut inst.seq_cursor,
                        &mut inst.shuffle_used_mask,
                        &mut inst.last_picked,
                        draw,
                    );
                    if next_variant == v.variant_idx {
                        v.phase = (v.phase - pcm_len).max(0.0);
                    } else {
                        v.variant_idx = next_variant;
                        v.phase = 0.0;
                    }
                    let vp = v.trigger_params;
                    v.gain = inst.eval_gain(v.variant_idx, &vp, v.extra_gain) * v.mod_vol_gain;
                    let chosen = &inst.variants[v.variant_idx];
                    let chosen_static_pitch = if chosen.pitch_semitone_curves.is_empty() {
                        chosen.pitch_semitones
                    } else {
                        0.0
                    };
                    let mut semitones =
                        inst.base_pitch_semitones + chosen_static_pitch + v.mod_pitch_st;
                    for pc in inst
                        .pitch_semitone_curves
                        .iter()
                        .chain(&chosen.pitch_semitone_curves)
                    {
                        semitones += sanitize_f32(pc.eval(vp.get(pc.param_name())), 0.0);
                    }
                    v.pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
                    *slot = Some(v);
                } else {
                    *slot = None;
                }
            } else {
                *slot = Some(v);
            }
        }
        for &(tgen, tparams, ringout, output_track) in &pending_feeds[..pending_feed_count] {
            self.record_gen_tail(tgen, tparams, ringout, output_track);
        }

        let mut all_dsp_activity = 0.0f32;
        for (ti, track) in self.tracks.iter_mut().enumerate() {
            let ((pl, pr), act) = track.process_stereo_with_activity(
                self.track_acc[ti][0],
                self.track_acc[ti][1],
                sr,
                &mut self.return_acc,
                None,
            );
            all_dsp_activity = all_dsp_activity.max(act);
            master[0] += pl;
            master[1] += pr;
        }
        for (ri, rbus) in self.returns.iter_mut().enumerate() {
            let (rl, rr) = (self.return_acc[ri][0], self.return_acc[ri][1]);
            if rl.abs().max(rr.abs()) > 1e-7 {
                let r = self.return_ringout_direct.get(ri).copied().unwrap_or(0);
                if r > 0 {
                    self.any_tail_remaining = self.any_tail_remaining.max(r);
                }
            }
            let ((pl, pr), act) = rbus.process_stereo_with_activity(
                rl,
                rr,
                sr,
                &mut self.return_acc,
                Some(ri),
            );
            all_dsp_activity = all_dsp_activity.max(act);
            master[0] += pl;
            master[1] += pr;
        }
        if master[0].abs().max(master[1].abs()) > 1e-7 && self.master_ringout_samples > 0 {
            self.any_tail_remaining = self.any_tail_remaining.max(self.master_ringout_samples);
        }
        let ((ml, mr), act_pre) = self
            .master_pre_dsp
            .process_stereo_with_state_activity(master[0], master[1], sr);
        let ((out_l, out_r), act_post) = self
            .master_post_dsp
            .process_stereo_with_state_activity(ml, mr, sr);
        all_dsp_activity = all_dsp_activity.max(act_pre).max(act_post);

        if produced_any_voice || (self.has_stateful_dsp && all_dsp_activity > 1e-6) {
            self.quiet_samples = 0;
            self.tail_active = self.has_stateful_dsp;
        } else if self.tail_active {
            self.quiet_samples += 1;
            let win = self.quiet_window_samples.max(self.compute_quiet_window_samples());
            if self.quiet_samples >= win {
                self.reset_dsp_only();
                self.tail_active = false;
                self.quiet_samples = 0;
                self.gen_tails = [None; MAX_DISCRETE_GEN_TAILS];
                self.any_tail_remaining = 0;
            }
        }
        (out_l, out_r)
    }
}

/// Zero-allocation RT clip trigger returned by `FmodDiscreteEvent::eval_into_slice` (no `String`).
#[derive(Debug, Clone)]
pub struct RtTriggeredClip {
    pub clip: Arc<AudioClip>,
    pub gain: f32,
    pub pitch: f32,
}

/// One resolved clip triggered from an authored discrete FMOD event graph.
#[derive(Debug, Clone)]
pub struct FmodTriggeredClip {
    pub sample_name: String,
    pub clip: Arc<AudioClip>,
    pub gain: f32,
    pub pitch: f32,
}

/// Outcome of dispatching parameters into an authored discrete FMOD event graph.
#[derive(Debug, Clone)]
pub enum DiscreteEventOutcome {
    /// Authored event matched one or more eligible instruments.
    Triggered(Vec<FmodTriggeredClip>),
    /// Event exists in the bank, but its authored gates/curves excluded all instruments
    /// (caller MUST NOT fall back to legacy `audio.dat` clips!).
    EventExistsNoEligible,
    /// Event is absent from this bank (caller may fall back to legacy `audio.dat`).
    EventMissing,
}

/// Lock-free, `Clone`-able playlist state for `FmodDiscreteEvent` (`A3b-O2-11`, `R1-A3b-2`):
/// tracks sequential cursor, 64-entry Shuffle bag bitmask without replacement, and last pick.
#[derive(Debug, Default)]
struct PlaylistCursor {
    seq_cursor: std::sync::atomic::AtomicUsize,
    shuffle_used_mask: std::sync::atomic::AtomicU64,
    /// `0` = `None`, `i + 1` = `Some(i)`.
    last_picked: std::sync::atomic::AtomicUsize,
}

impl Clone for PlaylistCursor {
    fn clone(&self) -> Self {
        Self {
            seq_cursor: std::sync::atomic::AtomicUsize::new(
                self.seq_cursor.load(std::sync::atomic::Ordering::Relaxed),
            ),
            shuffle_used_mask: std::sync::atomic::AtomicU64::new(
                self.shuffle_used_mask
                    .load(std::sync::atomic::Ordering::Relaxed),
            ),
            last_picked: std::sync::atomic::AtomicUsize::new(
                self.last_picked.load(std::sync::atomic::Ordering::Relaxed),
            ),
        }
    }
}

#[derive(Debug, Clone)]
struct DiscreteSampleVariant {
    raw_sample_idx: usize,
    sample_name: String,
    clip: Arc<AudioClip>,
    weight: f32,
    volume_db: f32,
    pitch_semitones: f32,
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
}

#[derive(Debug, Clone)]
struct DiscreteInstrument {
    variants: Vec<DiscreteSampleVariant>,
    /// `(param_name, start, end, half_open_end)` — `half_open_end` is true when another region in
    /// the same event starts at `end` (matching FMOD Studio `[start, end)` parameter-sheet bins).
    range_gates: Vec<(String, f32, f32, bool)>,
    probability_pct: f32,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    gain_paths: Vec<FmodGainPath>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
    playlist_mode: rbr_formats::fmod_studio::FmodPlaylistPlayMode,
    playlist_cursor: PlaylistCursor,
    extra_curves: Vec<FmodExtraPropCurve>,
    /// Compiled `MODU` Randomizer modulators (including `unit` and optional Volume `MAP` taper, `A3b-O5-2`).
    randomizers: Vec<CompiledRandomMod>,
}

/// Complete compiled discrete FMOD Studio event graph (retaining ALL instruments and gates without
/// truncation — e.g. all 16 gated gear layers in `Citroen_C2_S1600.bank`).
#[derive(Debug, Clone, Default)]
pub struct FmodDiscreteEvent {
    instruments: Vec<DiscreteInstrument>,
}

impl FmodDiscreteEvent {
    #[allow(clippy::too_many_arguments)]
    fn from_graph_with_extras(
        ev: &FmodEventGraph,
        modulators: &[FmodEventModulatorBinding],
        extra_curves_all: &[FmodExtraPropCurve],
        playlist_modes: &[rbr_formats::fmod_studio::FmodPlaylistPlayMode],
        sample_prop_curves: &[rbr_formats::fmod_studio::FmodSamplePropCurve],
        loop_pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        clip_cache: &mut HashMap<(usize, usize), Arc<AudioClip>>,
    ) -> Self {
        let mut instruments = Vec::with_capacity(ev.instruments.len());
        for (inst_idx, inst) in ev.instruments.iter().enumerate() {
            let mut variants = Vec::with_capacity(inst.samples.len());
            for (s_idx, sref) in inst.samples.iter().enumerate() {
                let key = (sref.snd_index, sref.sample_index);
                let clip = if let Some(cached) = clip_cache.get(&key) {
                    Arc::clone(cached)
                } else if let Some(lp) = loop_pool.get(&key) {
                    if lp.samples.len() < 16 || lp.sample_rate <= 0.0 {
                        continue;
                    }
                    let c = Arc::new(AudioClip {
                        sample_rate: lp.sample_rate.round().max(1.0) as u32,
                        samples: lp.samples.clone(),
                    });
                    clip_cache.insert(key, Arc::clone(&c));
                    c
                } else {
                    continue;
                };
                let mut fade_curves = Vec::new();
                let mut volume_db_curves = Vec::new();
                let mut pitch_semitone_curves = Vec::new();
                for sc in sample_prop_curves {
                    if sc.instrument_index == inst_idx && sc.sample_index == s_idx {
                        match sc.property_id {
                            0 => volume_db_curves.push(sc.curve.clone()),
                            1 => pitch_semitone_curves.push(sc.curve.clone()),
                            4 => fade_curves.push(sc.curve.clone()),
                            _ => {}
                        }
                    }
                }
                variants.push(DiscreteSampleVariant {
                    raw_sample_idx: s_idx,
                    sample_name: sref.sample_name.clone(),
                    clip,
                    weight: sanitize_f32(sref.weight, 1.0).max(0.0),
                    volume_db: sanitize_f32(sref.volume_db, 0.0),
                    // `A3b-O7-3`: suppress static pitch when sample-level pitch curves exist.
                    pitch_semitones: if pitch_semitone_curves.is_empty() {
                        sanitize_f32(sref.pitch_semitones, 0.0)
                    } else {
                        0.0
                    },
                    fade_curves,
                    volume_db_curves,
                    pitch_semitone_curves,
                });
            }
            if !variants.is_empty() {
                let gates = inst
                    .range_gates
                    .iter()
                    .map(|(pname, start, end)| {
                        let has_upper_adjacent = *end > *start + 1e-4
                            && ev.instruments.iter().any(|other| {
                                other.range_gates.iter().any(|(oname, ostart, oend)| {
                                    oname == pname
                                        && (*ostart - *end).abs() < 1e-3
                                        && *oend > *ostart + 1e-4
                                })
                            });
                        (pname.clone(), *start, *end, has_upper_adjacent)
                    })
                    .collect();
                let playlist_mode = playlist_modes.get(inst_idx).copied().unwrap_or(
                    if inst.is_playlist {
                        rbr_formats::fmod_studio::FmodPlaylistPlayMode::Shuffle
                    } else {
                        rbr_formats::fmod_studio::FmodPlaylistPlayMode::Random
                    },
                );
                let extra_curves: Vec<FmodExtraPropCurve> = extra_curves_all
                    .iter()
                    .filter(|ec| {
                        ec.instrument_index.is_none() || ec.instrument_index == Some(inst_idx)
                    })
                    .cloned()
                    .collect();
                let mut randomizers = Vec::new();
                for m in modulators {
                    if let FmodModulatorKind::Randomizer { amount } = m.modulator.kind
                        && (m.instrument_index.is_none() || m.instrument_index == Some(inst_idx))
                    {
                        let amt = sanitize_f32(amount, 0.0);
                        if amt.abs() > 1e-5 {
                            randomizers.push(CompiledRandomMod::from_binding(m, amt));
                        }
                    }
                }
                instruments.push(DiscreteInstrument {
                    variants,
                    range_gates: gates,
                    probability_pct: sanitize_f32(inst.probability_pct, 100.0).clamp(0.0, 100.0),
                    base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
                    base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
                    fade_curves: inst.fade_curves.clone(),
                    volume_db_curves: inst.volume_db_curves.clone(),
                    gain_paths: inst.gain_paths.clone(),
                    has_authored_routing: inst.has_authored_routing,
                    pitch_semitone_curves: inst.pitch_semitone_curves.clone(),
                    playlist_mode,
                    playlist_cursor: PlaylistCursor::default(),
                    extra_curves,
                    randomizers,
                });
            }
        }
        Self { instruments }
    }

    #[must_use]
    pub fn instrument_count(&self) -> usize {
        self.instruments.len()
    }

    fn eval_instrument(
        inst_idx: usize,
        inst: &DiscreteInstrument,
        p: &FmodEvalParams,
        draw: f32,
        mv: f32,
    ) -> Option<(usize, f32, f32)> {
        for (pname, start, end, half_open_end) in &inst.range_gates {
            let v = p.get(pname);
            let upper_ok = if *half_open_end {
                v < *end - 1e-4
            } else {
                v <= *end + 1e-4
            };
            if !v.is_finite() || v < *start - 1e-4 || !upper_ok {
                return None;
            }
        }
        let mut prob_pct = inst.probability_pct;
        for ec in &inst.extra_curves {
            if ec.property_id == 8 {
                prob_pct = sanitize_f32(ec.curve.eval(p.get(&ec.curve.param_name)), prob_pct)
                    .clamp(0.0, 100.0);
            }
        }
        if prob_pct < 99.999 && draw * 100.0 >= prob_pct {
            return None;
        }
        // Select playlist variant honoring authored `FmodPlaylistPlayMode` (`A3b-O2-11`).
        let n = inst.variants.len();
        let chosen_idx = match inst.playlist_mode {
            rbr_formats::fmod_studio::FmodPlaylistPlayMode::Sequential => {
                let pick = inst
                    .playlist_cursor
                    .seq_cursor
                    .fetch_add(1, std::sync::atomic::Ordering::Relaxed)
                    % n;
                inst.playlist_cursor
                    .last_picked
                    .store(pick + 1, std::sync::atomic::Ordering::Relaxed);
                pick
            }
            rbr_formats::fmod_studio::FmodPlaylistPlayMode::Shuffle if n > 1 => {
                let ord = std::sync::atomic::Ordering::Relaxed;
                let prev_raw = inst.playlist_cursor.last_picked.load(ord);
                let prev = prev_raw.checked_sub(1);
                let pick = if n <= 64 {
                    let mut pos_mask = 0u64;
                    for (i, v) in inst.variants.iter().enumerate() {
                        if v.weight > 0.0 {
                            pos_mask |= 1u64 << i;
                        }
                    }
                    if pos_mask == 0 {
                        0
                    } else {
                        let full_mask = pos_mask;
                        let mut used = inst.playlist_cursor.shuffle_used_mask.load(ord);
                        if (used & full_mask) == full_mask {
                            used = 0;
                        }
                        let mut avail_mask = full_mask & !used;
                        if used == 0
                            && let Some(p_idx) = prev
                            && p_idx < n
                        {
                            let without_prev = avail_mask & !(1u64 << p_idx);
                            if without_prev != 0 {
                                avail_mask = without_prev;
                            }
                        }
                        let mut total = 0.0f32;
                        for (i, v) in inst.variants.iter().enumerate() {
                            if (avail_mask & (1u64 << i)) != 0 {
                                total += v.weight.max(0.0);
                            }
                        }
                        let chosen = if total.is_finite() && total > 0.0 {
                            let mut rem = draw * total;
                            let mut picked = avail_mask.trailing_zeros() as usize;
                            for (i, v) in inst.variants.iter().enumerate() {
                                if (avail_mask & (1u64 << i)) != 0 && v.weight > 0.0 {
                                    picked = i;
                                    rem -= v.weight;
                                    if rem <= 0.0 {
                                        break;
                                    }
                                }
                            }
                            picked
                        } else {
                            avail_mask.trailing_zeros() as usize
                        };
                        used |= 1u64 << chosen;
                        if (used & full_mask) == full_mask {
                            used = 0;
                        }
                        inst.playlist_cursor.shuffle_used_mask.store(used, ord);
                        chosen
                    }
                } else {
                    let total: f32 = inst
                        .variants
                        .iter()
                        .enumerate()
                        .filter(|(i, v)| Some(*i) != prev && v.weight > 0.0)
                        .map(|(_, v)| v.weight)
                        .sum();
                    if total.is_finite() && total > 0.0 {
                        let mut rem = draw * total;
                        let mut picked = 0usize;
                        for (i, v) in inst.variants.iter().enumerate() {
                            if Some(i) == prev || v.weight <= 0.0 {
                                continue;
                            }
                            picked = i;
                            rem -= v.weight;
                            if rem <= 0.0 {
                                break;
                            }
                        }
                        picked
                    } else if let Some(p_idx) = prev
                        && inst.variants.get(p_idx).is_some_and(|v| v.weight > 0.0)
                    {
                        p_idx
                    } else {
                        inst.variants
                            .iter()
                            .position(|v| v.weight > 0.0)
                            .unwrap_or(0)
                    }
                };
                inst.playlist_cursor.last_picked.store(pick + 1, ord);
                pick
            }
            _ => {
                let total_w: f32 = inst.variants.iter().map(|v| v.weight.max(0.0)).sum();
                let mut rem = draw * total_w.max(1e-6);
                let mut pick = 0usize;
                for (i, v) in inst.variants.iter().enumerate() {
                    if v.weight <= 0.0 {
                        continue;
                    }
                    pick = i;
                    rem -= v.weight;
                    if rem <= 0.0 {
                        break;
                    }
                }
                pick
            }
        };
        let chosen = &inst.variants[chosen_idx];

        let mut fade_gain = 1.0f32;
        for fc in inst.fade_curves.iter().chain(&chosen.fade_curves) {
            fade_gain *= sanitize_f32(fc.eval(p.get(&fc.param_name)), 0.0).clamp(0.0, 1.0);
        }
        if fade_gain <= 1e-5 {
            return None;
        }

        let mut common_db = inst.base_volume_db + chosen.volume_db;
        let mut muted = common_db <= -79.5;
        if !muted {
            for vc in inst.volume_db_curves.iter().chain(&chosen.volume_db_curves) {
                let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
                if db <= -79.5 {
                    muted = true;
                    break;
                }
                common_db += db;
            }
        }
        if muted || common_db <= -79.5 {
            return None;
        }

        let route_lin = if inst.gain_paths.is_empty() {
            if inst.has_authored_routing { 0.0 } else { 1.0 }
        } else {
            let mut sum = 0.0f32;
            for path in &inst.gain_paths {
                let mut pdb = path.base_volume_db;
                let mut p_muted = pdb <= -79.5;
                if !p_muted {
                    for vc in &path.volume_db_curves {
                        let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
                        if db <= -79.5 {
                            p_muted = true;
                            break;
                        }
                        pdb += db;
                    }
                }
                if !p_muted && pdb > -79.5 {
                    sum += db_to_linear(pdb.clamp(-80.0, 15.0));
                }
            }
            sum
        };
        if route_lin <= 1e-5 {
            return None;
        }

        let mut semitones = inst.base_pitch_semitones + chosen.pitch_semitones;
        for pc in inst
            .pitch_semitone_curves
            .iter()
            .chain(&chosen.pitch_semitone_curves)
        {
            semitones += sanitize_f32(pc.eval(p.get(&pc.param_name)), 0.0);
        }
        if !inst.randomizers.is_empty() {
            let mut seed = draw
                .to_bits()
                .wrapping_add((inst_idx as u32).wrapping_mul(0x9E37_79B9))
                .wrapping_add((chosen.raw_sample_idx as u32).wrapping_mul(0x85EB_CA6B))
                | 1;
            for r in &inst.randomizers {
                if r.sample_index.is_none_or(|si| si == chosen.raw_sample_idx) {
                    let u = xorshift32(&mut seed);
                    let val = r.draw_value(u);
                    match r.property_id {
                        0 => common_db += val,
                        1 => semitones += val,
                        _ => {}
                    }
                }
            }
        }
        let pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
        let gain = if common_db <= -79.5 {
            0.0
        } else {
            db_to_linear(common_db.clamp(-80.0, 12.0)) * route_lin.min(4.0) * fade_gain * mv
        };
        if gain > 1e-5 && gain.is_finite() {
            Some((chosen_idx, gain, pitch))
        } else {
            None
        }
    }

    /// Evaluates all authored gates, volume/fade/pitch/sample curves, `MODU` extras, and playlist
    /// modes using `random_draw_01 in [0.0, 1.0)`.
    #[must_use]
    pub fn evaluate(
        &self,
        p: &FmodEvalParams,
        random_draw_01: f32,
        master_volume: f32,
    ) -> DiscreteEventOutcome {
        let mv = sanitize_f32(master_volume, 1.0).max(0.0);
        if mv <= 1e-6 {
            return DiscreteEventOutcome::EventExistsNoEligible;
        }
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let mut out = Vec::new();
        for (inst_idx, inst) in self.instruments.iter().enumerate() {
            if let Some((chosen_idx, gain, pitch)) = Self::eval_instrument(inst_idx, inst, p, draw, mv)
            {
                let chosen = &inst.variants[chosen_idx];
                out.push(FmodTriggeredClip {
                    sample_name: chosen.sample_name.clone(),
                    clip: Arc::clone(&chosen.clip),
                    gain,
                    pitch,
                });
            }
        }
        if out.is_empty() {
            DiscreteEventOutcome::EventExistsNoEligible
        } else {
            DiscreteEventOutcome::Triggered(out)
        }
    }

    /// Zero-allocation RT evaluation into a caller-provided stack array (no `Vec` or `String` allocs).
    pub fn eval_into_slice(
        &self,
        p: &FmodEvalParams,
        random_draw_01: f32,
        master_volume: f32,
        out: &mut [Option<RtTriggeredClip>],
    ) -> usize {
        let mv = sanitize_f32(master_volume, 1.0).max(0.0);
        if mv <= 1e-6 || out.is_empty() {
            return 0;
        }
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let mut written = 0usize;
        for (inst_idx, inst) in self.instruments.iter().enumerate() {
            if written >= out.len() {
                break;
            }
            if let Some((chosen_idx, gain, pitch)) = Self::eval_instrument(inst_idx, inst, p, draw, mv)
            {
                let chosen = &inst.variants[chosen_idx];
                out[written] = Some(RtTriggeredClip {
                    clip: Arc::clone(&chosen.clip),
                    gain,
                    pitch,
                });
                written += 1;
            }
        }
        written
    }
}

/// Pre-decoded bank-native discrete FMOD Studio event graphs (`gear_int/ext`, `backfire_int/ext`,
/// `blowoff_int/ext`, `ignition`) preserving authored gates, curves, and `master_volume`.
#[derive(Debug, Clone, Default)]
pub struct FmodOneShotBank {
    pub master_volume: f32,
    pub gear_int: Option<FmodDiscreteEvent>,
    pub gear_ext: Option<FmodDiscreteEvent>,
    pub backfire_int: Option<FmodDiscreteEvent>,
    pub backfire_ext: Option<FmodDiscreteEvent>,
    pub blowoff_int: Option<FmodDiscreteEvent>,
    pub blowoff_ext: Option<FmodDiscreteEvent>,
    pub ignition: Option<FmodDiscreteEvent>,
}

impl FmodOneShotBank {
    #[must_use]
    pub fn has_gear_event(&self) -> bool {
        self.gear_int.is_some() || self.gear_ext.is_some()
    }

    #[must_use]
    pub fn has_backfire_event(&self) -> bool {
        self.backfire_int.is_some() || self.backfire_ext.is_some()
    }

    #[must_use]
    pub fn has_blowoff_event(&self) -> bool {
        self.blowoff_int.is_some() || self.blowoff_ext.is_some()
    }

    /// Zero-allocation RT evaluation of `event:/gear_int` / `event:/gear_ext` driven directly by
    /// `FmodBankSynth::step_shift_recurrence`'s accepted shift decision (`0x14000aa00`).
    pub fn eval_gear_shift_into(
        &self,
        interior: bool,
        old_gear_idx: i32,
        new_gear_idx: i32,
        random_draw_01: f32,
        out: &mut [Option<RtTriggeredClip>],
    ) -> usize {
        // `NgpFmodDaemon.exe` (`0x14000a4f0`): `gear_int` and `gear_ext` are view-isolated
        // independently of whether the opposite camera view has playable instruments.
        let ev = if interior {
            self.gear_int.as_ref()
        } else {
            self.gear_ext.as_ref()
        };
        let Some(ev) = ev else {
            return 0;
        };
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let state = if new_gear_idx > old_gear_idx {
            0.6 + draw * 0.4
        } else if new_gear_idx < old_gear_idx {
            0.1 + draw * 0.4
        } else {
            0.0
        };
        let p = FmodEvalParams {
            gear: (new_gear_idx - 1) as f32,
            state,
            ..Default::default()
        };
        ev.eval_into_slice(&p, draw, self.master_volume, out)
    }

    /// Evaluates `event:/gear_int` or `event:/gear_ext` using daemon `0x14000aa00` parameters:
    /// `gear = (new_gear_idx - 1) as f32`, `state = (0.6 | 0.1) + draw * 0.4`.
    #[must_use]
    pub fn eval_gear_shift(
        &self,
        interior: bool,
        old_gear_idx: i32,
        new_gear_idx: i32,
        random_draw_01: f32,
    ) -> DiscreteEventOutcome {
        let ev = if interior {
            self.gear_int.as_ref()
        } else {
            self.gear_ext.as_ref()
        };
        let Some(ev) = ev else {
            return DiscreteEventOutcome::EventMissing;
        };
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let state = if new_gear_idx > old_gear_idx {
            0.6 + draw * 0.4
        } else if new_gear_idx < old_gear_idx {
            0.1 + draw * 0.4
        } else {
            0.0
        };
        let p = FmodEvalParams {
            gear: (new_gear_idx - 1) as f32,
            state,
            ..Default::default()
        };
        ev.evaluate(&p, draw, self.master_volume)
    }

    /// Evaluates `event:/backfire_int` or `event:/backfire_ext` using daemon `0x14000aa00` rule:
    /// `exhaustpop < 0.9` is zeroed to `0.0`.
    #[must_use]
    pub fn eval_backfire(
        &self,
        interior: bool,
        raw_intensity: f32,
        throttle: f32,
        random_draw_01: f32,
    ) -> DiscreteEventOutcome {
        let ev = if interior {
            self.backfire_int.as_ref()
        } else {
            self.backfire_ext.as_ref()
        };
        let Some(ev) = ev else {
            return DiscreteEventOutcome::EventMissing;
        };
        let intensity = sanitize_f32(raw_intensity, 0.0);
        // `NgpFmodDaemon.exe` (`0x14000aa00`): `if (fVar10 < 0.9) fVar10 = 0.0;`
        let exhaustpop = if intensity < 0.9 {
            0.0
        } else {
            intensity.clamp(0.0, 1.0)
        };
        let p = FmodEvalParams {
            exhaustpop,
            throttle: sanitize_f32(throttle, 0.0).clamp(0.0, 1.0),
            ..Default::default()
        };
        ev.evaluate(&p, random_draw_01, self.master_volume)
    }

    /// Evaluates `event:/blowoff_int` or `event:/blowoff_ext` with `valve = intensity`.
    #[must_use]
    pub fn eval_blowoff(
        &self,
        interior: bool,
        intensity: f32,
        random_draw_01: f32,
    ) -> DiscreteEventOutcome {
        let ev = if interior {
            self.blowoff_int.as_ref()
        } else {
            self.blowoff_ext.as_ref()
        };
        let Some(ev) = ev else {
            return DiscreteEventOutcome::EventMissing;
        };
        let p = FmodEvalParams {
            valve: sanitize_f32(intensity, 0.0).clamp(0.0, 1.0),
            ..Default::default()
        };
        ev.evaluate(&p, random_draw_01, self.master_volume)
    }

    /// Evaluates `event:/ignition` with `startup` & `battery` parameters (`0x14000aa00`).
    #[must_use]
    pub fn eval_ignition(
        &self,
        starter_active: bool,
        battery: f32,
        random_draw_01: f32,
    ) -> DiscreteEventOutcome {
        let Some(ev) = self.ignition.as_ref() else {
            return DiscreteEventOutcome::EventMissing;
        };
        let bat = sanitize_f32(battery, 0.0).clamp(0.0, 1.0);
        let startup = if starter_active && bat > 0.0 { 1.0 } else { 0.0 };
        let p = FmodEvalParams {
            startup,
            battery: if startup > 0.0 { bat } else { 0.0 },
            ..Default::default()
        };
        ev.evaluate(&p, random_draw_01, self.master_volume)
    }
}

/// Complete real-time native FMOD Studio car synthesizer (zero RT allocations after `prepare()`).
#[derive(Debug, Clone)]
pub struct FmodBankSynth {
    pub bank_name: String,
    pub master_volume: f32,
    engine_int: Option<FmodContinuousEvent>,
    engine_ext: Option<FmodContinuousEvent>,
    turbo: Option<FmodContinuousEvent>,
    transmission: Option<FmodContinuousEvent>,
    wind: Option<FmodContinuousEvent>,
    ignition: Option<FmodContinuousEvent>,
    wheels: [Option<FmodContinuousEvent>; 4],
    gear_int_rt: Option<FmodDiscreteRuntime>,
    gear_ext_rt: Option<FmodDiscreteRuntime>,
    backfire_int_rt: Option<FmodDiscreteRuntime>,
    backfire_ext_rt: Option<FmodDiscreteRuntime>,
    blowoff_int_rt: Option<FmodDiscreteRuntime>,
    blowoff_ext_rt: Option<FmodDiscreteRuntime>,
    last_gear_idx: i32,
    pending_accepted_shift: Option<(i32, i32)>,
    discrete_rng: u32,
    last_eval: FmodEvalParams,
    smooth_int_mix: f64,
    control_countdown: usize,
    /// Latched FMOD `"battery"` parameter (`NgpFmodDaemon.exe!0x14000b1eb..0x14000b269`, `A3-O4-3`):
    /// defaults to `1.0` and updates ONLY while engine is stopped and cranking (`startup = 1.0`).
    latched_battery: f32,
    /// Held discrete trigger parameter dwell state per view (`NgpFmodDaemon.exe!0x140009c30`,
    /// `0x14000a4f0`, `0x14000b11f`, `NGP.dll!0x100b3909`, `R1-A3b-1`, `R2-A3b-2`) so `cut=true,
    /// loop_count=0, 0-AHDSR` discrete `MUIT`s play out cleanly while active and freeze cleanly
    /// whenever their view or engine is paused (`0x14000a4f0`).
    discrete_dwell_int: DiscreteParamDwell,
    discrete_dwell_ext: DiscreteParamDwell,
}

#[derive(Debug, Clone, Copy, Default)]
struct DiscreteParamDwell {
    gear_state: f32,
    gear_state_rem_s: f32,
    exhaustpop: f32,
    exhaustpop_rem_s: f32,
    valve: f32,
    valve_peak: f32,
    valve_rem_s: f32,
    valve_dur_s: f32,
}

impl DiscreteParamDwell {
    fn step_gear(&mut self, dt_s: f32) {
        if self.gear_state_rem_s > 0.0 {
            self.gear_state_rem_s = (self.gear_state_rem_s - dt_s).max(0.0);
            if self.gear_state_rem_s <= 0.0 {
                self.gear_state = 0.0;
            }
        }
    }

    fn step_engine_events(&mut self, dt_s: f32) {
        if self.exhaustpop_rem_s > 0.0 {
            self.exhaustpop_rem_s = (self.exhaustpop_rem_s - dt_s).max(0.0);
            if self.exhaustpop_rem_s <= 0.0 {
                self.exhaustpop = 0.0;
            }
        }
        if self.valve_rem_s > 0.0 {
            self.valve_rem_s = (self.valve_rem_s - dt_s).max(0.0);
            self.valve = if self.valve_dur_s > 1e-4 && self.valve_rem_s > 0.0 {
                self.valve_peak * (self.valve_rem_s / self.valve_dur_s)
            } else {
                0.0
            };
        } else {
            self.valve = 0.0;
        }
    }
}

impl FmodBankSynth {
    /// Loads, parses, and decodes all active car events from `resolved` using `game_root`'s `fmod.dll`
    /// Vorbis setup codebook table. Returns the continuous synthesizer, bank summary, and discrete
    /// event bank.
    ///
    /// Provenance: `ngpfmod_daemon_x64:0x1400085a0` (bank + 13 event load), `fmod.dll` Vorbis codebook table.
    pub fn load(
        game_root: &Path,
        resolved: &ResolvedFmodBank,
    ) -> Option<(Self, FmodBankSummary, FmodOneShotBank)> {
        let codebooks = FmodVorbisCodebookTable::load_from_game_root(game_root).ok()?;
        let bank_bytes = fs::read(&resolved.bank_path).ok()?;
        let strings_bytes = resolved
            .strings_path
            .as_ref()
            .and_then(|p| fs::read(p).ok());
        let project = FmodStudioProject::parse(&bank_bytes, strings_bytes.as_deref()).ok()?;

        let mut pcm16 = 0usize;
        let mut vorbis = 0usize;
        for sec in &project.bank.fsb5_sections {
            match sec.mode {
                Fsb5Mode::Pcm16 => pcm16 += sec.samples.len(),
                Fsb5Mode::Vorbis => vorbis += sec.samples.len(),
                _ => {}
            }
        }
        let summary = FmodBankSummary {
            bank_name: resolved.bank_name.clone(),
            total_samples: project.bank.sample_count(),
            pcm16_samples: pcm16,
            vorbis_samples: vorbis,
        };

        // Decode ALL unique `(snd_idx, sample_idx)` pairs across ALL continuous AND discrete events
        // (preserving native FSB5 stereo samples for both continuous and discrete runtimes).
        const ALL_EVENT_PATHS: &[&str] = &[
            "event:/engine_int",
            "event:/engine_ext",
            "event:/turbo",
            "event:/transmission",
            "event:/wind",
            "event:/wheel",
            "event:/ignition",
            "event:/gear_int",
            "event:/gear_ext",
            "event:/backfire_int",
            "event:/backfire_ext",
            "event:/blowoff_int",
            "event:/blowoff_ext",
        ];

        let mut needed_samples = HashSet::new();
        for path in ALL_EVENT_PATHS {
            if let Some(ev) = project.event(path) {
                for inst in &ev.instruments {
                    for sref in &inst.samples {
                        needed_samples.insert((sref.snd_index, sref.sample_index));
                    }
                }
            }
        }

        let mut loop_pool: HashMap<(usize, usize), Arc<FmodPcmLoop>> = HashMap::new();
        for &(snd_idx, smp_idx) in &needed_samples {
            if let Ok(dec) = project
                .bank
                .decode_sample(&bank_bytes, snd_idx, smp_idx, &codebooks)
                && let Some(lp) = FmodPcmLoop::from_decoded(dec)
            {
                loop_pool.insert((snd_idx, smp_idx), Arc::new(lp));
            }
        }

        const INIT_SR: f32 = 48_000.0;
        let mods_for = |path: &str| -> &[FmodEventModulatorBinding] {
            project
                .event_modulators
                .get(path)
                .map_or(&[], Vec::as_slice)
        };
        let extra_for = |path: &str| -> &[FmodExtraPropCurve] {
            project
                .event_extra_prop_curves
                .get(path)
                .map_or(&[], Vec::as_slice)
        };
        let modes_for = |path: &str| -> &[FmodPlaylistPlayMode] {
            project
                .event_playlist_modes
                .get(path)
                .map_or(&[], Vec::as_slice)
        };
        let scurves_for = |path: &str| -> &[FmodSamplePropCurve] {
            project
                .event_sample_curves
                .get(path)
                .map_or(&[], Vec::as_slice)
        };
        let build_cont = |path: &str| {
            project.event(path).and_then(|e| {
                FmodContinuousEvent::from_graph_with_extras(
                    e,
                    mods_for(path),
                    extra_for(path),
                    modes_for(path),
                    scurves_for(path),
                    &loop_pool,
                    INIT_SR,
                )
            })
        };
        let cuts_for = |path: &str| -> &[bool] {
            project
                .event_instrument_cuts
                .get(path)
                .map_or(&[], Vec::as_slice)
        };
        let build_disc = |path: &str| {
            project.event(path).and_then(|e| {
                FmodDiscreteRuntime::from_graph_with_cuts(
                    e,
                    mods_for(path),
                    extra_for(path),
                    modes_for(path),
                    scurves_for(path),
                    cuts_for(path),
                    &loop_pool,
                    INIT_SR,
                )
            })
        };
        let engine_int = build_cont("event:/engine_int");
        let engine_ext = build_cont("event:/engine_ext");
        if engine_int.is_none() && engine_ext.is_none() {
            return None;
        }
        let turbo = build_cont("event:/turbo");
        let transmission = build_cont("event:/transmission");
        let wind = build_cont("event:/wind");
        let ignition = build_cont("event:/ignition");
        // Instantiate 4 independent `event:/wheel` voices matching `NgpFmodDaemon.exe` (`0x1400085a0`).
        let wheel_proto = build_cont("event:/wheel");
        let wheels: [Option<FmodContinuousEvent>; 4] = [
            wheel_proto.clone(),
            wheel_proto.clone(),
            wheel_proto.clone(),
            wheel_proto,
        ];

        let gear_int_rt = build_disc("event:/gear_int");
        let gear_ext_rt = build_disc("event:/gear_ext");
        let backfire_int_rt = build_disc("event:/backfire_int");
        let backfire_ext_rt = build_disc("event:/backfire_ext");
        let blowoff_int_rt = build_disc("event:/blowoff_int");
        let blowoff_ext_rt = build_disc("event:/blowoff_ext");

        // Honor explicit `[CarXX] masterVolume` floored only at `0.0` (matches daemon `0x14000b430`, no upper cap!).
        let master_volume = sanitize_f32(resolved.master_volume, 1.0).max(0.0);

        // `A3b-O2-11`: Build `FmodOneShotBank` strictly from already-decoded `loop_pool` clips
        // (zero re-decoding and zero cloning of continuous engine/wheel/wind loops) while
        // forwarding `MODU` extras, `playlist_modes`, and `FmodSamplePropCurve` for full parity.
        let mut clip_cache: HashMap<(usize, usize), Arc<AudioClip>> = HashMap::new();
        let compile_discrete = |path: &str, cache: &mut HashMap<(usize, usize), Arc<AudioClip>>| {
            project.event(path).map(|ev| {
                FmodDiscreteEvent::from_graph_with_extras(
                    ev,
                    mods_for(path),
                    extra_for(path),
                    modes_for(path),
                    scurves_for(path),
                    &loop_pool,
                    cache,
                )
            })
        };

        let oneshots = FmodOneShotBank {
            master_volume,
            gear_int: compile_discrete("event:/gear_int", &mut clip_cache),
            gear_ext: compile_discrete("event:/gear_ext", &mut clip_cache),
            backfire_int: compile_discrete("event:/backfire_int", &mut clip_cache),
            backfire_ext: compile_discrete("event:/backfire_ext", &mut clip_cache),
            blowoff_int: compile_discrete("event:/blowoff_int", &mut clip_cache),
            blowoff_ext: compile_discrete("event:/blowoff_ext", &mut clip_cache),
            ignition: compile_discrete("event:/ignition", &mut clip_cache),
        };

        let synth = Self {
            bank_name: resolved.bank_name.clone(),
            master_volume,
            engine_int,
            engine_ext,
            turbo,
            transmission,
            wind,
            ignition,
            wheels,
            gear_int_rt,
            gear_ext_rt,
            backfire_int_rt,
            backfire_ext_rt,
            blowoff_int_rt,
            blowoff_ext_rt,
            last_gear_idx: 1, // Neutral
            pending_accepted_shift: None,
            discrete_rng: 0x5A17_39C1,
            last_eval: FmodEvalParams {
                distance_m: 4.5,
                cone_angle_deg: 15.0,
                ..Default::default()
            },
            smooth_int_mix: 0.0,
            control_countdown: 0,
            latched_battery: 1.0,
            discrete_dwell_int: DiscreteParamDwell::default(),
            discrete_dwell_ext: DiscreteParamDwell::default(),
        };

        Some((synth, summary, oneshots))
    }

    /// Constructs a minimal `FmodBankSynth` wrapping a single continuous `engine_int` event
    /// (for deterministic end-to-end `MixerState` & Doppler-gate testing).
    #[must_use]
    pub fn from_engine_event(bank_name: String, engine_int: FmodContinuousEvent) -> Self {
        Self {
            bank_name,
            master_volume: 1.0,
            engine_int: Some(engine_int),
            engine_ext: None,
            turbo: None,
            transmission: None,
            wind: None,
            ignition: None,
            wheels: [None, None, None, None],
            gear_int_rt: None,
            gear_ext_rt: None,
            backfire_int_rt: None,
            backfire_ext_rt: None,
            blowoff_int_rt: None,
            blowoff_ext_rt: None,
            last_gear_idx: 1,
            pending_accepted_shift: None,
            discrete_rng: 0x5A17_39C1,
            last_eval: FmodEvalParams::default(),
            smooth_int_mix: 1.0,
            control_countdown: 0,
            latched_battery: 1.0,
            discrete_dwell_int: DiscreteParamDwell::default(),
            discrete_dwell_ext: DiscreteParamDwell::default(),
        }
    }

    /// Pre-prepares all event DSP chains for the negotiated device sample rate off the RT thread.
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        for ev in [
            self.engine_int.as_mut(),
            self.engine_ext.as_mut(),
            self.turbo.as_mut(),
            self.transmission.as_mut(),
            self.wind.as_mut(),
            self.ignition.as_mut(),
        ]
        .into_iter()
        .flatten()
        {
            ev.prepare(sr);
        }
        for w in self.wheels.iter_mut().flatten() {
            w.prepare(sr);
        }
        for drt in [
            self.gear_int_rt.as_mut(),
            self.gear_ext_rt.as_mut(),
            self.backfire_int_rt.as_mut(),
            self.backfire_ext_rt.as_mut(),
            self.blowoff_int_rt.as_mut(),
            self.blowoff_ext_rt.as_mut(),
        ]
        .into_iter()
        .flatten()
        {
            drt.prepare(sr);
        }
    }

    /// Resets shift fluctuation, gear state, voice phases, view blend, and all bus DSP states (RT-safe).
    pub fn reset(&mut self) {
        self.reset_with_gear(1);
    }

    /// Resets FMOD state while synchronizing `last_gear_idx` to `initial_gear_idx` (prevents a
    /// false shift fluctuation or clunk when seeking a replay directly into an arbitrary gear).
    pub fn reset_with_gear(&mut self, initial_gear_idx: i32) {
        self.last_gear_idx = initial_gear_idx;
        self.pending_accepted_shift = None;
        self.discrete_rng = 0x5A17_39C1;
        self.latched_battery = 1.0;
        self.discrete_dwell_int = DiscreteParamDwell::default();
        self.discrete_dwell_ext = DiscreteParamDwell::default();
        self.last_eval = FmodEvalParams {
            distance_m: 4.5,
            cone_angle_deg: 15.0,
            gear: (initial_gear_idx - 1) as f32,
            ..Default::default()
        };
        self.smooth_int_mix = 0.0;
        self.control_countdown = 0;
        for ev in [
            self.engine_int.as_mut(),
            self.engine_ext.as_mut(),
            self.turbo.as_mut(),
            self.transmission.as_mut(),
            self.wind.as_mut(),
            self.ignition.as_mut(),
        ]
        .into_iter()
        .flatten()
        {
            ev.reset();
        }
        for w in self.wheels.iter_mut().flatten() {
            w.reset();
        }
        for drt in [
            self.gear_int_rt.as_mut(),
            self.gear_ext_rt.as_mut(),
            self.backfire_int_rt.as_mut(),
            self.backfire_ext_rt.as_mut(),
            self.blowoff_int_rt.as_mut(),
            self.blowoff_ext_rt.as_mut(),
        ]
        .into_iter()
        .flatten()
        {
            drt.reset();
        }
    }

    /// Synchronizes cached listener/vehicle parameters (`distance`, `event cone angle`, `rpms`,
    /// `car_speed`, etc.) from `AudioVehicleParams` so discrete triggers before the first control
    /// block still evaluate authored 3D bus attenuation curves faithfully.
    pub fn sync_listener_from_params(&mut self, params: &AudioVehicleParams) {
        self.last_eval.rpms = sanitize_f32(params.engine_rpm, 0.0).clamp(0.0, 20_000.0);
        self.last_eval.throttle = sanitize_f32(params.throttle, 0.0).clamp(0.0, 1.0);
        self.last_eval.brake = sanitize_f32(params.brake, 0.0).clamp(0.0, 1.0);
        self.last_eval.boost = if params.has_fmod_boost {
            sanitize_f32(params.fmod_boost_norm, 0.0).clamp(0.0, 1.0)
        } else {
            sanitize_f32(params.boost_norm, 0.0).clamp(0.0, 1.0)
        };
        self.last_eval.car_speed_kmh =
            (sanitize_f32(params.speed_mps, 0.0) * 3.6).clamp(0.0, 500.0);
        self.last_eval.distance_m = sanitize_f32(params.camera_distance_m, 4.5).clamp(0.0, 1500.0);
        self.last_eval.cone_angle_deg =
            sanitize_f32(params.camera_cone_deg, 0.0).clamp(0.0, 180.0);
        // `R1-A3b-1` & `A3b-O7-2`: prefer exact 360° listener-relative `source_azimuth_deg`
        // (`[-180°, +180°]` from `atan2(rel.x, -rel.z)`), falling back to `source_pan.asin()` only
        // when legacy callers leave `source_azimuth_deg` non-finite (`NaN`).
        self.last_eval.azimuth_deg = if params.source_azimuth_deg.is_finite() {
            params.source_azimuth_deg.clamp(-180.0, 180.0)
        } else {
            sanitize_f32(params.source_pan, 0.0)
                .clamp(-1.0, 1.0)
                .asin()
                .to_degrees()
        };
    }

    /// Triggers authored `event:/gear_int` / `event:/gear_ext` directly in the stereo DSP runtime,
    /// inheriting live 3D listener `distance` and `event cone angle` parameters.
    ///
    /// Strictly honors `NgpFmodDaemon.exe` (`0x14000a4f0`) view isolation: never falls back to the
    /// opposite camera view when the active view's event has no playable samples.
    pub fn trigger_gear_shift(
        &mut self,
        interior: bool,
        old_gear_idx: i32,
        new_gear_idx: i32,
        random_draw_01: f32,
    ) -> bool {
        let mut p = self.last_eval;
        let rt = if interior {
            self.gear_int_rt.as_mut()
        } else {
            self.gear_ext_rt.as_mut()
        };
        let Some(rt) = rt else {
            return false;
        };
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let state = if new_gear_idx > old_gear_idx {
            0.6 + draw * 0.4
        } else if new_gear_idx < old_gear_idx {
            0.1 + draw * 0.4
        } else {
            0.0
        };
        p.gear = (new_gear_idx - 1) as f32;
        p.state = state;
        // Exact `NgpFmodDaemon.exe` (`A3b-O1-1`): zero `EventInstance::setVolume` attenuation.
        let ok = rt.trigger(&p, draw, 1.0);
        if ok {
            // `NgpFmodDaemon.exe!0x140009c30` & `0x14000a4f0` (`R1-A3b-1`, `R2-A3b-2`): hold shift
            // `state` on the active view's dwell only so opposite-view triggers never clobber a paused view.
            let dwell = if interior {
                &mut self.discrete_dwell_int
            } else {
                &mut self.discrete_dwell_ext
            };
            dwell.gear_state = state;
            dwell.gear_state_rem_s = if state > 0.0 { 0.20 } else { 0.0 };
        }
        ok
    }

    /// Triggers authored `event:/backfire_int` / `event:/backfire_ext` (`0x14000aa00`: `< 0.9 -> 0.0`),
    /// inheriting live 3D listener `distance` and `event cone angle` parameters.
    pub fn trigger_backfire(
        &mut self,
        interior: bool,
        raw_intensity: f32,
        throttle: f32,
        random_draw_01: f32,
    ) -> bool {
        let mut p = self.last_eval;
        let rt = if interior {
            self.backfire_int_rt.as_mut()
        } else {
            self.backfire_ext_rt.as_mut()
        };
        let Some(rt) = rt else {
            return false;
        };
        let intensity = sanitize_f32(raw_intensity, 0.0);
        let exhaustpop = if intensity < 0.9 {
            0.0
        } else {
            intensity.clamp(0.0, 1.0)
        };
        p.exhaustpop = exhaustpop;
        p.throttle = sanitize_f32(throttle, 0.0).clamp(0.0, 1.0);
        // Exact `NgpFmodDaemon.exe` (`A3b-O1-1`): zero `EventInstance::setVolume` attenuation.
        let ok = rt.trigger(&p, random_draw_01, 1.0);
        if ok {
            // `NgpFmodDaemon.exe!0x14000b11f` & `0x14000a4f0` (`R1-A3b-1`, `R2-A3b-2`): hold
            // `exhaustpop` on the active view's dwell only.
            let dwell = if interior {
                &mut self.discrete_dwell_int
            } else {
                &mut self.discrete_dwell_ext
            };
            dwell.exhaustpop = exhaustpop;
            dwell.exhaustpop_rem_s = if exhaustpop >= 0.9 { 0.30 } else { 0.0 };
        }
        ok
    }

    /// Triggers authored `event:/blowoff_int` / `event:/blowoff_ext` in the stereo DSP runtime,
    /// inheriting live 3D listener `distance` and `event cone angle` parameters.
    pub fn trigger_blowoff(
        &mut self,
        interior: bool,
        intensity: f32,
        random_draw_01: f32,
    ) -> bool {
        let mut p = self.last_eval;
        let rt = if interior {
            self.blowoff_int_rt.as_mut()
        } else {
            self.blowoff_ext_rt.as_mut()
        };
        let Some(rt) = rt else {
            return false;
        };
        let inten = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        p.valve = inten;
        // Exact `NgpFmodDaemon.exe!0x14000b26f..0x14000b2d1` (`A3b-O1-1`): blowoff drives `"valve"`
        // parameter curves with unity instance gain (no extra `0.85 * inten.clamp(0.3, 1.0)`).
        let ok = rt.trigger(&p, random_draw_01, 1.0);
        if ok {
            // `NGP.dll!0x100b3909..0x100b392c` & `0x14000a4f0` (`R1-A3b-1`, `R2-A3b-2`): smoothly
            // decay `valve` on the active view's dwell only.
            let dur = (inten * 0.65).clamp(0.25, 0.65);
            let dwell = if interior {
                &mut self.discrete_dwell_int
            } else {
                &mut self.discrete_dwell_ext
            };
            dwell.valve = inten;
            dwell.valve_peak = inten;
            dwell.valve_rem_s = if inten >= 0.01 { dur } else { 0.0 };
            dwell.valve_dur_s = dur;
        }
        ok
    }

    #[must_use]
    pub fn is_discrete_int_active(&self) -> bool {
        self.gear_int_rt.as_ref().is_some_and(FmodDiscreteRuntime::is_active)
            || self
                .backfire_int_rt
                .as_ref()
                .is_some_and(FmodDiscreteRuntime::is_active)
            || self
                .blowoff_int_rt
                .as_ref()
                .is_some_and(FmodDiscreteRuntime::is_active)
    }

    #[must_use]
    pub fn discrete_dsp_stage_count(&self) -> usize {
        [
            self.gear_int_rt.as_ref(),
            self.gear_ext_rt.as_ref(),
            self.backfire_int_rt.as_ref(),
            self.backfire_ext_rt.as_ref(),
            self.blowoff_int_rt.as_ref(),
            self.blowoff_ext_rt.as_ref(),
        ]
        .into_iter()
        .flatten()
        .map(FmodDiscreteRuntime::dsp_stage_count)
        .sum()
    }

    #[must_use]
    pub fn layer_counts(&self) -> (usize, usize) {
        (
            self.engine_int.as_ref().map_or(0, |e| e.layers.len()),
            self.engine_ext.as_ref().map_or(0, |e| e.layers.len()),
        )
    }

    #[must_use]
    pub fn engine_int_phase(&self) -> f64 {
        self.engine_int.as_ref().map_or(0.0, |e| e.first_layer_phase())
    }

    #[must_use]
    pub fn engine_ext_phase(&self) -> f64 {
        self.engine_ext.as_ref().map_or(0.0, |e| e.first_layer_phase())
    }

    #[must_use]
    pub fn accepted_gear_idx(&self) -> i32 {
        self.last_gear_idx
    }

    /// Consumes the latest gear shift `(old_gear_idx, new_gear_idx)` accepted by the daemon
    /// debounce recurrence so discrete `gear_int`/`gear_ext` dispatch shares the exact decision.
    pub fn take_accepted_shift(&mut self) -> Option<(i32, i32)> {
        self.pending_accepted_shift.take()
    }

    #[must_use]
    pub fn fluctuation_levels(&self) -> (f32, f32, f32) {
        (
            self.engine_int.as_ref().map_or(0.0, |e| e.fluctuation),
            self.engine_ext.as_ref().map_or(0.0, |e| e.fluctuation),
            self.transmission.as_ref().map_or(0.0, |e| e.fluctuation),
        )
    }

    #[must_use]
    pub fn has_wheel_event(&self) -> bool {
        self.wheels[0].is_some()
    }

    #[must_use]
    pub fn has_ignition_event(&self) -> bool {
        self.ignition.is_some()
    }

    #[must_use]
    pub fn dsp_stage_count(&self) -> usize {
        [
            self.engine_int.as_ref(),
            self.engine_ext.as_ref(),
            self.turbo.as_ref(),
            self.transmission.as_ref(),
            self.wind.as_ref(),
            self.ignition.as_ref(),
            self.wheels[0].as_ref(),
        ]
        .into_iter()
        .flatten()
        .map(FmodContinuousEvent::dsp_stage_count)
        .sum()
    }

    /// Steps the exact `NgpFmodDaemon.exe` (`0x14000aa00`) shift debounce + fluctuation recurrence
    /// over interval `dt_s`. Returns `Some((old_gear, new_gear))` when a shift is accepted.
    ///
    /// Provenance: ngpfmod_daemon_x64:0x14000aa00
    pub fn step_shift_recurrence(&mut self, requested_gear_idx: i32, dt_s: f32) -> Option<(i32, i32)> {
        let dt = sanitize_f32(dt_s, 0.0).max(0.0);
        let mut accepted: Option<(i32, i32)> = None;
        let mut spike = false;

        if requested_gear_idx != self.last_gear_idx {
            let any_active = self.engine_int.as_ref().is_some_and(|e| e.fluctuation > 0.0)
                || self.engine_ext.as_ref().is_some_and(|e| e.fluctuation > 0.0)
                || self
                    .transmission
                    .as_ref()
                    .is_some_and(|e| e.fluctuation > 0.0);
            if any_active {
                // `0x14000adac`: debounce holds previous gear, halves active fluctuation,
                // AND falls through to the `else` branch applying elapsed-time linear decay!
                for ev in [
                    self.engine_int.as_mut(),
                    self.engine_ext.as_mut(),
                    self.transmission.as_mut(),
                ]
                .into_iter()
                .flatten()
                {
                    ev.fluctuation *= 0.5;
                }
            } else {
                let old = self.last_gear_idx;
                self.last_gear_idx = requested_gear_idx;
                accepted = Some((old, requested_gear_idx));
                spike = true;
            }
        }

        if spike {
            for ev in [
                self.engine_int.as_mut(),
                self.engine_ext.as_mut(),
                self.transmission.as_mut(),
            ]
            .into_iter()
            .flatten()
            {
                if ev.fluctuation_length_s > 1e-3 {
                    ev.fluctuation = 1.0;
                }
            }
        } else {
            for ev in [
                self.engine_int.as_mut(),
                self.engine_ext.as_mut(),
                self.transmission.as_mut(),
            ]
            .into_iter()
            .flatten()
            {
                ev.decay_fluctuation(dt);
            }
        }
        accepted
    }

    /// True when this FMOD bank provides its own `event:/wind` continuous event (suppressing
    /// duplicate stock `Audio/Ambient/wind.wav` car-speed wind playback).
    #[inline]
    #[must_use]
    pub fn has_wind_event(&self) -> bool {
        self.wind.is_some()
    }

    /// Synthesizes one mono audio sample (compatibility wrapper over `next_stereo_sample`).
    pub fn next_sample(&mut self, params: &AudioVehicleParams, out_sample_rate: f32) -> f32 {
        let (l, r) = self.next_stereo_sample(params, out_sample_rate, 1.0);
        0.5 * (l + r)
    }

    /// Synthesizes one stereo audio sample `(L, R)` from the live FMOD Studio car bank graph,
    /// evaluating gates/curves from PHYSICAL telemetry and applying `doppler_pitch` strictly to
    /// playback pitch.
    ///
    /// Provenance: `ngpfmod_daemon_x64:0x14000a4f0` (interior/exterior view & startup pause),
    /// `ngpfmod_daemon_x64:0x14000aa00` (parameter feed, 4× wheel speeds & shift fluctuation).
    pub fn next_stereo_sample(
        &mut self,
        params: &AudioVehicleParams,
        out_sample_rate: f32,
        doppler_pitch: f32,
    ) -> (f32, f32) {
        let sr = normalize_sample_rate(out_sample_rate);
        let doppler = sanitize_f32(doppler_pitch, 1.0).clamp(0.5, 2.0);
        // Pause continuous engine/turbo whenever engine is not running (`0x14000a4f0`: stalled or cranking).
        let engine_paused = !params.engine_running;

        // `NGP.dll!0x100b37b1..0x100b385a` (`A3-O4-2`): feeds `abs(omega*r*3.6)` with `< 1.0 -> 0.0`
        // deadband and zero `wheel_grounded` mute gate.
        let wheel_speeds: [f32; 4] = if params.has_per_wheel_state {
            params.wheel_speeds_kmh.map(|w| {
                let s = sanitize_f32(w, 0.0).abs().clamp(0.0, 350.0);
                if s < 1.0 { 0.0 } else { s }
            })
        } else {
            let s = sanitize_f32(params.wheel_speed_kmh, 0.0).abs().clamp(0.0, 350.0);
            let s = if s < 1.0 { 0.0 } else { s };
            [s; 4]
        };

        if self.control_countdown == 0 {
            self.control_countdown = CONTROL_BLOCK_SAMPLES;
            let block_dt = CONTROL_BLOCK_SAMPLES as f32 / sr;
            // Exact `NGP.dll!0x100b3865..0x100b388a`: `trans_wheel_kmh` applies `.abs()` + `< 1.0`
            // deadband identically in both per-wheel and scalar fallback paths (`wheel_speeds[0]`).
            let trans_wheel_kmh = if params.has_per_wheel_state {
                0.25 * (wheel_speeds[0] + wheel_speeds[1] + wheel_speeds[2] + wheel_speeds[3])
            } else {
                wheel_speeds[0]
            };

            let fmod_boost = if params.has_fmod_boost {
                sanitize_f32(params.fmod_boost_norm, 0.0).clamp(0.0, 1.0)
            } else {
                sanitize_f32(params.boost_norm, 0.0).clamp(0.0, 1.0)
            };
            // `NgpFmodDaemon.exe!0x14000b1eb..0x14000b269` (`A3-O4-3`): update `"battery"` and set
            // `"startup" = 1.0` ONLY when engine is stopped and cranking; otherwise set ONLY
            // `"startup" = 0.0`, keeping `"battery"` latched (default `1.0`).
            let cranking = params.starter_active && !params.engine_running;
            let crank_bat = sanitize_f32(params.battery_health, 1.0).clamp(0.0, 1.0);
            if cranking && crank_bat > 0.0 {
                self.latched_battery = crank_bat;
            }
            let startup_val = if cranking && crank_bat > 0.0 { 1.0 } else { 0.0 };
            let car_pan = sanitize_f32(params.source_pan, 0.0).clamp(-1.0, 1.0);
            // `A3b-O7-2` (`fmodstudio.dll!0x1800fa314`): use full `[-180°, +180°]` 3D azimuth
            // when provided, avoiding `asin()` forward-hemisphere folding of rear sources.
            let car_az_deg = if params.source_azimuth_deg.is_finite() {
                params.source_azimuth_deg.clamp(-180.0, 180.0)
            } else {
                car_pan.asin().to_degrees()
            };
            let mut eval = FmodEvalParams {
                rpms: sanitize_f32(params.engine_rpm, 0.0).clamp(0.0, 20_000.0),
                throttle: sanitize_f32(params.throttle, 0.0).clamp(0.0, 1.0),
                brake: sanitize_f32(params.brake, 0.0).clamp(0.0, 1.0),
                fluctuation: 0.0,
                boost: fmod_boost,
                wheel_speed_kmh: trans_wheel_kmh,
                car_speed_kmh: (sanitize_f32(params.speed_mps, 0.0) * 3.6).clamp(0.0, 500.0),
                gear: (self.last_gear_idx - 1) as f32,
                distance_m: sanitize_f32(params.camera_distance_m, 4.5).clamp(0.0, 1500.0),
                cone_angle_deg: sanitize_f32(params.camera_cone_deg, 0.0).clamp(0.0, 180.0),
                azimuth_deg: car_az_deg,
                startup: startup_val,
                battery: self.latched_battery,
                ..Default::default()
            };
            self.last_eval = eval;

            // `A3-R2-3`, `A3b-O7-1`, `R1-A3b-1`, `R2-A3b-2`, `R3-A3b-1` (`NgpFmodDaemon.exe!0x14000a4f0`,
            // `0x14000ae67..0x14000b2cf`): gate per-view discrete dwell countdowns and
            // `update_discrete_params` strictly on the immediate active view (`params.interior_view`
            // / `!params.interior_view`, plus `!engine_paused` for `backfire`/`blowoff`) so the
            // 230 ms crossfade tail never expires a 200 ms `gear_state` dwell while fading out!
            let int_active = params.interior_view;
            let ext_active = !params.interior_view;
            if int_active {
                self.discrete_dwell_int.step_gear(block_dt);
                let mut int_gear_eval = eval;
                int_gear_eval.state = self.discrete_dwell_int.gear_state;
                if let Some(drt) = self.gear_int_rt.as_mut() {
                    drt.update_listener_bus_gains_with_dt(&int_gear_eval, block_dt);
                    drt.update_discrete_params(&int_gear_eval);
                }
                if !engine_paused {
                    self.discrete_dwell_int.step_engine_events(block_dt);
                    let mut int_eng_eval = eval;
                    int_eng_eval.exhaustpop = self.discrete_dwell_int.exhaustpop;
                    int_eng_eval.valve = self.discrete_dwell_int.valve;
                    for drt in [self.backfire_int_rt.as_mut(), self.blowoff_int_rt.as_mut()]
                        .into_iter()
                        .flatten()
                    {
                        drt.update_listener_bus_gains_with_dt(&int_eng_eval, block_dt);
                        drt.update_discrete_params(&int_eng_eval);
                    }
                }
            }
            if ext_active {
                self.discrete_dwell_ext.step_gear(block_dt);
                let mut ext_gear_eval = eval;
                ext_gear_eval.state = self.discrete_dwell_ext.gear_state;
                if let Some(drt) = self.gear_ext_rt.as_mut() {
                    drt.update_listener_bus_gains_with_dt(&ext_gear_eval, block_dt);
                    drt.update_discrete_params(&ext_gear_eval);
                }
                if !engine_paused {
                    self.discrete_dwell_ext.step_engine_events(block_dt);
                    let mut ext_eng_eval = eval;
                    ext_eng_eval.exhaustpop = self.discrete_dwell_ext.exhaustpop;
                    ext_eng_eval.valve = self.discrete_dwell_ext.valve;
                    for drt in [self.backfire_ext_rt.as_mut(), self.blowoff_ext_rt.as_mut()]
                        .into_iter()
                        .flatten()
                    {
                        drt.update_listener_bus_gains_with_dt(&ext_eng_eval, block_dt);
                        drt.update_discrete_params(&ext_eng_eval);
                    }
                }
            }

            if let Some((old_g, new_g)) = self.step_shift_recurrence(params.gear_idx, block_dt) {
                self.pending_accepted_shift = Some((old_g, new_g));
                eval.gear = (self.last_gear_idx - 1) as f32;
                self.last_eval.gear = eval.gear;
                let draw = xorshift32(&mut self.discrete_rng);
                self.trigger_gear_shift(params.interior_view, old_g, new_g, draw);
            }

            if let Some(ev) = &mut self.engine_int {
                ev.update_targets_with_dt(eval, block_dt);
            }
            if let Some(ev) = &mut self.engine_ext {
                ev.update_targets_with_dt(eval, block_dt);
            }
            if let Some(ev) = &mut self.turbo {
                ev.update_targets_with_dt(eval, block_dt);
            }
            if let Some(ev) = &mut self.transmission {
                ev.update_targets_with_dt(eval, block_dt);
            }
            if let Some(ev) = &mut self.wind {
                // `NgpFmodDaemon.exe!0x140009530..0x1400095a0` (`A3-O2-1`, `A3b-O6-2`): `event:/wind`
                // is pinned to listener attributes (`distance = 0.0`, `azimuth = 0.0`), so external/TV
                // cameras neither roll off nor pan wind through its `BEFB 27` `FMOD Pan` DSP.
                let mut wind_eval = eval;
                wind_eval.distance_m = 0.0;
                wind_eval.azimuth_deg = 0.0;
                ev.update_targets_with_dt(wind_eval, block_dt);
            }
            if let Some(ev) = &mut self.ignition {
                ev.update_targets_with_dt(eval, block_dt);
            }
            const DEFAULT_WHEEL_PAN_EVAL: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
            for (wi, w_ev) in self.wheels.iter_mut().enumerate() {
                if let Some(ev) = w_ev {
                    let mut weval = eval;
                    weval.wheel_speed_kmh = wheel_speeds[wi];
                    weval.azimuth_deg = if params.wheel_azimuths_deg[wi].is_finite() {
                        params.wheel_azimuths_deg[wi].clamp(-180.0, 180.0)
                    } else {
                        sanitize_f32(params.wheel_pans[wi], DEFAULT_WHEEL_PAN_EVAL[wi])
                            .clamp(-1.0, 1.0)
                            .asin()
                            .to_degrees()
                    };
                    ev.update_targets_with_dt(weval, block_dt);
                }
            }
        }
        self.control_countdown -= 1;

        // Smooth per-sample gain/pitch interpolation (~4 ms) & click-free view crossfade (~25 ms).
        // Compute view blend in `f64` so 192/384 kHz never stalls in `f32` ULP before snapping to 0/1!
        let alpha_voice = (1.0 - (-1.0 / (0.004 * f64::from(sr))).exp()) as f32;
        let alpha_view = 1.0 - (-1.0 / (0.025 * f64::from(sr))).exp();
        let target_int = if params.interior_view { 1.0f64 } else { 0.0f64 };
        self.smooth_int_mix += (target_int - self.smooth_int_mix) * alpha_view;
        if (target_int - self.smooth_int_mix).abs() < 1e-4 {
            self.smooth_int_mix = target_int;
        }
        let int_mix = self.smooth_int_mix as f32;
        let ext_mix = (1.0 - self.smooth_int_mix) as f32;

        let mut mix_l = 0.0f32;
        let mut mix_r = 0.0f32;

        // Single fallback pan for the rare bank events that omit a 3D `BEFB 27` `Pan` DSP
        // (`A3b-O6-2`), while `Pan`-equipped events (820 DSPs across 57/57 banks) keep their
        // exact bank-authored 3D surround matrix and `event:/wind` stays listener-pinned.
        // `R1-A3b-3`: follow smoothed `params.source_pan` continuously without snapping on
        // `params.interior_view` flips during exterior->interior crossfades.
        let car_pan = sanitize_f32(params.source_pan, 0.0).clamp(-1.0, 1.0);
        let fb_pl = ((1.0 - car_pan) * 0.5).sqrt() * std::f32::consts::SQRT_2;
        let fb_pr = ((1.0 + car_pan) * 0.5).sqrt() * std::f32::consts::SQRT_2;
        let apply_fallback_pan = |l: f32, r: f32, has_3d_pan: bool| -> (f32, f32) {
            if has_3d_pan {
                (l, r)
            } else {
                (l * fb_pl, r * fb_pr)
            }
        };

        // `0x14000a4f0`: pause inactive interior/exterior event once crossfade finishes (freezes
        // phase!) independently of whether the opposite view's slot is populated.
        if !engine_paused {
            if let Some(ev) = &mut self.engine_int
                && int_mix > 1e-4
            {
                let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                mix_l += l * int_mix;
                mix_r += r * int_mix;
            }
            if let Some(ev) = &mut self.engine_ext
                && ext_mix > 1e-4
            {
                let has_pan = ev.has_active_3d_pan();
                let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                let (pl, pr) = apply_fallback_pan(l, r, has_pan);
                mix_l += pl * ext_mix;
                mix_r += pr * ext_mix;
            }
            if let Some(ev) = &mut self.turbo {
                let has_pan = ev.has_active_3d_pan();
                let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                let (pl, pr) = apply_fallback_pan(l, r, has_pan);
                mix_l += pl;
                mix_r += pr;
            }
        }

        if let Some(ev) = &mut self.transmission {
            let has_pan = ev.has_active_3d_pan();
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
            let (pl, pr) = apply_fallback_pan(l, r, has_pan);
            mix_l += pl;
            mix_r += pr;
        }
        if let Some(ev) = &mut self.wind
            && int_mix > 1e-4
        {
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, 1.0);
            mix_l += l * int_mix;
            mix_r += r * int_mix;
        }
        if let Some(ev) = &mut self.ignition {
            let has_pan = ev.has_active_3d_pan();
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
            let (pl, pr) = apply_fallback_pan(l, r, has_pan);
            mix_l += pl;
            mix_r += pr;
        }

        // Discrete view-specific stereo+DSP runtimes (`gear_int/ext`, `backfire_int/ext`, `blowoff_int/ext`)
        // honoring daemon `0x14000a4f0` (`0x14000a799..0x14000a9cf`):
        // - `gear_int/ext` pause only on inactive view.
        // - `backfire_int/ext` & `blowoff_int/ext` pause on BOTH inactive view AND `engine_paused`
        //   (`!params.engine_running`, freezing phase & DSP tail immediately on stall/crank).
        if int_mix > 1e-4 {
            if let Some(rt) = self.gear_int_rt.as_mut() {
                let (l, r) = rt.next_stereo_sample(sr, doppler);
                mix_l += l * int_mix;
                mix_r += r * int_mix;
            }
            if !engine_paused {
                for rt in [self.backfire_int_rt.as_mut(), self.blowoff_int_rt.as_mut()]
                    .into_iter()
                    .flatten()
                {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * int_mix;
                    mix_r += r * int_mix;
                }
            }
        }
        if ext_mix > 1e-4 {
            if let Some(rt) = self.gear_ext_rt.as_mut() {
                let has_pan = rt.has_active_3d_pan();
                let (l, r) = rt.next_stereo_sample(sr, doppler);
                let (pl, pr) = apply_fallback_pan(l, r, has_pan);
                mix_l += pl * ext_mix;
                mix_r += pr * ext_mix;
            }
            if !engine_paused {
                for rt in [self.backfire_ext_rt.as_mut(), self.blowoff_ext_rt.as_mut()]
                    .into_iter()
                    .flatten()
                {
                    let has_pan = rt.has_active_3d_pan();
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    let (pl, pr) = apply_fallback_pan(l, r, has_pan);
                    mix_l += pl * ext_mix;
                    mix_r += pr * ext_mix;
                }
            }
        }

        // 4 independent `event:/wheel` voices with listener-relative 3D pan localization (`0x1400094b0`).
        // `NGP.dll!0x100b37b1..0x100b385a` + `NgpFmodDaemon.exe!0x14000a647..0x14000a747` (`A3-O4-2`):
        // wheel voices run continuously (zero airborne mute, zero synthetic `0.14` attenuation).
        // `A3b-O6-2` & `R1-A3b-2`: honor both 3D `Pan(mode=2)` (53/57 banks) AND explicit Mono
        // Output `Pan(mode=0)` (4/57 banks: `306_maxi_B`, `BMW_M1_GrpB`, `BMW_M3_E30`,
        // `Skoda_Fabia_R5_evo_L`), falling back with unity-center `SQRT_2` constant-power panning
        // only when an event omits both.
        const DEFAULT_WHEEL_PAN: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
        for (wi, w_ev) in self.wheels.iter_mut().enumerate() {
            if let Some(ev) = w_ev {
                let has_pan = ev.has_active_3d_pan() || ev.has_mono_output_pan();
                let (wl, wr) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                if has_pan {
                    mix_l += wl;
                    mix_r += wr;
                } else {
                    let wm = 0.5 * (wl + wr);
                    let pan =
                        sanitize_f32(params.wheel_pans[wi], DEFAULT_WHEEL_PAN[wi]).clamp(-1.0, 1.0);
                    let pl = ((1.0 - pan) * 0.5).sqrt() * std::f32::consts::SQRT_2;
                    let pr = ((1.0 + pan) * 0.5).sqrt() * std::f32::consts::SQRT_2;
                    mix_l += wm * pl;
                    mix_r += wm * pr;
                }
            }
        }

        // `NgpFmodDaemon.exe!0x14000b5b2` (`A3-O4-2`): scale directly by `master_volume` (no duplicate `0.62`).
        let scale = self.master_volume;
        let out_l = mix_l * scale;
        let out_r = mix_r * scale;
        (
            if out_l.is_finite() { out_l } else { 0.0 },
            if out_r.is_finite() { out_r } else { 0.0 },
        )
    }
}

#[inline]
fn db_to_linear(db: f32) -> f32 {
    if !db.is_finite() || db <= -79.5 {
        0.0
    } else {
        10.0f32.powf(db.clamp(-80.0, 24.0) / 20.0)
    }
}

#[cfg(test)]
mod unsorted_lookup_tests {
    use super::*;
    use rbr_formats::fmod_studio::{FmodCurve, FmodCurvePoint, FmodMap};

    fn assert_f32_exact(a: f32, b: f32, has_powf: bool, ctx: &str) {
        if a.is_nan() && b.is_nan() {
            return;
        }
        if cfg!(miri) && has_powf {
            // Miri intentionally injects small non-deterministic ULP perturbations into `f32::powf`.
            let tol = 1e-5 * a.abs().max(b.abs()).max(1.0);
            assert!(
                (a - b).abs() <= tol,
                "{ctx}: compiled={a:?} vs ref={b:?} (diff={}, tol={tol})",
                (a - b).abs()
            );
        } else {
            assert_eq!(a.to_bits(), b.to_bits(), "{ctx}: compiled={a:?} vs ref={b:?}");
        }
    }

    #[test]
    fn compiled_unsorted_curve_and_map_match_sequential_eval_bit_for_bit() {
        let mut rng = 0x1234_5678u32;
        let mut next_u32 = || {
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            rng
        };

        // Explicit edge topologies: vertical step chains, decreasing x, first_x > last_x,
        // first_x == last_x, -0.0, NaN shape, unsorted map.
        let edge_curves: Vec<FmodBoundCurve> = vec![
            FmodBoundCurve {
                param_name: "distance".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 10.0, y: 1.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 5.0, y: 2.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 20.0, y: 3.0, shape: 0.25, point_type: 0 },
                    ],
                },
                map: None,
            },
            FmodBoundCurve {
                param_name: "distance".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 20.0, y: 1.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 10.0, y: 2.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            FmodBoundCurve {
                param_name: "distance".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 10.0, y: 2.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 10.0, y: 3.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 5.0, y: 4.0, shape: f32::NAN, point_type: 0 },
                        FmodCurvePoint { x: 10.0, y: 5.0, shape: -0.5, point_type: 1 },
                    ],
                },
                map: Some(FmodMap {
                    points: vec![(0.0, -10.0), (5.0, 0.0), (5.0, -5.0), (2.0, 1.0), (5.0, 2.0)],
                }),
            },
            FmodBoundCurve {
                param_name: "distance".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: -0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 20.0, y: 2.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 0.0, y: 3.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];

        for (ci, bc) in edge_curves.iter().enumerate() {
            let compiled = CompiledBoundCurve::from_bound(bc.clone());
            let has_powf = bc.curve.points.iter().any(|p| p.shape.is_finite() && p.shape.abs() >= 1e-4);
            let mut qs = vec![
                f32::NAN, f32::NEG_INFINITY, f32::INFINITY, -10.0, -0.0, 0.0, 2.5, 5.0, 7.5,
                10.0, 12.5, 20.0, 25.0,
            ];
            for pt in &bc.curve.points {
                qs.push(next_down_f32(pt.x));
                qs.push(pt.x);
                qs.push(next_up_f32(pt.x));
            }
            for &x in &qs {
                assert_f32_exact(
                    compiled.eval(x),
                    bc.eval(x),
                    has_powf,
                    &format!("edge[{ci}] x={x:?}"),
                );
            }
        }

        // Randomized unsorted curves + unsorted maps with duplicate x, steps, shapes, AND non-finite x (`NaN`, `±Inf`).
        let xs_palette = [
            f32::NEG_INFINITY,
            -f32::MAX,
            -2.0f32,
            -0.0,
            0.0,
            1.0,
            5.0,
            f32::MAX,
            f32::INFINITY,
            f32::NAN,
        ];
        let shapes = [0.0f32, 0.4, -0.4, f32::NAN];
        for case in 0..48 {
            let len = 2 + (next_u32() as usize % 9);
            let mut pts = Vec::with_capacity(len);
            for _ in 0..len {
                let x = xs_palette[next_u32() as usize % xs_palette.len()];
                let y = ((next_u32() % 21) as f32 - 10.0) * 0.5;
                let shape = if case < 16 {
                    0.0
                } else {
                    shapes[next_u32() as usize % shapes.len()]
                };
                let point_type = next_u32() % 2;
                pts.push(FmodCurvePoint { x, y, shape, point_type });
            }
            let mlen = 2 + (next_u32() as usize % 6);
            let mut mpts = Vec::with_capacity(mlen);
            for _ in 0..mlen {
                let mx = xs_palette[next_u32() as usize % xs_palette.len()];
                let my = ((next_u32() % 17) as f32 - 8.0) * 0.25;
                mpts.push((mx, my));
            }
            let has_powf = pts.iter().any(|p| p.shape.is_finite() && p.shape.abs() >= 1e-4);
            let bc = FmodBoundCurve {
                param_name: "throttle".into(),
                curve: FmodCurve { points: pts },
                map: Some(FmodMap { points: mpts }),
            };
            let compiled = CompiledBoundCurve::from_bound(bc.clone());
            for &x in &[-f32::MAX, -2.0f32, -0.0, 0.0, 1.0, 5.0, f32::MAX * 0.75, f32::MAX] {
                for q in [next_down_f32(x), x, next_up_f32(x), x + 0.37] {
                    assert_f32_exact(
                        compiled.eval(q),
                        bc.eval(q),
                        has_powf,
                        &format!("rand[{case}] x={q:?}"),
                    );
                }
            }
            assert_f32_exact(compiled.eval(f32::NAN), bc.eval(f32::NAN), has_powf, "rand NaN");
            assert_f32_exact(compiled.eval(f32::NEG_INFINITY), bc.eval(f32::NEG_INFINITY), has_powf, "rand -Inf");
            assert_f32_exact(compiled.eval(f32::INFINITY), bc.eval(f32::INFINITY), has_powf, "rand +Inf");
        }

        // Sol R14 numerical limits: partial sorted MAP positive overflow & subnormal linear_segment_f64.
        // Exact IEEE-754 bits for `3.0 * 2^103` (avoids Miri `powi` ULP jitter).
        let y0 = f32::from_bits(0x73c0_0000);
        let ov_map = FmodMap {
            points: vec![(-1.0, y0), (0.25, f32::MAX)],
        };
        let rmq = MapRangeMax::new(&ov_map, true, None);
        let ub = rmq.upper_bound(0.0, next_down_f32(0.25));
        let witness_v = ov_map.eval_sorted(0.24);
        assert!(witness_v.is_finite() && ub >= witness_v, "ub={ub:e} < actual={witness_v:e}");

        // Sol R16 #3: unsorted MAP with unreachable suffix matches sorted wholly-overflowing rejection.
        let uns_ov_map = FmodMap {
            points: vec![(-1.0, y0), (0.25, f32::MAX), (0.0, -80.0), (0.25, f32::MAX)],
        };
        let uns_idx = UnsortedLookup::for_map(&uns_ov_map).unwrap();
        let uns_rmq = MapRangeMax::new(&uns_ov_map, false, Some(&uns_idx));
        let b = next_down_f32(0.25);
        let a = next_down_f32(next_down_f32(next_down_f32(b)));
        assert_eq!(uns_rmq.upper_bound(a, b), f32::NEG_INFINITY);

        let min_sub = f32::from_bits(1);
        let sub_curve = CompiledBoundCurve::from_bound(FmodBoundCurve {
            param_name: "distance".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: min_sub, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        });
        for x in [0.25f32, 0.75f32] {
            let (expected, _, margin) = sub_curve.linear_segment_f64(x, x).unwrap();
            let actual = sub_curve.eval(x);
            assert!(
                (f64::from(actual) - expected).abs() <= margin,
                "subnormal affine margin {margin:e} failed at x={x}: actual={actual:e}, expected={expected:e}"
            );
        }
    }

    #[test]
    fn audit_b_a5_master_convolution_ringout_pre_wet_activity_and_192khz_quiet_window() {
        use rbr_formats::fmod_studio::{
            FmodBusEffect, FmodConvolutionIr, FmodDspEffectKind, FmodEventGraph, FmodGuid,
            FmodLayerInstrument, FmodSampleRef,
        };

        // Build a 1.0 s IR @ 48 kHz with a 40 ms silent pre-delay followed by a decaying reverb tail.
        let ir_sr = 48_000usize;
        let mut ir_i16 = vec![0i16; ir_sr];
        let pre_delay = (ir_sr as f32 * 0.040) as usize;
        for (i, s) in ir_i16[pre_delay..].iter_mut().enumerate() {
            *s = (20_000.0 * (-(i as f32) / (ir_sr as f32 * 0.25)).exp()) as i16;
        }
        let ir = Arc::new(FmodConvolutionIr {
            channels: 1,
            pcm_i16: ir_i16,
        });
        // Automated Wet Level curve: -80 dB (silent) when distance == 0, 0 dB when distance == 100.
        let wet_curve = FmodBoundCurve {
            param_name: "distance".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let master_conv = FmodBusEffect {
            guid: FmodGuid([2; 16]),
            dsp_type: 32,
            bypassed: false,
            kind: FmodDspEffectKind::ConvolutionReverb {
                ir_bytes_len: 2 + ir.pcm_i16.len() * 2,
                ir: Some(ir),
                wet_db: 0.0,
                dry_db: 0.0,
                linked: true,
                wet_db_curves: vec![wet_curve],
            },
            param_curves: Vec::new(),
        };
        let mut impulse = vec![0.0f32; 64];
        impulse[0] = 1.0;
        let mut pool = HashMap::new();
        pool.insert(
            (0usize, 0usize),
            Arc::new(FmodPcmLoop::from_mono(48_000, impulse).expect("pcm")),
        );
        let graph = FmodEventGraph {
            guid: FmodGuid([1; 16]),
            path: "event:/backfire_ext".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "pop".into(),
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
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: vec![master_conv],
            param_seek_speeds: Vec::new(),
        };

        // Run at 192 kHz so pre-delay (40 ms = 7680 samples) + UPOLS block latency exceeds old 4096 floor!
        let sr = 192_000.0f32;
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, sr).expect("runtime");
        assert!(
            rt.master_ringout_samples >= sr as usize,
            "master_ringout_samples must include 1 s master convolution IR at 192 kHz"
        );
        assert!(
            rt.quiet_window_samples >= ((sr * 0.12) as usize),
            "quiet_window_samples must scale with sample rate at 192 kHz"
        );

        // Trigger at distance == 0 (automated wet_gain == 0.0 at trigger time).
        let p_dry = FmodEvalParams {
            distance_m: 0.0,
            ..FmodEvalParams::default()
        };
        assert!(rt.trigger(&p_dry, 0.0, 1.0));
        let owner_gen = rt.bus_owner_gen;

        // Advance 90 ms (17,280 samples @ 192 kHz) while wet_gain == 0.0:
        // 1. Direct-to-master voice must arm `owner_tail_remaining` & `any_tail_remaining`.
        // 2. Pre-wet convolution activity + sr-scaled quiet window must keep `tail_active == true`.
        for _ in 0..17_280 {
            let _ = rt.next_stereo_sample(sr, 1.0);
        }
        assert!(
            rt.owner_tail_remaining() > 0 && rt.any_tail_remaining > 0,
            "A-5: direct-to-master voice must track master convolution tail remaining"
        );
        assert!(
            rt.tail_active,
            "A-5: convolver FDL tail must NOT reset during 90 ms @ 192 kHz with automated wet == 0"
        );
        assert_eq!(rt.bus_owner_gen, owner_gen);

        // Now move listener to distance == 100 (wet_gain ramps to 0 dB = 1.0) and confirm the
        // preserved FDL tail is still audible!
        let p_wet = FmodEvalParams {
            distance_m: 100.0,
            ..FmodEvalParams::default()
        };
        rt.update_listener_bus_gains(&p_wet);
        let mut tail_peak = 0.0f32;
        for _ in 0..24_000 {
            let (l, r) = rt.next_stereo_sample(sr, 1.0);
            tail_peak = tail_peak.max(l.abs()).max(r.abs());
        }
        assert!(
            tail_peak > 0.01,
            "A-5: preserved master convolution FDL tail must emerge when wet ramps up (peak={tail_peak:.5})"
        );
    }

    #[test]
    fn stage1b1_m6_discrete_blowoff_and_backfire_pause_when_engine_not_running() {
        let sr = 48_000.0f32;
        let samples: Vec<f32> = (0..4096)
            .map(|i| 0.5 * ((i as f32 / sr) * 600.0 * std::f32::consts::TAU).sin())
            .collect();
        let mut pool = HashMap::new();
        pool.insert(
            (0usize, 0usize),
            Arc::new(FmodPcmLoop::from_mono(48_000, samples).expect("pcm")),
        );
        let make_rt = |path: &str| -> FmodDiscreteRuntime {
            let graph = FmodEventGraph {
                guid: FmodGuid([7; 16]),
                path: path.into(),
                fluctuation_length_s: 0.0,
                instruments: vec![FmodLayerInstrument {
                    samples: vec![rbr_formats::fmod_studio::FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "pop".into(),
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
            FmodDiscreteRuntime::from_graph(&graph, &pool, sr).expect("runtime")
        };

        let mut bank = FmodBankSynth {
            bank_name: "test".into(),
            master_volume: 1.0,
            engine_int: None,
            engine_ext: None,
            turbo: None,
            transmission: None,
            wind: None,
            ignition: None,
            wheels: [None, None, None, None],
            gear_int_rt: None,
            gear_ext_rt: None,
            backfire_int_rt: Some(make_rt("event:/backfire_int")),
            backfire_ext_rt: None,
            blowoff_int_rt: Some(make_rt("event:/blowoff_int")),
            blowoff_ext_rt: None,
            last_gear_idx: 2,
            pending_accepted_shift: None,
            discrete_rng: 1,
            last_eval: FmodEvalParams::default(),
            smooth_int_mix: 1.0,
            control_countdown: 0,
            latched_battery: 1.0,
            discrete_dwell_int: DiscreteParamDwell::default(),
            discrete_dwell_ext: DiscreteParamDwell::default(),
        };
        let p_run = AudioVehicleParams {
            engine_rpm: 4500.0,
            throttle: 0.5,
            interior_view: true,
            engine_running: true,
            ..AudioVehicleParams::default()
        };
        let eval_p = FmodEvalParams::default();
        bank.blowoff_int_rt.as_mut().unwrap().trigger(&eval_p, 0.0, 1.0);
        bank.backfire_int_rt.as_mut().unwrap().trigger(&eval_p, 0.0, 1.0);

        let mut peak_running = 0.0f32;
        for _ in 0..64 {
            let (l, r) = bank.next_stereo_sample(&p_run, sr, 1.0);
            peak_running = peak_running.max(l.abs()).max(r.abs());
        }
        assert!(peak_running > 0.05, "blowoff/backfire must sound while running");

        let p_stopped = AudioVehicleParams {
            engine_running: false,
            ..p_run
        };
        let mut peak_stopped = 0.0f32;
        for _ in 0..128 {
            let (l, r) = bank.next_stereo_sample(&p_stopped, sr, 1.0);
            peak_stopped = peak_stopped.max(l.abs()).max(r.abs());
        }
        assert_eq!(
            peak_stopped, 0.0,
            "M6: blowoff_int & backfire_int must pause/silence immediately when !engine_running"
        );
    }

    #[test]
    fn outer_r1_a1_a3_fmod_automated_sends_modulators_and_extra_prop_curves() {
        use rbr_formats::fmod_studio::{FmodCurve, FmodCurvePoint, FmodModulator, FmodSampleRef};

        let pt = |x: f32, y: f32| FmodCurvePoint {
            x,
            y,
            shape: 0.0,
            point_type: 0,
        };

        // 1. A1-O1-2: Automated `SEFF` send with static `level_db = -80.0` + curve at `0.0 dB`
        //    must produce unity gain (`1.0`), NOT remain permanently muted at `-80 dB`.
        let route = CompiledSendRoute::from_send(&FmodSendRoute {
            target_bus: FmodGuid([1; 16]),
            level_db: -80.0,
            volume_db_curves: vec![FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![pt(0.0, 0.0), pt(8000.0, 0.0)],
                },
                map: None,
            }],
        });
        let p = FmodEvalParams {
            rpms: 4000.0,
            ..FmodEvalParams::default()
        };
        let (gain, _) =
            eval_gate_gain_and_reopen(route.level_db, &route.volume_db_curves, route.live_bound, &p);
        assert!(
            (gain - 1.0).abs() < 1e-4,
            "A1-O1-2: automated -80 dB send with 0 dB curve must evaluate to 1.0 (got {gain})"
        );

        // 2. A1-O1-3 & A1-O1-4: LFO oscillation + WAIT pid=8 prob & pid=11 start offset.
        let mut pcm_samples = vec![0.0f32; 4800];
        for (i, s) in pcm_samples.iter_mut().enumerate() {
            *s = if i < 2400 { 0.2 } else { 0.9 };
        }
        let pcm = Arc::new(FmodPcmLoop::from_mono(48_000, pcm_samples).expect("pcm"));
        let mut pool = HashMap::new();
        pool.insert((0usize, 0usize), pcm);

        let ev = FmodEventGraph {
            guid: FmodGuid([2; 16]),
            path: "event:/test_mod".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "test".into(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: true,
                loop_count: -1,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };

        let lfo_binding = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([3; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 10.0,
                    depth: 12.0,
                    phase_deg: 0.0,
                    direction: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut cont = FmodContinuousEvent::from_graph_with_modulators(
            &ev,
            &[lfo_binding],
            &[],
            &pool,
            48_000.0,
        )
        .unwrap();
        cont.update_targets(p);
        let mut min_abs = f32::INFINITY;
        let mut max_abs = 0.0f32;
        for i in 0..4800 {
            let (l, _) = cont.next_stereo_sample(48_000.0, 1.0, 1.0);
            if (200..2400).contains(&i) {
                min_abs = min_abs.min(l.abs());
                max_abs = max_abs.max(l.abs());
            }
        }
        assert!(
            max_abs > min_abs * 2.5,
            "A1-O1-3: 12 dB LFO must modulate amplitude by ~4x (min={min_abs:.4}, max={max_abs:.4})"
        );

        // A3-R1-1 (`fmodstudio.dll!0x18010c870..0x18010c9c8` & `0x180014530..0x180014689`):
        // Verify exact LFO shape table (`1=Square, 2=Triangle, 3=SawUp, 4=SawDown`),
        // `(wave + direction * 0.01) * depth * 0.5` negative-direction sign, and `reset()` restoring `phase_deg`.
        let make_lfo = |shape: u32, phase_deg: f32, direction: f32| CompiledLfoMod {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            shape,
            base_rate_hz: 1.0,
            live_rate_hz: 1.0,
            depth: 10.0,
            direction,
            vol_map: None,
            vol_map_zero: 0.0,
            is_unit_db: true,
            initial_phase: (phase_deg / 360.0).rem_euclid(1.0),
            phase: (phase_deg / 360.0).rem_euclid(1.0),
            last_step_val: None,
            rate_curves: Vec::new(),
        };
        // Shape 1 = Square (+1 on [0, 0.5), -1 on (0.5, 1)); direction=0 -> +/-5.0
        assert!((make_lfo(1, 45.0, 0.0).sample_value() - 5.0).abs() < 1e-4, "shape=1 must be Square");
        assert!((make_lfo(1, 225.0, 0.0).sample_value() - (-5.0)).abs() < 1e-4, "shape=1 must be Square");
        // Shape 2 = Triangle (in phase with sin: 0 at 0 deg, +1 at 90 deg, -1 at 270 deg)
        assert!(make_lfo(2, 0.0, 0.0).sample_value().abs() < 1e-4, "shape=2 Triangle(0 deg)==0");
        assert!((make_lfo(2, 90.0, 0.0).sample_value() - 5.0).abs() < 1e-4, "shape=2 Triangle(90 deg)==+depth/2");
        assert!((make_lfo(2, 270.0, 0.0).sample_value() - (-5.0)).abs() < 1e-4, "shape=2 Triangle(270 deg)==-depth/2");
        // Shape 3 = SawUp, Shape 4 = SawDown = -SawUp
        assert!((make_lfo(3, 90.0, 0.0).sample_value() - 2.5).abs() < 1e-4, "shape=3 SawUp(90 deg)==+0.5*depth/2");
        assert!((make_lfo(4, 90.0, 0.0).sample_value() - (-2.5)).abs() < 1e-4, "shape=4 SawDown(90 deg)==-0.5*depth/2");
        // Direction = -100: `(wave - 1.0) * depth * 0.5` -> wave=+1 (90 deg) => 0.0, wave=-1 (-90 deg) => -depth
        assert!(make_lfo(0, 90.0, -100.0).sample_value().abs() < 1e-4, "direction=-100 at peak (+1) must yield 0.0");
        assert!(
            (make_lfo(0, -90.0, -100.0).sample_value() - (-10.0)).abs() < 1e-4,
            "direction=-100 at trough (-1, -90 deg) must yield -depth (-10.0)"
        );
        // Reset must restore `initial_phase` (`-90 deg` => `0.75`), NOT `0.0`.
        let lfo_reset_binding = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([4; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 10.0,
                    depth: 10.0,
                    phase_deg: -90.0,
                    direction: -100.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut mod_rt = EventModulatorRuntime::from_bindings(&[lfo_reset_binding], &[]);
        let _ = mod_rt.step_continuous(48_000.0);
        mod_rt.reset();
        assert!(
            (mod_rt.lfos[0].phase - 0.75).abs() < 1e-5,
            "A3-R1-1: reset() must restore initial_phase=0.75 (-90 deg), got {}",
            mod_rt.lfos[0].phase
        );

        // A3-R1-2: `MODU/PRPS pid=23` AHDSR attack-time automation + continuous-event `WAIT pid=8/11`
        // & Randomizer evaluation on rising gate edges.
        let ahdsr_pid23 = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([5; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: -80.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 0.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: vec![(
                    23,
                    FmodBoundCurve {
                        param_name: "rpms".to_string(),
                        curve: FmodCurve {
                            points: vec![pt(0.0, 200.0), pt(8000.0, 200.0)],
                        },
                        map: None,
                    },
                )],
            },
        };
        let mut ahdsr_rt = EventModulatorRuntime::from_bindings(&[ahdsr_pid23], &[]);
        ahdsr_rt.update_params(&p);
        assert!(
            (ahdsr_rt.ahdsrs[0].attack_s - 0.200).abs() < 1e-4,
            "A3-R1-2: MODU pid=23 attack_curves must update attack_s to 0.200 s (got {})",
            ahdsr_rt.ahdsrs[0].attack_s
        );

        let start_off_curve = FmodExtraPropCurve {
            instrument_index: Some(0),
            property_id: 11,
            curve: FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![pt(0.0, 50.0), pt(8000.0, 50.0)],
                },
                map: None,
            },
        };
        let mut cont_so = FmodContinuousEvent::from_graph_with_modulators(
            &ev,
            &[],
            std::slice::from_ref(&start_off_curve),
            &pool,
            48_000.0,
        )
        .unwrap();
        cont_so.update_targets(p);
        let (cont_first_l, _) = cont_so.next_stereo_sample(48_000.0, 1.0, 1.0);
        assert!(
            cont_first_l > 0.85,
            "A3-R1-2: FmodContinuousEvent WAIT pid=11 50% start offset must jump into 0.9 segment (got {cont_first_l:.3})"
        );

        let mut disc = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev,
            &[],
            &[start_off_curve],
            &pool,
            48_000.0,
        )
        .unwrap();
        assert!(disc.trigger(&p, 0.0, 1.0));
        let (first_l, _) = disc.next_stereo_sample(48_000.0, 1.0);
        assert!(
            first_l > 0.85,
            "A1-O1-4: WAIT pid=11 50% start offset curve must jump to 0.9 segment (got {first_l:.3})"
        );

        let zero_prob_curve = FmodExtraPropCurve {
            instrument_index: Some(0),
            property_id: 8,
            curve: FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![pt(0.0, 0.0), pt(8000.0, 0.0)],
                },
                map: None,
            },
        };
        let mut cont_prob0 = FmodContinuousEvent::from_graph_with_modulators(
            &ev,
            &[],
            std::slice::from_ref(&zero_prob_curve),
            &pool,
            48_000.0,
        )
        .unwrap();
        cont_prob0.update_targets(p);
        let (cont_p0_l, _) = cont_prob0.next_stereo_sample(48_000.0, 1.0, 1.0);
        assert!(
            cont_p0_l.abs() < 1e-6,
            "A3-R1-2: FmodContinuousEvent WAIT pid=8 probability=0% curve must suppress layer (got {cont_p0_l})"
        );

        let mut disc_prob0 = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev,
            &[],
            &[zero_prob_curve],
            &pool,
            48_000.0,
        )
        .unwrap();
        assert!(
            !disc_prob0.trigger(&p, 0.0, 1.0),
            "A1-O1-4: WAIT pid=8 probability=0% curve must suppress discrete trigger"
        );

        // A3-R1-3: `FmodRuntimeBus::from_node` must fold a post-fader 8ch `ChannelMix` into a
        // trailing pre-fader 8ch `ConvolutionReverb` (`BMW_M1_GrpB.bank` / `BMW_M3_E30.bank` layout).
        let mut ir_pcm = vec![0i16; 8 * 8];
        // Impulse only on surround ch 5 (`+1.0` full scale) so `gain_db[5] = -80 dB` proves folding!
        ir_pcm[5] = i16::MAX;
        let conv_eff = rbr_formats::fmod_studio::FmodBusEffect {
            guid: FmodGuid([10; 16]),
            dsp_type: 32,
            bypassed: false,
            kind: rbr_formats::fmod_studio::FmodDspEffectKind::ConvolutionReverb {
                ir_bytes_len: 2 + ir_pcm.len() * 2,
                ir: Some(Arc::new(rbr_formats::fmod_studio::FmodConvolutionIr {
                    channels: 8,
                    pcm_i16: ir_pcm,
                })),
                wet_db: 0.0,
                dry_db: -80.0,
                linked: false,
                wet_db_curves: Vec::new(),
            },
            param_curves: Vec::new(),
        };
        let cm_mute_ch5 = rbr_formats::fmod_studio::FmodBusEffect {
            guid: FmodGuid([11; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: rbr_formats::fmod_studio::FmodDspEffectKind::ChannelMix {
                output_grouping: 0,
                gain_db: [0.0, 0.0, 0.0, 0.0, 0.0, -80.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        let node = rbr_formats::fmod_studio::FmodBusNode {
            guid: FmodGuid([12; 16]),
            pre_ops: vec![rbr_formats::fmod_studio::FmodBusOp::Dsp(conv_eff.clone())],
            pre_effects: vec![conv_eff],
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: Vec::new(),
            post_ops: vec![rbr_formats::fmod_studio::FmodBusOp::Dsp(cm_mute_ch5.clone())],
            post_effects: vec![cm_mute_ch5],
            post_sends: Vec::new(),
        };
        let mut rbus = FmodRuntimeBus::from_node(&node, &HashMap::new(), 48_000.0);
        assert!(
            rbus.post_ops.is_empty(),
            "A3-R1-3: leading post_ops 8ch ChannelMix must be folded into trailing pre_ops 8ch ConvolutionReverb"
        );
        let mut dummy_ret = Vec::new();
        let mut peak = 0.0f32;
        for i in 0..2048 {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let (ol, or) = rbus.process_stereo(x, x, 48_000.0, &mut dummy_ret, None);
            peak = peak.max(ol.abs()).max(or.abs());
        }
        assert!(
            peak < 1e-3,
            "A3-R1-3: muting ch5 (-80 dB) in post-fader ChannelMix must silence ch5-only 8ch ConvolutionReverb IR (peak={peak})"
        );

        // A3-R2-1: `DiscreteRuntimeInstrument.instrument_index` stays aligned with `ev.instruments`
        // across BOTH `trigger` (`4403`) AND `next_stereo_sample` AHDSR (`4549`) even when
        // `ev.instruments[0]` is missing from `pool`.
        let mut ev_missing_first = ev.clone();
        let mut missing_inst = ev.instruments[0].clone();
        missing_inst.samples[0].sample_index = 999; // absent from `pool`
        ev_missing_first.instruments.insert(0, missing_inst);
        let inst1_so_curve = FmodExtraPropCurve {
            instrument_index: Some(1),
            property_id: 11,
            curve: FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![pt(0.0, 50.0), pt(8000.0, 50.0)],
                },
                map: None,
            },
        };
        let mut disc_aligned = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_missing_first,
            &[],
            std::slice::from_ref(&inst1_so_curve),
            &pool,
            48_000.0,
        )
        .unwrap();
        assert!(disc_aligned.trigger(&p, 0.0, 1.0));
        let (aligned_l, _) = disc_aligned.next_stereo_sample(48_000.0, 1.0);
        assert!(
            aligned_l > 0.85,
            "A3-R2-1: skipped ev.instruments[0] must not shift ev.instruments[1]'s pid=11 curve (got {aligned_l:.3})"
        );
        // Also discriminate `next_stereo_sample` (`4549`): an AHDSR on skipped `instrument_index: Some(0)`
        // must NOT mute `ev.instruments[1]`, whereas an AHDSR on `instrument_index: Some(1)` MUST mute it at t=0!
        let make_mute_ahdsr = |inst_idx: Option<usize>, smp_idx: Option<usize>, gid: u8| {
            FmodEventModulatorBinding {
                instrument_index: inst_idx,
                sample_index: smp_idx,
                property_id: 0,
                map: None,
                modulator: FmodModulator {
                    guid: FmodGuid([gid; 16]),
                    owner_guid: FmodGuid([2; 16]),
                    property_id: 0,
                    unit: 1,
                    kind: FmodModulatorKind::Ahdsr {
                        initial_value: -80.0,
                        peak_value: 0.0,
                        sustain_value: 0.0,
                        final_value: -80.0,
                        attack_time_ms: 500.0,
                        hold_time_ms: 0.0,
                        decay_time_ms: 0.0,
                        release_time_ms: 0.0,
                        attack_shape: 0.0,
                        decay_shape: 0.0,
                        release_shape: 0.0,
                    },
                    param_curves: Vec::new(),
                },
            }
        };
        let mut disc_skip_ahdsr0 = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_missing_first,
            &[make_mute_ahdsr(Some(0), None, 30)],
            std::slice::from_ref(&inst1_so_curve),
            &pool,
            48_000.0,
        )
        .unwrap();
        assert!(disc_skip_ahdsr0.trigger(&p, 0.0, 1.0));
        let (ah0_l, _) = disc_skip_ahdsr0.next_stereo_sample(48_000.0, 1.0);
        assert!(
            ah0_l > 0.85,
            "A3-R2-1: AHDSR on skipped ev.instruments[0] must NOT mute ev.instruments[1] in next_stereo_sample (got {ah0_l:.4})"
        );
        let mut disc_skip_ahdsr1 = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_missing_first,
            &[make_mute_ahdsr(Some(1), None, 31)],
            &[inst1_so_curve],
            &pool,
            48_000.0,
        )
        .unwrap();
        assert!(disc_skip_ahdsr1.trigger(&p, 0.0, 1.0));
        let (ah1_l, _) = disc_skip_ahdsr1.next_stereo_sample(48_000.0, 1.0);
        assert!(
            ah1_l.abs() < 1e-4,
            "A3-R2-1: AHDSR on ev.instruments[1] must mute it at t=0 in next_stereo_sample (got {ah1_l:.5})"
        );

        // A3-R2-2 & A3-R2-3: Discriminate `sample_index: Some(0)` vs `Some(1)` scoping across both
        // `FmodDiscreteRuntime` and `FmodContinuousEvent`, plus finite `FmodVoiceLayer` `WAIT pid=11`
        // + `Randomizer` + zero-sample gate close/re-entry resetting AHDSR `elapsed_s`.
        let mut pool2 = pool.clone();
        pool2.insert(
            (0, 1),
            Arc::new(FmodPcmLoop {
                samples: vec![0.8f32; 400],
                stereo: None,
                sample_rate: 48_000.0,
                loop_start: 0.0,
                loop_end: 400.0,
                has_explicit_loop_points: false,
                fade_len: 0.0,
            }),
        );
        let mut ev_muit = ev.clone();
        ev_muit.instruments[0].is_playlist = true;
        ev_muit.instruments[0].samples = vec![
            rbr_formats::fmod_studio::FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "entry0".to_string(),
                weight: 50.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            },
            rbr_formats::fmod_studio::FmodSampleRef {
                snd_index: 0,
                sample_index: 1,
                sample_name: "entry1".to_string(),
                weight: 50.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            },
        ];
        // Attach a -80 dB AHDSR (initial=-80, attack=500ms) ONLY to `sample_index: Some(1)`.
        let sample1_only_ahdsr = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(1),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([20; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: -80.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 500.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut disc_scoped = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_muit,
            std::slice::from_ref(&sample1_only_ahdsr),
            &[],
            &pool2,
            48_000.0,
        )
        .unwrap();
        // draw=0.1 picks sample_idx 0 (unaffected -> audible immediately); draw=0.9 picks sample_idx 1 (muted at t=0 by AHDSR).
        assert!(disc_scoped.trigger(&p, 0.1, 1.0));
        let (s0_l, _) = disc_scoped.next_stereo_sample(48_000.0, 1.0);
        assert!(
            s0_l > 0.05,
            "A3-R2-2: sample_index=Some(1) AHDSR must NOT mute sample_idx 0 (got {s0_l:.5})"
        );
        disc_scoped.reset();
        assert!(disc_scoped.trigger(&p, 0.9, 1.0));
        let (s1_l, _) = disc_scoped.next_stereo_sample(48_000.0, 1.0);
        assert!(
            s1_l.abs() < 1e-4,
            "A3-R2-2: sample_index=Some(1) AHDSR must mute sample_idx 1 at t=0 (got {s1_l:.5})"
        );

        // Discriminate `sample_discrete_trigger` Randomizer `sample_index` guard (`1937`):
        // Randomizer `pid=11` (start offset 90%) scoped strictly to `sample_index: Some(1)` must
        // NOT alter `sample_idx 0`'s start phase (`0.2` segment), while a `Some(0)` randomizer MUST!
        let sample1_rand_so = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(1),
            property_id: 11,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([32; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 11,
                unit: 0,
                kind: FmodModulatorKind::Randomizer { amount: 90.0 },
                param_curves: Vec::new(),
            },
        };
        let mut disc_rand_scoped = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_muit,
            std::slice::from_ref(&sample1_rand_so),
            &[],
            &pool2,
            48_000.0,
        )
        .unwrap();
        assert!(disc_rand_scoped.trigger(&p, 0.1, 1.0));
        assert!(
            disc_rand_scoped.active_voices[0].unwrap().phase == 0.0,
            "A3-R2-2: sample_index=Some(1) Randomizer pid=11 must NOT offset discrete sample_idx 0"
        );
        let mut disc_rand_hit = FmodDiscreteRuntime::from_graph_with_modulators(
            &ev_muit,
            &[FmodEventModulatorBinding {
                sample_index: Some(0),
                ..sample1_rand_so.clone()
            }],
            &[],
            &pool2,
            48_000.0,
        )
        .unwrap();
        assert!(disc_rand_hit.trigger(&p, 0.1, 1.0));
        assert!(
            disc_rand_hit.active_voices[0].unwrap().phase > 0.0,
            "A3-R2-2: sample_index=Some(0) Randomizer pid=11 must offset discrete sample_idx 0"
        );

        // Discriminate `FmodContinuousEvent` `sample_index` scoping across ALL 3 continuous guards:
        // `sample_layer_trigger` Randomizer (`1895`), `step_layer_mod` AHDSR (`1973`), and `step_layer_mod` LFO (`1988`)!
        // Make sample 0 highest weight (`90.0`) so `initial_variant == 0` (`sample_idx == 0`), and attach
        // `sample_index: Some(1)` AHDSR (-80 dB), Randomizer (vol 24 dB), and LFO (-24 dB at phase=-90° dir=-100).
        let mut ev_muit_cont = ev_muit.clone();
        ev_muit_cont.instruments[0].samples[0].weight = 90.0;
        ev_muit_cont.instruments[0].samples[1].weight = 10.0;
        let sample1_rand_vol = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(1),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([33; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Randomizer { amount: 24.0 },
                param_curves: Vec::new(),
            },
        };
        let sample1_lfo_att = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(1),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([34; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 0.0,
                    depth: 24.0,
                    phase_deg: -90.0,
                    direction: -100.0,
                },
                param_curves: Vec::new(),
            },
        };
        // With `sample_index: Some(1)` on AHDSR, Randomizer, and LFO while active `sample_idx == 0`
        // (selected deterministically via `Sequential` playlist mode after `REG-A3b-4`):
        // `mod_rand_vol_db` must stay 0.0 AND `step_layer_mod` must return `(1.0, 1.0)` (no mute/attenuation)!
        let mut cont_muit_miss = FmodContinuousEvent::from_graph_with_extras(
            &ev_muit_cont,
            &[
                sample1_only_ahdsr.clone(),
                sample1_rand_vol.clone(),
                sample1_lfo_att.clone(),
            ],
            &[],
            &[FmodPlaylistPlayMode::Sequential],
            &[],
            &pool2,
            48_000.0,
        )
        .unwrap();
        cont_muit_miss.update_targets(p);
        assert!(
            cont_muit_miss.layers[0].mod_rand_vol_db == 0.0,
            "A3-R2-2: sample_index=Some(1) Randomizer must NOT apply to continuous sample_idx 0"
        );
        let (miss_g, _) = cont_muit_miss
            .modulators
            .step_layer_mod(0, 0, true, 48_000.0);
        assert!(
            (miss_g - 1.0).abs() < 1e-5,
            "A3-R2-2: sample_index=Some(1) AHDSR & LFO must NOT attenuate continuous sample_idx 0 (got {miss_g})"
        );
        // Conversely, switching active `sample_idx == 1` applies BOTH the AHDSR & LFO (`gain == 0.0`)!
        let (hit_ahdsr_g, _) = cont_muit_miss
            .modulators
            .step_layer_mod(0, 1, true, 48_000.0);
        assert!(
            hit_ahdsr_g < 1e-4,
            "A3-R2-2: sample_index=Some(1) AHDSR+LFO must attenuate continuous sample_idx 1 (got {hit_ahdsr_g})"
        );
        // Isolate LFO-only (`sample_index: Some(1)` vs `Some(0)`) so `1988` is independently discriminated from `1973`!
        let mut lfo_only_rt = EventModulatorRuntime::from_bindings(&[sample1_lfo_att], &[]);
        let (lfo_miss_g, _) = lfo_only_rt.step_layer_mod(0, 0, true, 48_000.0);
        let (lfo_hit_g, _) = lfo_only_rt.step_layer_mod(0, 1, true, 48_000.0);
        assert!(
            (lfo_miss_g - 1.0).abs() < 1e-5 && lfo_hit_g < 0.1,
            "A3-R2-2: sample_index=Some(1) LFO must leave sample_idx 0 at 1.0 ({lfo_miss_g}) and attenuate sample_idx 1 ({lfo_hit_g})"
        );

        // Finite `FmodVoiceLayer` (`loop_count: 0`) with `range_gates`, `Randomizer pid=0`,
        // `WAIT pid=11`, and `AHDSR` (zero-sample gate close/re-entry must reset `elapsed_s`!).
        let mut ev_finite = ev.clone();
        ev_finite.instruments[0].loop_count = 0;
        ev_finite.instruments[0].looping = false;
        ev_finite.instruments[0].range_gates = vec![("rpms".to_string(), 1000.0, 7000.0)];
        let rand_vol_mod = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(0),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([21; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Randomizer { amount: 18.0 },
                param_curves: Vec::new(),
            },
        };
        let finite_ahdsr = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(0),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([22; 16]),
                owner_guid: FmodGuid([2; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: -80.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 50.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut cont_fin = FmodContinuousEvent::from_graph_with_modulators(
            &ev_finite,
            &[rand_vol_mod, finite_ahdsr],
            &[FmodExtraPropCurve {
                instrument_index: Some(0),
                property_id: 11,
                curve: FmodBoundCurve {
                    param_name: "rpms".to_string(),
                    curve: FmodCurve {
                        points: vec![pt(0.0, 50.0), pt(8000.0, 50.0)],
                    },
                    map: None,
                },
            }],
            &pool,
            48_000.0,
        )
        .unwrap();
        cont_fin.update_targets(p);
        assert!(
            cont_fin.layers[0].mod_rand_vol_db.abs() > 1e-4,
            "A3-R2-2: FmodVoiceLayer must draw per-instrument/sample Randomizer pid=0 on rising edge"
        );
        assert!(
            cont_fin.layers[0].phase >= 190.0,
            "A3-R2-2: finite FmodVoiceLayer must apply WAIT pid=11 50% start offset on Armed->Playing (phase={})",
            cont_fin.layers[0].phase
        );
        // Step past attack so AHDSR elapsed_s > 0.05 s, then close + re-open gate with ZERO samples in between!
        for _ in 0..3000 {
            let _ = cont_fin.next_stereo_sample(48_000.0, 1.0, 1.0);
        }
        assert!(cont_fin.modulators.ahdsrs[0].elapsed_s > 0.05);
        let p_closed = FmodEvalParams { rpms: 0.0, ..p };
        cont_fin.update_targets(p_closed);
        cont_fin.update_targets(p);
        assert!(
            cont_fin.modulators.ahdsrs[0].elapsed_s == 0.0,
            "A3-R2-3: zero-sample gate close/re-entry must reset layer AHDSR elapsed_s to 0.0 (got {})",
            cont_fin.modulators.ahdsrs[0].elapsed_s
        );
    }

    #[test]
    fn outer_r2_a3_wind_2d_fmod_boost_and_prmb_slew() {
        use rbr_formats::fmod_studio::{
            FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
            FmodEventGraph, FmodGuid, FmodLayerInstrument, FmodSampleRef,
        };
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
        let mk_inst = |vol_curves: Vec<FmodBoundCurve>| FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "tone".into(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: Vec::new(),
            looping: true,
            loop_count: -1,
            probability_pct: 100.0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vol_curves,
            gain_paths: Vec::new(),
            pitch_semitone_curves: Vec::new(),
            autopitch_param: None,
            autopitch_root: 0.0,
            output_bus: FmodGuid::default(),
            has_authored_routing: false,
        };

        // 1. `A3-O2-1`: `event:/wind` stays at `distance_m = 0.0` even when listener is 500 m away.
        let wind_graph = FmodEventGraph {
            guid: FmodGuid([11; 16]),
            path: "event:/wind".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![mk_inst(Vec::new())],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: vec![FmodBusEffect {
                guid: FmodGuid([12; 16]),
                dsp_type: 27,
                bypassed: false,
                kind: FmodDspEffectKind::Pan {
                    mode: 2,
                    stereo_position: 0.0,
                    surround_direction: 0.0,
                    surround_extent: 360.0,
                    surround_rotation: 0.0,
                    surround_lfe_level: 0.0,
                    stereo_surround_mode: 1,
                    stereo_separation: 60.0,
                    stereo_axis: 0.0,
                    enabled_speakers: 0xFFF,
                    rolloff: 1,
                    min_distance: 1.0,
                    max_distance: 20.0,
                    extent_mode: 2,
                    sound_size: 0.0,
                    min_extent: 0.0,
                    pan_blend: 1.0,
                    surround_speaker_mode: 0,
                },
                param_curves: Vec::new(),
            }],
            param_seek_speeds: Vec::new(),
        };
        let wind_ev = FmodContinuousEvent::from_graph(&wind_graph, &pool, 48_000.0).unwrap();
        let mut synth_wind_far = FmodBankSynth::from_engine_event("test".into(), wind_ev.clone());
        synth_wind_far.engine_int = None;
        synth_wind_far.wind = Some(wind_ev.clone());
        let mut synth_wind_near = synth_wind_far.clone();
        let mut synth_ext_far = FmodBankSynth::from_engine_event("test".into(), wind_ev.clone());
        synth_ext_far.engine_int = None;
        synth_ext_far.engine_ext = Some(wind_ev);
        let p_far = AudioVehicleParams {
            engine_running: true,
            interior_view: false,
            camera_distance_m: 500.0,
            has_fmod_boost: true,
            fmod_boost_norm: 0.3333,
            boost_norm: 0.0,
            ..Default::default()
        };
        let p_near = AudioVehicleParams {
            camera_distance_m: 0.0,
            ..p_far
        };
        let mut peak_wind_far = 0.0f32;
        let mut peak_wind_near = 0.0f32;
        let mut peak_ext_far = 0.0f32;
        for _ in 0..256 {
            let (lf, rf) = synth_wind_far.next_stereo_sample(&p_far, 48_000.0, 1.0);
            let (ln, rn) = synth_wind_near.next_stereo_sample(&p_near, 48_000.0, 1.0);
            let (le, re) = synth_ext_far.next_stereo_sample(&p_far, 48_000.0, 1.0);
            peak_wind_far = peak_wind_far.max(lf.abs().max(rf.abs()));
            peak_wind_near = peak_wind_near.max(ln.abs().max(rn.abs()));
            peak_ext_far = peak_ext_far.max(le.abs().max(re.abs()));
        }
        assert!(
            peak_wind_far > 0.1 && (peak_wind_far - peak_wind_near).abs() < 1e-4,
            "A3-O2-1: event:/wind must stay pinned at distance_m=0.0 (far={peak_wind_far}, near={peak_wind_near})"
        );
        assert!(
            peak_ext_far < 1e-4,
            "A3-O2-1: 3D event:/engine_ext with identical BEFB 27 Linear Pan (max=20m) must mute at 500 m (got {peak_ext_far})"
        );
        // 2. `A3-O2-2`: `has_fmod_boost` routes absolute intake pressure norm (~0.333 at idle) to FMOD `boost`.
        assert!(
            (synth_wind_far.last_eval.boost - 0.3333).abs() < 1e-4,
            "A3-O2-2: FMOD boost must honor fmod_boost_norm (~0.333 idle), got {}",
            synth_wind_far.last_eval.boost
        );

        // 3. `A3-O2-3`: Asymmetric `PRMB` seekSpeed (up=2.0/s, down=0.0 instant) vs symmetric (2.0/s both ways).
        let th_curve = FmodBoundCurve {
            param_name: "throttle".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: -60.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let mk_slew_ev = |down: f32| {
            let g = FmodEventGraph {
                guid: FmodGuid([13; 16]),
                path: "event:/engine_int".into(),
                fluctuation_length_s: 0.0,
                instruments: vec![mk_inst(vec![th_curve.clone()])],
                bus_effects: Vec::new(),
                track_buses: Vec::new(),
                return_buses: Vec::new(),
                master_pre_effects: Vec::new(),
                master_post_effects: Vec::new(),
                param_seek_speeds: vec![("throttle".into(), 2.0, down)],
            };
            FmodContinuousEvent::from_graph(&g, &pool, 48_000.0).unwrap()
        };
        let mut asym = mk_slew_ev(0.0);
        let mut sym = mk_slew_ev(2.0);
        let p0 = FmodEvalParams { throttle: 0.0, ..Default::default() };
        let p1 = FmodEvalParams { throttle: 1.0, ..Default::default() };
        asym.update_targets_with_dt(p0, 0.01);
        sym.update_targets_with_dt(p0, 0.01);
        // Ramp up 0.1 s at 2.0/s -> throttle reaches 0.2 (not 1.0).
        asym.update_targets_with_dt(p1, 0.1);
        assert!((asym.param_slewer.slots[0].current - 0.2).abs() < 1e-4);
        // Jump to 1.0 over 0.5 s, then lift off to 0.0 over 0.05 s:
        asym.update_targets_with_dt(p1, 0.5);
        sym.update_targets_with_dt(p1, 0.6);
        asym.update_targets_with_dt(p0, 0.05);
        sym.update_targets_with_dt(p0, 0.05);
        assert!(
            asym.param_slewer.slots[0].current.abs() < 1e-5,
            "A3-O2-3: seek_down==0.0 must snap instantaneously to 0.0 on lift-off (got {})",
            asym.param_slewer.slots[0].current
        );
        assert!(
            (sym.param_slewer.slots[0].current - 0.9).abs() < 1e-4,
            "A3-O2-3: symmetric seek_down=2.0/s must slew to 0.9 after 0.05 s (got {})",
            sym.param_slewer.slots[0].current
        );

        // 4. `A3-R2-3`: `FmodDiscreteRuntime` continuously tracks slewed `"throttle"` while idle,
        //    evaluates `trigger()` range_gates & GBUS curves with slewed throttle, updates active
        //    GBUS gain as throttle slews mid-playback, and preserves slew state across `reset_dsp_only`.
        let gbus_guid = FmodGuid([14; 16]);
        let gbus_duck = FmodBoundCurve {
            param_name: "throttle".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 0.75, y: -40.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: -40.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let mut disc_inst = mk_inst(Vec::new());
        disc_inst.output_bus = gbus_guid;
        disc_inst.range_gates = vec![("throttle".into(), 0.0, 0.86)];
        let disc_graph = FmodEventGraph {
            guid: FmodGuid([15; 16]),
            path: "event:/backfire_ext".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![disc_inst],
            bus_effects: Vec::new(),
            track_buses: vec![rbr_formats::fmod_studio::FmodBusNode {
                guid: gbus_guid,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![gbus_duck],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: vec![("throttle".into(), 2.5, 2.5)],
        };
        let mut drt = FmodDiscreteRuntime::from_graph(&disc_graph, &pool, 48_000.0).unwrap();
        // Idle tracking at full throttle (`1.0`), then sudden lift-off (`0.0`) for `0.02 s` ->
        // slewed throttle is `0.95` (> 0.86 gate), so `trigger()` must remain gated!
        drt.update_listener_bus_gains_with_dt(&p1, 0.01);
        drt.update_listener_bus_gains_with_dt(&p0, 0.02);
        assert!(
            !drt.trigger(&p0, 0.0, 1.0),
            "A3-R2-3: idle slewer must hold throttle=0.95 > 0.86 and gate trigger on immediate lift-off"
        );
        // Slew another `0.06 s` (0.95 -> 0.80 <= 0.86, still > 0.75 where GBUS ducks by -40 dB = 0.01):
        drt.update_listener_bus_gains_with_dt(&p0, 0.06);
        assert!(
            drt.trigger(&p0, 0.0, 1.0),
            "A3-R2-3: once slewed throttle crosses 0.80 <= 0.86, trigger must fire"
        );
        let (l_ducked, _) = drt.next_stereo_sample(48_000.0, 1.0);
        // Advance `0.40 s` at throttle=0.0 so slewed throttle reaches 0.0 -> GBUS opens to 0 dB!
        drt.update_listener_bus_gains_with_dt(&p0, 0.40);
        let (l_open, _) = drt.next_stereo_sample(48_000.0, 1.0);
        assert!(
            l_ducked.abs() < 0.02 && l_open.abs() > 0.25,
            "A3-R2-3: active GBUS must start ducked at slewed throttle=0.80 ({l_ducked:.4}) and open as throttle slews to 0.0 ({l_open:.4})"
        );
        // Tail drain (`reset_dsp_only`) must preserve slewed throttle continuity (0.0 -> 0.25 after 0.1 s at throttle=1.0).
        drt.reset_dsp_only();
        drt.update_listener_bus_gains_with_dt(&p1, 0.10);
        assert!(
            (drt.param_slewer.slots[0].current - 0.25).abs() < 1e-4,
            "A3-R2-3: reset_dsp_only must not wipe param_slewer continuity (got {})",
            drt.param_slewer.slots[0].current
        );
    }

    #[test]
    fn outer_r4_a3_r4_fmod_battery_latch_wheel_deadband_and_evnt_pid10_doppler_scale() {
        use rbr_formats::fmod_studio::{FmodCurve, FmodCurvePoint, FmodExtraPropCurve};

        // 1. `A3-O4-3` & `A3-O4-2` (`battery_health` latch, `"battery"`/`"startup"` params, and
        //    `< 1.0 km/h` wheel speed deadband):
        let mut bank = FmodBankSynth {
            bank_name: "test_r4".into(),
            master_volume: 1.0,
            engine_int: None,
            engine_ext: None,
            turbo: None,
            transmission: None,
            wind: None,
            ignition: None,
            wheels: [None, None, None, None],
            gear_int_rt: None,
            gear_ext_rt: None,
            backfire_int_rt: None,
            backfire_ext_rt: None,
            blowoff_int_rt: None,
            blowoff_ext_rt: None,
            last_gear_idx: 1,
            pending_accepted_shift: None,
            discrete_rng: 1,
            last_eval: FmodEvalParams::default(),
            smooth_int_mix: 1.0,
            control_countdown: 0,
            latched_battery: 1.0,
            discrete_dwell_int: DiscreteParamDwell::default(),
            discrete_dwell_ext: DiscreteParamDwell::default(),
        };
        // Running with degraded battery (`0.35`): MUST NOT latch `"battery"`, `"startup" == 0.0`.
        // Wheel speed `0.8 km/h < 1.0 km/h` must deadband to `0.0`.
        let p_run = AudioVehicleParams {
            engine_running: true,
            starter_active: false,
            battery_health: 0.35,
            has_per_wheel_state: true,
            wheel_speeds_kmh: [0.8, 0.8, 0.8, 0.8],
            ..AudioVehicleParams::default()
        };
        let _ = bank.next_stereo_sample(&p_run, 48_000.0, 1.0);
        assert_eq!(bank.latched_battery, 1.0);
        assert_eq!(bank.last_eval.get("battery"), 1.0);
        assert_eq!(bank.last_eval.get("startup"), 0.0);
        assert_eq!(
            bank.last_eval.wheel_speed_kmh, 0.0,
            "A3-O4-2: wheel speed 0.8 km/h (< 1.0 km/h) must deadband to 0.0"
        );

        // Stopped & cranking (`battery_health = 0.42`): latches `"battery" = 0.42` and sets `"startup" = 1.0`.
        // Wheel speed `1.5 km/h >= 1.0` passes through unzeroed.
        bank.control_countdown = 0;
        let p_crank = AudioVehicleParams {
            engine_running: false,
            starter_active: true,
            battery_health: 0.42,
            has_per_wheel_state: true,
            wheel_speeds_kmh: [1.5, 1.5, 1.5, 1.5],
            ..AudioVehicleParams::default()
        };
        let _ = bank.next_stereo_sample(&p_crank, 48_000.0, 1.0);
        assert!((bank.latched_battery - 0.42).abs() < 1e-6);
        assert!((bank.last_eval.get("battery") - 0.42).abs() < 1e-6);
        assert_eq!(bank.last_eval.get("startup"), 1.0);
        assert!((bank.last_eval.wheel_speed_kmh - 1.5).abs() < 1e-5);

        // Engine fires up (`battery_health = 0.99`): `"startup"` drops to `0.0`, `"battery"` stays latched at `0.42`.
        bank.control_countdown = 0;
        let p_after = AudioVehicleParams {
            engine_running: true,
            starter_active: false,
            battery_health: 0.99,
            ..AudioVehicleParams::default()
        };
        let _ = bank.next_stereo_sample(&p_after, 48_000.0, 1.0);
        assert_eq!(bank.last_eval.get("startup"), 0.0);
        assert!(
            (bank.last_eval.get("battery") - 0.42).abs() < 1e-6,
            "A3-O4-3: battery must stay latched at 0.42 after cranking ends, got {}",
            bank.last_eval.get("battery")
        );

        // Dead battery cranking (`battery_health = 0.0`): `"startup" == 0.0`, `"battery"` stays latched.
        // Also verify `!has_per_wheel_state` fallback applies `.abs()` + `< 1.0 -> 0.0` deadband
        // (`NGP.dll!0x100b3865..0x100b388a`): `-0.8 -> 0.0` and `-15.0 -> 15.0`.
        bank.control_countdown = 0;
        let p_dead_bat = AudioVehicleParams {
            engine_running: false,
            starter_active: true,
            battery_health: 0.0,
            has_per_wheel_state: false,
            wheel_speed_kmh: -0.8,
            ..AudioVehicleParams::default()
        };
        let _ = bank.next_stereo_sample(&p_dead_bat, 48_000.0, 1.0);
        assert_eq!(bank.last_eval.get("startup"), 0.0);
        assert!((bank.last_eval.get("battery") - 0.42).abs() < 1e-6);
        assert_eq!(
            bank.last_eval.wheel_speed_kmh, 0.0,
            "!has_per_wheel_state trans_wheel_kmh (-0.8 km/h) must deadband to 0.0"
        );
        bank.control_countdown = 0;
        let p_rev_scalar = AudioVehicleParams {
            engine_running: true,
            has_per_wheel_state: false,
            wheel_speed_kmh: -15.0,
            ..AudioVehicleParams::default()
        };
        let _ = bank.next_stereo_sample(&p_rev_scalar, 48_000.0, 1.0);
        assert!(
            (bank.last_eval.wheel_speed_kmh - 15.0).abs() < 1e-5,
            "!has_per_wheel_state trans_wheel_kmh (-15.0 km/h) must take abs -> 15.0, got {}",
            bank.last_eval.wheel_speed_kmh
        );

        // 2. `A3-O4-9`: `EVNT PROP pid=10` maps `0..180 deg -> 100..165` into `doppler_scale = 1.0..1.65`
        //    (NOT dB volume attenuation — `mod_gain` remains `1.0`).
        let pid10 = FmodExtraPropCurve {
            instrument_index: None,
            property_id: 10,
            curve: FmodBoundCurve {
                param_name: "event cone angle".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 0.0, y: 100.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 180.0, y: 165.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        };
        let mut mod_rt = EventModulatorRuntime::from_bindings(&[], std::slice::from_ref(&pid10));
        let p_c0 = FmodEvalParams { cone_angle_deg: 0.0, ..Default::default() };
        mod_rt.update_params(&p_c0);
        let (g0, p0, d0) = mod_rt.step_continuous(48_000.0);
        assert!((g0 - 1.0).abs() < 1e-6 && (p0 - 1.0).abs() < 1e-6 && (d0 - 1.0).abs() < 1e-5);
        let p_c180 = FmodEvalParams { cone_angle_deg: 180.0, ..Default::default() };
        mod_rt.update_params(&p_c180);
        let (g180, p180, d180) = mod_rt.step_continuous(48_000.0);
        assert!(
            (g180 - 1.0).abs() < 1e-6 && (p180 - 1.0).abs() < 1e-6 && (d180 - 1.65).abs() < 1e-5,
            "A3-O4-9: EVNT PROP pid=10 must set doppler_scale=1.65 without changing gain/pitch (g={g180}, p={p180}, d={d180})"
        );
        // Also verify `FmodContinuousEvent::next_stereo_sample` (`fmod_synth.rs:2444-2446`) applies
        // `scaled_doppler = 1 + (doppler_pitch - 1) * doppler_scale` (`1.2 -> 1.33` at `cone=180` vs `1.20` at `cone=0`)!
        let ramp_pcm = Arc::new(
            FmodPcmLoop::from_mono(48_000, (0..4096).map(|i| i as f32 / 4096.0).collect())
                .expect("ramp pcm"),
        );
        let mut pool = HashMap::new();
        pool.insert((0usize, 0usize), ramp_pcm);
        let ev = FmodEventGraph {
            guid: FmodGuid([91; 16]),
            path: "event:/doppler_pid10".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![rbr_formats::fmod_studio::FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "ramp".into(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: true,
                loop_count: -1,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        let mut cev0 = FmodContinuousEvent::from_graph_with_modulators(
            &ev,
            &[],
            std::slice::from_ref(&pid10),
            &pool,
            48_000.0,
        )
        .unwrap();
        let mut cev180 = FmodContinuousEvent::from_graph_with_modulators(&ev, &[], &[pid10], &pool, 48_000.0).unwrap();
        cev0.update_targets(p_c0);
        cev180.update_targets(p_c180);
        let ph0_start = cev0.layers[0].phase;
        let ph180_start = cev180.layers[0].phase;
        for _ in 0..100 {
            let _ = cev0.next_stereo_sample(48_000.0, 1.0, 1.2);
            let _ = cev180.next_stereo_sample(48_000.0, 1.0, 1.2);
        }
        let dph0 = cev0.layers[0].phase - ph0_start;
        let dph180 = cev180.layers[0].phase - ph180_start;
        assert!(
            (dph0 - 120.0).abs() < 0.25 && (dph180 - 133.0).abs() < 0.25,
            "A3-O4-9: scaled_doppler must advance phase by 120.0 at cone=0 vs 133.0 at cone=180 (got dph0={dph0:.3}, dph180={dph180:.3})"
        );
    }

    #[test]
    fn full_game_outer_r1_a3b_1_2_3_8_9_fmod_unity_mod_release_playlist_liveparam() {
        use rbr_formats::fmod_studio::{
            FmodCurve, FmodCurvePoint, FmodEventModulatorBinding, FmodGuid, FmodLayerInstrument,
            FmodModulator, FmodModulatorKind, FmodPlaylistPlayMode, FmodSamplePropCurve,
            FmodSampleRef,
        };
        let sr = 48_000.0f32;

        // A3b-O1-9: `LiveParam::from_name("speed")` is rejected (only `"car_speed"` matches `NgpFmodDaemon`).
        assert_eq!(LiveParam::from_name("speed"), None);
        assert!(LiveParam::from_name("car_speed").is_some());

        // Shared sample pool: 3 distinct constant-level clips (0.2, 0.5, 0.9) so variant order is observable.
        let mut pool = HashMap::new();
        pool.insert((0usize, 0usize), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.2; 4800]).unwrap()));
        pool.insert((0usize, 1usize), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 4800]).unwrap()));
        pool.insert((0usize, 2usize), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.9; 4800]).unwrap()));

        // A3b-O1-3: AHDSR release tail ramps down smoothly when a continuous layer's range gate closes!
        let ahdsr_rel = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0x12; 16]),
                owner_guid: FmodGuid([0x11; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: 0.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 0.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 50.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let ev_rel = FmodEventGraph {
            guid: FmodGuid([0x21; 16]),
            path: "event:/test_ahdsr_release".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "c05".into(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: vec![("rpm".into(), 1000.0, 5000.0)],
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: true,
                loop_count: -1,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        let mut cev = FmodContinuousEvent::from_graph_with_modulators(&ev_rel, std::slice::from_ref(&ahdsr_rel), &[], &pool, sr).unwrap();
        let p_in = FmodEvalParams { rpms: 3000.0, ..Default::default() };
        let p_out = FmodEvalParams { rpms: 500.0, ..Default::default() };
        cev.update_targets(p_in);
        for _ in 0..512 {
            let _ = cev.next_stereo_sample(sr, 1.0, 1.0);
        }
        let (steady_l, _) = cev.next_stereo_sample(sr, 1.0, 1.0);
        assert!(steady_l > 0.45, "in-gate steady output should be ~0.5, got {steady_l:.4}");
        cev.update_targets(p_out);
        for _ in 0..600 {
            let _ = cev.next_stereo_sample(sr, 1.0, 1.0);
        }
        let (mid_rel_l, _) = cev.next_stereo_sample(sr, 1.0, 1.0);
        for _ in 0..3000 {
            let _ = cev.next_stereo_sample(sr, 1.0, 1.0);
        }
        let (end_rel_l, _) = cev.next_stereo_sample(sr, 1.0, 1.0);
        assert!(
            mid_rel_l > 0.01 && mid_rel_l < steady_l * 0.9 && end_rel_l < 0.002,
            "A3b-O1-3: AHDSR release must decay smoothly (steady={steady_l:.4}, mid={mid_rel_l:.4}, end={end_rel_l:.5})"
        );

        // A3b-O1-2 + REG-A3b-5: Discrete voice `Randomizer` `mod_vol_gain` is NOT clobbered back
        // to `1.0` by `update_listener_bus_gains_with_dt`, discrete LFO (`pid=0`) steps during
        // `next_stereo_sample`, and `update_listener_bus_gains_with_dt` preserves trigger-time
        // discrete params (`exhaustpop`) instead of clobbering LFO rate curves to `0.0`.
        let rand_disc = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0x32; 16]),
                owner_guid: FmodGuid([0x31; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Randomizer { amount: 24.0 },
                param_curves: Vec::new(),
            },
        };
        let lfo_disc = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0x33; 16]),
                owner_guid: FmodGuid([0x31; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 0.0,
                    depth: 12.0,
                    phase_deg: 0.0,
                    direction: 0.0,
                },
                param_curves: vec![(
                    27,
                    FmodBoundCurve {
                        param_name: "exhaustpop".into(),
                        curve: FmodCurve {
                            points: vec![
                                FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                                FmodCurvePoint { x: 1.0, y: 20.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                )],
            },
        };
        let ev_disc = FmodEventGraph {
            guid: FmodGuid([0x30; 16]),
            path: "event:/test_disc_mod".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 2, // 0.9
                    sample_name: "c09".into(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: false,
                loop_count: 0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        // 1) Pure Randomizer test: draw `mod_vol_gain != 1.0`, call `update_listener_bus_gains_with_dt`,
        //    and verify active voice keeps `mod_vol_gain` (fails on `e52162e` where gain resets to `1.0`).
        let mut drt_rand = FmodDiscreteRuntime::from_graph_with_extras(
            &ev_disc,
            &[rand_disc],
            &[],
            &[],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        assert!(drt_rand.trigger(&p_in, 0.0, 1.0));
        let pre_gain = drt_rand.active_voices[0].as_ref().unwrap().gain;
        let mod_vol_gain = drt_rand.active_voices[0].as_ref().unwrap().mod_vol_gain;
        assert!(
            (mod_vol_gain - 1.0).abs() > 0.05,
            "REG-A3b-5: randomizer must produce non-unity mod_vol_gain, got {mod_vol_gain}"
        );
        drt_rand.update_listener_bus_gains_with_dt(&p_in, 0.01);
        let post_gain = drt_rand.active_voices[0].as_ref().unwrap().gain;
        assert!(
            (post_gain - pre_gain).abs() < 1e-4,
            "REG-A3b-5: update_listener_bus_gains must preserve randomizer mod_vol_gain ({post_gain} vs {pre_gain})"
        );
        // 2) Discrete LFO + merged trigger param (`exhaustpop = 1.0` -> rate 20 Hz, NOT clobbered to 0 Hz).
        let mut drt_lfo = FmodDiscreteRuntime::from_graph_with_extras(
            &ev_disc,
            &[lfo_disc],
            &[],
            &[],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        let p_pop = FmodEvalParams { exhaustpop: 1.0, ..p_in };
        let p_live_zero_pop = FmodEvalParams { exhaustpop: 0.0, ..p_in };
        assert!(drt_lfo.trigger(&p_pop, 0.0, 1.0));
        drt_lfo.update_listener_bus_gains_with_dt(&p_live_zero_pop, 0.01);
        let (mut lfo_min, mut lfo_max) = (f32::INFINITY, f32::NEG_INFINITY);
        for _ in 0..2400 {
            let (l, _) = drt_lfo.next_stereo_sample(sr, 1.0);
            lfo_min = lfo_min.min(l);
            lfo_max = lfo_max.max(l);
        }
        assert!(
            lfo_max - lfo_min > 0.5,
            "REG-A3b-5: discrete LFO driven by trigger-time exhaustpop=1 must modulate gain even after live update with exhaustpop=0 (range={lfo_min:.3}..{lfo_max:.3})"
        );

        // REG-A3b-1: Cross-fader folding in `FmodRuntimeBus::from_node` commutes `ChannelMix`
        // (`output_grouping = 7`) from `post_effects` into `pre_effects` multi-ch `ConvolutionReverb`
        // even when `dry_db = 0.0` (active dry).
        let mut ir4_pcm = vec![0i16; 4 * 64];
        ir4_pcm[2] = i16::MAX;
        ir4_pcm[3] = i16::MAX;
        let conv_fx_node = rbr_formats::fmod_studio::FmodBusEffect {
            guid: FmodGuid([0x51; 16]),
            dsp_type: 32,
            bypassed: false,
            kind: rbr_formats::fmod_studio::FmodDspEffectKind::ConvolutionReverb {
                wet_db: 0.0,
                dry_db: 0.0,
                linked: false,
                ir_bytes_len: 2 + 4 * 64 * 2,
                ir: Some(Arc::new(rbr_formats::fmod_studio::FmodConvolutionIr {
                    channels: 4,
                    pcm_i16: ir4_pcm,
                })),
                wet_db_curves: Vec::new(),
            },
            param_curves: Vec::new(),
        };
        let cm_fx_node = rbr_formats::fmod_studio::FmodBusEffect {
            guid: FmodGuid([0x52; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: rbr_formats::fmod_studio::FmodDspEffectKind::ChannelMix {
                output_grouping: 7,
                gain_db: [0.0, -6.0206, -80.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        let bus_node = rbr_formats::fmod_studio::FmodBusNode {
            guid: FmodGuid([0x50; 16]),
            pre_ops: vec![rbr_formats::fmod_studio::FmodBusOp::Dsp(conv_fx_node.clone())],
            pre_effects: vec![conv_fx_node],
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: Vec::new(),
            post_ops: vec![rbr_formats::fmod_studio::FmodBusOp::Dsp(cm_fx_node.clone())],
            post_effects: vec![cm_fx_node],
            post_sends: Vec::new(),
        };
        let ret_map: HashMap<FmodGuid, usize> = HashMap::new();
        let mut rbus = FmodRuntimeBus::from_node(&bus_node, &ret_map, sr);
        assert!(
            rbus.post_ops.is_empty(),
            "REG-A3b-1: post_effects ChannelMix (grouping=7) must commute across fader into pre_effects active-dry ConvolutionReverb"
        );
        let mut ret_acc: Vec<[f32; 2]> = Vec::new();
        let (bl, br) = rbus.process_stereo(1.0, 1.0, sr, &mut ret_acc, None);
        // Zero-latency ConvolutionReverb (`A3b-O2-4`): sample 0 sums trimmed dry `(1.0, 0.5)`
        // + folded wet `(0.0, FRAC_1_SQRT_2)` immediately!
        assert!(
            (bl - 1.0).abs() < 0.02
                && (br - (0.5 + std::f32::consts::FRAC_1_SQRT_2)).abs() < 0.04,
            "REG-A3b-1+A3b-O2-4: commuted bus must trim dry L/R + emit zero-latency wet on sample 0 (bl={bl:.4}, br={br:.4})"
        );
        let (mut bus_tail_l, mut bus_tail_r) = (0.0f32, 0.0f32);
        for _ in 0..1024 {
            let (wl, wr) = rbus.process_stereo(0.0, 0.0, sr, &mut ret_acc, None);
            bus_tail_l = bus_tail_l.max(wl.abs());
            bus_tail_r = bus_tail_r.max(wr.abs());
        }
        assert!(
            bus_tail_l < 1e-4 && bus_tail_r < 1e-4,
            "A3b-O2-4: zero-latency impulse-at-0 bus must emit zero delayed echo (L={bus_tail_l:.5}, R={bus_tail_r:.5})"
        );

        // REG-A3b-2: Finite `loop_count = 0` instrument with volume AHDSR release re-arms and
        // re-triggers cleanly after release finishes (instead of staying `Exhausted`).
        let mut ev_fin_rel = ev_rel.clone();
        ev_fin_rel.instruments[0].looping = false;
        ev_fin_rel.instruments[0].loop_count = 0;
        let mut rt_fin_rel = FmodContinuousEvent::from_graph_with_extras(
            &ev_fin_rel,
            std::slice::from_ref(&ahdsr_rel),
            &[],
            &[],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        rt_fin_rel.update_targets(p_in);
        for _ in 0..256 {
            let _ = rt_fin_rel.next_stereo_sample(sr, 0.05, 1.0);
        }
        rt_fin_rel.update_targets(p_out); // Enter release while finite_state == Exhausted (after 128-sample clip finished)
        for _ in 0..6_000 {
            let _ = rt_fin_rel.next_stereo_sample(sr, 0.05, 1.0); // Release finishes completely
        }
        // Re-open gate immediately on the next control block: must re-arm & re-trigger audibly!
        rt_fin_rel.update_targets(p_in);
        let mut retrigger_peak = 0.0f32;
        for _ in 0..128 {
            let (l, _) = rt_fin_rel.next_stereo_sample(sr, 0.05, 1.0);
            retrigger_peak = retrigger_peak.max(l.abs());
        }
        assert!(
            retrigger_peak > 0.25,
            "REG-A3b-2: finite instrument must re-arm & re-trigger after AHDSR release completes (peak={retrigger_peak:.4})"
        );

        // REG-A3b-2-R2: Continuous layer that fails trigger probability (`probability_pct = 0.0`)
        // must stay completely silent on both gate open AND subsequent gate close (must NOT enter
        // an AHDSR release tail that revives `target_gain` via `recompute_variant_targets`).
        let mut ev_prob0 = ev_rel.clone();
        ev_prob0.instruments[0].probability_pct = 0.0;
        let mut rt_prob0 = FmodContinuousEvent::from_graph_with_extras(
            &ev_prob0,
            std::slice::from_ref(&ahdsr_rel),
            &[],
            &[],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        rt_prob0.update_targets(p_in);
        let mut open_peak = 0.0f32;
        for _ in 0..128 {
            let (l, _) = rt_prob0.next_stereo_sample(sr, 0.05, 1.0);
            open_peak = open_peak.max(l.abs());
        }
        rt_prob0.update_targets(p_out);
        let mut close_peak = 0.0f32;
        for _ in 0..256 {
            let (l, _) = rt_prob0.next_stereo_sample(sr, 0.05, 1.0);
            close_peak = close_peak.max(l.abs());
        }
        assert!(
            open_peak == 0.0 && close_peak == 0.0,
            "REG-A3b-2-R2: probability=0% layer must remain silent on open ({open_peak:.5}) and close ({close_peak:.5})"
        );

        // REG-A3b-4: Virtual-voice admission sees child variant `Distance` curve (admitting a
        // silent-at-far-distance voice that becomes audible when listener moves closer), and
        // `SlewParamSlot::from_name_lower(\"speed\")` returns `None` (`REG-A3b-6`).
        assert_eq!(SlewParamSlot::from_name_lower("speed"), None);
        assert_eq!(SlewParamSlot::from_name_lower("car_speed"), Some(SlewParamSlot::CarSpeedKmh));
        let child_dist_curve = FmodSamplePropCurve {
            instrument_index: 0,
            sample_index: 2,
            property_id: 0,
            curve: FmodBoundCurve {
                param_name: "Distance".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 50.0, y: -80.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        };
        let mut drt_child = FmodDiscreteRuntime::from_graph_with_extras(
            &ev_disc,
            &[],
            &[],
            &[],
            &[child_dist_curve],
            &pool,
            sr,
        )
        .unwrap();
        let p_far = FmodEvalParams { distance_m: 100.0, ..p_in };
        assert!(
            drt_child.trigger(&p_far, 0.0, 1.0),
            "REG-A3b-4: discrete voice whose sole live Distance curve is on child variant must be virtually admitted at distance=100"
        );
        let p_near = FmodEvalParams { distance_m: 0.0, ..p_in };
        drt_child.update_listener_bus_gains_with_dt(&p_near, 0.01);
        assert!(
            drt_child.active_voices[0].as_ref().is_some_and(|v| v.gain > 0.5),
            "REG-A3b-4: virtually admitted child-curve voice must promote when listener moves to distance=0"
        );
        // REG-A3b-4 (part 2): Continuous looping `Sequential` playlist (`loop_count == -1`) starts on
        // variant `0` on rising edge even when variant `1` has higher weight (99.0 vs 1.0).
        let mut ev_cont_seq = ev_rel.clone();
        ev_cont_seq.instruments[0].is_playlist = true;
        ev_cont_seq.instruments[0].samples = vec![
            FmodSampleRef { snd_index: 0, sample_index: 0, sample_name: "v0".into(), weight: 1.0, volume_db: 0.0, pitch_semitones: 0.0 },
            FmodSampleRef { snd_index: 0, sample_index: 2, sample_name: "v2".into(), weight: 99.0, volume_db: 0.0, pitch_semitones: 0.0 },
        ];
        let mut rt_cont_seq = FmodContinuousEvent::from_graph_with_extras(
            &ev_cont_seq,
            &[],
            &[],
            &[FmodPlaylistPlayMode::Sequential],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        rt_cont_seq.update_targets(p_in);
        assert_eq!(
            rt_cont_seq.layers[0].active_variant, 0,
            "REG-A3b-4: continuous looping Sequential playlist must pick variant 0 on rising edge (not max-weight variant 1)"
        );

        // A3b-O1-8: `Sequential` playlist walks variants `0 -> 1 -> 2` regardless of `random_draw`,
        // and `FmodSamplePropCurve` scales child variant volume.
        let ev_seq = FmodEventGraph {
            guid: FmodGuid([0x40; 16]),
            path: "event:/test_seq_plst".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![
                    FmodSampleRef { snd_index: 0, sample_index: 0, sample_name: "v0".into(), weight: 1.0, volume_db: 0.0, pitch_semitones: 0.0 },
                    FmodSampleRef { snd_index: 0, sample_index: 1, sample_name: "v1".into(), weight: 1.0, volume_db: 0.0, pitch_semitones: 0.0 },
                    FmodSampleRef { snd_index: 0, sample_index: 2, sample_name: "v2".into(), weight: 1.0, volume_db: 0.0, pitch_semitones: 0.0 },
                ],
                is_playlist: true,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: false,
                loop_count: 0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        let child_curve = FmodSamplePropCurve {
            instrument_index: 0,
            sample_index: 0,
            property_id: 0, // volume_db = -6.0206 dB (~0.5x on v0 -> 0.1 instead of 0.2)
            curve: FmodBoundCurve {
                param_name: "rpm".into(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 0.0, y: -6.0206, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 10000.0, y: -6.0206, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        };
        let mut seq_rt = FmodDiscreteRuntime::from_graph_with_extras(
            &ev_seq,
            &[],
            &[],
            &[FmodPlaylistPlayMode::Sequential],
            &[child_curve],
            &pool,
            sr,
        )
        .unwrap();
        let mut trig_levels = [0.0f32; 3];
        for slot in &mut trig_levels {
            assert!(seq_rt.trigger(&p_in, 0.99, 1.0));
            let mut pk = 0.0f32;
            for f in 0..5000 {
                let (l, _) = seq_rt.next_stereo_sample(sr, 1.0);
                if f < 32 {
                    pk = pk.max(l.abs());
                }
            }
            *slot = pk;
        }
        assert!(
            (trig_levels[0] - 0.1).abs() < 0.02
                && (trig_levels[1] - 0.5).abs() < 0.02
                && (trig_levels[2] - 0.9).abs() < 0.02,
            "A3b-O1-8: Sequential playlist + child sample curve must play ~0.1, 0.5, 0.9 in order, got {trig_levels:?}"
        );

        // A3b-O1-1: Legacy `FmodDiscreteEvent::evaluate` no longer multiplies by synthetic `0.55`.
        let legacy_ev = FmodDiscreteEvent {
            instruments: vec![DiscreteInstrument {
                variants: vec![DiscreteSampleVariant {
                    raw_sample_idx: 0,
                    sample_name: "c09".into(),
                    clip: Arc::new(AudioClip { sample_rate: 48_000, samples: vec![0.9; 128] }),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    pitch_semitone_curves: Vec::new(),
                }],
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                playlist_mode: rbr_formats::fmod_studio::FmodPlaylistPlayMode::Random,
                playlist_cursor: PlaylistCursor::default(),
                extra_curves: Vec::new(),
                randomizers: Vec::new(),
            }],
        };
        match legacy_ev.evaluate(&p_in, 0.0, 1.0) {
            DiscreteEventOutcome::Triggered(clips) => {
                assert!(
                    (clips[0].gain - 1.0).abs() < 1e-4,
                    "A3b-O1-1: legacy FmodDiscreteEvent gain must be unity 1.0 (not 0.55), got {}",
                    clips[0].gain
                );
            }
            other => panic!("expected Triggered, got {other:?}"),
        }
    }

    #[test]
    fn full_game_outer_r2_a3b_1_6_11_muit_ahdsr_variant_release_alllfe_and_discrete_event() {
        use rbr_formats::fmod_studio::{
            FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
            FmodEventModulatorBinding, FmodGuid, FmodModulatorKind, FmodPlaylistPlayMode,
        };
        let sr = 48_000.0f32;

        // A3b-O2-1: Child `WAIT` volume AHDSR on variant 0 (`sample_index: Some(0)`) must NOT
        // stall open when active variant switches to variant 1 before gate closes!
        let ahdsr_v0 = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(0),
            property_id: 0,
            map: None,
            modulator: rbr_formats::fmod_studio::FmodModulator {
                guid: FmodGuid([0x91; 16]),
                owner_guid: FmodGuid([0x90; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: 0.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 0.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 100.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut mods = EventModulatorRuntime::from_bindings(std::slice::from_ref(&ahdsr_v0), &[]);
        // Activate variant 0 briefly, then switch to variant 1 and close gate.
        let _ = mods.step_layer_mod(0, 0, true, sr);
        assert!(
            !mods.trigger_layer_ahdsr_release(0, 1),
            "A3b-O2-1: closing gate while on variant 1 must not trigger variant 0's child AHDSR release"
        );
        assert!(
            !mods.has_active_layer_release(0, 1),
            "A3b-O2-1: variant 1 must not report stalled release from variant 0"
        );
        // Even if variant 0 entered release and variant switched to 1 mid-release, stepping
        // variant 1 must still drain variant 0's release rather than leaving it stalled!
        let _ = mods.step_layer_mod(0, 0, true, sr);
        assert!(mods.trigger_layer_ahdsr_release(0, 0));
        for _ in 0..5000 {
            let _ = mods.step_layer_mod(0, 1, false, sr);
        }
        assert!(
            !mods.has_active_layer_release(0, 0),
            "A3b-O2-1: inactive variant 0 releasing AHDSR must finish draining cleanly"
        );

        // A3b-O2-6: `is_foldable_surround_channel_mix` rejects `output_grouping = 6` (`ALLLFE`).
        let cm_alllfe = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 33,
            bypassed: false,
            kind: FmodDspEffectKind::ChannelMix {
                output_grouping: 6,
                gain_db: [0.0, -6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        assert!(
            !is_foldable_surround_channel_mix(&cm_alllfe),
            "A3b-O2-6: ALLLFE (grouping=6) must not be folded into ConvolutionReverb"
        );

        // A3b-O2-11: `FmodDiscreteEvent::evaluate` honors `Sequential` playlist mode and child
        // `FmodSamplePropCurve` volume curves!
        let clip_a = Arc::new(AudioClip { sample_rate: 48_000, samples: vec![0.5; 64] });
        let clip_b = Arc::new(AudioClip { sample_rate: 48_000, samples: vec![0.5; 64] });
        let curve_m6 = FmodBoundCurve {
            param_name: "rpm".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: -6.0206, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: -6.0206, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let disc = FmodDiscreteEvent {
            instruments: vec![DiscreteInstrument {
                variants: vec![
                    DiscreteSampleVariant {
                        raw_sample_idx: 0,
                        sample_name: "v0".into(),
                        clip: Arc::clone(&clip_a),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: Vec::new(),
                        pitch_semitone_curves: Vec::new(),
                    },
                    DiscreteSampleVariant {
                        raw_sample_idx: 1,
                        sample_name: "v1".into(),
                        clip: Arc::clone(&clip_b),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: vec![curve_m6],
                        pitch_semitone_curves: Vec::new(),
                    },
                ],
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                playlist_mode: FmodPlaylistPlayMode::Sequential,
                playlist_cursor: PlaylistCursor::default(),
                extra_curves: Vec::new(),
                randomizers: Vec::new(),
            }],
        };
        let p = FmodEvalParams::default();
        let DiscreteEventOutcome::Triggered(t0) = disc.evaluate(&p, 0.0, 1.0) else {
            panic!("expected v0");
        };
        let DiscreteEventOutcome::Triggered(t1) = disc.evaluate(&p, 0.0, 1.0) else {
            panic!("expected v1");
        };
        assert_eq!(t0[0].sample_name, "v0");
        assert_eq!(t1[0].sample_name, "v1");
        assert!(
            (t0[0].gain - 1.0).abs() < 1e-3 && (t1[0].gain - 0.5).abs() < 0.02,
            "A3b-O2-11: Sequential + sample volume curve must yield (1.0, 0.5), got ({}, {})",
            t0[0].gain,
            t1[0].gain
        );

        // R1-A3b-2: `FmodDiscreteEvent` Shuffle bag draws all 3 items without replacement
        // (even on repeated `draw = 0.0`), applies child `property_id == 4` fade curves, and
        // matches `randomizers` against `raw_sample_idx` when earlier variants were skipped!
        let fade_half = FmodBoundCurve {
            param_name: "rpm".into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.5, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 0.5, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let shuf_ev = FmodDiscreteEvent {
            instruments: vec![DiscreteInstrument {
                variants: vec![
                    DiscreteSampleVariant {
                        raw_sample_idx: 1, // simulates raw index 0 skipped
                        sample_name: "s1".into(),
                        clip: Arc::clone(&clip_a),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                        fade_curves: vec![fade_half],
                        volume_db_curves: Vec::new(),
                        pitch_semitone_curves: Vec::new(),
                    },
                    DiscreteSampleVariant {
                        raw_sample_idx: 2,
                        sample_name: "s2".into(),
                        clip: Arc::clone(&clip_b),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: Vec::new(),
                        pitch_semitone_curves: Vec::new(),
                    },
                    DiscreteSampleVariant {
                        raw_sample_idx: 3,
                        sample_name: "s3".into(),
                        clip: clip_a,
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: Vec::new(),
                        pitch_semitone_curves: Vec::new(),
                    },
                ],
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                playlist_mode: FmodPlaylistPlayMode::Shuffle,
                playlist_cursor: PlaylistCursor::default(),
                extra_curves: Vec::new(),
                randomizers: vec![CompiledRandomMod {
                    instrument_index: Some(0),
                    sample_index: Some(1),
                    property_id: 1,
                    vol_map: None,
                    vol_map_zero: 0.0,
                    is_unit_db: false,
                    min_val: -6.0,
                    max_val: 6.0,
                }], // targets raw_sample_idx=1 (pitch +/-6 st)
            }],
        };
        let DiscreteEventOutcome::Triggered(sh0) = shuf_ev.evaluate(&p, 0.0, 1.0) else {
            panic!("sh0");
        };
        let DiscreteEventOutcome::Triggered(sh1) = shuf_ev.evaluate(&p, 0.0, 1.0) else {
            panic!("sh1");
        };
        let DiscreteEventOutcome::Triggered(sh2) = shuf_ev.evaluate(&p, 0.0, 1.0) else {
            panic!("sh2");
        };
        assert_eq!(
            [sh0[0].sample_name.as_str(), sh1[0].sample_name.as_str(), sh2[0].sample_name.as_str()],
            ["s1", "s2", "s3"],
            "R1-A3b-2: Shuffle bag must exhaust all 3 variants without repeating s1 before s3"
        );
        assert!(
            (sh0[0].gain - 0.5).abs() < 1e-3,
            "R1-A3b-2: child fade_curves (pid=4) must scale s1 gain to 0.5, got {}",
            sh0[0].gain
        );
        assert!(
            (sh0[0].pitch - 1.0).abs() > 1e-3,
            "R1-A3b-2: randomizer targeting raw_sample_idx=1 must match s1 at variants[0] (pitch={})",
            sh0[0].pitch
        );
    }

    #[test]
    fn full_game_outer_r3_a3b_4_5_muit_child_ahdsr_and_randomizer_retrigger() {
        use rbr_formats::fmod_studio::{
            FmodEventModulatorBinding, FmodLayerInstrument, FmodModulator, FmodModulatorKind,
            FmodSampleRef,
        };
        // Build a 2-variant sequential looping MUIT (`loop_count = -1`) with:
        // - Child `AHDSR` (pid=0 Volume, attack=50 ms, initial=-80 dB) bound to `sample_index = Some(0)` (`A3b-O3-5`)
        // - Child `Randomizer` (pid=1 Pitch, amount=12 st) + `StartOffset` (pid=11, amount=50%) bound to `sample_index = Some(1)` (`A3b-O3-4`)
        let pcm0 = Arc::new(FmodPcmLoop {
            sample_rate: 48_000.0,
            samples: vec![0.5; 64],
            stereo: None,
            loop_start: 0.0,
            loop_end: 64.0,
            fade_len: 0.0,
            has_explicit_loop_points: false,
        });
        let pcm1 = Arc::new(FmodPcmLoop {
            sample_rate: 48_000.0,
            samples: vec![0.5; 64],
            stereo: None,
            loop_start: 0.0,
            loop_end: 64.0,
            fade_len: 0.0,
            has_explicit_loop_points: false,
        });
        let mut pool = HashMap::new();
        pool.insert((0, 0), pcm0);
        pool.insert((0, 1), pcm1);
        let inst = FmodLayerInstrument {
            output_bus: FmodGuid::default(),
            samples: vec![
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "s0".to_string(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                },
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "s1".to_string(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                },
            ],
            range_gates: Vec::new(),
            is_playlist: true,
            looping: true,
            loop_count: -1,
            probability_pct: 100.0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: Vec::new(),
            gain_paths: Vec::new(),
            has_authored_routing: false,
            pitch_semitone_curves: Vec::new(),
        };
        let mut layer = FmodVoiceLayer::from_instrument(
            &inst,
            FmodPlaylistPlayMode::Sequential,
            &[],
            &pool,
            &HashMap::new(),
            0,
        )
        .expect("2-variant MUIT");
        let bindings = vec![
            FmodEventModulatorBinding {
                instrument_index: Some(0),
                sample_index: Some(0),
                property_id: 0, // Volume AHDSR
                map: None,
                modulator: FmodModulator {
                    guid: FmodGuid::default(),
                    owner_guid: FmodGuid::default(),
                    property_id: 0,
                    unit: 1,
                    kind: FmodModulatorKind::Ahdsr {
                        initial_value: -80.0,
                        peak_value: 0.0,
                        sustain_value: 0.0,
                        final_value: -80.0,
                        attack_time_ms: 50.0,
                        hold_time_ms: 0.0,
                        decay_time_ms: 0.0,
                        release_time_ms: 50.0,
                        attack_shape: 0.0,
                        decay_shape: 0.0,
                        release_shape: 0.0,
                    },
                    param_curves: Vec::new(),
                },
            },
            FmodEventModulatorBinding {
                instrument_index: Some(0),
                sample_index: Some(1),
                property_id: 1, // Pitch Randomizer
                map: None,
                modulator: FmodModulator {
                    guid: FmodGuid::default(),
                    owner_guid: FmodGuid::default(),
                    property_id: 1,
                    unit: 0,
                    kind: FmodModulatorKind::Randomizer { amount: 12.0 },
                    param_curves: Vec::new(),
                },
            },
            FmodEventModulatorBinding {
                instrument_index: Some(0),
                sample_index: Some(1),
                property_id: 11, // StartOffset Randomizer (`PRPS pid=11`)
                map: None,
                modulator: FmodModulator {
                    guid: FmodGuid::default(),
                    owner_guid: FmodGuid::default(),
                    property_id: 11,
                    unit: 0,
                    kind: FmodModulatorKind::Randomizer { amount: 50.0 },
                    param_curves: Vec::new(),
                },
            },
        ];
        let mut mods = EventModulatorRuntime::from_bindings(&bindings, &[]);
        let p = FmodEvalParams::default();
        // Trigger initial play (`gate_open = true`, starts on variant 0) and settle AHDSR to 0 dB!
        layer.update_targets(&p, &mut mods);
        for _ in 0..4_800 {
            let _ = mods.step_layer_mod(0, 0, true, 48_000.0);
        }
        assert!(
            mods.ahdsrs[0].last_db > -1.0,
            "AHDSR on sample 0 must reach 0 dB after 100 ms attack, got {}",
            mods.ahdsrs[0].last_db
        );
        // Step samples under held gate across up to 4 wraps 0->1 (`A3b-O3-4` + `A3b-O5-8` signed
        // StartOffset randomizer draws in `[-0.5*amt, +0.5*amt]`, so positive draws occur across wraps).
        let mut saw_v1 = false;
        let mut v1_pitch = 0.0f32;
        let mut max_v1_phase = 0.0f64;
        for _ in 0..80 {
            let _ = layer.next_stereo_sample_with_mods(
                48_000.0,
                1.0,
                1.0,
                1.0,
                1.0,
                true,
                Some(&mut mods),
            );
            if layer.active_variant == 1 {
                saw_v1 = true;
                v1_pitch = layer.mod_rand_pitch_st;
                max_v1_phase = max_v1_phase.max(layer.phase);
                break;
            }
        }
        assert!(
            saw_v1 && v1_pitch.abs() > 1e-4,
            "A3b-O3-4: variant wrap 0->1 under held gate must roll child pitch ({v1_pitch})"
        );
        // Continue stepping until variant 1 finishes -> wraps back to variant 0 (`A3b-O3-5` & `R1-A3b-3`)!
        // Sample 0 of the wrapped variant 0 MUST apply `step_post_wrap_child_mod` immediately (`-80 dB`
        // -> output `0.0`, NO 1-sample `0.5` spike from stale variant 1 gain!).
        let mut saw_v0_again = false;
        let mut wrap_out_l = 1.0f32;
        for _ in 0..200 {
            let (ol, _) = layer.next_stereo_sample_with_mods(
                48_000.0,
                0.0052, // realistic 48 kHz 4 ms alpha (`R1-A3b-4`)
                1.0,
                1.0,
                1.0,
                true,
                Some(&mut mods),
            );
            if layer.active_variant == 0 {
                saw_v0_again = true;
                wrap_out_l = ol;
                break;
            }
        }
        assert!(
            saw_v0_again && wrap_out_l.abs() < 1e-4 && mods.ahdsrs[0].last_db < -60.0,
            "A3b-O3-5 / R1-A3b-3: wrapping 1->0 under held gate must reset child AHDSR AND emit 0.0 on sample 0 (out={wrap_out_l}, db={})",
            mods.ahdsrs[0].last_db
        );
        // Step a few more wraps to observe positive child StartOffset randomizer draws (`A3b-O5-8`).
        for _ in 0..400 {
            let prev = layer.active_variant;
            let _ = layer.next_stereo_sample_with_mods(
                48_000.0,
                1.0,
                1.0,
                1.0,
                1.0,
                true,
                Some(&mut mods),
            );
            if prev == 0 && layer.active_variant == 1 {
                max_v1_phase = max_v1_phase.max(layer.phase);
            }
        }
        assert!(
            max_v1_phase > 0.0,
            "A3b-O3-4 / A3b-O5-8: child StartOffset randomizer must produce positive phase offsets across wraps (max={max_v1_phase})"
        );

        // `R1-A3b-4`: Looping `MUIT` wrap with distinct per-variant `volume_db` (`-12 dB` -> `+6 dB`)
        // at realistic `alpha = 0.0052` (48 kHz `tau = 4 ms`) MUST snap `smooth_gain` immediately
        // to `target_gain` on wrap rather than slewing slowly from `-12 dB`!
        let pcm_exp = Arc::new(FmodPcmLoop {
            sample_rate: 48_000.0,
            samples: vec![0.5; 64],
            stereo: None,
            loop_start: 0.0,
            loop_end: 64.0,
            fade_len: 0.0,
            has_explicit_loop_points: true,
        });
        let mut pool_snap = HashMap::new();
        pool_snap.insert((0, 0), Arc::clone(&pcm_exp));
        pool_snap.insert((0, 1), pcm_exp);
        let inst_snap = FmodLayerInstrument {
            samples: vec![
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "s0".to_string(),
                    weight: 1.0,
                    volume_db: -12.0,
                    pitch_semitones: 0.0,
                },
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "s1".to_string(),
                    weight: 1.0,
                    volume_db: 6.0,
                    pitch_semitones: 0.0,
                },
            ],
            ..inst
        };
        let mut layer_snap = FmodVoiceLayer::from_instrument(
            &inst_snap,
            FmodPlaylistPlayMode::Sequential,
            &[],
            &pool_snap,
            &HashMap::new(),
            0,
        )
        .expect("snap layer");
        let mut mods_empty = EventModulatorRuntime::default();
        layer_snap.update_targets(&p, &mut mods_empty);
        let mut snapped_out = 0.0f32;
        for _ in 0..80 {
            let (ol, _) = layer_snap.next_stereo_sample_with_mods(
                48_000.0,
                0.0052,
                1.0,
                1.0,
                1.0,
                true,
                Some(&mut mods_empty),
            );
            if layer_snap.active_variant == 1 {
                snapped_out = ol;
                break;
            }
        }
        let exp_s1 = 0.5 * db_to_linear(6.0);
        assert!(
            (snapped_out - exp_s1).abs() < 0.05,
            "R1-A3b-4: looping MUIT wrap must snap smooth_gain immediately to +6 dB ({exp_s1:.4}), got {snapped_out:.4}"
        );
    }

    #[test]
    fn r2_a3b_1_2_3_continuous_event_muit_wrap_e2e_parent_mods_pitch_snap_and_closed_fadeout() {
        use rbr_formats::fmod_studio::{
            FmodEventGraph, FmodEventModulatorBinding, FmodLayerInstrument, FmodModulator,
            FmodModulatorKind, FmodPlaylistPlayMode, FmodSampleRef,
        };
        let sr = 48_000.0f32;
        let alpha = 0.0052f32; // realistic 48 kHz 4 ms voice smoother

        // Build explicit-loop DC clips for clean deterministic amplitude & phase checks.
        let mk_pcm = |len: usize, val: f32| {
            Arc::new(FmodPcmLoop {
                sample_rate: sr,
                samples: vec![val; len],
                stereo: None,
                loop_start: 0.0,
                loop_end: len as f64,
                fade_len: 0.0,
                has_explicit_loop_points: true,
            })
        };
        let mk_graph = |inst: FmodLayerInstrument| FmodEventGraph {
            guid: FmodGuid([0xA3; 16]),
            path: "event:/test_muit_wrap".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![inst],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };

        // ------------------------------------------------------------------------
        // Part A (`R2-A3b-3`): E2E `FmodContinuousEvent::next_stereo_sample` covering:
        //   - Parent AHDSR (never double-stepped on wrap) + Parent LFO (applied, never omitted)
        //   - Child AHDSR on variant 0 (sample 0 emits `0.0`, no stale variant 1 gain)
        //   - Distinct per-variant `volume_db` (`-12 dB -> +6 dB`) AND `pitch_semitones`
        //     (`0 st -> +12 st` = 2.0x pitch) snapped immediately at sample 0 on wrap!
        // ------------------------------------------------------------------------
        {
            let mut pool = HashMap::new();
            pool.insert((0, 0), mk_pcm(64, 0.5));
            pool.insert((0, 1), mk_pcm(64, 0.5));
            let inst = FmodLayerInstrument {
                output_bus: FmodGuid::default(),
                samples: vec![
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "s0".into(),
                        weight: 1.0,
                        volume_db: -12.0,
                        pitch_semitones: 0.0,
                    },
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 1,
                        sample_name: "s1".into(),
                        weight: 1.0,
                        volume_db: 6.0,
                        pitch_semitones: 12.0, // 2.0x playback pitch on s1
                    },
                ],
                range_gates: Vec::new(),
                is_playlist: true,
                looping: true,
                loop_count: -1,
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            };
            let bindings = vec![
                // Parent Volume AHDSR (`sample_index: None`): 10 ms attack `-12 -> 0 dB`, steady 0 dB after.
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: None,
                    property_id: 0,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 0,
                        unit: 1,
                        kind: FmodModulatorKind::Ahdsr {
                            initial_value: -12.0,
                            peak_value: 0.0,
                            sustain_value: 0.0,
                            final_value: -80.0,
                            attack_time_ms: 10.0,
                            hold_time_ms: 0.0,
                            decay_time_ms: 0.0,
                            release_time_ms: 500.0,
                            attack_shape: 0.0,
                            decay_shape: 0.0,
                            release_shape: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
                // Parent Volume LFO (`sample_index: None`): constant `+6 dB` (`shape=0`, `rate=0 Hz`, `phase=90 deg`, `depth=12 dB`, `direction=0`).
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: None,
                    property_id: 0,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 0,
                        unit: 1,
                        kind: FmodModulatorKind::Lfo {
                            shape: 0,
                            rate_hz: 0.0,
                            depth: 12.0,
                            phase_deg: 90.0,
                            direction: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
                // Child Volume AHDSR on variant 0 (`sample_index: Some(0)`): 50 ms attack `-80 -> 0 dB`.
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: Some(0),
                    property_id: 0,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 0,
                        unit: 1,
                        kind: FmodModulatorKind::Ahdsr {
                            initial_value: -80.0,
                            peak_value: 0.0,
                            sustain_value: 0.0,
                            final_value: -80.0,
                            attack_time_ms: 50.0,
                            hold_time_ms: 0.0,
                            decay_time_ms: 0.0,
                            release_time_ms: 50.0,
                            attack_shape: 0.0,
                            decay_shape: 0.0,
                            release_shape: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
            ];
            let graph = mk_graph(inst);
            let mut ev = FmodContinuousEvent::from_graph_with_extras(
                &graph,
                &bindings,
                &[],
                &[FmodPlaylistPlayMode::Sequential],
                &[],
                &pool,
                sr,
            )
            .expect("continuous event");
            let p = FmodEvalParams::default();
            ev.update_targets(p);

            // Step through variant 0 until it wraps to variant 1 (`0 -> 1`).
            let dt = 1.0 / sr;
            let mut wrap01_out = 0.0f32;
            let mut parent_elapsed_before = 0.0f32;
            let mut parent_elapsed_after = 0.0f32;
            let mut saw_v1 = false;
            for _ in 0..80 {
                let prev_e = ev.modulators.ahdsrs[0].elapsed_s;
                let (ol, _) = ev.next_stereo_sample(sr, alpha, 1.0);
                if ev.layers[0].active_variant == 1 {
                    saw_v1 = true;
                    wrap01_out = ol;
                    parent_elapsed_before = prev_e;
                    parent_elapsed_after = ev.modulators.ahdsrs[0].elapsed_s;
                    break;
                }
            }
            assert!(saw_v1, "R2-A3b-3: must wrap 0 -> 1 through FmodContinuousEvent");
            // 1. Parent AHDSR must advance strictly by `1 * dt` on the wrap sample (no double-stepping).
            assert!(
                ((parent_elapsed_after - parent_elapsed_before) - dt).abs() < 1e-7,
                "R2-A3b-3: parent AHDSR must step exactly once on wrap (delta={}, dt={dt})",
                parent_elapsed_after - parent_elapsed_before
            );
            // 2. Both `smooth_gain` (`+6 dB`) AND `smooth_pitch` (`+12 st = 2.0x`) must snap immediately!
            assert!(
                (ev.layers[0].smooth_pitch - 2.0).abs() < 1e-3,
                "R2-A3b-3: looping MUIT wrap must snap smooth_pitch to 2.0x (+12 st), got {}",
                ev.layers[0].smooth_pitch
            );
            // Expected sample-0 output on variant 1 includes variant +6 dB, parent AHDSR (`last_db`), and parent LFO (`+6 dB`):
            let parent_vol_db = ev.modulators.ahdsrs[0].last_db + 6.0;
            let exp_v1 = 0.5 * db_to_linear(6.0) * db_to_linear(parent_vol_db.clamp(-80.0, 12.0));
            assert!(
                (wrap01_out - exp_v1).abs() < 0.03,
                "R2-A3b-3: sample 0 on wrap 0->1 must combine snapped +6 dB gain + parent AHDSR + parent LFO (exp={exp_v1:.4}, got={wrap01_out:.4})"
            );
            // Verify next sample advances phase by ~2.0 (confirming snapped 2.0x pitch actually drives playback)!
            let phase_before = ev.layers[0].phase;
            let _ = ev.next_stereo_sample(sr, alpha, 1.0);
            let phase_step = ev.layers[0].phase - phase_before;
            assert!(
                (phase_step - 2.0).abs() < 1e-2,
                "R2-A3b-3: snapped +12 st pitch must advance phase by ~2.0 samples/tick, got {phase_step:.4}"
            );

            // 3. Continue stepping variant 1 until wrap `1 -> 0` (back to variant 0 with child AHDSR `initial = -80 dB`).
            // Sample 0 through `FmodContinuousEvent::next_stereo_sample` MUST emit `0.0` (NO stale variant-1 gain spike!).
            let mut saw_v0_again = false;
            let mut wrap10_out = 1.0f32;
            for _ in 0..80 {
                let (ol, _) = ev.next_stereo_sample(sr, alpha, 1.0);
                if ev.layers[0].active_variant == 0 {
                    saw_v0_again = true;
                    wrap10_out = ol;
                    break;
                }
            }
            assert!(
                saw_v0_again && wrap10_out.abs() < 1e-4,
                "R2-A3b-3 / R1-A3b-3: FmodContinuousEvent wrap 1->0 must emit 0.0 on sample 0 for child AHDSR initial=-80 dB (got {wrap10_out:.6})"
            );
        }

        // ------------------------------------------------------------------------
        // Part B (`R2-A3b-1`): Closed `range_gates` (no AHDSR release) MUST NEVER revive
        // `target_gain`/`smooth_gain` when phase crosses `loop_end` during fade-out!
        // ------------------------------------------------------------------------
        {
            let mut pool = HashMap::new();
            pool.insert((0, 0), mk_pcm(512, 0.5));
            pool.insert((0, 1), mk_pcm(512, 0.5));
            let inst = FmodLayerInstrument {
                output_bus: FmodGuid::default(),
                samples: vec![
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "s0".into(),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    },
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 1,
                        sample_name: "s1".into(),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    },
                ],
                range_gates: vec![("rpms".into(), 1000.0, 5000.0)],
                is_playlist: true,
                looping: true,
                loop_count: -1,
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            };
            let graph = mk_graph(inst);
            let mut ev = FmodContinuousEvent::from_graph_with_extras(
                &graph,
                &[],
                &[],
                &[FmodPlaylistPlayMode::Sequential],
                &[],
                &pool,
                sr,
            )
            .expect("gated event");
            let p_open = FmodEvalParams {
                rpms: 2000.0,
                ..FmodEvalParams::default()
            };
            let p_closed = FmodEvalParams {
                rpms: 500.0,
                ..FmodEvalParams::default()
            };
            ev.update_targets(p_open);
            // Settle `smooth_gain` to ~1.0 while keeping `phase` around ~150 inside the 512-sample loop.
            for _ in 0..1686 {
                let _ = ev.next_stereo_sample(sr, alpha, 1.0);
            }
            assert!(ev.layers[0].smooth_gain > 0.99);
            assert!(ev.layers[0].phase < 250.0);

            // Close the gate (`target_gain = 0.0`) and step 450 samples so `phase` crosses `512.0`
            // while `smooth_gain` has already decayed below `0.2`!
            ev.update_targets(p_closed);
            assert_eq!(ev.layers[0].target_gain, 0.0);
            let mut prev_abs = f32::MAX;
            let mut wrapped = false;
            let mut last_phase = ev.layers[0].phase;
            for _ in 0..450 {
                let (ol, _) = ev.next_stereo_sample(sr, alpha, 1.0);
                let cur_abs = ol.abs();
                if ev.layers[0].phase < last_phase {
                    wrapped = true;
                }
                last_phase = ev.layers[0].phase;
                assert!(
                    cur_abs <= prev_abs + 1e-6,
                    "R2-A3b-1: closed range_gates voice must decay monotonically across loop wrap (prev={prev_abs:.6}, cur={cur_abs:.6})"
                );
                assert_eq!(
                    ev.layers[0].target_gain, 0.0,
                    "R2-A3b-1: closed voice target_gain must remain 0.0 across wrap"
                );
                prev_abs = cur_abs;
            }
            assert!(wrapped, "R2-A3b-1 precondition: phase must cross loop_end during fade-out");
            assert!(prev_abs < 0.06, "R2-A3b-1: voice must continue decaying cleanly ({prev_abs:.6})");
        }

        // ------------------------------------------------------------------------
        // Part C (`R2-A3b-2`): Looping `MUIT` wrap during an active Parent #0 release tail
        // (`release_ms = 500`) alongside inactive Parent #1 (`pid=0, release_ms = 0, final = -80`)
        // and Parent #2 (`pid=1, release_ms = 0, final = -12`) MUST NOT drop out to `0.0` or
        // glitch pitch by `-12 st` on the wrap sample!
        // ------------------------------------------------------------------------
        {
            let mut pool = HashMap::new();
            pool.insert((0, 0), mk_pcm(64, 0.5));
            pool.insert((0, 1), mk_pcm(64, 0.5));
            let inst = FmodLayerInstrument {
                output_bus: FmodGuid::default(),
                samples: vec![
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "s0".into(),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    },
                    FmodSampleRef {
                        snd_index: 0,
                        sample_index: 1,
                        sample_name: "s1".into(),
                        weight: 1.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    },
                ],
                range_gates: vec![("rpms".into(), 1000.0, 5000.0)],
                is_playlist: true,
                looping: true,
                loop_count: -1,
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            };
            let bindings = vec![
                // Parent #0: releasing Volume AHDSR (`release_ms = 500`, keeps voice in release tail).
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: None,
                    property_id: 0,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 0,
                        unit: 1,
                        kind: FmodModulatorKind::Ahdsr {
                            initial_value: 0.0,
                            peak_value: 0.0,
                            sustain_value: 0.0,
                            final_value: -80.0,
                            attack_time_ms: 0.0,
                            hold_time_ms: 0.0,
                            decay_time_ms: 0.0,
                            release_time_ms: 500.0,
                            attack_shape: 0.0,
                            decay_shape: 0.0,
                            release_shape: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
                // Parent #1: non-releasing Volume AHDSR (`release_ms = 0`, `final = -80 dB`) -> `step_layer_mod` skips (`0 dB`) on gate close.
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: None,
                    property_id: 0,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 0,
                        unit: 1,
                        kind: FmodModulatorKind::Ahdsr {
                            initial_value: 0.0,
                            peak_value: 0.0,
                            sustain_value: 0.0,
                            final_value: -80.0,
                            attack_time_ms: 0.0,
                            hold_time_ms: 0.0,
                            decay_time_ms: 0.0,
                            release_time_ms: 0.0,
                            attack_shape: 0.0,
                            decay_shape: 0.0,
                            release_shape: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
                // Parent #2: non-releasing Pitch AHDSR (`pid=1`, `release_ms = 0`, `final = -12 st`) -> `step_layer_mod` skips (`0 st`) on gate close.
                FmodEventModulatorBinding {
                    instrument_index: Some(0),
                    sample_index: None,
                    property_id: 1,
                    map: None,
                    modulator: FmodModulator {
                        guid: FmodGuid::default(),
                        owner_guid: FmodGuid::default(),
                        property_id: 1,
                        unit: 0,
                        kind: FmodModulatorKind::Ahdsr {
                            initial_value: 0.0,
                            peak_value: 0.0,
                            sustain_value: 0.0,
                            final_value: -12.0,
                            attack_time_ms: 0.0,
                            hold_time_ms: 0.0,
                            decay_time_ms: 0.0,
                            release_time_ms: 0.0,
                            attack_shape: 0.0,
                            decay_shape: 0.0,
                            release_shape: 0.0,
                        },
                        param_curves: Vec::new(),
                    },
                },
            ];
            let graph = mk_graph(inst);
            let mut ev = FmodContinuousEvent::from_graph_with_extras(
                &graph,
                &bindings,
                &[],
                &[FmodPlaylistPlayMode::Sequential],
                &[],
                &pool,
                sr,
            )
            .expect("release wrap event");
            let p_open = FmodEvalParams {
                rpms: 2000.0,
                ..FmodEvalParams::default()
            };
            let p_closed = FmodEvalParams {
                rpms: 500.0,
                ..FmodEvalParams::default()
            };
            ev.update_targets(p_open);
            for _ in 0..32 {
                let _ = ev.next_stereo_sample(sr, 1.0, 1.0);
            }
            // Close gate -> Parent #0 enters 500 ms release, Parents #1 & #2 become inactive (`last_db = final_db`).
            ev.update_targets(p_closed);
            let mut prev_out = 0.0f32;
            let mut wrap_out = 0.0f32;
            let mut wrap_phase_step = 0.0f64;
            let mut saw_wrap = false;
            for _ in 0..80 {
                let prev_v = ev.layers[0].active_variant;
                let (ol, _) = ev.next_stereo_sample(sr, 1.0, 1.0);
                if ev.layers[0].active_variant != prev_v {
                    saw_wrap = true;
                    wrap_out = ol;
                    let ph0 = ev.layers[0].phase;
                    let _ = ev.next_stereo_sample(sr, 1.0, 1.0);
                    wrap_phase_step = ev.layers[0].phase - ph0;
                    break;
                }
                prev_out = ol;
            }
            assert!(saw_wrap, "R2-A3b-2 precondition: must wrap variant during Parent #0 release tail");
            assert!(
                wrap_out > 0.35 && (wrap_out - prev_out).abs() < 0.02,
                "R2-A3b-2: inactive release_ms=0 parent AHDSR must NOT cause 1-sample -80 dB mute dropout on wrap (prev={prev_out:.4}, wrap={wrap_out:.4})"
            );
            assert!(
                (wrap_phase_step - 1.0).abs() < 1e-2,
                "R2-A3b-2: inactive release_ms=0 pitch parent AHDSR must NOT glitch pitch on wrap (step={wrap_phase_step:.4})"
            );
            // Directly verify `step_post_wrap_child_mod` returns both smooth Parent #0 gain AND
            // unity `1.0` pitch (NOT `0.5x` from inactive Parent #2 `-12 st` `last_db`)!
            let (post_g, post_p) = ev.modulators.step_post_wrap_child_mod(0, 1, false, sr);
            assert!(
                post_g > 0.7 && (post_p - 1.0).abs() < 1e-4,
                "R2-A3b-2: step_post_wrap_child_mod must skip inactive release_ms=0 parent gain/pitch AHDSRs (g={post_g:.4}, p={post_p:.4})"
            );
        }
    }

    #[test]
    fn full_game_outer_r4_a3b_and_a1_consumer_invariants() {
        use crate::dsp::{BusDspChain, StereoBusDspChain, fmod_pan_2d_stereo_matrix};
        use rbr_formats::fmod_studio::{
            FmodBusEffect, FmodDspEffectKind, FmodEventGraph, FmodGuid, FmodLayerInstrument,
            FmodPlaylistPlayMode, FmodSampleRef,
        };
        let sr = 48_000.0f32;

        // 1. A3b-O4-1 (`fmod.dll!0x18007175d`/`0x180071943`): Limiter initializes & resets `env = 1.0`.
        let lim_fx = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 11,
            bypassed: false,
            kind: FmodDspEffectKind::Limiter {
                release_ms: 30.0,
                ceiling_db: -12.0,
                max_gain_db: 0.0,
                linked: true,
            },
            param_curves: Vec::new(),
        };
        let mut mono_lim = BusDspChain::from_effects_for_sr(std::slice::from_ref(&lim_fx), sr);
        let mut stereo_lim = StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&lim_fx), sr);
        let rc = 0.030_f64;
        let decay = rc / (rc + 1.0 / f64::from(sr));
        let expected_s0 = (0.05 * (10.0_f64.powf(-12.0 / 20.0) / decay).min(1.0)) as f32;
        let m0 = mono_lim.process(0.05, sr);
        let (sl0, sr0) = stereo_lim.process_stereo(0.05, 0.05, sr);
        assert!(
            (m0 - expected_s0).abs() < 1e-5
                && (sl0 - expected_s0).abs() < 1e-5
                && (sr0 - expected_s0).abs() < 1e-5,
            "A3b-O4-1: fresh Limiter must start at env=1.0 -> {expected_s0:.6}, got mono={m0:.6}, stereo=({sl0:.6},{sr0:.6})"
        );
        // Drain below ceiling then reset -> must return to env=1.0 again!
        for _ in 0..4096 {
            let _ = mono_lim.process(0.0, sr);
            let _ = stereo_lim.process_stereo(0.0, 0.0, sr);
        }
        mono_lim.reset();
        stereo_lim.reset();
        assert!(
            (mono_lim.process(0.05, sr) - expected_s0).abs() < 1e-5
                && (stereo_lim.process_stereo(0.05, 0.05, sr).0 - expected_s0).abs() < 1e-5,
            "A3b-O4-1: Limiter::reset() must restore env=1.0"
        );

        // 2. A3b-O4-2 (`fmodstudio.dll!0x1800f5dc0`): 1-entry looping MUIT plays uncropped [0..n-1]
        //    with zero ±8% trim and zero cosine crossfade (markers inside the old 8% margins MUST play).
        let mut marker_pcm = vec![0.25f32; 1024];
        marker_pcm[50] = 1.0;
        marker_pcm[51] = 1.0;
        marker_pcm[974] = -1.0;
        marker_pcm[975] = -1.0;
        let mut pool = HashMap::new();
        pool.insert(
            (0, 0),
            Arc::new(FmodPcmLoop::from_mono(48_000, marker_pcm).unwrap()),
        );
        let muit1 = FmodLayerInstrument {
            output_bus: FmodGuid::default(),
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "muit_one".into(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            range_gates: Vec::new(),
            is_playlist: true,
            looping: true,
            loop_count: -1,
            probability_pct: 100.0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: Vec::new(),
            gain_paths: Vec::new(),
            has_authored_routing: false,
            pitch_semitone_curves: Vec::new(),
        };
        let mut layer = FmodVoiceLayer::from_instrument(
            &muit1,
            FmodPlaylistPlayMode::Sequential,
            &[],
            &pool,
            &HashMap::new(),
            0,
        )
        .expect("1-entry looping MUIT");
        assert!(layer.is_playlist, "A3b-O4-2: 1-entry MUIT must preserve is_playlist=true");
        layer.target_gain = 1.0;
        layer.smooth_gain = 1.0;
        layer.target_pitch = 1.0;
        layer.smooth_pitch = 1.0;
        let mut saw_start = false;
        let mut saw_end = false;
        for _ in 0..1100 {
            let (s, _) = layer.next_stereo_sample_with_mods(sr, 1.0, 1.0, 1.0, 1.0, true, None);
            if s > 0.95 {
                saw_start = true;
            }
            if s < -0.95 {
                saw_end = true;
            }
        }
        assert!(
            saw_start && saw_end,
            "A3b-O4-2: 1-entry looping MUIT must play uncropped [0..n-1] beyond ±8% crop (saw_start={saw_start}, saw_end={saw_end})"
        );

        // 3. A3b-O4-4 + R1-A3b-1 + R1-A3b-2 (`fmod.dll!0x1800eaf61..0x1800eb6d2`, `0x1800f79d0`):
        //    Pan 2D Mode 0 (Mono), Mode 1 (Stereo), Mode 2 (Surround layout `pid 20` + `enabled_speakers`),
        //    mono `BusDspChain` support, `PRPS` automation, and initial `width_3d`!
        let m_mono = fmod_pan_2d_stereo_matrix(0, 0.0, 0.0, 360.0, 0.0, 0.0, 1, 60.0, 0.0, 0xFFF, 0.0, 0);
        assert_eq!(m_mono, [[0.5, 0.5], [0.5, 0.5]], "A3b-O4-4: Mode=0 must downmix 0.5*(L+R)");
        let pan_mono_fx = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 27,
            bypassed: false,
            kind: FmodDspEffectKind::Pan {
                mode: 0,
                stereo_position: 0.0,
                surround_direction: 0.0,
                surround_extent: 360.0,
                surround_rotation: 0.0,
                surround_lfe_level: 0.0,
                stereo_surround_mode: 1,
                stereo_separation: 60.0,
                stereo_axis: 0.0,
                enabled_speakers: 0xFFF,
                rolloff: 0,
                min_distance: 1.0,
                max_distance: 20.0,
                extent_mode: 0,
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 0.0,
                surround_speaker_mode: 0,
            },
            param_curves: Vec::new(),
        };
        let mut pan_chain = StereoBusDspChain::from_effects_for_sr(&[pan_mono_fx], sr);
        let (pl, pr) = pan_chain.process_stereo(1.0, 0.0, sr);
        assert!(
            (pl - 0.5).abs() < 1e-5 && (pr - 0.5).abs() < 1e-5,
            "A3b-O4-4: Mode=0 Pan at pan_blend=0.0 must NOT be skipped (got ({pl}, {pr}))"
        );
        // Mode 1 hard-right (+100) must mute L and boost R by SQRT_2:
        let m_st = fmod_pan_2d_stereo_matrix(1, 100.0, 0.0, 360.0, 0.0, 0.0, 1, 60.0, 0.0, 0xFFF, 0.0, 0);
        assert!(
            m_st[0][0].abs() < 1e-5 && (m_st[1][1] - std::f32::consts::SQRT_2).abs() < 1e-5,
            "A3b-O4-4: Mode=1 StereoPos=+100 must yield [[0,0],[0,sqrt(2)]], got {m_st:?}"
        );
        // `R2-A3b-1`: Shipped `BMW_M1_GrpB.bank` (`7.1 smode=7, mask=0xfff, ssm=0, dir=90, ext=360, rot=0, lfe=-12, blend=0`):
        // exact `fmod.dll` `0x1800f81d0` + `0x180057be0` (`BL/BR = 0.596`, NO L2 clamp) -> `[[1.48671, 0.24772], [0.24772, 1.48671]]`!
        let m_bmw = fmod_pan_2d_stereo_matrix(2, 0.0, 90.0, 360.0, 0.0, -12.0, 0, 60.0, 0.0, 0xFFF, 0.0, 7);
        assert!(
            (m_bmw[0][0] - 1.486_71).abs() < 1e-4
                && (m_bmw[0][1] - 0.247_72).abs() < 1e-4
                && (m_bmw[1][0] - 0.247_72).abs() < 1e-4
                && (m_bmw[1][1] - 1.486_71).abs() < 1e-4,
            "R2-A3b-1: BMW_M1_GrpB 7.1 Distributed must yield [[1.48671,0.24772],[0.24772,1.48671]], got {m_bmw:?}"
        );
        // `R2-A3b-2`: Asymmetric `7.1` mask `0xFDF` (disabling bit 5 `SR +90°`, keeping `BR +150°` bit 7):
        // exact `fmod.dll` -> `[[1.48671, 0.30451], [0.24772, 1.32203]]`!
        let m_71_fdf = fmod_pan_2d_stereo_matrix(2, 0.0, 90.0, 360.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFDF, 0.0, 7);
        assert!(
            (m_71_fdf[0][0] - 1.486_71).abs() < 1e-4
                && (m_71_fdf[0][1] - 0.304_51).abs() < 1e-4
                && (m_71_fdf[1][0] - 0.247_72).abs() < 1e-4
                && (m_71_fdf[1][1] - 1.322_03).abs() < 1e-4,
            "R2-A3b-2: 7.1 mask=0xFDF (SR ch5 off) must yield [[1.48671,0.30451],[0.24772,1.32203]], got {m_71_fdf:?}"
        );
        // `R1-A3b-1`: `306_maxi_B.bank` (`pid 20 = 4 (Quad)`, `mask = 0xfcb`, `ssm = 1`, `sep = 60`, `axis = 0`, `blend = 0`)
        // must pan `±30°` onto Quad `FL(-45°)/FR(+45°)` -> `[[0.96593, 0.25882], [0.25882, 0.96593]]`!
        let m_quad_306 = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 1, 60.0, 0.0, 0xFCB, 0.0, 4);
        assert!(
            (m_quad_306[0][0] - 0.965_925_8).abs() < 1e-4
                && (m_quad_306[0][1] - 0.258_819).abs() < 1e-4
                && (m_quad_306[1][0] - 0.258_819).abs() < 1e-4
                && (m_quad_306[1][1] - 0.965_925_8).abs() < 1e-4,
            "R1-A3b-1: 306_maxi_B Quad (mode=4, mask=0xfcb, ssm=1) must yield [[0.96593,0.25882],[0.25882,0.96593]], got {m_quad_306:?}"
        );
        // `R2-A3b-3`: (a) Virtual bridge + dead-zone edge snap on `Quad 0x003` (`FL=-45°, FR=+45°`, `270°` rear gap):
        // Discrete `axis=+90°, sep=0°` snaps cleanly to `FR` (`[0.0, 1.0]` on both columns)!
        let m_quad_dead = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 1, 0.0, 90.0, 0x003, 0.0, 4);
        assert!(
            m_quad_dead[0][0].abs() < 1e-5
                && (m_quad_dead[1][0] - 1.0).abs() < 1e-5
                && m_quad_dead[0][1].abs() < 1e-5
                && (m_quad_dead[1][1] - 1.0).abs() < 1e-5,
            "R2-A3b-3: Quad 0x003 at +90 deg dead zone must snap to pure FR [0, 1], got {m_quad_dead:?}"
        );
        // `R2-A3b-3` + `A3b-O5-7`: `shouldIProcess` (`fmod.dll!0x1800ea17a..0x1800ea256`) checks
        // `blend == 0`, ALL speakers of `smode` (including LFE bit 3), `ext == 360`, `rot == 0`, and
        // `lfe == 0.0`:
        // - `(0xFFF, ssm=0, dir=0, ext=360, rot=0, lfe=0.0)` -> bypasses to identity `[[1,0],[0,1]]`!
        // - `(0xFFF, ssm=0, dir=0, ext=360, rot=0, lfe=-12.0)` -> FAILS `lfe == 0` -> runs `0x1800f81d0` (`[[1.48671, 0.24772], ...]`)!
        // - `126p_Grp2.bank` `(0xFF7, ssm=1, sep=60, axis=0)` -> identity `[[1,0],[0,1]]` (via ±30° -> FL/FR)!
        // - `(0xFF7, ssm=0, dir=0, ext=360, rot=0, lfe=0.0)` -> FAILS LFE bit 3 bypass -> runs `0x1800f81d0` (`[[1.48671, 0.24772], ...]`)!
        let m_71_full_byp = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFFF, 0.0, 7);
        assert_eq!(
            m_71_full_byp,
            [[1.0, 0.0], [0.0, 1.0]],
            "A3b-O5-7: 7.1 (mask=0xfff, ssm=0, lfe=0, ext=360, rot=0) must bypass shouldIProcess to identity"
        );
        let m_126p_full = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, -12.0, 0, 60.0, 0.0, 0xFFF, 0.0, 7);
        assert!(
            (m_126p_full[0][0] - 1.486_71).abs() < 1e-4
                && (m_126p_full[0][1] - 0.247_72).abs() < 1e-4,
            "A3b-O5-7: 7.1 with lfe=-12 dB (!= 0.0) must NOT bypass shouldIProcess, got {m_126p_full:?}"
        );
        let m_126p_disc = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 1, 60.0, 0.0, 0xFF7, 0.0, 7);
        assert_eq!(
            m_126p_disc,
            [[1.0, 0.0], [0.0, 1.0]],
            "R2-A3b-3: 126p_Grp2 7.1 (mask=0xff7, ssm=1, sep=60, axis=0) must map +-30 deg directly to FL/FR identity"
        );
        let m_71_ff7_dist = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFF7, 0.0, 7);
        assert!(
            (m_71_ff7_dist[0][0] - 1.486_71).abs() < 1e-4
                && (m_71_ff7_dist[0][1] - 0.247_72).abs() < 1e-4,
            "R2-A3b-3: 7.1 (mask=0xff7 LFE off, ssm=0) must NOT bypass shouldIProcess, got {m_71_ff7_dist:?}"
        );
        // `R1-A3b-1`: `7.1` with `mask = 0xfcb` (C/SL/SR disabled) and `ssm = 0` must NOT bypass to identity!
        let m_71_fcb = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFCB, 0.0, 7);
        assert!(
            m_71_fcb[0][1].abs() > 0.05 && m_71_fcb[1][0].abs() > 0.05,
            "R1-A3b-1: 7.1 with C/SL/SR disabled (0xfcb) must NOT bypass to identity, got {m_71_fcb:?}"
        );
        // `R1-A3b-2` + `R2-A3b-4`: (a) Mono `BusDspChain` honors `Pan` distance rolloff AND restores baseline gain on `reset()`!
        let pan_3d_off = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 27,
            bypassed: false,
            kind: FmodDspEffectKind::Pan {
                mode: 2,
                stereo_position: 0.0,
                surround_direction: 0.0,
                surround_extent: 360.0,
                surround_rotation: 0.0,
                surround_lfe_level: 0.0,
                stereo_surround_mode: 1,
                stereo_separation: 60.0,
                stereo_axis: 0.0,
                enabled_speakers: 0xFFF,
                rolloff: 0,
                min_distance: 1.0,
                max_distance: 20.0,
                extent_mode: 2, // Off -> initial width_3d must be 0.0 BEFORE update_params!
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 1.0,
                surround_speaker_mode: 7,
            },
            param_curves: Vec::new(),
        };
        let mut mono_pan = crate::dsp::BusDspChain::from_effects_for_sr(std::slice::from_ref(&pan_3d_off), sr);
        mono_pan.update_params(&|p| if p == "distance" { 25.0 } else { 0.0 });
        assert_eq!(
            mono_pan.process(1.0, sr),
            0.0,
            "R1-A3b-2: mono BusDspChain Pan at distance=25 > max_distance=20 must attenuate to 0.0"
        );
        mono_pan.reset();
        // `A3b-O5-1`: 7.1 center point-source (`extent=0, az=0`) lands on Center speaker (`1.0`) ->
        // Stereo downmix `[FRAC_1_SQRT_2, FRAC_1_SQRT_2]` -> mono gain `FRAC_1_SQRT_2`.
        assert!(
            (mono_pan.process(1.0, sr) - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-5,
            "R2-A3b-4+A3b-O5-1: mono BusDspChain::reset() must restore Pan gain to d=0.0 baseline (FRAC_1_SQRT_2)"
        );
        // (b) `StereoBusDspChain` initializes `width_3d = 0.0` for `extent_mode == 2` BEFORE `update_params`!
        let mut st_pan_ext2 = StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&pan_3d_off), sr);
        let (sl0, sr0) = st_pan_ext2.process_stereo(1.0, -1.0, sr);
        assert!(
            sl0.abs() < 1e-5 && sr0.abs() < 1e-5,
            "R1-A3b-2: extent_mode=2 Pan must init width_3d=0.0 before update_params (got ({sl0}, {sr0}))"
        );
        // (c) `StereoBusDspChain` keeps initially-identity `Pan` when `PRPS` automates `stereo_position` (`pid 1001`)!
        let pan_prps = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 27,
            bypassed: false,
            kind: FmodDspEffectKind::Pan {
                mode: 1,
                stereo_position: 0.0, // static identity!
                surround_direction: 0.0,
                surround_extent: 360.0,
                surround_rotation: 0.0,
                surround_lfe_level: 0.0,
                stereo_surround_mode: 1,
                stereo_separation: 60.0,
                stereo_axis: 0.0,
                enabled_speakers: 0xFFF,
                rolloff: 0,
                min_distance: 1.0,
                max_distance: 20.0,
                extent_mode: 0,
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 0.0,
                surround_speaker_mode: 0,
            },
            param_curves: vec![(
                1001,
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "rpm".into(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 100.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            )],
        };
        let mut st_prps = StereoBusDspChain::from_effects_for_sr(&[pan_prps], sr);
        st_prps.update_params(|p| if p == "rpm" { 1.0 } else { 0.0 });
        let (pl_a, pr_a) = st_prps.process_stereo(1.0, 1.0, sr);
        assert!(
            pl_a.abs() < 1e-4 && (pr_a - std::f32::consts::SQRT_2).abs() < 1e-4,
            "R1-A3b-2: PRPS-automated Pan (pid=1001 -> +100) must not be pruned and must pan hard right, got ({pl_a}, {pr_a})"
        );

        // 4. A3b-O4-5 (`fmod.dll!0x1800f5b0d..0x1800f5c5c`): ConvolutionReverb with `ir: None`,
        //    `linked: true`, and `wet_db > -79.5` still mono-sums stereo `(L, R) -> (L+R)*FRAC_1_SQRT_2`.
        let conv_no_ir = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 32,
            bypassed: false,
            kind: FmodDspEffectKind::ConvolutionReverb {
                ir: None,
                ir_bytes_len: 0,
                wet_db: 0.0,
                dry_db: 0.0,
                linked: true,
                wet_db_curves: Vec::new(),
            },
            param_curves: Vec::new(),
        };
        let mut conv_chain = StereoBusDspChain::from_effects_for_sr(&[conv_no_ir], sr);
        let (cl, cr) = conv_chain.process_stereo(1.0, 0.0, sr);
        let k = std::f32::consts::FRAC_1_SQRT_2;
        assert!(
            (cl - k).abs() < 1e-5 && (cr - k).abs() < 1e-5,
            "A3b-O4-5: linked ir:None ConvolutionReverb with wet>-79.5 must mono-sum * FRAC_1_SQRT_2 ({k:.5}), got ({cl:.5}, {cr:.5})"
        );

        // 5. A1-O4-1 + R1-A3b-3 consumer (`fmodstudio.dll!0x1800f1ec0..0x1800f21f6`):
        //    weight == 0.0 variants are NEVER picked in Random/Shuffle (including > 64 entries),
        //    and all-zero playlists always return index 0!
        {
            let mk_v = |i: usize, w: f32| FmodPlaylistVariant {
                sample_idx: i,
                pcm: Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.1; 16]).unwrap()),
                weight: w,
                volume_db: 0.0,
                pitch_semitones: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                pitch_semitone_curves: Vec::new(),
            };
            // `R1-A3b-3`: Shuffle with 65 variants where ONLY index 64 has positive weight must ALWAYS pick 64!
            let mut v65: Vec<FmodPlaylistVariant> = (0..64).map(|i| mk_v(i, 0.0)).collect();
            v65.push(mk_v(64, 100.0));
            let (mut seq, mut shuf, mut last) = (0usize, 0u64, None);
            for draw in 0..4 {
                let idx = pick_playlist_variant(
                    FmodPlaylistPlayMode::Shuffle,
                    &v65,
                    &mut seq,
                    &mut shuf,
                    &mut last,
                    (draw as f32) * 0.25,
                );
                assert_eq!(
                    idx, 64,
                    "R1-A3b-3: Shuffle n=65 with single positive weight at 64 must pick 64 on draw {draw}, got {idx}"
                );
            }
            // `R1-A3b-3`: Shuffle with n=4 and all weights == 0.0 must ALWAYS return 0 (`fmodstudio.dll!0x1800f1f43`)!
            let v0: Vec<FmodPlaylistVariant> = (0..4).map(|i| mk_v(i, 0.0)).collect();
            let (mut seq0, mut shuf0, mut last0) = (0usize, 0u64, None);
            for draw in 0..6 {
                let idx = pick_playlist_variant(
                    FmodPlaylistPlayMode::Shuffle,
                    &v0,
                    &mut seq0,
                    &mut shuf0,
                    &mut last0,
                    (draw as f32) * 0.15,
                );
                assert_eq!(
                    idx, 0,
                    "R1-A3b-3: Shuffle all-zero playlist must always return 0 on draw {draw}, got {idx}"
                );
            }
        }
        let mut pool2 = HashMap::new();
        pool2.insert((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.11; 64]).unwrap()));
        pool2.insert((0, 1), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.77; 64]).unwrap()));
        let w0_inst = FmodLayerInstrument {
            output_bus: FmodGuid::default(),
            samples: vec![
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "zero_wt".into(),
                    weight: 0.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                },
                FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "pos_wt".into(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                },
            ],
            range_gates: Vec::new(),
            is_playlist: true,
            looping: false,
            loop_count: 1,
            probability_pct: 100.0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: Vec::new(),
            gain_paths: Vec::new(),
            has_authored_routing: false,
            pitch_semitone_curves: Vec::new(),
        };
        for play_mode in [FmodPlaylistPlayMode::Random, FmodPlaylistPlayMode::Shuffle] {
            let mut l = FmodVoiceLayer::from_instrument(
                &w0_inst,
                play_mode,
                &[],
                &pool2,
                &HashMap::new(),
                0,
            )
            .expect("zero-weight continuous");
            assert_eq!(
                l.active_variant, 1,
                "A1-O4-1: continuous {play_mode:?} must never pick weight=0 variant at init"
            );
            for _ in 0..32 {
                let picked = l.pick_weighted_variant();
                assert_eq!(
                    picked, 1,
                    "A1-O4-1: continuous {play_mode:?} must never pick weight=0 variant"
                );
            }
        }
        let d_graph = FmodEventGraph {
            guid: FmodGuid([0xA1; 16]),
            path: "event:/a1_o4_1_zero_weight".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![w0_inst],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        for play_mode in [FmodPlaylistPlayMode::Random, FmodPlaylistPlayMode::Shuffle] {
            let mut drt = FmodDiscreteRuntime::from_graph_with_extras(
                &d_graph,
                &[],
                &[],
                &[play_mode],
                &[],
                &pool2,
                sr,
            )
            .expect("zero-weight discrete");
            for _ in 0..32 {
                assert!(drt.trigger(&FmodEvalParams::default(), 0.0, 1.0));
                let (s, _) = drt.next_stereo_sample(sr, 1.0);
                assert!(
                    (s - 0.77).abs() < 1e-3,
                    "A1-O4-1: discrete {play_mode:?} at draw=0.0 must pick weight=100 sample (0.77), got {s:.4}"
                );
                drt.reset();
            }
        }
    }

    #[test]
    fn full_game_outer_r5_a3b_2_3_8_modulator_map_taper_lfo_lifecycle_and_start_offset() {
        use rbr_formats::fmod_studio::{
            FmodEventGraph, FmodEventModulatorBinding, FmodGuid, FmodLayerInstrument, FmodMap,
            FmodModulator, FmodModulatorKind, FmodSampleRef,
        };
        let sr = 48_000.0f32;
        // Exact shipped `Opel_Ascona_400.bank` Volume `MAP` fader taper (`A3b-O5-2`).
        let ascona_map = FmodMap {
            points: vec![
                (-42.0, -80.0),
                (-39.0, -60.0),
                (-36.0, -50.0),
                (-32.0, -40.0),
                (-27.0, -30.0),
                (-20.0, -20.0),
                (-10.0, -10.0),
                (0.0, 0.0),
                (10.0, 10.0),
            ],
        };

        // 1. A3b-O5-2 (AHDSR): `initial=-80.0, peak=0.0, attack=1600ms, shape=0.0` at `t=800ms` (u=0.5):
        //    fader = (-42 + 0) * 0.5 = -21.0 -> MAP(-21.0) = -21.42857 dB (NOT raw linear -40.0 dB!).
        let ahdsr_b = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: Some(ascona_map.clone()),
            modulator: FmodModulator {
                guid: FmodGuid([0xA1; 16]),
                owner_guid: FmodGuid([0xA0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: -80.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 1600.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let rt_a = EventModulatorRuntime::from_bindings(&[ahdsr_b], &[]);
        let db_half = rt_a.ahdsrs[0].eval_db(0.800);
        let exp_half = -20.0 + (-30.0 - (-20.0)) * (1.0 / 7.0); // -21.42857 dB
        assert!(
            (db_half - exp_half).abs() < 1e-3,
            "A3b-O5-2: AHDSR with Ascona Volume MAP at u=0.5 must eval to {exp_half:.4} dB (got {db_half:.4} dB)"
        );
        assert!(
            rt_a.ahdsrs[0].eval_db(0.0) <= -999.0,
            "A3b-O5-2: AHDSR at -80 dB floor must clamp to silence (-1000 dB)"
        );

        // 2. A3b-O5-2 (Volume LFO): `depth=80.0, dir=-100.0, phase=0° (wave=0)` ->
        //    `depth_fader = -MAP_inv(-80.0) = 42.0`, `fader = (0 - 1) * 42 * 0.5 = -21.0` -> `-21.42857 dB`!
        let lfo_b = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: Some(ascona_map.clone()),
            modulator: FmodModulator {
                guid: FmodGuid([0xA2; 16]),
                owner_guid: FmodGuid([0xA0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 10.0,
                    depth: 80.0,
                    phase_deg: 0.0,
                    direction: -100.0,
                },
                param_curves: Vec::new(),
            },
        };
        let rt_l = EventModulatorRuntime::from_bindings(&[lfo_b], &[]);
        let lfo_mid = rt_l.lfos[0].sample_value();
        assert!(
            (lfo_mid - exp_half).abs() < 1e-3,
            "A3b-O5-2: Volume LFO with MAP at wave=0, dir=-100, depth=80 must yield {exp_half:.4} dB, got {lfo_mid:.4} dB"
        );

        // 3. A3b-O5-2 (Volume Randomizer): `unit=1, amount=80.0, MAP`: draws strictly in `[-80, 0.0] dB`,
        //    with `u = 0.5` mapping to `MAP(-21.0) = -21.42857 dB` (NEVER positive `+40 dB`!).
        let rand_vol_b = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: Some(ascona_map),
            modulator: FmodModulator {
                guid: FmodGuid([0xA3; 16]),
                owner_guid: FmodGuid([0xA0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Randomizer { amount: 80.0 },
                param_curves: Vec::new(),
            },
        };
        let rt_r = EventModulatorRuntime::from_bindings(&[rand_vol_b], &[]);
        let rv_half = rt_r.randomizers[0].draw_value(0.5);
        let rv_hi = rt_r.randomizers[0].draw_value(0.9999);
        assert!(
            (rv_half - exp_half).abs() < 1e-3 && rv_hi <= 1e-4,
            "A3b-O5-2: Volume Randomizer with MAP must draw in [-80, 0] with u=0.5->{exp_half:.4} (got {rv_half:.4}, hi={rv_hi:.4})"
        );

        // 4. A3b-O5-8 (`StartOffset` Randomizer `unit=0, pid=11`): symmetric `[-0.5*amt, +0.5*amt]`!
        let rand_so_b = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 11,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xA4; 16]),
                owner_guid: FmodGuid([0xA0; 16]),
                property_id: 11,
                unit: 0,
                kind: FmodModulatorKind::Randomizer { amount: 40.0 },
                param_curves: Vec::new(),
            },
        };
        let rt_so = EventModulatorRuntime::from_bindings(&[rand_so_b], &[]);
        assert!(
            (rt_so.randomizers[0].draw_value(0.0) - (-20.0)).abs() < 1e-4
                && (rt_so.randomizers[0].draw_value(1.0) - 20.0).abs() < 1e-4,
            "A3b-O5-8: StartOffset Randomizer must span [-0.5*amt, +0.5*amt] = [-20, +20]"
        );

        // 5. A3b-O5-3 (LFO phase lifecycle):
        //    (a) Instrument-scoped LFO does NOT advance during `step_continuous` or while gated closed,
        //        and resets to `initial_phase` (`-90° = 0.75`) on `reset_layer_ahdsrs` & `reset_variant_child_ahdsrs`!
        let wait_lfo = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: Some(0),
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xA5; 16]),
                owner_guid: FmodGuid([0xA0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 10.0,
                    depth: 12.0,
                    phase_deg: -90.0,
                    direction: -100.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut rt_life = EventModulatorRuntime::from_bindings(std::slice::from_ref(&wait_lfo), &[]);
        for _ in 0..1000 {
            let _ = rt_life.step_continuous(sr);
            let _ = rt_life.step_layer_mod(0, 0, false, sr);
        }
        assert!(
            (rt_life.lfos[0].phase - 0.75).abs() < 1e-5,
            "A3b-O5-3: instrument-scoped LFO must NOT advance in step_continuous or when gate closed (phase={})",
            rt_life.lfos[0].phase
        );
        // Step open -> phase advances; reset_variant_child_ahdsrs -> restores 0.75!
        for _ in 0..1200 {
            let _ = rt_life.step_layer_mod(0, 0, true, sr);
        }
        assert!(
            (rt_life.lfos[0].phase - 0.75).abs() > 0.1,
            "A3b-O5-3: instrument-scoped LFO must advance while gate open (phase={})",
            rt_life.lfos[0].phase
        );
        rt_life.reset_variant_child_ahdsrs(0, 0);
        assert!(
            (rt_life.lfos[0].phase - 0.75).abs() < 1e-5,
            "A3b-O5-3: reset_variant_child_ahdsrs must reset child LFO to initial_phase 0.75"
        );
        //    (b) Discrete voices run independent per-voice LFO phases starting at `initial_phase = 0.75`!
        let mut pool = HashMap::new();
        pool.insert((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 4800]).unwrap()));
        let ev_d = FmodEventGraph {
            guid: FmodGuid([0xA6; 16]),
            path: "event:/a3b_o5_3_disc".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "s0".into(),
                    weight: 1.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: false,
                loop_count: 0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        let mut drt = FmodDiscreteRuntime::from_graph_with_extras(
            &ev_d,
            &[wait_lfo],
            &[],
            &[],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        let p = FmodEvalParams::default();
        assert!(drt.trigger(&p, 0.0, 1.0));
        for _ in 0..1200 {
            let _ = drt.next_stereo_sample(sr, 1.0);
        }
        assert!(drt.trigger(&p, 0.0, 1.0));
        let ph0 = drt.active_voices[0].unwrap().lfo_phases[0];
        let ph1 = drt.active_voices[1].unwrap().lfo_phases[0];
        assert!(
            (ph1 - 0.75).abs() < 1e-5 && (ph0 - ph1).abs() > 0.2,
            "A3b-O5-3: discrete voices must hold independent per-voice LFO phases (v0={ph0:.4}, v1={ph1:.4})"
        );

        // 6. `R1-A3b-1`: (a) Unmapped (`map: None`) `unit == 1` AHDSR / LFO / Volume Randomizer
        //    hitting `-80.0 dB` MUST return `-1000.0` silence sentinel;
        //    (b) Randomizer accumulators preserve `-1000.0` so `+6 dB` trim/co-modulator stays silent!
        let unmapped_rand = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xB1; 16]),
                owner_guid: FmodGuid([0xB0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Randomizer { amount: 80.0 },
                param_curves: Vec::new(),
            },
        };
        let unmapped_ahdsr = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xB2; 16]),
                owner_guid: FmodGuid([0xB0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: -80.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 100.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let unmapped_lfo = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xB3; 16]),
                owner_guid: FmodGuid([0xB0; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Lfo {
                    shape: 0,
                    rate_hz: 1.0,
                    depth: 80.0,
                    phase_deg: -90.0, // sin = -1, direction = -100 -> -80 dB
                    direction: -100.0,
                },
                param_curves: Vec::new(),
            },
        };
        let rt_unmapped =
            EventModulatorRuntime::from_bindings(&[unmapped_rand, unmapped_ahdsr, unmapped_lfo], &[]);
        assert_eq!(
            rt_unmapped.randomizers[0].draw_value(0.0),
            -1000.0,
            "R1-A3b-1: unmapped unit==1 Randomizer at -80 dB must emit -1000.0 sentinel"
        );
        assert_eq!(
            rt_unmapped.ahdsrs[0].eval_db(0.0),
            -1000.0,
            "R1-A3b-1: unmapped unit==1 AHDSR at -80 dB must emit -1000.0 sentinel"
        );
        assert_eq!(
            rt_unmapped.lfos[0].sample_value(),
            -1000.0,
            "R1-A3b-1: unmapped unit==1 LFO at -80 dB must emit -1000.0 sentinel"
        );
        assert_eq!(
            clamp_mod_vol_db(-1000.0),
            -1000.0,
            "R1-A3b-1: clamp_mod_vol_db must preserve -1000.0 silence sentinel"
        );
        assert_eq!(
            clamp_mod_vol_db(-80.0),
            -80.0,
            "R2-A3b-1: non-sentinel summed -80 dB (-40 + -40) must NOT promote to -1000.0"
        );
        // `R2-A3b-1`: Direct `FmodVoiceLayer::recompute_variant_targets` test with `base_volume_db = +6.0`:
        // - Two non-silent randomizers (`-40.0 + -40.0 = -80.0`) -> `common_db = -74.0 dB` (audible `~1.995e-4`)!
        // - Single silent randomizer (`-1000.0`) -> `common_db = -994.0 dB` (`0.0` silent)!
        let mut inst_vl = ev_d.instruments[0].clone();
        inst_vl.base_volume_db = 6.0;
        let mut vl = FmodVoiceLayer::from_instrument(
            &inst_vl,
            FmodPlaylistPlayMode::Shuffle,
            &[],
            &pool,
            &HashMap::new(),
            0,
        )
        .expect("voice layer");
        vl.mod_parent_rand_vol_db = -40.0;
        vl.mod_rand_vol_db = clamp_mod_vol_db(-40.0 + -40.0);
        let p_vl = FmodEvalParams::default();
        vl.recompute_variant_targets(&p_vl, true);
        let expected_minus74 = db_to_linear(-74.0);
        assert!(
            (vl.target_gain - expected_minus74).abs() < 1e-6,
            "R2-A3b-1: base +6 dB + (-40 + -40) non-silent randomizers must stay audible at -74 dB ({expected_minus74:.6}, got {:.6})",
            vl.target_gain
        );
        vl.mod_rand_vol_db = clamp_mod_vol_db(-1000.0);
        vl.recompute_variant_targets(&p_vl, true);
        assert_eq!(
            vl.target_gain, 0.0,
            "R2-A3b-1: base +6 dB + single -80 dB silent randomizer (-1000.0) must remain 0.0 silent"
        );
        // Verify positive +6 dB co-modulator / base_volume cannot resurrect `-1000.0` Randomizer draw!
        let mut rt_sil = EventModulatorRuntime::from_bindings(&[], &[]);
        rt_sil.cont_rand_vol_db = clamp_mod_vol_db(-1000.0);
        rt_sil.ahdsrs.push(CompiledAhdsrMod {
            instrument_index: None,
            sample_index: None,
            property_id: 0,
            initial_db: 6.0,
            peak_db: 6.0,
            sustain_db: 6.0,
            final_db: 6.0,
            vol_map: None,
            vol_map_zero: 0.0,
            is_unit_db: true,
            base_attack_s: 0.0,
            attack_s: 0.0,
            hold_s: 0.0,
            decay_s: 0.0,
            release_s: 0.0,
            attack_k: 0.0,
            attack_inv: 0.0,
            decay_k: 0.0,
            decay_inv: 0.0,
            release_k: 0.0,
            release_inv: 0.0,
            attack_curves: Vec::new(),
            elapsed_s: 0.0,
            was_active: true,
            releasing: false,
            finished_release: false,
            release_elapsed_s: 0.0,
            release_start_db: 6.0,
            last_db: 6.0,
            last_step_db: None,
        });
        let (sil_gain, _, _) = rt_sil.step_continuous(sr);
        assert_eq!(
            sil_gain, 0.0,
            "R1-A3b-1: -80 dB Randomizer silence sentinel must remain 0.0 even with +6 dB AHDSR"
        );

        // 7. `R1-A3b-2`: (a) `EventModulatorRuntime::reset()` restores `live_rate_hz = base_rate_hz`;
        //    (b) Discrete event with >8 total LFOs packs matched voice LFOs into per-voice slots so
        //        an LFO at global index >= 8 integrates statefully without jumping when `live_rate_hz` changes!
        let mut rt_rst = EventModulatorRuntime::from_bindings(&[], &[]);
        for inst_i in 0..9usize {
            rt_rst.lfos.push(CompiledLfoMod {
                instrument_index: Some(inst_i),
                sample_index: Some(0),
                property_id: 0,
                shape: 0,
                base_rate_hz: 2.0,
                live_rate_hz: 20.0, // mutated by rate_curves before reset!
                depth: 6.0,
                direction: 0.0,
                vol_map: None,
                vol_map_zero: 0.0,
                is_unit_db: true,
                initial_phase: 0.25,
                phase: 0.9,
                last_step_val: Some(-1.0),
                rate_curves: Vec::new(),
            });
        }
        rt_rst.reset();
        assert!(
            (rt_rst.lfos[8].live_rate_hz - 2.0).abs() < 1e-6,
            "R1-A3b-2: reset() must restore live_rate_hz = base_rate_hz (got {})",
            rt_rst.lfos[8].live_rate_hz
        );
        // Discrete voice for instrument 8 (global LFO idx = 8 >= MAX_DISCRETE_VOICE_LFOS = 8):
        let mut v_phases = rt_rst.initial_discrete_lfo_phases(8, 0);
        assert!(
            (v_phases[0] - 0.25).abs() < 1e-6,
            "R1-A3b-2: packed per-voice slot 0 for inst 8 must initialize to 0.25 (got {})",
            v_phases[0]
        );
        // Step 0.1 s at 2 Hz -> phase = 0.25 + 0.2 = 0.45; then jump `live_rate_hz` to 20 Hz and
        // step 1 sample -> stateful slot advances smoothly (~0.4504), NOT jumping to `0.25 + 0.1*20 = 0.25`!
        let n_step = (sr * 0.1) as usize;
        for s in 0..n_step {
            let _ = rt_rst.eval_and_step_discrete_mod_gain_pitch(
                8,
                0,
                s as f32 / sr,
                &mut v_phases,
                sr,
            );
        }
        let ph_before = v_phases[0];
        rt_rst.lfos[8].live_rate_hz = 20.0;
        let _ = rt_rst.eval_and_step_discrete_mod_gain_pitch(8, 0, 0.1, &mut v_phases, sr);
        assert!(
            (v_phases[0] - (ph_before + 20.0 / sr)).abs() < 1e-4,
            "R1-A3b-2: >8 LFO discrete voice must integrate smoothly in packed slot 0 (before={ph_before:.5}, after={:.5})",
            v_phases[0]
        );
    }

    #[test]
    fn a3b_o6_1_and_2_finite_loop_count_repeats_and_3d_pan_azimuth_spatialization() {
        use rbr_formats::fmod_studio::FmodSampleRef;
        let sr = 48_000.0f32;
        let pcm = Arc::new(FmodPcmLoop {
            sample_rate: sr,
            samples: vec![0.5f32; 16],
            stereo: None,
            loop_start: 0.0,
            loop_end: 16.0,
            fade_len: 0.0,
            has_explicit_loop_points: false,
        });
        let mut pool = HashMap::new();
        pool.insert((0, 0), Arc::clone(&pcm));

        // 1. `A3b-O6-1`: `loop_count = 2` is repeat count after Play #1 -> exact 3 plays (48 samples),
        //    exhausting strictly after Play #3 (not after Play #2 = 32 samples).
        let ev_loop2 = FmodEventGraph {
            guid: FmodGuid::default(),
            path: "event:/engine_ext".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "loop2".into(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: true,
                range_gates: Vec::new(),
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: true,
                loop_count: 2,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };
        let mut cont = FmodContinuousEvent::from_graph(&ev_loop2, &pool, sr).unwrap();
        cont.update_targets_with_dt(FmodEvalParams::default(), 0.0);
        let mut non_zero_samples = 0usize;
        for _ in 0..80 {
            let (l, _) = cont.next_stereo_sample(sr, 1.0, 1.0);
            if l.abs() > 1e-4 {
                non_zero_samples += 1;
            }
        }
        assert_eq!(
            non_zero_samples, 48,
            "A3b-O6-1: loop_count=2 over 16-sample clip must play 3 times (48 samples), got {non_zero_samples}"
        );

        // 2. `A3b-O6-2`: `FmodEvalParams::azimuth_deg` drives `BEFB 27` 3D `Pan` (`mode == 2`),
        //    steering hard right at `+90°` and hard left at `-90°` (previously stuck centered at 0°).
        let pan_3d = FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 27,
            bypassed: false,
            kind: rbr_formats::fmod_studio::FmodDspEffectKind::Pan {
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
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 1.0,
                surround_speaker_mode: 3,
            },
            param_curves: Vec::new(),
        };
        let mut ev_pan = ev_loop2;
        ev_pan.instruments[0].loop_count = -1;
        ev_pan.master_post_effects.push(pan_3d);
        let mut ev_rt = FmodContinuousEvent::from_graph(&ev_pan, &pool, sr).unwrap();
        assert!(ev_rt.has_active_3d_pan());
        let p_right = FmodEvalParams {
            distance_m: 10.0,
            azimuth_deg: 90.0,
            ..Default::default()
        };
        ev_rt.update_targets_with_dt(p_right, 0.01);
        let (mut rl, mut rr) = (0.0f32, 0.0f32);
        for _ in 0..64 {
            (rl, rr) = ev_rt.next_stereo_sample(sr, 1.0, 1.0);
        }
        assert!(
            rr.abs() > 0.2 && rl.abs() < 1e-4,
            "A3b-O6-2: azimuth_deg=+90 must pan hard right through 3D Pan DSP (L={rl:.5}, R={rr:.5})"
        );
        let p_left = FmodEvalParams {
            distance_m: 10.0,
            azimuth_deg: -90.0,
            ..Default::default()
        };
        ev_rt.update_targets_with_dt(p_left, 0.01);
        let (mut ll, mut lr) = (0.0f32, 0.0f32);
        for _ in 0..64 {
            (ll, lr) = ev_rt.next_stereo_sample(sr, 1.0, 1.0);
        }
        assert!(
            ll.abs() > 0.2 && lr.abs() < 1e-4,
            "A3b-O6-2: azimuth_deg=-90 must pan hard left through 3D Pan DSP (L={ll:.5}, R={lr:.5})"
        );

        // 3. `R1-A3b-1`: `FmodDiscreteRuntime::update_listener_bus_gains_with_dt` must propagate
        //    live `azimuth_deg` onto active discrete voices/buses (moving car passing TV cam) and
        //    `FmodBankSynth::sync_listener_from_params` must populate `last_eval.azimuth_deg`.
        let mut drt = FmodDiscreteRuntime::from_graph(&ev_pan, &pool, sr).unwrap();
        let trig_center = FmodEvalParams {
            distance_m: 10.0,
            azimuth_deg: 0.0,
            ..Default::default()
        };
        assert!(drt.trigger(&trig_center, 0.0, 1.0));
        let (mut cl, mut cr) = (0.0f32, 0.0f32);
        for _ in 0..4 {
            (cl, cr) = drt.next_stereo_sample(sr, 1.0);
        }
        assert!(
            cl.abs() > 0.1 && (cl - cr).abs() < 1e-4,
            "R1-A3b-1 setup: centered trigger must start balanced (L={cl:.5}, R={cr:.5})"
        );
        drt.update_listener_bus_gains_with_dt(&p_right, 0.01);
        let (mut sl, mut sr_out) = (0.0f32, 0.0f32);
        for _ in 0..4 {
            (sl, sr_out) = drt.next_stereo_sample(sr, 1.0);
        }
        assert!(
            sr_out.abs() > 0.1 && sl.abs() < 1e-4,
            "R1-A3b-1: live azimuth_deg=+90 update must pan active discrete cue hard right (L={sl:.5}, R={sr_out:.5})"
        );

        // 4. `R1-A3b-4`: `has_active_3d_pan` reflects evaluated `(mode == 2 && pan_blend > 0.0)`
        //    rather than static `!curves.is_empty()`.
        let mut pan_curve_eff = ev_pan.master_post_effects[0].clone();
        if let rbr_formats::fmod_studio::FmodDspEffectKind::Pan {
            ref mut mode,
            ref mut pan_blend,
            ..
        } = pan_curve_eff.kind
        {
            *mode = 0;
            *pan_blend = 0.0;
        }
        pan_curve_eff.param_curves.push((
            1000, // mode
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "rpm".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 1000.0, y: 2.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ));
        pan_curve_eff.param_curves.push((
            1017, // pan_blend
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "rpm".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 1000.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ));
        let mut chain = crate::dsp::StereoBusDspChain::from_effects_for_sr(&[pan_curve_eff.clone()], sr);
        assert!(!chain.has_active_3d_pan(), "R1-A3b-4: mode=0/blend=0 with curves must NOT report active 3D pan");
        assert!(chain.has_mono_output_pan(), "R1-A3b-2: mode=0 panner must report mono output pan");
        chain.update_params(|name| if name == "rpm" { 1000.0 } else { 0.0 });
        assert!(chain.has_active_3d_pan(), "R1-A3b-4: automated mode->2 + blend->1 must report active 3D pan");
        assert!(!chain.has_mono_output_pan());
        // `R2-A3b-1`: `StereoBusDspChain::reset()` restores baseline `cur_mode = 0` / `active_3d_pan = false`.
        chain.reset();
        assert!(!chain.has_active_3d_pan(), "R2-A3b-1: StereoBusDspChain::reset() must restore active_3d_pan=false");
        assert!(chain.has_mono_output_pan(), "R2-A3b-1: StereoBusDspChain::reset() must restore cur_mode=0");
        chain.update_params(|name| if name == "rpm" { 1000.0 } else { 0.0 });
        assert!(chain.has_active_3d_pan());
        chain.update_params(|_| 0.0);
        assert!(!chain.has_active_3d_pan(), "R1-A3b-4: returning mode->0 + blend->0 must deactivate 3D pan");
        // `R2-A3b-1`: verify mono `BusDspChain::has_active_3d_pan()` dynamic update + reset too.
        let mut mono_chain = crate::dsp::BusDspChain::from_effects_for_sr(&[pan_curve_eff], sr);
        assert!(!mono_chain.has_active_3d_pan());
        mono_chain.update_params(&|name: &str| if name == "rpm" { 1000.0 } else { 0.0 });
        assert!(mono_chain.has_active_3d_pan());
        mono_chain.reset();
        assert!(!mono_chain.has_active_3d_pan());

        // 5. `R1-A3b-2` + `R2-A3b-1` + `R1-A3b-1` + `R1-A3b-3` on `BMW_M1_GrpB.bank` whose
        //    `event:/wheel` has `has_active_3d_pan() == false` and `has_mono_output_pan() == true`
        //    (genuinely discriminating `|| ev.has_mono_output_pan()` at `next_stereo_sample`).
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let bank_m1 = root.join("AudioFMOD/BMW_M1_GrpB.bank");
        if bank_m1.is_file() {
            let resolved_m1 = rbr_formats::fmod_studio::ResolvedFmodBank {
                bank_name: "BMW_M1_GrpB".to_string(),
                bank_path: bank_m1,
                strings_path: Some(root.join("AudioFMOD/BMW_M1_GrpB.strings.bank")),
                master_volume: 1.0,
            };
            let (mut sm1, _, _) = FmodBankSynth::load(&root, &resolved_m1).expect("load BMW_M1_GrpB.bank");
            assert!(
                sm1.wheels.iter().flatten().all(|w| !w.has_active_3d_pan() && w.has_mono_output_pan()),
                "R2-A3b-1: BMW_M1_GrpB.bank event:/wheel has NO 3D Pan and MUST rely on has_mono_output_pan()"
            );
            let p_sync = AudioVehicleParams {
                source_pan: 1.0,
                camera_distance_m: 12.0,
                ..AudioVehicleParams::default()
            };
            sm1.sync_listener_from_params(&p_sync);
            assert!(
                (sm1.last_eval.azimuth_deg - 90.0).abs() < 1e-3,
                "R1-A3b-1: sync_listener_from_params must set azimuth_deg=+90, got {}",
                sm1.last_eval.azimuth_deg
            );
            let p_wheel = AudioVehicleParams {
                engine_rpm: 0.0,
                engine_running: false,
                starter_active: false,
                brake: 1.0,
                speed_mps: 28.0,
                camera_distance_m: 3.0,
                has_per_wheel_state: true,
                wheel_speeds_kmh: [100.0, 0.0, 0.0, 0.0],
                wheel_pans: [-1.0, 1.0, -1.0, 1.0],
                interior_view: false,
                ..AudioVehicleParams::default()
            };
            let mut sum_l = 0.0f64;
            let mut sum_r = 0.0f64;
            for i in 0..9600 {
                let (l, r) = sm1.next_stereo_sample(&p_wheel, sr, 1.0);
                if i >= 4800 {
                    sum_l += f64::from(l * l);
                    sum_r += f64::from(r * r);
                }
            }
            let rms_l = (sum_l / 4800.0).sqrt();
            let rms_r = (sum_r / 4800.0).sqrt();
            assert!(
                rms_l > 1e-4 && (rms_l - rms_r).abs() <= rms_l * 1e-4,
                "R2-A3b-1: BMW_M1_GrpB mode=0-only event:/wheel must stay mono without wheel_pans override (L={rms_l:.5}, R={rms_r:.5})"
            );
        }
        // `R1-A3b-3`: `apply_fallback_pan` must not snap to center on sample 0 of exterior->interior flip.
        let mut ev_no_pan = ev_pan.clone();
        ev_no_pan.master_post_effects.clear();
        let mut s_fb = FmodBankSynth::from_engine_event(
            "test_fb".to_string(),
            FmodContinuousEvent::from_graph(&ev_no_pan, &pool, sr).unwrap(),
        );
        s_fb.engine_int = None;
        s_fb.turbo = FmodContinuousEvent::from_graph(&ev_no_pan, &pool, sr);
        let p_ext = AudioVehicleParams {
            engine_running: true,
            interior_view: false,
            source_pan: 0.9,
            ..AudioVehicleParams::default()
        };
        let mut p_int_cut = p_ext;
        p_int_cut.interior_view = true;
        let mut s_fb_cut = s_fb.clone();
        let mut last_ext = (0.0f32, 0.0f32);
        let mut last_cut = (0.0f32, 0.0f32);
        for _ in 0..64 {
            last_ext = s_fb.next_stereo_sample(&p_ext, sr, 1.0);
            last_cut = s_fb_cut.next_stereo_sample(&p_int_cut, sr, 1.0);
        }
        assert!(
            last_ext.1.abs() > last_ext.0.abs() * 2.0
                && (last_cut.0 - last_ext.0).abs() < 1e-5
                && (last_cut.1 - last_ext.1).abs() < 1e-5,
            "R1-A3b-3: fallback pan must follow smoothed source_pan rather than snapping on interior_view flip: ext={last_ext:?}, cut={last_cut:?}"
        );
        // `R1-A3b-2`: wheel fallback pan (no 3D pan and no mono output pan) must preserve unity
        // center gain (`SQRT_2`) at `pan == 0.0` (not `-3.01 dB`).
        let mut s_wfb = FmodBankSynth::from_engine_event(
            "test_wfb".to_string(),
            FmodContinuousEvent::from_graph(&ev_no_pan, &pool, sr).unwrap(),
        );
        s_wfb.engine_int = None;
        s_wfb.wheels[0] = FmodContinuousEvent::from_graph(&ev_no_pan, &pool, sr);
        let p_w0 = AudioVehicleParams {
            wheel_pans: [0.0; 4],
            ..AudioVehicleParams::default()
        };
        let mut w_sample = (0.0f32, 0.0f32);
        for _ in 0..64 {
            w_sample = s_wfb.next_stereo_sample(&p_w0, sr, 1.0);
        }
        let mut ev_ref = FmodContinuousEvent::from_graph(&ev_no_pan, &pool, sr).unwrap();
        ev_ref.update_targets_with_dt(FmodEvalParams::default(), 0.0);
        let alpha_v = (1.0 - (-1.0 / (0.004 * f64::from(sr))).exp()) as f32;
        let mut ref_sample = (0.0f32, 0.0f32);
        for _ in 0..64 {
            ref_sample = ev_ref.next_stereo_sample(sr, alpha_v, 1.0);
        }
        assert!(
            ref_sample.0.abs() > 0.1
                && (w_sample.0 - ref_sample.0).abs() < 1e-4
                && (w_sample.1 - ref_sample.1).abs() < 1e-4,
            "R1-A3b-2: fallback wheel pan at pan=0.0 must preserve unity gain (SQRT_2): got {w_sample:?} vs ref {ref_sample:?}"
        );
    }

    #[test]
    fn outer_round7_a3b_fmod_parity() {
        use rbr_formats::fmod_studio::{
            FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
            FmodEventGraph, FmodEventModulatorBinding, FmodGuid, FmodLayerInstrument,
            FmodModulator, FmodModulatorKind, FmodSamplePropCurve, FmodSampleRef,
        };
        let sr = 48_000.0f32;
        let mut pool = HashMap::new();
        // Key (0, 0): 16-sample constant DC pulse (`0.5`) so repeat counts & attenuation are exact.
        pool.insert(
            (0, 0),
            Arc::new(FmodPcmLoop {
                sample_rate: sr,
                samples: vec![0.5f32; 16],
                stereo: None,
                loop_start: 0.0,
                loop_end: 16.0,
                fade_len: 0.0,
                has_explicit_loop_points: false,
            }),
        );
        // Key (0, 1): 2048-sample constant DC pulse for AHDSR release test.
        pool.insert(
            (0, 1),
            Arc::new(FmodPcmLoop {
                sample_rate: sr,
                samples: vec![0.5f32; 2048],
                stereo: None,
                loop_start: 0.0,
                loop_end: 2048.0,
                fade_len: 0.0,
                has_explicit_loop_points: false,
            }),
        );
        // Key (0, 2): 440 Hz sine wave for pitch curve / AHDSR tests.
        let sine_pcm: Vec<f32> = (0..4096)
            .map(|i| (i as f32 * std::f32::consts::TAU * 440.0 / sr).sin())
            .collect();
        pool.insert(
            (0, 2),
            Arc::new(FmodPcmLoop {
                sample_rate: sr,
                samples: sine_pcm,
                stereo: None,
                loop_start: 0.0,
                loop_end: 4096.0,
                fade_len: 0.0,
                has_explicit_loop_points: false,
            }),
        );

        let make_base_ev = |sample_index: usize, loop_count: i32, pitch_st: f32| FmodEventGraph {
            guid: FmodGuid::default(),
            path: "event:/backfire_ext".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index,
                    sample_name: "r7".into(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: pitch_st,
                }],
                is_playlist: true,
                range_gates: vec![("exhaustpop".to_string(), 0.5, 1.0)],
                probability_pct: 100.0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                looping: loop_count != 0,
                loop_count,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            }],
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
        };

        // ------------------------------------------------------------------------
        // 1. `A3b-O7-1`: `FmodDiscreteRuntime` honors `loop_count` (`2` => 3 plays = 48 samples;
        //    `-1` => infinite until region exit), `INST+28` `cut`, and AHDSR release!
        // ------------------------------------------------------------------------
        let ev_fin = make_base_ev(0, 2, 0.0);
        let mut disc_fin =
            FmodDiscreteRuntime::from_graph_with_cuts(&ev_fin, &[], &[], &[], &[], &[false], &pool, sr)
                .unwrap();
        let p_in = FmodEvalParams {
            exhaustpop: 0.95,
            ..Default::default()
        };
        assert!(disc_fin.trigger(&p_in, 0.0, 1.0));
        let mut nz = 0usize;
        for _ in 0..96 {
            let (l, _) = disc_fin.next_stereo_sample(sr, 1.0);
            if l.abs() > 1e-4 {
                nz += 1;
            }
        }
        assert_eq!(
            nz, 48,
            "A3b-O7-1: discrete loop_count=2 over 16-sample clip must play 3 passes (48 samples), got {nz}"
        );

        // Infinite discrete loop (`loop_count = -1`) with `cut = true` stops immediately on region exit!
        let ev_inf = make_base_ev(0, -1, 0.0);
        let mut disc_cut =
            FmodDiscreteRuntime::from_graph_with_cuts(&ev_inf, &[], &[], &[], &[], &[true], &pool, sr)
                .unwrap();
        assert!(disc_cut.trigger(&p_in, 0.0, 1.0));
        for _ in 0..64 {
            let (l, _) = disc_cut.next_stereo_sample(sr, 1.0);
            assert!(
                l.abs() > 0.1,
                "A3b-O7-1: infinite discrete voice must loop past 16 samples"
            );
        }
        let p_out = FmodEvalParams {
            exhaustpop: 0.0,
            ..Default::default()
        };
        disc_cut.update_discrete_params(&p_out);
        let (cut_l, cut_r) = disc_cut.next_stereo_sample(sr, 1.0);
        assert!(
            cut_l.abs() < 1e-6 && cut_r.abs() < 1e-6 && !disc_cut.is_active(),
            "A3b-O7-1: cut=true discrete voice without release must silence immediately on region exit: ({cut_l}, {cut_r})"
        );

        // Infinite discrete loop with `cut = true` + 10 ms AHDSR release fades out smoothly over ~480 samples!
        let ev_rel = make_base_ev(1, -1, 0.0);
        let rel_binding = FmodEventModulatorBinding {
            instrument_index: Some(0),
            sample_index: None,
            property_id: 0,
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xA7; 16]),
                owner_guid: FmodGuid([0xA8; 16]),
                property_id: 0,
                unit: 1,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: 0.0,
                    peak_value: 0.0,
                    sustain_value: 0.0,
                    final_value: -80.0,
                    attack_time_ms: 0.0,
                    hold_time_ms: 0.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 10.0, // 480 samples
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut disc_rel = FmodDiscreteRuntime::from_graph_with_cuts(
            &ev_rel,
            &[rel_binding],
            &[],
            &[],
            &[],
            &[true],
            &pool,
            sr,
        )
        .unwrap();
        assert!(disc_rel.trigger(&p_in, 0.0, 1.0));
        let (pre_l, _) = disc_rel.next_stereo_sample(sr, 1.0);
        disc_rel.update_discrete_params(&p_out);
        let mut mid_l = 0.0f32;
        for i in 0..500 {
            let (l, _) = disc_rel.next_stereo_sample(sr, 1.0);
            if i == 240 {
                mid_l = l;
            }
        }
        assert!(
            pre_l > 0.3 && mid_l > 1e-4 && mid_l < pre_l * 0.5 && !disc_rel.is_active(),
            "A3b-O7-1: discrete AHDSR release must decay smoothly and finish after 10 ms (pre={pre_l:.4}, mid={mid_l:.4}, active={})",
            disc_rel.is_active()
        );

        // ------------------------------------------------------------------------
        // 2. `A3b-O7-2`: Full 360° `source_azimuth_deg = +150°` reaches 7.1 `BR` `0.596` downmix
        //    (rear hemisphere is distinctly attenuated vs front `+30°`, impossible via `asin()`).
        // ------------------------------------------------------------------------
        let mut ev_az = make_base_ev(0, -1, 0.0);
        ev_az.instruments[0].range_gates.clear();
        ev_az.master_post_effects.push(FmodBusEffect {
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
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 1.0,
                surround_speaker_mode: 7, // 7.1 surround -> stereo downmix (`BL/BR = 0.596`)
            },
            param_curves: Vec::new(),
        });
        let mut s_front = FmodBankSynth::from_engine_event(
            "az_front".to_string(),
            FmodContinuousEvent::from_graph(&ev_az, &pool, sr).unwrap(),
        );
        let mut s_rear = s_front.clone();
        let p_front = AudioVehicleParams {
            engine_running: true,
            interior_view: true,
            camera_distance_m: 10.0,
            source_pan: 0.5,
            source_azimuth_deg: 30.0,
            ..AudioVehicleParams::default()
        };
        let p_rear = AudioVehicleParams {
            source_azimuth_deg: 150.0, // Same `sin(az) = 0.5`, but in rear hemisphere!
            ..p_front
        };
        let (mut fl, mut fr) = (0.0f32, 0.0f32);
        let (mut rl, mut rr) = (0.0f32, 0.0f32);
        for _ in 0..256 {
            (fl, fr) = s_front.next_stereo_sample(&p_front, sr, 1.0);
            (rl, rr) = s_rear.next_stereo_sample(&p_rear, sr, 1.0);
        }
        assert!(
            fr.abs() > 0.2 && rr.abs() < fr.abs() * 0.72 && rr.abs() > fr.abs() * 0.45,
            "A3b-O7-2: +150° rear source must hit 7.1 BR ~0.596x downmix vs +30° front (front=({fl:.4},{fr:.4}), rear=({rl:.4},{rr:.4}))"
        );

        // ------------------------------------------------------------------------
        // 3. `A3b-O7-3`: Automated sample `pitch_semitone_curves` suppresses static `pitch_semitones`
        //    (previously summed `+12 st` static on top of curve `0 st` -> 2x frequency!).
        // ------------------------------------------------------------------------
        let mut ev_pitch = make_base_ev(2, -1, 12.0); // Static +12 st MUST be suppressed when curve exists!
        ev_pitch.path = "event:/engine_int".to_string();
        ev_pitch.instruments[0].range_gates.clear();
        let sample_pitch_curve = FmodSamplePropCurve {
            instrument_index: 0,
            sample_index: 0,
            property_id: 1,
            curve: FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint {
                            x: 0.0,
                            y: 0.0,
                            shape: 0.0,
                            point_type: 0,
                        },
                        FmodCurvePoint {
                            x: 10000.0,
                            y: 0.0,
                            shape: 0.0,
                            point_type: 0,
                        },
                    ],
                },
                map: None,
            },
        };
        let mut ev_p = FmodContinuousEvent::from_graph_with_extras(
            &ev_pitch,
            &[],
            &[],
            &[],
            &[sample_pitch_curve],
            &pool,
            sr,
        )
        .unwrap();
        ev_p.update_targets_with_dt(
            FmodEvalParams {
                rpms: 3000.0,
                ..Default::default()
            },
            0.0,
        );
        let mut prev = 0.0f32;
        let mut zc = 0usize;
        for _ in 0..4800 {
            let (l, _) = ev_p.next_stereo_sample(sr, 1.0, 1.0);
            if prev <= 0.0 && l > 0.0 {
                zc += 1;
            }
            prev = l;
        }
        assert!(
            (41..=47).contains(&zc),
            "A3b-O7-3: automated sample pitch curve (0 st) must suppress static +12 st (expected ~44 crossings, got {zc})"
        );

        // ------------------------------------------------------------------------
        // 4. `A3b-O7-4`: Event/`MBUS`-level Pitch `AHDSR` (`property_id == 1`, `instrument_index: None`)
        //    actually modulates pitch in `step_continuous`!
        // ------------------------------------------------------------------------
        let mut ev_mbus = make_base_ev(2, -1, 0.0);
        ev_mbus.path = "event:/engine_int".to_string();
        ev_mbus.instruments[0].range_gates.clear();
        let mbus_pitch_ahdsr = FmodEventModulatorBinding {
            instrument_index: None,
            sample_index: None,
            property_id: 1, // Pitch!
            map: None,
            modulator: FmodModulator {
                guid: FmodGuid([0xA9; 16]),
                owner_guid: FmodGuid([0xAA; 16]),
                property_id: 1,
                unit: 0,
                kind: FmodModulatorKind::Ahdsr {
                    initial_value: 12.0,
                    peak_value: 12.0,
                    sustain_value: 12.0,
                    final_value: 0.0,
                    attack_time_ms: 0.0,
                    hold_time_ms: 1000.0,
                    decay_time_ms: 0.0,
                    release_time_ms: 0.0,
                    attack_shape: 0.0,
                    decay_shape: 0.0,
                    release_shape: 0.0,
                },
                param_curves: Vec::new(),
            },
        };
        let mut ev_mbus_ahdsr = FmodContinuousEvent::from_graph_with_modulators(
            &ev_mbus,
            &[mbus_pitch_ahdsr],
            &[],
            &pool,
            sr,
        )
        .unwrap();
        ev_mbus_ahdsr.update_targets_with_dt(FmodEvalParams::default(), 0.0);
        let mut prev_a = 0.0f32;
        let mut zc_a = 0usize;
        for _ in 0..4800 {
            let (l, _) = ev_mbus_ahdsr.next_stereo_sample(sr, 1.0, 1.0);
            if prev_a <= 0.0 && l > 0.0 {
                zc_a += 1;
            }
            prev_a = l;
        }
        assert!(
            (84..=92).contains(&zc_a),
            "A3b-O7-4: MBUS-level Pitch AHDSR (+12 st) must double 440 Hz -> ~88 crossings (got {zc_a})"
        );

        // ------------------------------------------------------------------------
        // 5. `R1-A3b-1` & `R2-A3b-1..2`: Real shipped `cut=true, loop_count=0, 0-AHDSR` discrete `MUIT`s
        //    (`Audi_Quattro_A1.bank` backfire_ext & `Skoda_Fabia_R5_evo_L.bank` blowoff_int + 4->3
        //    `b54d6cff` downshift gear_int) must:
        //    (a) load via their own `<Car>.strings.bank` (never silently skipped),
        //    (b) sustain discrete energy past `20 ms` under `engine_running: true` (isolated via
        //        exact twin subtraction `synth_trig - synth_ref`), AND
        //    (c) freeze cleanly when paused (`!engine_running` or inactive view per `0x14000a4f0`)
        //        instead of expiring and hard-killing `*slot = None`!
        // ------------------------------------------------------------------------
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let quattro_path = root.join("AudioFMOD/Audi_Quattro_A1.bank");
        if quattro_path.is_file() {
            let resolved = ResolvedFmodBank {
                bank_name: "Audi_Quattro_A1".to_string(),
                bank_path: quattro_path,
                strings_path: Some(root.join("AudioFMOD/Audi_Quattro_A1.strings.bank")),
                master_volume: 1.0,
            };
            let (mut synth_trig, _, _) = FmodBankSynth::load(&root, &resolved)
                .expect("R2-A3b-1: Audi_Quattro_A1.bank + .strings.bank must load");
            let (mut synth_ref, _, _) = FmodBankSynth::load(&root, &resolved)
                .expect("R2-A3b-1: Audi_Quattro_A1 twin must load");
            synth_trig.prepare(sr);
            synth_ref.prepare(sr);
            let run_ext = AudioVehicleParams {
                engine_running: true,
                engine_rpm: 2000.0,
                interior_view: false,
                gear_idx: 2,
                ..AudioVehicleParams::default()
            };
            synth_trig.reset_with_gear(2);
            synth_ref.reset_with_gear(2);
            assert!(synth_trig.trigger_backfire(false, 0.95, 0.0, 0.5));
            let mut late_sq = 0.0f64;
            for n in 0..2880 {
                let (lt, rt) = synth_trig.next_stereo_sample(&run_ext, sr, 1.0);
                let (lr, rr) = synth_ref.next_stereo_sample(&run_ext, sr, 1.0);
                if n >= 960 {
                    let dl = f64::from(lt - lr);
                    let dr = f64::from(rt - rr);
                    late_sq += dl * dl + dr * dr;
                }
            }
            let late_rms = (late_sq / (1920.0 * 2.0)).sqrt();
            assert!(
                late_rms > 0.005,
                "R1-A3b-1 / R2-A3b-1: Audi_Quattro_A1 cut=true backfire_ext must sustain past 20 ms (rms={late_rms:.6})"
            );
        }
        let fabia_path = root.join("AudioFMOD/Skoda_Fabia_R5_evo_L.bank");
        if fabia_path.is_file() {
            let resolved = ResolvedFmodBank {
                bank_name: "Skoda_Fabia_R5_evo_L".to_string(),
                bank_path: fabia_path,
                strings_path: Some(root.join("AudioFMOD/Skoda_Fabia_R5_evo_L.strings.bank")),
                master_volume: 1.0,
            };
            let (mut synth_trig, _, _) = FmodBankSynth::load(&root, &resolved)
                .expect("R2-A3b-1: Skoda_Fabia_R5_evo_L.bank + .strings.bank must load");
            let (mut synth_ref, _, _) = FmodBankSynth::load(&root, &resolved)
                .expect("R2-A3b-1: Skoda_Fabia_R5_evo_L twin must load");
            synth_trig.prepare(sr);
            synth_ref.prepare(sr);
            let run_int = AudioVehicleParams {
                engine_running: true,
                engine_rpm: 2000.0,
                interior_view: true,
                gear_idx: 2,
                ..AudioVehicleParams::default()
            };
            synth_trig.reset_with_gear(2);
            synth_ref.reset_with_gear(2);
            // Settle interior crossfade (`smooth_int_mix -> 1.0`) identically on both twins.
            for _ in 0..9600 {
                let _ = synth_trig.next_stereo_sample(&run_int, sr, 1.0);
                let _ = synth_ref.next_stereo_sample(&run_int, sr, 1.0);
            }
            assert!(synth_trig.trigger_blowoff(true, 0.85, 0.5));
            let mut bov_sq = 0.0f64;
            for n in 0..2880 {
                let (lt, rt) = synth_trig.next_stereo_sample(&run_int, sr, 1.0);
                let (lr, rr) = synth_ref.next_stereo_sample(&run_int, sr, 1.0);
                if n >= 960 {
                    let dl = f64::from(lt - lr);
                    let dr = f64::from(rt - rr);
                    bov_sq += dl * dl + dr * dr;
                }
            }
            let bov_rms = (bov_sq / (1920.0 * 2.0)).sqrt();
            assert!(
                bov_rms > 0.005,
                "R1-A3b-1 / R2-A3b-1: Skoda_Fabia_R5_evo_L cut=true blowoff_int must sustain past 20 ms (rms={bov_rms:.6})"
            );

            // `R2-A3b-2` & `R3-A3b-2` part 1: stalling (`!engine_running`) for 700 ms (> 650 ms
            // max valve dwell) MUST freeze `blowoff_int` so resuming `run_int` emits genuine
            // nonzero twin-subtracted voice audio (not masked by Compressor `tail_active`!).
            let stalled_int = AudioVehicleParams {
                engine_running: false,
                ..run_int
            };
            for _ in 0..33_600 {
                let _ = synth_trig.next_stereo_sample(&stalled_int, sr, 1.0);
                let _ = synth_ref.next_stereo_sample(&stalled_int, sr, 1.0);
            }
            let mut bov_resume_sq = 0.0f64;
            for _ in 0..1920 {
                let (lt, rt) = synth_trig.next_stereo_sample(&run_int, sr, 1.0);
                let (lr, rr) = synth_ref.next_stereo_sample(&run_int, sr, 1.0);
                let dl = f64::from(lt - lr);
                let dr = f64::from(rt - rr);
                bov_resume_sq += dl * dl + dr * dr;
            }
            let bov_resume_rms = (bov_resume_sq / (1920.0 * 2.0)).sqrt();
            assert!(
                bov_resume_rms > 0.005,
                "R2-A3b-2 / R3-A3b-2: blowoff_int must resume audible audio after 700 ms !engine_running freeze (rms={bov_resume_rms:.6})"
            );

            // `R2-A3b-1` part 3: `4 -> 3` downshift (`gear = 2.0`) hits `cut=true` `MUIT b54d6cff`
            // (`gear [2.0, 3.0)`, `state [0.015, 0.485]`) and sustains past 20 ms!
            let gear_p = AudioVehicleParams {
                engine_running: false,
                interior_view: true,
                gear_idx: 3,
                ..AudioVehicleParams::default()
            };
            synth_trig.reset_with_gear(3);
            synth_ref.reset_with_gear(3);
            for _ in 0..9600 {
                let _ = synth_trig.next_stereo_sample(&gear_p, sr, 1.0);
                let _ = synth_ref.next_stereo_sample(&gear_p, sr, 1.0);
            }
            assert!(synth_trig.trigger_gear_shift(true, 4, 3, 0.5));
            let mut gear_sq = 0.0f64;
            for n in 0..2880 {
                let (lt, rt) = synth_trig.next_stereo_sample(&gear_p, sr, 1.0);
                let (lr, rr) = synth_ref.next_stereo_sample(&gear_p, sr, 1.0);
                if n >= 960 {
                    let dl = f64::from(lt - lr);
                    let dr = f64::from(rt - rr);
                    gear_sq += dl * dl + dr * dr;
                }
            }
            let gear_rms = (gear_sq / (1920.0 * 2.0)).sqrt();
            assert!(
                gear_rms > 0.002,
                "R1-A3b-1 / R2-A3b-1: Skoda_Fabia_R5_evo_L cut=true 4->3 gear_int (b54d6cff) must sustain past 20 ms (rms={gear_rms:.6})"
            );

            // `R2-A3b-2` & `R3-A3b-1..2` part 2: switching to exterior view for 400 ms (> 200 ms
            // shift dwell + 230 ms crossfade!) MUST freeze `gear_int`'s dwell immediately so
            // returning to interior view resumes genuine nonzero twin-subtracted `b54d6cff` audio!
            let ext_p = AudioVehicleParams {
                interior_view: false,
                ..gear_p
            };
            for _ in 0..19_200 {
                let _ = synth_trig.next_stereo_sample(&ext_p, sr, 1.0);
                let _ = synth_ref.next_stereo_sample(&ext_p, sr, 1.0);
            }
            let mut gear_resume_sq = 0.0f64;
            for n in 0..2400 {
                let (lt, rt) = synth_trig.next_stereo_sample(&gear_p, sr, 1.0);
                let (lr, rr) = synth_ref.next_stereo_sample(&gear_p, sr, 1.0);
                if n >= 480 {
                    let dl = f64::from(lt - lr);
                    let dr = f64::from(rt - rr);
                    gear_resume_sq += dl * dl + dr * dr;
                }
            }
            let gear_resume_rms = (gear_resume_sq / (1920.0 * 2.0)).sqrt();
            assert!(
                gear_resume_rms > 0.002,
                "R3-A3b-1 / R3-A3b-2: cut=true gear_int (b54d6cff) must resume audible audio after 400 ms exterior view freeze (rms={gear_resume_rms:.6})"
            );
        }
    }
}
