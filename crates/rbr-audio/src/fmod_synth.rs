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
    FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodBusOp, FmodEventGraph, FmodGainPath, FmodGuid,
    FmodLayerInstrument, FmodSendRoute, FmodStudioProject, ResolvedFmodBank,
    topological_sort_returns,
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
            "car_speed" | "speed" => self.car_speed_kmh,
            "gear" => self.gear,
            "distance" => self.distance_m,
            "event cone angle" => self.cone_angle_deg,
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
        let (l0, l1) = match dec.loop_points {
            Some((s, e)) if e > s + 16 && (e as usize) < n => (f64::from(s), f64::from(e)),
            _ => {
                if n >= 64 {
                    ((n as f64) * 0.08, (n as f64) * 0.92)
                } else {
                    (0.0, max_pos.max(1.0))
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
        })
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
    pcm: Arc<FmodPcmLoop>,
    weight: f32,
    volume_db: f32,
    pitch_semitones: f32,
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
    variants: Vec<FmodPlaylistVariant>,
    initial_variant: usize,
    active_variant: usize,
    range_gates: Vec<(String, f32, f32)>,
    loop_count: i32,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    autopitch_param: Option<String>,
    autopitch_root: f32,
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    gain_paths: Vec<FmodGainPath>,
    output_track: Option<usize>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
    // Real-time playback state
    initial_phase_frac: f64,
    phase: f64,
    finite_state: FinitePlaybackState,
    initial_rng: u32,
    rng: u32,
    last_eval_params: FmodEvalParams,
    smooth_gain: f32,
    target_gain: f32,
    smooth_pitch: f32,
    target_pitch: f32,
}

impl FmodVoiceLayer {
    fn from_instrument(
        inst: &FmodLayerInstrument,
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        track_index: &HashMap<FmodGuid, usize>,
        layer_idx: usize,
    ) -> Option<Self> {
        let mut variants = Vec::with_capacity(inst.samples.len());
        for sref in &inst.samples {
            if let Some(pcm) = pool.get(&(sref.snd_index, sref.sample_index)) {
                variants.push(FmodPlaylistVariant {
                    pcm: Arc::clone(pcm),
                    weight: sanitize_f32(sref.weight, 1.0).max(0.01),
                    volume_db: sanitize_f32(sref.volume_db, 0.0),
                    pitch_semitones: sanitize_f32(sref.pitch_semitones, 0.0),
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

        let initial_phase_frac = (layer_idx as f64 * 0.371) % 1.0;
        let phase = if inst.loop_count < 0 {
            let pcm = &variants[initial_variant].pcm;
            let span = (pcm.loop_end - pcm.loop_start).max(1.0);
            pcm.loop_start + initial_phase_frac * span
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
            variants,
            initial_variant,
            active_variant: initial_variant,
            range_gates: inst.range_gates.clone(),
            loop_count: inst.loop_count,
            base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
            base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
            autopitch_param: inst.autopitch_param.clone(),
            autopitch_root: sanitize_f32(inst.autopitch_root, 0.0),
            fade_curves: inst.fade_curves.clone(),
            volume_db_curves: inst.volume_db_curves.clone(),
            gain_paths: inst.gain_paths.clone(),
            output_track,
            has_authored_routing: inst.has_authored_routing,
            pitch_semitone_curves: inst.pitch_semitone_curves.clone(),
            initial_phase_frac,
            phase,
            finite_state: FinitePlaybackState::Armed,
            initial_rng,
            rng: initial_rng,
            last_eval_params: FmodEvalParams::default(),
            smooth_gain: 0.0,
            target_gain: 0.0,
            smooth_pitch: 1.0,
            target_pitch: 1.0,
        })
    }

    fn reset(&mut self) {
        self.active_variant = self.initial_variant;
        self.rng = self.initial_rng;
        self.last_eval_params = FmodEvalParams::default();
        self.finite_state = FinitePlaybackState::Armed;
        self.smooth_gain = 0.0;
        self.target_gain = 0.0;
        self.smooth_pitch = 1.0;
        self.target_pitch = 1.0;
        if self.loop_count < 0 {
            let pcm = &self.variants[self.active_variant].pcm;
            let span = (pcm.loop_end - pcm.loop_start).max(1.0);
            self.phase = pcm.loop_start + self.initial_phase_frac * span;
        } else {
            self.phase = 0.0;
        }
    }

    fn pick_weighted_variant(&mut self) -> usize {
        if self.variants.len() <= 1 {
            return 0;
        }
        let total: f32 = self.variants.iter().map(|v| v.weight).sum();
        if !total.is_finite() || total <= 0.0 {
            return 0;
        }
        let mut r = xorshift32(&mut self.rng) * total;
        for (i, v) in self.variants.iter().enumerate() {
            r -= v.weight;
            if r <= 0.0 {
                return i;
            }
        }
        self.variants.len() - 1
    }

    fn recompute_variant_targets(&mut self, p: &FmodEvalParams, snap: bool) {
        let variant = &self.variants[self.active_variant];

        // 2. Fade curves (`PROP pid == 4`, linear 0..1 multiplied).
        let mut fade_gain = 1.0f32;
        for fc in &self.fade_curves {
            let fv = sanitize_f32(fc.eval(p.get(&fc.param_name)), 0.0).clamp(0.0, 1.0);
            fade_gain *= fv;
            if fade_gain <= 1e-5 {
                self.target_gain = 0.0;
                if snap {
                    self.smooth_gain = 0.0;
                }
                return;
            }
        }

        // 3. Instrument + event master volume curves (`PROP pid == 0`).
        let mut common_db = self.base_volume_db + variant.volume_db;
        for vc in &self.volume_db_curves {
            let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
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
                        let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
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
        let mut semitones = self.base_pitch_semitones + variant.pitch_semitones;
        for pc in &self.pitch_semitone_curves {
            semitones += sanitize_f32(pc.eval(p.get(&pc.param_name)), 0.0);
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

    fn update_targets(&mut self, p: &FmodEvalParams) {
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
            self.target_gain = 0.0;
            if self.loop_count >= 0 {
                // Re-arm finite instrument whenever gate closes so next open fires one fresh attack.
                self.finite_state = FinitePlaybackState::Armed;
                self.phase = 0.0;
            }
            return;
        }

        // Finite instrument trigger/exhaustion state machine (`loop_count == 0` one-shot, `> 0` repeats).
        let mut snap = false;
        if self.loop_count >= 0 {
            match self.finite_state {
                FinitePlaybackState::Armed => {
                    self.active_variant = self.pick_weighted_variant();
                    self.phase = 0.0;
                    let total_plays = if self.loop_count == 0 {
                        1
                    } else {
                        self.loop_count as u32
                    };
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
        }
        self.recompute_variant_targets(p, snap);
    }

    #[inline]
    fn next_stereo_sample(
        &mut self,
        out_sample_rate: f32,
        alpha: f32,
        doppler_pitch: f32,
    ) -> (f32, f32) {
        self.smooth_gain += (self.target_gain - self.smooth_gain) * alpha;
        self.smooth_pitch += (self.target_pitch - self.smooth_pitch) * alpha;
        if !self.smooth_gain.is_finite() {
            self.smooth_gain = 0.0;
        }
        if !self.smooth_pitch.is_finite() {
            self.smooth_pitch = 1.0;
        }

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
                    self.phase = (self.phase - len).max(0.0);
                    let eval_p = self.last_eval_params;
                    self.recompute_variant_targets(&eval_p, true);
                } else {
                    self.finite_state = FinitePlaybackState::Exhausted;
                    self.target_gain = 0.0;
                    self.smooth_gain = 0.0;
                    return (0.0, 0.0);
                }
            }
            let pcm = &self.variants[self.active_variant].pcm;
            let inc = f64::from(
                self.smooth_pitch * doppler_pitch * (pcm.sample_rate / out_sample_rate),
            );
            if !inc.is_finite() || inc <= 0.0 {
                self.finite_state = FinitePlaybackState::Exhausted;
                return (0.0, 0.0);
            }
            let (l, r) = pcm.sample_stereo(self.phase, inc);
            let out = (l * self.smooth_gain, r * self.smooth_gain);
            self.phase += inc;
            if self.phase >= pcm.samples.len() as f64 {
                if remaining_plays > 1 {
                    self.finite_state = FinitePlaybackState::Playing {
                        remaining_plays: remaining_plays - 1,
                    };
                    self.active_variant = self.pick_weighted_variant();
                    self.phase = 0.0;
                    // Immediately apply new repeat variant's authored volume & pitch before sample 0!
                    let eval_p = self.last_eval_params;
                    self.recompute_variant_targets(&eval_p, true);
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

        let pcm = &self.variants[self.active_variant].pcm;
        let inc = f64::from(
            self.smooth_pitch * doppler_pitch * (pcm.sample_rate / out_sample_rate),
        );
        if !inc.is_finite() || inc <= 0.0 {
            return (0.0, 0.0);
        }
        let span = (pcm.loop_end - pcm.loop_start).max(1.0);
        self.phase += inc;
        if !self.phase.is_finite() {
            self.phase = pcm.loop_start;
        }
        if self.phase >= pcm.loop_end {
            self.phase = pcm.loop_start + (self.phase - pcm.loop_start).rem_euclid(span);
        }

        let (mut l, mut r) = pcm.sample_stereo(self.phase, inc);
        let dist_to_end = pcm.loop_end - self.phase;
        if pcm.fade_len >= 8.0 && dist_to_end < pcm.fade_len {
            let t = ((pcm.fade_len - dist_to_end) / pcm.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let (ll, lr) = pcm.sample_stereo(pcm.loop_start - dist_to_end, inc);
            l = l * (1.0 - w) + ll * w;
            r = r * (1.0 - w) + lr * w;
        }

        (l * self.smooth_gain, r * self.smooth_gain)
    }
}

/// One ordered operation inside a track (`GBUS`) or return (`RBUS`) pre/post-fader chain.
#[derive(Debug, Clone)]
enum RuntimeBusOp {
    Dsp(StereoBusDspChain),
    Send {
        target_return: usize,
        route: FmodSendRoute,
        gain: f32,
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
                            route: send.clone(),
                            gain: 0.0,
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
                route: send.clone(),
                gain: 0.0,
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
    volume_db_curves: Vec<FmodBoundCurve>,
    fader_gain: f32,
}

impl FmodRuntimeBus {
    fn from_node(
        node: &FmodBusNode,
        return_index: &HashMap<FmodGuid, usize>,
        sample_rate: f32,
    ) -> Self {
        let pre_ops = compile_bus_ops(
            &node.pre_ops,
            &node.pre_effects,
            &node.pre_sends,
            return_index,
            sample_rate,
        );
        let post_ops = compile_bus_ops(
            &node.post_ops,
            &node.post_effects,
            &node.post_sends,
            return_index,
            sample_rate,
        );
        Self {
            pre_ops,
            post_ops,
            volume_db: sanitize_f32(node.volume_db, 0.0),
            volume_db_curves: node.volume_db_curves.clone(),
            fader_gain: db_to_linear(sanitize_f32(node.volume_db, 0.0)),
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
        let mut fader_db = self.volume_db;
        let mut muted = fader_db <= -79.5;
        if !muted {
            for vc in &self.volume_db_curves {
                let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
                if db <= -79.5 {
                    muted = true;
                    break;
                }
                fader_db += db;
            }
        }
        self.fader_gain = if muted || fader_db <= -79.5 {
            0.0
        } else {
            db_to_linear(fader_db.clamp(-80.0, 15.0))
        };

        for op in self.pre_ops.iter_mut().chain(self.post_ops.iter_mut()) {
            if let RuntimeBusOp::Send { route, gain, .. } = op {
                *gain = eval_send_gain(route, p);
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
                    let ((nl, nr), p) = chain.process_stereo_with_activity(l, r, sr);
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
                    let ((nl, nr), p) = chain.process_stereo_with_activity(l, r, sr);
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

#[inline]
fn eval_send_gain(send: &FmodSendRoute, p: &FmodEvalParams) -> f32 {
    let mut db = sanitize_f32(send.level_db, -80.0);
    if db <= -79.5 {
        return 0.0;
    }
    for vc in &send.volume_db_curves {
        let cdb = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
        if cdb <= -79.5 {
            return 0.0;
        }
        db += cdb;
    }
    if db <= -79.5 {
        0.0
    } else {
        db_to_linear(db.clamp(-80.0, 15.0))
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
    // Pre-allocated RT bus accumulators (zero per-sample allocations)
    track_acc: Vec<[f32; 2]>,
    return_acc: Vec<[f32; 2]>,
}

impl FmodContinuousEvent {
    /// Compiles an `FmodEventGraph` into a ready-to-render continuous event with full `GBUS` ->
    /// `RBUS` -> `MBUS`/`IBUS` routing prepared for `sample_rate`.
    #[must_use]
    pub fn from_graph(
        ev: &FmodEventGraph,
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
            if let Some(layer) = FmodVoiceLayer::from_instrument(inst, pool, &track_index, idx) {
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

        Some(Self {
            fluctuation_length_s: sanitize_f32(ev.fluctuation_length_s, 0.0).max(0.0),
            fluctuation: 0.0,
            layers,
            tracks,
            returns,
            master_pre_dsp,
            master_post_dsp,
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

    pub fn update_targets(&mut self, mut p: FmodEvalParams) {
        p.fluctuation = self.fluctuation;
        for layer in &mut self.layers {
            layer.update_targets(&p);
        }
        for t in &mut self.tracks {
            t.update_gains(&p);
        }
        for r in &mut self.returns {
            r.update_gains(&p);
        }
    }

    /// Renders one stereo sample `(L, R)` through the full track -> return -> master DSP graph.
    pub fn next_stereo_sample(
        &mut self,
        out_sample_rate: f32,
        alpha: f32,
        doppler_pitch: f32,
    ) -> (f32, f32) {
        let sr = normalize_sample_rate(out_sample_rate);
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
        let mut master = [0.0f32; 2];

        for layer in &mut self.layers {
            let (l, r) = layer.next_stereo_sample(sr, alpha, doppler_pitch);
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
        self.master_post_dsp.process_stereo(ml, mr, sr)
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

/// Compiled automation curve caching whether `curve` and `map` have verified non-decreasing knots
/// so sorted curves evaluate in `O(log K)` while unsorted knot tables preserve exact sequential
/// scan semantics (Sol R8 #4).
#[derive(Debug, Clone)]
struct CompiledBoundCurve {
    inner: FmodBoundCurve,
    curve_sorted: bool,
    map_sorted: bool,
}

impl CompiledBoundCurve {
    fn from_bound(inner: FmodBoundCurve) -> Self {
        let curve_sorted = inner.curve.is_sorted_x();
        let map_sorted = inner
            .map
            .as_ref()
            .is_some_and(rbr_formats::fmod_studio::FmodMap::is_sorted_x);
        Self {
            inner,
            curve_sorted,
            map_sorted,
        }
    }

    #[inline]
    fn param_name(&self) -> &str {
        &self.inner.param_name
    }

    #[inline]
    fn eval_raw(&self, x: f32) -> f32 {
        if self.curve_sorted {
            self.inner.curve.eval_sorted(x)
        } else {
            self.inner.curve.eval(x)
        }
    }

    #[inline]
    fn eval(&self, x: f32) -> f32 {
        let raw = self.eval_raw(x);
        match &self.inner.map {
            Some(m) if self.map_sorted => m.eval_sorted(raw),
            Some(m) => m.eval(raw),
            None => raw,
        }
    }

    #[inline]
    fn bisect_lower_raw(&self, x_lo: f32, x_hi: f32, target_y: f32) -> (f32, f32) {
        self.inner
            .curve
            .bisect_lower_x_for_y_with_hint(x_lo, x_hi, target_y, self.curve_sorted)
    }

    #[inline]
    fn bisect_upper_raw(&self, x_lo: f32, x_hi: f32, target_y: f32) -> (f32, f32) {
        self.inner
            .curve
            .bisect_upper_x_for_y_with_hint(x_lo, x_hi, target_y, self.curve_sorted)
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
    variants: Vec<FmodPlaylistVariant>,
    range_gates: Vec<(String, f32, f32, bool)>,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    fade_curves: Vec<CompiledBoundCurve>,
    volume_db_curves: Vec<CompiledBoundCurve>,
    gain_paths: Vec<CompiledGainPath>,
    output_track: Option<usize>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<CompiledBoundCurve>,
    /// Load-time precomputed compact witness skylines so RT `can_become_audible_on_listener_update`
    /// runs in O(log P) time with zero heap allocations regardless of curve knot count.
    live_witness_plan: LiveWitnessPlan,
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
            "car_speed" | "speed" => Some(Self::CarSpeed),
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

    #[inline]
    fn set(self, p: &mut FmodEvalParams, v: f32) {
        match self {
            Self::Distance => p.distance_m = v,
            Self::ConeAngle => p.cone_angle_deg = v,
            Self::CarSpeed => p.car_speed_kmh = v,
            Self::Rpms => p.rpms = v,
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

const MAX_RT_DP_FRONTIER: usize = 24;
const MAX_RT_STEP_POINTS: usize = 48;
const MAX_PATH_3D_POINTS: usize = 128;

#[derive(Debug, Clone, Copy)]
struct LiveParetoPoint {
    x: f32,
    fade: f32,
    db: f32,
}

/// Unthinned 2D non-dominated Pareto skyline `(x, fade, db)` sorted by `db` descending (strictly
/// ascending `fade`), equipped with an `O(log P)` segment tree over `fade * 10^(db/20)`.
///
/// For any trigger-time `(fixed_db, fixed_fade)`, applies BOTH the `-79.5 dB` prefix gate AND
/// the `1e-5` fade suffix gate BEFORE querying the exact global maximizer in `O(log P)` time
/// with zero thinning loss (closes Sol R8 #3 `SKYLINE_17` & R9 `FADE_GATE`).
#[derive(Debug, Clone, Default)]
struct Skyline2d {
    pts: Vec<LiveParetoPoint>,
    seg_size: usize,
    seg_tree: Vec<(f32, usize)>,
}

impl Skyline2d {
    fn from_points(mut pts: Vec<LiveParetoPoint>) -> Self {
        pts.retain(|p| p.x.is_finite() && p.fade.is_finite() && p.fade > 1e-5 && p.db.is_finite());
        if pts.is_empty() {
            return Self::default();
        }
        pts.sort_by(|a, b| b.db.total_cmp(&a.db).then_with(|| b.fade.total_cmp(&a.fade)));
        let mut skyline: Vec<LiveParetoPoint> = Vec::with_capacity(pts.len().min(64));
        let mut max_fade = f32::NEG_INFINITY;
        for p in pts {
            // Exact zero-epsilon dominance: only drop strictly/equally dominated points (`EPS_DOMINANCE`).
            if p.fade > max_fade {
                max_fade = p.fade;
                skyline.push(p);
            }
        }
        let n = skyline.len();
        let seg_size = n.next_power_of_two();
        let mut seg_tree = vec![(f32::NEG_INFINITY, usize::MAX); seg_size * 2];
        for (i, p) in skyline.iter().enumerate() {
            let prod = p.fade * 10.0f32.powf(p.db.clamp(-160.0, 40.0) / 20.0);
            seg_tree[seg_size + i] = (prod, i);
        }
        for i in (1..seg_size).rev() {
            let l = seg_tree[i * 2];
            let r = seg_tree[i * 2 + 1];
            seg_tree[i] = if l.0 >= r.0 { l } else { r };
        }
        Self {
            pts: skyline,
            seg_size,
            seg_tree,
        }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    #[inline]
    fn len(&self) -> usize {
        self.pts.len()
    }

    #[inline]
    fn range_max_prod_idx(&self, lo: usize, hi: usize) -> Option<usize> {
        if lo >= hi || self.seg_size == 0 {
            return None;
        }
        let mut l = lo + self.seg_size;
        let mut r = hi + self.seg_size;
        let mut best = (f32::NEG_INFINITY, usize::MAX);
        while l < r {
            if (l & 1) != 0 {
                if self.seg_tree[l].0 > best.0 {
                    best = self.seg_tree[l];
                }
                l += 1;
            }
            if (r & 1) != 0 {
                r -= 1;
                if self.seg_tree[r].0 > best.0 {
                    best = self.seg_tree[r];
                }
            }
            l >>= 1;
            r >>= 1;
        }
        (best.1 < self.pts.len()).then_some(best.1)
    }

    /// Returns the exact global optimum candidates for `(fixed_db, fixed_fade)`:
    /// restricts to BOTH `fixed_db + pt.db > -79.5` (prefix `..k`) AND `fixed_fade * pt.fade > 1e-5`
    /// (suffix `fade_lo..`, valid because `pts` has strictly ascending `fade`), then returns:
    /// 1. The highest-fade point in the `+12 dB` saturated range `fade_lo..sat`, and
    /// 2. The exact `argmax(fade * 10^(db/20))` in the unclamped audible range `sat.max(fade_lo)..k`.
    #[inline]
    fn query_best_for_fixed(
        &self,
        fixed_db: f32,
        fixed_fade: f32,
    ) -> (Option<LiveParetoPoint>, Option<LiveParetoPoint>) {
        if self.pts.is_empty() {
            return (None, None);
        }
        let k = self.pts.partition_point(|p| fixed_db + p.db > -79.5);
        if k == 0 {
            return (None, None);
        }
        let fade_lo = self.pts[..k].partition_point(|p| fixed_fade * p.fade <= 1e-5);
        if fade_lo >= k {
            return (None, None);
        }
        let sat = self.pts[..k].partition_point(|p| fixed_db + p.db >= 12.0);
        let sat_cand = (sat > fade_lo).then(|| self.pts[sat - 1]);
        let lin_lo = sat.max(fade_lo);
        let lin_cand = self.range_max_prod_idx(lin_lo, k).map(|idx| self.pts[idx]);
        (sat_cand, lin_cand)
    }

    /// Selects up to `MAX_RT_STEP_POINTS` representative skyline indices for intermediate multi-param
    /// DP steps (`active_count >= 3`; for `active_count <= 2`, NO thinning is performed at all!).
    fn select_step_indices(&self, out: &mut [usize; MAX_RT_STEP_POINTS]) -> usize {
        let n = self.pts.len();
        if n <= MAX_RT_STEP_POINTS {
            for (i, slot) in out.iter_mut().take(n).enumerate() {
                *slot = i;
            }
            return n;
        }
        let mut len = 0usize;
        let add = |out: &mut [usize; MAX_RT_STEP_POINTS], len: &mut usize, idx: usize| {
            if *len < MAX_RT_STEP_POINTS && !out[..*len].contains(&idx) {
                out[*len] = idx;
                *len += 1;
            }
        };
        add(out, &mut len, 0);
        add(out, &mut len, n - 1);
        if let Some(best) = self.range_max_prod_idx(0, n) {
            add(out, &mut len, best);
        }
        let slots = MAX_RT_STEP_POINTS - len;
        let hi_db = self.pts[0].db;
        let lo_db = self.pts[n - 1].db;
        for s in 1..=slots {
            let target_db = hi_db + (lo_db - hi_db) * (s as f32 / (slots + 1) as f32);
            let pos = self.pts.partition_point(|p| p.db > target_db);
            let idx = if pos == 0 {
                0
            } else if pos >= n {
                n - 1
            } else if (self.pts[pos - 1].db - target_db).abs()
                <= (self.pts[pos].db - target_db).abs()
            {
                pos - 1
            } else {
                pos
            };
            add(out, &mut len, idx);
        }
        let mut scan = 0usize;
        while len < MAX_RT_STEP_POINTS && scan < n {
            add(out, &mut len, scan);
            scan += 1;
        }
        out[..len].sort_unstable();
        len
    }
}

/// 3D non-dominated Pareto point `(x, fade, inst_db, path_db)` for unattached `gain_paths` routing
/// where `common_db` and `path_db` have independent `-79.5 dB` mute gates (closes Sol R8 #2b).
#[derive(Debug, Clone, Copy)]
struct LivePathPoint {
    x: f32,
    fade: f32,
    inst_db: f32,
    path_db: f32,
}

fn prune_3d_pareto(mut pts: Vec<LivePathPoint>, max_pts: usize) -> Vec<LivePathPoint> {
    pts.retain(|p| {
        p.x.is_finite()
            && p.fade.is_finite()
            && p.fade > 1e-5
            && p.inst_db.is_finite()
            && p.path_db.is_finite()
    });
    if pts.is_empty() {
        return Vec::new();
    }
    pts.sort_by(|a, b| {
        b.inst_db
            .total_cmp(&a.inst_db)
            .then_with(|| b.path_db.total_cmp(&a.path_db))
            .then_with(|| b.fade.total_cmp(&a.fade))
    });
    let mut nd: Vec<LivePathPoint> = Vec::with_capacity(pts.len().min(64));
    for p in pts {
        // Exact zero-epsilon dominance (`EPS_DOMINANCE`).
        let dominated = nd
            .iter()
            .any(|q| q.fade >= p.fade && q.inst_db >= p.inst_db && q.path_db >= p.path_db);
        if !dominated {
            nd.push(p);
        }
    }
    if nd.len() <= max_pts {
        return nd;
    }
    let mut keep = Vec::with_capacity(max_pts);
    let mut push_best = |score: fn(&LivePathPoint) -> f32| {
        if let Some((idx, _)) = nd
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| score(a).total_cmp(&score(b)))
        {
            keep.push(idx);
        }
    };
    push_best(|p| p.inst_db);
    push_best(|p| p.path_db);
    push_best(|p| p.fade);
    push_best(|p| p.inst_db + p.path_db);
    push_best(|p| p.fade * 10.0f32.powf((p.inst_db + p.path_db).clamp(-160.0, 40.0) / 20.0));
    let rem = max_pts.saturating_sub(keep.len());
    for s in 0..rem {
        keep.push((s * (nd.len() - 1)) / rem.max(1));
    }
    keep.sort_unstable();
    keep.dedup();
    keep.into_iter().map(|i| nd[i]).collect()
}

/// Temporary load-time `O(log M)` range-maximum index for a sorted `FmodMap` (dropped when
/// `build_live_witness_plan` returns). Enables branch-and-bound pruning of redundant map segments
/// (closes Sol R8 #1 512x512 load memory/CPU explosion).
struct MapRangeMax<'a> {
    map: &'a rbr_formats::fmod_studio::FmodMap,
    sorted: bool,
    seg_size: usize,
    seg_tree: Vec<(f32, usize)>,
}

impl<'a> MapRangeMax<'a> {
    fn new(map: &'a rbr_formats::fmod_studio::FmodMap, sorted: bool) -> Self {
        if !sorted || map.points.is_empty() {
            return Self {
                map,
                sorted: false,
                seg_size: 0,
                seg_tree: Vec::new(),
            };
        }
        let n = map.points.len();
        let seg_size = n.next_power_of_two();
        let mut seg_tree = vec![(f32::NEG_INFINITY, usize::MAX); seg_size * 2];
        for i in 0..n {
            // Skip interior shadowed knots of 3+ consecutive knots at the exact same x coordinate
            // (unreachable by `FmodMap::eval` at any float x).
            let shadowed = i > 0
                && i + 1 < n
                && map.points[i - 1].0 == map.points[i].0
                && map.points[i + 1].0 == map.points[i].0;
            let y = map.points[i].1;
            if !shadowed && y.is_finite() {
                seg_tree[seg_size + i] = (y, i);
            }
        }
        for i in (1..seg_size).rev() {
            let l = seg_tree[i * 2];
            let r = seg_tree[i * 2 + 1];
            seg_tree[i] = if l.0 >= r.0 { l } else { r };
        }
        Self {
            map,
            sorted: true,
            seg_size,
            seg_tree,
        }
    }

    fn query_idx_range(&self, lo: usize, hi: usize) -> (f32, Option<usize>) {
        if lo >= hi || self.seg_size == 0 {
            return (f32::NEG_INFINITY, None);
        }
        let mut l = lo + self.seg_size;
        let mut r = hi + self.seg_size;
        let mut best = (f32::NEG_INFINITY, usize::MAX);
        while l < r {
            if (l & 1) != 0 {
                if self.seg_tree[l].0 > best.0 {
                    best = self.seg_tree[l];
                }
                l += 1;
            }
            if (r & 1) != 0 {
                r -= 1;
                if self.seg_tree[r].0 > best.0 {
                    best = self.seg_tree[r];
                }
            }
            l >>= 1;
            r >>= 1;
        }
        (best.0, (best.1 < self.map.points.len()).then_some(best.1))
    }

    /// Returns a sound upper bound on `map.eval(y)` for `y in [ymin, ymax]` plus the winning
    /// knot index strictly inside `(ymin, ymax]` (or `[ymin, ymax]`), in `O(log M)` time.
    fn upper_bound_and_best_knot(&self, ymin: f32, ymax: f32) -> (f32, Option<usize>) {
        if !self.sorted {
            let mut best = self.map.eval(ymin).max(self.map.eval(ymax));
            let mut best_idx = None;
            for (i, &(mx, my)) in self.map.points.iter().enumerate() {
                if mx.is_finite() && mx >= ymin && mx <= ymax && my.is_finite() && my > best {
                    best = my;
                    best_idx = Some(i);
                }
            }
            return (best, best_idx);
        }
        let e_lo = self.map.eval_sorted(ymin);
        let e_hi = self.map.eval_sorted(ymax);
        let mut best_y = if e_lo.is_finite() { e_lo } else { f32::NEG_INFINITY };
        if e_hi.is_finite() {
            best_y = best_y.max(e_hi);
        }
        // Only knots with `mx > ymin` (plus rightmost knot at `ymin`, already captured by `e_lo`!)
        // can be approached from the left within `[ymin, ymax]`.
        let lo_idx = self.map.points.partition_point(|&(mx, _)| mx <= ymin);
        let hi_idx = self.map.points.partition_point(|&(mx, _)| mx <= ymax);
        let (q_y, q_idx) = self.query_idx_range(lo_idx, hi_idx);
        if q_y > best_y {
            (q_y, q_idx)
        } else {
            (best_y, q_idx)
        }
    }
}

/// Precomputed compact Pareto witness tables built ONCE at load time (`FmodDiscreteRuntime::from_graph`).
/// Guarantees `O(log P)` zero-allocation RT admission checks even on 512+ knot curves and 17+
/// plateau skylines while resolving mapped step boundaries, mapped same-parameter overlaps,
/// independent `gain_paths` mute gates, and coupled multi-parameter `(fade, dB)` cutoffs exactly.
#[derive(Debug, Clone, Default)]
struct LiveWitnessPlan {
    /// Active live parameters ordered by ascending skyline size so the largest skyline is ALWAYS
    /// processed last and queried unthinned via `Skyline2d::query_best_for_fixed`.
    active: [Option<LiveParam>; 4],
    active_count: usize,
    /// Unthinned 2D Pareto skylines `(x, fade, db)` per live parameter for instrument-level curves.
    param_skylines: [Skyline2d; 4],
    /// When `output_track.is_none() && !gain_paths.is_empty()`:
    /// independent per-`gain_path`, per-live-parameter 3D Pareto skylines `(x, fade, inst_db, path_db)`.
    path_skylines: Vec<[Vec<LivePathPoint>; 4]>,
    /// Additive fallback skyline when `active_count == 1` and multiple overlapping live
    /// `gain_paths` sum to cross `1e-5` when no single path alone clears `1e-5` (`MAPPED_ROUTE_SUM`).
    single_param_route_sum_skyline: Skyline2d,
}

type SegmentSig = Vec<(u8, u32, u32, u32, u32)>;

/// Exact normalized segment signature for a list of sorted curves over a base segment `(a, b)`.
/// Returns `Some(sig)` iff EVERY varying curve's active segment begins at `a` and ends at `b`,
/// meaning any other segment with the identical signature has the exact same `(fade, db)` image
/// up to affine reparameterization (eliminates `O(N_curve * N_map)` work on repeated opposing
/// mapped segments such as `extra_load opposing 512`).
fn compute_exact_segment_signature(
    curves: &[&CompiledBoundCurve],
    win_a: f32,
    win_b: f32,
    x_lo: f32,
    x_hi: f32,
) -> Option<SegmentSig> {
    if win_b - win_a < 1e-3 {
        return None;
    }
    let mut sig = Vec::with_capacity(curves.len());
    for c in curves {
        if !c.curve_sorted {
            return None;
        }
        let y_lo = c.eval_raw(x_lo);
        let y_hi = c.eval_raw(x_hi);
        if !y_lo.is_finite() || !y_hi.is_finite() {
            return None;
        }
        if y_lo == y_hi {
            sig.push((0u8, y_lo.to_bits(), 0, 0, 0));
        } else {
            let hi = c.inner.curve.points.partition_point(|p| p.x <= x_lo);
            if hi == 0 || hi >= c.inner.curve.points.len() {
                return None;
            }
            let p0 = c.inner.curve.points[hi - 1];
            let p1 = c.inner.curve.points[hi];
            if p0.x != win_a || p1.x != win_b {
                return None;
            }
            sig.push((
                1u8,
                p0.y.to_bits(),
                p1.y.to_bits(),
                p0.shape.to_bits(),
                p0.point_type,
            ));
        }
    }
    Some(sig)
}

/// Bisects `c.eval(x) <= thresh` vs `c.eval(x) > thresh` on a knot-free, map-knot-free monotone
/// interval `[x_lo, x_hi]` (works identically for BOTH mapped and unmapped curves).
fn bisect_compiled_curve_above(
    c: &CompiledBoundCurve,
    x_lo: f32,
    x_hi: f32,
    thresh: f32,
) -> (f32, f32) {
    if !x_lo.is_finite() || !x_hi.is_finite() || x_lo >= x_hi {
        return (x_lo, x_hi);
    }
    let y_lo = c.eval(x_lo);
    let y_hi = c.eval(x_hi);
    let increasing = y_hi >= y_lo;
    let mut a = x_lo;
    let mut b = x_hi;
    for _ in 0..48 {
        let mid = a + 0.5 * (b - a);
        if mid <= a || mid >= b {
            break;
        }
        let ym = c.eval(mid);
        let go_right = if increasing { ym <= thresh } else { ym > thresh };
        if go_right {
            a = mid;
        } else {
            b = mid;
        }
    }
    (a, b)
}

/// Inserts a point into a running 2D non-dominated Pareto skyline in place using EXACT zero-epsilon
/// dominance (maintaining `db` descending / `fade` strictly ascending, `O(skyline_size)` memory).
fn insert_running_skyline_2d(skyline: &mut Vec<LiveParetoPoint>, pt: LiveParetoPoint) {
    if !pt.x.is_finite() || !pt.fade.is_finite() || pt.fade <= 1e-5 || !pt.db.is_finite() {
        return;
    }
    let pos = skyline.partition_point(|q| q.db > pt.db);
    if pos > 0 && skyline[pos - 1].fade >= pt.fade {
        return;
    }
    if pos < skyline.len() && skyline[pos].db == pt.db && skyline[pos].fade >= pt.fade {
        return;
    }
    let mut rm_end = pos;
    while rm_end < skyline.len() && skyline[rm_end].fade <= pt.fade {
        rm_end += 1;
    }
    if rm_end > pos {
        skyline[pos] = pt;
        skyline.drain(pos + 1..rm_end);
    } else {
        skyline.insert(pos, pt);
    }
}

#[inline]
fn skyline_2d_dominates(skyline: &[LiveParetoPoint], fade_ub: f32, db_ub: f32) -> bool {
    // Exact zero-epsilon dominance (`EPS_DOMINANCE` — never prune near `1e-5` fade gate!).
    let hi = skyline.partition_point(|q| q.db >= db_ub);
    hi > 0 && skyline[hi - 1].fade >= fade_ub
}

#[inline]
fn skyline_3d_dominates(
    running: &[LivePathPoint],
    fade_ub: f32,
    inst_db_ub: f32,
    path_db_ub: f32,
) -> bool {
    running
        .iter()
        .any(|q| q.fade >= fade_ub && q.inst_db >= inst_db_ub && q.path_db >= path_db_ub)
}

/// Stack-only RT 2D Pareto DP state for instrument-level live parameters.
#[derive(Debug, Clone, Copy)]
struct RtParetoState {
    fade: f32,
    db: f32,
    coords: [f32; 4],
}

/// Stack-only RT 3D Pareto DP state for `gain_paths` routing (`common_db` and `path_db` separate!).
#[derive(Debug, Clone, Copy)]
struct RtPathState {
    fade: f32,
    inst_db: f32,
    path_db: f32,
    coords: [f32; 4],
}

fn prune_rt_pareto_states(buf: &mut [RtParetoState], len: usize) -> usize {
    if len <= 1 {
        return len;
    }
    buf[..len].sort_unstable_by(|a, b| b.db.total_cmp(&a.db).then_with(|| b.fade.total_cmp(&a.fade)));
    let mut nd = 0usize;
    let mut max_fade = f32::NEG_INFINITY;
    for i in 0..len {
        let s = buf[i];
        if s.fade > max_fade + 1e-7 {
            max_fade = s.fade;
            buf[nd] = s;
            nd += 1;
        }
    }
    if nd <= MAX_RT_DP_FRONTIER {
        return nd;
    }
    let mut best_all = 0usize;
    let mut best_all_val = f32::NEG_INFINITY;
    let mut best_above = None;
    let mut best_above_val = f32::NEG_INFINITY;
    for (i, s) in buf[..nd].iter().enumerate() {
        let val = s.fade * 10.0f32.powf(s.db.clamp(-160.0, 40.0) / 20.0);
        if val > best_all_val {
            best_all_val = val;
            best_all = i;
        }
        if s.db > -79.5 {
            let va = s.fade * db_to_linear(s.db.clamp(-80.0, 12.0));
            if va > best_above_val {
                best_above_val = va;
                best_above = Some(i);
            }
        }
    }
    let mut kept = [usize::MAX; MAX_RT_DP_FRONTIER];
    let mut klen = 0usize;
    let add_keep = |kept: &mut [usize; MAX_RT_DP_FRONTIER], klen: &mut usize, idx: usize| {
        if *klen < MAX_RT_DP_FRONTIER && !kept[..*klen].contains(&idx) {
            kept[*klen] = idx;
            *klen += 1;
        }
    };
    add_keep(&mut kept, &mut klen, 0);
    add_keep(&mut kept, &mut klen, nd - 1);
    add_keep(&mut kept, &mut klen, best_all);
    if let Some(ba) = best_above {
        add_keep(&mut kept, &mut klen, ba);
    }
    let rem = MAX_RT_DP_FRONTIER - klen;
    for s in 1..=rem {
        let idx = (s * (nd - 1)) / (rem + 1);
        add_keep(&mut kept, &mut klen, idx);
    }
    let mut scan = 0usize;
    while klen < MAX_RT_DP_FRONTIER && scan < nd {
        add_keep(&mut kept, &mut klen, scan);
        scan += 1;
    }
    kept[..klen].sort_unstable();
    for out_i in 0..klen {
        buf[out_i] = buf[kept[out_i]];
    }
    klen
}

fn prune_rt_path_states(buf: &mut [RtPathState], len: usize) -> usize {
    if len <= 1 {
        return len;
    }
    buf[..len].sort_unstable_by(|a, b| {
        b.inst_db
            .total_cmp(&a.inst_db)
            .then_with(|| b.path_db.total_cmp(&a.path_db))
            .then_with(|| b.fade.total_cmp(&a.fade))
    });
    let mut nd = 0usize;
    for i in 0..len {
        let s = buf[i];
        let dom = buf[..nd].iter().any(|q| {
            q.fade >= s.fade - 1e-7
                && q.inst_db >= s.inst_db - 1e-6
                && q.path_db >= s.path_db - 1e-6
        });
        if !dom {
            buf[nd] = s;
            nd += 1;
        }
    }
    if nd <= MAX_RT_DP_FRONTIER {
        return nd;
    }
    let mut kept = [usize::MAX; MAX_RT_DP_FRONTIER];
    let mut klen = 0usize;
    let add_keep = |kept: &mut [usize; MAX_RT_DP_FRONTIER], klen: &mut usize, idx: usize| {
        if *klen < MAX_RT_DP_FRONTIER && !kept[..*klen].contains(&idx) {
            kept[*klen] = idx;
            *klen += 1;
        }
    };
    let mut best_of = |score: fn(&RtPathState) -> f32| {
        if let Some((idx, _)) = buf[..nd]
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| score(a).total_cmp(&score(b)))
        {
            add_keep(&mut kept, &mut klen, idx);
        }
    };
    best_of(|s| s.inst_db);
    best_of(|s| s.path_db);
    best_of(|s| s.fade);
    best_of(|s| s.inst_db + s.path_db);
    best_of(|s| s.fade * 10.0f32.powf((s.inst_db + s.path_db).clamp(-160.0, 40.0) / 20.0));
    let rem = MAX_RT_DP_FRONTIER - klen;
    for s in 1..=rem {
        let idx = (s * (nd - 1)) / (rem + 1);
        add_keep(&mut kept, &mut klen, idx);
    }
    let mut scan = 0usize;
    while klen < MAX_RT_DP_FRONTIER && scan < nd {
        add_keep(&mut kept, &mut klen, scan);
        scan += 1;
    }
    kept[..klen].sort_unstable();
    for out_i in 0..klen {
        buf[out_i] = buf[kept[out_i]];
    }
    klen
}

impl DiscreteRuntimeInstrument {
    /// Builds the load-time `LiveWitnessPlan` (OFF the RT thread) using per-segment branch-and-bound
    /// dominance pruning + `O(log M)` map range-max queries + streaming Pareto updates (`O(skyline)`
    /// peak scratch memory — closes Sol R8 #1/#2/#3/#4).
    fn build_live_witness_plan(
        fade_curves: &[CompiledBoundCurve],
        volume_db_curves: &[CompiledBoundCurve],
        gain_paths: &[CompiledGainPath],
        output_track: Option<usize>,
        has_authored_routing: bool,
    ) -> LiveWitnessPlan {
        let mut plan = LiveWitnessPlan::default();
        if output_track.is_none() && gain_paths.is_empty() && has_authored_routing {
            return plan;
        }
        for lp in LiveParam::ALL {
            let referenced = fade_curves
                .iter()
                .chain(volume_db_curves)
                .any(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                || gain_paths.iter().any(|gp| {
                    gp.volume_db_curves
                        .iter()
                        .any(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                });
            if referenced {
                plan.active[plan.active_count] = Some(lp);
                plan.active_count += 1;
            }
        }
        if plan.active_count == 0 {
            return plan;
        }

        // Collect base curve-knot breakpoints ONLY (never globally expanding `N_curve * N_map`!).
        let build_base_bps = |lp: LiveParam| -> Vec<f32> {
            let (x_min, x_max) = lp.range();
            let mut bps = vec![x_min, x_max];
            let mut push_knots = |c: &CompiledBoundCurve| {
                if LiveParam::from_name(c.param_name()) != Some(lp) {
                    return;
                }
                for pt in &c.inner.curve.points {
                    if pt.x.is_finite() && pt.x > x_min && pt.x < x_max {
                        bps.push(pt.x);
                    }
                }
            };
            for c in fade_curves.iter().chain(volume_db_curves) {
                push_knots(c);
            }
            for gp in gain_paths {
                for c in &gp.volume_db_curves {
                    push_knots(c);
                }
            }
            bps.sort_unstable_by(f32::total_cmp);
            bps.dedup();
            bps
        };

        // Helper: solve the unthinned 2D Pareto skyline `(x, fade, db)` for instrument-level live
        // curves on `lp`, streaming per base curve segment with branch-and-bound pruning.
        let solve_inst_skyline = |lp: LiveParam, base_bps: &[f32]| -> Skyline2d {
            let fades: Vec<&CompiledBoundCurve> = fade_curves
                .iter()
                .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                .collect();
            let vols: Vec<&CompiledBoundCurve> = volume_db_curves
                .iter()
                .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                .collect();
            let fade_rmqs: Vec<Option<MapRangeMax<'_>>> = fades
                .iter()
                .map(|c| c.inner.map.as_ref().map(|m| MapRangeMax::new(m, c.map_sorted)))
                .collect();
            let vol_rmqs: Vec<Option<MapRangeMax<'_>>> = vols
                .iter()
                .map(|c| c.inner.map.as_ref().map(|m| MapRangeMax::new(m, c.map_sorted)))
                .collect();

            let eval_pair = |x: f32| -> Option<LiveParetoPoint> {
                let mut fade = 1.0f32;
                for fc in &fades {
                    fade *= sanitize_f32(fc.eval(x), 0.0).clamp(0.0, 1.0);
                    if fade <= 1e-5 {
                        return None;
                    }
                }
                let mut db = 0.0f32;
                for vc in &vols {
                    let v = sanitize_f32(vc.eval(x), -80.0);
                    if v <= -79.5 {
                        return None;
                    }
                    db += v;
                }
                Some(LiveParetoPoint { x, fade, db })
            };

            let mut running: Vec<LiveParetoPoint> = Vec::with_capacity(32);
            for &bp in base_bps {
                if let Some(pt) = eval_pair(bp) {
                    insert_running_skyline_2d(&mut running, pt);
                }
            }

            let mut seg_bps: Vec<f32> = Vec::new();
            let mut seen_sigs: HashSet<SegmentSig> = HashSet::new();
            let all_curves_for_sig: Vec<&CompiledBoundCurve> =
                fades.iter().chain(&vols).copied().collect();
            let has_fade = !fades.is_empty();
            let has_db = !vols.is_empty();
            let all_sorted = fades.iter().chain(&vols).all(|c| c.curve_sorted);

            for win in base_bps.windows(2) {
                let x_lo = next_up_f32(win[0]);
                let x_hi = next_down_f32(win[1]);
                if x_lo > x_hi {
                    continue;
                }
                if all_sorted
                    && let Some(sig) = compute_exact_segment_signature(
                        &all_curves_for_sig,
                        win[0],
                        win[1],
                        x_lo,
                        x_hi,
                    )
                    && !seen_sigs.insert(sig)
                {
                    continue;
                }

                // Compute exact sound per-segment upper bound `(fade_ub, db_ub)` in `O(curves * log M)`
                // AND count how many curves actually vary on `(x_lo, x_hi)`.
                let mut fade_ub = 1.0f32;
                let mut db_ub = 0.0f32;
                let mut dead = false;
                let mut varying_count = 0usize;
                let mut single_varying_map_knot: Option<(&CompiledBoundCurve, f32, f32)> = None;

                if all_sorted {
                    for (ci, fc) in fades.iter().enumerate() {
                        let y_lo = fc.eval_raw(x_lo);
                        let y_hi = fc.eval_raw(x_hi);
                        if !y_lo.is_finite() || !y_hi.is_finite() {
                            dead = true;
                            break;
                        }
                        let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                        let (ub, best_k) = match &fade_rmqs[ci] {
                            Some(rmq) if ymin < ymax => rmq.upper_bound_and_best_knot(ymin, ymax),
                            _ => (fc.eval(x_lo).max(fc.eval(x_hi)), None),
                        };
                        let ubc = sanitize_f32(ub, 0.0).clamp(0.0, 1.0);
                        fade_ub *= ubc;
                        if fade_ub <= 1e-5 {
                            dead = true;
                            break;
                        }
                        if ymin < ymax {
                            varying_count += 1;
                            if varying_count == 1
                                && let Some(m) = &fc.inner.map
                                && let Some(ki) = best_k
                            {
                                single_varying_map_knot = Some((fc, m.points[ki].0, ub));
                            }
                        }
                    }
                    if !dead {
                        for (ci, vc) in vols.iter().enumerate() {
                            let y_lo = vc.eval_raw(x_lo);
                            let y_hi = vc.eval_raw(x_hi);
                            if !y_lo.is_finite() || !y_hi.is_finite() {
                                dead = true;
                                break;
                            }
                            let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                            let (ub, best_k) = match &vol_rmqs[ci] {
                                Some(rmq) if ymin < ymax => {
                                    rmq.upper_bound_and_best_knot(ymin, ymax)
                                }
                                _ => (vc.eval(x_lo).max(vc.eval(x_hi)), None),
                            };
                            let ubc = sanitize_f32(ub, -80.0);
                            if ubc <= -79.5 {
                                dead = true;
                                break;
                            }
                            db_ub += ubc;
                            if ymin < ymax {
                                varying_count += 1;
                                if varying_count == 1
                                    && let Some(m) = &vc.inner.map
                                    && let Some(ki) = best_k
                                {
                                    single_varying_map_knot = Some((vc, m.points[ki].0, ub));
                                }
                            }
                        }
                    }
                    if dead || skyline_2d_dominates(&running, fade_ub, db_ub) {
                        continue;
                    }
                } else {
                    varying_count = fades.len() + vols.len();
                }

                // Always sample segment endpoints `x_lo`, `x_hi`.
                for x in [x_lo, x_hi] {
                    if let Some(pt) = eval_pair(x) {
                        insert_running_skyline_2d(&mut running, pt);
                    }
                }
                if all_sorted && skyline_2d_dominates(&running, fade_ub, db_ub) {
                    continue;
                }

                // Single-varying-curve fast path (closes Sol R8 #1 `512 CURV x 512 MAP` in ~0.1 ms!):
                // only bisect the single winning map knot `mx` (both lower & upper edges) instead of
                // all `M` map knots!
                if all_sorted && varying_count <= 1 {
                    if let Some((vc, mx, _)) = single_varying_map_knot {
                        let (al, bl) = vc.bisect_lower_raw(x_lo, x_hi, mx);
                        let (au, bu) = vc.bisect_upper_raw(x_lo, x_hi, mx);
                        for x in [
                            next_down_f32(al).max(x_lo),
                            al,
                            bl,
                            next_up_f32(bl).min(x_hi),
                            next_down_f32(au).max(x_lo),
                            au,
                            bu,
                            next_up_f32(bu).min(x_hi),
                        ] {
                            if let Some(pt) = eval_pair(x) {
                                insert_running_skyline_2d(&mut running, pt);
                            }
                        }
                        if skyline_2d_dominates(&running, fade_ub, db_ub) {
                            continue;
                        }
                    }
                    // If the winning knot wasn't reachable to `ub` (e.g. a narrow ramp right below
                    // a step at `ymax` where `al` is slightly below `ub`), also check `ymin`/`ymax`
                    // map knots if any map exists on the single varying curve!
                    if let Some((vc, _, _)) = single_varying_map_knot
                        && let Some(m) = &vc.inner.map
                    {
                        let y_lo = vc.eval_raw(x_lo);
                        let y_hi = vc.eval_raw(x_hi);
                        let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                        // Probe top local peaks of `m` in `[ymin, ymax]` (bounded scan).
                        for (mi, &(mx, my)) in m.points.iter().enumerate() {
                            if !mx.is_finite() || !my.is_finite() || mx < ymin || mx > ymax {
                                continue;
                            }
                            let is_local_peak = (mi == 0 || m.points[mi - 1].1 <= my)
                                && (mi + 1 >= m.points.len() || m.points[mi + 1].1 <= my);
                            if !is_local_peak {
                                continue;
                            }
                            let (al, bl) = vc.bisect_lower_raw(x_lo, x_hi, mx);
                            let (au, bu) = vc.bisect_upper_raw(x_lo, x_hi, mx);
                            for x in [
                                next_down_f32(al).max(x_lo),
                                al,
                                bl,
                                next_up_f32(bl).min(x_hi),
                                next_down_f32(au).max(x_lo),
                                au,
                                bu,
                                next_up_f32(bu).min(x_hi),
                            ] {
                                if let Some(pt) = eval_pair(x) {
                                    insert_running_skyline_2d(&mut running, pt);
                                }
                            }
                            if skyline_2d_dominates(&running, fade_ub, db_ub) {
                                break;
                            }
                        }
                    }
                    continue;
                }

                // Multi-varying-curve segment (e.g. Sol R7 #4 opposing mapped fades/dB curves!):
                // Partition ONLY this single base segment in reused local `seg_bps` (bounded memory!).
                seg_bps.clear();
                seg_bps.push(x_lo);
                seg_bps.push(x_hi);
                for c in fades.iter().chain(&vols) {
                    let Some(m) = &c.inner.map else {
                        continue;
                    };
                    let y_lo = c.eval_raw(x_lo);
                    let y_hi = c.eval_raw(x_hi);
                    if !y_lo.is_finite() || !y_hi.is_finite() {
                        continue;
                    }
                    let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                    if ymin < ymax {
                        for &(mx, _) in &m.points {
                            if mx.is_finite() && mx >= ymin && mx <= ymax {
                                let (al, bl) = c.bisect_lower_raw(x_lo, x_hi, mx);
                                let (au, bu) = c.bisect_upper_raw(x_lo, x_hi, mx);
                                seg_bps.push(al);
                                seg_bps.push(bl);
                                seg_bps.push(au);
                                seg_bps.push(bu);
                            }
                        }
                    }
                }
                seg_bps.sort_unstable_by(f32::total_cmp);
                seg_bps.dedup();

                for &sx in &seg_bps {
                    if let Some(pt) = eval_pair(sx) {
                        insert_running_skyline_2d(&mut running, pt);
                    }
                }
                for swin in seg_bps.windows(2) {
                    let s_lo = next_up_f32(swin[0]);
                    let s_hi = next_down_f32(swin[1]);
                    if s_lo > s_hi {
                        continue;
                    }
                    // On `(s_lo, s_hi)` EVERY curve (mapped AND unmapped!) is continuous & monotone!
                    let mut ov_lo = s_lo;
                    let mut ov_hi = s_hi;
                    let mut sub_dead = false;
                    let mut s_fade_ub = 1.0f32;
                    let mut s_db_ub = 0.0f32;
                    for fc in &fades {
                        let yl = fc.eval(s_lo);
                        let yh = fc.eval(s_hi);
                        if !yl.is_finite() || !yh.is_finite() || (yl <= 1e-5 && yh <= 1e-5) {
                            sub_dead = true;
                            break;
                        }
                        s_fade_ub *= yl.max(yh).clamp(0.0, 1.0);
                        if yl <= 1e-5 && yh > 1e-5 {
                            let (a, _) = bisect_compiled_curve_above(fc, s_lo, s_hi, 1e-5);
                            ov_lo = ov_lo.max(a);
                        } else if yl > 1e-5 && yh <= 1e-5 {
                            let (_, b) = bisect_compiled_curve_above(fc, s_lo, s_hi, 1e-5);
                            ov_hi = ov_hi.min(b);
                        }
                    }
                    if !sub_dead {
                        for vc in &vols {
                            let yl = vc.eval(s_lo);
                            let yh = vc.eval(s_hi);
                            if !yl.is_finite() || !yh.is_finite() || (yl <= -79.5 && yh <= -79.5) {
                                sub_dead = true;
                                break;
                            }
                            s_db_ub += yl.max(yh);
                            if yl <= -79.5 && yh > -79.5 {
                                let (a, _) = bisect_compiled_curve_above(vc, s_lo, s_hi, -79.5);
                                ov_lo = ov_lo.max(a);
                            } else if yl > -79.5 && yh <= -79.5 {
                                let (_, b) = bisect_compiled_curve_above(vc, s_lo, s_hi, -79.5);
                                ov_hi = ov_hi.min(b);
                            }
                        }
                    }
                    if sub_dead
                        || ov_lo > ov_hi
                        || (all_sorted && skyline_2d_dominates(&running, s_fade_ub, s_db_ub))
                    {
                        continue;
                    }
                    let span = ov_hi - ov_lo;
                    for k in 0..=8usize {
                        let gx = if k == 0 {
                            ov_lo
                        } else if k == 8 {
                            ov_hi
                        } else {
                            ov_lo + span * (k as f32 / 8.0)
                        };
                        if let Some(pt) = eval_pair(gx) {
                            insert_running_skyline_2d(&mut running, pt);
                        }
                    }
                    let mut refine_obj = |obj: fn(LiveParetoPoint) -> f32| {
                        const INV_PHI: f32 = 0.618_034;
                        let mut gl = ov_lo;
                        let mut gr = ov_hi;
                        let mut c1 = gr - (gr - gl) * INV_PHI;
                        let mut c2 = gl + (gr - gl) * INV_PHI;
                        let eval_o = |x: f32, run: &mut Vec<LiveParetoPoint>| -> f32 {
                            match eval_pair(x) {
                                Some(pt) => {
                                    insert_running_skyline_2d(run, pt);
                                    obj(pt)
                                }
                                None => f32::NEG_INFINITY,
                            }
                        };
                        let mut s1 = eval_o(c1, &mut running);
                        let mut s2 = eval_o(c2, &mut running);
                        for _ in 0..14 {
                            if (gr - gl) <= 1e-6 * gl.abs().max(gr.abs()).max(1.0) {
                                break;
                            }
                            if s1 < s2 {
                                gl = c1;
                                c1 = c2;
                                s1 = s2;
                                c2 = gl + (gr - gl) * INV_PHI;
                                s2 = eval_o(c2, &mut running);
                            } else {
                                gr = c2;
                                c2 = c1;
                                s2 = s1;
                                c1 = gr - (gr - gl) * INV_PHI;
                                s1 = eval_o(c1, &mut running);
                            }
                        }
                    };
                    if has_fade {
                        refine_obj(|pt| pt.fade);
                    }
                    if has_db {
                        refine_obj(|pt| pt.db);
                    }
                    if has_fade && has_db {
                        refine_obj(|pt| pt.fade * 10.0f32.powf(pt.db.clamp(-160.0, 40.0) / 20.0));
                    }
                }
            }
            Skyline2d::from_points(running)
        };

        // Helper: solve the independent 3D Pareto skyline `(x, fade, inst_db, path_db)` for one
        // `gain_paths[pi]` on `lp` (keeps `inst_db` and `path_db` separate so their independent
        // `-79.5 dB` mute gates never mask each other — closes Sol R8 #2a & #2b!).
        let solve_path_skyline_3d =
            |lp: LiveParam, base_bps: &[f32], pi: usize| -> Vec<LivePathPoint> {
                let path = &gain_paths[pi];
                if path.base_volume_db <= -79.5 {
                    return Vec::new();
                }
                let fades: Vec<&CompiledBoundCurve> = fade_curves
                    .iter()
                    .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                    .collect();
                let inst_vols: Vec<&CompiledBoundCurve> = volume_db_curves
                    .iter()
                    .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                    .collect();
                let path_vols: Vec<&CompiledBoundCurve> = path
                    .volume_db_curves
                    .iter()
                    .filter(|c| LiveParam::from_name(c.param_name()) == Some(lp))
                    .collect();

                let fade_rmqs: Vec<Option<MapRangeMax<'_>>> = fades
                    .iter()
                    .map(|c| c.inner.map.as_ref().map(|m| MapRangeMax::new(m, c.map_sorted)))
                    .collect();
                let inst_rmqs: Vec<Option<MapRangeMax<'_>>> = inst_vols
                    .iter()
                    .map(|c| c.inner.map.as_ref().map(|m| MapRangeMax::new(m, c.map_sorted)))
                    .collect();
                let path_rmqs: Vec<Option<MapRangeMax<'_>>> = path_vols
                    .iter()
                    .map(|c| c.inner.map.as_ref().map(|m| MapRangeMax::new(m, c.map_sorted)))
                    .collect();

                let eval_3d = |x: f32| -> Option<LivePathPoint> {
                    let mut fade = 1.0f32;
                    for fc in &fades {
                        fade *= sanitize_f32(fc.eval(x), 0.0).clamp(0.0, 1.0);
                        if fade <= 1e-5 {
                            return None;
                        }
                    }
                    let mut inst_db = 0.0f32;
                    for vc in &inst_vols {
                        let v = sanitize_f32(vc.eval(x), -80.0);
                        if v <= -79.5 {
                            return None;
                        }
                        inst_db += v;
                    }
                    let mut path_db = 0.0f32;
                    for vc in &path_vols {
                        let v = sanitize_f32(vc.eval(x), -80.0);
                        if v <= -79.5 {
                            return None;
                        }
                        path_db += v;
                    }
                    Some(LivePathPoint {
                        x,
                        fade,
                        inst_db,
                        path_db,
                    })
                };

                let mut running: Vec<LivePathPoint> = Vec::with_capacity(32);
                let push_3d = |run: &mut Vec<LivePathPoint>, pt: LivePathPoint| {
                    // Exact zero-epsilon dominance (`EPS_DOMINANCE`).
                    if run
                        .iter()
                        .any(|q| q.fade >= pt.fade && q.inst_db >= pt.inst_db && q.path_db >= pt.path_db)
                    {
                        return;
                    }
                    run.retain(|q| {
                        !(pt.fade >= q.fade && pt.inst_db >= q.inst_db && pt.path_db >= q.path_db)
                    });
                    run.push(pt);
                };
                for &bp in base_bps {
                    if let Some(pt) = eval_3d(bp) {
                        push_3d(&mut running, pt);
                    }
                }
                let mut seg_bps: Vec<f32> = Vec::new();
                let mut seen_sigs: HashSet<SegmentSig> = HashSet::new();
                let all_curves_for_sig: Vec<&CompiledBoundCurve> = fades
                    .iter()
                    .chain(&inst_vols)
                    .chain(&path_vols)
                    .copied()
                    .collect();
                let all_sorted = all_curves_for_sig.iter().all(|c| c.curve_sorted);
                let has_fade = !fades.is_empty();
                let has_inst_db = !inst_vols.is_empty();
                let has_path_db = !path_vols.is_empty();

                for win in base_bps.windows(2) {
                    let x_lo = next_up_f32(win[0]);
                    let x_hi = next_down_f32(win[1]);
                    if x_lo > x_hi {
                        continue;
                    }
                    if all_sorted
                        && let Some(sig) = compute_exact_segment_signature(
                            &all_curves_for_sig,
                            win[0],
                            win[1],
                            x_lo,
                            x_hi,
                        )
                        && !seen_sigs.insert(sig)
                    {
                        continue;
                    }

                    // Exact sound 3D upper bound `(fade_ub, inst_db_ub, path_db_ub)` + single-varying
                    // fast path (closes `extra_load.rs path 512`!).
                    let mut fade_ub = 1.0f32;
                    let mut inst_db_ub = 0.0f32;
                    let mut path_db_ub = 0.0f32;
                    let mut dead = false;
                    let mut varying_count = 0usize;
                    let mut single_varying_map_knot: Option<(&CompiledBoundCurve, f32)> = None;

                    if all_sorted {
                        for (ci, fc) in fades.iter().enumerate() {
                            let y_lo = fc.eval_raw(x_lo);
                            let y_hi = fc.eval_raw(x_hi);
                            if !y_lo.is_finite() || !y_hi.is_finite() {
                                dead = true;
                                break;
                            }
                            let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                            let (ub, best_k) = match &fade_rmqs[ci] {
                                Some(rmq) if ymin < ymax => rmq.upper_bound_and_best_knot(ymin, ymax),
                                _ => (fc.eval(x_lo).max(fc.eval(x_hi)), None),
                            };
                            fade_ub *= sanitize_f32(ub, 0.0).clamp(0.0, 1.0);
                            if fade_ub <= 1e-5 {
                                dead = true;
                                break;
                            }
                            if ymin < ymax {
                                varying_count += 1;
                                if varying_count == 1
                                    && let Some(m) = &fc.inner.map
                                    && let Some(ki) = best_k
                                {
                                    single_varying_map_knot = Some((fc, m.points[ki].0));
                                }
                            }
                        }
                        if !dead {
                            for (ci, vc) in inst_vols.iter().enumerate() {
                                let y_lo = vc.eval_raw(x_lo);
                                let y_hi = vc.eval_raw(x_hi);
                                if !y_lo.is_finite() || !y_hi.is_finite() {
                                    dead = true;
                                    break;
                                }
                                let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                                let (ub, best_k) = match &inst_rmqs[ci] {
                                    Some(rmq) if ymin < ymax => {
                                        rmq.upper_bound_and_best_knot(ymin, ymax)
                                    }
                                    _ => (vc.eval(x_lo).max(vc.eval(x_hi)), None),
                                };
                                let ubc = sanitize_f32(ub, -80.0);
                                if ubc <= -79.5 {
                                    dead = true;
                                    break;
                                }
                                inst_db_ub += ubc;
                                if ymin < ymax {
                                    varying_count += 1;
                                    if varying_count == 1
                                        && let Some(m) = &vc.inner.map
                                        && let Some(ki) = best_k
                                    {
                                        single_varying_map_knot = Some((vc, m.points[ki].0));
                                    }
                                }
                            }
                        }
                        if !dead {
                            for (ci, vc) in path_vols.iter().enumerate() {
                                let y_lo = vc.eval_raw(x_lo);
                                let y_hi = vc.eval_raw(x_hi);
                                if !y_lo.is_finite() || !y_hi.is_finite() {
                                    dead = true;
                                    break;
                                }
                                let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                                let (ub, best_k) = match &path_rmqs[ci] {
                                    Some(rmq) if ymin < ymax => {
                                        rmq.upper_bound_and_best_knot(ymin, ymax)
                                    }
                                    _ => (vc.eval(x_lo).max(vc.eval(x_hi)), None),
                                };
                                let ubc = sanitize_f32(ub, -80.0);
                                if ubc <= -79.5 {
                                    dead = true;
                                    break;
                                }
                                path_db_ub += ubc;
                                if ymin < ymax {
                                    varying_count += 1;
                                    if varying_count == 1
                                        && let Some(m) = &vc.inner.map
                                        && let Some(ki) = best_k
                                    {
                                        single_varying_map_knot = Some((vc, m.points[ki].0));
                                    }
                                }
                            }
                        }
                        if dead || skyline_3d_dominates(&running, fade_ub, inst_db_ub, path_db_ub) {
                            continue;
                        }
                    } else {
                        varying_count = all_curves_for_sig.len();
                    }

                    for x in [x_lo, x_hi] {
                        if let Some(pt) = eval_3d(x) {
                            push_3d(&mut running, pt);
                        }
                    }
                    if all_sorted && skyline_3d_dominates(&running, fade_ub, inst_db_ub, path_db_ub) {
                        continue;
                    }

                    if all_sorted && varying_count <= 1 {
                        if let Some((vc, mx)) = single_varying_map_knot {
                            let (al, bl) = vc.bisect_lower_raw(x_lo, x_hi, mx);
                            let (au, bu) = vc.bisect_upper_raw(x_lo, x_hi, mx);
                            for x in [
                                next_down_f32(al).max(x_lo),
                                al,
                                bl,
                                next_up_f32(bl).min(x_hi),
                                next_down_f32(au).max(x_lo),
                                au,
                                bu,
                                next_up_f32(bu).min(x_hi),
                            ] {
                                if let Some(pt) = eval_3d(x) {
                                    push_3d(&mut running, pt);
                                }
                            }
                            if skyline_3d_dominates(&running, fade_ub, inst_db_ub, path_db_ub) {
                                continue;
                            }
                            if let Some(m) = &vc.inner.map {
                                let y_lo = vc.eval_raw(x_lo);
                                let y_hi = vc.eval_raw(x_hi);
                                let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                                for (mi, &(pmx, pmy)) in m.points.iter().enumerate() {
                                    if !pmx.is_finite() || !pmy.is_finite() || pmx < ymin || pmx > ymax {
                                        continue;
                                    }
                                    let is_local_peak = (mi == 0 || m.points[mi - 1].1 <= pmy)
                                        && (mi + 1 >= m.points.len() || m.points[mi + 1].1 <= pmy);
                                    if !is_local_peak {
                                        continue;
                                    }
                                    let (al, bl) = vc.bisect_lower_raw(x_lo, x_hi, pmx);
                                    let (au, bu) = vc.bisect_upper_raw(x_lo, x_hi, pmx);
                                    for x in [
                                        next_down_f32(al).max(x_lo),
                                        al,
                                        bl,
                                        next_up_f32(bl).min(x_hi),
                                        next_down_f32(au).max(x_lo),
                                        au,
                                        bu,
                                        next_up_f32(bu).min(x_hi),
                                    ] {
                                        if let Some(pt) = eval_3d(x) {
                                            push_3d(&mut running, pt);
                                        }
                                    }
                                    if skyline_3d_dominates(&running, fade_ub, inst_db_ub, path_db_ub) {
                                        break;
                                    }
                                }
                            }
                        }
                        continue;
                    }

                    seg_bps.clear();
                    seg_bps.push(x_lo);
                    seg_bps.push(x_hi);
                    for c in &all_curves_for_sig {
                        let Some(m) = &c.inner.map else {
                            continue;
                        };
                        let y_lo = c.eval_raw(x_lo);
                        let y_hi = c.eval_raw(x_hi);
                        if !y_lo.is_finite() || !y_hi.is_finite() {
                            continue;
                        }
                        let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                        if ymin < ymax {
                            for &(mx, _) in &m.points {
                                if mx.is_finite() && mx >= ymin && mx <= ymax {
                                    let (al, bl) = c.bisect_lower_raw(x_lo, x_hi, mx);
                                    let (au, bu) = c.bisect_upper_raw(x_lo, x_hi, mx);
                                    seg_bps.push(al);
                                    seg_bps.push(bl);
                                    seg_bps.push(au);
                                    seg_bps.push(bu);
                                }
                            }
                        }
                    }
                    seg_bps.sort_unstable_by(f32::total_cmp);
                    seg_bps.dedup();
                    for &sx in &seg_bps {
                        if let Some(pt) = eval_3d(sx) {
                            push_3d(&mut running, pt);
                        }
                    }
                    for swin in seg_bps.windows(2) {
                        let s_lo = next_up_f32(swin[0]);
                        let s_hi = next_down_f32(swin[1]);
                        if s_lo > s_hi {
                            continue;
                        }
                        let mut ov_lo = s_lo;
                        let mut ov_hi = s_hi;
                        let mut sub_dead = false;
                        for fc in &fades {
                            let yl = fc.eval(s_lo);
                            let yh = fc.eval(s_hi);
                            if !yl.is_finite() || !yh.is_finite() || (yl <= 1e-5 && yh <= 1e-5) {
                                sub_dead = true;
                                break;
                            }
                            if yl <= 1e-5 && yh > 1e-5 {
                                let (a, _) = bisect_compiled_curve_above(fc, s_lo, s_hi, 1e-5);
                                ov_lo = ov_lo.max(a);
                            } else if yl > 1e-5 && yh <= 1e-5 {
                                let (_, b) = bisect_compiled_curve_above(fc, s_lo, s_hi, 1e-5);
                                ov_hi = ov_hi.min(b);
                            }
                        }
                        if !sub_dead {
                            for vc in inst_vols.iter().chain(&path_vols) {
                                let yl = vc.eval(s_lo);
                                let yh = vc.eval(s_hi);
                                if !yl.is_finite() || !yh.is_finite() || (yl <= -79.5 && yh <= -79.5)
                                {
                                    sub_dead = true;
                                    break;
                                }
                                if yl <= -79.5 && yh > -79.5 {
                                    let (a, _) = bisect_compiled_curve_above(vc, s_lo, s_hi, -79.5);
                                    ov_lo = ov_lo.max(a);
                                } else if yl > -79.5 && yh <= -79.5 {
                                    let (_, b) = bisect_compiled_curve_above(vc, s_lo, s_hi, -79.5);
                                    ov_hi = ov_hi.min(b);
                                }
                            }
                        }
                        if sub_dead || ov_lo > ov_hi {
                            continue;
                        }
                        let span = ov_hi - ov_lo;
                        for k in 0..=8usize {
                            let gx = if k == 0 {
                                ov_lo
                            } else if k == 8 {
                                ov_hi
                            } else {
                                ov_lo + span * (k as f32 / 8.0)
                            };
                            if let Some(pt) = eval_3d(gx) {
                                push_3d(&mut running, pt);
                            }
                        }
                        // 14-step golden-section refinement captures interior smooth trade-offs
                        // between fade, inst_db, and path_db (closes Sol R9 `ROUTE_INTERIOR`!).
                        let mut refine_3d = |obj: fn(LivePathPoint) -> f32| {
                            const INV_PHI: f32 = 0.618_034;
                            let mut gl = ov_lo;
                            let mut gr = ov_hi;
                            let mut c1 = gr - (gr - gl) * INV_PHI;
                            let mut c2 = gl + (gr - gl) * INV_PHI;
                            let eval_o = |x: f32, run: &mut Vec<LivePathPoint>| -> f32 {
                                match eval_3d(x) {
                                    Some(pt) => {
                                        push_3d(run, pt);
                                        obj(pt)
                                    }
                                    None => f32::NEG_INFINITY,
                                }
                            };
                            let mut s1 = eval_o(c1, &mut running);
                            let mut s2 = eval_o(c2, &mut running);
                            for _ in 0..14 {
                                if (gr - gl) <= 1e-6 * gl.abs().max(gr.abs()).max(1.0) {
                                    break;
                                }
                                if s1 < s2 {
                                    gl = c1;
                                    c1 = c2;
                                    s1 = s2;
                                    c2 = gl + (gr - gl) * INV_PHI;
                                    s2 = eval_o(c2, &mut running);
                                } else {
                                    gr = c2;
                                    c2 = c1;
                                    s2 = s1;
                                    c1 = gr - (gr - gl) * INV_PHI;
                                    s1 = eval_o(c1, &mut running);
                                }
                            }
                        };
                        if has_fade {
                            refine_3d(|pt| pt.fade);
                        }
                        if has_inst_db {
                            refine_3d(|pt| pt.inst_db);
                        }
                        if has_path_db {
                            refine_3d(|pt| pt.path_db);
                        }
                        if (has_fade && (has_inst_db || has_path_db)) || (has_inst_db && has_path_db)
                        {
                            refine_3d(|pt| {
                                pt.fade * 10.0f32.powf((pt.inst_db + pt.path_db).clamp(-160.0, 40.0) / 20.0)
                            });
                        }
                    }
                    if running.len() > MAX_PATH_3D_POINTS * 2 {
                        running = prune_3d_pareto(running, MAX_PATH_3D_POINTS);
                    }
                }
                prune_3d_pareto(running, MAX_PATH_3D_POINTS)
            };

        let mut base_bps: [Vec<f32>; 4] = Default::default();
        for lp in plan.active.into_iter().take(plan.active_count).flatten() {
            let bps = build_base_bps(lp);
            plan.param_skylines[lp.index()] = solve_inst_skyline(lp, &bps);
            base_bps[lp.index()] = bps;
        }

        // Order `plan.active[..active_count]` by ascending `param_skylines[lp].len()` so the
        // LARGEST skyline is ALWAYS scheduled last and queried unthinned via `O(log P)` seg-tree!
        let active_n = plan.active_count;
        plan.active[..active_n].sort_by_key(|opt| {
            opt.map_or(usize::MAX, |lp| plan.param_skylines[lp.index()].len())
        });

        if output_track.is_none() && !gain_paths.is_empty() {
            plan.path_skylines = Vec::with_capacity(gain_paths.len());
            for pi in 0..gain_paths.len() {
                let mut per_lp: [Vec<LivePathPoint>; 4] = Default::default();
                for lp in plan.active.into_iter().take(active_n).flatten() {
                    per_lp[lp.index()] = solve_path_skyline_3d(lp, &base_bps[lp.index()], pi);
                }
                plan.path_skylines.push(per_lp);
            }
            // Additive multi-path sum witnesses for `active_count == 1 && gain_paths.len() >= 2`:
            // checked AFTER independent per-path skylines so a fixed-muted route can never suppress
            // an independently audible live route (Sol R8 #2a).
            if active_n == 1
                && gain_paths.len() >= 2
                && let Some(lp) = plan.active[0]
            {
                let bps = &base_bps[lp.index()];
                let mut sum_running: Vec<LiveParetoPoint> = Vec::new();
                let eval_sum = |x: f32| -> Option<LiveParetoPoint> {
                    let mut fade = 1.0f32;
                    for fc in fade_curves {
                        if LiveParam::from_name(fc.param_name()) == Some(lp) {
                            fade *= sanitize_f32(fc.eval(x), 0.0).clamp(0.0, 1.0);
                            if fade <= 1e-5 {
                                return None;
                            }
                        }
                    }
                    let mut inst_db = 0.0f32;
                    for vc in volume_db_curves {
                        if LiveParam::from_name(vc.param_name()) == Some(lp) {
                            let v = sanitize_f32(vc.eval(x), -80.0);
                            if v <= -79.5 {
                                return None;
                            }
                            inst_db += v;
                        }
                    }
                    let mut route_sum = 0.0f32;
                    for gp in gain_paths {
                        let mut pdb = gp.base_volume_db;
                        let mut p_muted = pdb <= -79.5;
                        if !p_muted {
                            for vc in &gp.volume_db_curves {
                                if LiveParam::from_name(vc.param_name()) == Some(lp) {
                                    let v = sanitize_f32(vc.eval(x), -80.0);
                                    if v <= -79.5 {
                                        p_muted = true;
                                        break;
                                    }
                                    pdb += v;
                                }
                            }
                        }
                        if !p_muted && pdb > -79.5 {
                            route_sum += db_to_linear(pdb.clamp(-80.0, 15.0));
                        }
                    }
                    if route_sum <= 1e-5 {
                        return None;
                    }
                    Some(LiveParetoPoint {
                        x,
                        fade: (fade * route_sum.min(4.0)).min(4.0),
                        db: inst_db,
                    })
                };
                for &bp in bps {
                    if let Some(pt) = eval_sum(bp) {
                        insert_running_skyline_2d(&mut sum_running, pt);
                    }
                }
                // Seed from EVERY witness already discovered in independent `path_skylines`
                // (closes Sol R9 `MAPPED_ROUTE_SUM` where mapped paths peak at interior map knots!).
                for per_lp in &plan.path_skylines {
                    for pt3 in &per_lp[lp.index()] {
                        if let Some(pt) = eval_sum(pt3.x) {
                            insert_running_skyline_2d(&mut sum_running, pt);
                        }
                    }
                }
                for win in bps.windows(2) {
                    let x_lo = next_up_f32(win[0]);
                    let x_hi = next_down_f32(win[1]);
                    if x_lo <= x_hi {
                        for x in [x_lo, x_hi, x_lo + 0.5 * (x_hi - x_lo)] {
                            if let Some(pt) = eval_sum(x) {
                                insert_running_skyline_2d(&mut sum_running, pt);
                            }
                        }
                    }
                }
                plan.single_param_route_sum_skyline = Skyline2d::from_points(sum_running);
            }
        }
        plan
    }

    /// Runs the zero-allocation stack-array 2D Pareto DP over instrument-level `Skyline2d`s.
    /// - For `active_count == 1`: exact `O(log P)` unthinned query with BOTH `db` and `fade` gates.
    /// - For `active_count == 2`: iterates ALL points of the smaller skyline `sky0` unthinned and
    ///   queries `sky1` in `O(log P2)` (zero thinning loss on BOTH parameters — closes Sol R9
    ///   `TWO_WIDE_PARAMS`!).
    /// - For `active_count >= 3`: stack-array Pareto DP (`MAX_RT_STEP_POINTS = 48`) with exact
    ///   unthinned `O(log P)` query on the largest/final skyline.
    fn test_inst_skylines_rt(
        &self,
        variant_idx: usize,
        p: &FmodEvalParams,
        extra_gain: f32,
        fixed_fade: f32,
        fixed_db: f32,
    ) -> bool {
        let active_count = self.live_witness_plan.active_count;
        if active_count == 0 {
            return false;
        }
        for lp in self
            .live_witness_plan
            .active
            .into_iter()
            .take(active_count)
            .flatten()
        {
            if self.live_witness_plan.param_skylines[lp.index()].is_empty() {
                return false;
            }
        }

        if active_count == 1
            && let Some(lp0) = self.live_witness_plan.active[0]
        {
            let sky0 = &self.live_witness_plan.param_skylines[lp0.index()];
            let (sat_cand, lin_cand) = sky0.query_best_for_fixed(fixed_db, fixed_fade);
            for cand in [sat_cand, lin_cand].into_iter().flatten() {
                let mut vp = *p;
                lp0.set(&mut vp, cand.x);
                if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                    return true;
                }
            }
            return false;
        }

        if active_count == 2
            && let (Some(lp0), Some(lp1)) = (
                self.live_witness_plan.active[0],
                self.live_witness_plan.active[1],
            )
        {
            let sky0 = &self.live_witness_plan.param_skylines[lp0.index()];
            let sky1 = &self.live_witness_plan.param_skylines[lp1.index()];
            let mut best_approx = 0.0f32;
            let mut best_x0 = 0.0f32;
            let mut best_x1 = 0.0f32;
            for pt0 in &sky0.pts {
                let f0 = fixed_fade * pt0.fade;
                if f0 <= 1e-5 {
                    continue;
                }
                let d0 = fixed_db + pt0.db;
                let (sat_cand, lin_cand) = sky1.query_best_for_fixed(d0, f0);
                for cand in [sat_cand, lin_cand].into_iter().flatten() {
                    let f = f0 * cand.fade;
                    if f <= 1e-5 {
                        continue;
                    }
                    let d = d0 + cand.db;
                    if d <= -79.5 {
                        continue;
                    }
                    let approx = db_to_linear(d.clamp(-80.0, 12.0)) * f * extra_gain;
                    if approx > best_approx {
                        best_approx = approx;
                        best_x0 = pt0.x;
                        best_x1 = cand.x;
                        if approx > 1e-5 {
                            let mut vp = *p;
                            lp0.set(&mut vp, best_x0);
                            lp1.set(&mut vp, best_x1);
                            if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                                return true;
                            }
                        }
                    }
                }
            }
            if best_approx > 0.0 {
                let mut vp = *p;
                lp0.set(&mut vp, best_x0);
                lp1.set(&mut vp, best_x1);
                if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                    return true;
                }
            }
            return false;
        }

        let base_coords = [p.distance_m, p.cone_angle_deg, p.car_speed_kmh, p.rpms];
        let mut cur = [RtParetoState {
            fade: fixed_fade,
            db: fixed_db,
            coords: base_coords,
        }; MAX_RT_DP_FRONTIER];
        let mut cur_len = 1usize;
        let mut next = [RtParetoState {
            fade: 0.0,
            db: -160.0,
            coords: base_coords,
        }; MAX_RT_DP_FRONTIER * MAX_RT_STEP_POINTS];

        for step in 0..active_count {
            let Some(lp) = self.live_witness_plan.active[step] else {
                break;
            };
            let sky = &self.live_witness_plan.param_skylines[lp.index()];
            let is_last = step + 1 == active_count;
            if is_last {
                // Exact `O(log P)` unthinned query on the largest/final skyline with BOTH gates!
                for state in &cur[..cur_len] {
                    let (sat_cand, lin_cand) = sky.query_best_for_fixed(state.db, state.fade);
                    for cand in [sat_cand, lin_cand].into_iter().flatten() {
                        if state.fade * cand.fade > 1e-5 {
                            let mut coords = state.coords;
                            coords[lp.index()] = cand.x;
                            let mut vp = *p;
                            vp.distance_m = coords[0];
                            vp.cone_angle_deg = coords[1];
                            vp.car_speed_kmh = coords[2];
                            vp.rpms = coords[3];
                            if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                                return true;
                            }
                        }
                    }
                }
                return false;
            }

            let mut step_idxs = [0usize; MAX_RT_STEP_POINTS];
            let step_len = sky.select_step_indices(&mut step_idxs);
            let mut nlen = 0usize;
            for state in &cur[..cur_len] {
                for &idx in &step_idxs[..step_len] {
                    let pt = sky.pts[idx];
                    let f = state.fade * pt.fade;
                    if f <= 1e-5 {
                        continue;
                    }
                    let mut coords = state.coords;
                    coords[lp.index()] = pt.x;
                    if nlen < next.len() {
                        next[nlen] = RtParetoState {
                            fade: f,
                            db: state.db + pt.db,
                            coords,
                        };
                        nlen += 1;
                    }
                }
            }
            if nlen == 0 {
                return false;
            }
            cur_len = prune_rt_pareto_states(&mut next, nlen);
            cur[..cur_len].copy_from_slice(&next[..cur_len]);
        }
        false
    }

    /// Zero-allocation stack-array 3D Pareto DP for one unmuted `gain_paths[pi]`, checking the
    /// independent `common_db > -79.5` and `path_db > -79.5` mute gates separately (Sol R8 #2b).
    #[allow(clippy::too_many_arguments)]
    fn test_path_skyline_3d_rt(
        &self,
        variant_idx: usize,
        p: &FmodEvalParams,
        extra_gain: f32,
        fixed_fade: f32,
        fixed_inst_db: f32,
        fixed_path_db: f32,
        per_lp: &[Vec<LivePathPoint>; 4],
    ) -> bool {
        let active_count = self.live_witness_plan.active_count;
        if active_count == 0 {
            return false;
        }
        for lp in self
            .live_witness_plan
            .active
            .into_iter()
            .take(active_count)
            .flatten()
        {
            if per_lp[lp.index()].is_empty() {
                return false;
            }
        }
        let base_coords = [p.distance_m, p.cone_angle_deg, p.car_speed_kmh, p.rpms];
        let mut cur = [RtPathState {
            fade: fixed_fade,
            inst_db: fixed_inst_db,
            path_db: fixed_path_db,
            coords: base_coords,
        }; MAX_RT_DP_FRONTIER];
        let mut cur_len = 1usize;
        let mut next = [RtPathState {
            fade: 0.0,
            inst_db: -160.0,
            path_db: -160.0,
            coords: base_coords,
        }; MAX_RT_DP_FRONTIER * MAX_RT_STEP_POINTS];

        for step in 0..active_count {
            let Some(lp) = self.live_witness_plan.active[step] else {
                break;
            };
            let pts = &per_lp[lp.index()];
            let is_last = step + 1 == active_count;
            if is_last {
                // Fast scalar pre-score across ALL 3D Pareto points (no curve evals!) before
                // verifying concrete `self.eval_gain` on winning witness candidates.
                for state in &cur[..cur_len] {
                    let mut best_approx = 0.0f32;
                    let mut best_coords = state.coords;
                    for pt in pts {
                        let f = state.fade * pt.fade;
                        if f <= 1e-5 {
                            continue;
                        }
                        let c_db = state.inst_db + pt.inst_db;
                        let p_db = state.path_db + pt.path_db;
                        if c_db <= -79.5 || p_db <= -79.5 {
                            continue;
                        }
                        let approx = db_to_linear(c_db.clamp(-80.0, 12.0))
                            * db_to_linear(p_db.clamp(-80.0, 15.0)).min(4.0)
                            * f
                            * extra_gain;
                        if approx > best_approx {
                            best_approx = approx;
                            best_coords = state.coords;
                            best_coords[lp.index()] = pt.x;
                        }
                    }
                    if best_approx > 1e-5 {
                        let mut vp = *p;
                        vp.distance_m = best_coords[0];
                        vp.cone_angle_deg = best_coords[1];
                        vp.car_speed_kmh = best_coords[2];
                        vp.rpms = best_coords[3];
                        if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                            return true;
                        }
                    }
                }
                return false;
            }

            let step_len = pts.len().min(MAX_RT_STEP_POINTS);
            let mut nlen = 0usize;
            for state in &cur[..cur_len] {
                for s in 0..step_len {
                    let idx = if pts.len() <= MAX_RT_STEP_POINTS {
                        s
                    } else {
                        (s * (pts.len() - 1)) / (step_len - 1)
                    };
                    let pt = pts[idx];
                    let f = state.fade * pt.fade;
                    if f <= 1e-5 {
                        continue;
                    }
                    let mut coords = state.coords;
                    coords[lp.index()] = pt.x;
                    if nlen < next.len() {
                        next[nlen] = RtPathState {
                            fade: f,
                            inst_db: state.inst_db + pt.inst_db,
                            path_db: state.path_db + pt.path_db,
                            coords,
                        };
                        nlen += 1;
                    }
                }
            }
            if nlen == 0 {
                return false;
            }
            cur_len = prune_rt_path_states(&mut next, nlen);
            cur[..cur_len].copy_from_slice(&next[..cur_len]);
        }
        false
    }

    /// True iff there exists a concrete reachable live-parameter assignment `(distance_m,
    /// cone_angle_deg, car_speed_kmh, rpms)` within `[0,1500] x [0,180] x [0,500] x [0,20000]`
    /// where `self.eval_gain(variant_idx, &vp_witness, extra_gain) > 1e-5`.
    ///
    /// Runs in `O(log P)` time with zero RT heap allocations against load-time precomputed Pareto
    /// skylines, and is **sound by construction** (only returns `true` after directly verifying
    /// `self.eval_gain(variant_idx, &vp_witness, extra_gain) > 1e-5`).
    fn can_become_audible_on_listener_update(
        &self,
        variant_idx: usize,
        p: &FmodEvalParams,
        extra_gain: f32,
    ) -> bool {
        if self.live_witness_plan.active_count == 0 {
            return false;
        }
        let Some(chosen) = self.variants.get(variant_idx) else {
            return false;
        };
        if self.base_volume_db <= -79.5 || chosen.volume_db <= -79.5 {
            return false;
        }
        // Accumulate fixed (non-live) fades and volume dB once.
        let mut fixed_fade = 1.0f32;
        for fc in &self.fade_curves {
            if LiveParam::from_name(fc.param_name()).is_none() {
                fixed_fade *= sanitize_f32(fc.eval(p.get(fc.param_name())), 0.0).clamp(0.0, 1.0);
                if fixed_fade <= 1e-5 {
                    return false;
                }
            }
        }
        let mut fixed_db = self.base_volume_db + chosen.volume_db;
        for vc in &self.volume_db_curves {
            if LiveParam::from_name(vc.param_name()).is_none() {
                let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
                if db <= -79.5 {
                    return false;
                }
                fixed_db += db;
            }
        }

        if self.output_track.is_some() || self.gain_paths.is_empty() {
            if self.output_track.is_none() && self.has_authored_routing {
                return false;
            }
            return self.test_inst_skylines_rt(variant_idx, p, extra_gain, fixed_fade, fixed_db);
        }

        // Unattached `gain_paths` routing: test EACH trigger-time-unmuted path independently via
        // its own 3D `(fade, inst_db, path_db)` skyline so a fixed-muted path can NEVER shadow an
        // independently audible live path (Sol R8 #2a & #2b)!
        for (pi, path) in self.gain_paths.iter().enumerate() {
            let mut fixed_path_db = path.base_volume_db;
            let mut p_muted = fixed_path_db <= -79.5;
            if !p_muted {
                for vc in &path.volume_db_curves {
                    if LiveParam::from_name(vc.param_name()).is_none() {
                        let db = sanitize_f32(vc.eval(p.get(vc.param_name())), -80.0);
                        if db <= -79.5 {
                            p_muted = true;
                            break;
                        }
                        fixed_path_db += db;
                    }
                }
            }
            if p_muted {
                continue;
            }
            if let Some(per_lp) = self.live_witness_plan.path_skylines.get(pi)
                && self.test_path_skyline_3d_rt(
                    variant_idx,
                    p,
                    extra_gain,
                    fixed_fade,
                    fixed_db,
                    fixed_path_db,
                    per_lp,
                )
            {
                return true;
            }
        }
        // Additive multi-path sum fallback (when two overlapping live paths only clear `1e-5`
        // together, e.g. Sol R9 `MAPPED_ROUTE_SUM`).
        if self.live_witness_plan.active_count == 1
            && let Some(lp) = self.live_witness_plan.active[0]
        {
            let sum_sky = &self.live_witness_plan.single_param_route_sum_skyline;
            for f_gate in [fixed_fade, 1.0f32] {
                let (sat_c, lin_c) = sum_sky.query_best_for_fixed(fixed_db, f_gate);
                for cand in [sat_c, lin_c].into_iter().flatten() {
                    let mut vp = *p;
                    lp.set(&mut vp, cand.x);
                    if self.eval_gain(variant_idx, &vp, extra_gain) > 1e-5 {
                        return true;
                    }
                }
            }
        }
        self.test_inst_skylines_rt(variant_idx, p, extra_gain, fixed_fade, fixed_db)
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
        for fc in &self.fade_curves {
            fade_gain *= sanitize_f32(fc.eval(p.get(fc.param_name())), 0.0).clamp(0.0, 1.0);
        }
        if fade_gain <= 1e-5 {
            return 0.0;
        }
        let mut common_db = self.base_volume_db + chosen.volume_db;
        for vc in &self.volume_db_curves {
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

#[derive(Debug, Clone, Copy)]
struct DiscreteActiveVoice {
    inst_idx: usize,
    variant_idx: usize,
    phase: f64,
    gain: f32,
    extra_gain: f32,
    pitch: f32,
    output_track: Option<usize>,
    trigger_params: FmodEvalParams,
}

/// Full stereo, DSP-routed, zero-RT-allocation runtime for discrete FMOD Studio events
/// (`event:/gear_int`, `event:/gear_ext`, `event:/backfire_int`, `event:/backfire_ext`,
/// `event:/blowoff_int`, `event:/blowoff_ext`). Preserves native FSB5 stereo samples,
/// executable `GBUS -> RBUS -> MBUS` track/return/master DSP (e.g., C2 `gear_int` track reverb),
/// and view-specific pause lifetime (`ngpfmod_daemon_x64:0x14000a4f0`).
#[derive(Debug, Clone)]
pub struct FmodDiscreteRuntime {
    instruments: Vec<DiscreteRuntimeInstrument>,
    tracks: Vec<FmodRuntimeBus>,
    returns: Vec<FmodRuntimeBus>,
    master_pre_dsp: StereoBusDspChain,
    master_post_dsp: StereoBusDspChain,
    track_acc: Vec<[f32; 2]>,
    return_acc: Vec<[f32; 2]>,
    active_voices: [Option<DiscreteActiveVoice>; MAX_DISCRETE_ACTIVE_VOICES],
    last_trigger_params: FmodEvalParams,
    tail_active: bool,
    quiet_samples: usize,
    quiet_window_samples: usize,
    has_dsp_tail: bool,
}

impl FmodDiscreteRuntime {
    #[must_use]
    pub fn from_graph(
        ev: &FmodEventGraph,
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
        for inst in &ev.instruments {
            let mut variants = Vec::with_capacity(inst.samples.len());
            for sref in &inst.samples {
                if let Some(pcm) = pool.get(&(sref.snd_index, sref.sample_index)) {
                    variants.push(FmodPlaylistVariant {
                        pcm: Arc::clone(pcm),
                        weight: sanitize_f32(sref.weight, 1.0).max(0.01),
                        volume_db: sanitize_f32(sref.volume_db, 0.0),
                        pitch_semitones: sanitize_f32(sref.pitch_semitones, 0.0),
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
            let live_witness_plan = DiscreteRuntimeInstrument::build_live_witness_plan(
                &fade_curves,
                &volume_db_curves,
                &gain_paths,
                output_track,
                inst.has_authored_routing,
            );
            instruments.push(DiscreteRuntimeInstrument {
                variants,
                range_gates: gates,
                base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
                base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
                fade_curves,
                volume_db_curves,
                gain_paths,
                output_track,
                has_authored_routing: inst.has_authored_routing,
                pitch_semitone_curves,
                live_witness_plan,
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
        let has_dsp_tail = tracks
            .iter()
            .chain(&returns)
            .map(FmodRuntimeBus::stage_count)
            .sum::<usize>()
            + master_pre_dsp.stage_count()
            + master_post_dsp.stage_count()
            > 0;
        let max_delay = tracks
            .iter()
            .chain(&returns)
            .map(FmodRuntimeBus::max_delay_samples)
            .sum::<usize>()
            .saturating_add(master_pre_dsp.max_delay_samples())
            .saturating_add(master_post_dsp.max_delay_samples());
        let quiet_window_samples = max_delay.saturating_add(4096);
        let track_acc = vec![[0.0; 2]; tracks.len()];
        let return_acc = vec![[0.0; 2]; returns.len()];
        Some(Self {
            instruments,
            tracks,
            returns,
            master_pre_dsp,
            master_post_dsp,
            track_acc,
            return_acc,
            active_voices: [None; MAX_DISCRETE_ACTIVE_VOICES],
            last_trigger_params: FmodEvalParams::default(),
            tail_active: false,
            quiet_samples: 0,
            quiet_window_samples,
            has_dsp_tail,
        })
    }

    fn compute_quiet_window_samples(&self) -> usize {
        self.tracks
            .iter()
            .chain(&self.returns)
            .map(FmodRuntimeBus::max_delay_samples)
            .sum::<usize>()
            .saturating_add(self.master_pre_dsp.max_delay_samples())
            .saturating_add(self.master_post_dsp.max_delay_samples())
            .saturating_add(4096)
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
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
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
        self.quiet_window_samples = self.compute_quiet_window_samples();
    }

    pub fn reset(&mut self) {
        self.active_voices = [None; MAX_DISCRETE_ACTIVE_VOICES];
        self.last_trigger_params = FmodEvalParams::default();
        self.tail_active = false;
        self.quiet_samples = 0;
        self.reset_dsp_only();
    }

    /// Updates live 3D listener bus/send AND active-voice instrument curves (`distance`,
    /// `event cone angle`, etc.) while an active discrete voice or its DSP tail is playing,
    /// preserving each voice's trigger-time discrete controls (`exhaustpop`/`valve`/`gear`/`state`).
    pub fn update_listener_bus_gains(&mut self, live: &FmodEvalParams) {
        if !self.is_active() {
            return;
        }
        let mut p = self.last_trigger_params;
        p.distance_m = live.distance_m;
        p.cone_angle_deg = live.cone_angle_deg;
        p.car_speed_kmh = live.car_speed_kmh;
        p.rpms = live.rpms;
        for t in &mut self.tracks {
            t.update_gains(&p);
        }
        for r in &mut self.returns {
            r.update_gains(&p);
        }
        for v in self.active_voices.iter_mut().flatten() {
            let mut vp = v.trigger_params;
            vp.distance_m = live.distance_m;
            vp.cone_angle_deg = live.cone_angle_deg;
            vp.car_speed_kmh = live.car_speed_kmh;
            vp.rpms = live.rpms;
            v.gain = self.instruments[v.inst_idx].eval_gain(v.variant_idx, &vp, v.extra_gain);
        }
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
    /// Rejected triggers (no eligible/audible instruments) leave any existing active voices and
    /// bus gains untouched.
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
        let draw = sanitize_f32(random_draw_01, 0.0).clamp(0.0, 0.999999);
        let mut triggered = false;
        for (inst_idx, inst) in self.instruments.iter().enumerate() {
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
            let total_w: f32 = inst.variants.iter().map(|v| v.weight).sum();
            let mut rem = draw * total_w.max(1e-6);
            let mut variant_idx = inst.variants.len() - 1;
            for (vi, v) in inst.variants.iter().enumerate() {
                rem -= v.weight;
                if rem <= 0.0 {
                    variant_idx = vi;
                    break;
                }
            }
            let gain = inst.eval_gain(variant_idx, p, eg);
            if gain <= 1e-5 && !inst.can_become_audible_on_listener_update(variant_idx, p, eg) {
                continue;
            }
            let chosen = &inst.variants[variant_idx];
            let mut semitones = inst.base_pitch_semitones + chosen.pitch_semitones;
            for pc in &inst.pitch_semitone_curves {
                semitones += sanitize_f32(pc.eval(p.get(pc.param_name())), 0.0);
            }
            let pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
            let slot = self
                .active_voices
                .iter()
                .position(Option::is_none)
                .unwrap_or_else(|| {
                    self.active_voices
                        .iter()
                        .enumerate()
                        .max_by(|(_, a), (_, b)| {
                            let pa = a.map_or(0.0, |v| v.phase);
                            let pb = b.map_or(0.0, |v| v.phase);
                            pa.total_cmp(&pb)
                        })
                        .map_or(0, |(i, _)| i)
                });
            self.active_voices[slot] = Some(DiscreteActiveVoice {
                inst_idx,
                variant_idx,
                phase: 0.0,
                gain,
                extra_gain: eg,
                pitch,
                output_track: inst.output_track,
                trigger_params: *p,
            });
            triggered = true;
        }
        if triggered {
            for t in &mut self.tracks {
                t.update_gains(p);
            }
            for r in &mut self.returns {
                r.update_gains(p);
            }
            self.last_trigger_params = *p;
            self.quiet_samples = 0;
            if self.has_dsp_tail {
                self.tail_active = true;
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
        self.track_acc.fill([0.0; 2]);
        self.return_acc.fill([0.0; 2]);
        let mut master = [0.0f32; 2];

        let mut produced_voice = false;
        for slot in &mut self.active_voices {
            let Some(mut v) = *slot else {
                continue;
            };
            let pcm = &self.instruments[v.inst_idx].variants[v.variant_idx].pcm;
            let inc = f64::from(v.pitch * doppler_pitch * (pcm.sample_rate / sr));
            if !inc.is_finite() || inc <= 0.0 || v.phase >= pcm.samples.len() as f64 {
                *slot = None;
                continue;
            }
            let (l, r) = pcm.sample_stereo(v.phase, inc);
            let sl = l * v.gain;
            let sr_val = r * v.gain;
            if let Some(ti) = v.output_track {
                self.track_acc[ti][0] += sl;
                self.track_acc[ti][1] += sr_val;
            } else {
                master[0] += sl;
                master[1] += sr_val;
            }
            produced_voice = true;
            v.phase += inc;
            if v.phase >= pcm.samples.len() as f64 {
                *slot = None;
            } else {
                *slot = Some(v);
            }
        }

        let mut dsp_activity = 0.0f32;
        for (ti, track) in self.tracks.iter_mut().enumerate() {
            let ((pl, pr), act) = track.process_stereo_with_activity(
                self.track_acc[ti][0],
                self.track_acc[ti][1],
                sr,
                &mut self.return_acc,
                None,
            );
            dsp_activity = dsp_activity.max(act);
            master[0] += pl;
            master[1] += pr;
        }
        for (ri, rbus) in self.returns.iter_mut().enumerate() {
            let ((pl, pr), act) = rbus.process_stereo_with_activity(
                self.return_acc[ri][0],
                self.return_acc[ri][1],
                sr,
                &mut self.return_acc,
                Some(ri),
            );
            dsp_activity = dsp_activity.max(act);
            master[0] += pl;
            master[1] += pr;
        }
        let ((ml, mr), act_pre) = self
            .master_pre_dsp
            .process_stereo_with_activity(master[0], master[1], sr);
        let ((out_l, out_r), act_post) = self
            .master_post_dsp
            .process_stereo_with_activity(ml, mr, sr);
        dsp_activity = dsp_activity
            .max(act_pre)
            .max(act_post)
            .max(out_l.abs().max(out_r.abs()));

        if produced_voice {
            self.quiet_samples = 0;
            self.tail_active = self.has_dsp_tail;
        } else if self.tail_active {
            // Track internal pre-fader DSP stage energy (`dsp_activity`) so listener distance
            // attenuation on mutable bus faders never prematurely erases a live echo/reverb tail!
            if dsp_activity > 1e-6 {
                self.quiet_samples = 0;
            } else {
                self.quiet_samples += 1;
                let win = self.quiet_window_samples.max(self.compute_quiet_window_samples());
                if self.quiet_samples >= win {
                    self.reset_dsp_only();
                    self.tail_active = false;
                    self.quiet_samples = 0;
                }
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

#[derive(Debug, Clone)]
struct DiscreteSampleVariant {
    sample_name: String,
    clip: Arc<AudioClip>,
    weight: f32,
    volume_db: f32,
    pitch_semitones: f32,
}

#[derive(Debug, Clone)]
struct DiscreteInstrument {
    variants: Vec<DiscreteSampleVariant>,
    /// `(param_name, start, end, half_open_end)` — `half_open_end` is true when another region in
    /// the same event starts at `end` (matching FMOD Studio `[start, end)` parameter-sheet bins).
    range_gates: Vec<(String, f32, f32, bool)>,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    gain_paths: Vec<FmodGainPath>,
    has_authored_routing: bool,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
}

/// Complete compiled discrete FMOD Studio event graph (retaining ALL instruments and gates without
/// truncation — e.g. all 16 gated gear layers in `Citroen_C2_S1600.bank`).
#[derive(Debug, Clone, Default)]
pub struct FmodDiscreteEvent {
    instruments: Vec<DiscreteInstrument>,
}

impl FmodDiscreteEvent {
    fn from_graph(
        ev: &FmodEventGraph,
        project: &FmodStudioProject,
        bank_bytes: &[u8],
        codebooks: &FmodVorbisCodebookTable,
        clip_cache: &mut HashMap<(usize, usize), Arc<AudioClip>>,
    ) -> Self {
        let mut instruments = Vec::with_capacity(ev.instruments.len());
        for inst in &ev.instruments {
            let mut variants = Vec::with_capacity(inst.samples.len());
            for sref in &inst.samples {
                let key = (sref.snd_index, sref.sample_index);
                let clip = if let Some(cached) = clip_cache.get(&key) {
                    Arc::clone(cached)
                } else if let Ok(dec) = project.bank.decode_sample(
                    bank_bytes,
                    sref.snd_index,
                    sref.sample_index,
                    codebooks,
                ) {
                    if dec.samples.len() < 16 || dec.sample_rate == 0 {
                        continue;
                    }
                    let c = Arc::new(AudioClip {
                        sample_rate: dec.sample_rate,
                        samples: dec
                            .samples
                            .into_iter()
                            .map(|s| if s.is_finite() { s.clamp(-1.0, 1.0) } else { 0.0 })
                            .collect(),
                    });
                    clip_cache.insert(key, Arc::clone(&c));
                    c
                } else {
                    continue;
                };
                variants.push(DiscreteSampleVariant {
                    sample_name: sref.sample_name.clone(),
                    clip,
                    weight: sanitize_f32(sref.weight, 1.0).max(0.01),
                    volume_db: sanitize_f32(sref.volume_db, 0.0),
                    pitch_semitones: sanitize_f32(sref.pitch_semitones, 0.0),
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
                instruments.push(DiscreteInstrument {
                    variants,
                    range_gates: gates,
                    base_volume_db: sanitize_f32(inst.base_volume_db, 0.0),
                    base_pitch_semitones: sanitize_f32(inst.base_pitch_semitones, 0.0),
                    fade_curves: inst.fade_curves.clone(),
                    volume_db_curves: inst.volume_db_curves.clone(),
                    gain_paths: inst.gain_paths.clone(),
                    has_authored_routing: inst.has_authored_routing,
                    pitch_semitone_curves: inst.pitch_semitone_curves.clone(),
                });
            }
        }
        Self { instruments }
    }

    #[must_use]
    pub fn instrument_count(&self) -> usize {
        self.instruments.len()
    }

    /// Evaluates all authored gates, volume/fade/pitch curves, and playlist weights using
    /// `random_draw_01 in [0.0, 1.0)`.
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
        for inst in &self.instruments {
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
            // Select playlist variant by weight using `draw`.
            let total_w: f32 = inst.variants.iter().map(|v| v.weight).sum();
            let mut rem = draw * total_w.max(1e-6);
            let mut chosen = &inst.variants[inst.variants.len() - 1];
            for v in &inst.variants {
                rem -= v.weight;
                if rem <= 0.0 {
                    chosen = v;
                    break;
                }
            }

            let mut fade_gain = 1.0f32;
            for fc in &inst.fade_curves {
                fade_gain *= sanitize_f32(fc.eval(p.get(&fc.param_name)), 0.0).clamp(0.0, 1.0);
            }
            if fade_gain <= 1e-5 {
                continue;
            }

            let mut common_db = inst.base_volume_db + chosen.volume_db;
            let mut muted = common_db <= -79.5;
            if !muted {
                for vc in &inst.volume_db_curves {
                    let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
                    if db <= -79.5 {
                        muted = true;
                        break;
                    }
                    common_db += db;
                }
            }
            if muted || common_db <= -79.5 {
                continue;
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
                continue;
            }

            let mut semitones = inst.base_pitch_semitones + chosen.pitch_semitones;
            for pc in &inst.pitch_semitone_curves {
                semitones += sanitize_f32(pc.eval(p.get(&pc.param_name)), 0.0);
            }
            let pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
            let gain = db_to_linear(common_db.clamp(-80.0, 12.0))
                * route_lin.min(4.0)
                * fade_gain
                * 0.55
                * mv;
            if gain > 1e-5 && gain.is_finite() {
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
        for inst in &self.instruments {
            if written >= out.len() {
                break;
            }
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
            let total_w: f32 = inst.variants.iter().map(|v| v.weight).sum();
            let mut rem = draw * total_w.max(1e-6);
            let mut chosen = &inst.variants[inst.variants.len() - 1];
            for v in &inst.variants {
                rem -= v.weight;
                if rem <= 0.0 {
                    chosen = v;
                    break;
                }
            }
            let mut fade_gain = 1.0f32;
            for fc in &inst.fade_curves {
                fade_gain *= sanitize_f32(fc.eval(p.get(&fc.param_name)), 0.0).clamp(0.0, 1.0);
            }
            if fade_gain <= 1e-5 {
                continue;
            }
            let mut common_db = inst.base_volume_db + chosen.volume_db;
            let mut muted = common_db <= -79.5;
            if !muted {
                for vc in &inst.volume_db_curves {
                    let db = sanitize_f32(vc.eval(p.get(&vc.param_name)), -80.0);
                    if db <= -79.5 {
                        muted = true;
                        break;
                    }
                    common_db += db;
                }
            }
            if muted || common_db <= -79.5 {
                continue;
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
                continue;
            }
            let mut semitones = inst.base_pitch_semitones + chosen.pitch_semitones;
            for pc in &inst.pitch_semitone_curves {
                semitones += sanitize_f32(pc.eval(p.get(&pc.param_name)), 0.0);
            }
            let pitch = 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0).clamp(0.25, 4.0);
            let gain = db_to_linear(common_db.clamp(-80.0, 12.0))
                * route_lin.min(4.0)
                * fade_gain
                * 0.55
                * mv;
            if gain > 1e-5 && gain.is_finite() {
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
        let ev = if interior {
            self.gear_int.as_ref().or(self.gear_ext.as_ref())
        } else {
            self.gear_ext.as_ref().or(self.gear_int.as_ref())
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
            self.gear_int.as_ref().or(self.gear_ext.as_ref())
        } else {
            self.gear_ext.as_ref().or(self.gear_int.as_ref())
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
            self.backfire_int.as_ref().or(self.backfire_ext.as_ref())
        } else {
            self.backfire_ext.as_ref().or(self.backfire_int.as_ref())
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
            self.blowoff_int.as_ref().or(self.blowoff_ext.as_ref())
        } else {
            self.blowoff_ext.as_ref().or(self.blowoff_int.as_ref())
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
        let engine_int = project
            .event("event:/engine_int")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        let engine_ext = project
            .event("event:/engine_ext")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        if engine_int.is_none() && engine_ext.is_none() {
            return None;
        }
        let turbo = project
            .event("event:/turbo")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        let transmission = project
            .event("event:/transmission")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        let wind = project
            .event("event:/wind")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        let ignition = project
            .event("event:/ignition")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        // Instantiate 4 independent `event:/wheel` voices matching `NgpFmodDaemon.exe` (`0x1400085a0`).
        let wheel_proto = project
            .event("event:/wheel")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool, INIT_SR));
        let wheels: [Option<FmodContinuousEvent>; 4] = [
            wheel_proto.clone(),
            wheel_proto.clone(),
            wheel_proto.clone(),
            wheel_proto,
        ];

        let gear_int_rt = project
            .event("event:/gear_int")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));
        let gear_ext_rt = project
            .event("event:/gear_ext")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));
        let backfire_int_rt = project
            .event("event:/backfire_int")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));
        let backfire_ext_rt = project
            .event("event:/backfire_ext")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));
        let blowoff_int_rt = project
            .event("event:/blowoff_int")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));
        let blowoff_ext_rt = project
            .event("event:/blowoff_ext")
            .and_then(|e| FmodDiscreteRuntime::from_graph(e, &loop_pool, INIT_SR));

        // Honor explicit `[CarXX] masterVolume` floored only at `0.0` (matches daemon `0x14000b430`, no upper cap!).
        let master_volume = sanitize_f32(resolved.master_volume, 1.0).max(0.0);

        let mut clip_cache: HashMap<(usize, usize), Arc<AudioClip>> = HashMap::new();
        for (&key, lp) in &loop_pool {
            clip_cache.insert(
                key,
                Arc::new(AudioClip {
                    sample_rate: lp.sample_rate.round() as u32,
                    samples: lp.samples.clone(),
                }),
            );
        }
        let compile_discrete = |path: &str, cache: &mut HashMap<(usize, usize), Arc<AudioClip>>| {
            project.event(path).map(|ev| {
                FmodDiscreteEvent::from_graph(ev, &project, &bank_bytes, &codebooks, cache)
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
                cone_angle_deg: 165.0,
                ..Default::default()
            },
            smooth_int_mix: 0.0,
            control_countdown: 0,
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
        self.last_eval = FmodEvalParams {
            distance_m: 4.5,
            cone_angle_deg: 165.0,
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
        self.last_eval.boost = sanitize_f32(params.boost_norm, 0.0).clamp(0.0, 1.0);
        self.last_eval.car_speed_kmh =
            (sanitize_f32(params.speed_mps, 0.0) * 3.6).clamp(0.0, 500.0);
        self.last_eval.distance_m = sanitize_f32(params.camera_distance_m, 4.5).clamp(0.0, 1500.0);
        self.last_eval.cone_angle_deg =
            sanitize_f32(params.camera_cone_deg, 0.0).clamp(0.0, 180.0);
    }

    /// Triggers authored `event:/gear_int` / `event:/gear_ext` directly in the stereo DSP runtime,
    /// inheriting live 3D listener `distance` and `event cone angle` parameters.
    pub fn trigger_gear_shift(
        &mut self,
        interior: bool,
        old_gear_idx: i32,
        new_gear_idx: i32,
        random_draw_01: f32,
    ) -> bool {
        let mut p = self.last_eval;
        let rt = if interior {
            self.gear_int_rt.as_mut().or(self.gear_ext_rt.as_mut())
        } else {
            self.gear_ext_rt.as_mut().or(self.gear_int_rt.as_mut())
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
        rt.trigger(&p, draw, 0.85)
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
            self.backfire_int_rt
                .as_mut()
                .or(self.backfire_ext_rt.as_mut())
        } else {
            self.backfire_ext_rt
                .as_mut()
                .or(self.backfire_int_rt.as_mut())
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
        rt.trigger(&p, random_draw_01, 0.85)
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
            self.blowoff_int_rt
                .as_mut()
                .or(self.blowoff_ext_rt.as_mut())
        } else {
            self.blowoff_ext_rt
                .as_mut()
                .or(self.blowoff_int_rt.as_mut())
        };
        let Some(rt) = rt else {
            return false;
        };
        let inten = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        p.valve = inten;
        rt.trigger(&p, random_draw_01, 0.85 * inten.clamp(0.3, 1.0))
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

        let wheel_speeds: [f32; 4] = if params.has_per_wheel_state {
            params
                .wheel_speeds_kmh
                .map(|w| sanitize_f32(w, 0.0).clamp(0.0, 350.0))
        } else {
            let s = sanitize_f32(params.wheel_speed_kmh, 0.0).clamp(0.0, 350.0);
            [s; 4]
        };
        let wheel_grounded: [bool; 4] = if params.has_per_wheel_state {
            params.wheel_grounded
        } else {
            [params.grounded_ratio > 0.05; 4]
        };

        if self.control_countdown == 0 {
            self.control_countdown = CONTROL_BLOCK_SAMPLES;
            let block_dt = CONTROL_BLOCK_SAMPLES as f32 / sr;
            let trans_wheel_kmh = if params.has_per_wheel_state {
                0.25 * (wheel_speeds[0] + wheel_speeds[1] + wheel_speeds[2] + wheel_speeds[3])
            } else {
                sanitize_f32(params.wheel_speed_kmh, 0.0).clamp(0.0, 350.0)
            };

            let mut eval = FmodEvalParams {
                rpms: sanitize_f32(params.engine_rpm, 0.0).clamp(0.0, 20_000.0),
                throttle: sanitize_f32(params.throttle, 0.0).clamp(0.0, 1.0),
                brake: sanitize_f32(params.brake, 0.0).clamp(0.0, 1.0),
                fluctuation: 0.0,
                boost: sanitize_f32(params.boost_norm, 0.0).clamp(0.0, 1.0),
                wheel_speed_kmh: trans_wheel_kmh,
                car_speed_kmh: (sanitize_f32(params.speed_mps, 0.0) * 3.6).clamp(0.0, 500.0),
                gear: (self.last_gear_idx - 1) as f32,
                distance_m: sanitize_f32(params.camera_distance_m, 4.5).clamp(0.0, 1500.0),
                cone_angle_deg: sanitize_f32(params.camera_cone_deg, 0.0).clamp(0.0, 180.0),
                startup: if params.starter_active { 1.0 } else { 0.0 },
                battery: if params.starter_active { 1.0 } else { 0.0 },
                ..Default::default()
            };
            self.last_eval = eval;

            if let Some((old_g, new_g)) = self.step_shift_recurrence(params.gear_idx, block_dt) {
                self.pending_accepted_shift = Some((old_g, new_g));
                eval.gear = (self.last_gear_idx - 1) as f32;
                self.last_eval.gear = eval.gear;
                let draw = xorshift32(&mut self.discrete_rng);
                self.trigger_gear_shift(params.interior_view, old_g, new_g, draw);
            }

            if let Some(ev) = &mut self.engine_int {
                ev.update_targets(eval);
            }
            if let Some(ev) = &mut self.engine_ext {
                ev.update_targets(eval);
            }
            if let Some(ev) = &mut self.turbo {
                ev.update_targets(eval);
            }
            if let Some(ev) = &mut self.transmission {
                ev.update_targets(eval);
            }
            if let Some(ev) = &mut self.wind {
                ev.update_targets(eval);
            }
            if let Some(ev) = &mut self.ignition {
                ev.update_targets(eval);
            }
            for (wi, w_ev) in self.wheels.iter_mut().enumerate() {
                if let Some(ev) = w_ev {
                    let mut weval = eval;
                    weval.wheel_speed_kmh = wheel_speeds[wi];
                    ev.update_targets(weval);
                }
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
                drt.update_listener_bus_gains(&eval);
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

        // `0x14000a4f0`: pause inactive interior/exterior event once crossfade finishes (freezes phase!).
        if !engine_paused {
            if let Some(ev) = &mut self.engine_int {
                let active_gain = if self.engine_ext.is_some() {
                    int_mix
                } else {
                    1.0
                };
                if active_gain > 1e-4 {
                    let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                    mix_l += l * active_gain;
                    mix_r += r * active_gain;
                }
            }
            if let Some(ev) = &mut self.engine_ext {
                let active_gain = if self.engine_int.is_some() {
                    ext_mix
                } else {
                    1.0
                };
                if active_gain > 1e-4 {
                    let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                    mix_l += l * active_gain;
                    mix_r += r * active_gain;
                }
            }
            if let Some(ev) = &mut self.turbo {
                let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                mix_l += l;
                mix_r += r;
            }
        }

        if let Some(ev) = &mut self.transmission {
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
            mix_l += l;
            mix_r += r;
        }
        if let Some(ev) = &mut self.wind
            && int_mix > 1e-4
        {
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, 1.0);
            mix_l += l * int_mix;
            mix_r += r * int_mix;
        }
        if let Some(ev) = &mut self.ignition {
            let (l, r) = ev.next_stereo_sample(sr, alpha_voice, doppler);
            mix_l += l;
            mix_r += r;
        }

        // Discrete view-specific stereo+DSP runtimes (`gear_int/ext`, `backfire_int/ext`, `blowoff_int/ext`)
        // honoring daemon `0x14000a4f0` view-specific pause lifetime (freeze inactive view's cursor & DSP tail!).
        let int_disc_gain = |has_ext: bool, smooth_int: f32| -> f32 {
            if has_ext { smooth_int } else { 1.0 }
        };
        let ext_disc_gain = |has_int: bool, ext_m: f32| -> f32 {
            if has_int { ext_m } else { 1.0 }
        };
        {
            let has_ext_g = self.gear_ext_rt.is_some();
            let has_int_g = self.gear_int_rt.is_some();
            if let Some(rt) = &mut self.gear_int_rt {
                let g = int_disc_gain(has_ext_g, int_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }
            if let Some(rt) = &mut self.gear_ext_rt {
                let g = ext_disc_gain(has_int_g, ext_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }

            let has_ext_bf = self.backfire_ext_rt.is_some();
            let has_int_bf = self.backfire_int_rt.is_some();
            if let Some(rt) = &mut self.backfire_int_rt {
                let g = int_disc_gain(has_ext_bf, int_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }
            if let Some(rt) = &mut self.backfire_ext_rt {
                let g = ext_disc_gain(has_int_bf, ext_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }

            let has_ext_bo = self.blowoff_ext_rt.is_some();
            let has_int_bo = self.blowoff_int_rt.is_some();
            if let Some(rt) = &mut self.blowoff_int_rt {
                let g = int_disc_gain(has_ext_bo, int_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }
            if let Some(rt) = &mut self.blowoff_ext_rt {
                let g = ext_disc_gain(has_int_bo, ext_mix);
                if g > 1e-4 {
                    let (l, r) = rt.next_stereo_sample(sr, doppler);
                    mix_l += l * g;
                    mix_r += r * g;
                }
            }
        }

        // 4 independent `event:/wheel` voices with listener-relative 3D pan localization (`0x1400094b0`).
        // Wheel indices: 0 = FL, 1 = FR, 2 = RL, 3 = RR.
        const DEFAULT_WHEEL_PAN: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
        for (wi, w_ev) in self.wheels.iter_mut().enumerate() {
            if let Some(ev) = w_ev {
                let g_scale = if params.has_per_wheel_state {
                    if wheel_grounded[wi] { 1.0 } else { 0.0 }
                } else {
                    sanitize_f32(params.grounded_ratio, 1.0).clamp(0.0, 1.0)
                };
                if g_scale > 1e-4 {
                    let (wl, wr) = ev.next_stereo_sample(sr, alpha_voice, doppler);
                    let wm = 0.5 * (wl + wr) * 0.14 * g_scale;
                    let pan = sanitize_f32(params.wheel_pans[wi], DEFAULT_WHEEL_PAN[wi]).clamp(-1.0, 1.0);
                    let pl = ((1.0 - pan) * 0.5).sqrt();
                    let pr = ((1.0 + pan) * 0.5).sqrt();
                    mix_l += wm * pl;
                    mix_r += wm * pr;
                }
            }
        }

        let scale = 0.62 * self.master_volume;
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
