//! Native pure-Rust real-time FMOD Studio `.bank` synthesizer (`rbr-audio`).
//!
//! Evaluates parsed `RIFF/FEV` Studio event graphs (`rbr_formats::fmod_studio::FmodStudioProject`)
//! using decoded FSB5 Vorbis/PCM16 waveforms (`rbr_formats::bnk`) and drives the exact event &
//! parameter contract recovered from `NgpFmodDaemon.exe`:
//! - Continuous events: `event:/engine_int`, `event:/engine_ext`, `event:/turbo`,
//!   `event:/transmission`, `event:/wind`
//! - Discrete one-shot events: `event:/gear_int`, `event:/gear_ext`, `event:/backfire_int`,
//!   `event:/backfire_ext`, `event:/blowoff_int`, `event:/blowoff_ext`
//! - Exact shift-triggered `fluctuation` decay envelope (`fluctuation_length` user property)
//! - Exact autopitch (`param / autopitch_root`), dB volume automation (`-79.5 dB` silence cutoff),
//!   semitone pitch automation, `PROP pid=4` equal-power fade curves, and seamless raised-cosine
//!   pre-loop crossfading (zero loop-wrap pops).
//!
//! Provenance: `ngpfmod_daemon_x64:0x1400085a0`, `ngpfmod_daemon_x64:0x14000a4f0`,
//! `ngpfmod_daemon_x64:0x14000aa00`, `ngpfmod_daemon_x64:0x14000b310`.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::Path;
use std::sync::Arc;

use rbr_formats::bnk::{DecodedFsb5Sample, FmodVorbisCodebookTable, Fsb5Mode};
use rbr_formats::fmod_studio::{
    FmodBoundCurve, FmodEventGraph, FmodGainPath, FmodLayerInstrument, FmodStudioProject,
    ResolvedFmodBank,
};

use crate::decoder::AudioClip;
use crate::dsp::BusDspChain;
use crate::engine_synth::FmodBankSummary;
use crate::mixer::AudioVehicleParams;

const CONTROL_BLOCK_SAMPLES: usize = 16;

/// Continuous parameter snapshot evaluated by FMOD Studio event graphs.
#[derive(Debug, Clone, Copy)]
struct EvalParams {
    rpms: f32,
    throttle: f32,
    brake: f32,
    fluctuation: f32,
    boost: f32,
    wheel_speed_kmh: f32,
    car_speed_kmh: f32,
    gear: f32,
    distance_m: f32,
    cone_angle_deg: f32,
}

impl EvalParams {
    #[inline]
    fn get(&self, param_name_lower: &str) -> f32 {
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
            "state" | "exhaustpop" | "valve" | "startup" | "battery" | "suspension_damage" => 0.0,
            _ => 0.0,
        }
    }
}

/// Decoded, loop-ready mono PCM buffer for one FSB5 sample.
#[derive(Debug, Clone)]
struct FmodPcmLoop {
    sample_rate: f32,
    samples: Vec<f32>,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
}

impl FmodPcmLoop {
    fn from_decoded(dec: DecodedFsb5Sample) -> Option<Self> {
        if dec.samples.len() < 64 || dec.sample_rate == 0 {
            return None;
        }
        let max_pos = (dec.samples.len() - 2) as f64;
        const TARGET_FADE: f64 = 192.0; // ~4 ms at 48 kHz eliminates Vorbis loop-wrap clicks

        let (loop_start, loop_end) = if let Some((l0, l1)) = dec.loop_points
            && f64::from(l1) <= max_pos
            && f64::from(l1) > f64::from(l0) + 256.0
        {
            let ls = f64::from(l0).max(TARGET_FADE.min(max_pos * 0.2));
            let le = f64::from(l1).min(max_pos).max(ls + 64.0);
            (ls, le)
        } else {
            let ls = TARGET_FADE.min(max_pos * 0.2);
            (ls, max_pos.max(ls + 1.0))
        };
        let span = (loop_end - loop_start).max(1.0);
        let fade_len = TARGET_FADE.min(loop_start).min(span * 0.25);

        Some(Self {
            sample_rate: dec.sample_rate as f32,
            samples: dec.samples,
            loop_start,
            loop_end,
            fade_len,
        })
    }

    #[inline]
    fn sample_linear(&self, pos: f64) -> f32 {
        let last = self.samples.len() - 1;
        let clamped = pos.clamp(0.0, last as f64);
        let idx = clamped.floor() as usize;
        let next = (idx + 1).min(last);
        let frac = (clamped - idx as f64) as f32;
        self.samples[idx] * (1.0 - frac) + self.samples[next] * frac
    }
}

/// One active continuous instrument layer inside an FMOD Studio event.
#[derive(Debug, Clone)]
struct FmodVoiceLayer {
    pcm: Arc<FmodPcmLoop>,
    range_gates: Vec<(String, f32, f32)>,
    base_volume_db: f32,
    base_pitch_semitones: f32,
    autopitch_param: Option<String>,
    autopitch_root: f32,
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    gain_paths: Vec<FmodGainPath>,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
    // Real-time playback state
    phase: f64,
    smooth_gain: f32,
    target_gain: f32,
    smooth_pitch: f32,
    target_pitch: f32,
}

impl FmodVoiceLayer {
    fn from_instrument(
        inst: &FmodLayerInstrument,
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
        layer_idx: usize,
    ) -> Option<Self> {
        // Choose highest-weight sample for playlists, or the single sample for WAIT instruments.
        let best_ref = inst
            .samples
            .iter()
            .max_by(|a, b| a.weight.total_cmp(&b.weight))?;
        let pcm = Arc::clone(pool.get(&(best_ref.snd_index, best_ref.sample_index))?);

        // Stagger initial phases slightly across layers to prevent comb-filtering on identical clips.
        let span = (pcm.loop_end - pcm.loop_start).max(1.0);
        let initial_phase = pcm.loop_start + ((layer_idx as f64 * 0.371) % 1.0) * span;

        Some(Self {
            pcm,
            range_gates: inst.range_gates.clone(),
            base_volume_db: inst.base_volume_db + best_ref.volume_db,
            base_pitch_semitones: inst.base_pitch_semitones + best_ref.pitch_semitones,
            autopitch_param: inst.autopitch_param.clone(),
            autopitch_root: inst.autopitch_root,
            fade_curves: inst.fade_curves.clone(),
            volume_db_curves: inst.volume_db_curves.clone(),
            gain_paths: inst.gain_paths.clone(),
            pitch_semitone_curves: inst.pitch_semitone_curves.clone(),
            phase: initial_phase,
            smooth_gain: 0.0,
            target_gain: 0.0,
            smooth_pitch: 1.0,
            target_pitch: 1.0,
        })
    }

    fn update_targets(&mut self, p: &EvalParams) {
        // 1. Parameter-sheet range gates (`PMLB` `[start, end]`).
        for (pname, start, end) in &self.range_gates {
            let v = p.get(pname);
            if v < *start - 1e-4 || v > *end + 1e-4 {
                self.target_gain = 0.0;
                return;
            }
        }

        // 2. Fade curves (`PROP pid == 4`, linear 0..1 multiplied).
        let mut fade_gain = 1.0f32;
        for fc in &self.fade_curves {
            fade_gain *= fc.eval(p.get(&fc.param_name)).clamp(0.0, 1.0);
            if fade_gain <= 1e-5 {
                self.target_gain = 0.0;
                return;
            }
        }

        // 3. Instrument + event master volume curves (`PROP pid == 0`).
        let mut common_db = self.base_volume_db;
        for vc in &self.volume_db_curves {
            let db = vc.eval(p.get(&vc.param_name));
            if db <= -79.5 {
                self.target_gain = 0.0;
                return;
            }
            common_db += db;
        }
        if common_db <= -79.5 {
            self.target_gain = 0.0;
            return;
        }

        // 4. Parallel track routing paths (`GBUS` dry fader + pre/post-fader `SEFF` -> `RBUS` sends).
        let mut route_linear = 0.0f32;
        if self.gain_paths.is_empty() {
            route_linear = 1.0;
        } else {
            for path in &self.gain_paths {
                let mut path_db = path.base_volume_db;
                let mut muted = path_db <= -79.5;
                if !muted {
                    for vc in &path.volume_db_curves {
                        let db = vc.eval(p.get(&vc.param_name));
                        if db <= -79.5 {
                            muted = true;
                            break;
                        }
                        path_db += db;
                    }
                }
                if !muted && path_db > -79.5 {
                    route_linear += db_to_linear(path_db.clamp(-80.0, 15.0));
                }
            }
        }
        if route_linear <= 1e-5 {
            self.target_gain = 0.0;
            return;
        }
        let lin = db_to_linear(common_db.clamp(-80.0, 15.0)) * route_linear.min(4.0) * fade_gain;
        self.target_gain = if lin.is_finite() { lin } else { 0.0 };

        // 5. Autopitch + static/automated semitone pitch.
        let ap_ratio = if let Some(ref ap_param) = self.autopitch_param
            && self.autopitch_root > 1e-3
        {
            (p.get(ap_param) / self.autopitch_root).clamp(0.15, 3.5)
        } else {
            1.0
        };
        let mut semitones = self.base_pitch_semitones;
        for pc in &self.pitch_semitone_curves {
            semitones += pc.eval(p.get(&pc.param_name));
        }
        let ratio = ap_ratio * 2.0f32.powf(semitones.clamp(-36.0, 36.0) / 12.0);
        self.target_pitch = if ratio.is_finite() {
            ratio.clamp(0.15, 4.0)
        } else {
            1.0
        };
    }

    #[inline]
    fn next_sample(&mut self, out_sample_rate: f32, alpha: f32) -> f32 {
        self.smooth_gain += (self.target_gain - self.smooth_gain) * alpha;
        self.smooth_pitch += (self.target_pitch - self.smooth_pitch) * alpha;

        if self.smooth_gain < 1e-5 && self.target_gain < 1e-5 {
            return 0.0;
        }

        let inc = f64::from(self.smooth_pitch * (self.pcm.sample_rate / out_sample_rate));
        let span = (self.pcm.loop_end - self.pcm.loop_start).max(1.0);
        self.phase += inc;
        if self.phase >= self.pcm.loop_end {
            self.phase = self.pcm.loop_start + (self.phase - self.pcm.loop_start).rem_euclid(span);
        }

        let mut s = self.pcm.sample_linear(self.phase);
        let dist_to_end = self.pcm.loop_end - self.phase;
        if self.pcm.fade_len >= 8.0 && dist_to_end < self.pcm.fade_len {
            let t = ((self.pcm.fade_len - dist_to_end) / self.pcm.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let lead_in = self.pcm.sample_linear(self.pcm.loop_start - dist_to_end);
            s = s * (1.0 - w) + lead_in * w;
        }

        s * self.smooth_gain
    }
}

/// Evaluable continuous FMOD Studio event (e.g. `event:/engine_int`).
#[derive(Debug, Clone)]
struct FmodContinuousEvent {
    fluctuation_length_s: f32,
    fluctuation: f32,
    layers: Vec<FmodVoiceLayer>,
    dsp: BusDspChain,
}

impl FmodContinuousEvent {
    fn from_graph(
        ev: &FmodEventGraph,
        pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>,
    ) -> Option<Self> {
        let mut layers = Vec::new();
        for (idx, inst) in ev.instruments.iter().enumerate() {
            if let Some(layer) = FmodVoiceLayer::from_instrument(inst, pool, idx) {
                layers.push(layer);
            }
        }
        if layers.is_empty() {
            return None;
        }
        Some(Self {
            fluctuation_length_s: ev.fluctuation_length_s,
            fluctuation: 0.0,
            layers,
            dsp: BusDspChain::from_effects(&ev.bus_effects),
        })
    }

    fn update_targets(&mut self, mut p: EvalParams) {
        p.fluctuation = self.fluctuation;
        for layer in &mut self.layers {
            layer.update_targets(&p);
        }
    }

    fn next_sample(&mut self, out_sample_rate: f32, alpha: f32) -> f32 {
        let mut sum = 0.0f32;
        for layer in &mut self.layers {
            sum += layer.next_sample(out_sample_rate, alpha);
        }
        self.dsp.process(sum, out_sample_rate)
    }

    fn decay_fluctuation(&mut self, dt_s: f32) {
        if self.fluctuation_length_s > 1e-3 && self.fluctuation > 0.0 {
            self.fluctuation = (self.fluctuation - dt_s / self.fluctuation_length_s).max(0.0);
        } else {
            self.fluctuation = 0.0;
        }
    }
}

/// Pre-decoded bank-native discrete one-shot clips (gear shifts, backfires, turbo blow-off)
/// stored on `AudioEngine` for zero-latency event dispatch.
#[derive(Debug, Clone, Default)]
pub struct FmodOneShotBank {
    pub gear_int: Vec<(Arc<AudioClip>, f32)>,
    pub gear_ext: Vec<(Arc<AudioClip>, f32)>,
    pub backfire_int: Vec<(Arc<AudioClip>, f32)>,
    pub backfire_ext: Vec<(Arc<AudioClip>, f32)>,
    pub blowoff_int: Vec<(Arc<AudioClip>, f32)>,
    pub blowoff_ext: Vec<(Arc<AudioClip>, f32)>,
}

/// Complete real-time native FMOD Studio car synthesizer (runs lock-free inside `cpal`).
#[derive(Debug, Clone)]
pub struct FmodBankSynth {
    pub bank_name: String,
    pub master_volume: f32,
    engine_int: Option<FmodContinuousEvent>,
    engine_ext: Option<FmodContinuousEvent>,
    turbo: Option<FmodContinuousEvent>,
    transmission: Option<FmodContinuousEvent>,
    wind: Option<FmodContinuousEvent>,
    wheel: Option<FmodContinuousEvent>,
    last_gear_idx: i32,
    smooth_int_mix: f32,
    control_countdown: usize,
}

impl FmodBankSynth {
    /// Loads, parses, and decodes all active car events from `resolved` using `game_root`'s `fmod.dll`
    /// Vorbis setup codebook table. Returns the continuous synthesizer, bank summary, and discrete one-shot bank.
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

        // Gather ONLY the unique `(snd_idx, sample_idx)` pairs used by our continuous + one-shot events.
        const CONTINUOUS_PATHS: &[&str] = &[
            "event:/engine_int",
            "event:/engine_ext",
            "event:/turbo",
            "event:/transmission",
            "event:/wind",
            "event:/wheel",
        ];
        const ONESHOT_PATHS: &[&str] = &[
            "event:/gear_int",
            "event:/gear_ext",
            "event:/backfire_int",
            "event:/backfire_ext",
            "event:/blowoff_int",
            "event:/blowoff_ext",
        ];

        let mut needed_continuous = HashSet::new();
        for path in CONTINUOUS_PATHS {
            if let Some(ev) = project.event(path) {
                for inst in &ev.instruments {
                    if let Some(best) = inst
                        .samples
                        .iter()
                        .max_by(|a, b| a.weight.total_cmp(&b.weight))
                    {
                        needed_continuous.insert((best.snd_index, best.sample_index));
                    }
                }
            }
        }

        let mut loop_pool: HashMap<(usize, usize), Arc<FmodPcmLoop>> = HashMap::new();
        for &(snd_idx, smp_idx) in &needed_continuous {
            if let Ok(dec) = project
                .bank
                .decode_sample(&bank_bytes, snd_idx, smp_idx, &codebooks)
                && let Some(lp) = FmodPcmLoop::from_decoded(dec)
            {
                loop_pool.insert((snd_idx, smp_idx), Arc::new(lp));
            }
        }

        let engine_int = project
            .event("event:/engine_int")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));
        let engine_ext = project
            .event("event:/engine_ext")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));
        if engine_int.is_none() && engine_ext.is_none() {
            return None;
        }
        let turbo = project
            .event("event:/turbo")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));
        let transmission = project
            .event("event:/transmission")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));
        let wind = project
            .event("event:/wind")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));
        let wheel = project
            .event("event:/wheel")
            .and_then(|e| FmodContinuousEvent::from_graph(e, &loop_pool));

        // Decode discrete one-shot clips (gear, backfire, blowoff), capping per-event variants cleanly.
        let mut oneshot_cache: HashMap<(usize, usize), Arc<AudioClip>> = HashMap::new();
        let mut decode_oneshot = |path: &str| -> Vec<(Arc<AudioClip>, f32)> {
            let Some(ev) = project.event(path) else {
                return Vec::new();
            };
            let mut out = Vec::new();
            for inst in &ev.instruments {
                for sref in &inst.samples {
                    if out.len() >= 8 {
                        break;
                    }
                    let key = (sref.snd_index, sref.sample_index);
                    let clip = if let Some(cached) = oneshot_cache.get(&key) {
                        Arc::clone(cached)
                    } else if let Ok(dec) =
                        project
                            .bank
                            .decode_sample(&bank_bytes, sref.snd_index, sref.sample_index, &codebooks)
                    {
                        if dec.samples.len() < 128 {
                            continue;
                        }
                        let c = Arc::new(AudioClip {
                            sample_rate: dec.sample_rate,
                            samples: dec.samples,
                        });
                        oneshot_cache.insert(key, Arc::clone(&c));
                        c
                    } else {
                        continue;
                    };
                    let gain = db_to_linear((inst.base_volume_db + sref.volume_db).clamp(-30.0, 6.0))
                        * 0.55;
                    out.push((clip, gain));
                }
            }
            out
        };

        let mut oneshots = FmodOneShotBank::default();
        for path in ONESHOT_PATHS {
            let clips = decode_oneshot(path);
            match *path {
                "event:/gear_int" => oneshots.gear_int = clips,
                "event:/gear_ext" => oneshots.gear_ext = clips,
                "event:/backfire_int" => oneshots.backfire_int = clips,
                "event:/backfire_ext" => oneshots.backfire_ext = clips,
                "event:/blowoff_int" => oneshots.blowoff_int = clips,
                "event:/blowoff_ext" => oneshots.blowoff_ext = clips,
                _ => {}
            }
        }

        let synth = Self {
            bank_name: resolved.bank_name.clone(),
            master_volume: resolved.master_volume.clamp(0.1, 2.0),
            engine_int,
            engine_ext,
            turbo,
            transmission,
            wind,
            wheel,
            last_gear_idx: 1, // Neutral
            smooth_int_mix: 0.0,
            control_countdown: 0,
        };

        Some((synth, summary, oneshots))
    }

    #[must_use]
    pub fn layer_counts(&self) -> (usize, usize) {
        (
            self.engine_int.as_ref().map_or(0, |e| e.layers.len()),
            self.engine_ext.as_ref().map_or(0, |e| e.layers.len()),
        )
    }

    #[must_use]
    pub fn has_wheel_event(&self) -> bool {
        self.wheel.is_some()
    }

    #[must_use]
    pub fn dsp_stage_count(&self) -> usize {
        [
            self.engine_int.as_ref(),
            self.engine_ext.as_ref(),
            self.turbo.as_ref(),
            self.transmission.as_ref(),
            self.wind.as_ref(),
            self.wheel.as_ref(),
        ]
        .into_iter()
        .flatten()
        .map(|e| e.dsp.stage_count())
        .sum()
    }

    /// Synthesizes one mono audio sample from the live FMOD Studio car bank graph.
    ///
    /// Provenance: `ngpfmod_daemon_x64:0x14000a4f0` (interior/exterior view routing),
    /// `ngpfmod_daemon_x64:0x14000aa00` (parameter feed & shift fluctuation envelope).
    pub fn next_sample(&mut self, params: &AudioVehicleParams, out_sample_rate: f32) -> f32 {
        let sr = out_sample_rate.max(8_000.0);

        if self.control_countdown == 0 {
            self.control_countdown = CONTROL_BLOCK_SAMPLES;
            let block_dt = CONTROL_BLOCK_SAMPLES as f32 / sr;

            // Shift fluctuation envelope (`NgpFmodDaemon.exe 0x14000adac`):
            // spike to 1.0 on gear change if idle, else halve if mid-decay; linearly decay over `fluctuation_length`.
            if params.gear_idx != self.last_gear_idx {
                let any_active = self.engine_int.as_ref().is_some_and(|e| e.fluctuation > 0.0)
                    || self.engine_ext.as_ref().is_some_and(|e| e.fluctuation > 0.0)
                    || self
                        .transmission
                        .as_ref()
                        .is_some_and(|e| e.fluctuation > 0.0);
                if any_active {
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
                    self.last_gear_idx = params.gear_idx;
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
                    ev.decay_fluctuation(block_dt);
                }
            }

            let eval = EvalParams {
                rpms: params.engine_rpm.clamp(0.0, 14_000.0),
                throttle: params.throttle.clamp(0.0, 1.0),
                brake: params.brake.clamp(0.0, 1.0),
                fluctuation: 0.0,
                boost: params.boost_norm.clamp(0.0, 1.0),
                wheel_speed_kmh: params.wheel_speed_kmh.clamp(0.0, 350.0),
                car_speed_kmh: (params.speed_mps * 3.6).clamp(0.0, 500.0),
                gear: (params.gear_idx - 1) as f32,
                distance_m: params.camera_distance_m.clamp(0.0, 1500.0),
                cone_angle_deg: params.camera_cone_deg.clamp(0.0, 180.0),
            };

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
            if let Some(ev) = &mut self.wheel {
                ev.update_targets(eval);
            }
        }
        self.control_countdown -= 1;

        // Smooth per-sample gain/pitch interpolation (~4 ms time constant) & view crossfade (~35 ms).
        let alpha_voice = (1.0 / (0.004 * sr)).clamp(1e-5, 0.15);
        let alpha_view = (1.0 / (0.035 * sr)).clamp(1e-5, 0.05);
        let target_int = if params.interior_view { 1.0 } else { 0.0 };
        self.smooth_int_mix += (target_int - self.smooth_int_mix) * alpha_view;
        let ext_mix = 1.0 - self.smooth_int_mix;

        let mut mix = 0.0f32;
        if let Some(ev) = &mut self.engine_int {
            let s = ev.next_sample(sr, alpha_voice);
            if self.engine_ext.is_some() {
                mix += s * self.smooth_int_mix;
            } else {
                mix += s;
            }
        }
        if let Some(ev) = &mut self.engine_ext {
            let s = ev.next_sample(sr, alpha_voice);
            if self.engine_int.is_some() {
                mix += s * ext_mix;
            } else {
                mix += s;
            }
        }
        if let Some(ev) = &mut self.turbo {
            mix += ev.next_sample(sr, alpha_voice);
        }
        if let Some(ev) = &mut self.transmission {
            mix += ev.next_sample(sr, alpha_voice);
        }
        if let Some(ev) = &mut self.wind
            && self.smooth_int_mix > 1e-4
        {
            mix += ev.next_sample(sr, alpha_voice) * self.smooth_int_mix;
        }
        if let Some(ev) = &mut self.wheel {
            mix += ev.next_sample(sr, alpha_voice) * 0.45 * params.grounded_ratio.clamp(0.0, 1.0);
        }

        // Calibrated headroom scaling (all `bus:/internal`, `bus:/external`, `bus:/common/*`
        // mixer bus dB offsets are already baked into each event's layers).
        let out = mix * 0.62 * self.master_volume;
        if out.is_finite() { out } else { 0.0 }
    }
}

#[inline]
fn db_to_linear(db: f32) -> f32 {
    if db <= -79.5 {
        0.0
    } else {
        10.0f32.powf(db / 20.0)
    }
}
