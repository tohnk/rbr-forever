//! Multi-RPM granular engine synthesizer supporting:
//! 1. Native RSF `AudioFMOD/*.bank` Studio event synthesis (`FmodBankSynth` — preferred when present)
//! 2. Stock RBR `.eng` (`ENGI`/`PART`/`WAVE`) multi-RPM granular synthesis with `audio.dat`
//!    `cars.ini` `InsideCutFrequency = 750.0` Hz interior cabin low-pass filtering
//! 3. Harmonic fallback oscillator when no game audio files are present.

use std::path::Path;

use rbr_formats::dat::DatArchive;
use rbr_formats::eng::{EngPart, EngSound};
use rbr_formats::fmod_studio::resolve_fmod_bank_for_car_slot;

use crate::decoder::blackman_sinc_weight;
use crate::dsp::{Biquad, RetailCarTenBandEq, normalize_sample_rate};
use crate::fmod_synth::{FmodBankSynth, FmodOneShotBank};
use crate::mixer::AudioVehicleParams;

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// One RPM × load PCM loop layer parsed from a stock `.eng` file.
#[derive(Debug, Clone)]
struct EngLayer {
    rpm: f32,
    sample_rate: f32,
    samples: Vec<f32>,
    phase: f64,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
}

impl EngLayer {
    fn from_part(part: &EngPart) -> Option<Self> {
        if part.samples.len() < 16
            || !part.rpm.is_finite()
            || part.rpm <= 100.0
            || part.sample_rate == 0
        {
            return None;
        }
        let samples: Vec<f32> = part
            .samples
            .iter()
            .map(|&s| if s.is_finite() { s.clamp(-1.0, 1.0) } else { 0.0 })
            .collect();
        let n = samples.len();
        let max_pos = (n - 1) as f64;
        // Pick exact pitch-cycle granular markers (`grain_cycles`) cleanly inside `[0.15N, 0.85N]`
        // so looping wraps on an exact firing-cycle boundary without harmonic phase cancellation.
        let valid_cycles: Vec<f64> = part
            .grain_cycles
            .iter()
            .copied()
            .filter(|g| g.is_finite() && *g >= 0.0 && *g < max_pos)
            .collect();
        let (loop_start, loop_end) = if valid_cycles.len() >= 6 {
            let i0 = valid_cycles.len() / 5;
            let i1 = (valid_cycles.len() * 4) / 5;
            let s0 = valid_cycles[i0];
            let s1 = valid_cycles[i1];
            if s1 > s0 + 64.0 && s1 < max_pos {
                (s0, s1)
            } else {
                ((n as f64) * 0.15, (n as f64) * 0.85)
            }
        } else {
            ((n as f64) * 0.15, (n as f64) * 0.85)
        };
        let span = (loop_end - loop_start).max(1.0);
        // Crossfade over 1 firing cycle (capped to 256 samples & available pre-loop lead-in).
        let cycle_len = if valid_cycles.len() >= 3 {
            (valid_cycles[2] - valid_cycles[1]).clamp(24.0, 256.0)
        } else {
            128.0
        };
        let fade_len = cycle_len.min(loop_start).min(span * 0.25);

        Some(Self {
            rpm: part.rpm,
            sample_rate: (part.sample_rate as f32).clamp(8_000.0, 192_000.0),
            samples,
            phase: loop_start,
            loop_start,
            loop_end,
            fade_len,
        })
    }

    fn reset(&mut self) {
        self.phase = self.loop_start;
    }

    #[inline]
    fn sample_interp(&self, pos: f64, inc: f64) -> f32 {
        let max_idx = self.samples.len() - 1;
        if inc <= 1.05 {
            let p = pos.clamp(0.0, max_idx as f64);
            let i0 = p.floor() as usize;
            let i1 = (i0 + 1).min(max_idx);
            let frac = (p - i0 as f64) as f32;
            let a = self.samples[i0];
            let b = self.samples[i1];
            return a + (b - a) * frac;
        }
        let cutoff = 0.40 / inc;
        let half_taps: isize = ((8.0 * inc).ceil() as isize).clamp(12, 48);
        let half_w = half_taps as f64;
        let base = pos.floor() as isize;
        let max_i = max_idx as isize;
        let mut acc = 0.0f64;
        let mut wsum = 0.0f64;
        for k in -half_taps..=half_taps {
            let si = (base + k).clamp(0, max_i) as usize;
            let d = pos - (base + k) as f64;
            let w = blackman_sinc_weight(d, cutoff, half_w);
            acc += f64::from(self.samples[si]) * w;
            wsum += w;
        }
        if wsum.abs() > 1e-12 {
            (acc / wsum) as f32
        } else {
            0.0
        }
    }

    #[inline]
    fn next_sample(&mut self, target_rpm: f32, out_sample_rate: f32, doppler_pitch: f32) -> f32 {
        let pitch_ratio = (target_rpm / self.rpm).clamp(0.35, 2.6) * doppler_pitch;
        let inc = f64::from(pitch_ratio * (self.sample_rate / out_sample_rate));
        if !inc.is_finite() || inc <= 0.0 {
            return 0.0;
        }
        let span = (self.loop_end - self.loop_start).max(1.0);
        self.phase += inc;
        if !self.phase.is_finite() {
            self.phase = self.loop_start;
        }
        if self.phase >= self.loop_end {
            self.phase = self.loop_start + (self.phase - self.loop_start).rem_euclid(span);
        }
        let mut s = self.sample_interp(self.phase, inc);
        // Raised-cosine pre-loop crossfade over the final `fade_len` samples before `loop_end`.
        let dist_to_end = self.loop_end - self.phase;
        if self.fade_len >= 8.0 && dist_to_end < self.fade_len {
            let t = ((self.fade_len - dist_to_end) / self.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let lead_in = self.sample_interp(self.loop_start - dist_to_end, inc);
            s = s * (1.0 - w) + lead_in * w;
        }
        s
    }
}

/// Parsed FMOD bank metadata summary (for HUD / diagnostics).
#[derive(Debug, Clone)]
pub struct FmodBankSummary {
    pub bank_name: String,
    pub total_samples: usize,
    pub pcm16_samples: usize,
    pub vorbis_samples: usize,
}

/// Real-time engine audio synthesizer (prefers native RSF FMOD Studio `.bank`, falls back to `.eng`
/// granular synthesis, then harmonic oscillator).
#[derive(Debug, Clone)]
pub struct EngineSynth {
    pub bank_label: String,
    pub fmod_bank: Option<FmodBankSummary>,
    fmod_synth: Option<FmodBankSynth>,
    on_load: Vec<EngLayer>,
    off_load: Vec<EngLayer>,
    fallback_phase: f64,
    turbo_phase: f64,
    cabin_lp: Biquad,
    /// Retail `audio.dat` `cars.ini` `Car%d_LowShelfAmp = 2.0 dB @ Car%d_LowShelfFrequency = 200.0 Hz` (`rbr:0x004b1810`).
    low_shelf: Biquad,
    /// Optional retail 10-band car EQ (`audio.ini` `EnableEQOnCars`, non-FMOD path only; `RBR!0x004dda40`).
    car_eq: RetailCarTenBandEq,
    cabin_sr: f32,
}

impl EngineSynth {
    /// Loads the best available engine audio bank for `car_name`:
    /// 1. Native RSF `AudioFMOD/*.bank` Studio event synthesizer (all 57 banks supported)
    /// 2. Stock `audio.dat` `.eng` multi-RPM granular bank (`subaru.eng`, `mitsu.eng`, `Saxo.eng`, etc.)
    /// 3. Clean harmonic fallback oscillator if game data is absent.
    #[must_use]
    pub fn load_for_car(game_root: &Path, car_name: &str) -> Self {
        Self::load_for_car_with_slot(game_root, None, car_name).0
    }

    /// Loads engine audio bank honoring optional `[CarXX]` slot overrides in `AudioFMOD.ini`,
    /// returning both the continuous synthesizer and discrete FMOD Studio event bank (if active).
    #[must_use]
    pub fn load_for_car_with_oneshots(
        game_root: &Path,
        car_name: &str,
    ) -> (Self, Option<FmodOneShotBank>) {
        Self::load_for_car_with_slot(game_root, None, car_name)
    }

    /// Loads engine audio bank with explicit optional `car_slot` for `AudioFMOD/AudioFMOD.ini`
    /// `[CarXX]` `bankName` and `masterVolume` resolution (`0x1400085a0`, `0x14000b430`).
    #[must_use]
    pub fn load_for_car_with_slot(
        game_root: &Path,
        car_slot: Option<usize>,
        car_name: &str,
    ) -> (Self, Option<FmodOneShotBank>) {
        if let Some(resolved) = resolve_fmod_bank_for_car_slot(game_root, car_slot, car_name, None)
            && let Some((fmod, summary, oneshots)) = FmodBankSynth::load(game_root, &resolved)
        {
            let label = format!("FMOD:{}", summary.bank_name);
            let synth = Self {
                bank_label: label,
                fmod_bank: Some(summary),
                fmod_synth: Some(fmod),
                on_load: Vec::new(),
                off_load: Vec::new(),
                fallback_phase: 0.0,
                turbo_phase: 0.0,
                cabin_lp: Biquad::lowpass(48_000.0, 750.0, 0.707),
                low_shelf: Biquad::low_shelf(48_000.0, 200.0, 2.0),
                car_eq: RetailCarTenBandEq::default(),
                cabin_sr: 48_000.0,
            };
            return (synth, Some(oneshots));
        }

        let dat_path = game_root.join("audio.dat");
        if let Ok(dat_bytes) = std::fs::read(&dat_path)
            && let Ok(archive) = DatArchive::parse(&dat_bytes)
        {
            let eng_name = select_eng_filename(car_name);
            let entry = archive
                .find_by_path_suffix(eng_name)
                .or_else(|| archive.find_by_path_suffix("subaru.eng"));
            if let Some(e) = entry
                && let Some(raw) = archive.entry_bytes(&dat_bytes, e)
                && let Ok(eng) = EngSound::parse(raw)
            {
                return (Self::from_eng(e.name.clone(), &eng, None), None);
            }
        }

        (
            Self {
                bank_label: "synthetic fallback".to_string(),
                fmod_bank: None,
                fmod_synth: None,
                on_load: Vec::new(),
                off_load: Vec::new(),
                fallback_phase: 0.0,
                turbo_phase: 0.0,
                cabin_lp: Biquad::lowpass(48_000.0, 750.0, 0.707),
                low_shelf: Biquad::low_shelf(48_000.0, 200.0, 2.0),
                car_eq: RetailCarTenBandEq::default(),
                cabin_sr: 48_000.0,
            },
            None,
        )
    }

    #[must_use]
    pub fn from_eng(
        bank_label: String,
        eng: &EngSound,
        fmod_bank: Option<FmodBankSummary>,
    ) -> Self {
        let mut on_load = Vec::new();
        let mut off_load = Vec::new();
        for part in &eng.parts {
            if let Some(layer) = EngLayer::from_part(part) {
                if part.load >= 50 {
                    on_load.push(layer);
                } else {
                    off_load.push(layer);
                }
            }
        }
        on_load.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
        off_load.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
        if on_load.is_empty() && !off_load.is_empty() {
            on_load = off_load.clone();
        }
        if off_load.is_empty() && !on_load.is_empty() {
            off_load = on_load.clone();
        }
        Self {
            bank_label,
            fmod_bank,
            fmod_synth: None,
            on_load,
            off_load,
            fallback_phase: 0.0,
            turbo_phase: 0.0,
            cabin_lp: Biquad::lowpass(48_000.0, 750.0, 0.707),
            low_shelf: Biquad::low_shelf(48_000.0, 200.0, 2.0),
            car_eq: RetailCarTenBandEq::default(),
            cabin_sr: 48_000.0,
        }
    }

    /// Wraps a constructed `FmodBankSynth` inside an `EngineSynth` (for end-to-end mixer tests).
    #[must_use]
    pub fn from_fmod_synth(fmod: FmodBankSynth) -> Self {
        let bank_label = format!("FMOD:{}", fmod.bank_name);
        Self {
            bank_label,
            fmod_bank: None,
            fmod_synth: Some(fmod),
            on_load: Vec::new(),
            off_load: Vec::new(),
            fallback_phase: 0.0,
            turbo_phase: 0.0,
            cabin_lp: Biquad::lowpass(48_000.0, 750.0, 0.707),
            low_shelf: Biquad::low_shelf(48_000.0, 200.0, 2.0),
            car_eq: RetailCarTenBandEq::default(),
            cabin_sr: 48_000.0,
        }
    }

    /// Pre-prepares all DSP filters & FMOD bus chains for `sample_rate` off the RT thread.
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        if let Some(fmod) = &mut self.fmod_synth {
            fmod.prepare(sr);
        }
        if (self.cabin_sr - sr).abs() > 0.5 {
            // Retail `audio.dat` `cars.ini`: `InsideCutFrequency = 750.0`,
            // `Car%d_LowShelfAmp = 2.0 dB @ Car%d_LowShelfFrequency = 200.0 Hz` (`rbr:0x004b1810`).
            self.cabin_lp = Biquad::lowpass(sr, 750.0, 0.707);
            self.low_shelf = Biquad::low_shelf(sr, 200.0, 2.0);
            self.cabin_sr = sr;
        }
        self.car_eq.prepare(sr);
    }

    /// Configures retail `audio.ini` 10-band Car EQ (`EnableEQOnCars`, active only on stock `.eng`
    /// / fallback synthesis — never double-applied to FMOD banks).
    pub fn configure_car_eq(&mut self, enabled: bool, noload: [f32; 10], fullload: [f32; 10]) {
        self.car_eq.configure(enabled, noload, fullload);
    }

    /// True when an active FMOD Studio bank owns `event:/wind`.
    #[must_use]
    pub fn has_fmod_wind(&self) -> bool {
        self.fmod_synth
            .as_ref()
            .is_some_and(FmodBankSynth::has_wind_event)
    }

    /// Resets engine synthesis phases, cabin filter state, and FMOD shift/DSP states (RT-safe).
    pub fn reset(&mut self) {
        self.reset_with_gear(1);
    }

    /// Resets engine synthesis state while aligning FMOD `last_gear_idx` to `initial_gear_idx`.
    pub fn reset_with_gear(&mut self, initial_gear_idx: i32) {
        self.fallback_phase = 0.0;
        self.turbo_phase = 0.0;
        self.cabin_lp.reset();
        self.low_shelf.reset();
        self.car_eq.reset();
        for l in &mut self.on_load {
            l.reset();
        }
        for l in &mut self.off_load {
            l.reset();
        }
        if let Some(fmod) = &mut self.fmod_synth {
            fmod.reset_with_gear(initial_gear_idx);
        }
    }

    #[must_use]
    pub fn has_pcm_layers(&self) -> bool {
        self.fmod_synth.is_some() || !self.on_load.is_empty()
    }

    #[must_use]
    pub fn is_fmod_active(&self) -> bool {
        self.fmod_synth.is_some()
    }

    #[must_use]
    pub fn fmod_synth(&self) -> Option<&FmodBankSynth> {
        self.fmod_synth.as_ref()
    }

    pub fn fmod_synth_mut(&mut self) -> Option<&mut FmodBankSynth> {
        self.fmod_synth.as_mut()
    }

    /// Synthesizes one stereo sample `(L, R)` using physical telemetry for FMOD/layer evaluation
    /// and `doppler_pitch` strictly for playback pitch shifting.
    pub fn next_stereo_sample_full(
        &mut self,
        params: &AudioVehicleParams,
        out_sample_rate: f32,
        doppler_pitch: f32,
    ) -> (f32, f32) {
        let sr = normalize_sample_rate(out_sample_rate);
        let doppler = sanitize_f32(doppler_pitch, 1.0).clamp(0.5, 2.0);
        if let Some(fmod) = &mut self.fmod_synth {
            return fmod.next_stereo_sample(params, sr, doppler);
        }
        if !params.engine_running || sanitize_f32(params.engine_rpm, 0.0) < 100.0 {
            return (0.0, 0.0);
        }
        let s = self.next_eng_or_fallback(
            params.engine_rpm,
            params.throttle,
            params.interior_view,
            sr,
            doppler,
        );
        (s, s)
    }

    /// Synthesizes one mono sample using the full vehicle audio telemetry frame.
    pub fn next_sample_full(
        &mut self,
        params: &AudioVehicleParams,
        out_sample_rate: f32,
    ) -> f32 {
        let (l, r) = self.next_stereo_sample_full(params, out_sample_rate, 1.0);
        0.5 * (l + r)
    }

    /// Synthesizes one mono sample at `out_sample_rate` for the instantaneous engine state.
    pub fn next_sample(
        &mut self,
        rpm: f32,
        throttle: f32,
        interior_view: bool,
        out_sample_rate: f32,
    ) -> f32 {
        let sr = normalize_sample_rate(out_sample_rate);
        if let Some(fmod) = &mut self.fmod_synth {
            let params = AudioVehicleParams {
                engine_rpm: sanitize_f32(rpm, 1100.0),
                throttle: sanitize_f32(throttle, 0.0),
                interior_view,
                camera_distance_m: if interior_view { 0.5 } else { 4.5 },
                camera_cone_deg: if interior_view { 0.0 } else { 165.0 },
                ..Default::default()
            };
            return fmod.next_sample(&params, sr);
        }
        self.next_eng_or_fallback(rpm, throttle, interior_view, sr, 1.0)
    }

    fn next_eng_or_fallback(
        &mut self,
        rpm: f32,
        throttle: f32,
        interior_view: bool,
        sr: f32,
        doppler_pitch: f32,
    ) -> f32 {
        let raw_rpm = sanitize_f32(rpm, 0.0);
        if raw_rpm < 100.0 {
            return 0.0;
        }
        let rpm_clamped = raw_rpm.clamp(500.0, 12_000.0);
        let load = sanitize_f32(throttle, 0.0).clamp(0.0, 1.0);
        if (self.cabin_sr - sr).abs() > 0.5 {
            self.cabin_lp = Biquad::lowpass(sr, 750.0, 0.707);
            self.low_shelf = Biquad::low_shelf(sr, 200.0, 2.0);
            self.car_eq.prepare(sr);
            self.cabin_sr = sr;
        }

        let raw = if !self.on_load.is_empty() {
            let on = eval_band_stack(&mut self.on_load, rpm_clamped, sr, doppler_pitch);
            let off = eval_band_stack(&mut self.off_load, rpm_clamped, sr, doppler_pitch);
            let blended = off * (1.0 - load) + on * load;
            // Subtle load-driven punch + turbo whine above 3400 RPM
            let gain = 0.62 + 0.38 * load;
            blended * gain
        } else {
            // Pure harmonic fallback (4-cylinder boxer firing at 2 * RPM / 60 Hz)
            let f0 = f64::from((rpm_clamped / 30.0) * doppler_pitch);
            self.fallback_phase = (self.fallback_phase + f0 / f64::from(sr)) % 1.0;
            let t = self.fallback_phase * std::f64::consts::TAU;
            let sig = 0.50 * t.sin()
                + 0.28 * (2.0 * t).sin()
                + 0.14 * (3.0 * t).sin()
                + 0.08 * (4.0 * t).sin();
            (sig as f32) * (0.28 + 0.35 * load)
        };

        // Light turbo spool whine above 3200 RPM under load
        let turbo_env = ((rpm_clamped - 3200.0) / 4000.0).clamp(0.0, 1.0) * load;
        let turbo_hz = f64::from((1800.0 + (rpm_clamped - 3000.0).max(0.0) * 0.65) * doppler_pitch);
        self.turbo_phase = (self.turbo_phase + turbo_hz / f64::from(sr)) % 1.0;
        let turbo = (self.turbo_phase * std::f64::consts::TAU).sin() as f32 * turbo_env * 0.05;

        let combined = self.low_shelf.process(raw + turbo);
        let eqed = self.car_eq.process(combined, load);
        // Authentic retail `cars.ini` `InsideCutFrequency = 750.0` Hz cabin low-pass filter.
        let filtered = self.cabin_lp.process(eqed);
        let out = if interior_view {
            filtered * 0.85 + eqed * 0.15
        } else {
            eqed
        };
        if out.is_finite() { out } else { 0.0 }
    }
}

fn eval_band_stack(
    layers: &mut [EngLayer],
    rpm: f32,
    out_sample_rate: f32,
    doppler_pitch: f32,
) -> f32 {
    if layers.is_empty() {
        return 0.0;
    }
    if layers.len() == 1 || rpm <= layers[0].rpm {
        return layers[0].next_sample(rpm, out_sample_rate, doppler_pitch);
    }
    let last = layers.len() - 1;
    if rpm >= layers[last].rpm {
        return layers[last].next_sample(rpm, out_sample_rate, doppler_pitch);
    }
    let mut hi_idx = 1usize;
    while hi_idx < last && layers[hi_idx].rpm < rpm {
        hi_idx += 1;
    }
    let lo_idx = hi_idx - 1;
    let r_lo = layers[lo_idx].rpm;
    let r_hi = layers[hi_idx].rpm;
    let t = ((rpm - r_lo) / (r_hi - r_lo).max(1.0)).clamp(0.0, 1.0);
    let s_lo = layers[lo_idx].next_sample(rpm, out_sample_rate, doppler_pitch);
    let s_hi = layers[hi_idx].next_sample(rpm, out_sample_rate, doppler_pitch);
    s_lo * (1.0 - t) + s_hi * t
}

fn select_eng_filename(car_name: &str) -> &'static str {
    let low = car_name.to_ascii_lowercase();
    if low.contains("mitsu") || low.contains("lancer") || low.contains("evo") {
        "mitsu.eng"
    } else if low.contains("saxo") || low.contains("c2") || low.contains("citroen") || low.contains("206") {
        "Saxo.eng"
    } else if low.contains("fiat") || low.contains("abarth") || low.contains("punto") {
        "fiat.eng"
    } else if low.contains("vaux") || low.contains("opel") || low.contains("corsa") {
        "vaux.eng"
    } else if low.contains("subaru") && (low.contains("00") || low.contains("99")) {
        "subaru2.eng"
    } else {
        "subaru.eng"
    }
}
