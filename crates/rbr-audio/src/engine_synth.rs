//! Multi-RPM on/off-load engine synthesizer driven by native RSF FMOD Studio
//! `AudioFMOD/*.bank` graphs (pure-Rust FSB5 Vorbis + `RIFF/FEV`) with automatic fallback to
//! stock RBR `.eng` (`ENGI`/`PART`/`WAVE`) banks from `audio.dat`.

use std::fs;
use std::path::Path;

use rbr_formats::dat::DatArchive;
use rbr_formats::eng::{EngPart, EngSound};
use rbr_formats::fmod_studio::resolve_fmod_bank_for_car;

use crate::fmod_synth::{FmodBankSynth, FmodOneShotBank};
use crate::mixer::AudioVehicleParams;

/// Summary metadata for a matched RSF `AudioFMOD/*.bank` file (if present for the active car).
#[derive(Debug, Clone)]
pub struct FmodBankSummary {
    pub bank_name: String,
    pub total_samples: usize,
    pub pcm16_samples: usize,
    pub vorbis_samples: usize,
}

#[derive(Debug, Clone)]
struct EngLayer {
    rpm: f32,
    sample_rate: f32,
    samples: Vec<f32>,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
    phase: f64,
}

impl EngLayer {
    fn from_part(part: &EngPart) -> Option<Self> {
        if part.samples.len() < 128 || part.rpm <= 100.0 || part.sample_rate == 0 {
            return None;
        }
        let max_pos = (part.samples.len() - 2) as f64;
        const TARGET_FADE: f64 = 96.0;

        // Pick sub-sample exact firing-cycle markers from `grain_cycles` with enough pre-loop
        // lead-in (`loop_start >= fade_len`) so the tail crossfades seamlessly into `loop_start`.
        let (loop_start, loop_end) = if part.grain_cycles.len() >= 4 {
            let start = part
                .grain_cycles
                .iter()
                .copied()
                .find(|&g| g >= TARGET_FADE && g <= max_pos * 0.35)
                .or_else(|| {
                    part.grain_cycles
                        .get(1)
                        .copied()
                        .filter(|&g| g >= 16.0 && g <= max_pos * 0.35)
                })
                .unwrap_or(TARGET_FADE.min(max_pos * 0.25));
            let end = part
                .grain_cycles
                .iter()
                .rev()
                .copied()
                .find(|&g| g <= max_pos && g > start + 256.0)
                .unwrap_or(max_pos);
            (start, end)
        } else {
            (TARGET_FADE.min(max_pos * 0.25), max_pos)
        };

        let span = (loop_end - loop_start).max(1.0);
        let fade_len = TARGET_FADE.min(loop_start).min(span * 0.25);

        Some(Self {
            rpm: part.rpm,
            sample_rate: part.sample_rate as f32,
            samples: part.samples.clone(),
            loop_start,
            loop_end,
            fade_len,
            phase: loop_start,
        })
    }

    #[inline]
    fn sample_linear(&self, pos: f64) -> f32 {
        let clamped = pos.clamp(0.0, (self.samples.len() - 1) as f64);
        let idx = clamped.floor() as usize;
        let next = (idx + 1).min(self.samples.len() - 1);
        let frac = (clamped - idx as f64) as f32;
        self.samples[idx] * (1.0 - frac) + self.samples[next] * frac
    }

    fn next_sample(&mut self, target_rpm: f32, out_sample_rate: f32) -> f32 {
        let ratio = (target_rpm / self.rpm).clamp(0.45, 2.25);
        let inc = f64::from(ratio * (self.sample_rate / out_sample_rate));
        let span = (self.loop_end - self.loop_start).max(1.0);

        self.phase += inc;
        if self.phase >= self.loop_end {
            self.phase = self.loop_start + (self.phase - self.loop_start).rem_euclid(span);
        }

        let mut s = self.sample_linear(self.phase);

        // Pre-loop lead-in raised-cosine crossfade: as `phase` approaches `loop_end` (dist_to_end -> 0),
        // crossfade smoothly into `samples[loop_start - dist_to_end]`, which arrives continuously at
        // `samples[loop_start]` right as `phase` wraps to `loop_start`!
        let dist_to_end = self.loop_end - self.phase;
        if self.fade_len >= 8.0 && dist_to_end < self.fade_len {
            let t = ((self.fade_len - dist_to_end) / self.fade_len).clamp(0.0, 1.0) as f32;
            let w = 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
            let lead_in = self.sample_linear(self.loop_start - dist_to_end);
            s = s * (1.0 - w) + lead_in * w;
        }
        s
    }
}

/// Real-time continuous engine audio synthesizer.
#[derive(Debug, Clone)]
pub struct EngineSynth {
    pub bank_label: String,
    pub fmod_bank: Option<FmodBankSummary>,
    fmod_synth: Option<FmodBankSynth>,
    on_load: Vec<EngLayer>,
    off_load: Vec<EngLayer>,
    /// Fallback harmonic phase when no `.eng` archive or FMOD bank is available.
    fallback_phase: f64,
    /// Subtle turbo spool phase (used for stock `.eng` banks only).
    turbo_phase: f64,
    /// Single-pole low-pass filter state for interior/bonnet cabin muffle (`InsideCutFrequency`).
    lp_state: f32,
}

impl EngineSynth {
    /// Loads the best matching native RSF `AudioFMOD/*.bank` (when present for `car_name`) or
    /// falls back to the matching stock `.eng` engine bank from `game_root/audio.dat`.
    #[must_use]
    pub fn load_for_car(game_root: &Path, car_name: &str) -> Self {
        Self::load_for_car_with_oneshots(game_root, car_name).0
    }

    /// Loads engine synthesis plus any bank-native discrete one-shot clips (gear, backfire, BOV).
    #[must_use]
    pub fn load_for_car_with_oneshots(
        game_root: &Path,
        car_name: &str,
    ) -> (Self, Option<FmodOneShotBank>) {
        // 1. Prefer native pure-Rust RSF FMOD Studio `.bank` audio when matched and decodable!
        if let Some(resolved) = resolve_fmod_bank_for_car(game_root, car_name, None)
            && let Some((fmod_synth, summary, oneshots)) = FmodBankSynth::load(game_root, &resolved)
        {
            let label = format!("FMOD:{}", summary.bank_name);
            return (
                Self {
                    bank_label: label,
                    fmod_bank: Some(summary),
                    fmod_synth: Some(fmod_synth),
                    on_load: Vec::new(),
                    off_load: Vec::new(),
                    fallback_phase: 0.0,
                    turbo_phase: 0.0,
                    lp_state: 0.0,
                },
                Some(oneshots),
            );
        }

        // 2. Clean fallback to stock RBR `.eng` multi-RPM engine banks in `audio.dat`.
        let eng_choice = select_eng_filename(car_name);
        let dat_path = game_root.join("audio.dat");
        if let Ok(dat_bytes) = fs::read(&dat_path)
            && let Ok(archive) = DatArchive::parse(&dat_bytes)
        {
            let candidates = [eng_choice, "subaru.eng", "mitsu.eng", "fiat.eng", "Saxo.eng"];
            for cand in candidates {
                if let Some(entry) = archive.find_file(cand)
                    && let Some(raw) = archive.entry_bytes(&dat_bytes, entry)
                    && let Ok(eng) = EngSound::parse(raw)
                {
                    return (Self::from_eng(cand.to_string(), &eng, None), None);
                }
            }
        }

        // 3. Procedural fallback if neither `AudioFMOD/` nor `audio.dat` is present.
        (
            Self {
                bank_label: "synthetic-fallback".to_string(),
                fmod_bank: None,
                fmod_synth: None,
                on_load: Vec::new(),
                off_load: Vec::new(),
                fallback_phase: 0.0,
                turbo_phase: 0.0,
                lp_state: 0.0,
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
            lp_state: 0.0,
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

    /// Synthesizes one mono sample using the full vehicle audio telemetry frame (drives all
    /// FMOD Studio event parameters cleanly when an RSF `.bank` is active).
    pub fn next_sample_full(
        &mut self,
        params: &AudioVehicleParams,
        out_sample_rate: f32,
    ) -> f32 {
        if let Some(fmod) = &mut self.fmod_synth {
            return fmod.next_sample(params, out_sample_rate);
        }
        self.next_sample(
            params.engine_rpm,
            params.throttle,
            params.interior_view,
            out_sample_rate,
        )
    }

    /// Synthesizes one mono sample at `out_sample_rate` for the instantaneous engine state.
    pub fn next_sample(
        &mut self,
        rpm: f32,
        throttle: f32,
        interior_view: bool,
        out_sample_rate: f32,
    ) -> f32 {
        if let Some(fmod) = &mut self.fmod_synth {
            let params = AudioVehicleParams {
                engine_rpm: rpm,
                throttle,
                interior_view,
                camera_distance_m: if interior_view { 0.5 } else { 4.5 },
                camera_cone_deg: if interior_view { 0.0 } else { 165.0 },
                ..AudioVehicleParams::default()
            };
            return fmod.next_sample(&params, out_sample_rate);
        }
        let clamped_rpm = rpm.clamp(700.0, 10500.0);
        let load = throttle.clamp(0.0, 1.0);

        let raw = if self.on_load.is_empty() {
            // Simple 4-cylinder harmonic fallback.
            let firing_hz = (clamped_rpm / 60.0) * 2.0;
            self.fallback_phase =
                (self.fallback_phase + f64::from(firing_hz / out_sample_rate)) % 1.0;
            let p = self.fallback_phase as f32 * std::f32::consts::TAU;
            (p.sin() * 0.45 + (p * 2.0).sin() * 0.3 + (p * 3.0).sin() * 0.15)
                * (0.25 + 0.45 * load)
        } else {
            let on_s = eval_band_stack(&mut self.on_load, clamped_rpm, out_sample_rate);
            let off_s = eval_band_stack(&mut self.off_load, clamped_rpm, out_sample_rate);
            off_s * (1.0 - load) + on_s * load
        };

        // Subtle high-RPM turbo spool whistle on throttle.
        let boost = ((clamped_rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * load;
        let turbo_hz = 1600.0 + clamped_rpm * 0.35;
        self.turbo_phase = (self.turbo_phase + f64::from(turbo_hz / out_sample_rate)) % 1.0;
        let turbo_s = (self.turbo_phase as f32 * std::f32::consts::TAU).sin() * boost * 0.035;

        let mut sig = raw * (0.48 + 0.32 * load) + turbo_s;

        // Cabin muffle filter when in bonnet/interior view (`InsideCutFrequency` ~ 1200 Hz).
        if interior_view {
            let cutoff = 1200.0f32;
            let rc = 1.0 / (std::f32::consts::TAU * cutoff);
            let dt = 1.0 / out_sample_rate.max(1.0);
            let alpha = dt / (rc + dt);
            self.lp_state += alpha * (sig - self.lp_state);
            sig = self.lp_state * 0.85 + sig * 0.15;
        } else {
            self.lp_state = sig;
        }

        sig
    }
}

fn eval_band_stack(layers: &mut [EngLayer], rpm: f32, out_sample_rate: f32) -> f32 {
    if layers.len() == 1 {
        return layers[0].next_sample(rpm, out_sample_rate);
    }
    // Find bounding pair (lo_idx, hi_idx) for `rpm` and crossfade smoothly.
    let hi_idx = layers
        .iter()
        .position(|l| l.rpm >= rpm)
        .unwrap_or(layers.len() - 1);
    let lo_idx = hi_idx.saturating_sub(1);

    if lo_idx == hi_idx {
        return layers[lo_idx].next_sample(rpm, out_sample_rate);
    }
    let lo_rpm = layers[lo_idx].rpm;
    let hi_rpm = layers[hi_idx].rpm;
    let t = ((rpm - lo_rpm) / (hi_rpm - lo_rpm).max(1.0)).clamp(0.0, 1.0);
    // Equal-power crossfade keeps perceived loudness flat across RPM bands.
    let g_lo = ((1.0 - t) * std::f32::consts::FRAC_PI_2).sin();
    let g_hi = (t * std::f32::consts::FRAC_PI_2).sin();
    let s_lo = layers[lo_idx].next_sample(rpm, out_sample_rate);
    let s_hi = layers[hi_idx].next_sample(rpm, out_sample_rate);
    s_lo * g_lo + s_hi * g_hi
}

fn select_eng_filename(car_name: &str) -> &'static str {
    let low = car_name.to_ascii_lowercase();
    if low.contains("abarth") || low.contains("fiat") || low.contains("lancia") || low.contains("alfa") {
        "fiat.eng"
    } else if low.contains("mitsu") || low.contains("evo") || low.contains("lancer") {
        "mitsu.eng"
    } else if low.contains("saxo")
        || low.contains("citroen")
        || low.contains("xsara")
        || low.contains("peugeot")
        || low.contains("clio")
        || low.contains("206")
        || low.contains("208")
        || low.contains("c2")
    {
        "Saxo.eng"
    } else if low.contains("vaux") || low.contains("opel") || low.contains("corsa") || low.contains("astra") {
        "vaux.eng"
    } else if low.contains("porsche") || low.contains("vw") || low.contains("polo") || low.contains("golf") {
        "bubbla.eng"
    } else if low.contains("impreza") || low.contains("subaru") {
        "subaru2.eng"
    } else {
        "subaru.eng"
    }
}
