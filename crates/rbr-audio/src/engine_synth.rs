//! Multi-RPM granular engine synthesizer supporting:
//! 1. Native RSF `AudioFMOD/*.bank` Studio event synthesis (`FmodBankSynth` — preferred when present)
//! 2. Stock RBR `.eng` (`ENGI`/`PART`/`WAVE`) multi-RPM granular synthesis with retail `MixScale`
//!    4:1 peak compression (`RBR!0x004d99f0`), hardcoded `400.0 Hz` 1-pole bilinear interior LP at
//!    gain `2.0` (`RBR!0x004ceda0`), exterior-only `> 2500 RPM` low-shelf (`RBR!0x004cee1c`), and
//!    authentic `Audio/Cars/Effects/{turbo,trans}.wav` mechanical layers
//! 3. Harmonic fallback oscillator when no game audio files are present.

use std::path::Path;

use rbr_formats::dat::DatArchive;
use rbr_formats::eng::{EngPart, EngSound};
use rbr_formats::fmod_studio::resolve_fmod_bank_for_car_slot;

use crate::decoder::{
    AudioClip, blackman_sinc_weight, decode_wav, decode_wav_loop_points, load_audio_file,
};
use crate::dsp::{RetailCarTenBandEq, RetailInteriorLp, normalize_sample_rate};
use crate::fmod_synth::{FmodBankSynth, FmodOneShotBank};
use crate::mixer::{AudioVehicleParams, MusicMode};

/// Retail `RBR!0x004d99f0` (`MixScale`): applies Q8 load+RPM pre-gain
/// `pre_gain = 1.0 + 0.5 * load + min(rpm, 8000.0) / 8000.0` (`[1.0, 2.5]`) BEFORE the stateless
/// 4:1 compressor above `±0.5` (`±0x4000` in i16).
///
/// Provenance: rbr_sse_non4gb:0x004d99f0
#[inline]
pub(crate) fn mix_scale_compress(x: f32, load: f32, rpm: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let l = sanitize_f32(load, 0.0).clamp(0.0, 1.0);
    let r = sanitize_f32(rpm, 0.0).clamp(0.0, 8_000.0);
    let pre_gain = 1.0 + 0.5 * l + r / 8_000.0;
    let s = x * pre_gain;
    if s > 0.5 {
        0.5 + (s - 0.5) * 0.25
    } else if s < -0.5 {
        -0.5 + (s + 0.5) * 0.25
    } else {
        s
    }
}

/// Seamless looping mechanical WAV layer (`turbo.wav`, `trans.wav`) with zero RT allocations.
#[derive(Debug, Clone)]
struct MechanicalLoop {
    sample_rate: f32,
    samples: Vec<f32>,
    phase: f64,
    loop_start: f64,
    loop_end: f64,
    fade_len: f64,
}

impl MechanicalLoop {
    fn from_clip(clip: AudioClip, loop_points: Option<(u32, u32)>) -> Option<Self> {
        let n = clip.samples.len();
        if n < 16 || clip.sample_rate == 0 {
            return None;
        }
        let samples: Vec<f32> = clip
            .samples
            .into_iter()
            .map(|s| if s.is_finite() { s.clamp(-1.0, 1.0) } else { 0.0 })
            .collect();
        let (loop_start, loop_end) = if let Some((s, e)) = loop_points
            && (e as usize) > (s as usize) + 16
            && (e as usize) < n
        {
            (f64::from(s), f64::from(e))
        } else {
            ((n as f64) * 0.12, (n as f64) * 0.88)
        };
        let span = (loop_end - loop_start).max(1.0);
        let fade_len = (span * 0.08).clamp(8.0, 256.0).min(loop_start);
        Some(Self {
            sample_rate: (clip.sample_rate as f32).clamp(8_000.0, 192_000.0),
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
    fn sample_linear(&self, pos: f64) -> f32 {
        let max_idx = self.samples.len() - 1;
        let p = pos.clamp(0.0, max_idx as f64);
        let i0 = p.floor() as usize;
        let i1 = (i0 + 1).min(max_idx);
        let frac = (p - i0 as f64) as f32;
        let a = self.samples[i0];
        let b = self.samples[i1];
        a + (b - a) * frac
    }

    #[inline]
    fn next_sample(&mut self, pitch: f32, out_sample_rate: f32) -> f32 {
        let inc = f64::from(pitch.clamp(0.05, 8.0) * (self.sample_rate / out_sample_rate));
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
        let mut s = self.sample_linear(self.phase);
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

fn load_mech_loop(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    loose_rel: &str,
    dat_suffix: &str,
) -> Option<MechanicalLoop> {
    let loose_path = rbr_formats::vfs::resolve_path_ci(game_root, loose_rel)
        .unwrap_or_else(|| game_root.join(loose_rel));
    if let Ok(bytes) = std::fs::read(&loose_path) {
        let lp = decode_wav_loop_points(&bytes);
        if let Ok(clip) = decode_wav(&bytes)
            && let Some(m) = MechanicalLoop::from_clip(clip, lp)
        {
            return Some(m);
        }
        if let Ok(clip) = load_audio_file(&loose_path)
            && let Some(m) = MechanicalLoop::from_clip(clip, None)
        {
            return Some(m);
        }
    }
    if let Some((dat_bytes, archive)) = dat
        && let Some(entry) = archive.find_by_path_suffix(dat_suffix)
        && let Some(raw) = archive.entry_bytes(dat_bytes, entry)
    {
        let lp = decode_wav_loop_points(raw);
        if let Ok(clip) = decode_wav(raw) {
            return MechanicalLoop::from_clip(clip, lp);
        }
    }
    None
}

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
    /// Authentic stock `Audio/Cars/Effects/turbo.wav` loop (`RBR!0x004b0f20..0x004b0faa`).
    turbo_loop: Option<MechanicalLoop>,
    /// Authentic stock `Audio/Cars/Effects/trans.wav` Channel 1 (`'Engine -> Trans'`,
    /// `RBR!0x004ae58e..0x004ae767`, `0x004b0fd3..0x004b0ffa`, `A3a-O4-6`).
    trans_eng_loop: Option<MechanicalLoop>,
    /// Authentic stock `Audio/Cars/Effects/trans.wav` Channel 2 (`'Trans -> diff'`,
    /// `RBR!0x004ae58e..0x004ae767`, `0x004b1002..0x004b103a`, `A3a-O4-6`).
    trans_diff_loop: Option<MechanicalLoop>,
    /// Hardcoded `400.0 Hz` 1-pole bilinear cabin low-pass (`RBR!0x004ceda0 -> 0x004dde60`).
    cabin_lp: RetailInteriorLp,
    /// Retail `RBR!0x004cee01..0x004cee73` + `0x004ddf30` (`RA2-5`): additive 1-pole low-pass shelf
    /// (`Cars.ini` `Car%d_LowShelfFrequency`, shipped `200 Hz`, retail ctor default `300 Hz`) applied
    /// outside above `2500 RPM` with uncapped linear gain `(rpm - 2500) * 0.0004 * 2.0`.
    low_shelf_lp: RetailInteriorLp,
    /// Retail `RBR!0x004cee78..0x004cef5f`: exterior TV/Replay directional 1-pole filter
    /// (`dot > 0` -> `LP(22050 - dot*21500, sr)` gain `2.0`; `dot <= 0` -> additive `450 Hz` low-shelf).
    tv_dir_lp: RetailInteriorLp,
    /// Configured `Cars.ini` `Car%d_LowShelfFrequency` (Hz, shipped `200.0`).
    low_shelf_freq_hz: f32,
    /// Optional retail 10-band car EQ (`audio.ini` `EnableEQOnCars`, non-FMOD path only; `RBR!0x004dda40`).
    car_eq: RetailCarTenBandEq,
    cabin_sr: f32,
    /// Unfiltered pre-`400 Hz`-cabin-LP engine PCM (`CDXEngine+0x20df8`, `RBR!0x004ced33..0x004ced49`)
    /// tapped directly by open/detached door cabin bleed (`RBR!0x004b13a1..0x004b1509`).
    last_unfiltered_eng: f32,
    /// Four-stroke cylinder firing stroke phase (`rpm / 30.0` strokes/sec, `RBR!0x004bcad1..0x004bcb6d`,
    /// `A3a-O7-4`) driving exact `0.25x` (`0x00730888`) misfire attenuation and half-load per dead cylinder.
    cyl_stroke_phase: f64,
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
                turbo_loop: None,
                trans_eng_loop: None,
                trans_diff_loop: None,
                cabin_lp: RetailInteriorLp::new(48_000.0, 400.0),
                low_shelf_lp: RetailInteriorLp::new(48_000.0, 200.0),
                tv_dir_lp: RetailInteriorLp::new(48_000.0, 450.0),
                low_shelf_freq_hz: 200.0,
                car_eq: RetailCarTenBandEq::default(),
                cabin_sr: 48_000.0,
                last_unfiltered_eng: 0.0,
                cyl_stroke_phase: 0.0,
            };
            return (synth, Some(oneshots));
        }

        let dat_path = rbr_formats::vfs::resolve_path_ci(game_root, "audio.dat")
            .unwrap_or_else(|| game_root.join("audio.dat"));
        let dat_bytes = std::fs::read(&dat_path).ok();
        let dat_archive = dat_bytes.as_deref().and_then(|b| DatArchive::parse(b).ok());
        let dat_ctx = dat_bytes.as_deref().zip(dat_archive.as_ref());
        let turbo_loop = load_mech_loop(
            game_root,
            dat_ctx,
            "Audio/Cars/Effects/turbo.wav",
            "cars/effects/turbo.wav",
        );
        let trans_eng_loop = load_mech_loop(
            game_root,
            dat_ctx,
            "Audio/Cars/Effects/trans.wav",
            "cars/effects/trans.wav",
        );
        let trans_diff_loop = trans_eng_loop.clone();

        // Exact `RBR!0x004b1aa8..0x004b1af3` -> `0x004acd10` (`A3a-O1-4`, `REG-A3a-5`): resolve `Audio/Cars/Cars.ini`
        // `[CARS] Car%d` stem first, checking loose `Audio/Cars/<stem>.eng` before `audio.dat`,
        // then falling back to car-name heuristic and `subaru.eng` (loose-first as well).
        let cars_ini_doc = rbr_formats::vfs::resolve_path_ci(game_root, "Audio/Cars/Cars.ini")
            .and_then(|p| std::fs::read(p).ok())
            .or_else(|| {
                dat_ctx.and_then(|(bytes, archive)| {
                    archive
                        .find_by_path_suffix("cars/cars.ini")
                        .and_then(|e| archive.entry_bytes(bytes, e))
                        .map(|b| b.to_vec())
                })
            })
            .map(|b| rbr_formats::ini::IniDoc::parse_bytes(&b));
        let cars_ini = cars_ini_doc
            .as_ref()
            .map(rbr_formats::ini::CarsAudioIni::from_ini);
        let slot_stem = cars_ini
            .as_ref()
            .and_then(|ci| car_slot.and_then(|s| ci.car_eng_stems.get(s)).and_then(|o| o.as_deref()));

        let try_load_eng = |stem_or_file: &str| -> Option<(String, EngSound)> {
            let trimmed = stem_or_file.trim();
            if trimmed.is_empty() {
                return None;
            }
            let file_name = if trimmed.to_ascii_lowercase().ends_with(".eng") {
                trimmed.to_string()
            } else {
                format!("{trimmed}.eng")
            };
            let rel = format!("Audio/Cars/{file_name}");
            if let Some(p) = rbr_formats::vfs::resolve_path_ci(game_root, &rel)
                && let Ok(raw) = std::fs::read(&p)
                && let Ok(eng) = EngSound::parse(&raw)
            {
                return Some((rel, eng));
            }
            if let Some((bytes, archive)) = dat_ctx {
                let dat_suffix = format!("cars/{}", file_name.to_ascii_lowercase());
                let entry = archive
                    .find_by_path_suffix(&dat_suffix)
                    .or_else(|| archive.find_by_path_suffix(&file_name));
                if let Some(e) = entry
                    && let Some(raw) = archive.entry_bytes(bytes, e)
                    && let Ok(eng) = EngSound::parse(raw)
                {
                    return Some((e.name.clone(), eng));
                }
            }
            None
        };

        let loaded_eng = slot_stem
            .and_then(try_load_eng)
            .or_else(|| try_load_eng(select_eng_filename(car_name)))
            .or_else(|| try_load_eng("subaru.eng"));
        if let Some((label, eng)) = loaded_eng {
            let mut synth = Self::from_eng(label, &eng, None);
            if let Some(ci) = cars_ini.as_ref() {
                synth.set_low_shelf_freq_hz(ci.low_shelf_freq_for_slot(car_slot));
            }
            synth.turbo_loop = turbo_loop;
            synth.trans_eng_loop = trans_eng_loop;
            synth.trans_diff_loop = trans_diff_loop;
            return (synth, None);
        }

        (
            Self {
                bank_label: "synthetic fallback".to_string(),
                fmod_bank: None,
                fmod_synth: None,
                on_load: Vec::new(),
                off_load: Vec::new(),
                fallback_phase: 0.0,
                turbo_loop,
                trans_eng_loop,
                trans_diff_loop,
                cabin_lp: RetailInteriorLp::new(48_000.0, 400.0),
                low_shelf_lp: RetailInteriorLp::new(48_000.0, 200.0),
                tv_dir_lp: RetailInteriorLp::new(48_000.0, 450.0),
                low_shelf_freq_hz: 200.0,
                car_eq: RetailCarTenBandEq::default(),
                cabin_sr: 48_000.0,
                last_unfiltered_eng: 0.0,
                cyl_stroke_phase: 0.0,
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
            turbo_loop: None,
            trans_eng_loop: None,
            trans_diff_loop: None,
            cabin_lp: RetailInteriorLp::new(48_000.0, 400.0),
            low_shelf_lp: RetailInteriorLp::new(48_000.0, 200.0),
            tv_dir_lp: RetailInteriorLp::new(48_000.0, 450.0),
            low_shelf_freq_hz: 200.0,
            car_eq: RetailCarTenBandEq::default(),
            cabin_sr: 48_000.0,
            last_unfiltered_eng: 0.0,
                cyl_stroke_phase: 0.0,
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
            turbo_loop: None,
            trans_eng_loop: None,
            trans_diff_loop: None,
            cabin_lp: RetailInteriorLp::new(48_000.0, 400.0),
            low_shelf_lp: RetailInteriorLp::new(48_000.0, 200.0),
            tv_dir_lp: RetailInteriorLp::new(48_000.0, 450.0),
            low_shelf_freq_hz: 200.0,
            car_eq: RetailCarTenBandEq::default(),
            cabin_sr: 48_000.0,
            last_unfiltered_eng: 0.0,
                cyl_stroke_phase: 0.0,
        }
    }

    /// Pre-prepares all DSP filters & FMOD bus chains for `sample_rate` off the RT thread.
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        if let Some(fmod) = &mut self.fmod_synth {
            fmod.prepare(sr);
        }
        if (self.cabin_sr - sr).abs() > 0.5 {
            // Retail `RBR!0x004ceda0`: hardcoded `400.0 Hz` 1-pole bilinear LP inside cabin;
            // `Car%d_LowShelfAmp = 2.0 dB @ 200.0 Hz` applied outside > 2500 RPM (`0x004cee1c`).
            self.cabin_lp.prepare(sr, 400.0);
            self.low_shelf_lp.prepare(sr, self.low_shelf_freq_hz);
            self.tv_dir_lp.prepare(sr, 450.0);
            self.cabin_sr = sr;
        }
        self.car_eq.prepare(sr);
    }

    /// True when stock `Audio/Cars/Effects/turbo.wav` is loaded for non-FMOD synthesis.
    #[must_use]
    pub fn has_turbo_loop(&self) -> bool {
        self.turbo_loop.is_some()
    }

    /// True when stock `Audio/Cars/Effects/trans.wav` is loaded for non-FMOD synthesis.
    #[must_use]
    pub fn has_trans_loop(&self) -> bool {
        self.trans_eng_loop.is_some() || self.trans_diff_loop.is_some()
    }

    /// Configures retail `audio.ini` 10-band Car EQ (`EnableEQOnCars`, active only on stock `.eng`
    /// / fallback synthesis — never double-applied to FMOD banks).
    pub fn configure_car_eq(&mut self, enabled: bool, noload: [f32; 10], fullload: [f32; 10]) {
        self.car_eq.configure(enabled, noload, fullload);
    }

    /// Configures `Audio/Cars/Cars.ini` `Car%d_LowShelfFrequency` (`RBR!0x004b1810` / `0x004ceaa0`,
    /// default `300.0 Hz`, shipped `200.0 Hz`) off the RT thread.
    pub fn set_low_shelf_freq_hz(&mut self, hz: f32) {
        let clamped = sanitize_f32(hz, 300.0).clamp(20.0, 2000.0);
        self.low_shelf_freq_hz = clamped;
        self.low_shelf_lp.prepare(self.cabin_sr, clamped);
    }

    /// Returns the most recent pre-cabin-LP exterior engine sample (`CDXEngine+0x20df8`,
    /// `RBR!0x004ced33..0x004ced49`) for left/right open-door cabin bleed (`0x004b13a1..0x004b1509`).
    #[must_use]
    pub const fn last_unfiltered_eng(&self) -> f32 {
        self.last_unfiltered_eng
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
        self.cyl_stroke_phase = 0.0;
        if let Some(t) = &mut self.turbo_loop {
            t.reset();
        }
        if let Some(tr) = &mut self.trans_eng_loop {
            tr.reset();
        }
        if let Some(tr) = &mut self.trans_diff_loop {
            tr.reset();
        }
        self.cabin_lp.reset();
        self.low_shelf_lp.reset();
        self.tv_dir_lp.reset();
        self.car_eq.reset();
        self.last_unfiltered_eng = 0.0;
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

    /// Attaches synthetic `turbo_loop`, `trans_eng_loop`, and `trans_diff_loop` mechanical loops
    /// for RT zero-allocation integration testing without requiring shipped disk assets (`A3a-O6-1`).
    #[doc(hidden)]
    #[must_use]
    pub fn with_mechanical_loops_for_rt_test(mut self, clip: AudioClip) -> Self {
        self.turbo_loop = MechanicalLoop::from_clip(clip.clone(), None);
        self.trans_eng_loop = MechanicalLoop::from_clip(clip.clone(), None);
        self.trans_diff_loop = MechanicalLoop::from_clip(clip, None);
        self
    }

    /// True when the active FMOD Studio bank provides its own `event:/ignition` starter event.
    /// When `false`, the mixer falls back to retail `[CAR::IGNITION]` WAV playback (`RBR!0x004ad090`).
    #[must_use]
    pub fn has_fmod_ignition(&self) -> bool {
        self.fmod_synth
            .as_ref()
            .is_some_and(FmodBankSynth::has_ignition_event)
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
        let (l, r, turbo) = self.next_stereo_sample_attenuated(
            params,
            out_sample_rate,
            doppler_pitch,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
        );
        (l + turbo, r + turbo)
    }

    /// Synthesizes one stereo engine+transmission sample `(eng_l, eng_r, turbo_mono)` with explicit
    /// `Audio/Ingame.ini` 3D distance attenuations and `audio.ini [AMP::SOUNDS]` per-channel gains
    /// (`Engine`, `Turbo`, `EngineTransmission`, `TransmissionDiff`, `RBR!0x004b0f71..0x004b11a3`).
    ///
    /// Returning `turbo_mono` separately lets `MixerState` scale Engine + `trans.wav` whine by
    /// `ENG_VOL` (`0x01660e08`) and legacy `turbo.wav` by `SFX_VOL` (`0x01660e10`, `0x004d394d`)
    /// with zero RT allocations.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn next_stereo_sample_attenuated(
        &mut self,
        params: &AudioVehicleParams,
        out_sample_rate: f32,
        doppler_pitch: f32,
        exhaust_atten: f32,
        turbo_atten: f32,
        trans_atten: f32,
        amp_engine: f32,
        amp_turbo: f32,
        amp_engine_trans: f32,
        amp_trans_diff: f32,
    ) -> (f32, f32, f32) {
        let sr = normalize_sample_rate(out_sample_rate);
        let doppler = sanitize_f32(doppler_pitch, 1.0).clamp(0.5, 2.0);
        if let Some(fmod) = &mut self.fmod_synth {
            let (l, r) = fmod.next_stereo_sample(params, sr, doppler);
            self.last_unfiltered_eng = 0.5 * (l + r);
            return (l, r, 0.0);
        }
        let (eng_trans, turbo) = self.next_eng_or_fallback(
            params,
            sr,
            doppler,
            exhaust_atten.clamp(0.0, 1.0),
            turbo_atten.clamp(0.0, 1.0),
            trans_atten.clamp(0.0, 1.0),
            sanitize_f32(amp_engine, 1.0).clamp(0.0, 4.0),
            sanitize_f32(amp_turbo, 1.0).clamp(0.0, 4.0),
            sanitize_f32(amp_engine_trans, 1.0).clamp(0.0, 4.0),
            sanitize_f32(amp_trans_diff, 1.0).clamp(0.0, 4.0),
        );
        (eng_trans, eng_trans, turbo)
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
        let params = AudioVehicleParams {
            engine_rpm: sanitize_f32(rpm, 1100.0),
            throttle: sanitize_f32(throttle, 0.0),
            interior_view,
            camera_distance_m: if interior_view { 0.5 } else { 4.5 },
            camera_cone_deg: if interior_view { 0.0 } else { 15.0 },
            ..Default::default()
        };
        if let Some(fmod) = &mut self.fmod_synth {
            return fmod.next_sample(&params, sr);
        }
        let (eng_trans, turbo) =
            self.next_eng_or_fallback(&params, sr, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0);
        eng_trans + turbo
    }

    #[allow(clippy::too_many_arguments)]
    fn next_eng_or_fallback(
        &mut self,
        params: &AudioVehicleParams,
        sr: f32,
        doppler_pitch: f32,
        exhaust_atten: f32,
        turbo_atten: f32,
        trans_atten: f32,
        amp_engine: f32,
        amp_turbo: f32,
        amp_engine_trans: f32,
        amp_trans_diff: f32,
    ) -> (f32, f32) {
        // Retail `RBR!0x004b06a0` (`CCarSound::OnEngineNoise`): mute combustion engine below
        // `min_rpm` (`500.0` vanilla, `0.75 * idle_rpm` NGP `DAT_10185adc`) and clamp `.eng`
        // synthesis RPM to `[min_rpm, 9000.0]` (`0x00731cd8`).
        let min_rpm = sanitize_f32(params.engine_min_rpm, 500.0).clamp(100.0, 2000.0);
        let raw_rpm = sanitize_f32(params.engine_rpm, 0.0);
        let load = sanitize_f32(params.throttle, 0.0).clamp(0.0, 1.0);
        let interior_view = params.interior_view;
        let cam_scale = crate::mixer::retail_engine_cam_scale(params);
        let eng_active = params.engine_running && raw_rpm >= min_rpm;
        let eng_out = if eng_active {
            let rpm_clamped = raw_rpm.clamp(min_rpm, 9_000.0);
            if (self.cabin_sr - sr).abs() > 0.5 {
                self.cabin_lp.prepare(sr, 400.0);
                self.low_shelf_lp.prepare(sr, self.low_shelf_freq_hz);
                self.tv_dir_lp.prepare(sr, 450.0);
                self.car_eq.prepare(sr);
                self.cabin_sr = sr;
            }

            // Exact `RBR!0x0051850b..0x00518609 -> 0x004b07e7..0x004b0825` & `0x004bcad1..0x004bcb6d`
            // (`A3a-O7-4`): advance 4-cylinder 4-stroke firing counter (`2 * rpm / 60 = rpm / 30`
            // strokes/sec); any stroke with `!params.cyl_firing[cyl]` halves load (`shr edx`) and
            // attenuates output by `0.25` (`0x00730888`).
            let strokes_per_s = f64::from((rpm_clamped / 30.0) * doppler_pitch).max(0.0);
            self.cyl_stroke_phase = (self.cyl_stroke_phase + strokes_per_s / f64::from(sr)) % 4.0;
            let cur_cyl = (self.cyl_stroke_phase.floor() as usize) & 3;
            let cyl_misfire = !params.cyl_firing[cur_cyl];
            let eff_load = if cyl_misfire { load * 0.5 } else { load };

            let mut raw = if !self.on_load.is_empty() {
                let on = eval_band_stack(&mut self.on_load, rpm_clamped, sr, doppler_pitch);
                let off = eval_band_stack(&mut self.off_load, rpm_clamped, sr, doppler_pitch);
                off * (1.0 - eff_load) + on * eff_load
            } else {
                // Pure harmonic fallback (4-cylinder boxer firing at 2 * RPM / 60 Hz)
                let f0 = f64::from((rpm_clamped / 30.0) * doppler_pitch);
                self.fallback_phase = (self.fallback_phase + f0 / f64::from(sr)) % 1.0;
                let t = self.fallback_phase * std::f64::consts::TAU;
                let sig = 0.50 * t.sin()
                    + 0.28 * (2.0 * t).sin()
                    + 0.14 * (3.0 * t).sin()
                    + 0.08 * (4.0 * t).sin();
                (sig as f32) * (0.28 + 0.35 * eff_load)
            };
            if cyl_misfire {
                raw *= 0.25;
            }

            // 1. Retail `RBR!0x004cebc0` exact DSP order:
            //    10-band Car EQ (`0x004ced2a` -> `0x004ddb90`) BEFORE `MixScale` (`0x004ced49` -> `0x004d99f0`).
            //    `MixScale` applies `[1.0, 2.5]` Q8 load+RPM pre-gain and 4:1 peak compression above `±0.5`.
            let eqed = self.car_eq.process(raw, eff_load);
            let compressed = mix_scale_compress(eqed, eff_load, rpm_clamped);
            // Retail `RBR!0x004ced33..0x004ced49` & `0x004b12eb..0x004b1509` (`A3a-O3-8`, `A3a-O5-1`):
            // capture raw pre-cabin-LP, pre-`AMP::Engine` MixScale PCM (`CDXEngine+0x20df8` / `+0xdf8`).
            // Trackside wall reflections apply `cam_scale` (`[esi+0x1d8]`) in `mixer.rs`; detached-door
            // bleed (`0x004b13a1..0x004b14d0`) uses raw PCM * `ENG_VOL` without `cam_scale`.
            self.last_unfiltered_eng = compressed;

            // 2. Retail `RBR!0x004ced85..0x004cef5f` & `0x00565470` (`E30Engine::Vf08`, `A3a-O7-2`):
            //    - Inside cabin: hardcoded `400.0 Hz` 1-pole bilinear LP (`0x004dde60`) at gain `2.0`.
            //    - Outside Replay (`[0x7eac48]+0x728 == 8`) OR Rally School (`0x00565470() == 7`):
            //      directional filter driven by `dot = -cos(camera_cone_deg)`: `dot > 0` runs
            //      `LP(22050 - dot*21500, sr)` gain `2.0`; `dot <= 0` runs additive `450 Hz` low-shelf.
            //      Live driving (including live TV cameras) falls through to `Car%d_LowShelfFrequency`.
            //    - Outside normal: additive `low_shelf_freq_hz` low-shelf (`0x004ddf30`) above `2500 RPM`
            //      with uncapped linear gain `(rpm - 2500.0) * 0.0004 * 2.0`.
            //
            // Provenance: rbr_sse_non4gb:0x004cebc0, rbr_sse_non4gb:0x004ddf30
            if interior_view {
                (self.cabin_lp.process(compressed) * 2.0).clamp(-1.5, 1.5) * amp_engine * cam_scale
            } else if params.in_replay || params.music_mode == MusicMode::Replay || params.is_rally_school {
                let cone_rad = sanitize_f32(params.camera_cone_deg, 15.0)
                    .clamp(0.0, 180.0)
                    .to_radians();
                let dir_dot = -cone_rad.cos();
                let filtered = if dir_dot > 0.0 {
                    let cutoff_hz = (22_050.0 - dir_dot * 21_500.0).clamp(550.0, 22_050.0);
                    self.tv_dir_lp.prepare(sr, cutoff_hz);
                    (self.tv_dir_lp.process(compressed) * 2.0).clamp(-4.0, 4.0)
                } else {
                    self.tv_dir_lp.prepare(sr, 450.0);
                    let lp450 = self.tv_dir_lp.process(compressed);
                    (compressed + lp450 * 2.0).clamp(-4.0, 4.0)
                };
                filtered * exhaust_atten * amp_engine * cam_scale
            } else {
                let lp_low = self.low_shelf_lp.process(compressed);
                let shelf_gain = (rpm_clamped - 2500.0).max(0.0) * 0.0004 * 2.0;
                let shelved = (compressed + lp_low * shelf_gain).clamp(-6.0, 6.0);
                shelved * exhaust_atten * amp_engine * cam_scale
            }
        } else {
            self.last_unfiltered_eng = 0.0;
            0.0
        };

        // 3. Authentic `Audio/Cars/Effects/turbo.wav` loop (`RBR!0x004b0f20..0x004b0faa`, `A3a-O4-6`,
        //    `R1-A3a-3`): `raw = turbo_omega * (1 / 13000.0) * turbo_load` where `turbo_load` is
        //    absolute intake pressure in atm (`intake_pressure_pa / 101300.0`, unclamped > 1.0 under
        //    boost; only the product is clamped `> 1.0 -> 1.0`, `< 0.01 -> 0.0`),
        //    `gain = raw * cam_scale * (interior ? 1.0 : 1/3) * amp.turbo * ENG_VOL * SFX_VOL`,
        //    `pitch = turbo_omega * 0.0004` (DS3D applies Doppler externally in exterior views).
        let (turbo_omega, turbo_load) = if params.has_turbo_telemetry {
            (
                sanitize_f32(params.turbo_omega_rad_s, 0.0).clamp(0.0, 25_000.0),
                sanitize_f32(params.turbo_load, 0.0).max(0.0),
            )
        } else if eng_active {
            let b = sanitize_f32(params.boost_norm, 0.0).clamp(0.0, 1.0);
            (b * 13_000.0, if b > 0.0 { 1.0 } else { 0.0 })
        } else {
            (0.0, 0.0)
        };
        let raw_turbo = turbo_omega * (1.0 / 13_000.0) * turbo_load;
        let gated_turbo = if raw_turbo > 1.0 {
            1.0
        } else if raw_turbo < 0.01 {
            0.0
        } else {
            raw_turbo
        };
        let turbo_out = if gated_turbo > 0.0
            && turbo_atten > 1e-4
            && amp_turbo > 1e-4
            && let Some(tloop) = &mut self.turbo_loop
        {
            let base_pitch = (turbo_omega * 0.0004).max(0.05);
            let pitch = if interior_view {
                base_pitch
            } else {
                base_pitch * doppler_pitch
            };
            let gain = gated_turbo
                * if interior_view { 1.0 } else { 1.0 / 3.0 }
                * cam_scale
                * turbo_atten
                * amp_turbo;
            tloop.next_sample(pitch, sr) * gain
        } else {
            0.0
        };

        // 4. Authentic `CDXTransmission` 2-channel `trans.wav` gearbox/diff whine
        //    (`RBR!0x004ae58e..0x004ae767`, `0x004b0fb0..0x004b103d`, `0x004d3040..0x004d3251`, `A3a-O4-6`):
        //    strictly interior-only (`bInsideCar != 0`); NO Neutral (`gear_idx == 1`) or `speed <= 0.5`
        //    mute; independent `'Engine -> Trans'` (`hz_1 * 0.0006747638`, `amp.engine_transmission`)
        //    and `'Trans -> diff'` (`hz_2 * 0.0013495276`, `amp.transmission_diff`) channels with
        //    `[0.125, 4.0]` pitch clamp, `min(|torque|, 600) / 600` gain, and `< 0.001 -> 0.0` mute.
        let trans_out = if interior_view && trans_atten > 1e-4 {
            let (omega_in, omega_out, teeth_1, teeth_2, torque_nm) = if params.has_trans_telemetry {
                (
                    sanitize_f32(params.trans_omega_in_rad_s, 0.0).abs(),
                    sanitize_f32(params.trans_omega_out_rad_s, 0.0).abs(),
                    // `A3a-O5-2` (`RBR!0x004ae640`): Neutral `GearList02Pinion == 0` yields `raw_hz1 = 0 -> 1 -> 0.125`.
                    params.trans_teeth_1.min(256) as f32,
                    params.trans_teeth_2.clamp(1, 256) as f32,
                    sanitize_f32(params.trans_torque_nm, 0.0).abs(),
                )
            } else if eng_active {
                let speed_mps = sanitize_f32(params.speed_mps, 0.0)
                    .abs()
                    .max(sanitize_f32(params.wheel_speed_kmh, 0.0).abs() / 3.6);
                let fallback_t1 = crate::mixer::default_retail_gear_pinion(params.gear_idx) as f32;
                (
                    raw_rpm.max(0.0) * (std::f32::consts::TAU / 60.0),
                    // `A3a-O5-2`: retail `[car+0x384]` is raw wheel average omega (NO `* 4.1`),
                    // paired with `FinalDrive.Pinion = 9` (`GearList09Pinion`).
                    speed_mps / 0.315,
                    fallback_t1,
                    9.0,
                    // `A3a-O5-3`: Neutral (`gear_idx == 1`) transmits zero torque through the gearbox.
                    if params.gear_idx != 1 && (speed_mps > 0.0 || load > 0.0) {
                        (0.15 + 0.85 * load) * 450.0
                    } else {
                        0.0
                    },
                )
            } else {
                (0.0, 0.0, 0.0, 9.0, 0.0)
            };
            let norm_torque = torque_nm.min(600.0) / 600.0;
            const INV_TAU: f32 = 1.0 / std::f32::consts::TAU;
            let raw_hz1 = omega_in * INV_TAU * teeth_1;
            let hz1 = if raw_hz1 == 0.0 { 1.0 } else { raw_hz1 };
            let pitch1 = (hz1 * 0.000_674_763_8).clamp(0.125, 4.0);
            let raw_hz2 = omega_out * INV_TAU * teeth_2;
            let hz2 = if raw_hz2 == 0.0 { 1.0 } else { raw_hz2 };
            let pitch2 = (hz2 * 0.001_349_527_6).clamp(0.125, 4.0);
            let g1_raw = norm_torque * amp_engine_trans;
            let g1 = if g1_raw < 0.001 { 0.0 } else { g1_raw * trans_atten };
            let g2_raw = norm_torque * amp_trans_diff;
            let g2 = if g2_raw < 0.001 { 0.0 } else { g2_raw * trans_atten };
            let mut sum = 0.0f32;
            if g1 > 0.0
                && let Some(tr1) = &mut self.trans_eng_loop
            {
                sum += tr1.next_sample(pitch1, sr) * g1;
            }
            if g2 > 0.0
                && let Some(tr2) = &mut self.trans_diff_loop
            {
                sum += tr2.next_sample(pitch2, sr) * g2;
            }
            sum
        } else {
            0.0
        };

        let eng_trans = eng_out + trans_out;
        (
            if eng_trans.is_finite() { eng_trans } else { 0.0 },
            if turbo_out.is_finite() { turbo_out } else { 0.0 },
        )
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

#[cfg(test)]
impl EngineSynth {
    pub(crate) fn from_dc_pcm_for_test(dc: f32) -> Self {
        let mut s = Self::load_for_car(std::path::Path::new(""), "test_dc");
        let layer = EngLayer {
            rpm: 4000.0,
            sample_rate: 48_000.0,
            samples: vec![dc; 256],
            phase: 0.0,
            loop_start: 0.0,
            loop_end: 255.0,
            fade_len: 0.0,
        };
        s.on_load = vec![layer.clone()];
        s.off_load = vec![layer];
        s.reset();
        s
    }

    pub(crate) fn attach_trans_loop_for_test(&mut self, clip: AudioClip) {
        self.trans_eng_loop = MechanicalLoop::from_clip(clip.clone(), None);
        self.trans_diff_loop = MechanicalLoop::from_clip(clip, None);
    }

    pub(crate) fn attach_turbo_loop_for_test(&mut self, clip: AudioClip) {
        self.turbo_loop = MechanicalLoop::from_clip(clip, None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mixer::MusicMode;

    #[test]
    fn stage1b1_m2_m3_mix_scale_pregain_eq_order_and_tv_directional_filter() {
        let sr = 44_100.0f32;
        let tone_samples: Vec<f32> = (0..4096)
            .map(|i| 0.35 * ((i as f32 / sr) * 4000.0 * std::f32::consts::TAU).sin())
            .collect();
        let layer = EngLayer {
            rpm: 4000.0,
            sample_rate: sr,
            samples: tone_samples,
            phase: 0.0,
            loop_start: 0.0,
            loop_end: 4095.0,
            fade_len: 0.0,
        };
        let mut synth = EngineSynth {
            bank_label: "test".into(),
            fmod_bank: None,
            fmod_synth: None,
            on_load: vec![layer.clone()],
            off_load: vec![layer],
            turbo_loop: None,
            trans_eng_loop: None,
            trans_diff_loop: None,
            fallback_phase: 0.0,
            cabin_lp: RetailInteriorLp::new(sr, 400.0),
            low_shelf_lp: RetailInteriorLp::new(sr, 200.0),
            tv_dir_lp: RetailInteriorLp::new(sr, 450.0),
            low_shelf_freq_hz: 200.0,
            cabin_sr: sr,
            car_eq: RetailCarTenBandEq::default(),
            last_unfiltered_eng: 0.0,
                cyl_stroke_phase: 0.0,
        };

        // M3b: Exterior TV head-on (`tv_cam_active=true`, `camera_cone_deg=180.0` -> `dot=+1.0`):
        // M3 (`A3a-O7-2`, `RBR!0x004cedcf..0x004cef72` + `0x00565470`): directional head-on 550 Hz LP
        // / tail-on 450 Hz low-shelf engages ONLY in Replay (`in_replay || MusicMode::Replay`) or
        // Rally School (`is_rally_school`), NOT on live driving TV cameras!
        let mut live_tv_head = synth.clone();
        let mut live_tv_tail = synth.clone();
        let p_live_tv_head = AudioVehicleParams {
            engine_rpm: 4000.0,
            throttle: 1.0,
            interior_view: false,
            tv_cam_active: true,
            in_replay: false,
            is_rally_school: false,
            camera_cone_deg: 180.0,
            music_mode: MusicMode::Off,
            ..AudioVehicleParams::default()
        };
        let p_live_tv_tail = AudioVehicleParams {
            camera_cone_deg: 0.0,
            ..p_live_tv_head
        };
        let (mut e_ltv_h, mut e_ltv_t) = (0.0f64, 0.0f64);
        for i in 0..2048 {
            let (yh, _) = live_tv_head.next_eng_or_fallback(
                &p_live_tv_head,
                sr,
                1.0,
                1.0,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                0.0,
            );
            let (yt, _) = live_tv_tail.next_eng_or_fallback(
                &p_live_tv_tail,
                sr,
                1.0,
                1.0,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                0.0,
            );
            if i >= 512 {
                e_ltv_h += f64::from(yh * yh);
                e_ltv_t += f64::from(yt * yt);
            }
        }
        let rms_ltv_h = (e_ltv_h / 1536.0).sqrt();
        let rms_ltv_t = (e_ltv_t / 1536.0).sqrt();
        assert!(
            (rms_ltv_h - rms_ltv_t).abs() < 1e-4,
            "A3a-O7-2: live non-replay TV cam must NOT engage directional LP (head={rms_ltv_h:.4}, tail={rms_ltv_t:.4})"
        );

        // Rally School (`is_rally_school=true`, `RBR!0x00565470() == 7`) MUST engage directional LP!
        let mut head_on = synth.clone();
        let mut tail_on = synth.clone();
        let p_head = AudioVehicleParams {
            engine_rpm: 4000.0,
            throttle: 1.0,
            interior_view: false,
            tv_cam_active: false,
            is_rally_school: true,
            camera_cone_deg: 180.0,
            music_mode: MusicMode::Off,
            ..AudioVehicleParams::default()
        };
        let p_tail = AudioVehicleParams {
            camera_cone_deg: 0.0,
            ..p_head
        };
        let mut e_head = 0.0f64;
        let mut e_tail = 0.0f64;
        for i in 0..2048 {
            let (yh, _) =
                head_on.next_eng_or_fallback(&p_head, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
            let (yt, _) =
                tail_on.next_eng_or_fallback(&p_tail, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
            if i >= 512 {
                e_head += f64::from(yh * yh);
                e_tail += f64::from(yt * yt);
            }
        }
        let rms_head = (e_head / 1536.0).sqrt();
        let rms_tail = (e_tail / 1536.0).sqrt();
        assert!(
            rms_head < rms_tail * 0.55,
            "M3/A3a-O7-2: Rally School head-on 550 Hz LP must strongly muffle 4 kHz tone vs tail-on (head={rms_head:.4}, tail={rms_tail:.4})"
        );

        // `A3-R4-BLK-1`: Unpaused Replay (`in_replay=true, tv_cam_active=false, music_mode=Off`)
        // MUST also engage the 550 Hz head-on directional LP!
        let mut head_rp = synth.clone();
        let mut tail_rp = synth.clone();
        let p_rp_head = AudioVehicleParams {
            tv_cam_active: false,
            is_rally_school: false,
            in_replay: true,
            music_mode: MusicMode::Off,
            ..p_head
        };
        let p_rp_tail = AudioVehicleParams {
            camera_cone_deg: 0.0,
            ..p_rp_head
        };
        let (mut er_h, mut er_t) = (0.0f64, 0.0f64);
        for i in 0..2048 {
            let (yh, _) =
                head_rp.next_eng_or_fallback(&p_rp_head, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
            let (yt, _) =
                tail_rp.next_eng_or_fallback(&p_rp_tail, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
            if i >= 512 {
                er_h += f64::from(yh * yh);
                er_t += f64::from(yt * yt);
            }
        }
        assert!(
            (er_h / 1536.0).sqrt() < (er_t / 1536.0).sqrt() * 0.55,
            "A3-R4-BLK-1: unpaused replay (in_replay=true, MusicMode::Off) must engage directional head-on LP"
        );

        // M2: Pure constant `0.35` DC layer at `load=1.0, rpm=8000` (pre-gain = 2.5 -> 0.875 ->
        // 4:1 compressed to `0.5 + (0.875 - 0.5)*0.25 = 0.59375`; interior 400 Hz LP gain 2.0 -> ~1.1875).
        let dc_layer = EngLayer {
            rpm: 8000.0,
            sample_rate: sr,
            samples: vec![0.35; 256],
            phase: 0.0,
            loop_start: 0.0,
            loop_end: 255.0,
            fade_len: 0.0,
        };
        synth.on_load = vec![dc_layer.clone()];
        synth.off_load = vec![dc_layer];
        synth.reset();
        let p_dc = AudioVehicleParams {
            engine_rpm: 8000.0,
            throttle: 1.0,
            interior_view: true,
            ..AudioVehicleParams::default()
        };
        let mut y_dc = 0.0f32;
        for _ in 0..2000 {
            y_dc = synth
                .next_eng_or_fallback(&p_dc, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
                .0;
        }
        // Expected: `0.59375 * 2.0 * 1.0 (interior cam_scale = 1.0 per A3a-O5-1 / RBR!0x004b0e47) = 1.1875`
        // (pre-fix without `[1.0, 2.5]` pre-gain: `0.35 * 2.0 * 1.0 = 0.70`).
        assert!(
            (y_dc - 1.1875).abs() < 0.05,
            "M2/A3a-O5-1: MixScale [1.0, 2.5] load+RPM pre-gain at 8000 RPM full load must drive 0.35 -> 0.59375 (*2 * 1.0 cam_scale = 1.1875), got {y_dc:.4}"
        );
        // `A3a-O5-1` (`RBR!0x004b0e47..0x004b0ebe -> 0x004ac8c0`): cameras `0..=8` pass `1.0` into
        // `[esi+0x1d8]` while cameras `>= 9` pass `0.8`, giving exact `1.25x` ratio (`1.0 / 0.8`).
        let mut s_drive = EngineSynth::from_dc_pcm_for_test(0.35);
        let mut s_ext9 = EngineSynth::from_dc_pcm_for_test(0.35);
        let p_drive = AudioVehicleParams {
            engine_rpm: 2000.0,
            throttle: 0.5,
            interior_view: false,
            engine_cam_scale: 1.0,
            ..AudioVehicleParams::default()
        };
        let p_ext9 = AudioVehicleParams {
            engine_cam_scale: 0.8,
            ..p_drive
        };
        let (mut y_drive, mut y_ext9) = (0.0f32, 0.0f32);
        for _ in 0..2000 {
            y_drive = s_drive.next_eng_or_fallback(&p_drive, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0).0;
            y_ext9 = s_ext9.next_eng_or_fallback(&p_ext9, sr, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0).0;
        }
        assert!(
            y_ext9.abs() > 1e-3 && ((y_drive / y_ext9) - 1.25).abs() < 1e-4,
            "A3a-O5-1: cams 0..=8 (1.0) / cams >=9 (0.8) must equal 1.25x (drive={y_drive:.5}, ext9={y_ext9:.5})"
        );
    }
}
