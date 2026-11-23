//! Real-time lock-free audio DSP primitives:
//! - FMOD Studio `LIST[BEFX]` bus effect chain (`ThreeEq`, `ParamEq`, `Lowpass`/`Highpass`,
//!   `Compressor`, `Limiter`, `Distortion`, `Echo`, `SfxReverb`, `Fader`)
//! - Procedural rain patter synthesizer matching `RBR!0x004d17e0` + `RBR!0x004b7b90`
//!   (stochastic raindrop impulse stream + 300 Hz interior roof/cabin muffling filter).
//!
//! Provenance: ngpfmod_daemon_x64:0x1400085a0, rbr_sse_non4gb:0x004d17e0, rbr_sse_non4gb:0x004b7b90

use std::f32::consts::PI;

use rbr_formats::fmod_studio::{FmodBusEffect, FmodDspEffectKind};

/// Direct-Form II Transposed biquad filter (RBJ Audio EQ Cookbook).
#[derive(Debug, Clone, Copy)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    #[must_use]
    pub const fn bypass() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[must_use]
    pub fn lowpass(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(20.0, sr * 0.45);
        let w0 = 2.0 * PI * fc / sr;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() / (2.0 * q.clamp(0.35, 10.0));
        let a0 = 1.0 + alpha;
        let b1 = 1.0 - cos_w0;
        Self {
            b0: (b1 * 0.5) / a0,
            b1: b1 / a0,
            b2: (b1 * 0.5) / a0,
            a1: (-2.0 * cos_w0) / a0,
            a2: (1.0 - alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[must_use]
    pub fn highpass(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(20.0, sr * 0.45);
        let w0 = 2.0 * PI * fc / sr;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() / (2.0 * q.clamp(0.35, 10.0));
        let a0 = 1.0 + alpha;
        let b = (1.0 + cos_w0) * 0.5;
        Self {
            b0: b / a0,
            b1: -(1.0 + cos_w0) / a0,
            b2: b / a0,
            a1: (-2.0 * cos_w0) / a0,
            a2: (1.0 - alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[must_use]
    pub fn peaking_eq(sample_rate: f32, center_hz: f32, bandwidth_oct: f32, gain_db: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = center_hz.clamp(25.0, sr * 0.45);
        let gain_db = gain_db.clamp(-24.0, 18.0);
        if gain_db.abs() < 0.05 {
            return Self::bypass();
        }
        let a = 10.0f32.powf(gain_db / 40.0);
        let w0 = 2.0 * PI * fc / sr;
        let cos_w0 = w0.cos();
        let sin_w0 = w0.sin().max(1e-5);
        let bw = bandwidth_oct.clamp(0.2, 4.0);
        let alpha = sin_w0 * ((2.0f32.ln() * 0.5) * bw * w0 / sin_w0).sinh();
        let a0 = 1.0 + alpha / a;
        Self {
            b0: (1.0 + alpha * a) / a0,
            b1: (-2.0 * cos_w0) / a0,
            b2: (1.0 - alpha * a) / a0,
            a1: (-2.0 * cos_w0) / a0,
            a2: (1.0 - alpha / a) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[must_use]
    pub fn low_shelf(sample_rate: f32, freq_hz: f32, gain_db: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = freq_hz.clamp(30.0, sr * 0.42);
        let gain_db = gain_db.clamp(-24.0, 15.0);
        if gain_db.abs() < 0.05 {
            return Self::bypass();
        }
        let a = 10.0f32.powf(gain_db / 40.0);
        let w0 = 2.0 * PI * fc / sr;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() * 0.5 * 2.0f32.sqrt();
        let two_sqrt_a_alpha = 2.0 * a.sqrt() * alpha;
        let a0 = (a + 1.0) + (a - 1.0) * cos_w0 + two_sqrt_a_alpha;
        Self {
            b0: (a * ((a + 1.0) - (a - 1.0) * cos_w0 + two_sqrt_a_alpha)) / a0,
            b1: (2.0 * a * ((a - 1.0) - (a + 1.0) * cos_w0)) / a0,
            b2: (a * ((a + 1.0) - (a - 1.0) * cos_w0 - two_sqrt_a_alpha)) / a0,
            a1: (-2.0 * ((a - 1.0) + (a + 1.0) * cos_w0)) / a0,
            a2: ((a + 1.0) + (a - 1.0) * cos_w0 - two_sqrt_a_alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[must_use]
    pub fn high_shelf(sample_rate: f32, freq_hz: f32, gain_db: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = freq_hz.clamp(100.0, sr * 0.45);
        let gain_db = gain_db.clamp(-24.0, 15.0);
        if gain_db.abs() < 0.05 {
            return Self::bypass();
        }
        let a = 10.0f32.powf(gain_db / 40.0);
        let w0 = 2.0 * PI * fc / sr;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() * 0.5 * 2.0f32.sqrt();
        let two_sqrt_a_alpha = 2.0 * a.sqrt() * alpha;
        let a0 = (a + 1.0) - (a - 1.0) * cos_w0 + two_sqrt_a_alpha;
        Self {
            b0: (a * ((a + 1.0) + (a - 1.0) * cos_w0 + two_sqrt_a_alpha)) / a0,
            b1: (-2.0 * a * ((a - 1.0) + (a + 1.0) * cos_w0)) / a0,
            b2: (a * ((a + 1.0) + (a - 1.0) * cos_w0 - two_sqrt_a_alpha)) / a0,
            a1: (2.0 * ((a - 1.0) - (a + 1.0) * cos_w0)) / a0,
            a2: ((a + 1.0) - (a - 1.0) * cos_w0 - two_sqrt_a_alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        let z1_next = self.b1 * x - self.a1 * y + self.z2;
        let z2_next = self.b2 * x - self.a2 * y;
        if y.is_finite() {
            self.z1 = z1_next;
            self.z2 = z2_next;
            y
        } else {
            self.z1 = 0.0;
            self.z2 = 0.0;
            x
        }
    }
}

/// Lightweight 4-comb damped Schroeder room reverb for `FMOD_DSP_TYPE_SFXREVERB`.
#[derive(Debug, Clone)]
struct SimpleReverb {
    combs: [Vec<f32>; 4],
    pos: [usize; 4],
    lp: [f32; 4],
    feedback: f32,
    damp: f32,
    wet: f32,
    dry: f32,
}

impl SimpleReverb {
    fn new(sample_rate: f32, decay_ms: f32, high_cut_hz: f32, wet_db: f32, dry_db: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        // Prime-spaced delay lengths (~25..39 ms scaled by sample rate).
        let base_ms = [25.3f32, 29.7, 34.1, 38.9];
        let combs = base_ms.map(|ms| {
            let n = ((ms * 0.001 * sr).round() as usize).clamp(32, 4096);
            vec![0.0f32; n]
        });
        let avg_delay_s = 0.032;
        let rt60 = (decay_ms * 0.001).clamp(0.12, 4.5);
        let feedback = 10.0f32.powf(-3.0 * avg_delay_s / rt60).clamp(0.15, 0.88);
        let damp = (1.0 - (-2.0 * PI * high_cut_hz.clamp(400.0, 18_000.0) / sr).exp())
            .clamp(0.05, 0.95);
        let wet = db_to_lin(wet_db).min(0.65);
        let dry = db_to_lin(dry_db).min(1.2);
        Self {
            combs,
            pos: [0; 4],
            lp: [0.0; 4],
            feedback,
            damp,
            wet,
            dry,
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        let mut wet_sum = 0.0f32;
        for c in 0..4 {
            let buf = &mut self.combs[c];
            let p = self.pos[c];
            let y = buf[p];
            self.lp[c] += (y - self.lp[c]) * self.damp;
            buf[p] = x + self.lp[c] * self.feedback;
            self.pos[c] = if p + 1 >= buf.len() { 0 } else { p + 1 };
            wet_sum += y;
        }
        x * self.dry + wet_sum * 0.25 * self.wet
    }
}

#[derive(Debug, Clone)]
enum DspStage {
    Biquad(Biquad),
    OnePoleLp { alpha: f32, state: f32 },
    OnePoleHp { alpha: f32, prev_x: f32, state: f32 },
    ThreeEq {
        low: Biquad,
        high: Biquad,
        mid_gain: f32,
    },
    Gain(f32),
    Distortion { drive: f32, mix: f32 },
    Compressor {
        thresh: f32,
        slope: f32,
        att_a: f32,
        rel_a: f32,
        makeup: f32,
        env: f32,
    },
    Echo {
        buf: Vec<f32>,
        pos: usize,
        feedback: f32,
        dry: f32,
        wet: f32,
    },
    Reverb(SimpleReverb),
}

/// Per-event real-time DSP effect chain compiled from parsed FMOD Studio `LIST[BEFX]` descriptors.
///
/// Provenance: ngpfmod_daemon_x64:0x1400085a0
#[derive(Debug, Clone, Default)]
pub struct BusDspChain {
    defs: Vec<FmodBusEffect>,
    built_sr: f32,
    stages: Vec<DspStage>,
}

impl BusDspChain {
    #[must_use]
    pub fn from_effects(effects: &[FmodBusEffect]) -> Self {
        let mut chain = Self {
            defs: effects.to_vec(),
            built_sr: 0.0,
            stages: Vec::new(),
        };
        if !effects.is_empty() {
            chain.rebuild_for_sr(48_000.0);
        }
        chain
    }

    #[must_use]
    pub fn stage_count(&self) -> usize {
        self.stages.len()
    }

    fn rebuild_for_sr(&mut self, sample_rate: f32) {
        let sr = sample_rate.max(8_000.0);
        self.built_sr = sr;
        self.stages.clear();

        for eff in &self.defs {
            if eff.bypassed {
                continue;
            }
            match eff.kind {
                FmodDspEffectKind::Lowpass {
                    cutoff_hz,
                    resonance,
                } => {
                    if cutoff_hz < 20_500.0 {
                        self.stages.push(DspStage::Biquad(Biquad::lowpass(
                            sr,
                            cutoff_hz,
                            (resonance * 0.707).clamp(0.5, 4.0),
                        )));
                    }
                }
                FmodDspEffectKind::Highpass {
                    cutoff_hz,
                    resonance,
                } => {
                    if cutoff_hz > 25.0 {
                        self.stages.push(DspStage::Biquad(Biquad::highpass(
                            sr,
                            cutoff_hz,
                            (resonance * 0.707).clamp(0.5, 4.0),
                        )));
                    }
                }
                FmodDspEffectKind::LowpassSimple { cutoff_hz } => {
                    if cutoff_hz < 20_500.0 {
                        let alpha = (1.0 - (-2.0 * PI * cutoff_hz.clamp(30.0, sr * 0.45) / sr).exp())
                            .clamp(1e-4, 1.0);
                        self.stages.push(DspStage::OnePoleLp { alpha, state: 0.0 });
                    }
                }
                FmodDspEffectKind::HighpassSimple { cutoff_hz } => {
                    if cutoff_hz > 25.0 {
                        let rc = 1.0 / (2.0 * PI * cutoff_hz.clamp(20.0, sr * 0.45));
                        let dt = 1.0 / sr;
                        let alpha = (rc / (rc + dt)).clamp(0.05, 0.9999);
                        self.stages.push(DspStage::OnePoleHp {
                            alpha,
                            prev_x: 0.0,
                            state: 0.0,
                        });
                    }
                }
                FmodDspEffectKind::ThreeEq {
                    low_gain_db,
                    mid_gain_db,
                    high_gain_db,
                    low_crossover_hz,
                    high_crossover_hz,
                    ..
                } => {
                    let mid = mid_gain_db.clamp(-12.0, 9.0);
                    let low_rel = (low_gain_db - mid).clamp(-18.0, 12.0);
                    let high_rel = (high_gain_db - mid).clamp(-18.0, 12.0);
                    if low_rel.abs() > 0.1 || high_rel.abs() > 0.1 || mid.abs() > 0.1 {
                        self.stages.push(DspStage::ThreeEq {
                            low: Biquad::low_shelf(sr, low_crossover_hz.clamp(60.0, 2000.0), low_rel),
                            high: Biquad::high_shelf(
                                sr,
                                high_crossover_hz.clamp(1200.0, 16_000.0),
                                high_rel,
                            ),
                            mid_gain: db_to_lin(mid),
                        });
                    }
                }
                FmodDspEffectKind::ParamEq {
                    center_hz,
                    bandwidth_oct,
                    gain_db,
                } => {
                    if gain_db.abs() > 0.1 {
                        self.stages.push(DspStage::Biquad(Biquad::peaking_eq(
                            sr,
                            center_hz,
                            bandwidth_oct,
                            gain_db,
                        )));
                    }
                }
                FmodDspEffectKind::Fader { gain_db } => {
                    if gain_db.abs() > 0.1 && gain_db > -24.0 {
                        self.stages.push(DspStage::Gain(db_to_lin(gain_db.clamp(-24.0, 9.0))));
                    }
                }
                FmodDspEffectKind::Distortion { level } => {
                    if level > 0.01 {
                        self.stages.push(DspStage::Distortion {
                            drive: 1.0 + level * 7.0,
                            mix: level.clamp(0.0, 0.75),
                        });
                    }
                }
                FmodDspEffectKind::Compressor {
                    threshold_db,
                    ratio,
                    attack_ms,
                    release_ms,
                    gain_makeup_db,
                } => {
                    let thresh = db_to_lin(threshold_db.clamp(-40.0, 0.0)).max(0.01);
                    let slope = (1.0 - 1.0 / ratio.max(1.0)).clamp(0.0, 0.96);
                    let att_a = (1.0 - (-1.0 / ((attack_ms.max(0.5) * 0.001) * sr)).exp())
                        .clamp(1e-4, 1.0);
                    let rel_a = (1.0 - (-1.0 / ((release_ms.max(10.0) * 0.001) * sr)).exp())
                        .clamp(1e-5, 1.0);
                    let makeup = db_to_lin(gain_makeup_db.clamp(-12.0, 12.0));
                    self.stages.push(DspStage::Compressor {
                        thresh,
                        slope,
                        att_a,
                        rel_a,
                        makeup,
                        env: 0.0,
                    });
                }
                FmodDspEffectKind::Limiter {
                    release_ms,
                    ceiling_db,
                    max_gain_db,
                } => {
                    let thresh = db_to_lin(ceiling_db.clamp(-12.0, 0.0)).max(0.1);
                    let rel_a = (1.0 - (-1.0 / ((release_ms.max(5.0) * 0.001) * sr)).exp())
                        .clamp(1e-5, 1.0);
                    self.stages.push(DspStage::Compressor {
                        thresh,
                        slope: 0.95,
                        att_a: 0.5,
                        rel_a,
                        makeup: db_to_lin(max_gain_db.clamp(0.0, 6.0)),
                        env: 0.0,
                    });
                }
                FmodDspEffectKind::Echo {
                    delay_ms,
                    feedback_pct,
                    dry_db,
                    wet_db,
                } => {
                    let wet = db_to_lin(wet_db).min(0.6);
                    let dry = db_to_lin(dry_db).min(1.0);
                    if wet > 0.01 || dry < 0.99 {
                        let delay_samples =
                            ((delay_ms.clamp(5.0, 600.0) * 0.001 * sr).round() as usize)
                                .clamp(16, 32_768);
                        self.stages.push(DspStage::Echo {
                            buf: vec![0.0; delay_samples],
                            pos: 0,
                            feedback: (feedback_pct * 0.01).clamp(0.0, 0.72),
                            dry,
                            wet,
                        });
                    }
                }
                FmodDspEffectKind::SfxReverb {
                    decay_ms,
                    high_cut_hz,
                    wet_db,
                    dry_db,
                    ..
                } => {
                    if wet_db > -60.0 {
                        self.stages.push(DspStage::Reverb(SimpleReverb::new(
                            sr,
                            decay_ms,
                            high_cut_hz,
                            wet_db,
                            dry_db,
                        )));
                    }
                }
                FmodDspEffectKind::ConvolutionReverb { wet_db, dry_db, .. } => {
                    // Approximate short cockpit/exterior convolution IR with a damped room tail.
                    if wet_db > -60.0 {
                        self.stages.push(DspStage::Reverb(SimpleReverb::new(
                            sr,
                            650.0,
                            3800.0,
                            (wet_db - 6.0).max(-60.0),
                            dry_db,
                        )));
                    }
                }
                FmodDspEffectKind::Other { .. } => {}
            }
        }
    }

    #[inline]
    pub fn process(&mut self, mut x: f32, sample_rate: f32) -> f32 {
        if self.defs.is_empty() {
            return x;
        }
        if (self.built_sr - sample_rate).abs() > 1.0 {
            self.rebuild_for_sr(sample_rate);
        }
        for stage in &mut self.stages {
            x = match stage {
                DspStage::Biquad(bq) => bq.process(x),
                DspStage::OnePoleLp { alpha, state } => {
                    *state += (x - *state) * *alpha;
                    *state
                }
                DspStage::OnePoleHp {
                    alpha,
                    prev_x,
                    state,
                } => {
                    let y = *alpha * (*state + x - *prev_x);
                    *prev_x = x;
                    *state = y;
                    y
                }
                DspStage::ThreeEq {
                    low,
                    high,
                    mid_gain,
                } => high.process(low.process(x * *mid_gain)),
                DspStage::Gain(g) => x * *g,
                DspStage::Distortion { drive, mix } => {
                    let shaped = (x * *drive).tanh() / drive.tanh().max(0.1);
                    x * (1.0 - *mix) + shaped * *mix
                }
                DspStage::Compressor {
                    thresh,
                    slope,
                    att_a,
                    rel_a,
                    makeup,
                    env,
                } => {
                    let level = x.abs();
                    let coef = if level > *env { *att_a } else { *rel_a };
                    *env += (level - *env) * coef;
                    let gain = if *env > *thresh {
                        (*thresh / *env).powf(*slope)
                    } else {
                        1.0
                    };
                    x * gain * *makeup
                }
                DspStage::Echo {
                    buf,
                    pos,
                    feedback,
                    dry,
                    wet,
                } => {
                    let delayed = buf[*pos];
                    buf[*pos] = x + delayed * *feedback;
                    *pos = if *pos + 1 >= buf.len() { 0 } else { *pos + 1 };
                    x * *dry + delayed * *wet
                }
                DspStage::Reverb(rev) => rev.process(x),
            };
        }
        if x.is_finite() { x } else { 0.0 }
    }
}

/// Real-time procedural rain patter & rainfall hiss synthesizer matching RBR's
/// `FUN_004d17e0` (300 Hz interior muffling) and `FUN_004b7b90` (stochastic raindrop impulse stream).
///
/// Provenance: rbr_sse_non4gb:0x004d17e0, rbr_sse_non4gb:0x004b7b90
#[derive(Debug, Clone)]
pub struct ProceduralRainSynth {
    rng: u32,
    samples_until_drop: i32,
    drop_env: f32,
    drop_phase: f32,
    drop_freq_inc: f32,
    drop_amp: f32,
    hiss_lp: f32,
    hiss_hp_prev: f32,
    hiss_hp: f32,
    cabin_lp: f32,
    smooth_gain: f32,
}

impl Default for ProceduralRainSynth {
    fn default() -> Self {
        Self {
            rng: 0x5EED_CAFE,
            samples_until_drop: 240,
            drop_env: 0.0,
            drop_phase: 0.0,
            drop_freq_inc: 0.0,
            drop_amp: 0.0,
            hiss_lp: 0.0,
            hiss_hp_prev: 0.0,
            hiss_hp: 0.0,
            cabin_lp: 0.0,
            smooth_gain: 0.0,
        }
    }
}

impl ProceduralRainSynth {
    #[inline]
    fn next_rand_u32(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        x
    }

    #[inline]
    fn next_rand_unit(&mut self) -> f32 {
        (self.next_rand_u32() & 0xFFFF) as f32 * (1.0 / 65535.0)
    }

    /// Generates one mono rain audio sample (`rain_intensity in 0..=1`).
    pub fn next_sample(
        &mut self,
        rain_intensity: f32,
        interior_view: bool,
        sample_rate: f32,
    ) -> f32 {
        let sr = sample_rate.max(8_000.0);
        let intensity = rain_intensity.clamp(0.0, 1.0);
        let alpha_g = (1.0 / (0.08 * sr)).clamp(1e-5, 0.05);
        self.smooth_gain += (intensity - self.smooth_gain) * alpha_g;
        if self.smooth_gain < 1e-4 {
            return 0.0;
        }

        // 1. Steady band-passed rainfall sheet noise.
        let white = self.next_rand_unit() * 2.0 - 1.0;
        let lp_cut = if interior_view { 1400.0 } else { 4200.0 };
        let lp_a = (1.0 - (-2.0 * PI * lp_cut / sr).exp()).clamp(1e-3, 0.9);
        self.hiss_lp += (white - self.hiss_lp) * lp_a;
        let hp_a = 0.96f32;
        self.hiss_hp = hp_a * (self.hiss_hp + self.hiss_lp - self.hiss_hp_prev);
        self.hiss_hp_prev = self.hiss_lp;

        // 2. Stochastic roof/windshield raindrop impulses (`RBR!0x004b7b90`).
        self.samples_until_drop -= 1;
        if self.samples_until_drop <= 0 {
            let rate_hz = 18.0 + self.smooth_gain * 110.0;
            let mean_gap = (sr / rate_hz).max(40.0);
            let jitter = 0.35 + self.next_rand_unit() * 1.30;
            self.samples_until_drop = (mean_gap * jitter) as i32;
            self.drop_env = 1.0;
            self.drop_phase = 0.0;
            // Roof thump + windshield glass tick frequencies (`650..2400 Hz`).
            let freq_hz = 650.0 + self.next_rand_unit() * 1750.0;
            self.drop_freq_inc = 2.0 * PI * freq_hz / sr;
            self.drop_amp = 0.18 + self.next_rand_unit() * 0.45;
        }

        let mut drop_s = 0.0f32;
        if self.drop_env > 1e-4 {
            drop_s = self.drop_phase.sin() * self.drop_env * self.drop_amp;
            self.drop_phase += self.drop_freq_inc;
            // ~5 ms decay per raindrop tap
            self.drop_env *= (-1.0 / (0.0055 * sr)).exp();
        }

        let raw = self.hiss_hp * 0.14 + drop_s * 0.42;

        // 3. Authentic `RBR!0x004d17e0` 300 Hz interior cabin roof muffling blend.
        let out = if interior_view {
            let a300 = (1.0 - (-2.0 * PI * 300.0 / sr).exp()).clamp(1e-4, 0.5);
            self.cabin_lp += (raw - self.cabin_lp) * a300;
            self.cabin_lp * 1.35 + drop_s * 0.18
        } else {
            raw * 0.85
        };

        out * self.smooth_gain * 0.32
    }
}

#[inline]
fn db_to_lin(db: f32) -> f32 {
    if db <= -79.5 {
        0.0
    } else {
        10.0f32.powf(db / 20.0)
    }
}
