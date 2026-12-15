//! Real-time audio DSP primitives for `rbr-audio`:
//! - `f64`-precision RBJ Audio EQ biquad filters (lowpass, highpass, shelves, peaking EQ)
//! - Per-bus FMOD Studio `LIST[BEFX]` effect chains (`Lowpass`, `Highpass`, `LowpassSimple`,
//!   `HighpassSimple`, true 12/24/48 dB/oct `ThreeEq` crossover, `ParamEq`, `Fader`, `Distortion`,
//!   `Compressor`, instantaneous peak-ceiling `Limiter`, rate-scaled `Echo`, `SfxReverb`,
//!   `ConvolutionReverb`) with pre-prepared rate invariants and zero RT callback allocations
//! - Authentic RBR procedural rain synthesizer (`RBR!0x004d17e0` 300 Hz cabin low-pass filter +
//!   `RBR!0x004b7b90` stochastic raindrop impulses) with smooth release envelope.
//!
//! Provenance: ngpfmod_daemon_x64:0x1400085a0, rbr_sse_non4gb:0x004d17e0, rbr_sse_non4gb:0x004b7b90

use std::f64::consts::TAU;

use rbr_formats::fmod_studio::{FmodBoundCurve, FmodBusEffect, FmodDspEffectKind, ThreeEqSlope};

use crate::convolution::{MonoPartitionedConvolver, StereoPartitionedConvolver};

/// Normalizes any requested sample rate into a safe finite range (`[8000, 384000]` Hz).
#[inline]
pub(crate) fn normalize_sample_rate(sample_rate: f32) -> f32 {
    if sample_rate.is_finite() {
        sample_rate.clamp(8_000.0, 384_000.0)
    } else {
        48_000.0
    }
}

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// Converts decibels to linear amplitude (`<= -79.5 dB` -> `0.0`).
#[inline]
fn db_to_lin(db: f32) -> f32 {
    let db = sanitize_f32(db, 0.0);
    if db <= -79.5 {
        0.0
    } else {
        10.0f32.powf(db.clamp(-80.0, 24.0) / 20.0)
    }
}

/// Computes rate-independent exponential smoothing coefficient `1 - exp(-1 / (tau_s * sr))` in `f64`
/// without cancellation or rate-dependent artificial floors.
#[inline]
fn exp_smooth_coef_f64(tau_s: f64, sr: f64) -> f64 {
    let denom = (tau_s * sr).max(1e-9);
    let a = -(-1.0 / denom).exp_m1();
    if a.is_finite() {
        a.clamp(0.0, 1.0)
    } else {
        1.0
    }
}

#[inline]
fn exp_smooth_coef(tau_s: f64, sr: f64) -> f32 {
    exp_smooth_coef_f64(tau_s, sr) as f32
}

/// Direct Form II Transposed second-order IIR biquad filter using `f64` coefficients and states
/// (eliminating low-frequency `1 - cos(w0)` cancellation at 96/192 kHz).
#[derive(Debug, Clone, Copy)]
pub struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Default for Biquad {
    fn default() -> Self {
        Self::identity()
    }
}

impl Biquad {
    #[must_use]
    pub const fn identity() -> Self {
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

    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    #[must_use]
    pub fn lowpass(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let f0 = f64::from(sanitize_f32(cutoff_hz, 5000.0)).clamp(10.0, sr * 0.45);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        // `1 - cos(w0) = 2 * sin^2(w0 / 2)` avoids catastrophic cancellation at low `f0 / sr`.
        let sin_half = (0.5 * w0).sin();
        let one_minus_cos = 2.0 * sin_half * sin_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        Self::from_norm(
            0.5 * one_minus_cos,
            one_minus_cos,
            0.5 * one_minus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        )
    }

    #[must_use]
    pub fn highpass(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let f0 = f64::from(sanitize_f32(cutoff_hz, 200.0)).clamp(10.0, sr * 0.45);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let cos_half = (0.5 * w0).cos();
        let one_plus_cos = 2.0 * cos_half * cos_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        Self::from_norm(
            0.5 * one_plus_cos,
            -one_plus_cos,
            0.5 * one_plus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        )
    }

    /// Exact `fmod.dll!0x1800f24f0` `ThreeEQ` lowpass (`R1-A3b-1`): clamps `f0` strictly to
    /// `[10.0, min(0.49 * sr, 22_000.0)]` with zero identity bypasses.
    #[must_use]
    fn lowpass_three_eq(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let mut bq = Self::identity();
        bq.set_lowpass_three_eq(sample_rate, cutoff_hz, q);
        bq
    }

    fn set_lowpass_three_eq(&mut self, sample_rate: f32, cutoff_hz: f32, q: f32) {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let max_fc = (sr * 0.49).clamp(10.0, 22_000.0);
        let f0 = f64::from(sanitize_f32(cutoff_hz, 400.0)).clamp(10.0, max_fc);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let sin_half = (0.5 * w0).sin();
        let one_minus_cos = 2.0 * sin_half * sin_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_minus_cos,
            one_minus_cos,
            0.5 * one_minus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    /// Exact `fmod.dll!0x1800f2400` `ThreeEQ` highpass (`R1-A3b-1`): clamps `f0` strictly to
    /// `[10.0, min(0.49 * sr, 22_000.0)]` with zero identity bypasses.
    #[must_use]
    fn highpass_three_eq(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let mut bq = Self::identity();
        bq.set_highpass_three_eq(sample_rate, cutoff_hz, q);
        bq
    }

    fn set_highpass_three_eq(&mut self, sample_rate: f32, cutoff_hz: f32, q: f32) {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let max_fc = (sr * 0.49).clamp(10.0, 22_000.0);
        let f0 = f64::from(sanitize_f32(cutoff_hz, 4000.0)).clamp(10.0, max_fc);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let cos_half = (0.5 * w0).cos();
        let one_plus_cos = 2.0 * cos_half * cos_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_plus_cos,
            -one_plus_cos,
            0.5 * one_plus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    #[must_use]
    pub fn low_shelf(sample_rate: f32, freq_hz: f32, gain_db: f32) -> Self {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let f0 = f64::from(sanitize_f32(freq_hz, 400.0)).clamp(20.0, sr * 0.45);
        let a = 10.0f64.powf(f64::from(sanitize_f32(gain_db, 0.0).clamp(-36.0, 24.0)) / 40.0);
        let w0 = TAU * f0 / sr;
        let cos_w = w0.cos();
        let sin_w = w0.sin();
        let beta = 2.0 * a.sqrt() * (sin_w / 2.0 * 2.0f64.sqrt());
        let a_p1 = a + 1.0;
        let a_m1 = a - 1.0;
        Self::from_norm(
            a * (a_p1 - a_m1 * cos_w + beta),
            2.0 * a * (a_m1 - a_p1 * cos_w),
            a * (a_p1 - a_m1 * cos_w - beta),
            a_p1 + a_m1 * cos_w + beta,
            -2.0 * (a_m1 + a_p1 * cos_w),
            a_p1 + a_m1 * cos_w - beta,
        )
    }

    #[must_use]
    pub fn high_shelf(sample_rate: f32, freq_hz: f32, gain_db: f32) -> Self {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let f0 = f64::from(sanitize_f32(freq_hz, 4000.0)).clamp(20.0, sr * 0.45);
        let a = 10.0f64.powf(f64::from(sanitize_f32(gain_db, 0.0).clamp(-36.0, 24.0)) / 40.0);
        let w0 = TAU * f0 / sr;
        let cos_w = w0.cos();
        let sin_w = w0.sin();
        let beta = 2.0 * a.sqrt() * (sin_w / 2.0 * 2.0f64.sqrt());
        let a_p1 = a + 1.0;
        let a_m1 = a - 1.0;
        Self::from_norm(
            a * (a_p1 + a_m1 * cos_w + beta),
            -2.0 * a * (a_m1 + a_p1 * cos_w),
            a * (a_p1 + a_m1 * cos_w - beta),
            a_p1 - a_m1 * cos_w + beta,
            2.0 * (a_m1 - a_p1 * cos_w),
            a_p1 - a_m1 * cos_w - beta,
        )
    }

    #[must_use]
    pub fn peaking_eq(sample_rate: f32, center_hz: f32, bandwidth_oct: f32, gain_db: f32) -> Self {
        let mut bq = Self::identity();
        bq.set_peaking_eq(sample_rate, center_hz, bandwidth_oct, gain_db);
        bq
    }

    fn from_norm(b0: f64, b1: f64, b2: f64, a0: f64, a1: f64, a2: f64) -> Self {
        let mut out = Self::identity();
        out.set_coeffs_from_norm(b0, b1, b2, a0, a1, a2);
        out
    }

    fn set_identity(&mut self) {
        self.b0 = 1.0;
        self.b1 = 0.0;
        self.b2 = 0.0;
        self.a1 = 0.0;
        self.a2 = 0.0;
    }

    fn set_coeffs_from_norm(&mut self, b0: f64, b1: f64, b2: f64, a0: f64, a1: f64, a2: f64) {
        if !a0.is_finite() || a0.abs() < 1e-12 {
            self.set_identity();
            return;
        }
        let inv = 1.0 / a0;
        let nb0 = b0 * inv;
        let nb1 = b1 * inv;
        let nb2 = b2 * inv;
        let na1 = a1 * inv;
        let na2 = a2 * inv;
        if nb0.is_finite()
            && nb1.is_finite()
            && nb2.is_finite()
            && na1.is_finite()
            && na2.is_finite()
        {
            self.b0 = nb0;
            self.b1 = nb1;
            self.b2 = nb2;
            self.a1 = na1;
            self.a2 = na2;
        } else {
            self.set_identity();
        }
    }

    /// Dedicated FMOD `BEFB 3` 4th-order lowpass stage (`fmod.dll!0x180072645..0x180074305`,
    /// `REG-A3b-3`): permits cutoff up to `0.5 * sr - 10 Hz` and stage-0 `Q = res / 0.76536685`
    /// (up to `13.0656` at `res = 10.0`) without `Biquad::lowpass`'s `Q <= 10` or `20.5 kHz` clamps.
    #[must_use]
    fn lowpass_fmod24(sample_rate: f32, cutoff_hz: f32, q: f32) -> Self {
        let mut bq = Self::identity();
        bq.set_lowpass_fmod24(sample_rate, cutoff_hz, q);
        bq
    }

    fn set_lowpass_fmod24(&mut self, sample_rate: f32, cutoff_hz: f32, q: f32) {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let max_fc = (0.5 * sr - 10.0).max(10.0);
        let raw_hz = f64::from(sanitize_f32(cutoff_hz, 5000.0));
        // Exact `fmod.dll!0x18007407e..0x1800740a5` (`REG-A3b-3-R2`): unconditionally bypass to
        // unity (`memcpy`) whenever `cutoff_hz >= 0.5 * sr - 10.0`, regardless of resonance.
        if raw_hz >= max_fc {
            self.set_identity();
            return;
        }
        let f0 = raw_hz.clamp(10.0, max_fc);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 13.5);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let sin_half = (0.5 * w0).sin();
        let one_minus_cos = 2.0 * sin_half * sin_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_minus_cos,
            one_minus_cos,
            0.5 * one_minus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    /// Updates lowpass coefficients in-place while preserving internal delay states (`z1`, `z2`).
    pub fn set_lowpass(&mut self, sample_rate: f32, cutoff_hz: f32, q: f32) {
        let sr_f = normalize_sample_rate(sample_rate);
        let hz = sanitize_f32(cutoff_hz, 5000.0);
        if hz >= (sr_f * 0.45).min(20_500.0) {
            self.set_identity();
            return;
        }
        let sr = f64::from(sr_f);
        let f0 = f64::from(hz).clamp(10.0, sr * 0.45);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let sin_half = (0.5 * w0).sin();
        let one_minus_cos = 2.0 * sin_half * sin_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_minus_cos,
            one_minus_cos,
            0.5 * one_minus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    /// Updates highpass coefficients in-place while preserving internal delay states (`z1`, `z2`).
    pub fn set_highpass(&mut self, sample_rate: f32, cutoff_hz: f32, q: f32) {
        let sr_f = normalize_sample_rate(sample_rate);
        let hz = sanitize_f32(cutoff_hz, 200.0);
        if hz <= 15.0 {
            self.set_identity();
            return;
        }
        let sr = f64::from(sr_f);
        let f0 = f64::from(hz).clamp(10.0, sr * 0.45);
        let q = f64::from(sanitize_f32(q, std::f32::consts::FRAC_1_SQRT_2)).clamp(0.35, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let cos_half = (0.5 * w0).cos();
        let one_plus_cos = 2.0 * cos_half * cos_half;
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_plus_cos,
            -one_plus_cos,
            0.5 * one_plus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    /// Updates low-shelf coefficients in-place while preserving internal delay states (`z1`, `z2`).
    pub fn set_low_shelf(&mut self, sample_rate: f32, freq_hz: f32, gain_db: f32) {
        let g = sanitize_f32(gain_db, 0.0).clamp(-36.0, 24.0);
        if g.abs() < 0.05 {
            self.set_identity();
            return;
        }
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let f0 = f64::from(sanitize_f32(freq_hz, 400.0)).clamp(20.0, sr * 0.45);
        let a = 10.0f64.powf(f64::from(g) / 40.0);
        let w0 = TAU * f0 / sr;
        let cos_w = w0.cos();
        let sin_w = w0.sin();
        let beta = 2.0 * a.sqrt() * (sin_w / 2.0 * 2.0f64.sqrt());
        let a_p1 = a + 1.0;
        let a_m1 = a - 1.0;
        self.set_coeffs_from_norm(
            a * (a_p1 - a_m1 * cos_w + beta),
            2.0 * a * (a_m1 - a_p1 * cos_w),
            a * (a_p1 - a_m1 * cos_w - beta),
            a_p1 + a_m1 * cos_w + beta,
            -2.0 * (a_m1 + a_p1 * cos_w),
            a_p1 + a_m1 * cos_w - beta,
        );
    }

    /// Dedicated FMOD `BEFB 5` resonant highpass (`fmod.dll!0x18006de50..0x18006fcef`, `A3b-O2-7`):
    /// uses `Q = resonance` directly over `0.5..=10.0` (`alpha = sin(w0) * 0.5 / resonance`) with
    /// no `FRAC_1_SQRT_2` scaling, no `<= 4.0` clamp, and active cutoff down to `10.0 Hz`.
    #[must_use]
    fn highpass_fmod(sample_rate: f32, cutoff_hz: f32, resonance: f32) -> Self {
        let mut bq = Self::identity();
        bq.set_highpass_fmod(sample_rate, cutoff_hz, resonance);
        bq
    }

    fn set_highpass_fmod(&mut self, sample_rate: f32, cutoff_hz: f32, resonance: f32) {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let max_fc = (0.5 * sr - 10.0).max(10.0);
        let f0 = f64::from(sanitize_f32(cutoff_hz, 5000.0)).clamp(10.0, max_fc);
        let q = f64::from(sanitize_f32(resonance, 1.0)).clamp(0.5, 10.0);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin();
        let cos_w = w0.cos();
        let cos_half = (0.5 * w0).cos();
        let one_plus_cos = 2.0 * cos_half * cos_half;
        let alpha = sin_w * (0.5 / q);
        let a0 = 1.0 + alpha;
        self.set_coeffs_from_norm(
            0.5 * one_plus_cos,
            -one_plus_cos,
            0.5 * one_plus_cos,
            a0,
            -2.0 * cos_w,
            1.0 - alpha,
        );
    }

    /// Updates peaking EQ coefficients in-place matching `fmod.dll!0x180077c89..0x180079339`
    /// (`A3b-O2-2`: `A = 10^(gain_db * 0.05)`, `alpha = sin(w0) * 0.5 * bw`), preserving delay state.
    pub fn set_peaking_eq(
        &mut self,
        sample_rate: f32,
        center_hz: f32,
        bandwidth_oct: f32,
        gain_db: f32,
    ) {
        let g = sanitize_f32(gain_db, 0.0).clamp(-30.0, 30.0);
        if g.abs() < 1e-4 {
            self.set_identity();
            return;
        }
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let max_fc = (0.5 * sr - 10.0).max(20.0);
        let f0 = f64::from(sanitize_f32(center_hz, 8000.0)).clamp(20.0, max_fc);
        let bw = f64::from(sanitize_f32(bandwidth_oct, 1.0)).clamp(0.2, 5.0);
        let a = 10.0f64.powf(f64::from(g) * 0.05);
        let w0 = TAU * f0 / sr;
        let sin_w = w0.sin().max(1e-9);
        let cos_w = w0.cos();
        let alpha = sin_w * 0.5 * bw;
        self.set_coeffs_from_norm(
            1.0 + alpha * a,
            -2.0 * cos_w,
            1.0 - alpha * a,
            1.0 + alpha / a,
            -2.0 * cos_w,
            1.0 - alpha / a,
        );
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let xf = if x.is_finite() { f64::from(x) } else { 0.0 };
        let y = self.b0 * xf + self.z1;
        let z1_next = self.b1 * xf - self.a1 * y + self.z2;
        let z2_next = self.b2 * xf - self.a2 * y;
        if y.is_finite() && z1_next.is_finite() && z2_next.is_finite() {
            // Flush subnormals to zero to keep RT DSP predictable.
            self.z1 = if z1_next.abs() < 1e-30 { 0.0 } else { z1_next };
            self.z2 = if z2_next.abs() < 1e-30 { 0.0 } else { z2_next };
            y as f32
        } else {
            self.z1 = 0.0;
            self.z2 = 0.0;
            0.0
        }
    }

    /// Conservative analytical impulse-response settling bound in samples (to `-120 dB`)
    /// derived strictly from the biquad's pole radius (`z^2 + a1*z + a2 = 0`).
    pub(crate) fn ringout_samples(&self, sr: f32) -> usize {
        let disc = self.a1 * self.a1 - 4.0 * self.a2;
        let r = if disc <= 0.0 {
            self.a2.max(0.0).sqrt()
        } else {
            0.5 * (self.a1.abs() + disc.sqrt())
        };
        if !r.is_finite() || r <= 1e-6 {
            return 0;
        }
        let cap = (f64::from(normalize_sample_rate(sr)) * 0.5).ceil() as usize;
        if r >= 1.0 - 1e-7 {
            return cap;
        }
        ((-15.0 / r.ln()).ceil() as usize).clamp(1, cap)
    }
}

/// True Linkwitz-Riley 3-band crossover supporting FMOD's 12 dB/oct (LR2), 24 dB/oct (LR4), and
/// Exact `fmod.dll!0x1800708f0..0x180070978` `HighpassSimple` 1-pole coefficient (`A3b-O3-3`):
/// - `hz >= 22000.0` -> `0.0` (mute)
/// - `hz <= sr / pi` -> `RC / (RC + dt)` (`RC = 1 / (2*pi*hz)`) down to `10.0 Hz`
/// - `sr / pi < hz < 22000.0` -> linear taper `(1/3) * (22000.0 - hz) / (22000.0 - sr / pi)`.
#[inline]
fn fmod_highpass_simple_alpha(hz: f32, sr: f32) -> f32 {
    let hz = sanitize_f32(hz, 10.0).clamp(10.0, 22_000.0);
    if hz >= 22_000.0 {
        return 0.0;
    }
    let knee = sr * std::f32::consts::FRAC_1_PI;
    if hz <= knee {
        let rc = (1.0 / std::f64::consts::TAU) / f64::from(hz);
        let dt = 1.0 / f64::from(sr);
        ((rc / (rc + dt)) as f32).clamp(0.0, 1.0)
    } else {
        let denom = (22_000.0 - knee).max(1.0);
        ((1.0 / 3.0) * (22_000.0 - hz) / denom).clamp(0.0, 1.0)
    }
}

/// Exact `fmod.dll!0x180090420..0x180092eef, 0x1800f2400` 3-band crossover EQ (`A3b-O3-1`):
/// - Independent `[10.0, min(0.49*sr, 22000.0)]` low/high crossovers (preserving `hi < lo`).
/// - Parallel topology: `low = LP_lo(x)`, `mid = LP_hi(HP_lo(x))`, `high = HP_hi(x)` directly from `x`,
///   summed as `low*gl + sign*mid*gm + high*gh` (`sign = -1` for 12 dB/oct, `+1` for 24/48 dB/oct).
/// - `Slope48Db` Qs `0.54f` and `1.34f` (`fmod.dll!0x180092e59`).
#[derive(Debug, Clone)]
struct ThreeEqCrossover {
    sr: f32,
    slope: ThreeEqSlope,
    lo_hz: f32,
    hi_hz: f32,
    low_lp: [Biquad; 4],
    low_hp: [Biquad; 4],
    high_lp: [Biquad; 4],
    high_hp: [Biquad; 4],
    low_gain: f32,
    mid_gain: f32,
    high_gain: f32,
}

impl ThreeEqCrossover {
    fn new(
        sr: f32,
        low_gain_db: f32,
        mid_gain_db: f32,
        high_gain_db: f32,
        low_crossover_hz: f32,
        high_crossover_hz: f32,
        slope: ThreeEqSlope,
    ) -> Self {
        let max_hz = (sr * 0.49).min(22_000.0);
        let lo_hz = sanitize_f32(low_crossover_hz, 400.0).clamp(10.0, max_hz);
        let hi_hz = sanitize_f32(high_crossover_hz, 4000.0).clamp(10.0, max_hz);
        let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;
        let qs: [f32; 4] = match slope {
            ThreeEqSlope::Slope12Db => [0.5, inv_sqrt2, inv_sqrt2, inv_sqrt2],
            ThreeEqSlope::Slope24Db => [inv_sqrt2, inv_sqrt2, inv_sqrt2, inv_sqrt2],
            ThreeEqSlope::Slope48Db => [0.54, 1.34, 0.54, 1.34],
        };
        let mut low_lp = [Biquad::identity(); 4];
        let mut low_hp = [Biquad::identity(); 4];
        let mut high_lp = [Biquad::identity(); 4];
        let mut high_hp = [Biquad::identity(); 4];
        let stages = match slope {
            ThreeEqSlope::Slope12Db => 1,
            ThreeEqSlope::Slope24Db => 2,
            ThreeEqSlope::Slope48Db => 4,
        };
        for i in 0..stages {
            low_lp[i] = Biquad::lowpass_three_eq(sr, lo_hz, qs[i]);
            low_hp[i] = Biquad::highpass_three_eq(sr, lo_hz, qs[i]);
            high_lp[i] = Biquad::lowpass_three_eq(sr, hi_hz, qs[i]);
            high_hp[i] = Biquad::highpass_three_eq(sr, hi_hz, qs[i]);
        }
        Self {
            sr,
            slope,
            lo_hz,
            hi_hz,
            low_lp,
            low_hp,
            high_lp,
            high_hp,
            low_gain: db_to_lin(low_gain_db.clamp(-80.0, 10.0)),
            mid_gain: db_to_lin(mid_gain_db.clamp(-80.0, 10.0)),
            high_gain: db_to_lin(high_gain_db.clamp(-80.0, 10.0)),
        }
    }

    fn update_params(
        &mut self,
        low_gain_db: f32,
        mid_gain_db: f32,
        high_gain_db: f32,
        low_crossover_hz: f32,
        high_crossover_hz: f32,
    ) {
        self.low_gain = db_to_lin(sanitize_f32(low_gain_db, 0.0).clamp(-80.0, 10.0));
        self.mid_gain = db_to_lin(sanitize_f32(mid_gain_db, 0.0).clamp(-80.0, 10.0));
        self.high_gain = db_to_lin(sanitize_f32(high_gain_db, 0.0).clamp(-80.0, 10.0));
        let max_hz = (self.sr * 0.49).min(22_000.0);
        let lo_hz = sanitize_f32(low_crossover_hz, self.lo_hz).clamp(10.0, max_hz);
        let hi_hz = sanitize_f32(high_crossover_hz, self.hi_hz).clamp(10.0, max_hz);
        let lo_changed = (lo_hz - self.lo_hz).abs() > 0.25;
        let hi_changed = (hi_hz - self.hi_hz).abs() > 0.25;
        if !lo_changed && !hi_changed {
            return;
        }
        let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;
        let qs: [f32; 4] = match self.slope {
            ThreeEqSlope::Slope12Db => [0.5, inv_sqrt2, inv_sqrt2, inv_sqrt2],
            ThreeEqSlope::Slope24Db => [inv_sqrt2, inv_sqrt2, inv_sqrt2, inv_sqrt2],
            ThreeEqSlope::Slope48Db => [0.54, 1.34, 0.54, 1.34],
        };
        let stages = match self.slope {
            ThreeEqSlope::Slope12Db => 1,
            ThreeEqSlope::Slope24Db => 2,
            ThreeEqSlope::Slope48Db => 4,
        };
        if lo_changed {
            self.lo_hz = lo_hz;
            for (i, &q) in qs.iter().enumerate().take(stages) {
                self.low_lp[i].set_lowpass_three_eq(self.sr, lo_hz, q);
                self.low_hp[i].set_highpass_three_eq(self.sr, lo_hz, q);
            }
        }
        if hi_changed {
            self.hi_hz = hi_hz;
            for (i, &q) in qs.iter().enumerate().take(stages) {
                self.high_lp[i].set_lowpass_three_eq(self.sr, hi_hz, q);
                self.high_hp[i].set_highpass_three_eq(self.sr, hi_hz, q);
            }
        }
    }

    fn reset(&mut self) {
        for f in self
            .low_lp
            .iter_mut()
            .chain(&mut self.low_hp)
            .chain(&mut self.high_lp)
            .chain(&mut self.high_hp)
        {
            f.reset();
        }
    }

    fn ringout_samples(&self, sr: f32) -> usize {
        let stages = match self.slope {
            ThreeEqSlope::Slope12Db => 1,
            ThreeEqSlope::Slope24Db => 2,
            ThreeEqSlope::Slope48Db => 4,
        };
        let cap = (f64::from(normalize_sample_rate(sr)) * 0.5).ceil() as usize;
        let mut sum = 0usize;
        for i in 0..stages {
            sum = sum
                .saturating_add(self.low_lp[i].ringout_samples(sr))
                .saturating_add(self.high_lp[i].ringout_samples(sr));
        }
        sum.min(cap)
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        let stages = match self.slope {
            ThreeEqSlope::Slope12Db => 1,
            ThreeEqSlope::Slope24Db => 2,
            ThreeEqSlope::Slope48Db => 4,
        };
        let mut lo = x;
        let mut hp_lo = x;
        let mut hi = x;
        for i in 0..stages {
            lo = self.low_lp[i].process(lo);
            hp_lo = self.low_hp[i].process(hp_lo);
            hi = self.high_hp[i].process(hi);
        }
        let mut mid = hp_lo;
        for i in 0..stages {
            mid = self.high_lp[i].process(mid);
        }
        // `fmod.dll!0x180092420..0x18009244b`: slope 0 (12 dB/oct) subtracts mid (`low*gl - mid*gm + high*gh`);
        // `0x18009227e..0x1800922a9`: slope 1/2 (24/48 dB/oct) adds mid (`low*gl + mid*gm + high*gh`).
        if matches!(self.slope, ThreeEqSlope::Slope12Db) {
            lo * self.low_gain - mid * self.mid_gain + hi * self.high_gain
        } else {
            lo * self.low_gain + mid * self.mid_gain + hi * self.high_gain
        }
    }
}

/// 8-comb + 4-allpass Schroeder/Freeverb algorithmic reverb (`FMOD_DSP_TYPE_SFXREVERB`) with
/// rate-independent comb/allpass spacing, optional stereo decorrelation offset (`channel_spread`),
/// and full authored `decay_ms`, `early_delay_ms`, `late_delay_ms`, `hf_ref_hz`, `hf_decay_pct`,
/// `diffusion_pct`, `density_pct`, `low_shelf_freq_hz`, `low_shelf_gain_db`, `high_cut_hz`,
/// `early_late_mix_pct`, `wet_db`, and `dry_db` controls (zero RT heap allocations).
#[derive(Debug, Clone)]
struct SimpleReverb {
    sr: f32,
    hf_ref_hz: f32,
    hf_decay_pct: f32,
    low_shelf_freq_hz: f32,
    low_shelf_active: bool,
    low_shelf: Biquad,
    pre_delay_buf: Vec<f32>,
    pre_delay_pos: usize,
    early_tap_offset: usize,
    late_tap_offset: usize,
    combs: [Vec<f32>; 8],
    comb_pos: [usize; 8],
    fb: [f32; 8],
    lp: [f32; 8],
    allpasses: [Vec<f32>; 4],
    ap_pos: [usize; 4],
    ap_gain: f32,
    damp: f32,
    high_cut_alpha: f32,
    high_cut_state: f32,
    early_gain: f32,
    late_gain: f32,
    wet: f32,
    dry: f32,
}

impl SimpleReverb {
    #[allow(clippy::too_many_arguments)]
    fn new(
        sample_rate: f32,
        decay_ms: f32,
        early_delay_ms: f32,
        late_delay_ms: f32,
        hf_ref_hz: f32,
        hf_decay_pct: f32,
        diffusion_pct: f32,
        density_pct: f32,
        low_shelf_freq_hz: f32,
        low_shelf_gain_db: f32,
        high_cut_hz: f32,
        early_late_mix_pct: f32,
        wet_db: f32,
        dry_db: f32,
        stereo_spread_44k: usize,
    ) -> Self {
        let sr = normalize_sample_rate(sample_rate);
        // Classic Jezar Freeverb 8 parallel damped combs (25.3..36.7 ms at 44.1 kHz) and
        // 4 series Schroeder allpass diffusers (5.1..12.6 ms at 44.1 kHz), scaled cleanly to `sr`.
        const BASE_COMB_44K: [f64; 8] = [
            1116.0, 1188.0, 1277.0, 1356.0, 1422.0, 1491.0, 1557.0, 1617.0,
        ];
        const BASE_AP_44K: [f64; 4] = [556.0, 441.0, 341.0, 225.0];

        let decay_s = f64::from(sanitize_f32(decay_ms, 1000.0).clamp(80.0, 20_000.0)) * 0.001;
        let early_s = f64::from(sanitize_f32(early_delay_ms, 15.0).clamp(0.0, 300.0)) * 0.001;
        let late_s = f64::from(sanitize_f32(late_delay_ms, 25.0).clamp(0.0, 100.0)) * 0.001;
        let early_tap_offset = ((early_s * f64::from(sr)).round() as usize).clamp(0, 120_000);
        let late_tap_offset =
            (((early_s + late_s) * f64::from(sr)).round() as usize).clamp(early_tap_offset, 160_000);
        let pre_len = (late_tap_offset + 1).max(1);

        let density_scale =
            0.75 + 0.25 * f64::from(sanitize_f32(density_pct, 100.0).clamp(0.0, 100.0) * 0.01);
        let spread_44k = stereo_spread_44k as f64;
        let sr_ratio = f64::from(sr) / 44_100.0;

        let mut combs: [Vec<f32>; 8] = std::array::from_fn(|i| {
            let n = (((BASE_COMB_44K[i] * density_scale + spread_44k) * sr_ratio).round() as usize)
                .clamp(16, 32_768);
            vec![0.0f32; n]
        });
        // Guarantee strictly distinct comb lengths even at extreme rates/density.
        for i in 1..8 {
            if combs[i].len() <= combs[i - 1].len() {
                combs[i].resize(combs[i - 1].len() + 7, 0.0);
            }
        }
        let fb: [f32; 8] = std::array::from_fn(|i| {
            // Exact RT60 comb feedback: g = 10^(-3 * T_comb / T_60).
            let t_comb = combs[i].len() as f64 / f64::from(sr);
            (10.0f64.powf(-3.0 * t_comb / decay_s) as f32).clamp(0.05, 0.985)
        });

        let mut allpasses: [Vec<f32>; 4] = std::array::from_fn(|i| {
            let n = (((BASE_AP_44K[i] + spread_44k) * sr_ratio).round() as usize).clamp(8, 16_384);
            vec![0.0f32; n]
        });
        for i in 1..4 {
            if allpasses[i].len() == allpasses[i - 1].len() {
                allpasses[i].resize(allpasses[i].len() + 5, 0.0);
            }
        }
        // `diffusion_pct` (0..100%) controls Schroeder allpass feedback (`0.0` = bypass, `100%` = 0.5).
        let diff_01 = sanitize_f32(diffusion_pct, 100.0).clamp(0.0, 100.0) * 0.01;
        let ap_gain = (diff_01 * 0.5).clamp(0.0, 0.55);

        let hf_ref_hz = sanitize_f32(hf_ref_hz, 5000.0).clamp(20.0, 20_000.0);
        let hf_decay_pct = sanitize_f32(hf_decay_pct, 50.0).clamp(10.0, 100.0);
        let damp = Self::compute_damp(sr, high_cut_hz, hf_ref_hz, hf_decay_pct);
        let high_cut_alpha = Self::compute_high_cut_alpha(sr, high_cut_hz);

        let ls_freq = sanitize_f32(low_shelf_freq_hz, 250.0).clamp(20.0, 1000.0);
        let ls_gain = sanitize_f32(low_shelf_gain_db, 0.0).clamp(-36.0, 12.0);
        let low_shelf_active = ls_gain.abs() >= 0.05;
        let low_shelf = if low_shelf_active {
            Biquad::low_shelf(sr, ls_freq, ls_gain)
        } else {
            Biquad::identity()
        };

        let late_mix = sanitize_f32(early_late_mix_pct, 50.0).clamp(0.0, 100.0) * 0.01;
        let early_gain = (1.0 - late_mix) * 0.7;
        let late_gain = late_mix;

        let wet = db_to_lin(sanitize_f32(wet_db, -6.0).clamp(-80.0, 20.0));
        let dry = db_to_lin(sanitize_f32(dry_db, 0.0).clamp(-80.0, 20.0));

        Self {
            sr,
            hf_ref_hz,
            hf_decay_pct,
            low_shelf_freq_hz: ls_freq,
            low_shelf_active,
            low_shelf,
            pre_delay_buf: vec![0.0; pre_len],
            pre_delay_pos: 0,
            early_tap_offset,
            late_tap_offset,
            combs,
            comb_pos: [0; 8],
            fb,
            lp: [0.0; 8],
            allpasses,
            ap_pos: [0; 4],
            ap_gain,
            damp,
            high_cut_alpha,
            high_cut_state: 0.0,
            early_gain,
            late_gain,
            wet,
            dry,
        }
    }

    fn compute_damp(sr: f32, high_cut_hz: f32, hf_ref_hz: f32, hf_decay_pct: f32) -> f32 {
        let hf_ratio = hf_decay_pct.clamp(10.0, 100.0) * 0.01;
        let cut_hz = sanitize_f32(high_cut_hz, 8000.0).clamp(20.0, sr * 0.45);
        let ref_hz = sanitize_f32(hf_ref_hz, 5000.0).clamp(20.0, sr * 0.45);
        // Combine authored `hf_ref_hz` + `hf_decay_pct` with `high_cut_hz` ceiling.
        let eff_cut = (cut_hz.min(ref_hz * (0.4 + 1.6 * hf_ratio)) * (0.25 + 0.75 * hf_ratio))
            .clamp(20.0, sr * 0.45);
        let lp_alpha = (1.0 - (-TAU * f64::from(eff_cut) / f64::from(sr)).exp()) as f32;
        (1.0 - lp_alpha).clamp(0.02, 0.995)
    }

    fn compute_high_cut_alpha(sr: f32, high_cut_hz: f32) -> f32 {
        let cut_hz = sanitize_f32(high_cut_hz, 20_000.0);
        if cut_hz >= sr * 0.44 || cut_hz >= 19_500.0 {
            return 1.0;
        }
        let c = f64::from(cut_hz.clamp(20.0, sr * 0.45));
        (1.0 - (-TAU * c / f64::from(sr)).exp()) as f32
    }

    fn set_low_shelf_gain_db(&mut self, gain_db: f32) {
        let g = sanitize_f32(gain_db, 0.0).clamp(-36.0, 12.0);
        self.low_shelf_active = g.abs() >= 0.05;
        self.low_shelf.set_low_shelf(self.sr, self.low_shelf_freq_hz, g);
    }

    fn set_high_cut_hz(&mut self, high_cut_hz: f32) {
        self.damp = Self::compute_damp(self.sr, high_cut_hz, self.hf_ref_hz, self.hf_decay_pct);
        self.high_cut_alpha = Self::compute_high_cut_alpha(self.sr, high_cut_hz);
    }

    fn set_wet_db(&mut self, wet_db: f32) {
        self.wet = db_to_lin(sanitize_f32(wet_db, -6.0).clamp(-80.0, 20.0));
    }

    fn max_tail_window_samples(&self) -> usize {
        let max_comb = self.combs.iter().map(Vec::len).max().unwrap_or(0);
        let ap_sum: usize = self.allpasses.iter().map(Vec::len).sum();
        self.pre_delay_buf
            .len()
            .saturating_add(max_comb)
            .saturating_add(ap_sum)
    }

    fn ringout_samples(&self, sr: f32) -> usize {
        let w = f64::from(self.wet.max(0.0));
        if w <= 1e-6 {
            return 0;
        }
        let max_rev = (f64::from(normalize_sample_rate(sr)) * 30.0).ceil() as usize;
        let mut span = if self.early_gain > 1e-6 {
            self.early_tap_offset
        } else {
            0
        };
        let late_w = w * f64::from(self.late_gain.max(0.0));
        if late_w > 1e-6 {
            let ratio = 1e-6 / late_w;
            let ap_tail: usize = if self.ap_gain > 1e-4 {
                self.allpasses
                    .iter()
                    .map(|a| a.len().saturating_mul(4))
                    .sum()
            } else {
                0
            };
            for i in 0..8 {
                let fb = f64::from(self.fb[i].clamp(0.0, 0.985));
                let cycles = if fb <= 1e-6 || ratio >= 1.0 {
                    1usize
                } else {
                    1usize
                        .saturating_add((ratio.ln() / fb.ln()).ceil().max(0.0) as usize)
                        .min(1000)
                };
                let comb_span = self
                    .late_tap_offset
                    .saturating_add(self.combs[i].len().saturating_mul(cycles))
                    .saturating_add(ap_tail);
                span = span.max(comb_span);
            }
        }
        span.min(max_rev)
    }

    fn reset(&mut self) {
        self.pre_delay_buf.fill(0.0);
        self.pre_delay_pos = 0;
        for c in &mut self.combs {
            c.fill(0.0);
        }
        self.comb_pos = [0; 8];
        self.lp = [0.0; 8];
        for a in &mut self.allpasses {
            a.fill(0.0);
        }
        self.ap_pos = [0; 4];
        self.high_cut_state = 0.0;
        self.low_shelf.reset();
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        let x = if x.is_finite() { x } else { 0.0 };
        let plen = self.pre_delay_buf.len();
        let w = self.pre_delay_pos;
        self.pre_delay_buf[w] = x;
        let early_idx = (w + plen - self.early_tap_offset) % plen;
        let late_idx = (w + plen - self.late_tap_offset) % plen;
        let early_sig = self.pre_delay_buf[early_idx];
        let late_in = self.pre_delay_buf[late_idx];
        self.pre_delay_pos = if w + 1 >= plen { 0 } else { w + 1 };

        // 8 parallel damped Schroeder combs.
        let mut comb_sum = 0.0f32;
        for i in 0..8 {
            let p = self.comb_pos[i];
            let raw = self.combs[i][p];
            let y = if raw.is_finite() { raw } else { 0.0 };
            let lp_next = y * (1.0 - self.damp) + self.lp[i] * self.damp;
            self.lp[i] = if lp_next.is_finite() && lp_next.abs() >= 1e-25 {
                lp_next
            } else {
                0.0
            };
            let next_buf = late_in + self.lp[i] * self.fb[i];
            self.combs[i][p] = if next_buf.is_finite() { next_buf } else { 0.0 };
            self.comb_pos[i] = if p + 1 >= self.combs[i].len() {
                0
            } else {
                p + 1
            };
            comb_sum += y;
        }

        // 4 series unitary Schroeder allpass diffusers (energy-preserving: `|H(w)| == 1.0`).
        // RMS-normalized 8-comb sum (`0.22` matches 4-comb `0.25` energy while keeping taps clear).
        let mut late_sig = comb_sum * 0.22;
        if self.ap_gain > 1e-4 {
            let g = self.ap_gain;
            for i in 0..4 {
                let p = self.ap_pos[i];
                let raw = self.allpasses[i][p];
                let delayed = if raw.is_finite() { raw } else { 0.0 };
                let out = delayed - g * late_sig;
                let next_buf = late_sig + g * delayed;
                self.allpasses[i][p] = if next_buf.is_finite() && next_buf.abs() >= 1e-25 {
                    next_buf
                } else {
                    0.0
                };
                self.ap_pos[i] = if p + 1 >= self.allpasses[i].len() {
                    0
                } else {
                    p + 1
                };
                late_sig = out;
            }
        }

        let mut wet_sig = early_sig * self.early_gain + late_sig * self.late_gain;
        if self.high_cut_alpha < 0.999 {
            let next = self.high_cut_state + (wet_sig - self.high_cut_state) * self.high_cut_alpha;
            self.high_cut_state = if next.is_finite() && next.abs() >= 1e-25 {
                next
            } else {
                0.0
            };
            wet_sig = self.high_cut_state;
        }
        if self.low_shelf_active {
            wet_sig = self.low_shelf.process(wet_sig);
        }
        let out = x * self.dry + wet_sig * self.wet;
        if out.is_finite() { out } else { 0.0 }
    }
}

/// Exact `fmod.dll!0x180072352..0x1800723bb`, `0x180074140..0x180074618` (`A3b-O1-4`):
/// 4th-order (`24 dB/oct`) cascaded 2-biquad Butterworth lowpass with `1/Q` poles
/// `[0x3f43ef17] = 0.76536685` and `[0x3fec835e] = 1.847759`, scaled by `resonance >= 1.0`.
const FMOD_LP24_D0: f32 = f32::from_bits(0x3f43_ef17);
const FMOD_LP24_D1: f32 = f32::from_bits(0x3fec_835e);

#[inline]
fn fmod_lowpass24_pair(sr: f32, hz: f32, resonance: f32) -> [Biquad; 2] {
    let res = resonance.clamp(1.0, 10.0);
    [
        Biquad::lowpass_fmod24(sr, hz, res / FMOD_LP24_D0),
        Biquad::lowpass_fmod24(sr, hz, res / FMOD_LP24_D1),
    ]
}

#[inline]
fn set_fmod_lowpass24_pair(bqs: &mut [Biquad; 2], sr: f32, hz: f32, resonance: f32) {
    let res = resonance.clamp(1.0, 10.0);
    bqs[0].set_lowpass_fmod24(sr, hz, res / FMOD_LP24_D0);
    bqs[1].set_lowpass_fmod24(sr, hz, res / FMOD_LP24_D1);
}

/// Exact `fmod.dll!0x180066b85..0x180066ba9` distortion waveshaper coefficient `k`.
#[inline]
fn fmod_distortion_k(level: f32) -> f32 {
    const FMOD_DIST_MAX_K: f32 = f32::from_bits(0x469c_355d); // 19994.681640625
    let lv = sanitize_f32(level, 0.0).clamp(0.0, 1.0);
    if lv < 1.0 {
        ((2.0 * lv) / (1.0 - lv)).min(FMOD_DIST_MAX_K)
    } else {
        FMOD_DIST_MAX_K
    }
}

/// Exact `fmod.dll!0x180076260..0x1800762fa` piecewise 1-pole RC alpha for `LowpassSimple` (`A3b-O2-3`):
/// `1.0` at `>= 22 kHz`, `dt / (1/(2*pi*fc) + dt)` for `fc <= sr/pi`, and linear ramp
/// `(1/3)*(fc - sr/pi)/(22000 - sr/pi) + 2/3` in `(sr/pi, 22000)`.
#[inline]
fn fmod_lowpass_simple_alpha(cutoff_hz: f32, sr: f32) -> f32 {
    let sr64 = f64::from(normalize_sample_rate(sr));
    let hz = f64::from(sanitize_f32(cutoff_hz, 5000.0).clamp(10.0, 22_000.0));
    if hz >= 22_000.0 {
        return 1.0;
    }
    let split = sr64 / std::f64::consts::PI;
    if hz <= split {
        let dt = 1.0 / sr64;
        let rc = 1.0 / (TAU * hz);
        (dt / (rc + dt)).clamp(1e-6, 1.0) as f32
    } else {
        let denom = (22_000.0 - split).max(1e-6);
        ((1.0 / 3.0) * (hz - split) / denom + (2.0 / 3.0)).clamp(1e-6, 1.0) as f32
    }
}

/// Exact `fmod.dll!0x180056573..0x1800565f2` compressor 2-pole envelope coefficient (`A3b-O2-5`):
/// `1 - exp(-3.11127 / (ms * 0.001 * sr))` (`[0x18016b47c] = 0xc047_1f0c`).
#[inline]
fn fmod_compressor_coef(ms: f32, sr64: f64) -> f64 {
    const FMOD_COMP_K: f64 = -3.111_269_950_866_699; // f32::from_bits(0xc047_1f0c)
    let denom = (f64::from(ms) * 0.001 * sr64).max(1e-9);
    let a = -(FMOD_COMP_K / denom).exp_m1();
    if a.is_finite() { a.clamp(0.0, 1.0) } else { 1.0 }
}

/// Exact `fmod.dll!0x180071b48..0x180071b7c` peak-envelope decay `rc / (rc + dt)` (`A3b-O2-8`).
#[inline]
fn fmod_limiter_decay(release_ms: f32, sr64: f64) -> f64 {
    let rc = f64::from(sanitize_f32(release_ms, 10.0).clamp(0.0, 1000.0)) * 0.001;
    if rc > 0.0 {
        let dt = 1.0 / sr64;
        (rc / (rc + dt)).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Upper bound on an automated `Echo` delay in ms from static `base_ms` + `pid == 1000` curve points.
fn echo_max_delay_ms(base_ms: f32, curves: &[(u32, FmodBoundCurve)]) -> f32 {
    let mut hi = sanitize_f32(base_ms, 500.0).clamp(1.0, 5000.0);
    for (pid, c) in curves {
        if *pid == 1000 {
            if let Some(m) = &c.map {
                for pt in &m.points {
                    let y = sanitize_f32(pt.1, hi).clamp(1.0, 5000.0);
                    hi = hi.max(y);
                }
            } else {
                for pt in &c.curve.points {
                    let y = sanitize_f32(pt.y, hi).clamp(1.0, 5000.0);
                    hi = hi.max(y);
                }
            }
        }
    }
    hi
}

#[derive(Debug, Clone)]
enum DspStage {
    Biquad(Biquad),
    /// Exact FMOD `BEFB 3` 4th-order (`24 dB/oct`) cascaded 2-biquad lowpass (`A3b-O1-4`).
    Lowpass24([Biquad; 2]),
    /// Exact `fmod.dll!0x180075902..0x1800762fa` 2-stage cascaded 1-pole RC lowpass (`-12 dB/oct`, `A3b-O2-3`).
    OnePoleLp {
        alpha: f32,
        s1: f32,
        s2: f32,
    },
    OnePoleHp {
        alpha: f32,
        prev_x: f32,
        state: f32,
    },
    ThreeEq(Box<ThreeEqCrossover>),
    Gain(f32),
    /// Exact `fmod.dll!0x180066b50..0x180066c30` (`A3b-O1-5`): 100% wet waveshaper
    /// `y = x * (k + 1) / (1 + k * |x|)` where `k = 2*level / (1 - level)` (clamped to `19994.682`).
    Distortion {
        k: f32,
    },
    /// Exact `fmod.dll!0x1800564a3..0x180056e6f` 2-pole squared-energy compressor (`A3b-O2-5`).
    Compressor {
        thresh_sq: f64,
        gain_exp: f64,
        att_a: f64,
        rel_a: f64,
        makeup: f32,
        env1: f64,
        env2: f64,
    },
    /// Exact `fmod.dll!0x180071b40..0x1800722d0` peak-envelope decay limiter (`A3b-O2-8`).
    Limiter {
        ceiling: f64,
        max_gain: f64,
        decay: f64,
        env: f64,
    },
    /// Exact `fmod.dll!0x180067dc0..0x180068214` fractional-delay slewed echo (`A3b-O2-10`).
    Echo {
        buf: Vec<f32>,
        write_pos: usize,
        cur_delay: f64,
        target_delay: f64,
        delay_step: f64,
        feedback: f32,
        dry: f32,
        wet: f32,
    },
    Reverb(Box<SimpleReverb>),
    Convolution(Box<MonoPartitionedConvolver>),
}

impl DspStage {
    /// True iff this DSP stage retains any internal state across samples (filters, delays, reverb,
    /// OR dynamics release envelopes `Compressor`/`Limiter`) that must drain/release while idle.
    #[inline]
    fn has_state(&self) -> bool {
        !matches!(self, Self::Gain(_) | Self::Distortion { .. })
    }

    /// True iff this DSP stage has filter/delay memory that can emit a nonzero ringout tail after
    /// its input reaches `0.0`. Purely stateless/zero-input-zero-output stages (`Gain`,
    /// `Distortion`, `Compressor`, `Limiter`) return `false`.
    #[inline]
    fn has_ringout_tail(&self) -> bool {
        matches!(
            self,
            Self::Biquad(_)
                | Self::Lowpass24(_)
                | Self::OnePoleLp { .. }
                | Self::OnePoleHp { .. }
                | Self::ThreeEq(_)
                | Self::Echo { .. }
                | Self::Reverb(_)
                | Self::Convolution(_)
        )
    }

    /// Conservative analytical ringout duration in samples (to `-120 dB`) after input stops,
    /// derived strictly from authored DSP parameters (zero dependence on runtime audio mix).
    fn ringout_samples(&self, sr: f32) -> usize {
        let sr = normalize_sample_rate(sr);
        match self {
            Self::Gain(_)
            | Self::Distortion { .. }
            | Self::Compressor { .. }
            | Self::Limiter { .. } => 0,
            Self::Biquad(bq) => bq.ringout_samples(sr),
            Self::Lowpass24(bqs) => bqs[0]
                .ringout_samples(sr)
                .saturating_add(bqs[1].ringout_samples(sr)),
            Self::OnePoleLp { alpha, .. } => {
                let r = (1.0 - f64::from(*alpha)).clamp(0.0, 1.0);
                if r <= 1e-6 {
                    0
                } else {
                    let cap = (f64::from(sr) * 0.5).ceil() as usize;
                    let ln_r = r.ln();
                    if ln_r < -1e-9 {
                        // Two cascaded 1-pole stages settle roughly 2x slower than one pole.
                        (((-13.815_510_557_964_274 / ln_r).ceil() as usize)
                            .saturating_mul(2))
                            .clamp(1, cap)
                    } else {
                        cap
                    }
                }
            }
            Self::OnePoleHp { alpha, .. } => {
                let r = f64::from(*alpha).clamp(0.0, 1.0);
                if r <= 1e-6 {
                    0
                } else {
                    let cap = (f64::from(sr) * 0.25).ceil() as usize;
                    let ln_r = r.ln();
                    if ln_r < -1e-9 {
                        ((-13.815_510_557_964_274 / ln_r).ceil() as usize).clamp(1, cap)
                    } else {
                        cap
                    }
                }
            }
            Self::ThreeEq(eq) => eq.ringout_samples(sr),
            Self::Echo {
                buf,
                cur_delay,
                feedback,
                wet,
                ..
            } => {
                let w = f64::from((*wet).max(0.0));
                if w <= 1e-6 || buf.is_empty() {
                    0
                } else {
                    let delay_len = (cur_delay.ceil() as usize).clamp(1, buf.len());
                    let fb = f64::from((*feedback).clamp(0.0, 0.995));
                    if fb <= 1e-6 {
                        delay_len
                    } else {
                        let ratio = 1e-6 / w;
                        let extra = if ratio < 1.0 {
                            (ratio.ln() / fb.ln()).ceil().max(0.0) as usize
                        } else {
                            0
                        };
                        let taps = 1usize.saturating_add(extra).min(200);
                        let max_echo = (f64::from(sr) * 30.0).ceil() as usize;
                        delay_len.saturating_mul(taps).min(max_echo)
                    }
                }
            }
            Self::Reverb(rev) => rev.ringout_samples(sr),
            Self::Convolution(conv) => conv.ringout_samples(),
        }
    }
}

#[derive(Clone, Copy)]
enum ActivityMode {
    AllOutput,
    RingoutOnly,
    StatefulDrain,
}

#[inline]
fn eval_bound_curve_fast(c: &FmodBoundCurve, eval_param: &impl Fn(&str) -> f32) -> f32 {
    let pv = eval_param(&c.param_name);
    let raw = if c.curve.is_sorted_x() {
        c.curve.eval_sorted(pv)
    } else {
        c.curve.eval(pv)
    };
    match &c.map {
        Some(m) if m.is_sorted_x() => m.eval_sorted(raw),
        Some(m) => m.eval(raw),
        None => raw,
    }
}

#[inline]
fn eval_pid_min(
    curves: &[(u32, FmodBoundCurve)],
    pid: u32,
    base: f32,
    eval_param: &impl Fn(&str) -> f32,
) -> f32 {
    let mut best: Option<f32> = None;
    for (p, c) in curves {
        if *p == pid {
            let v = sanitize_f32(eval_bound_curve_fast(c, eval_param), base);
            best = Some(best.map_or(v, |prev| prev.min(v)));
        }
    }
    best.unwrap_or(base)
}

#[inline]
fn eval_pid_max(
    curves: &[(u32, FmodBoundCurve)],
    pid: u32,
    base: f32,
    eval_param: &impl Fn(&str) -> f32,
) -> f32 {
    let mut best: Option<f32> = None;
    for (p, c) in curves {
        if *p == pid {
            let v = sanitize_f32(eval_bound_curve_fast(c, eval_param), base);
            best = Some(best.map_or(v, |prev| prev.max(v)));
        }
    }
    best.unwrap_or(base)
}

#[inline]
fn eval_pid_db(
    curves: &[(u32, FmodBoundCurve)],
    pid: u32,
    base_db: f32,
    eval_param: &impl Fn(&str) -> f32,
) -> f32 {
    let mut found = false;
    let mut sum = 0.0f32;
    for (p, c) in curves {
        if *p == pid {
            found = true;
            let db = sanitize_f32(eval_bound_curve_fast(c, eval_param), -80.0);
            if db <= -79.5 {
                return -80.0;
            }
            sum += db;
        }
    }
    if found { sum } else { base_db }
}

#[inline]
fn eval_pid_last(
    curves: &[(u32, FmodBoundCurve)],
    pid: u32,
    base: f32,
    eval_param: &impl Fn(&str) -> f32,
) -> f32 {
    let mut out = base;
    for (p, c) in curves {
        if *p == pid {
            out = sanitize_f32(eval_bound_curve_fast(c, eval_param), out);
        }
    }
    out
}

#[derive(Debug, Clone)]
enum StageAutomKind {
    Lowpass {
        base_hz: f32,
        base_res: f32,
        last_hz: f32,
        last_res: f32,
    },
    Highpass {
        base_hz: f32,
        base_res: f32,
        last_hz: f32,
        last_res: f32,
    },
    LowpassSimple {
        base_hz: f32,
        last_hz: f32,
    },
    HighpassSimple {
        base_hz: f32,
        last_hz: f32,
    },
    ThreeEq {
        base_lo_db: f32,
        base_mid_db: f32,
        base_hi_db: f32,
        base_lo_hz: f32,
        base_hi_hz: f32,
        last_vals: [f32; 5],
    },
    ParamEq {
        base_hz: f32,
        base_bw: f32,
        base_db: f32,
        last_vals: [f32; 3],
    },
    Fader {
        base_db: f32,
        last_db: f32,
    },
    SfxReverb {
        base_ls_db: f32,
        base_hc_hz: f32,
        base_wet_db: f32,
        last_ls_db: f32,
        last_hc_hz: f32,
        last_wet_db: f32,
    },
    Distortion {
        base_level: f32,
        last_level: f32,
    },
    Compressor {
        base_vals: [f32; 5],
        last_vals: [f32; 5],
    },
    Limiter {
        base_vals: [f32; 3],
        last_vals: [f32; 3],
    },
    Echo {
        base_vals: [f32; 4],
        last_vals: [f32; 4],
    },
    ChannelMix {
        output_grouping: i32,
        output_ch: [i32; 2],
        base_gain_db: [f32; 8],
        last_gain_db: [f32; 8],
    },
    Pan {
        base: Box<PanBaseParams>,
        active_3d_pan: bool,
    },
}

#[derive(Debug, Clone)]
struct CompiledStageAutomation {
    stage_idx: usize,
    kind: StageAutomKind,
    curves: Vec<(u32, FmodBoundCurve)>,
}

/// Per-event/per-bus real-time DSP effect chain compiled from parsed FMOD Studio `LIST[BEFX]` descriptors.
///
/// Provenance: ngpfmod_daemon_x64:0x1400085a0
#[derive(Debug, Clone, Default)]
pub struct BusDspChain {
    defs: Vec<FmodBusEffect>,
    built_sr: f32,
    reverb_stereo_spread_44k: usize,
    stages: Vec<DspStage>,
    automations: Vec<CompiledStageAutomation>,
}

impl BusDspChain {
    #[must_use]
    pub fn from_effects(effects: &[FmodBusEffect]) -> Self {
        Self::from_effects_for_sr(effects, 48_000.0)
    }

    #[must_use]
    pub fn from_effects_for_sr(effects: &[FmodBusEffect], sample_rate: f32) -> Self {
        Self::from_effects_for_sr_with_spread(effects, sample_rate, 0)
    }

    fn from_effects_for_sr_with_spread(
        effects: &[FmodBusEffect],
        sample_rate: f32,
        reverb_stereo_spread_44k: usize,
    ) -> Self {
        let mut chain = Self {
            defs: effects.to_vec(),
            built_sr: 0.0,
            reverb_stereo_spread_44k,
            stages: Vec::new(),
            automations: Vec::new(),
        };
        if !effects.is_empty() {
            chain.prepare(sample_rate);
        }
        chain
    }

    /// Pre-allocates and builds all DSP delay lines and filter coefficients for `sample_rate`
    /// off the real-time audio thread.
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        if !self.defs.is_empty() && (self.built_sr - sr).abs() > 0.5 {
            self.rebuild_for_sr(sr);
        } else if self.defs.is_empty() {
            self.built_sr = sr;
        }
    }

    /// Clears all filter/envelope/delay states and restores all automated DSP parameters +
    /// dirty-check caches back to authored baseline without reallocating memory (RT-safe, `A3b-O5-4`).
    pub fn reset(&mut self) {
        let sr = normalize_sample_rate(self.built_sr);
        let sr64 = f64::from(sr);
        for stage in &mut self.stages {
            match stage {
                DspStage::Biquad(bq) => bq.reset(),
                DspStage::Lowpass24(bqs) => {
                    bqs[0].reset();
                    bqs[1].reset();
                }
                DspStage::OnePoleLp { s1, s2, .. } => {
                    *s1 = 0.0;
                    *s2 = 0.0;
                }
                DspStage::OnePoleHp { prev_x, state, .. } => {
                    *prev_x = 0.0;
                    *state = 0.0;
                }
                DspStage::ThreeEq(eq) => eq.reset(),
                DspStage::Gain(_) | DspStage::Distortion { .. } => {}
                DspStage::Compressor { env1, env2, .. } => {
                    *env1 = 0.0;
                    *env2 = 0.0;
                }
                DspStage::Limiter { env, .. } => *env = 1.0,
                DspStage::Echo {
                    buf,
                    write_pos,
                    cur_delay,
                    target_delay,
                    delay_step,
                    ..
                } => {
                    buf.fill(0.0);
                    *write_pos = 0;
                    *cur_delay = *target_delay;
                    *delay_step = 0.0;
                }
                DspStage::Reverb(rev) => rev.reset(),
                DspStage::Convolution(conv) => conv.reset(),
            }
        }
        // `A3b-O5-4`: Restore EVERY automated stage parameter and its `last_*` cache to authored
        // baseline so restart/seek/car reload never inherits stale gains, cutoffs, or Echo slew!
        for autom in &mut self.automations {
            let Some(stage) = self.stages.get_mut(autom.stage_idx) else {
                continue;
            };
            match (&mut autom.kind, stage) {
                (
                    StageAutomKind::Lowpass {
                        base_hz,
                        base_res,
                        last_hz,
                        last_res,
                    },
                    DspStage::Lowpass24(bqs),
                ) => {
                    *last_hz = *base_hz;
                    *last_res = *base_res;
                    if *base_hz < (0.5 * sr - 10.0) {
                        set_fmod_lowpass24_pair(bqs, sr, *base_hz, *base_res);
                    } else {
                        bqs[0] = Biquad::identity();
                        bqs[1] = Biquad::identity();
                    }
                    bqs[0].reset();
                    bqs[1].reset();
                }
                (
                    StageAutomKind::Highpass {
                        base_hz,
                        base_res,
                        last_hz,
                        last_res,
                    },
                    DspStage::Biquad(bq),
                ) => {
                    *last_hz = *base_hz;
                    *last_res = *base_res;
                    bq.set_highpass_fmod(sr, *base_hz, *base_res);
                    bq.reset();
                }
                (
                    StageAutomKind::LowpassSimple { base_hz, last_hz },
                    DspStage::OnePoleLp { alpha, .. },
                ) => {
                    *last_hz = *base_hz;
                    *alpha = fmod_lowpass_simple_alpha(*base_hz, sr);
                }
                (
                    StageAutomKind::HighpassSimple { base_hz, last_hz },
                    DspStage::OnePoleHp { alpha, .. },
                ) => {
                    *last_hz = *base_hz;
                    *alpha = fmod_highpass_simple_alpha(*base_hz, sr);
                }
                (
                    StageAutomKind::ThreeEq {
                        base_lo_db,
                        base_mid_db,
                        base_hi_db,
                        base_lo_hz,
                        base_hi_hz,
                        last_vals,
                    },
                    DspStage::ThreeEq(eq),
                ) => {
                    *last_vals = [*base_lo_db, *base_mid_db, *base_hi_db, *base_lo_hz, *base_hi_hz];
                    eq.update_params(*base_lo_db, *base_mid_db, *base_hi_db, *base_lo_hz, *base_hi_hz);
                    eq.reset();
                }
                (
                    StageAutomKind::ParamEq {
                        base_hz,
                        base_bw,
                        base_db,
                        last_vals,
                    },
                    DspStage::Biquad(bq),
                ) => {
                    *last_vals = [*base_hz, *base_bw, *base_db];
                    if base_db.abs() > 0.05 {
                        bq.set_peaking_eq(sr, *base_hz, *base_bw, *base_db);
                    } else {
                        *bq = Biquad::identity();
                    }
                    bq.reset();
                }
                (StageAutomKind::Fader { base_db, last_db }, DspStage::Gain(g)) => {
                    *last_db = *base_db;
                    *g = if *base_db <= -79.5 {
                        0.0
                    } else {
                        db_to_lin(*base_db)
                    };
                }
                (
                    StageAutomKind::SfxReverb {
                        base_ls_db,
                        base_hc_hz,
                        base_wet_db,
                        last_ls_db,
                        last_hc_hz,
                        last_wet_db,
                    },
                    DspStage::Reverb(rev),
                ) => {
                    *last_ls_db = *base_ls_db;
                    *last_hc_hz = *base_hc_hz;
                    *last_wet_db = *base_wet_db;
                    rev.set_low_shelf_gain_db(*base_ls_db);
                    rev.set_high_cut_hz(*base_hc_hz);
                    rev.set_wet_db(*base_wet_db);
                    rev.reset();
                }
                (
                    StageAutomKind::Distortion {
                        base_level,
                        last_level,
                    },
                    DspStage::Distortion { k },
                ) => {
                    *last_level = *base_level;
                    *k = fmod_distortion_k(*base_level);
                }
                (
                    StageAutomKind::Compressor {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Compressor {
                        thresh_sq,
                        gain_exp,
                        att_a,
                        rel_a,
                        makeup,
                        ..
                    },
                ) => {
                    *last_vals = *base_vals;
                    *thresh_sq = 10.0f64.powf(f64::from(base_vals[0]) * 0.1).max(1e-12);
                    *gain_exp = 0.5 / f64::from(base_vals[1]) - 0.5;
                    *att_a = fmod_compressor_coef(base_vals[2], sr64);
                    *rel_a = fmod_compressor_coef(base_vals[3], sr64);
                    *makeup = db_to_lin(base_vals[4]);
                }
                (
                    StageAutomKind::Limiter {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Limiter {
                        ceiling,
                        max_gain,
                        decay,
                        ..
                    },
                ) => {
                    *last_vals = *base_vals;
                    *decay = fmod_limiter_decay(base_vals[0], sr64);
                    *ceiling = f64::from(db_to_lin(base_vals[1]).max(1e-4));
                    *max_gain = f64::from(db_to_lin(base_vals[2]));
                }
                (
                    StageAutomKind::Echo {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Echo {
                        buf,
                        cur_delay,
                        target_delay,
                        delay_step,
                        feedback,
                        dry,
                        wet,
                        ..
                    },
                ) => {
                    *last_vals = *base_vals;
                    let max_d = (buf.len().saturating_sub(1)).max(1) as f64;
                    let base_delay = (f64::from(base_vals[0]) * 0.001 * sr64).clamp(1.0, max_d);
                    *cur_delay = base_delay;
                    *target_delay = base_delay;
                    *delay_step = 0.0;
                    *feedback = (base_vals[1] * 0.01).clamp(0.0, 1.0);
                    *dry = db_to_lin(base_vals[2]);
                    *wet = db_to_lin(base_vals[3]);
                }
                (
                    StageAutomKind::ChannelMix {
                        output_grouping,
                        output_ch,
                        base_gain_db,
                        last_gain_db,
                    },
                    DspStage::Gain(g),
                ) => {
                    *last_gain_db = *base_gain_db;
                    let m = build_channel_mix_stereo_matrix(
                        *output_grouping,
                        base_gain_db,
                        *output_ch,
                    );
                    *g = 0.5 * (m[0][0] + m[0][1] + m[1][0] + m[1][1]);
                }
                (StageAutomKind::Pan { base, active_3d_pan }, DspStage::Gain(g)) => {
                    *active_3d_pan = base.mode == 2 && base.pan_blend > 0.0;
                    *g = base.eval_mono_gain(0.0, 0.0);
                }
                _ => {}
            }
        }
    }

    /// Updates live automated DSP parameters (`Lowpass`, `Highpass`, `LowpassSimple`,
    /// `HighpassSimple`, `ThreeEq`, `ParamEq`, `Fader`, `SfxReverb`, and `ConvolutionReverb`)
    /// off the per-sample inner loop at control-block rate (zero RT heap allocations).
    pub fn update_params(&mut self, eval_param: &impl Fn(&str) -> f32) {
        let sr = normalize_sample_rate(self.built_sr);
        let sr64 = f64::from(sr);
        for autom in &mut self.automations {
            let Some(stage) = self.stages.get_mut(autom.stage_idx) else {
                continue;
            };
            match (&mut autom.kind, stage) {
                (
                    StageAutomKind::Lowpass {
                        base_hz,
                        base_res,
                        last_hz,
                        last_res,
                    },
                    DspStage::Lowpass24(bqs),
                ) => {
                    let hz = eval_pid_min(&autom.curves, 1000, *base_hz, eval_param)
                        .clamp(10.0, 22_000.0);
                    let res = eval_pid_last(&autom.curves, 1001, *base_res, eval_param)
                        .clamp(1.0, 10.0);
                    if (hz - *last_hz).abs() > 0.25 || (res - *last_res).abs() > 1e-3 {
                        *last_hz = hz;
                        *last_res = res;
                        set_fmod_lowpass24_pair(bqs, sr, hz, res);
                    }
                }
                (
                    StageAutomKind::Highpass {
                        base_hz,
                        base_res,
                        last_hz,
                        last_res,
                    },
                    DspStage::Biquad(bq),
                ) => {
                    let hz = eval_pid_max(&autom.curves, 1000, *base_hz, eval_param)
                        .clamp(10.0, 22_000.0);
                    let res = eval_pid_last(&autom.curves, 1001, *base_res, eval_param)
                        .clamp(0.5, 10.0);
                    if (hz - *last_hz).abs() > 0.25 || (res - *last_res).abs() > 1e-3 {
                        *last_hz = hz;
                        *last_res = res;
                        bq.set_highpass_fmod(sr, hz, res);
                    }
                }
                (
                    StageAutomKind::LowpassSimple { base_hz, last_hz },
                    DspStage::OnePoleLp { alpha, .. },
                ) => {
                    let hz = eval_pid_min(&autom.curves, 1000, *base_hz, eval_param)
                        .clamp(10.0, 22_000.0);
                    if (hz - *last_hz).abs() > 0.25 {
                        *last_hz = hz;
                        *alpha = fmod_lowpass_simple_alpha(hz, sr);
                    }
                }
                (
                    StageAutomKind::HighpassSimple { base_hz, last_hz },
                    DspStage::OnePoleHp { alpha, .. },
                ) => {
                    let hz = eval_pid_max(&autom.curves, 1000, *base_hz, eval_param)
                        .clamp(10.0, 22_000.0);
                    if (hz - *last_hz).abs() > 0.25 {
                        *last_hz = hz;
                        *alpha = fmod_highpass_simple_alpha(hz, sr);
                    }
                }
                (
                    StageAutomKind::ThreeEq {
                        base_lo_db,
                        base_mid_db,
                        base_hi_db,
                        base_lo_hz,
                        base_hi_hz,
                        last_vals,
                    },
                    DspStage::ThreeEq(eq),
                ) => {
                    let lo = eval_pid_db(&autom.curves, 1000, *base_lo_db, eval_param)
                        .clamp(-80.0, 10.0);
                    let mid = eval_pid_db(&autom.curves, 1001, *base_mid_db, eval_param)
                        .clamp(-80.0, 10.0);
                    let hi = eval_pid_db(&autom.curves, 1002, *base_hi_db, eval_param)
                        .clamp(-80.0, 10.0);
                    let max_hz = (sr * 0.49).min(22_000.0);
                    let lo_hz = eval_pid_last(&autom.curves, 1003, *base_lo_hz, eval_param)
                        .clamp(10.0, max_hz);
                    let hi_hz = eval_pid_last(&autom.curves, 1004, *base_hi_hz, eval_param)
                        .clamp(10.0, max_hz);
                    let cur = [lo, mid, hi, lo_hz, hi_hz];
                    if (cur[0] - last_vals[0]).abs() > 0.02
                        || (cur[1] - last_vals[1]).abs() > 0.02
                        || (cur[2] - last_vals[2]).abs() > 0.02
                        || (cur[3] - last_vals[3]).abs() > 0.25
                        || (cur[4] - last_vals[4]).abs() > 0.25
                    {
                        *last_vals = cur;
                        eq.update_params(lo, mid, hi, lo_hz, hi_hz);
                    }
                }
                (
                    StageAutomKind::ParamEq {
                        base_hz,
                        base_bw,
                        base_db,
                        last_vals,
                    },
                    DspStage::Biquad(bq),
                ) => {
                    let hz = eval_pid_last(&autom.curves, 1000, *base_hz, eval_param)
                        .clamp(20.0, 22_000.0);
                    let bw = eval_pid_last(&autom.curves, 1001, *base_bw, eval_param)
                        .clamp(0.2, 5.0);
                    let db = eval_pid_db(&autom.curves, 1002, *base_db, eval_param)
                        .clamp(-30.0, 30.0);
                    let cur = [hz, bw, db];
                    if (cur[0] - last_vals[0]).abs() > 0.25
                        || (cur[1] - last_vals[1]).abs() > 1e-3
                        || (cur[2] - last_vals[2]).abs() > 0.02
                    {
                        *last_vals = cur;
                        bq.set_peaking_eq(sr, hz, bw, db);
                    }
                }
                (StageAutomKind::Fader { base_db, last_db }, DspStage::Gain(g)) => {
                    let db = eval_pid_db(&autom.curves, 1000, *base_db, eval_param)
                        .clamp(-80.0, 12.0);
                    if (db - *last_db).abs() > 0.02 {
                        *last_db = db;
                        *g = db_to_lin(db);
                    }
                }
                (
                    StageAutomKind::SfxReverb {
                        base_ls_db,
                        base_hc_hz,
                        base_wet_db,
                        last_ls_db,
                        last_hc_hz,
                        last_wet_db,
                    },
                    DspStage::Reverb(rev),
                ) => {
                    let ls_db = eval_pid_db(&autom.curves, 1008, *base_ls_db, eval_param)
                        .clamp(-36.0, 12.0);
                    let hc_hz = eval_pid_min(&autom.curves, 1009, *base_hc_hz, eval_param)
                        .clamp(20.0, 20_000.0);
                    let wet_db = eval_pid_db(&autom.curves, 1011, *base_wet_db, eval_param)
                        .clamp(-80.0, 20.0);
                    if (ls_db - *last_ls_db).abs() > 0.02 {
                        *last_ls_db = ls_db;
                        rev.set_low_shelf_gain_db(ls_db);
                    }
                    if (hc_hz - *last_hc_hz).abs() > 0.5 {
                        *last_hc_hz = hc_hz;
                        rev.set_high_cut_hz(hc_hz);
                    }
                    if (wet_db - *last_wet_db).abs() > 0.02 {
                        *last_wet_db = wet_db;
                        rev.set_wet_db(wet_db);
                    }
                }
                (
                    StageAutomKind::Distortion {
                        base_level,
                        last_level,
                    },
                    DspStage::Distortion { k },
                ) => {
                    let lv = eval_pid_last(&autom.curves, 1000, *base_level, eval_param)
                        .clamp(0.0, 1.0);
                    if (lv - *last_level).abs() > 1e-4 {
                        *last_level = lv;
                        *k = fmod_distortion_k(lv);
                    }
                }
                (
                    StageAutomKind::Compressor {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Compressor {
                        thresh_sq,
                        gain_exp,
                        att_a,
                        rel_a,
                        makeup,
                        ..
                    },
                ) => {
                    let th = eval_pid_db(&autom.curves, 1000, base_vals[0], eval_param)
                        .clamp(-60.0, 0.0);
                    let ra = eval_pid_last(&autom.curves, 1001, base_vals[1], eval_param)
                        .clamp(1.0, 50.0);
                    let at = eval_pid_last(&autom.curves, 1002, base_vals[2], eval_param)
                        .clamp(0.1, 500.0);
                    let rl = eval_pid_last(&autom.curves, 1003, base_vals[3], eval_param)
                        .clamp(10.0, 5000.0);
                    let mk = eval_pid_db(&autom.curves, 1004, base_vals[4], eval_param)
                        .clamp(-30.0, 30.0);
                    let cur = [th, ra, at, rl, mk];
                    if (cur[0] - last_vals[0]).abs() > 0.02
                        || (cur[1] - last_vals[1]).abs() > 1e-3
                        || (cur[2] - last_vals[2]).abs() > 1e-2
                        || (cur[3] - last_vals[3]).abs() > 1e-2
                        || (cur[4] - last_vals[4]).abs() > 0.02
                    {
                        *last_vals = cur;
                        *thresh_sq = 10.0f64.powf(f64::from(th) * 0.1).max(1e-12);
                        *gain_exp = 0.5 / f64::from(ra) - 0.5;
                        *att_a = fmod_compressor_coef(at, sr64);
                        *rel_a = fmod_compressor_coef(rl, sr64);
                        *makeup = db_to_lin(mk);
                    }
                }
                (
                    StageAutomKind::Limiter {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Limiter {
                        ceiling,
                        max_gain,
                        decay,
                        ..
                    },
                ) => {
                    let rl = eval_pid_last(&autom.curves, 1000, base_vals[0], eval_param)
                        .clamp(0.0, 1000.0);
                    let cl = eval_pid_db(&autom.curves, 1001, base_vals[1], eval_param)
                        .clamp(-12.0, 0.0);
                    let mg = eval_pid_db(&autom.curves, 1002, base_vals[2], eval_param)
                        .clamp(0.0, 12.0);
                    let cur = [rl, cl, mg];
                    if (cur[0] - last_vals[0]).abs() > 1e-2
                        || (cur[1] - last_vals[1]).abs() > 0.02
                        || (cur[2] - last_vals[2]).abs() > 0.02
                    {
                        *last_vals = cur;
                        *decay = fmod_limiter_decay(rl, sr64);
                        *ceiling = f64::from(db_to_lin(cl).max(1e-4));
                        *max_gain = f64::from(db_to_lin(mg));
                    }
                }
                (
                    StageAutomKind::Echo {
                        base_vals,
                        last_vals,
                    },
                    DspStage::Echo {
                        buf,
                        cur_delay,
                        target_delay,
                        delay_step,
                        feedback,
                        dry,
                        wet,
                        ..
                    },
                ) => {
                    let d_ms = eval_pid_last(&autom.curves, 1000, base_vals[0], eval_param)
                        .clamp(1.0, 5000.0);
                    let fb_pct = eval_pid_last(&autom.curves, 1001, base_vals[1], eval_param)
                        .clamp(0.0, 100.0);
                    let dry_db = eval_pid_db(&autom.curves, 1002, base_vals[2], eval_param)
                        .clamp(-80.0, 10.0);
                    let wet_db = eval_pid_db(&autom.curves, 1003, base_vals[3], eval_param)
                        .clamp(-80.0, 10.0);
                    let cur = [d_ms, fb_pct, dry_db, wet_db];
                    if (cur[0] - last_vals[0]).abs() > 1e-3 {
                        let max_d = (buf.len().saturating_sub(1)).max(1) as f64;
                        let new_target = (f64::from(d_ms) * 0.001 * sr64).clamp(1.0, max_d);
                        *target_delay = new_target;
                        let ramp_samps = (0.02 * sr64).max(64.0);
                        *delay_step = (new_target - *cur_delay) / ramp_samps;
                        last_vals[0] = cur[0];
                    }
                    if (cur[1] - last_vals[1]).abs() > 1e-3 {
                        *feedback = (fb_pct * 0.01).clamp(0.0, 1.0);
                        last_vals[1] = cur[1];
                    }
                    if (cur[2] - last_vals[2]).abs() > 0.02 {
                        *dry = db_to_lin(dry_db);
                        last_vals[2] = cur[2];
                    }
                    if (cur[3] - last_vals[3]).abs() > 0.02 {
                        *wet = db_to_lin(wet_db);
                        last_vals[3] = cur[3];
                    }
                }
                (
                    StageAutomKind::ChannelMix {
                        output_grouping,
                        output_ch,
                        base_gain_db,
                        last_gain_db,
                    },
                    DspStage::Gain(g),
                ) => {
                    let mut changed = false;
                    let mut cur = *base_gain_db;
                    for ch in 0..8 {
                        let v = eval_pid_db(
                            &autom.curves,
                            1001 + ch as u32,
                            base_gain_db[ch],
                            eval_param,
                        )
                        .clamp(-80.0, 10.0);
                        cur[ch] = v;
                        if (v - last_gain_db[ch]).abs() > 0.02 {
                            changed = true;
                        }
                    }
                    if changed {
                        *last_gain_db = cur;
                        let m = build_channel_mix_stereo_matrix(*output_grouping, &cur, *output_ch);
                        *g = 0.5 * (m[0][0] + m[0][1] + m[1][0] + m[1][1]);
                    }
                }
                (StageAutomKind::Pan { base, active_3d_pan }, DspStage::Gain(g)) => {
                    let cur = base.eval_automated(&autom.curves, eval_param);
                    *active_3d_pan = cur.mode == 2 && cur.pan_blend > 0.0;
                    let dist = eval_param("distance");
                    let az = eval_param("azimuth");
                    *g = cur.eval_mono_gain(dist, az);
                }
                _ => {}
            }
        }
        for stage in &mut self.stages {
            if let DspStage::Convolution(conv) = stage {
                conv.update_params(eval_param);
            }
        }
    }

    /// True iff any active DSP stage in this mono chain currently evaluates as a 3D surround
    /// `Pan` (`mode == 2 && pan_blend > 0.0`, `R1-A3b-4`).
    #[must_use]
    pub fn has_active_3d_pan(&self) -> bool {
        self.automations
            .iter()
            .any(|a| matches!(&a.kind, StageAutomKind::Pan { active_3d_pan: true, .. }))
    }

    #[must_use]
    pub fn stage_count(&self) -> usize {
        self.stages.len()
    }

    /// True iff at least one active DSP stage retains state across samples (filters, delays,
    /// reverb, or dynamics `Compressor`/`Limiter`) and needs idle draining/release before sleep.
    #[must_use]
    pub fn has_stateful_stages(&self) -> bool {
        self.stages.iter().any(DspStage::has_state)
    }

    /// True iff at least one active DSP stage can hold a ringout tail after input stops.
    #[must_use]
    pub fn has_tail_stages(&self) -> bool {
        self.stages.iter().any(DspStage::has_ringout_tail)
    }

    /// Conservative series ringout duration in samples across all ringout stages in this chain
    /// (zero for purely stateless or dynamics-only chains).
    #[must_use]
    pub fn ringout_samples(&self) -> usize {
        if self.stages.is_empty() {
            return 0;
        }
        let sr = normalize_sample_rate(self.built_sr);
        let max_chain = (f64::from(sr) * 30.0).ceil() as usize;
        self.stages
            .iter()
            .fold(0usize, |acc, stage| {
                acc.saturating_add(stage.ringout_samples(sr))
            })
            .min(max_chain)
    }

    /// Maximum single-pass delay/comb span in samples across stateful delay/reverb stages
    /// (used to detect silent DSP tail completion without arbitrary fixed-time truncation).
    #[must_use]
    pub fn max_delay_samples(&self) -> usize {
        self.stages
            .iter()
            .map(|stage| match stage {
                DspStage::Echo { buf, .. } => buf.len(),
                DspStage::Reverb(rev) => rev.max_tail_window_samples(),
                DspStage::Convolution(conv) => conv.block_size(),
                _ => 0,
            })
            .sum()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.defs.is_empty()
    }

    fn rebuild_for_sr(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        let sr64 = f64::from(sr);
        self.built_sr = sr;
        self.stages.clear();
        self.automations.clear();

        for eff in &self.defs {
            if eff.bypassed {
                continue;
            }
            let has_autom = !eff.param_curves.is_empty();
            match eff.kind {
                FmodDspEffectKind::Lowpass {
                    cutoff_hz,
                    resonance,
                } => {
                    let hz = sanitize_f32(cutoff_hz, 5000.0);
                    let res = sanitize_f32(resonance, 1.0).clamp(1.0, 10.0);
                    // Exact `fmod.dll!0x18007407e..0x1800740a5` (`REG-A3b-3`, `REG-A3b-3-R2`):
                    // active strictly below `0.5 * sr - 10 Hz`; unconditionally unity-bypassed
                    // at `hz >= 0.5 * sr - 10 Hz` regardless of resonance.
                    let active_static = hz < (0.5 * sr - 10.0);
                    if active_static || has_autom {
                        let bqs = if active_static {
                            fmod_lowpass24_pair(sr, hz, res)
                        } else {
                            [Biquad::identity(), Biquad::identity()]
                        };
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Lowpass24(bqs));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::Lowpass {
                                    base_hz: hz,
                                    base_res: res,
                                    last_hz: hz,
                                    last_res: res,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Highpass {
                    cutoff_hz,
                    resonance,
                } => {
                    let hz = sanitize_f32(cutoff_hz, 5000.0).clamp(10.0, 22_000.0);
                    let res = sanitize_f32(resonance, 1.0).clamp(0.5, 10.0);
                    // Exact `fmod.dll!0x18006de50..0x18006fcef` (`A3b-O2-7`): active down to
                    // `10.0 Hz` with `Q = resonance` directly over `0.5..=10.0`.
                    let bq = Biquad::highpass_fmod(sr, hz, res);
                    let stage_idx = self.stages.len();
                    self.stages.push(DspStage::Biquad(bq));
                    if has_autom {
                        self.automations.push(CompiledStageAutomation {
                            stage_idx,
                            kind: StageAutomKind::Highpass {
                                base_hz: hz,
                                base_res: res,
                                last_hz: hz,
                                last_res: res,
                            },
                            curves: eff.param_curves.clone(),
                        });
                    }
                }
                FmodDspEffectKind::LowpassSimple { cutoff_hz } => {
                    let hz = sanitize_f32(cutoff_hz, 5000.0).clamp(10.0, 22_000.0);
                    // Exact `fmod.dll!0x180076260..0x1800762fa` (`A3b-O2-3`): active strictly below
                    // `22_000.0 Hz`, 2 cascaded 1-pole RC stages (`-12 dB/oct`).
                    let active_static = hz < 22_000.0;
                    if active_static || has_autom {
                        let alpha = fmod_lowpass_simple_alpha(hz, sr);
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::OnePoleLp {
                            alpha,
                            s1: 0.0,
                            s2: 0.0,
                        });
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::LowpassSimple {
                                    base_hz: hz,
                                    last_hz: hz,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::HighpassSimple { cutoff_hz } => {
                    // Exact `fmod.dll!0x1800708f0..0x180070978` (`A3b-O3-3`): active down to `10.0 Hz`,
                    // linear taper across `(sr/pi..22000)`, muted at `>= 22000 Hz`.
                    let hz = sanitize_f32(cutoff_hz, 10.0).clamp(10.0, 22_000.0);
                    let alpha = fmod_highpass_simple_alpha(hz, sr);
                    let stage_idx = self.stages.len();
                    self.stages.push(DspStage::OnePoleHp {
                        alpha,
                        prev_x: 0.0,
                        state: 0.0,
                    });
                    if has_autom {
                        self.automations.push(CompiledStageAutomation {
                            stage_idx,
                            kind: StageAutomKind::HighpassSimple {
                                base_hz: hz,
                                last_hz: hz,
                            },
                            curves: eff.param_curves.clone(),
                        });
                    }
                }
                FmodDspEffectKind::ThreeEq {
                    low_gain_db,
                    mid_gain_db,
                    high_gain_db,
                    low_crossover_hz,
                    high_crossover_hz,
                    slope,
                } => {
                    let lo = sanitize_f32(low_gain_db, 0.0).clamp(-80.0, 10.0);
                    let mid = sanitize_f32(mid_gain_db, 0.0).clamp(-80.0, 10.0);
                    let hi = sanitize_f32(high_gain_db, 0.0).clamp(-80.0, 10.0);
                    let lo_hz = sanitize_f32(low_crossover_hz, 400.0);
                    let hi_hz = sanitize_f32(high_crossover_hz, 4000.0);
                    // Preserve `ThreeEq` whenever any gain is non-flat, automated, OR `hi_hz < lo_hz`
                    // (e.g., `306_maxi_B.bank` `0/0/0 dB @ 400/10 Hz`, `A3b-O3-1`).
                    if lo.abs() > 0.05
                        || mid.abs() > 0.05
                        || hi.abs() > 0.05
                        || hi_hz < lo_hz
                        || has_autom
                    {
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::ThreeEq(Box::new(
                            ThreeEqCrossover::new(sr, lo, mid, hi, lo_hz, hi_hz, slope),
                        )));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::ThreeEq {
                                    base_lo_db: lo,
                                    base_mid_db: mid,
                                    base_hi_db: hi,
                                    base_lo_hz: lo_hz,
                                    base_hi_hz: hi_hz,
                                    last_vals: [lo, mid, hi, lo_hz, hi_hz],
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::ParamEq {
                    center_hz,
                    bandwidth_oct,
                    gain_db,
                } => {
                    let hz = sanitize_f32(center_hz, 8000.0);
                    let bw = sanitize_f32(bandwidth_oct, 1.0);
                    let g = sanitize_f32(gain_db, 0.0);
                    let active_static = g.abs() > 0.05;
                    if active_static || has_autom {
                        let bq = if active_static {
                            Biquad::peaking_eq(sr, hz, bw, g)
                        } else {
                            Biquad::identity()
                        };
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Biquad(bq));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::ParamEq {
                                    base_hz: hz,
                                    base_bw: bw,
                                    base_db: g,
                                    last_vals: [hz, bw, g],
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Fader { gain_db } => {
                    let g = sanitize_f32(gain_db, 0.0).clamp(-80.0, 12.0);
                    if g <= -79.5 || g.abs() > 0.05 || has_autom {
                        let lin = if g <= -79.5 { 0.0 } else { db_to_lin(g) };
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Gain(lin));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::Fader {
                                    base_db: g,
                                    last_db: g,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Distortion { level } => {
                    let lv = sanitize_f32(level, 0.0).clamp(0.0, 1.0);
                    if lv > 1e-4 || has_autom {
                        let k = fmod_distortion_k(lv);
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Distortion { k });
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::Distortion {
                                    base_level: lv,
                                    last_level: lv,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Compressor {
                    threshold_db,
                    ratio,
                    attack_ms,
                    release_ms,
                    gain_makeup_db,
                    ..
                } => {
                    let th = sanitize_f32(threshold_db, 0.0).clamp(-60.0, 0.0);
                    let ra = sanitize_f32(ratio, 2.5).clamp(1.0, 50.0);
                    let at = sanitize_f32(attack_ms, 20.0).clamp(0.1, 500.0);
                    let rl = sanitize_f32(release_ms, 200.0).clamp(10.0, 5000.0);
                    let mk = sanitize_f32(gain_makeup_db, 0.0).clamp(-30.0, 30.0);
                    let thresh_sq = 10.0f64.powf(f64::from(th) * 0.1).max(1e-12);
                    let gain_exp = 0.5 / f64::from(ra) - 0.5;
                    let att_a = fmod_compressor_coef(at, sr64);
                    let rel_a = fmod_compressor_coef(rl, sr64);
                    let makeup = db_to_lin(mk);
                    let stage_idx = self.stages.len();
                    self.stages.push(DspStage::Compressor {
                        thresh_sq,
                        gain_exp,
                        att_a,
                        rel_a,
                        makeup,
                        env1: 0.0,
                        env2: 0.0,
                    });
                    if has_autom {
                        let base_vals = [th, ra, at, rl, mk];
                        self.automations.push(CompiledStageAutomation {
                            stage_idx,
                            kind: StageAutomKind::Compressor {
                                base_vals,
                                last_vals: base_vals,
                            },
                            curves: eff.param_curves.clone(),
                        });
                    }
                }
                FmodDspEffectKind::Limiter {
                    release_ms,
                    ceiling_db,
                    max_gain_db,
                    ..
                } => {
                    let rl = sanitize_f32(release_ms, 10.0).clamp(0.0, 1000.0);
                    let cl = sanitize_f32(ceiling_db, 0.0).clamp(-12.0, 0.0);
                    let mg = sanitize_f32(max_gain_db, 0.0).clamp(0.0, 12.0);
                    let ceiling = f64::from(db_to_lin(cl).max(1e-4));
                    let max_gain = f64::from(db_to_lin(mg));
                    let decay = fmod_limiter_decay(rl, sr64);
                    let stage_idx = self.stages.len();
                    self.stages.push(DspStage::Limiter {
                        ceiling,
                        max_gain,
                        decay,
                        env: 1.0,
                    });
                    if has_autom {
                        let base_vals = [rl, cl, mg];
                        self.automations.push(CompiledStageAutomation {
                            stage_idx,
                            kind: StageAutomKind::Limiter {
                                base_vals,
                                last_vals: base_vals,
                            },
                            curves: eff.param_curves.clone(),
                        });
                    }
                }
                FmodDspEffectKind::Echo {
                    delay_ms,
                    feedback_pct,
                    dry_db,
                    wet_db,
                } => {
                    let d_ms = sanitize_f32(delay_ms, 500.0).clamp(1.0, 5000.0);
                    let fb_pct = sanitize_f32(feedback_pct, 50.0).clamp(0.0, 100.0);
                    let dry_clamped = sanitize_f32(dry_db, 0.0).clamp(-80.0, 10.0);
                    let wet_clamped = sanitize_f32(wet_db, 0.0).clamp(-80.0, 10.0);
                    let wet = db_to_lin(wet_clamped);
                    let dry = db_to_lin(dry_clamped);
                    if wet > 1e-5 || (dry - 1.0).abs() > 1e-4 || has_autom {
                        // Preserve full authored/automated delay up to 5000 ms across 8..384 kHz,
                        // with +2 guard slots for fractional linear interpolation (`A3b-O2-10`).
                        let max_ms = if has_autom {
                            echo_max_delay_ms(d_ms, &eff.param_curves)
                        } else {
                            d_ms
                        };
                        let buf_len =
                            ((f64::from(max_ms) * 0.001 * sr64).ceil() as usize + 2)
                                .clamp(2, 1_920_002);
                        let delay_samps =
                            (f64::from(d_ms) * 0.001 * sr64).clamp(1.0, (buf_len - 1) as f64);
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Echo {
                            buf: vec![0.0; buf_len],
                            write_pos: 0,
                            cur_delay: delay_samps,
                            target_delay: delay_samps,
                            delay_step: 0.0,
                            // Exact `fmod.dll!0x180066fc0..0x18006700d` (`A3b-O1-6`): up to 100% feedback.
                            feedback: (fb_pct * 0.01).clamp(0.0, 1.0),
                            dry,
                            wet,
                        });
                        if has_autom {
                            let base_vals = [d_ms, fb_pct, dry_clamped, wet_clamped];
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::Echo {
                                    base_vals,
                                    last_vals: base_vals,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::SfxReverb {
                    decay_ms,
                    early_delay_ms,
                    late_delay_ms,
                    hf_ref_hz,
                    hf_decay_pct,
                    diffusion_pct,
                    density_pct,
                    low_shelf_freq_hz,
                    low_shelf_gain_db,
                    high_cut_hz,
                    early_late_mix_pct,
                    wet_db,
                    dry_db,
                } => {
                    let wet_clamped = sanitize_f32(wet_db, -6.0).clamp(-80.0, 20.0);
                    let dry_clamped = sanitize_f32(dry_db, 0.0).clamp(-80.0, 20.0);
                    let ls_db = sanitize_f32(low_shelf_gain_db, 0.0).clamp(-36.0, 12.0);
                    // `A3b-O1-6`: match `fmod_studio.rs:3331` `[20.0, 20_000.0]` range.
                    let hc_hz = sanitize_f32(high_cut_hz, 8000.0).clamp(20.0, 20_000.0);
                    if wet_clamped > -79.5 || has_autom {
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Reverb(Box::new(SimpleReverb::new(
                            sr,
                            decay_ms,
                            early_delay_ms,
                            late_delay_ms,
                            hf_ref_hz,
                            hf_decay_pct,
                            diffusion_pct,
                            density_pct,
                            low_shelf_freq_hz,
                            ls_db,
                            hc_hz,
                            early_late_mix_pct,
                            wet_clamped,
                            dry_clamped,
                            self.reverb_stereo_spread_44k,
                        ))));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::SfxReverb {
                                    base_ls_db: ls_db,
                                    base_hc_hz: hc_hz,
                                    base_wet_db: wet_clamped,
                                    last_ls_db: ls_db,
                                    last_hc_hz: hc_hz,
                                    last_wet_db: wet_clamped,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    } else if dry_clamped <= -79.5 {
                        self.stages.push(DspStage::Gain(0.0));
                    } else if dry_clamped.abs() > 0.05 {
                        // Dry-only reverb still honors its authored dry attenuation!
                        self.stages.push(DspStage::Gain(db_to_lin(dry_clamped)));
                    }
                }
                FmodDspEffectKind::ConvolutionReverb {
                    ref ir,
                    wet_db,
                    dry_db,
                    ref wet_db_curves,
                    ..
                } => {
                    let wet_clamped = sanitize_f32(wet_db, 0.0).clamp(-80.0, 10.0);
                    let dry_clamped = sanitize_f32(dry_db, -80.0).clamp(-80.0, 10.0);
                    let wet_possible = wet_clamped > -79.5 || !wet_db_curves.is_empty();
                    if wet_possible
                        && let Some(ir_data) = ir
                        && let Some(conv) = MonoPartitionedConvolver::new(
                            ir_data,
                            sr,
                            wet_clamped,
                            dry_clamped,
                            wet_db_curves,
                        )
                    {
                        self.stages.push(DspStage::Convolution(Box::new(conv)));
                    } else if dry_clamped <= -79.5 {
                        self.stages.push(DspStage::Gain(0.0));
                    } else if dry_clamped.abs() > 0.05 {
                        // Empty DATA IR or dry-only convolution still honors authored dry gain.
                        self.stages.push(DspStage::Gain(db_to_lin(dry_clamped)));
                    }
                }
                FmodDspEffectKind::ChannelMix {
                    output_grouping,
                    gain_db,
                    output_ch,
                } => {
                    // Mono bus fallback: honor `output_grouping`, `output_ch`, and `PRPS` automation (`A3-O1-1`, `A3b-O2-10`).
                    let m = build_channel_mix_stereo_matrix(output_grouping, &gain_db, output_ch);
                    let g = 0.5 * (m[0][0] + m[0][1] + m[1][0] + m[1][1]);
                    if (g - 1.0).abs() > 1e-4 || has_autom {
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Gain(g));
                        if has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::ChannelMix {
                                    output_grouping,
                                    output_ch,
                                    base_gain_db: gain_db,
                                    last_gain_db: gain_db,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Pan {
                    mode,
                    stereo_position,
                    surround_direction,
                    surround_extent,
                    surround_rotation,
                    surround_lfe_level,
                    stereo_surround_mode,
                    stereo_separation,
                    stereo_axis,
                    enabled_speakers,
                    rolloff,
                    min_distance,
                    max_distance,
                    extent_mode,
                    sound_size,
                    min_extent,
                    pan_blend,
                    surround_speaker_mode,
                } => {
                    // Mono bus fallback (`R1-A3b-2`): honor 2D pan matrix, 3D distance rolloff,
                    // `enabled_speakers`, and `PRPS` parameter curves (`0` RT heap allocs).
                    let base = PanBaseParams {
                        mode,
                        stereo_position,
                        surround_direction,
                        surround_extent,
                        surround_rotation,
                        surround_lfe_level,
                        stereo_surround_mode,
                        stereo_separation,
                        stereo_axis,
                        enabled_speakers,
                        rolloff,
                        min_distance,
                        max_distance,
                        extent_mode,
                        sound_size,
                        min_extent,
                        pan_blend: sanitize_f32(pan_blend, 1.0).clamp(0.0, 1.0),
                        surround_speaker_mode,
                    };
                    let uses_3d = base.mode == 2 && base.pan_blend > 0.0;
                    let g = base.eval_mono_gain(0.0, 0.0);
                    if uses_3d || (g - 1.0).abs() > 1e-4 || has_autom {
                        let stage_idx = self.stages.len();
                        self.stages.push(DspStage::Gain(g));
                        if uses_3d || has_autom {
                            self.automations.push(CompiledStageAutomation {
                                stage_idx,
                                kind: StageAutomKind::Pan {
                                    base: Box::new(base),
                                    active_3d_pan: uses_3d,
                                },
                                curves: eff.param_curves.clone(),
                            });
                        }
                    }
                }
                FmodDspEffectKind::Other { .. } => {}
            }
        }
    }

    #[inline]
    pub fn process(&mut self, x_in: f32, sample_rate: f32) -> f32 {
        self.process_with_activity(x_in, sample_rate).0
    }

    /// Processes one sample and also returns the maximum internal stage magnitude observed across
    /// all DSP stages (so discrete tail retirement tracks real pre-fader delay/reverb energy even
    /// if a downstream gain or bus fader is muted).
    #[inline]
    pub fn process_with_activity(&mut self, x_in: f32, sample_rate: f32) -> (f32, f32) {
        self.process_inner(x_in, sample_rate, ActivityMode::AllOutput)
    }

    /// Processes one sample and returns `(output, tail_peak)` where `tail_peak` strictly tracks
    /// stages with filter/delay ringout memory (excluding stateless `Gain`/`Distortion`/dynamics
    /// stages).
    #[inline]
    pub fn process_with_tail_activity(&mut self, x_in: f32, sample_rate: f32) -> (f32, f32) {
        self.process_inner(x_in, sample_rate, ActivityMode::RingoutOnly)
    }

    /// Processes one sample and returns `(output, state_activity)` where `state_activity` tracks
    /// filter/delay ringout output AND dynamics envelope/gain release (`Compressor::env`,
    /// `Limiter::1 - gain`), while ignoring stateless `Gain`/`Distortion`.
    #[inline]
    pub fn process_with_state_activity(&mut self, x_in: f32, sample_rate: f32) -> (f32, f32) {
        self.process_inner(x_in, sample_rate, ActivityMode::StatefulDrain)
    }

    #[inline]
    fn process_inner(&mut self, x_in: f32, sample_rate: f32, mode: ActivityMode) -> (f32, f32) {
        let mut x = if x_in.is_finite() { x_in } else { 0.0 };
        if self.defs.is_empty() {
            return (
                x,
                match mode {
                    ActivityMode::AllOutput => x.abs(),
                    ActivityMode::RingoutOnly | ActivityMode::StatefulDrain => 0.0,
                },
            );
        }
        // Single normalized rate invariant: avoids per-sample rebuilds below 8 kHz or on NaN SR.
        let sr = normalize_sample_rate(sample_rate);
        if (self.built_sr - sr).abs() > 0.5 {
            self.rebuild_for_sr(sr);
        }
        let mut peak = 0.0f32;
        for stage in &mut self.stages {
            if !x.is_finite() {
                x = 0.0;
            }
            let counts_for_output_peak = match mode {
                ActivityMode::AllOutput => true,
                ActivityMode::RingoutOnly | ActivityMode::StatefulDrain => stage.has_ringout_tail(),
            };
            x = match stage {
                DspStage::Biquad(bq) => bq.process(x),
                DspStage::Lowpass24(bqs) => {
                    let mid = bqs[0].process(x);
                    bqs[1].process(mid)
                }
                DspStage::OnePoleLp { alpha, s1, s2 } => {
                    // Exact `fmod.dll!0x180075902..0x18007599b` (`A3b-O2-3`): 2 cascaded 1-pole RC stages.
                    let n1 = *s1 + (x - *s1) * *alpha;
                    *s1 = if n1.is_finite() && n1.abs() >= 1e-25 {
                        n1
                    } else {
                        0.0
                    };
                    let n2 = *s2 + (*s1 - *s2) * *alpha;
                    *s2 = if n2.is_finite() && n2.abs() >= 1e-25 {
                        n2
                    } else {
                        0.0
                    };
                    *s2
                }
                DspStage::OnePoleHp {
                    alpha,
                    prev_x,
                    state,
                } => {
                    let y = *alpha * (*state + x - *prev_x);
                    *prev_x = x;
                    *state = if y.is_finite() && y.abs() >= 1e-25 {
                        y
                    } else {
                        0.0
                    };
                    *state
                }
                DspStage::ThreeEq(eq) => eq.process(x),
                DspStage::Gain(g) => x * *g,
                DspStage::Distortion { k } => {
                    // Exact `fmod.dll!0x180066bd0..0x180066bea` (`A3b-O1-5`): 100% wet `x*(k+1)/(1+k*|x|)`.
                    let denom = 1.0 + *k * x.abs();
                    let y = (x * (*k + 1.0)) / denom;
                    if y.is_finite() { y } else { 0.0 }
                }
                DspStage::Compressor {
                    thresh_sq,
                    gain_exp,
                    att_a,
                    rel_a,
                    makeup,
                    env1,
                    env2,
                } => {
                    // Exact `fmod.dll!0x180056b96..0x180056e6f` (`A3b-O2-5`): 2-pole squared-energy detector.
                    let xf = f64::from(x);
                    let x2 = xf * xf;
                    let coef = if x2 > *env2 { *att_a } else { *rel_a };
                    let n1 = *env1 + (x2 - *env1) * coef;
                    *env1 = if n1.is_finite() && n1 >= 1e-30 { n1 } else { 0.0 };
                    let n2 = *env2 + (*env1 - *env2) * coef;
                    *env2 = if n2.is_finite() && n2 >= 1e-30 { n2 } else { 0.0 };
                    let gain = if *env2 > *thresh_sq {
                        (*env2 / *thresh_sq).powf(*gain_exp) as f32
                    } else {
                        1.0
                    };
                    if matches!(mode, ActivityMode::StatefulDrain) {
                        peak = peak.max((1.0 - gain).abs() * 1e-2);
                    }
                    x * gain * *makeup
                }
                DspStage::Limiter {
                    ceiling,
                    max_gain,
                    decay,
                    env,
                } => {
                    // Exact `fmod.dll!0x180071fe0..0x180072101` (`A3b-O2-8`): peak envelope decay + `min(ceiling/env, max_gain)`.
                    let mag = f64::from(x.abs());
                    let dec = *env * *decay;
                    let next_env = if dec.is_finite() { dec.max(mag) } else { mag };
                    *env = if next_env >= 1e-25 { next_env } else { 0.0 };
                    let gain = if *env > 1e-12 {
                        (*ceiling / *env).min(*max_gain)
                    } else {
                        *max_gain
                    };
                    if matches!(mode, ActivityMode::StatefulDrain) {
                        let red = ((1.0 - gain / (*max_gain).max(1e-6)).abs() as f32) * 1e-2;
                        peak = peak.max(red);
                    }
                    x * (gain as f32)
                }
                DspStage::Echo {
                    buf,
                    write_pos,
                    cur_delay,
                    target_delay,
                    delay_step,
                    feedback,
                    dry,
                    wet,
                } => {
                    let len = buf.len();
                    let len_f = len as f64;
                    let d = (*cur_delay).clamp(1.0, (len.saturating_sub(1)).max(1) as f64);
                    let mut read_pos = (*write_pos as f64) - d;
                    if read_pos < 0.0 {
                        read_pos += len_f;
                    }
                    if read_pos >= len_f {
                        read_pos -= len_f;
                    }
                    let rf = read_pos.floor();
                    let idx0 = (rf as usize) % len;
                    let idx1 = if idx0 + 1 >= len { 0 } else { idx0 + 1 };
                    let frac = (read_pos - rf) as f32;
                    let s0 = if buf[idx0].is_finite() { buf[idx0] } else { 0.0 };
                    let s1 = if buf[idx1].is_finite() { buf[idx1] } else { 0.0 };
                    let delayed = s0 * (1.0 - frac) + s1 * frac;
                    // Exact `fmod.dll!0x180068147..0x18006816a` (`A3b-O5-5`): hard-clip delay-line
                    // writes to `[-1.0, +1.0]` (matching FMOD's `i16` ring-buffer full-scale saturation).
                    let next_buf = (x + delayed * *feedback).clamp(-1.0, 1.0);
                    buf[*write_pos] = if next_buf.is_finite() { next_buf } else { 0.0 };
                    *write_pos = if *write_pos + 1 >= len { 0 } else { *write_pos + 1 };
                    if *delay_step != 0.0 {
                        let next_d = *cur_delay + *delay_step;
                        if (*delay_step > 0.0 && next_d >= *target_delay)
                            || (*delay_step < 0.0 && next_d <= *target_delay)
                        {
                            *cur_delay = *target_delay;
                            *delay_step = 0.0;
                        } else {
                            *cur_delay = next_d;
                        }
                    }
                    peak = peak.max(delayed.abs());
                    x * *dry + delayed * *wet
                }
                DspStage::Reverb(rev) => rev.process(x),
                DspStage::Convolution(conv) => {
                    let (out, wet_act) = conv.process_with_activity(x);
                    peak = peak.max(wet_act);
                    out
                }
            };
            if counts_for_output_peak && x.is_finite() {
                peak = peak.max(x.abs());
            }
        }
        (
            if x.is_finite() { x } else { 0.0 },
            if peak.is_finite() { peak } else { 0.0 },
        )
    }
}

/// Computes the stereo 2×2 downmix/trim matrix `[[m_ll, m_lr], [m_rl, m_rr]]` for an FMOD
/// `FMOD_DSP_TYPE_CHANNELMIX` (`33`) stage (`output_grouping`, `gain_db[0..8]`, `output_ch[0..2]`).
///
/// Exact channel counts, modulo wrapping, and speaker-downmix weights per
/// `fmod.dll!0x180106f7b..0x18010703b`, `0x180107314`, and `0x1801b3fc0` (`A3-O1-1`).
fn build_channel_mix_stereo_matrix(
    output_grouping: i32,
    gain_db: &[f32; 8],
    output_ch: [i32; 2],
) -> [[f32; 2]; 2] {
    let g0 = db_to_lin(sanitize_f32(gain_db[0], 0.0).clamp(-80.0, 10.0));
    let g1 = db_to_lin(sanitize_f32(gain_db[1], 0.0).clamp(-80.0, 10.0));
    if output_grouping == 1 {
        // `FMOD_DSP_CHANNELMIX_OUTPUT_ALLMONO` (`fmod.dll!0x180106fb2`, `0x180057cd2..0x180057d63`,
        // `A3b-O2-6`): folds inputs to 1ch MONO (`g0*L + g1*R`) then upmixes 1ch -> 2ch stereo by `FRAC_1_SQRT_2`.
        let s = std::f32::consts::FRAC_1_SQRT_2;
        return [[s * g0, s * g1], [s * g0, s * g1]];
    }
    if output_grouping == 6 {
        // `FMOD_DSP_CHANNELMIX_OUTPUT_ALLLFE` (`fmod.dll!0x180106ff9` + `0x1801070b0..0x18010718b`,
        // `A3b-O2-6`): routes all channels solely to 5.1 LFE (`ch 3`) regardless of `output_ch`,
        // which stereo speaker downmix (`0x180057be0`) mutes to `0.0`.
        return [[0.0, 0.0], [0.0, 0.0]];
    }
    let num_out = match output_grouping {
        0 | 2 => 2,      // DEFAULT (stereo) / ALLSTEREO
        3 => 4,          // ALLQUAD
        4 => 6,          // ALL5POINT1
        5 => 8,          // ALL7POINT1
        7 => 12,         // ALL7POINT1POINT4
        _ => 2,
    };
    let mut m = [[0.0f32; 2]; 2];
    for (in_ch, (&g, &dst_raw)) in [g0, g1].iter().zip(&output_ch).enumerate() {
        let dst = if dst_raw >= 0 {
            dst_raw.rem_euclid(num_out)
        } else {
            in_ch as i32
        };
        let (wl, wr) = match (output_grouping, dst) {
            // Stereo / default: FL -> L, FR -> R.
            (0 | 2, 0) => (1.0, 0.0),
            (0 | 2, 1) => (0.0, 1.0),
            // Quad (`3`): FL=0, FR=1, BL=2 (-3.01 dB L), BR=3 (-3.01 dB R) (`fmod.dll!0x1800f5e50`).
            (3, 0) => (1.0, 0.0),
            (3, 1) => (0.0, 1.0),
            (3, 2) => (std::f32::consts::FRAC_1_SQRT_2, 0.0),
            (3, 3) => (0.0, std::f32::consts::FRAC_1_SQRT_2),
            // 5.1 (`4`), 7.1 (`5`), ALLLFE (`6`), 7.1.4 (`7`) per `fmod.dll!0x1801b3fc0` &
            // `0x180057d8c..0x180057d97` (`A3b-O3-6`): for `output_grouping = 7` (12ch `7.1.4`),
            // FMOD clamps `12 -> 8` before stereo downmix, dropping height channels `8..=11`.
            (4..=7, 0) => (1.0, 0.0),
            (4..=7, 1) => (0.0, 1.0),
            (4..=7, 2) => (
                std::f32::consts::FRAC_1_SQRT_2,
                std::f32::consts::FRAC_1_SQRT_2,
            ),
            (4..=7, 3) => (0.0, 0.0),
            (4..=7, 4) => (std::f32::consts::FRAC_1_SQRT_2, 0.0),
            (4..=7, 5) => (0.0, std::f32::consts::FRAC_1_SQRT_2),
            (4..=7, 6) => (0.596, 0.0),
            (4..=7, 7) => (0.0, 0.596),
            (7, 8..=11) => (0.0, 0.0),
            (_, d) if (d & 1) == 1 => (0.0, 1.0),
            _ => (1.0, 0.0),
        };
        m[0][in_ch] += g * wl;
        m[1][in_ch] += g * wr;
    }
    m
}

fn is_identity_2x2(m: &[[f32; 2]; 2]) -> bool {
    (m[0][0] - 1.0).abs() < 1e-4
        && (m[1][1] - 1.0).abs() < 1e-4
        && m[0][1].abs() < 1e-4
        && m[1][0].abs() < 1e-4
}

/// Exact `fmod.dll!0x1800f6300..0x1800f63c8` distance rolloff (`modes 0..=4`),
/// `fmod.dll!0x1800e8918..0x1800e8941` + `0x1800eb00d..0x1800eb37e` 2D/3D `pan_blend` mix, and
/// `fmod.dll!0x1800e89c0..0x1800e8a89` / `0x1800e9210` 3D surround extent in degrees
/// (`360 / (1 + 4 d^2/r^2)` for `d < 5r`; `A3-O2-1`, `A3-R2-1`, `A3-R2-2`, `A3b-O5-1`).
/// Returns `(gain_2d, gain_3d, extent_deg)` where `extent_deg` is in `[0.0, 360.0]`.
#[inline]
#[must_use]
#[allow(clippy::too_many_arguments)]
pub(crate) fn fmod_pan_gains_and_extent(
    rolloff: i32,
    min_distance: f32,
    max_distance: f32,
    extent_mode: i32,
    sound_size: f32,
    min_extent: f32,
    pan_blend: f32,
    distance_m: f32,
) -> (f32, f32, f32) {
    let blend = sanitize_f32(pan_blend, 1.0).clamp(0.0, 1.0);
    let d = sanitize_f32(distance_m, 0.0).max(0.0);
    let max_d = sanitize_f32(max_distance, 20.0).max(0.0);
    let min_d = sanitize_f32(min_distance, 1.0).max(0.0).min(max_d);

    let rolloff_gain = if d <= min_d {
        1.0
    } else {
        match rolloff {
            // Mode 0 (`LinearSquared`): `((max - d) / (max - min))^2`, 0 at `d >= max`.
            0 => {
                if d >= max_d {
                    0.0
                } else {
                    let t = ((max_d - d) / (max_d - min_d).max(1e-6)).clamp(0.0, 1.0);
                    t * t
                }
            }
            // Mode 1 (`Linear`): `(max - d) / (max - min)`, 0 at `d >= max`.
            1 => {
                if d >= max_d {
                    0.0
                } else {
                    ((max_d - d) / (max_d - min_d).max(1e-6)).clamp(0.0, 1.0)
                }
            }
            // Mode 2 (`Inverse`): `min / min(d, max)`.
            2 => (min_d / d.min(max_d).max(1e-6)).clamp(0.0, 1.0),
            // Mode 3 (`InverseTapered`): `min(min / d, ((max - d) / (max - min))^2)`, 0 at `d >= max`.
            3 => {
                if d >= max_d {
                    0.0
                } else {
                    let t = ((max_d - d) / (max_d - min_d).max(1e-6)).clamp(0.0, 1.0);
                    (min_d / d.max(1e-6)).min(t * t).clamp(0.0, 1.0)
                }
            }
            // Mode 4 (`Custom` / no DSP rolloff): unity.
            _ => 1.0,
        }
    };

    // Exact `fmod.dll!0x1800e89c0..0x1800e8a89` & `0x1800e9210..0x1800e925b` constants:
    // truncation radius `5.0 * r` (`0x180149758`) and falloff coefficient `4.0` (`0x18016add0`).
    let extent_deg = match extent_mode {
        // 0 = Auto (`r = 2 * min_dist`)
        0 => {
            let r = 2.0 * min_d;
            if r > 0.0 && d < 5.0 * r {
                360.0 / (1.0 + 4.0 * (d * d) / (r * r))
            } else {
                0.0
            }
        }
        // 1 = User (`sound_size`, clamped `>= min_extent`)
        1 => {
            let r = sanitize_f32(sound_size, 0.0).max(0.0);
            let raw = if r > 0.0 && d < 5.0 * r {
                360.0 / (1.0 + 4.0 * (d * d) / (r * r))
            } else {
                0.0
            };
            raw.max(sanitize_f32(min_extent, 0.0).clamp(0.0, 360.0))
        }
        // 2 = Off (point source)
        _ => 0.0,
    };
    let gain_2d = 1.0 - blend;
    let gain_3d = blend * rolloff_gain;
    (gain_2d, gain_3d, extent_deg.clamp(0.0, 360.0))
}

/// Convenience wrapper over [`fmod_pan_gains_and_extent`] returning normalized `width_3d = extent_deg / 360.0`.
#[cfg(test)]
#[inline]
#[must_use]
#[allow(clippy::too_many_arguments)]
pub(crate) fn fmod_pan_gains_and_width(
    rolloff: i32,
    min_distance: f32,
    max_distance: f32,
    extent_mode: i32,
    sound_size: f32,
    min_extent: f32,
    pan_blend: f32,
    distance_m: f32,
) -> (f32, f32, f32) {
    let (gain_2d, gain_3d, extent_deg) = fmod_pan_gains_and_extent(
        rolloff,
        min_distance,
        max_distance,
        extent_mode,
        sound_size,
        min_extent,
        pan_blend,
        distance_m,
    );
    (gain_2d, gain_3d, (extent_deg / 360.0).clamp(0.0, 1.0))
}

#[inline]
fn wrap_deg_180(mut deg: f32) -> f32 {
    if !deg.is_finite() {
        return 0.0;
    }
    while deg < -180.0 {
        deg += 360.0;
    }
    while deg >= 180.0 {
        deg -= 360.0;
    }
    deg
}

/// Exact `fmod.dll!0x1800f8ed0`, `0x1800f99e0`, and `0x1800f7cf0` 2-channel stereo speaker VBAP
/// mono panner (`FL = -30° (-0.5, +0.8660254)`, `FR = +30° (+0.5, +0.8660254)`, back phantom pair
/// `+90° (FR) .. -90° (FL)` with dead zones `+30°..+90° -> FR` and `-90°..-30° -> FL`).
///
/// Provenance: fmod_dll:0x1800f8ed0, fmod_dll:0x1800f99e0, fmod_dll:0x1800f7cf0, fmod_dll:0x180100352
fn fmod_pan_mono_to_stereo_2ch(
    deg: f32,
    extent_deg: f32,
    gain: f32,
    normalize: bool,
    enabled_mask: i32,
) -> [f32; 2] {
    let fl_on = (enabled_mask & 1) != 0;
    let fr_on = (enabled_mask & 2) != 0;
    match (fl_on, fr_on) {
        (false, false) => return [0.0, 0.0],
        (true, false) => return [gain, 0.0],
        (false, true) => return [0.0, gain],
        (true, true) => {}
    }

    let deg = wrap_deg_180(deg);
    let ext = sanitize_f32(extent_deg, 0.0).clamp(0.0, 360.0);
    if ext >= 360.0 {
        let g = gain * std::f32::consts::FRAC_1_SQRT_2;
        return [g, g];
    }

    let eval_pt = |a_raw: f32, w: f32| -> [f32; 2] {
        let a = wrap_deg_180(a_raw);
        let rad = a.to_radians();
        let (sx, cy) = rad.sin_cos();
        if (-30.0..=30.0).contains(&a) {
            // Pair 0 (`FL -30° .. FR +30°`, `0x1800f9a3b..0x1800f9aba`, `sign = -1.0` at `0x1800f71f8`).
            const COS30: f32 = 0.866_025_4;
            let g0 = -(sx * COS30 - cy * 0.5);
            let g1 = -(cy * (-0.5) - sx * COS30);
            let ln = g0.hypot(g1).max(1e-12);
            [g0 / ln * w, g1 / ln * w]
        } else if a > 30.0 && a <= 90.0 {
            [0.0, w]
        } else if (-90.0..-30.0).contains(&a) {
            [w, 0.0]
        } else {
            // Back phantom pair `+90° (FR) .. -90° (FL)` (`0x1800f7cf0`, `det == 0`).
            let s = (2.0 - sx * sx).max(0.0).sqrt();
            [0.5 * (s - sx) * w, 0.5 * (s + sx) * w]
        }
    };

    let mut g = if ext <= 0.0 {
        eval_pt(deg, 1.0)
    } else {
        let a0 = deg - 0.5 * ext;
        let a1 = deg + 0.5 * ext;
        let mut acc = [0.0f32; 2];
        let mut hit_pair = false;
        for shift in [-360.0f32, 0.0, 360.0] {
            let lo0 = (a0 + shift).max(-30.0);
            let hi0 = (a1 + shift).min(30.0);
            if hi0 > lo0 {
                hit_pair = true;
                let p = eval_pt(0.5 * (lo0 + hi0), (hi0 - lo0) / 60.0);
                acc[0] += p[0];
                acc[1] += p[1];
            }
            let lo1 = (a0 + shift).max(90.0);
            let hi1 = (a1 + shift).min(270.0);
            if hi1 > lo1 {
                hit_pair = true;
                let p = eval_pt(0.5 * (lo1 + hi1), (hi1 - lo1) / 180.0);
                acc[0] += p[0];
                acc[1] += p[1];
            }
        }
        if !hit_pair {
            for shift in [-360.0f32, 0.0, 360.0] {
                if (a1 + shift).min(90.0) > (a0 + shift).max(30.0) {
                    acc[1] += 1.0;
                }
                if (a1 + shift).min(-30.0) > (a0 + shift).max(-90.0) {
                    acc[0] += 1.0;
                }
            }
        }
        acc
    };

    if normalize {
        let n = g[0].hypot(g[1]);
        if n > 1e-12 {
            g[0] /= n;
            g[1] /= n;
        }
    }
    [g[0] * gain, g[1] * gain]
}

/// Exact `fmod.dll!0x1800f79d0(mask, speaker_mode)` remapping of `FMOD_DSP_PAN_ENABLED_SPEAKERS`
/// (`pid 9`, 12-bit 7.1.4 bitmask) onto compact speaker-layout bit positions (`R1-A3b-1`).
#[inline]
const fn fmod_remap_enabled_speakers(mask: i32, smode: i32) -> i32 {
    let m = mask & 0xFFF;
    match smode {
        2 => m & 0x1,
        3 => m & 0x3,
        4 => (m & 0x3) | ((m >> 2) & 0xC),
        5 => (m & 0x7) | ((m >> 1) & 0x18),
        6 => m & 0x3F,
        7 => m & 0xFF,
        _ => m,
    }
}

/// Zero-alloc N-speaker horizontal ring VBAP panner (`fmod.dll!0x1800f74b6..0x1800f768c`,
/// `0x1800f8ed0`, `0x1800f950b..0x1800f9577`, `0x1800f99e0`, `0x1800f7cf0`) for surround layouts
/// (`Mono`, `Quad`, `5.0`, `5.1`, `7.1`, `7.1.4`), inserting virtual `±90°` bridging pairs and
/// dead-zone edge snaps whenever an angular gap exceeds `180°` (`R2-A3b-3`).
fn fmod_pan_mono_to_ring(
    ring: &[(f32, usize)],
    deg: f32,
    extent_deg: f32,
    gain: f32,
    normalize: bool,
) -> [f32; 8] {
    let mut out = [0.0f32; 8];
    let count = ring.len();
    if count == 0 {
        return out;
    }
    if count == 1 {
        out[ring[0].1] = gain;
        return out;
    }
    let deg = wrap_deg_180(deg);
    let ext = sanitize_f32(extent_deg, 0.0).clamp(0.0, 360.0);
    if ext >= 360.0 {
        let g = gain / (count as f32).sqrt();
        for &(_, ch) in ring {
            out[ch] = g;
        }
        return out;
    }

    // Build active real + virtual `180°` bridging pairs and edge dead-zones on the stack (`0` allocs),
    // matching `fmod.dll!0x1800f74b6..0x1800f768c` (`mid ± 90°` virtual pair when `span > 180°`).
    let mut pairs = [(0.0f32, 0.0f32, 0usize, 0usize, false); 8];
    let mut pair_len = 0usize;
    let mut deads = [(0.0f32, 0.0f32, 0usize); 14];
    let mut dead_len = 0usize;
    for p in 0..count {
        let (a0, ch0) = ring[p];
        let (a1_raw, ch1) = ring[(p + 1) % count];
        let span = if p + 1 < count {
            a1_raw - a0
        } else {
            (a1_raw + 360.0) - a0
        };
        if span <= 180.0 + 1e-4 {
            pairs[pair_len] = (a0, span, ch0, ch1, span >= 179.999);
            pair_len += 1;
        } else {
            let dead_half = 0.5 * (span - 180.0);
            // `R3-A3b-1`: Wrap virtual bridge start angles into `[-180, 180)` matching
            // `fmod.dll!0x1800f74f1..0x1800f7578` so all pair/dead intervals stay within
            // `[-180, 360)` and `shift in [-360, 0, 360]` is exhaustive for `ext > 300°`.
            let v0 = wrap_deg_180(a0 + dead_half);
            let v1 = wrap_deg_180(v0 + 180.0);
            deads[dead_len] = (a0, dead_half, ch0);
            dead_len += 1;
            pairs[pair_len] = (v0, 180.0, ch0, ch1, true);
            pair_len += 1;
            deads[dead_len] = (v1, dead_half, ch1);
            dead_len += 1;
        }
    }

    let eval_pair_pt = |a0: f32,
                        span: f32,
                        ch0: usize,
                        ch1: usize,
                        is_180: bool,
                        a_raw: f32,
                        w: f32,
                        acc: &mut [f32; 8]| {
        let a = wrap_deg_180(a_raw);
        let mut off = a - wrap_deg_180(a0);
        if off < 0.0 {
            off += 360.0;
        }
        if off >= 360.0 {
            off -= 360.0;
        }
        let (ga, gb) = if !is_180 {
            let ga = (span - off).max(0.0).to_radians().sin();
            let gb = off.max(0.0).to_radians().sin();
            (ga, gb)
        } else {
            let t = (off / 180.0).clamp(0.0, 1.0);
            let dot = (t * std::f32::consts::PI).cos();
            let orth = (2.0 - dot * dot).max(0.0).sqrt();
            (0.5 * (orth + dot), 0.5 * (orth - dot))
        };
        let ln = ga.hypot(gb).max(1e-12);
        acc[ch0] += (ga / ln) * w;
        acc[ch1] += (gb / ln) * w;
    };

    if ext <= 0.0 {
        let mut hit = false;
        for &(a0, span, ch0, ch1, is_180) in &pairs[..pair_len] {
            let mut off = deg - wrap_deg_180(a0);
            if off < 0.0 {
                off += 360.0;
            }
            if off <= span + 1e-4 {
                eval_pair_pt(a0, span, ch0, ch1, is_180, deg, 1.0, &mut out);
                hit = true;
                break;
            }
        }
        if !hit {
            for &(a0, span, ch) in &deads[..dead_len] {
                let mut off = deg - wrap_deg_180(a0);
                if off < 0.0 {
                    off += 360.0;
                }
                if off <= span + 1e-4 {
                    out[ch] += 1.0;
                    break;
                }
            }
        }
    } else {
        let arc_lo = deg - 0.5 * ext;
        let arc_hi = deg + 0.5 * ext;
        let mut hit_pair = false;
        for &(a0, span, ch0, ch1, is_180) in &pairs[..pair_len] {
            let a1 = a0 + span;
            for shift in [-360.0f32, 0.0, 360.0] {
                let lo = (arc_lo + shift).max(a0);
                let hi = (arc_hi + shift).min(a1);
                if hi > lo {
                    hit_pair = true;
                    eval_pair_pt(
                        a0,
                        span,
                        ch0,
                        ch1,
                        is_180,
                        0.5 * (lo + hi),
                        (hi - lo) / span.max(1e-4),
                        &mut out,
                    );
                }
            }
        }
        if !hit_pair {
            for &(a0, span, ch) in &deads[..dead_len] {
                let a1 = a0 + span;
                for shift in [-360.0f32, 0.0, 360.0] {
                    if (arc_hi + shift).min(a1) > (arc_lo + shift).max(a0) {
                        out[ch] += 1.0;
                    }
                }
            }
        }
    }

    if normalize {
        let mut sq = 0.0f32;
        for &v in &out {
            sq += v * v;
        }
        let n = sq.sqrt();
        if n > 1e-12 {
            for v in &mut out {
                *v /= n;
            }
        }
    }
    for v in &mut out {
        *v *= gain;
    }
    out
}

/// Downmixes a horizontal surround speaker gain vector `g[0..8]` into 2ch Stereo `[L, R]`
/// (`fmod.dll!0x180057be0..0x180057ed9`, `0x1800f5e50`, `.data!0x1801b3fc0`, `R2-A3b-1`):
/// `FL/FR -> 1.0`, `C -> FRAC_1_SQRT_2`, `SL/SR (and Quad BL/BR) -> FRAC_1_SQRT_2`,
/// `7.1/7.1.4 BL/BR (ch 6/7, ±150°) -> 0.596`, `LFE -> 0.0`, with NO post-downmix L2 clamp.
#[inline]
fn fmod_downmix_ring_to_stereo(ring: &[(f32, usize)], g: &[f32; 8], smode: i32) -> [f32; 2] {
    let mut l = 0.0f32;
    let mut r = 0.0f32;
    for &(ang, ch) in ring {
        let v = g[ch];
        if ang < -1.0 {
            let w = if ang.abs() <= 50.0 {
                1.0
            } else if smode >= 7 && ang.abs() > 125.0 {
                0.596
            } else {
                std::f32::consts::FRAC_1_SQRT_2
            };
            l += v * w;
        } else if ang > 1.0 {
            let w = if ang.abs() <= 50.0 {
                1.0
            } else if smode >= 7 && ang.abs() > 125.0 {
                0.596
            } else {
                std::f32::consts::FRAC_1_SQRT_2
            };
            r += v * w;
        } else {
            l += v * std::f32::consts::FRAC_1_SQRT_2;
            r += v * std::f32::consts::FRAC_1_SQRT_2;
        }
    }
    [l, r]
}

// Base speaker rings sorted ascending in `(-180°, +180°]` (`fmod.dll!0x1801005a9..0x180100697`,
// `R2-A3b-2`: in FMOD 7.1, `ch 4/5 = SL/SR (±90°)` and `ch 6/7 = BL/BR (±150°)`).
const FMOD_PAN_RING_MONO: [(f32, usize); 1] = [(0.0, 0)];
const FMOD_PAN_RING_QUAD: [(f32, usize); 4] =
    [(-135.0, 2), (-45.0, 0), (45.0, 1), (135.0, 3)];
const FMOD_PAN_RING_5_0: [(f32, usize); 5] =
    [(-110.0, 3), (-30.0, 0), (0.0, 2), (30.0, 1), (110.0, 4)];
const FMOD_PAN_RING_5_1: [(f32, usize); 5] =
    [(-110.0, 4), (-30.0, 0), (0.0, 2), (30.0, 1), (110.0, 5)];
const FMOD_PAN_RING_7_1: [(f32, usize); 7] = [
    (-150.0, 6),
    (-90.0, 4),
    (-30.0, 0),
    (0.0, 2),
    (30.0, 1),
    (90.0, 5),
    (150.0, 7),
];

/// Exact `fmod.dll!0x1800ea8b1 -> 0x1800f8e50 -> 0x1800f8ed0` Mono-input 3D surround panner
/// (`normalize = true`, downmixed to 2ch Stereo via `0x180057be0`, `A3b-O5-1`).
fn fmod_pan_mono_to_stereo_gains(
    azimuth_deg: f32,
    extent_deg: f32,
    enabled_speakers: i32,
    surround_speaker_mode: i32,
) -> [f32; 2] {
    let smode = if surround_speaker_mode == 0 {
        3
    } else {
        surround_speaker_mode.clamp(2, 8)
    };
    let remapped = fmod_remap_enabled_speakers(enabled_speakers, smode);
    if smode == 3 {
        return fmod_pan_mono_to_stereo_2ch(azimuth_deg, extent_deg, 1.0, true, remapped & 3);
    }
    let base_ring: &[(f32, usize)] = match smode {
        2 => &FMOD_PAN_RING_MONO,
        4 => &FMOD_PAN_RING_QUAD,
        5 => &FMOD_PAN_RING_5_0,
        6 => &FMOD_PAN_RING_5_1,
        _ => &FMOD_PAN_RING_7_1,
    };
    let mut active = [(0.0f32, 0usize); 7];
    let mut active_len = 0usize;
    for &(ang, ch) in base_ring {
        if (remapped & (1 << ch)) != 0 {
            active[active_len] = (ang, ch);
            active_len += 1;
        }
    }
    let ring = &active[..active_len];
    if ring.is_empty() {
        return [0.0, 0.0];
    }
    let g = fmod_pan_mono_to_ring(ring, azimuth_deg, extent_deg, 1.0, true);
    fmod_downmix_ring_to_stereo(ring, &g, smode)
}

/// Exact `fmod.dll!0x1800eaf61..0x1800eb6d2` + `0x1800ea890` + `0x1800f79d0` + `0x1800f7ed0` +
/// `0x1800f81d0` 2D stereo panning matrix `[[L<-L, L<-R], [R<-L, R<-R]]` for `FMOD_DSP_TYPE_PAN`
/// (`A3b-O4-4`, `R1-A3b-1`, `A3b-O5-7`).
///
/// Provenance: fmod_dll:0x1800eaf61, fmod_dll:0x1800ea890, fmod_dll:0x1800f79d0, fmod_dll:0x1800f7ed0, fmod_dll:0x1800f81d0
#[allow(clippy::too_many_arguments)]
pub(crate) fn fmod_pan_2d_stereo_matrix(
    mode: i32,
    stereo_position: f32,
    surround_direction: f32,
    surround_extent: f32,
    surround_rotation: f32,
    surround_lfe_level: f32,
    stereo_surround_mode: i32,
    stereo_separation: f32,
    stereo_axis: f32,
    enabled_speakers: i32,
    pan_blend: f32,
    surround_speaker_mode: i32,
) -> [[f32; 2]; 2] {
    let lfe_db = sanitize_f32(surround_lfe_level, 0.0);
    match mode {
        // Mode 0 (`FMOD_DSP_PAN_MODE_MONO`, `0x1800eb5d6`, `0x1800f7da0`, `0x180057be0`):
        // 2 -> 1 -> 2 mono downmix (`0.5 * (L + R)` to both channels).
        0 => [[0.5, 0.5], [0.5, 0.5]],
        // Mode 1 (`FMOD_DSP_PAN_MODE_STEREO`, `0x1800eb559 -> 0x1800f7ed0`):
        // constant-power balance `SQRT_2 * cos((±pos + 100) * PI / 400)`.
        1 => {
            let pos = sanitize_f32(stereo_position, 0.0).clamp(-100.0, 100.0);
            if pos.abs() < 1e-6 {
                return [[1.0, 0.0], [0.0, 1.0]];
            }
            const SCALE: f32 = std::f32::consts::FRAC_PI_4 / 100.0;
            let gl = std::f32::consts::SQRT_2 * ((pos + 100.0) * SCALE).cos();
            let gr = std::f32::consts::SQRT_2 * ((100.0 - pos) * SCALE).cos();
            [[gl, 0.0], [0.0, gr]]
        }
        // Mode 2 (`FMOD_DSP_PAN_MODE_SURROUND`, `0x1800ea17a..0x1800ea256`, `0x1800eadcd`, `0x1800ea890`):
        _ => {
            let dir = sanitize_f32(surround_direction, 0.0).clamp(-180.0, 180.0);
            let ext = sanitize_f32(surround_extent, 360.0).clamp(0.0, 360.0);
            let rot = sanitize_f32(surround_rotation, 0.0).clamp(-180.0, 180.0);
            let sep = sanitize_f32(stereo_separation, 60.0).clamp(-180.0, 180.0);
            let axis = sanitize_f32(stereo_axis, 0.0).clamp(-180.0, 180.0);
            let blend = sanitize_f32(pan_blend, 1.0).clamp(0.0, 1.0);
            let smode = if surround_speaker_mode == 0 {
                3
            } else {
                surround_speaker_mode.clamp(2, 8)
            };
            let remapped = fmod_remap_enabled_speakers(enabled_speakers, smode);

            // Exact `fmod.dll!0x1800ea1a7..0x1800ea256` (`shouldIProcess`, `R2-A3b-3`) validates
            // ALL speakers of `smode`, INCLUDING LFE bit 3 (`0x3F` for 5.1, `0xFF` for 7.1, `0xFFF` for 7.1.4).
            let (full_bypass_mask, base_ring): (i32, &[(f32, usize)]) = match smode {
                2 => (0x1, &FMOD_PAN_RING_MONO),
                3 => (0x3, &[]),
                4 => (0xF, &FMOD_PAN_RING_QUAD),
                5 => (0x1F, &FMOD_PAN_RING_5_0),
                6 => (0x3F, &FMOD_PAN_RING_5_1),
                7 => (0xFF, &FMOD_PAN_RING_7_1),
                _ => (0xFFF, &FMOD_PAN_RING_7_1),
            };

            // Exact `fmod.dll!0x1800ea17a..0x1800ea256` (`shouldIProcess`, `A3b-O5-7`):
            // returns identity bypass (`FMOD_ERR_DSP_DONTPROCESS`) for Surround (`mode == 2`) iff
            // `pan_blend == 0`, ALL speakers of `smode` enabled (including LFE bit 3),
            // `extent == 360.0`, `rotation == 0.0`, and `lfe == 0.0`, WITHOUT checking `direction`,
            // `stereo_surround_mode`, `sep`, `axis`, or `smode != 4`.
            if blend == 0.0
                && (remapped & full_bypass_mask) == full_bypass_mask
                && (ext - 360.0).abs() < 1e-4
                && rot.abs() < 1e-4
                && lfe_db.abs() < 1e-4
            {
                return [[1.0, 0.0], [0.0, 1.0]];
            }

            if smode == 3 {
                let mask = remapped & 3;
                let (l_col, r_col) = if stereo_surround_mode == 1 {
                    let half_sep = 0.5 * sep;
                    (
                        fmod_pan_mono_to_stereo_2ch(axis - half_sep, 0.0, 1.0, true, mask),
                        fmod_pan_mono_to_stereo_2ch(axis + half_sep, 0.0, 1.0, true, mask),
                    )
                } else {
                    let ext_norm = ext * (1.0 / 360.0);
                    let delta = wrap_deg_180(rot - dir);
                    if delta < 0.0 {
                        let g1 = fmod_pan_mono_to_stereo_2ch(
                            dir + ext_norm * ((delta - 180.0) * 0.5),
                            ext_norm * (delta + 180.0),
                            (delta + 180.0) * (1.0 / 180.0),
                            false,
                            mask,
                        );
                        let g2 = fmod_pan_mono_to_stereo_2ch(
                            dir + ext_norm * (delta * 0.5 + 180.0),
                            ext_norm * (-delta),
                            (-delta) * (1.0 / 180.0),
                            false,
                            mask,
                        );
                        let mut lv = [g1[0] + g2[0], g1[1] + g2[1]];
                        let ln = lv[0].hypot(lv[1]);
                        if ln > 1e-12 {
                            lv[0] /= ln;
                            lv[1] /= ln;
                        }
                        let rv = fmod_pan_mono_to_stereo_2ch(
                            dir + ext_norm * (delta + 90.0),
                            ext_norm * 180.0,
                            1.0,
                            true,
                            mask,
                        );
                        (lv, rv)
                    } else {
                        let lv = fmod_pan_mono_to_stereo_2ch(
                            dir + ext_norm * (delta - 90.0),
                            ext_norm * 180.0,
                            1.0,
                            true,
                            mask,
                        );
                        let rv = if delta <= 0.0 {
                            fmod_pan_mono_to_stereo_2ch(
                                dir + ext_norm * (delta + 90.0),
                                ext_norm * 180.0,
                                1.0,
                                true,
                                mask,
                            )
                        } else {
                            let g1 = fmod_pan_mono_to_stereo_2ch(
                                dir + ext_norm * (delta * 0.5 + 90.0),
                                ext_norm * (180.0 - delta),
                                (180.0 - delta) * (1.0 / 180.0),
                                false,
                                mask,
                            );
                            let g2 = fmod_pan_mono_to_stereo_2ch(
                                dir + ext_norm * (delta * 0.5 - 180.0),
                                ext_norm * delta,
                                delta * (1.0 / 180.0),
                                false,
                                mask,
                            );
                            let mut rv_sum = [g1[0] + g2[0], g1[1] + g2[1]];
                            let rn = rv_sum[0].hypot(rv_sum[1]);
                            if rn > 1e-12 {
                                rv_sum[0] /= rn;
                                rv_sum[1] /= rn;
                            }
                            rv_sum
                        };
                        (lv, rv)
                    }
                };
                return [[l_col[0], r_col[0]], [l_col[1], r_col[1]]];
            }

            // Build active enabled ring on stack (0 heap allocations).
            let mut active = [(0.0f32, 0usize); 7];
            let mut active_len = 0usize;
            for &(ang, ch) in base_ring {
                if (remapped & (1 << ch)) != 0 {
                    active[active_len] = (ang, ch);
                    active_len += 1;
                }
            }
            let ring = &active[..active_len];
            if ring.is_empty() {
                return [[0.0, 0.0], [0.0, 0.0]];
            }

            let (l_ring, r_ring) = if stereo_surround_mode == 1 {
                let half_sep = 0.5 * sep;
                (
                    fmod_pan_mono_to_ring(ring, axis - half_sep, 0.0, 1.0, true),
                    fmod_pan_mono_to_ring(ring, axis + half_sep, 0.0, 1.0, true),
                )
            } else {
                let ext_norm = ext * (1.0 / 360.0);
                let delta = wrap_deg_180(rot - dir);
                if delta < 0.0 {
                    let g1 = fmod_pan_mono_to_ring(
                        ring,
                        dir + ext_norm * ((delta - 180.0) * 0.5),
                        ext_norm * (delta + 180.0),
                        (delta + 180.0) * (1.0 / 180.0),
                        false,
                    );
                    let g2 = fmod_pan_mono_to_ring(
                        ring,
                        dir + ext_norm * (delta * 0.5 + 180.0),
                        ext_norm * (-delta),
                        (-delta) * (1.0 / 180.0),
                        false,
                    );
                    let mut lv = [0.0f32; 8];
                    let mut sq = 0.0f32;
                    for i in 0..8 {
                        lv[i] = g1[i] + g2[i];
                        sq += lv[i] * lv[i];
                    }
                    let ln = sq.sqrt();
                    if ln > 1e-12 {
                        for v in &mut lv {
                            *v /= ln;
                        }
                    }
                    let rv = fmod_pan_mono_to_ring(
                        ring,
                        dir + ext_norm * (delta + 90.0),
                        ext_norm * 180.0,
                        1.0,
                        true,
                    );
                    (lv, rv)
                } else {
                    let lv = fmod_pan_mono_to_ring(
                        ring,
                        dir + ext_norm * (delta - 90.0),
                        ext_norm * 180.0,
                        1.0,
                        true,
                    );
                    let rv = if delta <= 0.0 {
                        fmod_pan_mono_to_ring(
                            ring,
                            dir + ext_norm * (delta + 90.0),
                            ext_norm * 180.0,
                            1.0,
                            true,
                        )
                    } else {
                        let g1 = fmod_pan_mono_to_ring(
                            ring,
                            dir + ext_norm * (delta * 0.5 + 90.0),
                            ext_norm * (180.0 - delta),
                            (180.0 - delta) * (1.0 / 180.0),
                            false,
                        );
                        let g2 = fmod_pan_mono_to_ring(
                            ring,
                            dir + ext_norm * (delta * 0.5 - 180.0),
                            ext_norm * delta,
                            delta * (1.0 / 180.0),
                            false,
                        );
                        let mut rv_sum = [0.0f32; 8];
                        let mut sq = 0.0f32;
                        for i in 0..8 {
                            rv_sum[i] = g1[i] + g2[i];
                            sq += rv_sum[i] * rv_sum[i];
                        }
                        let rn = sq.sqrt();
                        if rn > 1e-12 {
                            for v in &mut rv_sum {
                                *v /= rn;
                            }
                        }
                        rv_sum
                    };
                    (lv, rv)
                }
            };
            let l_col = fmod_downmix_ring_to_stereo(ring, &l_ring, smode);
            let r_col = fmod_downmix_ring_to_stereo(ring, &r_ring, smode);
            [[l_col[0], r_col[0]], [l_col[1], r_col[1]]]
        }
    }
}

/// Authored base parameter snapshot for `FMOD_DSP_TYPE_PAN` supporting zero-alloc `PRPS` curve
/// automation in both mono `BusDspChain` and stereo `StereoBusDspChain` (`R1-A3b-2`).
#[derive(Debug, Clone, Copy)]
struct PanBaseParams {
    mode: i32,
    stereo_position: f32,
    surround_direction: f32,
    surround_extent: f32,
    surround_rotation: f32,
    surround_lfe_level: f32,
    stereo_surround_mode: i32,
    stereo_separation: f32,
    stereo_axis: f32,
    enabled_speakers: i32,
    rolloff: i32,
    min_distance: f32,
    max_distance: f32,
    extent_mode: i32,
    sound_size: f32,
    min_extent: f32,
    pan_blend: f32,
    surround_speaker_mode: i32,
}

impl PanBaseParams {
    fn eval_automated(
        &self,
        curves: &[(u32, FmodBoundCurve)],
        eval_param: &impl Fn(&str) -> f32,
    ) -> Self {
        if curves.is_empty() {
            return *self;
        }
        Self {
            mode: eval_pid_last(curves, 1000, self.mode as f32, eval_param)
                .round()
                .clamp(0.0, 2.0) as i32,
            stereo_position: eval_pid_last(curves, 1001, self.stereo_position, eval_param)
                .clamp(-100.0, 100.0),
            surround_direction: eval_pid_last(curves, 1002, self.surround_direction, eval_param)
                .clamp(-180.0, 180.0),
            surround_extent: eval_pid_last(curves, 1003, self.surround_extent, eval_param)
                .clamp(0.0, 360.0),
            surround_rotation: eval_pid_last(curves, 1004, self.surround_rotation, eval_param)
                .clamp(-180.0, 180.0),
            surround_lfe_level: eval_pid_db(curves, 1005, self.surround_lfe_level, eval_param)
                .clamp(-80.0, 20.0),
            stereo_surround_mode: eval_pid_last(
                curves,
                1006,
                self.stereo_surround_mode as f32,
                eval_param,
            )
            .round()
            .clamp(0.0, 1.0) as i32,
            stereo_separation: eval_pid_last(curves, 1007, self.stereo_separation, eval_param)
                .clamp(-180.0, 180.0),
            stereo_axis: eval_pid_last(curves, 1008, self.stereo_axis, eval_param)
                .clamp(-180.0, 180.0),
            enabled_speakers: eval_pid_last(
                curves,
                1009,
                self.enabled_speakers as f32,
                eval_param,
            )
            .round()
            .clamp(0.0, 4095.0) as i32,
            rolloff: eval_pid_last(curves, 1011, self.rolloff as f32, eval_param)
                .round()
                .clamp(0.0, 4.0) as i32,
            min_distance: eval_pid_last(curves, 1012, self.min_distance, eval_param).max(0.0),
            max_distance: eval_pid_last(curves, 1013, self.max_distance, eval_param).max(0.0),
            extent_mode: eval_pid_last(curves, 1014, self.extent_mode as f32, eval_param)
                .round()
                .clamp(0.0, 2.0) as i32,
            sound_size: eval_pid_last(curves, 1015, self.sound_size, eval_param).max(0.0),
            min_extent: eval_pid_last(curves, 1016, self.min_extent, eval_param).clamp(0.0, 360.0),
            pan_blend: eval_pid_last(curves, 1017, self.pan_blend, eval_param).clamp(0.0, 1.0),
            surround_speaker_mode: eval_pid_last(
                curves,
                1020,
                self.surround_speaker_mode as f32,
                eval_param,
            )
            .round()
            .clamp(0.0, 8.0) as i32,
        }
    }

    #[inline]
    fn matrix_2d(&self) -> [[f32; 2]; 2] {
        fmod_pan_2d_stereo_matrix(
            self.mode,
            self.stereo_position,
            self.surround_direction,
            self.surround_extent,
            self.surround_rotation,
            self.surround_lfe_level,
            self.stereo_surround_mode,
            self.stereo_separation,
            self.stereo_axis,
            self.enabled_speakers,
            self.pan_blend,
            self.surround_speaker_mode,
        )
    }

    #[inline]
    fn gains_and_extent(&self, distance_m: f32) -> (f32, f32, f32) {
        if self.mode == 2 {
            fmod_pan_gains_and_extent(
                self.rolloff,
                self.min_distance,
                self.max_distance,
                self.extent_mode,
                self.sound_size,
                self.min_extent,
                self.pan_blend,
                distance_m,
            )
        } else {
            (1.0, 0.0, 360.0)
        }
    }

    /// Exact `fmod.dll!0x1800eb00d..0x1800eb0c6 -> 0x1800ea890 -> 0x1800f81d0` 3D Stereo
    /// Distributed surround matrix (`stereo_surround_mode = 0`, `rotation = 0`, `A3b-O5-1`).
    #[inline]
    fn matrix_3d(&self, azimuth_3d: f32, extent_deg: f32) -> [[f32; 2]; 2] {
        fmod_pan_2d_stereo_matrix(
            2,
            0.0,
            azimuth_3d,
            extent_deg,
            0.0,
            0.0,
            0,
            60.0,
            0.0,
            self.enabled_speakers,
            1.0,
            self.surround_speaker_mode,
        )
    }

    /// Exact `fmod.dll!0x1800ea8b1 -> 0x1800f8e50 -> 0x1800f8ed0` Mono-input 3D surround gain
    /// downmixed to mono (`0.5 * (L + R)`, `A3b-O5-1`).
    #[inline]
    fn mono_gain_3d(&self, azimuth_3d: f32, extent_deg: f32) -> f32 {
        let lr = fmod_pan_mono_to_stereo_gains(
            azimuth_3d,
            extent_deg,
            self.enabled_speakers,
            self.surround_speaker_mode,
        );
        0.5 * (lr[0] + lr[1])
    }

    #[inline]
    fn eval_mono_gain(&self, distance_m: f32, azimuth_3d: f32) -> f32 {
        let m2d = self.matrix_2d();
        let g2d_mono = 0.5 * (m2d[0][0] + m2d[0][1] + m2d[1][0] + m2d[1][1]);
        let (g2d, g3d, ext_deg) = self.gains_and_extent(distance_m);
        let g3d_mono = if g3d > 0.0 {
            self.mono_gain_3d(azimuth_3d, ext_deg)
        } else {
            0.0
        };
        g2d_mono * g2d + g3d_mono * g3d
    }
}

#[derive(Debug, Clone)]
struct StereoPanState {
    base: PanBaseParams,
    curves: Vec<(u32, FmodBoundCurve)>,
    matrix_2d: [[f32; 2]; 2],
    matrix_3d: [[f32; 2]; 2],
    gain_2d: f32,
    gain_3d: f32,
    cur_mode: i32,
    active_3d_pan: bool,
}

#[derive(Debug, Clone)]
struct StereoLinkedCompressor {
    sr64: f64,
    thresh_sq: f64,
    gain_exp: f64,
    att_a: f64,
    rel_a: f64,
    makeup: f32,
    env1: f64,
    env2: f64,
    base_vals: [f32; 5],
    last_vals: [f32; 5],
    curves: Vec<(u32, FmodBoundCurve)>,
}

#[derive(Debug, Clone)]
struct StereoLinkedLimiter {
    sr64: f64,
    ceiling: f64,
    max_gain: f64,
    decay: f64,
    env: f64,
    base_vals: [f32; 3],
    last_vals: [f32; 3],
    curves: Vec<(u32, FmodBoundCurve)>,
}

#[derive(Debug, Clone)]
enum StereoDspSegment {
    DualMono {
        left: BusDspChain,
        right: BusDspChain,
    },
    /// Exact `fmod.dll!0x180056b20..0x180056e6f` Linked stereo compressor (`x2 = l^2 + r^2`, `A3b-O2-5`).
    Compressor(Box<StereoLinkedCompressor>),
    /// Exact `fmod.dll!0x180072050..0x180072107` Linked stereo peak limiter (`max(|L|, |R|)`, `A3b-O3-2`).
    Limiter(Box<StereoLinkedLimiter>),
    Convolution(Box<StereoPartitionedConvolver>),
    ChannelMix {
        matrix: [[f32; 2]; 2],
        output_grouping: i32,
        output_ch: [i32; 2],
        base_gain_db: [f32; 8],
        last_gain_db: [f32; 8],
        curves: Vec<(u32, FmodBoundCurve)>,
    },
    Pan(Box<StereoPanState>),
}

/// Stereo bus DSP chain combining dual-mono effect segments (with 23-sample Freeverb stereo spread
/// on `SfxReverb`), native stereo UPOLS convolution reverb stages, and stereo `ChannelMix` (`33`)
/// gain/routing matrices (`0` RT heap allocations).
#[derive(Debug, Clone, Default)]
pub struct StereoBusDspChain {
    defs: Vec<FmodBusEffect>,
    built_sr: f32,
    segments: Vec<StereoDspSegment>,
}

impl StereoBusDspChain {
    pub fn from_effects_for_sr(effects: &[FmodBusEffect], sample_rate: f32) -> Self {
        let mut chain = Self {
            defs: effects.to_vec(),
            built_sr: 0.0,
            segments: Vec::new(),
        };
        if !effects.is_empty() {
            chain.prepare(sample_rate);
        }
        chain
    }

    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        if !self.defs.is_empty() && (self.built_sr - sr).abs() > 0.5 {
            self.rebuild_for_sr(sr);
        } else if self.defs.is_empty() {
            self.built_sr = sr;
        }
    }

    fn flush_pending_dual_mono(&mut self, pending: &mut Vec<FmodBusEffect>, sr: f32) {
        if pending.is_empty() {
            return;
        }
        let left = BusDspChain::from_effects_for_sr_with_spread(pending, sr, 0);
        // Classic Freeverb 23-sample right-channel spread for decorrelated stereo `SfxReverb`.
        let right = BusDspChain::from_effects_for_sr_with_spread(pending, sr, 23);
        if !left.stages.is_empty() {
            self.segments.push(StereoDspSegment::DualMono { left, right });
        }
        pending.clear();
    }

    fn rebuild_for_sr(&mut self, sr: f32) {
        self.built_sr = sr;
        self.segments.clear();
        let mut pending: Vec<FmodBusEffect> = Vec::new();
        let defs = self.defs.clone();
        let mut idx = 0usize;
        while idx < defs.len() {
            let eff = &defs[idx];
            if eff.bypassed {
                idx += 1;
                continue;
            }
            match &eff.kind {
                FmodDspEffectKind::ConvolutionReverb {
                    ir,
                    wet_db,
                    dry_db,
                    linked,
                    wet_db_curves,
                    ..
                } => {
                    let wet_clamped = sanitize_f32(*wet_db, 0.0).clamp(-80.0, 10.0);
                    let dry_clamped = sanitize_f32(*dry_db, -80.0).clamp(-80.0, 10.0);
                    let wet_possible = wet_clamped > -79.5 || !wet_db_curves.is_empty();
                    if let Some(ir_data) = ir {
                        // `A3b-O1-7`: Fold trailing surround `ChannelMix` (`gain_db[0..8]`) into multi-channel
                        // `ConvolutionReverb` even when `dry_clamped > -79.5` (scaling dry stereo by `g[0..2]`
                        // and wet multi-channel IR by `g[0..8]`), including `output_grouping = 7` (7.1.4).
                        let mut folded_ch_gains: Option<[f32; 8]> = None;
                        let mut consumed_next_cm = None;
                        if ir_data.channels > 2 {
                            for (next_i, next_eff) in defs.iter().enumerate().skip(idx + 1) {
                                if next_eff.bypassed {
                                    continue;
                                }
                                if let FmodDspEffectKind::ChannelMix {
                                    output_grouping,
                                    gain_db,
                                    output_ch,
                                } = &next_eff.kind
                                    && next_eff.param_curves.is_empty()
                                    && matches!(*output_grouping, 0 | 3 | 4 | 5 | 7)
                                    && *output_ch == [0, 1]
                                    && gain_db.iter().any(|&d| d.is_finite() && d.abs() > 1e-4)
                                {
                                    let mut g = [1.0f32; 8];
                                    for k in 0..8 {
                                        g[k] = db_to_lin(
                                            sanitize_f32(gain_db[k], 0.0).clamp(-80.0, 10.0),
                                        );
                                    }
                                    folded_ch_gains = Some(g);
                                    consumed_next_cm = Some(next_i);
                                }
                                break;
                            }
                        }
                        if wet_possible
                            && let Some(conv) = StereoPartitionedConvolver::new_with_channel_gains(
                                ir_data,
                                sr,
                                wet_clamped,
                                dry_clamped,
                                *linked,
                                wet_db_curves,
                                folded_ch_gains.as_ref(),
                            )
                        {
                            self.flush_pending_dual_mono(&mut pending, sr);
                            self.segments
                                .push(StereoDspSegment::Convolution(Box::new(conv)));
                            idx = consumed_next_cm.map_or(idx + 1, |ci| ci + 1);
                            continue;
                        }
                    }
                    // Exact `fmod.dll!0x1800f5b0d..0x1800f5c5c` (`A3b-O4-5`): when `linked == true`
                    // and `wet_possible` (`wet_db > -79.5` or `pid=1001` curves) with empty/no IR,
                    // FMOD skips UPOLS yet still mono-sums stereo `(L, R) -> FRAC_1_SQRT_2*(L+R)*dry`.
                    if *linked && wet_possible {
                        let dry_gain = if dry_clamped <= -79.5 {
                            0.0
                        } else {
                            db_to_lin(dry_clamped)
                        };
                        let k = dry_gain * std::f32::consts::FRAC_1_SQRT_2;
                        self.flush_pending_dual_mono(&mut pending, sr);
                        self.segments.push(StereoDspSegment::ChannelMix {
                            matrix: [[k, k], [k, k]],
                            output_grouping: 0,
                            output_ch: [0, 1],
                            base_gain_db: [0.0; 8],
                            last_gain_db: [0.0; 8],
                            curves: Vec::new(),
                        });
                        idx += 1;
                        continue;
                    }
                }
                FmodDspEffectKind::Compressor {
                    threshold_db,
                    ratio,
                    attack_ms,
                    release_ms,
                    gain_makeup_db,
                    linked: true,
                } => {
                    let sr64 = f64::from(sr);
                    let th = sanitize_f32(*threshold_db, 0.0).clamp(-60.0, 0.0);
                    let ra = sanitize_f32(*ratio, 2.5).clamp(1.0, 50.0);
                    let at = sanitize_f32(*attack_ms, 20.0).clamp(0.1, 500.0);
                    let rl = sanitize_f32(*release_ms, 200.0).clamp(10.0, 5000.0);
                    let mk = sanitize_f32(*gain_makeup_db, 0.0).clamp(-30.0, 30.0);
                    let base_vals = [th, ra, at, rl, mk];
                    self.flush_pending_dual_mono(&mut pending, sr);
                    self.segments.push(StereoDspSegment::Compressor(Box::new(
                        StereoLinkedCompressor {
                            sr64,
                            thresh_sq: 10.0f64.powf(f64::from(th) * 0.1).max(1e-12),
                            gain_exp: 0.5 / f64::from(ra) - 0.5,
                            att_a: fmod_compressor_coef(at, sr64),
                            rel_a: fmod_compressor_coef(rl, sr64),
                            makeup: db_to_lin(mk),
                            env1: 0.0,
                            env2: 0.0,
                            base_vals,
                            last_vals: base_vals,
                            curves: eff.param_curves.clone(),
                        },
                    )));
                    idx += 1;
                    continue;
                }
                FmodDspEffectKind::Limiter {
                    release_ms,
                    ceiling_db,
                    max_gain_db,
                    linked: true,
                } => {
                    let sr64 = f64::from(sr);
                    let rl = sanitize_f32(*release_ms, 10.0).clamp(0.0, 1000.0);
                    let cl = sanitize_f32(*ceiling_db, 0.0).clamp(-12.0, 0.0);
                    let mg = sanitize_f32(*max_gain_db, 0.0).clamp(0.0, 12.0);
                    let base_vals = [rl, cl, mg];
                    self.flush_pending_dual_mono(&mut pending, sr);
                    self.segments
                        .push(StereoDspSegment::Limiter(Box::new(StereoLinkedLimiter {
                            sr64,
                            ceiling: f64::from(db_to_lin(cl).max(1e-4)),
                            max_gain: f64::from(db_to_lin(mg)),
                            decay: fmod_limiter_decay(rl, sr64),
                            env: 1.0,
                            base_vals,
                            last_vals: base_vals,
                            curves: eff.param_curves.clone(),
                        })));
                    idx += 1;
                    continue;
                }
                FmodDspEffectKind::ChannelMix {
                    output_grouping,
                    gain_db,
                    output_ch,
                } => {
                    let has_autom = !eff.param_curves.is_empty();
                    let matrix = build_channel_mix_stereo_matrix(
                        *output_grouping,
                        gain_db,
                        *output_ch,
                    );
                    if !is_identity_2x2(&matrix) || has_autom {
                        self.flush_pending_dual_mono(&mut pending, sr);
                        self.segments.push(StereoDspSegment::ChannelMix {
                            matrix,
                            output_grouping: *output_grouping,
                            output_ch: *output_ch,
                            base_gain_db: *gain_db,
                            last_gain_db: *gain_db,
                            curves: eff.param_curves.clone(),
                        });
                    }
                    idx += 1;
                    continue;
                }
                FmodDspEffectKind::Pan {
                    mode,
                    stereo_position,
                    surround_direction,
                    surround_extent,
                    surround_rotation,
                    surround_lfe_level,
                    stereo_surround_mode,
                    stereo_separation,
                    stereo_axis,
                    enabled_speakers,
                    rolloff,
                    min_distance,
                    max_distance,
                    extent_mode,
                    sound_size,
                    min_extent,
                    pan_blend,
                    surround_speaker_mode,
                } => {
                    let base = PanBaseParams {
                        mode: *mode,
                        stereo_position: *stereo_position,
                        surround_direction: *surround_direction,
                        surround_extent: *surround_extent,
                        surround_rotation: *surround_rotation,
                        surround_lfe_level: *surround_lfe_level,
                        stereo_surround_mode: *stereo_surround_mode,
                        stereo_separation: *stereo_separation,
                        stereo_axis: *stereo_axis,
                        enabled_speakers: *enabled_speakers,
                        rolloff: *rolloff,
                        min_distance: *min_distance,
                        max_distance: *max_distance,
                        extent_mode: *extent_mode,
                        sound_size: *sound_size,
                        min_extent: *min_extent,
                        pan_blend: sanitize_f32(*pan_blend, 1.0).clamp(0.0, 1.0),
                        surround_speaker_mode: *surround_speaker_mode,
                    };
                    let m2d = base.matrix_2d();
                    let uses_3d = base.mode == 2 && base.pan_blend > 0.0;
                    let has_autom = !eff.param_curves.is_empty();
                    if uses_3d || !is_identity_2x2(&m2d) || has_autom {
                        let (g2d, g3d, ext_deg) = base.gains_and_extent(0.0);
                        let m3d = base.matrix_3d(0.0, ext_deg);
                        let cur_mode = base.mode;
                        self.flush_pending_dual_mono(&mut pending, sr);
                        self.segments
                            .push(StereoDspSegment::Pan(Box::new(StereoPanState {
                                base,
                                curves: eff.param_curves.clone(),
                                matrix_2d: m2d,
                                matrix_3d: m3d,
                                gain_2d: g2d,
                                gain_3d: g3d,
                                cur_mode,
                                active_3d_pan: uses_3d,
                            })));
                    }
                    idx += 1;
                    continue;
                }
                _ => {}
            }
            pending.push(eff.clone());
            idx += 1;
        }
        self.flush_pending_dual_mono(&mut pending, sr);
    }

    pub fn reset(&mut self) {
        for seg in &mut self.segments {
            match seg {
                StereoDspSegment::DualMono { left, right } => {
                    left.reset();
                    right.reset();
                }
                StereoDspSegment::Compressor(c) => {
                    c.env1 = 0.0;
                    c.env2 = 0.0;
                    // `A3b-O5-4`: restore automated params & dirty-check cache to baseline.
                    c.last_vals = c.base_vals;
                    c.thresh_sq = 10.0f64.powf(f64::from(c.base_vals[0]) * 0.1).max(1e-12);
                    c.gain_exp = 0.5 / f64::from(c.base_vals[1]) - 0.5;
                    c.att_a = fmod_compressor_coef(c.base_vals[2], c.sr64);
                    c.rel_a = fmod_compressor_coef(c.base_vals[3], c.sr64);
                    c.makeup = db_to_lin(c.base_vals[4]);
                }
                StereoDspSegment::Limiter(lim) => {
                    lim.env = 1.0;
                    // `A3b-O5-4`: restore automated params & dirty-check cache to baseline.
                    lim.last_vals = lim.base_vals;
                    lim.decay = fmod_limiter_decay(lim.base_vals[0], lim.sr64);
                    lim.ceiling = f64::from(db_to_lin(lim.base_vals[1]).max(1e-4));
                    lim.max_gain = f64::from(db_to_lin(lim.base_vals[2]));
                }
                StereoDspSegment::Convolution(conv) => conv.reset(),
                StereoDspSegment::ChannelMix {
                    matrix,
                    output_grouping,
                    output_ch,
                    base_gain_db,
                    last_gain_db,
                    curves,
                } => {
                    // `A3b-O5-4`: restore automated ChannelMix matrix & cache to baseline
                    // (preserve synthetic static matrices when `curves.is_empty()`).
                    if !curves.is_empty() {
                        *last_gain_db = *base_gain_db;
                        *matrix = build_channel_mix_stereo_matrix(
                            *output_grouping,
                            base_gain_db,
                            *output_ch,
                        );
                    }
                }
                StereoDspSegment::Pan(pan) => {
                    pan.cur_mode = pan.base.mode;
                    pan.active_3d_pan = pan.base.mode == 2 && pan.base.pan_blend > 0.0;
                    pan.matrix_2d = pan.base.matrix_2d();
                    let (g2d, g3d, ext_deg) = pan.base.gains_and_extent(0.0);
                    pan.gain_2d = g2d;
                    pan.gain_3d = g3d;
                    pan.matrix_3d = pan.base.matrix_3d(0.0, ext_deg);
                }
            }
        }
    }

    pub fn update_params(&mut self, eval_param: impl Fn(&str) -> f32) {
        for seg in &mut self.segments {
            match seg {
                StereoDspSegment::DualMono { left, right } => {
                    left.update_params(&eval_param);
                    right.update_params(&eval_param);
                }
                StereoDspSegment::Compressor(c) => {
                    if !c.curves.is_empty() {
                        let th = eval_pid_db(&c.curves, 1000, c.base_vals[0], &eval_param)
                            .clamp(-60.0, 0.0);
                        let ra = eval_pid_last(&c.curves, 1001, c.base_vals[1], &eval_param)
                            .clamp(1.0, 50.0);
                        let at = eval_pid_last(&c.curves, 1002, c.base_vals[2], &eval_param)
                            .clamp(0.1, 500.0);
                        let rl = eval_pid_last(&c.curves, 1003, c.base_vals[3], &eval_param)
                            .clamp(10.0, 5000.0);
                        let mk = eval_pid_db(&c.curves, 1004, c.base_vals[4], &eval_param)
                            .clamp(-30.0, 30.0);
                        let cur = [th, ra, at, rl, mk];
                        if (cur[0] - c.last_vals[0]).abs() > 0.02
                            || (cur[1] - c.last_vals[1]).abs() > 1e-3
                            || (cur[2] - c.last_vals[2]).abs() > 1e-2
                            || (cur[3] - c.last_vals[3]).abs() > 1e-2
                            || (cur[4] - c.last_vals[4]).abs() > 0.02
                        {
                            c.last_vals = cur;
                            c.thresh_sq = 10.0f64.powf(f64::from(th) * 0.1).max(1e-12);
                            c.gain_exp = 0.5 / f64::from(ra) - 0.5;
                            c.att_a = fmod_compressor_coef(at, c.sr64);
                            c.rel_a = fmod_compressor_coef(rl, c.sr64);
                            c.makeup = db_to_lin(mk);
                        }
                    }
                }
                StereoDspSegment::Convolution(conv) => conv.update_params(&eval_param),
                StereoDspSegment::Limiter(lim) => {
                    if !lim.curves.is_empty() {
                        let rl = eval_pid_last(&lim.curves, 1000, lim.base_vals[0], &eval_param)
                            .clamp(0.0, 1000.0);
                        let cl = eval_pid_db(&lim.curves, 1001, lim.base_vals[1], &eval_param)
                            .clamp(-12.0, 0.0);
                        let mg = eval_pid_db(&lim.curves, 1002, lim.base_vals[2], &eval_param)
                            .clamp(0.0, 12.0);
                        let cur = [rl, cl, mg];
                        if (cur[0] - lim.last_vals[0]).abs() > 1e-2
                            || (cur[1] - lim.last_vals[1]).abs() > 0.02
                            || (cur[2] - lim.last_vals[2]).abs() > 0.02
                        {
                            lim.last_vals = cur;
                            lim.decay = fmod_limiter_decay(rl, lim.sr64);
                            lim.ceiling = f64::from(db_to_lin(cl).max(1e-4));
                            lim.max_gain = f64::from(db_to_lin(mg));
                        }
                    }
                }
                StereoDspSegment::ChannelMix {
                    matrix,
                    output_grouping,
                    output_ch,
                    base_gain_db,
                    last_gain_db,
                    curves,
                } => {
                    if !curves.is_empty() {
                        let mut changed = false;
                        let mut cur = *base_gain_db;
                        for ch in 0..8 {
                            let v = eval_pid_db(
                                curves,
                                1001 + ch as u32,
                                base_gain_db[ch],
                                &eval_param,
                            )
                            .clamp(-80.0, 10.0);
                            cur[ch] = v;
                            if (v - last_gain_db[ch]).abs() > 0.02 {
                                changed = true;
                            }
                        }
                        if changed {
                            *last_gain_db = cur;
                            *matrix =
                                build_channel_mix_stereo_matrix(*output_grouping, &cur, *output_ch);
                        }
                    }
                }
                StereoDspSegment::Pan(pan) => {
                    let cur = pan.base.eval_automated(&pan.curves, &eval_param);
                    pan.cur_mode = cur.mode;
                    pan.active_3d_pan = cur.mode == 2 && cur.pan_blend > 0.0;
                    if !pan.curves.is_empty() {
                        pan.matrix_2d = cur.matrix_2d();
                    }
                    let dist = eval_param("distance");
                    let az = eval_param("azimuth");
                    let (g2d, g3d, ext_deg) = cur.gains_and_extent(dist);
                    pan.gain_2d = g2d;
                    pan.gain_3d = g3d;
                    if g3d > 0.0 {
                        pan.matrix_3d = cur.matrix_3d(az, ext_deg);
                    }
                }
            }
        }
    }

    /// True iff any segment in this stereo chain currently evaluates as an active 3D surround
    /// `Pan` (`mode == 2 && pan_blend > 0.0`, `R1-A3b-4`).
    #[must_use]
    pub fn has_active_3d_pan(&self) -> bool {
        self.segments.iter().any(|seg| match seg {
            StereoDspSegment::Pan(p) => p.active_3d_pan,
            StereoDspSegment::DualMono { left, right } => {
                left.has_active_3d_pan() || right.has_active_3d_pan()
            }
            _ => false,
        })
    }

    /// True iff this stereo chain contains an active `FMOD_DSP_PAN_MODE_MONO` (`mode == 0`) panner
    /// (`fmodstudio.dll!0x1800649f6`, `R1-A3b-2`) that collapses stereo output to centered mono.
    #[must_use]
    pub fn has_mono_output_pan(&self) -> bool {
        self.segments
            .iter()
            .any(|seg| matches!(seg, StereoDspSegment::Pan(p) if p.cur_mode == 0))
    }

    pub fn stage_count(&self) -> usize {
        self.segments
            .iter()
            .map(|seg| match seg {
                StereoDspSegment::DualMono { left, .. } => left.stage_count(),
                StereoDspSegment::Compressor(_)
                | StereoDspSegment::Limiter(_)
                | StereoDspSegment::Convolution(_)
                | StereoDspSegment::ChannelMix { .. }
                | StereoDspSegment::Pan { .. } => 1,
            })
            .sum()
    }

    pub fn has_stateful_stages(&self) -> bool {
        self.segments.iter().any(|seg| match seg {
            StereoDspSegment::DualMono { left, .. } => left.has_stateful_stages(),
            StereoDspSegment::Compressor(_)
            | StereoDspSegment::Limiter(_)
            | StereoDspSegment::Convolution(_) => true,
            StereoDspSegment::ChannelMix { .. } | StereoDspSegment::Pan { .. } => false,
        })
    }

    pub fn ringout_samples(&self) -> usize {
        if self.segments.is_empty() {
            return 0;
        }
        let sr = normalize_sample_rate(self.built_sr);
        let max_chain = (f64::from(sr) * 30.0).ceil() as usize;
        self.segments
            .iter()
            .fold(0usize, |acc, seg| {
                let s = match seg {
                    StereoDspSegment::DualMono { left, .. } => left.ringout_samples(),
                    StereoDspSegment::Convolution(conv) => conv.ringout_samples(),
                    StereoDspSegment::Compressor(_)
                    | StereoDspSegment::Limiter(_)
                    | StereoDspSegment::ChannelMix { .. }
                    | StereoDspSegment::Pan { .. } => 0,
                };
                acc.saturating_add(s)
            })
            .min(max_chain)
    }

    pub fn max_delay_samples(&self) -> usize {
        self.segments
            .iter()
            .map(|seg| match seg {
                StereoDspSegment::DualMono { left, .. } => left.max_delay_samples(),
                StereoDspSegment::Convolution(conv) => conv.block_size(),
                StereoDspSegment::Compressor(_)
                | StereoDspSegment::Limiter(_)
                | StereoDspSegment::ChannelMix { .. }
                | StereoDspSegment::Pan { .. } => 0,
            })
            .sum()
    }

    #[inline]
    pub fn process_stereo(&mut self, l: f32, r: f32, sample_rate: f32) -> (f32, f32) {
        self.process_stereo_with_state_activity(l, r, sample_rate).0
    }

    #[inline]
    pub fn process_stereo_with_state_activity(
        &mut self,
        l: f32,
        r: f32,
        sample_rate: f32,
    ) -> ((f32, f32), f32) {
        if self.defs.is_empty() {
            let sl = if l.is_finite() { l } else { 0.0 };
            let sr = if r.is_finite() { r } else { 0.0 };
            return ((sl, sr), 0.0);
        }
        let sr = normalize_sample_rate(sample_rate);
        if (self.built_sr - sr).abs() > 0.5 {
            self.rebuild_for_sr(sr);
        }
        let mut xl = if l.is_finite() { l } else { 0.0 };
        let mut xr = if r.is_finite() { r } else { 0.0 };
        let mut peak = 0.0f32;
        for seg in &mut self.segments {
            match seg {
                StereoDspSegment::DualMono { left, right } => {
                    let (ol, pl) = left.process_with_state_activity(xl, sr);
                    let (or, pr) = right.process_with_state_activity(xr, sr);
                    xl = ol;
                    xr = or;
                    peak = peak.max(pl).max(pr);
                }
                StereoDspSegment::Compressor(c) => {
                    // Exact `fmod.dll!0x180056b20..0x180056e6f`: Linked stereo `x2 = xl^2 + xr^2`.
                    let lf = f64::from(xl);
                    let rf = f64::from(xr);
                    let x2 = lf * lf + rf * rf;
                    let coef = if x2 > c.env2 { c.att_a } else { c.rel_a };
                    let n1 = c.env1 + (x2 - c.env1) * coef;
                    c.env1 = if n1.is_finite() && n1 >= 1e-30 { n1 } else { 0.0 };
                    let n2 = c.env2 + (c.env1 - c.env2) * coef;
                    c.env2 = if n2.is_finite() && n2 >= 1e-30 { n2 } else { 0.0 };
                    let gain = if c.env2 > c.thresh_sq {
                        (c.env2 / c.thresh_sq).powf(c.gain_exp) as f32
                    } else {
                        1.0
                    };
                    peak = peak.max((1.0 - gain).abs() * 1e-2);
                    let total = gain * c.makeup;
                    xl *= total;
                    xr *= total;
                }
                StereoDspSegment::Limiter(lim) => {
                    // Exact `fmod.dll!0x180072050..0x18007206b` + `0x180072287..0x1800722f8`
                    // (`A3b-O3-2`, `R1-A3b-2`): when `linked == true`, FMOD decays `env[0]` once
                    // per sample, then updates `env[0] = max(env[0], |in[ch]|)` and limits `ch`
                    // sequentially (`L` then `R`) without lookahead from `R` onto `L`.
                    let dec = lim.env * lim.decay;
                    let mut env = if dec.is_finite() && dec >= 1e-25 {
                        dec
                    } else {
                        0.0
                    };
                    let mag_l = f64::from(xl.abs());
                    if mag_l > env {
                        env = mag_l;
                    }
                    let gain_l = if env > 1e-12 {
                        (lim.ceiling / env).min(lim.max_gain)
                    } else {
                        lim.max_gain
                    };
                    xl *= gain_l as f32;

                    let mag_r = f64::from(xr.abs());
                    if mag_r > env {
                        env = mag_r;
                    }
                    let gain_r = if env > 1e-12 {
                        (lim.ceiling / env).min(lim.max_gain)
                    } else {
                        lim.max_gain
                    };
                    xr *= gain_r as f32;

                    lim.env = if env >= 1e-25 { env } else { 0.0 };
                    let min_g = gain_l.min(gain_r);
                    let red = ((1.0 - min_g / lim.max_gain.max(1e-6)).abs() as f32) * 1e-2;
                    peak = peak.max(red);
                }
                StereoDspSegment::Convolution(conv) => {
                    let ((ol, or), wet_act) = conv.process_stereo_with_activity(xl, xr);
                    xl = ol;
                    xr = or;
                    peak = peak.max(wet_act).max(ol.abs()).max(or.abs());
                }
                StereoDspSegment::ChannelMix { matrix, .. } => {
                    let nl = matrix[0][0] * xl + matrix[0][1] * xr;
                    let nr = matrix[1][0] * xl + matrix[1][1] * xr;
                    xl = if nl.is_finite() { nl } else { 0.0 };
                    xr = if nr.is_finite() { nr } else { 0.0 };
                }
                StereoDspSegment::Pan(pan) => {
                    let m = &pan.matrix_2d;
                    let l2d = (m[0][0] * xl + m[0][1] * xr) * pan.gain_2d;
                    let r2d = (m[1][0] * xl + m[1][1] * xr) * pan.gain_2d;
                    let (nl, nr) = if pan.gain_3d > 0.0 {
                        let m3 = &pan.matrix_3d;
                        (
                            l2d + (m3[0][0] * xl + m3[0][1] * xr) * pan.gain_3d,
                            r2d + (m3[1][0] * xl + m3[1][1] * xr) * pan.gain_3d,
                        )
                    } else {
                        (l2d, r2d)
                    };
                    xl = if nl.is_finite() { nl } else { 0.0 };
                    xr = if nr.is_finite() { nr } else { 0.0 };
                }
            }
        }
        ((xl, xr), peak)
    }
}

/// Authentic retail `CDXRain` 2-pole impulse resonator & 3-channel 300 Hz cabin lowpass
/// (`RBR!0x004d1cb0`, `0x004d17e0`, `0x004b7b90`, `0x004b76a0`), stepped at native `44,100 Hz`
/// with linear interpolation for rate-invariant timbre across `44.1 / 48 / 96 / 192 kHz` and
/// strictly zero RT heap allocations.
///
/// Provenance: rbr_sse_non4gb:0x004d1cb0, rbr_sse_non4gb:0x004d17e0, rbr_sse_non4gb:0x004b7b90, rbr_sse_non4gb:0x004b76a0
#[derive(Debug, Clone, Copy)]
pub struct ProceduralRainSynth {
    /// MSVC LCG state matching retail `rand()` (`0..=32767`).
    rng: u32,
    /// Resonator pole states (`s0`, `s1`) and decaying excitation (`exc`, `e_amp`, `e_sub`).
    s0: f32,
    s1: f32,
    exc: f32,
    e_amp: f32,
    e_sub: f32,
    /// Remaining native `44,100 Hz` samples in the current raindrop impulse segment.
    drop_rem: i32,
    /// Alternating impulse polarity (`pos & 1` in `RBR!0x004b7b90`).
    pos_parity: bool,
    /// Current segment gains: `g0 = g1 = r * 0.125`, `g2 = (rand % 100) * 0.01`.
    g01: f32,
    g2: f32,
    /// Native `44,100 Hz` fractional phase accumulator & linear-interpolation stereo endpoints.
    phase_44k: f64,
    prev_l: f32,
    cur_l: f32,
    prev_r: f32,
    cur_r: f32,
    /// Retail 3-channel `300 Hz` bilinear low-pass filters (`Ch0=L`, `Ch1=R`, `Ch2=Roof`) at `44,100 Hz`.
    lp_ch: [RetailInteriorLp; 3],
    smooth_gain: f32,
}

impl Default for ProceduralRainSynth {
    fn default() -> Self {
        Self {
            rng: 0x6D2B_79F5,
            s0: 0.0,
            s1: 0.0,
            exc: 0.0,
            e_amp: 0.0,
            e_sub: 0.0,
            drop_rem: 0,
            pos_parity: false,
            g01: 0.0,
            g2: 0.0,
            phase_44k: 0.0,
            prev_l: 0.0,
            cur_l: 0.0,
            prev_r: 0.0,
            cur_r: 0.0,
            lp_ch: [RetailInteriorLp::new(44_100.0, 300.0); 3],
            smooth_gain: 0.0,
        }
    }
}

impl ProceduralRainSynth {
    const NATIVE_SR: f64 = 44_100.0;
    /// Retail `f = 0.8f` (`0x3f4ccccd`, `RBR!0x004d1cb0` -> `0x004b7650`; note retail `0x004b76a0`
    /// uses `f` rather than dead `fb` at `[esi+0x68]`).
    const RESONATOR_F: f32 = 0.8;
    const EXCIT_DECAY: f32 = 0.9;
    /// Q8.24 `i32` (`>> 8` -> `i16`) to unity float normalization (`1 / (256 * 32768)`).
    const Q8_24_NORM: f32 = 1.0 / 8_388_608.0;

    #[inline]
    fn next_rand15(&mut self) -> u32 {
        self.rng = self.rng.wrapping_mul(214_013).wrapping_add(2_531_011);
        (self.rng >> 16) & 0x7FFF
    }

    /// Pre-prepares the 3 native `44,100 Hz` `300 Hz` bilinear low-pass filters off the RT thread.
    pub fn prepare(&mut self, _sample_rate: f32) {
        for lp in &mut self.lp_ch {
            lp.prepare(44_100.0, 300.0);
        }
    }

    /// Resets resonator state, drop timer, and filter memories (e.g. on stage restart).
    pub fn reset(&mut self) {
        self.rng = 0x6D2B_79F5;
        self.s0 = 0.0;
        self.s1 = 0.0;
        self.exc = 0.0;
        self.e_amp = 0.0;
        self.e_sub = 0.0;
        self.drop_rem = 0;
        self.pos_parity = false;
        self.g01 = 0.0;
        self.g2 = 0.0;
        self.phase_44k = 0.0;
        self.prev_l = 0.0;
        self.cur_l = 0.0;
        self.prev_r = 0.0;
        self.cur_r = 0.0;
        for lp in &mut self.lp_ch {
            lp.reset();
        }
        self.smooth_gain = 0.0;
    }

    /// Returns true while either target rain or the release tail is still audible.
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.smooth_gain > 1e-5
    }

    /// Steps the exact retail `44,100 Hz` 2-pole impulse resonator (`RBR!0x004b7b90` + `0x004b76a0`
    /// + `0x004d17e0`) by one native sample, returning `(left, right)`.
    #[inline]
    fn step_44k_stereo(&mut self, drop_spacing_n: i32, interior_view: bool) -> (f32, f32) {
        if self.drop_rem <= 0 {
            let n = drop_spacing_n.clamp(1, 255) as u32;
            let r = self.next_rand15();
            let imp_mag = (r & 0x0FFF) as f32;
            let impulse = if self.pos_parity { imp_mag } else { -imp_mag };
            self.drop_rem = ((r % n) + n) as i32;
            self.g01 = (r as f32) * 0.125;
            self.g2 = ((self.next_rand15() % 100) as f32) * 0.01;
            self.e_amp = self.exc - impulse;
            self.e_sub = 1.0;
        }
        self.drop_rem -= 1;
        self.pos_parity = !self.pos_parity;

        // Exact `RBR!0x004b76a0` 2-pole resonator step (`f = 0.8`, decay `0.9`):
        let f = Self::RESONATOR_F;
        self.s0 += ((self.s0 - self.s1) * f + (self.exc - self.s0)) * f;
        self.s1 += (self.s0 - self.s1) * f;
        let out = self.s1;
        self.exc = (1.0 - self.e_sub) * self.e_amp;
        self.e_amp *= Self::EXCIT_DECAY;
        self.e_sub *= Self::EXCIT_DECAY;
        if !self.s0.is_finite() || !self.s1.is_finite() || !self.exc.is_finite() {
            self.s0 = 0.0;
            self.s1 = 0.0;
            self.exc = 0.0;
            self.e_amp = 0.0;
            self.e_sub = 0.0;
            return (0.0, 0.0);
        }

        // Convert retail Q8.24 channel outputs into normalized floats and run 3-ch 300 Hz LP.
        let ch01_in = (out * self.g01 * Self::Q8_24_NORM).clamp(-2.0, 2.0);
        let ch2_in = (out * self.g2 * Self::Q8_24_NORM).clamp(-2.0, 2.0);
        let y0 = self.lp_ch[0].process(ch01_in);
        let y1 = self.lp_ch[1].process(ch01_in);
        if interior_view {
            // Interior (`0x004d17e0`): Ch0/Ch1/Ch2 all 300 Hz LP at gain `1.0`.
            let y2 = self.lp_ch[2].process(ch2_in);
            (y0 + y2 * 0.5, y1 + y2 * 0.5)
        } else {
            // Exterior (`0x004d17e0`): Ch0/Ch1 300 Hz LP at gain `2.0`, Ch2 muted (`0 Hz`).
            self.lp_ch[2].reset();
            (y0 * 2.0, y1 * 2.0)
        }
    }

    /// Synthesizes one stereo pair `(left, right)` of retail 2-pole resonator rain ambience.
    #[inline]
    pub fn next_stereo_sample(
        &mut self,
        rain_intensity: f32,
        interior_view: bool,
        sample_rate: f32,
    ) -> (f32, f32) {
        let sr = normalize_sample_rate(sample_rate);
        let target = sanitize_f32(rain_intensity, 0.0).clamp(0.0, 1.0);
        let alpha_g = exp_smooth_coef(0.08, f64::from(sr));
        let next_g = self.smooth_gain + (target - self.smooth_gain) * alpha_g;
        self.smooth_gain = if next_g.is_finite() {
            next_g.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if self.smooth_gain < 1e-5 && target < 1e-5 {
            self.smooth_gain = 0.0;
            return (0.0, 0.0);
        }

        // Retail `RBR!0x004d17e0`: `p ∈ [0, 100]`, `N = clamp(((1 - min(1, p*0.01 + 0.5)) * 50 + 4), 1, 255)`.
        let p_norm = (self.smooth_gain + 0.5).min(1.0);
        let drop_spacing_n = (((1.0 - p_norm) * 50.0 + 4.0) as i32).clamp(1, 255);

        self.phase_44k += Self::NATIVE_SR / f64::from(sr);
        let mut steps = 0usize;
        while self.phase_44k >= 1.0 && steps < 8 {
            self.phase_44k -= 1.0;
            self.prev_l = self.cur_l;
            self.prev_r = self.cur_r;
            let (nl, nr) = self.step_44k_stereo(drop_spacing_n, interior_view);
            self.cur_l = nl;
            self.cur_r = nr;
            steps += 1;
        }
        if self.phase_44k >= 1.0 {
            self.phase_44k %= 1.0;
        }
        let frac = self.phase_44k as f32;
        let l = (self.prev_l + (self.cur_l - self.prev_l) * frac) * self.smooth_gain;
        let r = (self.prev_r + (self.cur_r - self.prev_r) * frac) * self.smooth_gain;
        (
            if l.is_finite() { l } else { 0.0 },
            if r.is_finite() { r } else { 0.0 },
        )
    }

    /// Synthesizes one mono sample of rain ambience + roof/windshield impacts (`0.5 * (L + R)`).
    #[inline]
    pub fn next_sample(&mut self, rain_intensity: f32, interior_view: bool, sample_rate: f32) -> f32 {
        let (l, r) = self.next_stereo_sample(rain_intensity, interior_view, sample_rate);
        0.5 * (l + r)
    }
}

/// Retail 1st-order bilinear Butterworth lowpass (`RBR!0x004dde60` / `0x004ddeb0`):
/// `omega = 2*pi*fc`, `a1 = (2*fs - omega)/(2*fs + omega)`, `b0 = b1 = omega/(2*fs + omega)`.
/// Used at `fc = 1000.0 Hz` to muffle exterior-origin gravel, impact, suspension, and ambient SFX
/// inside cockpit views (bypassed outside), with zero RT heap allocations.
#[derive(Debug, Clone, Copy)]
pub struct RetailInteriorLp {
    b0: f64,
    a1: f64,
    x_prev: f64,
    y_prev: f64,
    prepared_sr: f32,
    prepared_cutoff_hz: f32,
}

impl Default for RetailInteriorLp {
    fn default() -> Self {
        Self::new(48_000.0, 1000.0)
    }
}

impl RetailInteriorLp {
    #[must_use]
    pub fn new(sample_rate: f32, cutoff_hz: f32) -> Self {
        let mut lp = Self {
            b0: 1.0,
            a1: 0.0,
            x_prev: 0.0,
            y_prev: 0.0,
            prepared_sr: 0.0,
            prepared_cutoff_hz: 0.0,
        };
        lp.prepare(sample_rate, cutoff_hz);
        lp
    }

    pub fn prepare(&mut self, sample_rate: f32, cutoff_hz: f32) {
        let sr = normalize_sample_rate(sample_rate);
        let fc_f32 = sanitize_f32(cutoff_hz, 1000.0).clamp(50.0, sr * 0.45);
        if (self.prepared_sr - sr).abs() < 0.5 && (self.prepared_cutoff_hz - fc_f32).abs() < 0.5 {
            return;
        }
        let fs = f64::from(sr);
        let fc = f64::from(fc_f32);
        let omega = TAU * fc;
        let denom = 2.0 * fs + omega;
        self.b0 = omega / denom;
        self.a1 = (2.0 * fs - omega) / denom;
        self.prepared_sr = sr;
        self.prepared_cutoff_hz = fc_f32;
    }

    pub fn reset(&mut self) {
        self.x_prev = 0.0;
        self.y_prev = 0.0;
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let xf = if x.is_finite() { f64::from(x) } else { 0.0 };
        let y = self.b0 * (xf + self.x_prev) + self.a1 * self.y_prev;
        if y.is_finite() {
            self.x_prev = xf;
            self.y_prev = if y.abs() < 1e-30 { 0.0 } else { y };
            y as f32
        } else {
            self.x_prev = 0.0;
            self.y_prev = 0.0;
            0.0
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct BandpassSection {
    b0: f64,
    a1: f64,
    a2: f64,
    x1: f64,
    x2: f64,
    y1: f64,
    y2: f64,
}

impl BandpassSection {
    /// Exact retail `RBR!0x004dda80` Mode 1 10-band graphic EQ coefficients at 44.1 kHz
    /// (`rbr_sse_non4gb:0x007c5b50`, `(gamma, alpha, beta)` per band `31..16000 Hz`).
    /// Difference equation (`RBR!0x004ddc41..0x004ddc81`):
    /// `y[n] = alpha * (x[n] - x[n-2]) + beta * y[n-1] - gamma * y[n-2]`.
    const RETAIL_MODE1_44K1: [(f64, f64, f64); 10] = [
        (0.996_916, 0.001_542, 1.996_896),  //    31 Hz
        (0.993_841, 0.003_080, 1.993_763),  //    62 Hz
        (0.987_743, 0.006_129, 1.987_428),  //   125 Hz
        (0.975_221, 0.012_389, 1.973_968),  //   250 Hz
        (0.951_056, 0.024_472, 1.946_108),  //   500 Hz
        (0.904_508, 0.047_746, 1.885_211),  //  1000 Hz
        (0.817_790, 0.091_105, 1.744_488),  //  2000 Hz
        (0.668_572, 0.165_714, 1.404_859),  //  4000 Hz
        (0.448_613, 0.275_693, 0.605_187),  //  8000 Hz
        (0.242_012, 0.378_994, -0.808_471), // 16000 Hz
    ];

    /// Prepares one band of retail Mode 1 10-band Car EQ (`RBR!0x004dda80`, `0x007c5b50`),
    /// exact at `44100 Hz` and bilinearly bandwidth/frequency-scaled to arbitrary `sample_rate`
    /// while preserving exact unity (`0 dB`) peak response at center frequency.
    ///
    /// Provenance: rbr_sse_non4gb:0x004dda80
    fn prepare_retail_mode1(sample_rate: f32, band_idx: usize) -> Self {
        let sr = f64::from(normalize_sample_rate(sample_rate));
        let (gamma44, alpha44, beta44) = Self::RETAIL_MODE1_44K1[band_idx.min(9)];
        let (b0, a1, a2) = if (sr - 44_100.0).abs() < 1.0 {
            (alpha44, -beta44, gamma44)
        } else {
            let scale = 44_100.0 / sr;
            let cos_w44 = (beta44 / (1.0 + gamma44)).clamp(-1.0, 1.0);
            let w_sr = (cos_w44.acos() * scale).clamp(1e-4, std::f64::consts::PI * 0.92);
            let tan_half_bw44 = (1.0 - gamma44) / (1.0 + gamma44);
            let tan_half_bw_sr = (tan_half_bw44 * scale).clamp(1e-5, 4.0);
            let gamma = (1.0 - tan_half_bw_sr) / (1.0 + tan_half_bw_sr);
            let alpha = 0.5 * (1.0 - gamma);
            let beta = (1.0 + gamma) * w_sr.cos();
            (alpha, -beta, gamma)
        };
        Self {
            b0,
            a1,
            a2,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    fn reset(&mut self) {
        self.x1 = 0.0;
        self.x2 = 0.0;
        self.y1 = 0.0;
        self.y2 = 0.0;
    }

    #[inline]
    fn process(&mut self, x: f64) -> f64 {
        let y = self.b0 * (x - self.x2) - self.a1 * self.y1 - self.a2 * self.y2;
        if y.is_finite() {
            self.x2 = self.x1;
            self.x1 = x;
            self.y2 = self.y1;
            self.y1 = if y.abs() < 1e-30 { 0.0 } else { y };
            y
        } else {
            self.reset();
            0.0
        }
    }
}

/// Retail 10-band parallel car engine EQ (`audio.ini` `[OPTIONS::SOUNDS] EnableEQOnCars` +
/// `[EQ_NOLOAD::CAR1..CAR8]` / `[EQ_FULLLOAD::CAR1..CAR8]`, `RBR!0x004cebc0`, `0x004dda40`).
/// Fixed inline `[BandpassSection; 10]` state — zero RT heap allocations; active ONLY on stock
/// `.eng`/fallback `EngineSynth` when enabled in `audio.ini`.
#[derive(Debug, Clone)]
pub struct RetailCarTenBandEq {
    enabled: bool,
    noload: [f32; 10],
    fullload: [f32; 10],
    bands: [BandpassSection; 10],
    prepared_sr: f32,
}

impl Default for RetailCarTenBandEq {
    fn default() -> Self {
        let mut eq = Self {
            enabled: false,
            noload: [0.0; 10],
            fullload: [0.0; 10],
            bands: [BandpassSection::default(); 10],
            prepared_sr: 0.0,
        };
        eq.prepare(48_000.0);
        eq
    }
}

impl RetailCarTenBandEq {
    /// Center frequencies matching `audio.ini` `[EQ_*::CAR*]` keys (`31Hz..16KHz`).
    pub const BAND_HZ: [f32; 10] = [
        31.0, 62.0, 125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 16_000.0,
    ];

    pub fn configure(&mut self, enabled: bool, noload: [f32; 10], fullload: [f32; 10]) {
        self.enabled = enabled;
        for i in 0..10 {
            self.noload[i] = sanitize_f32(noload[i], 0.0).clamp(-1.0, 8.0);
            self.fullload[i] = sanitize_f32(fullload[i], 0.0).clamp(-1.0, 8.0);
        }
    }

    #[inline]
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// Prepares all 10 Mode 1 bandpass filters (`RBR!0x004dda80`, table `0x007c5b50`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004dda80
    pub fn prepare(&mut self, sample_rate: f32) {
        let sr = normalize_sample_rate(sample_rate);
        if (self.prepared_sr - sr).abs() < 0.5 {
            return;
        }
        for i in 0..10 {
            self.bands[i] = BandpassSection::prepare_retail_mode1(sr, i);
        }
        self.prepared_sr = sr;
    }

    pub fn reset(&mut self) {
        for b in &mut self.bands {
            b.reset();
        }
    }

    /// Evaluates the retail parallel 10-band engine EQ interpolated by `load` (`0.0..=1.0`),
    /// matching `RBR!0x004cecf3` + `0x004ddb90`:
    /// `y = 0.25 * x + sum_{i=0..10} ((lerp(noload[i], fullload[i], load) + 1.0) * bp_i(x))`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ddb90
    #[inline]
    pub fn process(&mut self, x: f32, load: f32) -> f32 {
        if !self.enabled {
            return x;
        }
        let xf = if x.is_finite() { f64::from(x) } else { 0.0 };
        let l = sanitize_f32(load, 0.0).clamp(0.0, 1.0);
        // `RBR!0x004ddbd5`: `sar eax, 0xa` gives `0.25 * x` dry floor (`-12 dB` when a band is cut to `-1.0`).
        let mut acc = 0.25 * xf;
        for i in 0..10 {
            let g = f64::from(self.noload[i] + (self.fullload[i] - self.noload[i]) * l) + 1.0;
            let bp = self.bands[i].process(xf);
            acc += g * bp;
        }
        let y = acc as f32;
        if y.is_finite() {
            y.clamp(-8.0, 8.0)
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn biquad_lowpass_dc_unity_and_nan_recovery() {
        let mut lp = Biquad::lowpass(96_000.0, 20.0, std::f32::consts::FRAC_1_SQRT_2);
        let mut y = 0.0f32;
        for _ in 0..30_000 {
            y = lp.process(1.0);
        }
        assert!((y - 1.0).abs() < 0.02, "expected ~unity DC at 96 kHz, got {y}");
        assert!(lp.process(f32::NAN).is_finite());
        for _ in 0..2000 {
            assert!(lp.process(0.5).is_finite());
        }
    }

    #[test]
    fn fader_limiter_and_dry_only_reverb_contracts() {
        let mut fader = BusDspChain::from_effects(&[FmodBusEffect {
            guid: rbr_formats::fmod_studio::FmodGuid::default(),
            dsp_type: 7,
            bypassed: false,
            kind: FmodDspEffectKind::Fader { gain_db: -24.0 },
            param_curves: Vec::new(),
        }]);
        assert!((fader.process(1.0, 48_000.0) - 0.063_095_73).abs() < 1e-4);

        let mut mute = BusDspChain::from_effects(&[FmodBusEffect {
            guid: rbr_formats::fmod_studio::FmodGuid::default(),
            dsp_type: 7,
            bypassed: false,
            kind: FmodDspEffectKind::Fader { gain_db: -80.0 },
            param_curves: Vec::new(),
        }]);
        assert_eq!(mute.process(1.0, 48_000.0), 0.0);

        let mut lim = BusDspChain::from_effects(&[FmodBusEffect {
            guid: rbr_formats::fmod_studio::FmodGuid::default(),
            dsp_type: 11,
            bypassed: false,
            kind: FmodDspEffectKind::Limiter {
                release_ms: 20.0,
                ceiling_db: -6.0,
                max_gain_db: 6.0,
                linked: false,
            },
            param_curves: Vec::new(),
        }]);
        let ceiling = 10.0f32.powf(-6.0 / 20.0);
        for _ in 0..64 {
            let y = lim.process(1.0, 48_000.0);
            assert!(y.is_finite() && y.abs() <= ceiling + 1e-4, "limiter exceeded ceiling: {y}");
        }

        // Audit B A-6: RetailInteriorLp::prepare updates coefficients when cutoff_hz changes at same sr.
        let mut lp = RetailInteriorLp::new(48_000.0, 1000.0);
        let y_1k = lp.process(1.0);
        lp.reset();
        lp.prepare(48_000.0, 4000.0);
        let y_4k = lp.process(1.0);
        assert!(
            y_4k > y_1k * 2.0,
            "A-6: prepare() at same sr with higher cutoff must recompute filter ({y_4k} vs {y_1k})"
        );
    }

    #[test]
    fn stage1b1_m4_car_10band_eq_0_25_dry_floor_and_prewarped_mode1_q() {
        // Retail `RBR!0x004ddb90` + `0x004cecf3` (`0x007c5b50`): `y = 0.25*x + sum((1.0+ini)*bp_i(x))`.
        // 1. All bands cut to `-1.0` (`gain[i] = 0.0`) leaves exact retail `0.25` (`-12 dB`) dry floor.
        let mut eq_all_cut = RetailCarTenBandEq::default();
        eq_all_cut.prepare(44_100.0);
        eq_all_cut.configure(true, [-1.0; 10], [-1.0; 10]);
        let mut e_in = 0.0f64;
        let mut e_all_cut = 0.0f64;
        for i in 0..4410 {
            let x = ((i as f32 / 44_100.0) * 1000.0 * std::f32::consts::TAU).sin();
            let y = eq_all_cut.process(x, 0.0);
            if i >= 1500 {
                e_in += f64::from(x * x);
                e_all_cut += f64::from(y * y);
            }
        }
        let ratio_all = (e_all_cut / e_in).sqrt();
        assert!(
            (ratio_all - 0.25).abs() < 1e-3,
            "M4: all bands -1.0 must yield exact retail 0.25 dry floor, got {ratio_all:.4}"
        );

        // 2. Cutting ONLY band 5 (1 kHz) to `-1.0` sets band 5 gain to `0.0` while keeping the
        //    `0.25` dry floor + adjacent 500 Hz / 2 kHz skirts (~0.70), never pre-fix ~0.00 notch!
        let mut eq = RetailCarTenBandEq::default();
        eq.prepare(44_100.0);
        let mut cut_1k = [0.0f32; 10];
        cut_1k[5] = -1.0;
        eq.configure(true, cut_1k, cut_1k);
        let mut e_out = 0.0f64;
        for i in 0..4410 {
            let x = ((i as f32 / 44_100.0) * 1000.0 * std::f32::consts::TAU).sin();
            let y = eq.process(x, 0.0);
            if i >= 1500 {
                e_out += f64::from(y * y);
            }
        }
        let ratio = (e_out / e_in).sqrt();
        assert!(
            (ratio - 0.703).abs() < 0.03,
            "M4: 1kHz band cut (-1.0) must match retail 0.25 dry + neighbor skirts (~0.703), got {ratio:.4}"
        );
    }

    #[test]
    fn stage1b1_l1_rain_exterior_applies_retail_300hz_1st_order_lp() {
        // Retail `RBR!0x004d1a34..0x004d1b45` (`E30Rain::Vf08`): both interior (`gain=1.0`) and
        // exterior (`gain=2.0`) run the 1st-order `300 Hz` `RetailInteriorLp` (`0x004dde60`),
        // so exterior rain must NOT pass unfiltered broadband noise (>2 kHz ZCR).
        let mut rain_ext = ProceduralRainSynth::default();
        let mut rain_int = ProceduralRainSynth::default();
        let sr = 48_000.0f32;
        let ext: Vec<f32> = (0..24_000).map(|_| rain_ext.next_sample(0.9, false, sr)).collect();
        let int: Vec<f32> = (0..24_000).map(|_| rain_int.next_sample(0.9, true, sr)).collect();
        let zcr_hz = |buf: &[f32]| -> f32 {
            let crossings = buf.windows(2).filter(|w| (w[0] >= 0.0) != (w[1] >= 0.0)).count();
            crossings as f32 * sr / (2.0 * buf.len().max(1) as f32)
        };
        let rms = |buf: &[f32]| -> f32 {
            (buf.iter().map(|&x| f64::from(x * x)).sum::<f64>() / buf.len().max(1) as f64).sqrt()
                as f32
        };
        let ext_zcr = zcr_hz(&ext[4800..]);
        let ext_rms = rms(&ext[4800..]);
        let int_rms = rms(&int[4800..]);
        assert!(
            ext_zcr < 1200.0,
            "L1: exterior rain must pass through retail 300 Hz 1st-order LP (expected ZCR < 1200 Hz, got {ext_zcr:.1} Hz)"
        );
        assert!(
            ext_rms > int_rms * 1.5 && int_rms > 0.003,
            "L1: exterior rain gain (2.0) must remain ~2x louder than interior (1.0): ext={ext_rms:.5} int={int_rms:.5}"
        );
    }

    #[test]
    fn tier3_freeverb_stereo_sfxreverb_and_channelmix_corpus_parity() {
        use rbr_formats::fmod_studio::{FmodBusEffect, FmodDspEffectKind, FmodGuid, FmodStudioProject};
        use std::path::PathBuf;

        let mk_rev = |diffusion_pct: f32, density_pct: f32| {
            FmodBusEffect {
                guid: FmodGuid([7; 16]),
                dsp_type: 19,
                bypassed: false,
                kind: FmodDspEffectKind::SfxReverb {
                    decay_ms: 1500.0,
                    early_delay_ms: 10.0,
                    late_delay_ms: 20.0,
                    hf_ref_hz: 5000.0,
                    hf_decay_pct: 60.0,
                    diffusion_pct,
                    density_pct,
                    low_shelf_freq_hz: 250.0,
                    low_shelf_gain_db: 0.0,
                    high_cut_hz: 12_000.0,
                    early_late_mix_pct: 80.0,
                    wet_db: 0.0,
                    dry_db: -80.0,
                },
                param_curves: Vec::new(),
            }
        };

        // 1. Stereo Freeverb produces genuinely decorrelated L/R tails on identical mono impulse.
        let mut st = StereoBusDspChain::from_effects_for_sr(&[mk_rev(100.0, 100.0)], 48_000.0);
        let mut lr_diff_sq = 0.0f64;
        let mut l_energy = 0.0f64;
        for i in 0..8192 {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let (l, r) = st.process_stereo(x, x, 48_000.0);
            assert!(l.is_finite() && r.is_finite());
            l_energy += f64::from(l * l);
            lr_diff_sq += f64::from((l - r) * (l - r));
        }
        assert!(l_energy > 0.01, "Freeverb must produce non-trivial wet energy ({l_energy})");
        assert!(
            lr_diff_sq > 0.005,
            "Stereo Freeverb L/R must be decorrelated via 23-sample spread (diff_sq={lr_diff_sq})"
        );

        // 2. `diffusion_pct` and `density_pct` measurably shape the late impulse response.
        let mut dry_diff = BusDspChain::from_effects_for_sr(&[mk_rev(0.0, 100.0)], 48_000.0);
        let mut full_diff = BusDspChain::from_effects_for_sr(&[mk_rev(100.0, 100.0)], 48_000.0);
        let mut low_dens = BusDspChain::from_effects_for_sr(&[mk_rev(100.0, 20.0)], 48_000.0);
        let mut diff_ap = 0.0f64;
        let mut diff_dn = 0.0f64;
        for i in 0..4800 {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let a = dry_diff.process(x, 48_000.0);
            let b = full_diff.process(x, 48_000.0);
            let c = low_dens.process(x, 48_000.0);
            diff_ap += f64::from((a - b).abs());
            diff_dn += f64::from((b - c).abs());
        }
        assert!(diff_ap > 1.0, "diffusion_pct 0% vs 100% must alter allpass response ({diff_ap})");
        assert!(diff_dn > 1.0, "density_pct 20% vs 100% must alter comb spacing ({diff_dn})");

        // 3. `ChannelMix` (33) applies exact L/R dB asymmetry and `ALLMONO` fold-down.
        let cm_asym = FmodBusEffect {
            guid: FmodGuid([8; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: FmodDspEffectKind::ChannelMix {
                output_grouping: 0,
                gain_db: [1.5, -2.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        let mut cm_chain = StereoBusDspChain::from_effects_for_sr(&[cm_asym], 48_000.0);
        let (ol, or) = cm_chain.process_stereo(1.0, 1.0, 48_000.0);
        assert!((ol - db_to_lin(1.5)).abs() < 1e-4, "left +1.5 dB mismatch: {ol}");
        assert!((or - db_to_lin(-2.5)).abs() < 1e-4, "right -2.5 dB mismatch: {or}");

        let cm_mono = FmodBusEffect {
            guid: FmodGuid([9; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: FmodDspEffectKind::ChannelMix {
                output_grouping: 1, // ALLMONO
                gain_db: [0.0; 8],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        let mut mono_chain = StereoBusDspChain::from_effects_for_sr(&[cm_mono], 48_000.0);
        let (ml, mr) = mono_chain.process_stereo(1.0, 0.0, 48_000.0);
        assert!(
            (ml - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4
                && (mr - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4,
            "ALLMONO fold (fmod.dll!0x180057cd2): ({ml}, {mr})"
        );

        // 4. Shipped RSF bank `Aston_Vantage_RGT.bank` decodes ChannelMix (33) with 0 remaining `Other { dsp_type: 33 }`.
        let bank_path =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/AudioFMOD/Aston_Vantage_RGT.bank");
        if bank_path.is_file() {
            let bytes = std::fs::read(&bank_path).expect("read bank");
            let proj = FmodStudioProject::parse(&bytes, None).expect("parse Aston_Vantage_RGT.bank");
            let mut cm_count = 0usize;
            let mut other_33 = 0usize;
            for eff in proj.bus_effects.values() {
                match eff.kind {
                    FmodDspEffectKind::ChannelMix { .. } => cm_count += 1,
                    FmodDspEffectKind::Other { dsp_type: 33 } => other_33 += 1,
                    _ => {}
                }
            }
            assert!(cm_count > 0, "Aston_Vantage_RGT.bank must decode ChannelMix (33) effects");
            assert_eq!(other_33, 0, "no dsp_type 33 may remain in FmodDspEffectKind::Other");
        }
    }

    #[test]
    fn outer_r1_a3_channel_mix_surround_downmix_and_conv_reverb_trims() {
        use rbr_formats::fmod_studio::FmodGuid;
        use std::sync::Arc;

        // 1. Quad (`output_grouping = 3`) routing ch0->2 (BL), ch1->3 (BR) must apply -3.01 dB
        //    (`FRAC_1_SQRT_2`), NOT identity `1.0` (`BMW_M1_GrpB`/`BMW_M3_E30` rear downmix).
        let cm_quad_rear = FmodBusEffect {
            guid: FmodGuid([1; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: FmodDspEffectKind::ChannelMix {
                output_grouping: 3,
                gain_db: [0.0; 8],
                output_ch: [2, 3],
            },
            param_curves: Vec::new(),
        };
        let mut stereo_q =
            StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&cm_quad_rear), 48_000.0);
        assert_eq!(stereo_q.stage_count(), 1, "Quad rear downmix must NOT be elided as identity");
        let (ql, qr) = stereo_q.process_stereo(1.0, 1.0, 48_000.0);
        assert!((ql - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4, "ql={ql}");
        assert!((qr - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4, "qr={qr}");

        // Mono `BusDspChain` also honors `output_grouping` + `output_ch` (no longer ignoring them).
        let mut mono_q = BusDspChain::from_effects_for_sr(&[cm_quad_rear], 48_000.0);
        let qm = mono_q.process(1.0, 48_000.0);
        assert!((qm - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4, "qm={qm}");

        // 2. 7.1 (`output_grouping = 5`) LFE (`dst = 3`) drops to 0.0 on stereo output;
        //    SL/SR (`dst = 6/7`) apply FMOD's `0.596` surround weight (`fmod.dll!0x1801b3fc0`).
        let m_lfe = build_channel_mix_stereo_matrix(5, &[0.0; 8], [3, 3]);
        assert_eq!(m_lfe, [[0.0, 0.0], [0.0, 0.0]]);
        let m_side = build_channel_mix_stereo_matrix(5, &[0.0; 8], [6, 7]);
        assert!((m_side[0][0] - 0.596).abs() < 1e-4 && (m_side[1][1] - 0.596).abs() < 1e-4);

        // 3. `ALLLFE` (`output_grouping = 6`, `A3b-O2-6`): routes all channels to LFE (`ch 3`),
        //    which stereo speaker downmix mutes to `0.0` regardless of `output_ch`.
        let m_lfe_grp = build_channel_mix_stereo_matrix(6, &[0.0; 8], [0, 1]);
        assert_eq!(m_lfe_grp, [[0.0, 0.0], [0.0, 0.0]]);

        // 4. 8-channel `ConvolutionReverb` followed by `ChannelMix` with `gain_db[5] = -6 dB`
        //    folds channel-5 trim into the multi-channel IR stereo downmix instead of discarding it!
        let mut pcm = vec![0i16; 8 * 8];
        pcm[5] = 16_384;
        let ir = Arc::new(rbr_formats::fmod_studio::FmodConvolutionIr {
            channels: 8,
            pcm_i16: pcm,
        });
        let conv_eff = FmodBusEffect {
            guid: FmodGuid([2; 16]),
            dsp_type: 27,
            bypassed: false,
            kind: FmodDspEffectKind::ConvolutionReverb {
                ir: Some(ir),
                ir_bytes_len: 8 * 8 * 2,
                wet_db: 0.0,
                dry_db: -80.0,
                linked: true,
                wet_db_curves: Vec::new(),
            },
            param_curves: Vec::new(),
        };
        let cm_trim = FmodBusEffect {
            guid: FmodGuid([3; 16]),
            dsp_type: 33,
            bypassed: false,
            kind: FmodDspEffectKind::ChannelMix {
                output_grouping: 0,
                gain_db: [0.0, 0.0, 0.0, 0.0, 0.0, -6.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
            param_curves: Vec::new(),
        };
        let mut c_plain =
            StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&conv_eff), 48_000.0);
        let mut c_trim = StereoBusDspChain::from_effects_for_sr(&[conv_eff, cm_trim], 48_000.0);
        let mut r_plain = 0.0f32;
        let mut r_trim = 0.0f32;
        for s in 0..2048 {
            let x = if s == 0 { 1.0 } else { 0.0 };
            r_plain = r_plain.max(c_plain.process_stereo(x, x, 48_000.0).1.abs());
            r_trim = r_trim.max(c_trim.process_stereo(x, x, 48_000.0).1.abs());
        }
        let ratio = r_trim / r_plain.max(1e-6);
        assert!(
            (ratio - db_to_lin(-6.0)).abs() < 0.05,
            "ChannelMix gain_db[5]=-6 dB after 8ch ConvolutionReverb must attenuate R by ~0.501 (got ratio={ratio:.4})"
        );
    }

    #[test]
    fn outer_r2_a3_fmod_pan_rolloff_and_stereo_width() {
        use rbr_formats::fmod_studio::FmodGuid;
        let make_pan = |rolloff: i32, extent_mode: i32, pan_blend: f32| FmodBusEffect {
            guid: FmodGuid([9; 16]),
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
                rolloff,
                min_distance: 2.0,
                max_distance: 20.0,
                extent_mode,
                sound_size: 4.0,
                min_extent: 0.0,
                pan_blend,
                surround_speaker_mode: 0,
            },
            param_curves: Vec::new(),
        };

        // 1. `A3-R2-1` + `A3b-O5-1`: Linear rolloff (`rolloff=1`) at `pan_blend=0.7` blends
        //    exact Distributed 3D surround matrix (`fmod.dll!0x1800eb00d..0x1800eb0c6 -> 0x1800f81d0`)
        //    with additive 2D direct stereo pass-through (`(1 - blend)`).
        let mut chain = StereoBusDspChain::from_effects_for_sr(&[make_pan(1, 0, 0.7)], 48_000.0);
        chain.update_params(|n| if n == "distance" { 1.0 } else { 0.0 });
        let (l_near, r_near) = chain.process_stereo(1.0, 1.0, 48_000.0);
        let (sl_near, sr_near) = chain.process_stereo(1.0, -1.0, 48_000.0);
        chain.update_params(|n| if n == "distance" { 11.0 } else { 0.0 });
        let (l_mid, r_mid) = chain.process_stereo(1.0, 1.0, 48_000.0);
        let (sl_mid, sr_mid) = chain.process_stereo(1.0, -1.0, 48_000.0);
        chain.update_params(|n| if n == "distance" { 25.0 } else { 0.0 });
        let (l_far, r_far) = chain.process_stereo(1.0, 1.0, 48_000.0);
        let (sl_far, sr_far) = chain.process_stereo(1.0, -1.0, 48_000.0);
        // At d=1 m (`rolloff=1.0`, `ext=288°`), Distributed constant-power stereo pan gives
        // `m3 = fmod_pan_2d_stereo_matrix(2, 0, 0, 288, 0, 0, 0, 60, 0, 0xFFF, 1.0, 0)`:
        let m3_near = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 288.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFFF, 1.0, 0);
        let exp_near = 0.30 + 0.70 * (m3_near[0][0] + m3_near[0][1]);
        assert!(
            (l_near - exp_near).abs() < 1e-4 && (r_near - exp_near).abs() < 1e-4,
            "A3b-O5-1: near Distributed 3D stereo sum must match {exp_near:.5}, got ({l_near:.5}, {r_near:.5})"
        );
        // At d=11 m (`rolloff=0.5`, `ext=360/(1+4*121/16)=11.52°`), 3D Distributed pan approaches
        // center point-source (`FRAC_1_SQRT_2 * 2 = SQRT_2`) -> `0.30 + 0.35 * (m3[0][0]+m3[0][1])`.
        let ext_mid = 360.0 / (1.0 + 4.0 * 121.0 / 16.0);
        let m3_mid = fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, ext_mid, 0.0, 0.0, 0, 60.0, 0.0, 0xFFF, 1.0, 0);
        let exp_mid = 0.30 + 0.35 * (m3_mid[0][0] + m3_mid[0][1]);
        assert!(
            (l_mid - exp_mid).abs() < 1e-3 && (r_mid - exp_mid).abs() < 1e-3,
            "A3-R2-1+A3b-O5-1: mid distance (11 m, blend=0.7) must blend to {exp_mid:.5} (got l={l_mid}, r={r_mid})"
        );
        // At d=25 m > max_distance (`rolloff=0.0`), 2D bed `(1 - 0.7) = 0.30` survives on BOTH mono and stereo side!
        assert!(
            (l_far - 0.30).abs() < 1e-4 && (r_far - 0.30).abs() < 1e-4,
            "A3-R2-1: beyond max_distance, blend=0.7 must retain 0.30 2D mono bed (got {l_far}, {r_far})"
        );
        assert!(
            (sl_far - 0.30).abs() < 1e-4 && (sr_far + 0.30).abs() < 1e-4,
            "A3-R2-1: beyond max_distance, blend=0.7 must retain 0.30 2D stereo side bed (got {sl_far}, {sr_far})"
        );
        assert!(
            sl_near > sl_mid && sl_mid > sl_far && (sl_near + sr_near).abs() < 1e-4 && (sl_mid + sr_mid).abs() < 1e-4,
            "Auto extent must narrow stereo side separation monotonically toward 2D bed ({sl_near} -> {sl_mid} -> {sl_far})"
        );

        // Full 3D (`pan_blend = 1.0`) mutes completely past `max_distance`.
        let mut chain_3d = StereoBusDspChain::from_effects_for_sr(&[make_pan(1, 2, 1.0)], 48_000.0);
        chain_3d.update_params(|n| if n == "distance" { 25.0 } else { 0.0 });
        let (l_mute, r_mute) = chain_3d.process_stereo(1.0, 1.0, 48_000.0);
        assert!(l_mute.abs() < 1e-5 && r_mute.abs() < 1e-5, "pan_blend=1.0 past max_distance must mute");

        // Continuity across `blend = 0.0 -> 1e-4 -> 2e-4` at `d > max_distance` (no 1e-4 jump!).
        let (g2_0, g3_0, _) = fmod_pan_gains_and_width(1, 2.0, 20.0, 2, 0.0, 0.0, 0.0, 50.0);
        let (g2_1, g3_1, _) = fmod_pan_gains_and_width(1, 2.0, 20.0, 2, 0.0, 0.0, 1e-4, 50.0);
        let (g2_2, g3_2, _) = fmod_pan_gains_and_width(1, 2.0, 20.0, 2, 0.0, 0.0, 2e-4, 50.0);
        assert!(((g2_0 + g3_0) - 1.0).abs() < 1e-6);
        assert!(((g2_1 + g3_1) - 0.9999).abs() < 1e-6);
        assert!(((g2_2 + g3_2) - 0.9998).abs() < 1e-6);

        // 2. InverseTapered (`rolloff=3`) approaches 0 at max_distance, Custom (`rolloff=4`) stays unity.
        let (g2_tm, g3_tm, _) = fmod_pan_gains_and_width(3, 2.0, 20.0, 2, 0.0, 0.0, 1.0, 10.0);
        let (g2_tmax, g3_tmax, _) = fmod_pan_gains_and_width(3, 2.0, 20.0, 2, 0.0, 0.0, 1.0, 20.0);
        let (g2_cust, g3_cust, _) = fmod_pan_gains_and_width(4, 2.0, 20.0, 2, 0.0, 0.0, 1.0, 100.0);
        assert!(g2_tm + g3_tm > 0.05 && g2_tm + g3_tm < 0.5);
        assert!(g2_tmax + g3_tmax <= 1e-4, "InverseTapered must reach 0 at max_distance");
        assert!((g2_cust + g3_cust - 1.0).abs() < 1e-5, "Custom rolloff must not double-attenuate");

        // 3. `A3-R2-2`: Exact `fmod.dll!0x1800e89c0` extent `360 / (1 + 4 * d^2 / r^2)` for `d < 5 * r`:
        //    - Auto (`min_dist = 5.0 -> r = 10.0`) at `d = r = 10.0`: `360 / 5 = 72° -> 0.20` (NOT `90° = 0.25`).
        //    - Auto at `d = 2*r = 20.0`: `360 / 17 = 21.176° -> 1/17` (NOT truncated to `0.0` at `2*r`).
        //    - Auto at `d = 5*r = 50.0`: `0.0`.
        //    - User (`sound_size = 20.0, min_extent = 120.0`) clamps floor to `120 / 360 = 1/3`.
        let (_, _, w_auto_r) = fmod_pan_gains_and_width(4, 5.0, 100.0, 0, 0.0, 0.0, 1.0, 10.0);
        let (_, _, w_auto_2r) = fmod_pan_gains_and_width(4, 5.0, 100.0, 0, 0.0, 0.0, 1.0, 20.0);
        let (_, _, w_auto_5r) = fmod_pan_gains_and_width(4, 5.0, 100.0, 0, 0.0, 0.0, 1.0, 50.0);
        let (_, _, w_user_r) = fmod_pan_gains_and_width(4, 1.0, 100.0, 1, 20.0, 0.0, 1.0, 20.0);
        let (_, _, w_user_floor) = fmod_pan_gains_and_width(4, 1.0, 100.0, 1, 0.3, 120.0, 1.0, 50.0);
        assert!((w_auto_r - 0.20).abs() < 1e-4, "A3-R2-2: Auto d=r must yield 72/360=0.20, got {w_auto_r}");
        assert!((w_auto_2r - (1.0 / 17.0)).abs() < 1e-4, "A3-R2-2: Auto d=2r must stay nonzero (1/17), got {w_auto_2r}");
        assert!(w_auto_5r.abs() < 1e-6, "A3-R2-2: Auto d=5r must truncate to 0.0, got {w_auto_5r}");
        assert!((w_user_r - 0.20).abs() < 1e-4, "A3-R2-2: User d=sound_size must yield 72/360=0.20, got {w_user_r}");
        assert!((w_user_floor - (120.0 / 360.0)).abs() < 1e-4, "User min_extent=120 must clamp floor to 1/3, got {w_user_floor}");
    }

    #[test]
    fn full_game_outer_r1_a3b_4_5_6_7_dsp_lowpass24_distortion_echo_reverb_channelmix() {
        use rbr_formats::fmod_studio::{FmodBusEffect, FmodConvolutionIr, FmodDspEffectKind, FmodGuid};
        let sr = 48_000.0f32;
        let mk_fx = |dsp_type: u32, kind: FmodDspEffectKind| FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type,
            bypassed: false,
            kind,
            param_curves: Vec::new(),
        };

        // A3b-O1-4: 4th-order Butterworth Lowpass (-24 dB/oct -> ~-48 dB at 4 kHz for 1 kHz cutoff).
        let lp_fx = mk_fx(
            4,
            FmodDspEffectKind::Lowpass {
                cutoff_hz: 1_000.0,
                resonance: 1.0,
            },
        );
        let mut lp_chain = BusDspChain::from_effects_for_sr(&[lp_fx], sr);
        let mut peak_4k = 0.0f32;
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 4_000.0 * i as f32 / sr).sin();
            let y = lp_chain.process(x, sr);
            if i >= 2400 {
                peak_4k = peak_4k.max(y.abs());
            }
        }
        assert!(
            peak_4k < 0.012,
            "A3b-O1-4: 4th-order Butterworth 1 kHz LP at 4 kHz must attenuate >38 dB (peak={peak_4k:.5})"
        );

        // A3b-O1-5: Exact `fmod.dll!0x180066b50` wave shaper `x*(k+1)/(1+k*|x|)`, `k=2*lv/(1-lv)`.
        let dist_fx = mk_fx(12, FmodDspEffectKind::Distortion { level: 0.5 });
        let mut dist_chain = BusDspChain::from_effects_for_sr(&[dist_fx], sr);
        let y_dist = dist_chain.process(0.25, sr);
        assert!(
            (y_dist - 0.5).abs() < 1e-4,
            "A3b-O1-5: level=0.5 (k=2) on x=0.25 must equal 0.5, got {y_dist:.5}"
        );
        let dist_max = mk_fx(12, FmodDspEffectKind::Distortion { level: 1.0 });
        let mut dist_max_chain = BusDspChain::from_effects_for_sr(&[dist_max], sr);
        let y_max = dist_max_chain.process(0.1, sr);
        assert!(
            (y_max - 1.0).abs() < 1e-3,
            "A3b-O1-5: level=1.0 (k=19994.682) on x=0.1 must saturate near 1.0, got {y_max:.5}"
        );

        // A3b-O1-6: Echo `feedback = 100.0` (1.0) preserves full repeat energy without clamping to 0.98,
        // and SfxReverb `high_cut_hz = 20.0` darkens significantly vs `500.0`.
        let echo_fx = mk_fx(
            8,
            FmodDspEffectKind::Echo {
                delay_ms: 10.0,
                feedback_pct: 100.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
        );
        let mut echo_chain = BusDspChain::from_effects_for_sr(&[echo_fx], sr);
        let delay_samps = (0.010 * sr).round() as usize;
        let _ = echo_chain.process(0.5, sr);
        let mut tap1 = 0.0f32;
        let mut tap2 = 0.0f32;
        for i in 1..=(delay_samps * 2 + 2) {
            let y = echo_chain.process(0.0, sr);
            if i == delay_samps {
                tap1 = y;
            } else if i == delay_samps * 2 {
                tap2 = y;
            }
        }
        assert!(
            (tap1 - 0.5).abs() < 1e-4 && (tap2 - 0.5).abs() < 1e-4,
            "A3b-O1-6: feedback=100% must preserve unity repeat (tap1={tap1:.5}, tap2={tap2:.5})"
        );

        let mk_rev = |hc: f32| {
            mk_fx(
                20,
                FmodDspEffectKind::SfxReverb {
                    decay_ms: 1200.0,
                    early_delay_ms: 10.0,
                    late_delay_ms: 20.0,
                    hf_ref_hz: 5000.0,
                    hf_decay_pct: 50.0,
                    diffusion_pct: 100.0,
                    density_pct: 100.0,
                    low_shelf_freq_hz: 250.0,
                    low_shelf_gain_db: 0.0,
                    high_cut_hz: hc,
                    early_late_mix_pct: 50.0,
                    wet_db: 0.0,
                    dry_db: -80.0,
                },
            )
        };
        let mut rev20 = StereoBusDspChain::from_effects_for_sr(&[mk_rev(20.0)], sr);
        let mut rev500 = StereoBusDspChain::from_effects_for_sr(&[mk_rev(500.0)], sr);
        let (mut e20, mut e500) = (0.0f32, 0.0f32);
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 250.0 * i as f32 / sr).sin() * 0.5;
            let (l20, _) = rev20.process_stereo(x, x, sr);
            let (l500, _) = rev500.process_stereo(x, x, sr);
            if i >= 1600 {
                e20 += l20 * l20;
                e500 += l500 * l500;
            }
        }
        assert!(
            e20 < e500 * 0.35,
            "A3b-O1-6: SfxReverb high_cut_hz=20 Hz must attenuate 250 Hz far below 500 Hz clamp (e20={e20:.4}, e500={e500:.4})"
        );

        // A3b-O1-7 + REG-A3b-1: Surround `ChannelMix` (`output_grouping = 7` / 7.1.4) after
        // active-wet + active-dry multi-channel `ConvolutionReverb` folds into the convolver:
        // ch2 muted (`-80 dB`) cancels wet Left while ch3 (`0 dB`) passes `+0.7071` into wet Right,
        // and dry stereo gets independent `[0 dB, -6 dB]` (`1.0, 0.5`) trims -> `(1.0, 0.5 + 0.7071)`.
        let mut ir_pcm = vec![0i16; 4 * 64];
        ir_pcm[2] = i16::MAX; // RL -> L wet (+0.7071 unless muted by ChannelMix gain_db[2])
        ir_pcm[3] = i16::MAX; // RR -> R wet (+0.7071)
        let ir = FmodConvolutionIr {
            channels: 4,
            pcm_i16: ir_pcm,
        };
        let conv_fx = mk_fx(
            32,
            FmodDspEffectKind::ConvolutionReverb {
                wet_db: 0.0,
                dry_db: 0.0,
                linked: false,
                ir_bytes_len: 2 + 4 * 64 * 2,
                ir: Some(std::sync::Arc::new(ir)),
                wet_db_curves: Vec::new(),
            },
        );
        let cm_fx = mk_fx(
            33,
            FmodDspEffectKind::ChannelMix {
                output_grouping: 7,
                gain_db: [0.0, -6.0206, -80.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                output_ch: [0, 1],
            },
        );
        let mut cc_chain = StereoBusDspChain::from_effects_for_sr(&[conv_fx, cm_fx], sr);
        assert_eq!(
            cc_chain.stage_count(),
            1,
            "REG-A3b-1: ChannelMix (grouping=7) after active dry+wet multi-ch ConvolutionReverb must fold into 1 segment"
        );
        let (dl, dr) = cc_chain.process_stereo(1.0, 1.0, sr);
        // Zero-latency ConvolutionReverb (`A3b-O2-4`): sample 0 combines trimmed dry `(1.0, 0.5)`
        // + folded wet `(0.0, FRAC_1_SQRT_2)` immediately!
        assert!(
            (dl - 1.0).abs() < 0.02
                && (dr - (0.5 + std::f32::consts::FRAC_1_SQRT_2)).abs() < 0.04,
            "REG-A3b-1+A3b-O2-4: folded ChannelMix + zero-latency wet on sample 0 (dl={dl:.4}, dr={dr:.4})"
        );
        // Subsequent samples must be silent since IR impulse was only at frame 0.
        let (mut tail_l, mut tail_r) = (0.0f32, 0.0f32);
        for _ in 0..1024 {
            let (wl, wr) = cc_chain.process_stereo(0.0, 0.0, sr);
            tail_l = tail_l.max(wl.abs());
            tail_r = tail_r.max(wr.abs());
        }
        assert!(
            tail_l < 1e-4 && tail_r < 1e-4,
            "A3b-O2-4: impulse-at-0 zero-latency convolver must have zero delayed echo (L={tail_l:.5}, R={tail_r:.5})"
        );

        // REG-A3b-3: `Lowpass24` allows stage-0 `Q = res / 0.76536685 > 10.0` (`res = 10.0` vs `7.65`)
        // and stays active at `cutoff = 21_500 Hz` (`< 24_000 - 10` at 48 kHz) without bypassing to unity!
        let lp_res10 = mk_fx(34, FmodDspEffectKind::Lowpass { cutoff_hz: 1_000.0, resonance: 10.0 });
        let lp_res76 = mk_fx(35, FmodDspEffectKind::Lowpass { cutoff_hz: 1_000.0, resonance: 7.65 });
        let mut c_r10 = BusDspChain::from_effects_for_sr(&[lp_res10], sr);
        let mut c_r76 = BusDspChain::from_effects_for_sr(&[lp_res76], sr);
        let (mut p10, mut p76) = (0.0f32, 0.0f32);
        for i in 0..2048 {
            let x = (std::f32::consts::TAU * 1_000.0 * i as f32 / sr).sin();
            let y10 = c_r10.process(x, sr);
            let y76 = c_r76.process(x, sr);
            if i >= 1024 {
                p10 = p10.max(y10.abs());
                p76 = p76.max(y76.abs());
            }
        }
        assert!(
            p10 > p76 * 1.45,
            "REG-A3b-3: Lowpass24 res=10.0 (Q0=13.07) must peak significantly higher than res=7.65 (Q0=10.0) (p10={p10:.3}, p76={p76:.3})"
        );
        let lp_hi = mk_fx(36, FmodDspEffectKind::Lowpass { cutoff_hz: 21_500.0, resonance: 4.0 });
        let mut c_hi = BusDspChain::from_effects_for_sr(&[lp_hi], sr);
        assert_eq!(c_hi.stage_count(), 1, "REG-A3b-3: Lowpass24 at 21.5 kHz/48 kHz must not prematurely bypass");
        let y_hi = c_hi.process(1.0, sr);
        assert!(
            (y_hi - 1.0).abs() > 0.05,
            "REG-A3b-3: Lowpass24 at 21.5 kHz must filter, not pass unity (y_hi={y_hi:.4})"
        );
        // REG-A3b-3-R2: At `cutoff >= 0.5 * sr - 10.0`, `fmod.dll!0x18007407e..0x1800740a5`
        // unconditionally bypasses to unity even when `resonance > 1.0` (both static and automated).
        let lp_byp = mk_fx(37, FmodDspEffectKind::Lowpass { cutoff_hz: 24_000.0, resonance: 4.0 });
        let mut c_byp = BusDspChain::from_effects_for_sr(&[lp_byp], sr);
        assert_eq!(
            c_byp.stage_count(),
            0,
            "REG-A3b-3-R2: static Lowpass24 at 24 kHz/48 kHz with res=4.0 must bypass to 0 stages"
        );
        assert!(
            (c_byp.process(0.75, sr) - 0.75).abs() < 1e-6,
            "REG-A3b-3-R2: static Lowpass24 bypass must pass unity"
        );
        let mut lp_autom = mk_fx(38, FmodDspEffectKind::Lowpass { cutoff_hz: 1_000.0, resonance: 4.0 });
        lp_autom.param_curves.push((
            1000,
            FmodBoundCurve {
                param_name: "rpm".into(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1_000.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 22_000.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ));
        let sr32 = 32_000.0;
        let mut c_autom = BusDspChain::from_effects_for_sr(&[lp_autom], sr32);
        c_autom.update_params(&|_| 1.0); // 22 kHz >= 0.5*32 kHz - 10 = 15.99 kHz -> identity
        let y_auto = c_autom.process(0.75, sr32);
        assert!(
            (y_auto - 0.75).abs() < 1e-6,
            "REG-A3b-3-R2: automated Lowpass24 at cutoff >= 0.5*sr-10 with res=4.0 must bypass to unity (got {y_auto:.6})"
        );
    }

    #[test]
    fn full_game_outer_r2_a3b_2_3_5_6_7_8_10_fmod_dsp_formulas_and_automation() {
        use rbr_formats::fmod_studio::{
            FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind, FmodGuid,
        };
        let sr = 48_000.0f32;
        let mk_fx = |dsp_type: u32, kind: FmodDspEffectKind, curves: Vec<(u32, FmodBoundCurve)>| {
            FmodBusEffect {
                guid: FmodGuid::default(),
                dsp_type,
                bypassed: false,
                kind,
                param_curves: curves,
            }
        };
        let mk_lin = |pname: &str, y0: f32, y1: f32| FmodBoundCurve {
            param_name: pname.into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: y0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: y1, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };

        // A3b-O2-2: `ParamEq` uses `A = 10^(gain_db / 20)` (`+6 dB` -> `A^2 = +12 dB = 3.981x` at f0).
        let peq = mk_fx(
            12,
            FmodDspEffectKind::ParamEq {
                center_hz: 1_000.0,
                bandwidth_oct: 1.0,
                gain_db: 6.0,
            },
            Vec::new(),
        );
        let mut peq_c = BusDspChain::from_effects_for_sr(&[peq], sr);
        let mut peak_peq = 0.0f32;
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 1_000.0 * i as f32 / sr).sin();
            let y = peq_c.process(x, sr);
            if i >= 2400 {
                peak_peq = peak_peq.max(y.abs());
            }
        }
        assert!(
            (peak_peq - 3.981).abs() < 0.15,
            "A3b-O2-2: FMOD ParamEq +6 dB must apply A^2 = ~3.981x (+12 dB), got {peak_peq:.4}"
        );

        // A3b-O2-3: `LowpassSimple` runs 2 cascaded 1-pole RC stages (-12 dB/oct -> ~-24 dB = 0.06 at 2 kHz for 500 Hz).
        let lps = mk_fx(
            20,
            FmodDspEffectKind::LowpassSimple { cutoff_hz: 500.0 },
            Vec::new(),
        );
        let mut lps_c = BusDspChain::from_effects_for_sr(&[lps], sr);
        let mut peak_lps = 0.0f32;
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 2_000.0 * i as f32 / sr).sin();
            let y = lps_c.process(x, sr);
            if i >= 2400 {
                peak_lps = peak_lps.max(y.abs());
            }
        }
        assert!(
            peak_lps < 0.09,
            "A3b-O2-3: 2-stage LowpassSimple 500 Hz at 2 kHz must attenuate ~-24 dB (<0.09), got {peak_lps:.4}"
        );

        // A3b-O2-5: Stereo `Compressor` runs Linked (`l^2 + r^2`) so loud L compresses quiet R identically!
        let comp = mk_fx(
            18,
            FmodDspEffectKind::Compressor {
                threshold_db: -20.0,
                ratio: 10.0,
                attack_ms: 0.5,
                release_ms: 50.0,
                gain_makeup_db: 0.0,
                linked: true,
            },
            Vec::new(),
        );
        let mut comp_s = StereoBusDspChain::from_effects_for_sr(&[comp], sr);
        let mut last_r = 0.0f32;
        for _ in 0..480 {
            let (_, r) = comp_s.process_stereo(0.9, 0.05, sr);
            last_r = r;
        }
        assert!(
            last_r < 0.02,
            "A3b-O2-5: Linked stereo Compressor must compress quiet R (0.05) when L (0.9) is loud, got R={last_r:.5}"
        );

        // A3b-O2-7: `Highpass` is active at `15 Hz` and uses `Q = resonance` directly up to `10.0`.
        let hp_low = mk_fx(
            5,
            FmodDspEffectKind::Highpass {
                cutoff_hz: 15.0,
                resonance: 1.0,
            },
            Vec::new(),
        );
        let hp_low_c = BusDspChain::from_effects_for_sr(&[hp_low], sr);
        assert_eq!(hp_low_c.stage_count(), 1, "A3b-O2-7: 15 Hz Highpass must not be bypassed");
        let hp_q8 = mk_fx(
            5,
            FmodDspEffectKind::Highpass {
                cutoff_hz: 1_000.0,
                resonance: 8.0,
            },
            Vec::new(),
        );
        let mut hp_q8_c = BusDspChain::from_effects_for_sr(&[hp_q8], sr);
        let mut peak_hp = 0.0f32;
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 1_000.0 * i as f32 / sr).sin();
            let y = hp_q8_c.process(x, sr);
            if i >= 2400 {
                peak_hp = peak_hp.max(y.abs());
            }
        }
        assert!(
            peak_hp > 6.5,
            "A3b-O2-7: Highpass Q=8.0 at cutoff must resonate near 8x (not clamped to 4*0.707), got {peak_hp:.3}"
        );

        // A3b-O2-8: `Limiter` with `release_ms = 0.0` recovers instantaneously on the very next sample.
        let lim0 = mk_fx(
            11,
            FmodDspEffectKind::Limiter {
                release_ms: 0.0,
                ceiling_db: -6.0206,
                max_gain_db: 0.0,
                linked: false,
            },
            Vec::new(),
        );
        let mut lim0_c = BusDspChain::from_effects_for_sr(&[lim0], sr);
        let y_hit = lim0_c.process(1.0, sr);
        let y_next = lim0_c.process(0.25, sr);
        assert!((y_hit - 0.5).abs() < 0.01 && (y_next - 0.25).abs() < 1e-4, "A3b-O2-8: release_ms=0 must recover next sample (hit={y_hit:.4}, next={y_next:.4})");

        // A3b-O3-1: ThreeEq independent `hi_xover < lo_xover` (`306_maxi_B.bank` 0/0/0 dB @ 400/10 Hz)
        // is NOT bypassed and yields parallel `LP_lo + LP_hi(HP_lo) + HP_hi` response (with `-mid` for Slope12Db).
        let teq_inv = mk_fx(
            28,
            FmodDspEffectKind::ThreeEq {
                low_gain_db: 0.0,
                mid_gain_db: 0.0,
                high_gain_db: 0.0,
                low_crossover_hz: 400.0,
                high_crossover_hz: 10.0,
                slope: ThreeEqSlope::Slope24Db,
            },
            Vec::new(),
        );
        let mut teq_inv_c = BusDspChain::from_effects_for_sr(&[teq_inv], sr);
        assert_eq!(teq_inv_c.stage_count(), 1, "A3b-O3-1: hi<lo 0/0/0 dB ThreeEq must not be bypassed");
        let mut pk_100 = 0.0f32;
        for i in 0..4800 {
            let x = (std::f32::consts::TAU * 100.0 * i as f32 / sr).sin();
            let y = teq_inv_c.process(x, sr);
            if i >= 2400 {
                pk_100 = pk_100.max(y.abs());
            }
        }
        let db_100 = 20.0 * pk_100.max(1e-6).log10();
        assert!(
            db_100 > 3.5 && db_100 < 6.5,
            "A3b-O3-1: 306_maxi_B 0/0/0 dB @ 400/10 Hz at 100 Hz must boost ~+4.86 dB, got {db_100:.2} dB"
        );
        // `R1-A3b-1`: `ThreeEqCrossover::update_params` at `<= 15 Hz` (no HP identity bypass -> DC
        // rejected!) and `21 kHz` @ `48 kHz` (no LP identity bypass -> Nyquist does not double +6 dB!),
        // and static construction at `44.1 kHz, 21.5 kHz` honors `0.49*sr` (not `0.45*sr`).
        let mut teq_hi_upd = ThreeEqCrossover::new(48_000.0, 0.0, 0.0, 0.0, 400.0, 4000.0, ThreeEqSlope::Slope24Db);
        teq_hi_upd.update_params(0.0, 0.0, 0.0, 400.0, 21_000.0);
        let mut pk_nyq = 0.0f32;
        for i in 0..2048 {
            let x = if i % 2 == 0 { 1.0 } else { -1.0 };
            let y = teq_hi_upd.process(x);
            if i >= 1024 {
                pk_nyq = pk_nyq.max(y.abs());
            }
        }
        assert!(
            (pk_nyq - 1.0).abs() < 0.05,
            "R1-A3b-1: ThreeEq update_params hi_hz=21000 @ 48 kHz must stay unity at Nyquist (not +6 dB 2.0), got {pk_nyq:.4}"
        );
        let mut teq_lo_upd = ThreeEqCrossover::new(48_000.0, -80.0, 0.0, 0.0, 400.0, 4000.0, ThreeEqSlope::Slope24Db);
        teq_lo_upd.update_params(-80.0, 0.0, 0.0, 12.0, 4000.0);
        let mut dc_out = 0.0f32;
        for _ in 0..48_000 {
            dc_out = teq_lo_upd.process(1.0);
        }
        assert!(
            dc_out.abs() < 0.02,
            "R1-A3b-1: ThreeEq update_params lo_hz=12 with low=-80 dB must block DC (no HP identity bypass), got {dc_out:.4}"
        );
        let teq_44k = ThreeEqCrossover::new(44_100.0, 0.0, 0.0, 0.0, 400.0, 21_500.0, ThreeEqSlope::Slope24Db);
        let teq_44k_clamped = ThreeEqCrossover::new(44_100.0, 0.0, 0.0, 0.0, 400.0, 19_845.0, ThreeEqSlope::Slope24Db);
        assert!(
            (teq_44k.high_lp[0].b0 - teq_44k_clamped.high_lp[0].b0).abs() > 1e-4,
            "R1-A3b-1: ThreeEq @ 44.1 kHz, 21.5 kHz must not clamp cutoff down to 0.45*sr (19845 Hz)"
        );

        // A3b-O3-2 + R1-A3b-2: Linked stereo Limiter (`linked = true`, `fmod.dll!0x180072287..0x1800722f8`)
        // updates shared `env[0]` sequentially `L -> R` (no lookahead from `R` onto `L`):
        // `(2.0, 0.25) -> (1.0, 0.125)`, while `(0.25, 2.0) -> (0.25, 1.0)`!
        let lim_linked = mk_fx(
            11,
            FmodDspEffectKind::Limiter {
                release_ms: 10.0,
                ceiling_db: 0.0,
                max_gain_db: 0.0,
                linked: true,
            },
            Vec::new(),
        );
        let mut stereo_lim_a = StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&lim_linked), sr);
        let (ol, or) = stereo_lim_a.process_stereo(2.0, 0.25, sr);
        assert!(
            (ol - 1.0).abs() < 1e-3 && (or - 0.125).abs() < 1e-3,
            "A3b-O3-2: linked Limiter must scale (2.0, 0.25) -> (1.0, 0.125), got ({ol:.4}, {or:.4})"
        );
        let mut stereo_lim_b = StereoBusDspChain::from_effects_for_sr(&[lim_linked], sr);
        let (ol2, or2) = stereo_lim_b.process_stereo(0.25, 2.0, sr);
        assert!(
            (ol2 - 0.25).abs() < 1e-3 && (or2 - 1.0).abs() < 1e-3,
            "R1-A3b-2: sequential L->R linked Limiter must scale (0.25, 2.0) -> (0.25, 1.0), got ({ol2:.4}, {or2:.4})"
        );

        // A3b-O3-3: HighpassSimple exact alpha at 10 Hz, linear taper in (sr/pi..22000), mute at 22000 Hz.
        assert_eq!(fmod_highpass_simple_alpha(22_000.0, 48_000.0), 0.0);
        let a_10 = fmod_highpass_simple_alpha(10.0, 48_000.0);
        let exp_10 = {
            let rc = 1.0 / (std::f64::consts::TAU * 10.0);
            let dt = 1.0 / 48_000.0;
            (rc / (rc + dt)) as f32
        };
        assert!((a_10 - exp_10).abs() < 1e-5, "A3b-O3-3: 10 Hz alpha expected {exp_10}, got {a_10}");
        let hp_static_10 = BusDspChain::from_effects_for_sr(
            &[mk_fx(26, FmodDspEffectKind::HighpassSimple { cutoff_hz: 10.0 }, Vec::new())],
            sr,
        );
        assert_eq!(hp_static_10.stage_count(), 1, "A3b-O3-3: static 10 Hz HighpassSimple must not be pruned");

        // A3b-O3-6: ChannelMix output_grouping=7 (7.1.4) drops height channels 8..=11 to 0.0.
        let m_714 = build_channel_mix_stereo_matrix(7, &[0.0; 8], [8, 9]);
        assert_eq!(m_714, [[0.0, 0.0], [0.0, 0.0]], "A3b-O3-6: 7.1.4 height channels 8..=11 must downmix to silence");

        // A3b-O2-10: Fractional-delay Echo (`48.5` samples = `1.0104 ms` >= 1 ms min) linearly
        // interpolates 0.5/0.5 across samples 48 & 49, and automated initially-dry Echo
        // (`wet_db = -80` -> `0`) is NOT pruned and responds to `update_params`!
        let echo_frac = mk_fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms: 48.5 * 1000.0 / sr,
                feedback_pct: 0.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            Vec::new(),
        );
        let mut ef_c = BusDspChain::from_effects_for_sr(&[echo_frac], sr);
        let _ = ef_c.process(1.0, sr);
        let mut taps = [0.0f32; 52];
        for slot in taps.iter_mut().skip(1) {
            *slot = ef_c.process(0.0, sr);
        }
        assert!(
            (taps[48] - 0.5).abs() < 0.02 && (taps[49] - 0.5).abs() < 0.02,
            "A3b-O2-10: 48.5-sample Echo must linearly interpolate 0.5/0.5 on samples 48 & 49, got t48={:.4}, t49={:.4}",
            taps[48],
            taps[49]
        );

        let echo_auto = mk_fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms: 2.0,
                feedback_pct: 0.0,
                dry_db: 0.0,
                wet_db: -80.0,
            },
            vec![(1003, mk_lin("wet", -80.0, 0.0))],
        );
        let mut ea_c = BusDspChain::from_effects_for_sr(&[echo_auto], sr);
        assert_eq!(ea_c.stage_count(), 1, "A3b-O2-10: automated dry-only Echo must not be pruned");
        ea_c.update_params(&|_| 1.0);
        let _ = ea_c.process(1.0, sr);
        let mut echo_peak = 0.0f32;
        for _ in 0..120 {
            echo_peak = echo_peak.max(ea_c.process(0.0, sr).abs());
        }
        assert!(echo_peak > 0.9, "A3b-O2-10: automated Echo wet_db=-80->0 must emit echo (peak={echo_peak:.4})");

        // R1-A3b-1: Slow ramp moving `< 0.02 dB` per control block (`0.01 dB` / step across 8000 steps = 80 dB)
        // must NOT freeze Echo wet gain via premature `last_vals` overwrite!
        let echo_slow = mk_fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms: 2.0,
                feedback_pct: 0.0,
                dry_db: -80.0,
                wet_db: -80.0,
            },
            vec![(1003, mk_lin("wet", -80.0, 0.0))],
        );
        let mut es_c = BusDspChain::from_effects_for_sr(&[echo_slow], sr);
        for step in 1..=8000 {
            let p_val = step as f32 / 8000.0;
            es_c.update_params(&|_| p_val);
        }
        let _ = es_c.process(1.0, sr);
        let mut slow_peak = 0.0f32;
        for _ in 0..120 {
            slow_peak = slow_peak.max(es_c.process(0.0, sr).abs());
        }
        assert!(
            slow_peak > 0.9,
            "R1-A3b-1: slow 0.01 dB/block Echo wet ramp must reach 0 dB (peak={slow_peak:.4})"
        );

        // A3b-O2-10: Automated Distortion (`level = 0 -> 0.5`) and stereo ChannelMix (`gain_db[0] = 0 -> -6 dB`).
        let dist_auto = mk_fx(
            9,
            FmodDspEffectKind::Distortion { level: 0.0 },
            vec![(1000, mk_lin("drv", 0.0, 0.5))],
        );
        let mut da_c = BusDspChain::from_effects_for_sr(&[dist_auto], sr);
        assert_eq!(da_c.stage_count(), 1, "A3b-O2-10: automated level=0 Distortion must not be pruned");
        da_c.update_params(&|_| 1.0);
        assert!((da_c.process(0.25, sr) - 0.5).abs() < 1e-3);

        let cm_auto = mk_fx(
            33,
            FmodDspEffectKind::ChannelMix {
                output_grouping: 0,
                gain_db: [0.0; 8],
                output_ch: [0, 1],
            },
            vec![(1001, mk_lin("trim", 0.0, -6.0206))],
        );
        let mut cm_s = StereoBusDspChain::from_effects_for_sr(&[cm_auto], sr);
        assert_eq!(cm_s.stage_count(), 1, "A3b-O2-10: automated unity ChannelMix must not be pruned");
        cm_s.update_params(|_: &str| 1.0);
        let (cl, cr) = cm_s.process_stereo(1.0, 1.0, sr);
        assert!((cl - 0.5).abs() < 0.02 && (cr - 1.0).abs() < 0.02, "A3b-O2-10: ChannelMix automation (cl={cl:.4}, cr={cr:.4})");
    }

    #[test]
    fn r3_a3b_1_fmod_pan_mono_to_ring_virtual_bridge_wrap_and_dead_zone() {
        // `R3-A3b-1` (`fmod.dll!0x1800f74f1..0x1800f7578`, `0x1800f9230..0x1800f94e9`):
        // Right-side-only 7.1 ring `[(90.0, 5), (150.0, 7)]` has wrap-around gap `span = 300°`
        // (`dead_half = 60°`, `v0 = wrap(210°) = -150°`, `v1 = wrap(390°) = +30°`).
        // Without wrapping `v0`/`v1`, `deg = -180°, ext = 355°` dropped the `[2.5°, 30°]` sub-arc
        // (`[0.64094, 0.76759]`), whereas `fmod.dll` produces `[ch5=0.68567, ch7=0.72791]`.
        let g = fmod_pan_mono_to_ring(&[(90.0, 5), (150.0, 7)], -180.0, 355.0, 1.0, true);
        assert!(
            (g[5] - 0.68567).abs() < 5e-4 && (g[7] - 0.72791).abs() < 5e-4,
            "R3-A3b-1: wrapped virtual bridge ext=355 mismatch (ch5={:.5}, ch7={:.5})",
            g[5],
            g[7]
        );
        // Dead-zone interior snap on Quad 0x003 (`FL -45°, FR +45°`, `dead_half = 45°`):
        // `+67.5°` lies squarely inside the FR `[+45°, +90°]` dead-zone and must snap `[0.0, 1.0]`.
        let g_dz = fmod_pan_mono_to_ring(&[(-45.0, 0), (45.0, 1)], 67.5, 0.0, 1.0, true);
        assert!(
            g_dz[0].abs() < 1e-5 && (g_dz[1] - 1.0).abs() < 1e-5,
            "R3-A3b-1: Quad 0x003 dead-zone interior +67.5° must snap [0, 1], got [{:.5}, {:.5}]",
            g_dz[0],
            g_dz[1]
        );
    }

    #[test]
    fn full_game_outer_r5_a3b_1_4_5_6_7_dsp_pan_reset_echo_compressor() {
        use rbr_formats::fmod_studio::{
            FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind, FmodGuid,
        };
        let sr = 48_000.0f32;
        let mk_fx = |dsp_type: u32, kind: FmodDspEffectKind, curves: Vec<(u32, FmodBoundCurve)>| {
            FmodBusEffect {
                guid: FmodGuid::default(),
                dsp_type,
                bypassed: false,
                kind,
                param_curves: curves,
            }
        };
        let mk_lin = |pname: &str, y0: f32, y1: f32| FmodBoundCurve {
            param_name: pname.into(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: y0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: y1, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };

        // A3b-O5-1: 3D Pan Distributed surround matrix + 3D azimuth + mono 3D downmix gain.
        let pan_3d = mk_fx(
            27,
            FmodDspEffectKind::Pan {
                mode: 2,
                stereo_position: 0.0,
                surround_direction: 0.0,
                surround_extent: 360.0,
                surround_rotation: 0.0,
                surround_lfe_level: 0.0,
                stereo_surround_mode: 0,
                stereo_separation: 60.0,
                stereo_axis: 0.0,
                enabled_speakers: 0xFFF,
                rolloff: 4,
                min_distance: 1.0,
                max_distance: 20.0,
                extent_mode: 2, // Off -> point source (extent_deg = 0)
                sound_size: 0.0,
                min_extent: 0.0,
                pan_blend: 1.0,
                surround_speaker_mode: 3, // Stereo
            },
            Vec::new(),
        );
        let mut st_pan = StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&pan_3d), sr);
        // Center point-source (`azimuth=0, extent=0`): both L & R pan to `0°` (`FRAC_1_SQRT_2`),
        // outputting `SQRT_2` for `(1.0, 1.0)` (NOT `1.0` Mid/Side `-3.01 dB`!).
        let (l0, r0) = st_pan.process_stereo(1.0, 1.0, sr);
        assert!(
            (l0 - std::f32::consts::SQRT_2).abs() < 1e-4 && (r0 - std::f32::consts::SQRT_2).abs() < 1e-4,
            "A3b-O5-1: Stereo 3D point-source at az=0 must output SQRT_2 (1.4142), got ({l0:.5}, {r0:.5})"
        );
        // Hard-right 3D azimuth (`+30°` = FR speaker) must steer all energy to Right channel!
        st_pan.update_params(|p| if p == "azimuth" { 30.0 } else { 0.0 });
        let (l_r, r_r) = st_pan.process_stereo(1.0, 0.0, sr);
        assert!(
            l_r.abs() < 1e-4 && (r_r - 1.0).abs() < 1e-4,
            "A3b-O5-1: Stereo 3D point-source at az=+30° must pan to R=[0, 1], got ({l_r:.5}, {r_r:.5})"
        );
        // Mono 3D point-source at `az=0` downmixes `[FRAC_1_SQRT_2, FRAC_1_SQRT_2]` -> `FRAC_1_SQRT_2`.
        let mut mono_pan = BusDspChain::from_effects_for_sr(&[pan_3d], sr);
        let ym = mono_pan.process(1.0, sr);
        assert!(
            (ym - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-4,
            "A3b-O5-1: Mono 3D point-source at az=0 must output FRAC_1_SQRT_2, got {ym:.5}"
        );

        // A3b-O5-4: `BusDspChain::reset()` and `StereoBusDspChain::reset()` restore automated
        // Fader, Echo (delay + no stale slew!), ChannelMix, and Compressor back to baseline!
        let fader_auto = mk_fx(
            7,
            FmodDspEffectKind::Fader { gain_db: 0.0 },
            vec![(1000, mk_lin("vol", 0.0, -20.0))],
        );
        let echo_auto = mk_fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms: 2.0,
                feedback_pct: 0.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            vec![(1000, mk_lin("dly", 2.0, 10.0))],
        );
        let mut mono_rst = BusDspChain::from_effects_for_sr(&[fader_auto, echo_auto], sr);
        mono_rst.update_params(&|_| 1.0); // Fader -> -20 dB (0.1x), Echo target -> 10 ms (480 samps)
        let _ = mono_rst.process(1.0, sr);
        mono_rst.reset();
        // Immediately after reset, Fader must be 0 dB (`1.0x`) and Echo tap must arrive at 2 ms (96 samps)!
        let _ = mono_rst.process(1.0, sr);
        let mut tap_96 = 0.0f32;
        for i in 1..=100 {
            let y = mono_rst.process(0.0, sr);
            if i == 96 {
                tap_96 = y;
            }
        }
        assert!(
            (tap_96 - 1.0).abs() < 0.02,
            "A3b-O5-4: BusDspChain::reset() must restore automated Fader (1.0x) and Echo delay (96 samps), got tap96={tap_96:.4}"
        );

        let cm_auto = mk_fx(
            33,
            FmodDspEffectKind::ChannelMix {
                output_grouping: 0,
                gain_db: [0.0; 8],
                output_ch: [0, 1],
            },
            vec![(1001, mk_lin("trim", 0.0, -20.0))],
        );
        let mut st_rst = StereoBusDspChain::from_effects_for_sr(&[cm_auto], sr);
        st_rst.update_params(|_: &str| 1.0);
        let (cl_mut, _) = st_rst.process_stereo(1.0, 1.0, sr);
        assert!(cl_mut < 0.2);
        st_rst.reset();
        let (cl_rst, cr_rst) = st_rst.process_stereo(1.0, 1.0, sr);
        assert!(
            (cl_rst - 1.0).abs() < 1e-4 && (cr_rst - 1.0).abs() < 1e-4,
            "A3b-O5-4: StereoBusDspChain::reset() must restore automated ChannelMix to unity, got ({cl_rst:.4}, {cr_rst:.4})"
        );

        // A3b-O5-5: Echo delay line hard-clips writes at `[-1.0, +1.0]` (`fmod.dll!0x180068147`).
        let echo_sat = mk_fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms: 1.0,
                feedback_pct: 100.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            Vec::new(),
        );
        let mut sat_c = BusDspChain::from_effects_for_sr(&[echo_sat], sr);
        let _ = sat_c.process(3.0, sr);
        let mut delayed_48 = 0.0f32;
        for _ in 1..=48 {
            delayed_48 = sat_c.process(0.0, sr);
        }
        assert!(
            (delayed_48 - 1.0).abs() < 1e-4,
            "A3b-O5-5: Echo ring buffer must saturate input 3.0 to +1.0 (not 3.0), got {delayed_48:.5}"
        );

        // A3b-O5-6: Stereo `Compressor` with `linked: false` runs independent L/R envelopes
        // (`fmod.dll!0x180056d67..0x180056e69`) so loud L does NOT compress quiet R!
        let comp_unlinked = mk_fx(
            18,
            FmodDspEffectKind::Compressor {
                threshold_db: -20.0,
                ratio: 10.0,
                attack_ms: 0.5,
                release_ms: 50.0,
                gain_makeup_db: 0.0,
                linked: false,
            },
            Vec::new(),
        );
        let mut comp_u = StereoBusDspChain::from_effects_for_sr(&[comp_unlinked], sr);
        let (mut last_l, mut last_r) = (0.0f32, 0.0f32);
        for _ in 0..480 {
            let (ol, or) = comp_u.process_stereo(0.9, 0.05, sr);
            last_l = ol;
            last_r = or;
        }
        assert!(
            last_l < 0.25 && (last_r - 0.05).abs() < 1e-4,
            "A3b-O5-6: Unlinked stereo Compressor must compress L ({last_l:.4}) while leaving quiet R=0.05 untouched ({last_r:.5})"
        );

        // A3b-O5-7: Exact `fmod.dll!0x1800ea17a..0x1800ea256` (`shouldIProcess`) identity bypass:
        // (a) `dir=45°, ext=360°, rot=0°, lfe=0, blend=0, all speakers` -> BYPASS `[[1,0],[0,1]]`!
        let m_dir45_byp =
            fmod_pan_2d_stereo_matrix(2, 0.0, 45.0, 360.0, 0.0, 0.0, 0, 60.0, 0.0, 0xFFF, 0.0, 7);
        assert_eq!(m_dir45_byp, [[1.0, 0.0], [0.0, 1.0]], "A3b-O5-7: dir=45, ext=360, rot=0, lfe=0 must bypass");
        // (b) `lfe=-12 dB != 0` disables `shouldIProcess` bypass even when `dir=0, ext=360, rot=0`!
        let m_lfe_nobyp =
            fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, -12.0, 0, 60.0, 0.0, 0xFFF, 0.0, 7);
        assert!(
            (m_lfe_nobyp[0][0] - 1.0).abs() > 0.2,
            "A3b-O5-7: lfe=-12 dB must NOT bypass shouldIProcess (got {m_lfe_nobyp:?})"
        );
        // (c) `stereo_surround_mode=1` with `ext=360, rot=0, lfe=0, all speakers` on Quad MUST bypass!
        let m_disc_rot90_byp =
            fmod_pan_2d_stereo_matrix(2, 0.0, 0.0, 360.0, 0.0, 0.0, 1, 0.0, 90.0, 0xFFF, 0.0, 4);
        assert_eq!(
            m_disc_rot90_byp, [[1.0, 0.0], [0.0, 1.0]],
            "A3b-O5-7: Quad Discrete with ext=360, rot=0, lfe=0, all speakers MUST bypass shouldIProcess!"
        );
    }
}
