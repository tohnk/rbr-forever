//! Pure-Rust, zero-`unsafe`, zero-RT-allocation Uniform Partitioned Overlap-Save (UPOLS)
//! convolution reverb engine over shipped FMOD Studio `DATA` IR blobs (`fmod.dll!0x1800f4da0`).
//!
//! Architecture:
//! - Half-size `M = N / 2` iterative radix-2 Cooley-Tukey real FFT (`RealFftPlan`) with `1 / B`
//!   scaling pre-folded into compiled IR partition spectra `H[p]` once in `prepare()`.
//! - Rate-scaled power-of-two partition size `B(sr)` (~10.67 ms across 22..384 kHz) preventing
//!   `O(sr^2)` blowup at high device rates.
//! - Pre-folded FMOD `7.1 -> Stereo` and `Mono -> Stereo` channel matrices (`fmod.dll!0x1800f5e50`)
//!   evaluated at load/prepare time (`4x` lower RT CPU & RAM for 8-channel exterior IRs).
//! - 24-tap (`half_taps = 12`) Blackman-windowed sinc IR resampling (`48_000 Hz -> sr`, scaled by
//!   `48_000 / sr` for exact frequency-response parity across 44.1 / 48 / 96 / 192 kHz).
//! - Smooth 128-sample linear wet-gain ramp (`fmod.dll!0x1800f5b68`) driven by `BEFF/LIST[PRPS]`
//!   `pid == 1001` (`Wet Level`) automation (`Distance`, `Event Cone Angle`) at control-block rate.
//! - Strict NaN/Inf input sanitization prior to FFT/FDL, denormal flushing (`< 1e-25 -> 0.0`), and
//!   zero-allocation in-place `reset()`.

use std::f32::consts::FRAC_1_SQRT_2;
use std::f64::consts::TAU;
use std::sync::Arc;

use rbr_formats::fmod_studio::{FmodBoundCurve, FmodConvolutionIr};

use crate::dsp::normalize_sample_rate;

/// Native sample rate of all 57 shipped RSF FMOD Studio `.bank` IR assets.
const IR_NATIVE_SAMPLE_RATE_HZ: f64 = 48_000.0;
/// Maximum retained IR duration in seconds (covers 100% of all 6 unique shipped IRs up to 6.02 s).
const MAX_IR_DURATION_S: f64 = 6.05;
/// Trailing silence threshold (`~-96 dB`, `< 0.5 LSB` in 16-bit PCM).
const IR_TRIM_THRESHOLD: f32 = 1.5e-5;
/// FMOD `fmod.dll!0x1800f5b68` linear ramp duration (samples) for wet-gain changes.
const WET_RAMP_SAMPLES: u16 = 128;

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// FMOD ConvolutionReverb dB-to-linear gain (`fmod.dll!0x1800f4ed0`: `<= -79.5 dB -> 0.0`).
#[inline]
pub(crate) fn conv_db_to_lin(db: f32) -> f32 {
    let db = sanitize_f32(db, 0.0);
    if db <= -79.5 {
        0.0
    } else {
        10.0f32.powf(db.clamp(-80.0, 10.0) * 0.05)
    }
}

/// Rate-scaled power-of-two UPOLS partition size `B(sr)` (~10.67 ms per partition).
#[inline]
pub(crate) fn partition_block_size_for_sr(sample_rate: f32) -> usize {
    let sr = normalize_sample_rate(sample_rate);
    if sr <= 28_000.0 {
        256
    } else if sr <= 64_000.0 {
        512
    } else if sr <= 128_000.0 {
        1024
    } else if sr <= 256_000.0 {
        2048
    } else {
        4096
    }
}

/// Pure-Rust half-size (`M = N / 2`) real-to-complex / complex-to-real FFT plan (`N = 2 * B`).
/// Zero `unsafe`, zero RT heap allocations.
#[derive(Debug, Clone)]
pub(crate) struct RealFftPlan {
    n: usize,
    m: usize,
    bitrev: Box<[usize]>,
    /// Precomputed twiddles for `M`-point radix-2 complex FFT (`exp(-i * 2*pi * k / M)` for `k = 0..M/2`).
    tw_re: Box<[f32]>,
    tw_im: Box<[f32]>,
    /// Precomputed real-unpack twiddles (`exp(-i * 2*pi * k / N)` for `k = 0..=M/2`).
    rtw_re: Box<[f32]>,
    rtw_im: Box<[f32]>,
}

impl RealFftPlan {
    /// Builds a real FFT plan for real transform length `n = 2 * block_size` (`block_size >= 4`,
    /// power of two).
    #[must_use]
    pub(crate) fn new(block_size: usize) -> Self {
        let m = block_size.max(4).next_power_of_two();
        let n = m * 2;
        let bits = m.trailing_zeros();

        let mut bitrev = vec![0usize; m];
        for (i, slot) in bitrev.iter_mut().enumerate() {
            *slot = i.reverse_bits() >> (usize::BITS - bits);
        }

        let half_m = m / 2;
        let mut tw_re = vec![0.0f32; half_m];
        let mut tw_im = vec![0.0f32; half_m];
        for k in 0..half_m {
            let ang = -TAU * (k as f64) / (m as f64);
            tw_re[k] = ang.cos() as f32;
            tw_im[k] = ang.sin() as f32;
        }

        let mut rtw_re = vec![0.0f32; half_m + 1];
        let mut rtw_im = vec![0.0f32; half_m + 1];
        for k in 0..=half_m {
            let ang = -TAU * (k as f64) / (n as f64);
            rtw_re[k] = ang.cos() as f32;
            rtw_im[k] = ang.sin() as f32;
        }

        Self {
            n,
            m,
            bitrev: bitrev.into_boxed_slice(),
            tw_re: tw_re.into_boxed_slice(),
            tw_im: tw_im.into_boxed_slice(),
            rtw_re: rtw_re.into_boxed_slice(),
            rtw_im: rtw_im.into_boxed_slice(),
        }
    }

    /// In-place `M`-point iterative radix-2 Cooley-Tukey complex FFT (forward or unnormalized inverse).
    fn fft_m_inplace(&self, re: &mut [f32], im: &mut [f32], inverse: bool) {
        let m = self.m;
        debug_assert_eq!(re.len(), m);
        debug_assert_eq!(im.len(), m);

        for i in 0..m {
            let j = self.bitrev[i];
            if i < j {
                re.swap(i, j);
                im.swap(i, j);
            }
        }

        let tw_sign = if inverse { -1.0f32 } else { 1.0f32 };
        let mut len = 2usize;
        while len <= m {
            let half = len >> 1;
            let step = m / len;
            let mut start = 0usize;
            while start < m {
                for j in 0..half {
                    let tw_idx = j * step;
                    let wr = self.tw_re[tw_idx];
                    let wi = self.tw_im[tw_idx] * tw_sign;
                    let u = start + j;
                    let v = u + half;
                    let vr = re[v];
                    let vi = im[v];
                    let tr = wr * vr - wi * vi;
                    let ti = wr * vi + wi * vr;
                    let ur = re[u];
                    let ui = im[u];
                    re[u] = ur + tr;
                    im[u] = ui + ti;
                    re[v] = ur - tr;
                    im[v] = ui - ti;
                }
                start += len;
            }
            len <<= 1;
        }
    }

    /// Forward `N`-point real FFT: `time[0..N] -> (out_re[0..=M], out_im[0..=M])`, using
    /// caller-owned pre-allocated `scratch_re[0..M]` & `scratch_im[0..M]`.
    pub(crate) fn rfft_forward(
        &self,
        time: &[f32],
        scratch_re: &mut [f32],
        scratch_im: &mut [f32],
        out_re: &mut [f32],
        out_im: &mut [f32],
    ) {
        let m = self.m;
        debug_assert_eq!(time.len(), self.n);
        debug_assert_eq!(scratch_re.len(), m);
        debug_assert_eq!(scratch_im.len(), m);
        debug_assert_eq!(out_re.len(), m + 1);
        debug_assert_eq!(out_im.len(), m + 1);

        for k in 0..m {
            scratch_re[k] = time[2 * k];
            scratch_im[k] = time[2 * k + 1];
        }
        self.fft_m_inplace(scratch_re, scratch_im, false);

        // DC and Nyquist bins.
        let z0_re = scratch_re[0];
        let z0_im = scratch_im[0];
        out_re[0] = z0_re + z0_im;
        out_im[0] = 0.0;
        out_re[m] = z0_re - z0_im;
        out_im[m] = 0.0;

        let half_m = m / 2;
        for k in 1..half_m {
            let mk = m - k;
            let za_re = scratch_re[k];
            let za_im = scratch_im[k];
            let zb_re = scratch_re[mk];
            let zb_im = -scratch_im[mk];

            let e_re = 0.5 * (za_re + zb_re);
            let e_im = 0.5 * (za_im + zb_im);
            let o_re = 0.5 * (za_im - zb_im);
            let o_im = -0.5 * (za_re - zb_re);

            let wr = self.rtw_re[k];
            let wi = self.rtw_im[k];
            let t_re = wr * o_re - wi * o_im;
            let t_im = wr * o_im + wi * o_re;

            out_re[k] = e_re + t_re;
            out_im[k] = e_im + t_im;
            out_re[mk] = e_re - t_re;
            out_im[mk] = t_im - e_im;
        }
        // Midpoint bin `k = M / 2`.
        out_re[half_m] = scratch_re[half_m];
        out_im[half_m] = -scratch_im[half_m];
    }

    /// Unnormalized inverse `N`-point real FFT: `(in_re[0..=M], in_im[0..=M]) -> out_time[0..N]`
    /// scaled by `M = B = N / 2` (exact unity when spectra already include `1 / B`).
    pub(crate) fn irfft_unscaled(
        &self,
        in_re: &[f32],
        in_im: &[f32],
        scratch_re: &mut [f32],
        scratch_im: &mut [f32],
        out_time: &mut [f32],
    ) {
        let m = self.m;
        debug_assert_eq!(in_re.len(), m + 1);
        debug_assert_eq!(in_im.len(), m + 1);
        debug_assert_eq!(scratch_re.len(), m);
        debug_assert_eq!(scratch_im.len(), m);
        debug_assert_eq!(out_time.len(), self.n);

        scratch_re[0] = 0.5 * (in_re[0] + in_re[m]);
        scratch_im[0] = 0.5 * (in_re[0] - in_re[m]);

        let half_m = m / 2;
        for k in 1..half_m {
            let mk = m - k;
            let xa_re = in_re[k];
            let xa_im = in_im[k];
            let xb_re = in_re[mk];
            let xb_im = -in_im[mk];

            let e_re = 0.5 * (xa_re + xb_re);
            let e_im = 0.5 * (xa_im + xb_im);
            let d_re = 0.5 * (xa_re - xb_re);
            let d_im = 0.5 * (xa_im - xb_im);

            // Multiply `D` by `conj(W)` where `W = (rtw_re, rtw_im)`.
            let wr = self.rtw_re[k];
            let wi = -self.rtw_im[k];
            let o_re = wr * d_re - wi * d_im;
            let o_im = wr * d_im + wi * d_re;

            // `Z[k] = E + i*O`, `Z[M-k] = conj(E - i*O)`.
            scratch_re[k] = e_re - o_im;
            scratch_im[k] = e_im + o_re;
            scratch_re[mk] = e_re + o_im;
            scratch_im[mk] = o_re - e_im;
        }
        scratch_re[half_m] = in_re[half_m];
        scratch_im[half_m] = -in_im[half_m];

        self.fft_m_inplace(scratch_re, scratch_im, true);

        for k in 0..m {
            out_time[2 * k] = scratch_re[k];
            out_time[2 * k + 1] = scratch_im[k];
        }
    }
}

/// Pre-transformed, read-only hybrid zero-latency UPOLS IR representation for one channel:
/// - Partition `0` (`h[0..len0]`, reversed into `ir0_rev`) is convolved directly in time domain
///   for exact 0-sample dry/wet alignment (`fmod.dll!0x1800f59d0`, `A3b-O2-4`).
/// - Tail partitions `1..=tail_partitions` are stored as `tail_partitions * K` SoA spectra
///   pre-scaled by `1 / B` and shared cheaply via `Arc` across clones.
#[derive(Debug, Clone)]
struct CompiledIrChannel {
    ir0_rev: Arc<[f32]>,
    tail_partitions: usize,
    ir_re: Arc<[f32]>,
    ir_im: Arc<[f32]>,
    ir_len_samples: usize,
}

#[inline]
fn dot_product(a: &[f32], b: &[f32]) -> f32 {
    debug_assert_eq!(a.len(), b.len());
    let mut acc = 0.0f32;
    for (&x, &h) in a.iter().zip(b.iter()) {
        acc += x * h;
    }
    acc
}

impl CompiledIrChannel {
    fn compile(time_ir: &[f32], plan: &RealFftPlan, block_size: usize) -> Self {
        let len = time_ir.len();
        let len0 = len.min(block_size);
        let mut ir0_rev = vec![0.0f32; len0];
        for i in 0..len0 {
            ir0_rev[i] = time_ir[len0 - 1 - i];
        }

        let tail_partitions = len.saturating_sub(block_size).div_ceil(block_size);
        let bins = block_size + 1;
        let inv_b = 1.0 / (block_size as f32);

        let mut ir_re = vec![0.0f32; tail_partitions * bins];
        let mut ir_im = vec![0.0f32; tail_partitions * bins];
        if tail_partitions > 0 {
            let mut padded = vec![0.0f32; block_size * 2];
            let mut scratch_re = vec![0.0f32; block_size];
            let mut scratch_im = vec![0.0f32; block_size];

            for tp in 0..tail_partitions {
                padded.fill(0.0);
                let start = (tp + 1) * block_size;
                let end = (start + block_size).min(len);
                if start < end {
                    padded[..(end - start)].copy_from_slice(&time_ir[start..end]);
                }
                let base = tp * bins;
                plan.rfft_forward(
                    &padded,
                    &mut scratch_re,
                    &mut scratch_im,
                    &mut ir_re[base..base + bins],
                    &mut ir_im[base..base + bins],
                );
                for k in 0..bins {
                    ir_re[base + k] *= inv_b;
                    ir_im[base + k] *= inv_b;
                }
            }
        }

        Self {
            ir0_rev: Arc::from(ir0_rev.into_boxed_slice()),
            tail_partitions,
            ir_re: Arc::from(ir_re.into_boxed_slice()),
            ir_im: Arc::from(ir_im.into_boxed_slice()),
            ir_len_samples: len,
        }
    }
}

/// Folds raw FMOD `DATA` PCM16 IR channels to stereo `(L, R)` using exact `fmod.dll!0x1800f5e50`
/// downmix matrices (`1ch` mono -> `0.7071`, `2ch` direct, `8ch` 7.1 -> Stereo).
/// Returns `(left, right_opt)` where `right_opt` is `None` for 1-channel IRs (enabling shared mono
/// stereo UPOLS when `linked == true`).
fn fold_fmod_ir_to_stereo(ir: &FmodConvolutionIr) -> (Vec<f32>, Option<Vec<f32>>) {
    fold_fmod_ir_to_stereo_with_gains(ir, None)
}

fn fold_fmod_ir_to_stereo_with_gains(
    ir: &FmodConvolutionIr,
    ch_gains: Option<&[f32; 8]>,
) -> (Vec<f32>, Option<Vec<f32>>) {
    let ch = usize::from(ir.channels);
    let frames = ir.frame_count();
    if ch == 0 || frames == 0 {
        return (Vec::new(), None);
    }
    let g = ch_gains.copied().unwrap_or([1.0; 8]);
    const SCALE_I16: f32 = 1.0 / 32_768.0; // exact `fmod.dll!0x180063085` constant `0x38000000`
    if ch == 1 {
        let mut mono = Vec::with_capacity(frames);
        for &s in &ir.pcm_i16[..frames] {
            mono.push(f32::from(s) * SCALE_I16 * g[0] * FRAC_1_SQRT_2);
        }
        return (mono, None);
    }
    let mut left = Vec::with_capacity(frames);
    let mut right = Vec::with_capacity(frames);
    for frame in ir.pcm_i16.chunks_exact(ch) {
        let (l, r) = match ch {
            2 => (
                f32::from(frame[0]) * SCALE_I16 * g[0],
                f32::from(frame[1]) * SCALE_I16 * g[1],
            ),
            8 => {
                // FMOD 7.1 -> Stereo matrix (`fmod.dll!0x1800f5e50` / `0x1801b3fc0`):
                // L = c0 + 0.7071*c2 + 0.7071*c4 + 0.596*c6
                // R = c1 + 0.7071*c2 + 0.7071*c5 + 0.596*c7
                let c0 = f32::from(frame[0]) * SCALE_I16 * g[0];
                let c1 = f32::from(frame[1]) * SCALE_I16 * g[1];
                let c2 = f32::from(frame[2]) * SCALE_I16 * g[2];
                let c4 = f32::from(frame[4]) * SCALE_I16 * g[4];
                let c5 = f32::from(frame[5]) * SCALE_I16 * g[5];
                let c6 = f32::from(frame[6]) * SCALE_I16 * g[6];
                let c7 = f32::from(frame[7]) * SCALE_I16 * g[7];
                (
                    c0 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c4 + 0.596 * c6,
                    c1 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c5 + 0.596 * c7,
                )
            }
            4 => {
                // FMOD Quad -> Stereo (`fmod.dll!0x1800f5e50`, `edx=2, r8d=4`):
                // `L = FL + 0.7071*RL`, `R = FR + 0.7071*RR`.
                let c0 = f32::from(frame[0]) * SCALE_I16 * g[0];
                let c1 = f32::from(frame[1]) * SCALE_I16 * g[1];
                let c2 = f32::from(frame[2]) * SCALE_I16 * g[2];
                let c3 = f32::from(frame[3]) * SCALE_I16 * g[3];
                (c0 + FRAC_1_SQRT_2 * c2, c1 + FRAC_1_SQRT_2 * c3)
            }
            5 => {
                // FMOD 5.0 (FL, FR, C, RL, RR) -> Stereo (`REG-A3b-1`: applies per-channel trims `g[0..5]`):
                // `L = FL + 0.7071*C + 0.7071*RL`, `R = FR + 0.7071*C + 0.7071*RR`.
                let c0 = f32::from(frame[0]) * SCALE_I16 * g[0];
                let c1 = f32::from(frame[1]) * SCALE_I16 * g[1];
                let c2 = f32::from(frame[2]) * SCALE_I16 * g[2];
                let c3 = f32::from(frame[3]) * SCALE_I16 * g[3];
                let c4 = f32::from(frame[4]) * SCALE_I16 * g[4];
                (
                    c0 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c3,
                    c1 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c4,
                )
            }
            6 => {
                // FMOD 5.1 (FL, FR, C, LFE, RL, RR) -> Stereo (drops LFE ch3, applies `g[0..6]`):
                // `L = FL + 0.7071*C + 0.7071*RL`, `R = FR + 0.7071*C + 0.7071*RR`.
                let c0 = f32::from(frame[0]) * SCALE_I16 * g[0];
                let c1 = f32::from(frame[1]) * SCALE_I16 * g[1];
                let c2 = f32::from(frame[2]) * SCALE_I16 * g[2];
                let c4 = f32::from(frame[4]) * SCALE_I16 * g[4];
                let c5 = f32::from(frame[5]) * SCALE_I16 * g[5];
                (
                    c0 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c4,
                    c1 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c5,
                )
            }
            12 => {
                // FMOD `fmod.dll!0x180057d86..0x180057d97` (`A3b-O2-9`): `12ch` (`7.1.4`) is
                // clamped to `8ch` (`7.1`) bed on stereo downmix, dropping height channels `c8..c11`.
                let c0 = f32::from(frame[0]) * SCALE_I16 * g[0];
                let c1 = f32::from(frame[1]) * SCALE_I16 * g[1];
                let c2 = f32::from(frame[2]) * SCALE_I16 * g[2];
                let c4 = f32::from(frame[4]) * SCALE_I16 * g[4];
                let c5 = f32::from(frame[5]) * SCALE_I16 * g[5];
                let c6 = f32::from(frame[6]) * SCALE_I16 * g[6];
                let c7 = f32::from(frame[7]) * SCALE_I16 * g[7];
                (
                    c0 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c4 + 0.596 * c6,
                    c1 + FRAC_1_SQRT_2 * c2 + FRAC_1_SQRT_2 * c5 + 0.596 * c7,
                )
            }
            _ => {
                let mut l_acc = f32::from(frame[0]) * SCALE_I16 * g[0];
                let mut r_acc = f32::from(frame[1]) * SCALE_I16 * g[1];
                if ch >= 3 {
                    let c = f32::from(frame[2]) * SCALE_I16 * g[2] * FRAC_1_SQRT_2;
                    l_acc += c;
                    r_acc += c;
                }
                for (ci, &sample) in frame.iter().enumerate().skip(4) {
                    let gi = g.get(ci).copied().unwrap_or(1.0);
                    let v = f32::from(sample) * SCALE_I16 * gi * FRAC_1_SQRT_2;
                    if ci.is_multiple_of(2) {
                        l_acc += v;
                    } else {
                        r_acc += v;
                    }
                }
                (l_acc, r_acc)
            }
        };
        left.push(l);
        right.push(r);
    }
    (left, Some(right))
}

/// Trims trailing sub-`-96 dB` zeros, caps length at `MAX_IR_DURATION_S` (with a 32 ms half-Hann
/// fade-out if truncated), and resamples `48_000 Hz -> target_sr` via 24-tap Blackman-windowed
/// sinc scaled by `48_000 / target_sr` to preserve transfer magnitude `|H(f)|` (including full
/// symmetric support around sample 0 so direct-sound peaks at `k = 0` are never truncated).
fn prepare_ir_channel(src: &[f32], target_sr: f32) -> Vec<f32> {
    let dst_sr = f64::from(normalize_sample_rate(target_sr));
    let mut last_nz = src.len();
    while last_nz > 1 && src[last_nz - 1].abs() < IR_TRIM_THRESHOLD {
        last_nz -= 1;
    }
    let max_src = (IR_NATIVE_SAMPLE_RATE_HZ * MAX_IR_DURATION_S).round() as usize;
    let trimmed_len = last_nz.min(max_src);
    if trimmed_len == 0 {
        return Vec::new();
    }
    let mut base = src[..trimmed_len].to_vec();
    if last_nz > max_src {
        let fade = ((IR_NATIVE_SAMPLE_RATE_HZ * 0.032) as usize).min(base.len());
        let start = base.len() - fade;
        for (i, s) in base[start..].iter_mut().enumerate() {
            let t = (i as f32) / (fade.max(1) as f32);
            *s *= 0.5 * (1.0 + (t * std::f32::consts::PI).cos());
        }
    }

    if (dst_sr - IR_NATIVE_SAMPLE_RATE_HZ).abs() < 0.5 {
        return base;
    }

    let ratio = IR_NATIVE_SAMPLE_RATE_HZ / dst_sr; // src step per dst sample
    // Exact Nyquist interpolation (`cutoff = 1.0`) when upsampling (`dst_sr >= 48 kHz`) and
    // anti-aliased `0.95 * (dst_sr / 48 kHz)` when downsampling (`dst_sr < 48 kHz`).
    let cutoff = if dst_sr < IR_NATIVE_SAMPLE_RATE_HZ {
        (dst_sr / IR_NATIVE_SAMPLE_RATE_HZ) * 0.95
    } else {
        1.0
    };
    let half_taps = 12isize;
    let half_f = half_taps as f64;
    let lead_dst = (half_f / ratio).ceil() as isize;
    let core_dst_len = ((base.len() as f64) / ratio).ceil().max(1.0) as isize;
    // Causal zero-latency start (`n_start = 0`, `A3b-O2-4`): bin-centered grid
    // `pos = (n + 0.5) * ratio - 0.5` aligns destination bin 0 to source bin 0 (`[-0.5, +0.5]`)
    // across all sample rates with zero pre-delay and symmetric direct-peak energy preservation.
    let n_start = 0isize;
    let n_end = core_dst_len + lead_dst;
    // Scale impulse by `sr_src / sr_dst` so convolution gain `|H(f)|` stays rate-invariant.
    let amp_scale = ratio;

    let mut out = Vec::with_capacity((n_end - n_start).max(1) as usize);
    let max_idx = (base.len() - 1) as isize;
    for n in n_start..n_end {
        let pos = (n as f64 + 0.5) * ratio - 0.5;
        let center = pos.floor() as isize;
        let mut acc = 0.0f64;
        for k in -half_taps..=half_taps {
            let idx = center + k;
            if idx < 0 || idx > max_idx {
                continue;
            }
            let x = pos - (idx as f64);
            if x.abs() >= half_f {
                continue;
            }
            let sinc = if x.abs() < 1e-12 {
                cutoff
            } else {
                let px = std::f64::consts::PI * x;
                (px * cutoff).sin() / px
            };
            let u = std::f64::consts::PI * x / half_f;
            let blackman = 0.42 + 0.5 * u.cos() + 0.08 * (2.0 * u).cos();
            acc += f64::from(base[idx as usize]) * sinc * blackman;
        }
        let v = (acc * amp_scale) as f32;
        out.push(if v.is_finite() { v } else { 0.0 });
    }
    out
}

/// Evaluates FMOD `BEFF/LIST[PRPS]` `pid == 1001` (`Wet Level`) curves in dB (`<= -79.5 -> 0.0`).
#[inline]
fn eval_wet_curves_linear(curves: &[FmodBoundCurve], eval_param: &impl Fn(&str) -> f32) -> f32 {
    let mut sum_db = 0.0f32;
    for c in curves {
        let pv = eval_param(&c.param_name);
        let raw = if c.curve.is_sorted_x() {
            c.curve.eval_sorted(pv)
        } else {
            c.curve.eval(pv)
        };
        let v = match &c.map {
            Some(m) if m.is_sorted_x() => m.eval_sorted(raw),
            Some(m) => m.eval(raw),
            None => raw,
        };
        let db = sanitize_f32(v, -80.0);
        if db <= -79.5 {
            return 0.0;
        }
        sum_db += db;
    }
    conv_db_to_lin(sum_db.clamp(-80.0, 10.0))
}

/// Contiguous modulo-free complex MAC over one FDL ring + one compiled IR channel (`acc += FDL * H`).
#[inline]
#[allow(clippy::too_many_arguments)]
fn accumulate_fdl_cmac(
    fdl_re: &[f32],
    fdl_im: &[f32],
    ir: &CompiledIrChannel,
    fdl_head: usize,
    partitions: usize,
    bins: usize,
    acc_re: &mut [f32],
    acc_im: &mut [f32],
) {
    acc_re.fill(0.0);
    acc_im.fill(0.0);

    // Part 1: `p = 0..=fdl_head` -> FDL slot `fdl_head - p` (no wraparound).
    for p in 0..=fdl_head {
        let f_base = (fdl_head - p) * bins;
        let h_base = p * bins;
        let fr = &fdl_re[f_base..f_base + bins];
        let fi = &fdl_im[f_base..f_base + bins];
        let hr = &ir.ir_re[h_base..h_base + bins];
        let hi = &ir.ir_im[h_base..h_base + bins];
        for k in 0..bins {
            let a = fr[k];
            let b = fi[k];
            let c = hr[k];
            let d = hi[k];
            acc_re[k] += a * c - b * d;
            acc_im[k] += a * d + b * c;
        }
    }
    // Part 2: `p = fdl_head + 1..partitions` -> FDL slot `partitions + fdl_head - p`.
    for p in (fdl_head + 1)..partitions {
        let f_base = (partitions + fdl_head - p) * bins;
        let h_base = p * bins;
        let fr = &fdl_re[f_base..f_base + bins];
        let fi = &fdl_im[f_base..f_base + bins];
        let hr = &ir.ir_re[h_base..h_base + bins];
        let hi = &ir.ir_im[h_base..h_base + bins];
        for k in 0..bins {
            let a = fr[k];
            let b = fi[k];
            let c = hr[k];
            let d = hi[k];
            acc_re[k] += a * c - b * d;
            acc_im[k] += a * d + b * c;
        }
    }
}

/// 1->1 mono UPOLS partitioned convolver used inside public `BusDspChain`.
#[derive(Debug, Clone)]
pub(crate) struct MonoPartitionedConvolver {
    plan: Arc<RealFftPlan>,
    block_size: usize,
    bins: usize,
    partitions: usize,
    ir: CompiledIrChannel,
    in_overlap: Box<[f32]>,
    fdl_re: Box<[f32]>,
    fdl_im: Box<[f32]>,
    out_block: Box<[f32]>,
    acc_re: Box<[f32]>,
    acc_im: Box<[f32]>,
    fft_re: Box<[f32]>,
    fft_im: Box<[f32]>,
    ifft_time: Box<[f32]>,
    pos: usize,
    fdl_head: usize,
    dry_gain: f32,
    static_wet_gain: f32,
    wet_gain: f32,
    wet_target: f32,
    wet_step: f32,
    wet_ramp_rem: u16,
    wet_initialized: bool,
    wet_curves: Vec<FmodBoundCurve>,
}

impl MonoPartitionedConvolver {
    pub(crate) fn new(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        wet_db: f32,
        dry_db: f32,
        wet_curves: &[FmodBoundCurve],
    ) -> Option<Self> {
        Self::new_with_block_size(
            ir_raw,
            sample_rate,
            partition_block_size_for_sr(sample_rate),
            wet_db,
            dry_db,
            wet_curves,
        )
    }

    pub(crate) fn new_with_block_size(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        block_size: usize,
        wet_db: f32,
        dry_db: f32,
        wet_curves: &[FmodBoundCurve],
    ) -> Option<Self> {
        let (l_raw, r_opt) = fold_fmod_ir_to_stereo(ir_raw);
        if l_raw.is_empty() {
            return None;
        }
        let mono_src: Vec<f32> = if let Some(r_raw) = r_opt {
            l_raw
                .iter()
                .zip(&r_raw)
                .map(|(&l, &r)| 0.5 * (l + r))
                .collect()
        } else {
            // Undo `FRAC_1_SQRT_2` stereo-fold for 1->1 mono channel parity.
            l_raw.into_iter().map(|s| s * std::f32::consts::SQRT_2).collect()
        };
        let prepared = prepare_ir_channel(&mono_src, sample_rate);
        if prepared.is_empty() {
            return None;
        }
        let b = block_size.max(4).next_power_of_two();
        let plan = Arc::new(RealFftPlan::new(b));
        let ir = CompiledIrChannel::compile(&prepared, &plan, b);
        let partitions = ir.tail_partitions;
        let bins = b + 1;
        let static_wet_gain = conv_db_to_lin(wet_db);
        let dry_gain = conv_db_to_lin(dry_db);
        let has_auto = !wet_curves.is_empty();

        Some(Self {
            plan,
            block_size: b,
            bins,
            partitions,
            ir,
            in_overlap: vec![0.0; b * 2].into_boxed_slice(),
            fdl_re: vec![0.0; partitions * bins].into_boxed_slice(),
            fdl_im: vec![0.0; partitions * bins].into_boxed_slice(),
            out_block: vec![0.0; b].into_boxed_slice(),
            acc_re: vec![0.0; bins].into_boxed_slice(),
            acc_im: vec![0.0; bins].into_boxed_slice(),
            fft_re: vec![0.0; b].into_boxed_slice(),
            fft_im: vec![0.0; b].into_boxed_slice(),
            ifft_time: vec![0.0; b * 2].into_boxed_slice(),
            pos: 0,
            fdl_head: 0,
            dry_gain,
            static_wet_gain,
            wet_gain: if has_auto { 0.0 } else { static_wet_gain },
            wet_target: if has_auto { 0.0 } else { static_wet_gain },
            wet_step: 0.0,
            wet_ramp_rem: 0,
            wet_initialized: !has_auto,
            wet_curves: wet_curves.to_vec(),
        })
    }

    pub(crate) fn reset(&mut self) {
        self.in_overlap.fill(0.0);
        self.fdl_re.fill(0.0);
        self.fdl_im.fill(0.0);
        self.out_block.fill(0.0);
        self.acc_re.fill(0.0);
        self.acc_im.fill(0.0);
        self.fft_re.fill(0.0);
        self.fft_im.fill(0.0);
        self.ifft_time.fill(0.0);
        self.pos = 0;
        self.fdl_head = 0;
        if self.wet_curves.is_empty() {
            self.wet_gain = self.static_wet_gain;
            self.wet_target = self.static_wet_gain;
            self.wet_initialized = true;
        } else {
            self.wet_gain = 0.0;
            self.wet_target = 0.0;
            self.wet_initialized = false;
        }
        self.wet_step = 0.0;
        self.wet_ramp_rem = 0;
    }

    pub(crate) fn update_params(&mut self, eval_param: &impl Fn(&str) -> f32) {
        if self.wet_curves.is_empty() {
            return;
        }
        let target = eval_wet_curves_linear(&self.wet_curves, eval_param);
        if !self.wet_initialized {
            self.wet_gain = target;
            self.wet_target = target;
            self.wet_step = 0.0;
            self.wet_ramp_rem = 0;
            self.wet_initialized = true;
        } else if (target - self.wet_target).abs() > 1e-6 {
            self.wet_target = target;
            self.wet_step = (target - self.wet_gain) / f32::from(WET_RAMP_SAMPLES);
            self.wet_ramp_rem = WET_RAMP_SAMPLES;
        }
    }

    #[inline]
    pub(crate) fn block_size(&self) -> usize {
        self.block_size
    }

    #[inline]
    pub(crate) fn ringout_samples(&self) -> usize {
        if self.wet_gain > 1e-6 || self.wet_target > 1e-6 || !self.wet_curves.is_empty() {
            self.ir
                .ir_len_samples
                .saturating_add(self.block_size)
                .saturating_add(usize::from(WET_RAMP_SAMPLES))
        } else {
            0
        }
    }

    fn process_block_fft(&mut self) {
        let b = self.block_size;
        if self.partitions > 0 {
            let bins = self.bins;
            let f_base = self.fdl_head * bins;

            self.plan.rfft_forward(
                &self.in_overlap,
                &mut self.fft_re,
                &mut self.fft_im,
                &mut self.fdl_re[f_base..f_base + bins],
                &mut self.fdl_im[f_base..f_base + bins],
            );
            accumulate_fdl_cmac(
                &self.fdl_re,
                &self.fdl_im,
                &self.ir,
                self.fdl_head,
                self.partitions,
                bins,
                &mut self.acc_re,
                &mut self.acc_im,
            );
            self.plan.irfft_unscaled(
                &self.acc_re,
                &self.acc_im,
                &mut self.fft_re,
                &mut self.fft_im,
                &mut self.ifft_time,
            );

            for k in 0..b {
                let v = self.ifft_time[b + k];
                self.out_block[k] = if v.is_finite() && v.abs() >= 1e-25 {
                    v
                } else {
                    0.0
                };
            }

            self.fdl_head = if self.fdl_head + 1 >= self.partitions {
                0
            } else {
                self.fdl_head + 1
            };
        }

        self.in_overlap.copy_within(b..2 * b, 0);
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn process(&mut self, x: f32) -> f32 {
        self.process_with_activity(x).0
    }

    /// Processes one mono sample with zero dry/wet latency (`A3b-O2-4`: direct FIR partition 0
    /// plus UPOLS FDL tail partitions `1..P`) and returns `(output, pre_wet_activity)` so discrete
    /// event dormancy tracks live FDL tail energy even while an automated `Wet Level` curve is at 0.
    #[inline]
    pub(crate) fn process_with_activity(&mut self, x: f32) -> (f32, f32) {
        let xc = if x.is_finite() { x } else { 0.0 };
        if self.wet_ramp_rem > 0 {
            self.wet_gain += self.wet_step;
            self.wet_ramp_rem -= 1;
            if self.wet_ramp_rem == 0 {
                self.wet_gain = self.wet_target;
                self.wet_step = 0.0;
            }
        }
        let b = self.block_size;
        let idx = b + self.pos;
        self.in_overlap[idx] = xc;
        let len0 = self.ir.ir0_rev.len();
        let wet0 = dot_product(&self.in_overlap[idx + 1 - len0..=idx], &self.ir.ir0_rev);
        let wet = wet0 + self.out_block[self.pos];
        self.pos += 1;
        if self.pos >= b {
            self.pos = 0;
            self.process_block_fft();
        }
        let y = xc * self.dry_gain + wet * self.wet_gain;
        let out_clean = if y.is_finite() && y.abs() >= 1e-25 {
            y
        } else {
            0.0
        };
        let wet_act = if wet.is_finite() { wet.abs() } else { 0.0 };
        (out_clean, wet_act)
    }
}

#[derive(Debug, Clone)]
enum StereoConvolverRouting {
    /// 1-channel IR with `linked == true`: 1 FDL, 1 cMAC, 1 IRFFT copied to L & R.
    MonoToStereoShared { ir: CompiledIrChannel },
    /// 2-channel or 7.1-folded IR with `linked == true`: 1 shared mono FDL, 2 IR spectra, 2 IRFFTs.
    LinkedStereo {
        ir_l: CompiledIrChannel,
        ir_r: CompiledIrChannel,
    },
    /// Unlinked (`linked == false`): 2 independent L/R FDLs, 2 IR spectra, 2 IRFFTs.
    DualStereo {
        ir_l: CompiledIrChannel,
        ir_r: CompiledIrChannel,
    },
}

/// Native stereo UPOLS partitioned convolver preserving 2ch and FMOD 7.1->Stereo IR width while
/// sharing a single FDL when `linked == true` (`77/77` shipped RSF bank instances).
#[derive(Debug, Clone)]
pub(crate) struct StereoPartitionedConvolver {
    plan: Arc<RealFftPlan>,
    block_size: usize,
    bins: usize,
    partitions: usize,
    ir_len_samples: usize,
    routing: StereoConvolverRouting,
    in_overlap_l: Box<[f32]>,
    in_overlap_r: Box<[f32]>,
    fdl_l_re: Box<[f32]>,
    fdl_l_im: Box<[f32]>,
    fdl_r_re: Box<[f32]>,
    fdl_r_im: Box<[f32]>,
    out_block_l: Box<[f32]>,
    out_block_r: Box<[f32]>,
    acc_re: Box<[f32]>,
    acc_im: Box<[f32]>,
    fft_re: Box<[f32]>,
    fft_im: Box<[f32]>,
    ifft_time: Box<[f32]>,
    pos: usize,
    fdl_head: usize,
    dry_gain_l: f32,
    dry_gain_r: f32,
    static_wet_gain: f32,
    wet_gain: f32,
    wet_target: f32,
    wet_step: f32,
    wet_ramp_rem: u16,
    wet_initialized: bool,
    wet_curves: Vec<FmodBoundCurve>,
}

impl StereoPartitionedConvolver {
    #[cfg(test)]
    pub(crate) fn new(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        wet_db: f32,
        dry_db: f32,
        linked: bool,
        wet_curves: &[FmodBoundCurve],
    ) -> Option<Self> {
        Self::new_with_block_size_and_channel_gains(
            ir_raw,
            sample_rate,
            partition_block_size_for_sr(sample_rate),
            wet_db,
            dry_db,
            linked,
            wet_curves,
            None,
        )
    }

    pub(crate) fn new_with_channel_gains(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        wet_db: f32,
        dry_db: f32,
        linked: bool,
        wet_curves: &[FmodBoundCurve],
        ch_gains: Option<&[f32; 8]>,
    ) -> Option<Self> {
        Self::new_with_block_size_and_channel_gains(
            ir_raw,
            sample_rate,
            partition_block_size_for_sr(sample_rate),
            wet_db,
            dry_db,
            linked,
            wet_curves,
            ch_gains,
        )
    }

    #[cfg(test)]
    pub(crate) fn new_with_block_size(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        block_size: usize,
        wet_db: f32,
        dry_db: f32,
        linked: bool,
        wet_curves: &[FmodBoundCurve],
    ) -> Option<Self> {
        Self::new_with_block_size_and_channel_gains(
            ir_raw,
            sample_rate,
            block_size,
            wet_db,
            dry_db,
            linked,
            wet_curves,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new_with_block_size_and_channel_gains(
        ir_raw: &FmodConvolutionIr,
        sample_rate: f32,
        block_size: usize,
        wet_db: f32,
        dry_db: f32,
        linked: bool,
        wet_curves: &[FmodBoundCurve],
        ch_gains: Option<&[f32; 8]>,
    ) -> Option<Self> {
        let (l_folded, r_folded_opt) = fold_fmod_ir_to_stereo_with_gains(ir_raw, ch_gains);
        if l_folded.is_empty() {
            return None;
        }
        let l_prep = prepare_ir_channel(&l_folded, sample_rate);
        if l_prep.is_empty() {
            return None;
        }
        let b = block_size.max(4).next_power_of_two();
        let plan = Arc::new(RealFftPlan::new(b));
        let bins = b + 1;

        let (routing, partitions, ir_len_samples, needs_r_fdl, needs_r_out) =
            if let Some(r_folded) = r_folded_opt {
                let r_prep = prepare_ir_channel(&r_folded, sample_rate);
                let max_len = l_prep.len().max(r_prep.len());
                let mut l_pad = l_prep;
                let mut r_pad = r_prep;
                l_pad.resize(max_len, 0.0);
                r_pad.resize(max_len, 0.0);
                let ir_l = CompiledIrChannel::compile(&l_pad, &plan, b);
                let ir_r = CompiledIrChannel::compile(&r_pad, &plan, b);
                let p = ir_l.tail_partitions;
                if linked {
                    (
                        StereoConvolverRouting::LinkedStereo { ir_l, ir_r },
                        p,
                        max_len,
                        false,
                        true,
                    )
                } else {
                    (
                        StereoConvolverRouting::DualStereo { ir_l, ir_r },
                        p,
                        max_len,
                        true,
                        true,
                    )
                }
            } else {
                let ir = CompiledIrChannel::compile(&l_prep, &plan, b);
                let p = ir.tail_partitions;
                let len = ir.ir_len_samples;
                if linked {
                    (
                        StereoConvolverRouting::MonoToStereoShared { ir },
                        p,
                        len,
                        false,
                        false,
                    )
                } else {
                    let ir_r = ir.clone();
                    (
                        StereoConvolverRouting::DualStereo { ir_l: ir, ir_r },
                        p,
                        len,
                        true,
                        true,
                    )
                }
            };

        let static_wet_gain = conv_db_to_lin(wet_db);
        let base_dry_gain = conv_db_to_lin(dry_db);
        // `A3b-O1-7`: When folding a trailing surround `ChannelMix` (`ch_gains`) while dry > -79.5 dB,
        // apply its L/R trim gains `ch_gains[0..2]` to the dry stereo path too.
        let (dry_gain_l, dry_gain_r) = match ch_gains {
            Some(g) => (base_dry_gain * g[0], base_dry_gain * g[1]),
            None => (base_dry_gain, base_dry_gain),
        };
        let has_auto = !wet_curves.is_empty();

        Some(Self {
            plan,
            block_size: b,
            bins,
            partitions,
            ir_len_samples,
            routing,
            in_overlap_l: vec![0.0; b * 2].into_boxed_slice(),
            in_overlap_r: if needs_r_fdl {
                vec![0.0; b * 2].into_boxed_slice()
            } else {
                Box::new([])
            },
            fdl_l_re: vec![0.0; partitions * bins].into_boxed_slice(),
            fdl_l_im: vec![0.0; partitions * bins].into_boxed_slice(),
            fdl_r_re: if needs_r_fdl {
                vec![0.0; partitions * bins].into_boxed_slice()
            } else {
                Box::new([])
            },
            fdl_r_im: if needs_r_fdl {
                vec![0.0; partitions * bins].into_boxed_slice()
            } else {
                Box::new([])
            },
            out_block_l: vec![0.0; b].into_boxed_slice(),
            out_block_r: if needs_r_out {
                vec![0.0; b].into_boxed_slice()
            } else {
                Box::new([])
            },
            acc_re: vec![0.0; bins].into_boxed_slice(),
            acc_im: vec![0.0; bins].into_boxed_slice(),
            fft_re: vec![0.0; b].into_boxed_slice(),
            fft_im: vec![0.0; b].into_boxed_slice(),
            ifft_time: vec![0.0; b * 2].into_boxed_slice(),
            pos: 0,
            fdl_head: 0,
            dry_gain_l,
            dry_gain_r,
            static_wet_gain,
            wet_gain: if has_auto { 0.0 } else { static_wet_gain },
            wet_target: if has_auto { 0.0 } else { static_wet_gain },
            wet_step: 0.0,
            wet_ramp_rem: 0,
            wet_initialized: !has_auto,
            wet_curves: wet_curves.to_vec(),
        })
    }

    /// Zero-allocation in-place reset of all overlap/FDL/output buffers and ramp state.
    pub(crate) fn reset(&mut self) {
        self.in_overlap_l.fill(0.0);
        self.in_overlap_r.fill(0.0);
        self.fdl_l_re.fill(0.0);
        self.fdl_l_im.fill(0.0);
        self.fdl_r_re.fill(0.0);
        self.fdl_r_im.fill(0.0);
        self.out_block_l.fill(0.0);
        self.out_block_r.fill(0.0);
        self.acc_re.fill(0.0);
        self.acc_im.fill(0.0);
        self.fft_re.fill(0.0);
        self.fft_im.fill(0.0);
        self.ifft_time.fill(0.0);
        self.pos = 0;
        self.fdl_head = 0;
        if self.wet_curves.is_empty() {
            self.wet_gain = self.static_wet_gain;
            self.wet_target = self.static_wet_gain;
            self.wet_initialized = true;
        } else {
            self.wet_gain = 0.0;
            self.wet_target = 0.0;
            self.wet_initialized = false;
        }
        self.wet_step = 0.0;
        self.wet_ramp_rem = 0;
    }

    pub(crate) fn update_params(&mut self, eval_param: &impl Fn(&str) -> f32) {
        if self.wet_curves.is_empty() {
            return;
        }
        let target = eval_wet_curves_linear(&self.wet_curves, eval_param);
        if !self.wet_initialized {
            self.wet_gain = target;
            self.wet_target = target;
            self.wet_step = 0.0;
            self.wet_ramp_rem = 0;
            self.wet_initialized = true;
        } else if (target - self.wet_target).abs() > 1e-6 {
            self.wet_target = target;
            self.wet_step = (target - self.wet_gain) / f32::from(WET_RAMP_SAMPLES);
            self.wet_ramp_rem = WET_RAMP_SAMPLES;
        }
    }

    #[inline]
    pub(crate) fn block_size(&self) -> usize {
        self.block_size
    }

    #[inline]
    pub(crate) fn ringout_samples(&self) -> usize {
        if self.wet_gain > 1e-6 || self.wet_target > 1e-6 || !self.wet_curves.is_empty() {
            self.ir_len_samples
                .saturating_add(self.block_size)
                .saturating_add(usize::from(WET_RAMP_SAMPLES))
        } else {
            0
        }
    }

    fn process_block_fft(&mut self) {
        let b = self.block_size;
        if self.partitions > 0 {
            let bins = self.bins;
            let f_base = self.fdl_head * bins;

            // Forward RFFT left (or shared linked mono) input block into `fdl_l`.
            self.plan.rfft_forward(
                &self.in_overlap_l,
                &mut self.fft_re,
                &mut self.fft_im,
                &mut self.fdl_l_re[f_base..f_base + bins],
                &mut self.fdl_l_im[f_base..f_base + bins],
            );

            match &self.routing {
                StereoConvolverRouting::MonoToStereoShared { ir } => {
                    accumulate_fdl_cmac(
                        &self.fdl_l_re,
                        &self.fdl_l_im,
                        ir,
                        self.fdl_head,
                        self.partitions,
                        bins,
                        &mut self.acc_re,
                        &mut self.acc_im,
                    );
                    self.plan.irfft_unscaled(
                        &self.acc_re,
                        &self.acc_im,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.ifft_time,
                    );
                    for k in 0..b {
                        let v = self.ifft_time[b + k];
                        self.out_block_l[k] = if v.is_finite() && v.abs() >= 1e-25 {
                            v
                        } else {
                            0.0
                        };
                    }
                }
                StereoConvolverRouting::LinkedStereo { ir_l, ir_r } => {
                    accumulate_fdl_cmac(
                        &self.fdl_l_re,
                        &self.fdl_l_im,
                        ir_l,
                        self.fdl_head,
                        self.partitions,
                        bins,
                        &mut self.acc_re,
                        &mut self.acc_im,
                    );
                    self.plan.irfft_unscaled(
                        &self.acc_re,
                        &self.acc_im,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.ifft_time,
                    );
                    for k in 0..b {
                        let v = self.ifft_time[b + k];
                        self.out_block_l[k] = if v.is_finite() && v.abs() >= 1e-25 {
                            v
                        } else {
                            0.0
                        };
                    }

                    accumulate_fdl_cmac(
                        &self.fdl_l_re,
                        &self.fdl_l_im,
                        ir_r,
                        self.fdl_head,
                        self.partitions,
                        bins,
                        &mut self.acc_re,
                        &mut self.acc_im,
                    );
                    self.plan.irfft_unscaled(
                        &self.acc_re,
                        &self.acc_im,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.ifft_time,
                    );
                    for k in 0..b {
                        let v = self.ifft_time[b + k];
                        self.out_block_r[k] = if v.is_finite() && v.abs() >= 1e-25 {
                            v
                        } else {
                            0.0
                        };
                    }
                }
                StereoConvolverRouting::DualStereo { ir_l, ir_r } => {
                    self.plan.rfft_forward(
                        &self.in_overlap_r,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.fdl_r_re[f_base..f_base + bins],
                        &mut self.fdl_r_im[f_base..f_base + bins],
                    );

                    accumulate_fdl_cmac(
                        &self.fdl_l_re,
                        &self.fdl_l_im,
                        ir_l,
                        self.fdl_head,
                        self.partitions,
                        bins,
                        &mut self.acc_re,
                        &mut self.acc_im,
                    );
                    self.plan.irfft_unscaled(
                        &self.acc_re,
                        &self.acc_im,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.ifft_time,
                    );
                    for k in 0..b {
                        let v = self.ifft_time[b + k];
                        self.out_block_l[k] = if v.is_finite() && v.abs() >= 1e-25 {
                            v
                        } else {
                            0.0
                        };
                    }

                    accumulate_fdl_cmac(
                        &self.fdl_r_re,
                        &self.fdl_r_im,
                        ir_r,
                        self.fdl_head,
                        self.partitions,
                        bins,
                        &mut self.acc_re,
                        &mut self.acc_im,
                    );
                    self.plan.irfft_unscaled(
                        &self.acc_re,
                        &self.acc_im,
                        &mut self.fft_re,
                        &mut self.fft_im,
                        &mut self.ifft_time,
                    );
                    for k in 0..b {
                        let v = self.ifft_time[b + k];
                        self.out_block_r[k] = if v.is_finite() && v.abs() >= 1e-25 {
                            v
                        } else {
                            0.0
                        };
                    }
                }
            }

            self.fdl_head = if self.fdl_head + 1 >= self.partitions {
                0
            } else {
                self.fdl_head + 1
            };
        }

        self.in_overlap_l.copy_within(b..2 * b, 0);
        if !self.in_overlap_r.is_empty() {
            self.in_overlap_r.copy_within(b..2 * b, 0);
        }
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn process_stereo(&mut self, l: f32, r: f32) -> (f32, f32) {
        self.process_stereo_with_activity(l, r).0
    }

    /// Processes one stereo frame with zero dry/wet latency (`A3b-O2-4`: direct FIR partition 0
    /// plus UPOLS FDL tail partitions `1..P`) and returns `((ol, or), pre_wet_activity)` so
    /// discrete event dormancy tracks live FDL tail energy even while an automated `Wet Level`
    /// curve is at 0.
    #[inline]
    pub(crate) fn process_stereo_with_activity(&mut self, l: f32, r: f32) -> ((f32, f32), f32) {
        let lc = if l.is_finite() { l } else { 0.0 };
        let rc = if r.is_finite() { r } else { 0.0 };
        if self.wet_ramp_rem > 0 {
            self.wet_gain += self.wet_step;
            self.wet_ramp_rem -= 1;
            if self.wet_ramp_rem == 0 {
                self.wet_gain = self.wet_target;
                self.wet_step = 0.0;
            }
        }

        let b = self.block_size;
        let idx = b + self.pos;
        let (dry_l, dry_r) = if self.in_overlap_r.is_empty() {
            // `linked == true` (`fmod.dll!0x1800f59c0` -> `0x18010c2c4` & `0x1800f5bd6..0x1800f5bf8`):
            // downmix stereo input as `FRAC_1_SQRT_2 * (L + R)` (`0x180173250`) and feed that same
            // mono-summed buffer into both the room IR convolver and the dry output path.
            let mono_in = std::f32::consts::FRAC_1_SQRT_2 * (lc + rc);
            self.in_overlap_l[idx] = mono_in;
            (mono_in, mono_in)
        } else {
            self.in_overlap_l[idx] = lc;
            self.in_overlap_r[idx] = rc;
            (lc, rc)
        };

        let (wet0_l, wet0_r) = match &self.routing {
            StereoConvolverRouting::MonoToStereoShared { ir } => {
                let len0 = ir.ir0_rev.len();
                let w = dot_product(&self.in_overlap_l[idx + 1 - len0..=idx], &ir.ir0_rev);
                (w, w)
            }
            StereoConvolverRouting::LinkedStereo { ir_l, ir_r } => {
                let len0_l = ir_l.ir0_rev.len();
                let len0_r = ir_r.ir0_rev.len();
                let wl = dot_product(&self.in_overlap_l[idx + 1 - len0_l..=idx], &ir_l.ir0_rev);
                let wr = dot_product(&self.in_overlap_l[idx + 1 - len0_r..=idx], &ir_r.ir0_rev);
                (wl, wr)
            }
            StereoConvolverRouting::DualStereo { ir_l, ir_r } => {
                let len0_l = ir_l.ir0_rev.len();
                let len0_r = ir_r.ir0_rev.len();
                let wl = dot_product(&self.in_overlap_l[idx + 1 - len0_l..=idx], &ir_l.ir0_rev);
                let wr = dot_product(&self.in_overlap_r[idx + 1 - len0_r..=idx], &ir_r.ir0_rev);
                (wl, wr)
            }
        };

        let tail_l = self.out_block_l[self.pos];
        let tail_r = if self.out_block_r.is_empty() {
            tail_l
        } else {
            self.out_block_r[self.pos]
        };
        let wet_l = wet0_l + tail_l;
        let wet_r = wet0_r + tail_r;

        self.pos += 1;
        if self.pos >= b {
            self.pos = 0;
            self.process_block_fft();
        }

        let ol = dry_l * self.dry_gain_l + wet_l * self.wet_gain;
        let or = dry_r * self.dry_gain_r + wet_r * self.wet_gain;
        let ol_clean = if ol.is_finite() && ol.abs() >= 1e-25 {
            ol
        } else {
            0.0
        };
        let or_clean = if or.is_finite() && or.abs() >= 1e-25 {
            or
        } else {
            0.0
        };
        let wet_act = (if wet_l.is_finite() { wet_l.abs() } else { 0.0 })
            .max(if wet_r.is_finite() { wet_r.abs() } else { 0.0 });
        ((ol_clean, or_clean), wet_act)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn direct_convolve(x: &[f32], h: &[f32]) -> Vec<f32> {
        let mut out = vec![0.0f32; x.len()];
        for n in 0..x.len() {
            let mut acc = 0.0f64;
            let k_max = h.len().min(n + 1);
            for k in 0..k_max {
                acc += f64::from(x[n - k]) * f64::from(h[k]);
            }
            out[n] = acc as f32;
        }
        out
    }

    #[test]
    fn real_fft_plan_roundtrip_and_small_block_upols_exact_vs_direct_convolution() {
        // Small B=16 keeps this test Miri-fast while exercising 3+ partitions (L=53).
        let b = 16usize;
        let plan = RealFftPlan::new(b);
        let n = b * 2;
        let input: Vec<f32> = (0..n).map(|i| ((i as f32 * 0.73).sin()) * 0.6).collect();
        let mut sre = vec![0.0f32; b];
        let mut sim = vec![0.0f32; b];
        let mut fre = vec![0.0f32; b + 1];
        let mut fim = vec![0.0f32; b + 1];
        let mut rec = vec![0.0f32; n];
        plan.rfft_forward(&input, &mut sre, &mut sim, &mut fre, &mut fim);
        plan.irfft_unscaled(&fre, &fim, &mut sre, &mut sim, &mut rec);
        let inv_b = 1.0 / (b as f32);
        let max_err = input
            .iter()
            .zip(&rec)
            .map(|(a, b_val)| (a - b_val * inv_b).abs())
            .fold(0.0f32, f32::max);
        assert!(max_err < 1e-5, "RFFT/IRFFT roundtrip max err={max_err}");

        // Build synthetic 1ch, 2ch, and 8ch IRs (L=53 > 3*B) and verify exact match vs direct conv!
        let ir_len = 53usize;
        let h_l: Vec<f32> = (0..ir_len)
            .map(|k| {
                let raw = ((k as f32 * 0.41 + 0.2).sin() * (-0.04 * k as f32).exp() * 0.5)
                    .clamp(-0.9, 0.9);
                f32::from((raw * 32_768.0).round() as i16) / 32_768.0
            })
            .collect();
        let h_r: Vec<f32> = (0..ir_len)
            .map(|k| {
                let raw = ((k as f32 * 0.67 - 0.5).cos() * (-0.03 * k as f32).exp() * 0.4)
                    .clamp(-0.9, 0.9);
                f32::from((raw * 32_768.0).round() as i16) / 32_768.0
            })
            .collect();

        // Test signal: impulse + pseudo-random bursts.
        let sig_len = 160usize;
        let mut rng = 0x1234_5678u32;
        let mut x_l = vec![0.0f32; sig_len];
        let mut x_r = vec![0.0f32; sig_len];
        x_l[0] = 1.0;
        x_r[0] = -0.5;
        for i in 10..96 {
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            x_l[i] = ((rng & 0xFFFF) as f32 / 32_768.0) - 1.0;
            x_r[i] = (((rng >> 16) & 0xFFFF) as f32 / 32_768.0) - 1.0;
        }

        // 1. 1->1 Mono UPOLS (`MonoPartitionedConvolver`)
        let ir_1ch = FmodConvolutionIr {
            channels: 1,
            pcm_i16: h_l.iter().map(|&v| (v * 32_768.0).round() as i16).collect(),
        };
        let mut mono = MonoPartitionedConvolver::new_with_block_size(
            &ir_1ch, 48_000.0, b, 0.0, -80.0, &[],
        )
        .unwrap();
        let ref_mono = direct_convolve(&x_l, &h_l);
        let mut max_mono_err = 0.0f32;
        for n in 0..sig_len {
            let y = mono.process(x_l[n]);
            let expected = ref_mono[n];
            max_mono_err = max_mono_err.max((y - expected).abs());
        }
        assert!(max_mono_err < 1e-5, "Mono zero-latency UPOLS max err={max_mono_err}");

        // 2. 1->2 Linked Mono IR (`MonoToStereoShared`)
        let mut linked_1ch = StereoPartitionedConvolver::new_with_block_size(
            &ir_1ch, 48_000.0, b, 0.0, -80.0, true, &[],
        )
        .unwrap();
        let x_mid: Vec<f32> = x_l
            .iter()
            .zip(&x_r)
            .map(|(a, b)| FRAC_1_SQRT_2 * (a + b))
            .collect();
        let h_1ch_scaled: Vec<f32> = h_l.iter().map(|&v| v * FRAC_1_SQRT_2).collect();
        let ref_1ch = direct_convolve(&x_mid, &h_1ch_scaled);
        let mut max_1ch_err = 0.0f32;
        for n in 0..sig_len {
            let (yl, yr) = linked_1ch.process_stereo(x_l[n], x_r[n]);
            let expected = ref_1ch[n];
            max_1ch_err = max_1ch_err.max((yl - expected).abs()).max((yr - expected).abs());
        }
        assert!(max_1ch_err < 1e-5, "Linked 1ch zero-latency UPOLS max err={max_1ch_err}");

        // 3. 2ch Linked Stereo (`LinkedStereo`) & 2ch Unlinked DualStereo (`linked=false`)
        let mut pcm_2ch = Vec::with_capacity(ir_len * 2);
        for k in 0..ir_len {
            pcm_2ch.push((h_l[k] * 32_768.0).round() as i16);
            pcm_2ch.push((h_r[k] * 32_768.0).round() as i16);
        }
        let ir_2ch = FmodConvolutionIr {
            channels: 2,
            pcm_i16: pcm_2ch,
        };
        let mut linked_2ch = StereoPartitionedConvolver::new_with_block_size(
            &ir_2ch, 48_000.0, b, 0.0, -80.0, true, &[],
        )
        .unwrap();
        let ref_2l = direct_convolve(&x_mid, &h_l);
        let ref_2r = direct_convolve(&x_mid, &h_r);
        let mut max_2l_err = 0.0f32;
        for n in 0..sig_len {
            let (yl, yr) = linked_2ch.process_stereo(x_l[n], x_r[n]);
            let el = ref_2l[n];
            let er = ref_2r[n];
            max_2l_err = max_2l_err.max((yl - el).abs()).max((yr - er).abs());
        }
        assert!(max_2l_err < 1e-5, "Linked 2ch zero-latency UPOLS max err={max_2l_err}");

        let mut dual_2ch = StereoPartitionedConvolver::new_with_block_size(
            &ir_2ch, 48_000.0, b, 0.0, -80.0, false, &[],
        )
        .unwrap();
        let ref_dl = direct_convolve(&x_l, &h_l);
        let ref_dr = direct_convolve(&x_r, &h_r);
        let mut max_dual_err = 0.0f32;
        for n in 0..sig_len {
            let (yl, yr) = dual_2ch.process_stereo(x_l[n], x_r[n]);
            let el = ref_dl[n];
            let er = ref_dr[n];
            max_dual_err = max_dual_err.max((yl - el).abs()).max((yr - er).abs());
        }
        assert!(max_dual_err < 1e-5, "DualStereo 2ch zero-latency UPOLS max err={max_dual_err}");

        // 4. 8ch 7.1 FMOD matrix folding exactness + NaN/Inf immunity + reset zero-bleed.
        let mut pcm_8ch = vec![0i16; ir_len * 8];
        for k in 0..ir_len {
            pcm_8ch[k * 8] = (h_l[k] * 0.5 * 32_768.0).round() as i16; // c0 -> L
            pcm_8ch[k * 8 + 1] = (h_r[k] * 0.5 * 32_768.0).round() as i16; // c1 -> R
            pcm_8ch[k * 8 + 6] = (h_l[k] * 0.25 * 32_768.0).round() as i16; // c6 -> 0.596*L
            pcm_8ch[k * 8 + 7] = (h_r[k] * 0.25 * 32_768.0).round() as i16; // c7 -> 0.596*R
        }
        let ir_8ch = FmodConvolutionIr {
            channels: 8,
            pcm_i16: pcm_8ch,
        };
        let mut conv_8ch = StereoPartitionedConvolver::new_with_block_size(
            &ir_8ch, 48_000.0, b, 0.0, -80.0, true, &[],
        )
        .unwrap();
        let (fl, fr_opt) = fold_fmod_ir_to_stereo(&ir_8ch);
        let ref_8l = direct_convolve(&x_mid, &fl);
        let ref_8r = direct_convolve(&x_mid, fr_opt.as_ref().unwrap());
        let mut max_8_err = 0.0f32;
        for n in 0..sig_len {
            let (yl, yr) = conv_8ch.process_stereo(x_l[n], x_r[n]);
            let el = ref_8l[n];
            let er = ref_8r[n];
            max_8_err = max_8_err.max((yl - el).abs()).max((yr - er).abs());
        }
        assert!(max_8_err < 1e-5, "8ch 7.1 zero-latency UPOLS max err={max_8_err}");

        // NaN/Inf injection must stay finite and reset() must produce exact zero tail!
        let (n1, n2) = conv_8ch.process_stereo(f32::NAN, f32::INFINITY);
        assert!(n1.is_finite() && n2.is_finite());
        conv_8ch.reset();
        for _ in 0..(b * 4) {
            let (z1, z2) = conv_8ch.process_stereo(0.0, 0.0);
            assert_eq!(z1, 0.0);
            assert_eq!(z2, 0.0);
        }
    }

    #[test]
    fn resampled_ir_preserves_rms_within_0_25_db_across_44_1_48_96_192_khz() {
        // Synthetic exponential-decay bandpass-ish IR @ 48 kHz (2048 samples = 42.7 ms).
        let ir_len = 2048usize;
        let pcm_i16: Vec<i16> = (0..ir_len)
            .map(|k| {
                let t = k as f32 / 48_000.0;
                let v = ((-t * 65.0).exp()
                    * (0.45 * (t * 950.0 * std::f32::consts::TAU).sin()
                        + 0.35 * (t * 2400.0 * std::f32::consts::TAU).cos()))
                .clamp(-0.95, 0.95);
                (v * 32_768.0).round() as i16
            })
            .collect();
        let ir = FmodConvolutionIr {
            channels: 1,
            pcm_i16,
        };

        let measure_rms = |sr: f32, tone_hz: f32| -> f32 {
            let mut conv =
                StereoPartitionedConvolver::new(&ir, sr, 0.0, -80.0, true, &[]).unwrap();
            let total = (sr * 0.25) as usize;
            let skip = (sr * 0.12) as usize;
            let mut acc = 0.0f64;
            let mut cnt = 0usize;
            for n in 0..total {
                let x = 0.5 * ((n as f32 / sr) * tone_hz * std::f32::consts::TAU).sin();
                let (yl, _) = conv.process_stereo(x, x);
                if n >= skip {
                    acc += f64::from(yl) * f64::from(yl);
                    cnt += 1;
                }
            }
            (acc / cnt.max(1) as f64).sqrt() as f32
        };

        for &tone_hz in &[1000.0f32, 5000.0f32] {
            let ref_48k = measure_rms(48_000.0, tone_hz);
            assert!(ref_48k > 1e-3, "ref 48k RMS too low at {tone_hz} Hz: {ref_48k}");
            for &sr in &[44_100.0f32, 96_000.0, 192_000.0] {
                let got = measure_rms(sr, tone_hz);
                let diff_db = 20.0 * (got / ref_48k).log10();
                assert!(
                    diff_db.abs() < 0.25,
                    "IR RMS drift at {sr} Hz / {tone_hz} Hz: {diff_db:+.3} dB (ref={ref_48k:.5}, got={got:.5})"
                );
            }
        }
    }

    #[test]
    fn audit_b_a7_fold_fmod_ir_quad_4ch_and_5ch_preserve_all_surround_channels() {
        // 4ch Quad: FL=0, FR=0, RL=0, RR=10000 -> Right must receive 0.7071 * RR (not dropped!).
        let ir4 = FmodConvolutionIr {
            channels: 4,
            pcm_i16: vec![0, 0, 0, 16_384],
        };
        let (l4, r4) = fold_fmod_ir_to_stereo(&ir4);
        let r4 = r4.expect("stereo fold");
        assert!(l4[0].abs() < 1e-5);
        assert!((r4[0] - 0.5 * std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-3);

        // 5ch 5.0: FL=0, FR=0, C=0, RL=16384, RR=0 -> Left receives RL; RR=16384 -> Right receives RR.
        let ir5 = FmodConvolutionIr {
            channels: 5,
            pcm_i16: vec![0, 0, 0, 16_384, 0, 0, 0, 0, 0, 16_384],
        };
        let (l5, r5) = fold_fmod_ir_to_stereo(&ir5);
        let r5 = r5.expect("stereo fold");
        assert!((l5[0] - 0.5 * std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-3);
        assert!(r5[0].abs() < 1e-5);
        assert!(l5[1].abs() < 1e-5);
        assert!((r5[1] - 0.5 * std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-3);
    }

    #[test]
    fn stage1b1_m1_linked_convolver_uses_frac_1_sqrt_2_wet_and_mono_dry() {
        // Unit stereo impulse IR `[32767, 32767]` (normalized ~1.0 on both L & R).
        let ir = FmodConvolutionIr {
            channels: 2,
            pcm_i16: vec![32_767, 32_767, 0, 0, 0, 0, 0, 0],
        };
        let b = 4usize;
        // 1. Wet path (`wet=0 dB, dry=-80 dB`): zero-latency impulse `(1.0, 0.0)` produces
        //    `(FRAC_1_SQRT_2, FRAC_1_SQRT_2)` immediately on sample 0 (`A3b-O2-4`).
        let mut wet_conv =
            StereoPartitionedConvolver::new_with_block_size(&ir, 48_000.0, b, 0.0, -80.0, true, &[])
                .unwrap();
        let out_wet = wet_conv.process_stereo(1.0, 0.0);
        assert!(
            (out_wet.0 - FRAC_1_SQRT_2).abs() < 1e-3 && (out_wet.1 - FRAC_1_SQRT_2).abs() < 1e-3,
            "M1+A3b-O2-4: linked convolver wet must use FRAC_1_SQRT_2*(L+R) (~0.7071) at sample 0, got {:?}",
            out_wet
        );

        // 2. Dry path (`wet=-80 dB, dry=0 dB`, `linked=true`): impulse `(1.0, 0.0)` must output
        //    mono-summed dry `(FRAC_1_SQRT_2, FRAC_1_SQRT_2)` per `fmod.dll!0x1800f5bd6..0x1800f5bf8`.
        let mut dry_conv =
            StereoPartitionedConvolver::new_with_block_size(&ir, 48_000.0, b, -80.0, 0.0, true, &[])
                .unwrap();
        let dry0 = dry_conv.process_stereo(1.0, 0.0);
        assert!(
            (dry0.0 - FRAC_1_SQRT_2).abs() < 1e-3 && (dry0.1 - FRAC_1_SQRT_2).abs() < 1e-3,
            "M1: linked convolver dry must mono-sum with FRAC_1_SQRT_2 (~0.7071), got {:?}",
            dry0
        );
    }

    #[test]
    fn outer_r2_a3b_4_and_9_zero_latency_causal_resample_and_12ch_bed_clamp() {
        // A3b-O2-4: Causal IR resampling across 44.1 / 96 kHz starts direct peak at sample 0
        // (zero pre-delay before impulse sample 0).
        let mut pcm = vec![0i16; 64];
        pcm[0] = 32_767;
        let ir = FmodConvolutionIr {
            channels: 1,
            pcm_i16: pcm,
        };
        for &sr in &[44_100.0f32, 48_000.0, 96_000.0] {
            let mut conv = StereoPartitionedConvolver::new(&ir, sr, 0.0, -80.0, false, &[]).unwrap();
            let (y0, _) = conv.process_stereo(1.0, 0.0);
            assert!(
                y0 > 0.25,
                "A3b-O2-4: zero-latency causal resampled IR at {sr} Hz must peak on sample 0 (got y0={y0:.5})"
            );
        }

        // A3b-O2-9: 12ch (7.1.4) IR clamps to 8ch (7.1) bed, dropping height channels c8..c11.
        let mut pcm_12 = vec![0i16; 12 * 4];
        pcm_12[8] = 32_767;
        pcm_12[9] = 32_767;
        pcm_12[10] = 32_767;
        pcm_12[11] = 32_767;
        let ir12_heights_only = FmodConvolutionIr {
            channels: 12,
            pcm_i16: pcm_12,
        };
        let (l12, r12_opt) = fold_fmod_ir_to_stereo(&ir12_heights_only);
        let r12 = r12_opt.expect("12ch folds to stereo");
        assert!(
            l12.iter().chain(r12.iter()).all(|&v| v.abs() < 1e-6),
            "A3b-O2-9: 12ch stereo downmix must drop height channels c8..c11"
        );
    }
}
