//! Pure-Rust WAV and Ogg Vorbis audio decoders with strict header/allocation budgets,
//! stereo preservation, and band-limited resampling.

use std::io::Cursor;
use std::path::Path;

use lewton::inside_ogg::OggStreamReader;

use crate::{AudioError, Result};

/// Maximum compressed input buffer accepted by `decode_wav` / `decode_ogg` (64 MiB).
pub const MAX_COMPRESSED_AUDIO_BYTES: usize = 64 * 1024 * 1024;
/// Maximum decoded PCM frames per asset (32M frames ~= 12 min at 44.1 kHz, comfortably above shipped `sp.ogg`).
pub const MAX_DECODED_FRAMES: usize = 32_000_000;
/// Maximum Vorbis setup packet length accepted before invoking `lewton`.
const MAX_VORBIS_SETUP_PACKET_BYTES: usize = 256 * 1024;
/// Maximum total Vorbis codebook entries across a stream's setup packet.
const MAX_VORBIS_TOTAL_CODEBOOK_ENTRIES: usize = 262_144;

const KSDATAFORMAT_SUBTYPE_PCM: [u8; 16] = [
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71,
];
const KSDATAFORMAT_SUBTYPE_IEEE_FLOAT: [u8; 16] = [
    0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71,
];

/// Decoded mono `f32` PCM buffer (`[-1.0, 1.0]`).
#[derive(Debug, Clone)]
pub struct AudioClip {
    pub sample_rate: u32,
    pub samples: Vec<f32>,
}

/// Decoded stereo `[left, right]` `f32` PCM buffer (`[-1.0, 1.0]`), preserving native L/R separation.
#[derive(Debug, Clone)]
pub struct StereoAudioClip {
    pub sample_rate: u32,
    pub frames: Vec<[f32; 2]>,
}

impl StereoAudioClip {
    /// Wraps a mono clip as centered stereo.
    #[must_use]
    pub fn from_mono(clip: &AudioClip) -> Self {
        let frames = clip
            .samples
            .iter()
            .map(|&s| {
                let v = if s.is_finite() {
                    s.clamp(-1.0, 1.0)
                } else {
                    0.0
                };
                [v, v]
            })
            .collect();
        Self {
            sample_rate: clip.sample_rate,
            frames,
        }
    }

    /// Downmixes to a mono `AudioClip`.
    #[must_use]
    pub fn to_mono(&self) -> AudioClip {
        let samples = self
            .frames
            .iter()
            .map(|&[l, r]| {
                let lf = if l.is_finite() { l } else { 0.0 };
                let rf = if r.is_finite() { r } else { 0.0 };
                (0.5 * (lf + rf)).clamp(-1.0, 1.0)
            })
            .collect();
        AudioClip {
            sample_rate: self.sample_rate,
            samples,
        }
    }

    /// Band-limited resampling of stereo frames to `target_rate`.
    #[must_use]
    pub fn resampled(&self, target_rate: u32) -> Self {
        if self.sample_rate == 0 || target_rate == 0 || self.frames.is_empty() {
            return Self {
                sample_rate: target_rate,
                frames: Vec::new(),
            };
        }
        if self.sample_rate == target_rate {
            return self.clone();
        }
        let left: Vec<f32> = self.frames.iter().map(|f| f[0]).collect();
        let right: Vec<f32> = self.frames.iter().map(|f| f[1]).collect();
        let rl = resample_mono_slice(&left, self.sample_rate, target_rate);
        let rr = resample_mono_slice(&right, self.sample_rate, target_rate);
        let frames = rl
            .into_iter()
            .zip(rr)
            .map(|(l, r)| [l, r])
            .collect();
        Self {
            sample_rate: target_rate,
            frames,
        }
    }
}

impl AudioClip {
    /// Resamples to `target_rate` using windowed-sinc anti-aliased filtering when downsampling
    /// and bounded output length calculation (zero OOM on zero/extreme rates).
    #[must_use]
    pub fn resampled(&self, target_rate: u32) -> Self {
        if self.sample_rate == 0 || target_rate == 0 || self.samples.is_empty() {
            return Self {
                sample_rate: target_rate,
                samples: Vec::new(),
            };
        }
        if self.sample_rate == target_rate {
            return Self {
                sample_rate: self.sample_rate,
                samples: self
                    .samples
                    .iter()
                    .map(|&s| if s.is_finite() { s } else { 0.0 })
                    .collect(),
            };
        }
        Self {
            sample_rate: target_rate,
            samples: resample_mono_slice(&self.samples, self.sample_rate, target_rate),
        }
    }

    /// Synthesizes a clean multi-harmonic UI/countdown chime clip with finite/bounded guarantees.
    #[must_use]
    pub fn synth_chime(sample_rate: u32, freqs_hz: &[f32], duration_s: f32) -> Self {
        if sample_rate == 0 || !duration_s.is_finite() || duration_s <= 0.0 {
            return Self {
                sample_rate: sample_rate.max(1),
                samples: Vec::new(),
            };
        }
        let clamped_dur = duration_s.min(30.0);
        let len = (((f64::from(sample_rate) * f64::from(clamped_dur)).round()) as usize)
            .clamp(1, MAX_DECODED_FRAMES);
        let valid_freqs: Vec<f32> = freqs_hz
            .iter()
            .copied()
            .filter(|f| f.is_finite() && *f > 0.0)
            .collect();
        if valid_freqs.is_empty() {
            return Self {
                sample_rate,
                samples: vec![0.0; len],
            };
        }
        let mut samples = Vec::with_capacity(len);
        let inv_n = 1.0 / valid_freqs.len() as f32;
        let sr_f = sample_rate as f32;
        for i in 0..len {
            let t = i as f32 / sr_f;
            let env = (t / 0.012).min(1.0) * (-t * 7.5).exp();
            let mut s = 0.0f32;
            for &f in &valid_freqs {
                let phase = std::f32::consts::TAU * f * t;
                s += (phase.sin() + 0.25 * (2.0 * phase).sin()) * inv_n;
            }
            let out = s * env * 0.45;
            samples.push(if out.is_finite() { out } else { 0.0 });
        }
        Self {
            sample_rate,
            samples,
        }
    }
}

/// Band-limited resampling of a mono slice using a Blackman-windowed sinc FIR kernel when
/// downsampling (preventing Nyquist aliasing to DC) and linear interpolation when upsampling.
pub(crate) fn resample_mono_slice(src: &[f32], src_rate: u32, dst_rate: u32) -> Vec<f32> {
    if src_rate == 0 || dst_rate == 0 || src.is_empty() {
        return Vec::new();
    }
    if src_rate == dst_rate {
        return src
            .iter()
            .map(|&s| if s.is_finite() { s } else { 0.0 })
            .collect();
    }
    let out_len_u128 = ((src.len() as u128)
        .saturating_mul(u128::from(dst_rate))
        .saturating_add(u128::from(src_rate) / 2))
        / u128::from(src_rate);
    let out_len = (out_len_u128.clamp(1, MAX_DECODED_FRAMES as u128)) as usize;
    let ratio = f64::from(src_rate) / f64::from(dst_rate);
    let mut out = Vec::with_capacity(out_len);

    if ratio <= 1.0 {
        // Upsampling: linear interpolation is alias-free below source Nyquist.
        let last_idx = src.len() - 1;
        for i in 0..out_len {
            let pos = i as f64 * ratio;
            let idx = (pos.floor() as usize).min(last_idx);
            let frac = (pos - idx as f64).clamp(0.0, 1.0) as f32;
            let a = sanitize_sample(src[idx]);
            let b = sanitize_sample(src[(idx + 1).min(last_idx)]);
            out.push(a + (b - a) * frac);
        }
    } else {
        // Downsampling: Blackman-windowed sinc low-pass filter at 0.45 * dst_rate.
        let cutoff = 0.45 / ratio;
        let half_taps = ((8.0 * ratio).ceil() as isize).clamp(8, 64);
        let half_taps_f = half_taps as f64;
        let src_len_i = src.len() as isize;
        for i in 0..out_len {
            let center = i as f64 * ratio;
            let base = center.floor() as isize;
            let mut acc = 0.0f64;
            let mut wsum = 0.0f64;
            for k in -half_taps..=half_taps {
                let s_idx = base + k;
                if s_idx < 0 || s_idx >= src_len_i {
                    continue;
                }
                let d = center - s_idx as f64;
                if d.abs() >= half_taps_f {
                    continue;
                }
                let w = blackman_sinc_weight(d, cutoff, half_taps_f);
                acc += f64::from(sanitize_sample(src[s_idx as usize])) * w;
                wsum += w;
            }
            let val = if wsum.abs() > 1e-12 {
                (acc / wsum) as f32
            } else {
                0.0
            };
            out.push(if val.is_finite() {
                val.clamp(-1.0, 1.0)
            } else {
                0.0
            });
        }
    }
    out
}

#[inline]
pub(crate) fn blackman_sinc_weight(d: f64, cutoff_cycles_per_src_sample: f64, half_width: f64) -> f64 {
    let u = (d / half_width + 1.0) * 0.5;
    if !(0.0..=1.0).contains(&u) {
        return 0.0;
    }
    let tau = std::f64::consts::TAU;
    let win = 0.42 - 0.5 * (tau * u).cos() + 0.08 * (2.0 * tau * u).cos();
    let x = tau * cutoff_cycles_per_src_sample * d;
    let sinc = if x.abs() < 1e-9 {
        1.0
    } else {
        x.sin() / x
    };
    win * sinc
}

#[inline]
fn sanitize_sample(s: f32) -> f32 {
    if s.is_finite() {
        s.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// Loads and decodes a `.wav` or `.ogg` file from disk as mono PCM.
pub fn load_audio_file(path: &Path) -> Result<AudioClip> {
    let bytes = std::fs::read(path)?;
    decode_audio_bytes(&bytes)
}

/// Loads and decodes a `.wav` or `.ogg` file from disk preserving stereo channels.
pub fn load_audio_file_stereo(path: &Path) -> Result<StereoAudioClip> {
    let bytes = std::fs::read(path)?;
    decode_audio_bytes_stereo(&bytes)
}

/// Auto-detects WAV vs Ogg Vorbis (including RBR `INFO`-prefixed `.ogg` tracks) and decodes mono.
pub fn decode_audio_bytes(bytes: &[u8]) -> Result<AudioClip> {
    Ok(decode_audio_bytes_stereo(bytes)?.to_mono())
}

/// Auto-detects WAV vs Ogg Vorbis (including RBR `INFO`-prefixed `.ogg` tracks) and decodes stereo.
pub fn decode_audio_bytes_stereo(bytes: &[u8]) -> Result<StereoAudioClip> {
    if bytes.len() > MAX_COMPRESSED_AUDIO_BYTES {
        return Err(AudioError::Decode(format!(
            "audio input size {} exceeds limit {MAX_COMPRESSED_AUDIO_BYTES}",
            bytes.len()
        )));
    }
    if bytes.len() >= 12 && &bytes[0..4] == b"RIFF" && &bytes[8..12] == b"WAVE" {
        return decode_wav_stereo(bytes);
    }
    if bytes.len() >= 4 && &bytes[0..4] == b"OggS" {
        return decode_ogg_stereo(bytes);
    }
    // Retail RBR music files (`ba.ogg`, `cy.ogg`, `go.ogg`, `creep.ogg`, `gt.ogg`) carry an
    // `INFO` metadata preamble before the first `OggS` sync word.
    if bytes.len() >= 4 && &bytes[0..4] == b"INFO" {
        let search_limit = bytes.len().min(4096);
        if let Some(pos) = bytes[..search_limit].windows(4).position(|w| w == b"OggS") {
            return decode_ogg_stereo(&bytes[pos..]);
        }
    }
    Err(AudioError::Decode(
        "unrecognized audio header (expected RIFF/WAVE or OggS)".to_string(),
    ))
}

/// Decodes PCM (8/16/24/32-bit) or IEEE-754 float (32-bit) WAV bytes to mono `f32` PCM.
pub fn decode_wav(bytes: &[u8]) -> Result<AudioClip> {
    Ok(decode_wav_stereo(bytes)?.to_mono())
}

/// Decodes PCM (8/16/24/32-bit) or IEEE-754 float (32-bit) WAV bytes preserving stereo channels
/// and applying ITU-R BS.775 downmix for multichannel/surround layouts.
pub fn decode_wav_stereo(bytes: &[u8]) -> Result<StereoAudioClip> {
    if bytes.len() > MAX_COMPRESSED_AUDIO_BYTES {
        return Err(AudioError::Decode(format!(
            "WAV size {} exceeds limit {MAX_COMPRESSED_AUDIO_BYTES}",
            bytes.len()
        )));
    }
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(AudioError::Decode("invalid RIFF/WAVE header".to_string()));
    }

    let mut fmt_seen = false;
    let mut fmt_tag = 0u16;
    let mut channels = 0u16;
    let mut sample_rate = 0u32;
    let mut block_align = 0u16;
    let mut bits_per_sample = 0u16;
    let mut data_slice: Option<&[u8]> = None;

    let mut off = 12usize;
    while off + 8 <= bytes.len() {
        let id = &bytes[off..off + 4];
        let size = u32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap()) as usize;
        off += 8;
        let Some(end) = off.checked_add(size) else {
            return Err(AudioError::Decode("WAV chunk size overflow".to_string()));
        };
        if end > bytes.len() {
            if id == b"fmt " || id == b"data" {
                return Err(AudioError::Decode(format!(
                    "WAV chunk {:?} truncated ({} bytes declared, {} available)",
                    String::from_utf8_lossy(id),
                    size,
                    bytes.len() - off
                )));
            }
            break;
        }
        let payload = &bytes[off..end];

        if id == b"fmt " {
            if payload.len() < 16 {
                return Err(AudioError::Decode(
                    "WAV fmt chunk shorter than 16 bytes".to_string(),
                ));
            }
            fmt_seen = true;
            let raw_tag = u16::from_le_bytes(payload[0..2].try_into().unwrap());
            channels = u16::from_le_bytes(payload[2..4].try_into().unwrap());
            sample_rate = u32::from_le_bytes(payload[4..8].try_into().unwrap());
            block_align = u16::from_le_bytes(payload[12..14].try_into().unwrap());
            bits_per_sample = u16::from_le_bytes(payload[14..16].try_into().unwrap());
            if raw_tag == 0xFFFE {
                if payload.len() < 40 {
                    return Err(AudioError::Decode(
                        "WAVE_FORMAT_EXTENSIBLE fmt chunk shorter than 40 bytes".to_string(),
                    ));
                }
                let cb_size = u16::from_le_bytes(payload[16..18].try_into().unwrap());
                let valid_bits = u16::from_le_bytes(payload[18..20].try_into().unwrap());
                if cb_size < 22 || (valid_bits > 0 && valid_bits > bits_per_sample) {
                    return Err(AudioError::Decode(format!(
                        "invalid WAVE_FORMAT_EXTENSIBLE cb_size={cb_size} valid_bits={valid_bits}/{bits_per_sample}"
                    )));
                }
                let sub_guid: [u8; 16] = payload[24..40].try_into().unwrap();
                fmt_tag = if sub_guid == KSDATAFORMAT_SUBTYPE_PCM {
                    1
                } else if sub_guid == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT {
                    3
                } else {
                    return Err(AudioError::Decode(format!(
                        "unsupported WAVE_FORMAT_EXTENSIBLE SubFormat GUID {sub_guid:02x?}"
                    )));
                };
            } else {
                fmt_tag = raw_tag;
            }
        } else if id == b"data" {
            data_slice = Some(payload);
        }

        off = end.saturating_add(size & 1);
    }

    if !fmt_seen || channels == 0 || sample_rate == 0 {
        return Err(AudioError::Decode("WAV missing valid fmt chunk".to_string()));
    }
    if channels > 8 || sample_rate > 384_000 {
        return Err(AudioError::Decode(format!(
            "unsupported WAV channels={channels} sample_rate={sample_rate}"
        )));
    }
    // Validate format + bit depth strictly BEFORE allocating (including 0-frame WAVs).
    let bytes_per_sample = match (fmt_tag, bits_per_sample) {
        (1, 8) => 1usize,
        (1, 16) => 2usize,
        (1, 24) => 3usize,
        (1, 32) | (3, 32) => 4usize,
        _ => {
            return Err(AudioError::Decode(format!(
                "unsupported WAV fmt_tag={fmt_tag} bits={bits_per_sample}"
            )));
        }
    };
    let ch = usize::from(channels);
    let frame_bytes = ch
        .checked_mul(bytes_per_sample)
        .ok_or_else(|| AudioError::Decode("WAV frame byte size overflow".to_string()))?;
    if block_align != 0 && usize::from(block_align) != frame_bytes {
        return Err(AudioError::Decode(format!(
            "WAV block_align {block_align} disagrees with frame size {frame_bytes}"
        )));
    }

    let data = data_slice.ok_or_else(|| AudioError::Decode("WAV missing data chunk".to_string()))?;
    if !data.len().is_multiple_of(frame_bytes) {
        return Err(AudioError::Decode(format!(
            "WAV data length {} is not a multiple of frame size {frame_bytes}",
            data.len()
        )));
    }
    let frame_count = data.len() / frame_bytes;
    if frame_count > MAX_DECODED_FRAMES {
        return Err(AudioError::Decode(format!(
            "WAV frame count {frame_count} exceeds limit {MAX_DECODED_FRAMES}"
        )));
    }

    let mut frames = Vec::with_capacity(frame_count);
    let mut ch_buf = [0.0f32; 8];

    for f in 0..frame_count {
        for (c, slot) in ch_buf.iter_mut().enumerate().take(ch) {
            let p = f * frame_bytes + c * bytes_per_sample;
            let v = match (fmt_tag, bits_per_sample) {
                (1, 8) => (f32::from(data[p]) - 128.0) / 128.0,
                (1, 16) => {
                    let s = i16::from_le_bytes([data[p], data[p + 1]]);
                    f32::from(s) / 32768.0
                }
                (1, 24) => {
                    let sign = if (data[p + 2] & 0x80) != 0 { 0xFF } else { 0x00 };
                    let s = i32::from_le_bytes([data[p], data[p + 1], data[p + 2], sign]);
                    (s as f32) / 8_388_608.0
                }
                (1, 32) => {
                    let s = i32::from_le_bytes(data[p..p + 4].try_into().unwrap());
                    (s as f32) / 2_147_483_648.0
                }
                (3, 32) => sanitize_sample(f32::from_le_bytes(data[p..p + 4].try_into().unwrap())),
                _ => unreachable!(),
            };
            *slot = v;
        }
        frames.push(downmix_channels_to_stereo(&ch_buf[..ch]));
    }

    Ok(StereoAudioClip {
        sample_rate,
        frames,
    })
}

/// Downmixes 1..=8 speaker channels into `[left, right]` preserving center and surrounds via
/// ITU-R BS.775 coefficients for >= 3 channels.
#[inline]
fn downmix_channels_to_stereo(ch: &[f32]) -> [f32; 2] {
    match ch.len() {
        0 => [0.0, 0.0],
        1 => [ch[0], ch[0]],
        2 => [ch[0], ch[1]],
        3 => {
            // L, R, C
            let c = ch[2] * std::f32::consts::FRAC_1_SQRT_2;
            let norm = 1.0 / (1.0 + std::f32::consts::FRAC_1_SQRT_2);
            [((ch[0] + c) * norm).clamp(-1.0, 1.0), ((ch[1] + c) * norm).clamp(-1.0, 1.0)]
        }
        4 => {
            // FL, FR, RL, RR
            let ls = ch[2] * std::f32::consts::FRAC_1_SQRT_2;
            let rs = ch[3] * std::f32::consts::FRAC_1_SQRT_2;
            let norm = 1.0 / (1.0 + std::f32::consts::FRAC_1_SQRT_2);
            [((ch[0] + ls) * norm).clamp(-1.0, 1.0), ((ch[1] + rs) * norm).clamp(-1.0, 1.0)]
        }
        5 => {
            // FL, FR, C, RL, RR
            let c = ch[2] * std::f32::consts::FRAC_1_SQRT_2;
            let ls = ch[3] * std::f32::consts::FRAC_1_SQRT_2;
            let rs = ch[4] * std::f32::consts::FRAC_1_SQRT_2;
            let norm = 1.0 / (1.0 + 2.0 * std::f32::consts::FRAC_1_SQRT_2);
            [
                ((ch[0] + c + ls) * norm).clamp(-1.0, 1.0),
                ((ch[1] + c + rs) * norm).clamp(-1.0, 1.0),
            ]
        }
        6 => {
            // 5.1: FL, FR, C, LFE, RL, RR
            let c = ch[2] * std::f32::consts::FRAC_1_SQRT_2;
            let lfe = ch[3] * 0.25;
            let ls = ch[4] * std::f32::consts::FRAC_1_SQRT_2;
            let rs = ch[5] * std::f32::consts::FRAC_1_SQRT_2;
            let norm = 1.0 / (1.25 + 2.0 * std::f32::consts::FRAC_1_SQRT_2);
            [
                ((ch[0] + c + lfe + ls) * norm).clamp(-1.0, 1.0),
                ((ch[1] + c + lfe + rs) * norm).clamp(-1.0, 1.0),
            ]
        }
        _ => {
            // 7.1 (or 7ch): FL, FR, C, LFE, BL, BR, SL, SR
            let c = ch[2] * std::f32::consts::FRAC_1_SQRT_2;
            let lfe = ch[3] * 0.25;
            let bl = ch[4] * 0.5;
            let br = ch[5] * 0.5;
            let sl = ch.get(6).copied().unwrap_or(0.0) * 0.5;
            let sr = ch.get(7).copied().unwrap_or(0.0) * 0.5;
            let norm = 1.0 / (2.25 + std::f32::consts::FRAC_1_SQRT_2);
            [
                ((ch[0] + c + lfe + bl + sl) * norm).clamp(-1.0, 1.0),
                ((ch[1] + c + lfe + br + sr) * norm).clamp(-1.0, 1.0),
            ]
        }
    }
}

/// Decodes an Ogg Vorbis stream to mono `f32` PCM (`Plugins/PaceNote/**/*.ogg`, `audio.dat` music),
/// pre-validating all Ogg/Vorbis headers before `lewton` allocates and handling chained stream rate changes.
pub fn decode_ogg(bytes: &[u8]) -> Result<AudioClip> {
    Ok(decode_ogg_stereo(bytes)?.to_mono())
}

/// Decodes an Ogg Vorbis stream preserving stereo channels (`ba.ogg`, `sp.ogg`, replay music),
/// pre-validating all Ogg/Vorbis headers before `lewton` allocates and converting chained logical
/// streams to the initial stream's sample rate.
pub fn decode_ogg_stereo(bytes: &[u8]) -> Result<StereoAudioClip> {
    if bytes.len() > MAX_COMPRESSED_AUDIO_BYTES {
        return Err(AudioError::Decode(format!(
            "OGG input size {} exceeds limit {MAX_COMPRESSED_AUDIO_BYTES}",
            bytes.len()
        )));
    }
    // Strip optional retail RBR `INFO` metadata preamble before `OggS`.
    let ogg_bytes = if bytes.len() >= 4 && &bytes[0..4] == b"INFO" {
        let search_limit = bytes.len().min(4096);
        match bytes[..search_limit].windows(4).position(|w| w == b"OggS") {
            Some(pos) => &bytes[pos..],
            None => {
                return Err(AudioError::Decode(
                    "OGG INFO preamble missing OggS sync word".to_string(),
                ));
            }
        }
    } else {
        bytes
    };

    // Pre-validate every logical stream's ident/comment/setup packets BEFORE invoking `lewton`,
    // eliminating unchecked `Vec::with_capacity` OOMs in `lewton::header::read_header_comment/setup`.
    validate_ogg_vorbis_headers(ogg_bytes)?;

    let mut rdr = OggStreamReader::new(Cursor::new(ogg_bytes))
        .map_err(|e| AudioError::Decode(format!("ogg header: {e}")))?;
    let base_sr = rdr.ident_hdr.audio_sample_rate;
    if base_sr == 0 || base_sr > 384_000 {
        return Err(AudioError::Decode(format!(
            "unsupported OGG sample rate {base_sr}"
        )));
    }

    let mut out_frames: Vec<[f32; 2]> = Vec::new();
    let mut seg_sr = base_sr;
    let mut seg_frames: Vec<[f32; 2]> = Vec::new();
    let mut total_estimated_frames = 0usize;

    let flush_segment = |out: &mut Vec<[f32; 2]>, seg: &mut Vec<[f32; 2]>, sr: u32| -> Result<()> {
        if seg.is_empty() {
            return Ok(());
        }
        if sr == base_sr {
            if out.len().saturating_add(seg.len()) > MAX_DECODED_FRAMES {
                return Err(AudioError::Decode(format!(
                    "OGG decoded frame count exceeds limit {MAX_DECODED_FRAMES}"
                )));
            }
            out.append(seg);
        } else {
            let clip = StereoAudioClip {
                sample_rate: sr,
                frames: std::mem::take(seg),
            };
            let resampled = clip.resampled(base_sr);
            if out.len().saturating_add(resampled.frames.len()) > MAX_DECODED_FRAMES {
                return Err(AudioError::Decode(format!(
                    "OGG resampled frame count exceeds limit {MAX_DECODED_FRAMES}"
                )));
            }
            out.extend(resampled.frames);
        }
        Ok(())
    };

    while let Some(pkt) = rdr
        .read_dec_packet_itl()
        .map_err(|e| AudioError::Decode(format!("ogg decode: {e}")))?
    {
        let cur_sr = rdr.ident_hdr.audio_sample_rate;
        let cur_ch = usize::from(rdr.ident_hdr.audio_channels);
        if cur_sr == 0 || cur_sr > 384_000 || cur_ch == 0 || cur_ch > 8 {
            return Err(AudioError::Decode(format!(
                "invalid OGG chained stream format sr={cur_sr} ch={cur_ch}"
            )));
        }
        if cur_sr != seg_sr {
            flush_segment(&mut out_frames, &mut seg_frames, seg_sr)?;
            seg_sr = cur_sr;
        }
        let n_frames = pkt.len() / cur_ch;
        // Scale frame budget accounting for resampling ratio if chained rate differs.
        let est_base_frames = if cur_sr == base_sr {
            n_frames
        } else {
            ((n_frames as u128 * u128::from(base_sr)) / u128::from(cur_sr).max(1)) as usize
        };
        total_estimated_frames = total_estimated_frames.saturating_add(est_base_frames.max(1));
        if total_estimated_frames > MAX_DECODED_FRAMES
            || seg_frames.len().saturating_add(n_frames) > MAX_DECODED_FRAMES
        {
            return Err(AudioError::Decode(format!(
                "OGG decoded frame count exceeds limit {MAX_DECODED_FRAMES}"
            )));
        }

        let mut ch_buf = [0.0f32; 8];
        for frame in pkt.chunks_exact(cur_ch) {
            for (c, &s) in frame.iter().enumerate() {
                ch_buf[c] = f32::from(s) / 32768.0;
            }
            seg_frames.push(downmix_channels_to_stereo(&ch_buf[..cur_ch]));
        }
    }
    flush_segment(&mut out_frames, &mut seg_frames, seg_sr)?;

    Ok(StereoAudioClip {
        sample_rate: base_sr,
        frames: out_frames,
    })
}

/// Validates all OggS page framing and Vorbis ident/comment/setup packets across EVERY logical
/// stream (initial and chained) before `lewton` parses them, blocking unchecked heap allocations.
fn validate_ogg_vorbis_headers(bytes: &[u8]) -> Result<()> {
    use std::collections::HashMap;

    struct StreamHeaderState {
        headers_done: u8,
        channels: u8,
        pkt_buf: Vec<u8>,
    }

    if bytes.len() < 27 || &bytes[0..4] != b"OggS" {
        return Err(AudioError::Decode("OGG missing OggS capture pattern".to_string()));
    }

    let mut streams: HashMap<u32, StreamHeaderState> = HashMap::new();
    let mut off = 0usize;
    let mut valid_streams = 0usize;

    while off < bytes.len() {
        // Allow trailing garbage only if no more full OggS page exists; require first page valid.
        if off + 27 > bytes.len() {
            if valid_streams == 0 {
                return Err(AudioError::Decode("truncated OggS page header".to_string()));
            }
            break;
        }
        if &bytes[off..off + 4] != b"OggS" {
            // Advance to next OggS sync if present (chained streams with padding), else stop.
            if valid_streams == 0 {
                return Err(AudioError::Decode("invalid OggS page magic".to_string()));
            }
            match bytes[off..].windows(4).position(|w| w == b"OggS") {
                Some(rel) => {
                    off += rel;
                    continue;
                }
                None => break,
            }
        }
        let version = bytes[off + 4];
        if version != 0 {
            return Err(AudioError::Decode(format!("unsupported Ogg version {version}")));
        }
        let header_type = bytes[off + 5];
        let serial = u32::from_le_bytes(bytes[off + 14..off + 18].try_into().unwrap());
        let page_segments = usize::from(bytes[off + 26]);
        let seg_table_end = off + 27 + page_segments;
        if seg_table_end > bytes.len() {
            return Err(AudioError::Decode("truncated OggS segment table".to_string()));
        }
        let seg_table = &bytes[off + 27..seg_table_end];
        let body_len: usize = seg_table.iter().map(|&l| usize::from(l)).sum();
        let body_end = seg_table_end
            .checked_add(body_len)
            .ok_or_else(|| AudioError::Decode("OggS page body overflow".to_string()))?;
        if body_end > bytes.len() {
            return Err(AudioError::Decode("truncated OggS page body".to_string()));
        }
        let body = &bytes[seg_table_end..body_end];

        // BOS flag starts a new logical stream (or resets a reused serial in a chained file).
        if (header_type & 0x02) != 0 {
            if streams.len() >= 128 {
                return Err(AudioError::Decode("too many chained Ogg streams".to_string()));
            }
            streams.insert(
                serial,
                StreamHeaderState {
                    headers_done: 0,
                    channels: 0,
                    pkt_buf: Vec::new(),
                },
            );
        }

        if let Some(st) = streams.get_mut(&serial)
            && st.headers_done < 3
        {
            let mut bpos = 0usize;
            for &lacing in seg_table {
                let slen = usize::from(lacing);
                let seg_slice = &body[bpos..bpos + slen];
                bpos += slen;

                if st.pkt_buf.len().saturating_add(slen) > MAX_VORBIS_SETUP_PACKET_BYTES {
                    return Err(AudioError::Decode(format!(
                        "Vorbis header packet #{} exceeds limit {MAX_VORBIS_SETUP_PACKET_BYTES}",
                        st.headers_done
                    )));
                }
                st.pkt_buf.extend_from_slice(seg_slice);

                if lacing < 255 {
                    match st.headers_done {
                        0 => {
                            st.channels = validate_vorbis_ident_packet(&st.pkt_buf)?;
                        }
                        1 => {
                            validate_vorbis_comment_packet(&st.pkt_buf)?;
                        }
                        2 => {
                            validate_vorbis_setup_packet(&st.pkt_buf, st.channels)?;
                            valid_streams += 1;
                        }
                        _ => {}
                    }
                    st.headers_done += 1;
                    st.pkt_buf.clear();
                    if st.headers_done >= 3 {
                        break;
                    }
                }
            }
        }

        off = body_end;
    }

    if valid_streams == 0 {
        return Err(AudioError::Decode(
            "OGG stream missing complete Vorbis headers".to_string(),
        ));
    }
    Ok(())
}

fn validate_vorbis_ident_packet(pkt: &[u8]) -> Result<u8> {
    if pkt.len() < 30 || &pkt[0..7] != b"\x01vorbis" {
        return Err(AudioError::Decode("invalid Vorbis ident packet".to_string()));
    }
    let version = u32::from_le_bytes(pkt[7..11].try_into().unwrap());
    let channels = pkt[11];
    let sample_rate = u32::from_le_bytes(pkt[12..16].try_into().unwrap());
    let bs_byte = pkt[28];
    let bs0 = bs_byte & 0x0F;
    let bs1 = bs_byte >> 4;
    let framing = pkt[29] & 1;
    if version != 0
        || channels == 0
        || channels > 8
        || !(1_000..=384_000).contains(&sample_rate)
        || !(6..=13).contains(&bs0)
        || !(6..=13).contains(&bs1)
        || bs0 > bs1
        || framing == 0
    {
        return Err(AudioError::Decode(format!(
            "invalid Vorbis ident parameters ver={version} ch={channels} sr={sample_rate} bs=({bs0},{bs1})"
        )));
    }
    Ok(channels)
}

fn validate_vorbis_comment_packet(pkt: &[u8]) -> Result<()> {
    if pkt.len() < 15 || &pkt[0..7] != b"\x03vorbis" {
        return Err(AudioError::Decode(
            "invalid Vorbis comment packet".to_string(),
        ));
    }
    let vendor_len = u32::from_le_bytes(pkt[7..11].try_into().unwrap()) as usize;
    let after_vendor = 11usize
        .checked_add(vendor_len)
        .ok_or_else(|| AudioError::Decode("Vorbis vendor_length overflow".to_string()))?;
    if vendor_len > 65_536 || after_vendor + 4 > pkt.len() {
        return Err(AudioError::Decode(format!(
            "Vorbis vendor_length {vendor_len} exceeds packet length {}",
            pkt.len()
        )));
    }
    let list_len =
        u32::from_le_bytes(pkt[after_vendor..after_vendor + 4].try_into().unwrap()) as usize;
    if list_len > 4_096 {
        return Err(AudioError::Decode(format!(
            "Vorbis user_comment_list_length {list_len} exceeds limit 4096"
        )));
    }
    let mut pos = after_vendor + 4;
    for _ in 0..list_len {
        if pos + 4 > pkt.len() {
            return Err(AudioError::Decode(
                "truncated Vorbis user comment length".to_string(),
            ));
        }
        let clen = u32::from_le_bytes(pkt[pos..pos + 4].try_into().unwrap()) as usize;
        pos += 4;
        let next = pos
            .checked_add(clen)
            .ok_or_else(|| AudioError::Decode("Vorbis comment length overflow".to_string()))?;
        if next > pkt.len() {
            return Err(AudioError::Decode(format!(
                "Vorbis comment length {clen} exceeds packet length {}",
                pkt.len()
            )));
        }
        pos = next;
    }
    if pos >= pkt.len() || (pkt[pos] & 1) == 0 {
        return Err(AudioError::Decode(
            "Vorbis comment packet missing framing bit".to_string(),
        ));
    }
    Ok(())
}

/// LSB bit reader for pre-validating Vorbis setup header allocations before `lewton::header::read_header_setup`.
struct LsbBitReader<'a> {
    data: &'a [u8],
    bit_pos: usize,
}

impl<'a> LsbBitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, bit_pos: 0 }
    }

    fn remaining_bits(&self) -> usize {
        self.data.len().saturating_mul(8).saturating_sub(self.bit_pos)
    }

    fn read_bits(&mut self, count: usize) -> Option<u32> {
        if count > 32 || count > self.remaining_bits() {
            return None;
        }
        let mut out = 0u32;
        for i in 0..count {
            let byte_idx = self.bit_pos >> 3;
            let bit_idx = self.bit_pos & 7;
            let bit = u32::from((self.data[byte_idx] >> bit_idx) & 1);
            out |= bit << i;
            self.bit_pos += 1;
        }
        Some(out)
    }

    fn skip_bits(&mut self, count: usize) -> bool {
        if count > self.remaining_bits() {
            return false;
        }
        self.bit_pos += count;
        true
    }
}

fn ilog_u32(v: u32) -> usize {
    (32 - v.leading_zeros()) as usize
}

/// Validates Vorbis setup packet codebook/floor/residue/mapping/mode tables against memory limits
/// before `lewton::header::read_header_setup` can allocate unchecked vectors.
fn validate_vorbis_setup_packet(pkt: &[u8], _channels: u8) -> Result<()> {
    if pkt.len() < 8 || pkt.len() > MAX_VORBIS_SETUP_PACKET_BYTES || &pkt[0..7] != b"\x05vorbis" {
        return Err(AudioError::Decode("invalid Vorbis setup packet".to_string()));
    }
    let mut br = LsbBitReader::new(&pkt[7..]);
    let cb_count = br
        .read_bits(8)
        .ok_or_else(|| AudioError::Decode("truncated Vorbis setup codebook count".to_string()))?
        as usize
        + 1;
    let mut total_entries = 0usize;

    for _ in 0..cb_count {
        let sync = br
            .read_bits(24)
            .ok_or_else(|| AudioError::Decode("truncated Vorbis codebook sync".to_string()))?;
        if sync != 0x564342 {
            return Err(AudioError::Decode(format!(
                "invalid Vorbis codebook sync {sync:#x}"
            )));
        }
        let dims = br
            .read_bits(16)
            .ok_or_else(|| AudioError::Decode("truncated Vorbis codebook dims".to_string()))?
            as usize;
        let entries = br
            .read_bits(24)
            .ok_or_else(|| AudioError::Decode("truncated Vorbis codebook entries".to_string()))?
            as usize;
        if dims > 256 || entries > 65_536 {
            return Err(AudioError::Decode(format!(
                "Vorbis codebook dims={dims} entries={entries} exceeds safety limit"
            )));
        }
        total_entries = total_entries.saturating_add(entries);
        if total_entries > MAX_VORBIS_TOTAL_CODEBOOK_ENTRIES {
            return Err(AudioError::Decode(format!(
                "Vorbis total codebook entries {total_entries} exceeds limit {MAX_VORBIS_TOTAL_CODEBOOK_ENTRIES}"
            )));
        }
        let ordered = br
            .read_bits(1)
            .ok_or_else(|| AudioError::Decode("truncated Vorbis codebook ordered flag".to_string()))?;
        if ordered == 0 {
            let sparse = br.read_bits(1).ok_or_else(|| {
                AudioError::Decode("truncated Vorbis codebook sparse flag".to_string())
            })?;
            for _ in 0..entries {
                if sparse != 0 {
                    let present = br.read_bits(1).ok_or_else(|| {
                        AudioError::Decode("truncated Vorbis sparse flag".to_string())
                    })?;
                    if present == 0 {
                        continue;
                    }
                }
                if !br.skip_bits(5) {
                    return Err(AudioError::Decode(
                        "truncated Vorbis codeword length".to_string(),
                    ));
                }
            }
        } else {
            if !br.skip_bits(5) {
                return Err(AudioError::Decode(
                    "truncated Vorbis ordered start length".to_string(),
                ));
            }
            let mut cur = 0usize;
            while cur < entries {
                let rem = (entries - cur) as u32;
                let bits = ilog_u32(rem);
                let num = br.read_bits(bits).ok_or_else(|| {
                    AudioError::Decode("truncated Vorbis ordered run length".to_string())
                })? as usize;
                if num == 0 || cur + num > entries {
                    return Err(AudioError::Decode(
                        "invalid Vorbis ordered codebook run length".to_string(),
                    ));
                }
                cur += num;
            }
        }

        let lookup_type = br.read_bits(4).ok_or_else(|| {
            AudioError::Decode("truncated Vorbis codebook lookup type".to_string())
        })?;
        match lookup_type {
            0 => {}
            1 | 2 => {
                // min_val(32) + delta_val(32) + value_bits(4) + seq_p(1) = 69 bits
                if !br.skip_bits(64) {
                    return Err(AudioError::Decode(
                        "truncated Vorbis VQ min/delta".to_string(),
                    ));
                }
                let val_bits = br.read_bits(4).ok_or_else(|| {
                    AudioError::Decode("truncated Vorbis VQ value bits".to_string())
                })? as usize
                    + 1;
                if !br.skip_bits(1) {
                    return Err(AudioError::Decode("truncated Vorbis VQ seq_p".to_string()));
                }
                let lookup_vals = if lookup_type == 1 {
                    lookup1_values(entries, dims)
                } else {
                    entries.saturating_mul(dims)
                };
                if lookup_vals > 65_536 {
                    return Err(AudioError::Decode(format!(
                        "Vorbis codebook lookup_vals {lookup_vals} exceeds limit"
                    )));
                }
                let bits_needed = lookup_vals.saturating_mul(val_bits);
                if !br.skip_bits(bits_needed) {
                    return Err(AudioError::Decode(
                        "truncated Vorbis VQ multiplicands".to_string(),
                    ));
                }
            }
            _ => {
                return Err(AudioError::Decode(format!(
                    "invalid Vorbis codebook lookup_type {lookup_type}"
                )));
            }
        }
    }
    Ok(())
}

/// Vorbis I specification §3.2.1 `lookup1_values(entries, dimensions)`:
/// greatest integer `r` such that `r^dimensions <= entries`.
fn lookup1_values(entries: usize, dims: usize) -> usize {
    if dims == 0 || entries == 0 {
        return 0;
    }
    let mut r = (entries as f64).powf(1.0 / dims as f64).floor() as usize;
    while (r + 1).checked_pow(dims as u32).is_some_and(|p| p <= entries) {
        r += 1;
    }
    while r > 0 && r.checked_pow(dims as u32).is_none_or(|p| p > entries) {
        r -= 1;
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wav_validation_rejects_malformed_and_sanitizes_nan_float() {
        // Unsupported format tag (0x0055 MP3) even with 0 data frames must be rejected.
        let mut wav = Vec::new();
        wav.extend_from_slice(b"RIFF");
        wav.extend_from_slice(&36u32.to_le_bytes());
        wav.extend_from_slice(b"WAVE");
        wav.extend_from_slice(b"fmt ");
        wav.extend_from_slice(&16u32.to_le_bytes());
        wav.extend_from_slice(&0x0055u16.to_le_bytes());
        wav.extend_from_slice(&1u16.to_le_bytes());
        wav.extend_from_slice(&44100u32.to_le_bytes());
        wav.extend_from_slice(&88200u32.to_le_bytes());
        wav.extend_from_slice(&2u16.to_le_bytes());
        wav.extend_from_slice(&16u16.to_le_bytes());
        wav.extend_from_slice(b"data");
        wav.extend_from_slice(&0u32.to_le_bytes());
        assert!(decode_wav(&wav).is_err());

        // IEEE float32 WAV containing NaN must decode cleanly with NaN sanitized to 0.0.
        let mut fwav = Vec::new();
        fwav.extend_from_slice(b"RIFF");
        fwav.extend_from_slice(&44u32.to_le_bytes());
        fwav.extend_from_slice(b"WAVE");
        fwav.extend_from_slice(b"fmt ");
        fwav.extend_from_slice(&16u32.to_le_bytes());
        fwav.extend_from_slice(&3u16.to_le_bytes()); // IEEE float
        fwav.extend_from_slice(&1u16.to_le_bytes());
        fwav.extend_from_slice(&48000u32.to_le_bytes());
        fwav.extend_from_slice(&192000u32.to_le_bytes());
        fwav.extend_from_slice(&4u16.to_le_bytes());
        fwav.extend_from_slice(&32u16.to_le_bytes());
        fwav.extend_from_slice(b"data");
        fwav.extend_from_slice(&8u32.to_le_bytes());
        fwav.extend_from_slice(&f32::NAN.to_le_bytes());
        fwav.extend_from_slice(&0.5f32.to_le_bytes());
        let clip = decode_wav(&fwav).expect("float32 WAV with NaN decodes");
        assert_eq!(clip.samples, vec![0.0, 0.5]);

        // Zero-rate clip resampling never panics or OOMs.
        let bad = AudioClip {
            sample_rate: 0,
            samples: vec![0.5; 16],
        };
        assert!(bad.resampled(48_000).samples.is_empty());
    }
}
