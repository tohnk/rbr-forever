//! Pure-Rust WAV and Ogg Vorbis audio decoders with strict header/allocation budgets,
//! stereo preservation, and band-limited resampling.

use std::io::{Cursor, Read};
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
/// Maximum expanded VQ lookup table values (`entries * dims`) per codebook in `lewton`.
const MAX_VORBIS_EXPANDED_VQ_PER_BOOK: usize = 262_144;
/// Maximum total expanded VQ lookup table values (`sum(entries * dims)`) across a stream.
const MAX_VORBIS_TOTAL_EXPANDED_VQ: usize = 1_048_576;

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

/// Decoded track metadata extracted from retail Warthog 132-byte `"INFO"` `.ogg` preambles
/// (`RBR!0x004dc2b0`: bytes `4..68` song title, `68..132` artist) with optional Vorbis comment
/// (`TITLE=`/`ARTIST=`) fallback for custom community tracks.
///
/// Provenance: rbr_sse_non4gb:0x004dc2b0, rbr_sse_non4gb:0x004b4bf0
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct OggTrackMetadata {
    pub song: Option<String>,
    pub artist: Option<String>,
}

impl OggTrackMetadata {
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.song.as_deref().is_none_or(|s| s.trim().is_empty())
            && self.artist.as_deref().is_none_or(|s| s.trim().is_empty())
    }
}

fn decode_fixed_latin1_cstr(slice: &[u8]) -> Option<String> {
    let nul = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    let decoded: String = slice[..nul].iter().map(|&b| char::from(b)).collect();
    let trimmed = decoded.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

/// Extracts song title and artist metadata from raw `.ogg` bytes without decoding PCM audio:
/// 1. Primary (retail `RBR!0x004dc2b0`): parses Warthog's 132-byte `"INFO"` preamble (`+4..68` song, `+68..132` artist).
/// 2. Fallback (custom tracks lacking `"INFO"`): reads standard Vorbis comment header (`TITLE=`/`ARTIST=`).
///
/// Provenance: rbr_sse_non4gb:0x004dc2b0
#[must_use]
pub fn extract_ogg_track_metadata(bytes: &[u8]) -> OggTrackMetadata {
    let mut meta = OggTrackMetadata::default();
    if bytes.len() >= 132 && &bytes[0..4] == b"INFO" {
        meta.song = decode_fixed_latin1_cstr(&bytes[4..68]);
        meta.artist = decode_fixed_latin1_cstr(&bytes[68..132]);
        if !meta.is_empty() {
            return meta;
        }
    }
    // Optional standard Vorbis comment fallback (`\x03vorbis`) for custom user `.ogg` tracks.
    let search_cap = bytes.len().min(65_536);
    let hay = &bytes[..search_cap];
    let Some(pos) = hay.windows(7).position(|w| w == b"\x03vorbis") else {
        return meta;
    };
    let mut cur = pos + 7;
    if cur + 4 > hay.len() {
        return meta;
    }
    let vendor_len = u32::from_le_bytes(hay[cur..cur + 4].try_into().unwrap()) as usize;
    cur = cur.saturating_add(4).saturating_add(vendor_len);
    if cur + 4 > hay.len() {
        return meta;
    }
    let comment_count = (u32::from_le_bytes(hay[cur..cur + 4].try_into().unwrap()) as usize).min(64);
    cur += 4;
    for _ in 0..comment_count {
        if cur + 4 > hay.len() {
            break;
        }
        let clen = u32::from_le_bytes(hay[cur..cur + 4].try_into().unwrap()) as usize;
        cur += 4;
        if clen > 4096 || cur + clen > hay.len() {
            break;
        }
        let s = String::from_utf8_lossy(&hay[cur..cur + clen]);
        cur += clen;
        if let Some((k, v)) = s.split_once('=') {
            let val = v.trim();
            if val.is_empty() {
                continue;
            }
            if k.eq_ignore_ascii_case("TITLE") && meta.song.is_none() {
                meta.song = Some(val.to_string());
            } else if k.eq_ignore_ascii_case("ARTIST") && meta.artist.is_none() {
                meta.artist = Some(val.to_string());
            }
        }
    }
    meta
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

/// Reads a file from disk strictly bounded to `max_bytes` before allocating a full buffer.
fn read_bounded_file(path: &Path, max_bytes: usize) -> Result<Vec<u8>> {
    let file = std::fs::File::open(path)?;
    if let Ok(meta) = file.metadata()
        && meta.len() > max_bytes as u64
    {
        return Err(AudioError::Decode(format!(
            "audio file '{}' size {} exceeds limit {max_bytes}",
            path.display(),
            meta.len()
        )));
    }
    let mut buf = Vec::new();
    let mut limited = file.take(max_bytes as u64 + 1);
    limited.read_to_end(&mut buf)?;
    if buf.len() > max_bytes {
        return Err(AudioError::Decode(format!(
            "audio file '{}' exceeds size limit {max_bytes}",
            path.display()
        )));
    }
    Ok(buf)
}

/// Loads and decodes a `.wav` or `.ogg` file from disk as mono PCM (strictly size-bounded before reading).
pub fn load_audio_file(path: &Path) -> Result<AudioClip> {
    let bytes = read_bounded_file(path, MAX_COMPRESSED_AUDIO_BYTES)?;
    decode_audio_bytes(&bytes)
}

/// Loads and decodes a `.wav` or `.ogg` file from disk preserving stereo channels (strictly size-bounded).
pub fn load_audio_file_stereo(path: &Path) -> Result<StereoAudioClip> {
    let bytes = read_bounded_file(path, MAX_COMPRESSED_AUDIO_BYTES)?;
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

/// Extracts the first loop `(start_frame, end_frame)` from an optional RIFF `smpl` chunk
/// (e.g. `Audio/Ambient/heli_g.wav` `0..62975`, `heli_r.wav` `0..59004`). Returns `None` if
/// absent or malformed.
#[must_use]
pub fn decode_wav_loop_points(bytes: &[u8]) -> Option<(u32, u32)> {
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return None;
    }
    let riff_payload_len = u32::from_le_bytes(bytes[4..8].try_into().ok()?) as usize;
    let riff_end = if riff_payload_len == bytes.len() {
        bytes.len()
    } else {
        8usize.checked_add(riff_payload_len)?.min(bytes.len())
    };
    let mut off = 12usize;
    while off + 8 <= riff_end {
        let id = &bytes[off..off + 4];
        let size = u32::from_le_bytes(bytes[off + 4..off + 8].try_into().ok()?) as usize;
        off += 8;
        let end = off.checked_add(size)?;
        if end > riff_end {
            break;
        }
        if id == b"smpl" && size >= 60 {
            let pay = &bytes[off..end];
            let num_loops = u32::from_le_bytes(pay[28..32].try_into().ok()?);
            if num_loops >= 1 {
                let start = u32::from_le_bytes(pay[44..48].try_into().ok()?);
                let loop_end = u32::from_le_bytes(pay[48..52].try_into().ok()?);
                if loop_end > start {
                    return Some((start, loop_end));
                }
            }
        }
        off = end.saturating_add(size & 1);
    }
    None
}

/// Decodes PCM (8/16/24/32-bit) or IEEE-754 float (32-bit) WAV bytes preserving stereo channels
/// and applying ITU-R BS.775 downmix for multichannel/surround layouts.
///
/// Provenance: rbr_sse_non4gb:0x004dd740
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
    let riff_payload_len = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
    let riff_end_raw = 8usize
        .checked_add(riff_payload_len)
        .ok_or_else(|| AudioError::Decode("WAV RIFF size overflow".to_string()))?;
    // Warthog authored shipped `Audio/RallyIncident/Eng/snd_chopper.wav` with
    // `riff_payload_len == bytes.len()` (off by the 8-byte RIFF header, so `riff_end == len + 8`)
    // while `fmt ` and `data` terminate cleanly at EOF. Accept only that exact `+8` quirk;
    // still reject genuine truncation and enforce `riff_end < bytes.len()` for trailing junk.
    let riff_end = if riff_payload_len == bytes.len() {
        bytes.len()
    } else if riff_payload_len < 4 || riff_end_raw > bytes.len() {
        return Err(AudioError::Decode(format!(
            "WAV RIFF envelope truncated (declared {riff_end_raw} bytes, {} available)",
            bytes.len()
        )));
    } else {
        riff_end_raw
    };

    let mut fmt_seen = false;
    let mut fmt_tag = 0u16;
    let mut channels = 0u16;
    let mut sample_rate = 0u32;
    let mut block_align = 0u16;
    let mut bits_per_sample = 0u16;
    let mut channel_mask: Option<u32> = None;
    let mut data_slice: Option<&[u8]> = None;

    let mut off = 12usize;
    while off + 8 <= riff_end {
        let id = &bytes[off..off + 4];
        let size = u32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap()) as usize;
        off += 8;
        let Some(end) = off.checked_add(size) else {
            return Err(AudioError::Decode("WAV chunk size overflow".to_string()));
        };
        if end > riff_end {
            if id == b"fmt " || id == b"data" {
                return Err(AudioError::Decode(format!(
                    "WAV chunk {:?} truncated ({} bytes declared, {} available in RIFF envelope)",
                    String::from_utf8_lossy(id),
                    size,
                    riff_end - off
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
            channel_mask = None;
            if raw_tag == 0xFFFE {
                if payload.len() < 40 {
                    return Err(AudioError::Decode(
                        "WAVE_FORMAT_EXTENSIBLE fmt chunk shorter than 40 bytes".to_string(),
                    ));
                }
                let cb_size = u16::from_le_bytes(payload[16..18].try_into().unwrap());
                let valid_bits = u16::from_le_bytes(payload[18..20].try_into().unwrap());
                let dw_mask = u32::from_le_bytes(payload[20..24].try_into().unwrap());
                if cb_size < 22 || (valid_bits > 0 && valid_bits > bits_per_sample) {
                    return Err(AudioError::Decode(format!(
                        "invalid WAVE_FORMAT_EXTENSIBLE cb_size={cb_size} valid_bits={valid_bits}/{bits_per_sample}"
                    )));
                }
                if dw_mask != 0 {
                    channel_mask = Some(dw_mask);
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
        frames.push(downmix_channels_with_mask(&ch_buf[..ch], channel_mask));
    }

    Ok(StereoAudioClip {
        sample_rate,
        frames,
    })
}

/// Downmixes 1..=8 channels honoring an optional Microsoft `WAVE_FORMAT_EXTENSIBLE` `dwChannelMask`
/// (preserving center/back-center symmetry for non-canonical layouts such as `FL|FR|FC|BC`), falling
/// back to canonical ITU-R BS.775 ordering when no speaker mask is supplied.
#[inline]
fn downmix_channels_with_mask(ch: &[f32], mask: Option<u32>) -> [f32; 2] {
    let Some(m) = mask else {
        return downmix_channels_to_stereo(ch);
    };
    if m == 0 || m.count_ones() as usize != ch.len() {
        return downmix_channels_to_stereo(ch);
    }
    let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;
    let mut sum_l = 0.0f32;
    let mut sum_r = 0.0f32;
    let mut weight_l = 0.0f32;
    let mut weight_r = 0.0f32;
    let mut idx = 0usize;
    for bit in 0..32u32 {
        if (m & (1u32 << bit)) == 0 {
            continue;
        }
        let s = ch[idx];
        idx += 1;
        // Canonical WAVEFORMATEXTENSIBLE speaker bit assignments:
        // 0=FL, 1=FR, 2=FC, 3=LFE, 4=BL, 5=BR, 6=FLC, 7=FRC, 8=BC, 9=SL, 10=SR, 11=TC, ...
        let (wl, wr) = match bit {
            0 => (1.0, 0.0),               // FRONT_LEFT
            1 => (0.0, 1.0),               // FRONT_RIGHT
            2 => (inv_sqrt2, inv_sqrt2),   // FRONT_CENTER
            3 => (0.25, 0.25),             // LOW_FREQUENCY
            4 | 9 => (inv_sqrt2, 0.0),     // BACK_LEFT / SIDE_LEFT
            5 | 10 => (0.0, inv_sqrt2),    // BACK_RIGHT / SIDE_RIGHT
            6 => (0.85, 0.15),             // FRONT_LEFT_OF_CENTER
            7 => (0.15, 0.85),             // FRONT_RIGHT_OF_CENTER
            8 => (0.5, 0.5),               // BACK_CENTER
            _ => (0.5, 0.5),               // TOP_* / symmetric fallback
        };
        sum_l += s * wl;
        sum_r += s * wr;
        weight_l += wl;
        weight_r += wr;
    }
    let norm = weight_l.max(weight_r).max(1.0);
    [(sum_l / norm).clamp(-1.0, 1.0), (sum_r / norm).clamp(-1.0, 1.0)]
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
///
/// Provenance: rbr_sse_non4gb:0x004dc2b0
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

    // Split sequential chained logical bitstreams and strictly validate every logical stream's
    // exact first 3 Vorbis header packets (ident/comment/setup, including expanded VQ table sizes)
    // BEFORE handing each standalone single-serial stream to a fresh `OggStreamReader::new`.
    // This prevents BOTH `lewton`'s chained-header cross-serial mismatch AND `lewton`'s chained
    // granule-cursor truncation bug on short second logical streams!
    let logical_streams = split_and_validate_ogg_streams(ogg_bytes)?;

    let mut base_sr: Option<u32> = None;
    let mut out_frames: Vec<[f32; 2]> = Vec::new();
    let mut total_estimated_frames = 0usize;

    for stream_slice in logical_streams {
        let mut rdr = OggStreamReader::new(Cursor::new(stream_slice))
            .map_err(|e| AudioError::Decode(format!("ogg header: {e}")))?;
        let sr = rdr.ident_hdr.audio_sample_rate;
        let ch = usize::from(rdr.ident_hdr.audio_channels);
        if sr == 0 || sr > 384_000 || ch == 0 || ch > 8 {
            return Err(AudioError::Decode(format!(
                "unsupported OGG stream format sr={sr} ch={ch}"
            )));
        }
        let target_sr = *base_sr.get_or_insert(sr);

        let mut seg_frames: Vec<[f32; 2]> = Vec::new();
        while let Some(pkt) = rdr
            .read_dec_packet_itl()
            .map_err(|e| AudioError::Decode(format!("ogg decode: {e}")))?
        {
            let cur_ch = usize::from(rdr.ident_hdr.audio_channels);
            if cur_ch == 0 || cur_ch > 8 {
                return Err(AudioError::Decode(format!(
                    "invalid OGG packet channel count {cur_ch}"
                )));
            }
            let n_frames = pkt.len() / cur_ch;
            let est_base_frames = if sr == target_sr {
                n_frames
            } else {
                ((n_frames as u128 * u128::from(target_sr)) / u128::from(sr).max(1)) as usize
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

        if sr == target_sr {
            if out_frames.len().saturating_add(seg_frames.len()) > MAX_DECODED_FRAMES {
                return Err(AudioError::Decode(format!(
                    "OGG decoded frame count exceeds limit {MAX_DECODED_FRAMES}"
                )));
            }
            out_frames.append(&mut seg_frames);
        } else if !seg_frames.is_empty() {
            let clip = StereoAudioClip {
                sample_rate: sr,
                frames: seg_frames,
            };
            let resampled = clip.resampled(target_sr);
            if out_frames.len().saturating_add(resampled.frames.len()) > MAX_DECODED_FRAMES {
                return Err(AudioError::Decode(format!(
                    "OGG resampled frame count exceeds limit {MAX_DECODED_FRAMES}"
                )));
            }
            out_frames.extend(resampled.frames);
        }
    }

    Ok(StereoAudioClip {
        sample_rate: base_sr.unwrap_or(44_100),
        frames: out_frames,
    })
}

/// Splits a physical Ogg bitstream into sequential single-serial logical bitstreams (RFC 3533 §4),
/// rejecting multiplexed/interleaved serials and strictly validating EVERY logical stream's exact
/// first 3 Vorbis header packets (`ident`, `comment`, `setup`) BEFORE invoking `lewton`.
fn split_and_validate_ogg_streams(bytes: &[u8]) -> Result<Vec<&[u8]>> {
    if bytes.len() < 27 || &bytes[0..4] != b"OggS" {
        return Err(AudioError::Decode(
            "OGG missing OggS capture pattern".to_string(),
        ));
    }

    let mut slices: Vec<&[u8]> = Vec::new();
    let mut off = 0usize;
    let mut cur_start: Option<usize> = None;
    let mut cur_serial: Option<u32> = None;
    let mut cur_headers_done: u8 = 0;
    let mut cur_channels: u8 = 0;
    let mut pkt_buf: Vec<u8> = Vec::new();

    while off < bytes.len() {
        if off + 27 > bytes.len() {
            if cur_start.is_none() && !slices.is_empty() {
                break;
            }
            return Err(AudioError::Decode("truncated OggS page header".to_string()));
        }
        if &bytes[off..off + 4] != b"OggS" {
            if cur_start.is_none() && !slices.is_empty() {
                match bytes[off..].windows(4).position(|w| w == b"OggS") {
                    Some(rel) => {
                        off += rel;
                        continue;
                    }
                    None => break,
                }
            }
            return Err(AudioError::Decode("invalid OggS page magic".to_string()));
        }
        let version = bytes[off + 4];
        if version != 0 {
            return Err(AudioError::Decode(format!(
                "unsupported Ogg version {version}"
            )));
        }
        let header_type = bytes[off + 5];
        let is_continued = (header_type & 0x01) != 0;
        let is_bos = (header_type & 0x02) != 0;
        let is_eos = (header_type & 0x04) != 0;
        let serial = u32::from_le_bytes(bytes[off + 14..off + 18].try_into().unwrap());
        let page_segments = usize::from(bytes[off + 26]);
        let seg_table_end = off + 27 + page_segments;
        if seg_table_end > bytes.len() {
            return Err(AudioError::Decode(
                "truncated OggS segment table".to_string(),
            ));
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

        if is_bos {
            // If a previous logical stream didn't set EOS before the next BOS, finalize it only if
            // its 3 Vorbis headers completed cleanly.
            if let Some(prev_start) = cur_start.take() {
                if cur_headers_done < 3 {
                    return Err(AudioError::Decode(
                        "previous Ogg logical stream incomplete before next BOS".to_string(),
                    ));
                }
                slices.push(&bytes[prev_start..off]);
            }
            if slices.len() >= 128 {
                return Err(AudioError::Decode(
                    "too many chained Ogg streams".to_string(),
                ));
            }
            if is_continued {
                return Err(AudioError::Decode(
                    "Ogg BOS page cannot have continuation flag set".to_string(),
                ));
            }
            cur_start = Some(off);
            cur_serial = Some(serial);
            cur_headers_done = 0;
            cur_channels = 0;
            pkt_buf.clear();
        } else {
            let Some(expected_serial) = cur_serial else {
                return Err(AudioError::Decode(
                    "Ogg non-BOS page appeared before any logical stream BOS".to_string(),
                ));
            };
            if serial != expected_serial {
                return Err(AudioError::Decode(format!(
                    "multiplexed/interleaved Ogg serial {serial:#x} inside stream {expected_serial:#x}"
                )));
            }
        }

        if cur_headers_done < 3 {
            let mut bpos = 0usize;
            for &lacing in seg_table {
                let slen = usize::from(lacing);
                let seg_slice = &body[bpos..bpos + slen];
                bpos += slen;

                if pkt_buf.len().saturating_add(slen) > MAX_VORBIS_SETUP_PACKET_BYTES {
                    return Err(AudioError::Decode(format!(
                        "Vorbis header packet #{cur_headers_done} exceeds limit {MAX_VORBIS_SETUP_PACKET_BYTES}"
                    )));
                }
                pkt_buf.extend_from_slice(seg_slice);

                if lacing < 255 {
                    match cur_headers_done {
                        0 => {
                            cur_channels = validate_vorbis_ident_packet(&pkt_buf)?;
                        }
                        1 => {
                            validate_vorbis_comment_packet(&pkt_buf)?;
                        }
                        2 => {
                            validate_vorbis_setup_packet(&pkt_buf, cur_channels)?;
                        }
                        _ => {}
                    }
                    cur_headers_done += 1;
                    pkt_buf.clear();
                    if cur_headers_done >= 3 {
                        break;
                    }
                }
            }
        }

        off = body_end;

        if is_eos {
            if cur_headers_done < 3 {
                return Err(AudioError::Decode(
                    "Ogg logical stream reached EOS before 3 Vorbis headers completed".to_string(),
                ));
            }
            if let Some(start) = cur_start.take() {
                slices.push(&bytes[start..off]);
            }
            cur_serial = None;
            cur_headers_done = 0;
            pkt_buf.clear();
        }
    }

    if let Some(start) = cur_start.take() {
        if cur_headers_done < 3 {
            return Err(AudioError::Decode(
                "Ogg stream reached EOF before 3 Vorbis headers completed".to_string(),
            ));
        }
        slices.push(&bytes[start..off]);
    }
    if slices.is_empty() {
        return Err(AudioError::Decode(
            "OGG stream missing complete Vorbis headers".to_string(),
        ));
    }
    Ok(slices)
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
    let mut total_expanded_vq = 0usize;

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
            // Exact Xiph Vorbis I §3.2.1 (`A3a-O1-6`): ordered codebook starts at
            // `current_length = read_bits(5) + 1` (1..=32) and allows `num == 0` when no
            // symbols have `current_length` before advancing `current_length += 1`.
            let mut current_length = br.read_bits(5).ok_or_else(|| {
                AudioError::Decode("truncated Vorbis ordered start length".to_string())
            })? + 1;
            let mut cur = 0usize;
            while cur < entries {
                if current_length > 32 {
                    return Err(AudioError::Decode(
                        "Vorbis ordered codebook length exceeded 32 bits".to_string(),
                    ));
                }
                let rem = (entries - cur) as u32;
                let bits = ilog_u32(rem);
                let num = br.read_bits(bits).ok_or_else(|| {
                    AudioError::Decode("truncated Vorbis ordered run length".to_string())
                })? as usize;
                if cur + num > entries {
                    return Err(AudioError::Decode(
                        "invalid Vorbis ordered codebook run length".to_string(),
                    ));
                }
                cur += num;
                current_length += 1;
            }
        }

        let lookup_type = br.read_bits(4).ok_or_else(|| {
            AudioError::Decode("truncated Vorbis codebook lookup type".to_string())
        })?;
        match lookup_type {
            0 => {}
            1 | 2 => {
                // `lewton::header::read_codebook` expands VQ tables into `entries * dims` `f32`s
                // regardless of whether lookup_type is 1 (lattice) or 2 (explicit)! Budget the
                // expanded allocation strictly before invoking `lewton`.
                let expanded_vq = entries
                    .checked_mul(dims)
                    .ok_or_else(|| AudioError::Decode("Vorbis VQ entries*dims overflow".to_string()))?;
                total_expanded_vq = total_expanded_vq.saturating_add(expanded_vq);
                if expanded_vq > MAX_VORBIS_EXPANDED_VQ_PER_BOOK
                    || total_expanded_vq > MAX_VORBIS_TOTAL_EXPANDED_VQ
                {
                    return Err(AudioError::Decode(format!(
                        "Vorbis expanded VQ table size {expanded_vq} (total {total_expanded_vq}) exceeds safety limit"
                    )));
                }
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

        // Exact +8 RIFF header length quirk (shipped `Audio/RallyIncident/Eng/snd_chopper.wav`):
        // `riff_payload_len == bytes.len()` decodes cleanly, while genuine truncation still errors.
        let mut plus8_wav = fwav.clone();
        let full_len = plus8_wav.len() as u32;
        plus8_wav[4..8].copy_from_slice(&full_len.to_le_bytes());
        let plus8_clip = decode_wav(&plus8_wav).expect("exact +8 RIFF quirk must decode");
        assert_eq!(plus8_clip.samples, vec![0.0, 0.5]);

        let mut trunc_wav = fwav.clone();
        let bad_len = full_len + 4;
        trunc_wav[4..8].copy_from_slice(&bad_len.to_le_bytes());
        assert!(decode_wav(&trunc_wav).is_err(), "genuine RIFF truncation must still error");

        let chopper_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Audio/RallyIncident/Eng/snd_chopper.wav");
        if chopper_path.is_file() {
            let bytes = std::fs::read(&chopper_path).expect("read snd_chopper.wav");
            let clip = decode_wav(&bytes).expect("shipped Eng/snd_chopper.wav must decode");
            assert_eq!(clip.sample_rate, 11_025);
            assert!(clip.samples.len() > 15_000, "unexpected short chopper clip");
        }

        // Zero-rate clip resampling never panics or OOMs.
        let bad = AudioClip {
            sample_rate: 0,
            samples: vec![0.5; 16],
        };
        assert!(bad.resampled(48_000).samples.is_empty());
    }

    #[test]
    fn stage1d_b3_extract_ogg_info_preamble_matches_shipped_music_corpus() {
        // Synthetic Warthog 132-byte INFO preamble.
        let mut fake = vec![0u8; 140];
        fake[0..4].copy_from_slice(b"INFO");
        fake[4..16].copy_from_slice(b"Burns Attack");
        fake[68..82].copy_from_slice(b"Paul Oakenfold");
        fake[132..136].copy_from_slice(b"OggS");
        let meta = extract_ogg_track_metadata(&fake);
        assert_eq!(meta.song.as_deref(), Some("Burns Attack"));
        assert_eq!(meta.artist.as_deref(), Some("Paul Oakenfold"));

        // Verify all 6 shipped music tracks inside `out/rbr_game/audio.dat`.
        let dat_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/audio.dat");
        if dat_path.is_file() {
            let dat_bytes = std::fs::read(&dat_path).expect("read audio.dat");
            let archive = rbr_formats::dat::DatArchive::parse(&dat_bytes).expect("parse audio.dat");
            let expected: &[(&str, Option<&str>, Option<&str>)] = &[
                ("music/ba.ogg", Some("Burns Attack"), Some("Paul Oakenfold")),
                ("music/creep.ogg", Some("CreepShow"), Some("Plump DJs")),
                ("music/cy.ogg", Some("Cruel Youth"), Some("Pepe Deluxe")),
                ("music/go.ogg", Some("Go"), Some("Andy Hunter")),
                ("music/gt.ogg", Some("Gramophone Technician"), Some("Simon Withenshaw (Jez Remix)")),
                ("music/sp.ogg", None, None),
            ];
            for &(entry_name, exp_song, exp_artist) in expected {
                let entry = archive
                    .find_by_path_suffix(entry_name)
                    .unwrap_or_else(|| panic!("missing {entry_name} in audio.dat"));
                let raw = archive.entry_bytes(&dat_bytes, entry).expect("entry bytes");
                let parsed = extract_ogg_track_metadata(raw);
                assert_eq!(parsed.song.as_deref(), exp_song, "{entry_name} song");
                assert_eq!(parsed.artist.as_deref(), exp_artist, "{entry_name} artist");
            }
        }
    }

    #[test]
    fn full_game_outer_r1_a3a_6_vorbis_ordered_codebook_validation() {
        // Minimal synthetic Vorbis setup packet (type 5 + "vorbis") with 1 ordered codebook (`A3a-O1-6`).
        let build_setup_pkt = |start_len_minus_1: u8, num_zero_count: bool| -> Vec<u8> {
            let mut bits: Vec<u8> = Vec::new();
            let push_bits = |b: &mut Vec<u8>, val: u32, n: usize| {
                for i in 0..n {
                    b.push(((val >> i) & 1) as u8);
                }
            };
            // Packet header: type=5, "vorbis"
            push_bits(&mut bits, 5, 8);
            for &ch in b"vorbis" {
                push_bits(&mut bits, u32::from(ch), 8);
            }
            // vorbis_codebook_count - 1 = 0 (1 codebook)
            push_bits(&mut bits, 0, 8);
            // sync pattern 0x564342 (24 bits)
            push_bits(&mut bits, 0x564342, 24);
            // dimensions = 1 (16 bits), entries = 2 (24 bits)
            push_bits(&mut bits, 1, 16);
            push_bits(&mut bits, 2, 24);
            // ordered = 1 (1 bit)
            push_bits(&mut bits, 1, 1);
            // current_length = read(5) + 1
            push_bits(&mut bits, u32::from(start_len_minus_1 & 0x1f), 5);
            // entries = 2: first ilog(2 - 0) = 2 bits
            if num_zero_count {
                // num = 0 (valid per Vorbis I §3.2.1; advances current_length += 1)
                push_bits(&mut bits, 0, 2);
                // second run: ilog(2 - 0) = 2 bits -> num = 2 (fills all 2 entries)
                push_bits(&mut bits, 2, 2);
            } else {
                // fill all 2 entries immediately
                push_bits(&mut bits, 2, 2);
            }
            // lookup_type = 0 (4 bits)
            push_bits(&mut bits, 0, 4);
            let mut out = vec![0u8; bits.len().div_ceil(8)];
            for (i, &bit) in bits.iter().enumerate() {
                if bit != 0 {
                    out[i / 8] |= 1u8 << (i % 8);
                }
            }
            out
        };

        // 1. `num == 0` at `current_length = 1 -> 2` is valid per Vorbis I §3.2.1.
        let valid_zero_run = build_setup_pkt(0, true);
        assert!(
            validate_vorbis_setup_packet(&valid_zero_run, 2).is_ok(),
            "ordered codebook with num==0 at valid length must pass"
        );

        // 2. `start_len_minus_1 = 31` (`current_length = 32`) + `num == 0` increments `current_length` to 33 > 32 -> rejected!
        let overflow_len = build_setup_pkt(31, true);
        assert!(
            validate_vorbis_setup_packet(&overflow_len, 2).is_err(),
            "ordered codebook exceeding current_length > 32 must be rejected"
        );
    }
}
