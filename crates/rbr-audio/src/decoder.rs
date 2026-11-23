//! Pure-Rust WAV (`RIFF`/`WAVE` PCM 8/16/24/32-bit & IEEE float) and Ogg Vorbis (`.ogg`) decoders.

use std::fs;
use std::io::Cursor;
use std::path::Path;

use lewton::inside_ogg::OggStreamReader;

use crate::{AudioError, Result};

/// Decoded mono `f32` audio buffer normalized to `[-1.0, 1.0]`.
#[derive(Debug, Clone)]
pub struct AudioClip {
    pub sample_rate: u32,
    pub samples: Vec<f32>,
}

impl AudioClip {
    /// Linearly resamples this clip to `target_rate` Hz (returns clone if rates already match).
    #[must_use]
    pub fn resampled(&self, target_rate: u32) -> Self {
        if self.sample_rate == target_rate || self.samples.is_empty() || target_rate == 0 {
            return self.clone();
        }
        let ratio = f64::from(self.sample_rate) / f64::from(target_rate);
        let out_len = ((self.samples.len() as f64) / ratio).ceil().max(1.0) as usize;
        let mut out = Vec::with_capacity(out_len);
        let max_idx = self.samples.len() - 1;
        for i in 0..out_len {
            let pos = (i as f64) * ratio;
            let idx = (pos.floor() as usize).min(max_idx);
            let next = (idx + 1).min(max_idx);
            let frac = (pos - idx as f64) as f32;
            let s = self.samples[idx] * (1.0 - frac) + self.samples[next] * frac;
            out.push(s);
        }
        Self {
            sample_rate: target_rate,
            samples: out,
        }
    }

    /// Generates a short harmonic chime clip (for split / finish confirmation cues).
    #[must_use]
    pub fn synth_chime(sample_rate: u32, freqs_hz: &[f32], duration_s: f32) -> Self {
        let len = ((sample_rate as f32) * duration_s).max(1.0) as usize;
        let mut samples = Vec::with_capacity(len);
        let n_freqs = freqs_hz.len().max(1) as f32;
        for i in 0..len {
            let t = i as f32 / sample_rate as f32;
            let attack = (t / 0.008).min(1.0);
            let decay = (-t * 6.5).exp();
            let env = attack * decay;
            let mut sum = 0.0f32;
            for &f in freqs_hz {
                sum += (std::f32::consts::TAU * f * t).sin();
            }
            samples.push((sum / n_freqs) * env * 0.45);
        }
        Self {
            sample_rate,
            samples,
        }
    }
}

/// Loads and decodes a `.wav` or `.ogg` file from disk.
pub fn load_audio_file(path: &Path) -> Result<AudioClip> {
    let bytes = fs::read(path)?;
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "ogg" => decode_ogg(&bytes),
        "wav" => decode_wav(&bytes),
        _ => {
            if bytes.starts_with(b"OggS") {
                decode_ogg(&bytes)
            } else {
                decode_wav(&bytes)
            }
        }
    }
}

/// Decodes a standard RIFF/WAVE file (PCM 8/16/24/32-bit or IEEE 32-bit float) into mono `f32`.
pub fn decode_wav(bytes: &[u8]) -> Result<AudioClip> {
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(AudioError::Decode("invalid RIFF/WAVE header".to_string()));
    }

    let mut fmt_tag = 0u16;
    let mut channels = 0u16;
    let mut sample_rate = 0u32;
    let mut bits_per_sample = 0u16;
    let mut data_slice: Option<&[u8]> = None;

    let mut off = 12usize;
    while off + 8 <= bytes.len() {
        let id = &bytes[off..off + 4];
        let size = u32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap()) as usize;
        off += 8;
        let end = off.saturating_add(size).min(bytes.len());
        let payload = &bytes[off..end];

        if id == b"fmt " && payload.len() >= 16 {
            fmt_tag = u16::from_le_bytes(payload[0..2].try_into().unwrap());
            channels = u16::from_le_bytes(payload[2..4].try_into().unwrap());
            sample_rate = u32::from_le_bytes(payload[4..8].try_into().unwrap());
            bits_per_sample = u16::from_le_bytes(payload[14..16].try_into().unwrap());
            if fmt_tag == 0xFFFE && payload.len() >= 40 {
                // WAVE_FORMAT_EXTENSIBLE sub-format tag in first 2 bytes of GUID.
                fmt_tag = u16::from_le_bytes(payload[24..26].try_into().unwrap());
            }
        } else if id == b"data" {
            data_slice = Some(payload);
        }

        off = end + (size & 1);
    }

    let data = data_slice.ok_or_else(|| AudioError::Decode("WAV missing data chunk".to_string()))?;
    if channels == 0 || sample_rate == 0 {
        return Err(AudioError::Decode("WAV missing fmt chunk".to_string()));
    }
    let ch = usize::from(channels);
    let bytes_per_sample = usize::from(bits_per_sample) / 8;
    if bytes_per_sample == 0 {
        return Err(AudioError::Decode(format!(
            "unsupported WAV bit depth {bits_per_sample}"
        )));
    }
    let frame_bytes = ch * bytes_per_sample;
    let frame_count = data.len() / frame_bytes;
    let mut samples = Vec::with_capacity(frame_count);

    for f in 0..frame_count {
        let mut sum = 0.0f32;
        for c in 0..ch {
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
                (3, 32) => f32::from_le_bytes(data[p..p + 4].try_into().unwrap()).clamp(-1.0, 1.0),
                _ => {
                    return Err(AudioError::Decode(format!(
                        "unsupported WAV fmt_tag={fmt_tag} bits={bits_per_sample}"
                    )));
                }
            };
            sum += v;
        }
        samples.push(sum / ch as f32);
    }

    Ok(AudioClip {
        sample_rate,
        samples,
    })
}

/// Decodes an Ogg Vorbis (`.ogg`) clip into mono `f32` using pure-Rust `lewton`.
pub fn decode_ogg(bytes: &[u8]) -> Result<AudioClip> {
    let mut reader = OggStreamReader::new(Cursor::new(bytes))
        .map_err(|e| AudioError::Decode(format!("ogg header: {e}")))?;
    let sample_rate = reader.ident_hdr.audio_sample_rate;
    let channels = usize::from(reader.ident_hdr.audio_channels).max(1);
    let mut samples = Vec::new();

    while let Some(pck) = reader
        .read_dec_packet_itl()
        .map_err(|e| AudioError::Decode(format!("ogg packet: {e}")))?
    {
        for frame in pck.chunks_exact(channels) {
            let mut sum = 0.0f32;
            for &s in frame {
                sum += f32::from(s) / 32768.0;
            }
            samples.push(sum / channels as f32);
        }
    }

    Ok(AudioClip {
        sample_rate,
        samples,
    })
}
