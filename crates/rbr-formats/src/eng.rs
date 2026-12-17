//! Stock RBR `.eng` (`ENGI`/`PART`/`WAVE`) multi-RPM engine audio loop parser.
//!
//! Independently derived from the 8 `.eng` files inside `out/rbr_game/audio.dat`
//! (`subaru.eng`, `subaru2.eng`, `mitsu.eng`, `fiat.eng`, `Saxo.eng`, `bubbla.eng`,
//! `vaux.eng`, `test.eng`):
//! - Header: `"ENGI"`, `version: u32` (`0x100` or `0x101`), `band_count: u32`, `[u32; band_count]` layers per band
//! - Repeated `PART` blocks: `"PART"`, `part_ver: u32`, `rpm: u32`, `load: u32` (`0` off-load, `100` on-load), `tag: u32`
//! - Followed by `"WAVE"`, `wave_ver: u32`, `sample_rate: u32`, `sample_count: u32`,
//!   `sample_count` little-endian `i16` mono PCM samples, and `grain_count: u32` + `grain_count * 8` byte granular cycle markers
//!   (with an optional secondary interior/exterior PCM track in `bubbla.eng`/`fiat.eng` before the next `PART`).

use crate::reader::Reader;
use crate::{FormatError, Result};

const ENGI_MAGIC: &[u8; 4] = b"ENGI";
const PART_MAGIC: &[u8; 4] = b"PART";
const WAVE_MAGIC: &[u8; 4] = b"WAVE";

/// One `WAVE` PCM waveform block + optional 16.16 fixed-point firing-cycle marker table.
#[derive(Debug, Clone)]
pub struct EngWaveTrack {
    pub version: u32,
    pub sample_rate: u32,
    /// Mono 16-bit PCM waveform normalized to `[-1.0, 1.0]`.
    pub samples: Vec<f32>,
    /// Pitch-cycle granular marker whole sample offsets (`u32` part of 16.16 fixed-point cycles).
    pub grain_offsets: Vec<u32>,
    /// Exact 16.16 fixed-point firing-cycle start positions in samples (`whole + frac / 65536.0`).
    pub grain_cycles: Vec<f64>,
}

/// One RPM × load PCM engine loop inside a `.eng` file.
#[derive(Debug, Clone)]
pub struct EngPart {
    pub rpm: f32,
    /// Engine load layer (`0` = off-throttle / coast, `100` = full throttle).
    pub load: u32,
    pub sample_rate: u32,
    /// Mono 16-bit PCM waveform normalized to `[-1.0, 1.0]`.
    pub samples: Vec<f32>,
    /// Pitch-cycle granular marker whole sample offsets (`u32` part of 16.16 fixed-point cycles).
    pub grain_offsets: Vec<u32>,
    /// Exact 16.16 fixed-point firing-cycle start positions in samples (`whole + frac / 65536.0`).
    pub grain_cycles: Vec<f64>,
    /// Optional secondary `WAVE` block preserved structurally on dual-WAVE legacy `.eng` assets
    /// (`Saxo.eng`, `bubbla.eng`, `fiat.eng`, `vaux.eng`). Note: retail `CEnginePart::Load`
    /// (`rbr_sse_non4gb:0x004bc0b0`) reads only the primary `CWave` (`0x004dd6b0`) and applies
    /// `InsideCutFrequency = 750.0` from `cars.ini` for interior cabin muffling.
    pub secondary_wave: Option<EngWaveTrack>,
}

/// Complete parsed `.eng` multi-RPM engine audio bank (`rbr_sse_non4gb:0x004bc370`).
#[derive(Debug, Clone)]
pub struct EngSound {
    pub version: u32,
    pub parts: Vec<EngPart>,
    /// Optional trailing `(a, b)` float curve present in `version != 0x100` (`0x101`) `.eng`
    /// files (`rbr_sse_non4gb:0x004bc4a1..0x004bc4fb`, `[this+0x105c]`, `[this+0x1050]`, `[this+0x1054]`;
    /// e.g. 3 entries in shipped `Saxo.eng`).
    pub trailing_curve_a: Vec<f32>,
    pub trailing_curve_b: Vec<f32>,
}

impl EngSound {
    /// Parses a stock RBR `.eng` (`ENGI`/`PART`/`WAVE`) bank matching `rbr_sse_non4gb:0x004bc370`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004bc370
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<4>()?;
        if &magic != ENGI_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "ENGI",
                actual: format!("{magic:02x?}"),
            });
        }
        let version = r.read_u32()?;
        let band_count = r.read_u32()? as usize;
        if band_count == 0 || band_count > 64 {
            return Err(FormatError::InvalidData {
                context: "eng",
                detail: format!("implausible RPM band count {band_count}"),
            });
        }
        let mut total_parts = 0usize;
        for _ in 0..band_count {
            total_parts = total_parts.saturating_add(r.read_u32()? as usize);
        }
        let max_possible_parts = r.remaining() / 36;
        if total_parts > 4096 || total_parts > max_possible_parts {
            return Err(FormatError::InvalidData {
                context: "eng",
                detail: format!(
                    "implausible total PART count {total_parts} for {} remaining bytes",
                    r.remaining()
                ),
            });
        }

        let mut parts = Vec::with_capacity(total_parts);
        for _ in 0..total_parts {
            if r.remaining() < 36 {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: 36,
                    available: r.remaining(),
                });
            }

            let pm = r.read_array::<4>()?;
            if &pm != PART_MAGIC {
                return Err(FormatError::InvalidMagic {
                    expected: "PART",
                    actual: format!("{pm:02x?}"),
                });
            }
            let _part_ver = r.read_u32()?;
            let rpm = r.read_u32()? as f32;
            let load = r.read_u32()?;
            let _tag = r.read_u32()?;

            let primary = parse_wave_block(&mut r)?;

            // Structurally parse an optional secondary `WAVE` block directly following the primary
            // grain table (`Saxo.eng`, `bubbla.eng`, `fiat.eng`, `vaux.eng`) without byte-scanning.
            let secondary_wave =
                if r.remaining() >= 20 && data.get(r.pos()..r.pos() + 4) == Some(WAVE_MAGIC.as_slice())
                {
                    Some(parse_wave_block(&mut r)?)
                } else {
                    None
                };

            parts.push(EngPart {
                rpm,
                load,
                sample_rate: primary.sample_rate,
                samples: primary.samples,
                grain_offsets: primary.grain_offsets,
                grain_cycles: primary.grain_cycles,
                secondary_wave,
            });
        }

        if parts.is_empty() {
            return Err(FormatError::InvalidData {
                context: "eng",
                detail: "no PART/WAVE blocks decoded".to_string(),
            });
        }

        // Retail `CEngine::Load` (`0x004bc4a1..0x004bc4fb`, `A1-O7-3`): for `version != 0x100`,
        // reject truncated 1..=3 trailing bytes with `UnexpectedEof` (while allowing absent 0-byte
        // trailer for synthetic fixtures).
        let mut trailing_curve_a = Vec::new();
        let mut trailing_curve_b = Vec::new();
        if version != 0x100 && r.remaining() > 0 {
            let count = r.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "eng.trailing_curve",
                    detail: format!("implausible trailing curve count {count}"),
                });
            }
            let need = count * 8;
            if need > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: need,
                    available: r.remaining(),
                });
            }
            if count > 0 {
                trailing_curve_a.reserve(count);
                trailing_curve_b.reserve(count);
                for _ in 0..count {
                    trailing_curve_a.push(r.read_f32()?);
                }
                for _ in 0..count {
                    trailing_curve_b.push(r.read_f32()?);
                }
            }
        }

        Ok(Self {
            version,
            parts,
            trailing_curve_a,
            trailing_curve_b,
        })
    }
}

fn parse_wave_block(r: &mut Reader<'_>) -> Result<EngWaveTrack> {
    let wm = r.read_array::<4>()?;
    if &wm != WAVE_MAGIC {
        return Err(FormatError::InvalidMagic {
            expected: "WAVE",
            actual: format!("{wm:02x?}"),
        });
    }
    let version = r.read_u32()?;
    let sample_rate = r.read_u32()?;
    let sample_count = r.read_u32()? as usize;
    let pcm_len = sample_count
        .checked_mul(2)
        .ok_or_else(|| FormatError::InvalidData {
            context: "eng.wave",
            detail: format!("overflowing sample count {sample_count}"),
        })?;
    let pcm_bytes = r.read_bytes(pcm_len)?;
    let mut samples = Vec::with_capacity(sample_count);
    for chunk in pcm_bytes.as_chunks::<2>().0 {
        let s = i16::from_le_bytes(*chunk);
        samples.push(f32::from(s) / 32768.0);
    }

    let mut grain_offsets = Vec::new();
    let mut grain_cycles = Vec::new();
    if r.remaining() > 0 {
        let grain_count = r.read_u32()? as usize;
        let grain_bytes = grain_count
            .checked_mul(8)
            .ok_or_else(|| FormatError::InvalidData {
                context: "eng.wave",
                detail: format!("overflowing grain count {grain_count}"),
            })?;
        if grain_count > 65_536 || grain_bytes > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "eng.wave",
                detail: format!(
                    "implausible grain count {grain_count} for {} remaining bytes",
                    r.remaining()
                ),
            });
        }
        grain_offsets.reserve(grain_count);
        grain_cycles.reserve(grain_count);
        for _ in 0..grain_count {
            let whole = r.read_u32()?;
            let frac = r.read_u32()?;
            grain_offsets.push(whole);
            grain_cycles.push(f64::from(whole) + f64::from(frac) / 65536.0);
        }
    }

    Ok(EngWaveTrack {
        version,
        // `CWave::Load` (`rbr_sse_non4gb:0x004dd6b0`) preserves the raw header sample rate;
        // audio consumers clamp/guard before resampling.
        sample_rate,
        samples,
        grain_offsets,
        grain_cycles,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_eng_and_rejects_bad_magic() {
        assert!(matches!(
            EngSound::parse(b"NOPE00000000"),
            Err(FormatError::InvalidMagic { .. })
        ));

        let mut buf = Vec::new();
        buf.extend_from_slice(b"ENGI");
        buf.extend_from_slice(&0x101u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(b"PART");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&2000u32.to_le_bytes());
        buf.extend_from_slice(&100u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&44100u32.to_le_bytes());
        buf.extend_from_slice(&4u32.to_le_bytes());
        for s in [0i16, 16384, -16384, 0] {
            buf.extend_from_slice(&s.to_le_bytes());
        }
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());

        let eng = EngSound::parse(&buf).unwrap();
        assert_eq!(eng.parts.len(), 1);
        assert_eq!(eng.parts[0].rpm, 2000.0);
        assert_eq!(eng.parts[0].samples.len(), 4);
        assert_eq!(eng.parts[0].grain_offsets, vec![2]);
        assert!(eng.parts[0].secondary_wave.is_none());
    }

    #[test]
    fn parses_dual_wave_eng_structurally_even_with_part_magic_in_pcm() {
        // Construct a 2-part `.eng` where part 0 has TWO `WAVE` tracks AND embeds `b"PART"` bytes
        // inside PCM samples, proving structural advancement (no fragile `b"PART"` byte scan!).
        let mut buf = Vec::new();
        buf.extend_from_slice(b"ENGI");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes()); // version
        buf.extend_from_slice(&2u32.to_le_bytes()); // part_count = 2

        // Part 0 (dual-WAVE, primary PCM contains ASCII "PART" bytes!)
        buf.extend_from_slice(b"PART");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&2500u32.to_le_bytes());
        buf.extend_from_slice(&100u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        // Primary WAVE
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&44100u32.to_le_bytes());
        buf.extend_from_slice(&4u32.to_le_bytes());
        buf.extend_from_slice(b"PART"); // 2 i16 samples whose bytes spell "PART"!
        buf.extend_from_slice(&1000i16.to_le_bytes());
        buf.extend_from_slice(&(-1000i16).to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes()); // grain_count = 1
        buf.extend_from_slice(&2u32.to_le_bytes()); // grain[0].whole
        buf.extend_from_slice(&0u32.to_le_bytes()); // grain[0].frac
        // Secondary WAVE (structural dual-track, distinct sample_rate & samples!)
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&22050u32.to_le_bytes());
        buf.extend_from_slice(&3u32.to_le_bytes());
        for s in [5000i16, -5000, 2500] {
            buf.extend_from_slice(&s.to_le_bytes());
        }
        buf.extend_from_slice(&0u32.to_le_bytes()); // gcnt = 0 (like shipped Saxo/fiat/vaux/bubbla)

        // Part 1 (single-WAVE)
        buf.extend_from_slice(b"PART");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&5000u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&44100u32.to_le_bytes());
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&1234i16.to_le_bytes());
        buf.extend_from_slice(&(-1234i16).to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes()); // gcnt = 0

        let eng = EngSound::parse(&buf).expect("structural dual-WAVE .eng parses cleanly");
        assert_eq!(eng.parts.len(), 2);
        assert_eq!(eng.parts[0].rpm, 2500.0);
        assert_eq!(eng.parts[0].samples.len(), 4);
        let sec = eng.parts[0]
            .secondary_wave
            .as_ref()
            .expect("secondary WAVE preserved");
        assert_eq!(sec.sample_rate, 22050);
        assert_eq!(sec.samples.len(), 3);
        assert!((sec.samples[0] - 5000.0 / 32768.0).abs() < 1e-4);
        assert!((sec.samples[1] + 5000.0 / 32768.0).abs() < 1e-4);
        assert!((sec.samples[2] - 2500.0 / 32768.0).abs() < 1e-4);
        assert!(sec.grain_offsets.is_empty());
        assert_eq!(eng.parts[1].rpm, 5000.0);
        assert!(eng.parts[1].secondary_wave.is_none());
    }

    #[test]
    fn stage1b2_l8_eng_preserves_raw_sample_rate() {
        let mut buf = Vec::new();
        buf.extend_from_slice(b"ENGI");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(b"PART");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&2000u32.to_le_bytes());
        buf.extend_from_slice(&100u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&4000u32.to_le_bytes()); // raw sample_rate < 8000
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&[0u8; 4]);
        buf.extend_from_slice(&0u32.to_le_bytes());

        let eng = EngSound::parse(&buf).unwrap();
        assert_eq!(
            eng.parts[0].sample_rate, 4000,
            "0x004dd6b0 preserves raw WAVE header sample_rate without clamping"
        );
        assert!(eng.trailing_curve_a.is_empty());
        assert!(eng.trailing_curve_b.is_empty());

        // Corpus check against shipped `Saxo.eng` inside `audio.dat` (`version == 0x101`, `count = 3`).
        let audio_dat = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/audio.dat");
        if audio_dat.is_file() {
            let raw = std::fs::read(&audio_dat).expect("read audio.dat");
            let dat = crate::dat::DatArchive::parse(&raw).expect("parse audio.dat");
            let entry = dat.find_file("Saxo.eng").expect("Saxo.eng in audio.dat");
            let saxo_bytes = dat.entry_bytes(&raw, entry).expect("Saxo.eng bytes");
            let saxo = EngSound::parse(saxo_bytes).expect("parse Saxo.eng");
            assert_eq!(saxo.version, 0x101);
            assert_eq!(saxo.trailing_curve_a.len(), 3);
            assert_eq!(saxo.trailing_curve_b.len(), 3);
            assert!((saxo.trailing_curve_a[0] - 3.277).abs() < 0.01);
            assert!((saxo.trailing_curve_b[2] - 1.0).abs() < 0.01);
        }
    }

    #[test]
    fn a1_o3_5_truncated_multipart_eng_returns_unexpected_eof() {
        // Declare total_parts = 2 in an 88-byte buffer where Part 0 consumes 48 bytes and leaves
        // 24 truncated bytes (< 36) crafted to look like a trailing curve header.
        let mut buf = Vec::new();
        buf.extend_from_slice(b"ENGI");
        buf.extend_from_slice(&0x101u32.to_le_bytes()); // version != 0x100
        buf.extend_from_slice(&1u32.to_le_bytes()); // band_count = 1
        buf.extend_from_slice(&2u32.to_le_bytes()); // total_parts = 2
        // Part 0 (48 bytes total: 20 PART hdr + 20 WAVE hdr + 4 sample bytes + 4 grain count = 0)
        buf.extend_from_slice(b"PART");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&2000u32.to_le_bytes());
        buf.extend_from_slice(&100u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(b"WAVE");
        buf.extend_from_slice(&0x100u32.to_le_bytes());
        buf.extend_from_slice(&22050u32.to_le_bytes());
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&[0u8; 4]);
        buf.extend_from_slice(&0u32.to_le_bytes());
        // 28 truncated trailing bytes starting with count = 2 (total 88 B: `(88-16)/36 == 2`,
        // passing the header bound and hitting the `< 36` loop guard on Part 1).
        buf.extend_from_slice(&2u32.to_le_bytes());
        buf.extend_from_slice(&[0u8; 24]);
        assert_eq!(buf.len(), 88);
        assert!(
            matches!(EngSound::parse(&buf), Err(FormatError::UnexpectedEof { .. })),
            "A1-O3-5: truncated second PART must return UnexpectedEof, not Ok"
        );
    }

    #[test]
    fn a1_o6_8_malformed_or_truncated_trailing_curve_returns_err() {
        let base_single_part = || {
            let mut b = Vec::new();
            b.extend_from_slice(b"ENGI");
            b.extend_from_slice(&0x101u32.to_le_bytes()); // version != 0x100
            b.extend_from_slice(&1u32.to_le_bytes()); // band_count = 1
            b.extend_from_slice(&1u32.to_le_bytes()); // total_parts = 1
            b.extend_from_slice(b"PART");
            b.extend_from_slice(&0x100u32.to_le_bytes());
            b.extend_from_slice(&2000u32.to_le_bytes());
            b.extend_from_slice(&100u32.to_le_bytes());
            b.extend_from_slice(&0u32.to_le_bytes());
            b.extend_from_slice(b"WAVE");
            b.extend_from_slice(&0x100u32.to_le_bytes());
            b.extend_from_slice(&22050u32.to_le_bytes());
            b.extend_from_slice(&2u32.to_le_bytes());
            b.extend_from_slice(&[0u8; 4]);
            b.extend_from_slice(&0u32.to_le_bytes());
            b
        };
        let mut trunc = base_single_part();
        trunc.extend_from_slice(&3u32.to_le_bytes()); // needs 24 B, only 8 B present
        trunc.extend_from_slice(&[0u8; 8]);
        assert!(matches!(
            EngSound::parse(&trunc),
            Err(FormatError::UnexpectedEof { needed: 24, available: 8, .. })
        ));

        let mut cap = base_single_part();
        cap.extend_from_slice(&5000u32.to_le_bytes());
        assert!(matches!(
            EngSound::parse(&cap),
            Err(FormatError::InvalidData { context: "eng.trailing_curve", .. })
        ));
    }
}
