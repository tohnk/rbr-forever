//! FMOD Studio `.bank` (`RIFF`/`FEV ` + `SND `/`FSB5`) container parser and pure-Rust
//! FSB5 PCM16 & Vorbis audio stream decoder.
//!
//! Independently derived from all 57 car `.bank` + `.strings.bank` pairs in `out/rbr_game/AudioFMOD/`
//! and `Plugins/NGP/bin/{x64,arm64,x86}/fmod.dll`:
//! - Outer `RIFF` container with form `"FEV "` containing `FMT ` (`version = 125`), `LIST` (`PROJ`),
//!   and one or more `SND ` chunks.
//! - Inside `SND ` (aligned to 16/32 bytes), an `FSB5` container (`version = 1`, `mode = 15` FMOD
//!   Vorbis or `mode = 2` PCM16) with 60-byte header, packed 64-bit sample headers + optional typed
//!   metadata chunks (channels, frequency, loop points, Vorbis CRC32 setup ID + seek table),
//!   optional name table, and sample data block.
//! - FSB5 Vorbis (`mode = 15`) payloads store a sequence of `u16_le`-length-prefixed raw Vorbis
//!   audio packets (`blocksize_0 = 256`, `blocksize_1 = 2048`), terminated by `0x0000` or EOF.
//! - The 161 FMOD Vorbis codebook setup packets (`\x05vorbis...`) are extracted dynamically at
//!   runtime from the user's `Plugins/NGP/bin/{x64,arm64,x86}/fmod.dll` PE image (located directly
//!   preceding the `"FMOD Vorbis Codec"` marker and verified 100% by IEEE 802.3 CRC32).

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use lewton::audio::{PreviousWindowRight, read_audio_packet};
use lewton::header::{read_header_comment, read_header_ident, read_header_setup};

use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

const RIFF_MAGIC: &[u8; 4] = b"RIFF";
const FEV_FORM: &[u8; 4] = b"FEV ";
const FSB5_MAGIC: &[u8; 4] = b"FSB5";
const FMOD_VORBIS_MARKER: &[u8] = b"FMOD Vorbis Codec";
const VORBIS_SETUP_MAGIC: &[u8; 7] = b"\x05vorbis";

/// Standard FSB5 frequency lookup table indexed by the 4-bit frequency code (`bits 1..5`,
/// `fmod.dll` x64 `.rdata:0x180149ae0`: `[4000, 8000, 11000, 12000, 16000, 22050, 24000, 32000]`
/// followed by `44100, 48000, 96000`).
const FSB5_FREQUENCIES: [u32; 16] = [
    4_000, 8_000, 11_000, 12_000, 16_000, 22_050, 24_000, 32_000, 44_100, 48_000, 96_000, 0, 0, 0,
    0, 0,
];

/// FSB5 audio codec mode (`header.mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fsb5Mode {
    Pcm8,
    Pcm16,
    Pcm24,
    Pcm32,
    PcmFloat,
    GcAdpcm,
    ImaAdpcm,
    Vorbis,
    Other(u32),
}

impl Fsb5Mode {
    #[must_use]
    pub const fn from_u32(v: u32) -> Self {
        match v {
            1 => Self::Pcm8,
            2 => Self::Pcm16,
            3 => Self::Pcm24,
            4 => Self::Pcm32,
            5 => Self::PcmFloat,
            6 => Self::GcAdpcm,
            7 => Self::ImaAdpcm,
            15 => Self::Vorbis,
            other => Self::Other(other),
        }
    }
}

/// One sample descriptor inside an `FSB5` sub-container.
#[derive(Debug, Clone, PartialEq)]
pub struct Fsb5Sample {
    pub index: usize,
    pub name: String,
    pub sample_rate: u32,
    pub channels: u32,
    pub sample_count: u32,
    pub loop_points: Option<(u32, u32)>,
    /// Vorbis codebook setup CRC32 (present in FSB5 `mode == 15` Vorbis chunk type `11`).
    pub vorbis_crc32: Option<u32>,
    /// Optional peak volume float (`fmod.dll!0x180016811`, chunk type `13`, clamped `>= 0.0`).
    pub peak_volume: Option<f32>,
    /// Byte range `[data_start..data_end)` within the `.bank` file.
    pub data_start: usize,
    pub data_end: usize,
}

/// Parsed `FSB5` sound bank payload inside a `.bank`'s `SND ` chunk.
#[derive(Debug, Clone)]
pub struct Fsb5Section {
    pub file_offset: usize,
    pub version: u32,
    pub mode: Fsb5Mode,
    pub samples: Vec<Fsb5Sample>,
}

/// Decoded mono (and optional native stereo) `f32` PCM buffer from one `FSB5` sample (`[-1.0, 1.0]`).
#[derive(Debug, Clone)]
pub struct DecodedFsb5Sample {
    pub name: String,
    pub sample_rate: u32,
    pub source_channels: u32,
    pub loop_points: Option<(u32, u32)>,
    pub samples: Vec<f32>,
    /// Native stereo `[left, right]` frames preserved when `source_channels >= 2`.
    pub stereo_samples: Option<Vec<[f32; 2]>>,
}

/// Runtime table mapping FSB5 Vorbis setup CRC32 values to exact `\x05vorbis` setup header packets,
/// extracted directly from the user's shipped `fmod.dll` PE image (`x64`, `arm64`, or `x86`).
#[derive(Debug, Clone, Default)]
pub struct FmodVorbisCodebookTable {
    headers: HashMap<u32, Vec<u8>>,
}

impl FmodVorbisCodebookTable {
    /// Loads the Vorbis setup header table from `game_root/Plugins/NGP/bin/{x64,arm64,x86}/fmod.dll`.
    ///
    /// Provenance: `fmod.dll` `.rdata` Vorbis setup table preceding `"FMOD Vorbis Codec"` (`161/161` CRC32-verified entries).
    pub fn load_from_game_root(game_root: &Path) -> Result<Self> {
        const CANDIDATES: &[&str] = &[
            "Plugins/NGP/bin/x64/fmod.dll",
            "Plugins/NGP/bin/arm64/fmod.dll",
            "Plugins/NGP/bin/x86/fmod.dll",
            "fmod.dll",
        ];
        for rel in CANDIDATES {
            if let Some(p) = crate::vfs::resolve_path_ci(game_root, rel)
                && p.is_file()
            {
                let bytes = fs::read(&p)?;
                let tbl = Self::parse_from_fmod_dll(&bytes)?;
                if !tbl.headers.is_empty() {
                    return Ok(tbl);
                }
            }
        }
        Err(FormatError::NotFound(
            "Plugins/NGP/bin/{x64,arm64,x86}/fmod.dll".to_string(),
        ))
    }

    /// Parses the CRC32-indexed FMOD Vorbis setup codebook table directly from a PE32 or PE32+
    /// `fmod.dll` binary image.
    ///
    /// Each table entry precedes the `"FMOD Vorbis Codec"` string in `.rdata`:
    /// - PE32+ (64-bit, stride 32): `(ptr_a: u64, full_len: u32, crc32: u32, ptr_b: u64, patch_off: u32, patch_len: u32)`
    /// - PE32 (32-bit, stride 24): `(ptr_a: u32, full_len: u32, crc32: u32, ptr_b: u32, patch_off: u32, patch_len: u32)`
    ///
    /// When `ptr_b == 0`, the setup packet is `ptr_a[0..full_len]`.
    /// When `ptr_b != 0`, the setup packet is `ptr_b[0..full_len]` with `ptr_a[0..patch_len]`
    /// patched at byte offset `patch_off`. Every reconstructed packet is verified against `crc32`.
    pub fn parse_from_fmod_dll(pe_bytes: &[u8]) -> Result<Self> {
        let pe = PeImage::parse(pe_bytes)?;
        let marker_off = pe_bytes
            .windows(FMOD_VORBIS_MARKER.len())
            .position(|w| w == FMOD_VORBIS_MARKER)
            .ok_or_else(|| FormatError::InvalidData {
                context: "fmod.dll",
                detail: "missing 'FMOD Vorbis Codec' marker".to_string(),
            })?;

        let stride = if pe.is_64bit { 32usize } else { 24usize };
        let mut headers = HashMap::new();

        // Alignment padding between table end and marker string can be 0..16 bytes; probe small offsets.
        let mut table_end = None;
        for back in (0..=16usize).step_by(4) {
            if marker_off >= back + stride
                && decode_vorbis_table_entry(pe_bytes, &pe, marker_off - back - stride).is_some()
            {
                table_end = Some(marker_off - back);
                break;
            }
        }
        let Some(mut cursor) = table_end else {
            return Err(FormatError::InvalidData {
                context: "fmod.dll",
                detail: "could not locate CRC32-verified Vorbis codebook entries before marker"
                    .to_string(),
            });
        };

        while cursor >= stride {
            let entry_off = cursor - stride;
            let Some((crc, pkt)) = decode_vorbis_table_entry(pe_bytes, &pe, entry_off) else {
                break;
            };
            headers.insert(crc, pkt);
            cursor = entry_off;
        }

        if headers.is_empty() {
            return Err(FormatError::InvalidData {
                context: "fmod.dll",
                detail: "extracted zero Vorbis codebook headers".to_string(),
            });
        }

        Ok(Self { headers })
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.headers.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.headers.is_empty()
    }

    #[must_use]
    pub fn get(&self, crc32: u32) -> Option<&[u8]> {
        self.headers.get(&crc32).map(Vec::as_slice)
    }
}

/// Top-level parsed FMOD Studio `.bank` or `.strings.bank` file.
#[derive(Debug, Clone)]
pub struct FmodBank {
    pub format_version: u32,
    /// All embedded `FSB5` sound sections inside `SND ` chunks (some FMOD banks hold multiple `SND ` blocks).
    pub fsb5_sections: Vec<Fsb5Section>,
}

impl FmodBank {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<4>()?;
        if &magic != RIFF_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "RIFF",
                actual: format!("{magic:02x?}"),
            });
        }
        let riff_size = r.read_u32()? as usize;
        let riff_end = 8usize
            .checked_add(riff_size)
            .ok_or_else(|| FormatError::InvalidData {
                context: "RIFF",
                detail: format!("overflowing RIFF size {riff_size}"),
            })?;
        if riff_end < 12 || riff_end > data.len() {
            return Err(FormatError::InvalidData {
                context: "RIFF",
                detail: format!("RIFF extent {riff_end} out of bounds (file len {})", data.len()),
            });
        }
        let riff_slice = &data[..riff_end];
        let mut r = Reader::new(riff_slice);
        r.seek(8)?;
        let form = r.read_array::<4>()?;
        if &form != FEV_FORM {
            return Err(FormatError::InvalidMagic {
                expected: "FEV ",
                actual: format!("{form:02x?}"),
            });
        }

        let mut format_version = 0u32;
        let mut fsb5_sections = Vec::new();

        while r.remaining() >= 8 {
            let chunk_id = r.read_array::<4>()?;
            let chunk_size = r.read_u32()? as usize;
            let body_start = r.pos();
            if chunk_size > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: body_start,
                    needed: chunk_size,
                    available: r.remaining(),
                });
            }
            match &chunk_id {
                b"FMT " if chunk_size >= 4 => {
                    format_version = r.read_u32()?;
                }
                b"SND " => {
                    let slice = &riff_slice[body_start..body_start + chunk_size];
                    let mut search_off = 0usize;
                    while let Some(rel) = slice[search_off..]
                        .windows(4)
                        .position(|w| w == FSB5_MAGIC)
                    {
                        let fsb_rel = search_off + rel;
                        let fsb_abs = body_start + fsb_rel;
                        let sec = parse_fsb5(&slice[fsb_rel..], fsb_abs)?;
                        let next_abs = sec
                            .samples
                            .last()
                            .map_or(fsb_abs + 60, |s| s.data_end)
                            .max(fsb_abs + 60);
                        fsb5_sections.push(sec);
                        search_off = next_abs.saturating_sub(body_start);
                        if search_off >= slice.len() {
                            break;
                        }
                    }
                }
                _ => {}
            }
            let padded = chunk_size.saturating_add(chunk_size & 1);
            let next = body_start.saturating_add(padded).min(riff_slice.len());
            r.seek(next)?;
        }

        Ok(Self {
            format_version,
            fsb5_sections,
        })
    }

    #[must_use]
    pub fn sample_count(&self) -> usize {
        self.fsb5_sections.iter().map(|f| f.samples.len()).sum()
    }

    /// Decodes one `FSB5` sample (`Fsb5Mode::Vorbis` or `Fsb5Mode::Pcm16`) into mono `f32` PCM.
    pub fn decode_sample(
        &self,
        bank_bytes: &[u8],
        snd_index: usize,
        sample_index: usize,
        codebooks: &FmodVorbisCodebookTable,
    ) -> Result<DecodedFsb5Sample> {
        let sec = self
            .fsb5_sections
            .get(snd_index)
            .ok_or_else(|| FormatError::InvalidData {
                context: "FSB5",
                detail: format!("SND section index {snd_index} out of bounds"),
            })?;
        let smp = sec
            .samples
            .get(sample_index)
            .ok_or_else(|| FormatError::InvalidData {
                context: "FSB5",
                detail: format!(
                    "sample index {sample_index} out of bounds in SND#{snd_index} (len={})",
                    sec.samples.len()
                ),
            })?;
        if smp.data_end > bank_bytes.len() || smp.data_start > smp.data_end {
            return Err(FormatError::InvalidData {
                context: "FSB5",
                detail: format!(
                    "sample {} data range {}..{} out of bounds (bank len {})",
                    smp.name,
                    smp.data_start,
                    smp.data_end,
                    bank_bytes.len()
                ),
            });
        }
        let payload = &bank_bytes[smp.data_start..smp.data_end];
        let (samples, stereo_samples) = match sec.mode {
            Fsb5Mode::Pcm16 => decode_fsb5_pcm16(payload, smp.channels, smp.sample_count),
            Fsb5Mode::Vorbis => decode_fsb5_vorbis(payload, smp, codebooks)?,
            other => {
                return Err(FormatError::InvalidData {
                    context: "FSB5",
                    detail: format!("unsupported FSB5 codec mode {other:?}"),
                });
            }
        };

        Ok(DecodedFsb5Sample {
            name: smp.name.clone(),
            sample_rate: smp.sample_rate,
            source_channels: smp.channels,
            loop_points: smp.loop_points,
            samples,
            stereo_samples,
        })
    }
}

fn decode_fsb5_pcm16(
    payload: &[u8],
    channels: u32,
    expected_frames: u32,
) -> (Vec<f32>, Option<Vec<[f32; 2]>>) {
    let ch = (channels as usize).max(1);
    let frame_bytes = ch * 2;
    let avail_frames = payload.len() / frame_bytes;
    let frames = if expected_frames > 0 {
        (expected_frames as usize).min(avail_frames)
    } else {
        avail_frames
    };
    let mut out = Vec::with_capacity(frames);
    let mut stereo = (ch >= 2).then(|| Vec::with_capacity(frames));
    let inv_ch = 1.0f32 / (ch as f32 * 32768.0);
    let inv_16 = 1.0f32 / 32768.0;
    for f in 0..frames {
        let mut sum = 0.0f32;
        let mut ch0 = 0.0f32;
        let mut ch1 = 0.0f32;
        for c in 0..ch {
            let off = f * frame_bytes + c * 2;
            let s = f32::from(i16::from_le_bytes([payload[off], payload[off + 1]]));
            if c == 0 {
                ch0 = s * inv_16;
            } else if c == 1 {
                ch1 = s * inv_16;
            }
            sum += s;
        }
        out.push(sum * inv_ch);
        if let Some(st) = &mut stereo {
            st.push([ch0, ch1]);
        }
    }
    (out, stereo)
}

type DecodedPcmBuffers = (Vec<f32>, Option<Vec<[f32; 2]>>);

fn decode_fsb5_vorbis(
    payload: &[u8],
    smp: &Fsb5Sample,
    codebooks: &FmodVorbisCodebookTable,
) -> Result<DecodedPcmBuffers> {
    let crc = smp.vorbis_crc32.ok_or_else(|| FormatError::InvalidData {
        context: "FSB5 Vorbis",
        detail: format!("sample '{}' missing Vorbis setup CRC32 chunk", smp.name),
    })?;
    let setup_pkt = codebooks.get(crc).ok_or_else(|| FormatError::InvalidData {
        context: "FSB5 Vorbis",
        detail: format!(
            "Vorbis setup CRC32 {crc:#010x} for sample '{}' not found in fmod.dll table",
            smp.name
        ),
    })?;

    // Reconstruct standard Vorbis Identification (type 1) & Comment (type 3) packets.
    // FMOD FSB5 Vorbis uses blocksize_0 = 256 (2^8) and blocksize_1 = 2048 (2^11).
    // `A1-O5-4`: Reject out-of-range Vorbis `audio_channels` (1-byte `1..=255`) rather than
    // truncating `u32 as u8` (e.g. `256 -> 0 -> 1`).
    let vorbis_channels = u8::try_from(smp.channels)
        .ok()
        .filter(|&c| c >= 1)
        .ok_or_else(|| FormatError::InvalidData {
            context: "FSB5 Vorbis",
            detail: format!(
                "invalid Vorbis channel count {} for sample '{}' (expected 1..=255)",
                smp.channels, smp.name
            ),
        })?;
    let ident_pkt = build_vorbis_ident_packet(vorbis_channels, smp.sample_rate, 8, 11);
    let comment_pkt = build_vorbis_comment_packet();

    let ident = read_header_ident(&ident_pkt).map_err(|e| FormatError::InvalidData {
        context: "FSB5 Vorbis ident",
        detail: format!("{e}"),
    })?;
    let _comment = read_header_comment(&comment_pkt).map_err(|e| FormatError::InvalidData {
        context: "FSB5 Vorbis comment",
        detail: format!("{e}"),
    })?;
    let setup = read_header_setup(
        setup_pkt,
        ident.audio_channels,
        (ident.blocksize_0, ident.blocksize_1),
    )
    .map_err(|e| FormatError::InvalidData {
        context: "FSB5 Vorbis setup",
        detail: format!("crc={crc:#010x}: {e}"),
    })?;

    const MAX_DECODED_VORBIS_SAMPLES: usize = 16_777_216;
    let ch = usize::from(ident.audio_channels).max(1);
    let inv_ch = 1.0f32 / (ch as f32 * 32768.0);
    let inv_16 = 1.0f32 / 32768.0;
    let mut pwr = PreviousWindowRight::new();
    let cap = (smp.sample_count as usize).min(65_536);
    let mut out = Vec::with_capacity(cap);
    let mut stereo = (ch >= 2).then(|| Vec::with_capacity(cap));

    let mut pos = 0usize;
    while pos + 2 <= payload.len() {
        let pkt_len = u16::from_le_bytes([payload[pos], payload[pos + 1]]) as usize;
        pos += 2;
        if pkt_len == 0 || pos + pkt_len > payload.len() {
            break;
        }
        let pkt = &payload[pos..pos + pkt_len];
        pos += pkt_len;

        let decoded = read_audio_packet(&ident, &setup, pkt, &mut pwr).map_err(|e| {
            FormatError::InvalidData {
                context: "FSB5 Vorbis packet",
                detail: format!("sample '{}' at byte {pos}: {e}", smp.name),
            }
        })?;
        let n_frames = decoded.first().map_or(0, Vec::len);
        if out.len().saturating_add(n_frames) > MAX_DECODED_VORBIS_SAMPLES {
            return Err(FormatError::InvalidData {
                context: "FSB5 Vorbis",
                detail: format!(
                    "decoded PCM length for sample '{}' exceeds budget ({MAX_DECODED_VORBIS_SAMPLES} samples)",
                    smp.name
                ),
            });
        }
        for f in 0..n_frames {
            let mut sum = 0.0f32;
            for channel_buf in &decoded {
                sum += f32::from(channel_buf[f]);
            }
            out.push(sum * inv_ch);
            if let Some(st) = &mut stereo {
                let (l, r) = match decoded.len() {
                    2 => (
                        f32::from(decoded[0][f]) * inv_16,
                        f32::from(decoded[1][f]) * inv_16,
                    ),
                    // 4-channel quad `(FL, FR, RL, RR)` (e.g. `Impreza_GC8_555.bank`): fold
                    // front+rear pairs cleanly to stereo without losing rear surround energy.
                    4 => (
                        0.5 * (f32::from(decoded[0][f]) + f32::from(decoded[2][f])) * inv_16,
                        0.5 * (f32::from(decoded[1][f]) + f32::from(decoded[3][f])) * inv_16,
                    ),
                    // 6-channel Vorbis 5.1 order `(FL, FC, FR, RL, RR, LFE)`.
                    6 => {
                        let fl = f32::from(decoded[0][f]);
                        let fc = f32::from(decoded[1][f]) * 0.707_106_77;
                        let fr = f32::from(decoded[2][f]);
                        let rl = f32::from(decoded[3][f]) * 0.707_106_77;
                        let rr = f32::from(decoded[4][f]) * 0.707_106_77;
                        (
                            (fl + fc + rl) * 0.5 * inv_16,
                            (fr + fc + rr) * 0.5 * inv_16,
                        )
                    }
                    n => {
                        let (mut sl, mut sr_acc, mut cl, mut cr) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
                        for (ci, cbuf) in decoded.iter().enumerate().take(n) {
                            if ci % 2 == 0 {
                                sl += f32::from(cbuf[f]);
                                cl += 1.0;
                            } else {
                                sr_acc += f32::from(cbuf[f]);
                                cr += 1.0;
                            }
                        }
                        (
                            (sl / cl.max(1.0)) * inv_16,
                            (sr_acc / cr.max(1.0)) * inv_16,
                        )
                    }
                };
                st.push([l, r]);
            }
        }
    }

    // Trim encoder priming/trailing padding if `sample_count` was declared and smaller than decoded PCM.
    if smp.sample_count > 0 && out.len() > smp.sample_count as usize {
        out.truncate(smp.sample_count as usize);
        if let Some(st) = &mut stereo {
            st.truncate(smp.sample_count as usize);
        }
    }

    Ok((out, stereo))
}

fn build_vorbis_ident_packet(
    channels: u8,
    sample_rate: u32,
    blocksize_0_exp: u8,
    blocksize_1_exp: u8,
) -> [u8; 30] {
    let mut pkt = [0u8; 30];
    pkt[0] = 1;
    pkt[1..7].copy_from_slice(b"vorbis");
    // vorbis_version = 0 (bytes 7..11)
    pkt[11] = channels.max(1);
    pkt[12..16].copy_from_slice(&sample_rate.to_le_bytes());
    // bitrate_maximum / nominal / minimum = 0 (bytes 16..28)
    pkt[28] = (blocksize_0_exp & 0x0F) | ((blocksize_1_exp & 0x0F) << 4);
    pkt[29] = 1; // framing flag
    pkt
}

fn build_vorbis_comment_packet() -> [u8; 16] {
    let mut pkt = [0u8; 16];
    pkt[0] = 3;
    pkt[1..7].copy_from_slice(b"vorbis");
    // vendor_length = 0 (bytes 7..11), user_comment_list_length = 0 (bytes 11..15)
    pkt[15] = 1; // framing flag
    pkt
}

/// Minimal PE32 / PE32+ section map for resolving virtual addresses in user-supplied `fmod.dll`.
struct PeImage {
    is_64bit: bool,
    image_base: u64,
    sections: Vec<(u32, u32, u32, u32)>, // (vaddr, vsize, raddr, rsize)
}

impl PeImage {
    fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < 0x40 || &bytes[0..2] != b"MZ" {
            return Err(FormatError::InvalidMagic {
                expected: "MZ",
                actual: format!("{:02x?}", &bytes[..bytes.len().min(4)]),
            });
        }
        let pe_off = u32::from_le_bytes(bytes[0x3C..0x40].try_into().unwrap()) as usize;
        let Some(opt_off) = pe_off.checked_add(24) else {
            return Err(FormatError::InvalidMagic {
                expected: "PE\\0\\0",
                actual: "overflowing PE header offset".to_string(),
            });
        };
        if opt_off > bytes.len() || &bytes[pe_off..pe_off + 4] != b"PE\0\0" {
            return Err(FormatError::InvalidMagic {
                expected: "PE\\0\\0",
                actual: "invalid PE header".to_string(),
            });
        }
        let num_sections =
            usize::from(u16::from_le_bytes(bytes[pe_off + 6..pe_off + 8].try_into().unwrap()));
        let opt_size = usize::from(u16::from_le_bytes(
            bytes[pe_off + 20..pe_off + 22].try_into().unwrap(),
        ));
        if opt_off.checked_add(opt_size).is_none_or(|end| end > bytes.len()) || opt_size < 32 {
            return Err(FormatError::UnexpectedEof {
                offset: opt_off,
                needed: opt_size,
                available: bytes.len().saturating_sub(opt_off),
            });
        }
        let magic = u16::from_le_bytes(bytes[opt_off..opt_off + 2].try_into().unwrap());
        let (is_64bit, image_base) = match magic {
            0x020B => {
                let ib = u64::from_le_bytes(bytes[opt_off + 24..opt_off + 32].try_into().unwrap());
                (true, ib)
            }
            0x010B => {
                let ib = u32::from_le_bytes(bytes[opt_off + 28..opt_off + 32].try_into().unwrap());
                (false, u64::from(ib))
            }
            other => {
                return Err(FormatError::InvalidData {
                    context: "PE",
                    detail: format!("unknown optional header magic {other:#06x}"),
                });
            }
        };

        let sec_off = opt_off + opt_size;
        let max_sections = bytes.len().saturating_sub(sec_off) / 40;
        let actual_sections = num_sections.min(max_sections);
        let mut sections = Vec::with_capacity(actual_sections);
        for i in 0..actual_sections {
            let o = sec_off + i * 40;
            let vsize = u32::from_le_bytes(bytes[o + 8..o + 12].try_into().unwrap());
            let vaddr = u32::from_le_bytes(bytes[o + 12..o + 16].try_into().unwrap());
            let rsize = u32::from_le_bytes(bytes[o + 16..o + 20].try_into().unwrap());
            let raddr = u32::from_le_bytes(bytes[o + 20..o + 24].try_into().unwrap());
            sections.push((vaddr, vsize, raddr, rsize));
        }

        Ok(Self {
            is_64bit,
            image_base,
            sections,
        })
    }

    fn va_to_raw(&self, va: u64) -> Option<usize> {
        let rva = va.checked_sub(self.image_base)?;
        let rva32 = u32::try_from(rva).ok()?;
        for &(vaddr, vsize, raddr, rsize) in &self.sections {
            let span = vsize.max(rsize);
            if rva32 >= vaddr && rva32 < vaddr.saturating_add(span) {
                let delta = rva32 - vaddr;
                if delta >= rsize {
                    return None;
                }
                let raw = raddr.checked_add(delta)?;
                return usize::try_from(raw).ok();
            }
        }
        None
    }
}

fn decode_vorbis_table_entry(pe_bytes: &[u8], pe: &PeImage, off: usize) -> Option<(u32, Vec<u8>)> {
    let (ptr_a, full_len, crc32, ptr_b, patch_off, patch_len) = if pe.is_64bit {
        if off + 32 > pe_bytes.len() {
            return None;
        }
        (
            u64::from_le_bytes(pe_bytes[off..off + 8].try_into().ok()?),
            u32::from_le_bytes(pe_bytes[off + 8..off + 12].try_into().ok()?) as usize,
            u32::from_le_bytes(pe_bytes[off + 12..off + 16].try_into().ok()?),
            u64::from_le_bytes(pe_bytes[off + 16..off + 24].try_into().ok()?),
            u32::from_le_bytes(pe_bytes[off + 24..off + 28].try_into().ok()?) as usize,
            u32::from_le_bytes(pe_bytes[off + 28..off + 32].try_into().ok()?) as usize,
        )
    } else {
        if off + 24 > pe_bytes.len() {
            return None;
        }
        (
            u64::from(u32::from_le_bytes(pe_bytes[off..off + 4].try_into().ok()?)),
            u32::from_le_bytes(pe_bytes[off + 4..off + 8].try_into().ok()?) as usize,
            u32::from_le_bytes(pe_bytes[off + 8..off + 12].try_into().ok()?),
            u64::from(u32::from_le_bytes(
                pe_bytes[off + 12..off + 16].try_into().ok()?,
            )),
            u32::from_le_bytes(pe_bytes[off + 16..off + 20].try_into().ok()?) as usize,
            u32::from_le_bytes(pe_bytes[off + 20..off + 24].try_into().ok()?) as usize,
        )
    };

    if !(64..=32_768).contains(&full_len) {
        return None;
    }

    let pkt = if ptr_b == 0 {
        let ra = pe.va_to_raw(ptr_a)?;
        let end = ra.checked_add(full_len)?;
        if end > pe_bytes.len() {
            return None;
        }
        pe_bytes[ra..end].to_vec()
    } else {
        let rb = pe.va_to_raw(ptr_b)?;
        let ra = pe.va_to_raw(ptr_a)?;
        let end_b = rb.checked_add(full_len)?;
        let end_a = ra.checked_add(patch_len)?;
        let patch_end = patch_off.checked_add(patch_len)?;
        if end_b > pe_bytes.len() || end_a > pe_bytes.len() || patch_end > full_len {
            return None;
        }
        let mut buf = pe_bytes[rb..end_b].to_vec();
        buf[patch_off..patch_end].copy_from_slice(&pe_bytes[ra..end_a]);
        buf
    };

    if pkt.len() < 7 || &pkt[..7] != VORBIS_SETUP_MAGIC {
        return None;
    }
    if ieee_crc32(&pkt) != crc32 {
        return None;
    }
    Some((crc32, pkt))
}

/// Standard IEEE 802.3 CRC32 (matches `zlib.crc32` and FMOD's FSB5 Vorbis setup IDs).
#[must_use]
pub fn ieee_crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn parse_fsb5(snd_tail: &[u8], abs_base: usize) -> Result<Fsb5Section> {
    let mut r = Reader::new(snd_tail);
    let magic = r.read_array::<4>()?;
    if &magic != FSB5_MAGIC {
        return Err(FormatError::InvalidMagic {
            expected: "FSB5",
            actual: format!("{magic:02x?}"),
        });
    }
    let version = r.read_u32()?;
    let num_samples = r.read_u32()? as usize;
    let shdr_size = r.read_u32()? as usize;
    let name_size = r.read_u32()? as usize;
    let data_size = r.read_u32()? as usize;
    let mode_raw = r.read_u32()?;
    let mode = Fsb5Mode::from_u32(mode_raw);

    // FSB5 v1 header is 60 bytes; v0 header is 64 bytes.
    let header_len: usize = if version == 0 { 64 } else { 60 };
    let shdr_start = header_len;
    let name_start = shdr_start
        .checked_add(shdr_size)
        .ok_or_else(|| FormatError::InvalidData {
            context: "FSB5",
            detail: format!("overflowing shdr_size {shdr_size}"),
        })?;
    let data_base = name_start
        .checked_add(name_size)
        .ok_or_else(|| FormatError::InvalidData {
            context: "FSB5",
            detail: format!("overflowing name_size {name_size}"),
        })?;
    let data_end_rel = data_base
        .checked_add(data_size)
        .ok_or_else(|| FormatError::InvalidData {
            context: "FSB5",
            detail: format!("overflowing data_size {data_size}"),
        })?;
    if data_end_rel > snd_tail.len() {
        return Err(FormatError::UnexpectedEof {
            offset: abs_base.saturating_add(data_base),
            needed: data_size,
            available: snd_tail.len().saturating_sub(data_base),
        });
    }
    if num_samples > shdr_size / 8 {
        return Err(FormatError::InvalidData {
            context: "FSB5",
            detail: format!(
                "num_samples {num_samples} exceeds sample-header section capacity ({} bytes)",
                shdr_size
            ),
        });
    }

    // Parse sample headers fenced strictly inside `[shdr_start..name_start]`.
    let mut sr = Reader::new(&snd_tail[shdr_start..name_start]);
    let mut raw_samples = Vec::with_capacity(num_samples);
    for idx in 0..num_samples {
        let word = sr.read_u64()?;
        let has_chunks = (word & 1) != 0;
        let freq_idx = ((word >> 1) & 0xF) as usize;
        let mut sample_rate = FSB5_FREQUENCIES[freq_idx];
        // `fmod.dll!0x1800166ff..0x180016724`: 2-bit channel index via LUT `[1, 2, 6, 8]` at
        // `0x180149ad0`, followed by 27-bit data offset scaled by 32 (`<< 5`).
        const FSB5_CHANNELS: [u32; 4] = [1, 2, 6, 8];
        let mut channels = FSB5_CHANNELS[((word >> 5) & 0x3) as usize];
        let rel_data_off = (((word >> 7) & 0x07FF_FFFF) as usize) << 5;
        let mut sample_count = ((word >> 34) & 0x3FFF_FFFF) as u32;

        let mut loop_points = None;
        let mut vorbis_crc32 = None;
        let mut peak_volume = None;

        if has_chunks {
            loop {
                let ch = sr.read_u32()?;
                let more = (ch & 1) != 0;
                let csize = ((ch >> 1) & 0x00FF_FFFF) as usize;
                let ctype = (ch >> 25) & 0x7F;
                let cstart = sr.pos();
                let cend = cstart
                    .checked_add(csize)
                    .ok_or_else(|| FormatError::InvalidData {
                        context: "FSB5",
                        detail: format!("overflowing metadata chunk size {csize}"),
                    })?;
                if cend > shdr_size {
                    return Err(FormatError::UnexpectedEof {
                        offset: abs_base.saturating_add(shdr_start + cstart),
                        needed: csize,
                        available: shdr_size.saturating_sub(cstart),
                    });
                }
                match ctype {
                    0 if csize >= 4 => {
                        // `fmod.dll!0x18001679c`: FSB5 sample-count u32 override.
                        sample_count = sr.read_u32()?;
                    }
                    1 if csize >= 1 => {
                        channels = u32::from(sr.read_u8()?);
                    }
                    2 if csize >= 4 => {
                        sample_rate = sr.read_u32()?;
                    }
                    3 if csize >= 8 => {
                        let l0 = sr.read_u32()?;
                        let l1 = sr.read_u32()?;
                        loop_points = Some((l0, l1));
                    }
                    11 if csize >= 4 => {
                        vorbis_crc32 = Some(sr.read_u32()?);
                    }
                    13 if csize >= 4 => {
                        // `fmod.dll!0x180016811`: FSB5 peak volume float (`maxss 0.0f`).
                        let pv = sr.read_f32()?;
                        if pv.is_finite() {
                            peak_volume = Some(pv.max(0.0));
                        }
                    }
                    14 if csize >= 4 => {
                        // `fmod.dll!0x1800167ab..0x1800167c4`: FSB5 extended channel-count override
                        // (e.g. 28 4-channel Vorbis interior samples in `Impreza_GC8_555.bank`).
                        let ch_override = sr.read_u32()?;
                        if ch_override > 0 {
                            channels = ch_override;
                        }
                    }
                    _ => {}
                }
                sr.seek(cend)?;
                if !more {
                    break;
                }
            }
        }

        raw_samples.push((
            idx,
            sample_rate,
            channels,
            sample_count,
            loop_points,
            vorbis_crc32,
            peak_volume,
            rel_data_off,
        ));
    }

    // Read optional FSB5 name table (`[u32; num_samples]` offsets relative to `name_start`),
    // caching decoded offsets and bounding total materialized string bytes.
    const MAX_FSB5_NAME_BYTES: usize = 8 * 1024 * 1024;
    let mut names = vec![String::new(); num_samples];
    if name_size >= num_samples.saturating_mul(4) {
        let name_slice = &snd_tail[name_start..data_base];
        let mut nr = Reader::new(name_slice);
        let mut decoded_cache: HashMap<usize, String> = HashMap::new();
        let mut total_name_bytes = 0usize;
        for slot in &mut names {
            let rel = nr.read_u32()? as usize;
            if rel < name_slice.len() {
                let s = if let Some(cached) = decoded_cache.get(&rel) {
                    cached.clone()
                } else {
                    let tail = &name_slice[rel..];
                    let end = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
                    let dec = decode_latin1(&tail[..end]);
                    decoded_cache.insert(rel, dec.clone());
                    dec
                };
                total_name_bytes = total_name_bytes.saturating_add(s.len());
                if total_name_bytes > MAX_FSB5_NAME_BYTES {
                    return Err(FormatError::InvalidData {
                        context: "FSB5",
                        detail: "materialized FSB5 sample names exceed budget".to_string(),
                    });
                }
                *slot = s;
            }
        }
    }

    let abs_data_base = abs_base.saturating_add(data_base);
    let abs_data_limit = abs_data_base.saturating_add(data_size);
    let mut samples = Vec::with_capacity(num_samples);
    for i in 0..num_samples {
        let (idx, sample_rate, channels, sample_count, loop_points, vorbis_crc32, peak_volume, rel_off) =
            raw_samples[i];
        let next_rel = if i + 1 < num_samples {
            raw_samples[i + 1].7
        } else {
            data_size
        };
        let data_start = abs_data_base.saturating_add(rel_off).min(abs_data_limit);
        let data_end = abs_data_base
            .saturating_add(next_rel)
            .max(data_start)
            .min(abs_data_limit);
        samples.push(Fsb5Sample {
            index: idx,
            name: std::mem::take(&mut names[i]),
            sample_rate,
            channels,
            sample_count,
            loop_points,
            vorbis_crc32,
            peak_volume,
            data_start,
            data_end,
        });
    }

    Ok(Fsb5Section {
        file_offset: abs_base,
        version,
        mode,
        samples,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_riff_bank() {
        assert!(matches!(
            FmodBank::parse(b"NOT_A_BANK_FILE!"),
            Err(FormatError::InvalidMagic { .. })
        ));
    }

    #[test]
    fn ieee_crc32_matches_standard_check_vector() {
        assert_eq!(ieee_crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn pe_va_to_raw_rejects_overflow_and_virtual_bss_tail() {
        let pe = PeImage {
            is_64bit: false,
            image_base: 0x1000_0000,
            sections: vec![
                // Overflowing raddr + delta in u32
                (0x1000, 0x2000, 0xFFFF_FF00, 0x2000),
                // Virtual size > raw size (BSS tail has no file backing)
                (0x4000, 0x2000, 0x0400, 0x0100),
            ],
        };
        assert_eq!(pe.va_to_raw(0x1000_1200), None);
        assert_eq!(pe.va_to_raw(0x1000_4080), Some(0x0480));
        assert_eq!(pe.va_to_raw(0x1000_4100), None);
    }

    #[test]
    fn stage1b2_l9_fsb5_freq_index3_and_chunk0_sample_count_override() {
        // Construct minimal RIFF/FEV /SND /FSB5 bank with freq_idx = 3 (`12_000 Hz` per fmod.dll 0x180149ae0)
        // and metadata chunk type 0 overriding sample_count to 4242.
        let mut fsb = Vec::new();
        fsb.extend_from_slice(b"FSB5");
        fsb.extend_from_slice(&1u32.to_le_bytes()); // version
        fsb.extend_from_slice(&1u32.to_le_bytes()); // num_samples
        fsb.extend_from_slice(&24u32.to_le_bytes()); // shdr_size: 8B packed + 8B chunk0 + 8B chunk13
        fsb.extend_from_slice(&0u32.to_le_bytes()); // name_size
        fsb.extend_from_slice(&4u32.to_le_bytes()); // data_size
        fsb.extend_from_slice(&2u32.to_le_bytes()); // mode = PCM16
        fsb.extend_from_slice(&[0u8; 32]); // zero/flags/hash/guid (total 60B header)
        // Packed sample header: bit0=1 (has_chunks), bits1..5=3 (freq_idx=3 -> 12000), sample_count=100
        let packed: u64 = 1u64 | (3u64 << 1) | (100u64 << 34);
        fsb.extend_from_slice(&packed.to_le_bytes());
        // Chunk type 0 (`sample_count` override): more=1, csize=4, ctype=0
        let ch0: u32 = 1u32 | (4u32 << 1);
        fsb.extend_from_slice(&ch0.to_le_bytes());
        fsb.extend_from_slice(&4242u32.to_le_bytes());
        // Chunk type 13 (`peak_volume` float): more=0, csize=4, ctype=13
        let ch13: u32 = (4u32 << 1) | (13u32 << 25);
        fsb.extend_from_slice(&ch13.to_le_bytes());
        fsb.extend_from_slice(&0.75f32.to_le_bytes());
        fsb.extend_from_slice(&[0u8; 4]); // data

        let mut bank = Vec::new();
        let snd_size = fsb.len() as u32;
        let riff_size = 4 + 8 + snd_size;
        bank.extend_from_slice(b"RIFF");
        bank.extend_from_slice(&riff_size.to_le_bytes());
        bank.extend_from_slice(b"FEV ");
        bank.extend_from_slice(b"SND ");
        bank.extend_from_slice(&snd_size.to_le_bytes());
        bank.extend_from_slice(&fsb);

        let parsed = FmodBank::parse(&bank).expect("parse synthetic FSB5 bank");
        let s = &parsed.fsb5_sections[0].samples[0];
        assert_eq!(s.sample_rate, 12_000, "FSB5_FREQUENCIES[3] must be 12_000 per fmod.dll:0x180149ae0");
        assert_eq!(s.sample_count, 4242, "chunk type 0 must override sample_count per fmod.dll:0x18001679c");
        assert_eq!(s.peak_volume, Some(0.75), "chunk type 13 must parse peak_volume float per fmod.dll:0x180016811");

        // `A1-O5-4`: FSB5 Vorbis sample with `channels >= 256` must return `Err(InvalidData)`,
        // never wrap `256u32 as u8 == 0 -> 1`.
        let mut cb_table = FmodVorbisCodebookTable {
            headers: std::collections::HashMap::new(),
        };
        cb_table.headers.insert(0x1234_5678, vec![5u8, b'v', b'o', b'r', b'b', b'i', b's']);
        let bad_smp = Fsb5Sample {
            index: 0,
            name: "bad_ch256".to_string(),
            sample_count: 64,
            sample_rate: 48_000,
            channels: 256,
            loop_points: None,
            vorbis_crc32: Some(0x1234_5678),
            peak_volume: None,
            data_start: 0,
            data_end: 4,
        };
        let err = decode_fsb5_vorbis(&[0u8; 4], &bad_smp, &cb_table);
        assert!(
            matches!(err, Err(FormatError::InvalidData { context: "FSB5 Vorbis", .. })),
            "A1-O5-4: channels=256 must fail with InvalidData, got {err:?}"
        );
    }
}
