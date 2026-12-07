//! Career driver profiles (`SavedGames/pf*.rbr` & native `.pro` profiles) and persisted
//! user control keybindings (`RBR!0x004533f0`, `0x0049e230`, `0x0055d220`, `0x0059a950`).

use std::borrow::Cow;
use std::fs;
use std::path::{Path, PathBuf};

use crate::ini::IniDoc;
use crate::{FormatError, Result};

/// Exact 500-byte `CFileEncryptor` key table extracted from `RichardBurnsRally_SSE.exe`
/// at VA `0x007d12c8` (`CFileEncryptor::Decrypt` `0x0055ccd0`, `Encrypt` `0x0055cc70`).
pub const RBR_FILE_ENCRYPTOR_KEY: [u8; 500] = [
    0xF0, 0xF0, 0x9D, 0x09, 0x0A, 0x66, 0xAD, 0x6A, 0x85, 0x1D, 0xFD, 0x3F, 0x51, 0x23, 0xE7, 0xF3,
    0xB1, 0x0E, 0x78, 0xEC, 0xD1, 0x50, 0x7B, 0x6B, 0x17, 0x3F, 0x61, 0xC5, 0x79, 0x0C, 0x57, 0x32,
    0x1A, 0xF3, 0xB8, 0x6B, 0x68, 0xDE, 0x2A, 0x5F, 0x01, 0xBA, 0x98, 0x3A, 0x99, 0xC0, 0x54, 0x02,
    0x24, 0xF7, 0x9B, 0x09, 0x87, 0x23, 0xC4, 0x6F, 0x0E, 0x6C, 0x44, 0xFA, 0xDB, 0xFB, 0xE8, 0x85,
    0xAB, 0xC2, 0x65, 0x3C, 0x0E, 0xC4, 0x93, 0xF6, 0x6D, 0x0B, 0x8A, 0xD6, 0x11, 0x8D, 0xE3, 0x8F,
    0x71, 0x52, 0x5D, 0x6E, 0xFC, 0xFD, 0x29, 0x82, 0xB0, 0x1D, 0x13, 0x11, 0xAE, 0x5C, 0xD5, 0xA9,
    0x1B, 0xF8, 0xCE, 0xFC, 0x79, 0x9C, 0x5A, 0xD6, 0xCE, 0xFD, 0x0C, 0x64, 0xCA, 0x60, 0x16, 0x12,
    0x31, 0x5B, 0x08, 0x3A, 0xCF, 0x04, 0x3E, 0xEA, 0x23, 0xDC, 0x28, 0xFA, 0x20, 0xA5, 0xC0, 0xB8,
    0x21, 0x73, 0x5E, 0x6C, 0x6A, 0x2B, 0x31, 0xE9, 0x6D, 0xBD, 0x9A, 0x73, 0x11, 0x4C, 0xB1, 0x43,
    0x3A, 0x8E, 0x28, 0xCE, 0xDC, 0x9B, 0xD4, 0x31, 0xCF, 0x77, 0x1D, 0xE4, 0x9F, 0x8A, 0x8B, 0x0A,
    0xB2, 0x4E, 0xC0, 0x8D, 0xDD, 0x74, 0x0B, 0x56, 0xCF, 0xB7, 0xEE, 0xD5, 0x74, 0xA7, 0xB5, 0x1B,
    0xA1, 0xA9, 0x85, 0xCB, 0x45, 0x68, 0xFF, 0x1F, 0x59, 0xFB, 0xCD, 0x42, 0xDA, 0xFF, 0x59, 0x37,
    0x05, 0xE7, 0xDC, 0x9E, 0x12, 0xBD, 0x1B, 0x87, 0xBB, 0x97, 0x02, 0x9A, 0xC2, 0x04, 0x66, 0xD3,
    0xBE, 0xA7, 0x2C, 0x11, 0x66, 0x4E, 0x10, 0xBD, 0xA8, 0xB3, 0x54, 0xC2, 0xC0, 0x39, 0x8D, 0x17,
    0x91, 0xDA, 0xE0, 0x21, 0x86, 0x8A, 0xD3, 0x24, 0x37, 0x4A, 0x10, 0x13, 0x0A, 0x38, 0x45, 0xE2,
    0x26, 0xC6, 0x66, 0xC0, 0xDE, 0x73, 0x9B, 0x53, 0xE2, 0x2D, 0x0A, 0x57, 0x7E, 0xAC, 0xC9, 0xC4,
    0x0C, 0x04, 0x33, 0xD5, 0xFA, 0x9F, 0xE5, 0x15, 0x8A, 0xFD, 0x95, 0xCF, 0x9A, 0x57, 0x16, 0x02,
    0xB2, 0x81, 0xBE, 0x39, 0x8C, 0x3A, 0x72, 0x6A, 0x6F, 0x34, 0x8A, 0x2F, 0x84, 0x0E, 0xEE, 0x96,
    0x6D, 0x80, 0x83, 0xBC, 0x6A, 0x02, 0x45, 0x84, 0x3A, 0x1C, 0x49, 0xA0, 0x01, 0xB7, 0xDA, 0x2C,
    0x76, 0x96, 0xFF, 0x1D, 0x8E, 0x49, 0xA7, 0xCA, 0xF5, 0xD6, 0xB0, 0xBD, 0x7F, 0x51, 0x21, 0x25,
    0xEA, 0xAC, 0xB7, 0x15, 0x16, 0xF6, 0x24, 0xD7, 0x0E, 0x54, 0x27, 0x96, 0x0D, 0xEC, 0xD4, 0x96,
    0xC9, 0x00, 0x33, 0x4D, 0x43, 0x83, 0x8C, 0x7B, 0x59, 0x5E, 0x96, 0xAF, 0x5F, 0xAC, 0xC3, 0x4A,
    0xF9, 0x23, 0xFC, 0x62, 0x7B, 0xFF, 0xF5, 0xB9, 0x0C, 0x91, 0x6A, 0x01, 0xCD, 0xC9, 0x87, 0xBB,
    0x43, 0xFC, 0xA4, 0xE7, 0x49, 0x0D, 0xB5, 0xC7, 0xC3, 0x5A, 0x95, 0xF7, 0x52, 0x91, 0x78, 0x1D,
    0x52, 0xC4, 0xBC, 0x63, 0x5A, 0xE4, 0x6A, 0x11, 0x7B, 0xFF, 0x8D, 0x72, 0x8E, 0x64, 0xB5, 0x53,
    0xB8, 0x07, 0xDD, 0x4E, 0x7F, 0x4D, 0xF4, 0x35, 0x99, 0x96, 0x4A, 0xC6, 0xC6, 0xB7, 0x20, 0xF6,
    0xEB, 0xA9, 0xA1, 0x18, 0xAF, 0xA7, 0x77, 0x07, 0xE2, 0x0B, 0x49, 0xBA, 0xE1, 0x12, 0x60, 0x55,
    0x41, 0xDD, 0xA8, 0x21, 0x03, 0xE5, 0x5B, 0x8F, 0x81, 0x1E, 0x8D, 0x8B, 0x6A, 0x11, 0xE0, 0x6F,
    0xF9, 0x2F, 0x96, 0xC1, 0xBA, 0x8E, 0x4D, 0x06, 0x06, 0x62, 0x9A, 0xE8, 0x92, 0x66, 0xCC, 0xFB,
    0x34, 0x7B, 0x11, 0x42, 0x34, 0xBC, 0x3D, 0xDC, 0x63, 0x3E, 0x7A, 0xF7, 0x2C, 0xD4, 0x19, 0x60,
    0xF5, 0xF3, 0xC5, 0xE1, 0xF9, 0x1D, 0x5F, 0xB4, 0xEF, 0xEF, 0xBA, 0x4E, 0xB1, 0x35, 0x7B, 0xBD,
    0x26, 0x1D, 0x61, 0xD0,
];

/// Fixed size of retail `SavedGames/pf*.rbr` binary profile files (`0x26000 = 155_648` bytes).
pub const BINARY_RBR_PROFILE_SIZE: usize = 0x26000;
/// Supported binary `pf*.rbr` format version (`RBR!0x0049ea80`).
pub const BINARY_RBR_PROFILE_VERSION: u32 = 5;

/// In-place `CFileEncryptor::Decrypt` (`RBR!0x0055ccd0`):
/// `b = (!b ^ key[i % 500]).wrapping_add(0x60)`.
pub fn decrypt_rbr_save_bytes(buf: &mut [u8]) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (!*b ^ RBR_FILE_ENCRYPTOR_KEY[i % RBR_FILE_ENCRYPTOR_KEY.len()]).wrapping_add(0x60);
    }
}

/// In-place `CFileEncryptor::Encrypt` (`RBR!0x0055cc70`), exact inverse of [`decrypt_rbr_save_bytes`].
pub fn encrypt_rbr_save_bytes(buf: &mut [u8]) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = !(b.wrapping_add(0xA0) ^ RBR_FILE_ENCRYPTOR_KEY[i % RBR_FILE_ENCRYPTOR_KEY.len()]);
    }
}

/// Decrypts an encrypted vanilla `.lsp` setup slot when it does not begin with plaintext `"(("`
/// (`RBR!0x0048d975..0x0048d995`), returning the original bytes untouched for plain text `.lsp`.
#[must_use]
pub fn decrypt_lsp_if_encrypted(bytes: &[u8]) -> Cow<'_, [u8]> {
    let trimmed = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let first_non_ws = trimmed
        .iter()
        .position(|&b| !b.is_ascii_whitespace() && b != 0);
    if let Some(pos) = first_non_ws {
        let rest = &trimmed[pos..];
        if rest.starts_with(b"((")
            || rest.starts_with(b"(")
            || rest.starts_with(b";")
            || rest.starts_with(b"//")
            || rest.starts_with(b"/*")
        {
            return Cow::Borrowed(bytes);
        }
    } else {
        return Cow::Borrowed(bytes);
    }
    let mut dec = bytes.to_vec();
    decrypt_rbr_save_bytes(&mut dec);
    // Only accept decrypted buffer if it now looks like valid Lisp text (`((` or `(`).
    let dec_first = dec
        .iter()
        .position(|&b| !b.is_ascii_whitespace() && b != 0);
    if dec_first.is_some_and(|p| dec[p] == b'(') {
        Cow::Owned(dec)
    } else {
        Cow::Borrowed(bytes)
    }
}

/// Retail `Crc32::Run` (`RBR!0x00490c00`) using RBR's bit-reversed table (`RBR!0x00490c40`)
/// stored in the leading `u32` of `pf*.rbr` and `pfresult.rst` saves.
#[must_use]
pub fn rbr_save_checksum(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        let idx = ((u32::from(b) ^ crc) & 0xFF) as u8;
        crc = (crc >> 8) ^ u32::from(idx).reverse_bits();
    }
    !crc
}

/// One driver profile slot decoded from a retail binary `SavedGames/pf*.rbr` file (`RBR!0x0059a4d0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BinaryRbrProfileEntry {
    pub name: String,
    pub school_medals: [u8; RALLY_SCHOOL_LESSON_COUNT],
    pub unlocked_mask: [u8; PROFILE_UNLOCK_SLOT_COUNT],
    pub record_count: u32,
}

/// Parsed binary `SavedGames/pf*.rbr` save file (`RBR!0x0049ea80`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BinaryRbrProfile {
    pub version: u32,
    pub game_mode: u32,
    pub current_index: u32,
    pub entries: Vec<BinaryRbrProfileEntry>,
    pub has_season: bool,
}

impl BinaryRbrProfile {
    /// Decrypts, checksum-verifies, and parses a retail 155,648-byte `pf*.rbr` file.
    pub fn parse(encrypted: &[u8]) -> Result<Self> {
        if encrypted.len() != BINARY_RBR_PROFILE_SIZE {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!(
                    "expected {} bytes, got {}",
                    BINARY_RBR_PROFILE_SIZE,
                    encrypted.len()
                ),
            });
        }
        let mut plain = encrypted.to_vec();
        decrypt_rbr_save_bytes(&mut plain);
        let stored_crc = u32::from_le_bytes(plain[0..4].try_into().unwrap());
        let computed_crc = rbr_save_checksum(&plain[4..]);
        if stored_crc != computed_crc {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!(
                    "checksum mismatch: stored {stored_crc:#010x}, computed {computed_crc:#010x}"
                ),
            });
        }
        let version = u32::from_le_bytes(plain[4..8].try_into().unwrap());
        if version != BINARY_RBR_PROFILE_VERSION {
            return Err(FormatError::UnsupportedVersion {
                format: "pf*.rbr",
                version,
            });
        }
        let game_mode = u32::from_le_bytes(plain[8..12].try_into().unwrap());

        // Locate the `FORP` (`'PROF'`) manager block (offset `420` on vanilla v5 saves, scanned
        // within the first 2 KiB header region for resilience).
        let prof_pos = plain[12..2048]
            .windows(4)
            .position(|w| w == b"FORP")
            .map(|rel| 12 + rel)
            .ok_or_else(|| FormatError::InvalidData {
                context: "pf*.rbr",
                detail: "missing FORP ('PROF') profile block tag".to_string(),
            })?;
        let mut cur = prof_pos + 4;
        let read_u32 = |buf: &[u8], off: &mut usize| -> Result<u32> {
            let end = off.checked_add(4).ok_or(FormatError::UnexpectedEof {
                offset: *off,
                needed: 4,
                available: 0,
            })?;
            if end > buf.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: *off,
                    needed: 4,
                    available: buf.len().saturating_sub(*off),
                });
            }
            let v = u32::from_le_bytes(buf[*off..end].try_into().unwrap());
            *off = end;
            Ok(v)
        };
        let count = read_u32(&plain, &mut cur)? as usize;
        if count > 4 {
            return Err(FormatError::InvalidData {
                context: "pf*.rbr",
                detail: format!("profile count {count} exceeds retail maximum 4"),
            });
        }
        let current_index = read_u32(&plain, &mut cur)?;
        let mut entries = Vec::with_capacity(count);
        for _ in 0..count {
            // `CProfile::Deserialize` (`RBR!0x0059a4d0`, 1016 bytes per entry; writer is `0x0059a380`):
            // 32 B name + 17*4 B school medals + 4 B w468 + 15*4 B counters + 4 B record_count
            // + 37*20 B records + 4 B marker (100) + 100 B unlock flags + 4 B `FORP` end tag.
            if cur + 1016 > plain.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: cur,
                    needed: 1016,
                    available: plain.len().saturating_sub(cur),
                });
            }
            let raw_name = &plain[cur..cur + 32];
            let nul = raw_name.iter().position(|&b| b == 0).unwrap_or(32);
            let name = String::from_utf8_lossy(&raw_name[..nul]).trim().to_string();
            cur += 32;

            let mut school_medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
            for slot in &mut school_medals {
                *slot = read_u32(&plain, &mut cur)?.min(4) as u8;
            }
            let _w468 = read_u32(&plain, &mut cur)?;
            cur += 15 * 4; // 15 u16 counters written as u32 words
            let record_count = read_u32(&plain, &mut cur)?;
            cur += 37 * 20; // 37 records × 5 words
            let marker = read_u32(&plain, &mut cur)?;
            if marker != 100 {
                return Err(FormatError::InvalidData {
                    context: "pf*.rbr",
                    detail: format!("invalid E69Profile marker {marker}, expected 100"),
                });
            }
            let mut unlocked_mask = [0u8; PROFILE_UNLOCK_SLOT_COUNT];
            unlocked_mask.copy_from_slice(&plain[cur..cur + PROFILE_UNLOCK_SLOT_COUNT]);
            cur += PROFILE_UNLOCK_SLOT_COUNT;
            if &plain[cur..cur + 4] != b"FORP" {
                return Err(FormatError::InvalidData {
                    context: "pf*.rbr",
                    detail: format!(
                        "missing trailing FORP end tag at offset {cur:#x} (got {:02x?})",
                        &plain[cur..cur + 4]
                    ),
                });
            }
            cur += 4;
            entries.push(BinaryRbrProfileEntry {
                name,
                school_medals,
                unlocked_mask,
                record_count,
            });
        }
        // Check `PMAC` camera block + season flag (`0` = none, nonzero = season present).
        let has_season = plain[cur..cur.saturating_add(2048).min(plain.len())]
            .windows(4)
            .position(|w| w == b"PMAC")
            .and_then(|rel| {
                let flag_off = cur + rel + 4 + 16;
                plain
                    .get(flag_off..flag_off + 4)
                    .map(|b| u32::from_le_bytes(b.try_into().unwrap()) != 0)
            })
            .unwrap_or(false);

        Ok(Self {
            version,
            game_mode,
            current_index,
            entries,
            has_season,
        })
    }

    /// Returns the currently selected profile entry, falling back to slot 0.
    #[must_use]
    pub fn active_entry(&self) -> Option<&BinaryRbrProfileEntry> {
        self.entries
            .get(self.current_index as usize)
            .or_else(|| self.entries.first())
    }
}

/// Number of Rally School exercises in RBR (`0x11 = 17`; `RBR!0x0059a950` lines 528-534).
pub const RALLY_SCHOOL_LESSON_COUNT: usize = 17;
/// Number of stage/car unlock flags in RBR's profile unlock table (`0x19 * 4 = 100`; `RBR!0x0059a950`).
pub const PROFILE_UNLOCK_SLOT_COUNT: usize = 100;

/// Persistent driver career profile supporting both shipped `SavedGames/pf*.rbr` discovery
/// (`RBR!0x004533f0`, `0x0049e230`) and native `.pro` profile persistence.
#[derive(Debug, Clone, PartialEq)]
pub struct DriverProfile {
    pub name: String,
    /// `true` when profile name matches RBR's famous `"mulligatawny"` all-unlock code
    /// (`RBR!0x0059a950`: sets all 100 unlock bytes to `1` and all 17 school medals to `4`).
    pub mulligatawny_unlocked: bool,
    /// Active RSF `Plugins/PaceNote/sounds/<voice_pack>` relative path (e.g. `"english/male/steve"`).
    pub voice_pack: String,
    /// Active RSF `Plugins/PaceNote/config/pacenotes/<style>.ini` style name (e.g. `"Numeric"`).
    pub pacenote_style: String,
    /// Co-driver callout lead time in seconds (`RBR!0x004783b0` `DAT_01660b74`, `0.5 s` per square; default `4.0 s`).
    pub pacenote_lead_s: f32,
    pub season_points: u32,
    pub stages_completed: u32,
    pub total_distance_km: f32,
    /// Per-lesson Rally School medal levels (`0` None .. `3` Gold, `4` Mulligatawny Platinum).
    pub school_medals: [u8; RALLY_SCHOOL_LESSON_COUNT],
    /// Car & stage unlock flags (`1` = unlocked).
    pub unlocked_mask: [u8; PROFILE_UNLOCK_SLOT_COUNT],
    /// Source file path (`SavedGames/pf*.rbr` or `saves/profiles/*.pro`).
    pub source_path: Option<PathBuf>,
}

impl Default for DriverProfile {
    fn default() -> Self {
        Self::new("DRIVER")
    }
}

impl DriverProfile {
    /// Creates a new career profile, applying RBR's `"mulligatawny"` unlock table automatically
    /// when `name` matches case-insensitively (`RBR!0x0059a950`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let clean_name: String = name
            .into()
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-' || *c == ' ')
            .take(31)
            .collect();
        let final_name = if clean_name.trim().is_empty() {
            "DRIVER".to_string()
        } else {
            clean_name.trim().to_string()
        };
        let is_mull = final_name.eq_ignore_ascii_case("mulligatawny");
        let mut unlocked_mask = [0u8; PROFILE_UNLOCK_SLOT_COUNT];
        let mut school_medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
        if is_mull {
            unlocked_mask.fill(1);
            school_medals.fill(4);
        }
        Self {
            name: final_name,
            mulligatawny_unlocked: is_mull,
            voice_pack: "english/male/steve".to_string(),
            pacenote_style: "Numeric".to_string(),
            pacenote_lead_s: 4.0,
            season_points: 0,
            stages_completed: 0,
            total_distance_km: 0.0,
            school_medals,
            unlocked_mask,
            source_path: None,
        }
    }

    /// Formats RBR's canonical `SavedGames/` filename for a given profile slot kind (`RBR!0x0049e230`).
    ///
    /// Plain alphanumeric/`_` names keep exact retail filenames (`MULLIGATAWNY.pro`); names with
    /// punctuation or spaces (e.g. `"A-B"` vs `"AB"`) append a deterministic `-<crc32>` suffix
    /// using `'-'` (disjoint from plain `[A-Za-z0-9_]` names) so distinct profiles never collide.
    ///
    /// Provenance: rbr_sse_non4gb:0x0049e230
    #[must_use]
    pub fn canonical_rbr_filename(&self, kind: u32) -> String {
        let is_plain = !self.name.is_empty()
            && self
                .name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_');
        let slug = if is_plain {
            self.name.clone()
        } else {
            let base: String = self
                .name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
                .collect();
            let base = if base.is_empty() { "DRIVER" } else { base.as_str() };
            let hash = crate::replay::rbr_crc32(self.name.to_ascii_lowercase().as_bytes());
            format!("{base}-{hash:08x}")
        };
        match kind {
            1 => format!("pf{slug}.rbr"),
            2 => format!("{slug}.rpl"),
            4 => format!("pf{slug}.rst"),
            6 => format!("pf{slug}.acm"),
            _ => format!("{slug}.pro"),
        }
    }

    /// Saves this profile cleanly to a `.pro` INI file (creating parent directories if needed).
    pub fn save_pro(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let medals_csv: String = self
            .school_medals
            .iter()
            .map(u8::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let unlocked_count: usize = self.unlocked_mask.iter().filter(|&&b| b != 0).count();
        let out = format!(
            "[PROFILE]\n\
             Name = {}\n\
             Mulligatawny = {}\n\
             VoicePack = {}\n\
             PacenoteStyle = {}\n\
             PacenoteLeadSec = {:.2}\n\
             SeasonPoints = {}\n\
             StagesCompleted = {}\n\
             TotalDistanceKm = {:.2}\n\
             UnlockedCount = {}\n\
             SchoolMedals = {}\n",
            self.name,
            u8::from(self.mulligatawny_unlocked),
            self.voice_pack,
            self.pacenote_style,
            self.pacenote_lead_s.clamp(0.5, 8.0),
            self.season_points,
            self.stages_completed,
            self.total_distance_km.max(0.0),
            unlocked_count,
            medals_csv,
        );
        fs::write(path, out)
    }

    /// Decodes a retail binary `SavedGames/pf*.rbr` buffer (`RBR!0x0049ea80`, `RF-11`).
    #[must_use]
    pub fn from_rbr_bytes(bytes: &[u8]) -> Option<Self> {
        let parsed = BinaryRbrProfile::parse(bytes).ok()?;
        let entry = parsed.active_entry()?;
        let mut prof = Self::new(entry.name.clone());
        prof.school_medals = entry.school_medals;
        prof.unlocked_mask = entry.unlocked_mask;
        prof.mulligatawny_unlocked = prof.name.eq_ignore_ascii_case("mulligatawny")
            || prof.unlocked_mask.iter().all(|&b| b != 0);
        Some(prof)
    }

    /// Loads and decrypts a retail binary `SavedGames/pf*.rbr` file from disk (`RF-11`).
    #[must_use]
    pub fn load_rbr(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        let mut prof = Self::from_rbr_bytes(&bytes)?;
        prof.source_path = Some(path.to_path_buf());
        Some(prof)
    }

    /// Loads a `.pro` profile saved by [`Self::save_pro`].
    #[must_use]
    pub fn load_pro(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        let ini = match std::str::from_utf8(bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(&bytes))
        {
            Ok(utf8) => IniDoc::parse_str(utf8),
            Err(_) => IniDoc::parse_bytes(&bytes),
        };
        let sec = ini.section("PROFILE")?;
        let name = sec.get_unquoted("Name")?.to_string();
        let mut prof = Self::new(name);
        if let Some(v) = sec.get_unquoted("VoicePack")
            && !v.trim().is_empty()
        {
            prof.voice_pack = v.trim().replace('\\', "/");
        }
        if let Some(v) = sec.get_unquoted("PacenoteStyle")
            && !v.trim().is_empty()
        {
            prof.pacenote_style = v.trim().to_string();
        }
        if let Some(v) = sec.get_f32("PacenoteLeadSec") {
            prof.pacenote_lead_s = v.clamp(0.5, 8.0);
        }
        if let Some(v) = sec.get_u32("SeasonPoints") {
            prof.season_points = v;
        }
        if let Some(v) = sec.get_u32("StagesCompleted") {
            prof.stages_completed = v;
        }
        if let Some(v) = sec.get_f32("TotalDistanceKm") {
            prof.total_distance_km = v.max(0.0);
        }
        if let Some(csv) = sec.get_unquoted("SchoolMedals") {
            for (i, tok) in csv.split(',').enumerate().take(RALLY_SCHOOL_LESSON_COUNT) {
                if let Ok(m) = tok.trim().parse::<u8>() {
                    prof.school_medals[i] = prof.school_medals[i].max(m);
                }
            }
        }
        if sec.get_u32("Mulligatawny").unwrap_or(0) != 0 {
            prof.mulligatawny_unlocked = true;
            prof.unlocked_mask.fill(1);
            for m in &mut prof.school_medals {
                *m = (*m).max(4);
            }
        }
        prof.source_path = Some(path.to_path_buf());
        Some(prof)
    }

    /// Discovers shipped `SavedGames/pf*.rbr` profiles (`RBR!0x004533f0`) and native
    /// `saves_dir/profiles/*.pro` career profiles, deduplicated case-insensitively by name.
    ///
    /// Provenance: rbr_sse_non4gb:0x004533f0, rbr_sse_non4gb:0x0049e230, rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn discover_profiles(game_root: &Path, saves_dir: &Path) -> Vec<Self> {
        let mut out: Vec<Self> = Vec::new();
        let is_canonical_pro = |prof: &Self| -> bool {
            let expected = prof.canonical_rbr_filename(0);
            prof.source_path
                .as_deref()
                .and_then(|p| p.file_name())
                .and_then(|f| f.to_str())
                .is_some_and(|f| f.eq_ignore_ascii_case(&expected))
        };
        let mut push_unique = |prof: Self, prefer_canonical: bool| {
            if let Some(existing) = out
                .iter_mut()
                .find(|p| p.name.eq_ignore_ascii_case(&prof.name))
            {
                if prefer_canonical && is_canonical_pro(&prof) && !is_canonical_pro(existing) {
                    *existing = prof;
                }
            } else {
                out.push(prof);
            }
        };

        // 1. Native persisted `.pro` profiles first (they carry updated stats/voice pack prefs).
        let pro_dir = saves_dir.join("profiles");
        if let Ok(entries) = fs::read_dir(&pro_dir) {
            let mut paths: Vec<PathBuf> = entries
                .flatten()
                .map(|e| e.path())
                .filter(|p| {
                    p.extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("pro"))
                })
                .collect();
            paths.sort();
            for p in paths {
                if let Some(prof) = Self::load_pro(&p) {
                    push_unique(prof, true);
                }
            }
        }

        // 2. Shipped retail `SavedGames/pf*.rbr` & `SavedGames/*.pro` profiles (`RBR!0x004533f0`).
        let sg_dir = game_root.join("SavedGames");
        if let Ok(entries) = fs::read_dir(&sg_dir) {
            let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            paths.sort();
            for p in paths {
                let Some(ext) = p.extension().and_then(|e| e.to_str()) else {
                    continue;
                };
                if ext.eq_ignore_ascii_case("pro") {
                    if let Some(prof) = Self::load_pro(&p) {
                        push_unique(prof, false);
                    }
                    continue;
                }
                if !ext.eq_ignore_ascii_case("rbr") {
                    continue;
                }
                if let Some(prof) = Self::load_rbr(&p) {
                    push_unique(prof, false);
                    continue;
                }
                let Some(stem) = p.file_stem().and_then(|s| s.to_str()) else {
                    continue;
                };
                let raw_name = stem
                    .strip_prefix("pf")
                    .or_else(|| stem.strip_prefix("PF"))
                    .unwrap_or(stem);
                let mut prof = Self::new(raw_name);
                prof.source_path = Some(p);
                push_unique(prof, false);
            }
        }

        if out.is_empty() {
            out.push(Self::new("MULLIGATAWNY"));
        }
        out
    }
}

/// Interactive rebindable driving & mechanical actions (`RBR!0x0055d220`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BindAction {
    Throttle,
    Brake,
    SteerLeft,
    SteerRight,
    Handbrake,
    Clutch,
    ShiftUp,
    ShiftDown,
    IgnitionStarter,
    SpareTyre,
    CallForHelp,
    Wipers,
    Headlights,
    CycleCamera,
}

impl BindAction {
    pub const ALL: [Self; 14] = [
        Self::Throttle,
        Self::Brake,
        Self::SteerLeft,
        Self::SteerRight,
        Self::Handbrake,
        Self::Clutch,
        Self::ShiftUp,
        Self::ShiftDown,
        Self::IgnitionStarter,
        Self::SpareTyre,
        Self::CallForHelp,
        Self::Wipers,
        Self::Headlights,
        Self::CycleCamera,
    ];

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Throttle => "Key: Throttle",
            Self::Brake => "Key: Brake",
            Self::SteerLeft => "Key: Steer Left",
            Self::SteerRight => "Key: Steer Right",
            Self::Handbrake => "Key: Handbrake",
            Self::Clutch => "Key: Clutch Pedal",
            Self::ShiftUp => "Key: Shift Up",
            Self::ShiftDown => "Key: Shift Down",
            Self::IgnitionStarter => "Key: Ignition Starter",
            Self::SpareTyre => "Key: Change Spare Tyre",
            Self::CallForHelp => "Key: Call For Help",
            Self::Wipers => "Key: Windshield Wipers",
            Self::Headlights => "Key: Headlights",
            Self::CycleCamera => "Key: Cycle Camera",
        }
    }

    #[must_use]
    pub const fn ini_key(self) -> &'static str {
        match self {
            Self::Throttle => "Throttle",
            Self::Brake => "Brake",
            Self::SteerLeft => "SteerLeft",
            Self::SteerRight => "SteerRight",
            Self::Handbrake => "Handbrake",
            Self::Clutch => "Clutch",
            Self::ShiftUp => "ShiftUp",
            Self::ShiftDown => "ShiftDown",
            Self::IgnitionStarter => "IgnitionStarter",
            Self::SpareTyre => "SpareTyre",
            Self::CallForHelp => "CallForHelp",
            Self::Wipers => "Wipers",
            Self::Headlights => "Headlights",
            Self::CycleCamera => "CycleCamera",
        }
    }
}

/// Persisted keyboard/controller binding map (`saves/keybindings.ini`, `RBR!0x0055d220`).
///
/// Key identifiers match `winit::keyboard::KeyCode` debug names (e.g. `"KeyW"`, `"Space"`,
/// `"ShiftLeft"`, `"ArrowUp"`) so bindings remain portable across platforms.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlBindings {
    pub throttle: String,
    pub brake: String,
    pub steer_left: String,
    pub steer_right: String,
    pub handbrake: String,
    pub clutch: String,
    pub shift_up: String,
    pub shift_down: String,
    pub ignition_starter: String,
    pub spare_tyre: String,
    pub call_for_help: String,
    pub wipers: String,
    pub headlights: String,
    pub cycle_camera: String,
}

impl Default for ControlBindings {
    fn default() -> Self {
        Self {
            throttle: "KeyW".to_string(),
            brake: "KeyS".to_string(),
            steer_left: "KeyA".to_string(),
            steer_right: "KeyD".to_string(),
            handbrake: "Space".to_string(),
            clutch: "ShiftLeft".to_string(),
            shift_up: "KeyE".to_string(),
            shift_down: "KeyQ".to_string(),
            ignition_starter: "KeyX".to_string(),
            spare_tyre: "KeyP".to_string(),
            call_for_help: "KeyF".to_string(),
            wipers: "KeyV".to_string(),
            headlights: "KeyL".to_string(),
            cycle_camera: "KeyC".to_string(),
        }
    }
}

impl ControlBindings {
    #[must_use]
    pub fn get(&self, action: BindAction) -> &str {
        match action {
            BindAction::Throttle => &self.throttle,
            BindAction::Brake => &self.brake,
            BindAction::SteerLeft => &self.steer_left,
            BindAction::SteerRight => &self.steer_right,
            BindAction::Handbrake => &self.handbrake,
            BindAction::Clutch => &self.clutch,
            BindAction::ShiftUp => &self.shift_up,
            BindAction::ShiftDown => &self.shift_down,
            BindAction::IgnitionStarter => &self.ignition_starter,
            BindAction::SpareTyre => &self.spare_tyre,
            BindAction::CallForHelp => &self.call_for_help,
            BindAction::Wipers => &self.wipers,
            BindAction::Headlights => &self.headlights,
            BindAction::CycleCamera => &self.cycle_camera,
        }
    }

    fn set_raw(&mut self, action: BindAction, v: String) {
        match action {
            BindAction::Throttle => self.throttle = v,
            BindAction::Brake => self.brake = v,
            BindAction::SteerLeft => self.steer_left = v,
            BindAction::SteerRight => self.steer_right = v,
            BindAction::Handbrake => self.handbrake = v,
            BindAction::Clutch => self.clutch = v,
            BindAction::ShiftUp => self.shift_up = v,
            BindAction::ShiftDown => self.shift_down = v,
            BindAction::IgnitionStarter => self.ignition_starter = v,
            BindAction::SpareTyre => self.spare_tyre = v,
            BindAction::CallForHelp => self.call_for_help = v,
            BindAction::Wipers => self.wipers = v,
            BindAction::Headlights => self.headlights = v,
            BindAction::CycleCamera => self.cycle_camera = v,
        }
    }

    /// Assigns `key_name` to `action`, clearing any other action currently bound to the same key
    /// so no two actions collide on one physical key.
    pub fn set(&mut self, action: BindAction, key_name: impl Into<String>) {
        let v = key_name.into().trim().to_string();
        if !v.is_empty() {
            for other in BindAction::ALL {
                if other != action && self.get(other) == v {
                    self.set_raw(other, String::new());
                }
            }
        }
        self.set_raw(action, v);
    }

    /// Returns `true` when any action is currently bound to `key_name`.
    #[must_use]
    pub fn is_key_bound(&self, key_name: &str) -> bool {
        let needle = key_name.trim();
        !needle.is_empty() && BindAction::ALL.iter().any(|&a| self.get(a) == needle)
    }

    /// Saves bindings atomically to an INI file (`RBR!0x0055d220`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0055d220
    pub fn save_ini(&self, path: &Path) -> std::io::Result<()> {
        let mut out = String::from("[KEYBINDINGS]\n");
        for act in BindAction::ALL {
            let val = self.get(act);
            let stored = if val.is_empty() { "UNBOUND" } else { val };
            out.push_str(&format!("{} = {}\n", act.ini_key(), stored));
        }
        crate::ini::write_atomic_bytes(path, out.as_bytes())
    }

    /// Loads bindings from `path`, falling back cleanly to defaults for missing keys.
    #[must_use]
    pub fn load_ini(path: &Path) -> Self {
        let mut out = Self::default();
        let Ok(bytes) = fs::read(path) else {
            return out;
        };
        let ini = IniDoc::parse_utf8_or_latin1(&bytes);
        let Some(sec) = ini.section("KEYBINDINGS") else {
            return out;
        };
        for act in BindAction::ALL {
            if let Some(v) = sec.get_unquoted(act.ini_key()) {
                let trimmed = v.trim();
                if trimmed.eq_ignore_ascii_case("UNBOUND") {
                    out.set_raw(act, String::new());
                } else if !trimmed.is_empty() {
                    out.set(act, trimmed);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mulligatawny_profile_unlocks_all_slots_and_roundtrips_pro() {
        let mut p = DriverProfile::new("Mulligatawny");
        assert!(p.mulligatawny_unlocked);
        assert!(p.unlocked_mask.iter().all(|&b| b == 1));
        assert!(p.school_medals.iter().all(|&m| m == 4));
        assert_eq!(p.canonical_rbr_filename(1), "pfMulligatawny.rbr");
        assert_eq!(p.canonical_rbr_filename(6), "pfMulligatawny.acm");

        p.voice_pack = "french/male/christophe".to_string();
        p.pacenote_style = "Descriptive".to_string();
        p.season_points = 42;
        let tmp = std::env::temp_dir().join("rbr_test_mulligatawny.pro");
        p.save_pro(&tmp).unwrap();
        let loaded = DriverProfile::load_pro(&tmp).expect("load saved .pro");
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.name, "Mulligatawny");
        assert!(loaded.mulligatawny_unlocked);
        assert_eq!(loaded.voice_pack, "french/male/christophe");
        assert_eq!(loaded.pacenote_style, "Descriptive");
        assert_eq!(loaded.season_points, 42);
    }

    #[test]
    fn control_bindings_roundtrip_ini_and_discover_shipped_savedgames() {
        let mut b = ControlBindings::default();
        b.set(BindAction::ShiftUp, "KeyU");
        b.set(BindAction::IgnitionStarter, "KeyZ");
        let tmp = std::env::temp_dir().join("rbr_test_keybindings.ini");
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::ShiftUp), "KeyU");
        assert_eq!(loaded.get(BindAction::IgnitionStarter), "KeyZ");
        assert_eq!(loaded.get(BindAction::Throttle), "KeyW");

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("SavedGames").is_dir() {
            let profs = DriverProfile::discover_profiles(&root, &std::env::temp_dir().join("rbr_empty_saves"));
            assert!(
                profs.iter().any(|p| p.mulligatawny_unlocked),
                "expected shipped SavedGames/pfMULLIGATAWNY.rbr to be discovered: {profs:?}"
            );
        }
    }

    #[test]
    fn control_bindings_set_clears_conflicts_and_persists_unbound() {
        let mut b = ControlBindings::default();
        assert_eq!(b.get(BindAction::Headlights), "KeyL");
        assert!(b.is_key_bound("KeyL"));
        assert!(b.is_key_bound("KeyD"));

        // Rebinding SteerRight to KeyL must clear Headlights instead of keeping a duplicate.
        b.set(BindAction::SteerRight, "KeyL");
        assert_eq!(b.get(BindAction::SteerRight), "KeyL");
        assert_eq!(b.get(BindAction::Headlights), "");
        assert!(!b.is_key_bound("KeyD"));
        assert!(b.is_key_bound("KeyL"));

        let tmp = std::env::temp_dir().join(format!(
            "rbr_test_keybindings_unbound_{}.ini",
            std::process::id()
        ));
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::SteerRight), "KeyL");
        assert_eq!(
            loaded.get(BindAction::Headlights),
            "",
            "cleared conflict must persist as UNBOUND rather than reverting to default KeyL"
        );
    }

    #[test]
    fn stage1b2_l2_binary_profile_enforces_forp_end_tag() {
        // Build valid `BINARY_RBR_PROFILE_SIZE` decrypted profile with 1 entry ending in "FORP".
        let mut plain = vec![0u8; BINARY_RBR_PROFILE_SIZE];
        plain[4..8].copy_from_slice(&BINARY_RBR_PROFILE_VERSION.to_le_bytes());
        let mut cur = 420usize;
        plain[cur..cur + 4].copy_from_slice(b"FORP");
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(&1u32.to_le_bytes()); // count
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(&0u32.to_le_bytes()); // current_index
        cur += 4;
        plain[cur..cur + 4].copy_from_slice(b"TEST");
        let marker_off = cur + 32 + RALLY_SCHOOL_LESSON_COUNT * 4 + 4 + 15 * 4 + 4 + 37 * 20;
        plain[marker_off..marker_off + 4].copy_from_slice(&100u32.to_le_bytes());
        let end_tag_off = marker_off + 4 + PROFILE_UNLOCK_SLOT_COUNT;
        plain[end_tag_off..end_tag_off + 4].copy_from_slice(b"FORP");
        let crc = rbr_save_checksum(&plain[4..]);
        plain[0..4].copy_from_slice(&crc.to_le_bytes());

        let mut valid_enc = plain.clone();
        encrypt_rbr_save_bytes(&mut valid_enc);
        assert!(BinaryRbrProfile::parse(&valid_enc).is_ok());

        let mut bad_plain = plain;
        bad_plain[end_tag_off + 3] = b'X'; // "FORX"
        let bad_crc = rbr_save_checksum(&bad_plain[4..]);
        bad_plain[0..4].copy_from_slice(&bad_crc.to_le_bytes());
        encrypt_rbr_save_bytes(&mut bad_plain);
        assert!(
            BinaryRbrProfile::parse(&bad_plain).is_err(),
            "0x0059a4d0 must reject missing/corrupted FORP end tag"
        );
    }
}
