//! Localized string table parser for `Strings/bstrings.{eng,cze,fre,ger,ita,pol,rus,spa}`
//! (`"LOCF"` / `0x4c4f4346`).
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_00496a10` (`CLocale::InitStringTable`): verifies magic `0x4c4f4346` (`b"FCOL"`),
//!   reads `count: u32`, followed by `count` pairs `(key_off: u32, utf16le_val_off: u32)` where
//!   offsets are relative to byte `0` of the file. Keys are NUL-terminated Latin-1 ASCII strings
//!   and values are NUL-terminated UTF-16LE strings.

use std::collections::HashMap;
use std::path::Path;

use crate::reader::{Reader, decode_latin1};
use crate::vfs::read_rbz_entry;
use crate::{FormatError, Result};

const LOCF_MAGIC: u32 = 0x4c4f_4346;

/// Supported shipped `Strings/bstrings.<ext>` UI localization languages.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LocaleCode {
    #[default]
    Eng,
    Cze,
    Fre,
    Ger,
    Ita,
    Pol,
    Rus,
    Spa,
}

impl LocaleCode {
    /// All 8 shipped RBR `Strings/bstrings.*` locale codes in selector cycle order.
    pub const ALL: [Self; 8] = [
        Self::Eng,
        Self::Cze,
        Self::Fre,
        Self::Ger,
        Self::Ita,
        Self::Pol,
        Self::Rus,
        Self::Spa,
    ];

    /// Three-letter file extension matching `Strings/bstrings.<ext>`.
    #[must_use]
    pub const fn ext(self) -> &'static str {
        match self {
            Self::Eng => "eng",
            Self::Cze => "cze",
            Self::Fre => "fre",
            Self::Ger => "ger",
            Self::Ita => "ita",
            Self::Pol => "pol",
            Self::Rus => "rus",
            Self::Spa => "spa",
        }
    }

    /// Three-letter `Audio/RS/<Dir>/` folder name inside `audio.dat` (`rbr_sse_non4gb:0x004b8030`:
    /// `0->"Eng", 1->"Fre", 2->"Ger", 3->"Spa", 4->"Ita", 5->"Czh", 6->"Pol"`, RSF `rus` -> `"Eng"`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8030
    #[must_use]
    pub const fn speech_rs_dir(self) -> &'static str {
        match self {
            Self::Eng | Self::Rus => "Eng",
            Self::Cze => "Czh",
            Self::Fre => "Fre",
            Self::Ger => "Ger",
            Self::Ita => "Ita",
            Self::Pol => "Pol",
            Self::Spa => "Spa",
        }
    }

    /// Native autonym displayed in the `[5] CONTROLS` language selector.
    #[must_use]
    pub const fn native_label(self) -> &'static str {
        match self {
            Self::Eng => "ENGLISH",
            Self::Cze => "ČEŠTINA",
            Self::Fre => "FRANÇAIS",
            Self::Ger => "DEUTSCH",
            Self::Ita => "ITALIANO",
            Self::Pol => "POLSKI",
            Self::Rus => "РУССКИЙ",
            Self::Spa => "ESPAÑOL",
        }
    }

    /// Parses a case-insensitive 3-letter `bstrings.<ext>` code (e.g. `"cze"`, `"RUS"`).
    #[must_use]
    pub fn from_code(raw: &str) -> Option<Self> {
        match raw.trim().trim_matches('"').to_ascii_lowercase().as_str() {
            "eng" => Some(Self::Eng),
            "cze" => Some(Self::Cze),
            "fre" => Some(Self::Fre),
            "ger" => Some(Self::Ger),
            "ita" => Some(Self::Ita),
            "pol" => Some(Self::Pol),
            "rus" => Some(Self::Rus),
            "spa" => Some(Self::Spa),
            _ => None,
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Eng => Self::Cze,
            Self::Cze => Self::Fre,
            Self::Fre => Self::Ger,
            Self::Ger => Self::Ita,
            Self::Ita => Self::Pol,
            Self::Pol => Self::Rus,
            Self::Rus => Self::Spa,
            Self::Spa => Self::Eng,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Eng => Self::Spa,
            Self::Cze => Self::Eng,
            Self::Fre => Self::Cze,
            Self::Ger => Self::Fre,
            Self::Ita => Self::Ger,
            Self::Pol => Self::Ita,
            Self::Rus => Self::Pol,
            Self::Spa => Self::Rus,
        }
    }
}

/// Maps corrupted Windows-1250/1252 C1 byte values (`0x0080..=0x009F`) present in retail
/// `bstrings.{cze,fre,ita}` UTF-16LE payloads (e.g. `0x8A->Š`, `0x8E->Ž`, `0x9A->š`, `0x9E->ž`,
/// `0x92->’`, `0x93->“`, `0x94->”`) to their proper Unicode scalar values.
const fn normalize_cp1252_c1_u16(u: u16) -> u16 {
    match u {
        0x0080 => 0x20AC, // €
        0x0082 => 0x201A, // ‚
        0x0083 => 0x0192, // ƒ
        0x0084 => 0x201E, // „
        0x0085 => 0x2026, // …
        0x0086 => 0x2020, // †
        0x0087 => 0x2021, // ‡
        0x0088 => 0x02C6, // ˆ
        0x0089 => 0x2030, // ‰
        0x008A => 0x0160, // Š
        0x008B => 0x2039, // ‹
        0x008C => 0x0152, // Œ
        0x008E => 0x017D, // Ž
        0x0091 => 0x2018, // ‘
        0x0092 => 0x2019, // ’
        0x0093 => 0x201C, // “
        0x0094 => 0x201D, // ”
        0x0095 => 0x2022, // •
        0x0096 => 0x2013, // –
        0x0097 => 0x2014, // —
        0x0098 => 0x02DC, // ˜
        0x0099 => 0x2122, // ™
        0x009A => 0x0161, // š
        0x009B => 0x203A, // ›
        0x009C => 0x0153, // œ
        0x009E => 0x017E, // ž
        0x009F => 0x0178, // Ÿ
        0x0081 | 0x008D | 0x008F | 0x0090 | 0x009D => 0x0020,
        other => other,
    }
}

/// Parsed localized RBR string table (`Strings/bstrings.*`).
#[derive(Debug, Clone, Default)]
pub struct LocaleStringTable {
    entries: HashMap<String, String>,
    /// Case-insensitive lookup index mapping uppercase keys to canonical keys.
    upper_index: HashMap<String, String>,
}

impl LocaleStringTable {
    /// Parses a binary `"LOCF"` string table (`Strings/bstrings.*`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00496a10
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_u32()?;
        if magic != LOCF_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "LOCF (0x4c4f4346)",
                actual: format!("{magic:#010x}"),
            });
        }
        let count = r.read_u32()? as usize;
        if count > 200_000 || count.saturating_mul(8) > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "bstrings",
                detail: format!("implausible string count {count}"),
            });
        }

        const MAX_LOCALE_DECODED_BYTES: usize = 32 * 1024 * 1024;
        let mut entries = HashMap::with_capacity(count);
        let mut upper_index = HashMap::with_capacity(count);
        let mut key_cache: HashMap<usize, String> = HashMap::new();
        let mut val_cache: HashMap<usize, String> = HashMap::new();
        let mut total_decoded_bytes = 0usize;
        for i in 0..count {
            let key_off = r.read_u32()? as usize;
            let val_off = r.read_u32()? as usize;
            if key_off >= data.len() || val_off >= data.len() {
                return Err(FormatError::InvalidData {
                    context: "bstrings",
                    detail: format!(
                        "entry {i} offset out of bounds (key={key_off:#x}, val={val_off:#x}, len={:#x})",
                        data.len()
                    ),
                });
            }

            let key = if let Some(cached) = key_cache.get(&key_off) {
                cached.clone()
            } else {
                let key_slice = &data[key_off..];
                let key_end = key_slice
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(key_slice.len());
                let dec = decode_latin1(&key_slice[..key_end]);
                key_cache.insert(key_off, dec.clone());
                dec
            };

            let val = if let Some(cached) = val_cache.get(&val_off) {
                cached.clone()
            } else {
                let val_slice = &data[val_off..];
                let mut units = Vec::new();
                let mut pos = 0usize;
                while pos + 1 < val_slice.len() {
                    let u = u16::from_le_bytes([val_slice[pos], val_slice[pos + 1]]);
                    if u == 0 {
                        break;
                    }
                    units.push(normalize_cp1252_c1_u16(u));
                    pos += 2;
                }
                let dec = String::from_utf16_lossy(&units);
                val_cache.insert(val_off, dec.clone());
                dec
            };

            total_decoded_bytes = total_decoded_bytes
                .saturating_add(key.len().saturating_mul(2))
                .saturating_add(val.len());
            if total_decoded_bytes > MAX_LOCALE_DECODED_BYTES {
                return Err(FormatError::InvalidData {
                    context: "bstrings",
                    detail: "decoded locale string table exceeds memory budget".to_string(),
                });
            }

            let upper = key.to_ascii_uppercase();
            upper_index.insert(upper, key.clone());
            entries.insert(key, val);
        }

        Ok(Self {
            entries,
            upper_index,
        })
    }

    /// Loads `Strings/bstrings.<lang>` (e.g. `"eng"`) from `<game_root>/strings.rbz` (or loose
    /// `<game_root>/Strings/bstrings.<lang>` if overridden).
    pub fn load_from_game_root(game_root: &Path, lang: &str) -> Result<Self> {
        let entry = format!("Strings/bstrings.{lang}");
        if let Some(loose) = crate::vfs::resolve_path_ci(game_root, &entry)
            && loose.is_file()
        {
            let bytes = std::fs::read(&loose)?;
            return Self::parse(&bytes);
        }
        let rbz = crate::vfs::resolve_path_ci(game_root, "strings.rbz")
            .unwrap_or_else(|| game_root.join("strings.rbz"));
        let bytes = read_rbz_entry(&rbz, &entry)?;
        Self::parse(&bytes)
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Looks up a localized string by exact or case-insensitive key.
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&str> {
        if let Some(v) = self.entries.get(key) {
            return Some(v.as_str());
        }
        let canon = self.upper_index.get(&key.to_ascii_uppercase())?;
        self.entries.get(canon).map(String::as_str)
    }

    /// Looks up a localized string by exact or case-insensitive key, rejecting empty strings and
    /// untranslated retail `"translate"` placeholders (e.g. 20 keys in retail `bstrings.rus`).
    #[must_use]
    pub fn get_clean(&self, key: &str) -> Option<&str> {
        let raw = self.get(key)?;
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("translate") {
            return None;
        }
        Some(raw)
    }

    /// Encodes `(key, value)` pairs into a binary `"LOCF"` (`bstrings.*`) byte buffer.
    #[must_use]
    pub fn encode_locf(entries: &[(&str, &str)]) -> Vec<u8> {
        let mut buf = Vec::new();
        buf.extend_from_slice(&LOCF_MAGIC.to_le_bytes());
        buf.extend_from_slice(&(entries.len() as u32).to_le_bytes());
        let header_end = 8 + entries.len() * 8;
        let mut payload = Vec::new();
        let mut offsets = Vec::with_capacity(entries.len());
        for &(k, v) in entries {
            let key_off = (header_end + payload.len()) as u32;
            payload.extend_from_slice(k.as_bytes());
            payload.push(0);
            let val_off = (header_end + payload.len()) as u32;
            for u in v.encode_utf16().chain(std::iter::once(0u16)) {
                payload.extend_from_slice(&u.to_le_bytes());
            }
            offsets.push((key_off, val_off));
        }
        for (ko, vo) in offsets {
            buf.extend_from_slice(&ko.to_le_bytes());
            buf.extend_from_slice(&vo.to_le_bytes());
        }
        buf.extend_from_slice(&payload);
        buf
    }

    /// Iterates over all `(key, value)` pairs in the table.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.entries.iter().map(|(k, v)| (k.as_str(), v.as_str()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_locf_table_and_rejects_bad_magic() {
        assert!(matches!(
            LocaleStringTable::parse(b"BAD!0000"),
            Err(FormatError::InvalidMagic { .. })
        ));

        let mut buf = Vec::new();
        buf.extend_from_slice(&LOCF_MAGIC.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        // Header (8) + 1 table entry (8) = 16
        let key_off = 16u32;
        let key = b"SERV_FIX\0";
        let val_off = key_off + key.len() as u32;
        buf.extend_from_slice(&key_off.to_le_bytes());
        buf.extend_from_slice(&val_off.to_le_bytes());
        buf.extend_from_slice(key);
        for u in "Fix?".encode_utf16().chain(std::iter::once(0u16)) {
            buf.extend_from_slice(&u.to_le_bytes());
        }

        let tbl = LocaleStringTable::parse(&buf).unwrap();
        assert_eq!(tbl.len(), 1);
        assert_eq!(tbl.get("SERV_FIX"), Some("Fix?"));
        assert_eq!(tbl.get("serv_fix"), Some("Fix?"));
    }

    #[test]
    fn p6_locale_code_roundtrip_c1_normalization_and_shipped_8_tables() {
        for &code in &LocaleCode::ALL {
            assert_eq!(LocaleCode::from_code(code.ext()), Some(code));
            assert_eq!(
                LocaleCode::from_code(&code.ext().to_ascii_uppercase()),
                Some(code)
            );
            assert_eq!(code.next().prev(), code);
            assert_eq!(code.prev().next(), code);
            assert!(!code.native_label().is_empty());
        }
        assert_eq!(LocaleCode::from_code("invalid"), None);

        // Synthetic Cyrillic LOCF + retail "translate" placeholder filtering.
        let cyr_bytes = LocaleStringTable::encode_locf(&[
            ("PAUSE", "ПАУЗА"),
            ("PC_L_PLAY", "ИГРАТЬ"),
            ("BAD_KEY", "translate"),
            ("BLANK_KEY", "   "),
        ]);
        let cyr_tbl = LocaleStringTable::parse(&cyr_bytes).expect("parse synthetic Cyrillic LOCF");
        assert_eq!(cyr_tbl.get_clean("PAUSE"), Some("ПАУЗА"));
        assert_eq!(cyr_tbl.get_clean("PC_L_PLAY"), Some("ИГРАТЬ"));
        assert_eq!(cyr_tbl.get_clean("BAD_KEY"), None);
        assert_eq!(cyr_tbl.get_clean("BLANK_KEY"), None);

        // Shipped 8-language corpus audit in out/rbr_game/strings.rbz.
        let game_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !game_root.join("strings.rbz").is_file() {
            return;
        }
        let mut total_strings = 0usize;
        for &code in &LocaleCode::ALL {
            let tbl = LocaleStringTable::load_from_game_root(&game_root, code.ext())
                .unwrap_or_else(|e| panic!("failed to load bstrings.{}: {e}", code.ext()));
            assert!(
                tbl.len() >= 1600,
                "bstrings.{} unexpectedly small ({})",
                code.ext(),
                tbl.len()
            );
            for (k, v) in tbl.iter() {
                total_strings += 1;
                for ch in v.chars() {
                    let cp = ch as u32;
                    assert!(
                        !(0x0080..=0x009F).contains(&cp),
                        "unnormalized C1 control U+{cp:04X} remained in bstrings.{} key={k}",
                        code.ext()
                    );
                }
            }
        }
        assert!(total_strings >= 13_400, "unexpected total string count {total_strings}");

        // Verify Czech Windows-1250 C1 normalization (`0x8E -> Ž`, `0x9A -> š`).
        let cze = LocaleStringTable::load_from_game_root(&game_root, "cze").unwrap();
        assert_eq!(cze.get_clean("A10SA"), Some("Žádné"));
        assert!(
            cze.get_clean("A10SI")
                .is_some_and(|s| s.contains("Vyzkoušej")),
            "expected normalized Czech A10SI, got {:?}",
            cze.get("A10SI")
        );

        // Verify retail bstrings.rus `"translate"` placeholders are filtered by `get_clean`.
        let rus = LocaleStringTable::load_from_game_root(&game_root, "rus").unwrap();
        if rus.get("PAUSE").is_some_and(|v| v.trim().eq_ignore_ascii_case("translate")) {
            assert_eq!(rus.get_clean("PAUSE"), None);
            assert_eq!(rus.get_clean("PC_L_PLAY"), None);
        }
    }
}
