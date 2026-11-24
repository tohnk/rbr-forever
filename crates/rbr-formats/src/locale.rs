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
                    units.push(u);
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
        let loose = game_root
            .join("Strings")
            .join(format!("bstrings.{lang}"));
        if loose.is_file() {
            let bytes = std::fs::read(&loose)?;
            return Self::parse(&bytes);
        }
        let rbz = game_root.join("strings.rbz");
        let entry = format!("Strings/bstrings.{lang}");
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
}
