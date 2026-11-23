//! `CHELALIC` archive container parser (`audio.dat`, `Physics/physics.dat`).
//!
//! Independently derived from `out/rbr_game/audio.dat` (88.3 MB, 3,593 entries) and
//! `Physics/physics.dat` (1.17 MB):
//! - Header (`16` bytes): `magic = b"CHELALIC"`, `node_count: u32`, `data_start: u32`
//! - Repeated `node_count` times (terminated cleanly at `data_start`):
//!   - `data_offset: u32` (relative to `data_start`, `0` for directories)
//!   - `data_size: u32` (`0` for directories)
//!   - `parent_count_or_flags: u32`
//!   - `child_count: u32` (`> 0` for directories, `0` for leaf files)
//!   - `name_len: u32` (4-byte padded NUL-terminated Latin-1 entry name)
//!   - `name: [u8; name_len]`

use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

const DAT_MAGIC: &[u8; 8] = b"CHELALIC";

/// One entry inside a `CHELALIC` archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DatEntry {
    pub name: String,
    /// Forward-slash normalized full path reconstructed from the DFS `child_count` hierarchy
    /// (e.g. `"audio/impact/heavy/0.wav"`).
    pub full_path: String,
    /// Absolute byte offset in the `.dat` file (`data_start + rel_offset`).
    pub abs_offset: usize,
    pub size: usize,
    pub is_dir: bool,
    pub child_count: u32,
}

/// Parsed index of a `CHELALIC` `.dat` archive.
#[derive(Debug, Clone)]
pub struct DatArchive {
    pub data_start: usize,
    pub entries: Vec<DatEntry>,
}

impl DatArchive {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<8>()?;
        if &magic != DAT_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "CHELALIC",
                actual: format!("{magic:02x?}"),
            });
        }
        let node_count = r.read_u32()? as usize;
        let data_start = r.read_u32()? as usize;
        if node_count > 500_000 || data_start > data.len() {
            return Err(FormatError::InvalidData {
                context: "dat",
                detail: format!("implausible header: node_count={node_count}, data_start={data_start:#x}"),
            });
        }

        let mut entries = Vec::with_capacity(node_count);
        for _ in 0..node_count {
            let rel_offset = r.read_u32()? as usize;
            let size = r.read_u32()? as usize;
            let _parent_meta = r.read_u32()?;
            let child_count = r.read_u32()?;
            let name_len = r.read_u32()? as usize;
            let raw_name = r.read_bytes(name_len)?;
            let trimmed = match raw_name.iter().position(|&b| b == 0) {
                Some(n) => &raw_name[..n],
                None => raw_name,
            };
            let name = decode_latin1(trimmed);
            let is_dir = size == 0 && child_count > 0;
            let abs_offset = data_start.saturating_add(rel_offset);
            if !is_dir && size > 0 && abs_offset.saturating_add(size) > data.len() {
                return Err(FormatError::InvalidData {
                    context: "dat.entry",
                    detail: format!("entry '{name}' range {abs_offset:#x}..+{size} out of bounds"),
                });
            }
            entries.push(DatEntry {
                name,
                full_path: String::new(),
                abs_offset,
                size,
                is_dir,
                child_count,
            });
        }

        // Reconstruct normalized DFS directory paths using `child_count`.
        fn assign_paths(entries: &mut [DatEntry], idx: usize, prefix: &str) -> usize {
            if idx >= entries.len() {
                return idx;
            }
            let cur = if prefix.is_empty() {
                entries[idx].name.replace('\\', "/")
            } else {
                format!("{prefix}/{}", entries[idx].name.replace('\\', "/"))
            };
            let is_dir = entries[idx].is_dir;
            let child_count = entries[idx].child_count as usize;
            entries[idx].full_path = cur.clone();
            let mut next = idx + 1;
            if is_dir {
                for _ in 0..child_count {
                    if next >= entries.len() {
                        break;
                    }
                    next = assign_paths(entries, next, &cur);
                }
            }
            next
        }
        let mut cursor = 0usize;
        while cursor < entries.len() {
            cursor = assign_paths(&mut entries, cursor, "");
        }

        Ok(Self {
            data_start,
            entries,
        })
    }

    /// Finds the first non-directory entry matching `filename` (case-insensitive).
    #[must_use]
    pub fn find_file(&self, filename: &str) -> Option<&DatEntry> {
        self.entries
            .iter()
            .find(|e| !e.is_dir && e.size > 0 && e.name.eq_ignore_ascii_case(filename))
    }

    /// Finds the first non-directory entry whose normalized `full_path` ends with `path_suffix`
    /// (case-insensitive, e.g. `"impact/addon/skrynkel.wav"` or `"cars/effects/wiperup.wav"`).
    #[must_use]
    pub fn find_by_path_suffix(&self, path_suffix: &str) -> Option<&DatEntry> {
        let needle = path_suffix
            .replace('\\', "/")
            .trim_start_matches('/')
            .to_ascii_lowercase();
        let slash_needle = format!("/{needle}");
        self.entries.iter().find(|e| {
            if e.is_dir || e.size == 0 {
                return false;
            }
            let low = e.full_path.to_ascii_lowercase();
            low == needle || low.ends_with(&slash_needle)
        })
    }

    /// Lists all direct child files matching `ext_filter` (e.g. `".wav"`) whose parent directory
    /// ends with `dir_suffix` (case-insensitive, e.g. `"impact/heavy"` or `"impact/grus"`).
    #[must_use]
    pub fn files_in_dir(&self, dir_suffix: &str, ext_filter: &str) -> Vec<&DatEntry> {
        let dir = dir_suffix
            .replace('\\', "/")
            .trim_matches('/')
            .to_ascii_lowercase();
        let dir_slash = format!("/{dir}");
        let ext = ext_filter.to_ascii_lowercase();
        self.entries
            .iter()
            .filter(|e| {
                if e.is_dir || e.size == 0 {
                    return false;
                }
                if !e.name.to_ascii_lowercase().ends_with(&ext) {
                    return false;
                }
                let low = e.full_path.to_ascii_lowercase();
                let Some((parent, _)) = low.rsplit_once('/') else {
                    return false;
                };
                parent == dir || parent.ends_with(&dir_slash)
            })
            .collect()
    }

    /// Returns the raw payload slice for `entry` from the backing `.dat` buffer.
    #[must_use]
    pub fn entry_bytes<'a>(&self, data: &'a [u8], entry: &DatEntry) -> Option<&'a [u8]> {
        let end = entry.abs_offset.checked_add(entry.size)?;
        data.get(entry.abs_offset..end)
    }

    #[must_use]
    pub fn file_count(&self) -> usize {
        self.entries.iter().filter(|e| !e.is_dir && e.size > 0).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_chelalic_and_rejects_bad_magic() {
        assert!(matches!(
            DatArchive::parse(b"NOTVALID00000000"),
            Err(FormatError::InvalidMagic { .. })
        ));

        let payload = b"HELLO_PCM";
        let name = b"test.wav\0\0\0\0"; // 12 bytes
        let data_start = 16 + 20 + name.len();
        let mut buf = Vec::new();
        buf.extend_from_slice(b"CHELALIC");
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&(data_start as u32).to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes()); // rel_offset
        buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(&(name.len() as u32).to_le_bytes());
        buf.extend_from_slice(name);
        buf.extend_from_slice(payload);

        let arc = DatArchive::parse(&buf).unwrap();
        let e = arc.find_file("TEST.WAV").unwrap();
        assert_eq!(arc.entry_bytes(&buf, e), Some(payload.as_slice()));
    }
}
