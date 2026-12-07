//! `CHELALIC` archive container parser (`audio.dat`, `season.dat`, `Textures/{fence,particles,splash}.dat`).
//!
//! Independently derived from `rbr_sse_non4gb:0x00483580` / `0x004834a0` / `0x00483400` /
//! `0x004837d0` / `0x004838a0` and `out/rbr_game/audio.dat` (88.3 MB, 3,593 entries):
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

const MAX_DAT_DEPTH: usize = 128;
const MAX_DAT_TOTAL_PATH_BYTES: usize = 16 * 1024 * 1024;

impl DatArchive {
    /// Parses a `CHELALIC` `.dat` archive matching `rbr_sse_non4gb:0x00483580` / `0x004834a0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00483580, rbr_sse_non4gb:0x004834a0
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut hr = Reader::new(data);
        let magic = hr.read_array::<8>()?;
        if !magic.eq_ignore_ascii_case(DAT_MAGIC) {
            return Err(FormatError::InvalidMagic {
                expected: "CHELALIC",
                actual: format!("{magic:02x?}"),
            });
        }
        let node_count = hr.read_u32()? as usize;
        let data_start = hr.read_u32()? as usize;
        if node_count > 500_000 || data_start < 16 || data_start > data.len() {
            return Err(FormatError::InvalidData {
                context: "dat",
                detail: format!("implausible header: node_count={node_count}, data_start={data_start:#x}"),
            });
        }

        // Fence directory table reads strictly at `data_start` (each entry is >= 20 bytes).
        let dir_slice = &data[16..data_start];
        let min_dir_bytes = node_count
            .checked_mul(20)
            .ok_or_else(|| FormatError::InvalidData {
                context: "dat",
                detail: format!("overflowing node count {node_count}"),
            })?;
        if min_dir_bytes > dir_slice.len() {
            return Err(FormatError::UnexpectedEof {
                offset: 16,
                needed: min_dir_bytes,
                available: dir_slice.len(),
            });
        }

        let mut r = Reader::new(dir_slice);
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
            // `rbr_sse_non4gb:0x004834a0` (`0x48350f`): directory classification is `child_count != 0`.
            let is_dir = child_count != 0;
            let abs_offset = data_start
                .checked_add(rel_offset)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "dat.entry",
                    detail: format!("entry '{name}' offset overflow"),
                })?;
            if !is_dir
                && size > 0
                && abs_offset
                    .checked_add(size)
                    .is_none_or(|end| end > data.len())
            {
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

        // Iteratively reconstruct normalized DFS directory paths using `child_count`, enforcing
        // depth, total path memory budget, and exact child satisfaction.
        struct DirFrame {
            prefix: String,
            remaining: usize,
        }
        let mut stack: Vec<DirFrame> = Vec::new();
        let mut total_path_bytes = 0usize;

        for entry in &mut entries {
            let clean_name = entry.name.replace('\\', "/");
            let cur = if let Some(top) = stack.last() {
                format!("{}/{clean_name}", top.prefix)
            } else {
                clean_name
            };
            total_path_bytes = total_path_bytes.saturating_add(cur.len());
            if total_path_bytes > MAX_DAT_TOTAL_PATH_BYTES {
                return Err(FormatError::InvalidData {
                    context: "dat.paths",
                    detail: "reconstructed directory path bytes exceed budget".to_string(),
                });
            }
            entry.full_path = cur.clone();

            if let Some(top) = stack.last_mut() {
                top.remaining -= 1;
            }

            if entry.is_dir {
                if stack.len() >= MAX_DAT_DEPTH {
                    return Err(FormatError::InvalidData {
                        context: "dat.paths",
                        detail: format!("directory nesting exceeds limit ({MAX_DAT_DEPTH})"),
                    });
                }
                stack.push(DirFrame {
                    prefix: cur,
                    remaining: entry.child_count as usize,
                });
            }

            while stack.last().is_some_and(|f| f.remaining == 0) {
                stack.pop();
            }
        }

        if let Some(unclosed) = stack.last() {
            return Err(FormatError::InvalidData {
                context: "dat.paths",
                detail: format!(
                    "directory '{}' declared {} unsatisfied child entries at EOF",
                    unclosed.prefix, unclosed.remaining
                ),
            });
        }

        Ok(Self {
            data_start,
            entries,
        })
    }

    /// Finds the first non-directory entry matching `filename` (case-insensitive), including
    /// valid 0-byte leaf files (`rbr_sse_non4gb:0x00483400`, `0x004837d0`, `0x004838a0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00483400, rbr_sse_non4gb:0x004837d0
    #[must_use]
    pub fn find_file(&self, filename: &str) -> Option<&DatEntry> {
        self.entries
            .iter()
            .find(|e| !e.is_dir && e.name.eq_ignore_ascii_case(filename))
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
            if e.is_dir {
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

    #[test]
    fn stage1b2_l7_dat_case_insensitive_magic_and_zero_byte_leaf() {
        let name = b"empty.txt\0\0\0";
        let data_start = 16u32 + 20 + name.len() as u32;
        let mut buf = Vec::new();
        buf.extend_from_slice(b"chelalic"); // lowercase magic (`_stricmp` in 0x00483580)
        buf.extend_from_slice(&1u32.to_le_bytes()); // node_count
        buf.extend_from_slice(&data_start.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes()); // rel_offset
        buf.extend_from_slice(&0u32.to_le_bytes()); // size = 0 (leaf file!)
        buf.extend_from_slice(&0u32.to_le_bytes());
        buf.extend_from_slice(&0u32.to_le_bytes()); // child_count = 0 -> leaf, not dir
        buf.extend_from_slice(&(name.len() as u32).to_le_bytes());
        buf.extend_from_slice(name);

        let arc = DatArchive::parse(&buf).expect("lowercase chelalic must parse");
        let e = arc.find_file("empty.txt").expect("0-byte leaf file must be found");
        assert!(!e.is_dir);
        assert_eq!(arc.entry_bytes(&buf, e), Some(&[][..]));
    }
}
