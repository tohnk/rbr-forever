//! Virtual Filesystem (VFS) for RBR 1.02 + NGP 7.5 + RSF directories and `.rbz` ZIP archives.
//!
//! Resolution precedence matches RBR's native asset lookup:
//! 1. Loose files under the game root (case-insensitive, `\` and `/` normalized).
//! 2. Mounted `.rbz` archives (standard unencrypted ZIPs, case-insensitive entry names).
//!
//! Also provides [`CarPhysicsSource`] so callers can seamlessly load car `.lsp` physics
//! from either `physics.rbz` (vanilla/base) or a loose `Physics/` / RSF custom car pack
//! directory without refactoring downstream crates.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};

use zip::ZipArchive;

use crate::ini::{TextureFilenameMap, normalize_rel_path};
use crate::{FormatError, Result};

/// Location of a file inside the mounted VFS.
#[derive(Debug, Clone)]
enum VfsEntry {
    Loose(PathBuf),
    Rbz {
        archive_path: PathBuf,
        entry_name: String,
    },
}

/// Case-insensitive Virtual Filesystem layering loose files over `.rbz` ZIP archives.
#[derive(Debug, Clone)]
pub struct RbrVfs {
    root: PathBuf,
    loose_index: BTreeMap<String, PathBuf>,
    rbz_index: BTreeMap<String, (PathBuf, String)>,
    mounted_archives: Vec<PathBuf>,
}

impl RbrVfs {
    /// Creates an empty VFS rooted at `root` without automatically scanning subdirectories.
    #[must_use]
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self {
            root: root.into(),
            loose_index: BTreeMap::new(),
            rbz_index: BTreeMap::new(),
            mounted_archives: Vec::new(),
        }
    }

    /// Indexes all loose files under `root` and mounts top-level `.rbz` archives
    /// (`physics.rbz`, `audio.rbz`, `misc.rbz`, `scripts.rbz`, `shaders.rbz`, etc.).
    pub fn open_game_root(root: impl AsRef<Path>) -> Result<Self> {
        let root_path = root.as_ref().to_path_buf();
        let mut vfs = Self::new(root_path.clone());
        vfs.index_loose_tree(&root_path)?;

        // Mount root-level .rbz archives in deterministic alphabetical order.
        let mut top_rbz: Vec<PathBuf> = Vec::new();
        for entry in fs::read_dir(&root_path)? {
            let path = entry?.path();
            if path.is_file()
                && path
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("rbz"))
            {
                top_rbz.push(path);
            }
        }
        top_rbz.sort();
        for rbz in top_rbz {
            vfs.mount_rbz(&rbz)?;
        }
        Ok(vfs)
    }

    /// Recursively indexes loose files under `dir` relative to `self.root`.
    pub fn index_loose_tree(&mut self, dir: &Path) -> Result<()> {
        let mut stack = vec![dir.to_path_buf()];
        while let Some(cur) = stack.pop() {
            for entry in fs::read_dir(&cur)? {
                let path = entry?.path();
                if path.is_dir() {
                    stack.push(path);
                } else if path.is_file()
                    && let Ok(rel) = path.strip_prefix(&self.root)
                {
                    let key = normalize_rel_path(&rel.to_string_lossy());
                    self.loose_index.insert(key, path);
                }
            }
        }
        Ok(())
    }

    /// Mounts a single `.rbz` ZIP archive into the VFS overlay index.
    pub fn mount_rbz(&mut self, archive_path: impl AsRef<Path>) -> Result<usize> {
        let archive_path = archive_path.as_ref().to_path_buf();
        let file = File::open(&archive_path)?;
        let mut zip = ZipArchive::new(file)?;
        let mut count = 0usize;
        for i in 0..zip.len() {
            let entry = zip.by_index(i)?;
            if entry.is_dir() {
                continue;
            }
            let raw_name = entry.name().to_string();
            let key = normalize_rel_path(&raw_name);
            self.rbz_index
                .insert(key, (archive_path.clone(), raw_name));
            count += 1;
        }
        self.mounted_archives.push(archive_path);
        Ok(count)
    }

    #[must_use]
    pub fn root(&self) -> &Path {
        &self.root
    }

    #[must_use]
    pub fn loose_count(&self) -> usize {
        self.loose_index.len()
    }

    #[must_use]
    pub fn rbz_entry_count(&self) -> usize {
        self.rbz_index.len()
    }

    #[must_use]
    pub fn mounted_archives(&self) -> &[PathBuf] {
        &self.mounted_archives
    }

    fn locate(&self, rel_path: &str) -> Option<VfsEntry> {
        let key = normalize_rel_path(rel_path);
        if let Some(p) = self.loose_index.get(&key) {
            return Some(VfsEntry::Loose(p.clone()));
        }
        if let Some((archive_path, entry_name)) = self.rbz_index.get(&key) {
            return Some(VfsEntry::Rbz {
                archive_path: archive_path.clone(),
                entry_name: entry_name.clone(),
            });
        }
        None
    }

    /// Returns `true` if `rel_path` exists either loosely or inside any mounted `.rbz`.
    #[must_use]
    pub fn exists(&self, rel_path: &str) -> bool {
        self.locate(rel_path).is_some()
    }

    /// Reads the full bytes of `rel_path` (loose overrides `.rbz`, case-insensitive).
    pub fn read(&self, rel_path: &str) -> Result<Vec<u8>> {
        match self.locate(rel_path) {
            Some(VfsEntry::Loose(path)) => Ok(fs::read(path)?),
            Some(VfsEntry::Rbz {
                archive_path,
                entry_name,
            }) => read_rbz_entry(&archive_path, &entry_name),
            None => Err(FormatError::NotFound(rel_path.to_string())),
        }
    }

    /// Resolves a texture path using an optional RSF `TextureFilenameMap*.ini` remap before reading.
    pub fn read_with_texture_map(
        &self,
        rel_path: &str,
        texture_map: Option<&TextureFilenameMap>,
    ) -> Result<Vec<u8>> {
        if let Some(map) = texture_map
            && let Some(remapped) = map.resolve(rel_path)
            && self.exists(remapped)
        {
            return self.read(remapped);
        }
        self.read(rel_path)
    }

    /// Lists all normalized paths (loose + `.rbz`) matching a case-insensitive prefix.
    #[must_use]
    pub fn list_prefix(&self, prefix: &str) -> Vec<String> {
        let pfx = normalize_rel_path(prefix);
        let mut keys: Vec<String> = self
            .loose_index
            .keys()
            .chain(self.rbz_index.keys())
            .filter(|k| k.starts_with(&pfx))
            .cloned()
            .collect();
        keys.sort();
        keys.dedup();
        keys
    }
}

/// Maximum decompressed byte budget for a single `.rbz`/`.zip` archive member (64 MiB;
/// comfortably above the largest observed 22.3 MiB shipped asset while preventing runaway expansion).
pub(crate) const MAX_ZIP_MEMBER_BYTES: u64 = 64 * 1024 * 1024;

/// Reads a ZIP member with capped preallocation and an enforced maximum output byte budget.
pub(crate) fn read_zip_entry_bounded<R: Read>(
    entry: &mut R,
    advertised_size: u64,
    max_bytes: u64,
    label: &str,
) -> Result<Vec<u8>> {
    let init_cap = advertised_size.min(max_bytes).min(1024 * 1024) as usize;
    let mut buf = Vec::with_capacity(init_cap);
    entry.take(max_bytes.saturating_add(1)).read_to_end(&mut buf)?;
    if (buf.len() as u64) > max_bytes {
        return Err(FormatError::InvalidData {
            context: "zip",
            detail: format!(
                "archive member '{label}' decompressed size exceeds {max_bytes} byte limit"
            ),
        });
    }
    Ok(buf)
}

/// Reads a single named entry out of a `.rbz` ZIP archive (case-insensitive fallback).
pub fn read_rbz_entry(archive_path: &Path, entry_name: &str) -> Result<Vec<u8>> {
    let file = File::open(archive_path)?;
    let mut zip = ZipArchive::new(file)?;
    if let Ok(mut entry) = zip.by_name(entry_name) {
        let sz = entry.size();
        return read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, entry_name);
    }

    let want = normalize_rel_path(entry_name);
    let mut found_idx = None;
    for i in 0..zip.len() {
        let e = zip.by_index(i)?;
        if normalize_rel_path(e.name()) == want {
            found_idx = Some(i);
            break;
        }
    }
    let idx = found_idx.ok_or_else(|| FormatError::NotFound(entry_name.to_string()))?;
    let mut entry = zip.by_index(idx)?;
    let sz = entry.size();
    read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, entry_name)
}

/// Lists all non-directory entry names inside a `.rbz` ZIP archive.
pub fn list_rbz_entries(archive_path: &Path) -> Result<Vec<String>> {
    let file = File::open(archive_path)?;
    let mut zip = ZipArchive::new(file)?;
    let mut out = Vec::with_capacity(zip.len());
    for i in 0..zip.len() {
        let entry = zip.by_index(i)?;
        if !entry.is_dir() {
            out.push(entry.name().to_string());
        }
    }
    Ok(out)
}

/// Abstraction for loading car physics `.lsp` files from either `physics.rbz`
/// or a loose `Physics/<car>/` (or custom RSF NGP car pack) directory.
#[derive(Debug, Clone)]
pub enum CarPhysicsSource {
    /// Load `physics/<folder>/<file>` via a mounted [`RbrVfs`] (checks loose `Physics/` first, then `physics.rbz`).
    Vfs { folder: String },
    /// Load directly from a standalone car physics directory (e.g. an RSF NGP car pack folder).
    Directory(PathBuf),
}

impl CarPhysicsSource {
    /// Resolves filesystem symlinks and relative segments at load/capture time so configs and
    /// cached Garage setups retain the exact underlying pack directory they actually read, even if
    /// a symlink along the selector path is later retargeted.
    #[must_use]
    pub fn canonicalized(&self) -> Self {
        match self {
            Self::Vfs { folder } => Self::Vfs {
                folder: folder.to_ascii_lowercase(),
            },
            Self::Directory(dir) => {
                Self::Directory(fs::canonicalize(dir).unwrap_or_else(|_| dir.clone()))
            }
        }
    }

    /// Returns `true` when two captured physics sources refer to the exact same `physics.rbz`
    /// folder or directory path without re-resolving symlinks at comparison time.
    #[must_use]
    pub fn same_source(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Vfs { folder: a }, Self::Vfs { folder: b }) => a.eq_ignore_ascii_case(b),
            (Self::Directory(a), Self::Directory(b)) => a == b,
            _ => false,
        }
    }

    pub fn read_file(&self, vfs: &RbrVfs, filename: &str) -> Result<Vec<u8>> {
        match self {
            Self::Vfs { folder } => vfs.read(&format!("physics/{folder}/{filename}")),
            Self::Directory(dir) => {
                // Walk path segments case-insensitively so nested paths like
                // `"setups/d_tarmac.lsp"` resolve cleanly on both case-sensitive and
                // case-insensitive filesystems.
                let mut cur = dir.clone();
                let segments: Vec<&str> = filename
                    .split(['/', '\\'])
                    .filter(|s| !s.is_empty())
                    .collect();
                for (idx, seg) in segments.iter().enumerate() {
                    let want = seg.to_ascii_lowercase();
                    let is_last = idx + 1 == segments.len();
                    let mut next = None;
                    if let Ok(entries) = fs::read_dir(&cur) {
                        for entry in entries.flatten() {
                            let path = entry.path();
                            let matches_kind = if is_last {
                                path.is_file()
                            } else {
                                path.is_dir()
                            };
                            if matches_kind
                                && path
                                    .file_name()
                                    .and_then(|n| n.to_str())
                                    .is_some_and(|n| n.to_ascii_lowercase() == want)
                            {
                                next = Some(path);
                                break;
                            }
                        }
                    }
                    let Some(found) = next else {
                        return Err(FormatError::NotFound(
                            dir.join(filename).to_string_lossy().into_owned(),
                        ));
                    };
                    cur = found;
                }
                if cur.is_file() {
                    return Ok(fs::read(cur)?);
                }
                Err(FormatError::NotFound(
                    dir.join(filename).to_string_lossy().into_owned(),
                ))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounded_zip_reader_caps_oversized_member() {
        let payload = vec![0u8; 4096];
        let mut cursor = std::io::Cursor::new(payload.as_slice());
        assert!(read_zip_entry_bounded(&mut cursor, 4096, 4096, "ok.bin").is_ok());
        let mut cursor2 = std::io::Cursor::new(payload.as_slice());
        assert!(matches!(
            read_zip_entry_bounded(&mut cursor2, u64::MAX, 1024, "too_big.bin"),
            Err(FormatError::InvalidData { context: "zip", .. })
        ));
    }
}
