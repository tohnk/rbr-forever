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
    /// Follows legitimate acyclic symlinks (e.g. Linux mod packs or shared car packs) while
    /// guarding against cyclic symlink trees via canonical ancestor tracking, a depth cap (`32`),
    /// and a directory visit budget (`16_384`).
    pub fn index_loose_tree(&mut self, dir: &Path) -> Result<()> {
        let mut ancestors = Vec::new();
        let mut dirs_visited = 0usize;
        self.index_loose_tree_rec(dir, 0, &mut ancestors, &mut dirs_visited, true)
    }

    fn index_loose_tree_rec(
        &mut self,
        dir: &Path,
        depth: usize,
        ancestors: &mut Vec<PathBuf>,
        dirs_visited: &mut usize,
        propagate_root_err: bool,
    ) -> Result<()> {
        const MAX_DEPTH: usize = 32;
        const MAX_DIRS: usize = 16_384;
        if depth > MAX_DEPTH || *dirs_visited >= MAX_DIRS {
            return Ok(());
        }
        let canon = match fs::canonicalize(dir) {
            Ok(c) => c,
            Err(e) if propagate_root_err => return Err(e.into()),
            Err(_) => return Ok(()),
        };
        if ancestors.contains(&canon) {
            return Ok(());
        }
        *dirs_visited += 1;
        ancestors.push(canon);
        let rd = match fs::read_dir(dir) {
            Ok(rd) => rd,
            Err(e) if propagate_root_err => {
                ancestors.pop();
                return Err(e.into());
            }
            Err(_) => {
                ancestors.pop();
                return Ok(());
            }
        };
        for entry in rd {
            let Ok(entry) = entry else {
                continue;
            };
            let path = entry.path();
            let Ok(meta) = fs::metadata(&path) else {
                continue;
            };
            if meta.is_dir() {
                let _ = self.index_loose_tree_rec(&path, depth + 1, ancestors, dirs_visited, false);
            } else if meta.is_file()
                && let Ok(rel) = path.strip_prefix(&self.root)
            {
                let key = normalize_rel_path(&rel.to_string_lossy());
                self.loose_index.insert(key, path);
            }
        }
        ancestors.pop();
        Ok(())
    }

    /// Mounts a single `.rbz` ZIP archive into the VFS overlay index.
    pub fn mount_rbz(&mut self, archive_path: impl AsRef<Path>) -> Result<usize> {
        let archive_path = archive_path.as_ref().to_path_buf();
        let file = File::open(&archive_path)?;
        let zip = ZipArchive::new(file)?;
        let mut count = 0usize;
        // Zero-seek central directory scan (`file_names()` reads only the parsed in-RAM CD).
        for raw in zip.file_names() {
            if raw.ends_with('/') || raw.ends_with('\\') {
                continue;
            }
            let raw_name = raw.to_string();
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

    /// Resolves `rel_path` matching retail `NLBLib2::NFileCore::CFile::Open`
    /// (`rbr_sse_non4gb:0x00401ba0`, `hedgehog3d_dll:0x1009f3b0`):
    /// 1. Loose file under game root (always overrides archives),
    /// 2. Mounted top-level `.rbz` index,
    /// 3. Parent-directory `.rbz` walk: for every `/` prefix `<prefix>/<tail>`, if loose
    ///    `<prefix>.rbz` exists on disk, searches inside it for `<stem>/<tail>` or `<tail>`
    ///    (e.g. `Maps/track-41_M_textures/damp/foo.dds` -> `Maps/track-41_M_textures.rbz`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00401ba0, hedgehog3d_dll:0x1009f3b0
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
        // Walk every `/` prefix from deepest to shallowest (`0x00401ba0`), checking whether
        // `<prefix>.rbz` exists loosely and contains `<stem>/<tail>` or `<tail>`.
        for (slash_idx, ch) in key.rmatch_indices('/') {
            let _ = ch;
            let prefix = &key[..slash_idx];
            let tail = &key[slash_idx + 1..];
            if prefix.is_empty() || tail.is_empty() {
                continue;
            }
            let cand_rbz_key = format!("{prefix}.rbz");
            let Some(archive_path) = self.loose_index.get(&cand_rbz_key) else {
                continue;
            };
            let stem = prefix.rsplit('/').next().unwrap_or(prefix);
            let want_with_stem = format!("{stem}/{tail}");
            let Ok(file) = File::open(archive_path) else {
                continue;
            };
            let Ok(zip) = ZipArchive::new(file) else {
                continue;
            };
            for raw_name in zip.file_names() {
                if raw_name.ends_with('/') || raw_name.ends_with('\\') {
                    continue;
                }
                let norm = normalize_rel_path(raw_name);
                if norm == want_with_stem || norm == tail {
                    return Some(VfsEntry::Rbz {
                        archive_path: archive_path.clone(),
                        entry_name: raw_name.to_string(),
                    });
                }
            }
        }
        None
    }

    /// Returns `true` if `rel_path` exists either loosely or inside any mounted `.rbz`.
    #[must_use]
    pub fn exists(&self, rel_path: &str) -> bool {
        self.locate(rel_path).is_some()
    }

    /// Reads the full bytes of `rel_path` alongside its canonical backing origin and content
    /// fingerprint captured BEFORE/FROM the exact bytes read (loose overrides `.rbz`,
    /// case-insensitive lookup while preserving the exact archive member name read).
    pub fn read_with_origin(&self, rel_path: &str) -> Result<(Vec<u8>, ResolvedFileOrigin)> {
        match self.locate(rel_path) {
            Some(VfsEntry::Loose(path)) => {
                let canon = fs::canonicalize(&path).unwrap_or(path);
                let bytes = fs::read(&canon)?;
                let fingerprint = ContentFingerprint::of_bytes(&bytes);
                Ok((
                    bytes,
                    ResolvedFileOrigin::Loose {
                        path: canon,
                        fingerprint,
                    },
                ))
            }
            Some(VfsEntry::Rbz {
                archive_path,
                entry_name,
            }) => {
                let canon_archive = fs::canonicalize(&archive_path).unwrap_or(archive_path);
                let (bytes, actual_name) = read_rbz_entry_with_name(&canon_archive, &entry_name)?;
                let fingerprint = ContentFingerprint::of_bytes(&bytes);
                Ok((
                    bytes,
                    ResolvedFileOrigin::Archive {
                        archive_path: canon_archive,
                        entry_name: actual_name,
                        fingerprint,
                    },
                ))
            }
            None => Err(FormatError::NotFound(rel_path.to_string())),
        }
    }

    /// Reads the full bytes of `rel_path` (loose overrides `.rbz`, case-insensitive).
    pub fn read(&self, rel_path: &str) -> Result<Vec<u8>> {
        self.read_with_origin(rel_path).map(|(bytes, _)| bytes)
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

fn read_rbz_entry_with_name(archive_path: &Path, entry_name: &str) -> Result<(Vec<u8>, String)> {
    let file = File::open(archive_path)?;
    let mut zip = ZipArchive::new(file)?;
    if let Ok(mut entry) = zip.by_name(entry_name) {
        let actual_name = entry.name().to_string();
        let sz = entry.size();
        let bytes = read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, &actual_name)?;
        return Ok((bytes, actual_name));
    }

    let want = normalize_rel_path(entry_name);
    let found_name = zip
        .file_names()
        .find(|n| !n.ends_with('/') && !n.ends_with('\\') && normalize_rel_path(n) == want)
        .map(str::to_string)
        .ok_or_else(|| FormatError::NotFound(entry_name.to_string()))?;
    let mut entry = zip.by_name(&found_name)?;
    let actual_name = entry.name().to_string();
    let sz = entry.size();
    let bytes = read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, &actual_name)?;
    Ok((bytes, actual_name))
}

/// Reads a single named entry out of a `.rbz` ZIP archive (case-insensitive fallback).
pub fn read_rbz_entry(archive_path: &Path, entry_name: &str) -> Result<Vec<u8>> {
    read_rbz_entry_with_name(archive_path, entry_name).map(|(bytes, _)| bytes)
}

/// Lists all non-directory entry names inside a `.rbz` ZIP archive.
pub fn list_rbz_entries(archive_path: &Path) -> Result<Vec<String>> {
    let file = File::open(archive_path)?;
    let zip = ZipArchive::new(file)?;
    let mut out = Vec::with_capacity(zip.len());
    for name in zip.file_names() {
        if !name.ends_with('/') && !name.ends_with('\\') {
            out.push(name.to_string());
        }
    }
    Ok(out)
}

/// Reusable open `.rbz` archive handle avoiding repeated file opens and ZIP central-directory
/// re-parses when reading multiple entries from the same stage texture archive.
pub struct OpenRbzArchive {
    zip: ZipArchive<File>,
}

impl OpenRbzArchive {
    pub fn open(archive_path: &Path) -> Result<Self> {
        let file = File::open(archive_path)?;
        Ok(Self {
            zip: ZipArchive::new(file)?,
        })
    }

    /// Reads a single named entry out of the already-open `.rbz` archive (case-insensitive fallback).
    pub fn read_entry(&mut self, entry_name: &str) -> Result<Vec<u8>> {
        if let Ok(mut entry) = self.zip.by_name(entry_name) {
            let actual_name = entry.name().to_string();
            let sz = entry.size();
            return read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, &actual_name);
        }
        let want = normalize_rel_path(entry_name);
        let found_name = self
            .zip
            .file_names()
            .find(|n| !n.ends_with('/') && !n.ends_with('\\') && normalize_rel_path(n) == want)
            .map(str::to_string)
            .ok_or_else(|| FormatError::NotFound(entry_name.to_string()))?;
        let mut entry = self.zip.by_name(&found_name)?;
        let actual_name = entry.name().to_string();
        let sz = entry.size();
        read_zip_entry_bounded(&mut entry, sz, MAX_ZIP_MEMBER_BYTES, &actual_name)
    }
}

/// Deterministic 128-bit content fingerprint `(len, hash_a, hash_b)` computed over the exact bytes
/// read from a physics `.lsp` file, distinguishing same-path file replacements and distinct archive
/// member contents.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContentFingerprint {
    pub len: u64,
    pub hash_a: u64,
    pub hash_b: u64,
}

impl ContentFingerprint {
    #[must_use]
    pub fn of_bytes(bytes: &[u8]) -> Self {
        let mut h1: u64 = 0xcbf2_9ce4_8422_2325;
        let mut h2: u64 = 0x8422_2325_cbf2_9ce4;
        for (idx, &b) in bytes.iter().enumerate() {
            h1 ^= u64::from(b);
            h1 = h1.wrapping_mul(0x0000_0100_0000_01b3);
            h2 ^= u64::from(b).wrapping_add((idx as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15));
            h2 = h2.rotate_left(13).wrapping_mul(0x0000_0100_0000_01b3);
        }
        Self {
            len: bytes.len() as u64,
            hash_a: h1,
            hash_b: h2,
        }
    }
}

/// Canonical backing origin and content fingerprint of one physics `.lsp` file actually read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ResolvedFileOrigin {
    /// Loose file on disk (canonicalized path + exact content fingerprint of bytes read).
    Loose {
        path: PathBuf,
        fingerprint: ContentFingerprint,
    },
    /// Entry inside a `.rbz` archive (canonicalized archive path + exact verbatim archive member
    /// name actually opened + content fingerprint of bytes read).
    Archive {
        archive_path: PathBuf,
        entry_name: String,
        fingerprint: ContentFingerprint,
    },
}

/// Exact 4-file backing provenance captured when loading a car's physics pack for a given surface
/// (`common`, `surface`, `range`, `default_setup`).
///
/// Captures per-file canonical origins, verbatim archive member names, and content fingerprints
/// across both standalone `Directory` packs and stock `Vfs` packs (preserving per-file
/// loose-over-archive precedence and read-error fallbacks), so symlink retargeting, in-place file
/// replacement, case-distinct archive members, or same-named `--physics` directories cannot
/// cross-apply setups to a different pack.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CarPhysicsIdentity {
    pub common: ResolvedFileOrigin,
    pub surface: ResolvedFileOrigin,
    pub range: Option<ResolvedFileOrigin>,
    pub default_setup: Option<ResolvedFileOrigin>,
}

/// Constituent `.lsp` file bytes + exact captured [`CarPhysicsIdentity`] produced by the shared
/// 4-file pack loader ([`CarPhysicsSource::load_pack_files`]).
#[derive(Debug, Clone)]
pub struct LoadedPackFiles {
    pub common_bytes: Vec<u8>,
    pub surface_bytes: Vec<u8>,
    pub range_bytes: Option<Vec<u8>>,
    pub setup_bytes: Option<Vec<u8>>,
    pub identity: CarPhysicsIdentity,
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

fn resolve_file_in_dir_case_insensitive(dir: &Path, filename: &str) -> Option<PathBuf> {
    let mut cur = fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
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
        cur = next?;
    }
    if cur.is_file() {
        Some(fs::canonicalize(&cur).unwrap_or(cur))
    } else {
        None
    }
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

    /// Reads `filename` alongside its canonical backing origin and content fingerprint captured
    /// from the exact bytes read.
    pub fn read_file_with_origin(
        &self,
        vfs: &RbrVfs,
        filename: &str,
    ) -> Result<(Vec<u8>, ResolvedFileOrigin)> {
        match self {
            Self::Vfs { folder } => vfs.read_with_origin(&format!("physics/{folder}/{filename}")),
            Self::Directory(dir) => {
                let Some(canon) = resolve_file_in_dir_case_insensitive(dir, filename) else {
                    return Err(FormatError::NotFound(
                        dir.join(filename).to_string_lossy().into_owned(),
                    ));
                };
                let bytes = fs::read(&canon)?;
                let fingerprint = ContentFingerprint::of_bytes(&bytes);
                Ok((
                    bytes,
                    ResolvedFileOrigin::Loose {
                        path: canon,
                        fingerprint,
                    },
                ))
            }
        }
    }

    /// Loads all 4 constituent physics `.lsp` files (`common`, `surface`, optional `range`,
    /// optional `default_setup`) using the canonical read-fallback precedence (`<stem>` -> `gravel`
    /// -> `tarmac`, advancing on read/CRC failure), returning both the bytes and the exact
    /// [`CarPhysicsIdentity`] of the files actually read.
    pub fn load_pack_files(&self, vfs: &RbrVfs, surface_stem: &str) -> Result<LoadedPackFiles> {
        let resolved = self.canonicalized();
        let (common_bytes, common) = resolved.read_file_with_origin(vfs, "common.lsp")?;
        let (surface_bytes, surface) = resolved
            .read_file_with_origin(vfs, &format!("{surface_stem}.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "gravel.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "tarmac.lsp"))?;
        let (range_bytes, range) = match resolved
            .read_file_with_origin(vfs, &format!("r_{surface_stem}.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "r_gravel.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "r_tarmac.lsp"))
        {
            Ok((b, o)) => (Some(b), Some(o)),
            Err(_) => (None, None),
        };
        let (setup_bytes, default_setup) = match resolved
            .read_file_with_origin(vfs, &format!("setups/d_{surface_stem}.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "setups/d_gravel.lsp"))
            .or_else(|_| resolved.read_file_with_origin(vfs, "setups/d_tarmac.lsp"))
        {
            Ok((b, o)) => (Some(b), Some(o)),
            Err(_) => (None, None),
        };
        Ok(LoadedPackFiles {
            common_bytes,
            surface_bytes,
            range_bytes,
            setup_bytes,
            identity: CarPhysicsIdentity {
                common,
                surface,
                range,
                default_setup,
            },
        })
    }

    /// Resolves the exact 4-file [`CarPhysicsIdentity`] using the exact same read-fallback logic
    /// as [`Self::load_pack_files`] and `CarPhysicsConfig::load`.
    #[must_use]
    pub fn resolve_pack_identity(
        &self,
        vfs: &RbrVfs,
        surface_stem: &str,
    ) -> Option<CarPhysicsIdentity> {
        self.load_pack_files(vfs, surface_stem)
            .ok()
            .map(|loaded| loaded.identity)
    }

    pub fn read_file(&self, vfs: &RbrVfs, filename: &str) -> Result<Vec<u8>> {
        self.read_file_with_origin(vfs, filename).map(|(b, _)| b)
    }
}

/// Normalizes a relative asset path (`\` -> `/`) without altering letter case,
/// trimming leading `./` and `/` prefixes.
#[must_use]
pub fn normalize_rel_path_preserve_case(rel: &str) -> String {
    let mut s = rel.trim().replace('\\', "/");
    loop {
        if let Some(rest) = s.strip_prefix("./") {
            s = rest.to_string();
        } else if let Some(rest) = s.strip_prefix('/') {
            s = rest.to_string();
        } else {
            break;
        }
    }
    s
}

/// Resolves a relative path beneath `base` case-insensitively segment-by-segment.
///
/// Uses an O(1) exact-case fast path first before scanning directories on case-sensitive
/// filesystems (Linux ext4/btrfs), breaking multi-match ties deterministically.
#[must_use]
pub fn resolve_path_ci(base: &Path, rel: &str) -> Option<PathBuf> {
    let norm = normalize_rel_path_preserve_case(rel);
    if norm.is_empty() {
        return None;
    }
    let direct = base.join(&norm);
    if direct.exists() {
        return Some(direct);
    }
    let mut cur = base.to_path_buf();
    for seg in norm.split('/') {
        if seg.is_empty() || seg == "." {
            continue;
        }
        if seg == ".." {
            cur = cur.parent()?.to_path_buf();
            continue;
        }
        let exact = cur.join(seg);
        if exact.exists() {
            cur = exact;
            continue;
        }
        let Ok(rd) = fs::read_dir(&cur) else {
            return None;
        };
        let mut best: Option<(String, PathBuf)> = None;
        for ent in rd.flatten() {
            let name = ent.file_name().to_string_lossy().to_string();
            if name.eq_ignore_ascii_case(seg)
                && best.as_ref().is_none_or(|(prev, _)| name < *prev)
            {
                best = Some((name, ent.path()));
            }
        }
        cur = best?.1;
    }
    Some(cur)
}

/// Resolves all distinct on-disk paths matching `rel` case-insensitively beneath `base`
/// (e.g., both `RX_CONTENT/Tracks` and `RX_CONTENT/TRACKS` on case-sensitive Linux),
/// deduplicated by canonical path in deterministic sorted order.
#[must_use]
pub fn find_all_paths_ci(base: &Path, rel: &str) -> Vec<PathBuf> {
    let norm = normalize_rel_path_preserve_case(rel);
    if norm.is_empty() {
        return Vec::new();
    }
    let mut frontier = vec![base.to_path_buf()];
    for seg in norm.split('/') {
        if seg.is_empty() || seg == "." {
            continue;
        }
        let mut next = Vec::new();
        for cur in frontier {
            if seg == ".." {
                if let Some(parent) = cur.parent() {
                    next.push(parent.to_path_buf());
                }
                continue;
            }
            if let Ok(rd) = fs::read_dir(&cur) {
                let mut matches: Vec<PathBuf> = rd
                    .flatten()
                    .filter(|ent| ent.file_name().to_string_lossy().eq_ignore_ascii_case(seg))
                    .map(|ent| ent.path())
                    .collect();
                matches.sort();
                next.extend(matches);
            } else {
                let exact = cur.join(seg);
                if exact.exists() {
                    next.push(exact);
                }
            }
        }
        frontier = next;
        if frontier.is_empty() {
            break;
        }
    }
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::new();
    for p in frontier {
        let key = fs::canonicalize(&p).unwrap_or_else(|_| p.clone());
        if seen.insert(key) {
            out.push(p);
        }
    }
    out.sort();
    out
}

/// Appends `.{ext_no_dot}` to `stem_path` (safe even when `stem_path` itself contains dots)
/// and resolves the resulting filename case-insensitively inside its parent directory.
#[must_use]
pub fn resolve_with_ext_ci(stem_path: &Path, ext_no_dot: &str) -> Option<PathBuf> {
    let ext = ext_no_dot.trim_start_matches('.');
    let mut os = stem_path.as_os_str().to_os_string();
    os.push(".");
    os.push(ext);
    let direct = PathBuf::from(os);
    if direct.exists() {
        return Some(direct);
    }
    let parent = direct
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let target_name = direct.file_name()?.to_string_lossy().to_string();
    let Ok(rd) = fs::read_dir(parent) else {
        return None;
    };
    let mut best: Option<(String, PathBuf)> = None;
    for ent in rd.flatten() {
        let name = ent.file_name().to_string_lossy().to_string();
        if name.eq_ignore_ascii_case(&target_name)
            && best.as_ref().is_none_or(|(prev, _)| name < *prev)
        {
            best = Some((name, ent.path()));
        }
    }
    best.map(|(_, p)| p)
}

/// Replaces the final extension of `file_path` with `ext_no_dot` (preserving earlier dots in the
/// stem) and resolves the sibling file case-insensitively inside its parent directory.
#[must_use]
pub fn resolve_sibling_ext_ci(file_path: &Path, ext_no_dot: &str) -> Option<PathBuf> {
    let stem = file_path.with_extension("");
    resolve_with_ext_ci(&stem, ext_no_dot)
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

    #[test]
    fn stage1b2_l3_vfs_walks_parent_directory_rbz_archives() {
        use std::io::Write;
        let tmp = std::env::temp_dir().join(format!("rbr_stage1b2_l3_vfs_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("Maps")).expect("mkdir Maps");

        // Create `Maps/foo.rbz` containing member `foo/bar.txt` and `foo/override.txt`
        // (matching retail `Maps/track-10_O_textures.rbz` -> `track-10_O_textures/dry/...`).
        {
            let file = File::create(tmp.join("Maps/foo.rbz")).expect("create foo.rbz");
            let mut zw = zip::ZipWriter::new(file);
            let opts = zip::write::SimpleFileOptions::default()
                .compression_method(zip::CompressionMethod::Stored);
            zw.start_file("foo/bar.txt", opts).unwrap();
            zw.write_all(b"from_sub_rbz").unwrap();
            zw.start_file("foo/override.txt", opts).unwrap();
            zw.write_all(b"from_rbz").unwrap();
            zw.finish().unwrap();
        }
        // Loose file overrides the `.rbz` member.
        fs::create_dir_all(tmp.join("Maps/foo")).unwrap();
        fs::write(tmp.join("Maps/foo/override.txt"), b"from_loose").unwrap();

        let vfs = RbrVfs::open_game_root(&tmp).expect("open_game_root");
        assert!(vfs.exists("Maps/foo/bar.txt"), "parent-dir .rbz walk must locate Maps/foo/bar.txt");
        assert_eq!(vfs.read("Maps/foo/bar.txt").unwrap(), b"from_sub_rbz");
        assert_eq!(vfs.read("Maps/foo/override.txt").unwrap(), b"from_loose");

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn pre_playtest_fmt_ci_path_helpers_and_record_book_guards() {
        let tmp = std::env::temp_dir().join(format!("rbr_fmt_ci_helpers_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("Maps/SubDir")).unwrap();
        fs::write(tmp.join("Maps/SubDir/stage.v1.2.LBS"), b"lbs").unwrap();
        fs::write(tmp.join("Maps/SubDir/stage.v1.2.COL"), b"OC7R").unwrap();
        assert!(resolve_path_ci(&tmp, "maps\\subdir\\STAGE.V1.2.lbs").is_some());
        let lbs = resolve_path_ci(&tmp, "Maps/SubDir/stage.v1.2.lbs").unwrap();
        assert!(resolve_sibling_ext_ci(&lbs, "col").is_some());
        assert!(resolve_with_ext_ci(&tmp.join("Maps/SubDir/stage.v1.2"), "col").is_some());

        let mut book = crate::replay::StageRecordBook::default();
        assert!(!book.submit(crate::replay::StageRecord {
            stage_spec: "Maps/track-41_O".into(),
            best_time_s: f32::NAN,
            split1_s: None,
            split2_s: None,
            car_name: "XSARA".into(),
            replay_path: None,
        }));
        assert!(!book.submit(crate::replay::StageRecord {
            stage_spec: "Maps/track-41_O".into(),
            best_time_s: 0.0,
            split1_s: None,
            split2_s: None,
            car_name: "XSARA".into(),
            replay_path: None,
        }));
        assert!(book.get("Maps/track-41_O").is_none());
        let _ = fs::remove_dir_all(&tmp);
    }

    #[cfg(unix)]
    #[test]
    fn vfs_index_follows_acyclic_dir_symlinks_and_stops_symlink_cycles() {
        use std::os::unix::fs::symlink;
        let tmp = std::env::temp_dir().join(format!("rbr_vfs_symlink_guard_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        let root = tmp.join("game");
        let external_pack = tmp.join("external_pack");
        fs::create_dir_all(root.join("Physics")).unwrap();
        fs::create_dir_all(&external_pack).unwrap();
        fs::write(external_pack.join("common.lsp"), b"(\"Car\")").unwrap();

        // Legitimate acyclic directory symlink (e.g. shared car physics pack).
        symlink(&external_pack, root.join("Physics/c_xsara")).unwrap();
        // Adversarial cycle back to root.
        symlink(&root, root.join("Physics/loop_back")).unwrap();

        let vfs = RbrVfs::open_game_root(&root).expect("open_game_root must terminate on cycle");
        assert!(
            vfs.exists("Physics/c_xsara/common.lsp"),
            "acyclic directory symlink must be indexed"
        );
        assert_eq!(vfs.read("Physics/c_xsara/common.lsp").unwrap(), b"(\"Car\")");
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn regression_review_discover_styles_weather_parent_and_bare_cwd_ext_ci() {
        let tmp = std::env::temp_dir().join(format!("rbr_regrev_fmt_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("Maps/127-Loch Ard")).unwrap();
        // 1. Missing `Plugins/Pacenote/config/pacenotes/` still returns default `["Numeric"]`.
        assert_eq!(
            crate::pacenote::PaceNoteCatalog::discover_styles(&tmp),
            vec!["Numeric".to_string()]
        );
        // 2. Stage-local `TrackSettings127.ini` resolves even when `stage_stem` directory casing
        //    differs from disk (extensionless stem resolves parent dir case-insensitively).
        fs::write(
            tmp.join("Maps/127-Loch Ard/TrackSettings127.ini"),
            "[Track127_N_Clear_Dry]\nFogEnd = 432.0\n",
        )
        .unwrap();
        let preset = crate::ini::load_track_weather_preset(
            &tmp,
            "maps/127-loch ard/track-127_N",
            crate::ini::WeatherPresetKind::Clear,
            0.0,
        );
        assert!(
            (preset.fog_end - 432.0).abs() < 1e-3,
            "expected FogEnd=432.0 from mixed-case parent dir, got {}",
            preset.fog_end
        );
        // 3. Bare relative filename in CWD (`direct.parent() == ""`) resolves via `"."`.
        assert!(
            resolve_with_ext_ci(Path::new("CARGO"), "TOML").is_some(),
            "bare relative Cargo.toml in crate CWD must resolve case-insensitively"
        );
        let _ = fs::remove_dir_all(&tmp);
    }
}
