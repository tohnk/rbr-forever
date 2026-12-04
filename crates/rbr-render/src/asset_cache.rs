//! Bounded, thread-safe (`Send + Sync`), LRU-evicting cross-reload asset cache for decoded
//! RBR / RSF / BTB textures (DDS & pre-mipmapped RGBA8), ZIP central directories, stage
//! geometry (`.lbs`/`.lb2`, BTB metadata, `.x` meshes, `.xform` instance lists), car `.sgc`/`.ini`
//! files, `Scripts.rbz`, and `.sgs`/`.sga` characters.
//!
//! Design invariants:
//! - **Zero `unsafe`**, pure `std` synchronization with poison-safe `Mutex` access.
//! - **Never holds the lock across disk I/O, ZIP inflation, parsing, mip generation, or
//!   cooperative cancellation checks** — safe for concurrent `rbr-async-loader`,
//!   `rbr-turntable-loader`, and parallel `cargo test` execution.
//! - **Hard memory cap (`bytes_cached <= max_bytes`)** enforced via O(1) amortized LRU eviction
//!   on every insertion (any single entry exceeding `max_bytes` bypasses insertion cleanly).
//! - **Stale-asset-free keys:** every disk-backed key includes canonical path + `(len, mtime_nanos)`
//!   `FileStamp`, and only immutable source assets are cached — never baked `SceneData`, `TyreKind`,
//!   weather `Atmosphere`, or `dry`/`damp`/`wet` condition selections.

use std::collections::{HashMap, VecDeque};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock, PoisonError};
use std::time::UNIX_EPOCH;

use rbr_formats::btb::BtbStage;
use rbr_formats::dds::DdsImage;
use rbr_formats::ini::{IniDoc, TextureFilenameMap};
use rbr_formats::lbs::LbsStageGeometry;
use rbr_formats::scripts::ScriptsIndex;
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgc::SgcScene;
use rbr_formats::sgs::SgsCharacter;
use rbr_formats::xfile::XMesh;

use crate::scene::Rgba8MipLevel;

/// Default bounded asset-cache memory budget (`512 MiB`): comfortably holds one heavy BTB stage
/// (`~359 MiB` decoded DDS + mipmapped RGBA8 + `.x`/`.xform`), one classic stage (`~80 MiB`), and
/// multiple rally cars (`~12 MiB` each) simultaneously while strictly capping RAM across switches.
pub const DEFAULT_MAX_CACHE_BYTES: usize = 512 * 1024 * 1024;

/// Deterministic cross-reload asset-cache and GPU pipeline-reuse telemetry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LoadCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub evictions: u64,
    pub texture_hits: u64,
    pub texture_misses: u64,
    pub mesh_hits: u64,
    pub mesh_misses: u64,
    pub archive_index_hits: u64,
    pub archive_index_misses: u64,
    pub entries_cached: usize,
    pub bytes_cached: usize,
    pub max_bytes: usize,
    pub pipelines_compiled: u64,
    pub pipelines_reused: u64,
    pub scene_reloads: u64,
}

/// File-identity stamp `(byte length, modification time in ns since UNIX_EPOCH)` invalidating
/// cached entries automatically whenever an underlying file is modified or replaced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FileStamp {
    pub len: u64,
    pub modified_nanos: u128,
}

impl FileStamp {
    #[must_use]
    pub fn from_path(path: &Path) -> Option<Self> {
        let meta = fs::metadata(path).ok()?;
        if !meta.is_file() {
            return None;
        }
        let modified_nanos = meta
            .modified()
            .ok()
            .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map_or(0, |d| d.as_nanos());
        Some(Self {
            len: meta.len(),
            modified_nanos,
        })
    }
}

/// Pre-canonicalized file path + `FileStamp`, allowing loaders to stat an archive (`Objects.zip`,
/// `Textures.zip`, `*_textures.rbz`) once per stage load rather than once per member lookup.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct StampedPath {
    pub canon: PathBuf,
    pub stamp: FileStamp,
}

impl StampedPath {
    #[must_use]
    pub fn from_path(path: &Path) -> Option<Self> {
        let stamp = FileStamp::from_path(path)?;
        let canon = canonicalize_key(path);
        Some(Self { canon, stamp })
    }
}

/// Canonicalizes `path` for stable cross-call cache keys, falling back to `path.to_path_buf()`.
#[must_use]
pub fn canonicalize_key(path: &Path) -> PathBuf {
    fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf())
}

/// Decoded, zero-copy `Arc`-shared texture stored in [`AssetCache`].
#[derive(Debug, Clone)]
pub enum CachedTexture {
    Dds(Arc<DdsImage>),
    Rgba8Mips(Arc<[Rgba8MipLevel]>),
}

impl CachedTexture {
    #[must_use]
    fn approx_bytes(&self) -> usize {
        match self {
            Self::Dds(img) => estimate_dds_bytes(img),
            Self::Rgba8Mips(mips) => estimate_rgba8_mips_bytes(mips),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CacheCategory {
    Texture,
    Mesh,
    ArchiveIndex,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
enum CacheKey {
    LooseTexture {
        path: PathBuf,
        stamp: FileStamp,
    },
    ArchiveTexture {
        archive: PathBuf,
        stamp: FileStamp,
        entry: String,
    },
    ArchiveDir {
        archive: PathBuf,
        stamp: FileStamp,
    },
    TextureFilenameMap {
        path: PathBuf,
        stamp: FileStamp,
    },
    LbsStage {
        lbs_path: PathBuf,
        lbs_stamp: FileStamp,
        lb2: Option<(PathBuf, FileStamp)>,
    },
    BtbStageMeta {
        stage_dir: PathBuf,
        ini_stamps: Box<[Option<FileStamp>; 8]>,
    },
    BtbXMesh {
        source_path: PathBuf,
        stamp: FileStamp,
        entry: String,
    },
    BtbXforms {
        source_path: PathBuf,
        stamp: FileStamp,
        entry: String,
    },
    CarSgc {
        path: PathBuf,
        stamp: FileStamp,
    },
    IniDoc {
        path: PathBuf,
        stamp: FileStamp,
    },
    ScriptsIndex {
        path: PathBuf,
        stamp: FileStamp,
    },
    SgsCharacter {
        path: PathBuf,
        stamp: FileStamp,
    },
    SgaAnimation {
        path: PathBuf,
        stamp: FileStamp,
    },
}

#[derive(Clone)]
enum CacheValue {
    Texture(CachedTexture),
    ArchiveDir(Arc<[String]>),
    TexMap(Arc<TextureFilenameMap>),
    Lbs(Arc<LbsStageGeometry>),
    BtbMeta(Arc<BtbStage>),
    XMesh(Arc<XMesh>),
    Xforms(Arc<[[f32; 16]]>),
    Sgc(Arc<SgcScene>),
    Ini(Arc<IniDoc>),
    Scripts(Arc<ScriptsIndex>),
    Sgs(Arc<SgsCharacter>),
    Sga(Arc<SgaAnimation>),
}

struct CacheEntry {
    value: CacheValue,
    bytes: usize,
    last_tick: u64,
}

struct AssetCacheInner {
    max_bytes: usize,
    bytes_cached: usize,
    tick: u64,
    entries: HashMap<CacheKey, CacheEntry>,
    lru_queue: VecDeque<(u64, CacheKey)>,
    hits: u64,
    misses: u64,
    evictions: u64,
    texture_hits: u64,
    texture_misses: u64,
    mesh_hits: u64,
    mesh_misses: u64,
    archive_index_hits: u64,
    archive_index_misses: u64,
}

impl AssetCacheInner {
    fn new(max_bytes: usize) -> Self {
        Self {
            max_bytes,
            bytes_cached: 0,
            tick: 0,
            entries: HashMap::new(),
            lru_queue: VecDeque::new(),
            hits: 0,
            misses: 0,
            evictions: 0,
            texture_hits: 0,
            texture_misses: 0,
            mesh_hits: 0,
            mesh_misses: 0,
            archive_index_hits: 0,
            archive_index_misses: 0,
        }
    }

    fn bump_hit(&mut self, cat: CacheCategory) {
        self.hits += 1;
        match cat {
            CacheCategory::Texture => self.texture_hits += 1,
            CacheCategory::Mesh => self.mesh_hits += 1,
            CacheCategory::ArchiveIndex => self.archive_index_hits += 1,
        }
    }

    fn bump_miss(&mut self, cat: CacheCategory) {
        self.misses += 1;
        match cat {
            CacheCategory::Texture => self.texture_misses += 1,
            CacheCategory::Mesh => self.mesh_misses += 1,
            CacheCategory::ArchiveIndex => self.archive_index_misses += 1,
        }
    }

    fn get(&mut self, key: &CacheKey, cat: CacheCategory) -> Option<CacheValue> {
        if let Some(entry) = self.entries.get_mut(key) {
            self.tick = self.tick.wrapping_add(1);
            entry.last_tick = self.tick;
            let val = entry.value.clone();
            self.lru_queue.push_back((self.tick, key.clone()));
            self.bump_hit(cat);
            self.maybe_compact_lru();
            Some(val)
        } else {
            self.bump_miss(cat);
            None
        }
    }

    fn insert(&mut self, key: CacheKey, value: CacheValue, bytes: usize) {
        let entry_bytes = bytes.max(64);
        // Any single entry larger than `max_bytes` bypasses insertion so it never empties the cache.
        if entry_bytes > self.max_bytes {
            return;
        }
        if let Some(old) = self.entries.remove(&key) {
            self.bytes_cached = self.bytes_cached.saturating_sub(old.bytes);
        }
        while self.bytes_cached.saturating_add(entry_bytes) > self.max_bytes {
            let Some((q_tick, q_key)) = self.lru_queue.pop_front() else {
                // Defensive fallback if queue ever desynchronized: evict any live entry.
                let Some(any_key) = self.entries.keys().next().cloned() else {
                    break;
                };
                if let Some(removed) = self.entries.remove(&any_key) {
                    self.bytes_cached = self.bytes_cached.saturating_sub(removed.bytes);
                    self.evictions += 1;
                }
                continue;
            };
            let is_live = self
                .entries
                .get(&q_key)
                .is_some_and(|e| e.last_tick == q_tick);
            if is_live && let Some(removed) = self.entries.remove(&q_key) {
                self.bytes_cached = self.bytes_cached.saturating_sub(removed.bytes);
                self.evictions += 1;
            }
        }
        if self.bytes_cached.saturating_add(entry_bytes) > self.max_bytes {
            return;
        }
        self.tick = self.tick.wrapping_add(1);
        let tick = self.tick;
        self.entries.insert(
            key.clone(),
            CacheEntry {
                value,
                bytes: entry_bytes,
                last_tick: tick,
            },
        );
        self.bytes_cached += entry_bytes;
        self.lru_queue.push_back((tick, key));
        self.maybe_compact_lru();
    }

    fn maybe_compact_lru(&mut self) {
        if self.lru_queue.len() > self.entries.len().saturating_mul(4).saturating_add(512) {
            let mut live: Vec<(u64, CacheKey)> = self
                .entries
                .iter()
                .map(|(k, e)| (e.last_tick, k.clone()))
                .collect();
            live.sort_unstable_by_key(|(t, _)| *t);
            self.lru_queue = live.into_iter().collect();
        }
    }

    fn clear(&mut self) {
        self.entries.clear();
        self.lru_queue.clear();
        self.bytes_cached = 0;
    }

    fn reset_stats(&mut self) {
        self.hits = 0;
        self.misses = 0;
        self.evictions = 0;
        self.texture_hits = 0;
        self.texture_misses = 0;
        self.mesh_hits = 0;
        self.mesh_misses = 0;
        self.archive_index_hits = 0;
        self.archive_index_misses = 0;
    }

    fn stats(&self) -> LoadCacheStats {
        LoadCacheStats {
            hits: self.hits,
            misses: self.misses,
            evictions: self.evictions,
            texture_hits: self.texture_hits,
            texture_misses: self.texture_misses,
            mesh_hits: self.mesh_hits,
            mesh_misses: self.mesh_misses,
            archive_index_hits: self.archive_index_hits,
            archive_index_misses: self.archive_index_misses,
            entries_cached: self.entries.len(),
            bytes_cached: self.bytes_cached,
            max_bytes: self.max_bytes,
            pipelines_compiled: 0,
            pipelines_reused: 0,
            scene_reloads: 0,
        }
    }
}

/// Bounded, thread-safe (`Send + Sync`) cross-reload asset cache shared across stage, BTB, car,
/// marshal, and 3D turntable loaders.
#[derive(Clone)]
pub struct AssetCache {
    inner: Arc<Mutex<AssetCacheInner>>,
}

impl std::fmt::Debug for AssetCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.stats();
        f.debug_struct("AssetCache")
            .field("entries_cached", &s.entries_cached)
            .field("bytes_cached", &s.bytes_cached)
            .field("max_bytes", &s.max_bytes)
            .field("hits", &s.hits)
            .field("misses", &s.misses)
            .field("evictions", &s.evictions)
            .finish()
    }
}

impl Default for AssetCache {
    fn default() -> Self {
        Self::new(DEFAULT_MAX_CACHE_BYTES)
    }
}

/// Process-wide default [`AssetCache`] (`512 MiB`) backing the convenience `load_*` functions.
#[must_use]
pub fn global_asset_cache() -> &'static AssetCache {
    static GLOBAL: OnceLock<AssetCache> = OnceLock::new();
    GLOBAL.get_or_init(|| AssetCache::new(DEFAULT_MAX_CACHE_BYTES))
}

impl AssetCache {
    /// Creates an isolated bounded asset cache with capacity `max_bytes` bytes.
    #[must_use]
    pub fn new(max_bytes: usize) -> Self {
        Self {
            inner: Arc::new(Mutex::new(AssetCacheInner::new(max_bytes))),
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, AssetCacheInner> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Evicts all cached entries while preserving cumulative statistics.
    pub fn clear(&self) {
        self.lock().clear();
    }

    /// Resets hit/miss/eviction counters to zero without discarding cached entries.
    pub fn reset_stats(&self) {
        self.lock().reset_stats();
    }

    /// Returns a consistent snapshot of cache hit/miss/eviction counts and memory occupancy.
    #[must_use]
    pub fn stats(&self) -> LoadCacheStats {
        self.lock().stats()
    }

    // ---- Typed lock-free-I/O lookup/insert methods ----

    #[must_use]
    pub(crate) fn get_loose_texture(&self, path: &StampedPath) -> Option<CachedTexture> {
        let key = CacheKey::LooseTexture {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::Texture) {
            Some(CacheValue::Texture(t)) => Some(t),
            _ => None,
        }
    }

    pub(crate) fn insert_loose_texture(&self, path: &StampedPath, tex: CachedTexture) {
        let bytes = tex.approx_bytes();
        let key = CacheKey::LooseTexture {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Texture(tex), bytes);
    }

    #[must_use]
    pub(crate) fn get_archive_texture(
        &self,
        archive: &StampedPath,
        entry: &str,
    ) -> Option<CachedTexture> {
        let key = CacheKey::ArchiveTexture {
            archive: archive.canon.clone(),
            stamp: archive.stamp,
            entry: entry.to_string(),
        };
        match self.lock().get(&key, CacheCategory::Texture) {
            Some(CacheValue::Texture(t)) => Some(t),
            _ => None,
        }
    }

    pub(crate) fn insert_archive_texture(
        &self,
        archive: &StampedPath,
        entry: &str,
        tex: CachedTexture,
    ) {
        let bytes = tex.approx_bytes();
        let key = CacheKey::ArchiveTexture {
            archive: archive.canon.clone(),
            stamp: archive.stamp,
            entry: entry.to_string(),
        };
        self.lock().insert(key, CacheValue::Texture(tex), bytes);
    }

    #[must_use]
    pub(crate) fn get_archive_dir(&self, archive: &StampedPath) -> Option<Arc<[String]>> {
        let key = CacheKey::ArchiveDir {
            archive: archive.canon.clone(),
            stamp: archive.stamp,
        };
        match self.lock().get(&key, CacheCategory::ArchiveIndex) {
            Some(CacheValue::ArchiveDir(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_archive_dir(&self, archive: &StampedPath, entries: Arc<[String]>) {
        let bytes: usize = entries
            .iter()
            .map(|s| s.len() + std::mem::size_of::<String>())
            .sum::<usize>()
            + 64;
        let key = CacheKey::ArchiveDir {
            archive: archive.canon.clone(),
            stamp: archive.stamp,
        };
        self.lock()
            .insert(key, CacheValue::ArchiveDir(entries), bytes);
    }

    #[must_use]
    pub(crate) fn get_tex_map(&self, path: &StampedPath) -> Option<Arc<TextureFilenameMap>> {
        let key = CacheKey::TextureFilenameMap {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::ArchiveIndex) {
            Some(CacheValue::TexMap(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_tex_map(&self, path: &StampedPath, map: Arc<TextureFilenameMap>) {
        let bytes = (path.stamp.len as usize).saturating_mul(2).max(1024);
        let key = CacheKey::TextureFilenameMap {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::TexMap(map), bytes);
    }

    #[must_use]
    pub(crate) fn get_lbs(
        &self,
        lbs: &StampedPath,
        lb2: Option<&StampedPath>,
    ) -> Option<Arc<LbsStageGeometry>> {
        let key = CacheKey::LbsStage {
            lbs_path: lbs.canon.clone(),
            lbs_stamp: lbs.stamp,
            lb2: lb2.map(|p| (p.canon.clone(), p.stamp)),
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::Lbs(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_lbs(
        &self,
        lbs: &StampedPath,
        lb2: Option<&StampedPath>,
        stage: Arc<LbsStageGeometry>,
    ) {
        let bytes = estimate_lbs_bytes(&stage, lbs.stamp.len, lb2.map_or(0, |p| p.stamp.len));
        let key = CacheKey::LbsStage {
            lbs_path: lbs.canon.clone(),
            lbs_stamp: lbs.stamp,
            lb2: lb2.map(|p| (p.canon.clone(), p.stamp)),
        };
        self.lock().insert(key, CacheValue::Lbs(stage), bytes);
    }

    #[must_use]
    pub(crate) fn btb_meta_stamps(stage_dir: &Path) -> (PathBuf, [Option<FileStamp>; 8]) {
        const FILES: [&str; 8] = [
            "objectlist.ini",
            "materials.ini",
            "settings.ini",
            "spawn.ini",
            "driveline.ini",
            "pacenotes.ini",
            "mat.ini",
            "trackinfo.ini",
        ];
        let canon = canonicalize_key(stage_dir);
        let stamps = FILES.map(|f| FileStamp::from_path(&canon.join(f)));
        (canon, stamps)
    }

    #[must_use]
    pub(crate) fn get_btb_meta(
        &self,
        stage_dir: &Path,
        ini_stamps: [Option<FileStamp>; 8],
    ) -> Option<Arc<BtbStage>> {
        let key = CacheKey::BtbStageMeta {
            stage_dir: stage_dir.to_path_buf(),
            ini_stamps: Box::new(ini_stamps),
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::BtbMeta(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_btb_meta(
        &self,
        stage_dir: &Path,
        ini_stamps: [Option<FileStamp>; 8],
        stage: Arc<BtbStage>,
    ) {
        let bytes = estimate_btb_meta_bytes(&stage);
        let key = CacheKey::BtbStageMeta {
            stage_dir: stage_dir.to_path_buf(),
            ini_stamps: Box::new(ini_stamps),
        };
        self.lock().insert(key, CacheValue::BtbMeta(stage), bytes);
    }

    #[must_use]
    pub(crate) fn get_btb_xmesh(
        &self,
        source: &StampedPath,
        entry: &str,
    ) -> Option<Arc<XMesh>> {
        let key = CacheKey::BtbXMesh {
            source_path: source.canon.clone(),
            stamp: source.stamp,
            entry: entry.to_string(),
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::XMesh(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_btb_xmesh(
        &self,
        source: &StampedPath,
        entry: &str,
        mesh: Arc<XMesh>,
    ) {
        let bytes = estimate_xmesh_bytes(&mesh);
        let key = CacheKey::BtbXMesh {
            source_path: source.canon.clone(),
            stamp: source.stamp,
            entry: entry.to_string(),
        };
        self.lock().insert(key, CacheValue::XMesh(mesh), bytes);
    }

    #[must_use]
    pub(crate) fn get_btb_xforms(
        &self,
        source: &StampedPath,
        entry: &str,
    ) -> Option<Arc<[[f32; 16]]>> {
        let key = CacheKey::BtbXforms {
            source_path: source.canon.clone(),
            stamp: source.stamp,
            entry: entry.to_string(),
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::Xforms(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_btb_xforms(
        &self,
        source: &StampedPath,
        entry: &str,
        xforms: Arc<[[f32; 16]]>,
    ) {
        let bytes = xforms.len().saturating_mul(64).saturating_add(64);
        let key = CacheKey::BtbXforms {
            source_path: source.canon.clone(),
            stamp: source.stamp,
            entry: entry.to_string(),
        };
        self.lock().insert(key, CacheValue::Xforms(xforms), bytes);
    }

    #[must_use]
    pub(crate) fn get_car_sgc(&self, path: &StampedPath) -> Option<Arc<SgcScene>> {
        let key = CacheKey::CarSgc {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::Sgc(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_car_sgc(&self, path: &StampedPath, scene: Arc<SgcScene>) {
        let bytes = estimate_sgc_bytes(&scene, path.stamp.len);
        let key = CacheKey::CarSgc {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Sgc(scene), bytes);
    }

    #[must_use]
    pub(crate) fn get_ini_doc(&self, path: &StampedPath) -> Option<Arc<IniDoc>> {
        let key = CacheKey::IniDoc {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::ArchiveIndex) {
            Some(CacheValue::Ini(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_ini_doc(&self, path: &StampedPath, doc: Arc<IniDoc>) {
        let bytes = (path.stamp.len as usize).saturating_mul(2).max(256);
        let key = CacheKey::IniDoc {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Ini(doc), bytes);
    }

    #[must_use]
    pub(crate) fn get_scripts_index(&self, path: &StampedPath) -> Option<Arc<ScriptsIndex>> {
        let key = CacheKey::ScriptsIndex {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::ArchiveIndex) {
            Some(CacheValue::Scripts(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_scripts_index(&self, path: &StampedPath, idx: Arc<ScriptsIndex>) {
        let bytes = (path.stamp.len as usize).saturating_mul(2).max(4096);
        let key = CacheKey::ScriptsIndex {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Scripts(idx), bytes);
    }

    #[must_use]
    pub(crate) fn get_sgs(&self, path: &StampedPath) -> Option<Arc<SgsCharacter>> {
        let key = CacheKey::SgsCharacter {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::Sgs(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_sgs(&self, path: &StampedPath, ch: Arc<SgsCharacter>) {
        let bytes = estimate_sgs_bytes(&ch, path.stamp.len);
        let key = CacheKey::SgsCharacter {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Sgs(ch), bytes);
    }

    #[must_use]
    pub(crate) fn get_sga(&self, path: &StampedPath) -> Option<Arc<SgaAnimation>> {
        let key = CacheKey::SgaAnimation {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        match self.lock().get(&key, CacheCategory::Mesh) {
            Some(CacheValue::Sga(v)) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn insert_sga(&self, path: &StampedPath, anim: Arc<SgaAnimation>) {
        let bytes = (path.stamp.len as usize)
            .saturating_mul(2)
            .max(anim.tracks.len().saturating_mul(256))
            .max(256);
        let key = CacheKey::SgaAnimation {
            path: path.canon.clone(),
            stamp: path.stamp,
        };
        self.lock().insert(key, CacheValue::Sga(anim), bytes);
    }
}

fn estimate_dds_bytes(img: &DdsImage) -> usize {
    img.mips
        .iter()
        .map(|m| m.data.len())
        .sum::<usize>()
        .saturating_add(128)
}

fn estimate_rgba8_mips_bytes(mips: &[Rgba8MipLevel]) -> usize {
    mips.iter()
        .map(|m| m.data.len())
        .sum::<usize>()
        .saturating_add(128)
}

fn estimate_xmesh_bytes(mesh: &XMesh) -> usize {
    mesh.positions.len().saturating_mul(12)
        + mesh.normals.len().saturating_mul(12)
        + mesh.uv0.len().saturating_mul(32)
        + mesh.triangles.len().saturating_mul(12)
        + mesh.tri_materials.len().saturating_mul(4)
        + mesh.materials.len().saturating_mul(64)
        + 256
}

fn estimate_lbs_bytes(stage: &LbsStageGeometry, lbs_file_len: u64, lb2_file_len: u64) -> usize {
    let mut sum = 1024usize;
    for blk in &stage.geom_blocks {
        for s in blk.streams.iter().flatten() {
            sum = sum
                .saturating_add(s.vertices.len().saturating_mul(56))
                .saturating_add(s.indices.len().saturating_mul(2));
        }
    }
    for m in &stage.object_meshes {
        sum = sum
            .saturating_add(m.vertices.len().saturating_mul(56))
            .saturating_add(m.indices.len().saturating_mul(2));
    }
    for io in &stage.interactive_objects {
        for m in &io.meshes {
            sum = sum
                .saturating_add(m.vertices.len().saturating_mul(56))
                .saturating_add(m.indices.len().saturating_mul(2));
        }
    }
    let file_hint = (lbs_file_len.saturating_add(lb2_file_len)) as usize;
    sum.max(file_hint)
}

fn estimate_btb_meta_bytes(stage: &BtbStage) -> usize {
    stage
        .objects
        .len()
        .saturating_mul(192)
        .saturating_add(stage.materials.len().saturating_mul(256))
        .saturating_add(stage.driveline.len().saturating_mul(48))
        .saturating_add(stage.mat_maps.len().saturating_mul(256))
        .saturating_add(4096)
}

fn estimate_sgc_bytes(scene: &SgcScene, file_len: u64) -> usize {
    let mut sum = 512usize;
    for m in &scene.meshes {
        sum = sum
            .saturating_add(m.positions.len().saturating_mul(48))
            .saturating_add(m.indices.len().saturating_mul(2));
    }
    sum.max(file_len as usize)
}

fn estimate_sgs_bytes(ch: &SgsCharacter, file_len: u64) -> usize {
    let mut sum = 512usize;
    for m in &ch.meshes {
        sum = sum
            .saturating_add(m.positions.len().saturating_mul(64))
            .saturating_add(m.indices.len().saturating_mul(2));
    }
    sum.max(file_len as usize)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::build_rgba8_mip_chain;

    fn make_rgba_tex(w: u32, h: u32, fill: u8) -> CachedTexture {
        let data = vec![fill; (w as usize) * (h as usize) * 4];
        CachedTexture::Rgba8Mips(build_rgba8_mip_chain(w, h, data).into())
    }

    #[test]
    fn asset_cache_file_stamp_invalidation_lru_eviction_and_oversized_bypass() {
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_asset_cache_unit_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp_dir);
        fs::create_dir_all(&tmp_dir).expect("create temp dir");

        let p1 = tmp_dir.join("tex_a.bin");
        let p2 = tmp_dir.join("tex_b.bin");
        let p3 = tmp_dir.join("tex_c.bin");
        fs::write(&p1, b"version-1").expect("write p1");
        fs::write(&p2, b"file-two").expect("write p2");
        fs::write(&p3, b"file-three").expect("write p3");

        let sp1 = StampedPath::from_path(&p1).expect("stamp p1");
        let sp2 = StampedPath::from_path(&p2).expect("stamp p2");
        let sp3 = StampedPath::from_path(&p3).expect("stamp p3");

        // Each 32x32 RGBA8 mip chain is ~5.5 KB; budget of 12 KB holds 2 entries, evicts on 3rd.
        let cache = AssetCache::new(12 * 1024);
        assert!(cache.get_loose_texture(&sp1).is_none());
        cache.insert_loose_texture(&sp1, make_rgba_tex(32, 32, 11));
        assert!(cache.get_loose_texture(&sp1).is_some());

        // Touch p2, then re-touch p1 so p2 becomes least-recently-used.
        cache.insert_loose_texture(&sp2, make_rgba_tex(32, 32, 22));
        assert!(cache.get_loose_texture(&sp1).is_some());

        // Insert p3 -> must evict LRU (p2) while keeping p1 and obeying hard cap.
        cache.insert_loose_texture(&sp3, make_rgba_tex(32, 32, 33));
        let s = cache.stats();
        assert!(s.evictions >= 1, "expected LRU eviction, stats={s:?}");
        assert!(s.bytes_cached <= s.max_bytes);
        assert!(cache.get_loose_texture(&sp1).is_some(), "MRU entry p1 must remain");
        assert!(cache.get_loose_texture(&sp2).is_none(), "LRU entry p2 must be evicted");

        // Oversized single entry (128x128 mip chain ~87 KB > 12 KB cap) must bypass insert without
        // clearing existing entries.
        let before_entries = cache.stats().entries_cached;
        let big_path = tmp_dir.join("big.bin");
        fs::write(&big_path, b"big").expect("write big");
        let sp_big = StampedPath::from_path(&big_path).expect("stamp big");
        cache.insert_loose_texture(&sp_big, make_rgba_tex(128, 128, 99));
        assert_eq!(cache.stats().entries_cached, before_entries);
        assert!(cache.stats().bytes_cached <= cache.stats().max_bytes);
        assert!(cache.get_loose_texture(&sp_big).is_none());

        // FileStamp invalidation: modifying file length forces a new StampedPath -> cache miss.
        fs::write(&p1, b"version-2-longer-payload").expect("rewrite p1");
        let sp1_mod = StampedPath::from_path(&p1).expect("re-stamp p1");
        assert_ne!(sp1.stamp, sp1_mod.stamp);
        assert!(
            cache.get_loose_texture(&sp1_mod).is_none(),
            "modified file must not serve stale cached texture"
        );

        cache.reset_stats();
        let reset = cache.stats();
        assert_eq!(reset.hits, 0);
        assert_eq!(reset.misses, 0);
        assert_eq!(reset.evictions, 0);
        assert!(reset.entries_cached > 0);

        cache.clear();
        assert_eq!(cache.stats().entries_cached, 0);
        assert_eq!(cache.stats().bytes_cached, 0);

        let _ = fs::remove_dir_all(&tmp_dir);
    }
}
