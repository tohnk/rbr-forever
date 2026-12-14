//! BTB / `rbr_rx.dll` stage container & INI metadata parser (`RX_CONTENT/Tracks/<stage>/`).
//!
//! Independently derived from `Plugins/rbr_rx.dll` (`RXTRACK::LoadTrack` `0x1001fff0`,
//! `LoadMaterials` `0x1001d7e0`, `LoadGeometry` `0x1001eaa0`, `LoadEvents` `0x1001fc30`,
//! `LoadDriveLine` `0x1001f5c0`, `LoadSpawn` `0x1001f350`, `ColSplit` `0x10022c10`,
//! `LoadGeometry/col` `0x10022770`, and `mat.ini` loader `0x100218c0`):
//! - `track.ini`: stage display name, physics class (`tarmac`/`gravel`/`snow`), length, author
//! - `settings.ini`: `sunDirection`
//! - `spawn.ini`: Y-up start position (`m12, m13, m14`) and yaw (`angleZ`) matching `.lbs` `StartLocation`
//! - `driveline.ini`: `[DRIVELINE]` `K0..K{n-1}` 8-float rows `(x, y, z, tx, ty, tz, dist, flag)` in RH Z-up
//! - `pacenotes.ini`: `[PACENOTES]` `[P0..P{n-1}]` `(type, distance, flag)` identical to `.dls` triggers
//! - `materials.ini`: `[MATERIALS]` shaders (`BTB_Diffuse`, `BTB_DiffuseVertLerp`, `Transparent`), diffuse & secondary texture paths
//! - `mat.ini`: `[MAPS]` `[MAP0..N-1]` texture basename -> `16×16` RBR physics surface material IDs (`data0..data15`)
//! - `objectlist.ini`: `[OBJECTS]` `[Object_0..N-1]` linking `.x` meshes, `.xform` instance lists, LODs, and `CollisionModel` (`0` = static collision)

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use zip::ZipArchive;

use crate::dls::{DlsCalloutNote, DlsControlNote, DlsStageMarkers, DlsTriggerEntry};
use crate::ini::IniDoc;
use crate::lbs::LbsDrivelinePoint;
use crate::{FormatError, Result};

/// Provenance of [`BtbTrackInfo::physics`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BtbPhysicsSource {
    /// `[INFO].physics` was present and non-empty in a readable `track.ini`.
    Explicit,
    /// `track.ini` was absent, or lacked `[INFO]` / a non-empty `physics` key (defaulted to `"gravel"`).
    #[default]
    DefaultFallback,
    /// `track.ini` existed on disk but could not be read.
    Unreadable,
}

/// `[INFO]` metadata from `track.ini`.
#[derive(Debug, Clone, Default)]
pub struct BtbTrackInfo {
    pub name: String,
    pub physics: String,
    pub physics_source: BtbPhysicsSource,
    pub length_km: f32,
    pub author: String,
    pub comment: String,
    pub splashscreen: String,
}

/// `[SPAWN]` start pose from `spawn.ini` (`rbr_rx.dll!0x1001f350`).
#[derive(Debug, Clone, Copy)]
pub struct BtbSpawn {
    /// Start position in Y-up render space (`m12, m13, m14`).
    pub position_render: [f32; 3],
    /// Start heading yaw in radians (`angleZ`; forward = `(sin(yaw), 0, cos(yaw))`).
    pub yaw_rad: f32,
}

impl Default for BtbSpawn {
    fn default() -> Self {
        Self {
            position_render: [0.0, 0.0, 0.0],
            yaw_rad: 0.0,
        }
    }
}

/// One material definition from `materials.ini` (`rbr_rx.dll!0x1001d7e0` and
/// `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx`).
#[derive(Debug, Clone)]
pub struct BtbMaterial {
    pub name: String,
    pub effect_name: String,
    pub technique_name: String,
    /// Lowercased basename of `diffuseTexture` (e.g. `"texturabareyo_b.dds"`).
    pub diffuse_basename: String,
    /// Optional lowercased basename of `secondDiffuseTexture` (for `*VertLerp` variants).
    pub second_diffuse_basename: Option<String>,
    /// Optional lowercased basename of `normalTexture` / `bumpTexture` (`BTB_DiffuseBump*`).
    pub normal_basename: Option<String>,
    /// Optional lowercased basename of `specularTexture` (`BTB_Diffuse*Specular*`).
    pub specular_basename: Option<String>,
    /// Optional lowercased basename of `multiplierTexture` / `multiplyTexture` (`BTB_DiffuseMultiplyAdd*`).
    pub multiplier_basename: Option<String>,
    /// Optional lowercased basename of `additiveTexture` / `addTexture` (`BTB_DiffuseMultiplyAdd*`).
    pub additive_basename: Option<String>,
    /// Linear RGB ambient color from `ambient` in `materials.ini` (`rbr_rx.dll!0x10015890`,
    /// default `[0.4, 0.4, 0.4]` matching all 517 shipped BTB entries).
    pub ambient: [f32; 3],
    /// Linear RGB specular tint from `SpecularColor` (default `[0.5, 0.5, 0.5]`).
    pub specular_color: [f32; 3],
    /// Blinn-Phong specular exponent from `SpecularPower` (default `8.0`).
    pub specular_power: f32,
    pub is_transparent: bool,
    pub is_up_normal: bool,
    pub is_vert_lerp: bool,
    pub has_bump: bool,
    pub has_specular: bool,
    pub is_multiply_add: bool,
    pub is_sky: bool,
}

/// One `16×16` RBR surface material ID tile from `mat.ini` (`rbr_rx.dll!0x100218c0`).
#[derive(Debug, Clone)]
pub struct BtbMatMap {
    /// Lowercased texture basename (`[MAPn] texture=...`).
    pub texture_basename: String,
    /// `grid[row][col]` RBR physics material ID (`0..=255`).
    pub grid: [[u8; 16]; 16],
}

impl BtbMatMap {
    /// Samples the `16×16` material tile at texture coordinates `(u, v)`.
    #[must_use]
    pub fn sample_uv(&self, u: f32, v: f32) -> u8 {
        let u_wrap = u.rem_euclid(1.0);
        let v_wrap = v.rem_euclid(1.0);
        let col = ((u_wrap * 16.0).floor() as usize).min(15);
        let row = ((v_wrap * 16.0).floor() as usize).min(15);
        self.grid[row][col]
    }
}

/// One object placement entry from `objectlist.ini` (`rbr_rx.dll!0x100183e0`).
#[derive(Debug, Clone)]
pub struct BtbObjectDef {
    pub name: String,
    /// Mesh file stem inside `Objects.zip` / `Objects/` (without `.x`).
    pub file_stem: String,
    /// Transform file stem inside `Objects.zip` / `Objects/` (without `.xform`).
    pub xform_stem: String,
    pub clone_count: usize,
    pub lod_in: f32,
    pub lod_out: f32,
    pub visible: bool,
    pub draw_instanced: bool,
    /// Parsed from required `ShadowCaster` key (`rbr_rx.dll!0x100184bc..0x100184ea`, `[obj+0x60]`).
    pub shadow_caster: bool,
    /// `0` = static collision mesh (`col.cpp!0x10022770`), `-1` = visual-only,
    /// `1` = dynamic/knockable KSH prop, `2` = static solid KSH obstacle (`WriteKSH` `0x1001dee0`).
    pub collision_model: i32,
    pub col_box: Option<[f32; 3]>,
}

/// Complete parsed metadata for a BTB / `rbr_rx.dll` stage directory.
#[derive(Debug, Clone)]
pub struct BtbStage {
    pub dir: PathBuf,
    pub info: BtbTrackInfo,
    pub sun_dir: [f32; 3],
    pub spawn: BtbSpawn,
    pub driveline: Vec<LbsDrivelinePoint>,
    pub stage_markers: Option<DlsStageMarkers>,
    pub callout_notes: Vec<DlsCalloutNote>,
    /// `PaceNote.dll` dynamic callout control notes (`0x0fea`/`0x0feb`/`0x0ff5`/`0x0ff6`, `D1-1`).
    pub control_notes: Vec<DlsControlNote>,
    /// Lowercased material key -> [`BtbMaterial`].
    pub materials: HashMap<String, BtbMaterial>,
    /// Lowercased texture basename -> [`BtbMatMap`] (`16×16` surface IDs).
    pub mat_maps: HashMap<String, BtbMatMap>,
    pub objects: Vec<BtbObjectDef>,
}

/// Returns `true` if `path` is a BTB/RX stage folder (`objectlist.ini` + `materials.ini`).
#[must_use]
pub fn is_btb_stage_dir(path: &Path) -> bool {
    path.is_dir()
        && crate::vfs::resolve_path_ci(path, "objectlist.ini").is_some_and(|p| p.is_file())
        && crate::vfs::resolve_path_ci(path, "materials.ini").is_some_and(|p| p.is_file())
}

/// Resolves a user-supplied BTB stage identifier (path or folder name under `RX_CONTENT/Tracks/`).
#[must_use]
pub fn resolve_btb_stage_dir(game_root: &Path, stage_spec: &str) -> Option<PathBuf> {
    let cleaned = stage_spec.trim().replace('\\', "/");
    let direct_abs = PathBuf::from(&cleaned);
    if is_btb_stage_dir(&direct_abs) {
        return Some(direct_abs);
    }
    if let Some(under_root) = crate::vfs::resolve_path_ci(game_root, &cleaned)
        && is_btb_stage_dir(&under_root)
    {
        return Some(under_root);
    }
    for tracks_dir in crate::vfs::find_all_paths_ci(game_root, "RX_CONTENT/Tracks") {
        if let Some(cand) = crate::vfs::resolve_path_ci(&tracks_dir, &cleaned)
            && is_btb_stage_dir(&cand)
        {
            return Some(cand);
        }
    }
    None
}

impl BtbStage {
    /// Loads all INI metadata, driveline, pacenotes, materials, surface maps, and object list
    /// from a BTB/RX stage directory.
    pub fn load_metadata(dir: &Path) -> Result<Self> {
        if !is_btb_stage_dir(dir) {
            return Err(FormatError::InvalidData {
                context: "btb",
                detail: format!("not a valid BTB stage directory: {}", dir.display()),
            });
        }
        for req in [
            "objectlist.ini",
            "materials.ini",
            "settings.ini",
            "spawn.ini",
            "driveline.ini",
            "pacenotes.ini",
            "mat.ini",
        ] {
            if let Some(p) = crate::vfs::resolve_path_ci(dir, req)
                && fs::symlink_metadata(&p).is_ok()
                && !fs::metadata(&p).is_ok_and(|m| m.is_file())
            {
                return Err(FormatError::InvalidData {
                    context: "btb",
                    detail: format!("non-regular BTB metadata file: {}", p.display()),
                });
            }
        }

        let info = load_track_info(dir);
        let sun_dir = load_sun_dir(dir);
        let spawn = load_spawn(dir);
        let driveline = load_driveline(dir);
        let (stage_markers, callout_notes, control_notes) = load_pacenotes(dir);
        let materials = load_materials(dir)?;
        let mat_maps = load_mat_maps(dir);
        let objects = load_objectlist(dir)?;

        Ok(Self {
            dir: dir.to_path_buf(),
            info,
            sun_dir,
            spawn,
            driveline,
            stage_markers,
            callout_notes,
            control_notes,
            materials,
            mat_maps,
            objects,
        })
    }

    /// Looks up a material definition by `.x` `TextureFilename` key (case-insensitive, normalized slashes).
    #[must_use]
    pub fn material(&self, key: &str) -> Option<&BtbMaterial> {
        let norm = normalize_mat_key(key);
        self.materials.get(&norm)
    }

    /// Looks up the `16×16` physics surface material tile for a material key.
    #[must_use]
    pub fn mat_map_for_material(&self, key: &str) -> Option<&BtbMatMap> {
        let mat = self.material(key)?;
        self.mat_maps.get(&mat.diffuse_basename)
    }

    /// Opens an indexed asset reader over `Objects.zip` (plus loose `Objects/` fallback).
    pub fn open_objects_archive(&self) -> Result<BtbZipBundle> {
        let zip_p = crate::vfs::resolve_path_ci(&self.dir, "Objects.zip")
            .unwrap_or_else(|| self.dir.join("Objects.zip"));
        let loose_p = crate::vfs::resolve_path_ci(&self.dir, "Objects")
            .unwrap_or_else(|| self.dir.join("Objects"));
        BtbZipBundle::open(&zip_p, &loose_p)
    }

    /// Opens an indexed asset reader over `Textures.zip` (plus loose `Textures/` fallback).
    pub fn open_textures_archive(&self) -> Result<BtbZipBundle> {
        let zip_p = crate::vfs::resolve_path_ci(&self.dir, "Textures.zip")
            .unwrap_or_else(|| self.dir.join("Textures.zip"));
        let loose_p = crate::vfs::resolve_path_ci(&self.dir, "Textures")
            .unwrap_or_else(|| self.dir.join("Textures"));
        BtbZipBundle::open(&zip_p, &loose_p)
    }
}

/// Case-insensitive reader over a BTB `.zip` archive (`Objects.zip` / `Textures.zip`) with loose
/// directory fallback.
pub struct BtbZipBundle {
    zip_path: Option<PathBuf>,
    zip: Option<ZipArchive<fs::File>>,
    by_basename: HashMap<String, String>,
    loose_dir: PathBuf,
}

impl BtbZipBundle {
    pub fn open(zip_path: &Path, loose_dir: &Path) -> Result<Self> {
        Self::open_with_cached_entries(zip_path, loose_dir, None)
    }

    /// Opens a BTB bundle using an optional pre-cached central-directory entry list.
    ///
    /// When `cached_entries` is `Some` and `zip_path` exists, the ZIP file handle is opened lazily
    /// only if a caller actually reads an entry (zero ZIP opens on 100%-warm asset-cache reloads).
    pub fn open_with_cached_entries(
        zip_path: &Path,
        loose_dir: &Path,
        cached_entries: Option<&[String]>,
    ) -> Result<Self> {
        let mut by_basename = HashMap::new();
        let has_zip = zip_path.is_file();
        let (stored_zip_path, zip) = if has_zip {
            if let Some(entries) = cached_entries {
                by_basename.reserve(entries.len());
                for full in entries {
                    let base = basename_lower(full);
                    by_basename.entry(base).or_insert_with(|| full.clone());
                }
                (Some(zip_path.to_path_buf()), None)
            } else {
                let file = fs::File::open(zip_path)?;
                let archive = ZipArchive::new(file)?;
                by_basename.reserve(archive.len());
                // Zero-seek central directory scan (`file_names()` reads only the parsed in-RAM CD).
                for name in archive.file_names() {
                    if name.ends_with('/') || name.ends_with('\\') {
                        continue;
                    }
                    let base = basename_lower(name);
                    by_basename.entry(base).or_insert_with(|| name.to_string());
                }
                (Some(zip_path.to_path_buf()), Some(archive))
            }
        } else {
            (None, None)
        };
        Ok(Self {
            zip_path: stored_zip_path,
            zip,
            by_basename,
            loose_dir: loose_dir.to_path_buf(),
        })
    }

    /// Returns the backing `.zip` archive path, if present on disk.
    #[must_use]
    pub fn zip_path(&self) -> Option<&Path> {
        self.zip_path.as_deref()
    }

    /// Returns the loose fallback directory (`Objects/` or `Textures/`).
    #[must_use]
    pub fn loose_dir(&self) -> &Path {
        &self.loose_dir
    }

    /// Returns all indexed non-directory archive entry names (suitable for central-directory caching).
    #[must_use]
    pub fn entry_names(&self) -> Vec<String> {
        self.by_basename.values().cloned().collect()
    }

    /// Resolves a basename (case-insensitive) to its exact member name inside the `.zip` archive.
    #[must_use]
    pub fn resolve_entry_name(&self, name: &str) -> Option<&str> {
        let key = basename_lower(name);
        self.by_basename.get(&key).map(String::as_str)
    }

    /// Resolves a relative path or basename (case-insensitive, normalizing `\`) to a loose file
    /// under `loose_dir`, if present.
    #[must_use]
    pub fn resolve_loose_path(&self, name: &str) -> Option<PathBuf> {
        let norm = name.trim().replace('\\', "/");
        if let Some(p) = crate::vfs::resolve_path_ci(&self.loose_dir, &norm)
            && p.is_file()
        {
            return Some(p);
        }
        let key = basename_lower(&norm);
        if let Ok(rd) = fs::read_dir(&self.loose_dir) {
            for entry in rd.flatten() {
                if entry
                    .file_name()
                    .to_string_lossy()
                    .eq_ignore_ascii_case(&key)
                {
                    let p = entry.path();
                    if p.is_file() {
                        return Some(p);
                    }
                }
            }
        }
        None
    }

    fn ensure_zip_open(&mut self) -> Option<&mut ZipArchive<fs::File>> {
        if self.zip.is_none()
            && let Some(path) = self.zip_path.as_ref()
            && let Ok(file) = fs::File::open(path)
            && let Ok(archive) = ZipArchive::new(file)
        {
            self.zip = Some(archive);
        }
        self.zip.as_mut()
    }

    /// Reads an already-resolved archive member by exact entry name, opening the `.zip` lazily.
    pub fn read_archive_entry(&mut self, entry_name: &str) -> Option<Vec<u8>> {
        let zip = self.ensure_zip_open()?;
        let mut f = zip.by_name(entry_name).ok()?;
        let sz = f.size();
        crate::vfs::read_zip_entry_bounded(
            &mut f,
            sz,
            crate::vfs::MAX_ZIP_MEMBER_BYTES,
            entry_name,
        )
        .ok()
    }

    /// Reads a file by basename (e.g. `"t_0_s0_sm0.x"` or `"texturabareyo_b.dds"`).
    pub fn read_by_basename(&mut self, name: &str) -> Option<Vec<u8>> {
        let key = basename_lower(name);
        if let Some(entry_name) = self.by_basename.get(&key).cloned()
            && let Some(buf) = self.read_archive_entry(&entry_name)
        {
            return Some(buf);
        }
        // Loose folder fallback (case-insensitive).
        let path = self.resolve_loose_path(name)?;
        fs::read(path).ok()
    }

    #[must_use]
    pub fn entry_count(&self) -> usize {
        self.by_basename.len()
    }
}

/// Parses a finite float tolerating European comma decimal separators (e.g. `"1129,923"` or
/// `"-0,15"` in BTB INIs). Rejects `NaN`, `±inf`, leading/trailing commas, and mixed `'.'`/`','`.
///
/// Provenance: rbr_rx_dll:0x10008060, rbr_rx_dll:0x10008bc0
fn parse_btb_f32(raw: &str) -> Option<f32> {
    let trimmed = raw.trim().trim_matches('"').trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Ok(v) = trimmed.parse::<f32>() {
        return v.is_finite().then_some(v);
    }
    if trimmed.contains('.') {
        return None;
    }
    let bytes = trimmed.as_bytes();
    let mut comma_idx: Option<usize> = None;
    for (idx, &b) in bytes.iter().enumerate() {
        if b == b',' {
            if comma_idx.is_some() {
                return None;
            }
            comma_idx = Some(idx);
        }
    }
    let idx = comma_idx?;
    if idx == 0
        || idx + 1 >= bytes.len()
        || !bytes[idx - 1].is_ascii_digit()
        || !bytes[idx + 1].is_ascii_digit()
    {
        return None;
    }
    let mut normalized = String::with_capacity(trimmed.len());
    normalized.push_str(&trimmed[..idx]);
    normalized.push('.');
    normalized.push_str(&trimmed[idx + 1..]);
    normalized.parse::<f32>().ok().filter(|v| v.is_finite())
}

fn strip_outer_and_trailing_comma(raw: &str) -> Option<&str> {
    let s = raw.trim().trim_matches('"').trim();
    if s.is_empty() || s.starts_with(',') {
        return None;
    }
    let s = s.strip_suffix(',').map_or(s, str::trim_end);
    if s.is_empty() || s.ends_with(',') {
        return None;
    }
    Some(s)
}

/// Splits a dot-decimal tuple (`s.contains('.')`) on `ws+` or `ws* ',' ws*`, rejecting empty
/// tokens such as `",,"` or `", ,"`.
fn split_dot_decimal_tokens(s: &str) -> Option<Vec<&str>> {
    let bytes = s.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    let mut tokens = Vec::new();
    while i < n {
        let start = i;
        while i < n && !bytes[i].is_ascii_whitespace() && bytes[i] != b',' {
            i += 1;
        }
        if i == start {
            return None;
        }
        tokens.push(&s[start..i]);
        while i < n && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i == n {
            break;
        }
        if bytes[i] == b',' {
            i += 1;
            while i < n && bytes[i].is_ascii_whitespace() {
                i += 1;
            }
            if i == n || bytes[i] == b',' {
                return None;
            }
        }
    }
    (!tokens.is_empty()).then_some(tokens)
}

/// Splits a dot-free tuple (`!s.contains('.')`) strictly on whitespace-containing separators
/// (`ws+`, `',' ws+`, `ws+ ',' ws*`), rejecting empty chunks or adjacent separator commas.
fn split_dot_free_chunks(s: &str) -> Option<Vec<&str>> {
    let mut chunks: Vec<&str> = Vec::new();
    let mut prev_ended_with_comma = false;
    for mut piece in s.split_ascii_whitespace() {
        if piece == "," {
            if chunks.is_empty() || prev_ended_with_comma {
                return None;
            }
            prev_ended_with_comma = true;
            continue;
        }
        if let Some(rest) = piece.strip_prefix(',') {
            if chunks.is_empty() || prev_ended_with_comma {
                return None;
            }
            piece = rest;
        }
        prev_ended_with_comma = false;
        if let Some(rest) = piece.strip_suffix(',') {
            piece = rest;
            prev_ended_with_comma = true;
        }
        if piece.is_empty() || piece.starts_with(',') || piece.ends_with(',') {
            return None;
        }
        chunks.push(piece);
    }
    if prev_ended_with_comma || chunks.is_empty() {
        return None;
    }
    Some(chunks)
}

fn is_valid_eu_int(p: &str) -> bool {
    let digits = p
        .strip_prefix('+')
        .or_else(|| p.strip_prefix('-'))
        .unwrap_or(p);
    !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit())
}

fn is_valid_eu_frac(p: &str) -> bool {
    let bytes = p.as_bytes();
    if bytes.is_empty() || !bytes[0].is_ascii_digit() {
        return false;
    }
    let mut i = 0usize;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i == bytes.len() {
        return true;
    }
    if bytes[i] != b'e' && bytes[i] != b'E' {
        return false;
    }
    i += 1;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        i += 1;
    }
    i < bytes.len() && bytes[i..].iter().all(u8::is_ascii_digit)
}

fn parse_bare_dot_free_float(p: &str) -> Option<f32> {
    let rest = p
        .strip_prefix('+')
        .or_else(|| p.strip_prefix('-'))
        .unwrap_or(p);
    if !is_valid_eu_frac(rest) {
        return None;
    }
    p.parse::<f32>().ok().filter(|v| v.is_finite())
}

fn parse_eu_decimal_pair(int_part: &str, frac_part: &str) -> Option<f32> {
    if !is_valid_eu_int(int_part) || !is_valid_eu_frac(frac_part) {
        return None;
    }
    let mut buf = String::with_capacity(int_part.len() + 1 + frac_part.len());
    buf.push_str(int_part);
    buf.push('.');
    buf.push_str(frac_part);
    buf.parse::<f32>().ok().filter(|v| v.is_finite())
}

enum DotFreeMatch {
    None,
    Unique(Vec<f32>),
    Ambiguous,
}

/// Pure-grammar bounded enumerator (`k <= 4`) over dot-free whitespace-separated chunks.
/// Each chunk must emit `>= 1` component (either a 1-part bare float or a 2-part European
/// `int,frac` decimal); stops immediately upon finding a second valid parse (`Ambiguous`).
fn count_dot_free_exact_k(chunks: &[&str], k: usize) -> DotFreeMatch {
    if chunks.is_empty() || chunks.len() > k {
        return DotFreeMatch::None;
    }
    let mut chunk_parts: Vec<Vec<&str>> = Vec::with_capacity(chunks.len());
    let mut total_subparts = 0usize;
    for &chunk in chunks {
        let parts: Vec<&str> = chunk.split(',').collect();
        if parts.is_empty() || parts.iter().any(|p| p.is_empty()) {
            return DotFreeMatch::None;
        }
        total_subparts += parts.len();
        chunk_parts.push(parts);
    }
    if total_subparts < k || total_subparts > 2 * k {
        return DotFreeMatch::None;
    }

    let mut suffix_subparts = vec![0usize; chunk_parts.len() + 1];
    for idx in (0..chunk_parts.len()).rev() {
        suffix_subparts[idx] = suffix_subparts[idx + 1] + chunk_parts[idx].len();
    }

    struct DotFreeSearch<'a> {
        chunk_parts: &'a [Vec<&'a str>],
        suffix_subparts: &'a [usize],
        k: usize,
        current: Vec<f32>,
        found: Option<Vec<f32>>,
        ambiguous: bool,
    }

    impl DotFreeSearch<'_> {
        fn dfs(&mut self, ci: usize, pi: usize) {
            if self.ambiguous {
                return;
            }
            if ci == self.chunk_parts.len() {
                if self.current.len() == self.k {
                    if self.found.is_some() {
                        self.ambiguous = true;
                    } else {
                        self.found = Some(self.current.clone());
                    }
                }
                return;
            }
            let parts = &self.chunk_parts[ci];
            if pi == parts.len() {
                self.dfs(ci + 1, 0);
                return;
            }
            let rem_comps = self.k - self.current.len();
            let rem_subparts = (parts.len() - pi) + self.suffix_subparts[ci + 1];
            let rem_chunks = self.chunk_parts.len() - ci;
            let min_comps = rem_chunks.max(rem_subparts.div_ceil(2));
            if rem_comps < min_comps || rem_comps > rem_subparts {
                return;
            }
            if let Some(v) = parse_bare_dot_free_float(parts[pi]) {
                self.current.push(v);
                self.dfs(ci, pi + 1);
                self.current.pop();
                if self.ambiguous {
                    return;
                }
            }
            if pi + 1 < parts.len()
                && let Some(v) = parse_eu_decimal_pair(parts[pi], parts[pi + 1])
            {
                self.current.push(v);
                self.dfs(ci, pi + 2);
                self.current.pop();
            }
        }
    }

    let mut search = DotFreeSearch {
        chunk_parts: &chunk_parts,
        suffix_subparts: &suffix_subparts,
        k,
        current: Vec::with_capacity(k),
        found: None,
        ambiguous: false,
    };
    search.dfs(0, 0);

    if search.ambiguous {
        DotFreeMatch::Ambiguous
    } else if let Some(v) = search.found {
        DotFreeMatch::Unique(v)
    } else {
        DotFreeMatch::None
    }
}

/// Parses a 3-component BTB vector such as `colBox=0,15, 1, 0,15` (European comma decimals
/// separated by `", "`), spaceless unambiguous European decimals (`0,15,1,25,0,15` or
/// `-0,15,-1,-0,15`), or dot decimals (`0.15,1.0,0.15`, `0.5 2.0 0.5`). Fails closed (`None`)
/// on non-finite, malformed, extra-token, or genuinely ambiguous spaceless inputs (`0,15,1,0,15`).
///
/// Provenance: rbr_rx_dll:0x10008060, rbr_rx_dll:0x10008bc0, rbr_rx_dll:0x100183e0, rbr_rx_dll:0x1001dee0
fn parse_btb_vec3(raw: &str) -> Option<[f32; 3]> {
    let s = strip_outer_and_trailing_comma(raw)?;
    if s.contains('.') {
        let tokens = split_dot_decimal_tokens(s)?;
        if tokens.len() != 3 {
            return None;
        }
        let mut out = [0.0f32; 3];
        for (dst, tok) in out.iter_mut().zip(tokens) {
            *dst = tok.parse::<f32>().ok().filter(|v| v.is_finite())?;
        }
        return Some(out);
    }
    let chunks = split_dot_free_chunks(s)?;
    match count_dot_free_exact_k(&chunks, 3) {
        DotFreeMatch::Unique(vals) => Some([vals[0], vals[1], vals[2]]),
        DotFreeMatch::None | DotFreeMatch::Ambiguous => None,
    }
}

fn parse_btb_driveline_row(raw: &str) -> Option<[f32; 7]> {
    let s = strip_outer_and_trailing_comma(raw)?;
    if s.contains('.') {
        let tokens = split_dot_decimal_tokens(s)?;
        if tokens.len() != 7 && tokens.len() != 8 {
            return None;
        }
        let mut out = [0.0f32; 7];
        for (idx, tok) in tokens.iter().enumerate() {
            let v = tok.parse::<f32>().ok().filter(|v| v.is_finite())?;
            if idx < 7 {
                out[idx] = v;
            }
        }
        return Some(out);
    }
    let chunks = split_dot_free_chunks(s)?;
    if chunks.len() == 7 || chunks.len() == 8 {
        let mut out = [0.0f32; 7];
        for (idx, chunk) in chunks.iter().enumerate() {
            let v = parse_btb_f32(chunk)?;
            if idx < 7 {
                out[idx] = v;
            }
        }
        return Some(out);
    }
    if chunks.len() == 1 {
        let parts: Vec<&str> = chunks[0].split(',').collect();
        if parts.len() == 7 || parts.len() == 8 {
            let mut out = [0.0f32; 7];
            for (idx, part) in parts.iter().enumerate() {
                let v = parse_bare_dot_free_float(part)?;
                if idx < 7 {
                    out[idx] = v;
                }
            }
            return Some(out);
        }
    }
    None
}

/// Extracts the lowercased final filename component from either Windows or POSIX paths.
#[must_use]
pub fn basename_lower(path: &str) -> String {
    path.trim()
        .trim_matches('"')
        .rsplit(['\\', '/'])
        .next()
        .unwrap_or("")
        .to_ascii_lowercase()
}

fn normalize_mat_key(key: &str) -> String {
    key.trim()
        .trim_matches('"')
        .replace('/', "\\")
        .to_ascii_lowercase()
}

/// Loads BTB track info from `track.ini` (`rbr_rx_dll:0x10007920`).
///
/// Provenance: rbr_rx_dll:0x10007920
/// Resolves a BTB stage's authored `track.ini` `splashscreen` image path (`A6-O1-5`) inside
/// `<game_root>/RX_CONTENT/Tracks/<stage>/`, rejecting empty values or path traversal.
#[must_use]
pub fn resolve_btb_splashscreen_path(game_root: &Path, stage_spec: &str) -> Option<PathBuf> {
    let dir = resolve_btb_stage_dir(game_root, stage_spec)?;
    let info = load_track_info(&dir);
    let raw = info.splashscreen.trim();
    if raw.is_empty() {
        return None;
    }
    let norm = raw.replace('\\', "/");
    let rel = Path::new(&norm);
    if rel.is_absolute()
        || rel
            .components()
            .any(|c| matches!(c, std::path::Component::ParentDir | std::path::Component::RootDir | std::path::Component::Prefix(_)))
    {
        return None;
    }
    crate::vfs::resolve_path_ci(&dir, &norm)
}

fn load_track_info(dir: &Path) -> BtbTrackInfo {
    let fallback_name = dir
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("BTB Stage")
        .to_string();
    let track_ini_path = crate::vfs::resolve_path_ci(dir, "track.ini")
        .unwrap_or_else(|| dir.join("track.ini"));
    let exists = fs::symlink_metadata(&track_ini_path).is_ok();
    if exists && !fs::metadata(&track_ini_path).is_ok_and(|m| m.is_file()) {
        return BtbTrackInfo {
            name: fallback_name,
            physics: "gravel".to_string(),
            physics_source: BtbPhysicsSource::Unreadable,
            ..Default::default()
        };
    }
    let bytes = match fs::read(&track_ini_path) {
        Ok(b) => b,
        Err(_) => {
            return BtbTrackInfo {
                name: fallback_name,
                physics: "gravel".to_string(),
                physics_source: if exists {
                    BtbPhysicsSource::Unreadable
                } else {
                    BtbPhysicsSource::DefaultFallback
                },
                ..Default::default()
            };
        }
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let Some(sec) = doc.section("INFO") else {
        return BtbTrackInfo {
            name: fallback_name,
            physics: "gravel".to_string(),
            physics_source: BtbPhysicsSource::DefaultFallback,
            ..Default::default()
        };
    };
    let (physics, physics_source) = match sec
        .get_unquoted("physics")
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        Some(raw) => (raw.to_ascii_lowercase(), BtbPhysicsSource::Explicit),
        None => ("gravel".to_string(), BtbPhysicsSource::DefaultFallback),
    };
    BtbTrackInfo {
        name: sec
            .get_unquoted("name")
            .filter(|s| !s.is_empty())
            .map_or(fallback_name, str::to_string),
        physics,
        physics_source,
        length_km: sec.get_unquoted("length").and_then(parse_btb_f32).unwrap_or(0.0),
        author: sec.get_unquoted("author").unwrap_or("").to_string(),
        comment: sec.get_unquoted("comment").unwrap_or("").to_string(),
        splashscreen: sec.get_unquoted("splashscreen").unwrap_or("").to_string(),
    }
}

fn load_sun_dir(dir: &Path) -> [f32; 3] {
    let default = [0.6, 0.72, 0.35];
    let Ok(bytes) = fs::read(
        crate::vfs::resolve_path_ci(dir, "settings.ini")
            .unwrap_or_else(|| dir.join("settings.ini")),
    ) else {
        return default;
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let Some(sec) = doc.section("SETTINGS") else {
        return default;
    };
    let Some(raw) = sec.get_unquoted("sunDirection") else {
        return default;
    };
    if let Some(nums) = parse_btb_vec3(raw) {
        let nx = f64::from(nums[0]);
        let ny = f64::from(nums[1]);
        let nz = f64::from(nums[2]);
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len.is_finite() && len > 1e-4 {
            // Point toward the sun (positive Y up).
            let mut v = [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32];
            if v[1] < 0.0 {
                v = [-v[0], -v[1], -v[2]];
            }
            return v;
        }
    }
    default
}

fn load_spawn(dir: &Path) -> BtbSpawn {
    let Ok(bytes) = fs::read(
        crate::vfs::resolve_path_ci(dir, "spawn.ini")
            .unwrap_or_else(|| dir.join("spawn.ini")),
    ) else {
        return BtbSpawn::default();
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let Some(sec) = doc.section("SPAWN") else {
        return BtbSpawn::default();
    };
    let x = sec.get_unquoted("m12").and_then(parse_btb_f32).unwrap_or(0.0);
    let y = sec.get_unquoted("m13").and_then(parse_btb_f32).unwrap_or(0.0);
    let z = sec.get_unquoted("m14").and_then(parse_btb_f32).unwrap_or(0.0);
    let yaw = sec
        .get_unquoted("angleZ")
        .and_then(parse_btb_f32)
        .unwrap_or(0.0);
    BtbSpawn {
        position_render: [x, y, z],
        yaw_rad: yaw,
    }
}

fn parse_canonical_index(rest: &str) -> Option<usize> {
    if rest.is_empty()
        || !rest.bytes().all(|b| b.is_ascii_digit())
        || (rest != "0" && rest.starts_with('0'))
    {
        return None;
    }
    rest.parse::<usize>().ok()
}

/// Loads ONLY `driveline.ini` and stage timing markers from `pacenotes.ini` for a BTB stage
/// directory without parsing `materials.ini`, `mat.ini`, or `objectlist.ini`.
#[must_use]
pub fn load_btb_driveline_and_markers(
    stage_dir: &Path,
) -> (Vec<LbsDrivelinePoint>, Option<DlsStageMarkers>) {
    let driveline = load_driveline(stage_dir);
    let (markers, _, _) = load_pacenotes(stage_dir);
    (driveline, markers)
}

fn load_driveline(dir: &Path) -> Vec<LbsDrivelinePoint> {
    let Ok(bytes) = fs::read(
        crate::vfs::resolve_path_ci(dir, "driveline.ini")
            .unwrap_or_else(|| dir.join("driveline.ini")),
    ) else {
        return Vec::new();
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let Some(sec) = doc.section("DRIVELINE") else {
        return Vec::new();
    };
    let count = sec
        .get_unquoted("count")
        .and_then(|s| s.trim().parse::<usize>().ok())
        .unwrap_or(0);
    let mut indexed: Vec<(usize, &str)> = sec
        .iter()
        .filter_map(|(k, v)| {
            let rest = k.strip_prefix('K').or_else(|| k.strip_prefix('k'))?;
            let idx = parse_canonical_index(rest)?;
            (idx < count).then_some((idx, v.trim().trim_matches('"')))
        })
        .collect();
    indexed.sort_by_key(|(i, _)| *i);
    let mut pts = Vec::with_capacity(indexed.len());
    for (_, val) in indexed {
        if let Some(nums) = parse_btb_driveline_row(val) {
            pts.push(LbsDrivelinePoint {
                position: [nums[0], nums[1], nums[2]],
                tangent: [nums[3], nums[4], nums[5]],
                distance: nums[6],
            });
        }
    }
    pts
}

fn load_pacenotes(
    dir: &Path,
) -> (Option<DlsStageMarkers>, Vec<DlsCalloutNote>, Vec<DlsControlNote>) {
    let Ok(bytes) = fs::read(
        crate::vfs::resolve_path_ci(dir, "pacenotes.ini")
            .unwrap_or_else(|| dir.join("pacenotes.ini")),
    ) else {
        return (None, Vec::new(), Vec::new());
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let count = doc
        .section("PACENOTES")
        .and_then(|s| s.get_unquoted("count"))
        .and_then(|s| s.trim().parse::<usize>().ok())
        .unwrap_or(0);

    let mut start_m = None;
    let mut finish_m = None;
    let mut stop_m = None;
    let mut splits = Vec::new();
    let mut callouts = Vec::new();
    let mut control_notes = Vec::new();

    let mut indexed_secs: Vec<(usize, &crate::ini::IniSection)> = doc
        .sections()
        .filter_map(|sec| {
            let rest = sec
                .name
                .strip_prefix('P')
                .or_else(|| sec.name.strip_prefix('p'))?;
            let idx = parse_canonical_index(rest)?;
            (idx < count).then_some((idx, sec))
        })
        .collect();
    indexed_secs.sort_by_key(|(i, _)| *i);

    for (_, sec) in indexed_secs {
        let Some(raw_type) = sec
            .get_unquoted("type")
            .and_then(|s| s.trim().parse::<u32>().ok())
        else {
            continue;
        };
        let flags = sec
            .get_unquoted("flag")
            .and_then(|s| s.trim().parse::<u32>().ok())
            .unwrap_or(0);
        let Some(dist) = sec.get_unquoted("distance").and_then(parse_btb_f32) else {
            continue;
        };
        if !dist.is_finite() {
            continue;
        }
        let trig = DlsTriggerEntry {
            field0: raw_type,
            field1: flags,
            field2: dist.to_bits(),
        };
        let id = trig.note_id();
        // Capture PaceNote.dll dynamic control notes (`0x0fea`/`0x0feb`/`0x0ff5`/`0x0ff6`, `D1-1`),
        // skipping other metadata IDs (`0x0fec..=0x0fff`).
        if let Some(cn) = trig.as_control_note() {
            control_notes.push(cn);
            continue;
        }
        if crate::pacenote::is_non_callout_metadata_id(id) {
            continue;
        }
        match id {
            21 => start_m = Some(dist),
            22 => {
                finish_m = Some(dist);
                callouts.push(DlsCalloutNote {
                    note_id: id,
                    flags: crate::pacenote::flags::sanitize_callout_flags(flags),
                    distance_m: dist,
                });
            }
            23 => splits.push(dist),
            24 => stop_m = Some(dist),
            13 => {}
            _ => callouts.push(DlsCalloutNote {
                note_id: id,
                flags: crate::pacenote::flags::sanitize_callout_flags(flags),
                distance_m: dist,
            }),
        }
    }

    splits.sort_by(f32::total_cmp);
    callouts.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
    control_notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));

    let markers = finish_m.map(|fin| DlsStageMarkers {
        start_m: start_m.unwrap_or(0.0),
        split1_m: splits.first().copied(),
        split2_m: splits.get(1).copied(),
        finish_m: fin,
        stop_control_m: stop_m,
    });
    (markers, callouts, control_notes)
}

fn parse_btb_color3(raw: &str) -> Option<[f32; 3]> {
    // Supports dot-decimal tuples (`0.5 0.5 0.5 1.0`, `0.5, 0.5, 0.5`), comma-decimal
    // whitespace-separated (`0,5 0,5 0,5`, `0,5 ,0,6 ,0,7`), and spaceless 6/8-part European
    // comma-decimal RGB/RGBA (`0,8627451,0,8627451,0,8627451`, `0,4,0,4,0,4,1,0`).
    let s = strip_outer_and_trailing_comma(raw)?;
    let vals: Vec<f32> = if s.contains('.') {
        let tokens = split_dot_decimal_tokens(s)?;
        if tokens.len() != 3 && tokens.len() != 4 {
            return None;
        }
        let mut parsed = Vec::with_capacity(tokens.len());
        for tok in tokens {
            parsed.push(tok.parse::<f32>().ok().filter(|v| v.is_finite())?);
        }
        parsed
    } else {
        let chunks = split_dot_free_chunks(s)?;
        if chunks.len() == 3 || chunks.len() == 4 {
            match count_dot_free_exact_k(&chunks, chunks.len()) {
                DotFreeMatch::Unique(v) => v,
                DotFreeMatch::None | DotFreeMatch::Ambiguous => return None,
            }
        } else if chunks.len() == 1 {
            let comma_parts = chunks[0].split(',').count();
            if comma_parts == 6 {
                match count_dot_free_exact_k(&chunks, 3) {
                    DotFreeMatch::Unique(v) => v,
                    DotFreeMatch::None | DotFreeMatch::Ambiguous => return None,
                }
            } else if comma_parts == 8 {
                match count_dot_free_exact_k(&chunks, 4) {
                    DotFreeMatch::Unique(v) => v,
                    DotFreeMatch::None | DotFreeMatch::Ambiguous => return None,
                }
            } else {
                match (
                    count_dot_free_exact_k(&chunks, 3),
                    count_dot_free_exact_k(&chunks, 4),
                ) {
                    (DotFreeMatch::Unique(v), DotFreeMatch::None)
                    | (DotFreeMatch::None, DotFreeMatch::Unique(v)) => v,
                    _ => return None,
                }
            }
        } else {
            match (
                count_dot_free_exact_k(&chunks, 3),
                count_dot_free_exact_k(&chunks, 4),
            ) {
                (DotFreeMatch::Unique(v), DotFreeMatch::None)
                | (DotFreeMatch::None, DotFreeMatch::Unique(v)) => v,
                _ => return None,
            }
        }
    };
    Some([
        vals[0].clamp(0.0, 2.0),
        vals[1].clamp(0.0, 2.0),
        vals[2].clamp(0.0, 2.0),
    ])
}

/// Parses a BTB `materials.ini` document into normalized material records covering all 10
/// `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx` shaders (`rbr_rx.dll!0x1001d7e0`).
///
/// Provenance: rbr_rx_dll:0x1001d7e0
#[must_use]
pub fn parse_materials_ini_str(input: &str) -> HashMap<String, BtbMaterial> {
    let doc = IniDoc::parse_str(input);
    parse_materials_doc(&doc)
}

fn load_materials(dir: &Path) -> Result<HashMap<String, BtbMaterial>> {
    let bytes = fs::read(
        crate::vfs::resolve_path_ci(dir, "materials.ini")
            .unwrap_or_else(|| dir.join("materials.ini")),
    )?;
    let doc = IniDoc::parse_bytes(&bytes);
    Ok(parse_materials_doc(&doc))
}

fn parse_materials_doc(doc: &IniDoc) -> HashMap<String, BtbMaterial> {
    let mut out = HashMap::new();

    for sec in doc.sections() {
        if sec.name.eq_ignore_ascii_case("MATERIALS") {
            continue;
        }
        let effect = sec
            .get_unquoted("effectName")
            .unwrap_or("BTB_Diffuse")
            .trim()
            .to_string();
        let technique = sec
            .get_unquoted("techniqueName")
            .unwrap_or("Default")
            .trim()
            .to_string();
        let diff_base = sec
            .get_unquoted("diffuseTexture")
            .map(basename_lower)
            .unwrap_or_default();
        let second_base = sec
            .get_unquoted("secondDiffuseTexture")
            .map(basename_lower)
            .filter(|s| !s.is_empty());
        let normal_base = sec
            .get_unquoted("normalTexture")
            .or_else(|| sec.get_unquoted("bumpTexture"))
            .map(basename_lower)
            .filter(|s| !s.is_empty());
        let specular_base = sec
            .get_unquoted("specularTexture")
            .map(basename_lower)
            .filter(|s| !s.is_empty());
        let multiplier_base = sec
            .get_unquoted("multiplierTexture")
            .or_else(|| sec.get_unquoted("multiplyTexture"))
            .map(basename_lower)
            .filter(|s| !s.is_empty());
        let additive_base = sec
            .get_unquoted("additiveTexture")
            .or_else(|| sec.get_unquoted("addTexture"))
            .map(basename_lower)
            .filter(|s| !s.is_empty());
        let ambient = sec
            .get_unquoted("ambient")
            .and_then(parse_btb_color3)
            .unwrap_or([0.4, 0.4, 0.4]);
        let specular_color = sec
            .get_unquoted("SpecularColor")
            .and_then(parse_btb_color3)
            .unwrap_or([0.5, 0.5, 0.5]);
        let specular_power = sec
            .get_unquoted("SpecularPower")
            .and_then(parse_btb_f32)
            .unwrap_or(8.0)
            .clamp(1.0, 128.0);

        let eff_low = effect.to_ascii_lowercase();
        let tech_low = technique.to_ascii_lowercase();
        let mat = BtbMaterial {
            name: sec.name.clone(),
            effect_name: effect,
            technique_name: technique,
            diffuse_basename: diff_base,
            second_diffuse_basename: second_base,
            normal_basename: normal_base,
            specular_basename: specular_base,
            multiplier_basename: multiplier_base,
            additive_basename: additive_base,
            ambient,
            specular_color,
            specular_power,
            is_transparent: tech_low.contains("transparent") || tech_low.contains("alpha"),
            is_up_normal: tech_low.ends_with("up") || tech_low.ends_with("upinstanced"),
            is_vert_lerp: eff_low.contains("vertlerp"),
            has_bump: eff_low.contains("bump"),
            has_specular: eff_low.contains("specular"),
            is_multiply_add: eff_low.contains("multiplyadd"),
            is_sky: eff_low == "btb_sky",
        };
        out.insert(normalize_mat_key(&sec.name), mat);
    }

    out
}

/// Loads BTB `matmaps.ini` surface bindings (`rbr_rx_dll:0x10021fa0`, `0x100218c0`).
///
/// Provenance: rbr_rx_dll:0x10021fa0, rbr_rx_dll:0x100218c0
fn load_mat_maps(dir: &Path) -> HashMap<String, BtbMatMap> {
    let Ok(bytes) = fs::read(
        crate::vfs::resolve_path_ci(dir, "mat.ini").unwrap_or_else(|| dir.join("mat.ini")),
    ) else {
        return HashMap::new();
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let count = doc
        .section("MAPS")
        .and_then(|s| s.get_unquoted("count"))
        .and_then(|s| s.trim().parse::<usize>().ok())
        .unwrap_or(0);

    let mut indexed_maps: Vec<(usize, &crate::ini::IniSection)> = doc
        .sections()
        .filter_map(|sec| {
            let low = sec.name.to_ascii_lowercase();
            let rest = low.strip_prefix("map")?;
            let idx = parse_canonical_index(rest)?;
            (idx < count).then_some((idx, sec))
        })
        .collect();
    indexed_maps.sort_by_key(|(i, _)| *i);

    let mut maps = HashMap::with_capacity(indexed_maps.len());
    for (_, sec) in indexed_maps {
        let tex_base = sec
            .get_unquoted("texture")
            .map(basename_lower)
            .unwrap_or_default();
        if tex_base.is_empty() {
            continue;
        }
        let mut grid = [[0u8; 16]; 16];
        for (row, row_cells) in grid.iter_mut().enumerate() {
            let key = format!("data{row}");
            if let Some(line) = sec.get_unquoted(&key) {
                for (col, tok) in line.split_whitespace().take(16).enumerate() {
                    // Handle missing-newline quirks such as `69[MAP1]` like C `atoi`.
                    let digits: String = tok.chars().take_while(char::is_ascii_digit).collect();
                    if let Ok(id) = digits.parse::<u8>() {
                        row_cells[col] = id;
                    }
                }
            }
        }
        // First matching `[MAPn]` wins per `rbr_rx.dll!0x10021fa0`.
        maps.entry(tex_base.clone()).or_insert(BtbMatMap {
            texture_basename: tex_base,
            grid,
        });
    }
    maps
}

fn load_objectlist(dir: &Path) -> Result<Vec<BtbObjectDef>> {
    let bytes = fs::read(
        crate::vfs::resolve_path_ci(dir, "objectlist.ini")
            .unwrap_or_else(|| dir.join("objectlist.ini")),
    )?;
    let doc = IniDoc::parse_bytes(&bytes);
    let count = doc
        .section("OBJECTS")
        .and_then(|s| s.get_unquoted("count"))
        .and_then(|s| s.trim().parse::<usize>().ok())
        .unwrap_or(0);

    let mut indexed_objs: Vec<(usize, &crate::ini::IniSection)> = doc
        .sections()
        .filter_map(|sec| {
            let low = sec.name.to_ascii_lowercase();
            let rest = low.strip_prefix("object_")?;
            let idx = parse_canonical_index(rest)?;
            (idx < count).then_some((idx, sec))
        })
        .collect();
    indexed_objs.sort_by_key(|(i, _)| *i);

    let parse_rx_atoi = |raw: &str| -> i32 {
        let s = raw.trim_start_matches(|c: char| c.is_ascii_whitespace());
        let b = s.as_bytes();
        let mut i = 0;
        let mut neg = false;
        if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
            neg = b[i] == b'-';
            i += 1;
        }
        let mut acc: i64 = 0;
        let mut any = false;
        while i < b.len() && b[i].is_ascii_digit() {
            any = true;
            acc = acc.saturating_mul(10).saturating_add(i64::from(b[i] - b'0'));
            i += 1;
        }
        if !any {
            return 0;
        }
        let signed = if neg { acc.saturating_neg() } else { acc };
        signed.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
    };

    let mut out = Vec::with_capacity(indexed_objs.len());
    for (i, sec) in indexed_objs {
        let sec_name = format!("Object_{i}");
        // Exact `rbr_rx.dll!0x10018434..0x10018622` (`A1-O1-5`): `CollisionModel`, `Visible`,
        // `DrawInstanced`, `ShadowCaster`, `file`, and `xform` are ALL required (returning `false`
        // and skipping the object entry if any is missing); integer fields parse via C `atoi`
        // (`0x10008a40` -> `0x10033d28`). `Moveable` is absent from `rbr_rx.dll`.
        let Some(collision_model) = sec.get_unquoted("CollisionModel").map(parse_rx_atoi) else {
            continue;
        };
        let Some(visible) = sec.get_unquoted("Visible").map(|s| parse_rx_atoi(s) != 0) else {
            continue;
        };
        let Some(draw_instanced) = sec
            .get_unquoted("DrawInstanced")
            .map(|s| parse_rx_atoi(s) != 0)
        else {
            continue;
        };
        let Some(shadow_caster) = sec
            .get_unquoted("ShadowCaster")
            .map(|s| parse_rx_atoi(s) != 0)
        else {
            continue;
        };
        let Some(file_stem) = sec.get_unquoted("file").map(str::to_string) else {
            continue;
        };
        let Some(xform_stem) = sec.get_unquoted("xform").map(str::to_string) else {
            continue;
        };
        let clone_count = sec
            .get_unquoted("cloneCount")
            .map(|s| parse_rx_atoi(s).max(0) as usize)
            .unwrap_or(1);
        let lod_in = sec.get_unquoted("LODIn").and_then(parse_btb_f32).unwrap_or(0.0);
        // `rbr_rx.dll!0x100183e0` (`0x10018573..0x1001859c`): missing `LODOut` defaults to
        // `LODOut^2 = [0x10052cdc] = 1_000_000.0f` (`1_000.0` m).
        let lod_out = sec
            .get_unquoted("LODOut")
            .and_then(parse_btb_f32)
            .unwrap_or(1_000.0);
        let col_box = sec.get_unquoted("colBox").and_then(parse_btb_vec3);

        out.push(BtbObjectDef {
            name: sec_name,
            file_stem,
            xform_stem,
            clone_count,
            lod_in,
            lod_out,
            visible,
            draw_instanced,
            shadow_caster,
            collision_model,
            col_box,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_european_comma_and_dot_col_box_vectors() {
        assert_eq!(parse_btb_vec3("0,15, 1, 0,15"), Some([0.15, 1.0, 0.15]));
        assert_eq!(parse_btb_vec3("0,02, 1, 0,02"), Some([0.02, 1.0, 0.02]));
        assert_eq!(parse_btb_vec3("0.25,1.5,0.25"), Some([0.25, 1.5, 0.25]));
        assert_eq!(parse_btb_vec3("0.5 2.0 0.5"), Some([0.5, 2.0, 0.5]));
    }

    #[test]
    fn parses_all_ten_btb_diffuse_fx_variants() {
        let ini = r#"
[MATERIALS]
count=10

[mat_diff]
effectName=BTB_Diffuse
techniqueName=Default
diffuseTexture=Textures\road.dds

[mat_diff_vl]
effectName=BTB_DiffuseVertLerp
techniqueName=Default
diffuseTexture=Textures\road.dds
secondDiffuseTexture=Textures\verge.dds

[mat_bump]
effectName=BTB_DiffuseBump
techniqueName=Default
diffuseTexture=Textures\cobble.dds
normalTexture=Textures\cobble_n.dds

[mat_bump_vl]
effectName=BTB_DiffuseBumpVertLerp
techniqueName=Default
diffuseTexture=Textures\cobble.dds
secondDiffuseTexture=Textures\moss.dds
normalTexture=Textures\cobble_n.dds

[mat_spec]
effectName=BTB_DiffuseSpecular
techniqueName=Default
diffuseTexture=Textures\wet_tarmac.dds
specularTexture=Textures\wet_tarmac_s.dds
SpecularColor=0,8 0,85 0,9
SpecularPower=24,5

[mat_spec_vl]
effectName=BTB_DiffuseSpecularVertLerp
techniqueName=Default
diffuseTexture=Textures\wet_tarmac.dds
secondDiffuseTexture=Textures\gravel.dds
specularTexture=Textures\wet_tarmac_s.dds
SpecularColor=0.7,0.7,0.7
SpecularPower=16

[mat_bs]
effectName=BTB_DiffuseBumpSpecular
techniqueName=Default
diffuseTexture=Textures\rock.dds
normalTexture=Textures\rock_n.dds
specularTexture=Textures\rock_s.dds
SpecularColor=0.6 0.6 0.55
SpecularPower=32

[mat_bs_vl]
effectName=BTB_DiffuseBumpSpecularVertLerp
techniqueName=Default
diffuseTexture=Textures\rock.dds
secondDiffuseTexture=Textures\dirt.dds
normalTexture=Textures\rock_n.dds
specularTexture=Textures\rock_s.dds

[mat_ma]
effectName=BTB_DiffuseMultiplyAdd
techniqueName=Default
diffuseTexture=Textures\road.dds
multiplierTexture=Textures\ao_mult.dds
additiveTexture=Textures\marks_add.dds

[mat_ma_vl]
effectName=BTB_DiffuseMultiplyAddVertLerp
techniqueName=Default
diffuseTexture=Textures\road.dds
secondDiffuseTexture=Textures\gravel.dds
multiplierTexture=Textures\ao_mult.dds
additiveTexture=Textures\marks_add.dds
"#;
        let mats = parse_materials_ini_str(ini);
        assert_eq!(mats.len(), 10);

        let diff = &mats["mat_diff"];
        assert!(!diff.has_bump && !diff.has_specular && !diff.is_multiply_add && !diff.is_vert_lerp);

        let diff_vl = &mats["mat_diff_vl"];
        assert!(diff_vl.is_vert_lerp && diff_vl.second_diffuse_basename.as_deref() == Some("verge.dds"));

        let bump = &mats["mat_bump"];
        assert!(bump.has_bump && !bump.has_specular && !bump.is_vert_lerp);
        assert_eq!(bump.normal_basename.as_deref(), Some("cobble_n.dds"));

        let bump_vl = &mats["mat_bump_vl"];
        assert!(bump_vl.has_bump && bump_vl.is_vert_lerp);
        assert_eq!(bump_vl.normal_basename.as_deref(), Some("cobble_n.dds"));

        let spec = &mats["mat_spec"];
        assert!(spec.has_specular && !spec.has_bump && !spec.is_vert_lerp);
        assert_eq!(spec.specular_basename.as_deref(), Some("wet_tarmac_s.dds"));
        assert!((spec.specular_color[0] - 0.8).abs() < 1e-5);
        assert!((spec.specular_color[1] - 0.85).abs() < 1e-5);
        assert!((spec.specular_power - 24.5).abs() < 1e-5);

        let spec_vl = &mats["mat_spec_vl"];
        assert!(spec_vl.has_specular && spec_vl.is_vert_lerp);
        assert!((spec_vl.specular_color[2] - 0.7).abs() < 1e-5);

        let bs = &mats["mat_bs"];
        assert!(bs.has_bump && bs.has_specular && !bs.is_vert_lerp);
        assert_eq!(bs.normal_basename.as_deref(), Some("rock_n.dds"));
        assert_eq!(bs.specular_basename.as_deref(), Some("rock_s.dds"));
        assert!((bs.specular_power - 32.0).abs() < 1e-5);

        let bs_vl = &mats["mat_bs_vl"];
        assert!(bs_vl.has_bump && bs_vl.has_specular && bs_vl.is_vert_lerp);

        let ma = &mats["mat_ma"];
        assert!(ma.is_multiply_add && !ma.is_vert_lerp);
        assert_eq!(ma.multiplier_basename.as_deref(), Some("ao_mult.dds"));
        assert_eq!(ma.additive_basename.as_deref(), Some("marks_add.dds"));

        let ma_vl = &mats["mat_ma_vl"];
        assert!(ma_vl.is_multiply_add && ma_vl.is_vert_lerp);
        assert_eq!(ma_vl.second_diffuse_basename.as_deref(), Some("gravel.dds"));
    }

    #[test]
    fn s5b_btb_seam_parses_european_6_token_specular_color_and_up_instanced() {
        let ini = r#"
[MATERIALS]
[eu_spec]
effectName=BTB_DiffuseSpecular
techniqueName=DefaultUpInstanced
diffuseTexture=road.dds
specularTexture=road_s.dds
SpecularColor=0,8627451,0,8627451,0,8627451
SpecularPower=16

[eu_trans_up]
effectName=BTB_Diffuse
techniqueName=TransparentUpInstanced
diffuseTexture=grass.dds
"#;
        let mats = parse_materials_ini_str(ini);
        let spec = &mats["eu_spec"];
        assert!(spec.is_up_normal, "DefaultUpInstanced must set is_up_normal");
        for (c, &v) in spec.specular_color.iter().enumerate() {
            assert!(
                (v - 0.8627451).abs() < 1e-4,
                "channel {c} expected ~0.8627451, got {v}"
            );
        }
        assert!(
            mats["eu_trans_up"].is_up_normal && mats["eu_trans_up"].is_transparent,
            "TransparentUpInstanced must set both is_up_normal and is_transparent"
        );
    }

    #[test]
    fn btb_european_comma_decimal_and_ambiguity_hardening() {
        // parse_btb_f32: accept finite dot & European comma decimals; reject non-finite / malformed.
        assert_eq!(parse_btb_f32("1129,923"), Some(1129.923));
        assert_eq!(parse_btb_f32("-0,15"), Some(-0.15));
        assert_eq!(parse_btb_f32("1,5e-005"), Some(1.5e-5));
        for bad in ["NaN", "inf", "-inf", "1e99", ",5", "5,", "1.2,3", ""] {
            assert_eq!(parse_btb_f32(bad), None, "parse_btb_f32 should reject {bad:?}");
        }

        // parse_btb_vec3: spaceless 6-part European, negatives, scientific, sign-disambiguated 5-part,
        // partial spacing, space-before-comma, tabs, single trailing comma, mixed-space dot, 3-int.
        assert_eq!(parse_btb_vec3("0,15,1,25,0,15"), Some([0.15, 1.25, 0.15]));
        assert_eq!(
            parse_btb_vec3("-0,843359,-0,503774,0,186968"),
            Some([-0.843359, -0.503774, 0.186968])
        );
        assert_eq!(
            parse_btb_vec3("1,5e-2,2,5e-1,-3,0e+1"),
            Some([0.015, 0.25, -30.0])
        );
        assert_eq!(parse_btb_vec3("-0,15,-1,-0,15"), Some([-0.15, -1.0, -0.15]));
        assert_eq!(parse_btb_vec3("0,15, 1,25,0,15"), Some([0.15, 1.25, 0.15]));
        assert_eq!(parse_btb_vec3("0,15 ,1 ,0,15"), Some([0.15, 1.0, 0.15]));
        assert_eq!(parse_btb_vec3("0,15 , 1 , 0,15"), Some([0.15, 1.0, 0.15]));
        assert_eq!(parse_btb_vec3("0,15,\t1,\t0,15"), Some([0.15, 1.0, 0.15]));
        assert_eq!(parse_btb_vec3("0,15, 1, 0,15,"), Some([0.15, 1.0, 0.15]));
        assert_eq!(parse_btb_vec3("0.25,1.5,0.25,"), Some([0.25, 1.5, 0.25]));
        assert_eq!(parse_btb_vec3("0.25, 1.5,0.25"), Some([0.25, 1.5, 0.25]));
        assert_eq!(parse_btb_vec3("1,2,3"), Some([1.0, 2.0, 3.0]));

        // parse_btb_vec3: must fail closed on ambiguous, extra-token, empty-comma, shifted, non-finite.
        for bad in [
            "0,15,1,0,15",
            "0,15,1,2",
            "1,2,3,4",
            "0,15, 1,0,15",
            "0,15, 1, 0,15, 99",
            "0.15, 1.0, 0.15, 99.0",
            ",,",
            ", ,",
            ",0.15,1,0.15",
            "0.15,,1.0,0.15",
            "0.15, ,1.0,0.15",
            "0.15, bad, 1.0, 0.15",
            "inf, 1.0, 0.15",
            "0.15, NaN, 0.15",
            "0,-15,1,25,0,15",
        ] {
            assert_eq!(parse_btb_vec3(bad), None, "parse_btb_vec3 should reject {bad:?}");
        }

        // parse_btb_color3 & materials.ini: scientific/RGBA/spaced Euro accepted; ambiguous/NaN rejected.
        assert_eq!(parse_btb_color3("5,0e-1,5,0e-1,5,0e-1"), Some([0.5, 0.5, 0.5]));
        assert_eq!(parse_btb_color3("0,4,0,4,0,4,1,0"), Some([0.4, 0.4, 0.4]));
        assert_eq!(parse_btb_color3("0,5 ,0,6 ,0,7"), Some([0.5, 0.6, 0.7]));
        assert_eq!(parse_btb_color3("0.5, 0.6,0.7"), Some([0.5, 0.6, 0.7]));
        for bad in [
            "0,5,1,1",
            "0,5,1,0,5",
            "0,4,0,4,0,4,1",
            "0.5, bad, 0.7, 0.9",
            "0,5,0,-5,0,5,1,0",
        ] {
            assert_eq!(parse_btb_color3(bad), None, "parse_btb_color3 should reject {bad:?}");
        }
        let nan_mat = parse_materials_ini_str(
            "[m]\neffectName=BTB_DiffuseSpecular\nSpecularPower=NaN\nSpecularColor=0,5,1,1\n",
        );
        assert_eq!(nan_mat["m"].specular_power, 8.0);
        assert_eq!(nan_mat["m"].specular_color, [0.5, 0.5, 0.5]);

        // Driveline row: accepts European comma-space & rejects column-shifted NaN/garbage.
        let eu_dl = parse_btb_driveline_row(
            "-821,3818, 561,6915, 10,5, 0,5, 0,5, 0,0, 12,25, 0",
        )
        .expect("European comma-space driveline row must parse");
        assert!((eu_dl[0] - (-821.3818)).abs() < 1e-3);
        assert!((eu_dl[6] - 12.25).abs() < 1e-4);
        assert_eq!(
            parse_btb_driveline_row("1.0, 2.0, NaN, 4.0, 5.0, 6.0, 7.0, 0.0"),
            None
        );
        assert_eq!(
            parse_btb_driveline_row("1.0, 2.0, bad, 4.0, 5.0, 6.0, 7.0, 0.0"),
            None
        );
    }

    #[test]
    fn btb_sun_dir_handles_large_finite_vectors_without_overflow() {
        let dir = std::env::temp_dir().join(format!(
            "rbr_btb_sun_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        fs::write(
            dir.join("settings.ini"),
            "[SETTINGS]\nsunDirection = 1e25, 2e25, 2e25\n",
        )
        .unwrap();
        let sun = load_sun_dir(&dir);
        let _ = fs::remove_dir_all(&dir);
        let len = (sun[0] * sun[0] + sun[1] * sun[1] + sun[2] * sun[2]).sqrt();
        assert!(sun.iter().all(|v| v.is_finite()) && (len - 1.0).abs() < 1e-4);
        assert!((sun[1] - (2.0 / 3.0)).abs() < 1e-4, "got {sun:?}");
    }

    #[test]
    fn btb_shipped_bareyo_tracks_preserve_colbox_lod_materials_and_driveline() {
        let rx_tracks = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/RX_CONTENT/Tracks");
        if !rx_tracks.is_dir() {
            return;
        }
        for name in ["Bareyo", "Bareyo II"] {
            let dir = rx_tracks.join(name);
            if !dir.is_dir() {
                continue;
            }
            let stage = BtbStage::load_metadata(&dir).expect("shipped BTB stage must load");
            let col_boxes: Vec<[f32; 3]> = stage
                .objects
                .iter()
                .filter_map(|o| o.col_box)
                .collect();
            assert_eq!(col_boxes.len(), 6, "{name} expected 6 colBox entries");
            for cb in &col_boxes {
                assert!(
                    cb.iter().all(|v| v.is_finite() && *v > 0.0),
                    "{name} invalid colBox: {cb:?}"
                );
                assert!(
                    (cb[1] - 1.0).abs() < 1e-5 && cb[0] <= 0.2 && cb[2] <= 0.2,
                    "{name} unexpected colBox dims: {cb:?}"
                );
            }
            assert!(
                stage
                    .objects
                    .iter()
                    .all(|o| o.lod_in.is_finite() && o.lod_out.is_finite()),
                "{name} non-finite LOD values"
            );
            assert!(
                stage.materials.len() >= 250
                    && stage.materials.values().all(|m| {
                        m.specular_power.is_finite()
                            && m.specular_color.iter().all(|c| c.is_finite())
                            && m.ambient.iter().all(|c| c.is_finite())
                    }),
                "{name} invalid material ambient/specular fields"
            );
            assert_eq!(stage.driveline.len(), 1594, "{name} driveline count mismatch");
        }
    }

    #[test]
    fn btb_material_parses_per_material_ambient_with_04_default() {
        let doc = IniDoc::parse_bytes(
            b"[MATERIALS]\n[m_default]\neffectName=BTB_Diffuse\n\
              [m_custom]\neffectName=BTB_Diffuse\nambient=0.25,0.35,0.45,1.0\n",
        );
        let mats = parse_materials_doc(&doc);
        assert_eq!(mats["m_default"].ambient, [0.4, 0.4, 0.4]);
        assert!((mats["m_custom"].ambient[0] - 0.25).abs() < 1e-5);
        assert!((mats["m_custom"].ambient[1] - 0.35).abs() < 1e-5);
        assert!((mats["m_custom"].ambient[2] - 0.45).abs() < 1e-5);
    }

    #[test]
    fn stage1b2_l14_btb_objectlist_missing_lod_out_defaults_to_1000() {
        let tmp = std::env::temp_dir().join(format!("rbr_stage1b2_l14_btb_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        fs::write(
            tmp.join("objectlist.ini"),
            "[OBJECTS]\ncount = 1\n[Object_0]\nfile = tree\nxform = tree_xf\nCollisionModel = -1\nVisible = 1\nDrawInstanced = 0\nShadowCaster = 0\n",
        )
        .unwrap();
        let objs = load_objectlist(&tmp).expect("load_objectlist");
        let _ = fs::remove_dir_all(&tmp);
        assert_eq!(objs.len(), 1);
        assert!(
            (objs[0].lod_out - 1000.0).abs() < 1e-3,
            "rbr_rx.dll!0x100183e0 defaults missing LODOut^2 to 1_000_000.0 (LODOut=1000.0), got {}",
            objs[0].lod_out
        );
    }

    #[test]
    fn outer_r1_a1_resolve_btb_splashscreen_path_validates_and_guards_traversal() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_a1_r1_3_btb_splash_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        let stage_dir = tmp.join("RX_CONTENT/Tracks/TestStage");
        let sub_dir = stage_dir.join("sub");
        fs::create_dir_all(&sub_dir).unwrap();
        fs::write(stage_dir.join("objectlist.ini"), "[OBJECTS]\ncount = 0\n").unwrap();
        fs::write(stage_dir.join("materials.ini"), "[MATERIALS]\n").unwrap();
        fs::write(sub_dir.join("img.JPG"), b"fakejpg").unwrap();
        fs::write(tmp.join("RX_CONTENT/Tracks/escape.jpg"), b"outside").unwrap();

        // 1. Valid case-insensitive backslash-separated subdir path resolves inside stage dir.
        fs::write(
            stage_dir.join("track.ini"),
            "[INFO]\nname = TestStage\nsplashscreen = sub\\IMG.jpg\n",
        )
        .unwrap();
        let resolved = resolve_btb_splashscreen_path(&tmp, "TestStage")
            .expect("valid BTB splashscreen must resolve case-insensitively");
        assert_eq!(fs::read(&resolved).unwrap(), b"fakejpg");

        // 2. Parent-directory traversal (`../escape.jpg`) must be rejected.
        fs::write(
            stage_dir.join("track.ini"),
            "[INFO]\nname = TestStage\nsplashscreen = ../escape.jpg\n",
        )
        .unwrap();
        assert!(
            resolve_btb_splashscreen_path(&tmp, "TestStage").is_none(),
            "parent traversal in BTB splashscreen must be rejected"
        );

        // 3. Absolute path must be rejected.
        fs::write(
            stage_dir.join("track.ini"),
            "[INFO]\nname = TestStage\nsplashscreen = /etc/passwd\n",
        )
        .unwrap();
        assert!(
            resolve_btb_splashscreen_path(&tmp, "TestStage").is_none(),
            "absolute path in BTB splashscreen must be rejected"
        );

        // 4. Empty splashscreen and missing file must return None.
        fs::write(
            stage_dir.join("track.ini"),
            "[INFO]\nname = TestStage\nsplashscreen =   \n",
        )
        .unwrap();
        assert!(resolve_btb_splashscreen_path(&tmp, "TestStage").is_none());

        fs::write(
            stage_dir.join("track.ini"),
            "[INFO]\nname = TestStage\nsplashscreen = missing.png\n",
        )
        .unwrap();
        assert!(resolve_btb_splashscreen_path(&tmp, "TestStage").is_none());

        let _ = fs::remove_dir_all(&tmp);
    }
}
