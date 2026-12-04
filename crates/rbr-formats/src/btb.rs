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

use crate::dls::{DlsCalloutNote, DlsStageMarkers, DlsTriggerEntry};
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
    pub moveable: bool,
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
        && path.join("objectlist.ini").is_file()
        && path.join("materials.ini").is_file()
}

/// Resolves a user-supplied BTB stage identifier (path or folder name under `RX_CONTENT/Tracks/`).
#[must_use]
pub fn resolve_btb_stage_dir(game_root: &Path, stage_spec: &str) -> Option<PathBuf> {
    let cleaned = stage_spec.replace('\\', "/");
    let direct_abs = PathBuf::from(&cleaned);
    if is_btb_stage_dir(&direct_abs) {
        return Some(direct_abs);
    }
    let under_root = game_root.join(&cleaned);
    if is_btb_stage_dir(&under_root) {
        return Some(under_root);
    }
    for sub in ["RX_CONTENT/Tracks", "RX_CONTENT/TRACKS"] {
        let tracks_dir = game_root.join(sub);
        let cand = tracks_dir.join(&cleaned);
        if is_btb_stage_dir(&cand) {
            return Some(cand);
        }
        // Case-insensitive directory match under RX_CONTENT/Tracks/.
        if let Ok(rd) = fs::read_dir(&tracks_dir) {
            for entry in rd.flatten() {
                let p = entry.path();
                if is_btb_stage_dir(&p)
                    && entry
                        .file_name()
                        .to_string_lossy()
                        .eq_ignore_ascii_case(&cleaned)
                {
                    return Some(p);
                }
            }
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
            let p = dir.join(req);
            if fs::symlink_metadata(&p).is_ok() && !fs::metadata(&p).is_ok_and(|m| m.is_file()) {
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
        let (stage_markers, callout_notes) = load_pacenotes(dir);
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
        BtbZipBundle::open(&self.dir.join("Objects.zip"), &self.dir.join("Objects"))
    }

    /// Opens an indexed asset reader over `Textures.zip` (plus loose `Textures/` fallback).
    pub fn open_textures_archive(&self) -> Result<BtbZipBundle> {
        BtbZipBundle::open(&self.dir.join("Textures.zip"), &self.dir.join("Textures"))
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

    /// Resolves a basename (case-insensitive) to a loose file under `loose_dir`, if present.
    #[must_use]
    pub fn resolve_loose_path(&self, name: &str) -> Option<PathBuf> {
        let direct = self.loose_dir.join(name);
        if direct.is_file() {
            return Some(direct);
        }
        let key = basename_lower(name);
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

/// Parses a float tolerating European comma decimal separators (e.g. `"1129,923"` in BTB INIs).
fn parse_btb_f32(raw: &str) -> Option<f32> {
    let trimmed = raw.trim().trim_matches('"');
    trimmed
        .parse::<f32>()
        .or_else(|_| trimmed.replace(',', ".").parse::<f32>())
        .ok()
}

/// Parses a 3-component BTB vector such as `colBox=0,15, 1, 0,15` (European comma decimals
/// separated by `", "`) or `colBox=0.15,1.0,0.15` (dot decimals with or without spaces).
///
/// Provenance: rbr_rx_dll:0x100183e0, rbr_rx_dll:0x1001dee0
fn parse_btb_vec3(raw: &str) -> Option<[f32; 3]> {
    let trimmed = raw.trim().trim_matches('"');
    // First try comma+space separated tokens (handles European comma decimals like `0,15, 1, 0,15`).
    let by_comma_space: Vec<f32> = trimmed
        .split(", ")
        .flat_map(|chunk| chunk.split_whitespace())
        .map(|tok| tok.trim_end_matches(','))
        .filter_map(parse_btb_f32)
        .collect();
    if by_comma_space.len() >= 3 {
        return Some([by_comma_space[0], by_comma_space[1], by_comma_space[2]]);
    }
    // Fallback for dot-decimal CSV without spaces (`0.15,1.0,0.15`).
    let by_comma: Vec<f32> = trimmed
        .split([',', ' ', '\t'])
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<f32>().ok())
        .collect();
    (by_comma.len() >= 3).then(|| [by_comma[0], by_comma[1], by_comma[2]])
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

fn load_track_info(dir: &Path) -> BtbTrackInfo {
    let fallback_name = dir
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("BTB Stage")
        .to_string();
    let track_ini_path = dir.join("track.ini");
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
    let Ok(bytes) = fs::read(dir.join("settings.ini")) else {
        return default;
    };
    let doc = IniDoc::parse_bytes(&bytes);
    let Some(sec) = doc.section("SETTINGS") else {
        return default;
    };
    let Some(raw) = sec.get_unquoted("sunDirection") else {
        return default;
    };
    let nums: Vec<f32> = raw
        .split([',', ' ', '\t'])
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<f32>().ok())
        .collect();
    if nums.len() >= 3 {
        let len = (nums[0] * nums[0] + nums[1] * nums[1] + nums[2] * nums[2]).sqrt();
        if len > 1e-4 {
            // Point toward the sun (positive Y up).
            let mut v = [nums[0] / len, nums[1] / len, nums[2] / len];
            if v[1] < 0.0 {
                v = [-v[0], -v[1], -v[2]];
            }
            return v;
        }
    }
    default
}

fn load_spawn(dir: &Path) -> BtbSpawn {
    let Ok(bytes) = fs::read(dir.join("spawn.ini")) else {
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
    let (markers, _) = load_pacenotes(stage_dir);
    (driveline, markers)
}

fn load_driveline(dir: &Path) -> Vec<LbsDrivelinePoint> {
    let Ok(bytes) = fs::read(dir.join("driveline.ini")) else {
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
        let nums: Vec<f32> = val
            .split(',')
            .filter_map(|t| t.trim().parse::<f32>().ok().filter(|v| v.is_finite()))
            .collect();
        if nums.len() >= 7 {
            pts.push(LbsDrivelinePoint {
                position: [nums[0], nums[1], nums[2]],
                tangent: [nums[3], nums[4], nums[5]],
                distance: nums[6],
            });
        }
    }
    pts
}

fn load_pacenotes(dir: &Path) -> (Option<DlsStageMarkers>, Vec<DlsCalloutNote>) {
    let Ok(bytes) = fs::read(dir.join("pacenotes.ini")) else {
        return (None, Vec::new());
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
        // Skip PaceNote plugin control/filename metadata IDs (0x0fea..=0x0fff).
        if (0x0fea..=0x0fff).contains(&id) {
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

    let markers = finish_m.map(|fin| DlsStageMarkers {
        start_m: start_m.unwrap_or(0.0),
        split1_m: splits.first().copied(),
        split2_m: splits.get(1).copied(),
        finish_m: fin,
        stop_control_m: stop_m,
    });
    (markers, callouts)
}

fn parse_btb_color3(raw: &str) -> Option<[f32; 3]> {
    // Supports space-separated (`0.5 0.5 0.5 1.0`), comma-decimal space-separated (`0,5 0,5 0,5`),
    // European comma-decimal comma-separated (`0,8627451,0,8627451,0,8627451` — 6 or 8 tokens),
    // and dot-decimal CSV (`0.5, 0.5, 0.5`).
    let trimmed = raw.trim().trim_matches('"');
    let vals: Vec<f32> = if trimmed.contains(' ') || trimmed.contains('\t') {
        trimmed
            .split_whitespace()
            .map(|t| t.trim_end_matches(','))
            .filter_map(parse_btb_f32)
            .collect()
    } else {
        let parts: Vec<&str> = trimmed.split(',').map(str::trim).collect();
        if (parts.len() == 6 || parts.len() == 8)
            && !trimmed.contains('.')
            && parts
                .iter()
                .all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit() || b == b'-'))
        {
            parts
                .as_chunks::<2>()
                .0
                .iter()
                .filter_map(|pair| format!("{}.{}", pair[0], pair[1]).parse::<f32>().ok())
                .collect()
        } else {
            parts.into_iter().filter_map(parse_btb_f32).collect()
        }
    };
    if vals.len() >= 3 && vals[0].is_finite() && vals[1].is_finite() && vals[2].is_finite() {
        Some([
            vals[0].clamp(0.0, 2.0),
            vals[1].clamp(0.0, 2.0),
            vals[2].clamp(0.0, 2.0),
        ])
    } else {
        None
    }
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
    let bytes = fs::read(dir.join("materials.ini"))?;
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

fn load_mat_maps(dir: &Path) -> HashMap<String, BtbMatMap> {
    let Ok(bytes) = fs::read(dir.join("mat.ini")) else {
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
    let bytes = fs::read(dir.join("objectlist.ini"))?;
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

    let mut out = Vec::with_capacity(indexed_objs.len());
    for (i, sec) in indexed_objs {
        let sec_name = format!("Object_{i}");
        let Some(file_stem) = sec.get_unquoted("file").map(str::to_string) else {
            continue;
        };
        let Some(xform_stem) = sec.get_unquoted("xform").map(str::to_string) else {
            continue;
        };
        let clone_count = sec
            .get_unquoted("cloneCount")
            .and_then(|s| s.trim().parse::<usize>().ok())
            .unwrap_or(1);
        let lod_in = sec.get_unquoted("LODIn").and_then(parse_btb_f32).unwrap_or(0.0);
        let lod_out = sec
            .get_unquoted("LODOut")
            .and_then(parse_btb_f32)
            .unwrap_or(10_000.0);
        let visible = sec
            .get_unquoted("Visible")
            .and_then(|s| s.trim().parse::<i32>().ok())
            .unwrap_or(1)
            != 0;
        let draw_instanced = sec
            .get_unquoted("DrawInstanced")
            .and_then(|s| s.trim().parse::<i32>().ok())
            .unwrap_or(0)
            != 0;
        let moveable = sec
            .get_unquoted("Moveable")
            .and_then(|s| s.trim().parse::<i32>().ok())
            .unwrap_or(0)
            != 0;
        let collision_model = sec
            .get_unquoted("CollisionModel")
            .and_then(|s| s.trim().parse::<i32>().ok())
            .unwrap_or(-1);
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
            moveable,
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
}
