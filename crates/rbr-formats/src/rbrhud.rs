//! Clean-room parsers and asset discovery for RSF `Plugins/RBRHUD/` (v4.1).
//!
//! Covers all shipped offline `RBRHUD` assets non-destructively in memory:
//! - `rbrhud.ini` (optional user configuration + verified defaults)
//! - `car_fixes/<car>/` (in-memory `.ini` overrides + `.dds` redirects; never modifies `Cars/`)
//! - `mud_textures.ini` + `MudTextures/` (surface × wet/dry wear dirt overrides)
//! - `texture_migrations.ini` (normalized UV region copy table for custom liveries)
//! - `gauges/<car>/<variant>/config1..4.ini` + `textures/*.ini` (3D cockpit live RT gauges)
//! - `Overlays/*.ini` + `OverlayElements/**/*.element` + `OverlayElements/textures/*.ini` (2D HUD)
//!
//! Provenance: `RBRHUD.dll!0x102c9f00..0x104009de`, `RBR!0x004a1330`.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::FormatError;
use crate::ini::IniDoc;

/// Ordered INI section list preserving exact file declaration order (required by
/// painter's-algorithm drawables in `.element`, `Overlays/*.ini`, and `gauges/**/config*.ini`).
pub type OrderedIniSections = Vec<(String, Vec<(String, String)>)>;

/// Parses an INI-style text file preserving exact section and key order.
///
/// Strips UTF-8 BOM, supports `;` and `#` full-line comments, and trims whitespace
/// around section names, keys, and values.
#[must_use]
pub fn parse_ordered_sections(text: &str) -> OrderedIniSections {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut sections: OrderedIniSections = Vec::new();
    let mut cur_name: Option<String> = None;
    let mut cur_entries: Vec<(String, String)> = Vec::new();

    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with(';') || line.starts_with('#') {
            continue;
        }
        if line.starts_with('[')
            && let Some(end) = line.rfind(']')
            && end > 1
        {
            if let Some(prev) = cur_name.take() {
                sections.push((prev, std::mem::take(&mut cur_entries)));
            }
            cur_name = Some(line[1..end].trim().to_string());
            continue;
        }
        if let Some((k, v)) = line.split_once('=') {
            let key = k.trim();
            if !key.is_empty() {
                if cur_name.is_none() {
                    cur_name = Some(String::new());
                }
                cur_entries.push((key.to_string(), v.trim().to_string()));
            }
        }
    }
    if let Some(last) = cur_name {
        sections.push((last, cur_entries));
    }
    sections
}

/// Normalizes a relative asset path (`\` → `/`) and trims leading `./` or `/`.
#[must_use]
pub fn normalize_rel_path(rel: &str) -> String {
    crate::vfs::normalize_rel_path_preserve_case(rel)
}

pub use crate::vfs::resolve_path_ci;

fn read_text_utf8_or_latin1(path: &Path) -> Option<String> {
    let bytes = fs::read(path).ok()?;
    let trimmed = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(&bytes);
    match std::str::from_utf8(trimmed) {
        Ok(s) => Some(s.to_string()),
        Err(_) => Some(crate::reader::decode_latin1(trimmed)),
    }
}

/// Returns the `Plugins/RBRHUD` root directory beneath `game_root` if present.
#[must_use]
pub fn rbrhud_root(game_root: &Path) -> Option<PathBuf> {
    resolve_path_ci(game_root, "Plugins/RBRHUD").filter(|p| p.is_dir())
}

/// Parses an RBRHUD `D3DCOLOR` hex literal (`AARRGGBB` or `RRGGBB`) into normalized `[r, g, b, a]`.
#[must_use]
pub fn parse_argb_hex(s: &str) -> Option<[f32; 4]> {
    let clean = s
        .trim()
        .strip_prefix("0x")
        .or_else(|| s.trim().strip_prefix("0X"))
        .or_else(|| s.trim().strip_prefix('#'))
        .unwrap_or(s.trim());
    if clean.is_empty() || clean.len() > 8 {
        return None;
    }
    let val = u32::from_str_radix(clean, 16).ok()?;
    let (a, r, g, b) = if clean.len() <= 6 {
        (0xFF, (val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF)
    } else {
        (
            (val >> 24) & 0xFF,
            (val >> 16) & 0xFF,
            (val >> 8) & 0xFF,
            val & 0xFF,
        )
    };
    Some([
        r as f32 / 255.0,
        g as f32 / 255.0,
        b as f32 / 255.0,
        a as f32 / 255.0,
    ])
}

/// Retail `RBRHUD.dll!0x10361b56`, `0x10362d10`, `0x10311d45` (`A1-O7-2`): parses base-10 signed
/// integer via `std::stoi` / `strtol(..., 10)` (`!= 0`), safely returning `None` on non-numeric
/// strings rather than throwing `std::invalid_argument` (Cat. 3a boundary).
fn parse_bool_stoi(s: &str) -> Option<bool> {
    s.trim().parse::<i32>().ok().map(|v| v != 0)
}

fn parse_f32_csv_4(s: &str) -> Option<[f32; 4]> {
    let mut parts = s.split(',').map(|p| p.trim().parse::<f32>().ok());
    let a = parts.next()??;
    let b = parts.next()??;
    let c = parts.next()??;
    let d = parts.next()??;
    if a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() {
        Some([a, b, c, d])
    } else {
        None
    }
}

fn kv_get<'a>(entries: &'a [(String, String)], key_lower: &str) -> Option<&'a str> {
    entries
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(key_lower))
        .map(|(_, v)| v.as_str())
}

fn kv_f32(entries: &[(String, String)], key_lower: &str) -> Option<f32> {
    kv_get(entries, key_lower)
        .and_then(|v| v.parse::<f32>().ok())
        .filter(|v| v.is_finite())
}

fn kv_u32(entries: &[(String, String)], key_lower: &str) -> Option<u32> {
    kv_get(entries, key_lower).and_then(|v| v.parse::<u32>().ok())
}

fn kv_i32(entries: &[(String, String)], key_lower: &str) -> Option<i32> {
    kv_get(entries, key_lower).and_then(|v| v.parse::<i32>().ok())
}

fn kv_bool_stoi(entries: &[(String, String)], key_lower: &str) -> Option<bool> {
    kv_get(entries, key_lower).and_then(parse_bool_stoi)
}

/// Retail `RBRHUD.dll!0x10326d75..0x10326dd2` (`A1-O7-2`): `digital` requires exact `"1"`
/// (`len == 1 && byte[0] == '1'`).
fn kv_bool_exact_one(entries: &[(String, String)], key_lower: &str) -> bool {
    kv_get(entries, key_lower).is_some_and(|v| v.trim() == "1")
}

/// Retail `RBRHUD.dll!0x103523cc..0x103523ea` (`A1-O7-2`): `autoHideWhenNoDamage` requires exact
/// lowercase `"true"` (`len == 4 && *(u32*) == 0x65757274`).
fn kv_bool_exact_lowercase_true(entries: &[(String, String)], key_lower: &str) -> Option<bool> {
    kv_get(entries, key_lower).map(|v| v.trim() == "true")
}

/// Retail `RBRHUD.dll!0x1031a9c1..0x1031b024` (`0x1041a2c0` vs `"true"`): defaults to `false`
/// when omitted and accepts strictly case-insensitive `"true"`.
fn kv_bool_strict_true(entries: &[(String, String)], key_lower: &str) -> bool {
    kv_get(entries, key_lower).is_some_and(|v| v.trim().eq_ignore_ascii_case("true"))
}

// ---------------------------------------------------------------------------
// 1. Optional `Plugins/RBRHUD/rbrhud.ini`
// ---------------------------------------------------------------------------

/// Parsed `Plugins/RBRHUD/rbrhud.ini` settings with verified retail defaults
/// (`RBRHUD.dll!0x10554470..0x10554829`).
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudConfig {
    /// Whether 3D cockpit gauges are enabled (`[GAUGES] enabled`, default `true`).
    pub gauges_enabled: bool,
    /// Default pre-race overlay filename.
    pub pre_race_overlay: String,
    /// Default in-race overlay filename.
    pub in_race_overlay: String,
    /// Default post-race overlay filename.
    pub post_race_overlay: String,
    /// Default pre-replay overlay filename.
    pub pre_replay_overlay: String,
    /// Default in-replay overlay filename.
    pub in_replay_overlay: String,
    /// Default post-replay overlay filename.
    pub post_replay_overlay: String,
    /// Fade transition duration during race phases (`s`, default `1.0`).
    pub race_overlay_transition_time_s: f32,
    /// Fade transition duration during replay phases (`s`, default `1.0`).
    pub replay_overlay_transition_time_s: f32,
    /// Windscreen opacity multiplier (`[WINDSCREEN] Opacity`, default `1.0`).
    pub windscreen_opacity: f32,
    /// Whether windscreen opacity only applies to semi-transparent pixels (`alpha < threshold`).
    pub windscreen_transparent_regions_only: bool,
    /// Alpha threshold preserving opaque windscreen trim (`default 0.85`, `RBRHUD.dll!0x10362e38`;
    /// `Opacity = 1.0` at `0x10362c6f`, `transparentRegionsOnly = true` at `0x10362d55`).
    pub windscreen_transparency_threshold: f32,
}

impl Default for RbrHudConfig {
    fn default() -> Self {
        Self {
            gauges_enabled: true,
            pre_race_overlay: "default_pre_race.ini".to_string(),
            in_race_overlay: "default_in_race.ini".to_string(),
            post_race_overlay: "default_post_race.ini".to_string(),
            pre_replay_overlay: "default_pre_replay.ini".to_string(),
            in_replay_overlay: "default_in_replay.ini".to_string(),
            post_replay_overlay: "default_post_replay.ini".to_string(),
            race_overlay_transition_time_s: 1.0,
            replay_overlay_transition_time_s: 1.0,
            windscreen_opacity: 1.0,
            windscreen_transparent_regions_only: true,
            windscreen_transparency_threshold: 0.85,
        }
    }
}

impl RbrHudConfig {
    /// Loads `Plugins/RBRHUD/rbrhud.ini` if present, otherwise returns verified defaults.
    #[must_use]
    pub fn load_or_default(game_root: &Path) -> Self {
        let Some(root) = rbrhud_root(game_root) else {
            return Self::default();
        };
        let Some(path) = resolve_path_ci(&root, "rbrhud.ini") else {
            return Self::default();
        };
        let Some(text) = read_text_utf8_or_latin1(&path) else {
            return Self::default();
        };
        Self::parse(&text)
    }

    /// Parses `rbrhud.ini` text onto default values.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        let mut cfg = Self::default();
        for (sec, kvs) in parse_ordered_sections(text) {
            match sec.to_ascii_lowercase().as_str() {
                "gauges" => {
                    if let Some(b) = kv_bool_stoi(&kvs, "enabled") {
                        cfg.gauges_enabled = b;
                    }
                }
                "overlays" => {
                    if let Some(v) = kv_get(&kvs, "preraceoverlay")
                        && !v.is_empty()
                    {
                        cfg.pre_race_overlay = v.to_string();
                    }
                    if let Some(v) = kv_get(&kvs, "inraceoverlay")
                        && !v.is_empty()
                    {
                        cfg.in_race_overlay = v.to_string();
                    }
                    if let Some(v) = kv_get(&kvs, "postraceoverlay")
                        && !v.is_empty()
                    {
                        cfg.post_race_overlay = v.to_string();
                    }
                    if let Some(v) = kv_get(&kvs, "prereplayoverlay")
                        && !v.is_empty()
                    {
                        cfg.pre_replay_overlay = v.to_string();
                    }
                    if let Some(v) = kv_get(&kvs, "inreplayoverlay")
                        && !v.is_empty()
                    {
                        cfg.in_replay_overlay = v.to_string();
                    }
                    if let Some(v) = kv_get(&kvs, "postreplayoverlay")
                        && !v.is_empty()
                    {
                        cfg.post_replay_overlay = v.to_string();
                    }
                    if let Some(t) = kv_f32(&kvs, "raceoverlaytransitiontime") {
                        cfg.race_overlay_transition_time_s = t.clamp(0.0, 10.0);
                    }
                    if let Some(t) = kv_f32(&kvs, "replayoverlaytransitiontime") {
                        cfg.replay_overlay_transition_time_s = t.clamp(0.0, 10.0);
                    }
                }
                "windscreen" => {
                    if let Some(o) = kv_f32(&kvs, "opacity") {
                        cfg.windscreen_opacity = o.clamp(0.0, 1.0);
                    }
                    if let Some(b) = kv_bool_stoi(&kvs, "transparentregionsonly") {
                        cfg.windscreen_transparent_regions_only = b;
                    }
                    if let Some(th) = kv_f32(&kvs, "transparencythreshold") {
                        cfg.windscreen_transparency_threshold = th.clamp(0.0, 1.0);
                    }
                }
                _ => {}
            }
        }
        cfg
    }
}

// ---------------------------------------------------------------------------
// 2. `Plugins/RBRHUD/car_fixes/<car>/` (non-destructive in-memory overrides)
// ---------------------------------------------------------------------------

/// Discovered non-destructive `Plugins/RBRHUD/car_fixes/<car>/` overrides.
///
/// Matches `RBRHUD.dll!0x102c9f00..0x102cc800` without mutating `out/rbr_game/Cars/`:
/// - `.ini` files (strict `.ini` extension per `0x102cae1b`) merge onto base `IniDoc`s in memory.
/// - `.dds` files override base `Cars/<car>/` textures ahead of disk fallback.
#[derive(Debug, Clone)]
pub struct CarFixSet {
    /// Resolved `Plugins/RBRHUD/car_fixes/<car>/` directory.
    pub car_fix_dir: PathBuf,
    /// Lowercase filename → path for `.ini` overrides (e.g. `"124_abarth_rgt.ini"`,
    /// `"126p_shader_settings_overcast.ini"`).
    pub ini_files: BTreeMap<String, PathBuf>,
    /// Lowercase texture filename / relative path → `.dds` replacement path.
    pub dds_files: BTreeMap<String, PathBuf>,
}

impl CarFixSet {
    /// Discovers `Plugins/RBRHUD/car_fixes/<car_folder>/` (ASCII case-insensitive).
    #[must_use]
    pub fn discover(game_root: &Path, car_folder: &str) -> Option<Self> {
        let root = rbrhud_root(game_root)?;
        let fixes_root = resolve_path_ci(&root, "car_fixes")?;
        let car_fix_dir = resolve_path_ci(&fixes_root, car_folder)?;
        if !car_fix_dir.is_dir() {
            return None;
        }
        let mut ini_files = BTreeMap::new();
        let mut dds_files = BTreeMap::new();
        collect_car_fix_files(&car_fix_dir, &car_fix_dir, &mut ini_files, &mut dds_files);
        if ini_files.is_empty() && dds_files.is_empty() {
            return None;
        }
        Some(Self {
            car_fix_dir,
            ini_files,
            dds_files,
        })
    }

    /// Loads an `.ini` overlay matching `file_name` (case-insensitive) if present.
    #[must_use]
    pub fn load_ini_overlay(&self, file_name: &str) -> Option<IniDoc> {
        let key = Path::new(file_name)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(file_name)
            .to_ascii_lowercase();
        let path = self.ini_files.get(&key)?;
        let bytes = fs::read(path).ok()?;
        Some(IniDoc::parse_bytes(&bytes))
    }

    /// Resolves a `.dds` texture override by relative path or filename (case-insensitive).
    #[must_use]
    pub fn resolve_texture(&self, name_or_rel: &str) -> Option<&Path> {
        let norm = normalize_rel_path(name_or_rel).to_ascii_lowercase();
        if let Some(p) = self.dds_files.get(&norm) {
            return Some(p.as_path());
        }
        let fname = Path::new(&norm)
            .file_name()
            .and_then(|s| s.to_str())?;
        self.dds_files.get(fname).map(PathBuf::as_path)
    }
}

fn collect_car_fix_files(
    root: &Path,
    dir: &Path,
    ini_files: &mut BTreeMap<String, PathBuf>,
    dds_files: &mut BTreeMap<String, PathBuf>,
) {
    let mut ancestors = Vec::new();
    let mut dirs_visited = 0usize;
    collect_car_fix_files_depth(
        root,
        dir,
        0,
        &mut ancestors,
        &mut dirs_visited,
        ini_files,
        dds_files,
    );
}

fn collect_car_fix_files_depth(
    root: &Path,
    dir: &Path,
    depth: usize,
    ancestors: &mut Vec<PathBuf>,
    dirs_visited: &mut usize,
    ini_files: &mut BTreeMap<String, PathBuf>,
    dds_files: &mut BTreeMap<String, PathBuf>,
) {
    const MAX_DEPTH: usize = 16;
    const MAX_DIRS: usize = 4_096;
    if depth > MAX_DEPTH || *dirs_visited >= MAX_DIRS {
        return;
    }
    let Ok(canon) = fs::canonicalize(dir) else {
        return;
    };
    if ancestors.contains(&canon) {
        return;
    }
    *dirs_visited += 1;
    ancestors.push(canon);
    if let Ok(rd) = fs::read_dir(dir) {
        for ent in rd.flatten() {
            let path = ent.path();
            let Ok(meta) = fs::metadata(&path) else {
                continue;
            };
            if meta.is_dir() {
                collect_car_fix_files_depth(
                    root,
                    &path,
                    depth + 1,
                    ancestors,
                    dirs_visited,
                    ini_files,
                    dds_files,
                );
                continue;
            }
            if !meta.is_file() {
                continue;
            }
            let ext = path
                .extension()
                .and_then(|s| s.to_str())
                .map(str::to_ascii_lowercase);
            let fname = ent.file_name().to_string_lossy().to_ascii_lowercase();
            match ext.as_deref() {
                Some("ini") => {
                    // Retail `0x102cae1b`: exact `.ini` extension only (ignores extensionless
                    // `Opel_Ascona_400/Opel_Ascona_400` and `.txt` markers).
                    ini_files.insert(fname, path);
                }
                Some("dds") => {
                    if let Ok(rel) = path.strip_prefix(root) {
                        let rel_key = normalize_rel_path(&rel.to_string_lossy()).to_ascii_lowercase();
                        dds_files.insert(rel_key, path.clone());
                    }
                    dds_files.entry(fname).or_insert(path);
                }
                _ => {}
            }
        }
    }
    ancestors.pop();
}

// ---------------------------------------------------------------------------
// 3. `Plugins/RBRHUD/mud_textures.ini` + `MudTextures/`
// ---------------------------------------------------------------------------

/// Stage surface class used by `RBRHUD.dll!0x103c6184..0x103c6253` (`RBR!0x004a1330`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MudSurfaceKind {
    /// Gravel / dirt (`surface == 0`).
    Gravel,
    /// Tarmac / asphalt (`surface == 1`).
    Tarmac,
    /// Snow / ice (`surface == 2`; ignores wet flag per retail `0x103c6184`).
    Snow,
}

/// One car entry from `Plugins/RBRHUD/mud_textures.ini`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MudTextureEntry {
    /// Section name (car identifier).
    pub section: String,
    /// Normalized lowercase original path (e.g. `"cars/bmw_m1/textures/bmw_m1_external_mud.dds"`).
    pub original_norm: String,
    /// Relative path inside `MudTextures/` for wet tarmac.
    pub tarmac_wet: Option<String>,
    /// Relative path inside `MudTextures/` for dry tarmac.
    pub tarmac_dry: Option<String>,
    /// Relative path inside `MudTextures/` for wet gravel.
    pub gravel_wet: Option<String>,
    /// Relative path inside `MudTextures/` for dry gravel.
    pub gravel_dry: Option<String>,
    /// Relative path inside `MudTextures/` for snow.
    pub snow: Option<String>,
}

/// Parsed `Plugins/RBRHUD/mud_textures.ini` table with verified lookup semantics.
#[derive(Debug, Clone)]
pub struct MudTextureTable {
    /// Root `Plugins/RBRHUD/MudTextures` directory.
    pub mud_dir: PathBuf,
    /// Lookup keyed by normalized lowercase `original` path (`\` → `/`).
    pub entries: BTreeMap<String, MudTextureEntry>,
}

impl MudTextureTable {
    /// Loads `Plugins/RBRHUD/mud_textures.ini` and resolves `MudTextures/`.
    #[must_use]
    pub fn load(game_root: &Path) -> Option<Self> {
        let root = rbrhud_root(game_root)?;
        let ini_path = resolve_path_ci(&root, "mud_textures.ini")?;
        let mud_dir = resolve_path_ci(&root, "MudTextures")?;
        let text = read_text_utf8_or_latin1(&ini_path)?;
        Some(Self::parse(&text, mud_dir))
    }

    /// Parses `mud_textures.ini` text given a `MudTextures/` root directory.
    #[must_use]
    pub fn parse(text: &str, mud_dir: PathBuf) -> Self {
        let mut entries = BTreeMap::new();
        for (sec, kvs) in parse_ordered_sections(text) {
            let Some(orig) = kv_get(&kvs, "original") else {
                continue;
            };
            let orig_norm = normalize_rel_path(orig).to_ascii_lowercase();
            if orig_norm.is_empty() {
                continue;
            }
            let norm_opt = |k: &str| {
                kv_get(&kvs, k)
                    .map(normalize_rel_path)
                    .filter(|s| !s.is_empty())
            };
            entries.insert(
                orig_norm.clone(),
                MudTextureEntry {
                    section: sec,
                    original_norm: orig_norm,
                    tarmac_wet: norm_opt("tarmac_wet"),
                    tarmac_dry: norm_opt("tarmac_dry"),
                    gravel_wet: norm_opt("gravel_wet"),
                    gravel_dry: norm_opt("gravel_dry"),
                    snow: norm_opt("snow"),
                },
            );
        }
        Self { mud_dir, entries }
    }

    /// Resolves a surface/weather mud texture override matching `original_rel` (either full
    /// `cars/<car>/textures/<file>.dds` or `(car_folder, file)`).
    ///
    /// Returns `None` if no entry matches or if the target file is absent from `MudTextures/`
    /// (matching retail fallback at `RBRHUD.dll!0x103c625e`).
    #[must_use]
    pub fn resolve(
        &self,
        original_rel: &str,
        surface: MudSurfaceKind,
        is_wet: bool,
    ) -> Option<PathBuf> {
        let key = normalize_rel_path(original_rel).to_ascii_lowercase();
        let entry = self.entries.get(&key)?;
        let target_rel = match surface {
            MudSurfaceKind::Gravel => {
                if is_wet {
                    entry.gravel_wet.as_deref()
                } else {
                    entry.gravel_dry.as_deref()
                }
            }
            MudSurfaceKind::Tarmac => {
                if is_wet {
                    entry.tarmac_wet.as_deref()
                } else {
                    entry.tarmac_dry.as_deref()
                }
            }
            MudSurfaceKind::Snow => entry.snow.as_deref(),
        }?;
        resolve_path_ci(&self.mud_dir, target_rel).filter(|p| p.is_file())
    }

    /// Convenience resolver given `car_folder` (e.g. `"BMW_M1"`) and a texture filename or
    /// relative path (e.g. `"BMW_M1_external_mud.dds"` or `"textures/BMW_M1_external_mud.dds"`).
    #[must_use]
    pub fn resolve_for_car(
        &self,
        car_folder: &str,
        tex_name_or_rel: &str,
        surface: MudSurfaceKind,
        is_wet: bool,
    ) -> Option<PathBuf> {
        let norm = normalize_rel_path(tex_name_or_rel);
        let lower = norm.to_ascii_lowercase();
        if lower.starts_with("cars/") {
            return self.resolve(&norm, surface, is_wet);
        }
        if lower.starts_with("textures/") {
            let full = format!("cars/{car_folder}/{norm}");
            return self.resolve(&full, surface, is_wet);
        }
        let fname = Path::new(&norm)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(&norm);
        let full = format!("cars/{car_folder}/textures/{fname}");
        self.resolve(&full, surface, is_wet)
    }
}

// ---------------------------------------------------------------------------
// 4. `Plugins/RBRHUD/texture_migrations.ini`
// ---------------------------------------------------------------------------

/// Parsed `Plugins/RBRHUD/texture_migrations.ini` UV-region migration table
/// (`RBRHUD.dll!0x10335270..0x103360e0`, `0x103402aa..0x10340a30`).
#[derive(Debug, Clone, Default)]
pub struct TextureMigrationTable {
    /// Keyed by ASCII-lowercase target texture filename (e.g. `"126p_internal.dds"`).
    /// Stores raw `[x1, y1, x2, y2]` rects in `[0, 1]` UV space.
    pub rects_by_texture: BTreeMap<String, Vec<[f32; 4]>>,
}

impl TextureMigrationTable {
    /// Loads `Plugins/RBRHUD/texture_migrations.ini` if present.
    #[must_use]
    pub fn load(game_root: &Path) -> Option<Self> {
        let root = rbrhud_root(game_root)?;
        let path = resolve_path_ci(&root, "texture_migrations.ini")?;
        let text = read_text_utf8_or_latin1(&path)?;
        Some(Self::parse(&text))
    }

    /// Parses `texture_migrations.ini` text.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        let mut rects_by_texture = BTreeMap::new();
        for (sec, kvs) in parse_ordered_sections(text) {
            let key = normalize_rel_path(&sec);
            let fname = Path::new(&key)
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or(&key)
                .to_ascii_lowercase();
            if fname.is_empty() {
                continue;
            }
            let Some(raw) = kv_get(&kvs, "migrations") else {
                continue;
            };
            let mut rects = Vec::new();
            for chunk in raw.split(';') {
                let c = chunk.trim();
                if c.is_empty() {
                    continue;
                }
                if let Some(r) = parse_f32_csv_4(c) {
                    rects.push(r);
                }
            }
            if !rects.is_empty() {
                rects_by_texture.insert(fname, rects);
            }
        }
        Self { rects_by_texture }
    }

    /// Returns all raw migration rects for `texture_filename` (case-insensitive).
    #[must_use]
    pub fn raw_rects(&self, texture_filename: &str) -> &[[f32; 4]] {
        let norm = normalize_rel_path(texture_filename);
        let fname = Path::new(&norm)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(&norm)
            .to_ascii_lowercase();
        self.rects_by_texture
            .get(&fname)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Returns strictly valid (`x1 < x2 && y1 < y2`, clamped to `[0, 1]`) rects for
    /// `texture_filename`, matching retail `StretchRect` skip of degenerate/inverted rects
    /// (`Audi_Sport_Quattro_internal.dds` #3 zero-height and `205-t16_e1_internal.dds` #2 inverted).
    #[must_use]
    pub fn valid_rects(&self, texture_filename: &str) -> Vec<[f32; 4]> {
        self.raw_rects(texture_filename)
            .iter()
            .filter_map(|&[x1, y1, x2, y2]| {
                if !(x1.is_finite() && y1.is_finite() && x2.is_finite() && y2.is_finite()) {
                    return None;
                }
                if x1 >= x2 || y1 >= y2 {
                    return None;
                }
                let cx1 = x1.clamp(0.0, 1.0);
                let cy1 = y1.clamp(0.0, 1.0);
                let cx2 = x2.clamp(0.0, 1.0);
                let cy2 = y2.clamp(0.0, 1.0);
                if cx1 < cx2 && cy1 < cy2 {
                    Some([cx1, cy1, cx2, cy2])
                } else {
                    None
                }
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------
// 5. Shared Atlas Manifest (`[MAIN]`, `[Objects]`, `simplefont` / `charset`)
// ---------------------------------------------------------------------------

/// Pixel-space rectangle inside an atlas texture (top-left origin, `+x` right, `+y` down).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrHudRect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

/// Ordered 13-character horizontal strip for `simplefont=` / `fontsimple=`
/// (`RBRHUD.dll!0x103fae3c..0x103fb3c7`).
pub const SIMPLE_FONT_CHARS: [char; 13] = [
    '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', ':', '.', '-',
];

/// Font atlas definition inside a `textures/*.ini` manifest.
#[derive(Debug, Clone, PartialEq)]
pub enum RbrHudFont {
    /// 13 equal-width horizontal cells (`w / 13.0` float stride) for `"0123456789:.-"`.
    SimpleFont(RbrHudRect),
    /// Explicit ASCII code-point sub-rects relative to `(origin_x, origin_y)`.
    Charset {
        origin_x: f32,
        origin_y: f32,
        width: f32,
        height: f32,
        glyphs: BTreeMap<u8, RbrHudRect>,
    },
}

impl RbrHudFont {
    /// Resolves the absolute pixel rect inside the atlas texture for ASCII character `ch`.
    #[must_use]
    pub fn glyph_rect(&self, ch: char) -> Option<RbrHudRect> {
        match self {
            Self::SimpleFont(strip) => {
                let idx = SIMPLE_FONT_CHARS.iter().position(|&c| c == ch)?;
                let cell_w = strip.w / 13.0;
                Some(RbrHudRect {
                    x: strip.x + cell_w * idx as f32,
                    y: strip.y,
                    w: cell_w,
                    h: strip.h,
                })
            }
            Self::Charset {
                origin_x,
                origin_y,
                glyphs,
                ..
            } => {
                if !ch.is_ascii() {
                    return None;
                }
                let rel = glyphs.get(&(ch as u8))?;
                Some(RbrHudRect {
                    x: *origin_x + rel.x,
                    y: *origin_y + rel.y,
                    w: rel.w,
                    h: rel.h,
                })
            }
        }
    }

    /// Fallback space advance width when `' '` (ASCII 32) is absent from a font.
    #[must_use]
    pub fn space_advance_px(&self) -> f32 {
        match self {
            Self::SimpleFont(strip) => (strip.w / 13.0).max(1.0),
            Self::Charset { glyphs, .. } => {
                if let Some(sp) = glyphs.get(&b' ') {
                    sp.w.max(1.0)
                } else if let Some(zero) = glyphs.get(&b'0') {
                    (zero.w * 0.6).max(1.0)
                } else {
                    glyphs
                        .values()
                        .next()
                        .map_or(8.0, |g| (g.w * 0.6).max(1.0))
                }
            }
        }
    }
}

/// Parsed RBRHUD texture atlas manifest (`textures/*.ini`) shared by 3D gauges and 2D overlays.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudAtlas {
    /// Relative path to atlas image (`[MAIN] texture=...`, normalized with `/`).
    pub texture_rel: String,
    /// Sprite rects keyed by ASCII-lowercase normalized sprite name.
    pub objects: BTreeMap<String, RbrHudRect>,
    /// Font definitions keyed by ASCII-lowercase normalized font name.
    pub fonts: BTreeMap<String, RbrHudFont>,
}

impl RbrHudAtlas {
    /// Parses an atlas `.ini` manifest.
    pub fn parse(text: &str) -> Result<Self, FormatError> {
        let mut texture_rel = String::new();
        let mut objects = BTreeMap::new();
        let mut fonts = BTreeMap::new();

        for (sec, kvs) in parse_ordered_sections(text) {
            let sec_lower = sec.to_ascii_lowercase();
            if sec_lower == "main" {
                if let Some(t) = kv_get(&kvs, "texture") {
                    texture_rel = normalize_rel_path(t);
                }
            } else if sec_lower == "objects" {
                for (k, v) in kvs {
                    if let Some([x, y, w, h]) = parse_f32_csv_4(&v) {
                        let key = normalize_rel_path(&k).to_ascii_lowercase();
                        objects.insert(key, RbrHudRect { x, y, w, h });
                    }
                }
            } else if !sec_lower.is_empty() {
                // Font section: accept both `simplefont=` and the shipped typo `fontsimple=`
                // (`PORSCHE911GT3RS/textures/defaultatlas.ini`).
                if let Some(sf) = kv_get(&kvs, "simplefont").or_else(|| kv_get(&kvs, "fontsimple"))
                    && let Some([x, y, w, h]) = parse_f32_csv_4(sf)
                {
                    let key = normalize_rel_path(&sec).to_ascii_lowercase();
                    fonts.insert(key, RbrHudFont::SimpleFont(RbrHudRect { x, y, w, h }));
                } else if let Some(cs) = kv_get(&kvs, "charset")
                    && let Some([cx, cy, cw, ch]) = parse_f32_csv_4(cs)
                {
                    let mut glyphs = BTreeMap::new();
                    for (k, v) in &kvs {
                        if k.eq_ignore_ascii_case("charset") {
                            continue;
                        }
                        if let Ok(code) = k.trim().parse::<u8>()
                            && let Some([rx, ry, rw, rh]) = parse_f32_csv_4(v)
                        {
                            glyphs.insert(
                                code,
                                RbrHudRect {
                                    x: rx,
                                    y: ry,
                                    w: rw,
                                    h: rh,
                                },
                            );
                        }
                    }
                    let key = normalize_rel_path(&sec).to_ascii_lowercase();
                    fonts.insert(
                        key,
                        RbrHudFont::Charset {
                            origin_x: cx,
                            origin_y: cy,
                            width: cw,
                            height: ch,
                            glyphs,
                        },
                    );
                }
            }
        }

        if texture_rel.is_empty() {
            return Err(FormatError::InvalidData {
                context: "RbrHudAtlas",
                detail: "missing [MAIN] texture= entry".to_string(),
            });
        }

        Ok(Self {
            texture_rel,
            objects,
            fonts,
        })
    }

    /// Looks up a sprite rectangle by name (case-insensitive, `\`→`/`, with basename fallback
    /// for legacy sub-path texture refs such as `Gears\GearR.png` → `GearR.png`).
    #[must_use]
    pub fn object(&self, name: &str) -> Option<RbrHudRect> {
        let key = normalize_rel_path(name).to_ascii_lowercase();
        if let Some(&r) = self.objects.get(&key) {
            return Some(r);
        }
        let base = Path::new(&key).file_name()?.to_str()?;
        self.objects.get(base).copied()
    }

    /// Looks up a font definition by name (case-insensitive, `\`→`/`, with basename fallback).
    #[must_use]
    pub fn font(&self, name: &str) -> Option<&RbrHudFont> {
        let key = normalize_rel_path(name).to_ascii_lowercase();
        if let Some(f) = self.fonts.get(&key) {
            return Some(f);
        }
        let base = Path::new(&key).file_name()?.to_str()?;
        self.fonts.get(base)
    }
}

// ---------------------------------------------------------------------------
// 6. Shared Drawables, Effects, & DirtyRegions (3D Gauges + 2D Overlays)
// ---------------------------------------------------------------------------

/// Rectangular region cleared from clean base texture before drawing live 3D gauges.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RbrHudDirtyRegion {
    pub left: u32,
    pub top: u32,
    pub right: u32,
    pub bottom: u32,
}

/// Telemetry predicate shared by `Simple` drawables and `Effect` sections (`RBRHUD.dll!0x1032ea5f`).
#[derive(Debug, Clone, PartialEq)]
pub enum RbrHudPredicate {
    /// Truthy boolean evaluation (`val != 0.0` or non-empty string).
    Truthy,
    /// Numeric value `>= threshold`.
    Threshold(f32),
    /// Numeric value `<= limit`.
    Limit(f32),
    /// Exact numeric equality (with small float tolerance for integer telemetry like `Gear`).
    EqualNum(f32),
    /// Case-insensitive string equality (e.g. `RSF.CarId` / gear labels).
    EqualStr(String),
    /// Inclusive numeric range `min <= val <= max`.
    Range { min: f32, max: f32 },
}

/// Bitmask of effect actions (`RBRHUD.dll!0x10332976`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RbrHudEffectFlags(pub u8);

impl RbrHudEffectFlags {
    pub const BLINK: u8 = 1 << 0;
    pub const COLOUR_CHANGE: u8 = 1 << 1;
    pub const PULSE: u8 = 1 << 2;
    pub const SHOW: u8 = 1 << 3;
    pub const HIDE: u8 = 1 << 4;

    #[must_use]
    pub fn parse(raw: &str) -> Self {
        let mut bits = 0u8;
        for tok in raw.split('|') {
            match tok.trim().to_ascii_lowercase().as_str() {
                "blink" => bits |= Self::BLINK,
                "colourchange" | "colorchange" => bits |= Self::COLOUR_CHANGE,
                "pulse" => bits |= Self::PULSE,
                "show" => bits |= Self::SHOW,
                "hide" => bits |= Self::HIDE,
                _ => {}
            }
        }
        Self(bits)
    }

    #[must_use]
    pub const fn has(self, flag: u8) -> bool {
        (self.0 & flag) != 0
    }
}

/// Reusable `type = Effect` definition referenced by drawables via `effect = name1,name2`.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudEffect {
    /// Original section name.
    pub name: String,
    /// Pipe-separated action flags.
    pub flags: RbrHudEffectFlags,
    /// Telemetry variable key (e.g. `"UpShift"`, `"CountdownTimer"`).
    pub data: String,
    /// Activation predicate.
    pub predicate: RbrHudPredicate,
    /// Blink half-period / interval in milliseconds (`blinkspeed`).
    pub blink_speed_ms: f32,
    /// Pulse cycle interval in milliseconds (`pulsespeed`).
    pub pulse_speed_ms: f32,
    /// Replacement ARGB tint when `COLOUR_CHANGE` is active.
    pub new_colour: [f32; 4],
}

/// Clip direction for `type = Expanding` drawables (`RBRHUD.dll!0x103f6530`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrHudExpandDir {
    Left,
    Right,
    Up,
    Down,
}

impl RbrHudExpandDir {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "left" => Self::Left,
            "up" => Self::Up,
            "down" => Self::Down,
            _ => Self::Right,
        }
    }
}

/// Text formatting mode for `type = Number` drawables (`RBRHUD.dll!0x105517dc..0x10551888`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrHudNumberFormat {
    Whole,
    RoundedWhole,
    Decimal1,
    Decimal2,
    Percentage,
    Padded1,
    Padded2,
    Padded3,
    Padded4,
    PaddedSpace2,
    PaddedSpace3,
    PaddedSpace4,
    TimeMinSec,
    TimeMinSecM,
    TimeMinSecMs,
    TimeMinSecMsc,
    TimeHoursMin,
    TimeHoursMinSec,
}

impl RbrHudNumberFormat {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "roundedwhole" => Self::RoundedWhole,
            "decimal1" => Self::Decimal1,
            "decimal2" => Self::Decimal2,
            "percentage" => Self::Percentage,
            "padded1" => Self::Padded1,
            "padded2" => Self::Padded2,
            "padded3" => Self::Padded3,
            "padded4" => Self::Padded4,
            "paddedspace2" => Self::PaddedSpace2,
            "paddedspace3" => Self::PaddedSpace3,
            "paddedspace4" => Self::PaddedSpace4,
            "timeminsec" => Self::TimeMinSec,
            "timeminsecm" => Self::TimeMinSecM,
            "timeminsecms" => Self::TimeMinSecMs,
            "timeminsecmsc" => Self::TimeMinSecMsc,
            "timehoursmin" => Self::TimeHoursMin,
            "timehoursminsec" => Self::TimeHoursMinSec,
            _ => Self::Whole,
        }
    }
}

/// Horizontal text alignment for `type = Number`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrHudJustification {
    Left,
    Center,
    Right,
}

impl RbrHudJustification {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "center" | "centre" => Self::Center,
            "right" => Self::Right,
            _ => Self::Left,
        }
    }
}

/// Reduction mode for `type = Damage` (`RBRHUD.dll!0x103126f3..0x103127a0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrHudDamageCalcMode {
    /// `0` — worst part level (`max`).
    Max,
    /// `1` — integer average level (`sum / count`).
    Avg,
    /// `2` — best part level (`min`).
    Min,
    /// Unrecognized mode (e.g. shipped `BeamNG.element` `84`) — leaves level at `0`,
    /// rendering the drawable's default `colour`.
    Invalid(i32),
}

impl RbrHudDamageCalcMode {
    #[must_use]
    pub const fn from_raw(v: i32) -> Self {
        match v {
            0 => Self::Max,
            1 => Self::Avg,
            2 => Self::Min,
            other => Self::Invalid(other),
        }
    }
}

/// Per-level display rule (`damageleveldisp0..4 = AARRGGBB,blink`) on `type = Damage`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrHudDamageDisp {
    pub colour: [f32; 4],
    pub blink: bool,
}

impl Default for RbrHudDamageDisp {
    fn default() -> Self {
        Self {
            colour: [1.0, 1.0, 1.0, 1.0],
            blink: false,
        }
    }
}

/// Common spatial, mode, tint, and effect fields shared by every RBRHUD drawable.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudDrawableCommon {
    /// Section name.
    pub name: String,
    /// Mode filter (`0` = always visible, `>= 1` = visible only when `active_mode == mode`).
    pub mode: u32,
    /// Top-left anchor X (gauge pixels or element-local 1080p pixels).
    pub xpos: f32,
    /// Top-left anchor Y (gauge pixels or element-local 1080p pixels).
    pub ypos: f32,
    /// Uniform scale factor (default `1.0`).
    pub scale: f32,
    /// Static rotation in degrees (clockwise in screen/texture +Y-down space, default `0.0`).
    pub rotation_deg: f32,
    /// Base RGBA tint (`colour = AARRGGBB`, default white `[1, 1, 1, 1]`).
    pub colour: [f32; 4],
    /// Lowercase referenced `Effect` names (evaluated left-to-right).
    pub effects: Vec<String>,
    /// Multi-effect visibility combiner: `false` = `AND` (retail default `mode 0`), `true` = `OR`.
    pub effect_eval_or: bool,
}

/// Specific drawable payload shared between 3D cockpit gauges and 2D overlays.
#[derive(Debug, Clone, PartialEq)]
pub enum RbrHudDrawableKind {
    /// Baked once onto the clean base texture at load (`type = permanent`).
    Permanent { texture: String },
    /// Unconditional sprite (`type = Static`).
    Static { texture: String },
    /// Predicate-gated sprite (`type = Simple`, or expanded from `type = Gears`).
    Simple {
        data: String,
        texture: String,
        predicate: RbrHudPredicate,
    },
    /// Rotating needle / dial (`type = Rotating`).
    Rotating {
        data: String,
        texture: String,
        /// Optional unscaled pivot offset in sprite pixels (`xpivot, ypivot`); defaults to center.
        pivot: Option<[f32; 2]>,
        /// Piecewise-linear `(value, angle_deg)` control points.
        points: Vec<(f32, f32)>,
        /// When `true`, snaps directly without 90 Hz spring-damper smoothing.
        digital: bool,
        /// Spring speed multiplier (`rotationspeed`, default `10.0`).
        rotation_speed: f32,
        /// Spring stiffness `k` (`springconstant`, default `30.0`, `RBRHUD.dll!0x10326e33`).
        spring_constant: f32,
        /// Damping ratio `zeta` (`dampingratio`, default `2.0`, `RBRHUD.dll!0x10326e33`).
        damping_ratio: f32,
    },
    /// Rect + UV clipped progress bar (`type = Expanding`).
    Expanding {
        data: String,
        texture: String,
        direction: RbrHudExpandDir,
        /// Piecewise-linear `(value, fraction_01)` control points (may be ascending or descending).
        points: Vec<(f32, f32)>,
    },
    /// Radial square-perimeter triangle fan (`type = Pie`).
    Pie {
        data: String,
        texture: String,
        /// Piecewise-linear `(value, angle_deg)` control points.
        points: Vec<(f32, f32)>,
    },
    /// Piecewise-linear ARGB tint interpolation (`type = Colour`).
    Colour {
        data: String,
        texture: String,
        stops: Vec<(f32, [f32; 4])>,
    },
    /// Multi-part car damage indicator (`type = Damage`).
    Damage {
        texture: String,
        parts: Vec<String>,
        levels: [RbrHudDamageDisp; 5],
        calc_mode: RbrHudDamageCalcMode,
    },
    /// Formatted telemetry number or static text label (`type = Number`).
    Number {
        data: Option<String>,
        font: String,
        format: RbrHudNumberFormat,
        justification: RbrHudJustification,
        prefix: Option<String>,
        suffix: Option<String>,
    },
}

/// One parsed drawable in painter's order.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudDrawable {
    pub common: RbrHudDrawableCommon,
    pub kind: RbrHudDrawableKind,
}

fn parse_predicate(kvs: &[(String, String)]) -> RbrHudPredicate {
    if let (Some(rmin), Some(rmax)) = (kv_f32(kvs, "rangemin"), kv_f32(kvs, "rangemax")) {
        return RbrHudPredicate::Range {
            min: rmin,
            max: rmax,
        };
    }
    if let Some(eq) = kv_get(kvs, "equal")
        && !eq.is_empty()
    {
        if let Ok(n) = eq.parse::<f32>()
            && n.is_finite()
        {
            return RbrHudPredicate::EqualNum(n);
        }
        return RbrHudPredicate::EqualStr(eq.to_string());
    }
    if let Some(th) = kv_f32(kvs, "threshold") {
        return RbrHudPredicate::Threshold(th);
    }
    if let Some(lim) = kv_f32(kvs, "limit") {
        return RbrHudPredicate::Limit(lim);
    }
    RbrHudPredicate::Truthy
}

fn parse_rotation_points(kvs: &[(String, String)]) -> Vec<(f32, f32)> {
    let mut pts = Vec::new();
    for i in 0..8 {
        let deg_k = format!("rotation{i}deg");
        let val_k = format!("rotation{i}value");
        if let (Some(deg), Some(val)) = (kv_f32(kvs, &deg_k), kv_f32(kvs, &val_k)) {
            pts.push((val, deg));
        }
    }
    if pts.is_empty()
        && let (Some(s_deg), Some(s_val), Some(e_deg), Some(e_val)) = (
            kv_f32(kvs, "rotationstartdeg"),
            kv_f32(kvs, "rotationstartvalue"),
            kv_f32(kvs, "rotationenddeg"),
            kv_f32(kvs, "rotationendvalue"),
        )
    {
        pts.push((s_val, s_deg));
        pts.push((e_val, e_deg));
    }
    pts
}

fn parse_expand_points(kvs: &[(String, String)]) -> Vec<(f32, f32)> {
    let mut pts = Vec::new();
    for i in 0..8 {
        let val_k = format!("expandmap{i}value");
        let exp_k = format!("expandmap{i}expand");
        if let (Some(val), Some(exp)) = (kv_f32(kvs, &val_k), kv_f32(kvs, &exp_k)) {
            pts.push((val, exp));
        }
    }
    if pts.is_empty()
        && let (Some(s_val), Some(e_val)) = (
            kv_f32(kvs, "expandstartvalue"),
            kv_f32(kvs, "expandendvalue"),
        )
    {
        pts.push((s_val, 0.0));
        pts.push((e_val, 1.0));
    }
    pts
}

fn parse_colour_stops(kvs: &[(String, String)]) -> Vec<(f32, [f32; 4])> {
    let mut stops = Vec::new();
    for i in 0..16 {
        let val_k = format!("value{i}");
        let col_k = format!("colour{i}");
        let col_k_alt = format!("color{i}");
        let col_s = kv_get(kvs, &col_k).or_else(|| kv_get(kvs, &col_k_alt));
        if let (Some(val), Some(cs)) = (kv_f32(kvs, &val_k), col_s)
            && let Some(rgba) = parse_argb_hex(cs)
        {
            stops.push((val, rgba));
        }
    }
    if stops.is_empty()
        && let (Some(sv), Some(sc), Some(ev), Some(ec)) = (
            kv_f32(kvs, "colourstartvalue").or_else(|| kv_f32(kvs, "colorstartvalue")),
            kv_get(kvs, "colourstart")
                .or_else(|| kv_get(kvs, "colorstart"))
                .and_then(parse_argb_hex),
            kv_f32(kvs, "colourendvalue").or_else(|| kv_f32(kvs, "colorendvalue")),
            kv_get(kvs, "colourend")
                .or_else(|| kv_get(kvs, "colorend"))
                .and_then(parse_argb_hex),
        )
    {
        stops.push((sv, sc));
        stops.push((ev, ec));
    }
    stops
}

fn parse_damage_disp(raw: &str) -> RbrHudDamageDisp {
    let mut parts = raw.split(',');
    let col_str = parts.next().unwrap_or("ffffffff").trim();
    let blink_str = parts.next().unwrap_or("0").trim();
    RbrHudDamageDisp {
        colour: parse_argb_hex(col_str).unwrap_or([1.0, 1.0, 1.0, 1.0]),
        blink: parse_bool_stoi(blink_str).unwrap_or(false),
    }
}

fn parse_common(sec_name: &str, kvs: &[(String, String)]) -> RbrHudDrawableCommon {
    let effects = kv_get(kvs, "effect")
        .map(|raw| {
            raw.split(',')
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty())
                .collect()
        })
        .unwrap_or_default();
    let effect_eval_or = kv_i32(kvs, "effectevaluationmode").is_some_and(|m| m != 0);
    RbrHudDrawableCommon {
        name: sec_name.to_string(),
        mode: kv_u32(kvs, "mode").unwrap_or(0),
        xpos: kv_f32(kvs, "xpos").unwrap_or(0.0),
        ypos: kv_f32(kvs, "ypos").unwrap_or(0.0),
        scale: kv_f32(kvs, "scale").unwrap_or(1.0),
        rotation_deg: kv_f32(kvs, "rotation").unwrap_or(0.0),
        colour: kv_get(kvs, "colour")
            .or_else(|| kv_get(kvs, "color"))
            .and_then(parse_argb_hex)
            .unwrap_or([1.0, 1.0, 1.0, 1.0]),
        effects,
        effect_eval_or,
    }
}

fn parse_section_into_lists(
    sec_name: &str,
    kvs: &[(String, String)],
    dirty_regions: &mut Vec<RbrHudDirtyRegion>,
    effects: &mut BTreeMap<String, RbrHudEffect>,
    permanent_drawables: &mut Vec<RbrHudDrawable>,
    drawables: &mut Vec<RbrHudDrawable>,
) {
    let Some(ty_raw) = kv_get(kvs, "type") else {
        return;
    };
    let ty = ty_raw.trim().to_ascii_lowercase();
    match ty.as_str() {
        "dirtyregion" => {
            let left = kv_f32(kvs, "left").unwrap_or(0.0).max(0.0) as u32;
            let top = kv_f32(kvs, "top").unwrap_or(0.0).max(0.0) as u32;
            let right = kv_f32(kvs, "right").unwrap_or(0.0).max(0.0) as u32;
            let bottom = kv_f32(kvs, "bottom").unwrap_or(0.0).max(0.0) as u32;
            if right > left && bottom > top {
                dirty_regions.push(RbrHudDirtyRegion {
                    left,
                    top,
                    right,
                    bottom,
                });
            }
        }
        "effect" => {
            let flags = kv_get(kvs, "effecttype")
                .map(RbrHudEffectFlags::parse)
                .unwrap_or_default();
            let eff = RbrHudEffect {
                name: sec_name.to_string(),
                flags,
                data: kv_get(kvs, "data").unwrap_or("").to_string(),
                predicate: parse_predicate(kvs),
                blink_speed_ms: kv_f32(kvs, "blinkspeed").unwrap_or(500.0).max(1.0),
                pulse_speed_ms: kv_f32(kvs, "pulsespeed").unwrap_or(500.0).max(1.0),
                new_colour: kv_get(kvs, "newcolour")
                    .or_else(|| kv_get(kvs, "newcolor"))
                    .and_then(parse_argb_hex)
                    .unwrap_or([1.0, 1.0, 1.0, 1.0]),
            };
            effects.insert(sec_name.to_ascii_lowercase(), eff);
        }
        "permanent" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                permanent_drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Permanent {
                        texture: normalize_rel_path(tex),
                    },
                });
            }
        }
        "static" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Static {
                        texture: normalize_rel_path(tex),
                    },
                });
            }
        }
        "simple" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Simple {
                        data: kv_get(kvs, "data").unwrap_or("").to_string(),
                        texture: normalize_rel_path(tex),
                        predicate: parse_predicate(kvs),
                    },
                });
            }
        }
        "gears" => {
            // Legacy `Type=Gears` (`mini_wrc01b/default/config1.ini`): auto-expands
            // `GearR, GearN, Gear1..Gear8` into `Simple(Gear, EqualNum(0..=9))`
            // matching `RBRHUD.dll!0x105514a2`.
            let base = parse_common(sec_name, kvs);
            let slots: [(&str, f32); 10] = [
                ("gearr", 0.0),
                ("gearn", 1.0),
                ("gear1", 2.0),
                ("gear2", 3.0),
                ("gear3", 4.0),
                ("gear4", 5.0),
                ("gear5", 6.0),
                ("gear6", 7.0),
                ("gear7", 8.0),
                ("gear8", 9.0),
            ];
            for (k, gear_val) in slots {
                if let Some(tex) = kv_get(kvs, k)
                    && !tex.is_empty()
                {
                    let mut c = base.clone();
                    c.name = format!("{sec_name}_{k}");
                    drawables.push(RbrHudDrawable {
                        common: c,
                        kind: RbrHudDrawableKind::Simple {
                            data: "Gear".to_string(),
                            texture: normalize_rel_path(tex),
                            predicate: RbrHudPredicate::EqualNum(gear_val),
                        },
                    });
                }
            }
        }
        "rotating" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                let pivot = match (kv_f32(kvs, "xpivot"), kv_f32(kvs, "ypivot")) {
                    (Some(px), Some(py)) => Some([px, py]),
                    _ => None,
                };
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Rotating {
                        data: kv_get(kvs, "data").unwrap_or("").to_string(),
                        texture: normalize_rel_path(tex),
                        pivot,
                        points: parse_rotation_points(kvs),
                        digital: kv_bool_exact_one(kvs, "digital"),
                        // Exact `RBRHUD.dll!0x1032704e..0x103270c9`, `0x103273bf`, `0x103276a9`
                        // (`A1-O4-1`): `strtof` stored unclamped (e.g. `bmw_m3_e30` uses `0.05`/`0.02`).
                        rotation_speed: kv_f32(kvs, "rotationspeed").unwrap_or(10.0),
                        spring_constant: kv_f32(kvs, "springconstant").unwrap_or(30.0),
                        damping_ratio: kv_f32(kvs, "dampingratio").unwrap_or(2.0),
                    },
                });
            }
        }
        "expanding" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                let direction = kv_get(kvs, "direction")
                    .map(RbrHudExpandDir::parse)
                    .unwrap_or(RbrHudExpandDir::Right);
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Expanding {
                        data: kv_get(kvs, "data").unwrap_or("").to_string(),
                        texture: normalize_rel_path(tex),
                        direction,
                        points: parse_expand_points(kvs),
                    },
                });
            }
        }
        "pie" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Pie {
                        data: kv_get(kvs, "data").unwrap_or("").to_string(),
                        texture: normalize_rel_path(tex),
                        points: parse_rotation_points(kvs),
                    },
                });
            }
        }
        "colour" | "color" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Colour {
                        data: kv_get(kvs, "data").unwrap_or("").to_string(),
                        texture: normalize_rel_path(tex),
                        stops: parse_colour_stops(kvs),
                    },
                });
            }
        }
        "damage" => {
            if let Some(tex) = kv_get(kvs, "texture")
                && !tex.is_empty()
            {
                let parts = kv_get(kvs, "damage_telemetry")
                    .map(|raw| {
                        raw.split(',')
                            .map(|s| s.trim().to_string())
                            .filter(|s| !s.is_empty())
                            .collect()
                    })
                    .unwrap_or_default();
                let mut levels = [RbrHudDamageDisp::default(); 5];
                for (i, slot) in levels.iter_mut().enumerate() {
                    let key = format!("damageleveldisp{i}");
                    if let Some(raw) = kv_get(kvs, &key) {
                        *slot = parse_damage_disp(raw);
                    }
                }
                let calc_mode =
                    RbrHudDamageCalcMode::from_raw(kv_i32(kvs, "damagecalcmode").unwrap_or(0));
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Damage {
                        texture: normalize_rel_path(tex),
                        parts,
                        levels,
                        calc_mode,
                    },
                });
            }
        }
        "number" => {
            if let Some(font) = kv_get(kvs, "font")
                && !font.is_empty()
            {
                let data = kv_get(kvs, "data")
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty());
                let format = kv_get(kvs, "format")
                    .map(RbrHudNumberFormat::parse)
                    .unwrap_or(RbrHudNumberFormat::Whole);
                let justification = kv_get(kvs, "justification")
                    .map(RbrHudJustification::parse)
                    .unwrap_or(RbrHudJustification::Left);
                let prefix_enabled = kv_bool_strict_true(kvs, "prefixenabled");
                let suffix_enabled = kv_bool_strict_true(kvs, "suffixenabled");
                let prefix = kv_get(kvs, "prefix")
                    .filter(|s| !s.is_empty() && prefix_enabled)
                    .map(str::to_string);
                let suffix = kv_get(kvs, "suffix")
                    .filter(|s| !s.is_empty() && suffix_enabled)
                    .map(str::to_string);
                drawables.push(RbrHudDrawable {
                    common: parse_common(sec_name, kvs),
                    kind: RbrHudDrawableKind::Number {
                        data,
                        font: normalize_rel_path(font),
                        format,
                        justification,
                        prefix,
                        suffix,
                    },
                });
            }
        }
        _ => {}
    }
}

// ---------------------------------------------------------------------------
// 7. 3D Cockpit Gauges (`Plugins/RBRHUD/gauges/<car>/<variant>/config1..4.ini`)
// ---------------------------------------------------------------------------

/// Parsed single 3D cockpit gauge config (`config1..4.ini`).
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudGaugeConfig {
    /// Author string from `[main]`.
    pub author: String,
    /// Optional description string.
    pub description: String,
    /// Car `.dds` texture filename targeted for replacement (`[main] texture=`).
    pub target_texture: String,
    /// Relative path to remapped base texture (`[main] remapped=`).
    pub remapped_rel: String,
    /// Relative path to atlas `.ini` manifest (`[main] atlas=`).
    pub atlas_rel: String,
    /// Optional relative path to dual-layer emissive mask `.dds` (`[main] emissive_mask=`).
    pub emissive_mask_rel: Option<String>,
    /// Dirty regions copied from clean base to live RT each frame.
    pub dirty_regions: Vec<RbrHudDirtyRegion>,
    /// Named effects keyed by lowercase section name.
    pub effects: BTreeMap<String, RbrHudEffect>,
    /// `type = permanent` drawables baked once onto the base texture at load.
    pub permanent_drawables: Vec<RbrHudDrawable>,
    /// Per-frame drawables in exact painter's order.
    pub drawables: Vec<RbrHudDrawable>,
    /// Highest non-zero `mode` referenced by any drawable (`>= 1`).
    pub max_mode: u32,
}

impl RbrHudGaugeConfig {
    /// Parses a `config1..4.ini` file.
    pub fn parse(text: &str) -> Result<Self, FormatError> {
        let mut author = String::new();
        let mut description = String::new();
        let mut target_texture = String::new();
        let mut remapped_rel = String::new();
        let mut atlas_rel = String::new();
        let mut emissive_mask_rel = None;

        let mut dirty_regions = Vec::new();
        let mut effects = BTreeMap::new();
        let mut permanent_drawables = Vec::new();
        let mut drawables = Vec::new();

        for (sec, kvs) in parse_ordered_sections(text) {
            if sec.eq_ignore_ascii_case("main") {
                if let Some(v) = kv_get(&kvs, "author") {
                    author = v.to_string();
                }
                if let Some(v) = kv_get(&kvs, "description") {
                    description = v.to_string();
                }
                if let Some(v) = kv_get(&kvs, "texture") {
                    target_texture = normalize_rel_path(v);
                }
                if let Some(v) = kv_get(&kvs, "remapped") {
                    remapped_rel = normalize_rel_path(v);
                }
                if let Some(v) = kv_get(&kvs, "atlas") {
                    atlas_rel = normalize_rel_path(v);
                }
                if let Some(v) = kv_get(&kvs, "emissive_mask")
                    && !v.trim().is_empty()
                {
                    emissive_mask_rel = Some(normalize_rel_path(v));
                }
            } else {
                parse_section_into_lists(
                    &sec,
                    &kvs,
                    &mut dirty_regions,
                    &mut effects,
                    &mut permanent_drawables,
                    &mut drawables,
                );
            }
        }

        if target_texture.is_empty() || remapped_rel.is_empty() || atlas_rel.is_empty() {
            return Err(FormatError::InvalidData {
                context: "RbrHudGaugeConfig",
                detail: format!(
                    "missing required [main] keys (texture={target_texture:?}, remapped={remapped_rel:?}, atlas={atlas_rel:?})"
                ),
            });
        }

        let max_mode = drawables
            .iter()
            .map(|d| d.common.mode)
            .max()
            .unwrap_or(1)
            .max(1);

        Ok(Self {
            author,
            description,
            target_texture,
            remapped_rel,
            atlas_rel,
            emissive_mask_rel,
            dirty_regions,
            effects,
            permanent_drawables,
            drawables,
            max_mode,
        })
    }

    /// Returns `true` if this gauge config has live per-frame drawables & dirty regions.
    #[must_use]
    pub fn is_dynamic(&self) -> bool {
        !self.drawables.is_empty() && !self.dirty_regions.is_empty()
    }
}

/// Fully resolved 3D gauge target ready for GPU texture replacement + offscreen rendering.
#[derive(Debug, Clone)]
pub struct RbrHudCarGaugeTarget {
    /// Parsed `configN.ini`.
    pub config: RbrHudGaugeConfig,
    /// Parsed atlas manifest (`textures/*.ini`).
    pub atlas: RbrHudAtlas,
    /// Resolved path to the atlas image (`.png` or `.dds`).
    pub atlas_texture_path: PathBuf,
    /// Resolved path to the remapped base `.dds` texture.
    pub remapped_path: PathBuf,
    /// Optional resolved path to the dual-layer emissive mask `.dds` texture.
    pub emissive_mask_path: Option<PathBuf>,
}

/// All discovered 3D cockpit gauge targets for one car variant.
#[derive(Debug, Clone)]
pub struct RbrHudCarGauges {
    /// Matched car folder name inside `Plugins/RBRHUD/gauges/`.
    pub car_folder: String,
    /// Active variant directory name (e.g. `"default"`).
    pub variant: String,
    /// All available variant subdirectories for this car.
    pub available_variants: Vec<String>,
    /// Loaded `config1..4.ini` targets (1–4 per car variant).
    pub targets: Vec<RbrHudCarGaugeTarget>,
}

impl RbrHudCarGauges {
    /// Discovers and parses 3D cockpit gauges for `car_folder` beneath `Plugins/RBRHUD/gauges/`.
    ///
    /// Ignores stray files at car root (such as `OPEL_MANTA_400/config1.ini`) and resolves
    /// variant selection from `variant_override` → `Plugins/RBRHUD/gauge_selections.ini` → `"default"`.
    #[must_use]
    pub fn discover(
        game_root: &Path,
        car_folder: &str,
        variant_override: Option<&str>,
    ) -> Option<Self> {
        let root = rbrhud_root(game_root)?;
        let gauges_root = resolve_path_ci(&root, "gauges")?;
        let car_dir = resolve_path_ci(&gauges_root, car_folder)?;
        if !car_dir.is_dir() {
            return None;
        }
        let mut available_variants = Vec::new();
        if let Ok(rd) = fs::read_dir(&car_dir) {
            for ent in rd.flatten() {
                let p = ent.path();
                if !p.is_dir() {
                    continue;
                }
                let name = ent.file_name().to_string_lossy().to_string();
                if name.eq_ignore_ascii_case("textures") {
                    continue;
                }
                // Only count directories containing at least one `config1..4.ini`.
                if (1..=4).any(|i| resolve_path_ci(&p, &format!("config{i}.ini")).is_some()) {
                    available_variants.push(name);
                }
            }
        }
        available_variants.sort_by_key(|a| a.to_ascii_lowercase());
        if available_variants.is_empty() {
            return None;
        }

        let selected_variant = variant_override
            .and_then(|wanted| {
                available_variants
                    .iter()
                    .find(|v| v.eq_ignore_ascii_case(wanted))
                    .cloned()
            })
            .or_else(|| {
                load_gauge_selection(&root, car_folder).and_then(|wanted| {
                    available_variants
                        .iter()
                        .find(|v| v.eq_ignore_ascii_case(&wanted))
                        .cloned()
                })
            })
            .or_else(|| {
                available_variants
                    .iter()
                    .find(|v| v.eq_ignore_ascii_case("default"))
                    .cloned()
            })
            .unwrap_or_else(|| available_variants[0].clone());

        let variant_dir = car_dir.join(&selected_variant);
        let mut targets = Vec::new();
        for idx in 1..=4 {
            let Some(cfg_path) = resolve_path_ci(&variant_dir, &format!("config{idx}.ini")) else {
                continue;
            };
            let Ok(cfg_bytes) = fs::read(&cfg_path) else {
                continue;
            };
            let cfg_text = String::from_utf8_lossy(&cfg_bytes);
            let Ok(config) = RbrHudGaugeConfig::parse(&cfg_text) else {
                continue;
            };
            let Some(atlas_ini_path) = resolve_path_ci(&car_dir, &config.atlas_rel)
                .or_else(|| resolve_path_ci(&variant_dir, &config.atlas_rel))
            else {
                continue;
            };
            let Ok(atlas_bytes) = fs::read(&atlas_ini_path) else {
                continue;
            };
            let Ok(atlas) = RbrHudAtlas::parse(&String::from_utf8_lossy(&atlas_bytes)) else {
                continue;
            };
            let Some(atlas_texture_path) = resolve_path_ci(&car_dir, &atlas.texture_rel)
                .or_else(|| resolve_path_ci(&variant_dir, &atlas.texture_rel))
                .or_else(|| {
                    atlas_ini_path
                        .parent()
                        .and_then(|p| resolve_path_ci(p, &atlas.texture_rel))
                })
            else {
                continue;
            };
            let Some(remapped_path) = resolve_path_ci(&car_dir, &config.remapped_rel)
                .or_else(|| resolve_path_ci(&variant_dir, &config.remapped_rel))
            else {
                continue;
            };
            let emissive_mask_path = config.emissive_mask_rel.as_deref().and_then(|rel| {
                resolve_path_ci(&car_dir, rel).or_else(|| resolve_path_ci(&variant_dir, rel))
            });
            targets.push(RbrHudCarGaugeTarget {
                config,
                atlas,
                atlas_texture_path,
                remapped_path,
                emissive_mask_path,
            });
        }

        if targets.is_empty() {
            return None;
        }
        // Variant-wide effect inheritance: shipped multi-config gauges (e.g.
        // `Fiesta_rally3_evo/default/config2.ini` referencing `[shiftblink]` from `config1.ini`)
        // share `Effect` definitions across `config1..4.ini` within the same car variant.
        if targets.len() > 1 {
            let mut shared_effects = BTreeMap::new();
            for tgt in &targets {
                for (k, v) in &tgt.config.effects {
                    shared_effects.entry(k.clone()).or_insert_with(|| v.clone());
                }
            }
            for tgt in &mut targets {
                for (k, v) in &shared_effects {
                    tgt.config
                        .effects
                        .entry(k.clone())
                        .or_insert_with(|| v.clone());
                }
            }
        }
        Some(Self {
            car_folder: car_dir
                .file_name()
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_else(|| car_folder.to_string()),
            variant: selected_variant,
            available_variants,
            targets,
        })
    }
}

fn load_gauge_selection(rbrhud_root: &Path, car_folder: &str) -> Option<String> {
    let path = resolve_path_ci(rbrhud_root, "gauge_selections.ini")?;
    let text = read_text_utf8_or_latin1(&path)?;
    for (_sec, kvs) in parse_ordered_sections(&text) {
        if let Some(v) = kv_get(&kvs, car_folder)
            && !v.trim().is_empty()
        {
            return Some(v.trim().to_string());
        }
    }
    None
}

// ---------------------------------------------------------------------------
// 8. 2D Overlays (`Plugins/RBRHUD/Overlays/*.ini` + `OverlayElements/*.element`)
// ---------------------------------------------------------------------------

/// Element transition animation mode (`transitionin` / `transitionout`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrHudTransition {
    None,
    Fade,
}

impl RbrHudTransition {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        if s.trim().eq_ignore_ascii_case("fade") {
            Self::Fade
        } else {
            Self::None
        }
    }
}

/// One placed element instance inside an `Overlays/*.ini` preset.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudOverlayEntry {
    /// Instance section id (e.g. `"digidash_style0.element"`).
    pub id: String,
    /// Element relative path beneath `Plugins/RBRHUD/OverlayElements/`.
    pub element_rel: String,
    /// Horizontal position in `0..=1000` permille of the centered `16:9` safe box.
    pub xpos: f32,
    /// Vertical position in `0..=1000` permille of the centered `16:9` safe box.
    pub ypos: f32,
    /// Scale multiplier relative to `safe_h / 1080.0`.
    pub scale: f32,
    /// Opacity multiplier (`0.0..=1.0`).
    pub opacity: f32,
    /// Transition when entering the phase.
    pub transition_in: RbrHudTransition,
    /// Transition when leaving the phase.
    pub transition_out: RbrHudTransition,
}

/// Parsed `Plugins/RBRHUD/Overlays/*.ini` preset preserving exact painter's order.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudOverlayPreset {
    /// Preset name from `[main] name=`.
    pub name: String,
    /// Ordered element placements.
    pub entries: Vec<RbrHudOverlayEntry>,
}

impl RbrHudOverlayPreset {
    /// Parses an `Overlays/*.ini` preset file.
    pub fn parse(text: &str) -> Result<Self, FormatError> {
        let mut name = String::new();
        let mut entries = Vec::new();
        for (sec, kvs) in parse_ordered_sections(text) {
            if sec.eq_ignore_ascii_case("main") {
                if let Some(n) = kv_get(&kvs, "name") {
                    name = n.to_string();
                }
            } else if let Some(elem) = kv_get(&kvs, "elementname")
                && !elem.trim().is_empty()
            {
                entries.push(RbrHudOverlayEntry {
                    id: sec,
                    element_rel: normalize_rel_path(elem),
                    xpos: kv_f32(&kvs, "xpos").unwrap_or(0.0),
                    ypos: kv_f32(&kvs, "ypos").unwrap_or(0.0),
                    scale: kv_f32(&kvs, "scale").unwrap_or(1.0),
                    opacity: kv_f32(&kvs, "opacity").unwrap_or(1.0).clamp(0.0, 1.0),
                    transition_in: kv_get(&kvs, "transitionin")
                        .map(RbrHudTransition::parse)
                        .unwrap_or(RbrHudTransition::None),
                    transition_out: kv_get(&kvs, "transitionout")
                        .map(RbrHudTransition::parse)
                        .unwrap_or(RbrHudTransition::None),
                });
            }
        }
        Ok(Self { name, entries })
    }
}

/// Parsed `Plugins/RBRHUD/OverlayElements/**/*.element` widget definition.
#[derive(Debug, Clone, PartialEq)]
pub struct RbrHudElement {
    /// Author from `[main]`.
    pub author: String,
    /// Description from `[main]`.
    pub description: String,
    /// Relative atlas manifest path beneath `OverlayElements/`.
    pub atlas_rel: String,
    /// Retail `autoHideWhenNoDamage` behavior (`RBRHUD.dll!0x10352890..0x1035295d`).
    pub auto_hide_when_no_damage: bool,
    /// Auto-hide reveal duration in seconds (`autohidetime`, default `5.0`).
    pub auto_hide_time_s: f32,
    /// Named effects keyed by lowercase section name.
    pub effects: BTreeMap<String, RbrHudEffect>,
    /// Ordered drawables in exact painter's order.
    pub drawables: Vec<RbrHudDrawable>,
}

impl RbrHudElement {
    /// Parses a `.element` file.
    pub fn parse(text: &str) -> Result<Self, FormatError> {
        let mut author = String::new();
        let mut description = String::new();
        let mut atlas_rel = String::new();
        let mut auto_hide_when_no_damage = false;
        let mut auto_hide_time_s = 5.0f32;
        let mut dirty_regions = Vec::new();
        let mut effects = BTreeMap::new();
        let mut permanent_drawables = Vec::new();
        let mut drawables = Vec::new();

        for (sec, kvs) in parse_ordered_sections(text) {
            if sec.eq_ignore_ascii_case("main") {
                if let Some(v) = kv_get(&kvs, "author") {
                    author = v.to_string();
                }
                if let Some(v) = kv_get(&kvs, "description") {
                    description = v.to_string();
                }
                if let Some(v) = kv_get(&kvs, "atlas") {
                    atlas_rel = normalize_rel_path(v);
                }
                if let Some(b) = kv_bool_exact_lowercase_true(&kvs, "autohidewhennodamage") {
                    auto_hide_when_no_damage = b;
                }
                if let Some(t) = kv_f32(&kvs, "autohidetime") {
                    auto_hide_time_s = t.max(0.0);
                }
            } else {
                parse_section_into_lists(
                    &sec,
                    &kvs,
                    &mut dirty_regions,
                    &mut effects,
                    &mut permanent_drawables,
                    &mut drawables,
                );
            }
        }

        if atlas_rel.is_empty() {
            return Err(FormatError::InvalidData {
                context: "RbrHudElement",
                detail: "missing [main] atlas= entry".to_string(),
            });
        }

        Ok(Self {
            author,
            description,
            atlas_rel,
            auto_hide_when_no_damage,
            auto_hide_time_s,
            effects,
            drawables,
        })
    }
}

/// Centered `16:9` safe box inside an arbitrary viewport (`RBRHUD.dll!0x1034a54a..0x1034a5f5`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrHudSafeBox {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

/// Computes the centered `16:9` safe box inside `(vp_w, vp_h)` matching retail `RBRHUD.dll`.
#[must_use]
pub fn compute_safe_box_16_9(vp_w: f32, vp_h: f32) -> RbrHudSafeBox {
    if !(vp_w.is_finite() && vp_h.is_finite()) || vp_w <= 0.0 || vp_h <= 0.0 {
        return RbrHudSafeBox {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1080.0,
        };
    }
    const ASPECT: f32 = 16.0 / 9.0;
    let vp_aspect = vp_w / vp_h;
    if (vp_aspect - ASPECT).abs() < 1e-4 {
        RbrHudSafeBox {
            x: 0.0,
            y: 0.0,
            w: vp_w,
            h: vp_h,
        }
    } else if vp_aspect > ASPECT {
        let safe_w = (vp_h * ASPECT).floor();
        RbrHudSafeBox {
            x: ((vp_w - safe_w) * 0.5).floor(),
            y: 0.0,
            w: safe_w,
            h: vp_h,
        }
    } else {
        let safe_h = (vp_w / ASPECT).floor();
        RbrHudSafeBox {
            x: 0.0,
            y: ((vp_h - safe_h) * 0.5).floor(),
            w: vp_w,
            h: safe_h,
        }
    }
}

/// Computes `(origin_px, elem_scale)` for an `Overlays/*.ini` element entry inside `safe`
/// (`RBRHUD.dll!0x1034cb15..0x1034cbab`).
#[must_use]
pub fn overlay_element_origin_and_scale(
    safe: RbrHudSafeBox,
    xpos_permille: f32,
    ypos_permille: f32,
    scale: f32,
) -> ([f32; 2], f32) {
    let ox = safe.x + (xpos_permille / 1000.0) * safe.w;
    let oy = safe.y + (ypos_permille / 1000.0) * safe.h;
    let elem_scale = (safe.h / 1080.0) * scale;
    ([ox, oy], elem_scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn game_root() -> Option<PathBuf> {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let root = manifest.parent()?.parent()?.join("out/rbr_game");
        root.join("Plugins/RBRHUD").is_dir().then_some(root)
    }

    #[test]
    fn ordered_parser_preserves_painters_order_and_handles_edge_syntax() {
        let text = "\u{feff}# header comment\n\
            ; semicolon comment\n\
            [main]\n\
            author = Test\n\
            atlas = textures\\atlas.ini\n\
            [z_bg]\n\
            type = Static\n\
            texture = bg\n\
            [a_fg]\n\
            type = Simple\n\
            data = UpShift\n\
            threshold = -500\n\
            texture = fg\n";
        let elem = RbrHudElement::parse(text).expect("parse element");
        assert_eq!(elem.atlas_rel, "textures/atlas.ini");
        assert_eq!(elem.drawables.len(), 2);
        assert_eq!(elem.drawables[0].common.name, "z_bg");
        assert_eq!(elem.drawables[1].common.name, "a_fg");
    }

    #[test]
    fn atlas_simplefont_float_stride_and_fontsimple_typo_and_negative_charset() {
        let ini = "[MAIN]\n\
            texture=textures/a.png\n\
            [Objects]\n\
            Needle=10,20,30,40\n\
            [SpeedFont.png]\n\
            fontsimple=2.8,2,410.5,54\n\
            [Arial_bigdata]\n\
            charset=385,0,604,101\n\
            48=-1  ,0,48,98\n\
            49=48 ,0,48,98\n";
        let atlas = RbrHudAtlas::parse(ini).expect("parse atlas");
        let sf = atlas.font("speedfont.png").expect("fontsimple alias");
        let g0 = sf.glyph_rect('0').expect("glyph 0");
        let g_minus = sf.glyph_rect('-').expect("glyph -");
        assert!((g0.x - 2.8).abs() < 1e-4);
        assert!((g0.w - 410.5 / 13.0).abs() < 1e-4);
        assert!((g_minus.x - (2.8 + 12.0 * (410.5 / 13.0))).abs() < 1e-3);

        let cs = atlas.font("arial_bigdata").expect("charset");
        let c0 = cs.glyph_rect('0').expect("char 48");
        assert!((c0.x - 384.0).abs() < 1e-4, "385 + (-1) == 384");
        assert!((c0.w - 48.0).abs() < 1e-4);
        assert!((c0.h - 98.0).abs() < 1e-4);
    }

    #[test]
    fn safe_box_16_9_and_migration_malformed_rect_filtering() {
        // 3440x1440 ultrawide pillarbox
        let sb_uw = compute_safe_box_16_9(3440.0, 1440.0);
        assert_eq!(sb_uw.w, 2560.0);
        assert_eq!(sb_uw.h, 1440.0);
        assert_eq!(sb_uw.x, 440.0);
        assert_eq!(sb_uw.y, 0.0);

        // 1024x768 4:3 letterbox
        let sb_43 = compute_safe_box_16_9(1024.0, 768.0);
        assert_eq!(sb_43.w, 1024.0);
        assert_eq!(sb_43.h, 576.0);
        assert_eq!(sb_43.x, 0.0);
        assert_eq!(sb_43.y, 96.0);

        // 1920x1080 exact element placement
        let sb_hd = compute_safe_box_16_9(1920.0, 1080.0);
        let (orig, sc) = overlay_element_origin_and_scale(sb_hd, 710.9375, 796.296_26, 1.0);
        assert!((orig[0] - 1365.0).abs() < 0.01);
        assert!((orig[1] - 860.0).abs() < 0.01);
        assert!((sc - 1.0).abs() < 1e-5);

        // Malformed migration rects (zero-height & inverted) skipped without panicking
        let mig = TextureMigrationTable::parse(
            "[Audi_Sport_Quattro_internal.dds]\n\
             migrations=0.0,0.02,0.59,0.78;0.0703,0.02,0.1714,0.02\n\
             [205-t16_e1_internal.dds]\n\
             migrations=0.0,0.0,0.60,0.81;0.5944,0.5706,0.7097,0.3455\n",
        );
        assert_eq!(mig.raw_rects("Audi_Sport_Quattro_internal.dds").len(), 2);
        assert_eq!(mig.valid_rects("Audi_Sport_Quattro_internal.dds").len(), 1);
        assert_eq!(mig.raw_rects("205-t16_e1_internal.dds").len(), 2);
        assert_eq!(mig.valid_rects("205-t16_e1_internal.dds").len(), 1);
    }

    #[test]
    fn shipped_rbrhud_full_corpus_parses_100_percent_cleanly() {
        let Some(root) = game_root() else {
            return;
        };
        let hud_root = rbrhud_root(&root).expect("RBRHUD root");

        // 1. `texture_migrations.ini` (23 shipped textures)
        let mig = TextureMigrationTable::load(&root).expect("load texture_migrations.ini");
        assert_eq!(mig.rects_by_texture.len(), 23);
        assert_eq!(mig.valid_rects("Audi_Sport_Quattro_internal.dds").len(), 2);
        assert_eq!(mig.valid_rects("205-t16_e1_internal.dds").len(), 1);

        // 2. `mud_textures.ini` + `MudTextures/` (10 cars, 100% resolved across surface × wet)
        let mud = MudTextureTable::load(&root).expect("load mud_textures.ini");
        assert_eq!(mud.entries.len(), 10);
        for orig in mud.entries.keys() {
            for surface in [
                MudSurfaceKind::Gravel,
                MudSurfaceKind::Tarmac,
                MudSurfaceKind::Snow,
            ] {
                for wet in [false, true] {
                    assert!(
                        mud.resolve(orig, surface, wet).is_some(),
                        "missing MudTextures target for {orig} ({surface:?}, wet={wet})"
                    );
                }
            }
        }
        // Snow ignores wet flag and resolves case-insensitively with `\`/`/` normalization.
        let skoda_tarmac = mud
            .resolve_for_car("Skoda_130RS", "Skoda_130RS_external_mad.dds", MudSurfaceKind::Tarmac, false)
            .expect("Skoda_130RS tarmac mud");
        assert!(skoda_tarmac.to_string_lossy().contains("TARMAC"));

        // 3. `car_fixes/` (60 car dirs)
        let fixes_dir = hud_root.join("car_fixes");
        let mut car_fix_dirs = 0usize;
        for ent in fs::read_dir(&fixes_dir).expect("read car_fixes").flatten() {
            if ent.path().is_dir() {
                let name = ent.file_name().to_string_lossy().to_string();
                let set = CarFixSet::discover(&root, &name);
                // `Opel_Ascona_400` has only an extensionless file, matching retail strict `.ini`!
                if !name.eq_ignore_ascii_case("Opel_Ascona_400") {
                    assert!(set.is_some(), "expected CarFixSet for {name}");
                }
                car_fix_dirs += 1;
            }
        }
        assert_eq!(car_fix_dirs, 60);
        let abarth_fix = CarFixSet::discover(&root, "124_Abarth_RGT").expect("124_Abarth_RGT fix");
        let abarth_ini = abarth_fix
            .load_ini_overlay("124_Abarth_RGT.ini")
            .expect("124_Abarth_RGT.ini overlay");
        assert_eq!(
            abarth_ini
                .section("i_body")
                .and_then(|s| s.get("FaceBlock0_Shader")),
            Some("CarTextureNoDirt")
        );
        let fabia_fix = CarFixSet::discover(&root, "Fabia_r5_2018").expect("Fabia_r5_2018 fix");
        assert!(fabia_fix.resolve_texture("Fabia_r5_2018_wheel.dds").is_some());

        // 4. `gauges/` (99 cars, 153 configs, 109 atlases — verify 100% of variants & refs!)
        let gauges_dir = hud_root.join("gauges");
        let mut car_count = 0usize;
        let mut config_count = 0usize;
        for ent in fs::read_dir(&gauges_dir).expect("read gauges").flatten() {
            if !ent.path().is_dir() {
                continue;
            }
            let car_name = ent.file_name().to_string_lossy().to_string();
            let default_set = RbrHudCarGauges::discover(&root, &car_name, None)
                .unwrap_or_else(|| panic!("failed to discover default gauges for {car_name}"));
            car_count += 1;
            for variant in &default_set.available_variants {
                let vset = RbrHudCarGauges::discover(&root, &car_name, Some(variant))
                    .unwrap_or_else(|| panic!("failed to load {car_name}/{variant}"));
                for tgt in &vset.targets {
                    config_count += 1;
                    assert!(tgt.remapped_path.is_file());
                    assert!(tgt.atlas_texture_path.is_file());
                    if let Some(ref em) = tgt.emissive_mask_path {
                        assert!(em.is_file());
                    }
                    // Verify every drawable references an existing sprite or font in its atlas!
                    for d in tgt
                        .config
                        .permanent_drawables
                        .iter()
                        .chain(tgt.config.drawables.iter())
                    {
                        match &d.kind {
                            RbrHudDrawableKind::Permanent { texture }
                            | RbrHudDrawableKind::Static { texture }
                            | RbrHudDrawableKind::Simple { texture, .. }
                            | RbrHudDrawableKind::Rotating { texture, .. }
                            | RbrHudDrawableKind::Expanding { texture, .. }
                            | RbrHudDrawableKind::Pie { texture, .. }
                            | RbrHudDrawableKind::Colour { texture, .. }
                            | RbrHudDrawableKind::Damage { texture, .. } => {
                                assert!(
                                    tgt.atlas.object(texture).is_some(),
                                    "{car_name}/{variant} drawable {} missing sprite {texture}",
                                    d.common.name
                                );
                            }
                            RbrHudDrawableKind::Number { font, .. } => {
                                assert!(
                                    tgt.atlas.font(font).is_some(),
                                    "{car_name}/{variant} drawable {} missing font {font}",
                                    d.common.name
                                );
                            }
                        }
                        for eff in &d.common.effects {
                            assert!(
                                tgt.config.effects.contains_key(eff),
                                "{car_name}/{variant} drawable {} missing effect {eff}",
                                d.common.name
                            );
                        }
                    }
                }
            }
        }
        assert_eq!(car_count, 99, "all 99 shipped gauge cars must load");
        assert_eq!(
            config_count, 152,
            "all 152 shipped variant gauge configs must load (excluding stray root OPEL_MANTA_400/config1.ini)"
        );

        // 5. `Overlays/` (12 presets) + `OverlayElements/` (44 `.element`, 14 atlases)
        let overlays_dir = hud_root.join("Overlays");
        let elems_dir = hud_root.join("OverlayElements");
        let mut preset_count = 0usize;
        for ent in fs::read_dir(&overlays_dir).expect("read Overlays").flatten() {
            let p = ent.path();
            if p.extension().and_then(|s| s.to_str()) != Some("ini") {
                continue;
            }
            let text = fs::read_to_string(&p).expect("read overlay ini");
            let preset = RbrHudOverlayPreset::parse(&text)
                .unwrap_or_else(|e| panic!("failed parsing {}: {e}", p.display()));
            assert!(!preset.entries.is_empty());
            for entry in &preset.entries {
                assert!(
                    resolve_path_ci(&elems_dir, &entry.element_rel).is_some(),
                    "overlay {} references missing element {}",
                    p.display(),
                    entry.element_rel
                );
            }
            preset_count += 1;
        }
        assert_eq!(preset_count, 12, "all 12 shipped overlay presets must load");

        let mut element_count = 0usize;
        let mut stack = vec![elems_dir.clone()];
        while let Some(dir) = stack.pop() {
            for ent in fs::read_dir(&dir).expect("read dir").flatten() {
                let p = ent.path();
                if p.is_dir() {
                    stack.push(p);
                    continue;
                }
                if p.extension().and_then(|s| s.to_str()) != Some("element") {
                    continue;
                }
                let text = fs::read_to_string(&p).expect("read element");
                let elem = RbrHudElement::parse(&text)
                    .unwrap_or_else(|e| panic!("failed parsing {}: {e}", p.display()));
                let atlas_ini = resolve_path_ci(&elems_dir, &elem.atlas_rel)
                    .unwrap_or_else(|| panic!("missing atlas {} for {}", elem.atlas_rel, p.display()));
                let atlas = RbrHudAtlas::parse(&fs::read_to_string(&atlas_ini).expect("read atlas"))
                    .expect("parse element atlas");
                assert!(
                    resolve_path_ci(&elems_dir, &atlas.texture_rel).is_some(),
                    "missing overlay atlas texture {}",
                    atlas.texture_rel
                );
                for d in &elem.drawables {
                    match &d.kind {
                        RbrHudDrawableKind::Number { font, .. } => {
                            assert!(
                                atlas.font(font).is_some(),
                                "{} missing font {font}",
                                p.display()
                            );
                        }
                        RbrHudDrawableKind::Permanent { texture }
                        | RbrHudDrawableKind::Static { texture }
                        | RbrHudDrawableKind::Simple { texture, .. }
                        | RbrHudDrawableKind::Rotating { texture, .. }
                        | RbrHudDrawableKind::Expanding { texture, .. }
                        | RbrHudDrawableKind::Pie { texture, .. }
                        | RbrHudDrawableKind::Colour { texture, .. }
                        | RbrHudDrawableKind::Damage { texture, .. } => {
                            assert!(
                                atlas.object(texture).is_some(),
                                "{} missing sprite {texture}",
                                p.display()
                            );
                        }
                    }
                    for eff in &d.common.effects {
                        assert!(
                            elem.effects.contains_key(eff),
                            "{} missing effect {eff}",
                            p.display()
                        );
                    }
                }
                element_count += 1;
            }
        }
        assert_eq!(element_count, 44, "all 44 shipped .element files must load");
    }

    #[test]
    fn rbrhud_windscreen_defaults_match_rbrhud_dll_binary() {
        let def = RbrHudConfig::default();
        assert!((def.windscreen_opacity - 1.0).abs() < 1e-6);
        assert!(
            def.windscreen_transparent_regions_only,
            "RBRHUD.dll!0x10362c6f defaults transparentRegionsOnly to true"
        );
        assert!(
            (def.windscreen_transparency_threshold - 0.85).abs() < 1e-6,
            "RBRHUD.dll!0x10362c6f + CarGlassInternal.pso CTAB default transparencyThreshold to 0.85"
        );
    }

    #[test]
    fn stage1b3_m13_rotating_drawable_parses_spring_and_damping() {
        let ini = "[main]\natlas = test.atlas\n\
                   [needle_def]\ntype = Rotating\ndata = RPM\ntexture = n\n\
                   [needle_custom]\ntype = Rotating\ndata = RPM\ntexture = n\n\
                   rotationSpeed = 12.5\nspringConstant = 45.0\ndampingRatio = 1.25\n";
        let elem = RbrHudElement::parse(ini).expect("parse element");
        assert_eq!(elem.drawables.len(), 2);
        match &elem.drawables[0].kind {
            RbrHudDrawableKind::Rotating {
                rotation_speed,
                spring_constant,
                damping_ratio,
                ..
            } => {
                assert!((rotation_speed - 10.0).abs() < 1e-5);
                assert!((spring_constant - 30.0).abs() < 1e-5);
                assert!((damping_ratio - 2.0).abs() < 1e-5);
            }
            other => panic!("expected Rotating, got {other:?}"),
        }
        match &elem.drawables[1].kind {
            RbrHudDrawableKind::Rotating {
                rotation_speed,
                spring_constant,
                damping_ratio,
                ..
            } => {
                assert!((rotation_speed - 12.5).abs() < 1e-5);
                assert!((spring_constant - 45.0).abs() < 1e-5);
                assert!((damping_ratio - 1.25).abs() < 1e-5);
            }
            other => panic!("expected Rotating, got {other:?}"),
        }
    }

    #[test]
    fn a1_o6_3_number_prefix_suffix_default_false_and_strict_true() {
        let ini = "[main]\natlas = test.atlas\n\
                   [n_omitted]\ntype = Number\ndata = RPM\nfont = f\nprefix = RPM\nsuffix = !\n\
                   [n_loose]\ntype = Number\ndata = RPM\nfont = f\nprefixEnabled = 1\nsuffixEnabled = yes\nprefix = A\nsuffix = B\n\
                   [n_true]\ntype = Number\ndata = RPM\nfont = f\nprefixEnabled = TRUE\nsuffixEnabled = true\nprefix = P\nsuffix = S\n";
        let elem = RbrHudElement::parse(ini).expect("parse element");
        assert_eq!(elem.drawables.len(), 3);
        let extract = |i: usize| match &elem.drawables[i].kind {
            RbrHudDrawableKind::Number { prefix, suffix, .. } => (prefix.as_deref(), suffix.as_deref()),
            other => panic!("expected Number, got {other:?}"),
        };
        assert_eq!(extract(0), (None, None), "omitted prefixEnabled/suffixEnabled must default false");
        assert_eq!(extract(1), (None, None), "RBRHUD.dll compares strictly to 'true', rejecting '1'/'yes'");
        assert_eq!(extract(2), (Some("P"), Some("S")));
    }
}
