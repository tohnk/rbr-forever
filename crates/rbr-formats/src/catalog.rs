//! Unified offline RSF stage (classic `.lbs` + BTB/RX `RX_CONTENT/Tracks/`) and car (`Cars/`)
//! catalog scanner for interactive stage/car selection UI and CLI tooling.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::btb::{BtbStage, is_btb_stage_dir};
use crate::dls::DlsFile;

/// Stage engine format family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StageFormatKind {
    ClassicLbs,
    BtbRx,
}

/// One launchable offline rally stage discovered under `game_root`.
#[derive(Debug, Clone)]
pub struct CatalogStage {
    pub display_name: String,
    /// CLI-compatible stage identifier (e.g. `"Maps/127-Loch Ard/track-127_N"` or `"RX_CONTENT/Tracks/Bareyo"`).
    pub spec: String,
    pub kind: StageFormatKind,
    pub surface_hint: String,
    pub length_km: f32,
}

/// Offline NGP car metadata & summary specifications parsed from `Physics/<Pack>/<Pack>` and
/// `Physics/<Pack>/common.lsp` (matching `NGPCarMenu` specs display).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CarMetaSummary {
    /// FIA / rally category derived from the pack/folder name (e.g. `"WRC"`, `"Rally2"`, `"Group B"`, `"RGT"`).
    pub fia_class: String,
    /// Full model title from line 1 of `Physics/<Pack>/<Pack>` if present.
    pub model_title: Option<String>,
    /// Physics revision string (e.g. `"42 / 2019-12-23"`).
    pub revision: Option<String>,
    /// Homologation / specification year (e.g. `"1985"`).
    pub spec_year: Option<String>,
    /// 3D model author credit from `Physics/<Pack>/<Pack>`.
    pub model_author: Option<String>,
    /// Matched `Physics/<Pack>` directory name.
    pub physics_pack: Option<String>,
    /// Quick summary specs scanned from `common.lsp` (`mass_kg`, `drivetrain`, `gears`, `max_power_hp`, `max_torque_nm`).
    pub mass_kg: Option<u32>,
    pub drivetrain: Option<String>,
    pub gears: Option<u8>,
    pub max_power_hp: Option<u32>,
    pub max_torque_nm: Option<u32>,
}

impl CarMetaSummary {
    /// Formats a concise one-line spec summary for Launcher & Garage cards.
    #[must_use]
    pub fn one_line_specs(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if !self.fia_class.is_empty() {
            parts.push(self.fia_class.clone());
        }
        if let Some(dt) = &self.drivetrain {
            parts.push(dt.clone());
        }
        if let Some(hp) = self.max_power_hp {
            parts.push(format!("{hp}HP"));
        }
        if let Some(nm) = self.max_torque_nm {
            parts.push(format!("{nm}NM"));
        }
        if let Some(kg) = self.mass_kg {
            parts.push(format!("{kg}KG"));
        }
        if let Some(g) = self.gears {
            parts.push(format!("{g}SPD"));
        }
        if let Some(yr) = &self.spec_year {
            parts.push(yr.clone());
        }
        if parts.is_empty() {
            "NGP7".to_string()
        } else {
            parts.join(" | ")
        }
    }
}

/// One launchable car discovered under `game_root/Cars/`.
#[derive(Debug, Clone)]
pub struct CatalogCar {
    pub display_name: String,
    /// Relative `.sgc` path under `game_root` (e.g. `"Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"`).
    pub sgc_rel_path: String,
    pub folder_name: String,
    pub meta: CarMetaSummary,
}

/// Complete scanned offline RSF content catalog.
#[derive(Debug, Clone, Default)]
pub struct GameCatalog {
    pub stages: Vec<CatalogStage>,
    pub cars: Vec<CatalogCar>,
    /// `Maps/Tracks*.ini` `[MapNNN] Surface=` overrides (`0=Tarmac, 1=Gravel, 2=Snow`), retained
    /// for [`Self::stage_surface_hint`] (which faithfully follows retail `0x004968c0` `10..=86`).
    pub tracks_ini_overrides: HashMap<u32, u32>,
}

impl GameCatalog {
    /// Scans `game_root/Maps/`, `game_root/RX_CONTENT/Tracks/`, and `game_root/Cars/` for all
    /// launchable non-encrypted stages and cars.
    #[must_use]
    pub fn scan(game_root: &Path) -> Self {
        let tracks_ini_overrides = load_tracks_ini_surface_overrides(game_root);
        let mut stages = Vec::new();
        scan_classic_stages(game_root, &tracks_ini_overrides, &mut stages);
        scan_btb_stages(game_root, &mut stages);
        stages.sort_by(|a, b| {
            a.display_name
                .to_ascii_lowercase()
                .cmp(&b.display_name.to_ascii_lowercase())
        });

        let mut cars = Vec::new();
        scan_cars(game_root, &mut cars);
        cars.sort_by(|a, b| {
            a.display_name
                .to_ascii_lowercase()
                .cmp(&b.display_name.to_ascii_lowercase())
        });

        Self {
            stages,
            cars,
            tracks_ini_overrides,
        }
    }

    /// Returns the effective retail surface hint (`"TARMAC"`, `"GRAVEL"`, `"SNOW"`) for `stage`.
    #[must_use]
    pub fn stage_surface_hint<'a>(&self, stage: &'a CatalogStage) -> &'a str {
        if stage.kind == StageFormatKind::ClassicLbs {
            let stem_low = Path::new(&stage.spec)
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or_default()
                .to_ascii_lowercase();
            if let Some(track_id) = extract_vanilla_track_id(&stem_low)
                && track_id <= 94
            {
                return match crate::ini::ngp_resolve_stage_surface_code(
                    track_id,
                    self.tracks_ini_overrides.get(&track_id).copied(),
                ) {
                    1 => "TARMAC",
                    2 => "SNOW",
                    _ => "GRAVEL",
                };
            }
        }
        stage.surface_hint.as_str()
    }
}

fn load_tracks_ini_surface_overrides(game_root: &Path) -> HashMap<u32, u32> {
    let mut map = HashMap::new();
    let Some(maps_dir) = crate::vfs::resolve_path_ci(game_root, "Maps") else {
        return map;
    };
    let Ok(rd) = fs::read_dir(&maps_dir) else {
        return map;
    };
    let is_tracks_ini = |p: &Path| {
        p.file_name().and_then(|n| n.to_str()).is_some_and(|n| {
            let low = n.to_ascii_lowercase();
            low.starts_with("tracks")
                && !low.starts_with("tracksettings")
                && low.ends_with(".ini")
        })
    };
    let mut ini_files: Vec<PathBuf> = Vec::new();
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_file() && is_tracks_ini(&p) {
            ini_files.push(p);
        } else if p.is_dir()
            && let Ok(sub_rd) = fs::read_dir(&p)
        {
            for sub in sub_rd.flatten() {
                let sp = sub.path();
                if sp.is_file() && is_tracks_ini(&sp) {
                    ini_files.push(sp);
                }
            }
        }
    }
    ini_files.sort();
    for path in ini_files {
        if let Ok(bytes) = fs::read(&path) {
            let doc = crate::ini::IniDoc::parse_bytes(&bytes);
            for entry in crate::ini::parse_tracks_ini(&doc) {
                if let Some(s) = entry.surface
                    && s <= 2
                {
                    map.insert(entry.map_id, s);
                }
            }
        }
    }
    map
}

fn scan_classic_stages(
    game_root: &Path,
    surface_overrides: &HashMap<u32, u32>,
    out: &mut Vec<CatalogStage>,
) {
    let Some(maps_dir) = crate::vfs::resolve_path_ci(game_root, "Maps") else {
        return;
    };
    let Ok(rd) = fs::read_dir(&maps_dir) else {
        return;
    };

    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_dir() {
            let folder_name = entry.file_name().to_string_lossy().to_string();
            if let Ok(sub) = fs::read_dir(&p) {
                let mut lbs_files: Vec<PathBuf> = sub
                    .flatten()
                    .map(|e| e.path())
                    .filter(|f| {
                        f.extension()
                            .and_then(|e| e.to_str())
                            .is_some_and(|e| e.eq_ignore_ascii_case("lbs"))
                    })
                    .collect();
                lbs_files.sort();
                // Prefer `_N` (noon) or `_O` (original) variant when multiple weather/TOD variants exist.
                if let Some(best) = pick_preferred_variant(&lbs_files)
                    && is_readable_classic_stage(&best)
                {
                    let stem = best.with_extension("");
                    let rel = stem
                        .strip_prefix(game_root)
                        .unwrap_or(&stem)
                        .to_string_lossy()
                        .replace('\\', "/");
                    let length_km = stage_length_from_dls(&stem);
                    let display = clean_stage_folder_name(&folder_name);
                    let surface_hint = resolve_classic_surface_hint(
                        &folder_name,
                        &stem,
                        surface_overrides,
                    );
                    out.push(CatalogStage {
                        display_name: display,
                        spec: rel,
                        kind: StageFormatKind::ClassicLbs,
                        surface_hint,
                        length_km,
                    });
                }
            }
        } else if p
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("lbs"))
        {
            let fname = p
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_string();
            if !fname.to_ascii_lowercase().starts_with("track-") {
                continue;
            }
            if is_readable_classic_stage(&p) {
                let stem = p.with_extension("");
                let rel = format!("Maps/{fname}");
                let length_km = stage_length_from_dls(&stem);
                let display = vanilla_track_display_name(&fname);
                let surface_hint =
                    resolve_classic_surface_hint(&fname, &stem, surface_overrides);
                out.push(CatalogStage {
                    display_name: display,
                    spec: rel,
                    kind: StageFormatKind::ClassicLbs,
                    surface_hint,
                    length_km,
                });
            }
        }
    }
}

fn pick_preferred_variant(files: &[PathBuf]) -> Option<PathBuf> {
    if files.is_empty() {
        return None;
    }
    for suffix in ["_n", "_o", "_m", "_e"] {
        if let Some(p) = files.iter().find(|f| {
            f.file_stem()
                .and_then(|s| s.to_str())
                .is_some_and(|s| s.to_ascii_lowercase().ends_with(suffix))
        }) {
            return Some(p.clone());
        }
    }
    Some(files[0].clone())
}

/// Checks that a classic stage has a valid unencrypted `.col` (`OC7R` magic) alongside its `.lbs`.
fn is_readable_classic_stage(lbs_path: &Path) -> bool {
    let Some(col_path) = crate::vfs::resolve_sibling_ext_ci(lbs_path, "col") else {
        return false;
    };
    let Ok(mut f) = fs::File::open(col_path) else {
        return false;
    };
    let mut magic = [0u8; 4];
    use std::io::Read;
    f.read_exact(&mut magic).is_ok() && &magic == b"OC7R"
}

fn stage_length_from_dls(stem: &Path) -> f32 {
    let Some(dls_path) = crate::vfs::resolve_with_ext_ci(stem, "dls") else {
        return 0.0;
    };
    let Some(dls) = fs::read(dls_path).ok().and_then(|b| DlsFile::parse(&b).ok()) else {
        return 0.0;
    };
    let markers = dls.stage_markers().or_else(|| {
        // Retail `0x004761d0 -> 0x0050ad40`: when `Finish (22)` is absent from `.dls` (11/90
        // shipped `.dls` files including `track-85_M`, `track-72_M`, `track-69_*`, `track-4_*`),
        // fall back to the driveline spline's final point distance from `.trk` or `.lbs`.
        let fallback_finish = crate::vfs::resolve_with_ext_ci(stem, "trk")
            .and_then(|p| crate::trk::TrkFile::read_driveline_from_file(&p).ok())
            .and_then(|pts| pts.last().map(|pt| pt.distance))
            .filter(|d| d.is_finite() && *d > 0.0)
            .or_else(|| {
                crate::vfs::resolve_with_ext_ci(stem, "lbs")
                    .and_then(|p| crate::lbs::LbsFile::read_driveline_from_file(&p).ok())
                    .and_then(|pts| pts.last().map(|pt| pt.distance))
                    .filter(|d| d.is_finite() && *d > 0.0)
            });
        dls.stage_markers_with_fallback(fallback_finish)
    });
    markers.map_or(0.0, |m| ((m.finish_m - m.start_m).max(0.0)) / 1000.0)
}

fn clean_stage_folder_name(folder: &str) -> String {
    if let Some((_, rest)) = folder.split_once('-')
        && !rest.trim().is_empty()
    {
        return rest.trim().to_string();
    }
    folder.to_string()
}

fn extract_vanilla_track_id(stem_lower: &str) -> Option<u32> {
    let rest = stem_lower.strip_prefix("track-")?;
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    digits.parse::<u32>().ok()
}

fn vanilla_track_display_name(stem: &str) -> String {
    let low = stem.to_ascii_lowercase();
    let base_name = extract_vanilla_track_id(&low).and_then(|id| match id {
        10 => Some("Kaihuavaara"),
        11 => Some("Mustaselka"),
        12 => Some("Sikakama"),
        13 => Some("Autiovaara"),
        14 => Some("Kaihuavaara II"),
        15 => Some("Mustaselka II"),
        20 => Some("Harwood Forest"),
        21 => Some("Falstone"),
        22 => Some("Chirdonhead"),
        23 => Some("Shepherds Shield"),
        24 => Some("Harwood Forest II"),
        25 => Some("Chirdonhead II"),
        31 => Some("NewBobs"),
        32 => Some("Greenhills"),
        33 => Some("Mineshaft"),
        34 => Some("East-West"),
        35 => Some("NewBobs II"),
        36 => Some("East-West II"),
        41 => Some("Cote d'Arbroz"),
        42 => Some("Joux Verte"),
        43 => Some("Bisanne"),
        44 => Some("Joux Plane"),
        45 => Some("Joux Verte II"),
        46 => Some("Cote d'Arbroz II"),
        51 => Some("Noiker"),
        52 => Some("Sipirkakim"),
        53 => Some("Pirka Menoko"),
        54 => Some("Tanner"),
        55 => Some("Noiker II"),
        56 => Some("Tanner II"),
        61 => Some("Fraizer Wells"),
        62 => Some("Prospect Ridge"),
        63 => Some("Diamond Creek"),
        64 => Some("Hualapai Nation"),
        65 => Some("Prospect Ridge II"),
        66 => Some("Diamond Creek II"),
        _ => None,
    });
    match base_name {
        Some(name) => format!("{name} ({stem})"),
        None => stem.to_string(),
    }
}

/// Applies NGP `Maps/Tracks.ini [Map%02d] Surface` overrides (`ngp_dll:0x100d1280`) before
/// falling back to retail `0x004a1330` `map_id` / name surface inference.
///
/// Provenance: ngp_dll:0x100d1280, rbr_sse_non4gb:0x004a1330
fn resolve_classic_surface_hint(
    name: &str,
    stem: &Path,
    overrides: &HashMap<u32, u32>,
) -> String {
    let stem_low = stem
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase();
    if let Some(track_id) = extract_vanilla_track_id(&stem_low) {
        if let Some(hint) =
            crate::ini::ngp_surface_hint_from_tracks_ini(overrides.get(&track_id).copied())
        {
            return hint.to_string();
        }
        if track_id <= 94 {
            return match crate::ini::ngp_resolve_stage_surface_code(track_id, None) {
                1 => "TARMAC",
                2 => "SNOW",
                _ => "GRAVEL",
            }
            .to_string();
        }
    }
    infer_surface_hint(name, stem)
}

/// Infers the stage surface classification matching retail `rbr_sse_non4gb:0x004a1330`:
/// `10..=18 -> SNOW (2)`, `41..=49 | 73 | 85 | 86 | 94 -> TARMAC (1)`, else `GRAVEL (0)`
/// (with text heuristics for custom/named stages without classic track IDs).
///
/// Provenance: rbr_sse_non4gb:0x004a1330
fn infer_surface_hint(name: &str, stem: &Path) -> String {
    let low = name.to_ascii_lowercase();
    let stem_low = stem
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase();
    let track_id = extract_vanilla_track_id(&stem_low);
    if low.contains("snow")
        || matches!(track_id, Some(10..=18))
        || stem.to_string_lossy().to_ascii_lowercase().contains("snow")
    {
        "SNOW".to_string()
    } else if low.contains("tarmac")
        || low.contains("bergheim")
        || low.contains("cote")
        || matches!(track_id, Some(41..=49 | 73 | 85 | 86 | 94))
    {
        "TARMAC".to_string()
    } else {
        "GRAVEL".to_string()
    }
}

/// Scans `RX_CONTENT/Tracks/*` for BTB RX stages (`rbr_rx_dll:0x100077e0`, `0x10007920`).
///
/// Provenance: rbr_rx_dll:0x100077e0, rbr_rx_dll:0x10007920
fn scan_btb_stages(game_root: &Path, out: &mut Vec<CatalogStage>) {
    let mut seen_dirs = std::collections::HashSet::new();
    for tracks_dir in crate::vfs::find_all_paths_ci(game_root, "RX_CONTENT/Tracks") {
        let Ok(rd) = fs::read_dir(&tracks_dir) else {
            continue;
        };
        for entry in rd.flatten() {
            let p = entry.path();
            if !is_btb_stage_dir(&p) {
                continue;
            }
            let canon = fs::canonicalize(&p).unwrap_or_else(|_| p.clone());
            if !seen_dirs.insert(canon) {
                continue;
            }
            let rel = p
                .strip_prefix(game_root)
                .unwrap_or(&p)
                .to_string_lossy()
                .replace('\\', "/");
            if out.iter().any(|s| s.spec.eq_ignore_ascii_case(&rel)) {
                continue;
            }
            let (name, surf, len_km) = match BtbStage::load_metadata(&p) {
                Ok(btb) => {
                    let computed_len = if btb.info.length_km > 0.1 {
                        btb.info.length_km
                    } else if let Some(m) = btb.stage_markers {
                        (m.finish_m - m.start_m).max(0.0) / 1000.0
                    } else {
                        btb.driveline.last().map_or(0.0, |d| d.distance / 1000.0)
                    };
                    (
                        format!("{} [BTB]", btb.info.name),
                        btb.info.physics.to_ascii_uppercase(),
                        computed_len,
                    )
                }
                Err(_) => (
                    format!("{} [BTB]", entry.file_name().to_string_lossy()),
                    "GRAVEL".to_string(),
                    0.0,
                ),
            };
            out.push(CatalogStage {
                display_name: name,
                spec: rel,
                kind: StageFormatKind::BtbRx,
                surface_hint: surf,
                length_km: len_km,
            });
        }
    }
}

fn scan_cars(game_root: &Path, out: &mut Vec<CatalogCar>) {
    let Some(cars_dir) = crate::vfs::resolve_path_ci(game_root, "Cars") else {
        return;
    };
    let Ok(rd) = fs::read_dir(&cars_dir) else {
        return;
    };
    let physics_packs = collect_physics_pack_meta(game_root);
    for entry in rd.flatten() {
        let p = entry.path();
        if !p.is_dir() {
            continue;
        }
        let folder = entry.file_name().to_string_lossy().to_string();
        let Ok(sub) = fs::read_dir(&p) else {
            continue;
        };
        let mut sgc: Option<PathBuf> = None;
        for f in sub.flatten() {
            let fp = f.path();
            if fp
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("sgc"))
            {
                let stem = fp.file_stem().and_then(|s| s.to_str()).unwrap_or("");
                if stem.eq_ignore_ascii_case(&folder) {
                    sgc = Some(fp);
                    break;
                }
                if sgc.is_none() {
                    sgc = Some(fp);
                }
            }
        }
        if let Some(sgc_path) = sgc {
            let rel = sgc_path
                .strip_prefix(game_root)
                .unwrap_or(&sgc_path)
                .to_string_lossy()
                .replace('\\', "/");
            let display_name = folder.replace('_', " ");
            let meta = match_car_meta(&folder, &physics_packs);
            out.push(CatalogCar {
                display_name,
                sgc_rel_path: rel,
                folder_name: folder,
                meta,
            });
        }
    }
}

fn normalize_car_match_key(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

/// Derives an FIA / rally class label from a car pack or folder name (e.g. `"WRC"`, `"Rally2"`,
/// `"Group B"`, `"RGT"`, `"S2000"`, `"Group A"`, `"R2"`).
#[must_use]
pub fn infer_fia_class(name: &str) -> String {
    let low = name.to_ascii_lowercase();
    let tokens: Vec<&str> = low
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|t| !t.is_empty())
        .collect();
    let has_tok = |t: &str| tokens.contains(&t);
    if has_tok("rally1")
        || low.contains("wrc 20")
        || low.contains("wrc_20")
        || low.contains("wrc20")
        || low.contains("wrc1")
        || low.contains("wrc_1")
        || has_tok("wrc")
    {
        "WRC".to_string()
    } else if has_tok("rally2") || has_tok("r5") {
        "Rally2/R5".to_string()
    } else if has_tok("rally3") {
        "Rally3".to_string()
    } else if has_tok("rally4") || has_tok("r2") || low.contains("r2b") || low.contains("r2c") {
        "Rally4/R2".to_string()
    } else if has_tok("rally5") || has_tok("r1") {
        "Rally5/R1".to_string()
    } else if has_tok("r4") {
        "R4".to_string()
    } else if has_tok("r3") || has_tok("r3t") || has_tok("r3c") {
        "R3".to_string()
    } else if has_tok("rgt") {
        "RGT".to_string()
    } else if has_tok("s2000") {
        "S2000".to_string()
    } else if has_tok("s1600") {
        "S1600".to_string()
    } else if has_tok("grpb") || low.contains("group b") || low.contains("group_b") || low.contains("grp_b") {
        "Group B".to_string()
    } else if has_tok("grpa") || low.contains("group a") || low.contains("group_a") || has_tok("a8") || has_tok("a7") || has_tok("a6") || has_tok("a5") {
        "Group A".to_string()
    } else if has_tok("grp4") || low.contains("group 4") {
        "Group 4".to_string()
    } else if has_tok("grp2") || low.contains("group 2") {
        "Group 2".to_string()
    } else if has_tok("grph") || has_tok("h1") || has_tok("h2") || has_tok("h3") {
        "Group H".to_string()
    } else if has_tok("n4") || has_tok("grpn") || low.contains("group n") {
        "Group N".to_string()
    } else if has_tok("kitcar") || low.contains("kit car") || has_tok("f2") {
        "Kit Car".to_string()
    } else if has_tok("super") {
        "Super".to_string()
    } else {
        "NGP7".to_string()
    }
}

fn collect_physics_pack_meta(game_root: &Path) -> Vec<(String, String, CarMetaSummary)> {
    let Some(phys_dir) = crate::vfs::resolve_path_ci(game_root, "Physics") else {
        return Vec::new();
    };
    let Ok(rd) = fs::read_dir(&phys_dir) else {
        return Vec::new();
    };
    let mut packs = Vec::new();
    for entry in rd.flatten() {
        let p = entry.path();
        if !p.is_dir() {
            continue;
        }
        let Some(common_path) =
            crate::vfs::resolve_path_ci(&p, "common.lsp").filter(|cp| cp.is_file())
        else {
            continue;
        };
        let pack_name = entry.file_name().to_string_lossy().to_string();
        let mut meta = CarMetaSummary {
            fia_class: infer_fia_class(&pack_name),
            physics_pack: Some(pack_name.clone()),
            ..CarMetaSummary::default()
        };
        // Parse 4-line RSF/NGP metadata file `Physics/<Pack>/<Pack>` (present in 102/104 packs).
        if let Some(meta_file) = crate::vfs::resolve_path_ci(&p, &pack_name)
            && let Ok(bytes) = fs::read(&meta_file)
        {
            let text = crate::season::decode_utf8_or_cp1252(&bytes);
            for (idx, line) in text.lines().enumerate() {
                let t = line.trim();
                if t.is_empty() {
                    continue;
                }
                if idx == 0 {
                    meta.model_title = Some(t.to_string());
                    if meta.fia_class == "NGP7" {
                        meta.fia_class = infer_fia_class(t);
                    }
                } else if let Some(rest) = t.strip_prefix("revision") {
                    let v = rest.trim();
                    if !v.is_empty() {
                        meta.revision = Some(v.to_string());
                    }
                } else if let Some(rest) = t.strip_prefix("specification date") {
                    let v = rest.trim();
                    if !v.is_empty() {
                        meta.spec_year = Some(v.to_string());
                    }
                } else if let Some(rest) =
                    t.strip_prefix("3D model").or_else(|| t.strip_prefix("model "))
                {
                    let v = rest.trim();
                    if !v.is_empty() {
                        meta.model_author = Some(v.to_string());
                    }
                }
            }
        }
        // Lightweight `common.lsp` + `r_gravel.lsp` (or `r_tarmac`/`r_snow`) scan for authentic
        // NGP 7.5 mass (`1 / InverseMass`), drivetrain (`Features_NGP & 0xF` / `DriveType`),
        // forward gears (`NumberOfGears - 2`), peak torque (`MaxTorque_NGP`), and peak HP.
        let common_text = fs::read(&common_path)
            .ok()
            .map(|b| crate::season::decode_utf8_or_cp1252(&b));
        let surf_text = ["r_gravel.lsp", "r_tarmac.lsp", "r_snow.lsp"]
            .into_iter()
            .find_map(|f| crate::vfs::resolve_path_ci(&p, f).and_then(|sp| fs::read(sp).ok()))
            .map(|b| crate::season::decode_utf8_or_cp1252(&b));
        parse_quick_ngp_lsp_specs(common_text.as_deref(), surf_text.as_deref(), &mut meta);
        let norm = normalize_car_match_key(&pack_name);
        let search_haystack = format!(
            "{} {}",
            pack_name.to_ascii_lowercase(),
            meta.model_author
                .as_deref()
                .unwrap_or("")
                .to_ascii_lowercase()
        );
        packs.push((norm, search_haystack, meta));
    }
    packs.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    packs
}

fn parse_quick_ngp_lsp_specs(
    common_text: Option<&str>,
    surf_text: Option<&str>,
    meta: &mut CarMetaSummary,
) {
    let mut tq_rpms = [0.0f32; 16];
    let mut tq_vals = [0.0f32; 16];
    let mut has_tq_rpm = [false; 16];
    let mut has_tq_val = [false; 16];
    let mut max_torque_ngp: Option<f32> = None;
    let mut features_ngp: Option<u32> = None;
    let mut drive_type: Option<i32> = None;
    let mut max_gear = 0u8;

    let mut scan_text = |text: &str| {
        for raw in text.lines() {
            let line = raw.split(';').next().unwrap_or(raw).trim();
            if line.is_empty() {
                continue;
            }
            let tokens: Vec<&str> = line
                .split(|c: char| c.is_whitespace() || matches!(c, '(' | ')' | '"'))
                .filter(|t| !t.is_empty())
                .collect();
            if tokens.len() < 2 {
                continue;
            }
            let key = tokens[0];
            match key {
                "InverseMass" if meta.mass_kg.is_none() => {
                    if let Ok(inv) = tokens[1].parse::<f32>()
                        && inv > 0.0002
                        && inv < 0.0025
                    {
                        meta.mass_kg = Some((1.0 / inv).round() as u32);
                    }
                }
                "Mass" if meta.mass_kg.is_none() => {
                    if let Ok(m) = tokens[1].parse::<f32>()
                        && m > 400.0
                        && m < 4000.0
                    {
                        meta.mass_kg = Some(m.round() as u32);
                    }
                }
                "NumberOfGears" => {
                    if let Ok(g) = tokens[1].parse::<u8>()
                        && (3..=10).contains(&g)
                    {
                        max_gear = g.saturating_sub(2);
                    }
                }
                "Features_NGP" => {
                    if let Ok(f) = tokens[1].parse::<f64>()
                        && f.is_finite()
                        && f > 0.0
                    {
                        features_ngp = Some(f.round() as u32);
                    }
                }
                "DriveType" => {
                    if let Ok(d) = tokens[1].parse::<i32>() {
                        drive_type = Some(d);
                    }
                }
                "MaxTorque_NGP" => {
                    if let Ok(tq) = tokens[1].parse::<f32>()
                        && tq > 30.0
                        && tq < 5000.0
                    {
                        max_torque_ngp = Some(tq);
                    }
                }
                _ => {
                    if let Some(rest) = key.strip_prefix("Tq_") {
                        if let Some(idx_s) = rest.strip_suffix("_RPM_NGP")
                            && let Ok(i) = idx_s.parse::<usize>()
                            && i < 16
                            && let Ok(rpm) = tokens[1].parse::<f32>()
                            && rpm.is_finite()
                        {
                            tq_rpms[i] = rpm;
                            has_tq_rpm[i] = true;
                        } else if let Some(idx_s) = rest.strip_suffix("_NGP")
                            && let Ok(i) = idx_s.parse::<usize>()
                            && i < 16
                            && let Ok(val) = tokens[1].parse::<f32>()
                            && val.is_finite()
                        {
                            tq_vals[i] = val;
                            has_tq_val[i] = true;
                        }
                    }
                }
            }
        }
    };

    if let Some(t) = common_text {
        scan_text(t);
    }
    if let Some(t) = surf_text {
        scan_text(t);
    }

    if let Some(feat) = features_ngp {
        let dt_code = feat & 0xF;
        meta.drivetrain = Some(
            match dt_code {
                3 | 4 => "FWD",
                5 => "RWD",
                _ => "AWD",
            }
            .to_string(),
        );
    } else if let Some(d) = drive_type {
        meta.drivetrain = Some(
            match d {
                1 => "FWD",
                2 => "RWD",
                _ => "AWD",
            }
            .to_string(),
        );
    }
    if max_gear >= 3 {
        meta.gears = Some(max_gear);
    }
    if let Some(peak_tq) = max_torque_ngp {
        let mut max_nm = 0.0f32;
        let mut max_kw = 0.0f32;
        for i in 0..16 {
            if has_tq_rpm[i] && has_tq_val[i] {
                let nm = if tq_vals[i] <= 2.5 {
                    tq_vals[i] * peak_tq
                } else {
                    tq_vals[i]
                };
                if nm > max_nm {
                    max_nm = nm;
                }
                let kw = nm * tq_rpms[i] * (std::f32::consts::TAU / 60_000.0);
                if kw > max_kw {
                    max_kw = kw;
                }
            }
        }
        let nm_out = if max_nm > 10.0 { max_nm } else { peak_tq };
        meta.max_torque_nm = Some(nm_out.round() as u32);
        if max_kw > 10.0 {
            meta.max_power_hp = Some((max_kw * 1.341_022).round() as u32);
        }
    }
}

fn expand_two_digit_year(tok: &str) -> Option<&'static str> {
    match tok {
        "86" => Some("1986"),
        "95" => Some("1995"),
        "06" => Some("2006"),
        "08" => Some("2008"),
        "09" => Some("2009"),
        "12" => Some("2012"),
        "14" => Some("2014"),
        "15" => Some("2015"),
        "16" => Some("2016"),
        "17" => Some("2017"),
        "18" => Some("2018"),
        "19" => Some("2019"),
        "20" => Some("2020"),
        "21" => Some("2021"),
        "22" => Some("2022"),
        "23" => Some("2023"),
        "24" => Some("2024"),
        _ => None,
    }
}

fn is_car_brand_only_token(t: &str) -> bool {
    matches!(
        t,
        "peugeot"
            | "mitsubishi"
            | "lancer"
            | "ford"
            | "fiat"
            | "citroen"
            | "subaru"
            | "renault"
            | "skoda"
            | "hyundai"
            | "toyota"
            | "opel"
            | "porsche"
            | "audi"
            | "bmw"
            | "volvo"
            | "honda"
            | "mazda"
            | "lancia"
            | "lada"
            | "vw"
            | "volkswagen"
            | "mini"
            | "lotus"
            | "alpine"
            | "astonmartin"
            | "abarth"
            | "seat"
            | "mg"
            | "trabant"
            | "wartburg"
    )
}

fn is_four_digit_year_token(t: &str) -> bool {
    t.len() == 4
        && t.bytes().all(|b| b.is_ascii_digit())
        && (t.starts_with("19") || t.starts_with("20"))
}

fn split_car_match_tokens(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    for raw in s
        .split(|c: char| !c.is_ascii_alphanumeric())
        .map(str::to_ascii_lowercase)
    {
        if raw.is_empty()
            || matches!(
                raw.as_str(),
                "cars" | "sgc" | "car" | "by" | "ver" | "v1" | "v2" | "v3" | "rally" | "the"
            )
        {
            continue;
        }
        if let Some(yr) = expand_two_digit_year(&raw) {
            out.push(yr.to_string());
            continue;
        }
        if let Some(rest) = raw.strip_prefix("wrc")
            && let Some(yr) = expand_two_digit_year(rest)
        {
            out.push("wrc".to_string());
            out.push(yr.to_string());
            continue;
        }
        out.push(raw);
    }
    out
}

fn match_car_meta(folder: &str, packs: &[(String, String, CarMetaSummary)]) -> CarMetaSummary {
    let key = normalize_car_match_key(folder);
    // 1. Exact normalized folder/pack match.
    if let Some((_, _, meta)) = packs.iter().find(|(norm, _, _)| *norm == key) {
        return meta.clone();
    }
    // 2. Stock RBR & RSF visual folder aliases (`Cars/XSARA`, `Cars/126P`, `Cars/FABIA06`, etc., `D1-12`).
    let folder_low = folder.to_ascii_lowercase();
    let (aliases, stock_fallback_class): (&[&str], Option<&str>) = match folder_low.as_str() {
        "xsara" => (&["citroen xsara wrc", "xsara wrc"], Some("WRC")),
        "accent" => (&["hyundai accent wrc", "accent wrc"], Some("WRC")),
        "corolla" => (&["toyota corolla wrc", "corolla wrc"], Some("WRC")),
        "lancer_evo_vii" => (&["mitsubishi lancer evo vii", "lancer evo vii"], Some("WRC")),
        "peugeot_206" => (&["peugeot 206 wrc", "206 wrc"], Some("WRC")),
        "impreza00" | "subaru00" => (&["subaru impreza wrc2000", "impreza wrc2000"], Some("WRC")),
        "impreza03" | "subaru03" => (
            &[
                "subaru impreza gda wrc2003",
                "subaru impreza wrc2003",
                "impreza wrc2003",
            ],
            Some("WRC"),
        ),
        "zr" => (&["mg zr s1600", "mg zr"], Some("S1600")),
        "126p" => (&["fiat 126 grp2", "fiat 126"], None),
        "fabia06" => (&["skoda fabia wrc 2006", "fabia wrc 2006"], None),
        "volvo242le" => (&["volvo 240 turbo grpa", "volvo 240"], None),
        "impreza95" => (&["subaru impreza gc8 555 grpa", "impreza gc8 555"], None),
        "p306maxi" => (&["peugeot 306 maxi kit car", "peugeot 306 maxi"], None),
        _ => (&[], None),
    };
    for alias in aliases {
        let akey = normalize_car_match_key(alias);
        if let Some((_, _, meta)) = packs
            .iter()
            .find(|(norm, hay, _)| norm.contains(&akey) || hay.contains(alias))
        {
            return meta.clone();
        }
    }
    // Stock RBR cars whose physics live in `physics.rbz` (not `Physics/<Pack>/`) must not fall
    // through to brand-only matching against unrelated NGP models (e.g. `PEUGEOT_206` -> `106`,
    // `LANCER_EVO_VII` -> `Evo II`; `D1-12`).
    if let Some(cls) = stock_fallback_class {
        return CarMetaSummary {
            fia_class: cls.to_string(),
            ..CarMetaSummary::default()
        };
    }
    // 3. Token-overlap scoring across pack name + 3D model line (mirrors `resolve_physics_for_car`).
    let folder_tokens = split_car_match_tokens(folder);
    let folder_has_non_brand = folder_tokens.iter().any(|t| !is_car_brand_only_token(t));
    let folder_years: Vec<&str> = folder_tokens
        .iter()
        .map(String::as_str)
        .filter(|t| is_four_digit_year_token(t))
        .collect();
    let mut best: Option<(i32, &CarMetaSummary)> = None;
    for (norm, hay, meta) in packs {
        let pack_tokens = split_car_match_tokens(hay);
        let mut score = 0i32;
        if key.len() >= 4 && (norm.contains(&key) || key.contains(norm.as_str())) {
            score += 40;
        }
        let mut matched_tokens = 0i32;
        let mut non_brand_matches = 0i32;
        for ft in &folder_tokens {
            let exact = pack_tokens.iter().any(|pt| pt == ft);
            let partial = !exact
                && ft.len() >= 3
                && !is_four_digit_year_token(ft)
                && pack_tokens
                    .iter()
                    .any(|pt| pt.len() >= 3 && (pt.contains(ft.as_str()) || ft.contains(pt.as_str())));
            if exact {
                matched_tokens += 1;
                if !is_car_brand_only_token(ft) {
                    non_brand_matches += 1;
                }
                score += if is_four_digit_year_token(ft) {
                    24
                } else if ft.len() >= 3 {
                    15
                } else {
                    8
                };
            } else if partial {
                matched_tokens += 1;
                if !is_car_brand_only_token(ft) {
                    non_brand_matches += 1;
                }
                score += 6;
            }
        }
        if !folder_years.is_empty() {
            let pack_years: Vec<&str> = pack_tokens
                .iter()
                .map(String::as_str)
                .filter(|t| is_four_digit_year_token(t))
                .collect();
            if !pack_years.is_empty() && !folder_years.iter().any(|fy| pack_years.contains(fy)) {
                score -= 25;
            }
        }
        if matched_tokens > 0
            && (!folder_has_non_brand || non_brand_matches > 0)
            && score >= 15
            && best.is_none_or(|(bs, _)| score > bs)
        {
            best = Some((score, meta));
        }
    }
    if let Some((_, meta)) = best {
        return meta.clone();
    }
    CarMetaSummary {
        fia_class: infer_fia_class(folder),
        ..CarMetaSummary::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_car_meta_summary_parses_shipped_ngp_packs() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Physics").is_dir() || !root.join("Cars").is_dir() {
            return;
        }
        let cat = GameCatalog::scan(&root);
        let with_class = cat
            .cars
            .iter()
            .filter(|c| !c.meta.fia_class.is_empty())
            .count();
        let with_specs = cat
            .cars
            .iter()
            .filter(|c| {
                c.meta.mass_kg.is_some_and(|m| m > 500)
                    && c.meta.max_power_hp.is_some_and(|p| p > 50)
                    && c.meta.drivetrain.is_some()
            })
            .count();
        assert!(
            with_class >= 100,
            "expected >= 100 shipped cars with FIA class metadata, got {with_class}/{}",
            cat.cars.len()
        );
        assert!(
            with_specs >= 95,
            "expected >= 95 shipped cars with parsed mass/power/drivetrain specs, got {with_specs}/{}",
            cat.cars.len()
        );

        // D1-12 regressions across shipped RSF packs:
        let find = |folder: &str| {
            cat.cars
                .iter()
                .find(|c| c.folder_name.eq_ignore_ascii_case(folder))
                .unwrap_or_else(|| panic!("missing car {folder}"))
        };
        assert_eq!(find("fiesta_rally2_23").meta.physics_pack.as_deref(), Some("Ford Fiesta Rally2"));
        assert_eq!(find("i20_rally2").meta.physics_pack.as_deref(), Some("Hyundai i20 N Rally2"));
        assert_eq!(find("fiesta_wrc_19").meta.physics_pack.as_deref(), Some("Ford Fiesta WRC 2019"));
        assert_eq!(find("fiesta_wrc_14").meta.physics_pack.as_deref(), Some("Ford Fiesta RS WRC 2014"));
        assert_eq!(find("i20_WRC_17").meta.physics_pack.as_deref(), Some("Hyundai i20 Coupe WRC 2017"));
        assert_eq!(find("i20_WRC_20").meta.physics_pack.as_deref(), Some("Hyundai i20 Coupe WRC 2020"));
        assert_eq!(find("i20_WRC_21").meta.physics_pack.as_deref(), Some("Hyundai i20 Coupe WRC 2021"));
        assert_eq!(find("PEUGEOT_206").meta.physics_pack, None);
        assert_eq!(find("PEUGEOT_206").meta.fia_class, "WRC");
        assert_eq!(find("LANCER_EVO_VII").meta.physics_pack, None);
        assert_eq!(find("LANCER_EVO_VII").meta.fia_class, "WRC");
        assert_eq!(find("IMPREZA03").meta.physics_pack.as_deref(), Some("Subaru Impreza GDA WRC2003 (S9) 2006"));
        assert_eq!(find("IMPREZA03").meta.fia_class, "WRC");
        assert_eq!(find("126P").meta.physics_pack.as_deref(), Some("Fiat 126 Grp2"));
        assert_eq!(find("FABIA06").meta.physics_pack.as_deref(), Some("Skoda Fabia WRC 2006"));
        assert_eq!(find("Volvo242LE").meta.physics_pack.as_deref(), Some("Volvo 240 Turbo GrpA"));
        assert_eq!(find("impreza95").meta.physics_pack.as_deref(), Some("Subaru Impreza GC8 555 GrpA"));
        assert_eq!(find("p306maxi").meta.physics_pack.as_deref(), Some("Peugeot 306 Maxi Kit Car"));
        assert_eq!(find("LANCER_EVO_X").meta.fia_class, "R4");
        assert!(find("131_Abarth_Gr4").meta.model_author.is_some());
    }

    #[test]
    fn stage1b2_l12_infer_surface_hint_matches_retail_0x004a1330() {
        for id in [73, 85, 86, 94, 47, 48, 49] {
            let p = Path::new("Maps").join(format!("track-{id}_M"));
            assert_eq!(
                infer_surface_hint(&format!("track-{id}_M"), &p),
                "TARMAC",
                "RBR!0x004a1330 classifies stage id {id} as TARMAC"
            );
        }
        for id in [16, 17, 18] {
            let p = Path::new("Maps").join(format!("track-{id}_O"));
            assert_eq!(
                infer_surface_hint(&format!("track-{id}_O"), &p),
                "SNOW",
                "RBR!0x004a1330 classifies stage id {id} as SNOW"
            );
        }

        // NGP `Tracks.ini Surface` override (`0=TARMAC, 1=GRAVEL, 2=SNOW, 99=fallback`).
        let mut overrides = HashMap::new();
        overrides.insert(20, 0);
        overrides.insert(41, 1);
        overrides.insert(31, 2);
        overrides.insert(10, 99);
        assert_eq!(
            resolve_classic_surface_hint("track-20_O", Path::new("Maps/track-20_O"), &overrides),
            "TARMAC"
        );
        assert_eq!(
            resolve_classic_surface_hint("track-41_M", Path::new("Maps/track-41_M"), &overrides),
            "GRAVEL"
        );
        assert_eq!(
            resolve_classic_surface_hint("track-31_O", Path::new("Maps/track-31_O"), &overrides),
            "SNOW"
        );
        assert_eq!(
            resolve_classic_surface_hint("track-10_O", Path::new("Maps/track-10_O"), &overrides),
            "SNOW"
        );

        // Retail NGP 0x100d12b3 10..=86 switch resolves map_id == 94 without Tracks.ini override to GRAVEL.
        assert_eq!(
            resolve_classic_surface_hint("track-94_M", Path::new("Maps/track-94_M"), &overrides),
            "GRAVEL"
        );
        let cat = GameCatalog {
            stages: vec![CatalogStage {
                display_name: "Track 94".into(),
                spec: "Maps/track-94_M".into(),
                kind: StageFormatKind::ClassicLbs,
                surface_hint: "GRAVEL".into(),
                length_km: 5.0,
            }],
            cars: Vec::new(),
            tracks_ini_overrides: HashMap::new(),
        };
        assert_eq!(cat.stage_surface_hint(&cat.stages[0]), "GRAVEL");
    }

    #[test]
    fn a1_o3_1_and_4_physics_meta_cp1252_bom_and_dls_finish_fallback() {
        // A1-O3-1: CP1252 Skoda (`\x8a`) and Citroen (`\xeb`) metadata + UTF-8 BOM stripping.
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.is_dir() {
            let packs = collect_physics_pack_meta(&root);
            let skoda = packs
                .iter()
                .find(|(_, _, m)| m.physics_pack.as_deref() == Some("Skoda Favorit 136 L GrpA"))
                .expect("Skoda Favorit physics pack");
            assert!(
                skoda
                    .2
                    .model_author
                    .as_deref()
                    .is_some_and(|s| s.contains("Škoda") && !s.contains('\u{FFFD}')),
                "A1-O3-1: CP1252 0x8a must decode as 'Š', got {:?}",
                skoda.2.model_author
            );
            let citroen = packs
                .iter()
                .find(|(_, _, m)| m.physics_pack.as_deref() == Some("Citroen C2 GT S1600"))
                .expect("Citroen C2 physics pack");
            assert!(
                citroen
                    .2
                    .model_author
                    .as_deref()
                    .is_some_and(|s| s.contains("Citroën") && !s.contains('\u{FFFD}')),
                "A1-O3-1: CP1252 0xeb must decode as 'ë', got {:?}",
                citroen.2.model_author
            );
            // A1-O3-4: track-85_M (Start=100.846m, no Finish=22, driveline=385.316m) must report ~0.284 km (not 0.0).
            let len_85 = stage_length_from_dls(&root.join("Maps/track-85_M"));
            assert!(
                len_85 > 0.25 && len_85 < 0.35,
                "A1-O3-4: track-85_M stage_length_from_dls should use driveline fallback (~0.284 km), got {len_85}"
            );
        }
        // Synthetic UTF-8 BOM metadata + line-0 common.lsp test.
        let tmp = std::env::temp_dir().join(format!("rbr_a1_o3_1_bom_{}", std::process::id()));
        let pack_dir = tmp.join("Physics/TestBomCar");
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&pack_dir).unwrap();
        let mut meta_bytes = vec![0xEF, 0xBB, 0xBF];
        meta_bytes.extend_from_slice(b"Test BOM Car\n3D model \x8akoda & Citro\xebn\n");
        fs::write(pack_dir.join("TestBomCar"), meta_bytes).unwrap();
        let mut lsp_bytes = vec![0xEF, 0xBB, 0xBF];
        lsp_bytes.extend_from_slice(b"InverseMass 0.0008\n");
        fs::write(pack_dir.join("common.lsp"), lsp_bytes).unwrap();
        let packs = collect_physics_pack_meta(&tmp);
        let _ = fs::remove_dir_all(&tmp);
        assert_eq!(packs.len(), 1);
        assert_eq!(packs[0].2.model_title.as_deref(), Some("Test BOM Car"));
        assert_eq!(packs[0].2.model_author.as_deref(), Some("Škoda & Citroën"));
        assert_eq!(packs[0].2.mass_kg, Some(1250));
    }
}
