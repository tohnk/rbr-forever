//! Unified offline RSF stage (classic `.lbs` + BTB/RX `RX_CONTENT/Tracks/`) and car (`Cars/`)
//! catalog scanner for interactive stage/car selection UI and CLI tooling.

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

/// One launchable car discovered under `game_root/Cars/`.
#[derive(Debug, Clone)]
pub struct CatalogCar {
    pub display_name: String,
    /// Relative `.sgc` path under `game_root` (e.g. `"Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"`).
    pub sgc_rel_path: String,
    pub folder_name: String,
}

/// Complete scanned offline RSF content catalog.
#[derive(Debug, Clone, Default)]
pub struct GameCatalog {
    pub stages: Vec<CatalogStage>,
    pub cars: Vec<CatalogCar>,
}

impl GameCatalog {
    /// Scans `game_root/Maps/`, `game_root/RX_CONTENT/Tracks/`, and `game_root/Cars/` for all
    /// launchable non-encrypted stages and cars.
    #[must_use]
    pub fn scan(game_root: &Path) -> Self {
        let mut stages = Vec::new();
        scan_classic_stages(game_root, &mut stages);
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

        Self { stages, cars }
    }
}

fn scan_classic_stages(game_root: &Path, out: &mut Vec<CatalogStage>) {
    let maps_dir = game_root.join("Maps");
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
                    out.push(CatalogStage {
                        display_name: display,
                        spec: rel,
                        kind: StageFormatKind::ClassicLbs,
                        surface_hint: infer_surface_hint(&folder_name, &stem),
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
                out.push(CatalogStage {
                    display_name: display,
                    spec: rel,
                    kind: StageFormatKind::ClassicLbs,
                    surface_hint: infer_surface_hint(&fname, &stem),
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
    let col_path = lbs_path.with_extension("col");
    let Ok(mut f) = fs::File::open(col_path) else {
        return false;
    };
    let mut magic = [0u8; 4];
    use std::io::Read;
    f.read_exact(&mut magic).is_ok() && &magic == b"OC7R"
}

fn stage_length_from_dls(stem: &Path) -> f32 {
    fs::read(stem.with_extension("dls"))
        .ok()
        .and_then(|b| DlsFile::parse(&b).ok())
        .and_then(|d| d.stage_markers())
        .map_or(0.0, |m| ((m.finish_m - m.start_m).max(0.0)) / 1000.0)
}

fn clean_stage_folder_name(folder: &str) -> String {
    if let Some((_, rest)) = folder.split_once('-')
        && !rest.trim().is_empty()
    {
        return rest.trim().to_string();
    }
    folder.to_string()
}

fn vanilla_track_display_name(stem: &str) -> String {
    match stem.to_ascii_lowercase().as_str() {
        "track-10_o" | "track-10_n" | "track-10_m" | "track-10_e" => {
            format!("Kaihuavaara ({stem})")
        }
        "track-11_o" | "track-11_n" => format!("Mustaselka ({stem})"),
        "track-12_o" | "track-12_n" => format!("Sikakama ({stem})"),
        "track-20_o" | "track-20_n" => format!("Harwood Forest ({stem})"),
        "track-30_o" | "track-30_n" => format!("Sipirkakim ({stem})"),
        "track-40_o" | "track-40_n" => format!("Cote d'Arbroz ({stem})"),
        "track-50_o" | "track-50_n" => format!("Prospect Ridge ({stem})"),
        "track-60_o" | "track-60_n" => format!("Greenhills ({stem})"),
        _ => stem.to_string(),
    }
}

fn infer_surface_hint(name: &str, stem: &Path) -> String {
    let low = name.to_ascii_lowercase();
    if low.contains("snow") || low.contains("track-10") || low.contains("track-11") || low.contains("track-12") {
        "SNOW".to_string()
    } else if low.contains("tarmac") || low.contains("bergheim") || low.contains("cote") || low.contains("track-4") {
        "TARMAC".to_string()
    } else if stem.to_string_lossy().to_ascii_lowercase().contains("snow") {
        "SNOW".to_string()
    } else {
        "GRAVEL".to_string()
    }
}

fn scan_btb_stages(game_root: &Path, out: &mut Vec<CatalogStage>) {
    for sub in ["RX_CONTENT/Tracks", "RX_CONTENT/TRACKS"] {
        let tracks_dir = game_root.join(sub);
        let Ok(rd) = fs::read_dir(&tracks_dir) else {
            continue;
        };
        for entry in rd.flatten() {
            let p = entry.path();
            if !is_btb_stage_dir(&p) {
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
        break; // Avoid scanning twice on case-insensitive macOS filesystems.
    }
}

fn scan_cars(game_root: &Path, out: &mut Vec<CatalogCar>) {
    let cars_dir = game_root.join("Cars");
    let Ok(rd) = fs::read_dir(&cars_dir) else {
        return;
    };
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
            out.push(CatalogCar {
                display_name,
                sgc_rel_path: rel,
                folder_name: folder,
            });
        }
    }
}
