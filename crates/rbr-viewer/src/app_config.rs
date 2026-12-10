//! Cross-platform desktop startup path resolution, UTF-8 `app_config.ini` atomic persistence,
//! and deterministic RBR / RSF game-folder validation (`validate_game_root`).
//!
//! Design invariants:
//! - **Zero `unsafe`**, pure `std` + `rbr_formats` (`is_btb_stage_dir`, `list_rbz_entries`).
//! - **UTF-8 path preservation:** handles spaces, `;`, `#`, `=`, quotes, Windows `C:\...`
//!   backslashes, and Unicode directory names without Latin-1 corruption or comment truncation.
//! - **Pure injectable `StartupEnv`:** all OS path/env/portable-mode resolution is unit-tested
//!   deterministically across macOS, Linux, and Windows layouts without mutating process env.

use std::collections::HashSet;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use rbr_formats::btb::is_btb_stage_dir;
use rbr_formats::vfs::list_rbz_entries;

/// Maximum number of recent RBR installation folders retained in `app_config.ini`.
pub const MAX_RECENT_PATHS: usize = 6;

const APP_DIR_MAC_WIN: &str = "RSF-RBR";
const APP_DIR_LINUX: &str = "rsf-rbr";
const CONFIG_FILE_NAME: &str = "app_config.ini";
const PORTABLE_MARKER_FILE: &str = "portable.txt";

static TMP_WRITE_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Target OS family for deterministic cross-platform path resolution & tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum PlatformKind {
    MacOs,
    Linux,
    Windows,
}

impl PlatformKind {
    #[must_use]
    pub const fn current() -> Self {
        #[cfg(target_os = "macos")]
        {
            Self::MacOs
        }
        #[cfg(target_os = "windows")]
        {
            Self::Windows
        }
        #[cfg(not(any(target_os = "macos", target_os = "windows")))]
        {
            Self::Linux
        }
    }
}

/// Persisted user desktop configuration stored in `app_config.ini`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AppConfig {
    pub game_root: Option<PathBuf>,
    pub saves_dir: Option<PathBuf>,
    pub recent_paths: Vec<PathBuf>,
}

impl AppConfig {
    /// Loads `app_config.ini` if it exists; missing or unreadable files return `Default::default()`.
    #[must_use]
    pub fn load(path: &Path) -> Self {
        match fs::read_to_string(path) {
            Ok(text) => parse_app_config_str(&text),
            Err(_) => Self::default(),
        }
    }

    /// Prepends `path` to `recent_paths`, deduplicating and capping at [`MAX_RECENT_PATHS`].
    pub fn record_recent(&mut self, path: &Path) {
        if path.as_os_str().is_empty() {
            return;
        }
        let target = path.to_path_buf();
        self.recent_paths.retain(|p| p != &target);
        self.recent_paths.insert(0, target);
        self.recent_paths.truncate(MAX_RECENT_PATHS);
    }

    /// Atomically writes `app_config.ini` via sibling temp file + `sync_all` + `rename`.
    pub fn save_atomic(&self, path: &Path) -> io::Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let file_name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or(CONFIG_FILE_NAME);
        let seq = TMP_WRITE_COUNTER.fetch_add(1, Ordering::Relaxed);
        let tmp_path = parent.join(format!(".{file_name}.tmp.{}.{seq}", std::process::id()));
        let payload = format_app_config(self);

        let write_res = (|| -> io::Result<()> {
            let mut file = File::create(&tmp_path)?;
            file.write_all(payload.as_bytes())?;
            file.sync_all()?;
            Ok(())
        })();
        if let Err(err) = write_res {
            let _ = fs::remove_file(&tmp_path);
            return Err(err);
        }
        if let Err(err) = fs::rename(&tmp_path, path) {
            let _ = fs::remove_file(&tmp_path);
            return Err(err);
        }
        Ok(())
    }
}

fn encode_ini_value(raw: &str) -> String {
    let trimmed = raw.trim();
    let needs_quote = raw.len() != trimmed.len()
        || raw.starts_with('"')
        || raw.ends_with('"')
        || raw.contains('\n')
        || raw.contains('\r');
    if !needs_quote {
        return raw.to_string();
    }
    let mut out = String::with_capacity(raw.len() + 2);
    out.push('"');
    for ch in raw.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            other => out.push(other),
        }
    }
    out.push('"');
    out
}

fn decode_ini_value(raw: &str) -> String {
    let trimmed_end = raw.trim_end_matches(['\r', '\n']);
    let s = trimmed_end.trim_start_matches([' ', '\t']);
    if s.len() >= 2 && s.starts_with('"') && s.ends_with('"') {
        let inner = &s[1..s.len() - 1];
        let mut out = String::with_capacity(inner.len());
        let mut chars = inner.chars();
        while let Some(ch) = chars.next() {
            if ch == '\\' {
                match chars.next() {
                    Some('\\') => out.push('\\'),
                    Some('"') => out.push('"'),
                    Some('n') => out.push('\n'),
                    Some('r') => out.push('\r'),
                    Some(other) => {
                        out.push('\\');
                        out.push(other);
                    }
                    None => out.push('\\'),
                }
            } else {
                out.push(ch);
            }
        }
        return out;
    }
    s.trim_end_matches([' ', '\t']).to_string()
}

/// Formats [`AppConfig`] as clean UTF-8 INI preserving spaces, `;`, `#`, `=`, and backslashes.
#[must_use]
pub fn format_app_config(cfg: &AppConfig) -> String {
    let mut out = String::from(
        "# RSF-RBR Desktop Configuration (UTF-8)\n\
         # Paths are read verbatim after '='; quotes are only needed for leading/trailing spaces.\n\n\
         [Paths]\n",
    );
    if let Some(root) = &cfg.game_root
        && !root.as_os_str().is_empty()
    {
        out.push_str("game_root=");
        out.push_str(&encode_ini_value(&root.to_string_lossy()));
        out.push('\n');
    }
    if let Some(saves) = &cfg.saves_dir
        && !saves.as_os_str().is_empty()
    {
        out.push_str("saves_dir=");
        out.push_str(&encode_ini_value(&saves.to_string_lossy()));
        out.push('\n');
    }
    if !cfg.recent_paths.is_empty() {
        out.push_str("\n[Recent]\n");
        for (idx, p) in cfg.recent_paths.iter().take(MAX_RECENT_PATHS).enumerate() {
            if !p.as_os_str().is_empty() {
                out.push_str(&format!("path{idx}={}\n", encode_ini_value(&p.to_string_lossy())));
            }
        }
    }
    out
}

/// Parses UTF-8 `app_config.ini` (stripping optional UTF-8 BOM, supporting LF/CRLF).
#[must_use]
pub fn parse_app_config_str(text: &str) -> AppConfig {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut cfg = AppConfig::default();
    let mut section = String::new();
    let mut recent_indexed: Vec<(usize, PathBuf)> = Vec::new();

    for raw_line in text.lines() {
        let trimmed = raw_line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with(';') {
            continue;
        }
        if trimmed.starts_with('[') && trimmed.ends_with(']') {
            section = trimmed[1..trimmed.len() - 1].trim().to_ascii_lowercase();
            continue;
        }
        let Some((k, v)) = raw_line.split_once('=') else {
            continue;
        };
        let key = k.trim().to_ascii_lowercase();
        let val = decode_ini_value(v);
        if val.is_empty() {
            continue;
        }
        match section.as_str() {
            "" | "paths" => match key.as_str() {
                "game_root" => cfg.game_root = Some(PathBuf::from(val)),
                "saves_dir" => cfg.saves_dir = Some(PathBuf::from(val)),
                _ => {}
            },
            "recent" => {
                if let Some(rest) = key.strip_prefix("path")
                    && let Ok(idx) = rest.parse::<usize>()
                {
                    recent_indexed.push((idx, PathBuf::from(val)));
                }
            }
            _ => {}
        }
    }

    recent_indexed.sort_by_key(|(idx, _)| *idx);
    let mut seen: HashSet<PathBuf> = HashSet::new();
    for (_, p) in recent_indexed {
        if seen.insert(p.clone()) {
            cfg.recent_paths.push(p);
            if cfg.recent_paths.len() >= MAX_RECENT_PATHS {
                break;
            }
        }
    }
    cfg
}

/// Injectable environment snapshot used by [`resolve_startup_paths`] so every platform rule is
/// 100% unit-testable without mutating process environment variables.
#[derive(Debug, Clone)]
pub struct StartupEnv {
    pub platform: PlatformKind,
    pub exe_path: Option<PathBuf>,
    pub cwd: Option<PathBuf>,
    pub home: Option<PathBuf>,
    pub xdg_config_home: Option<PathBuf>,
    pub xdg_data_home: Option<PathBuf>,
    pub appdata: Option<PathBuf>,
    pub userprofile: Option<PathBuf>,
    pub temp_dir: PathBuf,
    pub rbr_game_root_env: Option<PathBuf>,
    pub rbr_saves_dir_env: Option<PathBuf>,
    pub rbr_config_dir_env: Option<PathBuf>,
}

fn non_empty_env_path(key: &str) -> Option<PathBuf> {
    let val = std::env::var_os(key)?;
    if val.is_empty() {
        None
    } else {
        Some(PathBuf::from(val))
    }
}

impl StartupEnv {
    #[must_use]
    pub fn from_process() -> Self {
        Self {
            platform: PlatformKind::current(),
            exe_path: std::env::current_exe().ok(),
            cwd: std::env::current_dir().ok(),
            home: non_empty_env_path("HOME"),
            xdg_config_home: non_empty_env_path("XDG_CONFIG_HOME"),
            xdg_data_home: non_empty_env_path("XDG_DATA_HOME"),
            appdata: non_empty_env_path("APPDATA"),
            userprofile: non_empty_env_path("USERPROFILE"),
            temp_dir: std::env::temp_dir(),
            rbr_game_root_env: non_empty_env_path("RBR_GAME_ROOT"),
            rbr_saves_dir_env: non_empty_env_path("RBR_SAVES_DIR"),
            rbr_config_dir_env: non_empty_env_path("RBR_CONFIG_DIR"),
        }
    }
}

/// CLI subset needed for startup path resolution.
#[derive(Debug, Clone)]
pub struct StartupCliInput {
    pub game_root: PathBuf,
    pub game_root_explicit: bool,
    pub saves_dir: PathBuf,
    pub saves_dir_explicit: bool,
    pub choose_folder: bool,
}

/// Outcome of desktop startup path resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StartupOutcome {
    /// Proceed straight into gameplay/menu with a validated (or explicitly CLI-provided) root.
    LaunchDirect(PathBuf),
    /// Open the interactive GUI Game-Folder Setup & Validation screen instead of exiting.
    OpenSetup {
        prefill: Option<PathBuf>,
        notice: Option<String>,
    },
}

/// Complete resolved startup configuration for `rbr-viewer`.
#[derive(Debug, Clone)]
pub struct StartupResolution {
    pub config_path: PathBuf,
    pub saves_dir: PathBuf,
    #[allow(dead_code)]
    pub portable_mode: bool,
    pub config: AppConfig,
    pub outcome: StartupOutcome,
}

/// Returns the application's outer directory: for a macOS `*.app/Contents/MacOS/<bin>` bundle,
/// returns the parent directory containing `*.app` (keeping the sealed `.app` signature intact);
/// otherwise returns the executable's directory.
#[must_use]
pub fn detect_app_root_dir(exe_path: Option<&Path>) -> Option<PathBuf> {
    let exe = exe_path?;
    let exe_dir = exe.parent()?;
    if exe_dir
        .file_name()
        .and_then(|s| s.to_str())
        .is_some_and(|n| n.eq_ignore_ascii_case("MacOS"))
        && let Some(contents_dir) = exe_dir.parent()
        && contents_dir
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|n| n.eq_ignore_ascii_case("Contents"))
        && let Some(bundle_dir) = contents_dir.parent()
        && bundle_dir
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case("app"))
        && let Some(bundle_parent) = bundle_dir.parent()
    {
        return Some(bundle_parent.to_path_buf());
    }
    Some(exe_dir.to_path_buf())
}

fn os_default_config_dir(env: &StartupEnv) -> PathBuf {
    match env.platform {
        PlatformKind::MacOs => env
            .home
            .as_ref()
            .map(|h| h.join("Library/Application Support").join(APP_DIR_MAC_WIN))
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX)),
        PlatformKind::Linux => env
            .xdg_config_home
            .as_ref()
            .filter(|p| p.is_absolute())
            .map(|d| d.join(APP_DIR_LINUX))
            .or_else(|| env.home.as_ref().map(|h| h.join(".config").join(APP_DIR_LINUX)))
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX)),
        PlatformKind::Windows => env
            .appdata
            .as_ref()
            .map(|d| d.join(APP_DIR_MAC_WIN))
            .or_else(|| {
                env.userprofile
                    .as_ref()
                    .map(|u| u.join("AppData").join("Roaming").join(APP_DIR_MAC_WIN))
            })
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX)),
    }
}

fn os_default_saves_dir(env: &StartupEnv) -> PathBuf {
    match env.platform {
        PlatformKind::MacOs => env
            .home
            .as_ref()
            .map(|h| {
                h.join("Library/Application Support")
                    .join(APP_DIR_MAC_WIN)
                    .join("saves")
            })
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX).join("saves")),
        PlatformKind::Linux => env
            .xdg_data_home
            .as_ref()
            .filter(|p| p.is_absolute())
            .map(|d| d.join(APP_DIR_LINUX).join("saves"))
            .or_else(|| {
                env.home
                    .as_ref()
                    .map(|h| h.join(".local/share").join(APP_DIR_LINUX).join("saves"))
            })
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX).join("saves")),
        PlatformKind::Windows => env
            .appdata
            .as_ref()
            .map(|d| d.join(APP_DIR_MAC_WIN).join("saves"))
            .or_else(|| {
                env.userprofile.as_ref().map(|u| {
                    u.join("AppData")
                        .join("Roaming")
                        .join(APP_DIR_MAC_WIN)
                        .join("saves")
                })
            })
            .unwrap_or_else(|| env.temp_dir.join(APP_DIR_LINUX).join("saves")),
    }
}

fn adjacent_game_root_candidates(app_root_dir: Option<&Path>, cwd: Option<&Path>) -> Vec<PathBuf> {
    let mut out = Vec::new();
    if let Some(root) = app_root_dir {
        for sub in ["rbr_game", "RallySimFans", "RBR"] {
            out.push(root.join(sub));
        }
    }
    if let Some(cwd) = cwd {
        out.push(cwd.join("out").join("rbr_game"));
    }
    out
}

/// Resolves `config_path`, `saves_dir`, persisted `AppConfig`, and whether to launch directly or
/// open the GUI Game-Folder Setup overlay.
#[must_use]
pub fn resolve_startup_paths(cli: &StartupCliInput, env: &StartupEnv) -> StartupResolution {
    let app_root_dir = detect_app_root_dir(env.exe_path.as_deref());
    let portable_mode = app_root_dir
        .as_ref()
        .is_some_and(|dir| dir.join(PORTABLE_MARKER_FILE).is_file());

    let config_path = if let Some(dir) = &env.rbr_config_dir_env {
        dir.join(CONFIG_FILE_NAME)
    } else if portable_mode && let Some(dir) = &app_root_dir {
        dir.join(CONFIG_FILE_NAME)
    } else {
        os_default_config_dir(env).join(CONFIG_FILE_NAME)
    };

    let config = AppConfig::load(&config_path);

    let saves_dir = if cli.saves_dir_explicit {
        cli.saves_dir.clone()
    } else if let Some(dir) = &env.rbr_saves_dir_env {
        dir.clone()
    } else if let Some(dir) = &config.saves_dir {
        dir.clone()
    } else if portable_mode && let Some(dir) = &app_root_dir {
        dir.join("saves")
    } else {
        os_default_saves_dir(env)
    };

    // 1. Explicit CLI positional `<game_root>` without `--choose-folder` always launches directly
    //    (preserves all headless CLI, screenshot, drive-test, and single-asset workflows).
    if cli.game_root_explicit && !cli.choose_folder {
        return StartupResolution {
            config_path,
            saves_dir,
            portable_mode,
            config,
            outcome: StartupOutcome::LaunchDirect(cli.game_root.clone()),
        };
    }

    let adjacent = adjacent_game_root_candidates(app_root_dir.as_deref(), env.cwd.as_deref());

    // 2. Explicit `--choose-folder` always opens Setup, prefilled with best known path.
    if cli.choose_folder {
        let prefill = if cli.game_root_explicit && !cli.game_root.as_os_str().is_empty() {
            Some(cli.game_root.clone())
        } else if let Some(p) = &env.rbr_game_root_env {
            Some(p.clone())
        } else if let Some(p) = &config.game_root {
            Some(p.clone())
        } else {
            adjacent
                .iter()
                .find(|p| validate_game_root(p).is_valid)
                .cloned()
        };
        let notice = if prefill
            .as_ref()
            .is_some_and(|p| validate_game_root(p).is_valid)
        {
            None
        } else {
            Some("SELECT YOUR RALLYSIMFANS / RBR INSTALLATION FOLDER".to_string())
        };
        return StartupResolution {
            config_path,
            saves_dir,
            portable_mode,
            config,
            outcome: StartupOutcome::OpenSetup { prefill, notice },
        };
    }

    // 3a. `RBR_GAME_ROOT` environment override.
    if let Some(env_root) = &env.rbr_game_root_env {
        let val = validate_game_root(env_root);
        if val.is_valid {
            return StartupResolution {
                config_path,
                saves_dir,
                portable_mode,
                config,
                outcome: StartupOutcome::LaunchDirect(val.resolved_root),
            };
        }
        return StartupResolution {
            config_path,
            saves_dir,
            portable_mode,
            config,
            outcome: StartupOutcome::OpenSetup {
                prefill: Some(env_root.clone()),
                notice: Some(format!(
                    "RBR_GAME_ROOT IS INVALID: {}",
                    val.summary.to_ascii_uppercase()
                )),
            },
        };
    }

    // 3b. Persisted `app_config.ini` `[Paths] game_root`.
    if let Some(cfg_root) = config.game_root.clone() {
        let val = validate_game_root(&cfg_root);
        if val.is_valid {
            return StartupResolution {
                config_path,
                saves_dir,
                portable_mode,
                config,
                outcome: StartupOutcome::LaunchDirect(val.resolved_root),
            };
        }
        return StartupResolution {
            config_path,
            saves_dir,
            portable_mode,
            config,
            outcome: StartupOutcome::OpenSetup {
                prefill: Some(cfg_root),
                notice: Some(
                    "SAVED GAME FOLDER IS MISSING OR INCOMPLETE — PLEASE RE-SELECT".to_string(),
                ),
            },
        };
    }

    // 3c. Adjacent portable/dev auto-detect (direct children of app_root_dir + dev cwd/out/rbr_game).
    for cand in &adjacent {
        let val = validate_game_root(cand);
        if val.is_valid {
            return StartupResolution {
                config_path,
                saves_dir,
                portable_mode,
                config,
                outcome: StartupOutcome::LaunchDirect(val.resolved_root),
            };
        }
    }

    // 3d. First-run GUI Setup / Folder-Picker screen.
    let prefill = config.recent_paths.first().cloned();
    StartupResolution {
        config_path,
        saves_dir,
        portable_mode,
        config,
        outcome: StartupOutcome::OpenSetup {
            prefill,
            notice: Some(
                "CHOOSE OR DROP YOUR RALLYSIMFANS / RBR GAME FOLDER TO BEGIN".to_string(),
            ),
        },
    }
}

/// Severity of one asset-validation checklist row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValidationStatus {
    Ok,
    Warn,
    Missing,
}

/// Single deterministic asset check result.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ValidationCheck {
    pub label: String,
    pub detail: String,
    pub status: ValidationStatus,
    pub required: bool,
}

/// Full deterministic validation result for a candidate RBR / RSF game folder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GameRootValidation {
    pub input_path: PathBuf,
    pub resolved_root: PathBuf,
    pub auto_unwrapped_from: Option<PathBuf>,
    pub is_valid: bool,
    pub summary: String,
    pub classic_stage_count: usize,
    pub btb_stage_count: usize,
    pub car_count: usize,
    pub fmod_bank_count: usize,
    pub checks: Vec<ValidationCheck>,
}

fn find_child_ci(dir: &Path, name: &str) -> Option<PathBuf> {
    let direct = dir.join(name);
    if direct.exists() {
        return Some(direct);
    }
    let rd = fs::read_dir(dir).ok()?;
    for entry in rd.flatten() {
        if entry
            .file_name()
            .to_string_lossy()
            .eq_ignore_ascii_case(name)
        {
            return Some(entry.path());
        }
    }
    None
}

fn looks_like_rbr_root_markers(dir: &Path) -> bool {
    if !dir.is_dir() {
        return false;
    }
    let has_maps = find_child_ci(dir, "Maps").is_some_and(|p| p.is_dir())
        || find_child_ci(dir, "RX_CONTENT").is_some_and(|p| p.is_dir());
    let has_cars = find_child_ci(dir, "Cars").is_some_and(|p| p.is_dir());
    let has_phys = find_child_ci(dir, "physics.rbz").is_some_and(|p| p.is_file())
        || find_child_ci(dir, "Physics").is_some_and(|p| p.is_dir());
    (has_maps && has_cars) || (has_cars && has_phys) || (has_maps && has_phys)
}

fn clean_user_path_text(raw: &str) -> PathBuf {
    let mut s = raw.trim();
    if s.len() >= 2
        && ((s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')))
    {
        s = &s[1..s.len() - 1];
    }
    if let Some(rest) = s.strip_prefix("~/").or_else(|| s.strip_prefix("~\\"))
        && let Some(home) = non_empty_env_path("HOME").or_else(|| non_empty_env_path("USERPROFILE"))
    {
        return home.join(rest);
    }
    if s == "~"
        && let Some(home) = non_empty_env_path("HOME").or_else(|| non_empty_env_path("USERPROFILE"))
    {
        return home;
    }
    PathBuf::from(s)
}

/// Cleans user-entered / dropped paths and unwraps common selection mistakes (dropped files like
/// `RichardBurnsRally_SSE.exe`, subfolders like `Maps/` or `RX_CONTENT/Tracks/`, or a parent
/// folder containing `rbr_game/` or `RallySimFans/`).
#[must_use]
pub fn resolve_candidate_root(input: &Path) -> (PathBuf, Option<PathBuf>) {
    let cleaned = clean_user_path_text(&input.to_string_lossy());
    if cleaned.as_os_str().is_empty() {
        return (cleaned, None);
    }

    // 1. If user dropped a file (e.g. `RichardBurnsRally_SSE.exe` or `physics.rbz`), start at parent.
    let mut base = if cleaned.is_file() {
        cleaned
            .parent()
            .map_or_else(|| cleaned.clone(), Path::to_path_buf)
    } else {
        cleaned.clone()
    };

    if base != cleaned && looks_like_rbr_root_markers(&base) {
        return (base, Some(cleaned));
    }

    // 2. Subfolder unwrap (upward, max 2 levels) for known RBR interior folders.
    const KNOWN_SUBFOLDERS: &[&str] = &[
        "maps",
        "cars",
        "physics",
        "audio",
        "audiofmod",
        "misc",
        "plugins",
        "rx_content",
        "tracks",
        "savedgames",
        "rsf_launcher",
        "textures",
        "strings",
    ];
    if !looks_like_rbr_root_markers(&base) {
        let mut probe = base.clone();
        for _ in 0..2 {
            let is_known_sub = probe
                .file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| {
                    KNOWN_SUBFOLDERS
                        .iter()
                        .any(|k| n.eq_ignore_ascii_case(k))
                });
            if !is_known_sub {
                break;
            }
            let Some(parent) = probe.parent() else {
                break;
            };
            if looks_like_rbr_root_markers(parent) {
                return (parent.to_path_buf(), Some(cleaned));
            }
            probe = parent.to_path_buf();
        }
    }

    // 3. Parent unwrap (downward, 1 level) if user selected a wrapper folder like `out/` or archive root.
    if base.is_dir() && !looks_like_rbr_root_markers(&base) {
        for named in [
            "rbr_game",
            "RallySimFans",
            "RBR",
            "Richard Burns Rally",
            "RichardBurnsRally",
        ] {
            if let Some(child) = find_child_ci(&base, named)
                && looks_like_rbr_root_markers(&child)
            {
                return (child, Some(cleaned));
            }
        }
        // Sole subdirectory containing RBR root markers.
        if let Ok(rd) = fs::read_dir(&base) {
            let mut matching: Vec<PathBuf> = Vec::new();
            for entry in rd.flatten() {
                let p = entry.path();
                if p.is_dir() && looks_like_rbr_root_markers(&p) {
                    matching.push(p);
                    if matching.len() > 1 {
                        break;
                    }
                }
            }
            if matching.len() == 1 {
                return (matching.remove(0), Some(cleaned));
            }
        }
    }

    if base != cleaned {
        return (base, Some(cleaned));
    }
    base = cleaned;
    (base, None)
}

fn col_has_oc7r_magic(col_path: &Path) -> bool {
    let Ok(mut f) = File::open(col_path) else {
        return false;
    };
    let mut hdr = [0u8; 4];
    f.read_exact(&mut hdr).is_ok() && &hdr == b"OC7R"
}

fn count_classic_stages_in_dir(dir: &Path) -> usize {
    let Ok(rd) = fs::read_dir(dir) else {
        return 0;
    };
    let mut lbs_stems: Vec<PathBuf> = Vec::new();
    let mut subdirs: Vec<PathBuf> = Vec::new();
    for entry in rd.flatten() {
        let path = entry.path();
        if path.is_dir() {
            subdirs.push(path);
        } else if path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("lbs"))
        {
            lbs_stems.push(path);
        }
    }
    let mut count = 0usize;
    for lbs in lbs_stems {
        if let Some(col) = rbr_formats::vfs::resolve_sibling_ext_ci(&lbs, "col")
            && col.is_file()
            && col_has_oc7r_magic(&col)
        {
            count += 1;
        }
    }
    for sub in subdirs {
        let Ok(sub_rd) = fs::read_dir(&sub) else {
            continue;
        };
        for entry in sub_rd.flatten() {
            let path = entry.path();
            if path
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("lbs"))
                && let Some(col) = rbr_formats::vfs::resolve_sibling_ext_ci(&path, "col")
                && col.is_file()
                && col_has_oc7r_magic(&col)
            {
                count += 1;
            }
        }
    }
    count
}

fn count_btb_stages(root: &Path) -> usize {
    let Some(rx) = find_child_ci(root, "RX_CONTENT") else {
        return 0;
    };
    let Some(tracks) = find_child_ci(&rx, "Tracks") else {
        return 0;
    };
    let Ok(rd) = fs::read_dir(&tracks) else {
        return 0;
    };
    let mut count = 0usize;
    for entry in rd.flatten() {
        let p = entry.path();
        if is_btb_stage_dir(&p) {
            count += 1;
        }
    }
    count
}

fn count_cars(root: &Path) -> usize {
    let Some(cars_dir) = find_child_ci(root, "Cars") else {
        return 0;
    };
    let Ok(rd) = fs::read_dir(&cars_dir) else {
        return 0;
    };
    let mut count = 0usize;
    for entry in rd.flatten() {
        let p = entry.path();
        if !p.is_dir() {
            continue;
        }
        let Ok(sub_rd) = fs::read_dir(&p) else {
            continue;
        };
        let has_sgc = sub_rd.flatten().any(|e| {
            let ep = e.path();
            ep.is_file()
                && ep
                    .extension()
                    .and_then(|ext| ext.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("sgc"))
        });
        if has_sgc {
            count += 1;
        }
    }
    count
}

fn check_physics_available(root: &Path) -> (bool, String) {
    if let Some(phys_dir) = find_child_ci(root, "Physics")
        && phys_dir.is_dir()
        && let Some(lsp) = find_child_ci(&phys_dir, "physics.lsp")
        && lsp.is_file()
    {
        return (true, "Physics/physics.lsp found".to_string());
    }
    if let Some(rbz) = find_child_ci(root, "physics.rbz")
        && rbz.is_file()
    {
        match list_rbz_entries(&rbz) {
            Ok(entries) => {
                let has_lsp = entries.iter().any(|e| {
                    let norm = e.replace('\\', "/").to_ascii_lowercase();
                    norm == "physics/physics.lsp" || norm.ends_with("/physics.lsp")
                });
                if has_lsp {
                    return (
                        true,
                        format!("physics.rbz ({} entries)", entries.len()),
                    );
                }
                return (false, "physics.rbz missing physics.lsp".to_string());
            }
            Err(_) => return (false, "physics.rbz unreadable ZIP".to_string()),
        }
    }
    (false, "Need physics.rbz or Physics/physics.lsp".to_string())
}

fn count_fmod_banks(root: &Path) -> usize {
    let Some(fmod_dir) = find_child_ci(root, "AudioFMOD") else {
        return 0;
    };
    let Ok(rd) = fs::read_dir(&fmod_dir) else {
        return 0;
    };
    rd.flatten()
        .filter(|e| {
            let p = e.path();
            let low = e.file_name().to_string_lossy().to_ascii_lowercase();
            p.is_file() && low.ends_with(".bank") && !low.ends_with(".strings.bank")
        })
        .count()
}

/// Deterministically validates whether `input` points to a usable RBR / RSF installation folder,
/// automatically unwrapping common folder/file selection mistakes and reporting required vs
/// recommended asset checks.
#[must_use]
pub fn validate_game_root(input: &Path) -> GameRootValidation {
    let (resolved_root, auto_unwrapped_from) = resolve_candidate_root(input);
    let mut checks = Vec::with_capacity(9);

    let dir_readable = resolved_root.is_dir() && fs::read_dir(&resolved_root).is_ok();
    checks.push(ValidationCheck {
        label: "FOLDER".to_string(),
        detail: if dir_readable {
            "Directory readable".to_string()
        } else if resolved_root.as_os_str().is_empty() {
            "No folder selected".to_string()
        } else {
            "Directory does not exist or is unreadable".to_string()
        },
        status: if dir_readable {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Missing
        },
        required: true,
    });

    if !dir_readable {
        return GameRootValidation {
            input_path: input.to_path_buf(),
            resolved_root,
            auto_unwrapped_from,
            is_valid: false,
            summary: "Select an existing RallySimFans / RBR installation folder.".to_string(),
            classic_stage_count: 0,
            btb_stage_count: 0,
            car_count: 0,
            fmod_bank_count: 0,
            checks,
        };
    }

    // Required #2: Stages (classic OC7R .lbs+.col in Maps/ or BTB stages in RX_CONTENT/Tracks/)
    let classic_stage_count = find_child_ci(&resolved_root, "Maps")
        .filter(|p| p.is_dir())
        .map_or(0, |p| count_classic_stages_in_dir(&p));
    let btb_stage_count = count_btb_stages(&resolved_root);
    let total_stages = classic_stage_count + btb_stage_count;
    checks.push(ValidationCheck {
        label: "STAGES".to_string(),
        detail: if total_stages > 0 {
            format!("{classic_stage_count} classic, {btb_stage_count} BTB/RX")
        } else {
            "No readable Maps/*.lbs+.col or BTB stages found".to_string()
        },
        status: if total_stages > 0 {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Missing
        },
        required: true,
    });

    // Required #3: Cars (Cars/*/*.sgc)
    let car_count = count_cars(&resolved_root);
    checks.push(ValidationCheck {
        label: "CARS".to_string(),
        detail: if car_count > 0 {
            format!("{car_count} rally cars (.sgc)")
        } else {
            "No Cars/*/*.sgc models found".to_string()
        },
        status: if car_count > 0 {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Missing
        },
        required: true,
    });

    // Required #4: Physics (physics.rbz or Physics/physics.lsp)
    let (phys_ok, phys_detail) = check_physics_available(&resolved_root);
    checks.push(ValidationCheck {
        label: "PHYSICS".to_string(),
        detail: phys_detail,
        status: if phys_ok {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Missing
        },
        required: true,
    });

    // Recommended #5: Cars/Cars.ini
    let has_cars_ini = find_child_ci(&resolved_root, "Cars")
        .and_then(|d| find_child_ci(&d, "Cars.ini"))
        .is_some_and(|p| p.is_file());
    checks.push(ValidationCheck {
        label: "CARS.INI".to_string(),
        detail: if has_cars_ini {
            "Cars/Cars.ini slot table present".to_string()
        } else {
            "Optional: missing Cars/Cars.ini (fallback slots)".to_string()
        },
        status: if has_cars_ini {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Warn
        },
        required: false,
    });

    // Recommended #6: Audio (audio.dat, Audio/, AudioFMOD/*.bank, or audio.rbz)
    let fmod_bank_count = count_fmod_banks(&resolved_root);
    let has_audio_dat = find_child_ci(&resolved_root, "audio.dat").is_some_and(|p| p.is_file());
    let has_audio_dir = find_child_ci(&resolved_root, "Audio").is_some_and(|p| p.is_dir());
    let has_audio_rbz = find_child_ci(&resolved_root, "audio.rbz").is_some_and(|p| p.is_file());
    let audio_ok = fmod_bank_count > 0 || has_audio_dat || has_audio_dir || has_audio_rbz;
    checks.push(ValidationCheck {
        label: "AUDIO".to_string(),
        detail: if fmod_bank_count > 0 {
            format!("{fmod_bank_count} FMOD banks + retail audio")
        } else if audio_ok {
            "Retail audio archives present".to_string()
        } else {
            "Optional: no Audio/ or AudioFMOD/ found".to_string()
        },
        status: if audio_ok {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Warn
        },
        required: false,
    });

    // Recommended #7: Misc (misc.rbz or Misc/)
    let has_misc = find_child_ci(&resolved_root, "misc.rbz").is_some_and(|p| p.is_file())
        || find_child_ci(&resolved_root, "Misc").is_some_and(|p| p.is_dir());
    checks.push(ValidationCheck {
        label: "MISC".to_string(),
        detail: if has_misc {
            "misc.rbz / Misc UI & par-time data".to_string()
        } else {
            "Optional: missing misc.rbz (built-in fallbacks)".to_string()
        },
        status: if has_misc {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Warn
        },
        required: false,
    });

    // Recommended #8: Plugins/NGP.dll
    let has_ngp = find_child_ci(&resolved_root, "Plugins")
        .and_then(|d| find_child_ci(&d, "NGP.dll"))
        .is_some_and(|p| p.is_file());
    checks.push(ValidationCheck {
        label: "NGP 7.5".to_string(),
        detail: if has_ngp {
            "Plugins/NGP.dll surface table detected".to_string()
        } else {
            "Optional: Plugins/NGP.dll not found (stock tables)".to_string()
        },
        status: if has_ngp {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Warn
        },
        required: false,
    });

    // Recommended #9: strings.rbz or Strings/
    let has_strings = find_child_ci(&resolved_root, "strings.rbz").is_some_and(|p| p.is_file())
        || find_child_ci(&resolved_root, "Strings").is_some_and(|p| p.is_dir());
    checks.push(ValidationCheck {
        label: "STRINGS".to_string(),
        detail: if has_strings {
            "8-language localization archives found".to_string()
        } else {
            "Optional: English fallback UI labels".to_string()
        },
        status: if has_strings {
            ValidationStatus::Ok
        } else {
            ValidationStatus::Warn
        },
        required: false,
    });

    let is_valid = checks
        .iter()
        .all(|c| !c.required || c.status == ValidationStatus::Ok);
    let summary = if is_valid {
        format!(
            "Ready: {total_stages} stages ({classic_stage_count} classic, {btb_stage_count} BTB) & {car_count} cars"
        )
    } else {
        let missing: Vec<&str> = checks
            .iter()
            .filter(|c| c.required && c.status != ValidationStatus::Ok)
            .map(|c| c.label.as_str())
            .collect();
        format!("Missing required game assets: {}", missing.join(", "))
    };

    GameRootValidation {
        input_path: input.to_path_buf(),
        resolved_root,
        auto_unwrapped_from,
        is_valid,
        summary,
        classic_stage_count,
        btb_stage_count,
        car_count,
        fmod_bank_count,
        checks,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unique_tmp_dir(tag: &str) -> PathBuf {
        let seq = TMP_WRITE_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "rbr_app_config_test_{tag}_{}_{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create tmp dir");
        dir
    }

    fn create_minimal_valid_rbr(root: &Path) {
        fs::create_dir_all(root.join("Maps")).unwrap();
        fs::write(root.join("Maps/track-10_O.lbs"), b"LBS_DUMMY").unwrap();
        fs::write(root.join("Maps/track-10_O.col"), b"OC7R\x00\x00\x00\x00").unwrap();
        fs::create_dir_all(root.join("Cars/XSARA")).unwrap();
        fs::write(root.join("Cars/XSARA/XSARA.sgc"), b"SGC_DUMMY").unwrap();
        fs::create_dir_all(root.join("Physics")).unwrap();
        fs::write(root.join("Physics/physics.lsp"), b"()").unwrap();
    }

    #[test]
    fn app_config_utf8_roundtrip_special_chars_and_atomic_save() {
        let dir = unique_tmp_dir("roundtrip");
        let cfg_path = dir.join("nested").join("app_config.ini");

        let mut cfg = AppConfig {
            game_root: Some(PathBuf::from(
                "/Volumes/Extreme/rbr fast/Ján; #1=Rally \"Pro\"/out/rbr_game",
            )),
            saves_dir: Some(PathBuf::from("  C:\\Games\\RBR #2;Saves\\  ")),
            recent_paths: Vec::new(),
        };
        for i in 0..8 {
            cfg.record_recent(Path::new(&format!("/tmp/rbr_install_{i}")));
        }
        // Re-record an existing entry -> moves to front without duplicating.
        cfg.record_recent(Path::new("/tmp/rbr_install_5"));
        assert_eq!(cfg.recent_paths.len(), MAX_RECENT_PATHS);
        assert_eq!(cfg.recent_paths[0], PathBuf::from("/tmp/rbr_install_5"));

        cfg.save_atomic(&cfg_path).expect("atomic save");
        let loaded = AppConfig::load(&cfg_path);
        assert_eq!(loaded, cfg);

        // Verify zero leftover `.tmp.*` sibling files.
        let leftovers: Vec<_> = fs::read_dir(cfg_path.parent().unwrap())
            .unwrap()
            .flatten()
            .filter(|e| e.file_name().to_string_lossy().contains(".tmp."))
            .collect();
        assert!(leftovers.is_empty(), "leftover tmp files: {leftovers:?}");

        // Verify UTF-8 BOM + CRLF parsing.
        let bom_crlf = "\u{feff}[Paths]\r\ngame_root=C:\\Games\\RBR #1;Fast\r\n[Recent]\r\npath1=/b\r\npath0=/a\r\n";
        let parsed = parse_app_config_str(bom_crlf);
        assert_eq!(
            parsed.game_root,
            Some(PathBuf::from("C:\\Games\\RBR #1;Fast"))
        );
        assert_eq!(
            parsed.recent_paths,
            vec![PathBuf::from("/a"), PathBuf::from("/b")]
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn validate_game_root_minimal_missing_and_auto_unwrap() {
        let tmp = unique_tmp_dir("validate");
        let root = tmp.join("rbr_game");
        create_minimal_valid_rbr(&root);

        // 1. Minimal valid fixture passes with optional warnings.
        let val = validate_game_root(&root);
        assert!(val.is_valid, "expected valid: {val:?}");
        assert_eq!(val.classic_stage_count, 1);
        assert_eq!(val.car_count, 1);
        assert!(val.auto_unwrapped_from.is_none());
        assert!(val
            .checks
            .iter()
            .any(|c| !c.required && c.status == ValidationStatus::Warn));

        // 2. Auto-unwrap dropped file (`RichardBurnsRally_SSE.exe`).
        let exe_file = root.join("RichardBurnsRally_SSE.exe");
        fs::write(&exe_file, b"MZ").unwrap();
        let val_file = validate_game_root(&exe_file);
        assert!(val_file.is_valid);
        assert_eq!(val_file.resolved_root, root);
        assert!(val_file.auto_unwrapped_from.is_some());

        // 3. Auto-unwrap interior subfolder (`Maps/` and `RX_CONTENT/Tracks/`).
        let val_maps = validate_game_root(&root.join("Maps"));
        assert!(val_maps.is_valid);
        assert_eq!(val_maps.resolved_root, root);
        assert!(val_maps.auto_unwrapped_from.is_some());

        fs::create_dir_all(root.join("RX_CONTENT/Tracks")).unwrap();
        let val_tracks = validate_game_root(&root.join("RX_CONTENT/Tracks"));
        assert!(val_tracks.is_valid);
        assert_eq!(val_tracks.resolved_root, root);
        assert!(val_tracks.auto_unwrapped_from.is_some());

        // 4. Auto-unwrap wrapper parent folder containing `rbr_game/`.
        let val_parent = validate_game_root(&tmp);
        assert!(val_parent.is_valid);
        assert_eq!(val_parent.resolved_root, root);
        assert!(val_parent.auto_unwrapped_from.is_some());

        // 5. Missing physics fails required check.
        fs::remove_file(root.join("Physics/physics.lsp")).unwrap();
        let val_no_phys = validate_game_root(&root);
        assert!(!val_no_phys.is_valid);
        assert!(val_no_phys
            .checks
            .iter()
            .any(|c| c.label == "PHYSICS" && c.status == ValidationStatus::Missing));

        // 6. Real shipped `out/rbr_game` smoke check (when present).
        let shipped = PathBuf::from("../../out/rbr_game");
        if shipped.is_dir() {
            let sv = validate_game_root(&shipped);
            assert!(sv.is_valid, "shipped out/rbr_game failed validation: {sv:?}");
            assert!(sv.classic_stage_count > 0);
            assert!(sv.btb_stage_count > 0);
            assert!(sv.car_count > 0);
            assert_eq!(sv.fmod_bank_count, 57);
        }

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn resolve_startup_paths_priority_platforms_and_portable_mode() {
        let tmp = unique_tmp_dir("startup");
        let valid_cli = tmp.join("cli_rbr");
        let valid_env = tmp.join("env_rbr");
        let valid_cfg = tmp.join("cfg_rbr");
        let app_dir = tmp.join("dist");
        let bundle_exe = app_dir.join("RSF-RBR.app/Contents/MacOS/rbr-viewer");
        fs::create_dir_all(bundle_exe.parent().unwrap()).unwrap();
        create_minimal_valid_rbr(&valid_cli);
        create_minimal_valid_rbr(&valid_env);
        create_minimal_valid_rbr(&valid_cfg);

        // macOS .app detects parent of .app as app_root_dir (never inside Contents/MacOS).
        assert_eq!(detect_app_root_dir(Some(&bundle_exe)), Some(app_dir.clone()));

        let base_env = StartupEnv {
            platform: PlatformKind::MacOs,
            exe_path: Some(bundle_exe.clone()),
            cwd: Some(PathBuf::from("/")),
            home: Some(tmp.join("home")),
            xdg_config_home: None,
            xdg_data_home: None,
            appdata: Some(tmp.join("appdata")),
            userprofile: Some(tmp.join("userprofile")),
            temp_dir: tmp.join("tmp"),
            rbr_game_root_env: None,
            rbr_saves_dir_env: None,
            rbr_config_dir_env: None,
        };

        // 1. Fresh zero-arg macOS .app from cwd=/ opens Setup & uses Application Support dirs.
        let zero_cli = StartupCliInput {
            game_root: PathBuf::new(),
            game_root_explicit: false,
            saves_dir: PathBuf::from("out/saves"),
            saves_dir_explicit: false,
            choose_folder: false,
        };
        let res = resolve_startup_paths(&zero_cli, &base_env);
        assert!(matches!(res.outcome, StartupOutcome::OpenSetup { .. }));
        assert_eq!(
            res.config_path,
            tmp.join("home/Library/Application Support/RSF-RBR/app_config.ini")
        );
        assert_eq!(
            res.saves_dir,
            tmp.join("home/Library/Application Support/RSF-RBR/saves")
        );
        assert!(!res.portable_mode);

        // 2. Persisted app_config.ini launches directly.
        let cfg = AppConfig {
            game_root: Some(valid_cfg.clone()),
            saves_dir: None,
            recent_paths: vec![valid_cfg.clone()],
        };
        cfg.save_atomic(&res.config_path).unwrap();
        let res_cfg = resolve_startup_paths(&zero_cli, &base_env);
        assert_eq!(res_cfg.outcome, StartupOutcome::LaunchDirect(valid_cfg.clone()));

        // 3. RBR_GAME_ROOT beats app_config.ini.
        let mut env_override = base_env.clone();
        env_override.rbr_game_root_env = Some(valid_env.clone());
        let res_env = resolve_startup_paths(&zero_cli, &env_override);
        assert_eq!(res_env.outcome, StartupOutcome::LaunchDirect(valid_env.clone()));

        // 4. Explicit CLI game_root beats RBR_GAME_ROOT & app_config.ini.
        let cli_explicit = StartupCliInput {
            game_root: valid_cli.clone(),
            game_root_explicit: true,
            saves_dir: tmp.join("cli_saves"),
            saves_dir_explicit: true,
            choose_folder: false,
        };
        let res_cli = resolve_startup_paths(&cli_explicit, &env_override);
        assert_eq!(res_cli.outcome, StartupOutcome::LaunchDirect(valid_cli));
        assert_eq!(res_cli.saves_dir, tmp.join("cli_saves"));

        // 5. `--choose-folder` forces Setup even when config & env are valid.
        let mut choose_cli = zero_cli.clone();
        choose_cli.choose_folder = true;
        let res_choose = resolve_startup_paths(&choose_cli, &env_override);
        assert!(matches!(
            res_choose.outcome,
            StartupOutcome::OpenSetup {
                prefill: Some(ref p),
                ..
            } if p == &valid_env
        ));

        // 6. Portable mode (`portable.txt` next to `RSF-RBR.app`) stores config & saves in app_dir.
        fs::write(app_dir.join("portable.txt"), b"").unwrap();
        let res_port = resolve_startup_paths(&zero_cli, &base_env);
        assert!(res_port.portable_mode);
        assert_eq!(res_port.config_path, app_dir.join("app_config.ini"));
        assert_eq!(res_port.saves_dir, app_dir.join("saves"));

        // 7. Linux XDG and Windows APPDATA defaults (without portable.txt).
        fs::remove_file(app_dir.join("portable.txt")).unwrap();
        let mut linux_env = base_env.clone();
        linux_env.platform = PlatformKind::Linux;
        linux_env.xdg_config_home = Some(tmp.join("xdg_cfg"));
        linux_env.xdg_data_home = Some(tmp.join("xdg_data"));
        let res_linux = resolve_startup_paths(&zero_cli, &linux_env);
        assert_eq!(res_linux.config_path, tmp.join("xdg_cfg/rsf-rbr/app_config.ini"));
        assert_eq!(res_linux.saves_dir, tmp.join("xdg_data/rsf-rbr/saves"));

        // AX5-7: Relative XDG_CONFIG_HOME / XDG_DATA_HOME must be ignored per XDG Base Dir Spec.
        linux_env.xdg_config_home = Some(PathBuf::from("relative/cfg"));
        linux_env.xdg_data_home = Some(PathBuf::from("relative/data"));
        let res_linux_rel = resolve_startup_paths(&zero_cli, &linux_env);
        assert_eq!(
            res_linux_rel.config_path,
            tmp.join("home/.config/rsf-rbr/app_config.ini")
        );
        assert_eq!(
            res_linux_rel.saves_dir,
            tmp.join("home/.local/share/rsf-rbr/saves")
        );

        let mut win_env = base_env.clone();
        win_env.platform = PlatformKind::Windows;
        let res_win = resolve_startup_paths(&zero_cli, &win_env);
        assert_eq!(
            res_win.config_path,
            tmp.join("appdata").join("RSF-RBR").join("app_config.ini")
        );
        assert_eq!(
            res_win.saves_dir,
            tmp.join("appdata").join("RSF-RBR").join("saves")
        );

        let _ = fs::remove_dir_all(&tmp);
    }
}
