//! Co-driver pacenote catalog parser (`Plugins/PaceNote/` configs & `.ogg` sound packs).
//!
//! Reads `Plugins/PaceNote/PaceNote.ini` to locate the active voice pack (e.g. `english/male/steve`,
//! 459 `.ogg` clips), parses `config/pacenotes/packages/{corners/Numeric.ini, */Extended.ini}`,
//! and maps RBR `.dls` `(note_id, flags)` pairs to display labels, corner direction/severity,
//! and ordered `.ogg` voice clip paths (including distance callouts & modifiers).

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::dls::{DlsCalloutNote, DlsControlNote, DlsTriggerEntry};
use crate::ini::IniDoc;
use crate::reader::decode_latin1;
use crate::vfs::ContentFingerprint;
use crate::{FormatError, Result};

/// Visual badge classification for HUD rendering of an upcoming pacenote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoteSeverity {
    /// Hairpin / 1-2 / Square — red urgent badge.
    HairpinOrTight,
    /// Medium / 3-4 — orange/amber badge.
    Medium,
    /// Fast / Easy / 5-6 / Flat — yellow/green badge.
    Fast,
    /// Hazard / Caution / Jump / Crest / Water — high-contrast warning badge.
    Hazard,
    /// Informational / Line / Stage marker (Finish, Split, Keep Left/Right).
    Info,
}

/// Direction indicator for corner arrows on the HUD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoteDirection {
    Left,
    Right,
    Straight,
    None,
}

/// Canonical pacenote categories matching `Plugins/PaceNote/config/pacenotes/packages/Extended.ini`
/// plus `Corners` (13 standard categories + `Other` fallback).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PaceNoteCategory {
    Corners,
    Cautions,
    Obstacles,
    Line,
    Road,
    Surface,
    Condition,
    Driving,
    Construction,
    Additional,
    Adjectives,
    Prepositions,
    Links,
    Other,
}

impl PaceNoteCategory {
    /// All 13 standard PaceNote.dll categories in ergonomic editor palette order.
    pub const ALL: [Self; 13] = [
        Self::Corners,
        Self::Cautions,
        Self::Obstacles,
        Self::Line,
        Self::Road,
        Self::Surface,
        Self::Condition,
        Self::Driving,
        Self::Construction,
        Self::Additional,
        Self::Adjectives,
        Self::Prepositions,
        Self::Links,
    ];

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Corners => "CORNERS",
            Self::Cautions => "CAUTIONS",
            Self::Obstacles => "OBSTACLES",
            Self::Line => "LINE",
            Self::Road => "ROAD",
            Self::Surface => "SURFACE",
            Self::Condition => "CONDITION",
            Self::Driving => "DRIVING",
            Self::Construction => "CONSTRUCTION",
            Self::Additional => "ADDITIONAL",
            Self::Adjectives => "ADJECTIVES",
            Self::Prepositions => "PREPOSITIONS",
            Self::Links => "LINKS",
            Self::Other => "OTHER",
        }
    }

    #[must_use]
    pub fn from_name(name: &str) -> Self {
        match name.trim().to_ascii_lowercase().as_str() {
            "corners" | "corner" => Self::Corners,
            "cautions" | "caution" => Self::Cautions,
            "obstacles" | "obstacle" => Self::Obstacles,
            "line" => Self::Line,
            "road" => Self::Road,
            "surface" => Self::Surface,
            "condition" => Self::Condition,
            "driving" => Self::Driving,
            "construction" => Self::Construction,
            "additional" => Self::Additional,
            "adjectives" | "adjective" => Self::Adjectives,
            "prepositions" | "preposition" => Self::Prepositions,
            "links" | "link" => Self::Links,
            _ => Self::Other,
        }
    }
}

/// Per-note link behavior parsed from `link=` in `Plugins/PaceNote/config/pacenotes/packages/*.ini`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PaceNoteLinkHint {
    #[default]
    Default,
    Into,
    Onto,
    Suppress,
}

/// Settings parsed from `Plugins/PaceNote/PaceNote.ini` (`[SETTINGS]`).
#[derive(Debug, Clone, PartialEq)]
pub struct PaceNoteIniSettings {
    pub language: String,
    pub sounds: String,
    pub replay_speeds: Vec<f32>,
    pub show_replay_hud: bool,
    pub mute_replay_pacenotes: bool,
    pub no_wrong_way: bool,
}

/// Default 17 replay speed steps hardcoded in `Plugins/PaceNote.dll` (`0x1001dcb0`).
pub const DEFAULT_PACENOTE_REPLAY_SPEEDS: [f32; 17] = [
    0.005, 0.01, 0.03, 0.06, 0.125, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 4.0, 6.0, 8.0,
    10.0,
];

impl Default for PaceNoteIniSettings {
    fn default() -> Self {
        Self {
            language: "english".to_string(),
            sounds: "english/male/steve".to_string(),
            replay_speeds: DEFAULT_PACENOTE_REPLAY_SPEEDS.to_vec(),
            // Exact `PaceNote.dll` defaults: `showReplayHUD = 0` (`0x10082b04`),
            // `muteReplayPacenotes = 1` (`0x10032f73`), `noWrongWay = 0` (`0x100738e2`).
            show_replay_hud: false,
            mute_replay_pacenotes: true,
            no_wrong_way: false,
        }
    }
}

/// Metadata for a single pacenote ID.
#[derive(Debug, Clone)]
pub struct PaceNoteDef {
    pub id: u32,
    pub key: String,
    pub label: String,
    pub short_code: String,
    pub sound_file: Option<String>,
    /// Full ordered `Snd0..SndN` sequence authored in PaceNote package INIs (falls back to `sound_file`).
    pub sound_files: Vec<String>,
    /// Per-note `link=` directive (`INTO` / `ONTO` / empty-suppress / default).
    pub link_hint: PaceNoteLinkHint,
    pub severity: NoteSeverity,
    pub direction: NoteDirection,
    pub category: PaceNoteCategory,
    /// Optional legacy vanilla RBR `0..=32` fallback ID (`standard=<LEGACY_NAME>` in PaceNote INIs)
    /// written into `field0` when encoding an extended ID with `flags::EXTENDED_ID` (`0x4000`).
    pub standard_fallback_id: Option<u32>,
}

/// RBR `.dls` pacenote modifier bitflags (`RichardBurnsRally_SSE.exe!0x004b5540`, `E25_BitId`,
/// cross-checked against real `track-10_O.dls` / `track-127_N.dls` trigger words & `PaceNote.dll`).
pub mod flags {
    pub const NARROWS: u32 = 0x0001;
    pub const WIDEOUT: u32 = 0x0002;
    pub const TIGHTENS: u32 = 0x0004;
    pub const HAS_TAKE: u32 = 0x0008;
    pub const DONT_CUT: u32 = 0x0020;
    pub const CUT: u32 = 0x0040;
    pub const TIGHTENS_BAD: u32 = 0x0080;
    /// Single `PaceNote.dll` bit (`0x0100`): labeled `"NoLink"` on normal callouts (suppresses auto
    /// `INTO`/`ONTO`/`AND`/distance links) and `"Sticky"` on control notes (`0x0fea..=0x0ff6`).
    pub const STICKY: u32 = 0x0100;
    pub const NO_LINK: u32 = STICKY;
    /// Runtime-only visited bit set in memory by `PaceNote.dll!0x10033338`; always cleared on write.
    pub const RUNTIME_VISITED: u32 = 0x0200;
    pub const LONG: u32 = 0x0400;
    /// Retail `RBR!0x004b55af` (`test ah, 0x8 -> 0x2e`, `plus.ogg`, `A1-O1-9`).
    pub const PLUS: u32 = 0x0800;
    /// Retail `RBR!0x004b55bc` (`test ah, 0x10 -> 0x2f`, `minus.ogg`, `A1-O1-9`).
    pub const MINUS: u32 = 0x1000;
    pub const MAYBE: u32 = 0x2000;
    pub const EXTENDED_ID: u32 = 0x4000;
    pub const EXTENDED_ID_SHIFT: u32 = 19;
    pub const EXTENDED_ID_MASK: u32 = 0x7ff8_0000;
    /// Runtime-only high bit cleared on write (`PaceNote.dll!0x1002f690`).
    pub const RUNTIME_HIGH: u32 = 0x8000_0000;
    /// Persistent modifier/control bits retained on `DlsCalloutNote.flags` in memory
    /// (strips runtime bits `0x8000_0200` and extended-ID carrier `0x7ff8_4000`).
    pub const PERSISTENT_MODIFIER_MASK: u32 = 0x0007_bdff;
    /// The 9 user-editable flag bits exposed in the Pacenote Editor inspector.
    pub const EDITOR_MODIFIER_MASK: u32 =
        NARROWS | WIDEOUT | TIGHTENS | DONT_CUT | CUT | TIGHTENS_BAD | NO_LINK | LONG | MAYBE;

    /// Strips runtime-only bits (`0x8000_0200`) and extended-ID carrier bits (`0x7ff8_4000`).
    #[inline]
    #[must_use]
    pub const fn sanitize_callout_flags(raw: u32) -> u32 {
        raw & PERSISTENT_MODIFIER_MASK
    }

    /// Toggles one bit in [`EDITOR_MODIFIER_MASK`] while enforcing semantic opposite exclusion
    /// (`TIGHTENS` ↔ `TIGHTENS_BAD`, `NARROWS` ↔ `WIDEOUT`, `DONT_CUT` ↔ `CUT`).
    #[inline]
    #[must_use]
    pub const fn toggle_modifier(raw: u32, bit: u32) -> u32 {
        let clean = sanitize_callout_flags(raw);
        let b = bit & EDITOR_MODIFIER_MASK;
        if b == 0 {
            return clean;
        }
        if (clean & b) != 0 {
            clean & !b
        } else {
            let clear_opposite = match b {
                NARROWS => WIDEOUT,
                WIDEOUT => NARROWS,
                TIGHTENS => TIGHTENS_BAD,
                TIGHTENS_BAD => TIGHTENS,
                DONT_CUT => CUT,
                CUT => DONT_CUT,
                _ => 0,
            };
            (clean & !clear_opposite) | b
        }
    }
}

/// Metadata for one discovered RSF `Plugins/PaceNote/sounds/` co-driver voice pack.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VoicePackInfo {
    /// Relative voice pack path inside `Plugins/PaceNote/sounds/` (e.g. `"english/male/steve"`).
    pub id: String,
    /// Human-readable label (e.g. `"ENGLISH / STEVE (459)"`).
    pub label: String,
    pub dir: PathBuf,
    pub clip_count: usize,
}

/// Loaded co-driver pacenote catalog + resolved voice pack directory.
#[derive(Debug, Clone)]
pub struct PaceNoteCatalog {
    pub voice_dir: Option<PathBuf>,
    pub active_voice_pack: String,
    pub active_style: String,
    pub ini_settings: PaceNoteIniSettings,
    /// Sorted extended range callout buckets parsed from `config/ranges/Extended.ini`
    /// (`30, 40, 50, 60, 70, 80, 100, 120, 140, 150, 160, 180, 200, 250, ... 1000` m).
    pub range_buckets: Vec<u32>,
    defs: HashMap<u32, PaceNoteDef>,
}

fn resolve_child_case_insensitive(parent: &Path, name: &str) -> PathBuf {
    let exact = parent.join(name);
    if exact.exists() {
        return exact;
    }
    if let Ok(entries) = fs::read_dir(parent) {
        for entry in entries.flatten() {
            if entry
                .file_name()
                .to_str()
                .is_some_and(|n| n.eq_ignore_ascii_case(name))
            {
                return entry.path();
            }
        }
    }
    exact
}

fn resolve_pacenote_root(game_root: &Path) -> PathBuf {
    let plugins = resolve_child_case_insensitive(game_root, "Plugins");
    let canonical = plugins.join("Pacenote");
    if canonical.is_dir() {
        return canonical;
    }
    resolve_child_case_insensitive(&plugins, "PaceNote")
}

impl PaceNoteCatalog {
    /// Discovers all installed `.ogg` co-driver voice packs under `Plugins/Pacenote/sounds/`.
    #[must_use]
    pub fn discover_voice_packs(game_root: &Path) -> Vec<VoicePackInfo> {
        let pn_root = resolve_pacenote_root(game_root);
        let Some(sounds_root) =
            crate::vfs::resolve_path_ci(&pn_root, "sounds").filter(|p| p.is_dir())
        else {
            return Vec::new();
        };
        let mut packs = Vec::new();
        fn walk(
            root: &Path,
            cur: &Path,
            depth: usize,
            ancestors: &mut Vec<PathBuf>,
            dirs_visited: &mut usize,
            out: &mut Vec<VoicePackInfo>,
        ) {
            const MAX_DEPTH: usize = 16;
            const MAX_DIRS: usize = 4_096;
            if depth > MAX_DEPTH || *dirs_visited >= MAX_DIRS {
                return;
            }
            let Ok(canon) = fs::canonicalize(cur) else {
                return;
            };
            if ancestors.contains(&canon) {
                return;
            }
            *dirs_visited += 1;
            ancestors.push(canon);
            let Ok(entries) = fs::read_dir(cur) else {
                ancestors.pop();
                return;
            };
            let mut ogg_count = 0usize;
            let mut subdirs = Vec::new();
            for entry in entries.flatten() {
                let p = entry.path();
                let Ok(meta) = fs::metadata(&p) else {
                    continue;
                };
                if meta.is_dir() {
                    subdirs.push(p);
                } else if meta.is_file()
                    && p.extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("ogg"))
                {
                    ogg_count += 1;
                }
            }
            if ogg_count >= 12
                && let Ok(rel) = cur.strip_prefix(root)
            {
                let id = rel.to_string_lossy().replace('\\', "/");
                if !id.is_empty() {
                    let pretty = id
                        .split('/')
                        .filter(|seg| !seg.eq_ignore_ascii_case("male") && !seg.eq_ignore_ascii_case("female"))
                        .map(str::to_ascii_uppercase)
                        .collect::<Vec<_>>()
                        .join(" / ");
                    let label = format!("{pretty} ({ogg_count})");
                    out.push(VoicePackInfo {
                        id,
                        label,
                        dir: cur.to_path_buf(),
                        clip_count: ogg_count,
                    });
                }
            }
            subdirs.sort();
            for sd in subdirs {
                walk(root, &sd, depth + 1, ancestors, dirs_visited, out);
            }
            ancestors.pop();
        }
        let mut ancestors = Vec::new();
        let mut dirs_visited = 0usize;
        walk(
            &sounds_root,
            &sounds_root,
            0,
            &mut ancestors,
            &mut dirs_visited,
            &mut packs,
        );
        packs.sort_by(|a, b| b.clip_count.cmp(&a.clip_count).then_with(|| a.id.cmp(&b.id)));
        packs
    }

    /// Discovers available pacenote naming styles (`Numeric`, `Descriptive`, `Rbr-Enhanced`, etc.)
    /// under `Plugins/PaceNote/config/pacenotes/`.
    #[must_use]
    pub fn discover_styles(game_root: &Path) -> Vec<String> {
        let pn_root = resolve_pacenote_root(game_root);
        let mut styles = Vec::new();
        if let Some(dir) = crate::vfs::resolve_path_ci(&pn_root, "config/pacenotes")
            && let Ok(entries) = fs::read_dir(&dir)
        {
            for e in entries.flatten() {
                let p = e.path();
                if p.is_file()
                    && p.extension()
                        .and_then(|ex| ex.to_str())
                        .is_some_and(|ex| ex.eq_ignore_ascii_case("ini"))
                    && let Some(stem) = p.file_stem().and_then(|s| s.to_str())
                {
                    styles.push(stem.to_string());
                }
            }
        }
        styles.sort();
        if styles.is_empty() {
            styles.push("Numeric".to_string());
        }
        styles
    }

    /// Loads the PaceNote catalog and active `.ogg` voice pack from `game_root/Plugins/PaceNote/`.
    #[must_use]
    pub fn load_from_game_root(game_root: &Path) -> Self {
        Self::load_with_options(game_root, None, None)
    }

    /// Loads the PaceNote catalog with an optional explicit voice pack override (e.g.
    /// `"french/male/christophe"`) and pacenote style override (e.g. `"Descriptive"`, `"Numeric"`).
    #[must_use]
    pub fn load_with_options(
        game_root: &Path,
        voice_pack_override: Option<&str>,
        style_override: Option<&str>,
    ) -> Self {
        let mut defs = default_rbr_note_defs();
        let pn_root = resolve_pacenote_root(game_root);

        // Resolve PaceNote.ini `[SETTINGS]` (`language`, `sounds`, replay/wrong-way flags).
        let mut ini_settings = PaceNoteIniSettings::default();
        if let Ok(bytes) = fs::read(resolve_child_case_insensitive(&pn_root, "PaceNote.ini")) {
            let ini = IniDoc::parse_bytes(&bytes);
            if let Some(sec) = ini.section("SETTINGS") {
                if let Some(snd) = sec.get_unquoted("sounds") {
                    let s = strip_ini_comment(snd).replace('\\', "/");
                    if !s.is_empty() {
                        ini_settings.sounds = s;
                    }
                }
                if let Some(lang) = sec.get_unquoted("language") {
                    let l = strip_ini_comment(lang).to_ascii_lowercase();
                    if !l.is_empty() {
                        ini_settings.language = l;
                    }
                }
                if let Some(speeds) = sec.get_unquoted("replaySpeeds") {
                    let parsed: Vec<f32> = strip_ini_comment(speeds)
                        .split(|c: char| c == ',' || c.is_whitespace())
                        .filter_map(|t| t.parse::<f32>().ok())
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .collect();
                    if !parsed.is_empty() {
                        ini_settings.replay_speeds = parsed;
                    }
                }
                if let Some(v) = sec.get_bool("showReplayHUD") {
                    ini_settings.show_replay_hud = v;
                }
                if let Some(v) = sec.get_bool("muteReplayPacenotes") {
                    ini_settings.mute_replay_pacenotes = v;
                }
                if let Some(v) = sec.get_bool("noWrongWay") {
                    ini_settings.no_wrong_way = v;
                }
            }
        }
        let mut voice_rel = ini_settings.sounds.clone();
        if let Some(ov) = voice_pack_override
            && !ov.trim().is_empty()
        {
            voice_rel = ov.trim().replace('\\', "/");
        }
        let voice_dir = {
            let rel_path = format!("sounds/{voice_rel}");
            if let Some(p) = crate::vfs::resolve_path_ci(&pn_root, &rel_path).filter(|p| p.is_dir()) {
                Some(p)
            } else if let Some(fallback) =
                crate::vfs::resolve_path_ci(&pn_root, "sounds/english/male/steve")
                    .filter(|p| p.is_dir())
            {
                voice_rel = "english/male/steve".to_string();
                Some(fallback)
            } else {
                None
            }
        };

        let active_style = style_override
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("Numeric")
            .to_string();
        let is_default_numeric = active_style.eq_ignore_ascii_case("Numeric");

        // Load PaceNote display strings from `language/english/` then overlay configured `language/`.
        let mut strings = load_pacenote_strings_for_lang(&pn_root, "english");
        if !ini_settings.language.eq_ignore_ascii_case("english") {
            let localized = load_pacenote_strings_for_lang(&pn_root, &ini_settings.language);
            strings.extend(localized);
        }
        let range_buckets = load_extended_range_buckets(&pn_root);

        // Overlay ID -> sound/category/fallback mappings from baseline + Extended package INIs.
        let pkg_dir = crate::vfs::resolve_path_ci(&pn_root, "config/pacenotes/packages")
            .unwrap_or_else(|| pn_root.join("config/pacenotes/packages"));
        let base_packages: &[(&str, PaceNoteCategory)] = &[
            ("corners/Numeric.ini", PaceNoteCategory::Corners),
            ("cautions/Extended.ini", PaceNoteCategory::Cautions),
            ("obstacles/Extended.ini", PaceNoteCategory::Obstacles),
            ("line/Extended.ini", PaceNoteCategory::Line),
            ("road/Extended.ini", PaceNoteCategory::Road),
            ("surface/Extended.ini", PaceNoteCategory::Surface),
            ("condition/Extended.ini", PaceNoteCategory::Condition),
            ("driving/Extended.ini", PaceNoteCategory::Driving),
            ("construction/Extended.ini", PaceNoteCategory::Construction),
            ("additional/Extended.ini", PaceNoteCategory::Additional),
            ("adjectives/Extended.ini", PaceNoteCategory::Adjectives),
            ("prepositions/Extended.ini", PaceNoteCategory::Prepositions),
            ("links/Extended.ini", PaceNoteCategory::Links),
        ];
        for &(rel, cat) in base_packages {
            if let Some(p) = crate::vfs::resolve_path_ci(&pkg_dir, rel)
                && let Ok(bytes) = fs::read(&p)
            {
                parse_package_ini(&bytes, cat, false, &strings, &mut defs);
            }
        }

        // Apply direct `packages/corners/<style>.ini` if present and non-default.
        if !is_default_numeric
            && let Some(corner_p) =
                crate::vfs::resolve_path_ci(&pkg_dir, &format!("corners/{active_style}.ini"))
            && let Ok(bytes) = fs::read(&corner_p)
        {
            parse_package_ini(&bytes, PaceNoteCategory::Corners, true, &strings, &mut defs);
        }

        // Traverse 2-level top-level style wrapper INI (`config/pacenotes/<style>.ini`):
        // `[PACKAGE::*]` `fileN=` -> `packages/<pkg>.ini` `[CATEGORY::<NAME>]` `file=` -> leaf INI.
        let config_dir = crate::vfs::resolve_path_ci(&pn_root, "config/pacenotes")
            .unwrap_or_else(|| pn_root.join("config/pacenotes"));
        if let Some(top_style_ini) =
            crate::vfs::resolve_path_ci(&config_dir, &format!("{active_style}.ini"))
            && let Ok(bytes) = fs::read(&top_style_ini)
        {
            let doc = IniDoc::parse_bytes(&bytes);
            for sec in doc.sections() {
                for (k, v) in sec.iter() {
                    if !k.to_ascii_lowercase().starts_with("file") {
                        continue;
                    }
                    let rel = strip_ini_comment(v).trim_matches('"').replace('\\', "/");
                    let Some(sub_path) = crate::vfs::resolve_path_ci(&config_dir, &rel) else {
                        continue;
                    };
                    let Ok(sub_bytes) = fs::read(&sub_path) else {
                        continue;
                    };
                    let sub_doc = IniDoc::parse_bytes(&sub_bytes);
                    let mut saw_category = false;
                    let sub_parent = sub_path.parent().unwrap_or(&pkg_dir);
                    for sub_sec in sub_doc.sections() {
                        if let Some(cat_name) = sub_sec
                            .name
                            .strip_prefix("CATEGORY::")
                            .or_else(|| sub_sec.name.strip_prefix("category::"))
                        {
                            saw_category = true;
                            let cat = PaceNoteCategory::from_name(cat_name);
                            for (ck, cv) in sub_sec.iter() {
                                if !ck.to_ascii_lowercase().starts_with("file") {
                                    continue;
                                }
                                let leaf_rel =
                                    strip_ini_comment(cv).trim_matches('"').replace('\\', "/");
                                if let Some(leaf_path) =
                                    crate::vfs::resolve_path_ci(sub_parent, &leaf_rel)
                                    && let Ok(leaf_bytes) = fs::read(&leaf_path)
                                {
                                    let override_labels =
                                        !is_default_numeric && cat == PaceNoteCategory::Corners;
                                    parse_package_ini(
                                        &leaf_bytes,
                                        cat,
                                        override_labels,
                                        &strings,
                                        &mut defs,
                                    );
                                }
                            }
                        }
                    }
                    if !saw_category {
                        let cat = category_from_rel_path(&rel);
                        let override_labels =
                            !is_default_numeric && cat == PaceNoteCategory::Corners;
                        parse_package_ini(
                            &sub_bytes,
                            cat,
                            override_labels,
                            &strings,
                            &mut defs,
                        );
                    }
                }
            }
        }

        Self {
            voice_dir,
            active_voice_pack: voice_rel,
            active_style,
            ini_settings,
            range_buckets,
            defs,
        }
    }

    #[must_use]
    pub fn get(&self, id: u32) -> Option<&PaceNoteDef> {
        self.defs.get(&id)
    }

    #[must_use]
    pub fn count(&self) -> usize {
        self.defs.len()
    }

    /// Returns the optional legacy vanilla RBR `0..=32` fallback ID (`standard=<LEGACY_NAME>`)
    /// for an extended pacenote ID, used when encoding `0x4000` extended triggers.
    #[must_use]
    pub fn standard_fallback_id(&self, id: u32) -> Option<u32> {
        self.defs.get(&id).and_then(|d| d.standard_fallback_id)
    }

    /// Non-empty categories present in this catalog in canonical [`PaceNoteCategory::ALL`] order
    /// (followed by [`PaceNoteCategory::Other`] if any uncategorized notes exist).
    #[must_use]
    pub fn categories(&self) -> Vec<PaceNoteCategory> {
        let mut out = Vec::with_capacity(PaceNoteCategory::ALL.len() + 1);
        for cat in PaceNoteCategory::ALL {
            if self.defs.values().any(|d| d.category == cat) {
                out.push(cat);
            }
        }
        if self.defs.values().any(|d| d.category == PaceNoteCategory::Other) {
            out.push(PaceNoteCategory::Other);
        }
        out
    }

    /// All notes belonging to `category` in deterministic ergonomic palette order:
    /// - For [`PaceNoteCategory::Corners`]: tightest-to-fastest paired L/R order
    ///   (`[0,11, 102,112, 1,10, 2,9, 3,8, 4,7, 5,6, 26,25, 120..=127]`), then ascending `id`.
    /// - For all other categories: ascending `id`.
    #[must_use]
    pub fn notes_in_category(&self, category: PaceNoteCategory) -> Vec<&PaceNoteDef> {
        const CORNER_ORDER: &[u32] = &[
            0, 11, 102, 112, 1, 10, 2, 9, 3, 8, 4, 7, 5, 6, 26, 25, 120, 121, 122, 123, 124, 125,
            126, 127,
        ];
        let mut notes: Vec<&PaceNoteDef> = self
            .defs
            .values()
            .filter(|d| d.category == category)
            .collect();
        if category == PaceNoteCategory::Corners {
            notes.sort_by_key(|d| {
                let rank = CORNER_ORDER
                    .iter()
                    .position(|&id| id == d.id)
                    .unwrap_or(CORNER_ORDER.len());
                (rank, d.id)
            });
        } else {
            notes.sort_by_key(|d| d.id);
        }
        notes
    }

    /// All catalog notes flattened in [`Self::categories`] palette order.
    #[must_use]
    pub fn all_notes(&self) -> Vec<&PaceNoteDef> {
        let mut out = Vec::with_capacity(self.defs.len());
        for cat in self.categories() {
            out.extend(self.notes_in_category(cat));
        }
        out
    }

    /// Resolves a voice clip filename (e.g. `"four_left.ogg"` or `"100.ogg"`) inside `voice_dir`.
    #[must_use]
    pub fn resolve_sound(&self, filename: &str) -> Option<PathBuf> {
        let dir = self.voice_dir.as_ref()?;
        let direct = dir.join(filename);
        if direct.is_file() {
            return Some(direct);
        }
        let want = filename.to_ascii_lowercase();
        let want_ogg = (!want.ends_with(".ogg")).then(|| format!("{want}.ogg"));
        if let Some(ref with_ext) = want_ogg {
            let p_ext = dir.join(with_ext);
            if p_ext.is_file() {
                return Some(p_ext);
            }
        }
        // Case-insensitive lookup fallback for Linux/macOS case-sensitive filesystems.
        let entries = fs::read_dir(dir).ok()?;
        for entry in entries.flatten() {
            let low = entry.file_name().to_string_lossy().to_ascii_lowercase();
            if low == want || want_ogg.as_deref() == Some(low.as_str()) {
                return Some(entry.path());
            }
        }
        None
    }

    /// Registers or replaces a pacenote definition by ID.
    pub fn insert_def(&mut self, def: PaceNoteDef) {
        self.defs.insert(def.id, def);
    }

    /// Formats a human-readable HUD string combining note label and modifier bitflags.
    #[must_use]
    pub fn format_callout(&self, id: u32, note_flags: u32) -> Option<(String, String, NoteSeverity, NoteDirection)> {
        let def = self.defs.get(&id)?;
        let mut text = def.label.clone();
        let mut severity = def.severity;

        if (note_flags & flags::LONG) != 0 {
            text.push_str(" LONG");
        }
        if (note_flags & flags::TIGHTENS_BAD) != 0 {
            text.push_str(" TIGHTENS BAD");
            if matches!(severity, NoteSeverity::Fast | NoteSeverity::Medium) {
                severity = NoteSeverity::HairpinOrTight;
            }
        } else if (note_flags & flags::TIGHTENS) != 0 {
            text.push_str(" TIGHTENS");
        }
        if (note_flags & flags::NARROWS) != 0 {
            text.push_str(" NARROWS");
        } else if (note_flags & flags::WIDEOUT) != 0 {
            text.push_str(" WIDENS");
        }
        if (note_flags & flags::DONT_CUT) != 0 {
            text.push_str(" DON'T CUT");
        } else if (note_flags & flags::CUT) != 0 {
            text.push_str(" CUT");
        }
        if (note_flags & flags::MAYBE) != 0 {
            text.push_str(" MAYBE");
        }
        Some((text, def.short_code.clone(), severity, def.direction))
    }

    /// Resolves the ordered list of `.ogg` voice clips for a pacenote with explicit retail
    /// phrasing (`RBR!0x004b5760`, `0x004b6650`):
    /// - optional leading `"and.ogg"` when the previous note armed a `< 30 m` pending `AND` link
    /// - base corner/hazard clip + modifier clips
    /// - optional trailing numeric distance clip ONLY when an explicit authored distance (`>= 22.5 m`
    ///   snapping to `>= 30 m`) was requested (`explicit_distance_m`)
    /// - optional trailing `"into.ogg"` / `"onto.ogg"` (`trailing_link_clip`).
    #[must_use]
    pub fn sound_clips_for_retail(
        &self,
        id: u32,
        note_flags: u32,
        prefix_and: bool,
        trailing_link_clip: Option<&str>,
        explicit_distance_m: Option<f32>,
    ) -> Vec<PathBuf> {
        let mut clips = Vec::new();
        if prefix_and && let Some(p) = self.resolve_sound("and.ogg") {
            clips.push(p);
        }
        clips.extend(self.resolve_note_clips_for_flags(id, note_flags));
        if (note_flags & flags::LONG) != 0
            && let Some(p) = self.resolve_sound("long.ogg")
        {
            clips.push(p);
        }
        if (note_flags & flags::PLUS) != 0
            && let Some(p) = self.resolve_sound("plus.ogg")
        {
            clips.push(p);
        } else if (note_flags & flags::MINUS) != 0
            && let Some(p) = self.resolve_sound("minus.ogg")
        {
            clips.push(p);
        }
        if (note_flags & flags::TIGHTENS_BAD) != 0
            && let Some(p) = self.resolve_sound("tightensbad.ogg")
        {
            clips.push(p);
        } else if (note_flags & flags::TIGHTENS) != 0
            && let Some(p) = self.resolve_sound("tightens.ogg")
        {
            clips.push(p);
        }
        if (note_flags & flags::NARROWS) != 0
            && let Some(p) = self.resolve_sound("narrows.ogg")
        {
            clips.push(p);
        } else if (note_flags & flags::WIDEOUT) != 0
            && let Some(p) = self.resolve_sound("wideout.ogg")
        {
            clips.push(p);
        }
        if (note_flags & flags::DONT_CUT) != 0
            && let Some(p) = self.resolve_sound("dontcut.ogg")
        {
            clips.push(p);
        } else if (note_flags & flags::CUT) != 0
            && let Some(p) = self.resolve_sound("cut.ogg")
        {
            clips.push(p);
        }
        if (note_flags & flags::MAYBE) != 0
            && let Some(p) = self.resolve_sound("maybe.ogg")
        {
            clips.push(p);
        }
        if let Some(dist) = explicit_distance_m
            && (note_flags & flags::NO_LINK) == 0
            && let Some(p) = self.resolve_distance_clip(dist)
        {
            clips.push(p);
        }
        if let Some(link_clip) = trailing_link_clip
            && (note_flags & flags::STICKY) == 0
            && let Some(p) = self.resolve_sound(link_clip)
        {
            clips.push(p);
        }
        clips
    }

    /// Resolves the ordered list of `.ogg` voice clips for a pacenote `(id, flags, optional_next_dist)`.
    #[must_use]
    pub fn sound_clips_for(&self, id: u32, note_flags: u32, distance_after_m: Option<f32>) -> Vec<PathBuf> {
        let snapped = distance_after_m.and_then(|m| self.quantize_distance_m(m));
        let trailing_link = if (note_flags & flags::STICKY) == 0 && snapped.is_some_and(|s| s <= 10) {
            Some(if id == 27 { "onto.ogg" } else { "into.ogg" })
        } else {
            None
        };
        let explicit_dist = snapped.filter(|&s| s >= 30).map(|s| s as f32);
        self.sound_clips_for_retail(id, note_flags, false, trailing_link, explicit_dist)
    }

    /// Snaps a positive straight distance in meters to the active catalog's range bucket table
    /// (`PaceNote.dll!0x10042070` / `RBR!0x004b66d9`: `floor(meters)` before midpoint lookup,
    /// `<= 10 -> 10`, honoring `config/ranges/*.ini` buckets including `< 30 m` overrides when
    /// authored, `A1-O1-8`).
    #[must_use]
    pub fn quantize_distance_m(&self, meters: f32) -> Option<u32> {
        if !meters.is_finite() || meters <= 0.0 {
            return None;
        }
        let floored = meters.floor();
        if floored <= 10.0 {
            return Some(10);
        }
        let mut candidates: Vec<u32> = if !self.range_buckets.is_empty() {
            let mut with_clips: Vec<u32> = self
                .range_buckets
                .iter()
                .copied()
                .filter(|&b| {
                    b > 0
                        && (b < 30
                            || self.voice_dir.is_none()
                            || self.resolve_sound(&format!("{b}.ogg")).is_some())
                })
                .collect();
            if with_clips.iter().all(|&b| b >= 30) {
                // Ensure retail link buckets `10` & `15` anchor the `< 30 m` boundary unless
                // the range INI explicitly authored `< 30 m` buckets.
                with_clips.push(10);
                with_clips.push(15);
            }
            if with_clips.iter().any(|&b| b >= 30) {
                with_clips
            } else {
                RETAIL_DISTANCE_BUCKETS.to_vec()
            }
        } else {
            RETAIL_DISTANCE_BUCKETS.to_vec()
        };
        if candidates.is_empty() {
            return snap_retail_distance(meters);
        }
        candidates.sort_unstable();
        candidates.dedup();
        if floored <= candidates[0] as f32 {
            return Some(candidates[0]);
        }
        for w in candidates.windows(2) {
            let a = w[0] as f32;
            let b = w[1] as f32;
            if floored <= b {
                let t = (floored - a) / (b - a);
                return Some(if t < 0.5 { w[0] } else { w[1] });
            }
        }
        candidates.last().copied()
    }

    /// Resolves a straight distance in meters (`>= 30 m` after quantization) to the nearest
    /// numeric distance clip actually shipped in the active voice pack.
    #[must_use]
    pub fn resolve_distance_clip(&self, meters: f32) -> Option<PathBuf> {
        if !meters.is_finite() || meters <= 0.0 {
            return None;
        }
        if let Some(bucket) = self.quantize_distance_m(meters).filter(|&b| b >= 30)
            && let Some(p) = self.resolve_sound(&format!("{bucket}.ogg"))
        {
            return Some(p);
        }
        let bucket = quantize_callout_distance(meters)?;
        self.resolve_sound(&format!("{bucket}.ogg"))
    }

    /// Resolves ONE selected voice take (`Snd0..SndN`) for `(note_id, note_flags)` matching
    /// `PaceNote.dll!0x10033833..0x10033870` (`D1-2`): when `HAS_TAKE` (`0x0008`) is set, selects
    /// `take_idx = (note_flags >> 16) & 7`, else take `0`, falling back to the first present take.
    #[must_use]
    pub fn resolve_note_clips_for_flags(&self, note_id: u32, note_flags: u32) -> Vec<PathBuf> {
        let Some(def) = self.defs.get(&note_id) else {
            return Vec::new();
        };
        let take_idx = if (note_flags & flags::HAS_TAKE) != 0 {
            ((note_flags >> 16) & 7) as usize
        } else {
            0
        };
        if !def.sound_files.is_empty() {
            if let Some(sf) = def.sound_files.get(take_idx)
                && let Some(p) = self.resolve_sound(sf)
            {
                return vec![p];
            }
            if let Some(sf) = def.sound_files.first()
                && let Some(p) = self.resolve_sound(sf)
            {
                return vec![p];
            }
            for sf in &def.sound_files {
                if let Some(p) = self.resolve_sound(sf) {
                    return vec![p];
                }
            }
        } else if let Some(sf) = &def.sound_file
            && let Some(p) = self.resolve_sound(sf)
        {
            return vec![p];
        }
        Vec::new()
    }

    /// Resolves the default voice take (`Snd0`) for `note_id` actually present in the active voice pack.
    #[must_use]
    pub fn resolve_note_clips(&self, note_id: u32) -> Vec<PathBuf> {
        self.resolve_note_clips_for_flags(note_id, 0)
    }
}

/// Retail RBR 16-bucket distance snap table (`RBR!0x00572e60`, midpoint threshold `0.5`).
pub const RETAIL_DISTANCE_BUCKETS: [u32; 16] = [
    10, 15, 30, 50, 70, 100, 150, 200, 300, 400, 500, 600, 700, 800, 900, 1000,
];

/// Snaps any positive straight distance in meters to retail RBR / `PaceNote.dll` exact 16-bucket
/// table (`PaceNote.dll!0x10042070` `floor()` + `RBR!0x004b66d9` `cvttss2si` + `0x00572e60`:
/// `<= 10 -> 10`, else midpoint `0.5` across `[10, 15, 30, 50, 70, 100, 150, 200, 300..1000]`).
#[must_use]
pub fn snap_retail_distance(meters: f32) -> Option<u32> {
    if !meters.is_finite() || meters <= 0.0 {
        return None;
    }
    let floored = meters.floor();
    if floored <= 10.0 {
        return Some(10);
    }
    for i in 0..RETAIL_DISTANCE_BUCKETS.len() - 1 {
        let lo = RETAIL_DISTANCE_BUCKETS[i] as f32;
        let hi = RETAIL_DISTANCE_BUCKETS[i + 1] as f32;
        if floored < lo + (hi - lo) * 0.5 {
            return Some(RETAIL_DISTANCE_BUCKETS[i]);
        }
    }
    Some(*RETAIL_DISTANCE_BUCKETS.last().unwrap_or(&1000))
}

/// Quantizes a straight distance in meters to the nearest standard retail voice clip
/// (`30, 50, 70, 100, 150, 200, 300..=1000`, `PaceNote.dll!0x10042070` / `RBR!0x00572e60`):
/// floors `meters` first so `[23.0, 30.0) m` snaps to `30` while `[22.0, 23.0) m` snaps to `15`.
#[must_use]
pub fn quantize_callout_distance(meters: f32) -> Option<u32> {
    snap_retail_distance(meters).filter(|&b| b >= 30)
}

/// Non-destructive per-stage custom pacenote overrides persisted under `saves_dir/pacenotes/`
/// in BTB / `PaceNote.dll` wire-compatible INI format (`[META]` + `[PACENOTES]` + `[P0]..[PN]`).
///
/// Overrides replace ONLY co-driver callout notes (`callout_notes`) and never alter stage timing
/// markers (`Start=21`, `Split=23`, `Finish=22` marker, `Stop=24`) or mutate `out/rbr_game/`.
#[derive(Debug, Clone, PartialEq)]
pub struct StagePaceNoteOverrides {
    pub stage_spec: String,
    pub style: Option<String>,
    pub notes: Vec<DlsCalloutNote>,
    /// `PaceNote.dll` dynamic callout control notes (`0x0fea`/`0x0feb`/`0x0ff5`/`0x0ff6`, `D1-1`).
    pub control_notes: Vec<DlsControlNote>,
}

impl StagePaceNoteOverrides {
    /// Normalizes a stage identifier (`Maps/track-10_O`, `RX_CONTENT/Tracks/Bareyo`, etc.)
    /// into a canonical slash-separated key.
    #[must_use]
    pub fn normalize_stage_key(stage_spec: &str) -> String {
        stage_spec
            .trim()
            .replace('\\', "/")
            .trim_matches('/')
            .to_string()
    }

    /// Computes the collision-resistant override path under `saves_dir/pacenotes/<slug>_<hash64>.ini`.
    #[must_use]
    pub fn override_path(saves_dir: &Path, stage_spec: &str) -> PathBuf {
        let normalized = Self::normalize_stage_key(stage_spec);
        let slug: String = normalized
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() {
                    c.to_ascii_lowercase()
                } else {
                    '_'
                }
            })
            .take(64)
            .collect();
        let slug = if slug.is_empty() {
            "stage".to_string()
        } else {
            slug
        };
        let fp = ContentFingerprint::of_bytes(normalized.as_bytes()).hash_a;
        saves_dir
            .join("pacenotes")
            .join(format!("{slug}_{fp:016x}.ini"))
    }

    /// Serializes this override set into BTB / `PaceNote.dll` wire-compatible INI text.
    #[must_use]
    pub fn to_btb_ini_string(&self, catalog: &PaceNoteCatalog) -> String {
        let mut trigs: Vec<DlsTriggerEntry> = Vec::with_capacity(self.notes.len() + self.control_notes.len());
        for &note in &self.notes {
            if note.distance_m.is_finite() && !is_non_callout_metadata_id(note.note_id) {
                trigs.push(DlsTriggerEntry::from_callout_note(
                    note,
                    catalog.standard_fallback_id(note.note_id),
                ));
            }
        }
        for &cn in &self.control_notes {
            if cn.distance_m.is_finite()
                && matches!(cn.note_id, 0x0fea | 0x0feb | 0x0ff5 | 0x0ff6)
            {
                trigs.push(DlsTriggerEntry::from_control_note(cn));
            }
        }
        trigs.sort_by(|a, b| a.distance_m().total_cmp(&b.distance_m()));

        let mut out = String::with_capacity(128 + trigs.len() * 52);
        out.push_str("[META]\n");
        out.push_str("version=1\n");
        out.push_str(&format!(
            "stage_spec={}\n",
            Self::normalize_stage_key(&self.stage_spec)
        ));
        if let Some(style) = &self.style
            && !style.trim().is_empty()
        {
            out.push_str(&format!("style={}\n", style.trim()));
        }
        out.push_str("\n[PACENOTES]\n");
        out.push_str(&format!("count={}\n", trigs.len()));

        for (i, trig) in trigs.iter().enumerate() {
            out.push_str(&format!(
                "\n[P{i}]\ntype={}\ndistance={:.3}\nflag={}\n",
                trig.field0,
                trig.distance_m(),
                trig.field1
            ));
        }
        out
    }

    /// Parses either a saved [`StagePaceNoteOverrides`] file (`[META]` + `[PACENOTES]`) or a stock
    /// BTB `pacenotes.ini` file (supporting European comma-decimal floats and extended `0x4000` IDs).
    pub fn parse_ini_str(text: &str, fallback_stage_spec: &str) -> Result<Self> {
        let doc = IniDoc::parse_str(text);
        let stage_spec = doc
            .section("META")
            .and_then(|s| s.get_unquoted("stage_spec"))
            .map(Self::normalize_stage_key)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| Self::normalize_stage_key(fallback_stage_spec));
        let style = doc
            .section("META")
            .and_then(|s| s.get_unquoted("style"))
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());

        let count = doc
            .section("PACENOTES")
            .and_then(|s| s.get_u32("count"))
            .ok_or_else(|| FormatError::InvalidData {
                context: "pacenote_overrides",
                detail: "missing [PACENOTES] count key".to_string(),
            })? as usize;

        if count > 100_000 {
            return Err(FormatError::InvalidData {
                context: "pacenote_overrides",
                detail: format!("implausible pacenote override count {count}"),
            });
        }

        let mut notes = Vec::with_capacity(count.min(4096));
        let mut control_notes = Vec::new();
        for i in 0..count {
            let sec_name = format!("P{i}");
            let Some(sec) = doc.section(&sec_name) else {
                continue;
            };
            let Some(raw_type) = sec.get_u32("type") else {
                continue;
            };
            let raw_flags = sec.get_u32("flag").unwrap_or(0);
            let Some(dist) = sec.get_f32("distance") else {
                continue;
            };
            if !dist.is_finite() {
                continue;
            }
            let trig = DlsTriggerEntry {
                field0: raw_type,
                field1: raw_flags,
                field2: dist.max(0.0).to_bits(),
            };
            if let Some(cn) = trig.as_control_note() {
                control_notes.push(cn);
                continue;
            }
            let id = trig.note_id();
            if matches!(id, 21 | 23 | 24) || is_non_callout_metadata_id(id) {
                continue;
            }
            notes.push(DlsCalloutNote {
                note_id: id,
                flags: flags::sanitize_callout_flags(trig.flags()),
                distance_m: dist.max(0.0),
            });
        }
        notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        control_notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));

        Ok(Self {
            stage_spec,
            style,
            notes,
            control_notes,
        })
    }

    /// Loads overrides from an explicit INI path on disk.
    pub fn load(path: &Path, fallback_stage_spec: &str) -> Result<Self> {
        let bytes = fs::read(path)?;
        let raw = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(&bytes);
        let text = match std::str::from_utf8(raw) {
            Ok(s) => s.to_string(),
            Err(_) => decode_latin1(raw),
        };
        Self::parse_ini_str(&text, fallback_stage_spec)
    }

    /// Loads saved overrides for `stage_spec` under `saves_dir/pacenotes/`, returning `Ok(None)` if
    /// no override file exists yet.
    pub fn load_for_stage(saves_dir: &Path, stage_spec: &str) -> Result<Option<Self>> {
        let path = Self::override_path(saves_dir, stage_spec);
        if !path.is_file() {
            return Ok(None);
        }
        Self::load(&path, stage_spec).map(Some)
    }

    /// Loads saved overrides for `stage_spec` under `saves_dir/pacenotes/` first, falling back to
    /// read-only `NGPCarMenu` `Plugins/NGPCarMenu/MyPacenotes/` INI files (`<stem>.ini`) when no
    /// native override exists.
    pub fn load_for_stage_with_fallback(
        saves_dir: &Path,
        game_root: Option<&Path>,
        stage_spec: &str,
    ) -> Result<Option<Self>> {
        if let Some(ov) = Self::load_for_stage(saves_dir, stage_spec)? {
            return Ok(Some(ov));
        }
        let Some(root) = game_root else {
            return Ok(None);
        };
        let Some(my_pn_dir) =
            crate::vfs::resolve_path_ci(root, "Plugins/NGPCarMenu/MyPacenotes")
                .filter(|p| p.is_dir())
        else {
            return Ok(None);
        };
        let norm = Self::normalize_stage_key(stage_spec);
        let stem = norm.rsplit('/').next().unwrap_or(&norm);
        let wants = [
            format!("{stem}.ini").to_ascii_lowercase(),
            format!("{stem}_pacenotes.ini").to_ascii_lowercase(),
        ];
        if let Ok(rd) = fs::read_dir(&my_pn_dir) {
            for ent in rd.flatten() {
                let fname = ent.file_name().to_string_lossy().to_ascii_lowercase();
                if wants.contains(&fname)
                    && ent.path().is_file()
                    && let Ok(ov) = Self::load(&ent.path(), stage_spec)
                {
                    return Ok(Some(ov));
                }
            }
        }
        Ok(None)
    }

    /// Atomically writes this override set to `path` via a sibling `.tmp` file + rename.
    pub fn save(&self, path: &Path, catalog: &PaceNoteCatalog) -> Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let body = self.to_btb_ini_string(catalog);
        crate::ini::write_atomic_bytes(path, body.as_bytes())?;
        Ok(())
    }

    /// Atomically saves overrides for `self.stage_spec` under `saves_dir/pacenotes/`.
    pub fn save_for_stage(&self, saves_dir: &Path, catalog: &PaceNoteCatalog) -> Result<PathBuf> {
        let path = Self::override_path(saves_dir, &self.stage_spec);
        self.save(&path, catalog)?;
        Ok(path)
    }

    /// Deletes the saved override file for `stage_spec` if present, returning `true` if removed.
    pub fn delete_for_stage(saves_dir: &Path, stage_spec: &str) -> Result<bool> {
        let path = Self::override_path(saves_dir, stage_spec);
        if path.is_file() {
            fs::remove_file(&path)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }
}

fn strip_ini_comment(raw: &str) -> &str {
    raw.split(';').next().unwrap_or(raw).trim()
}

/// Returns `true` for the 10 `PaceNote.dll` built-in system IDs in `0x0fea..=0x0fff` that
/// dispatch spoken audio via `playIdSound` (`PaceNote.dll!0x100368e4..0x10036bc8`, `0x10033703..0x10033875`).
#[must_use]
pub const fn is_spoken_system_note_id(id: u32) -> bool {
    matches!(id, 0x0fed | 0x0ff2..=0x0ff4 | 0x0ff8..=0x0ffd)
}

/// Returns `true` for non-callout `PaceNote.dll` metadata / dynamic-control IDs inside `0x0fea..=0x0fff`
/// (excluding the 10 spoken system IDs `{0x0fed, 0x0ff2..=0x0ff4, 0x0ff8..=0x0ffd}`).
#[must_use]
pub const fn is_non_callout_metadata_id(id: u32) -> bool {
    matches!(id, 0x0fea..=0x0fff) && !is_spoken_system_note_id(id)
}

fn legacy_standard_name_to_id(name: &str) -> Option<u32> {
    match name.trim().to_ascii_uppercase().as_str() {
        "HAIRPINLEFT" => Some(0),
        "90_LEFT" => Some(1),
        "KLEFT" => Some(2),
        "MEDIUMLEFT" => Some(3),
        "FASTLEFT" => Some(4),
        "EASYLEFT" => Some(5),
        "EASYRIGHT" => Some(6),
        "FASTRIGHT" => Some(7),
        "MEDIUMRIGHT" => Some(8),
        "KRIGHT" => Some(9),
        "90_RIGHT" => Some(10),
        "HAIRPINRIGHT" => Some(11),
        "TWISTY" => Some(12),
        "NARROWS" => Some(14),
        "WIDEOUT" => Some(15),
        "OVERCREST" => Some(16),
        "FORD" => Some(17),
        "CARE" => Some(18),
        "BUMP" => Some(19),
        "JUMP" => Some(20),
        "FINISH" => Some(22),
        "FLATRIGHT" => Some(25),
        "FLATLEFT" => Some(26),
        "BRIDGE" => Some(27),
        "GOSTRAIGHT" => Some(28),
        "KEEPRIGHT" => Some(29),
        "KEEPLEFT" => Some(30),
        "KEEPMIDDLE" => Some(31),
        "CAUTION" => Some(32),
        // `PaceNote.dll!0x100368e4..0x10036bc8` pre-registered spoken system IDs (`A1-O2-1`).
        "CAUTION_WATER" => Some(0x0fed),
        "ONTO" => Some(0x0ff2),
        "INTO" => Some(0x0ff3),
        "AND" => Some(0x0ff4),
        "TIGHTENS" => Some(0x0ff8),
        "TIGHTENSBAD" => Some(0x0ff9),
        "CUT" => Some(0x0ffa),
        "DONTCUT" => Some(0x0ffb),
        "LONG" => Some(0x0ffc),
        "MAYBE" => Some(0x0ffd),
        _ => None,
    }
}

fn category_from_rel_path(rel: &str) -> PaceNoteCategory {
    let lower = rel.to_ascii_lowercase();
    for seg in lower.split('/') {
        let cat = PaceNoteCategory::from_name(seg);
        if cat != PaceNoteCategory::Other {
            return cat;
        }
    }
    PaceNoteCategory::Other
}

fn load_pacenote_strings_for_lang(pn_root: &Path, lang: &str) -> HashMap<String, String> {
    let mut out = HashMap::new();
    let Some(lang_pkgs) = crate::vfs::resolve_path_ci(
        pn_root,
        &format!("language/{lang}/pacenotes/packages"),
    ) else {
        return out;
    };
    let Ok(entries) = fs::read_dir(&lang_pkgs) else {
        return out;
    };
    let mut dirs: Vec<PathBuf> = entries.flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect();
    dirs.sort();
    for dir in dirs {
        let Some(strings_ini) = crate::vfs::resolve_path_ci(&dir, "strings.ini") else {
            continue;
        };
        let Ok(bytes) = fs::read(&strings_ini) else {
            continue;
        };
        let doc = IniDoc::parse_utf8_or_latin1(&bytes);
        if let Some(sec) = doc.section("STRINGS") {
            for (k, v) in sec.iter() {
                let clean = strip_ini_comment(v).trim_matches('"').trim();
                if !clean.is_empty() {
                    out.insert(k.to_ascii_uppercase(), clean.to_uppercase());
                }
            }
        }
    }
    out
}

fn load_extended_range_buckets(pn_root: &Path) -> Vec<u32> {
    let mut buckets: Vec<u32> = Vec::new();
    let leaf_rels = [
        "config/ranges/packages/extended/Extended.ini",
        "config/ranges/packages/Extended.ini",
        "config/ranges/Extended.ini",
    ];
    for rel in leaf_rels {
        let Some(p) = crate::vfs::resolve_path_ci(pn_root, rel) else {
            continue;
        };
        let Ok(bytes) = fs::read(&p) else {
            continue;
        };
        let doc = IniDoc::parse_bytes(&bytes);
        for sec in doc.sections() {
            if let Some(rest) = sec
                .name
                .strip_prefix("RANGE::")
                .or_else(|| sec.name.strip_prefix("range::"))
                && let Ok(m) = strip_ini_comment(rest).parse::<u32>()
                && (10..=2000).contains(&m)
            {
                buckets.push(m);
            }
        }
        if !buckets.is_empty() {
            break;
        }
    }
    buckets.sort_unstable();
    buckets.dedup();
    buckets
}

fn derive_short_code(key: &str, label: &str, dir: NoteDirection) -> String {
    let u = key.to_ascii_uppercase();
    let d_char = match dir {
        NoteDirection::Left => "L",
        NoteDirection::Right => "R",
        _ => "",
    };
    if !d_char.is_empty() {
        if u.contains("HAIRPIN") {
            return format!("HP{d_char}");
        }
        if u.contains("SQUARE") {
            return format!("SQ{d_char}");
        }
        if u.contains("90") || u.contains("NINETY") {
            return format!("90{d_char}");
        }
        if u.contains("FLAT") {
            return format!("F{d_char}");
        }
        if u.contains("ONE") {
            return format!("{d_char}1");
        }
        if u.contains("TWO") {
            return format!("{d_char}2");
        }
        if u.contains("THREE") {
            return format!("{d_char}3");
        }
        if u.contains("FOUR") {
            return format!("{d_char}4");
        }
        if u.contains("FIVE") {
            return format!("{d_char}5");
        }
        if u.contains("SIX") {
            return format!("{d_char}6");
        }
        if u == "KLEFT" || u == "KRIGHT" {
            return format!("K{d_char}");
        }
        if u.contains("MEDIUM") {
            return format!("M{d_char}");
        }
        if u.contains("FAST") {
            return format!("FS{d_char}");
        }
        if u.contains("EASY") {
            return format!("E{d_char}");
        }
    }
    label
        .chars()
        .filter(|c| !c.is_whitespace())
        .take(4)
        .collect::<String>()
        .to_uppercase()
}

fn parse_package_ini(
    bytes: &[u8],
    category: PaceNoteCategory,
    override_style_labels: bool,
    strings: &HashMap<String, String>,
    defs: &mut HashMap<u32, PaceNoteDef>,
) {
    let doc = IniDoc::parse_bytes(bytes);
    for sec in doc.sections() {
        let sec_name = sec.name.as_str();
        let Some(rest) = sec_name
            .strip_prefix("PACENOTE::")
            .or_else(|| sec_name.strip_prefix("pacenote::"))
        else {
            continue;
        };
        let rest = strip_ini_comment(rest);
        let id = if let Some(id_raw) = sec.get_unquoted("id") {
            let Ok(parsed) = strip_ini_comment(id_raw).parse::<u32>() else {
                continue;
            };
            parsed
        } else if category != PaceNoteCategory::Other {
            // Legacy `"Rbr"` / `"Rbr-Enhanced"` package INIs (`packages/corners/Rbr.ini`, etc.)
            // omit `id=` and identify stock notes by legacy section name (`HAIRPINLEFT`, `90_LEFT`, ...).
            let Some(legacy_id) = legacy_standard_name_to_id(rest) else {
                continue;
            };
            legacy_id
        } else {
            continue;
        };
        if matches!(id, 13 | 21 | 23 | 24) || is_non_callout_metadata_id(id) {
            continue;
        }
        // `PaceNote.dll!0x1002dd4e..0x1002dedd` (`A1-O4-11`): `column = -1` hides a note from the
        // in-game editor palette grid without suppressing pacenote dictionary registration.
        let mut sound_files: Vec<String> = Vec::new();
        for si in 0..8 {
            let key_u = format!("Snd{si}");
            let key_l = format!("snd{si}");
            if let Some(raw_s) = sec.get_unquoted(&key_u).or_else(|| sec.get_unquoted(&key_l)) {
                let cleaned = strip_ini_comment(raw_s);
                if !cleaned.is_empty() {
                    let clip = cleaned.rsplit("::").next().unwrap_or(cleaned).trim();
                    if !clip.is_empty() {
                        sound_files.push(clip.to_string());
                    }
                }
            }
        }
        let snd = sound_files.first().cloned();
        // Per `PaceNote.dll!0x10033da0..0x10033fc1` & `doc/config/pacenotes.ini:91-114` (`D1-3`):
        // absent or empty `link=` means the note is skipped in distance calculation and emits no
        // short link before it (`PaceNoteLinkHint::Suppress`).
        let link_hint = sec.get_unquoted("link").map_or(PaceNoteLinkHint::Suppress, |raw_l| {
            let cleaned = strip_ini_comment(raw_l).to_ascii_uppercase();
            if cleaned.is_empty() || matches!(cleaned.as_str(), "NONE" | "OFF" | "FALSE" | "0") {
                PaceNoteLinkHint::Suppress
            } else if cleaned == "ONTO" {
                PaceNoteLinkHint::Onto
            } else if cleaned == "INTO" {
                PaceNoteLinkHint::Into
            } else {
                PaceNoteLinkHint::Default
            }
        });
        let std_fallback = sec
            .get_unquoted("standard")
            .map(strip_ini_comment)
            .and_then(legacy_standard_name_to_id);

        let key_upper = rest.to_ascii_uppercase();
        let pretty_label = strings
            .get(&key_upper)
            .cloned()
            .unwrap_or_else(|| rest.replace('_', " ").to_uppercase());

        // Update existing entries (always refreshing sound_file/category/fallback; refreshing
        // key/label/short_code when applying a non-Numeric style override) or insert new entries.
        if let Some(existing) = defs.get_mut(&id) {
            if !sound_files.is_empty() {
                existing.sound_file = snd;
                existing.sound_files = sound_files;
            }
            existing.link_hint = link_hint;
            if category != PaceNoteCategory::Other {
                existing.category = category;
            }
            if std_fallback.is_some() {
                existing.standard_fallback_id = std_fallback;
            }
            if override_style_labels && !existing.key.eq_ignore_ascii_case(rest) {
                existing.key = rest.to_string();
                existing.label = pretty_label;
                existing.short_code =
                    derive_short_code(rest, &existing.label, existing.direction);
            }
        } else {
            let dir = if key_upper.contains("LEFT") {
                NoteDirection::Left
            } else if key_upper.contains("RIGHT") {
                NoteDirection::Right
            } else {
                NoteDirection::None
            };
            let sev = if key_upper.contains("CAUTION")
                || key_upper.contains("CARE")
                || key_upper.contains("JUMP")
                || key_upper.contains("BUMP")
                || key_upper.contains("BLIND")
                || key_upper.contains("DANGER")
            {
                NoteSeverity::Hazard
            } else if key_upper.contains("HAIRPIN")
                || key_upper.contains("ONE")
                || key_upper.contains("TWO")
                || key_upper.contains("SQUARE")
            {
                NoteSeverity::HairpinOrTight
            } else if key_upper.contains("THREE")
                || key_upper.contains("FOUR")
                || key_upper.contains("MEDIUM")
            {
                NoteSeverity::Medium
            } else if key_upper.contains("FIVE")
                || key_upper.contains("SIX")
                || key_upper.contains("FLAT")
                || key_upper.contains("EASY")
                || key_upper.contains("FAST")
            {
                NoteSeverity::Fast
            } else {
                NoteSeverity::Info
            };
            let short_code = derive_short_code(rest, &pretty_label, dir);
            defs.insert(
                id,
                PaceNoteDef {
                    id,
                    key: rest.to_string(),
                    label: pretty_label,
                    short_code,
                    sound_file: snd,
                    sound_files,
                    link_hint,
                    severity: sev,
                    direction: dir,
                    category,
                    standard_fallback_id: std_fallback,
                },
            );
        }
    }
}

fn default_rbr_note_defs() -> HashMap<u32, PaceNoteDef> {
    use NoteDirection::{Left, None as NoDir, Right, Straight};
    use NoteSeverity::{Fast, HairpinOrTight, Hazard, Info, Medium};
    use PaceNoteCategory as Cat;

    type RawDef = (
        u32,
        &'static str,
        &'static str,
        &'static str,
        Option<&'static str>,
        NoteSeverity,
        NoteDirection,
        PaceNoteCategory,
        Option<u32>,
    );
    let raw: &[RawDef] = &[
        (0, "ONE_LEFT", "LEFT 1 (HAIRPIN)", "L1", Some("one_left.ogg"), HairpinOrTight, Left, Cat::Corners, None),
        (1, "NINETY_LEFT", "90 LEFT", "90L", Some("ninety_left.ogg"), HairpinOrTight, Left, Cat::Corners, None),
        (2, "THREE_LEFT", "LEFT 3", "L3", Some("three_left.ogg"), Medium, Left, Cat::Corners, None),
        (3, "FOUR_LEFT", "LEFT 4", "L4", Some("four_left.ogg"), Medium, Left, Cat::Corners, None),
        (4, "FIVE_LEFT", "LEFT 5", "L5", Some("five_left.ogg"), Fast, Left, Cat::Corners, None),
        (5, "SIX_LEFT", "LEFT 6", "L6", Some("six_left.ogg"), Fast, Left, Cat::Corners, None),
        (6, "SIX_RIGHT", "RIGHT 6", "R6", Some("six_right.ogg"), Fast, Right, Cat::Corners, None),
        (7, "FIVE_RIGHT", "RIGHT 5", "R5", Some("five_right.ogg"), Fast, Right, Cat::Corners, None),
        (8, "FOUR_RIGHT", "RIGHT 4", "R4", Some("four_right.ogg"), Medium, Right, Cat::Corners, None),
        (9, "THREE_RIGHT", "RIGHT 3", "R3", Some("three_right.ogg"), Medium, Right, Cat::Corners, None),
        (10, "NINETY_RIGHT", "90 RIGHT", "90R", Some("ninety_right.ogg"), HairpinOrTight, Right, Cat::Corners, None),
        (11, "ONE_RIGHT", "RIGHT 1 (HAIRPIN)", "R1", Some("one_right.ogg"), HairpinOrTight, Right, Cat::Corners, None),
        (12, "TWISTY", "TWISTY", "TWST", Some("twisty.ogg"), Medium, NoDir, Cat::Road, None),
        (14, "NARROWS", "NARROWS", "NARW", Some("narrows.ogg"), Hazard, Straight, Cat::Road, None),
        (15, "WIDEOUT", "OPENS WIDE", "WIDE", Some("wideout.ogg"), Info, Straight, Cat::Road, None),
        (16, "OVERCREST", "OVER CREST", "CRST", Some("overcrest.ogg"), Hazard, Straight, Cat::Road, None),
        (17, "FORD", "WATER SPLASH", "WATR", Some("ford.ogg"), Hazard, Straight, Cat::Obstacles, None),
        (18, "CARE", "CARE", "CARE", Some("care.ogg"), Hazard, NoDir, Cat::Cautions, None),
        (19, "BUMP", "BUMP", "BUMP", Some("bump.ogg"), Hazard, Straight, Cat::Obstacles, None),
        (20, "JUMP", "JUMP!", "JUMP", Some("jump.ogg"), Hazard, Straight, Cat::Obstacles, None),
        (22, "FINISH", "OVER FINISH", "FIN", Some("finish.ogg"), Info, Straight, Cat::Links, None),
        (25, "FLAT_RIGHT", "FLAT RIGHT", "FR", Some("flat_right.ogg"), Fast, Right, Cat::Corners, None),
        (26, "FLAT_LEFT", "FLAT LEFT", "FL", Some("flat_left.ogg"), Fast, Left, Cat::Corners, None),
        (27, "BRIDGE", "BRIDGE", "BRDG", Some("bridge.ogg"), Hazard, Straight, Cat::Obstacles, None),
        (28, "GOSTRAIGHT", "STRAIGHT", "STR", Some("gostraight.ogg"), Info, Straight, Cat::Road, None),
        (29, "KEEPRIGHT", "KEEP RIGHT", "KR", Some("keepright.ogg"), Info, Right, Cat::Line, None),
        (30, "KEEPLEFT", "KEEP LEFT", "KL", Some("keepleft.ogg"), Info, Left, Cat::Line, None),
        (31, "KEEPMIDDLE", "KEEP MIDDLE", "KM", Some("keepmiddle.ogg"), Info, Straight, Cat::Line, None),
        (32, "CAUTION", "CAUTION!", "CAUT", Some("caution.ogg"), Hazard, NoDir, Cat::Cautions, None),
        (102, "TWO_LEFT", "LEFT 2", "L2", Some("two_left.ogg"), HairpinOrTight, Left, Cat::Corners, Some(0)),
        (112, "TWO_RIGHT", "RIGHT 2", "R2", Some("two_right.ogg"), HairpinOrTight, Right, Cat::Corners, Some(11)),
        (303, "DOUBLE_CAUTION", "DOUBLE CAUTION!", "!!", Some("double_caution.ogg"), Hazard, NoDir, Cat::Cautions, None),
        (304, "TRIPLE_CAUTION", "TRIPLE CAUTION!", "!!!", Some("triple_caution.ogg"), Hazard, NoDir, Cat::Cautions, None),
        // `PaceNote.dll!0x100368e4..0x10036bc8` pre-registered spoken system IDs (`A1-O2-1`).
        (0x0fed, "CAUTION_WATER", "CAUTION WATER", "WATR!", Some("caution_water.ogg"), Hazard, Straight, Cat::Cautions, Some(17)),
        (0x0ff2, "ONTO", "ONTO", "ONTO", Some("onto.ogg"), Info, NoDir, Cat::Links, None),
        (0x0ff3, "INTO", "INTO", "INTO", Some("into.ogg"), Info, NoDir, Cat::Links, None),
        (0x0ff4, "AND", "AND", "AND", Some("and.ogg"), Info, NoDir, Cat::Links, None),
        (0x0ff8, "TIGHTENS", "TIGHTENS", "TGHT", Some("tightens.ogg"), Hazard, NoDir, Cat::Additional, None),
        (0x0ff9, "TIGHTENSBAD", "TIGHTENS BAD", "TBAD", Some("tightensbad.ogg"), Hazard, NoDir, Cat::Additional, None),
        (0x0ffa, "CUT", "CUT", "CUT", Some("cut.ogg"), Info, NoDir, Cat::Additional, None),
        (0x0ffb, "DONTCUT", "DON'T CUT", "DCUT", Some("dontcut.ogg"), Hazard, NoDir, Cat::Additional, None),
        (0x0ffc, "LONG", "LONG", "LONG", Some("long.ogg"), Info, NoDir, Cat::Additional, None),
        (0x0ffd, "MAYBE", "MAYBE", "MAYB", Some("maybe.ogg"), Info, NoDir, Cat::Additional, None),
    ];

    let mut map = HashMap::new();
    for &(id, key, label, short_code, snd, severity, direction, category, standard_fallback_id) in raw {
        map.insert(
            id,
            PaceNoteDef {
                id,
                key: key.to_string(),
                label: label.to_string(),
                short_code: short_code.to_string(),
                sound_file: snd.map(str::to_string),
                sound_files: snd.into_iter().map(str::to_string).collect(),
                link_hint: if id == 27 {
                    PaceNoteLinkHint::Onto
                } else if matches!(id, 15 | 22 | 29 | 30 | 31 | 0x0ff2..=0x0ff4 | 0x0ff8..=0x0ffd) {
                    PaceNoteLinkHint::Suppress
                } else {
                    PaceNoteLinkHint::Default
                },
                severity,
                direction,
                category,
                standard_fallback_id,
            },
        );
    }
    map
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovers_shipped_rsf_voice_packs_and_styles() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Plugins/PaceNote/sounds").is_dir() {
            return;
        }
        let packs = PaceNoteCatalog::discover_voice_packs(&root);
        assert!(
            packs.len() >= 3,
            "expected >=3 shipped RSF voice packs (steve/christophe/czech/german), got {packs:?}"
        );
        assert!(packs.iter().any(|p| p.id.contains("steve") && p.clip_count >= 400));
        assert!(packs.iter().any(|p| p.id.contains("christophe") && p.clip_count >= 400));

        let styles = PaceNoteCatalog::discover_styles(&root);
        assert!(styles.iter().any(|s| s.eq_ignore_ascii_case("Numeric")));
        assert!(styles.iter().any(|s| s.eq_ignore_ascii_case("Descriptive")));

        let fr_cat =
            PaceNoteCatalog::load_with_options(&root, Some("french/male/christophe"), Some("Descriptive"));
        assert_eq!(fr_cat.active_voice_pack, "french/male/christophe");
        assert_eq!(fr_cat.active_style, "Descriptive");
        assert!(fr_cat.voice_dir.as_ref().is_some_and(|d| d.ends_with("christophe")));
    }

    #[test]
    fn pacenote_flags_toggle_and_sanitize_invariants() {
        assert_eq!(flags::NO_LINK, 0x0100);
        assert_eq!(flags::STICKY, flags::NO_LINK);

        let dirty = flags::HAS_TAKE
            | flags::LONG
            | flags::RUNTIME_VISITED
            | flags::RUNTIME_HIGH
            | flags::EXTENDED_ID
            | (102u32 << flags::EXTENDED_ID_SHIFT);
        let clean = flags::sanitize_callout_flags(dirty);
        assert_eq!(clean, flags::HAS_TAKE | flags::LONG);

        // Toggle all 9 editable bits and check mutual exclusion for the 3 opposite pairs.
        let mut f = flags::HAS_TAKE;
        f = flags::toggle_modifier(f, flags::TIGHTENS);
        assert_eq!(f, flags::HAS_TAKE | flags::TIGHTENS);
        f = flags::toggle_modifier(f, flags::TIGHTENS_BAD);
        assert_eq!(f, flags::HAS_TAKE | flags::TIGHTENS_BAD);
        f = flags::toggle_modifier(f, flags::NARROWS);
        assert_eq!(f, flags::HAS_TAKE | flags::TIGHTENS_BAD | flags::NARROWS);
        f = flags::toggle_modifier(f, flags::WIDEOUT);
        assert_eq!(f, flags::HAS_TAKE | flags::TIGHTENS_BAD | flags::WIDEOUT);
        f = flags::toggle_modifier(f, flags::DONT_CUT);
        assert_eq!(
            f,
            flags::HAS_TAKE | flags::TIGHTENS_BAD | flags::WIDEOUT | flags::DONT_CUT
        );
        f = flags::toggle_modifier(f, flags::CUT);
        assert_eq!(
            f,
            flags::HAS_TAKE | flags::TIGHTENS_BAD | flags::WIDEOUT | flags::CUT
        );
        f = flags::toggle_modifier(f, flags::LONG);
        f = flags::toggle_modifier(f, flags::MAYBE);
        f = flags::toggle_modifier(f, flags::NO_LINK);
        assert_eq!(
            f & flags::EDITOR_MODIFIER_MASK,
            flags::TIGHTENS_BAD | flags::WIDEOUT | flags::CUT | flags::LONG | flags::MAYBE | flags::NO_LINK
        );
        // Untoggle NO_LINK & preserve HAS_TAKE.
        f = flags::toggle_modifier(f, flags::NO_LINK);
        assert_eq!(f & flags::NO_LINK, 0);
        assert_ne!(f & flags::HAS_TAKE, 0);
    }

    #[test]
    fn pacenote_catalog_all_13_categories_and_styles() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Plugins/PaceNote/config/pacenotes").is_dir() {
            return;
        }
        let num = PaceNoteCatalog::load_with_options(&root, None, Some("Numeric"));
        let cats = num.categories();
        for expected in PaceNoteCategory::ALL {
            assert!(
                cats.contains(&expected),
                "expected category {expected:?} in catalog, got {cats:?}"
            );
            assert!(
                !num.notes_in_category(expected).is_empty(),
                "category {expected:?} must have notes"
            );
        }
        assert_eq!(num.standard_fallback_id(102), Some(0));
        assert_eq!(num.standard_fallback_id(112), Some(11));
        assert!(num.all_notes().len() >= 150);

        // Descriptive style updates corner IDs (0 = HAIRPIN LEFT, 5 = EASY LEFT).
        let desc = PaceNoteCatalog::load_with_options(&root, None, Some("Descriptive"));
        let d0 = desc.get(0).expect("id 0");
        assert!(
            d0.label.contains("HAIRPIN") && d0.label.contains("LEFT"),
            "Descriptive id=0 should be HAIRPIN LEFT, got '{}'",
            d0.label
        );
        let d5 = desc.get(5).expect("id 5");
        assert!(
            d5.label.contains("EASY") && d5.label.contains("LEFT"),
            "Descriptive id=5 should be EASY LEFT, got '{}'",
            d5.label
        );

        // Numeric-Descending style reverses 1..6 (0 = 6 LEFT, 5 = 1 LEFT) even with inline `;` comments.
        let nd = PaceNoteCatalog::load_with_options(&root, None, Some("Numeric-Descending"));
        let nd0 = nd.get(0).expect("id 0");
        assert!(
            nd0.label.contains('6') || nd0.label.contains("SIX"),
            "Numeric-Descending id=0 should be 6 LEFT / SIX LEFT, got '{}'",
            nd0.label
        );
        let nd5 = nd.get(5).expect("id 5");
        assert!(
            nd5.label.contains('1') || nd5.label.contains("ONE"),
            "Numeric-Descending id=5 should be 1 LEFT / ONE LEFT, got '{}'",
            nd5.label
        );
    }

    #[test]
    fn stage_pacenote_overrides_ini_roundtrip_and_btb_compat() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let cat = PaceNoteCatalog::load_from_game_root(&root);
        let tmp = std::env::temp_dir().join(format!(
            "rbr_pn_override_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);

        // Collision safety & slash normalization.
        let p_a = StagePaceNoteOverrides::override_path(&tmp, "Maps/track-10_O");
        let p_b = StagePaceNoteOverrides::override_path(&tmp, r"Maps\track-10_O");
        let p_c = StagePaceNoteOverrides::override_path(&tmp, "RX_CONTENT/Tracks/Bareyo");
        assert_eq!(p_a, p_b);
        assert_ne!(p_a, p_c);

        let ov = StagePaceNoteOverrides {
            stage_spec: "Maps/track-10_O".to_string(),
            style: Some("Numeric".to_string()),
            notes: vec![
                DlsCalloutNote {
                    note_id: 102, // extended with standard=0 fallback
                    flags: flags::DONT_CUT | flags::NO_LINK | flags::LONG,
                    distance_m: 125.5,
                },
                DlsCalloutNote {
                    note_id: 303, // extended without standard fallback
                    flags: flags::MAYBE,
                    distance_m: 310.25,
                },
                DlsCalloutNote {
                    note_id: 8,
                    flags: flags::TIGHTENS_BAD | flags::NARROWS,
                    distance_m: 48.0,
                },
            ],
            control_notes: vec![DlsControlNote {
                note_id: 0x0ff5,
                flags: flags::STICKY,
                distance_m: 35.0,
                value: -1.25,
            }],
        };
        let saved_path = ov.save_for_stage(&tmp, &cat).expect("save overrides");
        assert!(saved_path.is_file());
        // Verify raw INI encodes id=102 with extended bit 0x4000 and standard fallback 0.
        let raw_ini = fs::read_to_string(&saved_path).unwrap();
        assert!(raw_ini.contains("[META]") && raw_ini.contains("[PACENOTES]"));
        let loaded = StagePaceNoteOverrides::load_for_stage(&tmp, "Maps/track-10_O")
            .expect("load overrides")
            .expect("override present");
        assert_eq!(loaded.style.as_deref(), Some("Numeric"));
        assert_eq!(loaded.notes.len(), 3);
        assert_eq!(loaded.control_notes.len(), 1);
        assert_eq!(loaded.control_notes[0].note_id, 0x0ff5);
        assert_eq!(loaded.control_notes[0].flags, flags::STICKY);
        assert!((loaded.control_notes[0].value - (-1.25)).abs() < 1e-3);
        // Sorted ascending by distance_m!
        assert_eq!(loaded.notes[0].note_id, 8);
        assert_eq!(loaded.notes[0].flags, flags::TIGHTENS_BAD | flags::NARROWS);
        assert_eq!(loaded.notes[1].note_id, 102);
        assert_eq!(
            loaded.notes[1].flags,
            flags::DONT_CUT | flags::NO_LINK | flags::LONG
        );
        assert!((loaded.notes[1].distance_m - 125.5).abs() < 1e-2);
        assert_eq!(loaded.notes[2].note_id, 303);
        assert_eq!(loaded.notes[2].flags, flags::MAYBE);

        // Comma-decimal European BTB format parses cleanly too.
        let euro_ini = "[PACENOTES]\ncount=1\n[P0]\ntype=4\ndistance=84,750\nflag=256\n";
        let euro = StagePaceNoteOverrides::parse_ini_str(euro_ini, "RX_CONTENT/Tracks/Test")
            .expect("parse euro decimal");
        assert_eq!(euro.notes.len(), 1);
        assert_eq!(euro.notes[0].note_id, 4);
        assert_eq!(euro.notes[0].flags, flags::NO_LINK);
        assert!((euro.notes[0].distance_m - 84.75).abs() < 1e-3);

        // Real shipped BTB Bareyo pacenotes.ini parses cleanly with 0x0fea..=0x0fff filtered.
        let bareyo_pn = root.join("RX_CONTENT/Tracks/Bareyo/pacenotes.ini");
        if bareyo_pn.is_file() {
            let bareyo = StagePaceNoteOverrides::load(&bareyo_pn, "RX_CONTENT/Tracks/Bareyo")
                .expect("load shipped Bareyo pacenotes.ini");
            assert!(bareyo.notes.len() >= 20);
            assert!(
                bareyo
                    .notes
                    .iter()
                    .all(|n| !is_non_callout_metadata_id(n.note_id)
                        && n.flags == flags::sanitize_callout_flags(n.flags))
            );
            assert!(
                bareyo.notes.iter().any(|n| n.note_id == 0x0ff3),
                "A1-O2-1: Bareyo pacenotes.ini spoken INTO (0x0ff3) triggers must be preserved"
            );
            // A1-O2-1 / TOS-1: load a real shipped style (`"Numeric"`) so `parse_package_ini` +
            // `legacy_standard_name_to_id` populate `link_hint` for all 10 spoken system IDs, and
            // verify INI round-trip + `BtbStage::load_metadata` + `DlsFile` retention.
            let cat = PaceNoteCatalog::load_with_options(&root, None, Some("Numeric"));
            let spoken_ids = [
                0x0fed, 0x0ff2, 0x0ff3, 0x0ff4, 0x0ff8, 0x0ff9, 0x0ffa, 0x0ffb, 0x0ffc, 0x0ffd,
            ];
            for id in spoken_ids {
                let def = cat.get(id).unwrap_or_else(|| {
                    panic!("A1-O2-1: spoken system ID 0x{id:04x} must be registered in PaceNoteCatalog")
                });
                assert!(!is_non_callout_metadata_id(id));
                if id == 0x0fed {
                    assert_eq!(
                        def.link_hint,
                        PaceNoteLinkHint::Into,
                        "TOS-1: CAUTION_WATER (0x0fed) must inherit link=INTO from cautions/Extended.ini"
                    );
                } else {
                    assert_eq!(
                        def.link_hint,
                        PaceNoteLinkHint::Suppress,
                        "TOS-1: link/modifier system ID 0x{id:04x} must use Suppress link_hint"
                    );
                }
            }
            for meta_id in [0x0fea, 0x0feb, 0x0fec, 0x0fee, 0x0fef, 0x0ff0, 0x0ff1, 0x0ff5, 0x0ff6, 0x0ff7, 0x0ffe, 0x0fff] {
                assert!(
                    is_non_callout_metadata_id(meta_id),
                    "A1-O2-1: metadata ID 0x{meta_id:04x} must remain excluded from callouts"
                );
            }
            // Round-trip all 10 spoken IDs + a metadata ID through `to_btb_ini_string` & `parse_ini_str`.
            let mut rt_notes: Vec<DlsCalloutNote> = spoken_ids
                .iter()
                .enumerate()
                .map(|(i, &id)| DlsCalloutNote {
                    note_id: id,
                    flags: 0,
                    distance_m: 100.0 + i as f32 * 10.0,
                })
                .collect();
            rt_notes.push(DlsCalloutNote {
                note_id: 0x0fec,
                flags: 0,
                distance_m: 250.0,
            });
            let rt_ov = StagePaceNoteOverrides {
                stage_spec: "Maps/track-32_M".to_string(),
                style: Some("Numeric".to_string()),
                notes: rt_notes.clone(),
                control_notes: Vec::new(),
            };
            let ov_rt = StagePaceNoteOverrides::parse_ini_str(
                &rt_ov.to_btb_ini_string(&cat),
                "Maps/track-32_M",
            )
            .expect("round-trip spoken system IDs");
            assert_eq!(
                ov_rt.notes.iter().map(|n| n.note_id).collect::<Vec<_>>(),
                spoken_ids,
                "TOS-1: INI round-trip must retain all 10 spoken system IDs and drop 0x0fec metadata"
            );
            // Verify `BtbStage::load_metadata` on shipped `Bareyo` retains `0x0ff3` (`INTO`).
            let bareyo_dir = root.join("RX_CONTENT/Tracks/Bareyo");
            if bareyo_dir.is_dir() {
                let btb_meta = crate::btb::BtbStage::load_metadata(&bareyo_dir).expect("Bareyo meta");
                assert!(
                    btb_meta.callout_notes.iter().any(|n| n.note_id == 0x0ff3),
                    "TOS-1: BtbStage::load_metadata must retain Bareyo 0x0ff3 INTO notes"
                );
            }
            // Verify `DlsFile::patch_pacenote_triggers`, `callout_notes`, and `callout_notes_for_runtime`
            // retain all 10 spoken IDs and exclude `0x0fec` metadata.
            let t32_dls_path = root.join("Maps/track-32_M.dls");
            if t32_dls_path.is_file() {
                let orig_bytes = fs::read(&t32_dls_path).unwrap();
                let patched_bytes = crate::dls::DlsFile::patch_pacenote_triggers(
                    &orig_bytes,
                    &rt_notes,
                    |_| None,
                )
                .expect("patch spoken system IDs into DLS");
                let patched = crate::dls::DlsFile::parse(&patched_bytes).unwrap();
                let callout_ids: Vec<u32> = patched.callout_notes().iter().map(|n| n.note_id).collect();
                let runtime_ids: Vec<u32> = patched
                    .callout_notes_for_runtime()
                    .iter()
                    .filter(|n| n.note_id != 13)
                    .map(|n| n.note_id)
                    .collect();
                for id in spoken_ids {
                    assert!(callout_ids.contains(&id), "TOS-1: DLS callout_notes missing 0x{id:04x}");
                    assert!(runtime_ids.contains(&id), "TOS-1: DLS callout_notes_for_runtime missing 0x{id:04x}");
                }
                assert!(!callout_ids.contains(&0x0fec), "TOS-1: DLS callout_notes must exclude 0x0fec");
            }
        }

        assert!(StagePaceNoteOverrides::delete_for_stage(&tmp, "Maps/track-10_O").unwrap());
        assert!(!StagePaceNoteOverrides::delete_for_stage(&tmp, "Maps/track-10_O").unwrap());
        assert!(
            StagePaceNoteOverrides::load_for_stage(&tmp, "Maps/track-10_O")
                .unwrap()
                .is_none()
        );
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn audit_m9_legacy_idless_rbr_style_loads_all_14_corners_and_skips_modifiers() {
        // Synthetic test: `id`-less legacy corner section loads via `legacy_standard_name_to_id`,
        // while `PaceNoteCategory::Other` (modifiers) without `id=` is still ignored.
        let ini = b"[PACENOTE::HAIRPINLEFT]\nSnd0 = hairpin_left\n[PACENOTE::90_RIGHT]\nSnd0 = ninety_right\n";
        let mut defs = HashMap::new();
        let strings = HashMap::new();
        parse_package_ini(ini, PaceNoteCategory::Corners, true, &strings, &mut defs);
        assert!(defs.contains_key(&0), "HAIRPINLEFT -> id 0");
        assert!(defs.contains_key(&10), "90_RIGHT -> id 10");

        let mut mod_defs = HashMap::new();
        parse_package_ini(ini, PaceNoteCategory::Other, true, &strings, &mut mod_defs);
        assert!(mod_defs.is_empty(), "Other/modifier category without id= must remain skipped");

        // Audit L6: Non-finite callout distances must return None instead of Some(40).
        assert_eq!(quantize_callout_distance(f32::NAN), None);
        assert_eq!(quantize_callout_distance(f32::INFINITY), None);
        assert_eq!(quantize_callout_distance(f32::NEG_INFINITY), None);

        // Real shipped RSF `"Rbr"` and `"Rbr-Enhanced"` styles when `out/rbr_game` is present.
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("Plugins/PaceNote/config/pacenotes/packages/corners/Rbr.ini").is_file() {
            for style in ["Rbr", "Rbr-Enhanced"] {
                let cat = PaceNoteCatalog::load_with_options(&root, None, Some(style));
                for id in [0u32, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 25, 26] {
                    let def = cat.defs.get(&id).unwrap_or_else(|| {
                        panic!("style {style} missing legacy corner id {id}")
                    });
                    assert!(
                        !def.label.eq_ignore_ascii_case("SIX LEFT")
                            && !def.label.eq_ignore_ascii_case("SIX RIGHT"),
                        "style {style} id {id} should use Rbr descriptive label, got {}",
                        def.label
                    );
                }
            }
        }
    }

    #[test]
    fn pacenote_link_hints_multi_sound_and_my_pacenotes_fallback() {
        // 1. Multi-sound Snd0/Snd1 + `link=INTO` / `link=NONE` parsed from package INI.
        let ini = b"[PACENOTE::CUSTOM_JUMP]\nid=150\nSnd0=jump_a\nSnd1=jump_b\nlink=INTO\n\
                    [PACENOTE::CUSTOM_QUIET]\nid=151\nSnd0=quiet_a\nlink=NONE\n";
        let mut defs = HashMap::new();
        let strings = HashMap::new();
        parse_package_ini(ini, PaceNoteCategory::Other, false, &strings, &mut defs);
        let d_jump = defs.get(&150).expect("custom jump");
        assert_eq!(d_jump.sound_files, vec!["jump_a", "jump_b"]);
        assert_eq!(d_jump.link_hint, PaceNoteLinkHint::Into);
        let d_quiet = defs.get(&151).expect("custom quiet");
        assert_eq!(d_quiet.link_hint, PaceNoteLinkHint::Suppress);

        // 2. `load_for_stage_with_fallback` reads `Plugins/NGPCarMenu/MyPacenotes/<stem>.ini`
        //    when no native override exists, and prefers native saves when both exist.
        let tmp = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test_my_pacenotes_fallback");
        // D1-2: Multi-take note selects ONE take via HAS_TAKE ((flags >> 16) & 7), never all takes.
        let tmp_snd = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test_pacenote_d1_single_take");
        let _ = std::fs::remove_dir_all(&tmp_snd);
        std::fs::create_dir_all(&tmp_snd).unwrap();
        std::fs::write(tmp_snd.join("jump_a.ogg"), b"a").unwrap();
        std::fs::write(tmp_snd.join("jump_b.ogg"), b"b").unwrap();
        let mut take_cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        take_cat.voice_dir = Some(tmp_snd.clone());
        take_cat.defs.insert(150, d_jump.clone());
        let clips_default = take_cat.resolve_note_clips_for_flags(150, 0);
        assert_eq!(clips_default.len(), 1);
        assert!(clips_default[0].ends_with("jump_a.ogg"));
        let clips_take1 =
            take_cat.resolve_note_clips_for_flags(150, flags::HAS_TAKE | (1u32 << 16));
        assert_eq!(clips_take1.len(), 1);
        assert!(clips_take1[0].ends_with("jump_b.ogg"));
        let _ = std::fs::remove_dir_all(&tmp_snd);

        // D1-3: Omitted `link=` parses as `Suppress` (not `Default`), and D1-4 `Extended.ini` 80 m bucket resolves.
        let ini_omitted = b"[PACENOTE::BLIND_TEST]\nid=302\nSnd0=blind\n";
        let mut om_defs = HashMap::new();
        parse_package_ini(ini_omitted, PaceNoteCategory::Cautions, false, &strings, &mut om_defs);
        assert_eq!(om_defs[&302].link_hint, PaceNoteLinkHint::Suppress);

        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("Plugins/PaceNote/sounds/english/male/steve/80.ogg").is_file() {
            let steve =
                PaceNoteCatalog::load_with_options(&root, Some("english/male/steve"), Some("Numeric"));
            assert_eq!(steve.quantize_distance_m(80.0), Some(80));
            assert_eq!(steve.quantize_distance_m(40.0), Some(40));
            assert_eq!(steve.quantize_distance_m(120.0), Some(120));
            assert_eq!(steve.defs[&302].link_hint, PaceNoteLinkHint::Suppress);
            assert_eq!(steve.defs[&27].link_hint, PaceNoteLinkHint::Onto);
        }

        let _ = std::fs::remove_dir_all(&tmp);
        let saves = tmp.join("saves");
        let game = tmp.join("game");
        let my_dir = game.join("Plugins/NGPCarMenu/MyPacenotes");
        std::fs::create_dir_all(&my_dir).unwrap();
        std::fs::write(
            my_dir.join("track-41_o.ini"),
            "[PACENOTES]\ncount=1\n[P0]\ntype=4\ndistance=125.0\nflag=0\n",
        )
        .unwrap();

        let from_plugin = StagePaceNoteOverrides::load_for_stage_with_fallback(
            &saves,
            Some(&game),
            "Maps/track-41_O",
        )
        .expect("fallback load")
        .expect("must find MyPacenotes fallback");
        assert_eq!(from_plugin.notes.len(), 1);
        assert_eq!(from_plugin.notes[0].note_id, 4);

        let cat = PaceNoteCatalog::load_from_game_root(&game);
        let native = StagePaceNoteOverrides {
            stage_spec: "Maps/track-41_O".to_string(),
            style: Some("Numeric".to_string()),
            notes: vec![DlsCalloutNote {
                note_id: 2,
                flags: 0,
                distance_m: 80.0,
            }],
            control_notes: Vec::new(),
        };
        native
            .save(&StagePaceNoteOverrides::override_path(&saves, "Maps/track-41_O"), &cat)
            .unwrap();
        let preferred = StagePaceNoteOverrides::load_for_stage_with_fallback(
            &saves,
            Some(&game),
            "Maps/track-41_O",
        )
        .expect("native load")
        .expect("must find native override");
        assert_eq!(preferred.notes[0].note_id, 2);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn pacenote_ini_defaults_match_retail_dll_and_parse_overrides() {
        // Retail `PaceNote.dll`: 0x1001dcb0 (17 replaySpeeds), 0x10082b04 (showReplayHUD=0),
        // 0x10032f73 (muteReplayPacenotes=1), 0x100738e2 (noWrongWay=0).
        let def = PaceNoteIniSettings::default();
        assert_eq!(def.replay_speeds.len(), 17);
        assert!((def.replay_speeds[0] - 0.005).abs() < 1e-6);
        assert!((def.replay_speeds[16] - 10.0).abs() < 1e-6);
        assert!(!def.show_replay_hud);
        assert!(def.mute_replay_pacenotes);
        assert!(!def.no_wrong_way);

        let tmp = std::env::temp_dir().join(format!(
            "rbr_pn_ini_defaults_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let pn_dir = tmp.join("Plugins/PaceNote");
        std::fs::create_dir_all(&pn_dir).unwrap();
        std::fs::write(
            pn_dir.join("PaceNote.ini"),
            "[SETTINGS]\nreplaySpeeds=0.05 0.5 1.0 25.0\nshowReplayHUD=1\nmuteReplayPacenotes=0\nnoWrongWay=1\n",
        )
        .unwrap();
        let cat = PaceNoteCatalog::load_from_game_root(&tmp);
        assert_eq!(cat.ini_settings.replay_speeds, vec![0.05, 0.5, 1.0, 25.0]);
        assert!(cat.ini_settings.show_replay_hud);
        assert!(!cat.ini_settings.mute_replay_pacenotes);
        assert!(cat.ini_settings.no_wrong_way);
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn pre_playtest_fmt1_utf8_pacenote_strings_and_overrides_avoid_double_latin1_mojibake() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_fmt1_utf8_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let pkg = tmp.join("language/czech/pacenotes/packages/corners");
        std::fs::create_dir_all(&pkg).unwrap();
        std::fs::write(pkg.join("strings.ini"), "[STRINGS]\nSQUARE_LEFT=\"90°levá\"\n").unwrap();
        let strings = load_pacenote_strings_for_lang(&tmp, "czech");
        assert_eq!(
            strings.get("SQUARE_LEFT").map(String::as_str),
            Some("90°LEVÁ"),
            "UTF-8 strings.ini must not be double-decoded as Latin-1"
        );

        let ov = StagePaceNoteOverrides::parse_ini_str(
            "[META]\nstage_spec=Maps/Český_Stage\nstyle=Český\n[PACENOTES]\ncount=0\n",
            "fallback",
        )
        .expect("parse UTF-8 override");
        assert_eq!(ov.stage_spec, "Maps/Český_Stage");
        assert_eq!(ov.style.as_deref(), Some("Český"));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_r1_a1_pacenote_floor_quantization_custom_sub30_and_plus_minus_flags() {
        // A1-O1-8: PaceNote.dll!0x10042070 floors before midpoint lookup:
        // 12.7 -> floor=12 -> (12-10)/(15-10) = 0.4 < 0.5 -> 10 (not 15);
        // 22.7 -> floor=22 -> (22-15)/(30-15) = 0.467 < 0.5 -> 15 (not 30);
        // 23.0 -> floor=23 -> (23-15)/(30-15) = 0.533 >= 0.5 -> 30.
        assert_eq!(snap_retail_distance(12.7), Some(10));
        assert_eq!(snap_retail_distance(13.0), Some(15));
        assert_eq!(snap_retail_distance(22.7), Some(15));
        assert_eq!(snap_retail_distance(23.0), Some(30));
        assert_eq!(quantize_callout_distance(22.7), None);
        assert_eq!(quantize_callout_distance(23.0), Some(30));

        // Custom < 30 m range bucket (e.g. 20 m) must NOT be bypassed by a `< 22.5` short-circuit.
        let mut cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent_rbr_root_test"));
        cat.range_buckets = vec![10, 20, 30, 50];
        assert_eq!(cat.quantize_distance_m(18.0), Some(20));

        // A1-O1-9: PLUS (0x0800) / MINUS (0x1000) resolve plus.ogg / minus.ogg.
        assert_eq!(flags::PLUS, 0x0800);
        assert_eq!(flags::MINUS, 0x1000);
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("Audio/Speech/PaceNote/plus.ogg").exists() {
            let real_cat = PaceNoteCatalog::load_from_game_root(&root);
            let plus_clips = real_cat.sound_clips_for_retail(0, flags::PLUS, false, None, None);
            assert!(
                plus_clips.iter().any(|p| p.file_name().is_some_and(|n| n.eq_ignore_ascii_case("plus.ogg"))),
                "flags::PLUS must append plus.ogg"
            );
            let minus_clips = real_cat.sound_clips_for_retail(0, flags::MINUS, false, None, None);
            assert!(
                minus_clips.iter().any(|p| p.file_name().is_some_and(|n| n.eq_ignore_ascii_case("minus.ogg"))),
                "flags::MINUS must append minus.ogg"
            );
        }
    }

    #[test]
    fn outer_r4_a1_o4_11_column_minus_one_and_unclamped_replay_speeds() {
        let mut defs: HashMap<u32, PaceNoteDef> = HashMap::new();
        let strings: HashMap<String, String> = HashMap::new();
        parse_package_ini(
            b"[PACENOTE::CUSTOM]\nid = 77\ncolumn = -1\nSnd0 = custom.ogg\n",
            PaceNoteCategory::Other,
            false,
            &strings,
            &mut defs,
        );
        assert!(
            defs.contains_key(&77),
            "A1-O4-11: column = -1 hides from editor grid but must register in dictionary"
        );
        let tmp = std::env::temp_dir().join("rbr_outer_r4_pacenote_speeds");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("Plugins/Pacenote")).unwrap();
        std::fs::write(
            tmp.join("Plugins/Pacenote/PaceNote.ini"),
            "[SETTINGS]\nreplaySpeeds = 0.5, 1.0, 200.0\n",
        )
        .unwrap();
        let cat = PaceNoteCatalog::load_from_game_root(&tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert_eq!(cat.ini_settings.replay_speeds, vec![0.5, 1.0, 200.0]);
    }
}
