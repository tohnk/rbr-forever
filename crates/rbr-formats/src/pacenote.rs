//! Co-driver pacenote catalog parser (`Plugins/PaceNote/` configs & `.ogg` sound packs).
//!
//! Reads `Plugins/PaceNote/PaceNote.ini` to locate the active voice pack (e.g. `english/male/steve`,
//! 459 `.ogg` clips), parses `config/pacenotes/packages/{corners/Numeric.ini, */Extended.ini}`,
//! and maps RBR `.dls` `(note_id, flags)` pairs to display labels, corner direction/severity,
//! and ordered `.ogg` voice clip paths (including distance callouts & modifiers).

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::ini::IniDoc;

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

/// Metadata for a single pacenote ID.
#[derive(Debug, Clone)]
pub struct PaceNoteDef {
    pub id: u32,
    pub key: String,
    pub label: String,
    pub short_code: String,
    pub sound_file: Option<String>,
    pub severity: NoteSeverity,
    pub direction: NoteDirection,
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
    pub const STICKY: u32 = 0x0100;
    pub const LONG: u32 = 0x0400;
    pub const MAYBE: u32 = 0x2000;
    pub const EXTENDED_ID: u32 = 0x4000;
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
    defs: HashMap<u32, PaceNoteDef>,
}

impl PaceNoteCatalog {
    /// Discovers all installed `.ogg` co-driver voice packs under `Plugins/PaceNote/sounds/`.
    #[must_use]
    pub fn discover_voice_packs(game_root: &Path) -> Vec<VoicePackInfo> {
        let sounds_root = game_root.join("Plugins/PaceNote/sounds");
        let mut packs = Vec::new();
        if !sounds_root.is_dir() {
            return packs;
        }
        fn walk(root: &Path, cur: &Path, out: &mut Vec<VoicePackInfo>) {
            let Ok(entries) = fs::read_dir(cur) else {
                return;
            };
            let mut ogg_count = 0usize;
            let mut subdirs = Vec::new();
            for entry in entries.flatten() {
                let p = entry.path();
                if p.is_dir() {
                    subdirs.push(p);
                } else if p
                    .extension()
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
                walk(root, &sd, out);
            }
        }
        walk(&sounds_root, &sounds_root, &mut packs);
        packs.sort_by(|a, b| b.clip_count.cmp(&a.clip_count).then_with(|| a.id.cmp(&b.id)));
        packs
    }

    /// Discovers available pacenote naming styles (`Numeric`, `Descriptive`, `Rbr-Enhanced`, etc.)
    /// under `Plugins/PaceNote/config/pacenotes/`.
    #[must_use]
    pub fn discover_styles(game_root: &Path) -> Vec<String> {
        let dir = game_root.join("Plugins/PaceNote/config/pacenotes");
        let mut styles = Vec::new();
        if let Ok(entries) = fs::read_dir(&dir) {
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
        let pn_root = game_root.join("Plugins").join("PaceNote");

        // Resolve voice pack directory from explicit override or `Plugins/PaceNote/PaceNote.ini`.
        let mut voice_rel = "english/male/steve".to_string();
        if let Ok(bytes) = fs::read(pn_root.join("PaceNote.ini")) {
            let ini = IniDoc::parse_bytes(&bytes);
            if let Some(sec) = ini.section("SETTINGS")
                && let Some(snd) = sec.get_unquoted("sounds")
            {
                voice_rel = snd.replace('\\', "/");
            }
        }
        if let Some(ov) = voice_pack_override
            && !ov.trim().is_empty()
        {
            voice_rel = ov.trim().replace('\\', "/");
        }
        let voice_dir = {
            let p = pn_root.join("sounds").join(&voice_rel);
            if p.is_dir() {
                Some(p)
            } else {
                let fallback = pn_root.join("sounds/english/male/steve");
                if fallback.is_dir() {
                    voice_rel = "english/male/steve".to_string();
                    Some(fallback)
                } else {
                    None
                }
            }
        };

        let active_style = style_override
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("Numeric")
            .to_string();

        // Overlay ID -> sound mappings from chosen style + Extended package INIs.
        let pkg_dir = pn_root.join("config/pacenotes/packages");
        let corner_ini = format!("corners/{active_style}.ini");
        let ini_order = [
            "corners/Numeric.ini",
            corner_ini.as_str(),
            "cautions/Extended.ini",
            "obstacles/Extended.ini",
            "line/Extended.ini",
            "additional/Extended.ini",
            "links/Extended.ini",
            "road/Extended.ini",
            "surface/Extended.ini",
            "condition/Extended.ini",
            "construction/Extended.ini",
            "driving/Extended.ini",
        ];
        for rel in ini_order {
            let p = pkg_dir.join(rel);
            if let Ok(bytes) = fs::read(&p) {
                parse_package_ini(&bytes, &mut defs);
            }
        }

        // Also apply top-level style wrapper INI (`config/pacenotes/<style>.ini`) if present.
        let top_style_ini = pn_root
            .join("config/pacenotes")
            .join(format!("{active_style}.ini"));
        if let Ok(bytes) = fs::read(&top_style_ini) {
            let doc = IniDoc::parse_bytes(&bytes);
            for sec in doc.sections() {
                for (k, v) in sec.iter() {
                    if k.to_ascii_lowercase().starts_with("file") {
                        let rel = v.trim_matches('"').replace('\\', "/");
                        let sub = pn_root.join("config/pacenotes").join(&rel);
                        if let Ok(sub_bytes) = fs::read(&sub) {
                            parse_package_ini(&sub_bytes, &mut defs);
                        }
                    }
                }
            }
        }

        Self {
            voice_dir,
            active_voice_pack: voice_rel,
            active_style,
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

    /// Resolves a voice clip filename (e.g. `"four_left.ogg"` or `"100.ogg"`) inside `voice_dir`.
    #[must_use]
    pub fn resolve_sound(&self, filename: &str) -> Option<PathBuf> {
        let dir = self.voice_dir.as_ref()?;
        let direct = dir.join(filename);
        if direct.is_file() {
            return Some(direct);
        }
        // Case-insensitive lookup fallback for Linux/macOS case-sensitive filesystems.
        let want = filename.to_ascii_lowercase();
        let entries = fs::read_dir(dir).ok()?;
        for entry in entries.flatten() {
            if entry.file_name().to_string_lossy().to_ascii_lowercase() == want {
                return Some(entry.path());
            }
        }
        None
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

    /// Resolves the ordered list of `.ogg` voice clips for a pacenote `(id, flags, optional_next_dist)`.
    #[must_use]
    pub fn sound_clips_for(&self, id: u32, note_flags: u32, distance_after_m: Option<f32>) -> Vec<PathBuf> {
        let mut clips = Vec::new();
        if let Some(def) = self.defs.get(&id)
            && let Some(snd) = &def.sound_file
            && let Some(p) = self.resolve_sound(snd)
        {
            clips.push(p);
        }
        if (note_flags & flags::LONG) != 0
            && let Some(p) = self.resolve_sound("long.ogg")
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
        if let Some(dist) = distance_after_m
            && (note_flags & flags::STICKY) == 0
        {
            if dist < 15.0 {
                let link_clip = if id == 27 { "onto.ogg" } else { "into.ogg" };
                if let Some(p) = self.resolve_sound(link_clip) {
                    clips.push(p);
                }
            } else if dist < 35.0 {
                if let Some(p) = self.resolve_sound("and.ogg") {
                    clips.push(p);
                }
            } else if let Some(bucket) = quantize_callout_distance(dist)
                && let Some(p) = self.resolve_sound(&format!("{bucket}.ogg"))
            {
                clips.push(p);
            }
        }
        clips
    }
}

/// Quantizes a straight distance in meters to the nearest standard rally voice clip (`30..500`).
#[must_use]
pub fn quantize_callout_distance(meters: f32) -> Option<u32> {
    if meters < 35.0 {
        return None;
    }
    let buckets: &[u32] = &[40, 50, 60, 70, 80, 100, 120, 150, 200, 250, 300, 400, 500];
    let mut best = buckets[0];
    let mut best_diff = (meters - best as f32).abs();
    for &b in &buckets[1..] {
        let d = (meters - b as f32).abs();
        if d < best_diff {
            best_diff = d;
            best = b;
        }
    }
    Some(best)
}

fn parse_package_ini(bytes: &[u8], defs: &mut HashMap<u32, PaceNoteDef>) {
    let doc = IniDoc::parse_bytes(bytes);
    for sec in doc.sections() {
        let sec_name = sec.name.as_str();
        let Some(rest) = sec_name
            .strip_prefix("PACENOTE::")
            .or_else(|| sec_name.strip_prefix("pacenote::"))
        else {
            continue;
        };
        let Some(id_str) = sec.get_unquoted("id") else {
            continue;
        };
        let Ok(id) = id_str.trim().parse::<u32>() else {
            continue;
        };
        let snd = sec
            .get_unquoted("Snd0")
            .or_else(|| sec.get_unquoted("snd0"))
            .map(|s| s.rsplit("::").next().unwrap_or(s).trim().to_string());

        // Update sound file on pre-seeded core entries, or insert extended entries.
        if let Some(existing) = defs.get_mut(&id) {
            if snd.is_some() {
                existing.sound_file = snd;
            }
        } else {
            let label = rest.replace('_', " ");
            let upper = rest.to_ascii_uppercase();
            let dir = if upper.contains("LEFT") {
                NoteDirection::Left
            } else if upper.contains("RIGHT") {
                NoteDirection::Right
            } else {
                NoteDirection::None
            };
            let sev = if upper.contains("CAUTION")
                || upper.contains("CARE")
                || upper.contains("JUMP")
                || upper.contains("BUMP")
                || upper.contains("BLIND")
            {
                NoteSeverity::Hazard
            } else if upper.contains("HAIRPIN") || upper.contains("ONE") || upper.contains("TWO") {
                NoteSeverity::HairpinOrTight
            } else if upper.contains("THREE") || upper.contains("FOUR") || upper.contains("MEDIUM") {
                NoteSeverity::Medium
            } else if upper.contains("FIVE") || upper.contains("SIX") || upper.contains("FLAT") {
                NoteSeverity::Fast
            } else {
                NoteSeverity::Info
            };
            let short_code = label.chars().take(4).collect::<String>();
            defs.insert(
                id,
                PaceNoteDef {
                    id,
                    key: rest.to_string(),
                    label,
                    short_code,
                    sound_file: snd,
                    severity: sev,
                    direction: dir,
                },
            );
        }
    }
}

fn default_rbr_note_defs() -> HashMap<u32, PaceNoteDef> {
    use NoteDirection::{Left, None as NoDir, Right, Straight};
    use NoteSeverity::{Fast, HairpinOrTight, Hazard, Info, Medium};

    type RawDef = (u32, &'static str, &'static str, &'static str, Option<&'static str>, NoteSeverity, NoteDirection);
    let raw: &[RawDef] = &[
        (0, "ONE_LEFT", "LEFT 1 (HAIRPIN)", "L1", Some("one_left.ogg"), HairpinOrTight, Left),
        (1, "NINETY_LEFT", "90 LEFT", "90L", Some("ninety_left.ogg"), HairpinOrTight, Left),
        (2, "THREE_LEFT", "LEFT 3", "L3", Some("three_left.ogg"), Medium, Left),
        (3, "FOUR_LEFT", "LEFT 4", "L4", Some("four_left.ogg"), Medium, Left),
        (4, "FIVE_LEFT", "LEFT 5", "L5", Some("five_left.ogg"), Fast, Left),
        (5, "SIX_LEFT", "LEFT 6", "L6", Some("six_left.ogg"), Fast, Left),
        (6, "SIX_RIGHT", "RIGHT 6", "R6", Some("six_right.ogg"), Fast, Right),
        (7, "FIVE_RIGHT", "RIGHT 5", "R5", Some("five_right.ogg"), Fast, Right),
        (8, "FOUR_RIGHT", "RIGHT 4", "R4", Some("four_right.ogg"), Medium, Right),
        (9, "THREE_RIGHT", "RIGHT 3", "R3", Some("three_right.ogg"), Medium, Right),
        (10, "NINETY_RIGHT", "90 RIGHT", "90R", Some("ninety_right.ogg"), HairpinOrTight, Right),
        (11, "ONE_RIGHT", "RIGHT 1 (HAIRPIN)", "R1", Some("one_right.ogg"), HairpinOrTight, Right),
        (12, "TWISTY", "TWISTY", "TWST", Some("twisty.ogg"), Medium, NoDir),
        (14, "NARROWS", "NARROWS", "NARW", Some("narrows.ogg"), Hazard, Straight),
        (15, "WIDEOUT", "OPENS WIDE", "WIDE", Some("wideout.ogg"), Info, Straight),
        (16, "OVERCREST", "OVER CREST", "CRST", Some("overcrest.ogg"), Hazard, Straight),
        (17, "FORD", "WATER SPLASH", "WATR", Some("ford.ogg"), Hazard, Straight),
        (18, "CARE", "CARE", "CARE", Some("care.ogg"), Hazard, NoDir),
        (19, "BUMP", "BUMP", "BUMP", Some("bump.ogg"), Hazard, Straight),
        (20, "JUMP", "JUMP!", "JUMP", Some("jump.ogg"), Hazard, Straight),
        (22, "FINISH", "OVER FINISH", "FIN", Some("finish.ogg"), Info, Straight),
        (25, "FLAT_RIGHT", "FLAT RIGHT", "FR", Some("flat_right.ogg"), Fast, Right),
        (26, "FLAT_LEFT", "FLAT LEFT", "FL", Some("flat_left.ogg"), Fast, Left),
        (27, "BRIDGE", "BRIDGE", "BRDG", Some("bridge.ogg"), Hazard, Straight),
        (28, "GOSTRAIGHT", "STRAIGHT", "STR", Some("gostraight.ogg"), Info, Straight),
        (29, "KEEPRIGHT", "KEEP RIGHT", "KR", Some("keepright.ogg"), Info, Right),
        (30, "KEEPLEFT", "KEEP LEFT", "KL", Some("keepleft.ogg"), Info, Left),
        (31, "KEEPMIDDLE", "KEEP MIDDLE", "KM", Some("keepmiddle.ogg"), Info, Straight),
        (32, "CAUTION", "CAUTION!", "CAUT", Some("caution.ogg"), Hazard, NoDir),
        (102, "TWO_LEFT", "LEFT 2", "L2", Some("two_left.ogg"), HairpinOrTight, Left),
        (112, "TWO_RIGHT", "RIGHT 2", "R2", Some("two_right.ogg"), HairpinOrTight, Right),
        (303, "DOUBLE_CAUTION", "DOUBLE CAUTION!", "!!", Some("double_caution.ogg"), Hazard, NoDir),
        (304, "TRIPLE_CAUTION", "TRIPLE CAUTION!", "!!!", Some("triple_caution.ogg"), Hazard, NoDir),
    ];

    let mut map = HashMap::new();
    for &(id, key, label, short_code, snd, severity, direction) in raw {
        map.insert(
            id,
            PaceNoteDef {
                id,
                key: key.to_string(),
                label: label.to_string(),
                short_code: short_code.to_string(),
                sound_file: snd.map(str::to_string),
                severity,
                direction,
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
}
