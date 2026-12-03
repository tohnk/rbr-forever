//! Career driver profiles (`SavedGames/pf*.rbr` & native `.pro` profiles) and persisted
//! user control keybindings (`RBR!0x004533f0`, `0x0049e230`, `0x0055d220`, `0x0059a950`).

use std::fs;
use std::path::{Path, PathBuf};

use crate::ini::IniDoc;

/// Number of Rally School exercises in RBR (`0x11 = 17`; `RBR!0x0059a950` lines 528-534).
pub const RALLY_SCHOOL_LESSON_COUNT: usize = 17;
/// Number of stage/car unlock flags in RBR's profile unlock table (`0x19 * 4 = 100`; `RBR!0x0059a950`).
pub const PROFILE_UNLOCK_SLOT_COUNT: usize = 100;

/// Persistent driver career profile supporting both shipped `SavedGames/pf*.rbr` discovery
/// (`RBR!0x004533f0`, `0x0049e230`) and native `.pro` profile persistence.
#[derive(Debug, Clone, PartialEq)]
pub struct DriverProfile {
    pub name: String,
    /// `true` when profile name matches RBR's famous `"mulligatawny"` all-unlock code
    /// (`RBR!0x0059a950`: sets all 100 unlock bytes to `1` and all 17 school medals to `4`).
    pub mulligatawny_unlocked: bool,
    /// Active RSF `Plugins/PaceNote/sounds/<voice_pack>` relative path (e.g. `"english/male/steve"`).
    pub voice_pack: String,
    /// Active RSF `Plugins/PaceNote/config/pacenotes/<style>.ini` style name (e.g. `"Numeric"`).
    pub pacenote_style: String,
    /// Co-driver callout lead time in seconds (`RBR!0x004783b0` `DAT_01660b74`, `0.5 s` per square; default `2.5 s`).
    pub pacenote_lead_s: f32,
    pub season_points: u32,
    pub stages_completed: u32,
    pub total_distance_km: f32,
    /// Per-lesson Rally School medal levels (`0` None .. `3` Gold, `4` Mulligatawny Platinum).
    pub school_medals: [u8; RALLY_SCHOOL_LESSON_COUNT],
    /// Car & stage unlock flags (`1` = unlocked).
    pub unlocked_mask: [u8; PROFILE_UNLOCK_SLOT_COUNT],
    /// Source file path (`SavedGames/pf*.rbr` or `saves/profiles/*.pro`).
    pub source_path: Option<PathBuf>,
}

impl Default for DriverProfile {
    fn default() -> Self {
        Self::new("DRIVER")
    }
}

impl DriverProfile {
    /// Creates a new career profile, applying RBR's `"mulligatawny"` unlock table automatically
    /// when `name` matches case-insensitively (`RBR!0x0059a950`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let clean_name: String = name
            .into()
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-' || *c == ' ')
            .take(31)
            .collect();
        let final_name = if clean_name.trim().is_empty() {
            "DRIVER".to_string()
        } else {
            clean_name.trim().to_string()
        };
        let is_mull = final_name.eq_ignore_ascii_case("mulligatawny");
        let mut unlocked_mask = [0u8; PROFILE_UNLOCK_SLOT_COUNT];
        let mut school_medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
        if is_mull {
            unlocked_mask.fill(1);
            school_medals.fill(4);
        }
        Self {
            name: final_name,
            mulligatawny_unlocked: is_mull,
            voice_pack: "english/male/steve".to_string(),
            pacenote_style: "Numeric".to_string(),
            pacenote_lead_s: 2.5,
            season_points: 0,
            stages_completed: 0,
            total_distance_km: 0.0,
            school_medals,
            unlocked_mask,
            source_path: None,
        }
    }

    /// Formats RBR's canonical `SavedGames/` filename for a given profile slot kind (`RBR!0x0049e230`).
    ///
    /// Plain alphanumeric/`_` names keep exact retail filenames (`MULLIGATAWNY.pro`); names with
    /// punctuation or spaces (e.g. `"A-B"` vs `"AB"`) append a deterministic `-<crc32>` suffix
    /// using `'-'` (disjoint from plain `[A-Za-z0-9_]` names) so distinct profiles never collide.
    ///
    /// Provenance: rbr_sse_non4gb:0x0049e230
    #[must_use]
    pub fn canonical_rbr_filename(&self, kind: u32) -> String {
        let is_plain = !self.name.is_empty()
            && self
                .name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_');
        let slug = if is_plain {
            self.name.clone()
        } else {
            let base: String = self
                .name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
                .collect();
            let base = if base.is_empty() { "DRIVER" } else { base.as_str() };
            let hash = crate::replay::rbr_crc32(self.name.to_ascii_lowercase().as_bytes());
            format!("{base}-{hash:08x}")
        };
        match kind {
            1 => format!("pf{slug}.rbr"),
            2 => format!("{slug}.rpl"),
            4 => format!("pf{slug}.rst"),
            6 => format!("pf{slug}.acm"),
            _ => format!("{slug}.pro"),
        }
    }

    /// Saves this profile cleanly to a `.pro` INI file (creating parent directories if needed).
    pub fn save_pro(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let medals_csv: String = self
            .school_medals
            .iter()
            .map(u8::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let unlocked_count: usize = self.unlocked_mask.iter().filter(|&&b| b != 0).count();
        let out = format!(
            "[PROFILE]\n\
             Name = {}\n\
             Mulligatawny = {}\n\
             VoicePack = {}\n\
             PacenoteStyle = {}\n\
             PacenoteLeadSec = {:.2}\n\
             SeasonPoints = {}\n\
             StagesCompleted = {}\n\
             TotalDistanceKm = {:.2}\n\
             UnlockedCount = {}\n\
             SchoolMedals = {}\n",
            self.name,
            u8::from(self.mulligatawny_unlocked),
            self.voice_pack,
            self.pacenote_style,
            self.pacenote_lead_s.clamp(0.5, 6.0),
            self.season_points,
            self.stages_completed,
            self.total_distance_km.max(0.0),
            unlocked_count,
            medals_csv,
        );
        fs::write(path, out)
    }

    /// Loads a `.pro` profile saved by [`Self::save_pro`].
    #[must_use]
    pub fn load_pro(path: &Path) -> Option<Self> {
        let bytes = fs::read(path).ok()?;
        let ini = match std::str::from_utf8(bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(&bytes))
        {
            Ok(utf8) => IniDoc::parse_str(utf8),
            Err(_) => IniDoc::parse_bytes(&bytes),
        };
        let sec = ini.section("PROFILE")?;
        let name = sec.get_unquoted("Name")?.to_string();
        let mut prof = Self::new(name);
        if let Some(v) = sec.get_unquoted("VoicePack")
            && !v.trim().is_empty()
        {
            prof.voice_pack = v.trim().replace('\\', "/");
        }
        if let Some(v) = sec.get_unquoted("PacenoteStyle")
            && !v.trim().is_empty()
        {
            prof.pacenote_style = v.trim().to_string();
        }
        if let Some(v) = sec.get_f32("PacenoteLeadSec") {
            prof.pacenote_lead_s = v.clamp(0.5, 6.0);
        }
        if let Some(v) = sec.get_u32("SeasonPoints") {
            prof.season_points = v;
        }
        if let Some(v) = sec.get_u32("StagesCompleted") {
            prof.stages_completed = v;
        }
        if let Some(v) = sec.get_f32("TotalDistanceKm") {
            prof.total_distance_km = v.max(0.0);
        }
        if let Some(csv) = sec.get_unquoted("SchoolMedals") {
            for (i, tok) in csv.split(',').enumerate().take(RALLY_SCHOOL_LESSON_COUNT) {
                if let Ok(m) = tok.trim().parse::<u8>() {
                    prof.school_medals[i] = prof.school_medals[i].max(m);
                }
            }
        }
        if sec.get_u32("Mulligatawny").unwrap_or(0) != 0 {
            prof.mulligatawny_unlocked = true;
            prof.unlocked_mask.fill(1);
            for m in &mut prof.school_medals {
                *m = (*m).max(4);
            }
        }
        prof.source_path = Some(path.to_path_buf());
        Some(prof)
    }

    /// Discovers shipped `SavedGames/pf*.rbr` profiles (`RBR!0x004533f0`) and native
    /// `saves_dir/profiles/*.pro` career profiles, deduplicated case-insensitively by name.
    ///
    /// Provenance: rbr_sse_non4gb:0x004533f0, rbr_sse_non4gb:0x0049e230, rbr_sse_non4gb:0x0059a950
    #[must_use]
    pub fn discover_profiles(game_root: &Path, saves_dir: &Path) -> Vec<Self> {
        let mut out: Vec<Self> = Vec::new();
        let is_canonical_pro = |prof: &Self| -> bool {
            let expected = prof.canonical_rbr_filename(0);
            prof.source_path
                .as_deref()
                .and_then(|p| p.file_name())
                .and_then(|f| f.to_str())
                .is_some_and(|f| f.eq_ignore_ascii_case(&expected))
        };
        let mut push_unique = |prof: Self, prefer_canonical: bool| {
            if let Some(existing) = out
                .iter_mut()
                .find(|p| p.name.eq_ignore_ascii_case(&prof.name))
            {
                if prefer_canonical && is_canonical_pro(&prof) && !is_canonical_pro(existing) {
                    *existing = prof;
                }
            } else {
                out.push(prof);
            }
        };

        // 1. Native persisted `.pro` profiles first (they carry updated stats/voice pack prefs).
        let pro_dir = saves_dir.join("profiles");
        if let Ok(entries) = fs::read_dir(&pro_dir) {
            let mut paths: Vec<PathBuf> = entries
                .flatten()
                .map(|e| e.path())
                .filter(|p| {
                    p.extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("pro"))
                })
                .collect();
            paths.sort();
            for p in paths {
                if let Some(prof) = Self::load_pro(&p) {
                    push_unique(prof, true);
                }
            }
        }

        // 2. Shipped retail `SavedGames/pf*.rbr` & `SavedGames/*.pro` profiles (`RBR!0x004533f0`).
        let sg_dir = game_root.join("SavedGames");
        if let Ok(entries) = fs::read_dir(&sg_dir) {
            let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
            paths.sort();
            for p in paths {
                let Some(ext) = p.extension().and_then(|e| e.to_str()) else {
                    continue;
                };
                if ext.eq_ignore_ascii_case("pro") {
                    if let Some(prof) = Self::load_pro(&p) {
                        push_unique(prof, false);
                    }
                    continue;
                }
                if !ext.eq_ignore_ascii_case("rbr") {
                    continue;
                }
                let Some(stem) = p.file_stem().and_then(|s| s.to_str()) else {
                    continue;
                };
                let raw_name = stem
                    .strip_prefix("pf")
                    .or_else(|| stem.strip_prefix("PF"))
                    .unwrap_or(stem);
                let mut prof = Self::new(raw_name);
                prof.source_path = Some(p);
                push_unique(prof, false);
            }
        }

        if out.is_empty() {
            out.push(Self::new("MULLIGATAWNY"));
        }
        out
    }
}

/// Interactive rebindable driving & mechanical actions (`RBR!0x0055d220`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BindAction {
    Throttle,
    Brake,
    SteerLeft,
    SteerRight,
    Handbrake,
    Clutch,
    ShiftUp,
    ShiftDown,
    IgnitionStarter,
    SpareTyre,
    CallForHelp,
    Wipers,
    Headlights,
    CycleCamera,
}

impl BindAction {
    pub const ALL: [Self; 14] = [
        Self::Throttle,
        Self::Brake,
        Self::SteerLeft,
        Self::SteerRight,
        Self::Handbrake,
        Self::Clutch,
        Self::ShiftUp,
        Self::ShiftDown,
        Self::IgnitionStarter,
        Self::SpareTyre,
        Self::CallForHelp,
        Self::Wipers,
        Self::Headlights,
        Self::CycleCamera,
    ];

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Throttle => "Key: Throttle",
            Self::Brake => "Key: Brake",
            Self::SteerLeft => "Key: Steer Left",
            Self::SteerRight => "Key: Steer Right",
            Self::Handbrake => "Key: Handbrake",
            Self::Clutch => "Key: Clutch Pedal",
            Self::ShiftUp => "Key: Shift Up",
            Self::ShiftDown => "Key: Shift Down",
            Self::IgnitionStarter => "Key: Ignition Starter",
            Self::SpareTyre => "Key: Change Spare Tyre",
            Self::CallForHelp => "Key: Call For Help",
            Self::Wipers => "Key: Windshield Wipers",
            Self::Headlights => "Key: Headlights",
            Self::CycleCamera => "Key: Cycle Camera",
        }
    }

    #[must_use]
    pub const fn ini_key(self) -> &'static str {
        match self {
            Self::Throttle => "Throttle",
            Self::Brake => "Brake",
            Self::SteerLeft => "SteerLeft",
            Self::SteerRight => "SteerRight",
            Self::Handbrake => "Handbrake",
            Self::Clutch => "Clutch",
            Self::ShiftUp => "ShiftUp",
            Self::ShiftDown => "ShiftDown",
            Self::IgnitionStarter => "IgnitionStarter",
            Self::SpareTyre => "SpareTyre",
            Self::CallForHelp => "CallForHelp",
            Self::Wipers => "Wipers",
            Self::Headlights => "Headlights",
            Self::CycleCamera => "CycleCamera",
        }
    }
}

/// Persisted keyboard/controller binding map (`saves/keybindings.ini`, `RBR!0x0055d220`).
///
/// Key identifiers match `winit::keyboard::KeyCode` debug names (e.g. `"KeyW"`, `"Space"`,
/// `"ShiftLeft"`, `"ArrowUp"`) so bindings remain portable across platforms.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlBindings {
    pub throttle: String,
    pub brake: String,
    pub steer_left: String,
    pub steer_right: String,
    pub handbrake: String,
    pub clutch: String,
    pub shift_up: String,
    pub shift_down: String,
    pub ignition_starter: String,
    pub spare_tyre: String,
    pub call_for_help: String,
    pub wipers: String,
    pub headlights: String,
    pub cycle_camera: String,
}

impl Default for ControlBindings {
    fn default() -> Self {
        Self {
            throttle: "KeyW".to_string(),
            brake: "KeyS".to_string(),
            steer_left: "KeyA".to_string(),
            steer_right: "KeyD".to_string(),
            handbrake: "Space".to_string(),
            clutch: "ShiftLeft".to_string(),
            shift_up: "KeyE".to_string(),
            shift_down: "KeyQ".to_string(),
            ignition_starter: "KeyX".to_string(),
            spare_tyre: "KeyP".to_string(),
            call_for_help: "KeyF".to_string(),
            wipers: "KeyV".to_string(),
            headlights: "KeyL".to_string(),
            cycle_camera: "KeyC".to_string(),
        }
    }
}

impl ControlBindings {
    #[must_use]
    pub fn get(&self, action: BindAction) -> &str {
        match action {
            BindAction::Throttle => &self.throttle,
            BindAction::Brake => &self.brake,
            BindAction::SteerLeft => &self.steer_left,
            BindAction::SteerRight => &self.steer_right,
            BindAction::Handbrake => &self.handbrake,
            BindAction::Clutch => &self.clutch,
            BindAction::ShiftUp => &self.shift_up,
            BindAction::ShiftDown => &self.shift_down,
            BindAction::IgnitionStarter => &self.ignition_starter,
            BindAction::SpareTyre => &self.spare_tyre,
            BindAction::CallForHelp => &self.call_for_help,
            BindAction::Wipers => &self.wipers,
            BindAction::Headlights => &self.headlights,
            BindAction::CycleCamera => &self.cycle_camera,
        }
    }

    fn set_raw(&mut self, action: BindAction, v: String) {
        match action {
            BindAction::Throttle => self.throttle = v,
            BindAction::Brake => self.brake = v,
            BindAction::SteerLeft => self.steer_left = v,
            BindAction::SteerRight => self.steer_right = v,
            BindAction::Handbrake => self.handbrake = v,
            BindAction::Clutch => self.clutch = v,
            BindAction::ShiftUp => self.shift_up = v,
            BindAction::ShiftDown => self.shift_down = v,
            BindAction::IgnitionStarter => self.ignition_starter = v,
            BindAction::SpareTyre => self.spare_tyre = v,
            BindAction::CallForHelp => self.call_for_help = v,
            BindAction::Wipers => self.wipers = v,
            BindAction::Headlights => self.headlights = v,
            BindAction::CycleCamera => self.cycle_camera = v,
        }
    }

    /// Assigns `key_name` to `action`, clearing any other action currently bound to the same key
    /// so no two actions collide on one physical key.
    pub fn set(&mut self, action: BindAction, key_name: impl Into<String>) {
        let v = key_name.into().trim().to_string();
        if !v.is_empty() {
            for other in BindAction::ALL {
                if other != action && self.get(other) == v {
                    self.set_raw(other, String::new());
                }
            }
        }
        self.set_raw(action, v);
    }

    /// Returns `true` when any action is currently bound to `key_name`.
    #[must_use]
    pub fn is_key_bound(&self, key_name: &str) -> bool {
        let needle = key_name.trim();
        !needle.is_empty() && BindAction::ALL.iter().any(|&a| self.get(a) == needle)
    }

    /// Saves bindings to an INI file (`RBR!0x0055d220`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0055d220
    pub fn save_ini(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let mut out = String::from("[KEYBINDINGS]\n");
        for act in BindAction::ALL {
            let val = self.get(act);
            let stored = if val.is_empty() { "UNBOUND" } else { val };
            out.push_str(&format!("{} = {}\n", act.ini_key(), stored));
        }
        fs::write(path, out)
    }

    /// Loads bindings from `path`, falling back cleanly to defaults for missing keys.
    #[must_use]
    pub fn load_ini(path: &Path) -> Self {
        let mut out = Self::default();
        let Ok(bytes) = fs::read(path) else {
            return out;
        };
        let ini = IniDoc::parse_bytes(&bytes);
        let Some(sec) = ini.section("KEYBINDINGS") else {
            return out;
        };
        for act in BindAction::ALL {
            if let Some(v) = sec.get_unquoted(act.ini_key()) {
                let trimmed = v.trim();
                if trimmed.eq_ignore_ascii_case("UNBOUND") {
                    out.set_raw(act, String::new());
                } else if !trimmed.is_empty() {
                    out.set(act, trimmed);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mulligatawny_profile_unlocks_all_slots_and_roundtrips_pro() {
        let mut p = DriverProfile::new("Mulligatawny");
        assert!(p.mulligatawny_unlocked);
        assert!(p.unlocked_mask.iter().all(|&b| b == 1));
        assert!(p.school_medals.iter().all(|&m| m == 4));
        assert_eq!(p.canonical_rbr_filename(1), "pfMulligatawny.rbr");
        assert_eq!(p.canonical_rbr_filename(6), "pfMulligatawny.acm");

        p.voice_pack = "french/male/christophe".to_string();
        p.pacenote_style = "Descriptive".to_string();
        p.season_points = 42;
        let tmp = std::env::temp_dir().join("rbr_test_mulligatawny.pro");
        p.save_pro(&tmp).unwrap();
        let loaded = DriverProfile::load_pro(&tmp).expect("load saved .pro");
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.name, "Mulligatawny");
        assert!(loaded.mulligatawny_unlocked);
        assert_eq!(loaded.voice_pack, "french/male/christophe");
        assert_eq!(loaded.pacenote_style, "Descriptive");
        assert_eq!(loaded.season_points, 42);
    }

    #[test]
    fn control_bindings_roundtrip_ini_and_discover_shipped_savedgames() {
        let mut b = ControlBindings::default();
        b.set(BindAction::ShiftUp, "KeyU");
        b.set(BindAction::IgnitionStarter, "KeyZ");
        let tmp = std::env::temp_dir().join("rbr_test_keybindings.ini");
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::ShiftUp), "KeyU");
        assert_eq!(loaded.get(BindAction::IgnitionStarter), "KeyZ");
        assert_eq!(loaded.get(BindAction::Throttle), "KeyW");

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("SavedGames").is_dir() {
            let profs = DriverProfile::discover_profiles(&root, &std::env::temp_dir().join("rbr_empty_saves"));
            assert!(
                profs.iter().any(|p| p.mulligatawny_unlocked),
                "expected shipped SavedGames/pfMULLIGATAWNY.rbr to be discovered: {profs:?}"
            );
        }
    }

    #[test]
    fn control_bindings_set_clears_conflicts_and_persists_unbound() {
        let mut b = ControlBindings::default();
        assert_eq!(b.get(BindAction::Headlights), "KeyL");
        assert!(b.is_key_bound("KeyL"));
        assert!(b.is_key_bound("KeyD"));

        // Rebinding SteerRight to KeyL must clear Headlights instead of keeping a duplicate.
        b.set(BindAction::SteerRight, "KeyL");
        assert_eq!(b.get(BindAction::SteerRight), "KeyL");
        assert_eq!(b.get(BindAction::Headlights), "");
        assert!(!b.is_key_bound("KeyD"));
        assert!(b.is_key_bound("KeyL"));

        let tmp = std::env::temp_dir().join(format!(
            "rbr_test_keybindings_unbound_{}.ini",
            std::process::id()
        ));
        b.save_ini(&tmp).unwrap();
        let loaded = ControlBindings::load_ini(&tmp);
        let _ = fs::remove_file(&tmp);
        assert_eq!(loaded.get(BindAction::SteerRight), "KeyL");
        assert_eq!(
            loaded.get(BindAction::Headlights),
            "",
            "cleared conflict must persist as UNBOUND rather than reverting to default KeyL"
        );
    }
}
