//! Authentic RBR Rally School curriculum driven by `Strings/bstrings.*` (`B1..B6`, `A1..A12`),
//! `Physics/school/{gravel,sfgravel,tarmac}.lsp`, and `ghosts.rbz` (`Ghosts/rse*.gho` &
//! `Ghosts/rse*.arp` instructor demonstrations, `RBR!0x00565920` / `0x00565c00`).

use std::fs;
use std::path::Path;

use rbr_formats::arp::ArpFile;
use rbr_formats::dls::{
    DlsFile, DlsSchoolExercise, DlsSchoolGate, DlsSchoolInstructorCue, DlsSchoolSpeedZone,
};
use rbr_formats::ini::IniDoc;
use rbr_formats::locale::LocaleStringTable;
use rbr_formats::replay::{GhoGhostFile, ReplayRecording};
use rbr_formats::vfs::read_rbz_entry;

/// Retail Rally School Advanced stage unlocks (`rbr_sse_non4gb:0x00569a62..0x00569b86`):
/// `(lesson_idx, stage_id)` for `A1..A12` (11 unlockable stages).
///
/// Provenance: rbr_sse_non4gb:0x005699ba, rbr_sse_non4gb:0x00599bb0
pub const SCHOOL_STAGE_UNLOCKS: [(usize, u32); 11] = [
    (6, 53),  // A1 -> Bisanne
    (7, 10),  // A2 -> Harwood Forest
    (8, 61),  // A3 -> Noiker
    (9, 33),  // A4 -> Mineshaft
    (10, 11), // A5 -> Chirdonhead
    (11, 43), // A6 -> Cote D'Arbroz
    (12, 31), // A8 -> New Bobs
    (13, 63), // A9 -> Pirka Menoko
    (14, 42), // A10 -> Joux Verte
    (15, 22), // A11 -> Diamond Creek
    (16, 71), // A12 -> Forest Experience
];

/// Retail car slot unlocked when all 11 Advanced lessons (`A1..A12`) achieve Gold (`0x00569abe`):
/// `[Car07]` = Subaru Impreza 2000 (`Cars/impreza00/impreza00.sgc`).
pub const SCHOOL_ALL_GOLD_CAR_SLOT: usize = 7;

/// Retail `CFailedSchoolExplanationUI` 17-lesson OOB fault category table (`0x0054280c`):
/// `0 -> OOBYAFAIL` (yard), `1 -> OOBSTFAIL` (stage/road), `2 -> OOB_TTFAIL` (tickertapes),
/// `3 -> OOBFAIL` (cones).
pub const SCHOOL_OOB_FAULT_KEYS: [&str; 17] = [
    "OOBYAFAIL",  // B1 (0)
    "OOBSTFAIL",  // B2 (1)
    "OOBFAIL",    // B3 (2)
    "OOBSTFAIL",  // B4 (3)
    "OOBSTFAIL",  // B5 (4)
    "OOBSTFAIL",  // B6 (5)
    "OOBFAIL",    // A1 (6)
    "OOBSTFAIL",  // A2 (7)
    "OOBSTFAIL",  // A3 (8)
    "OOBFAIL",    // A4 (9)
    "OOBYAFAIL",  // A5 (10)
    "OOBFAIL",    // A6 (11)
    "OOBFAIL",    // A8 (12)
    "OOB_TTFAIL", // A9 (13)
    "OOB_TTFAIL", // A10 (14)
    "OOBSTFAIL",  // A11 (15)
    "OOBSTFAIL",  // A12 (16)
];

/// Retail Rally School diploma track (`rbr_sse_non4gb:0x00565a80`: Basic = `B1..B5`, Advanced = `A1..A12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SchoolDiplomaTrack {
    Basic,
    Advanced,
}

impl SchoolDiplomaTrack {
    #[must_use]
    pub const fn bstrings_key(self) -> &'static str {
        match self {
            Self::Basic => "RS_DIP_B",
            Self::Advanced => "RS_DIP_A",
        }
    }
}

/// Retail `CSchoolResultsUI` (`0x00497e70` / `0x005a11b0`) per-criterion display bucket.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SchoolCriterionStatus {
    Pending,
    Active,
    Failed,
    Early,
    Pass,
    Late,
    Perfect,
}

impl SchoolCriterionStatus {
    #[must_use]
    pub const fn bstrings_key(self) -> &'static str {
        match self {
            Self::Pending => "MSG_PROGRESS",
            Self::Active => "MSG_PROGRESS",
            Self::Failed => "FAILED",
            Self::Early => "EARLY",
            Self::Pass => "PASS",
            Self::Late => "LATE",
            Self::Perfect => "PERFECT",
        }
    }

    #[must_use]
    pub const fn default_label(self) -> &'static str {
        match self {
            Self::Pending => "PENDING",
            Self::Active => "ACTIVE",
            Self::Failed => "FAILED",
            Self::Early => "EARLY",
            Self::Pass => "PASS",
            Self::Late => "LATE",
            Self::Perfect => "PERFECT",
        }
    }
}

/// One per-gate row in `CSchoolResultsUI` (`PERF_EVAL`, `0x00497e70`, `0x004980a0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SchoolGateScoreRow {
    pub gate_type: u32,
    pub label_key: &'static str,
    pub default_label: &'static str,
    pub status: SchoolCriterionStatus,
    pub is_forbidden_input: bool,
}

/// One bounded speed-zone row in `CSchoolResultsUI` (`PERF_EVAL`, `0x005a11b0`, `0x00497da0`).
#[derive(Debug, Clone, PartialEq)]
pub struct SchoolSpeedZoneScoreRow {
    pub target_speed_kmh: f32,
    pub min_speed_kmh: f32,
    pub max_speed_kmh: f32,
    pub status: SchoolCriterionStatus,
}

/// Live speed-zone coaching diagnostic (`rbr_sse_non4gb:0x00498e10` msgs `2..=5`; tracked for
/// telemetry/HUD — retail `CIncidentSnd` `0x004b3e00` / `0x004b3e80` is dead so no audio plays).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SchoolSpeedCoachingKind {
    #[default]
    None,
    VerySlow,
    Slow,
    Fast,
    VeryFast,
}

/// Complete post-exercise Rally School evaluation payload powering `CSchoolResultsUI` (`PERF_EVAL`),
/// `CFailedSchoolExplanationUI` (`0x00542330`), `CSchoolAwardUI` (`0x005a0e30`), `CRSEndTrialUI`
/// (`0x005a0780`), `CRSEndRideUI` (`0x0059de40`), and synchronized voiceover (`0x004b8200`).
#[derive(Debug, Clone, PartialEq)]
pub struct SchoolPostRunReport {
    pub lesson_idx: usize,
    pub lesson_code: String,
    pub is_timed_trial: bool,
    pub is_end_ride: bool,
    pub gate_rows: Vec<SchoolGateScoreRow>,
    pub speed_zone_rows: Vec<SchoolSpeedZoneScoreRow>,
    pub time_s: f32,
    pub target_pass_s: Option<f32>,
    pub target_perfect_s: Option<f32>,
    /// Retail `0..=4` grade (`0=Fail, 1/2=Bronze, 3=Silver, 4=Gold/Perfect`).
    pub grade_0_4: u8,
    pub old_grade_0_4: u8,
    /// Synchronized `0..=3` comment variant (`rand() & 3`) matching both `SCOM_*1..4` text and Ogg VO.
    pub comment_variant_0_3: u8,
    /// Synchronized `bstrings` key (`SCOM_FAIL1..4`, `SCOM_OK1..4`, or `SCOM_PERF1..4`).
    pub comment_bstrings_key: &'static str,
    /// Retail `CSchoolAwardUI` status banner key (`RS_FAILED/RS_COMPLETED/RS_PERFECT/RS_IMPROVED/RS_NIMPROVEMENT`).
    pub status_bstrings_key: &'static str,
    /// Up to 7 deduplicated `CFailedSchoolExplanationUI` (`0x00542330`) `bstrings` fault keys.
    pub failure_keys: Vec<String>,
    pub unlocked_lesson_idx: Option<usize>,
    pub unlocked_stage_id: Option<u32>,
    pub unlocked_car_slot: Option<usize>,
    pub awarded_diploma: Option<(SchoolDiplomaTrack, SchoolMedal)>,
}

/// Summary of unlocks/diplomas granted when passing a Rally School lesson (`0x005699ba` + `0x00565a80`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SchoolPassOutcome {
    pub old_medal: SchoolMedal,
    pub new_medal: SchoolMedal,
    pub unlocked_lesson_idx: Option<usize>,
    pub unlocked_stage_id: Option<u32>,
    pub unlocked_car_slot: Option<usize>,
    pub awarded_diploma: Option<(SchoolDiplomaTrack, SchoolMedal)>,
}

/// Rally School completion medal grade.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum SchoolMedal {
    #[default]
    None,
    Bronze,
    Silver,
    Gold,
}

impl SchoolMedal {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "-",
            Self::Bronze => "BRONZE",
            Self::Silver => "SILVER",
            Self::Gold => "GOLD",
        }
    }

    /// Parses a persisted `school.ini` medal label (`"GOLD"`, `"SILVER"`, `"BRONZE"`, `"-"`,
    /// or `"NONE"`), case-insensitively.
    #[must_use]
    pub fn parse_label(raw: &str) -> Option<Self> {
        match raw.trim().trim_matches('"').to_ascii_uppercase().as_str() {
            "GOLD" => Some(Self::Gold),
            "SILVER" => Some(Self::Silver),
            "BRONZE" => Some(Self::Bronze),
            "-" | "NONE" => Some(Self::None),
            _ => None,
        }
    }

    /// Retail numeric Rally School grade (`0=Fail/None, 2=Bronze, 3=Silver, 4=Gold/Perfect`).
    #[must_use]
    pub const fn retail_grade_0_4(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Bronze => 2,
            Self::Silver => 3,
            Self::Gold => 4,
        }
    }

    /// Decodes a retail `CProfile+0x424` numeric Rally School grade (`RBR!0x00599790`,
    /// `0x00498387..0x004983ab`: `0=None, 2=Bronze, 3=Silver, 4=Gold`; tolerates legacy `1=Bronze`).
    #[must_use]
    pub const fn from_retail_grade_0_4(grade: u8) -> Self {
        match grade {
            0 => Self::None,
            1 | 2 => Self::Bronze,
            3 => Self::Silver,
            _ => Self::Gold,
        }
    }
}

/// One structured Rally School exercise backed by shipped RBR text, setups, and instructor ghosts.
#[derive(Debug, Clone)]
pub struct RallySchoolLesson {
    pub code: String,
    pub is_advanced: bool,
    pub title: String,
    pub short_instruction: String,
    pub briefing: String,
    /// Multi-page localized `CRSLessonInstructionUI` pages (`B1INSTR..A12INSTR`, `B1INSTR2`,
    /// `A2INSTR2..4`, `A11INSTR2`, `rbr_sse_non4gb:0x005a22f0`).
    pub briefing_pages: Vec<String>,
    pub setup_note: String,
    pub stage_id: u32,
    pub surface: String,
    /// Optional instructor `.gho` entry path inside `ghosts.rbz` (e.g. `"Ghosts/rse0.gho"`).
    pub ghost_rbz_entry: Option<String>,
    /// Optional instructor `.arp` (`LPRA` v3) demo recording inside `ghosts.rbz`
    /// (exact 11-entry retail table `RBR!0x00565920`/`0x0056594c` & `0x00565c7c`,
    /// e.g. `"Ghosts/rse5.arp"` for `B6` Richard Burns Demo).
    pub demo_arp_rbz_entry: Option<String>,
    /// School setup file inside `physics.rbz` (`Physics/school/*.lsp`).
    pub school_setup_entry: String,
    pub gold_time_s: f32,
    pub silver_time_s: f32,
    pub bronze_time_s: f32,
    pub best_time_s: Option<f32>,
    pub medal: SchoolMedal,
}

impl RallySchoolLesson {
    /// Returns `true` for untimed Rally School exercises (`B1`, `B6`, `A5`, where `[t0, t1, t2] == [0, 0, 0]`
    /// and `RBR!0x00498354..0x004983a6` skips time comparison completely).
    #[must_use]
    pub fn is_untimed(&self) -> bool {
        self.gold_time_s <= 0.0 && self.silver_time_s <= 0.0
    }

    /// Pure retail medal evaluator matching `RBR!0x00498387` (`A4-O4-5` / `A4-O4-5-REV`, `R2-A4-1`):
    /// untimed lessons (`gold == 0 && silver == 0`) award Gold (including `time_s == 0.0` when
    /// `[CHUD+0x144]` stays paused on `B1`/`A5`); timed lessons award Gold (`<= t0`), Silver
    /// (`<= t1`), and Fail (`> t1`, never awarding Bronze for `t1 < t <= t2`), rejecting `<= 0.0`.
    #[must_use]
    pub fn grade_for_time(&self, time_s: f32) -> SchoolMedal {
        if !time_s.is_finite() || time_s < 0.0 || (!self.is_untimed() && time_s == 0.0) {
            return SchoolMedal::None;
        }
        if self.is_untimed() || time_s <= self.gold_time_s {
            SchoolMedal::Gold
        } else if time_s <= self.silver_time_s {
            SchoolMedal::Silver
        } else {
            SchoolMedal::None
        }
    }

    /// Evaluates medal grade for a completed run time `time_s` matching retail `RBR!0x00498387`
    /// (`A4-O4-5`, `R2-A4-1`): untimed lessons accept `time_s == 0.0` (leaving `best_time_s`
    /// unchanged when `time_s == 0.0`); timed lessons reject non-positive (`<= 0.0`) times.
    pub fn record_attempt(&mut self, time_s: f32) -> SchoolMedal {
        if !time_s.is_finite() || time_s < 0.0 || (!self.is_untimed() && time_s == 0.0) {
            return SchoolMedal::None;
        }
        let earned = self.grade_for_time(time_s);
        if time_s > 0.0 && self.best_time_s.is_none_or(|b| time_s < b) {
            self.best_time_s = Some(time_s);
        }
        if earned > self.medal {
            self.medal = earned;
        }
        earned
    }

    /// Records a pre-judged Rally School attempt whose [`SchoolMedal`] was computed by the
    /// retail exercise judge ([`SchoolTriggerSession::evaluate_exercise_grade`], `RBR!0x004982e0`).
    /// Accepts `time_s == 0.0` for untimed lessons (`B1`/`B6`/`A5` where `[CHUD+0x140]` remains
    /// `0.0`, `R2-A4-1`, leaving `best_time_s` unset when `0.0`), while rejecting negative,
    /// non-finite, zero-time timed attempts, or failing (`SchoolMedal::None`) attempts.
    pub fn record_graded_attempt(&mut self, time_s: f32, earned: SchoolMedal) -> SchoolMedal {
        if !time_s.is_finite()
            || time_s < 0.0
            || (!self.is_untimed() && time_s == 0.0)
            || earned == SchoolMedal::None
        {
            return SchoolMedal::None;
        }
        if time_s > 0.0 && self.best_time_s.is_none_or(|b| time_s < b) {
            self.best_time_s = Some(time_s);
        }
        if earned > self.medal {
            self.medal = earned;
        }
        earned
    }

    /// Returns `true` when this lesson has a shipped `.arp` instructor demonstration recording.
    #[must_use]
    pub fn has_demo_arp(&self) -> bool {
        self.demo_arp_rbz_entry.is_some()
    }

    /// Returns `true` when this lesson has either a `.gho` or fallback `.arp` instructor ghost.
    #[must_use]
    pub fn has_instructor_ghost(&self) -> bool {
        self.ghost_rbz_entry.is_some() || self.demo_arp_rbz_entry.is_some()
    }

    /// Loads this lesson's shipped `ghosts.rbz::Ghosts/rse*.arp` instructor demonstration run
    /// (`RBR!0x00565c7c`) as a [`ReplayRecording`] using the Rally School Subaru Impreza '03
    /// (`"car-slot-5"`).
    #[must_use]
    pub fn load_demo_arp_recording(
        &self,
        game_root: &Path,
        stage_spec: &str,
    ) -> Option<ReplayRecording> {
        let entry = self.demo_arp_rbz_entry.as_deref()?;
        let ghosts_rbz = rbr_formats::vfs::resolve_path_ci(game_root, "ghosts.rbz")
            .unwrap_or_else(|| game_root.join("ghosts.rbz"));
        let bytes = read_rbz_entry(&ghosts_rbz, entry).ok()?;
        let arp = ArpFile::parse(&bytes).ok()?;
        if arp.body_frames().is_empty() {
            return None;
        }
        Some(arp.to_replay_recording(stage_spec, "car-slot-5"))
    }

    /// Loads this lesson's instructor ghost recording from `ghosts.rbz`: prefers the shipped
    /// `.gho` trajectory (`RBR!0x00565c38`) and falls back to the shipped `.arp` instructor demo
    /// recording (e.g. `B6` Richard Burns Demo `Ghosts/rse5.arp`) when no `.gho` is present.
    #[must_use]
    pub fn load_instructor_ghost_recording(
        &self,
        game_root: &Path,
        stage_spec: &str,
    ) -> Option<ReplayRecording> {
        let ghosts_rbz = rbr_formats::vfs::resolve_path_ci(game_root, "ghosts.rbz")
            .unwrap_or_else(|| game_root.join("ghosts.rbz"));
        if let Some(entry) = self.ghost_rbz_entry.as_deref()
            && let Ok(bytes) = read_rbz_entry(&ghosts_rbz, entry)
            && let Ok(gho) = GhoGhostFile::parse(&bytes)
            && !gho.samples.is_empty()
        {
            let gho_car = format!("car-slot-{}", gho.car_slot);
            return Some(gho.to_replay_recording(stage_spec, &gho_car));
        }
        self.load_demo_arp_recording(game_root, stage_spec)
    }
}

/// Complete Rally School lesson list (6 Basic + 11 Advanced exercises) with persistent progress.
#[derive(Debug, Clone)]
pub struct RallySchoolCurriculum {
    pub lessons: Vec<RallySchoolLesson>,
}

struct SchoolLessonSpec {
    code: &'static str,
    adv: bool,
    title_key: &'static str,
    default_title: &'static str,
    stage_id: u32,
    surface: &'static str,
    ghost: Option<&'static str>,
    demo_arp: Option<&'static str>,
    setup: &'static str,
    /// Exact retail `.dls` `hdr[16]` `[t0 (Gold), t1 (Pass/Silver), t2 (TimeFail)]` (`A4-O4-5`).
    gold: f32,
    silver: f32,
    bronze: f32,
}

// Exact retail 17-lesson stage ID table (`RBR!0x005657f0`, indices `0..=16`) and exact shipped
// `Maps/track-*_M.dls` `hdr[16]` `[t0, t1, t2]` time thresholds (`RBR!0x00498840`, `A4-O4-5`),
// matching `Strings/bstrings.*` (`B1..B6`, `A1..A6`, `A8..A12`), `ghosts.rbz` (`rse*.gho`), and
// the 11-entry instructor `.arp` demonstration bitmap (`RBR!0x00565920` / `0x0056594c` -> `0x00565c7c`).
// Provenance: rbr_sse_non4gb:0x005694ed, rbr_sse_non4gb:0x005657f0, rbr_sse_non4gb:0x00565920, rbr_sse_non4gb:0x00498840
const SCHOOL_LESSON_SPECS: [SchoolLessonSpec; 17] = [
    SchoolLessonSpec { code: "B1", adv: false, title_key: "SU_BASIC_CNTR", default_title: "Basic Control", stage_id: 81, surface: "Gravel", ghost: None, demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 0.0, silver: 0.0, bronze: 0.0 },
    SchoolLessonSpec { code: "B2", adv: false, title_key: "BD_AND_G_CHANGE", default_title: "Moderate Speed Handling", stage_id: 87, surface: "Gravel", ghost: Some("Ghosts/rse1.gho"), demo_arp: Some("Ghosts/rse1.arp"), setup: "Physics/school/gravel.lsp", gold: 70.0, silver: 90.0, bronze: 105.0 },
    SchoolLessonSpec { code: "B3", adv: false, title_key: "BRK_T_GRAVEL", default_title: "Gravel Braking", stage_id: 83, surface: "Gravel", ghost: Some("Ghosts/rse2.gho"), demo_arp: Some("Ghosts/rse2.arp"), setup: "Physics/school/gravel.lsp", gold: 9.0, silver: 10.0, bronze: 11.0 },
    SchoolLessonSpec { code: "B4", adv: false, title_key: "POS_A_GEAR_CHNG", default_title: "Corner Sequencing", stage_id: 82, surface: "Gravel", ghost: Some("Ghosts/rse3.gho"), demo_arp: Some("Ghosts/rse3.arp"), setup: "Physics/school/gravel.lsp", gold: 25.0, silver: 30.0, bronze: 40.0 },
    SchoolLessonSpec { code: "B5", adv: false, title_key: "QUAL_TRIAL", default_title: "Basic Graduation Test", stage_id: 80, surface: "Gravel", ghost: Some("Ghosts/rse0.gho"), demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 90.0, silver: 100.0, bronze: 110.0 },
    SchoolLessonSpec { code: "B6", adv: false, title_key: "TAKE_A_RIDE", default_title: "Richard Burns Demo", stage_id: 79, surface: "Gravel", ghost: None, demo_arp: Some("Ghosts/rse5.arp"), setup: "Physics/school/gravel.lsp", gold: 0.0, silver: 0.0, bronze: 0.0 },
    SchoolLessonSpec { code: "A1", adv: true, title_key: "HBT_GRAVEL", default_title: "Gravel Handbrake Turn", stage_id: 78, surface: "Gravel", ghost: Some("Ghosts/rse6.gho"), demo_arp: Some("Ghosts/rse6.arp"), setup: "Physics/school/gravel.lsp", gold: 17.0, silver: 19.0, bronze: 20.0 },
    SchoolLessonSpec { code: "A2", adv: true, title_key: "OVRS1_LFBR", default_title: "Left-Foot Braking", stage_id: 77, surface: "Gravel", ghost: Some("Ghosts/rse7.gho"), demo_arp: Some("Ghosts/rse7.arp"), setup: "Physics/school/gravel.lsp", gold: 13.0, silver: 17.0, bronze: 20.0 },
    SchoolLessonSpec { code: "A3", adv: true, title_key: "OVRS2_LO", default_title: "Lift-Off Oversteer", stage_id: 76, surface: "Gravel", ghost: Some("Ghosts/rse8.gho"), demo_arp: Some("Ghosts/rse8.arp"), setup: "Physics/school/gravel.lsp", gold: 12.0, silver: 15.0, bronze: 18.0 },
    SchoolLessonSpec { code: "A4", adv: true, title_key: "PWRSLIDE", default_title: "Powerslide", stage_id: 84, surface: "Gravel", ghost: Some("Ghosts/rse9.gho"), demo_arp: Some("Ghosts/rse9.arp"), setup: "Physics/school/gravel.lsp", gold: 13.0, silver: 15.0, bronze: 17.0 },
    SchoolLessonSpec { code: "A5", adv: true, title_key: "TAR_B_HANDLING", default_title: "Tarmac Handling", stage_id: 85, surface: "Tarmac", ghost: None, demo_arp: None, setup: "Physics/school/tarmac.lsp", gold: 0.0, silver: 0.0, bronze: 0.0 },
    SchoolLessonSpec { code: "A6", adv: true, title_key: "BRK_T_TARMAC", default_title: "Tarmac Braking", stage_id: 86, surface: "Tarmac", ghost: Some("Ghosts/rse11.gho"), demo_arp: Some("Ghosts/rse11.arp"), setup: "Physics/school/tarmac.lsp", gold: 9.0, silver: 10.0, bronze: 11.0 },
    SchoolLessonSpec { code: "A8", adv: true, title_key: "HBT_TARMAC", default_title: "Tarmac Handbrake Turn", stage_id: 73, surface: "Tarmac", ghost: Some("Ghosts/rse12.gho"), demo_arp: Some("Ghosts/rse12.arp"), setup: "Physics/school/tarmac.lsp", gold: 13.0, silver: 15.0, bronze: 18.0 },
    SchoolLessonSpec { code: "A9", adv: true, title_key: "SFT_SUSP", default_title: "Soft Suspension Feel", stage_id: 88, surface: "Gravel", ghost: Some("Ghosts/rse13.gho"), demo_arp: None, setup: "Physics/school/sfgravel.lsp", gold: 35.0, silver: 40.0, bronze: 50.0 },
    SchoolLessonSpec { code: "A10", adv: true, title_key: "HRD_SUSP", default_title: "Stiff Suspension Feel", stage_id: 89, surface: "Gravel", ghost: None, demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 35.0, silver: 40.0, bronze: 50.0 },
    SchoolLessonSpec { code: "A11", adv: true, title_key: "SCND_FLICK", default_title: "Scandinavian Flick", stage_id: 75, surface: "Gravel", ghost: Some("Ghosts/rse15.gho"), demo_arp: Some("Ghosts/rse15.arp"), setup: "Physics/school/gravel.lsp", gold: 11.0, silver: 13.0, bronze: 15.0 },
    SchoolLessonSpec { code: "A12", adv: true, title_key: "SPST_TRIAL", default_title: "Final Rally School Test", stage_id: 74, surface: "Gravel", ghost: Some("Ghosts/rse5.gho"), demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 80.0, silver: 84.0, bronze: 88.0 },
];

impl RallySchoolCurriculum {
    /// Builds all 17 authentic RBR Rally School lessons using `Strings/bstrings.*` (or English fallback).
    #[must_use]
    pub fn build(locale: Option<&LocaleStringTable>) -> Self {
        let lessons = SCHOOL_LESSON_SPECS
            .iter()
            .map(|sp| RallySchoolLesson {
                code: sp.code.to_string(),
                is_advanced: sp.adv,
                title: sp.default_title.to_string(),
                short_instruction: sp.default_title.to_string(),
                briefing: sp.default_title.to_string(),
                briefing_pages: vec![sp.default_title.to_string()],
                setup_note: "Standard school setup".to_string(),
                stage_id: sp.stage_id,
                surface: sp.surface.to_string(),
                ghost_rbz_entry: sp.ghost.map(str::to_string),
                demo_arp_rbz_entry: sp.demo_arp.map(str::to_string),
                school_setup_entry: sp.setup.to_string(),
                gold_time_s: sp.gold,
                silver_time_s: sp.silver,
                bronze_time_s: sp.bronze,
                best_time_s: None,
                medal: SchoolMedal::None,
            })
            .collect();
        let mut curriculum = Self { lessons };
        curriculum.apply_locale(locale);
        curriculum
    }

    /// Re-localizes all 17 Rally School lesson titles, short instructions, briefings, and setup
    /// notes in-place from `locale` without modifying persisted `best_time_s` or `medal` grades.
    /// When `use_localized_titles` is `false` (English default) or a key is missing/`"translate"`,
    /// preserves the canonical English title while still populating `bstrings.*` body copy.
    pub fn apply_locale(&mut self, locale: Option<&LocaleStringTable>) {
        self.apply_locale_with_titles(locale, false);
    }

    /// Re-localizes all 17 lessons in-place; when `localize_titles` is `true`, replaces lesson
    /// titles using the 17 shipped `bstrings.*` title keys (`SU_BASIC_CNTR`..`QUAL_TRIAL`) as well.
    pub fn apply_locale_with_titles(
        &mut self,
        locale: Option<&LocaleStringTable>,
        localize_titles: bool,
    ) {
        for lesson in &mut self.lessons {
            let Some(sp) = SCHOOL_LESSON_SPECS.iter().find(|s| s.code == lesson.code) else {
                continue;
            };
            let title = if localize_titles {
                locale
                    .and_then(|l| l.get_clean(sp.title_key))
                    .unwrap_or(sp.default_title)
            } else {
                sp.default_title
            };
            let si_key = format!("{}SI", sp.code);
            let instr_key = format!("{}INSTR", sp.code);
            let cs_key = format!("{}CS", sp.code);
            let sa_key = format!("{}SA", sp.code);
            lesson.title = title.to_string();
            lesson.short_instruction = locale
                .and_then(|l| l.get_clean(&si_key))
                .unwrap_or(title)
                .to_string();
            lesson.briefing = locale
                .and_then(|l| l.get_clean(&instr_key))
                .unwrap_or(title)
                .to_string();
            let mut pages = vec![lesson.briefing.clone()];
            for p in 2..=4 {
                let page_key = format!("{}INSTR{p}", sp.code);
                if let Some(txt) = locale.and_then(|l| l.get_clean(&page_key))
                    && !txt.trim().is_empty()
                {
                    pages.push(txt.to_string());
                }
            }
            lesson.briefing_pages = pages;
            lesson.setup_note = locale
                .and_then(|l| l.get_clean(&cs_key).or_else(|| l.get_clean(&sa_key)))
                .unwrap_or("Standard school setup")
                .to_string();
        }
    }

    pub fn load_progress(&mut self, path: &Path) {
        let Ok(bytes) = fs::read(path) else {
            return;
        };
        let doc = IniDoc::parse_bytes(&bytes);
        for lesson in &mut self.lessons {
            let Some(sec) = doc.section(&lesson.code) else {
                continue;
            };
            let saved_medal = sec
                .get_unquoted("medal")
                .and_then(SchoolMedal::parse_label);
            if let Some(raw_time) = sec.get_unquoted("best_time_s") {
                let Ok(t) = raw_time.trim().parse::<f32>() else {
                    continue;
                };
                if !t.is_finite() || t <= 0.0 {
                    continue;
                }
                if let Some(medal) = saved_medal {
                    if medal == SchoolMedal::None {
                        if lesson.best_time_s.is_none_or(|b| t < b) {
                            lesson.best_time_s = Some(t);
                        }
                    } else {
                        lesson.record_graded_attempt(t, medal);
                    }
                } else {
                    // Legacy `school.ini` without a saved `medal` key: retain time-only fallback.
                    lesson.record_attempt(t);
                }
            } else if let Some(medal) = saved_medal
                && medal > lesson.medal
            {
                // Retroactively backfilled prior lesson (`RBR!0x00569a1f`): medal without a recorded time.
                lesson.medal = medal;
            }
        }
    }

    pub fn save_progress(&self, path: &Path) -> std::io::Result<()> {
        let mut out = String::new();
        for lesson in &self.lessons {
            if lesson.best_time_s.is_some() || lesson.medal != SchoolMedal::None {
                out.push_str(&format!("[{}]\n", lesson.code));
                if let Some(best) = lesson.best_time_s {
                    out.push_str(&format!("best_time_s = {:.3}\n", best));
                }
                out.push_str(&format!("medal = \"{}\"\n\n", lesson.medal.label()));
            }
        }
        rbr_formats::ini::write_atomic_bytes(path, out.as_bytes())
    }

    /// Retail Basic Diploma tier (`rbr_sse_non4gb:0x00565a80` `is_basic = 1`: checks `B1..B5`,
    /// indices `0..5`): Bronze if all `>= Bronze`, Silver if all `>= Silver`, Gold if all `Gold`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00565a80
    #[must_use]
    pub fn basic_diploma(&self) -> SchoolMedal {
        Self::diploma_for_slice(self.lessons.get(0..5).unwrap_or(&[]))
    }

    /// Retail Advanced Diploma tier (`rbr_sse_non4gb:0x00565a80` `is_basic = 0`: checks `A1..A12`,
    /// indices `6..17`): Bronze if all `>= Bronze`, Silver if all `>= Silver`, Gold if all `Gold`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00565a80
    #[must_use]
    pub fn advanced_diploma(&self) -> SchoolMedal {
        Self::diploma_for_slice(self.lessons.get(6..17).unwrap_or(&[]))
    }

    fn diploma_for_slice(slice: &[RallySchoolLesson]) -> SchoolMedal {
        if slice.is_empty() {
            return SchoolMedal::None;
        }
        if slice.iter().all(|l| l.medal == SchoolMedal::Gold) {
            SchoolMedal::Gold
        } else if slice.iter().all(|l| l.medal >= SchoolMedal::Silver) {
            SchoolMedal::Silver
        } else if slice.iter().all(|l| l.medal >= SchoolMedal::Bronze) {
            SchoolMedal::Bronze
        } else {
            SchoolMedal::None
        }
    }

    /// True when all 11 Advanced lessons (`A1..A12`) have achieved Gold (`0x00569abe` -> Car 07).
    #[must_use]
    pub fn is_advanced_all_gold(&self) -> bool {
        self.advanced_diploma() == SchoolMedal::Gold
    }

    /// Returns the stage ID unlocked by passing `lesson_idx` (`A1..A12`, `0x00569a62..0x00569b86`).
    #[must_use]
    pub fn stage_unlock_for_lesson(lesson_idx: usize) -> Option<u32> {
        SCHOOL_STAGE_UNLOCKS
            .iter()
            .find(|&&(idx, _)| idx == lesson_idx)
            .map(|&(_, sid)| sid)
    }

    /// Records a passing Rally School attempt with full retail progression (`rbr_sse_non4gb:0x005699ba`
    /// and `0x00565a80`): retroactive backfill of unpassed prior lessons `0..lesson_idx`, next-lesson
    /// unlock, 11 Advanced stage unlocks (`A1..A12`), Car 07 (`impreza00`) all-Gold unlock, and
    /// Basic/Advanced diploma tier transitions!
    ///
    /// Provenance: rbr_sse_non4gb:0x005699ba, rbr_sse_non4gb:0x00565a80, rbr_sse_non4gb:0x00599bb0, rbr_sse_non4gb:0x0059a250
    pub fn record_lesson_pass(
        &mut self,
        lesson_idx: usize,
        time_s: f32,
        earned: SchoolMedal,
    ) -> SchoolPassOutcome {
        let Some((old_medal, is_untimed)) = self
            .lessons
            .get(lesson_idx)
            .map(|l| (l.medal, l.is_untimed()))
        else {
            return SchoolPassOutcome::default();
        };
        if earned == SchoolMedal::None
            || !time_s.is_finite()
            || time_s < 0.0
            || (!is_untimed && time_s == 0.0)
        {
            return SchoolPassOutcome {
                old_medal,
                new_medal: SchoolMedal::None,
                ..SchoolPassOutcome::default()
            };
        }
        let prev_all_gold = self.is_advanced_all_gold();
        let next_was_unpassed = self
            .lessons
            .get(lesson_idx + 1)
            .is_some_and(|l| l.medal == SchoolMedal::None);

        // Retail `0x00569a1f`: backfill unpassed prior lessons `0..lesson_idx` with `earned`.
        for prior in self.lessons.iter_mut().take(lesson_idx) {
            if prior.medal == SchoolMedal::None {
                prior.medal = earned;
            }
        }
        let awarded = self.lessons[lesson_idx].record_graded_attempt(time_s, earned);
        let unlocked_lesson_idx =
            (old_medal == SchoolMedal::None && lesson_idx + 1 < self.lessons.len() && next_was_unpassed)
                .then_some(lesson_idx + 1);
        let unlocked_stage_id = if old_medal == SchoolMedal::None {
            Self::stage_unlock_for_lesson(lesson_idx)
        } else {
            None
        };
        let unlocked_car_slot = (!prev_all_gold && self.is_advanced_all_gold())
            .then_some(SCHOOL_ALL_GOLD_CAR_SLOT);

        // Retail `0x00565a80` (`STAGE-B-S4-5`): computes the diploma tier but writes `0xFFFFFFFF`
        // to the award slot, so `CSchoolAwardUI` never renders `RS_DIP_B` / `RS_DIP_A` diplomas
        // (while `basic_diploma()` / `advanced_diploma()` / `is_advanced_all_gold()` still drive
        // Car 07 unlock and `school.ini` persistence).
        let awarded_diploma = None;

        SchoolPassOutcome {
            old_medal,
            new_medal: awarded,
            unlocked_lesson_idx,
            unlocked_stage_id,
            unlocked_car_slot,
            awarded_diploma,
        }
    }
}

/// Live scripted Rally School trigger & objective evaluator (`RBR!0x005a43a0`,
/// `CRallySchoolDecorator` `0x0059d560`, `CSchoolAwardUI` `0x005a0e00` / `0x005a20b3`,
/// exercise judge `0x004982e0` / `0x00498840` / `0x00498bb0` / `0x00498e10` / `0x00497dd0`).
#[derive(Debug, Clone)]
pub struct SchoolTriggerSession {
    pub lesson_code: String,
    pub lesson_title: String,
    pub target_min_speed_kmh: f32,
    pub requires_handbrake: bool,
    /// True only for lessons whose authored `.dls` exercise contains a type-4/type-5 stop-box
    /// gate (`RBR!0x00498e10`: `speed_kmh <= 1.0`, e.g. `B1` at `25.0 m`, `B3` at `160.39 m`,
    /// `A5` at `27.54 m`, `A6` at `164.68 m`).
    pub requires_brake_stop: bool,
    /// True for yard-parking lessons (`B1` idx 0 / `track-81_M` and `A5` idx 10 / `track-85_M`)
    /// where retail `RBR!0x00499033..0x004990c9` additionally requires the L-infinity norm of the
    /// 3D car-to-spline offset (`RBR!0x00497b10`: `max(|dx|, |dy|, |dz|)`) to be strictly `< 2.0 m`.
    pub requires_yard_stop_linf_2m: bool,
    pub stop_gate_dist_m: Option<f32>,
    pub stop_gate_tolerance_m: f32,
    pub brake_stop_completed: bool,
    /// Authored type-3 handbrake control gates `(distance_m, outer_tolerance_m)` (`RBR!0x00498c2b`:
    /// checks control `+8` / RPL byte 6 handbrake `> 0.04` ONLY — never footbrake).
    pub braking_gates_m: Vec<(f32, f32)>,
    pub braking_gates_hit: Vec<bool>,
    pub used_braking_control: bool,
    pub max_off_track_s: f32,
    pub peak_speed_kmh: f32,
    pub peak_yaw_rate_rad_s: f32,
    pub used_handbrake: bool,
    pub reached_target_speed: bool,
    pub off_track_time_s: f32,
    pub failed_reason: Option<String>,
    exercise: Option<DlsSchoolExercise>,
    gate_grades: Vec<u8>,
    zone_status: Vec<i8>,
    zone_visited: Vec<bool>,
    prev_dist_m: Option<f32>,
    saw_driveline_distance: bool,
    /// Worst discrete retail car damage severity (`0..=5`) observed during this attempt (`RBR!0x00498240`).
    pub max_damage_severity: u8,
    /// True when the car struck a school obstacle / cone line (`RBR!0x004991c0`, fails `EvalFilters`).
    pub hit_obstacle: bool,
    /// True when a crash/retire boundary abort fired (`[school+0x48]`, `0x004984b0`).
    pub crashed_or_retired: bool,
    /// Authored DLS 3rd-array instructor voiceover cues (`0x00498840`, `0x004992a0`).
    pub instructor_cues: Vec<DlsSchoolInstructorCue>,
    /// Retail 32-bit fired cue bitmask (`[school+0x40]`, `0x004992a0`, preserved in `PracticeSnapshot`).
    pub fired_cue_mask: u32,
    /// Pending DLS cue clip sequences emitted this tick, drained by `rbr-viewer` into `AudioEngine`.
    pending_cue_clips: Vec<Vec<u32>>,
    /// Retail `0x004991c0` 10.0 s non-fatal cone-hit coaching cooldown (`[school+0x50]`).
    pub non_fatal_cone_cooldown_s: f32,
    /// Per-zone speed coaching latch (`[zone+0x0c]`, `0x00498e10`).
    zone_coaching_fired: Vec<bool>,
    /// Most recent live speed-zone coaching diagnostic (`0x00498e10`, telemetry/HUD only; retail `CIncidentSnd` is dead).
    pub last_speed_coaching: SchoolSpeedCoachingKind,
}

impl SchoolTriggerSession {
    /// Creates a scripted Rally School exercise tracker tailored to `lesson` using its authored
    /// `.dls` exercise defaults when no `.dls` file is supplied.
    ///
    /// Provenance: rbr_sse_non4gb:0x005a43a0, rbr_sse_non4gb:0x0059d560, rbr_sse_non4gb:0x00498840
    #[must_use]
    pub fn for_lesson(lesson: &RallySchoolLesson) -> Self {
        Self::for_lesson_with_dls(lesson, None)
    }

    /// Creates a scripted Rally School exercise tracker backed directly by the stage's parsed
    /// `.dls` exercise block (`hdr[16]`, `RBR!0x00498840`) when available.
    ///
    /// Provenance: rbr_sse_non4gb:0x004982e0, rbr_sse_non4gb:0x00498840, rbr_sse_non4gb:0x00498bb0, rbr_sse_non4gb:0x00498e10
    #[must_use]
    pub fn for_lesson_with_dls(lesson: &RallySchoolLesson, dls: Option<&DlsFile>) -> Self {
        let low = lesson.title.to_ascii_lowercase();
        let requires_handbrake =
            low.contains("handbrake") || lesson.code == "A1" || lesson.code == "A8";

        let exercise = dls
            .and_then(DlsFile::school_exercise)
            .cloned()
            .or_else(|| default_school_exercise(&lesson.code));

        let requires_yard_stop_linf_2m = lesson.code == "B1" || lesson.code == "A5";

        let (requires_brake_stop, stop_gate_dist_m, stop_gate_tolerance_m, braking_gates_m) =
            if let Some(ex) = &exercise {
                let stop_gate = ex
                    .gates
                    .iter()
                    .find(|g| (g.gate_type == 4 || g.gate_type == 5) && (g.flags & 0x4) == 0);
                let (req_stop, stop_d, stop_tol) = if let Some(g) = stop_gate {
                    (true, Some(g.distance_m), g.thresholds_m[2].max(10.0))
                } else {
                    (false, None, 0.0)
                };
                let type3_gates: Vec<(f32, f32)> = ex
                    .gates
                    .iter()
                    .filter(|g| g.gate_type == 3 && (g.flags & 0x4) == 0)
                    .map(|g| (g.distance_m, g.thresholds_m[2].max(8.0)))
                    .collect();
                (req_stop, stop_d, stop_tol, type3_gates)
            } else {
                (false, None, 0.0, Vec::new())
            };

        let authored_zone_min = exercise
            .as_ref()
            .and_then(|ex| {
                ex.speed_zones
                    .iter()
                    .filter(|z| z.min_speed_kmh > 0.0)
                    .map(|z| z.min_speed_kmh)
                    .reduce(f32::max)
            });

        let target_min_speed_kmh = if let Some(zmin) = authored_zone_min {
            zmin
        } else if lesson.code == "B1" {
            45.0
        } else if lesson.is_advanced {
            75.0
        } else {
            60.0
        };

        let gate_count = exercise.as_ref().map_or(0, |ex| ex.gates.len());
        let zone_count = exercise.as_ref().map_or(0, |ex| ex.speed_zones.len());
        let instructor_cues = exercise
            .as_ref()
            .map_or_else(Vec::new, |ex| ex.instructor_cues.clone());
        let braking_gates_hit = vec![false; braking_gates_m.len()];

        Self {
            lesson_code: lesson.code.clone(),
            lesson_title: lesson.title.clone(),
            target_min_speed_kmh,
            requires_handbrake,
            requires_brake_stop,
            requires_yard_stop_linf_2m,
            stop_gate_dist_m,
            stop_gate_tolerance_m,
            brake_stop_completed: false,
            braking_gates_m,
            braking_gates_hit,
            used_braking_control: false,
            max_off_track_s: 4.5,
            peak_speed_kmh: 0.0,
            peak_yaw_rate_rad_s: 0.0,
            used_handbrake: false,
            reached_target_speed: false,
            off_track_time_s: 0.0,
            failed_reason: None,
            exercise,
            gate_grades: vec![0; gate_count],
            zone_status: vec![0; zone_count],
            zone_visited: vec![false; zone_count],
            prev_dist_m: None,
            saw_driveline_distance: false,
            max_damage_severity: 0,
            hit_obstacle: false,
            crashed_or_retired: false,
            instructor_cues,
            fired_cue_mask: 0,
            pending_cue_clips: Vec::new(),
            non_fatal_cone_cooldown_s: 0.0,
            zone_coaching_fired: vec![false; zone_count],
            last_speed_coaching: SchoolSpeedCoachingKind::None,
        }
    }

    /// Records the worst discrete retail damage severity (`0..=5`, `RBR!0x00498240` `SeverityMax`)
    /// observed during this Rally School attempt (`0..=1` Gold, `2` Silver, `3..=5` Bronze; ignored
    /// on graduation trials `B5` and `A12`).
    pub fn record_damage_severity(&mut self, severity: u8) {
        self.max_damage_severity = self.max_damage_severity.max(severity.min(5));
    }

    /// Latches an authored school obstacle / brake-wall cone hit (`RBR!0x004991c0`: `flags & 4 &&
    /// flags & 2`), failing `EvalFilters` (`0x004982e1`).
    pub fn record_obstacle_hit(&mut self) {
        self.hit_obstacle = true;
        if self.failed_reason.is_none() {
            self.failed_reason = Some("HIT OBSTACLE / CONE LINE".to_string());
        }
    }

    /// Updates both car-damage severity (`RBR!0x00498240`) and obstacle/cone-line hit latch
    /// (`RBR!0x004991c0`) from live vehicle physics state.
    pub fn record_vehicle_damage_and_obstacle(
        &mut self,
        damage: &rbr_physics::VehicleDamageState,
        hit_obstacle: bool,
    ) {
        let sev = vehicle_damage_severity_max(damage);
        self.record_damage_severity(sev);
        if hit_obstacle {
            self.record_obstacle_hit();
        }
    }

    /// Records an event-driven off-stage / course-boundary abort (`RBR!0x004984d0` / `0x004984e0`
    /// setting `[school+0x48] = 1`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004984d0, rbr_sse_non4gb:0x004984e0
    pub fn record_retire_boundary_abort(&mut self) {
        self.crashed_or_retired = true;
        if self.failed_reason.is_none() {
            self.failed_reason = Some("LEFT SCHOOL COURSE BOUNDARY".to_string());
        }
    }

    /// Retail `rbr_sse_non4gb:0x004991c0`: records a non-fatal cone brush (`flags & 4 && !(flags & 2)`)
    /// gated by a `10.0 s` cooldown (`[school+0x50]`). Returns `true` when the cooldown accepts the event.
    ///
    /// Provenance: rbr_sse_non4gb:0x004991c0
    pub fn record_non_fatal_cone_hit(&mut self) -> bool {
        if self.non_fatal_cone_cooldown_s > 0.0 {
            return false;
        }
        self.non_fatal_cone_cooldown_s = 10.0;
        true
    }

    /// Drains any distance-triggered DLS instructor voiceover cue clip sequences emitted on the
    /// latest update ticks (`rbr_sse_non4gb:0x004992a0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004992a0
    pub fn take_pending_voiceover_cues(&mut self) -> Vec<Vec<u32>> {
        std::mem::take(&mut self.pending_cue_clips)
    }

    /// Updates scripted Rally School gate criteria each frame from speed, yaw, and handbrake.
    pub fn update(
        &mut self,
        speed_kmh: f32,
        yaw_rate_rad_s: f32,
        handbrake: f32,
        off_track: bool,
        dt: f32,
    ) {
        self.update_with_inputs(
            speed_kmh,
            yaw_rate_rad_s,
            0.0,
            0.0,
            handbrake,
            None,
            off_track,
            dt,
        );
    }

    /// Updates scripted Rally School gate criteria with footbrake, handbrake, and driveline
    /// distance telemetry.
    #[allow(clippy::too_many_arguments)]
    pub fn update_with_telemetry(
        &mut self,
        speed_kmh: f32,
        yaw_rate_rad_s: f32,
        brake: f32,
        handbrake: f32,
        driveline_dist_m: Option<f32>,
        off_track: bool,
        dt: f32,
    ) {
        self.update_with_inputs(
            speed_kmh,
            yaw_rate_rad_s,
            0.0,
            brake,
            handbrake,
            driveline_dist_m,
            off_track,
            dt,
        );
    }

    /// Updates scripted Rally School gate & speed-zone criteria with full control inputs
    /// (`throttle`, `brake`, `handbrake`) and driveline distance, matching retail `RBR!0x00498bb0`
    /// (`> 0.04` control gates: types `1/6` brake, `2/7` throttle, `3/8` handbrake only),
    /// `RBR!0x00498e10` (`<= 1.0 km/h` stop gates: types `4/5`), and `RBR!0x00497dd0` speed windows.
    #[allow(clippy::too_many_arguments)]
    pub fn update_with_inputs(
        &mut self,
        speed_kmh: f32,
        yaw_rate_rad_s: f32,
        throttle: f32,
        brake: f32,
        handbrake: f32,
        driveline_dist_m: Option<f32>,
        off_track: bool,
        dt: f32,
    ) {
        self.update_with_pose_inputs(
            speed_kmh,
            yaw_rate_rad_s,
            throttle,
            brake,
            handbrake,
            driveline_dist_m,
            None,
            off_track,
            dt,
        );
    }

    /// Updates scripted Rally School gate & speed-zone criteria with full control inputs,
    /// driveline distance, and optional 3D car-to-spline offset (`spline_pos - car_pos`,
    /// physics metres).
    ///
    /// For yard-parking lessons (`B1` idx 0 / `track-81_M` and `A5` idx 10 / `track-85_M`),
    /// enforces retail `RBR!0x00499033..0x004990c9` + `0x00497b10`: a type-4 stop is accepted
    /// strictly when `speed_kmh <= 1.0` AND `max(|dx|, |dy|, |dz|) < 2.0` (strictly `< 2.0 m`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00497b10, rbr_sse_non4gb:0x00498bb0, rbr_sse_non4gb:0x00498e10, rbr_sse_non4gb:0x00499033
    #[allow(clippy::too_many_arguments)]
    pub fn update_with_pose_inputs(
        &mut self,
        speed_kmh: f32,
        yaw_rate_rad_s: f32,
        throttle: f32,
        brake: f32,
        handbrake: f32,
        driveline_dist_m: Option<f32>,
        spline_offset_phys: Option<[f32; 3]>,
        off_track: bool,
        dt: f32,
    ) {
        let speed_kmh = if speed_kmh.is_finite() {
            speed_kmh.max(0.0)
        } else {
            0.0
        };
        let yaw_rate_rad_s = if yaw_rate_rad_s.is_finite() {
            yaw_rate_rad_s
        } else {
            0.0
        };
        let throttle = if throttle.is_finite() {
            throttle.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let brake = if brake.is_finite() {
            brake.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let handbrake = if handbrake.is_finite() {
            handbrake.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        self.non_fatal_cone_cooldown_s = (self.non_fatal_cone_cooldown_s - dt).max(0.0);

        // Retail `RBR!0x00499033..0x004990c9` + `0x00497b10`: initializes `offset_linf = 0.0` and
        // computes L-infinity norm strictly `< 2.0 m` ONLY for B1 (idx 0) and A5 (idx 10); for all
        // other lessons with type-4 stop gates (`B3`, `A6`), `2.0 > 0.0` holds unconditionally.
        let yard_stop_position_ok = if self.requires_yard_stop_linf_2m {
            spline_offset_phys.is_some_and(|[dx, dy, dz]| {
                dx.is_finite()
                    && dy.is_finite()
                    && dz.is_finite()
                    && dx.abs().max(dy.abs()).max(dz.abs()) < 2.0
            })
        } else {
            true
        };

        self.peak_speed_kmh = self.peak_speed_kmh.max(speed_kmh);
        self.peak_yaw_rate_rad_s = self.peak_yaw_rate_rad_s.max(yaw_rate_rad_s.abs());
        if self.peak_speed_kmh >= self.target_min_speed_kmh {
            self.reached_target_speed = true;
        }
        if handbrake > 0.35 && speed_kmh > 20.0 {
            self.used_handbrake = true;
        }
        // Retail `0x00498c2b` type-3 gates strictly check control `+8` (RPL byte 6 = handbrake > 0.04).
        if handbrake > 0.04 {
            self.used_braking_control = true;
        }

        if let Some(d) = driveline_dist_m
            && d.is_finite()
        {
            self.saw_driveline_distance = true;
            let prev_d = self.prev_dist_m.unwrap_or(d);

            if let Some(ex) = &self.exercise {
                let mut type3_idx = 0usize;
                for (gi, g) in ex.gates.iter().enumerate() {
                    let is_req_type3 = g.gate_type == 3 && (g.flags & 0x4) == 0;
                    // Exact retail control & speed predicates (`0x00498bb0` & `0x00498e10`):
                    // types 1/6 -> brake (+0x4), types 2/7 -> throttle (+0x0),
                    // types 3/8 -> handbrake (+0x8, ONLY handbrake!),
                    // type 4 -> speed <= 1 km/h AND (L-inf < 2.0 m on B1/A5, else unconditional),
                    // type 5 -> speed <= 1 km/h.
                    let triggered = match g.gate_type {
                        1 | 6 => brake > 0.04,
                        2 | 7 => throttle > 0.04,
                        3 | 8 => handbrake > 0.04,
                        4 => speed_kmh <= 1.0 && yard_stop_position_ok,
                        5 => speed_kmh <= 1.0,
                        _ => false,
                    };
                    // Retail `E19FltSub::WindowHit` (`RBR!0x00497f90`): latch strictly on the first
                    // non-zero trigger (`self.gate_grades[gi] == 0`) so holding brake/handbrake
                    // early cannot upgrade Bronze -> Silver -> Gold across later ticks.
                    if triggered && self.gate_grades[gi] == 0 {
                        let grade = eval_retail_gate_grade(g, d);
                        if grade > 0 {
                            self.gate_grades[gi] = grade;
                            if (g.gate_type == 4 || g.gate_type == 5) && (g.flags & 0x4) == 0 {
                                self.brake_stop_completed = true;
                            }
                            if is_req_type3 && type3_idx < self.braking_gates_hit.len() {
                                self.braking_gates_hit[type3_idx] = true;
                            }
                        }
                    }
                    if is_req_type3 {
                        type3_idx += 1;
                    }
                }

                // Retail speed-zone check (`RBR!0x00498ea3` -> `0x00497dd0`): check min/max
                // window only while `d` is inside `[z.start_m, z.end_m]`, or once if a single
                // forward step jumped completely over a narrow unvisited zone (`prev_d < start`
                // and `d > end`). Braking after exiting `z.end_m` must never fail the zone!
                for (zi, z) in ex.speed_zones.iter().enumerate() {
                    let in_zone = d >= z.start_m && d <= z.end_m;
                    let jumped_over_zone =
                        !self.zone_visited[zi] && prev_d < z.start_m && d > z.end_m;
                    if in_zone || jumped_over_zone {
                        self.zone_visited[zi] = true;
                        if z.min_speed_kmh > 0.0
                            && z.max_speed_kmh > 0.0
                            && self.zone_status[zi] == 0
                        {
                            if speed_kmh < z.min_speed_kmh {
                                self.zone_status[zi] = -1;
                            } else if speed_kmh > z.max_speed_kmh {
                                self.zone_status[zi] = 1;
                            }
                        }
                        // Retail `0x00498e10` live speed-zone coaching diagnostic (once per zone;
                        // retail `CIncidentSnd` is dead so this updates telemetry/HUD only).
                        if !self.zone_coaching_fired.get(zi).copied().unwrap_or(true) {
                            let coaching = if z.min_speed_kmh > 0.0 && z.max_speed_kmh > 0.0 {
                                if speed_kmh > z.max_speed_kmh + 10.0 {
                                    SchoolSpeedCoachingKind::VeryFast
                                } else if speed_kmh > z.max_speed_kmh - 5.0 {
                                    SchoolSpeedCoachingKind::Fast
                                } else if speed_kmh < z.min_speed_kmh - 10.0 {
                                    SchoolSpeedCoachingKind::VerySlow
                                } else if speed_kmh < z.min_speed_kmh + 5.0 {
                                    SchoolSpeedCoachingKind::Slow
                                } else {
                                    SchoolSpeedCoachingKind::None
                                }
                            } else {
                                let delta = speed_kmh - z.target_speed_kmh;
                                if delta < -50.0 {
                                    SchoolSpeedCoachingKind::VerySlow
                                } else if delta < -25.0 {
                                    SchoolSpeedCoachingKind::Slow
                                } else if delta > 50.0 {
                                    SchoolSpeedCoachingKind::VeryFast
                                } else if delta > 25.0 {
                                    SchoolSpeedCoachingKind::Fast
                                } else {
                                    SchoolSpeedCoachingKind::None
                                }
                            };
                            if coaching != SchoolSpeedCoachingKind::None {
                                self.zone_coaching_fired[zi] = true;
                                self.last_speed_coaching = coaching;
                            }
                        }
                    }
                }
            }
            // Retail `0x004992a0`: emit authored DLS 3rd-array instructor voiceover cues
            // strictly in ascending distance order (breaking early when `d < cue.distance_m`,
            // deduplicated via 32-bit `fired_cue_mask` `[school+0x40]`).
            for (ci, cue) in self.instructor_cues.iter().enumerate().take(32) {
                if d < cue.distance_m {
                    break;
                }
                let bit = 1u32 << ci;
                if (self.fired_cue_mask & bit) == 0 {
                    self.fired_cue_mask |= bit;
                    if !cue.clip_ids.is_empty() {
                        self.pending_cue_clips.push(cue.clip_ids.clone());
                    }
                }
            }
            self.prev_dist_m = Some(d);
        } else if self.requires_brake_stop
            && self.reached_target_speed
            && !self.brake_stop_completed
            && speed_kmh <= 1.0
        {
            self.brake_stop_completed = true;
        }

        // Retail `CSchoolExercise` (`RBR!0x004982e0`, `0x004984d0`/`0x004984e0`) has NO synthetic
        // driveline lateral-offset failure timer; `[school+0x48]` is set only by off-stage/retire
        // boundary events (`record_retire_boundary_abort`). Keep tracking `off_track_time_s` for
        // telemetry/HUD diagnostics only.
        if off_track {
            self.off_track_time_s += dt;
        }
    }

    /// Concise live HUD prompt describing the active scripted exercise goal.
    #[must_use]
    pub fn hud_objective_prompt(&self) -> String {
        if let Some(fail) = &self.failed_reason {
            return format!("SCHOOL [{}] FAIL: {fail}", self.lesson_code);
        }
        if let Some(ex) = &self.exercise {
            for (zi, z) in ex.speed_zones.iter().enumerate() {
                if self.zone_status[zi] < 0 {
                    return format!(
                        "SCHOOL [{}] FAIL: BELOW {:.0} KM/H SPEED WINDOW",
                        self.lesson_code, z.min_speed_kmh
                    );
                }
                if self.zone_status[zi] > 0 {
                    return format!(
                        "SCHOOL [{}] FAIL: ABOVE {:.0} KM/H SPEED WINDOW",
                        self.lesson_code, z.max_speed_kmh
                    );
                }
            }
        }
        if self
            .exercise
            .as_ref()
            .is_none_or(|ex| ex.speed_zones.iter().any(|z| z.min_speed_kmh > 0.0))
            && !self.reached_target_speed
        {
            return format!(
                "SCHOOL [{}]: REACH {:.0} KM/H (PEAK {:.0})",
                self.lesson_code, self.target_min_speed_kmh, self.peak_speed_kmh
            );
        }
        if self.requires_handbrake && !self.used_handbrake {
            return format!(
                "SCHOOL [{}]: EXECUTE HANDBRAKE TURN [SPACE]",
                self.lesson_code
            );
        }
        if self.requires_brake_stop && !self.brake_stop_completed {
            return format!(
                "SCHOOL [{}]: BRAKE TO FULL STOP (<=1 KM/H) IN STOP ZONE",
                self.lesson_code
            );
        }
        if !self.braking_gates_m.is_empty() {
            if self.saw_driveline_distance {
                let hit = self.braking_gates_hit.iter().filter(|&&h| h).count();
                if hit < self.braking_gates_m.len() {
                    return format!(
                        "SCHOOL [{}]: HANDBRAKE AT GATES ({hit}/{})",
                        self.lesson_code,
                        self.braking_gates_m.len()
                    );
                }
            } else if !self.used_braking_control {
                return format!(
                    "SCHOOL [{}]: EXECUTE HANDBRAKE CONTROL [SPACE]",
                    self.lesson_code
                );
            }
        }
        format!(
            "SCHOOL [{}]: OBJECTIVE MET - PUSH TO FINISH!",
            self.lesson_code
        )
    }

    /// Returns `true` when an authored type-4 stop gate has been accepted (`RBR!0x00498e10` ->
    /// `0x00499110`), signaling that the Rally School exercise should emit its finish event
    /// immediately at the current stage clock rather than waiting for the generic finish marker.
    ///
    /// Provenance: rbr_sse_non4gb:0x00498e10, rbr_sse_non4gb:0x00499110
    #[must_use]
    pub fn triggered_finish_event(&self) -> bool {
        if let Some(ex) = &self.exercise {
            if !self.saw_driveline_distance {
                return false;
            }
            for (gi, g) in ex.gates.iter().enumerate() {
                if g.gate_type != 4 {
                    continue;
                }
                let raw = self.gate_grades.get(gi).copied().unwrap_or(0);
                let accepted = if (g.flags & 0x4) != 0 {
                    raw == 0
                } else {
                    raw > 0
                };
                if accepted {
                    return true;
                }
            }
            false
        } else {
            self.requires_brake_stop && self.brake_stop_completed
        }
    }

    /// Evaluates whether all scripted gate & speed-window criteria were satisfied (non-time
    /// portion of `RBR!0x004982e0`).
    pub fn evaluate_pass(&self) -> Result<(), String> {
        self.evaluate_gates_and_zones().map(|_| ())
    }

    /// Evaluates the complete retail Rally School award grade (`RBR!0x004982e0` + `0x005a20b3`),
    /// combining per-gate grades (including prohibition gates), speed-window checks (`0x00497dd0`),
    /// and authored `.dls` exercise time thresholds (`[t0, t1, t2]`).
    ///
    /// Returns `Ok(SchoolMedal::{Gold,Silver,Bronze})` on pass (`grade 1..=4`) or `Err(reason)`
    /// on failure (`grade 0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004982e0, rbr_sse_non4gb:0x005a20b3
    pub fn evaluate_exercise_grade(
        &self,
        elapsed_time_s: f32,
        lesson: &RallySchoolLesson,
    ) -> Result<SchoolMedal, String> {
        // Exact `RBR!0x00498354..0x004983a9` (`R2-A4-1`): untimed exercises (`B1`, `B6`, `A5`,
        // where `[t0, t1, t2] == [0, 0, 0]`) skip time comparison completely, allowing
        // `elapsed_time_s == 0.0` when `[CHUD+0x144]` stays paused on `B1` (`track-81_M`) /
        // `A5` (`track-85_M`). Timed exercises still reject `<= 0.0`, and all reject `< 0.0`/NaN.
        let untimed_exercise = lesson.code == "B6"
            || self.exercise.as_ref().map_or_else(
                || lesson.is_untimed(),
                |ex| !ex.time_thresholds_s.iter().all(|&t| t.is_finite() && t > 0.0),
            );
        if !elapsed_time_s.is_finite()
            || elapsed_time_s < 0.0
            || (!untimed_exercise && elapsed_time_s == 0.0)
        {
            return Err("INVALID RUN TIME".to_string());
        }
        // Retail `RBR!0x0056999e..0x005699ac` (`CGameModeExt::AdvanceSchoolLessonStateMachine`):
        // B6 (Forest Experience, `lesson_idx == 5`) unconditionally awards Perfect/Gold (4).
        if lesson.code == "B6" {
            return Ok(SchoolMedal::Gold);
        }
        let mut grade = self.evaluate_gates_and_zones()?;

        // Retail time-threshold grading (`RBR!0x00498354..0x004983ab`):
        // if an exercise block is present:
        //   if all 3 authored thresholds > 0:
        //     elapsed > t2 || elapsed > t1 => grade 0 (FAIL)
        //     elapsed > t0                 => grade 3 (Silver)
        //     elapsed <= t0                => grade 4 (Gold)
        //   else (untimed exercise such as B1/B2/A1 with `[0, 0, 0]`):
        //     time_grade = 4 (jumps straight to `0x004983a6: mov eax, 4`).
        let time_grade = if let Some(ex) = &self.exercise {
            if ex.time_thresholds_s.iter().all(|&t| t.is_finite() && t > 0.0) {
                let [t0, t1, t2] = ex.time_thresholds_s;
                if elapsed_time_s > t2 || elapsed_time_s > t1 {
                    return Err(format!(
                        "OVER EXERCISE TIME LIMIT ({elapsed_time_s:.2}S > {t1:.1}S)"
                    ));
                } else if elapsed_time_s > t0 {
                    3u8
                } else {
                    4u8
                }
            } else {
                4u8
            }
        } else if (lesson.gold_time_s <= 0.0 && lesson.silver_time_s <= 0.0)
            || elapsed_time_s <= lesson.gold_time_s
        {
            4u8
        } else if elapsed_time_s <= lesson.silver_time_s {
            3u8
        } else {
            return Err(format!(
                "OVER TARGET TIME ({elapsed_time_s:.2}S > {:.1}S)",
                lesson.silver_time_s
            ));
        };

        grade = grade.min(time_grade);
        // Retail `CReplayManager::SeverityMax` (`RBR!0x00498240`): caps medal grade by maximum
        // car damage severity on all lessons except `B5` (idx 4) and `A12` (idx 16):
        // `0..=1 -> Gold (4)`, `2 -> Silver (3)`, `3..=5 -> Bronze (2)`.
        if lesson.code != "B5" && lesson.code != "A12" {
            let dmg_cap = match self.max_damage_severity {
                0 | 1 => 4u8,
                2 => 3u8,
                _ => 2u8,
            };
            grade = grade.min(dmg_cap);
        }
        match grade {
            0 => Err("EXERCISE OBJECTIVE NOT MET".to_string()),
            1 | 2 => Ok(SchoolMedal::Bronze),
            3 => Ok(SchoolMedal::Silver),
            _ => Ok(SchoolMedal::Gold),
        }
    }

    fn evaluate_gates_and_zones(&self) -> Result<u8, String> {
        if self.hit_obstacle {
            return Err(self
                .failed_reason
                .clone()
                .unwrap_or_else(|| "HIT OBSTACLE / CONE LINE".to_string()));
        }
        if let Some(reason) = &self.failed_reason {
            return Err(reason.clone());
        }

        if self.saw_driveline_distance
            && let Some(ex) = &self.exercise
        {
            let mut grade = 4u8;
            let mut fail_reason: Option<String> = None;

            // 1. Per-gate grades (`RBR!0x00498310..0x00498350`).
            for (gi, g) in ex.gates.iter().enumerate() {
                let raw = self.gate_grades[gi];
                let eff = if (g.flags & 0x4) != 0 {
                    // Prohibition gate: passes (4) iff forbidden input was NOT triggered.
                    if raw == 0 { 4 } else { 0 }
                } else {
                    raw
                };
                if eff == 0 && fail_reason.is_none() {
                    fail_reason = Some(if (g.flags & 0x4) != 0 {
                        "FORBIDDEN CONTROL INPUT IN EXERCISE ZONE".to_string()
                    } else {
                        match g.gate_type {
                            4 | 5 => "CONTROLLED BRAKE STOP (<=1 KM/H) NOT COMPLETED".to_string(),
                            3 => {
                                let hit = self.braking_gates_hit.iter().filter(|&&h| h).count();
                                format!(
                                    "HANDBRAKE GATES NOT COMPLETED ({hit}/{})",
                                    self.braking_gates_m.len().max(1)
                                )
                            }
                            1 => "BRAKE GATE NOT COMPLETED".to_string(),
                            2 => "THROTTLE GATE NOT COMPLETED".to_string(),
                            _ => "EXERCISE GATE NOT COMPLETED".to_string(),
                        }
                    });
                }
                grade = grade.min(eff);
            }

            // 2. Speed-zone windows (`RBR!0x004983b3..0x004983d2`).
            for (zi, z) in ex.speed_zones.iter().enumerate() {
                if self.zone_status[zi] < 0 {
                    grade = 0;
                    fail_reason = Some(format!(
                        "BELOW AUTHORED SPEED WINDOW ({:.0} KM/H)",
                        z.min_speed_kmh
                    ));
                    break;
                }
                if self.zone_status[zi] > 0 {
                    grade = 0;
                    fail_reason = Some(format!(
                        "EXCEEDED AUTHORED SPEED WINDOW ({:.0} KM/H)",
                        z.max_speed_kmh
                    ));
                    break;
                }
                // Retail `RBR!0x004983c0..0x004983d2` (`A4-O1-9`): fails a speed zone ONLY when
                // `zone_status == 1 || zone_status == -1` (never a synthetic unvisited peak-speed floor).
            }

            // Retail `RBR!0x004982e0` starts at grade 4 and applies ONLY authored gates,
            // speed zones, and time thresholds — time-only exercises with `gates.is_empty() &&
            // speed_zones.is_empty()` (e.g. A9 `track-88_M`, A10 `track-89_M`, B5, A12) must
            // NEVER enforce a synthetic minimum peak-speed floor.
            return if grade == 0 {
                Err(fail_reason.unwrap_or_else(|| "EXERCISE OBJECTIVE NOT MET".to_string()))
            } else {
                Ok(grade)
            };
        }

        // Legacy / distance-free fallback (`update()` without driveline position).
        if !self.reached_target_speed {
            return Err(format!(
                "BELOW TARGET SPEED ({:.0}/{:.0} KM/H)",
                self.peak_speed_kmh, self.target_min_speed_kmh
            ));
        }
        if self.requires_handbrake && !self.used_handbrake {
            return Err("HANDBRAKE TECHNIQUE NOT EXECUTED".to_string());
        }
        if self.requires_brake_stop && !self.brake_stop_completed {
            return Err("CONTROLLED BRAKE STOP (<=1 KM/H) NOT COMPLETED".to_string());
        }
        if !self.braking_gates_m.is_empty() && !self.used_braking_control {
            return Err("HANDBRAKE GATES NOT EXECUTED".to_string());
        }
        Ok(4)
    }

    /// Retail `CSchoolResultsUI` per-gate scorecard rows (`rbr_sse_non4gb:0x00497e70`, `0x004980a0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00497e70, rbr_sse_non4gb:0x004980a0, rbr_sse_non4gb:0x0059e360
    #[must_use]
    pub fn gate_score_rows(&self, current_dist_m: Option<f32>) -> Vec<SchoolGateScoreRow> {
        let Some(ex) = &self.exercise else {
            return Vec::new();
        };
        let mut rows = Vec::with_capacity(ex.gates.len());
        for (gi, g) in ex.gates.iter().enumerate() {
            let (label_key, default_label) = match g.gate_type {
                1 => ("APLBRAKES", "Apply Brakes"),
                2 => ("APLTHROT", "Apply Throttle"),
                3 => ("APLHB", "Apply Handbrake"),
                4 => ("STOP", "Stop"),
                5 => ("HALT", "Halt"),
                6 => ("NOBRAKES", "Don't use your brakes."),
                7 => ("NOTHROT", "No Throttle"),
                8 => ("NOHB", "No Handbrake"),
                _ => ("NONE", "Gate"),
            };
            let is_forbidden = (g.flags & 0x4) != 0 || matches!(g.gate_type, 6..=8);
            let raw = self.gate_grades.get(gi).copied().unwrap_or(0);
            let status = if let Some(d) = current_dist_m {
                let outer = g.thresholds_m[2].max(g.thresholds_m[0]);
                if d < g.distance_m - outer {
                    SchoolCriterionStatus::Pending
                } else if d <= g.distance_m + outer && raw == 0 {
                    SchoolCriterionStatus::Active
                } else {
                    Self::classify_gate_status(raw, is_forbidden)
                }
            } else {
                Self::classify_gate_status(raw, is_forbidden)
            };
            rows.push(SchoolGateScoreRow {
                gate_type: g.gate_type,
                label_key,
                default_label,
                status,
                is_forbidden_input: is_forbidden,
            });
        }
        rows
    }

    const fn classify_gate_status(raw_grade: u8, is_forbidden: bool) -> SchoolCriterionStatus {
        if is_forbidden {
            if raw_grade == 0 {
                SchoolCriterionStatus::Perfect
            } else {
                SchoolCriterionStatus::Failed
            }
        } else {
            match raw_grade {
                0 => SchoolCriterionStatus::Failed,
                1 => SchoolCriterionStatus::Early,
                2 => SchoolCriterionStatus::Late,
                3 => SchoolCriterionStatus::Pass,
                _ => SchoolCriterionStatus::Perfect,
            }
        }
    }

    /// Retail `CSchoolResultsUI` per-speed-zone scorecard rows (`rbr_sse_non4gb:0x005a11b0`,
    /// `0x00497da0`: only bounded zones with `min_speed_kmh > 0 && max_speed_kmh > 0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005a11b0, rbr_sse_non4gb:0x00497da0
    #[must_use]
    pub fn speed_zone_score_rows(
        &self,
        current_dist_m: Option<f32>,
        current_speed_kmh: f32,
    ) -> Vec<SchoolSpeedZoneScoreRow> {
        let Some(ex) = &self.exercise else {
            return Vec::new();
        };
        let mut rows = Vec::new();
        for (zi, z) in ex.speed_zones.iter().enumerate() {
            if !(z.min_speed_kmh > 0.0 && z.max_speed_kmh > 0.0) {
                continue;
            }
            let st = self.zone_status.get(zi).copied().unwrap_or(0);
            let status = if let Some(d) = current_dist_m {
                if d < z.start_m {
                    SchoolCriterionStatus::Pending
                } else if d <= z.end_m && st == 0 {
                    // Exact `RBR!0x005a1232..0x005a132d` (`CSchoolResultsUI`, `A4-O3-2`): piecewise
                    // split around `target_speed_kmh` (`[0.0, 0.25) -> Early`, `[0.25, 0.75) -> Pass`,
                    // `[0.75, 1.0] -> Late`, `< 0.0 || > 1.0 -> Failed`).
                    let ratio = if current_speed_kmh < z.target_speed_kmh {
                        let denom = (z.target_speed_kmh - z.min_speed_kmh).max(1e-3);
                        (current_speed_kmh - z.min_speed_kmh) / denom - 0.5
                    } else {
                        let denom = (z.max_speed_kmh - z.target_speed_kmh).max(1e-3);
                        (current_speed_kmh - z.target_speed_kmh) / denom + 0.5
                    };
                    if ratio < 0.0 || ratio > 1.0 {
                        SchoolCriterionStatus::Failed
                    } else if ratio < 0.25 {
                        SchoolCriterionStatus::Early
                    } else if ratio < 0.75 {
                        SchoolCriterionStatus::Pass
                    } else {
                        SchoolCriterionStatus::Late
                    }
                } else if st != 0 {
                    SchoolCriterionStatus::Failed
                } else {
                    SchoolCriterionStatus::Perfect
                }
            } else if st != 0 {
                SchoolCriterionStatus::Failed
            } else {
                SchoolCriterionStatus::Perfect
            };
            rows.push(SchoolSpeedZoneScoreRow {
                target_speed_kmh: z.target_speed_kmh,
                min_speed_kmh: z.min_speed_kmh,
                max_speed_kmh: z.max_speed_kmh,
                status,
            });
        }
        rows
    }

    /// Builds the complete post-exercise Rally School evaluation payload matching retail
    /// `CSchoolResultsUI` (`0x005a0fe0`), `CFailedSchoolExplanationUI` (`0x00542330`: up to 7
    /// deduplicated `bstrings` fault keys + 17-lesson `0x0054280c` OOB table + `FAILHELP` fallback),
    /// `CSchoolAwardUI` (`0x005a0e30`), `CRSEndTrialUI` (`B5/A9/A10`), and `CRSEndRideUI` (`B6/A12`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00542330, rbr_sse_non4gb:0x005a0e30, rbr_sse_non4gb:0x005a0780, rbr_sse_non4gb:0x0059de40
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn build_post_run_report(
        &self,
        lesson_idx: usize,
        elapsed_time_s: f32,
        lesson: &RallySchoolLesson,
        pass_outcome: SchoolPassOutcome,
        retired: bool,
        comment_variant_0_3: u8,
    ) -> SchoolPostRunReport {
        let variant = comment_variant_0_3 & 3;
        let grade_0_4 = if retired {
            0
        } else {
            pass_outcome.new_medal.retail_grade_0_4()
        };
        let old_grade_0_4 = pass_outcome.old_medal.retail_grade_0_4();

        let status_bstrings_key = if old_grade_0_4 == 0 && grade_0_4 == 0 {
            "RS_FAILED"
        } else if old_grade_0_4 == 0 && grade_0_4 > 0 {
            "RS_COMPLETED"
        } else if grade_0_4 == 4 {
            "RS_PERFECT"
        } else if grade_0_4 <= old_grade_0_4 {
            "RS_NIMPROVEMENT"
        } else {
            "RS_IMPROVED"
        };

        const SCOM_FAIL: [&str; 4] = ["SCOM_FAIL1", "SCOM_FAIL2", "SCOM_FAIL3", "SCOM_FAIL4"];
        const SCOM_OK: [&str; 4] = ["SCOM_OK1", "SCOM_OK2", "SCOM_OK3", "SCOM_OK4"];
        const SCOM_PERF: [&str; 4] = ["SCOM_PERF1", "SCOM_PERF2", "SCOM_PERF3", "SCOM_PERF4"];
        let comment_bstrings_key = match grade_0_4 {
            0 => SCOM_FAIL[variant as usize],
            1..=3 => SCOM_OK[variant as usize],
            _ => SCOM_PERF[variant as usize],
        };

        let (target_pass_s, target_perfect_s) = if let Some(ex) = &self.exercise {
            if ex.time_thresholds_s.iter().all(|&t| t.is_finite() && t > 0.0) {
                (Some(ex.time_thresholds_s[1]), Some(ex.time_thresholds_s[0]))
            } else {
                (None, None)
            }
        } else if lesson.gold_time_s > 0.0 && lesson.silver_time_s > 0.0 {
            (Some(lesson.silver_time_s), Some(lesson.gold_time_s))
        } else {
            (None, None)
        };

        // Retail `CFailedSchoolExplanationUI` (`0x00542330..0x00542764`): collect up to 7
        // deduplicated `bstrings` fault keys in exact priority order when `grade_0_4 == 0`.
        let mut failure_keys: Vec<String> = Vec::new();
        fn push_unique(dst: &mut Vec<String>, key: &str) {
            if dst.len() < 7 && !key.is_empty() && !dst.iter().any(|k| k == key) {
                dst.push(key.to_string());
            }
        }

        if grade_0_4 == 0 {
            if let Some(ex) = &self.exercise {
                // 1. Control gates (fail/early/late with DLS override vs `-2` suppress vs `-1` default).
                for (gi, g) in ex.gates.iter().enumerate() {
                    let is_forbidden = (g.flags & 0x4) != 0 || matches!(g.gate_type, 6..=8);
                    let raw = self.gate_grades.get(gi).copied().unwrap_or(0);
                    let status = Self::classify_gate_status(raw, is_forbidden);
                    match status {
                        SchoolCriterionStatus::Failed => {
                            if !g.suppress_fail {
                                if let Some(k) = &g.fail_key {
                                    push_unique(&mut failure_keys, k);
                                } else if let Some(def) = default_gate_fail_key(g.gate_type) {
                                    push_unique(&mut failure_keys, def);
                                }
                            }
                        }
                        SchoolCriterionStatus::Early => {
                            if !g.suppress_early {
                                if let Some(k) = &g.early_key {
                                    push_unique(&mut failure_keys, k);
                                } else if let Some(def) = default_gate_early_key(g.gate_type) {
                                    push_unique(&mut failure_keys, def);
                                }
                            }
                        }
                        SchoolCriterionStatus::Late if !g.suppress_late => {
                            if let Some(k) = &g.late_key {
                                push_unique(&mut failure_keys, k);
                            } else if let Some(def) = default_gate_late_key(g.gate_type) {
                                push_unique(&mut failure_keys, def);
                            }
                        }
                        _ => {}
                    }
                }
                // 2. Speed zones (`fail_state in {-1, +1}`).
                for (zi, z) in ex.speed_zones.iter().enumerate() {
                    if self.zone_status.get(zi).copied().unwrap_or(0) != 0 {
                        if let Some(k) = &z.fail_key {
                            push_unique(&mut failure_keys, k);
                        } else {
                            push_unique(&mut failure_keys, "RS_SPDCHK_F");
                        }
                    }
                }
                // 3. Time limit (`elapsed > t2 -> TIMEFAIL`, else `elapsed > t1 -> TIMEBAD`).
                if ex.time_thresholds_s.iter().all(|&t| t.is_finite() && t > 0.0) {
                    if elapsed_time_s > ex.time_thresholds_s[2] {
                        push_unique(&mut failure_keys, "TIMEFAIL");
                    } else if elapsed_time_s > ex.time_thresholds_s[1] {
                        push_unique(&mut failure_keys, "TIMEBAD");
                    }
                }
            } else if lesson.silver_time_s > 0.0 {
                if lesson.bronze_time_s > 0.0 && elapsed_time_s > lesson.bronze_time_s {
                    push_unique(&mut failure_keys, "TIMEFAIL");
                } else if elapsed_time_s > lesson.silver_time_s {
                    push_unique(&mut failure_keys, "TIMEBAD");
                }
            }
            // 4. Crash / retire (`[school+0x48]`).
            if retired || self.crashed_or_retired {
                push_unique(&mut failure_keys, "CRASHFAIL");
            }
            // 5. Obstacle / OOB (`[school+0x44]` -> 17-lesson table `0x0054280c`).
            if self.hit_obstacle {
                let oob_key = SCHOOL_OOB_FAULT_KEYS
                    .get(lesson_idx)
                    .copied()
                    .unwrap_or("OOBFAIL");
                push_unique(&mut failure_keys, oob_key);
            }
            // 6. Safe fallback `FAILHELP` when 0 specific faults were collected.
            if failure_keys.is_empty() {
                push_unique(&mut failure_keys, "FAILHELP");
            }
        }

        SchoolPostRunReport {
            lesson_idx,
            lesson_code: lesson.code.clone(),
            is_timed_trial: matches!(lesson_idx, 4 | 13 | 14), // B5, A9, A10 (`0x00569b3e`)
            is_end_ride: matches!(lesson_idx, 5 | 16),         // B6, A12 (`0x00569b3e`)
            gate_rows: self.gate_score_rows(None),
            speed_zone_rows: self.speed_zone_score_rows(None, 0.0),
            time_s: elapsed_time_s,
            target_pass_s,
            target_perfect_s,
            grade_0_4,
            old_grade_0_4,
            comment_variant_0_3: variant,
            comment_bstrings_key,
            status_bstrings_key,
            failure_keys,
            unlocked_lesson_idx: pass_outcome.unlocked_lesson_idx,
            unlocked_stage_id: pass_outcome.unlocked_stage_id,
            unlocked_car_slot: pass_outcome.unlocked_car_slot,
            awarded_diploma: pass_outcome.awarded_diploma,
        }
    }
}

const fn default_gate_fail_key(gate_type: u32) -> Option<&'static str> {
    match gate_type {
        1 => Some("BRKFAIL"),
        2 => Some("THRFAIL"),
        3 => Some("HBFAIL"),
        4 => Some("STOPFAIL"),
        5 => Some("HALTFAIL"),
        6 => Some("NOBRKFAIL"),
        7 => Some("NOTHRFAIL"),
        8 => Some("NOHBFAIL"),
        _ => None,
    }
}

const fn default_gate_early_key(gate_type: u32) -> Option<&'static str> {
    match gate_type {
        1 => Some("BRKEARLY"),
        2 => Some("THREARLY"),
        3 => Some("HBEARLY"),
        4 => Some("STOPEARLY"),
        5 => Some("HALTEARLY"),
        _ => None,
    }
}

const fn default_gate_late_key(gate_type: u32) -> Option<&'static str> {
    match gate_type {
        1 => Some("BRKLATE"),
        2 => Some("THRLATE"),
        3 => Some("HBLATE"),
        4 => Some("STOPLATE"),
        5 => Some("HALTLATE"),
        _ => None,
    }
}

/// Evaluates retail `RBR!0x00497f90` (`WindowHit`) + `0x004986a0` radial distance grade (`0..=4`)
/// for one school gate, enforcing one-sided rejection (`flags & 1` before center, `flags & 2` at/past
/// center) outside `thresholds_m[0]`.
fn eval_retail_gate_grade(gate: &DlsSchoolGate, cur_dist_m: f32) -> u8 {
    let diff = cur_dist_m - gate.distance_m;
    let abs_diff = diff.abs();
    if abs_diff <= gate.thresholds_m[0] {
        return 4;
    }
    if (diff < 0.0 && (gate.flags & 0x1) != 0) || (diff >= 0.0 && (gate.flags & 0x2) != 0) {
        return 0;
    }
    if abs_diff <= gate.thresholds_m[1] && gate.grade_tiers >= 2 {
        3
    } else if abs_diff <= gate.thresholds_m[2] && gate.grade_tiers >= 3 {
        if diff < 0.0 { 1 } else { 2 }
    } else {
        0
    }
}

/// Exact retail `CReplayManager::SeverityMax` (`RBR!0x00498240..0x004982b3` -> `0x004f2b40`,
/// `A4-O4-6`): scans all registered `0..256` `NRepair` damage evaluators via
/// [`rbr_physics::VehicleDamageState::part_severity_tier`], skipping unregistered `pid 53`
/// (headlights, absent from retail `0x004f22b0`).
fn vehicle_damage_severity_max(damage: &rbr_physics::VehicleDamageState) -> u8 {
    (0i32..256)
        .filter(|&pid| pid != 53)
        .map(|pid| damage.part_severity_tier(pid))
        .max()
        .unwrap_or(0)
}

#[allow(clippy::too_many_arguments)]
fn default_gate_full(
    gate_type: u32,
    grade_tiers: u32,
    distance_m: f32,
    thresholds_m: [f32; 3],
    flags: u32,
    fail_key: Option<&str>,
    early_key: Option<&str>,
    late_key: Option<&str>,
    suppress_fail: bool,
    suppress_early: bool,
    suppress_late: bool,
) -> DlsSchoolGate {
    DlsSchoolGate {
        gate_type,
        grade_tiers,
        distance_m,
        thresholds_m,
        flags,
        fail_key: fail_key.map(str::to_string),
        early_key: early_key.map(str::to_string),
        late_key: late_key.map(str::to_string),
        suppress_fail,
        suppress_early,
        suppress_late,
    }
}

fn default_zone_full(
    target_speed_kmh: f32,
    start_m: f32,
    end_m: f32,
    min_speed_kmh: f32,
    max_speed_kmh: f32,
    fail_key: Option<&str>,
) -> DlsSchoolSpeedZone {
    DlsSchoolSpeedZone {
        target_speed_kmh,
        start_m,
        end_m,
        min_speed_kmh,
        max_speed_kmh,
        fail_key: fail_key.map(str::to_string),
    }
}

/// Authored `.dls` exercise defaults mirroring ALL 17 shipped Rally School `Maps/track-*_M.dls`
/// files (`RBR!0x005657f0`, `0x00498840`, `A4-O4-5`) when `for_lesson` is called without a `.dls`.
fn default_school_exercise(code: &str) -> Option<DlsSchoolExercise> {
    match code {
        "B1" => Some(DlsSchoolExercise {
            gates: vec![default_gate_full(
                4, 1, 24.9954, [7.0, 12.0, 17.0], 0x1, None, None, None, true, true, true,
            )],
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [0.0, 0.0, 0.0],
        }),
        "B2" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: vec![
                default_zone_full(50.0, 69.7277, 707.5277, 15.0, 90.0, Some("RS_SPDCHK_F")),
                default_zone_full(20.0, 790.3277, 801.7277, 0.0, 40.0, None),
            ],
            instructor_cues: Vec::new(),
            time_thresholds_s: [70.0, 90.0, 105.0],
        }),
        "B3" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(6, 1, 79.9044, [36.4, 41.4, 46.4], 0x4, Some("RS_NOBRAKES_F"), None, None, false, true, true),
                default_gate_full(8, 1, 84.5337, [36.4, 41.4, 46.4], 0x4, Some("RS_NOBRAKES_F"), None, None, false, true, true),
                default_gate_full(4, 3, 160.392, [18.1, 28.1, 34.1], 0x1, Some("RS_STOPEND_F"), None, Some("RS_STOPEND_L"), false, true, false),
            ],
            speed_zones: vec![default_zone_full(100.0, 113.3143, 115.9143, 87.0, 130.0, Some("RS_SPDCHKBRK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [9.0, 10.0, 11.0],
        }),
        "B4" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: vec![
                default_zone_full(70.0, 233.9011, 234.9011, 40.0, 100.0, Some("RS_SPDCHK_F")),
                default_zone_full(100.0, 329.481, 333.481, 60.0, 130.0, Some("RS_SPDCHK_F")),
                default_zone_full(80.0, 390.5411, 395.5411, 60.0, 110.0, Some("RS_SPDCHK_F")),
            ],
            instructor_cues: Vec::new(),
            time_thresholds_s: [25.0, 30.0, 40.0],
        }),
        "B5" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [90.0, 100.0, 110.0],
        }),
        "B6" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [0.0, 0.0, 0.0],
        }),
        "A1" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(3, 3, 44.5523, [13.6, 20.4, 26.6], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 97.4242, [10.7, 18.1, 25.0], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 149.409, [15.6, 21.0, 25.8], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 185.8091, [10.7, 16.4, 20.5], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
            ],
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [17.0, 19.0, 20.0],
        }),
        "A2" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(8, 1, 200.0564, [35.7, 40.7, 45.7], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true),
                default_gate_full(1, 1, 216.2164, [25.9, 30.9, 35.9], 0x0, Some("RS_BRAKES_F"), None, None, false, true, true),
                default_gate_full(2, 1, 220.4564, [35.2, 40.2, 45.2], 0x0, Some("RS_THROTTLE_F"), None, None, false, true, true),
            ],
            speed_zones: vec![default_zone_full(110.0, 162.0564, 165.4564, 90.0, 120.0, Some("RS_SPDCHK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [13.0, 17.0, 20.0],
        }),
        "A3" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(7, 1, 197.8964, [4.5, 9.5, 14.5], 0x4, Some("RS_NOTHROTTLE_F"), None, None, false, true, true),
                default_gate_full(8, 1, 209.1564, [39.7, 44.7, 49.7], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true),
                default_gate_full(6, 1, 226.4364, [30.3, 35.3, 40.3], 0x4, Some("RS_NOBRAKES2_F"), None, None, false, true, true),
            ],
            speed_zones: vec![default_zone_full(100.0, 174.1564, 178.7564, 85.0, 115.0, Some("RS_SPDCHK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [12.0, 15.0, 18.0],
        }),
        "A4" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(8, 1, 97.2299, [37.4, 42.4, 47.4], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true),
                default_gate_full(8, 1, 174.5899, [37.4, 42.4, 47.4], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true),
            ],
            speed_zones: vec![default_zone_full(60.0, 45.7551, 49.3551, 40.0, 85.0, Some("RS_SPDCHK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [13.0, 15.0, 17.0],
        }),
        "A5" => Some(DlsSchoolExercise {
            gates: vec![default_gate_full(
                4, 1, 27.5385, [7.3, 12.3, 17.3], 0x1, None, None, None, true, true, true,
            )],
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [0.0, 0.0, 0.0],
        }),
        "A6" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(6, 1, 89.1905, [34.1, 39.1, 44.1], 0x4, Some("RS_NOBRAKES_F"), None, None, false, true, true),
                default_gate_full(8, 1, 95.9305, [32.3, 37.3, 42.3], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true),
                default_gate_full(4, 3, 164.6757, [11.3, 20.5, 26.7], 0x1, Some("RS_STOPEND_F"), None, Some("RS_STOPEND_L"), false, true, false),
            ],
            speed_zones: vec![default_zone_full(100.0, 122.7755, 124.5755, 90.0, 130.0, Some("RS_SPDCHKBRK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [9.0, 10.0, 11.0],
        }),
        "A8" => Some(DlsSchoolExercise {
            gates: vec![
                default_gate_full(3, 3, 38.0267, [9.3, 15.4, 19.4], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 78.4011, [9.2, 15.0, 19.1], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 121.6411, [8.7, 13.9, 19.4], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
                default_gate_full(3, 3, 148.8111, [9.5, 14.3, 20.4], 0x0, Some("RS_HANDBRK_F"), None, None, false, true, true),
            ],
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [13.0, 15.0, 18.0],
        }),
        "A9" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [35.0, 40.0, 50.0],
        }),
        "A10" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [35.0, 40.0, 50.0],
        }),
        "A11" => Some(DlsSchoolExercise {
            gates: vec![default_gate_full(
                8, 1, 133.0285, [27.5, 32.5, 37.5], 0x4, Some("RS_NOHANDBRK_F"), None, None, false, true, true,
            )],
            speed_zones: vec![default_zone_full(80.0, 102.2685, 107.6685, 50.0, 110.0, Some("RS_SPDCHK_F"))],
            instructor_cues: Vec::new(),
            time_thresholds_s: [11.0, 13.0, 15.0],
        }),
        "A12" => Some(DlsSchoolExercise {
            gates: Vec::new(),
            speed_zones: Vec::new(),
            instructor_cues: Vec::new(),
            time_thresholds_s: [80.0, 84.0, 88.0],
        }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grades_school_lessons_and_persists_medals() {
        let mut school = RallySchoolCurriculum::build(None);
        assert_eq!(school.lessons.len(), 17);
        assert_eq!(school.lessons[0].code, "B1");
        // A4-O4-5: B1 is untimed `[0, 0, 0]` (passing -> Gold); B2 is `[70, 90, 105]` (<=70 Gold, <=90 Silver, >90 Fail).
        assert_eq!(school.lessons[0].record_attempt(35.0), SchoolMedal::Gold);
        assert_eq!(school.lessons[1].code, "B2");
        assert_eq!(school.lessons[1].record_attempt(95.0), SchoolMedal::None);
        assert_eq!(school.lessons[1].record_attempt(80.0), SchoolMedal::Silver);
        assert_eq!(school.lessons[1].record_attempt(69.5), SchoolMedal::Gold);
        assert_eq!(school.lessons[1].medal, SchoolMedal::Gold);

        // Scripted A1 handbrake lesson trigger evaluation.
        let a1 = school.lessons.iter().find(|l| l.code == "A1").unwrap();
        let mut tr = SchoolTriggerSession::for_lesson(a1);
        assert!(tr.requires_handbrake);
        tr.update(82.0, 0.4, 0.0, false, 0.5);
        assert!(tr.evaluate_pass().is_err(), "A1 must fail without handbrake turn");
        tr.update(55.0, 1.4, 1.0, false, 0.5);
        assert!(tr.evaluate_pass().is_ok(), "A1 should pass once speed + handbrake satisfied");

        // A4-O4-5: All 17 lessons resolve an exact `default_school_exercise` with exact `.dls` `[t0, t1, t2]`.
        for lesson in &school.lessons {
            let ex = default_school_exercise(&lesson.code)
                .unwrap_or_else(|| panic!("A4-O4-5: missing default_school_exercise for {}", lesson.code));
            assert_eq!(ex.time_thresholds_s, [lesson.gold_time_s, lesson.silver_time_s, lesson.bronze_time_s]);
        }
        let b2 = &school.lessons[1];
        assert_eq!(default_school_exercise("B2").unwrap().speed_zones.len(), 2);
        assert_eq!(default_school_exercise("B4").unwrap().speed_zones.len(), 3);
        assert_eq!(default_school_exercise("A3").unwrap().gates.len(), 3);
        assert_eq!(default_school_exercise("A11").unwrap().gates.len(), 1);
        let a12 = &school.lessons[16];
        let mut tr_a12 = SchoolTriggerSession::for_lesson(a12);
        tr_a12.saw_driveline_distance = true;
        assert!(tr_a12.evaluate_exercise_grade(86.0, a12).is_err(), "A12 > 84s fails in retail");
        assert_eq!(tr_a12.evaluate_exercise_grade(82.0, a12).unwrap(), SchoolMedal::Silver);
        let mut tr_b2 = SchoolTriggerSession::for_lesson(b2);
        // Pass through B2's 2 authored speed zones (69.7..707.5 m @ 50 km/h, 790.3..801.7 m @ 20 km/h).
        tr_b2.update_with_inputs(50.0, 0.3, 0.4, 0.0, 0.0, Some(100.0), false, 0.5);
        tr_b2.update_with_inputs(20.0, 0.1, 0.1, 0.0, 0.0, Some(795.0), false, 0.5);
        assert_eq!(tr_b2.evaluate_exercise_grade(80.0, b2).unwrap(), SchoolMedal::Silver);

        // A4-O4-6: `vehicle_damage_severity_max` uses exact `VehicleDamageState::part_severity_tier`
        // (`0..256` excluding unregistered `pid 53` headlights).
        let mut dmg = rbr_physics::VehicleDamageState::default();
        dmg.deform_zones[0] = 0.25;
        assert_eq!(vehicle_damage_severity_max(&dmg), 0, "single 0.25 dent is tier 0 in 0x00500680");
        dmg.headlight_damage[0] = 0.90;
        assert_eq!(vehicle_damage_severity_max(&dmg), 0, "unregistered pid 53 headlight is ignored by 0x00498240");
        dmg.starter_intact = false;
        assert_eq!(vehicle_damage_severity_max(&dmg), 4, "broken starter (pid 33) caps grade at tier 4");
    }

    #[test]
    fn school_arp_demo_table_matches_retail_and_loads_all_eleven_recordings() {
        let school = RallySchoolCurriculum::build(None);
        // Exact retail 17-lesson `.arp` demo bitmap from `RBR!0x00565920` / `0x0056594c`.
        let expected_demo_bitmap = [
            false, true, true, true, false, true, true, true, true, true, false, true, true, false,
            false, true, false,
        ];
        let actual_bitmap: Vec<bool> = school.lessons.iter().map(RallySchoolLesson::has_demo_arp).collect();
        assert_eq!(actual_bitmap, expected_demo_bitmap);

        // `B6` (Richard Burns Demo, stage 79) uses `Ghosts/rse5.arp` both as demo and fallback ghost.
        let b6 = &school.lessons[5];
        assert_eq!(b6.code, "B6");
        assert_eq!(b6.stage_id, 79);
        assert!(b6.ghost_rbz_entry.is_none());
        assert_eq!(b6.demo_arp_rbz_entry.as_deref(), Some("Ghosts/rse5.arp"));
        assert!(b6.has_instructor_ghost());

        let game_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !game_root.join("ghosts.rbz").is_file() {
            return;
        }
        let mut loaded_demos = 0usize;
        for lesson in &school.lessons {
            let stage_spec = format!("Maps/track-{}_M", lesson.stage_id);
            let demo = lesson.load_demo_arp_recording(&game_root, &stage_spec);
            if lesson.has_demo_arp() {
                let rec = demo.expect("shipped .arp demo must load");
                assert!(!rec.frames.is_empty(), "{} empty demo", lesson.code);
                assert_eq!(rec.header.car_path, "car-slot-5");
                assert_eq!(rec.header.physics_pack, "slot-5");
                assert!(rec.duration_s() > 7.0, "{} short demo", lesson.code);
                loaded_demos += 1;
            } else {
                assert!(demo.is_none(), "{} should not have .arp demo", lesson.code);
            }
        }
        assert_eq!(loaded_demos, 11);

        let b6_ghost = b6
            .load_instructor_ghost_recording(&game_root, "Maps/track-79_M")
            .expect("B6 instructor ghost falls back to rse5.arp");
        assert_eq!(b6_ghost.frames.len(), 1181);
        assert!((b6_ghost.duration_s() - 94.40).abs() < 0.05);
    }

    #[test]
    fn stage1b1_m12_m13_school_non_b1_a5_stop_gate_and_no_synthetic_offtrack_timer() {
        let school = RallySchoolCurriculum::build(None);
        // M12: `B3` (lesson idx 2, NOT B1/A5) has a type-4 stop gate; retail `RBR!0x00499038..0x004990c9`
        // leaves `offset_linf = 0.0` for non-B1/A5 lessons so stopping inside the gate window passes
        // even when `off_track = true`!
        let b3 = school.lessons.iter().find(|l| l.code == "B3").expect("B3");
        let mut tr_b3 = SchoolTriggerSession::for_lesson(b3);
        let ex_b3 = tr_b3.exercise.clone().expect("B3 must have embedded exercise");
        let stop_gate = ex_b3
            .gates
            .iter()
            .find(|g| g.gate_type == 4)
            .expect("B3 must have a type-4 stop gate");
        let gate_d = stop_gate.distance_m;

        // First drive 5.0 s with `off_track = true` (M13): retail has NO synthetic 4.5 s lateral
        // off-track failure timer (`[school+0x48]` is event-driven only via `0x004984d0`/`0x004984e0`).
        for _ in 0..50 {
            tr_b3.update_with_pose_inputs(
                60.0,
                0.0,
                0.5,
                0.0,
                0.0,
                Some(gate_d - 30.0),
                None,
                true,
                0.1,
            );
        }
        assert!(
            tr_b3.failed_reason.is_none(),
            "M13: driving 5.0 s off-centerline must NOT trigger synthetic 4.5 s failure timer, got {:?}",
            tr_b3.failed_reason
        );

        // Now stop inside B3's type-4 stop gate with `off_track = true` (M12).
        tr_b3.update_with_pose_inputs(
            0.5,
            0.0,
            0.0,
            1.0,
            0.0,
            Some(gate_d),
            None,
            true,
            0.1,
        );
        assert!(
            tr_b3.brake_stop_completed,
            "M12: non-B1/A5 type-4 stop gate (B3) must complete at speed<=1 km/h regardless of off_track"
        );
    }

    #[test]
    fn bundle2_school_dls_cues_scorecard_failure_explanation_and_progression_unlocks() {
        let mut school = RallySchoolCurriculum::build(None);

        // 1. Distance-triggered DLS cue emission (`0x004992a0`): ascending order, early break,
        //    32-bit bitmask dedup, and 10 s non-fatal cone cooldown (`0x004991c0`).
        let mut tr = SchoolTriggerSession::for_lesson(&school.lessons[0]);
        tr.instructor_cues = vec![
            DlsSchoolInstructorCue {
                distance_m: 10.0,
                clip_sequence: "299 300".into(),
                clip_ids: vec![299, 300],
            },
            DlsSchoolInstructorCue {
                distance_m: 50.0,
                clip_sequence: "307".into(),
                clip_ids: vec![307],
            },
        ];
        tr.update_with_pose_inputs(40.0, 0.0, 0.5, 0.0, 0.0, Some(5.0), None, false, 0.1);
        assert!(tr.take_pending_voiceover_cues().is_empty());
        tr.update_with_pose_inputs(40.0, 0.0, 0.5, 0.0, 0.0, Some(20.0), None, false, 0.1);
        assert_eq!(tr.take_pending_voiceover_cues(), vec![vec![299, 300]]);
        // Repeating distance does NOT re-emit fired cue 0.
        tr.update_with_pose_inputs(40.0, 0.0, 0.5, 0.0, 0.0, Some(25.0), None, false, 0.1);
        assert!(tr.take_pending_voiceover_cues().is_empty());
        // Passing 50 m emits cue 1.
        tr.update_with_pose_inputs(40.0, 0.0, 0.5, 0.0, 0.0, Some(55.0), None, false, 0.1);
        assert_eq!(tr.take_pending_voiceover_cues(), vec![vec![307]]);

        // 10 s non-fatal cone-hit cooldown (`0x004991c0`).
        assert!(tr.record_non_fatal_cone_hit());
        assert!(!tr.record_non_fatal_cone_hit(), "cooldown must suppress repeat within 10 s");
        tr.update_with_pose_inputs(40.0, 0.0, 0.5, 0.0, 0.0, Some(60.0), None, false, 10.1);
        assert!(tr.record_non_fatal_cone_hit(), "cooldown must clear after 10 s");

        // 2. `CFailedSchoolExplanationUI` (`0x00542330`): up to 7 deduplicated fault keys,
        //    17-lesson `0x0054280c` OOB table (`B1 -> OOBYAFAIL`, `A9 -> OOB_TTFAIL`),
        //    DLS gate/zone override keys, and `-2` suppress sentinel.
        tr.record_obstacle_hit();
        let fail_rep = tr.build_post_run_report(
            0,
            25.0,
            &school.lessons[0],
            SchoolPassOutcome::default(),
            false,
            2,
        );
        assert_eq!(fail_rep.grade_0_4, 0);
        assert_eq!(fail_rep.comment_bstrings_key, "SCOM_FAIL3");
        assert!(fail_rep.failure_keys.contains(&"OOBYAFAIL".to_string()));
        assert_eq!(SCHOOL_OOB_FAULT_KEYS[13], "OOB_TTFAIL"); // A9 tickertapes

        // 3. Progression & Unlocks (`0x005699ba` + `0x00565a80`):
        //    Passing B5 (`idx 4`) backfills B1..B4 and computes Basic Diploma (while retail
        //    `0x00565a80` suppresses the UI award banner via `0xFFFFFFFF`).
        let b5_out = school.record_lesson_pass(4, 85.0, SchoolMedal::Silver);
        assert_eq!(b5_out.unlocked_lesson_idx, Some(5)); // B6
        assert_eq!(b5_out.awarded_diploma, None);
        assert_eq!(school.basic_diploma(), SchoolMedal::Silver);

        // Passing A1 (`idx 6`) unlocks stage 53 (Bisanne); all-Gold A1..A12 unlocks Car 07.
        let a1_out = school.record_lesson_pass(6, 15.0, SchoolMedal::Gold);
        assert_eq!(a1_out.unlocked_stage_id, Some(53));
        assert_eq!(a1_out.unlocked_car_slot, None);
        for idx in 7..16 {
            let _ = school.record_lesson_pass(idx, 10.0, SchoolMedal::Gold);
        }
        let a12_out = school.record_lesson_pass(16, 70.0, SchoolMedal::Gold);
        assert_eq!(a12_out.unlocked_stage_id, Some(71));
        assert_eq!(a12_out.unlocked_car_slot, Some(SCHOOL_ALL_GOLD_CAR_SLOT));
        assert_eq!(a12_out.awarded_diploma, None);
        assert_eq!(school.advanced_diploma(), SchoolMedal::Gold);
    }

    #[test]
    fn bundle2_audit_m3_b6_forest_experience_unconditionally_awards_gold() {
        let school = RallySchoolCurriculum::build(None);
        let b6 = school
            .lessons
            .iter()
            .find(|l| l.code == "B6")
            .expect("B6 lesson present");
        let mut tr = SchoolTriggerSession::for_lesson(b6);
        tr.record_damage_severity(4);
        assert_eq!(
            tr.evaluate_exercise_grade(300.0, b6),
            Ok(SchoolMedal::Gold),
            "0x0056999e: B6 Forest Experience must award Gold regardless of slow time or damage"
        );
    }

    #[test]
    fn pre_playtest_ax3_4_backfilled_medals_and_diplomas_roundtrip_school_ini() {
        let mut school = RallySchoolCurriculum::build(None);
        // Passing B5 (`idx 4`) retroactively backfills B1..B4 with Silver and best_time_s = None.
        let _ = school.record_lesson_pass(4, 24.0, SchoolMedal::Silver);
        assert_eq!(school.basic_diploma(), SchoolMedal::Silver);
        assert_eq!(school.lessons[0].best_time_s, None);
        assert_eq!(school.lessons[0].medal, SchoolMedal::Silver);

        let ini_path = std::env::temp_dir().join(format!("rbr_school_ax3_4_{}.ini", std::process::id()));
        school.save_progress(&ini_path).expect("save school.ini");

        let mut reloaded = RallySchoolCurriculum::build(None);
        reloaded.load_progress(&ini_path);
        assert_eq!(
            reloaded.basic_diploma(),
            SchoolMedal::Silver,
            "AX3-4: backfilled B1..B4 medals & Basic Diploma must survive school.ini reload"
        );
        for i in 0..4 {
            assert_eq!(reloaded.lessons[i].medal, SchoolMedal::Silver);
            assert_eq!(reloaded.lessons[i].best_time_s, None);
        }
        assert_eq!(reloaded.lessons[4].medal, SchoolMedal::Silver);
        assert!(reloaded.lessons[4].best_time_s.is_some());

        // Present invalid best_time_s must still be rejected.
        fs::write(&ini_path, "[B1]\nbest_time_s = -5.0\nmedal = \"Gold\"\n").unwrap();
        let mut bad = RallySchoolCurriculum::build(None);
        bad.load_progress(&ini_path);
        assert_eq!(bad.lessons[0].medal, SchoolMedal::None);
        let _ = fs::remove_file(&ini_path);
    }

    #[test]
    fn outer_r3_a4_o3_2_speed_zone_score_rows_uses_piecewise_target_formula() {
        // Exact `RBR!0x005a1232..0x005a132d`: asymmetric zone `(min=40, target=80, max=100)`.
        // Uniform linear would put `s=50` at `(50-40)/60 = 0.167 (Early)`, whereas retail
        // piecewise `(50-40)/(80-40) - 0.5 = -0.25 (< 0.0 -> Failed)`, `s=65 -> 0.125 (Early)`,
        // `s=80 -> 0.50 (Pass)`, `s=85 -> 0.75 (Late)`, `s=90 -> 1.0 (Late)`, `s=95 -> 1.25 (Failed)`.
        let school = RallySchoolCurriculum::build(None);
        let mut tr = SchoolTriggerSession::for_lesson(&school.lessons[0]);
        tr.exercise = Some(rbr_formats::dls::DlsSchoolExercise {
            time_thresholds_s: [0.0; 3],
            gates: Vec::new(),
            speed_zones: vec![rbr_formats::dls::DlsSchoolSpeedZone {
                start_m: 100.0,
                end_m: 200.0,
                target_speed_kmh: 80.0,
                min_speed_kmh: 40.0,
                max_speed_kmh: 100.0,
                fail_key: None,
            }],
            instructor_cues: Vec::new(),
        });
        tr.zone_status = vec![0];
        tr.zone_visited = vec![true];
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 50.0)[0].status,
            SchoolCriterionStatus::Failed
        );
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 65.0)[0].status,
            SchoolCriterionStatus::Early
        );
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 80.0)[0].status,
            SchoolCriterionStatus::Pass
        );
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 85.0)[0].status,
            SchoolCriterionStatus::Late
        );
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 90.0)[0].status,
            SchoolCriterionStatus::Late
        );
        assert_eq!(
            tr.speed_zone_score_rows(Some(150.0), 95.0)[0].status,
            SchoolCriterionStatus::Failed
        );
    }

    #[test]
    fn full_game_outer_r1_a4_9_school_unvisited_speed_zone_with_status_zero_passes() {
        let school = RallySchoolCurriculum::build(None);
        let mut tr = SchoolTriggerSession::for_lesson(&school.lessons[0]);
        tr.exercise = Some(rbr_formats::dls::DlsSchoolExercise {
            time_thresholds_s: [0.0; 3],
            gates: Vec::new(),
            speed_zones: vec![rbr_formats::dls::DlsSchoolSpeedZone {
                start_m: 500.0,
                end_m: 600.0,
                target_speed_kmh: 90.0,
                min_speed_kmh: 70.0,
                max_speed_kmh: 110.0,
                fail_key: None,
            }],
            instructor_cues: Vec::new(),
        });
        tr.zone_status = vec![0];
        tr.zone_visited = vec![false];
        tr.saw_driveline_distance = true;
        tr.peak_speed_kmh = 30.0; // Below min_speed_kmh, but zone_status == 0 (retail RBR!0x004983c0 passes!)
        let res = tr.evaluate_pass();
        assert!(
            res.is_ok(),
            "A4-O1-9: retail RBR!0x004983c0 only fails speed zones on zone_status != 0, got {res:?}"
        );
    }

    #[test]
    fn full_game_outer_r2_r2_a4_1_untimed_school_zero_time_completion_grades_and_persists() {
        // R2-A4-1 (`RBR!0x00498354..0x004983a9`, `track-81_M` B1 & `track-85_M` A5):
        // Untimed Rally School lessons (`B1`, `B6`, `A5`) complete with `elapsed_time_s == 0.0`
        // when `[CHUD+0x144]` stays paused (spawn faces away from `Start (21)` on `B1`/`A5`).
        // Grading, progression unlock, and `school.ini` save/load MUST all succeed at `0.0 s`
        // (while negative/NaN times and `0.0 s` on timed lessons such as `B3` still fail!).
        let mut school = RallySchoolCurriculum::build(None);

        // 1. B1 (lesson 0, untimed): stop cleanly at yard gate `25.0 m` with `elapsed_time_s = 0.0`.
        let b1 = school.lessons[0].clone();
        assert!(b1.is_untimed());
        assert_eq!(b1.grade_for_time(0.0), SchoolMedal::Gold);
        assert_eq!(b1.grade_for_time(-0.1), SchoolMedal::None);
        assert_eq!(b1.grade_for_time(f32::NAN), SchoolMedal::None);
        let mut tr_b1 = SchoolTriggerSession::for_lesson(&b1);
        tr_b1.update_with_pose_inputs(30.0, 0.0, 0.2, 0.0, 0.0, Some(60.0), Some([0.0; 3]), false, 0.5);
        tr_b1.update_with_pose_inputs(0.2, 0.0, 0.0, 1.0, 0.0, Some(25.0), Some([0.0; 3]), false, 0.5);
        let b1_grade = tr_b1
            .evaluate_exercise_grade(0.0, &b1)
            .expect("R2-A4-1: B1 untimed completion with 0.0s must pass");
        assert_eq!(b1_grade, SchoolMedal::Gold);
        assert!(
            tr_b1.evaluate_exercise_grade(-0.5, &b1).is_err(),
            "R2-A4-1: negative time must still fail even on untimed lesson"
        );
        let b1_out = school.record_lesson_pass(0, 0.0, b1_grade);
        assert_eq!(b1_out.new_medal, SchoolMedal::Gold);
        assert_eq!(b1_out.unlocked_lesson_idx, Some(1));
        assert_eq!(school.lessons[0].medal, SchoolMedal::Gold);
        assert_eq!(school.lessons[0].best_time_s, None);

        // 2. A5 (lesson 10, untimed): yard stop at `27.5 m` with `elapsed_time_s = 0.0` unlocks
        //    `A6` (lesson 11) and stage `11` (Chirdonhead)!
        let a5 = school.lessons[10].clone();
        assert!(a5.is_untimed());
        let mut tr_a5 = SchoolTriggerSession::for_lesson(&a5);
        tr_a5.update_with_pose_inputs(40.0, 0.0, 0.2, 0.0, 0.0, Some(70.0), Some([0.0; 3]), false, 0.5);
        tr_a5.update_with_pose_inputs(0.2, 0.0, 0.0, 1.0, 0.0, Some(27.5), Some([0.0; 3]), false, 0.5);
        let a5_grade = tr_a5
            .evaluate_exercise_grade(0.0, &a5)
            .expect("R2-A4-1: A5 untimed completion with 0.0s must pass");
        assert_eq!(a5_grade, SchoolMedal::Gold);
        let a5_out = school.record_lesson_pass(10, 0.0, a5_grade);
        assert_eq!(a5_out.new_medal, SchoolMedal::Gold);
        assert_eq!(a5_out.unlocked_lesson_idx, Some(11));
        assert_eq!(a5_out.unlocked_stage_id, Some(11));
        assert_eq!(school.lessons[10].best_time_s, None);

        // 3. `school.ini` save/reload preserves medal without bogus `best_time_s = 0.000`.
        let tmp_ini = std::env::temp_dir().join(format!("rbr_r2_a4_1_school_{}.ini", std::process::id()));
        school.save_progress(&tmp_ini).expect("save school.ini");
        let mut reloaded = RallySchoolCurriculum::build(None);
        reloaded.load_progress(&tmp_ini);
        let _ = std::fs::remove_file(&tmp_ini);
        assert_eq!(reloaded.lessons[0].medal, SchoolMedal::Gold);
        assert_eq!(reloaded.lessons[0].best_time_s, None);
        assert_eq!(reloaded.lessons[10].medal, SchoolMedal::Gold);
        assert_eq!(reloaded.lessons[10].best_time_s, None);

        // 4. Timed lesson `B3` (lesson 2) MUST STILL reject `0.0 s` across every entry point!
        let b3 = school.lessons[2].clone();
        assert!(!b3.is_untimed());
        assert_eq!(b3.grade_for_time(0.0), SchoolMedal::None);
        let tr_b3 = SchoolTriggerSession::for_lesson(&b3);
        assert!(tr_b3.evaluate_exercise_grade(0.0, &b3).is_err());
        let b3_out = school.record_lesson_pass(2, 0.0, SchoolMedal::Gold);
        assert_eq!(b3_out.new_medal, SchoolMedal::None);
    }
}
