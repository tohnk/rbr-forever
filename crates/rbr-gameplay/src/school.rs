//! Authentic RBR Rally School curriculum driven by `Strings/bstrings.*` (`B1..B6`, `A1..A12`),
//! `Physics/school/{gravel,sfgravel,tarmac}.lsp`, and `ghosts.rbz` (`Ghosts/rse*.gho` &
//! `Ghosts/rse*.arp` instructor demonstrations, `RBR!0x00565920` / `0x00565c00`).

use std::fs;
use std::path::Path;

use rbr_formats::arp::ArpFile;
use rbr_formats::dls::{DlsFile, DlsSchoolExercise, DlsSchoolGate, DlsSchoolSpeedZone};
use rbr_formats::ini::IniDoc;
use rbr_formats::locale::LocaleStringTable;
use rbr_formats::replay::{GhoGhostFile, ReplayRecording};
use rbr_formats::vfs::read_rbz_entry;

/// Rally School completion medal grade.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SchoolMedal {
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
}

/// One structured Rally School exercise backed by shipped RBR text, setups, and instructor ghosts.
#[derive(Debug, Clone)]
pub struct RallySchoolLesson {
    pub code: String,
    pub is_advanced: bool,
    pub title: String,
    pub short_instruction: String,
    pub briefing: String,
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
    /// Evaluates medal grade for a completed run time `time_s` and updates personal best.
    /// Rejects non-finite or non-positive (`<= 0.0`) times without mutating `best_time_s` or `medal`.
    pub fn record_attempt(&mut self, time_s: f32) -> SchoolMedal {
        if !time_s.is_finite() || time_s <= 0.0 {
            return SchoolMedal::None;
        }
        let earned = if time_s <= self.gold_time_s {
            SchoolMedal::Gold
        } else if time_s <= self.silver_time_s {
            SchoolMedal::Silver
        } else if time_s <= self.bronze_time_s {
            SchoolMedal::Bronze
        } else {
            SchoolMedal::None
        };
        if self.best_time_s.is_none_or(|b| time_s < b) {
            self.best_time_s = Some(time_s);
        }
        if earned > self.medal {
            self.medal = earned;
        }
        earned
    }

    /// Records a pre-judged Rally School attempt whose [`SchoolMedal`] was computed by the
    /// retail exercise judge ([`SchoolTriggerSession::evaluate_exercise_grade`], `RBR!0x004982e0`).
    /// Rejects non-finite, non-positive (`<= 0.0`), or failing (`SchoolMedal::None`) attempts
    /// without mutating `best_time_s` or `medal`.
    pub fn record_graded_attempt(&mut self, time_s: f32, earned: SchoolMedal) -> SchoolMedal {
        if !time_s.is_finite() || time_s <= 0.0 || earned == SchoolMedal::None {
            return SchoolMedal::None;
        }
        if self.best_time_s.is_none_or(|b| time_s < b) {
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
        let bytes = read_rbz_entry(&game_root.join("ghosts.rbz"), entry).ok()?;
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
        if let Some(entry) = self.ghost_rbz_entry.as_deref()
            && let Ok(bytes) = read_rbz_entry(&game_root.join("ghosts.rbz"), entry)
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
    gold: f32,
}

// Exact retail 17-lesson stage ID table (`RBR!0x005657f0`, indices `0..=16`), matching
// `Strings/bstrings.*` (`B1..B6`, `A1..A6`, `A8..A12`), `ghosts.rbz` (`rse*.gho`), and
// the 11-entry instructor `.arp` demonstration bitmap (`RBR!0x00565920` / `0x0056594c` -> `0x00565c7c`).
// Provenance: rbr_sse_non4gb:0x005694ed, rbr_sse_non4gb:0x005657f0, rbr_sse_non4gb:0x00565920
const SCHOOL_LESSON_SPECS: [SchoolLessonSpec; 17] = [
    SchoolLessonSpec { code: "B1", adv: false, title_key: "SU_BASIC_CNTR", default_title: "Basic Control", stage_id: 81, surface: "Gravel", ghost: None, demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 28.0 },
    SchoolLessonSpec { code: "B2", adv: false, title_key: "BD_AND_G_CHANGE", default_title: "Moderate Speed Handling", stage_id: 87, surface: "Gravel", ghost: Some("Ghosts/rse1.gho"), demo_arp: Some("Ghosts/rse1.arp"), setup: "Physics/school/gravel.lsp", gold: 70.0 },
    SchoolLessonSpec { code: "B3", adv: false, title_key: "BRK_T_GRAVEL", default_title: "Gravel Braking", stage_id: 83, surface: "Gravel", ghost: Some("Ghosts/rse2.gho"), demo_arp: Some("Ghosts/rse2.arp"), setup: "Physics/school/gravel.lsp", gold: 9.0 },
    SchoolLessonSpec { code: "B4", adv: false, title_key: "POS_A_GEAR_CHNG", default_title: "Corner Sequencing", stage_id: 82, surface: "Gravel", ghost: Some("Ghosts/rse3.gho"), demo_arp: Some("Ghosts/rse3.arp"), setup: "Physics/school/gravel.lsp", gold: 25.0 },
    SchoolLessonSpec { code: "B5", adv: false, title_key: "QUAL_TRIAL", default_title: "Basic Graduation Test", stage_id: 80, surface: "Gravel", ghost: Some("Ghosts/rse0.gho"), demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 90.0 },
    SchoolLessonSpec { code: "B6", adv: false, title_key: "TAKE_A_RIDE", default_title: "Richard Burns Demo", stage_id: 79, surface: "Gravel", ghost: None, demo_arp: Some("Ghosts/rse5.arp"), setup: "Physics/school/gravel.lsp", gold: 78.0 },
    SchoolLessonSpec { code: "A1", adv: true, title_key: "HBT_GRAVEL", default_title: "Gravel Handbrake Turn", stage_id: 78, surface: "Gravel", ghost: Some("Ghosts/rse6.gho"), demo_arp: Some("Ghosts/rse6.arp"), setup: "Physics/school/gravel.lsp", gold: 17.0 },
    SchoolLessonSpec { code: "A2", adv: true, title_key: "OVRS1_LFBR", default_title: "Left-Foot Braking", stage_id: 77, surface: "Gravel", ghost: Some("Ghosts/rse7.gho"), demo_arp: Some("Ghosts/rse7.arp"), setup: "Physics/school/gravel.lsp", gold: 13.0 },
    SchoolLessonSpec { code: "A3", adv: true, title_key: "OVRS2_LO", default_title: "Lift-Off Oversteer", stage_id: 76, surface: "Gravel", ghost: Some("Ghosts/rse8.gho"), demo_arp: Some("Ghosts/rse8.arp"), setup: "Physics/school/gravel.lsp", gold: 12.0 },
    SchoolLessonSpec { code: "A4", adv: true, title_key: "PWRSLIDE", default_title: "Powerslide", stage_id: 84, surface: "Gravel", ghost: Some("Ghosts/rse9.gho"), demo_arp: Some("Ghosts/rse9.arp"), setup: "Physics/school/gravel.lsp", gold: 13.0 },
    SchoolLessonSpec { code: "A5", adv: true, title_key: "TAR_B_HANDLING", default_title: "Tarmac Handling", stage_id: 85, surface: "Tarmac", ghost: None, demo_arp: None, setup: "Physics/school/tarmac.lsp", gold: 22.0 },
    SchoolLessonSpec { code: "A6", adv: true, title_key: "BRK_T_TARMAC", default_title: "Tarmac Braking", stage_id: 86, surface: "Tarmac", ghost: Some("Ghosts/rse11.gho"), demo_arp: Some("Ghosts/rse11.arp"), setup: "Physics/school/tarmac.lsp", gold: 9.0 },
    SchoolLessonSpec { code: "A8", adv: true, title_key: "HBT_TARMAC", default_title: "Tarmac Handbrake Turn", stage_id: 73, surface: "Tarmac", ghost: Some("Ghosts/rse12.gho"), demo_arp: Some("Ghosts/rse12.arp"), setup: "Physics/school/tarmac.lsp", gold: 13.0 },
    SchoolLessonSpec { code: "A9", adv: true, title_key: "SFT_SUSP", default_title: "Soft Suspension Feel", stage_id: 88, surface: "Gravel", ghost: Some("Ghosts/rse13.gho"), demo_arp: None, setup: "Physics/school/sfgravel.lsp", gold: 35.0 },
    SchoolLessonSpec { code: "A10", adv: true, title_key: "HRD_SUSP", default_title: "Stiff Suspension Feel", stage_id: 89, surface: "Gravel", ghost: None, demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 35.0 },
    SchoolLessonSpec { code: "A11", adv: true, title_key: "SCND_FLICK", default_title: "Scandinavian Flick", stage_id: 75, surface: "Gravel", ghost: Some("Ghosts/rse15.gho"), demo_arp: Some("Ghosts/rse15.arp"), setup: "Physics/school/gravel.lsp", gold: 11.0 },
    SchoolLessonSpec { code: "A12", adv: true, title_key: "SPST_TRIAL", default_title: "Final Rally School Test", stage_id: 74, surface: "Gravel", ghost: Some("Ghosts/rse5.gho"), demo_arp: None, setup: "Physics/school/gravel.lsp", gold: 80.0 },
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
                setup_note: "Standard school setup".to_string(),
                stage_id: sp.stage_id,
                surface: sp.surface.to_string(),
                ghost_rbz_entry: sp.ghost.map(str::to_string),
                demo_arp_rbz_entry: sp.demo_arp.map(str::to_string),
                school_setup_entry: sp.setup.to_string(),
                gold_time_s: sp.gold,
                silver_time_s: sp.gold * 1.12,
                bronze_time_s: sp.gold * 1.28,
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
            if let Some(sec) = doc.section(&lesson.code)
                && let Some(t) = sec.get_f32("best_time_s")
                && t.is_finite()
                && t > 0.0
            {
                if let Some(raw_medal) = sec.get_unquoted("medal")
                    && let Some(saved_medal) = SchoolMedal::parse_label(raw_medal)
                {
                    if saved_medal == SchoolMedal::None {
                        if lesson.best_time_s.is_none_or(|b| t < b) {
                            lesson.best_time_s = Some(t);
                        }
                    } else {
                        lesson.record_graded_attempt(t, saved_medal);
                    }
                } else {
                    // Legacy `school.ini` without a saved `medal` key: retain time-only fallback.
                    lesson.record_attempt(t);
                }
            }
        }
    }

    pub fn save_progress(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let mut out = String::new();
        for lesson in &self.lessons {
            if let Some(best) = lesson.best_time_s {
                out.push_str(&format!("[{}]\n", lesson.code));
                out.push_str(&format!("best_time_s = {:.3}\n", best));
                out.push_str(&format!("medal = \"{}\"\n\n", lesson.medal.label()));
            }
        }
        fs::write(path, out)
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
        if self.failed_reason.is_none() {
            self.failed_reason = Some("LEFT SCHOOL COURSE BOUNDARY".to_string());
        }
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
                        if z.min_speed_kmh >= 0.0
                            && z.max_speed_kmh > 0.0
                            && self.zone_status[zi] == 0
                        {
                            if speed_kmh < z.min_speed_kmh {
                                self.zone_status[zi] = -1;
                            } else if speed_kmh > z.max_speed_kmh {
                                self.zone_status[zi] = 1;
                            }
                        }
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
        if !elapsed_time_s.is_finite() || elapsed_time_s <= 0.0 {
            return Err("INVALID RUN TIME".to_string());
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
        } else if elapsed_time_s <= lesson.gold_time_s {
            4u8
        } else if elapsed_time_s <= lesson.silver_time_s {
            3u8
        } else if elapsed_time_s <= lesson.bronze_time_s {
            2u8
        } else {
            return Err(format!(
                "OVER TARGET TIME ({elapsed_time_s:.2}S > {:.1}S)",
                lesson.bronze_time_s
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
                if z.min_speed_kmh > 0.0
                    && !self.zone_visited[zi]
                    && self.peak_speed_kmh < z.min_speed_kmh
                {
                    grade = 0;
                    fail_reason = Some(format!(
                        "BELOW AUTHORED SPEED WINDOW ({:.0} KM/H)",
                        z.min_speed_kmh
                    ));
                    break;
                }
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

/// Maps continuous [`rbr_physics::VehicleDamageState`] channels to retail's discrete `0..=5`
/// part damage severity scale consumed by `CReplayManager::SeverityMax` (`RBR!0x00498240`).
fn vehicle_damage_severity_max(damage: &rbr_physics::VehicleDamageState) -> u8 {
    if damage.panel_detached.iter().any(|&d| d)
        || damage.panel_state.iter().any(|&s| s >= 2)
        || damage.aero_front_damage >= 2
        || damage.aero_rear_damage >= 2
        || damage.hydrolocked
        || !damage.is_engine_alive()
    {
        return 5;
    }
    let mut worst = (1.0 - damage.engine_health)
        .max(damage.radiator_damage)
        .max(damage.turbo_damage)
        .max(damage.oil_sump_damage)
        .max(1.0 - damage.gearbox_health)
        .max(1.0 - damage.clutch_health)
        .max(damage.windshield_damage)
        .max(damage.headlight_damage[0])
        .max(damage.headlight_damage[1]);
    if damage.panel_state.contains(&1)
        || damage.aero_front_damage == 1
        || damage.aero_rear_damage == 1
    {
        worst = worst.max(0.4);
    }
    for &z in &damage.deform_zones {
        if z.is_finite() {
            worst = worst.max(z);
        }
    }
    for i in 0..4 {
        worst = worst
            .max(damage.damper_fade[i])
            .max(damage.top_mount_damage[i])
            .max(damage.top_mount_damage_side[i])
            .max(damage.hub_damage[i].abs());
    }
    let w = if worst.is_finite() {
        worst.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if w >= 0.90 {
        5
    } else if w >= 0.72 {
        4
    } else if w >= 0.50 {
        3
    } else if w >= 0.25 {
        2
    } else if w >= 0.08 {
        1
    } else {
        0
    }
}

/// Authored `.dls` exercise defaults mirroring the shipped Rally School `.dls` files
/// (`RBR!0x005657f0`: B1=`81`, B3=`83`, A1=`78`, A2=`77`, A5=`85`, A6=`86`, A8=`73`)
/// when `for_lesson` is called without a `.dls`.
fn default_school_exercise(code: &str) -> Option<DlsSchoolExercise> {
    match code {
        "B1" => Some(DlsSchoolExercise {
            gates: vec![DlsSchoolGate {
                gate_type: 4,
                grade_tiers: 1,
                distance_m: 24.995,
                thresholds_m: [7.0, 12.0, 17.0],
                flags: 0x1,
            }],
            speed_zones: Vec::new(),
            time_thresholds_s: [0.0, 0.0, 0.0],
        }),
        "B3" => Some(DlsSchoolExercise {
            gates: vec![
                DlsSchoolGate {
                    gate_type: 6,
                    grade_tiers: 1,
                    distance_m: 79.904,
                    thresholds_m: [36.4, 41.4, 46.4],
                    flags: 0x4,
                },
                DlsSchoolGate {
                    gate_type: 8,
                    grade_tiers: 1,
                    distance_m: 84.534,
                    thresholds_m: [36.4, 41.4, 46.4],
                    flags: 0x4,
                },
                DlsSchoolGate {
                    gate_type: 4,
                    grade_tiers: 3,
                    distance_m: 160.392,
                    thresholds_m: [18.1, 28.1, 34.1],
                    flags: 0x1,
                },
            ],
            speed_zones: vec![DlsSchoolSpeedZone {
                target_speed_kmh: 100.0,
                start_m: 113.31,
                end_m: 115.91,
                min_speed_kmh: 87.0,
                max_speed_kmh: 130.0,
            }],
            time_thresholds_s: [9.0, 10.0, 11.0],
        }),
        "A5" => Some(DlsSchoolExercise {
            gates: vec![DlsSchoolGate {
                gate_type: 4,
                grade_tiers: 1,
                distance_m: 27.538,
                thresholds_m: [7.3, 12.3, 17.3],
                flags: 0x1,
            }],
            speed_zones: Vec::new(),
            time_thresholds_s: [0.0, 0.0, 0.0],
        }),
        "A6" => Some(DlsSchoolExercise {
            gates: vec![
                DlsSchoolGate {
                    gate_type: 6,
                    grade_tiers: 1,
                    distance_m: 89.190,
                    thresholds_m: [34.1, 39.1, 44.1],
                    flags: 0x4,
                },
                DlsSchoolGate {
                    gate_type: 8,
                    grade_tiers: 1,
                    distance_m: 95.930,
                    thresholds_m: [32.3, 37.3, 42.3],
                    flags: 0x4,
                },
                DlsSchoolGate {
                    gate_type: 4,
                    grade_tiers: 3,
                    distance_m: 164.676,
                    thresholds_m: [11.3, 20.5, 26.7],
                    flags: 0x1,
                },
            ],
            speed_zones: vec![DlsSchoolSpeedZone {
                target_speed_kmh: 100.0,
                start_m: 122.78,
                end_m: 124.58,
                min_speed_kmh: 90.0,
                max_speed_kmh: 130.0,
            }],
            time_thresholds_s: [9.0, 10.0, 11.0],
        }),
        "A8" => Some(DlsSchoolExercise {
            gates: vec![
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 38.027,
                    thresholds_m: [9.3, 15.4, 19.4],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 78.401,
                    thresholds_m: [9.2, 15.0, 19.1],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 121.641,
                    thresholds_m: [8.7, 13.9, 19.4],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 148.811,
                    thresholds_m: [9.5, 14.3, 20.4],
                    flags: 0x0,
                },
            ],
            speed_zones: Vec::new(),
            time_thresholds_s: [13.0, 15.0, 18.0],
        }),
        "A1" => Some(DlsSchoolExercise {
            gates: vec![
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 44.552,
                    thresholds_m: [13.6, 20.4, 26.6],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 97.424,
                    thresholds_m: [10.7, 18.1, 25.0],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 149.409,
                    thresholds_m: [15.6, 21.0, 25.8],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 3,
                    grade_tiers: 3,
                    distance_m: 185.809,
                    thresholds_m: [10.7, 16.4, 20.5],
                    flags: 0x0,
                },
            ],
            speed_zones: Vec::new(),
            time_thresholds_s: [17.0, 19.0, 20.0],
        }),
        "A2" => Some(DlsSchoolExercise {
            gates: vec![
                DlsSchoolGate {
                    gate_type: 8,
                    grade_tiers: 1,
                    distance_m: 200.06,
                    thresholds_m: [35.7, 40.7, 45.7],
                    flags: 0x4,
                },
                DlsSchoolGate {
                    gate_type: 1,
                    grade_tiers: 1,
                    distance_m: 216.22,
                    thresholds_m: [25.9, 30.9, 35.9],
                    flags: 0x0,
                },
                DlsSchoolGate {
                    gate_type: 2,
                    grade_tiers: 1,
                    distance_m: 220.46,
                    thresholds_m: [35.2, 40.2, 45.2],
                    flags: 0x0,
                },
            ],
            speed_zones: vec![DlsSchoolSpeedZone {
                target_speed_kmh: 110.0,
                start_m: 162.06,
                end_m: 165.46,
                min_speed_kmh: 90.0,
                max_speed_kmh: 120.0,
            }],
            time_thresholds_s: [13.0, 17.0, 20.0],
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
        assert_eq!(school.lessons[0].record_attempt(35.0), SchoolMedal::Bronze);
        assert_eq!(school.lessons[0].record_attempt(27.5), SchoolMedal::Gold);
        assert_eq!(school.lessons[0].medal, SchoolMedal::Gold);

        // Scripted A1 handbrake lesson trigger evaluation.
        let a1 = school.lessons.iter().find(|l| l.code == "A1").unwrap();
        let mut tr = SchoolTriggerSession::for_lesson(a1);
        assert!(tr.requires_handbrake);
        tr.update(82.0, 0.4, 0.0, false, 0.5);
        assert!(tr.evaluate_pass().is_err(), "A1 must fail without handbrake turn");
        tr.update(55.0, 1.4, 1.0, false, 0.5);
        assert!(tr.evaluate_pass().is_ok(), "A1 should pass once speed + handbrake satisfied");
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
}
