//! Authentic RBR Rally School curriculum driven by `Strings/bstrings.*` (`B1..B6`, `A1..A12`),
//! `Physics/school/{gravel,sfgravel,tarmac}.lsp`, and `ghosts.rbz` (`Ghosts/rse*.gho`).

use std::fs;
use std::path::Path;

use rbr_formats::ini::IniDoc;
use rbr_formats::locale::LocaleStringTable;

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
    pub fn record_attempt(&mut self, time_s: f32) -> SchoolMedal {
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
}

/// Complete Rally School lesson list (6 Basic + 11 Advanced exercises) with persistent progress.
#[derive(Debug, Clone)]
pub struct RallySchoolCurriculum {
    pub lessons: Vec<RallySchoolLesson>,
}

impl RallySchoolCurriculum {
    /// Builds all 17 authentic RBR Rally School lessons using `bstrings.eng` (or fallback copy).
    #[must_use]
    pub fn build(locale: Option<&LocaleStringTable>) -> Self {
        struct Spec {
            code: &'static str,
            adv: bool,
            title: &'static str,
            stage_id: u32,
            surface: &'static str,
            ghost: Option<&'static str>,
            setup: &'static str,
            gold: f32,
        }
        // Stage IDs & ghosts match `ghosts.rbz` (`rse0.gho`..`rse15.gho`) and `bstrings.eng`.
        let specs = [
            Spec { code: "B1", adv: false, title: "Basic Control", stage_id: 80, surface: "Gravel", ghost: Some("Ghosts/rse0.gho"), setup: "Physics/school/gravel.lsp", gold: 28.0 },
            Spec { code: "B2", adv: false, title: "Moderate Speed Handling", stage_id: 87, surface: "Gravel", ghost: Some("Ghosts/rse1.gho"), setup: "Physics/school/gravel.lsp", gold: 52.0 },
            Spec { code: "B3", adv: false, title: "Gravel Braking", stage_id: 83, surface: "Gravel", ghost: Some("Ghosts/rse2.gho"), setup: "Physics/school/gravel.lsp", gold: 24.0 },
            Spec { code: "B4", adv: false, title: "Corner Sequencing", stage_id: 82, surface: "Gravel", ghost: Some("Ghosts/rse3.gho"), setup: "Physics/school/gravel.lsp", gold: 45.0 },
            Spec { code: "B5", adv: false, title: "Basic Graduation Test", stage_id: 71, surface: "Gravel", ghost: Some("Ghosts/rb_71.gho"), setup: "Physics/school/gravel.lsp", gold: 86.0 },
            Spec { code: "B6", adv: false, title: "Richard Burns Demo", stage_id: 74, surface: "Gravel", ghost: Some("Ghosts/rse5.gho"), setup: "Physics/school/gravel.lsp", gold: 78.0 },
            Spec { code: "A1", adv: true, title: "Gravel Handbrake Turn", stage_id: 78, surface: "Gravel", ghost: Some("Ghosts/rse6.gho"), setup: "Physics/school/gravel.lsp", gold: 34.0 },
            Spec { code: "A2", adv: true, title: "Left-Foot Braking", stage_id: 77, surface: "Gravel", ghost: Some("Ghosts/rse7.gho"), setup: "Physics/school/gravel.lsp", gold: 26.0 },
            Spec { code: "A3", adv: true, title: "Lift-Off Oversteer", stage_id: 76, surface: "Gravel", ghost: Some("Ghosts/rse8.gho"), setup: "Physics/school/gravel.lsp", gold: 27.0 },
            Spec { code: "A4", adv: true, title: "Powerslide", stage_id: 84, surface: "Gravel", ghost: Some("Ghosts/rse9.gho"), setup: "Physics/school/gravel.lsp", gold: 30.0 },
            Spec { code: "A5", adv: true, title: "Tarmac Handling", stage_id: 86, surface: "Tarmac", ghost: Some("Ghosts/rse11.gho"), setup: "Physics/school/tarmac.lsp", gold: 22.0 },
            Spec { code: "A6", adv: true, title: "Tarmac Braking", stage_id: 73, surface: "Tarmac", ghost: Some("Ghosts/rse12.gho"), setup: "Physics/school/tarmac.lsp", gold: 29.0 },
            Spec { code: "A8", adv: true, title: "Tarmac Handbrake Turn", stage_id: 88, surface: "Tarmac", ghost: Some("Ghosts/rse13.gho"), setup: "Physics/school/tarmac.lsp", gold: 44.0 },
            Spec { code: "A9", adv: true, title: "Soft Suspension Feel", stage_id: 75, surface: "Gravel", ghost: Some("Ghosts/rse15.gho"), setup: "Physics/school/sfgravel.lsp", gold: 28.0 },
            Spec { code: "A10", adv: true, title: "Stiff Suspension Feel", stage_id: 75, surface: "Gravel", ghost: Some("Ghosts/rse15.gho"), setup: "Physics/school/tarmac.lsp", gold: 28.0 },
            Spec { code: "A11", adv: true, title: "Scandinavian Flick", stage_id: 84, surface: "Gravel", ghost: Some("Ghosts/rse9.gho"), setup: "Physics/school/gravel.lsp", gold: 32.0 },
            Spec { code: "A12", adv: true, title: "Final Rally School Test", stage_id: 71, surface: "Gravel", ghost: Some("Ghosts/rb_71.gho"), setup: "Physics/school/gravel.lsp", gold: 82.0 },
        ];

        let lessons = specs
            .into_iter()
            .map(|sp| {
                let si_key = format!("{}SI", sp.code);
                let instr_key = format!("{}INSTR", sp.code);
                let cs_key = format!("{}CS", sp.code);
                let short_instruction = locale
                    .and_then(|l| l.get(&si_key))
                    .unwrap_or(sp.title)
                    .to_string();
                let briefing = locale
                    .and_then(|l| l.get(&instr_key))
                    .unwrap_or(sp.title)
                    .to_string();
                let setup_note = locale
                    .and_then(|l| l.get(&cs_key))
                    .unwrap_or("Standard school setup")
                    .to_string();
                RallySchoolLesson {
                    code: sp.code.to_string(),
                    is_advanced: sp.adv,
                    title: sp.title.to_string(),
                    short_instruction,
                    briefing,
                    setup_note,
                    stage_id: sp.stage_id,
                    surface: sp.surface.to_string(),
                    ghost_rbz_entry: sp.ghost.map(str::to_string),
                    school_setup_entry: sp.setup.to_string(),
                    gold_time_s: sp.gold,
                    silver_time_s: sp.gold * 1.12,
                    bronze_time_s: sp.gold * 1.28,
                    best_time_s: None,
                    medal: SchoolMedal::None,
                }
            })
            .collect();

        Self { lessons }
    }

    pub fn load_progress(&mut self, path: &Path) {
        let Ok(bytes) = fs::read(path) else {
            return;
        };
        let doc = IniDoc::parse_bytes(&bytes);
        for lesson in &mut self.lessons {
            if let Some(sec) = doc.section(&lesson.code)
                && let Some(t) = sec.get_f32("best_time_s")
            {
                lesson.record_attempt(t);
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
    }
}
