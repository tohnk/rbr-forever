//! Authentic RBR Rally School curriculum driven by `Strings/bstrings.*` (`B1..B6`, `A1..A12`),
//! `Physics/school/{gravel,sfgravel,tarmac}.lsp`, and `ghosts.rbz` (`Ghosts/rse*.gho`).

use std::fs;
use std::path::Path;

use rbr_formats::dls::DlsFile;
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

/// Live scripted Rally School trigger & objective evaluator (`RBR!0x005a43a0`,
/// `CRallySchoolDecorator` `0x0059d560`, `CSchoolAwardUI` `0x005a0e00`,
/// `0x00498840` / `0x00498bb0` / `0x00498e10`).
#[derive(Debug, Clone)]
pub struct SchoolTriggerSession {
    pub lesson_code: String,
    pub lesson_title: String,
    pub target_min_speed_kmh: f32,
    pub requires_handbrake: bool,
    /// True only for lessons whose authored `.dls` exercise contains a type-4/type-5 stop-box
    /// gate (`RBR!0x00498e10`: `speed_kmh <= 1.0`, e.g. `B3` at `160.392 m`, `A5` at `164.68 m`).
    pub requires_brake_stop: bool,
    pub stop_gate_dist_m: Option<f32>,
    pub stop_gate_tolerance_m: f32,
    pub brake_stop_completed: bool,
    /// Authored type-3 braking/control gates `(distance_m, outer_tolerance_m)` (`RBR!0x00498c2b`,
    /// e.g. `A6` `track-73_M.dls` four type-3 gates).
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
    saw_driveline_distance: bool,
}

impl SchoolTriggerSession {
    /// Creates a scripted Rally School exercise tracker tailored to `lesson` using its authored
    /// gate defaults (when no `.dls` file is supplied).
    ///
    /// Provenance: rbr_sse_non4gb:0x005a43a0, rbr_sse_non4gb:0x0059d560, rbr_sse_non4gb:0x00498840
    #[must_use]
    pub fn for_lesson(lesson: &RallySchoolLesson) -> Self {
        Self::for_lesson_with_dls(lesson, None)
    }

    /// Creates a scripted Rally School exercise tracker backed directly by the stage's parsed
    /// `.dls` exercise block (`hdr[16]`, `RBR!0x00498840`) when available.
    ///
    /// Provenance: rbr_sse_non4gb:0x00498840, rbr_sse_non4gb:0x00498bb0, rbr_sse_non4gb:0x00498e10
    #[must_use]
    pub fn for_lesson_with_dls(lesson: &RallySchoolLesson, dls: Option<&DlsFile>) -> Self {
        let low = lesson.title.to_ascii_lowercase();
        let requires_handbrake =
            low.contains("handbrake") || lesson.code == "A1" || lesson.code == "A8";

        let (requires_brake_stop, stop_gate_dist_m, stop_gate_tolerance_m, braking_gates_m) =
            if let Some(ex) = dls.and_then(DlsFile::school_exercise) {
                let stop_gate = ex
                    .gates
                    .iter()
                    .find(|g| g.gate_type == 4 || g.gate_type == 5);
                let (req_stop, stop_d, stop_tol) = if let Some(g) = stop_gate {
                    (true, Some(g.distance_m), g.thresholds_m[2].max(10.0))
                } else {
                    (false, None, 0.0)
                };
                let type3_gates: Vec<(f32, f32)> = if !requires_handbrake {
                    ex.gates
                        .iter()
                        .filter(|g| g.gate_type == 3)
                        .map(|g| (g.distance_m, g.thresholds_m[2].max(8.0)))
                        .collect()
                } else {
                    Vec::new()
                };
                (req_stop, stop_d, stop_tol, type3_gates)
            } else {
                // Authored shipped `.dls` defaults (do NOT flag `A2` "Left-Foot Braking", which
                // has no type-4/5 stop gate and no type-3 braking gate in `track-77_M.dls`).
                match lesson.code.as_str() {
                    "B3" => (true, Some(160.392), 34.1, Vec::new()),
                    "A5" => (true, Some(164.68), 26.7, Vec::new()),
                    "A6" => (
                        false,
                        None,
                        0.0,
                        vec![
                            (38.03, 19.4),
                            (78.40, 19.1),
                            (121.64, 19.4),
                            (148.81, 20.4),
                        ],
                    ),
                    _ => (false, None, 0.0, Vec::new()),
                }
            };

        let target_min_speed_kmh = if lesson.code == "B1" {
            45.0
        } else if lesson.is_advanced {
            75.0
        } else {
            60.0
        };
        let braking_gates_hit = vec![false; braking_gates_m.len()];
        Self {
            lesson_code: lesson.code.clone(),
            lesson_title: lesson.title.clone(),
            target_min_speed_kmh,
            requires_handbrake,
            requires_brake_stop,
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
            saw_driveline_distance: false,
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
        self.update_with_telemetry(speed_kmh, yaw_rate_rad_s, 0.0, handbrake, None, off_track, dt);
    }

    /// Updates scripted Rally School gate criteria with full footbrake and driveline distance
    /// telemetry (`RBR!0x00498bb0` `> 0.04` control gates, `RBR!0x00498e10` `<= 1.0 km/h` stop gate).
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

        self.peak_speed_kmh = self.peak_speed_kmh.max(speed_kmh);
        self.peak_yaw_rate_rad_s = self.peak_yaw_rate_rad_s.max(yaw_rate_rad_s.abs());
        if self.peak_speed_kmh >= self.target_min_speed_kmh {
            self.reached_target_speed = true;
        }
        if handbrake > 0.35 && speed_kmh > 20.0 {
            self.used_handbrake = true;
        }

        // Type-4/type-5 stop-box gate (`RBR!0x00498e10`): speed <= 1.0 km/h after reaching speed,
        // inside the authored stop-box distance tolerance when driveline distance is supplied.
        if self.requires_brake_stop
            && self.reached_target_speed
            && !self.brake_stop_completed
            && speed_kmh <= 1.0
        {
            let in_stop_box = match (driveline_dist_m, self.stop_gate_dist_m) {
                (Some(d), Some(target_d)) if d.is_finite() => {
                    (d - target_d).abs() <= self.stop_gate_tolerance_m
                }
                _ => true,
            };
            if in_stop_box {
                self.brake_stop_completed = true;
            }
        }

        // Type-3 braking/control gates (`RBR!0x00498c2b`: control threshold `0x0072e950 = 0.04`).
        let brake_control_active = brake > 0.04 || handbrake > 0.04;
        if brake_control_active
            || (self.reached_target_speed && (self.peak_speed_kmh - speed_kmh) >= 20.0)
        {
            self.used_braking_control = true;
        }
        if let Some(d) = driveline_dist_m
            && d.is_finite()
        {
            self.saw_driveline_distance = true;
            if brake_control_active {
                for (i, &(gate_d, tol_m)) in self.braking_gates_m.iter().enumerate() {
                    if !self.braking_gates_hit[i] && (d - gate_d).abs() <= tol_m {
                        self.braking_gates_hit[i] = true;
                    }
                }
            }
        }

        if off_track {
            self.off_track_time_s += dt;
            if self.off_track_time_s > self.max_off_track_s && self.failed_reason.is_none() {
                self.failed_reason = Some("LEFT SCHOOL COURSE BOUNDARY".to_string());
            }
        }
    }

    /// Concise live HUD prompt describing the active scripted exercise goal.
    #[must_use]
    pub fn hud_objective_prompt(&self) -> String {
        if let Some(fail) = &self.failed_reason {
            return format!("SCHOOL [{}] FAIL: {fail}", self.lesson_code);
        }
        if !self.reached_target_speed {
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
                        "SCHOOL [{}]: BRAKE AT GATES ({hit}/{})",
                        self.lesson_code,
                        self.braking_gates_m.len()
                    );
                }
            } else if !self.used_braking_control {
                return format!(
                    "SCHOOL [{}]: EXECUTE CONTROLLED BRAKING",
                    self.lesson_code
                );
            }
        }
        format!(
            "SCHOOL [{}]: OBJECTIVE MET - PUSH TO FINISH!",
            self.lesson_code
        )
    }

    /// Evaluates whether all scripted triggers were satisfied upon crossing Finish.
    pub fn evaluate_pass(&self) -> Result<(), String> {
        if let Some(reason) = &self.failed_reason {
            return Err(reason.clone());
        }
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
        if !self.braking_gates_m.is_empty() {
            if self.saw_driveline_distance {
                let hit = self.braking_gates_hit.iter().filter(|&&h| h).count();
                if hit < self.braking_gates_m.len() {
                    return Err(format!(
                        "BRAKING GATES NOT COMPLETED ({hit}/{})",
                        self.braking_gates_m.len()
                    ));
                }
            } else if !self.used_braking_control {
                return Err("CONTROLLED BRAKING NOT EXECUTED".to_string());
            }
        }
        Ok(())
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
}
