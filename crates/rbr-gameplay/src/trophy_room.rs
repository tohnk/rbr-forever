//! Retail `CTrophyRoom` 8-wall / 151-award cabinet model & proportional cursor navigation
//! (`RBR!0x005b4150..0x005b5170`).
//!
//! Provenance: rbr_sse_non4gb:0x005b4260, rbr_sse_non4gb:0x005b42f0, rbr_sse_non4gb:0x005b43f0, rbr_sse_non4gb:0x005b44c0, rbr_sse_non4gb:0x005b4760, rbr_sse_non4gb:0x005b48e0, rbr_sse_non4gb:0x005b4940, rbr_sse_non4gb:0x005b4a60, rbr_sse_non4gb:0x005b4b20, rbr_sse_non4gb:0x005b4c10, rbr_sse_non4gb:0x005b4e60, rbr_sse_non4gb:0x005b4fe0

use rbr_formats::profile::RALLY_SCHOOL_LESSON_COUNT;

/// Retail 8 trophy-room wall camera/DLS names (`rbr_sse_non4gb:0x007d2c80`).
pub const TROPHY_WALL_NAMES: [&str; 8] = [
    "School",
    "Australia",
    "Usa",
    "British",
    "France",
    "Arctic",
    "Japan",
    "Season",
];

/// Retail 8 trophy-room asset prefixes (`rbr_sse_non4gb:0x007d2d80`).
pub const TROPHY_WALL_ASSET_PREFIXES: [&str; 8] = [
    "School",
    "Canberra",
    "Ramada",
    "Pirelli",
    "Montblanc",
    "Arctic",
    "Hokkaido",
    "Season",
];

/// Retail 6 championship rally stage ID tables (`rbr_sse_non4gb:0x007d2e98`, ordered by walls 1..=6).
pub const TROPHY_RALLY_STAGE_IDS: [[u32; 8]; 6] = [
    [31, 32, 33, 34, 35, 36, 37, 38], // Australia
    [61, 62, 63, 64, 65, 66, 67, 68], // USA
    [20, 21, 22, 23, 24, 25, 26, 27], // Britain
    [41, 42, 43, 44, 45, 46, 47, 48], // France
    [10, 11, 12, 13, 14, 15, 16, 17], // Arctic / Finland
    [51, 52, 53, 54, 55, 56, 57, 58], // Japan
];

/// Retail Rally School lesson titles matching `0x007d3158..0x007d3358`.
const SCHOOL_LESSON_NAMES: [&str; RALLY_SCHOOL_LESSON_COUNT] = [
    "Basic Controls",
    "Gear Changing",
    "Throttle Control",
    "Braking",
    "Pacenotes",
    "Basic Stage",
    "Slide Control",
    "Left-Foot Braking",
    "Handbrake Turns",
    "Weight Transfer",
    "Scandinavian Flick",
    "Hairpins",
    "Jumps & Crests",
    "Loose Surfaces",
    "Apex Clipping",
    "Combined Techniques",
    "Special Stage Trial",
];

/// Award visual tier in [`TrophySlot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrophyTier {
    Locked,
    Souvenir,
    Bronze,
    Silver,
    Gold,
}

impl TrophyTier {
    #[must_use]
    pub const fn badge(self) -> &'static str {
        match self {
            Self::Locked => "LOCKED",
            Self::Souvenir => "DONE",
            Self::Bronze => "BRONZE",
            Self::Silver => "SILVER",
            Self::Gold => "GOLD",
        }
    }
}

/// One trophy/plaque/certificate slot inside a [`TrophyShelf`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrophySlot {
    pub id: String,
    pub label: String,
    pub bstrings_key_earned: &'static str,
    pub bstrings_key_locked: &'static str,
    pub earned: bool,
    pub tier: TrophyTier,
}

/// One horizontal shelf on a [`TrophyWall`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrophyShelf {
    pub title: String,
    pub slots: Vec<TrophySlot>,
}

/// One of retail's 8 trophy-room walls (`School`, `Australia`, `Usa`, `British`, `France`,
/// `Arctic`, `Japan`, `Season`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrophyWall {
    pub index: usize,
    pub dls_name: &'static str,
    pub asset_prefix: &'static str,
    pub shelves: Vec<TrophyShelf>,
}

impl TrophyWall {
    #[must_use]
    pub fn total_slots(&self) -> usize {
        self.shelves.iter().map(|s| s.slots.len()).sum()
    }

    #[must_use]
    pub fn earned_slots(&self) -> usize {
        self.shelves
            .iter()
            .flat_map(|s| s.slots.iter())
            .filter(|t| t.earned)
            .count()
    }
}

/// Stateful 8-wall / 151-award `CTrophyRoom` cabinet browser (`RBR!0x005b4a60`, `0x005b4e60`).
///
/// Provenance: rbr_sse_non4gb:0x005b4a60, rbr_sse_non4gb:0x005b4e60, rbr_sse_non4gb:0x005b4b20, rbr_sse_non4gb:0x005b4c10, rbr_sse_non4gb:0x005b4260
#[derive(Debug, Clone, PartialEq)]
pub struct TrophyCabinetState {
    pub walls: Vec<TrophyWall>,
    pub wall_idx: usize,
    pub shelf_idx: usize,
    pub col_idx: usize,
    /// Last DLS camera transition event formatted by `next_wall` / `prev_wall` (`"%s_%s"`).
    pub last_dls_transition: Option<String>,
}

impl TrophyCabinetState {
    /// Derives all 8 walls (`151` total slots) from career profile & record-book progression
    /// matching `0x005b48e0`, `0x005b4760`, `0x005b44c0`, `0x005b43f0`, and `0x005b4940`.
    ///
    /// - `school_medals`: 17 lesson medal values (`0`=none, `1`=bronze, `2`=silver, `3+`=gold).
    /// - `completed_stage_ids`: numeric stage IDs finished at least once.
    /// - `record_stage_ids`: numeric stage IDs where the player beat par / holds a stage record.
    /// - `rally_best_pos`: best finishing position (`Some(1)`..`Some(15)`) per rally wall `0..6`
    ///   (`[Australia, USA, Britain, France, Arctic, Japan]`).
    /// - `season_best_pos`: best season championship position per difficulty tier `0..3`
    ///   (`[Champion, Professional, Novice]`).
    #[must_use]
    pub fn from_progress(
        school_medals: &[u8; RALLY_SCHOOL_LESSON_COUNT],
        completed_stage_ids: &[u32],
        record_stage_ids: &[u32],
        rally_best_pos: &[Option<u8>; 6],
        season_best_pos: &[Option<u8>; 3],
    ) -> Self {
        let mut walls = Vec::with_capacity(8);

        // Wall 0: Rally School (`[2, 6, 6, 5]` = 19 awards, `0x005b48e0` + `0x005b4760`).
        let basic_done = school_medals[..6].iter().all(|&m| m >= 1);
        let adv_done = school_medals[6..].iter().all(|&m| m >= 1);
        let mut school_shelves = vec![TrophyShelf {
            title: "Diplomas".to_string(),
            slots: vec![
                TrophySlot {
                    id: "School_Diploma_Basic".to_string(),
                    label: "Basic Rally School Diploma".to_string(),
                    bstrings_key_earned: "TROPHY_SCHOOL_DIPLOMA",
                    bstrings_key_locked: "TROPHY_SCHOOL_DIPLOMA_NOT",
                    earned: basic_done,
                    tier: if basic_done { TrophyTier::Gold } else { TrophyTier::Locked },
                },
                TrophySlot {
                    id: "School_Diploma_Advanced".to_string(),
                    label: "Advanced Rally School Diploma".to_string(),
                    bstrings_key_earned: "TROPHY_SCHOOL_DIPLOMA",
                    bstrings_key_locked: "TROPHY_SCHOOL_DIPLOMA_NOT",
                    earned: adv_done,
                    tier: if adv_done { TrophyTier::Gold } else { TrophyTier::Locked },
                },
            ],
        }];
        let lesson_ranges = [(0usize, 6usize, "Basic Lessons"), (6, 12, "Advanced Lessons I"), (12, 17, "Advanced Lessons II")];
        for (start, end, title) in lesson_ranges {
            let mut slots = Vec::with_capacity(end - start);
            for (offset, name) in SCHOOL_LESSON_NAMES[start..end].iter().enumerate() {
                let idx = start + offset;
                let m = school_medals[idx];
                let tier = match m {
                    0 => TrophyTier::Locked,
                    1 => TrophyTier::Bronze,
                    2 => TrophyTier::Silver,
                    _ => TrophyTier::Gold,
                };
                slots.push(TrophySlot {
                    id: format!("Lesson_{}", idx + 1),
                    label: format!("L{:02}: {name}", idx + 1),
                    bstrings_key_earned: "TROPHY_LESSON_CERTIFICATE",
                    bstrings_key_locked: "TROPHY_LESSON_CERTIFICATE_NOT",
                    earned: m >= 1,
                    tier,
                });
            }
            school_shelves.push(TrophyShelf {
                title: title.to_string(),
                slots,
            });
        }
        walls.push(TrophyWall {
            index: 0,
            dls_name: TROPHY_WALL_NAMES[0],
            asset_prefix: TROPHY_WALL_ASSET_PREFIXES[0],
            shelves: school_shelves,
        });

        // Walls 1..=6: 6 Championship Rallies (`[2, 2, 8, 8]` = 20 awards each, `0x005b44c0`).
        for r_idx in 0..6 {
            let wall_i = r_idx + 1;
            let prefix = TROPHY_WALL_ASSET_PREFIXES[wall_i];
            let best = rally_best_pos[r_idx];
            let has_gold = best.is_some_and(|p| p == 1);
            let has_silver = best.is_some_and(|p| p <= 2);
            let has_bronze = best.is_some_and(|p| p <= 3);
            let has_complete = best.is_some();

            let shelf0 = TrophyShelf {
                title: "Rally Plaques (Top)".to_string(),
                slots: vec![
                    TrophySlot {
                        id: format!("{prefix}_plaque_gold"),
                        label: format!("{} Gold Plaque", TROPHY_WALL_NAMES[wall_i]),
                        bstrings_key_earned: "TROPHY_PLAQUE_GOLD",
                        bstrings_key_locked: "TROPHY_PLAQUE_GOLD_NOT",
                        earned: has_gold,
                        tier: if has_gold { TrophyTier::Gold } else { TrophyTier::Locked },
                    },
                    TrophySlot {
                        id: format!("{prefix}_plaque_silver"),
                        label: format!("{} Silver Plaque", TROPHY_WALL_NAMES[wall_i]),
                        bstrings_key_earned: "TROPHY_PLAQUE_SILVER",
                        bstrings_key_locked: "TROPHY_PLAQUE_SILVER_NOT",
                        earned: has_silver,
                        tier: if has_silver { TrophyTier::Silver } else { TrophyTier::Locked },
                    },
                ],
            };
            let shelf1 = TrophyShelf {
                title: "Rally Plaques (Podium/Finish)".to_string(),
                slots: vec![
                    TrophySlot {
                        id: format!("{prefix}_plaque_bronze"),
                        label: format!("{} Bronze Plaque", TROPHY_WALL_NAMES[wall_i]),
                        bstrings_key_earned: "TROPHY_PLAQUE_BRONZE",
                        bstrings_key_locked: "TROPHY_PLAQUE_BRONZE_NOT",
                        earned: has_bronze,
                        tier: if has_bronze { TrophyTier::Bronze } else { TrophyTier::Locked },
                    },
                    TrophySlot {
                        id: format!("{prefix}_plaque_complete"),
                        label: format!("{} Finisher Souvenir", TROPHY_WALL_NAMES[wall_i]),
                        bstrings_key_earned: "TROPHY_PLAQUE_SOUVENIR",
                        bstrings_key_locked: "TROPHY_PLAQUE_SOUVENIR_NOT",
                        earned: has_complete,
                        tier: if has_complete { TrophyTier::Souvenir } else { TrophyTier::Locked },
                    },
                ],
            };
            let mut medals = Vec::with_capacity(8);
            let mut badges = Vec::with_capacity(8);
            for (s_pos, &stage_id) in TROPHY_RALLY_STAGE_IDS[r_idx].iter().enumerate() {
                let got_rec = record_stage_ids.contains(&stage_id);
                let got_done = got_rec || completed_stage_ids.contains(&stage_id);
                medals.push(TrophySlot {
                    id: format!("{prefix}_gold_{}", s_pos + 1),
                    label: format!("SS{} (Map {stage_id}) Record Medal", s_pos + 1),
                    bstrings_key_earned: "TROPHY_STAGE_MEDAL",
                    bstrings_key_locked: "TROPHY_STAGE_MEDAL_NOT",
                    earned: got_rec,
                    tier: if got_rec { TrophyTier::Gold } else { TrophyTier::Locked },
                });
                badges.push(TrophySlot {
                    id: format!("{prefix}_complete_{}", s_pos + 1),
                    label: format!("SS{} (Map {stage_id}) Finish Badge", s_pos + 1),
                    bstrings_key_earned: "TROPHY_STAGE_BADGE",
                    bstrings_key_locked: "TROPHY_STAGE_BADGE_NOT",
                    earned: got_done,
                    tier: if got_done { TrophyTier::Souvenir } else { TrophyTier::Locked },
                });
            }
            walls.push(TrophyWall {
                index: wall_i,
                dls_name: TROPHY_WALL_NAMES[wall_i],
                asset_prefix: prefix,
                shelves: vec![
                    shelf0,
                    shelf1,
                    TrophyShelf {
                        title: "Stage Record Medals".to_string(),
                        slots: medals,
                    },
                    TrophyShelf {
                        title: "Stage Completion Badges".to_string(),
                        slots: badges,
                    },
                ],
            });
        }

        // Wall 7: Season Championship (`[4, 4, 4]` = 12 awards, `0x005b4940`).
        let tiers = [
            ("Champion", "Super Cup"),
            ("Professional", "Cup"),
            ("Novice", "Mug"),
        ];
        let mut season_shelves = Vec::with_capacity(3);
        for (t_idx, (diff_name, cup_name)) in tiers.iter().enumerate() {
            let best = season_best_pos[t_idx];
            let awards = [
                ("gold", "Gold", "TROPHY_SEASON_GOLD", "TROPHY_SEASON_GOLD_NOT", best.is_some_and(|p| p == 1), TrophyTier::Gold),
                ("silver", "Silver", "TROPHY_SEASON_SILVER", "TROPHY_SEASON_SILVER_NOT", best.is_some_and(|p| p <= 2), TrophyTier::Silver),
                ("bronze", "Bronze", "TROPHY_SEASON_BRONZE", "TROPHY_SEASON_BRONZE_NOT", best.is_some_and(|p| p <= 3), TrophyTier::Bronze),
                ("complete", "Souvenir", "TROPHY_SEASON_SOUVENIR", "TROPHY_SEASON_SOUVENIR_NOT", best.is_some(), TrophyTier::Souvenir),
            ];
            let slots = awards
                .iter()
                .map(|&(slug, label, k_ok, k_no, earned, tier)| TrophySlot {
                    id: format!("Season_{diff_name}_{slug}"),
                    label: format!("{diff_name} {cup_name} ({label})"),
                    bstrings_key_earned: k_ok,
                    bstrings_key_locked: k_no,
                    earned,
                    tier: if earned { tier } else { TrophyTier::Locked },
                })
                .collect();
            season_shelves.push(TrophyShelf {
                title: format!("{diff_name} ({cup_name})"),
                slots,
            });
        }
        walls.push(TrophyWall {
            index: 7,
            dls_name: TROPHY_WALL_NAMES[7],
            asset_prefix: TROPHY_WALL_ASSET_PREFIXES[7],
            shelves: season_shelves,
        });

        Self {
            walls,
            wall_idx: 0,
            shelf_idx: 0,
            col_idx: 0,
            last_dls_transition: None,
        }
    }

    #[must_use]
    pub fn total_awards(&self) -> usize {
        self.walls.iter().map(TrophyWall::total_slots).sum()
    }

    #[must_use]
    pub fn earned_awards(&self) -> usize {
        self.walls.iter().map(TrophyWall::earned_slots).sum()
    }

    #[must_use]
    pub fn current_wall(&self) -> &TrophyWall {
        &self.walls[self.wall_idx]
    }

    #[must_use]
    pub fn current_shelf(&self) -> &TrophyShelf {
        &self.walls[self.wall_idx].shelves[self.shelf_idx]
    }

    #[must_use]
    pub fn current_slot(&self) -> &TrophySlot {
        &self.walls[self.wall_idx].shelves[self.shelf_idx].slots[self.col_idx]
    }

    /// Formats retail `0x005b4260` `"%s_Exit"` DLS event name for the active wall.
    #[must_use]
    pub fn exit_event_name(&self) -> String {
        format!("{}_Exit", self.current_wall().dls_name)
    }

    /// Proportional index remapping matching retail `CTrophyRoom::HandleMenuInput` (`0x005b4e60`).
    fn remap_proportional(idx: usize, old_len: usize, new_len: usize) -> usize {
        if new_len <= 1 || old_len <= 1 {
            return 0;
        }
        let frac = idx as f32 / old_len as f32;
        ((frac * new_len as f32).floor() as usize).min(new_len - 1)
    }

    /// Moves cursor up one shelf, proportionally remapping column index (`0x005b4e60`).
    pub fn move_up(&mut self) {
        if self.shelf_idx > 0 {
            let old_cols = self.current_shelf().slots.len();
            self.shelf_idx -= 1;
            let new_cols = self.current_shelf().slots.len();
            self.col_idx = Self::remap_proportional(self.col_idx, old_cols, new_cols);
        }
    }

    /// Moves cursor down one shelf, proportionally remapping column index (`0x005b4e60`).
    pub fn move_down(&mut self) {
        let max_shelf = self.current_wall().shelves.len().saturating_sub(1);
        if self.shelf_idx < max_shelf {
            let old_cols = self.current_shelf().slots.len();
            self.shelf_idx += 1;
            let new_cols = self.current_shelf().slots.len();
            self.col_idx = Self::remap_proportional(self.col_idx, old_cols, new_cols);
        }
    }

    /// Moves cursor left across the shelf, wrapping to the previous wall (`0x005b4c10`).
    pub fn move_left(&mut self) {
        if self.col_idx > 0 {
            self.col_idx -= 1;
        } else {
            self.prev_wall();
            self.col_idx = self.current_shelf().slots.len().saturating_sub(1);
        }
    }

    /// Moves cursor right across the shelf, wrapping to the next wall (`0x005b4b20`).
    pub fn move_right(&mut self) {
        let max_col = self.current_shelf().slots.len().saturating_sub(1);
        if self.col_idx < max_col {
            self.col_idx += 1;
        } else {
            self.next_wall();
            self.col_idx = 0;
        }
    }

    /// Transitions to the next trophy wall with proportional shelf/col remap and `"%s_%s"` DLS event (`0x005b4b20`).
    pub fn next_wall(&mut self) {
        let from_name = self.current_wall().dls_name;
        let old_shelves = self.current_wall().shelves.len();
        let old_cols = self.current_shelf().slots.len();
        self.wall_idx = (self.wall_idx + 1) % self.walls.len();
        let new_shelves = self.current_wall().shelves.len();
        self.shelf_idx = Self::remap_proportional(self.shelf_idx, old_shelves, new_shelves);
        let new_cols = self.current_shelf().slots.len();
        self.col_idx = Self::remap_proportional(self.col_idx, old_cols, new_cols);
        let to_name = self.current_wall().dls_name;
        self.last_dls_transition = Some(format!("{from_name}_{to_name}"));
    }

    /// Transitions to the previous trophy wall with proportional shelf/col remap and `"%s_%s"` DLS event (`0x005b4c10`).
    pub fn prev_wall(&mut self) {
        let from_name = self.current_wall().dls_name;
        let old_shelves = self.current_wall().shelves.len();
        let old_cols = self.current_shelf().slots.len();
        self.wall_idx = (self.wall_idx + self.walls.len() - 1) % self.walls.len();
        let new_shelves = self.current_wall().shelves.len();
        self.shelf_idx = Self::remap_proportional(self.shelf_idx, old_shelves, new_shelves);
        let new_cols = self.current_shelf().slots.len();
        self.col_idx = Self::remap_proportional(self.col_idx, old_cols, new_cols);
        let to_name = self.current_wall().dls_name;
        self.last_dls_transition = Some(format!("{from_name}_{to_name}"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundle4_trophy_cabinet_8_walls_151_slots_proportional_nav_and_awards() {
        let mut medals = [0u8; RALLY_SCHOOL_LESSON_COUNT];
        for m in &mut medals[..6] {
            *m = 3; // Basic gold -> unlocks Basic Diploma + 6 gold certificates
        }
        medals[6] = 2; // Silver
        medals[7] = 1; // Bronze

        let mut cab = TrophyCabinetState::from_progress(
            &medals,
            &[31, 32, 20],
            &[31],
            &[Some(1), None, Some(3), None, None, None],
            &[None, Some(2), Some(1)],
        );
        assert_eq!(cab.walls.len(), 8);
        assert_eq!(cab.total_awards(), 151);
        assert_eq!(cab.walls[0].total_slots(), 19);
        for w in 1..=6 {
            assert_eq!(cab.walls[w].total_slots(), 20);
        }
        assert_eq!(cab.walls[7].total_slots(), 12);

        // School wall awards: Basic Diploma (1) + 6 Basic + 2 Advanced = 9 earned.
        assert_eq!(cab.walls[0].earned_slots(), 9);
        assert!(cab.walls[0].shelves[0].slots[0].earned); // Basic Diploma
        assert!(!cab.walls[0].shelves[0].slots[1].earned); // Advanced Diploma locked

        // Australia (wall 1): 1st place -> all 4 plaques + SS1 record medal + SS1/SS2 finish badges = 7.
        assert_eq!(cab.walls[1].earned_slots(), 7);
        // Britain (wall 3): 3rd place -> bronze + souvenir plaques + SS1 (Map 20) finish badge = 3.
        assert_eq!(cab.walls[3].earned_slots(), 3);
        // Season (wall 7): Pro 2nd (3) + Novice 1st (4) = 7.
        assert_eq!(cab.walls[7].earned_slots(), 7);

        // Proportional column remap on School [2, 6, 6, 5]: col 1 of 2 -> col 3 of 6.
        cab.move_right();
        assert_eq!(cab.col_idx, 1);
        cab.move_down();
        assert_eq!(cab.shelf_idx, 1);
        assert_eq!(cab.col_idx, 3);
        // Wall wrap & DLS event string `"School_Australia"` / `"Australia_Exit"`.
        cab.next_wall();
        assert_eq!(cab.wall_idx, 1);
        assert_eq!(cab.last_dls_transition.as_deref(), Some("School_Australia"));
        assert_eq!(cab.exit_event_name(), "Australia_Exit");
    }
}
