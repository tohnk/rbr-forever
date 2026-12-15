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

/// Retail Rally School lesson BStrings keys (`0x007d3158..0x007d3358`, stride `0x20`).
pub const SCHOOL_LESSON_BSTRINGS_KEYS: [&str; RALLY_SCHOOL_LESSON_COUNT] = [
    "SU_BASIC_CNTR",
    "BD_AND_G_CHANGE",
    "BRK_T_GRAVEL",
    "POS_A_GEAR_CHNG",
    "QUAL_TRIAL",
    "TAKE_A_RIDE",
    "HBT_GRAVEL",
    "OVRS1_LFBR",
    "OVRS2_LO",
    "PWRSLIDE",
    "TAR_B_HANDLING",
    "BRK_T_TARMAC",
    "HBT_TARMAC",
    "SFT_SUSP",
    "HRD_SUSP",
    "SCND_FLICK",
    "SPST_TRIAL",
];

/// Retail Rally School lesson titles matching `0x007d3158..0x007d3358` in `Strings/bstrings.eng`.
pub const SCHOOL_LESSON_NAMES: [&str; RALLY_SCHOOL_LESSON_COUNT] = [
    "Start Up And Basic Controls",
    "Basic Driving and Changing Gear",
    "Brake Test: Gravel",
    "Road Positioning and Gears",
    "Qualification Trial",
    "High Speed Passenger Ride",
    "Handbrake Turn: Gravel",
    "Oversteer: Left Foot Braking",
    "Oversteer: Throttle Control",
    "Powerslide",
    "Basic Handling: Tarmac",
    "Brake Test: Tarmac",
    "Handbrake Turn: Tarmac",
    "Soft Suspension",
    "Hard Suspension",
    "Scandinavian Flick",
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
    /// Fractional vertical shelf position preserved across wall transitions (`RBR!0x005b4bd1`,
    /// `0x005b4cdd` `[esi+0x4]`, `A4-O5-4`).
    pub shelf_f: f32,
    pub col_idx: usize,
    /// Fractional horizontal shelf position preserved across vertical shelf transitions
    /// (`RBR!0x005b4e60` `[esi+0x8]`).
    pub col_f: f32,
    /// Last DLS camera transition event formatted by entry / `next_wall` / `prev_wall`
    /// (`"Enter_Season"` or `"%s_%s"`).
    pub last_dls_transition: Option<String>,
}

impl TrophyCabinetState {
    /// Derives all 8 walls (`151` total slots) from career profile & record-book progression
    /// matching `0x005b48e0`, `0x005b4760`, `0x005b44c0`, `0x005b43f0`, and `0x005b4940`.
    ///
    /// - `school_medals`: 17 lesson medal values (`RBR!0x00599790`: `0`=none, `2`=bronze [legacy `1`], `3`=silver, `4`=gold).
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
        // Exact `RBR!0x00565a80..0x00565adc` (`A4-O7-1`): Basic diploma gates on `B1..B5` (`0..5`;
        // `B6 TAKE_A_RIDE` is a demo ride with no diploma gate).
        let basic_done = school_medals[..5].iter().all(|&m| m >= 1);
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
                    1 | 2 => TrophyTier::Bronze,
                    3 => TrophyTier::Silver,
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
            // Retail `0x005b4af5` enters on Wall 7 (`"Season"`) with `"Enter_Season"` (`0x005b50f2`).
            wall_idx: 7,
            shelf_idx: 0,
            shelf_f: 0.0,
            col_idx: 0,
            col_f: 0.0,
            last_dls_transition: Some("Enter_Season".to_string()),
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

    /// Sets cursor indices explicitly and synchronizes fractional vertical/horizontal state.
    pub fn set_cursor(&mut self, wall_idx: usize, shelf_idx: usize, col_idx: usize) {
        self.wall_idx = wall_idx.min(self.walls.len().saturating_sub(1));
        self.shelf_idx = shelf_idx.min(self.current_wall().shelves.len().saturating_sub(1));
        self.shelf_f = self.shelf_idx as f32;
        self.col_idx = col_idx.min(self.current_shelf().slots.len().saturating_sub(1));
        self.col_f = self.col_idx as f32;
    }

    /// Proportional index remapping matching retail `CTrophyRoom::HandleMenuInput` (`0x005b4e60`).
    fn remap_proportional_f32(val: f32, old_len: usize, new_len: usize) -> (f32, usize) {
        if new_len <= 1 || old_len == 0 {
            return (0.0, 0);
        }
        let scaled = (val * (new_len as f32 / old_len as f32))
            .clamp(0.0, (new_len as f32 - 1e-4).max(0.0));
        let idx = (scaled.floor() as usize).min(new_len - 1);
        (scaled, idx)
    }

    /// Synchronizes `shelf_f` if an external caller directly mutated `shelf_idx` (`A4-O5-4`).
    fn sync_shelf_f(&mut self) {
        let max_shelf = self.current_wall().shelves.len().saturating_sub(1);
        self.shelf_idx = self.shelf_idx.min(max_shelf);
        if !self.shelf_f.is_finite()
            || self.shelf_f < 0.0
            || (self.shelf_f.floor() as usize) != self.shelf_idx
        {
            self.shelf_f = self.shelf_idx as f32;
        }
    }

    /// Synchronizes `col_f` if an external caller directly mutated `col_idx` (`R1-A4-1`).
    fn sync_col_f(&mut self) {
        let max_col = self.current_shelf().slots.len().saturating_sub(1);
        self.col_idx = self.col_idx.min(max_col);
        if !self.col_f.is_finite()
            || self.col_f < 0.0
            || (self.col_f.floor() as usize) != self.col_idx
        {
            self.col_f = self.col_idx as f32;
        }
    }

    /// Moves cursor up one shelf, proportionally remapping fractional column (`0x005b4d20`/`0x005b4e60`).
    /// Note: retail `0x005b4d80` decrements `[ecx+4]` by `1.0` preserving the fractional offset.
    pub fn move_up(&mut self) {
        self.sync_shelf_f();
        if self.shelf_idx > 0 {
            self.sync_col_f();
            let old_cols = self.current_shelf().slots.len();
            self.shelf_f = (self.shelf_f - 1.0).max(0.0);
            self.shelf_idx -= 1;
            let new_cols = self.current_shelf().slots.len();
            let (cf, ci) = Self::remap_proportional_f32(self.col_f, old_cols, new_cols);
            self.col_f = cf;
            self.col_idx = ci;
        }
    }

    /// Moves cursor down one shelf, proportionally remapping fractional column (`0x005b4d80`/`0x005b4e60`).
    /// Note: retail `0x005b4d20` increments `[ecx+4]` by `1.0` preserving the fractional offset.
    pub fn move_down(&mut self) {
        self.sync_shelf_f();
        let max_shelf = self.current_wall().shelves.len().saturating_sub(1);
        if self.shelf_idx < max_shelf {
            self.sync_col_f();
            let old_cols = self.current_shelf().slots.len();
            self.shelf_f = (self.shelf_f + 1.0).min((max_shelf as f32) + 0.9999);
            self.shelf_idx += 1;
            let new_cols = self.current_shelf().slots.len();
            let (cf, ci) = Self::remap_proportional_f32(self.col_f, old_cols, new_cols);
            self.col_f = cf;
            self.col_idx = ci;
        }
    }

    /// Moves cursor left across the shelf, stepping to the previous wall when `col_f < 1.0`
    /// (`RBR!0x005b4e30`: preserves fractional `col_f` across horizontal moves).
    pub fn move_left(&mut self) {
        self.sync_col_f();
        let max_col = self.current_shelf().slots.len().saturating_sub(1);
        if self.col_f >= 1.0 {
            self.col_f -= 1.0;
            self.col_idx = (self.col_f.floor() as usize).min(max_col);
        } else if self.wall_idx > 0 {
            self.prev_wall();
        }
    }

    /// Moves cursor right across the shelf, stepping to the next wall when `col_f >= n_cols - 1`
    /// (`RBR!0x005b4de0`: preserves fractional `col_f` across horizontal moves).
    pub fn move_right(&mut self) {
        self.sync_col_f();
        let max_col = self.current_shelf().slots.len().saturating_sub(1);
        if (max_col as f32) > self.col_f {
            self.col_f += 1.0;
            self.col_idx = (self.col_f.floor() as usize).min(max_col);
        } else if self.wall_idx + 1 < self.walls.len() {
            self.next_wall();
        }
    }

    /// Transitions to the next trophy wall clamped to `[0, 7]` with continuous fractional shelf
    /// remap (`0x005b4bd1`, `A4-O5-4`), `col = 0` reset (`0x005b4bb4`, `A4-O5-5`), and `"%s_%s"`
    /// DLS event (`0x005b4b20`, `0x005b4b47: cmp edx, 8; jge`).
    pub fn next_wall(&mut self) {
        if self.wall_idx + 1 >= self.walls.len() {
            return;
        }
        self.sync_shelf_f();
        let from_name = self.current_wall().dls_name;
        let old_shelves = self.current_wall().shelves.len();
        self.wall_idx += 1;
        let new_shelves = self.current_wall().shelves.len();
        let (sf, new_si) = Self::remap_proportional_f32(self.shelf_f, old_shelves, new_shelves);
        self.shelf_f = sf;
        self.shelf_idx = new_si;
        // `RBR!0x005b4bb4` (`NextWall(0)`): all live callers pass `arg0 = 0`, resetting `col = 0`.
        self.col_idx = 0;
        self.col_f = 0.0;
        let to_name = self.current_wall().dls_name;
        self.last_dls_transition = Some(format!("{from_name}_{to_name}"));
    }

    /// Transitions to the previous trophy wall clamped to `[0, 7]` with continuous fractional shelf
    /// remap (`0x005b4cdd`, `A4-O5-4`), `col = new_cols - 1` reset (`0x005b4ca1..0x005b4cb5`,
    /// `A4-O5-5`), and `"%s_%s"` DLS event (`0x005b4c10`, `0x005b4c34: test edx, edx; je`).
    pub fn prev_wall(&mut self) {
        if self.wall_idx == 0 {
            return;
        }
        self.sync_shelf_f();
        let from_name = self.current_wall().dls_name;
        let old_shelves = self.current_wall().shelves.len();
        self.wall_idx -= 1;
        let new_shelves = self.current_wall().shelves.len();
        let (sf, new_si) = Self::remap_proportional_f32(self.shelf_f, old_shelves, new_shelves);
        self.shelf_f = sf;
        self.shelf_idx = new_si;
        // `RBR!0x005b4ca1..0x005b4cb5` (`PrevWall(0)`): all live callers pass `arg0 = 0`,
        // resetting `col = new_cols - 1`.
        let new_cols = self.current_shelf().slots.len();
        self.col_idx = new_cols.saturating_sub(1);
        self.col_f = self.col_idx as f32;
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
            *m = 4; // Retail Gold (4) -> unlocks Basic Diploma + 6 gold certificates
        }
        medals[6] = 3; // Retail Silver (3)
        medals[7] = 2; // Retail Bronze (2)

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

        // Retail entry starts on Wall 7 (`Season`, `"Enter_Season"`), clamping at `[0, 7]`.
        assert_eq!(cab.wall_idx, 7);
        assert_eq!(cab.last_dls_transition.as_deref(), Some("Enter_Season"));
        cab.next_wall();
        assert_eq!(cab.wall_idx, 7, "next_wall must clamp at Wall 7 (0x005b4b47)");
        assert_eq!(cab.last_dls_transition.as_deref(), Some("Enter_Season"));
        // Moving right past Wall 7's last slot must stay at boundary (no wrap to School).
        cab.set_cursor(7, 0, 3);
        cab.move_right();
        assert_eq!((cab.wall_idx, cab.col_idx), (7, 3));

        // A4-O7-1 (`RBR!0x00565a80..0x00565adc`): Basic Diploma requires ONLY `B1..B5` (`..5`),
        // NOT `B6 TAKE_A_RIDE` (`[5]`).
        let mut medals_b1_b5 = [0u8; RALLY_SCHOOL_LESSON_COUNT];
        for m in &mut medals_b1_b5[..5] {
            *m = 2; // Bronze on B1..B5; B6 left at 0
        }
        let cab_b5 = TrophyCabinetState::from_progress(&medals_b1_b5, &[], &[], &[None; 6], &[None; 3]);
        assert!(
            cab_b5.walls[0].shelves[0].slots[0].earned,
            "A4-O7-1: B1..B5 completion must unlock Basic Diploma even when B6 == 0"
        );
        medals_b1_b5[4] = 0; // Missing B5
        let cab_b4 = TrophyCabinetState::from_progress(&medals_b1_b5, &[], &[], &[None; 6], &[None; 3]);
        assert!(
            !cab_b4.walls[0].shelves[0].slots[0].earned,
            "A4-O7-1: missing B5 must keep Basic Diploma locked"
        );

        // Navigate to School (wall 0) and verify left-edge clamp + fractional col round-trip.
        cab.set_cursor(0, 0, 0);
        cab.prev_wall();
        assert_eq!(cab.wall_idx, 0, "prev_wall must clamp at Wall 0 (0x005b4c34)");
        cab.move_left();
        assert_eq!((cab.wall_idx, cab.col_idx), (0, 0));
        // Retail lesson names match `0x007d3158` / `bstrings.eng`.
        assert!(cab.walls[0].shelves[1].slots[2].label.contains("Brake Test: Gravel"));
        assert!(cab.walls[0].shelves[1].slots[5].label.contains("High Speed Passenger Ride"));

        // Proportional column remap on School [2, 6, 6, 5]: col 1 of 2 -> col 3 of 6,
        // and fractional round-trip col 1 of 6 -> col 0 of 2 -> col 1 of 6.
        cab.move_right();
        assert_eq!(cab.col_idx, 1);
        cab.move_down();
        assert_eq!(cab.shelf_idx, 1);
        assert_eq!(cab.col_idx, 3);
        cab.set_cursor(0, 1, 1);
        cab.move_up();
        assert_eq!((cab.shelf_idx, cab.col_idx), (0, 0));
        cab.move_down();
        assert_eq!((cab.shelf_idx, cab.col_idx), (1, 1));
        // Wall step & DLS event string `"School_Australia"` / `"Australia_Exit"`.
        cab.next_wall();
        assert_eq!(cab.wall_idx, 1);
        assert_eq!(cab.col_idx, 0, "A4-O5-5: next_wall() resets col_idx to 0");
        assert_eq!(cab.last_dls_transition.as_deref(), Some("School_Australia"));
        assert_eq!(cab.exit_event_name(), "Australia_Exit");

        // `A4-O5-4`: Fractional `shelf_f` preserved across 3-shelf Wall 7 <-> 4-shelf Wall 6
        // round-trip (`2.0 -> 2.6667 -> 2.0`, landing back on shelf 2, NOT truncated to shelf 1).
        cab.set_cursor(7, 2, 0);
        cab.prev_wall();
        assert_eq!(cab.wall_idx, 6);
        assert_eq!(cab.shelf_idx, 2);
        assert!(
            (cab.shelf_f - (8.0 / 3.0)).abs() < 1e-4,
            "A4-O5-4: shelf_f must retain 2.6667, got {}",
            cab.shelf_f
        );
        // `A4-O5-5`: `prev_wall()` resets `col_idx` to `new_cols - 1` (`0x005b4ca1`).
        let w6_s2_cols = cab.current_shelf().slots.len();
        assert_eq!(
            cab.col_idx,
            w6_s2_cols - 1,
            "A4-O5-5: prev_wall() must land on rightmost slot (new_cols - 1)"
        );
        cab.next_wall();
        assert_eq!(cab.wall_idx, 7);
        assert_eq!(
            cab.shelf_idx, 2,
            "A4-O5-4: Wall 7 shelf 2 -> Wall 6 -> Wall 7 must return to shelf 2"
        );
        assert_eq!(
            cab.col_idx, 0,
            "A4-O5-5: next_wall() must land on leftmost slot 0"
        );

        // `A4-O6-1`: `move_right` / `move_left` (`RBR!0x005b4de0..0x005b4e53`) add/subtract `1.0`
        // directly on fractional `col_f` without snapping to integer `col_idx`.
        // Wall 0 (`Rally School`): shelf 2 has 6 slots, shelf 3 has 5 slots.
        cab.set_cursor(0, 2, 2);
        cab.move_down(); // col_f = 2.0 * (5 / 6) = 1.6667, col_idx = 1
        assert_eq!((cab.shelf_idx, cab.col_idx), (3, 1));
        assert!((cab.col_f - (5.0 / 3.0)).abs() < 1e-4);
        cab.move_right(); // col_f = 2.6667, col_idx = 2 (preserved fractional remainder)
        assert_eq!(cab.col_idx, 2);
        assert!((cab.col_f - (8.0 / 3.0)).abs() < 1e-4);
        cab.move_up(); // 2.6667 * (6 / 5) = 3.2 -> col_idx = 3 (snapped 2.0 would land on 2!)
        assert_eq!(
            (cab.shelf_idx, cab.col_idx),
            (2, 3),
            "A4-O6-1: move_right must preserve fractional col_f across vertical round-trip"
        );
        cab.move_left(); // 3.2 - 1.0 = 2.2 -> col_idx = 2
        assert_eq!(cab.col_idx, 2);
        assert!((cab.col_f - 2.2).abs() < 1e-3);

        // `R1-A4-1`: directly mutating `shelf_idx`/`col_idx` (e.g. clicking a narrower shelf's
        // rightmost slot `max_col`) must resync out-of-bounds `col_f` (and `shelf_f`) instead of
        // masking `col_f >= slots.len()` via `.min(max_col)` and sticking `move_left()` for N clicks!
        cab.set_cursor(1, 2, 7); // Wall 1 (`Australia`, shelf lens `[2, 2, 8, 8]`), col_f = 7.0
        cab.shelf_idx = 0;
        cab.col_idx = 1; // `max_col = 1` on 2-slot shelf 0 while stale `col_f == 7.0`
        cab.move_left();
        assert_eq!(
            cab.col_idx, 0,
            "R1-A4-1: single move_left() after clicking narrower shelf max_col must step immediately to col 0"
        );
        assert!((cab.col_f - 0.0).abs() < 1e-6);
        // Symmetric check for `sync_shelf_f` when directly mutating `wall_idx` onto 3-shelf Wall 7.
        cab.set_cursor(6, 3, 0); // 4-shelf wall, shelf_f = 3.0
        cab.wall_idx = 7; // 3-shelf wall (`max_shelf = 2`)
        cab.shelf_idx = 2;
        cab.move_up();
        assert_eq!(
            cab.shelf_idx, 1,
            "R1-A4-1: sync_shelf_f must resync out-of-bounds shelf_f before move_up()"
        );
        assert!((cab.shelf_f - 1.0).abs() < 1e-6);
    }
}
