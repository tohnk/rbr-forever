//! Multi-stage Rally, Championship Season, AI leaderboard simulation, and timed Service Park.
//!
//! Driven directly by shipped RBR assets:
//! - `season.dat` ([`rbr_formats::season::SeasonData`]): 6 championship rallies × 3 tiers × 7 stages
//! - `Misc/ai/aidrv.ini` ([`rbr_formats::season::AiDriverRoster`]): 14 AI competitors
//! - `Misc/times.ini` & `Misc/rbctimes.ini` ([`rbr_formats::season::StageParTimes`]): reference times
//! - `Physics/<car>/repair.ini` ([`rbr_formats::season::RepairPartTree`]): hierarchical repair times
//!   and exact mechanic skill / damage multipliers (`RBR!0x005b0dc0`, `0x0058d790`)

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use rbr_formats::catalog::GameCatalog;
use rbr_formats::ini::IniDoc;
use rbr_formats::season::{
    AiDriverRoster, RepairPartTree, SeasonData, SeasonRally, StageParTimes,
};
use rbr_physics::VehicleDamageState;

/// WRC-style championship points awarded to the top 8 rally finishers.
pub const CHAMPIONSHIP_POINTS: [u32; 8] = [10, 8, 6, 5, 4, 3, 2, 1];

/// Penalty seconds per started minute over the allowed Service Park window (`MSG_REPAIR_PEN`).
pub const SERVICE_OVERTIME_PENALTY_PER_MIN_S: f32 = 10.0;

/// One stage inside a multi-stage rally itinerary.
#[derive(Debug, Clone)]
pub struct RallyStageEntry {
    pub stage_index: usize,
    pub stage_id: u32,
    pub stage_spec: String,
    pub stage_name: String,
    pub surface_hint: String,
    pub condition: String,
    pub hour: u8,
    pub minute: u8,
    pub par_time_s: f32,
    /// If `Some(mins)`, a timed Service Park opens immediately after completing this stage.
    pub service_after_minutes: Option<u32>,
}

/// Authentic RBR AI rally-radio incident bulletin categories (`RBR!0x00591c80`,
/// `CAIBulletinEvent{Shaken,Accident,DamageHurt,DamageRetire,Dead,FalseStart,ServicePenalty}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiBulletinKind {
    Uneventful,
    Shaken,
    Accident,
    DamageHurt,
    DamageRetire,
    MechanicalFailure,
    FalseStart,
    ServicePenalty,
}

impl AiBulletinKind {
    #[must_use]
    pub const fn tag(self) -> &'static str {
        match self {
            Self::Uneventful => "CLEAN",
            Self::Shaken => "SHAKEN",
            Self::Accident => "ACCIDENT",
            Self::DamageHurt => "DAMAGE",
            Self::DamageRetire => "RET/DMG",
            Self::MechanicalFailure => "RET/MECH",
            Self::FalseStart => "JUMP +10S",
            Self::ServicePenalty => "SERV PEN",
        }
    }
}

/// One deterministic AI stage incident bulletin (`RBR!0x00591c80`, `CAICarDmgPenaltyTable` `0x005c9240`).
#[derive(Debug, Clone, PartialEq)]
pub struct AiStageBulletin {
    pub driver_name: String,
    pub stage_name: String,
    /// Stage section label (`"FIRST"`, `"MIDDLE"`, or `"LAST"` — `SECTION_FIRST/MIDDLE/LAST`).
    pub section: &'static str,
    pub kind: AiBulletinKind,
    pub time_loss_s: f32,
    pub retired: bool,
    pub headline: String,
}

/// One competitor row in a rally or championship standings table.
#[derive(Debug, Clone, PartialEq)]
pub struct StandingEntry {
    pub driver_name: String,
    pub codriver: String,
    pub is_player: bool,
    pub last_stage_time_s: f32,
    pub total_time_s: f32,
    pub championship_points: u32,
    pub retired: bool,
}

/// One selectable repair item inside a timed Service Park session.
#[derive(Debug, Clone)]
pub struct ServiceRepairItem {
    pub part_name: String,
    pub physics_id: i32,
    pub importance: i32,
    pub damage_01: f32,
    pub repair_time_s: f32,
    pub selected: bool,
}

/// Active timed Service Park session between rally legs (`RBR!0x005b0dc0`, `NGP!0x100f3f44`, `0x0058d790`).
#[derive(Debug, Clone)]
pub struct ServiceParkSession {
    pub rally_name: String,
    pub completed_stage_index: usize,
    pub allowed_minutes: u32,
    pub skill_tier: usize,
    /// Team mechanic crew size (`1..=6`; larger crews repair strictly faster per `RBR!0x005b0dc0` + `NGP!0x100f3f44`).
    pub mechanic_count: usize,
    pub items: Vec<ServiceRepairItem>,
}

impl ServiceParkSession {
    /// Builds a Service Park job list from the live [`VehicleDamageState`] and optional car `repair.ini`.
    #[must_use]
    pub fn from_damage(
        rally_name: String,
        completed_stage_index: usize,
        tree: Option<&RepairPartTree>,
        damage: &VehicleDamageState,
        allowed_minutes: u32,
        skill_tier: usize,
        mechanic_count: usize,
    ) -> Self {
        let mechanic_count = mechanic_count.clamp(1, rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len());
        let mut items = Vec::new();
        let mut covered_channels = Vec::new();
        if let Some(t) = tree {
            for part in t.all_parts() {
                let Some(ch) = VehicleDamageState::repair_channel_for_part(&part.name) else {
                    continue;
                };
                if covered_channels.contains(&ch) {
                    continue;
                }
                let d = damage.channel_damage_01(ch);
                if d > 0.01 {
                    let time_s = part.scaled_repair_time_s(d, skill_tier, mechanic_count);
                    covered_channels.push(ch);
                    items.push(ServiceRepairItem {
                        part_name: part.name.clone(),
                        physics_id: part.physics_id,
                        importance: part.importance,
                        damage_01: d,
                        repair_time_s: time_s,
                        selected: true,
                    });
                }
            }
        }
        // Fallback standard subsystem list for any modeled damaged channel not covered by
        // `repair.ini` (or when no `repair.ini` is available). Deduplicated by canonical
        // `RepairChannel` so no modeled channel is ever billed twice.
        let fallback_parts = [
            ("EngineBlock", 23, 10, 320.0f32),
            ("Radiator", 10, 9, 150.0),
            ("Turbo", 20, 8, 220.0),
            ("OilSump", 13, 9, 180.0),
            ("Gearbox", 30, 8, 280.0),
            ("Clutch", 32, 7, 240.0),
            ("DamperLF", 101, 7, 130.0),
            ("DamperRF", 121, 7, 130.0),
            ("DamperLB", 141, 7, 130.0),
            ("DamperRB", 161, 7, 130.0),
            ("TopMount_LF", 110, 6, 120.0),
            ("TopMount_RF", 130, 6, 120.0),
            ("TopMount_LR", 150, 6, 120.0),
            ("TopMount_RR", 170, 6, 120.0),
            ("HubLF", 111, 6, 140.0),
            ("HubRF", 131, 6, 140.0),
            ("HubLB", 151, 6, 140.0),
            ("HubRB", 171, 6, 140.0),
            ("FrontBumper", 50, 2, 110.0),
            ("RearBumper", 51, 2, 110.0),
            ("Bonnet", 44, 3, 120.0),
            ("RearWing", 52, 4, 120.0),
            ("LeftDoor", 40, 2, 110.0),
            ("RightDoor", 42, 2, 110.0),
            ("Exhaust", 46, 2, 100.0),
            ("Windshield", 28, 5, 110.0),
            ("Headlights", 53, 3, 90.0),
            ("Bodywork", 29, 3, 210.0),
        ];
        for (name, pid, imp, base_s) in fallback_parts {
            let Some(ch) = VehicleDamageState::repair_channel_for_part(name) else {
                continue;
            };
            if covered_channels.contains(&ch) {
                continue;
            }
            let d = damage.channel_damage_01(ch);
            if d > 0.01 {
                let skill_mul = rbr_formats::season::REPAIR_SKILL_MULTIPLIERS
                    [skill_tier.min(rbr_formats::season::REPAIR_SKILL_MULTIPLIERS.len() - 1)];
                let crew_idx = mechanic_count
                    .saturating_sub(1)
                    .min(rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
                let crew_mul = rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
                covered_channels.push(ch);
                items.push(ServiceRepairItem {
                    part_name: name.to_string(),
                    physics_id: pid,
                    importance: imp,
                    damage_01: d,
                    repair_time_s: base_s * skill_mul * crew_mul,
                    selected: true,
                });
            }
        }
        items.sort_by(|a, b| {
            b.importance
                .cmp(&a.importance)
                .then_with(|| b.damage_01.total_cmp(&a.damage_01))
        });
        Self {
            rally_name,
            completed_stage_index,
            allowed_minutes,
            skill_tier,
            mechanic_count,
            items,
        }
    }

    /// Total repair duration in seconds for all currently checked items.
    #[must_use]
    pub fn selected_repair_time_s(&self) -> f32 {
        self.items
            .iter()
            .filter(|i| i.selected)
            .map(|i| i.repair_time_s)
            .sum()
    }

    /// Allowed service duration in seconds.
    #[must_use]
    pub const fn allowed_seconds(&self) -> f32 {
        (self.allowed_minutes * 60) as f32
    }

    /// Overtime duration beyond allowed service window (0 if within limit).
    #[must_use]
    pub fn overtime_seconds(&self) -> f32 {
        (self.selected_repair_time_s() - self.allowed_seconds()).max(0.0)
    }

    /// Authentic RBR overtime penalty in seconds (`10 s` per started minute over allowed window,
    /// matching `MSG_REPAIR_PEN` in `RBR!0x0058d790`).
    #[must_use]
    pub fn overtime_penalty_s(&self) -> f32 {
        let over = self.overtime_seconds();
        if over <= 0.0 {
            0.0
        } else {
            (over / 60.0).ceil() * SERVICE_OVERTIME_PENALTY_PER_MIN_S
        }
    }

    /// Toggles repair checkbox at `index`.
    pub fn toggle_item(&mut self, index: usize) {
        if let Some(item) = self.items.get_mut(index) {
            item.selected = !item.selected;
        }
    }

    /// Applies all checked repairs to `damage` and returns any Service Park overtime penalty (s).
    pub fn apply_repairs(&self, damage: &mut VehicleDamageState) -> f32 {
        for item in &self.items {
            if item.selected {
                damage.repair_part(&item.part_name);
            }
        }
        self.overtime_penalty_s()
    }
}

/// Complete offline Multi-Stage Rally / Championship Season state with persistent cross-stage damage.
#[derive(Debug, Clone)]
pub struct RallyCampaign {
    pub title: String,
    pub season_tier: u8,
    pub rally_index: usize,
    pub total_rallies: usize,
    pub current_stage_idx: usize,
    pub itinerary: Vec<RallyStageEntry>,
    pub standings: Vec<StandingEntry>,
    pub championship_points: BTreeMap<String, u32>,
    pub persistent_damage: VehicleDamageState,
    pub active_service_park: Option<ServiceParkSession>,
    pub rally_finished: bool,
    pub player_name: String,
    /// Team mechanic skill tier (`0..=4`: Inexperienced..Expert, `RBR!0x005b0dc0`).
    pub mechanic_skill_tier: usize,
    /// Team mechanic crew size (`1..=6`, `RBR!0x005b0dc0` + `NGP!0x100f3f44`).
    pub mechanic_count: usize,
    /// AI stage incident & retirement bulletins generated after the most recent stage (`RBR!0x00591c80`).
    pub last_stage_bulletins: Vec<AiStageBulletin>,
    ai_roster: AiDriverRoster,
}

impl RallyCampaign {
    /// Constructs a Multi-Stage Rally from a `season.dat` [`SeasonRally`], mapping its numeric
    /// stage IDs onto installed stages in [`GameCatalog`] and par times in [`StageParTimes`].
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn from_season_rally(
        rally: &SeasonRally,
        rally_index: usize,
        total_rallies: usize,
        season_tier: u8,
        catalog: &GameCatalog,
        par_times: &StageParTimes,
        ai_roster: AiDriverRoster,
        player_name: &str,
    ) -> Self {
        let slots = rally.stages_for_tier(season_tier);
        let mut itinerary = Vec::new();
        for (idx, slot) in slots.iter().enumerate() {
            let exact_prefix = format!("track-{}_", slot.stage_id);
            let exact_stem = format!("track-{}", slot.stage_id);
            let exact_num = slot.stage_id.to_string();
            let matched = catalog.stages.iter().find(|s| {
                let low = s.spec.replace('\\', "/").to_ascii_lowercase();
                let leaf = low.rsplit('/').next().unwrap_or(low.as_str());
                leaf.starts_with(&exact_prefix) || leaf == exact_stem || low == exact_num
            });
            let (stage_spec, stage_name, surface_hint) = if let Some(st) = matched {
                (
                    st.spec.clone(),
                    st.display_name.clone(),
                    st.surface_hint.clone(),
                )
            } else if let Some(fallback) = catalog.stages.get(idx % catalog.stages.len().max(1)) {
                (
                    fallback.spec.clone(),
                    format!("SS{} {} (#{})", idx + 1, fallback.display_name, slot.stage_id),
                    fallback.surface_hint.clone(),
                )
            } else {
                (
                    slot.stage_id.to_string(),
                    format!("SS{} Stage {}", idx + 1, slot.stage_id),
                    "Gravel".to_string(),
                )
            };

            let condition = if rally.setup.rain_chance >= 60.0 && (idx % 2 == 1) {
                "wet".to_string()
            } else if rally.setup.rain_chance >= 30.0 && (idx % 3 == 2) {
                "damp".to_string()
            } else {
                "dry".to_string()
            };
            let par_time_s = par_times
                .get(slot.stage_id)
                .map_or(240.0, |t| t.finish_s);
            // Service Park opens every 2 stages (authentic WRC/RBR 2-stage service legs, 30 min window).
            let is_last = idx + 1 >= slots.len();
            let service_after_minutes = if !is_last && (idx % 2 == 1) {
                Some(30)
            } else {
                None
            };

            itinerary.push(RallyStageEntry {
                stage_index: idx,
                stage_id: slot.stage_id,
                stage_spec,
                stage_name,
                surface_hint,
                condition,
                hour: slot.hour,
                minute: slot.minute,
                par_time_s,
                service_after_minutes,
            });
        }

        let mut standings = Vec::with_capacity(ai_roster.drivers.len() + 1);
        standings.push(StandingEntry {
            driver_name: player_name.to_string(),
            codriver: "Co-Driver".to_string(),
            is_player: true,
            last_stage_time_s: 0.0,
            total_time_s: 0.0,
            championship_points: 0,
            retired: false,
        });
        for drv in &ai_roster.drivers {
            standings.push(StandingEntry {
                driver_name: drv.name.clone(),
                codriver: drv.codriver.clone(),
                is_player: false,
                last_stage_time_s: 0.0,
                total_time_s: 0.0,
                championship_points: 0,
                retired: false,
            });
        }

        Self {
            title: format!("{} Rally (Season {})", rally.name, season_tier),
            season_tier,
            rally_index,
            total_rallies,
            current_stage_idx: 0,
            itinerary,
            standings,
            championship_points: BTreeMap::new(),
            persistent_damage: VehicleDamageState::default(),
            active_service_park: None,
            rally_finished: false,
            player_name: player_name.to_string(),
            mechanic_skill_tier: (usize::from(season_tier) + 1).min(4),
            mechanic_count: (usize::from(season_tier) + 2).clamp(1, 6),
            last_stage_bulletins: Vec::new(),
            ai_roster,
        }
    }

    /// Builds a full Championship rally from `SeasonData` by index (`0..season.rallies.len()`).
    #[must_use]
    pub fn from_season_index(
        season: &SeasonData,
        rally_index: usize,
        season_tier: u8,
        catalog: &GameCatalog,
        par_times: &StageParTimes,
        ai_roster: AiDriverRoster,
        player_name: &str,
    ) -> Option<Self> {
        let rally = season.rallies.get(rally_index)?;
        Some(Self::from_season_rally(
            rally,
            rally_index,
            season.rallies.len(),
            season_tier,
            catalog,
            par_times,
            ai_roster,
            player_name,
        ))
    }

    /// Seeds carried-over Championship points from prior rallies in the same season into both the
    /// campaign-level `championship_points` map and each matching entry in `standings`.
    pub fn seed_championship_points(&mut self, prior_points: &BTreeMap<String, u32>) {
        self.championship_points = prior_points.clone();
        for entry in &mut self.standings {
            entry.championship_points = prior_points
                .get(&entry.driver_name)
                .copied()
                .unwrap_or(0);
        }
    }

    /// Builder-style helper returning `self` seeded with prior-rally Championship points.
    #[must_use]
    pub fn with_prior_championship_points(
        mut self,
        prior_points: &BTreeMap<String, u32>,
    ) -> Self {
        self.seed_championship_points(prior_points);
        self
    }

    #[must_use]
    pub fn current_stage(&self) -> Option<&RallyStageEntry> {
        self.itinerary.get(self.current_stage_idx)
    }

    /// Records the player's completed stage time and live vehicle damage, simulates AI competitor
    /// stage times deterministically from `aidrv.ini` skill profiles + `times.ini` par times,
    /// updates standings, and opens the timed Service Park if scheduled after this stage.
    pub fn record_player_stage_finish(
        &mut self,
        stage_time_s: f32,
        penalties_s: f32,
        damage_after_stage: VehicleDamageState,
        repair_tree: Option<&RepairPartTree>,
    ) {
        if self.rally_finished || self.active_service_park.is_some() {
            return;
        }
        let Some(stage) = self.itinerary.get(self.current_stage_idx).cloned() else {
            self.rally_finished = true;
            return;
        };
        let player_total_stage = stage_time_s + penalties_s;
        let wet = stage.condition != "dry";

        self.persistent_damage = damage_after_stage;
        self.last_stage_bulletins.clear();

        for entry in &mut self.standings {
            if entry.is_player {
                entry.last_stage_time_s = player_total_stage;
                entry.total_time_s += player_total_stage;
            } else if !entry.retired {
                let skill = self
                    .ai_roster
                    .drivers
                    .iter()
                    .find(|d| d.name == entry.driver_name)
                    .map_or(0.65, |d| d.surface_skill_01(&stage.surface_hint, wet));
                // Deterministic pseudo-variation per (driver, stage) so standings stay realistic & repeatable.
                let hash = simple_str_hash(&entry.driver_name)
                    .wrapping_add(stage.stage_id.wrapping_mul(2654435761))
                    .wrapping_add((self.current_stage_idx as u32).wrapping_mul(0x9e37_79b9));
                let jitter = ((hash % 1000) as f32 / 1000.0 - 0.5) * 0.04;
                // Best AI drivers (skill ~0.95) match par time; lower-ranked drivers are up to +14% slower.
                let pace_mul = (1.14 - 0.16 * skill + jitter).clamp(0.96, 1.22);
                let mut ai_time = stage.par_time_s * pace_mul;

                // Authentic AI accident / damage / retirement roll (`RBR!0x00591c80`, `CAICarDmgPenaltyTable` `0x005c9240`):
                // wet conditions and lower driver skill raise incident probability cleanly.
                let incident_roll = ((hash >> 10) % 1000) as f32 / 1000.0;
                let risk_scale = (1.35 - 0.70 * skill) * if wet { 1.30 } else { 1.0 };
                let sec = match (hash >> 20) % 3 {
                    0 => "FIRST",
                    1 => "MIDDLE",
                    _ => "LAST",
                };
                if incident_roll < 0.022 * risk_scale {
                    entry.retired = true;
                    entry.last_stage_time_s = 0.0;
                    let (kind, verb) = if (hash & 1) == 0 {
                        (AiBulletinKind::DamageRetire, "RETIRED (CRASH DAMAGE)")
                    } else {
                        (AiBulletinKind::MechanicalFailure, "RETIRED (MECHANICAL)")
                    };
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: sec,
                        kind,
                        time_loss_s: 0.0,
                        retired: true,
                        headline: format!("{} {verb} IN {sec} SECTOR", entry.driver_name),
                    });
                } else if incident_roll < 0.060 * risk_scale {
                    let pen = 18.0 + ((hash >> 4) % 24) as f32;
                    ai_time += pen;
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: sec,
                        kind: AiBulletinKind::Accident,
                        time_loss_s: pen,
                        retired: false,
                        headline: format!("{} OFF-ROAD ACCIDENT (+{pen:.0}S) IN {sec} SECTOR", entry.driver_name),
                    });
                    entry.last_stage_time_s = ai_time;
                    entry.total_time_s += ai_time;
                } else if incident_roll < 0.115 * risk_scale {
                    let pen = 5.0 + ((hash >> 4) % 9) as f32;
                    ai_time += pen;
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: sec,
                        kind: AiBulletinKind::Shaken,
                        time_loss_s: pen,
                        retired: false,
                        headline: format!("{} SHAKEN BY NEAR MISS (+{pen:.0}S)", entry.driver_name),
                    });
                    entry.last_stage_time_s = ai_time;
                    entry.total_time_s += ai_time;
                } else if incident_roll < 0.135 * risk_scale {
                    ai_time += 10.0;
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: "FIRST",
                        kind: AiBulletinKind::FalseStart,
                        time_loss_s: 10.0,
                        retired: false,
                        headline: format!("{} JUMP START PENALTY (+10S)", entry.driver_name),
                    });
                    entry.last_stage_time_s = ai_time;
                    entry.total_time_s += ai_time;
                } else {
                    entry.last_stage_time_s = ai_time;
                    entry.total_time_s += ai_time;
                }
            }
        }

        self.standings.sort_by(|a, b| {
            a.retired
                .cmp(&b.retired)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });

        if let Some(service_mins) = stage.service_after_minutes {
            self.active_service_park = Some(ServiceParkSession::from_damage(
                self.title.clone(),
                self.current_stage_idx,
                repair_tree,
                &self.persistent_damage,
                service_mins,
                self.mechanic_skill_tier,
                self.mechanic_count,
            ));
        } else {
            self.advance_stage();
        }
    }

    /// Commits the active Service Park repairs onto `persistent_damage`, applies any overtime
    /// penalty to the player's rally total time, closes Service Park, and advances to the next stage.
    pub fn commit_service_park(&mut self) -> f32 {
        let Some(sp) = self.active_service_park.take() else {
            return 0.0;
        };
        let penalty_s = sp.apply_repairs(&mut self.persistent_damage);
        if penalty_s > 0.0
            && let Some(player) = self.standings.iter_mut().find(|s| s.is_player)
        {
            player.total_time_s += penalty_s;
        }
        self.standings.sort_by(|a, b| {
            a.retired
                .cmp(&b.retired)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });
        self.advance_stage();
        penalty_s
    }

    fn advance_stage(&mut self) {
        if self.current_stage_idx + 1 >= self.itinerary.len() {
            self.rally_finished = true;
            // Award WRC championship points only to classified (non-retired) finishers.
            for (rank, entry) in self
                .standings
                .iter_mut()
                .filter(|e| !e.retired)
                .enumerate()
            {
                let pts = CHAMPIONSHIP_POINTS.get(rank).copied().unwrap_or(0);
                entry.championship_points += pts;
                *self
                    .championship_points
                    .entry(entry.driver_name.clone())
                    .or_insert(0) += pts;
            }
        } else {
            self.current_stage_idx += 1;
        }
    }

    /// Current overall rally rank of the player (`1`-based).
    #[must_use]
    pub fn player_position(&self) -> usize {
        self.standings
            .iter()
            .position(|s| s.is_player)
            .map_or(1, |i| i + 1)
    }

    /// Saves campaign summary & points progress to an INI file under `out/saves/campaign.ini`.
    pub fn save_summary(&self, path: &Path) -> std::io::Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let mut out = String::new();
        out.push_str("[Campaign]\n");
        out.push_str(&format!("title = \"{}\"\n", self.title));
        out.push_str(&format!("rally_index = {}\n", self.rally_index));
        out.push_str(&format!("season_tier = {}\n", self.season_tier));
        out.push_str(&format!("current_stage_idx = {}\n", self.current_stage_idx));
        out.push_str(&format!("rally_finished = {}\n", u8::from(self.rally_finished)));
        out.push_str(&format!(
            "overall_damage = {:.4}\n",
            self.persistent_damage.overall_damage_01()
        ));
        out.push_str("\n[Standings]\n");
        for (i, s) in self.standings.iter().enumerate() {
            out.push_str(&format!(
                "pos_{:02} = \"{}|{:.2}|{}\"\n",
                i + 1,
                s.driver_name,
                s.total_time_s,
                s.championship_points
            ));
        }
        fs::write(path, out)
    }

    /// Reads the saved championship rally index and points summary if present.
    #[must_use]
    pub fn load_saved_points(path: &Path) -> BTreeMap<String, u32> {
        let Ok(bytes) = fs::read(path) else {
            return BTreeMap::new();
        };
        let doc = IniDoc::parse_bytes(&bytes);
        let mut out = BTreeMap::new();
        if let Some(sec) = doc.section("Standings") {
            for rank in 1..=32 {
                let Some(raw) = sec.get_unquoted(&format!("pos_{rank:02}")) else {
                    continue;
                };
                let parts: Vec<&str> = raw.split('|').collect();
                if parts.len() == 3
                    && let Ok(pts) = parts[2].parse::<u32>()
                {
                    out.insert(parts[0].to_string(), pts);
                }
            }
        }
        out
    }
}

/// Multi-driver Hotseat or Richard Burns Challenge (RBC) mode (`CHotSeatRallyStageResultsUI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HotseatMode {
    /// 2–4 local drivers taking turns on the same stage(s).
    Hotseat,
    /// Single or multi-driver Richard Burns Challenge comparing directly against `Misc/rbctimes.ini`.
    RbcChallenge,
}

/// One driver's cumulative Hotseat / RBC session entry.
#[derive(Debug, Clone, PartialEq)]
pub struct HotseatDriver {
    pub name: String,
    pub total_time_s: f32,
    pub last_stage_time_s: Option<f32>,
    pub penalties_s: f32,
    pub is_richard_burns_par: bool,
}

/// Turn-based Hotseat / Richard Burns Challenge (RBC) session tracker.
#[derive(Debug, Clone)]
pub struct HotseatSession {
    pub mode: HotseatMode,
    pub stage_spec: String,
    pub stage_name: String,
    pub condition: String,
    pub rbc_target_s: Option<f32>,
    pub drivers: Vec<HotseatDriver>,
    pub active_driver_idx: usize,
    pub round_complete: bool,
}

impl HotseatSession {
    /// Creates a 2–4 player local Hotseat session on `stage_spec`.
    #[must_use]
    pub fn new_hotseat(
        stage_spec: String,
        stage_name: String,
        condition: String,
        driver_names: Vec<String>,
    ) -> Self {
        let mut names = driver_names;
        if names.is_empty() {
            names.push("DRIVER 1".to_string());
        }
        if names.len() == 1 {
            let p2 = if names[0].eq_ignore_ascii_case("DRIVER 2") {
                "DRIVER 1".to_string()
            } else {
                "DRIVER 2".to_string()
            };
            names.push(p2);
        }
        let drivers = names
            .into_iter()
            .take(4)
            .map(|name| HotseatDriver {
                name,
                total_time_s: 0.0,
                last_stage_time_s: None,
                penalties_s: 0.0,
                is_richard_burns_par: false,
            })
            .collect();
        Self {
            mode: HotseatMode::Hotseat,
            stage_spec,
            stage_name,
            condition,
            rbc_target_s: None,
            drivers,
            active_driver_idx: 0,
            round_complete: false,
        }
    }

    /// Creates a Richard Burns Challenge session benchmarking the player against `rbctimes.ini`.
    #[must_use]
    pub fn new_rbc(
        stage_spec: String,
        stage_name: String,
        condition: String,
        player_name: String,
        rbc_target_s: f32,
    ) -> Self {
        let drivers = vec![
            HotseatDriver {
                name: player_name,
                total_time_s: 0.0,
                last_stage_time_s: None,
                penalties_s: 0.0,
                is_richard_burns_par: false,
            },
            HotseatDriver {
                name: "RICHARD BURNS (RBC)".to_string(),
                total_time_s: rbc_target_s,
                last_stage_time_s: Some(rbc_target_s),
                penalties_s: 0.0,
                is_richard_burns_par: true,
            },
        ];
        Self {
            mode: HotseatMode::RbcChallenge,
            stage_spec,
            stage_name,
            condition,
            rbc_target_s: Some(rbc_target_s),
            drivers,
            active_driver_idx: 0,
            round_complete: false,
        }
    }

    #[must_use]
    pub fn active_driver_name(&self) -> &str {
        self.drivers
            .get(self.active_driver_idx)
            .map_or("DRIVER", |d| d.name.as_str())
    }

    /// Records the active driver's stage run and advances to the next human driver (or completes the round).
    pub fn record_active_driver_run(&mut self, raw_time_s: f32, penalties_s: f32) -> String {
        if self.round_complete {
            return if self.mode == HotseatMode::RbcChallenge {
                "RBC SESSION ALREADY COMPLETE".to_string()
            } else {
                "HOTSEAT ROUND ALREADY COMPLETE".to_string()
            };
        }
        let total = raw_time_s + penalties_s;
        if let Some(d) = self.drivers.get_mut(self.active_driver_idx) {
            d.last_stage_time_s = Some(total);
            d.total_time_s += total;
            d.penalties_s += penalties_s;
        }
        // Advance to next non-par driver.
        let mut next = self.active_driver_idx + 1;
        while next < self.drivers.len() && self.drivers[next].is_richard_burns_par {
            next += 1;
        }
        if next >= self.drivers.len() {
            self.round_complete = true;
            if self.mode == HotseatMode::RbcChallenge
                && let Some(target) = self.rbc_target_s
            {
                let diff = total - target;
                if diff <= 0.0 {
                    format!("RBC VICTORY! BEAT RICHARD BURNS BY {:.2}S", -diff)
                } else {
                    format!("RBC FINISH: +{diff:.2}S BEHIND RICHARD BURNS")
                }
            } else {
                let leader = self.sorted_standings();
                format!(
                    "HOTSEAT WINNER: {} ({})",
                    leader[0].name,
                    crate::format_stage_time(leader[0].total_time_s)
                )
            }
        } else {
            self.active_driver_idx = next;
            format!("NEXT HOTSEAT DRIVER: {}", self.drivers[next].name)
        }
    }

    #[must_use]
    pub fn sorted_standings(&self) -> Vec<HotseatDriver> {
        let mut s = self.drivers.clone();
        s.sort_by(|a, b| {
            let a_done = a.last_stage_time_s.is_some();
            let b_done = b.last_stage_time_s.is_some();
            b_done
                .cmp(&a_done)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });
        s
    }
}

fn simple_str_hash(s: &str) -> u32 {
    let mut h = 2166136261u32;
    for b in s.bytes() {
        h ^= u32::from(b);
        h = h.wrapping_mul(16777619);
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::season::{AiDriverProfile, SeasonRallySetup, SeasonStageSlot};

    #[test]
    fn service_park_repairs_damage_and_computes_overtime_penalty() {
        let mut dmg = VehicleDamageState {
            radiator_damage: 0.85,
            turbo_damage: 0.75,
            engine_health: 0.40,
            ..VehicleDamageState::default()
        };
        dmg.damper_fade[0] = 0.65;

        let sp = ServiceParkSession::from_damage(
            "England".to_string(),
            1,
            None,
            &dmg,
            1, // tiny 1-minute service window to force overtime penalty
            0, // slowest mechanic tier (Inexperienced, 1.80x)
            1, // single mechanic crew (0.525x -> highest repair time)
        );
        let sp_full_crew = ServiceParkSession::from_damage(
            "England".to_string(),
            1,
            None,
            &dmg,
            1,
            0,
            6, // full 6-mechanic crew (0.075x -> 7x faster than 1 mechanic)
        );
        assert!(
            sp_full_crew.selected_repair_time_s() < sp.selected_repair_time_s() * 0.2,
            "6 mechanics must repair ~7x faster than 1 mechanic: {} vs {}",
            sp_full_crew.selected_repair_time_s(),
            sp.selected_repair_time_s()
        );
        assert!(sp.items.len() >= 4);
        assert!(sp.selected_repair_time_s() > 60.0);
        let penalty = sp.overtime_penalty_s();
        assert!(penalty >= 10.0, "expected >=10s overtime penalty, got {penalty}");

        let applied_pen = sp.apply_repairs(&mut dmg);
        assert!((applied_pen - penalty).abs() < 1e-3);
        assert!(dmg.radiator_damage < 1e-4);
        assert!(dmg.turbo_damage < 1e-4);
        assert!(dmg.damper_fade[0] < 1e-4);
        assert!((dmg.engine_health - 1.0).abs() < 1e-4);
    }

    #[test]
    fn service_park_bills_each_channel_once_offers_gearbox_fallback_and_isolates_top_mount() {
        // 1. No-tree fallback must offer a Gearbox repair job and restore gearbox_health.
        let mut dmg_gb = VehicleDamageState {
            gearbox_health: 0.50,
            ..VehicleDamageState::default()
        };
        let sp_no_tree = ServiceParkSession::from_damage(
            "Fallback".to_string(),
            0,
            None,
            &dmg_gb,
            30,
            2,
            1,
        );
        assert_eq!(sp_no_tree.items.len(), 1);
        assert!(sp_no_tree.items[0].part_name.eq_ignore_ascii_case("Gearbox"));
        let _ = sp_no_tree.apply_repairs(&mut dmg_gb);
        assert_eq!(dmg_gb.gearbox_health, 1.0);

        // 2. Shipped repair tree (or synthetic equivalent) must never double-charge gearbox/gear_act,
        //    radiator/water_pump/intercooler, oilcooler/oil_pump, HeadGasket/EngineBlock, or
        //    damper_LB/DamperLB, and selecting only TopMount_LR must leave damper_LB untouched.
        let synthetic_ini = concat!(
            "9\n",
            "{\n10\n9\nradiator\n50.0\n0.0\n0.0\n100.0\n0.0\n0.0\n}\n",
            "{\n11\n8\nwater_pump\n40.0\n0.0\n0.0\n80.0\n0.0\n0.0\n}\n",
            "{\n22\n6\nintercooler\n40.0\n0.0\n0.0\n80.0\n0.0\n0.0\n}\n",
            "{\n12\n8\noil_pump\n40.0\n0.0\n0.0\n80.0\n0.0\n0.0\n}\n",
            "{\n13\n8\noilcooler\n50.0\n0.0\n0.0\n90.0\n0.0\n0.0\n}\n",
            "{\n30\n9\ngearbox\n200.0\n0.0\n0.0\n300.0\n0.0\n0.0\n}\n",
            "{\n31\n7\ngear_act\n60.0\n0.0\n0.0\n120.0\n0.0\n0.0\n}\n",
            "{\n141\n7\ndamper_LB\n40.0\n0.0\n0.0\n80.0\n0.0\n0.0\n}\n",
            "{\n150\n6\nTopMount_LR\n30.0\n0.0\n0.0\n60.0\n0.0\n0.0\n}\n",
        );
        let synthetic_tree =
            rbr_formats::season::RepairPartTree::parse_bytes(synthetic_ini.as_bytes()).unwrap();
        let abarth_repair = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Physics/Abarth Grande Punto S2000/repair.ini");
        let tree = if abarth_repair.exists() {
            rbr_formats::season::RepairPartTree::parse_bytes(&std::fs::read(&abarth_repair).unwrap())
                .unwrap()
        } else {
            synthetic_tree
        };

        // Gearbox-only damage -> exactly 1 job (`gearbox`).
        let gb_only = VehicleDamageState { gearbox_health: 0.50, ..VehicleDamageState::default() };
        let sp_gb = ServiceParkSession::from_damage("T".into(), 0, Some(&tree), &gb_only, 30, 2, 1);
        assert_eq!(sp_gb.items.len(), 1, "expected 1 gearbox job, got {:?}", sp_gb.items);
        assert_eq!(sp_gb.items[0].part_name, "gearbox");

        // Radiator-only damage -> exactly 1 job (`radiator`).
        let rad_only = VehicleDamageState { radiator_damage: 0.60, ..VehicleDamageState::default() };
        let sp_rad = ServiceParkSession::from_damage("T".into(), 0, Some(&tree), &rad_only, 30, 2, 1);
        assert_eq!(sp_rad.items.len(), 1, "expected 1 radiator job, got {:?}", sp_rad.items);
        assert_eq!(sp_rad.items[0].part_name, "radiator");

        // Oil-only damage -> exactly 1 job (`oilcooler`).
        let oil_only = VehicleDamageState { oil_sump_damage: 0.60, ..VehicleDamageState::default() };
        let sp_oil = ServiceParkSession::from_damage("T".into(), 0, Some(&tree), &oil_only, 30, 2, 1);
        assert_eq!(sp_oil.items.len(), 1, "expected 1 oil job, got {:?}", sp_oil.items);
        assert_eq!(sp_oil.items[0].part_name, "oilcooler");

        // TopMount_LR + damper_LB -> 2 distinct jobs; repairing only TopMount_LR preserves damper_LB!
        let mut corner_dmg = VehicleDamageState::default();
        corner_dmg.top_mount_damage[2] = 0.45;
        corner_dmg.damper_fade[2] = 0.65;
        let mut sp_corner =
            ServiceParkSession::from_damage("T".into(), 0, Some(&tree), &corner_dmg, 30, 2, 1);
        assert_eq!(sp_corner.items.len(), 2, "expected 2 corner jobs, got {:?}", sp_corner.items);
        for item in &mut sp_corner.items {
            item.selected = item.part_name.eq_ignore_ascii_case("TopMount_LR");
        }
        let _ = sp_corner.apply_repairs(&mut corner_dmg);
        assert_eq!(corner_dmg.top_mount_damage[2], 0.0);
        assert!((corner_dmg.damper_fade[2] - 0.65).abs() < 1e-5);

        // 3. Detached LeftDoor, RightDoor, and Exhaust must each appear as isolated repair jobs
        //    both WITH a shipped repair tree and WITHOUT a tree (no-tree fallback), and repairing
        //    all offered jobs must reattach all 7 panels (without Bodywork hiding them).
        use rbr_formats::sgc::SgcDetachablePanelKind;
        for use_tree in [true, false] {
            let mut panel_dmg = VehicleDamageState::default();
            panel_dmg.panel_detached[SgcDetachablePanelKind::DoorLeft.index()] = true;
            panel_dmg.panel_detached[SgcDetachablePanelKind::DoorRight.index()] = true;
            panel_dmg.panel_detached[SgcDetachablePanelKind::Exhaust.index()] = true;
            let sp_panels = ServiceParkSession::from_damage(
                "Panels".into(),
                0,
                use_tree.then_some(&tree),
                &panel_dmg,
                30,
                2,
                1,
            );
            assert_eq!(
                sp_panels.items.len(),
                3,
                "use_tree={use_tree}: expected 3 isolated panel jobs, got {:?}",
                sp_panels.items
            );
            let _ = sp_panels.apply_repairs(&mut panel_dmg);
            assert!(
                panel_dmg.panel_detached.iter().all(|&d| !d),
                "use_tree={use_tree}: all detached doors/exhaust must reattach after repair"
            );
        }
    }

    #[test]
    fn multi_stage_rally_carries_damage_and_awards_championship_points() {
        let rally = SeasonRally {
            name: "England".to_string(),
            setup: SeasonRallySetup::default(),
            stages: vec![
                SeasonStageSlot {
                    season_tier: 1,
                    stage_index: 0,
                    stage_id: 10,
                    time_of_day: 0,
                    tint_set: 0,
                    hour: 9,
                    minute: 0,
                },
                SeasonStageSlot {
                    season_tier: 1,
                    stage_index: 1,
                    stage_id: 11,
                    time_of_day: 0,
                    tint_set: 0,
                    hour: 11,
                    minute: 30,
                },
                SeasonStageSlot {
                    season_tier: 1,
                    stage_index: 2,
                    stage_id: 12,
                    time_of_day: 1,
                    tint_set: 1,
                    hour: 14,
                    minute: 0,
                },
            ],
        };
        let ai = AiDriverRoster {
            drivers: vec![AiDriverProfile {
                name: "Fast Rival".to_string(),
                codriver: "Co".to_string(),
                photo_id: 0,
                technique: 5,
                temperament: 0,
                gravel_skill: 5,
                tarmac_skill: 5,
                snow_skill: 5,
                wet_skill: 5,
                speed: 5,
                endurance: 5,
                physical_condition: 9,
                history_string_id: 0,
                nationality: 3,
            }],
        };
        let catalog = GameCatalog::default();
        let par = StageParTimes::default();
        let mut camp =
            RallyCampaign::from_season_rally(&rally, 0, 6, 1, &catalog, &par, ai, "Player");
        assert_eq!(camp.itinerary.len(), 3);

        // Stage 1: accumulate radiator damage, no service park yet -> damage persists to SS2.
        let dmg = VehicleDamageState {
            radiator_damage: 0.6,
            ..VehicleDamageState::default()
        };
        camp.record_player_stage_finish(200.0, 0.0, dmg, None);
        assert!(camp.active_service_park.is_none());
        assert_eq!(camp.current_stage_idx, 1);
        assert!((camp.persistent_damage.radiator_damage - 0.6).abs() < 1e-4);

        // Stage 2: service park opens after SS2 (idx == 1)!
        camp.record_player_stage_finish(205.0, 0.0, dmg, None);
        assert!(camp.active_service_park.is_some());
        let pen = camp.commit_service_park();
        assert_eq!(pen, 0.0); // fits comfortably in 30 min window
        assert!(camp.persistent_damage.radiator_damage < 1e-4);
        assert_eq!(camp.current_stage_idx, 2);

        // Stage 3: rally finishes and awards 10 points to winner!
        camp.record_player_stage_finish(190.0, 0.0, camp.persistent_damage, None);
        assert!(camp.rally_finished);
        assert_eq!(camp.player_position(), 1);
        assert_eq!(camp.championship_points.get("Player"), Some(&10));
    }

    #[test]
    fn ai_bulletins_and_hotseat_rbc_turns_work_deterministically() {
        // Build a 16-driver roster on a wet rally so deterministic incident bulletins fire.
        let drivers: Vec<AiDriverProfile> = (0..16)
            .map(|i| AiDriverProfile {
                name: format!("AI Rival {i}"),
                codriver: "Co".to_string(),
                photo_id: i,
                technique: 1,
                temperament: 2,
                gravel_skill: 1,
                tarmac_skill: 1,
                snow_skill: 1,
                wet_skill: 1,
                speed: 2,
                endurance: 1,
                physical_condition: 5,
                history_string_id: 0,
                nationality: 0,
            })
            .collect();
        let rally = SeasonRally {
            name: "Wet Test".to_string(),
            setup: SeasonRallySetup {
                rain_chance: 90.0,
                ..SeasonRallySetup::default()
            },
            stages: (0..4)
                .map(|idx| SeasonStageSlot {
                    season_tier: 1,
                    stage_index: idx,
                    stage_id: 10 + idx as u32,
                    time_of_day: 0,
                    tint_set: 0,
                    hour: 9 + idx,
                    minute: 0,
                })
                .collect(),
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            AiDriverRoster { drivers },
            "Driver",
        );
        let mut total_bulletins = 0usize;
        for _ in 0..4 {
            camp.record_player_stage_finish(210.0, 0.0, VehicleDamageState::default(), None);
            total_bulletins += camp.last_stage_bulletins.len();
            if camp.active_service_park.is_some() {
                camp.commit_service_park();
            }
        }
        assert!(
            total_bulletins > 0,
            "expected deterministic AI incident bulletins (`BULL_ACCIDENT`/`BULL_SHAKEN`/`DNF`) across wet stages"
        );

        // Verify 2-player Hotseat turn advancement & winner ranking.
        let mut hs = HotseatSession::new_hotseat(
            "Maps/track-10_O".to_string(),
            "Harwood Forest".to_string(),
            "dry".to_string(),
            vec!["ALICE".to_string(), "BOB".to_string()],
        );
        assert_eq!(hs.active_driver_name(), "ALICE");
        let m1 = hs.record_active_driver_run(195.0, 5.0);
        assert!(m1.contains("BOB") && !hs.round_complete);
        let m2 = hs.record_active_driver_run(188.0, 0.0);
        assert!(hs.round_complete && m2.contains("BOB"));
        assert_eq!(hs.sorted_standings()[0].name, "BOB");

        // Verify Richard Burns Challenge (`rbctimes.ini`) victory / deficit message.
        let mut rbc = HotseatSession::new_rbc(
            "Maps/track-10_O".to_string(),
            "Harwood Forest".to_string(),
            "dry".to_string(),
            "MULLIGATAWNY".to_string(),
            190.0,
        );
        let win_msg = rbc.record_active_driver_run(185.5, 0.0);
        assert!(rbc.round_complete && win_msg.contains("VICTORY"));
    }
}
