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
use rbr_physics::{StageWearState, VehicleDamageState};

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

/// Retail AI progressive false-start penalties (`RBR!0x005c95e2`: `10 / 60 / 180 s`; 4th retires).
pub const AI_FALSE_START_PENALTIES_S: [f32; 3] = [10.0, 60.0, 180.0];

/// Retail Service Park pre-rally budget (minutes, `RBR!0x005c70c0` kind 7).
pub const SERVICE_PRE_RALLY_MINUTES: u32 = 20;
/// Retail Service Park daytime leg budget (minutes, `RBR!0x005c70c0` kind 5, after SS1 & SS3).
pub const SERVICE_SHORT_MINUTES: u32 = 20;
/// Retail Service Park overnight budget (minutes, `RBR!0x005c70c0` kind 6 `OSERVICE`, after SS4).
pub const SERVICE_OVERNIGHT_MINUTES: u32 = 40;

/// Retail AI par time multiplier for `(season_tier, stage_id, wet)` (`RBR!0x005d7480`, `0x007d60d0`
/// raw bytes `14 1e ff 1e` = `(20, +30), (-1, +30)`, `0x007d60d4` `14 0b ff 0b` = `(20, +11), (-1, +11)`,
/// `0x0073b98c` `1.09`, `RG2-2`):
/// - Rookie (`season_tier <= 1`, retail level `0`): `+30%` across all stages (including Map 20)
/// - Pro (`season_tier == 2`, retail level `1`): `+11%` across all stages
/// - Champion (`season_tier >= 3`, retail level `2`): `0%`
/// - Wet stage: `* 1.09`
#[must_use]
pub fn retail_ai_par_multiplier(season_tier: u8, _stage_id: u32, wet: bool) -> f32 {
    let tier_mul = match season_tier {
        0 | 1 => 1.30,
        2 => 1.11,
        _ => 1.00,
    };
    if wet { tier_mul * 1.09 } else { tier_mul }
}

/// Retail Service Park schedule after `stage_index` (`0`-based) in a multi-stage rally
/// (`RBR!0x005d3b9b..0x005d3d30`, `0x005c70c0`):
/// - `20 min` after SS1 (`idx == 0`) and SS3 (`idx == 2`)
/// - `40 min` overnight (`OSERVICE`) after SS4 (`idx == 3`)
/// - `None` after SS2 (`idx == 1`), SS5 (`idx == 4`), SS6 (`idx == 5`), or the final stage.
#[must_use]
pub const fn retail_service_after_minutes(stage_index: usize, total_stages: usize) -> Option<u32> {
    if stage_index + 1 >= total_stages {
        return None;
    }
    match stage_index {
        0 | 2 => Some(SERVICE_SHORT_MINUTES),
        3 => Some(SERVICE_OVERNIGHT_MINUTES),
        _ => None,
    }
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
    /// Descendant part names inside this node's `repair.ini` subtree covered when ordered (`RBR!0x005b0a50`).
    pub covered_descendants: Vec<String>,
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
        Self::from_damage_and_wear(
            rally_name,
            completed_stage_index,
            tree,
            damage,
            &StageWearState::default(),
            allowed_minutes,
            skill_tier,
            mechanic_count,
        )
    }

    /// Builds a Service Park job list from live mechanical [`VehicleDamageState`], persistent
    /// 4×8-sector tyre & 4-wheel brake [`StageWearState`], and optional car `repair.ini`
    /// (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn from_damage_and_wear(
        rally_name: String,
        completed_stage_index: usize,
        tree: Option<&RepairPartTree>,
        damage: &VehicleDamageState,
        wear: &StageWearState,
        allowed_minutes: u32,
        skill_tier: usize,
        mechanic_count: usize,
    ) -> Self {
        let mechanic_count = mechanic_count.clamp(1, rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len());
        let mut items = Vec::new();
        let mut covered_channels = Vec::new();
        if let Some(t) = tree {
            // Walk hierarchical `repair.ini` tree pre-order (`RBR!0x005b0a50` + `0x005b0dc0`):
            // ordering a damaged parent bills its full unmount+mount subtree and covers its
            // descendant repair channels (preventing double-charging children inside an ordered
            // subtree while keeping independent siblings like `TopMount_LR` and `damper_LB` isolated).
            for part in t.all_parts() {
                let Some(ch) = VehicleDamageState::repair_channel_for_part(&part.name) else {
                    continue;
                };
                if covered_channels.contains(&ch) {
                    continue;
                }
                let d = damage.channel_damage_01(ch);
                if d.is_finite() && d > 0.01 {
                    let d = d.clamp(0.0, 1.0);
                    let raw_time = part.subtree_scaled_repair_time_s(d, skill_tier, mechanic_count);
                    let time_s = if raw_time.is_finite() && raw_time >= 0.0 {
                        raw_time
                    } else {
                        0.0
                    };
                    covered_channels.push(ch);
                    let mut covered_descendants = Vec::new();
                    let mut stack: Vec<&rbr_formats::season::RepairPartNode> =
                        part.children.iter().collect();
                    while let Some(child) = stack.pop() {
                        covered_descendants.push(child.name.clone());
                        if let Some(child_ch) =
                            VehicleDamageState::repair_channel_for_part(&child.name)
                            && !covered_channels.contains(&child_ch)
                        {
                            covered_channels.push(child_ch);
                        }
                        stack.extend(child.children.iter());
                    }
                    items.push(ServiceRepairItem {
                        part_name: part.name.clone(),
                        physics_id: part.physics_id,
                        importance: part.importance,
                        damage_01: d,
                        repair_time_s: time_s,
                        selected: true,
                        covered_descendants,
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
            if d.is_finite() && d > 0.01 {
                let d = d.clamp(0.0, 1.0);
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
                    covered_descendants: Vec::new(),
                });
            }
        }
        let clean_wear = wear.sanitized();
        let skill_mul = rbr_formats::season::REPAIR_SKILL_MULTIPLIERS
            [skill_tier.min(rbr_formats::season::REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let tyre_wear = clean_wear.max_tyre_wear_01();
        if tyre_wear > 0.01 {
            items.push(ServiceRepairItem {
                part_name: "Tyres".to_string(),
                physics_id: 900,
                importance: 7,
                damage_01: tyre_wear,
                repair_time_s: 120.0 * skill_mul * crew_mul,
                selected: true,
                covered_descendants: Vec::new(),
            });
        }
        let brake_wear = clean_wear.max_brake_wear_01();
        if brake_wear > 0.01 {
            items.push(ServiceRepairItem {
                part_name: "Brakes".to_string(),
                physics_id: 901,
                importance: 6,
                damage_01: brake_wear,
                repair_time_s: 150.0 * skill_mul * crew_mul,
                selected: true,
                covered_descendants: Vec::new(),
            });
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
    /// Sanitizes synthetic `NaN`, `±Inf`, and negative `repair_time_s` fields cleanly (`DEF-S4-1`).
    #[must_use]
    pub fn selected_repair_time_s(&self) -> f32 {
        self.items
            .iter()
            .filter(|i| i.selected)
            .fold(0.0f32, |acc, i| {
                if !i.repair_time_s.is_finite() || i.repair_time_s <= 0.0 {
                    return acc;
                }
                let next = acc + i.repair_time_s;
                if next.is_finite() { next } else { f32::MAX }
            })
    }

    /// Allowed service duration in seconds.
    #[must_use]
    pub const fn allowed_seconds(&self) -> f32 {
        (self.allowed_minutes as u64 * 60) as f32
    }

    /// Overtime duration beyond allowed service window (0 if within limit).
    #[must_use]
    pub fn overtime_seconds(&self) -> f32 {
        let diff = self.selected_repair_time_s() - self.allowed_seconds();
        if diff.is_finite() && diff > 0.0 {
            diff
        } else {
            0.0
        }
    }

    /// Authentic RBR overtime penalty in seconds (`10 s` per started minute over allowed window,
    /// matching `MSG_REPAIR_PEN` in `RBR!0x0058d790`).
    #[must_use]
    pub fn overtime_penalty_s(&self) -> f32 {
        let over = self.overtime_seconds();
        if !over.is_finite() || over <= 0.0 {
            0.0
        } else {
            let pen = (over / 60.0).ceil() * SERVICE_OVERTIME_PENALTY_PER_MIN_S;
            if pen.is_finite() { pen } else { f32::MAX }
        }
    }

    /// Toggles repair checkbox at `index`.
    pub fn toggle_item(&mut self, index: usize) {
        if let Some(item) = self.items.get_mut(index) {
            item.selected = !item.selected;
        }
    }

    /// Applies all checked repairs (and their covered hierarchical subtrees) to `damage` and
    /// returns any Service Park overtime penalty (s).
    pub fn apply_repairs(&self, damage: &mut VehicleDamageState) -> f32 {
        let mut ignored_tyres = [[0.0f32; 8]; 4];
        let mut ignored_brakes = [0.0f32; 4];
        self.apply_repairs_with_wear(damage, &mut ignored_tyres, &mut ignored_brakes)
    }

    /// Applies all checked mechanical repairs to `damage` while faithfully preserving
    /// `tyre_sector_wear` across non-tyre mechanical repairs (`NGP.dll!0x10063250`):
    /// - `tyre_sector_wear` resets ONLY when an explicit `"Tyres"` / tyre-change item is selected.
    /// - `brake_wear` resets all 4 corners when `"Brakes"` is selected (or resets a specific
    ///   corner when its hub/brake assembly `HubLF`/`HubRF`/`HubLB`/`HubRB` is selected).
    pub fn apply_repairs_with_wear(
        &self,
        damage: &mut VehicleDamageState,
        tyre_sector_wear: &mut [[f32; 8]; 4],
        brake_wear: &mut [f32; 4],
    ) -> f32 {
        for item in &self.items {
            if !item.selected {
                continue;
            }
            let lower = item.part_name.to_ascii_lowercase();
            if lower == "tyres" || lower == "tires" || lower.contains("tyre") || lower.contains("tire") {
                *tyre_sector_wear = [[0.0; 8]; 4];
                continue;
            }
            if lower == "brakes" || lower == "brakepads" || lower == "brake_pads" {
                *brake_wear = [0.0; 4];
                continue;
            }
            damage.repair_part(&item.part_name);
            Self::maybe_reset_corner_brake_wear(&item.part_name, brake_wear);
            for desc in &item.covered_descendants {
                damage.repair_part(desc);
                Self::maybe_reset_corner_brake_wear(desc, brake_wear);
            }
        }
        self.overtime_penalty_s()
    }

    fn maybe_reset_corner_brake_wear(part_name: &str, brake_wear: &mut [f32; 4]) {
        match VehicleDamageState::repair_channel_for_part(part_name) {
            Some(rbr_physics::RepairChannel::WheelHub(i)) if i < 4 => brake_wear[i] = 0.0,
            _ => {}
        }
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
    /// Persistent 4-wheel × 8-sector tyre tread wear carried across rally legs and preserved
    /// across non-tyre Service Park mechanical repairs (`NGP.dll!0x10063250`).
    pub persistent_tyre_sector_wear: [[f32; 8]; 4],
    /// Persistent 4-wheel brake pad/disc wear carried across rally legs (`RBR!0x004f22b0`).
    pub persistent_brake_wear: [f32; 4],
    pub active_service_park: Option<ServiceParkSession>,
    pub rally_finished: bool,
    pub player_name: String,
    /// Team mechanic skill tier (`0..=4`: Inexperienced..Expert, `RBR!0x005b0dc0`).
    pub mechanic_skill_tier: usize,
    /// Team mechanic crew size (`1..=6`, `RBR!0x005b0dc0` + `NGP!0x100f3f44`).
    pub mechanic_count: usize,
    /// AI stage incident & retirement bulletins generated after the most recent stage (`RBR!0x00591c80`).
    pub last_stage_bulletins: Vec<AiStageBulletin>,
    /// Cumulative player jump-starts in this rally (`RBR!0x005d0810`: `[10, 15, 30, 600]`, 4th excludes).
    pub player_false_starts: u32,
    /// When `true`, player stage retirements continue to the next stage with a Superally time
    /// penalty instead of retiring from the rally (default `false`, retail Championship rule).
    pub superally_enabled: bool,
    /// Pre-rally Service Park budget in minutes (`20 min` kind 7, `RBR!0x005c70c0`).
    pub pre_rally_service_minutes: u32,
    ai_roster: AiDriverRoster,
    /// Per-AI-driver rally false-start count (`RBR!0x005c95e2`: `[10, 60, 180]`, 4th retires).
    ai_false_starts: BTreeMap<String, u8>,
    /// Per-AI-driver carried non-retiring crash damage penalty (`0.0..=0.25` pace loss cleared/reduced at service, `RBR!0x005c9f80`).
    ai_damage_carryover: BTreeMap<String, f32>,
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
                .map(|t| t.finish_s)
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(240.0);
            // Authentic retail RBR Service Park schedule (`RBR!0x005d3b9b..0x005d3d30`, `0x005c70c0`):
            // 20 min after SS1 (idx 0) & SS3 (idx 2), 40 min overnight after SS4 (idx 3), none after SS2/SS5/SS6.
            let service_after_minutes = retail_service_after_minutes(idx, slots.len());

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
            persistent_tyre_sector_wear: [[0.0; 8]; 4],
            persistent_brake_wear: [0.0; 4],
            active_service_park: None,
            rally_finished: false,
            player_name: player_name.to_string(),
            mechanic_skill_tier: (usize::from(season_tier) + 1).min(4),
            mechanic_count: (usize::from(season_tier) + 2).clamp(1, 6),
            last_stage_bulletins: Vec::new(),
            player_false_starts: 0,
            superally_enabled: false,
            pre_rally_service_minutes: SERVICE_PRE_RALLY_MINUTES,
            ai_roster,
            ai_false_starts: BTreeMap::new(),
            ai_damage_carryover: BTreeMap::new(),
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

    /// Increments the player's cumulative false-start counter for this rally (`RBR!0x005ce2e0`)
    /// and returns the updated count (`1..`).
    pub fn record_player_false_start(&mut self) -> u32 {
        self.player_false_starts = self.player_false_starts.saturating_add(1);
        self.player_false_starts
    }

    /// Simulates all active AI competitors for `stage` at `stage_idx`, updating standings,
    /// progressive AI false-start counts (`[10, 60, 180]`), and cross-stage AI damage carryover.
    fn simulate_ai_for_stage(&mut self, stage: &RallyStageEntry, stage_idx: usize) {
        let wet = stage.condition != "dry";
        let par_mul = retail_ai_par_multiplier(self.season_tier, stage.stage_id, wet);
        let safe_par_s = if stage.par_time_s.is_finite() && stage.par_time_s > 0.0 {
            stage.par_time_s
        } else {
            240.0
        };
        let scaled_par_s = safe_par_s * par_mul;

        for entry in &mut self.standings {
            if entry.is_player || entry.retired {
                continue;
            }
            let skill = self
                .ai_roster
                .drivers
                .iter()
                .find(|d| d.name == entry.driver_name)
                .map_or(0.65, |d| d.surface_skill_01(&stage.surface_hint, wet));
            // Deterministic pseudo-variation per (driver, stage) so standings stay realistic & repeatable.
            let hash = simple_str_hash(&entry.driver_name)
                .wrapping_add(stage.stage_id.wrapping_mul(2654435761))
                .wrapping_add((stage_idx as u32).wrapping_mul(0x9e37_79b9));
            let jitter = ((hash % 1000) as f32 / 1000.0 - 0.5) * 0.04;
            let carried_dmg = self
                .ai_damage_carryover
                .get(&entry.driver_name)
                .copied()
                .unwrap_or(0.0);
            // Best AI drivers (skill ~0.95) match tier/wet-scaled par; carried damage slows pace until service.
            let pace_mul = (1.14 - 0.16 * skill + jitter + carried_dmg).clamp(0.96, 1.45);
            let mut ai_time = scaled_par_s * pace_mul;

            // Authentic AI accident / damage / retirement roll (`RBR!0x00591c80`, `CAICarDmgPenaltyTable` `0x005c9240`):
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
                // Carry non-retiring crash damage onto subsequent stages until Service Park (`0x005c9f80`).
                let dmg_slot = self
                    .ai_damage_carryover
                    .entry(entry.driver_name.clone())
                    .or_insert(0.0);
                *dmg_slot = (*dmg_slot + 0.045).min(0.22);
                self.last_stage_bulletins.push(AiStageBulletin {
                    driver_name: entry.driver_name.clone(),
                    stage_name: stage.stage_name.clone(),
                    section: sec,
                    kind: AiBulletinKind::Accident,
                    time_loss_s: pen,
                    retired: false,
                    headline: format!(
                        "{} OFF-ROAD ACCIDENT (+{pen:.0}S) IN {sec} SECTOR",
                        entry.driver_name
                    ),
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
                // Retail `RBR!0x005c95e2`: progressive AI false-start penalties `[10, 60, 180]`, 4th retires!
                let fs_count = self
                    .ai_false_starts
                    .entry(entry.driver_name.clone())
                    .or_insert(0);
                let prev = *fs_count;
                *fs_count = prev.saturating_add(1);
                if prev >= 3 {
                    entry.retired = true;
                    entry.last_stage_time_s = 0.0;
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: "FIRST",
                        kind: AiBulletinKind::FalseStart,
                        time_loss_s: 0.0,
                        retired: true,
                        headline: format!("{} EXCLUDED (4TH JUMP START)", entry.driver_name),
                    });
                } else {
                    let pen = AI_FALSE_START_PENALTIES_S[usize::from(prev)];
                    ai_time += pen;
                    self.last_stage_bulletins.push(AiStageBulletin {
                        driver_name: entry.driver_name.clone(),
                        stage_name: stage.stage_name.clone(),
                        section: "FIRST",
                        kind: AiBulletinKind::FalseStart,
                        time_loss_s: pen,
                        retired: false,
                        headline: format!("{} JUMP START PENALTY (+{pen:.0}S)", entry.driver_name),
                    });
                    entry.last_stage_time_s = ai_time;
                    entry.total_time_s += ai_time;
                }
            } else {
                entry.last_stage_time_s = ai_time;
                entry.total_time_s += ai_time;
            }
        }
    }

    /// Services AI cars after a Service Park stage (`RBR!0x005c9f80`): clears/reduces carried AI
    /// damage (with a small overtime risk for heavily damaged cars).
    fn apply_ai_service_park(&mut self, service_minutes: u32) {
        let repair_capacity = if service_minutes >= SERVICE_OVERNIGHT_MINUTES {
            0.25
        } else {
            0.12
        };
        for entry in &mut self.standings {
            if entry.is_player || entry.retired {
                continue;
            }
            if let Some(dmg) = self.ai_damage_carryover.get_mut(&entry.driver_name)
                && *dmg > 0.0
            {
                if *dmg > repair_capacity {
                    entry.total_time_s += SERVICE_OVERTIME_PENALTY_PER_MIN_S;
                }
                *dmg = (*dmg - repair_capacity).max(0.0);
            }
        }
    }

    /// Returns the combined persistent tyre & brake wear state carried into the next rally leg.
    #[must_use]
    pub fn persistent_wear(&self) -> StageWearState {
        StageWearState {
            tyre_sector_wear: self.persistent_tyre_sector_wear,
            brake_wear: self.persistent_brake_wear,
        }
        .sanitized()
    }

    /// Records the player's completed stage time and live vehicle damage, preserving existing
    /// tyre/brake wear state. Prefer [`Self::record_player_stage_finish_with_wear`] when live
    /// vehicle wear is available.
    pub fn record_player_stage_finish(
        &mut self,
        stage_time_s: f32,
        penalties_s: f32,
        damage_after_stage: VehicleDamageState,
        repair_tree: Option<&RepairPartTree>,
    ) {
        let existing_wear = self.persistent_wear();
        self.record_player_stage_finish_with_wear(
            stage_time_s,
            penalties_s,
            damage_after_stage,
            existing_wear,
            repair_tree,
        );
    }

    /// Records the player's completed stage time, live vehicle mechanical damage, and 4×8 tyre /
    /// 4-wheel brake wear, simulates AI competitors, updates standings, and opens timed Service
    /// Park if scheduled after this stage (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    pub fn record_player_stage_finish_with_wear(
        &mut self,
        stage_time_s: f32,
        penalties_s: f32,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: StageWearState,
        repair_tree: Option<&RepairPartTree>,
    ) {
        if self.rally_finished || self.active_service_park.is_some() {
            return;
        }
        // `DEF-S4-1`: reject synthetic non-finite or negative direct-API stage/penalty times as
        // a no-op so they can never corrupt standings or win 1st place via `total_cmp`.
        if !stage_time_s.is_finite()
            || stage_time_s < 0.0
            || !penalties_s.is_finite()
            || penalties_s < 0.0
        {
            return;
        }
        let player_total_stage = stage_time_s + penalties_s;
        if !player_total_stage.is_finite() {
            return;
        }
        if let Some(player) = self.standings.iter().find(|e| e.is_player) {
            let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                player.total_time_s
            } else {
                0.0
            };
            if !(base + player_total_stage).is_finite() {
                return;
            }
        }
        let Some(stage) = self.itinerary.get(self.current_stage_idx).cloned() else {
            self.rally_finished = true;
            return;
        };

        let clean_wear = wear_after_stage.sanitized();
        self.persistent_damage = damage_after_stage;
        self.persistent_tyre_sector_wear = clean_wear.tyre_sector_wear;
        self.persistent_brake_wear = clean_wear.brake_wear;
        self.last_stage_bulletins.clear();

        if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
            let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                player.total_time_s
            } else {
                0.0
            };
            player.last_stage_time_s = player_total_stage;
            player.total_time_s = base + player_total_stage;
        }
        self.simulate_ai_for_stage(&stage, self.current_stage_idx);

        self.standings.sort_by(|a, b| {
            a.retired
                .cmp(&b.retired)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });

        if let Some(service_mins) = stage.service_after_minutes {
            self.apply_ai_service_park(service_mins);
            self.active_service_park = Some(ServiceParkSession::from_damage_and_wear(
                self.title.clone(),
                self.current_stage_idx,
                repair_tree,
                &self.persistent_damage,
                &clean_wear,
                service_mins,
                self.mechanic_skill_tier,
                self.mechanic_count,
            ));
        } else {
            self.advance_stage();
        }
    }

    /// Records an authentic retail Championship stage retirement (`RBR!0x0048086a..0x004808a8`,
    /// `CSigEndRace` `retired = 1`), preserving existing tyre/brake wear state.
    pub fn record_player_retirement(
        &mut self,
        damage_after_stage: VehicleDamageState,
        repair_tree: Option<&RepairPartTree>,
    ) -> String {
        let existing_wear = self.persistent_wear();
        self.record_player_retirement_with_wear(damage_after_stage, existing_wear, repair_tree)
    }

    /// Records a Championship stage retirement with explicit live tyre & brake wear capture.
    pub fn record_player_retirement_with_wear(
        &mut self,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: StageWearState,
        repair_tree: Option<&RepairPartTree>,
    ) -> String {
        if self.rally_finished {
            return "RALLY ALREADY FINISHED".to_string();
        }
        let clean_wear = wear_after_stage.sanitized();
        self.persistent_damage = damage_after_stage;
        self.persistent_tyre_sector_wear = clean_wear.tyre_sector_wear;
        self.persistent_brake_wear = clean_wear.brake_wear;
        self.last_stage_bulletins.clear();

        if self.superally_enabled {
            let Some(stage) = self.itinerary.get(self.current_stage_idx).cloned() else {
                self.rally_finished = true;
                return "RALLY COMPLETE".to_string();
            };
            self.simulate_ai_for_stage(&stage, self.current_stage_idx);
            let safe_par_s = if stage.par_time_s.is_finite() && stage.par_time_s > 0.0 {
                stage.par_time_s
            } else {
                240.0
            };
            let worst_ai = self
                .standings
                .iter()
                .filter(|e| {
                    !e.is_player
                        && !e.retired
                        && e.last_stage_time_s.is_finite()
                        && e.last_stage_time_s > 0.0
                })
                .map(|e| e.last_stage_time_s)
                .fold(safe_par_s * 1.25, f32::max);
            let superally_time = worst_ai + 300.0;
            if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
                player.last_stage_time_s = superally_time;
                let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                    player.total_time_s
                } else {
                    0.0
                };
                let next = base + superally_time;
                player.total_time_s = if next.is_finite() { next } else { f32::MAX };
            }
            self.standings.sort_by(|a, b| {
                a.retired
                    .cmp(&b.retired)
                    .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
            });
            if let Some(service_mins) = stage.service_after_minutes {
                self.apply_ai_service_park(service_mins);
                self.active_service_park = Some(ServiceParkSession::from_damage_and_wear(
                    self.title.clone(),
                    self.current_stage_idx,
                    repair_tree,
                    &self.persistent_damage,
                    &clean_wear,
                    service_mins,
                    self.mechanic_skill_tier,
                    self.mechanic_count,
                ));
            } else {
                self.advance_stage();
            }
            return "SUPERALLY RETIREMENT (+5:00 PENALTY) — PRESS [ENTER] FOR RALLY MENU"
                .to_string();
        }

        if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
            player.retired = true;
            player.last_stage_time_s = 0.0;
        }
        // Simulate AI across the current stage and any remaining stages so final standings & WRC
        // points reflect the full rally itinerary cleanly.
        let remaining_indices: Vec<usize> = (self.current_stage_idx..self.itinerary.len()).collect();
        for idx in remaining_indices {
            if let Some(stage) = self.itinerary.get(idx).cloned() {
                self.simulate_ai_for_stage(&stage, idx);
                if let Some(service_mins) = stage.service_after_minutes {
                    self.apply_ai_service_park(service_mins);
                }
            }
        }
        self.standings.sort_by(|a, b| {
            a.retired
                .cmp(&b.retired)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });
        self.active_service_park = None;
        self.current_stage_idx = self.itinerary.len().saturating_sub(1);
        self.finalize_rally_points();
        "RETIRED FROM RALLY (DNF) — PRESS [ENTER] FOR RALLY STANDINGS".to_string()
    }

    /// Commits the active Service Park repairs onto `persistent_damage` and wear arrays
    /// (preserving `persistent_tyre_sector_wear` unless `"Tyres"` is explicitly selected per
    /// `NGP.dll!0x10063250`), applies any overtime penalty, closes Service Park, and advances.
    pub fn commit_service_park(&mut self) -> f32 {
        let Some(sp) = self.active_service_park.take() else {
            return 0.0;
        };
        let penalty_s = sp.apply_repairs_with_wear(
            &mut self.persistent_damage,
            &mut self.persistent_tyre_sector_wear,
            &mut self.persistent_brake_wear,
        );
        let penalty_s = if penalty_s.is_finite() && penalty_s > 0.0 {
            penalty_s
        } else {
            0.0
        };
        if penalty_s > 0.0
            && let Some(player) = self.standings.iter_mut().find(|s| s.is_player)
        {
            let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                player.total_time_s
            } else {
                0.0
            };
            let next = base + penalty_s;
            player.total_time_s = if next.is_finite() { next } else { f32::MAX };
        }
        self.standings.sort_by(|a, b| {
            a.retired
                .cmp(&b.retired)
                .then_with(|| a.total_time_s.total_cmp(&b.total_time_s))
        });
        self.advance_stage();
        penalty_s
    }

    fn finalize_rally_points(&mut self) {
        if self.rally_finished {
            return;
        }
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
    }

    fn advance_stage(&mut self) {
        if self.current_stage_idx + 1 >= self.itinerary.len() {
            self.finalize_rally_points();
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
        let overall_dmg = self.persistent_damage.overall_damage_01();
        let overall_dmg = if overall_dmg.is_finite() {
            overall_dmg.clamp(0.0, 1.0)
        } else {
            0.0
        };
        out.push_str(&format!("overall_damage = {overall_dmg:.4}\n"));
        let clean_wear = self.persistent_wear();
        out.push_str("\n[Wear]\n");
        for (w, sectors) in clean_wear.tyre_sector_wear.iter().enumerate() {
            let joined = sectors
                .iter()
                .map(|v| format!("{v:.6}"))
                .collect::<Vec<_>>()
                .join(",");
            out.push_str(&format!("tyre_wear_{w} = \"{joined}\"\n"));
        }
        let brakes = clean_wear
            .brake_wear
            .iter()
            .map(|v| format!("{v:.6}"))
            .collect::<Vec<_>>()
            .join(",");
        out.push_str(&format!("brake_wear = \"{brakes}\"\n"));
        out.push_str("\n[Standings]\n");
        for (i, s) in self.standings.iter().enumerate() {
            let total_time_s = if s.total_time_s.is_finite() && s.total_time_s >= 0.0 {
                s.total_time_s
            } else {
                0.0
            };
            out.push_str(&format!(
                "pos_{:02} = \"{}|{:.2}|{}\"\n",
                i + 1,
                s.driver_name,
                total_time_s,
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

    /// Reads the saved 4×8-sector tyre wear and 4-wheel brake wear snapshot from `campaign.ini`
    /// if present.
    #[must_use]
    pub fn load_saved_wear(path: &Path) -> Option<StageWearState> {
        let bytes = fs::read(path).ok()?;
        let doc = IniDoc::parse_bytes(&bytes);
        let sec = doc.section("Wear")?;
        let mut wear = StageWearState::default();
        for w in 0..4 {
            if let Some(raw) = sec.get_unquoted(&format!("tyre_wear_{w}")) {
                for (s, tok) in raw.split(',').take(8).enumerate() {
                    if let Ok(v) = tok.trim().parse::<f32>() {
                        wear.tyre_sector_wear[w][s] = v;
                    }
                }
            }
        }
        if let Some(raw) = sec.get_unquoted("brake_wear") {
            for (w, tok) in raw.split(',').take(4).enumerate() {
                if let Ok(v) = tok.trim().parse::<f32>() {
                    wear.brake_wear[w] = v;
                }
            }
        }
        Some(wear.sanitized())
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
    /// True when the driver retired / DNF on this round (`RBR!0x0048086a`).
    pub retired: bool,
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
                retired: false,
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
        let rbc_target_s = if rbc_target_s.is_finite() && rbc_target_s > 0.0 {
            rbc_target_s
        } else {
            240.0
        };
        let drivers = vec![
            HotseatDriver {
                name: player_name,
                total_time_s: 0.0,
                last_stage_time_s: None,
                penalties_s: 0.0,
                is_richard_burns_par: false,
                retired: false,
            },
            HotseatDriver {
                name: "RICHARD BURNS (RBC)".to_string(),
                total_time_s: rbc_target_s,
                last_stage_time_s: Some(rbc_target_s),
                penalties_s: 0.0,
                is_richard_burns_par: true,
                retired: false,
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
        if !raw_time_s.is_finite()
            || raw_time_s < 0.0
            || !penalties_s.is_finite()
            || penalties_s < 0.0
        {
            return "INVALID STAGE TIME IGNORED".to_string();
        }
        let total = raw_time_s + penalties_s;
        if !total.is_finite() {
            return "INVALID STAGE TIME IGNORED".to_string();
        }
        if let Some(d) = self.drivers.get(self.active_driver_idx)
            && (!(d.total_time_s + total).is_finite() || !(d.penalties_s + penalties_s).is_finite())
        {
            return "INVALID STAGE TIME IGNORED".to_string();
        }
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

    /// Records a DNF retirement for the active Hotseat / RBC driver (`RBR!0x0048086a`) and
    /// advances the turn to the next human driver (or completes the round).
    pub fn record_active_driver_retirement(&mut self) -> String {
        if self.round_complete {
            return if self.mode == HotseatMode::RbcChallenge {
                "RBC SESSION ALREADY COMPLETE".to_string()
            } else {
                "HOTSEAT ROUND ALREADY COMPLETE".to_string()
            };
        }
        let driver_name = self.active_driver_name().to_string();
        if let Some(d) = self.drivers.get_mut(self.active_driver_idx) {
            d.retired = true;
            d.last_stage_time_s = None;
        }
        let mut next = self.active_driver_idx + 1;
        while next < self.drivers.len() && self.drivers[next].is_richard_burns_par {
            next += 1;
        }
        if next >= self.drivers.len() {
            self.round_complete = true;
            if self.mode == HotseatMode::RbcChallenge {
                format!("RBC DNF: {driver_name} RETIRED")
            } else {
                let leader = self.sorted_standings();
                if let Some(win) = leader.first().filter(|d| !d.retired && d.last_stage_time_s.is_some()) {
                    format!(
                        "{driver_name} DNF — HOTSEAT WINNER: {} ({})",
                        win.name,
                        crate::format_stage_time(win.total_time_s)
                    )
                } else {
                    "HOTSEAT COMPLETE: ALL DRIVERS RETIRED (DNF)".to_string()
                }
            }
        } else {
            self.active_driver_idx = next;
            format!(
                "{driver_name} RETIRED (DNF) — NEXT DRIVER: {}",
                self.drivers[next].name
            )
        }
    }

    #[must_use]
    pub fn sorted_standings(&self) -> Vec<HotseatDriver> {
        let mut s = self.drivers.clone();
        s.sort_by(|a, b| {
            let a_classified = !a.retired && a.last_stage_time_s.is_some();
            let b_classified = !b.retired && b.last_stage_time_s.is_some();
            b_classified
                .cmp(&a_classified)
                .then_with(|| a.retired.cmp(&b.retired))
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

        // Retail Service Park schedule (`RBR!0x005d3b9b`): 20 min after SS1 (idx 0), none after SS2 (idx 1).
        // Stage 1: accumulate radiator damage -> 20 min Service Park opens after SS1!
        let dmg = VehicleDamageState {
            radiator_damage: 0.6,
            ..VehicleDamageState::default()
        };
        camp.record_player_stage_finish(200.0, 0.0, dmg, None);
        assert_eq!(camp.itinerary[0].service_after_minutes, Some(20));
        assert_eq!(camp.itinerary[1].service_after_minutes, None);
        assert!(camp.active_service_park.is_some());
        let pen = camp.commit_service_park();
        assert_eq!(pen, 0.0); // fits comfortably in 20 min window
        assert!(camp.persistent_damage.radiator_damage < 1e-4);
        assert_eq!(camp.current_stage_idx, 1);

        // Stage 2 (no service after SS2): damage carries cleanly into Stage 3!
        camp.record_player_stage_finish(205.0, 0.0, dmg, None);
        assert!(camp.active_service_park.is_none());
        assert_eq!(camp.current_stage_idx, 2);
        assert!((camp.persistent_damage.radiator_damage - 0.6).abs() < 1e-4);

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

    #[test]
    fn cross_stage_tyre_and_brake_wear_persists_across_mechanical_repairs_per_ngp_0x10063250() {
        let rally = SeasonRally {
            name: "Wear Persistence Rally".to_string(),
            setup: SeasonRallySetup::default(),
            stages: (0..3)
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
        let ai = AiDriverRoster {
            drivers: vec![AiDriverProfile {
                name: "Rival".to_string(),
                codriver: "Co".to_string(),
                photo_id: 1,
                technique: 5,
                temperament: 5,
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
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            ai,
            "Player",
        );

        let ss1_wear = StageWearState {
            tyre_sector_wear: [
                [0.12, 0.14, 0.16, 0.18, 0.20, 0.22, 0.24, 0.26],
                [0.31, 0.29, 0.27, 0.25, 0.23, 0.21, 0.19, 0.17],
                [0.08, 0.09, 0.10, 0.11, 0.12, 0.13, 0.14, 0.15],
                [0.40, 0.41, 0.42, 0.43, 0.44, 0.45, 0.46, 0.47],
            ],
            brake_wear: [0.35, 0.37, 0.22, 0.24],
        };
        let ss1_dmg = VehicleDamageState {
            radiator_damage: 0.55,
            ..VehicleDamageState::default()
        };

        // Finish SS1 (opens 20-min Service Park): radiator, tyres, and brakes all appear.
        camp.record_player_stage_finish_with_wear(200.0, 0.0, ss1_dmg, ss1_wear, None);
        let sp = camp
            .active_service_park
            .as_mut()
            .expect("Service Park opens after SS1");
        assert!(sp.items.iter().any(|i| i.part_name == "Radiator"));
        assert!(sp.items.iter().any(|i| i.part_name == "Tyres"));
        assert!(sp.items.iter().any(|i| i.part_name == "Brakes"));

        // Uncheck Tyres and Brakes so ONLY Radiator mechanical repair runs (`NGP!0x10063250`).
        for item in &mut sp.items {
            if item.part_name == "Tyres" || item.part_name == "Brakes" {
                item.selected = false;
            }
        }
        let _ = camp.commit_service_park();
        assert!(
            camp.persistent_damage.radiator_damage < 1e-4,
            "radiator repair must clear radiator damage"
        );
        assert_eq!(
            camp.persistent_tyre_sector_wear, ss1_wear.tyre_sector_wear,
            "non-tyre mechanical Service Park repair must preserve 4x8 tyre sector wear bit-for-bit"
        );
        assert_eq!(
            camp.persistent_brake_wear, ss1_wear.brake_wear,
            "non-brake mechanical Service Park repair must preserve 4-wheel brake wear bit-for-bit"
        );

        // Saving and reloading `[Wear]` from `campaign.ini` roundtrips accurately.
        let tmp = std::env::temp_dir().join("rbr_test_campaign_wear.ini");
        camp.save_summary(&tmp).expect("save campaign.ini");
        let reloaded = RallyCampaign::load_saved_wear(&tmp).expect("load [Wear]");
        let _ = fs::remove_file(&tmp);
        for w in 0..4 {
            assert!((reloaded.brake_wear[w] - ss1_wear.brake_wear[w]).abs() < 1e-5);
            for s in 0..8 {
                assert!(
                    (reloaded.tyre_sector_wear[w][s] - ss1_wear.tyre_sector_wear[w][s]).abs()
                        < 1e-5
                );
            }
        }

        // Now explicitly select Tyres + Brakes in Service Park and verify both reset to 0.0.
        let sp_tyres = ServiceParkSession::from_damage_and_wear(
            "Test".to_string(),
            0,
            None,
            &camp.persistent_damage,
            &camp.persistent_wear(),
            20,
            2,
            4,
        );
        let _ = sp_tyres.apply_repairs_with_wear(
            &mut camp.persistent_damage,
            &mut camp.persistent_tyre_sector_wear,
            &mut camp.persistent_brake_wear,
        );
        assert_eq!(camp.persistent_tyre_sector_wear, [[0.0; 8]; 4]);
        assert_eq!(camp.persistent_brake_wear, [0.0; 4]);
    }
}
