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
use std::io::Write;
use std::path::{Path, PathBuf};

use rbr_formats::catalog::GameCatalog;
use rbr_formats::ini::IniDoc;
use rbr_formats::season::{
    AiDriverRoster, AiSimConfig, DEFAULT_AI_THEME_DIFFICULTY, RepairPartTree, SeasonData,
    SeasonRally, StageParTimes,
};
use rbr_physics::{StageWearState, VehicleDamageState};

/// WRC-style championship points awarded to the top 8 rally finishers (`0x007d612c`).
pub const CHAMPIONSHIP_POINTS: [u32; 8] = [10, 8, 6, 5, 4, 3, 2, 1];

/// Penalty seconds per started minute over the allowed Service Park window (`MSG_REPAIR_PEN`).
pub const SERVICE_OVERTIME_PENALTY_PER_MIN_S: f32 = 10.0;

/// Retail HotSeat (Mode 4 `0x0048095c` & Mode 5 `0x005d2d60`) flat retired-stage time (`30:00.00`).
pub const HOTSEAT_RETIRED_STAGE_TIME_S: f32 = 1800.0;
/// Retail HotSeat fallback Split 1 time when retired before CP1 (`0x0048096e`, `0x00480da6`).
pub const HOTSEAT_FALLBACK_SPLIT1_S: f32 = 600.0;
/// Retail HotSeat fallback Split 2 time when retired before CP2 (`0x00480992`, `0x00480dcb`).
pub const HOTSEAT_FALLBACK_SPLIT2_S: f32 = 1200.0;
/// Retail `0x005d2a20` DNF / unrun sort sentinel (`2^32`, `.rdata 0x00795e10 = 0x4f800000`).
pub const STANDINGS_DNF_SENTINEL_S: f32 = 4_294_967_296.0;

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
    /// Per-section PAR durations `(s1, s2 - s1, finish - s2)` (`RBR!0x005cb444`).
    pub sector_par_s: [f32; 3],
    /// `true` when `par_time_s` was synthesized from stage length rather than looked up in
    /// `ai.ini`/`*_aitimes.tsv`/`times.ini`, so `rescale_synthesized_par_times` can apply the
    /// active AI theme's median pace ratio (`Audit C L14`).
    pub par_synthesized: bool,
    /// If `Some(mins)`, a timed Service Park opens immediately after completing this stage.
    pub service_after_minutes: Option<u32>,
    /// Retail `RETAIL_WEATHER_TABLE` preset row selected by `generate_rally_season_weather` (`RBR!0x005cea80`).
    pub weather_row: Option<rbr_formats::ini::WeatherPresetRow>,
    /// Generated stage precipitation intensity `[0..100]` (`RBR!0x005cea80`).
    pub precip_intensity: f32,
    /// Generated stage forecast precipitation chance `[0..100]` (`RBR!0x005cf073`).
    pub precip_chance: f32,
    /// Generated stage air temperature in Celsius (`RBR!0x005cee00`).
    pub temperature_c: f32,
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

/// One competitor row in a rally or championship standings table (`CSeasonDriver`, `0x90c` stride).
#[derive(Debug, Clone, PartialEq)]
pub struct StandingEntry {
    pub driver_name: String,
    pub codriver: String,
    pub team_name: String,
    pub car_name: String,
    pub nationality: u8,
    pub is_player: bool,
    pub last_stage_time_s: f32,
    pub total_time_s: f32,
    pub championship_points: u32,
    pub retired: bool,
    /// Per-stage recorded times (`0.0` unrun, `-1.0` DNF, `1800.0` HotSeat retired; `0x005d14d0`).
    pub stage_times_s: Vec<f32>,
    /// Per-stage sector split durations `[split0, split1, split2]` (`0x005d15b0`).
    pub stage_splits_s: Vec<[f32; 3]>,
    /// Cumulative rally Service Park overtime penalty (`+0x170`, `0x005cf330`).
    pub rally_penalty_s: f32,
    /// Manufacturer team slot (`0..6`, `+0x908`) for `0x005cfd60` manufacturer points.
    pub team_index: Option<usize>,
}

/// Retail per-AI-driver runtime damage, injury, mood, and pace state (`CAICar` `+0x50..+0x8c` +
/// `CAIDriver` `+0x00`, `+0xa0`, `+0xc4..+0xd0`).
///
/// Provenance: rbr_sse_non4gb:0x005ccf80, rbr_sse_non4gb:0x005cd1e0, rbr_sse_non4gb:0x005cd230,
/// rbr_sse_non4gb:0x005cd370, rbr_sse_non4gb:0x005cd410, rbr_sse_non4gb:0x005cd4b0,
/// rbr_sse_non4gb:0x005cd6c0, rbr_sse_non4gb:0x005cd7b0
#[derive(Debug, Clone, PartialEq)]
pub struct AiDriverRuntimeState {
    pub part_damage: [u8; 8],
    pub part_hit_count: [u8; 8],
    pub driver_injury: u8,
    pub driver_injury_duration: u8,
    pub codriver_injury: u8,
    pub codriver_injury_duration: u8,
    pub temperament: u8,
    pub last_stage_par_delta: f32,
}

impl Default for AiDriverRuntimeState {
    fn default() -> Self {
        Self {
            part_damage: [0; 8],
            part_hit_count: [0; 8],
            driver_injury: 0,
            driver_injury_duration: 0,
            codriver_injury: 0,
            codriver_injury_duration: 0,
            temperament: 0,
            last_stage_par_delta: 0.0,
        }
    }
}

impl AiDriverRuntimeState {
    /// Retail `CAIDriver::GetEffectiveTechnique` (`rbr_sse_non4gb:0x005cd370`, jtab `0x5cd3b4`):
    /// `0 -> base`, `1..=5 -> max(1, base - 1)`, `6 -> max(1, base - 2)`, **`7 -> base`**
    /// (retail quirk `STAGE-B-S4-4`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd370
    #[must_use]
    pub fn effective_technique(&self, base_technique: u8) -> u8 {
        let base = i32::from(base_technique.clamp(1, 5));
        match self.driver_injury {
            1..=5 => (base - 1).max(1) as u8,
            6 => (base - 2).max(1) as u8,
            _ => base as u8,
        }
    }

    /// Retail `CAIDriver::GetEffectiveEndurance` (`rbr_sse_non4gb:0x005cd410`, jtab `0x5cd454`):
    /// `0..=4 -> base`, `5..=6 -> max(1, base - 1)`, `7 -> max(1, base - 2)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd410
    #[must_use]
    pub fn effective_endurance(&self, base_endurance: u8) -> u8 {
        let base = i32::from(base_endurance.clamp(1, 5));
        match self.driver_injury {
            5..=6 => (base - 1).max(1) as u8,
            7 => (base - 2).max(1) as u8,
            _ => base as u8,
        }
    }

    /// Retail `0x005cd340` + `0x005c9868` (jtab `0x5c9e98`): CoDriver injury `check_val` shift
    /// (`0 -> +0`, `1..=3 -> +1`, `4..=7 -> +2`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd340, rbr_sse_non4gb:0x005c94e0
    #[must_use]
    pub const fn codriver_check_val_shift(&self) -> u8 {
        match self.codriver_injury {
            0 => 0,
            1..=3 => 1,
            _ => 2,
        }
    }

    /// Retail per-stage injury tick (`rbr_sse_non4gb:0x005cd230`, called at `0x5c950a`):
    /// zeroes `last_stage_par_delta` and clears injuries with `duration <= 2`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd230
    pub fn stage_start_tick(&mut self) {
        self.last_stage_par_delta = 0.0;
        if self.driver_injury_duration <= 2 {
            self.driver_injury = 0;
            self.driver_injury_duration = 0;
        }
        if self.codriver_injury_duration <= 2 {
            self.codriver_injury = 0;
            self.codriver_injury_duration = 0;
        }
    }

    /// Retail per-section injury tick (`rbr_sse_non4gb:0x005cd1e0`, called at `0x5c9693`):
    /// if `inj != 0`: `dur == 0 -> inj = 0`, else if `dur <= 1 -> dur = 0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd1e0
    pub fn section_start_tick(&mut self) {
        if self.driver_injury != 0 {
            if self.driver_injury_duration == 0 {
                self.driver_injury = 0;
            } else if self.driver_injury_duration <= 1 {
                self.driver_injury_duration = 0;
            }
        }
        if self.codriver_injury != 0 {
            if self.codriver_injury_duration == 0 {
                self.codriver_injury = 0;
            } else if self.codriver_injury_duration <= 1 {
                self.codriver_injury_duration = 0;
            }
        }
    }

    /// Retail `CAIDriver::RollDriverInjury` (`rbr_sse_non4gb:0x005cd6c0`). Returns `true` on DNF withdrawal.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd6c0, rbr_sse_non4gb:0x005c91c0
    pub fn roll_driver_injury(
        &mut self,
        cfg: &AiSimConfig,
        base_endurance: u8,
        inj_delta: i8,
        r_roll: u32,
        r_withdraw: u32,
    ) -> bool {
        let eff_end = i32::from(self.effective_endurance(base_endurance));
        let roll = ((r_roll % 20) as i32 + 1 + (i32::from(inj_delta) - eff_end)).clamp(1, 20);
        let new_lvl = cfg.lookup_driver_injury(roll);
        // Retail `0x005cd706..0x005cd70c`: non-escalating injury returns `false` immediately
        // without re-rolling withdrawal.
        if new_lvl < self.driver_injury {
            return false;
        }
        self.driver_injury = new_lvl;
        self.driver_injury_duration = match new_lvl {
            1 => 1,
            2 => 2,
            3 => 3,
            4..=7 => 4,
            _ => 0,
        };
        // Retail `0x005cd762`: re-reads `GetEffectiveEndurance()` AFTER writing `driver_injury`.
        let post_eff_end = i32::from(self.effective_endurance(base_endurance));
        new_lvl >= 5 && ((r_withdraw % 100) as i32) < (8 - post_eff_end) * 10
    }

    /// Retail `CAIDriver::RollCoDriverInjury` (`rbr_sse_non4gb:0x005cd7b0`): duration map gives
    /// level 2 duration `3` (`1=>1, 2|3=>3, 4..=7=>4`). Returns `true` on DNF withdrawal.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd7b0, rbr_sse_non4gb:0x005c91f0
    pub fn roll_codriver_injury(
        &mut self,
        cfg: &AiSimConfig,
        base_endurance: u8,
        inj_delta: i8,
        r_roll: u32,
        r_withdraw: u32,
    ) -> bool {
        let eff_end = i32::from(self.effective_endurance(base_endurance));
        let roll = ((r_roll % 20) as i32 + 1 + (i32::from(inj_delta) - eff_end)).clamp(1, 20);
        let new_lvl = cfg.lookup_codriver_injury(roll);
        // Retail `0x005cd7f6..0x005cd7fc`: non-escalating injury returns `false` immediately.
        if new_lvl < self.codriver_injury {
            return false;
        }
        self.codriver_injury = new_lvl;
        self.codriver_injury_duration = match new_lvl {
            1 => 1,
            2 | 3 => 3,
            4..=7 => 4,
            _ => 0,
        };
        new_lvl >= 5 && ((r_withdraw % 100) as i32) < (8 - eff_end) * 10
    }

    /// Retail `CAICar::ApplyPartDamage` (`rbr_sse_non4gb:0x005ccf80`): uses `part_hit_count[8]`,
    /// Section 6 blow limits `[2, 2, 1]` (`0x005c9130`), and breakdown ratios `[(20,1),(70,10),(100,10)]`
    /// (`0x005c9140`). Returns `true` when the part escalates to Terminal (`4`, DNF!).
    ///
    /// Provenance: rbr_sse_non4gb:0x005ccf80, rbr_sse_non4gb:0x005c9130, rbr_sse_non4gb:0x005c9140
    pub fn apply_part_damage(
        &mut self,
        cfg: &AiSimConfig,
        part_id: usize,
        incoming_tier: u8,
        car_durability: u8,
        r_break: u32,
    ) -> bool {
        if part_id >= 8 || incoming_tier == 0 {
            return false;
        }
        let tier = incoming_tier.min(3);
        let cur = self.part_damage[part_id];
        if cur >= 3 {
            let (base_pct, dur_mod) = cfg.breakdown_ratio_for_tier(tier);
            let chance = base_pct - i32::from(car_durability) * dur_mod;
            if ((r_break % 100) as i32) < chance {
                self.part_damage[part_id] = 4;
                return true;
            }
            return false;
        }
        if cur > tier {
            return false;
        }
        if cur < tier {
            self.part_damage[part_id] = tier;
            self.part_hit_count[part_id] = 1;
            return false;
        }
        // `cur == tier`: increment hit count; escalate if `> blow_limit[tier - 1]`.
        let next_hits = self.part_hit_count[part_id].saturating_add(1);
        if next_hits > cfg.blow_limit_for_tier(tier) {
            self.part_damage[part_id] = cur.saturating_add(1);
            self.part_hit_count[part_id] = 1;
        } else {
            self.part_hit_count[part_id] = next_hits;
        }
        false
    }

    /// Retail `CAICar::RepairPart` (`rbr_sse_non4gb:0x005ccdc0`): zeroes both damage and hit count.
    ///
    /// Provenance: rbr_sse_non4gb:0x005ccdc0
    pub fn clear_part(&mut self, part_id: usize) {
        if part_id < 8 {
            self.part_damage[part_id] = 0;
            self.part_hit_count[part_id] = 0;
        }
    }

    /// Retail `CAICar::ResetAllDamage` (`rbr_sse_non4gb:0x005ccde0`): zeroes all 8 slots + hit counts.
    ///
    /// Provenance: rbr_sse_non4gb:0x005ccde0
    pub fn clear_all_parts(&mut self) {
        self.part_damage = [0; 8];
        self.part_hit_count = [0; 8];
    }

    /// Retail `CAIDriver::RollManagerMood` (`rbr_sse_non4gb:0x005cd4b0`): transitions `temperament`
    /// to `target_mood` iff `rand_u15 / 32767.0 >= mood_resist[cur][target]`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cd4b0, rbr_sse_non4gb:0x005c9190
    pub fn roll_manager_mood(&mut self, cfg: &AiSimConfig, target_mood: u8, rand_u15: u32) {
        let target = target_mood.min(4);
        let res = cfg.mood_resistance(self.temperament, target);
        let r = (rand_u15 & 0x7fff) as f32 / 32_767.0;
        if r >= res {
            self.temperament = target;
        }
    }
}

/// Per-team retail budget & sponsor evaluation state (`CAITeam`, `0x005d6a00`, `0x005d6df0`).
///
/// Provenance: rbr_sse_non4gb:0x005d6a00, rbr_sse_non4gb:0x005d6df0, rbr_sse_non4gb:0x005d23d0
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AiTeamBudgetState {
    pub team_name: String,
    pub budget: i32,
    pub rally_spend: i32,
    pub season_spend: i32,
    pub manager_style: u8,
}

impl AiTeamBudgetState {
    /// Retail `CAITeam::Spend` (`rbr_sse_non4gb:0x005d6a00`).
    pub fn spend(&mut self, cost: i32) {
        let c = cost.max(0);
        self.rally_spend = self.rally_spend.saturating_add(c);
        self.season_spend = self.season_spend.saturating_add(c);
    }

    /// Retail `CAITeam::UpdateBudget` (`rbr_sse_non4gb:0x005d6df0`): adjusts budget by `±100`
    /// based on `net = sponsor_score - (rally_spend >> 1)`, clamping at `100` & setting
    /// `manager_style = 3` (Economic).
    pub fn update_post_rally_budget(&mut self, sponsor_score: i32, rand_u15: u32) {
        let net = sponsor_score - (self.rally_spend >> 1);
        let roll = (rand_u15 % 100) as i32;
        if net < 0 && roll < -net {
            self.budget -= 100;
            if self.budget < 100 {
                self.manager_style = 3;
                self.budget = 100;
            }
        } else if net >= 0 && roll < net {
            self.budget = self.budget.saturating_add(100);
        }
        self.rally_spend = 0;
    }
}

/// Retail `rbr_sse_non4gb:0x005c9ec0`: AI Service Park part repair monetary cost & duration (min).
///
/// Provenance: rbr_sse_non4gb:0x005c9ec0
#[must_use]
pub fn compute_ai_part_repair_cost_and_time(
    cfg: &AiSimConfig,
    part_id: usize,
    engineering_skill: u8,
    mechanics_count: u8,
) -> (i32, u32) {
    if part_id >= 8 {
        return (0, 0);
    }
    let val = cfg.part_repair_values[part_id] as f32;
    let time = cfg.part_repair_times_min[part_id] as f32;
    let eng = i32::from(engineering_skill.clamp(1, 5));
    let mech = i32::from(mechanics_count.clamp(1, 6));
    let cost = (val * ((100 - eng) as f32 * 0.01)).trunc().max(0.0) as i32;
    let time_min = (time * ((100 - eng * mech) as f32 * 0.01)).trunc().max(0.0) as u32;
    (cost, time_min)
}

/// Retail `rbr_sse_non4gb:0x005650e0`: exports Quick Rally / RBC / HotSeat stage splits & finish
/// time to `times/{stage_id}_{log|saved}.txt` with CRLF TSV header `"Car\tCHK1\tCHK2\tFINISH\r\n"`.
///
/// Provenance: rbr_sse_non4gb:0x005650e0
pub fn export_stage_times_txt(
    times_dir: &Path,
    stage_id: u32,
    car_id: u32,
    cp1_s: f32,
    cp2_s: f32,
    finish_s: f32,
    append_log: bool,
) -> std::io::Result<PathBuf> {
    fs::create_dir_all(times_dir)?;
    let suffix = if append_log { "log" } else { "saved" };
    let path = times_dir.join(format!("{stage_id}_{suffix}.txt"));
    let write_header = !append_log || !path.is_file() || fs::metadata(&path).is_ok_and(|m| m.len() == 0);
    let mut file = if append_log {
        fs::OpenOptions::new().create(true).append(true).open(&path)?
    } else {
        fs::File::create(&path)?
    };
    if write_header {
        file.write_all(b"Car\tCHK1\tCHK2\tFINISH\r\n")?;
    }
    let row = format!("{car_id}\t{cp1_s:.6}\t{cp2_s:.6}\t{finish_s:.6}\r\n");
    file.write_all(row.as_bytes())?;
    Ok(path)
}

/// Retail AI progressive false-start penalties (`RBR!0x005c95e2`: `10 / 60 / 180 s`; 4th retires).
pub const AI_FALSE_START_PENALTIES_S: [f32; 3] = [10.0, 60.0, 180.0];

/// Retail Service Park pre-rally budget (minutes, `RBR!0x005c70b0` kind 7).
pub const SERVICE_PRE_RALLY_MINUTES: u32 = 20;
/// Retail Service Park daytime leg budget (minutes, `RBR!0x005c70b0` kind 5, after SS1 & SS3).
pub const SERVICE_SHORT_MINUTES: u32 = 20;
/// Retail Service Park overnight budget (minutes, `RBR!0x005c70b0` kind 6 `OSERVICE`, after SS4).
pub const SERVICE_OVERNIGHT_MINUTES: u32 = 40;

/// Synthesizes a realistic stock/theme-scaled PAR finish time (s) for BTB or non-classic RSF
/// stages absent from `Misc/ai/ai.ini` / `*_aitimes.tsv` / `Misc/times.ini`, using stage length
/// (`length_km`), dominant surface speed (`Tarmac=104`, `Gravel=92`, `Snow=84 km/h`), and the
/// active AI theme's median pace ratio (`0.70..=1.40`).
#[must_use]
pub fn synthesize_stage_par_time_s(
    length_km: f32,
    surface_hint: &str,
    theme_pace_ratio: f32,
) -> f32 {
    let ratio = if theme_pace_ratio.is_finite() && theme_pace_ratio > 0.0 {
        theme_pace_ratio.clamp(0.70, 1.40)
    } else {
        1.0
    };
    if length_km.is_finite() && length_km > 0.1 {
        let low = surface_hint.to_ascii_lowercase();
        let ref_speed_kmh = if low.contains("tarmac") || low.contains("asphalt") {
            104.0
        } else if low.contains("snow") || low.contains("ice") {
            84.0
        } else {
            92.0
        };
        ((length_km / ref_speed_kmh) * 3600.0 * ratio).clamp(15.0, 3600.0)
    } else {
        240.0 * ratio
    }
}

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
/// (`RBR!0x005d3b9b..0x005d3d30`, `0x005c70b0`):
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

/// Service Park overtime rounding rule:
/// - [`Self::NgpFloor`]: NGP 7.5 rev 779 (`ngp_dll:0x100e5780`, `cvttss2si` truncation: `0.001..59.999 s -> 0 s`, `60.0..119.999 s -> 10 s`, unbounded).
/// - [`Self::VanillaCeil`]: Vanilla offline RBR 1.02 SSE (`rbr_sse_non4gb:0x005cf330`, `ceil(over / 60.0) * 10.0`: `0.001..60.0 s -> 10 s`, unbounded).
///
/// Provenance: ngp_dll:0x100e5780, ngp_dll:0x100e5800, ngp_dll:0x100e5870, ngp_dll:0x100adea0, rbr_sse_non4gb:0x005cf330
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ServiceOvertimeRule {
    #[default]
    NgpFloor,
    VanillaCeil,
}

impl ServiceOvertimeRule {
    /// Computes the Service Park overtime penalty in seconds for `overtime_s` (`> 0.0`).
    #[must_use]
    pub fn compute_penalty_s(self, overtime_s: f32) -> f32 {
        if !overtime_s.is_finite() || overtime_s <= 0.0 {
            return 0.0;
        }
        let mins = match self {
            Self::NgpFloor => (overtime_s / 60.0).trunc(),
            Self::VanillaCeil => (overtime_s / 60.0).ceil(),
        };
        let pen = mins * SERVICE_OVERTIME_PENALTY_PER_MIN_S;
        if pen.is_finite() { pen.max(0.0) } else { f32::MAX }
    }
}

/// Retail `CRepairPartTree` live execution phase (`rbr_sse_non4gb:0x005b06f0`, `0x005b0820`, `0x005afbd0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RepairNodePhase {
    #[default]
    Pending,
    Unmounting,
    Mounting,
    Done,
}

/// One node in the runtime `CRepairPartTree` hierarchy (`rbr_sse_non4gb:0x005b16f0`, `0x005b0dc0`).
#[derive(Debug, Clone)]
pub struct ServiceRepairTreeNode {
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    pub depth: usize,
    pub physics_id: i32,
    pub part_name: String,
    pub importance: i32,
    pub nominal_unmount_s: f32,
    pub nominal_mount_s: f32,
    pub actual_unmount_s: f32,
    pub actual_mount_s: f32,
    pub elapsed_s: f32,
    pub phase: RepairNodePhase,
    pub severity_tier: u8,
    pub damage_01: f32,
    pub priority_score: u32,
}

/// One selectable repair item inside a timed Service Park session.
#[derive(Debug, Clone)]
pub struct ServiceRepairItem {
    pub part_name: String,
    pub physics_id: i32,
    pub importance: i32,
    pub damage_01: f32,
    /// Discrete retail `NRepair::*Damage` / NGP 5-tier severity (`0..=5`, clamped `0..=4` for UI).
    pub severity_tier: u8,
    /// Retail `CSelectPartsUI::vfn_03` (`0x005c60cd`) English label (`Fine / Light / Medium / Severe / Lost`).
    pub severity_label: &'static str,
    /// Retail `CRepairPartTree::GetPriority` (`0x005b0320`) score: `SEVERITY_WEIGHT[tier] * importance`.
    pub priority_score: u32,
    pub depth: usize,
    pub phase: RepairNodePhase,
    pub repair_time_s: f32,
    pub selected: bool,
    /// Optional index into [`ServiceParkSession::tree_nodes`].
    pub node_idx: Option<usize>,
    /// Descendant `(physics_id, name)` entries inside this node's `repair.ini` subtree covered when
    /// ordered (`RBR!0x005b0b50`, `D3-10` — preserves child `physics_id` for typo-resilient repair).
    pub covered_descendants: Vec<(i32, String)>,
}

/// Active timed Service Park session between rally legs (`RBR!0x005b0dc0`, `NGP!0x100f3f4c`,
/// `NGP!0x100e5780`, `RBR!0x005cf330`, `0x005b19c0` `SP_MANADV`, `0x005b1640` live repair tick).
#[derive(Debug, Clone)]
pub struct ServiceParkSession {
    pub rally_name: String,
    pub completed_stage_index: usize,
    pub allowed_minutes: u32,
    pub skill_tier: usize,
    /// Team mechanic crew size (`1..=6`; larger crews repair strictly faster per `RBR!0x005b0dc0` + `NGP!0x100f3f4c`).
    pub mechanic_count: usize,
    pub overtime_rule: ServiceOvertimeRule,
    pub items: Vec<ServiceRepairItem>,
    /// Full hierarchical `CRepairPartTree` nodes (`RBR!0x005b16f0`, `0x005b13d0`, `0x005b1900`).
    pub tree_nodes: Vec<ServiceRepairTreeNode>,
    /// Active top-level ordered roots in `tree_nodes` (`CRepairManager.order_list`).
    pub order_roots: Vec<usize>,
    /// Live Service Park countdown clock in seconds (starts at `allowed_seconds()`, goes negative on overtime).
    pub remaining_s: f32,
    /// Retail `CServiceParkTimer.time_scale`: `1.0` while choosing parts, `30.0` once repairing (`0x005c5a7b`).
    pub time_scale: f32,
    /// `true` once the player starts live repairs (`CRepairManager.repair_in_progress`, `0x005afe30`).
    pub repair_in_progress: bool,
    /// Retail `1.0 s` post-completion hold before committing (`CServiceParkTimerUI::vfn_02`, `0x005c5600`).
    pub post_complete_delay_s: f32,
    /// `true` once live ticking or `start_repairs()` has advanced `remaining_s`.
    pub live_clock_used: bool,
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

    /// Overrides the Service Park overtime rounding rule ([`ServiceOvertimeRule::NgpFloor`] vs
    /// [`ServiceOvertimeRule::VanillaCeil`]).
    #[must_use]
    pub const fn with_overtime_rule(mut self, rule: ServiceOvertimeRule) -> Self {
        self.overtime_rule = rule;
        self
    }

    /// Builds a Service Park job list from live mechanical [`VehicleDamageState`], persistent
    /// 4×8-sector tyre & 4-wheel brake [`StageWearState`], and optional car `repair.ini`
    /// (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`/`0x10063ab0`/`0x10063dc0`).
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
        let mechanic_count =
            mechanic_count.clamp(1, rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len());
        let clean_wear = wear.sanitized();
        let mut tree_nodes: Vec<ServiceRepairTreeNode> = Vec::new();
        let mut items = Vec::new();
        let mut order_roots = Vec::new();
        let mut covered_channels = Vec::new();
        let mut covered_tyre_corners = [false; 4];
        let mut covered_brake_corners = [false; 4];
        let mut tree_has_tyres = false;
        let mut tree_has_brakes = false;
        // Deterministic MSVC-style LCG for `0x005b0dc0` unmount/mount variance sampling.
        let mut var_seed: u32 = (completed_stage_index as u32)
            .wrapping_mul(0x9e37_79b9)
            .wrapping_add(damage.damage_rng_seed.max(1));
        let mut next_u15 = || -> u16 {
            var_seed = var_seed.wrapping_mul(214_013).wrapping_add(2_531_011);
            ((var_seed >> 16) & 0x7fff) as u16
        };

        // Helper computing discrete `(severity_tier, damage_01)` for any tree node.
        let eval_node_severity = |physics_id: i32, part_name: &str| -> (u8, f32) {
            if let Some(wi) = Self::tyre_corner_from_node(physics_id, part_name) {
                let tier = clean_wear.tyre_severity_tier(wi);
                let mean = clean_wear.tyre_mean_wear_01(wi);
                return (tier, mean);
            }
            if let Some(wi) = Self::brake_pad_corner_from_node(physics_id, part_name) {
                let d = clean_wear.brake_wear[wi];
                if d.is_finite() && d > 0.01 {
                    let tier = rbr_physics::ngp_classify_5tier(d).max(1);
                    return (tier, d.clamp(0.0, 1.0));
                }
                return (0, 0.0);
            }
            let Some(ch) = VehicleDamageState::repair_channel_for_node(physics_id, part_name) else {
                return (0, 0.0);
            };
            let tier = damage.channel_severity_tier(ch);
            let d = damage.channel_damage_01(ch).clamp(0.0, 1.0);
            (tier, d)
        };

        if let Some(t) = tree {
            // 1. Instantiate full runtime `CRepairPartTree` hierarchy (`0x005b16f0` + `0x005b0dc0`).
            fn build_runtime_subtree(
                node: &rbr_formats::season::RepairPartNode,
                parent: Option<usize>,
                depth: usize,
                skill_tier: usize,
                mechanic_count: usize,
                eval: &impl Fn(i32, &str) -> (u8, f32),
                next_u15: &mut impl FnMut() -> u16,
                out: &mut Vec<ServiceRepairTreeNode>,
            ) -> usize {
                let idx = out.len();
                let (nom_u, nom_m) = node.scaled_nominal_unmount_mount_s(skill_tier, mechanic_count);
                let (act_u, act_m) = node.sample_actual_durations_s(
                    skill_tier,
                    mechanic_count,
                    next_u15(),
                    next_u15(),
                );
                let (severity_tier, damage_01) = eval(node.physics_id, &node.name);
                let w = rbr_physics::NREPAIR_SEVERITY_WEIGHTS[usize::from(severity_tier.min(5))];
                let priority_score = w.saturating_mul(node.importance.max(0) as u32);
                out.push(ServiceRepairTreeNode {
                    parent,
                    children: Vec::new(),
                    depth,
                    physics_id: node.physics_id,
                    part_name: node.name.clone(),
                    importance: node.importance,
                    nominal_unmount_s: nom_u,
                    nominal_mount_s: nom_m,
                    actual_unmount_s: act_u,
                    actual_mount_s: act_m,
                    elapsed_s: 0.0,
                    phase: RepairNodePhase::Pending,
                    severity_tier,
                    damage_01,
                    priority_score,
                });
                let mut child_indices = Vec::with_capacity(node.children.len());
                for ch in &node.children {
                    let cidx = build_runtime_subtree(
                        ch,
                        Some(idx),
                        depth + 1,
                        skill_tier,
                        mechanic_count,
                        eval,
                        next_u15,
                        out,
                    );
                    child_indices.push(cidx);
                }
                out[idx].children = child_indices;
                idx
            }

            for root in &t.roots {
                build_runtime_subtree(
                    root,
                    None,
                    0,
                    skill_tier,
                    mechanic_count,
                    &eval_node_severity,
                    &mut next_u15,
                    &mut tree_nodes,
                );
            }

            // 2. Walk pre-order across `tree_nodes` to build initial deduplicated top-level orders
            //    (`RBR!0x005b0b50` + `0x005b13d0` + `NGP!0x10063ab0`/`0x10063dc0`).
            for idx in 0..tree_nodes.len() {
                let pid = tree_nodes[idx].physics_id;
                let pname = tree_nodes[idx].part_name.clone();
                let imp = tree_nodes[idx].importance;
                let depth = tree_nodes[idx].depth;
                let tier = tree_nodes[idx].severity_tier;
                let d = tree_nodes[idx].damage_01;
                let prio = tree_nodes[idx].priority_score;

                if let Some(wi) = Self::tyre_corner_from_node(pid, &pname) {
                    tree_has_tyres = true;
                    if covered_tyre_corners[wi] || tier == 0 {
                        continue;
                    }
                    covered_tyre_corners[wi] = true;
                    let time_s = Self::subtree_nominal_time_s_static(&tree_nodes, idx);
                    order_roots.push(idx);
                    items.push(ServiceRepairItem {
                        part_name: pname,
                        physics_id: pid,
                        importance: imp,
                        damage_01: d,
                        severity_tier: tier,
                        severity_label: rbr_physics::part_severity_label(tier),
                        priority_score: prio,
                        depth,
                        phase: RepairNodePhase::Pending,
                        repair_time_s: time_s,
                        selected: true,
                        node_idx: Some(idx),
                        covered_descendants: Vec::new(),
                    });
                    continue;
                }
                if let Some(wi) = Self::brake_pad_corner_from_node(pid, &pname) {
                    tree_has_brakes = true;
                    if covered_brake_corners[wi] || tier == 0 {
                        continue;
                    }
                    covered_brake_corners[wi] = true;
                    let time_s = Self::subtree_nominal_time_s_static(&tree_nodes, idx);
                    order_roots.push(idx);
                    items.push(ServiceRepairItem {
                        part_name: pname,
                        physics_id: pid,
                        importance: imp,
                        damage_01: d,
                        severity_tier: tier,
                        severity_label: rbr_physics::part_severity_label(tier),
                        priority_score: prio,
                        depth,
                        phase: RepairNodePhase::Pending,
                        repair_time_s: time_s,
                        selected: true,
                        node_idx: Some(idx),
                        covered_descendants: Vec::new(),
                    });
                    continue;
                }
                let Some(ch) = VehicleDamageState::repair_channel_for_node(pid, &pname) else {
                    continue;
                };
                if covered_channels.contains(&ch) || tier == 0 {
                    continue;
                }
                let time_s = Self::subtree_nominal_time_s_static(&tree_nodes, idx);
                covered_channels.push(ch);
                let mut covered_descendants = Vec::new();
                let mut stack: Vec<usize> = tree_nodes[idx].children.clone();
                while let Some(cidx) = stack.pop() {
                    let cnode = &tree_nodes[cidx];
                    covered_descendants.push((cnode.physics_id, cnode.part_name.clone()));
                    if let Some(child_ch) =
                        VehicleDamageState::repair_channel_for_node(cnode.physics_id, &cnode.part_name)
                        && !covered_channels.contains(&child_ch)
                    {
                        covered_channels.push(child_ch);
                    }
                    if let Some(bwi) =
                        Self::brake_corner_from_node(cnode.physics_id, &cnode.part_name)
                    {
                        covered_brake_corners[bwi] = true;
                        tree_has_brakes = true;
                    }
                    if let Some(twi) =
                        Self::tyre_corner_from_node(cnode.physics_id, &cnode.part_name)
                    {
                        covered_tyre_corners[twi] = true;
                        tree_has_tyres = true;
                    }
                    stack.extend(cnode.children.iter().copied());
                }
                order_roots.push(idx);
                items.push(ServiceRepairItem {
                    part_name: pname,
                    physics_id: pid,
                    importance: imp,
                    damage_01: d,
                    severity_tier: tier,
                    severity_label: rbr_physics::part_severity_label(tier),
                    priority_score: prio,
                    depth,
                    phase: RepairNodePhase::Pending,
                    repair_time_s: time_s,
                    selected: true,
                    node_idx: Some(idx),
                    covered_descendants,
                });
            }
        }

        // Fallback standard subsystem list for any modeled damaged channel not covered by
        // `repair.ini` (or when no `repair.ini` is available). Deduplicated by canonical
        // `RepairChannel` so no modeled channel is ever billed twice.
        let skill_mul = rbr_formats::season::REPAIR_SKILL_MULTIPLIERS
            [skill_tier.min(rbr_formats::season::REPAIR_SKILL_MULTIPLIERS.len() - 1)];
        let crew_idx = mechanic_count
            .saturating_sub(1)
            .min(rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS.len() - 1);
        let crew_mul = rbr_formats::season::REPAIR_CREW_SIZE_MULTIPLIERS[crew_idx];
        let fallback_parts = [
            ("EngineBlock", 23, 10, 320.0f32),
            ("Radiator", 10, 9, 150.0),
            ("WaterPump", 11, 8, 120.0),
            ("OilPump", 12, 8, 120.0),
            ("OilSump", 13, 9, 180.0),
            ("Turbo", 20, 8, 220.0),
            ("TurboHosing", 21, 6, 100.0),
            ("Intercooler", 22, 6, 120.0),
            ("Gearbox", 30, 8, 280.0),
            ("GearActuator", 31, 7, 140.0),
            ("Clutch", 32, 7, 240.0),
            ("Starter", 33, 8, 220.0),
            ("Battery", 34, 7, 120.0),
            ("Hydraulics", 35, 7, 160.0),
            ("Electrical", 36, 7, 160.0),
            ("BrakeCircuit", 37, 9, 180.0),
            ("FrontDiff", 90, 7, 200.0),
            ("CenterDiff", 91, 7, 200.0),
            ("RearDiff", 92, 7, 200.0),
            ("DamperLF", 101, 7, 130.0),
            ("DamperRF", 121, 7, 130.0),
            ("DamperLB", 141, 7, 130.0),
            ("DamperRB", 161, 7, 130.0),
            ("DriveShaftLF", 102, 8, 150.0),
            ("DriveShaftRF", 122, 8, 150.0),
            ("DriveShaftLB", 142, 8, 150.0),
            ("DriveShaftRB", 162, 8, 150.0),
            ("ControlArmLF", 103, 6, 130.0),
            ("ControlArmRF", 123, 6, 130.0),
            ("ControlArmLB", 143, 6, 130.0),
            ("ControlArmRB", 163, 6, 130.0),
            ("SteeringRodLF", 104, 6, 120.0),
            ("SteeringRodRF", 124, 6, 120.0),
            ("SteeringRodLB", 144, 6, 120.0),
            ("SteeringRodRB", 164, 6, 120.0),
            ("BrakeCaliperLF", 108, 7, 120.0),
            ("BrakeCaliperRF", 128, 7, 120.0),
            ("BrakeCaliperLB", 148, 7, 120.0),
            ("BrakeCaliperRB", 168, 7, 120.0),
            ("TopMount_LF", 110, 6, 120.0),
            ("TopMount_RF", 130, 6, 120.0),
            ("TopMount_LR", 150, 6, 120.0),
            ("TopMount_RR", 170, 6, 120.0),
            ("HubLF", 111, 6, 140.0),
            ("HubRF", 131, 6, 140.0),
            ("HubLB", 151, 6, 140.0),
            ("HubRB", 171, 6, 140.0),
            ("wheel_LF", 105, 7, 75.0),
            ("wheel_RF", 125, 7, 75.0),
            ("wheel_LB", 145, 7, 75.0),
            ("wheel_RB", 165, 7, 75.0),
            ("FrontBumper", 50, 2, 110.0),
            ("RearBumper", 51, 2, 110.0),
            ("Bonnet", 44, 3, 120.0),
            ("BonnetLock", 45, 3, 60.0),
            ("RearWing", 52, 4, 120.0),
            ("LeftDoor", 40, 2, 110.0),
            ("LDoorLock", 41, 2, 50.0),
            ("RightDoor", 42, 2, 110.0),
            ("RDoorLock", 43, 2, 50.0),
            ("Exhaust", 46, 2, 100.0),
            ("ExhaustMount", 47, 2, 60.0),
            ("Windshield", 28, 5, 110.0),
            ("Headlights", 53, 3, 90.0),
            ("Bodywork", 29, 3, 210.0),
        ];
        // When `tree` is present, avoid duplicating shared `+0x3b10` (`TurboHosing`/`Intercooler`)
        // in fallback if either node was already offered by the tree.
        let mut add_flat_node = |name: &str, pid: i32, imp: i32, tier: u8, d: f32, time_s: f32| {
            let nidx = tree_nodes.len();
            let half = time_s * 0.5;
            let w = rbr_physics::NREPAIR_SEVERITY_WEIGHTS[usize::from(tier.min(5))];
            let prio = w.saturating_mul(imp.max(0) as u32);
            tree_nodes.push(ServiceRepairTreeNode {
                parent: None,
                children: Vec::new(),
                depth: 0,
                physics_id: pid,
                part_name: name.to_string(),
                importance: imp,
                nominal_unmount_s: half,
                nominal_mount_s: half,
                actual_unmount_s: half,
                actual_mount_s: half,
                elapsed_s: 0.0,
                phase: RepairNodePhase::Pending,
                severity_tier: tier,
                damage_01: d,
                priority_score: prio,
            });
            order_roots.push(nidx);
            items.push(ServiceRepairItem {
                part_name: name.to_string(),
                physics_id: pid,
                importance: imp,
                damage_01: d,
                severity_tier: tier,
                severity_label: rbr_physics::part_severity_label(tier),
                priority_score: prio,
                depth: 0,
                phase: RepairNodePhase::Pending,
                repair_time_s: time_s,
                selected: true,
                node_idx: Some(nidx),
                covered_descendants: Vec::new(),
            });
        };

        for (name, pid, imp, base_s) in fallback_parts {
            let Some(ch) = VehicleDamageState::repair_channel_for_node(pid, name) else {
                continue;
            };
            if covered_channels.contains(&ch) {
                continue;
            }
            if matches!(
                ch,
                rbr_physics::RepairChannel::TurboHosing
                    | rbr_physics::RepairChannel::TurboIntercooler
            ) && (covered_channels.contains(&rbr_physics::RepairChannel::TurboHosing)
                || covered_channels.contains(&rbr_physics::RepairChannel::TurboIntercooler))
            {
                continue;
            }
            let tier = damage.channel_severity_tier(ch);
            if tier > 0 {
                let d = damage.channel_damage_01(ch).clamp(0.0, 1.0);
                covered_channels.push(ch);
                add_flat_node(name, pid, imp, tier, d, base_s * skill_mul * crew_mul);
            }
        }
        let max_tyre_tier = (0..4)
            .map(|c| clean_wear.tyre_severity_tier(c))
            .max()
            .unwrap_or(0);
        if !tree_has_tyres && max_tyre_tier > 0 {
            let tyre_wear = clean_wear.max_tyre_wear_01();
            add_flat_node(
                "Tyres",
                900,
                7,
                max_tyre_tier,
                tyre_wear,
                120.0 * skill_mul * crew_mul,
            );
        }
        let brake_wear = clean_wear.max_brake_wear_01();
        if !tree_has_brakes && brake_wear > 0.01 {
            let b_tier = rbr_physics::ngp_classify_5tier(brake_wear).max(1);
            add_flat_node(
                "Brakes",
                901,
                6,
                b_tier,
                brake_wear,
                150.0 * skill_mul * crew_mul,
            );
        }
        items.sort_by(|a, b| {
            b.priority_score
                .cmp(&a.priority_score)
                .then_with(|| b.importance.cmp(&a.importance))
                .then_with(|| b.damage_01.total_cmp(&a.damage_01))
        });
        let allowed_s = (u64::from(allowed_minutes) * 60) as f32;
        Self {
            rally_name,
            completed_stage_index,
            allowed_minutes,
            skill_tier,
            mechanic_count,
            overtime_rule: ServiceOvertimeRule::NgpFloor,
            items,
            tree_nodes,
            order_roots,
            remaining_s: allowed_s,
            time_scale: 1.0,
            repair_in_progress: false,
            post_complete_delay_s: 0.0,
            live_clock_used: false,
        }
    }

    fn subtree_nominal_time_s_static(nodes: &[ServiceRepairTreeNode], root_idx: usize) -> f32 {
        let mut total = 0.0f32;
        let mut stack = vec![root_idx];
        while let Some(idx) = stack.pop() {
            if let Some(n) = nodes.get(idx) {
                let u = if n.nominal_unmount_s.is_finite() {
                    n.nominal_unmount_s.max(0.0)
                } else {
                    0.0
                };
                let m = if n.nominal_mount_s.is_finite() {
                    n.nominal_mount_s.max(0.0)
                } else {
                    0.0
                };
                let next = total + u + m;
                total = if next.is_finite() { next } else { f32::MAX };
                stack.extend(n.children.iter().copied());
            }
        }
        total
    }

    /// Returns `true` if `node_idx` or any of its ancestors is directly in `order_roots`
    /// (`rbr_sse_non4gb:0x005b09e0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b09e0
    #[must_use]
    pub fn is_node_covered_by_order(&self, node_idx: usize) -> bool {
        let mut cur = Some(node_idx);
        while let Some(i) = cur {
            if self.order_roots.contains(&i) {
                return true;
            }
            cur = self.tree_nodes.get(i).and_then(|n| n.parent);
        }
        false
    }

    /// Hierarchical `CRepairManager::AddOrderAndPruneChildren` (`rbr_sse_non4gb:0x005b13d0`):
    /// appends `node_idx` to `order_roots` if not already covered, then removes any existing order
    /// that is a descendant of `node_idx`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b13d0, rbr_sse_non4gb:0x005b18c0
    pub fn add_order_and_prune(&mut self, node_idx: usize) {
        if self.repair_in_progress
            || node_idx >= self.tree_nodes.len()
            || self.is_node_covered_by_order(node_idx)
        {
            return;
        }
        self.order_roots.push(node_idx);
        let nodes = &self.tree_nodes;
        self.order_roots.retain(|&other| {
            if other == node_idx {
                return true;
            }
            let mut cur = nodes.get(other).and_then(|n| n.parent);
            while let Some(p) = cur {
                if p == node_idx {
                    return false;
                }
                cur = nodes.get(p).and_then(|n| n.parent);
            }
            true
        });
        self.sync_items_from_order_roots();
    }

    /// Helper `0x005b1460`: recursively enqueues the topmost damaged descendants of `node_idx`.
    fn add_topmost_damaged_in_subtree(&mut self, node_idx: usize) {
        let Some(node) = self.tree_nodes.get(node_idx) else {
            return;
        };
        if node.severity_tier > 0 {
            self.add_order_and_prune(node_idx);
        } else {
            let children = node.children.clone();
            for ch in children {
                self.add_topmost_damaged_in_subtree(ch);
            }
        }
    }

    /// Hierarchical `CRepairManager::RemoveOrSplitParentOrder` (`rbr_sse_non4gb:0x005b1900` +
    /// `0x005b1460`): finds the covering top-level order for `node_idx`, removes it from
    /// `order_roots`, and re-inserts its topmost damaged descendants individually.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b1900, rbr_sse_non4gb:0x005b1460, rbr_sse_non4gb:0x005b1ae0
    pub fn remove_or_split_order(&mut self, node_idx: usize) {
        if self.repair_in_progress || !self.is_node_covered_by_order(node_idx) {
            return;
        }
        let mut cur = Some(node_idx);
        while let Some(i) = cur {
            if let Some(pos) = self.order_roots.iter().position(|&r| r == i) {
                self.order_roots.remove(pos);
                let children = self.tree_nodes[i].children.clone();
                for ch in children {
                    self.add_topmost_damaged_in_subtree(ch);
                }
                self.sync_items_from_order_roots();
                return;
            }
            cur = self.tree_nodes.get(i).and_then(|n| n.parent);
        }
    }

    /// Dynamic live estimate for one node (`rbr_sse_non4gb:0x005b01b0`, `0x005b0200`):
    /// linearly interpolates from nominal toward randomized actual duration during active phases.
    #[must_use]
    pub fn dynamic_single_node_estimate_s(&self, node_idx: usize) -> f32 {
        let Some(n) = self.tree_nodes.get(node_idx) else {
            return 0.0;
        };
        let interp = |nom: f32, act: f32, elapsed: f32| -> f32 {
            let nom = if nom.is_finite() { nom.max(0.0) } else { 0.0 };
            let act = if act.is_finite() { act.max(0.0) } else { 0.0 };
            if act <= 1e-6 {
                act
            } else {
                let p = (elapsed / act).clamp(0.0, 1.0);
                (nom + (act - nom) * p).max(0.0)
            }
        };
        let u = match n.phase {
            RepairNodePhase::Pending => n.nominal_unmount_s.max(0.0),
            RepairNodePhase::Unmounting => {
                interp(n.nominal_unmount_s, n.actual_unmount_s, n.elapsed_s)
            }
            RepairNodePhase::Mounting | RepairNodePhase::Done => n.actual_unmount_s.max(0.0),
        };
        let m = match n.phase {
            RepairNodePhase::Pending | RepairNodePhase::Unmounting => n.nominal_mount_s.max(0.0),
            RepairNodePhase::Mounting => interp(n.nominal_mount_s, n.actual_mount_s, n.elapsed_s),
            RepairNodePhase::Done => n.actual_mount_s.max(0.0),
        };
        let sum = u + m;
        if sum.is_finite() { sum } else { f32::MAX }
    }

    /// Recursive dynamic live estimate across a subtree (`rbr_sse_non4gb:0x005b0a50`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b0a50
    #[must_use]
    pub fn dynamic_subtree_estimate_s(&self, root_idx: usize) -> f32 {
        let mut total = 0.0f32;
        let mut stack = vec![root_idx];
        while let Some(i) = stack.pop() {
            let next = total + self.dynamic_single_node_estimate_s(i);
            total = if next.is_finite() { next } else { f32::MAX };
            if let Some(n) = self.tree_nodes.get(i) {
                stack.extend(n.children.iter().copied());
            }
        }
        total
    }

    /// Total dynamic live estimate across all active `order_roots` (`rbr_sse_non4gb:0x005b14f0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b14f0
    #[must_use]
    pub fn dynamic_estimated_time_s(&self) -> f32 {
        self.order_roots.iter().copied().fold(0.0f32, |acc, r| {
            let next = acc + self.dynamic_subtree_estimate_s(r);
            if next.is_finite() { next } else { f32::MAX }
        })
    }

    /// Retail Manager's / Mechanic's Advice (`SP_MANADV`, `rbr_sse_non4gb:0x005b19c0` + `0x005b0320`
    /// + NGP-fixed `qsort` comparator `0x005b0c90` / `ngp_dll:0x100f3e86`):
    /// 1. Collects all damaged nodes (`severity_tier > 0`) sorted ascending by
    ///    `priority_score = NREPAIR_SEVERITY_WEIGHTS[tier] * importance`.
    /// 2. Enqueues all damaged nodes via hierarchical [`Self::add_order_and_prune`].
    /// 3. Iteratively drops direct top-level orders with `priority_score < 80` via
    ///    [`Self::remove_or_split_order`] until `dynamic_estimated_time_s() <= remaining_s`
    ///    (or only `priority_score >= 80` parts remain — critical parts are never dropped!).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b19c0, rbr_sse_non4gb:0x005b0320, rbr_sse_non4gb:0x005b0c90, ngp_dll:0x100f3e86
    pub fn apply_mechanics_advice(&mut self) -> usize {
        if self.repair_in_progress || self.tree_nodes.is_empty() {
            return self.order_roots.len();
        }
        self.order_roots.clear();
        let mut damaged: Vec<usize> = (0..self.tree_nodes.len())
            .filter(|&i| self.tree_nodes[i].severity_tier > 0)
            .collect();
        damaged.sort_by(|&a, &b| {
            self.tree_nodes[a]
                .priority_score
                .cmp(&self.tree_nodes[b].priority_score)
                .then_with(|| a.cmp(&b))
        });
        for &idx in &damaged {
            self.add_order_and_prune(idx);
        }
        let budget_s = self.remaining_s.max(0.0);
        loop {
            let mut removed_any = false;
            for &idx in &damaged {
                if self.dynamic_estimated_time_s() <= budget_s {
                    self.sync_items_from_order_roots();
                    return self.order_roots.len();
                }
                if self.order_roots.contains(&idx) && self.tree_nodes[idx].priority_score < 80 {
                    self.remove_or_split_order(idx);
                    removed_any = true;
                }
            }
            if !removed_any {
                break;
            }
        }
        self.sync_items_from_order_roots();
        self.order_roots.len()
    }

    fn sync_items_from_order_roots(&mut self) {
        // Mark existing items selected iff their node is covered by `order_roots`.
        for item in &mut self.items {
            if let Some(nidx) = item.node_idx {
                item.selected = self.order_roots.contains(&nidx);
                if let Some(n) = self.tree_nodes.get(nidx) {
                    item.phase = n.phase;
                }
            }
        }
        // Append any newly exposed split-child order roots that were not previously in `items`.
        for &ridx in &self.order_roots {
            if self.items.iter().any(|it| it.node_idx == Some(ridx)) {
                continue;
            }
            let Some(n) = self.tree_nodes.get(ridx) else {
                continue;
            };
            let mut covered_descendants = Vec::new();
            let mut stack = n.children.clone();
            while let Some(cidx) = stack.pop() {
                if let Some(cn) = self.tree_nodes.get(cidx) {
                    covered_descendants.push((cn.physics_id, cn.part_name.clone()));
                    stack.extend(cn.children.iter().copied());
                }
            }
            self.items.push(ServiceRepairItem {
                part_name: n.part_name.clone(),
                physics_id: n.physics_id,
                importance: n.importance,
                damage_01: n.damage_01,
                severity_tier: n.severity_tier,
                severity_label: rbr_physics::part_severity_label(n.severity_tier),
                priority_score: n.priority_score,
                depth: n.depth,
                phase: n.phase,
                repair_time_s: Self::subtree_nominal_time_s_static(&self.tree_nodes, ridx),
                selected: true,
                node_idx: Some(ridx),
                covered_descendants,
            });
        }
    }

    fn sync_order_roots_from_items(&mut self) {
        self.order_roots.clear();
        for item in &self.items {
            if item.selected
                && let Some(nidx) = item.node_idx
                && nidx < self.tree_nodes.len()
                && !self.order_roots.contains(&nidx)
            {
                self.order_roots.push(nidx);
            }
        }
    }

    /// Starts live repair execution (`rbr_sse_non4gb:0x005afe30` + `0x005c5a7b`:
    /// `repair_in_progress = true`, `time_scale = 30.0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005afe30, rbr_sse_non4gb:0x005c5a7b
    pub fn start_repairs(&mut self) {
        if self.repair_in_progress {
            return;
        }
        self.sync_order_roots_from_items();
        self.repair_in_progress = true;
        self.time_scale = 30.0;
        self.live_clock_used = true;
        self.post_complete_delay_s = 0.0;
    }

    fn is_subtree_done(&self, root_idx: usize) -> bool {
        let mut stack = vec![root_idx];
        while let Some(i) = stack.pop() {
            if let Some(n) = self.tree_nodes.get(i) {
                if n.phase != RepairNodePhase::Done {
                    return false;
                }
                stack.extend(n.children.iter().copied());
            }
        }
        true
    }

    /// Returns `true` when `repair_in_progress` is active and every ordered subtree has reached
    /// [`RepairNodePhase::Done`] (`rbr_sse_non4gb:0x005b1360`, `0x005b0970`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005b1360, rbr_sse_non4gb:0x005b0970
    #[must_use]
    pub fn all_orders_done(&self) -> bool {
        self.repair_in_progress && self.order_roots.iter().all(|&r| self.is_subtree_done(r))
    }

    /// Advances one node's unmount/mount timer (`rbr_sse_non4gb:0x005afbd0`), returning leftover `dt`.
    fn advance_node_timer(elapsed: &mut f32, target: f32, dt: f32) -> (f32, bool) {
        let target = if target.is_finite() { target.max(0.0) } else { 0.0 };
        let rem_needed = (target - *elapsed).max(0.0);
        if dt >= rem_needed {
            *elapsed = target;
            (dt - rem_needed, true)
        } else {
            *elapsed += dt;
            (0.0, false)
        }
    }

    /// Phase 1 POST-ORDER unmount (`rbr_sse_non4gb:0x005b06f0`): children unmount before parent.
    fn advance_unmount_postorder(&mut self, node_idx: usize, mut dt: f32) -> (f32, bool) {
        if dt <= 0.0 {
            let phase = self.tree_nodes[node_idx].phase;
            return (0.0, matches!(phase, RepairNodePhase::Mounting | RepairNodePhase::Done));
        }
        let children = self.tree_nodes[node_idx].children.clone();
        for ch in children {
            let (left, ch_done) = self.advance_unmount_postorder(ch, dt);
            dt = left;
            if !ch_done {
                return (0.0, false);
            }
        }
        let n = &mut self.tree_nodes[node_idx];
        match n.phase {
            RepairNodePhase::Mounting | RepairNodePhase::Done => (dt, true),
            RepairNodePhase::Pending => {
                n.phase = RepairNodePhase::Unmounting;
                n.elapsed_s = 0.0;
                let (left, done) = Self::advance_node_timer(&mut n.elapsed_s, n.actual_unmount_s, dt);
                if done {
                    n.phase = RepairNodePhase::Mounting;
                    n.elapsed_s = 0.0;
                    (left, true)
                } else {
                    (0.0, false)
                }
            }
            RepairNodePhase::Unmounting => {
                let (left, done) = Self::advance_node_timer(&mut n.elapsed_s, n.actual_unmount_s, dt);
                if done {
                    n.phase = RepairNodePhase::Mounting;
                    n.elapsed_s = 0.0;
                    (left, true)
                } else {
                    (0.0, false)
                }
            }
        }
    }

    /// Phase 2 PRE-ORDER mount/repair (`rbr_sse_non4gb:0x005b0820`): parent mounts before children.
    fn advance_mount_preorder(&mut self, node_idx: usize, mut dt: f32) -> (f32, bool) {
        if dt <= 0.0 {
            return (0.0, self.tree_nodes[node_idx].phase == RepairNodePhase::Done);
        }
        let n = &mut self.tree_nodes[node_idx];
        match n.phase {
            RepairNodePhase::Done => {}
            RepairNodePhase::Mounting => {
                let (left, done) = Self::advance_node_timer(&mut n.elapsed_s, n.actual_mount_s, dt);
                if done {
                    n.phase = RepairNodePhase::Done;
                    n.elapsed_s = 0.0;
                    dt = left;
                } else {
                    return (0.0, false);
                }
            }
            RepairNodePhase::Pending | RepairNodePhase::Unmounting => return (0.0, false),
        }
        let children = self.tree_nodes[node_idx].children.clone();
        for ch in children {
            let (left, ch_done) = self.advance_mount_preorder(ch, dt);
            dt = left;
            if !ch_done {
                return (0.0, false);
            }
        }
        (dt, true)
    }

    /// Advances the Service Park live clock & repair queue by wall-clock `dt_s`
    /// (`rbr_sse_non4gb:0x005b1640`, `0x005b12b0`, `0x005b06f0`, `0x005b0820`, `0x005afbd0`).
    ///
    /// Returns `true` once all live repairs have finished AND the retail `1.0 s` post-complete
    /// hold (`0x005c5600`) has elapsed.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b1640, rbr_sse_non4gb:0x005b12b0, rbr_sse_non4gb:0x005b06f0,
    /// rbr_sse_non4gb:0x005b0820, rbr_sse_non4gb:0x005afbd0, rbr_sse_non4gb:0x005c5600
    pub fn tick(&mut self, dt_s: f32) -> bool {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return false;
        }
        self.live_clock_used = true;
        if self.all_orders_done() {
            self.post_complete_delay_s += dt_s;
            return self.post_complete_delay_s >= 1.0;
        }
        let scaled_dt = self.time_scale * dt_s;
        self.remaining_s -= scaled_dt;
        if self.repair_in_progress {
            let mut rem_dt = scaled_dt;
            let roots = self.order_roots.clone();
            for ridx in roots {
                if rem_dt <= 0.0 {
                    break;
                }
                let (after_u, unmounted) = self.advance_unmount_postorder(ridx, rem_dt);
                if !unmounted {
                    break;
                }
                let (after_m, mounted) = self.advance_mount_preorder(ridx, after_u);
                rem_dt = after_m;
                if !mounted {
                    break;
                }
            }
            for item in &mut self.items {
                if let Some(nidx) = item.node_idx
                    && let Some(n) = self.tree_nodes.get(nidx)
                {
                    item.phase = n.phase;
                }
            }
        }
        false
    }

    /// Fast-forwards all remaining live repair orders immediately (`rbr_sse_non4gb:0x005c5920` ->
    /// `0x005b11c0` -> `0x005b0620`), deducting exact remaining actual unmount+mount time from
    /// `remaining_s` and marking every ordered node [`RepairNodePhase::Done`].
    ///
    /// Provenance: rbr_sse_non4gb:0x005c5920, rbr_sse_non4gb:0x005b11c0, rbr_sse_non4gb:0x005b0620
    pub fn fast_forward(&mut self) -> f32 {
        if !self.repair_in_progress {
            self.start_repairs();
        }
        let mut deducted = 0.0f32;
        let mut stack = self.order_roots.clone();
        while let Some(idx) = stack.pop() {
            if let Some(n) = self.tree_nodes.get_mut(idx) {
                let rem = match n.phase {
                    RepairNodePhase::Pending => n.actual_unmount_s.max(0.0) + n.actual_mount_s.max(0.0),
                    RepairNodePhase::Unmounting => {
                        (n.actual_unmount_s.max(0.0) - n.elapsed_s).max(0.0)
                            + n.actual_mount_s.max(0.0)
                    }
                    RepairNodePhase::Mounting => (n.actual_mount_s.max(0.0) - n.elapsed_s).max(0.0),
                    RepairNodePhase::Done => 0.0,
                };
                if rem.is_finite() {
                    deducted += rem;
                }
                n.phase = RepairNodePhase::Done;
                n.elapsed_s = 0.0;
                stack.extend(n.children.iter().copied());
            }
        }
        self.remaining_s -= deducted;
        self.live_clock_used = true;
        for item in &mut self.items {
            if item.selected {
                item.phase = RepairNodePhase::Done;
            }
        }
        deducted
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
        let diff = if self.live_clock_used {
            if self.repair_in_progress {
                -self.remaining_s
            } else {
                self.selected_repair_time_s() - self.remaining_s
            }
        } else {
            self.selected_repair_time_s() - self.allowed_seconds()
        };
        if diff.is_finite() && diff > 0.0 {
            diff
        } else {
            0.0
        }
    }

    /// Service Park overtime penalty in seconds (`10 s` per minute over allowed window) under
    /// [`Self::overtime_rule`] (default [`ServiceOvertimeRule::NgpFloor`] `ngp_dll:0x100e5780`;
    /// optional [`ServiceOvertimeRule::VanillaCeil`] `rbr_sse_non4gb:0x005cf330`).
    ///
    /// Provenance: ngp_dll:0x100e5780, rbr_sse_non4gb:0x005cf330
    #[must_use]
    pub fn overtime_penalty_s(&self) -> f32 {
        self.overtime_rule.compute_penalty_s(self.overtime_seconds())
    }

    /// Toggles repair checkbox at `index` (hierarchical split/prune when backed by `tree_nodes`,
    /// `0x005c59c5`).
    pub fn toggle_item(&mut self, index: usize) {
        if self.repair_in_progress {
            return;
        }
        let Some((was_selected, node_idx)) = self
            .items
            .get(index)
            .map(|it| (it.selected, it.node_idx))
        else {
            return;
        };
        if let Some(nidx) = node_idx
            && nidx < self.tree_nodes.len()
        {
            if was_selected {
                self.remove_or_split_order(nidx);
            } else {
                self.add_order_and_prune(nidx);
            }
            self.sync_items_from_order_roots();
        } else if let Some(item) = self.items.get_mut(index) {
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
            if let Some(wi) = Self::tyre_corner_from_node(item.physics_id, &item.part_name) {
                // Retail `RBR!0x00501010`: per-corner tyre swap resets only corner `wi`'s 8 sectors.
                tyre_sector_wear[wi] = [0.0; 8];
                continue;
            }
            if let Some(wi) = Self::brake_pad_corner_from_node(item.physics_id, &item.part_name) {
                brake_wear[wi] = 0.0;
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
            damage.repair_node(item.physics_id, &item.part_name);
            Self::maybe_reset_corner_brake_wear(item.physics_id, &item.part_name, brake_wear);
            for (desc_pid, desc_name) in &item.covered_descendants {
                damage.repair_node(*desc_pid, desc_name);
                Self::maybe_reset_corner_brake_wear(*desc_pid, desc_name, brake_wear);
            }
        }
        self.overtime_penalty_s()
    }

    fn tyre_corner_from_node(physics_id: i32, part_name: &str) -> Option<usize> {
        match physics_id {
            106 => Some(0),
            116 | 126 => Some(1),
            146 => Some(2),
            166 => Some(3),
            _ => {
                let low = part_name.trim().to_ascii_lowercase();
                if low.starts_with("tyre") || low.starts_with("tire") {
                    Self::corner_suffix_index(&low)
                } else {
                    None
                }
            }
        }
    }

    fn brake_pad_corner_from_node(physics_id: i32, part_name: &str) -> Option<usize> {
        match physics_id {
            109 => Some(0),
            129 => Some(1),
            149 => Some(2),
            169 => Some(3),
            _ => {
                let low = part_name.trim().to_ascii_lowercase();
                if low.contains("brakepad") {
                    Self::corner_suffix_index(&low)
                } else {
                    None
                }
            }
        }
    }

    fn brake_corner_from_node(physics_id: i32, part_name: &str) -> Option<usize> {
        match physics_id {
            107..=109 => Some(0),
            127..=129 => Some(1),
            147..=149 => Some(2),
            167..=169 => Some(3),
            _ => {
                let low = part_name.trim().to_ascii_lowercase();
                if low.contains("brakepad")
                    || low.contains("brakedisc")
                    || low.contains("brakecaliper")
                {
                    Self::corner_suffix_index(&low)
                } else {
                    None
                }
            }
        }
    }

    fn corner_suffix_index(low: &str) -> Option<usize> {
        if low.ends_with("lf") || low.ends_with("_fl") {
            Some(0)
        } else if low.ends_with("rf") || low.ends_with("_fr") {
            Some(1)
        } else if low.ends_with("lb") || low.ends_with("_rl") || low.ends_with("_lr") {
            Some(2)
        } else if low.ends_with("rb") || low.ends_with("_rr") {
            Some(3)
        } else {
            None
        }
    }

    fn maybe_reset_corner_brake_wear(physics_id: i32, part_name: &str, brake_wear: &mut [f32; 4]) {
        if let Some(wi) = Self::brake_corner_from_node(physics_id, part_name) {
            brake_wear[wi] = 0.0;
            return;
        }
        match VehicleDamageState::repair_channel_for_node(physics_id, part_name) {
            Some(rbr_physics::RepairChannel::WheelHub(i)) if i < 4 => brake_wear[i] = 0.0,
            _ => {}
        }
    }
}

/// Reserved internal key in `RallyCampaign::championship_points` isolating the human player's
/// accumulated points from any AI driver sharing the same display name (`A4-O5-1`,
/// `RBR!0x005d365a` / `0x005cf490`).
pub const PLAYER_POINTS_KEY: &str = "\x1f__player__";

/// Complete offline Multi-Stage Rally / Championship Season state with persistent cross-stage damage.
#[derive(Debug, Clone)]
pub struct RallyCampaign {
    pub title: String,
    pub season_tier: u8,
    pub rally_index: usize,
    /// Canonical retail `country_id` (`RBR!0x007d615c`: `0=USA, 1=Finland, 2=England, 3=Canberra,
    /// 4=Japan, 5=France`), distinct from alphabetical `SeasonData::rallies` index (`rally_index`).
    pub country_id: u8,
    pub total_rallies: usize,
    pub current_stage_idx: usize,
    pub itinerary: Vec<RallyStageEntry>,
    pub standings: Vec<StandingEntry>,
    pub championship_points: BTreeMap<String, u32>,
    /// Authoritative accumulated Championship points for the human player (`A4-O5-1`), kept
    /// distinct from AI entries in `championship_points` even when `player_name` collides with
    /// an AI driver name on `ai_roster` (`RBR!0x005d365a` / `0x005d2070`).
    pub player_championship_points: u32,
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
    /// Pre-rally Service Park budget in minutes (`20 min` kind 7, `RBR!0x005c70b0`).
    pub pre_rally_service_minutes: u32,
    /// Active AI Theme Pack identifier (`"stock"`, `"WRC2019"`, `"106Cup"`, etc.).
    pub ai_theme_id: String,
    /// Human-readable active AI Theme Pack title.
    pub ai_theme_label: String,
    /// Active RSF `*_aitimes.tsv` difficulty slider level (`0..=33`, step `3`).
    pub ai_difficulty_level: u8,
    ai_roster: AiDriverRoster,
    ai_config: AiSimConfig,
    /// Per-AI-driver rally false-start count (`RBR!0x005c95e2`: `[10, 60, 180]`, 4th retires).
    ai_false_starts: BTreeMap<String, u8>,
    /// Per-AI-driver retail runtime state (8-part damage & hit counts `0x005ccf80`, driver/codriver
    /// injury machine `0x005cd1e0..0x005cd7b0`, mood `0x005cd4b0`, and `last_stage_par_delta`).
    pub ai_runtime: BTreeMap<String, AiDriverRuntimeState>,
    /// Per-team retail budget/spend state (`0x005d6a00`, `0x005d6df0`, `0x005d23d0`).
    pub ai_team_budgets: Vec<AiTeamBudgetState>,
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
        let stage_ids_u16: Vec<u16> = slots.iter().map(|s| s.stage_id as u16).collect();
        let shakedown_id = stage_ids_u16.first().copied().unwrap_or(0);
        let weather_seed = (rally_index as u32)
            .wrapping_mul(0x9e37_79b9)
            .wrapping_add(u32::from(season_tier) * 131)
            .wrapping_add(u32::from(shakedown_id) * 17)
            .max(1);
        let country_id = rally.country_id().unwrap_or(rally_index as u8);
        let weather_plan = crate::weather::generate_rally_season_weather(
            country_id,
            shakedown_id,
            &stage_ids_u16,
            rally.setup.rain_chance,
            rally.setup.max_rain,
            rally.setup.temperature_c,
            rally.setup.fog_chance,
            weather_seed,
        );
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
            let (stage_spec, stage_name, surface_hint, stage_len_km) = if let Some(st) = matched {
                (
                    st.spec.clone(),
                    st.display_name.clone(),
                    st.surface_hint.clone(),
                    st.length_km,
                )
            } else if let Some(fallback) = catalog.stages.get(idx % catalog.stages.len().max(1)) {
                (
                    fallback.spec.clone(),
                    format!("SS{} {} (#{})", idx + 1, fallback.display_name, slot.stage_id),
                    fallback.surface_hint.clone(),
                    fallback.length_km,
                )
            } else {
                (
                    slot.stage_id.to_string(),
                    format!("SS{} Stage {}", idx + 1, slot.stage_id),
                    "Gravel".to_string(),
                    0.0,
                )
            };

            let sw = weather_plan.stages.get(idx).copied();
            let condition = if let Some(w) = sw
                && w.row.is_some()
            {
                w.condition_str().to_string()
            } else if rally.setup.rain_chance >= 60.0 && (idx % 2 == 1) {
                "wet".to_string()
            } else if rally.setup.rain_chance >= 30.0 && (idx % 3 == 2) {
                "damp".to_string()
            } else {
                "dry".to_string()
            };
            let (par_time_s, sector_par_s, par_synthesized) = if let Some(pt) = par_times
                .get(slot.stage_id)
                .filter(|t| t.finish_s.is_finite() && t.finish_s > 0.0)
            {
                let sectors = if pt.cp1_s.is_finite()
                    && pt.cp2_s.is_finite()
                    && pt.cp1_s > 0.0
                    && pt.cp2_s > pt.cp1_s
                    && pt.finish_s > pt.cp2_s
                {
                    [pt.cp1_s, pt.cp2_s - pt.cp1_s, pt.finish_s - pt.cp2_s]
                } else {
                    [pt.finish_s / 3.0; 3]
                };
                (pt.finish_s, sectors, false)
            } else {
                let synth = synthesize_stage_par_time_s(stage_len_km, &surface_hint, 1.0);
                (synth, [synth / 3.0; 3], true)
            };
            // Authentic retail RBR Service Park schedule (`RBR!0x005d3b9b..0x005d3d30`, `0x005c70b0`):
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
                sector_par_s,
                par_synthesized,
                service_after_minutes,
                weather_row: sw.and_then(|w| w.row),
                precip_intensity: sw.map_or(0.0, |w| w.precip_intensity),
                precip_chance: sw.map_or(0.0, |w| w.precip_chance),
                temperature_c: sw.map_or(rally.setup.temperature_c, |w| w.temperature_c),
            });
        }

        // Retail `RBR!0x005ab115..0x005ab4ef`, `0x00566a0f -> 0x005cf170`, `0x005b0f41..0x005b105c`
        // (`A4-O3-4`): assign player to an actual team from `ai_roster.teams` (default team `0`)
        // so `mechanic_count` (`[team+0x90]`) and `mechanic_skill_tier` (`[team+0x94] - 1`) come
        // from the team rather than `season_tier`, and the player contributes to `ai_team_budgets`.
        let player_team_idx = (!ai_roster.teams.is_empty()).then_some(0usize);
        let player_team = player_team_idx.and_then(|ti| ai_roster.teams.get(ti));
        let (mechanic_skill_tier, mechanic_count) = if let Some(team) = player_team {
            (
                usize::from(team.engineering_skill.saturating_sub(1)).min(4),
                usize::from(team.mechanics_count).clamp(1, 6),
            )
        } else {
            (
                (usize::from(season_tier) + 1).min(4),
                (usize::from(season_tier) + 2).clamp(1, 6),
            )
        };
        let stage_count = itinerary.len();
        let mut standings = Vec::with_capacity(ai_roster.drivers.len() + 1);
        standings.push(StandingEntry {
            driver_name: player_name.to_string(),
            codriver: "Co-Driver".to_string(),
            team_name: player_team.map_or_else(String::new, |t| t.name.clone()),
            car_name: String::new(),
            nationality: 0,
            is_player: true,
            last_stage_time_s: 0.0,
            total_time_s: 0.0,
            championship_points: 0,
            retired: false,
            stage_times_s: vec![0.0; stage_count],
            stage_splits_s: vec![[0.0; 3]; stage_count],
            rally_penalty_s: 0.0,
            team_index: player_team_idx,
        });
        let mut ai_runtime = BTreeMap::new();
        // Retail `RBR!0x005d3584..0x005d36dd` & `0x005d1080` (`A4-O4-1`): fixed 14-entrant roster
        // (7 teams x 2 seats); player occupies seat `2 * player_team_idx + 0`, displacing that
        // seat's AI driver whenever the team has both seats populated (`2 * ti + 1 < drivers.len()`),
        // giving 14 total entrants (1 player + 13 AI) and 2 drivers per team while preserving
        // single-AI synthetic unit-test rosters.
        let displaced_ai_idx =
            player_team_idx.filter(|&ti| ti * 2 + 1 < ai_roster.drivers.len()).map(|ti| ti * 2);
        for (drv_idx, drv) in ai_roster.drivers.iter().enumerate() {
            if displaced_ai_idx == Some(drv_idx) {
                continue;
            }
            let (team, car) = ai_roster.driver_team_and_car(drv_idx);
            let team_idx = (drv_idx / 2 < ai_roster.teams.len()).then_some(drv_idx / 2);
            standings.push(StandingEntry {
                driver_name: drv.name.clone(),
                codriver: drv.codriver.clone(),
                team_name: team.map_or_else(String::new, |t| t.name.clone()),
                car_name: car.map_or_else(String::new, |c| c.name.clone()),
                nationality: drv.nationality,
                is_player: false,
                last_stage_time_s: 0.0,
                total_time_s: 0.0,
                championship_points: 0,
                retired: false,
                stage_times_s: vec![0.0; stage_count],
                stage_splits_s: vec![[0.0; 3]; stage_count],
                rally_penalty_s: 0.0,
                team_index: team_idx,
            });
            ai_runtime.insert(
                drv.name.clone(),
                AiDriverRuntimeState {
                    temperament: drv.temperament.min(4),
                    ..AiDriverRuntimeState::default()
                },
            );
        }
        let ai_team_budgets: Vec<AiTeamBudgetState> = ai_roster
            .teams
            .iter()
            .map(|t| AiTeamBudgetState {
                team_name: t.name.clone(),
                budget: i32::from(t.budget.max(1)) * 100,
                rally_spend: 0,
                season_spend: 0,
                manager_style: t.manager_style.min(5),
            })
            .collect();

        Self {
            title: format!("{} Rally (Season {})", rally.name, season_tier),
            season_tier,
            rally_index,
            country_id,
            total_rallies,
            current_stage_idx: 0,
            itinerary,
            standings,
            championship_points: BTreeMap::new(),
            player_championship_points: 0,
            persistent_damage: VehicleDamageState::default(),
            persistent_tyre_sector_wear: [[0.0; 8]; 4],
            persistent_brake_wear: [0.0; 4],
            active_service_park: None,
            rally_finished: false,
            player_name: player_name.to_string(),
            mechanic_skill_tier,
            mechanic_count,
            last_stage_bulletins: Vec::new(),
            player_false_starts: 0,
            superally_enabled: false,
            pre_rally_service_minutes: SERVICE_PRE_RALLY_MINUTES,
            ai_theme_id: "stock".to_string(),
            ai_theme_label: "Stock RBR 2004".to_string(),
            ai_difficulty_level: DEFAULT_AI_THEME_DIFFICULTY,
            ai_roster,
            ai_config: AiSimConfig::default(),
            ai_false_starts: BTreeMap::new(),
            ai_runtime,
            ai_team_budgets,
        }
    }

    /// Returns `true` when the human `player_name` matches any AI driver on `self.ai_roster` or
    /// any non-player entry currently in `self.standings` (`A4-O5-1`).
    fn player_name_collides_with_ai(&self) -> bool {
        self.ai_roster
            .drivers
            .iter()
            .any(|d| d.name == self.player_name)
            || self
                .standings
                .iter()
                .any(|e| !e.is_player && e.driver_name == self.player_name)
    }

    /// Assigns the player to `team_index` inside `self.ai_roster.teams` (`RBR!0x005cf170`,
    /// `0x005b0f41..0x005b105c`, `0x005d1080`, `A4-O3-4`, `A4-O4-1`, `A4-O5-3`), updating
    /// `team_name`, `team_index`, `mechanic_count`, `mechanic_skill_tier`, and swapping displaced
    /// seat-0 AI teammates so every team keeps strictly 2 drivers (14 total entrants on retail
    /// rosters). Refuses mid-rally or post-finish changes matching retail `0x005cf170` (which is
    /// only invoked during Season / Quick Rally init, never after SS1 starts).
    pub fn set_player_team(&mut self, team_index: usize) -> bool {
        if self.current_stage_idx > 0
            || self.rally_finished
            || self.standings.iter().any(|e| e.total_time_s > 0.0 || e.retired)
        {
            return false;
        }
        let Some(team) = self.ai_roster.teams.get(team_index) else {
            return false;
        };
        let team_name = team.name.clone();
        self.mechanic_skill_tier = usize::from(team.engineering_skill.saturating_sub(1)).min(4);
        self.mechanic_count = usize::from(team.mechanics_count).clamp(1, 6);
        let old_team_idx = self
            .standings
            .iter()
            .find(|e| e.is_player)
            .and_then(|e| e.team_index);
        if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
            player.team_name = team_name;
            player.team_index = Some(team_index);
        }
        if old_team_idx != Some(team_index) {
            let stage_count = self.itinerary.len();
            // Restore previously displaced seat-0 AI driver from `old_team_idx` (if present in roster).
            if let Some(old_ti) = old_team_idx {
                let restore_idx = old_ti * 2;
                if let Some(drv) = self.ai_roster.drivers.get(restore_idx)
                    && !self
                        .standings
                        .iter()
                        .any(|e| !e.is_player && e.driver_name == drv.name)
                {
                    let (old_team, old_car) = self.ai_roster.driver_team_and_car(restore_idx);
                    self.standings.push(StandingEntry {
                        driver_name: drv.name.clone(),
                        codriver: drv.codriver.clone(),
                        team_name: old_team.map_or_else(String::new, |t| t.name.clone()),
                        car_name: old_car.map_or_else(String::new, |c| c.name.clone()),
                        nationality: drv.nationality,
                        is_player: false,
                        last_stage_time_s: 0.0,
                        total_time_s: 0.0,
                        championship_points: self
                            .championship_points
                            .get(&drv.name)
                            .copied()
                            .unwrap_or(0),
                        retired: false,
                        stage_times_s: vec![0.0; stage_count],
                        stage_splits_s: vec![[0.0; 3]; stage_count],
                        rally_penalty_s: 0.0,
                        team_index: Some(old_ti),
                    });
                    self.ai_runtime.entry(drv.name.clone()).or_insert_with(|| {
                        AiDriverRuntimeState {
                            temperament: drv.temperament.min(4),
                            ..AiDriverRuntimeState::default()
                        }
                    });
                }
            }
            // Displace seat-0 AI driver of `team_index` (when the team has both seats populated)
            // so the player's new team has strictly 2 drivers.
            let displace_idx = team_index * 2;
            if displace_idx + 1 < self.ai_roster.drivers.len()
                && let Some(drv_name) = self
                    .ai_roster
                    .drivers
                    .get(displace_idx)
                    .map(|d| d.name.clone())
            {
                self.standings
                    .retain(|e| e.is_player || e.driver_name != drv_name);
                self.ai_runtime.remove(&drv_name);
            }
        }
        true
    }

    /// Returns `(start_precip, target_precip)` for the current stage matching retail
    /// `0x005d0640`/`0x005d0660` (`target == start`, `STAGE-B-S4-7`).
    #[must_use]
    pub fn current_stage_precip_ramp(&self) -> Option<(f32, f32)> {
        let cur = self.current_stage()?;
        let start = cur.precip_intensity.clamp(0.0, 100.0);
        Some((start, start))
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
    ///
    /// Keeps human player points isolated from any AI driver sharing `self.player_name` via
    /// [`PLAYER_POINTS_KEY`] / [`Self::player_championship_points`] (`A4-O5-1`).
    pub fn seed_championship_points(&mut self, prior_points: &BTreeMap<String, u32>) {
        let collides = self.player_name_collides_with_ai();
        let player_pts = prior_points
            .get(PLAYER_POINTS_KEY)
            .copied()
            .unwrap_or_else(|| {
                if !collides {
                    prior_points.get(&self.player_name).copied().unwrap_or(0)
                } else {
                    0
                }
            });
        self.player_championship_points = player_pts;
        self.championship_points = prior_points.clone();
        if player_pts > 0 || prior_points.contains_key(PLAYER_POINTS_KEY) {
            self.championship_points
                .insert(PLAYER_POINTS_KEY.to_string(), player_pts);
            if !collides {
                self.championship_points
                    .insert(self.player_name.clone(), player_pts);
            }
        }
        for entry in &mut self.standings {
            if entry.is_player {
                entry.championship_points = player_pts;
            } else {
                entry.championship_points = self
                    .championship_points
                    .get(&entry.driver_name)
                    .copied()
                    .unwrap_or(0);
            }
        }
    }

    /// Builder-style helper attaching an active RSF AI Theme Pack (`ai.ini`/`*_ai.tsv`, theme
    /// metadata, and difficulty level) to this campaign.
    #[must_use]
    pub fn with_ai_theme(
        mut self,
        theme_id: impl Into<String>,
        theme_label: impl Into<String>,
        difficulty_level: u8,
        ai_config: AiSimConfig,
    ) -> Self {
        self.ai_theme_id = theme_id.into();
        self.ai_theme_label = theme_label.into();
        self.ai_difficulty_level = difficulty_level;
        self.ai_config = ai_config;
        self
    }

    /// Rescales any synthesized (non-TSV/non-`ai.ini`) stage PAR times in the itinerary by the
    /// active AI theme's median pace ratio (`0.70..=1.40`, `Audit C L14`).
    #[must_use]
    pub fn with_synthesized_par_pace_ratio(mut self, theme_pace_ratio: f32) -> Self {
        if theme_pace_ratio.is_finite() && theme_pace_ratio > 0.0 {
            let ratio = theme_pace_ratio.clamp(0.70, 1.40);
            for st in &mut self.itinerary {
                if st.par_synthesized {
                    st.par_time_s = (st.par_time_s * ratio).clamp(45.0, 2400.0);
                    st.sector_par_s = [st.par_time_s / 3.0; 3];
                }
            }
        }
        self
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

    /// Simulates all active AI competitors for `stage` at `stage_idx` using retail RBR's 3-section
    /// `ai.ini` model (`RBR!0x005c94e0`, `0x005c90f0`, `0x005c9240`, `0x005d1080`):
    /// - 3 per-section PAR durations scaled by `(season_tier, wet)` (`RBR!0x005d7480`)
    /// - 2 skill checks per section (`0=Curves, 1=Rough, 2=Obstacles, 3=Straights`) combining driver
    ///   ratings, car ratings (`[0,1,3,4,5,6,7]` slot map), and `skill_check_modifiers[mat_skill-1]`
    /// - Additive direct-second PAR deltas `uniform(par_time_low[i], par_time_high[i])` so RSF
    ///   `*_aitimes.tsv` slider benchmarks stay calibrated within retail spreads
    /// - Temperament `accident_chance` / `inspired_chance`, team `tech_specialities` damage ignore,
    ///   progressive false-start penalties (`[10, 60, 180]`, 4th excludes), and `CAICarDmgPenaltyTable`.
    fn simulate_ai_for_stage(&mut self, stage: &RallyStageEntry, stage_idx: usize) {
        let wet = stage.condition != "dry";
        let par_mul = retail_ai_par_multiplier(self.season_tier, stage.stage_id, wet);
        let safe_par_s = if stage.par_time_s.is_finite() && stage.par_time_s > 0.0 {
            stage.par_time_s
        } else {
            240.0
        };
        let sector_pars = if stage
            .sector_par_s
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
        {
            stage.sector_par_s
        } else {
            [safe_par_s / 3.0; 3]
        };
        let track_cfg = self.ai_config.tracks.get(&stage.stage_id).copied();
        let default_mat = {
            let low = stage.surface_hint.to_ascii_lowercase();
            if low.contains("tarmac") || low.contains("asphalt") {
                1u8
            } else if low.contains("snow") || low.contains("ice") {
                2u8
            } else {
                0u8
            }
        };
        const SEC_LABELS: [&str; 3] = ["FIRST", "MIDDLE", "LAST"];

        for entry in &mut self.standings {
            if entry.is_player || entry.retired {
                continue;
            }
            let drv_pos = self
                .ai_roster
                .drivers
                .iter()
                .position(|d| d.name == entry.driver_name);
            let drv = drv_pos.map(|i| &self.ai_roster.drivers[i]);
            let (team, car) = drv_pos
                .map(|i| self.ai_roster.driver_team_and_car(i))
                .unwrap_or((None, None));

            let base_tech = drv.map_or(3, |d| d.technique).clamp(1, 5);
            let speed = drv.map_or(3, |d| d.speed).clamp(1, 5);
            let base_endurance = drv.map_or(3, |d| d.endurance).clamp(1, 5);
            let default_temp_idx = drv.map_or(0, |d| d.temperament.min(4));
            let default_car = rbr_formats::season::AiCarProfile {
                car_id: None,
                name: String::new(),
                control: 4,
                power: 4,
                handling: 4,
                durability: 4,
            };
            let car_ref = car.unwrap_or(&default_car);
            let car_dur = car_ref.durability.clamp(1, 5);
            let base_hash = simple_str_hash(&entry.driver_name)
                .wrapping_add(stage.stage_id.wrapping_mul(2_654_435_761))
                .wrapping_add((stage_idx as u32).wrapping_mul(0x9e37_79b9));

            let mut rng_state = base_hash | 1;
            let mut next_rand_u15 = || -> u32 {
                rng_state = rng_state
                    .wrapping_mul(214_013)
                    .wrapping_add(2_531_011);
                (rng_state >> 16) & 0x7fff
            };

            let mut rt = self
                .ai_runtime
                .get(&entry.driver_name)
                .cloned()
                .unwrap_or_else(|| AiDriverRuntimeState {
                    temperament: default_temp_idx,
                    ..AiDriverRuntimeState::default()
                });
            // Retail `0x005cd230` stage-start tick (zeroes `last_stage_par_delta`, clears `dur <= 2`).
            rt.stage_start_tick();
            let temp = self.ai_config.temperaments[usize::from(rt.temperament.min(4))];
            let phys_cond = drv.map_or(5, |d| d.physical_condition);

            let mut ai_time = 0.0f32;
            let mut sec_splits = [0.0f32; 3];
            let mut total_par_s = 0.0f32;
            let mut retired_now = phys_cond <= 2 || rt.part_damage.iter().any(|&p| p >= 4);

            // 1. Progressive false-start check (`RBR!0x005c950a..0x005c9615`):
            //    gated on `[ai+0xbc] > 2 && !has_part_dmg_ge_4(0x5ccda0)` and prior_fs <= 4;
            //    rolls `(rand() % 1000) * 0.1 < [15.0, 1.0, 0.25, 0.1, 0.01][prior_fs]`.
            const RETAIL_FS_PROBS_PCT: [f32; 5] = [15.0, 1.0, 0.25, 0.1, 0.01];
            let prior_fs = self
                .ai_false_starts
                .get(&entry.driver_name)
                .copied()
                .unwrap_or(0);
            if !retired_now && usize::from(prior_fs) < RETAIL_FS_PROBS_PCT.len() {
                let fs_roll_pct = ((next_rand_u15() % 1000) as f32) * 0.1;
                if fs_roll_pct < RETAIL_FS_PROBS_PCT[usize::from(prior_fs)] {
                    let fs_count = self
                        .ai_false_starts
                        .entry(entry.driver_name.clone())
                        .or_insert(0);
                    let prev = *fs_count;
                    *fs_count = prev.saturating_add(1);
                    if prev >= 3 {
                        retired_now = true;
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
                            headline: format!(
                                "{} JUMP START PENALTY (+{pen:.0}S)",
                                entry.driver_name
                            ),
                        });
                    }
                }
            }

            // 2. Three retail stage sections (`sec = 0..3`, `RBR!0x005c9693..0x005c9e70`).
            if !retired_now {
                for sec in 0..3 {
                    // Retail `0x005cd1e0`: per-section injury tick (`dur == 1 -> 0`, `dur == 0 -> inj = 0`).
                    rt.section_start_tick();
                    let base_sec_par = sector_pars[sec] * par_mul;
                    total_par_s += base_sec_par;
                    let mut sec_time = base_sec_par;
                    let sec_cfg = track_cfg.map(|t| t.sections[sec]);
                    let mat = sec_cfg.map_or(default_mat, |s| s.material);
                    let checks = sec_cfg.map_or([(0u8, 3u8), (1u8, 3u8)], |s| s.checks);
                    let acc_table_idx = sec_cfg.map_or(0usize, |s| usize::from(s.acc_table));
                    let mat_skill = drv
                        .map_or(3, |d| {
                            if wet {
                                d.wet_skill
                            } else {
                                match mat {
                                    1 => d.tarmac_skill,
                                    2 => d.snow_skill,
                                    _ => d.gravel_skill,
                                }
                            }
                        })
                        .clamp(1, 5);
                    let mat_mod = i32::from(
                        self.ai_config.skill_check_modifiers[usize::from(mat_skill - 1)],
                    );
                    let mut sec_accidents = 0u32;
                    let mut avg_skill_acc = 0i32;
                    let mut avg_val_acc = 0i32;

                    for &(check_type, check_val) in &checks {
                        // Retail `0x005c971a..0x005c97fa`: re-query damaged car & injured driver
                        // ratings on every check (`0x005cce30/60/90` + `0x005cd370`).
                        let eff_tech = rt.effective_technique(base_tech);
                        let eff_ctrl = car_ref.effective_control(&rt.part_damage);
                        let eff_pwr = car_ref.effective_power(&rt.part_damage);
                        let eff_hand = car_ref.effective_handling(&rt.part_damage);
                        let (skill_sum, par_idx) = match check_type {
                            0 => (
                                mat_mod + i32::from(eff_tech) + i32::from(eff_hand) + i32::from(eff_ctrl),
                                (((f32::from(eff_tech) + f32::from(eff_hand) + f32::from(eff_ctrl))
                                    * (1.0 / 3.0)
                                    + 0.5)
                                    .trunc()) as usize,
                            ),
                            1 => (
                                mat_mod + i32::from(eff_tech) + i32::from(eff_hand),
                                (((f32::from(eff_tech) + f32::from(eff_hand)) * 0.5 + 0.5).trunc())
                                    as usize,
                            ),
                            2 => (
                                mat_mod + i32::from(eff_tech) + i32::from(eff_ctrl),
                                (((f32::from(eff_tech) + f32::from(eff_ctrl)) * 0.5 + 0.5).trunc())
                                    as usize,
                            ),
                            _ => (
                                mat_mod + i32::from(speed) + i32::from(eff_tech) + i32::from(eff_pwr),
                                (((f32::from(speed) + f32::from(eff_pwr)) * 0.5 + 0.5).trunc())
                                    as usize,
                            ),
                        };
                        let par_i = par_idx.clamp(1, 5) - 1;
                        let u_par = (next_rand_u15() % 1000) as f32 / 1000.0;
                        let lo = self.ai_config.par_time_low[par_i];
                        let hi = self.ai_config.par_time_high[par_i];
                        sec_time += lo + u_par * (hi - lo);

                        // Retail `0x005c985c..0x005c98fc`: add `codriver_injury_shift` (`0x005cd340`)
                        // + `wet` to `check_val` (clamped `<= 5`), check `mistake_table`.
                        let eff_check_val = check_val
                            .saturating_add(rt.codriver_check_val_shift())
                            .saturating_add(u8::from(wet))
                            .clamp(1, 5);
                        avg_skill_acc += skill_sum;
                        avg_val_acc += i32::from(eff_check_val);

                        // Retail `0x005c98ae`: `[eax + 4*(5*skill_sum + eff_check_val) - 0x18]`
                        // = `4*(5*(skill_sum - 1) + (eff_check_val - 1))` — both axes are 1-based.
                        let row_i = usize::from(eff_check_val - 1);
                        let col_i = (skill_sum - 1).clamp(0, 17) as usize;
                        let base_pct = f32::from(self.ai_config.mistake_table[row_i][col_i]);
                        let mistake_thresh = (base_pct * temp.accident_chance).max(0.0).trunc() as u32;
                        if (next_rand_u15() % 100) <= mistake_thresh {
                            sec_accidents += 1;
                            // Retail Section 8 (`0x005cba10`) -> Section 9 (`0x005cbb10`) routing!
                            let acc_entry = self
                                .ai_config
                                .accident_tables
                                .get(acc_table_idx)
                                .or_else(|| self.ai_config.accident_tables.first())
                                .and_then(|tbl| {
                                    tbl.roll(next_rand_u15(), skill_sum, i32::from(eff_check_val))
                                })
                                .copied();
                            let mistake_roll = if let Some(acc) = acc_entry {
                                let span = acc.mistake_high.saturating_sub(acc.mistake_low).max(1);
                                (next_rand_u15() % span) + acc.mistake_low
                            } else {
                                (next_rand_u15() % 25) + 1
                            };
                            if let Some(mt) = self.ai_config.lookup_mistake_type(mistake_roll).copied() {
                                let part_order = acc_entry
                                    .map_or([0, 1, 2, 3, 4, 5, 6, 7], |a| a.damage_part_order);
                                let only_light = acc_entry.is_some_and(|a| a.only_light_damage);
                                let mut dmg_idx = 0usize;
                                let mut injured_retire = false;

                                if !only_light {
                                    // Heavy damage (tier 3) + Driver/CoDriver injury (`0x5c9949..0x5c9a70`).
                                    if mt.heavy_dmg_prob > 0
                                        && (next_rand_u15() % 100) < u32::from(mt.heavy_dmg_prob)
                                    {
                                        let part_id = part_order[dmg_idx];
                                        let ignored = team
                                            .is_some_and(|t| t.tech_specialities.contains(&part_id))
                                            && (next_rand_u15() % 100)
                                                < u32::from(self.ai_config.tech_speciality_ignore_pct);
                                        if !ignored {
                                            retired_now |= rt.apply_part_damage(
                                                &self.ai_config,
                                                usize::from(part_id),
                                                3,
                                                car_dur,
                                                next_rand_u15(),
                                            );
                                            dmg_idx = (dmg_idx + 1).min(7);
                                        }
                                    }
                                    if mt.heavy_dmg_prob > 0
                                        && (next_rand_u15() % 100) < u32::from(mt.heavy_dmg_prob)
                                    {
                                        let r1 = next_rand_u15();
                                        let r2 = next_rand_u15();
                                        injured_retire |= rt.roll_driver_injury(
                                            &self.ai_config,
                                            base_endurance,
                                            mt.injury_delta,
                                            r1,
                                            r2,
                                        );
                                    }
                                    if mt.heavy_dmg_prob > 0
                                        && (next_rand_u15() % 100) < u32::from(mt.heavy_dmg_prob)
                                    {
                                        let r1 = next_rand_u15();
                                        let r2 = next_rand_u15();
                                        injured_retire |= rt.roll_codriver_injury(
                                            &self.ai_config,
                                            base_endurance,
                                            mt.injury_delta,
                                            r1,
                                            r2,
                                        );
                                    }
                                    if injured_retire {
                                        retired_now = true;
                                    }
                                    // Medium damage (tier 2) (`0x5c9ab0`).
                                    if mt.med_dmg_prob > 0
                                        && (next_rand_u15() % 100) < u32::from(mt.med_dmg_prob)
                                    {
                                        let part_id = part_order[dmg_idx];
                                        let ignored = team
                                            .is_some_and(|t| t.tech_specialities.contains(&part_id))
                                            && (next_rand_u15() % 100)
                                                < u32::from(self.ai_config.tech_speciality_ignore_pct);
                                        if !ignored {
                                            retired_now |= rt.apply_part_damage(
                                                &self.ai_config,
                                                usize::from(part_id),
                                                2,
                                                car_dur,
                                                next_rand_u15(),
                                            );
                                            dmg_idx = (dmg_idx + 1).min(7);
                                        }
                                    }
                                }
                                // Light damage (tier 1, always reached `0x5c9b50`).
                                if mt.light_dmg_prob > 0
                                    && (next_rand_u15() % 100) < u32::from(mt.light_dmg_prob)
                                {
                                    let part_id = part_order[dmg_idx];
                                    let ignored = team
                                        .is_some_and(|t| t.tech_specialities.contains(&part_id))
                                        && (next_rand_u15() % 100)
                                            < u32::from(self.ai_config.tech_speciality_ignore_pct);
                                    if !ignored {
                                        retired_now |= rt.apply_part_damage(
                                            &self.ai_config,
                                            usize::from(part_id),
                                            1,
                                            car_dur,
                                            next_rand_u15(),
                                        );
                                    }
                                }

                                // Penalty sampling (`0x5c9bd3..0x5c9c75`).
                                if mt.min_penalty_s < 0.0 || retired_now {
                                    retired_now = true;
                                    let (kind, verb) = if injured_retire {
                                        (AiBulletinKind::DamageRetire, "RETIRED (INJURY)")
                                    } else if mt.min_penalty_s < 0.0 {
                                        (AiBulletinKind::DamageRetire, "RETIRED (CRASH DAMAGE)")
                                    } else {
                                        (AiBulletinKind::MechanicalFailure, "RETIRED (MECHANICAL)")
                                    };
                                    self.last_stage_bulletins.push(AiStageBulletin {
                                        driver_name: entry.driver_name.clone(),
                                        stage_name: stage.stage_name.clone(),
                                        section: SEC_LABELS[sec],
                                        kind,
                                        time_loss_s: 0.0,
                                        retired: true,
                                        headline: format!(
                                            "{} {verb} IN {} SECTOR",
                                            entry.driver_name, SEC_LABELS[sec]
                                        ),
                                    });
                                    break;
                                }
                                let u_pen = (next_rand_u15() % 100) as f32 / 100.0;
                                let pen = mt.min_penalty_s
                                    + u_pen * (mt.max_penalty_s - mt.min_penalty_s).max(0.0);
                                sec_time += pen;
                                let (kind, headline) = if pen >= 12.0 {
                                    (
                                        AiBulletinKind::Accident,
                                        format!(
                                            "{} OFF-ROAD ACCIDENT (+{pen:.0}S) IN {} SECTOR",
                                            entry.driver_name, SEC_LABELS[sec]
                                        ),
                                    )
                                } else {
                                    (
                                        AiBulletinKind::Shaken,
                                        format!(
                                            "{} SHAKEN BY NEAR MISS (+{pen:.0}S)",
                                            entry.driver_name
                                        ),
                                    )
                                };
                                self.last_stage_bulletins.push(AiStageBulletin {
                                    driver_name: entry.driver_name.clone(),
                                    stage_name: stage.stage_name.clone(),
                                    section: SEC_LABELS[sec],
                                    kind,
                                    time_loss_s: pen,
                                    retired: false,
                                    headline,
                                });
                            }
                        }
                    }

                    if retired_now {
                        break;
                    }

                    // Retail inspired driving bonus (`0x005c9c89..0x005c9d73`): 0 accidents in section.
                    if sec_accidents == 0 && temp.inspired_chance > 0.0 {
                        let raw_margin = (avg_skill_acc / 2) - (avg_val_acc / 2);
                        let margin = if (1..=99).contains(&raw_margin) {
                            raw_margin
                        } else {
                            1
                        };
                        let insp_thresh = (margin as f32 * temp.inspired_chance).max(0.0).trunc() as u32;
                        if (next_rand_u15() % 100) <= insp_thresh {
                            let pct_100 = ((next_rand_u15() as f32 / 32_767.0)
                                * (avg_skill_acc.max(0) as f32 * 0.05))
                                .clamp(0.1, 1.0);
                            sec_time -= base_sec_par * (pct_100 * 0.01);
                        }
                    }

                    // Retail `CAICarDmgPenaltyTable` (`0x005c9d73..0x005c9dd4`):
                    // excess over effective technique (`0x005cd370`).
                    let eff_tech_end = rt.effective_technique(base_tech);
                    let dmg_sum: u32 = rt.part_damage.iter().map(|&p| u32::from(p)).sum();
                    let dmg_excess = dmg_sum.saturating_sub(u32::from(eff_tech_end));
                    if dmg_excess > 0 {
                        sec_time += self.ai_config.damage_penalty_s(dmg_excess);
                    }

                    let clamped_sec = sec_time.max(5.0);
                    sec_splits[sec] = clamped_sec;
                    ai_time += clamped_sec;
                }
            }

            if !retired_now {
                rt.last_stage_par_delta = ai_time - total_par_s;
            }
            self.ai_runtime.insert(entry.driver_name.clone(), rt);
            if retired_now {
                entry.retired = true;
                entry.last_stage_time_s = 0.0;
                if stage_idx < entry.stage_times_s.len() {
                    for s in stage_idx..entry.stage_times_s.len() {
                        if entry.stage_times_s[s] < 0.1 {
                            entry.stage_times_s[s] = -1.0;
                        }
                    }
                }
            } else {
                entry.last_stage_time_s = ai_time;
                entry.total_time_s += ai_time;
                if stage_idx < entry.stage_times_s.len() {
                    entry.stage_times_s[stage_idx] = ai_time;
                    entry.stage_splits_s[stage_idx] = sec_splits;
                }
            }
        }
    }

    /// Retail AI Service Park (`rbr_sse_non4gb:0x005c9f80` + `0x005c9ec0` + `0x005cd4b0` +
    /// `0x005d6a00` + `0x005cf330`):
    /// - Evaluates manager style (`0..=5`) mood rolls (`0x005cd4b0`), `forbid_overtime`, and
    ///   `budget_cap` (Economic style `3` caps at `budget * (is_long ? 40 : 30) / 100`).
    /// - Executes the 3-pass repair loop (Pass 1 Terminal `>= 4`, Pass 2 Tyres `0`, Pass 3 min
    ///   `dmg + eff_tech/speed` with `+20` light-damage penalty), clearing both `part_damage` and
    ///   `part_hit_count` (`0x005ccdc0`).
    /// - Charges team spend (`0x005d6a00`) and applies vanilla `ceil` overtime penalty (`0x005cf330`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005c9f80, rbr_sse_non4gb:0x005c9ec0, rbr_sse_non4gb:0x005cd4b0,
    /// rbr_sse_non4gb:0x005ccdc0, rbr_sse_non4gb:0x005d6a00, rbr_sse_non4gb:0x005cf330
    fn apply_ai_service_park(&mut self, service_minutes: u32) {
        let is_long = service_minutes >= SERVICE_OVERNIGHT_MINUTES;
        let time_budget = if is_long { 40u32 } else { 20u32 };
        let allowed_s = (time_budget * 60) as f32;

        for entry in &mut self.standings {
            if entry.is_player || entry.retired {
                continue;
            }
            let drv_pos = self
                .ai_roster
                .drivers
                .iter()
                .position(|d| d.name == entry.driver_name);
            let drv = drv_pos.map(|i| &self.ai_roster.drivers[i]);
            let team_idx = drv_pos.map(|i| i / 2);
            let team = drv_pos.and_then(|i| self.ai_roster.driver_team_and_car(i).0);
            let eng_skill = team.map_or(3, |t| t.engineering_skill.clamp(1, 5));
            let mech_cnt = team.map_or(5, |t| t.mechanics_count.clamp(1, 6));
            let (manager_style, team_budget) = team_idx
                .and_then(|ti| self.ai_team_budgets.get(ti))
                .map_or((team.map_or(1, |t| t.manager_style), 300), |b| {
                    (b.manager_style, b.budget)
                });
            let base_tech = drv.map_or(3, |d| d.technique.clamp(1, 5));
            let speed = drv.map_or(3, |d| d.speed.clamp(1, 5));

            let Some(rt) = self.ai_runtime.get_mut(&entry.driver_name) else {
                continue;
            };
            let total_dmg_score: u32 = rt.part_damage.iter().map(|&d| u32::from(d) * 10).sum();
            let mut rng = simple_str_hash(&entry.driver_name)
                .wrapping_add(service_minutes.wrapping_mul(0x9e37_79b9))
                .wrapping_add(total_dmg_score)
                | 1;
            let mut next_u15 = || -> u32 {
                rng = rng.wrapping_mul(214_013).wrapping_add(2_531_011);
                (rng >> 16) & 0x7fff
            };

            let delta = rt.last_stage_par_delta;
            let mut forbid_overtime = false;
            let mut budget_cap = 1_000_000i32;
            // Retail `0x005ca001..0x005ca3c5` (`delta = ai_time - par_time`, so `delta < 0` is fast).
            match manager_style {
                0 => {
                    // Style 0 — Impulsive (`0x5ca001..0x5ca0eb`):
                    let mut coin = 0u32;
                    let slow_thresh = 0.5 + (next_u15() % 150) as f32 * 0.01;
                    if delta >= slow_thresh {
                        rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                    } else {
                        let fast_thresh = -(5.0 + (next_u15() % 1500) as f32 * 0.01);
                        if delta <= fast_thresh {
                            coin = next_u15() % 100;
                            let target = if coin < 50 { 0 } else { 3 };
                            rt.roll_manager_mood(&self.ai_config, target, next_u15());
                        }
                    }
                    if total_dmg_score >= 100 {
                        rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                    } else if total_dmg_score == 0 {
                        let target = if coin < 50 { 0 } else { 3 };
                        rt.roll_manager_mood(&self.ai_config, target, next_u15());
                    }
                }
                1 => {
                    // Style 1 — Tactical (`0x5ca0ec..0x5ca18c`): forbids overtime when beating par
                    // (`delta <= -(5.0 + rand%500 * 0.01)`) to protect a lead without overtime penalty.
                    let slow_thresh = 2.0 + (next_u15() % 100) as f32 * 0.01;
                    let fast = if delta >= slow_thresh {
                        false
                    } else {
                        let fast_thresh = -(5.0 + (next_u15() % 500) as f32 * 0.01);
                        if delta <= fast_thresh {
                            forbid_overtime = true;
                            true
                        } else {
                            false
                        }
                    };
                    let target = if total_dmg_score >= 100 || fast { 1 } else { 0 };
                    rt.roll_manager_mood(&self.ai_config, target, next_u15());
                }
                2 => {
                    // Style 2 — Erratic (`0x5ca191..0x5ca1fb`): always forbids overtime;
                    // 50% chance to roll random mood `0..5`.
                    let thresh = 1.0 + (next_u15() % 900) as f32 * 0.01;
                    if delta < thresh {
                        let _ = next_u15();
                    }
                    forbid_overtime = true;
                    if (next_u15() % 100) < 50 {
                        let target = (next_u15() % 5) as u8;
                        rt.roll_manager_mood(&self.ai_config, target, next_u15());
                    }
                }
                3 => {
                    // Style 3 — Economic (`0x5ca1fc..0x5ca2b6`): caps spend to `30%` (short) /
                    // `40%` (long) of team budget; rolls mood `1` if heavy damage or fast.
                    let slow_thresh = 2.0 + (next_u15() % 300) as f32 * 0.01;
                    let fast = if delta >= slow_thresh {
                        false
                    } else {
                        let fast_thresh = -(5.0 + (next_u15() % 500) as f32 * 0.01);
                        delta <= fast_thresh
                    };
                    budget_cap = (team_budget * if is_long { 40 } else { 30 }) / 100;
                    if total_dmg_score >= 100 || fast {
                        rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                    }
                }
                4 => {
                    // Style 4 — Perfectionist (`0x5ca2bb..0x5ca3c5`):
                    let slow_thresh = 2.0 + (next_u15() % 300) as f32 * 0.01;
                    if delta >= slow_thresh {
                        rt.roll_manager_mood(&self.ai_config, 0, next_u15());
                    } else {
                        let fast_thresh = -(5.0 + (next_u15() % 500) as f32 * 0.01);
                        if delta <= fast_thresh {
                            rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                        }
                    }
                    if total_dmg_score >= 30 {
                        rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                    } else if total_dmg_score == 0 {
                        rt.roll_manager_mood(&self.ai_config, 0, next_u15());
                    }
                }
                5 => {
                    // Style 5 — Inexperienced (`0x5ca32b..0x5ca3c5`):
                    let slow_thresh = 1.0 + (next_u15() % 200) as f32 * 0.01;
                    if delta >= slow_thresh {
                        rt.roll_manager_mood(&self.ai_config, 0, next_u15());
                    } else {
                        let fast_thresh = -(1.0 + (next_u15() % 400) as f32 * 0.01);
                        if delta <= fast_thresh {
                            rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                        }
                    }
                    if total_dmg_score >= 30 {
                        rt.roll_manager_mood(&self.ai_config, 1, next_u15());
                    } else if total_dmg_score == 0 {
                        rt.roll_manager_mood(&self.ai_config, 0, next_u15());
                    }
                }
                _ => {}
            }

            if total_dmg_score == 0 {
                continue;
            }

            let mut used_min = 0u32;
            let mut spent = 0i32;
            // Attempts to repair `part_id` and returns `true` when retail's early-exit stop
            // condition `(used_min >= time_budget && forbid_overtime) || spent >= budget_cap`
            // (`0x005ca452..0x005ca46c`) is reached.
            let mut try_repair_and_check_stop =
                |part_id: usize, rt: &mut AiDriverRuntimeState| -> bool {
                    let (cost, t_min) = compute_ai_part_repair_cost_and_time(
                        &self.ai_config,
                        part_id,
                        eng_skill,
                        mech_cnt,
                    );
                    if (used_min + t_min <= time_budget || !forbid_overtime)
                        && spent.saturating_add(cost) <= budget_cap
                    {
                        used_min = used_min.saturating_add(t_min);
                        spent = spent.saturating_add(cost);
                        rt.clear_part(part_id);
                    }
                    (used_min >= time_budget && forbid_overtime) || spent >= budget_cap
                };

            let mut exited_early = false;
            // Pass 1 (`0x5ca3e3`): Terminal parts (`>= 4`).
            for part_id in 0..8 {
                if rt.part_damage[part_id] >= 4 && try_repair_and_check_stop(part_id, rt) {
                    exited_early = true;
                    break;
                }
            }
            // Pass 2 (`0x5ca480`): Tyres (`part_id == 0`) if damaged.
            if !exited_early && rt.part_damage[0] != 0 && try_repair_and_check_stop(0, rt) {
                exited_early = true;
            }
            // Pass 3 (`0x5ca511..0x5ca6e0`, `STAGE-B-S4-6`): retail `dmg + stat` (+20 penalty for
            // `dmg == 1`), picking lowest score (so `dmg == 2` ranks ahead of `dmg == 3`).
            if !exited_early {
                let eff_tech = rt.effective_technique(base_tech);
                let mut tried = [false; 8];
                loop {
                    let mut best: Option<(usize, u32)> = None;
                    for (part_id, &was_tried) in tried.iter().enumerate() {
                        let dmg = rt.part_damage[part_id];
                        if dmg == 0 || was_tried {
                            continue;
                        }
                        let stat = if matches!(part_id, 3..=5) { speed } else { eff_tech };
                        // Exact `RBR!0x005ca620..0x005ca650` (`A4-O1-2`): compare unpenalized
                        // `dmg + stat` against `best`, then apply the `+20` threshold bump for
                        // `dmg == 1` only AFTER selecting a new leader.
                        let score = u32::from(dmg) + u32::from(stat);
                        if best.is_none_or(|(_, bs)| score < bs) {
                            let stored = if dmg == 1 { score + 20 } else { score };
                            best = Some((part_id, stored));
                        }
                    }
                    let Some((pid, _)) = best else {
                        break;
                    };
                    tried[pid] = true;
                    if try_repair_and_check_stop(pid, rt) {
                        break;
                    }
                }
            }

            if spent > 0
                && let Some(ti) = team_idx
                && let Some(tb) = self.ai_team_budgets.get_mut(ti)
            {
                tb.spend(spent);
            }
            let overtime_s = (used_min * 60) as f32 - allowed_s;
            if overtime_s > 0.0 {
                let pen = ServiceOvertimeRule::VanillaCeil.compute_penalty_s(overtime_s);
                entry.rally_penalty_s += pen;
                entry.total_time_s += pen;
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

        let stage_idx = self.current_stage_idx;
        if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
            let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                player.total_time_s
            } else {
                0.0
            };
            player.last_stage_time_s = player_total_stage;
            player.total_time_s = base + player_total_stage;
            if stage_idx < player.stage_times_s.len() {
                player.stage_times_s[stage_idx] = player_total_stage;
            }
        }
        self.simulate_ai_for_stage(&stage, stage_idx);

        // Retail Mode 3 (`0x00480bb9 -> 0x005d0960`): finishing a non-final stage with an undrivable
        // car records stage K's time, then retires the player starting at stage K+1!
        // In Mode 5 (`superally_enabled`), an undrivable car resets damage (`0x00566030`) & continues.
        let non_final_stage = stage_idx + 1 < self.itinerary.len();
        if !self.persistent_damage.is_car_drivable() && non_final_stage {
            if self.superally_enabled {
                self.persistent_damage = VehicleDamageState::default();
            } else {
                if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
                    player.retired = true;
                    for s in (stage_idx + 1)..player.stage_times_s.len() {
                        player.stage_times_s[s] = -1.0;
                    }
                }
                if let Some(service_mins) = stage.service_after_minutes {
                    self.apply_ai_service_park(service_mins);
                }
                let rem: Vec<usize> = ((stage_idx + 1)..self.itinerary.len()).collect();
                for idx in rem {
                    if let Some(st) = self.itinerary.get(idx).cloned() {
                        self.simulate_ai_for_stage(&st, idx);
                        if let Some(service_mins) = st.service_after_minutes {
                            self.apply_ai_service_park(service_mins);
                        }
                    }
                }
                self.sort_standings_retail();
                self.active_service_park = None;
                self.current_stage_idx = self.itinerary.len().saturating_sub(1);
                self.finalize_rally_points();
                return;
            }
        }

        self.sort_standings_retail();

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
        self.record_player_retirement_with_wear_and_splits(
            damage_after_stage,
            wear_after_stage,
            repair_tree,
            None,
            None,
        )
    }

    /// Retail Mode 3 vs Mode 5 retirement handler with optional recorded checkpoint splits
    /// (`rbr_sse_non4gb:0x00480bdf -> 0x005d09b0 -> 0x005ce300` for Season permanent DNF;
    /// `0x00480d67..0x00480e11 -> 0x005d2d60 + 0x00566030` for HotSeat Multi-Stage `1800.0 s` +
    /// `600/1200 s` fallback splits + car damage reset).
    ///
    /// Provenance: rbr_sse_non4gb:0x00480810, rbr_sse_non4gb:0x005d09b0, rbr_sse_non4gb:0x005ce300,
    /// rbr_sse_non4gb:0x005d2d60, rbr_sse_non4gb:0x005d15b0
    pub fn record_player_retirement_with_wear_and_splits(
        &mut self,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: StageWearState,
        repair_tree: Option<&RepairPartTree>,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
    ) -> String {
        if self.rally_finished || self.active_service_park.is_some() {
            return if self.rally_finished {
                "RALLY ALREADY FINISHED".to_string()
            } else {
                "SERVICE PARK ACTIVE".to_string()
            };
        }
        let clean_wear = wear_after_stage.sanitized();
        self.persistent_damage = damage_after_stage;
        self.persistent_tyre_sector_wear = clean_wear.tyre_sector_wear;
        self.persistent_brake_wear = clean_wear.brake_wear;
        self.last_stage_bulletins.clear();

        if self.superally_enabled {
            let stage_idx = self.current_stage_idx;
            let Some(stage) = self.itinerary.get(stage_idx).cloned() else {
                self.rally_finished = true;
                return "RALLY COMPLETE".to_string();
            };
            self.simulate_ai_for_stage(&stage, stage_idx);
            let s0 = split1_s
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(HOTSEAT_FALLBACK_SPLIT1_S);
            let s1 = split2_s
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(HOTSEAT_FALLBACK_SPLIT2_S);
            if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
                player.last_stage_time_s = HOTSEAT_RETIRED_STAGE_TIME_S;
                let base = if player.total_time_s.is_finite() && player.total_time_s >= 0.0 {
                    player.total_time_s
                } else {
                    0.0
                };
                let next = base + HOTSEAT_RETIRED_STAGE_TIME_S;
                player.total_time_s = if next.is_finite() { next } else { f32::MAX };
                if stage_idx < player.stage_times_s.len() {
                    player.stage_times_s[stage_idx] = HOTSEAT_RETIRED_STAGE_TIME_S;
                    player.stage_splits_s[stage_idx][0] = s0;
                    player.stage_splits_s[stage_idx][1] = s1;
                }
            }
            // Retail Mode 5 (`0x00480e04 -> 0x00566030`): resets car damage so player can continue!
            self.persistent_damage = VehicleDamageState::default();
            self.sort_standings_retail();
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
            return "HOTSEAT / SUPERALLY RETIREMENT (30:00.00 / 1800S) — PRESS [ENTER] FOR RALLY MENU"
                .to_string();
        }

        let start_stage = self.current_stage_idx;
        if let Some(player) = self.standings.iter_mut().find(|e| e.is_player) {
            player.retired = true;
            player.last_stage_time_s = 0.0;
            for s in start_stage..player.stage_times_s.len() {
                if player.stage_times_s[s] < 0.1 {
                    player.stage_times_s[s] = -1.0;
                }
            }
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
        self.sort_standings_retail();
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
            player.rally_penalty_s += penalty_s;
            player.total_time_s = if next.is_finite() { next } else { f32::MAX };
        }
        self.sort_standings_retail();
        self.advance_stage();
        penalty_s
    }

    /// Stable retail 14-driver standings sort (`rbr_sse_non4gb:0x005d2a20`):
    /// uses `STANDINGS_DNF_SENTINEL_S` (`2^32`) for retired or `<= 0.0` times, preserving roster order on ties.
    fn sort_standings_retail(&mut self) {
        self.standings.sort_by(|a, b| {
            let ka = if a.retired || !a.total_time_s.is_finite() || a.total_time_s <= 0.0 {
                STANDINGS_DNF_SENTINEL_S
            } else {
                a.total_time_s
            };
            let kb = if b.retired || !b.total_time_s.is_finite() || b.total_time_s <= 0.0 {
                STANDINGS_DNF_SENTINEL_S
            } else {
                b.total_time_s
            };
            ka.total_cmp(&kb)
        });
        self.sort_bulletins_by_standings_proximity();
    }

    /// Retail `CAINewsBulletin::SortByStandingsProximity` (`RBR!0x005446c0`, cap `32` per
    /// `0x00543dc0`): reorders `last_stage_bulletins` by the exact 8-state standings-proximity
    /// state machine relative to the player's 1-based overall rank `p` (`[1st, p-1, p-2, p-3,
    /// p+1, p+2, 2nd, remaining unvisited 2..=N ascending]`), including retail `0x005448a8..0x005449df`
    /// where state 3 emits `p - 3 = 1` without a visited check at `p == 4` (duplicating 1st-place
    /// bulletins, `STAGE-B-S4-8`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005446c0
    pub fn sort_bulletins_by_standings_proximity(&mut self) {
        if self.last_stage_bulletins.is_empty() || self.standings.is_empty() {
            return;
        }
        let n = self.standings.len();
        let p = self
            .standings
            .iter()
            .position(|e| e.is_player)
            .map_or(1, |i| i + 1);
        let source = std::mem::take(&mut self.last_stage_bulletins);
        let mut visited = vec![false; n + 1];
        let mut ordered = Vec::with_capacity(source.len().min(32));
        let mut emitted_indices = vec![false; source.len()];

        let mut emit_rank = |rank: usize, check_visited: bool| {
            if rank < 1 || rank > n {
                return;
            }
            if check_visited && visited[rank] {
                return;
            }
            let drv_name = &self.standings[rank - 1].driver_name;
            for (idx, b) in source.iter().enumerate() {
                if ordered.len() >= 32 {
                    break;
                }
                if b.driver_name == *drv_name {
                    ordered.push(b.clone());
                    emitted_indices[idx] = true;
                }
            }
            visited[rank] = true;
        };

        // State 0 (`0x544862`): 1st place (unconditional).
        emit_rank(1, false);
        // State 1 (`0x54486e`): `p - 1` when `p > 2`; else jumps to state 4.
        if p > 2 {
            emit_rank(p - 1, false);
            // State 2 (`0x544885`): `p - 2` when `p > 3`; else jumps to state 4.
            if p > 3 {
                emit_rank(p - 2, false);
                // State 3 (`0x5448a8`): `p - 3` unconditionally (when `p == 4`, emits rank `1`
                // a second time without checking `visited[1]`, matching retail `0x5448b2`..`0x5449cf`).
                emit_rank(p - 3, false);
            }
        }
        // State 4 (`0x5448bf`): `p + 1` when `p < n`; else jumps to state 6.
        if p < n {
            emit_rank(p + 1, false);
            // State 5 (`0x5448db`): `p + 2` when `p + 2 <= n`.
            if p + 2 <= n {
                emit_rank(p + 2, false);
            }
        }
        // State 6 (`0x5448ed`): 2nd place if not yet visited.
        if n >= 2 {
            emit_rank(2, true);
        }
        // State 7 (`0x54492e`): remaining unvisited `2..=n` ascending.
        for r in 2..=n {
            emit_rank(r, true);
        }
        // Preserve any bulletins whose driver name was not in `standings`.
        for (idx, b) in source.into_iter().enumerate() {
            if ordered.len() >= 32 {
                break;
            }
            if !emitted_indices[idx] {
                ordered.push(b);
            }
        }
        self.last_stage_bulletins = ordered;
    }

    /// Retail `rbr_sse_non4gb:0x005d0100` (`HasPriorStageDnf`): returns `true` if driver at
    /// `standing_idx` retired (`stage_time < 0.0`) on any stage `< stage_limit`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005d0100
    #[must_use]
    pub fn has_prior_stage_dnf(&self, standing_idx: usize, stage_limit: usize) -> bool {
        let Some(entry) = self.standings.get(standing_idx) else {
            return false;
        };
        if self.superally_enabled && entry.is_player {
            return false;
        }
        let limit = stage_limit.min(entry.stage_times_s.len());
        entry.stage_times_s[..limit].iter().any(|&t| t < 0.0)
    }

    /// Retail `rbr_sse_non4gb:0x005d2a20`: returns indices into `self.standings` sorted stably
    /// ascending by either a single stage (`Some(stage_idx)`) or overall rally time (`None`),
    /// substituting `STANDINGS_DNF_SENTINEL_S` (`4_294_967_296.0`) for retired/unrun drivers.
    ///
    /// Provenance: rbr_sse_non4gb:0x005d2a20
    #[must_use]
    pub fn sorted_standings_for_stage(&self, stage_idx: Option<usize>) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.standings.len()).collect();
        let key = |i: usize| -> f32 {
            let e = &self.standings[i];
            let raw = match stage_idx {
                Some(si) => e.stage_times_s.get(si).copied().unwrap_or(0.0),
                None => {
                    if e.retired && !(self.superally_enabled && e.is_player) {
                        -1.0
                    } else {
                        e.total_time_s
                    }
                }
            };
            if !raw.is_finite() || raw <= 0.0 {
                STANDINGS_DNF_SENTINEL_S
            } else {
                raw
            }
        };
        order.sort_by(|&a, &b| key(a).total_cmp(&key(b)));
        order
    }

    /// Retail `rbr_sse_non4gb:0x005cfd60` + `0x005d2260`: sums championship points per
    /// manufacturer team across all drivers belonging to that team, sorted stably descending.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cfd60, rbr_sse_non4gb:0x005d2260
    #[must_use]
    pub fn manufacturer_points(&self) -> Vec<(String, u32)> {
        let mut totals: Vec<(String, u32)> = self
            .ai_roster
            .teams
            .iter()
            .enumerate()
            .map(|(ti, t)| {
                let pts: u32 = self
                    .standings
                    .iter()
                    .filter(|s| s.team_index == Some(ti))
                    .map(|s| s.championship_points)
                    .sum();
                (t.name.clone(), pts)
            })
            .collect();
        totals.sort_by_key(|a| std::cmp::Reverse(a.1));
        totals
    }

    /// Retail `rbr_sse_non4gb:0x005d3800`: WRC reverse-seeded running order for `stage_idx`.
    /// Stage 0 uses roster order; stages `1..` sort active drivers descending by cumulative time
    /// (slowest active first, rally leader last; retired drivers sink to the end).
    ///
    /// Provenance: rbr_sse_non4gb:0x005d3800
    #[must_use]
    pub fn stage_running_order(&self, stage_idx: usize) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.standings.len()).collect();
        if stage_idx == 0 {
            return order;
        }
        let key = |i: usize| -> f32 {
            let e = &self.standings[i];
            if e.retired && !(self.superally_enabled && e.is_player) {
                -100_000_000.0
            } else if e.total_time_s.is_finite() {
                e.total_time_s
            } else {
                -100_000_000.0
            }
        };
        order.sort_by(|&a, &b| key(b).total_cmp(&key(a)));
        order
    }

    /// Retail `rbr_sse_non4gb:0x005cfe30` -> `0x005ccde0`: zeroes all AI car damage & hit counts
    /// between championship rallies.
    ///
    /// Provenance: rbr_sse_non4gb:0x005cfe30, rbr_sse_non4gb:0x005ccde0
    pub fn reset_ai_cars_for_next_rally(&mut self) {
        for rt in self.ai_runtime.values_mut() {
            rt.clear_all_parts();
        }
    }

    fn finalize_rally_points(&mut self) {
        if self.rally_finished {
            return;
        }
        self.rally_finished = true;
        // Award WRC championship points only to classified (non-retired) finishers (`0x005d2070`).
        // Keep human player points isolated from any namesake AI driver (`A4-O5-1`).
        let collides = self.player_name_collides_with_ai();
        for (rank, entry) in self
            .standings
            .iter_mut()
            .filter(|e| !e.retired)
            .enumerate()
        {
            let pts = CHAMPIONSHIP_POINTS.get(rank).copied().unwrap_or(0);
            entry.championship_points += pts;
            if entry.is_player {
                self.player_championship_points += pts;
                self.championship_points
                    .insert(PLAYER_POINTS_KEY.to_string(), self.player_championship_points);
                if !collides {
                    self.championship_points
                        .insert(entry.driver_name.clone(), self.player_championship_points);
                }
            } else {
                *self
                    .championship_points
                    .entry(entry.driver_name.clone())
                    .or_insert(0) += pts;
            }
        }
        // Post-rally team sponsor & budget evaluation (`0x005d23d0` + `0x005d6df0`).
        let classified_count = self.standings.iter().filter(|e| !e.retired).count();
        let mut team_scores = vec![0i32; self.ai_team_budgets.len()];
        let mut classified_rank = 0usize;
        for entry in &self.standings {
            let score = if entry.retired {
                -40
            } else {
                let r = classified_rank;
                classified_rank += 1;
                let from_end = classified_count.saturating_sub(1 + r);
                match r {
                    0 => 200,
                    1 => 100,
                    2 => 75,
                    3 => 30,
                    _ => match from_end {
                        0 => -50,
                        1 => -20,
                        2 => -10,
                        _ => 0,
                    },
                }
            };
            if let Some(ti) = entry.team_index
                && let Some(slot) = team_scores.get_mut(ti)
            {
                *slot += score;
            }
        }
        for (ti, tb) in self.ai_team_budgets.iter_mut().enumerate() {
            let h = simple_str_hash(&tb.team_name)
                .wrapping_add((self.rally_index as u32).wrapping_mul(0x9e37_79b9));
            tb.update_post_rally_budget(team_scores[ti], (h >> 16) & 0x7fff);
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
        out.push_str(&format!("ai_theme_id = \"{}\"\n", self.ai_theme_id));
        out.push_str(&format!("ai_difficulty = {}\n", self.ai_difficulty_level));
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
        let mut active_ai_names = std::collections::BTreeSet::new();
        for (i, s) in self.standings.iter().enumerate() {
            let total_time_s = if s.total_time_s.is_finite() && s.total_time_s >= 0.0 {
                s.total_time_s
            } else {
                0.0
            };
            let role = if s.is_player {
                "P"
            } else {
                active_ai_names.insert(s.driver_name.as_str());
                "A"
            };
            out.push_str(&format!(
                "pos_{:02} = \"{}|{:.2}|{}|{}\"\n",
                i + 1,
                s.driver_name,
                total_time_s,
                s.championship_points,
                role,
            ));
        }
        // Persist carried-over points for displaced AI drivers not present in `self.standings`
        // (`A4-O5-2`) and explicit player collision isolation metadata (`A4-O5-1`).
        let collides = self.player_name_collides_with_ai();
        out.push_str("\n[CarriedPoints]\n");
        out.push_str(&format!("player = {}\n", self.player_championship_points));
        out.push_str(&format!("player_collides_ai = {}\n", u8::from(collides)));
        let mut extra_idx = 0usize;
        for (name, &pts) in &self.championship_points {
            if name == PLAYER_POINTS_KEY
                || active_ai_names.contains(name.as_str())
                || (!collides && name == &self.player_name)
            {
                continue;
            }
            extra_idx += 1;
            out.push_str(&format!("extra_{extra_idx:02} = \"{name}|{pts}\"\n"));
        }
        fs::write(path, out)
    }

    /// Reads the saved championship rally index and points summary if present.
    ///
    /// Preserves both active standings (`[Standings]`, supporting both 4-field `P`/`A`-tagged and
    /// legacy 3-field rows) and carried-over displaced AI points (`[CarriedPoints]`, `A4-O5-2`)
    /// without merging a human player's score with a namesake AI driver (`A4-O5-1`).
    #[must_use]
    pub fn load_saved_points(path: &Path) -> BTreeMap<String, u32> {
        let Ok(bytes) = fs::read(path) else {
            return BTreeMap::new();
        };
        let doc = IniDoc::parse_bytes(&bytes);
        let mut out = BTreeMap::new();
        let mut ai_names = std::collections::BTreeSet::new();
        let mut player_entry: Option<(String, u32)> = None;
        if let Some(sec) = doc.section("Standings") {
            for rank in 1..=32 {
                let Some(raw) = sec.get_unquoted(&format!("pos_{rank:02}")) else {
                    continue;
                };
                let parts: Vec<&str> = raw.split('|').collect();
                if parts.len() == 4
                    && let Ok(pts) = parts[2].parse::<u32>()
                {
                    if parts[3] == "P" {
                        player_entry = Some((parts[0].to_string(), pts));
                        out.insert(PLAYER_POINTS_KEY.to_string(), pts);
                    } else {
                        ai_names.insert(parts[0].to_string());
                        out.insert(parts[0].to_string(), pts);
                    }
                } else if parts.len() == 3
                    && let Ok(pts) = parts[2].parse::<u32>()
                {
                    out.insert(parts[0].to_string(), pts);
                }
            }
        }
        let mut player_collides_ai = false;
        if let Some(sec) = doc.section("CarriedPoints") {
            if let Some(flag) = sec.get_u32("player_collides_ai") {
                player_collides_ai = flag != 0;
            }
            if let Some(ppts) = sec.get_u32("player") {
                out.entry(PLAYER_POINTS_KEY.to_string()).or_insert(ppts);
            }
            for (k, raw_v) in sec.iter() {
                if !k.starts_with("extra_") {
                    continue;
                }
                let unquoted = raw_v.trim().trim_matches('"');
                if let Some((name, pts_s)) = unquoted.rsplit_once('|')
                    && let Ok(pts) = pts_s.parse::<u32>()
                {
                    ai_names.insert(name.to_string());
                    out.entry(name.to_string()).or_insert(pts);
                }
            }
        }
        if let Some((pname, ppts)) = player_entry
            && !player_collides_ai
            && !ai_names.contains(&pname)
        {
            out.insert(pname, ppts);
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
    /// Retail Mode 4 checkpoint splits `[cp1, cp2]` (`600.0` / `1200.0` fallback on retirement, `0x0048095c`).
    pub splits_s: [f32; 2],
    /// Retail Mode 4 retired-stage penalty recorded alongside `retired = true` (`1800.0 s`, `0x0048095c`).
    pub retired_penalty_s: f32,
    /// Optional catalog car index chosen during Hotseat setup (`RBR!0x0058eed0`, max 2 drivers/car).
    pub car_index: Option<usize>,
}

/// Retail interactive Hotseat 2–4 player setup state (`RBR!0x0058e4d0`, `0x0058e570`,
/// `0x0058e670`, `0x0058eed0`, 13-character max name length `0x0d` from `0x0058e6f0`).
///
/// Provenance: rbr_sse_non4gb:0x0058e4d0, rbr_sse_non4gb:0x0058e570, rbr_sse_non4gb:0x0058e670, rbr_sse_non4gb:0x0058eed0
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HotseatSetupDraft {
    /// Active Hotseat driver count clamped to `2..=4`.
    pub player_count: usize,
    /// Current name-entry slot index (`0..player_count`, `[0x16616b8]`).
    pub active_slot: usize,
    /// Editable driver names (slot `0` = active profile, slots `1..=3` = `"PLAYER 2..4"`, max 13 chars).
    pub player_names: [String; 4],
    /// Selected car index per driver slot (enforcing max 2 drivers per car via `0x0058eed0`).
    pub car_indices: [usize; 4],
}

/// Retail Hotseat driver name maximum character count (`0x0d` in `0x0058e6f0`).
pub const HOTSEAT_NAME_MAX_CHARS: usize = 13;

impl HotseatSetupDraft {
    /// Seeds a fresh Hotseat setup draft (`RBR!0x0058e4d0`): slot `0` uses `player1_name`,
    /// slots `1..=3` default to `"PLAYER 2"`, `"PLAYER 3"`, `"PLAYER 4"`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0058e4d0
    #[must_use]
    pub fn new(player1_name: &str) -> Self {
        let p1 = Self::truncate_name(player1_name);
        let p1 = if p1.is_empty() {
            "PLAYER 1".to_string()
        } else {
            p1
        };
        Self {
            player_count: 2,
            active_slot: 0,
            player_names: [
                p1,
                "PLAYER 2".to_string(),
                "PLAYER 3".to_string(),
                "PLAYER 4".to_string(),
            ],
            car_indices: [0, 0, 1, 1],
        }
    }

    #[must_use]
    pub fn truncate_name(raw: &str) -> String {
        raw.trim().chars().take(HOTSEAT_NAME_MAX_CHARS).collect()
    }

    /// Sets player count clamped to `2..=4`, keeps `active_slot` in range, and re-validates
    /// `car_indices[0..player_count]` so increasing player count never leaves `>= 3` drivers
    /// assigned to the same car (`rbr_sse_non4gb:0x0058eed0`, `R1-A6-8`).
    pub fn set_player_count(&mut self, count: usize) {
        self.player_count = count.clamp(2, 4);
        if self.active_slot >= self.player_count {
            self.active_slot = self.player_count - 1;
        }
        for slot in 1..self.player_count {
            let mut cur = self.car_indices[slot];
            if !self.can_assign_car(slot, cur) {
                for cand in 0..8 {
                    if self.can_assign_car(slot, cand) {
                        cur = cand;
                        break;
                    }
                }
                self.car_indices[slot] = cur;
            }
        }
    }

    /// Updates driver name for `slot` (`0..4`), truncated to 13 characters (`0x0058e6f0`).
    pub fn set_player_name(&mut self, slot: usize, name: &str) {
        if slot < 4 {
            let trimmed = Self::truncate_name(name);
            self.player_names[slot] = if trimmed.is_empty() {
                format!("PLAYER {}", slot + 1)
            } else {
                trimmed
            };
        }
    }

    /// Retail Accept handler (`RBR!0x0058e570`): advances `active_slot`; returns `true` when all
    /// `player_count` players have been confirmed and the Hotseat session is ready to launch.
    ///
    /// Provenance: rbr_sse_non4gb:0x0058e570
    pub fn accept_current_slot(&mut self) -> bool {
        if self.active_slot + 1 >= self.player_count {
            true
        } else {
            self.active_slot += 1;
            false
        }
    }

    /// Retail Back handler (`RBR!0x0058e670`): decrements `active_slot`, returning `true` while
    /// stepping back inside Hotseat setup or `false` when already at slot `0` (exit setup).
    ///
    /// Provenance: rbr_sse_non4gb:0x0058e670
    pub fn back_slot(&mut self) -> bool {
        if self.active_slot > 0 {
            self.active_slot -= 1;
            true
        } else {
            false
        }
    }

    /// Retail max-2-drivers-per-car validator (`RBR!0x0058eed0`, `0x0058eef5..0x0058ef0d`):
    /// counts only prior confirmed slots `0..slot` assigned `car_idx`, returning `count < 2`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0058eed0
    #[must_use]
    pub fn can_assign_car(&self, slot: usize, car_idx: usize) -> bool {
        if slot >= self.player_count {
            return false;
        }
        let prior = (0..slot)
            .filter(|&i| self.car_indices[i] == car_idx)
            .count();
        prior < 2
    }

    /// Assigns `car_idx` to `slot` iff [`Self::can_assign_car`] permits (`< 2` prior slots on that
    /// car), and bumps any unconfirmed later slot `> slot` that would otherwise exceed 2 per car.
    pub fn assign_car(&mut self, slot: usize, car_idx: usize) -> bool {
        if self.can_assign_car(slot, car_idx) {
            self.car_indices[slot] = car_idx;
            // Re-validate default car indices on later unconfirmed slots so the full draft never
            // ends up with >= 3 drivers on the same car if the player skips straight to launch.
            for later in (slot + 1)..self.player_count {
                let mut cur = self.car_indices[later];
                if !self.can_assign_car(later, cur) {
                    for cand in 0..8 {
                        if self.can_assign_car(later, cand) {
                            cur = cand;
                            break;
                        }
                    }
                    self.car_indices[later] = cur;
                }
            }
            true
        } else {
            false
        }
    }

    /// Returns the active driver names (`0..player_count`) ready to pass to `HotseatSession::new_hotseat`.
    #[must_use]
    pub fn active_driver_names(&self) -> Vec<String> {
        self.player_names[..self.player_count].to_vec()
    }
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
        Self::new_hotseat_with_cars(stage_spec, stage_name, condition, driver_names, &[])
    }

    /// Creates a 2–4 player local Hotseat session with optional per-driver car selections
    /// (`RBR!0x0058e4d0`/`0x0058eed0`).
    #[must_use]
    pub fn new_hotseat_with_cars(
        stage_spec: String,
        stage_name: String,
        condition: String,
        driver_names: Vec<String>,
        car_indices: &[usize],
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
            .enumerate()
            .map(|(idx, name)| HotseatDriver {
                name,
                total_time_s: 0.0,
                last_stage_time_s: None,
                penalties_s: 0.0,
                is_richard_burns_par: false,
                retired: false,
                splits_s: [0.0; 2],
                retired_penalty_s: 0.0,
                car_index: car_indices.get(idx).copied(),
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
                splits_s: [0.0; 2],
                retired_penalty_s: 0.0,
                car_index: None,
            },
            HotseatDriver {
                name: "RICHARD BURNS (RBC)".to_string(),
                total_time_s: rbc_target_s,
                last_stage_time_s: Some(rbc_target_s),
                penalties_s: 0.0,
                is_richard_burns_par: true,
                retired: false,
                splits_s: [0.0; 2],
                retired_penalty_s: 0.0,
                car_index: None,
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
                // Exact `RBR!0x0056880b..0x0056881c` (`A4-O4-3`): suppress winner announcement
                // whenever the fastest driver's stage time is `>= 1800.0 s` (`HOTSEAT_RETIRED_STAGE_TIME_S`).
                let leader = self.sorted_standings();
                if let Some(win) = leader.first().filter(|d| {
                    !d.retired
                        && d.last_stage_time_s
                            .is_some_and(|t| t < HOTSEAT_RETIRED_STAGE_TIME_S)
                }) {
                    format!(
                        "HOTSEAT WINNER: {} ({})",
                        win.name,
                        crate::format_stage_time(win.total_time_s)
                    )
                } else {
                    "HOTSEAT COMPLETE: NO FINISHER UNDER 30:00".to_string()
                }
            }
        } else {
            self.active_driver_idx = next;
            format!("NEXT HOTSEAT DRIVER: {}", self.drivers[next].name)
        }
    }

    /// Records a DNF retirement for the active Hotseat / RBC driver (`RBR!0x0048095c`) and
    /// advances the turn to the next human driver (or completes the round).
    pub fn record_active_driver_retirement(&mut self) -> String {
        self.record_active_driver_retirement_with_splits(None, None)
    }

    /// Retail Mode 4 HotSeat retirement with optional recorded checkpoint splits
    /// (`rbr_sse_non4gb:0x0048095c..0x004809ff`, `0x00568770`): sets `retired = true`,
    /// `retired_penalty_s = 1800.0`, `splits_s = [cp1>0?cp1:600.0, cp2>0?cp2:1200.0]`, and enforces
    /// the retail winner gate `time < 1800.0` (`0x0056880b`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048095c, rbr_sse_non4gb:0x00568770
    pub fn record_active_driver_retirement_with_splits(
        &mut self,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
    ) -> String {
        if self.round_complete {
            return if self.mode == HotseatMode::RbcChallenge {
                "RBC SESSION ALREADY COMPLETE".to_string()
            } else {
                "HOTSEAT ROUND ALREADY COMPLETE".to_string()
            };
        }
        let driver_name = self.active_driver_name().to_string();
        let s1 = split1_s
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(HOTSEAT_FALLBACK_SPLIT1_S);
        let s2 = split2_s
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(HOTSEAT_FALLBACK_SPLIT2_S);
        if let Some(d) = self.drivers.get_mut(self.active_driver_idx) {
            d.retired = true;
            d.last_stage_time_s = None;
            d.splits_s = [s1, s2];
            d.retired_penalty_s = HOTSEAT_RETIRED_STAGE_TIME_S;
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
                if let Some(win) = leader.first().filter(|d| {
                    !d.retired
                        && d.last_stage_time_s
                            .is_some_and(|t| t < HOTSEAT_RETIRED_STAGE_TIME_S)
                }) {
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
            ..AiDriverRoster::default()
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
            AiDriverRoster {
                drivers,
                ..AiDriverRoster::default()
            },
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
            ..AiDriverRoster::default()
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

    #[test]
    fn themed_ai_packs_wrc2019_vs_106cup_difficulty_and_btb_synthetic_par() {
        // 1. BTB/RSF synthetic PAR scales linearly with stage length and theme pace ratio.
        let tarmac_6km_stock = synthesize_stage_par_time_s(6.0, "Tarmac", 1.0);
        let tarmac_6km_wrc19 = synthesize_stage_par_time_s(6.0, "Tarmac", 0.85);
        let tarmac_6km_106 = synthesize_stage_par_time_s(6.0, "Tarmac", 1.15);
        let gravel_6km_stock = synthesize_stage_par_time_s(6.0, "Gravel", 1.0);
        assert!(tarmac_6km_wrc19 < tarmac_6km_stock && tarmac_6km_stock < tarmac_6km_106);
        assert!(
            tarmac_6km_stock < gravel_6km_stock,
            "tarmac reference speed must be faster than gravel"
        );

        // 2. Real corpus themed AI simulation (`WRC2019` vs `106Cup` and `lvl 33` vs `lvl 0`).
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Misc/ai/themes/WRC2019_aitimes.tsv").is_file() {
            return;
        }
        let cat = rbr_formats::season::AiThemeCatalog::discover(&root);
        let fallback = StageParTimes::default();
        let rally = SeasonRally {
            name: "England".to_string(),
            setup: SeasonRallySetup::default(),
            stages: vec![SeasonStageSlot {
                season_tier: 3,
                stage_index: 0,
                stage_id: 10,
                time_of_day: 0,
                tint_set: 0,
                hour: 10,
                minute: 0,
            }],
        };

        let run_theme = |id: &str, lvl: u8| -> (f32, StandingEntry) {
            let pack = cat.find_by_id(id).expect("theme pack");
            let par = cat.resolve_par_times(id, lvl, &fallback);
            let mut camp = RallyCampaign::from_season_rally(
                &rally,
                0,
                6,
                3,
                &GameCatalog::default(),
                &par,
                pack.roster.clone(),
                "Player",
            )
            .with_ai_theme(
                &pack.id,
                &pack.display_name,
                lvl,
                pack.ai_config.clone(),
            );
            camp.record_player_stage_finish(260.0, 0.0, VehicleDamageState::default(), None);
            let fastest_ai = camp
                .standings
                .iter()
                .find(|s| !s.is_player && !s.retired)
                .cloned()
                .expect("classified AI");
            (fastest_ai.total_time_s, fastest_ai)
        };

        let (t_wrc19_33, ai_wrc19) = run_theme("WRC2019", 33);
        let (t_wrc19_0, _) = run_theme("WRC2019", 0);
        let (t_106_18, ai_106) = run_theme("106Cup", 18);
        assert!(
            t_wrc19_33 < t_wrc19_0,
            "WRC2019 lvl 33 ({t_wrc19_33:.2}s) must be strictly faster than lvl 0 ({t_wrc19_0:.2}s)"
        );
        assert!(
            t_wrc19_33 < t_106_18,
            "WRC2019 ({t_wrc19_33:.2}s) must be strictly faster than 106Cup ({t_106_18:.2}s)"
        );
        assert!(
            !ai_wrc19.team_name.is_empty() && !ai_wrc19.car_name.is_empty(),
            "StandingEntry must carry themed team & car metadata: {ai_wrc19:?}"
        );
        assert!(
            ai_106.car_name.contains("106"),
            "106Cup AI car must map via [0,1,3,4,5,6,7] skipping slot 2: {}",
            ai_106.car_name
        );
    }

    #[test]
    fn service_park_repairs_starter_rims_topmount_rf_by_pid_and_per_corner_tyre_brake_wear() {
        // Synthetic repair.ini reproducing shipped retail quirks:
        // - `battery` (`34`, CBatteryDamage) and `starter` (`33`, CStarterDamage) as distinct retail channels
        // - `wheel_RF` (`115 -> 125`) and `tyre_RF` (`116 -> 126`) with `0.0/0.0` durations (`-> 75 s`)
        // - `TopMountLF` typo name on `pid=130` (RF!) resolved authoritatively by `physics_id`
        // - `brakepadLF` (`109`) & `brakepadRF` (`129`) per-corner brake pad items
        let ini = concat!(
            "9\n",
            "{\n34\n9\nbattery\n60.0\n0.0\n0.0\n60.0\n0.0\n0.0\n}\n",
            "{\n33\n9\nstarter\n200.0\n0.0\n0.0\n100.0\n0.0\n0.0\n}\n",
            "{\n105\n10\nwheel_LF\n0.0\n0.0\n0.0\n0.0\n0.0\n0.0\n}\n",
            "{\n115\n10\nwheel_RF\n0.0\n0.0\n0.0\n0.0\n0.0\n0.0\n}\n",
            "{\n106\n5\ntyre_LF\n0.0\n0.0\n0.0\n0.0\n0.0\n0.0\n}\n",
            "{\n116\n10\ntyre_RF\n0.0\n0.0\n0.0\n0.0\n0.0\n0.0\n}\n",
            "{\n130\n5\nTopMountLF\n0.0\n0.0\n0.0\n100.0\n0.0\n0.0\n}\n",
            "{\n109\n8\nbrakepadLF\n130.0\n0.0\n0.0\n350.0\n0.0\n0.0\n}\n",
            "{\n129\n8\nbrakepadRF\n130.0\n0.0\n0.0\n350.0\n0.0\n0.0\n}\n",
        );
        let tree = rbr_formats::season::RepairPartTree::parse_bytes(ini.as_bytes()).unwrap();

        let mut dmg = VehicleDamageState {
            battery_health: 0.35,
            ..VehicleDamageState::default()
        };
        // NGP `0x1005fc10` averages all 8 rim floats (4 radial + 4 axial); mean = 4*0.60/8 = 0.30 -> tier 1!
        dmg.rim_quadrant_damage[1] = [0.60; 4]; // RF bent rim
        dmg.top_mount_damage[1] = 0.55; // RF top mount (despite typo name `TopMountLF` on pid 130!)

        let mut wear = StageWearState::default();
        wear.tyre_sector_wear[0] = [0.40; 8]; // LF worn
        wear.tyre_sector_wear[1] = [0.65; 8]; // RF worn
        wear.brake_wear[0] = 0.50; // LF brake worn
        wear.brake_wear[1] = 0.70; // RF brake worn

        let mut sp = ServiceParkSession::from_damage_and_wear(
            "Frontier".into(),
            0,
            Some(&tree),
            &dmg,
            &wear,
            30,
            2, // 1.50x
            1, // 0.525x
        );
        // Must surface battery (deduped against starter), wheel_RF (125), TopMount (130),
        // tyre_LF (106), tyre_RF (126), brakepadLF (109), brakepadRF (129) — 7 distinct items!
        assert_eq!(sp.items.len(), 7, "expected 7 jobs, got {:?}", sp.items);
        let tyre_rf = sp.items.iter().find(|i| i.physics_id == 126).expect("tyre_RF pid 126");
        let expected_tyre_s = 75.0 * 1.50 * 0.525;
        assert!(
            (tyre_rf.repair_time_s - expected_tyre_s).abs() < 1e-3,
            "NGP tyre_RF time must be 75*1.50*0.525={expected_tyre_s}, got {}",
            tyre_rf.repair_time_s
        );
        let pad_rf = sp.items.iter().find(|i| i.physics_id == 129).expect("brakepadRF pid 129");
        let expected_pad_s = 480.0 * 1.50 * 0.525;
        assert!((pad_rf.repair_time_s - expected_pad_s).abs() < 1e-3);

        // Deselect LF tyre & LF brake pad; apply repairs and confirm ONLY RF tyre & RF brake clear,
        // while starter, RF rim, and RF top-mount are fully repaired!
        for item in &mut sp.items {
            if item.physics_id == 106 || item.physics_id == 109 {
                item.selected = false;
            }
        }
        let mut t_wear = wear.tyre_sector_wear;
        let mut b_wear = wear.brake_wear;
        let _ = sp.apply_repairs_with_wear(&mut dmg, &mut t_wear, &mut b_wear);

        assert_eq!(dmg.battery_health, 1.0, "battery must repair via battery pid 34");
        assert_eq!(dmg.rim_quadrant_damage[1], [0.0; 4], "wheel_RF pid 125 must clear RF rim");
        assert_eq!(dmg.top_mount_damage[1], 0.0, "pid 130 must repair RF top-mount despite name typo");
        assert_eq!(t_wear[1], [0.0; 8], "selected tyre_RF (126) must clear RF tyre sectors");
        assert_eq!(t_wear[0], [0.40; 8], "unselected tyre_LF (106) must preserve LF tyre sectors");
        assert_eq!(b_wear[1], 0.0, "selected brakepadRF (129) must clear RF brake wear");
        assert!((b_wear[0] - 0.50).abs() < 1e-6, "unselected brakepadLF (109) must preserve LF brake wear");

        // D3-10: Typo-named nested descendants carrying a valid `physics_id` must still repair
        // via `physics_id` when their damaged parent node is repaired.
        let nested_src = br#"
        1
        {
            23
            10
            EngineBlock
            60.0
            0.0
            0.0
            60.0
            0.0
            0.0
            {
                129
                8
                typo_rf_brkpadd
                10.0
                0.0
                0.0
                10.0
                0.0
                0.0
            }
            {
                130
                6
                typo_rf_topmnt
                10.0
                0.0
                0.0
                10.0
                0.0
                0.0
            }
        }
        "#;
        let nested_tree = rbr_formats::season::RepairPartTree::parse_bytes(nested_src).unwrap();
        let mut dmg2 = VehicleDamageState {
            engine_health: 0.5,
            ..VehicleDamageState::default()
        };
        dmg2.top_mount_damage[1] = 0.8;
        let mut wear2 = StageWearState::default();
        wear2.brake_wear[1] = 0.75;
        let sp2 = ServiceParkSession::from_damage_and_wear(
            "NestedTypo".into(),
            0,
            Some(&nested_tree),
            &dmg2,
            &wear2,
            30,
            2,
            3,
        );
        assert_eq!(sp2.items.len(), 1);
        let mut tw2 = wear2.tyre_sector_wear;
        let mut bw2 = wear2.brake_wear;
        let _ = sp2.apply_repairs_with_wear(&mut dmg2, &mut tw2, &mut bw2);
        assert_eq!(dmg2.top_mount_damage[1], 0.0, "D3-10: child pid 130 must repair RF top mount despite typo");
        assert_eq!(bw2[1], 0.0, "D3-10: child pid 129 must clear RF brake wear despite typo");
    }

    #[test]
    fn stage1b1_m10_ai_stage_simulator_matches_retail_0x005c94e0_rates() {
        // Retail `RBR!0x005c94e0`:
        // - False-start rate at `prior_fs = 0` is `15.0%` (`[15.0, 1.0, 0.25, 0.1, 0.01][prior_fs]`),
        //   NOT pre-fix `tech=4 -> 0.2%`.
        // - Wet mistake rate shifts `check_val + 1` (clamped <= 5) and rolls `(rand % 100) <= ftol(base_pct * accident_chance)`
        //   directly, NOT pre-fix `* 0.0012` (~8x suppression).
        let drivers: Vec<AiDriverProfile> = (0..60)
            .map(|i| AiDriverProfile {
                name: format!("RetailAI_{i:02}"),
                codriver: "Co".to_string(),
                photo_id: i,
                technique: 4, // pre-fix gave 0.2% FS rate (expected 0.12 / 60 = 0!)
                temperament: 0,
                gravel_skill: 2,
                tarmac_skill: 2,
                snow_skill: 2,
                wet_skill: 2,
                speed: 2,
                endurance: 4,
                physical_condition: 9, // > 2 -> eligible for false-start check
                history_string_id: 0,
                nationality: 0,
            })
            .collect();
        let rally = SeasonRally {
            name: "Retail AI Parity".to_string(),
            setup: SeasonRallySetup {
                rain_chance: 100.0,
                ..SeasonRallySetup::default()
            },
            stages: vec![SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: 10,
                time_of_day: 0,
                tint_set: 0,
                hour: 9,
                minute: 0,
            }],
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            AiDriverRoster {
                drivers,
                ..AiDriverRoster::default()
            },
            "Player",
        );
        // Ensure wet condition deterministically.
        camp.itinerary[0].condition = "wet".to_string();
        camp.record_player_stage_finish(200.0, 0.0, VehicleDamageState::default(), None);

        let fs_count = camp
            .last_stage_bulletins
            .iter()
            .filter(|b| b.kind == AiBulletinKind::FalseStart)
            .count();
        assert!(
            fs_count >= 3,
            "M10: retail 15% prior_fs=0 false-start rate across 60 drivers should yield >=3 false starts (expected ~9), got {fs_count}"
        );
        let mistake_count = camp
            .last_stage_bulletins
            .iter()
            .filter(|b| b.kind != AiBulletinKind::FalseStart)
            .count();
        assert!(
            mistake_count >= 15,
            "M10: retail direct mistake_table wet lookup across 60 drivers should yield >=15 mistakes, got {mistake_count}"
        );
    }

    #[test]
    fn bundle2_service_park_ngp_floor_vs_vanilla_ceil_boundaries() {
        let cases = [
            (0.0_f32, 0.0_f32, 0.0_f32),
            (1.0, 0.0, 10.0),
            (59.9, 0.0, 10.0),
            (60.0, 10.0, 10.0),
            (60.1, 10.0, 20.0),
            (120.0, 20.0, 20.0),
            (120.1, 20.0, 30.0),
        ];
        for (overtime_s, expected_ngp, expected_vanilla) in cases {
            assert_eq!(
                ServiceOvertimeRule::NgpFloor.compute_penalty_s(overtime_s),
                expected_ngp,
                "NGP floor (`0x100e5780`) mismatch at overtime={overtime_s}s"
            );
            assert_eq!(
                ServiceOvertimeRule::VanillaCeil.compute_penalty_s(overtime_s),
                expected_vanilla,
                "Vanilla ceil (`0x005cf330`) mismatch at overtime={overtime_s}s"
            );
        }
    }

    #[test]
    fn bundle2_service_park_order_pruning_manadv_and_live_30x_progression() {
        let tree_src = br#"
        2
        {
            -1
            5
            root_engine
            60.0
            0.0
            0.0
            60.0
            0.0
            0.0
            {
                10
                9
                radiator
                100.0
                0.0
                0.0
                100.0
                0.0
                0.0
            }
            {
                20
                8
                turbo
                80.0
                0.0
                0.0
                80.0
                0.0
                0.0
            }
        }
        {
            29
            2
            bodywork
            40.0
            0.0
            0.0
            40.0
            0.0
            0.0
        }
        "#;
        let tree = rbr_formats::season::RepairPartTree::parse_bytes(tree_src).unwrap();
        let dmg = VehicleDamageState {
            radiator_damage: 0.30, // tier 4 -> priority = 10 * 9 = 90 (>= 80, kept by SP_MANADV)
            turbo_damage: 0.50,    // tier 3 -> priority = 6 * 8 = 48 (< 80, dropped by SP_MANADV)
            deform_zones: [0.60; 64], // tier 3 -> priority = 6 * 2 = 12 (< 80, dropped by SP_MANADV)
            ..VehicleDamageState::default()
        };

        let mut sp = ServiceParkSession::from_damage_and_wear(
            "Service Park Live".into(),
            1,
            Some(&tree),
            &dmg,
            &StageWearState::default(),
            5, // 300 s allowed
            2, // `1.50x` skill (`REPAIR_SKILL_MULTIPLIERS[2]`)
            1, // NGP `crew-1=0 -> 0.525x`; total mult = `0.7875`
        );
        // `SP_MANADV` (`0x005b19c0` + `0x005b0320` + NGP-fixed `0x005b0c90`):
        // Radiator = `200 * 0.7875 = 157.5 s`, turbo = `160 * 0.7875 = 126.0 s`, bodywork = `63.0 s`.
        // With 180 s budget, `turbo` (P48) and `bodywork` (P12) are dropped while `radiator` (P90 >= 80) stays!
        sp.allowed_minutes = 3; // 180 s budget
        sp.remaining_s = 180.0;
        let kept = sp.apply_mechanics_advice();
        assert_eq!(kept, 1, "SP_MANADV must drop low-priority (<80) parts exceeding budget");
        let rad_item = sp.items.iter().find(|it| it.part_name == "radiator").unwrap();
        let turbo_item = sp.items.iter().find(|it| it.part_name == "turbo").unwrap();
        let body_item = sp.items.iter().find(|it| it.part_name == "bodywork").unwrap();
        assert!(rad_item.selected);
        assert_eq!(rad_item.priority_score, 90);
        assert!(!turbo_item.selected);
        assert_eq!(turbo_item.priority_score, 48);
        assert!(!body_item.selected);
        assert_eq!(body_item.priority_score, 12);

        // Order pruning (`0x005b13d0`) + split-on-deselect (`0x005b1900`):
        // 1st `remove_or_split_order(turbo)` splits parent `root_engine` into `[radiator, turbo]`;
        // 2nd `remove_or_split_order(turbo)` removes leaf `turbo`, leaving `[radiator]`.
        let root_idx = sp.tree_nodes.iter().position(|n| n.part_name == "root_engine").unwrap();
        let rad_idx = sp.tree_nodes.iter().position(|n| n.part_name == "radiator").unwrap();
        let turbo_idx = sp.tree_nodes.iter().position(|n| n.part_name == "turbo").unwrap();
        sp.add_order_and_prune(root_idx);
        assert!(sp.order_roots.contains(&root_idx));
        assert!(!sp.order_roots.contains(&rad_idx), "parent order must prune covered child");
        sp.remove_or_split_order(turbo_idx);
        assert!(!sp.order_roots.contains(&root_idx), "1st remove splits covering parent order");
        assert!(sp.order_roots.contains(&rad_idx) && sp.order_roots.contains(&turbo_idx));
        sp.remove_or_split_order(turbo_idx);
        assert!(!sp.order_roots.contains(&turbo_idx), "2nd remove deselects leaf turbo");
        assert!(sp.order_roots.contains(&rad_idx));

        // Live 30x progression (`0x005afe30` + `0x005b1640` + `0x005b06f0`/`0x005b0820`):
        // Radiator actual unmount = 78.75 s, actual mount = 78.75 s (total 157.5 s).
        sp.start_repairs();
        assert!(sp.repair_in_progress);
        assert_eq!(sp.time_scale, 30.0);
        // Step 1.0 real s (= 30.0 service s < 78.75 s): Unmounting!
        assert!(!sp.tick(1.0));
        assert_eq!(sp.tree_nodes[rad_idx].phase, RepairNodePhase::Unmounting);
        assert!((sp.remaining_s - 150.0).abs() < 1e-3);
        // Step 2.0 more real s (= 60.0 service s, total 90.0 s > 78.75 s): Mounting!
        assert!(!sp.tick(2.0));
        assert_eq!(sp.tree_nodes[rad_idx].phase, RepairNodePhase::Mounting);
        // Fast-forward (`0x005c5920` + `0x005b11c0`) finishes remaining `157.5 - 90.0 = 67.5 s` -> Done!
        let rem_ff = sp.fast_forward();
        assert!((rem_ff - 67.5).abs() < 1e-2);
        assert_eq!(sp.tree_nodes[rad_idx].phase, RepairNodePhase::Done);
        assert!(sp.all_orders_done());
        assert_eq!(sp.overtime_penalty_s(), 0.0, "157.5 s <= 180 s allowed -> zero overtime");
    }

    #[test]
    fn bundle2_season_mode3_vs_hotseat_mode4_mode5_standings_and_export() {
        let rally = SeasonRally {
            name: "Britain".to_string(),
            setup: SeasonRallySetup::default(),
            stages: (0..3)
                .map(|i| SeasonStageSlot {
                    season_tier: 1,
                    stage_index: i as u8,
                    stage_id: 41 + i,
                    hour: 9 + i as u8,
                    minute: 0,
                    time_of_day: 0,
                    tint_set: 0,
                })
                .collect(),
        };
        let roster = AiDriverRoster {
            drivers: vec![
                AiDriverProfile {
                    name: "AI One".to_string(),
                    codriver: "Co1".to_string(),
                    photo_id: 0,
                    technique: 5,
                    temperament: 2,
                    gravel_skill: 5,
                    tarmac_skill: 5,
                    snow_skill: 5,
                    wet_skill: 5,
                    speed: 5,
                    endurance: 5,
                    physical_condition: 9,
                    history_string_id: 0,
                    nationality: 0,
                },
                AiDriverProfile {
                    name: "AI Two".to_string(),
                    codriver: "Co2".to_string(),
                    photo_id: 1,
                    technique: 4,
                    temperament: 2,
                    gravel_skill: 4,
                    tarmac_skill: 4,
                    snow_skill: 4,
                    wet_skill: 4,
                    speed: 4,
                    endurance: 4,
                    physical_condition: 9,
                    history_string_id: 0,
                    nationality: 0,
                },
            ],
            teams: vec![rbr_formats::season::AiTeamProfile {
                name: "Subaru World Rally Team".to_string(),
                budget: 5,
                manager_style: 1,
                mechanics_count: 6,
                engineering_skill: 5,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 3,
                manager_name: "Manager".to_string(),
            }],
            cars: vec![rbr_formats::season::AiCarProfile {
                car_id: Some(0),
                name: "Impreza WRC".to_string(),
                control: 5,
                power: 5,
                handling: 5,
                durability: 5,
            }],
        };

        // 1. Mode 3 (Season Championship): finishing SS1 with undrivable car records SS1 then retires SS2.. (`0x00480bb9 -> 0x005d0960`).
        let mut mode3 = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            roster.clone(),
            "Player",
        );
        let dead_car = VehicleDamageState {
            engine_alive: false,
            ..VehicleDamageState::default()
        };
        mode3.record_player_stage_finish(180.0, 0.0, dead_car, None);
        assert!(mode3.rally_finished, "Mode 3 undrivable finish on SS1 must retire rally starting SS2");
        let p_idx = mode3.standings.iter().position(|s| s.is_player).unwrap();
        assert!(mode3.standings[p_idx].retired);
        assert_eq!(mode3.standings[p_idx].stage_times_s[0], 180.0);
        assert_eq!(mode3.standings[p_idx].stage_times_s[1], -1.0);
        assert!(!mode3.has_prior_stage_dnf(p_idx, 1));
        assert!(mode3.has_prior_stage_dnf(p_idx, 2));
        assert_eq!(mode3.standings[p_idx].championship_points, 0);
        let mfg = mode3.manufacturer_points();
        assert_eq!(mfg.len(), 1);
        assert!(mfg[0].1 >= 10, "classified AI team must accumulate manufacturer points");
        let sorted_s0 = mode3.sorted_standings_for_stage(Some(0));
        assert_eq!(sorted_s0.len(), 2); // Retail 2-seat team: Player displaced seat 0 AI (`A4-O4-1`)

        // 2. Mode 5 (HotSeat Multi-Stage, `superally_enabled = true`): retirement writes 1800.0 s + 600/1200 fallback splits + resets car damage!
        let mut mode5 = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            roster,
            "Player",
        );
        mode5.superally_enabled = true;
        let _msg = mode5.record_player_retirement_with_wear_and_splits(
            dead_car,
            StageWearState::default(),
            None,
            Some(95.0),
            None,
        );
        assert!(!mode5.rally_finished, "Mode 5 HotSeat retirement must continue rally");
        assert!(
            mode5.persistent_damage.is_car_drivable(),
            "0x00566030: Mode 5 retirement must reset player car damage"
        );
        let p5 = mode5.standings.iter().find(|s| s.is_player).unwrap();
        assert!(!p5.retired);
        assert_eq!(p5.stage_times_s[0], HOTSEAT_RETIRED_STAGE_TIME_S);
        assert_eq!(p5.stage_splits_s[0][0], 95.0);
        assert_eq!(p5.stage_splits_s[0][1], HOTSEAT_FALLBACK_SPLIT2_S);
        let run_order = mode5.stage_running_order(1);
        assert!(
            mode5.standings[run_order[0]].is_player,
            "0x005d3800: slowest active driver (1800s) must run first in WRC reverse order"
        );

        // 3. Mode 4 (`HotseatSession` Single Stage): 1800.0 s + 600/1200 fallback splits + `< 1800.0` winner gate.
        let mut hs = HotseatSession::new_hotseat(
            "Maps/track-41_M".into(),
            "Harwood".into(),
            "dry".into(),
            vec!["P1".into(), "P2".into()],
        );
        let _ = hs.record_active_driver_retirement_with_splits(None, None);
        assert!(hs.drivers[0].retired);
        assert_eq!(hs.drivers[0].retired_penalty_s, 1800.0);
        assert_eq!(hs.drivers[0].splits_s, [600.0, 1200.0]);
        let msg2 = hs.record_active_driver_retirement_with_splits(Some(110.0), Some(240.0));
        assert!(msg2.contains("ALL DRIVERS RETIRED"));
        assert_eq!(hs.drivers[1].splits_s, [110.0, 240.0]);

        // 4. `export_stage_times_txt` (`0x005650e0`): CRLF header + append mode.
        let tmp = std::env::temp_dir().join(format!("rbr_times_b2_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        let p = export_stage_times_txt(&tmp, 41, 2, 61.5, 125.0, 198.25, true).unwrap();
        let _ = export_stage_times_txt(&tmp, 41, 3, 62.0, 126.0, 201.0, true).unwrap();
        let body = fs::read_to_string(&p).unwrap();
        assert!(body.starts_with("Car\tCHK1\tCHK2\tFINISH\r\n"));
        assert_eq!(body.lines().count(), 3);
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn bundle2_ai_part_escalation_injury_machine_and_service_park_0x5c9f80() {
        let cfg = AiSimConfig::default();
        let mut rt = AiDriverRuntimeState::default();

        // `0x005ccf80`: Light blow_limit = 2 -> hits 1 & 2 stay tier 1; hit 3 escalates to tier 2!
        assert!(!rt.apply_part_damage(&cfg, 4, 1, 4, 0));
        assert_eq!((rt.part_damage[4], rt.part_hit_count[4]), (1, 1));
        assert!(!rt.apply_part_damage(&cfg, 4, 1, 4, 0));
        assert_eq!((rt.part_damage[4], rt.part_hit_count[4]), (1, 2));
        assert!(!rt.apply_part_damage(&cfg, 4, 1, 4, 0));
        assert_eq!((rt.part_damage[4], rt.part_hit_count[4]), (2, 1));
        // Jump to Severe (3), then heavy breakdown roll (`100 - 4*10 = 60%`): roll 59 -> Terminal (4, DNF)!
        assert!(!rt.apply_part_damage(&cfg, 4, 3, 4, 99));
        assert_eq!(rt.part_damage[4], 3);
        assert!(!rt.apply_part_damage(&cfg, 4, 3, 4, 60)); // 60 < 60 is false
        assert!(rt.apply_part_damage(&cfg, 4, 3, 4, 59)); // 59 < 60 -> Terminal!
        assert_eq!(rt.part_damage[4], 4);

        // `0x005cd370` (`GetEffectiveTechnique` retail quirk: `7 -> base`!), `0x005cd410` (`Endurance`),
        // `0x005cd340` (CoDriver shift), `0x005cd6c0` vs `0x005cd7b0` (CoDriver lvl 2 gets dur 3!).
        rt.driver_injury = 6;
        assert_eq!(rt.effective_technique(4), 2);
        assert_eq!(rt.effective_endurance(4), 3);
        rt.driver_injury = 7;
        assert_eq!(rt.effective_technique(4), 4, "0x005cd370 retail quirk: injury 7 returns base");
        assert_eq!(rt.effective_endurance(4), 2);

        rt.driver_injury = 0;
        rt.codriver_injury = 0;
        // roll = (11 % 20) + 1 + (0 - 3) = 9 -> lookup_codriver_injury(9) = 2 (threshold 11 >= 9) -> dur 3!
        let _ = rt.roll_codriver_injury(&cfg, 3, 0, 11, 99);
        assert_eq!(rt.codriver_injury, 2);
        assert_eq!(rt.codriver_injury_duration, 3, "0x005cd7b0: CoDriver lvl 2 must get dur 3");
        assert_eq!(rt.codriver_check_val_shift(), 1);
        // `0x005cd230` stage-start tick preserves `dur == 3` across stages!
        rt.stage_start_tick();
        assert_eq!(rt.codriver_injury, 2);

        // `0x005c9ec0`: Engine (pid 4: val=15, time=20), eng=5, mech=6 -> cost=14, time=14 min.
        assert_eq!(compute_ai_part_repair_cost_and_time(&cfg, 4, 5, 6), (14, 14));
    }

    #[test]
    fn bundle2_audit_h1_mistake_table_1based_skill_sum_column_0() {
        let rally = SeasonRally {
            name: "Britain".to_string(),
            setup: SeasonRallySetup::default(),
            stages: vec![SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: 41,
                hour: 9,
                minute: 0,
                time_of_day: 0,
                tint_set: 0,
            }],
        };
        let roster = AiDriverRoster {
            drivers: vec![AiDriverProfile {
                name: "MinSkill AI".to_string(),
                codriver: "Co".to_string(),
                photo_id: 0,
                technique: 1,
                temperament: 0,
                gravel_skill: 1,
                tarmac_skill: 1,
                snow_skill: 1,
                wet_skill: 1,
                speed: 1,
                endurance: 5,
                physical_condition: 9,
                history_string_id: 0,
                nationality: 0,
            }],
            teams: vec![rbr_formats::season::AiTeamProfile {
                name: "Test Team".to_string(),
                budget: 5,
                manager_style: 1,
                mechanics_count: 5,
                engineering_skill: 3,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 3,
                manager_name: "Manager".to_string(),
            }],
            cars: vec![rbr_formats::season::AiCarProfile {
                car_id: Some(0),
                name: "Impreza WRC".to_string(),
                control: 1,
                power: 1,
                handling: 1,
                durability: 5,
            }],
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            roster,
            "Player",
        );
        // With mat_mod=-1, eff_tech=1, eff_hand=1, eff_ctrl=1:
        //   check_type 0 -> skill_sum = 2 (post-fix col 1 = 0%, pre-fix col 2 = 0%)
        //   check_type 1 -> skill_sum = 1 (post-fix col 0 = 100%, pre-fix col 1 = 0%)
        camp.ai_config.skill_check_modifiers = [-1; 5];
        camp.ai_config.mistake_table = [[0u8; 18]; 5];
        for row in &mut camp.ai_config.mistake_table {
            row[0] = 100;
        }
        let stage = camp.itinerary[0].clone();
        camp.simulate_ai_for_stage(&stage, 0);
        let mistake_bulletins = camp
            .last_stage_bulletins
            .iter()
            .filter(|b| b.kind != AiBulletinKind::FalseStart)
            .count();
        assert!(
            mistake_bulletins >= 1,
            "0x005c98ae: 1-based skill_sum=1 must index mistake_table col 0 (100% * 1.6 = 160%)"
        );
    }

    #[test]
    fn bundle2_audit_m2_tactical_manager_forbids_overtime_when_fast_not_slow() {
        let rally = SeasonRally {
            name: "Britain".to_string(),
            setup: SeasonRallySetup::default(),
            stages: vec![SeasonStageSlot {
                season_tier: 1,
                stage_index: 0,
                stage_id: 41,
                hour: 9,
                minute: 0,
                time_of_day: 0,
                tint_set: 0,
            }],
        };
        let mk_drv = |name: &str| AiDriverProfile {
            name: name.to_string(),
            codriver: "Co".to_string(),
            photo_id: 0,
            technique: 3,
            temperament: 2,
            gravel_skill: 3,
            tarmac_skill: 3,
            snow_skill: 3,
            wet_skill: 3,
            speed: 3,
            endurance: 4,
            physical_condition: 9,
            history_string_id: 0,
            nationality: 0,
        };
        let mk_team = |name: &str| rbr_formats::season::AiTeamProfile {
            name: name.to_string(),
            budget: 5,
            manager_style: 1,
            mechanics_count: 1,
            engineering_skill: 1,
            tech_specialities: vec![],
            tech_difficulties: vec![],
            history_string_id: 0,
            manager_nationality: 3,
            manager_name: "Manager".to_string(),
        };
        let roster = AiDriverRoster {
            // Team 0 holds Player + seat 1 AI (`A4-O4-1`); Team 1 holds `"Fast AI"` and `"Slow AI"`.
            drivers: vec![
                mk_drv("Team0 Seat0"),
                mk_drv("Team0 Seat1"),
                mk_drv("Fast AI"),
                mk_drv("Slow AI"),
            ],
            teams: vec![mk_team("Player Team"), mk_team("Tactical Team")],
            cars: vec![rbr_formats::season::AiCarProfile {
                car_id: Some(0),
                name: "Impreza WRC".to_string(),
                control: 4,
                power: 4,
                handling: 4,
                durability: 4,
            }],
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            1,
            &GameCatalog::default(),
            &StageParTimes::default(),
            roster,
            "Player",
        );
        for tb in &mut camp.ai_team_budgets {
            tb.manager_style = 1;
            tb.budget = 10_000;
        }
        for (name, delta) in [("Fast AI", -12.0f32), ("Slow AI", 20.0f32)] {
            let rt = camp.ai_runtime.entry(name.to_string()).or_default();
            rt.last_stage_par_delta = delta;
            rt.part_damage[4] = 4; // Terminal Engine (> 20 min at eng=1, mech=1)
            rt.part_damage[5] = 4; // Terminal Gearbox
        }
        camp.apply_ai_service_park(20);

        let fast_pen = camp
            .standings
            .iter()
            .find(|e| e.driver_name == "Fast AI")
            .unwrap()
            .rally_penalty_s;
        let slow_pen = camp
            .standings
            .iter()
            .find(|e| e.driver_name == "Slow AI")
            .unwrap()
            .rally_penalty_s;
        assert_eq!(
            fast_pen, 0.0,
            "0x005ca140: Tactical manager with fast delta=-12.0 must forbid overtime"
        );
        assert!(
            slow_pen > 0.0,
            "0x005ca116: Tactical manager with slow delta=+20.0 must allow overtime repairs"
        );
    }

    #[test]
    fn bundle2_audit_m4_injury_non_escalating_early_return_and_post_write_endurance() {
        let cfg = AiSimConfig::default();

        // 1. Non-escalating driver injury (`new_lvl=5 < cur=6`) must return false without withdrawal.
        let mut rt = AiDriverRuntimeState {
            driver_injury: 6,
            driver_injury_duration: 4,
            ..Default::default()
        };
        // base_endurance=4 -> eff_end=3; roll = (18%20)+1 + (0-3) = 16 -> level 5 (< 6).
        assert!(
            !rt.roll_driver_injury(&cfg, 4, 0, 18, 0),
            "0x005cd70c: non-escalating driver injury must not roll withdrawal"
        );
        assert_eq!(rt.driver_injury, 6);

        // 2. Non-escalating codriver injury (`new_lvl=5 < cur=6`) must return false without withdrawal.
        rt.codriver_injury = 6;
        assert!(
            !rt.roll_codriver_injury(&cfg, 4, 0, 18, 0),
            "0x005cd7fc: non-escalating codriver injury must not roll withdrawal"
        );
        assert_eq!(rt.codriver_injury, 6);

        // 3. Fresh level-7 driver injury re-reads effective_endurance AFTER writing driver_injury=7:
        //    base_endurance=4 -> pre eff_end=4 ((8-4)*10 = 40%), post eff_end=2 ((8-2)*10 = 60%).
        //    At r_withdraw=55: pre-fix (<40) returns false; post-fix (<60) returns true!
        let mut rt_fresh = AiDriverRuntimeState::default();
        // roll = (19%20)+1 + (5-4) = 21 clamped to 20 -> level 7!
        assert!(
            rt_fresh.roll_driver_injury(&cfg, 4, 5, 19, 55),
            "0x005cd762: fresh level-7 injury must evaluate withdrawal with post-write effective_endurance"
        );
        assert_eq!(rt_fresh.driver_injury, 7);
    }

    #[test]
    fn residual_hotseat_setup_draft_and_bulletin_standings_proximity_sorter() {
        // 1. `HotseatSetupDraft` (`0x0058e4d0/570/670/eed0`).
        let mut draft = HotseatSetupDraft::new("RICHARD BURNS EXTRA LONG");
        assert_eq!(draft.player_names[0], "RICHARD BURNS");
        assert_eq!(draft.player_names[1], "PLAYER 2");
        assert_eq!(draft.player_names[2], "PLAYER 3");
        assert_eq!(draft.player_names[3], "PLAYER 4");
        draft.set_player_count(4);
        assert_eq!(draft.player_count, 4);
        // Phase 2 M6 (`RBR!0x0058eed0`): Player 1 (slot 0) MUST be allowed to pick Car 1 even though
        // unconfirmed default slots 2 & 3 initially hold Car 1 (only prior confirmed slots `0..slot` count).
        assert!(draft.can_assign_car(0, 1));
        assert!(draft.assign_car(0, 1));
        assert!(!draft.back_slot());
        assert!(!draft.accept_current_slot());
        assert!(!draft.accept_current_slot());
        assert!(!draft.accept_current_slot());
        assert!(draft.accept_current_slot());
        assert!(draft.back_slot());
        assert_eq!(draft.active_slot, 2);
        assert!(draft.assign_car(0, 5));
        assert!(draft.assign_car(1, 5));
        assert!(!draft.can_assign_car(2, 5));
        assert!(!draft.assign_car(2, 5));
        assert!(draft.assign_car(2, 6));

        // `R1-A6-8`: Increasing player_count from 2 -> 4 re-validates default car slots so no car
        // ever exceeds 2 drivers!
        let mut grow = HotseatSetupDraft::new("P1");
        grow.set_player_count(2);
        assert!(grow.assign_car(0, 1));
        assert!(grow.assign_car(1, 1));
        grow.set_player_count(4);
        for c in 0..8 {
            let cnt = grow.car_indices[..4].iter().filter(|&&x| x == c).count();
            assert!(cnt <= 2, "car {c} assigned to {cnt} drivers after set_player_count(4)");
        }

        // 2. `CAINewsBulletin::SortByStandingsProximity` (`0x005446c0`).
        let make_standing = |rank_1: usize, is_player: bool| StandingEntry {
            driver_name: format!("D{rank_1}"),
            codriver: String::new(),
            team_name: String::new(),
            car_name: String::new(),
            nationality: 0,
            is_player,
            last_stage_time_s: 100.0 + rank_1 as f32,
            total_time_s: 100.0 + rank_1 as f32,
            championship_points: 0,
            stage_times_s: Vec::new(),
            stage_splits_s: Vec::new(),
            retired: false,
            rally_penalty_s: 0.0,
            team_index: Some(0),
        };
        let make_bulletin = |rank_1: usize| AiStageBulletin {
            driver_name: format!("D{rank_1}"),
            stage_name: "SS1".to_string(),
            section: "FIRST",
            kind: AiBulletinKind::Accident,
            time_loss_s: 12.0,
            retired: false,
            headline: format!("D{rank_1} hit bank"),
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Test".to_string(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            rbr_formats::season::AiDriverRoster::default(),
            "D6",
        );
        camp.standings = (1..=14).map(|r| make_standing(r, r == 6)).collect();
        camp.last_stage_bulletins = [14, 1, 2, 5, 4, 3, 7, 8, 10]
            .into_iter()
            .map(make_bulletin)
            .collect();
        camp.sort_bulletins_by_standings_proximity();
        let got: Vec<&str> = camp
            .last_stage_bulletins
            .iter()
            .map(|b| b.driver_name.as_str())
            .collect();
        assert_eq!(got, vec!["D1", "D5", "D4", "D3", "D7", "D8", "D2", "D10", "D14"]);

        for (p, expected) in [
            (1usize, vec!["D1", "D2", "D3", "D14"]),
            (2usize, vec!["D1", "D3", "D4", "D2", "D14"]),
            (14usize, vec!["D1", "D13", "D12", "D11", "D2", "D14"]),
        ] {
            camp.standings = (1..=14).map(|r| make_standing(r, r == p)).collect();
            camp.last_stage_bulletins = [14, 1, 2, 3, 4, 11, 12, 13]
                .into_iter()
                .filter(|r| expected.contains(&format!("D{r}").as_str()))
                .map(make_bulletin)
                .collect();
            camp.sort_bulletins_by_standings_proximity();
            let got_b: Vec<&str> = camp
                .last_stage_bulletins
                .iter()
                .map(|b| b.driver_name.as_str())
                .collect();
            assert_eq!(got_b, expected, "boundary p={p}");
        }
        // Retail `0x005448a8..0x005449cf` (`STAGE-B-S4-8`): when player is 4th (`p == 4`), state 3
        // emits `p - 3 = 1` without a visited check, duplicating 1st-place bulletins.
        camp.standings = (1..=14).map(|r| make_standing(r, r == 4)).collect();
        camp.last_stage_bulletins = [1, 2, 3, 5, 6].into_iter().map(make_bulletin).collect();
        camp.sort_bulletins_by_standings_proximity();
        let got_p4: Vec<&str> = camp
            .last_stage_bulletins
            .iter()
            .map(|b| b.driver_name.as_str())
            .collect();
        assert_eq!(got_p4, vec!["D1", "D3", "D2", "D1", "D5", "D6"]);
    }

    #[test]
    fn retail_service_park_ai_injury_pass3_and_season_weather_target() {
        // 1. Retail `0x005cd370` (`STAGE-B-S4-4`): injury level 7 maps to `base` technique.
        let rt = AiDriverRuntimeState {
            driver_injury: 7,
            ..AiDriverRuntimeState::default()
        };
        assert_eq!(rt.effective_technique(4), 4);

        // 2. Retail `NRepair` (`STAGE-B-S4-3` & `STAGE-B-S4-6`): `pid 90` reads `diff[0]`,
        //    bodywork clamps to `0.15`, gearbox leaves `gearbox_oil_health` untouched.
        let mut dmg = VehicleDamageState {
            deform_raw: [0.75; 64],
            deform_zones: [0.75; 64],
            gearbox_oil_health: 0.5,
            diff_intact: [true, false, true],
            diff_health: [1.0, 0.2, 1.0],
            ..VehicleDamageState::default()
        };
        dmg.gear_health[1] = 0.4;
        let wear = StageWearState::default();
        let sp = ServiceParkSession::from_damage_and_wear(
            "Rally".into(),
            0,
            None,
            &dmg,
            &wear,
            60,
            2,
            3,
        );
        assert!(
            !sp.items.iter().any(|i| i.physics_id == 90),
            "retail pid 90 must read intact diff[0]"
        );
        let mut tw = [[0.0; 8]; 4];
        let mut bw = [0.0; 4];
        let _ = sp.apply_repairs_with_wear(&mut dmg, &mut tw, &mut bw);
        assert!((dmg.deform_zones[0] - 0.15).abs() < 1e-6);
        assert!((dmg.gearbox_oil_health - 0.5).abs() < 1e-6);

        // 3. Retail `0x5ca649` (`STAGE-B-S4-6`): AI Service Park Pass 3 picks lower `dmg + stat`
        //    (`dmg == 2` ahead of `dmg == 3`).
        let roster = AiDriverRoster {
            drivers: vec![rbr_formats::season::AiDriverProfile {
                name: "AiTest".into(),
                codriver: "Co".into(),
                photo_id: 0,
                tarmac_skill: 3,
                gravel_skill: 3,
                snow_skill: 3,
                wet_skill: 3,
                speed: 3,
                technique: 3,
                endurance: 3,
                temperament: 0,
                physical_condition: 9,
                history_string_id: 0,
                nationality: 0,
            }],
            teams: vec![rbr_formats::season::AiTeamProfile {
                name: "Team0".into(),
                budget: 50,
                manager_style: 2, // Erratic: strictly forbids overtime (`used_min <= 20`)
                mechanics_count: 3,
                engineering_skill: 3,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 0,
                manager_name: "Boss".into(),
            }],
            ..AiDriverRoster::default()
        };
        let mut c = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Test".into(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "Player",
        );
        c.ai_runtime.insert(
            "AiTest".into(),
            AiDriverRuntimeState {
                part_damage: [0, 0, 0, 0, 2, 0, 0, 3],
                ..AiDriverRuntimeState::default()
            },
        );
        c.apply_ai_service_park(20);
        let after = c.ai_runtime["AiTest"].part_damage;
        assert_eq!(after[4], 0, "retail Pass 3 must pick lower-score dmg=2 slot 4 first");
        assert_eq!(after[7], 3, "retail Pass 3 must leave dmg=3 slot 7 unrepaired");

        // 4. Retail `0x005d0640`/`0x005d0660` (`STAGE-B-S4-7`): Season precip ramp stays flat.
        let mut camp_w = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Rain".into(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            AiDriverRoster::default(),
            "Player",
        );
        camp_w.itinerary = vec![
            RallyStageEntry {
                stage_index: 0,
                stage_id: 20,
                stage_spec: "20".into(),
                stage_name: "SS1".into(),
                surface_hint: "Gravel".into(),
                condition: "dry".into(),
                hour: 10,
                minute: 0,
                par_time_s: 200.0,
                sector_par_s: [66.0, 67.0, 67.0],
                par_synthesized: false,
                service_after_minutes: None,
                weather_row: None,
                precip_intensity: 0.0,
                precip_chance: 50.0,
                temperature_c: 14.0,
            },
            RallyStageEntry {
                stage_index: 1,
                stage_id: 21,
                stage_spec: "21".into(),
                stage_name: "SS2".into(),
                surface_hint: "Gravel".into(),
                condition: "wet".into(),
                hour: 11,
                minute: 0,
                par_time_s: 200.0,
                sector_par_s: [66.0, 67.0, 67.0],
                par_synthesized: false,
                service_after_minutes: None,
                weather_row: None,
                precip_intensity: 100.0,
                precip_chance: 90.0,
                temperature_c: 11.0,
            },
        ];
        assert_eq!(camp_w.current_stage_precip_ramp(), Some((0.0, 0.0)));
    }

    #[test]
    fn pre_playtest_ax3_2_brake_caliper_repair() {
        let make_item = |part_name: &str, physics_id: i32| ServiceRepairItem {
            part_name: part_name.into(),
            physics_id,
            importance: 3,
            damage_01: 1.0,
            severity_tier: 4,
            severity_label: "Lost",
            priority_score: 100,
            depth: 0,
            phase: RepairNodePhase::Pending,
            repair_time_s: 960.0,
            selected: true,
            node_idx: None,
            covered_descendants: Vec::new(),
        };

        // AX3-2: Selecting a broken BrakeCaliper (`pid 108`) in Service Park must actually repair
        // `brake_caliper_intact[0]` (not early-continue as brake pad wear).
        let mut dmg = VehicleDamageState::default();
        dmg.brake_caliper_intact[0] = false;
        let wear = StageWearState::default();
        let mut sp = ServiceParkSession::from_damage_and_wear(
            "AX3-2".into(),
            0,
            None,
            &dmg,
            &wear,
            45,
            1,
            4,
        );
        sp.items.push(make_item("BrakeCaliperLF", 108));
        let mut tyres = [[0.0f32; 8]; 4];
        let mut brakes = [0.5f32; 4];
        let _ = sp.apply_repairs_with_wear(&mut dmg, &mut tyres, &mut brakes);
        assert!(
            dmg.brake_caliper_intact[0],
            "AX3-2: BrakeCaliperLF (pid 108) repair must restore brake_caliper_intact[0]"
        );
    }

    #[test]
    fn outer_r1_a4_ai_service_park_pass3_adds_20_after_selection() {
        // A4-O1-2 (`RBR!0x005ca620..0x005ca650`): retail compares unpenalized `dmg + stat` against
        // `best`, then adds `+20` ONLY when storing a winning `dmg == 1` candidate.
        // Here `part 4` has `dmg=2, speed=10` (score 12) and `part 7` has `dmg=1, tech=2` (raw
        // score 3 < 12, whereas pre-penalized 23 > 12). With time for only 1 repair, retail MUST
        // pick `part 7` over `part 4`.
        let roster = AiDriverRoster {
            drivers: vec![rbr_formats::season::AiDriverProfile {
                name: "AiPass3".into(),
                codriver: "Co".into(),
                photo_id: 0,
                tarmac_skill: 3,
                gravel_skill: 3,
                snow_skill: 3,
                wet_skill: 3,
                speed: 10,
                technique: 2,
                endurance: 3,
                temperament: 0,
                physical_condition: 9,
                history_string_id: 0,
                nationality: 0,
            }],
            teams: vec![rbr_formats::season::AiTeamProfile {
                name: "Team0".into(),
                budget: 50,
                manager_style: 2, // Erratic: strictly forbids overtime (`used_min <= 20`)
                mechanics_count: 3,
                engineering_skill: 3,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 0,
                manager_name: "Boss".into(),
            }],
            ..AiDriverRoster::default()
        };
        let mut c = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Test".into(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "Player",
        );
        c.ai_runtime.insert(
            "AiPass3".into(),
            AiDriverRuntimeState {
                part_damage: [0, 0, 0, 0, 2, 0, 0, 1],
                ..AiDriverRuntimeState::default()
            },
        );
        c.apply_ai_service_park(20);
        let after = c.ai_runtime["AiPass3"].part_damage;
        assert_eq!(
            after[7], 0,
            "A4-O1-2: unpenalized dmg=1+tech=2 (3) must beat dmg=2+speed=10 (12) and repair slot 7"
        );
        assert_eq!(
            after[4], 2,
            "A4-O1-2: slot 4 must remain unrepaired once 20 min budget is spent on slot 7"
        );
    }

    #[test]
    fn full_game_outer_r3_a4_4_player_team_mechanics_and_skill_tier_from_roster() {
        // A4-O3-4 (`RBR!0x005d94b0`, `0x005c38b0`, `0x005c35e0`): `RallyCampaign` must derive the
        // player's `mechanic_count` and `mechanic_skill_tier` from the assigned `ai_roster.teams`
        // entry (and update them cleanly on `set_player_team`) instead of hardcoding `6` / `2`.
        let mk_team = |name: &str, mechanics: u8, eng_skill: u8| rbr_formats::season::AiTeamProfile {
            name: name.into(),
            budget: 50,
            manager_style: 1,
            mechanics_count: mechanics,
            engineering_skill: eng_skill,
            tech_specialities: vec![],
            tech_difficulties: vec![],
            history_string_id: 0,
            manager_nationality: 0,
            manager_name: "Mgr".into(),
        };
        let roster = AiDriverRoster {
            teams: vec![mk_team("Privateer", 4, 2), mk_team("Factory", 7, 5)],
            ..AiDriverRoster::default()
        };
        let mut c = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Test".into(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "Player",
        );
        let player_team = |camp: &RallyCampaign| {
            camp.standings
                .iter()
                .find(|e| e.is_player)
                .and_then(|e| e.team_index)
        };
        assert_eq!(player_team(&c), Some(0));
        assert_eq!(c.mechanic_count, 4);
        assert_eq!(c.mechanic_skill_tier, 1); // engineering_skill 2 -> 0-based tier 1
        assert!(c.set_player_team(1));
        assert_eq!(player_team(&c), Some(1));
        assert_eq!(c.mechanic_count, 6); // retail caps team mechanics at 6
        assert_eq!(c.mechanic_skill_tier, 4); // engineering_skill 5 -> 0-based tier 4
    }

    #[test]
    fn full_game_outer_r4_a4_1_and_3_fourteen_entrant_swap_and_hotseat_1800s_winner_gate() {
        // A4-O4-1: 7 teams x 2 AI drivers = 14 retail slots; player replaces seat 0 of team 0
        // (total = 14 entrants, 2 drivers/team), and `set_player_team(2)` restores team 0's seat 0
        // while displacing team 2's seat 0!
        let teams: Vec<_> = (0..7)
            .map(|i| rbr_formats::season::AiTeamProfile {
                name: format!("Team{i}"),
                budget: 50,
                manager_style: 1,
                mechanics_count: 4,
                engineering_skill: 3,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 0,
                manager_name: format!("Mgr{i}"),
            })
            .collect();
        let drivers: Vec<_> = (0..14)
            .map(|i| rbr_formats::season::AiDriverProfile {
                name: format!("AI_{i}"),
                codriver: format!("Co_{i}"),
                photo_id: 0,
                tarmac_skill: 3,
                gravel_skill: 3,
                snow_skill: 3,
                wet_skill: 3,
                speed: 5,
                technique: 5,
                endurance: 5,
                temperament: 2,
                physical_condition: 9,
                history_string_id: 0,
                nationality: 0,
            })
            .collect();
        let roster = AiDriverRoster {
            teams,
            drivers,
            ..AiDriverRoster::default()
        };
        let mut camp = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Rally".into(),
                setup: Default::default(),
                stages: vec![],
            },
            0,
            1,
            1,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "Player",
        );
        assert_eq!(camp.standings.len(), 14, "A4-O4-1: retail roster must have 14 entrants (1 player + 13 AI)");
        assert!(!camp.standings.iter().any(|e| e.driver_name == "AI_0"), "AI_0 displaced by Player on Team0");
        assert_eq!(camp.standings.iter().filter(|e| e.team_index == Some(0)).count(), 2);

        assert!(camp.set_player_team(2));
        assert_eq!(camp.standings.len(), 14, "A4-O4-1: switching team must preserve 14 entrants");
        assert!(camp.standings.iter().any(|e| e.driver_name == "AI_0"), "AI_0 restored to Team0");
        assert!(!camp.standings.iter().any(|e| e.driver_name == "AI_4"), "AI_4 displaced by Player on Team2");
        for ti in 0..7 {
            assert_eq!(
                camp.standings.iter().filter(|e| e.team_index == Some(ti)).count(),
                2,
                "A4-O4-1: Team{ti} must have strictly 2 drivers"
            );
        }

        // R1-A4-1: Restoring seat-0 `AI_0` in `set_player_team` after seeding carried-over
        // `championship_points` must populate `StandingEntry::championship_points` from
        // `self.championship_points` (not `0`), keeping `manufacturer_points()` synchronized!
        let mut prior = std::collections::BTreeMap::new();
        prior.insert("AI_0".to_string(), 10u32);
        prior.insert("AI_1".to_string(), 6u32);
        let mut camp2 = RallyCampaign::from_season_rally(
            &rbr_formats::season::SeasonRally {
                name: "Rally".into(),
                setup: Default::default(),
                stages: vec![],
            },
            1,
            2,
            0,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster,
            "PLAYER",
        )
        .with_prior_championship_points(&prior);
        assert!(camp2.set_player_team(2));
        let ai0 = camp2
            .standings
            .iter()
            .find(|e| e.driver_name == "AI_0")
            .expect("AI_0 restored");
        assert_eq!(
            ai0.championship_points, 10,
            "R1-A4-1: restored AI_0 must retain carried-over championship_points (got {})",
            ai0.championship_points
        );
        let team0_pts = camp2
            .manufacturer_points()
            .into_iter()
            .find(|(t, _)| t == "Team0")
            .map_or(0, |(_, pts)| pts);
        assert_eq!(
            team0_pts, 16,
            "R1-A4-1: Team0 manufacturer_points must include restored AI_0's 10 pts + AI_1's 6 pts"
        );

        // A4-O4-3: Hotseat `record_active_driver_run` with stage time >= 1800.0 s must NOT announce a winner.
        let mut hs = HotseatSession::new_hotseat(
            "41".into(),
            "Stage".into(),
            "Dry".into(),
            vec!["P1".into(), "P2".into()],
        );
        let _ = hs.record_active_driver_retirement();
        let msg = hs.record_active_driver_run(1795.0, 10.0); // 1805.0 s >= 1800.0 s
        assert!(
            !msg.contains("HOTSEAT WINNER"),
            "A4-O4-3: >= 1800 s run must suppress HOTSEAT WINNER announcement, got: {msg}"
        );
    }

    #[test]
    fn full_game_outer_r5_a4_1_2_3_campaign_collision_displaced_save_and_mid_rally_team_guard() {
        let mut roster = rbr_formats::season::AiDriverRoster::default();
        for t in 0..3 {
            roster.teams.push(rbr_formats::season::AiTeamProfile {
                name: format!("Team{t}"),
                engineering_skill: 3,
                mechanics_count: 4,
                manager_style: 1,
                budget: 200,
                tech_specialities: vec![],
                tech_difficulties: vec![],
                history_string_id: 0,
                manager_nationality: 0,
                manager_name: format!("Boss{t}"),
            });
            for s in 0..2 {
                let idx = t * 2 + s;
                roster.drivers.push(rbr_formats::season::AiDriverProfile {
                    name: format!("AI_{idx}"),
                    codriver: format!("Co_{idx}"),
                    photo_id: 0,
                    tarmac_skill: 3,
                    gravel_skill: 3,
                    snow_skill: 3,
                    wet_skill: 3,
                    speed: 3,
                    technique: 3,
                    endurance: 3,
                    temperament: 0,
                    physical_condition: 9,
                    history_string_id: 0,
                    nationality: 0,
                });
            }
        }
        let rally = rbr_formats::season::SeasonRally {
            name: "TestRally".into(),
            setup: Default::default(),
            stages: vec![
                rbr_formats::season::SeasonStageSlot {
                    season_tier: 0,
                    stage_index: 0,
                    stage_id: 41,
                    time_of_day: 0,
                    tint_set: 0,
                    hour: 9,
                    minute: 0,
                },
                rbr_formats::season::SeasonStageSlot {
                    season_tier: 0,
                    stage_index: 1,
                    stage_id: 42,
                    time_of_day: 0,
                    tint_set: 0,
                    hour: 10,
                    minute: 0,
                },
            ],
        };

        // `A4-O5-1`: Player name colliding with an active AI driver (`"AI_1"`, seat 1 on Team 0)
        // must NOT sum both scores into one key or cross-contaminate across save/load/seed!
        let mut r0 = RallyCampaign::from_season_rally(
            &rally,
            0,
            3,
            0,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "AI_1",
        );
        // Force deterministic P1 for Player and P2 for AI `"AI_1"` on both stages.
        for _ in 0..2 {
            r0.record_player_stage_finish(60.0, 0.0, VehicleDamageState::default(), None);
            if r0.active_service_park.is_some() {
                let _ = r0.commit_service_park();
            }
        }
        assert!(r0.rally_finished);
        let p_pts = r0.standings.iter().find(|e| e.is_player).unwrap().championship_points;
        let ai_pts = r0
            .standings
            .iter()
            .find(|e| !e.is_player && e.driver_name == "AI_1")
            .unwrap()
            .championship_points;
        assert_eq!(p_pts, 10);
        assert_eq!(r0.player_championship_points, 10);
        assert_eq!(r0.championship_points.get(PLAYER_POINTS_KEY), Some(&10));
        assert_eq!(
            r0.championship_points.get("AI_1").copied().unwrap_or(0),
            ai_pts,
            "A4-O5-1: colliding player name must not merge into AI_1's championship_points"
        );
        let tmp_ini = std::env::temp_dir().join("rbr_outer_r5_a4_o5_1_2.ini");
        r0.save_summary(&tmp_ini).expect("save_summary");
        let loaded = RallyCampaign::load_saved_points(&tmp_ini);
        let r1 = RallyCampaign::from_season_rally(
            &rally,
            1,
            3,
            0,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "AI_1",
        )
        .with_prior_championship_points(&loaded);
        assert_eq!(
            r1.standings.iter().find(|e| e.is_player).unwrap().championship_points,
            10
        );
        assert_eq!(
            r1.standings
                .iter()
                .find(|e| !e.is_player && e.driver_name == "AI_1")
                .unwrap()
                .championship_points,
            ai_pts
        );

        // `A4-O5-2`: Displaced AI driver (`AI_0`) with carried-over points must survive
        // `save_summary` -> `load_saved_points` round-trip even while omitted from `standings`.
        let mut prior_disp = BTreeMap::new();
        prior_disp.insert("AI_0".to_string(), 14u32);
        prior_disp.insert(PLAYER_POINTS_KEY.to_string(), 10u32);
        let r2 = RallyCampaign::from_season_rally(
            &rally,
            1,
            3,
            0,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster.clone(),
            "HUMAN",
        )
        .with_prior_championship_points(&prior_disp);
        assert!(
            !r2.standings.iter().any(|e| e.driver_name == "AI_0"),
            "AI_0 is displaced on Team 0"
        );
        r2.save_summary(&tmp_ini).expect("save displaced summary");
        let loaded_disp = RallyCampaign::load_saved_points(&tmp_ini);
        let _ = std::fs::remove_file(&tmp_ini);
        assert_eq!(
            loaded_disp.get("AI_0"),
            Some(&14),
            "A4-O5-2: displaced AI_0 carried-over points must survive save_summary/load_saved_points"
        );

        // `A4-O5-3`: `set_player_team` must be rejected once SS1 has been run or rally finished.
        let mut r3 = RallyCampaign::from_season_rally(
            &rally,
            0,
            3,
            0,
            &rbr_formats::catalog::GameCatalog::default(),
            &rbr_formats::season::StageParTimes::default(),
            roster,
            "HUMAN",
        );
        assert!(r3.set_player_team(1), "pre-rally set_player_team succeeds");
        r3.record_player_stage_finish(90.0, 0.0, VehicleDamageState::default(), None);
        if r3.active_service_park.is_some() {
            assert!(
                !r3.set_player_team(2),
                "A4-O5-3: set_player_team must fail in Service Park after SS1"
            );
            let _ = r3.commit_service_park();
        }
        assert_eq!(r3.current_stage_idx, 1);
        let before_standings = r3.standings.clone();
        assert!(
            !r3.set_player_team(2),
            "A4-O5-3: set_player_team must fail mid-rally after SS1"
        );
        assert_eq!(
            r3.standings.len(),
            before_standings.len(),
            "A4-O5-3: rejected set_player_team must not mutate standings"
        );
        assert!(
            !r0.set_player_team(2),
            "A4-O5-3: set_player_team must fail after rally_finished"
        );
    }
}
