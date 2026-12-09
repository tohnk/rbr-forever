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
    AiDriverRoster, AiSimConfig, DEFAULT_AI_THEME_DIFFICULTY, RepairPartTree, SeasonData,
    SeasonRally, StageParTimes,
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
    /// Per-section PAR durations `(s1, s2 - s1, finish - s2)` (`RBR!0x005cb444`).
    pub sector_par_s: [f32; 3],
    /// `true` when `par_time_s` was synthesized from stage length rather than looked up in
    /// `ai.ini`/`*_aitimes.tsv`/`times.ini`, so `rescale_synthesized_par_times` can apply the
    /// active AI theme's median pace ratio (`Audit C L14`).
    pub par_synthesized: bool,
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
    pub team_name: String,
    pub car_name: String,
    pub nationality: u8,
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
                    if let Some(child_ch) = VehicleDamageState::repair_channel_for_node(
                        cnode.physics_id,
                        &cnode.part_name,
                    ) && !covered_channels.contains(&child_ch)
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
            if let Some(wi) = Self::brake_corner_from_node(item.physics_id, &item.part_name) {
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
    /// Per-AI-driver 8-part carried crash damage slots (`0..=4` per part, matching
    /// `RBR!0x005ccf80` + `0x005ccd70` sum feeding `CAICarDmgPenaltyTable` `RBR!0x005c9240`).
    ai_part_damage: BTreeMap<String, [u8; 8]>,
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

            let condition = if rally.setup.rain_chance >= 60.0 && (idx % 2 == 1) {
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
                sector_par_s,
                par_synthesized,
                service_after_minutes,
            });
        }

        let mut standings = Vec::with_capacity(ai_roster.drivers.len() + 1);
        standings.push(StandingEntry {
            driver_name: player_name.to_string(),
            codriver: "Co-Driver".to_string(),
            team_name: String::new(),
            car_name: String::new(),
            nationality: 0,
            is_player: true,
            last_stage_time_s: 0.0,
            total_time_s: 0.0,
            championship_points: 0,
            retired: false,
        });
        for (drv_idx, drv) in ai_roster.drivers.iter().enumerate() {
            let (team, car) = ai_roster.driver_team_and_car(drv_idx);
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
            ai_theme_id: "stock".to_string(),
            ai_theme_label: "Stock RBR 2004".to_string(),
            ai_difficulty_level: DEFAULT_AI_THEME_DIFFICULTY,
            ai_roster,
            ai_config: AiSimConfig::default(),
            ai_false_starts: BTreeMap::new(),
            ai_part_damage: BTreeMap::new(),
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

            let tech = drv.map_or(3, |d| d.technique).clamp(1, 5);
            let speed = drv.map_or(3, |d| d.speed).clamp(1, 5);
            let temp_idx = drv.map_or(0, |d| usize::from(d.temperament)).min(4);
            let temp = self.ai_config.temperaments[temp_idx];
            let car_ctrl = car.map_or(4, |c| c.control).clamp(1, 5);
            let car_pwr = car.map_or(4, |c| c.power).clamp(1, 5);
            let car_hand = car.map_or(4, |c| c.handling).clamp(1, 5);
            let car_dur = car.map_or(4, |c| c.durability).clamp(1, 5);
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

            let mut parts = self
                .ai_part_damage
                .get(&entry.driver_name)
                .copied()
                .unwrap_or([0u8; 8]);
            let phys_cond = drv.map_or(5, |d| d.physical_condition);

            let mut ai_time = 0.0f32;
            let mut retired_now = false;

            // 1. Progressive false-start check (`RBR!0x005c950a..0x005c9615`):
            //    gated on `[ai+0xbc] > 2 && !has_part_dmg_ge_4(0x5ccda0)` and prior_fs <= 4;
            //    rolls `(rand() % 1000) * 0.1 < [15.0, 1.0, 0.25, 0.1, 0.01][prior_fs]`.
            const RETAIL_FS_PROBS_PCT: [f32; 5] = [15.0, 1.0, 0.25, 0.1, 0.01];
            let prior_fs = self
                .ai_false_starts
                .get(&entry.driver_name)
                .copied()
                .unwrap_or(0);
            let has_terminal_part_dmg = parts.iter().any(|&p| p >= 4);
            if phys_cond > 2 && !has_terminal_part_dmg && usize::from(prior_fs) < RETAIL_FS_PROBS_PCT.len() {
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

            // 2. Three retail stage sections (`sec = 0..3`, `RBR!0x005c96b0..0x005c9dd4`).
            if !retired_now {
                for sec in 0..3 {
                    let base_sec_par = sector_pars[sec] * par_mul;
                    let mut sec_time = base_sec_par;
                    let sec_cfg = track_cfg.map(|t| t.sections[sec]);
                    let mat = sec_cfg.map_or(default_mat, |s| s.material);
                    let checks = sec_cfg.map_or([(0u8, 3u8), (1u8, 3u8)], |s| s.checks);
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
                        let (skill_sum, par_idx) = match check_type {
                            0 => (
                                mat_mod + i32::from(tech) + i32::from(car_hand) + i32::from(car_ctrl),
                                ((u16::from(tech) + u16::from(car_hand) + u16::from(car_ctrl) + 1)
                                    / 3) as usize,
                            ),
                            1 => (
                                mat_mod + i32::from(tech) + i32::from(car_hand),
                                (u16::from(tech) + u16::from(car_hand)).div_ceil(2) as usize,
                            ),
                            2 => (
                                mat_mod + i32::from(tech) + i32::from(car_ctrl),
                                (u16::from(tech) + u16::from(car_ctrl)).div_ceil(2) as usize,
                            ),
                            _ => (
                                mat_mod + i32::from(speed) + i32::from(tech) + i32::from(car_pwr),
                                (u16::from(speed) + u16::from(car_pwr)).div_ceil(2) as usize,
                            ),
                        };
                        let par_i = par_idx.clamp(1, 5) - 1;
                        let u_par = (next_rand_u15() % 1000) as f32 / 1000.0;
                        let lo = self.ai_config.par_time_low[par_i];
                        let hi = self.ai_config.par_time_high[par_i];
                        sec_time += lo + u_par * (hi - lo);

                        // Retail `0x005c985c..0x005c98fc`: add `wet` (`0`/`1`) to `check_val`
                        // (clamped `<= 5`), index `mistake_table[eff_check_val-1][skill_sum]`,
                        // and trigger when `(rand() % 100) <= ftol(base_pct * accident_chance)`.
                        let eff_check_val = check_val.saturating_add(u8::from(wet)).clamp(1, 5);
                        avg_skill_acc += skill_sum;
                        avg_val_acc += i32::from(eff_check_val);

                        let row_i = usize::from(eff_check_val - 1);
                        let col_i = skill_sum.clamp(0, 17) as usize;
                        let base_pct = f32::from(self.ai_config.mistake_table[row_i][col_i]);
                        let mistake_thresh = (base_pct * temp.accident_chance).max(0.0).trunc() as u32;
                        if (next_rand_u15() % 100) <= mistake_thresh {
                            sec_accidents += 1;
                            let sev_roll = (next_rand_u15() % 25) as u8 + 1;
                            let m_type = self
                                .ai_config
                                .mistake_types
                                .iter()
                                .find(|m| sev_roll <= m.max_roll)
                                .or_else(|| self.ai_config.mistake_types.last());
                            if let Some(mt) = m_type {
                                if mt.min_penalty_s < 0.0 {
                                    retired_now = true;
                                    let (kind, verb) = if (next_rand_u15() & 1) == 0 {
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

                                // Retail 8-part damage model (`0x005c9a70..0x005c9bd3` -> `0x005ccf80`):
                                // check heavy (3), medium (2), and light (1) damage probabilities
                                // independently, gated by team `tech_specialities` ignore chance.
                                let dmg_tiers = [
                                    (mt.heavy_dmg_prob, 3u8),
                                    (mt.med_dmg_prob, 2u8),
                                    (mt.light_dmg_prob, 1u8),
                                ];
                                for (prob_pct, tier) in dmg_tiers {
                                    if prob_pct == 0 || (next_rand_u15() % 100) >= u32::from(prob_pct) {
                                        continue;
                                    }
                                    let part_id = (next_rand_u15() % 8) as u8;
                                    let is_spec = team
                                        .is_some_and(|t| t.tech_specialities.contains(&part_id));
                                    if is_spec
                                        && (next_rand_u15() % 100)
                                            < u32::from(self.ai_config.tech_speciality_ignore_pct)
                                    {
                                        continue;
                                    }
                                    let slot = &mut parts[usize::from(part_id)];
                                    if *slot == 3 {
                                        // `0x005ccf8c..0x005ccfd6`: already at heavy damage (3),
                                        // durability-scaled chance to escalate to terminal (4).
                                        let terminal_chance = 60u32.saturating_sub(u32::from(car_dur) * 10);
                                        if (next_rand_u15() % 100) < terminal_chance {
                                            *slot = 4;
                                            retired_now = true;
                                            break;
                                        }
                                    } else if *slot < tier {
                                        *slot = tier;
                                    } else if *slot == tier && *slot < 3 {
                                        *slot += 1;
                                    }
                                }
                                if retired_now {
                                    self.last_stage_bulletins.push(AiStageBulletin {
                                        driver_name: entry.driver_name.clone(),
                                        stage_name: stage.stage_name.clone(),
                                        section: SEC_LABELS[sec],
                                        kind: AiBulletinKind::MechanicalFailure,
                                        time_loss_s: 0.0,
                                        retired: true,
                                        headline: format!(
                                            "{} RETIRED (MECHANICAL) IN {} SECTOR",
                                            entry.driver_name, SEC_LABELS[sec]
                                        ),
                                    });
                                    break;
                                }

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
                    // Clamps `margin` to `[1, 99]` (out-of-range defaults to `1`), triggers when
                    // `(rand() % 100) <= ftol(margin * inspired_chance)`, and subtracts
                    // `base_sec_par * (pct_100 * 0.01)`.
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

                    // Retail `CAICarDmgPenaltyTable` (`0x005c9d73..0x005c9dd4` + `0x005ccd70`):
                    // sum 8 per-part damage slots and penalize excess over driver technique.
                    let dmg_sum: u32 = parts.iter().map(|&p| u32::from(p)).sum();
                    let dmg_excess = dmg_sum.saturating_sub(u32::from(tech));
                    if dmg_excess > 0 {
                        sec_time += self.ai_config.damage_penalty_s(dmg_excess);
                    }

                    ai_time += sec_time.max(5.0);
                }
            }

            if parts.iter().any(|&p| p > 0) {
                self.ai_part_damage.insert(entry.driver_name.clone(), parts);
            }
            if retired_now {
                entry.retired = true;
                entry.last_stage_time_s = 0.0;
            } else {
                entry.last_stage_time_s = ai_time;
                entry.total_time_s += ai_time;
            }
        }
    }

    /// Native campaign inter-leg AI car servicing after a Service Park stage: clears/reduces carried
    /// 8-part AI damage using each team's mechanic crew count & engineering skill (native campaign
    /// maintenance heuristic; retail post-stage AI morale update is separate).
    fn apply_ai_service_park(&mut self, service_minutes: u32) {
        let base_capacity = if service_minutes >= SERVICE_OVERNIGHT_MINUTES {
            8.0f32
        } else {
            4.0f32
        };
        for entry in &mut self.standings {
            if entry.is_player || entry.retired {
                continue;
            }
            let team_bonus = self
                .ai_roster
                .drivers
                .iter()
                .position(|d| d.name == entry.driver_name)
                .and_then(|i| self.ai_roster.driver_team_and_car(i).0)
                .map_or(1.0, |t| {
                    0.65 + f32::from(t.mechanics_count.clamp(1, 6)) * 0.08
                        + f32::from(t.engineering_skill.clamp(1, 5)) * 0.06
                });
            let mut budget = (base_capacity * team_bonus).round() as u32;
            if let Some(parts) = self.ai_part_damage.get_mut(&entry.driver_name) {
                let total_dmg: u32 = parts.iter().map(|&p| u32::from(p)).sum();
                if total_dmg > 0 {
                    if total_dmg > budget {
                        entry.total_time_s += SERVICE_OVERTIME_PENALTY_PER_MIN_S;
                    }
                    // Repair highest-severity slots first within mechanic capacity budget.
                    for slot in parts.iter_mut() {
                        let d = u32::from(*slot);
                        if d == 0 || budget == 0 {
                            continue;
                        }
                        let fixed = d.min(budget);
                        *slot = (d - fixed) as u8;
                        budget -= fixed;
                    }
                }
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
            starter_health: 0.35,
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

        assert_eq!(dmg.starter_health, 1.0, "starter must repair via battery/starter pid 34/33");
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
        let mut dmg = VehicleDamageState::default();
        dmg.radiator_damage = 0.30; // tier 4 -> priority = 10 * 9 = 90 (>= 80, kept by SP_MANADV)
        dmg.turbo_damage = 0.50; // tier 3 -> priority = 6 * 8 = 48 (< 80, dropped by SP_MANADV)
        dmg.deform_zones = [0.60; 64]; // tier 3 -> priority = 6 * 2 = 12 (< 80, dropped by SP_MANADV)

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
}
