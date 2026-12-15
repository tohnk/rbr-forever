//! Stage session state machine: countdown, false-start penalty, split/finish timing, off-track
//! Call-for-Help recovery, pacenote coordination, and discrete vehicle audio events.

use std::fs;
use std::path::{Path, PathBuf};

use glam::Vec3;
use rbr_formats::btb::{BtbStage, is_btb_stage_dir};
use rbr_formats::dls::{DlsFile, DlsSphere, DlsStageMarkers};
use rbr_formats::pacenote::{PaceNoteCatalog, StagePaceNoteOverrides};
use rbr_physics::{CarInputs, VehicleState};

use crate::driveline::{DrivelineProjection, DrivelineTrack};
use crate::pacenotes::{HudPaceNote, PaceNoteScheduler};

/// Penalty seconds for rolling past the start threshold during countdown (non-Championship modes).
pub const FALSE_START_PENALTY_S: f32 = 10.0;
/// Retail Championship progressive false-start penalty table (`RBR!0x005d0810`: 1st `10 s`, 2nd `15 s`,
/// 3rd `30 s`, 4th `600 s` + exclusion `CSigEndRace` retired at `RBR!0x0057954b`).
pub const RALLY_FALSE_START_PENALTIES_S: [f32; 4] = [10.0, 15.0, 30.0, 600.0];
/// Retail `RBR!0x00576710` (`CSigOutsideAssistance`) penalty for Damage Off/Safe (`0`/`1`) or
/// Championship Novice (`season_tier == 1`).
pub const OUTSIDE_ASSISTANCE_PENALTY_SAFE_S: f32 = 10.0;
/// Retail `RBR!0x00576710` (`CSigOutsideAssistance`) penalty for Damage Reduced (`2`) or
/// Championship Pro (`season_tier == 2`).
pub const OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S: f32 = 20.0;
/// Retail `RBR!0x00576710` (`CSigOutsideAssistance`) penalty for Damage Realistic (`3`) or
/// Championship Champion (`season_tier == 3`).
pub const OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S: f32 = 35.0;
/// Default Call-for-Help / non-retirement spectator recovery penalty (`10.0 s`, Damage Off/Safe
/// or Championship Novice, `RBR!0x00576710`).
pub const CALL_FOR_HELP_PENALTY_S: f32 = OUTSIDE_ASSISTANCE_PENALTY_SAFE_S;
/// Retail `CHUD` outside-assistance charge delay (`1.0 s`, `RBR!0x00573900` -> `0x00576710`,
/// constant at `0x00795e14`): `CSigOutsideAssistance` resets `CHUD+0x270 = 0.0`, and each running
/// update advances `new_age = age + dt` and posts the tier penalty to `CHUD+0x140` (and stage
/// penalty record `0x004939f0`) whenever `new_age < 4.5 && new_age >= 1.0 && (new_age - dt) < 1.0`.
pub const OUTSIDE_ASSISTANCE_CHARGE_DELAY_S: f32 = 1.0;
/// Retail `CHUD+0x270` active outside-assistance window ceiling (`4.5 s`, `0x0073b9b0`,
/// `RBR!0x00576710`).
const OUTSIDE_ASSISTANCE_WINDOW_S: f32 = 4.5;
/// Retail Call-for-Help minimum elapsed race time gate (`2.0 s`, `0x0072ad94`, `RBR!0x0056a620`).
pub const CALL_FOR_HELP_MIN_RACE_TIME_S: f32 = 2.0;
/// Retail Call-for-Help pause-menu cooldown window (`8.5 s`, `0x00746890`, `RBR!0x00573920`).
pub const CALL_FOR_HELP_COOLDOWN_S: f32 = 8.5;
/// Retail `CHUD+0x270` inactive outside-assistance sentinel (`9999.9 s`, `0x00746a7c`,
/// `RBR!0x005772e0`).
pub(crate) const OUTSIDE_ASSISTANCE_INACTIVE_AGE_S: f32 = 9999.9;
/// Retail Call-for-Help 3D linear-speed rejection threshold (`1.5 m/s` = `5.4 km/h`,
/// `RBR!0x004e7730` / `0x0072dcdc`).
pub const CALL_FOR_HELP_MAX_SPEED_MPS: f32 = 1.5;
/// Penalty seconds per tyre replaced during a mid-stage roadside spare wheel change.
pub const SPARE_TYRE_CHANGE_PENALTY_S: f32 = 90.0;
/// Retail rally start countdown duration (`7.0 s`, `0x00738398`: `3-2-1-GO` at `3/2/1/0`,
/// motion false-start window `< 4.0 s` at `0x0072d150`).
pub const DEFAULT_COUNTDOWN_S: f32 = 7.0;
/// Retail post-finish StopControl marshal wait ceiling (`20.0 s`, `RBR!0x00573530`).
pub const STOP_CONTROL_WAIT_S: f32 = 20.0;
/// Retail rescue helicopter retirement countdown (`24.0 s`, `0x00730808`, `RBR!0x0049c170`).
pub const RESCUE_HELICOPTER_RETIRE_DELAY_S: f32 = 24.0;

/// Retail outside-assistance (`CSigOutsideAssistance`, `RBR!0x00576710`) penalty tier rule
/// shared by manual Call-for-Help (`RBR!0x004e91f0`) and non-retirement spectator recovery
/// (`RBR!0x004e8fa0` -> `0x004e8df0`).
///
/// Provenance: rbr_sse_non4gb:0x00576710, rbr_sse_non4gb:0x004e8df0, rbr_sse_non4gb:0x004e8fa0
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OutsideAssistanceRule {
    /// Non-season damage indices `0` (Off) or `1` (Safe) -> `+10 s`.
    #[default]
    DamageOffOrSafe,
    /// Non-season damage index `2` (Reduced) -> `+20 s`.
    DamageReduced,
    /// Non-season damage index `3` (Realistic) -> `+35 s`.
    DamageRealistic,
    /// Championship / Season difficulty tier (`1` Novice -> `+10 s`, `2` Pro -> `+20 s`,
    /// `3` Champion -> `+35 s`; maps `1..=3` onto retail `0..=2` at `*(0x007d6128) + 0x8e84`).
    SeasonTier(u8),
}

impl OutsideAssistanceRule {
    /// Maps retail non-season damage level (`DAT_01660850`: `0` Off, `1` Safe, `2` Reduced,
    /// `3` Realistic) to its `RBR!0x00576710` outside-assistance penalty tier.
    #[must_use]
    pub const fn from_damage_level(level: u8) -> Self {
        match level {
            0 | 1 => Self::DamageOffOrSafe,
            2 => Self::DamageReduced,
            _ => Self::DamageRealistic,
        }
    }

    /// Returns the exact retail outside-assistance time penalty in seconds (`RBR!0x00576710`).
    #[must_use]
    pub const fn penalty_s(self) -> f32 {
        match self {
            Self::DamageOffOrSafe => OUTSIDE_ASSISTANCE_PENALTY_SAFE_S,
            Self::DamageReduced => OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S,
            Self::DamageRealistic => OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S,
            Self::SeasonTier(tier) => match tier {
                0 | 1 => OUTSIDE_ASSISTANCE_PENALTY_SAFE_S,
                2 => OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S,
                _ => OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S,
            },
        }
    }

    /// Retail assistance gate (`RBR!0x005665f0` / `0x00566640`): returns `false` in Championship
    /// Champion tier (`SeasonTier(3)` == retail `rally_level >= 2`), where spectator incidents
    /// summon the rescue helicopter and retire the car instead of resetting onto the road.
    #[must_use]
    pub const fn allows_spectator_recovery(self) -> bool {
        !matches!(self, Self::SeasonTier(tier) if tier >= 3)
    }
}

/// Reason a manual Call-for-Help request was rejected (`RBR!0x0056a620`, `0x00573920`, `0x004e7730`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CallForHelpRejectReason {
    NotRunning,
    RetireArmed,
    TooEarly,
    CooldownActive,
    MovingTooFast,
    /// Car is already resetting or control-locked (`rbr_sse_non4gb:0x004e7730` reason `0`, `CCar::vfn[35]` `0x005293e0`).
    ResetInProgress,
    /// 10 m vertical ground raycast hit a `.col` triangle with `flag_low_bit15` (`0x8000`, unconditional no-CFH zone; reason `1`).
    GroundBlocked,
    /// Car is inverted (`car_up_world.z < 0.0`) over a `.col` triangle with `flag_high_bit15` (`0x8000_0000`; reason `2`).
    InvertedGroundBlocked,
}

/// Optional vertical `.col` ground raycast & car-state probe passed into
/// [`StageSession::can_call_for_help_with_ground`] (`rbr_sse_non4gb:0x004e7730`, `0x004e54a0`, `0x005293e0`, `0x005666b0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CallForHelpGroundProbe {
    /// True when `CCar::vfn[35]` (`0x005293e0`, resetting/locked) is nonzero — REJECTS with `ResetInProgress` (reason `0`).
    pub is_resetting_or_locked: bool,
    /// True when `CGameflow::0x005666b0` allows Call-for-Help anywhere (bypasses ground flags).
    pub allow_cfh_anywhere: bool,
    /// True when `car_up_world.z < 0.0` (car rolled onto roof/inverted).
    pub is_inverted: bool,
    /// `(flag_low_bit15, flag_high_bit15)` from the `±10 m` vertical ground raycast (`0x004e54a0` -> `0x004fe810`),
    /// or `None` if no ground triangle was struck within `±10 m`.
    pub hit_flags: Option<(bool, bool)>,
}

/// Retail NGP 7.5 rev 779 stopped-tick sample interval (`500 / 720 s ≈ 0.69444 s`;
/// `rbr_sse_non4gb:0x004a0320` patched at `0x004a033a` by `ngp_dll:0x100f97d4`).
pub const STOPPED_SAMPLE_INTERVAL_S: f32 = 500.0 / 720.0;
/// Retail progress threshold per sample interval (`4.0 m`; `rbr_sse_non4gb:0x0072d150`).
pub const STOPPED_PROGRESS_DELTA_M: f32 = 4.0;
/// Retail NGP 7.5 rev 779 stopped-tick threshold (`stopped_ticks > 25` => `>= 26` samples ≈ `18.06 s`;
/// `rbr_sse_non4gb:0x004e9bc8` / `0x004e9c15` / `0x005735b6` patched from `5` to `25` by `ngp_dll:0x100f9897`).
pub const STOPPED_RETIRE_TICKS_NGP: u32 = 25;
/// Minimum elapsed stage time before stopped/drivability retirement checks arm (`5.0 s`; `rbr_sse_non4gb:0x004e9b23`).
pub const STOPPED_MIN_STAGE_TIME_S: f32 = 5.0;
/// Retail `car+0x9e8` rollover / `< 3` wheels grounded duration before CFH prompt fires (`8.0 s`; `rbr_sse_non4gb:0x007316b4`).
pub const FEW_WHEELS_CFH_PROMPT_S: f32 = 8.0;

/// Outcome of a spectator-zone incident (`RBR!0x004e8fa0` vs Champion-tier `0x00579e29` / `0x0049c170`).
#[derive(Debug, Clone, PartialEq)]
pub enum SpectatorIncidentOutcome {
    /// Non-Champion recovery: reset car to nearest driveline point and arm outside-assistance penalty.
    ResetToRoad {
        pos_phys: Vec3,
        fwd_phys: Vec3,
        event: StageEvent,
    },
    /// Championship Champion tier (`SeasonTier(3)`): assistance gate shut, rescue helicopter summoned
    /// (`24.0 s` countdown -> `StageRetireReason::SpectatorIncident`).
    RescueHelicopterArmed {
        event: StageEvent,
    },
    /// Rally School (`[CGameflow] == 7`, `RBR!0x005662c0`): `CGameflow::OnRetireCar` aborts
    /// immediately before the `case 0..=4` switch without arming the `24.0 s` rescue helicopter.
    RetiredImmediately {
        event: StageEvent,
    },
}

/// Retail `RBR!0x00579df0` (`CHUD::Tick`) maximum stage time limit before auto-retirement (`0x00746828`).
pub const STAGE_TIME_LIMIT_S: f32 = 1_800.0;
/// Retail `RBR!0x00579e7e` `MSG_RETIRE_OFFSTAGE` countdown duration before auto-retirement.
pub const OFFSTAGE_RETIRE_DELAY_S: f32 = 1.0;
/// Retail `RBR!0x0057a49c` terminal-damage fade duration (`0x0072ae44`) before auto-retirement.
pub const TERMINAL_DAMAGE_RETIRE_DELAY_S: f32 = 5.0;

/// Authentic retail stage auto-retirement trigger (`RBR!0x00579df0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StageRetireReason {
    /// Elapsed stage time (including penalties) reached `1800.0 s` (`RBR!0x0057a3b9..0x0057a431`).
    TimeLimitExceeded,
    /// `MSG_RETIRE_OFFSTAGE` `1.0 s` countdown expired (`RBR!0x00573950 -> 0x00579e7e`).
    OffStage,
    /// `5.0 s` terminal engine/hydrolock damage retirement timer expired (`RBR!0x0057a49c`).
    TerminalDamage,
    /// Championship 4th jump-start exclusion (`RBR!0x0057954b` -> `CSigEndRace` retired).
    FalseStartExclusion,
    /// Championship Champion-tier spectator incident rescue helicopter retirement (`24.0 s`, `RBR!0x0049c170`).
    SpectatorIncident,
    /// Player manually selected `Retire From Stage` inside in-game Pause (`GM[2]`, `RBR!0x0056c360`).
    PlayerRetired,
}

impl StageRetireReason {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::TimeLimitExceeded => "RETIRED — TIME LIMIT (30:00)",
            Self::OffStage => "RETIRED — OFF STAGE",
            Self::TerminalDamage => "RETIRED — TERMINAL DAMAGE",
            Self::FalseStartExclusion => "RETIRED — 4TH FALSE START EXCLUSION",
            Self::SpectatorIncident => "RETIRED — SPECTATOR INCIDENT",
            Self::PlayerRetired => "RETIRED FROM STAGE",
        }
    }
}

/// Finalized stage timing summary once the car crosses the `.dls` Finish marker (`note_id = 22`)
/// or retires via an authentic retail retirement trigger (`RBR!0x00579df0`).
#[derive(Debug, Clone, PartialEq)]
pub struct StageResult {
    pub raw_time_s: f32,
    pub penalties_s: f32,
    pub total_time_s: f32,
    pub split1_s: Option<f32>,
    pub split2_s: Option<f32>,
    pub false_start: bool,
    pub resets_count: u32,
    pub impact_count: u32,
    pub tyres_changed: u32,
    pub max_speed_kmh: f32,
    /// `Some(reason)` when the stage ended via an authentic retail retirement trigger rather than
    /// crossing the finish line (`RBR!0x00579df0`).
    pub retired_reason: Option<StageRetireReason>,
}

impl StageResult {
    #[must_use]
    pub const fn is_retired(&self) -> bool {
        self.retired_reason.is_some()
    }
}

/// Lifecycle phase of a stage run.
#[derive(Debug, Clone, PartialEq)]
pub enum StagePhase {
    Countdown { remaining_s: f32 },
    Running,
    /// Post-finish marshal StopControl wait (`RBR!0x00573530` `20.0 s` + `0x00478b50` stop sphere):
    /// stage clock is frozen at `result.total_time_s` until the car stops (`<= 1 km/h`) inside
    /// `stop_control_sphere` or the `20.0 s` timer expires.
    StopControl {
        remaining_s: f32,
        result: StageResult,
    },
    Finished(StageResult),
}

/// Visual emphasis class for center-screen HUD banners.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BannerKind {
    Countdown,
    Go,
    Split,
    Finish,
    Warning,
}

/// Timed center-screen notification banner rendered by the HUD.
#[derive(Debug, Clone, PartialEq)]
pub struct StageBanner {
    pub title: String,
    pub subtitle: String,
    pub kind: BannerKind,
    pub remaining_s: f32,
}

/// Co-driver mechanical damage callout category (`Audio/Speech/Broken/<Loc>/*.ogg`,
/// `CCarDamageSpeech` `RBR!0x004ab940`, table `0x007c37e0[1..=8]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DamageSpeechKind {
    BatteryFlat = 1,
    SteeringBroke = 2,
    ProblemEngine = 3,
    LostBrakes = 4,
    WaterTemp = 5,
    SuspensionBroke = 6,
    EngineFire = 7,
    GearboxBroke = 8,
}

impl DamageSpeechKind {
    /// All 8 retail damage callout kinds in `RBR!0x007c37e0[1..=8]` order.
    pub const ALL: [Self; 8] = [
        Self::BatteryFlat,
        Self::SteeringBroke,
        Self::ProblemEngine,
        Self::LostBrakes,
        Self::WaterTemp,
        Self::SuspensionBroke,
        Self::EngineFire,
        Self::GearboxBroke,
    ];

    /// Per-stage once-only bitmask bit (`1 << id`, `RBR!0x004ab976`).
    #[inline]
    #[must_use]
    pub const fn bit(self) -> u16 {
        1u16 << (self as u8)
    }

    /// Exact retail filename stem under `Audio/Speech/Broken/<Loc>/<stem>.ogg`.
    #[inline]
    #[must_use]
    pub const fn clip_stem(self) -> &'static str {
        match self {
            Self::BatteryFlat => "batterys_flat",
            Self::SteeringBroke => "steering_broke",
            Self::ProblemEngine => "problem_engine",
            Self::LostBrakes => "wv_lost_brakes",
            Self::WaterTemp => "water_temp",
            Self::SuspensionBroke => "sus_broke",
            Self::EngineFire => "weve_got_fire",
            Self::GearboxBroke => "gearbox_broke",
        }
    }

    /// Zero-based dense array index (`0..8`).
    #[inline]
    #[must_use]
    pub const fn index(self) -> usize {
        (self as usize) - 1
    }
}

/// Co-driver rally incident / safety speech category (`Audio/RallyIncident/<Loc>/snd_chopper.wav`
/// & `Audio/Incident/{sendheli,w_way1,w_way2}.ogg`, `CRallyIncidentSnd` `RBR!0x004b7d10`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IncidentSpeechKind {
    /// Spectator zone hit emergency chopper callout (`snd_chopper.wav`).
    SpectatorChopper,
    /// Sustained driving opposite the stage driveline (`w_way1.ogg` / `w_way2.ogg`).
    WrongWay,
    /// Terminal crash / off-stage retirement emergency dispatch (`sendheli.ogg`).
    SendHeli,
}

/// Discrete gameplay and mechanical events emitted each update step for audio & logging.
#[derive(Debug, Clone, PartialEq)]
pub enum StageEvent {
    /// Start beep: `3`, `2`, `1`, or `0` (`GO!`).
    CountdownBeep(u8),
    FalseStart {
        penalty_s: f32,
    },
    SplitCrossed {
        split_index: u8,
        time_s: f32,
    },
    StageFinished {
        total_time_s: f32,
    },
    CallForHelpReset {
        penalty_s: f32,
    },
    /// Deferred retail `0.5 s` behind-black-screen car reset during outside assistance
    /// (`RBR!0x004e8df0` `car+0x15e4 = 0.5`).
    OutsideAssistanceCarReset {
        pos_phys: Vec3,
        fwd_phys: Vec3,
    },
    /// Retail `CSigInitSpectatorFlipAnimation(flip_mode, is_end=0)` (`RBR!0x00575ce0` at `age = 1.0 s`):
    /// spawns 3 regional spectators + switches to Mode-13 camera for `1.0..4.5 s`.
    SpectatorFlipStart {
        flip_mode: u8,
        pos_phys: Vec3,
        fwd_phys: Vec3,
    },
    /// Retail `CSigInitSpectatorFlipAnimation(flip_mode, is_end=1)` (`RBR!0x00575ce0` at `age = 4.5 s`):
    /// hides car-flip spectators and restores saved camera mode.
    SpectatorFlipEnd,
    SpareTyreChanged {
        tyres_changed: u8,
        penalty_s: f32,
    },
    PaceNoteAudio {
        label: String,
        clips: Vec<PathBuf>,
    },
    /// Once-per-stage co-driver mechanical damage warning (`Audio/Speech/Broken/<Loc>/*.ogg`).
    DamageSpeech(DamageSpeechKind),
    /// Co-driver rally incident callout (`snd_chopper.wav`, `w_way1/2.ogg`, `sendheli.ogg`).
    IncidentSpeech(IncidentSpeechKind),
    /// Heavy collision vocal reaction (`[IMPACT::SPEECH]` `ugh.wav`/`ughhard.wav`, `>= 8000 N·s`
    /// `RBR!0x004b29d7`, gated to interior camera in `rbr-audio`).
    ImpactReaction {
        intensity: f32,
    },
    GearChanged {
        old_gear: usize,
        new_gear: usize,
    },
    TurboBlowOff {
        intensity: f32,
    },
    ExhaustBackfire {
        intensity: f32,
    },
    ChassisImpact {
        intensity: f32,
    },
    /// Suspension bump-stop / strut impact (`[CAR::SUSPENSION]` `Sus1..4` & ranged bump,
    /// `RBR!0x004ae260` / `0x004d77c0`, per-wheel `wheel_idx` in `0..=3`).
    SuspensionHit {
        wheel_idx: u8,
        intensity: f32,
    },
}

/// Complete live stage gameplay state for a single rally run.
#[derive(Debug, Clone)]
pub struct StageSession {
    pub stage_name: String,
    pub stage_index: i32,
    /// Resolved `Cars/Cars.ini` slot index (`0..=7`) emitted as NGP `car_.index_` (`NGP!0x100ccf70`).
    pub car_index: i32,
    /// Retail `RBR!0x00566640` outside-assistance permission flag: when `true`, getting stuck in
    /// `> 0.5 m` water for `>= 1.0 s` triggers an outside-assistance reset (`0x004e9b5d..0x004e9b9d`)
    /// instead of retiring immediately with `TerminalDamage`.
    pub mode_allows_outside_assistance: bool,
    /// Saved deterministic stage-start RNG seed (`RBR!0x00567811..0x005678a0`, `[+0x1783c]`):
    /// captured on fresh stage start and restored on stage restart so stochastic damage/misfire
    /// rolls replay deterministically across restarts.
    pub stage_start_rng_seed: u32,
    /// Retail `RBR!0x00576710` outside-assistance penalty tier for Call-for-Help / spectator recovery.
    pub assistance_rule: OutsideAssistanceRule,
    pub driveline: DrivelineTrack,
    pub markers: DlsStageMarkers,
    pub pacenotes: PaceNoteScheduler,
    pub phase: StagePhase,
    pub race_time_s: f32,
    pub penalties_s: f32,
    /// Retail single-`f32` `CHUD+0x140` combined stage clock + penalties accumulator
    /// (`rbr_sse_non4gb:0x0048260d -> 0x00576710 -> 0x00573d90`, `DEF-S4-2`).
    hud_clock_s: f32,
    /// Last internally synchronized `race_time_s.to_bits()` / `penalties_s.to_bits()` so direct
    /// public field mutations transparently re-anchor `hud_clock_s`.
    synced_race_time_bits: u32,
    synced_penalties_bits: u32,
    pub false_start: bool,
    pub split1_s: Option<f32>,
    pub split2_s: Option<f32>,
    pub resets_count: u32,
    pub impact_count: u32,
    pub tyres_changed: u32,
    pub max_speed_kmh: f32,
    pub banner: Option<StageBanner>,
    pub projection: DrivelineProjection,
    pub total_steps: u32,
    start_pos_phys: Vec3,
    prev_car_pos_phys: Vec3,
    start_dist_m: f32,
    last_beep_sent: Option<u8>,
    prev_gear_idx: usize,
    prev_throttle: f32,
    prev_vel_phys: Vec3,
    bov_cooldown_s: f32,
    backfire_cooldown_s: f32,
    overrun_fallback_cooldown_s: f32,
    impact_cooldown_s: f32,
    suspension_hit_cooldown_s: f32,
    impact_speech_cooldown_s: f32,
    /// Per-stage once-only damage callout bitmask (`CCarDamageSpeech+0x50`, `RBR!0x004ab976`).
    spoken_damage_mask: u16,
    wrong_way_timer_s: f32,
    wrong_way_cooldown_s: f32,
    /// True when loaded from a BTB / `rbr_rx.dll` stage directory (`rbr_rx.dll!0x1000d870` &
    /// `0x1000d8b0` suppress retail wrong-way & off-stage HUD warning timers on BTB stages).
    pub is_btb_stage: bool,
    /// True when `PaceNote.ini [SETTINGS] noWrongWay = 1` (`PaceNote.dll!0x10079fe0`), suppressing
    /// the retail wrong-way HUD warning & callout on every stage.
    pub no_wrong_way: bool,
    /// Immediate retail `CHUD+0x150` wrong-way indicator (`RBR!0x0057969d..0x00579775`, `RG-14`):
    /// `speed > 3.0 m/s && dot(vel, tangent) < 0.0 && dot(car_rear, tangent) > 0.0`.
    pub wrong_way_active: bool,
    /// Active `MSG_RETIRE_OFFSTAGE` countdown remaining in seconds (`RBR!0x00579e7e`).
    offstage_retire_countdown_s: Option<f32>,
    /// Active Champion-tier / fatal-damage rescue helicopter retirement countdown (`24.0 s`, `RBR!0x0049c170`).
    rescue_heli_retire_countdown_s: Option<f32>,
    /// Pending [`StageRetireReason`] emitted when `rescue_heli_retire_countdown_s` expires
    /// (`SpectatorIncident` for `case 3`, `TerminalDamage` for `case 1` `DangerousAcceleration`).
    rescue_heli_retire_reason: StageRetireReason,
    /// Accumulated seconds spent with terminal engine/hydrolock failure (kept for snapshot compat).
    terminal_damage_timer_s: f32,
    /// Retail `car+0x9ec` deep-water immersion timer (`RBR!0x004ea3ba`: accumulates `dt` while
    /// `water_depth_m > 0.5 m`, else resets `0.0`; triggers retirement at `stopped_ticks >= 1 && >= 1.0 s`).
    pub water_stuck_timer_s: f32,
    /// Retail `rbr_car_stopped_tick_counter` (`0x004a0320` + NGP `500/720 s`) sample accumulator.
    stopped_sample_accum_s: f32,
    /// Driveline progress distance (m) captured at the previous stopped-tick sample.
    stopped_prev_dist_m: f32,
    /// Consecutive stopped sample ticks where `|dist - prev_dist| < 4.0 m` (`0x004a0320`).
    pub stopped_ticks: u32,
    /// Retail `CHUD+0x138 = 4` stopped/inverted Call-for-Help prompt indicator (`0x004e9c02`).
    pub cfh_prompt_active: bool,
    /// Latest live `.col` ±10 m vertical ground probe (`RBR!0x004e7730` / `0x004e54a0`) used to
    /// suppress `cfh_prompt_active` over bit-15 no-CFH water/bridge/cliff zones.
    last_cfh_ground_probe: Option<CallForHelpGroundProbe>,
    /// Retail `CHUD+0x270` outside-assistance timer (`0.0` on signal, `9999.9` inactive;
    /// `RBR!0x005772e0` / `0x00573900` / `0x00576710`).
    outside_assistance_age_s: f32,
    /// Retail `car+0x9e8` rollover timer (`RBR!0x004e5cb9`: integrates `dt` while `< 3` wheels
    /// grounded, resets to `0.0` when `>= 3` wheels grounded).
    pub rollover_timer_s: f32,
    /// Active retail car-flip mode (`1` = rollover, `2` = roadside push right, `3` = push left;
    /// `RBR!0x004e8e36..0x004e8e87`).
    pub outside_assistance_flip_mode: Option<u8>,
    /// Retail `CHUD::UpdateOutsideAssistance` screen black-fade alpha (`0.0..=1.0`, `RBR!0x00576710`).
    pub outside_assistance_fade_alpha: f32,
    /// `true` while retail car-flip spectators & Mode-13 camera are active (`1.0 <= age < 4.5 s`).
    pub outside_assistance_flip_active: bool,
    /// Remaining car control lockout seconds (`4.0 s` on CFH/spectator recovery `0x004e8df0`,
    /// `30.0 s` on Champion-tier Rescue Helicopter `0x004e8fe7`).
    pub control_lock_remaining_s: f32,
    /// Elapsed Rescue Helicopter cinematic time in seconds (`0.0..24.0 s`, `RBR!0x0049c170`).
    pub rescue_heli_elapsed_s: f32,
    /// Rescue Helicopter fade-in/out black overlay alpha (`0.5 s` ramps, `RBR!0x0049c1c0`).
    pub rescue_heli_fade_alpha: f32,
    /// Deterministically seeded Rescue Helicopter spawn yaw in radians (`RBR!0x0049bc90`).
    pub rescue_heli_yaw_rad: f32,
    /// Observer Mode-8 driveline offset direction (`+1.0` or `-1.0`, `30 m` from car staying
    /// `> 200 m` from stage ends per `RBR!0x0049bc90`).
    pub rescue_heli_cam_dir: f32,
    /// Cached driveline anchor position `(pos_phys, fwd_phys)` for active outside-assistance reset.
    outside_assistance_reset_target: Option<(Vec3, Vec3)>,
    outside_assistance_reset_dispatched: bool,
    outside_assistance_flip_started: bool,
    /// Last car local right axis in RH Z-up physics space (for `flip_mode 2/3` side test).
    last_car_forward_phys: Vec3,
    /// True during Championship rally runs so progressive false-start penalties `[10, 15, 30, 600]`
    /// and 4th false-start exclusion apply (`RBR!0x005d0810`, `0x0057954b`).
    pub is_championship_rally: bool,
    /// True during Rally School lessons (`[CGameflow] == 7`, `RBR!0x005662c0`): `OnRetireCar`
    /// aborts immediately (`0x00566314`) instead of running Rescue Helicopter / `1.0 s` OffStage countdowns.
    pub is_rally_school: bool,
    /// Tracks whether the Rally School `.dls` `Start (21)` driveline trigger (`RBR!0x004785d9..0x004785f7`)
    /// has fired (`[CHUD+0x144] = 0`). While `is_rally_school && !rally_school_start_triggered`,
    /// `CHUD::UpdateTimer` (`0x00573ea3`) leaves `race_time_s` / `hud_clock_s` paused (`R1-A4-1`).
    pub rally_school_start_triggered: bool,
    /// `true` when the stage has an authored `.dls` `Start (21)` trigger (or synthetic/BTB markers);
    /// `false` on `.dls` files omitting `Start (21)` such as Rally School `B6` (`track-79_M.dls`,
    /// `RBR!0x00478594` keeps `[CHUD+0x144]` paused at `0.0 s`; `A4-O3-1`).
    pub has_authored_start_marker: bool,
    /// Unpaused running-phase elapsed time (`CGameTimer` `[0x1659b70]+0x40`, `RBR!0x004a0290`),
    /// independent of Rally School `[CHUD+0x144]` HUD timer pause (`0x004e9b1e` 5.0 s retirement guard).
    stage_elapsed_s: f32,
    /// Prior jump-start count carried into this Championship stage (`0..=3`, `RBR!0x005d07a0`).
    pub rally_false_starts_prior: u32,
    /// Authored `.dls` Section-8 marshal StopControl sphere (`RBR!0x0047a419` / `0x00478b50`).
    pub stop_control_sphere: Option<DlsSphere>,
    /// When `true` and `stop_control_sphere.is_some()`, crossing `finish_m` enters
    /// [`StagePhase::StopControl`] (`20.0 s` wait or stop in sphere, `RBR!0x00573530`); disabled
    /// automatically for Rally School (`RBR!0x00565e80`).
    pub stop_control_enabled: bool,
    skip_countdown: bool,
}

impl StageSession {
    /// Loads driveline, `.dls` / `pacenotes.ini` stage markers & callout notes, and `Plugins/PaceNote/`
    /// voice catalog for either a classic stage stem or a BTB/RX stage directory.
    #[must_use]
    pub fn load_for_stage(
        game_root: &Path,
        stage_base: &Path,
        start_pos_phys: Vec3,
        skip_countdown: bool,
    ) -> Self {
        Self::load_for_stage_with_pacenotes(
            game_root,
            stage_base,
            start_pos_phys,
            skip_countdown,
            None,
            None,
            crate::pacenotes::DEFAULT_CALLOUT_LEAD_S,
        )
    }

    /// Loads stage session with explicit RSF `Plugins/PaceNote/` voice pack, style, and callout
    /// lead-time overrides (`ReadMe.PaceNote.txt`, `RBR!0x004783b0`).
    #[must_use]
    pub fn load_for_stage_with_pacenotes(
        game_root: &Path,
        stage_base: &Path,
        start_pos_phys: Vec3,
        skip_countdown: bool,
        voice_pack: Option<&str>,
        pacenote_style: Option<&str>,
        callout_lead_s: f32,
    ) -> Self {
        if is_btb_stage_dir(stage_base)
            && let Ok(btb) = BtbStage::load_metadata(stage_base)
        {
            let driveline = DrivelineTrack::load_for_stage(stage_base);
            let init_dist = driveline.samples().first().map_or(0.0, |s| s.distance_m);
            let initial_proj = driveline.project_first_pass(start_pos_phys, init_dist);
            let markers = btb
                .stage_markers
                .unwrap_or_else(|| synth_markers(&driveline, initial_proj.distance_m));
            let catalog =
                PaceNoteCatalog::load_with_options(game_root, voice_pack, pacenote_style);
            let mut pacenotes = PaceNoteScheduler::new(btb.callout_notes, catalog);
            pacenotes.set_control_notes(btb.control_notes);
            pacenotes.set_callout_lead_s(callout_lead_s);
            let mut sess = Self::from_parts(
                btb.info.name,
                41, // Classic rbr_rx BTB map slot
                driveline,
                markers,
                pacenotes,
                start_pos_phys,
                skip_countdown,
            );
            sess.is_btb_stage = true;
            return sess;
        }

        let stage_name = stage_base
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("stage")
            .to_string();
        let stage_index = parse_stage_index(&stage_name);

        let driveline = DrivelineTrack::load_for_stage(stage_base);
        let init_dist = driveline.samples().first().map_or(0.0, |s| s.distance_m);
        let initial_proj = driveline.project_first_pass(start_pos_phys, init_dist);

        let dls_opt = fs::read(stage_base.with_extension("dls"))
            .ok()
            .and_then(|b| DlsFile::parse(&b).ok());

        let (markers, has_authored_start, callout_notes, control_notes, stop_control_sphere) =
            if let Some(dls) = &dls_opt {
                // Retail `RBR!0x00476180`, `0x004761d0 -> 0x0050ad40`, `0x00476620` (`A1-O3-4`/`A4-O3-1`):
                // resolve Start (21), Finish (22 -> driveline total length), and Split (23) independently
                // instead of falling back to `synth_markers` when `Finish (22)` is omitted.
                let fallback_fin = {
                    let len = driveline.total_length_m();
                    (len.is_finite() && len > 0.0).then_some(len)
                };
                let m = dls
                    .stage_markers_with_fallback(fallback_fin)
                    .unwrap_or_else(|| synth_markers(&driveline, initial_proj.distance_m));
                (
                    m,
                    dls.start_marker_m().is_some(),
                    dls.callout_notes_for_runtime(),
                    dls.callout_control_notes(),
                    dls.stop_control_sphere,
                )
            } else {
                (
                    synth_markers(&driveline, initial_proj.distance_m),
                    true,
                    Vec::new(),
                    Vec::new(),
                    None,
                )
            };

        let catalog = PaceNoteCatalog::load_with_options(game_root, voice_pack, pacenote_style);
        let mut pacenotes = PaceNoteScheduler::new(callout_notes, catalog);
        pacenotes.set_control_notes(control_notes);
        pacenotes.set_callout_lead_s(callout_lead_s);

        let mut sess = Self::from_parts(
            stage_name,
            stage_index,
            driveline,
            markers,
            pacenotes,
            start_pos_phys,
            skip_countdown,
        );
        sess.has_authored_start_marker = has_authored_start;
        sess.stop_control_sphere = stop_control_sphere;
        sess
    }

    /// Constructs a `StageSession` directly from parsed components (also convenient for unit tests).
    #[must_use]
    pub fn from_parts(
        stage_name: String,
        stage_index: i32,
        driveline: DrivelineTrack,
        markers: DlsStageMarkers,
        mut pacenotes: PaceNoteScheduler,
        start_pos_phys: Vec3,
        skip_countdown: bool,
    ) -> Self {
        let projection = driveline.project_near_distance(start_pos_phys, markers.start_m, 80.0);
        let start_dist_m = if (projection.distance_m - markers.start_m).abs() < 150.0 {
            projection.distance_m
        } else {
            markers.start_m
        };
        pacenotes.seek_to_distance(start_dist_m);

        let (phase, banner) = if skip_countdown {
            (StagePhase::Running, None)
        } else {
            (
                StagePhase::Countdown {
                    remaining_s: DEFAULT_COUNTDOWN_S,
                },
                Some(StageBanner {
                    title: "READY".to_string(),
                    subtitle: "HOLD BRAKE / HANDBRAKE".to_string(),
                    kind: BannerKind::Countdown,
                    remaining_s: 1.5,
                }),
            )
        };

        let no_wrong_way = pacenotes.catalog().ini_settings.no_wrong_way;
        Self {
            stage_name,
            stage_index,
            car_index: 0,
            mode_allows_outside_assistance: true,
            stage_start_rng_seed: 1,
            assistance_rule: OutsideAssistanceRule::default(),
            driveline,
            markers,
            pacenotes,
            phase,
            race_time_s: 0.0,
            penalties_s: 0.0,
            hud_clock_s: 0.0,
            synced_race_time_bits: 0.0f32.to_bits(),
            synced_penalties_bits: 0.0f32.to_bits(),
            false_start: false,
            split1_s: None,
            split2_s: None,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            max_speed_kmh: 0.0,
            banner,
            projection,
            total_steps: 0,
            start_pos_phys,
            prev_car_pos_phys: start_pos_phys,
            start_dist_m,
            last_beep_sent: None,
            // Retail `CDriveState::ctor` (`RBR!0x005057f8`) spawns in Neutral (`1`), not 1st (`2`).
            prev_gear_idx: 1,
            prev_throttle: 0.0,
            prev_vel_phys: Vec3::ZERO,
            bov_cooldown_s: 0.0,
            backfire_cooldown_s: 0.0,
            overrun_fallback_cooldown_s: 0.0,
            impact_cooldown_s: 0.0,
            suspension_hit_cooldown_s: 0.0,
            impact_speech_cooldown_s: 0.0,
            spoken_damage_mask: 0,
            wrong_way_timer_s: 0.0,
            wrong_way_cooldown_s: 0.0,
            is_btb_stage: false,
            no_wrong_way,
            wrong_way_active: false,
            offstage_retire_countdown_s: None,
            rescue_heli_retire_countdown_s: None,
            rescue_heli_retire_reason: StageRetireReason::SpectatorIncident,
            terminal_damage_timer_s: 0.0,
            water_stuck_timer_s: 0.0,
            stopped_sample_accum_s: 0.0,
            stopped_prev_dist_m: start_dist_m,
            stopped_ticks: 0,
            cfh_prompt_active: false,
            last_cfh_ground_probe: None,
            outside_assistance_age_s: OUTSIDE_ASSISTANCE_INACTIVE_AGE_S,
            rollover_timer_s: 0.0,
            outside_assistance_flip_mode: None,
            outside_assistance_fade_alpha: 0.0,
            outside_assistance_flip_active: false,
            control_lock_remaining_s: 0.0,
            rescue_heli_elapsed_s: 0.0,
            rescue_heli_fade_alpha: 0.0,
            rescue_heli_yaw_rad: 0.0,
            rescue_heli_cam_dir: 1.0,
            outside_assistance_reset_target: None,
            outside_assistance_reset_dispatched: true,
            outside_assistance_flip_started: false,
            last_car_forward_phys: Vec3::NEG_Y,
            is_championship_rally: false,
            is_rally_school: false,
            rally_school_start_triggered: false,
            has_authored_start_marker: true,
            stage_elapsed_s: 0.0,
            rally_false_starts_prior: 0,
            stop_control_sphere: None,
            stop_control_enabled: false,
            skip_countdown,
        }
    }

    /// Applies saved per-stage custom pacenote overrides to the live scheduler while preserving
    /// stage timing markers (`Start`/`Split`/`Finish`/`Stop`) and the immutable stage default list.
    pub fn apply_pacenote_overrides(&mut self, overrides: &StagePaceNoteOverrides) {
        self.pacenotes
            .replace_notes(overrides.notes.clone(), self.start_dist_m);
        if !overrides.control_notes.is_empty() {
            self.pacenotes
                .set_control_notes(overrides.control_notes.clone());
        }
    }

    fn clear_outside_assistance_and_cinematics(&mut self) {
        self.outside_assistance_age_s = OUTSIDE_ASSISTANCE_INACTIVE_AGE_S;
        self.rollover_timer_s = 0.0;
        self.outside_assistance_flip_mode = None;
        self.outside_assistance_fade_alpha = 0.0;
        self.outside_assistance_flip_active = false;
        self.control_lock_remaining_s = 0.0;
        self.rescue_heli_elapsed_s = 0.0;
        self.rescue_heli_fade_alpha = 0.0;
        self.outside_assistance_reset_target = None;
        self.outside_assistance_reset_dispatched = true;
        self.outside_assistance_flip_started = false;
        self.offstage_retire_countdown_s = None;
        self.rescue_heli_retire_countdown_s = None;
        self.terminal_damage_timer_s = 0.0;
        self.water_stuck_timer_s = 0.0;
        self.stopped_sample_accum_s = 0.0;
        self.stopped_prev_dist_m = self.projection.distance_m;
        self.stopped_ticks = 0;
        self.cfh_prompt_active = false;
        self.last_cfh_ground_probe = None;
    }

    /// Resets the stage run cleanly back to the start line (used on `R` full restart).
    pub fn reset(&mut self) {
        self.projection =
            self.driveline
                .project_near_distance(self.start_pos_phys, self.markers.start_m, 80.0);
        self.prev_car_pos_phys = self.start_pos_phys;
        self.pacenotes.seek_to_distance(self.start_dist_m);
        self.total_steps = 0;
        self.race_time_s = 0.0;
        self.penalties_s = 0.0;
        self.hud_clock_s = 0.0;
        self.record_clock_sync();
        self.false_start = false;
        self.split1_s = None;
        self.split2_s = None;
        self.resets_count = 0;
        self.impact_count = 0;
        self.tyres_changed = 0;
        self.max_speed_kmh = 0.0;
        self.last_beep_sent = None;
        self.prev_gear_idx = 1;
        self.prev_throttle = 0.0;
        self.prev_vel_phys = Vec3::ZERO;
        self.bov_cooldown_s = 0.0;
        self.backfire_cooldown_s = 0.0;
        self.overrun_fallback_cooldown_s = 0.0;
        self.impact_cooldown_s = 0.0;
        self.suspension_hit_cooldown_s = 0.0;
        self.impact_speech_cooldown_s = 0.0;
        self.spoken_damage_mask = 0;
        self.wrong_way_timer_s = 0.0;
        self.wrong_way_cooldown_s = 0.0;
        self.wrong_way_active = false;
        self.clear_outside_assistance_and_cinematics();

        // Exact `RBR!0x00566240`, `0x00577357`, `0x00569866`, `0x00578e08..0x00578e16` (`A4-O2-3`,
        // `R1-A4-1`): Rally School (`[ecx] == 7`) skips the READY countdown & false-start penalty,
        // while keeping `[CHUD+0x144] = 1` (clock paused) until crossing the `.dls` `Start (21)` trigger.
        self.rally_school_start_triggered = false;
        self.stage_elapsed_s = 0.0;
        if self.skip_countdown || self.is_rally_school {
            self.phase = StagePhase::Running;
            self.banner = None;
        } else {
            self.phase = StagePhase::Countdown {
                remaining_s: DEFAULT_COUNTDOWN_S,
            };
            self.banner = Some(StageBanner {
                title: "READY".to_string(),
                subtitle: "HOLD BRAKE / HANDBRAKE".to_string(),
                kind: BannerKind::Countdown,
                remaining_s: 1.5,
            });
        }
    }

    /// Total elapsed stage length in meters (`finish_m - start_dist_m`).
    #[must_use]
    pub fn stage_length_m(&self) -> f32 {
        (self.markers.finish_m - self.start_dist_m).max(1.0)
    }

    /// Normalized stage completion in `0.0..=1.0`.
    #[must_use]
    pub fn progress_01(&self) -> f32 {
        ((self.projection.distance_m - self.start_dist_m) / self.stage_length_m()).clamp(0.0, 1.0)
    }

    /// Remaining distance to the finish line in meters.
    #[must_use]
    pub fn distance_to_finish_m(&self) -> f32 {
        (self.markers.finish_m - self.projection.distance_m).max(0.0)
    }

    #[inline]
    fn is_clock_externally_mutated(&self) -> bool {
        self.race_time_s.to_bits() != self.synced_race_time_bits
            || self.penalties_s.to_bits() != self.synced_penalties_bits
    }

    #[inline]
    fn record_clock_sync(&mut self) {
        self.synced_race_time_bits = self.race_time_s.to_bits();
        self.synced_penalties_bits = self.penalties_s.to_bits();
    }

    #[inline]
    fn sync_clocks_before_write(&mut self) {
        if self.is_clock_externally_mutated() {
            self.hud_clock_s = self.race_time_s + self.penalties_s;
            self.record_clock_sync();
        }
    }

    /// Total time including penalties using retail single-`f32` `CHUD+0x140` accumulation (`DEF-S4-2`).
    #[must_use]
    pub fn total_time_s(&self) -> f32 {
        if self.is_clock_externally_mutated() {
            self.race_time_s + self.penalties_s
        } else {
            self.hud_clock_s
        }
    }

    /// Active pacenote for HUD display (falls back to peeking the very first upcoming note while
    /// sitting on the start line so the co-driver card is immediately informative).
    #[must_use]
    pub fn display_pacenote(&self) -> Option<HudPaceNote> {
        if let Some(active) = self.pacenotes.active_note() {
            return Some(active.clone());
        }
        let peek = self.pacenotes.peek_next(self.projection.distance_m)?;
        if peek.distance_ahead_m <= 160.0 {
            Some(peek)
        } else {
            None
        }
    }

    /// True when the car has drifted significantly off the road centerline (`> 14 m`).
    #[must_use]
    pub fn is_off_track(&self) -> bool {
        self.projection.lateral_offset_m > 14.0
    }

    /// Sets the `Cars/Cars.ini` slot index emitted in NGP UDP telemetry (`car_.index_`,
    /// `NGP!0x100ccf70`). Preserved across [`Self::reset`].
    pub fn set_car_index(&mut self, car_index: i32) {
        self.car_index = car_index;
    }

    /// Configures the retail `RBR!0x00576710`, `0x005665f0`, and `0x00566640` outside-assistance
    /// tier for Call-for-Help, spectator recovery, and water-stuck recovery (`A4-O4-4`).
    /// Preserved across [`Self::reset`].
    pub fn set_outside_assistance_rule(&mut self, rule: OutsideAssistanceRule) {
        self.assistance_rule = rule;
        self.mode_allows_outside_assistance = rule.allows_spectator_recovery();
    }

    /// Captures a fresh stage-start RNG seed (`is_restart == false`) or returns the previously
    /// saved seed on stage restart (`is_restart == true`) (`RBR!0x00567811..0x005678a0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00567640
    pub fn capture_or_restore_restart_rng_seed(&mut self, is_restart: bool, fresh_seed: u32) -> u32 {
        if !is_restart || self.stage_start_rng_seed == 0 {
            self.stage_start_rng_seed = fresh_seed.max(1);
        }
        self.stage_start_rng_seed
    }

    /// Configures Championship progressive false-start tracking (`RBR!0x005d0810`: `[10, 15, 30, 600]`,
    /// 4th excludes). Preserved across [`Self::reset`].
    pub fn set_championship_false_starts(&mut self, is_championship: bool, prior_false_starts: u32) {
        self.is_championship_rally = is_championship;
        self.rally_false_starts_prior = prior_false_starts;
    }

    /// Enables or disables the post-finish retail StopControl marshal wait (`RBR!0x00573530`
    /// `20.0 s` + `0x00478b50` stop sphere). Preserved across [`Self::reset`].
    pub fn set_stop_control_enabled(&mut self, enabled: bool) {
        self.stop_control_enabled = enabled;
    }

    /// Configures an explicit post-finish StopControl marshal sphere and enables StopControl wait.
    pub fn set_stop_control_sphere(&mut self, sphere: Option<DlsSphere>, enabled: bool) {
        self.stop_control_sphere = sphere;
        self.stop_control_enabled = enabled;
    }

    /// True while either `MSG_RETIRE_OFFSTAGE` (`1.0 s`) or Champion-tier rescue helicopter
    /// (`24.0 s`) retirement countdown is armed (`RBR!0x0049bea0`, `0x0056a620`).
    #[must_use]
    pub const fn is_retire_armed(&self) -> bool {
        self.offstage_retire_countdown_s.is_some() || self.rescue_heli_retire_countdown_s.is_some()
    }

    /// Active outside-assistance penalty in seconds (`10` / `20` / `35 s`, `RBR!0x00576710`).
    #[must_use]
    pub const fn outside_assistance_penalty_s(&self) -> f32 {
        self.assistance_rule.penalty_s()
    }

    /// Elapsed seconds since the most recent uncharged outside-assistance recovery signal
    /// (`CHUD+0x270`, `RBR!0x00573900` -> `0x00576710`), or `None` once `age >= 1.0 s` or idle.
    #[must_use]
    pub fn pending_outside_assistance_age_s(&self) -> Option<f32> {
        (self.outside_assistance_age_s < OUTSIDE_ASSISTANCE_CHARGE_DELAY_S)
            .then_some(self.outside_assistance_age_s)
    }

    /// Checks all retail Call-for-Help gates (`RBR!0x0056a620`, `0x00573920`, `0x004e7730`) without a
    /// live `.col` ground raycast probe (delegates to [`Self::can_call_for_help_with_ground`] with
    /// `ground = None`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0056a620, rbr_sse_non4gb:0x00573920, rbr_sse_non4gb:0x004e7730
    /// Updates the latest `.col` vertical ground contact probe (`RBR!0x004e7730` / `0x004e54a0`)
    /// so `StageSession::update` suppresses `cfh_prompt_active` over bit-15 no-CFH zones.
    pub fn set_cfh_ground_probe(&mut self, probe: Option<CallForHelpGroundProbe>) {
        self.last_cfh_ground_probe = probe;
    }

    pub fn can_call_for_help(&self, linear_vel_phys: Vec3) -> Result<(), CallForHelpRejectReason> {
        self.can_call_for_help_with_ground(linear_vel_phys, None)
    }

    /// Checks all retail Call-for-Help gates (`RBR!0x0056a620`, `0x00573920`, `0x004e7730`,
    /// `0x004e54a0`, `0x005293e0`, `0x005666b0`):
    /// - phase must be [`StagePhase::Running`]
    /// - no off-stage or rescue-helicopter retirement countdown armed
    /// - elapsed stage time (`total_time_s()`) `>= 2.0 s` (`0x0072ad94`)
    /// - outside-assistance cooldown timer `>= 8.5 s` (`0x00746890`)
    /// - `CCar::vfn[35]` (`is_resetting_or_locked`) must be `false` (nonzero REJECTS with `ResetInProgress`)
    /// - 3D vehicle linear speed `<= 1.5 m/s` (`0x0072dcdc`)
    /// - unless `allow_cfh_anywhere` is set, the `±10 m` vertical `.col` ground raycast must not hit
    ///   `flag_low_bit15` (`0x8000` -> `GroundBlocked`) or `is_inverted && flag_high_bit15`
    ///   (`0x8000_0000` -> `InvertedGroundBlocked`)
    ///
    /// Provenance: rbr_sse_non4gb:0x0056a620, rbr_sse_non4gb:0x00573920, rbr_sse_non4gb:0x004e7730,
    /// rbr_sse_non4gb:0x004e54a0, rbr_sse_non4gb:0x005293e0, rbr_sse_non4gb:0x005666b0
    pub fn can_call_for_help_with_ground(
        &self,
        linear_vel_phys: Vec3,
        ground: Option<CallForHelpGroundProbe>,
    ) -> Result<(), CallForHelpRejectReason> {
        if !matches!(self.phase, StagePhase::Running) {
            return Err(CallForHelpRejectReason::NotRunning);
        }
        if self.is_retire_armed() {
            return Err(CallForHelpRejectReason::RetireArmed);
        }
        if self.total_time_s() < CALL_FOR_HELP_MIN_RACE_TIME_S {
            return Err(CallForHelpRejectReason::TooEarly);
        }
        if self.outside_assistance_age_s < CALL_FOR_HELP_COOLDOWN_S {
            return Err(CallForHelpRejectReason::CooldownActive);
        }
        if let Some(probe) = ground
            && probe.is_resetting_or_locked
        {
            return Err(CallForHelpRejectReason::ResetInProgress);
        }
        let speed_mps = linear_vel_phys.length();
        if !speed_mps.is_finite() || speed_mps > CALL_FOR_HELP_MAX_SPEED_MPS {
            return Err(CallForHelpRejectReason::MovingTooFast);
        }
        if let Some(probe) = ground
            && !probe.allow_cfh_anywhere
            && let Some((low_bit15, high_bit15)) = probe.hit_flags
        {
            if low_bit15 {
                return Err(CallForHelpRejectReason::GroundBlocked);
            }
            if probe.is_inverted && high_bit15 {
                return Err(CallForHelpRejectReason::InvertedGroundBlocked);
            }
        }
        Ok(())
    }

    /// Checks retail passive CFH banner eligibility (`RBR!0x004e9af0..0x004e9c65` -> `0x004e7730`,
    /// `A4-O3-2`): gated strictly on running state, `stage_elapsed_s >= 5.0` (`CGameTimer >= 5.0`),
    /// non-retiring, and `0x004e7730` ground/speed/lock, WITHOUT manual CFH's `[CHUD+0x140] >= 2.0 s`
    /// (`TooEarly`) or `8.5 s` cooldown (`0x0056a620..0x0056a669`).
    #[must_use]
    pub fn can_show_cfh_prompt_with_ground(
        &self,
        linear_vel_phys: Vec3,
        ground: Option<CallForHelpGroundProbe>,
    ) -> bool {
        if !matches!(self.phase, StagePhase::Running)
            || self.is_retire_armed()
            || !self.stage_elapsed_s.is_finite()
            || self.stage_elapsed_s < 5.0
        {
            return false;
        }
        if let Some(probe) = ground
            && probe.is_resetting_or_locked
        {
            return false;
        }
        let speed_mps = linear_vel_phys.length();
        if !speed_mps.is_finite() || speed_mps > CALL_FOR_HELP_MAX_SPEED_MPS {
            return false;
        }
        if let Some(probe) = ground
            && !probe.allow_cfh_anywhere
            && let Some((low_bit15, high_bit15)) = probe.hit_flags
            && (low_bit15 || (probe.is_inverted && high_bit15))
        {
            return false;
        }
        true
    }

    /// Computes a Call-for-Help recovery respawn pose `(pos_phys, fwd_phys)` on the nearest
    /// driveline centerline point using the session's last observed 3D linear velocity
    /// (`self.prev_vel_phys`), applying all retail `RBR!0x0056a620` / `0x00573920` / `0x004e7730`
    /// gates and the `RBR!0x00576710` outside-assistance penalty (`10`/`20`/`35 s`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0056a620, rbr_sse_non4gb:0x004e7730, rbr_sse_non4gb:0x00576710
    pub fn trigger_call_for_help(&mut self) -> Option<(Vec3, Vec3, StageEvent)> {
        self.trigger_call_for_help_at_velocity(self.prev_vel_phys)
    }

    /// Same as [`Self::trigger_call_for_help`], checking the supplied live 3D linear velocity
    /// `linear_vel_phys` against all retail Call-for-Help gates before any state mutation.
    ///
    /// Provenance: rbr_sse_non4gb:0x0056a620, rbr_sse_non4gb:0x00573920, rbr_sse_non4gb:0x004e7730, rbr_sse_non4gb:0x00576710
    pub fn trigger_call_for_help_at_velocity(
        &mut self,
        linear_vel_phys: Vec3,
    ) -> Option<(Vec3, Vec3, StageEvent)> {
        self.trigger_call_for_help_with_ground(linear_vel_phys, None)
    }

    /// Full retail Call-for-Help trigger including the `±10 m` vertical `.col` bit-15 ground
    /// raycast gate (`rbr_sse_non4gb:0x004e7730`, `0x004e54a0`, `0x00576710`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004e7730, rbr_sse_non4gb:0x004e54a0, rbr_sse_non4gb:0x00576710
    pub fn trigger_call_for_help_with_ground(
        &mut self,
        linear_vel_phys: Vec3,
        ground: Option<CallForHelpGroundProbe>,
    ) -> Option<(Vec3, Vec3, StageEvent)> {
        self.can_call_for_help_with_ground(linear_vel_phys, ground).ok()?;
        let penalty_s = self.assistance_rule.penalty_s();
        // Retail `CHUD::OnOutsideAssistance` (`RBR!0x00573900` -> `0x00576710`): reset `CHUD+0x270`
        // to `0.0` so the penalty posts to `CHUD+0x140` (and UDP wire offset 12) when age crosses
        // `1.0 s` while running, and CFH remains locked out for `8.5 s` (`RBR!0x00573920`).
        self.outside_assistance_age_s = 0.0;
        self.resets_count += 1;

        let flip_mode = compute_outside_assistance_flip_mode(
            self.rollover_timer_s,
            self.prev_car_pos_phys,
            self.last_car_forward_phys,
            self.projection.nearest_point,
        );
        self.outside_assistance_flip_mode = Some(flip_mode);
        self.outside_assistance_fade_alpha = 0.0;
        self.outside_assistance_flip_active = false;
        self.outside_assistance_flip_started = false;
        self.control_lock_remaining_s = 4.0;

        let (pos, fwd) = self
            .driveline
            .sample_at_distance(self.projection.distance_m)
            .unwrap_or((self.projection.nearest_point, self.projection.forward_tangent));
        self.outside_assistance_reset_target = Some((pos, fwd));
        self.outside_assistance_reset_dispatched = false;

        self.projection = self
            .driveline
            .project_continuous(pos, self.projection, 10.0, 10.0);
        self.prev_car_pos_phys = pos;
        self.pacenotes.seek_to_distance(self.projection.distance_m);
        self.prev_vel_phys = Vec3::ZERO;
        self.banner = Some(StageBanner {
            title: "CALL FOR HELP".to_string(),
            subtitle: format!("+{penalty_s:.0}s PENALTY"),
            kind: BannerKind::Warning,
            remaining_s: 2.5,
        });
        Some((pos, fwd, StageEvent::CallForHelpReset { penalty_s }))
    }

    /// Handles a spectator-zone collision (`RBR!0x004e8fa0` / `0x00579e29` / `0x005665f0`):
    /// - When outside assistance is allowed (`!SeasonTier(3)`), resets the car to the nearest
    ///   driveline point and arms the active tier outside-assistance penalty (`10`/`20`/`35 s`).
    /// - In Championship Champion tier (`SeasonTier(3)`), assistance gate `RBR!0x005665f0` returns
    ///   `0`, summoning the rescue helicopter (`24.0 s` countdown -> `StageRetireReason::SpectatorIncident`)
    ///   instead of resetting the car onto the road.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e8fa0, rbr_sse_non4gb:0x005665f0, rbr_sse_non4gb:0x00579e29, rbr_sse_non4gb:0x0049c170
    pub fn handle_spectator_incident(&mut self) -> Option<SpectatorIncidentOutcome> {
        if !matches!(self.phase, StagePhase::Running) {
            return None;
        }
        if !self.assistance_rule.allows_spectator_recovery() {
            if self.is_rally_school {
                // Retail `CGameflow::OnRetireCar` (`RBR!0x005662c0 cmp [ecx], 7; je 0x566314`)
                // aborts Rally School immediately BEFORE the `case 0..=4` switch (including
                // `case 3` spectator incidents), without arming the `24.0 s` rescue helicopter.
                return self
                    .retire_now(StageRetireReason::SpectatorIncident)
                    .map(|event| SpectatorIncidentOutcome::RetiredImmediately { event });
            }
            if self.arm_rescue_helicopter_retire() {
                return Some(SpectatorIncidentOutcome::RescueHelicopterArmed {
                    event: StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli),
                });
            }
            return None;
        }
        let (pos_phys, fwd_phys, event) = self.trigger_spectator_recovery_inner()?;
        Some(SpectatorIncidentOutcome::ResetToRoad {
            pos_phys,
            fwd_phys,
            event,
        })
    }

    /// Automatic spectator-zone safety recovery (`RBR!0x004e8fa0` -> `0x004e8df0`): returns the
    /// car to the nearest driveline centerline point and arms the active retail `RBR!0x00573900`
    /// -> `0x00576710` outside-assistance penalty (`10`/`20`/`35 s`, posted when age crosses
    /// `1.0 s` while running).
    ///
    /// In Championship Champion tier (`OutsideAssistanceRule::SeasonTier(3)`), retail assistance
    /// gate `RBR!0x005665f0` shuts: this arms the `24.0 s` rescue-helicopter retirement countdown
    /// and returns `None` instead of resetting to the road.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e8fa0, rbr_sse_non4gb:0x004e8df0, rbr_sse_non4gb:0x005665f0, rbr_sse_non4gb:0x00576710
    pub fn trigger_spectator_recovery(&mut self) -> Option<(Vec3, Vec3, StageEvent)> {
        if !matches!(self.phase, StagePhase::Running) {
            return None;
        }
        if !self.assistance_rule.allows_spectator_recovery() {
            if self.is_rally_school {
                let _ = self.retire_now(StageRetireReason::SpectatorIncident);
            } else {
                self.arm_rescue_helicopter_retire();
            }
            return None;
        }
        self.trigger_spectator_recovery_inner()
    }

    fn trigger_spectator_recovery_inner(&mut self) -> Option<(Vec3, Vec3, StageEvent)> {
        let penalty_s = self.assistance_rule.penalty_s();
        self.outside_assistance_age_s = 0.0;
        self.resets_count += 1;

        let flip_mode = compute_outside_assistance_flip_mode(
            self.rollover_timer_s,
            self.prev_car_pos_phys,
            self.last_car_forward_phys,
            self.projection.nearest_point,
        );
        self.outside_assistance_flip_mode = Some(flip_mode);
        self.outside_assistance_fade_alpha = 0.0;
        self.outside_assistance_flip_active = false;
        self.outside_assistance_flip_started = false;
        self.control_lock_remaining_s = 4.0;

        let (pos, fwd) = self
            .driveline
            .sample_at_distance(self.projection.distance_m)
            .unwrap_or((self.projection.nearest_point, self.projection.forward_tangent));
        self.outside_assistance_reset_target = Some((pos, fwd));
        self.outside_assistance_reset_dispatched = false;

        self.projection = self
            .driveline
            .project_continuous(pos, self.projection, 10.0, 10.0);
        self.prev_car_pos_phys = pos;
        self.pacenotes.seek_to_distance(self.projection.distance_m);
        self.prev_vel_phys = Vec3::ZERO;
        self.banner = Some(StageBanner {
            title: "SPECTATOR ZONE".to_string(),
            subtitle: format!("+{penalty_s:.0}s PENALTY"),
            kind: BannerKind::Warning,
            remaining_s: 2.5,
        });
        Some((pos, fwd, StageEvent::CallForHelpReset { penalty_s }))
    }

    /// Records a mid-stage roadside spare-wheel change, applying `+90 s` per replaced tyre while
    /// the stage clock is running and displaying a confirmation banner.
    pub fn apply_spare_tyre_change(&mut self, tyres_changed: u8) -> StageEvent {
        self.sync_clocks_before_write();
        let count = tyres_changed.max(1);
        let penalty_s = if matches!(self.phase, StagePhase::Running) {
            let p = SPARE_TYRE_CHANGE_PENALTY_S * f32::from(count);
            self.penalties_s += p;
            self.hud_clock_s += p;
            self.record_clock_sync();
            self.tyres_changed += u32::from(count);
            p
        } else {
            0.0
        };
        let plural = if count == 1 { "TYRE" } else { "TYRES" };
        self.banner = Some(StageBanner {
            title: format!("{count} {plural} CHANGED"),
            subtitle: if penalty_s > 0.0 {
                format!("+{penalty_s:.0}S PENALTY")
            } else {
                "SPARE FITTED".to_string()
            },
            kind: BannerKind::Warning,
            remaining_s: 2.8,
        });
        StageEvent::SpareTyreChanged {
            tyres_changed: count,
            penalty_s,
        }
    }

    /// Displays a transient warning/info banner on the HUD (e.g., tyre change prerequisites or
    /// manual clutch toggle confirmation).
    pub fn show_notice(&mut self, title: impl Into<String>, subtitle: impl Into<String>, kind: BannerKind) {
        self.banner = Some(StageBanner {
            title: title.into(),
            subtitle: subtitle.into(),
            kind,
            remaining_s: 2.2,
        });
    }

    /// Updates the session's tracked gear baseline (e.g. after a Call-for-Help or spectator
    /// recovery pose reset) so the next `update()` does not emit a phantom `GearChanged` event.
    pub fn sync_gear_baseline(&mut self, gear_idx: usize) {
        self.prev_gear_idx = gear_idx;
    }

    /// Advances the stage loop by `dt` seconds given the latest vehicle state and driver inputs.
    pub fn update(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        dt: f32,
    ) -> Vec<StageEvent> {
        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };
        self.total_steps = self.total_steps.wrapping_add(1);
        self.bov_cooldown_s = (self.bov_cooldown_s - dt).max(0.0);
        self.backfire_cooldown_s = (self.backfire_cooldown_s - dt).max(0.0);
        self.overrun_fallback_cooldown_s = (self.overrun_fallback_cooldown_s - dt).max(0.0);
        self.impact_cooldown_s = (self.impact_cooldown_s - dt).max(0.0);
        self.suspension_hit_cooldown_s = (self.suspension_hit_cooldown_s - dt).max(0.0);
        self.impact_speech_cooldown_s = (self.impact_speech_cooldown_s - dt).max(0.0);
        self.wrong_way_cooldown_s = (self.wrong_way_cooldown_s - dt).max(0.0);

        // Decay timed HUD banners (except persistent Finish summary).
        if let Some(b) = &mut self.banner
            && b.kind != BannerKind::Finish
        {
            b.remaining_s -= dt;
            if b.remaining_s <= 0.0 {
                self.banner = None;
            }
        }

        let mut events = Vec::new();

        // Update driveline projection continuously bounded from prior projected distance so
        // looping/self-crossing stages (e.g. `track-88_M`, `track-89_M`, `track-151_O`) never
        // jump legs even on long segments.
        let prev_dist_m = self.projection.distance_m;
        let move_m = if vehicle.cog_pos_phys.is_finite() && self.prev_car_pos_phys.is_finite() {
            (vehicle.cog_pos_phys - self.prev_car_pos_phys).length()
        } else {
            0.0
        };
        let max_back_m = (move_m * 2.5 + 8.0).clamp(8.0, 25.0);
        let max_fwd_m = (move_m * 2.5 + 12.0).clamp(12.0, 35.0);
        self.projection = self.driveline.project_continuous(
            vehicle.cog_pos_phys,
            self.projection,
            max_back_m,
            max_fwd_m,
        );
        if vehicle.cog_pos_phys.is_finite() {
            self.prev_car_pos_phys = vehicle.cog_pos_phys;
        }

        // 1. Mechanical & chassis audio triggers (active in all phases so revving at the start line works!).
        if vehicle.gear_idx != self.prev_gear_idx {
            events.push(StageEvent::GearChanged {
                old_gear: self.prev_gear_idx,
                new_gear: vehicle.gear_idx,
            });
            self.prev_gear_idx = vehicle.gear_idx;
        }

        let redline_rpm = if vehicle.engine_rpm_limit.is_finite() && vehicle.engine_rpm_limit > 1_000.0
        {
            vehicle.engine_rpm_limit
        } else {
            8_000.0
        };
        let bov_rpm_thresh = (redline_rpm * 0.5625).min(4_500.0);
        let overrun_backfire_thresh = redline_rpm * 0.675;
        if vehicle.als_backfire_active && self.backfire_cooldown_s <= 0.0 {
            let intensity = if vehicle.als_backfire_intensity > 0.0 {
                vehicle.als_backfire_intensity.clamp(0.25, 1.0)
            } else {
                ((vehicle.engine_rpm - redline_rpm * 0.45) / (redline_rpm * 0.50)).clamp(0.30, 1.0)
            };
            events.push(StageEvent::ExhaustBackfire { intensity });
            self.backfire_cooldown_s = 0.12;
        }
        if self.prev_throttle > 0.55
            && inputs.throttle < 0.15
            && vehicle.engine_rpm > bov_rpm_thresh
            && self.bov_cooldown_s <= 0.0
        {
            let intensity =
                ((vehicle.engine_rpm - redline_rpm * 0.50) / (redline_rpm * 0.44)).clamp(0.25, 1.0);
            events.push(StageEvent::TurboBlowOff { intensity });
            self.bov_cooldown_s = 0.65;
            if vehicle.engine_rpm > overrun_backfire_thresh
                && self.overrun_fallback_cooldown_s <= 0.0
                && self.backfire_cooldown_s <= 0.0
            {
                events.push(StageEvent::ExhaustBackfire { intensity });
                // Decouple legacy lift-off overrun throttle-drop cooldown (`1.1 s`) from real
                // physics `als_backfire_active` crackle pops (`0.12 s` cadence; `D2-R2-4`).
                self.overrun_fallback_cooldown_s = 1.1;
                self.backfire_cooldown_s = 0.15;
            }
        }
        self.prev_throttle = inputs.throttle;

        let dv = (vehicle.linear_vel_phys - self.prev_vel_phys).length();
        self.prev_vel_phys = vehicle.linear_vel_phys;
        // Fire ChassisImpact from real rigid-body collision impulse (> 500 N·s threshold from
        // `RBR!0x004f12a0` / `NGP!0x1018544c`) or fallback sudden delta-V (> 6.5 m/s).
        let impulse_hit = vehicle.last_impact_impulse_ns > 500.0;
        if (impulse_hit || dv > 6.5) && self.impact_cooldown_s <= 0.0 && self.total_steps > 5 {
            let intensity = if impulse_hit {
                ((vehicle.last_impact_impulse_ns - 500.0) / 10_500.0).clamp(0.15, 1.0)
            } else {
                ((dv - 6.0) / 14.0).clamp(0.2, 1.0)
            };
            self.impact_count += 1;
            self.impact_cooldown_s = 0.45;
            events.push(StageEvent::ChassisImpact { intensity });
        }

        // Retail `RBR!0x004ae260..0x004ae392`: per-wheel suspension bump-stop / ranged impact
        // (`[edi+0x08] > 0.01` ranged bump + `> 0.80` `[CAR::SUSPENSION]` thump).
        if self.suspension_hit_cooldown_s <= 0.0 && self.total_steps > 5 {
            let mut best_wheel = 0usize;
            let mut max_comp_ratio = 0.0f32;
            for (wi, w) in vehicle.wheels.iter().enumerate() {
                if w.grounded && w.compression_ratio.is_finite() && w.compression_ratio > max_comp_ratio
                {
                    max_comp_ratio = w.compression_ratio;
                    best_wheel = wi;
                }
            }
            if max_comp_ratio > 0.80 {
                let intensity = ((max_comp_ratio - 0.80) / 0.25).clamp(0.15, 1.0);
                self.suspension_hit_cooldown_s = 0.18;
                events.push(StageEvent::SuspensionHit {
                    wheel_idx: best_wheel as u8,
                    intensity,
                });
            }
        }

        // 2. Stage lifecycle state machine.
        if let StagePhase::StopControl {
            remaining_s,
            result,
        } = &mut self.phase
        {
            *remaining_s -= dt;
            let stopped_in_sphere = self.stop_control_sphere.is_some_and(|sphere| {
                let speed_kmh = vehicle.linear_vel_phys.length() * 3.6;
                if !speed_kmh.is_finite() || speed_kmh > 1.0 {
                    return false;
                }
                let center = Vec3::from(sphere.center);
                let dist_sq = (vehicle.cog_pos_phys - center).length_squared();
                dist_sq.is_finite() && dist_sq <= sphere.radius * sphere.radius
            });
            if stopped_in_sphere || *remaining_s <= 0.0 {
                let final_result = result.clone();
                let subtitle = if final_result.penalties_s > 0.0 {
                    format!(
                        "{} (INCL +{:.0}s PEN)",
                        format_stage_time(final_result.total_time_s),
                        final_result.penalties_s
                    )
                } else {
                    format_stage_time(final_result.total_time_s)
                };
                self.banner = Some(StageBanner {
                    title: "STAGE FINISH!".to_string(),
                    subtitle,
                    kind: BannerKind::Finish,
                    remaining_s: f32::INFINITY,
                });
                let total_time_s = final_result.total_time_s;
                self.phase = StagePhase::Finished(final_result);
                events.push(StageEvent::StageFinished { total_time_s });
            }
            return events;
        }

        self.sync_clocks_before_write();
        // `A4-O2-3` + `R1-A4-2`: Promote Rally School out of `Countdown` BEFORE capturing
        // `was_running` so tick 1 runs all `StagePhase::Running` triggers/splits/rollover checks.
        if self.is_rally_school && matches!(self.phase, StagePhase::Countdown { .. }) {
            self.phase = StagePhase::Running;
            self.banner = None;
        }
        let was_running = matches!(self.phase, StagePhase::Running);
        let mut jump_started_this_tick = false;
        let mut jump_started_before_hud_tick = false;
        if let StagePhase::Countdown { remaining_s } = &mut self.phase {
            // `A4-O4-4`: `RBR!0x00579590` is subscribed to `CarMove` and checks `0.0 < rem < 4.0`
            // BEFORE `0x00482619 -> 0x00573d90(dt)` decrements `remaining_s` (and when it fires,
            // `0x00579430` zeros `remaining_s = 0.0` so `0x00573d90(dt)` still adds `+dt` to
            // `[CHUD+0x140]` on that same frame). By contrast, start-beam trigger `0x004783b0`
            // runs at `0x00482625` AFTER `0x00573d90(dt)`.
            let rem_before = *remaining_s;
            *remaining_s -= dt;
            let rem = *remaining_s;

            let beam_threshold_m = if self.start_dist_m + 0.35 < self.markers.start_m {
                self.markers.start_m
            } else {
                self.start_dist_m + 0.35
            };
            let crossed_start_beam = rem > 0.0
                && self.projection.distance_m >= beam_threshold_m
                && (self.projection.distance_m > self.start_dist_m + 0.05
                    || prev_dist_m < beam_threshold_m);
            let speed_mps = vehicle
                .linear_vel_phys
                .length()
                .max(vehicle.forward_speed_mps.abs());
            let moved_too_fast = rem_before > 0.0 && rem_before < 4.0 && speed_mps > 1.0;

            if !self.false_start && !self.is_rally_school && (moved_too_fast || crossed_start_beam) {
                let fs_rem = if moved_too_fast { rem_before } else { rem };
                let penalty_s = if self.is_championship_rally {
                    RALLY_FALSE_START_PENALTIES_S
                        [(self.rally_false_starts_prior as usize).min(3)]
                } else {
                    FALSE_START_PENALTY_S
                };
                let new_rally_fs_count = if self.is_championship_rally {
                    self.rally_false_starts_prior.saturating_add(1)
                } else {
                    0
                };
                self.false_start = true;
                self.race_time_s += fs_rem;
                self.penalties_s += penalty_s;
                self.hud_clock_s = (self.hud_clock_s + fs_rem) + penalty_s;
                self.record_clock_sync();
                self.phase = StagePhase::Running;
                events.push(StageEvent::FalseStart { penalty_s });
                if self.is_championship_rally && new_rally_fs_count >= 4 {
                    if let Some(ev) = self.retire_now(StageRetireReason::FalseStartExclusion) {
                        events.push(ev);
                    }
                } else {
                    self.banner = Some(StageBanner {
                        title: "JUMP START!".to_string(),
                        subtitle: format!("+{penalty_s:.0}S PENALTY"),
                        kind: BannerKind::Warning,
                        remaining_s: 3.0,
                    });
                    jump_started_this_tick = true;
                    jump_started_before_hud_tick = moved_too_fast;
                }
            } else if rem > 0.0 {
                // Retail `CHUD::Render` (`0x00578c30`): fire countdown numbers `3`, `2`, `1` once `rem <= 3.0`.
                if rem <= 3.0 {
                    let count_digit = rem.ceil().clamp(1.0, 3.0) as u8;
                    if self.last_beep_sent != Some(count_digit) {
                        self.last_beep_sent = Some(count_digit);
                        events.push(StageEvent::CountdownBeep(count_digit));
                        self.banner = Some(StageBanner {
                            title: count_digit.to_string(),
                            subtitle: "HOLD BRAKE / HANDBRAKE".to_string(),
                            kind: BannerKind::Countdown,
                            remaining_s: 0.95,
                        });
                    }
                }
            } else {
                // Retail `RBR!0x00573dd7..0x00573ec3`: crossing GO enters Running AND ticks the
                // race clock by `dt` on the GO crossing frame itself!
                self.phase = StagePhase::Running;
                self.race_time_s += dt;
                self.hud_clock_s += dt;
                self.stage_elapsed_s += dt;
                self.record_clock_sync();
                self.last_beep_sent = Some(0);
                events.push(StageEvent::CountdownBeep(0));
                self.banner = Some(StageBanner {
                    title: "GO!".to_string(),
                    subtitle: self.stage_name.clone(),
                    kind: BannerKind::Go,
                    remaining_s: 1.4,
                });
            }
        }

        if matches!(self.phase, StagePhase::Running) && (was_running || jump_started_this_tick) {
            // Track retail rollover timer (`car+0x9e8`, `RBR!0x004e5cb9`: accumulates while
            // `< 3` wheels grounded, resets otherwise) and car right axis for `flip_mode 2/3`.
            let grounded_count = vehicle.wheels.iter().filter(|w| w.grounded).count();
            if grounded_count < 3 {
                self.rollover_timer_s += dt;
            } else {
                self.rollover_timer_s = 0.0;
            }
            self.last_car_forward_phys = vehicle.orientation_phys * Vec3::NEG_Y;
            if self.control_lock_remaining_s > 0.0 {
                self.control_lock_remaining_s = (self.control_lock_remaining_s - dt).max(0.0);
            }

            if was_running {
                // Retail frame loop (`RBR!0x0048260d -> 0x00579df0 -> 0x00576710` BEFORE
                // `0x00482619 -> 0x00573d90`): post outside-assistance penalty onto single-`f32`
                // `CHUD+0x140` (`hud_clock_s`) BEFORE advancing the stage timer by `dt` (`DEF-S4-2`),
                // using exact retail `addss` + `subss` crossing test (`STAGE-B-S4-1`).
                if self.outside_assistance_age_s < CALL_FOR_HELP_COOLDOWN_S {
                    let old_age = self.outside_assistance_age_s;
                    let new_age = old_age + dt;
                    self.outside_assistance_age_s = new_age;
                    let should_charge = (OUTSIDE_ASSISTANCE_CHARGE_DELAY_S
                        ..OUTSIDE_ASSISTANCE_WINDOW_S)
                        .contains(&new_age)
                        && (new_age - dt) < OUTSIDE_ASSISTANCE_CHARGE_DELAY_S;
                    if should_charge {
                        let pen = self.assistance_rule.penalty_s();
                        self.penalties_s += pen;
                        self.hud_clock_s += pen;
                    }

                    // Retail `0.5 s` behind-black-screen car reset (`RBR!0x004e8df0`).
                    if !self.outside_assistance_reset_dispatched
                        && new_age >= 0.5
                        && let Some((pos_phys, fwd_phys)) = self.outside_assistance_reset_target
                    {
                        self.outside_assistance_reset_dispatched = true;
                        events.push(StageEvent::OutsideAssistanceCarReset { pos_phys, fwd_phys });
                    }

                    // Retail `CSigInitSpectatorFlipAnimation` (`0x00575ce0`): start at `1.0 s`,
                    // end at `4.5 s`, plus 4.5 s fade envelope (`0x00576710`).
                    if !self.outside_assistance_flip_started
                        && (OUTSIDE_ASSISTANCE_CHARGE_DELAY_S..OUTSIDE_ASSISTANCE_WINDOW_S)
                            .contains(&new_age)
                        && let Some(mode) = self.outside_assistance_flip_mode
                    {
                        self.outside_assistance_flip_started = true;
                        self.outside_assistance_flip_active = true;
                        let (pos_phys, fwd_phys) = self
                            .outside_assistance_reset_target
                            .unwrap_or((self.projection.nearest_point, self.projection.forward_tangent));
                        events.push(StageEvent::SpectatorFlipStart {
                            flip_mode: mode,
                            pos_phys,
                            fwd_phys,
                        });
                    }
                    if self.outside_assistance_flip_active && new_age >= OUTSIDE_ASSISTANCE_WINDOW_S
                    {
                        self.outside_assistance_flip_active = false;
                        self.outside_assistance_flip_mode = None;
                        events.push(StageEvent::SpectatorFlipEnd);
                    }
                    self.outside_assistance_fade_alpha = compute_outside_assistance_fade_alpha(new_age);
                } else {
                    self.outside_assistance_fade_alpha = 0.0;
                    if self.outside_assistance_flip_active {
                        self.outside_assistance_flip_active = false;
                        self.outside_assistance_flip_mode = None;
                        events.push(StageEvent::SpectatorFlipEnd);
                    }
                }
            }
            // Exact `RBR!0x00482619 -> 0x00573d90..0x00573ec3` (`R1-A4-1`): in Rally School,
            // `[CHUD+0x144]` stays `1` (paused) until the `.dls` `Start (21)` driveline trigger
            // (`0x00482625 -> 0x00478594..0x004785f7`, `dist > markers.start_m`) clears it.
            // Meanwhile `CGameTimer` (`0x004a0290`, `stage_elapsed_s`) always advances in `Running`.
            if was_running || jump_started_before_hud_tick {
                self.stage_elapsed_s += dt;
                let rally_school_timer_paused =
                    self.is_rally_school && !self.rally_school_start_triggered;
                if !rally_school_timer_paused {
                    self.race_time_s += dt;
                    self.hud_clock_s += dt;
                    self.record_clock_sync();
                }
            }
            self.max_speed_kmh = self.max_speed_kmh.max(vehicle.speed_kmh);
            let dist = self.projection.distance_m;
            if self.is_rally_school
                && self.has_authored_start_marker
                && !self.rally_school_start_triggered
                && dist > self.markers.start_m
            {
                self.rally_school_start_triggered = true;
            }

            // Check Split 1 & Split 2 crossings.
            if self.split1_s.is_none()
                && let Some(s1_m) = self.markers.split1_m
                && dist >= s1_m
            {
                let t = self.total_time_s();
                self.split1_s = Some(t);
                self.banner = Some(StageBanner {
                    title: "SPLIT 1".to_string(),
                    subtitle: format_stage_time(t),
                    kind: BannerKind::Split,
                    remaining_s: 3.0,
                });
                events.push(StageEvent::SplitCrossed {
                    split_index: 1,
                    time_s: t,
                });
            }

            if self.split2_s.is_none()
                && let Some(s2_m) = self.markers.split2_m
                && dist >= s2_m
            {
                let t = self.total_time_s();
                self.split2_s = Some(t);
                self.banner = Some(StageBanner {
                    title: "SPLIT 2".to_string(),
                    subtitle: format_stage_time(t),
                    kind: BannerKind::Split,
                    remaining_s: 3.0,
                });
                events.push(StageEvent::SplitCrossed {
                    split_index: 2,
                    time_s: t,
                });
            }

            // Update co-driver pacenotes along the driveline using retail driveline tangent
            // velocity (`RBR!0x00476450` `E12_Sampler::Dot150`, falling back to `forward_speed_mps`
            // only when synthetic tests populate `forward_speed_mps` without `linear_vel_phys`).
            let tangent_speed_mps = if vehicle.linear_vel_phys.length_squared() > 1e-6 {
                vehicle
                    .linear_vel_phys
                    .dot(self.projection.forward_tangent)
            } else {
                vehicle.forward_speed_mps
            };
            for trig in self.pacenotes.update(dist, tangent_speed_mps, dt) {
                events.push(StageEvent::PaceNoteAudio {
                    label: trig.hud_note.label,
                    clips: trig.voice_clips,
                });
            }

            // Co-driver damage callouts (`CCarDamageSpeech` `RBR!0x004ab940`, once per stage via
            // snapshot-mirrored `spoken_damage_mask`), heavy-impact vocal reactions (`CCollisionSnd`
            // `>= 8000 N·s` `RBR!0x004b29d7`), and wrong-way incident warnings.
            if was_running && self.total_steps > 1 {
                let mut maybe_emit_damage = |kind: DamageSpeechKind, triggered: bool| {
                    let bit = kind.bit();
                    if triggered && (self.spoken_damage_mask & bit) == 0 {
                        self.spoken_damage_mask |= bit;
                        events.push(StageEvent::DamageSpeech(kind));
                    }
                };
                // Retail `RBR!0x004ae44b`: coolant > 120.0 °C (`393.15 K`) -> id 5 (`water_temp`).
                maybe_emit_damage(
                    DamageSpeechKind::WaterTemp,
                    vehicle.engine_coolant_temp_k.is_finite()
                        && vehicle.engine_coolant_temp_k > 393.15,
                );
                // Retail `RBR!0x004ae510` (`[CDrive+0x1b4] != 0.0` torque-overload pop-out dog-ring
                // rattle from `0x00508686..0x00508750`) & `0x004ef5f0` (gearbox shift actuator
                // failure `[+0x3a90] -> 0`) -> id 8 (`gearbox_broke`, `A4-O3-3` / `A4-R3-1`).
                maybe_emit_damage(
                    DamageSpeechKind::GearboxBroke,
                    !vehicle.damage.gear_actuator_intact
                        || (vehicle.gear_popout_rattle_rads.is_finite()
                            && vehicle.gear_popout_rattle_rads > 0.0),
                );
                // Retail `RBR!0x004ae260` (`OnDamper`: `[edi+0x10] == 0` damper destroyed, i.e.
                // `damper_fade >= 1.0`) patched unconditionally by `NGP.dll!0x100ff07b`
                // (`0x004ae2ef: 7 -> 6`, `sus_broke.ogg`, `A4-O3-3`).
                let sus_broken = vehicle
                    .damage
                    .damper_fade
                    .iter()
                    .any(|&d| d.is_finite() && d >= 1.0);
                maybe_emit_damage(DamageSpeechKind::SuspensionBroke, sus_broken);
                // Retail `RBR!0x004ae414` (`OnEngineStatus`: `[edi+0x2c] == 0.0` brake circuit
                // destroyed -> id 4 `wv_lost_brakes.ogg`; no pad-fade heuristic, `A4-O3-3`).
                maybe_emit_damage(
                    DamageSpeechKind::LostBrakes,
                    !vehicle.damage.brake_circuit_intact,
                );
                // Retail `RBR!0x004ae3e0` (`OnEngineStatus`: `[edi+0x30] <= 6.0 V`, i.e.
                // `battery_health * 12.0 <= 6.0` -> id 1 `batterys_flat.ogg`; no `!starter_intact`
                // check, `A4-O3-3`). (`ProblemEngine` id 3 & `SteeringBroke` id 2 have 0 retail callers.)
                let battery_flat = vehicle.damage.battery_health.is_finite()
                    && vehicle.damage.battery_health * 12.0 <= 6.0;
                maybe_emit_damage(DamageSpeechKind::BatteryFlat, battery_flat);
                // Retail `RBR!0x004ae3a0` (`OnEngineFire`: `CSigEngineFire`) patched unconditionally
                // by `NGP.dll!0x100ff001` (`0x004ae3c4: 6 -> 7`, `weve_got_fire.ogg`, `A4-O3-3`).
                maybe_emit_damage(
                    DamageSpeechKind::EngineFire,
                    vehicle.damage.engine_fire_triggered,
                );

                // Heavy impact vocal reaction (`CCollisionSnd` `0x004b29d7`: impulse >= 8000 N·s).
                if vehicle.last_impact_impulse_ns.is_finite()
                    && vehicle.last_impact_impulse_ns >= 8000.0
                    && self.impact_speech_cooldown_s <= 0.0
                    && self.total_steps > 5
                {
                    let intensity = ((vehicle.last_impact_impulse_ns - 8000.0) / 14_000.0)
                        .clamp(0.25, 1.0);
                    self.impact_speech_cooldown_s = 2.5;
                    events.push(StageEvent::ImpactReaction { intensity });
                }

                // Retail wrong-way detection (`RBR!0x0057969d..0x00579775`, `RG-14`):
                // `rbr_rx.dll!0x1000d870` & `0x1000d8b0` NOP the retail wrong-way/off-stage HUD
                // warning timers on BTB stages (suppressing false alarms on BTB hairpin/loop drivelines).
                if self.is_btb_stage || self.no_wrong_way {
                    self.wrong_way_active = false;
                    self.wrong_way_timer_s = 0.0;
                } else {
                    let car_fwd_phys =
                        (vehicle.orientation_phys * Vec3::NEG_Y).normalize_or(Vec3::NEG_Y);
                    let car_rear_phys = -car_fwd_phys;
                    let speed_mps = vehicle.linear_vel_phys.length();
                    // Retail `RBR!0x005796d8..0x00579775`: clear `CHUD+0x150 = 0` when moving
                    // forward or facing forward; when both wrong-way dot tests hold, `speed > 3.0`
                    // latches `1` while `speed <= 3.0` (`jbe 0x579775`) preserves the latched bit.
                    let vel_wrong_way =
                        vehicle.linear_vel_phys.dot(self.projection.forward_tangent) < 0.0;
                    let rear_along_road =
                        car_rear_phys.dot(self.projection.forward_tangent) > 0.0;
                    if !vel_wrong_way || !rear_along_road {
                        self.wrong_way_active = false;
                    } else if speed_mps > 3.0 {
                        self.wrong_way_active = true;
                    }
                    if self.wrong_way_active {
                        self.wrong_way_timer_s += dt;
                        if self.wrong_way_timer_s >= 2.0 && self.wrong_way_cooldown_s <= 0.0 {
                            self.wrong_way_timer_s = 0.0;
                            self.wrong_way_cooldown_s = 8.0;
                            events.push(StageEvent::IncidentSpeech(IncidentSpeechKind::WrongWay));
                        }
                    } else {
                        self.wrong_way_timer_s = 0.0;
                    }
                }
            }

            // Wire `.col` bit-15 `respawn_on_contact` off-stage boundary (`RBR!0x004e4570` / `0x00573950`),
            // suppressed on BTB stages per `rbr_rx.dll!0x1000d8b0`. In Rally School (`RBR!0x005662c0`),
            // `CGameflow::OnRetireCar` (`case 4`) aborts immediately before the `1.0 s` offstage timer.
            if was_running && !self.is_btb_stage && vehicle.brake_wall_respawn_hit {
                if self.is_rally_school {
                    if let Some(ev) = self.retire_now(StageRetireReason::OffStage) {
                        events.push(ev);
                    }
                } else {
                    self.arm_offstage_retire();
                }
            }

            // Check Finish crossing first, then authentic retail auto-retirement triggers (`RBR!0x00579df0`).
            if dist >= self.markers.finish_m {
                if self.stop_control_enabled && self.stop_control_sphere.is_some() {
                    self.enter_stop_control();
                } else if let Some(ev) = self.finish_now() {
                    events.push(ev);
                }
            } else if was_running {
                // Retail `RBR!0x0057a3b9`: compare HUD total clock (`CHUD+0x140`, INCLUDING penalties!)
                // against `1800.0 s` (`0x00746828`) while rescue helicopter is idle.
                if self.rescue_heli_retire_countdown_s.is_none()
                    && self.total_time_s() >= STAGE_TIME_LIMIT_S
                {
                    if let Some(ev) = self.retire_now(StageRetireReason::TimeLimitExceeded) {
                        events.push(ev);
                    }
                } else if let Some(rem) = &mut self.rescue_heli_retire_countdown_s {
                    *rem -= dt;
                    let elapsed = (RESCUE_HELICOPTER_RETIRE_DELAY_S - *rem)
                        .clamp(0.0, RESCUE_HELICOPTER_RETIRE_DELAY_S);
                    self.rescue_heli_elapsed_s = elapsed;
                    self.rescue_heli_fade_alpha = compute_rescue_heli_fade_alpha(elapsed);
                    if *rem <= 0.0 {
                        self.rescue_heli_fade_alpha = 0.0;
                        if let Some(ev) = self.retire_now(self.rescue_heli_retire_reason) {
                            events.push(ev);
                        }
                    }
                } else if let Some(rem) = &mut self.offstage_retire_countdown_s {
                    *rem -= dt;
                    if *rem <= 0.0
                        && let Some(ev) = self.retire_now(StageRetireReason::OffStage)
                    {
                        events.push(ev);
                    }
                } else {
                    self.terminal_damage_timer_s = 0.0;
                    // Retail `RBR!0x004ea3ba..0x004ea3e5`: deep-water immersion timer `car+0x9ec`
                    // accumulates `dt` while submerged `> 0.5 m` and resets to `0.0` otherwise.
                    if vehicle.water_depth_m.is_finite() && vehicle.water_depth_m > 0.5 {
                        self.water_stuck_timer_s += dt;
                    } else {
                        self.water_stuck_timer_s = 0.0;
                    }

                    // Retail `rbr_car_stopped_tick_counter` (`0x004a0320`, NGP `500/720 s` sample
                    // interval) + `CCar::CheckRetirementAndCallForHelp` (`0x004e9af0`, NGP `> 25`
                    // stopped ticks = ~18.06 s, guarded by `race_time_s >= 5.0 s`).
                    self.stopped_sample_accum_s += dt;
                    let mut sampled_this_tick = false;
                    while self.stopped_sample_accum_s >= STOPPED_SAMPLE_INTERVAL_S {
                        self.stopped_sample_accum_s -= STOPPED_SAMPLE_INTERVAL_S;
                        sampled_this_tick = true;
                        if (dist - self.stopped_prev_dist_m).abs() < STOPPED_PROGRESS_DELTA_M {
                            self.stopped_ticks = self.stopped_ticks.saturating_add(1);
                        } else {
                            self.stopped_ticks = 0;
                        }
                        self.stopped_prev_dist_m = dist;
                    }
                    let drivable = vehicle.is_mechanically_drivable
                        && vehicle.damage.is_engine_alive();
                    if sampled_this_tick
                        && self.stopped_ticks > 0
                        && self.stage_elapsed_s.max(self.race_time_s) >= STOPPED_MIN_STAGE_TIME_S
                    {
                        if vehicle.fatal_acceleration_triggered {
                            // Retail `RBR!0x004e9b33..0x004e9bb9` -> `CGameflow::OnRetireCar` (`0x005662c0`):
                            // `DangerousAcceleration` (`case 1`) aborts immediately only in Rally School
                            // (`[CGameflow] == 7`); all other modes arm the `24.0 s` Rescue Helicopter
                            // extraction (`0x005662e5 -> 0x0049bc90`) without emitting `SendHeli` (`A4-O2-2`).
                            if self.is_rally_school {
                                if let Some(ev) = self.retire_now(StageRetireReason::TerminalDamage)
                                {
                                    events.push(ev);
                                }
                            } else {
                                self.arm_rescue_helicopter_retire_with_reason(
                                    StageRetireReason::TerminalDamage,
                                    "TERMINAL DAMAGE — RETIRING...",
                                );
                            }
                        } else if self.water_stuck_timer_s >= 1.0 {
                            // Retail `RBR!0x004e9b5d..0x004e9bc3` -> `CGameflow::OnRetireCar` (`case 4`):
                            // stuck in > 0.5 m water >= 1.0 s triggers outside-assistance reset when
                            // permitted; otherwise aborts immediately in Rally School or arms `1.0 s`
                            // `MSG_RETIRE_OFFSTAGE` (`0x00566306 -> 0x00573950`) without `SendHeli` (`A4-O2-3`).
                            if self.mode_allows_outside_assistance {
                                self.water_stuck_timer_s = 0.0;
                                // Retail `RBR!0x004e9b6c..0x004e9b9d -> 0x005293e0` (`A4-O1-3`):
                                // always clear `water_stuck_timer_s`, and only trigger recovery
                                // when no outside-assistance recovery lock is already active.
                                if self.control_lock_remaining_s <= 0.0
                                    && let Some((_, _, ev)) =
                                        self.trigger_spectator_recovery_inner()
                                {
                                    events.push(ev);
                                }
                            } else if self.is_rally_school {
                                if let Some(ev) = self.retire_now(StageRetireReason::OffStage) {
                                    events.push(ev);
                                }
                            } else {
                                self.arm_offstage_retire();
                            }
                        } else if self.stopped_ticks > STOPPED_RETIRE_TICKS_NGP && !drivable {
                            // Retail `RBR!0x004e9bc6..0x004e9c5b` + `CHUD::OnCarStandStill` (`0x005735b0`,
                            // `NGP!0x100f9834..0x100f9897`, `A4-O2-1`, `A4-2`): stopped non-drivable car emits
                            // `CSigCarStandStill(1)` (`[CHUD+0x2d0] = 4.0 s`) and suppresses CFH without
                            // retiring the stage or emitting `SendHeli`. `CHUD::Render` (`RBR!0x00575623 ->
                            // 0x00575770[0] -> 0x0057572d`) displays `SCHOOL_DEAD_PC` (`"Press escape to
                            // try again."`, `[CHUD+0x128]`) in Rally School (`mode == 7`), and
                            // `MSG_DAMAGE_PC` (`[CHUD+0xe0]`) in all other modes.
                            self.cfh_prompt_active = false;
                            self.banner = Some(if self.is_rally_school {
                                StageBanner {
                                    title: "CAR DAMAGED".to_string(),
                                    subtitle: "PRESS ESCAPE TO TRY AGAIN.".to_string(),
                                    kind: BannerKind::Warning,
                                    remaining_s: 4.0,
                                }
                            } else {
                                StageBanner {
                                    title: "CAR DAMAGED".to_string(),
                                    subtitle: "CAR IS TOO DAMAGED TO CONTINUE".to_string(),
                                    kind: BannerKind::Warning,
                                    remaining_s: 4.0,
                                }
                            });
                        } else if self.rollover_timer_s > FEW_WHEELS_CFH_PROMPT_S
                            || self.stopped_ticks > STOPPED_RETIRE_TICKS_NGP
                        {
                            self.cfh_prompt_active = self.can_show_cfh_prompt_with_ground(
                                vehicle.linear_vel_phys,
                                self.last_cfh_ground_probe,
                            );
                        } else {
                            self.cfh_prompt_active = false;
                        }
                    } else if self.stopped_ticks == 0 && self.rollover_timer_s <= FEW_WHEELS_CFH_PROMPT_S {
                        self.cfh_prompt_active = false;
                    }
                }
            }
        }

        events
    }

    /// Arms retail `MSG_RETIRE_OFFSTAGE` (`RBR!0x00573950 -> 0x00579e7e`), retiring the stage after
    /// `1.0 s` if still running (or immediately in Rally School per `RBR!0x005662c0`).
    pub fn arm_offstage_retire(&mut self) {
        if self.is_rally_school {
            let _ = self.retire_now(StageRetireReason::OffStage);
            return;
        }
        if matches!(self.phase, StagePhase::Running) && self.offstage_retire_countdown_s.is_none() {
            self.offstage_retire_countdown_s = Some(OFFSTAGE_RETIRE_DELAY_S);
            self.banner = Some(StageBanner {
                title: "OFF STAGE".to_string(),
                subtitle: "RETIRING...".to_string(),
                kind: BannerKind::Warning,
                remaining_s: OFFSTAGE_RETIRE_DELAY_S,
            });
        }
    }

    /// Arms the Championship Champion-tier rescue helicopter retirement countdown (`24.0 s`,
    /// `RBR!0x00579e29` -> `0x0049c170`), locking controls for `30.0 s` (`0x004e8fe7`) and seeding
    /// deterministic chopper yaw + observer camera direction (`0x0049bc90`). Returns `true` on initial arm.
    pub fn arm_rescue_helicopter_retire(&mut self) -> bool {
        self.arm_rescue_helicopter_retire_with_reason(
            StageRetireReason::SpectatorIncident,
            "SPECTATOR INCIDENT — RETIRING...",
        )
    }

    /// Arms the retail `24.0 s` `CRescueHelicopter` countdown (`RBR!0x0049bc90` / `0x0049c170`)
    /// with an explicit terminal [`StageRetireReason`] and banner subtitle (`case 1` fatal
    /// acceleration -> `TerminalDamage`, `case 3` spectator incident -> `SpectatorIncident`).
    pub fn arm_rescue_helicopter_retire_with_reason(
        &mut self,
        reason: StageRetireReason,
        subtitle: &str,
    ) -> bool {
        if matches!(self.phase, StagePhase::Running)
            && self.rescue_heli_retire_countdown_s.is_none()
        {
            self.rescue_heli_retire_countdown_s = Some(RESCUE_HELICOPTER_RETIRE_DELAY_S);
            self.rescue_heli_retire_reason = reason;
            self.rescue_heli_elapsed_s = 0.0;
            self.rescue_heli_fade_alpha = 1.0;
            self.control_lock_remaining_s = 30.0;
            // Deterministic yaw from stage index + driveline distance so replays reproduce identically.
            let seed = (self.stage_index as u32).wrapping_mul(0x9e37_79b9)
                ^ (self.projection.distance_m.to_bits().wrapping_mul(0x85eb_ca6b));
            let u = ((seed ^ (seed >> 16)) & 0xFFFF) as f32 / 65535.0;
            self.rescue_heli_yaw_rad = u * std::f32::consts::TAU;
            // Exact `RBR!0x0049bc90..0x0049bd5b` (`A4-O4-2`): `+1.0` when `car_dist < 200 m`
            // (heli approaches from `+100 m` ahead, observer cam at `-30 m`); `-1.0` when
            // `car_dist + 200 m > stage_len` (heli approaches from `-100 m`, observer cam at `+30 m`).
            let dist = self.projection.distance_m;
            let len = self.driveline.total_length_m();
            self.rescue_heli_cam_dir = if dist < 200.0 {
                1.0
            } else if dist + 200.0 > len {
                -1.0
            } else if (seed & 1) == 0 {
                1.0
            } else {
                -1.0
            };
            self.banner = Some(StageBanner {
                title: "RESCUE HELICOPTER".to_string(),
                subtitle: subtitle.to_string(),
                kind: BannerKind::Warning,
                remaining_s: RESCUE_HELICOPTER_RETIRE_DELAY_S,
            });
            true
        } else {
            false
        }
    }

    /// Returns `true` while the Champion-tier Rescue Helicopter retirement sequence is active.
    #[must_use]
    pub const fn is_rescue_helicopter_active(&self) -> bool {
        self.rescue_heli_retire_countdown_s.is_some()
    }

    /// Returns combined retail black-screen fade overlay alpha (`0.0..=1.0`) across
    /// outside-assistance car-flip and Rescue Helicopter cinematics.
    #[must_use]
    pub fn screen_fade_alpha(&self) -> f32 {
        self.outside_assistance_fade_alpha
            .max(self.rescue_heli_fade_alpha)
            .clamp(0.0, 1.0)
    }

    /// Enters post-finish [`StagePhase::StopControl`] (`RBR!0x00573530`: stops clock immediately
    /// and waits up to `20.0 s` or until `speed_kmh <= 1.0` inside `stop_control_sphere`).
    fn enter_stop_control(&mut self) {
        if !matches!(self.phase, StagePhase::Running) {
            return;
        }
        self.clear_outside_assistance_and_cinematics();
        let result = StageResult {
            raw_time_s: self.race_time_s,
            penalties_s: self.penalties_s,
            total_time_s: self.total_time_s(),
            split1_s: self.split1_s,
            split2_s: self.split2_s,
            false_start: self.false_start,
            resets_count: self.resets_count,
            impact_count: self.impact_count,
            tyres_changed: self.tyres_changed,
            max_speed_kmh: self.max_speed_kmh,
            retired_reason: None,
        };
        self.banner = Some(StageBanner {
            title: "STAGE FINISH!".to_string(),
            subtitle: format!(
                "{} — STOP AT MARSHAL CONTROL",
                format_stage_time(result.total_time_s)
            ),
            kind: BannerKind::Split,
            remaining_s: STOP_CONTROL_WAIT_S,
        });
        self.phase = StagePhase::StopControl {
            remaining_s: STOP_CONTROL_WAIT_S,
            result,
        };
    }

    /// Retires a `Running` stage immediately with an authentic retail retirement reason
    /// (`RBR!0x00579df0`), emitting [`StageEvent::StageFinished`] with `retired_reason: Some(reason)`.
    pub fn retire_now(&mut self, reason: StageRetireReason) -> Option<StageEvent> {
        if !matches!(self.phase, StagePhase::Running) {
            return None;
        }
        self.clear_outside_assistance_and_cinematics();
        let result = StageResult {
            raw_time_s: self.race_time_s,
            penalties_s: self.penalties_s,
            total_time_s: self.total_time_s(),
            split1_s: self.split1_s,
            split2_s: self.split2_s,
            false_start: self.false_start,
            resets_count: self.resets_count,
            impact_count: self.impact_count,
            tyres_changed: self.tyres_changed,
            max_speed_kmh: self.max_speed_kmh,
            retired_reason: Some(reason),
        };
        self.banner = Some(StageBanner {
            title: "RETIRED".to_string(),
            subtitle: reason.label().to_string(),
            kind: BannerKind::Finish,
            remaining_s: f32::INFINITY,
        });
        let ev = StageEvent::StageFinished {
            total_time_s: result.total_time_s,
        };
        self.phase = StagePhase::Finished(result);
        Some(ev)
    }

    /// Immediately completes a `Running` stage at the current `race_time_s` and emits
    /// [`StageEvent::StageFinished`] — used both when crossing `markers.finish_m` and when an
    /// authored Rally School type-4 stop gate accepts a stop (`RBR!0x00498e10` -> `0x00499110`).
    ///
    /// Returns `None` if the session is not currently in [`StagePhase::Running`].
    pub fn finish_now(&mut self) -> Option<StageEvent> {
        if !matches!(self.phase, StagePhase::Running) {
            return None;
        }
        // Retail `RBR!0x00576791` skips charging once `CHUD+0x144` (clock stopped) is set.
        self.clear_outside_assistance_and_cinematics();
        let result = StageResult {
            raw_time_s: self.race_time_s,
            penalties_s: self.penalties_s,
            total_time_s: self.total_time_s(),
            split1_s: self.split1_s,
            split2_s: self.split2_s,
            false_start: self.false_start,
            resets_count: self.resets_count,
            impact_count: self.impact_count,
            tyres_changed: self.tyres_changed,
            max_speed_kmh: self.max_speed_kmh,
            retired_reason: None,
        };
        let subtitle = if result.penalties_s > 0.0 {
            format!(
                "{} (INCL +{:.0}s PEN)",
                format_stage_time(result.total_time_s),
                result.penalties_s
            )
        } else {
            format_stage_time(result.total_time_s)
        };
        self.banner = Some(StageBanner {
            title: "STAGE FINISH!".to_string(),
            subtitle,
            kind: BannerKind::Finish,
            remaining_s: f32::INFINITY,
        });
        let ev = StageEvent::StageFinished {
            total_time_s: result.total_time_s,
        };
        self.phase = StagePhase::Finished(result);
        Some(ev)
    }
}

/// Retail stage-init damage difficulty mode switch (`RBR!0x00567640`, `0x00567731..0x0056775c`,
/// jump tables `0x5678b0`/`0x5678c0`/`0x5678cc`):
/// - Modes `1, 2, 4, 5` (Quick Rally / Rally School / Hotseat / Online): `global_diff`
/// - Mode `3` (Rally Season): `season_diff`
/// - Mode `6`: forced `DamageDifficulty::Safe` (`ecx = 1`, `0x00567731`)
/// - Mode `7` (Richard Burns Challenge): forced `DamageDifficulty::Reduced` (`ecx = 2`, `0x00567757`)
/// - Modes `> 7` / `0`: default `DamageDifficulty::Safe` (`ecx = 1`)
///
/// Provenance: rbr_sse_non4gb:0x00567640
#[must_use]
pub const fn stage_damage_difficulty_for_mode(
    retail_mode: u32,
    global_diff: rbr_physics::DamageDifficulty,
    season_diff: rbr_physics::DamageDifficulty,
) -> rbr_physics::DamageDifficulty {
    match retail_mode {
        1 | 2 | 4 | 5 => global_diff,
        3 => season_diff,
        6 => rbr_physics::DamageDifficulty::Safe,
        7 => rbr_physics::DamageDifficulty::Reduced,
        _ => rbr_physics::DamageDifficulty::Safe,
    }
}

/// Formats seconds as rally `MM:SS.cc` (e.g. `01:42.38`).
#[must_use]
pub fn format_stage_time(seconds: f32) -> String {
    let clamped = seconds.max(0.0);
    let total_cs = (clamped * 100.0).floor() as u64;
    let cs = total_cs % 100;
    let total_s = total_cs / 100;
    let s = total_s % 60;
    let m = total_s / 60;
    format!("{m:02}:{s:02}.{cs:02}")
}

fn synth_markers(driveline: &DrivelineTrack, start_m: f32) -> DlsStageMarkers {
    let total = driveline.total_length_m().max(start_m + 500.0);
    let span = (total - start_m).max(100.0);
    DlsStageMarkers {
        start_m,
        split1_m: Some(start_m + span / 3.0),
        split2_m: Some(start_m + 2.0 * span / 3.0),
        finish_m: total,
        stop_control_m: Some(total + 50.0),
    }
}

fn parse_stage_index(stage_name: &str) -> i32 {
    let lower = stage_name.to_ascii_lowercase();
    let digits: String = lower
        .strip_prefix("track-")
        .unwrap_or(&lower)
        .chars()
        .take_while(char::is_ascii_digit)
        .collect();
    digits.parse::<i32>().unwrap_or(0)
}

/// Computes retail car-flip mode (`1` = rollover, `2` = roadside push forwards / default,
/// `3` = roadside push backwards when nose points away from driveline;
/// `RBR!0x004e8e36..0x004e8e87`, `0x004e7910`).
///
/// Provenance: rbr_sse_non4gb:0x004e7910, rbr_sse_non4gb:0x004e8df0
#[must_use]
pub fn compute_outside_assistance_flip_mode(
    rollover_timer_s: f32,
    car_pos_phys: Vec3,
    car_forward_phys: Vec3,
    driveline_pt_phys: Vec3,
) -> u8 {
    if rollover_timer_s.is_finite() && rollover_timer_s > 1.0 {
        return 1;
    }
    let offset = car_pos_phys - driveline_pt_phys;
    let dist = offset.length();
    // `RBR!0x004e79b2..0x004e7a70`: returns `0` iff `dist > 2.0` and `dot(world_fwd, dir) > 0.35`,
    // else `1`; then `0x004e8e6b` (`neg eax; sbb eax, eax; add eax, 3`) maps `0 -> 3`, `1 -> 2`.
    if dist.is_finite() && dist > 2.0 {
        let dir = offset / dist;
        if car_forward_phys.normalize_or(Vec3::NEG_Y).dot(dir) > 0.35 {
            return 3;
        }
    }
    2
}

/// Retail `CHUD::UpdateOutsideAssistance` 4.5 s fade envelope (`RBR!0x00576710`):
/// `0..0.5`: ramp `0 -> 1`, `0.5..1.0`: `1`, `1.0..3.5`: `0`, `3.5..4.0`: ramp `0 -> 1`,
/// `4.0..4.5`: `1`, `>= 4.5`: `0`.
#[must_use]
pub fn compute_outside_assistance_fade_alpha(age_s: f32) -> f32 {
    if !age_s.is_finite() || age_s < 0.0 || age_s >= OUTSIDE_ASSISTANCE_WINDOW_S {
        return 0.0;
    }
    if age_s < 0.5 {
        (age_s * 2.0).clamp(0.0, 1.0)
    } else if age_s < 1.0 {
        1.0
    } else if age_s < 3.5 {
        0.0
    } else if age_s < 4.0 {
        ((age_s - 3.5) * 2.0).clamp(0.0, 1.0)
    } else {
        1.0
    }
}

/// Retail `CRescueHelicopter` fade envelope (`RBR!0x0049c1c0`):
/// fades in from black over `0..0.5 s` (`1 -> 0`) and fades out to black over `23.5..24.0 s` (`0 -> 1`).
/// Retail `CRSCameraStateHeli` screen fade alpha (`RBR!0x0049c1c0..0x0049c2ca`):
/// holds opaque (`1.0`) for `0.0..0.5 s` (red->black incident flash), fades in linearly over
/// `2.0 s` (`0.5..2.5 s`: `1.0 - (t - 0.5) * 0.5`), stays clear until `22.0 s`, and fades back
/// to opaque black over `2.0 s` (`22.0..24.0 s`: `1.0 - (24.0 - t) * 0.5`).
#[must_use]
pub fn compute_rescue_heli_fade_alpha(elapsed_s: f32) -> f32 {
    if !elapsed_s.is_finite() || elapsed_s < 0.0 {
        return 0.0;
    }
    if elapsed_s < 0.5 {
        1.0
    } else if elapsed_s < 2.5 {
        (1.0 - (elapsed_s - 0.5) * 0.5).clamp(0.0, 1.0)
    } else if elapsed_s <= RESCUE_HELICOPTER_RETIRE_DELAY_S - 2.0 {
        0.0
    } else {
        (1.0 - (RESCUE_HELICOPTER_RETIRE_DELAY_S - elapsed_s) * 0.5).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driveline::DrivelineSample;
    use rbr_formats::dls::DlsCalloutNote;

    #[test]
    fn jump_start_creep_triggers_10s_penalty_and_pacenote_rewinds_in_reverse() {
        let samples: Vec<DrivelineSample> = (0..100)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(150.0),
            split2_m: Some(300.0),
            finish_m: 450.0,
            stop_control_m: Some(490.0),
        };
        let mut sched = PaceNoteScheduler::new(
            vec![DlsCalloutNote {
                note_id: 2, // Hard Left
                flags: 0,
                distance_m: 100.0,
            }],
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        sched.set_callout_lead_s(2.5);

        let start_pos = Vec3::new(0.0, -10.0, 0.0);
        let mut sess = StageSession::from_parts(
            "Test Stage".to_string(),
            10,
            dl,
            markers,
            sched,
            start_pos,
            false,
        );

        // Creep 0.6 m forward during countdown (`RBR!0x004783b0` > 0.35 m creep -> +10 s jump-start).
        let mut st = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -10.6, 0.0),
            speed_kmh: 5.0,
            forward_speed_mps: 1.4,
            ..VehicleState::default()
        };
        let evs = sess.update(&st, &CarInputs::default(), 0.1);
        assert!(sess.false_start);
        assert!((sess.penalties_s - FALSE_START_PENALTY_S).abs() < 1e-4);
        assert!(evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })));

        // Advance past countdown into Running and verify pacenote fires, then rewinds on reverse!
        sess.phase = StagePhase::Running;
        st.cog_pos_phys = Vec3::new(0.0, -65.0, 0.0);
        st.forward_speed_mps = 20.0;
        st.speed_kmh = 72.0;
        let call1 = sess.pacenotes.update(65.0, 20.0, 0.05);
        assert_eq!(call1.len(), 1);
        assert!(!call1[0].hud_note.label.is_empty());

        // Reverse 55 m back to 10 m -> scheduler rewinds and re-emits when approaching again!
        assert!(sess.pacenotes.update(10.0, -5.0, 0.05).is_empty());
        let call2 = sess.pacenotes.update(65.0, 20.0, 0.05);
        assert_eq!(
            call2.len(),
            1,
            "reversing well behind a pacenote must rewind and re-emit on re-approach"
        );

        // Spectator-zone recovery arms the retail 1.0 s outside-assistance delay (`RBR!0x00576710`)
        // and displays SPECTATOR ZONE banner, posting `+10s` only once 1.0 s elapses while running.
        let prev_pen = sess.penalties_s;
        let (respawn_pos, _respawn_fwd, ev) = sess
            .trigger_spectator_recovery()
            .expect("spectator recovery must succeed while Running");
        assert!(
            (sess.penalties_s - prev_pen).abs() < 1e-4,
            "outside-assistance penalty must stay pending before 1.0 s elapses"
        );
        assert!(matches!(ev, StageEvent::CallForHelpReset { penalty_s } if penalty_s > 0.0));
        assert!(respawn_pos.is_finite());
        assert_eq!(
            sess.banner.as_ref().map(|b| b.title.as_str()),
            Some("SPECTATOR ZONE")
        );
        // Step 0.875 s (14 * 0.0625 s) -> still uncharged; 1.000 s (16 * 0.0625 s) -> charged +10 s.
        st.cog_pos_phys = respawn_pos;
        st.forward_speed_mps = 0.0;
        st.speed_kmh = 0.0;
        for _ in 0..14 {
            sess.update(&st, &CarInputs::default(), 0.0625);
        }
        assert!(
            (sess.penalties_s - prev_pen).abs() < 1e-4,
            "spectator recovery must remain uncharged at 0.875 s"
        );
        for _ in 0..2 {
            sess.update(&st, &CarInputs::default(), 0.0625);
        }
        assert!(
            (sess.penalties_s - (prev_pen + CALL_FOR_HELP_PENALTY_S)).abs() < 1e-4,
            "spectator recovery must charge +10 s at exact 1.000 s crossing"
        );
    }

    #[test]
    fn audit_l4_retail_auto_retirement_time_limit_offstage_and_terminal_damage() {
        let samples: Vec<DrivelineSample> = (0..100)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 0.0,
            split1_m: Some(140.0),
            split2_m: Some(280.0),
            finish_m: 400.0,
            stop_control_m: None,
        };
        let make_sess = || {
            let sched = PaceNoteScheduler::new(
                Vec::new(),
                PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
            );
            StageSession::from_parts(
                "RetireTest".to_string(),
                0,
                dl.clone(),
                markers,
                sched,
                Vec3::ZERO,
                true,
            )
        };
        let ok_state = VehicleState::default();

        // 1. 1800 s stage time limit (`RBR!0x0057a3b9`)
        let mut s_time = make_sess();
        s_time.race_time_s = STAGE_TIME_LIMIT_S - 0.02;
        s_time.update(&ok_state, &CarInputs::default(), 0.05);
        assert!(matches!(
            s_time.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::TimeLimitExceeded)
        ));

        // 2. 1.0 s MSG_RETIRE_OFFSTAGE countdown (`RBR!0x00579e7e`)
        let mut s_off = make_sess();
        s_off.arm_offstage_retire();
        for _ in 0..9 {
            s_off.update(&ok_state, &CarInputs::default(), 0.1);
        }
        assert!(matches!(s_off.phase, StagePhase::Running));
        s_off.update(&ok_state, &CarInputs::default(), 0.15);
        assert!(matches!(
            s_off.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::OffStage)
        ));

        // 3. Retail NGP stopped-tick retirement (`RBR!0x004e9bc6`: > 25 stopped ticks = ~18.06 s
        //    when non-drivable, NOT 5.0 s while moving!) + deep-water stuck timer (`0x004e9b47`).
        let mut s_coast = make_sess();
        let mut dead_coasting = VehicleState {
            is_mechanically_drivable: false,
            damage: rbr_physics::VehicleDamageState {
                engine_alive: false,
                ..rbr_physics::VehicleDamageState::default()
            },
            ..VehicleState::default()
        };
        // Coast forward at 15 m/s for 10.0 s with dead engine -> MUST NOT auto-retire while moving!
        for step in 0..100 {
            dead_coasting.cog_pos_phys = Vec3::new(0.0, -(step as f32) * 1.5, 0.0);
            s_coast.update(&dead_coasting, &CarInputs::default(), 0.1);
        }
        assert!(
            matches!(s_coast.phase, StagePhase::Running),
            "dead engine coasting downhill must NOT retire in 5 s"
        );

        // Stopped car with dead engine (`A4-O2-1`, `RBR!0x004e9bc6 -> CHUD::OnCarStandStill 0x005735b0`):
        // stays `StagePhase::Running` even past 25 stopped ticks (~18.1 s), suppressing CFH and
        // showing the 4.0 s `MSG_DAMAGE_PC` banner without retiring or emitting `SendHeli`.
        let mut s_dmg = make_sess();
        let mut dead = VehicleState {
            is_mechanically_drivable: false,
            ..VehicleState::default()
        };
        dead.damage.engine_alive = false;
        let mut dmg_sent_heli = false;
        for _ in 0..200 {
            let evs = s_dmg.update(&dead, &CarInputs::default(), 0.1);
            if evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)))
            {
                dmg_sent_heli = true;
            }
        }
        assert!(matches!(s_dmg.phase, StagePhase::Running));
        assert!(!s_dmg.cfh_prompt_active);
        assert!(!dmg_sent_heli, "A4-O2-1: standstill damage banner must NOT emit SendHeli");
        assert!(
            s_dmg.banner.as_ref().is_some_and(|b| b.title == "CAR DAMAGED"),
            "A4-O2-1: expected 4.0 s MSG_DAMAGE_PC banner, got {:?}",
            s_dmg.banner
        );
        // Deep-water > 0.5 m immersion timer (`RBR!0x004ea3ba` + `0x004e9b47 -> case 4`, `A4-O2-3`):
        // in Champion Season (`mode_allows_outside_assistance == false`, `!is_rally_school`), once
        // `race_time_s >= 5.0`, `stopped_ticks >= 1`, and `water_stuck_timer_s >= 1.0 s`, arms the
        // `1.0 s` `MSG_RETIRE_OFFSTAGE` countdown and retires with `OffStage` (no `SendHeli`).
        let mut s_water = make_sess();
        s_water.mode_allows_outside_assistance = false;
        for _ in 0..50 {
            s_water.update(&ok_state, &CarInputs::default(), 0.1);
        }
        let submerged = VehicleState {
            water_depth_m: 0.75,
            ..VehicleState::default()
        };
        let mut water_sent_heli = false;
        for _ in 0..14 {
            let evs = s_water.update(&submerged, &CarInputs::default(), 0.1);
            water_sent_heli |= evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)));
        }
        assert!(
            matches!(s_water.phase, StagePhase::Running) && s_water.offstage_retire_countdown_s.is_some(),
            "A4-O2-3: deep-water stuck must arm 1.0 s OffStage countdown before finishing"
        );
        for _ in 0..15 {
            let evs = s_water.update(&submerged, &CarInputs::default(), 0.1);
            water_sent_heli |= evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)));
        }
        assert!(matches!(
            s_water.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::OffStage)
        ));
        assert!(!water_sent_heli, "A4-O2-3: case 4 OffStage retirement must NOT emit SendHeli");
        // Rally School (`is_rally_school == true`) aborts deep-water stuck immediately on trigger.
        let mut s_water_school = make_sess();
        s_water_school.mode_allows_outside_assistance = false;
        s_water_school.is_rally_school = true;
        for _ in 0..50 {
            s_water_school.update(&ok_state, &CarInputs::default(), 0.1);
        }
        for _ in 0..15 {
            s_water_school.update(&submerged, &CarInputs::default(), 0.1);
        }
        assert!(matches!(
            s_water_school.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::OffStage)
        ));
        // `reset()` clears `total_steps`, `offstage_retire_countdown_s`, `terminal_damage_timer_s`,
        // and `water_stuck_timer_s`.
        let mut s_rst = make_sess();
        s_rst.update(&submerged, &CarInputs::default(), 0.2);
        s_rst.arm_offstage_retire();
        assert!(s_rst.total_steps > 0);
        assert!(s_rst.offstage_retire_countdown_s.is_some());
        assert!(s_rst.water_stuck_timer_s > 0.0);
        s_rst.reset();
        assert_eq!(s_rst.total_steps, 0);
        assert_eq!(s_rst.offstage_retire_countdown_s, None);
        assert_eq!(s_rst.terminal_damage_timer_s, 0.0);
        assert_eq!(s_rst.water_stuck_timer_s, 0.0);
    }

    #[test]
    fn damage_speech_dedup_impact_reaction_wrong_way_and_send_heli() {
        let samples: Vec<DrivelineSample> = (0..100)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 0.0,
            split1_m: Some(150.0),
            split2_m: Some(300.0),
            finish_m: 450.0,
            stop_control_m: Some(490.0),
        };
        let sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        let mut sess = StageSession::from_parts(
            "SpeechTest".to_string(),
            0,
            dl,
            markers,
            sched,
            Vec3::ZERO,
            true,
        );

        // Step 1 warm-up with healthy car.
        let mut st = VehicleState {
            engine_coolant_temp_k: 360.0,
            gearbox_health: 1.0,
            ..VehicleState::default()
        };
        let ev1 = sess.update(&st, &CarInputs::default(), 0.05);
        assert!(ev1.is_empty());

        // Overheat coolant (> 393.15 K = 120°C): fires WaterTemp ONCE, never duplicates.
        st.engine_coolant_temp_k = 398.0;
        let ev2 = sess.update(&st, &CarInputs::default(), 0.05);
        assert_eq!(
            ev2.iter()
                .filter(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::WaterTemp)))
                .count(),
            1
        );
        let ev3 = sess.update(&st, &CarInputs::default(), 0.05);
        assert!(
            !ev3.iter()
                .any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::WaterTemp)))
        );

        // Full reset clears spoken_damage_mask.
        sess.reset();
        assert_eq!(sess.spoken_damage_mask, 0);

        // ImpactReaction: < 8000 N·s silent, >= 8000 N·s fires once then respects 2.5 s cooldown.
        for _ in 0..6 {
            let mut mild = VehicleState {
                last_impact_impulse_ns: 6000.0,
                ..VehicleState::default()
            };
            let evs = sess.update(&mild, &CarInputs::default(), 0.05);
            assert!(!evs.iter().any(|e| matches!(e, StageEvent::ImpactReaction { .. })));
            mild.last_impact_impulse_ns = 0.0;
        }
        let heavy = VehicleState {
            last_impact_impulse_ns: 9500.0,
            ..VehicleState::default()
        };
        let ev_hit = sess.update(&heavy, &CarInputs::default(), 0.05);
        assert!(ev_hit.iter().any(|e| matches!(e, StageEvent::ImpactReaction { .. })));
        let ev_hit_cd = sess.update(&heavy, &CarInputs::default(), 0.05);
        assert!(!ev_hit_cd.iter().any(|e| matches!(e, StageEvent::ImpactReaction { .. })));

        // WrongWay: car facing +Y (opposite NEG_Y driveline) moving > 2.5 m/s for >= 2.0 s.
        let wrong_car = VehicleState {
            orientation_phys: glam::Quat::from_rotation_z(std::f32::consts::PI),
            linear_vel_phys: Vec3::new(0.0, 8.0, 0.0),
            ..VehicleState::default()
        };
        let mut saw_wrong_way = false;
        for _ in 0..25 {
            let evs = sess.update(&wrong_car, &CarInputs::default(), 0.1);
            if evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::WrongWay)))
            {
                saw_wrong_way = true;
            }
        }
        assert!(saw_wrong_way, "sustained opposite driving must emit WrongWay");

        // SendHeli fires strictly on Champion-tier SpectatorIncident (`case 3`, `RBR!0x00577570`),
        // NOT on stopped non-drivable standstill (`A4-O2-1`).
        sess.assistance_rule = OutsideAssistanceRule::SeasonTier(3);
        let spec_out = sess.handle_spectator_incident();
        assert!(matches!(
            spec_out,
            Some(SpectatorIncidentOutcome::RescueHelicopterArmed {
                event: StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli),
            })
        ));

        // RA-10 + A4-O3-3: Bump-stop `StageEvent::SuspensionHit` (`compression_ratio > 0.80`) +
        // exact retail `CCarDamageSpeech` triggers (`RBR!0x004ae260..0x004ae589`, `0x004ef5f0`):
        // - `BatteryFlat`: `battery_health * 12.0 <= 6.0` (no `!starter_intact` trigger)
        // - `EngineFire`: `engine_fire_triggered` only (no synthetic `!is_engine_alive() && temp`)
        // - `SuspensionBroke`: `damper_fade >= 1.0` only (no `0.85` / `top_mount_damage` heuristic)
        // - `LostBrakes`: `!brake_circuit_intact` only (no pad-fade heuristic)
        // - `ProblemEngine` & `SteeringBroke`: 0 retail callers.
        sess.reset();
        let mut st_ra10 = VehicleState::default();
        for _ in 0..6 {
            let _ = sess.update(&st_ra10, &CarInputs::default(), 0.05);
        }
        st_ra10.wheels[0].grounded = true;
        st_ra10.wheels[0].compression_ratio = 0.92;
        st_ra10.damage.starter_intact = false;
        st_ra10.damage.battery_health = 0.60; // > 0.50 -> must NOT emit BatteryFlat
        st_ra10.damage.oil_pump_health = 0.05;
        st_ra10.engine_temp_k = 415.0; // dead+hot without CSigEngineFire -> must NOT emit EngineFire/ProblemEngine
        st_ra10.damage.damper_fade[0] = 0.90; // < 1.0 -> must NOT emit SuspensionBroke
        st_ra10.damage.top_mount_damage_side[0] = 0.95; // must NOT emit SteeringBroke
        st_ra10.wheels[0].brake_cof_live = 0.05; // brake_circuit_intact = true -> must NOT emit LostBrakes
        st_ra10.damage.gearbox_health = 0.15; // static low gearbox_health -> must NOT emit GearboxBroke
        st_ra10.damage.gear_health[0] = 0.0; // static broken Reverse while engaged -> must NOT emit GearboxBroke
        let ev_no_heur = sess.update(
            &st_ra10,
            &CarInputs {
                brake: 0.8,
                ..CarInputs::default()
            },
            0.05,
        );
        assert!(
            ev_no_heur.iter().any(|e| matches!(e, StageEvent::SuspensionHit { intensity, .. } if *intensity > 0.4)),
            "RA-10: compression_ratio > 0.80 must emit SuspensionHit, got {ev_no_heur:?}"
        );
        assert!(
            !ev_no_heur.iter().any(|e| matches!(e, StageEvent::DamageSpeech(_))),
            "A4-O3-3 / A4-R3-1: non-retail heuristics and static gear_health<=0 must not emit DamageSpeech, got {ev_no_heur:?}"
        );

        st_ra10.damage.battery_health = 0.50; // 0.50 * 12.0 == 6.0 <= 6.0 -> BatteryFlat
        st_ra10.damage.engine_fire_triggered = true; // CSigEngineFire -> EngineFire
        st_ra10.damage.damper_fade[0] = 1.0; // blown damper -> SuspensionBroke
        st_ra10.damage.brake_circuit_intact = false; // circuit failure -> LostBrakes
        st_ra10.damage.gear_health = [0.25; 10]; // > 0.0, yet pop-out rattle triggers GearboxBroke (`0x004ae510`)
        st_ra10.gear_popout_rattle_rads = 42.0;
        let ev_ra10 = sess.update(&st_ra10, &CarInputs::default(), 0.05);
        assert!(
            ev_ra10.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::BatteryFlat))),
            "A4-O3-3: battery_health <= 0.50 must emit BatteryFlat, got {ev_ra10:?}"
        );
        assert!(
            ev_ra10.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::EngineFire))),
            "A4-O3-3: engine_fire_triggered must emit EngineFire, got {ev_ra10:?}"
        );
        assert!(
            ev_ra10.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::SuspensionBroke))),
            "A4-O3-3: damper_fade >= 1.0 must emit SuspensionBroke, got {ev_ra10:?}"
        );
        assert!(
            ev_ra10.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::LostBrakes))),
            "A4-O3-3: !brake_circuit_intact must emit LostBrakes, got {ev_ra10:?}"
        );
        assert!(
            ev_ra10.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::GearboxBroke))),
            "A4-R3-1: torque-overload pop-out rattle (`0x004ae510`) must emit GearboxBroke even with gear_health > 0, got {ev_ra10:?}"
        );

        // Also verify `!gear_actuator_intact` (`0x004ef666`) emits `GearboxBroke` independently.
        sess.reset();
        let mut st_act = VehicleState::default();
        for _ in 0..6 {
            let _ = sess.update(&st_act, &CarInputs::default(), 0.05);
        }
        st_act.damage.gear_actuator_intact = false;
        let ev_act = sess.update(&st_act, &CarInputs::default(), 0.05);
        assert!(
            ev_act.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::GearboxBroke))),
            "A4-R3-1: !gear_actuator_intact (`0x004ef666`) must emit GearboxBroke, got {ev_act:?}"
        );

        // `A4-R3-2`: End-to-end 60 Hz `VehicleSim::update` (`auto_shift: true`, Realistic
        // torque-overload pop-out with `gear_health[2] = 0.02 > 0.0`) -> `StageSession::update`
        // must emit `DamageSpeechKind::GearboxBroke` cleanly across substeps.
        sess.reset();
        let empty_pop = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg_pop = rbr_physics::CarPhysicsConfig::from_documents(
            "stage_loop_popout".to_string(),
            rbr_physics::StageSurface::Tarmac,
            &empty_pop,
            &empty_pop,
            None,
            None,
        )
        .unwrap();
        cfg_pop.drive.gear_torque_limits = vec![(-500.0, 500.0); 8];
        let stage_pop =
            rbr_physics::flat_test_stage_with_surfaces(0, rbr_physics::SurfaceDatabase::default());
        let mut sim_pop = rbr_physics::VehicleSim::new(
            cfg_pop,
            rbr_physics::TyreCompound::default_for(rbr_physics::StageSurface::Tarmac),
            &stage_pop,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::NEG_Y,
        );
        let mut gh_pop = [1.0f32; 10];
        gh_pop[2] = 0.02;
        let dmg_pop = rbr_physics::VehicleDamageState {
            damage_difficulty: rbr_physics::DamageDifficulty::Realistic as u8,
            gear_health: gh_pop,
            ..rbr_physics::VehicleDamageState::default()
        };
        sim_pop.set_damage(dmg_pop);
        for _ in 0..6 {
            let _ = sess.update(&VehicleState::default(), &CarInputs::default(), 0.05);
        }
        sim_pop.powertrain.current_gear = 2;
        sim_pop.powertrain.target_gear = 2;
        sim_pop.powertrain.gear_engaged = true;
        sim_pop.powertrain.gear_sync_dirty = false;
        sim_pop.powertrain.engine_omega = 400.0;
        let pop_in = CarInputs {
            throttle: 1.0,
            auto_shift: true,
            ..CarInputs::default()
        };
        sim_pop.update(&stage_pop, pop_in, 1.0 / 60.0);
        let ev_e2e = sess.update(&sim_pop.state, &pop_in, 1.0 / 60.0);
        assert!(
            ev_e2e.iter().any(|e| matches!(e, StageEvent::DamageSpeech(DamageSpeechKind::GearboxBroke))),
            "A4-R3-2: end-to-end 60 Hz auto_shift Realistic pop-out must emit GearboxBroke, got {ev_e2e:?}"
        );
    }

    #[test]
    fn heldout_rerbr_wave6_low_gameplay_wrong_way_rg14() {
        let samples: Vec<DrivelineSample> = (0..40)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(60.0),
            split2_m: Some(120.0),
            finish_m: 180.0,
            stop_control_m: Some(195.0),
        };
        let sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        let mut sess = StageSession::from_parts(
            "test_rg14".to_string(),
            0,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -30.0, 0.0),
            true,
        );
        // Move past start into Running phase.
        let mut v = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -30.0, 0.0),
            orientation_phys: glam::Quat::from_rotation_z(std::f32::consts::PI), // facing +Y (rear faces -Y = driveline!)
            linear_vel_phys: Vec3::new(0.0, 2.8, 0.0), // 2.8 m/s <= 3.0 m/s threshold
            ..VehicleState::default()
        };
        let _ = sess.update(&v, &CarInputs::default(), 0.05);
        assert!(
            !sess.wrong_way_active,
            "RG-14: wrong_way_active must stay false at 2.8 m/s (<= 3.0 m/s retail threshold)"
        );

        // Exceed 3.0 m/s in opposite direction -> immediate CHUD+0x150 wrong_way_active = true!
        v.linear_vel_phys = Vec3::new(0.0, 3.2, 0.0);
        let _ = sess.update(&v, &CarInputs::default(), 0.05);
        assert!(
            sess.wrong_way_active,
            "RG-14: wrong_way_active must activate immediately at 3.2 m/s opposite heading"
        );
    }

    #[test]
    fn retail_car_flip_and_rescue_helicopter_timelines_fade_lock_and_events() {
        let samples: Vec<DrivelineSample> = (0..120)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(200.0),
            split2_m: Some(400.0),
            finish_m: 580.0,
            stop_control_m: Some(590.0),
        };
        let sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        let mut sess = StageSession::from_parts(
            "test_living_world".to_string(),
            41,
            dl.clone(),
            markers,
            sched,
            Vec3::new(0.0, -30.0, 0.0),
            true,
        );

        // 1. Rollover flip_mode = 1 after >1.0 s with <3 wheels grounded, plus 4.5 s fade & events.
        let mut v_air = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -30.0, 0.5),
            ..VehicleState::default()
        };
        for w in &mut v_air.wheels {
            w.grounded = false;
        }
        for _ in 0..150 {
            let _ = sess.update(&v_air, &CarInputs::default(), 1.0 / 60.0);
        }
        assert!(sess.rollover_timer_s > 1.0 && sess.race_time_s > CALL_FOR_HELP_MIN_RACE_TIME_S);
        sess.trigger_call_for_help_at_velocity(Vec3::ZERO)
            .expect("CFH allowed");
        assert_eq!(sess.outside_assistance_flip_mode, Some(1));
        assert!((sess.control_lock_remaining_s - 4.0).abs() < 1e-4);

        let mut saw_reset = false;
        let mut saw_flip_start = false;
        let mut saw_flip_end = false;
        let mut max_fade_before_1s = 0.0f32;
        let mut min_fade_mid = 1.0f32;
        let mut max_fade_tail = 0.0f32;
        for step in 0..300 {
            let evs = sess.update(&v_air, &CarInputs::default(), 1.0 / 60.0);
            let age = (step + 1) as f32 / 60.0;
            if age < 1.0 {
                max_fade_before_1s = max_fade_before_1s.max(sess.screen_fade_alpha());
            } else if age > 1.2 && age < 3.3 {
                min_fade_mid = min_fade_mid.min(sess.screen_fade_alpha());
            } else if age > 4.05 && age < 4.45 {
                max_fade_tail = max_fade_tail.max(sess.screen_fade_alpha());
            }
            for ev in evs {
                match ev {
                    StageEvent::OutsideAssistanceCarReset { .. } => saw_reset = true,
                    StageEvent::SpectatorFlipStart { flip_mode: 1, .. } => saw_flip_start = true,
                    StageEvent::SpectatorFlipEnd => saw_flip_end = true,
                    _ => {}
                }
            }
        }
        assert!(saw_reset && saw_flip_start && saw_flip_end);
        assert!(max_fade_before_1s >= 0.99 && min_fade_mid <= 0.01 && max_fade_tail >= 0.99);
        assert_eq!(sess.control_lock_remaining_s, 0.0);

        // 2. Roadside push flip_mode 3 (nose away from road) vs 2 (nose toward road / dist <= 2 m).
        assert_eq!(
            compute_outside_assistance_flip_mode(0.0, Vec3::new(0.0, -4.0, 0.0), Vec3::NEG_Y, Vec3::ZERO),
            3
        );
        assert_eq!(
            compute_outside_assistance_flip_mode(0.0, Vec3::new(0.0, 4.0, 0.0), Vec3::NEG_Y, Vec3::ZERO),
            2
        );

        // 3. Rescue Helicopter Champion tier: 24.0 s countdown, 30 s control lock, retail
        // `0x0049c1c0` fade curve (`0..0.5` opaque, `0.5..2.5` fade-in, `22..24` fade-out), retire.
        assert_eq!(compute_rescue_heli_fade_alpha(0.0), 1.0);
        assert_eq!(compute_rescue_heli_fade_alpha(0.49), 1.0);
        assert!((compute_rescue_heli_fade_alpha(1.5) - 0.5).abs() < 1e-4);
        assert_eq!(compute_rescue_heli_fade_alpha(2.5), 0.0);
        assert_eq!(compute_rescue_heli_fade_alpha(22.0), 0.0);
        assert!((compute_rescue_heli_fade_alpha(23.0) - 0.5).abs() < 1e-4);
        assert_eq!(compute_rescue_heli_fade_alpha(24.0), 1.0);
        sess.reset();
        sess.assistance_rule = OutsideAssistanceRule::SeasonTier(3);
        let outcome = sess
            .handle_spectator_incident()
            .expect("Champion spectator incident");
        assert!(matches!(outcome, SpectatorIncidentOutcome::RescueHelicopterArmed { .. }));
        assert!(sess.is_rescue_helicopter_active());
        assert!((sess.control_lock_remaining_s - 30.0).abs() < 1e-4);
        assert!(sess.screen_fade_alpha() >= 0.99);
        let mut saw_mid_clear = false;
        let mut saw_tail_fade = false;
        for _ in 0..(24 * 60 + 5) {
            let _ = sess.update(&v_air, &CarInputs::default(), 1.0 / 60.0);
            if sess.rescue_heli_elapsed_s > 3.0 && sess.rescue_heli_elapsed_s < 20.0 {
                saw_mid_clear |= sess.rescue_heli_fade_alpha < 0.01;
            }
            if sess.rescue_heli_elapsed_s > 23.0 && sess.rescue_heli_elapsed_s < 23.99 {
                saw_tail_fade |= sess.rescue_heli_fade_alpha > 0.5;
            }
        }
        assert!(saw_mid_clear && saw_tail_fade);
        assert!(matches!(
            sess.phase,
            StagePhase::Finished(StageResult {
                retired_reason: Some(StageRetireReason::SpectatorIncident),
                ..
            })
        ));
    }

    #[test]
    fn audit_c_h7_reset_stop_control_and_finish_clear_cinematics_and_control_lock() {
        let samples: Vec<DrivelineSample> = (0..120)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 5.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(200.0),
            split2_m: Some(400.0),
            finish_m: 580.0,
            stop_control_m: Some(590.0),
        };
        let sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        let mut sess = StageSession::from_parts(
            "audit_c_h7".to_string(),
            41,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -10.0, 0.0),
            true,
        );

        // 1. Reset during active Rescue Helicopter clears fade, heli elapsed, and control lock.
        sess.assistance_rule = OutsideAssistanceRule::SeasonTier(3);
        assert!(sess.handle_spectator_incident().is_some());
        assert!(sess.is_rescue_helicopter_active());
        assert!(sess.control_lock_remaining_s > 0.0);
        assert!(sess.screen_fade_alpha() > 0.0);
        sess.reset();
        assert!(!sess.is_rescue_helicopter_active());
        assert_eq!(sess.control_lock_remaining_s, 0.0);
        assert_eq!(sess.screen_fade_alpha(), 0.0);
        assert_eq!(sess.rescue_heli_elapsed_s, 0.0);
        assert!(!sess.outside_assistance_flip_active);

        // 2. `finish_now()` during active Car-Flip clears flip/fade/control lock.
        let mut v_air = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -15.0, 0.5),
            ..VehicleState::default()
        };
        for w in &mut v_air.wheels {
            w.grounded = false;
        }
        for _ in 0..150 {
            let _ = sess.update(&v_air, &CarInputs::default(), 1.0 / 60.0);
        }
        sess.trigger_call_for_help_at_velocity(Vec3::ZERO)
            .expect("CFH allowed");
        for _ in 0..90 {
            let _ = sess.update(&v_air, &CarInputs::default(), 1.0 / 60.0);
        }
        assert!(sess.outside_assistance_flip_active);
        assert!(sess.control_lock_remaining_s > 0.0);
        assert!(sess.finish_now().is_some());
        assert!(!sess.outside_assistance_flip_active);
        assert_eq!(sess.outside_assistance_flip_mode, None);
        assert_eq!(sess.control_lock_remaining_s, 0.0);
        assert_eq!(sess.screen_fade_alpha(), 0.0);

        // 3. `enter_stop_control()` (crossing finish with stop_control_enabled) clears active heli/fade/lock.
        sess.reset();
        sess.stop_control_enabled = true;
        sess.stop_control_sphere = Some(rbr_formats::dls::DlsSphere {
            center: [0.0, -590.0, 0.0],
            radius: 10.0,
        });
        sess.assistance_rule = OutsideAssistanceRule::SeasonTier(3);
        assert!(sess.handle_spectator_incident().is_some());
        assert!(sess.is_rescue_helicopter_active());
        for y in (25..=590).step_by(15) {
            let v_step = VehicleState {
                cog_pos_phys: Vec3::new(0.0, -(y as f32), 0.0),
                ..VehicleState::default()
            };
            let _ = sess.update(&v_step, &CarInputs::default(), 1.0 / 60.0);
        }
        assert!(matches!(sess.phase, StagePhase::StopControl { .. }));
        assert!(!sess.is_rescue_helicopter_active());
        assert_eq!(sess.control_lock_remaining_s, 0.0);
        assert_eq!(sess.screen_fade_alpha(), 0.0);
    }

    #[test]
    fn btb_stage_suppresses_wrong_way_and_offstage_warning_timers_per_rbr_rx_0x1000d870() {
        let samples: Vec<crate::driveline::DrivelineSample> = (0..=60)
            .map(|i| crate::driveline::DrivelineSample {
                distance_m: i as f32 * 10.0,
                position: Vec3::new(0.0, -(i as f32) * 10.0, 0.0),
                tangent: Vec3::NEG_Y,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(200.0),
            split2_m: Some(400.0),
            finish_m: 580.0,
            stop_control_m: None,
        };
        let sched = PaceNoteScheduler::new(
            Vec::new(),
            PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
        );
        let mut sess = StageSession::from_parts(
            "btb_test".to_string(),
            41,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -10.0, 0.0),
            true,
        );
        sess.is_btb_stage = true;
        // Drive backwards at 10 m/s with brake_wall_respawn_hit = true: BTB must suppress both
        // wrong_way_active / WrongWay speech AND offstage auto-retire (`rbr_rx.dll!0x1000d870`/`0x1000d8b0`).
        let mut v_rev = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -200.0, 0.0),
            orientation_phys: glam::Quat::from_rotation_z(std::f32::consts::PI),
            linear_vel_phys: Vec3::new(0.0, 10.0, 0.0),
            brake_wall_respawn_hit: true,
            ..VehicleState::default()
        };
        v_rev.wheels.iter_mut().for_each(|w| w.grounded = true);
        let mut saw_wrong_way = false;
        for _ in 0..180 {
            let evs = sess.update(&v_rev, &CarInputs::default(), 1.0 / 60.0);
            if evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::WrongWay)))
            {
                saw_wrong_way = true;
            }
        }
        assert!(!sess.wrong_way_active, "BTB stage must suppress wrong_way_active");
        assert!(!saw_wrong_way, "BTB stage must suppress WrongWay audio callout");
        assert!(
            matches!(sess.phase, StagePhase::Running),
            "BTB stage must suppress off-stage auto-retire"
        );
    }

    #[test]
    fn pacenote_ini_no_wrong_way_suppresses_wrong_way_on_classic_stage() {
        let samples: Vec<DrivelineSample> = (0..=60)
            .map(|i| DrivelineSample {
                distance_m: i as f32 * 10.0,
                position: Vec3::new(0.0, -(i as f32 * 10.0), 0.0),
                tangent: Vec3::new(0.0, -1.0, 0.0),
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(200.0),
            split2_m: Some(400.0),
            finish_m: 580.0,
            stop_control_m: None,
        };
        let mut cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        cat.ini_settings.no_wrong_way = true;
        let sched = PaceNoteScheduler::new(Vec::new(), cat);
        let mut sess = StageSession::from_parts(
            "classic_no_wrong_way".to_string(),
            41,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -10.0, 0.0),
            true,
        );
        assert!(!sess.is_btb_stage);
        assert!(sess.no_wrong_way);
        let mut v_rev = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -200.0, 0.0),
            orientation_phys: glam::Quat::from_rotation_z(std::f32::consts::PI),
            linear_vel_phys: Vec3::new(0.0, 10.0, 0.0),
            ..VehicleState::default()
        };
        v_rev.wheels.iter_mut().for_each(|w| w.grounded = true);
        for _ in 0..180 {
            let evs = sess.update(&v_rev, &CarInputs::default(), 1.0 / 60.0);
            assert!(
                !evs.iter()
                    .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::WrongWay))),
                "noWrongWay=1 must suppress WrongWay speech"
            );
        }
        assert!(
            !sess.wrong_way_active,
            "noWrongWay=1 must suppress wrong_way_active on classic stages"
        );
    }

    #[test]
    fn stage1b1_m9_outside_assistance_flip_mode_uses_body_forward_and_retail_polarity() {
        // Retail `RBR!0x004e7910` + `0x004e8e6b` (`neg eax; sbb eax, eax; add eax, 3`):
        // - `dist <= 2.0` -> `0x004e7910` returns `1` -> `flip_mode = 2`.
        assert_eq!(
            compute_outside_assistance_flip_mode(0.0, Vec3::new(1.0, 0.0, 0.0), Vec3::NEG_Y, Vec3::ZERO),
            2,
            "M9: dist <= 2.0 must return flip_mode 2 (push forward)"
        );
        // - `dist > 2.0` with car nose (`Vec3::NEG_Y`) pointing directly away from driveline
        //   (`offset = (0, -5, 0)`, `dot(NEG_Y, NEG_Y) = +1.0 > 0.35`): `0x004e7910` returns `0` -> `flip_mode = 3`.
        assert_eq!(
            compute_outside_assistance_flip_mode(0.0, Vec3::new(0.0, -5.0, 0.0), Vec3::NEG_Y, Vec3::ZERO),
            3,
            "M9: nose pointing away from road (dot > 0.35) must return flip_mode 3 (push backwards)"
        );
        // - `dist > 2.0` with car nose (`Vec3::NEG_Y`) pointing toward driveline
        //   (`offset = (0, +5, 0)`, `dot(NEG_Y, Y) = -1.0 <= 0.35`): `0x004e7910` returns `1` -> `flip_mode = 2`.
        assert_eq!(
            compute_outside_assistance_flip_mode(0.0, Vec3::new(0.0, 5.0, 0.0), Vec3::NEG_Y, Vec3::ZERO),
            2,
            "M9: nose pointing toward road (dot <= 0.35) must return flip_mode 2 (push forwards)"
        );

        // Live `StageSession` seam: verify `StageSession::update` tracks `orientation_phys * Vec3::NEG_Y`
        // (body-forward, NOT body-left `Vec3::X`)!
        let samples: Vec<DrivelineSample> = (0..=60)
            .map(|i| DrivelineSample {
                distance_m: i as f32 * 10.0,
                position: Vec3::new(0.0, -(i as f32 * 10.0), 0.0),
                tangent: Vec3::new(0.0, -1.0, 0.0),
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: Some(200.0),
            split2_m: Some(400.0),
            finish_m: 580.0,
            stop_control_m: None,
        };
        let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let sched = PaceNoteScheduler::new(Vec::new(), cat);
        let mut sess = StageSession::from_parts(
            "flip_mode_test".to_string(),
            10,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -10.0, 0.0),
            true,
        );
        // Driveline runs along -Y at x=0. Place car at x=+5 (offset = (+5, 0, 0) away from road).
        // Yaw car +90 deg (`Quat::from_rotation_z(+FRAC_PI_2)`): body-forward `rot * NEG_Y = (+1, 0, 0)`
        // points directly AWAY from road (`dot = +1.0 > 0.35`) -> must select `flip_mode == 3`!
        sess.phase = StagePhase::Running;
        sess.race_time_s = 10.0;
        let mut v_away = VehicleState {
            cog_pos_phys: Vec3::new(5.0, -15.0, 0.0),
            orientation_phys: glam::Quat::from_rotation_z(std::f32::consts::FRAC_PI_2),
            linear_vel_phys: Vec3::ZERO,
            ..VehicleState::default()
        };
        v_away.wheels.iter_mut().for_each(|w| w.grounded = true);
        let _ = sess.update(&v_away, &CarInputs::default(), 0.02);
        assert!(
            sess.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some(),
            "CFH must succeed once running past min race time"
        );
        assert_eq!(
            sess.outside_assistance_flip_mode,
            Some(3),
            "M9: StageSession CFH with nose pointing away from road must select flip_mode 3"
        );
        // Now rotate 180 deg (`Quat::from_rotation_z(-FRAC_PI_2)` -> nose pointing TOWARD road `(-1,0,0)`):
        // must select `flip_mode == 2`!
        sess.reset();
        sess.phase = StagePhase::Running;
        sess.race_time_s = 10.0;
        v_away.orientation_phys = glam::Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2);
        let _ = sess.update(&v_away, &CarInputs::default(), 0.02);
        assert!(sess.trigger_call_for_help_at_velocity(Vec3::ZERO).is_some());
        assert_eq!(
            sess.outside_assistance_flip_mode,
            Some(2),
            "M9: StageSession CFH with nose pointing toward road must select flip_mode 2"
        );
    }

    #[test]
    fn stage1b1_l6_wrong_way_active_preserves_retail_latch_below_3mps() {
        // Retail `RBR!0x005796d8..0x00579775`: once `CHUD+0x150` latches `true` (`speed > 3.0`
        // while facing and moving wrong-way), slowing to `<= 3.0 m/s` (`jbe 0x579775`) while
        // STILL moving and facing backwards MUST keep `wrong_way_active == true`.
        let samples: Vec<DrivelineSample> = (0..40)
            .map(|i| DrivelineSample {
                distance_m: i as f32 * 10.0,
                position: Vec3::new(0.0, -(i as f32 * 10.0), 0.0),
                tangent: Vec3::new(0.0, -1.0, 0.0),
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 10.0,
            split1_m: None,
            split2_m: None,
            finish_m: 380.0,
            stop_control_m: None,
        };
        let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
        let sched = PaceNoteScheduler::new(Vec::new(), cat);
        let mut sess = StageSession::from_parts(
            "wrong_way_latch".to_string(),
            10,
            dl,
            markers,
            sched,
            Vec3::new(0.0, -50.0, 0.0),
            true,
        );
        sess.phase = StagePhase::Running;
        let facing_backwards = glam::Quat::from_rotation_z(std::f32::consts::PI);
        let mut v = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -50.0, 0.0),
            orientation_phys: facing_backwards,
            linear_vel_phys: Vec3::new(0.0, 5.0, 0.0), // opposite driveline (-Y) at 5 m/s
            ..VehicleState::default()
        };
        sess.update(&v, &CarInputs::default(), 0.05);
        sess.update(&v, &CarInputs::default(), 0.05);
        assert!(sess.wrong_way_active, "must latch true at 5.0 m/s backwards");

        // Decelerate to 2.0 m/s still facing & moving backwards -> must stay latched true!
        v.linear_vel_phys = Vec3::new(0.0, 2.0, 0.0);
        sess.update(&v, &CarInputs::default(), 0.05);
        assert!(
            sess.wrong_way_active,
            "L6: RBR!0x0057975d must preserve latched wrong_way_active at 2.0 m/s (<= 3.0 m/s)"
        );

        // Now move forward (dot(vel, fwd) >= 0) -> must clear immediately!
        v.linear_vel_phys = Vec3::new(0.0, -1.0, 0.0);
        sess.update(&v, &CarInputs::default(), 0.05);
        assert!(
            !sess.wrong_way_active,
            "L6: moving along driveline must clear latched wrong_way_active"
        );
    }

    #[test]
    fn mechanical_drivability_retirement_after_26_stopped_ticks_and_cfh_bit15_ground_gates() {
        let samples: Vec<DrivelineSample> = (0..40)
            .map(|i| DrivelineSample {
                distance_m: i as f32 * 10.0,
                position: Vec3::new(0.0, -(i as f32) * 10.0, 0.0),
                tangent: Vec3::NEG_Y,
            })
            .collect();
        let make_session = || {
            let dl = DrivelineTrack::from_samples(samples.clone());
            let markers = DlsStageMarkers {
                start_m: 10.0,
                split1_m: None,
                split2_m: None,
                finish_m: 380.0,
                stop_control_m: None,
            };
            let cat = PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent"));
            let sched = PaceNoteScheduler::new(Vec::new(), cat);
            let mut s = StageSession::from_parts(
                "retire_cfh_test".to_string(),
                10,
                dl,
                markers,
                sched,
                Vec3::new(0.0, -20.0, 0.0),
                true,
            );
            s.phase = StagePhase::Running;
            s
        };

        // 1. Healthy stationary car (`is_mechanically_drivable = true`) NEVER retires after 25 s,
        //    and activates `cfh_prompt_active` after 26 stopped ticks (`~18.06 s`).
        let mut s_ok = make_session();
        let v_ok = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -20.0, 0.0),
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        for _ in 0..250 {
            let _ = s_ok.update(&v_ok, &CarInputs::default(), 0.1);
        }
        assert!(matches!(s_ok.phase, StagePhase::Running), "drivable car must NOT retire");
        assert!(s_ok.stopped_ticks > STOPPED_RETIRE_TICKS_NGP);
        assert!(s_ok.cfh_prompt_active, "stopped drivable car must surface CFH prompt");

        // 2. Non-drivable car (`is_mechanically_drivable = false` with ALIVE engine, e.g. broken
        //    gear actuator / 3 broken driveshafts, `A4-O2-1` `RBR!0x004e9bc6 -> 0x005735b0`):
        //    on the 26th stopped tick (~18.06 s) shows `MSG_DAMAGE_PC` (`4.0 s`) and suppresses
        //    CFH while remaining `StagePhase::Running` (no auto-retire, no `SendHeli`).
        let mut s_dead = make_session();
        let v_dead = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -20.0, 0.0),
            is_mechanically_drivable: false,
            ..VehicleState::default()
        };
        let dt = 0.05;
        let mut banner_at_s = None;
        let mut sent_heli = false;
        for step in 1..=500 {
            let evs = s_dead.update(&v_dead, &CarInputs::default(), dt);
            if evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)))
            {
                sent_heli = true;
            }
            if banner_at_s.is_none()
                && s_dead.banner.as_ref().is_some_and(|b| b.title == "CAR DAMAGED")
            {
                banner_at_s = Some(step as f32 * dt);
            }
        }
        let t_ban = banner_at_s.expect("non-drivable car must show MSG_DAMAGE_PC after 26 NGP stopped ticks");
        assert!(
            (17.9..=18.3).contains(&t_ban),
            "NGP 26 * (500/720) = 18.056 s MSG_DAMAGE_PC trigger expected, got {t_ban:.2} s"
        );
        assert!(matches!(s_dead.phase, StagePhase::Running), "A4-O2-1: standstill must not auto-retire");
        assert!(!s_dead.cfh_prompt_active, "A4-O2-1: standstill damage must suppress CFH prompt");
        assert!(!sent_heli, "A4-O2-1: standstill damage must NOT emit SendHeli");

        // 3. Exact `rbr_sse_non4gb:0x004e7730` CFH polarity & `.col` bit-15 ground raycast gates.
        //    (Use `s_ok`, which is Running at `race_time_s = 25.0 s >= 2.0 s`.)
        assert_eq!(
            s_ok.can_call_for_help_with_ground(
                Vec3::ZERO,
                Some(CallForHelpGroundProbe {
                    is_resetting_or_locked: true,
                    ..CallForHelpGroundProbe::default()
                })
            ),
            Err(CallForHelpRejectReason::ResetInProgress),
            "0x005293e0 nonzero MUST reject with ResetInProgress"
        );
        assert_eq!(
            s_ok.can_call_for_help_with_ground(
                Vec3::ZERO,
                Some(CallForHelpGroundProbe {
                    hit_flags: Some((true, false)),
                    ..CallForHelpGroundProbe::default()
                })
            ),
            Err(CallForHelpRejectReason::GroundBlocked),
            "low_bit15 (0x8000) MUST unconditionally reject CFH"
        );
        assert_eq!(
            s_ok.can_call_for_help_with_ground(
                Vec3::ZERO,
                Some(CallForHelpGroundProbe {
                    is_inverted: false,
                    hit_flags: Some((false, true)),
                    ..CallForHelpGroundProbe::default()
                })
            ),
            Ok(()),
            "high_bit15 (0x80000000) MUST allow CFH when upright"
        );
        assert_eq!(
            s_ok.can_call_for_help_with_ground(
                Vec3::ZERO,
                Some(CallForHelpGroundProbe {
                    is_inverted: true,
                    hit_flags: Some((false, true)),
                    ..CallForHelpGroundProbe::default()
                })
            ),
            Err(CallForHelpRejectReason::InvertedGroundBlocked),
            "high_bit15 (0x80000000) MUST reject CFH when inverted"
        );
        assert_eq!(
            s_ok.can_call_for_help_with_ground(
                Vec3::ZERO,
                Some(CallForHelpGroundProbe {
                    allow_cfh_anywhere: true,
                    is_inverted: true,
                    hit_flags: Some((true, true)),
                    ..CallForHelpGroundProbe::default()
                })
            ),
            Ok(()),
            "0x005666b0 allow_cfh_anywhere MUST bypass ground raycast flags"
        );

        // L4: `StageSession::update` honors `set_cfh_ground_probe` bit-15 no-CFH suppression.
        let mut s_blocked = make_session();
        s_blocked.set_cfh_ground_probe(Some(CallForHelpGroundProbe {
            hit_flags: Some((true, false)),
            ..CallForHelpGroundProbe::default()
        }));
        let parked = VehicleState {
            cog_pos_phys: Vec3::new(0.0, 20.0, 0.5),
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        let idle = CarInputs::default();
        for _ in 0..220 {
            let _ = s_blocked.update(&parked, &idle, 0.1);
        }
        assert!(
            !s_blocked.cfh_prompt_active,
            "L4: StageSession::update must suppress cfh_prompt_active on .col bit-15 no-CFH ground"
        );
    }

    #[test]
    fn residual_fatal_accel_water_cfh_mode_damage_rng_restore_and_ngp_split_catchup() {
        use rbr_physics::DamageDifficulty;

        // 1. Mode-to-damage-difficulty switch (`0x00567640`).
        assert_eq!(
            stage_damage_difficulty_for_mode(1, DamageDifficulty::Safe, DamageDifficulty::Realistic),
            DamageDifficulty::Safe
        );
        assert_eq!(
            stage_damage_difficulty_for_mode(3, DamageDifficulty::Safe, DamageDifficulty::Realistic),
            DamageDifficulty::Realistic
        );
        assert_eq!(
            stage_damage_difficulty_for_mode(6, DamageDifficulty::Off, DamageDifficulty::Off),
            DamageDifficulty::Safe
        );
        assert_eq!(
            stage_damage_difficulty_for_mode(7, DamageDifficulty::Safe, DamageDifficulty::Safe),
            DamageDifficulty::Reduced
        );
        assert_eq!(
            stage_damage_difficulty_for_mode(0, DamageDifficulty::Realistic, DamageDifficulty::Realistic),
            DamageDifficulty::Safe
        );

        let make_sess = || {
            let samples: Vec<DrivelineSample> = (0..100)
                .map(|i| DrivelineSample {
                    position: Vec3::new(0.0, -(i as f32) * 10.0, 0.0),
                    tangent: Vec3::NEG_Y,
                    distance_m: i as f32 * 10.0,
                })
                .collect();
            let dl = DrivelineTrack::from_samples(samples);
            let markers = DlsStageMarkers {
                start_m: 0.0,
                split1_m: Some(300.0),
                split2_m: Some(600.0),
                finish_m: 950.0,
                stop_control_m: Some(990.0),
            };
            StageSession::from_parts(
                "ResidualTest".into(),
                10,
                dl,
                markers,
                PaceNoteScheduler::new(
                    Vec::new(),
                    PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
                ),
                Vec3::ZERO,
                true,
            )
        };

        // 2. Stage-start RNG seed capture & deterministic restart restore (`0x00567811..0x005678a0`).
        let mut s_rng = make_sess();
        assert_eq!(s_rng.capture_or_restore_restart_rng_seed(false, 0xABCD_1234), 0xABCD_1234);
        assert_eq!(s_rng.capture_or_restore_restart_rng_seed(true, 0x9999_9999), 0xABCD_1234);
        assert_eq!(s_rng.capture_or_restore_restart_rng_seed(false, 0x5555_6666), 0x5555_6666);

        // 3. `DangerousAcceleration` (`A4-O2-2`, `RBR!0x004e9b33 -> CGameflow::OnRetireCar case 1`):
        //    outside Rally School arms the `24.0 s` Rescue Helicopter countdown (no `SendHeli`) and
        //    finishes with `TerminalDamage`; in Rally School aborts immediately.
        let mut s_fatal = make_sess();
        let ok = VehicleState {
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        for _ in 0..55 {
            s_fatal.update(&ok, &CarInputs::default(), 0.1);
        }
        let fatal_state = VehicleState {
            fatal_acceleration_triggered: true,
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        let mut fatal_heli_cue = false;
        for _ in 0..10 {
            let evs = s_fatal.update(&fatal_state, &CarInputs::default(), 0.1);
            fatal_heli_cue |= evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)));
        }
        assert!(
            matches!(s_fatal.phase, StagePhase::Running) && s_fatal.is_rescue_helicopter_active(),
            "A4-O2-2: DangerousAcceleration outside Rally School must arm 24.0 s Rescue Helicopter"
        );
        assert!(!fatal_heli_cue, "A4-O2-2: case 1 Rescue Helicopter must NOT emit SendHeli");
        for _ in 0..245 {
            let evs = s_fatal.update(&fatal_state, &CarInputs::default(), 0.1);
            fatal_heli_cue |= evs
                .iter()
                .any(|e| matches!(e, StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli)));
        }
        assert!(matches!(
            s_fatal.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::TerminalDamage)
        ));
        assert!(!fatal_heli_cue);

        let mut s_fatal_school = make_sess();
        s_fatal_school.is_rally_school = true;
        for _ in 0..55 {
            s_fatal_school.update(&ok, &CarInputs::default(), 0.1);
        }
        for _ in 0..10 {
            s_fatal_school.update(&fatal_state, &CarInputs::default(), 0.1);
        }
        assert!(matches!(
            s_fatal_school.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::TerminalDamage)
        ));

        // 4. Water-stuck (`>= 1.0 s`) defaults to allowing outside-assistance CFH reset
        //    (`RBR!0x00566640`, true for all modes except Champion Season) and retires ONLY
        //    when `mode_allows_outside_assistance` is explicitly set to `false`.
        let mut s_wcfh = make_sess();
        assert!(s_wcfh.mode_allows_outside_assistance);
        for _ in 0..55 {
            s_wcfh.update(&ok, &CarInputs::default(), 0.1);
        }
        let wet_stuck = VehicleState {
            water_depth_m: 0.75,
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        let mut saw_cfh_reset = false;
        for _ in 0..20 {
            let evs = s_wcfh.update(&wet_stuck, &CarInputs::default(), 0.1);
            if evs.iter().any(|e| matches!(e, StageEvent::CallForHelpReset { .. })) {
                saw_cfh_reset = true;
                break;
            }
        }
        assert!(saw_cfh_reset, "water-stuck with outside assistance allowed must trigger CFH reset");
        assert!(matches!(s_wcfh.phase, StagePhase::Running), "must not retire when CFH allowed");
        assert_eq!(s_wcfh.water_stuck_timer_s, 0.0);

        // 5. NGP `0x10007d20`/`0x10007fa0` single-tick ascending split + finish catch-up.
        let mut s_catch = {
            let samples: Vec<DrivelineSample> = (0..100)
                .map(|i| DrivelineSample {
                    position: Vec3::new(0.0, -(i as f32) * 2.0, 0.0),
                    tangent: Vec3::NEG_Y,
                    distance_m: i as f32 * 2.0,
                })
                .collect();
            let dl = DrivelineTrack::from_samples(samples);
            let markers = DlsStageMarkers {
                start_m: 0.0,
                split1_m: Some(6.0),
                split2_m: Some(12.0),
                finish_m: 18.0,
                stop_control_m: Some(120.0),
            };
            StageSession::from_parts(
                "CatchupTest".into(),
                10,
                dl,
                markers,
                PaceNoteScheduler::new(
                    Vec::new(),
                    PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
                ),
                Vec3::ZERO,
                true,
            )
        };
        let end_state = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -24.0, 0.0),
            is_mechanically_drivable: true,
            ..VehicleState::default()
        };
        let evs = s_catch.update(&end_state, &CarInputs::default(), 0.1);
        let split1_pos = evs
            .iter()
            .position(|e| matches!(e, StageEvent::SplitCrossed { split_index: 1, .. }));
        let split2_pos = evs
            .iter()
            .position(|e| matches!(e, StageEvent::SplitCrossed { split_index: 2, .. }));
        let finish_pos = evs
            .iter()
            .position(|e| matches!(e, StageEvent::StageFinished { .. }));
        assert!(
            matches!((split1_pos, split2_pos, finish_pos), (Some(a), Some(b), Some(c)) if a < b && b < c),
            "single-tick jump past split1/split2/finish must fire in strict ascending order: {evs:?}"
        );
    }

    #[test]
    fn outer_r1_a4_water_stuck_respects_control_lock_while_clearing_timer() {
        // A4-O1-3 (`RBR!0x004e9b6c..0x004e9b9d -> 0x005293e0`): when `water_stuck_timer_s >= 1.0`
        // while an outside-assistance `control_lock_remaining_s > 0.0` is already active, retail
        // clears `water_stuck_timer_s = 0.0` WITHOUT stacking a second recovery reset/penalty.
        let samples: Vec<DrivelineSample> = (0..100)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 2.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 2.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let markers = DlsStageMarkers {
            start_m: 0.0,
            split1_m: Some(60.0),
            split2_m: Some(120.0),
            finish_m: 180.0,
            stop_control_m: Some(200.0),
        };
        let mut sess = StageSession::from_parts(
            "WaterLockTest".into(),
            10,
            dl,
            markers,
            PaceNoteScheduler::new(
                Vec::new(),
                PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
            ),
            Vec3::ZERO,
            true,
        );
        sess.phase = StagePhase::Running;
        sess.race_time_s = 10.0;
        sess.stopped_ticks = 1;
        sess.stopped_prev_dist_m = 10.0;
        sess.stopped_sample_accum_s = 0.70;
        sess.mode_allows_outside_assistance = true;
        sess.water_stuck_timer_s = 1.25;
        sess.control_lock_remaining_s = 2.0;

        let submerged = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -10.0, 0.0),
            linear_vel_phys: Vec3::ZERO,
            is_mechanically_drivable: true,
            water_depth_m: 0.8,
            ..VehicleState::default()
        };
        let evs_locked = sess.update(&submerged, &CarInputs::default(), 0.05);
        assert_eq!(
            sess.water_stuck_timer_s, 0.0,
            "A4-O1-3: water_stuck_timer_s must clear even when control_lock_remaining_s > 0"
        );
        assert_eq!(
            sess.resets_count, 0,
            "A4-O1-3: must NOT re-trigger spectator recovery while control_lock_remaining_s > 0 (evs={evs_locked:?})"
        );

        // Once control lock expires, reaching `water_stuck_timer_s >= 1.0` triggers recovery normally.
        sess.control_lock_remaining_s = 0.0;
        sess.water_stuck_timer_s = 1.25;
        sess.stopped_ticks = 1;
        sess.stopped_sample_accum_s = 0.70;
        let _ = sess.update(&submerged, &CarInputs::default(), 0.05);
        assert_eq!(
            sess.resets_count, 1,
            "A4-O1-3: water-stuck recovery must trigger once control_lock_remaining_s <= 0"
        );
    }

    #[test]
    fn parked_a4_2_and_a4_4_rally_school_dead_banner_and_immediate_retire() {
        let samples: Vec<DrivelineSample> = (0..500)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32) * 2.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: i as f32 * 2.0,
            })
            .collect();
        let dl = DrivelineTrack::from_samples(samples);
        let mk_running = |is_school: bool, rule: OutsideAssistanceRule| {
            let mut s = StageSession::from_parts(
                "Rally School".to_string(),
                0,
                dl.clone(),
                DlsStageMarkers {
                    start_m: 0.0,
                    split1_m: None,
                    split2_m: None,
                    finish_m: 900.0,
                    stop_control_m: None,
                },
                PaceNoteScheduler::new(
                    Vec::new(),
                    PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
                ),
                Vec3::ZERO,
                true,
            );
            s.phase = StagePhase::Running;
            s.race_time_s = 10.0;
            s.is_rally_school = is_school;
            s.assistance_rule = rule;
            s
        };

        // 1. A4-2 (`RBR!0x00575623 -> 0x00575770[0] -> 0x0057572d`): stopped non-drivable car in
        //    Rally School shows `SCHOOL_DEAD_PC` ("PRESS ESCAPE TO TRY AGAIN."), whereas non-school
        //    shows `MSG_DAMAGE_PC` ("CAR IS TOO DAMAGED TO CONTINUE").
        let dead_car = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -10.0, 0.0),
            linear_vel_phys: Vec3::ZERO,
            is_mechanically_drivable: false,
            ..VehicleState::default()
        };
        let mut school_dead = mk_running(true, OutsideAssistanceRule::default());
        school_dead.stopped_prev_dist_m = 10.0;
        school_dead.stopped_ticks = STOPPED_RETIRE_TICKS_NGP;
        school_dead.stopped_sample_accum_s = STOPPED_SAMPLE_INTERVAL_S - 0.01;
        let _ = school_dead.update(&dead_car, &CarInputs::default(), 0.02);
        let sb = school_dead.banner.as_ref().expect("Rally School dead banner");
        assert_eq!(sb.subtitle, "PRESS ESCAPE TO TRY AGAIN.");
        assert!((sb.remaining_s - 4.0).abs() < 1e-4);

        let mut stage_dead = mk_running(false, OutsideAssistanceRule::default());
        stage_dead.stopped_prev_dist_m = 10.0;
        stage_dead.stopped_ticks = STOPPED_RETIRE_TICKS_NGP;
        stage_dead.stopped_sample_accum_s = STOPPED_SAMPLE_INTERVAL_S - 0.01;
        let _ = stage_dead.update(&dead_car, &CarInputs::default(), 0.02);
        let nb = stage_dead.banner.as_ref().expect("Normal stage dead banner");
        assert_eq!(nb.subtitle, "CAR IS TOO DAMAGED TO CONTINUE");

        // 2. A4-4 (`RBR!0x005662c0`): Rally School spectator incident (`case 3`, assistance closed)
        //    retires immediately instead of arming the 24.0 s Rescue Helicopter.
        let mut school_spec = mk_running(true, OutsideAssistanceRule::SeasonTier(3));
        let out = school_spec.handle_spectator_incident();
        assert!(
            matches!(
                out,
                Some(SpectatorIncidentOutcome::RetiredImmediately {
                    event: StageEvent::StageFinished { .. }
                })
            ),
            "A4-4: Rally School spectator retire must abort immediately, got {out:?}"
        );
        assert!(!school_spec.is_rescue_helicopter_active());
        assert!(matches!(
            school_spec.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::SpectatorIncident)
        ));

        let mut school_spec_trig = mk_running(true, OutsideAssistanceRule::SeasonTier(3));
        assert!(school_spec_trig.trigger_spectator_recovery().is_none());
        assert!(!school_spec_trig.is_rescue_helicopter_active());
        assert!(matches!(
            school_spec_trig.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::SpectatorIncident)
        ));

        // 3. A4-4 (`RBR!0x005662c0`): Rally School `brake_wall_respawn_hit` (`case 4`) aborts
        //    immediately on the same tick instead of arming the 1.0 s off-stage countdown.
        let mut school_wall = mk_running(true, OutsideAssistanceRule::default());
        let wall_car = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -10.0, 0.0),
            brake_wall_respawn_hit: true,
            ..VehicleState::default()
        };
        let evs = school_wall.update(&wall_car, &CarInputs::default(), 0.016);
        assert!(
            evs.iter().any(|e| matches!(e, StageEvent::StageFinished { .. })),
            "A4-4: Rally School brake_wall_respawn_hit must emit immediate OffStage retirement, got {evs:?}"
        );
        assert!(matches!(
            school_wall.phase,
            StagePhase::Finished(ref r) if r.retired_reason == Some(StageRetireReason::OffStage)
        ));
    }

    #[test]
    fn outer_r4_a4_o4_2_and_o4_4_zero_physics_steps_and_countdown_boundary_jump_start() {
        let dl = DrivelineTrack::from_samples(vec![
            crate::driveline::DrivelineSample {
                distance_m: 0.0,
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
            },
            crate::driveline::DrivelineSample {
                distance_m: 1000.0,
                position: Vec3::new(0.0, -1000.0, 0.0),
                tangent: Vec3::NEG_Y,
            },
        ]);
        let mut sess = StageSession::from_parts(
            "BoundaryStage".to_string(),
            0,
            dl,
            DlsStageMarkers {
                start_m: 0.0,
                split1_m: None,
                split2_m: None,
                finish_m: 900.0,
                stop_control_m: None,
            },
            PaceNoteScheduler::new(
                Vec::new(),
                PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
            ),
            Vec3::ZERO,
            false,
        );
        // A4-O4-2: When `vehicle.physics_steps == 0`, live UDP telemetry emits `total_steps = 0`,
        // even after outer `StageSession::update` ticks advance `session.total_steps`.
        let still_car = VehicleState::default();
        for _ in 0..10 {
            let _ = sess.update(&still_car, &CarInputs::default(), 1.0 / 60.0);
        }
        assert!(sess.total_steps >= 10);
        let pkt = crate::telemetry::NgpTelemetryPacket::from_live(
            &sess,
            &still_car,
            &CarInputs::default(),
            None,
            None,
            1.0 / 60.0,
        );
        assert_eq!(pkt.total_steps, 0, "A4-O4-2: 0 physics_steps must emit total_steps = 0");

        // A4-O4-4: Moving > 1.0 m/s on the final countdown boundary tick (`0 < rem_before <= dt`)
        // must still trigger false start (`RBR!0x00579590` runs before `0x00573d90(dt)`) AND add
        // `+dt` to `race_time_s` / `hud_clock_s` on the jump-start frame (`0x00573ea3`).
        let dt = 1.0 / 60.0;
        let rem_before = 0.010f32;
        sess.phase = StagePhase::Countdown {
            remaining_s: rem_before,
        };
        let fast_car = VehicleState {
            linear_vel_phys: Vec3::new(0.0, -2.0, 0.0),
            forward_speed_mps: 2.0,
            ..VehicleState::default()
        };
        let evs = sess.update(&fast_car, &CarInputs::default(), dt);
        assert!(
            sess.false_start && evs.iter().any(|e| matches!(e, StageEvent::FalseStart { .. })),
            "A4-O4-4: moving >1 m/s with 0 < rem_before <= dt must trigger false start"
        );
        let expected_clock = (rem_before + FALSE_START_PENALTY_S) + dt;
        assert!(
            (sess.hud_clock_s - expected_clock).abs() < 1e-4
                && (sess.race_time_s - (rem_before + dt)).abs() < 1e-4,
            "A4-O4-4: jump-start tick must include +dt (hud_clock={}, race_time={})",
            sess.hud_clock_s,
            sess.race_time_s
        );

        // A4-O2-3 + R1-A4-1 + R1-A4-2: Rally School (`is_rally_school == true`) skips countdown on
        // `reset()`, never assesses false-start penalties, keeps the clock paused (`[CHUD+0x144]=1`)
        // while `dist <= markers.start_m` (`0x00573ea3`), unlocks it upon crossing `dist > start_m`
        // (`0x00478594..0x004785f7`), and executes tick-1 `Running` checks even if promoted from Countdown.
        let mut school = sess.clone();
        school.is_rally_school = true;
        school.markers.start_m = 40.0;
        school.reset();
        assert_eq!(
            school.phase,
            StagePhase::Running,
            "A4-O2-3: Rally School reset() must enter StagePhase::Running directly"
        );
        assert!(!school.rally_school_start_triggered);
        // Tick 1 promoted from Countdown while car is airborne (0 wheels grounded) at dist=10 < start_m=40:
        // R1-A4-2: rollover_timer_s MUST tick on tick 1 (`was_running == true`);
        // R1-A4-1: race_time_s & hud_clock_s MUST stay 0.0 before crossing Start (21) at 40 m!
        school.phase = StagePhase::Countdown { remaining_s: 3.0 };
        let mut school_car = fast_car.clone();
        school_car.cog_pos_phys = Vec3::new(0.0, -10.0, 0.5);
        for w in &mut school_car.wheels {
            w.grounded = false;
        }
        let school_evs = school.update(&school_car, &CarInputs::default(), dt);
        assert!(
            !school.false_start
                && school.penalties_s == 0.0
                && !school_evs
                    .iter()
                    .any(|e| matches!(e, StageEvent::FalseStart { .. })),
            "A4-O2-3: Rally School must never trigger FalseStart penalty"
        );
        assert!(
            school.rollover_timer_s > 0.0,
            "R1-A4-2: tick 1 promoted from Countdown must execute Running updates (rollover_timer_s={})",
            school.rollover_timer_s
        );
        assert_eq!(
            school.race_time_s, 0.0,
            "R1-A4-1: Rally School clock must stay paused before Start (21) marker (40 m)"
        );
        assert_eq!(school.hud_clock_s, 0.0);
        // Crossing Start (21) (`dist = 42 m > 40 m` along `-Y`) clears pause on Driveline tick (after UpdateTimer),
        // then subsequent ticks accrue `race_time_s` / `hud_clock_s`!
        school_car.cog_pos_phys = Vec3::new(0.0, -42.0, 0.5);
        let _ = school.update(&school_car, &CarInputs::default(), dt);
        assert!(school.rally_school_start_triggered);
        assert_eq!(
            school.race_time_s, 0.0,
            "R1-A4-1: crossing frame unlocks [CHUD+0x144] at 0x482625 AFTER 0x482619 UpdateTimer"
        );
        let _ = school.update(&school_car, &CarInputs::default(), dt);
        assert!(
            (school.race_time_s - dt).abs() < 1e-6 && (school.hud_clock_s - dt).abs() < 1e-6,
            "R1-A4-1: clock must tick after crossing Start (21) (race={}, hud={})",
            school.race_time_s,
            school.hud_clock_s
        );
    }

    #[test]
    fn full_game_outer_r3_a4_1_and_2_dls_finish_fallback_and_passive_cfh_prompt() {
        use crate::driveline::DrivelineSample;
        use rbr_formats::dls::DlsStageMarkers;

        let samples: Vec<DrivelineSample> = (0..=100)
            .map(|i| DrivelineSample {
                position: Vec3::new(0.0, -(i as f32 * 5.0), 0.0),
                tangent: Vec3::new(0.0, -1.0, 0.0),
                distance_m: i as f32 * 5.0,
            })
            .collect();
        let track = DrivelineTrack::from_samples(samples);
        let mk_sess = |markers: DlsStageMarkers, has_authored_start: bool| {
            let mut s = StageSession::from_parts(
                "track-test".into(),
                85,
                track.clone(),
                markers,
                PaceNoteScheduler::new(Vec::new(), PaceNoteCatalog::load_from_game_root(Path::new(""))),
                Vec3::new(0.0, 0.0, 0.5),
                false,
            );
            s.has_authored_start_marker = has_authored_start;
            s
        };

        // A4-O3-1a: Real `track-85_M` (Start=21 present, Finish=22 absent) & `track-79_M` (Start=21 absent, Finish=22 present).
        let game_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let t85 = game_root.join("Maps/track-85_M");
        if t85.with_extension("dls").is_file() {
            let sess85 = StageSession::load_for_stage(&game_root, &t85, Vec3::ZERO, true);
            assert!(
                sess85.has_authored_start_marker
                    && sess85.markers.start_m > 1.0
                    && sess85.markers.finish_m > sess85.markers.start_m,
                "A4-O3-1: track-85_M (Start-only DLS) must preserve authored start_m and fallback finish_m ({:?})",
                sess85.markers
            );
        }
        let t79 = game_root.join("Maps/track-79_M");
        if t79.with_extension("dls").is_file() {
            let sess79 = StageSession::load_for_stage(&game_root, &t79, Vec3::ZERO, true);
            assert!(
                !sess79.has_authored_start_marker,
                "A4-O3-1: track-79_M (Finish-only DLS) must record has_authored_start_marker == false"
            );
        }

        // A4-O3-1b: Finish-only Rally School stage (`has_authored_start_marker == false`) MUST
        // keep `[CHUD+0x144]` paused at `0.0 s` even after crossing `dist > 0`!
        let m_start = DlsStageMarkers {
            start_m: 25.0,
            split1_m: None,
            split2_m: None,
            finish_m: 500.0,
            stop_control_m: None,
        };
        let mut sess_b6 = mk_sess(
            DlsStageMarkers {
                start_m: 0.0,
                split1_m: None,
                split2_m: None,
                finish_m: 400.0,
                stop_control_m: None,
            },
            false,
        );
        sess_b6.is_rally_school = true;
        sess_b6.reset();
        let mut car = VehicleState {
            cog_pos_phys: Vec3::new(0.0, -50.0, 0.5),
            ..VehicleState::default()
        };
        for w in &mut car.wheels {
            w.grounded = true;
        }
        for _ in 0..10 {
            let _ = sess_b6.update(&car, &CarInputs::default(), 1.0 / 60.0);
        }
        assert!(
            !sess_b6.has_authored_start_marker
                && !sess_b6.rally_school_start_triggered
                && sess_b6.race_time_s == 0.0,
            "A4-O3-1: Rally School stage missing Start(21) must keep [CHUD+0x144] paused at 0.0 s (got {})",
            sess_b6.race_time_s
        );

        // A4-O3-2 (`RBR!0x004966a0..0x00496809`): passive `cfh_prompt_active` banner MUST remain
        // decoupled from manual `TooEarly` (`hud_clock < 2.0`) and `CooldownActive` (`age < 8.5 s`).
        let mut cfh_sess = mk_sess(m_start, true);
        cfh_sess.phase = StagePhase::Running;
        cfh_sess.stage_elapsed_s = 6.0;
        cfh_sess.hud_clock_s = 1.0; // manual CFH would be TooEarly
        cfh_sess.outside_assistance_age_s = 3.0; // manual CFH would be CooldownActive
        assert!(
            cfh_sess.can_show_cfh_prompt_with_ground(Vec3::ZERO, None),
            "A4-O3-2: passive CFH prompt must be eligible despite hud_clock<2s and cooldown<8.5s"
        );
        cfh_sess.stage_elapsed_s = 4.0;
        assert!(
            !cfh_sess.can_show_cfh_prompt_with_ground(Vec3::ZERO, None),
            "A4-O3-2: passive CFH prompt must still respect stage_elapsed_s >= 5.0 s"
        );

        // A4-O4-2 (`RBR!0x0049bc90`): rescue helicopter `cam_dir` is `+1.0` near start (`< 200 m`)
        // and `-1.0` near finish (`dist + 200 m > len`).
        let mut heli_start = mk_sess(m_start, true);
        heli_start.phase = StagePhase::Running;
        heli_start.projection.distance_m = 25.0;
        assert!(heli_start.arm_rescue_helicopter_retire_with_reason(
            StageRetireReason::SpectatorIncident,
            "TEST"
        ));
        assert_eq!(heli_start.rescue_heli_cam_dir, 1.0, "A4-O4-2: dist<200 must set cam_dir=+1.0");

        let mut heli_end = mk_sess(m_start, true);
        heli_end.phase = StagePhase::Running;
        heli_end.projection.distance_m = heli_end.driveline.total_length_m() - 25.0;
        assert!(heli_end.arm_rescue_helicopter_retire_with_reason(
            StageRetireReason::SpectatorIncident,
            "TEST"
        ));
        assert_eq!(heli_end.rescue_heli_cam_dir, -1.0, "A4-O4-2: dist+200>len must set cam_dir=-1.0");

        // A4-O4-4 (`RBR!0x005665f0` & `0x00566640`): `set_outside_assistance_rule` must keep
        // `mode_allows_outside_assistance` (water-stuck gate) synced with spectator recovery!
        let mut oa_sess = mk_sess(m_start, true);
        oa_sess.set_outside_assistance_rule(OutsideAssistanceRule::SeasonTier(3));
        assert!(!oa_sess.mode_allows_outside_assistance, "A4-O4-4: Champion tier must disable water-stuck assistance");
        oa_sess.set_outside_assistance_rule(OutsideAssistanceRule::SeasonTier(2));
        assert!(oa_sess.mode_allows_outside_assistance, "A4-O4-4: Pro tier must re-enable water-stuck assistance");

        // PT-R1-A2-1: StageSession::from_parts and StageSession::reset must initialize `prev_gear_idx = 1`
        // (Neutral) so frame 1 of stage start / restart never emits a phantom `GearChanged { 2 -> 1 }`!
        let mut gear_sess = mk_sess(m_start, true);
        let mut st_neutral = VehicleState {
            gear_idx: 1,
            target_gear: 1,
            cog_pos_phys: Vec3::ZERO,
            ..VehicleState::default()
        };
        let idle_in = CarInputs::default();
        let evs_start = gear_sess.update(&st_neutral, &idle_in, 1.0 / 300.0);
        assert!(
            !evs_start.iter().any(|e| matches!(e, StageEvent::GearChanged { .. })),
            "PT-R1-A2-1: tick 1 in Neutral must not emit phantom GearChanged, got {evs_start:?}"
        );
        // Shift to 1st (`2`) -> emits GearChanged { 1 -> 2 }; full reset -> Neutral (`1`) must NOT emit!
        st_neutral.gear_idx = 2;
        let evs_shift = gear_sess.update(&st_neutral, &idle_in, 1.0 / 300.0);
        assert!(evs_shift.iter().any(|e| matches!(e, StageEvent::GearChanged { old_gear: 1, new_gear: 2 })));
        gear_sess.reset();
        st_neutral.gear_idx = 1;
        let evs_reset = gear_sess.update(&st_neutral, &idle_in, 1.0 / 300.0);
        assert!(
            !evs_reset.iter().any(|e| matches!(e, StageEvent::GearChanged { .. })),
            "PT-R1-A2-1: tick 1 after reset in Neutral must not emit phantom GearChanged, got {evs_reset:?}"
        );
    }
}
