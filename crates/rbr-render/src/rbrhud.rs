//! Shared RSF `Plugins/RBRHUD/` runtime evaluator, 3D cockpit offscreen RT gauge renderer,
//! and 2D screen-space overlay renderer.
//!
//! Provenance: rbrhud_dll:0x1030bcb0..0x104009de, rbrhud_dll:0x103126d0, rbrhud_dll:0x10326e33, rbrhud_dll:0x10329d90, rbrhud_dll:0x103406b0, rbrhud_dll:0x10352890, rbrhud_dll:0x1037ae50, rbrhud_dll:0x1038f810, rbrhud_dll:0x10394360, rbrhud_dll:0x10395e70, rbrhud_dll:0x10396280, rbrhud_dll:0x103990a0, rbrhud_dll:0x1039a370, rbrhud_dll:0x1039b5d0, rbrhud_dll:0x1039c5b0, rbrhud_dll:0x1039d4e0, rbrhud_dll:0x1039d620, rbrhud_dll:0x103b5d70, rbrhud_dll:0x103f4c02, rbrhud_dll:0x103f6830, rbrhud_dll:0x103f6b50, rbrhud_dll:0x10400900

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use bytemuck::{Pod, Zeroable};
use rbr_formats::dds::DdsImage;
use rbr_formats::rbrhud::{
    RbrHudAtlas, RbrHudConfig, RbrHudDamageCalcMode, RbrHudDrawable, RbrHudDrawableKind,
    RbrHudEffect, RbrHudEffectFlags, RbrHudElement, RbrHudExpandDir, RbrHudGaugeConfig,
    RbrHudJustification, RbrHudNumberFormat, RbrHudOverlayPreset, RbrHudPredicate, RbrHudRect,
    RbrHudTransition, TextureMigrationTable, compute_safe_box_16_9,
    overlay_element_origin_and_scale, rbrhud_root, resolve_path_ci,
};

use crate::scene::SceneData;

/// Active 2D overlay pack preset selectable via `F4` or Controls menu (`Off` by default
/// for 100% Stage A zero-delta behavior).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum RbrHudOverlayPack {
    /// Disabled (`0 MB` VRAM allocated; built-in retail HUD renders normally).
    #[default]
    Off,
    /// Shipped `default_{pre,in,post}_{race,replay}.ini` phase presets.
    Default,
    /// Shipped `hotlap_{pre,in,post}_race.ini` (plus `default_*_replay.ini` in replay).
    Hotlap,
    /// Shipped `RallyClean.ini`.
    RallyClean,
    /// Shipped `RallyCleanEssentials.ini`.
    RallyCleanEssentials,
    /// Shipped `RoadbookRecce.ini`.
    RoadbookRecce,
}

impl RbrHudOverlayPack {
    /// Cycles to the next overlay pack (`F4` hotkey).
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Off => Self::Default,
            Self::Default => Self::Hotlap,
            Self::Hotlap => Self::RallyClean,
            Self::RallyClean => Self::RallyCleanEssentials,
            Self::RallyCleanEssentials => Self::RoadbookRecce,
            Self::RoadbookRecce => Self::Off,
        }
    }

    /// Cycles to the previous overlay pack.
    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Off => Self::RoadbookRecce,
            Self::Default => Self::Off,
            Self::Hotlap => Self::Default,
            Self::RallyClean => Self::Hotlap,
            Self::RallyCleanEssentials => Self::RallyClean,
            Self::RoadbookRecce => Self::RallyCleanEssentials,
        }
    }

    /// Short uppercase UI label for menu / toast display.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Default => "RBRHUD DEFAULT",
            Self::Hotlap => "RBRHUD HOTLAP",
            Self::RallyClean => "RALLY CLEAN",
            Self::RallyCleanEssentials => "RALLY CLEAN ESS.",
            Self::RoadbookRecce => "ROADBOOK RECCE",
        }
    }

    /// Stable INI token persisted in `controls.ini` `[HUD]`.
    #[must_use]
    pub const fn ini_token(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Default => "Default",
            Self::Hotlap => "Hotlap",
            Self::RallyClean => "RallyClean",
            Self::RallyCleanEssentials => "RallyCleanEssentials",
            Self::RoadbookRecce => "RoadbookRecce",
        }
    }

    /// Parses a persisted INI token back into an overlay pack.
    #[must_use]
    pub fn from_ini_token(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "default" => Self::Default,
            "hotlap" => Self::Hotlap,
            "rallyclean" | "rally_clean" => Self::RallyClean,
            "rallycleanessentials" | "rally_clean_essentials" => Self::RallyCleanEssentials,
            "roadbookrecce" | "roadbook_recce" => Self::RoadbookRecce,
            _ => Self::Off,
        }
    }

    /// Resolves the `Overlays/*.ini` filename for the current stage/replay phase.
    #[must_use]
    pub fn preset_filename(self, phase: RbrHudPhase, cfg: &RbrHudConfig) -> Option<String> {
        match self {
            Self::Off => None,
            Self::Default => Some(match phase {
                RbrHudPhase::PreRace => cfg.pre_race_overlay.clone(),
                RbrHudPhase::InRace => cfg.in_race_overlay.clone(),
                RbrHudPhase::PostRace => cfg.post_race_overlay.clone(),
                RbrHudPhase::PreReplay => cfg.pre_replay_overlay.clone(),
                RbrHudPhase::InReplay => cfg.in_replay_overlay.clone(),
                RbrHudPhase::PostReplay => cfg.post_replay_overlay.clone(),
            }),
            Self::Hotlap => Some(
                match phase {
                    RbrHudPhase::PreRace => "hotlap_pre_race.ini",
                    RbrHudPhase::InRace => "hotlap_in_race.ini",
                    RbrHudPhase::PostRace => "hotlap_post_race.ini",
                    RbrHudPhase::PreReplay => "default_pre_replay.ini",
                    RbrHudPhase::InReplay => "default_in_replay.ini",
                    RbrHudPhase::PostReplay => "default_post_replay.ini",
                }
                .to_string(),
            ),
            Self::RallyClean => Some("RallyClean.ini".to_string()),
            Self::RallyCleanEssentials => Some("RallyCleanEssentials.ini".to_string()),
            Self::RoadbookRecce => Some("RoadbookRecce.ini".to_string()),
        }
    }
}

/// Active race/replay phase matching `RBRHUD`'s 6 overlay slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum RbrHudPhase {
    PreRace,
    #[default]
    InRace,
    PostRace,
    PreReplay,
    InReplay,
    PostReplay,
}

/// Shared live telemetry snapshot feeding both 3D cockpit gauges and 2D screen overlays.
#[derive(Debug, Clone)]
pub struct RbrHudTelemetrySnapshot {
    pub speed_kph: f32,
    /// True ground speed magnitude (`|v_world|` km/h, `RBRHUD.dll!0x103a7ba0`).
    pub ground_speed_kph: f32,
    pub rpm: f32,
    pub rpm_limit: f32,
    /// RBRHUD gear encoding (`0 = R, 1 = N, 2 = 1st, 3 = 2nd, ...`).
    pub gear_rbrhud: u8,
    /// Target upshift RPM for the current gear (`0.0` when disabled / top gear).
    pub gear_upshift_rpm: f32,
    /// Target downshift RPM for the current gear (`RBRHUD.dll!0x103961b0`).
    pub gear_downshift_rpm: f32,
    pub coolant_temp_c: f32,
    pub radiator_coolant_temp_c: f32,
    pub oil_temp_c: f32,
    pub oil_pressure_bar: f32,
    pub battery_level_01: f32,
    pub turbo_pressure_bar: f32,
    pub fuel_liters: f32,
    pub engine_off: bool,
    pub handbrake_on: bool,
    /// Continuous forward wheel lockup fraction in `[0.0, 1.0]`
    /// (`RBRHUD.dll!0x10393380..0x103933eb`: `clamp((ground_fwd_kph - speed_kph) / ground_fwd_kph, 0.0, 1.0)`).
    pub wheel_lock: f32,
    /// Peak longitudinal/combined tyre slip magnitude (`0.0..=1.0`, `RBRHUD.dll!0x10393b40`).
    pub wheel_slip: f32,
    /// Wall-clock local/UTC seconds since midnight (`0.0..86400.0`, `SystemTime*`).
    pub system_time_s: f32,
    pub headlights_on: bool,
    pub wipers_on: bool,
    /// Normalized processed pedals (`0.0..=1.0`).
    pub throttle: f32,
    pub brake: f32,
    pub clutch: f32,
    pub handbrake: f32,
    /// Processed steering (`-1.0..=1.0`) and wheel degrees (`-540..=+540`).
    pub steering: f32,
    pub steering_deg: f32,
    /// Average tyre health `[LF, RF, LR, RR]` in `0.0..=1.0`.
    pub tyre_health_avg: [f32; 4],
    pub race_time_s: f32,
    pub countdown_timer_s: f32,
    pub countdown_ended: bool,
    pub finish_line_passed: bool,
    pub stage_length_m: f32,
    pub distance_driven_m: f32,
    /// Split 1, Split 2, Finish distances in meters.
    pub checkpoint_positions_m: [f32; 3],
    pub checkpoint_reached_num: u32,
    pub checkpoint_passed_timer_s: f32,
    /// PB ghost / delta-time fields.
    pub delta_times_loaded: bool,
    pub delta_time_s: f32,
    pub delta_gain_s: f32,
    pub delta_target_time_s: f32,
    pub delta_target_driver: String,
    pub delta_target_car: String,
    pub delta_target_date: String,
    /// Stage / car / rally metadata (`RSF.*`).
    pub stage_name: String,
    pub car_name: String,
    pub car_group_name: String,
    pub driver_name: String,
    pub rally_name: String,
    pub rally_leg_no: u32,
    pub rally_num_legs: u32,
    pub rally_stage_no: u32,
    pub rally_stage_no_in_leg: u32,
    pub rally_num_stages_in_leg: u32,
    pub car_id: i32,
    /// Subsystem damage levels in retail `1..=5` scale (`1 = healthy, 5 = destroyed`).
    pub damage_radiator: u8,
    pub damage_engine: u8,
    pub damage_turbo: u8,
    pub damage_gearbox: u8,
    pub damage_clutch: u8,
    pub damage_diff: u8,
    pub damage_battery: u8,
    pub damage_exhaust: u8,
    pub damage_steering: u8,
    pub damage_body_front: u8,
    pub damage_body_rear: u8,
    pub damage_body_left: u8,
    pub damage_body_right: u8,
    pub damage_windshield: u8,
    /// Per-corner `[LF, RF, LR, RR]` damage levels (`1..=5`).
    pub damage_wheels: [u8; 4],
    pub damage_brakes: [u8; 4],
    pub damage_suspension: [u8; 4],
    /// Optional exact per-part overrides (keyed by lowercase `Damage*` name) for testing.
    pub damage_overrides: BTreeMap<String, u8>,
}

impl Default for RbrHudTelemetrySnapshot {
    fn default() -> Self {
        Self {
            speed_kph: 0.0,
            ground_speed_kph: 0.0,
            rpm: 1000.0,
            rpm_limit: 7500.0,
            gear_rbrhud: 1,
            gear_upshift_rpm: 6800.0,
            gear_downshift_rpm: 0.0,
            coolant_temp_c: 88.0,
            radiator_coolant_temp_c: 82.0,
            oil_temp_c: 94.0,
            oil_pressure_bar: 3.5,
            battery_level_01: 1.0,
            turbo_pressure_bar: 0.0,
            fuel_liters: 40.0,
            engine_off: false,
            handbrake_on: false,
            wheel_lock: 0.0,
            wheel_slip: 0.0,
            system_time_s: 43_200.0,
            headlights_on: false,
            wipers_on: false,
            throttle: 0.0,
            brake: 0.0,
            clutch: 0.0,
            handbrake: 0.0,
            steering: 0.0,
            steering_deg: 0.0,
            tyre_health_avg: [1.0; 4],
            race_time_s: 0.0,
            countdown_timer_s: 0.0,
            countdown_ended: true,
            finish_line_passed: false,
            stage_length_m: 1000.0,
            distance_driven_m: 0.0,
            checkpoint_positions_m: [333.0, 666.0, 1000.0],
            checkpoint_reached_num: 0,
            checkpoint_passed_timer_s: 0.0,
            delta_times_loaded: false,
            delta_time_s: 0.0,
            delta_gain_s: 0.0,
            delta_target_time_s: 0.0,
            delta_target_driver: String::new(),
            delta_target_car: String::new(),
            delta_target_date: String::new(),
            stage_name: String::new(),
            car_name: String::new(),
            car_group_name: String::new(),
            driver_name: String::new(),
            rally_name: String::new(),
            rally_leg_no: 1,
            rally_num_legs: 1,
            rally_stage_no: 1,
            rally_stage_no_in_leg: 1,
            rally_num_stages_in_leg: 1,
            car_id: 0,
            damage_radiator: 1,
            damage_engine: 1,
            damage_turbo: 1,
            damage_gearbox: 1,
            damage_clutch: 1,
            damage_diff: 1,
            damage_battery: 1,
            damage_exhaust: 1,
            damage_steering: 1,
            damage_body_front: 1,
            damage_body_rear: 1,
            damage_body_left: 1,
            damage_body_right: 1,
            damage_windshield: 1,
            damage_wheels: [1; 4],
            damage_brakes: [1; 4],
            damage_suspension: [1; 4],
            damage_overrides: BTreeMap::new(),
        }
    }
}

impl RbrHudTelemetrySnapshot {
    /// Converts engine physics gear (`-1 = R, 0 = N, 1.. = forward`) into RBRHUD gear
    /// encoding (`0 = R, 1 = N, 2.. = forward`).
    #[must_use]
    pub fn gear_from_physics(phys_gear: i32) -> u8 {
        if phys_gear < 0 {
            0
        } else if phys_gear == 0 {
            1
        } else {
            (phys_gear + 1).clamp(2, 10) as u8
        }
    }

    /// Converts a `0.0..=1.0` normalized damage fraction into retail `1..=5` damage level.
    #[must_use]
    pub fn damage_level_from_01(frac: f32) -> u8 {
        if !frac.is_finite() || frac <= 0.005 {
            1
        } else if frac < 0.25 {
            2
        } else if frac < 0.50 {
            3
        } else if frac < 0.85 {
            4
        } else {
            5
        }
    }

    /// Evaluates a numeric telemetry variable (`RBRHUD.dll!0x10394000..0x1039e000`).
    #[must_use]
    pub fn eval_numeric(&self, key: &str) -> Option<f32> {
        let len = self.stage_length_m.max(1.0);
        let dist = self.distance_driven_m.clamp(0.0, len);
        let cp1 = self.checkpoint_positions_m[0].clamp(1.0, len);
        let cp2 = self.checkpoint_positions_m[1].clamp(cp1 + 1.0, len.max(cp1 + 1.0));
        let cp3 = self.checkpoint_positions_m[2].max(cp2 + 1.0);
        let rpm_lim = self.rpm_limit.max(1.0);

        match key.trim().to_ascii_lowercase().as_str() {
            // Retail `RBRHUD.dll!0x103a82d0..0x103a82ea` (`CTelemetrySpeedKPH`, `A5-O7-1`):
            // executes `maxss xmm0, 0.0`, clamping negative wheel speeds to `0.0`.
            "speedkph" | "speedkmh" => Some(self.speed_kph.max(0.0)),
            // Retail `RBRHUD.dll!0x103a7ba0 -> 0x1041cc00..0x1041cc4c` (`CTelemetryGroundSpeedKPH`, `A5-O7-1`):
            // `sqrt(vx^2+vy^2+vz^2) * 3.559_f64` with zero fallback to `speed_kph`.
            "groundspeedkph" | "groundspeedkmh" => Some(self.ground_speed_kph.max(0.0)),
            // Retail `RBRHUD.dll!0x103a8a00..0x103a8a22` (`CTelemetrySpeedMPH`): clamps `[CHUD+0xc]`
            // via `maxss xmm0, 0.0` and multiplies by `[0x105562b0] = 0x3f1f122b`.
            "speedmph" => Some(self.speed_kph.max(0.0) * f32::from_bits(0x3f1f_122b)),
            "rpm" => Some(self.rpm.max(0.0)),
            "rpmpercent" => Some((self.rpm.max(0.0) / rpm_lim * 100.0).clamp(0.0, 120.0)),
            "enginerpmlimit" => Some(rpm_lim),
            // Retail `RBRHUD.dll!0x1039b5d0/0x1039b640`: signed `rpm - rpm_limit`.
            "rpmlimit" => Some(self.rpm.max(0.0) - rpm_lim),
            "gear" => Some(f32::from(self.gear_rbrhud)),
            // Retail `0x1039d4e0`: signed `rpm - gear_upshift_rpm` (guarded by `upshift_rpm != 0`).
            "upshift" => Some(if self.gear_upshift_rpm > 1.0 {
                self.rpm - self.gear_upshift_rpm
            } else {
                -10_000.0
            }),
            // Retail `RBRHUD.dll!0x10396280`: `downshift_rpm[gear] - rpm` guarded by `downshift_rpm != 0`.
            "downshift" => Some(if self.gear_downshift_rpm > 1.0 {
                self.gear_downshift_rpm - self.rpm.max(0.0)
            } else {
                0.0
            }),
            "coolanttemperaturec" | "watertempc" => Some(self.coolant_temp_c),
            "coolanttemperaturef" | "watertempf" => Some(self.coolant_temp_c * 1.8 + 32.0),
            "radiatorcoolanttemperaturec" => Some(self.radiator_coolant_temp_c),
            "radiatorcoolanttemperaturef" => Some(self.radiator_coolant_temp_c * 1.8 + 32.0),
            "coolanttemperaturewarning" => {
                Some(if self.coolant_temp_c > 120.0 { 1.0 } else { 0.0 })
            }
            "oiltemperaturec" | "oiltempc" => Some(self.oil_temp_c),
            "oiltemperaturef" | "oiltempf" => Some(self.oil_temp_c * 1.8 + 32.0),
            "oiltemperaturewarning" => Some(if self.oil_temp_c > 140.0 { 1.0 } else { 0.0 }),
            "oilpressurebar" => Some(self.oil_pressure_bar),
            "oilpressurepsi" => Some(self.oil_pressure_bar * 14.503_774),
            "oilpressurewarning" => Some(if self.oil_pressure_bar < 0.8 { 1.0 } else { 0.0 }),
            "batterylevel" => Some(self.battery_level_01.clamp(0.0, 1.0)),
            // Retail `RBRHUD.dll!0x103946c0`: alternator `14.5 V` while engine running, else
            // `10.4 + battery_level_01 * 2.4` (`10.4..12.8 V`, `Audit C M12`).
            "batteryvoltage" => Some(if !self.engine_off {
                14.5
            } else {
                self.battery_level_01.clamp(0.0, 1.0) * 2.4 + 10.4
            }),
            "batterylevelwarning" => {
                Some(if self.battery_level_01 < 0.833 { 1.0 } else { 0.0 })
            }
            "turbopressurebar" | "boostbar" => Some(self.turbo_pressure_bar.max(0.0)),
            "turbopressurepsi" | "boostpsi" => Some(self.turbo_pressure_bar.max(0.0) * 14.503_774),
            "fuel" | "fuellevel" | "fuelliters" => Some(self.fuel_liters),
            "engineoff" => Some(if self.engine_off { 1.0 } else { 0.0 }),
            "engineon" => Some(if self.engine_off { 0.0 } else { 1.0 }),
            "handbrakeon" => Some(if self.handbrake_on { 1.0 } else { 0.0 }),
            "wheellock" => Some(if self.wheel_lock.is_finite() {
                self.wheel_lock.clamp(0.0, 1.0)
            } else {
                0.0
            }),
            "wheelslip" => Some(if self.wheel_slip.is_finite() {
                self.wheel_slip.clamp(0.0, 2.0)
            } else {
                0.0
            }),
            "headlightson" | "lights" => Some(if self.headlights_on { 1.0 } else { 0.0 }),
            "wiperson" => Some(if self.wipers_on { 1.0 } else { 0.0 }),
            "systemtime" => {
                let t = if self.system_time_s.is_finite() {
                    self.system_time_s.rem_euclid(86_400.0)
                } else {
                    0.0
                };
                Some(t)
            }
            "systemtimehours" => {
                let t = if self.system_time_s.is_finite() {
                    self.system_time_s.rem_euclid(86_400.0)
                } else {
                    0.0
                };
                Some((t / 3600.0).floor())
            }
            "systemtimeminutes" => {
                let t = if self.system_time_s.is_finite() {
                    self.system_time_s.rem_euclid(86_400.0)
                } else {
                    0.0
                };
                Some(((t % 3600.0) / 60.0).floor())
            }
            "systemtimeseconds" => {
                let t = if self.system_time_s.is_finite() {
                    self.system_time_s.rem_euclid(86_400.0)
                } else {
                    0.0
                };
                Some((t % 60.0).floor())
            }
            "racetimeminutes" => Some(self.race_time_s.max(0.0) / 60.0),
            "racetimeseconds" => Some(self.race_time_s.max(0.0) % 60.0),
            "inputthrottleprocessed" | "inputthrottle" | "throttle" => {
                Some(self.throttle.clamp(0.0, 1.0))
            }
            "inputbrakeprocessed" | "inputbrake" | "brake" => Some(self.brake.clamp(0.0, 1.0)),
            "inputclutchprocessed" | "inputclutch" | "clutch" => Some(self.clutch.clamp(0.0, 1.0)),
            "inputhandbrakeprocessed" | "inputhandbrake" | "handbrake" => {
                Some(self.handbrake.clamp(0.0, 1.0))
            }
            "inputsteeringprocessed" | "inputsteering" | "steering" => {
                Some(self.steering.clamp(-1.0, 1.0))
            }
            "inputsteeringdeg" => Some(self.steering_deg),
            "tirehealthlfavg" | "tyrehealthlfavg" => Some(self.tyre_health_avg[0].clamp(0.0, 1.0)),
            "tirehealthrfavg" | "tyrehealthrfavg" => Some(self.tyre_health_avg[1].clamp(0.0, 1.0)),
            "tirehealthlravg" | "tyrehealthlravg" => Some(self.tyre_health_avg[2].clamp(0.0, 1.0)),
            "tirehealthrravg" | "tyrehealthrravg" => Some(self.tyre_health_avg[3].clamp(0.0, 1.0)),
            "racetime" | "stagetime" => Some(self.race_time_s.max(0.0)),
            "countdowntimer" => Some(self.countdown_timer_s.max(0.0)),
            "countdownended" => Some(if self.countdown_ended { 1.0 } else { 0.0 }),
            "finishlinepassed" => Some(if self.finish_line_passed { 1.0 } else { 0.0 }),
            "distancedriven" => Some(dist / 1000.0),
            "distancedrivenmeters" => Some(dist),
            "distancedrivenpercent" => Some((dist / len).clamp(0.0, 1.0)),
            "distancetofinish" => Some((len - dist).max(0.0) / 1000.0),
            "distancetofinishmeters" => Some((len - dist).max(0.0)),
            "stagelength" | "rsf.stagelength" => Some(len / 1000.0),
            "checkpoint1position" => Some(cp1 / 1000.0),
            "checkpoint2position" => Some(cp2 / 1000.0),
            "checkpoint3position" => Some(cp3 / 1000.0),
            "checkpoint1drivenpercent" => Some((dist / cp1).clamp(0.0, 1.0)),
            "checkpoint2drivenpercent" => Some(((dist - cp1) / (cp2 - cp1)).clamp(0.0, 1.0)),
            "checkpoint3drivenpercent" => Some(((dist - cp2) / (cp3 - cp2)).clamp(0.0, 1.0)),
            "checkpointreachednum" => Some(self.checkpoint_reached_num as f32),
            "checkpointpassedtimer" => Some(self.checkpoint_passed_timer_s.max(0.0)),
            "deltatimesloaded" => Some(if self.delta_times_loaded { 1.0 } else { 0.0 }),
            "deltatime" => Some(self.delta_time_s),
            "deltagain" => Some(self.delta_gain_s),
            "deltatargettime" => Some(self.delta_target_time_s),
            "rsf.carid" => Some(self.car_id as f32),
            "rsf.rallylegno" => Some(self.rally_leg_no as f32),
            "rsf.rallynumoflegs" => Some(self.rally_num_legs as f32),
            "rsf.rallystageno" => Some(self.rally_stage_no as f32),
            "rsf.rallystagenoinleg" => Some(self.rally_stage_no_in_leg as f32),
            "rsf.rallynumofstagesinleg" => Some(self.rally_num_stages_in_leg as f32),
            // Retail `RBRHUD.dll!0x1038f170..0x1038f44b` / `0x1038ee40..0x1038f120` (`A5-O7-7`):
            // `DEBUG_TRUE` and `DEBUG_FALSE` inherit `CTelemetryBool::Value -> 0.0`.
            "debug_true" | "debug_false" => Some(0.0),
            _ => None,
        }
    }

    /// Evaluates a string telemetry variable (`RSF.*`, `DeltaTarget*`).
    #[must_use]
    pub fn eval_string(&self, key: &str) -> Option<&str> {
        match key.trim().to_ascii_lowercase().as_str() {
            "rsf.stagename" => Some(&self.stage_name),
            "rsf.carname" => Some(&self.car_name),
            "rsf.cargroupname" => Some(&self.car_group_name),
            "rsf.drivername" => Some(&self.driver_name),
            "rsf.rallyname" => Some(&self.rally_name),
            "deltatargetdrivername" => Some(&self.delta_target_driver),
            "deltatargetcarname" => Some(&self.delta_target_car),
            "deltatargetdate" => Some(&self.delta_target_date),
            _ => None,
        }
    }

    /// Evaluates a boolean truthy condition (`RBRHUD.dll!0x1039b6a0` `RPMLimit`, `0x1039d620`
    /// `UpShift`, `0x103962e0` `DownShift`, `CTelemetryBool`, `CTelemetryString`; `A5-O7-3`/`A5-O7-6`:
    /// plain float/int channels execute `xor eax, eax; ret` -> `false`).
    #[must_use]
    pub fn eval_bool(&self, key: &str) -> bool {
        let low = key.trim().to_ascii_lowercase();
        if low == "rpmlimit" {
            return self.rpm.max(0.0) >= self.rpm_limit.max(1.0);
        }
        if low == "upshift" {
            return self.gear_upshift_rpm > 1.0 && self.rpm >= self.gear_upshift_rpm;
        }
        if low == "downshift" {
            return self.rpm.max(0.0) <= self.gear_downshift_rpm;
        }
        if let Some(b) = self.eval_bool_flag(&low) {
            return b;
        }
        if let Some(s) = self.eval_string(&low) {
            return !s.is_empty();
        }
        false
    }

    /// Evaluates retail `CTelemetryBool` keys directly (`RBRHUD.dll!0x10399180..0x103991b8`,
    /// `0x1039e190..0x1039e1cb`, `0x1038f170..0x1038f44b`, `0x1038ee40..0x1038f120`: `Truthy`,
    /// `Limit`, and `Threshold` return `[ecx+0x68]` directly; `EqualNum` compares `[ecx+0x68]`
    /// against `0`/`1`).
    fn eval_bool_flag(&self, key_lower: &str) -> Option<bool> {
        match key_lower {
            "coolanttemperaturewarning" => Some(self.coolant_temp_c > 120.0),
            "oiltemperaturewarning" => Some(self.oil_temp_c > 140.0),
            "oilpressurewarning" => Some(self.oil_pressure_bar < 0.8),
            "batterylevelwarning" => Some(self.battery_level_01 < 0.833),
            "engineoff" => Some(self.engine_off),
            "engineon" => Some(!self.engine_off),
            "handbrakeon" => Some(self.handbrake_on),
            "headlightson" | "lights" => Some(self.headlights_on),
            "wiperson" => Some(self.wipers_on),
            "countdownended" => Some(self.countdown_ended),
            "finishlinepassed" => Some(self.finish_line_passed),
            "deltatimesloaded" => Some(self.delta_times_loaded),
            "debug_true" => Some(true),
            "debug_false" => Some(false),
            _ => None,
        }
    }

    /// Evaluates a predicate against this telemetry snapshot.
    #[must_use]
    pub fn eval_predicate(&self, key: &str, pred: &RbrHudPredicate) -> bool {
        let low = key.trim().to_ascii_lowercase();
        if low == "rpmlimit" {
            // Retail `RBRHUD.dll!CTelemetryRPMLimit` (`0x1039b6a0..0x1039b72c`, `A5-O7-6`):
            // inclusive `Truthy` (`rpm >= rpm_limit`), inclusive `Limit` (`rpm <= rpm_limit + lim`),
            // inclusive `Threshold` (`rpm >= rpm_limit + th`), float `EqualNum`/`Range` on `rpm - rpm_limit`.
            let rpm = self.rpm.max(0.0);
            let rpm_lim = self.rpm_limit.max(1.0);
            let diff = rpm - rpm_lim;
            return match pred {
                RbrHudPredicate::Truthy => rpm >= rpm_lim,
                RbrHudPredicate::Threshold(th) => rpm >= rpm_lim + *th,
                RbrHudPredicate::Limit(lim) => rpm <= rpm_lim + *lim,
                RbrHudPredicate::EqualNum(target) => (diff - *target).abs() < 1e-3,
                RbrHudPredicate::Range { min, max } => diff >= *min && diff <= *max,
                RbrHudPredicate::EqualStr(_) => false,
            };
        }
        if low == "upshift" {
            // Retail `RBRHUD.dll!CTelemetryUpShift` (`0x1039d4e0..0x1039d6ab`, `0x10378370`,
            // `A5-O7-3`/`A5-O7-6`): `Truthy`/`Limit`/`Threshold` require `gear_upshift_rpm != 0.0`,
            // `EqualNum` compares `[ecx+0x68] = (rpm - upshift_rpm != 0.0)`, and `Range` returns `false`.
            let us = self.gear_upshift_rpm;
            let diff = self.rpm - us;
            let bool_byte = if diff != 0.0 { 1.0 } else { 0.0 };
            return match pred {
                RbrHudPredicate::Truthy => us > 1.0 && diff >= 0.0,
                RbrHudPredicate::Threshold(th) => us > 1.0 && diff >= *th,
                RbrHudPredicate::Limit(lim) => us > 1.0 && diff <= *lim,
                RbrHudPredicate::EqualNum(target) => (bool_byte - *target).abs() < 1e-3,
                RbrHudPredicate::Range { .. } | RbrHudPredicate::EqualStr(_) => false,
            };
        }
        if low == "downshift" {
            // Retail `RBRHUD.dll!CTelemetryDownShift` (`0x103961b0..0x1039633b`, `0x10378370`,
            // `A5-O7-3`/`A5-O7-6`): `Truthy`/`Limit`/`Threshold` have NO `downshift_rpm != 0` guard,
            // `EqualNum` compares `[ecx+0x68] = (downshift_rpm - rpm != 0.0)`, and `Range` returns `false`.
            let rpm = self.rpm.max(0.0);
            let ds = self.gear_downshift_rpm;
            let bool_byte = if (ds - rpm) != 0.0 { 1.0 } else { 0.0 };
            return match pred {
                RbrHudPredicate::Truthy => rpm <= ds,
                RbrHudPredicate::Threshold(th) => rpm <= ds + *th,
                RbrHudPredicate::Limit(lim) => rpm >= ds + *lim,
                RbrHudPredicate::EqualNum(target) => (bool_byte - *target).abs() < 1e-3,
                RbrHudPredicate::Range { .. } | RbrHudPredicate::EqualStr(_) => false,
            };
        }
        if let Some(b) = self.eval_bool_flag(&low) {
            let bf = if b { 1.0 } else { 0.0 };
            return match pred {
                RbrHudPredicate::Truthy
                | RbrHudPredicate::Threshold(_)
                | RbrHudPredicate::Limit(_) => b,
                RbrHudPredicate::EqualNum(target) => (bf - *target).abs() < 1e-3,
                // Retail `RBRHUD.dll!0x10378370` (`R1-A5-2`): `CTelemetryBool::Range` returns `false`.
                RbrHudPredicate::Range { .. } | RbrHudPredicate::EqualStr(_) => false,
            };
        }
        // Retail `RBRHUD.dll!CTelemetryFloat` (`0x103a8ae0` `Limit`, `0x103a8af0` `Threshold`) &
        // `CTelemetryGear` (`0x10397b60`, `0x10397b80`): strict `val > th` and strict `val < lim`
        // (`ucomiss` + `seta`), so zero-threshold handbrake/delta lamps stay OFF at `0.0` (`A5-O6-3`).
        match pred {
            RbrHudPredicate::Truthy => self.eval_bool(key),
            RbrHudPredicate::Threshold(th) => self.eval_numeric(key).is_some_and(|v| v > *th),
            RbrHudPredicate::Limit(lim) => self.eval_numeric(key).is_some_and(|v| v < *lim),
            RbrHudPredicate::EqualNum(target) => self
                .eval_numeric(key)
                .is_some_and(|v| (v - *target).abs() < 1e-3),
            RbrHudPredicate::EqualStr(target) => self
                .eval_string(key)
                .is_some_and(|s| s.eq_ignore_ascii_case(target)),
            RbrHudPredicate::Range { min, max } => self
                .eval_numeric(key)
                .is_some_and(|v| v >= *min && v <= *max),
        }
    }

    /// Resolves any of the 66 shipped `Damage*` part keys into retail `1..=5` damage level.
    #[must_use]
    pub fn eval_damage_part(&self, part: &str) -> u8 {
        let low = part.trim().to_ascii_lowercase();
        if let Some(&ov) = self.damage_overrides.get(&low) {
            return ov.clamp(1, 5);
        }
        let corner = if low.ends_with("lf") {
            Some(0usize)
        } else if low.ends_with("rf") {
            Some(1usize)
        } else if low.ends_with("lr") || low.ends_with("lb") {
            Some(2usize)
        } else if low.ends_with("rr") || low.ends_with("rb") {
            Some(3usize)
        } else {
            None
        };
        if let Some(ci) = corner {
            if low.contains("wheel") || low.contains("tyre") || low.contains("tire") {
                return self.damage_wheels[ci].clamp(1, 5);
            }
            if low.contains("brake") {
                return self.damage_brakes[ci].clamp(1, 5);
            }
            if low.contains("damper")
                || low.contains("arm")
                || low.contains("hub")
                || low.contains("driveshaft")
                || low.contains("steeringrod")
                || low.contains("susp")
            {
                return self.damage_suspension[ci].clamp(1, 5);
            }
        }
        let lvl = if low.contains("radiator")
            || low.contains("waterpump")
            || low.contains("intercooler")
            || low.contains("cool")
        {
            self.damage_radiator
        } else if low.contains("turbo") {
            self.damage_turbo
        } else if low.contains("gear") {
            self.damage_gearbox
        } else if low.contains("clutch") {
            self.damage_clutch
        } else if low.contains("diff") {
            self.damage_diff
        } else if low.contains("brake") {
            self.damage_brakes
                .into_iter()
                .max()
                .unwrap_or(1)
        } else if low.contains("battery")
            || low.contains("alternator")
            || low.contains("starter")
            || low.contains("electrical")
            || low.contains("ecu")
        {
            self.damage_battery
        } else if low.contains("hydraulic") {
            self.damage_steering.max(self.damage_gearbox)
        } else if low.contains("exhaust") {
            self.damage_exhaust
        } else if low.contains("steer") {
            self.damage_steering
        } else if low.contains("windshield") || low.contains("windscreen") || low.contains("glass")
        {
            self.damage_windshield
        } else if low.contains("engine")
            || low.contains("gasket")
            || low.contains("oil")
            || low.contains("piston")
        {
            self.damage_engine
        } else if low.contains("rear")
            || low.contains("trunk")
            || low.contains("boot")
            || low.contains("wing")
            || low.contains("spoiler")
        {
            self.damage_body_rear
        } else if low.contains("left") || low.contains("doorl") {
            self.damage_body_left
        } else if low.contains("right") || low.contains("doorr") {
            self.damage_body_right
        } else {
            self.damage_body_front
        };
        lvl.clamp(1, 5)
    }
}

// ---------------------------------------------------------------------------
// Shared Evaluator State + 2D Triangle Emission
// ---------------------------------------------------------------------------

/// One GPU vertex emitted by the shared RBRHUD 2D batcher (`rbrhud.wgsl`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct RbrHudVertex {
    pub pos: [f32; 2],
    pub uv: [f32; 2],
    pub color: [f32; 4],
}

impl RbrHudVertex {
    pub(crate) fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 0,
                    format: wgpu::VertexFormat::Float32x2,
                },
                wgpu::VertexAttribute {
                    offset: 8,
                    shader_location: 1,
                    format: wgpu::VertexFormat::Float32x2,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 2,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

/// Per-container stateful runtime (90 Hz needle dampers, blink/pulse clock, `autoHideWhenNoDamage`).
#[derive(Debug, Clone, Default)]
pub struct RbrHudEvalState {
    pub elapsed_s: f32,
    /// Per-drawable `(angle_deg, velocity_deg_s, initialized, accum_s)` for analog `Rotating` needles
    /// (`RBRHUD.dll!0x10329d90..0x1032a11b`).
    needle_state: Vec<(f32, f32, bool, f32)>,
    /// Previous `Damage` level per drawable index (for `autoHideWhenNoDamage` transition detection).
    prev_damage_levels: Vec<u8>,
    /// Remaining reveal time (`s`) when `autoHideWhenNoDamage == true`.
    pub auto_hide_timer_s: f32,
    /// First-frame guard (`RBRHUD.dll!0x10352890`: never reveals on frame 0).
    pub first_frame: bool,
    /// Per-`(drawable_idx, effect_idx)` linear triangle `Pulse` state `(accum_s, dir)`
    /// (`RBRHUD.dll!0x10332750..0x103327cf`, `A5-O7-8`: full period `2 * pulsespeed`, resets on `!cond`).
    pulse_state: BTreeMap<(usize, usize), (f32, u8)>,
}

impl RbrHudEvalState {
    #[must_use]
    pub fn new(drawable_count: usize) -> Self {
        Self {
            elapsed_s: 0.0,
            needle_state: vec![(0.0, 0.0, false, 0.0); drawable_count],
            prev_damage_levels: vec![1; drawable_count],
            auto_hide_timer_s: 0.0,
            first_frame: true,
            pulse_state: BTreeMap::new(),
        }
    }

    pub fn ensure_len(&mut self, drawable_count: usize) {
        if self.needle_state.len() != drawable_count {
            self.needle_state.resize(drawable_count, (0.0, 0.0, false, 0.0));
        }
        if self.prev_damage_levels.len() != drawable_count {
            self.prev_damage_levels.resize(drawable_count, 1);
        }
    }

    pub fn reset(&mut self) {
        self.elapsed_s = 0.0;
        self.needle_state.fill((0.0, 0.0, false, 0.0));
        self.prev_damage_levels.fill(1);
        self.auto_hide_timer_s = 0.0;
        self.first_frame = true;
        self.pulse_state.clear();
    }
}

/// Evaluates a piecewise-linear curve `(x, y)` (supporting both ascending and descending `x`).
#[must_use]
pub fn eval_piecewise_linear(points: &[(f32, f32)], val: f32) -> f32 {
    if points.is_empty() {
        return 0.0;
    }
    if points.len() == 1 {
        return points[0].1;
    }
    let ascending = points[points.len() - 1].0 >= points[0].0;
    if ascending {
        if val <= points[0].0 {
            return points[0].1;
        }
        if val >= points[points.len() - 1].0 {
            return points[points.len() - 1].1;
        }
        for w in points.windows(2) {
            let (x0, y0) = w[0];
            let (x1, y1) = w[1];
            if val >= x0 && val <= x1 {
                let denom = (x1 - x0).abs();
                let t = if denom > 1e-6 {
                    ((val - x0) / (x1 - x0)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return y0 + (y1 - y0) * t;
            }
        }
        points[points.len() - 1].1
    } else {
        // Descending control points (e.g. `CountdownTimer`: `6.95 -> 0.0, 6.0 -> 1.0`).
        if val >= points[0].0 {
            return points[0].1;
        }
        if val <= points[points.len() - 1].0 {
            return points[points.len() - 1].1;
        }
        for w in points.windows(2) {
            let (x0, y0) = w[0];
            let (x1, y1) = w[1];
            if val <= x0 && val >= x1 {
                let denom = (x0 - x1).abs();
                let t = if denom > 1e-6 {
                    ((x0 - val) / denom).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return y0 + (y1 - y0) * t;
            }
        }
        points[points.len() - 1].1
    }
}

/// Evaluates piecewise-linear per-channel ARGB colour stops (`RBRHUD.dll!0x10400900`).
#[must_use]
pub fn eval_colour_stops(stops: &[(f32, [f32; 4])], val: f32, fallback: [f32; 4]) -> [f32; 4] {
    if stops.is_empty() {
        return fallback;
    }
    if stops.len() == 1 || val <= stops[0].0 {
        return stops[0].1;
    }
    if val >= stops[stops.len() - 1].0 {
        return stops[stops.len() - 1].1;
    }
    for w in stops.windows(2) {
        let (x0, c0) = w[0];
        let (x1, c1) = w[1];
        if val >= x0 && val <= x1 {
            let denom = (x1 - x0).abs();
            let t = if denom > 1e-6 {
                ((val - x0) / (x1 - x0)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return [
                c0[0] + (c1[0] - c0[0]) * t,
                c0[1] + (c1[1] - c0[1]) * t,
                c0[2] + (c1[2] - c0[2]) * t,
                c0[3] + (c1[3] - c0[3]) * t,
            ];
        }
    }
    stops[stops.len() - 1].1
}

/// Formats a rounded `f64` matching MSVC `snprintf("%.0f"/"%0N.0f"/" %N.0f")`, preserving `-0`
/// when `rounded.is_sign_negative()` (`RBRHUD.dll!0x1038f99f..0x1038fab7`, `R1-A5-1`).
fn format_msvc_rounded_zero_f64(
    rounded: f64,
    width: usize,
    zero_pad: bool,
    lead_space: bool,
) -> String {
    let neg = rounded.is_sign_negative();
    let abs_i = rounded.abs() as u64;
    if zero_pad {
        if neg {
            let digits = width.saturating_sub(1);
            format!("-{abs_i:0digits$}")
        } else {
            format!("{abs_i:0width$}")
        }
    } else if lead_space {
        let s = if neg {
            format!("-{abs_i}")
        } else {
            format!("{abs_i}")
        };
        format!(" {s:>width$}")
    } else if neg {
        format!("-{abs_i}")
    } else {
        format!("{abs_i}")
    }
}

/// Formats a numeric telemetry value according to `RbrHudNumberFormat` matching
/// `RBRHUD.dll!0x1038f810`, `0x103b5d70`, and `0x1037ae50..0x1037b110`.
///
/// Provenance: rbrhud_dll:0x1037ae50, rbrhud_dll:0x1038f810, rbrhud_dll:0x103b5d70
#[must_use]
pub fn format_rbrhud_number(val: f32, fmt: RbrHudNumberFormat) -> String {
    let v = if val.is_finite() { val } else { 0.0 };
    // Exact `RBRHUD.dll!0x1038f837` vs `0x1038f99f..0x1038fab7` (`A5-O7-9`, `R1-A5-1`):
    // - `RoundedWhole` calls `roundf` (round-half-away-from-zero) before `"%.0f"`.
    // - `Whole` / `Padded1..4` / `PaddedSpace2..4` / `Percentage` use MSVC `snprintf` round-half-to-even.
    // - All preserve `-0.0` sign for `v in (-0.5, -0.0)` and signed zero-padding without `.max(0.0)`.
    let v_even = f64::from(v).round_ties_even();
    match fmt {
        RbrHudNumberFormat::Whole | RbrHudNumberFormat::Padded1 => {
            format_msvc_rounded_zero_f64(v_even, 0, false, false)
        }
        RbrHudNumberFormat::RoundedWhole => {
            format_msvc_rounded_zero_f64(f64::from(v.round()), 0, false, false)
        }
        RbrHudNumberFormat::Decimal1 => format!("{v:.1}"),
        RbrHudNumberFormat::Decimal2 => format!("{v:.2}"),
        RbrHudNumberFormat::Percentage => {
            // Exact `RBRHUD.dll!0x1038f921..0x1038f929` (`R2-A5-1`): `mulss xmm0, 100.0f` in `f32`
            // BEFORE `cvtss2sd` -> `"%.0f%%"`, preserving `f32` half-to-even ties (`0.015f -> "2%"`).
            let pct = f64::from(v * 100.0).round_ties_even();
            format!("{}%", format_msvc_rounded_zero_f64(pct, 0, false, false))
        }
        RbrHudNumberFormat::Padded2 => format_msvc_rounded_zero_f64(v_even, 2, true, false),
        RbrHudNumberFormat::Padded3 => format_msvc_rounded_zero_f64(v_even, 3, true, false),
        RbrHudNumberFormat::Padded4 => format_msvc_rounded_zero_f64(v_even, 4, true, false),
        RbrHudNumberFormat::PaddedSpace2 => format_msvc_rounded_zero_f64(v_even, 2, false, true),
        RbrHudNumberFormat::PaddedSpace3 => format_msvc_rounded_zero_f64(v_even, 3, false, true),
        RbrHudNumberFormat::PaddedSpace4 => format_msvc_rounded_zero_f64(v_even, 4, false, true),
        RbrHudNumberFormat::TimeMinSec => {
            let neg = v < 0.0;
            let total = v.abs().floor() as u64;
            let mins = total / 60;
            let secs = total % 60;
            if neg {
                format!("-{mins:02}:{secs:02}")
            } else {
                format!("{mins:02}:{secs:02}")
            }
        }
        RbrHudNumberFormat::TimeMinSecM => {
            let neg = v < 0.0;
            let a = v.abs();
            let total_tenths = (a * 10.0).floor() as u64;
            let tenths = total_tenths % 10;
            let secs = (total_tenths / 10) % 60;
            let mins = total_tenths / 600;
            if neg {
                format!("-{mins:02}:{secs:02}.{tenths}")
            } else {
                format!("{mins:02}:{secs:02}.{tenths}")
            }
        }
        RbrHudNumberFormat::TimeMinSecMs => {
            let neg = v < 0.0;
            let a = v.abs();
            let total_cs = (a * 100.0).floor() as u64;
            let cs = total_cs % 100;
            let secs = (total_cs / 100) % 60;
            let mins = total_cs / 6000;
            if neg {
                format!("-{mins:02}:{secs:02}:{cs:02}")
            } else {
                format!("{mins:02}:{secs:02}:{cs:02}")
            }
        }
        RbrHudNumberFormat::TimeMinSecMsc => {
            let neg = v < 0.0;
            let a = v.abs();
            let total_ms = (a * 1000.0).floor() as u64;
            let ms = total_ms % 1000;
            let secs = (total_ms / 1000) % 60;
            let mins = total_ms / 60_000;
            if neg {
                format!("-{mins:02}:{secs:02}:{ms:03}")
            } else {
                format!("{mins:02}:{secs:02}:{ms:03}")
            }
        }
        RbrHudNumberFormat::TimeHoursMin => {
            let total = v.abs().floor() as u64;
            let hrs = (total / 3600) % 24;
            let mins = (total / 60) % 60;
            format!("{hrs:02}:{mins:02}")
        }
        RbrHudNumberFormat::TimeHoursMinSec => {
            let total = v.abs().floor() as u64;
            let hrs = (total / 3600) % 24;
            let mins = (total / 60) % 60;
            let secs = total % 60;
            format!("{hrs:02}:{mins:02}:{secs:02}")
        }
    }
}

/// Evaluates `Damage` reduction (`0 = Max, 1 = Avg, 2 = Min, other = 0/invalid`) per `RBRHUD.dll!0x103126f3`.
#[must_use]
pub fn eval_damage_level(
    parts: &[String],
    mode: RbrHudDamageCalcMode,
    telem: &RbrHudTelemetrySnapshot,
) -> u8 {
    if parts.is_empty() {
        return 0;
    }
    match mode {
        RbrHudDamageCalcMode::Max => parts
            .iter()
            .map(|p| telem.eval_damage_part(p))
            .max()
            .unwrap_or(0),
        RbrHudDamageCalcMode::Avg => {
            let sum: u32 = parts.iter().map(|p| u32::from(telem.eval_damage_part(p))).sum();
            (sum / parts.len() as u32) as u8
        }
        RbrHudDamageCalcMode::Min => parts
            .iter()
            .map(|p| telem.eval_damage_part(p))
            .min()
            .unwrap_or(0),
        RbrHudDamageCalcMode::Invalid(_) => 0,
    }
}

/// Transforms a top-left pixel coordinate `(px, py)` inside `(target_w, target_h)` into WebGPU clip space.
#[inline]
fn px_to_clip(px: f32, py: f32, target_w: f32, target_h: f32) -> [f32; 2] {
    [
        (px / target_w) * 2.0 - 1.0,
        1.0 - (py / target_h) * 2.0,
    ]
}

/// Coordinate transform parameters shared between 3D cockpit gauges and 2D screen overlays.
#[derive(Debug, Clone, Copy)]
pub struct RbrHudDrawSurfaceParams {
    pub target_w: f32,
    pub target_h: f32,
    pub atlas_w: f32,
    pub atlas_h: f32,
    pub origin_x: f32,
    pub origin_y: f32,
    pub elem_scale_x: f32,
    pub elem_scale_y: f32,
    pub opacity: f32,
    pub active_mode: u32,
    pub auto_hide_when_no_damage: bool,
    pub auto_hide_time_s: f32,
}

/// Evaluates all drawables in painter's order and appends textured 2D triangles to `out_verts`.
#[allow(clippy::too_many_arguments)]
pub fn emit_drawables_triangles(
    drawables: &[RbrHudDrawable],
    effects: &BTreeMap<String, RbrHudEffect>,
    atlas: &RbrHudAtlas,
    telem: &RbrHudTelemetrySnapshot,
    state: &mut RbrHudEvalState,
    dt_s: f32,
    params: RbrHudDrawSurfaceParams,
    out_verts: &mut Vec<RbrHudVertex>,
) {
    let dt = if dt_s.is_finite() {
        dt_s.clamp(0.0, 1.0 / 3.0)
    } else {
        0.0
    };
    state.ensure_len(drawables.len());
    state.elapsed_s += dt;

    // 1. Pre-pass for `autoHideWhenNoDamage` (`RBRHUD.dll!0x10352890..0x1035295d`):
    //    stays hidden on frame 0, resets `auto_hide_timer_s = auto_hide_time_s` whenever
    //    any `Damage` drawable changes level on subsequent frames.
    if params.auto_hide_when_no_damage {
        state.auto_hide_timer_s = (state.auto_hide_timer_s - dt).max(0.0);
        let mut any_changed = false;
        for (i, d) in drawables.iter().enumerate() {
            if let RbrHudDrawableKind::Damage {
                parts, calc_mode, ..
            } = &d.kind
            {
                let lvl = eval_damage_level(parts, *calc_mode, telem);
                if !state.first_frame && lvl != state.prev_damage_levels[i] {
                    any_changed = true;
                }
                state.prev_damage_levels[i] = lvl;
            }
        }
        if any_changed {
            state.auto_hide_timer_s = params.auto_hide_time_s;
        }
        state.first_frame = false;
        if state.auto_hide_timer_s <= 0.0 {
            return;
        }
    } else {
        state.first_frame = false;
    }

    if params.opacity <= 0.001 || params.target_w <= 0.0 || params.target_h <= 0.0 {
        return;
    }

    let inv_aw = 1.0 / params.atlas_w.max(1.0);
    let inv_ah = 1.0 / params.atlas_h.max(1.0);

    for (idx, d) in drawables.iter().enumerate() {
        // `RBRHUD.dll!0x10337f50 -> 0x10338020..0x1033803c` & `0x10352960` (`R1-A5-2`): update ALL
        // `Pulse` effect timers BEFORE `CMode::Update` (`0x10341839`) skips inactive-mode drawables
        // so hidden-mode pulses keep advancing/resetting instead of freezing stale phase.
        let mut pulse_alpha = 1.0f32;
        if !d.common.effects.is_empty() {
            for (eff_idx, eff_key) in d.common.effects.iter().enumerate() {
                let Some(eff) = effects.get(eff_key) else {
                    continue;
                };
                if eff.flags.has(RbrHudEffectFlags::PULSE) {
                    let cond = telem.eval_predicate(&eff.data, &eff.predicate);
                    // Exact `RBRHUD.dll!0x10332750..0x103327cf` (`A5-O7-8`): linear triangle wave
                    // with half-period `pulsespeed / 1000` (full period `2 * pulsespeed`), resetting
                    // to `(accum=0.0, dir=1)` (`1.0 -> 0.0` downward) whenever `!cond`.
                    let entry = state.pulse_state.entry((idx, eff_idx)).or_insert((0.0, 1));
                    if cond {
                        let half = (eff.pulse_speed_ms * 0.001).max(1e-4);
                        entry.0 += dt;
                        if entry.0 > half {
                            entry.0 = 0.0;
                            entry.1 ^= 1;
                        }
                        let u = (entry.0 / half).clamp(0.0, 1.0);
                        let p = if (entry.1 & 1) != 0 { 1.0 - u } else { u };
                        pulse_alpha *= p;
                    } else {
                        *entry = (0.0, 1);
                    }
                }
            }
        }

        // Mode filter (`RBRHUD.dll!0x10341839`): `mode == 0` draws on all modes;
        // `mode >= 1` draws iff `active_mode == mode`.
        if d.common.mode != 0 && d.common.mode != params.active_mode {
            continue;
        }

        // Evaluate attached effects (`AND` visibility default, sequential ColourChange + Pulse).
        let mut color = d.common.colour;
        if !d.common.effects.is_empty() {
            let mut vis_any_defined = false;
            let mut vis_and = true;
            let mut vis_or = false;
            for eff_key in &d.common.effects {
                let Some(eff) = effects.get(eff_key) else {
                    continue;
                };
                let cond = telem.eval_predicate(&eff.data, &eff.predicate);
                let mut eff_vis = true;
                let mut has_vis_rule = false;
                if eff.flags.has(RbrHudEffectFlags::SHOW) {
                    has_vis_rule = true;
                    eff_vis &= cond;
                }
                if eff.flags.has(RbrHudEffectFlags::HIDE) {
                    has_vis_rule = true;
                    eff_vis &= !cond;
                }
                if eff.flags.has(RbrHudEffectFlags::BLINK) {
                    has_vis_rule = true;
                    if cond {
                        let period_s = (eff.blink_speed_ms * 0.001).max(0.02);
                        let phase = ((state.elapsed_s / period_s).floor() as u64) & 1;
                        eff_vis &= phase == 0;
                    }
                }
                if has_vis_rule {
                    vis_any_defined = true;
                    vis_and &= eff_vis;
                    vis_or |= eff_vis;
                }
                if cond && eff.flags.has(RbrHudEffectFlags::COLOUR_CHANGE) {
                    color = eff.new_colour;
                }
            }
            color[3] *= pulse_alpha;
            if vis_any_defined {
                let visible = if d.common.effect_eval_or {
                    vis_or
                } else {
                    vis_and
                };
                if !visible {
                    continue;
                }
            }
        }

        let base_x = params.origin_x + d.common.xpos * params.elem_scale_x;
        let base_y = params.origin_y + d.common.ypos * params.elem_scale_y;
        let sx = d.common.scale * params.elem_scale_x;
        let sy = d.common.scale * params.elem_scale_y;

        match &d.kind {
            RbrHudDrawableKind::Permanent { .. } => {}
            RbrHudDrawableKind::Static { texture } => {
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                if let Some(r) = atlas.object(texture) {
                    push_rect_quad(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        d.common.rotation_deg,
                        None,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Simple {
                data,
                texture,
                predicate,
            } => {
                if !telem.eval_predicate(data, predicate) {
                    continue;
                }
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                if let Some(r) = atlas.object(texture) {
                    push_rect_quad(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        d.common.rotation_deg,
                        None,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Rotating {
                data,
                texture,
                pivot,
                points,
                digital,
                rotation_speed,
                spring_constant,
                damping_ratio,
            } => {
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                let val = telem.eval_numeric(data).unwrap_or(0.0);
                let target_deg = eval_piecewise_linear(points, val);
                let st = &mut state.needle_state[idx];
                let angle_deg = if *digital || !st.2 || dt <= 0.0 {
                    st.0 = target_deg;
                    st.1 = 0.0;
                    st.2 = true;
                    st.3 = 0.0;
                    target_deg
                } else {
                    // Exact `RBRHUD.dll!0x10329d90..0x1032a11b` (`CRotatingDrawable::Update`):
                    // persistent 90 Hz time accumulator clamped to `1/3 s`, explicit Euler step
                    // `acc = k * (target - cur) - 2 * sqrt(k) * zeta * vel`,
                    // `new_vel = vel + acc * H`, `cur += vel * H * rotationSpeed`.
                    const H: f32 = 1.0 / 90.0;
                    const MAX_ACCUM: f32 = 1.0 / 3.0;
                    let k = if spring_constant.is_finite() {
                        spring_constant.max(0.01)
                    } else {
                        30.0
                    };
                    let zeta = if damping_ratio.is_finite() {
                        damping_ratio.max(0.0)
                    } else {
                        2.0
                    };
                    let rot_spd = if rotation_speed.is_finite() {
                        rotation_speed.max(0.0)
                    } else {
                        10.0
                    };
                    let two_sqrt_k_zeta = 2.0 * k.sqrt() * zeta;
                    let mut accum = (st.3 + dt).min(MAX_ACCUM);
                    let mut cur = st.0;
                    let mut vel = st.1;
                    while accum >= H {
                        let acc = k * (target_deg - cur) - two_sqrt_k_zeta * vel;
                        let new_vel = vel + acc * H;
                        cur += vel * H * rot_spd;
                        vel = new_vel;
                        accum -= H;
                    }
                    st.0 = cur;
                    st.1 = vel;
                    st.3 = accum;
                    cur
                };
                if let Some(r) = atlas.object(texture) {
                    let piv = pivot.unwrap_or([r.w * 0.5, r.h * 0.5]);
                    push_rect_quad(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        angle_deg,
                        Some([piv[0] * sx, piv[1] * sy]),
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Expanding {
                data,
                texture,
                direction,
                points,
            } => {
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                let val = telem.eval_numeric(data).unwrap_or(0.0);
                let frac = eval_piecewise_linear(points, val).clamp(0.0, 1.0);
                if frac < 0.001 {
                    continue;
                }
                if let Some(r) = atlas.object(texture) {
                    let (mut px, mut py, mut pw, mut ph) = (base_x, base_y, r.w * sx, r.h * sy);
                    let mut uv_r = r;
                    match direction {
                        RbrHudExpandDir::Right => {
                            pw *= frac;
                            uv_r.w *= frac;
                        }
                        RbrHudExpandDir::Left => {
                            let cut_w = pw * (1.0 - frac);
                            let cut_u = uv_r.w * (1.0 - frac);
                            px += cut_w;
                            pw -= cut_w;
                            uv_r.x += cut_u;
                            uv_r.w -= cut_u;
                        }
                        RbrHudExpandDir::Down => {
                            ph *= frac;
                            uv_r.h *= frac;
                        }
                        RbrHudExpandDir::Up => {
                            let cut_h = ph * (1.0 - frac);
                            let cut_v = uv_r.h * (1.0 - frac);
                            py += cut_h;
                            ph -= cut_h;
                            uv_r.y += cut_v;
                            uv_r.h -= cut_v;
                        }
                    }
                    push_rect_quad(
                        out_verts,
                        px,
                        py,
                        pw,
                        ph,
                        uv_r,
                        d.common.rotation_deg,
                        None,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Pie {
                data,
                texture,
                points,
            } => {
                color[3] *= params.opacity;
                if color[3] <= 0.001 || points.len() < 2 {
                    continue;
                }
                let val = telem.eval_numeric(data).unwrap_or(0.0);
                let start_deg = points[0].1;
                let end_deg = eval_piecewise_linear(points, val);
                if let Some(r) = atlas.object(texture) {
                    push_pie_fan(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        start_deg,
                        end_deg,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Colour {
                data,
                texture,
                stops,
            } => {
                let val = telem.eval_numeric(data).unwrap_or(0.0);
                color = eval_colour_stops(stops, val, color);
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                if let Some(r) = atlas.object(texture) {
                    push_rect_quad(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        d.common.rotation_deg,
                        None,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Damage {
                texture,
                parts,
                levels,
                calc_mode,
            } => {
                let lvl = eval_damage_level(parts, *calc_mode, telem);
                // Retail `1..=5` guard (`RBRHUD.dll!0x103126d0`): `BeamNG` invalid `mode = 84`
                // leaves `lvl == 0`, preserving drawable's default white `colour`.
                if (1..=5).contains(&lvl) {
                    let disp = levels[(lvl - 1) as usize];
                    if disp.blink {
                        let phase = ((state.elapsed_s / 0.35).floor() as u64) & 1;
                        if phase == 1 {
                            continue;
                        }
                    }
                    color = disp.colour;
                }
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                if let Some(r) = atlas.object(texture) {
                    push_rect_quad(
                        out_verts,
                        base_x,
                        base_y,
                        r.w * sx,
                        r.h * sy,
                        r,
                        d.common.rotation_deg,
                        None,
                        color,
                        inv_aw,
                        inv_ah,
                        params.target_w,
                        params.target_h,
                    );
                }
            }
            RbrHudDrawableKind::Number {
                data,
                font,
                format,
                justification,
                prefix,
                suffix,
            } => {
                color[3] *= params.opacity;
                if color[3] <= 0.001 {
                    continue;
                }
                let Some(font_def) = atlas.font(font) else {
                    continue;
                };
                let mut text = String::new();
                if let Some(p) = prefix {
                    text.push_str(p);
                }
                if let Some(var) = data {
                    let low = var.trim().to_ascii_lowercase();
                    if let Some(s) = telem.eval_string(&low) {
                        text.push_str(s);
                    } else if low == "upshift" {
                        // Retail `RBRHUD.dll!0x1039d570` (`A5-O7-6`): `[ecx+0x68]` -> `"true"`/`"false"`.
                        text.push_str(if (telem.rpm - telem.gear_upshift_rpm) != 0.0 {
                            "true"
                        } else {
                            "false"
                        });
                    } else if low == "downshift" {
                        // Retail `RBRHUD.dll!0x10396230` (`A5-O7-6`): `[ecx+0x68]` -> `"true"`/`"false"`.
                        text.push_str(if (telem.gear_downshift_rpm - telem.rpm.max(0.0)) != 0.0 {
                            "true"
                        } else {
                            "false"
                        });
                    } else if low == "debug_true" {
                        text.push_str("true");
                    } else if low == "debug_false" {
                        text.push_str("false");
                    } else if let Some(v) = telem.eval_numeric(&low) {
                        text.push_str(&format_rbrhud_number(v, *format));
                    }
                }
                if let Some(s) = suffix {
                    text.push_str(s);
                }
                if text.is_empty() {
                    continue;
                }
                let space_w = font_def.space_advance_px() * sx;
                let mut total_w = 0.0f32;
                for ch in text.chars() {
                    if let Some(gr) = font_def.glyph_rect(ch) {
                        total_w += gr.w * sx;
                    } else if ch == ' ' {
                        total_w += space_w;
                    }
                }
                // Retail `RBRHUD.dll!0x1031bd9f..0x1031bdf3` -> `DrawString` (`0x103f6830`):
                // rotate both glyph quads and per-glyph baseline advance vectors by `rotation_deg`.
                let rot_deg = if d.common.rotation_deg.is_finite() {
                    d.common.rotation_deg
                } else {
                    0.0
                };
                let (sin_r, cos_r) = rot_deg.to_radians().sin_cos();
                let mut offset = match justification {
                    RbrHudJustification::Left => 0.0,
                    RbrHudJustification::Center => -total_w * 0.5,
                    RbrHudJustification::Right => -total_w,
                };
                for ch in text.chars() {
                    if let Some(gr) = font_def.glyph_rect(ch) {
                        let gw = gr.w * sx;
                        let gh = gr.h * sy;
                        let gx = base_x + offset * cos_r;
                        let gy = base_y + offset * sin_r;
                        push_rect_quad(
                            out_verts,
                            gx,
                            gy,
                            gw,
                            gh,
                            gr,
                            rot_deg,
                            if rot_deg.abs() > 1e-4 {
                                Some([0.0, 0.0])
                            } else {
                                None
                            },
                            color,
                            inv_aw,
                            inv_ah,
                            params.target_w,
                            params.target_h,
                        );
                        offset += gw;
                    } else if ch == ' ' {
                        offset += space_w;
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_rect_quad(
    out: &mut Vec<RbrHudVertex>,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    uv_rect: RbrHudRect,
    rotation_deg: f32,
    pivot_override: Option<[f32; 2]>,
    color: [f32; 4],
    inv_aw: f32,
    inv_ah: f32,
    target_w: f32,
    target_h: f32,
) {
    if w <= 0.0 || h <= 0.0 {
        return;
    }
    let u0 = uv_rect.x * inv_aw;
    let v0 = uv_rect.y * inv_ah;
    let u1 = (uv_rect.x + uv_rect.w) * inv_aw;
    let v1 = (uv_rect.y + uv_rect.h) * inv_ah;

    let corners: [[f32; 2]; 4] = if let Some([px, py]) = pivot_override {
        // `Rotating`: `(x, y)` is the world/screen pivot anchor; sprite local pivot `(px, py)` sits at `(x, y)`.
        let rad = rotation_deg.to_radians();
        let (sin_r, cos_r) = rad.sin_cos();
        let local = [[-px, -py], [w - px, -py], [w - px, h - py], [-px, h - py]];
        local.map(|[lx, ly]| [x + lx * cos_r - ly * sin_r, y + lx * sin_r + ly * cos_r])
    } else if rotation_deg.abs() > 1e-4 {
        let cx = x + w * 0.5;
        let cy = y + h * 0.5;
        let rad = rotation_deg.to_radians();
        let (sin_r, cos_r) = rad.sin_cos();
        let local = [
            [-w * 0.5, -h * 0.5],
            [w * 0.5, -h * 0.5],
            [w * 0.5, h * 0.5],
            [-w * 0.5, h * 0.5],
        ];
        local.map(|[lx, ly]| [cx + lx * cos_r - ly * sin_r, cy + lx * sin_r + ly * cos_r])
    } else {
        [[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
    };

    let uvs = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]];
    let v = [0, 1, 2, 3].map(|i| RbrHudVertex {
        pos: px_to_clip(corners[i][0], corners[i][1], target_w, target_h),
        uv: uvs[i],
        color,
    });
    out.extend_from_slice(&[v[0], v[1], v[2], v[0], v[2], v[3]]);
}

/// Exact `RBRHUD.dll!0x103f6b50..0x103f6d70` (`DrawPie`) linear quad-perimeter mapping in
/// normalized `[0, 1] × [0, 1]` UV/box coordinates starting at **`0°` = bottom-left `(0, 1)`**
/// (7:30 o'clock) and sweeping clockwise:
/// - `0..90`: left edge `(0, 1 - a/90)`
/// - `90..180`: top edge `((a - 90)/90, 0)`
/// - `180..270`: right edge `(1, (a - 180)/90)`
/// - `270..360`: bottom edge `(1 - (a - 270)/90, 1)`
fn unit_square_perimeter_uv01(deg: f32) -> [f32; 2] {
    let a = deg.rem_euclid(360.0);
    if a < 90.0 {
        [0.0, 1.0 - a / 90.0]
    } else if a < 180.0 {
        [(a - 90.0) / 90.0, 0.0]
    } else if a < 270.0 {
        [1.0, (a - 180.0) / 90.0]
    } else {
        [1.0 - (a - 270.0) / 90.0, 1.0]
    }
}

#[allow(clippy::too_many_arguments)]
fn push_pie_fan(
    out: &mut Vec<RbrHudVertex>,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    uv_rect: RbrHudRect,
    start_deg: f32,
    end_deg: f32,
    color: [f32; 4],
    inv_aw: f32,
    inv_ah: f32,
    target_w: f32,
    target_h: f32,
) {
    let sweep = (end_deg - start_deg).clamp(-360.0, 360.0);
    if sweep.abs() < 0.05 || w <= 0.0 || h <= 0.0 {
        return;
    }
    let (lo, hi) = if sweep >= 0.0 {
        (start_deg, start_deg + sweep)
    } else {
        (start_deg + sweep, start_deg)
    };
    let mut angles = Vec::with_capacity(8);
    angles.push(lo);
    // Insert every quad corner angle `90 * k` (`0°=BL, 90°=TL, 180°=TR, 270°=BR`) strictly inside `(lo, hi)`.
    let k_start = (lo / 90.0).floor() as i32;
    let k_end = (hi / 90.0).ceil() as i32;
    for k in k_start..=k_end {
        let a = 90.0 * k as f32;
        if a > lo + 1e-3 && a < hi - 1e-3 {
            angles.push(a);
        }
    }
    angles.push(hi);

    let cx = x + w * 0.5;
    let cy = y + h * 0.5;
    let uc = (uv_rect.x + uv_rect.w * 0.5) * inv_aw;
    let vc = (uv_rect.y + uv_rect.h * 0.5) * inv_ah;
    let center = RbrHudVertex {
        pos: px_to_clip(cx, cy, target_w, target_h),
        uv: [uc, vc],
        color,
    };

    let make_vert = |deg: f32| -> RbrHudVertex {
        let [ux, uy] = unit_square_perimeter_uv01(deg);
        let px = x + ux * w;
        let py = y + uy * h;
        let u = (uv_rect.x + ux * uv_rect.w) * inv_aw;
        let v = (uv_rect.y + uy * uv_rect.h) * inv_ah;
        RbrHudVertex {
            pos: px_to_clip(px, py, target_w, target_h),
            uv: [u, v],
            color,
        }
    };

    for seg in angles.windows(2) {
        let v1 = make_vert(seg[0]);
        let v2 = make_vert(seg[1]);
        out.extend_from_slice(&[center, v1, v2]);
    }
}

// ---------------------------------------------------------------------------
// CPU Texture Decoding, `texture_migrations.ini` Blit, & `Permanent` Bake
// ---------------------------------------------------------------------------

/// Decodes a `.png` or `.dds` file into top-level RGBA8 pixels `(width, height, rgba)`.
pub fn load_rgba8_image(path: &Path) -> Option<(u32, u32, Vec<u8>)> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase);
    if ext.as_deref() == Some("dds") {
        let bytes = fs::read(path).ok()?;
        let dds = DdsImage::parse(&bytes).ok()?;
        let rgba = dds.decode_rgba8(0).ok()?;
        return Some((dds.width, dds.height, rgba));
    }
    let img = image::open(path).ok()?.to_rgba8();
    let (w, h) = img.dimensions();
    Some((w, h, img.into_raw()))
}

/// Applies retail `texture_migrations.ini` normalized UV rect copies from `src_rgba`
/// (original car texture) onto `dst_rgba` (gauge remapped base texture), matching
/// `RBRHUD.dll!0x103406b0..0x103409fb` (nearest-neighbor, skipping degenerate/inverted rects).
#[allow(clippy::too_many_arguments)]
pub fn apply_texture_migrations_rgba(
    dst_rgba: &mut [u8],
    dst_w: u32,
    dst_h: u32,
    src_rgba: &[u8],
    src_w: u32,
    src_h: u32,
    migrations: &TextureMigrationTable,
    target_texture_name: &str,
) -> usize {
    if dst_w == 0 || dst_h == 0 || src_w == 0 || src_h == 0 {
        return 0;
    }
    let rects = migrations.valid_rects(target_texture_name);
    let mut applied = 0usize;
    for [x1, y1, x2, y2] in rects {
        let dx0 = ((x1 * dst_w as f32).floor() as u32).min(dst_w);
        let dy0 = ((y1 * dst_h as f32).floor() as u32).min(dst_h);
        let dx1 = ((x2 * dst_w as f32).floor() as u32).min(dst_w);
        let dy1 = ((y2 * dst_h as f32).floor() as u32).min(dst_h);
        let sx0 = ((x1 * src_w as f32).floor() as u32).min(src_w);
        let sy0 = ((y1 * src_h as f32).floor() as u32).min(src_h);
        let sx1 = ((x2 * src_w as f32).floor() as u32).min(src_w);
        let sy1 = ((y2 * src_h as f32).floor() as u32).min(src_h);
        let dw = dx1.saturating_sub(dx0);
        let dh = dy1.saturating_sub(dy0);
        let sw = sx1.saturating_sub(sx0);
        let sh = sy1.saturating_sub(sy0);
        if dw == 0 || dh == 0 || sw == 0 || sh == 0 {
            continue;
        }
        for ry in 0..dh {
            let sy = sy0 + ((ry as u64 * sh as u64) / dh as u64) as u32;
            let dy = dy0 + ry;
            for rx in 0..dw {
                let sx = sx0 + ((rx as u64 * sw as u64) / dw as u64) as u32;
                let dx = dx0 + rx;
                let si = ((sy as usize * src_w as usize) + sx as usize) * 4;
                let di = ((dy as usize * dst_w as usize) + dx as usize) * 4;
                if si + 4 <= src_rgba.len() && di + 4 <= dst_rgba.len() {
                    dst_rgba[di..di + 4].copy_from_slice(&src_rgba[si..si + 4]);
                }
            }
        }
        applied += 1;
    }
    applied
}

/// Bakes `type = permanent` drawables (`bmw_m3_e36/flipped/config1.ini`) onto the clean base
/// RGBA texture once at load using straight-alpha `SRC_ALPHA / ONE_MINUS_SRC_ALPHA`.
#[allow(clippy::too_many_arguments)]
pub fn bake_permanent_drawables_rgba(
    dst_rgba: &mut [u8],
    dst_w: u32,
    dst_h: u32,
    atlas_rgba: &[u8],
    atlas_w: u32,
    atlas_h: u32,
    atlas: &RbrHudAtlas,
    permanents: &[RbrHudDrawable],
) {
    if dst_w == 0 || dst_h == 0 || atlas_w == 0 || atlas_h == 0 {
        return;
    }
    for d in permanents {
        let RbrHudDrawableKind::Permanent { texture } = &d.kind else {
            continue;
        };
        let Some(rect) = atlas.object(texture) else {
            continue;
        };
        let scale = d.common.scale.max(0.01);
        let out_w = (rect.w * scale).round().max(1.0) as i32;
        let out_h = (rect.h * scale).round().max(1.0) as i32;
        let ox = d.common.xpos.round() as i32;
        let oy = d.common.ypos.round() as i32;
        for ry in 0..out_h {
            let dy = oy + ry;
            if dy < 0 || dy >= dst_h as i32 {
                continue;
            }
            let sy = (rect.y + (ry as f32 + 0.5) / scale).floor() as i32;
            if sy < 0 || sy >= atlas_h as i32 {
                continue;
            }
            for rx in 0..out_w {
                let dx = ox + rx;
                if dx < 0 || dx >= dst_w as i32 {
                    continue;
                }
                let sx = (rect.x + (rx as f32 + 0.5) / scale).floor() as i32;
                if sx < 0 || sx >= atlas_w as i32 {
                    continue;
                }
                let si = ((sy as usize * atlas_w as usize) + sx as usize) * 4;
                let di = ((dy as usize * dst_w as usize) + dx as usize) * 4;
                if si + 4 > atlas_rgba.len() || di + 4 > dst_rgba.len() {
                    continue;
                }
                let sa = atlas_rgba[si + 3] as f32 / 255.0;
                if sa <= 0.0 {
                    continue;
                }
                let inv_a = 1.0 - sa;
                for c in 0..3 {
                    let s = atlas_rgba[si + c] as f32;
                    let b = dst_rgba[di + c] as f32;
                    dst_rgba[di + c] = (s * sa + b * inv_a).clamp(0.0, 255.0).round() as u8;
                }
                let da = dst_rgba[di + 3] as f32 / 255.0;
                dst_rgba[di + 3] = ((sa + da * inv_a) * 255.0).clamp(0.0, 255.0).round() as u8;
            }
        }
    }
}

/// CPU-side scene descriptor attaching an active dynamic 3D cockpit gauge to `SceneData`.
#[derive(Debug, Clone)]
pub struct RbrHudGaugeSceneTarget {
    /// Index into `SceneData::textures` whose GPU `TextureView` will be replaced by the live RT.
    pub tex_idx: usize,
    /// Original remapped texture dimensions (coordinate space of `config` drawables & `DirtyRegion`s).
    pub orig_width: u32,
    pub orig_height: u32,
    /// Clean base RGBA8 pixels (already migrated & with `Permanent` drawables baked).
    pub base_rgba: Vec<u8>,
    /// Atlas RGBA8 pixels.
    pub atlas_width: u32,
    pub atlas_height: u32,
    pub atlas_rgba: Vec<u8>,
    pub atlas: RbrHudAtlas,
    pub config: RbrHudGaugeConfig,
}

// ---------------------------------------------------------------------------
// Shared GPU Pipeline Factory
// ---------------------------------------------------------------------------

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct RbrHudUniformRaw {
    params: [f32; 4],
}

fn create_rbrhud_pipeline(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    bgl: &wgpu::BindGroupLayout,
    label: &str,
) -> wgpu::RenderPipeline {
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("rbrhud_shader"),
        source: wgpu::ShaderSource::Wgsl(include_str!("rbrhud.wgsl").into()),
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some(label),
        bind_group_layouts: &[Some(bgl)],
        immediate_size: 0,
    });
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_rbrhud"),
            buffers: &[Some(RbrHudVertex::layout())],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_rbrhud"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                blend: Some(wgpu::BlendState {
                    color: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::SrcAlpha,
                        dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                        operation: wgpu::BlendOperation::Add,
                    },
                    alpha: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::One,
                        dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                        operation: wgpu::BlendOperation::Add,
                    },
                }),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            strip_index_format: None,
            front_face: wgpu::FrontFace::Ccw,
            cull_mode: None,
            unclipped_depth: false,
            polygon_mode: wgpu::PolygonMode::Fill,
            conservative: false,
        },
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        multiview_mask: None,
        cache: None,
    })
}

fn create_rbrhud_bgl(device: &wgpu::Device) -> wgpu::BindGroupLayout {
    device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("rbrhud_bgl"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    })
}

fn downsample_rgba8_if_needed(
    rgba: &[u8],
    w: u32,
    h: u32,
    max_dim: u32,
) -> (u32, u32, std::borrow::Cow<'_, [u8]>) {
    if w <= max_dim && h <= max_dim {
        return (w, h, std::borrow::Cow::Borrowed(rgba));
    }
    let scale = (max_dim as f32 / w.max(h) as f32).min(1.0);
    let nw = ((w as f32 * scale).floor() as u32).clamp(1, max_dim);
    let nh = ((h as f32 * scale).floor() as u32).clamp(1, max_dim);
    let mut out = vec![0u8; (nw as usize) * (nh as usize) * 4];
    for dy in 0..nh {
        let sy = ((dy as u64 * h as u64) / nh as u64) as u32;
        for dx in 0..nw {
            let sx = ((dx as u64 * w as u64) / nw as u64) as u32;
            let si = ((sy as usize * w as usize) + sx as usize) * 4;
            let di = ((dy as usize * nw as usize) + dx as usize) * 4;
            out[di..di + 4].copy_from_slice(&rgba[si..si + 4]);
        }
    }
    (nw, nh, std::borrow::Cow::Owned(out))
}

fn upload_srgb_rgba8_texture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    w: u32,
    h: u32,
    rgba: &[u8],
    usage: wgpu::TextureUsages,
) -> wgpu::Texture {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w.max(1),
            height: h.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage,
        texture_binding_view_dimension: None,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &tex,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        rgba,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(w.max(1) * 4),
            rows_per_image: Some(h.max(1)),
        },
        wgpu::Extent3d {
            width: w.max(1),
            height: h.max(1),
            depth_or_array_layers: 1,
        },
    );
    tex
}

// ---------------------------------------------------------------------------
// 3D Cockpit Gauge Offscreen RT Renderer
// ---------------------------------------------------------------------------

struct GaugeTargetGpu {
    orig_w: u32,
    orig_h: u32,
    gpu_w: u32,
    gpu_h: u32,
    atlas_w: u32,
    atlas_h: u32,
    base_tex: wgpu::Texture,
    live_tex: wgpu::Texture,
    live_view: wgpu::TextureView,
    atlas_bg: wgpu::BindGroup,
    atlas: RbrHudAtlas,
    config: RbrHudGaugeConfig,
    eval_state: RbrHudEvalState,
}

/// GPU offscreen RT renderer updating RSF 3D cockpit gauges each frame before the 3D scene pass.
pub(crate) struct RbrHudGaugeRenderer {
    bgl: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    uniform_buf: wgpu::Buffer,
    vertex_buf: wgpu::Buffer,
    vertex_cap: usize,
    targets: Vec<GaugeTargetGpu>,
    pub active_mode: u32,
    pub max_mode: u32,
    pub last_vertex_count: usize,
    scratch_verts: Vec<RbrHudVertex>,
}

impl RbrHudGaugeRenderer {
    pub fn new(device: &wgpu::Device) -> Self {
        let bgl = create_rbrhud_bgl(device);
        let pipeline = create_rbrhud_pipeline(
            device,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            &bgl,
            "rbrhud_gauge_rt_pipeline",
        );
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("rbrhud_gauge_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let uniform_raw = RbrHudUniformRaw {
            params: [0.0, 0.0, 0.0, 0.0], // Target is `Rgba8UnormSrgb` -> hardware sRGB encode
        };
        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rbrhud_gauge_uniform"),
            size: std::mem::size_of::<RbrHudUniformRaw>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        uniform_buf
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped rbrhud gauge uniform")
            .copy_from_slice(bytemuck::bytes_of(&uniform_raw));
        uniform_buf.unmap();

        let vertex_cap = 2048;
        let vertex_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rbrhud_gauge_vb"),
            size: (vertex_cap * std::mem::size_of::<RbrHudVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            bgl,
            pipeline,
            sampler,
            uniform_buf,
            vertex_buf,
            vertex_cap,
            targets: Vec::new(),
            active_mode: 1,
            max_mode: 1,
            last_vertex_count: 0,
            scratch_verts: Vec::new(),
        }
    }

    /// Rebuilds GPU RT targets for `scene.rbrhud_gauges` and returns a map of
    /// `tex_idx -> live TextureView` to slot directly into `SceneGpuResources`.
    pub fn load_for_scene(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        scene: &SceneData,
    ) -> BTreeMap<usize, wgpu::TextureView> {
        self.targets.clear();
        self.active_mode = 1;
        self.max_mode = 1;
        self.last_vertex_count = 0;

        let mut view_overrides = BTreeMap::new();
        let max_dim = device.limits().max_texture_dimension_2d.max(1024);

        for tgt in &scene.rbrhud_gauges {
            let (gpu_w, gpu_h, base_bytes) =
                downsample_rgba8_if_needed(&tgt.base_rgba, tgt.orig_width, tgt.orig_height, max_dim);
            let (ag_w, ag_h, atlas_bytes) = downsample_rgba8_if_needed(
                &tgt.atlas_rgba,
                tgt.atlas_width,
                tgt.atlas_height,
                max_dim,
            );

            let base_tex = upload_srgb_rgba8_texture(
                device,
                queue,
                "rbrhud_gauge_base",
                gpu_w,
                gpu_h,
                &base_bytes,
                wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::COPY_DST,
            );
            let live_tex = upload_srgb_rgba8_texture(
                device,
                queue,
                "rbrhud_gauge_live_rt",
                gpu_w,
                gpu_h,
                &base_bytes,
                wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::COPY_DST
                    | wgpu::TextureUsages::COPY_SRC
                    | wgpu::TextureUsages::TEXTURE_BINDING,
            );
            let live_view = live_tex.create_view(&wgpu::TextureViewDescriptor::default());
            let scene_view = live_tex.create_view(&wgpu::TextureViewDescriptor::default());

            let atlas_tex = upload_srgb_rgba8_texture(
                device,
                queue,
                "rbrhud_gauge_atlas",
                ag_w,
                ag_h,
                &atlas_bytes,
                wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            );
            let atlas_view = atlas_tex.create_view(&wgpu::TextureViewDescriptor::default());
            let atlas_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("rbrhud_gauge_atlas_bg"),
                layout: &self.bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&atlas_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(&self.sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: self.uniform_buf.as_entire_binding(),
                    },
                ],
            });

            self.max_mode = self.max_mode.max(tgt.config.max_mode);
            view_overrides.insert(tgt.tex_idx, scene_view);
            self.targets.push(GaugeTargetGpu {
                orig_w: tgt.orig_width,
                orig_h: tgt.orig_height,
                gpu_w,
                gpu_h,
                atlas_w: tgt.atlas_width,
                atlas_h: tgt.atlas_height,
                base_tex,
                live_tex,
                live_view,
                atlas_bg,
                eval_state: RbrHudEvalState::new(tgt.config.drawables.len()),
                atlas: tgt.atlas.clone(),
                config: tgt.config.clone(),
            });
        }
        view_overrides
    }

    pub fn target_count(&self) -> usize {
        self.targets.len()
    }

    pub fn cycle_mode(&mut self) -> u32 {
        let max_m = self.max_mode.max(1);
        self.active_mode = if self.active_mode >= max_m {
            1
        } else {
            self.active_mode + 1
        };
        self.active_mode
    }

    pub fn set_mode(&mut self, mode: u32) {
        self.active_mode = mode.clamp(1, self.max_mode.max(1));
    }

    pub fn reset_timers(&mut self) {
        for tgt in &mut self.targets {
            tgt.eval_state.reset();
        }
    }

    /// Updates all active 3D cockpit gauge RTs (`DirtyRegion` copy + batched 2D draw pass).
    pub fn render_frame(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        telem: &RbrHudTelemetrySnapshot,
        dt_s: f32,
    ) {
        self.last_vertex_count = 0;
        if self.targets.is_empty() {
            return;
        }
        let mut ranges: Vec<(usize, usize)> = Vec::with_capacity(self.targets.len());
        self.scratch_verts.clear();

        for tgt in &mut self.targets {
            let sx = tgt.gpu_w as f32 / tgt.orig_w.max(1) as f32;
            let sy = tgt.gpu_h as f32 / tgt.orig_h.max(1) as f32;

            // Step 1: restore clean base pixels inside each `DirtyRegion`.
            for dr in &tgt.config.dirty_regions {
                let x0 = ((dr.left as f32 * sx).floor() as u32).min(tgt.gpu_w);
                let y0 = ((dr.top as f32 * sy).floor() as u32).min(tgt.gpu_h);
                let x1 = ((dr.right as f32 * sx).ceil() as u32).min(tgt.gpu_w);
                let y1 = ((dr.bottom as f32 * sy).ceil() as u32).min(tgt.gpu_h);
                let cw = x1.saturating_sub(x0);
                let ch = y1.saturating_sub(y0);
                if cw > 0 && ch > 0 {
                    encoder.copy_texture_to_texture(
                        wgpu::TexelCopyTextureInfo {
                            texture: &tgt.base_tex,
                            mip_level: 0,
                            origin: wgpu::Origin3d { x: x0, y: y0, z: 0 },
                            aspect: wgpu::TextureAspect::All,
                        },
                        wgpu::TexelCopyTextureInfo {
                            texture: &tgt.live_tex,
                            mip_level: 0,
                            origin: wgpu::Origin3d { x: x0, y: y0, z: 0 },
                            aspect: wgpu::TextureAspect::All,
                        },
                        wgpu::Extent3d {
                            width: cw,
                            height: ch,
                            depth_or_array_layers: 1,
                        },
                    );
                }
            }

            // Step 2: evaluate drawables into shared vertex slice.
            let v_start = self.scratch_verts.len();
            emit_drawables_triangles(
                &tgt.config.drawables,
                &tgt.config.effects,
                &tgt.atlas,
                telem,
                &mut tgt.eval_state,
                dt_s,
                RbrHudDrawSurfaceParams {
                    target_w: tgt.gpu_w as f32,
                    target_h: tgt.gpu_h as f32,
                    atlas_w: tgt.atlas_w as f32,
                    atlas_h: tgt.atlas_h as f32,
                    origin_x: 0.0,
                    origin_y: 0.0,
                    elem_scale_x: sx,
                    elem_scale_y: sy,
                    opacity: 1.0,
                    active_mode: self.active_mode,
                    auto_hide_when_no_damage: false,
                    auto_hide_time_s: 0.0,
                },
                &mut self.scratch_verts,
            );
            let v_end = self.scratch_verts.len();
            ranges.push((v_start, v_end));
        }

        if self.scratch_verts.is_empty() {
            return;
        }
        self.last_vertex_count = self.scratch_verts.len();
        if self.scratch_verts.len() > self.vertex_cap {
            self.vertex_cap = self.scratch_verts.len().next_power_of_two();
            self.vertex_buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("rbrhud_gauge_vb"),
                size: (self.vertex_cap * std::mem::size_of::<RbrHudVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        queue.write_buffer(&self.vertex_buf, 0, bytemuck::cast_slice(&self.scratch_verts));

        for (tgt, (v_start, v_end)) in self.targets.iter().zip(ranges) {
            if v_end <= v_start {
                continue;
            }
            let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("rbrhud_gauge_rt_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &tgt.live_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rpass.set_pipeline(&self.pipeline);
            rpass.set_bind_group(0, &tgt.atlas_bg, &[]);
            rpass.set_vertex_buffer(0, self.vertex_buf.slice(..));
            rpass.draw(v_start as u32..v_end as u32, 0..1);
        }
    }

    /// Copies the live GPU RT texture of `target_idx` to CPU RGBA8 bytes for GPU verification tests.
    pub fn readback_target_rgba8(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        target_idx: usize,
    ) -> Option<(u32, u32, Vec<u8>)> {
        let tgt = self.targets.get(target_idx)?;
        let w = tgt.gpu_w;
        let h = tgt.gpu_h;
        let unpadded_bpr = w * 4;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let padded_bpr = unpadded_bpr.div_ceil(align) * align;
        let buf_size = u64::from(padded_bpr) * u64::from(h);
        let staging = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rbrhud_gauge_readback"),
            size: buf_size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("rbrhud_gauge_readback_enc"),
        });
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &tgt.live_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bpr),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        queue.submit(std::iter::once(enc.finish()));
        let slice = staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        rx.recv().ok()?.ok()?;
        let data = slice.get_mapped_range().ok()?;
        let mut out = vec![0u8; (w as usize) * (h as usize) * 4];
        for row in 0..h as usize {
            let src_off = row * padded_bpr as usize;
            let dst_off = row * unpadded_bpr as usize;
            out[dst_off..dst_off + unpadded_bpr as usize]
                .copy_from_slice(&data[src_off..src_off + unpadded_bpr as usize]);
        }
        drop(data);
        staging.unmap();
        Some((w, h, out))
    }
}

// ---------------------------------------------------------------------------
// 2D Screen-Space Overlay Renderer (Lazy Per-Atlas Cache; 0 MB VRAM When Off)
// ---------------------------------------------------------------------------

struct CachedOverlayAtlasGpu {
    width: u32,
    height: u32,
    bind_group: wgpu::BindGroup,
}

struct ActiveOverlayElement {
    element_rel: String,
    xpos: f32,
    ypos: f32,
    scale: f32,
    opacity: f32,
    transition_in: RbrHudTransition,
    transition_out: RbrHudTransition,
    element: RbrHudElement,
    atlas: RbrHudAtlas,
    atlas_tex_path: PathBuf,
    eval_state: RbrHudEvalState,
}

/// Which built-in HUD widget groups are actively covered by the currently loaded 2D RBRHUD
/// overlay preset (`Audit C M15`), so partial packs (`RallyClean*`, `RoadbookRecce`) and vanilla
/// installs without `Plugins/RBRHUD/` never lose uncovered built-in HUD widgets.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct RbrHudOverlayCoverage {
    pub covers_dash: bool,
    pub covers_timer: bool,
    pub covers_countdown: bool,
}

/// GPU 2D screen-space renderer for RSF `Plugins/RBRHUD/Overlays/*.ini` presets.
///
/// Allocates zero atlas textures while `pack == RbrHudOverlayPack::Off`.
pub(crate) struct RbrHudOverlayRenderer {
    bgl: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    uniform_buf: wgpu::Buffer,
    vertex_buf: wgpu::Buffer,
    vertex_cap: usize,
    game_root: Option<PathBuf>,
    config: RbrHudConfig,
    loaded_key: Option<(RbrHudOverlayPack, RbrHudPhase)>,
    elements: Vec<ActiveOverlayElement>,
    phase_elapsed_s: f32,
    /// Outgoing phase elements fading out via `transitionout=fade` (`Audit C L6`).
    outgoing_elements: Vec<ActiveOverlayElement>,
    outgoing_elapsed_s: f32,
    /// Lazy GPU texture cache keyed by canonicalized atlas image path (`0` entries when `Off`).
    atlas_cache: BTreeMap<PathBuf, CachedOverlayAtlasGpu>,
    pub last_vertex_count: usize,
    scratch_verts: Vec<RbrHudVertex>,
}

impl RbrHudOverlayRenderer {
    pub fn config(&self) -> &RbrHudConfig {
        &self.config
    }

    pub fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let bgl = create_rbrhud_bgl(device);
        let pipeline = create_rbrhud_pipeline(device, color_format, &bgl, "rbrhud_overlay_pipeline");
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("rbrhud_overlay_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let encode_srgb = if color_format.has_srgb_suffix() { 0.0 } else { 1.0 };
        let uniform_raw = RbrHudUniformRaw {
            params: [encode_srgb, 0.0, 0.0, 0.0],
        };
        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rbrhud_overlay_uniform"),
            size: std::mem::size_of::<RbrHudUniformRaw>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        uniform_buf
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped rbrhud overlay uniform")
            .copy_from_slice(bytemuck::bytes_of(&uniform_raw));
        uniform_buf.unmap();

        let vertex_cap = 2048;
        let vertex_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rbrhud_overlay_vb"),
            size: (vertex_cap * std::mem::size_of::<RbrHudVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            bgl,
            pipeline,
            sampler,
            uniform_buf,
            vertex_buf,
            vertex_cap,
            game_root: None,
            config: RbrHudConfig::default(),
            loaded_key: None,
            elements: Vec::new(),
            phase_elapsed_s: 0.0,
            outgoing_elements: Vec::new(),
            outgoing_elapsed_s: 0.0,
            atlas_cache: BTreeMap::new(),
            last_vertex_count: 0,
            scratch_verts: Vec::new(),
        }
    }

    pub fn set_game_root(&mut self, root: Option<&Path>) {
        let same = match (self.game_root.as_deref(), root) {
            (Some(a), Some(b)) => a == b,
            (None, None) => true,
            _ => false,
        };
        if same {
            return;
        }
        self.game_root = root.map(Path::to_path_buf);
        self.config = root.map(RbrHudConfig::load_or_default).unwrap_or_default();
        self.loaded_key = None;
        self.elements.clear();
        self.outgoing_elements.clear();
        self.outgoing_elapsed_s = 0.0;
        self.atlas_cache.clear();
    }

    pub fn reset_timers(&mut self) {
        self.phase_elapsed_s = 0.0;
        self.outgoing_elements.clear();
        self.outgoing_elapsed_s = 0.0;
        for el in &mut self.elements {
            el.eval_state.reset();
        }
    }

    pub fn cached_atlas_count(&self) -> usize {
        self.atlas_cache.len()
    }

    /// Classifies which built-in HUD widget groups (`dash`, `timer`, `countdown`) are provided by
    /// the currently loaded 2D RBRHUD overlay elements (`Audit C M15`).
    #[must_use]
    pub fn active_coverage(&self) -> RbrHudOverlayCoverage {
        let mut cov = RbrHudOverlayCoverage::default();
        for el in &self.elements {
            let rel_low = el.element_rel.to_ascii_lowercase();
            if rel_low.contains("digidash") || rel_low.contains("tacho") {
                cov.covers_dash = true;
            }
            if rel_low.contains("timer") {
                cov.covers_timer = true;
            }
            if rel_low.contains("countdown") {
                cov.covers_countdown = true;
            }
            for d in &el.element.drawables {
                let data_key = match &d.kind {
                    RbrHudDrawableKind::Simple { data, .. }
                    | RbrHudDrawableKind::Rotating { data, .. }
                    | RbrHudDrawableKind::Expanding { data, .. }
                    | RbrHudDrawableKind::Pie { data, .. }
                    | RbrHudDrawableKind::Colour { data, .. } => Some(data.as_str()),
                    RbrHudDrawableKind::Number { data, .. } => data.as_deref(),
                    RbrHudDrawableKind::Permanent { .. }
                    | RbrHudDrawableKind::Static { .. }
                    | RbrHudDrawableKind::Damage { .. } => None,
                };
                if let Some(k) = data_key {
                    match k.trim().to_ascii_lowercase().as_str() {
                        "rpm" | "rpmpercent" | "speedkph" | "speedkmh" | "speedmph" | "gear" => {
                            cov.covers_dash = true;
                        }
                        "racetime" | "racetimeminutes" | "racetimeseconds" => {
                            cov.covers_timer = true;
                        }
                        "countdowntimer" | "countdownended" => {
                            cov.covers_countdown = true;
                        }
                        _ => {}
                    }
                }
            }
        }
        cov
    }

    fn ensure_loaded(&mut self, pack: RbrHudOverlayPack, phase: RbrHudPhase) {
        if pack == RbrHudOverlayPack::Off {
            self.loaded_key = None;
            self.elements.clear();
            self.outgoing_elements.clear();
            self.outgoing_elapsed_s = 0.0;
            self.atlas_cache.clear();
            return;
        }
        if self.loaded_key == Some((pack, phase)) {
            return;
        }
        let same_pack_phase_change = self.loaded_key.is_some_and(|(p, ph)| p == pack && ph != phase);
        self.loaded_key = Some((pack, phase));
        self.outgoing_elements.clear();
        self.outgoing_elapsed_s = 0.0;
        if same_pack_phase_change {
            for el in self.elements.drain(..) {
                if el.transition_out == RbrHudTransition::Fade {
                    self.outgoing_elements.push(el);
                }
            }
        } else {
            self.elements.clear();
        }
        self.phase_elapsed_s = 0.0;

        let Some(root) = self.game_root.as_deref() else {
            return;
        };
        let Some(hud_root) = rbrhud_root(root) else {
            return;
        };
        let Some(preset_name) = pack.preset_filename(phase, &self.config) else {
            return;
        };
        let Some(overlays_dir) = resolve_path_ci(&hud_root, "Overlays") else {
            return;
        };
        let Some(elems_dir) = resolve_path_ci(&hud_root, "OverlayElements") else {
            return;
        };
        let Some(preset_path) = resolve_path_ci(&overlays_dir, &preset_name) else {
            return;
        };
        let Ok(preset_bytes) = fs::read(&preset_path) else {
            return;
        };
        let Ok(preset) = RbrHudOverlayPreset::parse(&String::from_utf8_lossy(&preset_bytes)) else {
            return;
        };

        for entry in preset.entries {
            let Some(el_path) = resolve_path_ci(&elems_dir, &entry.element_rel) else {
                continue;
            };
            let Ok(el_bytes) = fs::read(&el_path) else {
                continue;
            };
            let Ok(element) = RbrHudElement::parse(&String::from_utf8_lossy(&el_bytes)) else {
                continue;
            };
            let Some(atlas_ini_path) = resolve_path_ci(&elems_dir, &element.atlas_rel) else {
                continue;
            };
            let Ok(atlas_bytes) = fs::read(&atlas_ini_path) else {
                continue;
            };
            let Ok(atlas) = RbrHudAtlas::parse(&String::from_utf8_lossy(&atlas_bytes)) else {
                continue;
            };
            let Some(atlas_tex_path) = resolve_path_ci(&elems_dir, &atlas.texture_rel) else {
                continue;
            };
            let draw_len = element.drawables.len();
            self.elements.push(ActiveOverlayElement {
                element_rel: entry.element_rel,
                xpos: entry.xpos,
                ypos: entry.ypos,
                scale: entry.scale,
                opacity: entry.opacity,
                transition_in: entry.transition_in,
                transition_out: entry.transition_out,
                element,
                atlas,
                atlas_tex_path,
                eval_state: RbrHudEvalState::new(draw_len),
            });
        }
    }

    fn ensure_atlas_gpu(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        bgl: &wgpu::BindGroupLayout,
        sampler: &wgpu::Sampler,
        uniform_buf: &wgpu::Buffer,
        cache: &mut BTreeMap<PathBuf, CachedOverlayAtlasGpu>,
        path: &Path,
    ) -> Option<(u32, u32)> {
        if let Some(c) = cache.get(path) {
            return Some((c.width, c.height));
        }
        let (orig_w, orig_h, rgba) = load_rgba8_image(path)?;
        let max_dim = device.limits().max_texture_dimension_2d.max(1024);
        let (gw, gh, bytes) = downsample_rgba8_if_needed(&rgba, orig_w, orig_h, max_dim);
        let tex = upload_srgb_rgba8_texture(
            device,
            queue,
            "rbrhud_overlay_atlas",
            gw,
            gh,
            &bytes,
            wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        );
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rbrhud_overlay_atlas_bg"),
            layout: bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: uniform_buf.as_entire_binding(),
                },
            ],
        });
        cache.insert(
            path.to_path_buf(),
            CachedOverlayAtlasGpu {
                width: orig_w,
                height: orig_h,
                bind_group,
            },
        );
        Some((orig_w, orig_h))
    }

    /// Renders active 2D RBRHUD overlays onto `target_view` (no-op with 0 VRAM if `Off` or hidden).
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        viewport: (u32, u32),
        viewport_rect: Option<[u32; 4]>,
        pack: RbrHudOverlayPack,
        phase: RbrHudPhase,
        telem: &RbrHudTelemetrySnapshot,
        dt_s: f32,
        visible: bool,
    ) {
        self.last_vertex_count = 0;
        if pack == RbrHudOverlayPack::Off {
            self.ensure_loaded(pack, phase);
            return;
        }
        let viewport = match viewport_rect {
            Some([_, _, vw, vh]) if vw > 0 && vh > 0 => (vw, vh),
            _ => viewport,
        };
        if !visible || viewport.0 == 0 || viewport.1 == 0 {
            return;
        }
        self.ensure_loaded(pack, phase);
        if self.elements.is_empty() && self.outgoing_elements.is_empty() {
            return;
        }
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.25)
        } else {
            0.0
        };
        self.phase_elapsed_s += dt;
        let trans_time = match phase {
            RbrHudPhase::PreReplay | RbrHudPhase::InReplay | RbrHudPhase::PostReplay => {
                self.config.replay_overlay_transition_time_s
            }
            _ => self.config.race_overlay_transition_time_s,
        };
        if !self.outgoing_elements.is_empty() {
            self.outgoing_elapsed_s += dt;
            if trans_time <= 1e-3 || self.outgoing_elapsed_s >= trans_time {
                self.outgoing_elements.clear();
            }
        }
        let safe = compute_safe_box_16_9(viewport.0 as f32, viewport.1 as f32);

        self.scratch_verts.clear();
        let mut batches: Vec<(PathBuf, usize, usize)> = Vec::new();

        // Render outgoing `transitionout=fade` elements first (`Audit C L6`), then incoming elements.
        let out_alpha_scale = if trans_time > 1e-3 {
            (1.0 - self.outgoing_elapsed_s / trans_time).clamp(0.0, 1.0)
        } else {
            0.0
        };
        for el in &mut self.outgoing_elements {
            if out_alpha_scale <= 0.001 {
                continue;
            }
            let Some((atlas_w, atlas_h)) = Self::ensure_atlas_gpu(
                device,
                queue,
                &self.bgl,
                &self.sampler,
                &self.uniform_buf,
                &mut self.atlas_cache,
                &el.atlas_tex_path,
            ) else {
                continue;
            };
            let ([ox, oy], elem_scale) =
                overlay_element_origin_and_scale(safe, el.xpos, el.ypos, el.scale);
            let v_start = self.scratch_verts.len();
            emit_drawables_triangles(
                &el.element.drawables,
                &el.element.effects,
                &el.atlas,
                telem,
                &mut el.eval_state,
                dt,
                RbrHudDrawSurfaceParams {
                    target_w: viewport.0 as f32,
                    target_h: viewport.1 as f32,
                    atlas_w: atlas_w as f32,
                    atlas_h: atlas_h as f32,
                    origin_x: ox,
                    origin_y: oy,
                    elem_scale_x: elem_scale,
                    elem_scale_y: elem_scale,
                    opacity: el.opacity * out_alpha_scale,
                    active_mode: 1,
                    auto_hide_when_no_damage: el.element.auto_hide_when_no_damage,
                    auto_hide_time_s: el.element.auto_hide_time_s,
                },
                &mut self.scratch_verts,
            );
            let v_end = self.scratch_verts.len();
            if v_end > v_start {
                if let Some(last) = batches.last_mut()
                    && last.0 == el.atlas_tex_path
                    && last.2 == v_start
                {
                    last.2 = v_end;
                } else {
                    batches.push((el.atlas_tex_path.clone(), v_start, v_end));
                }
            }
        }

        for el in &mut self.elements {
            let Some((atlas_w, atlas_h)) = Self::ensure_atlas_gpu(
                device,
                queue,
                &self.bgl,
                &self.sampler,
                &self.uniform_buf,
                &mut self.atlas_cache,
                &el.atlas_tex_path,
            ) else {
                continue;
            };
            let trans_alpha = match el.transition_in {
                RbrHudTransition::Fade if trans_time > 1e-3 => {
                    (self.phase_elapsed_s / trans_time).clamp(0.0, 1.0)
                }
                _ => 1.0,
            };
            let ([ox, oy], elem_scale) =
                overlay_element_origin_and_scale(safe, el.xpos, el.ypos, el.scale);
            let v_start = self.scratch_verts.len();
            emit_drawables_triangles(
                &el.element.drawables,
                &el.element.effects,
                &el.atlas,
                telem,
                &mut el.eval_state,
                dt,
                RbrHudDrawSurfaceParams {
                    target_w: viewport.0 as f32,
                    target_h: viewport.1 as f32,
                    atlas_w: atlas_w as f32,
                    atlas_h: atlas_h as f32,
                    origin_x: ox,
                    origin_y: oy,
                    elem_scale_x: elem_scale,
                    elem_scale_y: elem_scale,
                    opacity: el.opacity * trans_alpha,
                    active_mode: 1,
                    auto_hide_when_no_damage: el.element.auto_hide_when_no_damage,
                    auto_hide_time_s: el.element.auto_hide_time_s,
                },
                &mut self.scratch_verts,
            );
            let v_end = self.scratch_verts.len();
            if v_end > v_start {
                if let Some(last) = batches.last_mut()
                    && last.0 == el.atlas_tex_path
                    && last.2 == v_start
                {
                    last.2 = v_end;
                } else {
                    batches.push((el.atlas_tex_path.clone(), v_start, v_end));
                }
            }
        }

        if self.scratch_verts.is_empty() || batches.is_empty() {
            return;
        }
        self.last_vertex_count = self.scratch_verts.len();
        if self.scratch_verts.len() > self.vertex_cap {
            self.vertex_cap = self.scratch_verts.len().next_power_of_two();
            self.vertex_buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("rbrhud_overlay_vb"),
                size: (self.vertex_cap * std::mem::size_of::<RbrHudVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        queue.write_buffer(&self.vertex_buf, 0, bytemuck::cast_slice(&self.scratch_verts));

        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbrhud_overlay_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        rpass.set_pipeline(&self.pipeline);
        if let Some([vx, vy, vw, vh]) = viewport_rect
            && vw > 0
            && vh > 0
        {
            rpass.set_viewport(vx as f32, vy as f32, vw as f32, vh as f32, 0.0, 1.0);
            rpass.set_scissor_rect(vx, vy, vw, vh);
        }
        rpass.set_vertex_buffer(0, self.vertex_buf.slice(..));
        for (atlas_path, v_start, v_end) in batches {
            if let Some(cached) = self.atlas_cache.get(&atlas_path) {
                rpass.set_bind_group(0, &cached.bind_group, &[]);
                rpass.draw(v_start as u32..v_end as u32, 0..1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::rbrhud::{RbrHudDamageDisp, RbrHudDrawableCommon};

    fn dummy_atlas() -> RbrHudAtlas {
        RbrHudAtlas::parse(
            "[MAIN]\n\
             texture=a.png\n\
             [Objects]\n\
             bar=0,0,100,20\n\
             needle=0,20,20,80\n\
             pie=0,100,100,100\n\
             [Font]\n\
             simplefont=0,200,130,20\n",
        )
        .expect("dummy atlas")
    }

    fn base_params() -> RbrHudDrawSurfaceParams {
        RbrHudDrawSurfaceParams {
            target_w: 1000.0,
            target_h: 1000.0,
            atlas_w: 1000.0,
            atlas_h: 1000.0,
            origin_x: 0.0,
            origin_y: 0.0,
            elem_scale_x: 1.0,
            elem_scale_y: 1.0,
            opacity: 1.0,
            active_mode: 1,
            auto_hide_when_no_damage: false,
            auto_hide_time_s: 5.0,
        }
    }

    #[test]
    fn expanding_crops_both_rect_and_uv_and_supports_descending_maps() {
        let atlas = dummy_atlas();
        let draw = RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "cd".to_string(),
                mode: 0,
                xpos: 100.0,
                ypos: 100.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec![],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Expanding {
                data: "CountdownTimer".to_string(),
                texture: "bar".to_string(),
                direction: RbrHudExpandDir::Up,
                // Descending countdown map: 6.95 -> 0.0, 6.0 -> 1.0
                points: vec![(6.95, 0.0), (6.0, 1.0)],
            },
        };
        let mut telem = RbrHudTelemetrySnapshot {
            countdown_timer_s: 6.475, // exact midpoint -> frac = 0.5
            ..Default::default()
        };
        let mut state = RbrHudEvalState::new(1);
        let mut verts = Vec::new();
        emit_drawables_triangles(
            std::slice::from_ref(&draw),
            &BTreeMap::new(),
            &atlas,
            &telem,
            &mut state,
            0.016,
            base_params(),
            &mut verts,
        );
        assert_eq!(verts.len(), 6);
        // Upward expansion at 50%: top y should move down by 10 px (from 100 -> 110), UV v0 moves from 0.0 -> 0.01.
        let min_v = verts.iter().map(|v| v.uv[1]).fold(f32::INFINITY, f32::min);
        let max_v = verts
            .iter()
            .map(|v| v.uv[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((min_v - 0.01).abs() < 1e-4, "expected v0=0.01, got {min_v}");
        assert!((max_v - 0.02).abs() < 1e-4, "expected v1=0.02, got {max_v}");

        // Below 0.001 skips emitting any vertices.
        telem.countdown_timer_s = 7.0;
        verts.clear();
        emit_drawables_triangles(
            &[draw],
            &BTreeMap::new(),
            &atlas,
            &telem,
            &mut state,
            0.016,
            base_params(),
            &mut verts,
        );
        assert!(verts.is_empty());
    }

    #[test]
    fn rotating_digital_snaps_while_analog_damps_smoothly_and_pie_spans_quadrants() {
        let atlas = dummy_atlas();
        let make_rot = |digital: bool| RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "rot".to_string(),
                mode: 0,
                xpos: 500.0,
                ypos: 500.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec![],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Rotating {
                data: "RPM".to_string(),
                texture: "needle".to_string(),
                pivot: Some([10.0, 40.0]),
                points: vec![(0.0, 0.0), (8000.0, 240.0)],
                digital,
                rotation_speed: 10.0,
                spring_constant: 30.0,
                damping_ratio: 2.0,
            },
        };
        let mut telem = RbrHudTelemetrySnapshot {
            rpm: 0.0,
            ..Default::default()
        };
        let mut st_dig = RbrHudEvalState::new(1);
        let mut st_ana = RbrHudEvalState::new(1);
        let mut verts = Vec::new();
        // Frame 0 initializes at 0 deg
        emit_drawables_triangles(
            &[make_rot(true)],
            &BTreeMap::new(),
            &atlas,
            &telem,
            &mut st_dig,
            0.016,
            base_params(),
            &mut verts,
        );
        emit_drawables_triangles(
            &[make_rot(false)],
            &BTreeMap::new(),
            &atlas,
            &telem,
            &mut st_ana,
            0.016,
            base_params(),
            &mut verts,
        );
        // Step jump to 8000 RPM (240 deg) over 2 frames (`2 * 0.016s` -> 2 fixed `1/90s` steps so
        // explicit Euler advances velocity on step 1 and position on step 2 per `RBRHUD.dll!0x1032a0c1`).
        telem.rpm = 8000.0;
        for _ in 0..2 {
            verts.clear();
            emit_drawables_triangles(
                &[make_rot(true)],
                &BTreeMap::new(),
                &atlas,
                &telem,
                &mut st_dig,
                0.016,
                base_params(),
                &mut verts,
            );
            emit_drawables_triangles(
                &[make_rot(false)],
                &BTreeMap::new(),
                &atlas,
                &telem,
                &mut st_ana,
                0.016,
                base_params(),
                &mut verts,
            );
        }
        assert!((st_dig.needle_state[0].0 - 240.0).abs() < 1e-3);
        assert!(
            st_ana.needle_state[0].0 > 0.5 && st_ana.needle_state[0].0 < 200.0,
            "analog needle must damp smoothly, got {}",
            st_ana.needle_state[0].0
        );

        // Pie spanning -19.5..327 deg cuts all 4 diagonal corners (5 fan triangles = 15 verts).
        let pie = RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "pie".to_string(),
                mode: 0,
                xpos: 200.0,
                ypos: 200.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec![],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Pie {
                data: "RPM".to_string(),
                texture: "pie".to_string(),
                points: vec![(0.0, -19.5), (8000.0, 327.0)],
            },
        };
        verts.clear();
        let mut st_pie = RbrHudEvalState::new(1);
        emit_drawables_triangles(
            &[pie],
            &BTreeMap::new(),
            &atlas,
            &telem,
            &mut st_pie,
            0.016,
            base_params(),
            &mut verts,
        );
        assert_eq!(verts.len(), 15, "4 corner splits -> 5 radial triangles (15 verts)");
    }

    #[test]
    fn damage_modes_beamng_invalid_guard_autohide_and_multi_effect_and() {
        let atlas = dummy_atlas();
        let mut telem = RbrHudTelemetrySnapshot {
            damage_radiator: 1,
            damage_engine: 4,
            rpm: 6500.0,
            gear_upshift_rpm: 6800.0,
            ..Default::default()
        };
        let parts = vec!["DamageRadiator".to_string(), "DamageEngine".to_string()];
        assert_eq!(eval_damage_level(&parts, RbrHudDamageCalcMode::Max, &telem), 4);
        assert_eq!(eval_damage_level(&parts, RbrHudDamageCalcMode::Avg, &telem), 2);
        assert_eq!(eval_damage_level(&parts, RbrHudDamageCalcMode::Min, &telem), 1);
        assert_eq!(
            eval_damage_level(&parts, RbrHudDamageCalcMode::Invalid(84), &telem),
            0,
            "BeamNG invalid mode=84 must evaluate to 0 (default colour fallback)"
        );

        // `UpShift` signed delta (`6500 - 6800 = -300`, falsy for bool, >= -400 for threshold)
        assert!((telem.eval_numeric("UpShift").unwrap() - (-300.0)).abs() < 1e-3);
        assert!(!telem.eval_bool("UpShift"));
        assert!(telem.eval_predicate("UpShift", &RbrHudPredicate::Threshold(-400.0)));
        telem.rpm = 6850.0;
        assert!(telem.eval_bool("UpShift"));

        // `autoHideWhenNoDamage`: hidden on frame 0, reveals on damage level change, hides after 5s.
        let dmg_draw = RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "dmg".to_string(),
                mode: 0,
                xpos: 0.0,
                ypos: 0.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec![],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Damage {
                texture: "bar".to_string(),
                parts,
                levels: [RbrHudDamageDisp {
                    colour: [1.0, 0.0, 0.0, 1.0],
                    blink: false,
                }; 5],
                calc_mode: RbrHudDamageCalcMode::Max,
            },
        };
        let mut p = base_params();
        p.auto_hide_when_no_damage = true;
        p.auto_hide_time_s = 5.0;
        let mut st = RbrHudEvalState::new(1);
        let mut verts = Vec::new();
        emit_drawables_triangles(std::slice::from_ref(&dmg_draw), &BTreeMap::new(), &atlas, &telem, &mut st, 0.016, p, &mut verts);
        assert!(verts.is_empty(), "frame 0 must stay hidden");

        telem.damage_engine = 5;
        emit_drawables_triangles(std::slice::from_ref(&dmg_draw), &BTreeMap::new(), &atlas, &telem, &mut st, 0.016, p, &mut verts);
        assert_eq!(verts.len(), 6, "damage transition must reveal widget");

        // Advance > 5.0 s in 0.25 s steps (dt is capped to 1/3 s) -> auto-hides again!
        for _ in 0..22 {
            verts.clear();
            emit_drawables_triangles(std::slice::from_ref(&dmg_draw), &BTreeMap::new(), &atlas, &telem, &mut st, 0.25, p, &mut verts);
        }
        assert!(verts.is_empty(), "widget must hide again after 5.0 s");

        // Multi-effect `AND`: `Show(true)` AND `Hide(true -> false)` = hidden.
        let mut effs = BTreeMap::new();
        effs.insert(
            "e1".to_string(),
            RbrHudEffect {
                name: "e1".to_string(),
                flags: RbrHudEffectFlags(RbrHudEffectFlags::SHOW),
                data: "CountdownEnded".to_string(),
                predicate: RbrHudPredicate::Truthy,
                blink_speed_ms: 500.0,
                pulse_speed_ms: 500.0,
                new_colour: [1.0; 4],
            },
        );
        effs.insert(
            "e2".to_string(),
            RbrHudEffect {
                name: "e2".to_string(),
                flags: RbrHudEffectFlags(RbrHudEffectFlags::HIDE),
                data: "UpShift".to_string(),
                predicate: RbrHudPredicate::Truthy,
                blink_speed_ms: 500.0,
                pulse_speed_ms: 500.0,
                new_colour: [1.0; 4],
            },
        );
        let static_d = RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "s".to_string(),
                mode: 0,
                xpos: 0.0,
                ypos: 0.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec!["e1".to_string(), "e2".to_string()],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Static {
                texture: "bar".to_string(),
            },
        };
        verts.clear();
        let mut st2 = RbrHudEvalState::new(1);
        emit_drawables_triangles(std::slice::from_ref(&static_d), &effs, &atlas, &telem, &mut st2, 0.016, base_params(), &mut verts);
        assert!(verts.is_empty(), "AND of Show(true) and Hide(true) must hide");
        telem.rpm = 5000.0; // UpShift now false -> Hide(false)=true -> Show(true) AND true = visible!
        emit_drawables_triangles(&[static_d], &effs, &atlas, &telem, &mut st2, 0.016, base_params(), &mut verts);
        assert_eq!(verts.len(), 6);
    }

    #[test]
    fn texture_migrations_rgba_blits_valid_rects_and_skips_malformed() {
        let mut dst = vec![10u8; 8 * 8 * 4];
        let src = vec![200u8; 8 * 8 * 4];
        let table = TextureMigrationTable::parse(
            "[test.dds]\n\
             migrations=0.0,0.0,0.5,0.5;0.5,0.75,1.0,0.25;0.25,0.5,0.75,0.5\n",
        );
        let applied = apply_texture_migrations_rgba(&mut dst, 8, 8, &src, 8, 8, &table, "test.dds");
        assert_eq!(applied, 1, "only 1 valid rect should apply; inverted and zero-height skipped");
        assert_eq!(dst[0], 200, "top-left pixel migrated from src");
        assert_eq!(dst[(7 * 8 + 7) * 4], 10, "bottom-right pixel untouched");
    }

    #[test]
    fn audit_c_rbrhud_missing_vars_pie_bottom_left_mapping_and_rotated_numbers() {
        // 1. All 12 newly wired retail RBRHUD variables evaluate cleanly (`Audit C H3`).
        let snap = RbrHudTelemetrySnapshot {
            speed_kph: 100.0,
            ground_speed_kph: 96.5,
            rpm: 6850.0,
            rpm_limit: 7000.0,
            gear_downshift_rpm: 2800.0,
            radiator_coolant_temp_c: 84.5,
            wheel_slip: 0.32,
            engine_off: false,
            race_time_s: 125.5,
            system_time_s: 36_615.0, // 10:10:15
            ..Default::default()
        };
        assert_eq!(snap.eval_numeric("EngineOn"), Some(1.0));
        assert_eq!(snap.eval_numeric("GroundSpeedKPH"), Some(96.5));
        assert_eq!(snap.eval_numeric("RadiatorCoolantTemperatureC"), Some(84.5));
        assert_eq!(snap.eval_numeric("WheelSlip"), Some(0.32));
        assert_eq!(snap.eval_numeric("RPMLimit"), Some(-150.0));
        assert_eq!(snap.eval_numeric("DownShift"), Some(2800.0 - 6850.0));
        // 1a. Retail `DownShift` predicate semantics (`RBRHUD.dll!0x10396280..0x10396322`, `Audit C R2`):
        //     matches shipped `PORSCHE_GT3_RGT/Cosworth/config1.ini [lowrpmlight]` (`threshold = -3900.0`)
        //     with `downshift_rpm == 0.0` guard in Reverse/Neutral/1st gear.
        let ds_low = RbrHudTelemetrySnapshot {
            rpm: 2000.0,
            gear_downshift_rpm: 6000.0,
            ..Default::default()
        };
        let ds_mid = RbrHudTelemetrySnapshot {
            rpm: 2500.0,
            gear_downshift_rpm: 6000.0,
            ..Default::default()
        };
        let ds_high = RbrHudTelemetrySnapshot {
            rpm: 6500.0,
            gear_downshift_rpm: 6000.0,
            ..Default::default()
        };
        let ds_zero = RbrHudTelemetrySnapshot {
            rpm: 0.0,
            gear_downshift_rpm: 0.0,
            ..Default::default()
        };
        assert!(ds_low.eval_predicate("DownShift", &RbrHudPredicate::Threshold(-3900.0)));
        assert!(!ds_mid.eval_predicate("DownShift", &RbrHudPredicate::Threshold(-3900.0)));
        assert!(ds_mid.eval_predicate("DownShift", &RbrHudPredicate::Truthy));
        assert!(!ds_high.eval_predicate("DownShift", &RbrHudPredicate::Truthy));
        assert!(ds_mid.eval_predicate("DownShift", &RbrHudPredicate::Limit(-3500.0)));
        assert!(!ds_low.eval_predicate("DownShift", &RbrHudPredicate::Limit(-3500.0)));
        // Exact `RBRHUD.dll!0x103962e0..0x10396322` (`A5-O7-6`): `DownShift` `Truthy`/`Limit`/
        // `Threshold` do NOT guard on `downshift_rpm != 0` (`rpm=0, ds=0` -> `0 <= 0` true!).
        assert!(ds_zero.eval_predicate("DownShift", &RbrHudPredicate::Truthy));
        assert!(!ds_zero.eval_predicate("DownShift", &RbrHudPredicate::Threshold(-3900.0)));
        assert!(ds_zero.eval_predicate("DownShift", &RbrHudPredicate::Threshold(500.0)));
        assert!(ds_zero.eval_predicate("DownShift", &RbrHudPredicate::Limit(-1000.0)));
        assert_eq!(ds_zero.eval_numeric("DownShift"), Some(0.0));
        assert!((snap.eval_numeric("RaceTimeMinutes").unwrap() - (125.5 / 60.0)).abs() < 1e-4);
        assert!((snap.eval_numeric("RaceTimeSeconds").unwrap() - 5.5).abs() < 1e-4);
        assert_eq!(snap.eval_numeric("SystemTime"), Some(36_615.0));
        assert_eq!(snap.eval_numeric("SystemTimeHours"), Some(10.0));
        assert_eq!(snap.eval_numeric("SystemTimeMinutes"), Some(10.0));
        assert_eq!(snap.eval_numeric("SystemTimeSeconds"), Some(15.0));

        // 1b. Retail `BatteryVoltage` (`14.5 V` engine running, `10.4 + level * 2.4` engine off,
        // `Audit C M12`) and gauge `TurboPressureBar` (`0.0` default, `Audit C M13`).
        assert_eq!(snap.eval_numeric("BatteryLevel"), Some(1.0));
        assert_eq!(snap.eval_numeric("BatteryVoltage"), Some(14.5));
        assert_eq!(snap.eval_numeric("TurboPressureBar"), Some(0.0));
        let off_snap = RbrHudTelemetrySnapshot {
            engine_off: true,
            battery_level_01: 0.5,
            turbo_pressure_bar: 1.25,
            ..Default::default()
        };
        assert!((off_snap.eval_numeric("BatteryVoltage").unwrap() - 11.6).abs() < 1e-4);
        assert_eq!(off_snap.eval_numeric("BatteryLevel"), Some(0.5));
        assert!((off_snap.eval_numeric("TurboPressureBar").unwrap() - 1.25).abs() < 1e-4);

        // 2. `DrawPie` (`RBRHUD.dll!0x103f6b50`) starts at 0° = bottom-left (0, 1) and sweeps
        //    linearly across 90°=TL (0,0), 180°=TR (1,0), 270°=BR (1,1) (`Audit C H4`).
        assert_eq!(unit_square_perimeter_uv01(0.0), [0.0, 1.0]);
        assert_eq!(unit_square_perimeter_uv01(45.0), [0.0, 0.5]);
        assert_eq!(unit_square_perimeter_uv01(90.0), [0.0, 0.0]);
        assert_eq!(unit_square_perimeter_uv01(135.0), [0.5, 0.0]);
        assert_eq!(unit_square_perimeter_uv01(180.0), [1.0, 0.0]);
        assert_eq!(unit_square_perimeter_uv01(270.0), [1.0, 1.0]);
        let mut pie_verts = Vec::new();
        push_pie_fan(
            &mut pie_verts,
            0.0,
            0.0,
            100.0,
            100.0,
            RbrHudRect { x: 0.0, y: 0.0, w: 100.0, h: 100.0 },
            0.0,
            180.0,
            [1.0; 4],
            0.01,
            0.01,
            100.0,
            100.0,
        );
        // 0°..180° crosses exactly one quad corner (90° = TL) -> 2 triangles (6 verts).
        assert_eq!(pie_verts.len(), 6);
        assert!((pie_verts[1].uv[0] - 0.0).abs() < 1e-5 && (pie_verts[1].uv[1] - 1.0).abs() < 1e-5);
        assert!((pie_verts[2].uv[0] - 0.0).abs() < 1e-5 && (pie_verts[2].uv[1] - 0.0).abs() < 1e-5);
        assert!((pie_verts[5].uv[0] - 1.0).abs() < 1e-5 && (pie_verts[5].uv[1] - 0.0).abs() < 1e-5);

        // 3. Rotated `type = Number` advances glyphs along `(cos 90°, sin 90°) = (0, +1)` (`Audit C H5`).
        let mut atlas = RbrHudAtlas {
            texture_rel: String::new(),
            objects: BTreeMap::new(),
            fonts: BTreeMap::new(),
        };
        atlas.fonts.insert(
            "f".to_string(),
            rbr_formats::rbrhud::RbrHudFont::SimpleFont(RbrHudRect {
                x: 0.0,
                y: 0.0,
                w: 130.0, // 10 px per cell across 13 SimpleFont cells
                h: 20.0,
            }),
        );
        let num_d = RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "rot_num".to_string(),
                mode: 0,
                xpos: 50.0,
                ypos: 50.0,
                scale: 1.0,
                rotation_deg: 90.0,
                colour: [1.0; 4],
                effects: Vec::new(),
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Number {
                data: Some("SpeedKPH".to_string()),
                font: "f".to_string(),
                format: RbrHudNumberFormat::Whole,
                justification: RbrHudJustification::Left,
                prefix: None,
                suffix: None,
            },
        };
        let num_snap = RbrHudTelemetrySnapshot {
            speed_kph: 10.0, // "10" -> 2 glyphs
            ..Default::default()
        };
        let mut num_verts = Vec::new();
        let mut st = RbrHudEvalState::new(1);
        emit_drawables_triangles(
            &[num_d],
            &BTreeMap::new(),
            &atlas,
            &num_snap,
            &mut st,
            0.016,
            base_params(),
            &mut num_verts,
        );
        assert_eq!(num_verts.len(), 12);
        // Second glyph origin (vert[6]) advances downward (+10 px in 1000px target -> -0.02 clip Y),
        // NOT rightward (+X in px -> +0.02 clip X).
        assert!((num_verts[6].pos[0] - num_verts[0].pos[0]).abs() < 1e-4);
        assert!(((num_verts[6].pos[1] - num_verts[0].pos[1]) - (-0.02)).abs() < 1e-4);
    }

    #[test]
    fn stage1b3_m12_format_rbrhud_number_matches_rbrhud_dll() {
        assert_eq!(format_rbrhud_number(0.85, RbrHudNumberFormat::Percentage), "85%");
        assert_eq!(format_rbrhud_number(65.345, RbrHudNumberFormat::TimeMinSec), "01:05");
        assert_eq!(format_rbrhud_number(65.345, RbrHudNumberFormat::TimeMinSecM), "01:05.3");
        assert_eq!(format_rbrhud_number(65.345, RbrHudNumberFormat::TimeMinSecMs), "01:05:34");
        assert_eq!(format_rbrhud_number(65.345, RbrHudNumberFormat::TimeMinSecMsc), "01:05:345");
        assert_eq!(format_rbrhud_number(99.9, RbrHudNumberFormat::Whole), "100");
        assert_eq!(format_rbrhud_number(9.6, RbrHudNumberFormat::Padded2), "10");
        assert_eq!(format_rbrhud_number(5.0, RbrHudNumberFormat::PaddedSpace2), "  5");
    }

    #[test]
    fn stage1b3_m13_rotating_needle_overdamped_no_overshoot_and_90hz_accum() {
        let atlas = dummy_atlas();
        let make_needle = |rotation_speed: f32, spring_constant: f32, damping_ratio: f32| RbrHudDrawable {
            common: RbrHudDrawableCommon {
                name: "rpm_needle".to_string(),
                mode: 0,
                xpos: 100.0,
                ypos: 100.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0; 4],
                effects: vec![],
                effect_eval_or: false,
            },
            kind: RbrHudDrawableKind::Rotating {
                data: "RPM".to_string(),
                texture: "needle".to_string(),
                pivot: Some([10.0, 40.0]),
                points: vec![(0.0, 0.0), (8000.0, 180.0)],
                digital: false,
                rotation_speed,
                spring_constant,
                damping_ratio,
            },
        };
        let run_rate = |needle: &RbrHudDrawable, hz: usize| -> (f32, f32) {
            let mut telem = RbrHudTelemetrySnapshot { rpm: 0.0, ..Default::default() };
            let mut st = RbrHudEvalState::new(1);
            let mut verts = Vec::new();
            emit_drawables_triangles(std::slice::from_ref(needle), &BTreeMap::new(), &atlas, &telem, &mut st, 1.0 / hz as f32, base_params(), &mut verts);
            telem.rpm = 8000.0;
            let mut peak = 0.0f32;
            for _ in 0..hz {
                verts.clear();
                emit_drawables_triangles(std::slice::from_ref(needle), &BTreeMap::new(), &atlas, &telem, &mut st, 1.0 / hz as f32, base_params(), &mut verts);
                peak = peak.max(st.needle_state[0].0);
            }
            (st.needle_state[0].0, peak)
        };
        // 1. Exact 90 Hz persistent accumulator gives identical peak & settled angle at 60 Hz vs 120 Hz.
        let def_needle = make_needle(10.0, 30.0, 2.0);
        let (final_60, peak_60) = run_rate(&def_needle, 60);
        let (final_120, peak_120) = run_rate(&def_needle, 120);
        assert!(
            (peak_60 - peak_120).abs() < 1e-3 && (final_60 - final_120).abs() < 1e-2,
            "M13: persistent 1/90s accumulator must match across 60Hz vs 120Hz (60=({final_60},{peak_60}), 120=({final_120},{peak_120}))"
        );
        // 2. Effective damping ratio `zeta_eff = zeta / sqrt(rotationSpeed)`:
        //    at `rotationSpeed = 1.0, zeta = 2.0` (`zeta_eff = 2.0` overdamped) zero overshoot,
        //    whereas `damping_ratio = 0.5` at `rotationSpeed = 10.0` rings dramatically higher than `zeta = 2.0`.
        let (_, peak_overdamped) = run_rate(&make_needle(1.0, 30.0, 2.0), 120);
        let (_, peak_underdamped) = run_rate(&make_needle(10.0, 30.0, 0.5), 120);
        assert!(
            peak_overdamped <= 180.001,
            "M13: overdamped (rot=1, k=30, zeta=2) must not overshoot 180 deg, got {peak_overdamped}"
        );
        assert!(
            peak_underdamped > peak_120 + 25.0,
            "M13: dampingRatio must actively control needle overshoot (zeta=0.5 peak={peak_underdamped}, zeta=2.0 peak={peak_120})"
        );
    }

    #[test]
    fn stage1b3_l12_upshift_predicate_guards_zero_upshift_rpm() {
        let snap = RbrHudTelemetrySnapshot {
            rpm: 4000.0,
            gear_upshift_rpm: 0.0,
            ..Default::default()
        };
        assert!(
            !snap.eval_predicate("UpShift", &RbrHudPredicate::Limit(0.0)),
            "L12: UpShift Limit(0.0) must be false when gear_upshift_rpm == 0 (RBRHUD!0x1039d640)"
        );
        assert!(
            !snap.eval_predicate("UpShift", &RbrHudPredicate::Range { min: -20_000.0, max: 0.0 }),
            "L12: UpShift Range must be false when gear_upshift_rpm == 0"
        );
        // Active gear with upshift_rpm > 0 still evaluates signed `rpm - upshift_rpm`:
        let active = RbrHudTelemetrySnapshot {
            rpm: 6200.0,
            gear_upshift_rpm: 6500.0,
            ..Default::default()
        };
        assert!(active.eval_predicate("UpShift", &RbrHudPredicate::Limit(0.0)));
        assert!(!active.eval_predicate("UpShift", &RbrHudPredicate::Threshold(0.0)));
    }

    #[test]
    fn a5_o6_1_and_a5_o6_3_speedmph_exact_constant_and_strict_threshold_limit_predicates() {
        // `A5-O6-1`: `SpeedMPH` clamps negative `speed_kph` to `0.0` and uses exact `0x3f1f_122b`.
        let rev = RbrHudTelemetrySnapshot {
            speed_kph: -25.0,
            ..Default::default()
        };
        assert_eq!(rev.eval_numeric("SpeedMPH"), Some(0.0));
        let fwd = RbrHudTelemetrySnapshot {
            speed_kph: 100.0,
            ..Default::default()
        };
        assert_eq!(
            fwd.eval_numeric("SpeedMPH").unwrap().to_bits(),
            (100.0f32 * f32::from_bits(0x3f1f_122b)).to_bits()
        );

        // `A5-O6-3`: `Threshold` is strict `>` and `Limit` is strict `<` for floats, while
        // `CTelemetryBool` warnings return their bool directly on `Threshold`/`Limit`.
        let healthy = RbrHudTelemetrySnapshot {
            handbrake: 0.0,
            delta_time_s: 0.0,
            oil_pressure_bar: 4.0,
            oil_temp_c: 90.0,
            battery_level_01: 1.0,
            coolant_temp_c: 85.0,
            countdown_ended: false,
            ..Default::default()
        };
        assert!(
            !healthy.eval_predicate("InputHandbrakeProcessed", &RbrHudPredicate::Threshold(0.0)),
            "fabia_rs_rally2 handbrake lamp must be OFF when handbrake == 0.0"
        );
        assert!(
            !healthy.eval_predicate("DeltaTime", &RbrHudPredicate::Limit(0.0)),
            "yaris_rally2 green delta lamp must be OFF when DeltaTime == 0.0"
        );
        assert!(
            !healthy.eval_predicate("OilPressureWarning", &RbrHudPredicate::Threshold(0.0)),
            "Opel_Ascona_400 healthy oil pressure warning must be OFF"
        );
        assert!(
            !healthy.eval_predicate("OilTemperatureWarning", &RbrHudPredicate::Threshold(0.0)),
            "Trabant_P800RS healthy oil temp warning must be OFF"
        );
        assert!(
            !healthy.eval_predicate("BatteryLevelWarning", &RbrHudPredicate::Threshold(0.0)),
            "Trabant_P800RS healthy battery warning must be OFF"
        );
        assert!(healthy.eval_predicate("CountdownEnded", &RbrHudPredicate::EqualNum(0.0)));

        let active_warn = RbrHudTelemetrySnapshot {
            handbrake: 0.1,
            delta_time_s: -0.05,
            oil_pressure_bar: 0.3,
            oil_temp_c: 150.0,
            battery_level_01: 0.5,
            ..Default::default()
        };
        assert!(active_warn.eval_predicate("InputHandbrakeProcessed", &RbrHudPredicate::Threshold(0.0)));
        assert!(active_warn.eval_predicate("DeltaTime", &RbrHudPredicate::Limit(0.0)));
        assert!(active_warn.eval_predicate("OilPressureWarning", &RbrHudPredicate::Threshold(0.0)));
        assert!(active_warn.eval_predicate("OilTemperatureWarning", &RbrHudPredicate::Threshold(0.0)));
        assert!(active_warn.eval_predicate("BatteryLevelWarning", &RbrHudPredicate::Threshold(0.0)));

        // `R1-A5-1` + `A5-O7-2`: `WheelLock` is continuous `f32` (`RBRHUD.dll!0x10393380..0x10393502`),
        // `Limit(0.5)` and `Threshold(1.0)` must obey strict float bounds across intermediate values.
        let locked = RbrHudTelemetrySnapshot {
            wheel_lock: 1.0,
            handbrake_on: true,
            ..Default::default()
        };
        let unlocked = RbrHudTelemetrySnapshot {
            wheel_lock: 0.0,
            handbrake_on: false,
            ..Default::default()
        };
        assert!(unlocked.eval_predicate("WheelLock", &RbrHudPredicate::Limit(0.5)));
        assert!(!locked.eval_predicate("WheelLock", &RbrHudPredicate::Limit(0.5)));
        assert!(!locked.eval_predicate("WheelLock", &RbrHudPredicate::Threshold(1.0)));
        assert!(locked.eval_predicate("WheelLock", &RbrHudPredicate::Threshold(0.1)));
        assert!(!unlocked.eval_predicate("WheelLock", &RbrHudPredicate::Threshold(0.1)));

        // `R1-A5-2`: `CTelemetryBool::Range` (`RBRHUD.dll!0x10378370`) unconditionally returns `false`.
        assert!(!locked.eval_predicate("HandbrakeOn", &RbrHudPredicate::Range { min: 0.0, max: 1.0 }));
        assert!(!unlocked.eval_predicate("HandbrakeOn", &RbrHudPredicate::Range { min: 0.0, max: 1.0 }));
    }

    #[test]
    fn outer_round7_a5_rbrhud_telemetry_predicates_pulse_and_formatting_parity() {
        // 1. `A5-O7-1`: `SpeedKPH` clamps negative to `0.0` (not `.abs()`); `GroundSpeedKPH` has zero fallback.
        let rev_snap = RbrHudTelemetrySnapshot {
            speed_kph: -35.0,
            ground_speed_kph: 0.0,
            ..Default::default()
        };
        assert_eq!(rev_snap.eval_numeric("SpeedKPH"), Some(0.0));
        assert_eq!(rev_snap.eval_numeric("GroundSpeedKPH"), Some(0.0));
        let spin_snap = RbrHudTelemetrySnapshot {
            speed_kph: 80.0,
            ground_speed_kph: 0.0,
            ..Default::default()
        };
        assert_eq!(spin_snap.eval_numeric("GroundSpeedKPH"), Some(0.0));

        // 2. `A5-O7-2`: Continuous `wheel_lock` distinguishes fractional thresholds (`0.1`, `0.3`, `0.5`).
        let partial_lock = RbrHudTelemetrySnapshot {
            wheel_lock: 0.35,
            ..Default::default()
        };
        assert!(partial_lock.eval_predicate("WheelLock", &RbrHudPredicate::Threshold(0.3)));
        assert!(!partial_lock.eval_predicate("WheelLock", &RbrHudPredicate::Threshold(0.4)));
        assert!(!partial_lock.eval_predicate("WheelLock", &RbrHudPredicate::Truthy)); // `A5-O7-3`

        // 3. `A5-O7-3`: `Truthy` on float/int channels returns `false`; `UpShift`/`DownShift` `Range` -> `false`.
        let active_f = RbrHudTelemetrySnapshot {
            speed_kph: 100.0,
            ground_speed_kph: 98.0,
            rpm: 5000.0,
            rpm_limit: 7000.0,
            gear_rbrhud: 4,
            gear_upshift_rpm: 6500.0,
            gear_downshift_rpm: 3000.0,
            countdown_timer_s: 3.0,
            ..Default::default()
        };
        for ch in ["SpeedKPH", "GroundSpeedKPH", "RPM", "Gear", "CountdownTimer", "WheelLock"] {
            assert!(
                !active_f.eval_bool(ch) && !active_f.eval_predicate(ch, &RbrHudPredicate::Truthy),
                "A5-O7-3: plain float/int channel `{ch}` Truthy must return false"
            );
        }
        assert!(!active_f.eval_predicate("UpShift", &RbrHudPredicate::Range { min: -10_000.0, max: 10_000.0 }));
        assert!(!active_f.eval_predicate("DownShift", &RbrHudPredicate::Range { min: -10_000.0, max: 10_000.0 }));

        // 4. `A5-O7-6`: `RPMLimit` inclusive `Truthy`/`Limit`/`Threshold`; `UpShift`/`DownShift` `EqualNum`.
        let at_lim = RbrHudTelemetrySnapshot {
            rpm: 6800.0,
            rpm_limit: 7000.0,
            gear_upshift_rpm: 6800.0,
            gear_downshift_rpm: 6800.0,
            ..Default::default()
        };
        assert!(!at_lim.eval_predicate("RPMLimit", &RbrHudPredicate::Truthy));
        assert!(at_lim.eval_predicate("RPMLimit", &RbrHudPredicate::Threshold(-200.0))); // inclusive `6800 >= 7000-200`!
        assert!(at_lim.eval_predicate("RPMLimit", &RbrHudPredicate::Limit(-200.0))); // inclusive `6800 <= 7000-200`!
        assert!(at_lim.eval_predicate("UpShift", &RbrHudPredicate::EqualNum(0.0))); // `diff == 0.0 -> [ecx+0x68]=0`
        assert!(at_lim.eval_predicate("DownShift", &RbrHudPredicate::EqualNum(0.0)));
        assert!(active_f.eval_predicate("UpShift", &RbrHudPredicate::EqualNum(1.0))); // `diff != 0.0 -> [ecx+0x68]=1`
        assert!(active_f.eval_predicate("DownShift", &RbrHudPredicate::EqualNum(1.0)));

        // 5. `A5-O7-7`: `DEBUG_TRUE` & `DEBUG_FALSE` `CTelemetryBool` parity.
        assert!(active_f.eval_predicate("DEBUG_TRUE", &RbrHudPredicate::Truthy));
        assert!(active_f.eval_predicate("DEBUG_TRUE", &RbrHudPredicate::EqualNum(1.0)));
        assert!(!active_f.eval_predicate("DEBUG_TRUE", &RbrHudPredicate::Range { min: 0.0, max: 1.0 }));
        assert_eq!(active_f.eval_numeric("DEBUG_TRUE"), Some(0.0));
        assert!(!active_f.eval_predicate("DEBUG_FALSE", &RbrHudPredicate::Truthy));
        assert!(active_f.eval_predicate("DEBUG_FALSE", &RbrHudPredicate::EqualNum(0.0)));
        assert_eq!(active_f.eval_numeric("DEBUG_FALSE"), Some(0.0));

        // 6. `A5-O7-8`: `Pulse` linear triangle wave (`2 * pulsespeed` full period, resets on `!cond`).
        let atlas = dummy_atlas();
        let drawables = vec![RbrHudDrawable {
            common: rbr_formats::rbrhud::RbrHudDrawableCommon {
                name: "pulse_lamp".to_string(),
                xpos: 10.0,
                ypos: 10.0,
                scale: 1.0,
                rotation_deg: 0.0,
                colour: [1.0, 1.0, 1.0, 1.0],
                effects: vec!["pulse_eff".to_string()],
                effect_eval_or: false,
                mode: 0,
            },
            kind: RbrHudDrawableKind::Static {
                texture: "needle".to_string(),
            },
        }];
        let mut effects = BTreeMap::new();
        effects.insert(
            "pulse_eff".to_string(),
            RbrHudEffect {
                name: "pulse_eff".to_string(),
                data: "HandbrakeOn".to_string(),
                predicate: RbrHudPredicate::Truthy,
                flags: RbrHudEffectFlags(RbrHudEffectFlags::PULSE),
                new_colour: [1.0; 4],
                blink_speed_ms: 500.0,
                pulse_speed_ms: 400.0, // half-period = 0.4 s, full period = 0.8 s!
            },
        );
        let params = base_params();
        let mut st = RbrHudEvalState::new(1);
        let mut verts = Vec::new();
        let on = RbrHudTelemetrySnapshot { handbrake_on: true, ..Default::default() };
        let off = RbrHudTelemetrySnapshot { handbrake_on: false, ..Default::default() };
        // Step 0.2 s while OFF: elapsed_s advances, pulse must NOT advance.
        emit_drawables_triangles(&drawables, &effects, &atlas, &off, &mut st, 0.2, params, &mut verts);
        assert!((verts[0].color[3] - 1.0).abs() < 1e-4);
        // Step 0.2 s while ON: halfway down the 0.4 s downward leg -> linear alpha = 0.5!
        verts.clear();
        emit_drawables_triangles(&drawables, &effects, &atlas, &on, &mut st, 0.2, params, &mut verts);
        assert!(
            (verts[0].color[3] - 0.5).abs() < 1e-3,
            "A5-O7-8: after 0.2 s of 400 ms half-period pulse, linear alpha must be 0.5 (got {:.4})",
            verts[0].color[3]
        );
        // Step 0.25 s while ON (accum = 0.45 > 0.40 -> flip dir to rising, accum resets to 0.0 -> alpha = 0.0, skipped!)
        verts.clear();
        emit_drawables_triangles(&drawables, &effects, &atlas, &on, &mut st, 0.25, params, &mut verts);
        assert!(verts.is_empty(), "A5-O7-8: at triangle bottom flip, alpha=0.0 must emit no quad");
        // Step 0.2 s while ON on rising leg -> alpha = 0.5!
        verts.clear();
        emit_drawables_triangles(&drawables, &effects, &atlas, &on, &mut st, 0.2, params, &mut verts);
        assert!(
            (verts[0].color[3] - 0.5).abs() < 1e-3,
            "A5-O7-8: rising leg at 0.2 s must reach alpha=0.5 (got {:.4})",
            verts[0].color[3]
        );
        // Turning OFF resets pulse back to downward 1.0 -> 0.75 on next 0.1 s ON!
        verts.clear();
        emit_drawables_triangles(&drawables, &effects, &atlas, &off, &mut st, 0.1, params, &mut verts);
        verts.clear();
        emit_drawables_triangles(&drawables, &effects, &atlas, &on, &mut st, 0.1, params, &mut verts);
        assert!(
            (verts[0].color[3] - 0.75).abs() < 1e-3,
            "A5-O7-8: !cond reset must restart downward leg so +0.1 s gives 0.75 (got {:.4})",
            verts[0].color[3]
        );

        // 7. `A5-O7-9` & `R1-A5-1`: `Whole`/`Padded*` round-half-to-even (`2.5 -> 2`, `3.5 -> 4`),
        //    `RoundedWhole` calls `roundf` half-away-from-zero (`0.5 -> 1`, `2.5 -> 3`, `-2.5 -> -3`),
        //    and `(-0.5, -0.0)` preserves negative `-0` sign matching MSVC `snprintf`!
        assert_eq!(format_rbrhud_number(-5.0, RbrHudNumberFormat::Padded3), "-05");
        assert_eq!(format_rbrhud_number(-5.0, RbrHudNumberFormat::Padded2), "-5");
        assert_eq!(format_rbrhud_number(-5.0, RbrHudNumberFormat::Padded4), "-005");
        assert_eq!(format_rbrhud_number(2.5, RbrHudNumberFormat::Whole), "2");
        assert_eq!(format_rbrhud_number(3.5, RbrHudNumberFormat::Whole), "4");
        assert_eq!(format_rbrhud_number(0.5, RbrHudNumberFormat::RoundedWhole), "1");
        assert_eq!(format_rbrhud_number(2.5, RbrHudNumberFormat::RoundedWhole), "3");
        assert_eq!(format_rbrhud_number(-2.5, RbrHudNumberFormat::RoundedWhole), "-3");
        assert_eq!(format_rbrhud_number(-0.4, RbrHudNumberFormat::Whole), "-0");
        assert_eq!(format_rbrhud_number(-0.4, RbrHudNumberFormat::Padded2), "-0");
        assert_eq!(format_rbrhud_number(-0.4, RbrHudNumberFormat::Padded3), "-00");
        assert_eq!(format_rbrhud_number(-0.4, RbrHudNumberFormat::PaddedSpace2), " -0");
        assert_eq!(format_rbrhud_number(2.5, RbrHudNumberFormat::Padded3), "002");
        assert_eq!(format_rbrhud_number(3.5, RbrHudNumberFormat::Padded3), "004");
        // `R2-A5-1` (`RBRHUD.dll!0x1038f921..0x1038f929`): `Percentage` multiplies by `100.0_f32`
        // before widening to `f64` (`0.015_f32 -> "2%"`, `0.025_f32 -> "2%"`, `-0.004_f32 -> "-0%"`).
        assert_eq!(format_rbrhud_number(0.015_f32, RbrHudNumberFormat::Percentage), "2%");
        assert_eq!(format_rbrhud_number(0.025_f32, RbrHudNumberFormat::Percentage), "2%");
        assert_eq!(format_rbrhud_number(-0.015_f32, RbrHudNumberFormat::Percentage), "-2%");
        assert_eq!(format_rbrhud_number(0.045_f32, RbrHudNumberFormat::Percentage), "4%");
        assert_eq!(format_rbrhud_number(0.055_f32, RbrHudNumberFormat::Percentage), "6%");
        assert_eq!(format_rbrhud_number(-0.004_f32, RbrHudNumberFormat::Percentage), "-0%");

        // 8. `R1-A5-2`: Hidden-mode (`mode != active_mode`) drawables still update/reset `Pulse`
        //    state every frame so switching back to that mode never resumes a stale frozen phase.
        let mut drawables_m = drawables.clone();
        drawables_m[0].common.mode = 3;
        let mut st_m = RbrHudEvalState::new(1);
        let mut p_m3 = base_params();
        p_m3.active_mode = 3;
        let mut p_m1 = base_params();
        p_m1.active_mode = 1;
        verts.clear();
        emit_drawables_triangles(&drawables_m, &effects, &atlas, &on, &mut st_m, 0.2, p_m3, &mut verts);
        assert!((verts[0].color[3] - 0.5).abs() < 1e-3);
        // Switch away to Mode 1 while `cond == false` -> must reset hidden Mode 3 pulse!
        verts.clear();
        emit_drawables_triangles(&drawables_m, &effects, &atlas, &off, &mut st_m, 0.1, p_m1, &mut verts);
        assert!(verts.is_empty());
        // Return to Mode 3 while `cond == true` for +0.1 s -> fresh downward leg -> alpha = 0.75!
        verts.clear();
        emit_drawables_triangles(&drawables_m, &effects, &atlas, &on, &mut st_m, 0.1, p_m3, &mut verts);
        assert!(
            (verts[0].color[3] - 0.75).abs() < 1e-3,
            "R1-A5-2: hidden-mode pulse must reset while active_mode != mode so returning yields 0.75 (got {:.4})",
            verts[0].color[3]
        );
    }
}
