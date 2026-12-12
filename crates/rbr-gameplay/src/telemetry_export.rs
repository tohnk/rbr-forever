//! Offline NGP 7.5 190-column TSV (`Telemetry.sample.ini` `[NGP_ALL]`) and MoTeC i2 Pro
//! binary `.ld` + XML `.ldx` beacon exporter.
//!
//! Pure Rust with zero `unsafe` and zero external dependencies:
//! - Buffers samples in RAM during active driving (`StagePhase::Running` only, zero per-tick
//!   syscalls) under a hard [`MAX_RECORDED_TELEMETRY_SAMPLES`] ceiling (`90_000` samples = 30 min
//!   at 50 Hz / 15 min at 100 Hz).
//! - Flushes atomically once on finish/retire/restart/exit/toggle-off via sibling temp-file +
//!   `sync_all` + `fs::rename` (`rbr_formats::ini::write_atomic_bytes`), emitting zero files when
//!   no samples were recorded.
//! - Matches retail `NgpTelemetryDaemon.exe` (`0x140013990..0x140013b20`), `NGP.dll`
//!   (`0x100cd1f0..0x100cd380`), `Plugins/NGP/scripts/rbr.gp`, `RBR Motec v103`, and
//!   `ngp2MoTeC.exe` (`0x14001ed30..0x140020100`, `0x140231c70`):
//!   - Exact `1762`-byte (`0x06e2`) MoTeC `ldhead`, `1154`-byte `ldevent`, `1100`-byte `ldvenue`,
//!     `260`-byte `ldvehicle`, and doubly-linked `124`-byte (`0x7c`) `ldchan` channel descriptors.
//!   - Raw `u32`/`i32` micro-Kelvin (`* 1_000_000`) brake temperatures and raw `u32`/`i32` brake
//!     wear (`0..1_500_000_000`) matching `rbr.gp` and `RBR Motec v103`.
//!   - `totalSteps` delta `= (720 / rate_hz).max(1)` so external `ngp2MoTeC.exe` recovers the
//!     exact sample rate from exported `.tsv` files.

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use glam::{Quat, Vec3};
use rbr_formats::ini::write_atomic_bytes;
use rbr_physics::{CarInputs, VehicleState};

use crate::stage_loop::{StagePhase, StageSession, format_stage_time};
use crate::telemetry::TelemetryConfig;

/// Hard in-RAM cap (`90_000` samples = 30 min @ 50 Hz / 15 min @ 100 Hz, ~68 MB worst-case).
pub const MAX_RECORDED_TELEMETRY_SAMPLES: usize = 90_000;

/// Exact MoTeC i2 Pro `ldhead` header size verified at `ngp2MoTeC.exe!0x14001f5dd` (`0x06e2`).
pub const MOTEC_LDHEAD_SIZE: usize = 1762;
/// Exact MoTeC `ldevent` block size (`ngp2MoTeC.exe!0x14001f690`, `0x0482`).
pub const MOTEC_LDEVENT_SIZE: usize = 1154;
/// Exact MoTeC `ldvenue` block size (`0x044c`).
pub const MOTEC_LDVENUE_SIZE: usize = 1100;
/// Exact MoTeC `ldvehicle` block size (`0x0104`).
pub const MOTEC_LDVEHICLE_SIZE: usize = 260;
/// Exact MoTeC `ldchan` channel header size (`ngp2MoTeC.exe!0x14001eaa0`, `0x007c`).
pub const MOTEC_LDCHAN_SIZE: usize = 124;
/// File offset of `ldevent` immediately following `ldhead`.
pub const MOTEC_EVENT_PTR: u32 = MOTEC_LDHEAD_SIZE as u32; // 0x06e2
/// File offset of `ldvenue` immediately following `ldevent`.
pub const MOTEC_VENUE_PTR: u16 = (MOTEC_LDHEAD_SIZE + MOTEC_LDEVENT_SIZE) as u16; // 0x0b64
/// File offset of `ldvehicle` immediately following `ldvenue`.
pub const MOTEC_VEHICLE_PTR: u16 =
    (MOTEC_LDHEAD_SIZE + MOTEC_LDEVENT_SIZE + MOTEC_LDVENUE_SIZE) as u16; // 0x0fb0
/// File offset of the first `ldchan` entry following `ldvehicle`.
pub const MOTEC_META_PTR: u32 =
    (MOTEC_LDHEAD_SIZE + MOTEC_LDEVENT_SIZE + MOTEC_LDVENUE_SIZE + MOTEC_LDVEHICLE_SIZE) as u32; // 0x10b4

/// Total expanded scalar columns in `[NGP_ALL]` (`Telemetry.sample.ini:372-540`).
pub const NGP_ALL_TSV_COLUMN_COUNT: usize = 190;
/// Total MoTeC `.ld` numeric channels (`185` `ngp2MoTeC.exe!0x140231c70` channels + `handbrake`).
pub const MOTEC_CHANNEL_COUNT: usize = 186;

const CORNER_PREFIXES: [&str; 4] = ["LF", "RF", "LB", "RB"];

#[inline]
fn san(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

#[inline]
fn san_vec3(v: Vec3) -> [f32; 3] {
    [san(v.x), san(v.y), san(v.z)]
}

#[inline]
fn ngp_signed_vector_angle(a: Vec3, b: Vec3, axis: Vec3) -> f32 {
    let cross = a.cross(b);
    let mut ang = cross.length().atan2(a.dot(b));
    if axis.dot(cross) < 0.0 {
        ang = -ang;
    }
    ang
}

/// Metadata identifying the rally stage, vehicle, driver, and session for exported headers.
#[derive(Debug, Clone)]
pub struct TelemetryRunMetadata {
    pub stage_name: String,
    pub stage_index: i32,
    pub car_name: String,
    pub car_index: i32,
    pub driver_name: String,
    pub session_label: String,
    pub vehicle_weight_kg: u32,
    pub vehicle_comment: String,
    /// Optional deterministic UTC start timestamp `(unix_secs, subsec_micros)` for tests.
    pub start_utc_override: Option<(u64, u32)>,
}

impl Default for TelemetryRunMetadata {
    fn default() -> Self {
        Self {
            stage_name: "Stage".to_string(),
            stage_index: 0,
            car_name: "Car".to_string(),
            car_index: 0,
            driver_name: "DRIVER".to_string(),
            session_label: "Single Stage".to_string(),
            vehicle_weight_kg: 1230,
            vehicle_comment: "AWD".to_string(),
            start_utc_override: None,
        }
    }
}

/// One timeline marker written into MoTeC `.ldx` `<MarkerGroup Name="Beacons">`.
#[derive(Debug, Clone, PartialEq)]
pub struct TelemetryBeacon {
    pub name: String,
    /// Monotonic sample-clock time in seconds relative to recording start (aligns with `.ld`).
    pub sample_time_s: f32,
    /// Stage race time in seconds at the moment the beacon was recorded.
    pub race_time_s: f32,
    /// `true` for stage progress markers (Split 1 / Split 2) purged on Quick Rewind past them.
    pub is_split: bool,
}

/// Result summary returned when [`TelemetryRecorder::flush`] finishes writing files to disk.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TelemetryFlushReport {
    pub sample_count: usize,
    pub tsv_path: Option<PathBuf>,
    pub ld_path: Option<PathBuf>,
    pub ldx_path: Option<PathBuf>,
    pub cap_reached: bool,
}

impl TelemetryFlushReport {
    #[must_use]
    pub fn wrote_any_file(&self) -> bool {
        self.tsv_path.is_some() || self.ld_path.is_some() || self.ldx_path.is_some()
    }
}

/// Compact per-wheel telemetry sample stored in RAM during recording.
#[derive(Debug, Clone, Copy, Default)]
struct RecordedWheel {
    brake_disk_layer_temp_uk: u32,
    brake_disk_temp_uk: u32,
    brake_wear_raw: u32,
    deflection: f32,
    deflection_vel: f32,
    inner_bump_deflection_vel: f32,
    outer_bump_deflection_vel: f32,
    temperature_k: f32,
    pressure_pa: f32,
    segment_temps_k: [f32; 8],
    tread_temp_k: f32,
    tyre_temp_k: f32,
    current_segment: u32,
    rollbar_force: f32,
    spring_force: f32,
    damping_force: f32,
    strut_force: f32,
    helper_spring_active: u32,
    wear: [f32; 8],
}

/// One recorded telemetry frame containing every `[NGP_ALL]` channel (`190` TSV cols, `186` `.ld`).
#[derive(Debug, Clone, Copy, Default)]
struct RecordedTelemetryFrame {
    total_steps: u32,
    progress: f32,
    race_time_s: f32,
    speed_kmh: f32,
    engine_rpm: f32,
    gear: i32,
    driveline_location: f32,
    travel_distance: f32,
    distance_to_end: f32,
    stage_index: i32,
    car_index: i32,
    steering: f32,
    throttle: f32,
    brake: f32,
    handbrake: f32,
    clutch: f32,
    footbrake_pressure: f32,
    handbrake_pressure: f32,
    radiator_coolant_temp_k: f32,
    engine_coolant_temp_k: f32,
    engine_temp_k: f32,
    position: [f32; 3],
    rel_lin_vel: [f32; 3],
    rel_ang_vel: [f32; 3],
    rel_lin_acc: [f32; 3],
    rel_ang_acc: [f32; 3],
    car_lin_vel: [f32; 3],
    car_ang_vel: [f32; 3],
    car_lin_acc: [f32; 3],
    car_ang_acc: [f32; 3],
    roll_rad: f32,
    pitch_rad: f32,
    yaw_rad: f32,
    avg_lin_acc: [f32; 3],
    avg_ang_acc: [f32; 3],
    wheels: [RecordedWheel; 4],
}

/// Buffered, pause-safe, rewind-aware telemetry recorder writing 190-column NGP TSV and MoTeC
/// i2 Pro `.ld`/`.ldx` files atomically on run completion or abort.
pub struct TelemetryRecorder {
    record_tsv: bool,
    record_motec_ld: bool,
    rate_hz: u16,
    output_dir: PathBuf,
    meta: TelemetryRunMetadata,
    start_utc_secs: u64,
    start_utc_micros: u32,
    accum_s: f32,
    dt_since_last_sample: f32,
    has_sampled_once: bool,
    travel_distance_m: f32,
    prev_cog_pos: Option<Vec3>,
    prev_world_vel: Option<Vec3>,
    prev_world_ang_vel: Option<Vec3>,
    avg_lin_acc: Vec3,
    avg_ang_acc: Vec3,
    samples: Vec<RecordedTelemetryFrame>,
    beacons: Vec<TelemetryBeacon>,
    cap_reached: bool,
    flushed: bool,
    max_samples: usize,
}

impl TelemetryRecorder {
    /// Arms a new recorder from [`TelemetryConfig`] if either TSV or MoTeC `.ld` is enabled.
    #[must_use]
    pub fn from_config(
        cfg: &TelemetryConfig,
        saves_dir: &Path,
        meta: TelemetryRunMetadata,
    ) -> Option<Self> {
        let clean = cfg.sanitized();
        if !clean.any_disk_recording() {
            return None;
        }
        let output_dir = clean.resolved_output_dir(saves_dir);
        Some(Self::new(
            clean.record_tsv,
            clean.record_motec_ld,
            clean.record_rate_hz,
            output_dir,
            meta,
        ))
    }

    /// Creates a new armed recorder with explicit format flags, rate, output directory, and metadata.
    #[must_use]
    pub fn new(
        record_tsv: bool,
        record_motec_ld: bool,
        rate_hz: u16,
        output_dir: PathBuf,
        meta: TelemetryRunMetadata,
    ) -> Self {
        let (start_utc_secs, start_utc_micros) = meta.start_utc_override.unwrap_or_else(now_utc);
        Self {
            record_tsv,
            record_motec_ld,
            rate_hz: rate_hz.clamp(10, 100),
            output_dir,
            meta,
            start_utc_secs,
            start_utc_micros,
            accum_s: 0.0,
            dt_since_last_sample: 0.0,
            has_sampled_once: false,
            travel_distance_m: 0.0,
            prev_cog_pos: None,
            prev_world_vel: None,
            prev_world_ang_vel: None,
            avg_lin_acc: Vec3::ZERO,
            avg_ang_acc: Vec3::ZERO,
            samples: Vec::with_capacity(4096),
            beacons: Vec::new(),
            cap_reached: false,
            flushed: false,
            max_samples: MAX_RECORDED_TELEMETRY_SAMPLES,
        }
    }

    /// Overrides the sample cap (for deterministic memory-cap testing without allocating 90k frames).
    #[cfg(test)]
    pub fn set_max_samples_for_test(&mut self, max: usize) {
        self.max_samples = max.max(1);
    }

    #[must_use]
    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    #[must_use]
    pub const fn rate_hz(&self) -> u16 {
        self.rate_hz
    }

    #[must_use]
    pub const fn record_tsv(&self) -> bool {
        self.record_tsv
    }

    #[must_use]
    pub const fn record_motec_ld(&self) -> bool {
        self.record_motec_ld
    }

    #[must_use]
    pub fn output_dir(&self) -> &Path {
        &self.output_dir
    }

    #[must_use]
    pub const fn cap_reached(&self) -> bool {
        self.cap_reached
    }

    #[must_use]
    pub const fn is_flushed(&self) -> bool {
        self.flushed
    }

    #[must_use]
    pub fn beacons(&self) -> &[TelemetryBeacon] {
        &self.beacons
    }

    /// Current monotonic sample-clock elapsed time in seconds.
    #[must_use]
    pub fn monotonic_elapsed_s(&self) -> f32 {
        self.samples.len() as f32 / f32::from(self.rate_hz.max(1))
    }

    /// Resets the recorder for a fresh stage attempt (e.g. after flushing on Full Restart).
    pub fn reset_for_new_run(&mut self) {
        let (secs, micros) = self.meta.start_utc_override.unwrap_or_else(now_utc);
        self.start_utc_secs = secs;
        self.start_utc_micros = micros;
        self.accum_s = 0.0;
        self.dt_since_last_sample = 0.0;
        self.has_sampled_once = false;
        self.travel_distance_m = 0.0;
        self.prev_cog_pos = None;
        self.prev_world_vel = None;
        self.prev_world_ang_vel = None;
        self.avg_lin_acc = Vec3::ZERO;
        self.avg_ang_acc = Vec3::ZERO;
        self.samples.clear();
        self.beacons.clear();
        self.cap_reached = false;
        self.flushed = false;
    }

    /// Clears velocity & position baselines (Call-for-Help / spectator recovery) so no
    /// acceleration or `travelDistance` teleport spike is recorded on the next tick.
    pub fn reset_motion_baseline(&mut self) {
        self.prev_cog_pos = None;
        self.prev_world_vel = None;
        self.prev_world_ang_vel = None;
        self.avg_lin_acc = Vec3::ZERO;
        self.avg_ang_acc = Vec3::ZERO;
        self.dt_since_last_sample = 0.0;
    }

    /// Appends a named timeline beacon (e.g. `"Split 1"`, `"Split 2"`, `"Finish"`, `"CFH"`,
    /// `"Rewind"`, `"Retired"`) aligned to the current monotonic `.ld` sample clock.
    pub fn record_beacon(&mut self, name: impl Into<String>, race_time_s: f32, is_split: bool) {
        if self.flushed {
            return;
        }
        self.beacons.push(TelemetryBeacon {
            name: name.into(),
            sample_time_s: self.monotonic_elapsed_s(),
            race_time_s: san(race_time_s).max(0.0),
            is_split,
        });
    }

    /// Truncates samples strictly after `target_race_time_s` (Quick Rewind `[Z]` / Checkpoint
    /// Recall), purges post-rewind split beacons, restores `travel_distance_m`, resets motion
    /// baselines to avoid accel spikes, and logs a `"Rewind"` beacon at the rewound clock.
    pub fn truncate_after(&mut self, target_race_time_s: f32) {
        if self.flushed {
            return;
        }
        let limit = san(target_race_time_s) + 1e-4;
        while self
            .samples
            .last()
            .is_some_and(|s| s.race_time_s > limit)
        {
            self.samples.pop();
        }
        // Prune ALL post-rewind beacons (both splits and CFH/Recovery markers) so no beacon
        // remains stranded past the truncated `.ld` timeline before logging `"Rewind"`.
        self.beacons.retain(|b| b.race_time_s <= limit);
        self.travel_distance_m = self
            .samples
            .last()
            .map_or(0.0, |s| s.travel_distance.max(0.0));
        self.cap_reached = self.samples.len() >= self.max_samples;
        self.reset_motion_baseline();
        self.accum_s = 0.0;
        self.has_sampled_once = !self.samples.is_empty();
        if !self.samples.is_empty() {
            self.record_beacon("Rewind", target_race_time_s, false);
        }
    }

    /// Samples one driving tick at the configured `rate_hz`.
    ///
    /// - Captures **only** while `session.phase == StagePhase::Running` (ignores `Countdown` and
    ///   `Finished`).
    /// - Never performs disk I/O; stops appending cleanly if [`MAX_RECORDED_TELEMETRY_SAMPLES`] is
    ///   reached.
    /// - Returns `true` when a sample was appended.
    ///
    /// Provenance: ngp_dll:0x100b6bb0, ngp_dll:0x100bfb00
    pub fn sample_live(
        &mut self,
        session: &StageSession,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        dt: f32,
    ) -> bool {
        if self.flushed || session.phase != StagePhase::Running {
            return false;
        }
        if self.samples.len() >= self.max_samples {
            self.cap_reached = true;
            return false;
        }

        let step_dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };

        // Integrate true wheel-path travel distance smoothly across driving frames.
        if vehicle.cog_pos_phys.is_finite() {
            if let Some(prev_pos) = self.prev_cog_pos {
                let d = (vehicle.cog_pos_phys - prev_pos).length();
                if d.is_finite() && d < 50.0 {
                    self.travel_distance_m += d;
                }
            }
            self.prev_cog_pos = Some(vehicle.cog_pos_phys);
        } else {
            self.prev_cog_pos = None;
        }

        self.accum_s += step_dt;
        self.dt_since_last_sample += step_dt;

        let rate = f32::from(self.rate_hz.clamp(10, 100));
        let interval = 1.0 / rate;
        if self.has_sampled_once && self.accum_s + 1e-6 < interval {
            return false;
        }

        let eff_dt = if self.has_sampled_once {
            self.dt_since_last_sample
        } else {
            step_dt.max(1e-3)
        };

        // Exact `NGP.dll!0x1002af99..0x1002b008`, `0x100bfeb3` (`A4-O3-4`): `totalSteps` counts
        // 720 Hz NGP physics sub-steps without integer truncation (`720 / 50 = 14.4`, `720 / 100 = 7.2`).
        let sample_idx = self.samples.len() as u32;
        let total_steps = if vehicle.physics_steps > 0 {
            ((u64::from(vehicle.physics_steps) * 720 + 150) / 300).min(u64::from(u32::MAX)) as u32
        } else {
            ((f64::from(sample_idx) * 720.0) / f64::from(rate))
                .round()
                .clamp(0.0, f64::from(u32::MAX)) as u32
        };

        let rot = if vehicle.orientation_phys.is_finite()
            && vehicle.orientation_phys.length_squared() > 1e-12
        {
            vehicle.orientation_phys.normalize()
        } else {
            Quat::IDENTITY
        };
        let inv_rot = rot.inverse();
        let lin_vel = if vehicle.linear_vel_phys.is_finite() {
            vehicle.linear_vel_phys
        } else {
            Vec3::ZERO
        };
        let ang_vel = if vehicle.angular_vel_phys.is_finite() {
            vehicle.angular_vel_phys
        } else {
            Vec3::ZERO
        };

        let inv_dt = if eff_dt.is_finite() && eff_dt > 1e-4 {
            1.0 / eff_dt
        } else {
            0.0
        };
        let world_lin_acc = match self.prev_world_vel {
            Some(prev_v) if inv_dt > 0.0 && prev_v.is_finite() && vehicle.linear_vel_phys.is_finite() => {
                (lin_vel - prev_v) * inv_dt
            }
            _ => Vec3::ZERO,
        };
        let world_ang_acc = match self.prev_world_ang_vel {
            Some(prev_w) if inv_dt > 0.0 && prev_w.is_finite() && vehicle.angular_vel_phys.is_finite() => {
                (ang_vel - prev_w) * inv_dt
            }
            _ => Vec3::ZERO,
        };

        // Retail `NGP.dll!0x100bfb00` (`0x100c011d..0x100c0233`) + `0x100b6bb0`:
        // - `vecRelative*` exports raw world-frame `car_phys+0x1c0/+0x190/+0x230/+0x240`.
        // - `vec*Car` & `vecAvg*Car` export raw RBR car-body frame `inv_rot * world_vec`
        //   (`+X left, -Y forward, +Z up`, NO `-x, -y` negation — `xorps -0.0` runs ONLY in
        //   the UDP packer `NGP.dll!0x100ccf70`, never in TSV/MoTeC).
        let local_vel_raw = inv_rot * lin_vel;
        let local_ang_raw = inv_rot * ang_vel;
        let local_lin_acc_raw = inv_rot * world_lin_acc;
        let local_ang_acc_raw = inv_rot * world_ang_acc;

        // Smoothed average car-frame accelerations (`vecAvgLinearAccelerationCar` / `Angular`).
        if self.prev_world_vel.is_some() {
            self.avg_lin_acc = self.avg_lin_acc.lerp(local_lin_acc_raw, 0.35);
            self.avg_ang_acc = self.avg_ang_acc.lerp(local_ang_acc_raw, 0.35);
        } else {
            self.avg_lin_acc = Vec3::ZERO;
            self.avg_ang_acc = Vec3::ZERO;
        }

        // Exact `NGP.dll!0x100b6bb0` (`0x100b6d58..0x100b6dae`) orientation angles in RADIANS
        // (`* 57.2957795` runs ONLY in UDP packer `0x100ccf70`, never in TSV `0x100bfb00`/MoTeC).
        let local_up = inv_rot * Vec3::Z;
        let local_down = inv_rot * Vec3::NEG_Z;
        let car_y_world = rot * Vec3::Y;
        let roll_rad =
            ngp_signed_vector_angle(Vec3::X, local_down, Vec3::Y) - std::f32::consts::FRAC_PI_2;
        let pitch_rad =
            ngp_signed_vector_angle(Vec3::Y, local_up, Vec3::X) - std::f32::consts::FRAC_PI_2;
        let yaw_rad = ngp_signed_vector_angle(car_y_world, Vec3::X, Vec3::Z);

        let wheels = std::array::from_fn(|i| {
            let w = &vehicle.wheels[i];
            let defl_vel = san(-w.compression_vel);
            let brake_layer_k = san(w.brake_surf_temp_k).clamp(0.0, 4000.0);
            let brake_core_k = san(w.brake_core_temp_k).clamp(0.0, 4000.0);
            let brake_wear_raw = san(w.brake_wear).clamp(0.0, 1_500_000_000.0).round() as u32;
            RecordedWheel {
                brake_disk_layer_temp_uk: (brake_layer_k * 1_000_000.0).round() as u32,
                brake_disk_temp_uk: (brake_core_k * 1_000_000.0).round() as u32,
                brake_wear_raw,
                deflection: san(w.strut_travel_raw_m),
                deflection_vel: defl_vel,
                // Retail `ngp_dll:0x100bfb00` (`0x100c0406`/`0x100c043e`) reads `[wheel+0xee8/+0xeec]`
                // verbatim without splitting `defl_vel` by sign (`0.0` when unset).
                inner_bump_deflection_vel: 0.0,
                outer_bump_deflection_vel: 0.0,
                temperature_k: san(w.tyre_surface_temp_k),
                pressure_pa: san(w.tyre_pressure_pa),
                segment_temps_k: std::array::from_fn(|s| san(w.tyre_sector_temps_k[s])),
                tread_temp_k: san(w.tyre_tread_temp_k),
                tyre_temp_k: san(w.tyre_carcass_temp_k),
                current_segment: w.tyre_current_sector,
                rollbar_force: san(w.rollbar_force_n),
                spring_force: san(w.spring_bump_force_n),
                damping_force: san(w.damper_total_force_n),
                strut_force: san(w.strut_force_n),
                helper_spring_active: u32::from(w.helper_spring_active),
                wear: std::array::from_fn(|s| san(w.tyre_sector_wear[s])),
            }
        });

        self.samples.push(RecordedTelemetryFrame {
            total_steps,
            progress: san(session.projection.spline_param()),
            race_time_s: san(session.total_time_s()),
            speed_kmh: san(vehicle.speed_kmh),
            engine_rpm: san(vehicle.engine_rpm),
            gear: vehicle.gear_idx as i32,
            driveline_location: san(session.projection.distance_m),
            travel_distance: san(self.travel_distance_m),
            distance_to_end: san(session.distance_to_finish_m()),
            stage_index: session.stage_index,
            car_index: session.car_index,
            steering: san(-inputs.steer),
            throttle: san(inputs.throttle),
            brake: san(inputs.brake),
            handbrake: san(inputs.handbrake),
            clutch: san(inputs.clutch),
            footbrake_pressure: san(vehicle.footbrake_pressure_pa),
            handbrake_pressure: san(vehicle.handbrake_pressure_pa),
            radiator_coolant_temp_k: san(vehicle.radiator_coolant_temp_k),
            engine_coolant_temp_k: san(vehicle.engine_coolant_temp_k),
            engine_temp_k: san(vehicle.engine_temp_k),
            position: san_vec3(vehicle.cog_pos_phys),
            rel_lin_vel: san_vec3(lin_vel),
            rel_ang_vel: san_vec3(ang_vel),
            rel_lin_acc: san_vec3(world_lin_acc),
            rel_ang_acc: san_vec3(world_ang_acc),
            car_lin_vel: san_vec3(local_vel_raw),
            car_ang_vel: san_vec3(local_ang_raw),
            car_lin_acc: san_vec3(local_lin_acc_raw),
            car_ang_acc: san_vec3(local_ang_acc_raw),
            roll_rad: san(roll_rad),
            pitch_rad: san(pitch_rad),
            yaw_rad: san(yaw_rad),
            avg_lin_acc: san_vec3(self.avg_lin_acc),
            avg_ang_acc: san_vec3(self.avg_ang_acc),
            wheels,
        });

        self.prev_world_vel = vehicle
            .linear_vel_phys
            .is_finite()
            .then_some(vehicle.linear_vel_phys);
        self.prev_world_ang_vel = vehicle
            .angular_vel_phys
            .is_finite()
            .then_some(vehicle.angular_vel_phys);

        if self.has_sampled_once {
            self.accum_s = (self.accum_s - interval).clamp(0.0, interval);
        } else {
            self.accum_s = 0.0;
            self.has_sampled_once = true;
        }
        self.dt_since_last_sample = 0.0;
        true
    }

    /// Atomically flushes enabled formats (`.tsv`, `.ld` + `.ldx`) into `output_dir`.
    ///
    /// - Emits **zero files** if `samples.is_empty()` or already flushed.
    /// - Marks `flushed = true` once written so repeated exit hooks never duplicate exports.
    pub fn flush(&mut self, status_label: &str) -> std::io::Result<TelemetryFlushReport> {
        if self.flushed || self.samples.is_empty() || (!self.record_tsv && !self.record_motec_ld) {
            self.flushed = true;
            return Ok(TelemetryFlushReport {
                sample_count: 0,
                tsv_path: None,
                ld_path: None,
                ldx_path: None,
                cap_reached: self.cap_reached,
            });
        }

        fs::create_dir_all(&self.output_dir)?;

        let start_dt = civil_from_unix_secs(self.start_utc_secs);
        let stage_slug = sanitize_filename_component(&self.meta.stage_name, "stage", 40);
        let car_slug = sanitize_filename_component(&self.meta.car_name, "car", 40);
        let base_stem = format!(
            "{:04}{:02}{:02}_{:02}{:02}{:02}_{}_{}",
            start_dt.year,
            start_dt.month,
            start_dt.day,
            start_dt.hour,
            start_dt.minute,
            start_dt.second,
            stage_slug,
            car_slug,
        );
        let stem = pick_unique_stem(
            &self.output_dir,
            &base_stem,
            self.record_tsv,
            self.record_motec_ld,
        );

        let mut report = TelemetryFlushReport {
            sample_count: self.samples.len(),
            tsv_path: None,
            ld_path: None,
            ldx_path: None,
            cap_reached: self.cap_reached,
        };

        if self.record_tsv {
            let tsv_path = self.output_dir.join(format!("{stem}.tsv"));
            let tsv_bytes = self.encode_ngp_all_tsv();
            write_atomic_bytes(&tsv_path, tsv_bytes.as_bytes())?;
            report.tsv_path = Some(tsv_path);
        }

        if self.record_motec_ld {
            let ld_path = self.output_dir.join(format!("{stem}.ld"));
            let ldx_path = self.output_dir.join(format!("{stem}.ldx"));
            let ld_bytes = self.encode_motec_ld(start_dt);
            let ldx_xml = self.encode_motec_ldx(start_dt, status_label);
            write_atomic_bytes(&ld_path, &ld_bytes)?;
            write_atomic_bytes(&ldx_path, ldx_xml.as_bytes())?;
            report.ld_path = Some(ld_path);
            report.ldx_path = Some(ldx_path);
        }

        self.flushed = true;
        Ok(report)
    }

    /// Encodes all recorded samples into the exact 190-column `[NGP_ALL]` tab-separated format
    /// matching `NgpTelemetryDaemon.exe` (`\t` after every column, `\n` line terminator).
    fn encode_ngp_all_tsv(&self) -> String {
        let mut out = String::with_capacity(self.samples.len().saturating_mul(1600) + 4096);

        // Header row: exact 190 expanded columns from `Telemetry.sample.ini` `[NGP_ALL]`.
        for col in ngp_all_tsv_columns() {
            out.push_str(&col);
            out.push('\t');
        }
        out.push('\n');

        let rate_u64 = u64::from(self.rate_hz.max(1));
        for (idx, f) in self.samples.iter().enumerate() {
            // Pause-free monotonic UTC timestamp derived from recording start + uniform sample clock.
            let offset_us = (idx as u64)
                .saturating_mul(1_000_000)
                .saturating_div(rate_u64);
            let total_us = u64::from(self.start_utc_micros).saturating_add(offset_us);
            let utc_secs = self.start_utc_secs.saturating_add(total_us / 1_000_000);
            let utc_us = (total_us % 1_000_000) as u32;
            let dt = civil_from_unix_secs(utc_secs);

            let _ = write!(
                out,
                "{}\t{}\t{}\t{:04}-{:02}-{:02} {:02}:{:02}:{:02}.{:06}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t",
                f.total_steps,
                fmt_f32(f.progress),
                fmt_f32(f.race_time_s),
                dt.year,
                dt.month,
                dt.day,
                dt.hour,
                dt.minute,
                dt.second,
                utc_us,
                fmt_f32(f.speed_kmh),
                fmt_f32(f.engine_rpm),
                f.gear,
                fmt_f32(f.driveline_location),
                fmt_f32(f.travel_distance),
                fmt_f32(f.distance_to_end),
                f.stage_index,
                f.car_index,
                fmt_f32(f.steering),
                fmt_f32(f.throttle),
                fmt_f32(f.brake),
                fmt_f32(f.handbrake),
                fmt_f32(f.clutch),
                fmt_f32(f.footbrake_pressure),
                fmt_f32(f.handbrake_pressure),
                fmt_f32(f.radiator_coolant_temp_k),
                fmt_f32(f.engine_coolant_temp_k),
                fmt_f32(f.engine_temp_k),
            );

            for v in [
                f.position,
                f.rel_lin_vel,
                f.rel_ang_vel,
                f.rel_lin_acc,
                f.rel_ang_acc,
                f.car_lin_vel,
                f.car_ang_vel,
                f.car_lin_acc,
                f.car_ang_acc,
            ] {
                let _ = write!(
                    out,
                    "{}\t{}\t{}\t",
                    fmt_f32(v[0]),
                    fmt_f32(v[1]),
                    fmt_f32(v[2]),
                );
            }

            let _ = write!(
                out,
                "{}\t{}\t{}\t",
                fmt_f32(f.roll_rad),
                fmt_f32(f.pitch_rad),
                fmt_f32(f.yaw_rad),
            );

            for v in [f.avg_lin_acc, f.avg_ang_acc] {
                let _ = write!(
                    out,
                    "{}\t{}\t{}\t",
                    fmt_f32(v[0]),
                    fmt_f32(v[1]),
                    fmt_f32(v[2]),
                );
            }

            for w in &f.wheels {
                let _ = write!(
                    out,
                    "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t",
                    w.brake_disk_layer_temp_uk,
                    w.brake_disk_temp_uk,
                    w.brake_wear_raw,
                    fmt_f32(w.deflection),
                    fmt_f32(w.deflection_vel),
                    fmt_f32(w.inner_bump_deflection_vel),
                    fmt_f32(w.outer_bump_deflection_vel),
                    fmt_f32(w.temperature_k),
                    fmt_f32(w.pressure_pa),
                );
                for seg_t in w.segment_temps_k {
                    let _ = write!(out, "{}\t", fmt_f32(seg_t));
                }
                let _ = write!(
                    out,
                    "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t",
                    fmt_f32(w.tread_temp_k),
                    fmt_f32(w.tyre_temp_k),
                    w.current_segment,
                    fmt_f32(w.rollbar_force),
                    fmt_f32(w.spring_force),
                    fmt_f32(w.damping_force),
                    fmt_f32(w.strut_force),
                    w.helper_spring_active,
                );
                for wear in w.wear {
                    let _ = write!(out, "{}\t", fmt_f32(wear));
                }
            }
            out.push('\n');
        }

        out
    }

    /// Encodes all recorded samples into the exact MoTeC i2 Pro `.ld` binary container
    /// (`1762`-byte `ldhead` -> `1154`-byte `ldevent` -> `1100`-byte `ldvenue` -> `260`-byte
    /// `ldvehicle` -> `186 × 124`-byte doubly-linked `ldchan` -> contiguous LE payloads).
    fn encode_motec_ld(&self, start_dt: CivilDateTime) -> Vec<u8> {
        let channels = build_motec_channel_specs();
        debug_assert_eq!(channels.len(), MOTEC_CHANNEL_COUNT);
        let num_chans = channels.len() as u32;
        let n_data = self.samples.len() as u32;
        let data_start = MOTEC_META_PTR + num_chans * (MOTEC_LDCHAN_SIZE as u32);

        let total_payload_bytes: usize = channels
            .iter()
            .map(|c| self.samples.len() * usize::from(c.kind.datasize()))
            .sum();
        let mut buf = Vec::with_capacity(data_start as usize + total_payload_bytes);

        let date_str = format!(
            "{:02}/{:02}/{:04}",
            start_dt.day, start_dt.month, start_dt.year
        );
        let time_str = format!(
            "{:02}:{:02}:{:02}",
            start_dt.hour, start_dt.minute, start_dt.second
        );

        // 1. `ldhead` — EXACTLY 1762 bytes (`0x0000..0x06e2`), verified at `ngp2MoTeC.exe!0x14001f5dd`.
        let mut head = [0u8; MOTEC_LDHEAD_SIZE];
        put_u32(&mut head, 0x0000, 0x0000_0040); // ldmarker
        put_u32(&mut head, 0x0008, MOTEC_META_PTR); // meta_ptr (`0x10b4`)
        put_u32(&mut head, 0x000c, data_start); // data_ptr
        put_u32(&mut head, 0x0024, MOTEC_EVENT_PTR); // event_ptr (`0x06e2`)
        put_u32(&mut head, 0x0042, 0x000f_4240); // 1_000_000
        put_u32(&mut head, 0x0046, 0x0000_2ee7); // device serial (12007)
        put_ascii_padded(&mut head, 0x004a, 8, "ADL");
        put_u16(&mut head, 0x0052, 420); // MoTeC format version 4.20
        put_u16(&mut head, 0x0054, 0x0080); // flags
        put_u32(&mut head, 0x0056, num_chans);
        put_ascii_padded(&mut head, 0x005e, 16, &date_str);
        put_ascii_padded(&mut head, 0x007e, 16, &time_str);
        put_ascii_padded(&mut head, 0x009e, 64, &self.meta.driver_name);
        put_ascii_padded(&mut head, 0x00de, 64, &self.meta.car_name);
        put_ascii_padded(&mut head, 0x015e, 64, &self.meta.stage_name);
        put_u32(&mut head, 0x05de, 0x00d2_0822); // pro-logging magic
        put_ascii_padded(&mut head, 0x0624, 64, "RSF RBR Native");
        buf.extend_from_slice(&head);
        debug_assert_eq!(buf.len(), MOTEC_EVENT_PTR as usize);

        // 2. `ldevent` — 1154 bytes (`0x06e2..0x0b64`).
        let mut event = [0u8; MOTEC_LDEVENT_SIZE];
        put_ascii_padded(&mut event, 0x0000, 64, "RBR");
        put_ascii_padded(&mut event, 0x0040, 64, &self.meta.session_label);
        let event_comment = format!(
            "Stage: {} (ID {}) | Car: {} (ID {}) | Rate: {} Hz",
            self.meta.stage_name,
            self.meta.stage_index,
            self.meta.car_name,
            self.meta.car_index,
            self.rate_hz
        );
        put_ascii_padded(&mut event, 0x0080, 1024, &event_comment);
        put_u16(&mut event, 0x0480, MOTEC_VENUE_PTR);
        buf.extend_from_slice(&event);
        debug_assert_eq!(buf.len(), usize::from(MOTEC_VENUE_PTR));

        // 3. `ldvenue` — 1100 bytes (`0x0b64..0x0fb0`).
        let mut venue = [0u8; MOTEC_LDVENUE_SIZE];
        put_ascii_padded(&mut venue, 0x0000, 64, &self.meta.stage_name);
        put_u16(&mut venue, 0x044a, MOTEC_VEHICLE_PTR);
        buf.extend_from_slice(&venue);
        debug_assert_eq!(buf.len(), usize::from(MOTEC_VEHICLE_PTR));

        // 4. `ldvehicle` — 260 bytes (`0x0fb0..0x10b4`).
        let mut vehicle = [0u8; MOTEC_LDVEHICLE_SIZE];
        put_ascii_padded(&mut vehicle, 0x0000, 64, &self.meta.car_name);
        put_u32(&mut vehicle, 0x00c0, self.meta.vehicle_weight_kg);
        put_ascii_padded(&mut vehicle, 0x00c4, 32, "Rally");
        put_ascii_padded(&mut vehicle, 0x00e4, 32, &self.meta.vehicle_comment);
        buf.extend_from_slice(&vehicle);
        debug_assert_eq!(buf.len(), MOTEC_META_PTR as usize);

        // 5. Doubly-linked `ldchan` descriptors (`124` bytes each).
        let mut cur_data_ptr = data_start;
        for (idx, chan) in channels.iter().enumerate() {
            let chan_addr = MOTEC_META_PTR + (idx as u32) * (MOTEC_LDCHAN_SIZE as u32);
            let prev_addr = if idx == 0 {
                0
            } else {
                chan_addr - (MOTEC_LDCHAN_SIZE as u32)
            };
            let next_addr = if idx + 1 == channels.len() {
                0
            } else {
                chan_addr + (MOTEC_LDCHAN_SIZE as u32)
            };

            let mut desc = [0u8; MOTEC_LDCHAN_SIZE];
            put_u32(&mut desc, 0x00, prev_addr);
            put_u32(&mut desc, 0x04, next_addr);
            put_u32(&mut desc, 0x08, cur_data_ptr);
            put_u32(&mut desc, 0x0c, n_data);
            put_u16(&mut desc, 0x10, 2001u16.saturating_add(idx as u16)); // counter
            put_u16(&mut desc, 0x12, chan.kind.datatype_a());
            put_u16(&mut desc, 0x14, chan.kind.datasize());
            put_u16(&mut desc, 0x16, self.rate_hz);
            put_i16(&mut desc, 0x18, 0); // shift
            put_i16(&mut desc, 0x1a, 1); // mul
            put_i16(&mut desc, 0x1c, 1); // scale
            put_i16(&mut desc, 0x1e, 0); // dec_places
            put_ascii_padded(&mut desc, 0x20, 32, &chan.name);
            put_ascii_padded(&mut desc, 0x40, 8, &chan.name);
            put_ascii_padded(&mut desc, 0x48, 12, chan.unit);
            buf.extend_from_slice(&desc);

            cur_data_ptr = cur_data_ptr
                .saturating_add(n_data.saturating_mul(u32::from(chan.kind.datasize())));
        }
        debug_assert_eq!(buf.len(), data_start as usize);

        // 6. Contiguous channel payloads (little-endian `i16` / `i32` / IEEE `f32`).
        for chan in &channels {
            match chan.kind {
                MotecChannelKind::I16 => {
                    for s in &self.samples {
                        let v = extract_motec_i16(s, chan.extractor);
                        buf.extend_from_slice(&v.to_le_bytes());
                    }
                }
                MotecChannelKind::I32 => {
                    for s in &self.samples {
                        let v = extract_motec_i32(s, chan.extractor);
                        buf.extend_from_slice(&v.to_le_bytes());
                    }
                }
                MotecChannelKind::F32 => {
                    for s in &self.samples {
                        let v = san(extract_motec_f32(s, chan.extractor));
                        buf.extend_from_slice(&v.to_le_bytes());
                    }
                }
            }
        }

        buf
    }

    /// Encodes the companion MoTeC i2 Pro `.ldx` XML file with `<MarkerGroup Name="Beacons">`
    /// and XML-escaped `<Details>` metadata.
    fn encode_motec_ldx(&self, start_dt: CivilDateTime, status_label: &str) -> String {
        let date_str = format!(
            "{:02}/{:02}/{:04}",
            start_dt.day, start_dt.month, start_dt.year
        );
        let time_str = format!(
            "{:02}:{:02}:{:02}",
            start_dt.hour, start_dt.minute, start_dt.second
        );
        let total_race_s = self
            .samples
            .last()
            .map_or(0.0, |s| san(s.race_time_s).max(0.0));
        let formatted_time = format_stage_time(total_race_s);

        let mut xml = String::with_capacity(2048);
        xml.push_str("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
        xml.push_str("<LDXFile Version=\"1.6\" Locale=\"English\">\n");
        xml.push_str("  <Layers>\n");
        xml.push_str("    <Layer>\n");
        xml.push_str("      <MarkerBlock>\n");
        xml.push_str("        <MarkerGroup Name=\"Beacons\" Index=\"3\">\n");
        for b in &self.beacons {
            let t = san(b.sample_time_s).max(0.0);
            let _ = writeln!(
                xml,
                "          <Marker Version=\"100\" ClassName=\"BCN\" Name=\"{}\" Time=\"{t:.6}\"/>",
                escape_xml_attr(&b.name),
            );
        }
        xml.push_str("        </MarkerGroup>\n");
        xml.push_str("      </MarkerBlock>\n");
        xml.push_str("      <Details>\n");
        let details: [(&str, &str); 10] = [
            ("Stage", &self.meta.stage_name),
            ("Car", &self.meta.car_name),
            ("Driver", &self.meta.driver_name),
            ("Date", &date_str),
            ("Time", &time_str),
            ("TotalTime", &formatted_time),
            ("LapTime", &formatted_time),
            ("Total Laps", "1"),
            ("Fastest Time", &formatted_time),
            ("Status", status_label),
        ];
        for (id, val) in details {
            let _ = writeln!(
                xml,
                "        <String Id=\"{}\" Value=\"{}\"/>",
                escape_xml_attr(id),
                escape_xml_attr(val),
            );
        }
        xml.push_str("      </Details>\n");
        xml.push_str("    </Layer>\n");
        xml.push_str("  </Layers>\n");
        xml.push_str("</LDXFile>\n");
        xml
    }
}

/// Returns the exact 190 expanded scalar TSV column names matching `Telemetry.sample.ini` `[NGP_ALL]`.
#[must_use]
pub fn ngp_all_tsv_columns() -> Vec<String> {
    let mut cols = Vec::with_capacity(NGP_ALL_TSV_COLUMN_COUNT);
    cols.extend(
        [
            "totalSteps",
            "progress",
            "raceTime",
            "utcSystemTime",
            "speed",
            "engineRotation",
            "gear",
            "driveLineLocation",
            "travelDistance",
            "distanceToEnd",
            "stage",
            "car",
            "steering",
            "throttle",
            "brake",
            "handbrake",
            "clutch",
            "footbrakePressure",
            "handbrakePressure",
            "radiatorCoolantHeatState.temperature",
            "engineCoolantHeatState.temperature",
            "engineTemperature",
        ]
        .into_iter()
        .map(String::from),
    );
    for vec_key in [
        "position",
        "vecRelativeLinearVelocity",
        "vecRelativeAngularVelocity",
        "vecRelativeLinearAcceleration",
        "vecRelativeAngularAcceleration",
        "vecLinearVelocityCar",
        "vecAngularVelocityCar",
        "vecLinearAccelerationCar",
        "vecAngularAccelerationCar",
    ] {
        for axis in ["x", "y", "z"] {
            cols.push(format!("{vec_key}.{axis}"));
        }
    }
    cols.extend(["roll", "pitch", "yaw"].into_iter().map(String::from));
    for vec_key in [
        "vecAvgLinearAccelerationCar",
        "vecAvgAngularAccelerationCar",
    ] {
        for axis in ["x", "y", "z"] {
            cols.push(format!("{vec_key}.{axis}"));
        }
    }
    for corner in CORNER_PREFIXES {
        for suffix in [
            "brakeDiskLayerTemp",
            "brakeDiskTemp",
            "brakeWear",
            "deflection",
            "deflectionVelocity",
            "innerBumpDeflectionVelocity",
            "outerBumpDeflectionVelocity",
            "temperature",
            "pressure",
        ] {
            cols.push(format!("{corner}.{suffix}"));
        }
        for s in 0..8 {
            cols.push(format!("{corner}.segmentData[{s}].temperature"));
        }
        for suffix in [
            "treadTemperature",
            "tyreTemperature",
            "currentTyreSegment",
            "rollbarForce",
            "springForce",
            "dampingForce",
            "strutForce",
            "helperSpringActive",
        ] {
            cols.push(format!("{corner}.{suffix}"));
        }
        for s in 0..8 {
            cols.push(format!("{corner}.wear[{s}]"));
        }
    }
    debug_assert_eq!(cols.len(), NGP_ALL_TSV_COLUMN_COUNT);
    cols
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MotecChannelKind {
    I16,
    I32,
    F32,
}

impl MotecChannelKind {
    const fn datatype_a(self) -> u16 {
        match self {
            Self::I16 => 3,
            Self::I32 => 5,
            Self::F32 => 7,
        }
    }

    const fn datasize(self) -> u16 {
        match self {
            Self::I16 => 2,
            Self::I32 | Self::F32 => 4,
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum ChannelExtractor {
    Progress,
    RaceTime,
    Speed,
    EngineRotation,
    Gear,
    DrivelineLocation,
    TravelDistance,
    DistanceToEnd,
    Steering,
    Throttle,
    Brake,
    Handbrake,
    Clutch,
    FootbrakePressure,
    HandbrakePressure,
    RadiatorCoolantTemp,
    EngineCoolantTemp,
    EngineTemp,
    Position(usize),
    RelLinVel(usize),
    RelAngVel(usize),
    RelLinAcc(usize),
    RelAngAcc(usize),
    CarLinVel(usize),
    CarAngVel(usize),
    CarLinAcc(usize),
    CarAngAcc(usize),
    Roll,
    Pitch,
    Yaw,
    AvgLinAcc(usize),
    AvgAngAcc(usize),
    WheelBrakeDiskLayerTemp(usize),
    WheelBrakeDiskTemp(usize),
    WheelBrakeWear(usize),
    WheelDeflection(usize),
    WheelDeflectionVel(usize),
    WheelInnerBumpVel(usize),
    WheelOuterBumpVel(usize),
    WheelTemp(usize),
    WheelPressure(usize),
    WheelSegTemp(usize, usize),
    WheelTreadTemp(usize),
    WheelTyreTemp(usize),
    WheelCurrentSeg(usize),
    WheelRollbarForce(usize),
    WheelSpringForce(usize),
    WheelDampingForce(usize),
    WheelStrutForce(usize),
    WheelHelperSpringActive(usize),
    WheelWear(usize, usize),
}

struct MotecChannelSpec {
    name: String,
    unit: &'static str,
    kind: MotecChannelKind,
    extractor: ChannelExtractor,
}

/// Builds the exact 185 `ngp2MoTeC.exe!0x140231c70` channel descriptors plus `handbrake` (`186`).
fn build_motec_channel_specs() -> Vec<MotecChannelSpec> {
    use ChannelExtractor as E;
    use MotecChannelKind::{F32, I16, I32};

    let mut ch = Vec::with_capacity(MOTEC_CHANNEL_COUNT);
    let mut push = |name: String, unit: &'static str, kind: MotecChannelKind, extractor: E| {
        ch.push(MotecChannelSpec {
            name,
            unit,
            kind,
            extractor,
        });
    };

    push("progress".into(), "", F32, E::Progress);
    push("raceTime".into(), "s", F32, E::RaceTime);
    push("speed".into(), "km/h", F32, E::Speed);
    push("engineRotation".into(), "RPM", F32, E::EngineRotation);
    push("gear".into(), "", I16, E::Gear);
    push("driveLineLocation".into(), "", F32, E::DrivelineLocation);
    push("travelDistance".into(), "m", F32, E::TravelDistance);
    push("distanceToEnd".into(), "m", F32, E::DistanceToEnd);
    push("steering".into(), "", F32, E::Steering);
    push("throttle".into(), "", F32, E::Throttle);
    push("brake".into(), "", F32, E::Brake);
    push("clutch".into(), "", F32, E::Clutch);
    push("footbrakePressure".into(), "", F32, E::FootbrakePressure);
    push("handbrakePressure".into(), "", F32, E::HandbrakePressure);
    push(
        "radiatorCoolantHeatState.temperature".into(),
        "K",
        F32,
        E::RadiatorCoolantTemp,
    );
    push(
        "engineCoolantHeatState.temperature".into(),
        "K",
        F32,
        E::EngineCoolantTemp,
    );
    push("engineTemperature".into(), "K", F32, E::EngineTemp);

    let axes = ["x", "y", "z"];
    for (i, ax) in axes.iter().enumerate() {
        push(format!("position.{ax}"), "", F32, E::Position(i));
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecRelativeLinearVelocity.{ax}"),
            "m/s",
            F32,
            E::RelLinVel(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecRelativeAngularVelocity.{ax}"),
            "rad/s",
            F32,
            E::RelAngVel(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecRelativeLinearAcceleration.{ax}"),
            "m/s/s",
            F32,
            E::RelLinAcc(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecRelativeAngularAcceleration.{ax}"),
            "rad/s/s",
            F32,
            E::RelAngAcc(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecLinearVelocityCar.{ax}"),
            "m/s",
            F32,
            E::CarLinVel(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecAngularVelocityCar.{ax}"),
            "rad/s",
            F32,
            E::CarAngVel(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecLinearAccelerationCar.{ax}"),
            "m/s/s",
            F32,
            E::CarLinAcc(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecAngularAccelerationCar.{ax}"),
            "rad/s/s",
            F32,
            E::CarAngAcc(i),
        );
    }

    push("roll".into(), "", F32, E::Roll);
    push("pitch".into(), "", F32, E::Pitch);
    push("yaw".into(), "", F32, E::Yaw);

    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecAvgLinearAccelerationCar.{ax}"),
            "m/s/s",
            F32,
            E::AvgLinAcc(i),
        );
    }
    for (i, ax) in axes.iter().enumerate() {
        push(
            format!("vecAvgAngularAccelerationCar.{ax}"),
            "rad/s/s",
            F32,
            E::AvgAngAcc(i),
        );
    }

    for (c_idx, corner) in CORNER_PREFIXES.iter().enumerate() {
        push(
            format!("{corner}.brakeDiskLayerTemp"),
            "K",
            I32,
            E::WheelBrakeDiskLayerTemp(c_idx),
        );
        push(
            format!("{corner}.brakeDiskTemp"),
            "K",
            I32,
            E::WheelBrakeDiskTemp(c_idx),
        );
        push(
            format!("{corner}.brakeWear"),
            "%",
            I32,
            E::WheelBrakeWear(c_idx),
        );
        push(
            format!("{corner}.deflection"),
            "m",
            F32,
            E::WheelDeflection(c_idx),
        );
        push(
            format!("{corner}.deflectionVelocity"),
            "m/s",
            F32,
            E::WheelDeflectionVel(c_idx),
        );
        push(
            format!("{corner}.innerBumpDeflectionVelocity"),
            "m/s",
            F32,
            E::WheelInnerBumpVel(c_idx),
        );
        push(
            format!("{corner}.outerBumpDeflectionVelocity"),
            "m/s",
            F32,
            E::WheelOuterBumpVel(c_idx),
        );
        push(
            format!("{corner}.temperature"),
            "K",
            F32,
            E::WheelTemp(c_idx),
        );
        push(
            format!("{corner}.pressure"),
            "Pa",
            F32,
            E::WheelPressure(c_idx),
        );
        for s in 0..8 {
            push(
                format!("{corner}.segmentData[{s}].temperature"),
                "K",
                F32,
                E::WheelSegTemp(c_idx, s),
            );
        }
        push(
            format!("{corner}.treadTemperature"),
            "K",
            F32,
            E::WheelTreadTemp(c_idx),
        );
        push(
            format!("{corner}.tyreTemperature"),
            "K",
            F32,
            E::WheelTyreTemp(c_idx),
        );
        push(
            format!("{corner}.currentTyreSegment"),
            "",
            I32,
            E::WheelCurrentSeg(c_idx),
        );
        push(
            format!("{corner}.rollbarForce"),
            "N",
            F32,
            E::WheelRollbarForce(c_idx),
        );
        push(
            format!("{corner}.springForce"),
            "N",
            F32,
            E::WheelSpringForce(c_idx),
        );
        push(
            format!("{corner}.dampingForce"),
            "N",
            F32,
            E::WheelDampingForce(c_idx),
        );
        push(
            format!("{corner}.strutForce"),
            "N",
            F32,
            E::WheelStrutForce(c_idx),
        );
        push(
            format!("{corner}.helperSpringActive"),
            "",
            I32,
            E::WheelHelperSpringActive(c_idx),
        );
        for s in 0..8 {
            push(
                format!("{corner}.wear[{s}]"),
                "%",
                F32,
                E::WheelWear(c_idx, s),
            );
        }
    }

    // Channel 186: handbrake input (omitted in `ngp2MoTeC v0.6`, 100% compatible with MoTeC i2 Pro).
    push("handbrake".into(), "", F32, E::Handbrake);

    ch
}

fn extract_motec_i16(f: &RecordedTelemetryFrame, ext: ChannelExtractor) -> i16 {
    match ext {
        ChannelExtractor::Gear => f.gear.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16,
        _ => 0,
    }
}

fn extract_motec_i32(f: &RecordedTelemetryFrame, ext: ChannelExtractor) -> i32 {
    match ext {
        ChannelExtractor::WheelBrakeDiskLayerTemp(c) => {
            f.wheels[c].brake_disk_layer_temp_uk.min(i32::MAX as u32) as i32
        }
        ChannelExtractor::WheelBrakeDiskTemp(c) => {
            f.wheels[c].brake_disk_temp_uk.min(i32::MAX as u32) as i32
        }
        ChannelExtractor::WheelBrakeWear(c) => {
            f.wheels[c].brake_wear_raw.min(i32::MAX as u32) as i32
        }
        ChannelExtractor::WheelCurrentSeg(c) => {
            f.wheels[c].current_segment.min(i32::MAX as u32) as i32
        }
        ChannelExtractor::WheelHelperSpringActive(c) => f.wheels[c].helper_spring_active as i32,
        _ => 0,
    }
}

fn extract_motec_f32(f: &RecordedTelemetryFrame, ext: ChannelExtractor) -> f32 {
    use ChannelExtractor as E;
    match ext {
        E::Progress => f.progress,
        E::RaceTime => f.race_time_s,
        E::Speed => f.speed_kmh,
        E::EngineRotation => f.engine_rpm,
        E::DrivelineLocation => f.driveline_location,
        E::TravelDistance => f.travel_distance,
        E::DistanceToEnd => f.distance_to_end,
        E::Steering => f.steering,
        E::Throttle => f.throttle,
        E::Brake => f.brake,
        E::Handbrake => f.handbrake,
        E::Clutch => f.clutch,
        E::FootbrakePressure => f.footbrake_pressure,
        E::HandbrakePressure => f.handbrake_pressure,
        E::RadiatorCoolantTemp => f.radiator_coolant_temp_k,
        E::EngineCoolantTemp => f.engine_coolant_temp_k,
        E::EngineTemp => f.engine_temp_k,
        E::Position(i) => f.position[i],
        E::RelLinVel(i) => f.rel_lin_vel[i],
        E::RelAngVel(i) => f.rel_ang_vel[i],
        E::RelLinAcc(i) => f.rel_lin_acc[i],
        E::RelAngAcc(i) => f.rel_ang_acc[i],
        E::CarLinVel(i) => f.car_lin_vel[i],
        E::CarAngVel(i) => f.car_ang_vel[i],
        E::CarLinAcc(i) => f.car_lin_acc[i],
        E::CarAngAcc(i) => f.car_ang_acc[i],
        E::Roll => f.roll_rad,
        E::Pitch => f.pitch_rad,
        E::Yaw => f.yaw_rad,
        E::AvgLinAcc(i) => f.avg_lin_acc[i],
        E::AvgAngAcc(i) => f.avg_ang_acc[i],
        E::WheelDeflection(c) => f.wheels[c].deflection,
        E::WheelDeflectionVel(c) => f.wheels[c].deflection_vel,
        E::WheelInnerBumpVel(c) => f.wheels[c].inner_bump_deflection_vel,
        E::WheelOuterBumpVel(c) => f.wheels[c].outer_bump_deflection_vel,
        E::WheelTemp(c) => f.wheels[c].temperature_k,
        E::WheelPressure(c) => f.wheels[c].pressure_pa,
        E::WheelSegTemp(c, s) => f.wheels[c].segment_temps_k[s],
        E::WheelTreadTemp(c) => f.wheels[c].tread_temp_k,
        E::WheelTyreTemp(c) => f.wheels[c].tyre_temp_k,
        E::WheelRollbarForce(c) => f.wheels[c].rollbar_force,
        E::WheelSpringForce(c) => f.wheels[c].spring_force,
        E::WheelDampingForce(c) => f.wheels[c].damping_force,
        E::WheelStrutForce(c) => f.wheels[c].strut_force,
        E::WheelWear(c, s) => f.wheels[c].wear[s],
        _ => 0.0,
    }
}

#[inline]
fn fmt_f32(v: f32) -> f32 {
    let clean = san(v);
    if clean == 0.0 { 0.0 } else { clean }
}

#[inline]
fn put_u16(buf: &mut [u8], off: usize, v: u16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_i16(buf: &mut [u8], off: usize, v: i16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_u32(buf: &mut [u8], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

fn put_ascii_padded(buf: &mut [u8], off: usize, len: usize, text: &str) {
    let dst = &mut buf[off..off + len];
    dst.fill(0);
    for (written, ch) in text.chars().take(len).enumerate() {
        let b = if ch.is_ascii() && !ch.is_ascii_control() {
            ch as u8
        } else if ch.is_whitespace() {
            b' '
        } else {
            b'?'
        };
        dst[written] = b;
    }
}

fn escape_xml_attr(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len() + 8);
    for ch in raw.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c if c.is_control() => out.push(' '),
            c => out.push(c),
        }
    }
    out
}

/// Sanitizes a stage or car name into a cross-platform safe filename component (no path traversal,
/// no OS-forbidden characters, Windows reserved stems guarded, capped length).
#[must_use]
pub fn sanitize_filename_component(raw: &str, fallback: &str, max_len: usize) -> String {
    let mut out = String::new();
    let mut prev_underscore = false;
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '-' {
            out.push(ch);
            prev_underscore = false;
        } else if !prev_underscore && !out.is_empty() {
            out.push('_');
            prev_underscore = true;
        }
        if out.len() >= max_len {
            break;
        }
    }
    let trimmed = out.trim_matches(|c| c == '_' || c == '-' || c == '.');
    if trimmed.is_empty() {
        return fallback.to_string();
    }
    let upper = trimmed.to_ascii_uppercase();
    let is_windows_reserved = matches!(
        upper.as_str(),
        "CON"
            | "PRN"
            | "AUX"
            | "NUL"
            | "COM1"
            | "COM2"
            | "COM3"
            | "COM4"
            | "COM5"
            | "COM6"
            | "COM7"
            | "COM8"
            | "COM9"
            | "LPT1"
            | "LPT2"
            | "LPT3"
            | "LPT4"
            | "LPT5"
            | "LPT6"
            | "LPT7"
            | "LPT8"
            | "LPT9"
    );
    if is_windows_reserved {
        format!("{fallback}_{trimmed}")
    } else {
        trimmed.to_string()
    }
}

fn pick_unique_stem(dir: &Path, base: &str, want_tsv: bool, want_ld: bool) -> String {
    let collides = |stem: &str| -> bool {
        (want_tsv && dir.join(format!("{stem}.tsv")).exists())
            || (want_ld
                && (dir.join(format!("{stem}.ld")).exists()
                    || dir.join(format!("{stem}.ldx")).exists()))
    };
    if !collides(base) {
        return base.to_string();
    }
    for suffix in 2u32..=9999 {
        let candidate = format!("{base}_{suffix}");
        if !collides(&candidate) {
            return candidate;
        }
    }
    format!("{base}_overflow")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CivilDateTime {
    year: i32,
    month: u32,
    day: u32,
    hour: u32,
    minute: u32,
    second: u32,
}

fn now_utc() -> (u64, u32) {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(dur) => (dur.as_secs(), dur.subsec_micros()),
        Err(_) => (0, 0),
    }
}

/// Pure-Rust Howard Hinnant civil-from-days UTC conversion from Unix epoch seconds.
fn civil_from_unix_secs(unix_secs: u64) -> CivilDateTime {
    let days = (unix_secs / 86_400) as i64;
    let rem = (unix_secs % 86_400) as u32;
    let hour = rem / 3600;
    let minute = (rem % 3600) / 60;
    let second = rem % 60;

    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64; // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365; // [0, 399]
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = doy - (153 * mp + 2) / 5 + 1; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 }; // [1, 12]
    let year = (y + i64::from(m <= 2)) as i32;

    CivilDateTime {
        year,
        month: m as u32,
        day: d as u32,
        hour,
        minute,
        second,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::{SocketAddr, UdpSocket};

    use crate::{DrivelineSample, DrivelineTrack, PaceNoteScheduler, UdpTelemetryBroadcaster};
    use rbr_formats::dls::DlsStageMarkers;
    use rbr_formats::ini::IniDoc;
    use rbr_formats::pacenote::PaceNoteCatalog;
    use rbr_physics::WheelState;

    fn test_session_running() -> StageSession {
        let track = DrivelineTrack::from_samples(vec![
            DrivelineSample {
                position: Vec3::ZERO,
                tangent: Vec3::NEG_Y,
                distance_m: 0.0,
            },
            DrivelineSample {
                position: Vec3::new(0.0, -2000.0, 0.0),
                tangent: Vec3::NEG_Y,
                distance_m: 2000.0,
            },
        ]);
        let mut session = StageSession::from_parts(
            "Harwood Forest".to_string(),
            41,
            track,
            DlsStageMarkers {
                start_m: 0.0,
                split1_m: Some(600.0),
                split2_m: Some(1200.0),
                finish_m: 2000.0,
                stop_control_m: None,
            },
            PaceNoteScheduler::new(
                Vec::new(),
                PaceNoteCatalog::load_from_game_root(Path::new("/nonexistent")),
            ),
            Vec3::ZERO,
            true,
        );
        session.car_index = 3;
        session
    }

    fn sample_vehicle(t: f32) -> VehicleState {
        let mut v = VehicleState {
            cog_pos_phys: Vec3::new(1.5, -20.0 * t, 0.45),
            orientation_phys: Quat::IDENTITY,
            linear_vel_phys: Vec3::new(0.5, -20.0 - 2.0 * t, 0.0),
            angular_vel_phys: Vec3::new(0.01, -0.02, 0.05),
            speed_kmh: (20.0 + 2.0 * t) * 3.6,
            engine_rpm: 5400.0 + 100.0 * t,
            gear_idx: 4, // 3rd gear (0=R, 1=N, 2=1st, 3=2nd, 4=3rd)
            footbrake_pressure_pa: 3_200_000.0,
            handbrake_pressure_pa: 1_100_000.0,
            radiator_coolant_temp_k: 355.0,
            engine_coolant_temp_k: 369.0,
            engine_temp_k: 384.0,
            ..VehicleState::default()
        };
        for (i, w) in v.wheels.iter_mut().enumerate() {
            *w = WheelState {
                strut_travel_raw_m: -0.055 - 0.002 * (i as f32),
                compression_vel: 0.35,
                rollbar_force_n: 310.0,
                spring_bump_force_n: 4200.0,
                damper_total_force_n: -480.0,
                strut_force_n: -4600.0,
                helper_spring_active: i % 2 == 0,
                brake_surf_temp_k: 720.0,
                brake_core_temp_k: 650.0,
                brake_wear: 150_000_000.0,
                tyre_pressure_pa: 220_000.0,
                tyre_surface_temp_k: 352.0,
                tyre_tread_temp_k: 348.0,
                tyre_carcass_temp_k: 341.0,
                tyre_current_sector: (i as u32 + 2) % 8,
                tyre_sector_temps_k: [345.0, 346.0, 347.0, 348.0, 349.0, 350.0, 351.0, 352.0],
                tyre_sector_wear: [0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08],
                ..WheelState::default()
            };
        }
        v
    }

    fn unique_test_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "rbr_telem_test_{tag}_{}_{}",
            std::process::id(),
            now_utc().1
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn udp_live_reconfigure_rate_pacing_and_config_sanitization() {
        // 1. Config sanitization & INI roundtrip.
        let bad = TelemetryConfig {
            udp_enabled: true,
            udp_host: "bad host;evil".into(),
            udp_port: 80,
            extra_udp_endpoints: Vec::new(),
            udp_rate_hz: 9999,
            record_tsv: true,
            record_motec_ld: true,
            record_rate_hz: 500,
            output_dir: Some(PathBuf::from("bad\npath")),
        };
        let clean = bad.sanitized();
        assert_eq!(clean.udp_host, "127.0.0.1");
        assert_eq!(clean.udp_port, 6776);
        assert_eq!(clean.udp_rate_hz, 200);
        assert_eq!(clean.record_rate_hz, 100);
        assert_eq!(clean.output_dir, None);
        assert_eq!(
            clean.resolved_output_dir(Path::new("/tmp/saves")),
            PathBuf::from("/tmp/saves/telemetry")
        );

        let low = TelemetryConfig {
            udp_port: 0,
            udp_rate_hz: 0,
            record_rate_hz: 0,
            ..TelemetryConfig::default()
        }
        .sanitized();
        assert_eq!(low.udp_port, 6776);
        assert_eq!(low.udp_rate_hz, 1);
        assert_eq!(low.record_rate_hz, 10);

        let custom = TelemetryConfig {
            udp_enabled: true,
            udp_host: "localhost".into(),
            udp_port: 7123,
            extra_udp_endpoints: Vec::new(),
            udp_rate_hz: 50,
            record_tsv: true,
            record_motec_ld: true,
            record_rate_hz: 60,
            output_dir: Some(PathBuf::from("/tmp/rbr telemetry;日本語")),
        };
        let ini_text = custom.format_ini_section();
        let doc = IniDoc::parse_utf8_or_latin1(ini_text.as_bytes());
        let parsed = TelemetryConfig::from_ini_section(doc.section("TELEMETRY").unwrap());
        assert_eq!(parsed, custom);
        assert_eq!(
            parsed.resolved_udp_addr(),
            "127.0.0.1:7123".parse::<SocketAddr>().unwrap()
        );

        // 2. Real loopback UDP pacing (20 Hz vs 100 Hz) & live reconfigure.
        let recv_a = UdpSocket::bind("127.0.0.1:0").unwrap();
        recv_a.set_nonblocking(true).unwrap();
        let addr_a = recv_a.local_addr().unwrap();

        let recv_b = UdpSocket::bind("127.0.0.1:0").unwrap();
        recv_b.set_nonblocking(true).unwrap();
        let addr_b = recv_b.local_addr().unwrap();

        let cfg = TelemetryConfig {
            udp_enabled: true,
            udp_host: "127.0.0.1".into(),
            udp_port: addr_a.port(),
            udp_rate_hz: 20,
            ..TelemetryConfig::default()
        };
        let mut bcast = UdpTelemetryBroadcaster::from_config(&cfg)
            .unwrap()
            .expect("enabled config binds broadcaster");

        let session = test_session_running();
        let inputs = CarInputs {
            throttle: 0.7,
            ..CarInputs::default()
        };

        // 240 ticks @ 240 Hz = 1.0 s -> 20 Hz yields ~20-21 packets.
        let mut sent_20hz = 0u32;
        for step in 0..240u32 {
            let v = sample_vehicle(step as f32 / 240.0);
            if bcast.send_live_paced(&session, &v, &inputs, 1.0 / 240.0) {
                sent_20hz += 1;
            }
        }
        assert!(
            (19..=22).contains(&sent_20hz),
            "expected ~20 packets at 20 Hz over 1s, got {sent_20hz}"
        );
        let mut recv_a_count = 0usize;
        let mut buf = [0u8; 1024];
        while let Ok((n, _)) = recv_a.recv_from(&mut buf) {
            assert_eq!(n, crate::NGP_TELEMETRY_PACKET_SIZE);
            recv_a_count += 1;
        }
        assert_eq!(recv_a_count, sent_20hz as usize);

        // Identical reconfigure is a no-op (preserves socket & baseline).
        assert!(!bcast.reconfigure(addr_a, 20).unwrap());

        // Reconfigure to addr_b @ 100 Hz: old listener stops, new listener receives ~100 packets.
        assert!(bcast.reconfigure(addr_b, 100).unwrap());
        let mut sent_100hz = 0u32;
        for step in 0..240u32 {
            let v = sample_vehicle(1.0 + step as f32 / 240.0);
            if bcast.send_live_paced(&session, &v, &inputs, 1.0 / 240.0) {
                sent_100hz += 1;
            }
        }
        assert!(
            (98..=102).contains(&sent_100hz),
            "expected ~100 packets at 100 Hz over 1s, got {sent_100hz}"
        );
        assert!(recv_a.recv_from(&mut buf).is_err(), "old listener must receive 0 packets");
        let mut recv_b_count = 0usize;
        while let Ok((n, _)) = recv_b.recv_from(&mut buf) {
            assert_eq!(n, crate::NGP_TELEMETRY_PACKET_SIZE);
            recv_b_count += 1;
        }
        assert_eq!(recv_b_count, sent_100hz as usize);
        assert_eq!(bcast.packets_sent(), u64::from(sent_20hz + sent_100hz));
    }

    #[test]
    fn tsv_header_matches_shipped_telemetry_sample_ini_190_cols_and_units() {
        let dir = unique_test_dir("tsv_parity");
        let mut rec = TelemetryRecorder::new(
            true,
            false,
            50,
            dir.clone(),
            TelemetryRunMetadata {
                stage_name: "Harwood Forest".into(),
                stage_index: 41,
                car_name: "Hyundai i20 N Rally2".into(),
                car_index: 3,
                driver_name: "DRIVER".into(),
                start_utc_override: Some((1_796_444_521, 123_456)), // 2026-12-05 04:22:01.123456
                ..TelemetryRunMetadata::default()
            },
        );

        let mut session = test_session_running();
        let inputs = CarInputs {
            steer: 0.25,
            throttle: 0.85,
            brake: 0.10,
            handbrake: 0.40,
            clutch: 0.15,
            ..CarInputs::default()
        };
        for i in 0..10u32 {
            let t = i as f32 * 0.02;
            session.race_time_s = t;
            let v = sample_vehicle(t);
            assert!(rec.sample_live(&session, &v, &inputs, 0.02));
        }

        let report = rec.flush("Finished").unwrap();
        assert_eq!(report.sample_count, 10);
        let tsv_path = report.tsv_path.unwrap();
        let text = fs::read_to_string(&tsv_path).unwrap();
        assert!(!text.contains("NaN") && !text.contains("inf"));

        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 11, "1 header + 10 sample rows");

        // Every line ends with `\t` (matching `NgpTelemetryDaemon.exe!0x1400139e0`).
        for line in &lines {
            assert!(line.ends_with('\t'));
        }
        let header_cols: Vec<&str> = lines[0].trim_end_matches('\t').split('\t').collect();
        assert_eq!(header_cols.len(), NGP_ALL_TSV_COLUMN_COUNT);

        // Cross-check exact order against shipped `out/rbr_game/Plugins/NGP/Telemetry.sample.ini`!
        let sample_ini = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Plugins/NGP/Telemetry.sample.ini");
        if let Ok(raw) = fs::read_to_string(&sample_ini) {
            let mut in_ngp_all = false;
            let mut expected = Vec::new();
            for line in raw.lines() {
                let t = line.trim();
                if t.starts_with('[') {
                    in_ngp_all = t.eq_ignore_ascii_case("[NGP_ALL]");
                    continue;
                }
                if !in_ngp_all || t.is_empty() || t.starts_with(';') {
                    continue;
                }
                if let Some((k, v)) = t.split_once('=')
                    && v.trim() == "1"
                {
                    let key = k.trim();
                    if matches!(
                        key,
                        "position"
                            | "vecRelativeLinearVelocity"
                            | "vecRelativeAngularVelocity"
                            | "vecRelativeLinearAcceleration"
                            | "vecRelativeAngularAcceleration"
                            | "vecLinearVelocityCar"
                            | "vecAngularVelocityCar"
                            | "vecLinearAccelerationCar"
                            | "vecAngularAccelerationCar"
                            | "vecAvgLinearAccelerationCar"
                            | "vecAvgAngularAccelerationCar"
                    ) {
                        for ax in ["x", "y", "z"] {
                            expected.push(format!("{key}.{ax}"));
                        }
                    } else {
                        expected.push(key.to_string());
                    }
                }
            }
            assert_eq!(expected.len(), NGP_ALL_TSV_COLUMN_COUNT);
            let actual: Vec<String> = header_cols.iter().map(|s| (*s).to_string()).collect();
            assert_eq!(actual, expected, "TSV header must match shipped [NGP_ALL] 1:1");
        }

        // Verify exact row column count, totalSteps delta, UTC format, micro-Kelvin brakes & gear.
        let row0: Vec<&str> = lines[1].trim_end_matches('\t').split('\t').collect();
        let row1: Vec<&str> = lines[2].trim_end_matches('\t').split('\t').collect();
        assert_eq!(row0.len(), NGP_ALL_TSV_COLUMN_COUNT);
        assert_eq!(row1.len(), NGP_ALL_TSV_COLUMN_COUNT);
        let step0: u32 = row0[0].parse().unwrap();
        let step1: u32 = row1[0].parse().unwrap();
        assert_eq!(step1 - step0, 720 / 50); // 14 -> ngp2MoTeC recovers 50 Hz
        assert_eq!(row0[3], "2026-12-05 04:22:01.123456");
        assert_eq!(row1[3], "2026-12-05 04:22:01.143456");
        assert_eq!(row0[6], "4"); // 3rd gear (`0=R, 1=N, 2=1st, 3=2nd, 4=3rd`)

        let lf_layer_idx = header_cols
            .iter()
            .position(|&c| c == "LF.brakeDiskLayerTemp")
            .unwrap();
        let lf_core_idx = header_cols
            .iter()
            .position(|&c| c == "LF.brakeDiskTemp")
            .unwrap();
        let lf_wear_idx = header_cols
            .iter()
            .position(|&c| c == "LF.brakeWear")
            .unwrap();
        assert_eq!(row0[lf_layer_idx], "720000000"); // 720 K * 1e6
        assert_eq!(row0[lf_core_idx], "650000000"); // 650 K * 1e6
        assert_eq!(row0[lf_wear_idx], "150000000"); // raw u32 counter

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn motec_ld_binary_roundtrip_and_ldx_xml_beacons() {
        let dir = unique_test_dir("motec_roundtrip");
        let mut rec = TelemetryRecorder::new(
            false,
            true,
            50,
            dir.clone(),
            TelemetryRunMetadata {
                stage_name: "Harwood & <Forest>".into(),
                stage_index: 41,
                car_name: "Hyundai \"i20\" N".into(),
                car_index: 3,
                driver_name: "O'Connor <1>".into(),
                session_label: "Single Stage".into(),
                vehicle_weight_kg: 1190,
                vehicle_comment: "AWD Rally2".into(),
                start_utc_override: Some((1_796_444_521, 0)),
            },
        );

        let mut session = test_session_running();
        let inputs = CarInputs {
            steer: -0.4,
            throttle: 1.0,
            handbrake: 0.25,
            ..CarInputs::default()
        };
        for i in 0..20u32 {
            let t = i as f32 * 0.02;
            session.race_time_s = t;
            let v = sample_vehicle(t);
            assert!(rec.sample_live(&session, &v, &inputs, 0.02));
            if i == 5 {
                rec.record_beacon("Split 1", t, true);
            } else if i == 12 {
                rec.record_beacon("Split 2", t, true);
            } else if i == 15 {
                rec.record_beacon("CFH", t, false);
            }
        }
        rec.record_beacon("Finish", 0.38, false);

        let report = rec.flush("Finished").unwrap();
        let ld_path = report.ld_path.unwrap();
        let ldx_path = report.ldx_path.unwrap();
        let bytes = fs::read(&ld_path).unwrap();

        // Independent minimal binary `.ld` parser checking every `ngp2MoTeC.exe` header invariant.
        let rd_u16 = |o: usize| u16::from_le_bytes(bytes[o..o + 2].try_into().unwrap());
        let rd_i16 = |o: usize| i16::from_le_bytes(bytes[o..o + 2].try_into().unwrap());
        let rd_u32 = |o: usize| u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let rd_i32 = |o: usize| i32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let rd_f32 = |o: usize| f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
        let rd_str = |o: usize, len: usize| -> String {
            let slice = &bytes[o..o + len];
            let end = slice.iter().position(|&b| b == 0).unwrap_or(len);
            String::from_utf8_lossy(&slice[..end]).into_owned()
        };

        assert_eq!(rd_u32(0x0000), 0x40);
        let meta_ptr = rd_u32(0x0008);
        let data_ptr = rd_u32(0x000c);
        let event_ptr = rd_u32(0x0024);
        assert_eq!(event_ptr, 0x06e2, "ldhead MUST be exactly 1762 bytes");
        assert_eq!(meta_ptr, MOTEC_META_PTR);
        assert_eq!(rd_u32(0x0042), 0x000f_4240);
        assert_eq!(rd_u32(0x0046), 0x2ee7);
        assert_eq!(&bytes[0x004a..0x0052], b"ADL\0\0\0\0\0");
        assert_eq!(rd_u16(0x0052), 420);
        assert_eq!(rd_u16(0x0054), 0x0080);
        let num_chans = rd_u32(0x0056);
        assert_eq!(num_chans as usize, MOTEC_CHANNEL_COUNT);
        assert_eq!(rd_str(0x005e, 16), "05/12/2026");
        assert_eq!(rd_str(0x007e, 16), "04:22:01");
        assert_eq!(rd_str(0x009e, 64), "O'Connor <1>");
        assert_eq!(rd_u32(0x05de), 0x00d2_0822);
        assert_eq!(data_ptr, meta_ptr + num_chans * MOTEC_LDCHAN_SIZE as u32);

        // Verify ldevent -> ldvenue -> ldvehicle pointer chain.
        let ev = event_ptr as usize;
        assert_eq!(rd_str(ev, 64), "RBR");
        assert_eq!(rd_str(ev + 64, 64), "Single Stage");
        let venue_ptr = rd_u16(ev + 0x0480) as usize;
        assert_eq!(venue_ptr, usize::from(MOTEC_VENUE_PTR));
        assert_eq!(rd_str(venue_ptr, 64), "Harwood & <Forest>");
        let veh_ptr = rd_u16(venue_ptr + 0x044a) as usize;
        assert_eq!(veh_ptr, usize::from(MOTEC_VEHICLE_PTR));
        assert_eq!(rd_str(veh_ptr, 64), "Hyundai \"i20\" N");
        assert_eq!(rd_u32(veh_ptr + 0x00c0), 1190);
        assert_eq!(rd_str(veh_ptr + 0x00c4, 32), "Rally");

        // Walk doubly-linked `ldchan` list and verify payload ranges + exact sample values.
        let mut cur = meta_ptr;
        let mut prev_expected = 0u32;
        let mut visited = 0usize;
        let mut last_end = data_ptr as usize;
        let mut checked_speed = false;
        let mut checked_gear = false;
        let mut checked_lf_brake = false;
        let mut checked_handbrake = false;
        while cur != 0 {
            let o = cur as usize;
            assert_eq!(rd_u32(o), prev_expected);
            let next = rd_u32(o + 0x04);
            let ch_data_ptr = rd_u32(o + 0x08) as usize;
            let ch_n_data = rd_u32(o + 0x0c) as usize;
            let datatype_a = rd_u16(o + 0x12);
            let datasize = rd_u16(o + 0x14) as usize;
            let freq = rd_u16(o + 0x16);
            assert_eq!(ch_n_data, 20);
            assert_eq!(freq, 50);
            assert_eq!(rd_i16(o + 0x18), 0);
            assert_eq!(rd_i16(o + 0x1a), 1);
            assert_eq!(rd_i16(o + 0x1c), 1);
            assert_eq!(rd_i16(o + 0x1e), 0);
            assert_eq!(ch_data_ptr, last_end);
            let ch_end = ch_data_ptr + ch_n_data * datasize;
            assert!(ch_end <= bytes.len());
            last_end = ch_end;

            let name = rd_str(o + 0x20, 32);
            let unit = rd_str(o + 0x48, 12);
            match name.as_str() {
                "speed" => {
                    assert_eq!((datatype_a, datasize, unit.as_str()), (7, 4, "km/h"));
                    assert!((rd_f32(ch_data_ptr) - 72.0).abs() < 1e-3);
                    checked_speed = true;
                }
                "gear" => {
                    assert_eq!((datatype_a, datasize), (3, 2));
                    assert_eq!(rd_i16(ch_data_ptr), 4);
                    checked_gear = true;
                }
                "LF.brakeDiskTemp" => {
                    assert_eq!((datatype_a, datasize, unit.as_str()), (5, 4, "K"));
                    assert_eq!(rd_i32(ch_data_ptr), 650_000_000);
                    checked_lf_brake = true;
                }
                "handbrake" => {
                    assert_eq!((datatype_a, datasize), (7, 4));
                    assert!((rd_f32(ch_data_ptr) - 0.25).abs() < 1e-4);
                    checked_handbrake = true;
                }
                _ => {}
            }

            prev_expected = cur;
            cur = next;
            visited += 1;
        }
        assert_eq!(visited, MOTEC_CHANNEL_COUNT);
        assert_eq!(last_end, bytes.len());
        assert!(checked_speed && checked_gear && checked_lf_brake && checked_handbrake);

        // Verify companion `.ldx` XML escaping & monotonic beacons.
        let xml = fs::read_to_string(&ldx_path).unwrap();
        assert!(xml.contains("<LDXFile Version=\"1.6\" Locale=\"English\">"));
        assert!(xml.contains("<MarkerGroup Name=\"Beacons\" Index=\"3\">"));
        assert!(xml.contains("Value=\"Harwood &amp; &lt;Forest&gt;\""));
        assert!(xml.contains("Value=\"Hyundai &quot;i20&quot; N\""));
        assert!(xml.contains("Value=\"O&apos;Connor &lt;1&gt;\""));
        assert!(xml.contains("Name=\"Split 1\""));
        assert!(xml.contains("Name=\"Split 2\""));
        assert!(xml.contains("Name=\"CFH\""));
        assert!(xml.contains("Name=\"Finish\""));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn pause_rewind_cfh_empty_guard_sanitization_nan_poison_and_memory_cap() {
        let dir = unique_test_dir("lifecycle");

        // 1. Empty run & Countdown phase produce ZERO files.
        let mut session = test_session_running();
        session.phase = StagePhase::Countdown { remaining_s: 3.0 };
        let mut empty_rec =
            TelemetryRecorder::new(true, true, 50, dir.clone(), TelemetryRunMetadata::default());
        assert!(!empty_rec.sample_live(
            &session,
            &sample_vehicle(0.0),
            &CarInputs::default(),
            0.02
        ));
        let empty_report = empty_rec.flush("Aborted").unwrap();
        assert_eq!(empty_report.sample_count, 0);
        assert!(!empty_report.wrote_any_file());
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);

        // 2. Quick Rewind truncates post-rewind samples & Split 1 beacon, adds Rewind beacon,
        //    and avoids accel spikes on resume.
        session.phase = StagePhase::Running;
        let mut rec = TelemetryRecorder::new(
            true,
            true,
            50,
            dir.clone(),
            TelemetryRunMetadata {
                stage_name: "A/B:C*D? <test>".into(),
                car_name: "CON".into(),
                start_utc_override: Some((1_796_444_521, 0)),
                ..TelemetryRunMetadata::default()
            },
        );
        for i in 0..40u32 {
            let t = i as f32 * 0.02;
            session.race_time_s = t;
            rec.sample_live(&session, &sample_vehicle(t), &CarInputs::default(), 0.02);
            if i == 30 {
                rec.record_beacon("Split 1", t, true);
            }
        }
        assert_eq!(rec.sample_count(), 40);
        // Rewind from 0.78 s back to 0.30 s (index 15, keeping indices 0..=15 -> 16 samples).
        rec.truncate_after(0.30);
        assert_eq!(rec.sample_count(), 16);
        assert!(
            rec.beacons().iter().all(|b| b.name != "Split 1"),
            "post-rewind Split 1 beacon must be purged"
        );
        assert!(
            rec.beacons().iter().any(|b| b.name == "Rewind"),
            "Rewind beacon must be appended"
        );

        // Inject NaN/Inf poisoned vehicle state on first sample after rewind + valid next frame.
        let mut bad_v = sample_vehicle(0.32);
        bad_v.speed_kmh = f32::NAN;
        bad_v.engine_rpm = f32::INFINITY;
        bad_v.linear_vel_phys = Vec3::splat(f32::NAN);
        bad_v.cog_pos_phys = Vec3::splat(f32::NEG_INFINITY);
        bad_v.wheels[0].brake_core_temp_k = f32::NAN;
        session.race_time_s = 0.32;
        assert!(rec.sample_live(
            &session,
            &bad_v,
            &CarInputs {
                steer: f32::NAN,
                throttle: f32::INFINITY,
                ..CarInputs::default()
            },
            0.02
        ));
        // Zero accel spike after rewind baseline reset.
        assert_eq!(rec.samples.last().unwrap().rel_lin_acc, [0.0, 0.0, 0.0]);

        // CFH reset + beacon + collision-safe second flush.
        rec.reset_motion_baseline();
        rec.record_beacon("CFH", 0.34, false);
        session.race_time_s = 0.34;
        assert!(rec.sample_live(&session, &sample_vehicle(0.34), &CarInputs::default(), 0.02));
        assert_eq!(rec.samples.last().unwrap().rel_lin_acc, [0.0, 0.0, 0.0]);

        let rep1 = rec.flush("Finished").unwrap();
        assert!(rep1.wrote_any_file());
        let tsv1 = rep1.tsv_path.unwrap();
        assert_eq!(tsv1.parent().unwrap(), dir);
        let fname = tsv1.file_name().unwrap().to_str().unwrap();
        assert!(fname.contains("A_B_C_D_test"));
        assert!(fname.contains("car_CON"));
        let tsv_content = fs::read_to_string(&tsv1).unwrap();
        assert!(!tsv_content.contains("NaN") && !tsv_content.contains("inf"));

        // Restart in same second produces collision-free `_2` files with zero leftover `.tmp`.
        rec.reset_for_new_run();
        rec.set_max_samples_for_test(5);
        for i in 0..10u32 {
            let t = i as f32 * 0.02;
            session.race_time_s = t;
            rec.sample_live(&session, &sample_vehicle(t), &CarInputs::default(), 0.02);
        }
        assert_eq!(rec.sample_count(), 5, "memory cap must halt cleanly at max_samples");
        assert!(rec.cap_reached());
        let rep2 = rec.flush("Restarted").unwrap();
        let tsv2 = rep2.tsv_path.unwrap();
        assert_ne!(tsv1, tsv2);
        assert!(tsv2.file_name().unwrap().to_str().unwrap().ends_with("_2.tsv"));

        // Zero lingering temp files.
        for entry in fs::read_dir(&dir).unwrap() {
            let name = entry.unwrap().file_name().to_string_lossy().into_owned();
            assert!(!name.contains(".tmp."), "no temp file may linger: {name}");
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn audit_b_v3_penalized_rewind_truncates_on_total_time_and_prunes_post_rewind_beacons() {
        let dir = unique_test_dir("audit_b_v3");
        let mut rec = TelemetryRecorder::new(
            false,
            false,
            2,
            dir.clone(),
            TelemetryRunMetadata::default(),
        );

        let mut session = test_session_running();
        // Simulate a 10 s jump-start penalty active from t = 0 (`total_time_s = 10 + race_time_s`).
        session.penalties_s = 10.0;
        for i in 0..10u32 {
            let t = i as f32 * 0.5;
            session.race_time_s = t;
            rec.sample_live(&session, &sample_vehicle(t), &CarInputs::default(), 0.5);
            if i == 2 {
                rec.record_beacon("CFH", session.total_time_s(), false); // at total = 11.0 s (before rewind)
            }
            if i == 7 {
                rec.record_beacon("CFH", session.total_time_s(), false); // at total = 13.5 s (after rewind)
            }
        }
        assert_eq!(rec.sample_count(), 10);

        // Rewind to race_time = 2.0 s (`total_time_s = 12.0 s`): keeps samples <= 12.0 s (0..=4 => 5 samples),
        // preserves the pre-rewind CFH @ 11.0 s, and PRUNES the post-rewind CFH @ 13.5 s before appending "Rewind"!
        session.race_time_s = 2.0;
        rec.truncate_after(session.total_time_s());
        assert_eq!(
            rec.sample_count(),
            5,
            "V-3: penalized rewind passing total_time_s() must preserve samples <= 12.0 s instead of wiping run"
        );
        let names: Vec<(&str, f32)> = rec
            .beacons()
            .iter()
            .map(|b| (b.name.as_str(), b.race_time_s))
            .collect();
        assert_eq!(
            names.len(),
            2,
            "V-3: post-rewind CFH beacon must be pruned, leaving pre-rewind CFH + Rewind: {names:?}"
        );
        assert_eq!(names[0].0, "CFH");
        assert!((names[0].1 - 11.0).abs() < 1e-3);
        assert_eq!(names[1].0, "Rewind");
        assert!((names[1].1 - 12.0).abs() < 1e-3);
        assert!(rec.beacons()[0].sample_time_s <= rec.beacons()[1].sample_time_s);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn stage1b1_h1_h2_tsv_and_motec_frames_and_radian_angles() {
        let dir = unique_test_dir("stage1b1_h1_h2");
        let mut rec = TelemetryRecorder::new(
            true,
            true,
            50,
            dir.clone(),
            TelemetryRunMetadata {
                start_utc_override: Some((1_796_444_521, 0)),
                ..TelemetryRunMetadata::default()
            },
        );

        let session = test_session_running();
        let inputs = CarInputs::default();

        // Sample 0: Yaw car +90 deg around Z so car forward (-Y) points along world +X;
        // set world linear velocity (20, 0, 0) (pure forward along car -Y).
        // Retail `NGP.dll!0x100bfb00` + `0x100b6bb0`:
        // - `vecRelativeLinearVelocity` = raw world `(20, 0, 0)`
        // - `vecLinearVelocityCar` = `inv_rot * world` = `(0, -20, 0)` (raw RBR body frame, NO -x/-y flip).
        let mut v0 = sample_vehicle(0.0);
        v0.orientation_phys = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
        v0.linear_vel_phys = Vec3::new(20.0, 0.0, 0.0);
        v0.angular_vel_phys = Vec3::new(1.0, 0.0, 0.0);
        assert!(rec.sample_live(&session, &v0, &inputs, 0.02));

        // Sample 1: Pitch car nose-up +0.25 rad (`Quat::from_rotation_x(-0.25)` in RBR RH `+X left,
        // -Y forward, +Z up`); TSV & MoTeC `pitch` must emit radians (~+0.25), NOT degrees (~14.32),
        // matching `NGP.dll!0x100b6bb0` + `0x100bfb00`.
        let mut v1 = sample_vehicle(0.02);
        v1.orientation_phys = Quat::from_rotation_x(-0.25);
        v1.linear_vel_phys = Vec3::new(20.0, 0.0, 0.0);
        assert!(rec.sample_live(&session, &v1, &inputs, 0.02));

        let report = rec.flush("Finished").unwrap();
        let tsv_text = fs::read_to_string(report.tsv_path.unwrap()).unwrap();
        let lines: Vec<&str> = tsv_text.lines().collect();
        let cols: Vec<&str> = lines[0].trim_end_matches('\t').split('\t').collect();
        let r0: Vec<&str> = lines[1].trim_end_matches('\t').split('\t').collect();
        let r1: Vec<&str> = lines[2].trim_end_matches('\t').split('\t').collect();
        let col_f32 = |row: &[&str], name: &str| -> f32 {
            let idx = cols.iter().position(|&c| c == name).unwrap();
            row[idx].parse::<f32>().unwrap()
        };

        // H1: `vecRelativeLinearVelocity` is world frame `(20, 0, 0)`.
        assert!(
            (col_f32(&r0, "vecRelativeLinearVelocity.x") - 20.0).abs() < 1e-3
                && col_f32(&r0, "vecRelativeLinearVelocity.y").abs() < 1e-3,
            "H1: vecRelativeLinearVelocity must be world frame (20,0,0), got ({},{},{})",
            col_f32(&r0, "vecRelativeLinearVelocity.x"),
            col_f32(&r0, "vecRelativeLinearVelocity.y"),
            col_f32(&r0, "vecRelativeLinearVelocity.z"),
        );
        // H1: `vecLinearVelocityCar` is un-negated RBR car frame `inv_rot * (20,0,0) = (0, -20, 0)`.
        assert!(
            col_f32(&r0, "vecLinearVelocityCar.x").abs() < 1e-3
                && (col_f32(&r0, "vecLinearVelocityCar.y") - (-20.0)).abs() < 1e-3,
            "H1: vecLinearVelocityCar must be raw RBR car frame (0,-20,0), got ({},{},{})",
            col_f32(&r0, "vecLinearVelocityCar.x"),
            col_f32(&r0, "vecLinearVelocityCar.y"),
            col_f32(&r0, "vecLinearVelocityCar.z"),
        );

        // H2: TSV `pitch` must be in radians (~+0.25), not degrees (~14.32).
        let pitch_tsv = col_f32(&r1, "pitch");
        assert!(
            (pitch_tsv - 0.25).abs() < 1e-3,
            "H2: TSV pitch must be radians (~0.25), got {pitch_tsv}"
        );

        // H2: MoTeC `.ld` `pitch` channel sample 1 must also be in radians (~+0.25).
        let ld_bytes = fs::read(report.ld_path.unwrap()).unwrap();
        let mut ch_off = u32::from_le_bytes(ld_bytes[8..12].try_into().unwrap()) as usize;
        let mut pitch_ld = None;
        while ch_off != 0 {
            let next_off =
                u32::from_le_bytes(ld_bytes[ch_off + 4..ch_off + 8].try_into().unwrap()) as usize;
            let data_ptr =
                u32::from_le_bytes(ld_bytes[ch_off + 8..ch_off + 12].try_into().unwrap()) as usize;
            let name_raw = &ld_bytes[ch_off + 32..ch_off + 64];
            let name_end = name_raw.iter().position(|&b| b == 0).unwrap_or(32);
            if &name_raw[..name_end] == b"pitch" {
                let s1 = f32::from_le_bytes(
                    ld_bytes[data_ptr + 4..data_ptr + 8].try_into().unwrap(),
                );
                pitch_ld = Some(s1);
                break;
            }
            ch_off = next_off;
        }
        let pitch_ld = pitch_ld.expect("H2: MoTeC .ld must contain 'pitch' channel");
        assert!(
            (pitch_ld - 0.25).abs() < 1e-3,
            "H2: MoTeC .ld pitch must be radians (~0.25), got {pitch_ld}"
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn stage1b1_l3_inner_outer_bump_deflection_vel_not_synthesized() {
        // Retail `ngp_dll:0x100bfb00` (`0x100c0406`/`0x100c043e`) never synthesizes
        // `inner/outerBumpDeflectionVelocity` via `defl_vel.min(0)/max(0)`.
        let dir = unique_test_dir("stage1b1_l3");
        let sess = test_session_running();
        let mut rec = TelemetryRecorder::new(
            true,
            false,
            50,
            dir.clone(),
            TelemetryRunMetadata::default(),
        );
        let mut v = sample_vehicle(0.0);
        v.wheels[0].compression_vel = -2.5; // defl_vel = +2.5
        v.wheels[1].compression_vel = 1.8; // defl_vel = -1.8
        assert!(rec.sample_live(&sess, &v, &CarInputs::default(), 0.02));
        let sample = rec.samples.last().expect("recorded sample");
        assert_eq!(
            sample.wheels[0].outer_bump_deflection_vel, 0.0,
            "L3: outer_bump_deflection_vel must not be synthesized from defl_vel.max(0)"
        );
        assert_eq!(
            sample.wheels[1].inner_bump_deflection_vel, 0.0,
            "L3: inner_bump_deflection_vel must not be synthesized from defl_vel.min(0)"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn outer_r3_a4_o3_4_total_steps_counts_exact_720hz_steps_without_truncation() {
        // Exact `NGP.dll!0x1002af99..0x1002b008`, `0x100bfeb3`, `0x100ccfec`:
        // 50 samples at 50 Hz = 1.0 s = 720 steps (not truncated `50 * (720/50) = 700`), and
        // live 300 Hz `vehicle.physics_steps = 300` maps to `720` in UDP `NgpTelemetryPacket`.
        let dir = unique_test_dir("outer_r3_a4_o3_4");
        let sess = test_session_running();
        let mut rec = TelemetryRecorder::new(
            true,
            false,
            50,
            dir.clone(),
            TelemetryRunMetadata::default(),
        );
        let v = sample_vehicle(0.0);
        for _ in 0..51 {
            assert!(rec.sample_live(&sess, &v, &CarInputs::default(), 0.02));
        }
        assert_eq!(
            rec.samples[50].total_steps, 720,
            "A4-O3-4: 50 Hz sample 50 must report 720 NGP steps (got {})",
            rec.samples[50].total_steps
        );
        let mut v_live = sample_vehicle(1.0);
        v_live.physics_steps = 300;
        let pkt = crate::NgpTelemetryPacket::from_live(
            &sess,
            &v_live,
            &CarInputs::default(),
            None,
            None,
            0.02,
        );
        assert_eq!(
            pkt.total_steps, 720,
            "A4-O3-4: 300 Hz physics_steps=300 must scale to 720 Hz NGP totalSteps (got {})",
            pkt.total_steps
        );
        let _ = fs::remove_dir_all(&dir);
    }
}
