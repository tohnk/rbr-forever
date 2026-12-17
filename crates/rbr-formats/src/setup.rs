//! Authentic RBR 1.02 + NGP 7.5 Car Setup (`.lsp`) parser, range validator (`r_*.lsp`),
//! and canonical `.lsp` serializer/writer.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` (`FUN_0048de30`, `FUN_0048df80`,
//! `FUN_0048d940`, `FUN_0055ccd0`) and verified across all 110 RSF NGP 7.5 cars and 8 stock cars.

use std::fs;
use std::path::Path;

use crate::lsp::{LspBlock, LspDocument};
use crate::vfs::{CarPhysicsSource, RbrVfs};
use crate::{FormatError, Result};

/// Allowed numeric range (`min..=max` in increments of `step`) for one editable setup parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeSpec {
    pub min: f32,
    pub max: f32,
    pub step: f32,
}

impl RangeSpec {
    #[must_use]
    pub const fn new(min: f32, max: f32, step: f32) -> Self {
        Self { min, max, step }
    }

    /// Clamps `v` into `[min, max]` and snaps to the nearest `step` increment (when `step > 0`).
    #[must_use]
    pub fn clamp_and_snap(self, v: f32) -> f32 {
        if !self.min.is_finite() || !self.max.is_finite() {
            return if v.is_finite() { v } else { 0.0 };
        }
        let lo = self.min.min(self.max);
        let hi = self.min.max(self.max);
        if !v.is_finite() {
            return lo;
        }
        let clamped = v.clamp(lo, hi);
        if self.step.is_finite() && self.step > 1e-7 && hi > lo {
            let steps = ((clamped - lo) / self.step).round();
            let snapped = lo + steps * self.step;
            if snapped.is_finite() {
                snapped.clamp(lo, hi)
            } else {
                clamped
            }
        } else {
            clamped
        }
    }

    /// Clamps `v` strictly into `[min, max]` without snapping to `step` (for imported NGP setup
    /// keys such as high-speed rebound where native `0x100599d0` enforces bounds without grid snap).
    #[must_use]
    pub fn clamp_bounds(self, v: f32) -> f32 {
        if !self.min.is_finite() || !self.max.is_finite() {
            return if v.is_finite() { v } else { 0.0 };
        }
        let lo = self.min.min(self.max);
        let hi = self.min.max(self.max);
        if !v.is_finite() {
            return lo;
        }
        v.clamp(lo, hi)
    }

    /// Returns `true` when this parameter is fixed/non-editable (`min == max` or `step <= 0`).
    #[must_use]
    pub fn is_locked(self) -> bool {
        !self.min.is_finite()
            || !self.max.is_finite()
            || (self.max - self.min).abs() <= 1e-7
            || (self.step.is_finite() && self.step <= 1e-7)
    }

    /// Steps `v` by `delta_steps` using exact retail slider rules (`RBR!0x0054ee80`/`0x0054ef80`):
    /// no-op when `min == max` or `step <= 0`, otherwise adds `delta_steps * step` and clamps to `[min, max]`.
    #[must_use]
    pub fn step_retail(self, v: f32, delta_steps: i32) -> f32 {
        if self.is_locked() || delta_steps == 0 {
            return self.clamp_bounds(v);
        }
        let base = if v.is_finite() { v } else { self.min };
        let stepped = (f64::from(base) + f64::from(delta_steps) * f64::from(self.step)) as f32;
        let clamped = self.clamp_bounds(stepped);
        let eps = (self.step.abs() * 1e-4).max(1e-7);
        let lo = self.min.min(self.max);
        let hi = self.min.max(self.max);
        if (clamped - lo).abs() <= eps {
            lo
        } else if (clamped - hi).abs() <= eps {
            hi
        } else if lo <= 0.0 && hi >= 0.0 && clamped.abs() <= eps {
            0.0
        } else {
            clamped
        }
    }

    /// Steps `v` by `delta_steps` (`+1` / `-1` / etc.), clamping and snapping within bounds.
    #[must_use]
    pub fn nudge(self, v: f32, delta_steps: i32) -> f32 {
        let step = if self.step.is_finite() && self.step > 1e-7 {
            self.step
        } else if self.min.is_finite() && self.max.is_finite() {
            ((self.max - self.min).abs() * 0.05).max(1e-4)
        } else {
            1e-4
        };
        let base = if v.is_finite() { v } else { self.min };
        self.clamp_and_snap(base + delta_steps as f32 * step)
    }
}

/// Retail decimal precision (`RBR!0x0055036f..0x005504d2`) derived strictly from `step * unit_scale`.
///
/// Note: in `RBR!0x0055036f`, `s = 0.0 < 1e-5` selects `6` decimals (`"%.6f"`), NOT `0`, so fixed
/// fractional parameters (`step == 0`, e.g. `0.3 m/s`, `1191.8 mm`, `-0.86 deg`) are never truncated.
#[must_use]
pub fn retail_setup_decimals(step: f32, unit_scale: f32) -> usize {
    let s = (step * unit_scale).abs();
    if !s.is_finite() {
        0
    } else if s < 1e-5 {
        6
    } else if s < 1e-4 {
        5
    } else if s < 1e-3 {
        4
    } else if s < 1e-2 {
        3
    } else if s < 0.1 {
        2
    } else if s < 0.999_99 {
        1
    } else {
        0
    }
}

/// Formats a setup value using exact `CCarSetupTweakerUI<CReal>::FormatValue` (`RBR!0x00550350`)
/// unit scaling (`0x00744060`), suffix (`0x007cf438`), and step-driven decimal precision.
#[must_use]
pub fn format_retail_setup_value(raw: f32, step: f32, unit_scale: f32, suffix: &str) -> String {
    let scaled = if raw.is_finite() {
        raw * unit_scale
    } else {
        0.0
    };
    let fixed_zero_step = !step.is_finite() || step.abs() <= 1e-7;
    let decimals = if fixed_zero_step {
        if scaled.abs() >= 100.0 {
            3
        } else if scaled.abs() >= 1.0 {
            4
        } else {
            6
        }
    } else {
        retail_setup_decimals(step, unit_scale)
    };
    let clean = if scaled.abs() < 0.5 * 10.0_f32.powi(-(decimals as i32)) {
        0.0
    } else {
        scaled
    };
    let mut num = format!("{clean:.prec$}", prec = decimals);
    // When `step <= 0` (`RBR!0x0055036f` `"%.6f"` branch), trim redundant trailing zeros so fixed
    // fractional bounds like `0.3 m/s` or `1191.8 mm` render cleanly without truncating to integer.
    if fixed_zero_step && num.contains('.') {
        while num.ends_with('0') {
            num.pop();
        }
        if num.ends_with('.') {
            num.pop();
        }
    }
    if suffix.is_empty() {
        num
    } else {
        format!("{num}{suffix}")
    }
}

/// Per-corner suspension, alignment, and tyre pressure ranges parsed from `r_{tarmac,gravel,snow}.lsp`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerRanges {
    pub spring_length: RangeSpec,
    pub spring_stiffness: RangeSpec,
    pub helper_spring_length: RangeSpec,
    pub helper_spring_stiffness: RangeSpec,
    pub damping_bump: RangeSpec,
    pub damping_rebound: RangeSpec,
    pub damping_bump_high_speed: RangeSpec,
    pub bump_high_speed_break: RangeSpec,
    pub steering_rod_length: RangeSpec,
    pub wheel_axis_inclination: RangeSpec,
    pub strut_platform_height: RangeSpec,
    pub top_mount_slots: u32,
    pub tyre_pressure: RangeSpec,
}

impl Default for CornerRanges {
    fn default() -> Self {
        Self {
            spring_length: RangeSpec::new(0.10, 0.50, 0.005),
            spring_stiffness: RangeSpec::new(15_000.0, 120_000.0, 500.0),
            helper_spring_length: RangeSpec::new(0.0, 0.30, 0.005),
            helper_spring_stiffness: RangeSpec::new(0.0, 100_000.0, 500.0),
            damping_bump: RangeSpec::new(500.0, 20_000.0, 100.0),
            damping_rebound: RangeSpec::new(500.0, 20_000.0, 100.0),
            damping_bump_high_speed: RangeSpec::new(0.0, 20_000.0, 100.0),
            bump_high_speed_break: RangeSpec::new(0.0, 1.0, 0.01),
            steering_rod_length: RangeSpec::new(0.30, 0.55, 0.0005),
            wheel_axis_inclination: RangeSpec::new(-0.20, 0.05, 0.001),
            strut_platform_height: RangeSpec::new(0.0, 0.08, 0.001),
            top_mount_slots: 7,
            tyre_pressure: RangeSpec::new(150_000.0, 350_000.0, 1_000.0),
        }
    }
}

/// Complete set of legal garage bounds parsed from a car's `r_{tarmac,gravel,snow}.lsp`.
#[derive(Debug, Clone)]
pub struct CarSetupRanges {
    pub surface: String,
    pub max_steering_lock: RangeSpec,
    pub front_roll_bar: RangeSpec,
    pub rear_roll_bar: RangeSpec,
    pub front_brake_pressure: RangeSpec,
    pub rear_brake_pressure: RangeSpec,
    pub handbrake_pct: RangeSpec,
    pub center_diff_torque: RangeSpec,
    pub front_diff_torque: RangeSpec,
    pub rear_diff_torque: RangeSpec,
    /// NGP 7.5 `DriveOptions -> Features_NGP` bitmask (`NGP.dll!0x10048430`, `0x10023390`, `0x100d7520`).
    pub drive_features_ngp: u32,
    /// True when `r_*.lsp` declared NGP option metadata (`Features_NGP`, `*DiffMapLockPct*_NGP`, or `BumpStop*_NGP`).
    pub has_ngp_options: bool,
    /// NGP 7.5 diff lock map bounds (`*DiffMapLockPct{Min,Max}_NGP / 100.0`, `NGP.dll!0x1005d0d0`).
    pub center_diff_lock_min: f32,
    pub center_diff_lock_max: f32,
    pub front_diff_lock_min: f32,
    pub front_diff_lock_max: f32,
    pub rear_diff_lock_min: f32,
    pub rear_diff_lock_max: f32,
    /// `ControlOptions` diff-map lock/speed ranges and handbrake/LFB thresholds (`RBR!0x00551610`, `0x00550750`).
    pub diff_map_lock: RangeSpec,
    pub diff_map_speed: RangeSpec,
    pub center_diff_handbrake_release: RangeSpec,
    pub left_foot_brake_threshold: RangeSpec,
    pub bumpstop_stiffness_front: RangeSpec,
    pub bumpstop_damping_bump_front: RangeSpec,
    pub bumpstop_damping_rebound_front: RangeSpec,
    pub bumpstop_stiffness_rear: RangeSpec,
    pub bumpstop_damping_bump_rear: RangeSpec,
    pub bumpstop_damping_rebound_rear: RangeSpec,
    pub gear_count: u32,
    /// Legal `(min, max)` slot indices for `FinalDriveId` from `FinalDriveOptions{Min,Max}`.
    pub final_drive_options: (u32, u32),
    /// Legal `(min, max)` slot indices for `DropGearId` from `DropGearOptions{Min,Max}`.
    pub drop_gear_options: (u32, u32),
    /// Discrete `GearList00..31` ratios (`Gear / Pinion`, `RBR!0x00546f70`).
    pub gear_list_ratios: Vec<f32>,
    /// `[LF, RF, LB, RB]`.
    pub corners: [CornerRanges; 4],
}

impl Default for CarSetupRanges {
    fn default() -> Self {
        Self {
            surface: "gravel".to_string(),
            max_steering_lock: RangeSpec::new(0.55, 1.0, 0.01),
            front_roll_bar: RangeSpec::new(0.0, 50_000.0, 200.0),
            rear_roll_bar: RangeSpec::new(0.0, 50_000.0, 200.0),
            front_brake_pressure: RangeSpec::new(0.0, 9_000_000.0, 10_000.0),
            rear_brake_pressure: RangeSpec::new(0.0, 9_000_000.0, 10_000.0),
            handbrake_pct: RangeSpec::new(0.0, 1.0, 0.01),
            center_diff_torque: RangeSpec::new(0.0, 6_000.0, 10.0),
            front_diff_torque: RangeSpec::new(0.0, 500.0, 10.0),
            rear_diff_torque: RangeSpec::new(0.0, 500.0, 10.0),
            drive_features_ngp: 0,
            has_ngp_options: false,
            center_diff_lock_min: 0.0,
            center_diff_lock_max: 1.0,
            front_diff_lock_min: 0.0,
            front_diff_lock_max: 1.0,
            rear_diff_lock_min: 0.0,
            rear_diff_lock_max: 1.0,
            diff_map_lock: RangeSpec::new(0.0, 1.0, 0.05),
            diff_map_speed: RangeSpec::new(0.0, 70.0, 0.555_555_6),
            center_diff_handbrake_release: RangeSpec::new(0.0, 1.0, 0.05),
            left_foot_brake_threshold: RangeSpec::new(0.0, 1.0, 0.05),
            bumpstop_stiffness_front: RangeSpec::new(50_000.0, 600_000.0, 5_000.0),
            bumpstop_damping_bump_front: RangeSpec::new(2_000.0, 60_000.0, 500.0),
            bumpstop_damping_rebound_front: RangeSpec::new(2_000.0, 60_000.0, 500.0),
            bumpstop_stiffness_rear: RangeSpec::new(50_000.0, 600_000.0, 5_000.0),
            bumpstop_damping_bump_rear: RangeSpec::new(2_000.0, 60_000.0, 500.0),
            bumpstop_damping_rebound_rear: RangeSpec::new(2_000.0, 60_000.0, 500.0),
            gear_count: 8,
            final_drive_options: (0, u32::MAX),
            drop_gear_options: (0, u32::MAX),
            gear_list_ratios: Vec::new(),
            corners: [CornerRanges::default(); 4],
        }
    }
}

impl CarSetupRanges {
    /// Zeroed options baseline matching NGP zero-before-parse hooks (`NGP!0x10042570`, `0x100499f0`,
    /// `0x1005de60`, `0x1005c870`, `0x10011da0`) so omitted `r_*.lsp` keys stay locked at `0..0`.
    #[must_use]
    pub fn zeroed(surface: &str) -> Self {
        let z = RangeSpec::new(0.0, 0.0, 0.0);
        let zc = CornerRanges {
            spring_length: z,
            spring_stiffness: z,
            helper_spring_length: z,
            helper_spring_stiffness: z,
            damping_bump: z,
            damping_rebound: z,
            damping_bump_high_speed: z,
            bump_high_speed_break: z,
            steering_rod_length: z,
            wheel_axis_inclination: z,
            strut_platform_height: z,
            top_mount_slots: 1,
            tyre_pressure: z,
        };
        Self {
            surface: surface.to_string(),
            max_steering_lock: z,
            front_roll_bar: z,
            rear_roll_bar: z,
            front_brake_pressure: z,
            rear_brake_pressure: z,
            // Hardcoded `0.0..=1.0 step 0.01` in `NGP!0x100de400`.
            handbrake_pct: RangeSpec::new(0.0, 1.0, 0.01),
            center_diff_torque: z,
            front_diff_torque: z,
            rear_diff_torque: z,
            drive_features_ngp: 0,
            has_ngp_options: false,
            center_diff_lock_min: 0.0,
            center_diff_lock_max: 0.0,
            front_diff_lock_min: 0.0,
            front_diff_lock_max: 0.0,
            rear_diff_lock_min: 0.0,
            rear_diff_lock_max: 0.0,
            diff_map_lock: z,
            diff_map_speed: z,
            center_diff_handbrake_release: z,
            left_foot_brake_threshold: z,
            bumpstop_stiffness_front: z,
            bumpstop_damping_bump_front: z,
            bumpstop_damping_rebound_front: z,
            bumpstop_stiffness_rear: z,
            bumpstop_damping_bump_rear: z,
            bumpstop_damping_rebound_rear: z,
            gear_count: 8,
            final_drive_options: (0, u32::MAX),
            drop_gear_options: (0, u32::MAX),
            gear_list_ratios: Vec::new(),
            corners: [zc; 4],
        }
    }

    /// Parses a car's `r_{tarmac,gravel,snow}.lsp` range specification.
    ///
    /// Uses NGP zero-before-parse semantics (`NGP!0x10042570/0x100499f0/0x1005de60/0x1005c870`)
    /// so omitted option keys default to `0..0` (locked) rather than leaking fallback ranges.
    ///
    /// Provenance: rbr_sse_non4gb:0x0048df80, ngp_dll:0x10042570, ngp_dll:0x100499f0, ngp_dll:0x1005de60
    pub fn from_lsp(doc: &LspDocument, surface: &str) -> Result<Self> {
        let root = doc.root_block().ok_or_else(|| FormatError::InvalidData {
            context: "r_*.lsp",
            detail: "missing root block in range .lsp".to_string(),
        })?;
        let zero = RangeSpec::new(0.0, 0.0, 0.0);
        let mut ranges = Self::zeroed(surface);

        if let Some(car) = root.sub_block("CarOptions") {
            ranges.max_steering_lock = read_range(car, "MaxSteeringLockRange", zero);
            ranges.front_roll_bar = read_range(car, "FrontRollBarStiffness", zero);
            ranges.rear_roll_bar = read_range(car, "RearRollBarStiffness", zero);
        }

        if let Some(ctrl) = root.sub_block("ControlOptions") {
            ranges.diff_map_lock = read_range(ctrl, "DiffMapLockRange", zero);
            ranges.diff_map_speed = read_range(ctrl, "DiffMapSpeedRange", zero);
            ranges.center_diff_handbrake_release =
                read_range(ctrl, "CenterDiffHandbrakeReleaseRange", zero);
            ranges.left_foot_brake_threshold =
                read_range(ctrl, "LeftFootBrakeThresholdRange", zero);
        }

        let mut has_any_ngp_lock_pct = false;
        if let Some(drv) = root.sub_block("DriveOptions") {
            if let Some(feat) = drv.field_f64("Features_NGP").filter(|v| v.is_finite()) {
                ranges.drive_features_ngp = feat.clamp(0.0, f64::from(u32::MAX)) as u32;
                ranges.has_ngp_options = true;
            }
            if let Some(g) = drv.field_i64("Gears") {
                ranges.gear_count = g.clamp(4, 8) as u32;
            }
            let read_opt_pair = |min_key: &str, max_key: &str| -> (u32, u32) {
                match (drv.field_i64(min_key), drv.field_i64(max_key)) {
                    (Some(lo), Some(hi)) => {
                        let a = saturating_u32(lo);
                        let b = saturating_u32(hi);
                        (a.min(b), a.max(b))
                    }
                    (Some(lo), None) => {
                        let a = saturating_u32(lo);
                        (a, a)
                    }
                    (None, Some(hi)) => (0, saturating_u32(hi)),
                    (None, None) => (0, u32::MAX),
                }
            };
            ranges.final_drive_options =
                read_opt_pair("FinalDriveOptionsMin", "FinalDriveOptionsMax");
            ranges.drop_gear_options = read_opt_pair("DropGearOptionsMin", "DropGearOptionsMax");
            ranges.front_brake_pressure = read_range(drv, "FrontBrakePressure", zero);
            ranges.rear_brake_pressure = read_range(drv, "RearBrakePressure", zero);
            ranges.center_diff_torque = read_range(drv, "CenterDiffTorque", zero);
            ranges.front_diff_torque = read_range(drv, "FrontDiffTorque", zero);
            ranges.rear_diff_torque = read_range(drv, "RearDiffTorque", zero);

            // Discrete `GearList00..31` ratio table (`RBR!0x00546f70`: `Pinion != 0 ? Gear/Pinion : 0`).
            let mut gear_ratios = Vec::with_capacity(32);
            let mut has_gear_list = false;
            for i in 0..32 {
                let p = drv.field_f64(&format!("GearList{i:02}Pinion")).and_then(finite_f32);
                let g = drv.field_f64(&format!("GearList{i:02}Gear")).and_then(finite_f32);
                if p.is_some() || g.is_some() {
                    has_gear_list = true;
                }
                let ratio = match (p, g) {
                    (Some(pinion), Some(gear)) if pinion.abs() > 1e-6 => gear / pinion,
                    _ => 0.0,
                };
                gear_ratios.push(ratio);
            }
            if has_gear_list {
                ranges.gear_list_ratios = gear_ratios;
            }

            let mut read_lock_bounds = |prefix: &str| -> (f32, f32) {
                let lo_raw = drv
                    .field_f64(&format!("{prefix}DiffMapLockPctMin_NGP"))
                    .and_then(finite_f32);
                let hi_raw = drv
                    .field_f64(&format!("{prefix}DiffMapLockPctMax_NGP"))
                    .and_then(finite_f32);
                if lo_raw.is_some() || hi_raw.is_some() {
                    has_any_ngp_lock_pct = true;
                    ranges.has_ngp_options = true;
                }
                let lo = lo_raw.map_or(0.0, |v| (v * 0.01).clamp(0.0, 1.0));
                let hi = hi_raw.map_or(0.0, |v| {
                    let frac = if (v - 100.0).abs() <= 1e-4 { 1.0 } else { v * 0.01 };
                    frac.clamp(lo, 1.0)
                });
                (lo.min(hi), hi)
            };
            (ranges.center_diff_lock_min, ranges.center_diff_lock_max) = read_lock_bounds("Center");
            (ranges.front_diff_lock_min, ranges.front_diff_lock_max) = read_lock_bounds("Front");
            (ranges.rear_diff_lock_min, ranges.rear_diff_lock_max) = read_lock_bounds("Rear");
            // NGP 7.5 per-axle bumpstop bounds (`NGP.dll!0x10059d61–0x10059dc1`):
            let bs_stiff = read_range_suffixed(drv, "BumpStopStiffness", "_NGP", zero);
            let bs_damp = read_range_suffixed(drv, "BumpStopDamping", "_NGP", zero);
            if bs_stiff.max > 0.0 || bs_damp.max > 0.0 {
                ranges.has_ngp_options = true;
            }
            ranges.bumpstop_stiffness_front = bs_stiff;
            ranges.bumpstop_stiffness_rear = bs_stiff;
            ranges.bumpstop_damping_bump_front = bs_damp;
            ranges.bumpstop_damping_rebound_front = bs_damp;
            ranges.bumpstop_damping_bump_rear = bs_damp;
            ranges.bumpstop_damping_rebound_rear = bs_damp;
        }
        // Vanilla RBR (`Features_NGP == 0` and no `*DiffMapLockPct*_NGP`, `NGP!0x100452a2`):
        // inherit diff-map lock bounds from `ControlOptions.DiffMapLockRange`.
        if ranges.drive_features_ngp == 0 && !has_any_ngp_lock_pct {
            let lo = ranges.diff_map_lock.min.clamp(0.0, 1.0);
            let hi = ranges.diff_map_lock.max.clamp(lo, 1.0);
            ranges.center_diff_lock_min = lo;
            ranges.center_diff_lock_max = hi;
            ranges.front_diff_lock_min = lo;
            ranges.front_diff_lock_max = hi;
            ranges.rear_diff_lock_min = lo;
            ranges.rear_diff_lock_max = hi;
        }

        let suffixes = ["LF", "RF", "LB", "RB"];
        for (i, suf) in suffixes.iter().enumerate() {
            let mut c = ranges.corners[i];
            if let Some(sd) = root.sub_block(&format!("SpringDamperOptions{suf}")) {
                c.spring_length = read_range(sd, "SpringLength", zero);
                c.spring_stiffness = read_range(sd, "SpringStiffness", zero);
                c.helper_spring_length = read_range(sd, "HelperSpringLength", zero);
                c.helper_spring_stiffness = read_range(sd, "HelperSpringStiffness", zero);
                c.damping_bump = read_range_any(sd, &["DampBump", "DampingBump"], zero);
                c.damping_rebound = read_range_any(sd, &["DampRebound", "DampingRebound"], zero);
                c.damping_bump_high_speed = read_range_any(
                    sd,
                    &["DampBumpHiSpeed", "DampingBumpHighSpeed"],
                    zero,
                );
                c.bump_high_speed_break = read_range(sd, "DampSpeedBrake", zero);
            }
            if let Some(wh) = root.sub_block(&format!("WheelOptions{suf}")) {
                if let Some(n) = wh.field_i64("nTopMountPositions") {
                    // `nTopMountPositions` is the maximum zero-based slot index (`0` = 1 slot,
                    // `7` = 8 slots, matching `WheelConfig::top_mount_slots: [Vec3; 8]`).
                    c.top_mount_slots = (n.clamp(0, 7) + 1) as u32;
                }
                c.steering_rod_length = read_range(wh, "SteeringRod", zero);
                c.wheel_axis_inclination = read_range(wh, "WheelAxisIncl", zero);
                c.strut_platform_height = read_range(wh, "PlatformHeight", zero);
            }
            if let Some(ty) = root.sub_block(&format!("TyreOptions{suf}")) {
                c.tyre_pressure = read_range(ty, "Pressure", zero);
            }
            ranges.corners[i] = c;
        }

        Ok(ranges)
    }

    /// Loads `r_<surface>.lsp` from a car physics source (`Physics/<car>/` or `physics.rbz`).
    pub fn load_for_car(src: &CarPhysicsSource, vfs: &RbrVfs, surface: &str) -> Result<Self> {
        let filename = format!("r_{surface}.lsp");
        let bytes = src.read_file(vfs, &filename)?;
        let doc = LspDocument::parse_bytes(&bytes)?;
        Self::from_lsp(&doc, surface)
    }

    /// Decoded NGP drivetrain nibble (`NGP!0x100484c0`): `0`=legacy, `4`=FWD, `5`=RWD, `6`=AWD 50:50, `7`=AWD split.
    #[must_use]
    pub const fn drivetrain_type_ngp(&self) -> u8 {
        (self.drive_features_ngp & 0xF) as u8
    }

    /// Decoded NGP diff type nibble (`NGP!0x10048430` + `0x10044e60` legacy fallback) for
    /// `diff_idx`: `0 = Center`, `1 = Front`, `2 = Rear`.
    /// Returns `0=None, 1=Active, 2=Open, 3=Spool, 4=Mechanical, 5=Viscous`.
    #[must_use]
    pub fn diff_type_ngp(&self, diff_idx: usize) -> u8 {
        let feat = self.drive_features_ngp;
        if feat > 0 {
            let dt = feat & 0xF;
            if dt == 1 {
                return 1;
            }
            if dt == 3 {
                return if diff_idx == 1 { 1 } else { 0 };
            }
            return match diff_idx {
                0 => ((feat >> 4) & 0xF) as u8,
                1 => ((feat >> 8) & 0xF) as u8,
                2 => ((feat >> 12) & 0xF) as u8,
                _ => 0,
            };
        }
        if self.has_ngp_options {
            let hi = match diff_idx {
                0 => self.center_diff_lock_max,
                1 => self.front_diff_lock_max,
                2 => self.rear_diff_lock_max,
                _ => 0.0,
            };
            if hi <= 0.0 {
                2
            } else if hi < 0.999_9 {
                4
            } else {
                1
            }
        } else {
            // Stock RBR car without `Features_NGP`: active diffs (MG ZR FWD gated by `car_slot == 2`).
            1
        }
    }

    /// Human-readable label for a decoded NGP diff type nibble (`0..=5`).
    #[must_use]
    pub const fn diff_type_label(diff_type: u8) -> &'static str {
        match diff_type {
            1 => "ACTIVE",
            2 => "OPEN",
            3 => "SPOOL",
            4 => "MECHANICAL",
            5 => "VISCOUS",
            _ => "NONE",
        }
    }

    /// True when NGP `DampersEnhanced` (4-way dampers) replaces vanilla `CDampersPage` (`NGP!0x10023390`).
    #[must_use]
    pub const fn has_dampers_enhanced(&self) -> bool {
        (self.drive_features_ngp & 0x10000) != 0
    }

    /// True when NGP `BumpStopSettings` submenu is enabled (all 6 `BumpStop*` keys `> 0`, `NGP!0x10023390`).
    #[must_use]
    pub fn has_bumpstop_settings(&self) -> bool {
        self.bumpstop_stiffness_front.min > 0.0
            && self.bumpstop_stiffness_front.max >= self.bumpstop_stiffness_front.min
            && self.bumpstop_stiffness_front.step > 0.0
            && self.bumpstop_damping_bump_front.min > 0.0
            && self.bumpstop_damping_bump_front.max >= self.bumpstop_damping_bump_front.min
            && self.bumpstop_damping_bump_front.step > 0.0
    }

    /// True when NGP `ProgressiveBumpStops` toggle is enabled (`NGP!0x100d7520`: `Features_NGP & 0x20000`).
    #[must_use]
    pub const fn has_progressive_bumpstops(&self) -> bool {
        (self.drive_features_ngp & 0x20000) != 0
    }

    /// Retail `CGearsPage` drop-gear option label (`RBR!0x005505b0`: `G_SHORT`/`G_MEDIUM`/`G_LONG`).
    #[must_use]
    pub fn drop_gear_label(&self, drop_gear_id: u32) -> &'static str {
        let idx = drop_gear_id.saturating_sub(self.drop_gear_options.0);
        match idx {
            0 => "SHORT",
            1 => "MEDIUM",
            2 => "LONG",
            _ => "CUSTOM",
        }
    }

    /// Exact `NGP!0x10044e60` + `RBR!0x00556b30` per-cell range `(min, max, step)` for
    /// `CDifferentialMapPage`:
    /// - `mode`: `0 = Center`, `1 = Center L.Foot`, `2 = Front`, `3 = Rear`
    /// - `col`: `0 = Throttle`, `1 = Brake`, `2 = Speed (m/s)`, `3 = Speed Lock`
    /// - `row`: `0..=10` (`P0..P100`)
    /// - `stock_fwd_slot2`: `true` for stock MG ZR S1600 (`car_slot == 2`, `RBR!0x00556b30`)
    #[must_use]
    pub fn diff_map_cell_range(
        &self,
        mode: usize,
        col: usize,
        row: usize,
        stock_fwd_slot2: bool,
    ) -> RangeSpec {
        let locked = RangeSpec::new(0.0, 0.0, 0.0);
        if mode > 3 || col > 3 || row > 10 {
            return locked;
        }
        // Vanilla MG ZR S1600 FWD (`RBR!0x00556b30`): only Front diff map is active.
        if !self.has_ngp_options && self.drive_features_ngp == 0 {
            if stock_fwd_slot2 && mode != 2 {
                return locked;
            }
            return if col == 2 {
                self.diff_map_speed
            } else {
                self.diff_map_lock
            };
        }

        let (diff_type, lo, hi) = match mode {
            0 => (
                self.diff_type_ngp(0),
                self.center_diff_lock_min,
                self.center_diff_lock_max,
            ),
            1 => {
                let lfb_disabled = self.left_foot_brake_threshold.min <= 0.0
                    && self.left_foot_brake_threshold.max <= 0.0;
                let center_t = self.diff_type_ngp(0);
                let dt = if lfb_disabled {
                    0
                } else if center_t == 1 {
                    1
                } else {
                    2
                };
                (dt, self.center_diff_lock_min, self.center_diff_lock_max)
            }
            2 => (
                self.diff_type_ngp(1),
                self.front_diff_lock_min,
                self.front_diff_lock_max,
            ),
            3 => (
                self.diff_type_ngp(2),
                self.rear_diff_lock_min,
                self.rear_diff_lock_max,
            ),
            _ => (0, 0.0, 0.0),
        };

        // Col 2 (`Speed`) uses `ControlOptions.DiffMapSpeedRange` (`NGP!0x10044e60`), locked when
        // non-Active or disabled mode so users aren't confused by unused speed knots.
        if col == 2 {
            return if diff_type == 1 {
                self.diff_map_speed
            } else {
                locked
            };
        }

        // Col 3 (`SpeedMapFactor`) is Active-only (`diff_type == 1`).
        if col == 3 && diff_type != 1 {
            return locked;
        }

        // Non-Active diffs expose at most row 0, and never `LFCenter`.
        if diff_type != 1 && (row > 0 || mode == 1) {
            return locked;
        }

        // Open (`2`), None (`0`), and Spool (`3`) expose no lock editing.
        if matches!(diff_type, 0 | 2 | 3) {
            return locked;
        }

        // Viscous (`5`): ONLY Throttle `P0` (`col == 0, row == 0`) is editable; Brake `P0` locked to 0.
        if diff_type == 5 && col != 0 {
            return locked;
        }

        let lo_c = lo.clamp(0.0, 1.0);
        let hi_c = hi.clamp(lo_c, 1.0);
        if (hi_c - lo_c).abs() <= 1e-7 {
            RangeSpec::new(lo_c, hi_c, 0.0)
        } else {
            RangeSpec::new(lo_c, hi_c, self.diff_map_lock.step)
        }
    }
}

fn finite_f32(v: f64) -> Option<f32> {
    let f = v as f32;
    f.is_finite().then_some(f)
}

fn saturating_u32(v: i64) -> u32 {
    v.clamp(0, i64::from(u32::MAX)) as u32
}

fn read_range(blk: LspBlock<'_>, stem: &str, fallback: RangeSpec) -> RangeSpec {
    read_range_suffixed(blk, stem, "", fallback)
}

fn read_range_any(blk: LspBlock<'_>, stems: &[&str], fallback: RangeSpec) -> RangeSpec {
    for &stem in stems {
        if blk.field_f64(&format!("{stem}Min")).is_some()
            || blk.field_f64(&format!("{stem}Max")).is_some()
        {
            return read_range_suffixed(blk, stem, "", fallback);
        }
    }
    fallback
}

fn union_range(a: RangeSpec, b: RangeSpec) -> RangeSpec {
    let a_lo = a.min.min(a.max);
    let a_hi = a.min.max(a.max);
    let b_lo = b.min.min(b.max);
    let b_hi = b.min.max(b.max);
    let step = if a.step > 0.0 { a.step } else { b.step };
    RangeSpec::new(a_lo.min(b_lo), a_hi.max(b_hi), step)
}

fn read_range_suffixed(
    blk: LspBlock<'_>,
    stem: &str,
    suffix: &str,
    fallback: RangeSpec,
) -> RangeSpec {
    let min = blk
        .field_f64(&format!("{stem}Min{suffix}"))
        .and_then(finite_f32)
        .unwrap_or(fallback.min);
    let max = blk
        .field_f64(&format!("{stem}Max{suffix}"))
        .and_then(finite_f32)
        .unwrap_or(fallback.max);
    let step = blk
        .field_f64(&format!("{stem}Step{suffix}"))
        .and_then(finite_f32)
        .filter(|&s| s >= 0.0)
        .unwrap_or(fallback.step);
    RangeSpec { min, max, step }
}

/// Per-corner suspension, alignment, and tyre setup values inside `(("CarSetup" ...))`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerSetup {
    pub spring_length: f32,
    pub spring_stiffness: f32,
    pub helper_spring_min_length: f32,
    pub helper_spring_length: f32,
    pub helper_spring_stiffness: f32,
    pub damping_bump: f32,
    pub damping_rebound: f32,
    pub bump_high_speed_break: f32,
    pub damping_bump_high_speed: f32,
    pub top_mount_slot: u32,
    pub steering_rod_length: f32,
    pub strut_platform_height: f32,
    pub wheel_axis_inclination: f32,
    pub tyre_pressure_pa: f32,
}

impl Default for CornerSetup {
    fn default() -> Self {
        Self {
            spring_length: 0.30,
            spring_stiffness: 38_000.0,
            helper_spring_min_length: 0.025,
            helper_spring_length: 0.065,
            helper_spring_stiffness: 25_000.0,
            damping_bump: 4_500.0,
            damping_rebound: 4_000.0,
            bump_high_speed_break: 0.30,
            damping_bump_high_speed: 3_500.0,
            top_mount_slot: 3,
            steering_rod_length: 0.40,
            strut_platform_height: 0.025,
            wheel_axis_inclination: -0.05,
            tyre_pressure_pa: 220_000.0,
        }
    }
}

/// Tracks which per-corner fields were explicitly present when parsed from `.lsp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CornerSetupPresence {
    pub spring_length: bool,
    pub spring_stiffness: bool,
    pub helper_spring_min_length: bool,
    pub helper_spring_length: bool,
    pub helper_spring_stiffness: bool,
    pub damping_bump: bool,
    pub damping_rebound: bool,
    pub bump_high_speed_break: bool,
    pub damping_bump_high_speed: bool,
    pub top_mount_slot: bool,
    pub steering_rod_length: bool,
    pub strut_platform_height: bool,
    pub wheel_axis_inclination: bool,
    pub tyre_pressure_pa: bool,
}

impl Default for CornerSetupPresence {
    fn default() -> Self {
        Self::all()
    }
}

impl CornerSetupPresence {
    #[must_use]
    pub const fn all() -> Self {
        Self {
            spring_length: true,
            spring_stiffness: true,
            helper_spring_min_length: true,
            helper_spring_length: true,
            helper_spring_stiffness: true,
            damping_bump: true,
            damping_rebound: true,
            bump_high_speed_break: true,
            damping_bump_high_speed: true,
            top_mount_slot: true,
            steering_rod_length: true,
            strut_platform_height: true,
            wheel_axis_inclination: true,
            tyre_pressure_pa: true,
        }
    }

    #[must_use]
    pub const fn none() -> Self {
        Self {
            spring_length: false,
            spring_stiffness: false,
            helper_spring_min_length: false,
            helper_spring_length: false,
            helper_spring_stiffness: false,
            damping_bump: false,
            damping_rebound: false,
            bump_high_speed_break: false,
            damping_bump_high_speed: false,
            top_mount_slot: false,
            steering_rod_length: false,
            strut_platform_height: false,
            wheel_axis_inclination: false,
            tyre_pressure_pa: false,
        }
    }
}

/// Tracks which fields were explicitly present in a `.lsp` setup document parsed via
/// [`CarSetupDoc::from_lsp`], allowing sparse setup imports to inherit omitted parameters from the
/// car's `common.lsp` / `<surface>.lsp` defaults without conflating omission with explicit zero.
///
/// Defaults to all fields present (`true`) for programmatic construction and serialized setups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CarSetupPresence {
    pub max_steering_lock: bool,
    pub front_roll_bar_stiffness: bool,
    pub rear_roll_bar_stiffness: bool,
    pub front_diff_max_torque: bool,
    pub center_diff_max_torque: bool,
    pub rear_diff_max_torque: bool,
    pub max_brake_pressure_front: bool,
    pub max_brake_pressure_rear: bool,
    pub handbrake_pct_ngp: bool,
    pub gear_ids: [bool; 8],
    pub final_drive_id: bool,
    pub drop_gear_id: bool,
    pub engine_features_ngp: bool,
    pub has_vcu_block: bool,
    pub center_diff_handbrake_release: bool,
    pub left_foot_brake_threshold: bool,
    /// `true` when `from_lsp` parsed a front/rear NGP bumpstop section without a complete
    /// all-positive 3-key triplet (missing keys or any value `<= 0.0`); cold-load rules
    /// (`NGP.dll!0x100599d0`) ignore invalid/incomplete file triplets and use car defaults rather
    /// than retaining a previous setup's bumpstops. Cleared by interactive Garage edits.
    pub front_bumpstop_file_invalid: bool,
    pub rear_bumpstop_file_invalid: bool,
    pub corners: [CornerSetupPresence; 4],
}

impl Default for CarSetupPresence {
    fn default() -> Self {
        Self::all()
    }
}

impl CarSetupPresence {
    #[must_use]
    pub const fn all() -> Self {
        Self {
            max_steering_lock: true,
            front_roll_bar_stiffness: true,
            rear_roll_bar_stiffness: true,
            front_diff_max_torque: true,
            center_diff_max_torque: true,
            rear_diff_max_torque: true,
            max_brake_pressure_front: true,
            max_brake_pressure_rear: true,
            handbrake_pct_ngp: true,
            gear_ids: [true; 8],
            final_drive_id: true,
            drop_gear_id: true,
            engine_features_ngp: true,
            has_vcu_block: true,
            center_diff_handbrake_release: true,
            left_foot_brake_threshold: true,
            front_bumpstop_file_invalid: false,
            rear_bumpstop_file_invalid: false,
            corners: [CornerSetupPresence::all(); 4],
        }
    }

    #[must_use]
    pub const fn none() -> Self {
        Self {
            max_steering_lock: false,
            front_roll_bar_stiffness: false,
            rear_roll_bar_stiffness: false,
            front_diff_max_torque: false,
            center_diff_max_torque: false,
            rear_diff_max_torque: false,
            max_brake_pressure_front: false,
            max_brake_pressure_rear: false,
            handbrake_pct_ngp: false,
            gear_ids: [false; 8],
            final_drive_id: false,
            drop_gear_id: false,
            engine_features_ngp: false,
            has_vcu_block: false,
            center_diff_handbrake_release: false,
            left_foot_brake_threshold: false,
            front_bumpstop_file_invalid: false,
            rear_bumpstop_file_invalid: false,
            corners: [CornerSetupPresence::none(); 4],
        }
    }
}

/// Complete editable and serializable RBR / NGP 7.5 Car Setup (`setups/d_*.lsp` & saved `.lsp`).
#[derive(Debug, Clone, PartialEq)]
pub struct CarSetupDoc {
    pub name: String,
    pub max_steering_lock: f32,
    pub front_roll_bar_stiffness: f32,
    pub rear_roll_bar_stiffness: f32,
    pub front_diff_max_torque: f32,
    pub center_diff_max_torque: f32,
    pub rear_diff_max_torque: f32,
    pub max_brake_pressure_front: f32,
    pub max_brake_pressure_rear: f32,
    pub handbrake_pct_ngp: f32,
    pub gear_ids: [u32; 8],
    pub final_drive_id: u32,
    pub drop_gear_id: u32,
    /// Optional explicit `Drive -> NumberOfGears` override when authored in a setup `.lsp`.
    pub number_of_gears: Option<u32>,
    pub bumpstop_stiffness_front_ngp: Option<f32>,
    pub bumpstop_damping_bump_front_ngp: Option<f32>,
    pub bumpstop_damping_rebound_front_ngp: Option<f32>,
    pub bumpstop_stiffness_rear_ngp: Option<f32>,
    pub bumpstop_damping_bump_rear_ngp: Option<f32>,
    pub bumpstop_damping_rebound_rear_ngp: Option<f32>,
    pub high_speed_break_rebound_front_ngp: Option<f32>,
    pub high_speed_damping_rebound_front_ngp: Option<f32>,
    pub high_speed_break_rebound_rear_ngp: Option<f32>,
    pub high_speed_damping_rebound_rear_ngp: Option<f32>,
    pub engine_features_ngp: u32,
    pub center_diff_handbrake_release: f32,
    pub left_foot_brake_threshold: f32,
    pub center_diff_throttle: [f32; 11],
    pub center_diff_brake: [f32; 11],
    pub center_diff_speed_vel: [f32; 11],
    pub center_diff_speed_factor: [f32; 11],
    pub lf_center_diff_throttle: [f32; 11],
    pub lf_center_diff_brake: [f32; 11],
    pub lf_center_diff_speed_vel: [f32; 11],
    pub lf_center_diff_speed_factor: [f32; 11],
    pub front_diff_throttle: [f32; 11],
    pub front_diff_brake: [f32; 11],
    pub front_diff_speed_vel: [f32; 11],
    pub front_diff_speed_factor: [f32; 11],
    pub rear_diff_throttle: [f32; 11],
    pub rear_diff_brake: [f32; 11],
    pub rear_diff_speed_vel: [f32; 11],
    pub rear_diff_speed_factor: [f32; 11],
    /// `[LF, RF, LB, RB]`.
    pub corners: [CornerSetup; 4],
    /// Tyre compound index (`0` = dry/normal, `1` = intermediate, `2` = wet, `3` = gravel, `4` = snow).
    pub tyre_compound_idx: u8,
    /// Presence flags recorded by [`Self::from_lsp`] so sparse setups inherit omitted keys from car defaults.
    pub present: CarSetupPresence,
}

impl Default for CarSetupDoc {
    fn default() -> Self {
        Self {
            name: "Default".to_string(),
            max_steering_lock: 0.75,
            front_roll_bar_stiffness: 7_500.0,
            rear_roll_bar_stiffness: 8_500.0,
            front_diff_max_torque: 90.0,
            center_diff_max_torque: 3_000.0,
            rear_diff_max_torque: 120.0,
            max_brake_pressure_front: 4_570_000.0,
            max_brake_pressure_rear: 3_730_000.0,
            handbrake_pct_ngp: 1.0,
            gear_ids: [1, 2, 3, 4, 5, 6, 7, 8],
            final_drive_id: 9,
            drop_gear_id: 11,
            number_of_gears: None,
            bumpstop_stiffness_front_ngp: Some(270_000.0),
            bumpstop_damping_bump_front_ngp: Some(20_500.0),
            bumpstop_damping_rebound_front_ngp: Some(22_500.0),
            bumpstop_stiffness_rear_ngp: Some(230_000.0),
            bumpstop_damping_bump_rear_ngp: Some(17_500.0),
            bumpstop_damping_rebound_rear_ngp: Some(19_000.0),
            high_speed_break_rebound_front_ngp: None,
            high_speed_damping_rebound_front_ngp: None,
            high_speed_break_rebound_rear_ngp: None,
            high_speed_damping_rebound_rear_ngp: None,
            engine_features_ngp: 0,
            center_diff_handbrake_release: 0.5,
            left_foot_brake_threshold: 0.2,
            center_diff_throttle: [0.0, 0.05, 0.08, 0.12, 0.18, 0.25, 0.35, 0.45, 0.60, 0.80, 1.0],
            center_diff_brake: [0.0, 0.05, 0.10, 0.20, 0.35, 0.50, 0.70, 1.0, 1.0, 1.0, 1.0],
            center_diff_speed_vel: [0.0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50.0, 55.6],
            center_diff_speed_factor: [0.0; 11],
            lf_center_diff_throttle: [0.0; 11],
            lf_center_diff_brake: [0.0; 11],
            lf_center_diff_speed_vel: [0.0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50.0, 55.6],
            lf_center_diff_speed_factor: [0.0; 11],
            front_diff_throttle: [0.35; 11],
            front_diff_brake: [0.20; 11],
            front_diff_speed_vel: [0.0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50.0, 55.6],
            front_diff_speed_factor: [0.0; 11],
            rear_diff_throttle: [0.40; 11],
            rear_diff_brake: [0.25; 11],
            rear_diff_speed_vel: [0.0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50.0, 55.6],
            rear_diff_speed_factor: [0.0; 11],
            corners: [CornerSetup::default(); 4],
            tyre_compound_idx: 0,
            present: CarSetupPresence::all(),
        }
    }
}

impl CarSetupDoc {
    /// Parses a `(("CarSetup" ...))` `.lsp` document (`RBR!0x0048de30`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048de30
    pub fn from_lsp(doc: &LspDocument, name: &str) -> Result<Self> {
        let root = doc.root_block().ok_or_else(|| FormatError::InvalidData {
            context: "CarSetup.lsp",
            detail: "missing root block in setup .lsp".to_string(),
        })?;
        let mut s = Self {
            name: name.to_string(),
            bumpstop_stiffness_front_ngp: None,
            bumpstop_damping_bump_front_ngp: None,
            bumpstop_damping_rebound_front_ngp: None,
            bumpstop_stiffness_rear_ngp: None,
            bumpstop_damping_bump_rear_ngp: None,
            bumpstop_damping_rebound_rear_ngp: None,
            present: CarSetupPresence::none(),
            ..Self::default()
        };

        if let Some(car) = root.sub_block("Car") {
            if let Some(v) = car.field_f64("MaxSteeringLock").and_then(finite_f32) {
                s.max_steering_lock = v;
                s.present.max_steering_lock = true;
            }
            if let Some(v) = car.field_f64("FrontRollBarStiffness").and_then(finite_f32) {
                s.front_roll_bar_stiffness = v;
                s.present.front_roll_bar_stiffness = true;
            }
            if let Some(v) = car.field_f64("RearRollBarStiffness").and_then(finite_f32) {
                s.rear_roll_bar_stiffness = v;
                s.present.rear_roll_bar_stiffness = true;
            }
        }

        if let Some(drv) = root.sub_block("Drive") {
            if let Some(v) = drv.field_f64("FrontDiffMaxTorque").and_then(finite_f32) {
                s.front_diff_max_torque = v;
                s.present.front_diff_max_torque = true;
            }
            if let Some(v) = drv.field_f64("CenterDiffMaxTorque").and_then(finite_f32) {
                s.center_diff_max_torque = v;
                s.present.center_diff_max_torque = true;
            }
            if let Some(v) = drv.field_f64("RearDiffMaxTorque").and_then(finite_f32) {
                s.rear_diff_max_torque = v;
                s.present.rear_diff_max_torque = true;
            }
            if let Some(v) = drv.field_f64("MaxBrakePressureFront").and_then(finite_f32) {
                s.max_brake_pressure_front = v;
                s.present.max_brake_pressure_front = true;
            }
            if let Some(v) = drv.field_f64("MaxBrakePressureRear").and_then(finite_f32) {
                s.max_brake_pressure_rear = v;
                s.present.max_brake_pressure_rear = true;
            }
            if let Some(v) = drv.field_f64("HandbrakePercentage_NGP").and_then(finite_f32) {
                s.handbrake_pct_ngp = v;
                s.present.handbrake_pct_ngp = true;
            }
            for i in 0..8 {
                if let Some(v) = drv.field_i64(&format!("GearId{i}")) {
                    s.gear_ids[i] = saturating_u32(v);
                    s.present.gear_ids[i] = true;
                }
            }
            if let Some(v) = drv.field_i64("FinalDriveId") {
                s.final_drive_id = saturating_u32(v);
                s.present.final_drive_id = true;
            }
            if let Some(v) = drv.field_i64("DropGearId") {
                s.drop_gear_id = saturating_u32(v);
                s.present.drop_gear_id = true;
            }
            if let Some(v) = drv.field_f64("NumberOfGears").and_then(finite_f32) {
                s.number_of_gears = Some(v.round().clamp(4.0, 8.0) as u32);
            }
            s.bumpstop_stiffness_front_ngp = drv
                .field_f64("BumpStopStiffnessFront_NGP")
                .and_then(finite_f32);
            s.bumpstop_damping_bump_front_ngp = drv
                .field_f64("BumpStopDampingBumpFront_NGP")
                .and_then(finite_f32);
            s.bumpstop_damping_rebound_front_ngp = drv
                .field_f64("BumpStopDampingReboundFront_NGP")
                .and_then(finite_f32);
            s.bumpstop_stiffness_rear_ngp = drv
                .field_f64("BumpStopStiffnessRear_NGP")
                .and_then(finite_f32);
            s.bumpstop_damping_bump_rear_ngp = drv
                .field_f64("BumpStopDampingBumpRear_NGP")
                .and_then(finite_f32);
            s.bumpstop_damping_rebound_rear_ngp = drv
                .field_f64("BumpStopDampingReboundRear_NGP")
                .and_then(finite_f32);
            let front_bs_valid = s.bumpstop_stiffness_front_ngp.is_some_and(|v| v > 0.0)
                && s.bumpstop_damping_bump_front_ngp.is_some_and(|v| v > 0.0)
                && s.bumpstop_damping_rebound_front_ngp.is_some_and(|v| v > 0.0);
            let rear_bs_valid = s.bumpstop_stiffness_rear_ngp.is_some_and(|v| v > 0.0)
                && s.bumpstop_damping_bump_rear_ngp.is_some_and(|v| v > 0.0)
                && s.bumpstop_damping_rebound_rear_ngp.is_some_and(|v| v > 0.0);
            s.present.front_bumpstop_file_invalid = !front_bs_valid;
            s.present.rear_bumpstop_file_invalid = !rear_bs_valid;
            s.high_speed_break_rebound_front_ngp = drv
                .field_f64("HighSpeedBreakReboundFront_NGP")
                .and_then(finite_f32);
            s.high_speed_damping_rebound_front_ngp = drv
                .field_f64("HighSpeedDampingReboundFront_NGP")
                .and_then(finite_f32);
            s.high_speed_break_rebound_rear_ngp = drv
                .field_f64("HighSpeedBreakReboundRear_NGP")
                .and_then(finite_f32);
            s.high_speed_damping_rebound_rear_ngp = drv
                .field_f64("HighSpeedDampingReboundRear_NGP")
                .and_then(finite_f32);
        }

        if let Some(eng) = root.sub_block("Engine")
            && let Some(v) = eng.field_i64("Features_NGP")
        {
            s.engine_features_ngp = saturating_u32(v);
            s.present.engine_features_ngp = true;
        }

        if let Some(vcu) = root.sub_block("VehicleControlUnit") {
            s.present.has_vcu_block = true;
            // When a `VehicleControlUnit` block is authored in a setup `.lsp`, absent knots default
            // to `0.0` (matching direct physics loading in `rbr_physics::car_config::parse_drive`).
            s.center_diff_throttle = [0.0; 11];
            s.center_diff_brake = [0.0; 11];
            s.center_diff_speed_factor = [0.0; 11];
            s.lf_center_diff_throttle = [0.0; 11];
            s.lf_center_diff_brake = [0.0; 11];
            s.lf_center_diff_speed_factor = [0.0; 11];
            s.front_diff_throttle = [0.0; 11];
            s.front_diff_brake = [0.0; 11];
            s.front_diff_speed_factor = [0.0; 11];
            s.rear_diff_throttle = [0.0; 11];
            s.rear_diff_brake = [0.0; 11];
            s.rear_diff_speed_factor = [0.0; 11];
            if let Some(v) = vcu
                .field_f64("CenterDiffHandbrakeRelease")
                .and_then(finite_f32)
            {
                s.center_diff_handbrake_release = v;
                s.present.center_diff_handbrake_release = true;
            }
            if let Some(v) = vcu.field_f64("LeftFootBrakeThreshold").and_then(finite_f32) {
                s.left_foot_brake_threshold = v;
                s.present.left_foot_brake_threshold = true;
            }
            read_diff_curve(vcu, "CenterDiffThrottle", &mut s.center_diff_throttle);
            read_diff_curve(vcu, "CenterDiffBrake", &mut s.center_diff_brake);
            read_diff_curve(vcu, "CenterSpeedMapVelocity", &mut s.center_diff_speed_vel);
            read_diff_curve(vcu, "CenterSpeedMapFactor", &mut s.center_diff_speed_factor);
            read_diff_curve(vcu, "LFCenterDiffThrottle", &mut s.lf_center_diff_throttle);
            read_diff_curve(vcu, "LFCenterDiffBrake", &mut s.lf_center_diff_brake);
            read_diff_curve(
                vcu,
                "LFCenterSpeedMapVelocity",
                &mut s.lf_center_diff_speed_vel,
            );
            read_diff_curve(
                vcu,
                "LFCenterSpeedMapFactor",
                &mut s.lf_center_diff_speed_factor,
            );
            read_diff_curve(vcu, "FrontDiffThrottle", &mut s.front_diff_throttle);
            read_diff_curve(vcu, "FrontDiffBrake", &mut s.front_diff_brake);
            read_diff_curve(vcu, "FrontSpeedMapVelocity", &mut s.front_diff_speed_vel);
            read_diff_curve(vcu, "FrontSpeedMapFactor", &mut s.front_diff_speed_factor);
            read_diff_curve(vcu, "RearDiffThrottle", &mut s.rear_diff_throttle);
            read_diff_curve(vcu, "RearDiffBrake", &mut s.rear_diff_brake);
            read_diff_curve(vcu, "RearSpeedMapVelocity", &mut s.rear_diff_speed_vel);
            read_diff_curve(vcu, "RearSpeedMapFactor", &mut s.rear_diff_speed_factor);
        }

        let suffixes = ["LF", "RF", "LB", "RB"];
        for (i, suf) in suffixes.iter().enumerate() {
            let mut c = s.corners[i];
            let mut cp = s.present.corners[i];
            if let Some(sd) = root.sub_block(&format!("SpringDamper{suf}")) {
                if let Some(v) = sd.field_f64("SpringLength").and_then(finite_f32) {
                    c.spring_length = v;
                    cp.spring_length = true;
                }
                if let Some(v) = sd.field_f64("SpringStiffness").and_then(finite_f32) {
                    c.spring_stiffness = v;
                    cp.spring_stiffness = true;
                }
                if let Some(v) = sd.field_f64("HelperSpringMinLength").and_then(finite_f32) {
                    c.helper_spring_min_length = v;
                    cp.helper_spring_min_length = true;
                }
                if let Some(v) = sd.field_f64("HelperSpringLength").and_then(finite_f32) {
                    c.helper_spring_length = v;
                    cp.helper_spring_length = true;
                }
                if let Some(v) = sd.field_f64("HelperSpringStiffness").and_then(finite_f32) {
                    c.helper_spring_stiffness = v;
                    cp.helper_spring_stiffness = true;
                }
                if let Some(v) = sd.field_f64("DampingBump").and_then(finite_f32) {
                    c.damping_bump = v;
                    cp.damping_bump = true;
                }
                if let Some(v) = sd.field_f64("DampingRebound").and_then(finite_f32) {
                    c.damping_rebound = v;
                    cp.damping_rebound = true;
                }
                if let Some(v) = sd.field_f64("BumpHighSpeedBreak").and_then(finite_f32) {
                    c.bump_high_speed_break = v;
                    cp.bump_high_speed_break = true;
                }
                if let Some(v) = sd.field_f64("DampingBumpHighSpeed").and_then(finite_f32) {
                    c.damping_bump_high_speed = v;
                    cp.damping_bump_high_speed = true;
                }
            }
            if let Some(wh) = root.sub_block(&format!("Wheel{suf}")) {
                if let Some(v) = wh.field_i64("TopMountSlot") {
                    c.top_mount_slot = saturating_u32(v);
                    cp.top_mount_slot = true;
                }
                if let Some(v) = wh.field_f64("SteeringRodLength").and_then(finite_f32) {
                    c.steering_rod_length = v;
                    cp.steering_rod_length = true;
                }
                if let Some(v) = wh.field_f64("StrutPlatformHeight").and_then(finite_f32) {
                    c.strut_platform_height = v;
                    cp.strut_platform_height = true;
                }
                if let Some(v) = wh.field_f64("WheelAxisInclination").and_then(finite_f32) {
                    c.wheel_axis_inclination = v;
                    cp.wheel_axis_inclination = true;
                }
            }
            if let Some(ty) = root.sub_block(&format!("Tyre{suf}"))
                && let Some(v) = ty.field_f64("Pressure").and_then(finite_f32)
            {
                c.tyre_pressure_pa = v;
                cp.tyre_pressure_pa = true;
            }
            s.corners[i] = c;
            s.present.corners[i] = cp;
        }

        if let Some(v) = root.field_i64("TyreCompoundIdx") {
            // Retail `RBR!0x739af4..0x739b3c` (`A1-O7-4`): 7 tyre compounds (`0..=6`, incl. Gravel Wet `5` & Snow `6`).
            s.tyre_compound_idx = v.clamp(0, 6) as u8;
        }

        Ok(s)
    }

    /// Loads `setups/d_<surface>.lsp` from a car physics source.
    pub fn load_default_for_car(
        src: &CarPhysicsSource,
        vfs: &RbrVfs,
        surface: &str,
    ) -> Result<Self> {
        let filename = format!("setups/d_{surface}.lsp");
        let bytes = src.read_file(vfs, &filename)?;
        let doc = LspDocument::parse_bytes(&bytes)?;
        Self::from_lsp(&doc, &format!("d_{surface}"))
    }

    /// Loads a `.lsp` car setup file from disk (automatically decrypting retail `CFileEncryptor`
    /// encrypted vanilla setup slots that do not start with plaintext `"(("`, `RF-11`).
    pub fn load_from_file(path: &Path) -> Result<Self> {
        let raw = fs::read(path)?;
        let decoded = crate::profile::decrypt_lsp_if_encrypted(&raw);
        let doc = LspDocument::parse_bytes(&decoded)?;
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("Custom");
        Self::from_lsp(&doc, name)
    }

    /// Clamps and snaps every editable field strictly to the car's `r_*.lsp` ranges.
    pub fn clamp_to_ranges(&mut self, r: &CarSetupRanges) {
        // `MaxSteeringLockRange` on 306/330 shipped `r_*.lsp` files has non-integer `(max-min)/step`
        // (e.g. `0.749..0.751 step 0.01`, default `0.750`); clamp without grid snapping (`RBR!0x0054ee80`).
        self.max_steering_lock = r.max_steering_lock.clamp_bounds(self.max_steering_lock);
        self.front_roll_bar_stiffness = r
            .front_roll_bar
            .clamp_and_snap(self.front_roll_bar_stiffness);
        self.rear_roll_bar_stiffness = r.rear_roll_bar.clamp_and_snap(self.rear_roll_bar_stiffness);
        self.front_diff_max_torque = r.front_diff_torque.clamp_and_snap(self.front_diff_max_torque);
        self.center_diff_max_torque = r
            .center_diff_torque
            .clamp_and_snap(self.center_diff_max_torque);
        self.rear_diff_max_torque = r.rear_diff_torque.clamp_and_snap(self.rear_diff_max_torque);
        self.max_brake_pressure_front = r
            .front_brake_pressure
            .clamp_and_snap(self.max_brake_pressure_front);
        self.max_brake_pressure_rear = r
            .rear_brake_pressure
            .clamp_and_snap(self.max_brake_pressure_rear);
        // Exact `NGP.dll!0x100452e0/0x10045546`: `<= 0` or non-finite defaults to `1.0`, while
        // any valid positive value in `(0.0, 1.0]` is preserved verbatim without grid snapping.
        if !self.handbrake_pct_ngp.is_finite() || self.handbrake_pct_ngp <= 0.0 {
            self.handbrake_pct_ngp = 1.0;
        } else {
            self.handbrake_pct_ngp = self.handbrake_pct_ngp.min(1.0);
        }
        if r.bumpstop_stiffness_front.min > 0.0 && r.bumpstop_stiffness_front.max >= r.bumpstop_stiffness_front.min {
            if let Some(v) = &mut self.bumpstop_stiffness_front_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_stiffness_front.clamp_and_snap(*v);
            }
            if let Some(v) = &mut self.bumpstop_stiffness_rear_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_stiffness_rear.clamp_and_snap(*v);
            }
        }
        if r.bumpstop_damping_bump_front.min > 0.0 && r.bumpstop_damping_bump_front.max >= r.bumpstop_damping_bump_front.min {
            if let Some(v) = &mut self.bumpstop_damping_bump_front_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_damping_bump_front.clamp_and_snap(*v);
            }
            if let Some(v) = &mut self.bumpstop_damping_rebound_front_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_damping_rebound_front.clamp_and_snap(*v);
            }
            if let Some(v) = &mut self.bumpstop_damping_bump_rear_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_damping_bump_rear.clamp_and_snap(*v);
            }
            if let Some(v) = &mut self.bumpstop_damping_rebound_rear_ngp
                && *v > 0.0
            {
                *v = r.bumpstop_damping_rebound_rear.clamp_and_snap(*v);
            }
        }
        let front_hs_brk = union_range(
            r.corners[0].bump_high_speed_break,
            r.corners[1].bump_high_speed_break,
        );
        let front_hs_damp = union_range(
            r.corners[0].damping_bump_high_speed,
            r.corners[1].damping_bump_high_speed,
        );
        let rear_hs_brk = union_range(
            r.corners[2].bump_high_speed_break,
            r.corners[3].bump_high_speed_break,
        );
        let rear_hs_damp = union_range(
            r.corners[2].damping_bump_high_speed,
            r.corners[3].damping_bump_high_speed,
        );
        // Preserve valid sub-grid positive HS rebound values (`NGP.dll!0x100599d0` enforces
        // `[min, max]` without snapping to `DampSpeedBrakeStep`, which would snap `0.004 -> 0.0`).
        let clamp_hs_opt = |opt: &mut Option<f32>, spec: RangeSpec| {
            if let Some(v) = opt {
                if !v.is_finite() {
                    *opt = None;
                } else if *v > 0.0 {
                    *v = spec.clamp_bounds(*v);
                }
            }
        };
        clamp_hs_opt(&mut self.high_speed_break_rebound_front_ngp, front_hs_brk);
        clamp_hs_opt(&mut self.high_speed_damping_rebound_front_ngp, front_hs_damp);
        clamp_hs_opt(&mut self.high_speed_break_rebound_rear_ngp, rear_hs_brk);
        clamp_hs_opt(&mut self.high_speed_damping_rebound_rear_ngp, rear_hs_damp);
        for i in 0..4 {
            let cr = r.corners[i];
            let c = &mut self.corners[i];
            c.spring_length = cr.spring_length.clamp_and_snap(c.spring_length);
            c.spring_stiffness = cr.spring_stiffness.clamp_and_snap(c.spring_stiffness);
            c.helper_spring_length = cr
                .helper_spring_length
                .clamp_and_snap(c.helper_spring_length);
            c.helper_spring_stiffness = cr
                .helper_spring_stiffness
                .clamp_and_snap(c.helper_spring_stiffness);
            c.damping_bump = cr.damping_bump.clamp_and_snap(c.damping_bump);
            c.damping_rebound = cr.damping_rebound.clamp_and_snap(c.damping_rebound);
            c.damping_bump_high_speed = cr
                .damping_bump_high_speed
                .clamp_and_snap(c.damping_bump_high_speed);
            // Preserve valid sub-grid positive `BumpHighSpeedBreak` (`0.0004` must not snap to `0.0`).
            c.bump_high_speed_break = cr
                .bump_high_speed_break
                .clamp_bounds(c.bump_high_speed_break);
            c.steering_rod_length = cr.steering_rod_length.clamp_and_snap(c.steering_rod_length);
            // `WheelAxisIncl` on 300/330 shipped `r_*.lsp` files has non-integer `(max-min)/step`
            // (e.g. `-0.3..0.0 step 0.000175`); clamp without grid snapping (`RBR!0x0054ee80`).
            c.wheel_axis_inclination = cr
                .wheel_axis_inclination
                .clamp_bounds(c.wheel_axis_inclination);
            c.strut_platform_height = cr
                .strut_platform_height
                .clamp_and_snap(c.strut_platform_height);
            c.top_mount_slot = c.top_mount_slot.min(cr.top_mount_slots.saturating_sub(1));
            c.tyre_pressure_pa = cr.tyre_pressure.clamp_and_snap(c.tyre_pressure_pa);
        }
        self.center_diff_handbrake_release = r
            .center_diff_handbrake_release
            .clamp_bounds(self.center_diff_handbrake_release);
        self.left_foot_brake_threshold = r
            .left_foot_brake_threshold
            .clamp_bounds(self.left_foot_brake_threshold);
    }

    /// Returns the 11-knot curve for `CDifferentialMapPage` (`mode`: `0=Center, 1=LFCenter,
    /// 2=Front, 3=Rear`; `col`: `0=Throttle, 1=Brake, 2=Speed(m/s), 3=SpeedLock`).
    #[must_use]
    pub fn diff_map_column(&self, mode: usize, col: usize) -> Option<&[f32; 11]> {
        match (mode, col) {
            (0, 0) => Some(&self.center_diff_throttle),
            (0, 1) => Some(&self.center_diff_brake),
            (0, 2) => Some(&self.center_diff_speed_vel),
            (0, 3) => Some(&self.center_diff_speed_factor),
            (1, 0) => Some(&self.lf_center_diff_throttle),
            (1, 1) => Some(&self.lf_center_diff_brake),
            (1, 2) => Some(&self.lf_center_diff_speed_vel),
            (1, 3) => Some(&self.lf_center_diff_speed_factor),
            (2, 0) => Some(&self.front_diff_throttle),
            (2, 1) => Some(&self.front_diff_brake),
            (2, 2) => Some(&self.front_diff_speed_vel),
            (2, 3) => Some(&self.front_diff_speed_factor),
            (3, 0) => Some(&self.rear_diff_throttle),
            (3, 1) => Some(&self.rear_diff_brake),
            (3, 2) => Some(&self.rear_diff_speed_vel),
            (3, 3) => Some(&self.rear_diff_speed_factor),
            _ => None,
        }
    }

    /// Steps one cell `(mode, col, row)` of `CDifferentialMapPage` by `delta_steps`, enforcing
    /// exact `NGP!0x10044e60` per-cell bounds and `RBR!0x005547d0` strict monotonic speed knot
    /// ordering (`speed[row - 1] <= next` on decrement, `next < speed[row + 1]` on increment).
    /// Returns `true` iff the cell value changed.
    pub fn step_diff_map_cell(
        &mut self,
        ranges: &CarSetupRanges,
        mode: usize,
        col: usize,
        row: usize,
        delta_steps: i32,
        stock_fwd_slot2: bool,
    ) -> bool {
        if row > 10 || delta_steps == 0 {
            return false;
        }
        let spec = ranges.diff_map_cell_range(mode, col, row, stock_fwd_slot2);
        if spec.is_locked() {
            return false;
        }
        let curve = match (mode, col) {
            (0, 0) => &mut self.center_diff_throttle,
            (0, 1) => &mut self.center_diff_brake,
            (0, 2) => &mut self.center_diff_speed_vel,
            (0, 3) => &mut self.center_diff_speed_factor,
            (1, 0) => &mut self.lf_center_diff_throttle,
            (1, 1) => &mut self.lf_center_diff_brake,
            (1, 2) => &mut self.lf_center_diff_speed_vel,
            (1, 3) => &mut self.lf_center_diff_speed_factor,
            (2, 0) => &mut self.front_diff_throttle,
            (2, 1) => &mut self.front_diff_brake,
            (2, 2) => &mut self.front_diff_speed_vel,
            (2, 3) => &mut self.front_diff_speed_factor,
            (3, 0) => &mut self.rear_diff_throttle,
            (3, 1) => &mut self.rear_diff_brake,
            (3, 2) => &mut self.rear_diff_speed_vel,
            (3, 3) => &mut self.rear_diff_speed_factor,
            _ => return false,
        };
        let old = curve[row];
        let mut candidate = old;
        let dir = delta_steps.signum();
        for _ in 0..delta_steps.unsigned_abs() {
            let next = spec.step_retail(candidate, dir);
            if col == 2 {
                // Exact `RBR!0x005547d0` monotonic speed guard:
                // - decrement (`row > 0`): allowed iff `next >= speed[row - 1]`
                // - increment (`row < 10`): allowed iff `speed[row + 1] > next`
                if dir < 0 && row > 0 && next + 1e-4 < curve[row - 1] {
                    break;
                }
                if dir > 0 && row < 10 && next + 1e-4 >= curve[row + 1] {
                    break;
                }
            }
            if (next - candidate).abs() <= 1e-7 {
                break;
            }
            candidate = next;
        }
        if (candidate - old).abs() <= 1e-7 {
            return false;
        }
        curve[row] = candidate;
        self.present.has_vcu_block = true;
        true
    }

    /// Front brake bias fraction in `[0.0, 1.0]` (`front / (front + rear)`).
    /// Returns `0.0` when total pressure is zero or non-finite (`RBR!0x00547d79..0x00547d9f`).
    #[must_use]
    pub fn brake_bias_front(&self) -> f32 {
        let f = self.max_brake_pressure_front;
        let r = self.max_brake_pressure_rear;
        let total = f + r;
        if !f.is_finite() || !total.is_finite() || total <= 1e-6 {
            0.0
        } else {
            (f / total).clamp(0.0, 1.0)
        }
    }

    /// Serializes this setup into canonical RBR / NGP 7.5 `(("CarSetup" ...))` `.lsp` text.
    ///
    /// Preserves field omissions recorded in [`Self::present`] so saving and reloading a sparse
    /// setup never fabricates hardcoded default values over a car's inherited `common.lsp` defaults.
    #[must_use]
    pub fn to_lsp_string(&self) -> String {
        let p = &self.present;
        let mut s = String::with_capacity(4096);
        s.push_str("((\"CarSetup\"\n");

        if p.max_steering_lock || p.front_roll_bar_stiffness || p.rear_roll_bar_stiffness {
            s.push_str("  Car\n  (\"Car\"\n");
            if p.max_steering_lock {
                s.push_str(&format!("   MaxSteeringLock\t\t\t{:.4}\n", self.max_steering_lock));
            }
            if p.front_roll_bar_stiffness {
                s.push_str(&format!(
                    "   FrontRollBarStiffness\t\t{:.1}\n",
                    self.front_roll_bar_stiffness
                ));
            }
            if p.rear_roll_bar_stiffness {
                s.push_str(&format!(
                    "   RearRollBarStiffness\t\t{:.1}\n",
                    self.rear_roll_bar_stiffness
                ));
            }
            s.push_str("   )\n");
        }

        let has_drive = p.front_diff_max_torque
            || p.center_diff_max_torque
            || p.rear_diff_max_torque
            || p.max_brake_pressure_front
            || p.max_brake_pressure_rear
            || p.handbrake_pct_ngp
            || p.gear_ids.iter().any(|&b| b)
            || p.final_drive_id
            || p.drop_gear_id
            || self.number_of_gears.is_some()
            || self.bumpstop_stiffness_front_ngp.is_some()
            || self.bumpstop_damping_bump_front_ngp.is_some()
            || self.bumpstop_damping_rebound_front_ngp.is_some()
            || self.bumpstop_stiffness_rear_ngp.is_some()
            || self.bumpstop_damping_bump_rear_ngp.is_some()
            || self.bumpstop_damping_rebound_rear_ngp.is_some()
            || self.high_speed_break_rebound_front_ngp.is_some()
            || self.high_speed_damping_rebound_front_ngp.is_some()
            || self.high_speed_break_rebound_rear_ngp.is_some()
            || self.high_speed_damping_rebound_rear_ngp.is_some();
        if has_drive {
            s.push_str("  Drive\n  (\":-D\"\n");
            if p.front_diff_max_torque {
                s.push_str(&format!(
                    "   FrontDiffMaxTorque\t\t{:.2}\n",
                    self.front_diff_max_torque
                ));
            }
            if p.center_diff_max_torque {
                s.push_str(&format!(
                    "   CenterDiffMaxTorque\t\t{:.2}\n",
                    self.center_diff_max_torque
                ));
            }
            if p.rear_diff_max_torque {
                s.push_str(&format!(
                    "   RearDiffMaxTorque\t\t{:.2}\n",
                    self.rear_diff_max_torque
                ));
            }
            if p.max_brake_pressure_front {
                s.push_str(&format!(
                    "   MaxBrakePressureFront\t\t{:.0}\n",
                    self.max_brake_pressure_front
                ));
            }
            if p.max_brake_pressure_rear {
                s.push_str(&format!(
                    "   MaxBrakePressureRear\t\t{:.0}\n",
                    self.max_brake_pressure_rear
                ));
            }
            if p.handbrake_pct_ngp {
                s.push_str(&format!(
                    "   HandbrakePercentage_NGP\t\t{}\n",
                    self.handbrake_pct_ngp
                ));
            }
            if let Some(ng) = self.number_of_gears {
                s.push_str(&format!("   NumberOfGears\t\t\t{ng}\n"));
            }
            for (i, gid) in self.gear_ids.iter().enumerate() {
                if p.gear_ids[i] {
                    s.push_str(&format!("   GearId{i}\t\t\t\t{gid}\n"));
                }
            }
            if p.final_drive_id {
                s.push_str(&format!("   FinalDriveId\t\t\t{}\n", self.final_drive_id));
            }
            if p.drop_gear_id {
                s.push_str(&format!("   DropGearId\t\t\t{}\n", self.drop_gear_id));
            }
            if let Some(v) = self.bumpstop_stiffness_front_ngp {
                s.push_str(&format!("   BumpStopStiffnessFront_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.bumpstop_damping_bump_front_ngp {
                s.push_str(&format!("   BumpStopDampingBumpFront_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.bumpstop_damping_rebound_front_ngp {
                s.push_str(&format!("   BumpStopDampingReboundFront_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.bumpstop_stiffness_rear_ngp {
                s.push_str(&format!("   BumpStopStiffnessRear_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.bumpstop_damping_bump_rear_ngp {
                s.push_str(&format!("   BumpStopDampingBumpRear_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.bumpstop_damping_rebound_rear_ngp {
                s.push_str(&format!("   BumpStopDampingReboundRear_NGP\t{v:.0}\n"));
            }
            if let Some(v) = self.high_speed_break_rebound_front_ngp {
                s.push_str(&format!("   HighSpeedBreakReboundFront_NGP\t{v}\n"));
            }
            if let Some(v) = self.high_speed_damping_rebound_front_ngp {
                s.push_str(&format!("   HighSpeedDampingReboundFront_NGP\t{v}\n"));
            }
            if let Some(v) = self.high_speed_break_rebound_rear_ngp {
                s.push_str(&format!("   HighSpeedBreakReboundRear_NGP\t{v}\n"));
            }
            if let Some(v) = self.high_speed_damping_rebound_rear_ngp {
                s.push_str(&format!("   HighSpeedDampingReboundRear_NGP\t{v}\n"));
            }
            s.push_str("   )\n");
        }

        if p.engine_features_ngp {
            s.push_str("  Engine\n  (\":-D\"\n");
            s.push_str(&format!("   Features_NGP\t\t\t{}\n", self.engine_features_ngp));
            s.push_str("   )\n");
        }

        if p.has_vcu_block || p.center_diff_handbrake_release || p.left_foot_brake_threshold {
            s.push_str("  VehicleControlUnit\n  (\":-D\"\n");
            if p.center_diff_handbrake_release {
                s.push_str(&format!(
                    "   CenterDiffHandbrakeRelease\t{}\n",
                    self.center_diff_handbrake_release
                ));
            }
            if p.left_foot_brake_threshold {
                s.push_str(&format!(
                    "   LeftFootBrakeThreshold\t\t{}\n",
                    self.left_foot_brake_threshold
                ));
            }
            if p.has_vcu_block {
                write_diff_curve(&mut s, "CenterDiffThrottle", &self.center_diff_throttle);
                write_diff_curve(&mut s, "CenterDiffBrake", &self.center_diff_brake);
                write_diff_curve(&mut s, "CenterSpeedMapVelocity", &self.center_diff_speed_vel);
                write_diff_curve(&mut s, "CenterSpeedMapFactor", &self.center_diff_speed_factor);
                write_diff_curve(&mut s, "LFCenterDiffThrottle", &self.lf_center_diff_throttle);
                write_diff_curve(&mut s, "LFCenterDiffBrake", &self.lf_center_diff_brake);
                write_diff_curve(
                    &mut s,
                    "LFCenterSpeedMapVelocity",
                    &self.lf_center_diff_speed_vel,
                );
                write_diff_curve(
                    &mut s,
                    "LFCenterSpeedMapFactor",
                    &self.lf_center_diff_speed_factor,
                );
                write_diff_curve(&mut s, "FrontDiffThrottle", &self.front_diff_throttle);
                write_diff_curve(&mut s, "FrontDiffBrake", &self.front_diff_brake);
                write_diff_curve(&mut s, "FrontSpeedMapVelocity", &self.front_diff_speed_vel);
                write_diff_curve(&mut s, "FrontSpeedMapFactor", &self.front_diff_speed_factor);
                write_diff_curve(&mut s, "RearDiffThrottle", &self.rear_diff_throttle);
                write_diff_curve(&mut s, "RearDiffBrake", &self.rear_diff_brake);
                write_diff_curve(&mut s, "RearSpeedMapVelocity", &self.rear_diff_speed_vel);
                write_diff_curve(&mut s, "RearSpeedMapFactor", &self.rear_diff_speed_factor);
            }
            s.push_str("   )\n");
        }

        let suffixes = ["LF", "RF", "LB", "RB"];
        for (i, suf) in suffixes.iter().enumerate() {
            let c = self.corners[i];
            let cp = &p.corners[i];
            let has_sd = cp.spring_length
                || cp.spring_stiffness
                || cp.helper_spring_min_length
                || cp.helper_spring_length
                || cp.helper_spring_stiffness
                || cp.damping_bump
                || cp.damping_rebound
                || cp.bump_high_speed_break
                || cp.damping_bump_high_speed;
            if has_sd {
                s.push_str(&format!("  SpringDamper{suf}\n  (\":-D\"\n"));
                if cp.spring_length {
                    s.push_str(&format!("   SpringLength\t\t\t{:.4}\n", c.spring_length));
                }
                if cp.spring_stiffness {
                    s.push_str(&format!("   SpringStiffness\t\t{:.1}\n", c.spring_stiffness));
                }
                if cp.helper_spring_min_length {
                    s.push_str(&format!(
                        "   HelperSpringMinLength\t\t{:.4}\n",
                        c.helper_spring_min_length
                    ));
                }
                if cp.helper_spring_length {
                    s.push_str(&format!(
                        "   HelperSpringLength\t\t{:.4}\n",
                        c.helper_spring_length
                    ));
                }
                if cp.helper_spring_stiffness {
                    s.push_str(&format!(
                        "   HelperSpringStiffness\t\t{:.1}\n",
                        c.helper_spring_stiffness
                    ));
                }
                if cp.damping_bump {
                    s.push_str(&format!("   DampingBump\t\t\t{:.1}\n", c.damping_bump));
                }
                if cp.damping_rebound {
                    s.push_str(&format!("   DampingRebound\t\t\t{:.1}\n", c.damping_rebound));
                }
                if cp.bump_high_speed_break {
                    s.push_str(&format!(
                        "   BumpHighSpeedBreak\t\t{}\n",
                        c.bump_high_speed_break
                    ));
                }
                if cp.damping_bump_high_speed {
                    s.push_str(&format!(
                        "   DampingBumpHighSpeed\t\t{:.1}\n",
                        c.damping_bump_high_speed
                    ));
                }
                s.push_str("   )\n");
            }

            let has_wh = cp.top_mount_slot
                || cp.steering_rod_length
                || cp.strut_platform_height
                || cp.wheel_axis_inclination;
            if has_wh {
                s.push_str(&format!("  Wheel{suf}\n  (\":-D\"\n"));
                if cp.top_mount_slot {
                    s.push_str(&format!("   TopMountSlot\t\t\t{}\n", c.top_mount_slot));
                }
                if cp.steering_rod_length {
                    s.push_str(&format!(
                        "   SteeringRodLength\t\t{:.6}\n",
                        c.steering_rod_length
                    ));
                }
                if cp.strut_platform_height {
                    s.push_str(&format!(
                        "   StrutPlatformHeight\t\t{:.6}\n",
                        c.strut_platform_height
                    ));
                }
                if cp.wheel_axis_inclination {
                    s.push_str(&format!(
                        "   WheelAxisInclination\t\t{:.6}\n",
                        c.wheel_axis_inclination
                    ));
                }
                s.push_str("   )\n");
            }

            if cp.tyre_pressure_pa {
                s.push_str(&format!("  Tyre{suf}\n  (\":-D\"\n"));
                s.push_str(&format!("   Pressure\t\t\t{:.0}\n", c.tyre_pressure_pa));
                s.push_str("   )\n");
            }
        }
        s.push_str(&format!("  TyreCompoundIdx\t\t{}\n", self.tyre_compound_idx));
        s.push_str(" ))\n");
        s
    }

    /// Saves this setup as a canonical RBR `.lsp` file on disk.
    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        crate::ini::write_atomic_bytes(path, self.to_lsp_string().as_bytes())?;
        Ok(())
    }
}

fn read_diff_curve(vcu: LspBlock<'_>, prefix: &str, out: &mut [f32; 11]) {
    for (i, slot) in out.iter_mut().enumerate() {
        if let Some(v) = vcu.field_f64(&format!("{prefix}_{i:02}")).and_then(finite_f32) {
            *slot = v;
        }
    }
}

fn write_diff_curve(out: &mut String, prefix: &str, curve: &[f32; 11]) {
    for (i, &val) in curve.iter().enumerate() {
        out.push_str(&format!("   {prefix}_{i:02}\t\t\t{val:.4}\n"));
    }
}

/// Exact NGP 7.5 setup parameter validator & clamper (`NGP.dll!0x10006610`).
///
/// Forces `*val = 0.0` when `min == 0.0 && max == 0.0`, tolerates `FLT_EPSILON` (`1.1920929e-7`)
/// boundary slack without flagging an error, and returns `true` if already in range (`false` if clamped).
///
/// Provenance: ngp_dll:0x10006610
pub fn clamp_ngp_setup_param(val: &mut f32, min: f32, max: f32) -> bool {
    const EPS: f32 = 1.192_092_9e-7;
    let lo = min.min(max);
    let hi = min.max(max);
    let v = *val;
    if !v.is_finite() {
        *val = if lo == 0.0 && hi == 0.0 { 0.0 } else { lo };
        return false;
    }
    if lo == 0.0 && hi == 0.0 {
        if v != 0.0 {
            *val = 0.0;
            return false;
        }
        return true;
    }
    if v < lo {
        if (lo - v).abs() < EPS {
            return true;
        }
        *val = lo;
        return false;
    }
    if v > hi {
        if (v - hi).abs() < EPS {
            return true;
        }
        *val = hi;
        return false;
    }
    true
}

/// NGP 7.5 drivetrain-topology differential mode (`NGP.dll!0x1005d0d0` `local_1c/20/28`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NgpDiffTopology {
    /// Active electronically controlled VCU diff (all 11 knots + speed/LFB active).
    Active = 1,
    /// Mechanical / spool LSD (knot 0 throttle & brake preload active; knots 1..10 zeroed).
    Mechanical = 0,
    /// Viscous coupling (`NGP!0x10044e60`/`0x1005d0d0`: ONLY throttle knot 0 active; brake & speed zeroed).
    Viscous = 5,
    /// Open differential (all 11 knots zeroed).
    Open = 2,
}

/// Validates and clamps a [`CarSetupDoc`] using exact NGP 7.5 rules (`NGP.dll!0x10006610`,
/// `0x100452e0`, `0x1005d0d0`), returning the number of out-of-range parameters reset.
///
/// Provenance: ngp_dll:0x10006610, ngp_dll:0x100452e0, ngp_dll:0x1005d0d0, ngp_dll:0x100daf30
pub fn validate_ngp_setup_bounds(
    setup: &mut CarSetupDoc,
    ranges: &CarSetupRanges,
    center_topo: NgpDiffTopology,
    front_topo: NgpDiffTopology,
    rear_topo: NgpDiffTopology,
) -> usize {
    let mut resets = 0usize;
    let mut check = |v: &mut f32, lo: f32, hi: f32| {
        if !clamp_ngp_setup_param(v, lo, hi) {
            resets += 1;
        }
    };
    // Steering lock & anti-roll bars (`NGP.dll!0x1003f640 -> 0x10006610`).
    check(
        &mut setup.max_steering_lock,
        ranges.max_steering_lock.min,
        ranges.max_steering_lock.max,
    );
    check(
        &mut setup.front_roll_bar_stiffness,
        ranges.front_roll_bar.min,
        ranges.front_roll_bar.max,
    );
    check(
        &mut setup.rear_roll_bar_stiffness,
        ranges.rear_roll_bar.min,
        ranges.rear_roll_bar.max,
    );
    check(
        &mut setup.center_diff_max_torque,
        ranges.center_diff_torque.min,
        ranges.center_diff_torque.max,
    );
    check(
        &mut setup.front_diff_max_torque,
        ranges.front_diff_torque.min,
        ranges.front_diff_torque.max,
    );
    check(
        &mut setup.rear_diff_max_torque,
        ranges.rear_diff_torque.min,
        ranges.rear_diff_torque.max,
    );
    check(
        &mut setup.max_brake_pressure_front,
        ranges.front_brake_pressure.min,
        ranges.front_brake_pressure.max,
    );
    check(
        &mut setup.max_brake_pressure_rear,
        ranges.rear_brake_pressure.min,
        ranges.rear_brake_pressure.max,
    );
    check(&mut setup.handbrake_pct_ngp, 0.0, 1.0);
    if !setup.handbrake_pct_ngp.is_finite() || setup.handbrake_pct_ngp <= 0.0 {
        setup.handbrake_pct_ngp = 1.0;
    }
    check(
        &mut setup.center_diff_handbrake_release,
        ranges.center_diff_handbrake_release.min.clamp(0.0, 1.0),
        ranges.center_diff_handbrake_release.max.clamp(0.0, 1.0),
    );
    check(
        &mut setup.left_foot_brake_threshold,
        ranges.left_foot_brake_threshold.min.clamp(0.0, 1.0),
        ranges.left_foot_brake_threshold.max.clamp(0.0, 1.0),
    );
    // Per-axle NGP bumpstop bounds (`NGP.dll!0x10059d61–0x10059ea5`):
    // Only validate/clamp strictly positive setup values when positive range settings are present;
    // never promote an explicit `<= 0.0` value up to `min` (native rejects nonpositive triplets).
    let has_bs_stiff_range = ranges.bumpstop_stiffness_front.min > 0.0
        && ranges.bumpstop_stiffness_front.max >= ranges.bumpstop_stiffness_front.min
        && ranges.bumpstop_stiffness_front.step > 0.0;
    let has_bs_damp_range = ranges.bumpstop_damping_bump_front.min > 0.0
        && ranges.bumpstop_damping_bump_front.max >= ranges.bumpstop_damping_bump_front.min
        && ranges.bumpstop_damping_bump_front.step > 0.0;
    if has_bs_stiff_range && has_bs_damp_range {
        if let Some(v) = &mut setup.bumpstop_stiffness_front_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_stiffness_front.min,
                ranges.bumpstop_stiffness_front.max,
            );
        }
        if let Some(v) = &mut setup.bumpstop_stiffness_rear_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_stiffness_rear.min,
                ranges.bumpstop_stiffness_rear.max,
            );
        }
        if let Some(v) = &mut setup.bumpstop_damping_bump_front_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_damping_bump_front.min,
                ranges.bumpstop_damping_bump_front.max,
            );
        }
        if let Some(v) = &mut setup.bumpstop_damping_rebound_front_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_damping_rebound_front.min,
                ranges.bumpstop_damping_rebound_front.max,
            );
        }
        if let Some(v) = &mut setup.bumpstop_damping_bump_rear_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_damping_bump_rear.min,
                ranges.bumpstop_damping_bump_rear.max,
            );
        }
        if let Some(v) = &mut setup.bumpstop_damping_rebound_rear_ngp
            && *v > 0.0
        {
            check(
                v,
                ranges.bumpstop_damping_rebound_rear.min,
                ranges.bumpstop_damping_rebound_rear.max,
            );
        }
    }
    // Per-axle NGP high-speed rebound bounds (`NGP.dll!0x100599d0`):
    // Validate against the axle union `(LF|RF)` / `(LB|RB)` so asymmetric corner limits
    // preserve the wider corner's requested value until per-corner clamping in `apply_setup`.
    let front_hs_brk = union_range(
        ranges.corners[0].bump_high_speed_break,
        ranges.corners[1].bump_high_speed_break,
    );
    let front_hs_damp = union_range(
        ranges.corners[0].damping_bump_high_speed,
        ranges.corners[1].damping_bump_high_speed,
    );
    let rear_hs_brk = union_range(
        ranges.corners[2].bump_high_speed_break,
        ranges.corners[3].bump_high_speed_break,
    );
    let rear_hs_damp = union_range(
        ranges.corners[2].damping_bump_high_speed,
        ranges.corners[3].damping_bump_high_speed,
    );
    if let Some(v) = &mut setup.high_speed_break_rebound_front_ngp
        && *v > 0.0
    {
        check(v, front_hs_brk.min, front_hs_brk.max);
    }
    if let Some(v) = &mut setup.high_speed_damping_rebound_front_ngp
        && *v > 0.0
    {
        check(v, front_hs_damp.min, front_hs_damp.max);
    }
    if let Some(v) = &mut setup.high_speed_break_rebound_rear_ngp
        && *v > 0.0
    {
        check(v, rear_hs_brk.min, rear_hs_brk.max);
    }
    if let Some(v) = &mut setup.high_speed_damping_rebound_rear_ngp
        && *v > 0.0
    {
        check(v, rear_hs_damp.min, rear_hs_damp.max);
    }

    // Per-corner SpringDamper, strut geometry & tyre pressure bounds (`NGP.dll!0x100599d0–0x10059bc0`,
    // `NGP.dll!0x1005e730 -> 0x10006610`, `NGP.dll!0x1005ab90 -> 0x10006610`).
    for i in 0..4 {
        let cr = &ranges.corners[i];
        let c = &mut setup.corners[i];
        check(&mut c.spring_length, cr.spring_length.min, cr.spring_length.max);
        check(&mut c.spring_stiffness, cr.spring_stiffness.min, cr.spring_stiffness.max);
        check(&mut c.helper_spring_length, cr.helper_spring_length.min, cr.helper_spring_length.max);
        check(&mut c.helper_spring_stiffness, cr.helper_spring_stiffness.min, cr.helper_spring_stiffness.max);
        check(&mut c.damping_bump, cr.damping_bump.min, cr.damping_bump.max);
        check(&mut c.damping_rebound, cr.damping_rebound.min, cr.damping_rebound.max);
        check(&mut c.damping_bump_high_speed, cr.damping_bump_high_speed.min, cr.damping_bump_high_speed.max);
        check(&mut c.bump_high_speed_break, cr.bump_high_speed_break.min, cr.bump_high_speed_break.max);
        check(&mut c.strut_platform_height, cr.strut_platform_height.min, cr.strut_platform_height.max);
        check(&mut c.wheel_axis_inclination, cr.wheel_axis_inclination.min, cr.wheel_axis_inclination.max);
        check(&mut c.steering_rod_length, cr.steering_rod_length.min, cr.steering_rod_length.max);
        check(&mut c.tyre_pressure_pa, cr.tyre_pressure.min, cr.tyre_pressure.max);
    }

    // Exact `NGP.dll!0x1005d0d0` drivetrain-topology diff map clamping with car-specific
    // `*DiffMapLockPct{Min,Max}_NGP` bounds clamped per knot BEFORE interpolation:
    // - Active: all 11 knots of throttle/brake/speed/LFB maps valid in `[lock_min, lock_max]`
    //   (LFB map locked to `0.0` when `LeftFootBrakeThresholdRange{Min,Max} == 0`)
    // - Mechanical / Viscous: knot 0 of throttle/brake valid in `[lock_min, lock_max]`,
    //   knots 1..10 & all speed/LFB knots forced to `0.0` (note: UI `NGP!0x10044e60`
    //   additionally locks Viscous Brake P0 in `diff_map_cell_range`, whereas runtime
    //   `0x1005d4e1..0x1005d551` only branches on `diff_type == 1` vs `diff_type == 2`)
    // - Open: all 11 knots of every map forced to `0.0`
    fn clamp_tb_map(
        curve: &mut [f32; 11],
        topo: NgpDiffTopology,
        min_l: f32,
        max_l: f32,
    ) -> usize {
        let mut count = 0usize;
        let min_c = min_l.clamp(0.0, 1.0);
        let max_c = max_l.clamp(min_c, 1.0);
        for (k, val) in curve.iter_mut().enumerate() {
            let (lo, hi) = match topo {
                NgpDiffTopology::Active => (min_c, max_c),
                NgpDiffTopology::Mechanical | NgpDiffTopology::Viscous => {
                    if k == 0 { (min_c, max_c) } else { (0.0, 0.0) }
                }
                NgpDiffTopology::Open => (0.0, 0.0),
            };
            if !clamp_ngp_setup_param(val, lo, hi) {
                count += 1;
            }
        }
        count
    }
    fn clamp_active_only_map(
        curve: &mut [f32; 11],
        topo: NgpDiffTopology,
        min_l: f32,
        max_l: f32,
    ) -> usize {
        let mut count = 0usize;
        let min_c = min_l.clamp(0.0, 1.0);
        let max_c = max_l.clamp(min_c, 1.0);
        let (lo, hi) = match topo {
            NgpDiffTopology::Active => (min_c, max_c),
            NgpDiffTopology::Mechanical | NgpDiffTopology::Viscous | NgpDiffTopology::Open => {
                (0.0, 0.0)
            }
        };
        for val in curve.iter_mut() {
            if !clamp_ngp_setup_param(val, lo, hi) {
                count += 1;
            }
        }
        count
    }

    let (c_lo, c_hi) = (ranges.center_diff_lock_min, ranges.center_diff_lock_max);
    let (f_lo, f_hi) = (ranges.front_diff_lock_min, ranges.front_diff_lock_max);
    let (r_lo, r_hi) = (ranges.rear_diff_lock_min, ranges.rear_diff_lock_max);
    let lf_center_topo = if ranges.left_foot_brake_threshold.max <= 0.0 && ranges.has_ngp_options {
        NgpDiffTopology::Open
    } else {
        center_topo
    };

    resets += clamp_tb_map(&mut setup.center_diff_throttle, center_topo, c_lo, c_hi);
    resets += clamp_tb_map(&mut setup.center_diff_brake, center_topo, c_lo, c_hi);
    resets += clamp_active_only_map(&mut setup.center_diff_speed_factor, center_topo, c_lo, c_hi);
    resets += clamp_active_only_map(&mut setup.lf_center_diff_throttle, lf_center_topo, c_lo, c_hi);
    resets += clamp_active_only_map(&mut setup.lf_center_diff_brake, lf_center_topo, c_lo, c_hi);
    resets += clamp_active_only_map(
        &mut setup.lf_center_diff_speed_factor,
        lf_center_topo,
        c_lo,
        c_hi,
    );

    resets += clamp_tb_map(&mut setup.front_diff_throttle, front_topo, f_lo, f_hi);
    resets += clamp_tb_map(&mut setup.front_diff_brake, front_topo, f_lo, f_hi);
    resets += clamp_active_only_map(&mut setup.front_diff_speed_factor, front_topo, f_lo, f_hi);

    resets += clamp_tb_map(&mut setup.rear_diff_throttle, rear_topo, r_lo, r_hi);
    resets += clamp_tb_map(&mut setup.rear_diff_brake, rear_topo, r_lo, r_hi);
    resets += clamp_active_only_map(&mut setup.rear_diff_speed_factor, rear_topo, r_lo, r_hi);
    resets
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrips_car_setup_lsp_and_clamps_to_ranges() {
        let mut setup = CarSetupDoc {
            front_roll_bar_stiffness: 12_345.0,
            max_brake_pressure_front: 6_123_456.0,
            ..CarSetupDoc::default()
        };
        setup.corners[0].spring_stiffness = 54_321.0;
        setup.corners[2].damping_rebound = 6_432.0;

        let ranges = CarSetupRanges::default();
        setup.clamp_to_ranges(&ranges);
        assert!((setup.front_roll_bar_stiffness - 12_400.0).abs() < 1e-2);
        assert!((setup.corners[0].spring_stiffness - 54_500.0).abs() < 1e-2);

        let text = setup.to_lsp_string();
        let doc = LspDocument::parse_str(&text).unwrap();
        let reparsed = CarSetupDoc::from_lsp(&doc, &setup.name).unwrap();
        assert!((reparsed.front_roll_bar_stiffness - setup.front_roll_bar_stiffness).abs() < 1e-2);
        assert!((reparsed.max_brake_pressure_front - setup.max_brake_pressure_front).abs() < 1.0);
        assert!((reparsed.corners[0].spring_stiffness - setup.corners[0].spring_stiffness).abs() < 1e-2);
        assert_eq!(reparsed.tyre_compound_idx, setup.tyre_compound_idx);
    }

    #[test]
    fn ngp_setup_validator_clamps_ranges_and_enforces_diff_topology() {
        let mut x = 1.0 + 5.0e-8;
        assert!(clamp_ngp_setup_param(&mut x, 0.0, 1.0), "within FLT_EPSILON passes");
        let mut y = 1.5;
        assert!(!clamp_ngp_setup_param(&mut y, 0.0, 1.0));
        assert_eq!(y, 1.0);
        let mut z = 0.25;
        assert!(!clamp_ngp_setup_param(&mut z, 0.0, 0.0), "min==max==0 forces zero");
        assert_eq!(z, 0.0);

        let mut setup = CarSetupDoc {
            handbrake_pct_ngp: 2.5,
            center_diff_throttle: [0.5; 11],
            rear_diff_throttle: [0.4; 11],
            ..CarSetupDoc::default()
        };
        let ranges = CarSetupRanges::default();
        let resets = validate_ngp_setup_bounds(
            &mut setup,
            &ranges,
            NgpDiffTopology::Mechanical,
            NgpDiffTopology::Active,
            NgpDiffTopology::Open,
        );
        assert!(resets >= 11);
        assert_eq!(setup.handbrake_pct_ngp, 1.0);
        assert_eq!(setup.center_diff_throttle[0], 0.5);
        assert_eq!(setup.center_diff_throttle[5], 0.0);
        assert_eq!(setup.rear_diff_throttle[0], 0.0);

        // M1: All 6 steering/ARB/strut geometry parameters (`NGP.dll!0x1003f640` / `0x1005e730`)
        // must be clamped against car-specific `CarSetupRanges`.
        let mut geom = CarSetupDoc {
            max_steering_lock: 2.0,
            front_roll_bar_stiffness: 999_999.0,
            rear_roll_bar_stiffness: -500.0,
            ..CarSetupDoc::default()
        };
        geom.corners[0].strut_platform_height = 0.50;
        geom.corners[1].wheel_axis_inclination = 0.50;
        geom.corners[2].steering_rod_length = 0.99;
        let geom_resets = validate_ngp_setup_bounds(
            &mut geom,
            &ranges,
            NgpDiffTopology::Active,
            NgpDiffTopology::Active,
            NgpDiffTopology::Active,
        );
        assert!(geom_resets >= 6);
        assert_eq!(geom.max_steering_lock, ranges.max_steering_lock.max);
        assert_eq!(geom.front_roll_bar_stiffness, ranges.front_roll_bar.max);
        assert_eq!(geom.rear_roll_bar_stiffness, ranges.rear_roll_bar.min);
        assert_eq!(
            geom.corners[0].strut_platform_height,
            ranges.corners[0].strut_platform_height.max
        );
        assert_eq!(
            geom.corners[1].wheel_axis_inclination,
            ranges.corners[1].wheel_axis_inclination.max
        );
        assert_eq!(
            geom.corners[2].steering_rod_length,
            ranges.corners[2].steering_rod_length.max
        );
    }

    #[test]
    fn retail_unit_formatter_diff_map_gating_and_monotonic_speed_guard() {
        // Exact `RBR!0x00550350` decimal precision thresholds (`step * scale`).
        assert_eq!(format_retail_setup_value(0.285, 0.005, 1_000.0, " mm"), "285 mm");
        assert_eq!(format_retail_setup_value(0.4512, 0.0005, 1_000.0, " mm"), "451.2 mm");
        assert_eq!(format_retail_setup_value(50_000.0, 500.0, 0.001, " kN/m"), "50.0 kN/m");
        assert_eq!(format_retail_setup_value(50_000.0, 1_000.0, 0.001, " kN/m"), "50 kN/m");
        assert_eq!(format_retail_setup_value(7_500_000.0, 10_000.0, 0.001, " kPa"), "7500 kPa");
        assert_eq!(format_retail_setup_value(0.75, 0.01, 360.0, " deg"), "270 deg");
        assert_eq!(format_retail_setup_value(0.35, 0.05, 100.0, " %"), "35 %");
        assert_eq!(format_retail_setup_value(0.25, 0.01, 1.0, " m/s"), "0.25 m/s");
        assert_eq!(format_retail_setup_value(50.0, 0.555_555_6, 3.6, " km/h"), "180 km/h");
        // Audit E (`E1-M2`): `step == 0.0` (`RBR!0x0055036f` `"%.6f"` branch) must NOT truncate
        // fixed fractional bounds (`0.3 m/s`, `1191.8 mm`, `-0.86 deg`) to integers.
        assert_eq!(retail_setup_decimals(0.0, 1.0), 6);
        assert_eq!(format_retail_setup_value(0.3, 0.0, 1.0, " m/s"), "0.3 m/s");
        assert_eq!(format_retail_setup_value(1.1918, 0.0, 1_000.0, " mm"), "1191.8 mm");
        assert_eq!(format_retail_setup_value(-0.86, 0.0, 1.0, " deg"), "-0.86 deg");
        // Audit E (`E1-H2`): `step_retail` clamps `base + delta * step` without grid-snapping
        // (`RBR!0x0054ee80`/`0x0054ef80`), so `MaxSteeringLockRange` `0.749..0.751 step 0.01`
        // stepping Right from `0.750` reaches `0.751` instead of trapping at `0.749`.
        let lock_spec = RangeSpec { min: 0.749, max: 0.751, step: 0.01 };
        assert!((lock_spec.step_retail(0.750, 1) - 0.751).abs() < 1e-6);
        assert!((lock_spec.step_retail(0.750, -1) - 0.749).abs() < 1e-6);
        let incl_spec = RangeSpec { min: -0.3, max: 0.0, step: 0.000_175 };
        assert!((incl_spec.step_retail(-0.0001, 1) - 0.0).abs() < 1e-6);

        // Exact `NGP!0x10044e60` per-cell bounds: Viscous (`diff_type == 5`) exposes ONLY
        // Throttle P0 (`col == 0, row == 0`); Brake P0 and all rows 1..10 are locked to `0..0`.
        let mut ranges = CarSetupRanges::zeroed("tarmac");
        ranges.has_ngp_options = true;
        // AWD 50:50 (6), Viscous center (5), Mechanical front (4), Active rear (1)
        ranges.drive_features_ngp = 6 | (5 << 4) | (4 << 8) | (1 << 12) | 0x10000 | 0x20000;
        ranges.center_diff_lock_min = 0.0;
        ranges.center_diff_lock_max = 1.0;
        ranges.front_diff_lock_min = 0.0;
        ranges.front_diff_lock_max = 0.75;
        ranges.rear_diff_lock_min = 0.0;
        ranges.rear_diff_lock_max = 1.0;
        ranges.diff_map_lock = RangeSpec::new(0.0, 1.0, 0.05);
        ranges.diff_map_speed = RangeSpec::new(0.0, 70.0, 0.555_555_6);
        ranges.left_foot_brake_threshold = RangeSpec::new(0.0, 0.0, 0.0);

        assert!(ranges.has_dampers_enhanced());
        assert!(ranges.has_progressive_bumpstops());
        assert!(!ranges.diff_map_cell_range(0, 0, 0, false).is_locked(), "Viscous center Throttle P0 editable");
        assert!(ranges.diff_map_cell_range(0, 1, 0, false).is_locked(), "Viscous center Brake P0 locked");
        assert!(ranges.diff_map_cell_range(0, 0, 1, false).is_locked(), "Viscous center Throttle P1 locked");
        assert!(ranges.diff_map_cell_range(1, 0, 0, false).is_locked(), "LFCenter locked when LFB threshold 0");
        assert!(!ranges.diff_map_cell_range(2, 0, 0, false).is_locked(), "Mech front Throttle P0 editable");
        assert!(!ranges.diff_map_cell_range(2, 1, 0, false).is_locked(), "Mech front Brake P0 editable");
        assert!(ranges.diff_map_cell_range(2, 0, 1, false).is_locked(), "Mech front Throttle P1 locked");
        assert!(!ranges.diff_map_cell_range(3, 0, 10, false).is_locked(), "Active rear Throttle P10 editable");
        assert!(!ranges.diff_map_cell_range(3, 3, 5, false).is_locked(), "Active rear SpeedLock editable");

        // Exact `RBR!0x005547d0` strict monotonic speed knot guard on Active rear Speed column:
        let mut doc = CarSetupDoc {
            rear_diff_speed_vel: [
                0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0,
            ],
            ..CarSetupDoc::default()
        };
        // Decrementing knot 2 down to 5.0 is allowed (`next >= speed[1]`), going below 5.0 is blocked.
        assert!(doc.step_diff_map_cell(&ranges, 3, 2, 2, -20, false));
        assert!(
            doc.rear_diff_speed_vel[2] + 1e-5 >= doc.rear_diff_speed_vel[1],
            "knot 2 must never drop below knot 1: {:?}",
            doc.rear_diff_speed_vel
        );
        // Incrementing knot 2 must stay strictly below knot 3 (`15.0`).
        assert!(doc.step_diff_map_cell(&ranges, 3, 2, 2, 40, false));
        assert!(
            doc.rear_diff_speed_vel[2] < doc.rear_diff_speed_vel[3] - 1e-4,
            "knot 2 must stay strictly below knot 3: {:?}",
            doc.rear_diff_speed_vel
        );

        // Exact `NGP!0x1005d0d0` runtime clamp preserves knot 0 while zeroing knots 1..10,
        // whereas UI `NGP!0x10044e60` (`step_diff_map_cell`) locks Viscous Brake P0.
        let mut vdoc = CarSetupDoc {
            center_diff_throttle: [0.45, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            center_diff_brake: [0.35, 0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ..CarSetupDoc::default()
        };
        assert!(!vdoc.step_diff_map_cell(&ranges, 0, 1, 0, 1, false), "UI refuses to edit Viscous Brake P0");
        assert!(vdoc.step_diff_map_cell(&ranges, 0, 0, 0, 1, false), "UI edits Viscous Throttle P0");
        let resets = validate_ngp_setup_bounds(
            &mut vdoc,
            &ranges,
            NgpDiffTopology::Viscous,
            NgpDiffTopology::Mechanical,
            NgpDiffTopology::Active,
        );
        assert!(resets >= 2);
        assert!((vdoc.center_diff_throttle[0] - 0.50).abs() < 1e-6);
        assert_eq!(vdoc.center_diff_throttle[1], 0.0);
        assert!((vdoc.center_diff_brake[0] - 0.35).abs() < 1e-6);
        assert_eq!(vdoc.center_diff_brake[1], 0.0);
    }
}
