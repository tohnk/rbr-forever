//! NGP 7.5 and stock RBR car physics configuration loader.
//!
//! Merges `common.lsp`, `<surface>.lsp`, `r_<surface>.lsp`, and `setups/d_<surface>.lsp`
//! from either a loose custom NGP 7 car pack under `out/rbr_game/Physics/<Pack>/` or one of
//! the 8 stock car folders inside `physics.rbz`.

use std::fs;
use std::path::{Path, PathBuf};

use glam::Vec3;
use rbr_formats::lsp::{LspBlock, LspDocument};
use rbr_formats::vfs::{CarPhysicsSource, RbrVfs};

use crate::surface::{StageSurface, WheelTyreOverride};
use crate::{PhysicsError, Result};

/// Drivetrain layout decoded from `Features_NGP & 0xF` (and fallback `DriveType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrivetrainType {
    Fwd,
    Rwd,
    Awd,
}

/// Differential mechanism decoded from `Features_NGP` nibbles (`NGP.dll!0x10048e00`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffType {
    None = 0,
    Active = 1,
    Open = 2,
    Spool = 3,
    Mechanical = 4,
    Viscous = 5,
}

impl DiffType {
    #[must_use]
    pub const fn from_nibble(n: u32) -> Self {
        match n {
            1 => Self::Active,
            2 => Self::Open,
            3 => Self::Spool,
            4 => Self::Mechanical,
            5 => Self::Viscous,
            _ => Self::None,
        }
    }
}

/// 11-knot VCU active differential lock map (`RBR!0x005376e0` / `0x00536950` / `0x00536880`).
///
/// At runtime, the active lock fraction is `max(lerp(throttle), lerp(brake), lerp(speed))`
/// clamped to `[lock_min, lock_max]`, then multiplied by `*DiffMaxTorque`.
#[derive(Debug, Clone, Copy)]
pub struct ActiveDiffMap {
    /// Lock fraction `[0..1]` across 11 uniform throttle knots (`0.0, 0.1, ..., 1.0`).
    pub throttle_lock: [f32; 11],
    /// Lock fraction `[0..1]` across 11 uniform brake knots (`0.0, 0.1, ..., 1.0`).
    pub brake_lock: [f32; 11],
    /// Non-uniform vehicle speed knots (m/s) and corresponding speed-map lock fractions.
    pub speed_knots_mps: [f32; 11],
    pub speed_lock: [f32; 11],
    /// Clamped option bounds (`*DiffMapLockPct{Min,Max}_NGP / 100.0`).
    pub lock_min: f32,
    pub lock_max: f32,
}

impl Default for ActiveDiffMap {
    fn default() -> Self {
        Self {
            throttle_lock: [0.0; 11],
            brake_lock: [0.0; 11],
            speed_knots_mps: [0.0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50.0, 55.6],
            speed_lock: [0.0; 11],
            lock_min: 0.0,
            lock_max: 1.0,
        }
    }
}

impl ActiveDiffMap {
    /// Evaluates the VCU active differential lock fraction in `[lock_min, lock_max]`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005376e0
    #[must_use]
    pub fn evaluate(&self, throttle: f32, brake: f32, speed_mps: f32) -> f32 {
        let t_lock = sample_uniform_11(&self.throttle_lock, throttle);
        let b_lock = sample_uniform_11(&self.brake_lock, brake);
        let s_lock = sample_nonuniform_11(&self.speed_knots_mps, &self.speed_lock, speed_mps.abs());
        t_lock.max(b_lock).max(s_lock).clamp(self.lock_min, self.lock_max)
    }
}

#[inline]
fn sample_uniform_11(table: &[f32; 11], x01: f32) -> f32 {
    let u = x01.clamp(0.0, 1.0) * 10.0;
    let idx = (u.floor() as usize).min(9);
    let frac = u - idx as f32;
    table[idx] * (1.0 - frac) + table[idx + 1] * frac
}

#[inline]
fn sample_nonuniform_11(xs: &[f32; 11], ys: &[f32; 11], x: f32) -> f32 {
    if x <= xs[0] {
        return ys[0];
    }
    for i in 0..10 {
        if x <= xs[i + 1] {
            let span = xs[i + 1] - xs[i];
            if span <= 1e-5 {
                return ys[i];
            }
            let frac = ((x - xs[i]) / span).clamp(0.0, 1.0);
            return ys[i] * (1.0 - frac) + ys[i + 1] * frac;
        }
    }
    ys[10]
}

/// Configuration for one differential (center, front, or rear).
#[derive(Debug, Clone, Copy)]
pub struct DiffConfig {
    pub kind: DiffType,
    /// Preload / max active lock torque (N·m) (`*DiffMaxTorque`).
    pub preload_torque: f32,
    /// Accel/power lock factor in `[0.0, 0.99]` (`*DiffThrottle_00`).
    pub lock_accel: f32,
    /// Coast/brake lock factor in `[0.0, 0.99]` (`*DiffBrake_00`).
    pub lock_decel: f32,
    /// Active VCU 11-knot throttle/brake/speed lock map (`RBR!0x005376e0`).
    pub active_map: ActiveDiffMap,
    /// Alternate left-foot-braking active map (`LFCenterDiff*`, center diff only).
    pub lf_active_map: Option<ActiveDiffMap>,
}

impl Default for DiffConfig {
    fn default() -> Self {
        Self {
            kind: DiffType::Open,
            preload_torque: 0.0,
            lock_accel: 0.0,
            lock_decel: 0.0,
            active_map: ActiveDiffMap::default(),
            lf_active_map: None,
        }
    }
}

/// Engine cooling, radiator, oil gallery hydraulic network, and thermal friction parameters
/// (`RBR!0x00518890`, `0x00518b20`, `0x0050d410`, `0x0050e9f0`, `0x0050e660`).
#[derive(Debug, Clone, Copy)]
pub struct EngineThermalConfig {
    pub dissipated_heat_fraction: f32,
    pub engine_mass_kg: f32,
    pub heat_transfer_coeff: f32,
    pub coolant_duct_area: f32,
    pub engine_coolant_mass_kg: f32,
    pub thermostat_open_k: f32,
    pub water_pump_flow_kg_s: f32,
    pub radiator_coolant_mass_kg: f32,
    /// Minimum/maximum radiator coolant thermal mass bounds (`RadiatorCoolantMass{Lower,Upper}Bound_NGP`).
    pub radiator_coolant_mass_min_kg: f32,
    pub radiator_coolant_mass_max_kg: f32,
    pub radiator_area: f32,
    pub base_air_cooling: f32,
    pub velocity_air_cooling: f32,
    /// Sump oil volume (`OilCapacity_NGP`, L) and volumetric pump output per rad/s (`OilPumpOutput_NGP`).
    pub oil_capacity_l: f32,
    pub oil_pump_output: f32,
    /// Per-cylinder oil gallery healthy (`MaxOilGalleryFlowPressure_00..03_NGP`) and damaged
    /// (`MinOilGalleryFlowPressure_00..03_NGP`) hydraulic flow resistances (`RBR!0x0050e9f0`).
    pub cyl_oil_max_pressure: [f32; 4],
    pub cyl_oil_min_pressure: [f32; 4],
    /// Minimum fraction of total pump flow required per cylinder before oil-starvation drag applies
    /// (`MinOilFlowRatePercentage_00..03_NGP`, `RBR!0x0050e660`).
    pub cyl_oil_min_flow_pct: [f32; 4],
    /// Turbocharger oil gallery healthy/damaged hydraulic resistances (`Turbo{Max,Min}OilFlowPressure_NGP`).
    pub turbo_oil_max_pressure: f32,
    pub turbo_oil_min_pressure: f32,
    /// Per-cylinder oil-starvation friction drag torque coefficient (`CylinderOilFrictionTorqueCoefficient_NGP`).
    pub cyl_oil_friction_coeff: f32,
    /// High-temperature engine seizure/friction slope (`HighTemperatureFrictionLossTorqueCoefficient_NGP`, N·m/K)
    /// above `friction_loss_temp_k` (`FrictionLossTemperatureThreshold_NGP`, K).
    pub high_temp_friction_coeff: f32,
    pub friction_loss_temp_k: f32,
}

impl Default for EngineThermalConfig {
    fn default() -> Self {
        Self {
            dissipated_heat_fraction: 0.30,
            engine_mass_kg: 35.0,
            heat_transfer_coeff: 2500.0,
            coolant_duct_area: 0.75,
            engine_coolant_mass_kg: 2.3,
            thermostat_open_k: 353.15,
            water_pump_flow_kg_s: 2.0,
            radiator_coolant_mass_kg: 6.5,
            radiator_coolant_mass_min_kg: 0.5,
            radiator_coolant_mass_max_kg: 7.0,
            radiator_area: 2.0,
            base_air_cooling: 500.0,
            velocity_air_cooling: 20.0,
            oil_capacity_l: 12.0,
            oil_pump_output: 0.0002,
            cyl_oil_max_pressure: [1.6e7; 4],
            cyl_oil_min_pressure: [1.6e6; 4],
            cyl_oil_min_flow_pct: [0.15; 4],
            turbo_oil_max_pressure: 1.6e7,
            turbo_oil_min_pressure: 1.6e6,
            cyl_oil_friction_coeff: 45.0,
            high_temp_friction_coeff: 2.5,
            friction_loss_temp_k: 393.15,
        }
    }
}

/// Per-wheel brake rotor thermal geometry (`NGP.dll!0x10046930`).
#[derive(Debug, Clone, Copy)]
pub struct BrakeThermalWheelConfig {
    pub mass_kg: f32,
    pub conv_factor: f32,
    pub layer_mass_pct: f32,
    pub spec_heat: f32,
    pub heat_abs_ratio: f32,
    pub plate_area: f32,
    pub vent_area: f32,
    pub int_convec: f32,
}

impl Default for BrakeThermalWheelConfig {
    fn default() -> Self {
        Self {
            mass_kg: 9.5,
            conv_factor: 30.0,
            layer_mass_pct: 0.10,
            spec_heat: 450.0,
            heat_abs_ratio: 0.75,
            plate_area: 0.082,
            vent_area: 0.090,
            int_convec: 1200.0,
        }
    }
}

/// Brake temperature COF fade & wear curves (`RBR!0x00504060` / `0x00503f60` + `NGP!0x10046930`).
#[derive(Debug, Clone, Copy)]
pub struct BrakeFadeConfig {
    pub temp_low_k: f32,
    pub temp_mid_k: f32,
    pub temp_high_k: f32,
    pub wear_temp_low_k: f32,
    pub wear_factor: f32,
    pub force_wear_factor: f32,
    pub cof_low: f32,
    pub cof_mid: f32,
    pub cof_high: f32,
    pub cof_worn: f32,
    pub wear_limit: f32,
    pub warmup_curve: [f32; 10],
    pub fade_curve: [f32; 10],
    pub wear_curve: [f32; 10],
}

impl Default for BrakeFadeConfig {
    fn default() -> Self {
        Self {
            temp_low_k: 273.15,
            temp_mid_k: 873.15,
            temp_high_k: 1103.15,
            wear_temp_low_k: 523.15,
            wear_factor: 4.0e-13,
            force_wear_factor: 50.0,
            cof_low: 0.50,
            cof_mid: 0.61,
            cof_high: 0.01,
            cof_worn: 0.10,
            wear_limit: 1.5e9,
            warmup_curve: [0.000, 0.280, 0.430, 0.518, 0.645, 0.745, 0.809, 0.900, 0.964, 1.000],
            fade_curve: [1.000, 0.998, 0.994, 0.990, 0.980, 0.940, 0.850, 0.670, 0.350, 0.000],
            wear_curve: [0.300, 0.400, 0.600, 0.900, 1.500, 3.000, 6.000, 12.00, 36.00, 180.0],
        }
    }
}

/// Engine torque curve and operating parameters (`NGP.dll!0x1004b9d0`).
#[derive(Debug, Clone)]
pub struct EngineConfig {
    /// Sorted `(rpm, torque_nm)` knots representing full-throttle flywheel torque.
    pub torque_curve: Vec<(f32, f32)>,
    pub idle_rpm: f32,
    pub rpm_limit: f32,
    pub max_torque_nm: f32,
    /// Engine braking fraction of `max_torque_nm` at redline (`BrakeCoefficient_NGP / 100.0`).
    pub engine_brake_coef: f32,
    /// Drivetrain parasitic loss fraction (`DriveTrainLoss_NGP / 100.0`, e.g. `0.10`).
    pub drivetrain_loss: f32,
    pub inertia: f32,
    /// Turbocharged engine flag (`EngineType_NGP & 1 != 0`, or stock `Turbo != 0`).
    pub is_turbo: bool,
    /// Anti-Lag System (ALS) enabled in setup (`Setup Engine -> Features_NGP & 1 != 0`).
    pub als_enabled: bool,
    /// Shift ignition torque cut multiplier (`TorqueCut_NGP`, typically `0.30..0.50`).
    pub torque_cut: f32,
    /// Single-cylinder swept volume (`CylinderVolume_NGP`, m³) and intake tract area (`InletPipeArea_NGP`, m²).
    pub cylinder_volume_m3: f32,
    pub inlet_pipe_area_m2: f32,
    /// Idle-speed controller base throttle opening (`IdleSpeedThrottle_NGP`, `0.02..0.40`).
    pub idle_speed_throttle: f32,
    /// Engine cooling, oil gallery, & radiator thermal parameters.
    pub thermal: EngineThermalConfig,
    /// Per-gear upshift/downshift RPM recommendations from `ControlUnit` (indexed by gear 0..8,
    /// where `0 = R`, `1 = N`, `2..=7 = 1st..6th`).
    pub upshift_rpm: [f32; 8],
    pub downshift_rpm: [f32; 8],
}

impl EngineConfig {
    /// Evaluates full-throttle engine flywheel torque (N·m) at `rpm` via piecewise-linear interpolation.
    #[must_use]
    pub fn sample_full_torque_nm(&self, rpm: f32) -> f32 {
        if self.torque_curve.is_empty() {
            return self.max_torque_nm * 0.7;
        }
        if rpm <= self.torque_curve[0].0 {
            return self.torque_curve[0].1;
        }
        for pair in self.torque_curve.windows(2) {
            let (r0, t0) = pair[0];
            let (r1, t1) = pair[1];
            if rpm <= r1 {
                let span = (r1 - r0).max(1.0);
                let frac = ((rpm - r0) / span).clamp(0.0, 1.0);
                return t0 + (t1 - t0) * frac;
            }
        }
        0.0
    }
}

/// Gearbox, differentials, and brake hydraulic configuration.
#[derive(Debug, Clone)]
pub struct DriveConfig {
    pub drivetrain: DrivetrainType,
    pub center_diff: DiffConfig,
    pub front_diff: DiffConfig,
    pub rear_diff: DiffConfig,
    /// Rear-axle nominal torque split fraction for AWD with torque split (`TorqueSplit_NGP / 100.0`;
    /// verified in `NGP.dll!0x10045920`: rear gets `split`, front gets `1.0 - split`; `0.50` default).
    pub center_torque_split_rear: f32,
    /// Handbrake input threshold above which center diff decouples (`CenterDiffHandbrakeRelease`).
    pub center_diff_handbrake_release: f32,
    /// Brake pedal threshold above which center diff switches to left-foot-braking maps (`LeftFootBrakeThreshold`).
    pub left_foot_brake_threshold: f32,
    /// Overall gear ratios (gear * final_drive * drop_gear):
    /// index `0` = Reverse (negative), `1` = Neutral (`0.0`), `2..` = forward gears 1..N (positive).
    pub gear_ratios: Vec<f32>,
    pub final_drive_ratio: f32,
    pub drop_gear_ratio: f32,
    pub gearbox_inertia_in: f32,
    pub gearbox_inertia_out: f32,
    pub shift_latency_s: f32,
    /// Sequential dog-box actuator disengage and engage durations (`GearActuator{Disengage,Engage}Time_NGP`).
    pub gear_disengage_time_s: f32,
    pub gear_engage_time_s: f32,
    /// Automatic gearbox upshift/downshift hold delays (`UpShiftDelay_NGP`, `DownShiftDelay_NGP`).
    pub upshift_delay_s: f32,
    pub downshift_delay_s: f32,
    /// Auto-clutch release slew rate (`ClutchHelpDecrement_NGP`, units/s; `RBR!0x005375b0`).
    pub clutch_help_decrement: f32,
    /// NGP setup validation ranges for per-axle bumpstops (`r_<surface>.lsp` `DriveOptions`, `NGP!0x100599d0`).
    pub bumpstop_stiffness_min: f32,
    pub bumpstop_stiffness_max: f32,
    pub bumpstop_stiffness_step: f32,
    pub bumpstop_damping_min: f32,
    pub bumpstop_damping_max: f32,
    pub bumpstop_damping_step: f32,
    /// Front/rear hydraulic brake peak pressure (Pa).
    pub max_brake_pressure_front: f32,
    pub max_brake_pressure_rear: f32,
    /// Hydraulic handbrake pressure (Pa) and NGP percentage (`HandbrakePercentage_NGP`).
    pub max_handbrake_pressure: f32,
    pub handbrake_percentage: f32,
    /// Nominal pad friction coefficient (`MidBrakeTempCOF_NGP`, typically `0.55..0.61`).
    pub brake_pad_cof: f32,
    pub front_brake_vel_slope: f32,
    pub rear_brake_vel_slope: f32,
    /// Temperature-dependent brake COF fade & wear model (`RBR!0x00504060` + `0x00503f60`).
    pub brake_fade: BrakeFadeConfig,
    /// Surface-class tyre heat scaling percentages (`TyrePerformancePct{T,G,S}_NGP`, default `100`).
    pub tyre_perf_pct_tarmac: f32,
    pub tyre_perf_pct_gravel: f32,
    pub tyre_perf_pct_snow: f32,
}

impl DriveConfig {
    /// Number of forward gears (typically 5 or 6).
    #[must_use]
    pub fn forward_gear_count(&self) -> usize {
        self.gear_ratios.len().saturating_sub(2)
    }

    /// Overall ratio `omega_engine / omega_wheel` for gear index (`0 = R`, `1 = N`, `2 = 1st`, ...).
    #[must_use]
    pub fn total_ratio(&self, gear_idx: usize) -> f32 {
        self.gear_ratios.get(gear_idx).copied().unwrap_or(0.0)
    }
}

/// Solved 3D McPherson strut and steering tie-rod pose in car `_VF` space
/// (`+X` left, `-Y` forward, `+Z` up), matching `RichardBurnsRally_SSE.exe!0x0053b900`.
#[derive(Debug, Clone, Copy)]
pub struct StrutPose {
    /// Lower ball joint position in `_VF`.
    pub ball_joint_vf: Vec3,
    /// Wheel hub position in `_VF`.
    pub hub_vf: Vec3,
    /// Unit strut axis pointing from lower ball joint toward top mount in `_VF`.
    pub strut_axis_vf: Vec3,
    /// Unit wheel spin axis pointing outward (`+X` on left wheels, `-X` on right wheels).
    pub spin_axis_vf: Vec3,
    /// Unit wheel-left axis (always pointing toward car `+X` left, perpendicular to wheel plane).
    pub wheel_left_vf: Vec3,
    /// Unit wheel forward heading projected horizontally in `_VF` (approximately `-Y`).
    pub wheel_fwd_vf: Vec3,
    /// Dynamic camber angle relative to vehicle frame (radians; negative = top tilted inward).
    pub camber_rad: f32,
    /// Road-wheel steering yaw angle around vehicle `+Z` (radians; positive = turned left).
    pub steer_angle_rad: f32,
}

/// Complete 3D McPherson strut & steering tie-rod kinematic parameters parsed from
/// `<surface>.lsp`, `r_<surface>.lsp`, and `setups/d_<surface>.lsp` (`RBR 0x0053b900` / `0x0053cf30`).
#[derive(Debug, Clone, Copy)]
pub struct StrutKinematicsConfig {
    pub valid: bool,
    pub is_left: bool,
    pub is_steered: bool,
    pub top_mount_vf: Vec3,
    pub joint_mount_vf: Vec3,
    pub joint_axis_vf: Vec3,
    pub wishbone_len: f32,
    pub wishbone_sign: f32,
    pub steer_mount_vf: Vec3,
    pub steer_axis_vf: Vec3,
    pub steer_rod_len: f32,
    pub steer_sign: f32,
    pub rod_mount_sf: Vec3,
    pub hub_point_sf: Vec3,
    pub strut_dim_x: f32,
    /// Effective `StrutDimZ + StrutPlatformHeight` (`0x0053cf30` line 29).
    pub strut_dim_z_eff: f32,
    /// `WheelAxisInclination` (radians; tilts spindle relative to strut axis for static camber).
    pub wheel_axis_inclination: f32,
    pub hub_offset: f32,
}

impl StrutKinematicsConfig {
    /// Solves exact 3D analytic circle-circle McPherson strut + steering tie-rod kinematics
    /// (`RichardBurnsRally_SSE.exe!0x0053b900`), automatically yielding Ackermann steering,
    /// bump steer, caster camber gain, KPI, and dynamic camber curve.
    ///
    /// - `strut_travel`: RBR spring/strut travel (`InnerBumpRubberPos` at full bump .. `OuterBumpRubberPos` at full droop).
    /// - `rack_pos`: linear steering rack displacement along `steer_axis_vf` (m; `0.0` at center).
    ///
    /// Provenance: rbr_sse_non4gb:0x0053b900, rbr_sse_non4gb:0x0053cf30
    #[must_use]
    pub fn solve(&self, strut_travel: f32, rack_pos: f32) -> StrutPose {
        let sign_x = if self.is_left { 1.0f32 } else { -1.0f32 };
        let fallback = StrutPose {
            ball_joint_vf: self.joint_mount_vf,
            hub_vf: self.top_mount_vf - Vec3::new(0.0, 0.0, 0.45),
            strut_axis_vf: Vec3::Z,
            spin_axis_vf: Vec3::new(sign_x, 0.0, 0.0),
            wheel_left_vf: Vec3::X,
            wheel_fwd_vf: Vec3::NEG_Y,
            camber_rad: 0.0,
            steer_angle_rad: 0.0,
        };
        if !self.valid {
            return fallback;
        }

        let top = self.top_mount_vf;
        let jm = self.joint_mount_vf;
        let ja = self.joint_axis_vf.normalize_or(Vec3::NEG_Y);

        // 1. Wishbone circle-circle intersection in plane perpendicular to `joint_axis_vf`.
        let f14 = ja.dot(jm - top);
        let v_jm_to_proj = (top + ja * f14) - jm;
        let d_proj = v_jm_to_proj.length();
        if d_proj < 1e-4 || self.wishbone_len < 1e-3 {
            return fallback;
        }
        let u_rad = v_jm_to_proj / d_proj;
        let u_perp = ja.cross(u_rad);

        let sz_cur = self.strut_dim_z_eff + strut_travel;
        let l_strut = (sz_cur * sz_cur + self.strut_dim_x * self.strut_dim_x).sqrt();
        if l_strut < 1e-3 {
            return fallback;
        }

        let cos_a = ((self.wishbone_len * self.wishbone_len + d_proj * d_proj)
            - (l_strut * l_strut - f14 * f14))
            / (2.0 * self.wishbone_len * d_proj);
        let cos_a = cos_a.clamp(-1.0, 1.0);
        let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt() * self.wishbone_sign;
        let wb_dir = u_rad * cos_a + u_perp * sin_a;
        let ball_joint = jm + wb_dir * self.wishbone_len;

        // Strut unit vector from lower ball joint to top mount (`local_2a0`).
        let s_axis = (top - ball_joint) / l_strut;

        // 2. Strut-frame (`_SF`) projection of tie-rod attachment (`vecStrutRodMount_SF`) and `+X`.
        let sf_u = Vec3::new(self.strut_dim_x / l_strut, 0.0, sz_cur / l_strut);
        let f14_rod = self.rod_mount_sf.dot(sf_u);
        let rod_perp_sf = self.rod_mount_sf - sf_u * f14_rod;
        let r_rod = rod_perp_sf.length();
        if r_rod < 1e-4 || self.steer_rod_len < 1e-3 {
            return fallback;
        }
        let e1_sf = rod_perp_sf / r_rod;
        let e2_sf = sf_u.cross(e1_sf);

        let x_perp_sf = Vec3::X - sf_u * sf_u.x;
        let l_xperp = x_perp_sf.length();
        if l_xperp < 1e-4 {
            return fallback;
        }
        let ex_sf = x_perp_sf / l_xperp;
        let cos_phi = ex_sf.dot(e1_sf);
        let sin_phi = ex_sf.dot(e2_sf);

        // 3. Steering tie-rod circle-circle intersection around `s_axis`.
        let rack_disp = if self.is_steered { rack_pos } else { 0.0 };
        let rack_pt = self.steer_mount_vf + self.steer_axis_vf * rack_disp;
        let strut_rod_center = ball_joint + s_axis * f14_rod;
        let f13 = s_axis.dot(strut_rod_center - rack_pt);
        let v_center_to_rack = (rack_pt + s_axis * f13) - strut_rod_center;
        let d_rack = v_center_to_rack.length();
        if d_rack < 1e-4 {
            return fallback;
        }

        let cos_b = ((d_rack * d_rack + r_rod * r_rod)
            - (self.steer_rod_len * self.steer_rod_len - f13 * f13))
            / (2.0 * d_rack * r_rod);
        let cos_b = cos_b.clamp(-1.0, 1.0);
        let sin_b = (1.0 - cos_b * cos_b).max(0.0).sqrt() * self.steer_sign;
        let u_r = v_center_to_rack / d_rack;
        let u_rp = s_axis.cross(u_r);

        // Rotate from rod-mount plane back to strut-frame `+X` (`local_2b0`), `+Y` (`local_2d0`), `+Z` (`local_200`).
        let c_x = cos_b * cos_phi - sin_b * sin_phi;
        let s_x = cos_b * sin_phi + sin_b * cos_phi;
        let sf_x_vf = (s_axis * sf_u.x + (u_r * c_x + u_rp * s_x) * l_xperp).normalize_or(Vec3::X);
        let sf_y_vf = s_axis.cross(sf_x_vf).normalize_or(Vec3::Y);
        let sf_z_vf = sf_x_vf.cross(sf_y_vf).normalize_or(Vec3::Z);

        // 4. Wheel spindle orientation (`0x0053cf30`: `ha_sf = (cos(incl), 0, sin(incl))`).
        let (sin_i, cos_i) = self.wheel_axis_inclination.sin_cos();
        let spin_axis_vf = (sf_x_vf * cos_i + sf_z_vf * sin_i).normalize_or(Vec3::new(sign_x, 0.0, 0.0));

        // Wheel hub position (`local_2c0 + R_sf * hub_point_sf - spin * HubOffset`).
        let hub_vf = ball_joint
            + sf_x_vf * self.hub_point_sf.x
            + sf_y_vf * self.hub_point_sf.y
            + sf_z_vf * self.hub_point_sf.z
            - spin_axis_vf * self.hub_offset;

        // Outward `spin_axis_vf` points `+X` on left wheels and `-X` on right wheels.
        // `wheel_left_vf` always points toward vehicle `+X` left.
        let wheel_left_vf = if spin_axis_vf.x >= 0.0 {
            spin_axis_vf
        } else {
            -spin_axis_vf
        };
        // Forward wheel heading lies perpendicular to `wheel_left_vf` and vehicle `+Z`, facing `-Y`.
        let wheel_fwd_vf = Vec3::Z
            .cross(wheel_left_vf)
            .normalize_or(Vec3::NEG_Y);
        let wheel_fwd_vf = if wheel_fwd_vf.y > 0.0 {
            -wheel_fwd_vf
        } else {
            wheel_fwd_vf
        };

        // Outward spin tilting UP (`spin.z > 0`) means the top of the wheel leans INWARD -> negative camber!
        let camber_rad = -spin_axis_vf.z.clamp(-1.0, 1.0).asin();
        // Yaw angle around `+Z` relative to `-Y` forward (positive = wheel points toward `+X` left).
        let steer_angle_rad = wheel_fwd_vf.x.atan2(-wheel_fwd_vf.y);

        StrutPose {
            ball_joint_vf: ball_joint,
            hub_vf,
            strut_axis_vf: s_axis,
            spin_axis_vf,
            wheel_left_vf,
            wheel_fwd_vf,
            camber_rad,
            steer_angle_rad,
        }
    }
}

/// Per-wheel geometry, suspension, spring/damper, bumpstop, strut kinematics, and brake hardware config.
#[derive(Debug, Clone, Copy)]
pub struct WheelConfig {
    /// Nominal strut top-mount attachment in car `_VF` space (`+X` left, `-Y` forward, `+Z` up).
    pub top_mount_vf: Vec3,
    /// Nominal wheel hub horizontal position `(x, y)` in car `_VF` space.
    pub hub_xy_vf: [f32; 2],
    /// Nominal resting hub height in car `_VF` space (at 1G static load).
    pub static_hub_z_vf: f32,
    /// Distance from `top_mount_vf.z` down to the wheel hub at full droop (`compression = 0`).
    pub droop_strut_len: f32,
    /// Maximum strut compression travel from full droop to hard bumpstop (m).
    pub max_travel: f32,
    /// RBR `InnerBumpRubberPos` and `OuterBumpRubberPos` (m) bounding `strut_travel`.
    pub inner_bump_pos: f32,
    pub outer_droop_pos: f32,
    pub droop_stiffness: f32,
    /// Exact 3D McPherson strut & steering tie-rod kinematics (`RBR 0x0053b900`).
    pub strut: StrutKinematicsConfig,
    /// Steering arm radial lever length from the kingpin/strut axis to the tie-rod mount (m).
    /// Used to project front-wheel kingpin torque into steering-rack force (`RBR!0x0053e7d2`).
    pub steer_arm_radius_m: f32,
    /// Wheel outer radius (m) (`CarcassRadius_NGP + TreadDepth_NGP` or `EffWheelRadius`).
    pub radius: f32,
    /// Tyre inflation pressure from setup (`Tyre{LF,RF,LB,RB} -> Pressure`, Pa).
    pub tyre_pressure_pa: f32,
    /// Per-wheel NGP tyre overrides (`CarcassWidth_NGP`, `TreadWidth_NGP`, `Performance_NGP`, etc.).
    pub tyre_override: WheelTyreOverride,
    /// Unsprung wheel + hub + brake mass (kg).
    pub unsprung_mass: f32,
    /// Rotational inertia about spin axis (kg·m²).
    pub spin_inertia: f32,
    pub is_steered: bool,
    pub is_front: bool,
    pub is_left: bool,
    /// Main spring rate (N/m), helper spring rate (N/m), helper stroke before coil-bind (m),
    /// and total series compression at coil-bind (m) (`0x0052e090` lines 315-327).
    pub spring_stiffness: f32,
    pub helper_stiffness: f32,
    pub helper_stroke: f32,
    pub helper_travel: f32,
    /// Progressive bumpstop engagement distance from full bump (m), stiffness (N/m), damping (N·s/m).
    pub bumpstop_range: f32,
    pub bumpstop_stiffness: f32,
    pub bumpstop_damping: f32,
    pub bumpstop_rebound_scale: f32,
    pub progressive_bumpstop: bool,
    /// 4-way low/high-speed bump & rebound dampers (`NGP.dll!0x10059fe0`).
    pub damp_bump_ls: f32,
    pub damp_bump_hs: f32,
    pub bump_hs_break: f32,
    pub damp_rebound_ls: f32,
    pub damp_rebound_hs: f32,
    pub rebound_hs_break: f32,
    /// Brake caliper piston area (m²), effective rotor radius (m), and thermal geometry (`NGP.dll!0x10046930`).
    pub brake_piston_area: f32,
    pub brake_radius_eff: f32,
    pub brake_thermal: BrakeThermalWheelConfig,
    /// Strut top-mount impact deformation axes & max travel (`RBR!0x0053ab90`, `0x0053dd30`).
    pub top_mount_deform_up_axis_vf: Vec3,
    pub top_mount_deform_side_axis_vf: Vec3,
    pub top_mount_max_deform_up: f32,
    pub top_mount_max_deform_side: f32,
    /// Strut top-mount force damage threshold & saturation (`TopMountDamageForceThreshold_NGP`, `TopMountDamageMaxForce_NGP`).
    pub top_mount_dmg_force_thresh_n: f32,
    pub top_mount_dmg_force_max_n: f32,
    /// Wheel spindle hub-damage inclination tilt (`AxisInclinationDamageAngle_NGP`, rad; `RBR!0x0053ab00`).
    pub axis_inclination_dmg_angle_rad: f32,
    /// Wheel hub bending-torque damage threshold & saturation (`HubDamageTorqueThreshold_NGP`, `HubDamageMaxTorque_NGP`; `RBR!0x0053ac50`).
    pub hub_dmg_torque_thresh_nm: f32,
    pub hub_dmg_torque_max_nm: f32,
}

/// Car rigid-body collision envelope in car `_VF` space (`+X` left, `-Y` forward, `+Z` up),
/// derived from `common.lsp` `MountedBody` (`CAR_BUMPER_F`, `CAR_BUMPER_B`, `CAR_WING`) and
/// wheel track geometry.
#[derive(Debug, Clone, Copy)]
pub struct ChassisBoundsConfig {
    /// Front bumper extent along `_VF` `-Y` (negative value, e.g. `-3.13 m`).
    pub front_y: f32,
    /// Rear bumper extent along `_VF` `+Y` (positive value, e.g. `+0.58 m`).
    pub rear_y: f32,
    /// Chassis body half-width along `_VF` `±X` (m, e.g. `0.86 m`).
    pub half_width: f32,
    /// Lower sill / underbody clearance Z in `_VF` (m, above wheel ground plane).
    pub bottom_z: f32,
    /// Mid-body beltline / fender Z in `_VF` (m).
    pub beltline_z: f32,
    /// Rollcage / roof corner Z in `_VF` (m).
    pub roof_z: f32,
    /// Front bumper mount point (`CAR_BUMPER_F` `vecBasePoint_PRF`), if defined in `common.lsp`.
    pub front_bumper_vf: Vec3,
    /// Rear bumper mount point (`CAR_BUMPER_B` `vecBasePoint_PRF`), if defined in `common.lsp`.
    pub rear_bumper_vf: Vec3,
    /// Rear wing mount point (`CAR_WING` `vecBasePoint_PRF`), if defined in `common.lsp`.
    pub rear_wing_vf: Vec3,
}

impl Default for ChassisBoundsConfig {
    fn default() -> Self {
        Self {
            front_y: -3.05,
            rear_y: 0.62,
            half_width: 0.86,
            bottom_z: 0.24,
            beltline_z: 0.62,
            roof_z: 1.24,
            front_bumper_vf: Vec3::new(0.0, -3.05, 0.22),
            rear_bumper_vf: Vec3::new(0.0, 0.62, 0.28),
            rear_wing_vf: Vec3::new(0.0, 0.56, 1.00),
        }
    }
}

/// Complete merged car physics configuration ready for [`crate::VehicleSim`].
#[derive(Debug, Clone)]
pub struct CarPhysicsConfig {
    pub name: String,
    pub surface: StageSurface,
    /// Total sprung vehicle mass (kg) (`1.0 / InverseMass`).
    pub mass: f32,
    /// Local principal inertia diagonal `(Ix, Iy, Iz)` in car `_VF` space (kg·m²).
    pub inertia_diag: Vec3,
    /// Center of gravity in car `_VF` space (`+X` left, `-Y` forward, `+Z` up).
    pub cog_vf: Vec3,
    /// Rigid-body chassis collision hull bounds in `_VF` space.
    pub chassis: ChassisBoundsConfig,
    /// Effective wheel radius fallback from `CAR_ROOT`.
    pub eff_wheel_radius: f32,
    /// RBR `MaxSteeringLock` (steering turns each side) and signed `SteeringRackRatio` (m/turn).
    pub max_steering_lock: f32,
    pub steering_rack_ratio: f32,
    /// Calibrated sign (`+1.0` or `-1.0`) so `rack_pos = steer * rack_sign_for_left * max_rack_travel`
    /// always steers road wheels toward `+X` left for `steer > 0`.
    pub rack_sign_for_left: f32,
    /// Maximum road-wheel steering angle (radians) — derived from 3D strut kinematics at full rack lock.
    pub max_steer_angle_rad: f32,
    /// NGP 7.5 `ForceFeedbackSensitivity_NGP` (renamed from stock `MaxFFTorque` by `NGP.dll!0x10042490`).
    /// Acts as the normalization denominator (`RBR!0x004e76c0`), floored at `1.0` (`NGP.dll!0x1003f640`).
    pub ffb_sensitivity_ngp: f32,
    /// Frontal area (m²) and aerodynamic drag coefficient (`Cd`).
    pub front_area: f32,
    pub drag_coeff: f32,
    /// Front and rear aerodynamic downforce at 150 km/h (`41.666668 m/s`, N) (`FrontDownforce_NGP`, `RearDownforce_NGP`).
    pub front_downforce_150kmh: f32,
    pub rear_downforce_150kmh: f32,
    /// Front and rear anti-roll bar stiffness (N/m across left/right compression delta).
    pub front_arb_stiffness: f32,
    pub rear_arb_stiffness: f32,
    /// Four wheels ordered `[LF, RF, LB, RB]`.
    pub wheels: [WheelConfig; 4],
    pub engine: EngineConfig,
    pub drive: DriveConfig,
}

/// Discovery record for one physics pack (either custom under `Physics/` or stock inside `physics.rbz`).
#[derive(Debug, Clone)]
pub struct PhysicsPackSummary {
    pub name: String,
    pub model_hint: Option<String>,
    pub source: CarPhysicsSource,
}

/// Lists all available custom car physics packs under `<game_root>/Physics/` plus stock cars in `physics.rbz`.
#[must_use]
pub fn list_physics_packs(game_root: &Path) -> Vec<PhysicsPackSummary> {
    let mut out = Vec::new();
    let phys_dir = game_root.join("Physics");
    if let Ok(entries) = fs::read_dir(&phys_dir) {
        let mut dirs: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.is_dir() && p.join("common.lsp").is_file())
            .collect();
        dirs.sort();
        for dir in dirs {
            let name = dir
                .file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default();
            let model_hint = read_pack_model_hint(&dir);
            out.push(PhysicsPackSummary {
                name,
                model_hint,
                source: CarPhysicsSource::Directory(dir),
            });
        }
    }

    // Stock cars bundled inside `physics.rbz`.
    for (folder, label) in [
        ("c_xsara", "Citroen Xsara WRC (stock)"),
        ("h_accent", "Hyundai Accent WRC (stock)"),
        ("m_lancer", "Mitsubishi Lancer Evo VII (stock)"),
        ("mg_zr", "MG ZR S1600 (stock)"),
        ("p_206", "Peugeot 206 WRC (stock)"),
        ("s_i2000", "Subaru Impreza 2000 (stock)"),
        ("s_i2003", "Subaru Impreza 2003 (stock)"),
        ("t_coroll", "Toyota Corolla WRC (stock)"),
    ] {
        out.push(PhysicsPackSummary {
            name: label.to_string(),
            model_hint: Some(folder.to_string()),
            source: CarPhysicsSource::Vfs {
                folder: folder.to_string(),
            },
        });
    }

    out
}

/// Resolves the best matching [`CarPhysicsSource`] given either an explicit `--physics` selector
/// (directory path, pack name, or stock folder) or a visual car `.sgc` path (e.g.
/// `"Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"` or `"Cars/xsara/xsara.sgc"`).
pub fn resolve_physics_for_car(
    game_root: &Path,
    car_sgc_hint: Option<&str>,
    physics_override: Option<&str>,
) -> Result<(String, CarPhysicsSource)> {
    if let Some(ov) = physics_override {
        let direct = PathBuf::from(ov);
        if direct.is_dir() && direct.join("common.lsp").is_file() {
            let name = direct
                .file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| ov.to_string());
            return Ok((name, CarPhysicsSource::Directory(direct)));
        }
        let under_phys = game_root.join("Physics").join(ov);
        if under_phys.is_dir() && under_phys.join("common.lsp").is_file() {
            return Ok((ov.to_string(), CarPhysicsSource::Directory(under_phys)));
        }
        // Match against known packs (case-insensitive exact or substring) or stock VFS folders.
        let packs = list_physics_packs(game_root);
        let ov_low = ov.to_ascii_lowercase();
        if let Some(p) = packs.iter().find(|p| p.name.to_ascii_lowercase() == ov_low) {
            return Ok((p.name.clone(), p.source.clone()));
        }
        if let Some(p) = packs.iter().find(|p| {
            matches!(&p.source, CarPhysicsSource::Vfs { folder } if folder.eq_ignore_ascii_case(ov))
        }) {
            return Ok((p.name.clone(), p.source.clone()));
        }
        if let Some(p) = packs
            .iter()
            .find(|p| p.name.to_ascii_lowercase().contains(&ov_low))
        {
            return Ok((p.name.clone(), p.source.clone()));
        }
        return Err(PhysicsError::MissingAsset(format!(
            "physics pack '{ov}' not found under Physics/ or physics.rbz"
        )));
    }

    let packs = list_physics_packs(game_root);
    if let Some(sgc) = car_sgc_hint {
        let normalized = sgc.replace('\\', "/");
        let tokens: Vec<String> = normalized
            .split(['/', '_', '-', '.', ' '])
            .map(str::to_ascii_lowercase)
            .filter(|t| {
                !t.is_empty()
                    && !matches!(
                        t.as_str(),
                        "cars" | "sgc" | "car" | "by" | "ver" | "v1" | "v2" | "v3"
                    )
            })
            .collect();

        // Check direct stock visual folder aliases first if no custom pack beats them.
        let folder_stem = Path::new(&normalized)
            .parent()
            .and_then(|p| p.file_name())
            .map(|s| s.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();

        // Exact stock RBR visual folder -> preferred NGP 7 pack aliases so e.g. `Cars/xsara`
        // selects the AWD `Citroen Xsara WRC 2006` rather than alphabetical `Citroen Xsara Kit Car`.
        let preferred_alias = match folder_stem.as_str() {
            "xsara" => Some("citroen xsara wrc"),
            "accent" => Some("hyundai accent wrc"),
            "lancer_evo_vii" => Some("mitsubishi lancer evo vii"),
            "peugeot_206" => Some("peugeot 206 wrc"),
            "subaru00" => Some("subaru impreza wrc2000"),
            "subaru03" => Some("subaru impreza wrc2003"),
            "corolla" => Some("toyota corolla wrc"),
            "zr" => Some("mg zr"),
            _ => None,
        };
        if let Some(alias) = preferred_alias
            && let Some(p) = packs
                .iter()
                .find(|p| p.name.to_ascii_lowercase().contains(alias))
        {
            return Ok((p.name.clone(), p.source.clone()));
        }

        let mut best: Option<(usize, &PhysicsPackSummary)> = None;
        for pack in &packs {
            let mut score = 0usize;
            let hay_name = pack.name.to_ascii_lowercase();
            let hay_model = pack
                .model_hint
                .as_deref()
                .unwrap_or("")
                .to_ascii_lowercase();
            // Prefer custom NGP 7 packs slightly on ties since they match RSF visual models.
            let is_custom = matches!(pack.source, CarPhysicsSource::Directory(_));
            for tok in &tokens {
                if tok.len() < 2 {
                    continue;
                }
                if hay_name.contains(tok) {
                    score += 4 + tok.len();
                }
                if hay_model.contains(tok) {
                    score += 3 + tok.len();
                }
            }
            // Exact stock folder match (`xsara` -> `c_xsara`, `accent` -> `h_accent`, etc.)
            if !folder_stem.is_empty() && hay_name.contains(&folder_stem) {
                score += 10;
            }
            if score > 0 && is_custom {
                score += 2;
            }
            if score > best.map_or(0, |(s, _)| s) {
                best = Some((score, pack));
            }
        }
        if let Some((_, pack)) = best {
            return Ok((pack.name.clone(), pack.source.clone()));
        }
    }

    // Fallback to stock Xsara WRC inside physics.rbz.
    Ok((
        "Citroen Xsara WRC (stock)".to_string(),
        CarPhysicsSource::Vfs {
            folder: "c_xsara".to_string(),
        },
    ))
}

impl CarPhysicsConfig {
    /// Loads and merges a car's complete NGP 7.5 / RBR physics files for `surface`.
    pub fn load(
        vfs: &RbrVfs,
        name: impl Into<String>,
        source: &CarPhysicsSource,
        surface: StageSurface,
    ) -> Result<Self> {
        let name = name.into();
        let stem = surface.lsp_stem();

        let common_bytes = source
            .read_file(vfs, "common.lsp")
            .map_err(|_| PhysicsError::MissingAsset(format!("{name}/common.lsp")))?;
        let surf_bytes = source
            .read_file(vfs, &format!("{stem}.lsp"))
            .or_else(|_| source.read_file(vfs, "gravel.lsp"))
            .or_else(|_| source.read_file(vfs, "tarmac.lsp"))
            .map_err(|_| PhysicsError::MissingAsset(format!("{name}/{stem}.lsp")))?;
        let range_bytes = source
            .read_file(vfs, &format!("r_{stem}.lsp"))
            .or_else(|_| source.read_file(vfs, "r_gravel.lsp"))
            .or_else(|_| source.read_file(vfs, "r_tarmac.lsp"))
            .ok();
        let setup_bytes = source
            .read_file(vfs, &format!("setups/d_{stem}.lsp"))
            .or_else(|_| source.read_file(vfs, "setups/d_gravel.lsp"))
            .or_else(|_| source.read_file(vfs, "setups/d_tarmac.lsp"))
            .ok();

        let common_doc = LspDocument::parse_bytes(&common_bytes)?;
        let surf_doc = LspDocument::parse_bytes(&surf_bytes)?;
        let range_doc = range_bytes
            .as_deref()
            .map(LspDocument::parse_bytes)
            .transpose()?;
        let setup_doc = setup_bytes
            .as_deref()
            .map(LspDocument::parse_bytes)
            .transpose()?;

        Self::from_documents(
            name,
            surface,
            &common_doc,
            &surf_doc,
            range_doc.as_ref(),
            setup_doc.as_ref(),
        )
    }

    /// Applies an editable/loaded [`rbr_formats::setup::CarSetupDoc`] directly onto this live
    /// physics configuration (suspension springs, 4-way dampers, ARBs, alignment, NGP bumpstops,
    /// hydraulic brake pressures, handbrake, differential maps/preload, and tyre pressures).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048de30, ngp_dll:0x100599d0, ngp_dll:0x10006610, ngp_dll:0x100452e0, ngp_dll:0x1005d0d0
    pub fn apply_setup(&mut self, setup: &rbr_formats::setup::CarSetupDoc) {
        use rbr_formats::setup::{
            CarSetupRanges, NgpDiffTopology, RangeSpec, validate_ngp_setup_bounds,
        };

        let topo_for = |dt: DiffType| match dt {
            DiffType::Active => NgpDiffTopology::Active,
            DiffType::Open | DiffType::None => NgpDiffTopology::Open,
            DiffType::Mechanical | DiffType::Viscous | DiffType::Spool => {
                NgpDiffTopology::Mechanical
            }
        };
        let mut validated = setup.clone();
        let center_topo = if self.drive.drivetrain == DrivetrainType::Awd {
            topo_for(self.drive.center_diff.kind)
        } else {
            NgpDiffTopology::Open
        };
        let front_topo = if matches!(self.drive.drivetrain, DrivetrainType::Awd | DrivetrainType::Fwd)
        {
            topo_for(self.drive.front_diff.kind)
        } else {
            NgpDiffTopology::Open
        };
        let rear_topo = if matches!(self.drive.drivetrain, DrivetrainType::Awd | DrivetrainType::Rwd)
        {
            topo_for(self.drive.rear_diff.kind)
        } else {
            NgpDiffTopology::Open
        };
        let mut ranges = CarSetupRanges::default();
        if self.drive.bumpstop_stiffness_max > 0.0 {
            let min = self.drive.bumpstop_stiffness_min.max(0.0);
            let max = self.drive.bumpstop_stiffness_max.max(min);
            let step = if self.drive.bumpstop_stiffness_step > 0.0 {
                self.drive.bumpstop_stiffness_step
            } else {
                ranges.bumpstop_stiffness_front.step
            };
            let spec = RangeSpec::new(min, max, step);
            ranges.bumpstop_stiffness_front = spec;
            ranges.bumpstop_stiffness_rear = spec;
        }
        if self.drive.bumpstop_damping_max > 0.0 {
            let min = self.drive.bumpstop_damping_min.max(0.0);
            let max = self.drive.bumpstop_damping_max.max(min);
            let step = if self.drive.bumpstop_damping_step > 0.0 {
                self.drive.bumpstop_damping_step
            } else {
                ranges.bumpstop_damping_bump_front.step
            };
            let spec = RangeSpec::new(min, max, step);
            ranges.bumpstop_damping_bump_front = spec;
            ranges.bumpstop_damping_rebound_front = spec;
            ranges.bumpstop_damping_bump_rear = spec;
            ranges.bumpstop_damping_rebound_rear = spec;
        }
        let _ = validate_ngp_setup_bounds(
            &mut validated,
            &ranges,
            center_topo,
            front_topo,
            rear_topo,
        );
        let setup = &validated;

        self.max_steering_lock = setup.max_steering_lock.clamp(0.25, 2.0);
        self.front_arb_stiffness = setup.front_roll_bar_stiffness.max(0.0);
        self.rear_arb_stiffness = setup.rear_roll_bar_stiffness.max(0.0);

        self.drive.front_diff.preload_torque = setup.front_diff_max_torque.max(0.0);
        self.drive.center_diff.preload_torque = setup.center_diff_max_torque.max(0.0);
        self.drive.rear_diff.preload_torque = setup.rear_diff_max_torque.max(0.0);
        self.drive.center_diff_handbrake_release =
            setup.center_diff_handbrake_release.clamp(0.0, 1.0);
        self.drive.left_foot_brake_threshold = setup.left_foot_brake_threshold.clamp(0.0, 1.0);
        self.drive.center_diff.active_map.throttle_lock = setup.center_diff_throttle;
        self.drive.center_diff.active_map.brake_lock = setup.center_diff_brake;
        self.drive.front_diff.active_map.throttle_lock = setup.front_diff_throttle;
        self.drive.front_diff.active_map.brake_lock = setup.front_diff_brake;
        self.drive.rear_diff.active_map.throttle_lock = setup.rear_diff_throttle;
        self.drive.rear_diff.active_map.brake_lock = setup.rear_diff_brake;
        self.drive.front_diff.lock_accel = setup.front_diff_throttle[0].clamp(0.0, 0.99);
        self.drive.front_diff.lock_decel = setup.front_diff_brake[0].clamp(0.0, 0.99);
        self.drive.rear_diff.lock_accel = setup.rear_diff_throttle[0].clamp(0.0, 0.99);
        self.drive.rear_diff.lock_decel = setup.rear_diff_brake[0].clamp(0.0, 0.99);

        self.drive.max_brake_pressure_front = setup.max_brake_pressure_front.max(100_000.0);
        self.drive.max_brake_pressure_rear = setup.max_brake_pressure_rear.max(100_000.0);
        self.drive.handbrake_percentage = setup.handbrake_pct_ngp.clamp(0.05, 1.0);
        self.engine.als_enabled = (setup.engine_features_ngp & 1) != 0;

        for (i, w) in self.wheels.iter_mut().enumerate() {
            let c = setup.corners[i];
            w.spring_stiffness = c.spring_stiffness.max(1_000.0);
            w.helper_stiffness = c.helper_spring_stiffness.max(0.0);
            w.helper_stroke = (c.helper_spring_length - c.helper_spring_min_length).max(0.0);
            w.damp_bump_ls = c.damping_bump.max(100.0);
            w.damp_rebound_ls = c.damping_rebound.max(100.0);
            w.damp_bump_hs = c.damping_bump_high_speed.max(100.0);
            w.bump_hs_break = c.bump_high_speed_break.clamp(0.01, 2.0);
            w.tyre_pressure_pa = c.tyre_pressure_pa.clamp(100_000.0, 450_000.0);
            w.strut.steer_rod_len = c.steering_rod_length.max(0.10);
            w.strut.wheel_axis_inclination = c.wheel_axis_inclination.clamp(-0.35, 0.35);

            if w.is_front {
                if let Some(k) = setup.bumpstop_stiffness_front_ngp {
                    w.bumpstop_stiffness = k.max(10_000.0);
                }
                if let Some(d) = setup.bumpstop_damping_bump_front_ngp {
                    w.bumpstop_damping = d.max(500.0);
                    if let Some(dr) = setup.bumpstop_damping_rebound_front_ngp {
                        w.bumpstop_rebound_scale = (dr / d.max(1.0)).clamp(0.2, 3.0);
                    }
                }
            } else {
                if let Some(k) = setup.bumpstop_stiffness_rear_ngp {
                    w.bumpstop_stiffness = k.max(10_000.0);
                }
                if let Some(d) = setup.bumpstop_damping_bump_rear_ngp {
                    w.bumpstop_damping = d.max(500.0);
                    if let Some(dr) = setup.bumpstop_damping_rebound_rear_ngp {
                        w.bumpstop_rebound_scale = (dr / d.max(1.0)).clamp(0.2, 3.0);
                    }
                }
            }
        }
    }

    /// Extracts the current live configuration back into an editable [`rbr_formats::setup::CarSetupDoc`].
    #[must_use]
    pub fn extract_setup(&self) -> rbr_formats::setup::CarSetupDoc {
        use rbr_formats::setup::{CarSetupDoc, CornerSetup};

        let mut corners = [CornerSetup::default(); 4];
        for (i, w) in self.wheels.iter().enumerate() {
            corners[i] = CornerSetup {
                spring_length: 0.30,
                spring_stiffness: w.spring_stiffness,
                helper_spring_min_length: 0.025,
                helper_spring_length: 0.025 + w.helper_stroke,
                helper_spring_stiffness: w.helper_stiffness,
                damping_bump: w.damp_bump_ls,
                damping_rebound: w.damp_rebound_ls,
                bump_high_speed_break: w.bump_hs_break,
                damping_bump_high_speed: w.damp_bump_hs,
                top_mount_slot: 3,
                steering_rod_length: w.strut.steer_rod_len,
                strut_platform_height: 0.025,
                wheel_axis_inclination: w.strut.wheel_axis_inclination,
                tyre_pressure_pa: w.tyre_pressure_pa,
            };
        }

        CarSetupDoc {
            name: self.name.clone(),
            max_steering_lock: self.max_steering_lock,
            front_roll_bar_stiffness: self.front_arb_stiffness,
            rear_roll_bar_stiffness: self.rear_arb_stiffness,
            front_diff_max_torque: self.drive.front_diff.preload_torque,
            center_diff_max_torque: self.drive.center_diff.preload_torque,
            rear_diff_max_torque: self.drive.rear_diff.preload_torque,
            max_brake_pressure_front: self.drive.max_brake_pressure_front,
            max_brake_pressure_rear: self.drive.max_brake_pressure_rear,
            handbrake_pct_ngp: self.drive.handbrake_percentage,
            bumpstop_stiffness_front_ngp: Some(self.wheels[0].bumpstop_stiffness),
            bumpstop_damping_bump_front_ngp: Some(self.wheels[0].bumpstop_damping),
            bumpstop_damping_rebound_front_ngp: Some(
                self.wheels[0].bumpstop_damping * self.wheels[0].bumpstop_rebound_scale,
            ),
            bumpstop_stiffness_rear_ngp: Some(self.wheels[2].bumpstop_stiffness),
            bumpstop_damping_bump_rear_ngp: Some(self.wheels[2].bumpstop_damping),
            bumpstop_damping_rebound_rear_ngp: Some(
                self.wheels[2].bumpstop_damping * self.wheels[2].bumpstop_rebound_scale,
            ),
            engine_features_ngp: u32::from(self.engine.als_enabled),
            center_diff_handbrake_release: self.drive.center_diff_handbrake_release,
            left_foot_brake_threshold: self.drive.left_foot_brake_threshold,
            center_diff_throttle: self.drive.center_diff.active_map.throttle_lock,
            center_diff_brake: self.drive.center_diff.active_map.brake_lock,
            front_diff_throttle: self.drive.front_diff.active_map.throttle_lock,
            front_diff_brake: self.drive.front_diff.active_map.brake_lock,
            rear_diff_throttle: self.drive.rear_diff.active_map.throttle_lock,
            rear_diff_brake: self.drive.rear_diff.active_map.brake_lock,
            corners,
            ..CarSetupDoc::default()
        }
    }

    /// Parses and merges already-parsed `.lsp` documents into a validated `CarPhysicsConfig`.
    ///
    /// Provenance: ngp_dll:0x100599d0, ngp_dll:0x10042490, ngp_dll:0x10045920
    pub fn from_documents(
        name: String,
        surface: StageSurface,
        common_doc: &LspDocument,
        surf_doc: &LspDocument,
        range_doc: Option<&LspDocument>,
        setup_doc: Option<&LspDocument>,
    ) -> Result<Self> {
        let common_defs = common_doc.def_entries();
        let surf_defs = surf_doc.def_entries();
        let range_root = range_doc.and_then(LspDocument::root_block);
        let setup_root = setup_doc.and_then(LspDocument::root_block);

        let find_def = |def_type: &str, def_name: &str| {
            surf_defs
                .iter()
                .chain(common_defs.iter())
                .find(|d| {
                    d.def_type.eq_ignore_ascii_case(def_type)
                        && d.def_name.eq_ignore_ascii_case(def_name)
                })
                .map(|d| d.as_block())
        };

        let car_common = common_defs
            .iter()
            .find(|d| d.def_type.eq_ignore_ascii_case("Car"))
            .map(|d| d.as_block());
        let car_surf = surf_defs
            .iter()
            .find(|d| d.def_type.eq_ignore_ascii_case("Car"))
            .map(|d| d.as_block());
        let car_body = find_def("CarBody", "CAR_BODY");
        let car_options = range_root.and_then(|r| r.sub_block("CarOptions"));
        let car_setup = setup_root.and_then(|r| r.sub_block("Car"));

        let f64_car = |key: &str| -> Option<f64> {
            car_setup
                .and_then(|b| b.field_f64(key))
                .or_else(|| car_surf.and_then(|b| b.field_f64(key)))
                .or_else(|| car_common.and_then(|b| b.field_f64(key)))
                .or_else(|| car_options.and_then(|b| b.field_f64(key)))
        };

        let inv_mass = f64_car("InverseMass").unwrap_or(1.0 / 1280.0).max(1e-5) as f32;
        let mass = (1.0 / inv_mass).clamp(500.0, 3500.0);

        let inv_inertia = car_surf
            .and_then(|b| b.field_vec3("vecLocalInverseInertiaDiagonal"))
            .or_else(|| car_common.and_then(|b| b.field_vec3("vecLocalInverseInertiaDiagonal")))
            .unwrap_or([1.0 / 1800.0, 1.0 / 450.0, 1.0 / 2000.0]);
        let inertia_diag = Vec3::new(
            (1.0 / inv_inertia[0].max(1e-5) as f32).clamp(200.0, 12_000.0),
            (1.0 / inv_inertia[1].max(1e-5) as f32).clamp(120.0, 8_000.0),
            (1.0 / inv_inertia[2].max(1e-5) as f32).clamp(250.0, 14_000.0),
        );

        let cog_raw = car_body
            .and_then(|b| b.field_vec3("vecCenterOfGravity"))
            .or_else(|| car_options.and_then(|b| b.field_vec3("vecCenterOfGravity")))
            .unwrap_or([0.0, -1.25, 0.35]);
        let cog_vf = Vec3::new(cog_raw[0] as f32, cog_raw[1] as f32, cog_raw[2] as f32);

        let eff_wheel_radius = f64_car("EffWheelRadius").unwrap_or(0.315).clamp(0.20, 0.45) as f32;
        let max_steering_lock = f64_car("MaxSteeringLock").unwrap_or(1.35).abs() as f32;
        let steering_rack_ratio = f64_car("SteeringRackRatio").unwrap_or(-0.043) as f32;
        // Provenance: ngp_dll:0x10042490, ngp_dll:0x1003f640, rbr_sse_non4gb:0x004e76c0
        let ffb_sensitivity_ngp = f64_car("ForceFeedbackSensitivity_NGP")
            .or_else(|| f64_car("MaxFFTorque"))
            .unwrap_or(100.0)
            .max(1.0) as f32;
        let front_area = f64_car("FrontArea").unwrap_or(1.95).clamp(0.8, 4.0) as f32;
        let drag_coeff = f64_car("DragCoefficient").unwrap_or(0.38).clamp(0.15, 1.2) as f32;
        let front_downforce_150kmh =
            f64_car("FrontDownforce_NGP").unwrap_or(0.0).clamp(-500.0, 5000.0) as f32;
        let rear_downforce_150kmh =
            f64_car("RearDownforce_NGP").unwrap_or(0.0).clamp(-500.0, 5000.0) as f32;
        let front_arb_stiffness =
            f64_car("FrontRollBarStiffness").unwrap_or(20_000.0).max(0.0) as f32;
        let rear_arb_stiffness =
            f64_car("RearRollBarStiffness").unwrap_or(20_000.0).max(0.0) as f32;

        // Parse Engine + ControlUnit + EngineOptions + Setup Engine (`Features_NGP` ALS toggle).
        let engine_common = car_common.and_then(|b| b.sub_block("Engine"));
        let engine_surf = car_surf.and_then(|b| b.sub_block("Engine"));
        let engine_opts = range_root.and_then(|r| r.sub_block("EngineOptions"));
        let engine_setup = setup_root.and_then(|r| r.sub_block("Engine"));
        let ctrl_common = car_common.and_then(|b| b.sub_block("ControlUnit"));
        let ctrl_surf = car_surf.and_then(|b| b.sub_block("ControlUnit"));
        let vcu_setup = setup_root.and_then(|r| r.sub_block("VehicleControlUnit"));
        let drive_common = car_common.and_then(|b| b.sub_block("Drive"));
        let drive_surf = car_surf.and_then(|b| b.sub_block("Drive"));
        let drive_opts = range_root.and_then(|r| r.sub_block("DriveOptions"));
        let drive_setup = setup_root.and_then(|r| r.sub_block("Drive"));

        let engine = parse_engine(
            engine_common,
            engine_surf,
            engine_opts,
            engine_setup,
            car_options,
            ctrl_common,
            ctrl_surf,
            drive_common,
            drive_surf,
            drive_opts,
        );

        let (drive, progressive_bumpstops, hs_rebound_front, hs_rebound_rear, bumpstop_front, bumpstop_rear) =
            parse_drive(
                drive_common,
                drive_surf,
                drive_opts,
                drive_setup,
                ctrl_common,
                ctrl_surf,
                vcu_setup,
            );

        // Parse 4 wheels: LF, RF, LB, RB.
        let wheel_specs = [
            ("CAR_WHEEL_LF", "WheelLF", "SpringDamperLF", "WheelOptionsLF", "TyreLF", "LF", true, true),
            ("CAR_WHEEL_RF", "WheelRF", "SpringDamperRF", "WheelOptionsRF", "TyreRF", "RF", true, false),
            ("CAR_WHEEL_LB", "WheelLB", "SpringDamperLB", "WheelOptionsLB", "TyreLB", "LR", false, true),
            ("CAR_WHEEL_RB", "WheelRB", "SpringDamperRB", "WheelOptionsRB", "TyreRB", "RR", false, false),
        ];

        let corner_weight_n = mass * 9.81 * 0.25;
        let mut steer_arm_accum = 0.0f32;
        let mut steer_arm_count = 0usize;
        let mut wheels_vec = Vec::with_capacity(4);
        let bumpstop_limits = (
            drive.bumpstop_stiffness_min,
            drive.bumpstop_stiffness_max,
            drive.bumpstop_damping_min,
            drive.bumpstop_damping_max,
        );

        for (def_name, setup_w_key, setup_sd_key, opt_w_key, setup_tyre_key, brake_tag, is_front, is_left) in
            wheel_specs
        {
            let w_def = find_def("Wheel", def_name);
            let w_setup = setup_root.and_then(|r| r.sub_block(setup_w_key));
            let sd_setup = setup_root.and_then(|r| r.sub_block(setup_sd_key));
            let w_opt = range_root.and_then(|r| r.sub_block(opt_w_key));
            let tyre_setup = setup_root.and_then(|r| r.sub_block(setup_tyre_key));
            let hs_reb = if is_front {
                hs_rebound_front
            } else {
                hs_rebound_rear
            };
            let bs_override = if is_front {
                bumpstop_front
            } else {
                bumpstop_rear
            };
            let (wheel, steer_arm) = parse_wheel(
                w_def,
                w_setup,
                sd_setup,
                w_opt,
                tyre_setup,
                drive_common,
                drive_surf,
                drive_opts,
                brake_tag,
                is_front,
                is_left,
                eff_wheel_radius,
                corner_weight_n,
                progressive_bumpstops,
                hs_reb,
                bs_override,
                bumpstop_limits,
            );
            if is_front && steer_arm > 0.03 {
                steer_arm_accum += steer_arm;
                steer_arm_count += 1;
            }
            wheels_vec.push(wheel);
        }

        let wheels: [WheelConfig; 4] = [wheels_vec[0], wheels_vec[1], wheels_vec[2], wheels_vec[3]];

        // Calibrate steering rack polarity directly against the 3D LF strut kinematics so
        // `steer > 0` (`+1.0` = full left) ALWAYS steers the front wheels toward `+X` left,
        // regardless of front-steer vs rear-steer tie-rod layout or stock SteeringRackRatio sign.
        let rack_travel = max_steering_lock * steering_rack_ratio.abs();
        let (rack_sign_for_left, max_steer_angle_rad) = if wheels[0].strut.valid && rack_travel > 0.005 {
            let mid_travel = 0.5 * (wheels[0].inner_bump_pos + wheels[0].outer_droop_pos);
            let pose_pos = wheels[0].strut.solve(mid_travel, rack_travel);
            let pose_neg = wheels[0].strut.solve(mid_travel, -rack_travel);
            let sign_for_left = if pose_pos.steer_angle_rad >= pose_neg.steer_angle_rad {
                1.0
            } else {
                -1.0
            };
            let full_left_angle = if sign_for_left > 0.0 {
                pose_pos.steer_angle_rad.abs()
            } else {
                pose_neg.steer_angle_rad.abs()
            };
            (sign_for_left, full_left_angle.clamp(0.32, 0.80))
        } else {
            let steer_arm = if steer_arm_count > 0 {
                steer_arm_accum / steer_arm_count as f32
            } else {
                0.115
            };
            let fallback_angle = if rack_travel > 0.01 {
                (rack_travel / steer_arm).clamp(0.35, 0.72).asin()
            } else {
                0.54
            }
            .clamp(0.38, 0.74);
            let sign = if steering_rack_ratio >= 0.0 { -1.0 } else { 1.0 };
            (sign, fallback_angle)
        };

        // Derive authentic rally chassis collision envelope from `MountedBody` definitions
        // (`CAR_BUMPER_F`, `CAR_BUMPER_B`, `CAR_WING` in `common.lsp`) and wheel track geometry.
        let mounted_base = |body_name: &str| -> Option<Vec3> {
            find_def("MountedBody", body_name)
                .and_then(|b| b.field_vec3("vecBasePoint_PRF"))
                .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
        };
        let front_wheel_y = 0.5 * (wheels[0].top_mount_vf.y + wheels[1].top_mount_vf.y);
        let rear_wheel_y = 0.5 * (wheels[2].top_mount_vf.y + wheels[3].top_mount_vf.y);
        let max_track_x = wheels
            .iter()
            .map(|w| w.top_mount_vf.x.abs())
            .fold(0.70f32, f32::max);
        let front_bumper_vf = mounted_base("CAR_BUMPER_F")
            .unwrap_or_else(|| Vec3::new(0.0, front_wheel_y - 0.65, 0.22));
        let rear_bumper_vf = mounted_base("CAR_BUMPER_B")
            .unwrap_or_else(|| Vec3::new(0.0, rear_wheel_y + 0.62, 0.28));
        let rear_wing_vf = mounted_base("CAR_WING")
            .unwrap_or_else(|| Vec3::new(0.0, rear_bumper_vf.y - 0.05, 1.00));
        let chassis = ChassisBoundsConfig {
            front_y: front_bumper_vf.y.min(front_wheel_y - 0.45),
            rear_y: rear_bumper_vf.y.max(rear_wheel_y + 0.40),
            half_width: (max_track_x + 0.14).clamp(0.72, 1.02),
            bottom_z: front_bumper_vf.z.clamp(0.18, 0.34),
            beltline_z: (cog_vf.z + 0.26).clamp(0.54, 0.78),
            roof_z: (rear_wing_vf.z + 0.22).clamp(1.12, 1.38),
            front_bumper_vf,
            rear_bumper_vf,
            rear_wing_vf,
        };

        Ok(Self {
            name,
            surface,
            mass,
            inertia_diag,
            cog_vf,
            chassis,
            eff_wheel_radius,
            max_steering_lock,
            steering_rack_ratio,
            rack_sign_for_left,
            max_steer_angle_rad,
            ffb_sensitivity_ngp,
            front_area,
            drag_coeff,
            front_downforce_150kmh,
            rear_downforce_150kmh,
            front_arb_stiffness,
            rear_arb_stiffness,
            wheels,
            engine,
            drive,
        })
    }
}

#[allow(clippy::too_many_arguments)]
fn parse_engine(
    engine_common: Option<LspBlock<'_>>,
    engine_surf: Option<LspBlock<'_>>,
    engine_opts: Option<LspBlock<'_>>,
    engine_setup: Option<LspBlock<'_>>,
    car_options: Option<LspBlock<'_>>,
    ctrl_common: Option<LspBlock<'_>>,
    ctrl_surf: Option<LspBlock<'_>>,
    drive_common: Option<LspBlock<'_>>,
    drive_surf: Option<LspBlock<'_>>,
    drive_opts: Option<LspBlock<'_>>,
) -> EngineConfig {
    let f64_eng = |key: &str| -> Option<f64> {
        engine_surf
            .and_then(|b| b.field_f64(key))
            .or_else(|| engine_common.and_then(|b| b.field_f64(key)))
            .or_else(|| engine_opts.and_then(|b| b.field_f64(key)))
    };
    let f64_ctrl = |key: &str| -> Option<f64> {
        ctrl_surf
            .and_then(|b| b.field_f64(key))
            .or_else(|| ctrl_common.and_then(|b| b.field_f64(key)))
    };

    let rpm_limit = f64_ctrl("RPMLimit")
        .or_else(|| f64_eng("MaxRPM"))
        .unwrap_or(7500.0)
        .clamp(4500.0, 12_000.0) as f32;
    let idle_rpm = f64_eng("IdleRPM_NGP")
        .or_else(|| f64_eng("IdleRPM"))
        .unwrap_or(1100.0)
        .clamp(600.0, 2500.0) as f32;
    let engine_brake_pct = f64_eng("BrakeCoefficient_NGP").unwrap_or(20.0) as f32;
    let engine_brake_coef = if engine_brake_pct > 1.0 {
        (engine_brake_pct / 100.0).clamp(0.05, 0.55)
    } else {
        engine_brake_pct.clamp(0.05, 0.55)
    };
    let max_torque_ngp = f64_eng("MaxTorque_NGP").map(|v| v as f32);

    // 1. Prefer NGP arbitrary 16-knot torque curve (`Tq_00_RPM_NGP`..`Tq_15_RPM_NGP` + `Tq_00_NGP`..`Tq_15_NGP`).
    let mut curve: Vec<(f32, f32)> = Vec::new();
    if let Some(peak_tq) = max_torque_ngp {
        for i in 0..16 {
            let rpm_key = format!("Tq_{i:02}_RPM_NGP");
            let tq_key = format!("Tq_{i:02}_NGP");
            if let (Some(r), Some(t)) = (f64_eng(&rpm_key), f64_eng(&tq_key)) {
                let t_nm = if t <= 2.5 { t as f32 * peak_tq } else { t as f32 };
                curve.push((r as f32, t_nm.max(0.0)));
            }
        }
    }

    // 2. Fallback: `CarOptions` `Tq00`, `Tq05`, ..., `Tq95` (at 0, 500, ..., 9500 RPM).
    if curve.len() < 4
        && let Some(co) = car_options
    {
        curve.clear();
        for step in 0..=20 {
            let idx = step * 5;
            let key = format!("Tq{idx:02}");
            if let Some(tq) = co.field_f64(&key) {
                curve.push((step as f32 * 500.0, tq.max(0.0) as f32));
            }
        }
    }

    // 3. Fallback: stock RBR volumetric-efficiency curve `VE00..VE15` scaled to rally peak torque.
    if curve.len() < 4 {
        curve.clear();
        let stock_peak = max_torque_ngp.unwrap_or(500.0);
        let mut max_ve = 0.0f32;
        let mut raw = Vec::new();
        for i in 0..16 {
            if let Some(ve) = f64_eng(&format!("VE{i:02}")) {
                let v = ve.max(0.0) as f32;
                max_ve = max_ve.max(v);
                raw.push((i as f32 * (rpm_limit / 14.0), v));
            }
        }
        if max_ve > 0.01 {
            for (r, v) in raw {
                curve.push((r, (v / max_ve) * stock_peak));
            }
        } else {
            curve = vec![
                (0.0, 220.0),
                (2000.0, 340.0),
                (4000.0, 480.0),
                (6000.0, 420.0),
                (rpm_limit, 300.0),
                (rpm_limit + 300.0, 0.0),
            ];
        }
    }

    curve.sort_by(|a, b| a.0.total_cmp(&b.0));
    let max_torque_nm = max_torque_ngp
        .unwrap_or_else(|| curve.iter().map(|&(_, t)| t).fold(0.0f32, f32::max))
        .max(120.0);

    let mut upshift_rpm = [0.0f32; 8];
    let mut downshift_rpm = [0.0f32; 8];
    for g in 0..8 {
        upshift_rpm[g] = f64_ctrl(&format!("Gear{g}Upshift")).unwrap_or(0.0) as f32;
        downshift_rpm[g] = f64_ctrl(&format!("Gear{g}Downshift")).unwrap_or(0.0) as f32;
    }

    let drivetrain_loss = drive_opts
        .and_then(|b| b.field_f64("DriveTrainLoss_NGP"))
        .map_or(0.10, |pct| (pct / 100.0).clamp(0.0, 0.35) as f32);

    let inertia = drive_surf
        .and_then(|b| b.field_f64("EngineInertia"))
        .or_else(|| drive_common.and_then(|b| b.field_f64("EngineInertia")))
        .unwrap_or(0.18)
        .clamp(0.06, 0.60) as f32;

    let engine_type_ngp = f64_eng("EngineType_NGP").map(|v| v.round() as u32);
    let is_turbo = match engine_type_ngp {
        Some(bits) => (bits & 1) != 0,
        None => f64_eng("Turbo").is_some_and(|v| v.abs() > 0.5),
    };
    let als_enabled = is_turbo
        && engine_setup
            .and_then(|b| b.field_f64("Features_NGP"))
            .is_some_and(|v| (v.round() as u32 & 1) != 0);
    let torque_cut = f64_eng("TorqueCut_NGP")
        .unwrap_or(0.50)
        .clamp(0.05, 0.95) as f32;
    let cylinder_volume_m3 = f64_eng("CylinderVolume_NGP")
        .unwrap_or(0.0005)
        .clamp(0.0001, 0.0020) as f32;
    let inlet_pipe_area_m2 = f64_eng("InletPipeArea_NGP")
        .unwrap_or(0.0020)
        .clamp(0.0004, 0.015) as f32;
    let idle_speed_throttle = f64_eng("IdleSpeedThrottle_NGP")
        .unwrap_or(0.12)
        .clamp(0.02, 0.45) as f32;

    let th_def = EngineThermalConfig::default();
    let rad_mass_min = f64_eng("RadiatorCoolantMassLowerBound_NGP")
        .map_or(th_def.radiator_coolant_mass_min_kg, |v| (v as f32).clamp(0.1, 10.0));
    let rad_mass_max = f64_eng("RadiatorCoolantMassUpperBound_NGP")
        .map_or(th_def.radiator_coolant_mass_max_kg, |v| (v as f32).clamp(rad_mass_min, 20.0));
    let mut cyl_oil_max_pressure = th_def.cyl_oil_max_pressure;
    let mut cyl_oil_min_pressure = th_def.cyl_oil_min_pressure;
    let mut cyl_oil_min_flow_pct = th_def.cyl_oil_min_flow_pct;
    for i in 0..4 {
        if let Some(v) = f64_eng(&format!("MaxOilGalleryFlowPressure_{i:02}_NGP")) {
            cyl_oil_max_pressure[i] = (v as f32).max(1_000.0);
        }
        if let Some(v) = f64_eng(&format!("MinOilGalleryFlowPressure_{i:02}_NGP")) {
            cyl_oil_min_pressure[i] = (v as f32).clamp(100.0, cyl_oil_max_pressure[i]);
        }
        if let Some(v) = f64_eng(&format!("MinOilFlowRatePercentage_{i:02}_NGP")) {
            cyl_oil_min_flow_pct[i] = (v as f32).clamp(0.02, 0.50);
        }
    }
    let turbo_oil_max_pressure = f64_eng("TurboMaxOilFlowPressure_NGP")
        .map_or(th_def.turbo_oil_max_pressure, |v| (v as f32).max(1_000.0));
    let turbo_oil_min_pressure = f64_eng("TurboMinOilFlowPressure_NGP")
        .map_or(th_def.turbo_oil_min_pressure, |v| (v as f32).clamp(100.0, turbo_oil_max_pressure));
    let thermal = EngineThermalConfig {
        dissipated_heat_fraction: f64_eng("DissipatedHeatFraction_NGP")
            .map_or(th_def.dissipated_heat_fraction, |v| (v as f32).clamp(0.10, 0.65)),
        engine_mass_kg: f64_eng("EngineMass_NGP")
            .map_or(th_def.engine_mass_kg, |v| (v as f32).clamp(15.0, 180.0)),
        heat_transfer_coeff: f64_eng("EngineHeatTransferCoefficient_NGP")
            .map_or(th_def.heat_transfer_coeff, |v| (v as f32).clamp(500.0, 10_000.0)),
        coolant_duct_area: f64_eng("EngineCoolantDuctArea_NGP")
            .map_or(th_def.coolant_duct_area, |v| (v as f32).clamp(0.2, 3.0)),
        engine_coolant_mass_kg: f64_eng("EngineCoolantHeatStateMassUpperBound_NGP")
            .map_or(th_def.engine_coolant_mass_kg, |v| (v as f32).clamp(0.8, 12.0)),
        thermostat_open_k: f64_eng("ThermostatOpeningTemperature_NGP")
            .map_or(th_def.thermostat_open_k, |v| (v as f32).clamp(330.0, 380.0)),
        water_pump_flow_kg_s: f64_eng("WaterPumpMassFlowRate_NGP")
            .map_or(th_def.water_pump_flow_kg_s, |v| (v as f32).clamp(0.3, 8.0)),
        radiator_coolant_mass_kg: f64_eng("RadiatorCoolantHeatStateMassUpperBound_NGP")
            .map_or(rad_mass_max, |v| (v as f32).clamp(1.5, 18.0)),
        radiator_coolant_mass_min_kg: rad_mass_min,
        radiator_coolant_mass_max_kg: rad_mass_max,
        radiator_area: f64_eng("RadiatorArea_NGP")
            .map_or(th_def.radiator_area, |v| (v as f32).clamp(0.5, 6.0)),
        base_air_cooling: f64_eng("BaseAirCooling_NGP")
            .map_or(th_def.base_air_cooling, |v| (v as f32).clamp(100.0, 3000.0)),
        velocity_air_cooling: f64_eng("VelocityAirCooling_NGP")
            .map_or(th_def.velocity_air_cooling, |v| (v as f32).clamp(5.0, 120.0)),
        oil_capacity_l: f64_eng("OilCapacity_NGP")
            .map_or(th_def.oil_capacity_l, |v| (v as f32).clamp(2.0, 30.0)),
        oil_pump_output: f64_eng("OilPumpOutput_NGP")
            .map_or(th_def.oil_pump_output, |v| (v as f32).clamp(1e-5, 0.01)),
        cyl_oil_max_pressure,
        cyl_oil_min_pressure,
        cyl_oil_min_flow_pct,
        turbo_oil_max_pressure,
        turbo_oil_min_pressure,
        cyl_oil_friction_coeff: f64_eng("CylinderOilFrictionTorqueCoefficient_NGP")
            .map_or(th_def.cyl_oil_friction_coeff, |v| (v as f32).clamp(0.0, 400.0)),
        high_temp_friction_coeff: f64_eng("HighTemperatureFrictionLossTorqueCoefficient_NGP")
            .map_or(th_def.high_temp_friction_coeff, |v| (v as f32).clamp(0.0, 50.0)),
        friction_loss_temp_k: f64_eng("FrictionLossTemperatureThreshold_NGP")
            .map_or(th_def.friction_loss_temp_k, |v| (v as f32).clamp(340.0, 460.0)),
    };

    EngineConfig {
        torque_curve: curve,
        idle_rpm,
        rpm_limit,
        max_torque_nm,
        engine_brake_coef,
        drivetrain_loss,
        inertia,
        is_turbo,
        als_enabled,
        torque_cut,
        cylinder_volume_m3,
        inlet_pipe_area_m2,
        idle_speed_throttle,
        thermal,
        upshift_rpm,
        downshift_rpm,
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct BumpstopAxleOverride {
    stiffness: Option<f32>,
    damping_bump: Option<f32>,
    damping_rebound: Option<f32>,
}

#[allow(clippy::too_many_arguments)]
fn parse_drive(
    drive_common: Option<LspBlock<'_>>,
    drive_surf: Option<LspBlock<'_>>,
    drive_opts: Option<LspBlock<'_>>,
    drive_setup: Option<LspBlock<'_>>,
    ctrl_common: Option<LspBlock<'_>>,
    ctrl_surf: Option<LspBlock<'_>>,
    vcu_setup: Option<LspBlock<'_>>,
) -> (
    DriveConfig,
    bool,
    (f32, f32),
    (f32, f32),
    BumpstopAxleOverride,
    BumpstopAxleOverride,
) {
    let f64_drv = |key: &str| -> Option<f64> {
        drive_setup
            .and_then(|b| b.field_f64(key))
            .or_else(|| drive_surf.and_then(|b| b.field_f64(key)))
            .or_else(|| drive_common.and_then(|b| b.field_f64(key)))
            .or_else(|| drive_opts.and_then(|b| b.field_f64(key)))
    };
    let f64_ctrl = |key: &str| -> Option<f64> {
        vcu_setup
            .and_then(|b| b.field_f64(key))
            .or_else(|| ctrl_surf.and_then(|b| b.field_f64(key)))
            .or_else(|| ctrl_common.and_then(|b| b.field_f64(key)))
            .or_else(|| f64_drv(key))
    };

    let features_ngp = drive_opts
        .and_then(|b| b.field_f64("Features_NGP"))
        .map(|v| v.round() as u32);

    let (drivetrain, center_kind, front_kind, rear_kind, progressive_bumpstops) =
        if let Some(feat) = features_ngp {
            let dt_code = feat & 0xF;
            let dt = match dt_code {
                3 | 4 => DrivetrainType::Fwd,
                5 => DrivetrainType::Rwd,
                _ => DrivetrainType::Awd,
            };
            let (c, f, r) = if dt_code == 1 {
                (DiffType::Active, DiffType::Active, DiffType::Active)
            } else if dt_code == 3 {
                (DiffType::None, DiffType::Active, DiffType::None)
            } else {
                (
                    DiffType::from_nibble((feat >> 4) & 0xF),
                    DiffType::from_nibble((feat >> 8) & 0xF),
                    DiffType::from_nibble((feat >> 12) & 0xF),
                )
            };
            let prog = ((feat >> 16) & 2) != 0;
            (dt, c, f, r, prog)
        } else {
            let drive_type = f64_drv("DriveType").unwrap_or(0.0).round() as i32;
            match drive_type {
                1 => (
                    DrivetrainType::Fwd,
                    DiffType::None,
                    DiffType::Mechanical,
                    DiffType::None,
                    false,
                ),
                2 => (
                    DrivetrainType::Rwd,
                    DiffType::None,
                    DiffType::None,
                    DiffType::Mechanical,
                    false,
                ),
                _ => (
                    DrivetrainType::Awd,
                    DiffType::Active,
                    DiffType::Active,
                    DiffType::Active,
                    false,
                ),
            }
        };

    let vcu_f = |key: &str, default: f32| -> f32 {
        vcu_setup
            .and_then(|b| b.field_f64(key))
            .map_or(default, |v| v as f32)
    };

    let parse_active_map = |prefix: &str, opt_prefix: &str| -> ActiveDiffMap {
        let mut m = ActiveDiffMap::default();
        for i in 0..11 {
            m.throttle_lock[i] = vcu_f(&format!("{prefix}DiffThrottle_{i:02}"), 0.0).clamp(0.0, 1.0);
            m.brake_lock[i] = vcu_f(&format!("{prefix}DiffBrake_{i:02}"), 0.0).clamp(0.0, 1.0);
            m.speed_knots_mps[i] =
                vcu_f(&format!("{prefix}SpeedMapVelocity_{i:02}"), m.speed_knots_mps[i]).max(0.0);
            m.speed_lock[i] = vcu_f(&format!("{prefix}SpeedMapFactor_{i:02}"), 0.0).clamp(0.0, 1.0);
        }
        m.lock_min = drive_opts
            .and_then(|b| b.field_f64(&format!("{opt_prefix}DiffMapLockPctMin_NGP")))
            .map_or(0.0, |v| (v as f32 / 100.0).clamp(0.0, 1.0));
        m.lock_max = drive_opts
            .and_then(|b| b.field_f64(&format!("{opt_prefix}DiffMapLockPctMax_NGP")))
            .map_or(1.0, |v| (v as f32 / 100.0).clamp(m.lock_min, 1.0));
        m
    };

    let center_active_map = parse_active_map("Center", "Center");
    let lf_center_map = parse_active_map("LFCenter", "Center");
    let front_active_map = parse_active_map("Front", "Front");
    let rear_active_map = parse_active_map("Rear", "Rear");

    let center_diff = DiffConfig {
        kind: center_kind,
        preload_torque: f64_drv("CenterDiffMaxTorque").unwrap_or(0.0).max(0.0) as f32,
        lock_accel: vcu_f("CenterDiffThrottle_00", 0.35).clamp(0.0, 0.99),
        lock_decel: vcu_f("CenterDiffBrake_00", 0.25).clamp(0.0, 0.99),
        active_map: center_active_map,
        lf_active_map: Some(lf_center_map),
    };
    let front_diff = DiffConfig {
        kind: front_kind,
        preload_torque: f64_drv("FrontDiffMaxTorque").unwrap_or(0.0).max(0.0) as f32,
        lock_accel: vcu_f("FrontDiffThrottle_00", 0.30).clamp(0.0, 0.99),
        lock_decel: vcu_f("FrontDiffBrake_00", 0.20).clamp(0.0, 0.99),
        active_map: front_active_map,
        lf_active_map: None,
    };
    let rear_diff = DiffConfig {
        kind: rear_kind,
        preload_torque: f64_drv("RearDiffMaxTorque").unwrap_or(0.0).max(0.0) as f32,
        lock_accel: vcu_f("RearDiffThrottle_00", 0.45).clamp(0.0, 0.99),
        lock_decel: vcu_f("RearDiffBrake_00", 0.30).clamp(0.0, 0.99),
        active_map: rear_active_map,
        lf_active_map: None,
    };

    // `TorqueSplit_NGP` applies when `Features_NGP & 0xF == 7` (AWD with torque split):
    // `NGP!0x10045920` assigns `split` to rear wheels and `1 - split` to front wheels.
    let center_torque_split_rear = if features_ngp.is_some_and(|f| (f & 0xF) == 7) {
        drive_opts
            .and_then(|b| b.field_f64("TorqueSplit_NGP"))
            .map_or(0.50, |v| (v as f32 / 100.0).clamp(0.10, 0.90))
    } else {
        0.50
    };

    // Parse GearList00..24 (Pinion, Gear) from DriveOptions.
    let mut gear_table: Vec<(f32, f32)> = Vec::new();
    if let Some(opts) = drive_opts {
        for i in 0..24 {
            let pk = format!("GearList{i:02}Pinion");
            let gk = format!("GearList{i:02}Gear");
            if let (Some(p), Some(g)) = (opts.field_f64(&pk), opts.field_f64(&gk)) {
                gear_table.push((p as f32, g as f32));
            } else {
                gear_table.push((0.0, 0.0));
            }
        }
    }

    let num_gears = f64_drv("NumberOfGears")
        .or_else(|| drive_opts.and_then(|b| b.field_f64("Gears")))
        .unwrap_or(8.0)
        .round()
        .clamp(4.0, 9.0) as usize;

    let ratio_gear_over_pinion = |slot: usize| -> f32 {
        gear_table
            .get(slot)
            .map_or(0.0, |&(p, g)| if p.abs() > 1e-4 { g / p } else { 0.0 })
    };
    let ratio_pinion_over_gear = |slot: usize| -> f32 {
        gear_table
            .get(slot)
            .map_or(1.0, |&(p, g)| if g.abs() > 1e-4 { p / g } else { 1.0 })
    };

    let final_drive_id = f64_drv("FinalDriveId")
        .or_else(|| drive_opts.and_then(|b| b.field_f64("FinalDriveOptionsMin")))
        .unwrap_or(9.0)
        .round() as usize;
    let drop_gear_id = f64_drv("DropGearId")
        .or_else(|| drive_opts.and_then(|b| b.field_f64("DropGearOptionsMin")))
        .unwrap_or(10.0)
        .round() as usize;

    let mut final_drive_ratio = ratio_gear_over_pinion(final_drive_id).abs();
    if final_drive_ratio < 0.2 {
        final_drive_ratio = 3.9;
    }
    let mut drop_gear_ratio = ratio_pinion_over_gear(drop_gear_id).abs();
    if drop_gear_ratio < 0.2 {
        drop_gear_ratio = 1.0;
    }

    let mut gear_ratios = Vec::with_capacity(num_gears);
    for g in 0..num_gears {
        let slot = f64_drv(&format!("GearId{g}")).map(|v| v.round() as usize);
        let raw_ratio = if let Some(s) = slot {
            ratio_gear_over_pinion(s)
        } else {
            // Standard slot order if GearId is omitted: slot 1=R, 2=N, 3..=1st..6th
            ratio_gear_over_pinion(g + 1)
        };
        gear_ratios.push(raw_ratio * final_drive_ratio * drop_gear_ratio);
    }

    // Sanity fallback if gear table was missing (e.g. incomplete custom pack).
    let has_valid_forward = gear_ratios.get(2).is_some_and(|&r| r > 2.0);
    if !has_valid_forward {
        gear_ratios = vec![-12.0, 0.0, 12.5, 8.8, 6.6, 5.2, 4.3, 3.7];
    }

    let max_brake_pressure_front = f64_drv("MaxBrakePressureFront")
        .unwrap_or(4_500_000.0)
        .max(500_000.0) as f32;
    let max_brake_pressure_rear = f64_drv("MaxBrakePressureRear")
        .unwrap_or(2_200_000.0)
        .max(250_000.0) as f32;
    let max_handbrake_pressure = f64_drv("MaxHandbrakePressure")
        .unwrap_or(8_000_000.0)
        .max(500_000.0) as f32;
    let handbrake_percentage = f64_drv("HandbrakePercentage_NGP")
        .unwrap_or(0.65)
        .clamp(0.1, 1.5) as f32;
    let brake_pad_cof = f64_drv("MidBrakeTempCOF_NGP")
        .or_else(|| f64_drv("LowBrakeTempCOF_NGP"))
        .unwrap_or(0.55)
        .clamp(0.25, 0.90) as f32;
    let front_brake_vel_slope = drive_opts
        .and_then(|b| b.field_f64("FrontBrakeVelSlope_NGP"))
        .unwrap_or(0.0027) as f32;
    let rear_brake_vel_slope = drive_opts
        .and_then(|b| b.field_f64("RearBrakeVelSlope_NGP"))
        .unwrap_or(0.0027) as f32;

    let hs_rebound_front = (
        f64_drv("HighSpeedBreakReboundFront_NGP").unwrap_or(0.30) as f32,
        f64_drv("HighSpeedDampingReboundFront_NGP").unwrap_or(0.0) as f32,
    );
    let hs_rebound_rear = (
        f64_drv("HighSpeedBreakReboundRear_NGP").unwrap_or(0.30) as f32,
        f64_drv("HighSpeedDampingReboundRear_NGP").unwrap_or(0.0) as f32,
    );

    // Parse NGP 7.5 brake temperature fade & wear curves (`RBR!0x00504060` + `0x00503f60`).
    let mut brake_fade = BrakeFadeConfig::default();
    let parse_micro_k = |key: &str, default_k: f32| -> f32 {
        f64_drv(key).map_or(default_k, |v| {
            let vf = v as f32;
            if vf > 10_000.0 {
                (vf * 1.0e-6).clamp(200.0, 1800.0)
            } else {
                vf.clamp(200.0, 1800.0)
            }
        })
    };
    brake_fade.temp_low_k = parse_micro_k("BrakeTempThresholdLow_NGP", brake_fade.temp_low_k);
    brake_fade.temp_mid_k = parse_micro_k("BrakeTempThresholdMid_NGP", brake_fade.temp_mid_k)
        .max(brake_fade.temp_low_k + 50.0);
    brake_fade.temp_high_k = parse_micro_k("BrakeTempThresholdHigh_NGP", brake_fade.temp_high_k)
        .max(brake_fade.temp_mid_k + 50.0);
    brake_fade.wear_temp_low_k =
        parse_micro_k("BrakeTempWearThresholdLow_NGP", brake_fade.wear_temp_low_k);
    brake_fade.wear_factor = f64_drv("BrakeWearFactor_NGP")
        .map_or(brake_fade.wear_factor, |v| (v as f32).max(0.0));
    brake_fade.force_wear_factor = f64_drv("BrakeForceWearFactor_NGP")
        .map_or(brake_fade.force_wear_factor, |v| (v as f32).max(0.0));
    brake_fade.cof_low = f64_drv("LowBrakeTempCOF_NGP")
        .map_or(brake_fade.cof_low, |v| (v as f32).clamp(0.05, 0.95));
    brake_fade.cof_mid = f64_drv("MidBrakeTempCOF_NGP")
        .map_or(brake_fade.cof_mid, |v| (v as f32).clamp(0.10, 0.95));
    brake_fade.cof_high = f64_drv("HighBrakeTempCOF_NGP")
        .map_or(brake_fade.cof_high, |v| (v as f32).clamp(0.01, 0.85));
    brake_fade.cof_worn = f64_drv("WornBrakeCOF_NGP")
        .map_or(brake_fade.cof_worn, |v| (v as f32).clamp(0.02, 0.60));
    if let Some(vals) = drive_surf
        .and_then(|b| b.field_values("BrakeWearLimit_NGP"))
        .or_else(|| drive_common.and_then(|b| b.field_values("BrakeWearLimit_NGP")))
    {
        if let Some(lim) = vals.first().and_then(|v| v.as_f64())
            && lim > 1.0
        {
            brake_fade.wear_limit = lim as f32;
        }
        // Three 10-knot unnamed curves immediately follow `BrakeWearLimit_NGP` in `common.lsp`:
        // `[1..11]` warm-up COF, `[11..21]` high-temp fade COF, `[21..31]` wear rate multiplier.
        if vals.len() >= 31 {
            for i in 0..10 {
                if let Some(v) = vals[1 + i].as_f64() {
                    brake_fade.warmup_curve[i] = v as f32;
                }
                if let Some(v) = vals[11 + i].as_f64() {
                    brake_fade.fade_curve[i] = v as f32;
                }
                if let Some(v) = vals[21 + i].as_f64() {
                    brake_fade.wear_curve[i] = v as f32;
                }
            }
        }
    }

    let gear_disengage_time_s = f64_drv("GearActuatorDisengageTime_NGP")
        .unwrap_or(0.025)
        .clamp(0.005, 0.15) as f32;
    let gear_engage_time_s = f64_drv("GearActuatorEngageTime_NGP")
        .unwrap_or(0.050)
        .clamp(0.010, 0.25) as f32;
    let upshift_delay_s = f64_ctrl("UpShiftDelay_NGP")
        .unwrap_or(0.35)
        .clamp(0.05, 1.5) as f32;
    let downshift_delay_s = f64_ctrl("DownShiftDelay_NGP")
        .unwrap_or(0.35)
        .clamp(0.05, 1.5) as f32;
    let clutch_help_decrement = f64_ctrl("ClutchHelpDecrement_NGP")
        .unwrap_or(4.0)
        .clamp(0.25, 25.0) as f32;

    // Per-axle NGP bumpstop setup overrides & range bounds (`NGP.dll!0x100599d0`).
    let bumpstop_stiffness_min = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessMin_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_stiffness_max = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessMax_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_stiffness_step = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessStep_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_damping_min = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingMin_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_damping_max = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingMax_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_damping_step = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingStep_NGP"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let bumpstop_front = BumpstopAxleOverride {
        stiffness: f64_drv("BumpStopStiffnessFront_NGP").map(|v| v as f32),
        damping_bump: f64_drv("BumpStopDampingBumpFront_NGP").map(|v| v as f32),
        damping_rebound: f64_drv("BumpStopDampingReboundFront_NGP").map(|v| v as f32),
    };
    let bumpstop_rear = BumpstopAxleOverride {
        stiffness: f64_drv("BumpStopStiffnessRear_NGP").map(|v| v as f32),
        damping_bump: f64_drv("BumpStopDampingBumpRear_NGP").map(|v| v as f32),
        damping_rebound: f64_drv("BumpStopDampingReboundRear_NGP").map(|v| v as f32),
    };

    let tyre_perf_pct_tarmac = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctT_NGP"))
        .map_or(100.0, |v| (v as f32).clamp(50.0, 150.0));
    let tyre_perf_pct_gravel = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctG_NGP"))
        .map_or(100.0, |v| (v as f32).clamp(50.0, 150.0));
    let tyre_perf_pct_snow = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctS_NGP"))
        .map_or(100.0, |v| (v as f32).clamp(50.0, 150.0));

    let cfg = DriveConfig {
        drivetrain,
        center_diff,
        front_diff,
        rear_diff,
        center_torque_split_rear,
        center_diff_handbrake_release: vcu_f("CenterDiffHandbrakeRelease", 0.5).clamp(0.05, 1.0),
        left_foot_brake_threshold: vcu_f("LeftFootBrakeThreshold", 0.2).clamp(0.05, 0.95),
        gear_ratios,
        final_drive_ratio,
        drop_gear_ratio,
        gearbox_inertia_in: f64_drv("GearBoxInertiaIn").unwrap_or(0.02) as f32,
        gearbox_inertia_out: f64_drv("GearBoxInertiaOut").unwrap_or(0.01) as f32,
        shift_latency_s: f64_drv("ShiftLatency_NGP").unwrap_or(0.10).clamp(0.02, 0.45) as f32,
        gear_disengage_time_s,
        gear_engage_time_s,
        upshift_delay_s,
        downshift_delay_s,
        clutch_help_decrement,
        bumpstop_stiffness_min,
        bumpstop_stiffness_max,
        bumpstop_stiffness_step,
        bumpstop_damping_min,
        bumpstop_damping_max,
        bumpstop_damping_step,
        max_brake_pressure_front,
        max_brake_pressure_rear,
        max_handbrake_pressure,
        handbrake_percentage,
        brake_pad_cof,
        front_brake_vel_slope,
        rear_brake_vel_slope,
        brake_fade,
        tyre_perf_pct_tarmac,
        tyre_perf_pct_gravel,
        tyre_perf_pct_snow,
    };

    (
        cfg,
        progressive_bumpstops,
        hs_rebound_front,
        hs_rebound_rear,
        bumpstop_front,
        bumpstop_rear,
    )
}

#[allow(clippy::too_many_arguments)]
fn parse_wheel(
    w_def: Option<LspBlock<'_>>,
    w_setup: Option<LspBlock<'_>>,
    sd_setup: Option<LspBlock<'_>>,
    w_opt: Option<LspBlock<'_>>,
    tyre_setup: Option<LspBlock<'_>>,
    drive_common: Option<LspBlock<'_>>,
    drive_surf: Option<LspBlock<'_>>,
    drive_opts: Option<LspBlock<'_>>,
    brake_tag: &str,
    is_front: bool,
    is_left: bool,
    eff_wheel_radius: f32,
    corner_weight_n: f32,
    progressive_bumpstop: bool,
    hs_rebound: (f32, f32),
    bs_override: BumpstopAxleOverride,
    bs_limits: (f32, f32, f32, f32),
) -> (WheelConfig, f32) {
    let sd_def = w_def.and_then(|b| b.sub_block("SpringDamper"));
    let tyre_def = w_def.and_then(|b| b.sub_block("Tyre"));

    let sign_x = if is_left { 1.0f32 } else { -1.0f32 };
    let default_y = if is_front { -2.45f32 } else { 0.0f32 };

    let slot = w_setup
        .and_then(|b| b.field_f64("TopMountSlot"))
        .unwrap_or(0.0)
        .round()
        .clamp(0.0, 7.0) as usize;
    let top_mount_raw = w_opt
        .and_then(|b| b.field_vec3(&format!("vecTopMount{slot:02}")))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecTopMount00")))
        .or_else(|| w_def.and_then(|b| b.field_vec3("vecTopMount_VF")))
        .unwrap_or([f64::from(sign_x * 0.55), f64::from(default_y), 0.70]);
    let top_mount_vf = Vec3::new(
        top_mount_raw[0] as f32,
        top_mount_raw[1] as f32,
        top_mount_raw[2] as f32,
    );

    let joint_mount = w_def
        .and_then(|b| b.field_vec3("vecJointMount_VF"))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecJointMount_VF")))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32));
    let joint_axis = w_def
        .and_then(|b| b.field_vec3("vecJointAxis_VF"))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecJointAxis_VF")))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
        .unwrap_or(Vec3::NEG_Y);
    let wishbone_len = w_def
        .and_then(|b| b.field_f64("WishboneLength"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("WishboneLength")))
        .unwrap_or(0.45) as f32;
    let wishbone_sign = w_def
        .and_then(|b| b.field_f64("WishboneSign"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("WishboneSign")))
        .unwrap_or(if is_left { -1.0 } else { 1.0 }) as f32;
    let steer_mount = w_def
        .and_then(|b| b.field_vec3("vecSteeringMount_VF"))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecSteeringMount_VF")))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32));
    let steer_axis = w_def
        .and_then(|b| b.field_vec3("vecSteeringAxis_VF"))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
        .unwrap_or(Vec3::X);
    let steer_rod_len = w_setup
        .and_then(|b| b.field_f64("SteeringRodLength"))
        .or_else(|| w_def.and_then(|b| b.field_f64("SteeringRodLength")))
        .or_else(|| {
            let lo = w_opt.and_then(|b| b.field_f64("SteeringRodMin"))?;
            let hi = w_opt.and_then(|b| b.field_f64("SteeringRodMax"))?;
            Some(0.5 * (lo + hi))
        })
        .unwrap_or(0.0) as f32;
    let steer_sign = w_def
        .and_then(|b| b.field_f64("SteeringSign"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("SteeringSign")))
        .unwrap_or(if is_left { -1.0 } else { 1.0 }) as f32;
    let rod_mount_sf = w_def
        .and_then(|b| b.field_vec3("vecStrutRodMount_SF"))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecStrutRodMount_SF")))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32));
    let hub_sf = w_def
        .and_then(|b| b.field_vec3("vecStrutHubPoint_SF"))
        .or_else(|| w_opt.and_then(|b| b.field_vec3("vecStrutHubPoint_SF")))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
        .unwrap_or(Vec3::new(0.07, 0.0, 0.11));
    let strut_dim_x = w_def
        .and_then(|b| b.field_f64("StrutDimX"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("StrutDimX")))
        .unwrap_or(-0.09) as f32;
    let strut_dim_z = w_def
        .and_then(|b| b.field_f64("StrutDimZ"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("StrutDimZ")))
        .unwrap_or(0.465) as f32;
    let platform_height = w_setup
        .and_then(|b| b.field_f64("StrutPlatformHeight"))
        .unwrap_or(0.0) as f32;
    let wheel_axis_inclination = w_setup
        .and_then(|b| b.field_f64("WheelAxisInclination"))
        .or_else(|| {
            let lo = w_opt.and_then(|b| b.field_f64("WheelAxisInclMin"))?;
            let hi = w_opt.and_then(|b| b.field_f64("WheelAxisInclMax"))?;
            Some(0.5 * (lo + hi))
        })
        .unwrap_or(-0.15) as f32;
    let pos_off_ngp = w_def
        .and_then(|b| b.field_vec3("vecPosOffset_NGP"))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
        .unwrap_or(Vec3::ZERO);

    let (hub_x, hub_y) = if let Some(jm) = joint_mount {
        let outer_x = jm.x - wishbone_sign * wishbone_len;
        let x = outer_x + sign_x * hub_sf.x.abs() + pos_off_ngp.x;
        let y = jm.y + pos_off_ngp.y;
        (x, y)
    } else {
        (top_mount_vf.x + sign_x * 0.22, top_mount_vf.y)
    };

    let steer_arm = rod_mount_sf.map_or(0.115f32, |v| v.y.abs());

    let hub_offset = tyre_def
        .and_then(|b| b.field_f64("HubOffset_NGP"))
        .or_else(|| tyre_def.and_then(|b| b.field_f64("HubOffset")))
        .unwrap_or(0.0) as f32;

    let tyre_override = WheelTyreOverride {
        performance: tyre_def.and_then(|b| b.field_f64("Performance_NGP")).map(|v| v as f32),
        carcass_radius: tyre_def.and_then(|b| b.field_f64("CarcassRadius_NGP")).map(|v| v as f32),
        tread_depth: tyre_def.and_then(|b| b.field_f64("TreadDepth_NGP")).map(|v| v as f32),
        carcass_width: tyre_def.and_then(|b| b.field_f64("CarcassWidth_NGP")).map(|v| v as f32),
        tread_width: tyre_def.and_then(|b| b.field_f64("TreadWidth_NGP")).map(|v| v as f32),
        sidewall_height: tyre_def.and_then(|b| b.field_f64("SideWallHeight_NGP")).map(|v| v as f32),
        tread_coverage: tyre_def.and_then(|b| b.field_f64("TreadCoverage_NGP")).map(|v| v as f32),
        carcass_stiffness_lateral: tyre_def
            .and_then(|b| b.field_f64("CarcassStiffnessLateral_NGP"))
            .map(|v| v as f32),
        carcass_stiffness_torsional: tyre_def
            .and_then(|b| b.field_f64("CarcassStiffnessTorsional_NGP"))
            .map(|v| v as f32),
        carcass_stiffness_vertical: tyre_def
            .and_then(|b| b.field_f64("CarcassStiffnessVertical_NGP"))
            .map(|v| v as f32),
        hub_offset: Some(hub_offset),
    };
    let tyre_pressure_pa = tyre_setup
        .and_then(|b| b.field_f64("Pressure"))
        .unwrap_or(200_000.0)
        .clamp(120_000.0, 380_000.0) as f32;

    let carcass_r = tyre_override.carcass_radius;
    let tread_d = tyre_override.tread_depth.unwrap_or(0.01);
    let radius = carcass_r
        .map_or(eff_wheel_radius, |cr| cr + tread_d)
        .clamp(0.22, 0.44);

    let inv_w_mass = w_def
        .and_then(|b| b.field_f64("InverseMass"))
        .unwrap_or(1.0 / 32.0)
        .max(1e-4) as f32;
    let unsprung_mass = (1.0 / inv_w_mass).clamp(12.0, 70.0);
    // Thin-ring + hub rotational inertia approximation: ~0.65 * m_wheel * r^2
    let spin_inertia = (0.65 * unsprung_mass * radius * radius).clamp(0.7, 3.2);

    let spring_stiffness = sd_setup
        .and_then(|b| b.field_f64("SpringStiffness"))
        .unwrap_or(36_000.0)
        .clamp(10_000.0, 150_000.0) as f32;
    let helper_stiffness = sd_setup
        .and_then(|b| b.field_f64("HelperSpringStiffness"))
        .unwrap_or(0.0)
        .max(0.0) as f32;
    let helper_length = sd_setup
        .and_then(|b| b.field_f64("HelperSpringLength"))
        .unwrap_or(0.06)
        .clamp(0.0, 0.25) as f32;
    let helper_min_length = sd_setup
        .and_then(|b| b.field_f64("HelperSpringMinLength"))
        .unwrap_or(f64::from(helper_length * 0.4))
        .clamp(0.0, f64::from(helper_length)) as f32;
    let helper_stroke = (helper_length - helper_min_length).max(0.0);
    // Exact `0x0052e090` coil-bind point: helper reaches solid height when series force equals
    // `helper_stroke * helper_stiffness`, which occurs at total compression `helper_stroke * (1 + k_h / k_m)`.
    let helper_travel = if helper_stiffness > 1.0 && helper_stroke > 1e-4 {
        (helper_stroke * (1.0 + helper_stiffness / spring_stiffness)).clamp(0.0, 0.25)
    } else {
        0.0
    };

    let inner_bump = sd_def
        .and_then(|b| b.field_f64("InnerBumpRubberPos"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("InnerBumpRubberPos")))
        .unwrap_or(0.15) as f32;
    let outer_droop = sd_def
        .and_then(|b| b.field_f64("OuterBumpRubberPos"))
        .or_else(|| w_opt.and_then(|b| b.field_f64("OuterBumpRubberPos")))
        .unwrap_or(0.34) as f32;
    let droop_stiffness = sd_def
        .and_then(|b| b.field_f64("DroopStiffness"))
        .unwrap_or(600_000.0)
        .clamp(50_000.0, 1_200_000.0) as f32;
    let max_travel = (outer_droop - inner_bump).clamp(0.12, 0.34);

    // Static ride height places the tyre contact patch at z = 0 in `_VF` car space
    // (`static_hub_z_vf = radius`), computing exact static sag through the C0-continuous
    // helper + main spring curve (`0x0052e090`).
    let f_bind = helper_stroke * helper_stiffness;
    let static_sag = if helper_travel > 1e-4 && helper_stiffness > 1.0 {
        let k_series = (spring_stiffness * helper_stiffness) / (spring_stiffness + helper_stiffness);
        if corner_weight_n <= f_bind {
            corner_weight_n / k_series
        } else {
            helper_travel + (corner_weight_n - f_bind) / spring_stiffness
        }
    } else {
        corner_weight_n / spring_stiffness
    }
    .clamp(0.03, max_travel * 0.65);
    let static_hub_z_vf = radius;
    let droop_strut_len = (top_mount_vf.z - static_hub_z_vf + static_sag).clamp(0.28, 0.85);

    let damp_bump_ls = sd_setup
        .and_then(|b| b.field_f64("DampingBump"))
        .unwrap_or(3800.0)
        .clamp(600.0, 18_000.0) as f32;
    let damp_bump_hs = sd_setup
        .and_then(|b| b.field_f64("DampingBumpHighSpeed"))
        .unwrap_or(f64::from(damp_bump_ls * 0.72))
        .clamp(500.0, 18_000.0) as f32;
    let bump_hs_break = sd_setup
        .and_then(|b| b.field_f64("BumpHighSpeedBreak"))
        .unwrap_or(0.30)
        .clamp(0.05, 1.5) as f32;
    let damp_rebound_ls = sd_setup
        .and_then(|b| b.field_f64("DampingRebound"))
        .unwrap_or(4200.0)
        .clamp(600.0, 18_000.0) as f32;
    let (rebound_hs_break, damp_rebound_hs_raw) = hs_rebound;
    let damp_rebound_hs = if damp_rebound_hs_raw > 200.0 {
        damp_rebound_hs_raw.clamp(500.0, 18_000.0)
    } else {
        damp_rebound_ls * 0.75
    };

    let mut bumpstop_stiffness = sd_def
        .and_then(|b| b.field_f64("BumpRubberStiffness"))
        .unwrap_or(240_000.0)
        .clamp(40_000.0, 750_000.0) as f32;
    let mut bumpstop_damping = sd_def
        .and_then(|b| b.field_f64("DampingBumpRubber"))
        .unwrap_or(14_000.0)
        .clamp(1_000.0, 75_000.0) as f32;
    let mut bumpstop_rebound_scale = w_def
        .and_then(|b| b.field_f64("BumpStopRebound_NGP"))
        .unwrap_or(1.0)
        .clamp(0.2, 3.0) as f32;

    // Exact NGP 7.5 per-axle bumpstop setup override (`NGP.dll!0x100599d0`):
    // When range bounds (`BumpStopStiffness{Min,Max}_NGP`, `BumpStopDamping{Min,Max}_NGP`) and
    // per-axle setup keys (`BumpStopStiffness{Front,Rear}_NGP`, `BumpStopDamping{Bump,Rebound}{Front,Rear}_NGP`)
    // are positive, clamp to range and set `bumpstop_rebound_scale = damp_rebound / damp_bump`.
    let (bs_k_min, bs_k_max, bs_c_min, bs_c_max) = bs_limits;
    if let (Some(k_ov), Some(cb_ov), Some(cr_ov)) = (
        bs_override.stiffness,
        bs_override.damping_bump,
        bs_override.damping_rebound,
    ) && k_ov > 0.0
        && cb_ov > 0.0
        && cr_ov > 0.0
    {
        let k_clamped = if bs_k_min > 0.0 && bs_k_max >= bs_k_min {
            k_ov.clamp(bs_k_min, bs_k_max)
        } else {
            k_ov.clamp(20_000.0, 800_000.0)
        };
        let cb_clamped = if bs_c_min > 0.0 && bs_c_max >= bs_c_min {
            cb_ov.clamp(bs_c_min, bs_c_max)
        } else {
            cb_ov.clamp(1_000.0, 80_000.0)
        };
        let cr_clamped = if bs_c_min > 0.0 && bs_c_max >= bs_c_min {
            cr_ov.clamp(bs_c_min, bs_c_max)
        } else {
            cr_ov.clamp(1_000.0, 80_000.0)
        };
        bumpstop_stiffness = k_clamped;
        bumpstop_damping = cb_clamped;
        bumpstop_rebound_scale = (cr_clamped / cb_clamped).clamp(0.2, 3.0);
    }

    // Strut top-mount impact deformation axes & damage thresholds (`RBR!0x0053dd30`, `0x0053ab90`, `0x0053ac50`).
    let top_mount_deform_up_axis_vf = w_def
        .and_then(|b| b.field_vec3("vecTopMountDeformUpAxis_RF"))
        .map_or(Vec3::Z, |v| {
            Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32).normalize_or(Vec3::Z)
        });
    let top_mount_deform_side_axis_vf = w_def
        .and_then(|b| b.field_vec3("vecTopMountDeformSideAxis_RF"))
        .map_or(Vec3::new(-sign_x, 0.0, 0.0), |v| {
            Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32)
                .normalize_or(Vec3::new(-sign_x, 0.0, 0.0))
        });
    let top_mount_max_deform_up = w_def
        .and_then(|b| b.field_f64("TopMountMaxDeformUp"))
        .unwrap_or(0.05)
        .clamp(0.0, 0.20) as f32;
    let top_mount_max_deform_side = w_def
        .and_then(|b| b.field_f64("TopMountMaxDeformSide"))
        .unwrap_or(0.05)
        .clamp(0.0, 0.20) as f32;
    let top_mount_dmg_force_thresh_n = w_def
        .and_then(|b| b.field_f64("TopMountDamageForceThreshold_NGP"))
        .unwrap_or(32_000.0)
        .clamp(5_000.0, 200_000.0) as f32;
    let top_mount_dmg_force_max_n = w_def
        .and_then(|b| b.field_f64("TopMountDamageMaxForce_NGP"))
        .unwrap_or(75_000.0)
        .max(f64::from(top_mount_dmg_force_thresh_n + 5_000.0)) as f32;
    let axis_inclination_dmg_angle_rad = w_def
        .and_then(|b| b.field_f64("AxisInclinationDamageAngle_NGP"))
        .unwrap_or(0.18)
        .clamp(0.02, 0.60) as f32;
    let hub_dmg_torque_thresh_nm = w_def
        .and_then(|b| b.field_f64("HubDamageTorqueThreshold_NGP"))
        .unwrap_or(12_000.0)
        .clamp(1_000.0, 100_000.0) as f32;
    let hub_dmg_torque_max_nm = w_def
        .and_then(|b| b.field_f64("HubDamageMaxTorque_NGP"))
        .unwrap_or(30_000.0)
        .max(f64::from(hub_dmg_torque_thresh_nm + 2_000.0)) as f32;

    let brake_piston_key = format!("BrakePistonArea_{brake_tag}_NGP");
    let brake_radius_key = format!("BrakeRadiusEff_{brake_tag}_NGP");
    let stock_piston_key = if is_front {
        "FrontBrake0PistonArea"
    } else {
        "RearBrake0PistonArea"
    };
    let stock_radius_key = if is_front {
        "FrontBrake0RadiusEff"
    } else {
        "RearBrake0RadiusEff"
    };
    let brake_piston_area = drive_surf
        .and_then(|b| b.field_f64(&brake_piston_key))
        .or_else(|| drive_common.and_then(|b| b.field_f64(&brake_piston_key)))
        .or_else(|| drive_opts.and_then(|b| b.field_f64(stock_piston_key)))
        .unwrap_or(if is_front { 0.0045 } else { 0.0032 })
        .clamp(0.0005, 0.02) as f32;
    let brake_radius_eff = drive_surf
        .and_then(|b| b.field_f64(&brake_radius_key))
        .or_else(|| drive_common.and_then(|b| b.field_f64(&brake_radius_key)))
        .or_else(|| drive_opts.and_then(|b| b.field_f64(stock_radius_key)))
        .unwrap_or(if is_front { 0.145 } else { 0.132 })
        .clamp(0.08, 0.22) as f32;

    let brake_f = |prefix: &str, default: f32| -> f32 {
        let key = format!("{prefix}_{brake_tag}_NGP");
        drive_surf
            .and_then(|b| b.field_f64(&key))
            .or_else(|| drive_common.and_then(|b| b.field_f64(&key)))
            .map_or(default, |v| v as f32)
    };
    let bt_def = BrakeThermalWheelConfig::default();
    let brake_thermal = BrakeThermalWheelConfig {
        mass_kg: brake_f("BrakeMass", bt_def.mass_kg).clamp(2.5, 25.0),
        conv_factor: brake_f("BrakeConvFtr", if is_front { 30.0 } else { 18.0 }).clamp(3.0, 120.0),
        layer_mass_pct: brake_f("BrakeLayerMassPct", bt_def.layer_mass_pct).clamp(0.03, 0.40),
        spec_heat: brake_f("BrakeSpecHeat", bt_def.spec_heat).clamp(250.0, 900.0),
        heat_abs_ratio: brake_f("BrakeHeatAbsRatio", bt_def.heat_abs_ratio).clamp(0.25, 0.98),
        plate_area: brake_f("BrakePlateArea", bt_def.plate_area).clamp(0.02, 0.25),
        vent_area: brake_f("BrakeVentArea", bt_def.vent_area).clamp(0.02, 0.30),
        int_convec: brake_f("BrakeIntConvec", bt_def.int_convec).clamp(200.0, 5000.0),
    };

    let is_steered = w_def
        .and_then(|b| b.field_f64("IsSteered"))
        .map_or(is_front, |v| v.abs() > 0.5);

    let strut_valid = joint_mount.is_some()
        && steer_mount.is_some()
        && rod_mount_sf.is_some()
        && steer_rod_len > 0.05
        && wishbone_len > 0.10;
    let strut = StrutKinematicsConfig {
        valid: strut_valid,
        is_left,
        is_steered,
        top_mount_vf,
        joint_mount_vf: joint_mount.unwrap_or(Vec3::new(sign_x * 0.35, default_y, 0.12)),
        joint_axis_vf: joint_axis,
        wishbone_len,
        wishbone_sign,
        steer_mount_vf: steer_mount.unwrap_or(Vec3::new(sign_x * 0.32, default_y + 0.12, 0.16)),
        steer_axis_vf: steer_axis,
        steer_rod_len,
        steer_sign,
        rod_mount_sf: rod_mount_sf.unwrap_or(Vec3::new(0.0, sign_x * 0.115, 0.05)),
        hub_point_sf: hub_sf,
        strut_dim_x,
        strut_dim_z_eff: strut_dim_z + platform_height,
        wheel_axis_inclination,
        hub_offset,
    };

    (
        WheelConfig {
            top_mount_vf,
            hub_xy_vf: [hub_x, hub_y],
            static_hub_z_vf,
            droop_strut_len,
            max_travel,
            inner_bump_pos: inner_bump,
            outer_droop_pos: outer_droop,
            droop_stiffness,
            strut,
            steer_arm_radius_m: if steer_arm > 0.03 {
                steer_arm.clamp(0.08, 0.25)
            } else {
                0.14
            },
            radius,
            tyre_pressure_pa,
            tyre_override,
            unsprung_mass,
            spin_inertia,
            is_steered,
            is_front,
            is_left,
            spring_stiffness,
            helper_stiffness,
            helper_stroke,
            helper_travel,
            bumpstop_range: 0.045,
            bumpstop_stiffness,
            bumpstop_damping,
            bumpstop_rebound_scale,
            progressive_bumpstop,
            damp_bump_ls,
            damp_bump_hs,
            bump_hs_break,
            damp_rebound_ls,
            damp_rebound_hs,
            rebound_hs_break: rebound_hs_break.clamp(0.05, 1.5),
            brake_piston_area,
            brake_radius_eff,
            brake_thermal,
            top_mount_deform_up_axis_vf,
            top_mount_deform_side_axis_vf,
            top_mount_max_deform_up,
            top_mount_max_deform_side,
            top_mount_dmg_force_thresh_n,
            top_mount_dmg_force_max_n,
            axis_inclination_dmg_angle_rad,
            hub_dmg_torque_thresh_nm,
            hub_dmg_torque_max_nm,
        },
        steer_arm,
    )
}

fn read_pack_model_hint(dir: &Path) -> Option<String> {
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_file() && p.extension().is_none() {
            let text = fs::read_to_string(&p).ok()?;
            for line in text.lines() {
                if line.to_ascii_lowercase().contains("3d model") {
                    let rest = line
                        .split_once("model")
                        .or_else(|| line.split_once("Model"))
                        .map(|(_, r)| r.trim())
                        .unwrap_or(line.trim());
                    if !rest.is_empty() {
                        return Some(rest.to_string());
                    }
                }
            }
        }
    }
    None
}
