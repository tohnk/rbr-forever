//! NGP 7.5 and stock RBR car physics configuration loader.
//!
//! Merges `common.lsp`, `<surface>.lsp`, `r_<surface>.lsp`, and `setups/d_<surface>.lsp`
//! from either a loose custom NGP 7 car pack under `out/rbr_game/Physics/<Pack>/` or one of
//! the 8 stock car folders inside `physics.rbz`.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::Vec3;
use rbr_formats::lsp::{LspBlock, LspDocument};
use rbr_formats::vfs::{CarPhysicsIdentity, CarPhysicsSource, RbrVfs};

use crate::body_collision::ChassisHull;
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
    /// Sanitizes `speed_knots_mps` in place so every knot is finite, non-negative, and
    /// monotonically non-decreasing.
    pub fn sanitize_speed_knots(&mut self) {
        let mut prev = 0.0f32;
        for v in &mut self.speed_knots_mps {
            let finite = if v.is_finite() { v.max(0.0) } else { prev };
            let clamped = finite.clamp(prev, 250.0);
            *v = clamped;
            prev = clamped;
        }
    }

    /// Clamps every knot in `throttle_lock`, `brake_lock`, and `speed_lock` to
    /// `[self.lock_min, self.lock_max]` in place (`NGP.dll!0x1005d0d0`).
    pub fn clamp_knots_to_bounds(&mut self) {
        let lo = if self.lock_min.is_finite() {
            self.lock_min.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let hi = if self.lock_max.is_finite() {
            self.lock_max.clamp(lo, 1.0)
        } else {
            1.0
        };
        self.lock_min = lo;
        self.lock_max = hi;
        for v in &mut self.throttle_lock {
            *v = if v.is_finite() { v.clamp(lo, hi) } else { lo };
        }
        for v in &mut self.brake_lock {
            *v = if v.is_finite() { v.clamp(lo, hi) } else { lo };
        }
        for v in &mut self.speed_lock {
            *v = if v.is_finite() { v.clamp(lo, hi) } else { lo };
        }
        self.sanitize_speed_knots();
    }

    /// Evaluates the VCU active differential lock fraction (`RBR!0x005376e0`), clamping each
    /// knot to `[lock_min, lock_max]` before piecewise-linear interpolation (`NGP.dll!0x1005d0d0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005376e0, ngp_dll:0x1005d0d0
    #[must_use]
    pub fn evaluate(&self, throttle: f32, brake: f32, speed_mps: f32) -> f32 {
        let lo = if self.lock_min.is_finite() {
            self.lock_min.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let hi = if self.lock_max.is_finite() {
            self.lock_max.clamp(lo, 1.0)
        } else {
            1.0
        };
        let thr = if throttle.is_finite() { throttle } else { 0.0 };
        let brk = if brake.is_finite() { brake } else { 0.0 };
        // Exact `RBR!0x0053688b..0x00536895` (`A2-O4-6`): signed speed (no `fabs`) so negative
        // reverse speed clamps at `speed_knots_mps[0]` -> `speed_lock[0]`.
        let spd = if speed_mps.is_finite() {
            speed_mps
        } else {
            0.0
        };
        let t_lock = sample_uniform_11_clamped(&self.throttle_lock, thr, lo, hi);
        let b_lock = sample_uniform_11_clamped(&self.brake_lock, brk, lo, hi);
        let s_lock = sample_nonuniform_11_clamped(&self.speed_knots_mps, &self.speed_lock, spd, lo, hi);
        t_lock.max(b_lock).max(s_lock)
    }
}

#[inline]
fn clamp_knot(v: f32, lo: f32, hi: f32) -> f32 {
    if v.is_finite() { v.clamp(lo, hi) } else { lo }
}

#[inline]
fn sample_uniform_11_clamped(table: &[f32; 11], x01: f32, lo: f32, hi: f32) -> f32 {
    let u = x01.clamp(0.0, 1.0) * 10.0;
    let idx = (u.floor() as usize).min(9);
    let frac = u - idx as f32;
    let y0 = clamp_knot(table[idx], lo, hi);
    let y1 = clamp_knot(table[idx + 1], lo, hi);
    y0 * (1.0 - frac) + y1 * frac
}

#[inline]
fn sample_nonuniform_11_clamped(
    xs: &[f32; 11],
    ys: &[f32; 11],
    x: f32,
    lo: f32,
    hi: f32,
) -> f32 {
    let x0 = if xs[0].is_finite() { xs[0] } else { 0.0 };
    if x <= x0 {
        return clamp_knot(ys[0], lo, hi);
    }
    let mut prev_x = x0;
    for i in 0..10 {
        let next_x = if xs[i + 1].is_finite() {
            xs[i + 1].max(prev_x)
        } else {
            prev_x
        };
        if x <= next_x {
            let span = next_x - prev_x;
            let y0 = clamp_knot(ys[i], lo, hi);
            if span <= 1e-5 {
                return y0;
            }
            let y1 = clamp_knot(ys[i + 1], lo, hi);
            let frac = ((x - prev_x) / span).clamp(0.0, 1.0);
            return y0 * (1.0 - frac) + y1 * frac;
        }
        prev_x = next_x;
    }
    clamp_knot(ys[10], lo, hi)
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

/// Retail `CEngine::CDef::ctor` (`rbr_sse_non4gb:0x0050f5f8..0x0050f928`) default 16-knot
/// `TurboTurbineBackPressure` curve (`(omega_rad_s, pressure_pa)`): `285 kPa` at 500–4000 RPM,
/// stepping down to `156.5 kPa` at 8000 RPM.
pub const DEFAULT_TURBINE_BACKPRESSURE_LUT: [(f32, f32); 16] = [
    (52.359_88, 285_000.0),
    (104.719_76, 285_000.0),
    (157.079_64, 285_000.0),
    (209.439_51, 285_000.0),
    (261.799_4, 285_000.0),
    (314.159_27, 285_000.0),
    (366.519_17, 285_000.0),
    (418.879_03, 285_000.0),
    (471.238_92, 275_000.0),
    (523.598_8, 250_000.0),
    (575.958_7, 225_000.0),
    (628.318_54, 210_000.0),
    (680.678_4, 180_000.0),
    (733.038_3, 169_000.0),
    (785.398_2, 162_500.0),
    (837.758_06, 156_500.0),
];

/// Default 16-knot volumetric-efficiency curve (`(omega_rad_s, ve_01)`) fallback when neither
/// NGP `Tq_00..15_NGP` nor stock `VE00..15` is authored.
pub const DEFAULT_VOLUMETRIC_EFFICIENCY_LUT: [(f32, f32); 16] = [
    (52.359_88, 0.55),
    (104.719_76, 0.65),
    (157.079_64, 0.75),
    (209.439_51, 0.85),
    (261.799_4, 0.92),
    (314.159_27, 0.97),
    (366.519_17, 1.00),
    (418.879_03, 1.00),
    (471.238_92, 0.96),
    (523.598_8, 0.90),
    (575.958_7, 0.84),
    (628.318_54, 0.78),
    (680.678_4, 0.72),
    (733.038_3, 0.66),
    (785.398_2, 0.60),
    (837.758_06, 0.52),
];

/// Retail `CEngine::CDef::ctor` (`rbr_sse_non4gb:0x00517761..0x00517825`, `0x00517c01`)
/// turbocharger rotor, BOV, wastegate, and inlet-pipe parameters with optional NGP `.lsp` overrides.
///
/// Provenance: rbr_sse_non4gb:0x00517761, rbr_sse_non4gb:0x00517d30, ngp_dll:0x1004ac30
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurboConfig {
    /// Turbocharger rotor moment of inertia (`[def+0x18]`, kg·m², default `0.00104`).
    pub inertia_kg_m2: f32,
    /// Linear rotor bearing friction (`[def+0xb8]`, default `0.0`).
    pub friction_linear: f32,
    /// Quadratic rotor bearing/windage friction (`[def+0xc8]`, default `0.0005`).
    pub friction_square: f32,
    /// Multiplier on compressor map flow scale `0.022627499` (`TurboCompressorCoefficient_NGP`, default `1.0`).
    pub compressor_coeff: f32,
    /// Multiplier on turbine map flow scale `0.12` (`TurboTurbineCoefficient_NGP`, default `1.0`).
    pub turbine_coeff: f32,
    /// BOV crack pressure delta `intake.P - p_manifold` (`[def+0x48]`, default `20_000 Pa`).
    pub bov_min_pressure_pa: f32,
    /// BOV full-open pressure delta (`[def+0x58]`, default `40_000 Pa`).
    pub bov_max_pressure_pa: f32,
    /// BOV discharge flow coefficient (`[def+0x68]`, default `1.0e-4`).
    pub bov_coeff: f32,
    /// Wastegate opening band below target backpressure (`NGP!0x10185acc`, default `10_000 Pa`).
    pub wg_min_delta_pa: f32,
    /// Wastegate opening band above target backpressure (`NGP!0x10185ad0`, default `20_000 Pa`).
    pub wg_max_delta_pa: f32,
    /// Wastegate discharge flow coefficient (`[def+0x98]`, default `4.0e-5`).
    pub wg_coeff: f32,
    /// Intercooler/hosing damage leak coefficient (`[def+0x2718]`, default `0.005`).
    pub hosing_damage_loss_coeff: f32,
    /// Inlet pipe flow coefficient (`[def+0x26b8]`, default `3.5`).
    pub inlet_pipe_air_flow_coeff: f32,
    /// 16-knot `(omega_rad_s, target_pressure_pa)` turbine backpressure curve (`[def+0x2444]`).
    pub turbine_backpressure_lut: [(f32, f32); 16],
}

impl Default for TurboConfig {
    fn default() -> Self {
        Self {
            inertia_kg_m2: 0.001_04,
            friction_linear: 0.0,
            friction_square: 0.000_5,
            compressor_coeff: 1.0,
            turbine_coeff: 1.0,
            bov_min_pressure_pa: 20_000.0,
            bov_max_pressure_pa: 40_000.0,
            bov_coeff: 1.0e-4,
            wg_min_delta_pa: 10_000.0,
            wg_max_delta_pa: 20_000.0,
            wg_coeff: 4.0e-5,
            hosing_damage_loss_coeff: 0.005,
            inlet_pipe_air_flow_coeff: 3.5,
            turbine_backpressure_lut: DEFAULT_TURBINE_BACKPRESSURE_LUT,
        }
    }
}

/// Engine torque curve and operating parameters (`NGP.dll!0x1004b9d0`).
#[derive(Debug, Clone)]
pub struct EngineConfig {
    /// Sorted `(rpm, torque_nm)` knots representing full-throttle flywheel torque
    /// (with trailing `i > 0 && Tq_i_NGP <= 0.0` knots omitted per `NGP.dll!0x1004afb2`).
    pub torque_curve: Vec<(f32, f32)>,
    /// Unpruned 16-knot `(omega_rad_s, norm_ve)` table matching `[def + 0x2244..0x2444]` used by
    /// `rbr_engine_intake_thermo_step` (`0x00518275`): holds all 16 `Tq_00..15_NGP` knots on NGP
    /// cars (`NGP.dll!0x1004af92..0x1004afef`) or `VE00..15` on stock cars.
    pub volumetric_efficiency_lut: [(f32, f32); 16],
    /// Retail/NGP turbocharger rotor, BOV, wastegate, and backpressure curve configuration.
    pub turbo: TurboConfig,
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
    /// NGP 7.5 engine flag (`EngineType_NGP & 2 != 0`, `NGP.dll!0x1004ac30`).
    /// When `false` (vanilla stock cars), NGP restores stock auto-clutch (`200..275 rad/s`),
    /// stock clutch capacity (`900.0 N·m`), and stock alive-engine threshold (`40.0 rad/s`).
    pub is_ngp_engine: bool,
    /// Full `EngineType_NGP` bitmask (`NGP.dll!0x1004bcf7`: bit 0 = turbo, bit 1 = NGP clutch/auto-clutch,
    /// bit 3 (`& 8 != 0`) = NGP 7.5 torque/idle/hard-cut model without `boost_mult`).
    pub engine_type_ngp: u32,
    /// Anti-Lag System (ALS) active flag (`RBR!0x0050e498` + `EngineType_NGP & 1`: active on turbo engines).
    pub als_enabled: bool,
    /// Full setup `Engine -> Features_NGP` bitmask (`NGP!0x1004cb70`/`0x100d7520`: bit 0 = `ProgressiveBumpStops`).
    pub engine_features_ngp: u32,
    /// Shift ignition torque cut multiplier (`TorqueCut_NGP`, typically `0.30..0.50`).
    pub torque_cut: f32,
    /// Single-cylinder swept volume (`CylinderVolume_NGP`, m³) and intake tract area (`InletPipeArea_NGP`, m²).
    pub cylinder_volume_m3: f32,
    pub inlet_pipe_area_m2: f32,
    /// Idle-speed controller base throttle opening (`IdleSpeedThrottle_NGP`, `0.02..0.40`).
    pub idle_speed_throttle: f32,
    /// Engine cooling, oil gallery, & radiator thermal parameters.
    pub thermal: EngineThermalConfig,
    /// `[NGP] headGasketDurability` divisor (`NGP.dll!0x100e73a0`, default `1.0`, clamped `>= 1.0`).
    pub head_gasket_durability: f32,
    /// Per-gear upshift/downshift RPM recommendations from `ControlUnit` (indexed by gear 0..8,
    /// where `0 = R`, `1 = N`, `2..=7 = 1st..6th`).
    pub upshift_rpm: [f32; 8],
    pub downshift_rpm: [f32; 8],
}

impl EngineConfig {
    /// Evaluates full-throttle engine flywheel torque (N·m) at `rpm` via piecewise-linear
    /// interpolation, clamping flat to `y[0]` below the first knot and flat to `y.last()` above
    /// the last knot (`NGP.dll!0x1004a7f0`, `0x1004a814..0x1004a827`, `0x1004ccf0`).
    ///
    /// Provenance: ngp_dll:0x1004a7f0, ngp_dll:0x1004ccf0
    #[must_use]
    pub fn sample_full_torque_nm(&self, rpm: f32) -> f32 {
        if !rpm.is_finite() {
            return 0.0;
        }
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
        self.torque_curve.last().map_or(0.0, |&(_, t)| t)
    }
}

/// Gearbox, differentials, and brake hydraulic configuration.
#[derive(Debug, Clone)]
pub struct DriveConfig {
    pub drivetrain: DrivetrainType,
    /// Raw `DriveOptions -> Features_NGP` bitmask (`0x10000` = 4-way dampers, `0x20000` = progressive bumpstops).
    pub features_ngp: u32,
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
    /// Raw `GearList00..31` `(pinion, gear)` teeth pairs from `DriveOptions` for live ratio rebuilds.
    pub gear_table: Vec<(f32, f32)>,
    /// Raw `GearList00..31` `(TorqueMin, TorqueMax)` N·m overload limits from `DriveOptions`
    /// (`RBR!0x00508832`/`0x0050884d`, defaults `-8000.0`/`+10000.0`, consumed by `0x00509120`).
    pub gear_torque_limits: Vec<(f32, f32)>,
    /// Authored/selected gear option indices (`GearId0..7`, `FinalDriveId`, `DropGearId`).
    pub gear_ids: [u32; 8],
    pub final_drive_id: u32,
    pub drop_gear_id: u32,
    pub num_gears: usize,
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

    /// Retail `(torque_min, torque_max)` N·m overload bounds for active gear index (`0=R, 2=1st..`)
    /// resolved via `gear_ids[gear_idx]` into `gear_torque_limits` (`RBR!0x00509120`, defaults
    /// `(-8000.0, 10_000.0)`).
    #[must_use]
    pub fn gear_torque_limits_for_slot(&self, gear_idx: usize) -> (f32, f32) {
        let list_idx = self.gear_ids.get(gear_idx).copied().unwrap_or(0) as usize;
        self.gear_torque_limits
            .get(list_idx)
            .copied()
            .unwrap_or((-8_000.0, 10_000.0))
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
    /// Inverse kingpin tie-rod lever arm (`1 / ((rod_vf × rod_dir) · strut_axis)`, `rbr_sse:0x0053b900`).
    pub inv_arm: f32,
    /// Inverse steering-rack projection (`1 / (steer_axis_vf · rod_dir)`, `rbr_sse:0x0053b900`).
    pub inv_rack: f32,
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
    /// Solves the 3D strut pose (without dynamic hub wobble).
    ///
    /// Provenance: rbr_sse_non4gb:0x0053b900, rbr_sse_non4gb:0x0053cf30
    #[must_use]
    pub fn solve(&self, strut_travel: f32, rack_pos: f32) -> StrutPose {
        self.solve_with_hub_wobble(strut_travel, rack_pos, 0.0, 0.0)
    }

    /// Exact retail `RBR!0x0053a9e0..0x0053aae5` & `0x0053b900..0x0053c800` strut pose solver
    /// including per-tick damaged-hub spin wobble (`amp = 0.07 * clamp(2.0 * hub_damage, -1.0, 1.0)`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0053a9e0, rbr_sse_non4gb:0x0053b900, rbr_sse_non4gb:0x0053c784
    #[must_use]
    pub fn solve_with_hub_wobble(
        &self,
        strut_travel: f32,
        rack_pos: f32,
        hub_damage: f32,
        spin_angle_rad: f32,
    ) -> StrutPose {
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
            inv_arm: 0.0,
            inv_rack: 0.0,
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

        // 4. Wheel spindle orientation (`0x0053cf30` base `(cos(incl), 0, sin(incl))` +
        //    per-tick damaged-hub wobble `RBR!0x0053a9e0..0x0053aae5`, `A2-O2-5`):
        //    when `hub_damage != 0.0`, `amp = 0.07 * clamp(2 * hub_damage, -1, 1)`,
        //    `ha_sf = normalize((cos(incl), 0, sin(incl)) + amp*cos(spin)*(-sin(incl), 0, cos(incl)) + (0, -amp*sin(spin), 0))`.
        let (sin_i, cos_i) = self.wheel_axis_inclination.sin_cos();
        let ha_sf = if hub_damage.is_finite() && hub_damage != 0.0 && spin_angle_rad.is_finite() {
            let amp = 0.07 * (2.0 * hub_damage).clamp(-1.0, 1.0);
            let (sin_s, cos_s) = spin_angle_rad.sin_cos();
            Vec3::new(
                cos_i - amp * cos_s * sin_i,
                -amp * sin_s,
                sin_i + amp * cos_s * cos_i,
            )
            .normalize_or(Vec3::new(cos_i, 0.0, sin_i))
        } else {
            Vec3::new(cos_i, 0.0, sin_i)
        };
        let spin_axis_vf = (sf_x_vf * ha_sf.x + sf_y_vf * ha_sf.y + sf_z_vf * ha_sf.z)
            .normalize_or(Vec3::new(sign_x, 0.0, 0.0));

        // Wheel hub position (`local_2c0 + R_sf * hub_point_sf - spin * HubOffset`, `0x0053c7cd..0x0053c7ff`).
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

        // 5. Exact `rbr_sse:0x0053b900` steering tie-rod mechanical advantage (`inv_arm`, `inv_rack`)
        //    for kingpin-to-rack FFB torque conversion (`rbr_sse:0x0053e7b6..0x0053e7be`).
        let rod_vf = sf_x_vf * self.rod_mount_sf.x
            + sf_y_vf * self.rod_mount_sf.y
            + sf_z_vf * self.rod_mount_sf.z;
        let steering_rod = rack_pt - (ball_joint + rod_vf);
        let rod_dir = steering_rod / self.steer_rod_len;
        let arm = rod_vf.cross(rod_dir).dot(s_axis);
        let rack = self.steer_axis_vf.dot(rod_dir);
        let (inv_arm, inv_rack) = if arm.abs() > 1e-4 && rack.abs() > 1e-4 {
            (1.0 / arm, 1.0 / rack)
        } else {
            (0.0, 0.0)
        };

        StrutPose {
            ball_joint_vf: ball_joint,
            hub_vf,
            strut_axis_vf: s_axis,
            spin_axis_vf,
            wheel_left_vf,
            wheel_fwd_vf,
            camber_rad,
            steer_angle_rad,
            inv_arm,
            inv_rack,
        }
    }
}

/// Per-wheel geometry, suspension, spring/damper, bumpstop, strut kinematics, and brake hardware config.
#[derive(Debug, Clone, Copy)]
pub struct WheelConfig {
    /// Nominal strut top-mount attachment in car `_VF` space (`+X` left, `-Y` forward, `+Z` up).
    pub top_mount_vf: Vec3,
    /// Available top-mount slot coordinates (`vecTopMount00..07` from `WheelOptions*`).
    pub top_mount_slots: [Vec3; 8],
    pub top_mount_slot_count: u8,
    /// Selected top-mount slot index (`TopMountSlot`).
    pub top_mount_slot: u32,
    /// Unshifted base `StrutDimZ` (m) and setup `StrutPlatformHeight` (m).
    pub strut_dim_z: f32,
    pub strut_platform_height: f32,
    /// Nominal physics wheel hub horizontal position `(x, y)` in car `_VF` space (pure suspension
    /// geometry — NEVER shifted by `vecPosOffset_NGP`; `ngp_dll:0x1005f770`, `0x1005e920`).
    pub hub_xy_vf: [f32; 2],
    /// Visual-only NGP wheel position offset `(x, y, 0.0)` in car `_VF` space (`vecPosOffset_NGP`,
    /// `.z` explicitly zeroed per `ngp_dll:0x1005f770` & `0x10041fe0`). Used strictly for visual
    /// pose and contact skidmarks/particles (`0x1005f920`), NEVER for physics forces or raycasts.
    pub visual_pos_offset_ngp_vf: Vec3,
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
    /// Main spring free length (`SpringLength`, m), helper spring free & coil-bound lengths (m),
    /// main/helper spring rates (N/m), helper stroke before coil-bind (m), and total series
    /// compression at coil-bind (m) (`RBR!0x0052e090`).
    pub spring_length: f32,
    pub helper_spring_min_length: f32,
    pub helper_spring_length: f32,
    pub spring_stiffness: f32,
    pub helper_stiffness: f32,
    pub helper_stroke: f32,
    pub helper_travel: f32,
    /// Progressive bumpstop engagement distance (`0.05 - platform_height`, m), stiffness (N/m), damping (N·s/m).
    pub bumpstop_range: f32,
    pub bumpstop_stiffness: f32,
    pub bumpstop_damping: f32,
    pub bumpstop_rebound_scale: f32,
    pub progressive_bumpstop: bool,
    /// 4-way low/high-speed bump & rebound dampers (`NGP.dll!0x100599d0` / `0x10059fe0`).
    pub damp_bump_ls: f32,
    pub damp_bump_hs: f32,
    pub bump_hs_break: f32,
    pub damp_rebound_ls: f32,
    pub damp_rebound_hs: f32,
    pub rebound_hs_break: f32,
    /// True ONLY when `(Features_NGP & 0x10000) != 0` and both high-speed rebound break & damping
    /// are positive (`NGP.dll!0x100599d0` lines 171-176).
    pub hs_rebound_enabled: bool,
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

/// Output of one suspension spring / 4-way damper / bumpstop evaluation (`RBR!0x0052e090`,
/// `RBR!0x0052dbd0`, `NGP.dll!0x10059fe0`).
#[derive(Debug, Clone, Copy, Default)]
pub struct SuspensionEval {
    /// Spring force along strut axis (N; positive pushes chassis up).
    pub spring_force_n: f32,
    /// True while main and helper springs are acting in series (before helper coil-bind).
    pub helper_active: bool,
    /// Damper force along strut axis (N; positive resists bump compression, negative resists rebound).
    pub damper_force_n: f32,
    /// High-speed damper offset term matching `RBR!0x0052e090` output 2 (N).
    pub damper_offset_n: f32,
    /// Effective damper slope `C` matching `RBR!0x0052e090` output 3 (N·s/m).
    pub damper_coeff_ns_m: f32,
    /// Bumpstop / outer-droop rubber spring force (N; positive on inner bumpstop, negative on outer droop stop).
    pub bumpstop_spring_n: f32,
    /// Bumpstop / outer-droop rubber damping force (N).
    pub bumpstop_damp_n: f32,
    /// Effective bumpstop / outer-droop damping slope `fVar6` matching `RBR!0x0052e090` line 394
    /// (`*param_6 = fVar6 + fVar13`, N·s/m) for the implicit unsprung strut velocity denominator.
    pub bumpstop_damp_coeff_ns_m: f32,
}

impl WheelConfig {
    /// Evaluates exact RBR 1.02 + NGP 7.5 spring (`SpringLength` + helper series/coil-bind),
    /// 4-way damper (with gated high-speed rebound & asymmetric fade), and native bumpstop /
    /// outer-droop stop (`cpos = strut_travel + strut_platform_height`).
    ///
    /// - `strut_travel`: RBR strut length coordinate (`InnerBumpRubberPos..OuterBumpRubberPos`, m).
    /// - `ext_rate`: extension velocity (`d(strut_travel)/dt`, m/s; negative = bump/compressing,
    ///   positive = rebound/extending).
    /// - `damper_fade`: damper damage fade in `[0.0, 1.0]`.
    ///
    /// Provenance: rbr_sse_non4gb:0x0052dd70, rbr_sse_non4gb:0x0052e090, rbr_sse_non4gb:0x0052dbd0, ngp_dll:0x100599d0, ngp_dll:0x10059fe0
    #[must_use]
    pub fn evaluate_suspension(
        &self,
        strut_travel: f32,
        ext_rate: f32,
        damper_fade: f32,
    ) -> SuspensionEval {
        // 1. Exact `RBR!0x0052e090` lines 14-39: series helper + main spring with `SpringLength`.
        let f_main_alone =
            (self.spring_length - (strut_travel - self.helper_spring_min_length)) * self.spring_stiffness;
        let (spring_force_n, helper_active) = if self.helper_stiffness > 1.0
            && self.helper_spring_length > self.helper_spring_min_length + 1e-6
        {
            let f_helper_bind =
                (self.helper_spring_length - self.helper_spring_min_length) * self.helper_stiffness;
            if f_helper_bind > f_main_alone {
                let k_series = (self.spring_stiffness * self.helper_stiffness)
                    / (self.spring_stiffness + self.helper_stiffness);
                (
                    k_series * (self.helper_spring_length + self.spring_length - strut_travel),
                    true,
                )
            } else {
                (f_main_alone, false)
            }
        } else {
            (f_main_alone, false)
        };

        // 2. Exact NGP 7.5 4-way damper slope switch (`NGP.dll!0x1005a1b3–0x1005a259` ->
        //    `RBR!0x0052e090`) with `RBR!0x0052dbd0` asymmetric fade (`0.7 / 0.8 / 0.3 / 0.4`).
        //    At or beyond the breakpoint (`ext_rate <= -bump_hs_break` or
        //    `ext_rate >= rebound_hs_break`), NGP replaces the low-speed coefficient with the
        //    high-speed coefficient and zeros the breakpoint before calling `0x0052e090`,
        //    leaving `damper_offset_n = 0.0`.
        let fade = damper_fade.clamp(0.0, 1.0);
        let (damper_offset_n, damper_coeff_ns_m) = if ext_rate < 0.0 {
            // Exact `rbr_sse:0x0052ddec..0x0052ddfc`: faded low-speed bump damping floors at 400 N·s/m.
            let ls_c = (self.damp_bump_ls * (1.0 - 0.7 * fade)).max(400.0);
            let hs_c = self.damp_bump_hs * (1.0 - 0.8 * fade);
            if self.bump_hs_break > 0.0 && ext_rate <= -self.bump_hs_break && hs_c > 0.0 {
                (0.0, hs_c)
            } else if self.bump_hs_break > 0.0 && ext_rate < -self.bump_hs_break {
                // Exact `NGP!0x1005a228 -> RBR!0x0052e162` fallthrough when `hs_c <= 0.0`:
                // continuous piecewise-linear plateau `offset = (ls_c - hs_c) * break`, `slope = hs_c`.
                ((ls_c - hs_c) * self.bump_hs_break, hs_c)
            } else {
                (0.0, ls_c)
            }
        } else {
            let ls_c = self.damp_rebound_ls * (1.0 - 0.3 * fade);
            let hs_c = self.damp_rebound_hs * (1.0 - 0.4 * fade);
            if self.hs_rebound_enabled
                && self.rebound_hs_break > 0.0
                && ext_rate >= self.rebound_hs_break
                && hs_c > 0.0
            {
                (0.0, hs_c)
            } else if self.hs_rebound_enabled
                && self.rebound_hs_break > 0.0
                && ext_rate > self.rebound_hs_break
            {
                // Exact `NGP!0x1005a248 -> RBR!0x0052e19c` fallthrough when `hs_c <= 0.0`.
                ((hs_c - ls_c) * self.rebound_hs_break, hs_c)
            } else {
                (0.0, ls_c)
            }
        };
        let damper_force_n = damper_offset_n - damper_coeff_ns_m * ext_rate;

        // 3. Exact native bumpstop & outer-droop stop (`RBR!0x0053e51e`, `0x0052e1dd–0x0052e283`,
        //    `NGP!0x10059fe0` lines 39-105): contact coordinate is `cpos = strut_travel + platform_height`.
        let cpos = strut_travel + self.strut_platform_height;
        let (bumpstop_spring_n, bumpstop_damp_n, bumpstop_damp_coeff_ns_m) =
            if cpos < self.inner_bump_pos {
                let pen = self.inner_bump_pos - cpos;
                let prog_range = if self.strut_platform_height >= 0.0
                    && self.strut_platform_height <= 0.05
                {
                    (0.05 - self.strut_platform_height).max(0.0)
                } else {
                    0.0
                };
                let in_prog_zone = pen > 0.0 && prog_range > 0.0 && pen <= prog_range;
                let frac = if self.progressive_bumpstop && in_prog_zone {
                    (pen / prog_range).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let k_bs = self.bumpstop_stiffness * frac;
                let c_bs_base = self.bumpstop_damping * frac.sqrt();
                let f_bs_spring = (pen * k_bs).max(0.0);
                let (f_bs_damp, c_bs_eff) = if ext_rate < 0.0 {
                    // In `0x1005a0c8..0x1005a18a` (`0 < pen <= prog_range`), NGP divides by 0.3 before
                    // `0x0052e20b` multiplies by 0.3 -> full `c_bs_base`; beyond it, raw `0x0052e20b`
                    // applies `0.3 * c_bs_base`.
                    let c_bump = if in_prog_zone {
                        c_bs_base
                    } else {
                        c_bs_base * 0.3
                    };
                    (-ext_rate * c_bump, c_bump)
                } else {
                    // Exact `NGP.dll!0x100f77d6` patches `rbr_sse:0x0052e22b` (`ja` -> `jmp`),
                    // unconditionally removing vanilla 1.02's `f_bs_spring / ext_rate` rebound cap.
                    let c_reb = if in_prog_zone && self.bumpstop_rebound_scale > 0.0 {
                        c_bs_base * self.bumpstop_rebound_scale
                    } else {
                        c_bs_base
                    };
                    (-ext_rate * c_reb, c_reb)
                };
                (f_bs_spring, f_bs_damp, c_bs_eff.max(0.0))
            } else if cpos > self.outer_droop_pos {
                let pen_droop = cpos - self.outer_droop_pos;
                let f_droop_spring = -pen_droop * self.droop_stiffness;
                let (f_droop_damp, c_droop_eff) = if ext_rate > 0.0 {
                    let c_d = self.bumpstop_damping * 0.3;
                    (-ext_rate * c_d, c_d)
                } else {
                    // Exact `NGP.dll!0x100f7850` patches `rbr_sse:0x0052e279` (`ja` -> `jmp`),
                    // removing vanilla 1.02's `f_droop_spring / ext_rate` compression cap.
                    (-ext_rate * self.bumpstop_damping, self.bumpstop_damping)
                };
                (f_droop_spring, f_droop_damp, c_droop_eff.max(0.0))
            } else {
                (0.0, 0.0, 0.0)
            };

        SuspensionEval {
            spring_force_n,
            helper_active,
            damper_force_n,
            damper_offset_n,
            damper_coeff_ns_m,
            bumpstop_spring_n,
            bumpstop_damp_n,
            bumpstop_damp_coeff_ns_m,
        }
    }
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

/// Plastic-deformable deadband stop spring for a 1-DOF [`HingedBodyConfig`] (`Spring0*`,
/// `rbr_sse_non4gb:0x0051cf10`, `0x0051ea80`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HingedStopSpringConfig {
    /// Spring mode (`0` = disabled, `2` = plastic-deformable deadband stop on all 110 shipped cars).
    pub spring_type: u32,
    /// Center/rest position of the deadband window (rad, `Spring0Pos`).
    pub position: f32,
    /// Elastic stiffness outside the deadband (N·m/rad, `Spring0Stiff`).
    pub stiffness: f32,
    /// Viscous damping outside the deadband (N·m·s/rad, `Spring0Damp`).
    pub damping: f32,
    /// Plastic yield displacement limit (rad, `Spring0MaxDisp`).
    pub max_displacement: f32,
    /// Upper half-width of the deadband window (rad, `Spring0Span`).
    pub span: f32,
}

impl Default for HingedStopSpringConfig {
    fn default() -> Self {
        Self {
            spring_type: 0,
            position: 0.0,
            stiffness: 0.0,
            damping: 0.0,
            max_displacement: 0.0,
            span: 0.0,
        }
    }
}

/// Complete 1-DOF hinged panel parameters parsed from `common.lsp` `HingedBody` (`CAR_DOOR_L`,
/// `CAR_DOOR_R`, `CAR_BONNET`, `CAR_EXHAUSTPIPE`; `rbr_sse_non4gb:0x007caa40..0x007cac20`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HingedBodyConfig {
    pub body_id: u32,
    pub hinge_axis_rf: Vec3,
    pub zero_axis_rf: Vec3,
    pub hinge_point_rf: Vec3,
    pub hinge_axis_bf: Vec3,
    pub zero_axis_bf: Vec3,
    pub hinge_point_bf: Vec3,
    pub face_normal_bf: Vec3,
    pub face_area: f32,
    pub min_angle: f32,
    pub max_angle: f32,
    pub default_angle: f32,
    pub restitution: f32,
    pub inverse_mass: f32,
    pub inv_inertia_diag: Vec3,
    pub inertia_hinge_axis: f32,
    pub spring_rate: f32,
    pub damping: f32,
    pub unlocked: bool,
    pub break_chain: bool,
    pub stop_spring: HingedStopSpringConfig,
}

impl HingedBodyConfig {
    /// Authentic retail fallback parameters for each hinged body index
    /// (`0=DoorLeft, 1=DoorRight, 2=Bonnet, 3=Exhaust`) when `common.lsp` omits the block.
    #[must_use]
    pub fn default_for_id(body_id: u32) -> Self {
        match body_id {
            0 => Self {
                body_id: 0,
                hinge_axis_rf: Vec3::Z,
                zero_axis_rf: Vec3::Y,
                hinge_point_rf: Vec3::new(0.80, -2.15, 0.50),
                hinge_axis_bf: Vec3::X,
                zero_axis_bf: Vec3::Y,
                hinge_point_bf: Vec3::new(0.0, -0.50, 0.0),
                face_normal_bf: Vec3::NEG_Z,
                face_area: 1.0,
                min_angle: -2.1,
                max_angle: 0.01,
                default_angle: 0.01,
                restitution: 0.05,
                inverse_mass: 0.05,
                inv_inertia_diag: Vec3::ONE,
                inertia_hinge_axis: 5.0,
                spring_rate: 0.0,
                damping: 0.0,
                unlocked: false,
                break_chain: false,
                stop_spring: HingedStopSpringConfig {
                    spring_type: 2,
                    position: -0.75,
                    stiffness: 2000.0,
                    damping: 20.0,
                    max_displacement: 0.07,
                    span: 0.70,
                },
            },
            1 => Self {
                body_id: 1,
                hinge_axis_rf: Vec3::NEG_Z,
                zero_axis_rf: Vec3::Y,
                hinge_point_rf: Vec3::new(-0.80, -2.15, 0.50),
                hinge_axis_bf: Vec3::X,
                zero_axis_bf: Vec3::Y,
                hinge_point_bf: Vec3::new(0.0, -0.50, 0.0),
                face_normal_bf: Vec3::NEG_Z,
                face_area: 1.0,
                min_angle: -2.1,
                max_angle: 0.01,
                default_angle: 0.01,
                restitution: 0.05,
                inverse_mass: 0.05,
                inv_inertia_diag: Vec3::ONE,
                inertia_hinge_axis: 5.0,
                spring_rate: 0.0,
                damping: 0.0,
                unlocked: false,
                break_chain: false,
                stop_spring: HingedStopSpringConfig {
                    spring_type: 2,
                    position: -0.75,
                    stiffness: 2000.0,
                    damping: 20.0,
                    max_displacement: 0.07,
                    span: 0.70,
                },
            },
            2 => Self {
                body_id: 2,
                hinge_axis_rf: Vec3::X,
                zero_axis_rf: Vec3::Y,
                hinge_point_rf: Vec3::new(0.0, -2.19, 0.73),
                hinge_axis_bf: Vec3::X,
                zero_axis_bf: Vec3::Y,
                hinge_point_bf: Vec3::new(0.0, 0.30, -0.01),
                face_normal_bf: Vec3::new(0.0, -0.45, -0.83939),
                face_area: 2.0,
                min_angle: -1.5,
                max_angle: -0.005,
                default_angle: -0.005,
                restitution: 0.05,
                inverse_mass: 0.2,
                inv_inertia_diag: Vec3::ONE,
                inertia_hinge_axis: 1.5,
                spring_rate: 0.0,
                damping: 0.0,
                unlocked: false,
                break_chain: false,
                stop_spring: HingedStopSpringConfig {
                    spring_type: 2,
                    position: -1.05,
                    stiffness: 2000.0,
                    damping: 20.0,
                    max_displacement: 0.07,
                    span: 1.0,
                },
            },
            _ => Self {
                body_id: 3,
                hinge_axis_rf: Vec3::X,
                zero_axis_rf: Vec3::Y,
                hinge_point_rf: Vec3::ZERO,
                hinge_axis_bf: Vec3::X,
                zero_axis_bf: Vec3::Y,
                hinge_point_bf: Vec3::new(0.0, -0.30, 0.0),
                face_normal_bf: Vec3::NEG_Z,
                face_area: 0.05,
                min_angle: -0.8,
                max_angle: 0.2,
                default_angle: 0.1,
                restitution: 0.05,
                inverse_mass: 0.2,
                inv_inertia_diag: Vec3::ONE,
                inertia_hinge_axis: 1.5,
                spring_rate: 0.0,
                damping: 0.0,
                unlocked: true,
                break_chain: true,
                stop_spring: HingedStopSpringConfig {
                    spring_type: 2,
                    position: 0.05,
                    stiffness: 9000.0,
                    damping: 150.0,
                    max_displacement: 0.5,
                    span: 0.03,
                },
            },
        }
    }
}

/// Mounted body parameters parsed from `common.lsp` `MountedBody` (`CAR_BUMPER_F`, `CAR_BUMPER_B`,
/// `CAR_WING`; `rbr_sse_non4gb:0x007cb834..0x007cb854`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MountedBodyConfig {
    pub body_id: u32,
    pub base_point_prf: Vec3,
    pub inverse_mass: f32,
    pub inv_inertia_diag: Vec3,
}

impl MountedBodyConfig {
    #[must_use]
    pub const fn default_for_id(body_id: u32, base_point_prf: Vec3) -> Self {
        Self {
            body_id,
            base_point_prf,
            inverse_mass: 0.2,
            inv_inertia_diag: Vec3::ONE,
        }
    }
}

/// Complete merged car physics configuration ready for [`crate::VehicleSim`].
#[derive(Debug, Clone)]
pub struct CarPhysicsConfig {
    pub name: String,
    /// Resolved physics pack source (`Directory` or `Vfs`) when loaded via [`Self::load`].
    pub source: Option<CarPhysicsSource>,
    /// Exact 4-file backing provenance captured at [`Self::load`] time (covering loose overlays,
    /// `.rbz` archive entries, and symlinked directories).
    pub identity: Option<CarPhysicsIdentity>,
    pub surface: StageSurface,
    /// Total sprung vehicle mass (kg) (`1.0 / InverseMass`).
    pub mass: f32,
    /// Fatal world acceleration magnitude threshold (m/s²) parsed from `DangerousAcceleration`
    /// (`Physics/physics.lsp` / car `common.lsp`, `[def+0x44b0]`, default `1_000_000.0`,
    /// `RBR!0x004ea300`).
    pub dangerous_acceleration_mps2: f32,
    /// Local principal inertia diagonal `(Ix, Iy, Iz)` in car `_VF` space (kg·m²).
    pub inertia_diag: Vec3,
    /// Center of gravity in car `_VF` space (`+X` left, `-Y` forward, `+Z` up).
    pub cog_vf: Vec3,
    /// Rigid-body chassis collision hull bounds in `_VF` space.
    pub chassis: ChassisBoundsConfig,
    /// Optional compiled `.sgc` chunk `(16, 0)` `c_e_body` convex collision hull with embedded
    /// `coll2.tga` (64-zone mechanical damage) & `coll.tga` (deform/panel) UV maps
    /// (`HedgeHog3D.dll!0x1001ec90`, `rbr_sse_non4gb:0x004f9cd0`). When `None`, falls back to
    /// the 20-probe `ChassisBoundsConfig` envelope.
    pub chassis_hull: Option<Arc<ChassisHull>>,
    /// 4 hinged body definitions (`[0=DoorLeft, 1=DoorRight, 2=Bonnet, 3=Exhaust]`,
    /// `rbr_sse_non4gb:0x007caa40..0x007cac20`).
    pub hinged_bodies: [HingedBodyConfig; 4],
    /// 3 mounted body definitions (`[0=FrontBumper, 1=RearBumper, 2=RearWing]`,
    /// `rbr_sse_non4gb:0x007cb834..0x007cb854`).
    pub mounted_bodies: [MountedBodyConfig; 3],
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
    /// Legal garage & NGP validation ranges parsed from `r_<surface>.lsp`.
    pub setup_ranges: rbr_formats::setup::CarSetupRanges,
    /// Raw NGP drivetrain/suspension feature bitfield from `DriveOptions -> Features_NGP`.
    pub features_ngp: u32,
    /// Baseline car defaults parsed from `common.lsp` + `<surface>.lsp` + `r_<surface>.lsp`
    /// without any `CarSetup` overlay, used by [`Self::apply_setup`] to resolve omitted fields
    /// in sparse setup imports identically to cold loading.
    base_setup_defaults: Box<rbr_formats::setup::CarSetupDoc>,
    /// Car baseline gear count (`common.lsp` / `<surface>.lsp` / `DriveOptions -> Gears`) used when
    /// an imported setup omits `Drive -> NumberOfGears`.
    base_num_gears: usize,
    /// Per-wheel `(bumpstop_stiffness, bumpstop_damping, bumpstop_rebound_scale)` from
    /// `common.lsp` / `<surface>.lsp` without any `CarSetup` bumpstop override.
    base_wheel_bumpstops: [(f32, f32, f32); 4],
    /// Whether the front/rear axle currently uses an explicit NGP axle bumpstop override
    /// (as opposed to inheriting per-wheel `BumpRubberStiffness` / `DampingBumpRubber` defaults).
    pub front_bumpstop_override_active: bool,
    pub rear_bumpstop_override_active: bool,
    base_front_bumpstop_override_active: bool,
    base_rear_bumpstop_override_active: bool,
}

/// Discovery record for one physics pack (either custom under `Physics/` or stock inside `physics.rbz`).
#[derive(Debug, Clone)]
pub struct PhysicsPackSummary {
    pub name: String,
    pub model_hint: Option<String>,
    pub source: CarPhysicsSource,
}

/// Static 1G equilibrium alignment and ride-height readout (`RBR!0x004903d0`, `0x0048ec30..0x0048ecf6`).
#[derive(Debug, Clone, Copy, Default)]
pub struct StaticGeometryReadout {
    /// Static wheel camber in degrees `[LF, RF, LB, RB]` (negative = top leans inward).
    pub camber_deg: [f32; 4],
    /// Static wheel toe in degrees `[LF, RF, LB, RB]` (NGP sign fix: positive = toe-in).
    pub toe_deg: [f32; 4],
    /// Static front kingpin caster angle in degrees `[LF, RF]`.
    pub caster_deg: [f32; 2],
    /// Static front axle ride height in millimeters (`CS_RIDEH`).
    pub front_ride_height_mm: f32,
    /// Static rear axle ride height in millimeters (`CS_RIDEH`).
    pub rear_ride_height_mm: f32,
}

/// Retail `CGearsPage` forward-gear summary & torque-vs-speed curve (`RBR!0x0054a990`, `0x00490940`).
#[derive(Debug, Clone)]
pub struct GearTorqueSummary {
    /// 1-based forward gear number (`1..=6`).
    pub gear_num: u8,
    /// Combined overall ratio `gear * final_drive / drop_gear`.
    pub total_ratio: f32,
    /// Theoretical redline speed (km/h) using retail graph radius `0.315 m`.
    pub top_speed_kmh: f32,
    /// Peak wheel torque in this gear (N·m).
    pub peak_wheel_torque_nm: f32,
    /// Sampled `(speed_kmh, wheel_torque_nm)` curve knots (`0..=rpm_limit`).
    pub samples: Vec<(f32, f32)>,
}

/// Lists all available custom car physics packs under `<game_root>/Physics/` plus stock cars in `physics.rbz`.
#[must_use]
pub fn list_physics_packs(game_root: &Path) -> Vec<PhysicsPackSummary> {
    let mut out = Vec::new();
    let phys_dir = rbr_formats::vfs::resolve_path_ci(game_root, "Physics")
        .unwrap_or_else(|| game_root.join("Physics"));
    if let Ok(entries) = fs::read_dir(&phys_dir) {
        let mut dirs: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.is_dir()
                    && rbr_formats::vfs::resolve_path_ci(p, "common.lsp")
                        .is_some_and(|f| f.is_file())
            })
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
        if direct.is_dir()
            && rbr_formats::vfs::resolve_path_ci(&direct, "common.lsp")
                .is_some_and(|f| f.is_file())
        {
            let name = direct
                .file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| ov.to_string());
            return Ok((name, CarPhysicsSource::Directory(direct)));
        }
        let under_phys = rbr_formats::vfs::resolve_path_ci(game_root, &format!("Physics/{ov}"))
            .unwrap_or_else(|| game_root.join("Physics").join(ov));
        if under_phys.is_dir()
            && rbr_formats::vfs::resolve_path_ci(&under_phys, "common.lsp")
                .is_some_and(|f| f.is_file())
        {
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
        let expand_two_digit_year = |tok: &str| -> Option<&'static str> {
            match tok {
                "86" => Some("1986"),
                "95" => Some("1995"),
                "06" => Some("2006"),
                "08" => Some("2008"),
                "09" => Some("2009"),
                "12" => Some("2012"),
                "14" => Some("2014"),
                "15" => Some("2015"),
                "16" => Some("2016"),
                "17" => Some("2017"),
                "18" => Some("2018"),
                "19" => Some("2019"),
                "20" => Some("2020"),
                "21" => Some("2021"),
                "22" => Some("2022"),
                "23" => Some("2023"),
                "24" => Some("2024"),
                _ => None,
            }
        };
        let is_four_digit_year = |t: &str| -> bool {
            t.len() == 4
                && t.bytes().all(|b| b.is_ascii_digit())
                && (t.starts_with("19") || t.starts_with("20"))
        };
        let is_brand_only = |t: &str| -> bool {
            matches!(
                t,
                "peugeot"
                    | "mitsubishi"
                    | "lancer"
                    | "ford"
                    | "fiat"
                    | "citroen"
                    | "subaru"
                    | "renault"
                    | "skoda"
                    | "hyundai"
                    | "toyota"
                    | "opel"
                    | "porsche"
                    | "audi"
                    | "bmw"
                    | "volvo"
                    | "honda"
                    | "mazda"
                    | "lancia"
                    | "lada"
                    | "vw"
                    | "volkswagen"
                    | "mini"
                    | "lotus"
                    | "alpine"
                    | "abarth"
                    | "seat"
                    | "mg"
                    | "trabant"
                    | "wartburg"
            )
        };
        let is_class_token = |t: &str| -> bool {
            matches!(
                t,
                "wrc"
                    | "r5"
                    | "r4"
                    | "r3"
                    | "r3t"
                    | "r2"
                    | "r1"
                    | "rally2"
                    | "rally3"
                    | "rally4"
                    | "s2000"
                    | "s1600"
                    | "rgt"
                    | "grp4"
                    | "grpa"
                    | "grpb"
                    | "grp2"
                    | "n4"
                    | "kit"
            )
        };
        let push_unique = |vec: &mut Vec<String>, s: String| {
            if !s.is_empty() && !vec.iter().any(|x| x == &s) {
                vec.push(s);
            }
        };
        let tokenize = |text: &str, expand_short_years: bool| -> Vec<String> {
            let mut out: Vec<String> = Vec::new();
            let raw_parts: Vec<String> = text
                .split(|c: char| !c.is_ascii_alphanumeric())
                .map(str::to_ascii_lowercase)
                .filter(|t| !t.is_empty())
                .collect();
            let mut prev_was_version = false;
            for raw in raw_parts {
                if matches!(raw.as_str(), "v1" | "v2" | "v3" | "ver") {
                    prev_was_version = true;
                    continue;
                }
                let after_ver = prev_was_version;
                prev_was_version = false;
                if after_ver && raw.bytes().all(|b| b.is_ascii_digit()) {
                    // Skip version patch numbers such as `v1_21` (`LANCER_EVO_X_v1_21`).
                    continue;
                }
                if matches!(raw.as_str(), "cars" | "sgc" | "car" | "by" | "rally" | "the") {
                    continue;
                }
                if expand_short_years
                    && let Some(yr) = expand_two_digit_year(&raw)
                {
                    push_unique(&mut out, yr.to_string());
                    continue;
                }
                if let Some(rest) = raw.strip_prefix("wrc")
                    && let Some(yr) = expand_two_digit_year(rest)
                {
                    push_unique(&mut out, "wrc".to_string());
                    push_unique(&mut out, yr.to_string());
                    continue;
                }
                if let Some(rest) = raw.strip_prefix("wrc")
                    && is_four_digit_year(rest)
                {
                    push_unique(&mut out, "wrc".to_string());
                    push_unique(&mut out, rest.to_string());
                    continue;
                }
                if raw == "gr4" {
                    push_unique(&mut out, "grp4".to_string());
                    continue;
                }
                if raw == "gra" {
                    push_unique(&mut out, "grpa".to_string());
                    continue;
                }
                if raw == "grb" {
                    push_unique(&mut out, "grpb".to_string());
                    continue;
                }
                if raw == "gr2" {
                    push_unique(&mut out, "grp2".to_string());
                    continue;
                }
                // Split compound alpha+digit model names like `clio4` -> `clio` + `iv`, `911sc` -> `911` + `sc`.
                if let Some(rest) = raw.strip_prefix("clio")
                    && !rest.is_empty()
                    && rest.bytes().all(|b| b.is_ascii_digit())
                {
                    push_unique(&mut out, "clio".to_string());
                    match rest {
                        "2" => push_unique(&mut out, "ii".to_string()),
                        "3" => push_unique(&mut out, "iii".to_string()),
                        "4" => push_unique(&mut out, "iv".to_string()),
                        "5" => push_unique(&mut out, "v".to_string()),
                        _ => push_unique(&mut out, rest.to_string()),
                    }
                    continue;
                }
                if let Some(rest) = raw.strip_prefix("911")
                    && !rest.is_empty()
                    && rest.bytes().all(|b| b.is_ascii_alphabetic())
                {
                    push_unique(&mut out, "911".to_string());
                    push_unique(&mut out, rest.to_string());
                    continue;
                }
                // Drop noise 1-char prefixes (e.g. `f` in `F_Fiesta_R5`), but keep meaningful
                // 1-char generation suffixes (`x` in `Evo X`, `v` in `Clio V`).
                if raw.len() == 1 && !matches!(raw.as_str(), "x" | "v") {
                    continue;
                }
                push_unique(&mut out, raw);
            }
            out
        };

        let folder_stem = Path::new(&normalized)
            .parent()
            .and_then(|p| p.file_name())
            .map(|s| s.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        let file_stem = Path::new(&normalized)
            .file_stem()
            .map(|s| s.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();

        // Exact stock RBR & RSF visual folder -> preferred NGP 7 or stock pack aliases
        // (aligned with `rbr_formats::catalog::match_car_meta`).
        let preferred_aliases: &[&str] = match folder_stem.as_str() {
            "xsara" => &["citroen xsara wrc", "c_xsara"],
            "accent" => &["hyundai accent wrc", "h_accent"],
            "lancer_evo_vii" => &["mitsubishi lancer evo vii", "m_lancer"],
            "peugeot_206" => &["peugeot 206 wrc", "p_206"],
            "impreza00" | "subaru00" => &[
                "subaru impreza wrc2000",
                "subaru impreza 2000",
                "s_i2000",
            ],
            "impreza03" | "subaru03" => &[
                "subaru impreza gda wrc2003",
                "subaru impreza wrc2003",
                "subaru impreza 2003",
                "s_i2003",
            ],
            "corolla" => &["toyota corolla wrc", "t_coroll"],
            "zr" => &["mg zr", "mg_zr"],
            "126p" => &["fiat 126 grp2", "fiat 126"],
            "fabia06" => &["skoda fabia wrc 2006", "fabia wrc 2006"],
            "volvo242le" => &["volvo 240 turbo grpa", "volvo 240"],
            "impreza95" => &["subaru impreza gc8 555 grpa", "impreza gc8 555"],
            "p306maxi" => &["peugeot 306 maxi kit car", "peugeot 306 maxi"],
            "renault_clio" => &["renault clio 16s williams grpa"],
            "porsche_gt3_rgt" => &["porsche 911 gt3 rs (2010) rgt"],
            _ => &[],
        };
        for alias in preferred_aliases {
            if let Some(p) = packs.iter().find(|p| {
                p.name.to_ascii_lowercase().contains(alias)
                    || matches!(&p.source, CarPhysicsSource::Vfs { folder } if folder.eq_ignore_ascii_case(alias))
            }) {
                return Ok((p.name.clone(), p.source.clone()));
            }
        }

        let mut tokens = tokenize(&folder_stem, true);
        for tok in tokenize(&file_stem, true) {
            push_unique(&mut tokens, tok);
        }
        let query_years: Vec<&str> = tokens
            .iter()
            .map(String::as_str)
            .filter(|t| is_four_digit_year(t))
            .collect();
        let query_classes: Vec<&str> = tokens
            .iter()
            .map(String::as_str)
            .filter(|t| is_class_token(t))
            .collect();
        let query_has_non_brand = tokens.iter().any(|t| !is_brand_only(t));

        let mut best: Option<(i32, &PhysicsPackSummary)> = None;
        for pack in &packs {
            let name_tokens = tokenize(&pack.name, false);
            let model_tokens = pack
                .model_hint
                .as_deref()
                .map(|m| tokenize(m, false))
                .unwrap_or_default();
            let mut all_pack_tokens = name_tokens.clone();
            for mt in &model_tokens {
                push_unique(&mut all_pack_tokens, mt.clone());
            }

            let mut score = 0i32;
            let mut matched = 0i32;
            let mut non_brand_matched = 0i32;
            for tok in &tokens {
                let in_name_exact = name_tokens.iter().any(|pt| pt == tok);
                let in_model_exact = model_tokens.iter().any(|pt| pt == tok);
                let in_any_partial = !in_name_exact
                    && !in_model_exact
                    && tok.len() >= 3
                    && !is_four_digit_year(tok)
                    && !is_class_token(tok)
                    && all_pack_tokens.iter().any(|pt| {
                        pt.len() >= 3 && (pt.contains(tok.as_str()) || tok.contains(pt.as_str()))
                    });
                if in_name_exact || in_model_exact {
                    matched += 1;
                    if !is_brand_only(tok) {
                        non_brand_matched += 1;
                    }
                    let weight = if is_four_digit_year(tok) {
                        26
                    } else if is_class_token(tok) {
                        20
                    } else if tok.len() >= 3 {
                        16
                    } else {
                        14
                    };
                    // Avoid double-counting identical `name` + `model_hint` hits; award a small
                    // preference when the authoritative pack name itself matches.
                    score += if in_name_exact { weight } else { weight - 2 };
                } else if in_any_partial {
                    matched += 1;
                    if !is_brand_only(tok) {
                        non_brand_matched += 1;
                    }
                    score += 6;
                }
            }

            if matched == 0 || (query_has_non_brand && non_brand_matched == 0) {
                continue;
            }

            // Penalize explicit year mismatch (e.g. `fiesta_wrc_14` vs `Ford Fiesta WRC 2019`).
            if !query_years.is_empty() {
                let pack_years: Vec<&str> = name_tokens
                    .iter()
                    .map(String::as_str)
                    .filter(|t| is_four_digit_year(t))
                    .collect();
                if !pack_years.is_empty() && !query_years.iter().any(|qy| pack_years.contains(qy)) {
                    score -= 30;
                }
            }

            // Penalize explicit FIA class mismatch (e.g. `F_Fiesta_R5` vs `Fiesta Mk VI S2000`).
            if !query_classes.is_empty() {
                let pack_classes: Vec<&str> = name_tokens
                    .iter()
                    .map(String::as_str)
                    .filter(|t| is_class_token(t))
                    .collect();
                if !pack_classes.is_empty()
                    && !query_classes.iter().any(|qc| pack_classes.contains(qc))
                {
                    score -= 22;
                }
            }

            // Prefer tighter pack names on equal query-token hits (e.g. `Ford Fiesta R2` over
            // `Ford Fiesta Mk VIII R2`, `Ford Fiesta R5` over `Ford Fiesta R5 Evo`).
            let unmatched_name_tokens = name_tokens
                .iter()
                .filter(|pt| !tokens.iter().any(|qt| qt == *pt))
                .count() as i32;
            score -= unmatched_name_tokens * 2;

            // Exact folder-name match (preserving punctuation such as `audit-punto` vs `audit.punto`)
            // and normalized stem bonus.
            let hay_name_low = pack.name.to_ascii_lowercase();
            if !folder_stem.is_empty() {
                if hay_name_low == folder_stem {
                    score += 100;
                } else if hay_name_low.contains(&folder_stem) {
                    score += 18;
                }
            }
            let norm_folder: String = folder_stem
                .chars()
                .filter(|c| c.is_ascii_alphanumeric())
                .collect();
            let norm_pack: String = hay_name_low
                .chars()
                .filter(|c| c.is_ascii_alphanumeric())
                .collect();
            if norm_folder.len() >= 4
                && (norm_pack.contains(&norm_folder) || norm_folder.contains(&norm_pack))
            {
                score += 12;
            }

            if matches!(pack.source, CarPhysicsSource::Directory(_)) {
                score += 2;
            }

            if score > 0 && best.is_none_or(|(bs, _)| score > bs) {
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
        let resolved_source = source.canonicalized();
        let loaded = resolved_source
            .load_pack_files(vfs, stem)
            .map_err(|_| PhysicsError::MissingAsset(format!("{name}/{stem}.lsp")))?;

        let common_doc = LspDocument::parse_bytes(&loaded.common_bytes)?;
        let surf_doc = LspDocument::parse_bytes(&loaded.surface_bytes)?;
        let range_doc = loaded
            .range_bytes
            .as_deref()
            .map(LspDocument::parse_bytes)
            .transpose()?;
        let setup_doc = loaded
            .setup_bytes
            .as_deref()
            .map(LspDocument::parse_bytes)
            .transpose()?;

        let base_physics_doc = vfs
            .read("Physics/physics.lsp")
            .ok()
            .and_then(|b| LspDocument::parse_bytes(&b).ok());

        let mut cfg = Self::from_documents_with_base_physics(
            name,
            surface,
            &common_doc,
            &surf_doc,
            range_doc.as_ref(),
            setup_doc.as_ref(),
            base_physics_doc.as_ref(),
        )?;
        cfg.source = Some(resolved_source);
        cfg.identity = Some(loaded.identity);
        Ok(cfg)
    }

    /// Returns `true` when this car's loaded `DriveOptions` provides all 6 valid positive NGP
    /// per-axle bumpstop bounds (`BumpStopStiffness{Min,Max,Step}_NGP` and
    /// `BumpStopDamping{Min,Max,Step}_NGP`).
    #[must_use]
    pub fn supports_ngp_bumpstop_overrides(&self) -> bool {
        self.drive.bumpstop_stiffness_min > 0.0
            && self.drive.bumpstop_stiffness_max >= self.drive.bumpstop_stiffness_min
            && self.drive.bumpstop_stiffness_step > 0.0
            && self.drive.bumpstop_damping_min > 0.0
            && self.drive.bumpstop_damping_max >= self.drive.bumpstop_damping_min
            && self.drive.bumpstop_damping_step > 0.0
    }

    /// Applies an editable/loaded [`rbr_formats::setup::CarSetupDoc`] directly onto this live
    /// physics configuration (suspension springs, helper geometry, top-mount slots, platform height,
    /// 4-way dampers, ARBs, alignment, NGP bumpstops, gear/final/drop ratios, hydraulic brake
    /// pressures, handbrake, differential maps/preload, and tyre pressures), recomputing all derived
    /// strut, droop, and steering-calibration parameters identically to [`Self::from_documents`].
    ///
    /// **Bumpstop partial-edit policy:** Whereas initial `.lsp` loading in [`Self::from_documents`]
    /// follows native `NGP.dll!0x100599d0` (requiring all 3 positive axle keys to override the `.lsp`
    /// defaults), live garage edits via `apply_setup` merge any `Some(...)` bumpstop fields with the
    /// axle's currently active `(stiffness, damp_bump, damp_rebound)` triplet, clamp against
    /// `self.setup_ranges`, and apply the merged triplet whenever all 3 values are positive.
    ///
    /// Provenance: rbr_sse_non4gb:0x0048de30, ngp_dll:0x100599d0, ngp_dll:0x10006610, ngp_dll:0x100452e0, ngp_dll:0x1005d0d0
    pub fn apply_setup(&mut self, setup: &rbr_formats::setup::CarSetupDoc) {
        use rbr_formats::setup::validate_ngp_setup_bounds;

        let raw_setup = setup;
        let mut validated = setup.clone();
        // Resolve any field omitted from a sparse `.lsp` setup import against this car's cold
        // `common.lsp` / `<surface>.lsp` defaults (`base_setup_defaults`), preserving explicit
        // `0.0` values whenever `present.<field>` is `true`.
        {
            let p = &setup.present;
            let base = &self.base_setup_defaults;
            if !p.max_steering_lock {
                validated.max_steering_lock = base.max_steering_lock;
            }
            if !p.front_roll_bar_stiffness {
                validated.front_roll_bar_stiffness = base.front_roll_bar_stiffness;
            }
            if !p.rear_roll_bar_stiffness {
                validated.rear_roll_bar_stiffness = base.rear_roll_bar_stiffness;
            }
            if !p.front_diff_max_torque {
                validated.front_diff_max_torque = base.front_diff_max_torque;
            }
            if !p.center_diff_max_torque {
                validated.center_diff_max_torque = base.center_diff_max_torque;
            }
            if !p.rear_diff_max_torque {
                validated.rear_diff_max_torque = base.rear_diff_max_torque;
            }
            if !p.max_brake_pressure_front {
                validated.max_brake_pressure_front = base.max_brake_pressure_front;
            }
            if !p.max_brake_pressure_rear {
                validated.max_brake_pressure_rear = base.max_brake_pressure_rear;
            }
            if !p.handbrake_pct_ngp {
                validated.handbrake_pct_ngp = base.handbrake_pct_ngp;
            }
            for i in 0..8 {
                if !p.gear_ids[i] {
                    validated.gear_ids[i] = base.gear_ids[i];
                }
            }
            if !p.final_drive_id {
                validated.final_drive_id = base.final_drive_id;
            }
            if !p.drop_gear_id {
                validated.drop_gear_id = base.drop_gear_id;
            }
            if !p.engine_features_ngp {
                validated.engine_features_ngp = base.engine_features_ngp;
            }
            if !p.center_diff_handbrake_release {
                validated.center_diff_handbrake_release = base.center_diff_handbrake_release;
            }
            if !p.left_foot_brake_threshold {
                validated.left_foot_brake_threshold = base.left_foot_brake_threshold;
            }
            if !p.has_vcu_block {
                validated.center_diff_throttle = base.center_diff_throttle;
                validated.center_diff_brake = base.center_diff_brake;
                validated.center_diff_speed_vel = base.center_diff_speed_vel;
                validated.center_diff_speed_factor = base.center_diff_speed_factor;
                validated.lf_center_diff_throttle = base.lf_center_diff_throttle;
                validated.lf_center_diff_brake = base.lf_center_diff_brake;
                validated.lf_center_diff_speed_vel = base.lf_center_diff_speed_vel;
                validated.lf_center_diff_speed_factor = base.lf_center_diff_speed_factor;
                validated.front_diff_throttle = base.front_diff_throttle;
                validated.front_diff_brake = base.front_diff_brake;
                validated.front_diff_speed_vel = base.front_diff_speed_vel;
                validated.front_diff_speed_factor = base.front_diff_speed_factor;
                validated.rear_diff_throttle = base.rear_diff_throttle;
                validated.rear_diff_brake = base.rear_diff_brake;
                validated.rear_diff_speed_vel = base.rear_diff_speed_vel;
                validated.rear_diff_speed_factor = base.rear_diff_speed_factor;
            }
            for i in 0..4 {
                let cp = &p.corners[i];
                let bc = &base.corners[i];
                let vc = &mut validated.corners[i];
                if !cp.spring_length {
                    vc.spring_length = bc.spring_length;
                }
                if !cp.spring_stiffness {
                    vc.spring_stiffness = bc.spring_stiffness;
                }
                if !cp.helper_spring_min_length {
                    vc.helper_spring_min_length = bc.helper_spring_min_length;
                }
                if !cp.helper_spring_length {
                    vc.helper_spring_length = bc.helper_spring_length;
                }
                if !cp.helper_spring_stiffness {
                    vc.helper_spring_stiffness = bc.helper_spring_stiffness;
                }
                if !cp.damping_bump {
                    vc.damping_bump = bc.damping_bump;
                }
                if !cp.damping_rebound {
                    vc.damping_rebound = bc.damping_rebound;
                }
                if !cp.bump_high_speed_break {
                    vc.bump_high_speed_break = bc.bump_high_speed_break;
                }
                if !cp.damping_bump_high_speed {
                    // Match cold `parse_wheel` dependent default (`0.72 * DampingBump` when break > 0,
                    // `0.0` when break <= 0) after clamping `damping_bump` and `bump_high_speed_break`.
                    let cr = self.setup_ranges.corners[i];
                    let mut eff_ls = vc.damping_bump;
                    let _ = rbr_formats::setup::clamp_ngp_setup_param(
                        &mut eff_ls,
                        cr.damping_bump.min,
                        cr.damping_bump.max,
                    );
                    eff_ls = eff_ls.clamp(0.0, 1_000_000.0);
                    let mut eff_brk = vc.bump_high_speed_break;
                    let _ = rbr_formats::setup::clamp_ngp_setup_param(
                        &mut eff_brk,
                        cr.bump_high_speed_break.min,
                        cr.bump_high_speed_break.max,
                    );
                    eff_brk = eff_brk.clamp(0.0, 100.0);
                    vc.damping_bump_high_speed = if eff_brk <= 0.0 { 0.0 } else { eff_ls * 0.72 };
                }
                if !cp.top_mount_slot {
                    vc.top_mount_slot = bc.top_mount_slot;
                }
                if !cp.steering_rod_length {
                    vc.steering_rod_length = bc.steering_rod_length;
                }
                if !cp.strut_platform_height {
                    vc.strut_platform_height = bc.strut_platform_height;
                }
                if !cp.wheel_axis_inclination {
                    vc.wheel_axis_inclination = bc.wheel_axis_inclination;
                }
                if !cp.tyre_pressure_pa {
                    vc.tyre_pressure_pa = bc.tyre_pressure_pa;
                }
            }
        }
        let center_topo = diff_topology_for(
            self.drive.drivetrain,
            true,
            false,
            self.drive.center_diff.kind,
        );
        let front_topo = diff_topology_for(
            self.drive.drivetrain,
            false,
            true,
            self.drive.front_diff.kind,
        );
        let rear_topo = diff_topology_for(
            self.drive.drivetrain,
            false,
            false,
            self.drive.rear_diff.kind,
        );

        let _ = validate_ngp_setup_bounds(
            &mut validated,
            &self.setup_ranges,
            center_topo,
            front_topo,
            rear_topo,
        );
        let setup = &validated;

        self.max_steering_lock = setup.max_steering_lock.abs().clamp(0.05, 5.0);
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
        self.drive.center_diff.active_map.speed_knots_mps = setup.center_diff_speed_vel;
        self.drive.center_diff.active_map.speed_lock = setup.center_diff_speed_factor;
        let lf_center = self
            .drive
            .center_diff
            .lf_active_map
            .get_or_insert_with(|| ActiveDiffMap {
                lock_min: self.drive.center_diff.active_map.lock_min,
                lock_max: self.drive.center_diff.active_map.lock_max,
                ..ActiveDiffMap::default()
            });
        lf_center.throttle_lock = setup.lf_center_diff_throttle;
        lf_center.brake_lock = setup.lf_center_diff_brake;
        lf_center.speed_knots_mps = setup.lf_center_diff_speed_vel;
        lf_center.speed_lock = setup.lf_center_diff_speed_factor;
        enforce_diff_map_topology(&mut self.drive.center_diff, center_topo);

        self.drive.front_diff.active_map.throttle_lock = setup.front_diff_throttle;
        self.drive.front_diff.active_map.brake_lock = setup.front_diff_brake;
        self.drive.front_diff.active_map.speed_knots_mps = setup.front_diff_speed_vel;
        self.drive.front_diff.active_map.speed_lock = setup.front_diff_speed_factor;
        enforce_diff_map_topology(&mut self.drive.front_diff, front_topo);

        self.drive.rear_diff.active_map.throttle_lock = setup.rear_diff_throttle;
        self.drive.rear_diff.active_map.brake_lock = setup.rear_diff_brake;
        self.drive.rear_diff.active_map.speed_knots_mps = setup.rear_diff_speed_vel;
        self.drive.rear_diff.active_map.speed_lock = setup.rear_diff_speed_factor;
        enforce_diff_map_topology(&mut self.drive.rear_diff, rear_topo);

        let target_num_gears = setup
            .number_of_gears
            .map_or(self.base_num_gears, |g| (g as usize).clamp(4, 8));
        if let Ok(validated_gears) = validate_and_rebuild_gear_config(
            &self.drive.gear_table,
            &self.setup_ranges,
            target_num_gears,
            setup.gear_ids,
            setup.final_drive_id,
            setup.drop_gear_id,
            Some(self.drive.gear_ids),
            Some(self.drive.final_drive_id),
            Some(self.drive.drop_gear_id),
        ) {
            self.drive.num_gears = target_num_gears;
            self.drive.gear_ids = validated_gears.gear_ids;
            self.drive.final_drive_id = validated_gears.final_drive_id;
            self.drive.drop_gear_id = validated_gears.drop_gear_id;
            self.drive.final_drive_ratio = validated_gears.final_drive_ratio;
            self.drive.drop_gear_ratio = validated_gears.drop_gear_ratio;
            self.drive.gear_ratios = validated_gears.gear_ratios;
        }

        self.drive.max_brake_pressure_front = setup.max_brake_pressure_front.max(0.0);
        self.drive.max_brake_pressure_rear = setup.max_brake_pressure_rear.max(0.0);
        self.drive.handbrake_percentage = normalize_handbrake_pct(setup.handbrake_pct_ngp);
        self.engine.engine_features_ngp = setup.engine_features_ngp;
        // Exact `RBR!0x0050e498` + `NGP!0x1005a028`/`0x100d7520`: ALS follows turbo engine type,
        // while `Engine.Features_NGP & 1` controls NGP `ProgressiveBumpStops` gated by
        // `DriveOptions.Features_NGP & 0x20000`.
        self.engine.als_enabled = self.engine.is_turbo;
        let prog_bs_active =
            ((self.drive.features_ngp & 0x20000) != 0) && ((setup.engine_features_ngp & 1) != 0);

        let corner_weight_n = self.mass * 9.81 * 0.25;
        let bs_k_min = self.drive.bumpstop_stiffness_min;
        let bs_k_max = self.drive.bumpstop_stiffness_max;
        let bs_k_step = self.drive.bumpstop_stiffness_step;
        let bs_c_min = self.drive.bumpstop_damping_min;
        let bs_c_max = self.drive.bumpstop_damping_max;
        let bs_c_step = self.drive.bumpstop_damping_step;
        let has_bs_ranges = bs_k_min > 0.0
            && bs_k_max >= bs_k_min
            && bs_k_step > 0.0
            && bs_c_min > 0.0
            && bs_c_max >= bs_c_min
            && bs_c_step > 0.0;
        let mut next_front_bs_active = self.front_bumpstop_override_active;
        let mut next_rear_bs_active = self.rear_bumpstop_override_active;
        for (i, w) in self.wheels.iter_mut().enumerate() {
            let c = setup.corners[i];
            let cr = self.setup_ranges.corners[i];
            w.progressive_bumpstop = prog_bs_active;
            w.spring_length = c.spring_length.clamp(0.0, 2.0);
            w.spring_stiffness = c.spring_stiffness.clamp(0.0, 1_000_000.0);
            w.helper_spring_length = c.helper_spring_length.clamp(0.0, 2.0);
            w.helper_stiffness = c.helper_spring_stiffness.clamp(0.0, 1_000_000.0);
            w.top_mount_slot = c.top_mount_slot;
            w.strut_platform_height = c.strut_platform_height.clamp(-0.10, 0.20);
            w.damp_bump_ls = c.damping_bump.clamp(0.0, 1_000_000.0);
            w.damp_rebound_ls = c.damping_rebound.clamp(0.0, 1_000_000.0);
            w.damp_bump_hs = c.damping_bump_high_speed.clamp(0.0, 1_000_000.0);
            w.bump_hs_break = c.bump_high_speed_break.clamp(0.0, 100.0);

            // Per-axle high-speed rebound (`NGP.dll!0x10059ce6–0x10059d56`):
            // Check raw setup values `> 0.0` FIRST, then clamp per corner via `0x10006610`.
            let (hs_reb_brk_opt, hs_reb_damp_opt) = if w.is_front {
                (
                    raw_setup.high_speed_break_rebound_front_ngp,
                    raw_setup.high_speed_damping_rebound_front_ngp,
                )
            } else {
                (
                    raw_setup.high_speed_break_rebound_rear_ngp,
                    raw_setup.high_speed_damping_rebound_rear_ngp,
                )
            };
            if (self.features_ngp & 0x10000) != 0
                && let (Some(mut brk), Some(mut damp)) = (hs_reb_brk_opt, hs_reb_damp_opt)
                && brk.is_finite()
                && damp.is_finite()
                && brk > 0.0
                && damp > 0.0
            {
                let _ = rbr_formats::setup::clamp_ngp_setup_param(
                    &mut brk,
                    cr.bump_high_speed_break.min,
                    cr.bump_high_speed_break.max,
                );
                let _ = rbr_formats::setup::clamp_ngp_setup_param(
                    &mut damp,
                    cr.damping_bump_high_speed.min,
                    cr.damping_bump_high_speed.max,
                );
                w.hs_rebound_enabled = true;
                w.rebound_hs_break = brk.clamp(0.0, 100.0);
                w.damp_rebound_hs = damp.clamp(0.0, 1_000_000.0);
            } else {
                w.hs_rebound_enabled = false;
                w.rebound_hs_break = 0.0;
                w.damp_rebound_hs = 0.0;
            }

            let p_lo = cr.tyre_pressure.min.min(cr.tyre_pressure.max);
            let p_hi = cr.tyre_pressure.min.max(cr.tyre_pressure.max);
            w.tyre_pressure_pa = if p_hi > 0.0 {
                c.tyre_pressure_pa.clamp(p_lo, p_hi)
            } else {
                c.tyre_pressure_pa.clamp(100_000.0, 450_000.0)
            };
            w.strut.steer_rod_len = c.steering_rod_length.max(0.10);
            w.strut.wheel_axis_inclination = c.wheel_axis_inclination.clamp(-0.35, 0.35);

            // Per-axle NGP bumpstop override (`NGP.dll!0x10059d61–0x10059ea5`):
            // Requires all 6 positive range settings; explicit `Some(v)` with `v <= 0.0` rejects
            // the axle override (resetting to base defaults on file import, or retaining live
            // values on programmatic live edits), while absent (`None`) keys merge from live
            // values for partial garage edits. Preserves full uncapped `Cr / Cb` ratio.
            let (opt_k, opt_cb, opt_cr) = if w.is_front {
                (
                    setup.bumpstop_stiffness_front_ngp,
                    setup.bumpstop_damping_bump_front_ngp,
                    setup.bumpstop_damping_rebound_front_ngp,
                )
            } else {
                (
                    setup.bumpstop_stiffness_rear_ngp,
                    setup.bumpstop_damping_bump_rear_ngp,
                    setup.bumpstop_damping_rebound_rear_ngp,
                )
            };
            let any_explicit_invalid = [opt_k, opt_cb, opt_cr]
                .into_iter()
                .flatten()
                .any(|v| !v.is_finite() || v <= 0.0);
            let file_invalid_triplet = if w.is_front {
                raw_setup.present.front_bumpstop_file_invalid
            } else {
                raw_setup.present.rear_bumpstop_file_invalid
            };
            let incomplete_triplet = opt_k.is_none() || opt_cb.is_none() || opt_cr.is_none();
            if (opt_k.is_none() && opt_cb.is_none() && opt_cr.is_none())
                || (file_invalid_triplet && (incomplete_triplet || any_explicit_invalid))
            {
                // File import omitted axle bumpstop keys OR authored an incomplete/non-positive
                // triplet (`NGP.dll!0x100599d0` requires all 3 positive keys in a file): reset to
                // the car's `common.lsp` / `<surface>.lsp` defaults to match cold loading, and
                // restore base override-active status so inheritance is preserved through Garage.
                let (bk, bcb, bscale) = self.base_wheel_bumpstops[i];
                w.bumpstop_stiffness = bk;
                w.bumpstop_damping = bcb;
                w.bumpstop_rebound_scale = bscale;
                if w.is_front {
                    next_front_bs_active = self.base_front_bumpstop_override_active;
                } else {
                    next_rear_bs_active = self.base_rear_bumpstop_override_active;
                }
            } else if has_bs_ranges && !any_explicit_invalid {
                let cur_k = w.bumpstop_stiffness;
                let cur_cb = w.bumpstop_damping;
                let cur_cr = w.bumpstop_damping * w.bumpstop_rebound_scale;
                let merged_k = opt_k.unwrap_or(cur_k);
                let merged_cb = opt_cb.unwrap_or(cur_cb);
                let merged_cr = opt_cr.unwrap_or(cur_cr);
                if merged_k > 0.0 && merged_cb > 0.0 && merged_cr > 0.0 {
                    let k_clamped = merged_k.clamp(bs_k_min, bs_k_max);
                    let cb_clamped = merged_cb.clamp(bs_c_min, bs_c_max);
                    let cr_clamped = merged_cr.clamp(bs_c_min, bs_c_max);
                    w.bumpstop_stiffness = k_clamped;
                    w.bumpstop_damping = cb_clamped;
                    w.bumpstop_rebound_scale = (cr_clamped / cb_clamped).max(1e-4);
                    if w.is_front {
                        next_front_bs_active = true;
                    } else {
                        next_rear_bs_active = true;
                    }
                }
            }

            recompute_wheel_derived(w, corner_weight_n);
        }
        self.front_bumpstop_override_active = next_front_bs_active;
        self.rear_bumpstop_override_active = next_rear_bs_active;

        self.recompute_steering_calibration();
    }

    /// Recomputes `rack_sign_for_left` and `max_steer_angle_rad` from the current front strut
    /// geometry and `max_steering_lock` / `steering_rack_ratio`.
    fn recompute_steering_calibration(&mut self) {
        let rack_travel = self.max_steering_lock * self.steering_rack_ratio.abs();
        let (rack_sign_for_left, max_steer_angle_rad) = if self.wheels[0].strut.valid
            && rack_travel > 0.005
        {
            let mid_travel = 0.5 * (self.wheels[0].inner_bump_pos + self.wheels[0].outer_droop_pos);
            let pose_pos = self.wheels[0].strut.solve(mid_travel, rack_travel);
            let pose_neg = self.wheels[0].strut.solve(mid_travel, -rack_travel);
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
            (sign_for_left, full_left_angle.clamp(0.10, 0.90))
        } else {
            let steer_arm =
                (0.5 * (self.wheels[0].steer_arm_radius_m + self.wheels[1].steer_arm_radius_m))
                    .clamp(0.08, 0.25);
            let fallback_angle = if rack_travel > 0.01 {
                (rack_travel / steer_arm).clamp(0.10, 0.78).asin()
            } else {
                0.54
            }
            .clamp(0.10, 0.80);
            let sign = if self.steering_rack_ratio >= 0.0 { -1.0 } else { 1.0 };
            (sign, fallback_angle)
        };
        self.rack_sign_for_left = rack_sign_for_left;
        self.max_steer_angle_rad = max_steer_angle_rad;
    }

    /// Materializes a potentially sparse [`rbr_formats::setup::CarSetupDoc`] against this car's
    /// cold defaults and range bounds, returning a fully populated setup document safe for
    /// interactive Garage editing and saving without losing inherited `common.lsp` parameters.
    #[must_use]
    pub fn materialize_setup(
        &self,
        setup: &rbr_formats::setup::CarSetupDoc,
    ) -> rbr_formats::setup::CarSetupDoc {
        let mut scratch = self.clone();
        scratch.apply_setup(setup);
        let mut out = scratch.extract_setup();
        out.name = setup.name.clone();
        out.tyre_compound_idx = setup.tyre_compound_idx;
        out
    }

    /// Extracts the current live configuration back into an editable [`rbr_formats::setup::CarSetupDoc`].
    #[must_use]
    pub fn extract_setup(&self) -> rbr_formats::setup::CarSetupDoc {
        use rbr_formats::setup::{CarSetupDoc, CornerSetup};

        let mut corners = [CornerSetup::default(); 4];
        for (i, w) in self.wheels.iter().enumerate() {
            corners[i] = CornerSetup {
                spring_length: w.spring_length,
                spring_stiffness: w.spring_stiffness,
                helper_spring_min_length: w.helper_spring_min_length,
                helper_spring_length: w.helper_spring_length,
                helper_spring_stiffness: w.helper_stiffness,
                damping_bump: w.damp_bump_ls,
                damping_rebound: w.damp_rebound_ls,
                bump_high_speed_break: w.bump_hs_break,
                damping_bump_high_speed: w.damp_bump_hs,
                top_mount_slot: w.top_mount_slot,
                steering_rod_length: w.strut.steer_rod_len,
                strut_platform_height: w.strut_platform_height,
                wheel_axis_inclination: w.strut.wheel_axis_inclination,
                tyre_pressure_pa: w.tyre_pressure_pa,
            };
        }

        let lf_map = self
            .drive
            .center_diff
            .lf_active_map
            .unwrap_or_default();
        let has_bs_ranges = self.drive.bumpstop_stiffness_min > 0.0
            && self.drive.bumpstop_stiffness_max >= self.drive.bumpstop_stiffness_min
            && self.drive.bumpstop_stiffness_step > 0.0
            && self.drive.bumpstop_damping_min > 0.0
            && self.drive.bumpstop_damping_max >= self.drive.bumpstop_damping_min
            && self.drive.bumpstop_damping_step > 0.0;

        let extract_axle_hs = |w0: &WheelConfig,
                               w1: &WheelConfig,
                               r0: &rbr_formats::setup::CornerRanges|
         -> (Option<f32>, Option<f32>) {
            if !(w0.hs_rebound_enabled || w1.hs_rebound_enabled) {
                return (None, None);
            }
            let pick = |v0: f32, v1: f32, spec: rbr_formats::setup::RangeSpec| -> f32 {
                let lo = spec.min.min(spec.max);
                let hi = spec.min.max(spec.max);
                if ((v0 - hi).abs() < 1e-6 && v1 > v0) || ((v0 - lo).abs() < 1e-6 && v1 < v0) {
                    v1
                } else {
                    v0
                }
            };
            (
                Some(pick(
                    w0.rebound_hs_break,
                    w1.rebound_hs_break,
                    r0.bump_high_speed_break,
                )),
                Some(pick(
                    w0.damp_rebound_hs,
                    w1.damp_rebound_hs,
                    r0.damping_bump_high_speed,
                )),
            )
        };
        let (hs_reb_brk_f, hs_reb_damp_f) =
            extract_axle_hs(&self.wheels[0], &self.wheels[1], &self.setup_ranges.corners[0]);
        let (hs_reb_brk_r, hs_reb_damp_r) =
            extract_axle_hs(&self.wheels[2], &self.wheels[3], &self.setup_ranges.corners[2]);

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
            gear_ids: self.drive.gear_ids,
            final_drive_id: self.drive.final_drive_id,
            drop_gear_id: self.drive.drop_gear_id,
            number_of_gears: (self.drive.num_gears != self.base_num_gears)
                .then_some(self.drive.num_gears as u32),
            bumpstop_stiffness_front_ngp: (has_bs_ranges && self.front_bumpstop_override_active)
                .then_some(self.wheels[0].bumpstop_stiffness),
            bumpstop_damping_bump_front_ngp: (has_bs_ranges && self.front_bumpstop_override_active)
                .then_some(self.wheels[0].bumpstop_damping),
            bumpstop_damping_rebound_front_ngp: (has_bs_ranges
                && self.front_bumpstop_override_active)
                .then_some(self.wheels[0].bumpstop_damping * self.wheels[0].bumpstop_rebound_scale),
            bumpstop_stiffness_rear_ngp: (has_bs_ranges && self.rear_bumpstop_override_active)
                .then_some(self.wheels[2].bumpstop_stiffness),
            bumpstop_damping_bump_rear_ngp: (has_bs_ranges && self.rear_bumpstop_override_active)
                .then_some(self.wheels[2].bumpstop_damping),
            bumpstop_damping_rebound_rear_ngp: (has_bs_ranges && self.rear_bumpstop_override_active)
                .then_some(self.wheels[2].bumpstop_damping * self.wheels[2].bumpstop_rebound_scale),
            high_speed_break_rebound_front_ngp: hs_reb_brk_f,
            high_speed_damping_rebound_front_ngp: hs_reb_damp_f,
            high_speed_break_rebound_rear_ngp: hs_reb_brk_r,
            high_speed_damping_rebound_rear_ngp: hs_reb_damp_r,
            engine_features_ngp: self.engine.engine_features_ngp,
            center_diff_handbrake_release: self.drive.center_diff_handbrake_release,
            left_foot_brake_threshold: self.drive.left_foot_brake_threshold,
            center_diff_throttle: self.drive.center_diff.active_map.throttle_lock,
            center_diff_brake: self.drive.center_diff.active_map.brake_lock,
            center_diff_speed_vel: self.drive.center_diff.active_map.speed_knots_mps,
            center_diff_speed_factor: self.drive.center_diff.active_map.speed_lock,
            lf_center_diff_throttle: lf_map.throttle_lock,
            lf_center_diff_brake: lf_map.brake_lock,
            lf_center_diff_speed_vel: lf_map.speed_knots_mps,
            lf_center_diff_speed_factor: lf_map.speed_lock,
            front_diff_throttle: self.drive.front_diff.active_map.throttle_lock,
            front_diff_brake: self.drive.front_diff.active_map.brake_lock,
            front_diff_speed_vel: self.drive.front_diff.active_map.speed_knots_mps,
            front_diff_speed_factor: self.drive.front_diff.active_map.speed_lock,
            rear_diff_throttle: self.drive.rear_diff.active_map.throttle_lock,
            rear_diff_brake: self.drive.rear_diff.active_map.brake_lock,
            rear_diff_speed_vel: self.drive.rear_diff.active_map.speed_knots_mps,
            rear_diff_speed_factor: self.drive.rear_diff.active_map.speed_lock,
            corners,
            ..CarSetupDoc::default()
        }
    }

    /// Retail 127-iteration coupled 4-corner static equilibrium solver matching `RBR!0x004903d0`,
    /// `0x0048f680`, `0x0048f0f0` (car-local -> world), `0x0048f1d0`, `0x0048f350` (NGP patch
    /// at `0x0048f3b2` -> `0.075f` relaxation step and `0x004906f2` -> `127` max iterations),
    /// `0x0048ed00` + `0x0048e990` (Newton-Schulz orthonormalization), and `0x0048ec30..0x0048ecf6`
    /// with NGP's Toe sign fix (`NGP!DAT_10161a18 = -57.295776`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048f680, rbr_sse_non4gb:0x0048f0f0, rbr_sse_non4gb:0x0048f1d0, rbr_sse_non4gb:0x0048f350, rbr_sse_non4gb:0x0048ed00, rbr_sse_non4gb:0x0048e990, rbr_sse_non4gb:0x004903d0, rbr_sse_non4gb:0x0048ec30, rbr_sse_non4gb:0x0048ec60, rbr_sse_non4gb:0x0048eca0, rbr_sse_non4gb:0x0048ece0
    #[must_use]
    pub fn solve_static_geometry(&self) -> StaticGeometryReadout {
        const TYRE_RADIUS_M: f32 = 0.315; // `0x0072fca8`
        const K_TYRE: f32 = 300_000.0; // `0x0072fca4`
        const NGP_RELAX_STEP: f32 = 0.075; // NGP patch at `0x0048f3b2` (`DAT_101614bc`)
        const NGP_MAX_ITERS: usize = 127; // NGP patch at `0x004906f2` (`0x1e -> 0x7f`)

        let total_weight_n = (self.mass * 9.81).max(1_000.0);
        let mut r_car = glam::Mat3::IDENTITY;
        let mut strut_travel = [0.0f32; 4];
        let mut init_z_sum = 0.0f32;

        // Warm-start per-wheel travel near mid-stroke & CoG height above ground plane `z = 0`.
        for (i, w) in self.wheels.iter().enumerate() {
            let s_min = w.inner_bump_pos.min(w.outer_droop_pos) - w.strut_platform_height - 0.02;
            let s_max = w.inner_bump_pos.max(w.outer_droop_pos) - w.strut_platform_height + 0.02;
            strut_travel[i] = (0.5 * (s_min + s_max)).clamp(s_min, s_max);
            let pose = w.strut.solve(strut_travel[i], 0.0);
            init_z_sum += TYRE_RADIUS_M - (pose.hub_vf.z - self.cog_vf.z);
        }
        let mut pos_50 = Vec3::new(0.0, 0.0, (init_z_sum * 0.25).max(0.2));

        let mut poses = [self.wheels[0].strut.solve(strut_travel[0], 0.0); 4];
        for _iter in 0..NGP_MAX_ITERS {
            let mut converged = true;
            let mut f_z = [0.0f32; 4];
            let mut k_eff = [0.0f32; 4];
            let mut hub_world = [Vec3::ZERO; 4];

            for (i, w) in self.wheels.iter().enumerate() {
                let pose = w.strut.solve(strut_travel[i], 0.0);
                poses[i] = pose;
                // Exact `0x0048f0f0`: car-local VF -> world (`R_car * (p - cog) + pos_50`).
                let hw = r_car * (pose.hub_vf - self.cog_vf) + pos_50;
                hub_world[i] = hw;

                let strut_w = r_car * pose.strut_axis_vf;
                let sz = strut_w.z.abs().max(0.5);

                let static_strut_force = |s: f32| -> f32 {
                    const RETAIL_STATIC_BUMPSTOP_K: f32 = 300_000.0; // `RBR!0x0048f1d0`
                    let ev = w.evaluate_suspension(s, 0.0, 0.0);
                    let cpos = s + w.strut_platform_height;
                    let stop_f = if cpos < w.inner_bump_pos {
                        (w.inner_bump_pos - cpos) * RETAIL_STATIC_BUMPSTOP_K
                    } else if cpos > w.outer_droop_pos {
                        (w.outer_droop_pos - cpos) * RETAIL_STATIC_BUMPSTOP_K
                    } else {
                        0.0
                    };
                    ev.spring_force_n + stop_f
                };
                let f_susp_strut = static_strut_force(strut_travel[i]);
                let f_susp_z = f_susp_strut * sz;

                // Tangent stiffness along strut including helper spring & retail 300 kN/m stop (`0x0048f1d0`).
                let eps = 5e-4;
                let k_susp_strut = ((static_strut_force(strut_travel[i] - eps)
                    - static_strut_force(strut_travel[i] + eps))
                    / (2.0 * eps))
                    .max(5_000.0);
                let k_susp_z = k_susp_strut * sz * sz;
                k_eff[i] = (K_TYRE * k_susp_z) / (K_TYRE + k_susp_z);

                let tyre_deflect = TYRE_RADIUS_M - hw.z;
                let f_tyre = K_TYRE * tyre_deflect;

                // Exact series equilibrium step (`0x0048f350` with `1 / sz` motion ratio & NGP `0.075` step).
                let delta_s = (f_susp_z - f_tyre) / ((K_TYRE + k_susp_z) * sz);
                if delta_s.abs() > 1e-5 {
                    let s_min =
                        w.inner_bump_pos.min(w.outer_droop_pos) - w.strut_platform_height - 0.02;
                    let s_max =
                        w.inner_bump_pos.max(w.outer_droop_pos) - w.strut_platform_height + 0.02;
                    strut_travel[i] = (strut_travel[i] + NGP_RELAX_STEP * delta_s).clamp(s_min, s_max);
                    converged = false;
                }
                // Equilibrium corner force at series balance point.
                let f_eq = (K_TYRE * f_susp_z + k_susp_z * f_tyre) / (K_TYRE + k_susp_z);
                f_z[i] = f_eq.max(0.0);
            }

            // Coupled chassis heave & pitch/roll residual (`0x004904bf..0x004906e1`).
            let mut sum_k_vert = 0.0f32;
            let mut sum_fz = 0.0f32;
            let mut net_torque = Vec3::ZERO;
            let mut sum_k_pitch = 0.0f32;
            let mut sum_k_roll = 0.0f32;
            for i in 0..4 {
                sum_k_vert += k_eff[i];
                sum_fz += f_z[i];
                let arm = hub_world[i] - pos_50;
                net_torque += arm.cross(Vec3::new(0.0, 0.0, f_z[i]));
                sum_k_pitch += (arm.y * arm.y) * k_eff[i];
                sum_k_roll += (arm.x * arm.x) * k_eff[i];
            }

            let net_fz = sum_fz - total_weight_n;
            if sum_k_vert > 1e-3 {
                let dz = net_fz / sum_k_vert;
                if dz.abs() > 1e-5 {
                    pos_50.z += 0.8 * dz;
                    converged = false;
                }
            }
            let d_pitch = if sum_k_pitch > 1e-3 {
                (net_torque.x / sum_k_pitch).clamp(-0.25, 0.25)
            } else {
                0.0
            };
            let d_roll = if sum_k_roll > 1e-3 {
                (net_torque.y / sum_k_roll).clamp(-0.25, 0.25)
            } else {
                0.0
            };
            if d_pitch.abs() > 1e-5 || d_roll.abs() > 1e-5 {
                // Exact retail `RBR!0x0048ed00`: applies `R_x(0.5 * d_pitch) * R_x(0.5 * d_roll)`
                // (Warthog copy-paste of `R_x` instead of `R_y` on the lateral roll residual).
                let rot_step =
                    glam::Mat3::from_rotation_x(0.5 * d_pitch) * glam::Mat3::from_rotation_x(0.5 * d_roll);
                r_car *= rot_step;
                // Retail `0x0048e990` Newton-Schulz polar orthonormalization when `det ∉ [0.99, 1.01]`.
                let det = r_car.determinant();
                if !(0.99..=1.01).contains(&det) {
                    let mtm = r_car.transpose() * r_car;
                    r_car = r_car * 1.5 - (r_car * mtm) * 0.5;
                }
                converged = false;
            }
            if converged {
                break;
            }
        }

        let mut camber_deg = [0.0f32; 4];
        let mut toe_deg = [0.0f32; 4];
        let mut caster_deg = [0.0f32; 2];

        for (i, w) in self.wheels.iter().enumerate() {
            let pose = w.strut.solve(strut_travel[i], 0.0);
            // Retail `0x0048ec30`/`0x0048ec60`/`0x0048eca0` read car-local `spindle_axis_vf` (`+0x10`)
            // and `strut_axis_vf` (`+0x30`) at the coupled equilibrium `strut_travel[i]` (NOT `r_car * v`).
            let spin_vf = pose.spin_axis_vf;
            let strut_vf = pose.strut_axis_vf;

            // Exact `RBR!0x0048ec60` Camber: `(spindle.z / spindle.x) * (-1 L / +1 R) * 57.29578`.
            let sx = if spin_vf.x.abs() > 1e-5 {
                spin_vf.x
            } else if w.is_left {
                1.0
            } else {
                -1.0
            };
            let lr_camber_sign = if w.is_left { -1.0 } else { 1.0 };
            camber_deg[i] = (spin_vf.z / sx) * lr_camber_sign * 57.295_78;

            // Exact `RBR!0x0048eca0` Toe + NGP sign fix (`-57.295776` at `0x0054e690`/`0x0054e870`).
            let lr_toe_sign = if w.is_left { 1.0 } else { -1.0 };
            toe_deg[i] = (spin_vf.y / sx) * lr_toe_sign * (-57.295_776);

            // Exact `RBR!0x0048ec30` Caster (front axle only): `(strut.y / strut.z) * 57.29578`.
            if i < 2 {
                let sz = if strut_vf.z.abs() > 1e-5 {
                    strut_vf.z
                } else {
                    1.0
                };
                caster_deg[i] = (strut_vf.y / sz) * 57.295_78;
            }
        }

        // Exact `0x004906f9..0x00490936`: world Z of front/rear `joint_mount_vf` midpoint above road plane.
        let front_mid_vf = 0.5 * (self.wheels[0].strut.joint_mount_vf + self.wheels[1].strut.joint_mount_vf);
        let rear_mid_vf = 0.5 * (self.wheels[2].strut.joint_mount_vf + self.wheels[3].strut.joint_mount_vf);
        let front_z = (r_car * (front_mid_vf - self.cog_vf) + pos_50).z.max(0.0);
        let rear_z = (r_car * (rear_mid_vf - self.cog_vf) + pos_50).z.max(0.0);

        StaticGeometryReadout {
            camber_deg,
            toe_deg,
            caster_deg,
            front_ride_height_mm: front_z * 1_000.0,
            rear_ride_height_mm: rear_z * 1_000.0,
        }
    }

    /// Retail `CBrakesPage` UI brake bias readout (`RBR!0x00547d10`):
    /// `f = (FrontPistonArea / FrontRadiusEff) * P_front`, `r = (RearPistonArea / RearRadiusEff) * P_rear`.
    #[must_use]
    pub fn retail_ui_brake_bias_front(&self) -> f32 {
        let f_geo = self.wheels[0].brake_piston_area / self.wheels[0].brake_radius_eff.max(0.05);
        let r_geo = self.wheels[2].brake_piston_area / self.wheels[2].brake_radius_eff.max(0.05);
        let f = f_geo * self.drive.max_brake_pressure_front.max(0.0);
        let r = r_geo * self.drive.max_brake_pressure_rear.max(0.0);
        let sum = f + r;
        if !f.is_finite() || !sum.is_finite() || sum <= 1e-6 {
            0.0
        } else {
            (f / sum).clamp(0.0, 1.0)
        }
    }

    /// Computes retail `CGearsPage` forward-gear ratios, top speeds, and torque-vs-speed curves
    /// for a candidate `drop_gear_id` (`RBR!0x0054a990`, `0x00490940`, hardcoded `r = 0.315 m`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0054a990, rbr_sse_non4gb:0x00490940
    #[must_use]
    pub fn compute_gear_torque_curves(&self, drop_gear_id: u32) -> Vec<GearTorqueSummary> {
        let ratios: Vec<f32> = if let Ok(v) = validate_and_rebuild_gear_config(
            &self.drive.gear_table,
            &self.setup_ranges,
            self.drive.num_gears,
            self.drive.gear_ids,
            self.drive.final_drive_id,
            drop_gear_id,
            Some(self.drive.gear_ids),
            Some(self.drive.final_drive_id),
            Some(self.drive.drop_gear_id),
        ) {
            v.gear_ratios
        } else {
            self.drive.gear_ratios.clone()
        };

        // Exact `RBR!0x00490940` constants: `r = 0.315 m`, 20 knots over `0..9500 RPM` (`0.05 * 158.33333 rev/s`).
        const RETAIL_GRAPH_RADIUS_M: f32 = 0.315;
        let rpm_cap = self.engine.rpm_limit.clamp(1_000.0, 12_000.0);
        let mut out = Vec::new();
        for (idx, &total_ratio) in ratios.iter().enumerate().skip(2) {
            if !total_ratio.is_finite() || total_ratio <= 1e-4 {
                continue;
            }
            let gear_num = (idx - 1) as u8;
            let top_speed_mps =
                (rpm_cap / 60.0) * std::f32::consts::TAU / total_ratio * RETAIL_GRAPH_RADIUS_M;
            let top_speed_kmh = top_speed_mps * 3.6;
            let mut peak_wheel_torque_nm = 0.0f32;
            let mut samples = Vec::with_capacity(20);
            for knot in 0..20 {
                let rpm = (knot as f32) * 500.0;
                if rpm > rpm_cap + 250.0 {
                    break;
                }
                let rpm_eval = rpm.min(rpm_cap);
                let eng_tq = self.engine.sample_full_torque_nm(rpm_eval).max(0.0);
                let wheel_tq = eng_tq * total_ratio;
                let v_kmh = (rpm_eval / 60.0) * std::f32::consts::TAU / total_ratio
                    * RETAIL_GRAPH_RADIUS_M
                    * 3.6;
                peak_wheel_torque_nm = peak_wheel_torque_nm.max(wheel_tq);
                samples.push((v_kmh, wheel_tq));
            }
            out.push(GearTorqueSummary {
                gear_num,
                total_ratio,
                top_speed_kmh,
                peak_wheel_torque_nm,
                samples,
            });
        }
        out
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
        Self::from_documents_with_base_physics(
            name,
            surface,
            common_doc,
            surf_doc,
            range_doc,
            setup_doc,
            None,
        )
    }

    /// Parses and merges `.lsp` documents with optional base `Physics/physics.lsp` (`CAR_ROOT`
    /// `ControlUnit` inheritance matching `RBR!0x005377a0 -> 0x0052fea0`, `A2-O7-5`).
    pub fn from_documents_with_base_physics(
        name: String,
        surface: StageSurface,
        common_doc: &LspDocument,
        surf_doc: &LspDocument,
        range_doc: Option<&LspDocument>,
        setup_doc: Option<&LspDocument>,
        base_physics_doc: Option<&LspDocument>,
    ) -> Result<Self> {
        let mut cfg = Self::from_documents_inner(
            name.clone(),
            surface,
            common_doc,
            surf_doc,
            range_doc,
            setup_doc,
            base_physics_doc,
        )?;
        let (
            base_defaults,
            base_num_gears,
            base_wheel_bumpstops,
            base_front_bs_active,
            base_rear_bs_active,
        ) = if setup_doc.is_some() {
            match Self::from_documents_inner(
                name,
                surface,
                common_doc,
                surf_doc,
                range_doc,
                None,
                base_physics_doc,
            ) {
                Ok(base) => {
                    let bs = std::array::from_fn(|i| {
                        let w = &base.wheels[i];
                        (w.bumpstop_stiffness, w.bumpstop_damping, w.bumpstop_rebound_scale)
                    });
                    (
                        base.extract_setup(),
                        base.drive.num_gears,
                        bs,
                        base.front_bumpstop_override_active,
                        base.rear_bumpstop_override_active,
                    )
                }
                Err(_) => {
                    let bs = std::array::from_fn(|i| {
                        let w = &cfg.wheels[i];
                        (w.bumpstop_stiffness, w.bumpstop_damping, w.bumpstop_rebound_scale)
                    });
                    (
                        cfg.extract_setup(),
                        cfg.drive.num_gears,
                        bs,
                        cfg.front_bumpstop_override_active,
                        cfg.rear_bumpstop_override_active,
                    )
                }
            }
        } else {
            let bs = std::array::from_fn(|i| {
                let w = &cfg.wheels[i];
                (w.bumpstop_stiffness, w.bumpstop_damping, w.bumpstop_rebound_scale)
            });
            (
                cfg.extract_setup(),
                cfg.drive.num_gears,
                bs,
                cfg.front_bumpstop_override_active,
                cfg.rear_bumpstop_override_active,
            )
        };
        cfg.base_setup_defaults = Box::new(base_defaults);
        cfg.base_num_gears = base_num_gears;
        cfg.base_wheel_bumpstops = base_wheel_bumpstops;
        cfg.base_front_bumpstop_override_active = base_front_bs_active;
        cfg.base_rear_bumpstop_override_active = base_rear_bs_active;
        Ok(cfg)
    }

    fn from_documents_inner(
        name: String,
        surface: StageSurface,
        common_doc: &LspDocument,
        surf_doc: &LspDocument,
        range_doc: Option<&LspDocument>,
        setup_doc: Option<&LspDocument>,
        base_physics_doc: Option<&LspDocument>,
    ) -> Result<Self> {
        let common_defs = common_doc.def_entries();
        let surf_defs = surf_doc.def_entries();
        let base_defs = base_physics_doc
            .map(LspDocument::def_entries)
            .unwrap_or_default();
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
        let dangerous_acceleration_mps2 = f64_car("DangerousAcceleration")
            .and_then(finite_f32)
            .unwrap_or(1_000_000.0)
            .max(1.0);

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
        let mut max_steering_lock = f64_car("MaxSteeringLock").unwrap_or(1.35).abs() as f32;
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
        let mut front_arb_stiffness =
            f64_car("FrontRollBarStiffness").unwrap_or(20_000.0).max(0.0) as f32;
        let mut rear_arb_stiffness =
            f64_car("RearRollBarStiffness").unwrap_or(20_000.0).max(0.0) as f32;

        // Parse Engine + ControlUnit + EngineOptions + Setup Engine (`Features_NGP` ALS toggle).
        let engine_common = car_common.and_then(|b| b.sub_block("Engine"));
        let engine_surf = car_surf.and_then(|b| b.sub_block("Engine"));
        let engine_opts = range_root.and_then(|r| r.sub_block("EngineOptions"));
        let engine_setup = setup_root.and_then(|r| r.sub_block("Engine"));
        let ctrl_base = base_defs
            .iter()
            .find(|d| {
                d.def_type.eq_ignore_ascii_case("Car")
                    && d.def_name.eq_ignore_ascii_case("CAR_ROOT")
            })
            .and_then(|d| d.as_block().sub_block("ControlUnit"));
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
            ctrl_base,
            ctrl_common,
            ctrl_surf,
            drive_common,
            drive_surf,
            drive_opts,
        );

        let setup_ranges = range_doc
            .and_then(|d| rbr_formats::setup::CarSetupRanges::from_lsp(d, surface.lsp_stem()).ok())
            .unwrap_or_default();
        if range_doc.is_some() {
            // Exact `NGP.dll!0x1003f640 -> 0x10006610` cold-load clamping (matches `apply_setup`).
            let _ = rbr_formats::setup::clamp_ngp_setup_param(
                &mut max_steering_lock,
                setup_ranges.max_steering_lock.min,
                setup_ranges.max_steering_lock.max,
            );
            let _ = rbr_formats::setup::clamp_ngp_setup_param(
                &mut front_arb_stiffness,
                setup_ranges.front_roll_bar.min,
                setup_ranges.front_roll_bar.max,
            );
            let _ = rbr_formats::setup::clamp_ngp_setup_param(
                &mut rear_arb_stiffness,
                setup_ranges.rear_roll_bar.min,
                setup_ranges.rear_roll_bar.max,
            );
        }

        let parsed_drive = parse_drive(
            drive_common,
            drive_surf,
            drive_opts,
            drive_setup,
            ctrl_common,
            ctrl_surf,
            vcu_setup,
            &setup_ranges,
        )?;
        let ParsedDrive {
            drive,
            features_ngp,
            progressive_bumpstops: has_prog_bs_feature,
            hs_rebound_front,
            hs_rebound_rear,
            bumpstop_front,
            bumpstop_rear,
        } = parsed_drive;
        // Exact `NGP.dll!0x1005a028` + `0x100d7520`: progressive bumpstops activate iff BOTH
        // `DriveOptions.Features_NGP & 0x20000` AND `Engine.Features_NGP & 1` are set.
        let progressive_bumpstops = has_prog_bs_feature && ((engine.engine_features_ngp & 1) != 0);

        // Parse 4 wheels: LF, RF, LB, RB.
        let wheel_specs = [
            ("CAR_WHEEL_LF", "WheelLF", "SpringDamperLF", "WheelOptionsLF", "TyreLF", "LF", true, true),
            ("CAR_WHEEL_RF", "WheelRF", "SpringDamperRF", "WheelOptionsRF", "TyreRF", "RF", true, false),
            ("CAR_WHEEL_LB", "WheelLB", "SpringDamperLB", "WheelOptionsLB", "TyreLB", "LR", false, true),
            ("CAR_WHEEL_RB", "WheelRB", "SpringDamperRB", "WheelOptionsRB", "TyreRB", "RR", false, false),
        ];

        let corner_weight_n = mass * 9.81 * 0.25;
        let mut wheels_vec = Vec::with_capacity(4);
        let bumpstop_limits = (
            drive.bumpstop_stiffness_min,
            drive.bumpstop_stiffness_max,
            drive.bumpstop_stiffness_step,
            drive.bumpstop_damping_min,
            drive.bumpstop_damping_max,
            drive.bumpstop_damping_step,
        );

        for (idx, (def_name, setup_w_key, setup_sd_key, opt_w_key, setup_tyre_key, brake_tag, is_front, is_left)) in
            wheel_specs.into_iter().enumerate()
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
            let mut wheel = parse_wheel(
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
                features_ngp,
                progressive_bumpstops,
                hs_reb,
                bs_override,
                bumpstop_limits,
                &setup_ranges.corners[idx],
            );
            // Exact `NGP.dll!0x1005e730` + `0x100b7f20` + `0x100b8080`: scale per-wheel top-mount
            // and hub damage thresholds/maxima by `0.000714 * car_mass` (`≈ mass / 1400.56`, no clamp).
            let dmg_mass_scale = mass * 0.000_714;
            wheel.top_mount_dmg_force_thresh_n *= dmg_mass_scale;
            wheel.top_mount_dmg_force_max_n *= dmg_mass_scale;
            wheel.hub_dmg_torque_thresh_nm *= dmg_mass_scale;
            wheel.hub_dmg_torque_max_nm *= dmg_mass_scale;
            wheels_vec.push(wheel);
        }

        let wheels: [WheelConfig; 4] = [wheels_vec[0], wheels_vec[1], wheels_vec[2], wheels_vec[3]];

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

        let parse_hinged_body = |body_name: &str, body_id: u32| -> HingedBodyConfig {
            let mut def = HingedBodyConfig::default_for_id(body_id);
            let Some(b) = find_def("HingedBody", body_name) else {
                return def;
            };
            let v3 = |k: &str, fb: Vec3| -> Vec3 {
                b.field_vec3(k)
                    .map(|v| Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32))
                    .filter(|v| v.is_finite())
                    .unwrap_or(fb)
            };
            let f = |k: &str, fb: f32| -> f32 {
                b.field_f64(k)
                    .map(|x| x as f32)
                    .filter(|x| x.is_finite())
                    .unwrap_or(fb)
            };
            def.hinge_axis_rf = v3("vecHingeAxis_RF", def.hinge_axis_rf).normalize_or(def.hinge_axis_rf);
            def.zero_axis_rf = v3("vecZeroAxis_RF", def.zero_axis_rf).normalize_or(def.zero_axis_rf);
            def.hinge_point_rf = v3("vecHingePoint_RF", def.hinge_point_rf);
            def.hinge_axis_bf = v3("vecHingeAxis_BF", def.hinge_axis_bf).normalize_or(def.hinge_axis_bf);
            def.zero_axis_bf = v3("vecZeroAxis_BF", def.zero_axis_bf).normalize_or(def.zero_axis_bf);
            def.hinge_point_bf = v3("vecHingePoint_BF", def.hinge_point_bf);
            def.face_normal_bf = v3("vecFaceNormal_BF", def.face_normal_bf);
            def.face_area = f("FaceArea", def.face_area).max(0.0);
            def.min_angle = f("HingeMinAngle", def.min_angle);
            def.max_angle = f("HingeMaxAngle", def.max_angle).max(def.min_angle);
            def.default_angle = f("HingeDefaultAngle", def.default_angle).clamp(def.min_angle, def.max_angle);
            def.restitution = f("HingeRestitution", def.restitution).clamp(0.0, 1.0);
            def.inverse_mass = f("InverseMass", def.inverse_mass).max(1.0e-4);
            def.inv_inertia_diag = v3("vecLocalInverseInertiaDiagonal", def.inv_inertia_diag);
            def.inertia_hinge_axis = f("InertiaHingeAxis", def.inertia_hinge_axis);
            def.spring_rate = f("SpringRate", def.spring_rate).max(0.0);
            def.damping = f("Damping", def.damping).max(0.0);
            if let Some(u) = b.field_f64("Unlocked") {
                def.unlocked = u != 0.0;
            }
            if let Some(bc) = b.field_f64("BreakChain") {
                def.break_chain = bc != 0.0;
            }
            if let Some(id) = b.field_f64("BodyId") {
                def.body_id = (id.round().max(0.0)) as u32;
            }
            if let Some(st) = b.field_f64("Spring0Type") {
                def.stop_spring.spring_type = st.round().max(0.0) as u32;
                def.stop_spring.position = b
                    .field_f64("Spring0Pos")
                    .or_else(|| b.field_f64("Spring0Position"))
                    .map_or(def.stop_spring.position, |x| x as f32);
                def.stop_spring.stiffness = b
                    .field_f64("Spring0Stiff")
                    .or_else(|| b.field_f64("Spring0Stiffness"))
                    .map_or(def.stop_spring.stiffness, |x| (x as f32).max(0.0));
                def.stop_spring.damping = b
                    .field_f64("Spring0Damp")
                    .or_else(|| b.field_f64("Spring0Damping"))
                    .map_or(def.stop_spring.damping, |x| (x as f32).max(0.0));
                def.stop_spring.max_displacement = b
                    .field_f64("Spring0MaxDisp")
                    .or_else(|| b.field_f64("Spring0MaxDisplacement"))
                    .map_or(def.stop_spring.max_displacement, |x| (x as f32).max(0.0));
                def.stop_spring.span = b
                    .field_f64("Spring0Span")
                    .map_or(def.stop_spring.span, |x| (x as f32).max(0.0));
            }
            def
        };
        let hinged_bodies = [
            parse_hinged_body("CAR_DOOR_L", 0),
            parse_hinged_body("CAR_DOOR_R", 1),
            parse_hinged_body("CAR_BONNET", 2),
            parse_hinged_body("CAR_EXHAUSTPIPE", 3),
        ];

        let parse_mounted_body = |body_name: &str, body_id: u32, fb_base: Vec3| -> MountedBodyConfig {
            let mut def = MountedBodyConfig::default_for_id(body_id, fb_base);
            if let Some(b) = find_def("MountedBody", body_name) {
                if let Some(v) = b.field_vec3("vecBasePoint_PRF") {
                    let pt = Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
                    if pt.is_finite() {
                        def.base_point_prf = pt;
                    }
                }
                if let Some(im) = b.field_f64("InverseMass")
                    && im.is_finite()
                    && im > 0.0
                {
                    def.inverse_mass = im as f32;
                }
                if let Some(v) = b.field_vec3("vecLocalInverseInertiaDiagonal") {
                    let d = Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
                    if d.is_finite() {
                        def.inv_inertia_diag = d;
                    }
                }
                if let Some(id) = b.field_f64("BodyId") {
                    def.body_id = id.round().max(0.0) as u32;
                }
            }
            def
        };
        let mounted_bodies = [
            parse_mounted_body("CAR_BUMPER_F", 0, front_bumper_vf),
            parse_mounted_body("CAR_BUMPER_B", 1, rear_bumper_vf),
            parse_mounted_body("CAR_WING", 2, rear_wing_vf),
        ];

        let has_bs_ranges = drive.bumpstop_stiffness_min > 0.0
            && drive.bumpstop_stiffness_max >= drive.bumpstop_stiffness_min
            && drive.bumpstop_stiffness_step > 0.0
            && drive.bumpstop_damping_min > 0.0
            && drive.bumpstop_damping_max >= drive.bumpstop_damping_min
            && drive.bumpstop_damping_step > 0.0;
        let bs_triplet_valid = |ov: BumpstopAxleOverride| {
            matches!(
                (ov.stiffness, ov.damping_bump, ov.damping_rebound),
                (Some(k), Some(cb), Some(cr)) if k.is_finite() && cb.is_finite() && cr.is_finite() && k > 0.0 && cb > 0.0 && cr > 0.0
            )
        };
        let front_bumpstop_override_active = has_bs_ranges && bs_triplet_valid(bumpstop_front);
        let rear_bumpstop_override_active = has_bs_ranges && bs_triplet_valid(bumpstop_rear);

        let mut cfg = Self {
            name,
            source: None,
            identity: None,
            surface,
            mass,
            dangerous_acceleration_mps2,
            inertia_diag,
            cog_vf,
            chassis,
            chassis_hull: None,
            hinged_bodies,
            mounted_bodies,
            eff_wheel_radius,
            max_steering_lock,
            steering_rack_ratio,
            rack_sign_for_left: 1.0,
            max_steer_angle_rad: 0.54,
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
            setup_ranges,
            features_ngp,
            base_setup_defaults: Box::new(rbr_formats::setup::CarSetupDoc::default()),
            base_num_gears: 8,
            base_wheel_bumpstops: [(240_000.0, 14_000.0, 1.0); 4],
            front_bumpstop_override_active,
            rear_bumpstop_override_active,
            base_front_bumpstop_override_active: front_bumpstop_override_active,
            base_rear_bumpstop_override_active: rear_bumpstop_override_active,
        };
        cfg.recompute_steering_calibration();
        Ok(cfg)
    }

    /// Loads and attaches the car's `c_e_body` chunk `(16, 0)` [`ChassisHull`] from raw `.sgc`
    /// bytes, returning `true` on success.
    pub fn attach_sgc_collision_hull_bytes(&mut self, sgc_bytes: &[u8]) -> bool {
        if let Some(hull) = ChassisHull::from_sgc_bytes(sgc_bytes) {
            self.chassis_hull = Some(Arc::new(hull));
            true
        } else {
            false
        }
    }

    /// Loads and attaches the car's `c_e_body` chunk `(16, 0)` [`ChassisHull`] from a `.sgc` path
    /// on disk (or VFS fallback), returning `true` on success.
    pub fn attach_sgc_collision_hull_from_game_root(
        &mut self,
        game_root: &Path,
        vfs: &RbrVfs,
        car_sgc: &str,
    ) -> bool {
        let disk_path = rbr_formats::vfs::resolve_path_ci(game_root, car_sgc)
            .unwrap_or_else(|| game_root.join(car_sgc));
        if let Ok(bytes) = fs::read(&disk_path) {
            return self.attach_sgc_collision_hull_bytes(&bytes);
        }
        if let Ok(bytes) = vfs.read(car_sgc) {
            return self.attach_sgc_collision_hull_bytes(&bytes);
        }
        false
    }
}

fn diff_topology_for(
    drivetrain: DrivetrainType,
    is_center: bool,
    is_front: bool,
    kind: DiffType,
) -> rbr_formats::setup::NgpDiffTopology {
    use rbr_formats::setup::NgpDiffTopology;
    let active_axle = if is_center {
        drivetrain == DrivetrainType::Awd
    } else if is_front {
        matches!(drivetrain, DrivetrainType::Awd | DrivetrainType::Fwd)
    } else {
        matches!(drivetrain, DrivetrainType::Awd | DrivetrainType::Rwd)
    };
    if !active_axle {
        return NgpDiffTopology::Open;
    }
    match kind {
        DiffType::Active => NgpDiffTopology::Active,
        DiffType::Open | DiffType::None => NgpDiffTopology::Open,
        DiffType::Viscous => NgpDiffTopology::Viscous,
        DiffType::Mechanical | DiffType::Spool => NgpDiffTopology::Mechanical,
    }
}

/// Enforces `NGP.dll!0x1005d0d0` drivetrain-topology and `*DiffMapLockPct{Min,Max}_NGP` knot
/// clamping on a differential's active/LFB maps and syncs `lock_accel`/`lock_decel` from knot 0.
fn enforce_diff_map_topology(
    diff: &mut DiffConfig,
    topo: rbr_formats::setup::NgpDiffTopology,
) {
    use rbr_formats::setup::NgpDiffTopology;
    let lo = diff.active_map.lock_min.clamp(0.0, 1.0);
    let hi = diff.active_map.lock_max.clamp(lo, 1.0);
    match topo {
        NgpDiffTopology::Active => {
            diff.active_map.clamp_knots_to_bounds();
            if let Some(lf) = &mut diff.lf_active_map {
                lf.lock_min = lo;
                lf.lock_max = hi;
                lf.clamp_knots_to_bounds();
            }
        }
        NgpDiffTopology::Mechanical | NgpDiffTopology::Viscous => {
            diff.active_map.throttle_lock[0] = diff.active_map.throttle_lock[0].clamp(lo, hi);
            diff.active_map.brake_lock[0] = diff.active_map.brake_lock[0].clamp(lo, hi);
            for k in 1..11 {
                diff.active_map.throttle_lock[k] = 0.0;
                diff.active_map.brake_lock[k] = 0.0;
            }
            diff.active_map.speed_lock = [0.0; 11];
            if let Some(lf) = &mut diff.lf_active_map {
                lf.lock_min = lo;
                lf.lock_max = hi;
                lf.throttle_lock = [0.0; 11];
                lf.brake_lock = [0.0; 11];
                lf.speed_lock = [0.0; 11];
            }
        }
        NgpDiffTopology::Open => {
            diff.active_map.throttle_lock = [0.0; 11];
            diff.active_map.brake_lock = [0.0; 11];
            diff.active_map.speed_lock = [0.0; 11];
            if let Some(lf) = &mut diff.lf_active_map {
                lf.lock_min = lo;
                lf.lock_max = hi;
                lf.throttle_lock = [0.0; 11];
                lf.brake_lock = [0.0; 11];
                lf.speed_lock = [0.0; 11];
            }
        }
    }
    diff.active_map.sanitize_speed_knots();
    if let Some(lf) = &mut diff.lf_active_map {
        lf.sanitize_speed_knots();
    }
    diff.lock_accel = diff.active_map.throttle_lock[0].clamp(0.0, 0.99);
    diff.lock_decel = diff.active_map.brake_lock[0].clamp(0.0, 0.99);
}

#[inline]
fn finite_f32(v: f64) -> Option<f32> {
    let f = v as f32;
    f.is_finite().then_some(f)
}

#[inline]
fn saturating_u32_f64(v: f64) -> u32 {
    if !v.is_finite() || v <= 0.0 {
        0
    } else if v >= f64::from(u32::MAX) {
        u32::MAX
    } else {
        v.round() as u32
    }
}

/// Validated, complete gear-selector and effective-ratio bundle produced by
/// [`validate_and_rebuild_gear_config`].
struct ValidatedGearConfig {
    gear_ids: [u32; 8],
    final_drive_id: u32,
    drop_gear_id: u32,
    final_drive_ratio: f32,
    drop_gear_ratio: f32,
    gear_ratios: Vec<f32>,
}

/// Validates every selector against declared option ranges AND validates the complete effective
/// `gear_ratios` table (`raw_ratio * final_drive_ratio * drop_gear_ratio`) before publishing it:
/// - `num_gears` is capped to `4..=8` to match `gear_ids: [u32; 8]` (`GearId0..7`).
/// - Final Drive and Drop Gear must lie inside declared option ranges with finite positive ratios
///   in `[0.2, 20.0]`.
/// - Reverse (`gear_ratios[0]`) must be strictly negative and finite in `[-200.0, -0.1]`.
/// - Neutral (`gear_ratios[1]`) is always exact `0.0`.
/// - Forward gears (`gear_ratios[2..num_gears]`) must be strictly positive and finite in
///   `[0.1, 200.0]`, preventing product overflow (`Inf` -> `NaN` torque/RPM) and FD/DropGear aliasing.
///
/// Returns `Err` when an authored `DriveOptions` gear table / range spec has no legal candidate
/// for a required role, allowing cold loads to reject the invalid pack and live `apply_setup` to
/// retain the previous valid gear configuration untouched.
#[allow(clippy::too_many_arguments)]
fn validate_and_rebuild_gear_config(
    gear_table: &[(f32, f32)],
    ranges: &rbr_formats::setup::CarSetupRanges,
    num_gears_raw: usize,
    cand_gear_ids: [u32; 8],
    cand_fd_id: u32,
    cand_dg_id: u32,
    prev_gear_ids: Option<[u32; 8]>,
    prev_fd_id: Option<u32>,
    prev_dg_id: Option<u32>,
) -> std::result::Result<ValidatedGearConfig, String> {
    const MIN_FD_DG_RATIO: f32 = 0.2;
    const MAX_FD_DG_RATIO: f32 = 20.0;
    const MIN_EFF_GEAR_RATIO: f32 = 0.1;
    const MAX_EFF_GEAR_RATIO: f32 = 200.0;

    let num_gears = num_gears_raw.clamp(4, 8);
    let has_fd_range = ranges.final_drive_options.1 < u32::MAX;
    let has_dg_range = ranges.drop_gear_options.1 < u32::MAX;

    if gear_table.is_empty() && !has_fd_range && !has_dg_range {
        let defaults = [-12.0f32, 0.0, 12.5, 8.8, 6.6, 5.2, 4.3, 3.7];
        return Ok(ValidatedGearConfig {
            gear_ids: cand_gear_ids,
            final_drive_id: cand_fd_id,
            drop_gear_id: cand_dg_id,
            final_drive_ratio: 3.9,
            drop_gear_ratio: 1.0,
            gear_ratios: defaults[..num_gears].to_vec(),
        });
    }

    let table_len = gear_table.len();
    if table_len == 0 {
        return Err(
            "DriveOptions declared gear option ranges without any GearList entries".to_string(),
        );
    }
    let max_slot = (table_len - 1) as u32;

    let ratio_gop = |slot: u32| -> Option<f32> {
        let &(p, g) = gear_table.get(slot as usize)?;
        if p.is_finite() && g.is_finite() && p.abs() > 1e-4 {
            let r = g / p;
            r.is_finite().then_some(r)
        } else {
            None
        }
    };
    let ratio_pog = |slot: u32| -> Option<f32> {
        let &(p, g) = gear_table.get(slot as usize)?;
        if p.is_finite() && g.is_finite() && g.abs() > 1e-4 {
            let r = p / g;
            r.is_finite().then_some(r)
        } else {
            None
        }
    };

    // 1. Collect all individually legal Final Drive candidates in priority order (requested ->
    //    previous -> remaining declared range slots) and evaluate whole-table viability before
    //    committing, so an individually valid FD slot whose product overflows a gear role never
    //    prevents falling back to another legal FD/DG combination.
    let (fd_lo, fd_hi) = ranges.final_drive_options;
    let fd_valid = |slot: u32| -> bool {
        slot >= fd_lo
            && slot <= fd_hi
            && ratio_gop(slot)
                .is_some_and(|r| r.abs() >= MIN_FD_DG_RATIO && r.abs() <= MAX_FD_DG_RATIO)
    };
    let mut fd_candidates: Vec<u32> = Vec::new();
    if fd_valid(cand_fd_id) {
        fd_candidates.push(cand_fd_id);
    }
    if let Some(prev) = prev_fd_id.filter(|&s| fd_valid(s))
        && !fd_candidates.contains(&prev)
    {
        fd_candidates.push(prev);
    }
    if fd_lo <= max_slot && fd_lo <= fd_hi {
        for s in fd_lo..=fd_hi.min(max_slot) {
            if fd_valid(s) && !fd_candidates.contains(&s) {
                fd_candidates.push(s);
            }
        }
    }
    if fd_candidates.is_empty() {
        return Err(format!(
            "no legal FinalDrive slot in declared range {fd_lo}..={fd_hi}"
        ));
    }

    // 2. Collect all individually legal Drop Gear candidates in priority order.
    let (dg_lo, dg_hi) = ranges.drop_gear_options;
    let dg_valid = |slot: u32| -> bool {
        slot >= dg_lo
            && slot <= dg_hi
            && ratio_pog(slot)
                .is_some_and(|r| r.abs() >= MIN_FD_DG_RATIO && r.abs() <= MAX_FD_DG_RATIO)
    };
    let mut dg_candidates: Vec<(u32, f32, bool)> = Vec::new();
    let mut push_dg = |slot: u32| {
        if dg_valid(slot) && !dg_candidates.iter().any(|&(id, _, _)| id == slot) {
            dg_candidates.push((slot, ratio_pog(slot).unwrap_or(1.0).abs(), true));
        }
    };
    push_dg(cand_dg_id);
    if let Some(prev) = prev_dg_id {
        push_dg(prev);
    }
    if has_dg_range && dg_lo <= max_slot && dg_lo <= dg_hi {
        for s in dg_lo..=dg_hi.min(max_slot) {
            push_dg(s);
        }
    }
    if dg_candidates.is_empty() {
        if has_dg_range {
            return Err(format!(
                "no legal DropGear slot in declared range {dg_lo}..={dg_hi}"
            ));
        }
        dg_candidates.push((cand_dg_id, 1.0, false));
    }

    // 3. Try `(fd, dg)` combinations in priority order and accept the first combination that
    //    yields a complete, finite, role-valid gear table (Reverse < 0, Neutral == 0, Forward > 0).
    let mut last_err = String::from("no viable gear table combination found");
    for &final_drive_id in &fd_candidates {
        let Some(final_drive_ratio) = ratio_gop(final_drive_id).map(f32::abs) else {
            continue;
        };
        for &(drop_gear_id, drop_gear_ratio, dg_slot_reserved) in &dg_candidates {
            let fd_dg_prod = final_drive_ratio * drop_gear_ratio;
            if !fd_dg_prod.is_finite() || fd_dg_prod <= 0.0 {
                last_err = "non-finite final-drive * drop-gear product".to_string();
                continue;
            }

            let is_fd_or_dg_slot = |slot: u32| -> bool {
                let in_fd = has_fd_range && slot >= fd_lo && slot <= fd_hi;
                let in_dg = has_dg_range && slot >= dg_lo && slot <= dg_hi;
                in_fd
                    || in_dg
                    || slot == final_drive_id
                    || (dg_slot_reserved && slot == drop_gear_id)
            };

            let eff_ratio = |slot: u32| -> Option<f32> {
                let raw = ratio_gop(slot)?;
                let eff = raw * fd_dg_prod;
                (eff.is_finite()
                    && eff.abs() >= MIN_EFF_GEAR_RATIO
                    && eff.abs() <= MAX_EFF_GEAR_RATIO)
                    .then_some(eff)
            };

            let mut gear_ids = cand_gear_ids;

            // Slot 0 = Reverse (strictly negative, finite effective ratio).
            let rev_valid = |slot: u32| -> bool {
                !is_fd_or_dg_slot(slot)
                    && eff_ratio(slot).is_some_and(|e| e <= -MIN_EFF_GEAR_RATIO)
            };
            if !rev_valid(gear_ids[0]) {
                if let Some(prev) = prev_gear_ids.map(|p| p[0]).filter(|&s| rev_valid(s)) {
                    gear_ids[0] = prev;
                } else if let Some(s) = (0..=max_slot).find(|&s| rev_valid(s)) {
                    gear_ids[0] = s;
                } else {
                    last_err = "no legal Reverse gear slot in DriveOptions gear table".to_string();
                    continue;
                }
            }

            // Slot 1 = Neutral (effective ratio is always exact 0.0; sanitize selector to a zero slot).
            let neutral_valid = |slot: u32| -> bool {
                gear_table
                    .get(slot as usize)
                    .is_some_and(|&(p, g)| p.abs() <= 1e-4 || g.abs() <= 1e-4)
            };
            if !neutral_valid(gear_ids[1]) {
                if let Some(prev) = prev_gear_ids.map(|p| p[1]).filter(|&s| neutral_valid(s)) {
                    gear_ids[1] = prev;
                } else if neutral_valid(2) {
                    gear_ids[1] = 2;
                } else if let Some(s) = (0..=max_slot).find(|&s| neutral_valid(s)) {
                    gear_ids[1] = s;
                }
            }

            // Slots 2..num_gears = Forward gears (strictly positive, finite effective ratio).
            let fwd_valid = |slot: u32| -> bool {
                !is_fd_or_dg_slot(slot)
                    && eff_ratio(slot).is_some_and(|e| e >= MIN_EFF_GEAR_RATIO)
            };
            let mut all_fwd_ok = true;
            for g in 2..num_gears {
                if !fwd_valid(gear_ids[g]) {
                    if let Some(prev) = prev_gear_ids.map(|p| p[g]).filter(|&s| fwd_valid(s)) {
                        gear_ids[g] = prev;
                    } else if let Some(s) = (0..=max_slot).find(|&s| fwd_valid(s)) {
                        gear_ids[g] = s;
                    } else {
                        last_err = format!(
                            "no legal forward gear slot for gear index {g} in DriveOptions gear table"
                        );
                        all_fwd_ok = false;
                        break;
                    }
                }
            }
            if !all_fwd_ok {
                continue;
            }

            // Build and verify the complete effective table before publishing.
            let mut gear_ratios = Vec::with_capacity(num_gears);
            let mut table_ok = true;
            for (g, &slot) in gear_ids.iter().enumerate().take(num_gears) {
                if g == 1 {
                    gear_ratios.push(0.0);
                    continue;
                }
                let Some(eff) = eff_ratio(slot) else {
                    last_err = format!(
                        "effective gear ratio overflow/invalid at gear index {g} (slot {slot})"
                    );
                    table_ok = false;
                    break;
                };
                if g == 0 && !(-MAX_EFF_GEAR_RATIO..=-MIN_EFF_GEAR_RATIO).contains(&eff) {
                    last_err = format!("invalid effective Reverse gear ratio {eff}");
                    table_ok = false;
                    break;
                }
                if g >= 2 && !(MIN_EFF_GEAR_RATIO..=MAX_EFF_GEAR_RATIO).contains(&eff) {
                    last_err = format!("invalid effective forward gear ratio {eff} at index {g}");
                    table_ok = false;
                    break;
                }
                gear_ratios.push(eff);
            }
            if table_ok {
                return Ok(ValidatedGearConfig {
                    gear_ids,
                    final_drive_id,
                    drop_gear_id,
                    final_drive_ratio,
                    drop_gear_ratio,
                    gear_ratios,
                });
            }
        }
    }

    Err(last_err)
}

/// Recomputes all wheel fields derived from setup parameters (`top_mount_vf`, `strut.top_mount_vf`,
/// `strut.strut_dim_z_eff`, `helper_stroke`, `helper_travel`, `bumpstop_range`, and 1G equilibrium
/// `droop_strut_len` under `RBR!0x0052e090`). Shared by [`parse_wheel`] and [`CarPhysicsConfig::apply_setup`].
fn recompute_wheel_derived(w: &mut WheelConfig, corner_weight_n: f32) {
    let slot_count = (w.top_mount_slot_count as usize).clamp(1, 8);
    let clamped_slot = (w.top_mount_slot as usize).min(slot_count - 1);
    w.top_mount_slot = clamped_slot as u32;
    w.top_mount_vf = w.top_mount_slots[clamped_slot];
    w.strut.top_mount_vf = w.top_mount_vf;
    w.strut.strut_dim_z_eff = w.strut_dim_z + w.strut_platform_height;

    // Exact `NGP.dll!0x10059a94–0x10059ab4`: helper solid height is always derived as
    // `0.4 * HelperSpringLength` (ignoring stale authored `HelperSpringMinLength` values).
    w.helper_spring_min_length = (w.helper_spring_length * 0.4).clamp(0.0, w.helper_spring_length);
    w.helper_stroke = (w.helper_spring_length - w.helper_spring_min_length).max(0.0);
    w.helper_travel = if w.helper_stiffness > 1.0 && w.helper_stroke > 1e-4 {
        (w.helper_stroke * (1.0 + w.helper_stiffness / w.spring_stiffness)).clamp(0.0, 0.25)
    } else {
        0.0
    };

    w.bumpstop_range = if w.strut_platform_height >= 0.0 && w.strut_platform_height <= 0.05 {
        (0.05 - w.strut_platform_height).max(0.0)
    } else {
        0.0
    };

    // Exact 1G equilibrium `strut_travel` under `RBR!0x0052e090` (`SpringLength` + helper series
    // + coil-bind) so resting ride height tracks live changes to `spring_length`, `spring_stiffness`,
    // `helper_*`, and `top_mount_vf.z`.
    let f_bind = w.helper_stroke * w.helper_stiffness;
    let static_travel_1g = if w.helper_stiffness > 1.0 && w.helper_stroke > 1e-6 && corner_weight_n < f_bind {
        let k_series =
            (w.spring_stiffness * w.helper_stiffness) / (w.spring_stiffness + w.helper_stiffness);
        w.spring_length + w.helper_spring_length - corner_weight_n / k_series
    } else {
        w.spring_length + w.helper_spring_min_length - corner_weight_n / w.spring_stiffness
    };
    let static_sag = (w.outer_droop_pos - static_travel_1g).clamp(0.02, w.max_travel * 0.85);
    w.droop_strut_len = (w.top_mount_vf.z - w.static_hub_z_vf + static_sag).clamp(0.28, 0.90);
}

#[allow(clippy::too_many_arguments)]
fn parse_engine(
    engine_common: Option<LspBlock<'_>>,
    engine_surf: Option<LspBlock<'_>>,
    engine_opts: Option<LspBlock<'_>>,
    engine_setup: Option<LspBlock<'_>>,
    car_options: Option<LspBlock<'_>>,
    ctrl_base: Option<LspBlock<'_>>,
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
            .or_else(|| ctrl_base.and_then(|b| b.field_f64(key)))
    };

    let rpm_limit = f64_ctrl("RPMLimit")
        .or_else(|| f64_eng("MaxRPM"))
        .and_then(finite_f32)
        .unwrap_or(7500.0)
        .clamp(4500.0, 12_000.0);
    let idle_rpm = f64_eng("IdleRPM_NGP")
        .or_else(|| f64_eng("IdleRPM"))
        .and_then(finite_f32)
        .unwrap_or(1100.0)
        .clamp(600.0, 2500.0);
    let engine_brake_pct = f64_eng("BrakeCoefficient_NGP")
        .and_then(finite_f32)
        .unwrap_or(20.0);
    let engine_brake_coef = if engine_brake_pct > 1.0 {
        (engine_brake_pct / 100.0).clamp(0.05, 0.55)
    } else {
        engine_brake_pct.clamp(0.05, 0.55)
    };
    let max_torque_ngp = f64_eng("MaxTorque_NGP")
        .and_then(finite_f32)
        .map(|v| v.clamp(50.0, 5_000.0));

    // 1. Prefer NGP arbitrary 16-knot torque curve (`Tq_00_RPM_NGP`..`Tq_15_RPM_NGP` + `Tq_00_NGP`..`Tq_15_NGP`).
    //    Exact `NGP.dll!0x1004af92..0x1004afef`:
    //    - All 16 raw `(omega_rad_s, norm_tq)` knots populate `[def + 0x2244]` (`volumetric_efficiency_lut`).
    //    - Knots with `i > 0 && Tq_i_NGP <= 0.0` are SKIPPED from `torque_curve` (`0x1004afb2..0x1004afc0`),
    //      preventing trailing 0.0 knots from collapsing top-end torque (e.g. Citroen DS3 R3-MAX at 6800 RPM).
    const RAD_S_PER_RPM: f32 = std::f32::consts::TAU / 60.0;
    let mut volumetric_efficiency_lut = DEFAULT_VOLUMETRIC_EFFICIENCY_LUT;
    let mut curve: Vec<(f32, f32)> = Vec::new();
    if let Some(peak_tq) = max_torque_ngp {
        let mut raw_ve_count = 0usize;
        for (i, ve_slot) in volumetric_efficiency_lut.iter_mut().enumerate() {
            let rpm_key = format!("Tq_{i:02}_RPM_NGP");
            let tq_key = format!("Tq_{i:02}_NGP");
            if let (Some(r), Some(t)) = (
                f64_eng(&rpm_key).and_then(finite_f32),
                f64_eng(&tq_key).and_then(finite_f32),
            ) {
                let r_clamped = r.clamp(0.0, 25_000.0);
                let norm_ve = if t <= 2.5 {
                    t.clamp(0.0, 2.5)
                } else {
                    (t / peak_tq.max(1.0)).clamp(0.0, 2.5)
                };
                *ve_slot = (r_clamped * RAD_S_PER_RPM, norm_ve);
                raw_ve_count += 1;
                // `NGP.dll!0x1004afb2..0x1004afc0`: skip `i > 0 && Tq_i_NGP <= 0.0`.
                if i > 0 && t <= 0.0 {
                    continue;
                }
                let t_nm = if t <= 2.5 { t * peak_tq } else { t };
                curve.push((r_clamped, t_nm.clamp(0.0, 5_000.0)));
            }
        }
        if raw_ve_count > 0 && raw_ve_count < 16 {
            let last = volumetric_efficiency_lut[raw_ve_count - 1];
            for slot in &mut volumetric_efficiency_lut[raw_ve_count..] {
                *slot = last;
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
            if let Some(tq) = co.field_f64(&key).and_then(finite_f32) {
                curve.push((step as f32 * 500.0, tq.clamp(0.0, 5_000.0)));
            }
        }
    }

    // 3. Fallback: stock RBR volumetric-efficiency curve `VE00..VE15` scaled to rally peak torque.
    let mut stock_ve_raw = Vec::new();
    let mut stock_max_ve = 0.0f32;
    for i in 0..16 {
        if let Some(ve) = f64_eng(&format!("VE{i:02}")).and_then(finite_f32) {
            let v = ve.clamp(0.0, 10_000.0);
            stock_max_ve = stock_max_ve.max(v);
            stock_ve_raw.push((i, i as f32 * (rpm_limit / 14.0), v));
        }
    }
    if max_torque_ngp.is_none() && stock_max_ve > 0.01 {
        for &(i, r, v) in &stock_ve_raw {
            volumetric_efficiency_lut[i] = (r * RAD_S_PER_RPM, (v / stock_max_ve).clamp(0.0, 1.5));
        }
    }
    if curve.len() < 4 {
        curve.clear();
        let stock_peak = max_torque_ngp.unwrap_or(500.0);
        if stock_max_ve > 0.01 {
            for &(_, r, v) in &stock_ve_raw {
                curve.push((r, (v / stock_max_ve) * stock_peak));
            }
        } else {
            curve = vec![
                (0.0, 220.0),
                (2000.0, 340.0),
                (4000.0, 480.0),
                (6000.0, 420.0),
                (rpm_limit, 300.0),
            ];
        }
    }

    curve.sort_by(|a, b| a.0.total_cmp(&b.0));
    let max_torque_nm = max_torque_ngp
        .unwrap_or_else(|| curve.iter().map(|&(_, t)| t).fold(0.0f32, f32::max))
        .clamp(120.0, 5_000.0);

    // Exact `RBR!0x005377a0 -> 0x00536a90 -> 0x0052fea0` (`A2-O7-5`): omitted `Gear*Upshift`/
    // `Downshift` default to `0.0` (inheriting from `Physics/physics.lsp` `CAR_ROOT -> ControlUnit`
    // when authored, e.g. `6200` on vanilla `physics.rbz` vs `0.0` on RSF/NGP's emptied base block).
    let mut upshift_rpm = [0.0f32; 8];
    let mut downshift_rpm = [0.0f32; 8];
    for g in 0..8 {
        upshift_rpm[g] = f64_ctrl(&format!("Gear{g}Upshift"))
            .and_then(finite_f32)
            .unwrap_or(0.0)
            .clamp(0.0, 20_000.0);
        downshift_rpm[g] = f64_ctrl(&format!("Gear{g}Downshift"))
            .and_then(finite_f32)
            .unwrap_or(0.0)
            .clamp(0.0, 20_000.0);
    }

    let drivetrain_loss = drive_opts
        .and_then(|b| b.field_f64("DriveTrainLoss_NGP"))
        .and_then(finite_f32)
        .map_or(0.10, |pct| (pct / 100.0).clamp(0.0, 0.35));

    let inertia = drive_surf
        .and_then(|b| b.field_f64("EngineInertia"))
        .or_else(|| drive_common.and_then(|b| b.field_f64("EngineInertia")))
        .and_then(finite_f32)
        .unwrap_or(0.18)
        .clamp(0.06, 0.60);

    let engine_type_ngp = f64_eng("EngineType_NGP").map(saturating_u32_f64);
    let is_ngp_engine = engine_type_ngp.is_some_and(|bits| (bits & 2) != 0);
    let is_turbo = match engine_type_ngp {
        Some(bits) => (bits & 1) != 0,
        None => match f64_eng("Turbo") {
            Some(v) => v.is_finite() && v.abs() > 0.5,
            // `CEngine::CDef::ctor` (`rbr_sse_non4gb:0x0050f2b9`) defaults `Turbo = 1` on stock cars
            // with an `Engine` block omitting `Turbo` (`c_xsara`, `h_accent`, `m_lancer`, `s_i2000`,
            // `s_i2003`, `t_coroll`); bare synthetic `("((\"PhysicsEngine\"))")` test docs stay NA.
            None => engine_common.is_some() || engine_surf.is_some(),
        },
    };
    let engine_features_ngp = engine_setup
        .and_then(|b| b.field_f64("Features_NGP"))
        .map_or(0, saturating_u32_f64);
    // Exact `RBR!0x0050e498` + `EngineType_NGP & 1`: ALS is gated on turbo engine type, NOT
    // `Engine.Features_NGP & 1` (which is NGP `ProgressiveBumpStops`, `NGP!0x1005a028`).
    let als_enabled = is_turbo;
    let torque_cut = f64_eng("TorqueCut_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.50)
        .clamp(0.05, 0.95);
    let cylinder_volume_m3 = f64_eng("CylinderVolume_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.0005)
        .clamp(0.0001, 0.0020);
    let inlet_pipe_area_m2 = f64_eng("InletPipeArea_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.0020)
        .clamp(0.0004, 0.015);
    let idle_speed_throttle = f64_eng("IdleSpeedThrottle_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.12)
        .clamp(0.02, 0.45);

    let th_def = EngineThermalConfig::default();
    let rad_mass_min = f64_eng("RadiatorCoolantMassLowerBound_NGP")
        .and_then(finite_f32)
        .map_or(th_def.radiator_coolant_mass_min_kg, |v| v.clamp(0.1, 15.0));
    let rad_mass_max = f64_eng("RadiatorCoolantMassUpperBound_NGP")
        .and_then(finite_f32)
        .map_or(th_def.radiator_coolant_mass_max_kg, |v| v.clamp(rad_mass_min, 35.0));
    let mut cyl_oil_max_pressure = th_def.cyl_oil_max_pressure;
    let mut cyl_oil_min_pressure = th_def.cyl_oil_min_pressure;
    let mut cyl_oil_min_flow_pct = th_def.cyl_oil_min_flow_pct;
    for i in 0..4 {
        if let Some(v) = f64_eng(&format!("MaxOilGalleryFlowPressure_{i:02}_NGP")).and_then(finite_f32) {
            cyl_oil_max_pressure[i] = v.clamp(1_000.0, 50_000_000.0);
        }
        if let Some(v) = f64_eng(&format!("MinOilGalleryFlowPressure_{i:02}_NGP")).and_then(finite_f32) {
            cyl_oil_min_pressure[i] = v.clamp(100.0, cyl_oil_max_pressure[i]);
        }
        if let Some(v) = f64_eng(&format!("MinOilFlowRatePercentage_{i:02}_NGP")).and_then(finite_f32) {
            cyl_oil_min_flow_pct[i] = v.clamp(0.02, 0.50);
        }
    }
    let turbo_oil_max_pressure = f64_eng("TurboMaxOilFlowPressure_NGP")
        .and_then(finite_f32)
        .map_or(th_def.turbo_oil_max_pressure, |v| v.clamp(1_000.0, 50_000_000.0));
    let turbo_oil_min_pressure = f64_eng("TurboMinOilFlowPressure_NGP")
        .and_then(finite_f32)
        .map_or(th_def.turbo_oil_min_pressure, |v| {
            v.clamp(100.0, turbo_oil_max_pressure)
        });
    let thermal = EngineThermalConfig {
        dissipated_heat_fraction: f64_eng("DissipatedHeatFraction_NGP")
            .and_then(finite_f32)
            .map_or(th_def.dissipated_heat_fraction, |v| v.clamp(0.10, 0.65)),
        engine_mass_kg: f64_eng("EngineMass_NGP")
            .and_then(finite_f32)
            .map_or(th_def.engine_mass_kg, |v| v.clamp(5.0, 200.0)),
        heat_transfer_coeff: f64_eng("EngineHeatTransferCoefficient_NGP")
            .and_then(finite_f32)
            .map_or(th_def.heat_transfer_coeff, |v| v.clamp(500.0, 10_000.0)),
        coolant_duct_area: f64_eng("EngineCoolantDuctArea_NGP")
            .and_then(finite_f32)
            .map_or(th_def.coolant_duct_area, |v| v.clamp(0.1, 3.0)),
        engine_coolant_mass_kg: f64_eng("EngineCoolantHeatStateMassUpperBound_NGP")
            .and_then(finite_f32)
            .map_or(th_def.engine_coolant_mass_kg, |v| v.clamp(0.4, 15.0)),
        thermostat_open_k: f64_eng("ThermostatOpeningTemperature_NGP")
            .and_then(finite_f32)
            .map_or(th_def.thermostat_open_k, |v| v.clamp(330.0, 380.0)),
        water_pump_flow_kg_s: f64_eng("WaterPumpMassFlowRate_NGP")
            .and_then(finite_f32)
            .map_or(th_def.water_pump_flow_kg_s, |v| v.clamp(0.3, 12.0)),
        radiator_coolant_mass_kg: f64_eng("RadiatorCoolantHeatStateMassUpperBound_NGP")
            .and_then(finite_f32)
            .map_or(rad_mass_max, |v| v.clamp(0.5, 35.0)),
        radiator_coolant_mass_min_kg: rad_mass_min,
        radiator_coolant_mass_max_kg: rad_mass_max,
        radiator_area: f64_eng("RadiatorArea_NGP")
            .and_then(finite_f32)
            .map_or(th_def.radiator_area, |v| v.clamp(0.25, 6.0)),
        base_air_cooling: f64_eng("BaseAirCooling_NGP")
            .and_then(finite_f32)
            .map_or(th_def.base_air_cooling, |v| v.clamp(100.0, 3000.0)),
        velocity_air_cooling: f64_eng("VelocityAirCooling_NGP")
            .and_then(finite_f32)
            .map_or(th_def.velocity_air_cooling, |v| v.clamp(5.0, 120.0)),
        oil_capacity_l: f64_eng("OilCapacity_NGP")
            .and_then(finite_f32)
            .map_or(th_def.oil_capacity_l, |v| v.clamp(1.0, 30.0)),
        oil_pump_output: f64_eng("OilPumpOutput_NGP")
            .and_then(finite_f32)
            .map_or(th_def.oil_pump_output, |v| v.clamp(1e-5, 0.01)),
        cyl_oil_max_pressure,
        cyl_oil_min_pressure,
        cyl_oil_min_flow_pct,
        turbo_oil_max_pressure,
        turbo_oil_min_pressure,
        cyl_oil_friction_coeff: f64_eng("CylinderOilFrictionTorqueCoefficient_NGP")
            .and_then(finite_f32)
            .map_or(th_def.cyl_oil_friction_coeff, |v| v.clamp(0.0, 400.0)),
        high_temp_friction_coeff: f64_eng("HighTemperatureFrictionLossTorqueCoefficient_NGP")
            .and_then(finite_f32)
            .map_or(th_def.high_temp_friction_coeff, |v| v.clamp(0.0, 50.0)),
        friction_loss_temp_k: f64_eng("FrictionLossTemperatureThreshold_NGP")
            .and_then(finite_f32)
            .map_or(th_def.friction_loss_temp_k, |v| v.clamp(340.0, 460.0)),
    };

    let turbo_def = TurboConfig::default();
    let mut turbine_backpressure_lut = turbo_def.turbine_backpressure_lut;
    for (i, slot) in turbine_backpressure_lut.iter_mut().enumerate() {
        if let Some(p) = f64_eng(&format!("TurboTurbineBackPressure_{i:02}"))
            .or_else(|| f64_eng(&format!("TurboTurbineBackPressure{i:02}")))
            .and_then(finite_f32)
            && p > 0.0
        {
            slot.1 = p.clamp(50_000.0, 800_000.0);
        }
    }
    let turbo = TurboConfig {
        inertia_kg_m2: f64_eng("TurboInertia_NGP")
            .or_else(|| f64_eng("TurboInertia"))
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .map_or(turbo_def.inertia_kg_m2, |v| v.clamp(1.0e-5, 0.1)),
        friction_linear: f64_eng("TurboLinearFrictionFactor_NGP")
            .and_then(finite_f32)
            .filter(|&v| v >= 0.0)
            .unwrap_or(turbo_def.friction_linear),
        friction_square: f64_eng("TurboSquareFrictionFactor_NGP")
            .and_then(finite_f32)
            .filter(|&v| v >= 0.0)
            .unwrap_or(turbo_def.friction_square),
        compressor_coeff: f64_eng("TurboCompressorCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .map_or(turbo_def.compressor_coeff, |v| v.clamp(0.1, 10.0)),
        turbine_coeff: f64_eng("TurboTurbineCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .map_or(turbo_def.turbine_coeff, |v| v.clamp(0.1, 10.0)),
        bov_min_pressure_pa: f64_eng("TurboMinBlowOffPressure_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.bov_min_pressure_pa),
        bov_max_pressure_pa: f64_eng("TurboMaxBlowOffPressure_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.bov_max_pressure_pa),
        bov_coeff: f64_eng("TurboBlowOffCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.bov_coeff),
        wg_min_delta_pa: f64_eng("TurboMinWasteGatePressure_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.wg_min_delta_pa),
        wg_max_delta_pa: f64_eng("TurboMaxWasteGatePressure_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.wg_max_delta_pa),
        wg_coeff: f64_eng("TurboWasteGateCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.wg_coeff),
        hosing_damage_loss_coeff: f64_eng("TurboHosingDamageLossCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v >= 0.0)
            .unwrap_or(turbo_def.hosing_damage_loss_coeff),
        inlet_pipe_air_flow_coeff: f64_eng("InletPipeAirFlowCoefficient_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(turbo_def.inlet_pipe_air_flow_coeff),
        turbine_backpressure_lut,
    };

    EngineConfig {
        torque_curve: curve,
        volumetric_efficiency_lut,
        turbo,
        idle_rpm,
        rpm_limit,
        max_torque_nm,
        engine_brake_coef,
        drivetrain_loss,
        inertia,
        is_turbo,
        is_ngp_engine,
        engine_type_ngp: engine_type_ngp.unwrap_or(0),
        als_enabled,
        engine_features_ngp,
        torque_cut,
        cylinder_volume_m3,
        inlet_pipe_area_m2,
        idle_speed_throttle,
        thermal,
        head_gasket_durability: 1.0,
        upshift_rpm,
        downshift_rpm,
    }
}

/// Normalizes `HandbrakePercentage_NGP` identically to `NGP.dll!0x100452e0/0x10045546`:
/// nonpositive or non-finite values fall back to `1.0`; values in `(0.0, 1.0]` are kept exact.
#[inline]
fn normalize_handbrake_pct(v: f32) -> f32 {
    if !v.is_finite() || v <= 0.0 {
        1.0
    } else {
        v.min(1.0)
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct BumpstopAxleOverride {
    stiffness: Option<f32>,
    damping_bump: Option<f32>,
    damping_rebound: Option<f32>,
}

struct ParsedDrive {
    drive: DriveConfig,
    features_ngp: u32,
    progressive_bumpstops: bool,
    hs_rebound_front: (Option<f32>, Option<f32>),
    hs_rebound_rear: (Option<f32>, Option<f32>),
    bumpstop_front: BumpstopAxleOverride,
    bumpstop_rear: BumpstopAxleOverride,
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
    setup_ranges: &rbr_formats::setup::CarSetupRanges,
) -> Result<ParsedDrive> {
    let f64_drv = |key: &str| -> Option<f64> {
        drive_setup
            .and_then(|b| b.field_f64(key))
            .filter(|v| v.is_finite())
            .or_else(|| drive_surf.and_then(|b| b.field_f64(key)).filter(|v| v.is_finite()))
            .or_else(|| drive_common.and_then(|b| b.field_f64(key)).filter(|v| v.is_finite()))
            .or_else(|| drive_opts.and_then(|b| b.field_f64(key)).filter(|v| v.is_finite()))
    };
    let f64_ctrl = |key: &str| -> Option<f64> {
        vcu_setup
            .and_then(|b| b.field_f64(key))
            .filter(|v| v.is_finite())
            .or_else(|| ctrl_surf.and_then(|b| b.field_f64(key)).filter(|v| v.is_finite()))
            .or_else(|| ctrl_common.and_then(|b| b.field_f64(key)).filter(|v| v.is_finite()))
            .or_else(|| f64_drv(key))
    };

    let features_ngp = drive_opts
        .and_then(|b| b.field_f64("Features_NGP"))
        .map(saturating_u32_f64);
    let features_ngp_raw = features_ngp.unwrap_or(0);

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
            .and_then(finite_f32)
            .unwrap_or(default)
    };

    let parse_active_map =
        |prefix: &str, lock_min: f32, lock_max: f32, def_t0: f32, def_b0: f32| -> ActiveDiffMap {
            let mut m = ActiveDiffMap::default();
            for i in 0..11 {
                let t_def = if i == 0 && vcu_setup.is_none() { def_t0 } else { 0.0 };
                let b_def = if i == 0 && vcu_setup.is_none() { def_b0 } else { 0.0 };
                m.throttle_lock[i] = vcu_f(&format!("{prefix}DiffThrottle_{i:02}"), t_def).clamp(0.0, 1.0);
                m.brake_lock[i] = vcu_f(&format!("{prefix}DiffBrake_{i:02}"), b_def).clamp(0.0, 1.0);
                m.speed_knots_mps[i] =
                    vcu_f(&format!("{prefix}SpeedMapVelocity_{i:02}"), m.speed_knots_mps[i]).max(0.0);
                m.speed_lock[i] = vcu_f(&format!("{prefix}SpeedMapFactor_{i:02}"), 0.0).clamp(0.0, 1.0);
            }
            m.lock_min = lock_min.clamp(0.0, 1.0);
            m.lock_max = lock_max.clamp(m.lock_min, 1.0);
            m.sanitize_speed_knots();
            m
        };

    let center_active_map = parse_active_map(
        "Center",
        setup_ranges.center_diff_lock_min,
        setup_ranges.center_diff_lock_max,
        0.35,
        0.25,
    );
    let lf_center_map = parse_active_map(
        "LFCenter",
        setup_ranges.center_diff_lock_min,
        setup_ranges.center_diff_lock_max,
        0.0,
        0.0,
    );
    let front_active_map = parse_active_map(
        "Front",
        setup_ranges.front_diff_lock_min,
        setup_ranges.front_diff_lock_max,
        0.30,
        0.20,
    );
    let rear_active_map = parse_active_map(
        "Rear",
        setup_ranges.rear_diff_lock_min,
        setup_ranges.rear_diff_lock_max,
        0.45,
        0.30,
    );

    let mut center_diff = DiffConfig {
        kind: center_kind,
        preload_torque: setup_ranges.center_diff_torque.clamp_bounds(
            f64_drv("CenterDiffMaxTorque")
                .and_then(finite_f32)
                .unwrap_or(0.0)
                .clamp(0.0, 20_000.0),
        ),
        lock_accel: 0.0,
        lock_decel: 0.0,
        active_map: center_active_map,
        lf_active_map: Some(lf_center_map),
    };
    enforce_diff_map_topology(
        &mut center_diff,
        diff_topology_for(drivetrain, true, false, center_kind),
    );
    let mut front_diff = DiffConfig {
        kind: front_kind,
        preload_torque: setup_ranges.front_diff_torque.clamp_bounds(
            f64_drv("FrontDiffMaxTorque")
                .and_then(finite_f32)
                .unwrap_or(0.0)
                .clamp(0.0, 20_000.0),
        ),
        lock_accel: 0.0,
        lock_decel: 0.0,
        active_map: front_active_map,
        lf_active_map: None,
    };
    enforce_diff_map_topology(
        &mut front_diff,
        diff_topology_for(drivetrain, false, true, front_kind),
    );
    let mut rear_diff = DiffConfig {
        kind: rear_kind,
        preload_torque: setup_ranges.rear_diff_torque.clamp_bounds(
            f64_drv("RearDiffMaxTorque")
                .and_then(finite_f32)
                .unwrap_or(0.0)
                .clamp(0.0, 20_000.0),
        ),
        lock_accel: 0.0,
        lock_decel: 0.0,
        active_map: rear_active_map,
        lf_active_map: None,
    };
    enforce_diff_map_topology(
        &mut rear_diff,
        diff_topology_for(drivetrain, false, false, rear_kind),
    );

    // `TorqueSplit_NGP` applies when `Features_NGP & 0xF == 7` (AWD with torque split):
    // `NGP!0x100452e0` maps `< 0 -> 0.5`, `> 1 -> 1.0`, preserving `[0.0, 1.0]` exact;
    // `NGP!0x10045920` assigns `split` to rear wheels and `1 - split` to front wheels.
    let center_torque_split_rear = if features_ngp.is_some_and(|f| (f & 0xF) == 7) {
        drive_opts
            .and_then(|b| b.field_f64("TorqueSplit_NGP"))
            .and_then(finite_f32)
            .map_or(0.50, |v| {
                let s = v / 100.0;
                if s < 0.0 {
                    0.50
                } else {
                    s.min(1.0)
                }
            })
    } else {
        0.50
    };

    // Parse GearList00..31 (Pinion, Gear, TorqueMin, TorqueMax) from DriveOptions
    // (`RBR!0x00546f70`, `0x00508832`, `0x0050884d`; only populate `gear_table` when at least one
    // `GearList*` key is actually present in `DriveOptions`).
    let mut gear_table: Vec<(f32, f32)> = Vec::new();
    let mut gear_torque_limits: Vec<(f32, f32)> = vec![(-8_000.0, 10_000.0); 32];
    if let Some(opts) = drive_opts {
        let mut parsed = Vec::with_capacity(32);
        let mut has_any_gear_list = false;
        for (i, lim) in gear_torque_limits.iter_mut().enumerate() {
            let pk = format!("GearList{i:02}Pinion");
            let gk = format!("GearList{i:02}Gear");
            let tmin_k = format!("GearList{i:02}TorqueMin");
            let tmax_k = format!("GearList{i:02}TorqueMax");
            let p_raw = opts.field_f64(&pk);
            let g_raw = opts.field_f64(&gk);
            if p_raw.is_some() || g_raw.is_some() {
                has_any_gear_list = true;
            }
            if let (Some(p), Some(g)) = (p_raw.and_then(finite_f32), g_raw.and_then(finite_f32)) {
                parsed.push((p, g));
            } else {
                parsed.push((0.0, 0.0));
            }
            let t_min = opts
                .field_f64(&tmin_k)
                .and_then(finite_f32)
                .unwrap_or(-8_000.0);
            let t_max = opts
                .field_f64(&tmax_k)
                .and_then(finite_f32)
                .unwrap_or(10_000.0);
            *lim = (t_min, t_max);
        }
        if has_any_gear_list {
            gear_table = parsed;
        }
    }

    let f32_drv_layer = |key: &str| -> Option<f32> {
        drive_setup
            .and_then(|b| b.field_f64(key))
            .and_then(finite_f32)
            .or_else(|| drive_surf.and_then(|b| b.field_f64(key)).and_then(finite_f32))
            .or_else(|| drive_common.and_then(|b| b.field_f64(key)).and_then(finite_f32))
            .or_else(|| drive_opts.and_then(|b| b.field_f64(key)).and_then(finite_f32))
    };
    let num_gears = f32_drv_layer("NumberOfGears")
        .or_else(|| {
            drive_opts
                .and_then(|b| b.field_f64("Gears"))
                .and_then(finite_f32)
        })
        .unwrap_or(8.0)
        .round()
        .clamp(4.0, 8.0) as usize;

    let final_drive_id = f64_drv("FinalDriveId")
        .or_else(|| drive_opts.and_then(|b| b.field_f64("FinalDriveOptionsMin")))
        .map_or(9, saturating_u32_f64);
    let drop_gear_id = f64_drv("DropGearId")
        .or_else(|| drive_opts.and_then(|b| b.field_f64("DropGearOptionsMin")))
        .map_or(11, saturating_u32_f64);

    let mut gear_ids = [1u32, 2, 3, 4, 5, 6, 7, 8];
    for (g, slot_out) in gear_ids.iter_mut().enumerate() {
        if let Some(v) = f64_drv(&format!("GearId{g}")) {
            *slot_out = saturating_u32_f64(v);
        }
    }

    let max_brake_pressure_front = setup_ranges.front_brake_pressure.clamp_bounds(
        f64_drv("MaxBrakePressureFront")
            .and_then(finite_f32)
            .unwrap_or(4_500_000.0)
            .max(0.0),
    );
    let max_brake_pressure_rear = setup_ranges.rear_brake_pressure.clamp_bounds(
        f64_drv("MaxBrakePressureRear")
            .and_then(finite_f32)
            .unwrap_or(2_200_000.0)
            .max(0.0),
    );
    let max_handbrake_pressure = f64_drv("MaxHandbrakePressure")
        .and_then(finite_f32)
        .unwrap_or(8_000_000.0)
        .clamp(0.0, 25_000_000.0);
    let handbrake_percentage = normalize_handbrake_pct(
        f64_drv("HandbrakePercentage_NGP")
            .and_then(finite_f32)
            .unwrap_or(1.0),
    );
    let brake_pad_cof = f64_drv("MidBrakeTempCOF_NGP")
        .or_else(|| f64_drv("LowBrakeTempCOF_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.55)
        .clamp(0.25, 0.90);
    let front_brake_vel_slope = drive_opts
        .and_then(|b| b.field_f64("FrontBrakeVelSlope_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0027)
        .clamp(0.0, 0.1);
    let rear_brake_vel_slope = drive_opts
        .and_then(|b| b.field_f64("RearBrakeVelSlope_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0027)
        .clamp(0.0, 0.1);

    let hs_rebound_front = (
        f64_drv("HighSpeedBreakReboundFront_NGP").and_then(finite_f32),
        f64_drv("HighSpeedDampingReboundFront_NGP").and_then(finite_f32),
    );
    let hs_rebound_rear = (
        f64_drv("HighSpeedBreakReboundRear_NGP").and_then(finite_f32),
        f64_drv("HighSpeedDampingReboundRear_NGP").and_then(finite_f32),
    );

    // Parse NGP 7.5 brake temperature fade & wear curves (`RBR!0x00504060` + `0x00503f60`).
    let mut brake_fade = BrakeFadeConfig::default();
    let parse_micro_k = |key: &str, default_k: f32| -> f32 {
        f64_drv(key).and_then(finite_f32).map_or(default_k, |vf| {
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
        .and_then(finite_f32)
        .map_or(brake_fade.wear_factor, |v| v.clamp(0.0, 1.0e-6));
    brake_fade.force_wear_factor = f64_drv("BrakeForceWearFactor_NGP")
        .and_then(finite_f32)
        .map_or(brake_fade.force_wear_factor, |v| v.clamp(0.0, 10_000.0));
    brake_fade.cof_low = f64_drv("LowBrakeTempCOF_NGP")
        .and_then(finite_f32)
        .map_or(brake_fade.cof_low, |v| v.clamp(0.05, 0.95));
    brake_fade.cof_mid = f64_drv("MidBrakeTempCOF_NGP")
        .and_then(finite_f32)
        .map_or(brake_fade.cof_mid, |v| v.clamp(0.10, 0.95));
    brake_fade.cof_high = f64_drv("HighBrakeTempCOF_NGP")
        .and_then(finite_f32)
        .map_or(brake_fade.cof_high, |v| v.clamp(0.01, 0.85));
    brake_fade.cof_worn = f64_drv("WornBrakeCOF_NGP")
        .and_then(finite_f32)
        .map_or(brake_fade.cof_worn, |v| v.clamp(0.02, 0.60));
    if let Some(vals) = drive_surf
        .and_then(|b| b.field_values("BrakeWearLimit_NGP"))
        .or_else(|| drive_common.and_then(|b| b.field_values("BrakeWearLimit_NGP")))
    {
        if let Some(lim) = vals.first().and_then(|v| v.as_f64()).and_then(finite_f32)
            && lim > 1.0
        {
            brake_fade.wear_limit = lim;
        }
        // Three 10-knot unnamed curves immediately follow `BrakeWearLimit_NGP` in `common.lsp`:
        // `[1..11]` warm-up COF, `[11..21]` high-temp fade COF, `[21..31]` wear rate multiplier.
        if vals.len() >= 31 {
            for i in 0..10 {
                if let Some(v) = vals[1 + i].as_f64().and_then(finite_f32) {
                    brake_fade.warmup_curve[i] = v.clamp(0.0, 2.0);
                }
                if let Some(v) = vals[11 + i].as_f64().and_then(finite_f32) {
                    brake_fade.fade_curve[i] = v.clamp(0.0, 2.0);
                }
                if let Some(v) = vals[21 + i].as_f64().and_then(finite_f32) {
                    brake_fade.wear_curve[i] = v.clamp(0.0, 10_000.0);
                }
            }
        }
    }

    let gear_disengage_time_s = f64_drv("GearActuatorDisengageTime_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.025)
        .clamp(0.005, 0.15);
    let gear_engage_time_s = f64_drv("GearActuatorEngageTime_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.050)
        .clamp(0.010, 0.25);
    // Retail `CVehicleControlUnit::CDef::ctor` (`RBR!0x005379d5` `[0x72f674] = 0.7f`,
    // `RBR!0x005379e9` `[0x72f428] = 0.2f`).
    let upshift_delay_s = f64_ctrl("UpShiftDelay_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.7)
        .clamp(0.05, 1.5);
    let downshift_delay_s = f64_ctrl("DownShiftDelay_NGP")
        .and_then(finite_f32)
        .unwrap_or(0.2)
        .clamp(0.05, 1.5);
    let clutch_help_decrement = f64_ctrl("ClutchHelpDecrement_NGP")
        .and_then(finite_f32)
        .unwrap_or(4.0)
        .clamp(0.25, 25.0);

    // Per-axle NGP bumpstop setup overrides & range bounds (`NGP.dll!0x100599d0`).
    let bumpstop_stiffness_min = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessMin_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    let bumpstop_stiffness_max = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessMax_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    let bumpstop_stiffness_step = drive_opts
        .and_then(|b| b.field_f64("BumpStopStiffnessStep_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    let bumpstop_damping_min = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingMin_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    let bumpstop_damping_max = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingMax_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    let bumpstop_damping_step = drive_opts
        .and_then(|b| b.field_f64("BumpStopDampingStep_NGP"))
        .and_then(finite_f32)
        .unwrap_or(0.0)
        .max(0.0);
    // Resolve axle bumpstop overrides atomically per layer (`drive_setup -> drive_surf ->
    // drive_common -> drive_opts`) so an incomplete or non-positive triplet in a higher layer
    // neither mixes keys across layers nor masks a valid triplet in a lower layer, matching
    // `apply_setup` / `NGP.dll!0x100599d0`.
    let resolve_axle_bumpstop_layer = |blk: Option<LspBlock<'_>>,
                                       k_key: &str,
                                       cb_key: &str,
                                       cr_key: &str|
     -> Option<BumpstopAxleOverride> {
        let b = blk?;
        let k = b.field_f64(k_key).and_then(finite_f32)?;
        let cb = b.field_f64(cb_key).and_then(finite_f32)?;
        let cr = b.field_f64(cr_key).and_then(finite_f32)?;
        if k > 0.0 && cb > 0.0 && cr > 0.0 {
            Some(BumpstopAxleOverride {
                stiffness: Some(k),
                damping_bump: Some(cb),
                damping_rebound: Some(cr),
            })
        } else {
            None
        }
    };
    let resolve_axle_bumpstop = |k_key: &str, cb_key: &str, cr_key: &str| -> BumpstopAxleOverride {
        resolve_axle_bumpstop_layer(drive_setup, k_key, cb_key, cr_key)
            .or_else(|| resolve_axle_bumpstop_layer(drive_surf, k_key, cb_key, cr_key))
            .or_else(|| resolve_axle_bumpstop_layer(drive_common, k_key, cb_key, cr_key))
            .or_else(|| resolve_axle_bumpstop_layer(drive_opts, k_key, cb_key, cr_key))
            .unwrap_or_default()
    };
    let bumpstop_front = resolve_axle_bumpstop(
        "BumpStopStiffnessFront_NGP",
        "BumpStopDampingBumpFront_NGP",
        "BumpStopDampingReboundFront_NGP",
    );
    let bumpstop_rear = resolve_axle_bumpstop(
        "BumpStopStiffnessRear_NGP",
        "BumpStopDampingBumpRear_NGP",
        "BumpStopDampingReboundRear_NGP",
    );

    // `NGP.dll!0x1005b869–0x1005b938`: `TyrePerformancePct{T,G,S}_NGP` is `0` when omitted or
    // disabled (leaving stiffness unscaled) and positive (e.g. `90..115`) when active.
    let tyre_perf_pct_tarmac = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctT_NGP"))
        .and_then(finite_f32)
        .map_or(100.0, |v| v.clamp(0.0, 200.0));
    let tyre_perf_pct_gravel = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctG_NGP"))
        .and_then(finite_f32)
        .map_or(100.0, |v| v.clamp(0.0, 200.0));
    let tyre_perf_pct_snow = drive_opts
        .and_then(|b| b.field_f64("TyrePerformancePctS_NGP"))
        .and_then(finite_f32)
        .map_or(100.0, |v| v.clamp(0.0, 200.0));

    let mut cfg = DriveConfig {
        drivetrain,
        features_ngp: features_ngp_raw,
        center_diff,
        front_diff,
        rear_diff,
        center_torque_split_rear,
        center_diff_handbrake_release: f64_ctrl("CenterDiffHandbrakeRelease")
            .and_then(finite_f32)
            .unwrap_or(0.5)
            .clamp(0.0, 1.0),
        left_foot_brake_threshold: f64_ctrl("LeftFootBrakeThreshold")
            .and_then(finite_f32)
            .unwrap_or(0.2)
            .clamp(0.0, 1.0),
        gear_ratios: Vec::new(),
        gear_table,
        gear_torque_limits,
        gear_ids,
        final_drive_id,
        drop_gear_id,
        num_gears,
        final_drive_ratio: 3.9,
        drop_gear_ratio: 1.0,
        gearbox_inertia_in: f64_drv("GearBoxInertiaIn")
            .and_then(finite_f32)
            .unwrap_or(0.02)
            .clamp(0.002, 2.0),
        gearbox_inertia_out: f64_drv("GearBoxInertiaOut")
            .and_then(finite_f32)
            .unwrap_or(0.01)
            .clamp(0.002, 2.0),
        // Retail `NGP.dll!0x1005d12a..0x1005d149` (`A2-O3-6`, `A2-O4-1`): reads `ShiftLatency_NGP`
        // (`[+0xa64]`), preserving any finite value `> 0.0` unclamped and falling back to
        // `[0x1015aa30] = 0.05 s` whenever omitted or `<= 0.0`.
        shift_latency_s: f64_drv("ShiftLatency_NGP")
            .and_then(finite_f32)
            .filter(|&v| v > 0.0)
            .unwrap_or(0.05),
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
    let validated_gears = validate_and_rebuild_gear_config(
        &cfg.gear_table,
        setup_ranges,
        cfg.num_gears,
        cfg.gear_ids,
        cfg.final_drive_id,
        cfg.drop_gear_id,
        None,
        None,
        None,
    )
    .map_err(PhysicsError::InvalidData)?;
    cfg.gear_ids = validated_gears.gear_ids;
    cfg.final_drive_id = validated_gears.final_drive_id;
    cfg.drop_gear_id = validated_gears.drop_gear_id;
    cfg.final_drive_ratio = validated_gears.final_drive_ratio;
    cfg.drop_gear_ratio = validated_gears.drop_gear_ratio;
    cfg.gear_ratios = validated_gears.gear_ratios;

    Ok(ParsedDrive {
        drive: cfg,
        features_ngp: features_ngp_raw,
        progressive_bumpstops,
        hs_rebound_front,
        hs_rebound_rear,
        bumpstop_front,
        bumpstop_rear,
    })
}

/// Parses one wheel block using `NPhysics::CWheel::CDef` ctor stock defaults (`rbr_sse_non4gb:0x005387e0`).
///
/// Provenance: rbr_sse_non4gb:0x005387e0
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
    features_ngp: u32,
    progressive_bumpstop: bool,
    hs_rebound: (Option<f32>, Option<f32>),
    bs_override: BumpstopAxleOverride,
    bs_limits: (f32, f32, f32, f32, f32, f32),
    corner_ranges: &rbr_formats::setup::CornerRanges,
) -> WheelConfig {
    let sd_def = w_def.and_then(|b| b.sub_block("SpringDamper"));
    let tyre_def = w_def.and_then(|b| b.sub_block("Tyre"));

    let sign_x = if is_left { 1.0f32 } else { -1.0f32 };
    let default_y = if is_front { -2.45f32 } else { 0.0f32 };

    let fallback_top = w_def
        .and_then(|b| b.field_vec3("vecTopMount_VF"))
        .map_or(Vec3::new(sign_x * 0.55, default_y, 0.70), |v| {
            Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32)
        });
    let mut top_mount_slots = [fallback_top; 8];
    let mut top_mount_slot_count = 0usize;
    if let Some(opt) = w_opt {
        // In RBR `r_*.lsp` (`WheelOptions*`), `nTopMountPositions` is the maximum zero-based
        // slot index (e.g. `0` = 1 slot `vecTopMount00`, `6` = 7 slots `vecTopMount00..06`).
        let declared_count = opt
            .field_i64("nTopMountPositions")
            .map_or(8usize, |n| (n.clamp(0, 7) as usize) + 1);
        for s in 0..8 {
            if let Some(v) = opt.field_vec3(&format!("vecTopMount{s:02}")) {
                top_mount_slots[s] = Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
                top_mount_slot_count = top_mount_slot_count.max(s + 1);
            } else if s > 0 && top_mount_slot_count > 0 {
                top_mount_slots[s] = top_mount_slots[0];
            }
        }
        if top_mount_slot_count > 0 {
            top_mount_slot_count = top_mount_slot_count.max(declared_count).min(8);
        }
    }
    if top_mount_slot_count == 0 {
        top_mount_slot_count = 1;
    }
    let slot = w_setup
        .and_then(|b| b.field_f64("TopMountSlot"))
        .unwrap_or(0.0)
        .round()
        .clamp(0.0, (top_mount_slot_count - 1) as f64) as usize;
    let top_mount_vf = top_mount_slots[slot];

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
    let mut steer_rod_len = w_setup
        .and_then(|b| b.field_f64("SteeringRodLength"))
        .or_else(|| w_def.and_then(|b| b.field_f64("SteeringRodLength")))
        .or_else(|| {
            let lo = w_opt.and_then(|b| b.field_f64("SteeringRodMin"))?;
            let hi = w_opt.and_then(|b| b.field_f64("SteeringRodMax"))?;
            Some(0.5 * (lo + hi))
        })
        .unwrap_or(0.0) as f32;
    if w_opt.is_some() {
        let _ = rbr_formats::setup::clamp_ngp_setup_param(
            &mut steer_rod_len,
            corner_ranges.steering_rod_length.min,
            corner_ranges.steering_rod_length.max,
        );
    }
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
    let mut platform_height = w_setup
        .and_then(|b| b.field_f64("StrutPlatformHeight"))
        .unwrap_or(0.0)
        .clamp(-0.10, 0.20) as f32;
    let mut wheel_axis_inclination = w_setup
        .and_then(|b| b.field_f64("WheelAxisInclination"))
        .or_else(|| {
            let lo = w_opt.and_then(|b| b.field_f64("WheelAxisInclMin"))?;
            let hi = w_opt.and_then(|b| b.field_f64("WheelAxisInclMax"))?;
            Some(0.5 * (lo + hi))
        })
        .unwrap_or(-0.15) as f32;
    if w_opt.is_some() {
        let _ = rbr_formats::setup::clamp_ngp_setup_param(
            &mut platform_height,
            corner_ranges.strut_platform_height.min,
            corner_ranges.strut_platform_height.max,
        );
        let _ = rbr_formats::setup::clamp_ngp_setup_param(
            &mut wheel_axis_inclination,
            corner_ranges.wheel_axis_inclination.min,
            corner_ranges.wheel_axis_inclination.max,
        );
    }
    // Exact `ngp_dll:0x1005fd30` + `0x1005f770` + `0x10041fe0`: `vecPosOffset_NGP` is VISUAL-ONLY
    // with `.z` explicitly zeroed (`0x1002e8d0(0.0f)`); NEVER add it to physics `hub_xy_vf`!
    let visual_pos_offset_ngp_vf = w_def
        .and_then(|b| b.field_vec3("vecPosOffset_NGP"))
        .map(|v| Vec3::new(v[0] as f32, v[1] as f32, 0.0))
        .filter(|v| v.is_finite())
        .unwrap_or(Vec3::ZERO);

    let (hub_x, hub_y) = if let Some(jm) = joint_mount {
        let outer_x = jm.x - wishbone_sign * wishbone_len;
        let x = outer_x + sign_x * hub_sf.x.abs();
        let y = jm.y;
        (x, y)
    } else {
        (top_mount_vf.x + sign_x * 0.22, top_mount_vf.y)
    };

    let steer_arm = rod_mount_sf.map_or(0.115f32, |v| v.y.abs());

    let finite_f32_opt = |v: Option<f64>| -> Option<f32> {
        v.map(|x| x as f32).filter(|x| x.is_finite())
    };
    let hub_offset = finite_f32_opt(
        tyre_def
            .and_then(|b| b.field_f64("HubOffset_NGP"))
            .or_else(|| tyre_def.and_then(|b| b.field_f64("HubOffset"))),
    )
    .unwrap_or(0.0);

    let tyre_override = WheelTyreOverride {
        performance: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("Performance_NGP"))),
        pressure_func_ftr: finite_f32_opt(
            tyre_def.and_then(|b| b.field_f64("PressureFuncFtr_NGP")),
        ),
        carcass_radius: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("CarcassRadius_NGP"))),
        tread_depth: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("TreadDepth_NGP"))),
        carcass_thickness: finite_f32_opt(
            tyre_def.and_then(|b| b.field_f64("CarcassThickness_NGP")),
        ),
        carcass_width: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("CarcassWidth_NGP"))),
        tread_width: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("TreadWidth_NGP"))),
        sidewall_height: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("SideWallHeight_NGP"))),
        tread_coverage: finite_f32_opt(tyre_def.and_then(|b| b.field_f64("TreadCoverage_NGP"))),
        carcass_stiffness_lateral: finite_f32_opt(
            tyre_def.and_then(|b| b.field_f64("CarcassStiffnessLateral_NGP")),
        ),
        carcass_stiffness_torsional: finite_f32_opt(
            tyre_def.and_then(|b| b.field_f64("CarcassStiffnessTorsional_NGP")),
        ),
        carcass_stiffness_vertical: finite_f32_opt(
            tyre_def.and_then(|b| b.field_f64("CarcassStiffnessVertical_NGP")),
        ),
        hub_offset: Some(hub_offset),
        // Exact `NGP.dll!0x100498d8..0x10049906` & `0x100455ca..0x10045648` (`REG-A2-1`):
        // `FrontTyreCoolingFtr_NGP`, `RearTyreCoolingFtr_NGP`, and `TyreHeatFlowFtr_NGP` live in
        // `DriveOptions` as non-zero unsigned integer overrides (`cvtdq2pd` -> `f32`).
        heat_flow_ftr: drive_opts
            .and_then(|b| b.field_f64("TyreHeatFlowFtr_NGP"))
            .filter(|v| v.is_finite() && *v >= 1.0 && *v <= f64::from(u32::MAX))
            .map(|v| (v.trunc() as u32) as f32)
            .or_else(|| {
                finite_f32_opt(
                    tyre_def
                        .and_then(|b| b.field_f64("TyreHeatFlowFtr_NGP"))
                        .or_else(|| drive_surf.and_then(|b| b.field_f64("TyreHeatFlowFtr_NGP")))
                        .or_else(|| drive_common.and_then(|b| b.field_f64("TyreHeatFlowFtr_NGP"))),
                )
            }),
        flex_heat_ftr: finite_f32_opt(
            tyre_def
                .and_then(|b| b.field_f64("FlexHeatFtr_NGP"))
                .or_else(|| drive_surf.and_then(|b| b.field_f64("FlexHeatFtr_NGP")))
                .or_else(|| drive_common.and_then(|b| b.field_f64("FlexHeatFtr_NGP"))),
        ),
        sidewall_cooling_ftr: {
            let key = if is_front {
                "FrontTyreCoolingFtr_NGP"
            } else {
                "RearTyreCoolingFtr_NGP"
            };
            drive_opts
                .and_then(|b| b.field_f64(key))
                .filter(|v| v.is_finite() && *v >= 1.0 && *v <= f64::from(u32::MAX))
                .map(|v| (v.trunc() as u32) as f32)
                .or_else(|| {
                    finite_f32_opt(
                        tyre_def
                            .and_then(|b| b.field_f64(key))
                            .or_else(|| drive_surf.and_then(|b| b.field_f64(key)))
                            .or_else(|| drive_common.and_then(|b| b.field_f64(key))),
                    )
                    .filter(|&v| v > 0.0)
                })
        },
    };
    let raw_pressure = finite_f32_opt(tyre_setup.and_then(|b| b.field_f64("Pressure")))
        .unwrap_or(200_000.0);
    let p_lo = corner_ranges.tyre_pressure.min.min(corner_ranges.tyre_pressure.max);
    let p_hi = corner_ranges.tyre_pressure.min.max(corner_ranges.tyre_pressure.max);
    let tyre_pressure_pa = if p_hi > 0.0 {
        raw_pressure.clamp(p_lo, p_hi)
    } else {
        raw_pressure.clamp(120_000.0, 380_000.0)
    };

    let eff_r = if eff_wheel_radius.is_finite() {
        eff_wheel_radius.clamp(0.22, 0.44)
    } else {
        0.315
    };
    let carcass_r = tyre_override
        .carcass_radius
        .filter(|&v| v.is_finite() && v > 0.1)
        .map(|v| v.min(2.0));
    let tread_d = tyre_override
        .tread_depth
        .filter(|&v| v.is_finite() && v > 0.0)
        .map_or(0.01, |v| v.clamp(0.001, 0.25));
    let radius = carcass_r
        .map_or(eff_r, |cr| cr + tread_d)
        .clamp(0.22, 0.44);

    let inv_w_mass = finite_f32_opt(w_def.and_then(|b| b.field_f64("InverseMass")))
        .filter(|&v| v > 1e-4)
        .unwrap_or(1.0 / 32.0);
    let unsprung_mass = (1.0 / inv_w_mass).clamp(12.0, 70.0);
    // Exact `RBR!0x0050562f..0x00505674` & `NGP!0x10046f2b`, `0x100497c5` (`A2-O3-5`):
    // retail writes `1.0f` (`[0x795e14]`) into `[wheel+0x3c]` and `[wheel+0x6c]` (`[ebx+edi+0xb4]`)
    // for all 4 wheels, and NGP repurposes the unused `"WheelInertia"` LSP key to `"ShiftLatency_NGP"`.
    let spin_inertia = 1.0f32;

    // Exact `NGP.dll!0x100599d0–0x10059bc0` corner SpringDamper bounds enforcement via `0x10006610`.
    let clamp_sd_range = |mut v: f32, spec: rbr_formats::setup::RangeSpec, lo: f32, hi: f32| -> f32 {
        let _ = rbr_formats::setup::clamp_ngp_setup_param(&mut v, spec.min, spec.max);
        v.clamp(lo, hi)
    };
    let spring_length = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("SpringLength"))).unwrap_or(0.260),
        corner_ranges.spring_length,
        0.0,
        2.0,
    );
    let spring_stiffness = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("SpringStiffness"))).unwrap_or(36_000.0),
        corner_ranges.spring_stiffness,
        0.0,
        1_000_000.0,
    );
    let helper_stiffness = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("HelperSpringStiffness"))).unwrap_or(0.0),
        corner_ranges.helper_spring_stiffness,
        0.0,
        1_000_000.0,
    );
    let helper_length = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("HelperSpringLength"))).unwrap_or(0.06),
        corner_ranges.helper_spring_length,
        0.0,
        2.0,
    );
    let helper_min_length = finite_f32_opt(sd_setup.and_then(|b| b.field_f64("HelperSpringMinLength")))
        .unwrap_or(helper_length * 0.4)
        .clamp(0.0, helper_length);

    let inner_bump = finite_f32_opt(
        sd_def
            .and_then(|b| b.field_f64("InnerBumpRubberPos"))
            .or_else(|| w_opt.and_then(|b| b.field_f64("InnerBumpRubberPos"))),
    )
    .unwrap_or(0.15)
    .clamp(0.01, 0.80);
    let outer_droop = finite_f32_opt(
        sd_def
            .and_then(|b| b.field_f64("OuterBumpRubberPos"))
            .or_else(|| w_opt.and_then(|b| b.field_f64("OuterBumpRubberPos"))),
    )
    .unwrap_or(0.34)
    .clamp(inner_bump + 0.05, 1.20);
    let droop_stiffness = finite_f32_opt(sd_def.and_then(|b| b.field_f64("DroopStiffness")))
        .unwrap_or(600_000.0)
        .clamp(50_000.0, 1_200_000.0);
    let max_travel = (outer_droop - inner_bump).clamp(0.12, 0.34);
    let static_hub_z_vf = radius;

    let damp_bump_ls = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("DampingBump"))).unwrap_or(3800.0),
        corner_ranges.damping_bump,
        0.0,
        1_000_000.0,
    );
    let bump_hs_break = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("BumpHighSpeedBreak"))).unwrap_or(0.30),
        corner_ranges.bump_high_speed_break,
        0.0,
        100.0,
    );
    let damp_bump_hs = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("DampingBumpHighSpeed"))).unwrap_or(
            if bump_hs_break <= 0.0 {
                0.0
            } else {
                damp_bump_ls * 0.72
            },
        ),
        corner_ranges.damping_bump_high_speed,
        0.0,
        1_000_000.0,
    );
    let damp_rebound_ls = clamp_sd_range(
        finite_f32_opt(sd_setup.and_then(|b| b.field_f64("DampingRebound"))).unwrap_or(4200.0),
        corner_ranges.damping_rebound,
        0.0,
        1_000_000.0,
    );

    // Exact `NGP.dll!0x10059ce6–0x10059d56`: high-speed rebound is enabled ONLY when
    // `(Features_NGP & 0x10000) != 0` and both raw axle keys are positive; then each corner
    // clamps break & damping via `0x10006610`.
    let (rebound_hs_break_opt, damp_rebound_hs_opt) = hs_rebound;
    let hs_rebound_enabled = (features_ngp & 0x10000) != 0
        && rebound_hs_break_opt.is_some_and(|v| v.is_finite() && v > 0.0)
        && damp_rebound_hs_opt.is_some_and(|v| v.is_finite() && v > 0.0);
    let (rebound_hs_break, damp_rebound_hs) = if hs_rebound_enabled {
        let mut brk = rebound_hs_break_opt.unwrap_or(0.0);
        let mut damp = damp_rebound_hs_opt.unwrap_or(0.0);
        let _ = rbr_formats::setup::clamp_ngp_setup_param(
            &mut brk,
            corner_ranges.bump_high_speed_break.min,
            corner_ranges.bump_high_speed_break.max,
        );
        let _ = rbr_formats::setup::clamp_ngp_setup_param(
            &mut damp,
            corner_ranges.damping_bump_high_speed.min,
            corner_ranges.damping_bump_high_speed.max,
        );
        (brk.clamp(0.0, 100.0), damp.clamp(0.0, 1_000_000.0))
    } else {
        (0.0, 0.0)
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

    // Exact NGP 7.5 per-axle bumpstop setup override (`NGP.dll!0x10059d61–0x10059ea5`):
    // Requires ALL 6 range bounds (`BumpStopStiffness{Min,Max,Step}_NGP`,
    // `BumpStopDamping{Min,Max,Step}_NGP`) and ALL 3 axle setup keys strictly `> 0.0`.
    // Clamps each to its range and preserves the full `damp_rebound / damp_bump` ratio.
    let (bs_k_min, bs_k_max, bs_k_step, bs_c_min, bs_c_max, bs_c_step) = bs_limits;
    let has_bs_ranges = bs_k_min > 0.0
        && bs_k_max >= bs_k_min
        && bs_k_step > 0.0
        && bs_c_min > 0.0
        && bs_c_max >= bs_c_min
        && bs_c_step > 0.0;
    if has_bs_ranges
        && let (Some(k_ov), Some(cb_ov), Some(cr_ov)) = (
            bs_override.stiffness,
            bs_override.damping_bump,
            bs_override.damping_rebound,
        )
        && k_ov.is_finite()
        && cb_ov.is_finite()
        && cr_ov.is_finite()
        && k_ov > 0.0
        && cb_ov > 0.0
        && cr_ov > 0.0
    {
        let k_clamped = k_ov.clamp(bs_k_min, bs_k_max);
        let cb_clamped = cb_ov.clamp(bs_c_min, bs_c_max);
        let cr_clamped = cr_ov.clamp(bs_c_min, bs_c_max);
        bumpstop_stiffness = k_clamped;
        bumpstop_damping = cb_clamped;
        bumpstop_rebound_scale = (cr_clamped / cb_clamped).max(1e-4);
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
    // Exact `RBR!0x005387e0` (`CWheelDef::CWheelDef`) stock defaults:
    // +0x930 = 32_000.0 (0x46fa0000), +0x940 = 70_000.0 (0x4788b800),
    // +0x950 = 0.349 rad (0x3eb2b021), +0x960 = 8_000.0 (0x45fa0000), +0x970 = 60_000.0 (0x476a6000).
    let top_mount_dmg_force_thresh_n = w_def
        .and_then(|b| b.field_f64("TopMountDamageForceThreshold_NGP"))
        .unwrap_or(32_000.0)
        .clamp(5_000.0, 200_000.0) as f32;
    let top_mount_dmg_force_max_n = w_def
        .and_then(|b| b.field_f64("TopMountDamageMaxForce_NGP"))
        .unwrap_or(70_000.0)
        .max(f64::from(top_mount_dmg_force_thresh_n + 5_000.0)) as f32;
    let axis_inclination_dmg_angle_rad = w_def
        .and_then(|b| b.field_f64("AxisInclinationDamageAngle_NGP"))
        .unwrap_or(0.349)
        .clamp(0.02, 0.60) as f32;
    let hub_dmg_torque_thresh_nm = w_def
        .and_then(|b| b.field_f64("HubDamageTorqueThreshold_NGP"))
        .unwrap_or(8_000.0)
        .clamp(1_000.0, 100_000.0) as f32;
    let hub_dmg_torque_max_nm = w_def
        .and_then(|b| b.field_f64("HubDamageMaxTorque_NGP"))
        .unwrap_or(60_000.0)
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
            .and_then(finite_f32)
            .unwrap_or(default)
    };
    let bt_def = BrakeThermalWheelConfig::default();
    let brake_thermal = BrakeThermalWheelConfig {
        mass_kg: brake_f("BrakeMass", bt_def.mass_kg).clamp(0.5, 30.0),
        conv_factor: brake_f("BrakeConvFtr", if is_front { 30.0 } else { 18.0 }).clamp(3.0, 120.0),
        layer_mass_pct: brake_f("BrakeLayerMassPct", bt_def.layer_mass_pct).clamp(0.03, 0.40),
        spec_heat: brake_f("BrakeSpecHeat", bt_def.spec_heat).clamp(250.0, 900.0),
        heat_abs_ratio: brake_f("BrakeHeatAbsRatio", bt_def.heat_abs_ratio).clamp(0.25, 0.98),
        plate_area: brake_f("BrakePlateArea", bt_def.plate_area).clamp(0.01, 0.30),
        vent_area: brake_f("BrakeVentArea", bt_def.vent_area).clamp(0.0, 0.35),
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

    let mut wheel = WheelConfig {
        top_mount_vf,
        top_mount_slots,
        top_mount_slot_count: top_mount_slot_count as u8,
        top_mount_slot: slot as u32,
        strut_dim_z,
        strut_platform_height: platform_height,
        hub_xy_vf: [hub_x, hub_y],
        visual_pos_offset_ngp_vf,
        static_hub_z_vf,
        droop_strut_len: 0.45,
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
        spring_length,
        helper_spring_min_length: helper_min_length,
        helper_spring_length: helper_length,
        spring_stiffness,
        helper_stiffness,
        helper_stroke: 0.0,
        helper_travel: 0.0,
        bumpstop_range: 0.05,
        bumpstop_stiffness,
        bumpstop_damping,
        bumpstop_rebound_scale,
        progressive_bumpstop,
        damp_bump_ls,
        damp_bump_hs,
        bump_hs_break,
        damp_rebound_ls,
        damp_rebound_hs,
        rebound_hs_break,
        hs_rebound_enabled,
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
    };
    recompute_wheel_derived(&mut wheel, corner_weight_n);
    wheel
}

fn read_pack_model_hint(dir: &Path) -> Option<String> {
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_file() && p.extension().is_none() {
            let text = fs::read_to_string(&p).ok()?;
            for line in text.lines() {
                let trimmed = line.trim();
                let lower = trimmed.to_ascii_lowercase();
                if lower.contains("3d model")
                    || lower.starts_with("model ")
                    || lower.starts_with("model\t")
                    || lower.starts_with("model:")
                {
                    let rest = if let Some(idx) = lower.find("model") {
                        trimmed[idx + 5..].trim_start_matches([':', ' ', '\t']).trim()
                    } else {
                        trimmed
                    };
                    if !rest.is_empty() {
                        return Some(rest.to_string());
                    }
                }
            }
        }
    }
    None
}
