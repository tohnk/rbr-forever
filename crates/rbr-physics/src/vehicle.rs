//! Fixed-timestep 6-DOF vehicle dynamics simulator in RBR Physics RH Z-up world space.
//!
//! Sub-steps at 300 Hz (`FIXED_DT = 1/300 s`) for stiff rally suspension + bumpstop stability,
//! casting 4 wheel rays against [`StageCollision`] (`.col` BVH + `.mat`), solving 4-way
//! low/high-speed bump & rebound dampers (`NGP.dll!0x10059fe0`), anti-roll bars, NGP drivetrain
//! (`NGP.dll!0x1004b9d0` / `0x10048e00` / `0x10046930`), combined-slip tyres, aero drag, and
//! chassis ground/wall contact constraints.

use std::collections::BTreeSet;

use glam::{Mat3, Mat4, Quat, Vec3};

use crate::body_collision::{
    DynamicPropBody, collide_dynamic_props_with_chassis, step_chassis_collision_with_toi,
    step_dynamic_props,
};
use crate::car_config::{CarPhysicsConfig, HingedBodyConfig, HingedStopSpringConfig};
use crate::collision::StageCollision;
use crate::drivetrain::{
    ClutchBiteMode, NGP_REF_AIR_DENSITY, PowertrainState, PowertrainStepInput, VehicleDamageState,
    isa_atmosphere, step_powertrain,
};
use crate::surface::{SurfaceDatabase, SurfaceType, TyreCompound};
use crate::tyre::{
    TyreDynamicState, TyrePunctureState, TyreStepInput,
    step_static_scrub_aligning_torque, step_tyre_forces, step_tyre_thermal,
};
use crate::{body_to_render_mat4, orientation_from_forward_phys, phys_to_render};

/// Internal physics integration timestep (300 Hz).
pub const FIXED_DT: f32 = 1.0 / 300.0;

/// Wheel slot index matching RBR's `[LF, RF, LB, RB]` ordering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum WheelId {
    FrontLeft = 0,
    FrontRight = 1,
    RearLeft = 2,
    RearRight = 3,
}

impl WheelId {
    pub const ALL: [Self; 4] = [
        Self::FrontLeft,
        Self::FrontRight,
        Self::RearLeft,
        Self::RearRight,
    ];
}

/// User & NGP 7.5 force-feedback shaping configuration (`NGP.dll!0x1003f640`, `0x100646b0`,
/// `RBR!0x004e76c0`, `0x004c5f90`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FfbSettings {
    /// Per-surface sensitivity percentage (`ForceFeedbackSensitivityTarmac`, default `100.0`).
    /// Scales `ForceFeedbackSensitivity_NGP` denominator: higher value = lighter / higher headroom.
    pub sensitivity_tarmac_pct: f32,
    /// Per-surface sensitivity percentage (`ForceFeedbackSensitivityGravel`, default `100.0`).
    pub sensitivity_gravel_pct: f32,
    /// Per-surface sensitivity percentage (`ForceFeedbackSensitivitySnow`, default `100.0`).
    pub sensitivity_snow_pct: f32,
    /// Master user FFB strength gain (`0.0..=1.5`, default `1.0`; matches `RBR!0x004c5f90`).
    pub gain: f32,
    /// NGP center steering-angle deadzone fraction (`ffbDeadZone`, `0.0..=0.5`, default `0.0`).
    pub deadzone: f32,
    /// NGP center FFB magnitude suppression threshold (`ffbDeadZoneThreshold`, `0.0..=0.5`, default `0.0`).
    pub deadzone_threshold: f32,
    /// Master FFB enable (`RBR!0x01660ed4` `FRCFEEDBK`, default `true`).
    pub enabled: bool,
    /// DirectInput `DIPROP_AUTOCENTER` enable (`RBR!0x01660ee0` `FF_AUTOCENTER`, default `true`).
    pub autocenter: bool,
    /// Invert FFB force direction (`RBR!0x004c5f90` `DAT_01660edc == 0`).
    pub invert: bool,
}

impl Default for FfbSettings {
    fn default() -> Self {
        Self {
            sensitivity_tarmac_pct: 100.0,
            sensitivity_gravel_pct: 100.0,
            sensitivity_snow_pct: 100.0,
            gain: 1.0,
            deadzone: 0.0,
            deadzone_threshold: 0.0,
            enabled: true,
            autocenter: true,
            invert: false,
        }
    }
}

impl FfbSettings {
    /// Applies RBR's normalization (`RBR!0x004e76c0`), NGP per-surface sensitivity scaling
    /// (`NGP.dll!0x1003f640`), user gain/polarity (`RBR!0x004c5f90`), and NGP center deadzone
    /// suppression (`NGP.dll!0x100646b0`).
    ///
    /// Returns `(normalized_output, di_constant_force_magnitude)` where `di_constant_force_magnitude`
    /// is in `-10000..=10000` (DirectInput `DICONSTANTFORCE::lMagnitude`).
    ///
    /// Provenance: ngp_dll:0x1003f640, ngp_dll:0x100646b0, rbr_sse_non4gb:0x004e76c0, rbr_sse_non4gb:0x004c5f90
    #[must_use]
    pub fn shape_output(
        &self,
        filtered_torque: f32,
        car_ffb_sensitivity_ngp: f32,
        surface: SurfaceType,
        steer_input: f32,
    ) -> (f32, i32) {
        if !self.enabled {
            return (0.0, 0);
        }
        let surf_pct = match surface {
            SurfaceType::Tarmac => self.sensitivity_tarmac_pct,
            SurfaceType::Snow => self.sensitivity_snow_pct,
            _ => self.sensitivity_gravel_pct,
        };
        let scaled_sens = if surf_pct > 0.0 && (surf_pct - 100.0).abs() > 1e-4 {
            car_ffb_sensitivity_ngp * (surf_pct / 100.0)
        } else {
            car_ffb_sensitivity_ngp
        }
        .max(1.0);

        // Exact `NGP.dll!0x100421d0..0x1004227d` (rev 779): exponential saturation curve
        // `sign(T) * (1.0 - pow(0.975_f32 as f64, |T| * (100.0 / S)) as f32)`.
        let mut norm = if !filtered_torque.is_finite() || filtered_torque == 0.0 {
            0.0
        } else {
            let exp = f64::from(filtered_torque.abs() * (100.0 / scaled_sens));
            let mag = (1.0 - f64::from(0.975_f32).powf(exp)) as f32;
            (filtered_torque.signum() * mag).clamp(-1.0, 1.0)
        };
        norm *= self.gain.clamp(0.0, 2.0);
        if self.invert {
            norm = -norm;
        }
        let mut di_mag = (norm * 10_000.0).round().clamp(-10_000.0, 10_000.0) as i32;

        // Exact NGP 7.5 `0x100646b0` center-oscillation suppression:
        // zeroes tiny torque ripples when steering wheel is within `ffbDeadZone` of center.
        let threshold_di = if self.deadzone_threshold <= 0.0 {
            0
        } else {
            (self.deadzone_threshold * 10_000.0) as i32
        };
        if steer_input.abs() < self.deadzone && di_mag.abs() < threshold_di {
            di_mag = 0;
        }

        (di_mag as f32 / 10_000.0, di_mag)
    }
}

/// Real-time driver control inputs.
#[derive(Debug, Clone, Copy, Default)]
pub struct CarInputs {
    /// Throttle pedal `0.0..=1.0`.
    pub throttle: f32,
    /// Foot brake pedal `0.0..=1.0`.
    pub brake: f32,
    /// Steering input `-1.0` (full right) .. `+1.0` (full left).
    pub steer: f32,
    /// Handbrake `0.0..=1.0`.
    pub handbrake: f32,
    /// Clutch pedal `0.0..=1.0` (`0.0` = engaged).
    pub clutch: f32,
    /// Automatic sequential shifting when `true`.
    pub auto_shift: bool,
    /// When `true`, disables automatic clutch assist so dropping the clutch at low speed stalls
    /// the engine and requires holding [`Self::ignition_starter`] to crank (`NGP.dll!0x10045770`).
    pub manual_clutch: bool,
    /// Direct hardware H-shifter gate (`Some(0)` Reverse, `Some(1)` Neutral, `Some(2..=7)` Gears
    /// 1..6; `None` for sequential/auto mode — `RBR!0x00537a80` `RPL_FLAG_DIRECT_GEAR`).
    pub direct_gear: Option<usize>,
    /// Ignition starter button held (`X` key; cranks 80 N·m starter motor `NGP.dll!0x10045770`).
    pub ignition_starter: bool,
}

/// Per-wheel telemetry and visual animation state.
#[derive(Debug, Clone)]
pub struct WheelState {
    pub grounded: bool,
    /// Strut compression from full droop (m, `0.0..=max_travel`).
    pub compression: f32,
    /// Normalized strut travel compression ratio `compression / max_travel` (`0.0..=1.5`,
    /// triggers `[CAR::SUSPENSION]` bump-stop thump when `> 0.80` per `RBR!0x004ae2fe`).
    pub compression_ratio: f32,
    /// Compression velocity (m/s; positive = compressing/bump, negative = extending/rebound).
    pub compression_vel: f32,
    /// Hub vertical displacement relative to static 1G ride height (m; positive = wheel moves up into arch).
    pub visual_jounce_z: f32,
    /// Solved 3D wheel hub position in vehicle frame `_VF` (`+X` left, `-Y` forward, `+Z` up, m).
    /// Wheel hub position in car `_VF` space (pure physics suspension geometry; `RBR!0x0053b900`).
    pub hub_local_phys: Vec3,
    /// Visual wheel hub position in car `_VF` space with `vecPosOffset_NGP` applied (`.z = 0.0`;
    /// `ngp_dll:0x1005f770`, `0x10041fe0`). Never feeds back into physics forces or raycasts.
    pub visual_hub_pos_vf: Vec3,
    /// Road-wheel steering angle around car `+Z` (radians; positive turns left).
    pub steer_angle: f32,
    /// Dynamic wheel camber angle relative to chassis (radians; negative = top tilted inward).
    pub camber_angle: f32,
    /// Accumulated wheel spin angle wrapped modulo `TAU` (radians; positive = rolling forward).
    pub spin_angle: f32,
    /// Exact cumulative unwrapped wheel rotation integrated at physics substep rate (radians).
    pub unwrapped_spin_angle: f32,
    /// Wheel spin angular velocity (rad/s; positive = rolling forward).
    pub angular_velocity: f32,
    /// Vertical normal load on contact patch (N).
    pub normal_load: f32,
    /// Longitudinal tyre contact reaction torque magnitude (`|F_long * R|`, N·m; `0.0` airborne),
    /// feeding NGP mechanical LSD wheel reaction torques (`NGP.dll!0x10048e00`).
    pub long_reaction_torque_nm: f32,
    /// Individual strut force components along strut axis (N).
    pub spring_force_n: f32,
    pub damper_force_n: f32,
    pub rollbar_force_n: f32,
    /// Raw retail-signed suspension telemetry (`NGP.dll!0x100cd2b7..0x100cd2da`, `RBR!0x0053e618..0x0053e6df`):
    /// `strut_travel_raw_m` (`wheel+0x5bc`, decreasing on bump), `spring_bump_force_n`
    /// (`wheel+0xe74 = f_spring + f_bumpstop_spring`), `damper_total_force_n`
    /// (`wheel+0xe78 = damper_offset + c_damp_total * v_next`, negative on bump / positive on rebound),
    /// and `strut_force_n` (`wheel+0xe7c = f_tyre_axial - m_wheel * dv/dt = -f_chassis_axial`).
    pub strut_travel_raw_m: f32,
    pub spring_bump_force_n: f32,
    pub damper_total_force_n: f32,
    pub strut_force_n: f32,
    /// True while main + helper springs are compressing in series (below `helper_travel`).
    pub helper_spring_active: bool,
    /// Damper mechanical/thermal fade fraction in `[0.0, 1.0]` (`RBR!0x0052dbd0`).
    pub damper_fade: f32,
    /// Live two-layer brake temperatures (K), cumulative wear, and live pad COF.
    pub brake_surf_temp_k: f32,
    pub brake_core_temp_k: f32,
    pub brake_wear: f32,
    pub brake_cof_live: f32,
    /// Live tyre inflation pressure (Pa), 8-sector temperatures/wear (K, 0..1), bulk tread & carcass temps (K).
    pub tyre_pressure_pa: f32,
    /// Active puncture state (`Intact`, `SlowPuncture`, or `Flat` running on the rim).
    pub puncture_state: TyrePunctureState,
    /// Normalized gauge inflation ratio (`1.0` nominal .. `0.0` flat on the rim).
    pub inflation_ratio: f32,
    /// Live effective rolling radius (m; drops toward `RimRadius` when punctured/flat).
    pub effective_radius_m: f32,
    pub tyre_surface_temp_k: f32,
    pub tyre_tread_temp_k: f32,
    pub tyre_carcass_temp_k: f32,
    pub tyre_current_sector: u32,
    pub tyre_sector_temps_k: [f32; 8],
    pub tyre_sector_wear: [f32; 8],
    /// Self-aligning torque $M_z$ about contact normal (N·m; resists steering turn-in).
    pub aligning_torque_mz: f32,
    /// Loose-soil sinkage depth under this tyre (m; `0.0` on solid tarmac).
    pub sink_depth_m: f32,
    /// Contact point in physics RH Z-up world space (pure suspension contact; never shifted).
    pub contact_point_phys: Vec3,
    /// Visual contact point in physics RH Z-up world space for skidmarks and tyre spray, offset by
    /// `rot * (vecPosOffset_NGP.x - HubOffset * WishboneSign, vecPosOffset_NGP.y, 0.0)`
    /// (`ngp_dll:0x1005f920`).
    pub visual_contact_point_phys: Vec3,
    /// Contact surface normal in physics RH Z-up world space.
    pub contact_normal_phys: Vec3,
    pub slip_ratio: f32,
    pub slip_angle: f32,
    /// Ground hub speed magnitude `|v_hub|` (m/s, `[wheel+0x444]` at `RBR!0x00532f35..0x00532f6c`, `A3a-O5-4`).
    pub hub_speed_mps: f32,
    /// Longitudinal wheel slip angular velocity `|(v_hub_x / R) - omega|` (rad/s, `[wheel+0x440]`
    /// at `RBR!0x00532ae1..0x00532f6c`, `A3a-O5-4`).
    pub audio_slip_vel_rads: f32,
    pub surface_id: u8,
    pub surface_type: SurfaceType,
    pub surface_name: String,
}

impl Default for WheelState {
    fn default() -> Self {
        Self {
            grounded: false,
            compression: 0.0,
            compression_ratio: 0.0,
            compression_vel: 0.0,
            visual_jounce_z: 0.0,
            hub_local_phys: Vec3::ZERO,
            visual_hub_pos_vf: Vec3::ZERO,
            steer_angle: 0.0,
            camber_angle: 0.0,
            spin_angle: 0.0,
            unwrapped_spin_angle: 0.0,
            angular_velocity: 0.0,
            normal_load: 0.0,
            long_reaction_torque_nm: 0.0,
            spring_force_n: 0.0,
            damper_force_n: 0.0,
            rollbar_force_n: 0.0,
            strut_travel_raw_m: 0.0,
            spring_bump_force_n: 0.0,
            damper_total_force_n: 0.0,
            strut_force_n: 0.0,
            helper_spring_active: false,
            damper_fade: 0.0,
            brake_surf_temp_k: 450.0,
            brake_core_temp_k: 450.0,
            brake_wear: 0.0,
            brake_cof_live: 0.55,
            tyre_pressure_pa: 210_000.0,
            puncture_state: TyrePunctureState::Intact,
            inflation_ratio: 1.0,
            effective_radius_m: 0.315,
            tyre_surface_temp_k: 338.15,
            tyre_tread_temp_k: 338.15,
            tyre_carcass_temp_k: 333.15,
            tyre_current_sector: 0,
            tyre_sector_temps_k: [338.15; 8],
            tyre_sector_wear: [0.0; 8],
            aligning_torque_mz: 0.0,
            sink_depth_m: 0.0,
            contact_point_phys: Vec3::ZERO,
            visual_contact_point_phys: Vec3::ZERO,
            contact_normal_phys: Vec3::Z,
            slip_ratio: 0.0,
            slip_angle: 0.0,
            hub_speed_mps: 0.0,
            audio_slip_vel_rads: 0.0,
            surface_id: 0,
            surface_type: SurfaceType::Tarmac,
            surface_name: String::new(),
        }
    }
}

/// Retail `NPhysics::CPassenger` 2-body head/torso car-local spring-damper state
/// (`RBR!0x00523160`, `0x005229e0`, `0x00522bc0`, `0x00523210`).
///
/// Drives both interior cockpit camera shake (`CCamera+0x4e0`, `0x00484970`) and driver/co-driver
/// spine/head lean (`LocoMotion.dll!0x10023000`).
///
/// Provenance: rbr_sse_non4gb:0x00523160, rbr_sse_non4gb:0x005229e0, rbr_sse_non4gb:0x00522bc0, rbr_sse_non4gb:0x00523210
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PassengerGForceState {
    pub head_pos: Vec3,
    pub head_vel: Vec3,
    pub torso_pos: Vec3,
    pub torso_vel: Vec3,
}

impl PassengerGForceState {
    /// Advances the 2-body head (`m=10 kg`, `k=30000`, `c=900`) and torso (`m=30 kg`, parallel
    /// baseline `k=(20000,35000,35000), c=(300,500,400)` + deadzone-gated one-way seat bolster
    /// stop `k=(20000,60000,50000), c=(800,900,900)`) system in car-local `_VF` coordinates
    /// (`+X` left, `-Y` forward, `+Z` up).
    ///
    /// Provenance: rbr_sse_non4gb:0x005229e0, rbr_sse_non4gb:0x00522bc0, rbr_sse_non4gb:0x00523160
    pub fn step(&mut self, local_accel_mps2: Vec3, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 || !local_accel_mps2.is_finite() {
            return;
        }
        // Substep cleanly so symplectic Euler remains unconditionally stable at arbitrary dt.
        // Preserve full single-substep TOI collision impulses `Δv = a * dt` (capped at ±40 m/s
        // per step so retail `0x00523160` captures wall/tree impacts without NaN/Inf blowup).
        let substeps = (dt / (1.0 / 240.0)).ceil().clamp(1.0, 16.0) as usize;
        let sub_dt = dt / substeps as f32;
        let max_accel = (40.0 / dt).max(80.0);
        let accel = local_accel_mps2.clamp(Vec3::splat(-max_accel), Vec3::splat(max_accel));

        const M_HEAD: f32 = 10.0;
        const INV_M_HEAD: f32 = 0.1;
        const K_HEAD: Vec3 = Vec3::splat(30_000.0);
        const C_HEAD: Vec3 = Vec3::splat(900.0);

        const M_TORSO: f32 = 30.0;
        const INV_M_TORSO: f32 = 1.0 / 30.0;
        const K_BASE: Vec3 = Vec3::new(20_000.0, 35_000.0, 35_000.0);
        const C_BASE: Vec3 = Vec3::new(300.0, 500.0, 400.0);
        const K_STOP: Vec3 = Vec3::new(20_000.0, 60_000.0, 50_000.0);
        const C_STOP: Vec3 = Vec3::new(800.0, 900.0, 900.0);
        const DZ_MIN: Vec3 = Vec3::new(-0.005, -0.02, -0.01);
        const DZ_MAX: Vec3 = Vec3::new(0.005, 0.01, 0.01);

        for _ in 0..substeps {
            // Step 1: Head (`0x005229e0`)
            let f_head = K_HEAD * (self.head_pos - self.torso_pos)
                + C_HEAD * (self.head_vel - self.torso_vel)
                + M_HEAD * accel;
            self.head_vel += (-INV_M_HEAD * sub_dt) * f_head;
            self.head_pos += sub_dt * self.head_vel;

            // Step 2: Torso parallel baseline + deadzone-gated one-way stop (`0x00522bc0`)
            let dz = self.torso_pos - self.torso_pos.clamp(DZ_MIN, DZ_MAX);
            let f_raw = K_STOP * dz + C_STOP * self.torso_vel;
            let gate = |d: f32, f: f32| {
                if d > 0.0 {
                    f.max(0.0)
                } else if d < 0.0 {
                    f.min(0.0)
                } else {
                    0.0
                }
            };
            let f_stop = Vec3::new(
                gate(dz.x, f_raw.x),
                gate(dz.y, f_raw.y),
                gate(dz.z, f_raw.z),
            );
            let f_base = K_BASE * self.torso_pos + C_BASE * self.torso_vel;
            let f_torso = f_stop + f_base + M_TORSO * accel;
            self.torso_vel += (-INV_M_TORSO * sub_dt) * f_torso;
            self.torso_pos += sub_dt * self.torso_vel;
        }
        // Keep displacements bounded against extreme impact spikes.
        self.head_pos = self.head_pos.clamp(Vec3::splat(-0.25), Vec3::splat(0.25));
        self.torso_pos = self.torso_pos.clamp(Vec3::splat(-0.20), Vec3::splat(0.20));
    }
}

/// Complete observable vehicle state (for HUD, camera, rendering, and verification tests).
#[derive(Debug, Clone)]
pub struct VehicleState {
    /// Center of gravity position in physics RH Z-up world space.
    pub cog_pos_phys: Vec3,
    /// Car `.sgc` origin (`_VF (0,0,0)`) in physics RH Z-up world space.
    pub car_origin_phys: Vec3,
    /// Rigid-body orientation in physics RH Z-up world space (`-Y` = forward, `+X` = left, `+Z` = up).
    pub orientation_phys: Quat,
    /// Linear velocity of CoG in physics RH Z-up world space (m/s).
    pub linear_vel_phys: Vec3,
    /// Angular velocity in physics RH Z-up world space (rad/s).
    pub angular_vel_phys: Vec3,
    /// Forward ground speed along vehicle heading (m/s; negative in reverse).
    pub forward_speed_mps: f32,
    /// Total scalar speed (km/h).
    pub speed_kmh: f32,
    pub engine_rpm: f32,
    pub engine_torque_nm: f32,
    /// Transmitted clutch/gearbox input torque (N·m; `0.0` in Neutral or disengaged clutch, `R1-A3a-2`).
    pub transmitted_clutch_torque_nm: f32,
    /// Live turbocharger rotor spool (`0..1`), shaft speed (RPM), gauge boost (bar),
    /// turbocharger presence flag, and absolute intake-chamber pressure (Pa; `RBR!0x517e4e`).
    pub turbo_spool: f32,
    pub turbo_rpm: f32,
    pub boost_bar: f32,
    pub has_turbo: bool,
    pub intake_pressure_pa: f32,
    /// Effective clutch engagement (`0.0` disengaged .. `1.0` locked).
    pub clutch_engagement: f32,
    /// Active gear index: `0` = Reverse, `1` = Neutral, `2` = 1st, `3` = 2nd, ...
    pub gear_idx: usize,
    /// Active gear `GearList[gear].Pinion` teeth (`0` in Neutral, `14` Rev, `11..28` forward;
    /// `[ebp+0x04]` in `RBR!0x004ae640`, `A3a-O5-2`).
    pub trans_gear_pinion_teeth: u32,
    /// Final drive `GearList[FinalDriveId].Pinion` teeth (default `9`; `[ebp+0x0c]` in
    /// `RBR!0x004ae640`, `A3a-O5-2`).
    pub trans_final_drive_pinion_teeth: u32,
    /// Target gear during an in-progress sequential dog-box actuator transition.
    pub target_gear: usize,
    pub gear_engaged: bool,
    /// Retail `[CDrive+0x1b4]` dog-ring rattle speed (`|engine_omega - shaft_omega|`, rad/s) when
    /// torque-overload pop-out (`RBR!0x00509120`) disengages an active gear (`RBR!0x00508686..0x00508750`).
    pub gear_popout_rattle_rads: f32,
    pub torque_cut_active: bool,
    pub shift_cooldown_s: f32,
    /// Live engine block, engine-jacket coolant, and radiator coolant temperatures (Kelvin).
    pub engine_temp_k: f32,
    pub engine_coolant_temp_k: f32,
    pub radiator_coolant_temp_k: f32,
    /// Live engine sump oil fraction (`0..1`) and gallery hydraulic pressure (Pa).
    pub oil_level: f32,
    pub oil_pressure_pa: f32,
    /// Live VCU active differential locking torques (N·m).
    pub center_diff_lock_nm: f32,
    pub front_diff_lock_nm: f32,
    pub rear_diff_lock_nm: f32,
    /// Applied hydraulic footbrake and handbrake pressures (Pa).
    pub footbrake_pressure_pa: f32,
    pub handbrake_pressure_pa: f32,
    pub stalled: bool,
    /// Spare wheels carried onboard for mid-stage roadside puncture changes (`+90 s` per tyre).
    pub spare_wheels_remaining: u8,
    /// `true` while any of the 4 tyres is currently leaking or flat on the rim.
    pub any_puncture: bool,
    /// Live clutch friction plate temperature (K) and thermal grip fade (`0.0..=0.55`).
    pub clutch_temp_k: f32,
    pub clutch_thermal_fade: f32,
    /// Live gearbox mechanical health (`1.0` healthy .. `0.0` destroyed).
    pub gearbox_health: f32,
    /// Deep-water air intake ingestion (`0.0..=1.0`; reaches `1.0` -> hydrolock stall).
    pub water_intake_load: f32,
    /// `true` once engine cylinders are water-locked from deep ford immersion (`> 0.48 m`).
    pub hydrolocked: bool,
    /// `true` while the 80 N·m ignition starter motor is actively cranking (`NGP.dll!0x10045770`).
    pub starter_active: bool,
    /// `true` on steps when an unclutched mismatch or high-speed Reverse shift crunched the dog-box.
    pub last_shift_crunched: bool,
    /// Retail gearbox crunch audio amplitude (`RBR!0x00509210`, `0.0` when not crunching).
    pub last_crunch_amplitude: f32,
    /// `true` on frames where ALS exhaust afterburn or rev-limiter overrun fired a backfire pop (`RBR!0x0050e520`).
    pub als_backfire_active: bool,
    /// Exhaust backfire pop audio intensity (`0.0..=1.0`, `0.0` when inactive).
    pub als_backfire_intensity: f32,
    /// Configured engine redline RPM (`RPMLimit`), exposed for redline-scaled audio/events.
    pub engine_rpm_limit: f32,
    /// `true` while an H-shifter clutch-bite miss-shift is actively grinding gears (`RBRControls.dll`).
    pub gear_grinding: bool,
    /// Normalized live gear-grinding intensity in `[0.0, 1.0]`.
    pub gear_grind_intensity: f32,
    /// Live gear-grinding pitch multiplier (`0.65..=1.85` when active, `0.0` otherwise).
    pub gear_grind_pitch: f32,
    /// Active stage weather road wetness (`0.0` dry .. `1.0` soaked; `NGP.dll!0x10089ee0`).
    pub road_wetness: f32,
    /// Progressive body & tyre mud accumulation (`0.0..=0.9`, `RBR!0x005338a0` -> `HedgeHog3D.dll!0x10001420`).
    pub car_mud_amount: f32,
    /// Mechanical, powertrain, aero, and damper damage state (`NGP!0x1004c830`, `0x100470f0`).
    pub damage: VehicleDamageState,
    /// Composite retail mechanical drivability predicate (`rbr_sse_non4gb:0x004e9bc6`):
    /// `CCarDamageHandler::IsCarDrivable (0x004ec0d0) && CDrive::IsDrivable (0x00504840) && CEngine::IsAlive (0x0050ecf0)`.
    /// Defaults to `true` on synthetic [`VehicleState::default()`] so stationary tests don't falsely retire.
    pub is_mechanically_drivable: bool,
    /// Latched when post-TOI `|a_world|^2 > DangerousAcceleration^2` (`[car+0x1668]`,
    /// `RBR!0x004ea52a..0x004ea577`, consumed by `0x004e9b33` retirement).
    pub fatal_acceleration_triggered: bool,
    /// Number of wheels currently grounded (`0..=4`; `rbr_sse_non4gb:0x004ea577` `< 3` grounded timer).
    /// Defaults to `4` on synthetic [`VehicleState::default()`].
    pub wheels_grounded_count: u8,
    /// Per-panel loose/flapping angular deflection in radians (`RBR!0x00521d90`, `0x0051f350`)
    /// when `damage.panel_state[i] == 1` (`0.0` when attached or detached).
    pub panel_loose_angle_rad: [f32; 7],
    /// Per-panel loose/flapping angular velocity in rad/s.
    pub panel_loose_vel_rads: [f32; 7],
    /// Number of active rigid-body chassis contacts on the latest physics step.
    pub body_contact_count: u32,
    /// Peak rigid-body normal collision impulse (N·s) recorded in the latest step/frame (`RBR!0x004fc1a0`).
    pub last_impact_impulse_ns: f32,
    /// Cumulative rigid-body impact impulse (N·s) across the current run.
    pub total_impact_impulse_ns: f32,
    /// Total breakable trackside props/fences knocked down in the current run.
    pub broken_props_count: u32,
    /// Current water immersion depth (m) inside a `.col` water volume (`RBR!0x004e7ad0`).
    pub water_depth_m: f32,
    /// Per-wheel water splash flow in `[0.0, 1.0]` inside `.col` water volumes (`RBR!0x004d6560`
    /// `[eax+0x98] m_WaterSplashFlow`, `A3a-O7-7`).
    pub water_splash_flow: [f32; 4],
    /// Live per-cylinder firing mask combining rev-limiter & stochastic/damage misfire (`A3a-O7-4`).
    pub cyl_firing: [bool; 4],
    /// `true` while the `.col` stage boundary brake-wall restoring force is engaged.
    pub brake_wall_active: bool,
    /// `true` while overlapping a signal-only `0x4000` brake-wall segment (Rally School cone/obstacle).
    pub soft_brake_wall_hit: bool,
    /// `true` while overlapping a `0x8000` respawn-on-contact brake-wall boundary (`RBR!0x004e4570`).
    pub brake_wall_respawn_hit: bool,
    /// `true` while overlapping a `.trk` spectator safety zone (`surface_flag == 200`).
    pub spectator_zone_hit: bool,
    /// Filtered RBR steering rack/column FFB torque (`car + 0xaec`, `RBR!0x004e7ff0`).
    /// Negative during left turn-in (restores wheel right toward center), positive during right turn-in.
    pub ffb_torque_nm: f32,
    /// Normalized NGP 7.5 shaped FFB steering wheel output in `-1.0..=1.0` (`RBR!0x004e76c0`).
    pub ffb_output: f32,
    /// Quantized DirectInput constant-force magnitude in `-10000..=10000` (`NGP.dll!0x100646b0`).
    pub ffb_di_magnitude: i32,
    /// Cockpit steering wheel rotation angle in radians (`±270°` per `Misc/LM_Driver.ini.sample`;
    /// positive = turned left matching `CarInputs::steer`).
    pub steer_wheel_angle_rad: f32,
    /// Authentic vehicle light states (`HedgeHog3D.dll!0x10068e30`, `0x10016fd0`).
    pub brake_lights_on: bool,
    pub reverse_lights_on: bool,
    pub headlights_on: bool,
    /// Windshield wiper toggle state, sweep angle in radians (`0.0..=1.38`), and stroke direction
    /// (`RBR!0x005f4840`, `RBR!0x004ad490`).
    pub wiper_active: bool,
    pub wiper_angle_rad: f32,
    pub wiper_moving_up: bool,
    pub sim_time_s: f64,
    /// Cumulative fixed physics substeps executed since stage start (`NGP.dll!0x1002afb4` `totalSteps_`).
    pub physics_steps: u32,
    /// Car-local `_VF` passenger head G-force displacement in meters (`RBR!0x005229e0`, `CSigIncarShake+0x30`).
    pub passenger_head_pos_vf: Vec3,
    /// Car-local `_VF` passenger torso G-force displacement in meters (`RBR!0x00522bc0`, `CSigIncarShake+0x20`).
    pub passenger_torso_pos_vf: Vec3,
    pub wheels: [WheelState; 4],
}

impl Default for VehicleState {
    fn default() -> Self {
        Self {
            cog_pos_phys: Vec3::ZERO,
            car_origin_phys: Vec3::ZERO,
            orientation_phys: Quat::IDENTITY,
            linear_vel_phys: Vec3::ZERO,
            angular_vel_phys: Vec3::ZERO,
            forward_speed_mps: 0.0,
            speed_kmh: 0.0,
            engine_rpm: 0.0,
            engine_torque_nm: 0.0,
            transmitted_clutch_torque_nm: 0.0,
            turbo_spool: 0.0,
            turbo_rpm: 0.0,
            boost_bar: 0.0,
            has_turbo: false,
            intake_pressure_pa: 101_300.0,
            clutch_engagement: 0.0,
            gear_idx: 1,
            trans_gear_pinion_teeth: 0,
            trans_final_drive_pinion_teeth: 9,
            target_gear: 1,
            gear_engaged: true,
            gear_popout_rattle_rads: 0.0,
            torque_cut_active: false,
            shift_cooldown_s: 0.0,
            engine_temp_k: 363.15,
            engine_coolant_temp_k: 353.15,
            radiator_coolant_temp_k: 345.15,
            oil_level: 1.0,
            oil_pressure_pa: 350_000.0,
            center_diff_lock_nm: 0.0,
            front_diff_lock_nm: 0.0,
            rear_diff_lock_nm: 0.0,
            footbrake_pressure_pa: 0.0,
            handbrake_pressure_pa: 0.0,
            stalled: false,
            spare_wheels_remaining: 2,
            any_puncture: false,
            clutch_temp_k: 333.15,
            clutch_thermal_fade: 0.0,
            gearbox_health: 1.0,
            water_intake_load: 0.0,
            hydrolocked: false,
            starter_active: false,
            last_shift_crunched: false,
            last_crunch_amplitude: 0.0,
            als_backfire_active: false,
            als_backfire_intensity: 0.0,
            engine_rpm_limit: 8_000.0,
            gear_grinding: false,
            gear_grind_intensity: 0.0,
            gear_grind_pitch: 0.0,
            road_wetness: 0.0,
            car_mud_amount: 0.0,
            damage: VehicleDamageState::default(),
            is_mechanically_drivable: true,
            fatal_acceleration_triggered: false,
            wheels_grounded_count: 4,
            panel_loose_angle_rad: [0.0; 7],
            panel_loose_vel_rads: [0.0; 7],
            body_contact_count: 0,
            last_impact_impulse_ns: 0.0,
            total_impact_impulse_ns: 0.0,
            broken_props_count: 0,
            water_depth_m: 0.0,
            water_splash_flow: [0.0; 4],
            cyl_firing: [true; 4],
            brake_wall_active: false,
            soft_brake_wall_hit: false,
            brake_wall_respawn_hit: false,
            spectator_zone_hit: false,
            ffb_torque_nm: 0.0,
            ffb_output: 0.0,
            ffb_di_magnitude: 0,
            steer_wheel_angle_rad: 0.0,
            brake_lights_on: false,
            reverse_lights_on: false,
            headlights_on: false,
            wiper_active: false,
            wiper_angle_rad: 0.0,
            wiper_moving_up: false,
            sim_time_s: 0.0,
            physics_steps: 0,
            passenger_head_pos_vf: Vec3::ZERO,
            passenger_torso_pos_vf: Vec3::ZERO,
            wheels: std::array::from_fn(|_| WheelState::default()),
        }
    }
}

impl VehicleState {
    /// Human-readable gear label (`"R"`, `"N"`, `"1"`..`"6"`).
    #[must_use]
    pub fn gear_label(&self) -> String {
        match self.gear_idx {
            0 => "R".to_string(),
            1 => "N".to_string(),
            g => (g - 1).to_string(),
        }
    }

    /// Exact `rbr-render` LH Y-up 4x4 transform matrix (`det = +1`) placing the `.sgc` car body.
    #[must_use]
    pub fn render_body_matrix(&self) -> Mat4 {
        body_to_render_mat4(self.car_origin_phys, self.orientation_phys)
    }

    /// Vehicle forward unit vector in `rbr-render` LH Y-up space.
    #[must_use]
    pub fn render_forward(&self) -> Vec3 {
        phys_to_render(self.orientation_phys * Vec3::NEG_Y).normalize_or(Vec3::NEG_Z)
    }

    /// Vehicle CoG position in `rbr-render` LH Y-up space.
    #[must_use]
    pub fn render_cog_pos(&self) -> Vec3 {
        phys_to_render(self.cog_pos_phys)
    }

    /// Dominant surface name currently under the grounded wheels.
    #[must_use]
    pub fn current_surface_name(&self) -> &str {
        self.wheels
            .iter()
            .find(|w| w.grounded && !w.surface_name.is_empty())
            .map_or("Air", |w| w.surface_name.as_str())
    }

    /// Net front-axle self-aligning torque $M_z$ (N·m) useful for steering force-feedback & diagnostics.
    #[must_use]
    pub fn front_aligning_torque_mz(&self) -> f32 {
        self.wheels[0].aligning_torque_mz + self.wheels[1].aligning_torque_mz
    }

    /// Captures a bit-exact IEEE-754 trajectory & wheel-kinematics fingerprint of this vehicle's
    /// pose, velocity, powertrain, and 4 wheel states (`spin_angle`, `angular_velocity`,
    /// `compression`, `compression_vel`) for deterministic replay verification.
    ///
    /// Note: this covers primary rigid-body, gear/RPM, and wheel-state trajectory bits; internal
    /// thermal/damage/tyre-carcass accumulators are not hashed separately by this projection.
    #[must_use]
    pub fn fingerprint(&self) -> VehicleStateFingerprint {
        VehicleStateFingerprint {
            cog_pos_bits: self.cog_pos_phys.to_array().map(f32::to_bits),
            car_origin_bits: self.car_origin_phys.to_array().map(f32::to_bits),
            orientation_bits: self.orientation_phys.to_array().map(f32::to_bits),
            velocity_bits: self.linear_vel_phys.to_array().map(f32::to_bits),
            angular_vel_bits: self.angular_vel_phys.to_array().map(f32::to_bits),
            engine_rpm_bits: self.engine_rpm.to_bits(),
            gear_idx: self.gear_idx as u32,
            wheel_spin_bits: std::array::from_fn(|i| self.wheels[i].spin_angle.to_bits()),
            wheel_omega_bits: std::array::from_fn(|i| self.wheels[i].angular_velocity.to_bits()),
            wheel_comp_bits: std::array::from_fn(|i| self.wheels[i].compression.to_bits()),
            wheel_comp_vel_bits: std::array::from_fn(|i| self.wheels[i].compression_vel.to_bits()),
        }
    }
}

/// Bit-exact IEEE-754 trajectory & wheel-kinematics projection of [`VehicleState`] used to assert
/// deterministic fixed-timestep re-simulation across independent runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct VehicleStateFingerprint {
    pub cog_pos_bits: [u32; 3],
    pub car_origin_bits: [u32; 3],
    pub orientation_bits: [u32; 4],
    pub velocity_bits: [u32; 3],
    pub angular_vel_bits: [u32; 3],
    pub engine_rpm_bits: u32,
    pub gear_idx: u32,
    pub wheel_spin_bits: [u32; 4],
    pub wheel_omega_bits: [u32; 4],
    pub wheel_comp_bits: [u32; 4],
    pub wheel_comp_vel_bits: [u32; 4],
}

/// Complete deterministic snapshot of every mutable physics field in [`VehicleSim`].
///
/// Captures rigid-body kinematics, tyres (thermal, wear, puncture, carcass deflection),
/// struts, powertrain/brakes/cooling, damage & body deformation zones, auto-shift/FFB
/// filters, knocked/dynamic props, headlights/wipers, and spare wheels.
/// Static config, live user FFB settings, and live weather toggles (`road_wetness`,
/// `ambient_temp_offset_k`) are intentionally preserved across restore.
#[derive(Debug, Clone)]
pub struct VehicleSnapshot {
    pub tyre_states: [TyreDynamicState; 4],
    pub strut_travel: [f32; 4],
    pub strut_vel: [f32; 4],
    pub powertrain: PowertrainState,
    pub state: VehicleState,
    pub ffb_torque_filtered: f32,
    pub smoothed_steer: f32,
    pub auto_shift_hold_s: f32,
    pub auto_neutral_timer_s: f32,
    pub auto_reverse_pedal_swap: bool,
    pub accum_dt: f32,
    pub knocked_props: BTreeSet<u32>,
    pub dynamic_props: Vec<DynamicPropBody>,
    pub next_dynamic_prop_id: u32,
    pub headlights_on: bool,
    pub wiper_active: bool,
    pub wiper_phase: f32,
    pub wiper_moving_up: bool,
    pub spare_wheels_remaining: u8,
    pub hinged_angle_rad: [f32; 4],
    pub hinged_vel_rads: [f32; 4],
    pub hinged_spring_pos: [f32; 4],
    pub passenger_gforce: PassengerGForceState,
    pub panel_loosen_cooldown_s: [f32; 7],
}

/// Persistent per-wheel 8-sector tyre tread wear and brake pad wear carried across consecutive
/// rally stages and preserved across non-tyre Service Park mechanical repairs
/// (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StageWearState {
    /// 4 wheels × 8 radial tyre tread sectors in `[0.0, 1.0]` (`0.0` = fresh, `1.0` = worn out).
    pub tyre_sector_wear: [[f32; 8]; 4],
    /// 4 wheels brake pad/disc cumulative wear in `[0.0, 1.0]` (`0.0` = fresh, `1.0` = worn out).
    pub brake_wear: [f32; 4],
}

impl Default for StageWearState {
    fn default() -> Self {
        Self {
            tyre_sector_wear: [[0.0; 8]; 4],
            brake_wear: [0.0; 4],
        }
    }
}

impl StageWearState {
    /// Returns a finite copy clamped to `[0.0, 1.0]` on every sector and brake corner.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let tyre_sector_wear = std::array::from_fn(|w| {
            std::array::from_fn(|s| {
                let v = self.tyre_sector_wear[w][s];
                if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 }
            })
        });
        let brake_wear = std::array::from_fn(|w| {
            let v = self.brake_wear[w];
            if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 }
        });
        Self {
            tyre_sector_wear,
            brake_wear,
        }
    }

    /// Peak tread wear across all 4 wheels × 8 sectors (`0.0..=1.0`).
    #[must_use]
    pub fn max_tyre_wear_01(&self) -> f32 {
        self.tyre_sector_wear
            .iter()
            .flatten()
            .copied()
            .filter(|v| v.is_finite())
            .fold(0.0f32, f32::max)
            .clamp(0.0, 1.0)
    }

    /// Mean tread wear across all 4 wheels × 8 sectors (`0.0..=1.0`).
    #[must_use]
    pub fn mean_tyre_wear_01(&self) -> f32 {
        let sum: f32 = self
            .tyre_sector_wear
            .iter()
            .flatten()
            .copied()
            .filter(|v| v.is_finite())
            .map(|v| v.clamp(0.0, 1.0))
            .sum();
        (sum / 32.0).clamp(0.0, 1.0)
    }

    /// Peak brake wear across all 4 wheels (`0.0..=1.0`).
    #[must_use]
    pub fn max_brake_wear_01(&self) -> f32 {
        self.brake_wear
            .iter()
            .copied()
            .filter(|v| v.is_finite())
            .fold(0.0f32, f32::max)
            .clamp(0.0, 1.0)
    }

    /// Exact NGP 8-segment mean tyre tread wear for one corner (`ngp_dll:0x1005c740`: `sum * 0.125`).
    ///
    /// Provenance: ngp_dll:0x1005c740
    #[must_use]
    pub fn tyre_mean_wear_01(&self, corner: usize) -> f32 {
        if corner >= 4 {
            return 0.0;
        }
        let sum: f64 = self.tyre_sector_wear[corner]
            .iter()
            .copied()
            .filter(|v| v.is_finite())
            .map(|v| f64::from(v.clamp(0.0, 1.0)))
            .sum();
        ((sum * 0.125) as f32).clamp(0.0, 1.0)
    }

    /// Exact NGP `CTyreDamage::vfn_00` discrete 5-tier severity (`0..=4`) for one corner
    /// (`ngp_dll:0x10063ab0` -> `0x1005c740` + `0x100624c0` over `[0.2, 0.4, 0.6, 0.8, 1.0]`).
    ///
    /// Provenance: ngp_dll:0x10063ab0, ngp_dll:0x1005c740, ngp_dll:0x100624c0
    #[must_use]
    pub fn tyre_severity_tier(&self, corner: usize) -> u8 {
        crate::drivetrain::ngp_classify_5tier(self.tyre_mean_wear_01(corner))
    }

    /// Exact NGP `CTyreDamage::vfn_01` repair (`ngp_dll:0x10063b70` -> `0x1005c8f0`: broadcasts
    /// `0.0` across all 8 radial tread wear floats for `corner`).
    ///
    /// Provenance: ngp_dll:0x10063b70, ngp_dll:0x1005c8f0
    pub fn reset_tyre_corner(&mut self, corner: usize) {
        if corner < 4 {
            self.tyre_sector_wear[corner] = [0.0; 8];
        }
    }

    /// `true` when both tyre tread wear and brake pad wear are effectively zero.
    #[must_use]
    pub fn is_fresh(&self) -> bool {
        self.max_tyre_wear_01() <= 1e-5 && self.max_brake_wear_01() <= 1e-5
    }
}

/// Interactive fixed-timestep NGP 7.5 vehicle simulator.
#[derive(Debug, Clone)]
pub struct VehicleSim {
    pub config: CarPhysicsConfig,
    pub tyre: TyreCompound,
    wheel_tyres: [TyreCompound; 4],
    tyre_states: [TyreDynamicState; 4],
    /// Independent unsprung strut travel coordinate (`InnerBumpRubberPos..OuterBumpRubberPos`, m)
    /// and extension velocity (`ds/dt`, m/s; negative = bump) advanced by `RBR!0x0053dd30`.
    strut_travel: [f32; 4],
    strut_vel: [f32; 4],
    pub powertrain: PowertrainState,
    pub state: VehicleState,
    pub ffb_settings: FfbSettings,
    ffb_torque_filtered: f32,
    gravity_z: f32,
    smoothed_steer: f32,
    auto_shift_hold_s: f32,
    /// Signed standstill auto-neutral hold accumulator (`RBR!0x00537234..0x00537375`, `[+0x60]`):
    /// positive accumulates `1st -> Neutral` (`> 0.4 s`), negative accumulates `Reverse -> Neutral` (`< -0.4 s`).
    auto_neutral_timer_s: f32,
    /// Retail `CVehicleControlUnitState+0x58` (`RBR!0x00537383..0x00537393`, `0x00537b22..0x00537b4d`,
    /// `0x00537f83..0x00537fdb`): swaps throttle & brake inputs in `auto_shift` Reverse / Neutral-brake.
    auto_reverse_pedal_swap: bool,
    accum_dt: f32,
    knocked_props: BTreeSet<u32>,
    /// Active 6-DOF tumbling breakable trackside props and detached car body panels.
    pub dynamic_props: Vec<DynamicPropBody>,
    /// Per-panel post-loosen cooldown (`0.25 s`) preventing a single multi-zone or multi-substep
    /// moderate collision from immediately escalating `0 -> 1 -> 2` (`RBR!0x004ed200`).
    panel_loosen_cooldown_s: [f32; 7],
    /// Exact 1-DOF `CHingedRigidBody` state `[0=DoorLeft, 1=DoorRight, 2=Bonnet, 3=Exhaust]`
    /// (`rbr_sse_non4gb:0x0051cf10..0x0051f950`).
    hinged_angle_rad: [f32; 4],
    hinged_vel_rads: [f32; 4],
    hinged_spring_pos: [f32; 4],
    passenger_gforce: PassengerGForceState,
    next_dynamic_prop_id: u32,
    headlights_on: bool,
    wiper_active: bool,
    wiper_phase: f32,
    wiper_moving_up: bool,
    wiper_stroke_event: Option<bool>,
    road_wetness: f32,
    ambient_temp_offset_k: f32,
    spare_wheels_remaining: u8,
    stage_start_damage: VehicleDamageState,
    stage_start_wear: StageWearState,
    spawn_pos_phys: Vec3,
    spawn_fwd_phys: Vec3,
}

impl VehicleSim {
    /// Creates a new vehicle simulator and places the car cleanly on the `.col` stage surface at
    /// `start_pos_phys` facing `start_fwd_phys` (both in physics RH Z-up coordinates).
    #[must_use]
    pub fn new(
        config: CarPhysicsConfig,
        tyre: TyreCompound,
        stage: &StageCollision,
        start_pos_phys: Vec3,
        start_fwd_phys: Vec3,
    ) -> Self {
        let gravity_z = stage.surfaces().gravity_z;
        let wheel_tyres = std::array::from_fn(|i| {
            tyre.with_car_ngp_overrides(config.mass, &config.wheels[i].tyre_override)
        });
        let tyre_states = std::array::from_fn(|i| {
            let mut ts = TyreDynamicState::new(wheel_tyres[i].optimal_temp_k);
            ts.rim_radius_m = wheel_tyres[i].rim_radius;
            ts
        });
        let powertrain = PowertrainState::new(&config);
        let hinged_angle_rad = std::array::from_fn(|i| config.hinged_bodies[i].default_angle);
        let hinged_spring_pos =
            std::array::from_fn(|i| config.hinged_bodies[i].stop_spring.position);
        let mut sim = Self {
            config,
            tyre,
            wheel_tyres,
            tyre_states,
            strut_travel: [0.25; 4],
            strut_vel: [0.0; 4],
            powertrain,
            state: VehicleState::default(),
            ffb_settings: FfbSettings::default(),
            ffb_torque_filtered: 0.0,
            gravity_z,
            smoothed_steer: 0.0,
            auto_shift_hold_s: 0.0,
            auto_neutral_timer_s: 0.0,
            auto_reverse_pedal_swap: false,
            accum_dt: 0.0,
            knocked_props: BTreeSet::new(),
            dynamic_props: Vec::new(),
            panel_loosen_cooldown_s: [0.0; 7],
            hinged_angle_rad,
            hinged_vel_rads: [0.0; 4],
            hinged_spring_pos,
            passenger_gforce: PassengerGForceState::default(),
            next_dynamic_prop_id: 1,
            headlights_on: false,
            wiper_active: false,
            wiper_phase: 0.0,
            wiper_moving_up: false,
            wiper_stroke_event: None,
            road_wetness: 0.0,
            ambient_temp_offset_k: 0.0,
            spare_wheels_remaining: 2,
            stage_start_damage: VehicleDamageState::default(),
            stage_start_wear: StageWearState::default(),
            spawn_pos_phys: start_pos_phys,
            spawn_fwd_phys: start_fwd_phys,
        };
        sim.reset(stage);
        sim
    }

    /// Updates live dynamic stage weather road wetness (`0.0` dry .. `1.0` soaked;
    /// `NGP.dll!0x10089ee0`) and ambient temperature offset relative to ISA (K).
    /// Non-finite inputs are rejected without mutating existing weather state.
    pub fn set_weather_conditions(&mut self, road_wetness: f32, ambient_temp_offset_k: f32) {
        if road_wetness.is_finite() {
            self.road_wetness = road_wetness.clamp(0.0, 1.0);
            self.state.road_wetness = self.road_wetness;
        }
        if ambient_temp_offset_k.is_finite() {
            self.ambient_temp_offset_k = ambient_temp_offset_k.clamp(-40.0, 30.0);
        }
    }

    /// Inflicts a slow puncture (`rapid_blowout = false`) or immediate rim blowout
    /// (`rapid_blowout = true`) on `wheel`.
    pub fn inflict_puncture(&mut self, wheel: WheelId, rapid_blowout: bool) {
        let idx = wheel as usize;
        let nom_p = self.config.wheels[idx].tyre_pressure_pa;
        let nom_r = self.config.wheels[idx].radius;
        self.tyre_states[idx].inflict_puncture(rapid_blowout, nom_p);
        let ts = &self.tyre_states[idx];
        let ws = &mut self.state.wheels[idx];
        ws.tyre_pressure_pa = ts.live_pressure_pa(nom_p);
        ws.puncture_state = ts.puncture_state;
        ws.inflation_ratio = ts.inflation_ratio(nom_p);
        ws.effective_radius_m = ts.effective_radius(nom_r, nom_p);
        self.state.any_puncture = self
            .tyre_states
            .iter()
            .any(|t| t.puncture_state != TyrePunctureState::Intact);
    }

    /// Performs a mid-stage roadside spare-wheel change (`P` key when stopped `< 4 km/h`).
    ///
    /// Replaces punctured/flat tyres (flattest first) up to [`VehicleState::spare_wheels_remaining`],
    /// returning the number of tyres replaced (each incurs a `+90 s` rally time penalty in
    /// `rbr-gameplay`).
    pub fn change_punctured_wheels(&mut self) -> std::result::Result<u8, &'static str> {
        if !self.state.speed_kmh.is_finite() || self.state.speed_kmh >= 4.0 {
            return Err("STOP CAR (<4 KM/H) TO CHANGE TYRE");
        }
        if self.spare_wheels_remaining == 0 {
            return Err("NO SPARE WHEELS REMAINING");
        }
        let mut candidates: Vec<(usize, f32)> = (0..4)
            .filter(|&i| self.tyre_states[i].puncture_state != TyrePunctureState::Intact)
            .map(|i| {
                (
                    i,
                    self.tyre_states[i].inflation_ratio(self.config.wheels[i].tyre_pressure_pa),
                )
            })
            .collect();
        if candidates.is_empty() {
            return Err("ALL TYRES INTACT");
        }
        candidates.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut changed = 0u8;
        for (idx, _) in candidates {
            if self.spare_wheels_remaining == 0 {
                break;
            }
            let nom_p = self.config.wheels[idx].tyre_pressure_pa;
            let nom_r = self.config.wheels[idx].radius;
            self.tyre_states[idx].replace_with_spare(self.wheel_tyres[idx].optimal_temp_k);
            self.tyre_states[idx].rim_radius_m = self.wheel_tyres[idx].rim_radius;
            self.spare_wheels_remaining -= 1;
            changed += 1;
            let ts = &self.tyre_states[idx];
            let ws = &mut self.state.wheels[idx];
            ws.tyre_pressure_pa = ts.live_pressure_pa(nom_p);
            ws.puncture_state = ts.puncture_state;
            ws.inflation_ratio = ts.inflation_ratio(nom_p);
            ws.effective_radius_m = ts.effective_radius(nom_r, nom_p);
            ws.tyre_surface_temp_k = ts.surface_temp_k;
            ws.tyre_tread_temp_k = ts.tread_temp_k;
            ws.tyre_carcass_temp_k = ts.carcass_temp_k;
            ws.tyre_current_sector = ts.current_sector;
            ws.tyre_sector_temps_k = ts.sector_temps_k;
            ws.tyre_sector_wear = ts.sector_wear;
        }
        self.state.spare_wheels_remaining = self.spare_wheels_remaining;
        self.state.any_puncture = self
            .tyre_states
            .iter()
            .any(|t| t.puncture_state != TyrePunctureState::Intact);
        Ok(changed)
    }

    /// Toggles vehicle headlights (front + rear tail lights) on/off (`HedgeHog3D.dll!0x10068e30`).
    pub fn toggle_headlights(&mut self) {
        self.headlights_on = !self.headlights_on;
        self.state.headlights_on = self.headlights_on;
    }

    /// Explicitly sets vehicle headlights on or off.
    pub fn set_headlights(&mut self, on: bool) {
        self.headlights_on = on;
        self.state.headlights_on = on;
    }

    /// Applies an editable/loaded [`rbr_formats::setup::CarSetupDoc`] live onto this simulator's
    /// physics config and optionally swaps the active tyre compound.
    pub fn apply_setup(
        &mut self,
        setup: &rbr_formats::setup::CarSetupDoc,
        tyre_override: Option<TyreCompound>,
    ) {
        self.config.apply_setup(setup);
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        if self.powertrain.current_gear > max_gear || self.powertrain.target_gear > max_gear {
            let clamped_cur = self.powertrain.current_gear.min(max_gear);
            let clamped_tgt = self.powertrain.target_gear.min(max_gear);
            self.powertrain.current_gear = clamped_cur;
            self.powertrain.target_gear = clamped_tgt;
            if clamped_cur == clamped_tgt {
                self.powertrain.gear_engaged = true;
                self.powertrain.gear_popped_out = false;
                self.powertrain.gear_popout_rattle_rads = 0.0;
                self.powertrain.shift_timer_s = 0.0;
                self.powertrain.torque_cut_timer_s = 0.0;
            }
            self.auto_neutral_timer_s = 0.0;
            self.auto_reverse_pedal_swap = self.powertrain.target_gear == 0;
        }
        self.state.gear_idx = self.powertrain.current_gear;
        // Exact retail `GearList[gear].Pinion` & `FinalDrive.Pinion` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
        self.sync_trans_pinion_teeth();
        self.state.target_gear = self.powertrain.target_gear;
        self.state.gear_engaged = self.powertrain.gear_engaged;
        if !self.powertrain.gear_engaged || self.powertrain.current_gear == 1 {
            self.state.transmitted_clutch_torque_nm = 0.0;
        }
        self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
        if let Some(tyre) = tyre_override {
            self.tyre = tyre;
            self.wheel_tyres = std::array::from_fn(|i| {
                self.tyre
                    .with_car_ngp_overrides(self.config.mass, &self.config.wheels[i].tyre_override)
            });
            // Exact `NGP.dll!0x1005b35d..0x1005b3c8` (`A2-O2-3`): swapping compounds re-seeds all
            // 8 skin sectors, bulk tread, carcass, and cavity reference temperature (`init_gas_temp_k`)
            // to the new compound's `optimal_temp_k` (preserving `sector_wear` and puncture state).
            for i in 0..4 {
                let opt_t = self.wheel_tyres[i].optimal_temp_k;
                let init_t = if opt_t.is_finite() {
                    opt_t.clamp(285.0, 390.0)
                } else {
                    338.15
                };
                let ts = &mut self.tyre_states[i];
                ts.rim_radius_m = self.wheel_tyres[i].rim_radius;
                ts.sector_temps_k = [init_t; 8];
                ts.tread_temp_k = init_t;
                ts.carcass_temp_k = init_t;
                ts.gas_temp_k = init_t;
                ts.init_gas_temp_k = init_t;
                ts.surface_temp_k = init_t;
                ts.core_temp_k = init_t;
            }
        }
        for i in 0..4 {
            let nom_p = self.config.wheels[i].tyre_pressure_pa;
            let nom_r = self.config.wheels[i].radius;
            let ts = &self.tyre_states[i];
            let ws = &mut self.state.wheels[i];
            ws.tyre_pressure_pa = ts.live_pressure_pa(nom_p);
            ws.inflation_ratio = ts.inflation_ratio(nom_p);
            ws.effective_radius_m = ts.effective_radius(nom_r, nom_p);
            ws.tyre_surface_temp_k = ts.surface_temp_k;
            ws.tyre_tread_temp_k = ts.tread_temp_k;
            ws.tyre_carcass_temp_k = ts.carcass_temp_k;
            ws.tyre_sector_temps_k = ts.sector_temps_k;
        }
    }

    /// Replaces the live vehicle damage state (e.g. applying Service Park repairs or injecting
    /// damage in tests), keeping all published `VehicleState` & `PowertrainState` fields in sync.
    pub fn set_damage(&mut self, mut damage: VehicleDamageState) {
        // Normalize raw `panel_detached` / `panel_state` / `aero_*_damage` fields and clear stale
        // hinge oscillation (`E2-L2`, `E2-R2-M1`).
        for panel in rbr_formats::sgc::SgcDetachablePanelKind::ALL {
            let pi = panel.index();
            let aero = match panel {
                rbr_formats::sgc::SgcDetachablePanelKind::FrontBumper => {
                    damage.aero_front_damage.min(2)
                }
                rbr_formats::sgc::SgcDetachablePanelKind::RearWing => {
                    damage.aero_rear_damage.min(2)
                }
                _ => 0,
            };
            let st = if damage.panel_detached[pi] {
                2
            } else {
                damage.panel_state[pi].min(2).max(aero)
            };
            damage.set_panel_state(panel, st);
        }
        // Retail RBR 1.02 + NGP 7.5 (`A2-O2-6`, `A2-R2-2`): no engine hydrolock mechanic.
        damage.hydrolocked = false;
        let prev_engine_alive = self.state.damage.is_engine_alive();
        self.state.damage = damage;
        self.state.panel_loose_angle_rad = [0.0; 7];
        self.state.panel_loose_vel_rads = [0.0; 7];
        self.panel_loosen_cooldown_s = [0.0; 7];
        for i in 0..4 {
            self.hinged_angle_rad[i] = self.config.hinged_bodies[i].default_angle;
            self.hinged_vel_rads[i] = 0.0;
            self.hinged_spring_pos[i] = self.config.hinged_bodies[i].stop_spring.position;
        }
        self.state.oil_level = damage.oil_level;
        self.state.gearbox_health = damage.gearbox_health;
        self.state.hydrolocked = false;
        self.powertrain.water_intake_load = 0.0;
        if !damage.is_engine_alive() {
            self.powertrain.engine_omega = 0.0;
            self.powertrain.omega_smooth = 0.0;
            self.powertrain.stalled = true;
            self.powertrain.low_rpm_steps = self.powertrain.low_rpm_steps.max(120);
            self.powertrain.low_rpm_steps_f = self.powertrain.low_rpm_steps_f.max(120.0);
            self.powertrain.starter_active = false;
            self.powertrain.starter_hold_s = 0.0;
        } else if self.powertrain.stalled
            && (!prev_engine_alive || self.powertrain.engine_omega <= 0.0)
        {
            // `A2-O3-5` / `A2-R3-2` / `A2-O4-4`: restoring a live engine via `set_damage` (e.g.
            // Service Park repair) clears prior dead-engine stall latch even when rolling with
            // residual `engine_omega > 0.0`, while syncing `omega_smooth` with `engine_omega`.
            let idle_omega = self.config.engine.idle_rpm * crate::drivetrain::RAD_PER_SEC_PER_RPM;
            self.powertrain.engine_omega = idle_omega;
            self.powertrain.omega_smooth = idle_omega;
            self.powertrain.stalled = false;
            self.powertrain.low_rpm_steps = 0;
            self.powertrain.low_rpm_steps_f = 0.0;
            self.powertrain.starter_active = false;
            self.powertrain.starter_hold_s = 0.0;
        }
        for c in 0..4 {
            if damage.cylinder_damage[c] <= 0.0 {
                self.powertrain.cyl_gasket_survival[c] = 1.0;
            }
        }
        if damage.radiator_damage <= 0.0 {
            self.powertrain.engine_coolant_mass_kg =
                self.config.engine.thermal.engine_coolant_mass_kg.max(0.5);
            self.powertrain.radiator_coolant_mass_kg =
                self.config.engine.thermal.radiator_coolant_mass_kg.max(0.5);
        }
        for i in 0..4 {
            self.state.wheels[i].damper_fade = damage.damper_fade[i];
        }
        self.state.engine_rpm =
            self.powertrain.engine_omega * crate::drivetrain::RPM_PER_RAD_PER_SEC;
        self.state.water_intake_load = self.powertrain.water_intake_load;
        self.state.stalled = self.powertrain.stalled;
        self.state.starter_active = self.powertrain.starter_active;
        self.state.is_mechanically_drivable = self.is_mechanically_drivable();
        self.sync_trans_pinion_teeth();
    }

    /// Exact retail `CEngine::IsRunning` (`rbr_sse_non4gb:0x0050e980`: `omega > 40.0 rad/s`, ~382 RPM).
    ///
    /// Provenance: rbr_sse_non4gb:0x0050e980
    #[must_use]
    pub fn is_engine_running(&self) -> bool {
        self.powertrain.engine_omega > 40.0
    }

    /// Exact retail `CEngine::IsAlive` (`rbr_sse_non4gb:0x0050ecf0` + NGP `data_patch` at
    /// `0x0050ecfe -> 0.375 * idle_omega`, `A2-O4-4`):
    /// `omega_smooth > thresh || (oil_pump_health >= 0.10 && oil_level >= 0.10 && blown_cyls < 3)`
    /// (gated on `engine_alive`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0050ecf0, ngp_dll:0x1004b9d0
    #[must_use]
    pub fn is_engine_alive(&self) -> bool {
        let dmg = &self.state.damage;
        if !dmg.engine_alive {
            return false;
        }
        let omega_thresh = crate::drivetrain::engine_alive_omega_thresh(&self.config);
        let blown_cyls = dmg.cylinder_damage.iter().filter(|&&d| d > 0.70).count();
        self.powertrain.omega_smooth > omega_thresh
            || (dmg.oil_pump_health >= 0.10 && dmg.oil_level >= 0.10 && blown_cyls < 3)
    }

    /// Exact retail `CDrive::IsDrivable` (`rbr_sse_non4gb:0x00504840`, NGP `exe_ref` `0x100496e0`):
    /// - At least one forward gear (`2..num_gears`) has `gear_health > 0.20`
    /// - `gear_actuator_intact == true`
    /// - `is_engine_running() || (battery_health >= 0.50 && starter_intact)`
    /// - `clutch_health >= 0.20`
    ///
    /// Provenance: rbr_sse_non4gb:0x00504840, ngp_dll:0x100496e0
    #[must_use]
    pub fn is_drive_drivable(&self) -> bool {
        let dmg = &self.state.damage;
        let num_gears = self
            .config
            .drive
            .gear_ratios
            .len()
            .min(dmg.gear_health.len());
        let has_forward_gear = (2..num_gears).any(|g| dmg.gear_health[g] > 0.20);
        let engine_or_crank =
            self.is_engine_running() || (dmg.battery_health >= 0.50 && dmg.starter_intact);
        has_forward_gear && dmg.gear_actuator_intact && engine_or_crank && dmg.clutch_health >= 0.20
    }

    /// Composite retail mechanical drivability check evaluated inside
    /// `CCar::CheckRetirementAndCallForHelp` (`rbr_sse_non4gb:0x004e9bc6`):
    /// `CCarDamageHandler::IsCarDrivable && CDrive::IsDrivable && CEngine::IsAlive`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e9af0, rbr_sse_non4gb:0x004ec0d0, rbr_sse_non4gb:0x00504840, rbr_sse_non4gb:0x0050ecf0
    #[must_use]
    pub fn is_mechanically_drivable(&self) -> bool {
        self.state.damage.is_car_drivable() && self.is_drive_drivable() && self.is_engine_alive()
    }

    /// Current 1-DOF hinged panel angles `(DoorLeft, DoorRight, Bonnet, Exhaust)` in radians
    /// (`rbr_sse_non4gb:0x0051f950`).
    #[must_use]
    pub const fn hinged_angles_rad(&self) -> [f32; 4] {
        self.hinged_angle_rad
    }

    /// Set of knocked-down trackside / BTB prop IDs for hiding static scene meshes once dynamic
    /// bodies have spawned.
    #[must_use]
    pub fn knocked_props(&self) -> &BTreeSet<u32> {
        &self.knocked_props
    }

    /// Sets the incoming rally stage baseline damage snapshot AND applies it live, so full stage
    /// restarts ([`Self::reset`]) restore the incoming campaign baseline rather than repairing the
    /// car to pristine or keeping crash damage from the aborted attempt.
    pub fn set_stage_start_damage(&mut self, damage: VehicleDamageState) {
        self.set_damage(damage);
        self.stage_start_damage = self.state.damage;
    }

    /// Updates the active damage difficulty tier (`Off` / `Safe` / `Reduced` / `Realistic`) on
    /// both live `state.damage` and `stage_start_damage` so full stage restarts (`reset`) preserve
    /// the session's configured damage rules (`BN-1`).
    pub fn set_damage_difficulty(&mut self, difficulty: crate::damage_graph::DamageDifficulty) {
        let tier = difficulty as u8;
        self.state.damage.damage_difficulty = tier;
        self.stage_start_damage.damage_difficulty = tier;
    }

    /// Sets the `[NGP] headGasketDurability` divisor (`NGP.dll!0x100e73a0`, `>= 1.0`, unclamped).
    pub fn set_head_gasket_durability(&mut self, durability: f32) {
        if durability.is_finite() {
            self.config.engine.head_gasket_durability = durability.max(1.0);
        }
    }

    /// Returns the stage-start baseline mechanical & body damage snapshot (captured for
    /// deterministic `.rpl` v8 `HGMD` export and stage restarts).
    #[must_use]
    pub const fn stage_start_damage(&self) -> VehicleDamageState {
        self.stage_start_damage
    }

    /// Snapshots the live vehicle mechanical & body damage state for rally persistence.
    #[must_use]
    pub const fn damage(&self) -> VehicleDamageState {
        self.state.damage
    }

    /// Returns the live 4-wheel × 8-sector tyre tread wear matrix (`[0.0, 1.0]`).
    #[must_use]
    pub fn tyre_sector_wear(&self) -> [[f32; 8]; 4] {
        std::array::from_fn(|i| self.tyre_states[i].sector_wear)
    }

    /// Car-wide brake wear counter limit (`RBR!0x00503f60`, typically `1.5e9`).
    #[inline]
    fn brake_wear_limit(&self) -> f32 {
        let lim = self.config.drive.brake_fade.wear_limit;
        if lim.is_finite() && lim > 1.0 {
            lim
        } else {
            1.5e9
        }
    }

    /// Returns the live 4-wheel normalized brake pad/disc cumulative wear in `[0.0, 1.0]`
    /// (normalizing raw retail `RBR!0x00503f60` counter units `0.0..wear_limit`).
    #[must_use]
    pub fn brake_wear(&self) -> [f32; 4] {
        let lim = self.brake_wear_limit();
        std::array::from_fn(|i| {
            let raw = self.powertrain.brake_wear[i];
            if raw.is_finite() {
                (raw / lim).clamp(0.0, 1.0)
            } else {
                0.0
            }
        })
    }

    /// Snapshots both live 4×8 tyre sector wear and normalized `[0.0, 1.0]` 4-wheel brake wear
    /// for cross-stage rally persistence (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    #[must_use]
    pub fn stage_wear(&self) -> StageWearState {
        StageWearState {
            tyre_sector_wear: self.tyre_sector_wear(),
            brake_wear: self.brake_wear(),
        }
        .sanitized()
    }

    /// Applies sanitized 4-wheel × 8-sector tyre tread wear to live tyre & telemetry state.
    pub fn set_tyre_sector_wear(&mut self, wear: [[f32; 8]; 4]) {
        let clean = StageWearState {
            tyre_sector_wear: wear,
            brake_wear: [0.0; 4],
        }
        .sanitized()
        .tyre_sector_wear;
        for (i, &sectors) in clean.iter().enumerate() {
            self.tyre_states[i].sector_wear = sectors;
            self.state.wheels[i].tyre_sector_wear = sectors;
        }
    }

    /// Applies sanitized normalized `[0.0, 1.0]` 4-wheel brake wear to live powertrain & telemetry
    /// state by scaling into raw retail `RBR!0x00503f60` counter units (`0.0..wear_limit`).
    pub fn set_brake_wear(&mut self, wear: [f32; 4]) {
        let clean = StageWearState {
            tyre_sector_wear: [[0.0; 8]; 4],
            brake_wear: wear,
        }
        .sanitized()
        .brake_wear;
        let lim = self.brake_wear_limit();
        for (i, &w01) in clean.iter().enumerate() {
            let raw = w01 * lim;
            self.powertrain.brake_wear[i] = raw;
            self.state.wheels[i].brake_wear = raw;
        }
    }

    /// Sets the incoming rally stage baseline tyre & brake wear snapshot AND applies it live, so
    /// full stage restarts ([`Self::reset`]) restore incoming campaign wear instead of granting
    /// brand-new tyres/brakes (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    pub fn set_stage_start_wear(&mut self, wear: StageWearState) {
        let clean = wear.sanitized();
        self.stage_start_wear = clean;
        self.set_tyre_sector_wear(clean.tyre_sector_wear);
        self.set_brake_wear(clean.brake_wear);
    }

    /// Returns the stage-start baseline tyre & brake wear snapshot.
    #[must_use]
    pub const fn stage_start_wear(&self) -> StageWearState {
        self.stage_start_wear
    }

    /// Toggles windshield wipers on/off (`RBR!0x005f4840`, `RBR!0x004ad490`).
    pub fn toggle_wipers(&mut self) {
        self.set_wipers(!self.wiper_active);
    }

    /// Explicitly turns windshield wipers on or off; when turned off mid-sweep they park smoothly.
    pub fn set_wipers(&mut self, active: bool) {
        if active && !self.wiper_active && self.wiper_phase <= 1e-3 {
            self.wiper_moving_up = true;
            self.wiper_stroke_event = Some(true);
        }
        self.wiper_active = active;
        self.state.wiper_active = active;
    }

    /// Consumes the latest wiper direction-flip stroke (`Some(true)` = upstroke, `Some(false)` = downstroke)
    /// for triggering `CAR::WIPER` motor & blade swish SFX (`RBR!0x004ad490`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490, rbr_sse_non4gb:0x005f4840
    pub fn take_wiper_stroke(&mut self) -> Option<bool> {
        self.wiper_stroke_event.take()
    }

    /// Returns the immutable stage start spawn pose `(position_phys, forward_phys)`.
    #[must_use]
    pub const fn spawn_pose_phys(&self) -> (Vec3, Vec3) {
        (self.spawn_pos_phys, self.spawn_fwd_phys)
    }

    /// Captures a leak-free, deterministic snapshot of all mutable physics state
    /// for Quick Rewind and Practice Checkpoints.
    #[must_use]
    pub fn capture_snapshot(&self) -> VehicleSnapshot {
        VehicleSnapshot {
            tyre_states: self.tyre_states,
            strut_travel: self.strut_travel,
            strut_vel: self.strut_vel,
            powertrain: self.powertrain,
            state: self.state.clone(),
            ffb_torque_filtered: self.ffb_torque_filtered,
            smoothed_steer: self.smoothed_steer,
            auto_shift_hold_s: self.auto_shift_hold_s,
            auto_neutral_timer_s: self.auto_neutral_timer_s,
            auto_reverse_pedal_swap: self.auto_reverse_pedal_swap,
            accum_dt: self.accum_dt,
            knocked_props: self.knocked_props.clone(),
            dynamic_props: self.dynamic_props.clone(),
            next_dynamic_prop_id: self.next_dynamic_prop_id,
            headlights_on: self.headlights_on,
            wiper_active: self.wiper_active,
            wiper_phase: self.wiper_phase,
            wiper_moving_up: self.wiper_moving_up,
            spare_wheels_remaining: self.spare_wheels_remaining,
            hinged_angle_rad: self.hinged_angle_rad,
            hinged_vel_rads: self.hinged_vel_rads,
            hinged_spring_pos: self.hinged_spring_pos,
            passenger_gforce: self.passenger_gforce,
            panel_loosen_cooldown_s: self.panel_loosen_cooldown_s,
        }
    }

    /// Updates H-shifter clutch-bite engagement mode & threshold in-place without resetting
    /// physics pose, damage, or race time (`RBRControls.dll!0x1002f200..0x1002f80c`).
    pub fn set_clutch_bite(&mut self, mode: ClutchBiteMode, threshold: f32) {
        self.powertrain.clutch_bite_mode = mode;
        self.powertrain.clutch_bite_threshold = if threshold.is_finite() {
            threshold.clamp(0.05, 0.95)
        } else {
            0.50
        };
        if mode == ClutchBiteMode::Normal {
            self.powertrain.reset_clutch_bite_runtime();
            self.state.gear_grinding = false;
            self.state.gear_grind_intensity = 0.0;
            self.state.gear_grind_pitch = 0.0;
        }
    }

    /// Restores all mutable physics state from `snap`, preserving live user preferences
    /// (`ffb_settings`, `clutch_bite_mode`, `road_wetness`, `ambient_temp_offset_k`), clearing
    /// any queued wiper-stroke audio edge, and defensively clamping gear indices to the active setup.
    pub fn restore_snapshot(&mut self, snap: &VehicleSnapshot) {
        let live_cb_mode = self.powertrain.clutch_bite_mode;
        let live_cb_thresh = self.powertrain.clutch_bite_threshold;
        let live_neutral_lock = self.powertrain.neutral_lock;
        let live_gear_protection = self.powertrain.gear_protection;
        self.tyre_states = snap.tyre_states;
        self.strut_travel = snap.strut_travel;
        self.strut_vel = snap.strut_vel;
        self.powertrain = snap.powertrain;
        self.powertrain.clutch_bite_mode = live_cb_mode;
        self.powertrain.clutch_bite_threshold = live_cb_thresh;
        self.powertrain.neutral_lock = live_neutral_lock;
        self.powertrain.gear_protection = live_gear_protection;
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let prev_in_flight = self.powertrain.current_gear != self.powertrain.target_gear;
        self.powertrain.current_gear = self.powertrain.current_gear.min(max_gear);
        self.powertrain.target_gear = self.powertrain.target_gear.min(max_gear);
        if prev_in_flight && self.powertrain.current_gear == self.powertrain.target_gear {
            self.powertrain.shift_timer_s = 0.0;
            self.powertrain.clutch_slip_dir = 0;
            self.powertrain.gear_sync_dirty = true;
        }
        self.powertrain.reset_clutch_bite_runtime();
        self.powertrain.last_shift_crunched = false;
        self.powertrain.last_crunch_amplitude = 0.0;
        self.powertrain.als_backfire_active = false;
        self.powertrain.als_backfire_intensity = 0.0;
        self.powertrain.cyl_backfire = [false; 4];
        self.state = snap.state.clone();
        self.state.gear_idx = self.powertrain.current_gear;
        // Exact retail `GearList[gear].Pinion` & `FinalDrive.Pinion` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
        self.sync_trans_pinion_teeth();
        self.state.target_gear = self.powertrain.target_gear;
        self.state.gear_engaged = self.powertrain.gear_engaged;
        if !self.powertrain.gear_engaged || self.powertrain.current_gear == 1 {
            self.state.transmitted_clutch_torque_nm = 0.0;
        }
        self.state.cyl_firing = self.powertrain.cyl_stroke_firing;
        self.state.road_wetness = self.road_wetness;
        self.state.last_shift_crunched = false;
        self.state.last_crunch_amplitude = 0.0;
        self.state.als_backfire_active = false;
        self.state.als_backfire_intensity = 0.0;
        self.state.gear_grinding = false;
        self.state.gear_grind_intensity = 0.0;
        self.state.gear_grind_pitch = 0.0;
        self.ffb_torque_filtered = snap.ffb_torque_filtered;
        self.smoothed_steer = snap.smoothed_steer;
        self.auto_shift_hold_s = snap.auto_shift_hold_s;
        self.auto_neutral_timer_s = snap.auto_neutral_timer_s;
        self.auto_reverse_pedal_swap = snap.auto_reverse_pedal_swap;
        self.accum_dt = snap.accum_dt;
        self.knocked_props = snap.knocked_props.clone();
        self.dynamic_props = snap.dynamic_props.clone();
        self.next_dynamic_prop_id = snap.next_dynamic_prop_id;
        self.headlights_on = snap.headlights_on;
        self.wiper_active = snap.wiper_active;
        self.wiper_phase = snap.wiper_phase;
        self.wiper_moving_up = snap.wiper_moving_up;
        self.wiper_stroke_event = None;
        self.spare_wheels_remaining = snap.spare_wheels_remaining;
        self.hinged_angle_rad = snap.hinged_angle_rad;
        self.hinged_vel_rads = snap.hinged_vel_rads;
        self.hinged_spring_pos = snap.hinged_spring_pos;
        self.passenger_gforce = snap.passenger_gforce;
        self.panel_loosen_cooldown_s = snap.panel_loosen_cooldown_s;
    }

    /// Resets the car to the stage start line, snapped flush onto the `.col` terrain surface
    /// and aligned to the local road slope.
    pub fn reset(&mut self, stage: &StageCollision) {
        self.reset_to_pose(stage, self.spawn_pos_phys, self.spawn_fwd_phys, true);
    }

    /// Places the car cleanly onto the `.col` terrain surface at an arbitrary physics Z-up
    /// position & forward heading (used for both stage start reset and Call-for-Help recovery).
    pub fn reset_to_pose(
        &mut self,
        stage: &StageCollision,
        pos_phys: Vec3,
        fwd_phys: Vec3,
        reset_sim_time: bool,
    ) {
        let fwd_xy = Vec3::new(fwd_phys.x, fwd_phys.y, 0.0).normalize_or(Vec3::NEG_Y);
        let mut rot = orientation_from_forward_phys(fwd_xy);

        // Probe terrain right beneath the target position to place car origin flush with road.
        let hit_center = stage.ground_below(pos_phys.x, pos_phys.y, pos_phys.z).or_else(|| {
            stage.raycast_segment(
                Vec3::new(pos_phys.x, pos_phys.y, pos_phys.z + 4.0),
                Vec3::new(pos_phys.x, pos_phys.y, pos_phys.z - 40.0),
            )
        });
        let base_z = hit_center.as_ref().map_or(pos_phys.z, |h| h.position.z);

        // Align initial pitch/roll to the local road normal when it's a drivable slope.
        if let Some(hit) = hit_center
            && hit.normal.z > 0.65
        {
            let up = hit.normal.normalize();
            let back = (-fwd_xy - up * (-fwd_xy).dot(up)).normalize_or(-fwd_xy);
            let left = back.cross(up).normalize_or(Vec3::X);
            let back = up.cross(left).normalize_or(back);
            rot = Quat::from_mat3(&Mat3::from_cols(left, back, up)).normalize();
        }

        // Compute setup-dependent 1G resting car-origin Z offset from the 3D solved strut hubs
        // so custom ride height (`StrutPlatformHeight`, `SpringLength`, `TopMountSlot`) spawns
        // 4 cm above true equilibrium rather than dropping hard or spawning underground.
        let mut resting_origin_z = 0.0f32;
        let mut valid_corners = 0u32;
        for i in 0..4 {
            let w = &self.config.wheels[i];
            let t_lo = w.inner_bump_pos.min(w.outer_droop_pos) - 0.05;
            let t_hi = w.inner_bump_pos.max(w.outer_droop_pos) + 0.02;
            let static_comp = (w.droop_strut_len - (w.top_mount_vf.z - w.static_hub_z_vf))
                .clamp(0.0, w.max_travel);
            let static_travel = (w.outer_droop_pos - static_comp).clamp(t_lo, t_hi);
            let hub_z_1g = if w.strut.valid {
                w.strut.solve(static_travel, 0.0).hub_vf.z
            } else {
                w.top_mount_vf.z
                    - (w.strut_dim_z + w.strut_platform_height + static_travel)
                    + w.strut.hub_point_sf.z
            };
            if hub_z_1g.is_finite() {
                resting_origin_z += w.radius - hub_z_1g;
                valid_corners += 1;
            }
        }
        let spawn_z_offset = if valid_corners > 0 {
            (resting_origin_z / valid_corners as f32).clamp(-0.25, 0.45) + 0.04
        } else {
            0.04
        };
        let car_origin = Vec3::new(pos_phys.x, pos_phys.y, base_z + spawn_z_offset);
        let cog_pos = car_origin + rot * self.config.cog_vf;
        let preserved_time = if reset_sim_time {
            0.0
        } else {
            self.state.sim_time_s
        };
        let preserved_physics_steps = if reset_sim_time {
            0
        } else {
            self.state.physics_steps
        };
        let preserved_broken_props = if reset_sim_time {
            0
        } else {
            self.state.broken_props_count
        };
        let preserved_total_impulse = if reset_sim_time {
            0.0
        } else {
            self.state.total_impact_impulse_ns
        };
        let preserved_car_mud = if reset_sim_time {
            0.0
        } else {
            self.state.car_mud_amount.clamp(0.0, 0.9)
        };
        let preserved_unwrapped_spin: [f32; 4] = if reset_sim_time {
            [0.0; 4]
        } else {
            std::array::from_fn(|i| self.state.wheels[i].unwrapped_spin_angle)
        };
        let mut target_damage = if reset_sim_time {
            self.stage_start_damage
        } else {
            self.state.damage
        };
        target_damage.hydrolocked = false;
        let engine_alive = target_damage.is_engine_alive();

        if reset_sim_time {
            self.panel_loosen_cooldown_s = [0.0; 7];
            self.passenger_gforce = PassengerGForceState::default();
            for i in 0..4 {
                self.hinged_angle_rad[i] = self.config.hinged_bodies[i].default_angle;
                self.hinged_vel_rads[i] = 0.0;
                self.hinged_spring_pos[i] = self.config.hinged_bodies[i].stop_spring.position;
            }
            let preserved_bite_mode = self.powertrain.clutch_bite_mode;
            let preserved_bite_thresh = self.powertrain.clutch_bite_threshold;
            let preserved_neutral_lock = self.powertrain.neutral_lock;
            let preserved_gear_protection = self.powertrain.gear_protection;
            self.powertrain = PowertrainState::new(&self.config);
            for i in 0..4 {
                self.powertrain.brake_wear[i] =
                    self.stage_start_wear.brake_wear[i] * self.brake_wear_limit();
            }
            self.powertrain.clutch_bite_mode = preserved_bite_mode;
            self.powertrain.clutch_bite_threshold = preserved_bite_thresh;
            self.powertrain.neutral_lock = preserved_neutral_lock;
            self.powertrain.gear_protection = preserved_gear_protection;
            self.powertrain.water_intake_load = 0.0;
            if !engine_alive {
                self.powertrain.engine_omega = 0.0;
                self.powertrain.omega_smooth = 0.0;
                self.powertrain.stalled = true;
                self.powertrain.low_rpm_steps = 120;
                self.powertrain.low_rpm_steps_f = 120.0;
            }
            // Clear any pre-reset queued wiper stroke edge and reset mid-sweep blade phase back to
            // park (`0.0`) so `Renderer::clear_effects()` never sees a frame-1 discontinuous sweep
            // jump on stage restart, while preserving the driver's headlight/wiper switch preference.
            self.wiper_stroke_event = None;
            self.wiper_phase = 0.0;
            self.wiper_moving_up = self.wiper_active;
        } else {
            // Call-for-Help / pose-only recovery resets transient kinematics, shift actuator, and
            // turbo boost while preserving persistent brake wear/temps, engine cooling, clutch
            // thermal state, water intake load, and all mechanical/body damage.
            self.powertrain.turbo_spool = 0.0;
            self.powertrain.turbo_rpm = 0.0;
            self.powertrain.boost_bar = 0.0;
            self.powertrain.clutch_slip_dir = 0;
            self.powertrain.clutch_engagement = 1.0;
            // Retail `rbr_car_recover_to_driveline` (`RBR!0x004e6e6c`: `push 1; call 0x506840`,
            // `A2-O6-4`): Call-for-Help recovery places the gearbox in Neutral (`1`), NOT 1st (`2`).
            self.powertrain.current_gear = 1;
            self.powertrain.target_gear = 1;
            self.powertrain.shift_timer_s = 0.0;
            self.powertrain.gear_engaged = true;
            self.powertrain.gear_popped_out = false;
            self.powertrain.gear_popout_rattle_rads = 0.0;
            self.powertrain.torque_cut_timer_s = 0.0;
            self.passenger_gforce = PassengerGForceState::default();
            self.powertrain.auto_clutch_pedal = 1.0;
            self.powertrain.center_diff_lock_nm = 0.0;
            self.powertrain.front_diff_lock_nm = 0.0;
            self.powertrain.rear_diff_lock_nm = 0.0;
            self.powertrain.reset_transient_exhaust_and_stroke_state();
            self.state.cyl_firing = [true; 4];
            self.powertrain.reset_clutch_bite_runtime();
            self.powertrain.last_rejected_gear = None;
            self.powertrain.held_direct_gear = None;
            self.powertrain.queued_reverse_rejected_pending_tick = false;
            self.powertrain.pending_reverse_wear_charged = false;
            self.powertrain.shift_crunch_charged = false;
            self.powertrain.starter_active = false;
            self.powertrain.starter_hold_s = 0.0;
            self.powertrain.last_wheel_reaction_torque_nm = None;
            if engine_alive {
                let idle_omega =
                    self.config.engine.idle_rpm * crate::drivetrain::RAD_PER_SEC_PER_RPM;
                self.powertrain.engine_omega = idle_omega;
                self.powertrain.omega_smooth = idle_omega;
                self.powertrain.stalled = false;
                self.powertrain.low_rpm_steps = 0;
                self.powertrain.low_rpm_steps_f = 0.0;
            } else {
                self.powertrain.engine_omega = 0.0;
                self.powertrain.omega_smooth = 0.0;
                self.powertrain.stalled = true;
                self.powertrain.low_rpm_steps = 120;
                self.powertrain.low_rpm_steps_f = 120.0;
            }
        }
        self.ffb_torque_filtered = 0.0;
        self.smoothed_steer = 0.0;
        self.auto_shift_hold_s = 0.0;
        self.auto_neutral_timer_s = 0.0;
        self.auto_reverse_pedal_swap = false;
        self.accum_dt = 0.0;
        if reset_sim_time {
            self.knocked_props.clear();
            self.dynamic_props.clear();
            self.next_dynamic_prop_id = 1;
            self.spare_wheels_remaining = 2;
            for (i, ts) in self.tyre_states.iter_mut().enumerate() {
                *ts = TyreDynamicState::new(self.wheel_tyres[i].optimal_temp_k);
                ts.rim_radius_m = self.wheel_tyres[i].rim_radius;
                ts.sector_wear = self.stage_start_wear.tyre_sector_wear[i];
            }
        } else {
            // Call-for-Help / pose-only recovery resets transient carcass contact deflection
            // while preserving tyre puncture, wear, and thermal state.
            for ts in &mut self.tyre_states {
                ts.reset_contact();
            }
        }
        let any_puncture = self
            .tyre_states
            .iter()
            .any(|t| t.puncture_state != TyrePunctureState::Intact);
        for i in 0..4 {
            let w = &self.config.wheels[i];
            let t_lo = w.inner_bump_pos.min(w.outer_droop_pos) - 0.05;
            let t_hi = w.inner_bump_pos.max(w.outer_droop_pos) + 0.02;
            let static_comp =
                (w.droop_strut_len - (w.top_mount_vf.z - w.static_hub_z_vf)).clamp(0.0, w.max_travel);
            self.strut_travel[i] = (w.outer_droop_pos - static_comp).clamp(t_lo, t_hi);
            self.strut_vel[i] = 0.0;
        }
        self.state = VehicleState {
            cog_pos_phys: cog_pos,
            car_origin_phys: car_origin,
            orientation_phys: rot,
            engine_rpm: self.powertrain.engine_omega * crate::drivetrain::RPM_PER_RAD_PER_SEC,
            turbo_spool: self.powertrain.turbo_spool,
            turbo_rpm: self.powertrain.turbo_rpm,
            boost_bar: self.powertrain.boost_bar,
            has_turbo: self.config.engine.is_turbo,
            intake_pressure_pa: self.powertrain.intake_chamber.pressure,
            clutch_engagement: self.powertrain.clutch_engagement,
            gear_idx: self.powertrain.current_gear,
            target_gear: self.powertrain.target_gear,
            gear_engaged: self.powertrain.gear_engaged,
            gear_popout_rattle_rads: 0.0,
            engine_temp_k: self.powertrain.engine_temp_k,
            engine_coolant_temp_k: self.powertrain.engine_coolant_temp_k,
            radiator_coolant_temp_k: self.powertrain.radiator_coolant_temp_k,
            oil_level: target_damage.oil_level,
            oil_pressure_pa: self.powertrain.oil_pressure_pa,
            stalled: self.powertrain.stalled,
            spare_wheels_remaining: self.spare_wheels_remaining,
            any_puncture,
            clutch_temp_k: self.powertrain.clutch_temp_k,
            clutch_thermal_fade: self.powertrain.clutch_thermal_fade,
            gearbox_health: target_damage.gearbox_health,
            water_intake_load: 0.0,
            hydrolocked: false,
            starter_active: self.powertrain.starter_active,
            last_shift_crunched: false,
            last_crunch_amplitude: 0.0,
            als_backfire_active: false,
            als_backfire_intensity: 0.0,
            engine_rpm_limit: self.config.engine.rpm_limit,
            gear_grinding: false,
            gear_grind_intensity: 0.0,
            gear_grind_pitch: 0.0,
            road_wetness: self.road_wetness,
            car_mud_amount: preserved_car_mud,
            total_impact_impulse_ns: preserved_total_impulse,
            broken_props_count: preserved_broken_props,
            damage: target_damage,
            is_mechanically_drivable: true,
            wheels_grounded_count: 4,
            headlights_on: self.headlights_on,
            wiper_active: self.wiper_active,
            wiper_angle_rad: 0.5 * (1.0 - self.wiper_phase.cos()) * 1.10,
            wiper_moving_up: self.wiper_moving_up,
            sim_time_s: preserved_time,
            physics_steps: preserved_physics_steps,
            wheels: std::array::from_fn(|i| {
                let w = &self.config.wheels[i];
                let ts = &self.tyre_states[i];
                let static_comp =
                    (w.droop_strut_len - (w.top_mount_vf.z - w.static_hub_z_vf)).clamp(0.0, w.max_travel);
                WheelState {
                    compression: static_comp,
                    unwrapped_spin_angle: preserved_unwrapped_spin[i],
                    damper_fade: target_damage.damper_fade[i],
                    brake_surf_temp_k: self.powertrain.brake_surf_temp_k[i],
                    brake_core_temp_k: self.powertrain.brake_core_temp_k[i],
                    brake_wear: self.powertrain.brake_wear[i],
                    brake_cof_live: self.powertrain.brake_cof_live[i],
                    tyre_pressure_pa: ts.live_pressure_pa(w.tyre_pressure_pa),
                    puncture_state: ts.puncture_state,
                    inflation_ratio: ts.inflation_ratio(w.tyre_pressure_pa),
                    effective_radius_m: ts.effective_radius(w.radius, w.tyre_pressure_pa),
                    tyre_surface_temp_k: ts.surface_temp_k,
                    tyre_tread_temp_k: ts.tread_temp_k,
                    tyre_carcass_temp_k: ts.carcass_temp_k,
                    tyre_current_sector: ts.current_sector,
                    tyre_sector_temps_k: ts.sector_temps_k,
                    tyre_sector_wear: ts.sector_wear,
                    ..WheelState::default()
                }
            }),
            ..VehicleState::default()
        };
        self.state.is_mechanically_drivable = self.is_mechanically_drivable();
        self.sync_trans_pinion_teeth();
    }

    /// Synchronizes `state.trans_gear_pinion_teeth` and `state.trans_final_drive_pinion_teeth`
    /// from `config.drive.gear_table` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
    fn sync_trans_pinion_teeth(&mut self) {
        self.state.trans_gear_pinion_teeth = if self.powertrain.current_gear == 1 {
            0
        } else {
            let slot = self
                .config
                .drive
                .gear_ids
                .get(self.powertrain.current_gear)
                .copied()
                .map(|id| id as usize);
            slot.and_then(|s| self.config.drive.gear_table.get(s))
                .and_then(|&(p, _)| (p.is_finite() && p >= 0.0).then_some(p.round() as u32))
                .unwrap_or_else(|| {
                    [14u32, 0, 13, 16, 19, 22, 24, 26]
                        .get(self.powertrain.current_gear)
                        .copied()
                        .unwrap_or(16)
                })
        };
        self.state.trans_final_drive_pinion_teeth = self
            .config
            .drive
            .gear_table
            .get(self.config.drive.final_drive_id as usize)
            .and_then(|&(p, _)| (p.is_finite() && p > 0.0).then_some(p.round() as u32))
            .unwrap_or(9);
    }

    /// Requests a manual upshift via RBR's dog-box shift actuator (clamped to top gear).
    pub fn shift_up(&mut self) {
        if !self.state.damage.gear_actuator_intact {
            return;
        }
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let base = self.powertrain.target_gear;
        if base < max_gear {
            self.powertrain.request_shift(base + 1);
            self.state.target_gear = self.powertrain.target_gear;
            self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
            // `RBR!0x00537b22..0x00537b4d`: manual shift updates `[state+0x58]` reverse pedal swap.
            self.auto_reverse_pedal_swap = self.powertrain.target_gear == 0;
            self.state.shift_cooldown_s =
                (self.config.drive.gear_disengage_time_s + self.config.drive.gear_engage_time_s)
                    .max(self.config.drive.shift_latency_s);
        }
    }

    /// Requests a manual downshift via RBR's dog-box shift actuator (down to Reverse = `0`,
    /// subject to the shared forward-speed reverse lockout in [`PowertrainState::admit_gear_request`],
    /// `neutral_lock`, and `gear_protection`).
    pub fn shift_down(&mut self) {
        if !self.state.damage.gear_actuator_intact {
            return;
        }
        // Exact retail `SGearSettings::gear_protection` (`RBR!0x00537ab7 -> 0x00536fe0..0x0053709e`,
        // `A2-O3-4` / `A2-R3-1`): applies ONLY to sequential `ShiftDown` (never `DirectGear`),
        // checking `current_gear > 2` and `engine_omega * 9.549296 * (ratio[cur - 1] / ratio[cur]) > rpm_limit`.
        if self.powertrain.gear_protection && self.powertrain.current_gear > 2 {
            let cur_ratio = self
                .config
                .drive
                .gear_ratios
                .get(self.powertrain.current_gear)
                .copied()
                .unwrap_or(0.0);
            let prev_ratio = self
                .config
                .drive
                .gear_ratios
                .get(self.powertrain.current_gear - 1)
                .copied()
                .unwrap_or(0.0);
            if cur_ratio.abs() > 1e-6 {
                let predicted_rpm = self.powertrain.engine_omega
                    * crate::drivetrain::RPM_PER_RAD_PER_SEC
                    * (prev_ratio / cur_ratio);
                if predicted_rpm > self.config.engine.rpm_limit {
                    return;
                }
            }
        }
        // Exact retail `RBR!0x005370a0..0x00537108` (`CS_NEUTRALLOCK`, `A2-O3-4`): blocks downshift
        // out of 1st gear (`current_gear == 2`) whenever `|speed| > 2.7777779 m/s` (`10.0 km/h`).
        if self.powertrain.neutral_lock
            && self.powertrain.current_gear == 2
            && self.state.forward_speed_mps.abs() > 2.777_778
        {
            return;
        }
        let base = self.powertrain.target_gear;
        if base > 0 {
            self.select_gear(base - 1);
        }
    }

    /// Direct H-shifter gear selection (`0`=R, `1`=N, `2`=1st..top gear; `RBR!0x00537a80` -> `0x00506840`).
    ///
    /// Routes through [`PowertrainState::admit_gear_request`] so queued keyboard/replay gear requests
    /// enforce the exact same forward-speed Reverse lockout and shift-cancellation rules as held
    /// `CarInputs::direct_gear`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00537a80
    pub fn select_gear(&mut self, gear_idx: usize) {
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let target = gear_idx.min(max_gear);
        let omega_front = 0.5
            * (self.state.wheels[0].angular_velocity + self.state.wheels[1].angular_velocity);
        let omega_rear = 0.5
            * (self.state.wheels[2].angular_velocity + self.state.wheels[3].angular_velocity);
        let omega_driven = match self.config.drive.drivetrain {
            crate::car_config::DrivetrainType::Fwd => omega_front,
            crate::car_config::DrivetrainType::Rwd => omega_rear,
            crate::car_config::DrivetrainType::Awd => 0.5 * (omega_front + omega_rear),
        };
        let prev_target = self.powertrain.target_gear;
        let was_popped_out = self.powertrain.gear_popped_out;
        let admitted = self.powertrain.admit_gear_request(
            &self.config,
            &mut self.state.damage,
            target,
            self.state.forward_speed_mps,
            omega_driven,
            0.0,
            true,
            false,
        );
        self.state.gear_idx = self.powertrain.current_gear;
        // Exact retail `GearList[gear].Pinion` & `FinalDrive.Pinion` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
        self.sync_trans_pinion_teeth();
        self.state.target_gear = self.powertrain.target_gear;
        self.state.gear_engaged = self.powertrain.gear_engaged;
        if !self.powertrain.gear_engaged || self.powertrain.current_gear == 1 {
            self.state.transmitted_clutch_torque_nm = 0.0;
        }
        self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
        self.state.gearbox_health = self.state.damage.gearbox_health;
        self.state.last_shift_crunched = self.powertrain.last_shift_crunched;
        self.state.last_crunch_amplitude = self.powertrain.last_crunch_amplitude;
        self.state.als_backfire_active = self.powertrain.als_backfire_active;
        self.state.als_backfire_intensity = self.powertrain.als_backfire_intensity;
        self.state.engine_rpm_limit = self.config.engine.rpm_limit;
        self.state.gear_grinding = self.powertrain.gear_grinding;
        self.state.gear_grind_intensity = self.powertrain.gear_grind_intensity;
        self.state.gear_grind_pitch = self.powertrain.gear_grind_pitch;
        if admitted && (self.powertrain.target_gear != prev_target || was_popped_out) {
            // `RBR!0x00537b22..0x00537b4d`: sync `[state+0x58]` reverse pedal swap on target change.
            self.auto_reverse_pedal_swap = self.powertrain.target_gear == 0;
            self.state.shift_cooldown_s =
                (self.config.drive.gear_disengage_time_s + self.config.drive.gear_engage_time_s)
                    .max(self.config.drive.shift_latency_s);
        }
    }

    /// Observes the current input sample's H-shifter gate release or move off Reverse
    /// (`direct_gear != Some(0)`) BEFORE same-sample sequential shift requests (`shift_up` /
    /// `shift_down`) run, so a gate released on the current sample does not suppress a fresh
    /// same-sample sequential Reverse lockout charge.
    ///
    /// Dispatch note: `RBR!0x00537a80` verifies flag dispatch order (sequential downshift is
    /// checked before the direct-gear branch); this pre-dispatch release latch is Rust replay
    /// bookkeeping rather than a separate retail routine.
    pub fn observe_direct_gear_release(&mut self, direct_gear: Option<usize>) {
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let cur_held = direct_gear.map(|g| g.min(max_gear));
        if cur_held != Some(0) {
            self.powertrain.last_rejected_gear = None;
            if cur_held.is_none() || self.powertrain.held_direct_gear == Some(0) {
                self.powertrain.held_direct_gear = None;
            }
        }
    }

    /// Applies one input-cadence held H-shifter gate sample (`Some(gear_idx)` when
    /// `RPL_FLAG_DIRECT_GEAR` is active, `None` when released) using the exact same
    /// [`PowertrainState::admit_gear_request`] (`held_gate = true`) and `last_rejected_gear` /
    /// `queued_reverse_rejected_pending_tick` boundary-clearing rules as [`step_powertrain`].
    ///
    /// Returns `true` strictly when `Some(gear_idx)` was admitted and changed `target_gear` to the
    /// requested (clamped) gear — returning `false` for redundant holds, gate releases, and vetoed
    /// Reverse shifts (which drop `target_gear` to Neutral).
    ///
    /// Provenance: rbr_sse_non4gb:0x00537a80
    pub fn apply_direct_gear_gate(&mut self, direct_gear: Option<usize>) -> bool {
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let cur_held = direct_gear.map(|g| g.min(max_gear));
        let Some(target) = cur_held else {
            self.powertrain.held_direct_gear = None;
            self.powertrain.last_rejected_gear = None;
            self.powertrain.queued_reverse_rejected_pending_tick = false;
            return false;
        };
        let omega_front = 0.5
            * (self.state.wheels[0].angular_velocity + self.state.wheels[1].angular_velocity);
        let omega_rear = 0.5
            * (self.state.wheels[2].angular_velocity + self.state.wheels[3].angular_velocity);
        let omega_driven = match self.config.drive.drivetrain {
            crate::car_config::DrivetrainType::Fwd => omega_front,
            crate::car_config::DrivetrainType::Rwd => omega_rear,
            crate::car_config::DrivetrainType::Awd => 0.5 * (omega_front + omega_rear),
        };
        let prev_target = self.powertrain.target_gear;
        let admitted = self.powertrain.admit_gear_request(
            &self.config,
            &mut self.state.damage,
            target,
            self.state.forward_speed_mps,
            omega_driven,
            0.0,
            true,
            true,
        );
        self.state.gear_idx = self.powertrain.current_gear;
        // Exact retail `GearList[gear].Pinion` & `FinalDrive.Pinion` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
        self.sync_trans_pinion_teeth();
        self.state.target_gear = self.powertrain.target_gear;
        self.state.gear_engaged = self.powertrain.gear_engaged;
        if !self.powertrain.gear_engaged || self.powertrain.current_gear == 1 {
            self.state.transmitted_clutch_torque_nm = 0.0;
        }
        self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
        self.state.gearbox_health = self.state.damage.gearbox_health;
        self.state.last_shift_crunched = self.powertrain.last_shift_crunched;
        self.state.last_crunch_amplitude = self.powertrain.last_crunch_amplitude;
        self.state.als_backfire_active = self.powertrain.als_backfire_active;
        self.state.als_backfire_intensity = self.powertrain.als_backfire_intensity;
        self.state.engine_rpm_limit = self.config.engine.rpm_limit;
        self.state.gear_grinding = self.powertrain.gear_grinding;
        self.state.gear_grind_intensity = self.powertrain.gear_grind_intensity;
        self.state.gear_grind_pitch = self.powertrain.gear_grind_pitch;
        if admitted && self.powertrain.target_gear != prev_target {
            self.auto_reverse_pedal_swap = self.powertrain.target_gear == 0;
            self.state.shift_cooldown_s =
                (self.config.drive.gear_disengage_time_s + self.config.drive.gear_engage_time_s)
                    .max(self.config.drive.shift_latency_s);
            return true;
        }
        false
    }

    /// Executes exactly ONE fixed 300 Hz physics substep (`FIXED_DT = 1/300 s`), bypassing
    /// variable frame-time accumulation for bit-exact deterministic `.rpl` replay simulation.
    pub fn step_fixed_once(&mut self, stage: &StageCollision, inputs: CarInputs) {
        self.step_fixed(stage, inputs, FIXED_DT);
    }

    /// Advances simulation by `frame_dt` seconds using fixed 300 Hz substeps.
    /// Non-finite or non-positive `frame_dt` values are rejected without mutating `accum_dt`.
    pub fn update(&mut self, stage: &StageCollision, inputs: CarInputs, frame_dt: f32) {
        if !frame_dt.is_finite() || frame_dt <= 0.0 {
            return;
        }
        let clamped_dt = frame_dt.clamp(0.0, 0.05);
        self.accum_dt += clamped_dt;
        let mut steps = 0usize;
        let mut frame_peak_impulse = 0.0f32;
        let mut frame_contacts = 0u32;
        let mut frame_brake_wall = false;
        let mut frame_soft_brake_wall = false;
        let mut frame_brake_wall_respawn = false;
        let mut frame_spectator = false;
        let mut frame_shift_crunched = false;
        let mut frame_crunch_amplitude = 0.0f32;
        let mut frame_als_backfire = false;
        let mut frame_als_backfire_intensity = 0.0f32;
        let mut frame_gear_grinding = false;
        let mut frame_grind_intensity = 0.0f32;
        let mut frame_grind_pitch = 0.0f32;
        let mut frame_popout_rattle_rads = 0.0f32;
        while self.accum_dt >= FIXED_DT && steps < 20 {
            self.step_fixed(stage, inputs, FIXED_DT);
            frame_peak_impulse = frame_peak_impulse.max(self.state.last_impact_impulse_ns);
            frame_contacts = frame_contacts.max(self.state.body_contact_count);
            frame_brake_wall |= self.state.brake_wall_active;
            frame_soft_brake_wall |= self.state.soft_brake_wall_hit;
            frame_brake_wall_respawn |= self.state.brake_wall_respawn_hit;
            frame_spectator |= self.state.spectator_zone_hit;
            frame_shift_crunched |= self.state.last_shift_crunched;
            frame_crunch_amplitude = frame_crunch_amplitude.max(self.state.last_crunch_amplitude);
            frame_als_backfire |= self.state.als_backfire_active;
            frame_als_backfire_intensity =
                frame_als_backfire_intensity.max(self.state.als_backfire_intensity);
            frame_gear_grinding |= self.state.gear_grinding;
            frame_grind_intensity = frame_grind_intensity.max(self.state.gear_grind_intensity);
            if self.state.gear_grind_pitch > 0.0 {
                frame_grind_pitch = self.state.gear_grind_pitch;
            }
            frame_popout_rattle_rads =
                frame_popout_rattle_rads.max(self.state.gear_popout_rattle_rads);
            self.accum_dt -= FIXED_DT;
            steps += 1;
        }
        if steps > 0 {
            self.state.last_impact_impulse_ns = frame_peak_impulse;
            self.state.body_contact_count = frame_contacts;
            self.state.brake_wall_active = frame_brake_wall;
            self.state.soft_brake_wall_hit = frame_soft_brake_wall;
            self.state.brake_wall_respawn_hit = frame_brake_wall_respawn;
            self.state.spectator_zone_hit = frame_spectator;
            self.state.last_shift_crunched = frame_shift_crunched;
            self.state.last_crunch_amplitude = frame_crunch_amplitude;
            self.state.als_backfire_active = frame_als_backfire;
            self.state.als_backfire_intensity = frame_als_backfire_intensity;
            self.state.gear_grinding = frame_gear_grinding;
            self.state.gear_grind_intensity = frame_grind_intensity;
            self.state.gear_grind_pitch = frame_grind_pitch;
            self.state.gear_popout_rattle_rads = frame_popout_rattle_rads;
        } else {
            self.state.last_impact_impulse_ns = 0.0;
            self.state.last_shift_crunched = false;
            self.state.last_crunch_amplitude = 0.0;
            self.state.als_backfire_active = false;
            self.state.als_backfire_intensity = 0.0;
            self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
        }
    }

    /// Advances simulation by exactly one fixed timestep `dt` (seconds).
    /// Non-finite or non-positive `dt` values are rejected cleanly without mutating state.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e6730, rbr_sse_non4gb:0x00539900, rbr_sse_non4gb:0x004ea720, rbr_sse_non4gb:0x004e9930, rbr_sse_non4gb:0x004ea300, rbr_sse_non4gb:0x004e7dc0, rbr_sse_non4gb:0x004e7ff0, rbr_sse_non4gb:0x0052e090, rbr_sse_non4gb:0x0052dbd0, rbr_sse_non4gb:0x0053dd30, rbr_sse_non4gb:0x0053ab90, rbr_sse_non4gb:0x0053ab00, rbr_sse_non4gb:0x0053ac50, ngp_dll:0x100599d0, ngp_dll:0x10059fe0, ngp_dll:0x100b7f20, ngp_dll:0x100470f0
    pub fn step_fixed(&mut self, stage: &StageCollision, inputs: CarInputs, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let dt = dt.min(0.05);
        let finite_or_zero = |v: f32| if v.is_finite() { v } else { 0.0 };
        let throttle = finite_or_zero(inputs.throttle).clamp(0.0, 1.0);
        let brake = finite_or_zero(inputs.brake).clamp(0.0, 1.0);
        let handbrake = finite_or_zero(inputs.handbrake).clamp(0.0, 1.0);
        let target_steer = finite_or_zero(inputs.steer).clamp(-1.0, 1.0);
        let clutch_in = finite_or_zero(inputs.clutch).clamp(0.0, 1.0);

        // Rate-limited steering rack response matching `RBR!0x004e9930` line 354 (`20.0/s` cap).
        let steer_rate = 20.0f32;
        let delta_steer = (target_steer - self.smoothed_steer).clamp(-steer_rate * dt, steer_rate * dt);
        self.smoothed_steer += delta_steer;
        let rack_scale = self.config.rack_sign_for_left
            * self.config.max_steering_lock
            * self.config.steering_rack_ratio.abs();
        let rack_pos = self.smoothed_steer * rack_scale;
        let rack_vel = (delta_steer / dt) * rack_scale;

        // Shift cooldown timer & retail `CVehicleControlUnit::UpdateAutoGear` (`RBR!0x00537160..0x00537595`,
        // `A2-O4-5`). Note: `auto_shift_hold_s` (`[state+0x2c]`) decrements ONLY inside `update_auto_shift`
        // when `current_gear == target_gear` and no shift fires on the tick (`0x00537198`, `0x0053755f`).
        if self.state.shift_cooldown_s > 0.0 {
            self.state.shift_cooldown_s = (self.state.shift_cooldown_s - dt).max(0.0);
        }
        if inputs.auto_shift && inputs.direct_gear.is_none() && self.state.damage.gear_actuator_intact
        {
            self.update_auto_shift(throttle, brake, dt);
        }
        // Exact `RBR!0x00537f83..0x00537fdb` (`A2-O4-5`): when `auto_shift` is active and
        // `[CVehicleControlUnitState+0x58] != 0` (Reverse or Neutral with `brake > throttle`),
        // swap throttle and brake inputs to engine, brakes, and brake lamps.
        let (eff_throttle, eff_brake) = if inputs.auto_shift && self.auto_reverse_pedal_swap {
            (brake, throttle)
        } else {
            (throttle, brake)
        };
        // Exact `RBR!0x00537eec..0x00537efc` (`A2-O4-5`): enabling `auto_shift` unconditionally
        // forces `auto_clutch = true`.
        let eff_auto_clutch = inputs.auto_shift || !inputs.manual_clutch;

        // Sanitize public rigid-body state & mass/inertia before stepping so zero/NaN/degenerate
        // parameters cannot poison velocities or orientations.
        let safe_mass = if self.config.mass.is_finite() && self.config.mass > 1.0 {
            self.config.mass
        } else {
            1_200.0
        };
        let safe_inertia = Vec3::new(
            if self.config.inertia_diag.x.is_finite() && self.config.inertia_diag.x > 1.0 {
                self.config.inertia_diag.x
            } else {
                1_000.0
            },
            if self.config.inertia_diag.y.is_finite() && self.config.inertia_diag.y > 1.0 {
                self.config.inertia_diag.y
            } else {
                500.0
            },
            if self.config.inertia_diag.z.is_finite() && self.config.inertia_diag.z > 1.0 {
                self.config.inertia_diag.z
            } else {
                1_500.0
            },
        );
        if !self.state.cog_pos_phys.is_finite() {
            self.state.cog_pos_phys = Vec3::ZERO;
        }
        if !self.state.linear_vel_phys.is_finite() {
            self.state.linear_vel_phys = Vec3::ZERO;
        }
        if !self.state.angular_vel_phys.is_finite() {
            self.state.angular_vel_phys = Vec3::ZERO;
        }
        let rot = crate::collision::normalize_quat_or_identity(self.state.orientation_phys);
        self.state.orientation_phys = rot;
        let car_origin = self.state.cog_pos_phys - rot * self.config.cog_vf;
        let body_left = rot * Vec3::X;
        let body_fwd = rot * Vec3::NEG_Y;
        let body_up = rot * Vec3::Z;
        let altitude_m = self.state.cog_pos_phys.z;
        let (isa_temp_k, _pressure_pa, air_density) = isa_atmosphere(altitude_m);
        let ambient_temp_k = (isa_temp_k + self.ambient_temp_offset_k).clamp(243.15, 325.0);
        let speed = self.state.linear_vel_phys.length();

        // 1. Evaluate full NGP 7.5 powertrain, turbo/ALS, dog-box/H-shifter actuator, clutch
        //    thermal/fade/wear, active VCU diffs, brake thermal fade, cooling, and hydrolock.
        let wheel_omegas = [
            self.state.wheels[0].angular_velocity,
            self.state.wheels[1].angular_velocity,
            self.state.wheels[2].angular_velocity,
            self.state.wheels[3].angular_velocity,
        ];
        let drv_out = step_powertrain(
            &self.config,
            &mut self.powertrain,
            &mut self.state.damage,
            PowertrainStepInput {
                wheel_omega: wheel_omegas,
                car_speed_mps: self.state.forward_speed_mps,
                altitude_m,
                ambient_temp_offset_k: self.ambient_temp_offset_k,
                water_depth_m: self.state.water_depth_m,
                throttle: eff_throttle,
                brake: eff_brake,
                handbrake,
                clutch: clutch_in,
                auto_clutch: eff_auto_clutch,
                ignition_starter: inputs.ignition_starter,
                direct_gear: inputs.direct_gear,
                dt,
            },
        );

        // 2. Build damaged strut kinematics once per wheel (`RBR!0x0053ab90`: independent vertical
        //    and lateral top-mount deformation fields, plus `0x0053ab00` hub inclination), clamp
        //    persistent unsprung strut travel (`RBR!0x0053dd30` lines 119-130), and raycast all 4
        //    wheels first so anti-roll bars see paired left/right compressions.
        let damaged_struts: [crate::car_config::StrutKinematicsConfig; 4] =
            std::array::from_fn(|i| {
                let wcfg = &self.config.wheels[i];
                let mut s = wcfg.strut;
                let top_dmg_up = self.state.damage.top_mount_damage[i].clamp(0.0, 1.0);
                let top_dmg_side = self.state.damage.top_mount_damage_side[i].clamp(0.0, 1.0);
                if top_dmg_up > 0.0 || top_dmg_side > 0.0 {
                    s.top_mount_vf += wcfg.top_mount_deform_up_axis_vf
                        * (wcfg.top_mount_max_deform_up * top_dmg_up)
                        + wcfg.top_mount_deform_side_axis_vf
                            * (wcfg.top_mount_max_deform_side * top_dmg_side);
                }
                // Exact `RBR!0x0053b933..0x0053b96e` (`A2-O2-2`): shorten `steer_rod_len` by
                // `0.015 * steering_rod_damage[i]` (`0x73569c`).
                let steer_rod_dmg = self.state.damage.steering_rod_damage[i].clamp(0.0, 1.0);
                if steer_rod_dmg > 0.0 {
                    s.steer_rod_len = (s.steer_rod_len - 0.015 * steer_rod_dmg).max(0.05);
                }
                let hub_dmg = self.state.damage.hub_damage[i].clamp(-1.0, 1.0);
                if hub_dmg.abs() > 0.0 {
                    s.wheel_axis_inclination += hub_dmg * wcfg.axis_inclination_dmg_angle_rad;
                }
                s
            });
        let mut hits: [Option<crate::collision::SurfaceHit>; 4] = [None, None, None, None];
        let mut dist_from_hubs = [0.0f32; 4];
        let mut contact_radii = [0.315f32; 4];
        let mut center_min_rs = [0.20f32; 4];
        let mut rim_bottomed = [false; 4];
        let mut cur_compressions = [0.0f32; 4];
        let eff_radii: [f32; 4] = std::array::from_fn(|i| {
            let wcfg = &self.config.wheels[i];
            let base_r = self.tyre_states[i].effective_radius(wcfg.radius, wcfg.tyre_pressure_pa);
            // Exact `RBR!0x0053594f..0x00535a12` (`A2-O1-4`): worn tread depth reduces ground
            // contact radius `worn_r_outer = carcass_radius + (1 - sector_wear[sec]) * tread_depth`
            // (while rolling circumferential speed `rolling_r_for_tyre` keeps unworn `wcfg.radius`).
            let active_sec = ((self.state.wheels[i]
                .spin_angle
                .rem_euclid(std::f32::consts::TAU)
                / std::f32::consts::TAU)
                * 8.0) as usize
                % 8;
            let tread_d = if self.wheel_tyres[i].tread_depth.is_finite() {
                self.wheel_tyres[i].tread_depth.clamp(0.001, 0.25)
            } else {
                0.01
            };
            let wear = self.tyre_states[i].sector_wear[active_sec].clamp(0.0, 1.0);
            (base_r - wear * tread_d).max(0.08)
        });

        for i in 0..4 {
            let wcfg = &self.config.wheels[i];
            // Exact `NGP.dll!0x10041304` (`D2-R2-2`): NGP shifts `DAT_10185444`/`DAT_10185448`
            // by `(CarcassRadius_NGP + TreadDepth_NGP) - 0.315`, NOT `SidewallHeight + RimRadius`
            // (legacy `RimRadius = 0.24` tarmac / `0.20` gravel has no `_NGP` override and would
            // misplace small-wheel rim floors by up to `+96 mm` on Fiat 126).
            let (center_min_r, shoulder_min_r) = compute_wheel_rim_floor_radii(
                self.wheel_tyres[i].carcass_radius,
                self.wheel_tyres[i].tread_depth,
                self.state.wheels[i].spin_angle,
                self.state.damage.rim_quadrant_damage[i],
                self.state.damage.rim_axial_quadrant_damage[i],
            );
            let r_wheel = if self.wheel_tyres[i].carcass_radius.is_finite()
                && self.wheel_tyres[i].tread_depth.is_finite()
            {
                (self.wheel_tyres[i].carcass_radius + self.wheel_tyres[i].tread_depth)
                    .clamp(0.18, 0.60)
            } else {
                0.315
            };
            let rim_collapsed = (0.15 + (r_wheel - 0.315)).max(0.05);
            let rim_intact = (0.20 + (r_wheel - 0.315)).max(rim_collapsed);
            // Exact `RBR!0x0053d566..0x0053daae` & `NGP!0x100413c7` (`A2-O7-1`): outer tyre radius
            // `eff_radii[i]` is unmodified by rim damage, and the center ray uses `rim_intact`
            // (`DAT_10185448`), NOT `[esi+0xd70]` (`center_min_r`).
            let _ = center_min_r;
            center_min_rs[i] = rim_intact;
            let eff_r = eff_radii[i];
            let t_lo = wcfg.inner_bump_pos.min(wcfg.outer_droop_pos) - 0.05;
            let t_hi = wcfg.inner_bump_pos.max(wcfg.outer_droop_pos) + 0.02;
            if !self.strut_travel[i].is_finite() {
                self.strut_travel[i] = wcfg.outer_droop_pos;
            }
            if !self.strut_vel[i].is_finite() {
                self.strut_vel[i] = 0.0;
            }
            self.strut_travel[i] = self.strut_travel[i].clamp(t_lo, t_hi);
            cur_compressions[i] = wcfg.outer_droop_pos - self.strut_travel[i];

            // Exact `rbr_sse:0x0053b900`, `0x00539180`, `0x005396e0`, `0x0053d460`, `0x0053d520`,
            // `0x00539290`, `NGP!0x1003f640`: solve 3D hub + wheel spin axis, cast 3 parallel rays
            // (`hub ± spin_axis * (tyre_width * 0.5)` and `hub`), apply `NGP!0x1005e920` soil/sine
            // offset + 4-quadrant rim-floor clamp (`DAT_10185444`/`DAT_10185448`), and blend hits.
            let (hub_vf, spin_axis_world) = if damaged_struts[i].valid {
                let p = damaged_struts[i].solve_with_hub_wobble(
                    self.strut_travel[i],
                    rack_pos,
                    self.state.damage.hub_damage[i],
                    self.state.wheels[i].spin_angle,
                );
                (p.hub_vf, (rot * p.wheel_left_vf).normalize_or(body_left))
            } else {
                let hub_z = damaged_struts[i].top_mount_vf.z
                    - (wcfg.strut_dim_z + wcfg.strut_platform_height + self.strut_travel[i])
                    + wcfg.strut.hub_point_sf.z;
                let sa = if wcfg.is_steered {
                    self.smoothed_steer * self.config.max_steer_angle_rad
                } else {
                    0.0
                };
                let (sin_s, cos_s) = sa.sin_cos();
                let wl = (body_left * cos_s - body_fwd * sin_s).normalize_or(body_left);
                (Vec3::new(wcfg.hub_xy_vf[0], wcfg.hub_xy_vf[1], hub_z), wl)
            };
            let hub_world = car_origin + rot * hub_vf;
            let tyre_w = self.wheel_tyres[i]
                .tread_width
                .max(self.wheel_tyres[i].carcass_width)
                .clamp(0.12, 0.44);

            if let Some((hit, d_loose, d_contact_radius, bottomed)) = probe_wheel_three_ray_contact(
                stage,
                hub_world,
                spin_axis_world,
                body_up,
                tyre_w,
                eff_r,
                rim_intact,
                shoulder_min_r,
            ) {
                dist_from_hubs[i] = d_loose;
                contact_radii[i] = d_contact_radius;
                rim_bottomed[i] = bottomed;
                hits[i] = Some(hit);
            }
        }

        // Anti-roll bar force coupling left/right strut compression difference (`RBR!0x004e6730`).
        let arb_front = (cur_compressions[0] - cur_compressions[1]) * self.config.front_arb_stiffness;
        let arb_rear = (cur_compressions[2] - cur_compressions[3]) * self.config.rear_arb_stiffness;
        let arb_forces = [arb_front, -arb_front, arb_rear, -arb_rear];

        // 3. Accumulate gravity + aerodynamic drag + 4-wheel suspension & tyre forces.
        let mut total_force = Vec3::new(0.0, 0.0, safe_mass * self.gravity_z);
        let mut total_torque = Vec3::ZERO;
        // RBR `car + 0xadc` steering rack force accumulated from steered front wheels (`0x0053e7d2`).
        let mut raw_rack_force_n = 0.0f32;
        let mut front_surface_type = SurfaceType::Tarmac;
        let mut front_grounded_count = 0u32;

        // Aerodynamic drag (`RBR!0x004e7dc0` patched at `0x004e7e62 -> NGP!0x1018547c`:
        // `0.5 * (rho / 1.2040719) * Cd * A * v^2`) + NGP front/rear downforce
        // (`NGP.dll!0x100470f0`, applying reverse `-0.5` independently ONLY to positive wings).
        let rho_scale = air_density / NGP_REF_AIR_DENSITY;
        if speed > 0.05 {
            let drag_mag =
                0.5 * rho_scale * self.config.drag_coeff * self.config.front_area * speed * speed;
            let drag_vec = -(self.state.linear_vel_phys / speed) * drag_mag;
            total_force += drag_vec;
            // `RBR!0x004e7dc0`: aero drag acts 5 cm above CoG (`LEVER_ARM = (0, 0, 0.05)`).
            total_torque += (rot * Vec3::new(0.0, 0.0, 0.05)).cross(drag_vec);

            let v_fwd = self.state.linear_vel_phys.dot(body_fwd);
            if v_fwd.abs() > 1e-4 {
                let q = (v_fwd / 41.666_668) * (v_fwd / 41.666_668);
                let front_aero = self
                    .state
                    .damage
                    .aero_front_damage
                    .max(self.state.damage.panel_state(
                        rbr_formats::sgc::SgcDetachablePanelKind::FrontBumper,
                    ));
                let rear_aero = self
                    .state
                    .damage
                    .aero_rear_damage
                    .max(self.state.damage.panel_state(
                        rbr_formats::sgc::SgcDetachablePanelKind::RearWing,
                    ));
                let mut front_coeff = self.config.front_downforce_150kmh
                    * VehicleDamageState::aero_scale(front_aero);
                let mut rear_coeff = self.config.rear_downforce_150kmh
                    * VehicleDamageState::aero_scale(rear_aero);
                if v_fwd < 0.0 {
                    if front_coeff > 0.0 {
                        front_coeff *= -0.5;
                    }
                    if rear_coeff > 0.0 {
                        rear_coeff *= -0.5;
                    }
                }
                let f_df = front_coeff * q * rho_scale;
                let r_df = rear_coeff * q * rho_scale;
                if f_df.abs() > 1e-6 {
                    let f_pos_vf = Vec3::new(
                        0.0,
                        0.5 * (self.config.wheels[0].hub_xy_vf[1]
                            + self.config.wheels[1].hub_xy_vf[1]),
                        self.config.cog_vf.z,
                    );
                    let f_vec = -body_up * f_df;
                    total_force += f_vec;
                    total_torque += (rot * (f_pos_vf - self.config.cog_vf)).cross(f_vec);
                }
                if r_df.abs() > 1e-6 {
                    let r_pos_vf = Vec3::new(
                        0.0,
                        0.5 * (self.config.wheels[2].hub_xy_vf[1]
                            + self.config.wheels[3].hub_xy_vf[1]),
                        self.config.cog_vf.z,
                    );
                    let r_vec = -body_up * r_df;
                    total_force += r_vec;
                    total_torque += (rot * (r_pos_vf - self.config.cog_vf)).cross(r_vec);
                }
            }
        }

        // Exact NGP 7.5 mass-scaled wheel damage & damper impact fade parameters (`NGP!0x100599d0`,
        // `NGP!0x1005e730`, `NGP!0x100b7f20`, `NGP!0x100b8080`): `mass_scale = 0.000714 * car_mass`
        // (unclamped across all valid car masses), scaling damper fade (`27000 * scale`,
        // `5.5555556e-5 / scale`) and lateral axle damage (`28000 * scale` .. `60000 * scale`).
        let wheel_dmg_mass_scale = safe_mass * 0.000_714;
        let damper_fade_thresh_n = 27_000.0 * wheel_dmg_mass_scale;
        let damper_fade_inv_span = 5.555_555_6e-5 / wheel_dmg_mass_scale;
        let axle_dmg_low_n = 28_000.0 * wheel_dmg_mass_scale;
        let axle_dmg_high_n = 60_000.0 * wheel_dmg_mass_scale;
        let axle_dmg_inv_span = 1.0 / (axle_dmg_high_n - axle_dmg_low_n).max(1.0);
        let mut mud_delta = 0.0f32;

        for i in 0..4 {
            let wcfg = &self.config.wheels[i];
            let eff_r = eff_radii[i];
            let rolling_r_for_tyre = if rim_bottomed[i] {
                let hi = wcfg.radius.max(0.05);
                let lo = center_min_rs[i].min(hi);
                contact_radii[i].clamp(lo, hi)
            } else {
                wcfg.radius.max(0.05)
            };
            let t_lo = wcfg.inner_bump_pos.min(wcfg.outer_droop_pos) - 0.05;
            let t_hi = wcfg.inner_bump_pos.max(wcfg.outer_droop_pos) + 0.02;
            // Exact `RBR!0x0053dd79..0x0053dde5`: clamp strut travel at start of tick only.
            let strut_travel_cur = self.strut_travel[i].clamp(t_lo, t_hi);
            self.strut_travel[i] = strut_travel_cur;
            let strut_vel_cur = self.strut_vel[i];
            let hub_dmg = self.state.damage.hub_damage[i].clamp(-1.0, 1.0);
            let pose = damaged_struts[i].solve_with_hub_wobble(
                strut_travel_cur,
                rack_pos,
                hub_dmg,
                self.state.wheels[i].spin_angle,
            );

            let (steer_angle, camber_angle, wheel_fwd_body, wheel_left_body) = if wcfg.strut.valid {
                (
                    pose.steer_angle_rad,
                    pose.camber_rad,
                    rot * pose.wheel_fwd_vf,
                    rot * pose.wheel_left_vf,
                )
            } else {
                let sa = if wcfg.is_steered {
                    self.smoothed_steer * self.config.max_steer_angle_rad
                } else {
                    0.0
                };
                let (sin_s, cos_s) = sa.sin_cos();
                let wf = body_fwd * cos_s + body_left * sin_s;
                let wl = body_left * cos_s - body_fwd * sin_s;
                (sa, hub_dmg * wcfg.axis_inclination_dmg_angle_rad, wf, wl)
            };

            // Evaluate exact `RBR!0x0052e090` spring, bumpstop, and 4-way damper at current unsprung
            // strut state `(strut_travel, strut_vel)`.
            let fade = self.state.damage.damper_fade[i].clamp(0.0, 1.0);
            let se = wcfg.evaluate_suspension(strut_travel_cur, strut_vel_cur, fade);
            let f_spring = se.spring_force_n;
            let helper_active = se.helper_active;
            let f_bumpstop_spring = se.bumpstop_spring_n;
            let f_spring_bump = f_spring + f_bumpstop_spring;
            let c_damp_total = (se.damper_coeff_ns_m + se.bumpstop_damp_coeff_ns_m).max(0.0);
            let inv_m_wheel = 1.0 / wcfg.unsprung_mass.max(5.0);

            // Compute unilateral vertical tyre deflection & contact normal force against terrain
            // directly from the 3D solved hub (`NGP!0x1005e920`, replacing stock `0x0053d230`).
            let strut_axis_world = if wcfg.strut.valid {
                (rot * pose.strut_axis_vf).normalize_or(body_up)
            } else {
                body_up
            };
            let hub_vf = if damaged_struts[i].valid {
                pose.hub_vf
            } else {
                let hub_z = damaged_struts[i].top_mount_vf.z
                    - (wcfg.strut_dim_z + wcfg.strut_platform_height + strut_travel_cur)
                    + wcfg.strut.hub_point_sf.z;
                Vec3::new(wcfg.hub_xy_vf[0], wcfg.hub_xy_vf[1], hub_z)
            };
            let hub_world = car_origin + rot * hub_vf;
            let contact_opt = hits[i].as_ref().and_then(|hit| {
                // `probe_wheel_three_ray_contact` already evaluated `NGP!0x1005e920` soil/sine
                // offset and 4-quadrant rim-floor clamping (`RBR!0x0053d460`) per ray.
                // Stage A fidelity: keep `RBR!0x005394d0` (`800_000` N/m rigid rim impulse)
                // faithfully inactive (verified unreachable dead code in retail RBR+NGP).
                let tyre_defl = eff_r - dist_from_hubs[i];
                // Exact `RBR!0x00535a12..0x00535a25` (`A2-O1-4`): no contact if `pen < 1e-4`.
                if tyre_defl >= 1e-4 {
                    let align_cos = strut_axis_world.dot(hit.normal).clamp(0.1, 1.0);
                    let r_arm = hit.position - self.state.cog_pos_phys;
                    let vel_body_patch =
                        self.state.linear_vel_phys + self.state.angular_vel_phys.cross(r_arm);
                    let v_tyre_comp = -vel_body_patch.dot(hit.normal) + strut_vel_cur * align_cos;
                    let k_tyre = self.wheel_tyres[i].carcass_stiffness_vertical.max(120_000.0);
                    let c_tyre = 0.25 * (2.0 * (k_tyre * wcfg.unsprung_mass.max(10.0)).sqrt());
                    let f_tyre_normal =
                        (tyre_defl * k_tyre + v_tyre_comp * c_tyre).clamp(0.0, safe_mass * 45.0);
                    Some((hit, align_cos, r_arm, vel_body_patch, f_tyre_normal))
                } else {
                    None
                }
            });

            // Evaluate full 3D tyre contact force (`F_normal + F_long + F_lat`) BEFORE the strut
            // split/ODE (`RBR!0x0053e3a7..0x0053e6e0`) so tangential forces project onto the
            // inclined McPherson strut axis and the combined wheel->chassis force is transmitted once.
            let grounded_tyre_opt = contact_opt.map(|(hit, _align_cos, r_arm, vel_patch, normal_load)| {
                // Project 3D steered wheel heading onto the road contact plane.
                let wheel_fwd = (wheel_fwd_body - hit.normal * wheel_fwd_body.dot(hit.normal))
                    .normalize_or(body_fwd);
                let wheel_left = hit.normal.cross(wheel_fwd).normalize_or(body_left);
                // Combined static camber + strut bump/caster gain + chassis roll + road banking.
                let camber_sin_left = wheel_left_body.dot(hit.normal).clamp(-0.6, 0.6);
                // Outward-referenced NGP inclination: negative when top leans inward (negative camber).
                let inclination_sin_outward = if wcfg.is_left {
                    -camber_sin_left
                } else {
                    camber_sin_left
                };

                let v_long = vel_patch.dot(wheel_fwd);
                let v_lat = vel_patch.dot(wheel_left);

                // Exact `NGP.dll!0x1005b869–0x1005b938`: `TyrePerformancePct{T,G,S}_NGP` applies
                // ONLY to matching `(SurfaceType, tyre.index)` pairs.
                let tyre_heat_scale = match (hit.material.surface_type, self.wheel_tyres[i].index) {
                    (SurfaceType::Tarmac, 0..=2) => self.config.drive.tyre_perf_pct_tarmac * 0.01,
                    (SurfaceType::Gravel, 3..=5) => self.config.drive.tyre_perf_pct_gravel * 0.01,
                    (SurfaceType::Snow, 6) => self.config.drive.tyre_perf_pct_snow * 0.01,
                    _ => 0.0,
                };

                // Evaluate exact RBR 1.02 + NGP 7.5 coupled tyre & wheel-spin model (L-stable
                // Backward-Euler carcass relaxation, loose-soil sinkage/plowing, camber thrust, SAT,
                // and 8-sector thermal/wear evolution).
                let mut tf = step_tyre_forces(
                    &TyreStepInput {
                        tyre: &self.wheel_tyres[i],
                        surface: &hit.material,
                        normal_load_n: normal_load,
                        v_long,
                        v_lat,
                        wheel_omega: self.state.wheels[i].angular_velocity,
                        spin_angle: self.state.wheels[i].spin_angle,
                        spin_inertia: (wcfg.spin_inertia + drv_out.wheel_reflected_inertia[i])
                            .max(0.4),
                        drive_torque_nm: drv_out.wheel_drive_torque[i],
                        brake_torque_max_nm: drv_out.wheel_brake_torque_max[i],
                        radius: rolling_r_for_tyre,
                        pressure_pa: wcfg.tyre_pressure_pa,
                        ambient_temp_k,
                        weather_wetness: self.road_wetness,
                        tyre_heat_scale,
                        camber_sin_left,
                        inclination_sin_outward,
                        dt,
                    },
                    &mut self.tyre_states[i],
                );
                // Live NGP static steering scrub aligning torque (`RBR!0x00531c70`,
                // `NGP!0x1005b5c0 -> 0x005360c0 -> 0x00532b60 -> 0x00531c70`):
                // uses hub ground speed `v_hub_mag` (`[esi+0x360]`), RBR rearward contact axis
                // `-wheel_fwd` (`[esi+0x180]`), and lateral friction `tf.mu_lat` (`[esi+0x1f8]`).
                let v_hub_mag = v_long.hypot(v_lat);
                let scrub_mz = step_static_scrub_aligning_torque(
                    &mut self.tyre_states[i],
                    true,
                    hit.normal,
                    -wheel_fwd,
                    wheel_left,
                    normal_load,
                    tf.mu_lat,
                    v_hub_mag,
                    dt,
                );
                tf.aligning_torque_mz += scrub_mz;
                // Rolling resistance acts as wheel-spin torque inside `step_tyre_forces` and already
                // manifests in `tf.force_long`, so it is NOT added a second time here.
                let f_tyre_tan = wheel_fwd * tf.force_long + wheel_left * tf.force_lat;
                let f_tyre_world = hit.normal * normal_load + f_tyre_tan;
                // Exact `rbr_sse:0x00532de2..0x00532e48` (`CTyre::SolveForces`, `RP2-1`, `REG-A2-R2-1`):
                // hub-referenced tyre moment `M_tyre` uses unworn `[TyreState+0x4c]`
                // (`rolling_r_for_tyre`, loaded at `0x00532e1c` & `0x00532e3f`) for lateral, normal
                // camber-offset, and longitudinal reaction moments, plus pneumatic aligning torque `M_z`.
                let inclination_cos = (1.0 - camber_sin_left * camber_sin_left).max(0.25).sqrt();
                let m_tyre_world = wheel_fwd
                    * (rolling_r_for_tyre * inclination_cos * tf.force_lat
                        + rolling_r_for_tyre * camber_sin_left * normal_load)
                    + wheel_left * (-tf.force_long * rolling_r_for_tyre)
                    + hit.normal * tf.aligning_torque_mz;
                let audio_slip_vel_rads =
                    ((v_long / rolling_r_for_tyre.max(0.05)) - self.state.wheels[i].angular_velocity)
                        .abs();
                (
                    hit,
                    r_arm,
                    v_long,
                    v_hub_mag,
                    audio_slip_vel_rads,
                    normal_load,
                    f_tyre_tan,
                    f_tyre_world,
                    tf,
                    m_tyre_world,
                )
            });

            // Advance unsprung wheel strut velocity & travel via exact `RBR!0x0053e3a7..0x0053e6e0`
            // full-force axial/perpendicular split, implicit damping denominator, and `±100 m/s`
            // velocity clamp, then transmit the combined wheel->chassis force ONCE (even airborne!).
            let f_tyre_world = grounded_tyre_opt
                .as_ref()
                .map_or(Vec3::ZERO, |&(_, _, _, _, _, _, _, f_world, _, _)| f_world);
            let f_tyre_axial = -f_tyre_world.dot(strut_axis_world);
            let f_tyre_perp = f_tyre_world - strut_axis_world * f_tyre_world.dot(strut_axis_world);
            let v_next = (((arb_forces[i] + f_spring_bump + se.damper_offset_n + f_tyre_axial)
                * inv_m_wheel
                * dt
                + strut_vel_cur)
                / (inv_m_wheel * c_damp_total * dt + 1.0))
                .clamp(-100.0, 100.0);
            let s_raw = strut_travel_cur + v_next * dt;
            self.strut_vel[i] = v_next;
            self.strut_travel[i] = s_raw;

            let f_chassis_axial = ((-f_tyre_axial) + (v_next - strut_vel_cur) / (dt * inv_m_wheel))
                .clamp(-safe_mass * 45.0, safe_mass * 45.0);
            let f_chassis_vec = strut_axis_world * f_chassis_axial + f_tyre_perp;
            total_force += f_chassis_vec;
            // Exact `rbr_sse:0x0053e7d7..0x0053e888` (`RP2-1`): apply
            // `hub_pos × F_chassis_vec + M_tyre + (-0.7 * alpha_w) * axle`, where `alpha_w` is
            // the wheel's angular acceleration `(omega_new - omega_old) / dt` (`0x0050a143`),
            // giving exact Newton-Euler reaction `(-F_long * rolling_r_for_tyre - I_w * alpha_w) * axle`.
            let prev_omega_step = self.state.wheels[i].angular_velocity;
            let i_w_step = (wcfg.spin_inertia + drv_out.wheel_reflected_inertia[i]).max(0.4);
            let next_omega_step =
                if let Some((_, _, _, _, _, _, _, _, tf, _)) = &grounded_tyre_opt {
                tf.next_wheel_omega
            } else {
                let w_unbraked = prev_omega_step + (drv_out.wheel_drive_torque[i] / i_w_step) * dt;
                let brake_delta = (drv_out.wheel_brake_torque_max[i] / i_w_step) * dt;
                if w_unbraked.abs() <= brake_delta {
                    0.0
                } else {
                    w_unbraked - w_unbraked.signum() * brake_delta
                }
                .clamp(-250.0, 280.0)
            };
            let alpha_w_step = (next_omega_step - prev_omega_step) / dt;
            let r_hub = hub_world - self.state.cog_pos_phys;
            let axle_inertia_torque = wheel_left_body * (-0.7 * alpha_w_step);
            // Exact retail `CWheel::UpdateKnuckleAngVelLocal` (`rbr_sse_non4gb:0x0053aef0`) &
            // `CWheel::ComputeGyroscopicTorqueLocal` (`0x0053afb0`, called at `0x0053e879..0x0053e8ba`,
            // unpatched in `NGP.dll` rev 779): subtracts `omega_knuckle × (0.14 * omega_w * axle)`
            // from chassis torque on all 4 wheels (grounded + airborne), after kingpin FFB projection.
            const WHEEL_GYRO_SPIN_INERTIA_KG_M2: f32 = 0.14;
            let steer_omega = if wcfg.strut.valid && pose.inv_rack.abs() > 0.001 {
                rack_vel * (pose.inv_arm / pose.inv_rack)
            } else {
                0.0
            };
            let omega_gyro = if prev_omega_step.is_finite() {
                prev_omega_step
            } else {
                0.0
            };
            let omega_knuckle_world = self.state.angular_vel_phys + strut_axis_world * steer_omega;
            let gyro_torque = -omega_knuckle_world
                .cross(wheel_left_body * (WHEEL_GYRO_SPIN_INERTIA_KG_M2 * omega_gyro));
            if let Some((_, _, _, _, _, _, _, _, _, m_tyre_world)) = &grounded_tyre_opt {
                total_torque +=
                    r_hub.cross(f_chassis_vec) + *m_tyre_world + axle_inertia_torque + gyro_torque;
            } else {
                total_torque += r_hub.cross(f_chassis_vec) + axle_inertia_torque + gyro_torque;
            }

            let comp_now = (wcfg.outer_droop_pos - s_raw.clamp(t_lo, t_hi)).max(0.0);
            let f_damper_imp = se.damper_offset_n - se.damper_coeff_ns_m * v_next;
            // Exact `RBR!0x0053e6bf..0x0053e6ca` `[ESP+0x34]` -> `0x0053e95f` top-mount vertical
            // overload expression: `f_spring + f_bumpstop_spring + f_damper_offset + c_damp * v_next`.
            let f_top_mount_overload =
                (f_spring_bump + se.damper_offset_n + c_damp_total * v_next).max(0.0);

            // Exact RBR 1.02 + NGP 7.5 mass-scaled damper impact fade (`RBR!0x0052e2c0..0x0052e315`,
            // `NGP!0x100599d0`, scaled by `DamageDifficulty::shock_scale()` `RBR!0x004f1000`, `A2-O1-2`):
            // tests `shock_scale * load > thresh`, then squares unscaled `((load - thresh) * inv_span)^2`
            // with NO outer `* shock_scale`, normalized to NGP 7.5's `MaxTimeStep = 1/720 s`.
            let dmg_diff = crate::damage_graph::DamageDifficulty::from_u8(
                self.state.damage.damage_difficulty,
            );
            let shock_scale = dmg_diff.shock_scale();
            let wheel_scale = dmg_diff.wheel_scale();
            let rbr_step_scale = dt * 720.0;
            let damper_impact_load = f_bumpstop_spring.max(0.0) + f_damper_imp;
            if shock_scale * damper_impact_load > damper_fade_thresh_n {
                let excess = ((damper_impact_load - damper_fade_thresh_n) * damper_fade_inv_span)
                    .max(0.0);
                self.state.damage.damper_fade[i] = (self.state.damage.damper_fade[i]
                    + excess * excess * rbr_step_scale)
                    .clamp(0.0, 1.0);
            }

            // Strut top-mount vertical overload damage (`RBR!0x0053dd30` asm `0x53e958..0x53e9b6`
            // -> `0x0053ab90`, `A2-O1-2`): scales `f_top_mount_overload` by **`wheel_scale`**
            // (`CWheelDamage+0x34`: `0.0/0.5/0.8/1.0`) BEFORE thresholding, with no outer scale.
            let scaled_top_mount = f_top_mount_overload * wheel_scale;
            if scaled_top_mount > wcfg.top_mount_dmg_force_thresh_n {
                let span = (wcfg.top_mount_dmg_force_max_n - wcfg.top_mount_dmg_force_thresh_n)
                    .max(1_000.0);
                let ratio =
                    ((scaled_top_mount - wcfg.top_mount_dmg_force_thresh_n) / span).max(0.0);
                self.state.damage.top_mount_damage[i] = (self.state.damage.top_mount_damage[i]
                    + ratio * ratio * rbr_step_scale)
                    .clamp(0.0, 1.0);
            }

            let wstate = &mut self.state.wheels[i];
            wstate.steer_angle = steer_angle;
            wstate.camber_angle = camber_angle;
            wstate.hub_local_phys = hub_vf;
            // Exact `ngp_dll:0x1005f770` & `0x10041fe0`: visual hub offset adds `(x, y, 0.0)`
            // directly in car-local `_VF` frame with NO rotation and NO effect on physics!
            wstate.visual_hub_pos_vf = hub_vf + wcfg.visual_pos_offset_ngp_vf;
            wstate.compression = comp_now;
            wstate.compression_ratio = (comp_now / wcfg.max_travel.max(0.05)).clamp(0.0, 1.5);
            wstate.compression_vel = -v_next;
            wstate.rollbar_force_n = arb_forces[i];
            wstate.strut_travel_raw_m = s_raw;
            wstate.spring_bump_force_n = f_spring_bump;
            wstate.damper_total_force_n = se.damper_offset_n + c_damp_total * v_next;
            wstate.strut_force_n = -f_chassis_axial;

            wstate.visual_jounce_z = if damaged_struts[i].valid {
                (pose.hub_vf.z - wcfg.static_hub_z_vf).clamp(-0.18, 0.22)
            } else {
                let static_comp = (wcfg.droop_strut_len - (wcfg.top_mount_vf.z - wcfg.static_hub_z_vf))
                    .clamp(0.0, wcfg.max_travel);
                (comp_now - static_comp).clamp(-0.18, 0.22)
            };

            if let Some((
                hit,
                _r_arm,
                v_long,
                v_hub_mag,
                audio_slip_vel_rads,
                normal_load,
                _f_tyre_tan,
                _f_tyre_world,
                tf,
                m_tyre_world,
            )) = grounded_tyre_opt
            {
                wstate.angular_velocity = next_omega_step;
                // `R1-A2-1` (`RBR!0x00505b4c`, `NGP.dll!0x10049072..0x1004909a`): `base_rx` subtracts
                // bare wheel `[CDriveWheel+0x6c]` (`wcfg.spin_inertia`), NOT drivetrain reflected inertia.
                let i_w = wcfg.spin_inertia;
                let alpha_w = alpha_w_step;
                let dspin = if wstate.angular_velocity.is_finite() {
                    wstate.angular_velocity * dt
                } else {
                    0.0
                };
                wstate.unwrapped_spin_angle += dspin;
                wstate.spin_angle = (wstate.spin_angle + dspin).rem_euclid(std::f32::consts::TAU);

                // Wheel lateral axle impact damage (`RBR!0x0053e9e3..0x0053ea5e`, `NGP!0x1005e730`
                // `_DAT_10187170/74/78`: `28,000 * scale .. 60,000 * scale`), sidewall rock/kerb
                // puncture trigger, and signed inward hub bending moment damage (`RBR!0x0053ac50`).
                let spin_axis_world = if wcfg.strut.valid {
                    (rot * pose.spin_axis_vf).normalize_or(body_left)
                } else if wcfg.is_left {
                    body_left
                } else {
                    -body_left
                };
                let f_axial_in = -f_chassis_vec.dot(spin_axis_world);
                if wheel_scale > 0.0 {
                    // Exact `RBR!0x0053e9e3..0x0053ea54` (`A2-O1-2`, `A2-O2-2`): multiply
                    // `f_axial_in * wheel_scale` BEFORE thresholding `[28k*ms, 60k*ms]` and
                    // max-write `0x3c0c` (`steering_rod_damage[i]`) up to `1.0`.
                    let scaled_axial = f_axial_in * wheel_scale;
                    if scaled_axial > axle_dmg_low_n {
                        let axial_dmg = if scaled_axial <= axle_dmg_high_n {
                            (scaled_axial - axle_dmg_low_n) * axle_dmg_inv_span
                        } else {
                            1.0
                        }
                        .clamp(0.0, 1.0);
                        if axial_dmg > self.state.damage.steering_rod_damage[i] {
                            self.state.damage.steering_rod_damage[i] = axial_dmg;
                        }
                    }
                    // Retail `RBR!0x0053e9cb..0x0053e9de -> 0x0053ac50..0x0053acb0` (`A2-O1-2`):
                    // multiply `wheel_scale * hub_bend_torque` BEFORE thresholding, with no outer scale.
                    let scaled_hub_torque = f_axial_in * eff_r * wheel_scale;
                    if scaled_hub_torque > wcfg.hub_dmg_torque_thresh_nm {
                        let span = (wcfg.hub_dmg_torque_max_nm - wcfg.hub_dmg_torque_thresh_nm)
                            .max(1_000.0);
                        let delta = (scaled_hub_torque - wcfg.hub_dmg_torque_thresh_nm) / span;
                        self.state.damage.hub_damage[i] =
                            (self.state.damage.hub_damage[i] - delta).clamp(-1.0, 1.0);
                    }
                }

                // Steered front-wheel kingpin moment -> steering-rack force (`RBR!0x0053e6e1..0x0053e7d6`
                // -> `RBR!0x004e6660`): `((hub - top_mount) × F_chassis + M_tyre) · strut_dir * inv_arm * inv_rack`
                // (capturing pneumatic trail, mechanical caster trail, KPI jacking, overturning moment,
                // scrub radius, and angle-dependent tie-rod mechanical advantage).
                if wcfg.is_steered {
                    front_grounded_count += 1;
                    front_surface_type = hit.material.surface_type;
                    if wcfg.strut.valid && pose.inv_arm != 0.0 && pose.inv_rack != 0.0 {
                        let top_mount_world = car_origin + rot * damaged_struts[i].top_mount_vf;
                        let kp_axis_world = (rot * pose.strut_axis_vf).normalize_or(body_up);
                        let m_kp = ((hub_world - top_mount_world).cross(f_chassis_vec) + m_tyre_world)
                            .dot(kp_axis_world);
                        raw_rack_force_n += m_kp * pose.inv_arm * pose.inv_rack;
                    } else {
                        let fwd_sign = if v_long >= 0.0 { 1.0 } else { -1.0 };
                        let m_kp = tf.aligning_torque_mz - 0.032 * tf.force_lat * fwd_sign;
                        let fallback_sign = if self.config.steering_rack_ratio >= 0.0 {
                            -1.0
                        } else {
                            1.0
                        };
                        raw_rack_force_n +=
                            fallback_sign * m_kp / wcfg.steer_arm_radius_m.clamp(0.08, 0.25);
                    }
                }

                wstate.grounded = true;
                wstate.normal_load = normal_load;
                // Signed wheel reaction base `T_rr - T_road - I_w * alpha` (`NGP.dll!0x10049060`,
                // `REG-A2-2`: uses unworn `rolling_r_for_tyre` matching `step_tyre_forces`),
                // combined with current-tick brake caliper torque inside `step_powertrain`.
                let base_rx =
                    tf.rolling_resistance_torque - tf.force_long * rolling_r_for_tyre - i_w * alpha_w;
                wstate.long_reaction_torque_nm = if base_rx.is_finite() { base_rx } else { 0.0 };
                wstate.spring_force_n = f_spring;
                wstate.damper_force_n = f_damper_imp;
                wstate.helper_spring_active = helper_active;
                wstate.damper_fade = self.state.damage.damper_fade[i];
                wstate.aligning_torque_mz = tf.aligning_torque_mz;
                wstate.sink_depth_m = tf.sink_depth_m;
                wstate.contact_point_phys = hit.position;
                // Exact `ngp_dll:0x1005f920` (`CSigWheelContact::Emit`): zero `.z`, subtract
                // `HubOffset * WishboneSign` from `.x`, transform local offset into world space.
                let vis_off = wcfg.visual_pos_offset_ngp_vf;
                let contact_off_vf = Vec3::new(
                    vis_off.x - wcfg.strut.hub_offset * wcfg.strut.wishbone_sign,
                    vis_off.y,
                    0.0,
                );
                wstate.visual_contact_point_phys = hit.position + rot * contact_off_vf;
                wstate.contact_normal_phys = hit.normal;
                wstate.slip_ratio = tf.slip_ratio;
                wstate.slip_angle = tf.slip_angle;
                wstate.hub_speed_mps = if v_hub_mag.is_finite() { v_hub_mag } else { 0.0 };
                wstate.audio_slip_vel_rads = if audio_slip_vel_rads.is_finite() {
                    audio_slip_vel_rads
                } else {
                    0.0
                };
                wstate.surface_id = hit.primary_surface_id;
                wstate.surface_type = hit.material.surface_type;
                wstate.surface_name = hit.material.name.clone();

                // Progressive mud accumulation (`RBR!0x005338a0` `CTyre::StepPlowing` ->
                // `HedgeHog3D.dll!0x10001420` `CCarShaderManager::OnTireParticles`):
                // `flow_lps = |v_slip_long| * sink_depth_m * tread_width * 1000.0`,
                // `mud += flow_lps * 1e-5 * (dt * 100.0)` capped at `0.9` (`0.0` on dry tarmac).
                if tf.sink_depth_m > 0.0 && tf.sink_depth_m.is_finite() {
                    let v_slip_long = wstate.angular_velocity * rolling_r_for_tyre - v_long;
                    if v_slip_long.is_finite()
                        && (v_slip_long * v_long > 0.0 || v_slip_long.abs() > 0.5)
                    {
                        let tyre_w = self.wheel_tyres[i].tread_width.clamp(0.12, 0.35);
                        let flow_lps = v_slip_long.abs() * tf.sink_depth_m * tyre_w * 1_000.0;
                        mud_delta += flow_lps * 1.0e-5 * (dt * 100.0);
                    }
                }
            } else {
                // Airborne wheel: reset contact carcass deflection (`0x005360c0` line 393), spin freely,
                // and keep convective cooling running across all 8 tyre sectors (`A2-O2-8`, `A2-R2-3`:
                // retail RBR 1.02 + NGP 7.5 has no puncture air-leak deflation).
                self.tyre_states[i].reset_contact();
                self.tyre_states[i].puncture_state = TyrePunctureState::Intact;
                self.tyre_states[i].pressure_loss_pa = 0.0;
                wstate.angular_velocity = next_omega_step;
                // `R1-A2-1` (`RBR!0x00505b4c`, `NGP.dll!0x10049072..0x1004909a`): `base_rx` subtracts
                // bare wheel `[CDriveWheel+0x6c]` (`wcfg.spin_inertia`), NOT drivetrain reflected inertia.
                let i_w = wcfg.spin_inertia;
                let alpha_w = alpha_w_step;
                let dspin = if wstate.angular_velocity.is_finite() {
                    wstate.angular_velocity * dt
                } else {
                    0.0
                };
                wstate.unwrapped_spin_angle += dspin;
                wstate.spin_angle = (wstate.spin_angle + dspin).rem_euclid(std::f32::consts::TAU);
                let active_sec =
                    ((wstate.spin_angle / std::f32::consts::TAU) * 8.0) as usize % 8;
                self.tyre_states[i].current_sector = active_sec as u32;
                step_tyre_thermal(
                    &self.wheel_tyres[i],
                    &mut self.tyre_states[i],
                    active_sec,
                    wcfg.radius,
                    0.0,
                    0.0,
                    speed,
                    wstate.angular_velocity,
                    0.0,
                    0.0,
                    ambient_temp_k,
                    1.0,
                    dt,
                );
                wstate.grounded = false;
                wstate.normal_load = 0.0;
                self.tyre_states[i].scrub_heading_world = Vec3::ZERO;
                // Airborne wheel: `T_rr = T_road = 0`, leaving `-I_w * alpha` so `step_powertrain`
                // can still load a left-foot-braked Torsen wheel (`NGP.dll!0x10049060..0x100491a0`).
                let base_rx = -i_w * alpha_w;
                wstate.long_reaction_torque_nm = if base_rx.is_finite() { base_rx } else { 0.0 };
                wstate.spring_force_n = f_spring;
                wstate.damper_force_n = f_damper_imp;
                wstate.helper_spring_active = helper_active;
                wstate.damper_fade = self.state.damage.damper_fade[i];
                wstate.aligning_torque_mz = 0.0;
                wstate.sink_depth_m = 0.0;
                wstate.slip_ratio = 0.0;
                wstate.slip_angle = 0.0;
                wstate.hub_speed_mps = 0.0;
                wstate.audio_slip_vel_rads = 0.0;
                wstate.surface_id = 0;
                wstate.surface_name.clear();
            }

            // Copy live brake, puncture & 8-sector tyre thermal state to observable `WheelState`.
            let ts = &self.tyre_states[i];
            wstate.brake_surf_temp_k = self.powertrain.brake_surf_temp_k[i];
            wstate.brake_core_temp_k = self.powertrain.brake_core_temp_k[i];
            wstate.brake_wear = self.powertrain.brake_wear[i];
            wstate.brake_cof_live = self.powertrain.brake_cof_live[i];
            wstate.tyre_pressure_pa = ts.live_pressure_pa(wcfg.tyre_pressure_pa);
            wstate.puncture_state = ts.puncture_state;
            wstate.inflation_ratio = ts.inflation_ratio(wcfg.tyre_pressure_pa);
            wstate.effective_radius_m = ts.effective_radius(wcfg.radius, wcfg.tyre_pressure_pa);
            wstate.tyre_surface_temp_k = ts.surface_temp_k;
            // Per-wheel `.col` water splash flow (`RBR!0x004d6560` `[eax+0x98] m_WaterSplashFlow`, `A3a-O7-7`).
            let wheel_water_depth = stage.query_water_depth(hub_world - body_up * eff_r);
            self.state.water_splash_flow[i] = if wheel_water_depth > 0.005 {
                let w_speed_mps = (wstate.angular_velocity * rolling_r_for_tyre).abs().max(speed);
                ((wheel_water_depth / 0.25).clamp(0.15, 1.0) * (w_speed_mps / 12.0).clamp(0.0, 1.0))
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            wstate.tyre_tread_temp_k = ts.tread_temp_k;
            wstate.tyre_carcass_temp_k = ts.carcass_temp_k;
            wstate.tyre_current_sector = ts.current_sector;
            wstate.tyre_sector_temps_k = ts.sector_temps_k;
            wstate.tyre_sector_wear = ts.sector_wear;
        }
        self.powertrain.last_wheel_reaction_torque_nm = Some([
            self.state.wheels[0].long_reaction_torque_nm,
            self.state.wheels[1].long_reaction_torque_nm,
            self.state.wheels[2].long_reaction_torque_nm,
            self.state.wheels[3].long_reaction_torque_nm,
        ]);
        if self.state.water_depth_m > 0.02 && speed > 1.0 {
            mud_delta += 0.018 * self.state.water_depth_m.min(0.6) * (speed / 15.0).min(1.0) * dt;
        } else if self.road_wetness > 0.25 && speed > 5.0 {
            mud_delta += 0.0012 * self.road_wetness * (speed / 25.0).min(1.0) * dt;
        }
        if mud_delta > 0.0 && mud_delta.is_finite() {
            self.state.car_mud_amount = (self.state.car_mud_amount + mud_delta).clamp(0.0, 0.9);
        }

        // 4. Semi-implicit Euler trial velocity & pose integration (`0x0052cc30` -> `0x0052c8f0`)
        //    followed by swept TOI substep rollback/re-integration (`0x00526d20` -> `0x0052cfd0`
        //    -> `0x004fca20` -> `0x0052d110`) and post-TOI static overlap / resting / brake-wall /
        //    water / high-spin collision (`0x0052753a..0x005275cd`).
        let prev_cog_pos = self.state.cog_pos_phys;
        let prev_vel_phys = self.state.linear_vel_phys;
        let prev_rot = rot;
        let pre_step_support_force_z = (total_force.z + safe_mass * 9.81).max(0.0);

        let inv_mass = 1.0 / safe_mass;
        self.state.linear_vel_phys += total_force * inv_mass * dt;
        if !self.state.linear_vel_phys.is_finite() {
            self.state.linear_vel_phys = Vec3::ZERO;
        }

        // World torque -> body frame -> divide by principal inertia -> world angular accel.
        let local_torque = rot.conjugate() * total_torque;
        let local_omega = rot.conjugate() * self.state.angular_vel_phys;
        let i_diag = safe_inertia;
        // Include Euler gyroscopic term `-omega × (I * omega)`.
        let gyro = local_omega.cross(i_diag * local_omega);
        let local_alpha = (local_torque - gyro) / i_diag;
        let next_local_omega = local_omega + local_alpha * dt;
        let next_ang = rot * next_local_omega;
        self.state.angular_vel_phys = if next_ang.is_finite() {
            next_ang.clamp_length_max(80.0)
        } else {
            Vec3::ZERO
        };

        // Trial pose integration over `dt` (rolled back and kinematically re-integrated if TOI fires).
        self.state.cog_pos_phys += self.state.linear_vel_phys * dt;
        let w_trial = self.state.angular_vel_phys;
        let dq_trial = Quat::from_xyzw(
            w_trial.x * 0.5 * dt,
            w_trial.y * 0.5 * dt,
            w_trial.z * 0.5 * dt,
            0.0,
        ) * rot;
        let next_q = rot + dq_trial;
        let next_lsq = next_q.length_squared();
        self.state.orientation_phys = if next_lsq.is_finite() && next_lsq > 1e-12 {
            next_q * next_lsq.sqrt().recip()
        } else {
            rot
        };

        for cd in &mut self.panel_loosen_cooldown_s {
            *cd = (*cd - dt).max(0.0);
        }
        let mut col_force = Vec3::ZERO;
        let mut col_torque = Vec3::ZERO;
        let col_report = step_chassis_collision_with_toi(
            stage,
            self.config.chassis_hull.as_deref(),
            &self.config.chassis,
            self.config.cog_vf,
            safe_mass,
            safe_inertia,
            dt,
            prev_cog_pos,
            prev_rot,
            &mut self.state.cog_pos_phys,
            &mut self.state.orientation_phys,
            &mut self.state.linear_vel_phys,
            &mut self.state.angular_vel_phys,
            Some(pre_step_support_force_z),
            &mut col_force,
            &mut col_torque,
            &mut self.state.damage,
            &mut self.knocked_props,
            &mut self.dynamic_props,
            &mut self.next_dynamic_prop_id,
            &mut self.panel_loosen_cooldown_s,
        );

        // Apply post-TOI resting, bendable, damping-volume, brake-wall, water, and high-spin
        // collision forces/torques onto the rigid body over `dt`.
        let new_rot = self.state.orientation_phys;
        if col_force != Vec3::ZERO || col_torque != Vec3::ZERO {
            total_force += col_force;
            total_torque += col_torque;
            self.state.linear_vel_phys += col_force * inv_mass * dt;
            if !self.state.linear_vel_phys.is_finite() {
                self.state.linear_vel_phys = Vec3::ZERO;
            }
            let local_col_torque = new_rot.conjugate() * col_torque;
            let delta_w = new_rot * (local_col_torque / i_diag * dt);
            let next_w = self.state.angular_vel_phys + delta_w;
            self.state.angular_vel_phys = if next_w.is_finite() {
                next_w.clamp_length_max(80.0)
            } else {
                Vec3::ZERO
            };
        }

        // Exact `RBR!0x0052cc30` (`CRigidBody::IntegrateVelocity`, `NGP!DAT_10161a4c = 4e-7`):
        // sleep a resting rigid body only when BOTH `|v|^2 < 4e-7` and `|w|^2 < 4e-7` so stationary
        // cars never creep on slopes while moving vehicles keep exact small aero/suspension torques.
        if self.state.linear_vel_phys.length_squared() < 4.0e-7
            && self.state.angular_vel_phys.length_squared() < 4.0e-7
        {
            self.state.linear_vel_phys = Vec3::ZERO;
            self.state.angular_vel_phys = Vec3::ZERO;
        }
        self.state.car_origin_phys = self.state.cog_pos_phys - new_rot * self.config.cog_vf;

        // Heavy corner chassis/rock/kerb impacts can puncture the adjacent tyre
        step_dynamic_props(&mut self.dynamic_props, stage, dt);
        if !self.dynamic_props.is_empty() {
            let new_origin = self.state.cog_pos_phys - new_rot * self.config.cog_vf;
            let _ = collide_dynamic_props_with_chassis(
                &mut self.dynamic_props,
                new_origin,
                self.state.cog_pos_phys,
                new_rot,
                self.state.linear_vel_phys,
                self.state.angular_vel_phys,
                &self.config.chassis,
                self.config.chassis_hull.as_deref(),
            );
        }
        // Step retail 1-DOF hinged panels (`CHingedRigidBody` `rbr_sse_non4gb:0x0051cf10..0x0051f950`)
        // and loose mounted panels (`CMountedRigidBody` `0x00521740`/`0x00521d90`).
        {
            let local_vel = new_rot.conjugate() * self.state.linear_vel_phys;
            let fwd_spd = (-local_vel.y).max(0.0);
            // Retail `0x0052cc30` (`0x0052cd88..0x0052ce4f`): world acceleration `(v_new - v_old) / dt`
            // computed *after* full TOI collision resolution so wall/tree/terrain impacts drive
            // both passenger G-force (`0x00523160`), `DangerousAcceleration` (`0x004ea52a`), and
            // hinged panel jolts.
            let a_world_phys = if dt > 1e-6 {
                (self.state.linear_vel_phys - prev_vel_phys) / dt
            } else {
                Vec3::ZERO
            };
            let danger_a = self.config.dangerous_acceleration_mps2;
            if danger_a.is_finite()
                && danger_a > 0.0
                && a_world_phys.length_squared() > danger_a * danger_a
            {
                self.state.fatal_acceleration_triggered = true;
            }
            let local_accel = new_rot.conjugate() * a_world_phys;
            // Exact retail `RBR!0x00523160` (`0x0052319f..0x005231db`): `R_car^T * (a_world + g_world)`
            // preserves Warthog's retail `+ g` sign.
            let g_world = Vec3::new(0.0, 0.0, self.gravity_z);
            let passenger_accel_local = new_rot.conjugate() * (a_world_phys + g_world);
            self.passenger_gforce.step(passenger_accel_local, dt);
            self.state.passenger_head_pos_vf = self.passenger_gforce.head_pos;
            self.state.passenger_torso_pos_vf = self.passenger_gforce.torso_pos;
            let local_omega = new_rot.conjugate() * self.state.angular_vel_phys;
            let local_alpha = (new_rot.conjugate() * total_torque) / safe_inertia;
            let lat_accel = local_accel.x;
            let vert_jolt = local_accel.z.clamp(-40.0, 40.0);
            let (_, _, air_density) = crate::drivetrain::isa_atmosphere(self.state.cog_pos_phys.z);

            // 1. Exact 1-DOF `CHingedRigidBody` EOM for `[0=DoorLeft, 1=DoorRight, 2=Bonnet, 3=Exhaust]`.
            const HINGED_PANELS: [(usize, rbr_formats::sgc::SgcDetachablePanelKind); 4] = [
                (0, rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft),
                (1, rbr_formats::sgc::SgcDetachablePanelKind::DoorRight),
                (2, rbr_formats::sgc::SgcDetachablePanelKind::Bonnet),
                (3, rbr_formats::sgc::SgcDetachablePanelKind::Exhaust),
            ];
            for (hi, panel) in HINGED_PANELS {
                let pi = panel.index();
                let p_state = self.state.damage.panel_state(panel);
                let hcfg = self.config.hinged_bodies[hi];
                let active_1dof = p_state == 1 || (p_state == 0 && hcfg.unlocked);
                if !active_1dof {
                    self.hinged_angle_rad[hi] = hcfg.default_angle;
                    self.hinged_vel_rads[hi] = 0.0;
                    self.hinged_spring_pos[hi] = hcfg.stop_spring.position;
                    self.state.panel_loose_angle_rad[pi] = 0.0;
                    self.state.panel_loose_vel_rads[pi] = 0.0;
                    continue;
                }
                let mut angle = self.hinged_angle_rad[hi];
                let mut vel = self.hinged_vel_rads[hi];
                let mut sp_pos = self.hinged_spring_pos[hi];
                let open_mag = (hcfg.default_angle - angle).abs();
                let reaction_imp = if p_state == 1 && open_mag > 1.0 {
                    match panel {
                        rbr_formats::sgc::SgcDetachablePanelKind::Bonnet => {
                            fwd_spd * fwd_spd * 1.4 + col_report.peak_impulse_ns * 0.45
                        }
                        rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft
                        | rbr_formats::sgc::SgcDetachablePanelKind::DoorRight => {
                            lat_accel.abs() * 140.0
                                + fwd_spd * 18.0
                                + col_report.peak_impulse_ns * 0.5
                        }
                        _ => col_report.peak_impulse_ns * 0.5,
                    }
                } else {
                    0.0
                };
                let broke = step_hinged_panel_1dof(
                    &hcfg,
                    &mut angle,
                    &mut vel,
                    &mut sp_pos,
                    local_vel,
                    local_accel,
                    local_omega,
                    local_alpha,
                    new_rot,
                    air_density,
                    reaction_imp,
                    dt,
                );
                self.hinged_angle_rad[hi] = if angle.is_finite() { angle } else { hcfg.default_angle };
                self.hinged_vel_rads[hi] = if vel.is_finite() { vel } else { 0.0 };
                self.hinged_spring_pos[hi] = if sp_pos.is_finite() {
                    sp_pos
                } else {
                    hcfg.stop_spring.position
                };
                if broke && p_state == 1 {
                    self.state.damage.set_panel_state(panel, 2);
                    self.state.panel_loose_angle_rad[pi] = 0.0;
                    self.state.panel_loose_vel_rads[pi] = 0.0;
                    let id = self.next_dynamic_prop_id;
                    self.next_dynamic_prop_id = self.next_dynamic_prop_id.wrapping_add(1);
                    crate::body_collision::push_dynamic_prop(
                        &mut self.dynamic_props,
                        DynamicPropBody::new_detached_panel(
                            id,
                            panel,
                            self.state.car_origin_phys,
                            self.state.cog_pos_phys,
                            new_rot,
                            self.state.linear_vel_phys,
                            self.state.angular_vel_phys,
                            &self.config.chassis,
                        ),
                    );
                    continue;
                }
                if p_state == 1 {
                    // Publish positive opening deflection (`default_angle - angle`) for `.sgc` pivot rendering.
                    let disp = hcfg.default_angle - self.hinged_angle_rad[hi];
                    self.state.panel_loose_angle_rad[pi] = if disp.is_finite() { disp } else { 0.0 };
                    self.state.panel_loose_vel_rads[pi] = -self.hinged_vel_rads[hi];
                } else {
                    self.state.panel_loose_angle_rad[pi] = 0.0;
                    self.state.panel_loose_vel_rads[pi] = 0.0;
                }
            }

            // 2. Mounted panels (`CAR_BUMPER_F`, `CAR_BUMPER_B`, `CAR_WING`, `0x00521740`/`0x00521d90`).
            for (mi, panel) in [
                (0, rbr_formats::sgc::SgcDetachablePanelKind::FrontBumper),
                (1, rbr_formats::sgc::SgcDetachablePanelKind::RearBumper),
                (2, rbr_formats::sgc::SgcDetachablePanelKind::RearWing),
            ] {
                let pi = panel.index();
                if self.state.damage.panel_state(panel) != 1 {
                    self.state.panel_loose_angle_rad[pi] = 0.0;
                    self.state.panel_loose_vel_rads[pi] = 0.0;
                    continue;
                }
                let mut angle = self.state.panel_loose_angle_rad[pi];
                let mut vel = self.state.panel_loose_vel_rads[pi];
                let panel_mass = (1.0 / self.config.mounted_bodies[mi].inverse_mass.max(1.0e-3))
                    .clamp(1.0, 50.0);
                let sag_rest = 0.14f32;
                let excite = vert_jolt * 0.18 + lat_accel * 0.12 + fwd_spd * 0.008;
                let accel = (-1000.0 * (angle - sag_rest) - 10.0 * vel) / (panel_mass * 5.0) + excite;
                vel = (vel + accel * dt).clamp(-12.0, 12.0);
                angle = (angle + vel * dt).clamp(-0.35, 0.45);
                self.state.panel_loose_angle_rad[pi] = if angle.is_finite() { angle } else { 0.0 };
                self.state.panel_loose_vel_rads[pi] = if vel.is_finite() { vel } else { 0.0 };
            }
        }
        self.state.body_contact_count = col_report.active_contacts;
        self.state.last_impact_impulse_ns = col_report.peak_impulse_ns;
        self.state.total_impact_impulse_ns += col_report.total_impulse_ns;
        self.state.broken_props_count += col_report.broken_props_delta;
        self.state.water_depth_m = col_report.water_depth_m;
        self.state.brake_wall_active = col_report.brake_wall_active;
        self.state.soft_brake_wall_hit = col_report.soft_brake_wall_hit;
        self.state.brake_wall_respawn_hit = col_report.brake_wall_respawn_hit;
        self.state.spectator_zone_hit = col_report.spectator_zone_hit;

        // Update derived telemetry.
        let fwd_now = new_rot * Vec3::NEG_Y;
        self.state.forward_speed_mps = self.state.linear_vel_phys.dot(fwd_now);
        self.state.speed_kmh = self.state.linear_vel_phys.length() * 3.6;
        self.state.engine_rpm = drv_out.engine_rpm;
        self.state.engine_torque_nm = drv_out.engine_torque_nm;
        self.state.transmitted_clutch_torque_nm = drv_out.transmitted_clutch_torque_nm;
        self.state.cyl_firing = self.powertrain.cyl_stroke_firing;
        self.state.turbo_spool = self.powertrain.turbo_spool;
        self.state.turbo_rpm = self.powertrain.turbo_rpm;
        self.state.boost_bar = self.powertrain.boost_bar;
        self.state.has_turbo = self.config.engine.is_turbo;
        self.state.intake_pressure_pa = self.powertrain.intake_chamber.pressure;
        self.state.clutch_engagement = self.powertrain.clutch_engagement;
        self.state.gear_idx = self.powertrain.current_gear;
        // Exact retail `GearList[gear].Pinion` & `FinalDrive.Pinion` (`RBR!0x004ae640`, `A3a-O5-2`, `R1-A2-2`).
        self.sync_trans_pinion_teeth();
        self.state.target_gear = self.powertrain.target_gear;
        self.state.gear_engaged = self.powertrain.gear_engaged;
        if !self.powertrain.gear_engaged || self.powertrain.current_gear == 1 {
            self.state.transmitted_clutch_torque_nm = 0.0;
        }
        self.state.gear_popout_rattle_rads = self.powertrain.gear_popout_rattle_rads;
        self.state.torque_cut_active = self.powertrain.torque_cut_timer_s > 0.0;
        self.state.engine_temp_k = self.powertrain.engine_temp_k;
        self.state.engine_coolant_temp_k = self.powertrain.engine_coolant_temp_k;
        self.state.radiator_coolant_temp_k = self.powertrain.radiator_coolant_temp_k;
        self.state.oil_level = self.state.damage.oil_level;
        self.state.oil_pressure_pa = self.powertrain.oil_pressure_pa;
        self.state.center_diff_lock_nm = self.powertrain.center_diff_lock_nm;
        self.state.front_diff_lock_nm = self.powertrain.front_diff_lock_nm;
        self.state.rear_diff_lock_nm = self.powertrain.rear_diff_lock_nm;
        self.state.footbrake_pressure_pa = eff_brake * self.config.drive.max_brake_pressure_front;
        self.state.handbrake_pressure_pa =
            handbrake * self.config.drive.max_handbrake_pressure * self.config.drive.handbrake_percentage;
        self.state.stalled = self.powertrain.stalled;
        self.state.spare_wheels_remaining = self.spare_wheels_remaining;
        self.state.any_puncture = self
            .tyre_states
            .iter()
            .any(|t| t.puncture_state != TyrePunctureState::Intact);
        self.state.clutch_temp_k = self.powertrain.clutch_temp_k;
        self.state.clutch_thermal_fade = self.powertrain.clutch_thermal_fade;
        self.state.gearbox_health = self.state.damage.gearbox_health;
        self.state.water_intake_load = 0.0;
        self.state.hydrolocked = false;
        self.state.starter_active = self.powertrain.starter_active;
        self.state.last_shift_crunched = self.powertrain.last_shift_crunched;
        self.state.last_crunch_amplitude = self.powertrain.last_crunch_amplitude;
        self.state.als_backfire_active = self.powertrain.als_backfire_active;
        self.state.als_backfire_intensity = self.powertrain.als_backfire_intensity;
        self.state.engine_rpm_limit = self.config.engine.rpm_limit;
        self.state.gear_grinding = self.powertrain.gear_grinding;
        self.state.gear_grind_intensity = self.powertrain.gear_grind_intensity;
        self.state.gear_grind_pitch = self.powertrain.gear_grind_pitch;
        self.state.road_wetness = self.road_wetness;
        self.state.wheels_grounded_count = self
            .state
            .wheels
            .iter()
            .filter(|w| w.grounded)
            .count() as u8;
        self.state.is_mechanically_drivable = self.is_mechanically_drivable();

        // 6. RBR 1.02 + NGP 7.5 steering force-feedback low-pass filter & output shaping
        //    (`RBR!0x004e7ff0`, `NGP.dll!0x100421d0`, `NGP.dll!0x1003f640`, `NGP.dll!0x100646b0`).
        //    Signed `SteeringRackRatio` preserves tie-rod polarity across both front- and rear-steer
        //    racks (negated because our `+steer` is left turn while FFB opposes steering).
        let signed_rack_ratio = self.config.steering_rack_ratio.signum()
            * self.config.steering_rack_ratio.abs().clamp(0.02, 0.09);
        let raw_ffb_torque = if front_grounded_count > 0 {
            -raw_rack_force_n * signed_rack_ratio
        } else {
            0.0
        };
        let speed_t = ((speed - 7.0) * (1.0 / 6.0)).clamp(0.0, 1.0);
        let alpha_720hz = (speed_t * 0.2 + 0.5).clamp(0.5, 0.7);
        let alpha = 1.0 - (1.0 - alpha_720hz).powf(dt * 720.0);
        self.ffb_torque_filtered =
            raw_ffb_torque * alpha + (1.0 - alpha) * self.ffb_torque_filtered;
        let (ffb_output, ffb_di_mag) = self.ffb_settings.shape_output(
            self.ffb_torque_filtered,
            self.config.ffb_sensitivity_ngp,
            front_surface_type,
            self.smoothed_steer,
        );
        self.state.ffb_torque_nm = self.ffb_torque_filtered;
        self.state.ffb_output = ffb_output;
        self.state.ffb_di_magnitude = ffb_di_mag;
        // Authentic ±270° cockpit steering wheel angle (`Misc/LM_Driver.ini.sample`) & light states
        // (`RBR!0x00537f50`: brake lamp threshold `> 0.1`).
        self.state.steer_wheel_angle_rad = self.smoothed_steer * 270.0_f32.to_radians();
        self.state.brake_lights_on = eff_brake > 0.1;
        self.state.reverse_lights_on = self.state.gear_idx == 0;
        self.state.headlights_on = self.headlights_on;

        // Windshield wiper smooth sweep & direction-flip trigger (`RBR!0x005f4840`, `0x004ad490`).
        const WIPER_MAX_SWEEP_RAD: f32 = 1.10; // ~63 degrees cleanly inside windscreen frame
        const WIPER_OMEGA: f32 = 0.95 * std::f32::consts::TAU;
        if self.wiper_active {
            self.wiper_phase += WIPER_OMEGA * dt;
            if self.wiper_phase >= std::f32::consts::TAU {
                self.wiper_phase -= std::f32::consts::TAU;
            }
            let moving_up = self.wiper_phase < std::f32::consts::PI;
            if moving_up != self.wiper_moving_up {
                self.wiper_moving_up = moving_up;
                self.wiper_stroke_event = Some(moving_up);
            }
        } else if self.wiper_phase > 0.0 {
            if self.wiper_phase < std::f32::consts::PI {
                self.wiper_phase = std::f32::consts::TAU - self.wiper_phase;
                if self.wiper_moving_up {
                    self.wiper_moving_up = false;
                    self.wiper_stroke_event = Some(false);
                }
            }
            self.wiper_phase += WIPER_OMEGA * dt;
            if self.wiper_phase >= std::f32::consts::TAU {
                self.wiper_phase = 0.0;
                self.wiper_moving_up = false;
            }
        }
        self.state.wiper_active = self.wiper_active;
        self.state.wiper_angle_rad = 0.5 * (1.0 - self.wiper_phase.cos()) * WIPER_MAX_SWEEP_RAD;
        self.state.wiper_moving_up = self.wiper_moving_up;

        self.state.sim_time_s += f64::from(dt);
        self.state.physics_steps = self.state.physics_steps.wrapping_add(1);
    }

    /// Exact retail `CVehicleControlUnit::UpdateAutoGear` (`RBR!0x00537160..0x00537595`,
    /// `0x00537110..0x00537154`, `NGP.dll!0x1005d0eb..0x1005d11f` / `0x100f710e..0x100f718b`,
    /// `A2-O4-5`).
    fn update_auto_shift(&mut self, raw_throttle: f32, raw_brake: f32, dt: f32) {
        // `0x00537198`: exit immediately (without decrementing `auto_shift_hold_s`) while a shift
        // is already in flight (`current_gear != target_gear`).
        if self.powertrain.current_gear != self.powertrain.target_gear {
            return;
        }
        let max_gear = self.config.drive.gear_ratios.len().saturating_sub(1);
        let cur_gear = self.powertrain.current_gear;
        // `0x005371a3 -> 0x00504520`: `[CDriveState+0x45c] * 9.549296` (live engine RPM).
        let engine_rpm = self.powertrain.engine_omega * crate::drivetrain::RPM_PER_RAD_PER_SEC;
        let v_abs = self.state.forward_speed_mps.abs();
        let shift_window = (self.config.drive.gear_disengage_time_s
            + self.config.drive.gear_engage_time_s)
            .max(self.config.drive.shift_latency_s);

        // `0x00537203..0x00537459`: standstill Neutral / Reverse / 1st auto-gear state machine.
        match cur_gear {
            2 => {
                // `0x0053720f..0x005372af`: `1st -> Neutral` after `|v| < 0.5 && throttle < 0.3` for `> 0.4 s`.
                if v_abs < 0.5 && raw_throttle < 0.3 {
                    if self.auto_neutral_timer_s < 0.0 {
                        self.auto_neutral_timer_s = dt;
                    } else if self.auto_neutral_timer_s > 0.4 {
                        if self.auto_shift_hold_s <= 0.0 {
                            self.auto_neutral_timer_s = 0.0;
                            self.powertrain.request_shift(1);
                            self.state.target_gear = 1;
                            self.state.shift_cooldown_s = shift_window;
                            self.auto_shift_hold_s = self.config.drive.downshift_delay_s;
                        }
                    } else {
                        self.auto_neutral_timer_s += dt;
                    }
                }
            }
            0 => {
                // `0x005372bc..0x00537375`: `Reverse -> Neutral` after `|v| < 0.5 && brake < 0.3` for `> 0.4 s`.
                if v_abs < 0.5 && raw_brake < 0.3 {
                    if self.auto_neutral_timer_s > 0.0 {
                        self.auto_neutral_timer_s = -dt;
                    } else if self.auto_neutral_timer_s < -0.4 {
                        if self.auto_shift_hold_s <= 0.0 {
                            self.auto_neutral_timer_s = 0.0;
                            self.powertrain.request_shift(1);
                            self.state.target_gear = 1;
                            self.state.shift_cooldown_s = shift_window;
                            self.auto_shift_hold_s = self.config.drive.downshift_delay_s;
                        }
                    } else {
                        self.auto_neutral_timer_s -= dt;
                    }
                }
            }
            1 => {
                // `0x00537383..0x00537442`: Neutral sets `[state+0x58]` pedal swap (`brake > throttle`)
                // and shifts `1 -> 2` (`throttle > 0.9 && brake < 0.5`) or `1 -> 0` (`throttle < 0.5 && brake > 0.9`)
                // once `engine_rpm > engage_rpm` (`NGP!0x1005d0eb`: `5000.0 * MaxRPM / 7800.0`; vanilla `5000.0`).
                self.auto_reverse_pedal_swap = raw_brake > raw_throttle;
                let engage_rpm = if self.config.engine.is_ngp_engine {
                    5000.0 * (self.config.engine.rpm_limit / 7800.0)
                } else {
                    5000.0
                };
                if raw_throttle > 0.9
                    && raw_brake < 0.5
                    && self.auto_shift_hold_s <= 0.0
                    && engine_rpm > engage_rpm
                {
                    self.powertrain.request_shift(2);
                    self.state.target_gear = 2;
                    self.state.shift_cooldown_s = shift_window;
                    self.auto_shift_hold_s = self.config.drive.upshift_delay_s;
                } else if raw_throttle < 0.5
                    && raw_brake > 0.9
                    && self.auto_shift_hold_s <= 0.0
                    && engine_rpm > engage_rpm
                {
                    self.powertrain.request_shift(0);
                    self.state.target_gear = 0;
                    self.state.shift_cooldown_s = shift_window;
                    self.auto_shift_hold_s = self.config.drive.upshift_delay_s;
                }
            }
            _ => {
                // `0x00537447..0x00537452`: gears above 1st clear auto-neutral timer & reverse pedal swap.
                self.auto_neutral_timer_s = 0.0;
                self.auto_reverse_pedal_swap = false;
            }
        }

        // `0x00537459..0x00537481`: if the standstill state machine just commanded a shift, stop.
        if self.powertrain.current_gear != self.powertrain.target_gear {
            return;
        }

        // `0x00537487..0x00537559`: direct `engine_rpm` vs authored `upshift_rpm[g]` / `downshift_rpm[g]`
        // (`0.0` skips shifting via `ucomiss xmm1, 0.0; jnp`).
        let up_rpm = self
            .config
            .engine
            .upshift_rpm
            .get(cur_gear)
            .copied()
            .unwrap_or(0.0);
        // `0x00537110..0x00537154`: suppress upshift under low-speed wheelspin (`gear_engaged && 0 < |v| < 7.0`).
        let wheelspin_suppress = self.powertrain.gear_engaged && v_abs > 0.0 && v_abs < 7.0;
        if up_rpm != 0.0
            && cur_gear < max_gear
            && engine_rpm > up_rpm
            && self.auto_shift_hold_s <= 0.0
            && !wheelspin_suppress
        {
            let next_gear = cur_gear + 1;
            self.powertrain.request_shift(next_gear);
            self.state.target_gear = next_gear;
            self.state.shift_cooldown_s = shift_window;
            self.auto_shift_hold_s = self.config.drive.upshift_delay_s;
            return;
        }

        let down_rpm = self
            .config
            .engine
            .downshift_rpm
            .get(cur_gear)
            .copied()
            .unwrap_or(0.0);
        if down_rpm != 0.0
            && cur_gear > 0
            && engine_rpm < down_rpm
            && self.auto_shift_hold_s <= 0.0
        {
            let prev_gear = cur_gear - 1;
            self.powertrain.request_shift(prev_gear);
            self.state.target_gear = prev_gear;
            self.state.shift_cooldown_s = shift_window;
            self.auto_shift_hold_s = self.config.drive.downshift_delay_s;
            return;
        }

        // `0x0053755f..0x0053758e`: decrement `[state+0x2c]` only when no shift occurred on this tick.
        if self.auto_shift_hold_s > 0.0 {
            self.auto_shift_hold_s = (self.auto_shift_hold_s - dt).max(0.0);
        }
    }
}

/// Computes `(center_min_radius, shoulder_min_radius)` from NGP 7.5 wheel geometry
/// (`NGP!0x1003f640`: `DAT_10185444 = 0.15 + delta`, `DAT_10185448 = 0.20 + delta`) and 4-quadrant
/// rim bend/collapse damage sampled at `spin_angle` (`RBR!0x005396e0`, `0x00539660`).
///
/// Provenance: rbr_sse_non4gb:0x005396e0, ngp_dll:0x1003f640
#[must_use]
pub fn compute_wheel_rim_floor_radii(
    carcass_radius: f32,
    tread_depth: f32,
    spin_angle: f32,
    radial_quad_dmg: [f32; 4],
    axial_quad_dmg: [f32; 4],
) -> (f32, f32) {
    let r_wheel = if carcass_radius.is_finite() && tread_depth.is_finite() {
        (carcass_radius + tread_depth).clamp(0.18, 0.60)
    } else {
        0.315
    };
    let delta = r_wheel - 0.315;
    let rim_collapsed = (0.15 + delta).max(0.05);
    let rim_intact = (0.20 + delta).max(rim_collapsed);
    let angle = if spin_angle.is_finite() {
        spin_angle.rem_euclid(std::f32::consts::TAU)
    } else {
        0.0
    };
    let q_f = angle * (4.0 / std::f32::consts::TAU);
    let q0 = (q_f as usize) & 3;
    let q1 = (q0 + 1) & 3;
    let frac = (q_f - q_f.floor()).clamp(0.0, 1.0);
    let interp_quad = |arr: [f32; 4]| -> f32 {
        let d0 = if arr[q0].is_finite() {
            arr[q0].clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d1 = if arr[q1].is_finite() {
            arr[q1].clamp(0.0, 1.0)
        } else {
            0.0
        };
        d0 + (d1 - d0) * frac
    };
    // Exact `RBR!0x00539719..0x0053978b` (`A2-O6-3`): `center_min` (`[esi+0xd70]`) reads radial
    // `[CWheelDamage+0x14]`, while `shoulder_min` (`[esi+0xd74]`) reads axial `[CWheelDamage+0x24]`
    // interpolating toward `[0x795e50] = 0.0f` with NO `0.05 m` floor.
    let dmg0 = interp_quad(radial_quad_dmg);
    let dmg1 = interp_quad(axial_quad_dmg);
    let center_min = rim_intact + (rim_collapsed - rim_intact) * dmg0;
    let shoulder_min = ((1.0 - dmg1) * rim_intact).max(0.0);
    (center_min, shoulder_min)
}

/// Evaluates one wheel ground ray per `RBR!0x0053d460` + `NGP!0x1005e920` (soil thickness,
/// solid-ground offset, multi-layer road microbump sine wave, outer-radius rejection, and
/// hard rim-floor clamping).
///
/// Returns `(hit, d_loose, d_contact_radius, rim_bottomed)` where `d_loose` is the unclamped
/// hub-to-ground distance for vertical suspension/bumpstop loading and `d_contact_radius` is
/// clamped `>= min_r` per `RBR!0x0053d4a1..0x0053d50c` (`[contact+0x64]`).
fn probe_single_wheel_ray(
    stage: &StageCollision,
    origin_world: Vec3,
    body_up: Vec3,
    eff_r: f32,
    min_r: f32,
) -> Option<(crate::collision::SurfaceHit, f32, f32, bool)> {
    let cast_above = 0.45f32;
    let ray_start = origin_world + body_up * cast_above;
    let ray_len = cast_above + eff_r + 0.20;
    let ray_end = ray_start - body_up * ray_len;
    let hit = stage.raycast_segment(ray_start, ray_end)?;
    let d_raw = hit.t * ray_len - cast_above;

    let mut sine_term = 0.0f32;
    for (period, amp) in hit.bump_layers {
        if amp > 1e-6 && period > 1e-4 {
            let r = std::f32::consts::TAU / period;
            let s1 = f64::from(r * hit.position.y).sin() as f32;
            let s2 = f64::from(r * hit.position.x).sin() as f32;
            sine_term += (s1 + s2) * amp;
        }
    }
    let surface_offset =
        hit.material.solid_ground_offset + hit.material.soil_thickness + sine_term;
    let d_loose = d_raw - surface_offset;
    if !d_loose.is_finite() || d_loose > eff_r {
        return None;
    }
    let rim_bottomed = d_loose < min_r;
    let d_contact_radius = d_loose.max(min_r);
    Some((hit, d_loose, d_contact_radius, rim_bottomed))
}

/// Reconstructs the blended wheel contact normal across two laterally separated ray hits
/// (`h_inner` at `-l_axis`, `h_outer` at `+l_axis`) per `RBR!0x00539290`: projects ray normals
/// onto wheel forward `F = U × L`, takes `n_F = max_abs(n_a·F, n_b·F)`, and **replaces** the
/// `(L, U)` plane components with the unit perpendicular to the actual 3D contact chord
/// `h_outer.position - h_inner.position` so banked roads are never double-counted and body roll /
/// camber on flat ground produces exact `0°` lateral tilt.
///
/// Provenance: rbr_sse_non4gb:0x00539290
fn reconstruct_three_ray_secant_normal(
    h_inner: &crate::collision::SurfaceHit,
    h_outer: &crate::collision::SurfaceHit,
    spin_axis_world: Vec3,
    body_up: Vec3,
) -> Vec3 {
    let u_axis = body_up.normalize_or(Vec3::Z);
    let l_axis = (spin_axis_world - u_axis * spin_axis_world.dot(u_axis))
        .normalize_or(spin_axis_world.normalize_or(Vec3::X));
    let f_axis = u_axis.cross(l_axis).normalize_or(Vec3::Y);

    let avg_n = (h_inner.normal + h_outer.normal).normalize_or(u_axis);
    let n_fa = h_inner.normal.dot(f_axis);
    let n_fb = h_outer.normal.dot(f_axis);
    let n_f = if n_fa.abs() >= n_fb.abs() { n_fa } else { n_fb }.clamp(-0.98, 0.98);
    let perp = (1.0 - n_f * n_f).max(0.0).sqrt();

    let chord = h_outer.position - h_inner.position;
    let dl = chord.dot(l_axis);
    let du = chord.dot(u_axis);
    if !dl.is_finite() || !du.is_finite() || dl.abs() <= 1e-5 {
        return avg_n;
    }
    let mut sec_dir = (l_axis * (-du) + u_axis * dl).normalize_or(u_axis);
    if sec_dir.dot(u_axis) < 0.0 {
        sec_dir = -sec_dir;
    }
    let n_rec = (f_axis * n_f + sec_dir * perp).normalize_or(avg_n);
    if n_rec.is_finite() && n_rec.dot(u_axis) > 0.2 {
        n_rec
    } else {
        avg_n
    }
}

/// Casts 3 parallel wheel rays (`hub - spin_axis * (tyre_width * 0.5)`, `hub`,
/// `hub + spin_axis * (tyre_width * 0.5)`) and blends contact distance & lateral kerb/rut normal
/// per `RBR!0x00539180`, `0x0053d460`, `0x0053d520`, and `0x00539290`.
///
/// Returns `(hit, d_loose, d_contact_radius, rim_bottomed)`.
///
/// Provenance: rbr_sse_non4gb:0x00539180, rbr_sse_non4gb:0x0053d460, rbr_sse_non4gb:0x0053d520, rbr_sse_non4gb:0x00539290
#[allow(clippy::too_many_arguments)]
pub fn probe_wheel_three_ray_contact(
    stage: &StageCollision,
    hub_world: Vec3,
    spin_axis_world: Vec3,
    body_up: Vec3,
    tyre_width: f32,
    eff_r: f32,
    center_min_r: f32,
    shoulder_min_r: f32,
) -> Option<(crate::collision::SurfaceHit, f32, f32, bool)> {
    let safe_tw = if tyre_width.is_finite() {
        tyre_width
    } else {
        0.20
    };
    let safe_eff_r = if eff_r.is_finite() && eff_r > 0.05 {
        eff_r
    } else {
        0.315
    };
    let safe_c_min = if center_min_r.is_finite() {
        center_min_r.clamp(0.05, safe_eff_r)
    } else {
        0.15f32.min(safe_eff_r)
    };
    let safe_s_min = if shoulder_min_r.is_finite() {
        shoulder_min_r.clamp(0.0, safe_eff_r)
    } else {
        0.15f32.min(safe_eff_r)
    };
    let half_w = (safe_tw * 0.5).clamp(0.06, 0.22);
    let hit_in = probe_single_wheel_ray(
        stage,
        hub_world - spin_axis_world * half_w,
        body_up,
        safe_eff_r,
        safe_s_min,
    );
    let hit_c = probe_single_wheel_ray(stage, hub_world, body_up, safe_eff_r, safe_c_min);
    let hit_out = probe_single_wheel_ray(
        stage,
        hub_world + spin_axis_world * half_w,
        body_up,
        safe_eff_r,
        safe_s_min,
    );

    let blend_pair = |h_inner: crate::collision::SurfaceHit,
                      d_inner: f32,
                      rc_inner: f32,
                      rb_inner: bool,
                      h_outer: crate::collision::SurfaceHit,
                      d_outer: f32,
                      rc_outer: f32,
                      rb_outer: bool| {
        let mut blended = if d_outer < d_inner {
            h_outer.clone()
        } else {
            h_inner.clone()
        };
        blended.position = 0.5 * (h_inner.position + h_outer.position);
        blended.normal =
            reconstruct_three_ray_secant_normal(&h_inner, &h_outer, spin_axis_world, body_up);
        (
            blended,
            0.5 * (d_inner + d_outer),
            0.5 * (rc_inner + rc_outer),
            rb_inner || rb_outer,
        )
    };

    match (hit_in, hit_c, hit_out) {
        (Some((h_in, d_in, rc_in, rb_in)), c_opt, Some((h_out, d_out, rc_out, rb_out))) => {
            let avg_shoulders = 0.5 * (d_in + d_out);
            if let Some((h_c, d_c, rc_c, rb_c)) = c_opt
                && d_c < avg_shoulders - 1e-5
            {
                return Some((h_c, d_c, rc_c, rb_c));
            }
            Some(blend_pair(
                h_in, d_in, rc_in, rb_in, h_out, d_out, rc_out, rb_out,
            ))
        }
        // `RBR!0x0053d520` (`0x53db7f..0x53dc13`): single shoulder + center blends `0.5*(d_c+d_s)`
        // + secant normal whenever the hitting shoulder is closer (`d_s < d_c`).
        (Some((h_in, d_in, rc_in, rb_in)), Some((h_c, d_c, rc_c, rb_c)), None) => {
            if d_in < d_c - 1e-5 {
                Some(blend_pair(
                    h_in, d_in, rc_in, rb_in, h_c, d_c, rc_c, rb_c,
                ))
            } else {
                Some((h_c, d_c, rc_c, rb_c))
            }
        }
        (None, Some((h_c, d_c, rc_c, rb_c)), Some((h_out, d_out, rc_out, rb_out))) => {
            if d_out < d_c - 1e-5 {
                Some(blend_pair(
                    h_c, d_c, rc_c, rb_c, h_out, d_out, rc_out, rb_out,
                ))
            } else {
                Some((h_c, d_c, rc_c, rb_c))
            }
        }
        (None, Some(c), None) => Some(c),
        // `RBR!0x0053d520` (`0x53db9a..0x53dbc7`): single-shoulder-only averages with outer radius
        // `0.5 * (eff_r + d_s)` (half vertical load when hanging off an edge/ditch).
        (Some((h_s, d_s, rc_s, rb_s)), None, None) | (None, None, Some((h_s, d_s, rc_s, rb_s))) => {
            Some((h_s, 0.5 * (safe_eff_r + d_s), 0.5 * (safe_eff_r + rc_s), rb_s))
        }
        (None, None, None) => None,
    }
}

/// Convenience helper: computes a synthetic flat-ground [`StageCollision`] at height `z = 0.0`
/// for deterministic unit testing of vehicle dynamics without external files.
#[must_use]
pub fn flat_test_stage(surface_id: u8) -> StageCollision {
    flat_test_stage_with_surfaces(surface_id, SurfaceDatabase::default())
}

/// Computes a synthetic flat-ground [`StageCollision`] at height `z = 0.0` backed by an explicit
/// [`SurfaceDatabase`] (e.g. loaded from `Plugins/NGP.dll` + `physics.rbz`).
#[must_use]
pub fn flat_test_stage_with_surfaces(
    surface_id: u8,
    surfaces: SurfaceDatabase,
) -> StageCollision {
    use rbr_formats::col::{Aabb, BvhNode, BvhNodeKind, ColChunk, ColFile, ColTriangle};
    use rbr_formats::mat::{MaterialMapTile, MaterialSet};

    let s = 2000.0f32;
    let chunk = ColChunk {
        file_offset: 0,
        version: 4,
        kind: 1,
        tree_path: 0,
        vertices: vec![[-s, -s, 0.0], [s, -s, 0.0], [s, s, 0.0], [-s, s, 0.0]],
        bvh_nodes: vec![BvhNode {
            aabb: Aabb {
                min: [-s, -s, -0.5],
                max: [s, s, 0.5],
            },
            flags_raw: 2,
            kind: BvhNodeKind::Leaf {
                first_tri: 0,
                tri_count: 2,
            },
        }],
        triangles: vec![
            ColTriangle {
                indices: [0, 1, 2],
                flags_raw: 0,
                material_maps: [0, 0],
                packed_uvs: [0; 6],
            },
            ColTriangle {
                indices: [0, 2, 3],
                flags_raw: 0,
                material_maps: [0, 0],
                packed_uvs: [0; 6],
            },
        ],
        has_brake_wall: false,
        brake_wall: None,
        water_volumes: Vec::new(),
        wet_water_volumes: Vec::new(),
    };
    let mat_set = MaterialSet {
        name: "standard dry new".to_string(),
        maps: vec![MaterialMapTile {
            width: 16,
            height: 16,
            cells: [surface_id; 256],
        }],
    };
    StageCollision::from_parts(
        ColFile {
            root: chunk,
            subchunks: Vec::new(),
        },
        Some(mat_set),
        surfaces,
    )
}

/// Evaluates retail `CHingedRigidBody` plastic-deformable deadband stop spring torque
/// (`rbr_sse_non4gb:0x0051cf10`, `0x0051ea80`):
/// - Symmetric deadband `[*spring_pos - span, *spring_pos + span]`
/// - Overshoot past `±max_displacement` plastically drags `*spring_pos`
/// - Returns `-stiffness * disp - damping * omega` when outside deadband, else `0.0`.
///
/// Provenance: rbr_sse_non4gb:0x0051cf10, rbr_sse_non4gb:0x0051ea80
pub fn hinged_stop_spring_torque(
    stop: &HingedStopSpringConfig,
    angle: f32,
    omega: f32,
    spring_pos: &mut f32,
) -> f32 {
    if stop.spring_type != 2 || stop.stiffness <= 0.0 || !angle.is_finite() || !omega.is_finite() {
        return 0.0;
    }
    let span = stop.span.max(0.0);
    let max_disp = stop.max_displacement.max(0.0);
    let lo = *spring_pos - span;
    let hi = *spring_pos + span;
    let disp = if angle < lo {
        let mut d = angle - lo;
        if d < -max_disp {
            d = -max_disp;
            *spring_pos = angle + span - d;
        }
        d
    } else if angle > hi {
        let mut d = angle - hi;
        if d > max_disp {
            d = max_disp;
            *spring_pos = angle - span - d;
        }
        d
    } else {
        0.0
    };
    if disp != 0.0 {
        -stop.stiffness * disp - stop.damping * omega
    } else {
        0.0
    }
}

/// Builds the 3x3 rotation matrix from hinged panel body frame (`BF`) to parent car reference
/// frame (`RF` / `_VF`) at hinge angle `angle` (`rbr_sse_non4gb:0x0051d160`, `0x0051da60`).
///
/// Provenance: rbr_sse_non4gb:0x0051d160, rbr_sse_non4gb:0x0051da60
#[must_use]
pub fn hinged_frame_rot_bf_to_rf(cfg: &HingedBodyConfig, angle: f32) -> Mat3 {
    let u_rf = cfg.hinge_axis_rf.normalize_or(Vec3::X);
    let z_rf_proj = cfg.zero_axis_rf - u_rf * cfg.zero_axis_rf.dot(u_rf);
    let z_rf = z_rf_proj.normalize_or(if u_rf.y.abs() < 0.9 { Vec3::Y } else { Vec3::Z });
    let v_rf = u_rf.cross(z_rf);

    let u_bf = cfg.hinge_axis_bf.normalize_or(Vec3::X);
    let z_bf_proj = cfg.zero_axis_bf - u_bf * cfg.zero_axis_bf.dot(u_bf);
    let z_bf = z_bf_proj.normalize_or(if u_bf.y.abs() < 0.9 { Vec3::Y } else { Vec3::Z });
    let v_bf = u_bf.cross(z_bf);

    let r0 = Mat3::from_cols(u_rf, z_rf, v_rf) * Mat3::from_cols(u_bf, z_bf, v_bf).transpose();
    Mat3::from_axis_angle(u_rf, angle) * r0
}

/// Evaluates retail `CHingedRigidBody` aerodynamic flap torque around the hinge axis
/// (`rbr_sse_non4gb:0x0051cff0`).
///
/// Provenance: rbr_sse_non4gb:0x0051cff0
#[must_use]
pub fn hinged_aero_flap_torque(
    cfg: &HingedBodyConfig,
    angle: f32,
    car_vel_rf: Vec3,
    air_density: f32,
) -> f32 {
    if cfg.face_area <= 0.0 || !car_vel_rf.is_finite() {
        return 0.0;
    }
    let v_air_rf = -car_vel_rf;
    let speed = v_air_rf.length();
    if speed < 1.0e-4 {
        return 0.0;
    }
    let v_unit = v_air_rf / speed;
    let r_bf_to_rf = hinged_frame_rot_bf_to_rf(cfg, angle);
    let r_com_rf = r_bf_to_rf * (-cfg.hinge_point_bf);
    let n_face_rf = r_bf_to_rf * cfg.face_normal_bf;
    let density_scale = if air_density.is_finite() && air_density > 0.0 {
        air_density / NGP_REF_AIR_DENSITY
    } else {
        1.0
    };
    let f_mag = 0.5 * density_scale * (v_unit.dot(n_face_rf) * cfg.face_area).abs() * speed * speed;
    let f_aero_rf = v_unit * f_mag;
    let u_rf = cfg.hinge_axis_rf.normalize_or(Vec3::X);
    r_com_rf.cross(f_aero_rf).dot(u_rf)
}

/// Evaluates effective parent acceleration at the hinge pivot in car `_VF` frame
/// (`rbr_sse_non4gb:0x0051e1d0`: `a_parent + g_up + alpha × r_hinge + omega × (omega × r_hinge)`).
///
/// Provenance: rbr_sse_non4gb:0x0051e1d0
#[must_use]
pub fn hinged_parent_inertial_accel(
    cfg: &HingedBodyConfig,
    car_accel_rf: Vec3,
    car_omega_rf: Vec3,
    car_alpha_rf: Vec3,
    car_rot: Quat,
) -> Vec3 {
    let grav_rf = car_rot.conjugate() * Vec3::new(0.0, 0.0, 9.81);
    let r_h = cfg.hinge_point_rf;
    car_accel_rf + grav_rf + car_alpha_rf.cross(r_h) + car_omega_rf.cross(car_omega_rf.cross(r_h))
}

/// Advances one 1-DOF `CHingedRigidBody` integration substep (`rbr_sse_non4gb:0x0051ead0`,
/// `0x0051f950`, `0x0051f280`, `0x0051f350`), including:
/// - Parent inertial + gravity torque (`0x0051e1d0`)
/// - Linear torsional spring/damper + plastic-deformable `Spring0` deadband stop (`0x0051cf10`)
/// - Aerodynamic flap torque (`0x0051cff0`)
/// - `±0.3 N·m` Coulomb hinge friction + static stick + zero-crossing velocity snap
/// - `±10.0 rad/s` velocity clamp and `[HingeMinAngle, HingeMaxAngle]` restitution bounce
///
/// Returns `true` when hinge reaction impulse exceeds `2000.0 N·s` and `!cfg.break_chain`
/// (signaling detachment to a 6-DOF tumbling body via `0x0051fd00`).
///
/// Provenance: rbr_sse_non4gb:0x0051ead0, rbr_sse_non4gb:0x0051f280, rbr_sse_non4gb:0x0051f350,
/// rbr_sse_non4gb:0x0051f950
#[allow(clippy::too_many_arguments)]
pub fn step_hinged_panel_1dof(
    cfg: &HingedBodyConfig,
    angle: &mut f32,
    omega: &mut f32,
    spring_pos: &mut f32,
    car_vel_rf: Vec3,
    car_accel_rf: Vec3,
    car_omega_rf: Vec3,
    car_alpha_rf: Vec3,
    car_rot: Quat,
    air_density: f32,
    reaction_impulse_ns: f32,
    dt: f32,
) -> bool {
    if !dt.is_finite() || dt <= 0.0 {
        return false;
    }
    let u_rf = cfg.hinge_axis_rf.normalize_or(Vec3::X);
    let r_bf_to_rf = hinged_frame_rot_bf_to_rf(cfg, *angle);
    let r_com_rf = r_bf_to_rf * (-cfg.hinge_point_bf);
    let a_eff_rf = hinged_parent_inertial_accel(cfg, car_accel_rf, car_omega_rf, car_alpha_rf, car_rot);
    let mass = 1.0 / cfg.inverse_mass.max(1.0e-4);

    let tau_inertial = -mass * r_com_rf.cross(a_eff_rf).dot(u_rf);
    let tau_spring = cfg.spring_rate * (cfg.default_angle - *angle) - cfg.damping * *omega;
    let tau_stop = hinged_stop_spring_torque(&cfg.stop_spring, *angle, *omega, spring_pos);
    let tau_aero = hinged_aero_flap_torque(cfg, *angle, car_vel_rf, air_density);

    let mut tau = tau_inertial + tau_spring + tau_stop + tau_aero;
    // Exact `0x0051ead0` `±0.3 N·m` Coulomb hinge friction + static stick.
    const COULOMB_NM: f32 = 0.3;
    if *omega > 0.0 {
        tau -= COULOMB_NM;
    } else if *omega < 0.0 {
        tau += COULOMB_NM;
    } else if tau.abs() < COULOMB_NM {
        tau = 0.0;
    } else {
        tau -= COULOMB_NM * tau.signum();
    }

    let inertia = if cfg.inertia_hinge_axis > 0.0 {
        cfg.inertia_hinge_axis
    } else {
        0.1
    };
    let alpha = tau / inertia - u_rf.dot(car_alpha_rf);
    let mut w_next = (*omega + alpha * dt).clamp(-10.0, 10.0);
    // Zero-crossing Coulomb snap (`0x0051f950`).
    if *omega != 0.0 && (*omega * w_next) <= 0.0 {
        w_next = 0.0;
    }
    let mut a_next = *angle + w_next * dt;
    // Exact angle clamp & restitution bounce (`0x0051f280`).
    if a_next < cfg.min_angle {
        a_next = cfg.min_angle;
        if w_next < 0.0 {
            w_next *= -cfg.restitution;
        }
    } else if a_next > cfg.max_angle {
        a_next = cfg.max_angle;
        if w_next > 0.0 {
            w_next *= -cfg.restitution;
        }
    }
    *angle = a_next;
    *omega = w_next;

    !cfg.break_chain && reaction_impulse_ns.is_finite() && reaction_impulse_ns > 2_000.0
}

#[cfg(test)]
mod snapshot_tests {
    use super::*;
    use crate::surface::StageSurface;
    use rbr_formats::lsp::LspDocument;

    #[test]
    fn vehicle_snapshot_restore_bit_exact_determinism() {
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "SnapshotTest".into(),
            StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        let drive_in = CarInputs {
            throttle: 0.85,
            steer: 0.18,
            auto_shift: true,
            ..CarInputs::default()
        };
        for _ in 0..300 {
            sim.step_fixed_once(&stage, drive_in);
        }
        // Exercise damage, knocked props, and wiper state in the snapshot.
        sim.state.damage.deform_zones[3] = 0.42;
        sim.state.damage.deform_revision = 5;
        sim.knocked_props.insert(42);
        sim.wiper_active = true;
        sim.wiper_phase = 1.25;
        sim.wiper_stroke_event = Some(true);

        let snap = sim.capture_snapshot();

        // Advance 600 substeps with mixed throttle/brake/steer.
        for i in 0..600 {
            let inp = CarInputs {
                throttle: if i < 420 { 0.9 } else { 0.0 },
                brake: if i >= 420 { 0.65 } else { 0.0 },
                steer: ((i as f32) * 0.02).sin() * 0.35,
                auto_shift: true,
                ..CarInputs::default()
            };
            sim.step_fixed_once(&stage, inp);
        }
        let fp1 = sim.state.fingerprint();
        let pt1_omega = sim.powertrain.engine_omega.to_bits();
        let brake1_temp = sim.powertrain.brake_surf_temp_k[0].to_bits();
        let tyre1_temp = sim.tyre_states[0].tread_temp_k.to_bits();

        // Change live user preferences (must survive restore).
        sim.ffb_settings.gain = 1.45;
        sim.set_weather_conditions(0.5, 0.0);
        sim.restore_snapshot(&snap);

        assert!((sim.ffb_settings.gain - 1.45).abs() < 1e-6);
        assert!((sim.road_wetness - 0.5).abs() < 1e-6);
        assert!((sim.state.road_wetness - 0.5).abs() < 1e-6);
        assert!(sim.take_wiper_stroke().is_none());
        assert_eq!(sim.knocked_props.len(), 1);
        assert!(sim.knocked_props.contains(&42));
        assert_eq!(sim.state.damage.deform_revision, 5);

        // Restore original dryness so the physics replay matches the first run bit-for-bit.
        sim.set_weather_conditions(0.0, 0.0);
        sim.restore_snapshot(&snap);
        for i in 0..600 {
            let inp = CarInputs {
                throttle: if i < 420 { 0.9 } else { 0.0 },
                brake: if i >= 420 { 0.65 } else { 0.0 },
                steer: ((i as f32) * 0.02).sin() * 0.35,
                auto_shift: true,
                ..CarInputs::default()
            };
            sim.step_fixed_once(&stage, inp);
        }
        let fp2 = sim.state.fingerprint();
        assert_eq!(fp1, fp2);
        assert_eq!(pt1_omega, sim.powertrain.engine_omega.to_bits());
        assert_eq!(brake1_temp, sim.powertrain.brake_surf_temp_k[0].to_bits());
        assert_eq!(tyre1_temp, sim.tyre_states[0].tread_temp_k.to_bits());
    }

    #[test]
    fn vehicle_update_propagates_substep_shift_crunch_and_preserves_clutch_bite_across_rewind() {
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "CrunchSubstepTest".into(),
            StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        // Accelerate to ~10 m/s in 1st gear (explicitly engaged from retail Neutral spawn).
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        for _ in 0..300 {
            sim.step_fixed_once(
                &stage,
                CarInputs {
                    throttle: 1.0,
                    auto_shift: false,
                    ..CarInputs::default()
                },
            );
        }
        assert!(sim.state.forward_speed_mps > 5.0);
        let snap = sim.capture_snapshot();

        // Slam Reverse via direct_gear during a 1/60 s frame (5 substeps @ 300 Hz):
        // substep 0 crunches and drops to Neutral; VehicleSim::update MUST preserve `last_shift_crunched`.
        sim.update(
            &stage,
            CarInputs {
                manual_clutch: true,
                direct_gear: Some(0),
                ..CarInputs::default()
            },
            1.0 / 60.0,
        );
        assert!(
            sim.state.last_shift_crunched,
            "VehicleSim::update must OR substep last_shift_crunched across 60 FPS substeps"
        );

        // User clutch-bite preference must survive restore_snapshot cleanly.
        sim.set_clutch_bite(ClutchBiteMode::Synchro, 0.60);
        sim.restore_snapshot(&snap);
        assert_eq!(sim.powertrain.clutch_bite_mode, ClutchBiteMode::Synchro);
        assert!((sim.powertrain.clutch_bite_threshold - 0.60).abs() < 1e-6);
        assert!(!sim.state.gear_grinding);

        // Audit B F-3: Stage Restart (`reset`) & Sector Jump (`reset_to_pose(..., true)`) must also
        // preserve user clutch-bite mode and threshold instead of resetting to Normal/0.50.
        sim.set_clutch_bite(ClutchBiteMode::Dogbox, 0.68);
        sim.reset(&stage);
        assert_eq!(sim.powertrain.clutch_bite_mode, ClutchBiteMode::Dogbox);
        assert!((sim.powertrain.clutch_bite_threshold - 0.68).abs() < 1e-6);

        // Audit B F-6: `restore_snapshot` clears stale `last_shift_crunched` from crunch-tick snapshots.
        let mut crunch_snap = snap;
        crunch_snap.powertrain.last_shift_crunched = true;
        crunch_snap.state.last_shift_crunched = true;
        sim.restore_snapshot(&crunch_snap);
        assert!(!sim.powertrain.last_shift_crunched);
        assert!(!sim.state.last_shift_crunched);
    }

    #[test]
    fn heldout_rerbr_round2_tyre_moment_and_axle_alpha_rp2_1() {
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "Rp21PitchTest".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let stage = flat_test_stage(0);

        // 1. Grounded WOT launch: positive forward drive force produces nose-up squat
        //    (`angular_vel_phys.x < 0` around `+X = body_left`), proving `-F_long * eff_r - 0.7 * alpha_w`
        //    is NOT cancelled by a bogus `+wheel_drive_torque` inside `m_tyre_world`.
        let mut sim_wot = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        for _ in 0..120 {
            sim_wot.step_fixed_once(&stage, CarInputs::default());
        }
        sim_wot.powertrain.current_gear = 2;
        sim_wot.powertrain.target_gear = 2;
        sim_wot.state.angular_vel_phys = Vec3::ZERO;
        for _ in 0..30 {
            sim_wot.step_fixed_once(
                &stage,
                CarInputs {
                    throttle: 1.0,
                    auto_shift: true,
                    ..CarInputs::default()
                },
            );
        }
        assert!(
            sim_wot.state.angular_vel_phys.x < -0.02,
            "RP2-1: WOT acceleration must pitch nose up (angular_vel.x < 0), got {:?}",
            sim_wot.state.angular_vel_phys
        );

        // 2. Airborne wheel at rev-clamp (saturated `omega = 280 rad/s` => `alpha_w = 0`,
        //    while `wheel_drive_torque > 0` under WOT vs 0 under neutral/coast):
        //    differential pitch velocity between WOT and coast MUST be ~0 (proving `-0.7 * alpha_w`
        //    is used instead of `-0.7 * wheel_drive_torque`), whereas accelerating airborne wheels
        //    (`omega = 0`, `alpha_w > 0`) MUST produce negative (nose-up) differential pitch!
        let run_airborne = |init_omega: f32, throttle: f32, steps: usize| {
            let mut sim = VehicleSim::new(
                cfg.clone(),
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage,
                Vec3::new(0.0, 0.0, 50.0),
                Vec3::NEG_Y,
            );
            for w in &mut sim.state.wheels {
                w.angular_velocity = init_omega;
            }
            sim.state.angular_vel_phys = Vec3::ZERO;
            sim.powertrain.current_gear = 2;
            sim.powertrain.target_gear = 2;
            sim.powertrain.gear_engaged = true;
            sim.powertrain.engine_omega = 400.0;
            for _ in 0..steps {
                sim.step_fixed_once(
                    &stage,
                    CarInputs {
                        throttle,
                        manual_clutch: true,
                        clutch: 0.0,
                        ..CarInputs::default()
                    },
                );
            }
            sim.state.angular_vel_phys.x
        };
        let air_sat_wot = run_airborne(280.0, 1.0, 1);
        let air_sat_coast = run_airborne(280.0, 0.0, 1);
        assert!(
            (air_sat_wot - air_sat_coast).abs() < 1e-5,
            "RP2-1: saturated airborne wheels (alpha_w == 0) must not inject drive-torque pitch: wot={air_sat_wot:.6}, coast={air_sat_coast:.6}"
        );

        let air_accel_wot = run_airborne(0.0, 1.0, 10);
        let air_accel_coast = run_airborne(0.0, 0.0, 10);
        assert!(
            (air_accel_wot - air_accel_coast) < -1e-3,
            "RP2-1: accelerating airborne wheels (alpha_w > 0) must pitch nose up via -0.7 * alpha_w: wot={air_accel_wot:.6}, coast={air_accel_coast:.6}"
        );
    }

    #[test]
    fn retail_wheel_gyroscopic_precession_signs_magnitude_and_ffb_isolation() {
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let mut cfg = CarPhysicsConfig::from_documents(
            "GyroTest".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let stage = flat_test_stage(0);
        // Zero camber/toe so `wheel_left_vf` is pure +X for exact analytical cross-product checks.
        for w in &mut cfg.wheels {
            w.strut.valid = false;
        }
        let inv_i = cfg.inertia_diag.recip();

        // 1. Body-yaw precession: forward-spinning wheels (+100 rad/s) + left yaw (+1 rad/s Z)
        //    -> tau_gyro = -(+1 Z) x (4 * 0.14 * 100 * +X) = -56.0 N*m * Y (outward right roll).
        let run_gyro_tick = |wheel_omegas: [f32; 4], init_ang_vel: Vec3| -> Vec3 {
            let mut sim = VehicleSim::new(
                cfg.clone(),
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage,
                Vec3::new(0.0, 0.0, 20.0),
                Vec3::NEG_Y,
            );
            sim.state.cog_pos_phys.z = 20.0;
            sim.state.car_origin_phys.z = 20.0;
            sim.state.angular_vel_phys = init_ang_vel;
            for (i, w) in sim.state.wheels.iter_mut().enumerate() {
                w.angular_velocity = wheel_omegas[i];
            }
            sim.powertrain.current_gear = 1; // Neutral
            sim.powertrain.target_gear = 1;
            sim.powertrain.gear_engaged = true;
            sim.step_fixed_once(&stage, CarInputs::default());
            sim.state.angular_vel_phys - init_ang_vel
        };

        let dw_yaw_spin = run_gyro_tick([100.0; 4], Vec3::new(0.0, 0.0, 1.0));
        let dw_yaw_zero = run_gyro_tick([0.0; 4], Vec3::new(0.0, 0.0, 1.0));
        let expected_dw_y = -(4.0 * 0.14 * 100.0 * 1.0) * inv_i.y * FIXED_DT;
        assert!(
            dw_yaw_zero.y.abs() < 1e-6,
            "zero wheel spin must have zero gyro roll: {dw_yaw_zero:?}"
        );
        assert!(
            ((dw_yaw_spin.y - expected_dw_y) / expected_dw_y).abs() < 1e-3,
            "yaw precession delta_omega_y={:.6} expected={expected_dw_y:.6}",
            dw_yaw_spin.y
        );

        // 2. Roll-to-yaw precession: forward spin + right roll (-1 rad/s Y) -> negative yaw (-Z).
        let dw_roll_spin = run_gyro_tick([100.0; 4], Vec3::new(0.0, -1.0, 0.0));
        let expected_dw_z = -(4.0 * 0.14 * 100.0 * 1.0) * inv_i.z * FIXED_DT;
        assert!(
            ((dw_roll_spin.z - expected_dw_z) / expected_dw_z).abs() < 1e-3,
            "roll-to-yaw precession delta_omega_z={:.6} expected={expected_dw_z:.6}",
            dw_roll_spin.z
        );

        // 3. Pure pitch (+1 rad/s X) parallel to spin axis (+X) -> zero gyro torque.
        let dw_pitch_spin = run_gyro_tick([100.0; 4], Vec3::new(1.0, 0.0, 0.0));
        let dw_pitch_zero = run_gyro_tick([0.0; 4], Vec3::new(1.0, 0.0, 0.0));
        assert!(
            (dw_pitch_spin.y - dw_pitch_zero.y).abs() < 1e-5
                && (dw_pitch_spin.z - dw_pitch_zero.z).abs() < 1e-5,
            "pure pitch must produce zero gyro roll/yaw: spin={dw_pitch_spin:?} zero={dw_pitch_zero:?}"
        );

        // 4. Front steering-rate gyroscopic coupling & FFB isolation (`0x0053aef0` + `0x0053e78a`)
        //    using a valid synthetic rear-steer MacPherson strut geometry.
        let mut steer_cfg = cfg.clone();
        steer_cfg.rack_sign_for_left = -1.0;
        steer_cfg.max_steering_lock = 1.0;
        steer_cfg.steering_rack_ratio = 0.04;
        for (i, w) in steer_cfg.wheels.iter_mut().enumerate() {
            let side = if i % 2 == 0 { 1.0f32 } else { -1.0 };
            let y_ax = if i < 2 { -1.25f32 } else { 1.25 };
            w.is_steered = i < 2;
            w.strut = crate::car_config::StrutKinematicsConfig {
                valid: true,
                is_left: i % 2 == 0,
                is_steered: i < 2,
                top_mount_vf: Vec3::new(side * 0.65, y_ax, 0.55),
                joint_mount_vf: Vec3::new(side * 0.30, y_ax, 0.0),
                joint_axis_vf: Vec3::NEG_Y,
                wishbone_len: 0.35,
                wishbone_sign: side,
                steer_mount_vf: Vec3::new(side * 0.25, y_ax + 0.12, 0.0),
                steer_axis_vf: Vec3::X,
                steer_rod_len: 0.40,
                steer_sign: side,
                rod_mount_sf: Vec3::new(0.0, 0.12, 0.0),
                hub_point_sf: Vec3::new(0.0, 0.0, 0.0),
                strut_dim_x: 0.0,
                strut_dim_z_eff: 0.55,
                wheel_axis_inclination: 0.0,
                hub_offset: 0.0,
            };
        }
        let run_steer = |front_omega: f32| -> (f32, f32) {
            let mut sim = VehicleSim::new(
                steer_cfg.clone(),
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage,
                Vec3::new(0.0, 0.0, 20.0),
                Vec3::NEG_Y,
            );
            sim.state.cog_pos_phys.z = 20.0;
            sim.state.car_origin_phys.z = 20.0;
            sim.state.angular_vel_phys = Vec3::ZERO;
            sim.state.wheels[0].angular_velocity = front_omega;
            sim.state.wheels[1].angular_velocity = front_omega;
            sim.state.wheels[2].angular_velocity = 0.0;
            sim.state.wheels[3].angular_velocity = 0.0;
            sim.powertrain.current_gear = 1;
            sim.powertrain.target_gear = 1;
            sim.powertrain.gear_engaged = true;
            sim.step_fixed_once(
                &stage,
                CarInputs {
                    steer: 1.0,
                    ..CarInputs::default()
                },
            );
            (sim.state.angular_vel_phys.y, sim.state.ffb_torque_nm)
        };
        let (roll_spin, ffb_spin) = run_steer(100.0);
        let (roll_zero, ffb_zero) = run_steer(0.0);
        assert!(
            roll_spin < roll_zero - 1e-4,
            "active left steering with forward-spinning fronts must inject outward right-roll gyro (delta_omega_y < 0): spin={roll_spin:.6}, zero={roll_zero:.6}"
        );
        assert_eq!(
            ffb_spin, ffb_zero,
            "gyroscopic torque runs after kingpin projection and must not enter steering FFB"
        );
    }

    #[test]
    fn stage_start_tyre_and_brake_wear_persists_across_stage_restart_and_call_for_help() {
        let stage = flat_test_stage(0);
        let doc = LspDocument::parse_str("((\"PhysicsEngine\"))").expect("valid LSP");
        let cfg = CarPhysicsConfig::from_documents(
            "WearTest".into(),
            StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .expect("minimal CarPhysicsConfig");
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.5),
            Vec3::NEG_Y,
        );
        let incoming = StageWearState {
            tyre_sector_wear: [
                [0.25, 0.26, 0.27, 0.28, 0.29, 0.30, 0.31, 0.32],
                [0.10, 0.11, 0.12, 0.13, 0.14, 0.15, 0.16, 0.17],
                [0.40, 0.41, 0.42, 0.43, 0.44, 0.45, 0.46, 0.47],
                [0.50, 0.51, 0.52, 0.53, 0.54, 0.55, 0.56, 0.57],
            ],
            brake_wear: [0.33, 0.34, 0.21, 0.22],
        };
        sim.set_stage_start_wear(incoming);
        assert_eq!(sim.stage_wear(), incoming);
        assert_eq!(sim.state.wheels[0].tyre_sector_wear, incoming.tyre_sector_wear[0]);
        let lim = sim.config.drive.brake_fade.wear_limit.max(1.0);
        assert!(
            (sim.state.wheels[3].brake_wear - incoming.brake_wear[3] * lim).abs() < 1e-2 * lim,
            "live wheel brake_wear must be scaled to raw retail 0..wear_limit units (got {}, expected {})",
            sim.state.wheels[3].brake_wear,
            incoming.brake_wear[3] * lim
        );
        // A small raw retail brake counter increment (`1.5e7` = 1% of `1.5e9`) must report ~0.01,
        // NOT saturate to 1.0 (`Audit C H1`).
        sim.powertrain.brake_wear[0] = 0.01 * lim;
        assert!(
            (sim.stage_wear().brake_wear[0] - 0.01).abs() < 1e-4,
            "raw 1% brake wear must normalize to 0.01, got {}",
            sim.stage_wear().brake_wear[0]
        );

        // Mid-stage extra wear survives Call-for-Help (`reset_sim_time == false`), while full
        // stage restart (`reset`) restores the exact incoming rally-stage baseline (not 0.0).
        let mid_stage = StageWearState {
            tyre_sector_wear: [[0.75; 8]; 4],
            brake_wear: [0.80; 4],
        };
        sim.set_tyre_sector_wear(mid_stage.tyre_sector_wear);
        sim.set_brake_wear(mid_stage.brake_wear);
        sim.reset_to_pose(&stage, Vec3::new(0.0, -5.0, 0.5), Vec3::NEG_Y, false);
        assert_eq!(sim.stage_wear(), mid_stage);

        sim.reset(&stage);
        assert_eq!(
            sim.stage_wear(),
            incoming,
            "full stage restart must restore incoming stage-start tyre & brake wear"
        );
        assert!(
            (sim.state.wheels[3].brake_wear - incoming.brake_wear[3] * lim).abs() < 1e-2 * lim,
            "full stage restart must restore raw retail brake_wear units"
        );
    }

    #[test]
    fn ngp_frontier_three_ray_rim_floor_and_velocity_sleep_deadband() {
        use rbr_formats::col::{Aabb, BvhNode, BvhNodeKind, ColChunk, ColFile, ColTriangle};
        use rbr_formats::mat::{MaterialMapTile, MaterialSet};

        // P-1a: 4-quadrant rim-floor clamp (`NGP!0x1003f640` + `RBR!0x005396e0`, `A2-O6-3`).
        let (c_intact, s_intact) = compute_wheel_rim_floor_radii(0.115, 0.200, 0.0, [0.0; 4], [0.0; 4]);
        assert!((c_intact - 0.20).abs() < 1e-5, "delta=0 intact rim floor must be 0.20 m, got {c_intact}");
        assert!((s_intact - 0.20).abs() < 1e-5);
        // Radial-only damage lowers `center_min` (`0.15 m`) without lowering `shoulder_min` (`0.20 m`).
        let (c_rad, s_rad) = compute_wheel_rim_floor_radii(0.115, 0.200, 0.0, [1.0; 4], [0.0; 4]);
        assert!((c_rad - 0.15).abs() < 1e-5, "delta=0 collapsed radial floor must be 0.15 m, got {c_rad}");
        assert!((s_rad - 0.20).abs() < 1e-5, "A2-O6-3: radial-only damage must leave shoulder_min intact at 0.20 m, got {s_rad}");
        // Axial-only damage lowers `shoulder_min` all the way to `0.0 m` (no `0.05 m` floor) without lowering `center_min`.
        let (c_ax, s_ax) = compute_wheel_rim_floor_radii(0.115, 0.200, 0.0, [0.0; 4], [1.0; 4]);
        assert!((c_ax - 0.20).abs() < 1e-5, "A2-O6-3: axial-only damage must leave center_min intact at 0.20 m, got {c_ax}");
        assert!(s_ax.abs() < 1e-5, "A2-O6-3: full axial damage must reach 0.0 m shoulder_min (no 0.05 floor), got {s_ax}");
        // Larger wheel (`r_wheel = 0.345 -> delta = +0.030`): intact=0.23, collapsed=0.18.
        let (c_big, _) = compute_wheel_rim_floor_radii(0.125, 0.220, 0.0, [0.0; 4], [0.0; 4]);
        assert!((c_big - 0.23).abs() < 1e-5, "delta=+0.03 intact rim floor must be 0.23 m, got {c_big}");

        // P-1b: 3-ray shoulder contact (`0x00539180`, `0x0053d520`, `0x00539290`) catches a kerb
        // offset to `+X` (outboard shoulder) where center ray hits flat z=0 and tilts lateral normal!
        let chunk = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 1,
            tree_path: 0,
            // Flat ground `x <= 0.05` at `z = 0.0`, raised kerb `x > 0.05` at `z = 0.08`.
            vertices: vec![
                [-10.0, -10.0, 0.0],
                [0.05, -10.0, 0.0],
                [0.05, 10.0, 0.0],
                [-10.0, 10.0, 0.0],
                [0.05, -10.0, 0.08],
                [10.0, -10.0, 0.08],
                [10.0, 10.0, 0.08],
                [0.05, 10.0, 0.08],
            ],
            bvh_nodes: vec![BvhNode {
                aabb: Aabb {
                    min: [-10.0, -10.0, -1.0],
                    max: [10.0, 10.0, 1.0],
                },
                flags_raw: 2,
                kind: BvhNodeKind::Leaf {
                    first_tri: 0,
                    tri_count: 4,
                },
            }],
            triangles: vec![
                ColTriangle {
                    indices: [0, 1, 2],
                    flags_raw: 0,
                    material_maps: [0, 0],
                    packed_uvs: [0; 6],
                },
                ColTriangle {
                    indices: [0, 2, 3],
                    flags_raw: 0,
                    material_maps: [0, 0],
                    packed_uvs: [0; 6],
                },
                ColTriangle {
                    indices: [4, 5, 6],
                    flags_raw: 0,
                    material_maps: [0, 0],
                    packed_uvs: [0; 6],
                },
                ColTriangle {
                    indices: [4, 6, 7],
                    flags_raw: 0,
                    material_maps: [0, 0],
                    packed_uvs: [0; 6],
                },
            ],
            has_brake_wall: false,
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
        };
        let col = ColFile {
            root: chunk,
            subchunks: Vec::new(),
        };
        let mat_set = MaterialSet {
            name: "standard dry new".to_string(),
            maps: vec![MaterialMapTile {
                width: 16,
                height: 16,
                cells: [0; 256],
            }],
        };
        let kerb_stage = StageCollision::from_parts(col, Some(mat_set), SurfaceDatabase::default());
        // Hub at x=0, z=0.28, spin_axis=+X, tyre_width=0.24 -> inboard=-0.12 (z=0, d=0.28),
        // center=0.0 (z=0, d=0.28), outboard=+0.12 (z=0.08, d=0.20).
        // avg_shoulders = 0.24 < d_center (0.28) -> picks shoulder blend with tilted lateral normal!
        let (hit, d_loose, d_rc, _bottomed) = probe_wheel_three_ray_contact(
            &kerb_stage,
            Vec3::new(0.0, 0.0, 0.28),
            Vec3::X,
            Vec3::Z,
            0.24,
            0.315,
            0.20,
            0.20,
        )
        .expect("3-ray contact must hit kerb");
        assert!(
            (d_loose - 0.24).abs() < 0.01 && d_rc >= d_loose - 1e-5,
            "3-ray contact must blend inboard(0.28)+outboard(0.20) (~0.24 m minus soil offset), got d_loose={d_loose}, d_rc={d_rc}"
        );
        assert!(
            hit.normal.x < -0.15,
            "raised +X kerb must tilt blended contact normal toward -X, got {:?}",
            hit.normal
        );
        // Hard rim-floor clamp: hub compressed to z=0.10 (d_loose=0.10 < center_min=0.20) clamps
        // contact radius `[contact+0x64]` to 0.20 while preserving unclamped `d_loose = 0.10`!
        let (_, d_unc, d_floor, bottomed) = probe_wheel_three_ray_contact(
            &kerb_stage,
            Vec3::new(-2.0, 0.0, 0.10),
            Vec3::X,
            Vec3::Z,
            0.24,
            0.315,
            0.20,
            0.20,
        )
        .expect("compressed rim floor hit");
        assert!(bottomed && (d_floor - 0.20).abs() < 1e-4 && (d_unc - 0.10).abs() < 0.01 && d_unc < d_floor);

        // P-5: Rigid-body velocity sleep deadband (`0x0052cc30`, `NGP!DAT_10161a4c = 4e-7`).
        let stage = flat_test_stage(0);
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "SleepTest".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.6),
            Vec3::NEG_Y,
        );
        for _ in 0..300 {
            sim.update(
                &stage,
                CarInputs {
                    brake: 1.0,
                    handbrake: 1.0,
                    ..CarInputs::default()
                },
                FIXED_DT,
            );
        }
        sim.state.linear_vel_phys = Vec3::new(1e-4, 0.0, 0.0); // |v|^2 = 1e-8 < 4e-7
        sim.state.angular_vel_phys = Vec3::new(0.0, 0.0, 1e-4);
        sim.update(
            &stage,
            CarInputs {
                brake: 1.0,
                handbrake: 1.0,
                ..CarInputs::default()
            },
            FIXED_DT,
        );
        assert_eq!(sim.state.linear_vel_phys, Vec3::ZERO, "sub-deadband linear velocity must sleep to zero");
        assert_eq!(sim.state.angular_vel_phys, Vec3::ZERO, "sub-deadband angular velocity must sleep to zero");
    }

    #[test]
    fn audit_d_d2_physics_three_ray_rim_als_gasket_crunch_and_durability() {
        use rbr_formats::col::{Aabb, BvhNode, BvhNodeKind, ColChunk, ColFile, ColTriangle};
        use rbr_formats::mat::{MaterialMapTile, MaterialSet};

        // D2-1a: Flat horizontal road + 5 deg cornering roll -> MUST return exact 0.00 deg tilt (no phantom roll force).
        let flat = flat_test_stage(0);
        let roll = 5.0_f32.to_radians();
        let body_up_rolled = Vec3::new(-roll.sin(), 0.0, roll.cos());
        let spin_rolled = Vec3::new(roll.cos(), 0.0, roll.sin());
        let (hit_flat, _, _, _) = probe_wheel_three_ray_contact(
            &flat,
            Vec3::new(0.0, 0.0, 0.25),
            spin_rolled,
            body_up_rolled,
            0.24,
            0.315,
            0.20,
            0.20,
        )
        .expect("flat rolled hit");
        assert!(
            hit_flat.normal.x.abs() < 1e-4 && (hit_flat.normal.z - 1.0).abs() < 1e-4,
            "D2-1: flat road under 5 deg roll must stay vertical (0,0,1), got {:?}",
            hit_flat.normal
        );

        // D2-1b: Smooth 20 deg banked road + level car -> MUST return exact 20.00 deg normal (no 2x double-count).
        let bank = 20.0_f32.to_radians();
        let tan_b = bank.tan();
        let mk_quad_stage = |verts: Vec<[f32; 3]>| {
            let chunk = ColChunk {
                file_offset: 0,
                version: 4,
                kind: 1,
                tree_path: 0,
                vertices: verts,
                bvh_nodes: vec![BvhNode {
                    aabb: Aabb {
                        min: [-50.0, -50.0, -20.0],
                        max: [50.0, 50.0, 20.0],
                    },
                    flags_raw: 2,
                    kind: BvhNodeKind::Leaf {
                        first_tri: 0,
                        tri_count: 2,
                    },
                }],
                triangles: vec![
                    ColTriangle {
                        indices: [0, 1, 2],
                        flags_raw: 0,
                        material_maps: [0, 0],
                        packed_uvs: [0; 6],
                    },
                    ColTriangle {
                        indices: [0, 2, 3],
                        flags_raw: 0,
                        material_maps: [0, 0],
                        packed_uvs: [0; 6],
                    },
                ],
                has_brake_wall: false,
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
            };
            let mat = MaterialSet {
                name: "standard dry new".to_string(),
                maps: vec![MaterialMapTile {
                    width: 16,
                    height: 16,
                    cells: [0u8; 256],
                }],
            };
            StageCollision::from_parts(
                ColFile {
                    root: chunk,
                    subchunks: Vec::new(),
                },
                Some(mat),
                SurfaceDatabase::default(),
            )
        };
        let banked_stage = mk_quad_stage(vec![
            [-20.0, -20.0, -20.0 * tan_b],
            [20.0, -20.0, 20.0 * tan_b],
            [20.0, 20.0, 20.0 * tan_b],
            [-20.0, 20.0, -20.0 * tan_b],
        ]);
        let (hit_bank, _, _, _) = probe_wheel_three_ray_contact(
            &banked_stage,
            Vec3::new(0.0, 0.0, 0.25),
            Vec3::X,
            Vec3::Z,
            0.24,
            0.315,
            0.20,
            0.20,
        )
        .expect("banked hit");
        let bank_deg = hit_bank.normal.x.abs().atan2(hit_bank.normal.z).to_degrees();
        assert!(
            (bank_deg - 20.0).abs() < 0.15,
            "D2-1: 20 deg bank must not double-count, got {bank_deg:.2} deg ({:?})",
            hit_bank.normal
        );

        // D2-2: `shoulder_min` interpolates smoothly across quadrant boundary (no step discontinuity).
        let (_, s_before) = compute_wheel_rim_floor_radii(
            0.115,
            0.20,
            std::f32::consts::FRAC_PI_2 - 0.001,
            [0.0; 4],
            [0.0, 1.0, 0.0, 0.0],
        );
        let (_, s_after) = compute_wheel_rim_floor_radii(
            0.115,
            0.20,
            std::f32::consts::FRAC_PI_2 + 0.001,
            [0.0; 4],
            [0.0, 1.0, 0.0, 0.0],
        );
        assert!(
            (s_before - s_after).abs() < 0.01,
            "D2-2: shoulder_min must interpolate continuously across quadrant boundary (before={s_before}, after={s_after})"
        );
        // D2-R2-2: Small-wheel NGP car (`Fiat 126`: carcass 0.228 + tread 0.007 = 0.235 m)
        // must yield `center_min = 0.120 m`, and `NaN` quad_dmg must stay finite without panicking!
        let (c_126, _) = compute_wheel_rim_floor_radii(0.228, 0.007, 0.0, [0.0; 4], [0.0; 4]);
        assert!((c_126 - 0.120).abs() < 1e-5, "Fiat 126 rim floor must be 0.120 m, got {c_126}");
        let (c_nan, s_nan) = compute_wheel_rim_floor_radii(0.308, 0.007, 0.0, [f32::NAN; 4], [f32::NAN; 4]);
        assert!(c_nan.is_finite() && s_nan.is_finite());

        // D2-3: Single-shoulder-only averages 0.5*(eff_r + d_s), and NaN tyre_width still probes shoulders cleanly.
        let edge_stage = mk_quad_stage(vec![
            [0.05, -20.0, 0.0],
            [20.0, -20.0, 0.0],
            [20.0, 20.0, 0.0],
            [0.05, 20.0, 0.0],
        ]);
        let (_, d_half, _, _) = probe_wheel_three_ray_contact(
            &edge_stage,
            Vec3::new(0.0, 0.0, 0.215),
            Vec3::X,
            Vec3::Z,
            f32::NAN, // must fall back to 0.20 -> half_w=0.10, hitting +0.10 edge only!
            0.315,
            0.20,
            0.20,
        )
        .expect("D2-3: NaN tyre_width must still probe +0.10 shoulder cleanly");
        assert!(
            (d_half - 0.5 * (0.315 + 0.215)).abs() < 0.02,
            "D2-3: single-shoulder-only must average 0.5*(eff_r + d_s) (~0.265), got {d_half}"
        );

        // D2-5 + D2-6 + D2-8: Warm 410 K engine must NOT blow cylinders in 5 s, set_damage resets
        // cyl_gasket_survival, and last_crunch_amplitude clears on idle ticks & CFH.
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "AuditD2Test".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.engine.is_turbo = true;
        cfg.engine.als_enabled = true;
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &flat,
            Vec3::new(0.0, 0.0, 0.6),
            Vec3::NEG_Y,
        );
        sim.set_head_gasket_durability(2_500.0);
        assert!(
            (sim.config.engine.head_gasket_durability - 2_500.0).abs() < 1e-3,
            "D2-6: headGasketDurability must not be capped at 1000"
        );
        sim.powertrain.engine_temp_k = 415.0;
        sim.powertrain.engine_coolant_temp_k = 372.0;
        for _ in 0..1500 {
            sim.step_fixed(
                &flat,
                CarInputs {
                    throttle: 1.0,
                    ..CarInputs::default()
                },
                FIXED_DT,
            );
        }
        assert!(
            sim.state.damage.cylinder_damage.iter().all(|&d| d == 0.0),
            "D2-5: healthy/warm 415 K engine must not blow cylinders (got {:?})",
            sim.state.damage.cylinder_damage
        );
        sim.powertrain.cyl_gasket_survival = [0.2; 4];
        sim.set_damage(VehicleDamageState::default());
        assert_eq!(
            sim.powertrain.cyl_gasket_survival,
            [1.0; 4],
            "D2-6: Service Park repair via set_damage must restore cyl_gasket_survival"
        );
        sim.powertrain.last_crunch_amplitude = 0.9;
        sim.step_fixed(&flat, CarInputs::default(), FIXED_DT);
        assert_eq!(
            sim.state.last_crunch_amplitude, 0.0,
            "D2-8: last_crunch_amplitude must clear to 0.0 on non-crunching ticks"
        );
    }

    #[test]
    fn mechanical_drivability_predicates_0x004ec0d0_0x00504840_0x0050ecf0() {
        let flat = flat_test_stage(0);
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "DrivabilityTest".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &flat,
            Vec3::new(0.0, 0.0, 0.4),
            Vec3::NEG_Y,
        );
        assert!(sim.is_mechanically_drivable());

        // 1. Broken gear actuator (`0x004ef5f0` case 2) fails `CDrive::IsDrivable` (`0x00504840`).
        sim.state.damage.gear_actuator_intact = false;
        assert!(!sim.is_drive_drivable());
        assert!(!sim.is_mechanically_drivable());
        sim.state.damage.gear_actuator_intact = true;
        assert!(sim.is_mechanically_drivable());

        // 2. All forward gears dead (`<= 0.20`) fails `0x00504840`, while Reverse (`0`) & Neutral (`1`) don't save it!
        sim.state.damage.gear_health = [1.0, 1.0, 0.20, 0.10, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(!sim.is_drive_drivable());
        sim.state.damage.gear_health[3] = 0.25;
        assert!(sim.is_drive_drivable());
        sim.state.damage.gear_health = [1.0; 10];

        // 3. Clutch health `< 0.20` fails `0x00504840` (`0.20` exact passes).
        sim.state.damage.clutch_health = 0.19;
        assert!(!sim.is_drive_drivable());
        sim.state.damage.clutch_health = 0.20;
        assert!(sim.is_drive_drivable());
        sim.state.damage.clutch_health = 1.0;

        // 4. Stalled engine (`<= 40 rad/s`) + broken starter or battery < 0.50 fails `0x00504840`,
        //    whereas a running engine (`> 40 rad/s`) with a broken starter is STILL drivable!
        sim.powertrain.engine_omega = 120.0;
        sim.state.damage.starter_intact = false;
        assert!(sim.is_engine_running());
        assert!(sim.is_drive_drivable(), "running engine with dead starter stays drivable");
        sim.powertrain.engine_omega = 0.0;
        assert!(!sim.is_drive_drivable(), "stalled engine with dead starter is NOT drivable");
        sim.state.damage.starter_intact = true;
        sim.state.damage.battery_health = 0.49;
        assert!(!sim.is_drive_drivable(), "stalled engine with battery < 0.50 is NOT drivable");
        sim.state.damage.battery_health = 1.0;
        sim.powertrain.engine_omega = 120.0;

        // 5. `0x0050ecf0`: 3 blown cylinders fails when stopped (`omega_smooth <= thresh`), passes while spinning > thresh.
        sim.state.damage.cylinder_damage = [0.8, 0.8, 0.8, 0.0];
        sim.powertrain.omega_smooth = 120.0;
        assert!(sim.is_engine_alive(), "spinning above omega_thresh stays alive in 0x0050ecf0");
        sim.powertrain.engine_omega = 0.0;
        sim.powertrain.omega_smooth = 0.0;
        assert!(!sim.is_engine_alive(), "stopped engine with 3 blown cyls fails 0x0050ecf0");
    }

    #[test]
    fn hinged_panel_1dof_lsp_parsing_stop_spring_coulomb_and_exhaust_break_chain() {
        // 1. Parse real `Citroen C3 WRC 2017` `common.lsp` `HingedBody` & `MountedBody` blocks.
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if let Ok(vfs) = rbr_formats::vfs::RbrVfs::open_game_root(&game_root) {
            let c3_dir = game_root.join("Physics/Citroen C3 WRC 2017");
            if c3_dir.is_dir() {
                let src = rbr_formats::vfs::CarPhysicsSource::Directory(c3_dir);
                let cfg = CarPhysicsConfig::load(&vfs, "Citroen C3 WRC 2017", &src, StageSurface::Tarmac)
                    .expect("load C3 WRC");
                let bonnet = cfg.hinged_bodies[2];
                assert!((bonnet.min_angle - (-1.5)).abs() < 1e-4);
                assert!((bonnet.inertia_hinge_axis - 1.5).abs() < 1e-4);
                assert!((bonnet.face_area - 2.0).abs() < 1e-4);
                assert_eq!(bonnet.stop_spring.spring_type, 2);
                assert!((bonnet.stop_spring.stiffness - 2000.0).abs() < 1e-3);
                assert!((bonnet.stop_spring.span - 1.0).abs() < 1e-4);
                assert!(!bonnet.unlocked && !bonnet.break_chain);

                let exhaust = cfg.hinged_bodies[3];
                assert!(exhaust.unlocked, "CAR_EXHAUSTPIPE must parse Unlocked=1");
                assert!(exhaust.break_chain, "CAR_EXHAUSTPIPE must parse BreakChain=1");
                assert!((exhaust.stop_spring.stiffness - 9000.0).abs() < 1e-3);

                assert_eq!(cfg.mounted_bodies[0].body_id, 0);
                assert_eq!(cfg.mounted_bodies[1].body_id, 1);
                assert_eq!(cfg.mounted_bodies[2].body_id, 2);
                assert!(cfg.mounted_bodies[0].base_point_prf.y < -2.5);
            }
        }

        // 2. Exact `0x0051cf10` symmetric deadband `[pos - span, pos + span]` + plastic drag on overshoot.
        let stop = HingedStopSpringConfig {
            spring_type: 2,
            position: -1.05,
            stiffness: 2000.0,
            damping: 20.0,
            max_displacement: 0.07,
            span: 1.00,
        };
        let mut sp_pos = stop.position;
        assert_eq!(hinged_stop_spring_torque(&stop, -0.5, 0.0, &mut sp_pos), 0.0);
        // Overshoot past upper edge (-0.05) by +0.20 (> max_disp 0.07) clamps torque at -2000*0.07
        // and plastically drags `sp_pos` upward by +0.13!
        let tau = hinged_stop_spring_torque(&stop, 0.15, 0.0, &mut sp_pos);
        assert!((tau - (-140.0)).abs() < 1e-3, "tau={tau}");
        assert!((sp_pos - (-0.92)).abs() < 1e-4, "plastic drag sp_pos={sp_pos}");

        // 3. Exact `0x0051ead0` Coulomb ±0.3 N·m stick & `0x0051f280` restitution bounce & `BreakChain`.
        let mut door = HingedBodyConfig::default_for_id(0);
        door.stop_spring.spring_type = 0;
        door.face_area = 0.0;
        let mut angle = -0.5;
        let mut omega = 0.0;
        let mut sp = 0.0;
        // Zero accel + vertical door axis -> zero gravity torque -> Coulomb static stick keeps omega == 0.
        let broke = step_hinged_panel_1dof(
            &door,
            &mut angle,
            &mut omega,
            &mut sp,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            NGP_REF_AIR_DENSITY,
            500.0,
            FIXED_DT,
        );
        assert!(!broke && omega == 0.0 && (angle - (-0.5)).abs() < 1e-6);

        // Hitting `min_angle` rebounds by `-HingeRestitution * omega` (`-0.05 * (-4.0) = +0.2`).
        angle = door.min_angle + 0.001;
        omega = -4.0;
        let _ = step_hinged_panel_1dof(
            &door,
            &mut angle,
            &mut omega,
            &mut sp,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            NGP_REF_AIR_DENSITY,
            0.0,
            FIXED_DT,
        );
        assert!((angle - door.min_angle).abs() < 1e-6);
        assert!(omega > 0.0 && omega < 0.3, "expected 0.05 restitution bounce, got {omega}");

        // Exhaust `BreakChain = true` MUST NOT detach even at 5000 N·s; Bonnet `BreakChain = false` DOES!
        let exhaust = HingedBodyConfig::default_for_id(3);
        let bonnet = HingedBodyConfig::default_for_id(2);
        let mut a = 0.0;
        let mut w = 0.0;
        assert!(!step_hinged_panel_1dof(
            &exhaust, &mut a, &mut w, &mut sp, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO,
            Quat::IDENTITY, NGP_REF_AIR_DENSITY, 5_000.0, FIXED_DT,
        ));
        assert!(step_hinged_panel_1dof(
            &bonnet, &mut a, &mut w, &mut sp, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO,
            Quat::IDENTITY, NGP_REF_AIR_DENSITY, 5_000.0, FIXED_DT,
        ));
    }

    #[test]
    fn ngp_vec_pos_offset_is_visual_only_and_invariant_in_physics_on_trabant() {
        // Discriminating test: `Trabant P 800 RS GrpA` has `vecPosOffset_NGP = (±0.055, -0.210, 0.0)`
        // on front wheels — previously corrupting physics `hub_xy_vf` by 21 cm!
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let trabant_dir = game_root.join("Physics/Trabant P 800 RS GrpA");
        if !trabant_dir.is_dir() {
            return;
        }
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).expect("open vfs");
        let src = rbr_formats::vfs::CarPhysicsSource::Directory(trabant_dir);
        let cfg = CarPhysicsConfig::load(&vfs, "Trabant P 800 RS GrpA", &src, StageSurface::Tarmac)
            .expect("load Trabant");
        // Front wheels must carry exact `vecPosOffset_NGP` with `.z == 0.0`, while physics `hub_xy_vf`
        // equals pure suspension geometry (`joint_mount.y` without `-0.210` shift!).
        let lf = cfg.wheels[0];
        assert!(
            (lf.visual_pos_offset_ngp_vf.y - (-0.210)).abs() < 1e-3,
            "expected Trabant LF vecPosOffset_NGP.y = -0.210, got {:?}",
            lf.visual_pos_offset_ngp_vf
        );
        assert_eq!(lf.visual_pos_offset_ngp_vf.z, 0.0);
        assert!(
            (lf.hub_xy_vf[1] - lf.strut.joint_mount_vf.y).abs() < 1e-4,
            "physics hub_xy_vf.y ({}) must NOT include vecPosOffset_NGP.y ({})",
            lf.hub_xy_vf[1],
            lf.visual_pos_offset_ngp_vf.y
        );

        // Step 1 frame on flat ground: verify `visual_hub_pos_vf` and `visual_contact_point_phys`
        // apply exact NGP `0x1005f770` & `0x1005f920` offsets while `contact_point_phys` stays pure physics.
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        for _ in 0..90 {
            sim.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        }
        let ws = &sim.state.wheels[0];
        assert!(ws.grounded);
        assert!(
            ((ws.visual_hub_pos_vf - ws.hub_local_phys) - lf.visual_pos_offset_ngp_vf).length() < 1e-5,
            "0x1005f770 visual_hub_pos_vf must equal hub_local_phys + vecPosOffset_NGP"
        );
        let expected_contact_shift = sim.state.orientation_phys
            * Vec3::new(
                lf.visual_pos_offset_ngp_vf.x - lf.strut.hub_offset * lf.strut.wishbone_sign,
                lf.visual_pos_offset_ngp_vf.y,
                0.0,
            );
        assert!(
            ((ws.visual_contact_point_phys - ws.contact_point_phys) - expected_contact_shift).length()
                < 1e-3,
            "0x1005f920 visual_contact_point_phys shift mismatch"
        );
    }

    #[test]
    fn bundle2_ngp_tyre_8seg_mean_5tier_and_reset() {
        let mut wear = StageWearState::default();
        wear.tyre_sector_wear[0] = [0.20; 8];
        assert_eq!(wear.tyre_severity_tier(0), 0, "0x100624c0: <= 0.20 -> tier 0");
        wear.tyre_sector_wear[0] = [0.40; 8];
        assert_eq!(wear.tyre_severity_tier(0), 1, "0x100624c0: <= 0.40 -> tier 1");
        wear.tyre_sector_wear[1] = [0.60; 8];
        assert_eq!(wear.tyre_severity_tier(1), 2, "0x100624c0: <= 0.60 -> tier 2");
        wear.tyre_sector_wear[2] = [0.80; 8];
        assert_eq!(wear.tyre_severity_tier(2), 3, "0x100624c0: <= 0.80 -> tier 3");
        wear.tyre_sector_wear[3] = [0.95; 8];
        assert_eq!(wear.tyre_severity_tier(3), 4, "0x100624c0: > 0.80 -> tier 4");

        // `ngp_dll:0x10063b70 -> 0x1005c8f0` zeroes only the targeted corner's 8 tread sectors.
        wear.reset_tyre_corner(3);
        assert_eq!(wear.tyre_severity_tier(3), 0);
        assert_eq!(wear.tyre_severity_tier(2), 3);
    }

    #[test]
    fn bundle4_passenger_gforce_2body_and_coupled_static_geometry_127iter() {
        // 1. `PassengerGForceState` (`0x00523160` / `0x005229e0` / `0x00522bc0`):
        //    Sustained lateral acceleration (+15 m/s^2 left) pushes torso & head right (-X),
        //    with head deflecting further than torso due to neck compliance (`m=10, k=30000`).
        let mut pax = PassengerGForceState::default();
        for _ in 0..360 {
            pax.step(Vec3::new(15.0, 0.0, 0.0), FIXED_DT);
        }
        assert!(pax.torso_pos.x < -0.005, "torso should deflect -X past bolster deadzone: {:?}", pax.torso_pos);
        assert!(pax.head_pos.x < pax.torso_pos.x, "head should deflect further than torso: head={:?} torso={:?}", pax.head_pos, pax.torso_pos);
        // Zero accel settles back to origin cleanly.
        for _ in 0..720 {
            pax.step(Vec3::ZERO, FIXED_DT);
        }
        assert!(pax.head_pos.length() < 1e-3 && pax.torso_pos.length() < 1e-3);

        // 2. Coupled 127-iter NGP static geometry solver (`0x004903d0` / `0x0048f3b2` / `0x004906f2`):
        //    Raising rear spring length pitches chassis nose-down, measurably coupling into
        //    front caster and front ride height!
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let pack_dir = root.join("Physics/Trabant P 800 RS GrpA");
        if pack_dir.is_dir() {
            let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&root).expect("open vfs");
            let base_cfg = CarPhysicsConfig::load(
                &vfs,
                "Trabant P 800 RS GrpA",
                &rbr_formats::vfs::CarPhysicsSource::Directory(pack_dir),
                StageSurface::Gravel,
            )
            .expect("load Trabant");
            let g_base = base_cfg.solve_static_geometry();
            assert!(g_base.front_ride_height_mm > 50.0 && g_base.rear_ride_height_mm > 50.0);

            let mut raised_rear = base_cfg.clone();
            raised_rear.wheels[2].spring_length += 0.06;
            raised_rear.wheels[3].spring_length += 0.06;
            let g_raised = raised_rear.solve_static_geometry();
            assert!(
                g_raised.rear_ride_height_mm > g_base.rear_ride_height_mm + 15.0,
                "raising rear spring length must raise rear ride height: base={} raised={}",
                g_base.rear_ride_height_mm,
                g_raised.rear_ride_height_mm
            );
            assert!(
                (g_raised.caster_deg[0] - g_base.caster_deg[0]).abs() > 1e-3,
                "coupled 127-iter pitch must shift front MacPherson strut travel/caster when rear ride height changes: base={} raised={}",
                g_base.caster_deg[0],
                g_raised.caster_deg[0]
            );
            assert!(
                (g_raised.front_ride_height_mm - g_base.front_ride_height_mm).abs() > 0.1,
                "coupled 127-iter pitch must shift front ride height when rear springs change: base={} raised={}",
                g_base.front_ride_height_mm,
                g_raised.front_ride_height_mm
            );
            // Retail `0x0048ec60` reads car-local `spindle_axis_vf`, so asymmetric RF inclination
            // edit directly shifts RF camber (>0.3°) while LF only sees minor (<0.01°) coupled roll.
            let mut asym_rf = base_cfg.clone();
            asym_rf.wheels[1].strut.wheel_axis_inclination += 0.01;
            let g_asym = asym_rf.solve_static_geometry();
            let lf_delta = (g_asym.camber_deg[0] - g_base.camber_deg[0]).abs();
            let rf_delta = (g_asym.camber_deg[1] - g_base.camber_deg[1]).abs();
            assert!(
                lf_delta < 0.01 && rf_delta > 0.3 && rf_delta > lf_delta * 30.0,
                "RF inclination edit must dominate RF camber over coupled LF shift: lf_delta={lf_delta}, rf_delta={rf_delta}"
            );
        }
    }

    #[test]
    fn bundle4_audit_passenger_gforce_captures_toi_wall_impact_impulse() {
        use rbr_formats::lsp::LspDocument;
        // Construct a flat stage with a rigid concrete wall at y = -4.0 m and crash head-on (-Y).
        let mut stage = flat_test_stage(53);
        stage.add_synthetic_prop_box(
            Vec3::new(-6.0, -5.5, -0.5),
            Vec3::new(6.0, -3.5, 3.0),
            32,
            crate::collision::CollisionObjectKind::RigidProp,
        );
        let empty = LspDocument::parse_str("").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "passenger_toi_crash".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let mut sim_open = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &flat_test_stage(53),
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        sim_open.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
        sim.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
        let open_stage = flat_test_stage(53);
        let mut max_fwd_head_jolt = 0.0f32;
        let mut max_fwd_torso_jolt = 0.0f32;
        let mut open_fwd_head_jolt = 0.0f32;
        for _ in 0..80 {
            sim_open.step_fixed(&open_stage, CarInputs::default(), FIXED_DT);
            sim.step_fixed(&stage, CarInputs::default(), FIXED_DT);
            // Frontal wall hit decelerates along +Y (reversing -Y motion), throwing occupant forward (-Y).
            open_fwd_head_jolt = open_fwd_head_jolt.max(-sim_open.state.passenger_head_pos_vf.y);
            max_fwd_head_jolt = max_fwd_head_jolt.max(-sim.state.passenger_head_pos_vf.y);
            max_fwd_torso_jolt = max_fwd_torso_jolt.max(-sim.state.passenger_torso_pos_vf.y);
        }
        assert!(
            max_fwd_head_jolt > 0.005
                && max_fwd_torso_jolt > 0.003
                && max_fwd_head_jolt > open_fwd_head_jolt * 10.0,
            "TOI wall impact must produce strong forward (-Y) passenger head/torso jolt vs open coast: head={max_fwd_head_jolt}, torso={max_fwd_torso_jolt}, open={open_fwd_head_jolt}"
        );

        // Residual Spec #3 (`RBR!0x004ea52a`): lowering `DangerousAcceleration` to 500 m/s²
        // latches `fatal_acceleration_triggered` on wall impact while open coast stays false.
        let mut cfg_fatal = sim_open.config.clone();
        cfg_fatal.dangerous_acceleration_mps2 = 500.0;
        let mut sim_fatal = VehicleSim::new(
            cfg_fatal,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        sim_fatal.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
        for _ in 0..80 {
            sim_fatal.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        }
        assert!(
            sim_fatal.state.fatal_acceleration_triggered,
            "wall impact exceeding DangerousAcceleration must latch fatal_acceleration_triggered"
        );
        assert!(
            !sim_open.state.fatal_acceleration_triggered,
            "open coast must not latch fatal_acceleration_triggered"
        );

        // Retail `0x0052319f` `a_world + g` floats passenger upward (`+Z`) at rest.
        let mut sim_a = VehicleSim::new(
            sim_open.config.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &open_stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        for _ in 0..300 {
            sim_a.step_fixed(&open_stage, CarInputs::default(), FIXED_DT);
        }
        assert!(
            sim_a.state.passenger_head_pos_vf.z > 0.001,
            "Retail `a_world + g` must float passenger upward (+Z): {:?}",
            sim_a.state.passenger_head_pos_vf
        );
    }

    #[test]
    fn phase2_static_geometry_subtracts_strut_platform_height_and_high_speed_rolling_disables_scrub_sat() {
        use rbr_formats::lsp::LspDocument;
        // Phase 2 M2 (`RBR!0x0048f3b8..0x0048f400`): raising `strut_platform_height` shifts
        // `[s_min, s_max]` downward by `-strut_platform_height`, shifting the clamped ride height
        // on a real MacPherson car whose `strut.valid == true`.
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let pack_dir = root.join("Physics/Trabant P 800 RS GrpA");
        if pack_dir.is_dir() {
            let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&root).expect("open vfs");
            let mut cfg_zero = CarPhysicsConfig::load(
                &vfs,
                "Trabant P 800 RS GrpA",
                &rbr_formats::vfs::CarPhysicsSource::Directory(pack_dir),
                StageSurface::Gravel,
            )
            .expect("load Trabant");
            // Pin `[inner_bump_pos, outer_droop_pos]` tightly so `s_min`/`s_max` actively govern equilibrium.
            for w in &mut cfg_zero.wheels {
                w.inner_bump_pos = 0.45;
                w.outer_droop_pos = 0.48;
                w.strut_platform_height = 0.0;
            }
            let mut cfg_raised = cfg_zero.clone();
            for w in &mut cfg_raised.wheels {
                w.strut_platform_height = 0.10;
            }
            let geom_zero = cfg_zero.solve_static_geometry();
            let geom_raised = cfg_raised.solve_static_geometry();
            assert!(
                (geom_raised.front_ride_height_mm - geom_zero.front_ride_height_mm).abs() > 25.0,
                "nonzero strut_platform_height must shift [s_min, s_max] and change ride height: raised={} mm zero={} mm",
                geom_raised.front_ride_height_mm,
                geom_zero.front_ride_height_mm
            );
        }

        // Phase 2 H1 (`RBR!0x00531c70`): at 30 m/s with cleanly rolling wheels (`v_hub_mag = 30 >> 2.0`),
        // static-scrub SAT must NOT engage even if contact slip speed is near zero.
        let empty = LspDocument::parse_str("").unwrap();
        let cfg_flat = CarPhysicsConfig::from_documents(
            "scrub_speed_check".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage(53);
        let mut sim = VehicleSim::new(
            cfg_flat,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        sim.state.linear_vel_phys = Vec3::new(0.0, -30.0, 0.0);
        for w in &mut sim.state.wheels {
            w.angular_velocity = 30.0 / 0.315;
        }
        sim.step_fixed(
            &stage,
            CarInputs {
                steer: 0.25,
                ..CarInputs::default()
            },
            FIXED_DT,
        );
        assert!(
            sim.tyre_states[0].scrub_heading_world.length_squared() < 1e-6,
            "high-speed rolling wheel (v_hub_mag=30 m/s) must keep static-scrub SAT inactive, got {:?}",
            sim.tyre_states[0].scrub_heading_world
        );
    }

    #[test]
    fn pre_playtest_phys_b1_b3_l1_l3_bn1_regressions() {
        let empty = LspDocument::parse_str("").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "pre_playtest_phys_check".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage(53);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );

        // PHYS-B3 + BN-1: neutral_lock, gear_protection, and damage_difficulty survive reset() & snapshot restore.
        sim.powertrain.neutral_lock = true;
        sim.powertrain.gear_protection = true;
        sim.set_damage_difficulty(crate::damage_graph::DamageDifficulty::Safe);
        sim.reset(&stage);
        assert!(sim.powertrain.neutral_lock, "reset must preserve neutral_lock");
        assert!(sim.powertrain.gear_protection, "reset must preserve gear_protection");
        assert_eq!(
            sim.state.damage.damage_difficulty,
            crate::damage_graph::DamageDifficulty::Safe as u8,
            "reset must preserve damage_difficulty set via set_damage_difficulty"
        );
        let snap = sim.capture_snapshot();
        sim.powertrain.neutral_lock = false;
        sim.powertrain.gear_protection = false;
        sim.panel_loosen_cooldown_s = [0.25; 7];
        sim.restore_snapshot(&snap);
        assert!(!sim.powertrain.neutral_lock, "restore_snapshot must preserve live neutral_lock");
        assert!(!sim.powertrain.gear_protection, "restore_snapshot must preserve live gear_protection");
        assert_eq!(sim.panel_loosen_cooldown_s, [0.0; 7], "restore_snapshot must restore panel_loosen_cooldown_s");

        // PHYS-B1 + A2-O4-5: torque-overload popout must NOT lock auto_shift when upshift RPM is authored.
        sim.config.engine.upshift_rpm[2] = 6500.0;
        sim.set_damage_difficulty(crate::damage_graph::DamageDifficulty::Realistic);
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        assert!(
            !sim.powertrain.shift_in_progress(),
            "popped-out gear must not report shift_in_progress() == true forever"
        );
        // Step with auto_shift + throttle -> revs past upshift_rpm[2], clears gear_popped_out and engages 2nd.
        for _ in 0..200 {
            sim.step_fixed(
                &stage,
                CarInputs {
                    throttle: 1.0,
                    auto_shift: true,
                    ..CarInputs::default()
                },
                FIXED_DT,
            );
        }
        assert!(!sim.powertrain.gear_popped_out, "auto_shift must recover from torque pop-out");
        assert!(sim.powertrain.gear_engaged, "auto_shift must re-engage gear after pop-out");

        // Manual select_gear(current_gear) also re-engages after pop-out, and CFH clears gear_popped_out.
        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        let cur = sim.powertrain.current_gear;
        sim.select_gear(cur);
        assert!(!sim.powertrain.gear_popped_out, "manual select_gear(cur) must clear pop-out");
        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        sim.passenger_gforce.head_vel = Vec3::new(5.0, 5.0, 5.0);
        sim.state.damage.engine_alive = false;
        sim.reset_to_pose(&stage, Vec3::new(0.0, 0.0, 0.1), Vec3::NEG_Y, false);
        assert!(!sim.powertrain.gear_popped_out, "CFH reset must clear gear_popped_out");
        assert_eq!(sim.passenger_gforce.head_vel, Vec3::ZERO, "CFH reset must clear passenger_gforce");
        assert!(!sim.state.is_mechanically_drivable, "CFH reset must reflect dead engine drivability");

        // PHYS-L3: set_damage with radiator_damage <= 0 refills radiator_coolant_mass_kg too.
        sim.powertrain.radiator_coolant_mass_kg = 0.0;
        sim.set_damage(VehicleDamageState::default());
        assert!(
            sim.powertrain.radiator_coolant_mass_kg >= 0.5,
            "set_damage with repaired radiator must refill radiator_coolant_mass_kg"
        );

        // PHYS-L1: DamageDifficulty::Off skips mechanical wear & panel detachment in zone fallback.
        let mut dmg_off = VehicleDamageState {
            damage_difficulty: crate::damage_graph::DamageDifficulty::Off as u8,
            ..VehicleDamageState::default()
        };
        let detached_off = crate::body_collision::apply_zone_impact_damage_for_mass(
            crate::body_collision::DamageZone::FrontCenter,
            25_000.0,
            1_230.0,
            &mut dmg_off,
        );
        assert_eq!(dmg_off.radiator_damage, 0.0, "DamageDifficulty::Off must skip radiator damage");
        assert_eq!(dmg_off.engine_health, 1.0, "DamageDifficulty::Off must skip engine wear");
        assert!(detached_off.is_empty(), "DamageDifficulty::Off must not detach aero panels");
    }

    #[test]
    fn outer_r1_a2_suspension_wheel_damage_pre_threshold_scaling_and_ceiling() {
        // A2-O1-2 (`RBR!0x0052e2c0`, `0x0053e958`, `0x0053ea11`, `0x0053ac50`):
        // Verify Safe (`shock_scale = 0.25`, `wheel_scale = 0.50`) scales forces BEFORE thresholding
        // so moderate impacts below `thresh / scale` inflict zero damage, and large impacts under
        // Safe can still saturate `wheel_axial_damage` all the way to `1.0` (no `0.5` ceiling).
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let stage = flat_test_stage(37);
        let run_lateral_tick = |diff: crate::damage_graph::DamageDifficulty, grip_mult: f32, dz: f32| {
            let mut cfg = CarPhysicsConfig::from_documents(
                "outer_r1_a2_susp_test".to_string(),
                StageSurface::Tarmac,
                &empty,
                &empty,
                None,
                None,
            )
            .unwrap();
            cfg.mass = 1_280.0;
            for w in &mut cfg.wheels {
                w.strut.valid = false;
                w.unsprung_mass = 35.0;
                w.spring_stiffness = 1_000_000.0;
            }
            let mut tyre = TyreCompound::default_for(StageSurface::Tarmac);
            tyre.carcass_stiffness_vertical = 500_000.0;
            tyre.carcass_stiffness_lateral = 2_000_000.0;
            tyre.cornering_grip_factor = [grip_mult; 8];
            tyre.surface_friction = [grip_mult; 6];
            let mut sim = VehicleSim::new(cfg, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
            sim.set_damage_difficulty(diff);
            sim.state.cog_pos_phys.z -= dz;
            sim.state.linear_vel_phys = Vec3::new(30.0, 0.0, 0.0);
            sim.step_fixed(&stage, CarInputs::default(), FIXED_DT);
            sim.state.damage
        };

        // 1. Severe lateral load under Safe (`wheel_scale = 0.50`, `A2-O1-2`, `A2-O2-2`):
        //    `steering_rod_damage` (`0x3c0c`) must saturate past 0.5 up to 1.0 (pre-fix cap was `0.5`).
        let dmg_severe_safe = run_lateral_tick(crate::damage_graph::DamageDifficulty::Safe, 6.0, 0.14);
        let max_axial_safe = dmg_severe_safe
            .steering_rod_damage
            .iter()
            .copied()
            .fold(0.0_f32, f32::max);
        assert!(
            max_axial_safe > 0.70,
            "A2-O1-2/A2-O2-2: steering_rod_damage under Safe must exceed old 0.50 cap (got {max_axial_safe})"
        );
        assert_eq!(dmg_severe_safe.wheel_axial_damage, [0.0; 4]);

        // 2. Moderate lateral load (`f_axial_in` between `28k * ms` and `56k * ms`): Realistic fires
        //    `steering_rod_damage` & `hub_damage`, while Safe (`wheel_scale = 0.5`) stays strictly 0.0.
        let dmg_mod_real = run_lateral_tick(crate::damage_graph::DamageDifficulty::Realistic, 1.0, 0.105);
        let dmg_mod_safe = run_lateral_tick(crate::damage_graph::DamageDifficulty::Safe, 1.0, 0.105);
        let real_ax = dmg_mod_real.steering_rod_damage.iter().copied().fold(0.0_f32, f32::max);
        let safe_ax = dmg_mod_safe.steering_rod_damage.iter().copied().fold(0.0_f32, f32::max);
        assert!(
            real_ax > 0.01 && safe_ax == 0.0,
            "A2-O1-2/A2-O2-2: Safe must scale before axial threshold (real={real_ax}, safe={safe_ax})"
        );

        // 2b. A2-O2-2 & A2-O2-5: `steering_rod_damage` shortens `steer_rod_len` by `0.015 * dmg`
        //     (`RBR!0x0053b933`), and `hub_damage != 0` wobbles `spin_axis_vf` cyclically with `spin_angle`
        //     (`RBR!0x0053a9e0..0x0053aae5`).
        let mut strut_cfg = CarPhysicsConfig::from_documents(
            "outer_r2_a2_wobble".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let s_ok = crate::car_config::StrutKinematicsConfig {
            valid: true,
            is_left: true,
            is_steered: true,
            top_mount_vf: Vec3::new(0.55, -1.20, 0.55),
            joint_mount_vf: Vec3::new(0.35, -1.25, 0.05),
            joint_axis_vf: Vec3::NEG_Y,
            wishbone_len: 0.35,
            wishbone_sign: 1.0,
            steer_mount_vf: Vec3::new(0.30, -1.10, 0.12),
            steer_axis_vf: Vec3::X,
            steer_rod_len: 0.36,
            steer_sign: 1.0,
            rod_mount_sf: Vec3::new(-0.02, 0.14, 0.08),
            hub_point_sf: Vec3::new(0.04, 0.0, 0.10),
            strut_dim_x: 0.0,
            strut_dim_z_eff: 0.45,
            wheel_axis_inclination: 0.0,
            hub_offset: 0.05,
        };
        let p0 = s_ok.solve_with_hub_wobble(0.05, 0.0, 0.5, 0.0);
        let p90 = s_ok.solve_with_hub_wobble(0.05, 0.0, 0.5, std::f32::consts::FRAC_PI_2);
        let p180 = s_ok.solve_with_hub_wobble(0.05, 0.0, 0.5, std::f32::consts::PI);
        let p270 = s_ok.solve_with_hub_wobble(0.05, 0.0, 0.5, 3.0 * std::f32::consts::FRAC_PI_2);
        assert!(
            (p0.spin_axis_vf - p180.spin_axis_vf).length() > 0.05
                && (p0.spin_axis_vf - p90.spin_axis_vf).length() > 0.05
                && (p0.hub_vf - p180.hub_vf).length() > 1e-3,
            "A2-O2-5: hub_damage=0.5 must wobble spin_axis_vf & hub_vf cyclically with spin_angle (d_axis={:.4}, d_hub={:.5})",
            (p0.spin_axis_vf - p180.spin_axis_vf).length(),
            (p0.hub_vf - p180.hub_vf).length()
        );
        // Verify exact `RBR!0x0053aa70` `fchs` sign (`-amp * sin(spin)`): on LF (`sf_y = +Y`),
        // `spin = pi/2` pushes `spin_axis_vf.y` strictly more negative than `spin = 3*pi/2`.
        assert!(
            p90.spin_axis_vf.y < p0.spin_axis_vf.y - 0.04 && p270.spin_axis_vf.y > p0.spin_axis_vf.y + 0.04,
            "A2-O2-5: fchs (-amp*sin(spin)) sign must hold at pi/2 vs 3*pi/2 ({:.4} vs {:.4} vs {:.4})",
            p90.spin_axis_vf.y,
            p0.spin_axis_vf.y,
            p270.spin_axis_vf.y
        );
        strut_cfg.wheels[0].strut = s_ok;
        let mut sim_rod = VehicleSim::new(
            strut_cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        // Cross-axis (`834f2d2`) & Batch (2, 2) A2 test strengthening:
        // 1. Turbo `VehicleState::{has_turbo, intake_pressure_pa}` match live `is_turbo` &
        //    `intake_chamber.pressure` on init, reset, and after `step_fixed` under WOT throttle.
        let mut turbo_cfg = sim_rod.config.clone();
        turbo_cfg.engine.is_turbo = true;
        let mut sim_turbo = VehicleSim::new(
            turbo_cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        assert!(sim_turbo.state.has_turbo, "has_turbo must reflect engine.is_turbo=true on init");
        assert!(
            (sim_turbo.state.intake_pressure_pa - sim_turbo.powertrain.intake_chamber.pressure).abs() < 1e-3,
            "init intake_pressure_pa must mirror powertrain.intake_chamber.pressure ({} vs {})",
            sim_turbo.state.intake_pressure_pa,
            sim_turbo.powertrain.intake_chamber.pressure
        );
        let init_p = sim_turbo.state.intake_pressure_pa;
        for _ in 0..30 {
            sim_turbo.step_fixed(
                &stage,
                CarInputs {
                    throttle: 1.0,
                    clutch: 1.0,
                    manual_clutch: true,
                    ..CarInputs::default()
                },
                FIXED_DT,
            );
        }
        assert!(
            sim_turbo.state.has_turbo
                && (sim_turbo.state.intake_pressure_pa - sim_turbo.powertrain.intake_chamber.pressure).abs() < 1e-3
                && (sim_turbo.state.intake_pressure_pa - init_p).abs() > 1.0,
            "step_fixed must publish live dynamic intake_pressure_pa (init={init_p}, now={}, chamber={})",
            sim_turbo.state.intake_pressure_pa,
            sim_turbo.powertrain.intake_chamber.pressure
        );

        // 2. `A2-R2-2` (`VehicleSim`-level): stale `hydrolocked: true` is sanitized/ignored across
        //    `set_damage`, `is_engine_alive`, `reset_to_pose`, and `step_fixed`.
        sim_turbo.set_damage(VehicleDamageState {
            hydrolocked: true,
            ..VehicleDamageState::default()
        });
        assert!(
            sim_turbo.is_engine_alive()
                && !sim_turbo.state.hydrolocked
                && !sim_turbo.state.damage.hydrolocked
                && sim_turbo.state.water_intake_load == 0.0,
            "A2-R2-2: set_damage must sanitize non-retail hydrolocked=true"
        );
        // Directly mutate `stage_start_damage.hydrolocked` (bypassing `set_stage_start_damage` ->
        // `set_damage`) so `reset_to_pose(..., true)`'s own sanitization is discriminated, and also
        // test the `reset_sim_time == false` Call-for-Help branch with `state.damage.hydrolocked = true`.
        sim_turbo.stage_start_damage.hydrolocked = true;
        sim_turbo.powertrain.water_intake_load = 1.0;
        sim_turbo.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, true);
        assert!(
            sim_turbo.is_engine_alive()
                && !sim_turbo.state.hydrolocked
                && !sim_turbo.state.damage.hydrolocked
                && sim_turbo.state.water_intake_load == 0.0
                && sim_turbo.powertrain.water_intake_load == 0.0,
            "A2-R2-2: reset_to_pose(true) must sanitize stage_start_damage.hydrolocked & water_intake_load"
        );
        sim_turbo.state.damage.hydrolocked = true;
        sim_turbo.state.hydrolocked = true;
        sim_turbo.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
        assert!(
            sim_turbo.is_engine_alive()
                && !sim_turbo.state.hydrolocked
                && !sim_turbo.state.damage.hydrolocked
                && sim_turbo.state.water_intake_load == 0.0,
            "A2-R2-2: reset_to_pose(false) CFH branch must sanitize state.damage.hydrolocked"
        );
        sim_turbo.state.damage.hydrolocked = true;
        sim_turbo.state.hydrolocked = true;
        sim_turbo.powertrain.water_intake_load = 1.0;
        assert!(sim_turbo.is_engine_alive(), "A2-R2-2: VehicleSim::is_engine_alive must ignore hydrolocked");
        sim_turbo.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        assert!(
            !sim_turbo.state.hydrolocked
                && !sim_turbo.state.damage.hydrolocked
                && sim_turbo.state.water_intake_load == 0.0
                && sim_turbo.powertrain.water_intake_load == 0.0,
            "A2-R2-2: step_fixed must clear hydrolocked & water_intake_load"
        );

        // 3. `A2-R2-3` (`VehicleSim` airborne branch): restoring a snapshot with `SlowPuncture` +
        //    `pressure_loss_pa > 0` while airborne clears back to `Intact` / `0.0` with no bleed.
        let mut air_snap = sim_turbo.capture_snapshot();
        air_snap.state.cog_pos_phys.z += 50.0;
        air_snap.tyre_states[0].puncture_state = TyrePunctureState::SlowPuncture {
            leak_rate_pa_s: 80_000.0,
        };
        air_snap.tyre_states[0].pressure_loss_pa = 30_000.0;
        sim_turbo.restore_snapshot(&air_snap);
        sim_turbo.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        assert!(
            !sim_turbo.state.wheels[0].grounded
                && sim_turbo.state.wheels[0].puncture_state == TyrePunctureState::Intact
                && sim_turbo.tyre_states[0].pressure_loss_pa == 0.0
                && sim_turbo.state.wheels[0].tyre_pressure_pa > 150_000.0,
            "A2-R2-3: airborne step_fixed must clear SlowPuncture/pressure_loss_pa (grounded={}, state={:?}, loss={}, p={})",
            sim_turbo.state.wheels[0].grounded,
            sim_turbo.state.wheels[0].puncture_state,
            sim_turbo.tyre_states[0].pressure_loss_pa,
            sim_turbo.state.wheels[0].tyre_pressure_pa
        );

        // Also check NA `has_turbo == false` on `sim_rod`.
        assert!(!sim_rod.state.has_turbo);
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let steer_before = sim_rod.state.wheels[0].steer_angle;
        sim_rod.state.damage.steering_rod_damage[0] = 1.0;
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let steer_after = sim_rod.state.wheels[0].steer_angle;
        assert!(
            (steer_after - steer_before).abs() > 0.02,
            "A2-O2-2: steering_rod_damage=1.0 must shorten steer_rod_len and shift steer_angle ({steer_before:.4} -> {steer_after:.4})"
        );
        // Verify `VehicleSim::step_fixed` actually invokes `solve_with_hub_wobble` when `hub_damage != 0.0`.
        sim_rod.state.damage.steering_rod_damage[0] = 0.0;
        sim_rod.state.damage.hub_damage[0] = 0.5;
        sim_rod.state.wheels[0].spin_angle = 0.0;
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let steer_w0 = sim_rod.state.wheels[0].steer_angle;
        let camber_w0 = sim_rod.state.wheels[0].camber_angle;
        sim_rod.state.wheels[0].spin_angle = std::f32::consts::FRAC_PI_2;
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let steer_w90 = sim_rod.state.wheels[0].steer_angle;
        sim_rod.state.wheels[0].spin_angle = std::f32::consts::PI;
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let camber_w180 = sim_rod.state.wheels[0].camber_angle;
        sim_rod.state.wheels[0].spin_angle = 3.0 * std::f32::consts::FRAC_PI_2;
        sim_rod.step_fixed(&stage, CarInputs::default(), FIXED_DT);
        let steer_w270 = sim_rod.state.wheels[0].steer_angle;
        assert!(
            (steer_w90 - steer_w270).abs() > 0.06 && (camber_w180 - camber_w0).abs() > 0.05,
            "A2-O2-5: VehicleSim::step_fixed must oscillate steer/camber with spin_angle under hub_damage (w0={steer_w0:.4}, w90={steer_w90:.4}, w270={steer_w270:.4}, c0={camber_w0:.4}, c180={camber_w180:.4}, p0={:.4}, p90={:.4}, travel={:.4})",
            p0.steer_angle_rad,
            p90.steer_angle_rad,
            sim_rod.strut_travel[0]
        );

        // 3. Top-mount vertical overload (`RBR!0x0053e958 -> 0x0053ab90`):
        //    Uses `wheel_scale` (`0.50` under Safe, NOT `shock_scale = 0.25`) BEFORE thresholding.
        let run_top_mount = |diff: crate::damage_graph::DamageDifficulty, thresh_frac: f32| {
            let mut cfg = CarPhysicsConfig::from_documents(
                "outer_r1_a2_tm".to_string(),
                StageSurface::Tarmac,
                &empty,
                &empty,
                None,
                None,
            )
            .unwrap();
            let w0 = &cfg.wheels[0];
            let travel = w0.outer_droop_pos - 0.12;
            let se = w0.evaluate_suspension(travel, 0.0, 0.0);
            let damp = se.damper_coeff_ns_m + se.bumpstop_damp_coeff_ns_m;
            let f_static = se.spring_force_n + se.bumpstop_spring_n + se.damper_offset_n;
            let v_next = (f_static * FIXED_DT / w0.unsprung_mass)
                / (1.0 + damp * FIXED_DT / w0.unsprung_mass);
            let f_peak = (f_static + damp * v_next).max(1_000.0);
            let thresh_n = f_peak * thresh_frac;
            for w in &mut cfg.wheels {
                w.strut.valid = false;
                w.top_mount_dmg_force_thresh_n = thresh_n;
                w.top_mount_dmg_force_max_n = thresh_n + 20_000.0;
            }
            let mut sim = VehicleSim::new(
                cfg,
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage,
                Vec3::new(0.0, 0.0, 5.0),
                Vec3::NEG_Y,
            );
            sim.set_damage_difficulty(diff);
            sim.strut_travel = [travel; 4];
            sim.strut_vel = [0.0; 4];
            sim.step_fixed(&stage, CarInputs::default(), FIXED_DT);
            sim.state.damage.top_mount_damage[0]
        };
        let safe_fires_wheel_scale =
            run_top_mount(crate::damage_graph::DamageDifficulty::Safe, 0.35);
        let real_mid = run_top_mount(crate::damage_graph::DamageDifficulty::Realistic, 0.65);
        let safe_mid = run_top_mount(crate::damage_graph::DamageDifficulty::Safe, 0.65);
        assert!(
            safe_fires_wheel_scale > 0.0,
            "A2-O1-2: top_mount_damage under Safe must use wheel_scale=0.50 (not shock_scale=0.25)"
        );
        assert!(
            real_mid > 0.0 && safe_mid == 0.0,
            "A2-O1-2: top_mount_damage must scale before threshold (real={real_mid}, safe={safe_mid})"
        );
    }

    #[test]
    fn outer_r3_a2_o3_4_neutral_lock_and_a2_o3_5_cfh_starter_hold_and_set_damage_revive() {
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let stage = flat_test_stage(37);
        let cfg = CarPhysicsConfig::from_documents(
            "outer_r3_a2_test".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::NEG_Y,
        );
        // `A2-O3-4` (`RBR!0x005370a0..0x00537108`): `neutral_lock` blocks downshift out of 1st
        // (`current_gear == 2`) strictly above `2.7777779 m/s` (`10 km/h`), allowing `2.0 m/s`.
        sim.powertrain.neutral_lock = true;
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        sim.state.forward_speed_mps = 3.0;
        sim.shift_down();
        assert_eq!(sim.powertrain.target_gear, 2, "A2-O3-4: > 2.78 m/s must block 1st->N");
        sim.state.forward_speed_mps = 2.0;
        sim.shift_down();
        assert_eq!(sim.powertrain.target_gear, 1, "A2-O3-4: 2.0 m/s (<= 2.78 m/s) must allow 1st->N");

        // `A2-O3-5` (1): `reset_to_pose(..., false)` (CFH) must reset `starter_hold_s = 0.0`.
        sim.powertrain.starter_hold_s = 1.75;
        sim.reset_to_pose(&stage, Vec3::new(0.0, 0.0, 1.0), Vec3::NEG_Y, false);
        assert_eq!(
            sim.powertrain.starter_hold_s, 0.0,
            "A2-O3-5: CFH reset_to_pose must zero starter_hold_s"
        );

        // `A2-O3-4` / `A2-R3-1` (`RBR!0x00537ab7 -> 0x00536fe0..0x0053709e`): `gear_protection`
        // runs ONLY on sequential `shift_down()` (never direct `select_gear`), checking
        // `current_gear > 2` and `engine_omega * 9.549296 * (ratio[cur - 1] / ratio[cur]) > rpm_limit`.
        sim.powertrain.gear_protection = true;
        let r2 = sim.config.drive.gear_ratios[2];
        let r3 = sim.config.drive.gear_ratios[3];
        let r4 = sim.config.drive.gear_ratios[4];
        let r5 = sim.config.drive.gear_ratios[5];
        let rpm_lim = sim.config.engine.rpm_limit;
        // (a) Single downshift from 5th rejected at 1.02*rpm_limit, allowed at 0.98*rpm_limit.
        sim.powertrain.current_gear = 5;
        sim.powertrain.target_gear = 5;
        sim.powertrain.engine_omega =
            (rpm_lim * 1.02 * (r5 / r4)) * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim.shift_down();
        assert_eq!(sim.powertrain.target_gear, 5, "A2-R3-1: shift_down must block > 1.00*rpm_limit");
        // (b) Direct H-shifter `select_gear(4)` bypasses `gear_protection` (`RBR!0x00537add`).
        sim.select_gear(4);
        assert_eq!(sim.powertrain.target_gear, 4, "A2-R3-1: select_gear must bypass gear_protection");
        // (c) Mid-shift double-tap from 5th (`cur=5, target=4`): checks `ratio[4]/ratio[5]`, NOT
        //     `ratio[3]/ratio[5]`, so `0.98 * rpm_limit` in 4th (> rpm_limit in 3rd) is allowed.
        sim.powertrain.current_gear = 5;
        sim.powertrain.target_gear = 4;
        sim.powertrain.engine_omega =
            (rpm_lim * 0.98 * (r5 / r4)) * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        assert!(
            sim.powertrain.engine_omega * crate::drivetrain::RPM_PER_RAD_PER_SEC * (r3 / r5)
                > rpm_lim
        );
        sim.shift_down();
        assert_eq!(
            sim.powertrain.target_gear, 3,
            "A2-R3-1: mid-shift shift_down must test ratio[cur-1]/ratio[cur] (not ratio[req]/ratio[cur])"
        );
        // (d) Mid-shift double-tap out of 2nd (`cur=3, target=2`): must NOT bypass into Neutral!
        sim.powertrain.current_gear = 3;
        sim.powertrain.target_gear = 2;
        sim.powertrain.engine_omega =
            (rpm_lim * 1.05 * (r3 / r2)) * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim.shift_down();
        assert_eq!(
            sim.powertrain.target_gear, 2,
            "A2-R3-1: mid-shift double-tap from 2nd (cur=3, target=2) must not bypass gear_protection into N"
        );
        sim.powertrain.gear_protection = false;

        // `A2-O3-5` / `A2-R3-2` (2): `set_damage` killing engine stalls at 0 RPM; applying a
        // repaired live engine via `set_damage` must clear `stalled`, zero `low_rpm_steps*`, and
        // restore idle EVEN when the dead engine had residual `engine_omega > 0.0` (rolling in gear),
        // while leaving a live-engine rolling stall untouched.
        let dead = VehicleDamageState {
            engine_alive: false,
            ..VehicleDamageState::default()
        };
        sim.set_damage(dead);
        assert!(sim.state.stalled && sim.powertrain.engine_omega == 0.0);
        // Simulate dead engine rolling in gear with residual non-zero `engine_omega` (`A2-R3-2`).
        sim.powertrain.engine_omega = 20.0;
        sim.set_damage(VehicleDamageState::default());
        assert!(
            !sim.state.stalled
                && !sim.powertrain.stalled
                && sim.powertrain.low_rpm_steps == 0
                && sim.powertrain.low_rpm_steps_f == 0.0
                && sim.powertrain.engine_omega > 50.0,
            "A2-R3-2: repairing dead engine with residual omega > 0 must clear stall and restore idle RPM"
        );
        // Conversely, a live-engine stall with residual `engine_omega > 0.0` stays stalled.
        sim.powertrain.stalled = true;
        sim.powertrain.engine_omega = 20.0;
        sim.set_damage(VehicleDamageState::default());
        assert!(
            sim.powertrain.stalled && (sim.powertrain.engine_omega - 20.0).abs() < 1e-5,
            "A2-R3-2: set_damage on an already-live rolling stall must not silently auto-restart"
        );
    }

    #[test]
    fn outer_r3_a2_r3_3_and_4_gear_popout_rattle_formula_lifecycle_and_60hz_autoshift() {
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let stage = flat_test_stage(37);
        let mut cfg = CarPhysicsConfig::from_documents(
            "outer_r3_popout".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        cfg.drive.gear_torque_limits = vec![(-500.0, 500.0); 8];
        let mut sim = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::NEG_Y,
        );
        // 1. Engaged normal driving -> `gear_popout_rattle_rads == 0.0`.
        sim.step_fixed_once(&stage, CarInputs { throttle: 0.5, ..CarInputs::default() });
        assert_eq!(sim.state.gear_popout_rattle_rads, 0.0);

        // 2. Realistic torque-overload pop-out in 1st (`gear_health[2] = 0.02 > 0.0`): verify exact
        //    `RBR!0x00505a10` formula `|engine_omega / raw_gear_ratio - fd_dg * omega_driven|`.
        let mut gh = [1.0f32; 10];
        gh[2] = 0.02; // max_torque ~ 10 N·m -> pops out under throttle
        let dmg = VehicleDamageState {
            damage_difficulty: crate::damage_graph::DamageDifficulty::Realistic as u8,
            gear_health: gh,
            ..VehicleDamageState::default()
        };
        sim.set_damage(dmg);
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        sim.powertrain.gear_engaged = true;
        sim.powertrain.engine_omega = 400.0;
        for w in &mut sim.state.wheels {
            w.angular_velocity = 5.0;
        }
        sim.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                auto_shift: false,
                ..CarInputs::default()
            },
        );
        assert!(sim.powertrain.gear_popped_out && !sim.state.gear_engaged);
        let fd_dg = sim.config.drive.final_drive_ratio * sim.config.drive.drop_gear_ratio;
        let raw_gear = sim.config.drive.total_ratio(2) / fd_dg;
        assert!(raw_gear.abs() > 1.5, "test requires non-unit raw 1st gear ratio");
        let expected_rattle = (sim.powertrain.engine_omega / raw_gear - fd_dg * 5.0).abs();
        assert!(
            (sim.state.gear_popout_rattle_rads - expected_rattle).abs() < 2.0,
            "A2-R3-3: gear_popout_rattle_rads must match 0x00505a10 propshaft formula ~{expected_rattle:.2}, got {:.2}",
            sim.state.gear_popout_rattle_rads
        );
        assert!(
            (sim.state.gear_popout_rattle_rads - (sim.powertrain.engine_omega - 5.0 * sim.config.drive.total_ratio(2)).abs()).abs() > 20.0,
            "A2-R3-3: must be propshaft mismatch (/ |raw_gear_ratio|), not unscaled engine-shaft mismatch"
        );

        // 3. Immediate zeroing on `shift_up`, `select_gear` re-engage, and CFH `reset_to_pose`.
        sim.shift_up();
        assert_eq!(sim.state.gear_popout_rattle_rads, 0.0, "A2-R3-4: shift_up must clear rattle immediately");

        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        sim.powertrain.gear_popout_rattle_rads = 80.0;
        sim.select_gear(2);
        assert_eq!(sim.state.gear_popout_rattle_rads, 0.0, "A2-R3-4: re-engage select_gear must clear rattle");

        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        sim.powertrain.gear_popout_rattle_rads = 80.0;
        sim.state.forward_speed_mps = 10.0;
        sim.select_gear(0);
        assert!(
            !sim.powertrain.gear_popped_out && sim.state.gear_popout_rattle_rads == 0.0,
            "A2-R3-4: rejected reverse must clear gear_popped_out and rattle"
        );

        // `apply_setup` gear-count shrink while popped out in top gear must clear both flags.
        let top_gear = sim.config.drive.gear_ratios.len().saturating_sub(1);
        sim.powertrain.current_gear = top_gear;
        sim.powertrain.target_gear = top_gear;
        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        sim.powertrain.gear_popout_rattle_rads = 80.0;
        let mut shorter = sim.config.extract_setup();
        shorter.number_of_gears = Some(5);
        sim.apply_setup(&shorter, None);
        assert!(
            sim.powertrain.gear_engaged
                && !sim.powertrain.gear_popped_out
                && sim.powertrain.gear_popout_rattle_rads == 0.0
                && sim.state.gear_popout_rattle_rads == 0.0,
            "A2-R3-4: apply_setup gear clamp must clear gear_popped_out and rattle"
        );

        sim.powertrain.gear_engaged = false;
        sim.powertrain.gear_popped_out = true;
        sim.powertrain.gear_popout_rattle_rads = 80.0;
        sim.reset_to_pose(&stage, Vec3::new(0.0, 0.0, 1.0), Vec3::NEG_Y, false);
        assert_eq!(sim.state.gear_popout_rattle_rads, 0.0, "A2-R3-4: CFH reset_to_pose must clear rattle");

        // 4. 60 Hz `VehicleSim::update` with `auto_shift: true`: even when `update_auto_shift`
        //    re-engages on substep k+1 inside the same 16.6 ms frame, `frame_popout_rattle_rads`
        //    must remain latched > 0.0 for `StageSession::update`, and a subsequent sub-`FIXED_DT`
        //    (`steps == 0`) `update` must sync back to `powertrain.gear_popout_rattle_rads == 0.0`.
        let mut cfg_auto = cfg.clone();
        cfg_auto.engine.upshift_rpm[2] = 6000.0;
        let mut sim_auto = VehicleSim::new(
            cfg_auto,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::NEG_Y,
        );
        sim_auto.set_damage(dmg);
        sim_auto.powertrain.current_gear = 2;
        sim_auto.powertrain.target_gear = 2;
        sim_auto.powertrain.gear_engaged = true;
        sim_auto.powertrain.gear_sync_dirty = false;
        // Start just below `upshift_rpm[2] = 6000` so substep 0 pops gear 2 out under WOT,
        // and the unloaded engine then climbs past 6000 RPM on the next substep so retail
        // `update_auto_shift` commands `2 -> 3` within the same 60 Hz frame.
        sim_auto.powertrain.engine_omega = 620.0;
        sim_auto.powertrain.omega_smooth = 620.0;
        sim_auto.update(
            &stage,
            CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
            1.0 / 60.0,
        );
        assert!(
            sim_auto.state.gear_popout_rattle_rads > 0.0,
            "A2-R3-4 / A4-R3-2: 60 Hz VehicleSim::update with auto_shift must latch pop-out rattle across substeps"
        );
        assert_eq!(sim_auto.powertrain.gear_popout_rattle_rads, 0.0);
        // Drain leftover `accum_dt` (`1/60 - 4*(1/300)` is 2 ULPs below `FIXED_DT`) so `dt = 0.001`
        // truly hits the `steps == 0` branch (`physics_steps` unchanged) rather than running 1 step.
        sim_auto.accum_dt = 0.0;
        let phys_steps_before_clear = sim_auto.state.physics_steps;
        sim_auto.update(&stage, CarInputs { auto_shift: true, ..CarInputs::default() }, 0.001);
        assert_eq!(
            sim_auto.state.physics_steps, phys_steps_before_clear,
            "A2-R3-4 setup: dt=0.001 with accum_dt=0 must take the steps==0 branch"
        );
        assert_eq!(
            sim_auto.state.gear_popout_rattle_rads, 0.0,
            "A2-R3-4: sub-FIXED_DT steps==0 update must clear prior frame latch once powertrain rattle is 0"
        );
        // Conversely, while manually popped out, a sub-`FIXED_DT` (`steps == 0`) update preserves > 0.0.
        sim_auto.accum_dt = 0.0;
        let phys_steps_before_keep = sim_auto.state.physics_steps;
        sim_auto.powertrain.gear_engaged = false;
        sim_auto.powertrain.gear_popped_out = true;
        sim_auto.powertrain.gear_popout_rattle_rads = 64.0;
        sim_auto.state.gear_popout_rattle_rads = 0.0;
        sim_auto.update(&stage, CarInputs::default(), 0.001);
        assert_eq!(sim_auto.state.physics_steps, phys_steps_before_keep);
        assert!(
            (sim_auto.state.gear_popout_rattle_rads - 64.0).abs() < 1e-5,
            "A2-R3-4: sub-FIXED_DT steps==0 update must preserve active manual pop-out rattle"
        );

        // 5. `raw_gear_ratio` guard (`RBR!0x00505a3c` + `raw_gear_ratio.abs() > 1e-4`): test both
        //    exact `0.0` AND nonzero sub-threshold `1e-4` (`raw_gear_ratio ~ 2.56e-5 <= 1e-4`,
        //    where `engine_omega / raw_gear_ratio` is finite so ONLY the `> 1e-4` guard returns 0.0).
        for ratio_val in [0.0f32, 1e-4f32] {
            let mut cfg_zero = cfg.clone();
            cfg_zero.drive.gear_ratios[2] = ratio_val;
            let mut pt_zero = crate::drivetrain::PowertrainState::new(&cfg_zero);
            let mut dmg_zero = dmg;
            pt_zero.current_gear = 2;
            pt_zero.target_gear = 2;
            pt_zero.gear_engaged = false;
            pt_zero.gear_popped_out = true;
            pt_zero.engine_omega = 400.0;
            let _ = crate::drivetrain::step_powertrain(
                &cfg_zero,
                &mut pt_zero,
                &mut dmg_zero,
                crate::drivetrain::PowertrainStepInput {
                    dt: FIXED_DT,
                    ..crate::drivetrain::PowertrainStepInput::default()
                },
            );
            assert_eq!(
                pt_zero.gear_popout_rattle_rads, 0.0,
                "A2-R3-3: gear_ratio={ratio_val} must trip raw_gear_ratio.abs() > 1e-4 guard and return 0.0"
            );
        }
    }

    #[test]
    fn outer_r4_a2_o4_1_to_5_clutch_bite_actuator_omega_smooth_and_autoshift() {
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "outer_r4_a2".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        cfg.engine.is_ngp_engine = true;
        cfg.engine.idle_rpm = 300.0; // 0.375 * idle_omega = 11.78 rad/s (< old 20.0 clamp)
        cfg.engine.rpm_limit = 7800.0;
        cfg.engine.upshift_rpm = [0.0, 0.0, 7000.0, 7200.0, 7200.0, 7200.0, 7200.0, 0.0];
        cfg.engine.downshift_rpm = [0.0, 0.0, 0.0, 4000.0, 4500.0, 5000.0, 5500.0, 6000.0];
        let stage = flat_test_stage(0);

        // A2-O4-1: `last_driven_gear` initializes to 1 (Neutral) and updates on Reverse (0).
        let mut pt = crate::drivetrain::PowertrainState::new(&cfg);
        assert_eq!(pt.last_driven_gear, 1);
        pt.clutch_bite_mode = crate::drivetrain::ClutchBiteMode::Synchro;
        pt.current_gear = 1;
        pt.target_gear = 1;
        pt.gear_engaged = false;
        let expected_rpm = 500.0f32;
        let r1 = cfg.drive.total_ratio(2);
        let wheel_omega = expected_rpm / (r1 * crate::drivetrain::RPM_PER_RAD_PER_SEC);
        // At 580 RPM (1.16x expected): Synchro downshift [0.98, 1.25] would accept, upshift [0.90, 1.05] rejects.
        pt.engine_omega = 580.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        let mut dmg = crate::drivetrain::VehicleDamageState::default();
        for _ in 0..4 {
            let _ = crate::drivetrain::step_powertrain(
                &cfg,
                &mut pt,
                &mut dmg,
                crate::drivetrain::PowertrainStepInput {
                    wheel_omega: [wheel_omega; 4],
                    throttle: 0.0,
                    clutch: 0.0,
                    auto_clutch: false,
                    direct_gear: Some(2),
                    dt: FIXED_DT,
                    ..crate::drivetrain::PowertrainStepInput::default()
                },
            );
        }
        assert_eq!(pt.target_gear, 1, "A2-O4-1: Neutral(1)->1st(2) must use upshift window and reject 1.16x RPM");

        // Engaging Reverse (0) from 3rd (4) updates `last_driven_gear = 0` so `Reverse -> 2nd` is upshift (throttle > 0.50 rejected).
        pt.current_gear = 0;
        pt.target_gear = 0;
        pt.gear_engaged = true;
        pt.last_driven_gear = 4;
        let r2 = cfg.drive.total_ratio(3);
        let w2 = 1000.0 / (r2 * crate::drivetrain::RPM_PER_RAD_PER_SEC);
        pt.engine_omega = 1000.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        let _ = crate::drivetrain::step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            crate::drivetrain::PowertrainStepInput {
                wheel_omega: [w2; 4],
                throttle: 0.8, // > 0.50 upshift throttle gate
                clutch: 0.0,
                auto_clutch: false,
                direct_gear: Some(3),
                dt: FIXED_DT,
                ..crate::drivetrain::PowertrainStepInput::default()
            },
        );
        assert_eq!(pt.last_driven_gear, 0);
        assert_eq!(pt.target_gear, 1, "A2-O4-1: Reverse(0)->2nd(3) must be upshift and enforce throttle <= 0.50");

        // A2-O4-2: `!gear_actuator_intact` must freeze `gear_engaged == false` (never force true).
        pt.current_gear = 2;
        pt.target_gear = 2;
        pt.gear_engaged = false;
        pt.gear_popped_out = true;
        dmg.gear_actuator_intact = false;
        let _ = crate::drivetrain::step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            crate::drivetrain::PowertrainStepInput {
                dt: FIXED_DT,
                ..crate::drivetrain::PowertrainStepInput::default()
            },
        );
        assert!(!pt.gear_engaged, "A2-O4-2: broken gear actuator must leave gear_engaged == false");
        // A2-R4-3: broken actuator in popped-out Reverse above 3 m/s must NOT call reject_reverse_shift (0 -> 1).
        pt.current_gear = 0;
        pt.target_gear = 0;
        pt.gear_engaged = false;
        pt.gear_popped_out = true;
        let _ = crate::drivetrain::step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            crate::drivetrain::PowertrainStepInput {
                car_speed_mps: 10.0,
                dt: FIXED_DT,
                ..crate::drivetrain::PowertrainStepInput::default()
            },
        );
        assert_eq!(pt.current_gear, 0, "A2-R4-3: broken actuator must keep Reverse gear frozen at 0");
        assert_eq!(pt.target_gear, 0);
        assert!(!pt.gear_engaged);
        assert!(pt.gear_popped_out, "A2-R4-3: broken actuator must not clear gear_popped_out");
        assert!(!pt.last_shift_crunched);
        dmg.gear_actuator_intact = true;

        // A2-O4-3: Synchro/Dogbox miss-shift to Neutral clears prior `gear_popped_out` latch.
        pt.current_gear = 2;
        pt.target_gear = 2;
        pt.gear_engaged = false;
        pt.gear_popped_out = true;
        pt.gear_popout_rattle_rads = 42.0;
        pt.engine_omega = 300.0;
        let _ = crate::drivetrain::step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            crate::drivetrain::PowertrainStepInput {
                wheel_omega: [0.0; 4],
                throttle: 0.9,
                clutch: 0.0,
                auto_clutch: false,
                direct_gear: Some(3),
                dt: FIXED_DT,
                ..crate::drivetrain::PowertrainStepInput::default()
            },
        );
        assert!(!pt.gear_popped_out, "A2-O4-3: failed Synchro/Dogbox gate must clear gear_popped_out");
        assert_eq!(pt.gear_popout_rattle_rads, 0.0);

        // A2-O4-4: NGP `0.375 * idle_omega` unclamped (< 20 rad/s), `is_engine_alive` uses `omega_smooth`,
        // and CFH / `set_damage` sync `omega_smooth` with `engine_omega`.
        assert!((crate::drivetrain::engine_alive_omega_thresh(&cfg) - (0.375 * 300.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM)).abs() < 1e-4);
        let mut sim = VehicleSim::new(cfg.clone(), TyreCompound::default_for(StageSurface::Tarmac), &stage, Vec3::ZERO, Vec3::NEG_Y);
        let bad_oil = crate::drivetrain::VehicleDamageState {
            oil_level: 0.05,
            engine_alive: true,
            ..Default::default()
        };
        sim.state.damage = bad_oil;
        sim.powertrain.engine_omega = 0.0;
        sim.powertrain.omega_smooth = 15.0; // > 11.78 rad/s (< old 20 clamp)
        assert!(sim.is_engine_alive(), "A2-O4-4: is_engine_alive must read omega_smooth against unclamped 0.375*idle_omega");
        sim.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
        assert_eq!(sim.powertrain.omega_smooth, 0.0, "A2-O4-4: CFH dead reset must sync omega_smooth = 0");
        // A2-R4-2: `set_damage` must sync `omega_smooth` on BOTH dead (`0.0`) and repaired (`idle_omega`) transitions.
        sim.powertrain.engine_omega = 150.0;
        sim.powertrain.omega_smooth = 150.0;
        sim.set_damage(crate::drivetrain::VehicleDamageState {
            engine_alive: false,
            oil_level: 0.0,
            ..Default::default()
        });
        assert_eq!(sim.powertrain.omega_smooth, 0.0, "A2-R4-2: set_damage dead must zero omega_smooth");
        sim.set_damage(crate::drivetrain::VehicleDamageState {
            engine_alive: true,
            oil_level: 1.0,
            ..Default::default()
        });
        let expected_idle = sim.config.engine.idle_rpm * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        assert!(
            (sim.powertrain.omega_smooth - expected_idle).abs() < 1e-4,
            "A2-R4-2: set_damage repair must restore omega_smooth to idle_omega ({expected_idle}), got {}",
            sim.powertrain.omega_smooth
        );

        // A2-O4-5 / A2-R4-2: VCU auto_shift: forces auto_clutch in gear, Reverse pedal swap (strictly
        // asymmetric pedals), NGP scaled `5000 * rpm_limit / 7800`, 1->0 Reverse engage, 0->1 Neutral timer,
        // `upshift_rpm[g] == 0.0` skip with `cur_gear < max_gear`, 0<|v|<7 upshift suppress, and hold timer frozen during shift.
        let mut cfg_as = CarPhysicsConfig::from_documents(
            "outer_r4_autoshift".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        cfg_as.engine.is_ngp_engine = true;
        cfg_as.engine.rpm_limit = 6240.0; // NGP engage_rpm = 5000 * 6240 / 7800 = 4000 RPM (< 5000)
        cfg_as.engine.upshift_rpm = [0.0, 0.0, 7000.0, 7200.0, 7200.0, 7200.0, 7200.0, 0.0];
        cfg_as.engine.downshift_rpm = [0.0, 0.0, 0.0, 4000.0, 4500.0, 5000.0, 5500.0, 6000.0];
        let mut sim_as = VehicleSim::new(cfg_as, TyreCompound::default_for(StageSurface::Tarmac), &stage, Vec3::ZERO, Vec3::NEG_Y);
        // 0. `eff_auto_clutch` forced true in gear even when `manual_clutch: true` (low RPM engages auto-clutch > 0.5).
        sim_as.powertrain.current_gear = 2;
        sim_as.powertrain.target_gear = 2;
        sim_as.powertrain.gear_engaged = true;
        sim_as.powertrain.engine_omega = 50.0; // low omega so auto-clutch disengages clutch
        sim_as.powertrain.omega_smooth = 50.0;
        sim_as.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 0.0,
                brake: 0.0,
                clutch: 0.0,
                auto_shift: true,
                manual_clutch: true,
                ..CarInputs::default()
            },
        );
        assert!(
            sim_as.state.clutch_engagement < 0.5,
            "A2-R4-2: auto_shift must force eff_auto_clutch=true in gear (disengaging clutch at low RPM) even with manual_clutch=true (got engagement={})",
            sim_as.state.clutch_engagement
        );
        // 1. Neutral + brake > 0.9 + throttle = 0.0 + RPM = 4500 (> NGP 4000, < vanilla 5000):
        //    engages Reverse (0), activates pedal swap, and keeps brake_lights_on == FALSE (raw throttle = 0.0)!
        sim_as.powertrain.current_gear = 1;
        sim_as.powertrain.target_gear = 1;
        sim_as.powertrain.gear_engaged = true;
        sim_as.auto_shift_hold_s = 0.0;
        sim_as.powertrain.engine_omega = 4500.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim_as.powertrain.omega_smooth = sim_as.powertrain.engine_omega;
        sim_as.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 0.0,
                brake: 0.95,
                auto_shift: true,
                manual_clutch: true,
                ..CarInputs::default()
            },
        );
        assert_eq!(
            sim_as.powertrain.target_gear, 0,
            "A2-O4-5/A2-R4-2: NGP auto_shift (rpm_limit=6240 -> engage_rpm=4000) must engage Reverse at 4500 RPM"
        );
        assert!(sim_as.auto_reverse_pedal_swap, "A2-O4-5: Reverse must activate pedal swap");
        assert!(
            !sim_as.state.brake_lights_on,
            "A2-R4-2: under Reverse pedal swap, raw brake=0.95/throttle=0.0 must NOT illuminate brake lights"
        );
        // 1b. With `auto_reverse_pedal_swap` active, raw throttle=0.2, raw brake=0.0 DOES illuminate brake lights.
        let hold_before = sim_as.auto_shift_hold_s;
        assert!(hold_before > 0.0);
        sim_as.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 0.2,
                brake: 0.0,
                auto_shift: true,
                ..CarInputs::default()
            },
        );
        assert!(
            sim_as.state.brake_lights_on,
            "A2-R4-2: under Reverse pedal swap, raw throttle=0.2/brake=0.0 MUST illuminate brake lights"
        );
        // 2. While shift is in progress (`current_gear != target_gear`), `auto_shift_hold_s` must NOT decrement.
        assert_eq!(sim_as.auto_shift_hold_s, hold_before, "A2-O4-5: auto_shift_hold_s must not drain during shift_in_progress");
        // 2b. `0 -> 1` Reverse-to-Neutral timer (`|v| < 0.5 && raw_brake < 0.3` for `> 0.4 s`).
        sim_as.powertrain.current_gear = 0;
        sim_as.powertrain.target_gear = 0;
        sim_as.powertrain.gear_engaged = true;
        sim_as.auto_shift_hold_s = 0.0;
        sim_as.auto_neutral_timer_s = 0.0;
        sim_as.state.linear_vel_phys = Vec3::ZERO;
        sim_as.state.forward_speed_mps = 0.0;
        sim_as.powertrain.engine_omega = 900.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim_as.powertrain.omega_smooth = sim_as.powertrain.engine_omega;
        // `FIXED_DT = 1/300 s` / `1/720 s` -> 400 substeps (> 0.4 s) at standstill (`handbrake = 1.0`).
        for _ in 0..400 {
            sim_as.step_fixed_once(
                &stage,
                CarInputs {
                    throttle: 0.0,
                    brake: 0.0,
                    handbrake: 1.0,
                    auto_shift: true,
                    ..CarInputs::default()
                },
            );
            if sim_as.powertrain.target_gear == 1 {
                break;
            }
        }
        assert_eq!(
            sim_as.powertrain.target_gear, 1,
            "A2-R4-2: Reverse at standstill with brake < 0.3 for > 0.4 s must return to Neutral (1)"
        );
        // 3. Low-speed wheelspin (`0 < |v| < 7.0 m/s`) suppresses upshift even above upshift_rpm[2].
        sim_as.powertrain.current_gear = 2;
        sim_as.powertrain.target_gear = 2;
        sim_as.powertrain.gear_engaged = true;
        sim_as.auto_shift_hold_s = 0.0;
        sim_as.auto_reverse_pedal_swap = false;
        sim_as.state.forward_speed_mps = 5.0;
        sim_as.powertrain.engine_omega = 7500.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim_as.step_fixed_once(&stage, CarInputs { throttle: 1.0, auto_shift: true, ..CarInputs::default() });
        assert_eq!(sim_as.powertrain.target_gear, 2, "A2-O4-5: 0 < |v| < 7.0 m/s must suppress upshift");
        // 4. `upshift_rpm[2] == 0.0` skips upshift even with `cur_gear = 2 < max_gear` and `|v| > 7 m/s`.
        sim_as.config.engine.upshift_rpm[2] = 0.0;
        sim_as.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
        sim_as.state.forward_speed_mps = 15.0;
        sim_as.powertrain.engine_omega = 7500.0 * crate::drivetrain::RAD_PER_SEC_PER_RPM;
        sim_as.step_fixed_once(&stage, CarInputs { throttle: 1.0, auto_shift: true, ..CarInputs::default() });
        assert_eq!(
            sim_as.powertrain.target_gear, 2,
            "A2-R4-2: authored upshift_rpm[2] == 0.0 must suppress upshift even when cur_gear < max_gear"
        );
    }

    #[test]
    fn outer_r5_r1_a2_2_vehicle_new_and_reset_sync_trans_pinion_teeth() {
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "outer_r5_r1_pinions".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        cfg.drive.gear_ids = [0, 1, 3, 4, 5, 6, 7, 8];
        cfg.drive.final_drive_id = 9;
        cfg.drive.gear_table = vec![
            (14.0, 38.0),
            (0.0, 0.0),
            (13.0, 41.0),
            (12.0, 39.0), // GearId2 = 3 -> 12 teeth (e.g. VW Polo GTI R5)
            (16.0, 35.0),
            (19.0, 32.0),
            (22.0, 29.0),
            (24.0, 27.0),
            (26.0, 25.0),
            (63.0, 234.0), // FinalDriveId = 9 -> 63 teeth
        ];
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        assert_eq!(
            sim.state.gear_idx, 1,
            "CDriveState::ctor (0x005057f8) initializes gearbox in Neutral (1)"
        );
        assert_eq!(
            sim.state.trans_gear_pinion_teeth, 0,
            "R1-A2-2: Neutral spawn reports 0 gear pinion teeth (got {})",
            sim.state.trans_gear_pinion_teeth
        );
        assert_eq!(
            sim.state.trans_final_drive_pinion_teeth, 63,
            "R1-A2-2: VehicleSim::new must sync final-drive pinion teeth immediately (got {})",
            sim.state.trans_final_drive_pinion_teeth
        );
        // Engaging 1st gear immediately syncs 1st-gear pinion teeth (`12`), and reset restores Neutral (`0`).
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        sim.step_fixed_once(&stage, CarInputs::default());
        assert_eq!(
            sim.state.trans_gear_pinion_teeth, 12,
            "R1-A2-2: 1st gear must sync 12 pinion teeth"
        );
        sim.state.trans_gear_pinion_teeth = 99;
        sim.state.trans_final_drive_pinion_teeth = 99;
        sim.reset(&stage);
        assert_eq!(
            sim.state.trans_gear_pinion_teeth, 0,
            "R1-A2-2: VehicleSim::reset restores Neutral (0 gear pinion teeth)"
        );
        assert_eq!(
            sim.state.trans_final_drive_pinion_teeth, 63,
            "R1-A2-2: VehicleSim::reset must re-sync final-drive pinion teeth"
        );
    }

    #[test]
    fn outer_r6_a2_o6_1_3_4_stale_clutch_torque_rim_damage_difficulty_and_cfh_neutral() {
        let empty = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "outer_r6_vehicle".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );

        // `A2-O6-1`: `select_gear`, `apply_direct_gear_gate`, and `apply_setup` immediately zero
        // stale `state.transmitted_clutch_torque_nm` when Neutral or `!gear_engaged` without
        // waiting for a physics substep (e.g. Reverse lockout dropping to Neutral at speed > 3 m/s).
        sim.state.forward_speed_mps = 10.0;
        sim.state.transmitted_clutch_torque_nm = 250.0;
        sim.select_gear(0);
        assert_eq!(sim.state.gear_idx, 1);
        assert_eq!(
            sim.state.transmitted_clutch_torque_nm, 0.0,
            "A2-O6-1: select_gear dropping to Neutral must zero stale transmitted_clutch_torque_nm"
        );
        sim.state.transmitted_clutch_torque_nm = 180.0;
        let _ = sim.apply_direct_gear_gate(Some(0));
        assert_eq!(
            sim.state.transmitted_clutch_torque_nm, 0.0,
            "A2-O6-1: apply_direct_gear_gate dropping to Neutral must zero stale transmitted_clutch_torque_nm"
        );
        sim.state.transmitted_clutch_torque_nm = 140.0;
        let cur_setup = sim.config.extract_setup();
        sim.apply_setup(&cur_setup, None);
        assert_eq!(
            sim.state.transmitted_clutch_torque_nm, 0.0,
            "A2-O6-1: apply_setup while in Neutral must zero stale transmitted_clutch_torque_nm"
        );

        // `A2-O6-4`: Call-for-Help (`reset_to_pose(..., false)`) puts gearbox into retail Neutral (1).
        sim.select_gear(5);
        sim.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
        assert_eq!(
            sim.state.gear_idx, 1,
            "A2-O6-4: CFH reset_to_pose must set Neutral (1) per RBR!0x004e6e6c -> 0x506840(1)"
        );
        assert_eq!(sim.state.target_gear, 1);
        assert_eq!(sim.state.trans_gear_pinion_teeth, 0);

        // `A2-O6-3` (part 2): `probe_wheel_three_ray_contact` allows `shoulder_min_r == 0.0`
        // without clamping up to `0.05 m`.
        let (_, _, d_contact, bottomed) = probe_wheel_three_ray_contact(
            &stage,
            Vec3::new(0.0, 0.0, 0.02),
            Vec3::X,
            Vec3::Z,
            0.20,
            0.315,
            0.15,
            0.0,
        )
        .expect("ground hit");
        assert!(!bottomed, "A2-O6-3: at z=0.02 with shoulder_min=0.0, shoulder rays must not bottom");
        let (_, _, d_clamped_05, bottomed_05) = probe_wheel_three_ray_contact(
            &stage,
            Vec3::new(0.0, 0.0, 0.02),
            Vec3::X,
            Vec3::Z,
            0.20,
            0.315,
            0.15,
            0.05,
        )
        .expect("ground hit 0.05");
        assert!(bottomed_05);
        assert!(
            d_contact < 0.025 && d_clamped_05 >= 0.049,
            "A2-O6-3: shoulder_min=0.0 must stay below 0.025 (not clamp to 0.05): d={d_contact:.4} vs d05={d_clamped_05:.4}"
        );

        // `A2-O6-3` + `A2-O7-1` (part 3): heavy vertical drop damages strut/axle health under
        // `DamageDifficulty::Realistic` (blocked by `Off`), and NEVER writes synthetic
        // `rim_quadrant_damage` (`RBR!0x0053e939..0x0053ea5e`).
        let mut sim_off = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::NEG_Y,
        );
        sim_off.set_damage_difficulty(crate::damage_graph::DamageDifficulty::Off);
        sim_off.state.linear_vel_phys = Vec3::new(0.0, 0.0, -18.0);
        let mut sim_real = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::NEG_Y,
        );
        sim_real.set_damage_difficulty(crate::damage_graph::DamageDifficulty::Realistic);
        sim_real.state.linear_vel_phys = Vec3::new(0.0, 0.0, -18.0);
        for _ in 0..80 {
            sim_off.step_fixed(&stage, CarInputs::default(), 1.0 / 300.0);
            sim_real.step_fixed(&stage, CarInputs::default(), 1.0 / 300.0);
        }
        let max_rim_off = sim_off
            .state
            .damage
            .rim_quadrant_damage
            .iter()
            .flatten()
            .copied()
            .fold(0.0f32, f32::max);
        let max_rim_real = sim_real
            .state
            .damage
            .rim_quadrant_damage
            .iter()
            .flatten()
            .copied()
            .fold(0.0f32, f32::max);
        assert_eq!(
            max_rim_off, 0.0,
            "A2-O7-1: rim_quadrant_damage must stay 0.0 under Off (got {max_rim_off})"
        );
        assert_eq!(
            max_rim_real, 0.0,
            "A2-O7-1: heavy vertical drop must NOT accumulate synthetic rim_quadrant_damage (got {max_rim_real})"
        );
        let max_top_off = sim_off
            .state
            .damage
            .top_mount_damage
            .iter()
            .copied()
            .fold(0.0f32, f32::max);
        let max_top_real = sim_real
            .state
            .damage
            .top_mount_damage
            .iter()
            .copied()
            .fold(0.0f32, f32::max);
        assert_eq!(
            max_top_off, 0.0,
            "A2-O6-3: DamageDifficulty::Off must prevent top-mount/strut drop damage (got {max_top_off})"
        );
        assert!(
            max_top_real > 0.0,
            "A2-O6-3 / A2-O7-1: heavy drop under Realistic must accumulate top-mount/strut damage (got {max_top_real})"
        );
    }

    #[test]
    fn full_game_outer_r7_a2_1_4_6_rim_restore_and_neutral_lock() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "R7VehTest".into(),
            StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let stage = flat_test_stage(0);

        // 1. A2-O7-1: `rim_quadrant_damage` must NOT shrink outer `effective_radius_m`.
        let mut sim_ok = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        let mut sim_bent = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        sim_bent.state.damage.rim_quadrant_damage = [[1.0; 4]; 4];
        sim_ok.step_fixed_once(&stage, CarInputs::default());
        sim_bent.step_fixed_once(&stage, CarInputs::default());
        assert!(
            (sim_ok.state.wheels[0].effective_radius_m - sim_bent.state.wheels[0].effective_radius_m)
                .abs()
                < 1e-6,
            "A2-O7-1: rim_quadrant_damage must not shrink outer effective_radius_m ({} vs {})",
            sim_ok.state.wheels[0].effective_radius_m,
            sim_bent.state.wheels[0].effective_radius_m
        );

        // 2. A2-O7-4: `restore_snapshot` syncs `gear_engaged`, zeroes `transmitted_clutch_torque_nm`
        //    when Neutral / `!gear_engaged`, and clears shift state if clamping collapses an in-flight shift.
        let mut sim_r = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        sim_r.powertrain.current_gear = 1;
        sim_r.powertrain.target_gear = 1;
        sim_r.powertrain.gear_engaged = false;
        sim_r.state.gear_engaged = true;
        sim_r.state.transmitted_clutch_torque_nm = 345.0;
        let snap = sim_r.capture_snapshot();
        sim_r.restore_snapshot(&snap);
        assert!(!sim_r.state.gear_engaged, "A2-O7-4: restore_snapshot must sync state.gear_engaged");
        assert_eq!(
            sim_r.state.transmitted_clutch_torque_nm, 0.0,
            "A2-O7-4: restore_snapshot must zero transmitted_clutch_torque_nm in Neutral/disengaged"
        );

        // 3. A2-O7-6: retail `RBR!0x005370a0..0x00537108` guards sequential `1st -> Neutral` at
        //    `2.777778 m/s` (`neutral_lock = true`), while direct H-shifter `select_gear(0)` at
        //    `15.0 m/s` is admitted without a fabricated `3.0 m/s` lockout.
        sim_r.powertrain.neutral_lock = true;
        sim_r.powertrain.current_gear = 2;
        sim_r.powertrain.target_gear = 2;
        sim_r.powertrain.gear_engaged = true;
        sim_r.state.forward_speed_mps = 3.0;
        sim_r.shift_down();
        assert_eq!(sim_r.powertrain.target_gear, 2, "sequential 1st->N blocked above 2.777778 m/s");
        sim_r.state.forward_speed_mps = 2.5;
        sim_r.shift_down();
        assert_eq!(sim_r.powertrain.target_gear, 1, "sequential 1st->N allowed below 2.777778 m/s");
        sim_r.state.forward_speed_mps = 15.0;
        sim_r.select_gear(0);
        assert_eq!(sim_r.powertrain.target_gear, 0, "A2-O7-6: direct Reverse admitted above 3.0 m/s");

        // 4. `R1-A2-1`: `base_rx` (`long_reaction_torque_nm`) uses bare `wcfg.spin_inertia`, NOT
        //    `(wcfg.spin_inertia + wheel_reflected_inertia)` (which inflated airborne/grounded `-I_w*alpha_w` 15-40x).
        let mut sim_air = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 12.0), // airborne
            Vec3::NEG_Y,
        );
        sim_air.powertrain.current_gear = 2; // 1st gear -> large reflected inertia (~20+ kg*m^2)
        sim_air.powertrain.target_gear = 2;
        sim_air.powertrain.gear_engaged = true;
        sim_air.powertrain.clutch_slip_dir = 0;
        sim_air.powertrain.gear_sync_dirty = false;
        sim_air.powertrain.auto_clutch_pedal = 0.0;
        sim_air.powertrain.engine_omega = 400.0;
        let w_before = sim_air.state.wheels[0].angular_velocity;
        sim_air.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                manual_clutch: true,
                ..CarInputs::default()
            },
        );
        let alpha0 = (sim_air.state.wheels[0].angular_velocity - w_before) / FIXED_DT;
        let expected_rx = -cfg.wheels[0].spin_inertia * alpha0;
        assert!(
            alpha0.abs() > 0.5,
            "R1-A2-1: airborne 1st-gear throttle test must produce non-zero alpha_w (got {alpha0})"
        );
        assert!(
            (sim_air.state.wheels[0].long_reaction_torque_nm - expected_rx).abs() < 1e-2,
            "R1-A2-1: airborne long_reaction_torque_nm must equal -bare_I_w*alpha_w ({expected_rx}), got {}",
            sim_air.state.wheels[0].long_reaction_torque_nm
        );

        // 4b. `R2-A2-3`: Grounded `vehicle.rs:2970` `base_rx` also subtracts bare `wcfg.spin_inertia`,
        //     NOT `(wcfg.spin_inertia + wheel_reflected_inertia)` (comparing 1st gear with large
        //     `alpha_w` against low-friction/high-throttle wheelspin where `i_w_step * alpha_w`
        //     would inflate `long_reaction_torque_nm` by >200 N*m beyond `-T_road - bare_I_w * alpha_w`).
        let mut sim_gnd = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Snow), // lower road grip -> strong wheelspin alpha_w
            &stage,
            Vec3::new(0.0, 0.0, 0.45),
            Vec3::NEG_Y,
        );
        for _ in 0..40 {
            sim_gnd.step_fixed_once(&stage, CarInputs::default());
        }
        assert!(sim_gnd.state.wheels[0].grounded, "R2-A2-3: car must settle grounded");
        sim_gnd.powertrain.current_gear = 2; // 1st gear -> ~20+ kg*m^2 reflected inertia
        sim_gnd.powertrain.target_gear = 2;
        sim_gnd.powertrain.gear_engaged = true;
        sim_gnd.powertrain.clutch_slip_dir = 0;
        sim_gnd.powertrain.gear_sync_dirty = false;
        sim_gnd.powertrain.auto_clutch_pedal = 0.0;
        sim_gnd.powertrain.engine_omega = 500.0;
        let w0_before = sim_gnd.state.wheels[0].angular_velocity;
        sim_gnd.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                manual_clutch: true,
                ..CarInputs::default()
            },
        );
        assert!(sim_gnd.state.wheels[0].grounded);
        let alpha_gnd = (sim_gnd.state.wheels[0].angular_velocity - w0_before) / FIXED_DT;
        let rx_gnd = sim_gnd.state.wheels[0].long_reaction_torque_nm;
        let max_road_torque = sim_gnd.state.wheels[0].normal_load * 1.2 * cfg.wheels[0].radius;
        let bare_inertia_term = cfg.wheels[0].spin_inertia * alpha_gnd.abs();
        assert!(
            alpha_gnd.abs() > 15.0,
            "R2-A2-3: grounded snow wheelspin must produce strong alpha_w (got {alpha_gnd})"
        );
        // Under bare `wcfg.spin_inertia` (~1.2), `|base_rx| <= max_road_torque + bare_I_w * |alpha|`.
        // Reverting `:2970` to `i_w_step` (~20+) inflates `|base_rx|` far above that physical bound!
        assert!(
            rx_gnd.abs() < max_road_torque + bare_inertia_term + 150.0,
            "R2-A2-3: grounded base_rx must use bare I_w (got |rx|={:.1}, max_road={:.1}, bare_I*a={:.1}, alpha={:.1})",
            rx_gnd.abs(),
            max_road_torque,
            bare_inertia_term,
            alpha_gnd
        );

        // 5. `R1-A2-2`: Call-for-Help (`reset_to_pose(..., false)`) resets BOTH `cyl_firing` AND
        //    `cyl_stroke_firing`, so post-CFH steps with `omega == 0` never leak stale false flags.
        sim_air.powertrain.cyl_firing = [false, true, false, true];
        sim_air.powertrain.cyl_stroke_firing = [false, true, false, true];
        sim_air.state.cyl_firing = [false, true, false, true];
        sim_air.reset_to_pose(&stage, Vec3::new(0.0, 0.0, 0.2), Vec3::NEG_Y, false);
        assert_eq!(sim_air.powertrain.cyl_firing, [true; 4]);
        assert_eq!(sim_air.powertrain.cyl_stroke_firing, [true; 4]);
        assert_eq!(sim_air.state.cyl_firing, [true; 4]);
        sim_air.powertrain.engine_omega = 0.0;
        sim_air.step_fixed_once(&stage, CarInputs::default());
        assert_eq!(
            sim_air.state.cyl_firing,
            [true; 4],
            "R1-A2-2: post-CFH step must not re-leak stale pre-CFH cyl_stroke_firing flags"
        );
    }
}
