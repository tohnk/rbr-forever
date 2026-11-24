//! Exact RBR 1.02 + NGP 7.5 combined-slip, carcass-relaxation, loose-soil rally tyre model.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` (`0x005360c0`, `0x00535310`,
//! `0x005334d0`, `0x005320c0`, `0x00533640`, `0x005338a0`, `0x005346f0`, `0x00535d60`,
//! `0x005322e0`, `0x00533760`, `0x00532b60`, `0x00531ba0`) and `NGP.dll` rev 779 patches
//! (`0x1005ab90`, `0x1005b520`, `0x1005b6e0`, `0x1005bcd0`, `0x10161a24..30`).

use std::f32::consts::TAU;

use crate::surface::{SurfaceMaterial, TyreCompound};

/// NGP 7.5 rev 779 11-knot post-peak friction decay curve (`NGP.dll!0x10161a24..30` patched into
/// `0x00535310` at `0x535317, 0x535337, 0x535346, 0x53536a`).
pub const NGP_SLIP_DECAY_TABLE: [f32; 11] = [
    1.0, 0.95, 0.875, 0.775, 0.65, 0.50, 0.35, 0.20, 0.10, 0.05, 0.0,
];

/// Reference inner-cavity gas temperature (40 °C) where live tyre pressure equals cold setup pressure.
const REFERENCE_GAS_TEMP_K: f32 = 313.15;

/// Standard sea-level atmospheric floor for deflated / flat tyres (Pa, 0.0 bar gauge).
pub const ATMOSPHERIC_PRESSURE_PA: f32 = 101_325.0;

/// Puncture / deflation state for a single rally tyre (`CTyre::CState` pressure loss & rim driving).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TyrePunctureState {
    /// Intact pressurized tyre.
    Intact,
    /// Slow puncture steadily bleeding air at `leak_rate_pa_s` Pa/s (accelerated while rolling).
    SlowPuncture { leak_rate_pa_s: f32 },
    /// Fully deflated tyre running on the alloy rim (`RimRadius ≈ 0.240 m`).
    Flat,
}

impl TyrePunctureState {
    #[must_use]
    pub const fn is_punctured(self) -> bool {
        !matches!(self, Self::Intact)
    }

    #[must_use]
    pub const fn is_flat(self) -> bool {
        matches!(self, Self::Flat)
    }
}

/// Persistent per-wheel carcass deflection, low-speed slip latch, puncture/pressure state,
/// and 8-sector thermal/wear state (`TyreState` struct at `in_ECX + 0x14` in `0x005360c0`,
/// `0x00531500`, `0x00534480`, `0x005345a0`).
#[derive(Debug, Clone, Copy)]
pub struct TyreDynamicState {
    /// Lateral carcass deflection (`+0x40`, m; produces genuine tyre relaxation length).
    pub carcass_deflect_lat: f32,
    /// Torsional / longitudinal carcass deflection (`+0x44`, rad).
    pub carcass_deflect_tors: f32,
    /// Low-speed static contact patch sliding latch (`+0x5c` in `0x00533760`).
    pub static_sliding: bool,
    /// Active circumferential tread sector currently in the contact patch (`0..8`).
    pub current_sector: u32,
    /// 8 circumferential tread surface-layer temperatures (Kelvin; `+0xd0 + i * 0xc`).
    pub sector_temps_k: [f32; 8],
    /// 8 circumferential tread sector wear values (`0.0` fresh .. `1.0` fully worn).
    pub sector_wear: [f32; 8],
    /// Bulk tread rubber temperature (Kelvin; `+0x12c` in `0x005345a0`).
    pub tread_temp_k: f32,
    /// Structural tyre carcass temperature (Kelvin; `+0x130` in `0x005345a0`).
    pub carcass_temp_k: f32,
    /// Internal air cavity temperature (Kelvin; `+0x64` in `0x005345a0`, drives live pressure).
    pub gas_temp_k: f32,
    /// Live contact-sector surface temperature (Kelvin; synced with `sector_temps_k[current_sector]`).
    pub surface_temp_k: f32,
    /// Bulk tread core temperature (Kelvin; synced with `tread_temp_k`).
    pub core_temp_k: f32,
    /// Current puncture / deflation status.
    pub puncture_state: TyrePunctureState,
    /// Cumulative pressure lost due to puncture bleed (Pa; `0.0` = intact).
    pub pressure_loss_pa: f32,
    /// Bare alloy rim radius (`RimRadius` from `tyres.lsp`, default `0.240 m`).
    pub rim_radius_m: f32,
}

impl TyreDynamicState {
    #[must_use]
    pub fn new(optimal_temp_k: f32) -> Self {
        let init_temp = optimal_temp_k.clamp(285.0, 390.0);
        Self {
            carcass_deflect_lat: 0.0,
            carcass_deflect_tors: 0.0,
            static_sliding: false,
            current_sector: 0,
            sector_temps_k: [init_temp; 8],
            sector_wear: [0.0; 8],
            tread_temp_k: init_temp,
            carcass_temp_k: (init_temp - 5.0).max(293.15),
            gas_temp_k: REFERENCE_GAS_TEMP_K,
            surface_temp_k: init_temp,
            core_temp_k: init_temp,
            puncture_state: TyrePunctureState::Intact,
            pressure_loss_pa: 0.0,
            rim_radius_m: 0.240,
        }
    }

    /// Ideal-gas live inflation pressure (Pa) scaled from cold/setup `setup_pressure_pa`,
    /// reduced by any active puncture bleed down to atmospheric floor (`101_325 Pa`).
    #[must_use]
    pub fn live_pressure_pa(&self, setup_pressure_pa: f32) -> f32 {
        let nominal = setup_pressure_pa.max(ATMOSPHERIC_PRESSURE_PA);
        if self.puncture_state == TyrePunctureState::Flat {
            return ATMOSPHERIC_PRESSURE_PA;
        }
        let hot = nominal * (self.gas_temp_k / REFERENCE_GAS_TEMP_K).clamp(0.85, 1.35);
        (hot - self.pressure_loss_pa).max(ATMOSPHERIC_PRESSURE_PA)
    }

    /// Normalized gauge inflation ratio in `[0.0, 1.0]` (`0.0` = completely flat on rim, `1.0` = full pressure).
    #[must_use]
    pub fn inflation_ratio(&self, setup_pressure_pa: f32) -> f32 {
        let nominal_gauge = (setup_pressure_pa - ATMOSPHERIC_PRESSURE_PA).max(50_000.0);
        let live_gauge = (self.live_pressure_pa(setup_pressure_pa) - ATMOSPHERIC_PRESSURE_PA).max(0.0);
        (live_gauge / nominal_gauge).clamp(0.0, 1.0)
    }

    /// Effective rolling radius (m): collapses smoothly from `nominal_radius` (`~0.315 m`) down
    /// to `rim_radius_m` (`~0.240 m`) as gauge inflation drops below `55%`.
    #[must_use]
    pub fn effective_radius(&self, nominal_radius: f32, setup_pressure_pa: f32) -> f32 {
        let rim = self.rim_radius_m.clamp(0.18, nominal_radius - 0.02);
        let infl = self.inflation_ratio(setup_pressure_pa);
        if infl >= 0.55 {
            nominal_radius
        } else {
            let t = (infl / 0.55).clamp(0.0, 1.0);
            rim + (nominal_radius - rim) * t.sqrt()
        }
    }

    /// Inflicts either a slow puncture (`~20-28 s` bleed to rim) or an instant blowout (`Flat`).
    pub fn inflict_puncture(&mut self, rapid_blowout: bool, setup_pressure_pa: f32) {
        if rapid_blowout {
            self.puncture_state = TyrePunctureState::Flat;
            self.pressure_loss_pa = (setup_pressure_pa * 1.4 - ATMOSPHERIC_PRESSURE_PA).max(150_000.0);
        } else {
            match self.puncture_state {
                TyrePunctureState::Intact => {
                    self.puncture_state = TyrePunctureState::SlowPuncture {
                        leak_rate_pa_s: 5_200.0,
                    };
                    self.pressure_loss_pa = self.pressure_loss_pa.max(12_000.0);
                }
                TyrePunctureState::SlowPuncture { leak_rate_pa_s } => {
                    self.puncture_state = TyrePunctureState::SlowPuncture {
                        leak_rate_pa_s: (leak_rate_pa_s * 1.8).min(28_000.0),
                    };
                }
                TyrePunctureState::Flat => {}
            }
        }
    }

    /// Replaces a punctured/worn tyre with a fresh spare wheel (`+90 s` mid-stage tyre change).
    pub fn replace_with_spare(&mut self, optimal_temp_k: f32) {
        let rim = self.rim_radius_m;
        *self = Self::new(optimal_temp_k);
        self.rim_radius_m = rim;
    }

    /// Clears transient carcass deflections when airborne or resetting the car (`0x005360c0` line 393).
    pub fn reset_contact(&mut self) {
        self.carcass_deflect_lat = 0.0;
        self.carcass_deflect_tors = 0.0;
        self.static_sliding = false;
    }
}

impl Default for TyreDynamicState {
    fn default() -> Self {
        Self::new(338.15)
    }
}

/// Inputs for one fixed-timestep evaluation of a grounded tyre (`0x005360c0`).
#[derive(Debug, Clone, Copy)]
pub struct TyreStepInput<'a> {
    pub tyre: &'a TyreCompound,
    pub surface: &'a SurfaceMaterial,
    /// Vertical normal load pushing the tyre into the ground (`>= 0`, N).
    pub normal_load_n: f32,
    /// Contact-patch ground velocity along wheel forward direction (m/s).
    pub v_long: f32,
    /// Contact-patch ground velocity along wheel left direction (m/s).
    pub v_lat: f32,
    /// Wheel spin angular velocity (rad/s; positive rolls forward).
    pub wheel_omega: f32,
    /// Accumulated wheel spin angle (radians; indexes the active circumferential sector `0..8`).
    pub spin_angle: f32,
    /// Rotational inertia of wheel + hub + half-shaft about spin axis (kg·m²).
    pub spin_inertia: f32,
    /// Net drivetrain torque applied to this wheel (N·m).
    pub drive_torque_nm: f32,
    /// Maximum available brake + handbrake opposing torque on this wheel (`>= 0`, N·m).
    pub brake_torque_max_nm: f32,
    /// Effective wheel outer radius (m).
    pub radius: f32,
    /// Tyre inflation pressure (Pa; from setup `Tyre* -> Pressure`, typically `180_000..230_000`).
    pub pressure_pa: f32,
    /// Ambient air temperature (Kelvin; from ISA atmosphere, e.g. `293.15`).
    pub ambient_temp_k: f32,
    /// Dynamic stage weather road wetness in `[0.0, 1.0]` (`NGP.dll!0x10089ee0`, `0x100666f0`).
    pub weather_wetness: f32,
    /// NGP surface-class tyre performance / thermal scale (`TyrePerformancePct{T,G,S}_NGP / 100.0`).
    pub tyre_heat_scale: f32,
    /// Signed wheel camber `sin(inclination)` = `wheel_left_world.dot(contact_normal)`.
    /// Positive when top of wheel leans right (`-wheel_left`), biasing lateral thrust rightward (`-wheel_left`).
    pub camber_sin_left: f32,
    /// Outward-referenced NGP inclination `sin(inclination)` = `-(wheel_outward_world.dot(contact_normal))`.
    /// Negative when the top of the wheel leans INWARD (standard rally negative camber, e.g. `-2°`),
    /// positive when the top leans outward under body roll (`NGP.dll` inclination grip scale).
    pub inclination_sin_outward: f32,
    /// Substep timestep (s).
    pub dt: f32,
}

/// Computed contact-patch tyre forces, torques, and telemetry in the wheel's local contact plane.
#[derive(Debug, Clone, Copy, Default)]
pub struct TyreForces {
    /// Longitudinal traction/braking force along wheel forward heading (N).
    pub force_long: f32,
    /// Lateral cornering + loose-soil plowing force along wheel left axis (N).
    pub force_lat: f32,
    /// Rolling resistance force opposing rolling velocity (N; signed against rolling direction).
    pub rolling_resistance: f32,
    /// Rolling resistance torque opposing wheel spin (N·m).
    pub rolling_resistance_torque: f32,
    /// Updated wheel spin angular velocity (rad/s) solved implicitly against the torsional carcass
    /// spring-damper and brake Coulomb clamp (L-stable at 300 Hz with zero phantom drag).
    pub next_wheel_omega: f32,
    /// Self-aligning torque $M_z$ about contact normal (N·m; resists steering turn-in, centers wheel).
    pub aligning_torque_mz: f32,
    /// Pneumatic trail behind contact center (m).
    pub pneumatic_trail_m: f32,
    /// Loose-soil sinkage depth (m; `0.0` on solid tarmac).
    pub sink_depth_m: f32,
    /// Longitudinal slip ratio `kappa` (dimensionless).
    pub slip_ratio: f32,
    /// Lateral slip angle `alpha` (radians).
    pub slip_angle: f32,
    /// Effective peak friction coefficient after load, surface, temperature, and speed scaling.
    pub effective_mu: f32,
}

/// Evaluates RBR 1.02 + NGP 7.5 tyre forces with persistent carcass relaxation and low-speed static blend.
///
/// Provenance: rbr_sse_non4gb:0x005360c0, rbr_sse_non4gb:0x00535310, rbr_sse_non4gb:0x005351a0, rbr_sse_non4gb:0x005338a0, rbr_sse_non4gb:0x00532b60, rbr_sse_non4gb:0x00531ba0, rbr_sse_non4gb:0x005320c0, rbr_sse_non4gb:0x00533640, rbr_sse_non4gb:0x00533760, rbr_sse_non4gb:0x005346f0, rbr_sse_non4gb:0x00535d60, ngp_dll:0x1005b520, ngp_dll:0x1005b6e0, ngp_dll:0x1005bcd0
pub fn step_tyre_forces(input: &TyreStepInput<'_>, state: &mut TyreDynamicState) -> TyreForces {
    let fz = input.normal_load_n;
    if fz <= 1.0 {
        state.reset_contact();
        return TyreForces::default();
    }

    let tyre = input.tyre;
    let surface = input.surface;
    let dt = input.dt.clamp(1e-5, 0.05);
    let v_total = input.v_long.hypot(input.v_lat);

    // 0. Step slow-puncture air leak & catastrophic wear/overheat puncture checks.
    state.rim_radius_m = tyre.rim_radius.clamp(0.18, input.radius.max(0.22) - 0.02);
    if let TyrePunctureState::SlowPuncture { leak_rate_pa_s } = state.puncture_state {
        let flex_mult = 1.0 + 0.06 * v_total;
        state.pressure_loss_pa += leak_rate_pa_s * flex_mult * dt;
        if state.live_pressure_pa(input.pressure_pa) <= ATMOSPHERIC_PRESSURE_PA + 22_000.0 {
            state.puncture_state = TyrePunctureState::Flat;
        }
    }
    let avg_wear: f32 = state.sector_wear.iter().copied().sum::<f32>() * 0.125;
    if state.puncture_state == TyrePunctureState::Intact
        && (avg_wear >= 0.94 || state.carcass_temp_k >= 445.0)
    {
        state.inflict_puncture(false, input.pressure_pa);
    }

    let inflation = state.inflation_ratio(input.pressure_pa);
    let radius = state
        .effective_radius(input.radius.max(0.18), input.pressure_pa)
        .max(0.18);

    // 1. Pressure-adjusted carcass stiffnesses (`0x005360c0` lines 263-272) using ideal-gas live pressure.
    //    When flat on the rim (`inflation -> 0`), lateral sidewall stiffness softens sharply while
    //    vertical rim contact becomes harsh.
    let live_pressure = state.live_pressure_pa(input.pressure_pa);
    let press_stiff = tyre.sample_pressure_stiffness(live_pressure);
    let flat_lat_scale = 0.28 + 0.72 * inflation;
    let flat_vert_scale = if inflation < 0.20 {
        1.0 + (0.20 - inflation) * 4.0
    } else {
        1.0
    };
    let k_lat = (tyre.carcass_stiffness_lateral * press_stiff * flat_lat_scale).max(12_000.0);
    let k_vert = (tyre.carcass_stiffness_vertical * press_stiff * flat_vert_scale).max(40_000.0);

    // Track active circumferential tread sector (`0..8`) from accumulated spin angle.
    let active_sec = ((input.spin_angle.rem_euclid(TAU) / TAU) * 8.0) as usize % 8;
    state.current_sector = active_sec as u32;

    // Torsional carcass stiffness attenuation below 10 m/s (`0x005360c0` lines 280-289).
    let tors_vel_scale = ((v_total - 10.0) * 0.1).clamp(0.0, 1.0) * 0.9 + 0.1;
    let k_tors = (tyre.carcass_stiffness_torsional * press_stiff * tors_vel_scale).max(2_000.0);

    // 2. Contact patch geometry (`0x005358f0`): vertical deflection -> half-length `a = sqrt((2R - pen) * pen)`.
    let pen = (fz / k_vert).clamp(0.002, radius * 0.28);
    let half_len = ((2.0 * radius - pen) * pen).max(1e-5).sqrt();
    let contact_len = 2.0 * half_len;
    let tread_w = tyre.tread_width.max(0.10);
    let contact_area = (contact_len * tread_w).max(1e-4);
    let contact_pressure = fz / contact_area;

    // 3. Loose-soil sinkage, solid-vs-soil friction blend (`0x005351a0`), and lateral gravel/snow
    // plowing resistance (`0x005338a0`).
    let inclination_cos = (1.0 - input.camber_sin_left * input.camber_sin_left)
        .max(0.25)
        .sqrt();
    let deflect_ratio =
        (state.carcass_deflect_lat.abs() / tyre.sidewall_height.max(0.02)).clamp(0.0, 1.0);
    let (sink_depth, raw_mu_s, raw_mu_k, plow_lat) =
        if surface.soil_thickness > 1e-4 && surface.sink_factor > 0.0 {
            let sink = (contact_pressure * surface.sink_factor).clamp(0.0, surface.soil_thickness);
            // `0x005351a0`: `t = sink / soil_thickness` blends from loose surface soil (`t = 0`)
            // down to the firm base layer once punched through (`t = 1`).
            let base_frac = (sink / surface.soil_thickness).clamp(0.0, 1.0);
            let mu_s = if surface.grip_static_soil > 0.01 {
                surface.grip_static_soil * (1.0 - base_frac) + surface.grip_static * base_frac
            } else {
                surface.grip_static
            };
            let mu_k = if surface.grip_kinetic_soil > 0.01 {
                surface.grip_kinetic_soil * (1.0 - base_frac) + surface.grip_kinetic * base_frac
            } else {
                surface.grip_kinetic
            };
            // Exact `0x005338a0`: lateral soil plowing wedge `-rho * L * sink * v_lat * |v_lat| * (1 - d/h) * cos(camber)`.
            let side_area = contact_len * sink;
            let lat_share = (1.0 - deflect_ratio) * inclination_cos;
            let plow = (-input.v_lat * input.v_lat.abs() * surface.soil_density * side_area * lat_share)
                .clamp(-fz * 0.45, fz * 0.45);
            (sink, mu_s, mu_k, plow)
        } else {
            (0.0, surface.grip_static, surface.grip_kinetic, 0.0)
        };

    // 4. Effective static & kinetic friction coefficients (`0x005360c0`, `0x005320c0`, `NGP!0x1005b6e0`,
    // NGP 7.5 inclination grip scale, dynamic weather wetness `NGP!0x10089ee0`, and flat-tyre rim loss).
    let v_kmh = (v_total * 3.6).min(200.0);
    let speed_grip_scale = 1.0 - (v_kmh / 200.0) * 0.025;
    let eff_wetness = surface.wetness.max(input.weather_wetness.clamp(0.0, 1.0));
    let surf_mult = tyre.surface_multiplier_with_wetness(surface, input.weather_wetness);
    let temp_mult = 0.6 * tyre.sample_temp_grip(state.sector_temps_k[active_sec])
        + 0.4 * tyre.sample_temp_grip(state.tread_temp_k);
    let wear_mult = (1.0 - 0.18 * state.sector_wear[active_sec]).clamp(0.75, 1.0);
    // Deflated / flat tyre grip collapse (alloy rim + folded sidewall retains ~32% peak grip).
    let flat_grip_scale = 0.32 + 0.68 * inflation.sqrt();
    // High-speed standing-water hydroplaning penalty when wet & worn above 75 km/h.
    let hydro_excess = ((eff_wetness - 0.55) / 0.45).clamp(0.0, 1.0)
        * ((v_kmh - 75.0) / 110.0).clamp(0.0, 1.0)
        * (0.35 + 0.65 * (1.0 - tyre.wetness_design).clamp(0.0, 1.0))
        * (0.5 + 0.5 * state.sector_wear[active_sec]);
    let hydro_grip_scale = (1.0 - 0.42 * hydro_excess).clamp(0.55, 1.0);
    let base_scale = surf_mult
        * temp_mult
        * wear_mult
        * tyre.performance_scale
        * speed_grip_scale
        * flat_grip_scale
        * hydro_grip_scale;

    let inclination_deg = input.inclination_sin_outward.clamp(-1.0, 1.0).asin().to_degrees();
    let (camber_grip_k, camber_scales_stiff) = ngp_inclination_grip_scale(inclination_deg);

    let load_mu_lat = tyre.sample_load_curve(&tyre.cornering_grip_factor, fz) * camber_grip_k;
    let load_mu_long = tyre.sample_load_curve(&tyre.traction_grip_factor, fz);

    let mu_s_lat = (raw_mu_s * base_scale * load_mu_lat).clamp(0.05, 2.10);
    let mu_k_lat = (raw_mu_k * base_scale * load_mu_lat).clamp(0.04, mu_s_lat);
    let mu_s_long = (raw_mu_s * base_scale * load_mu_long).clamp(0.05, 2.10);
    let mu_k_long = (raw_mu_k * base_scale * load_mu_long).clamp(0.04, mu_s_long);

    let crn_stiff_scale = if camber_scales_stiff { camber_grip_k } else { 1.0 };
    let crn_stiff =
        (tyre.sample_load_curve(&tyre.cornering_stiffness, fz) * press_stiff * crn_stiff_scale)
            .max(5_000.0);
    let trct_stiff = (tyre.sample_load_curve(&tyre.traction_stiffness, fz) * press_stiff).max(5_000.0);

    // NGP 7.5 `0x1005b520` patched full-slide slip bounds (`4.25 * SlpPkCrn` capped at `1.0`, `1.0` long).
    let s_peak_lat = tyre.sample_load_curve(&tyre.peak_slip_angle, fz).clamp(0.06, 0.55);
    let s_slide_lat = (4.25 * s_peak_lat).min(1.0).max(s_peak_lat + 0.05);
    let s_peak_long = tyre.sample_load_curve(&tyre.peak_slip_ratio, fz).clamp(0.06, 0.50);
    let s_slide_long = 1.0f32.max(s_peak_long + 0.05);

    // 5. Low-speed static vs rolling dynamic blend weights (`0x005346f0`: smooth ramp across 1..2 m/s).
    let v_wheel = input.wheel_omega * radius;
    let v_blend_ref = v_total.max(v_wheel.abs());
    let w_dyn = (v_blend_ref - 1.0).clamp(0.0, 1.0);
    let w_low = 1.0 - w_dyn;

    // 6. Dynamic rolling brush-cubic + NGP 11-knot decay target force (`0x00535310` + `0x005334d0`).
    let v_slip_lat = input.v_lat;
    let v_slip_long = v_wheel - input.v_long;
    let v_slip_mag = v_slip_lat.hypot(v_slip_long);
    // `0x00533640`: kinetic velocity direction cosines so full slide stays strictly on friction circle.
    let (k_dir_lat, k_dir_long) = if v_slip_mag > 1e-3 {
        (v_slip_lat.abs() / v_slip_mag, v_slip_long.abs() / v_slip_mag)
    } else {
        (1.0, 1.0)
    };
    let mu_k_lat_proj = mu_k_lat * k_dir_lat;
    let mu_k_long_proj = mu_k_long * k_dir_long;

    let v_ref_lat = v_total.max(0.5);
    let v_ref_long = input.v_long.abs().max(v_wheel.abs()).max(0.5);

    // Camber thrust (`0x00535310` line 113-114): `0.10 * sin(camber)` lateral slip bias.
    let s_lat_signed = (v_slip_lat / v_ref_lat + 0.10 * input.camber_sin_left).clamp(-1.0, 1.0);
    let s_long_signed = (v_slip_long / v_ref_long).clamp(-1.0, 1.0);
    let slip_angle = (-input.v_lat / input.v_long.abs().max(1.0)).atan();

    let abs_lat = s_lat_signed.abs();
    let abs_long = s_long_signed.abs();

    // `0x00535310` lines 143-188: combined-slip direction normalization in `[0, 2]` peak/slide space.
    let f_lat = if abs_lat < s_peak_lat {
        abs_lat / s_peak_lat
    } else if abs_lat < s_slide_lat {
        1.0 + (abs_lat - s_peak_lat) / (s_slide_lat - s_peak_lat)
    } else {
        2.0
    };
    let f_long = if abs_long < s_peak_long {
        abs_long / s_peak_long
    } else if abs_long < s_slide_long {
        1.0 + (abs_long - s_peak_long) / (s_slide_long - s_peak_long)
    } else {
        2.0
    };

    let f_mag = f_lat.hypot(f_long);
    let (mu_s_lat_c, s_pk_lat_c) = if f_mag > 0.01 {
        let dir_lat = f_lat / f_mag;
        let ms_lat = (mu_s_lat * dir_lat).max(mu_k_lat_proj);
        let sp_lat = s_slide_lat - (s_slide_lat - s_peak_lat) * dir_lat;
        (ms_lat, sp_lat)
    } else {
        (mu_s_lat, s_peak_lat)
    };

    // Pneumatic trail bounds (`0x00535310` lines 189-201).
    let sink_t = (sink_depth * 33.333_336).clamp(0.0, 1.0);
    let trail0 = 0.333_333_34 - 0.083_333_34 * sink_t;
    let trail1 = 0.05 - 0.15 * sink_t;

    let (mu_lat_eval, trail_frac) = eval_rbr_slip_curve(
        abs_lat,
        s_pk_lat_c,
        s_slide_lat,
        mu_s_lat_c,
        mu_k_lat_proj,
        crn_stiff,
        fz,
        trail0,
        trail1,
    );

    // Dynamic target lateral contact force (+ lateral soil plowing `0x00535d60` line 197).
    let f_lat_dyn_target = -s_lat_signed.signum() * mu_lat_eval * fz + plow_lat;
    let pneumatic_trail_m = 0.5 * contact_len * trail_frac * w_dyn;

    // 7. Exact RBR rolling resistance torque (`0x00531ba0`):
    // `T_rr = -0.5 * contact_len * mat.rolling_resistance * Fz * w_dyn * sign(spin)`.
    // Running deflated/flat on the rim surges rolling drag up to `~5.8x` (pulling car toward flat side)
    // and adds wet-film hydrodynamic drag on soaked roads.
    let flat_rr_mult = 1.0 + 4.8 * (1.0 - inflation) * (1.0 - inflation);
    let wet_rr_mult = 1.0 + 0.25 * eff_wetness;
    let rr_torque_mag =
        0.5 * contact_len * surface.rolling_resistance * flat_rr_mult * wet_rr_mult * fz * w_dyn;
    let roll_sign = (input.wheel_omega / 1.5).clamp(-1.0, 1.0);
    let rolling_resistance_torque = -rr_torque_mag * roll_sign;
    let rolling_resistance = rolling_resistance_torque / radius;

    // 8. Coupled Backward-Euler torsional carcass + wheel-spin solver (`0x005360c0` + `0x00535d60`
    // + `0x00533760` + `0x005322e0`), L-stable at 300 Hz for arbitrary carcass stiffnesses:
    let i_w = input.spin_inertia.max(0.4);
    let omega_eq = input.v_long / radius;
    let c_belt = 1.4 * (k_tors * i_w).sqrt();
    let alpha_stiff = k_tors * dt + c_belt;
    let inv_dt = 1.0 / dt;
    let t_hold = i_w * input.wheel_omega * inv_dt
        + input.drive_torque_nm
        + rolling_resistance_torque
        + k_tors * state.carcass_deflect_tors
        + alpha_stiff * omega_eq;
    let t_brk = input.brake_torque_max_nm.max(0.0);
    let omega_try = if t_hold.abs() <= t_brk {
        0.0
    } else {
        (t_hold - t_hold.signum() * t_brk) / (i_w * inv_dt + alpha_stiff)
    };
    let theta_try = state.carcass_deflect_tors + (omega_eq - omega_try) * dt;
    let t_road_elastic = -k_tors * theta_try - c_belt * (omega_eq - omega_try);

    // Evaluate longitudinal friction envelope at the predicted slip `omega_try` (blending static
    // low-speed Coulomb cap `0x00533760` and dynamic RBR brush-cubic envelope `0x00535310`).
    let v_wheel_try = omega_try * radius;
    let v_slip_long_try = v_wheel_try - input.v_long;
    let v_ref_long_try = input.v_long.abs().max(v_wheel_try.abs()).max(0.5);
    let abs_long_try = (v_slip_long_try / v_ref_long_try).abs().clamp(0.0, 1.0);
    let f_long_try_norm = if abs_long_try < s_peak_long {
        abs_long_try / s_peak_long
    } else if abs_long_try < s_slide_long {
        1.0 + (abs_long_try - s_peak_long) / (s_slide_long - s_peak_long)
    } else {
        2.0
    };
    let f_mag_try = f_lat.hypot(f_long_try_norm);
    let (mu_s_long_env, s_pk_long_env) = if f_mag_try > 0.01 {
        let dir_long = f_long_try_norm / f_mag_try;
        let ms = (mu_s_long * dir_long).max(mu_k_long_proj);
        let sp = s_slide_long - (s_slide_long - s_peak_long) * dir_long;
        (ms, sp)
    } else {
        (mu_s_long, s_peak_long)
    };
    let (mu_long_env_dyn, _) = eval_rbr_slip_curve(
        abs_long_try.max(abs_long),
        s_pk_long_env,
        s_slide_long,
        mu_s_long_env,
        mu_k_long_proj,
        trct_stiff,
        fz,
        trail0,
        trail1,
    );
    // Low-speed static Coulomb limit (`0x00533760`) uses `mu_s_long` (before slide) / `mu_k_long` (sliding).
    let mu_low_cap = if state.static_sliding {
        mu_k_long
    } else {
        mu_s_long
    };
    // Ensure full peak traction/braking envelope is available during elastic buildup, while post-peak
    // sliding decays cleanly along the NGP 11-knot curve (`mu_long_env_dyn`).
    let mu_long_cap_dyn = if abs_long_try <= s_pk_long_env {
        mu_s_long_env
    } else {
        mu_long_env_dyn
    };
    let t_road_max = (fz * (mu_low_cap * w_low + mu_long_cap_dyn * w_dyn) * radius).max(0.0);

    let (next_wheel_omega, next_deflect_tors, force_long) = if t_road_elastic.abs() <= t_road_max {
        state.static_sliding = false;
        let f_l = (t_road_elastic / radius).clamp(-fz * 2.2, fz * 2.2);
        (omega_try.clamp(-250.0, 280.0), theta_try, f_l)
    } else {
        state.static_sliding = w_low > 0.1;
        let t_clamped = t_road_elastic.clamp(-t_road_max, t_road_max);
        let f_l = (t_clamped / radius).clamp(-fz * 2.2, fz * 2.2);
        let theta_clamped = (-t_clamped / k_tors).clamp(-0.35, 0.35);
        let w_unbraked = input.wheel_omega
            + ((input.drive_torque_nm + rolling_resistance_torque - t_clamped) / i_w) * dt;
        let brake_delta = (t_brk / i_w) * dt;
        let w_next = if w_unbraked.abs() <= brake_delta {
            0.0
        } else {
            w_unbraked - w_unbraked.signum() * brake_delta
        };
        (w_next.clamp(-250.0, 280.0), theta_clamped, f_l)
    };
    state.carcass_deflect_tors = next_deflect_tors;

    // 9. Lateral carcass spring-damper integration (`0x00535d60` + `0x005322e0` + `0x00533760`):
    let raw_deflect_lat = state.carcass_deflect_lat + input.v_lat * dt;
    let dyn_deflect_lat = clamp_carcass_deflection(f_lat_dyn_target, k_lat, raw_deflect_lat);
    let low_deflect_lat = if w_low > 1e-4 {
        let f_lat_limit = fz * mu_s_lat;
        let f_lat_try = -k_lat * raw_deflect_lat;
        if f_lat_try.abs() <= f_lat_limit {
            raw_deflect_lat
        } else {
            raw_deflect_lat * (f_lat_limit / f_lat_try.abs().max(1e-3)).min(1.0)
        }
    } else {
        0.0
    };
    let next_deflect_lat = low_deflect_lat * w_low + dyn_deflect_lat * w_dyn;
    state.carcass_deflect_lat = next_deflect_lat;

    let mut force_lat = -k_lat * next_deflect_lat * inclination_cos;
    if w_low > 0.0 {
        let v_slip_omega_now = (next_wheel_omega * radius - input.v_long) / radius;
        if force_lat * input.v_lat > 0.0 {
            let atten = (1.0 - 5.0 * v_slip_omega_now * v_slip_omega_now).clamp(0.6, 1.0);
            force_lat *= atten * w_low + w_dyn;
        }
        // Gentle low-speed lateral damping so parked tyres settle dead-still.
        force_lat -= input.v_lat * 1_200.0 * w_low;
    }
    let force_lat = force_lat.clamp(-fz * 2.2, fz * 2.2);

    // 10. Self-aligning torque $M_z$ (`0x00532b60` lines 370-375):
    // In our `(wheel_fwd, wheel_left, normal)` frame (`wheel_fwd × wheel_left = +normal`):
    // - Pneumatic trail sits at `-trail * wheel_fwd`, giving `-sign(v_long) * trail * F_lat`.
    // - Contact patch lags the rim at `-deflect_lat * wheel_left`, so `(-d * left) × (F_long * fwd)
    //   = +w_dyn * deflect_lat * F_long` (reducing centering torque under trail braking).
    let forward_sign = if input.v_long >= 0.0 { 1.0 } else { -1.0 };
    let aligning_torque_mz =
        -forward_sign * pneumatic_trail_m * force_lat + w_dyn * next_deflect_lat * force_long;

    // 11. Full 8-sector tyre surface, bulk tread, carcass & cavity-gas thermal model
    //     (`RBR!0x00534090`, `0x00534480`, `0x005345a0` + `NGP!0x1004d330..0x1004d5c0`, `0x1005bcd0`).
    let v_slip_long_final = next_wheel_omega * radius - input.v_long;
    let camber_deg_clamped = inclination_deg.abs().min(10.0);
    let camber_heat_scale = 0.1 * camber_deg_clamped * camber_deg_clamped + 1.0;
    let rolling_heat_power = (rolling_resistance_torque * next_wheel_omega).abs() * camber_heat_scale;
    let slip_power = (force_long * v_slip_long_final).abs() + (force_lat * v_slip_lat).abs();
    step_tyre_thermal(
        tyre,
        state,
        active_sec,
        radius,
        contact_area,
        surface.wetness,
        v_total,
        next_wheel_omega,
        slip_power,
        rolling_heat_power,
        input.ambient_temp_k,
        input.tyre_heat_scale,
        dt,
    );

    let final_slip_ratio =
        ((next_wheel_omega * radius - input.v_long) / input.v_long.abs().max((next_wheel_omega * radius).abs()).max(0.5))
            .clamp(-1.0, 1.0);

    TyreForces {
        force_long,
        force_lat,
        rolling_resistance,
        rolling_resistance_torque,
        next_wheel_omega,
        aligning_torque_mz,
        pneumatic_trail_m,
        sink_depth_m: sink_depth,
        slip_ratio: final_slip_ratio,
        slip_angle,
        effective_mu: 0.5 * (mu_s_lat + mu_s_long),
    }
}

/// Advances the 8-sector tyre surface, bulk tread, carcass, inner cavity gas, and per-sector wear
/// thermal ODE (`RBR!0x00534090`, `0x00534480`, `0x005345a0`, `NGP!0x1004d330..0x1004d5c0`).
///
/// Provenance: rbr_sse_non4gb:0x00534090, rbr_sse_non4gb:0x00534480, rbr_sse_non4gb:0x005345a0, ngp_dll:0x1004d330, ngp_dll:0x1004d360, ngp_dll:0x1004d3b0, ngp_dll:0x1004d3f0, ngp_dll:0x1004d430, ngp_dll:0x1004d480, ngp_dll:0x1004d5c0
#[allow(clippy::too_many_arguments)]
pub fn step_tyre_thermal(
    tyre: &TyreCompound,
    state: &mut TyreDynamicState,
    active_sec: usize,
    radius: f32,
    contact_area_m2: f32,
    surface_wetness: f32,
    v_car: f32,
    wheel_omega: f32,
    slip_power_w: f32,
    rolling_heat_w: f32,
    ambient_temp_k: f32,
    tyre_heat_scale: f32,
    dt: f32,
) {
    let dt = dt.clamp(1e-5, 0.05);
    let t_amb = ambient_temp_k.clamp(220.0, 340.0);
    // `NGP!0x1004d360`: ambient shifts 1.02's `293.14 K` reference air to live ISA air temp.
    let t_air_surf = 298.15 - 293.14 + t_amb;
    let t_road_contact = 303.0 - 293.14 + t_amb;
    let tread_w = tyre.tread_width.max(0.12);
    let r_outer = radius.max(0.20);
    let r_rim = (r_outer - tyre.sidewall_height.max(0.04)).max(0.14);
    let r_sidewall_mid = 0.5 * (r_rim + r_outer);

    // Effective convective airflow velocity:
    // - Tread surface sectors (`RBR!0x00534480` + `NGP!0x1004d430`): `(clamp(v*0.1, 0, 1)*0.5 + 1)*30`
    //   (`30..45 W/(m²·K)`).
    // - Carcass sidewalls (`NGP!0x1004d480`): `20 + 6 * max(|v_car|, |omega| * r_mid)^0.78`.
    let v_eff_side = v_car.abs().max(wheel_omega.abs() * r_sidewall_mid);
    let v_pow_side = v_eff_side.powf(0.78);

    // Circumferential tread & sidewall areas (`0x1004d3b0`, `0x1004d480`, `0x1004d5c0`).
    let area_circum = TAU * r_outer * tread_w;
    let area_sec = area_circum * 0.125;
    let area_sidewall = (r_outer * r_outer - r_rim * r_rim).max(0.02) * TAU;
    let area_inner = area_sidewall + r_rim * TAU * tread_w;

    // Thermal conductances & capacities (rubber `k ≈ 0.22 W/(m·K)`, `c_p ≈ 1700 J/(kg·K)`).
    let k_rubber = 0.22f32;
    let wet_boost = surface_wetness.clamp(0.0, 1.0) * 3.0;
    let wet_term = 2.0 + wet_boost;
    let h_sec_air = ((v_car.abs() * 0.1).clamp(0.0, 1.0) * 0.5 + 1.0) * 30.0;
    let h_side_air = 20.0 + 6.0 * v_pow_side;
    let c_sec = 85.0f32;
    let c_tread = 3_800.0f32;
    let c_carcass = 9_500.0f32;
    let c_gas = 140.0f32;

    // Exact RBR `0x00534090` + NGP frictional heat partition & hot/wet surface damping:
    // 70% near-surface (90% kept on skin, 10% passed down with 20% returned), 30% deeper
    // (60% bulk tread, 40% carcass); NGP hot threshold is 40 °C (`HOT_ABOVE = 40.0`).
    let heat_scale = tyre_heat_scale.clamp(0.4, 2.0);
    let p_fric = ((0.5 * rolling_heat_w + slip_power_w) * heat_scale).min(90_000.0);
    let p_near = p_fric * 0.70;
    let p_deeper = p_fric * 0.30;
    let p_passed = p_near * 0.10;
    let p_surf_kept = p_near - p_passed;
    let p_returned = p_passed * 0.20;
    let p_tread_in = (p_passed - p_returned) + p_deeper * 0.60;
    let p_carc_in = p_deeper * 0.40;

    let t_tread_old = state.tread_temp_k;
    let hot = (((0.5 * (t_tread_old + state.sector_temps_k[active_sec]) - 273.15) - 40.0) * 0.0125)
        .clamp(0.0, 1.0);
    let wet_damping = 1.0 / (wet_term / k_rubber + 1.0);
    let surf_factor = (1.0 - 0.6 * hot) * wet_damping;
    let q_surf_in = surf_factor * p_surf_kept + p_returned;

    // Contact-patch heat conduction into the road (`0x00534090`: `1500 + 4500 * hot`, wet-boosted).
    let q_road_loss = if contact_area_m2 > 1e-5 {
        let h_road = (1_500.0 + 4_500.0 * hot) * (1.0 + wet_boost) * 0.12;
        (state.sector_temps_k[active_sec] - t_road_contact) * h_road * contact_area_m2
    } else {
        0.0
    };

    let max_t = (tyre.temp_knots_k[7] + 30.0).max(460.0);

    // 1. Update all 8 circumferential tread surface sectors (`0x00534480`).
    let mut q_sec_to_tread_total = 0.0f32;
    for s in 0..8 {
        let t_s = state.sector_temps_k[s];
        let q_in = if s == active_sec {
            q_surf_in - q_road_loss
        } else {
            0.0
        };
        let q_air = (t_s - t_air_surf) * h_sec_air * area_sec;
        // 1 mm skin conduction (`* 1000.0`, `0x00534480` line 19 & `NGP!0x1004d3f0`).
        let q_to_tread = (t_s - t_tread_old) * 1_000.0 * k_rubber * area_sec;
        q_sec_to_tread_total += q_to_tread;
        state.sector_temps_k[s] =
            (t_s + ((q_in - q_air - q_to_tread) / c_sec) * dt).clamp(t_amb, max_t);
    }

    // 2. Bulk tread <-> carcass <-> cavity gas & sidewalls (`0x005345a0` + `0x1004d480` + `0x1004d5c0`).
    let q_tread_to_carc = (t_tread_old - state.carcass_temp_k) * 100.0 * k_rubber * area_circum;
    let q_carc_to_gas = (state.carcass_temp_k - state.gas_temp_k) * 30.0 * area_inner;
    let q_carc_to_air = (state.carcass_temp_k - t_air_surf) * h_side_air * area_sidewall;

    state.tread_temp_k = (t_tread_old
        + ((q_sec_to_tread_total + p_tread_in - q_tread_to_carc) / c_tread) * dt)
        .clamp(t_amb, max_t);
    state.carcass_temp_k = (state.carcass_temp_k
        + ((q_tread_to_carc + p_carc_in - q_carc_to_gas - q_carc_to_air) / c_carcass) * dt)
        .clamp(t_amb, max_t);
    state.gas_temp_k =
        (state.gas_temp_k + (q_carc_to_gas / c_gas) * dt).clamp(t_amb, max_t.min(430.0));

    // 3. Per-sector mechanical wear from contact-patch sliding work.
    if slip_power_w > 50.0 {
        let temp_wear_factor = if state.sector_temps_k[active_sec] > tyre.optimal_temp_k + 25.0 {
            1.6
        } else {
            1.0
        };
        let dw = slip_power_w * dt * 1.2e-9 * temp_wear_factor;
        state.sector_wear[active_sec] = (state.sector_wear[active_sec] + dw).clamp(0.0, 1.0);
    }

    state.surface_temp_k = state.sector_temps_k[active_sec];
    state.core_temp_k = state.tread_temp_k;
}

/// Stateless convenience evaluator (steady-state brush-cubic force without carcass lag),
/// useful for unit probes and friction curve inspection.
#[must_use]
pub fn evaluate_tyre_forces(
    tyre: &TyreCompound,
    surface: &SurfaceMaterial,
    normal_load_n: f32,
    v_long: f32,
    v_lat: f32,
    wheel_omega: f32,
    radius: f32,
) -> TyreForces {
    let mut state = TyreDynamicState::new(tyre.optimal_temp_k);
    // Use large spin inertia so `wheel_omega` stays pinned at the requested probe slip.
    let inp = TyreStepInput {
        tyre,
        surface,
        normal_load_n,
        v_long,
        v_lat,
        wheel_omega,
        spin_angle: 0.0,
        spin_inertia: 1.0e6,
        drive_torque_nm: 0.0,
        brake_torque_max_nm: 0.0,
        radius,
        pressure_pa: 200_000.0,
        ambient_temp_k: 293.15,
        weather_wetness: 0.0,
        tyre_heat_scale: 1.0,
        camber_sin_left: 0.0,
        inclination_sin_outward: 0.0,
        dt: 0.02,
    };
    let mut out = TyreForces::default();
    for _ in 0..8 {
        out = step_tyre_forces(&inp, &mut state);
    }
    out
}

/// Exact NGP 7.5 inclination grip factor (`NGP.dll` camber wrapper).
///
/// Negative `deg` (top of tyre leans INWARD, standard rally negative camber) adds `+1%/deg`
/// cornering grip up to `1.05` across `-5°..-10°`, then drops `-2.5%/deg` beyond `-10°`.
/// Positive `deg` (top leans outward under body roll) loses `1%/deg` up to `+5°` and
/// `1.25%/deg` past `+5°`. Returns `(grip_scale, also_scale_cornering_stiffness)`.
///
/// Provenance: ngp_dll:0x1005bcd0
#[must_use]
pub fn ngp_inclination_grip_scale(deg: f32) -> (f32, bool) {
    if deg >= 0.0 {
        let d = deg.min(45.0);
        let extra = if d > 5.0 { 0.0025 * (d - 5.0) } else { 0.0 };
        let k = (1.0 - (0.01 * d + extra)).max(0.2);
        (k, d > 10.0)
    } else {
        let d = (-deg).min(34.0);
        let k = if d > 10.0 {
            1.05 - 0.025 * (d - 10.0)
        } else if d > 5.0 {
            1.05
        } else {
            1.0 + 0.01 * d
        };
        (k.max(0.2), d > 10.0)
    }
}

/// Exact port of `RichardBurnsRally_SSE.exe!0x005334d0` (C1 Hermite cubic rising slip curve
/// + NGP 7.5 11-knot post-peak friction decay `0x005325f0` + pneumatic trail fraction).
///
/// Provenance: rbr_sse_non4gb:0x005334d0, rbr_sse_non4gb:0x005325f0
#[allow(clippy::too_many_arguments)]
#[inline]
fn eval_rbr_slip_curve(
    slip: f32,
    mut s_peak: f32,
    s_slide: f32,
    mu_peak: f32,
    mu_kinetic: f32,
    stiffness: f32,
    fz: f32,
    trail0: f32,
    trail1: f32,
) -> (f32, f32) {
    if mu_peak <= 1e-6 || fz <= 1e-3 {
        return (0.0, 0.0);
    }

    // `0x005334d0` lines 11-14: clamp `s_peak` into `[1.2, 3.6] * (mu_peak * Fz / stiffness)`
    // so the C1 Hermite cubic `k*u + (3-2k)*u^2 + (k-2)*u^3` stays strictly monotone on `[0, 1]`.
    let min_pk = ((mu_peak * fz) / stiffness.max(1.0)) * 1.2;
    let max_pk = min_pk * 3.0;
    s_peak = s_peak.clamp(min_pk.max(0.01), max_pk.max(0.02));
    let s_slide_eff = s_slide.max(s_peak + 0.02);

    if slip < s_peak {
        let u = (slip / s_peak).clamp(0.0, 1.0);
        let k = (s_peak * stiffness) / (mu_peak * fz);
        let mu = (((3.0 - 2.0 * k) + (k - 2.0) * u) * u * u + k * u) * mu_peak;
        let trail = (1.0 - u) * trail0 + u * trail1;
        (mu.max(0.0), trail)
    } else if slip < s_slide_eff {
        let t = ((slip - s_peak) / (s_slide_eff - s_peak)).clamp(0.0, 1.0);
        let decay = sample_ngp_decay(t);
        let mu = mu_kinetic + (mu_peak - mu_kinetic) * decay;
        let trail = decay * trail1;
        (mu.max(0.0), trail)
    } else {
        (mu_kinetic.max(0.0), 0.0)
    }
}

/// Exact port of `0x005325f0` over `NGP_SLIP_DECAY_TABLE` (10 intervals, 11 knots).
#[inline]
fn sample_ngp_decay(t: f32) -> f32 {
    let scaled = t.clamp(0.0, 1.0) * 10.0;
    let idx = (scaled.floor() as usize).min(9);
    let frac = scaled - idx as f32;
    NGP_SLIP_DECAY_TABLE[idx] * (1.0 - frac) + NGP_SLIP_DECAY_TABLE[idx + 1] * frac
}

/// Exact port of `RichardBurnsRally_SSE.exe!0x005322e0` (carcass deflection clamping against
/// target contact force `f_target`, stiffness `k`, and raw integrated deflection `deflect`).
///
/// The carcass spring outputs `f_spring = -k * deflect`. When `|f_spring|` exceeds `|f_target|`
/// (or opposes `f_target` in sign), deflection is clamped to `-f_target / k` (or `0.0`).
#[inline]
fn clamp_carcass_deflection(f_target: f32, stiffness: f32, raw_deflect: f32) -> f32 {
    let f_spring = -stiffness * raw_deflect;
    if f_target <= 0.0 {
        if f_target <= f_spring {
            if f_spring > 0.0 {
                return 0.0;
            }
            return raw_deflect;
        }
        if stiffness > 1e-3 {
            return -f_target / stiffness;
        }
    } else {
        if f_target < f_spring {
            if stiffness > 1e-3 {
                return -f_target / stiffness;
            }
            return 0.0;
        }
        if f_spring >= 0.0 {
            return raw_deflect;
        }
    }
    0.0
}
