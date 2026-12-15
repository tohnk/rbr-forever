//! Exact RBR 1.02 + NGP 7.5 combined-slip, carcass-relaxation, loose-soil rally tyre model.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` (`0x005360c0`, `0x00535310`,
//! `0x005334d0`, `0x005320c0`, `0x00533640`, `0x005338a0`, `0x005346f0`, `0x00535d60`,
//! `0x005322e0`, `0x00533760`, `0x00532b60`, `0x00531ba0`) and `NGP.dll` rev 779 patches
//! (`0x1005ab90`, `0x1005b520`, `0x1005b6e0`, `0x1005bcd0`, `0x10161a24..30`).

use std::f32::consts::TAU;

use crate::surface::{SurfaceMaterial, SurfaceType, TyreCompound};

/// NGP 7.5 rev 779 11-knot post-peak friction decay curve (`NGP.dll!0x10161a24..30` patched into
/// `0x00535310` at `0x535317, 0x535337, 0x535346, 0x53536a`).
pub const NGP_SLIP_DECAY_TABLE: [f32; 11] = [
    1.0, 0.95, 0.875, 0.775, 0.65, 0.50, 0.35, 0.20, 0.10, 0.05, 0.0,
];

/// Dry-air specific gas constant `R_air` (J/(kg·K), `NGP.dll!0x1005b367` `0x438f8000` -> `0x100b8040`).
const AIR_GAS_CONSTANT_J_KG_K: f32 = 287.0;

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
    /// Initial cavity gas reference temperature (Kelvin; compound `optimal_temp_k` from `NGP!0x1005b35d`).
    pub init_gas_temp_k: f32,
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
    /// Persistent world-space static scrub heading (`[state+0x80]`, `RBR!0x00531c70`, live under
    /// `NGP!0x1005b5c0 -> 0x005360c0 -> 0x00532b60 -> 0x00531c70`). Reset to `wheel_long` when
    /// airborne or `v_slip_mag >= 2.0 m/s`.
    pub scrub_heading_world: glam::Vec3,
}

impl TyreDynamicState {
    #[must_use]
    pub fn new(optimal_temp_k: f32) -> Self {
        let init_temp = if optimal_temp_k.is_finite() {
            optimal_temp_k.clamp(285.0, 390.0)
        } else {
            338.15
        };
        // `NGP.dll!0x1005b35d–0x1005b3c8`: initializes all 8 skin sectors, bulk tread, carcass,
        // and internal gas cavity to the compound's nominal operating temperature `optimal_temp_k`.
        Self {
            carcass_deflect_lat: 0.0,
            carcass_deflect_tors: 0.0,
            static_sliding: false,
            current_sector: 0,
            sector_temps_k: [init_temp; 8],
            sector_wear: [0.0; 8],
            tread_temp_k: init_temp,
            carcass_temp_k: init_temp,
            gas_temp_k: init_temp,
            init_gas_temp_k: init_temp,
            surface_temp_k: init_temp,
            core_temp_k: init_temp,
            puncture_state: TyrePunctureState::Intact,
            pressure_loss_pa: 0.0,
            rim_radius_m: 0.240,
            scrub_heading_world: glam::Vec3::ZERO,
        }
    }

    /// Ideal-gas live inflation pressure (Pa) scaled from `setup_pressure_pa` at `init_gas_temp_k`
    /// (`NGP.dll!0x1005b36e -> 0x100b8040`), reduced by any active puncture bleed down to
    /// atmospheric floor (`101_325 Pa`).
    ///
    /// Provenance: ngp_dll:0x100b8040
    #[must_use]
    pub fn live_pressure_pa(&self, setup_pressure_pa: f32) -> f32 {
        let nominal = if setup_pressure_pa.is_finite() {
            setup_pressure_pa.max(ATMOSPHERIC_PRESSURE_PA)
        } else {
            ATMOSPHERIC_PRESSURE_PA
        };
        let ref_t = if self.init_gas_temp_k.is_finite() {
            self.init_gas_temp_k.clamp(250.0, 420.0)
        } else {
            338.15
        };
        let gas_t = if self.gas_temp_k.is_finite() {
            self.gas_temp_k
        } else {
            ref_t
        };
        // Retail RBR 1.02 + NGP 7.5 (`A2-O2-8`, `A2-R2-3`): pure ideal-gas thermal pressure with
        // no puncture air-leak deflation or blowout collapse to atmospheric pressure.
        let hot = nominal * (gas_t / ref_t).clamp(0.75, 1.45);
        hot.max(ATMOSPHERIC_PRESSURE_PA)
    }

    /// Normalized gauge inflation ratio in `[0.0, 1.0]` (`0.0` = completely flat on rim, `1.0` = full pressure).
    #[must_use]
    pub fn inflation_ratio(&self, setup_pressure_pa: f32) -> f32 {
        let setup_p = if setup_pressure_pa.is_finite() {
            setup_pressure_pa
        } else {
            ATMOSPHERIC_PRESSURE_PA
        };
        let nominal_gauge = (setup_p - ATMOSPHERIC_PRESSURE_PA).max(50_000.0);
        let live_gauge = (self.live_pressure_pa(setup_p) - ATMOSPHERIC_PRESSURE_PA).max(0.0);
        (live_gauge / nominal_gauge).clamp(0.0, 1.0)
    }

    /// Effective rolling radius (`A2-O2-8`: retail RBR 1.02 + NGP 7.5 has no tyre puncture or
    /// air-leak blowout radius collapse; always uses nominal wheel radius).
    #[must_use]
    pub fn effective_radius(&self, nominal_radius: f32, _setup_pressure_pa: f32) -> f32 {
        if nominal_radius.is_finite() && nominal_radius > 0.05 {
            nominal_radius
        } else {
            0.315
        }
    }

    /// No-op in `AuthenticNgp75` (`A2-O2-8`): retail RBR 1.02 + NGP 7.5 has no tyre puncture /
    /// air-leak deflation mechanics (tread wear `0x3ce8` and suspension/rim damage only).
    pub fn inflict_puncture(&mut self, _rapid_blowout: bool, _setup_pressure_pa: f32) {
        self.puncture_state = TyrePunctureState::Intact;
        self.pressure_loss_pa = 0.0;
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
        self.scrub_heading_world = glam::Vec3::ZERO;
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
    /// NGP surface-class tyre stiffness performance ratio (`TyrePerformancePct{T,G,S}_NGP / 100.0`;
    /// `0.0` = disabled -> `1.0`). When surface and compound classes match (`NGP!0x1005b869–0x1005b938`),
    /// scales cornering & traction stiffness by `scale²` without scaling thermal heat input.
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
    /// Lateral peak friction coefficient (`[esi+0x1f8]` in `RBR!0x00531dda`).
    pub mu_lat: f32,
}

/// Retail low-speed static steering scrub / carcass twist aligning torque (`RBR!0x00531c70`,
/// live under NGP via `NGP!0x1005b5c0 -> 0x005360c0 -> 0x00532b60 -> 0x00531c70`).
///
/// Tracks `state.scrub_heading_world` (`[state+0x80]`, initialized along RBR's rearward contact
/// axis `wheel_rear = -wheel_fwd` so `wheel_lat × wheel_rear = +contact_normal`), re-orthogonalizes
/// against `contact_normal`, clamps lateral twist against
/// `clamp(Fz * mu_lat / 45_000, 0, 0.3) * clamp(2 - |v_hub|, 0, 1)`, applies creep relaxation
/// `(clamp(|v_hub|, 0.3, 100) - 0.3) * dt` (preserving retail's `0x00531e80` one-sided
/// `lat_proj > 0` check in Stage A, or symmetric in Stage B), and returns `-900.0 * lat_proj`
/// (N·m) to add directly to `aligning_torque_mz`.
///
/// Provenance: rbr_sse_non4gb:0x00531c70, rbr_sse_non4gb:0x005346f0, ngp_dll:0x1005b5c0
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn step_static_scrub_aligning_torque(
    state: &mut TyreDynamicState,
    grounded: bool,
    contact_normal: glam::Vec3,
    wheel_rear: glam::Vec3,
    wheel_lat: glam::Vec3,
    normal_load_n: f32,
    mu_lat: f32,
    v_hub_mag: f32,
    dt: f32,
) -> f32 {
    if !grounded || !v_hub_mag.is_finite() || !dt.is_finite() || dt <= 0.0 {
        state.scrub_heading_world = wheel_rear;
        return 0.0;
    }
    let static_blend = (2.0 - v_hub_mag.abs()).clamp(0.0, 1.0);
    if static_blend <= 0.0 {
        state.scrub_heading_world = wheel_rear;
        return 0.0;
    }
    let mut h = state.scrub_heading_world;
    if !h.is_finite() || h.length_squared() < 1e-6 {
        h = wheel_rear;
    }
    // Re-orthogonalize `h` against surface normal `n` (`0x00531c9c..0x00531d87`).
    let dn = h.dot(contact_normal);
    if dn.abs() > 0.005 {
        h -= contact_normal * dn;
        let len = h.length();
        if !len.is_finite() || len <= 0.1 {
            state.scrub_heading_world = wheel_rear;
            return 0.0;
        }
        h /= len;
    }
    let mut lat_proj = h.dot(wheel_lat);
    let max_lat = (normal_load_n.max(0.0) * mu_lat.max(0.0) * (1.0 / 45_000.0)).clamp(0.0, 0.3)
        * static_blend;
    let relax = (v_hub_mag.abs().clamp(0.3, 100.0) - 0.3) * dt;
    let mut modified = false;
    if relax > 0.0 && lat_proj > 0.0 {
        // Retail `0x00531e80`: relaxes positive `lat_proj` only.
        lat_proj = (lat_proj - relax).max(0.0);
        modified = true;
    }
    if lat_proj.abs() > max_lat {
        lat_proj = lat_proj.signum() * max_lat;
        modified = true;
    }
    if modified {
        h = (1.0 - lat_proj * lat_proj).max(0.0).sqrt() * wheel_rear + lat_proj * wheel_lat;
    }
    state.scrub_heading_world = h;
    -900.0 * lat_proj
}

/// Evaluates RBR 1.02 + NGP 7.5 tyre forces with persistent carcass relaxation and low-speed static blend.
///
/// Provenance: rbr_sse_non4gb:0x005360c0, rbr_sse_non4gb:0x00535310, rbr_sse_non4gb:0x005351a0, rbr_sse_non4gb:0x005338a0, rbr_sse_non4gb:0x00532b60, rbr_sse_non4gb:0x00531ba0, rbr_sse_non4gb:0x005320c0, rbr_sse_non4gb:0x00533640, rbr_sse_non4gb:0x00533760, rbr_sse_non4gb:0x005346f0, rbr_sse_non4gb:0x00535d60, ngp_dll:0x1005b520, ngp_dll:0x1005b6e0, ngp_dll:0x1005bcd0
pub fn step_tyre_forces(input: &TyreStepInput<'_>, state: &mut TyreDynamicState) -> TyreForces {
    // Reject non-finite or non-positive step parameters BEFORE mutating persistent tyre state.
    let all_finite = input.normal_load_n.is_finite()
        && input.v_long.is_finite()
        && input.v_lat.is_finite()
        && input.wheel_omega.is_finite()
        && input.spin_angle.is_finite()
        && input.spin_inertia.is_finite()
        && input.drive_torque_nm.is_finite()
        && input.brake_torque_max_nm.is_finite()
        && input.radius.is_finite()
        && input.pressure_pa.is_finite()
        && input.ambient_temp_k.is_finite()
        && input.weather_wetness.is_finite()
        && input.tyre_heat_scale.is_finite()
        && input.camber_sin_left.is_finite()
        && input.inclination_sin_outward.is_finite()
        && input.dt.is_finite();
    if !all_finite || input.dt <= 0.0 || input.radius <= 0.0 {
        return TyreForces {
            next_wheel_omega: if input.wheel_omega.is_finite() {
                input.wheel_omega.clamp(-250.0, 280.0)
            } else {
                0.0
            },
            ..TyreForces::default()
        };
    }

    let tyre = input.tyre;
    let surface = input.surface;
    let dt = input.dt.clamp(1e-5, 0.05);
    let v_total = input.v_long.hypot(input.v_lat);
    let r_nom = input.radius.max(0.08);
    let rim_hi = (r_nom - 0.02).max(0.05);
    let rim_lo = 0.18f32.min(rim_hi);
    state.rim_radius_m = if tyre.rim_radius.is_finite() {
        tyre.rim_radius.clamp(rim_lo, rim_hi)
    } else {
        rim_lo
    };

    // Track active circumferential tread sector (`0..8`) from accumulated spin angle.
    let active_sec = ((input.spin_angle.rem_euclid(TAU) / TAU) * 8.0) as usize % 8;
    state.current_sector = active_sec as u32;

    // Near-zero grounded normal load (`<= 1.0 N`): clear contact forces & carcass deflections,
    // while continuing free wheel-spin inertia and convective cooling just like an airborne wheel.
    let fz_in = input.normal_load_n;
    if fz_in <= 1.0 {
        state.reset_contact();
        // Retail RBR 1.02 + NGP 7.5 (`A2-O2-8`, `A2-R2-3`): no tyre puncture / air-leak deflation.
        state.puncture_state = TyrePunctureState::Intact;
        state.pressure_loss_pa = 0.0;
        let i_w = input.spin_inertia.max(0.4);
        let w_unbraked = input.wheel_omega + (input.drive_torque_nm / i_w) * dt;
        let brake_delta = (input.brake_torque_max_nm.max(0.0) / i_w) * dt;
        let next_wheel_omega = if w_unbraked.abs() <= brake_delta {
            0.0
        } else {
            w_unbraked - w_unbraked.signum() * brake_delta
        }
        .clamp(-250.0, 280.0);
        let radius = state.effective_radius(r_nom, input.pressure_pa).max(0.08);
        step_tyre_thermal(
            tyre,
            state,
            active_sec,
            radius,
            0.0,
            0.0,
            v_total,
            next_wheel_omega,
            0.0,
            0.0,
            input.ambient_temp_k,
            1.0,
            dt,
        );
        return TyreForces {
            next_wheel_omega,
            ..TyreForces::default()
        };
    }

    // Retail RBR 1.02 + NGP 7.5 (`A2-O2-8`): no tyre puncture / air-leak deflation / blowout collapse.
    state.puncture_state = TyrePunctureState::Intact;
    state.pressure_loss_pa = 0.0;

    let radius = state.effective_radius(r_nom, input.pressure_pa).max(0.08);

    // 1. Pressure-adjusted carcass stiffnesses (`0x005360c0` lines 263-272) using ideal-gas live pressure.
    let live_pressure = state.live_pressure_pa(input.pressure_pa);
    let press_stiff = tyre.sample_pressure_stiffness(live_pressure);
    let k_lat = (tyre.carcass_stiffness_lateral * press_stiff).max(12_000.0);
    let k_vert = (tyre.carcass_stiffness_vertical * press_stiff).max(40_000.0);

    // Torsional carcass stiffness attenuation below 10 m/s (`0x005360c0` lines 280-289).
    let tors_vel_scale = ((v_total - 10.0) * 0.1).clamp(0.0, 1.0) * 0.9 + 0.1;
    let k_tors = (tyre.carcass_stiffness_torsional * press_stiff * tors_vel_scale).max(2_000.0);

    // 2. Contact patch geometry (`0x005358f0`, `0x0053594f..0x00535a88`, `A2-O1-4`):
    //    `worn_tread_depth = (1 - sector_wear[active_sec]) * tread_depth`,
    //    `worn_r_outer = radius - sector_wear[active_sec] * tread_depth`,
    //    `half_len = sqrt((2 * worn_r_outer - pen) * pen)`,
    //    `contact_area = 2 * half_len * carcass_width`,
    //    `tread_contact_area = contact_area * tread_coverage`,
    //    `contact_pressure = F_z / tread_contact_area`.
    //    (Rolling circumferential speed `omega * radius` keeps unworn `radius`, `RBR!0x00532ae0`.)
    let tread_d = if tyre.tread_depth.is_finite() {
        tyre.tread_depth.clamp(0.001, 0.25)
    } else {
        0.01
    };
    let sector_wear = state.sector_wear[active_sec].clamp(0.0, 1.0);
    let worn_contact_r = (radius - sector_wear * tread_d).max(0.08);
    let pen = (fz_in / k_vert).clamp(0.002, worn_contact_r * 0.28);
    let half_len = ((2.0 * worn_contact_r - pen) * pen).max(1e-5).sqrt();
    let contact_len = 2.0 * half_len;
    let carcass_w = if tyre.carcass_width.is_finite() {
        tyre.carcass_width.clamp(0.10, 2.0)
    } else {
        0.20
    };
    let tread_cov = if tyre.tread_coverage.is_finite() {
        tyre.tread_coverage.clamp(0.05, 1.5)
    } else {
        0.80
    };
    let contact_area = (contact_len * carcass_w).max(1e-4);
    let tread_contact_area = (contact_area * tread_cov).max(1e-4);
    let contact_pressure_init = fz_in / tread_contact_area;

    // 3. Loose-soil sinkage, solid-vs-soil friction blend (`0x005351a0` dispatches four contact-solve
    //    branches; here blended continuously by sink fraction), and exact `0x005338a0` lateral +
    //    vertical soil plowing reactions (`plow_vert` adds to `Fz` before friction lookup).
    let inclination_cos = (1.0 - input.camber_sin_left * input.camber_sin_left)
        .max(0.25)
        .sqrt();
    let sw_h = if tyre.sidewall_height.is_finite() {
        tyre.sidewall_height.clamp(0.02, 1.5)
    } else {
        0.11
    };
    let deflect_ratio = (state.carcass_deflect_lat.abs() / sw_h).clamp(0.0, 1.0);
    let v_kmh = (v_total * 3.6).min(200.0);
    let speed_grip_scale = 1.0 - (v_kmh / 200.0) * 0.025;
    let (sink_depth, raw_mu_s, raw_mu_k, plow_lat, plow_vert) =
        if surface.soil_thickness > 1e-4 && surface.sink_factor > 0.0 {
            let sink =
                (contact_pressure_init * surface.sink_factor).clamp(0.0, surface.soil_thickness);
            let base_frac = (sink / surface.soil_thickness).clamp(0.0, 1.0);
            // Exact `NGP.dll!0x1005b842..0x1005b864` (`RP-18`): `speed_grip_scale` applies to
            // base static/kinetic & kinetic soil grip, NOT `myStaticSoil` (`grip_static_soil`).
            let mu_s = if surface.grip_static_soil > 0.01 {
                surface.grip_static_soil * (1.0 - base_frac)
                    + (surface.grip_static * speed_grip_scale) * base_frac
            } else {
                surface.grip_static * speed_grip_scale
            };
            let mu_k = if surface.grip_kinetic_soil > 0.01 {
                (surface.grip_kinetic_soil * (1.0 - base_frac) + surface.grip_kinetic * base_frac)
                    * speed_grip_scale
            } else {
                surface.grip_kinetic * speed_grip_scale
            };
            // Exact `0x005338a0` (`s2a_005338a0.asm` lines 60-104):
            // `raw = -rho * L * sink * v_lat * |v_lat|`;
            // `lat_share = (1 - d/h) * cos(camber)`, `vert_share = 1 - lat_share`;
            // `plow_lat = raw * lat_share`, `plow_vert = |raw| * vert_share` (added to `Fz`).
            let side_area = contact_len * sink;
            let raw_plow = -input.v_lat * input.v_lat.abs() * surface.soil_density * side_area;
            let lat_share = ((1.0 - deflect_ratio) * inclination_cos).clamp(0.0, 1.0);
            // `A2-O5-5` (`RBR!0x005338a0..0x00533a70`, wrapped unmodified by `NGP!0x1005be00`):
            // retail writes `plow_lat` and adds `plow_vert` directly to `Fz` with no `0.45 * Fz` clamp.
            let plow_l = raw_plow * lat_share;
            let plow_v = raw_plow.abs() * (1.0 - lat_share);
            (sink, mu_s, mu_k, plow_l, plow_v)
        } else {
            (
                0.0,
                surface.grip_static * speed_grip_scale,
                surface.grip_kinetic * speed_grip_scale,
                0.0,
                0.0,
            )
        };
    let fz = fz_in + plow_vert;
    let contact_pressure = fz / tread_contact_area;

    // 4. Effective static & kinetic friction coefficients (`0x005360c0`, `0x005320c0`, `0x0053655d`,
    //    `NGP!0x1003f76c..0x10040f03`, `NGP!0x1005b6e0`, `NGP!0x1005bec0`, `NGP!0x10089ee0`,
    //    and flat-tyre rim loss).
    let eff_wetness = surface.wetness.max(input.weather_wetness.clamp(0.0, 1.0));
    let surf_mult = tyre.surface_multiplier_with_wetness(surface, input.weather_wetness);
    let surf_idx = (surface.surface_type as usize).min(5);
    // Exact `rbr_sse:0x0053655d..0x0053659d` + `NGP!0x100b8820/0x100b88e0` (`A2-O1-5`):
    // dry wear scales by `1 + (WearFtr[surface_type] - 1) * wear`;
    // wet wear scales rubber temperature grip by `1 + (WetWearFactor - 1) * eff_wetness * wear` (unclamped).
    let wear_mult = (1.0 + (tyre.wear_factor[surf_idx] - 1.0) * sector_wear).clamp(0.50, 1.20);
    let wet_wear_mult = if tyre.wet_wear_factor.is_finite() {
        1.0 + (tyre.wet_wear_factor - 1.0) * eff_wetness * sector_wear
    } else {
        1.0
    };
    let temp_mult = (0.6 * tyre.sample_temp_grip(state.sector_temps_k[active_sec])
        + 0.4 * tyre.sample_temp_grip(state.tread_temp_k))
        * wet_wear_mult;
    let base_scale = surf_mult * temp_mult * wear_mult * tyre.performance_scale;

    let inclination_deg = input.inclination_sin_outward.clamp(-1.0, 1.0).asin().to_degrees();
    let (camber_grip_k, camber_scales_stiff) = ngp_inclination_grip_scale(inclination_deg);

    let load_mu_lat = tyre.sample_load_curve(&tyre.cornering_grip_factor, fz) * camber_grip_k;
    let load_mu_long = tyre.sample_load_curve(&tyre.traction_grip_factor, fz);

    let mu_s_lat = (raw_mu_s * base_scale * load_mu_lat).clamp(0.05, 2.10);
    let mu_k_lat = (raw_mu_k * base_scale * load_mu_lat).clamp(0.04, mu_s_lat);
    let mu_s_long = (raw_mu_s * base_scale * load_mu_long).clamp(0.05, 2.10);
    // Exact `rbr_sse:0x0053215d..0x0053217d` (`CTyre::FrictionLimits`): both lateral and
    // longitudinal kinetic friction scale by `CrnMyFct` (`load_mu_lat`), not `TrctMyFct`.
    let mu_k_long = (raw_mu_k * base_scale * load_mu_lat).clamp(0.04, mu_s_long);

    // Exact `NGP.dll!0x1005b869–0x1005b938`: `TyrePerformancePct{T,G,S}_NGP` scales both
    // cornering and traction stiffness tables by `(pct / 100)^2` ONLY for matching
    // `(SurfaceType, tyre.index)` pairs when `pct > 0`.
    let perf_class_matches = matches!(
        (surface.surface_type, tyre.index),
        (SurfaceType::Tarmac, 0..=2) | (SurfaceType::Gravel, 3..=5) | (SurfaceType::Snow, 6)
    );
    let ngp_perf_stiff_scale = if perf_class_matches && input.tyre_heat_scale > 0.0 {
        input.tyre_heat_scale * input.tyre_heat_scale
    } else {
        1.0
    };

    let crn_stiff_scale = if camber_scales_stiff { camber_grip_k } else { 1.0 };
    let crn_stiff = (tyre.sample_load_curve(&tyre.cornering_stiffness, fz)
        * press_stiff
        * ngp_perf_stiff_scale
        * crn_stiff_scale)
        .max(5_000.0);
    let trct_stiff = (tyre.sample_load_curve(&tyre.traction_stiffness, fz)
        * press_stiff
        * ngp_perf_stiff_scale)
        .max(5_000.0);

    // NGP 7.5 `0x1005b520` patched full-slide slip bounds (`4.25 * SlpPkCrn` capped at `1.0`, `1.0` long).
    let s_peak_lat = tyre.sample_load_curve(&tyre.peak_slip_angle, fz).clamp(0.06, 0.55);
    let s_slide_lat = (4.25 * s_peak_lat).min(1.0);
    let s_peak_long = tyre.sample_load_curve(&tyre.peak_slip_ratio, fz).clamp(0.06, 0.50);
    let s_slide_long = 1.0f32;

    // 5. Low-speed static vs rolling dynamic blend weights (`0x005346f0`: smooth ramp across
    //    `v_total` in `1..2 m/s`, `RP-18`).
    let v_wheel = input.wheel_omega * radius;
    let w_dyn = (v_total - 1.0).clamp(0.0, 1.0);
    let w_low = 1.0 - w_dyn;

    // 6. Exact RBR rolling resistance torque (`0x00531ba0`, `A2-O5-4`):
    // `T_rr = -0.5 * contact_len * mat.rolling_resistance * Fz * w_dyn * sign(spin)` (no wet mult).
    // Enters the wheel-spin torque balance ONCE (`0x005366d4–0x005366fb`); callers must NOT add
    // `rolling_resistance` a second time on top of `force_long`.
    let rr_torque_mag = 0.5 * contact_len * surface.rolling_resistance * fz * w_dyn;
    let roll_sign = if input.wheel_omega > 1e-4 {
        1.0
    } else if input.wheel_omega < -1e-4 {
        -1.0
    } else {
        0.0
    };
    let rolling_resistance_torque = -rr_torque_mag * roll_sign;
    let rolling_resistance = rolling_resistance_torque / radius;

    // 7. Coupled Backward-Euler torsional carcass + wheel-spin trial prediction (`0x005360c0` +
    //    `0x00535d60` + `0x00533760` + `0x005322e0`), computed BEFORE combined-slip direction
    //    splitting so high drive/brake torques share the exact same friction circle with lateral
    //    cornering forces even on the first substep from zero initial slip.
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

    // 8. Dynamic rolling brush-cubic + NGP 11-knot decay combined-slip evaluation (`0x00535310` + `0x005334d0`).
    let v_slip_lat = input.v_lat;
    let v_slip_long = v_wheel - input.v_long;
    let v_slip_long_try = omega_try * radius - input.v_long;
    let v_slip_long_eff = if v_slip_long_try.abs() > v_slip_long.abs() {
        v_slip_long_try
    } else {
        v_slip_long
    };
    let v_slip_mag = v_slip_lat.hypot(v_slip_long_eff);
    // `0x00533640`: kinetic velocity direction cosines so full slide stays strictly on friction circle.
    let (k_dir_lat, k_dir_long) = if v_slip_mag > 1e-3 {
        (v_slip_lat.abs() / v_slip_mag, v_slip_long_eff.abs() / v_slip_mag)
    } else {
        (1.0, 1.0)
    };
    let mu_k_lat_proj = mu_k_lat * k_dir_lat;
    let mu_k_long_proj = mu_k_long * k_dir_long;

    let v_ref_lat = v_total.max(0.5);
    // Exact `RBR!0x00535310` lines 107-123: ground-speed-referenced longitudinal slip ratio
    // (`(v_wheel - v_long) / |v_long|`), with a 0.5 m/s low-speed denominator guard for standstill.
    let v_ref_long = input.v_long.abs().max(0.5);

    // Camber thrust (`0x00535310` line 113-114): `0.10 * sin(camber)` lateral slip bias.
    let s_lat_signed = (v_slip_lat / v_ref_lat + 0.10 * input.camber_sin_left).clamp(-1.0, 1.0);
    let s_long_signed = (v_slip_long / v_ref_long).clamp(-1.0, 1.0);
    let slip_angle = (-input.v_lat / input.v_long.abs().max(1.0)).atan();

    let abs_lat = s_lat_signed.abs();
    let abs_long = s_long_signed.abs();
    let abs_long_try = (v_slip_long_try / v_ref_long).abs().clamp(0.0, 1.0);
    let abs_long_eff = abs_long.max(abs_long_try);

    // `0x00535310` lines 143-188: combined-slip direction normalization in `[0, 2]` peak/slide space,
    // shared symmetrically by both lateral and longitudinal envelopes.
    let f_lat = if abs_lat < s_peak_lat {
        abs_lat / s_peak_lat
    } else if abs_lat < s_slide_lat {
        1.0 + (abs_lat - s_peak_lat) / (s_slide_lat - s_peak_lat)
    } else {
        2.0
    };
    let f_long = if abs_long_eff < s_peak_long {
        abs_long_eff / s_peak_long
    } else if abs_long_eff < s_slide_long {
        1.0 + (abs_long_eff - s_peak_long) / (s_slide_long - s_peak_long)
    } else {
        2.0
    };

    let f_mag = f_lat.hypot(f_long);
    let (mu_s_lat_c, s_pk_lat_c, mu_s_long_env, s_pk_long_env) = if f_mag > 0.01 {
        let dir_lat = f_lat / f_mag;
        let dir_long = f_long / f_mag;
        let ms_lat = (mu_s_lat * dir_lat).max(mu_k_lat_proj);
        let sp_lat = s_slide_lat - (s_slide_lat - s_peak_lat) * dir_lat;
        let ms_long = (mu_s_long * dir_long).max(mu_k_long_proj);
        let sp_long = s_slide_long - (s_slide_long - s_peak_long) * dir_long;
        (ms_lat, sp_lat, ms_long, sp_long)
    } else {
        (mu_s_lat, s_peak_lat, mu_s_long, s_peak_long)
    };

    // Pneumatic trail bounds (`0x00535310` lines 189-201).
    let sink_t = (sink_depth * 33.333_336).clamp(0.0, 1.0);
    let trail0 = 0.333_333_34 - 0.083_333_34 * sink_t;
    let trail1 = 0.05 - 0.15 * sink_t;

    let (mu_lat_eval, trail_frac, norm_slip_lat_dyn) = eval_rbr_slip_curve(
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
    let (mu_long_env_dyn, _, norm_slip_long_dyn) = eval_rbr_slip_curve(
        abs_long_eff,
        s_pk_long_env,
        s_slide_long,
        mu_s_long_env,
        mu_k_long_proj,
        trct_stiff,
        fz,
        trail0,
        trail1,
    );

    // Ensure full peak traction/braking envelope is available during elastic buildup, while post-peak
    // sliding decays cleanly along the NGP 11-knot curve (`mu_long_env_dyn`).
    let mu_long_cap_dyn = if abs_long_try <= s_pk_long_env {
        mu_s_long_env
    } else {
        mu_long_env_dyn
    };

    // Enforce combined Coulomb friction ellipse across dynamic `(mu_long_cap_dyn, mu_lat_eval)`
    // before adding separate loose-soil hydrodynamic plowing (`plow_lat`).
    let dyn_ell = (mu_long_cap_dyn / mu_s_long.max(1e-4)).hypot(mu_lat_eval / mu_s_lat.max(1e-4));
    let (mu_long_cap_dyn, mu_lat_eval) = if dyn_ell > 1.0 {
        (mu_long_cap_dyn / dyn_ell, mu_lat_eval / dyn_ell)
    } else {
        (mu_long_cap_dyn, mu_lat_eval)
    };

    // Dynamic target lateral contact force (+ lateral soil plowing `0x00535d60` line 197).
    let f_lat_dyn_target = -s_lat_signed.signum() * mu_lat_eval * fz + plow_lat;
    let pneumatic_trail_m = 0.5 * contact_len * trail_frac * w_dyn;

    // Shared low-speed static friction budget (`RBR!0x00533760`): combine raw longitudinal demand,
    // raw lateral carcass spring, and low-speed lateral damping inside one shared friction circle/
    // ellipse so combined low-speed force NEVER exceeds the tyre's friction budget.
    let raw_deflect_lat = state.carcass_deflect_lat + input.v_lat * dt;
    let mu_lat_low_lim = if state.static_sliding {
        mu_k_lat
    } else {
        mu_s_lat
    };
    let mu_long_low_lim = if state.static_sliding {
        mu_k_long
    } else {
        mu_s_long
    };
    let (low_deflect_lat, f_lat_low, f_long_cap_low, low_sliding) = if w_low > 1e-4 {
        let f_long_low_raw = t_road_elastic / radius;
        let f_lat_low_raw = -k_lat * raw_deflect_lat * inclination_cos - input.v_lat * 1_200.0;
        let lim_long = (fz * mu_long_low_lim).max(1e-3);
        let lim_lat = (fz * mu_lat_low_lim).max(1e-3);
        let norm_low = (f_long_low_raw / lim_long).hypot(f_lat_low_raw / lim_lat);
        if norm_low > 1.0 {
            let scale = 1.0 / norm_low;
            (
                raw_deflect_lat * scale,
                f_lat_low_raw * scale,
                f_long_low_raw.abs() * scale,
                true,
            )
        } else {
            (raw_deflect_lat, f_lat_low_raw, lim_long, false)
        }
    } else {
        (0.0, 0.0, fz * mu_long_low_lim, false)
    };

    let t_road_max = (f_long_cap_low * w_low + fz * mu_long_cap_dyn * w_dyn).max(0.0) * radius;

    let (next_wheel_omega, next_deflect_tors, force_long) =
        if t_road_elastic.abs() <= t_road_max && !(w_low > 0.1 && low_sliding) {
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
    //    Pass `k_lat * inclination_cos` into `clamp_carcass_deflection` (`rbr_sse:0x00535df4`, `RP-16`)
    //    so `inclination_cos` cancels cleanly at saturated lateral grip.
    let dyn_deflect_lat =
        clamp_carcass_deflection(f_lat_dyn_target, k_lat * inclination_cos, raw_deflect_lat);
    let next_deflect_lat = low_deflect_lat * w_low + dyn_deflect_lat * w_dyn;
    state.carcass_deflect_lat = next_deflect_lat;

    let f_lat_dyn = -k_lat * dyn_deflect_lat * inclination_cos;
    let mut force_lat = f_lat_low * w_low + f_lat_dyn * w_dyn;
    if w_low > 0.0 {
        let v_slip_omega_now = (next_wheel_omega * radius - input.v_long) / radius;
        if force_lat * input.v_lat > 0.0 {
            let atten = (1.0 - 5.0 * v_slip_omega_now * v_slip_omega_now).clamp(0.6, 1.0);
            force_lat *= atten * w_low + w_dyn;
        }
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

    // 11. Native post-peak mechanical wear (`RBR!0x0053645e–0x00536482 -> 0x00534324–0x00534465`)
    //     sampled against the pre-heat contact-sector temperature bracket BEFORE advancing the
    //     8-sector thermal ODE (`RBR!0x00534090`, `0x00534480`, `0x005345a0`, `NGP!0x1004d330..0x1004d5c0`).
    let v_slip_long_final = next_wheel_omega * radius - input.v_long;
    let norm_slip_low = if state.static_sliding { 2.0 } else { 0.0 };
    let norm_slip_combined =
        w_low * norm_slip_low + w_dyn * norm_slip_lat_dyn.max(norm_slip_long_dyn);
    step_tyre_wear(
        tyre,
        state,
        active_sec,
        contact_pressure,
        norm_slip_combined,
        v_slip_lat,
        v_slip_long_final,
        dt,
    );

    // `NGP.dll!0x1005bcd0` (`0x1005bd03..0x1005bda6`): multiplies `(0.1 * min(|deg|, 10)^2 + 1.0)`
    // by positive `TyreDef+0x100` (`FlexHeatFtr_NGP`, default `1.0`).
    let flex_heat_ftr = if tyre.flex_heat_ftr.is_finite() && tyre.flex_heat_ftr > 0.0 {
        tyre.flex_heat_ftr
    } else {
        1.0
    };
    let camber_deg_clamped = inclination_deg.abs().min(10.0);
    let camber_heat_scale = (0.1 * camber_deg_clamped * camber_deg_clamped + 1.0) * flex_heat_ftr;
    let rolling_heat_power = (rolling_resistance_torque * next_wheel_omega).abs() * camber_heat_scale;
    let slip_power = (force_long * v_slip_long_final).abs() + (force_lat * v_slip_lat).abs();
    step_tyre_thermal_full(
        tyre,
        state,
        active_sec,
        radius,
        tread_contact_area,
        contact_pressure,
        eff_wetness,
        surface.sidewall_wet_cooling,
        v_total,
        next_wheel_omega,
        slip_power,
        rolling_heat_power,
        input.ambient_temp_k,
        1.0,
        dt,
    );

    let final_slip_ratio = ((next_wheel_omega * radius - input.v_long) / v_ref_long).clamp(-1.0, 1.0);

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
        mu_lat: mu_s_lat,
    }
}

/// Advances per-sector mechanical tread wear matching `RBR!0x00534324–0x00534465`:
/// active only when `v_slip_lat² + v_slip_long² > 0.4` and post-peak `norm_slip > 1.0`,
/// accumulating `contact_pressure * clamp(norm_slip - 1, 0, 1) * RubWear_T(T_skin) * |v_slip| * dt * 1.8e-8`.
///
/// Provenance: rbr_sse_non4gb:0x00534090
#[allow(clippy::too_many_arguments)]
pub fn step_tyre_wear(
    tyre: &TyreCompound,
    state: &mut TyreDynamicState,
    active_sec: usize,
    contact_pressure_pa: f32,
    norm_slip: f32,
    v_slip_lat: f32,
    v_slip_long: f32,
    dt: f32,
) {
    if !contact_pressure_pa.is_finite()
        || !norm_slip.is_finite()
        || !v_slip_lat.is_finite()
        || !v_slip_long.is_finite()
        || !dt.is_finite()
        || dt <= 0.0
        || contact_pressure_pa <= 0.0
    {
        return;
    }
    let active_sec = active_sec % 8;
    let v_slip_sq = v_slip_lat * v_slip_lat + v_slip_long * v_slip_long;
    if v_slip_sq <= 0.4 {
        return;
    }
    let wear_slip = (norm_slip - 1.0).clamp(0.0, 1.0);
    if wear_slip <= 0.0 {
        return;
    }
    let rub_wear = tyre.sample_temp_wear(state.sector_temps_k[active_sec]);
    let v_slip_mag = v_slip_sq.sqrt();
    let dw = contact_pressure_pa * wear_slip * rub_wear * v_slip_mag * dt.clamp(1e-5, 0.05) * 1.8e-8;
    if dw.is_finite() && dw > 0.0 {
        state.sector_wear[active_sec] = (state.sector_wear[active_sec] + dw).clamp(0.0, 1.0);
    }
}

/// Piecewise-linear contact-pressure conductance table (`rbr_sse:0x00530c50` `0x154..0x180`,
/// `NGP.dll!0x1005b060..0x1005b19e` scaled `P_KNOTS`, `A2-O1-2`).
#[must_use]
pub fn contact_conductance_with_knots(contact_pressure_pa: f32, p_knots: &[f32; 6]) -> f32 {
    const C_KNOTS: [f32; 6] = [0.50, 0.80, 0.93, 1.05, 1.10, 1.20];
    if !contact_pressure_pa.is_finite()
        || !p_knots[0].is_finite()
        || contact_pressure_pa <= p_knots[0]
    {
        return C_KNOTS[0];
    }
    for i in 0..5 {
        let lo = p_knots[i];
        let hi = p_knots[i + 1];
        if contact_pressure_pa <= hi {
            let span = hi - lo;
            if !span.is_finite() || span <= 0.0 {
                return C_KNOTS[i];
            }
            let t = (contact_pressure_pa - lo) / span;
            return C_KNOTS[i] + (C_KNOTS[i + 1] - C_KNOTS[i]) * t;
        }
    }
    C_KNOTS[5]
}

/// Piecewise-linear contact-pressure conductance table using unscaled retail knots
/// (`rbr_sse:0x00530c50` `0x154..0x180`).
#[must_use]
pub fn contact_conductance(contact_pressure_pa: f32) -> f32 {
    const P_KNOTS: [f32; 6] = [50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0];
    contact_conductance_with_knots(contact_pressure_pa, &P_KNOTS)
}

/// Advances the 8-sector tyre surface, bulk tread, carcass, and inner cavity gas thermal ODE
/// (`RBR!0x00534090`, `0x00534480`, `0x005345a0`, `NGP!0x100455c0`, `NGP!0x1004d330..0x1004d5c0`).
///
/// Convenience wrapper over [`step_tyre_thermal_full`] using nominal `130 kPa` contact pressure
/// (`contact_conductance = 1.05`) and `0.0` sidewall wet-cooling multiplier.
///
/// Provenance: rbr_sse_non4gb:0x00530c50, rbr_sse_non4gb:0x00534090, rbr_sse_non4gb:0x00534480, rbr_sse_non4gb:0x005345a0, ngp_dll:0x100455c0, ngp_dll:0x1004d330, ngp_dll:0x1004d360, ngp_dll:0x1004d3b0, ngp_dll:0x1004d3f0, ngp_dll:0x1004d430, ngp_dll:0x1004d480, ngp_dll:0x1004d5c0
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
    step_tyre_thermal_full(
        tyre,
        state,
        active_sec,
        radius,
        contact_area_m2,
        130_000.0,
        surface_wetness,
        0.0,
        v_car,
        wheel_omega,
        slip_power_w,
        rolling_heat_w,
        ambient_temp_k,
        tyre_heat_scale,
        dt,
    );
}

/// Full 8-sector tyre thermal ODE with explicit contact pressure (Pa, for `rbr_sse:0x00530c50`
/// 6-knot `contact_conductance`) and surface sidewall wet-cooling multiplier (`p[10]`,
/// `NGP.dll!FUN_100b8730` + `0x1004d480`).
///
/// Provenance: rbr_sse_non4gb:0x00530c50, rbr_sse_non4gb:0x00534090, ngp_dll:0x100455c0, ngp_dll:0x1004d330..0x1004d632
#[allow(clippy::too_many_arguments)]
pub fn step_tyre_thermal_full(
    tyre: &TyreCompound,
    state: &mut TyreDynamicState,
    active_sec: usize,
    radius: f32,
    contact_area_m2: f32,
    contact_pressure_pa: f32,
    surface_wetness: f32,
    sidewall_wet_cooling: f32,
    v_car: f32,
    wheel_omega: f32,
    slip_power_w: f32,
    rolling_heat_w: f32,
    ambient_temp_k: f32,
    tyre_heat_scale: f32,
    dt: f32,
) {
    let inputs_ok = radius.is_finite()
        && contact_area_m2.is_finite()
        && contact_pressure_pa.is_finite()
        && surface_wetness.is_finite()
        && sidewall_wet_cooling.is_finite()
        && v_car.is_finite()
        && wheel_omega.is_finite()
        && slip_power_w.is_finite()
        && rolling_heat_w.is_finite()
        && ambient_temp_k.is_finite()
        && tyre_heat_scale.is_finite()
        && dt.is_finite()
        && dt > 0.0;
    if !inputs_ok {
        return;
    }

    let active_sec = active_sec % 8;
    let dt = dt.clamp(1e-5, 0.05);
    let t_amb = ambient_temp_k.clamp(220.0, 340.0);
    // `NGP!0x1004d360`: ambient shifts 1.02's `293.14 K` reference air to live ISA air temp.
    let t_air_surf = 298.15 - 293.14 + t_amb;
    let t_road_contact = 303.0 - 293.14 + t_amb;
    let tread_w = if tyre.tread_width.is_finite() {
        tyre.tread_width.clamp(0.12, 2.0)
    } else {
        0.20
    };
    let r_outer = radius.clamp(0.20, 2.25);
    let sw_h = if tyre.sidewall_height.is_finite() {
        tyre.sidewall_height.clamp(0.04, 1.5)
    } else {
        0.11
    };
    let tread_d = if tyre.tread_depth.is_finite() {
        tyre.tread_depth.clamp(0.001, 0.25)
    } else {
        0.01
    };
    let carc_t = if tyre.carcass_thickness.is_finite() {
        tyre.carcass_thickness.clamp(0.001, 0.25)
    } else {
        0.005
    };
    let r_carc = if tyre.carcass_radius.is_finite() {
        tyre.carcass_radius.clamp(0.10, 2.0)
    } else {
        (r_outer - tread_d).max(0.10)
    };
    // Exact `NGP!0x1004d49f..0x1004d4fc` (`A2-O1-3`):
    // `r_rim = carcass_radius + tread_depth - sidewall_height`,
    // `r_sidewall_mid = 0.5 * (r_rim + carcass_radius)`,
    // `area_sidewall = TAU * (carcass_radius^2 - r_rim^2)`.
    let r_rim = (r_carc + tread_d - sw_h).clamp(0.05, (r_carc - 0.005).max(0.05));
    let r_sidewall_mid = 0.5 * (r_rim + r_carc);
    // Exact `rbr_sse:0x00530c50` inner cavity radius `carcass_radius - 2 * carcass_thickness`.
    let r_inner = (r_carc - 2.0 * carc_t).max(r_rim);

    // Effective convective airflow velocity:
    // - Tread surface sectors (`RBR!0x00534480` + `NGP!0x1004d430`): `(clamp(v*0.1, 0, 1)*0.5 + 1)*30`
    //   (`30..45 W/(m²·K)`).
    // - Carcass sidewalls (`NGP!0x1004d480`): `20 + 6 * (1 + p[10]_if_contact) * max(|v_car|, |omega| * r_mid)^0.78`.
    let v_eff_side = v_car.abs().max(wheel_omega.abs() * r_sidewall_mid).min(500.0);
    let v_pow_side = v_eff_side.powf(0.78);
    let in_contact = contact_area_m2 > 1e-5;
    let side_wet_mult = if in_contact {
        1.0 + sidewall_wet_cooling.clamp(0.0, 4.0)
    } else {
        1.0
    };

    // Circumferential tread, sidewall & inner cavity areas (`0x00530c50`, `0x005345b8`, `0x1004d3b0`, `0x1004d480`, `0x1004d5c0`).
    let area_circum = TAU * r_outer * tread_w;
    let area_sec = area_circum * 0.125;
    let area_tread_to_carc = TAU * r_carc * tread_w;
    let area_sidewall = (r_carc * r_carc - r_rim * r_rim).max(0.0) * TAU;
    let area_inner = (r_inner * r_inner - r_rim * r_rim).max(0.0) * TAU + r_inner * TAU * tread_w;

    // Exact RBR 1.02 + NGP 7.5 thermal conductivities & specific heats (`rbr_sse:0x00530c50`,
    // `NGP!0x100455c0` `TyreHeatFlowFtr_NGP = 800.0`, `NGP!0x1005b053..0x1005b19e`):
    // `k_tread = 1.0 W/(m·K)`, `k_carcass = 2.0 W/(m·K)`, `c_p_rubber = 2000.0 J/(kg·K)`,
    // `c_v_gas = 742.85718 J/(kg·K)`.
    const K_TREAD: f32 = 1.0;
    const K_CARCASS: f32 = 2.0;
    let heat_flow_ftr = if tyre.tyre_heat_flow_ftr.is_finite() && tyre.tyre_heat_flow_ftr > 0.0 {
        tyre.tyre_heat_flow_ftr.clamp(10.0, 10_000.0)
    } else {
        800.0
    };
    let wet_boost = surface_wetness.clamp(0.0, 1.0) * 3.0;
    let wet_term = 2.0 + wet_boost;
    let cooling_ftr = if tyre.sidewall_cooling_ftr.is_finite() && tyre.sidewall_cooling_ftr > 0.0 {
        tyre.sidewall_cooling_ftr
    } else {
        6.0
    };
    let h_sec_air = ((v_car.abs() * 0.1).clamp(0.0, 1.0) * 0.5 + 1.0) * 30.0;
    let h_side_air = 20.0 + cooling_ftr * side_wet_mult * v_pow_side;
    let c_sec = if tyre.mass_skin_kg.is_finite() {
        (tyre.mass_skin_kg * 2_000.0).clamp(20.0, 1.0e7)
    } else {
        100.0
    };
    let c_tread = if tyre.mass_tread_kg.is_finite() {
        (tyre.mass_tread_kg * 2_000.0).clamp(1_000.0, 1.0e8)
    } else {
        6_000.0
    };
    let c_carcass = if tyre.mass_carcass_kg.is_finite() {
        (tyre.mass_carcass_kg * 2_000.0).clamp(2_500.0, 1.0e8)
    } else {
        15_000.0
    };
    let gas_vol = if tyre.gas_volume_m3.is_finite() {
        tyre.gas_volume_m3.clamp(1e-4, 50.0)
    } else {
        0.03
    };
    let init_gas_t = if state.init_gas_temp_k.is_finite() {
        state.init_gas_temp_k.clamp(250.0, 420.0)
    } else {
        338.15
    };
    let gas_mass_kg = (200_000.0 * gas_vol) / (AIR_GAS_CONSTANT_J_KG_K * init_gas_t);
    // Exact `rbr_sse:0x00530c50` gas specific heat (`0x4439b6db` = `5200.0 / 7.0 ≈ 742.85718 J/(kg·K)`).
    let c_gas = (gas_mass_kg * f32::from_bits(0x4439_b6db)).clamp(12.0, 1.0e7);

    let max_t = if tyre.temp_knots_k[7].is_finite() {
        (tyre.temp_knots_k[7] + 30.0).clamp(460.0, 900.0)
    } else {
        460.0
    };
    let sanitize_temp = |t: f32, hi: f32| -> f32 {
        if t.is_finite() {
            t.clamp(t_amb, hi)
        } else {
            t_amb
        }
    };
    for t in &mut state.sector_temps_k {
        *t = sanitize_temp(*t, max_t);
    }
    state.tread_temp_k = sanitize_temp(state.tread_temp_k, max_t);
    state.carcass_temp_k = sanitize_temp(state.carcass_temp_k, max_t);
    state.gas_temp_k = sanitize_temp(state.gas_temp_k, max_t.min(430.0));

    // Exact RBR `0x00534090` + NGP frictional heat partition & hot/wet surface damping:
    // 70% near-surface (90% kept on skin, 10% passed down with 20% returned), 30% deeper
    // (60% bulk tread, 40% carcass); NGP hot threshold is 40 °C (`HOT_ABOVE = 40.0`).
    let heat_scale = tyre_heat_scale.clamp(0.4, 2.0);
    let p_fric = ((0.5 * rolling_heat_w.max(0.0) + slip_power_w.max(0.0)) * heat_scale).min(90_000.0);
    let p_near = p_fric * 0.70;
    let p_deeper = p_fric * 0.30;
    let p_passed = p_near * 0.10;
    let p_surf_kept = p_near - p_passed;
    let p_returned = p_passed * 0.20;
    let p_tread_in = (p_passed - p_returned) + p_deeper * 0.60;
    let p_carc_in = p_deeper * 0.40;

    let t_tread_old = state.tread_temp_k;
    let t_sec_active = state.sector_temps_k[active_sec];
    let hot = (((0.5 * (t_tread_old + t_sec_active) - 273.15) - 40.0) * 0.0125).clamp(0.0, 1.0);
    let wet_damping = 1.0 / (wet_term / K_TREAD + 1.0);
    let surf_factor = (1.0 - 0.6 * hot) * wet_damping;
    let q_surf_in = surf_factor * p_surf_kept + p_returned;

    // Contact-patch heat conduction into the road (`RBR!0x00530c50` + `0x0053425f..0x00534290`):
    // `h_road = contact_conductance(contact_pressure_pa) * (1500 + 4500 * hot) * (1 + wet_boost)` W/(m²·K).
    let q_road_loss = if in_contact {
        let area_c = contact_area_m2.min(2.0);
        let cond =
            contact_conductance_with_knots(contact_pressure_pa, &tyre.conductance_pressure_knots_pa);
        let h_road = cond * (1_500.0 + 4_500.0 * hot) * (1.0 + wet_boost);
        let raw_q = (t_sec_active - t_road_contact) * h_road * area_c;
        let max_q_no_overshoot = (t_sec_active - t_road_contact).abs() * (c_sec / dt);
        if raw_q.is_finite() && max_q_no_overshoot.is_finite() && max_q_no_overshoot >= 0.0 {
            raw_q.clamp(-max_q_no_overshoot, max_q_no_overshoot)
        } else {
            0.0
        }
    } else {
        0.0
    };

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
        // 1 mm skin conduction (`* 1000.0 * K_TREAD`, `0x00534480` line 19 & `NGP!0x1004d3f0`).
        let q_to_tread = (t_s - t_tread_old) * 1_000.0 * K_TREAD * area_sec;
        q_sec_to_tread_total += q_to_tread;
        let next = t_s + ((q_in - q_air - q_to_tread) / c_sec) * dt;
        state.sector_temps_k[s] = sanitize_temp(next, max_t);
    }

    // 2. Bulk tread <-> carcass <-> cavity gas & sidewalls (`0x005345a0` + `0x100455c0` + `0x1004d480` + `0x1004d5c0`).
    let q_tread_to_carc =
        (t_tread_old - state.carcass_temp_k) * heat_flow_ftr * K_CARCASS * area_tread_to_carc;
    let q_carc_to_gas = (state.carcass_temp_k - state.gas_temp_k) * 30.0 * area_inner;
    let q_carc_to_air = (state.carcass_temp_k - t_air_surf) * h_side_air * area_sidewall;

    state.tread_temp_k = sanitize_temp(
        t_tread_old + ((q_sec_to_tread_total + p_tread_in - q_tread_to_carc) / c_tread) * dt,
        max_t,
    );
    state.carcass_temp_k = sanitize_temp(
        state.carcass_temp_k
            + ((q_tread_to_carc + p_carc_in - q_carc_to_gas - q_carc_to_air) / c_carcass) * dt,
        max_t,
    );
    state.gas_temp_k = sanitize_temp(
        state.gas_temp_k + (q_carc_to_gas / c_gas) * dt,
        max_t.min(430.0),
    );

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

/// Exact NGP 7.5 inclination grip factor (`NGP.dll!0x1005bec0` camber helper, called from
/// `0x1005bcd0` — note `0x1005bec0` is unexported in Ghidra's `functions` table).
///
/// Negative `deg` (top of tyre leans INWARD, standard rally negative camber) adds `+1%/deg`
/// cornering grip up to `1.05` across `-5°..-10°`, then drops `-2.5%/deg` beyond `-10°`.
/// Positive `deg` (top leans outward under body roll) loses `1%/deg` up to `+5°` and
/// `1.25%/deg` past `+5°`. Returns `(grip_scale, also_scale_cornering_stiffness)`.
///
/// Provenance: ngp_dll:0x1005bcd0
#[must_use]
pub fn ngp_inclination_grip_scale(deg: f32) -> (f32, bool) {
    if !deg.is_finite() {
        return (1.0, false);
    }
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

/// Exact port of `RichardBurnsRally_SSE.exe!0x005334d0` (C1 Hermite cubic rising slip curve,
/// NGP 7.5 11-knot post-peak friction decay `0x005325f0`, pneumatic trail fraction, and
/// normalized slip in `[0, 2]`).
///
/// Provenance: rbr_sse_non4gb:0x005334d0, rbr_sse_non4gb:0x005325f0
#[allow(clippy::too_many_arguments)]
#[inline]
pub fn eval_rbr_slip_curve(
    slip: f32,
    mut s_peak: f32,
    s_slide: f32,
    mu_peak: f32,
    mu_kinetic: f32,
    stiffness: f32,
    fz: f32,
    trail0: f32,
    trail1: f32,
) -> (f32, f32, f32) {
    if !slip.is_finite()
        || !s_peak.is_finite()
        || !s_slide.is_finite()
        || !mu_peak.is_finite()
        || !mu_kinetic.is_finite()
        || !stiffness.is_finite()
        || !fz.is_finite()
        || mu_peak <= 1e-6
        || fz <= 1e-3
        || stiffness <= 1e-3
    {
        return (0.0, 0.0, 0.0);
    }

    // Exact `0x005334d0` lines 6-16: clamp `s_peak` into `[1.2, 3.6] * (mu_peak * Fz / stiffness)`
    // with NO artificial floor, and preserve the supplied `s_slide` boundary verbatim (at `k = 3.6`,
    // the native cubic reaches `1.00521 * mu_peak` near `u = 8/9`, and when `s_peak >= s_slide`
    // any `slip >= s_peak` immediately takes the kinetic branch at `0x005335af`).
    let min_pk = ((mu_peak * fz) / stiffness) * 1.2;
    let max_pk = min_pk * 3.0;
    if !min_pk.is_finite() || min_pk <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    s_peak = s_peak.clamp(min_pk, max_pk);

    if slip < s_peak {
        let u = (slip / s_peak).clamp(0.0, 1.0);
        let k = (s_peak * stiffness) / (mu_peak * fz);
        let mu = (((3.0 - 2.0 * k) + (k - 2.0) * u) * u * u + k * u) * mu_peak;
        let trail = (1.0 - u) * trail0 + u * trail1;
        (mu.max(0.0), trail, u)
    } else if slip < s_slide {
        let t = ((slip - s_peak) / (s_slide - s_peak)).clamp(0.0, 1.0);
        let decay = sample_ngp_decay(t);
        let mu = mu_kinetic + (mu_peak - mu_kinetic) * decay;
        let trail = decay * trail1;
        (mu.max(0.0), trail, 1.0 + t)
    } else {
        (mu_kinetic.max(0.0), 0.0, 2.0)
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

#[cfg(test)]
mod wave6_low_tests {
    use super::*;
    use crate::surface::{StageSurface, SurfaceMaterial, SurfaceType};

    #[test]
    fn heldout_rerbr_wave6_low_tyre_rp16_rp18() {
        let mut tyre = TyreCompound::default_for(StageSurface::Gravel);
        tyre.cornering_grip_factor = [1.0; 8];
        tyre.traction_grip_factor = [1.0; 8];
        tyre.cornering_stiffness = [90_000.0; 8];
        tyre.traction_stiffness = [90_000.0; 8];

        // 1. RP-16: Saturated lateral grip at ~27 deg camber must NOT double-attenuate by extra cos(camber).
        let mut surf_dry = SurfaceMaterial::synthetic_tarmac();
        surf_dry.grip_static = 1.0;
        surf_dry.grip_kinetic = 0.90;
        surf_dry.soil_thickness = 0.0;
        surf_dry.sink_factor = 0.0;
        let eval_sat_lat = |camber_sin: f32| {
            let mut st = TyreDynamicState::new(300.0);
            let mut last = TyreForces::default();
            for _ in 0..80 {
                last = step_tyre_forces(
                    &TyreStepInput {
                        tyre: &tyre,
                        surface: &surf_dry,
                        normal_load_n: 4_000.0,
                        v_long: 25.0,
                        v_lat: 12.0,
                        wheel_omega: 25.0 / 0.31,
                        spin_angle: 0.0,
                        spin_inertia: 1.1,
                        drive_torque_nm: 0.0,
                        brake_torque_max_nm: 0.0,
                        radius: 0.31,
                        pressure_pa: 200_000.0,
                        ambient_temp_k: 293.15,
                        weather_wetness: 0.0,
                        tyre_heat_scale: 1.0,
                        camber_sin_left: camber_sin,
                        inclination_sin_outward: 0.0,
                        dt: 1.0 / 720.0,
                    },
                    &mut st,
                );
            }
            last.force_lat.abs()
        };
        let f_flat = eval_sat_lat(0.0);
        let f_camber = eval_sat_lat(0.45);
        assert!(
            (f_camber - f_flat).abs() / f_flat < 0.015,
            "RP-16: saturated lateral force must not double-attenuate by cos(camber): flat={f_flat:.1}, cambered={f_camber:.1}"
        );

        // 2. RP-18: `w_dyn` uses `v_total` only (stationary car with spinning wheel stays in static branch).
        let mut st_spin = TyreDynamicState::new(300.0);
        let f_spin = step_tyre_forces(
            &TyreStepInput {
                tyre: &tyre,
                surface: &surf_dry,
                normal_load_n: 4_000.0,
                v_long: 0.0,
                v_lat: 0.0,
                wheel_omega: 25.0,
                spin_angle: 0.0,
                spin_inertia: 1.1,
                drive_torque_nm: 0.0,
                brake_torque_max_nm: 0.0,
                radius: 0.31,
                pressure_pa: 200_000.0,
                ambient_temp_k: 293.15,
                weather_wetness: 0.0,
                tyre_heat_scale: 1.0,
                camber_sin_left: 0.0,
                inclination_sin_outward: 0.0,
                dt: 1.0 / 720.0,
            },
            &mut st_spin,
        );
        assert!(
            f_spin.rolling_resistance.abs() < 1e-6,
            "RP-18: w_dyn must be 0 when v_total=0 even if wheel spins (got rr={})",
            f_spin.rolling_resistance
        );

        // 3. RP-18: `grip_static_soil` skips `speed_grip_scale` when resting purely on loose soil
        //    (`base_frac = 0`), whereas solid `grip_static` at identical `0.90` is attenuated by
        //    `1 - (198/200) * 0.025 = 0.97525` at `55 m/s`.
        let mut surf_soil = SurfaceMaterial::synthetic_gravel();
        surf_soil.surface_type = SurfaceType::Gravel;
        surf_soil.grip_static = 0.90;
        surf_soil.grip_kinetic = 0.70;
        surf_soil.grip_static_soil = 0.90;
        surf_soil.grip_kinetic_soil = 0.70;
        surf_soil.soil_thickness = 1.0;
        surf_soil.sink_factor = 1e-9;
        let mut surf_solid = surf_soil.clone();
        surf_solid.soil_thickness = 0.0;
        surf_solid.sink_factor = 0.0;
        let eval_peak_55 = |surf: &SurfaceMaterial| {
            let mut st = TyreDynamicState::new(300.0);
            let mut peak = 0.0f32;
            for _ in 0..80 {
                let f = step_tyre_forces(
                    &TyreStepInput {
                        tyre: &tyre,
                        surface: surf,
                        normal_load_n: 4_000.0,
                        v_long: 55.0,
                        v_lat: 55.0 * 0.08,
                        wheel_omega: 55.0 / 0.31,
                        spin_angle: 0.0,
                        spin_inertia: 1.1,
                        drive_torque_nm: 0.0,
                        brake_torque_max_nm: 0.0,
                        radius: 0.31,
                        pressure_pa: 200_000.0,
                        ambient_temp_k: 293.15,
                        weather_wetness: 0.0,
                        tyre_heat_scale: 1.0,
                        camber_sin_left: 0.0,
                        inclination_sin_outward: 0.0,
                        dt: 1.0 / 720.0,
                    },
                    &mut st,
                );
                peak = peak.max(f.force_lat.abs());
            }
            peak
        };
        let p_soil = eval_peak_55(&surf_soil);
        let p_solid = eval_peak_55(&surf_solid);
        let ratio = p_soil / p_solid.max(1.0);
        assert!(
            ratio > 1.018 && ratio < 1.032,
            "RP-18: loose grip_static_soil must skip 2.5% speed_grip_scale vs solid grip_static: soil={p_soil:.1}, solid={p_solid:.1}, ratio={ratio:.4}"
        );
    }

    #[test]
    fn stage1b2_l20_flex_heat_ftr_ngp_scales_camber_rolling_heat() {
        let doc_base = rbr_formats::lsp::LspDocument::parse_str(
            r#"(("PhysicsEngine" DefManager (("Wheel" ("CAR_WHEEL_LF" Tyre ("Tyre"))))))"#,
        )
        .unwrap();
        let doc_hot = rbr_formats::lsp::LspDocument::parse_str(
            r#"(("PhysicsEngine" DefManager (("Wheel" ("CAR_WHEEL_LF" Tyre ("Tyre" FlexHeatFtr_NGP 3.0))))))"#,
        )
        .unwrap();
        let cfg_base = crate::car_config::CarPhysicsConfig::from_documents(
            "FlexBase".into(),
            crate::surface::StageSurface::Tarmac,
            &doc_base,
            &doc_base,
            None,
            None,
        )
        .unwrap();
        let cfg_hot = crate::car_config::CarPhysicsConfig::from_documents(
            "FlexHot".into(),
            crate::surface::StageSurface::Tarmac,
            &doc_hot,
            &doc_hot,
            None,
            None,
        )
        .unwrap();
        assert_eq!(cfg_base.wheels[0].tyre_override.flex_heat_ftr, None);
        assert_eq!(cfg_hot.wheels[0].tyre_override.flex_heat_ftr, Some(3.0));

        let base_compound = TyreCompound::default_for(crate::surface::StageSurface::Tarmac);
        let t_base = base_compound.with_car_ngp_overrides(cfg_base.mass, &cfg_base.wheels[0].tyre_override);
        let t_hot = base_compound.with_car_ngp_overrides(cfg_hot.mass, &cfg_hot.wheels[0].tyre_override);
        assert!((t_base.flex_heat_ftr - 1.0).abs() < 1e-6);
        assert!((t_hot.flex_heat_ftr - 3.0).abs() < 1e-6);
        let surf = SurfaceMaterial::synthetic_tarmac();

        let run_temp_rise = |tyre: &TyreCompound| -> f32 {
            let mut st = TyreDynamicState::new(293.15);
            let r = tyre.carcass_radius;
            let v = 30.0f32;
            let omega = v / r;
            let t0 = st.carcass_temp_k;
            for _ in 0..200 {
                let _ = step_tyre_forces(
                    &TyreStepInput {
                        tyre,
                        surface: &surf,
                        normal_load_n: 4_000.0,
                        v_long: v,
                        v_lat: 0.0,
                        wheel_omega: omega,
                        spin_angle: 0.0,
                        spin_inertia: 1.1,
                        drive_torque_nm: 0.0,
                        brake_torque_max_nm: 0.0,
                        radius: r,
                        pressure_pa: 200_000.0,
                        ambient_temp_k: 293.15,
                        weather_wetness: 0.0,
                        tyre_heat_scale: 1.0,
                        camber_sin_left: 0.0,
                        inclination_sin_outward: 5.0f32.to_radians().sin(),
                        dt: 1.0 / 300.0,
                    },
                    &mut st,
                );
            }
            st.carcass_temp_k - t0
        };
        let dt_base = run_temp_rise(&t_base);
        let dt_hot = run_temp_rise(&t_hot);
        assert!(
            dt_base > 0.005 && dt_hot > dt_base * 2.0,
            "NGP!0x1005bcd0 FlexHeatFtr_NGP=3.0 must scale rolling flex heat (>2x temp rise vs 1.0): base={dt_base:.4} K, hot={dt_hot:.4} K"
        );
    }

    #[test]
    fn residual_static_scrub_aligning_torque_0x00531c70() {
        let mut st = TyreDynamicState::new(330.0);
        let n = glam::Vec3::Z;
        // RBR right-handed contact basis: `wheel_lat = +X` (left), `wheel_rear = +Y` (-wheel_fwd),
        // `contact_normal = +Z` (`wheel_lat × wheel_rear = +Z`).
        let rear0 = glam::Vec3::Y;
        let lat0 = glam::Vec3::X;
        // Prime stationary heading aligned with `rear0`.
        let mz0 = step_static_scrub_aligning_torque(
            &mut st, true, n, rear0, lat0, 4500.0, 1.0, 0.0, 1.0 / 360.0,
        );
        assert!(mz0.abs() < 1e-5);

        // Steer wheel LEFT (`+15 deg` about `+Z`) while stationary (`v_hub = 0`):
        // `lat_s = (cos 15, sin 15, 0)`, `rear_s = (-sin 15, cos 15, 0)`, so `dot(rear0, lat_s) = +sin 15 > 0`,
        // producing negative (rightward, `-Z`) restoring torque opposing the left steer,
        // bounded by `-900 * (4500 * 1.0 / 45000) = -90 N·m`.
        let ang = 15.0f32.to_radians();
        let rear_s = glam::Vec3::new(-ang.sin(), ang.cos(), 0.0);
        let lat_s = glam::Vec3::new(ang.cos(), ang.sin(), 0.0);
        let mz_scrub = step_static_scrub_aligning_torque(
            &mut st, true, n, rear_s, lat_s, 4500.0, 1.0, 0.0, 1.0 / 360.0,
        );
        assert!(
            (-90.001..-10.0).contains(&mz_scrub),
            "stationary +15 deg left steer must produce NEGATIVE restoring scrub torque in [-90, -10) N·m, got {mz_scrub}"
        );

        // Retail creep relaxation at `v_hub = 1.0 m/s` decays positive `lat_proj` (left steer) toward 0.
        let mz_before = step_static_scrub_aligning_torque(
            &mut st, true, n, rear_s, lat_s, 4500.0, 1.0, 1.0, 0.05,
        );
        let mz_after = step_static_scrub_aligning_torque(
            &mut st, true, n, rear_s, lat_s, 4500.0, 1.0, 1.0, 0.05,
        );
        assert!(
            mz_after.abs() < mz_before.abs(),
            "Retail creep relaxation at v_hub=1.0 m/s must decay left-steer scrub torque: before={mz_before} after={mz_after}"
        );

        // High hub speed (`v_hub = 3.0 m/s`, `static_blend = 0`): returns 0.0 and snaps heading to `wheel_rear`.
        let mz_fast = step_static_scrub_aligning_torque(
            &mut st, true, n, rear_s, lat_s, 4500.0, 1.0, 3.0, 1.0 / 360.0,
        );
        assert_eq!(mz_fast, 0.0);
        assert!((st.scrub_heading_world - rear_s).length() < 1e-5);
    }

    #[test]
    fn full_game_outer_r5_a2_4_5_rolling_resistance_and_soil_plowing_parity() {
        let tyre = TyreCompound::default_for(crate::surface::StageSurface::Tarmac);
        let dry_surf = SurfaceMaterial::synthetic_tarmac();
        let mut wet_surf = dry_surf.clone();
        wet_surf.wetness = 1.0;

        let r = tyre.carcass_radius;
        let v = 20.0f32;
        fn make_in<'a>(
            tyre: &'a TyreCompound,
            surface: &'a SurfaceMaterial,
            r: f32,
            normal_load_n: f32,
            v_long: f32,
            v_lat: f32,
            weather_wetness: f32,
        ) -> TyreStepInput<'a> {
            TyreStepInput {
                tyre,
                surface,
                normal_load_n,
                v_long,
                v_lat,
                wheel_omega: v_long / r,
                spin_angle: 0.0,
                spin_inertia: 1.1,
                drive_torque_nm: 0.0,
                brake_torque_max_nm: 0.0,
                radius: r,
                pressure_pa: 200_000.0,
                ambient_temp_k: 293.15,
                weather_wetness,
                tyre_heat_scale: 1.0,
                camber_sin_left: 0.0,
                inclination_sin_outward: 0.0,
                dt: 1.0 / 300.0,
            }
        }

        let mut st_dry = TyreDynamicState::new(293.15);
        let mut st_wet = TyreDynamicState::new(293.15);
        let out_dry = step_tyre_forces(&make_in(&tyre, &dry_surf, r, 3500.0, v, 0.0, 0.0), &mut st_dry);
        let out_wet = step_tyre_forces(&make_in(&tyre, &wet_surf, r, 3500.0, v, 0.0, 1.0), &mut st_wet);
        // `A2-O5-4` (`RBR!0x00531ba0`): wetness must NOT multiply rolling resistance torque by 1.25x.
        assert!(
            (out_dry.rolling_resistance_torque - out_wet.rolling_resistance_torque).abs() < 1e-3,
            "A2-O5-4: rolling resistance torque must match dry vs wet (dry={:.4}, wet={:.4})",
            out_dry.rolling_resistance_torque,
            out_wet.rolling_resistance_torque
        );

        // `A2-O5-5` (`RBR!0x005338a0`): loose soil plowing must NOT clamp `plow_lat`/`plow_vert`
        // at `0.45 * fz_in`. With `camber_sin_left = 0` and fresh `carcass_deflect_lat = 0`,
        // `lat_share = 1.0` so `plow_vert = 0` and comparing `soil_density = 1800` vs `0` isolates
        // `plow_lat` directly; at `fz_in = 800 N` and `v_lat = 25 m/s`, `|plow_lat| > 0.45 * 800 = 360 N`.
        let mut loose = SurfaceMaterial::synthetic_gravel();
        loose.soil_thickness = 0.08;
        loose.sink_factor = 5e-6;
        loose.soil_density = 1800.0;
        let mut loose_no_density = loose.clone();
        loose_no_density.soil_density = 0.0;

        let mut st_loose = TyreDynamicState::new(293.15);
        let mut st_no_density = TyreDynamicState::new(293.15);
        let out_loose = step_tyre_forces(&make_in(&tyre, &loose, r, 800.0, 5.0, 25.0, 0.0), &mut st_loose);
        let out_no_density = step_tyre_forces(
            &make_in(&tyre, &loose_no_density, r, 800.0, 5.0, 25.0, 0.0),
            &mut st_no_density,
        );
        let plow_lat_isolated = (out_loose.force_lat - out_no_density.force_lat).abs();
        assert!(
            plow_lat_isolated > 800.0 * 0.45,
            "A2-O5-5: unclamped soil plowing lateral drag must exceed 0.45*fz_in (360 N), got {:.2}",
            plow_lat_isolated
        );
    }
}
