//! NGP 7.5 engine, turbocharger/ALS, clutch, sequential actuator, active VCU differentials,
//! two-layer brake thermal fade/wear, engine cooling, and mechanical damage solver.
//!
//! Equations independently derived from `Plugins/NGP.dll` and `RichardBurnsRally_SSE.exe`:
//! - `NGP!0x1004b9d0`, `0x1004b690`, `0x1004b740`, `0x1004c830`: ISA atmosphere, 16-knot torque
//!   curve, rev limiter, over-rev engine damage, 4-cylinder health multiplier, shift torque cut,
//!   107-step stall ring, engine braking blend, and `/ 1.05` calibration.
//! - `RBR!0x00517d30`: turbocharger rotor spool, wastegate regulation, BOV vent, and ALS pre-spool.
//! - `RBR!0x00518890`, `0x00518b20`: engine block, coolant, thermostat, and radiator thermal ODE.
//! - `NGP!0x100473b0`, `RBR!0x00508570`, `0x005375b0`: clutch lock/slip capacity, auto-clutch
//!   launch ramp, and dog-box gear actuator disengage/engage state machine.
//! - `NGP!0x10048e00`, `0x10045920`, `RBR!0x005376e0`: 5-mode differential solver, active 11-knot
//!   throttle/brake/speed/left-foot-brake VCU maps, rear/front `TorqueSplit_NGP`, and handbrake
//!   center-diff release / Spool transfer.
//! - `NGP!0x10046930`, `RBR!0x00504060`, `0x00503f60`: two-layer brake rotor thermal ODE
//!   (convection `v^0.78`, Stefan-Boltzmann radiation `1.7011119e-8`, internal conduction),
//!   10-knot warm-up & fade COF curves, velocity fade, and pad wear.

use std::f32::consts::TAU;

use rbr_formats::replay::RplDamageSnapshot;
use rbr_formats::sgc::SgcDetachablePanelKind;

use crate::car_config::{
    BrakeFadeConfig, CarPhysicsConfig, DiffConfig, DiffType, DrivetrainType,
};

/// Radians/sec per RPM (`2*pi / 60 = 0.10471976`, matching `NGP.dll!0x1004b9d0`).
pub const RAD_PER_SEC_PER_RPM: f32 = TAU / 60.0;
pub const RPM_PER_RAD_PER_SEC: f32 = 60.0 / TAU;

/// Reference sea-level air density used by `NGP.dll!0x1004b9d0` / `0x100470f0` (kg/m³).
pub const NGP_REF_AIR_DENSITY: f32 = 1.204_071_9;

/// Stefan-Boltzmann brake rotor emissivity product `0.30 * 5.670373e-8` (`NGP.dll!0x10046930`, double precision).
const BRAKE_RADIATION_COEFF: f64 = 1.701_111_9e-8;

/// ISA standard atmosphere at altitude `altitude_m` (`(temp_k, pressure_pa, density_kg_m3)`).
///
/// Provenance: ngp_dll:0x1004b690, ngp_dll:0x1004b740
#[must_use]
pub fn isa_atmosphere(altitude_m: f32) -> (f32, f32, f32) {
    let alt = if altitude_m.is_finite() {
        altitude_m.clamp(-500.0, 6_000.0)
    } else {
        0.0
    };
    let temp_k = (293.15 - alt * 0.006_5).clamp(220.0, 330.0);
    // Exact `NGP.dll!0x1004b740` exponent double `0x1015aa88 = f64::from(5.255_f32)`.
    let base = f64::from((1.0 - (alt * 0.006_5) / 288.15).max(0.1));
    let pressure_pa = 101_300.0 * (base.powf(f64::from(5.255_f32)) as f32);
    let density = pressure_pa / (temp_k * 287.0);
    (temp_k, pressure_pa, density)
}

/// Mechanical, powertrain, oil, cooling, aero, damper, and wheel suspension damage state
/// (`NGP!0x1004c830`, `0x100470f0`, `RBR!0x0052dbd0`, `0x00518b20`, `0x0053dd30`, `0x0053ac50`).
#[derive(Debug, Clone, Copy)]
pub struct VehicleDamageState {
    /// Overall engine mechanical health in `[0.0, 1.0]` (`1.0` = healthy; `< 0.101` stalls/kills engine).
    pub engine_health: f32,
    /// Per-cylinder damage in `[0.0, 1.0]` (`0.0` = healthy; `>= 0.70` = dead cylinder, `-25%` power each).
    pub cylinder_damage: [f32; 4],
    /// Turbocharger damage / boost leak in `[0.0, 1.0]` (`+0x3b18`, `CTurboDamage`).
    pub turbo_damage: f32,
    /// Turbocharger oil-gallery / bearing damage in `[0.0, 1.0]` (`+0x3b1c`, `CTurboDamage` / `RplEngineDamage.turbo_oil_damage`).
    pub turbo_oil_damage: f32,
    /// Radiator damage in `[0.0, 1.0]` (reduces heat rejection to air & coolant mass).
    pub radiator_damage: f32,
    /// Remaining engine sump oil fraction in `[0.0, 1.0]` (`1.0` = full; `< 0.10` kills engine in `RBR!0x0050ecf0`).
    pub oil_level: f32,
    /// Oil sump / oil-cooler puncture severity in `[0.0, 1.0]` (drains sump via `RBR!0x00518b20`).
    pub oil_sump_damage: f32,
    /// Clutch plate health in `[0.1, 1.0]` (scales maximum clutch torque capacity;
    /// `NRepair::CClutchDamage` `RBR!0x00500e90` thresholds: `0.95 / 0.80 / 0.60 / 0.40`).
    pub clutch_health: f32,
    /// Gearbox dog-ring & synchro health in `[0.15, 1.0]` (worn by unclutched crunches & missed shifts).
    pub gearbox_health: f32,
    /// Per-gear dog-ring / synchro health (`[drive_dmg + 4*gear + 0x48]`, `RBR!0x00509210`,
    /// `0=R, 1=N, 2..=7=1st..6th`). Synchronized with `gearbox_health`.
    pub gear_health: [f32; 10],
    /// Active-differential hydraulic circuit intact (`[CDrive::CDamage+0x90]`, `RBR!0x00504570`);
    /// when `false`, `CDrive::SetDiffLock` forces all active differential lock pressure to `0.0`.
    pub hydraulics_intact: bool,
    /// Engine water pump intact (`[CEngine::CDamage+0x48]`, `RBR!0x00518a64`); when `false`,
    /// thermostat circulation (`0x00518610`) halts completely even above opening temperature.
    pub water_pump_intact: bool,
    /// Sequential gear shift actuator intact (`[CDrive::CDamage+0x78]`, `RBR!0x004ef5f0` case 2,
    /// `0x00504840` drivability gate).
    pub gear_actuator_intact: bool,
    /// Starter motor intact flag (`[CDrive::CDamage+0x7c]`, `RBR!0x004ec820` case 11,
    /// `0x004ef680` catastrophic kill, `0x00504840` drivability gate).
    pub starter_intact: bool,
    /// Hydraulic brake circuit intact flag (`[CDrive::CDamage+0x80]`, `RBR!0x004ec9a0` case 13).
    pub brake_circuit_intact: bool,
    /// Gearbox oil / lubrication health in `[0.0, 1.0]` (`[CDrive::CDamage+0x88]`, `RBR!0x004ed020`
    /// case 1, `0x004ec0d0` drivability gate; `0.0` renders car non-drivable).
    pub gearbox_oil_health: f32,
    /// Vehicle 12V battery health in `[0.0, 1.0]` (`[CDrive::CDamage+0x8c]`, `RBR!0x00504840`
    /// requires `>= 0.50` when engine is stalled).
    pub battery_health: f32,
    /// Engine oil pump health in `[0.0, 1.0]` (`[CEngine::CDamage+0x5c]`, `RBR!0x004ec890` case 14,
    /// `0x0050ecf0` requires `>= 0.10`).
    pub oil_pump_health: f32,
    /// Engine oil cooler damage in `[0.0, 1.0]` (`[CEngine::CDamage+0x60]`, `RBR!0x004ed160` case 25).
    pub oil_cooler_damage: f32,
    /// Turbocharger intercooler/hosing leak damage in `[0.0, 1.0]` (`[CEngine::CDamage+0x64]`,
    /// `RBR!0x004ec720` case 3, `0x00517e10`).
    pub turbo_hosing_damage: f32,
    /// Retail `CEngineDamage.engine_alive` flag (`[+0x3b20]`, `RBR!0x004ef680` catastrophic kill,
    /// `0x004ec0d0` drivability gate).
    pub engine_alive: bool,
    /// Differential intact flags `[Center, Front, Rear]` (`[CDrive::CDamage+0x04/+0x0c/+0x14]`,
    /// `RBR!0x004ec7b0` case 4, `NGP!0x1004958b..0x100495c9`).
    pub diff_intact: [bool; 3],
    /// Differential continuous health `[Center, Front, Rear]` in `[0.0, 1.0]` (`+0x3a18/+0x3a20/+0x3a28`, `CDifferentialDamage` `0x00501520`).
    pub diff_health: [f32; 3],
    /// Corner brake caliper intact flags `[LF, RF, LB, RB]` (`+0x3a34 + 12*c`, `CBrakeCaliperDamage` `0x00501890`).
    pub brake_caliper_intact: [bool; 4],
    /// Corner driveshaft intact flags `[LF, RF, LB, RB]` (`[CDrive::CDamage+0x3a30]`, `RBR!0x004ecf20`
    /// case 17, `0x004ec0d0` requires `<= 2` broken).
    pub driveshaft_intact: [bool; 4],
    /// Vehicle main electrical bus intact (`[+0x3c00]`, `RBR!0x004ec0a0`, zeroed by `0x004ef680`).
    pub electrical_intact: bool,
    /// Six retail lamp banks (`+0x3b40..+0x3be0`, 2 lamps `[L, R]` each):
    /// `[0]=FrontBulb (cb 20)`, `[1]=FrontGlass (cb 19)`, `[2]=RearTail (cb 21)`,
    /// `[3]=RearReverse (cb 28)`, `[4]=RearBank2 (cb 22)`, `[5]=FrontExtra (cb 24)`.
    pub lamp_banks: [[bool; 2]; 6],
    /// 4-segment windshield intact flags (`+0x3dd8`, `RBR!0x004ecfa0` case 5, zones `36..=39`).
    pub windshield_4: [bool; 4],
    /// 5-segment windshield intact flags (`+0x3dc4`, `RBR!0x004ecfe0` case 6, zones `44..=48`).
    pub windshield_5: [bool; 5],
    /// Starter motor / battery cranking health in `[0.0, 1.0]` (`NGP.dll!0x100457ab..0x100458d8`).
    pub starter_health: f32,
    /// `true` once deep-water intake ingestion (`water_depth_m > 0.48 m`) has hydrolocked the engine.
    pub hydrolocked: bool,
    /// Front & rear aero wing damage stage (`0` = intact 100%, `1` = damaged 50%, `2` = detached 0%).
    pub aero_front_damage: u8,
    pub aero_rear_damage: u8,
    /// Per-wheel suspension damper thermal/impact fade in `[0.0, 1.0]` (`RBR!0x0052dbd0`, `0x0052e090`).
    pub damper_fade: [f32; 4],
    /// Per-wheel strut top-mount vertical deformation damage in `[0.0, 1.0]` (`RBR!0x0053dd30`, `0x0053ab90` `[+0x00]`).
    pub top_mount_damage: [f32; 4],
    /// Per-wheel strut top-mount lateral deformation damage in `[0.0, 1.0]` (`RBR!0x0053ab90` `[+0x04]`).
    pub top_mount_damage_side: [f32; 4],
    /// Per-wheel steering tie-rod bending damage in `[-1.0, 1.0]` (`+0x3c0c + 0x38*c`, `CSuspensionSteeringRodDamage` `0x00501680`).
    pub steering_rod_damage: [f32; 4],
    /// Per-wheel lower control-arm bending damage in `[-1.0, 1.0]` (`+0x3c10 + 0x38*c`, `CSuspensionControlArmDamage` `0x005019c0`).
    pub control_arm_damage: [f32; 4],
    /// Per-wheel lateral axle impact damage in `[0.0, 1.0]` (`RBR!0x0053dd30`, `NGP!0x10187170`).
    pub wheel_axial_damage: [f32; 4],
    /// Per-wheel hub bending damage in `[-1.0, 1.0]` tilting wheel axis inclination (`RBR!0x0053ac50`, `0x0053ab00`).
    pub hub_damage: [f32; 4],
    /// Per-wheel 4-quadrant radial rim bend/collapse damage in `[0.0, 1.0]` (`+0x3c18..+0x3c24`, `RBR!0x005396e0`).
    pub rim_quadrant_damage: [[f32; 4]; 4],
    /// Per-wheel 4-quadrant axial rim bend/collapse damage in `[0.0, 1.0]` (`+0x3c28..+0x3c34`, `NGP!0x1005fc10`).
    pub rim_axial_quadrant_damage: [[f32; 4]; 4],
    /// `CHingedBodySpringDamage` exhaust mount spring intact flag (`+0x3db0`, `0x005013d0`).
    pub exhaust_spring_intact: bool,
    /// 64-zone unclamped monotonic peak body deformation (`ZoneGraphNode.deform_raw`, `RBR!0x004edee0`).
    pub deform_raw: [f32; 64],
    /// 64-zone plastic body deformation table (`RBR!0x004edee0`, `HedgeHog3D.dll!0x10003b80`).
    /// Each entry is in `[0.0, 1.0]` and increases monotonically on impact.
    pub deform_zones: [f32; 64],
    /// Monotonic revision bumped whenever `deform_zones` changes (signals GPU mesh re-upload).
    pub deform_revision: u32,
    /// Detachment flags for the 7 body panels in [`SgcDetachablePanelKind::ALL`] order
    /// (`RBR!0x0046b160`, `0x004ec040`, `0x004ec070`). Kept in sync with `panel_state[i] >= 2`.
    pub panel_detached: [bool; 7],
    /// Retail 2-stage panel failure state in [`SgcDetachablePanelKind::ALL`] order:
    /// `0` = attached, `1` = loose/dangling or latch-popped flapping (`RBR!0x00521d90`,
    /// `0x004ecb20`, Service Park cost `2/5`), `2` = fully detached (`RBR!0x00522100`, `0x0051fd00`,
    /// Service Park cost `5/5`).
    pub panel_state: [u8; 7],
    /// Windshield fracture severity in `[0.0, 1.0]` (`0.0` intact .. `1.0` spiderweb cracked via
    /// `Textures/WS_Broken.dds`, `RBR!0x00451770`, `0x005f7d40`).
    pub windshield_damage: f32,
    /// Left and right front headlamp damage in `[0.0, 1.0]` (`0.0` intact .. `1.0` smashed).
    pub headlight_damage: [f32; 2],
    /// Retail `CCarDamageHandler` LCG seed (`+0x3de8`, initialized to `1` at stage start via `0x004ec130`).
    pub damage_rng_seed: u32,
    /// Fractional `720 Hz` resting/scrape damage tick accumulator (`RBR!0x005274ca -> 0x00525500 ->
    /// 0x0052be51 -> 0x004ec140`, `NGP!0x1004e417` `dt = 1/720 s`; `A2-O3-3`).
    pub scrape_tick_accum: f32,
    /// Retail damage difficulty tier (`0=Off, 1=Safe, 2=Reduced, 3=Realistic`; `RBR!0x004ebfb0`).
    pub damage_difficulty: u8,
    /// `true` once `RBR!0x004ef680`'s 5% engine-fire roll triggers on a catastrophic kill.
    pub engine_fire_triggered: bool,
    /// 10-slot retail damage event ring buffer `(event_code, part_idx)` (`+0x3e08..+0x3e58`).
    pub damage_event_ring: [(u8, u8); 10],
    /// Next write cursor (`0..10`) in `damage_event_ring`.
    pub damage_event_cursor: u8,
    /// Last `CSigCarDamageSpeech` code emitted (e.g. `Some(8)` from `0x004ef5f0` gear actuator failure).
    pub last_damage_speech_code: Option<u8>,
    /// Last `CSigCarDamage` event code (`0..=5`) & part index (`+0x3e60/+0x3e68`).
    pub last_signal_event_code: u8,
    pub last_signal_part_idx: u8,
}

impl Default for VehicleDamageState {
    fn default() -> Self {
        Self {
            engine_health: 1.0,
            cylinder_damage: [0.0; 4],
            turbo_damage: 0.0,
            turbo_oil_damage: 0.0,
            radiator_damage: 0.0,
            oil_level: 1.0,
            oil_sump_damage: 0.0,
            clutch_health: 1.0,
            gearbox_health: 1.0,
            gear_health: [1.0; 10],
            hydraulics_intact: true,
            water_pump_intact: true,
            gear_actuator_intact: true,
            starter_intact: true,
            brake_circuit_intact: true,
            gearbox_oil_health: 1.0,
            battery_health: 1.0,
            oil_pump_health: 1.0,
            oil_cooler_damage: 0.0,
            turbo_hosing_damage: 0.0,
            engine_alive: true,
            diff_intact: [true; 3],
            diff_health: [1.0; 3],
            brake_caliper_intact: [true; 4],
            driveshaft_intact: [true; 4],
            electrical_intact: true,
            lamp_banks: [[true; 2]; 6],
            windshield_4: [true; 4],
            windshield_5: [true; 5],
            starter_health: 1.0,
            hydrolocked: false,
            aero_front_damage: 0,
            aero_rear_damage: 0,
            damper_fade: [0.0; 4],
            top_mount_damage: [0.0; 4],
            top_mount_damage_side: [0.0; 4],
            steering_rod_damage: [0.0; 4],
            control_arm_damage: [0.0; 4],
            wheel_axial_damage: [0.0; 4],
            hub_damage: [0.0; 4],
            rim_quadrant_damage: [[0.0; 4]; 4],
            rim_axial_quadrant_damage: [[0.0; 4]; 4],
            exhaust_spring_intact: true,
            deform_raw: [0.0; 64],
            deform_zones: [0.0; 64],
            deform_revision: 0,
            panel_detached: [false; 7],
            panel_state: [0; 7],
            windshield_damage: 0.0,
            headlight_damage: [0.0; 2],
            damage_rng_seed: 1,
            scrape_tick_accum: 0.0,
            damage_difficulty: 3,
            engine_fire_triggered: false,
            damage_event_ring: [(0, 0); 10],
            damage_event_cursor: 0,
            last_damage_speech_code: None,
            last_signal_event_code: 0,
            last_signal_part_idx: 0,
        }
    }
}

/// Canonical damage/repair channel modeled in [`VehicleDamageState`].
///
/// Using a single mapping for reporting ([`VehicleDamageState::part_damage_01`]), repairing
/// ([`VehicleDamageState::repair_part`]), and Service Park job generation prevents double-charging
/// a single damage field across multiple `repair.ini` entries and keeps per-corner suspension
/// repairs isolated to their own subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RepairChannel {
    EngineBlock,
    Cylinder(usize),
    Turbo,
    TurboHosing,
    TurboIntercooler,
    OilSystem,
    OilPump,
    Radiator,
    WaterPump,
    Gearbox,
    GearActuator,
    Clutch,
    Starter,
    Battery,
    Hydraulics,
    Electrical,
    BrakeCircuit,
    Differential(usize),
    DriveShaft(usize),
    BrakeCaliper(usize),
    Damper(usize),
    TopMount(usize),
    ControlArm(usize),
    SteeringRod(usize),
    WheelHub(usize),
    WheelRim(usize),
    FrontBumper,
    RearBumper,
    Bonnet,
    RearWing,
    LeftDoor,
    RightDoor,
    Exhaust,
    HingedLock(usize),
    ExhaustSpring,
    Windshield,
    Headlights,
    Bodywork,
}

/// Retail `CRepairPartTree::GetPriority` severity weights indexed by tier `0..=5` (`rbr_sse_non4gb:0x005b0320`).
///
/// Provenance: rbr_sse_non4gb:0x005b0320
pub const NREPAIR_SEVERITY_WEIGHTS: [u32; 6] = [0, 1, 3, 6, 10, 10];

/// Retail `CSelectPartsUI::vfn_03` (`rbr_sse_non4gb:0x005c60cd`) English severity labels for clamped tier `0..=4`.
#[must_use]
pub const fn part_severity_label(tier: u8) -> &'static str {
    match tier {
        0 => "Fine",
        1 => "Light",
        2 => "Medium",
        3 => "Severe",
        _ => "Lost",
    }
}

/// Retail `Strings/bstrings.*` localization key for clamped severity tier `0..=4` (`rbr_sse_non4gb:0x005c60cd`).
///
/// Provenance: rbr_sse_non4gb:0x005c60cd
#[must_use]
pub const fn part_severity_bstrings_key(tier: u8) -> &'static str {
    match tier {
        0 => "D_FINE",
        1 => "D_LIGHT",
        2 => "D_MED",
        3 => "D_SEVERE",
        _ => "D_LOST",
    }
}

/// Shared retail `NRepair` discrete threshold classifier (`rbr_sse_non4gb:0x00500380`).
///
/// Scans `(thresholds, tiers)` sequentially with inclusive `<=` (`comiss; jbe`), returning
/// `max(tiers[i], min_tier)` on the first hit or `min_tier` if `val` exceeds all thresholds.
///
/// Provenance: rbr_sse_non4gb:0x00500380
#[must_use]
pub fn eval_nrepair_threshold_table(
    val: f32,
    thresholds: &[f32],
    tiers: &[u8],
    min_tier: u8,
) -> u8 {
    if !val.is_finite() {
        return min_tier;
    }
    for (&thresh, &tier) in thresholds.iter().zip(tiers.iter()) {
        if val <= thresh {
            return tier.max(min_tier);
        }
    }
    min_tier
}

/// Exact NGP 7.5 5-tier wear/rim classifier (`ngp_dll:0x100624c0`): `std::lower_bound` over
/// `[0.2, 0.4, 0.6, 0.8, 1.0]` clamped to `0..=4`.
///
/// Provenance: ngp_dll:0x100624c0
#[must_use]
pub fn ngp_classify_5tier(val: f32) -> u8 {
    if !val.is_finite() || val <= 0.2 {
        return 0;
    }
    const TABLE: [f32; 5] = [0.2, 0.4, 0.6, 0.8, 1.0];
    let idx = TABLE.partition_point(|&t| t < val);
    idx.min(TABLE.len() - 1) as u8
}

impl VehicleDamageState {
    /// Synchronizes aggregate `gearbox_health` from `gear_health[0..10]` without losing uniform
    /// direct edits (e.g. `VehicleDamageState { gearbox_health: 0.68, ..Default::default() }`)
    /// and without artificially healing dead `0.0` gears back up to `0.15` (`RBR!0x00509210`).
    pub fn sync_gearbox_health_from_gears(&mut self) {
        let mut min_g = 1.0f32;
        for &h in &self.gear_health {
            if h.is_finite() {
                min_g = min_g.min(h.clamp(0.0, 1.0));
            }
        }
        self.gearbox_health = self.gearbox_health.clamp(0.0, 1.0).min(min_g);
    }

    /// Returns `true` if the engine is mechanically capable of running or cranking
    /// (`RBR!0x0050ecf0`, `NGP!0x1004b9d0`: `engine_alive`, `oil_pump_health >= 0.10`,
    /// `oil_level >= 0.10`, and fewer than 3 dead cylinders `> 0.7`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0050ecf0, ngp_dll:0x1004b9d0
    #[must_use]
    pub fn is_engine_alive(&self) -> bool {
        self.engine_alive
            && self.oil_pump_health >= 0.10
            && self.oil_level >= 0.10
            && self.cylinder_damage.iter().filter(|&&d| d > 0.7).count() < 3
    }

    /// Exact retail `CCarDamageHandler::IsCarDrivable` (`rbr_sse_non4gb:0x004ec0d0`):
    /// `engine_alive != 0 && gearbox_oil_health != 0.0 && broken_driveshafts <= 2`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ec0d0
    #[must_use]
    pub fn is_car_drivable(&self) -> bool {
        let broken_shafts = self.driveshaft_intact.iter().filter(|&&ok| !ok).count();
        self.engine_alive && self.gearbox_oil_health > 0.0 && broken_shafts <= 2
    }

    /// Exact retail `CCarDamageHandler::IsElectricalIntact` (`rbr_sse_non4gb:0x004ec0a0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ec0a0
    #[must_use]
    pub const fn is_electrical_intact(&self) -> bool {
        self.electrical_intact
    }

    /// Returns a read-only reference to the 64-zone clamped deformation table
    /// (`rbr_sse_non4gb:0x004ec0b0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ec0b0
    #[must_use]
    pub const fn deform_zones_array(&self) -> &[f32; 64] {
        &self.deform_zones
    }

    /// Pushes one `(event_code, part_idx)` entry into the 10-slot retail damage ring buffer
    /// (`+0x3e08..+0x3e58`).
    pub fn push_damage_ring_event(&mut self, event_code: u8, part_idx: u8) {
        let idx = (self.damage_event_cursor as usize) % self.damage_event_ring.len();
        self.damage_event_ring[idx] = (event_code, part_idx);
        self.damage_event_cursor = ((idx + 1) % self.damage_event_ring.len()) as u8;
    }

    /// Recomputes aggregate `windshield_damage` in `[0.0, 1.0]` from `windshield_4` + `windshield_5`.
    pub fn sync_windshield_damage_from_segments(&mut self) {
        let broken_4 = self.windshield_4.iter().filter(|&&ok| !ok).count();
        let broken_5 = self.windshield_5.iter().filter(|&&ok| !ok).count();
        let frac = (broken_4 + broken_5) as f32 / 9.0;
        self.windshield_damage = self.windshield_damage.max(frac).clamp(0.0, 1.0);
    }

    /// Recomputes `headlight_damage[0..2]` from front bulb (`lamp_banks[0]`) and front glass
    /// (`lamp_banks[1]`) states.
    pub fn sync_headlight_damage_from_lamps(&mut self) {
        for side in 0..2 {
            let bulb_dead = !self.lamp_banks[0][side];
            let glass_broken = !self.lamp_banks[1][side];
            let level = match (bulb_dead, glass_broken) {
                (true, _) => 1.0,
                (false, true) => 0.6,
                (false, false) => 0.0,
            };
            self.headlight_damage[side] = self.headlight_damage[side].max(level).clamp(0.0, 1.0);
        }
    }

    /// Accumulates plastic deformation in zone `zone` (`1..64`) per `RBR!0x004edee0`:
    /// takes the monotonic maximum `clamp(level, 0..1)` and bumps `deform_revision` if raised.
    ///
    /// Provenance: rbr_sse_non4gb:0x004edee0
    pub fn record_zone_deform(&mut self, zone: usize, level: f32) -> bool {
        if zone == 0 || zone >= self.deform_zones.len() {
            return false;
        }
        let clamped = level.clamp(0.0, 1.0);
        if clamped > self.deform_raw[zone] {
            self.deform_raw[zone] = clamped;
        }
        if clamped > self.deform_zones[zone] + 1e-4 {
            self.deform_zones[zone] = clamped;
            self.deform_revision = self.deform_revision.wrapping_add(1);
            true
        } else {
            false
        }
    }

    /// Returns `true` if the given car body panel has detached from the chassis (`RBR!0x0046b160`).
    #[must_use]
    pub const fn is_panel_detached(&self, panel: SgcDetachablePanelKind) -> bool {
        let idx = panel.index();
        self.panel_detached[idx] || self.panel_state[idx] >= 2
    }

    /// Returns retail 2-stage failure state (`0` = attached, `1` = loose/flapping, `2` = detached).
    #[must_use]
    pub const fn panel_state(&self, panel: SgcDetachablePanelKind) -> u8 {
        let idx = panel.index();
        if self.panel_detached[idx] || self.panel_state[idx] >= 2 {
            2
        } else {
            self.panel_state[idx]
        }
    }

    /// True when the panel is in intermediate state `1` (dangling on spring tether or flapping on hinge).
    #[must_use]
    pub const fn is_panel_loose(&self, panel: SgcDetachablePanelKind) -> bool {
        self.panel_state(panel) == 1
    }

    /// Updates a panel's 2-stage state (`0` = attached, `1` = loose/flapping, `2` = detached) while
    /// keeping `panel_detached` and `aero_{front,rear}_damage` synchronized (`RBR!0x00501360`,
    /// `NGP!0x100470f0`).
    pub fn set_panel_state(&mut self, panel: SgcDetachablePanelKind, state: u8) {
        let idx = panel.index();
        let clamped = state.min(2);
        self.panel_state[idx] = clamped;
        self.panel_detached[idx] = clamped >= 2;
        match panel {
            SgcDetachablePanelKind::FrontBumper => self.aero_front_damage = clamped,
            SgcDetachablePanelKind::RearWing => self.aero_rear_damage = clamped,
            _ => {}
        }
    }

    /// Writes this [`VehicleDamageState`] into an existing retail [`RplDamageSnapshot`],
    /// preserving unrelated session metadata (such as `damage_difficulty`, `damage_scale`,
    /// `gameflow_rng_seed`, and tyre compound indices).
    ///
    /// Provenance: rbr_sse_non4gb:0x004edfe0, rbr_sse_non4gb:0x00567930, rbr_sse_non4gb:0x0050c410, rbr_sse_non4gb:0x0053b0a0
    pub fn apply_to_rpl_damage_snapshot(&self, snap: &mut RplDamageSnapshot) {
        let unit = |v: f32, def: f32| if v.is_finite() { v.clamp(0.0, 1.0) } else { def };

        for (idx, zone) in snap.zones.iter_mut().enumerate() {
            let raw = self.deform_raw[idx];
            let clamped = unit(self.deform_zones[idx], 0.0);
            zone[1] = if raw.is_finite() && raw > clamped {
                raw
            } else {
                clamped
            };
        }
        for (cyl, &d) in snap
            .engine
            .cylinders
            .iter_mut()
            .zip(self.cylinder_damage.iter())
        {
            cyl[3] = unit(d, 0.0);
        }
        snap.engine.oil_level = unit(self.oil_level, 1.0);
        let eh = unit(self.engine_health, 1.0);
        snap.engine.oil_pump_health = unit(self.oil_pump_health, 1.0);
        snap.engine.aux_health = eh;
        snap.engine.oil_cooler_damage = unit(self.oil_sump_damage.max(self.oil_cooler_damage), 0.0);
        snap.engine.radiator_damage = unit(self.radiator_damage, 0.0);
        snap.engine.water_pump_intact = u32::from(self.water_pump_intact);
        let td = unit(self.turbo_damage, 0.0);
        snap.engine.turbo_boost_damage = td;
        snap.engine.turbo_oil_damage = unit(self.turbo_oil_damage, 0.0);
        snap.engine.turbo_hosing_damage = unit(self.turbo_hosing_damage, 0.0);
        snap.engine.engine_alive = u32::from(self.engine_alive && self.is_engine_alive());

        for c in 0..4 {
            snap.wheels[c][0] = unit(self.top_mount_damage[c], 0.0);
            snap.wheels[c][1] = unit(self.top_mount_damage_side[c], 0.0);
            snap.wheels[c][2] = if self.steering_rod_damage[c].is_finite() {
                self.steering_rod_damage[c].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            snap.wheels[c][3] = if self.control_arm_damage[c].is_finite() {
                self.control_arm_damage[c].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            snap.wheels[c][4] = if self.hub_damage[c].is_finite() {
                self.hub_damage[c].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            for q in 0..4 {
                snap.wheels[c][5 + q] = unit(self.rim_quadrant_damage[c][q], 0.0);
                snap.wheels[c][9 + q] = unit(self.rim_axial_quadrant_damage[c][q], 0.0);
            }
            snap.shocks[c] = unit(self.damper_fade[c], 0.0);
        }

        // Mounted panels (`[FrontBumper, RearBumper, RearWing, Unused]`, `0=attached, 1=loose, 2=detached`).
        let fb_st = self.panel_state(SgcDetachablePanelKind::FrontBumper);
        let rb_st = self.panel_state(SgcDetachablePanelKind::RearBumper);
        let rw_st = self.panel_state(SgcDetachablePanelKind::RearWing);
        snap.mounted_panels[0] = u32::from(fb_st.max(self.aero_front_damage.min(2)));
        snap.mounted_panels[1] = u32::from(rb_st);
        snap.mounted_panels[2] = u32::from(rw_st.max(self.aero_rear_damage.min(2)));

        // Hinged panels (`[0=DoorLeft, 1=DoorRight, 2=Bonnet, 3=Exhaust]`, `[attached, lock, spring]`,
        // `RBR!0x004ecb20`: latch popped `lock=0, attached=1` -> loose/flapping state `1`).
        let dl_st = self.panel_state(SgcDetachablePanelKind::DoorLeft);
        let dr_st = self.panel_state(SgcDetachablePanelKind::DoorRight);
        let bn_st = self.panel_state(SgcDetachablePanelKind::Bonnet);
        let ex_st = self.panel_state(SgcDetachablePanelKind::Exhaust);
        snap.hinged_panels[0][0] = u32::from(dl_st < 2);
        snap.hinged_panels[0][1] = u32::from(dl_st == 0);
        snap.hinged_panels[1][0] = u32::from(dr_st < 2);
        snap.hinged_panels[1][1] = u32::from(dr_st == 0);
        snap.hinged_panels[2][0] = u32::from(bn_st < 2);
        snap.hinged_panels[2][1] = u32::from(bn_st == 0);
        snap.hinged_panels[3][0] = u32::from(ex_st < 2);
        snap.hinged_panels[3][1] = u32::from(ex_st == 0);
        snap.hinged_panels[3][2] = u32::from(self.exhaust_spring_intact);

        let any_explicit_ws = self.windshield_5.iter().any(|&ok| !ok)
            || self.windshield_4.iter().any(|&ok| !ok);
        if any_explicit_ws {
            for (i, &ok) in self.windshield_5.iter().enumerate() {
                snap.windshield[i] = u32::from(ok);
            }
            for (i, &ok) in self.windshield_4.iter().enumerate() {
                snap.windshield[5 + i] = u32::from(ok);
            }
        } else {
            let broken_ws = (unit(self.windshield_damage, 0.0) * 9.0).round() as usize;
            for (i, slot) in snap.windshield.iter_mut().enumerate() {
                *slot = u32::from(i >= broken_ws);
            }
        }

        snap.drivetrain.clutch_health = unit(self.clutch_health, 1.0);
        let gb = unit(self.gearbox_health, 1.0);
        let gb_oil = unit(self.gearbox_oil_health, 1.0);
        let any_per_gear = self.gear_health.iter().any(|&h| h.is_finite() && h < 0.9999);
        if any_per_gear {
            for (dst, &src) in snap.drivetrain.gear_health.iter_mut().zip(self.gear_health.iter()) {
                *dst = unit(src, 1.0);
            }
            snap.drivetrain.gearbox_oil_health = gb_oil;
        } else {
            snap.drivetrain.gear_health = [gb; 10];
            snap.drivetrain.gearbox_oil_health = gb_oil.min(gb);
        }
        for (i, &ok) in self.diff_intact.iter().enumerate() {
            snap.drivetrain.diffs[i].0 = u32::from(ok);
            snap.drivetrain.diffs[i].1 = unit(self.diff_health[i], 1.0);
        }
        for i in 0..4 {
            snap.drivetrain.corner_brakes_shafts[i][1] = u32::from(self.brake_caliper_intact[i]);
            snap.drivetrain.corner_brakes_shafts[i][2] = u32::from(self.driveshaft_intact[i]);
        }
        snap.drivetrain.gear_actuator_intact = u32::from(self.gear_actuator_intact);
        snap.drivetrain.starter_intact = u32::from(self.starter_intact);
        snap.drivetrain.brake_circuit_intact = u32::from(self.brake_circuit_intact);
        snap.drivetrain.battery_health = unit(self.battery_health, 1.0);
        snap.drivetrain.hydraulics_intact = u32::from(self.hydraulics_intact);
        snap.electrical_intact = u32::from(self.electrical_intact);
        snap.damage_rng_seed = self.damage_rng_seed;
        snap.damage_difficulty = u32::from(self.damage_difficulty.min(3));
        snap.damage_scale = crate::damage_graph::DamageDifficulty::from_u8(self.damage_difficulty).damage_scale();

        let left_intact = u32::from(
            self.lamp_banks[0][0] && self.lamp_banks[1][0] && unit(self.headlight_damage[0], 0.0) < 0.5,
        );
        let right_intact = u32::from(
            self.lamp_banks[0][1] && self.lamp_banks[1][1] && unit(self.headlight_damage[1], 0.0) < 0.5,
        );
        snap.lights[0] = left_intact;
        snap.lights[1] = left_intact;
        snap.lights[2] = right_intact;
        snap.lights[3] = right_intact;
        for bank in 0..6 {
            snap.lights[4 + bank * 2] = u32::from(self.lamp_banks[bank][0]);
            snap.lights[4 + bank * 2 + 1] = u32::from(self.lamp_banks[bank][1]);
        }
    }

    /// Converts this [`VehicleDamageState`] into a full 1,996-byte retail [`RplDamageSnapshot`].
    #[must_use]
    pub fn to_rpl_damage_snapshot(&self) -> RplDamageSnapshot {
        let mut snap = RplDamageSnapshot::default();
        self.apply_to_rpl_damage_snapshot(&mut snap);
        snap
    }

    /// Decodes a retail 1,996-byte [`RplDamageSnapshot`] into a simulation [`VehicleDamageState`].
    ///
    /// Provenance: rbr_sse_non4gb:0x004eee00, rbr_sse_non4gb:0x00567b90, rbr_sse_non4gb:0x0050cbe0, rbr_sse_non4gb:0x0053b460
    #[must_use]
    pub fn from_rpl_damage_snapshot(snap: &RplDamageSnapshot) -> Self {
        let unit = |v: f32, def: f32| if v.is_finite() { v.clamp(0.0, 1.0) } else { def };

        let mut deform_raw = [0.0f32; 64];
        let mut deform_zones = [0.0f32; 64];
        let mut any_deform = false;
        for ((raw_dst, dst), zone) in deform_raw
            .iter_mut()
            .zip(deform_zones.iter_mut())
            .zip(snap.zones.iter())
        {
            let r = if zone[1].is_finite() { zone[1].max(0.0) } else { 0.0 };
            let v = r.clamp(0.0, 1.0);
            *raw_dst = r;
            *dst = v;
            if v > 0.0 {
                any_deform = true;
            }
        }

        let mut cylinder_damage = [0.0f32; 4];
        for (dst, cyl) in cylinder_damage
            .iter_mut()
            .zip(snap.engine.cylinders.iter())
        {
            *dst = unit(cyl[3], 0.0);
        }
        let oil_level = unit(snap.engine.oil_level, 1.0);
        let oil_pump_health = unit(snap.engine.oil_pump_health, 1.0);
        let engine_health = unit(snap.engine.aux_health, 1.0);
        let oil_cooler_damage = unit(snap.engine.oil_cooler_damage, 0.0);
        let oil_sump_damage = oil_cooler_damage;
        let radiator_damage = unit(snap.engine.radiator_damage, 0.0);
        let turbo_hosing_damage = unit(snap.engine.turbo_hosing_damage, 0.0);
        let turbo_oil_damage = unit(snap.engine.turbo_oil_damage, 0.0);
        let turbo_damage = unit(snap.engine.turbo_boost_damage, 0.0);
        let engine_alive = snap.engine.engine_alive != 0;
        // Retail RBR 1.02 + NGP 7.5 (`A2-O2-6`, `A2-R2-2`): no engine hydrolock mechanic;
        // `engine_alive == 0` with healthy oil/cylinders is a retail catastrophic engine kill.
        let hydrolocked = false;

        let clutch_health = unit(snap.drivetrain.clutch_health, 1.0);
        let mut gear_health = [1.0f32; 10];
        let mut min_gear = 1.0f32;
        for (dst, &src) in gear_health.iter_mut().zip(snap.drivetrain.gear_health.iter()) {
            let v = unit(src, 1.0);
            *dst = v;
            min_gear = min_gear.min(v);
        }
        let gearbox_oil_health = unit(snap.drivetrain.gearbox_oil_health, 1.0);
        let gearbox_health = min_gear.min(gearbox_oil_health);
        let hydraulics_intact = snap.drivetrain.hydraulics_intact != 0;
        let gear_actuator_intact = snap.drivetrain.gear_actuator_intact != 0;
        let starter_intact = snap.drivetrain.starter_intact != 0;
        let brake_circuit_intact = snap.drivetrain.brake_circuit_intact != 0;
        let battery_health = unit(snap.drivetrain.battery_health, 1.0);
        let diff_intact = std::array::from_fn(|i| snap.drivetrain.diffs[i].0 != 0);
        let diff_health = std::array::from_fn(|i| unit(snap.drivetrain.diffs[i].1, 1.0));
        let brake_caliper_intact =
            std::array::from_fn(|i| snap.drivetrain.corner_brakes_shafts[i][1] != 0);
        let driveshaft_intact =
            std::array::from_fn(|i| snap.drivetrain.corner_brakes_shafts[i][2] != 0);
        let electrical_intact = snap.electrical_intact != 0;

        let mut damper_fade = [0.0f32; 4];
        let mut top_mount_damage = [0.0f32; 4];
        let mut top_mount_damage_side = [0.0f32; 4];
        let mut steering_rod_damage = [0.0f32; 4];
        let mut control_arm_damage = [0.0f32; 4];
        let wheel_axial_damage = [0.0f32; 4];
        let mut hub_damage = [0.0f32; 4];
        let mut rim_quadrant_damage = [[0.0f32; 4]; 4];
        let mut rim_axial_quadrant_damage = [[0.0f32; 4]; 4];
        for c in 0..4 {
            damper_fade[c] = unit(snap.shocks[c], 0.0);
            top_mount_damage[c] = unit(snap.wheels[c][0], 0.0);
            top_mount_damage_side[c] = unit(snap.wheels[c][1], 0.0);
            steering_rod_damage[c] = if snap.wheels[c][2].is_finite() {
                snap.wheels[c][2].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            control_arm_damage[c] = if snap.wheels[c][3].is_finite() {
                snap.wheels[c][3].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            hub_damage[c] = if snap.wheels[c][4].is_finite() {
                snap.wheels[c][4].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            for q in 0..4 {
                rim_quadrant_damage[c][q] = unit(snap.wheels[c][5 + q], 0.0);
                rim_axial_quadrant_damage[c][q] = unit(snap.wheels[c][9 + q], 0.0);
            }
        }
        let exhaust_spring_intact = snap.hinged_panels[3][2] != 0;

        let mut panel_state = [0u8; 7];
        panel_state[SgcDetachablePanelKind::FrontBumper.index()] = snap.mounted_panels[0].min(2) as u8;
        panel_state[SgcDetachablePanelKind::RearBumper.index()] = snap.mounted_panels[1].min(2) as u8;
        panel_state[SgcDetachablePanelKind::RearWing.index()] = snap.mounted_panels[2].min(2) as u8;
        let decode_hinged = |h: [u32; 3]| -> u8 {
            if h[0] == 0 {
                2
            } else if h[1] == 0 {
                1
            } else {
                0
            }
        };
        panel_state[SgcDetachablePanelKind::DoorLeft.index()] = decode_hinged(snap.hinged_panels[0]);
        panel_state[SgcDetachablePanelKind::DoorRight.index()] = decode_hinged(snap.hinged_panels[1]);
        panel_state[SgcDetachablePanelKind::Bonnet.index()] = decode_hinged(snap.hinged_panels[2]);
        panel_state[SgcDetachablePanelKind::Exhaust.index()] = decode_hinged(snap.hinged_panels[3]);
        let panel_detached = panel_state.map(|s| s >= 2);

        let aero_front_damage = snap.mounted_panels[0].min(2) as u8;
        let aero_rear_damage = snap.mounted_panels[2].min(2) as u8;

        let broken_ws = snap.windshield.iter().filter(|&&v| v == 0).count();
        let windshield_damage = (broken_ws as f32 / 9.0).clamp(0.0, 1.0);
        let windshield_5 = std::array::from_fn(|i| snap.windshield[i] != 0);
        let windshield_4 = std::array::from_fn(|i| snap.windshield[5 + i] != 0);

        let left_broken = [snap.lights[0], snap.lights[1]]
            .iter()
            .filter(|&&v| v == 0)
            .count();
        let right_broken = [snap.lights[2], snap.lights[3]]
            .iter()
            .filter(|&&v| v == 0)
            .count();
        let lamp_banks: [[bool; 2]; 6] = std::array::from_fn(|bank| {
            [
                snap.lights[4 + bank * 2] != 0,
                snap.lights[4 + bank * 2 + 1] != 0,
            ]
        });

        Self {
            engine_health,
            cylinder_damage,
            turbo_damage,
            turbo_oil_damage,
            radiator_damage,
            oil_level,
            oil_sump_damage,
            clutch_health,
            gearbox_health,
            gear_health,
            hydraulics_intact,
            water_pump_intact: snap.engine.water_pump_intact != 0,
            gear_actuator_intact,
            starter_intact,
            brake_circuit_intact,
            gearbox_oil_health,
            battery_health,
            oil_pump_health,
            oil_cooler_damage,
            turbo_hosing_damage,
            engine_alive,
            diff_intact,
            diff_health,
            brake_caliper_intact,
            driveshaft_intact,
            electrical_intact,
            lamp_banks,
            windshield_4,
            windshield_5,
            starter_health: if starter_intact { 1.0 } else { 0.0 },
            hydrolocked,
            aero_front_damage,
            aero_rear_damage,
            damper_fade,
            top_mount_damage,
            top_mount_damage_side,
            steering_rod_damage,
            control_arm_damage,
            wheel_axial_damage,
            hub_damage,
            rim_quadrant_damage,
            rim_axial_quadrant_damage,
            exhaust_spring_intact,
            deform_raw,
            deform_zones,
            deform_revision: u32::from(any_deform),
            panel_detached,
            panel_state,
            windshield_damage,
            headlight_damage: [left_broken as f32 * 0.5, right_broken as f32 * 0.5],
            damage_rng_seed: snap.damage_rng_seed,
            damage_difficulty: snap.damage_difficulty.min(3) as u8,
            ..Self::default()
        }
    }
    /// Exact NGP 7.5 engine power multiplier from cylinder & block health (`NGP.dll!0x1004c830`).
    ///
    /// Native four-term penalty: `(1 - oil_level)*0.05 + radiator*0.10 + oil_sump*0.10 + (1 - oil_pump_health)*0.10`
    /// (`NGP.dll!0x1004c90b..0x1004c965`: `+0x58`, `+0x54`, `+0x60`, `+0x5c`).
    /// Turbocharger damage acts through its separate boost/oil-gallery paths (`RBR!0x0050e9f0`/`0x00518b20`).
    ///
    /// Provenance: ngp_dll:0x1004c830
    #[must_use]
    pub fn engine_power_multiplier(&self) -> f32 {
        let mut cyl_sum = 0.0f64;
        for &dmg in &self.cylinder_damage {
            let d = if dmg.is_finite() { f64::from(dmg) } else { 1.0 };
            if d <= 0.7 {
                cyl_sum += ((1.0 - d / 0.7) * 0.25).clamp(0.0, 0.25);
            }
        }
        let unit = |v: f32, def: f32| -> f64 {
            f64::from(if v.is_finite() { v.clamp(0.0, 1.0) } else { def })
        };
        let oil_lvl = unit(self.oil_level, 1.0);
        let rad = unit(self.radiator_damage, 0.0);
        let sump = unit(self.oil_sump_damage, 0.0);
        let oil_pump = unit(self.oil_pump_health, 1.0);
        let penalty = (1.0 - oil_lvl) * 0.05 + rad * 0.10 + sump * 0.10 + (1.0 - oil_pump) * 0.10;
        (((1.0 - penalty).clamp(0.0, 1.0) * cyl_sum) as f32).clamp(0.0, 1.0)
    }

    /// Exact NGP 7.5 aero wing downforce multiplier (`NGP.dll!0x100470f0`).
    ///
    /// Provenance: ngp_dll:0x100470f0
    #[must_use]
    pub const fn aero_scale(stage: u8) -> f32 {
        match stage {
            0 => 1.0,
            1 => 0.5,
            _ => 0.0,
        }
    }

    /// Aggregate overall vehicle mechanical + body damage severity in `[0.0, 1.0]`.
    #[must_use]
    pub fn overall_damage_01(&self) -> f32 {
        let clamp_health = |v: f32| if v.is_finite() { v.clamp(0.0, 1.0) } else { 1.0 };
        let clamp_dmg = |v: f32| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 };
        let eng = 1.0 - clamp_health(self.engine_health);
        let cyl = self.cylinder_damage.iter().copied().map(clamp_dmg).sum::<f32>() * 0.25;
        let susp = (self.damper_fade.iter().copied().map(clamp_dmg).sum::<f32>()
            + (0..4)
                .map(|i| {
                    clamp_dmg(
                        self.top_mount_damage[i]
                            .abs()
                            .max(self.top_mount_damage_side[i].abs()),
                    )
                })
                .sum::<f32>()
            + self
                .steering_rod_damage
                .iter()
                .map(|v| clamp_dmg(v.abs()))
                .sum::<f32>()
            + self
                .hub_damage
                .iter()
                .map(|v| clamp_dmg(v.abs()))
                .sum::<f32>())
            / 16.0;
        let body = self
            .deform_zones
            .iter()
            .copied()
            .map(clamp_dmg)
            .fold(0.0f32, f32::max)
            .max(
                SgcDetachablePanelKind::ALL
                    .iter()
                    .map(|&p| match self.panel_state(p) {
                        2 => 1.0f32,
                        1 => 0.4f32,
                        _ => 0.0f32,
                    })
                    .sum::<f32>()
                    / 7.0,
            );
        (eng * 0.24
            + cyl * 0.14
            + clamp_dmg(self.radiator_damage) * 0.14
            + clamp_dmg(self.turbo_damage) * 0.10
            + clamp_dmg(self.oil_sump_damage) * 0.09
            + (1.0 - clamp_health(self.clutch_health)) * 0.05
            + (1.0 - clamp_health(self.gearbox_health)) * 0.04
            + susp * 0.12
            + body * 0.08)
            .clamp(0.0, 1.0)
    }

    /// Exact `NRepair::CClutchDamage` (`RBR!0x00500e90` -> `0x00500380`) 4-tier clutch damage
    /// severity (`0` intact .. `4` fried) using retail inclusive `<=`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00500e90, rbr_sse_non4gb:0x00500380
    #[must_use]
    pub fn clutch_damage_level(&self) -> u8 {
        eval_nrepair_threshold_table(
            self.clutch_health,
            &[0.40, 0.60, 0.80, 0.95],
            &[4, 3, 2, 1],
            0,
        )
    }

    /// Exact NGP 8-float mean wheel rim bend damage (`ngp_dll:0x1005fc10`: 4 radial + 4 axial
    /// rim quadrants summed and multiplied by `0.125`).
    ///
    /// Provenance: ngp_dll:0x1005fc10
    #[must_use]
    pub fn wheel_rim_mean_damage_01(&self, corner: usize) -> f32 {
        if corner >= 4 {
            return 0.0;
        }
        let sum: f64 = self.rim_quadrant_damage[corner]
            .iter()
            .chain(self.rim_axial_quadrant_damage[corner].iter())
            .copied()
            .filter(|v| v.is_finite())
            .map(|v| f64::from(v.clamp(0.0, 1.0)))
            .sum();
        ((sum * 0.125) as f32).clamp(0.0, 1.0)
    }

    /// Evaluates the exact retail `NRepair::*Damage::vfn_00` discrete Service Park severity tier
    /// (`0..=5`) for any of the 34 concrete subclasses registered in `CCarRepairHandler::ctor`
    /// (`rbr_sse_non4gb:0x004f22b0`, `0x00500420..0x00501d40`) plus NGP's `CWheelDamage` override
    /// (`ngp_dll:0x10063dc0` -> `0x1005fc10` + `0x100624c0`).
    ///
    /// Note: Tyre tread wear (`pid 106/126/146/166`, `ngp_dll:0x10063ab0`) lives on
    /// [`crate::vehicle::StageWearState::tyre_severity_tier`].
    ///
    /// Provenance: rbr_sse_non4gb:0x004f22b0, rbr_sse_non4gb:0x00500380, rbr_sse_non4gb:0x00500420,
    /// rbr_sse_non4gb:0x00500680, rbr_sse_non4gb:0x00500950, rbr_sse_non4gb:0x00500a70,
    /// rbr_sse_non4gb:0x00500b30, rbr_sse_non4gb:0x00500b90, rbr_sse_non4gb:0x00500cb0,
    /// rbr_sse_non4gb:0x00500d60, rbr_sse_non4gb:0x00500e30, rbr_sse_non4gb:0x00500e90,
    /// rbr_sse_non4gb:0x00500f50, rbr_sse_non4gb:0x00501030, rbr_sse_non4gb:0x00501170,
    /// rbr_sse_non4gb:0x005011e0, rbr_sse_non4gb:0x005012a0, rbr_sse_non4gb:0x00501300,
    /// rbr_sse_non4gb:0x00501360, rbr_sse_non4gb:0x005013d0, rbr_sse_non4gb:0x00501440,
    /// rbr_sse_non4gb:0x005014b0, rbr_sse_non4gb:0x00501520, rbr_sse_non4gb:0x00501610,
    /// rbr_sse_non4gb:0x00501680, rbr_sse_non4gb:0x00501760, rbr_sse_non4gb:0x00501890,
    /// rbr_sse_non4gb:0x00501900, rbr_sse_non4gb:0x00501940, rbr_sse_non4gb:0x00501980,
    /// rbr_sse_non4gb:0x005019c0, rbr_sse_non4gb:0x00501aa0, rbr_sse_non4gb:0x00501b80,
    /// rbr_sse_non4gb:0x00501c50, rbr_sse_non4gb:0x00501cb0, rbr_sse_non4gb:0x00501d20,
    /// ngp_dll:0x10063dc0, ngp_dll:0x1005fc10, ngp_dll:0x100624c0
    #[must_use]
    pub fn part_severity_tier(&self, physics_id: i32) -> u8 {
        let norm_id = if physics_id == 115 { 125 } else { physics_id };
        match norm_id {
            // `CEngineRadiatorDamage::vfn_00` (`0x00500d60`): retail unsorted `[0.80, 0.09, 0.97, 0.995]`.
            10 => {
                let d = if self.radiator_damage.is_finite() {
                    self.radiator_damage.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.80, 0.09, 0.97, 0.995], &[4, 3, 2, 1], 0)
            }
            // `CWaterPumpDamage::vfn_00` (`0x00501c50`).
            11 => if !self.water_pump_intact { 4 } else { 0 },
            // `COilPumpDamage::vfn_00` (`0x00501cb0`): `oil_pump_health == 0.0 ? 4 : 0`.
            12 => if self.oil_pump_health == 0.0 { 4 } else { 0 },
            // `COilCoolerDamage::vfn_00` (`0x00501170`): `> 0.0 ? 4 : 0`.
            13 => {
                let d = self
                    .oil_cooler_damage
                    .max(self.oil_sump_damage)
                    .max((1.0 - self.oil_level).max(0.0));
                if d.is_finite() && d > 0.0 { 4 } else { 0 }
            }
            // `CTurboDamage::vfn_00` (`0x00500b90`): raw damage against `[0.1, 0.2, 0.4, 0.8]`
            // and `[0.1, 0.2, 0.4, 0.6, 0.8]`.
            20 => {
                let t1 = eval_nrepair_threshold_table(
                    self.turbo_damage,
                    &[0.1, 0.2, 0.4, 0.8],
                    &[0, 1, 2, 3],
                    0,
                );
                eval_nrepair_threshold_table(
                    self.turbo_oil_damage,
                    &[0.1, 0.2, 0.4, 0.6, 0.8],
                    &[0, 1, 2, 3, 4],
                    t1,
                )
            }
            // `CTurboHosingDamage::vfn_00` (`0x00500cb0`): retail unsorted `[0.0, 0.05, 0.02] -> [0, 2, 3]`.
            21 => eval_nrepair_threshold_table(
                self.turbo_hosing_damage,
                &[0.0, 0.05, 0.02],
                &[0, 2, 3],
                0,
            ),
            // `CTurboIntercoolerDamage::vfn_00` (`0x00501b80`): shares `+0x3b10` (`turbo_hosing_damage`).
            22 => {
                let d = if self.turbo_hosing_damage.is_finite() {
                    self.turbo_hosing_damage.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.60, 0.90, 0.95, 0.99], &[4, 3, 2, 1], 0)
            }
            // `CHeadGasketDamage::vfn_00` (`0x00500950`): max tier over 4 cylinders (`[0.30,0.80,0.95,0.97]`)
            // plus engine_health/engine_alive fallback so catastrophic engine failures surface.
            23 => {
                let mut tier = if !self.engine_alive {
                    4
                } else {
                    eval_nrepair_threshold_table(
                        self.engine_health,
                        &[0.30, 0.80, 0.95, 0.97],
                        &[4, 3, 2, 1],
                        0,
                    )
                };
                for &cd in &self.cylinder_damage {
                    let d = if cd.is_finite() { cd.clamp(0.0, 1.0) } else { 0.0 };
                    tier = eval_nrepair_threshold_table(
                        1.0 - d,
                        &[0.30, 0.80, 0.95, 0.97],
                        &[4, 3, 2, 1],
                        tier,
                    );
                }
                tier
            }
            // `CWindshieldDamage::vfn_00` (`0x00500a70`).
            28 => {
                if self.windshield_4.iter().any(|&ok| !ok) {
                    2
                } else if self.windshield_5.iter().any(|&ok| !ok)
                    || (self.windshield_damage.is_finite() && self.windshield_damage > 0.01)
                {
                    1
                } else {
                    0
                }
            }
            // `CBodyWorkDamage::vfn_00` (`0x00500680`): mean of `clamp((d - 0.20) * 1.25, 0, 1)`
            // across all 64 zones -> `eval(1 - mean, [0.60, 0.85, 0.99], [3, 2, 1], 0)`.
            29 => {
                let sum: f32 = self
                    .deform_zones
                    .iter()
                    .copied()
                    .map(|d| {
                        let v = if d.is_finite() { d } else { 0.0 };
                        ((v - 0.20) * 1.25).clamp(0.0, 1.0)
                    })
                    .sum();
                let mean = sum * (1.0 / 64.0);
                eval_nrepair_threshold_table(1.0 - mean, &[0.60, 0.85, 0.99], &[3, 2, 1], 0)
            }
            // `CGearboxDamage::vfn_00` (`0x00500420`): `max_dmg = max_g(1 - gear[g] * gb_oil)`.
            30 => {
                let gb_oil = if self.gearbox_oil_health.is_finite() {
                    self.gearbox_oil_health.clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let gb_agg = if self.gearbox_health.is_finite() {
                    self.gearbox_health.clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let mut max_dmg = 0.0f32;
                for &g in &self.gear_health {
                    let gv = if g.is_finite() { g.clamp(0.0, 1.0) } else { 1.0 };
                    let eff = gv.min(gb_agg) * gb_oil;
                    max_dmg = max_dmg.max((1.0 - eff).max(0.0));
                }
                eval_nrepair_threshold_table(
                    1.0 - max_dmg,
                    &[0.20, 0.50, 0.80, 0.90],
                    &[4, 3, 2, 1],
                    0,
                )
            }
            // `CGearActuatorDamage::vfn_00` (`0x00500b30`).
            31 => if !self.gear_actuator_intact { 4 } else { 0 },
            // `CClutchDamage::vfn_00` (`0x00500e90`).
            32 => self.clutch_damage_level(),
            // `CStarterDamage::vfn_00` (`RBR!0x00501d20`, `A2-O2-9`): checks ONLY `0x3a94` (`starter_intact`).
            33 => if !self.starter_intact { 4 } else { 0 },
            // `CBatteryDamage::vfn_00` (`0x005011e0`).
            34 => eval_nrepair_threshold_table(
                self.battery_health,
                &[0.50, 0.65, 0.83, 0.92],
                &[4, 3, 2, 1],
                0,
            ),
            // `CHydraulicsDamage::vfn_00` (`0x005012a0`).
            35 => if !self.hydraulics_intact { 4 } else { 0 },
            // `CElectricalDamage::vfn_00` (`0x00501300`): tier 3.
            36 => if !self.electrical_intact { 3 } else { 0 },
            // `CBrakeCircuitDamage::vfn_00` (`0x00500e30`): tier 5.
            37 => if !self.brake_circuit_intact { 5 } else { 0 },
            // `CHingedBodyDamage::vfn_00` (`0x005014b0`): detached -> tier 5.
            40 => if self.panel_state(SgcDetachablePanelKind::DoorLeft) >= 2 { 5 } else { 0 },
            42 => if self.panel_state(SgcDetachablePanelKind::DoorRight) >= 2 { 5 } else { 0 },
            44 => if self.panel_state(SgcDetachablePanelKind::Bonnet) >= 2 { 5 } else { 0 },
            46 => if self.panel_state(SgcDetachablePanelKind::Exhaust) >= 2 { 5 } else { 0 },
            // `CHingedBodyLockDamage::vfn_00` (`0x00501440`): loose/latch popped -> tier 4.
            41 => if self.panel_state(SgcDetachablePanelKind::DoorLeft) == 1 { 4 } else { 0 },
            43 => if self.panel_state(SgcDetachablePanelKind::DoorRight) == 1 { 4 } else { 0 },
            45 => if self.panel_state(SgcDetachablePanelKind::Bonnet) == 1 { 4 } else { 0 },
            // `CHingedBodySpringDamage::vfn_00` (`0x005013d0`): exhaust spring broken or loose -> tier 4.
            47 => {
                if !self.exhaust_spring_intact
                    || self.panel_state(SgcDetachablePanelKind::Exhaust) == 1
                {
                    4
                } else {
                    0
                }
            }
            // `CMountedBodyDamage::vfn_00` (`0x00501360`): `1 -> 2, 2 -> 5, else 0`.
            50 => match self
                .panel_state(SgcDetachablePanelKind::FrontBumper)
                .max(self.aero_front_damage.min(2))
            {
                2 => 5,
                1 => 2,
                _ => 0,
            },
            51 => match self.panel_state(SgcDetachablePanelKind::RearBumper) {
                2 => 5,
                1 => 2,
                _ => 0,
            },
            52 => match self
                .panel_state(SgcDetachablePanelKind::RearWing)
                .max(self.aero_rear_damage.min(2))
            {
                2 => 5,
                1 => 2,
                _ => 0,
            },
            // Optional headlights (`pid 53`, unregistered in vanilla `0x004f22b0`, modeled in Rust).
            53 => {
                let d = self.headlight_damage[0].max(self.headlight_damage[1]);
                if d.is_finite() && d > 0.01 {
                    if d >= 0.75 { 4 } else { 2 }
                } else {
                    0
                }
            }
            // `CDifferentialDamage::vfn_00` (`0x00501520`): retail maps `pid 90/91/92 -> diff[0/1/2]`
            // directly (matching `repair.ini` `90=FrontDiff`/`91=CenterDiff` vs `CDrive::CDamage`).
            90..=92 => {
                let idx = (norm_id - 90) as usize;
                let init = if !self.diff_intact[idx] { 4 } else { 0 };
                eval_nrepair_threshold_table(
                    self.diff_health[idx],
                    &[0.30, 0.50, 0.70, 0.85],
                    &[4, 3, 2, 1],
                    init,
                )
            }
            // `CShockAbsorberDamage::vfn_00` (`0x00500f50`).
            101 | 121 | 141 | 161 => {
                let c = ((norm_id - 101) / 20) as usize;
                let d = if self.damper_fade[c].is_finite() {
                    self.damper_fade[c].clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.30, 0.60, 0.90, 0.98], &[4, 3, 2, 1], 0)
            }
            // `CDriveShaftDamage::vfn_00` (`0x00501610`): tier 5.
            102 | 122 | 142 | 162 => {
                let c = ((norm_id - 102) / 20) as usize;
                if !self.driveshaft_intact[c] { 5 } else { 0 }
            }
            // `CSuspensionControlArmDamage::vfn_00` (`0x005019c0`).
            103 | 123 | 143 | 163 => {
                let c = ((norm_id - 103) / 20) as usize;
                let d = if self.control_arm_damage[c].is_finite() {
                    self.control_arm_damage[c].abs().clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.70, 0.90, 0.98], &[3, 2, 1], 0)
            }
            // `CSuspensionSteeringRodDamage::vfn_00` (`0x00501680`).
            104 | 124 | 144 | 164 => {
                let c = ((norm_id - 104) / 20) as usize;
                let d = if self.steering_rod_damage[c].is_finite() {
                    self.steering_rod_damage[c].abs().clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.70, 0.90, 0.98], &[3, 2, 1], 0)
            }
            // NGP `CWheelDamage::vfn_00` (`ngp_dll:0x10063dc0` -> `0x1005fc10` + `0x100624c0`).
            105 | 125 | 145 | 165 => {
                let c = ((norm_id - 105) / 20) as usize;
                ngp_classify_5tier(self.wheel_rim_mean_damage_01(c))
            }
            // `CBrakeCaliperDamage::vfn_00` (`0x00501890`).
            108 | 128 | 148 | 168 => {
                let c = ((norm_id - 108) / 20) as usize;
                if !self.brake_caliper_intact[c] { 4 } else { 0 }
            }
            // `CSuspensionTopMountDamage::vfn_00` (`0x00501760`).
            110 | 130 | 150 | 170 => {
                let c = ((norm_id - 110) / 20) as usize;
                let d0 = if self.top_mount_damage[c].is_finite() {
                    self.top_mount_damage[c].abs().clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let d1 = if self.top_mount_damage_side[c].is_finite() {
                    self.top_mount_damage_side[c].abs().clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let t1 = eval_nrepair_threshold_table(1.0 - d0, &[0.80, 0.95, 0.99], &[3, 2, 1], 0);
                eval_nrepair_threshold_table(1.0 - d1, &[0.80, 0.95, 0.99], &[3, 2, 1], t1)
            }
            // `CSuspensionHubDamage::vfn_00` (`RBR!0x00501aa0`, `A2-O2-2`): reads ONLY `0x3c14` (`hub_damage[c]`).
            111 | 131 | 151 | 171 => {
                let c = ((norm_id - 111) / 20) as usize;
                let d = if self.hub_damage[c].is_finite() {
                    self.hub_damage[c].abs().clamp(0.0, 1.0)
                } else {
                    0.0
                };
                eval_nrepair_threshold_table(1.0 - d, &[0.90, 0.95, 0.99], &[3, 2, 1], 0)
            }
            // `CBrakeDiscDamage` (`0x00501900`), `CBrakePadDamage` (`0x00501940`),
            // vanilla `CTyreDamage` (`0x00501980`), and unregistered IDs -> `0`.
            _ => 0,
        }
    }

    /// Evaluates discrete Service Park severity tier (`0..=5`) for a canonical [`RepairChannel`].
    #[must_use]
    pub fn channel_severity_tier(&self, channel: RepairChannel) -> u8 {
        match channel {
            RepairChannel::EngineBlock => self.part_severity_tier(23),
            RepairChannel::Cylinder(idx) => {
                let d = self.cylinder_damage[idx].clamp(0.0, 1.0);
                eval_nrepair_threshold_table(1.0 - d, &[0.30, 0.80, 0.95, 0.97], &[4, 3, 2, 1], 0)
            }
            RepairChannel::Turbo => self.part_severity_tier(20),
            RepairChannel::TurboHosing => self.part_severity_tier(21),
            RepairChannel::TurboIntercooler => self.part_severity_tier(22),
            RepairChannel::OilSystem => self.part_severity_tier(13),
            RepairChannel::OilPump => self.part_severity_tier(12),
            RepairChannel::Radiator => self.part_severity_tier(10),
            RepairChannel::WaterPump => self.part_severity_tier(11),
            RepairChannel::Gearbox => self.part_severity_tier(30),
            RepairChannel::GearActuator => self.part_severity_tier(31),
            RepairChannel::Clutch => self.part_severity_tier(32),
            RepairChannel::Starter => self.part_severity_tier(33),
            RepairChannel::Battery => self.part_severity_tier(34),
            RepairChannel::Hydraulics => self.part_severity_tier(35),
            RepairChannel::Electrical => self.part_severity_tier(36),
            RepairChannel::BrakeCircuit => self.part_severity_tier(37),
            RepairChannel::Differential(i) => self.part_severity_tier(90 + i as i32),
            RepairChannel::DriveShaft(c) => self.part_severity_tier(102 + (c as i32) * 20),
            RepairChannel::BrakeCaliper(c) => self.part_severity_tier(108 + (c as i32) * 20),
            RepairChannel::Damper(c) => self.part_severity_tier(101 + (c as i32) * 20),
            RepairChannel::TopMount(c) => self.part_severity_tier(110 + (c as i32) * 20),
            RepairChannel::ControlArm(c) => self.part_severity_tier(103 + (c as i32) * 20),
            RepairChannel::SteeringRod(c) => self.part_severity_tier(104 + (c as i32) * 20),
            RepairChannel::WheelHub(c) => self.part_severity_tier(111 + (c as i32) * 20),
            RepairChannel::WheelRim(c) => self.part_severity_tier(105 + (c as i32) * 20),
            RepairChannel::FrontBumper => self.part_severity_tier(50),
            RepairChannel::RearBumper => self.part_severity_tier(51),
            RepairChannel::Bonnet => self.part_severity_tier(44),
            RepairChannel::RearWing => self.part_severity_tier(52),
            RepairChannel::LeftDoor => self.part_severity_tier(40),
            RepairChannel::RightDoor => self.part_severity_tier(42),
            RepairChannel::Exhaust => self.part_severity_tier(46),
            RepairChannel::HingedLock(i) => self.part_severity_tier(41 + (i as i32) * 2),
            RepairChannel::ExhaustSpring => self.part_severity_tier(47),
            RepairChannel::Windshield => self.part_severity_tier(28),
            RepairChannel::Headlights => self.part_severity_tier(53),
            RepairChannel::Bodywork => self.part_severity_tier(29),
        }
    }

    /// Evaluates discrete Service Park severity tier (`0..=5`) for an RBR `repair.ini` node
    /// (`physics_id` authoritative first, falling back to `part_name` only for synthetic IDs).
    #[must_use]
    pub fn node_severity_tier(&self, physics_id: i32, part_name: &str) -> u8 {
        if let Some(ch) = Self::repair_channel_for_node(physics_id, part_name) {
            self.channel_severity_tier(ch)
        } else {
            self.part_severity_tier(physics_id)
        }
    }

    /// Applies exact retail `NRepair::*Damage::vfn_01` repair action for a `physics_id`
    /// (`rbr_sse_non4gb:0x005005f0..0x00501d40`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f2b70, rbr_sse_non4gb:0x005005f0, rbr_sse_non4gb:0x00500870,
    /// rbr_sse_non4gb:0x00500a00, rbr_sse_non4gb:0x00500ac0, rbr_sse_non4gb:0x00500b50,
    /// rbr_sse_non4gb:0x00500c70, rbr_sse_non4gb:0x00500d20, rbr_sse_non4gb:0x00500df0,
    /// rbr_sse_non4gb:0x00500e50, rbr_sse_non4gb:0x00500f10, rbr_sse_non4gb:0x00500ff0,
    /// rbr_sse_non4gb:0x005010c0, rbr_sse_non4gb:0x005011a0, rbr_sse_non4gb:0x00501260,
    /// rbr_sse_non4gb:0x005012c0, rbr_sse_non4gb:0x00501320, rbr_sse_non4gb:0x00501390,
    /// rbr_sse_non4gb:0x00501400, rbr_sse_non4gb:0x00501470, rbr_sse_non4gb:0x005014e0,
    /// rbr_sse_non4gb:0x005015c0, rbr_sse_non4gb:0x00501640, rbr_sse_non4gb:0x00501720,
    /// rbr_sse_non4gb:0x00501840, rbr_sse_non4gb:0x005018c0, rbr_sse_non4gb:0x00501a60,
    /// rbr_sse_non4gb:0x00501b40, rbr_sse_non4gb:0x00501c10, rbr_sse_non4gb:0x00501c70,
    /// rbr_sse_non4gb:0x00501ce0, rbr_sse_non4gb:0x00501d40
    pub fn apply_nrepair(&mut self, physics_id: i32) {
        if let Some(ch) = Self::repair_channel_for_node(physics_id, "") {
            self.repair_channel(ch);
        }
    }

    /// Maps an RBR `repair.ini` or fallback part name onto its canonical modeled [`RepairChannel`].
    ///
    /// Provenance: rbr_sse_non4gb:0x005b16f0, rbr_sse_non4gb:0x005b0dc0, rbr_sse_non4gb:0x004f22b0
    #[must_use]
    pub fn repair_channel_for_part(part_name: &str) -> Option<RepairChannel> {
        let low = part_name.trim().to_ascii_lowercase();
        if matches!(
            low.as_str(),
            "headgasket" | "engine" | "engineblock" | "engine_block" | "block"
        ) {
            return Some(RepairChannel::EngineBlock);
        }
        if low.starts_with("cylinder") {
            // Check 0-based `00..03` BEFORE single-digit `1..4` so `Cylinder01` maps to index 1, not 0.
            let idx = if low.contains("00") {
                0
            } else if low.contains("01") {
                1
            } else if low.contains("02") {
                2
            } else if low.contains("03") {
                3
            } else if low.contains('1') {
                0
            } else if low.contains('2') {
                1
            } else if low.contains('3') {
                2
            } else if low.contains('4') {
                3
            } else {
                return Some(RepairChannel::EngineBlock);
            };
            return Some(RepairChannel::Cylinder(idx));
        }
        if low == "turbo" {
            return Some(RepairChannel::Turbo);
        }
        if matches!(low.as_str(), "turbo_hosing" | "turbohosing" | "hosing") {
            return Some(RepairChannel::TurboHosing);
        }
        if low == "intercooler" {
            return Some(RepairChannel::TurboIntercooler);
        }
        if matches!(low.as_str(), "oilcooler" | "oilsump" | "oil_sump" | "oil") {
            return Some(RepairChannel::OilSystem);
        }
        if matches!(low.as_str(), "oil_pump" | "oilpump") {
            return Some(RepairChannel::OilPump);
        }
        if low == "radiator" {
            return Some(RepairChannel::Radiator);
        }
        if matches!(low.as_str(), "water_pump" | "waterpump") {
            return Some(RepairChannel::WaterPump);
        }
        if low == "gearbox" {
            return Some(RepairChannel::Gearbox);
        }
        if matches!(low.as_str(), "gear_act" | "gearactuator" | "gear_actuator") {
            return Some(RepairChannel::GearActuator);
        }
        if low == "clutch" {
            return Some(RepairChannel::Clutch);
        }
        if low == "starter" {
            return Some(RepairChannel::Starter);
        }
        if low == "battery" {
            return Some(RepairChannel::Battery);
        }
        if matches!(low.as_str(), "hydraulics" | "hydraulic") {
            return Some(RepairChannel::Hydraulics);
        }
        if matches!(low.as_str(), "electrical" | "electronics") {
            return Some(RepairChannel::Electrical);
        }
        if matches!(low.as_str(), "brakecircuit" | "brake_circuit" | "brakes_circuit") {
            return Some(RepairChannel::BrakeCircuit);
        }
        if matches!(low.as_str(), "frontdiff" | "front_diff" | "diff_f") {
            return Some(RepairChannel::Differential(0));
        }
        if matches!(low.as_str(), "centerdiff" | "centre_diff" | "center_diff" | "diff_c") {
            return Some(RepairChannel::Differential(1));
        }
        if matches!(low.as_str(), "reardiff" | "rear_diff" | "diff_r") {
            return Some(RepairChannel::Differential(2));
        }
        if matches!(low.as_str(), "ldoorlock" | "doorlock_l" | "leftdoorlock") {
            return Some(RepairChannel::HingedLock(0));
        }
        if matches!(low.as_str(), "rdoorlock" | "doorlock_r" | "rightdoorlock") {
            return Some(RepairChannel::HingedLock(1));
        }
        if matches!(low.as_str(), "bonnetlock" | "hoodlock" | "bonnet_lock") {
            return Some(RepairChannel::HingedLock(2));
        }
        if matches!(low.as_str(), "exhaustmount" | "exhaustspring" | "exhaust_spring") {
            return Some(RepairChannel::ExhaustSpring);
        }
        if let Some(wi) = wheel_index_from_part_name(&low) {
            if low.contains("damper") || low.contains("shock") || low.contains("spring") {
                return Some(RepairChannel::Damper(wi));
            }
            if low.contains("driveshaft") || low.contains("halfshaft") {
                return Some(RepairChannel::DriveShaft(wi));
            }
            if low.contains("controlarm") || low.contains("wishbone") {
                return Some(RepairChannel::ControlArm(wi));
            }
            if low.contains("steeringrod") || low.contains("tierod") {
                return Some(RepairChannel::SteeringRod(wi));
            }
            if low.contains("caliper") {
                return Some(RepairChannel::BrakeCaliper(wi));
            }
            if low.contains("topmount") || low.contains("mount") || low.contains("strut") {
                return Some(RepairChannel::TopMount(wi));
            }
            if low.contains("hub") || low.contains("axle") {
                return Some(RepairChannel::WheelHub(wi));
            }
            if low.starts_with("wheel") || low.contains("rim") {
                return Some(RepairChannel::WheelRim(wi));
            }
            return None;
        }
        if matches!(low.as_str(), "frontbumper" | "bumper_f" | "fbumper") {
            return Some(RepairChannel::FrontBumper);
        }
        if matches!(low.as_str(), "rearbumper" | "bumper_b" | "rbumper") {
            return Some(RepairChannel::RearBumper);
        }
        if matches!(low.as_str(), "bonnet" | "hood") {
            return Some(RepairChannel::Bonnet);
        }
        if matches!(low.as_str(), "rearwing" | "wing" | "spoiler") {
            return Some(RepairChannel::RearWing);
        }
        if matches!(low.as_str(), "leftdoor" | "doorleft" | "door_l" | "ldoor") {
            return Some(RepairChannel::LeftDoor);
        }
        if matches!(low.as_str(), "rightdoor" | "doorright" | "door_r" | "rdoor") {
            return Some(RepairChannel::RightDoor);
        }
        if low == "exhaust" {
            return Some(RepairChannel::Exhaust);
        }
        if matches!(low.as_str(), "windshield" | "windscreen" | "glass") {
            return Some(RepairChannel::Windshield);
        }
        if matches!(low.as_str(), "headlight" | "headlights" | "lamp") {
            return Some(RepairChannel::Headlights);
        }
        if matches!(low.as_str(), "bodywork" | "body" | "chassis") {
            return Some(RepairChannel::Bodywork);
        }
        None
    }

    /// Maps an RBR `repair.ini` node using its authoritative `physics_id` table first
    /// (`RBR!0x004f22b0` `NRepair::CCarRepairHandler::ctor`), falling back to [`Self::repair_channel_for_part`]
    /// only for synthetic/unlisted IDs (e.g. `Cylinder00..03` or `physics_id < 0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f22b0, ngp_dll:0x10062fa0
    #[must_use]
    pub fn repair_channel_for_node(physics_id: i32, part_name: &str) -> Option<RepairChannel> {
        match physics_id {
            10 => Some(RepairChannel::Radiator),
            11 => Some(RepairChannel::WaterPump),
            12 => Some(RepairChannel::OilPump),
            13 => Some(RepairChannel::OilSystem),
            20 => Some(RepairChannel::Turbo),
            21 => Some(RepairChannel::TurboHosing),
            22 => Some(RepairChannel::TurboIntercooler),
            23 => Some(RepairChannel::EngineBlock),
            28 => Some(RepairChannel::Windshield),
            29 => Some(RepairChannel::Bodywork),
            30 => Some(RepairChannel::Gearbox),
            31 => Some(RepairChannel::GearActuator),
            32 => Some(RepairChannel::Clutch),
            33 => Some(RepairChannel::Starter),
            34 => Some(RepairChannel::Battery),
            35 => Some(RepairChannel::Hydraulics),
            36 => Some(RepairChannel::Electrical),
            37 => Some(RepairChannel::BrakeCircuit),
            40 => Some(RepairChannel::LeftDoor),
            41 => Some(RepairChannel::HingedLock(0)),
            42 => Some(RepairChannel::RightDoor),
            43 => Some(RepairChannel::HingedLock(1)),
            44 => Some(RepairChannel::Bonnet),
            45 => Some(RepairChannel::HingedLock(2)),
            46 => Some(RepairChannel::Exhaust),
            47 => Some(RepairChannel::ExhaustSpring),
            50 => Some(RepairChannel::FrontBumper),
            51 => Some(RepairChannel::RearBumper),
            52 => Some(RepairChannel::RearWing),
            53 => Some(RepairChannel::Headlights),
            90..=92 => Some(RepairChannel::Differential((physics_id - 90) as usize)),
            101 | 121 | 141 | 161 => Some(RepairChannel::Damper(((physics_id - 101) / 20) as usize)),
            102 | 122 | 142 | 162 => {
                Some(RepairChannel::DriveShaft(((physics_id - 102) / 20) as usize))
            }
            103 | 123 | 143 | 163 => {
                Some(RepairChannel::ControlArm(((physics_id - 103) / 20) as usize))
            }
            104 | 124 | 144 | 164 => {
                Some(RepairChannel::SteeringRod(((physics_id - 104) / 20) as usize))
            }
            105 | 115 | 125 | 145 | 165 => {
                let norm_id = if physics_id == 115 { 125 } else { physics_id };
                Some(RepairChannel::WheelRim(((norm_id - 105) / 20) as usize))
            }
            108 | 128 | 148 | 168 => {
                Some(RepairChannel::BrakeCaliper(((physics_id - 108) / 20) as usize))
            }
            110 | 130 | 150 | 170 => {
                Some(RepairChannel::TopMount(((physics_id - 110) / 20) as usize))
            }
            111 | 131 | 151 | 171 => {
                Some(RepairChannel::WheelHub(((physics_id - 111) / 20) as usize))
            }
            // Tyre (`106/116/126/146/166`), brake disc (`107+20c`, vanilla no-op), and brake pad
            // (`109+20c`, wear-managed) are handled by `StageWearState` in Service Park.
            106 | 107 | 109 | 116 | 126 | 127 | 129 | 146 | 147 | 149 | 166 | 167 | 169 => None,
            _ => Self::repair_channel_for_part(part_name),
        }
    }

    /// Returns the live damage severity in `[0.0, 1.0]` for a canonical [`RepairChannel`].
    #[must_use]
    pub fn channel_damage_01(&self, channel: RepairChannel) -> f32 {
        match channel {
            RepairChannel::EngineBlock => {
                if !self.engine_alive {
                    return 1.0;
                }
                let cyl_avg = self.cylinder_damage.iter().copied().sum::<f32>() * 0.25;
                (1.0 - self.engine_health).max(cyl_avg).clamp(0.0, 1.0)
            }
            RepairChannel::Cylinder(idx) => self.cylinder_damage[idx].clamp(0.0, 1.0),
            RepairChannel::Turbo => self.turbo_damage.max(self.turbo_oil_damage).clamp(0.0, 1.0),
            RepairChannel::TurboHosing | RepairChannel::TurboIntercooler => {
                self.turbo_hosing_damage.clamp(0.0, 1.0)
            }
            RepairChannel::OilSystem => self
                .oil_sump_damage
                .max(self.oil_cooler_damage)
                .max((1.0 - self.oil_level).clamp(0.0, 1.0))
                .clamp(0.0, 1.0),
            RepairChannel::OilPump => (1.0 - self.oil_pump_health).clamp(0.0, 1.0),
            RepairChannel::Radiator => self.radiator_damage.clamp(0.0, 1.0),
            RepairChannel::WaterPump => if self.water_pump_intact { 0.0 } else { 1.0 },
            RepairChannel::Gearbox => {
                let mut worst = (1.0 - self.gearbox_health).clamp(0.0, 1.0);
                let gb_oil = self.gearbox_oil_health.clamp(0.0, 1.0);
                for &g in &self.gear_health {
                    worst = worst.max((1.0 - g.clamp(0.0, 1.0) * gb_oil).clamp(0.0, 1.0));
                }
                worst
            }
            RepairChannel::GearActuator => if self.gear_actuator_intact { 0.0 } else { 1.0 },
            RepairChannel::Clutch => (1.0 - self.clutch_health).clamp(0.0, 1.0),
            RepairChannel::Starter => {
                if self.starter_intact {
                    0.0
                } else {
                    1.0
                }
            }
            RepairChannel::Battery => (1.0 - self.battery_health).clamp(0.0, 1.0),
            RepairChannel::Hydraulics => if self.hydraulics_intact { 0.0 } else { 1.0 },
            RepairChannel::Electrical => if self.electrical_intact { 0.0 } else { 0.75 },
            RepairChannel::BrakeCircuit => if self.brake_circuit_intact { 0.0 } else { 1.0 },
            RepairChannel::Differential(i) => {
                if !self.diff_intact[i] {
                    1.0
                } else {
                    (1.0 - self.diff_health[i]).clamp(0.0, 1.0)
                }
            }
            RepairChannel::DriveShaft(c) => if self.driveshaft_intact[c] { 0.0 } else { 1.0 },
            RepairChannel::BrakeCaliper(c) => if self.brake_caliper_intact[c] { 0.0 } else { 1.0 },
            RepairChannel::Damper(wi) => self.damper_fade[wi].clamp(0.0, 1.0),
            RepairChannel::TopMount(wi) => self.top_mount_damage[wi]
                .abs()
                .max(self.top_mount_damage_side[wi].abs())
                .clamp(0.0, 1.0),
            RepairChannel::ControlArm(wi) => self.control_arm_damage[wi].abs().clamp(0.0, 1.0),
            RepairChannel::SteeringRod(wi) => self.steering_rod_damage[wi].abs().clamp(0.0, 1.0),
            RepairChannel::WheelHub(wi) => self.hub_damage[wi].abs().clamp(0.0, 1.0),
            RepairChannel::WheelRim(wi) => self.wheel_rim_mean_damage_01(wi),
            // Exact `RBR!0x00501360..0x005013a2` Service Park cost ratio: loose (`1`) = `2/5` (`0.4`),
            // detached (`2`) = `5/5` (`1.0`).
            RepairChannel::FrontBumper => match self
                .panel_state(SgcDetachablePanelKind::FrontBumper)
                .max(self.aero_front_damage.min(2))
            {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::RearBumper => match self.panel_state(SgcDetachablePanelKind::RearBumper) {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::Bonnet => match self.panel_state(SgcDetachablePanelKind::Bonnet) {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::RearWing => match self
                .panel_state(SgcDetachablePanelKind::RearWing)
                .max(self.aero_rear_damage.min(2))
            {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::LeftDoor => match self.panel_state(SgcDetachablePanelKind::DoorLeft) {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::RightDoor => match self.panel_state(SgcDetachablePanelKind::DoorRight) {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::Exhaust => match self.panel_state(SgcDetachablePanelKind::Exhaust) {
                2 => 1.0,
                1 => 0.4,
                _ => 0.0,
            },
            RepairChannel::HingedLock(i) => {
                let kind = match i {
                    0 => SgcDetachablePanelKind::DoorLeft,
                    1 => SgcDetachablePanelKind::DoorRight,
                    _ => SgcDetachablePanelKind::Bonnet,
                };
                if self.panel_state(kind) == 1 { 1.0 } else { 0.0 }
            }
            RepairChannel::ExhaustSpring => {
                if !self.exhaust_spring_intact
                    || self.panel_state(SgcDetachablePanelKind::Exhaust) == 1
                {
                    1.0
                } else {
                    0.0
                }
            }
            RepairChannel::Windshield => {
                if self.windshield_4.iter().any(|&ok| !ok) {
                    0.5f32.max(self.windshield_damage).clamp(0.0, 1.0)
                } else if self.windshield_5.iter().any(|&ok| !ok) {
                    0.25f32.max(self.windshield_damage).clamp(0.0, 1.0)
                } else {
                    self.windshield_damage.clamp(0.0, 1.0)
                }
            }
            RepairChannel::Headlights => self.headlight_damage[0]
                .max(self.headlight_damage[1])
                .clamp(0.0, 1.0),
            RepairChannel::Bodywork => self
                .deform_zones
                .iter()
                .copied()
                .fold(0.0f32, f32::max)
                .clamp(0.0, 1.0),
        }
    }

    /// Repairs a single canonical [`RepairChannel`] without clearing unrelated subsystems,
    /// matching `NRepair::*Damage::vfn_01` (`rbr_sse_non4gb:0x005005f0..0x00501d40`).
    pub fn repair_channel(&mut self, channel: RepairChannel) {
        match channel {
            RepairChannel::EngineBlock => {
                self.engine_health = 1.0;
                self.engine_alive = true;
                self.engine_fire_triggered = false;
                self.cylinder_damage = [0.0; 4];
                self.hydrolocked = false;
            }
            RepairChannel::Cylinder(idx) => {
                self.cylinder_damage[idx] = 0.0;
            }
            RepairChannel::Turbo => {
                self.turbo_damage = 0.0;
                self.turbo_oil_damage = 0.0;
            }
            RepairChannel::TurboHosing | RepairChannel::TurboIntercooler => {
                self.turbo_hosing_damage = 0.0;
            }
            RepairChannel::OilSystem => {
                self.oil_sump_damage = 0.0;
                self.oil_cooler_damage = 0.0;
                self.oil_level = 1.0;
            }
            RepairChannel::OilPump => {
                self.oil_pump_health = 1.0;
            }
            RepairChannel::Radiator => {
                self.radiator_damage = 0.0;
            }
            RepairChannel::WaterPump => {
                self.water_pump_intact = true;
            }
            RepairChannel::Gearbox => {
                // Retail `CGearboxDamage::vfn_01` (`0x005005f0`): restores `gear[0..9] = 1.0` and
                // `gear_actuator_intact = 1`, leaving `gearbox_oil_health` untouched.
                self.gear_health = [1.0; 10];
                self.gear_actuator_intact = true;
                self.gearbox_health = if self.gearbox_oil_health.is_finite() {
                    self.gearbox_oil_health.clamp(0.0, 1.0)
                } else {
                    1.0
                };
            }
            RepairChannel::GearActuator => {
                self.gear_actuator_intact = true;
            }
            RepairChannel::Clutch => {
                self.clutch_health = 1.0;
            }
            RepairChannel::Starter => {
                self.starter_health = 1.0;
                self.starter_intact = true;
            }
            RepairChannel::Battery => {
                self.battery_health = 1.0;
            }
            RepairChannel::Hydraulics => {
                self.hydraulics_intact = true;
            }
            RepairChannel::Electrical => {
                self.electrical_intact = true;
            }
            RepairChannel::BrakeCircuit => {
                self.brake_circuit_intact = true;
            }
            RepairChannel::Differential(i) => {
                self.diff_intact[i] = true;
                self.diff_health[i] = 1.0;
            }
            RepairChannel::DriveShaft(c) => {
                self.driveshaft_intact[c] = true;
            }
            RepairChannel::BrakeCaliper(c) => {
                self.brake_caliper_intact[c] = true;
            }
            RepairChannel::Damper(wi) => {
                self.damper_fade[wi] = 0.0;
            }
            RepairChannel::TopMount(wi) => {
                self.top_mount_damage[wi] = 0.0;
                self.top_mount_damage_side[wi] = 0.0;
            }
            RepairChannel::ControlArm(wi) => {
                self.control_arm_damage[wi] = 0.0;
            }
            RepairChannel::SteeringRod(wi) => {
                self.steering_rod_damage[wi] = 0.0;
            }
            RepairChannel::WheelHub(wi) => {
                self.hub_damage[wi] = 0.0;
            }
            RepairChannel::WheelRim(wi) => {
                self.rim_quadrant_damage[wi] = [0.0; 4];
                self.rim_axial_quadrant_damage[wi] = [0.0; 4];
            }
            RepairChannel::FrontBumper => {
                self.set_panel_state(SgcDetachablePanelKind::FrontBumper, 0);
                self.aero_front_damage = 0;
            }
            RepairChannel::RearBumper => {
                self.set_panel_state(SgcDetachablePanelKind::RearBumper, 0);
            }
            RepairChannel::Bonnet => {
                self.set_panel_state(SgcDetachablePanelKind::Bonnet, 0);
            }
            RepairChannel::RearWing => {
                self.set_panel_state(SgcDetachablePanelKind::RearWing, 0);
                self.aero_rear_damage = 0;
            }
            RepairChannel::LeftDoor => {
                self.set_panel_state(SgcDetachablePanelKind::DoorLeft, 0);
            }
            RepairChannel::RightDoor => {
                self.set_panel_state(SgcDetachablePanelKind::DoorRight, 0);
            }
            RepairChannel::Exhaust => {
                self.set_panel_state(SgcDetachablePanelKind::Exhaust, 0);
            }
            RepairChannel::HingedLock(i) => {
                let kind = match i {
                    0 => SgcDetachablePanelKind::DoorLeft,
                    1 => SgcDetachablePanelKind::DoorRight,
                    _ => SgcDetachablePanelKind::Bonnet,
                };
                if self.panel_state(kind) == 1 {
                    self.set_panel_state(kind, 0);
                }
            }
            RepairChannel::ExhaustSpring => {
                self.exhaust_spring_intact = true;
                if self.panel_state(SgcDetachablePanelKind::Exhaust) == 1 {
                    self.set_panel_state(SgcDetachablePanelKind::Exhaust, 0);
                }
            }
            RepairChannel::Windshield => {
                self.windshield_damage = 0.0;
                self.windshield_4 = [true; 4];
                self.windshield_5 = [true; 5];
            }
            RepairChannel::Headlights => {
                self.headlight_damage = [0.0; 2];
                self.lamp_banks = [[true; 2]; 6];
            }
            RepairChannel::Bodywork => {
                // Exact retail `CBodyWorkDamage::vfn_01` (`rbr_sse_non4gb:0x00500870`): clamps
                // all 64 deformation zones to `<= 0.15f`.
                for d in &mut self.deform_raw {
                    if !d.is_finite() || *d < 0.0 {
                        *d = 0.0;
                    } else if *d > 0.15 {
                        *d = 0.15;
                    }
                }
                for d in &mut self.deform_zones {
                    if !d.is_finite() || *d < 0.0 {
                        *d = 0.0;
                    } else if *d > 0.15 {
                        *d = 0.15;
                    }
                }
                self.deform_revision = self.deform_revision.wrapping_add(1);
            }
        }
    }

    /// Maps an RBR `repair.ini` part name (e.g. `HeadGasket`, `Radiator`, `Turbo`, `Bodywork`,
    /// `FrontBumper`, `damper_LF`, `TopMount_LR`, `gearbox`, `clutch`, `Windshield`) to its live
    /// damage level in `[0.0, 1.0]`.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b16f0, rbr_sse_non4gb:0x005b0dc0
    #[must_use]
    pub fn part_damage_01(&self, part_name: &str) -> f32 {
        Self::repair_channel_for_part(part_name)
            .map_or(0.0, |ch| self.channel_damage_01(ch))
    }

    /// Repairs the subsystem corresponding to an RBR `repair.ini` part name in the Service Park.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b16f0, rbr_sse_non4gb:0x005b0dc0
    pub fn repair_part(&mut self, part_name: &str) {
        if let Some(ch) = Self::repair_channel_for_part(part_name) {
            self.repair_channel(ch);
        }
    }

    /// Repairs the subsystem corresponding to an RBR `repair.ini` node (`physics_id` first,
    /// `RBR!0x004f22b0`).
    pub fn repair_node(&mut self, physics_id: i32, part_name: &str) {
        if let Some(ch) = Self::repair_channel_for_node(physics_id, part_name) {
            self.repair_channel(ch);
        }
    }
}

fn wheel_index_from_part_name(low: &str) -> Option<usize> {
    if low.ends_with("lf") || low.ends_with("_fl") || (low.contains("front") && low.contains("left")) {
        return Some(0);
    }
    if low.ends_with("rf") || low.ends_with("_fr") || (low.contains("front") && low.contains("right")) {
        return Some(1);
    }
    if low.ends_with("lb")
        || low.ends_with("_rl")
        || low.ends_with("_lr")
        || ((low.contains("rear") || low.contains("back")) && low.contains("left"))
    {
        return Some(2);
    }
    if low.ends_with("rb")
        || low.ends_with("_rr")
        || ((low.contains("rear") || low.contains("back")) && low.contains("right"))
    {
        return Some(3);
    }
    None
}

/// Gearbox clutch-bite & rev-match engagement physics mode (`RBRControls.dll!0x1002f200..0x1002f80c`).
///
/// [`Self::Normal`] (the default) executes the 100% bit-identical Stage A retail/NGP path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ClutchBiteMode {
    /// Stage A retail/NGP behavior — direct H-shifter gates engage without blocking on clutch bite.
    #[default]
    Normal,
    /// Synchro H-pattern: upshift `[0.90, 1.05]` (`throttle <= 0.50`), downshift `[0.98, 1.25]`,
    /// 4 ms sync commit, immediate grinding on miss-shift.
    Synchro,
    /// Dogbox H-pattern: upshift `[0.60, 1.60]` (`throttle <= 0.50`), downshift `[0.80, 1.80]`,
    /// 0 ms commit, 10 ms grace before grinding on miss-shift.
    Dogbox,
}

/// Computes exact `RBRControls.dll!0x1002f483` gear-grinding pitch multiplier from RPM mismatch.
#[inline]
#[must_use]
pub fn compute_gear_grind_pitch(diff_rpm: f32) -> f32 {
    if !diff_rpm.is_finite() || diff_rpm <= 200.0 {
        0.0
    } else {
        0.65 + 1.2 * ((diff_rpm - 200.0) / 1500.0).tanh()
    }
}

/// Specific gas constant for dry air (`[0x438f8000] = 287.0 J/(kg·K)`).
pub const GAS_R_AIR: f32 = 287.0;
/// Retail intake & exhaust gas chamber volume (`0x3cf5c28f = 0.03 m³`, `0x0050c188`).
pub const GAS_CHAMBER_VOLUME_M3: f32 = 0.03;
/// Retail initial chamber pressure ratio (`0x3f8b5f46 = 1.08884501`, `NGP!0x1004b3f4`).
pub const GAS_INIT_PRESSURE_MULT: f32 = 1.088_845;
/// Polytropic approximation constant `A = 9/7` (`0x00740264 = 0x3fa49249`).
const GAS_POLY_A: f32 = 1.285_714_3;
/// Polytropic approximation constant `B = 2/7` (`0x00740268 = 0x3e924925`).
const GAS_POLY_B: f32 = 0.285_714_3;
/// Minimum chamber mass/temp/pressure floor on depletion (`0x00795e8c = 1e-5`).
const GAS_MIN_EPS: f32 = 1e-5;
/// Enthalpy proxy multiplier `h(T) = 100_000 * T` (`0x0073c9f4`, `0x0052e590`).
const GAS_ENTHALPY_SCALE: f32 = 100_000.0;
/// Retail turbocharger rotor angular velocity cap (`0x46a39fe7 = 20,943.9512 rad/s = 200,000 RPM`).
pub const TURBO_OMEGA_MAX_RAD_S: f32 = 20_943.951;
/// Retail compressor map speed top (`140,000 RPM = 14,660.7666 rad/s`) used for normalized `turbo_spool`.
const TURBO_MAP_TOP_RAD_S: f32 = 14_660.767;
/// Retail compressor map mass-flow scale (`0x3cb95d4e = 0.022627499`, `0x00515f11`).
const TURBO_COMP_MAP_SCALE: f32 = 0.022_627_5;
/// Retail turbine map mass-flow scale (`0x3df5c28f = 0.12`, `0x005171a1`).
const TURBO_TURB_MAP_SCALE: f32 = 0.12;
/// Retail pressurized coolant specific heat (`4180 J/(kg·K)`, `0x00517b2a`).
pub const COOLANT_CP_J_KG_K: f32 = 4_180.0;
/// Retail pressurized coolant boiling point (`0x43ce8000 = 413.0 K = 139.85 °C`, `0x00517b52`, `0x0052e400`).
pub const COOLANT_BOIL_TEMP_K: f32 = 413.0;
/// Retail pressurized coolant latent heat of vaporization (`0x4a189680 = 2.5e6 J/kg`, `0x00517b38`, `0x0052e400`).
pub const COOLANT_LATENT_HEAT_J_KG: f32 = 2_500_000.0;
/// Retail engine block specific heat (`0x43e10000 = 450.0 J/(kg·K)`, `0x00517b62`).
pub const ENGINE_BLOCK_CP_J_KG_K: f32 = 450.0;
/// NGP 7.5 fuel energy scale multiplied by `DissipatedHeatFraction_NGP` (`NGP!0x10185ac8`, `0x005185ae`).
pub const NGP_COMBUSTION_LHV_J_KG: f32 = 26_433_122.0;

/// NGP 17-knot uniform throttle pressure-drop LUT over `[0.0, 2.0]` (`NGP!0x1004b1b1..0x1004b251`).
const NGP_THROTTLE_PRESSURE_DROP_LUT: [f32; 17] = [
    0.0001, 0.005, 0.015, 0.05, 0.1, 0.2, 0.35, 0.55, 0.7, 0.8, 0.875, 0.925, 0.95, 0.97, 0.985,
    0.995, 1.0,
];

/// Retail 10×7 compressor map speed lines (`rbr_sse_non4gb:0x00515f11..0x00517000`, `rad/s`).
const COMP_MAP_SPEEDS: [f32; 10] = [
    0.0,
    2_617.994,
    5_235.988,
    7_853.982,
    10_471.976,
    11_519.174,
    12_356.932,
    13_089.97,
    13_823.008,
    14_660.767,
];

/// Retail 10×7 compressor map `(PR, mdot_raw, eff)` entries (`PR` descending; `j == 0` is surge line).
const COMP_MAP_TABLE: [[(f32, f32, f32); 7]; 10] = [
    [(1.00, 0.0, 0.50), (0.98, 1.6, 0.50), (0.96, 2.5, 0.50), (0.93, 3.3, 0.50), (0.90, 4.0, 0.50), (0.70, 7.4, 0.50), (0.00, 10.0, 0.50)],
    [(1.16, 0.8, 0.60), (1.14, 2.3, 0.68), (1.10, 3.3, 0.74), (1.05, 4.5, 0.68), (1.00, 5.3, 0.50), (0.76, 8.0, 0.50), (0.00, 10.0, 0.50)],
    [(1.28, 1.2, 0.65), (1.26, 3.0, 0.70), (1.23, 4.2, 0.76), (1.15, 5.5, 0.70), (1.09, 6.5, 0.50), (0.83, 8.4, 0.50), (0.00, 10.0, 0.50)],
    [(1.48, 1.7, 0.68), (1.45, 3.6, 0.70), (1.39, 5.3, 0.76), (1.28, 7.0, 0.70), (1.19, 7.9, 0.50), (0.92, 9.1, 0.50), (0.00, 10.0, 0.50)],
    [(1.65, 2.0, 0.68), (1.64, 4.3, 0.70), (1.57, 6.3, 0.75), (1.41, 8.1, 0.70), (1.30, 9.0, 0.50), (1.10, 9.7, 0.50), (0.00, 10.0, 0.50)],
    [(1.85, 2.3, 0.67), (1.83, 5.1, 0.70), (1.71, 7.1, 0.75), (1.53, 8.7, 0.70), (1.40, 9.3, 0.50), (1.20, 9.9, 0.50), (0.00, 10.0, 0.50)],
    [(2.03, 2.7, 0.67), (2.02, 5.9, 0.69), (1.92, 8.0, 0.74), (1.73, 9.3, 0.69), (1.58, 9.8, 0.50), (1.25, 9.95, 0.50), (0.00, 10.0, 0.50)],
    [(2.23, 3.5, 0.66), (2.20, 6.7, 0.67), (2.08, 8.3, 0.73), (1.85, 9.7, 0.65), (1.65, 9.9, 0.50), (1.35, 9.95, 0.50), (0.00, 10.0, 0.50)],
    [(2.41, 4.5, 0.62), (2.38, 7.6, 0.64), (2.29, 8.8, 0.72), (2.08, 9.8, 0.62), (1.70, 9.94, 0.50), (1.45, 9.97, 0.50), (0.00, 10.0, 0.50)],
    [(2.85, 8.6, 0.50), (2.83, 8.8, 0.55), (2.80, 9.2, 0.60), (2.39, 9.9, 0.55), (1.80, 9.95, 0.50), (1.55, 9.98, 0.50), (0.00, 10.0, 0.50)],
];

/// Retail 3×7 turbine map speed lines (`rbr_sse_non4gb:0x005171a1..0x005176a7`, `rad/s`).
const TURB_MAP_SPEEDS: [f32; 3] = [0.0, 4_822.345, 15_707.964];

/// Retail 3×7 turbine map `(PR, mdot_raw, eff)` entries (`PR` ascending).
const TURB_MAP_TABLE: [[(f32, f32, f32); 7]; 3] = [
    [(1.00, 0.0, 0.70), (1.05, 0.30, 0.70), (1.30, 0.60, 0.70), (1.85, 0.75, 0.70), (2.65, 0.90, 0.70), (3.70, 0.98, 0.70), (5.00, 1.00, 0.70)],
    [(1.30, 0.0, 0.70), (1.35, 0.30, 0.70), (1.60, 0.60, 0.70), (2.15, 0.75, 0.70), (2.95, 0.90, 0.70), (4.05, 0.98, 0.70), (5.00, 1.00, 0.70)],
    [(1.50, 0.0, 0.70), (1.55, 0.30, 0.70), (1.80, 0.60, 0.70), (2.35, 0.75, 0.70), (3.15, 0.90, 0.70), (4.25, 0.98, 0.70), (5.00, 1.00, 0.70)],
];

/// Retail 16-byte ideal-gas adiabatic chamber (`CEngine::CState + 0x60` intake, `+0x70` exhaust;
/// `rbr_sse_non4gb:0x0052e4c0..0x0052e8e2`).
///
/// Provenance: rbr_sse_non4gb:0x0052e4c0, rbr_sse_non4gb:0x0052e4f0, rbr_sse_non4gb:0x0052e530,
/// rbr_sse_non4gb:0x0052e560, rbr_sse_non4gb:0x0052e590, rbr_sse_non4gb:0x0052e5a0,
/// rbr_sse_non4gb:0x0052e5c0, rbr_sse_non4gb:0x0052e5e0, rbr_sse_non4gb:0x0052e630,
/// rbr_sse_non4gb:0x0052e6d0, rbr_sse_non4gb:0x0052e760, ngp_dll:0x100601c0, ngp_dll:0x100602b0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasChamber {
    pub mass: f32,
    pub temp: f32,
    pub pressure: f32,
    pub volume: f32,
}

impl GasChamber {
    /// Initializes a `0.03 m³` gas chamber at `293.15 K` and `p_amb * 1.08884501`
    /// (`rbr_sse_non4gb:0x0050c188..0x0050c1f2` + `NGP!0x1004b3f4..0x1004b439`).
    #[must_use]
    pub fn new_ambient(p_amb_pa: f32) -> Self {
        let p_amb = if p_amb_pa.is_finite() && p_amb_pa > 1_000.0 {
            p_amb_pa
        } else {
            101_300.0
        };
        let mut g = Self {
            mass: 0.0,
            temp: 293.15,
            pressure: p_amb * GAS_INIT_PRESSURE_MULT,
            volume: GAS_CHAMBER_VOLUME_M3,
        };
        g.compute_mass(GAS_R_AIR);
        g
    }

    /// `rbr_sse_non4gb:0x0052e4c0`: `V = (T / P) * m * R`.
    #[inline]
    pub fn compute_volume(&mut self, r: f32) {
        if self.pressure != 0.0 {
            self.volume = (self.temp / self.pressure) * self.mass * r;
        }
    }

    /// `rbr_sse_non4gb:0x0052e4f0`: `m = (P * V) / (R * T)`.
    #[inline]
    pub fn compute_mass(&mut self, r: f32) {
        if self.temp != 0.0 {
            self.mass = (self.pressure * self.volume) / (r * self.temp);
        }
    }

    /// `rbr_sse_non4gb:0x0052e530`: `T = (V * P) / (m * R)`.
    #[inline]
    pub fn compute_temp(&mut self, r: f32) {
        if self.mass != 0.0 {
            self.temp = (self.volume * self.pressure) / (self.mass * r);
        }
    }

    /// `rbr_sse_non4gb:0x0052e560`: `P = (T / V) * m * R`.
    #[inline]
    pub fn compute_pressure(&mut self, r: f32) {
        if self.mass != 0.0 && self.volume != 0.0 {
            self.pressure = (self.temp / self.volume) * self.mass * r;
        }
    }

    /// `rbr_sse_non4gb:0x0052e630`: merges an incoming gas parcel adiabatically into this fixed-volume chamber.
    pub fn add_adiabatic(&mut self, add: GasChamber, r: f32) {
        let m_new = self.mass + add.mass;
        if !m_new.is_finite() || m_new <= GAS_MIN_EPS || self.volume <= 0.0 {
            return;
        }
        let v_tot = self.volume + add.volume;
        if !v_tot.is_finite() || v_tot <= 0.0 {
            return;
        }
        let t_mix = (self.mass * self.temp + add.mass * add.temp) / m_new;
        let p_mix = (t_mix / v_tot) * m_new * r;
        let vr = v_tot / self.volume;
        let p_new = p_mix * fast_pow_1_5(vr);
        let t_new = (self.volume * p_new) / (m_new * r);
        if p_new.is_finite() && t_new.is_finite() {
            self.mass = m_new;
            self.temp = t_new;
            self.pressure = p_new;
        }
    }

    /// `rbr_sse_non4gb:0x0052e6d0`: adiabatically removes `dm` kg of gas from this chamber.
    pub fn remove_adiabatic(&mut self, dm: f32, r: f32) {
        if !dm.is_finite() || dm <= 0.0 {
            return;
        }
        if self.mass > dm {
            let m_new = self.mass - dm;
            let alpha = 1.0 / (self.mass / m_new);
            let p_new = self.pressure * fast_pow_1_5(alpha);
            let t_new = (self.volume * p_new) / (m_new * r);
            if p_new.is_finite() && t_new.is_finite() {
                self.mass = m_new;
                self.temp = t_new;
                self.pressure = p_new;
            }
        } else {
            self.mass = GAS_MIN_EPS;
            self.temp = GAS_MIN_EPS;
            self.pressure = GAS_MIN_EPS;
        }
    }

    /// `rbr_sse_non4gb:0x0052e760` + `NGP!0x100602b0 -> 0x100601c0`: adiabatically discharges
    /// up to `dm_req` kg against external pressure `p_ext` (live ISA `P_amb`), returning actual
    /// mass discharged (kg).
    pub fn discharge_step(&mut self, dm_req: f32, p_ext: f32, r: f32) -> f32 {
        if !dm_req.is_finite() || dm_req <= 0.0 || !p_ext.is_finite() || p_ext <= 0.0 {
            return 0.0;
        }
        if self.pressure <= p_ext {
            return 0.0;
        }
        let ratio = self.pressure / p_ext;
        let inv = 1.0 / ratio;
        let f = 1.0 / (inv * (GAS_POLY_A - GAS_POLY_B * inv));
        let dm_max = (1.0 - 1.0 / f) * self.mass;
        if dm_max > dm_req {
            self.remove_adiabatic(dm_req, r);
            dm_req
        } else if dm_max > 0.0 {
            self.remove_adiabatic(dm_max, r);
            dm_max
        } else {
            0.0
        }
    }
}

/// `rbr_sse_non4gb:0x0052e590`: specific enthalpy proxy `100_000.0 * T`.
#[inline]
#[must_use]
pub fn gas_enthalpy_proxy(temp_k: f32) -> f32 {
    GAS_ENTHALPY_SCALE * temp_k
}

/// `rbr_sse_non4gb:0x0052e5a0`: `x^0.25` approximation for `x^((γ-1)/γ)`.
#[inline]
#[must_use]
pub fn fast_pow_quarter(x: f32) -> f32 {
    if x <= 0.0 || !x.is_finite() {
        0.0
    } else {
        x.sqrt().sqrt()
    }
}

/// `rbr_sse_non4gb:0x0052e5c0`: `x^1.5` approximation for `x^γ` (`(x * x) / sqrt(x)`).
#[inline]
#[must_use]
pub fn fast_pow_1_5(x: f32) -> f32 {
    if x <= 0.0 || !x.is_finite() {
        0.0
    } else {
        (x * x) / x.sqrt()
    }
}

/// `rbr_sse_non4gb:0x0052e5e0`: rational `r^(5/7)` approximation for `r^(1/γ)` (`γ = 1.4`).
#[inline]
#[must_use]
pub fn fast_pow_5_7(r: f32) -> f32 {
    if r <= 0.0 || !r.is_finite() {
        0.0
    } else if r < 1.0 {
        r * (GAS_POLY_A - GAS_POLY_B * r)
    } else {
        let inv = 1.0 / r;
        1.0 / (inv * (GAS_POLY_A - GAS_POLY_B * inv))
    }
}

/// `rbr_sse_non4gb:0x0050d7a0`: evaluates a 16-knot `(x, y)` piecewise-linear LUT, clamping flat
/// at both endpoints.
///
/// Provenance: rbr_sse_non4gb:0x0050d7a0
#[must_use]
pub fn eval_lut16(lut: &[(f32, f32); 16], x: f32) -> f32 {
    if !x.is_finite() || x <= lut[0].0 {
        return lut[0].1;
    }
    for i in 1..16 {
        let (x1, y1) = lut[i];
        if x <= x1 {
            let (x0, y0) = lut[i - 1];
            let span = x1 - x0;
            if span.abs() <= 1.0e-9 {
                return y1;
            }
            let t = ((x - x0) / span).clamp(0.0, 1.0);
            return y0 + (y1 - y0) * t;
        }
    }
    lut[15].1
}

/// `rbr_sse_non4gb:0x0050d580`: evaluates a uniform-grid LUT over `[x_min, x_max]` with flat clamps.
///
/// Provenance: rbr_sse_non4gb:0x0050d580
#[must_use]
pub fn eval_uniform_lut(lut: &[f32], x: f32, x_min: f32, x_max: f32) -> f32 {
    if lut.is_empty() {
        return 0.0;
    }
    if lut.len() == 1 || !x.is_finite() || x <= x_min {
        return lut[0];
    }
    if x >= x_max {
        return lut[lut.len() - 1];
    }
    let span = (x_max - x_min).max(1.0e-9);
    let pos = ((x - x_min) / span) * ((lut.len() - 1) as f32);
    let idx = (pos.floor() as usize).min(lut.len() - 2);
    let frac = (pos - idx as f32).clamp(0.0, 1.0);
    lut[idx] + (lut[idx + 1] - lut[idx]) * frac
}

/// `rbr_sse_non4gb:0x0050d220`: finds bracketing speed lines `(lo, hi, w_lo, w_hi)` for `omega_t`.
///
/// Provenance: rbr_sse_non4gb:0x0050d220
#[must_use]
pub fn turbo_map_speed_bracket(speeds: &[f32], omega_t: f32) -> (usize, usize, f32, f32) {
    let n = speeds.len();
    debug_assert!(n >= 2);
    let mut hi = n - 1;
    for (i, &s) in speeds.iter().enumerate().skip(1) {
        if s >= omega_t {
            hi = i;
            break;
        }
    }
    let lo = hi - 1;
    let span = (speeds[hi] - speeds[lo]).max(1.0e-6);
    let w_hi = ((omega_t - speeds[lo]) / span).clamp(0.0, 1.0);
    let w_lo = 1.0 - w_hi;
    (lo, hi, w_lo, w_hi)
}

/// `rbr_sse_non4gb:0x0050ced0`: evaluates the 10×7 retail compressor map, returning
/// `(mdot_kg_s, efficiency, surge)`.
///
/// Provenance: rbr_sse_non4gb:0x0050ced0, rbr_sse_non4gb:0x0050d220
#[must_use]
pub fn eval_compressor_map(omega_t: f32, pr_c: f32, comp_coeff: f32) -> (f32, f32, bool) {
    let (lo, hi, w_lo, w_hi) = turbo_map_speed_bracket(&COMP_MAP_SPEEDS, omega_t.max(0.0));
    let scale = TURBO_COMP_MAP_SCALE * comp_coeff.max(0.0);
    let pts_lo = &COMP_MAP_TABLE[lo];
    let pts_hi = &COMP_MAP_TABLE[hi];

    let pr0 = w_hi * pts_hi[0].0 + w_lo * pts_lo[0].0;
    if pr_c >= pr0 {
        let m0 = (w_hi * pts_hi[0].1 + w_lo * pts_lo[0].1) * scale;
        let e0 = w_hi * pts_hi[0].2 + w_lo * pts_lo[0].2;
        return (m0, e0.max(0.1), true);
    }

    let mut prev_pr = pr0;
    for j in 1..7 {
        let cur_pr = w_hi * pts_hi[j].0 + w_lo * pts_lo[j].0;
        if pr_c >= cur_pr || j == 6 {
            let denom = cur_pr - prev_pr;
            let t_prev = if denom.abs() > 1.0e-7 {
                (1.0 - (pr_c - prev_pr) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let t_cur = 1.0 - t_prev;
            let m_prev = w_hi * pts_hi[j - 1].1 + w_lo * pts_lo[j - 1].1;
            let m_cur = w_hi * pts_hi[j].1 + w_lo * pts_lo[j].1;
            let e_prev = w_hi * pts_hi[j - 1].2 + w_lo * pts_lo[j - 1].2;
            let e_cur = w_hi * pts_hi[j].2 + w_lo * pts_lo[j].2;
            let mdot = (t_prev * m_prev + t_cur * m_cur) * scale;
            let eff = (t_prev * e_prev + t_cur * e_cur).max(0.1);
            return (mdot, eff, false);
        }
        prev_pr = cur_pr;
    }
    let m_last = (w_hi * pts_hi[6].1 + w_lo * pts_lo[6].1) * scale;
    let e_last = (w_hi * pts_hi[6].2 + w_lo * pts_lo[6].2).max(0.1);
    (m_last, e_last, false)
}

/// `rbr_sse_non4gb:0x0050d090`: evaluates the 3×7 retail turbine map, returning `(mdot_kg_s, efficiency)`.
///
/// Provenance: rbr_sse_non4gb:0x0050d090, rbr_sse_non4gb:0x0050d220
#[must_use]
pub fn eval_turbine_map(omega_t: f32, pr_t: f32, turb_coeff: f32) -> (f32, f32) {
    let (lo, hi, w_lo, w_hi) = turbo_map_speed_bracket(&TURB_MAP_SPEEDS, omega_t.max(0.0));
    let scale = TURBO_TURB_MAP_SCALE * turb_coeff.max(0.0);
    let pts_lo = &TURB_MAP_TABLE[lo];
    let pts_hi = &TURB_MAP_TABLE[hi];

    let pr0 = w_hi * pts_hi[0].0 + w_lo * pts_lo[0].0;
    if pr_t <= pr0 {
        return (0.0, 0.5);
    }

    let mut prev_pr = pr0;
    for j in 1..7 {
        let cur_pr = w_hi * pts_hi[j].0 + w_lo * pts_lo[j].0;
        if pr_t <= cur_pr || j == 6 {
            let denom = cur_pr - prev_pr;
            let t_prev = if denom.abs() > 1.0e-7 {
                (1.0 - (pr_t - prev_pr) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let t_cur = 1.0 - t_prev;
            let m_prev = w_hi * pts_hi[j - 1].1 + w_lo * pts_lo[j - 1].1;
            let m_cur = w_hi * pts_hi[j].1 + w_lo * pts_lo[j].1;
            let e_prev = w_hi * pts_hi[j - 1].2 + w_lo * pts_lo[j - 1].2;
            let e_cur = w_hi * pts_hi[j].2 + w_lo * pts_lo[j].2;
            let mdot = (t_prev * m_prev + t_cur * m_cur) * scale;
            let eff = (t_prev * e_prev + t_cur * e_cur).max(0.1);
            return (mdot, eff);
        }
        prev_pr = cur_pr;
    }
    let m_last = (w_hi * pts_hi[6].1 + w_lo * pts_lo[6].1) * scale;
    let e_last = (w_hi * pts_hi[6].2 + w_lo * pts_lo[6].2).max(0.1);
    (m_last, e_last)
}

/// `rbr_sse_non4gb:0x0050ebb0`: butterfly throttle plate opening `1 - cos((idle + (1-idle)*t_norm) * π/2)`.
///
/// Provenance: rbr_sse_non4gb:0x0050ebb0
#[inline]
#[must_use]
pub fn engine_throttle_opening(throttle: f32, idle_thr: f32) -> f32 {
    let idle = idle_thr.clamp(0.01, 0.50);
    let t_norm = ((throttle - idle) / (1.0 - idle).max(1.0e-4)).clamp(0.0, 1.0);
    let angle = (idle + (1.0 - idle) * t_norm) * std::f32::consts::FRAC_PI_2;
    (1.0 - angle.cos()).clamp(0.0, 1.0)
}

/// `rbr_sse_non4gb:0x0050e370`: advances 4-stroke crank angle modulo `4π` (`12.566371 rad`) and
/// updates `crank_bin = floor(crank_rad * 256 / 4π) & 0xff`, returning any complete `4π` cycles
/// elapsed during large timesteps.
///
/// Provenance: rbr_sse_non4gb:0x0050e370
pub fn advance_crank_angle(
    crank_rad: &mut f32,
    crank_bin: &mut u8,
    omega_raw: f32,
    dt: f32,
) -> u32 {
    const FOUR_PI: f32 = 2.0 * std::f32::consts::TAU;
    const BINS_PER_RAD: f32 = 256.0 / FOUR_PI;
    if !omega_raw.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return 0;
    }
    let d_theta = omega_raw * dt;
    let full_cycles = if d_theta >= FOUR_PI {
        (d_theta / FOUR_PI).floor().min(16.0) as u32
    } else {
        0
    };
    let next = (*crank_rad + d_theta).rem_euclid(FOUR_PI);
    *crank_rad = if next.is_finite() { next } else { 0.0 };
    *crank_bin = ((*crank_rad * BINS_PER_RAD).floor() as i32 & 0xff) as u8;
    full_cycles
}

/// `rbr_sse_non4gb:0x0052e460`: exact mass-weighted two-parcel coolant fluid mixer.
///
/// Provenance: rbr_sse_non4gb:0x0052e460
#[inline]
pub fn coolant_fluid_mix(src_m: f32, src_t: f32, dst_m: &mut f32, dst_t: &mut f32) {
    let m_tot = src_m + *dst_m;
    if m_tot > 1.0e-6 {
        *dst_t = (src_m * src_t + *dst_m * *dst_t) / m_tot;
    } else if src_m > *dst_m {
        *dst_t = src_t;
    }
    *dst_m = m_tot;
}

/// `rbr_sse_non4gb:0x0052e400`: retail pressurized coolant boil-off at `413.0 K` (`139.85 °C`)
/// with `c_p = 4180 J/(kg·K)` and `L_vap = 2,500,000 J/kg`.
///
/// Returns mass boiled away (kg). Only clamps while liquid remains (`*m > 0.0`) so dry-jacket
/// passive cooling trajectories (`D2-R3-1`) remain unobstructed.
///
/// Provenance: rbr_sse_non4gb:0x0052e400
#[inline]
pub fn coolant_boiloff(m: &mut f32, t: &mut f32) -> f32 {
    if *m > 0.0 && *t > COOLANT_BOIL_TEMP_K {
        let dm = (*t - COOLANT_BOIL_TEMP_K) * COOLANT_CP_J_KG_K * *m / COOLANT_LATENT_HEAT_J_KG;
        let rem = *m - dm;
        *t = COOLANT_BOIL_TEMP_K;
        if rem < 0.0 {
            let lost = *m;
            *m = 0.0;
            return lost;
        }
        *m = rem;
        return dm;
    }
    0.0
}

/// Persistent per-vehicle powertrain, turbo, shift actuator, brake thermal, and cooling state.
#[derive(Debug, Clone, Copy)]
pub struct PowertrainState {
    pub engine_omega: f32,
    /// Normalized turbocharger rotor spool in `[0.0, 1.0]` (`0.0` for NA).
    pub turbo_spool: f32,
    /// Turbocharger shaft speed (RPM, `0..200_000`).
    pub turbo_rpm: f32,
    /// Intake manifold gauge boost pressure above ambient (bar; `0.0` for NA).
    pub boost_bar: f32,
    /// Adiabatic intake plenum gas chamber (`CEngine::CState + 0x60`, `0.03 m³`).
    pub intake_chamber: GasChamber,
    /// Adiabatic pre-turbine exhaust plenum gas chamber (`CEngine::CState + 0x70`, `0.03 m³`).
    pub exhaust_chamber: GasChamber,
    /// Turbocharger shaft angular velocity (`[state+0x5c]`, rad/s, `0..20943.9512`).
    pub turbo_omega: f32,
    /// Smoothed compressor mass flow (`[state+0x1f0]`, kg/s).
    pub turbo_comp_flow_smooth: f32,
    /// Previous-tick turbine mass flow (`[state+0x200]`, kg/s).
    pub turbo_turb_flow_prev: f32,
    /// Instantaneous blow-off valve discharge mass flow (`[state+0x48]`, kg/s).
    pub turbo_bov_flow: f32,
    /// `true` when the compressor operating point is on/above the surge line (`0x0050ced0`).
    pub turbo_surge: bool,
    /// Post-throttle intake manifold pressure (`[state+0x1d8]`, Pa; sensed by BOV).
    pub intake_manifold_pressure_pa: f32,
    /// 4-stroke crank angle modulo `4π` (`0x0050e370`, rad).
    crank_angle_rad: f32,
    /// Quantized 4-stroke crank bin (`0..255` over `4π`, `0x0050e370`).
    crank_bin: u8,
    /// Previous crank bin per cylinder (`phase = [0, 64, 128, 192]`).
    cyl_prev_bin: [u8; 4],
    /// Inducted air charge mass per cylinder (kg, initialized to `0.01`, `0x0050c018`).
    pub cyl_charge_mass_kg: [f32; 4],
    /// Per-cylinder intake charge pressure (`[cyl+0x24]`, Pa; feeds next exhaust pulse & gasket wear).
    pub cyl_intake_pressure_pa: [f32; 4],
    /// Exponentially smoothed engine angular velocity (`0.3 * raw + 0.7 * prev`, `0x00518e20`).
    pub omega_smooth: f32,
    /// Monotonic engine step counter (`[state+0x234]`).
    engine_step_tick: u32,
    /// Remaining live radiator liquid coolant mass (kg; leaks when `radiator_damage > 0`, `0x00518610`).
    pub radiator_coolant_mass_kg: f32,
    /// Accumulated per-cylinder combustion heat awaiting cooling step (`[state+0x238]`, J).
    pub combustion_heat_accum_j: f32,
    /// Instantaneous punctured-radiator coolant leak rate (`[state+0x40]`, kg/s).
    pub radiator_leak_rate_kg_s: f32,
    /// Clutch slip direction (`-1`, `0` locked, `+1`; `NGP!0x100473b0`).
    pub clutch_slip_dir: i8,
    /// Current effective clutch engagement in `[0.0, 1.0]`.
    pub clutch_engagement: f32,
    /// Active gearbox index (`0 = R`, `1 = N`, `2 = 1st`, ...).
    pub current_gear: usize,
    /// Requested target gear during an in-progress actuator shift (`RBR!0x00508570`).
    pub target_gear: usize,
    /// Elapsed time inside current shift actuator transition (s).
    pub shift_timer_s: f32,
    /// Whether the dog-ring sleeve is currently engaged (`+0x55c` in `0x00508570`).
    pub gear_engaged: bool,
    /// Latched when gearbox torque overload popped the car to Neutral (`[state+0x578]`,
    /// `RBR!0x00509120`, live under `NGP!0x100473b0 -> 0x10047900 -> 0x00509120`).
    pub gear_popped_out: bool,
    /// Retail `[CDrive+0x1b4]` dog-ring rattle angular-velocity mismatch (`|engine_omega - shaft_omega|`,
    /// rad/s) emitted during torque-overload gear pop-out (`RBR!0x00508686..0x00508750` -> `0x004ae510`).
    pub gear_popout_rattle_rads: f32,
    /// Remaining ignition torque-cut duration (s; armed from `ShiftLatency_NGP`, default `0.05 s`,
    /// `NGP!0x1005d12a..0x1005d149`, `0x100f6f70..0x100f7066`, `RBR!0x00537288`; `A2-O3-6`).
    pub torque_cut_timer_s: f32,
    /// Per-car `ShiftLatency_NGP` torque-cut duration (s; default `0.05 s`, `NGP!0x1005d12a`).
    pub shift_latency_s: f32,
    /// Per-wheel brake rotor friction-surface temperature (Kelvin).
    pub brake_surf_temp_k: [f32; 4],
    /// Per-wheel brake rotor bulk core temperature (Kelvin).
    pub brake_core_temp_k: [f32; 4],
    /// Per-wheel cumulative brake wear (`0.0 .. brake_fade.wear_limit`).
    pub brake_wear: [f32; 4],
    /// Per-wheel live brake pad friction coefficient after temperature + wear + velocity fade.
    pub brake_cof_live: [f32; 4],
    /// Engine block temperature, engine-jacket coolant temperature, and radiator coolant temperature (K).
    pub engine_temp_k: f32,
    pub engine_coolant_temp_k: f32,
    pub radiator_coolant_temp_k: f32,
    /// Remaining live engine-jacket coolant mass (kg; boils dry above `393.15 K` per
    /// `RBR!0x0052e400` / `0x005188a9..0x00518906` so block temp climbs into `500–600 K` after
    /// radiator destruction — `D2-R2-1`).
    pub engine_coolant_mass_kg: f32,
    /// Live engine oil gallery pressure (Pa) and oil-starvation / high-temp friction drag (N·m).
    pub oil_pressure_pa: f32,
    pub oil_friction_torque_nm: f32,
    /// Rate-limited auto-clutch pedal state (`0.0..=1.0`, `RBR!0x005375b0` `ClutchHelpDecrement_NGP`).
    pub auto_clutch_pedal: f32,
    /// Live VCU active differential lock torques (N·m).
    pub center_diff_lock_nm: f32,
    pub front_diff_lock_nm: f32,
    pub rear_diff_lock_nm: f32,
    /// Live clutch friction-disc temperature (Kelvin; `> 473 K` causes thermal slip fade & wear).
    pub clutch_temp_k: f32,
    /// Transient thermal clutch fade fraction in `[0.0, 0.55]` (`0.0` cool -> `0.55` overheated).
    pub clutch_thermal_fade: f32,
    /// Deep-water air-intake ingestion accumulation in `[0.0, 1.0]` (`>= 0.45` sputters, `>= 1.0` hydrolocks).
    pub water_intake_load: f32,
    /// Set `true` for the frame when an unclutched manual shift crunches the gearbox.
    pub last_shift_crunched: bool,
    /// Currently held rejected direct gear gate (prevents charging crunch every tick while held).
    pub last_rejected_gear: Option<usize>,
    /// Physical H-shifter gate observed on the most recent `step_powertrain` tick (`None` when
    /// released or sequential-only). Owned exclusively by physical-gate admission/ticks and resets.
    pub held_direct_gear: Option<usize>,
    /// Set when a queued `select_gear(0)` / `shift_down()` call charges Reverse lockout wear before
    /// the next physics tick so same-tick held `direct_gear = Some(0)` arbitration does not
    /// double-charge wear. Cleared at the end of every `step_powertrain` tick and on reset.
    pub queued_reverse_rejected_pending_tick: bool,
    /// True when the currently pending Reverse shift (`target_gear == 0`) originated from an
    /// already-charged Reverse hold so releasing the physical gate at `<= 3.0 m/s` and crossing
    /// `> 3.0 m/s` on a later tick without any new Reverse request does not double-charge wear.
    pub pending_reverse_wear_charged: bool,
    /// True once the active in-flight shift has already incurred an unclutched crunch charge.
    pub shift_crunch_charged: bool,
    /// Consecutive NGP-720Hz-equivalent steps with engine omega below stall threshold (`NGP!0x1004b9d0` 107-sample ring).
    pub low_rpm_steps: u32,
    /// Continuous `dt`-normalized `720 Hz` stall ring accumulator (`107 / 720 = 0.148611 s`, `A2-O1-5`).
    pub low_rpm_steps_f: f32,
    pub stalled: bool,
    pub starter_active: bool,
    /// Continuous ignition-starter hold duration (s) for NGP's `0.5..=2.5 s` crank window (`NGP!0x100457ab`).
    pub starter_hold_s: f32,
    /// Previous-substep per-wheel longitudinal ground reaction torque magnitudes (`|F_long * R|`, N·m)
    /// used by `DiffType::Mechanical` (`NGP.dll!0x10048e00` `0x90(%esp)`). `None` falls back to
    /// the analytical equal-grip half-axle limit `0.5 * |T_axle| * (TBR - 1) / (TBR + 1)`.
    pub last_wheel_reaction_torque_nm: Option<[f32; 4]>,
    /// Active H-shifter clutch-bite engagement model (defaults to `Normal` for Stage A parity).
    pub clutch_bite_mode: ClutchBiteMode,
    /// Clutch pedal threshold in `[0.05, 0.95]` (`clutch > threshold` engages without rev-match).
    pub clutch_bite_threshold: f32,
    /// `true` while an unclutched/unmatched H-shifter gate is actively rejected & grinding.
    pub gear_grinding: bool,
    /// Live gear-grinding intensity in `[0.0, 1.0]` (`0.0` when not grinding).
    pub gear_grind_intensity: f32,
    /// Live gear-grinding pitch multiplier (`0.65..=1.85` when grinding, `0.0` otherwise).
    pub gear_grind_pitch: f32,
    /// Last engaged gear for NGP/RBRControls clutch-bite direction tracking (`0=R, 1=N, 2..=7`;
    /// `RBRControls.dll!0x1002f2a8` initialized to `1` Neutral).
    pub last_driven_gear: usize,
    /// Continuous rev-match/clutch-ok duration for Synchro 4 ms commit (`RBRControls.dll!0x1002f4cd`).
    sync_match_timer_s: f32,
    /// Continuous mismatch duration for Dogbox 10 ms grind grace (`RBRControls.dll!0x1002f5a7`).
    grind_grace_timer_s: f32,
    /// Pending H-shifter gate tracked by the clutch-bite state machine.
    grind_target_gear: Option<usize>,
    /// Gear index already committed by the clutch-bite gate (`RBRControls.dll!0x1002f2a8` `0x88(%esi)`)
    /// so in-flight actuator travel is not aborted by clutch lift, throttle, or the 50 ms torque cut.
    last_committed_gear: Option<usize>,
    /// Exhaust afterburn / ALS energy reservoir (`[eng+0x238]`, J; `RBR!0x0050e470`, `0x0051845e`).
    pub als_exhaust_energy_j: f32,
    /// Unburned exhaust fuel reservoir (`[eng+0x10]`; `RBR!0x0051845e`, `0x0050e520`).
    unburned_exhaust_fuel: f32,
    /// Elapsed time since unburned fuel entered exhaust (`[eng+0x14]`, s; `RBR!0x0050e520`).
    backfire_elapsed_s: f32,
    /// Next LCG roll time threshold (`[eng+0x18]`, s, incremented `+= 0.1` per roll; `RBR!0x0050e520`).
    backfire_next_roll_s: f32,
    /// Per-cylinder exhaust backfire pulse (`RBR!0x0050e520`).
    pub cyl_backfire: [bool; 4],
    /// `true` on frames where exhaust afterburn / cut-cylinder unburned fuel fired a pop.
    pub als_backfire_active: bool,
    /// Exhaust backfire audio intensity (`[eng+0x3c]`, `0.0..=1.0`, `0.0` when inactive).
    pub als_backfire_intensity: f32,
    /// Active 4-cylinder ignition mask from `RBR!0x00536ee0` (`NGP!DAT_10185abc = 25.0` RPM 2-stage cut).
    pub cyl_firing: [bool; 4],
    /// Live per-cylinder effective firing state combining rev-limiter & stochastic/damage misfire
    /// (`RBR!0x0051850b..0x00518609 -> 0x004b07e7..0x004b0825`, `A3a-O7-4`).
    pub cyl_stroke_firing: [bool; 4],
    /// Retail `CDriveState+0x578` gear/clutch topology-dirty flag (`RBR!0x00505834` init `0`,
    /// set `1` on gear engage `0x00508648` / disengage `0x005085ee` / popout `0x00509196` /
    /// clutch lock-slip transition `NGP!0x1004743c`, cleared `0` at end of drivetrain step
    /// `RBR!0x0050a443`, `A2-O7-2`).
    pub gear_sync_dirty: bool,
    /// Retail per-cylinder head-gasket survival probability (`g_cyl_surv[4]`, `RBR!0x0050d870`).
    pub cyl_gasket_survival: [f32; 4],
    /// Four-stroke cylinder firing stroke accumulator (`rpm / 120 * dt`; `RBR!0x005180d0` `0x5185fe`).
    cyl_stroke_accum: f32,
    /// Deterministic retail LCG seed (`seed * 0x2000081 - 0x19dc0be3`, `RBR!0x0050d870` / `0x00509210`).
    pub lcg_seed: u32,
    /// Retail gearbox crunch audio amplitude `sqrt(clamp(I_in * |dw| * DAT_1018546c, 0, 0.8) + 0.2)` (`0x00509210`).
    pub last_crunch_amplitude: f32,
    /// Rolling cylinder firing index (`0..4`) for backfire pulse scheduling.
    backfire_cyl_cursor: u8,
    /// Retail `SGearSettings::neutral_lock` (`CS_NEUTRALLOCK`, `+0x10`): prevents sequential
    /// shift-down from 1st into Neutral/Reverse while moving.
    pub neutral_lock: bool,
    /// Retail `SGearSettings::gear_protection` (`GEAR_PROT`, `+0x18`): rejects sequential
    /// downshifts that would over-rev the engine above `1.05 * rpm_limit`.
    pub gear_protection: bool,
}

impl PowertrainState {
    /// Initializes a warm stage-start powertrain state (`T_engine = 363.15 K`, warmed rally brakes).
    ///
    /// Initial brake temperatures match `NGP.dll!0x100452e0` (`(low + 2 * mid) / 3`).
    #[must_use]
    pub fn new(cfg: &CarPhysicsConfig) -> Self {
        let bf = &cfg.drive.brake_fade;
        let init_brake_k = ((bf.temp_low_k + 2.0 * bf.temp_mid_k) / 3.0).clamp(273.15, 1_200.0);
        let init_cof = evaluate_brake_temp_cof(bf, init_brake_k, 0.0);
        let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
        Self {
            engine_omega: idle_omega,
            turbo_spool: 0.0,
            turbo_rpm: 0.0,
            boost_bar: 0.0,
            intake_chamber: GasChamber::new_ambient(101_300.0),
            exhaust_chamber: GasChamber::new_ambient(101_300.0),
            turbo_omega: 0.0,
            turbo_comp_flow_smooth: 0.0,
            turbo_turb_flow_prev: 0.0,
            turbo_bov_flow: 0.0,
            turbo_surge: false,
            intake_manifold_pressure_pa: 101_300.0,
            crank_angle_rad: 0.0,
            crank_bin: 0,
            cyl_prev_bin: [0, 64, 128, 192],
            cyl_charge_mass_kg: [0.01; 4],
            cyl_intake_pressure_pa: [0.0; 4],
            omega_smooth: idle_omega,
            engine_step_tick: 0,
            radiator_coolant_mass_kg: cfg.engine.thermal.radiator_coolant_mass_kg.max(0.5),
            combustion_heat_accum_j: 0.0,
            radiator_leak_rate_kg_s: 0.0,
            clutch_slip_dir: 0,
            gear_sync_dirty: true,
            clutch_engagement: 1.0,
            // Retail `CDriveState::ctor` (`RBR!0x005057f8` `[ebx+0xc] = 1`, `0x00505814` `[esi+0x570] = 1`):
            // stage spawns and restarts initialize the gearbox in Neutral (`1`), allowing automatic
            // transmission (`0x005373aa`) to rev to `engage_rpm` before engaging 1st with clutch assist.
            current_gear: 1,
            target_gear: 1,
            shift_timer_s: 0.0,
            gear_engaged: true,
            gear_popped_out: false,
            gear_popout_rattle_rads: 0.0,
            torque_cut_timer_s: 0.0,
            shift_latency_s: if cfg.drive.shift_latency_s.is_finite() && cfg.drive.shift_latency_s > 0.0 {
                cfg.drive.shift_latency_s
            } else {
                0.05
            },
            brake_surf_temp_k: [init_brake_k; 4],
            brake_core_temp_k: [init_brake_k; 4],
            brake_wear: [0.0; 4],
            brake_cof_live: [init_cof; 4],
            engine_temp_k: 363.15,
            engine_coolant_temp_k: 353.15,
            radiator_coolant_temp_k: 345.15,
            engine_coolant_mass_kg: cfg.engine.thermal.engine_coolant_mass_kg.max(0.5),
            oil_pressure_pa: 350_000.0,
            oil_friction_torque_nm: 0.0,
            auto_clutch_pedal: 1.0,
            center_diff_lock_nm: 0.0,
            front_diff_lock_nm: 0.0,
            rear_diff_lock_nm: 0.0,
            clutch_temp_k: 313.15,
            clutch_thermal_fade: 0.0,
            water_intake_load: 0.0,
            last_shift_crunched: false,
            last_rejected_gear: None,
            held_direct_gear: None,
            queued_reverse_rejected_pending_tick: false,
            pending_reverse_wear_charged: false,
            shift_crunch_charged: false,
            low_rpm_steps: 0,
            low_rpm_steps_f: 0.0,
            stalled: false,
            starter_active: false,
            starter_hold_s: 0.0,
            last_wheel_reaction_torque_nm: None,
            clutch_bite_mode: ClutchBiteMode::Normal,
            clutch_bite_threshold: rbr_formats::sim_rig::DEFAULT_CLUTCH_BITE_THRESHOLD,
            gear_grinding: false,
            gear_grind_intensity: 0.0,
            gear_grind_pitch: 0.0,
            // `RBRControls.dll!0x1002f0e3` (`A2-O4-1`): `[esi+0x88]` initializes to `1` (Neutral)
            // rather than `2` so `Neutral -> 1st` evaluates as an upshift (`2 > 1`).
            last_driven_gear: 1,
            sync_match_timer_s: 0.0,
            grind_grace_timer_s: 0.0,
            grind_target_gear: None,
            last_committed_gear: None,
            als_exhaust_energy_j: 0.0,
            unburned_exhaust_fuel: 0.0,
            backfire_elapsed_s: 0.0,
            backfire_next_roll_s: 0.0,
            cyl_backfire: [false; 4],
            als_backfire_active: false,
            als_backfire_intensity: 0.0,
            cyl_firing: [true; 4],
            cyl_stroke_firing: [true; 4],
            cyl_gasket_survival: [1.0; 4],
            cyl_stroke_accum: 0.0,
            lcg_seed: 0x1234_5678,
            last_crunch_amplitude: 0.0,
            backfire_cyl_cursor: 0,
            neutral_lock: false,
            gear_protection: false,
        }
    }

    /// Clears transient clutch-bite grinding timers & state while keeping user mode/threshold config.
    pub fn reset_clutch_bite_runtime(&mut self) {
        self.gear_grinding = false;
        self.gear_grind_intensity = 0.0;
        self.gear_grind_pitch = 0.0;
        // `RBRControls.dll!0x1002f0e3` (`A2-O4-1`): preserve exact gear index (`0` Reverse / `1` Neutral / `>= 2` forward).
        self.last_driven_gear = self.current_gear;
        self.sync_match_timer_s = 0.0;
        self.grind_grace_timer_s = 0.0;
        self.grind_target_gear = None;
        self.last_committed_gear = None;
    }

    /// Clears transient exhaust-fuel, backfire cooldown, 4-stroke accumulator, and edge-triggered
    /// crunch/backfire flags on Call-for-Help (`reset_to_pose(..., false)`) so stale ALS fuel never
    /// pops at stationary idle after teleport (`D2-R2-3`).
    pub fn reset_transient_exhaust_and_stroke_state(&mut self) {
        self.intake_chamber = GasChamber::new_ambient(101_300.0);
        self.exhaust_chamber = GasChamber::new_ambient(101_300.0);
        self.turbo_omega = 0.0;
        self.turbo_spool = 0.0;
        self.turbo_rpm = 0.0;
        self.boost_bar = 0.0;
        self.turbo_comp_flow_smooth = 0.0;
        self.turbo_turb_flow_prev = 0.0;
        self.turbo_bov_flow = 0.0;
        self.turbo_surge = false;
        self.intake_manifold_pressure_pa = 101_300.0;
        self.crank_angle_rad = 0.0;
        self.crank_bin = 0;
        self.cyl_prev_bin = [0, 64, 128, 192];
        self.cyl_charge_mass_kg = [0.01; 4];
        self.cyl_intake_pressure_pa = [0.0; 4];
        self.combustion_heat_accum_j = 0.0;
        self.radiator_leak_rate_kg_s = 0.0;
        self.unburned_exhaust_fuel = 0.0;
        self.backfire_elapsed_s = 0.0;
        self.backfire_next_roll_s = 0.0;
        self.cyl_stroke_accum = 0.0;
        self.als_backfire_active = false;
        self.als_backfire_intensity = 0.0;
        self.cyl_backfire = [false; 4];
        self.cyl_firing = [true; 4];
        self.cyl_stroke_firing = [true; 4];
        self.als_exhaust_energy_j = 0.0;
        self.last_shift_crunched = false;
        self.last_crunch_amplitude = 0.0;
    }

    /// Requests a gear change via RBR's dog-box actuator + 50 ms shift ignition torque cut.
    ///
    /// Requesting `self.current_gear` while a shift to a different target is in flight cancels
    /// that pending shift cleanly (immediately if still engaged, or re-engaging `current_gear`
    /// if already disengaged).
    ///
    /// Provenance: rbr_sse_non4gb:0x00537b70, rbr_sse_non4gb:0x00508570, rbr_sse_non4gb:0x00537160
    pub fn request_shift(&mut self, target_gear: usize) {
        if target_gear != 0 {
            self.pending_reverse_wear_charged = false;
        }
        if target_gear == self.target_gear && !self.gear_popped_out {
            return;
        }
        let cut_s = if self.shift_latency_s.is_finite() && self.shift_latency_s > 0.0 {
            self.shift_latency_s
        } else {
            0.05
        };
        if target_gear == self.current_gear {
            self.target_gear = self.current_gear;
            self.shift_crunch_charged = false;
            if self.gear_popped_out {
                self.gear_popped_out = false;
                self.gear_popout_rattle_rads = 0.0;
                self.shift_timer_s = 0.0;
                self.torque_cut_timer_s = cut_s;
            } else if self.gear_engaged {
                // Exact `RBR!0x00537a80..0x00537b5f`, `0x00508570..0x00508584` (`R1-A2-1`):
                // cancelling an in-flight shift before disengagement (`target_gear != self.target_gear`)
                // still arms `[CDrive+0x64] = ShiftLatency_NGP` without clearing `torque_cut_timer_s`.
                self.shift_timer_s = 0.0;
                self.torque_cut_timer_s = cut_s;
            } else {
                // Exact `RBR!0x00537a80..0x00537b5f` (`A2-O4-3`): cancelling an in-flight
                // disengaged shift back to `current_gear` still arms `[CDrive+0x64] = ShiftLatency_NGP`.
                self.torque_cut_timer_s = cut_s;
            }
            return;
        }
        self.gear_popped_out = false;
        self.gear_popout_rattle_rads = 0.0;
        self.target_gear = target_gear;
        self.shift_timer_s = 0.0;
        self.shift_crunch_charged = false;
        // Exact `NGP!0x1005d12a..0x1005d149` & `0x100f6f70..0x100f7066` (`A2-O3-6`): arms
        // `[CDrive+0x64] = ShiftLatency_NGP` (fallback `0.05 s` if omitted / `<= 0.0`).
        self.torque_cut_timer_s = cut_s;
    }

    /// Unified gear-request admission check shared by held H-shifter (`direct_gear`) and queued
    /// sequential/direct APIs (`select_gear`, `shift_down`).
    ///
    /// Cancels an outgoing pre-disengagement shift back to the currently engaged gear without
    /// crunch, and applies unclutched H-shift mismatch crunch at most once per shift.
    /// Exact `RBR!0x00506840`/`0x00537ae3` (`A2-O7-6`): direct H-shifter and Neutral->Reverse
    /// shifts have no fabricated `> 3.0 m/s` lockout (retail `RBR!0x005370a0..0x00537108` guards
    /// only sequential `1st -> Neutral` at `2.777778 m/s` in `VehicleSim::shift_down`).
    #[allow(clippy::too_many_arguments)]
    pub fn admit_gear_request(
        &mut self,
        cfg: &CarPhysicsConfig,
        damage: &mut VehicleDamageState,
        req_raw: usize,
        car_speed_mps: f32,
        omega_driven: f32,
        clutch: f32,
        auto_clutch: bool,
        held_gate: bool,
    ) -> bool {
        let max_gear = cfg.drive.gear_ratios.len().saturating_sub(1);
        let req_gear = req_raw.min(max_gear);
        // Retail `RBR!0x0050858a..0x00508595`: broken sequential gear actuator (`+0x78 == 0`)
        // skips all gear-change commands, locking the gearbox in its current gear.
        if !damage.gear_actuator_intact {
            return false;
        }
        // Note (`A2-R3-1`): `SGearSettings::gear_protection` (`RBR!0x00536fe0..0x0053709e`) is
        // checked ONLY on sequential `ShiftDown` (`VehicleSim::shift_down`, `RBR!0x00537ab7`),
        // never on direct H-shifter `DirectGear` (`RBR!0x00537add -> 0x00506840`).
        let prev_held = self.held_direct_gear;
        if held_gate {
            self.held_direct_gear = Some(req_gear);
            if req_gear != 0 {
                self.last_rejected_gear = None;
            } else if self.queued_reverse_rejected_pending_tick {
                self.last_rejected_gear = Some(0);
            }
            self.queued_reverse_rejected_pending_tick = false;
        }
        // Holding an already-engaged gear OR cancelling an outgoing shift before disengagement
        // (`current_gear == req_gear && gear_engaged`) keeps the engaged gear cleanly with zero
        // crunch and never trips the Reverse forward-speed lockout.
        if req_gear == self.current_gear && self.gear_engaged {
            if held_gate {
                self.last_rejected_gear = None;
            }
            if self.target_gear != self.current_gear {
                self.request_shift(req_gear);
            }
            if req_gear == 0 {
                self.pending_reverse_wear_charged = false;
            }
            return true;
        }
        // Exact `RBR!0x00506840` / `0x00537ae3` (`A2-O7-6`): direct H-shifter `direct_gear(0)` and
        // Neutral->Reverse shifts have no fabricated `3.0 m/s` lockout or wear-exempt Neutral drop
        // (`RBR!0x005370a0..0x00537108` guards ONLY sequential `1st -> Neutral` at `2.777778 m/s`
        // when `neutral_lock` is enabled, enforced in `VehicleSim::shift_down`).
        let _ = car_speed_mps;
        if req_gear != self.target_gear
            || (self.gear_popped_out && (!held_gate || prev_held != Some(req_gear)))
        {
            let mut crunched = false;
            if held_gate && !auto_clutch && (req_gear == 0 || req_gear >= 2) && clutch < 0.45 {
                let target_shaft = omega_driven * cfg.drive.total_ratio(req_gear);
                let mismatch = (self.engine_omega - target_shaft).abs();
                if mismatch > 110.0 {
                    let amp = apply_gear_crunch_wear(
                        cfg,
                        damage,
                        req_gear,
                        mismatch,
                        1.0,
                        &mut self.lcg_seed,
                    );
                    self.last_shift_crunched = true;
                    self.last_crunch_amplitude = amp;
                    crunched = true;
                }
            }
            self.request_shift(req_gear);
            self.shift_crunch_charged = crunched;
        }
        self.pending_reverse_wear_charged = false;
        true
    }

    #[must_use]
    pub const fn shift_in_progress(&self) -> bool {
        self.current_gear != self.target_gear || (!self.gear_engaged && !self.gear_popped_out)
    }
}

/// Output of one drivetrain + brake + thermal step for the 4 wheels (`[LF, RF, LB, RB]`).
#[derive(Debug, Clone, Copy)]
pub struct DrivetrainOutput {
    pub engine_omega: f32,
    pub engine_rpm: f32,
    pub engine_torque_nm: f32,
    /// Transmitted clutch/gearbox input torque (N·m; `0.0` in Neutral, disengaged clutch, or
    /// popped-out gear; exact `RBR!0x005093b9..0x005095f1` / `NGP!0x100473d9..0x10047408` for
    /// `CDXTransmission`, `R1-A3a-2`).
    pub transmitted_clutch_torque_nm: f32,
    pub boost_bar: f32,
    /// Net drive torque delivered to each wheel spin axis (N·m; positive = forward wheel spin).
    pub wheel_drive_torque: [f32; 4],
    /// Maximum resistive brake torque available at each wheel (N·m; always >= 0).
    pub wheel_brake_torque_max: [f32; 4],
    /// Reflected locked engine+gearbox inertia `(I_eng + I_gb_in) * ratio^2 * share` per wheel (kg·m²),
    /// nonzero only when the clutch is rigidly locked (`clutch_slip_dir == 0`, `A2-O7-2`).
    pub wheel_reflected_inertia: [f32; 4],
}

/// Evaluates exact RBR 1.02 + NGP 7.5 temperature-dependent brake pad COF (`0x00504060`).
///
/// Provenance: rbr_sse_non4gb:0x00504060, rbr_sse_non4gb:0x00503e00
#[must_use]
pub fn evaluate_brake_temp_cof(bf: &BrakeFadeConfig, surf_temp_k: f32, wear: f32) -> f32 {
    if !wear.is_finite() || wear >= bf.wear_limit {
        return bf.cof_worn;
    }
    if !surf_temp_k.is_finite() || surf_temp_k <= bf.temp_low_k {
        return bf.cof_low;
    }
    if surf_temp_k < bf.temp_mid_k {
        let u = ((surf_temp_k - bf.temp_low_k) / (bf.temp_mid_k - bf.temp_low_k).max(1.0))
            .clamp(0.0, 1.0);
        let f = sample_uniform_10(&bf.warmup_curve, u);
        return bf.cof_low + (bf.cof_mid - bf.cof_low) * f;
    }
    if surf_temp_k < bf.temp_high_k {
        let u = ((surf_temp_k - bf.temp_mid_k) / (bf.temp_high_k - bf.temp_mid_k).max(1.0))
            .clamp(0.0, 1.0);
        let f = sample_uniform_10(&bf.fade_curve, u);
        return bf.cof_high + (bf.cof_mid - bf.cof_high) * f;
    }
    bf.cof_high
}

#[inline]
fn sample_uniform_10(table: &[f32; 10], x01: f32) -> f32 {
    let scaled = x01.clamp(0.0, 1.0) * 9.0;
    let idx = (scaled.floor() as usize).min(8);
    let frac = scaled - idx as f32;
    table[idx] * (1.0 - frac) + table[idx + 1] * frac
}

/// Evaluates NGP 7.5 engine net output torque (N·m) given angular velocity `omega` (rad/s) and
/// `throttle` in `[0.0, 1.0]` at reference sea-level air density and full boost.
///
/// Provenance: ngp_dll:0x1004b9d0
#[must_use]
pub fn evaluate_engine_torque(cfg: &CarPhysicsConfig, omega: f32, throttle: f32) -> f32 {
    evaluate_engine_torque_full(cfg, omega, throttle, 1.0, 1.0, 1.0, false)
}

/// Full NGP 7.5 engine torque evaluation with air-density ratio, engine health multiplier,
/// transient turbo boost factor, and shift torque cut (`NGP.dll!0x1004b9d0`).
///
/// Provenance: ngp_dll:0x1004b9d0, ngp_dll:0x1004c830
#[must_use]
pub fn evaluate_engine_torque_full(
    cfg: &CarPhysicsConfig,
    omega: f32,
    throttle: f32,
    density_ratio: f32,
    health_mult: f32,
    boost_mult: f32,
    torque_cut_active: bool,
) -> f32 {
    evaluate_engine_torque_ngp(
        cfg,
        omega,
        throttle,
        density_ratio,
        health_mult,
        boost_mult,
        0.0,
        torque_cut_active,
    )
}

/// Evaluates the exact `RBR!0x00536ee0` + `NGP.dll!0x1004ac30` (`DAT_10185abc = 25.0` RPM)
/// 2-stage soft rev-limiter & torque-cut 4-cylinder firing mask.
///
/// Evaluates the exact `RBR!0x00536ee0` + `NGP!0x1004ac30` 2-stage soft rev-limiter cylinder
/// firing mask (`[bool; 4]`) with configurable `soft_window_rpm` (`25.0` RPM when
/// `EngineType_NGP & 2 != 0` per `NGP!0x1004b34c`, `300.0` RPM on vanilla stock engines per
/// `NGP!0x1004ad02`):
///
/// - `over = rpm - redline_rpm > soft_window_rpm`: `(0, 0, 0, 0)` full hard cut (highest priority)
/// - `0 < over <= soft_window_rpm`: `(1, 0, 1, 0)` 2-of-4 soft cut
/// - otherwise if `torque_cut_active` (`[ecx+0x64] > 0`, `0x536f38` `else` branch): `(0, 1, 0, 1)`
/// - otherwise: `(1, 1, 1, 1)` all cylinders firing
///
/// Provenance: rbr_sse_non4gb:0x00536ee0, ngp_dll:0x1004ac30
#[must_use]
pub fn evaluate_rev_limiter_cylinder_mask_with_window(
    rpm: f32,
    redline_rpm: f32,
    soft_window_rpm: f32,
    torque_cut_active: bool,
) -> [bool; 4] {
    if !rpm.is_finite() || !redline_rpm.is_finite() {
        return if torque_cut_active {
            [false, true, false, true]
        } else {
            [true; 4]
        };
    }
    let window = if soft_window_rpm.is_finite() && soft_window_rpm >= 0.0 {
        soft_window_rpm
    } else {
        25.0
    };
    let over = rpm - redline_rpm;
    if over > window {
        [false; 4]
    } else if over > 0.0 {
        [true, false, true, false]
    } else if torque_cut_active {
        [false, true, false, true]
    } else {
        [true; 4]
    }
}

/// Evaluates the NGP `25.0` RPM 2-stage soft rev-limiter cylinder firing mask (`RBR!0x00536ee0`).
///
/// Provenance: rbr_sse_non4gb:0x00536ee0, ngp_dll:0x1004ac30
#[must_use]
pub fn evaluate_rev_limiter_cylinder_mask(
    rpm: f32,
    redline_rpm: f32,
    torque_cut_active: bool,
) -> [bool; 4] {
    evaluate_rev_limiter_cylinder_mask_with_window(rpm, redline_rpm, 25.0, torque_cut_active)
}

/// Evaluates the exact `RBR!0x00509210` / `0x005093a0` + `NGP.dll!0x100452e0` per-gear crunch wear
/// and crunch audio amplitude using input-side angular impulse `impulse = I_in * |dw|`
/// (`I_in = EngineInertia + GearBoxInertiaIn`, excluding `GearBoxInertiaOut`) and NGP scaling
/// `s = I_in / 0.20` (`DAT_10185468 = 0.0005 / s`, `DAT_1018546c = (1/30) / s`) so `I_in` cancels
/// cleanly against `impulse`.
///
/// Returns the retail crunch audio amplitude `sqrt(clamp(impulse * DAT_1018546c, 0.0, 0.8) + 0.2)`.
///
/// Provenance: rbr_sse_non4gb:0x00509210, rbr_sse_non4gb:0x005093a0, ngp_dll:0x100452e0
pub fn apply_gear_crunch_wear(
    cfg: &CarPhysicsConfig,
    damage: &mut VehicleDamageState,
    gear_idx: usize,
    dw_rad_s: f32,
    gear_wear_coef: f32,
    lcg_seed: &mut u32,
) -> f32 {
    let dw = if dw_rad_s.is_finite() {
        dw_rad_s.abs()
    } else {
        0.0
    };
    // `RBR!0x005094ca`: `[drive+0x664] = EngineInertia`, `[drive+0x674] = GearBoxInertiaIn`
    // (`GearBoxInertiaOut` is excluded).
    let i_in = if (cfg.engine.inertia + cfg.drive.gearbox_inertia_in).is_finite()
        && (cfg.engine.inertia + cfg.drive.gearbox_inertia_in) > 1e-4
    {
        cfg.engine.inertia + cfg.drive.gearbox_inertia_in
    } else {
        0.20
    };
    let s = (i_in / 0.20).clamp(0.10, 10.0);
    // `NGP.dll!0x10045550..0x100455a9`: `DAT_10185468 = 0.0005 / s`, `DAT_1018546c = (1/30) / s`.
    let dat_10185468 = 0.0005 / s;
    let dat_1018546c = (1.0 / 30.0) / s;
    let impulse = dw * i_in;

    *lcg_seed = lcg_seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
    let rand01 = (*lcg_seed % 100_001) as f32 * 1e-5;
    let coef = if gear_wear_coef.is_finite() {
        gear_wear_coef.max(0.1)
    } else {
        1.0
    };
    let term = impulse * coef * dat_10185468;
    // Retail `RBR!0x004f1000` / `0x00509253`: scale gear-crunch wear by `DamageDifficulty::drive_scale()`.
    let drive_scale = crate::damage_graph::DamageDifficulty::from_u8(damage.damage_difficulty)
        .drive_scale();
    let delta = (rand01 * term * term * drive_scale).max(0.0);
    let g = gear_idx.min(9);
    damage.gear_health[g] = (damage.gear_health[g] - delta).clamp(0.0, 1.0);
    damage.sync_gearbox_health_from_gears();
    ((impulse * dat_1018546c).clamp(0.0, 0.8) + 0.2).sqrt()
}

/// Evaluates the exact `RBR!0x0050e470` + `NGP.dll!0x1004ac30` ALS / exhaust afterburn fuel-energy
/// factor scaled by `r = redline_rpm / 8000.0`.
///
/// - `rpm < 500 * r` or `!engine_alive` -> `0.0`
/// - `t = clamp((rpm - 3500 * r) / (4500 * r), 0, 1)`, `d = throttle - t`
/// - `d < -0.4` (lifted throttle at high RPM) -> `1.0 - 10.0 * d` (up to `11.0x`)
/// - `d > 0.4` -> `1.0 + 0.2 * d`
/// - otherwise -> `1.0`
///
/// Provenance: rbr_sse_non4gb:0x0050e470, ngp_dll:0x1004ac30
#[must_use]
pub fn evaluate_als_afterburn_factor(
    rpm: f32,
    redline_rpm: f32,
    throttle: f32,
    engine_alive: bool,
) -> f32 {
    if !engine_alive || !rpm.is_finite() || !redline_rpm.is_finite() {
        return 0.0;
    }
    let r = (redline_rpm / 8_000.0).clamp(0.25, 2.5);
    let min_rpm = 500.0 * r;
    if rpm < min_rpm {
        return 0.0;
    }
    let base_rpm = 3_500.0 * r;
    let inv_span = (1.0 / 4_500.0) / r;
    let t = ((rpm - base_rpm) * inv_span).clamp(0.0, 1.0);
    let thr = if throttle.is_finite() {
        throttle.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = thr - t;
    if d < -0.4 {
        1.0 - 10.0 * d
    } else if d > 0.4 {
        1.0 + 0.2 * d
    } else {
        1.0
    }
}

/// Evaluates one step of the exact `RBR!0x0050d870` head-gasket / cylinder overheat wear probability
/// & LCG damage roll, plus hidden `NGP.dll!0x100e73a0` `headGasketDurability` divisor.
///
/// Returns the computed failure probability `prob = p^2` in `[0.0, 1.0]`.
///
/// Provenance: rbr_sse_non4gb:0x0050d870, ngp_dll:0x100e73a0
pub fn step_cylinder_gasket_wear(
    t_block_k: f32,
    load_n: f32,
    cyl_dmg: &mut f32,
    cyl_surv: &mut f32,
    lcg_seed: &mut u32,
    head_gasket_durability: f32,
) -> f32 {
    if !t_block_k.is_finite() || !load_n.is_finite() {
        return 0.0;
    }
    let d = (cyl_dmg.clamp(0.0, 1.0) * 10.0).clamp(0.0, 1.0);
    let t_fac = ((t_block_k - 600.0) * -0.005).clamp(0.0, 1.0);
    let t_low = t_fac * 344_420.0 + 60_780.0;
    let t_high = ((1.0 - d) * 100.0 + 4.0) * t_low;
    let p = ((load_n - t_low) / (t_high - t_low).max(1.0)).clamp(0.0, 1.0);
    let prob = p * p;
    *cyl_surv = (*cyl_surv * (1.0 - prob)).clamp(0.0, 1.0);
    *lcg_seed = lcg_seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
    let r = (*lcg_seed % 100_001) as f32 * 1e-5;
    if r < prob && *cyl_dmg < 1.0 {
        let dur = if head_gasket_durability.is_finite() && head_gasket_durability >= 1.0 {
            head_gasket_durability
        } else {
            1.0
        };
        *cyl_dmg = (*cyl_dmg + (r + 0.01) / dur).min(1.0);
    }
    prob
}

/// Evaluates NGP 7.5 rev 779 engine torque (`NGP.dll!0x1004bcf7..0x1004be41`) including
/// pre-blend oil/overheat friction subtraction (`oil_friction_drag_nm`), `< idle_omega` lug clamp,
/// immediate `> rev_limit` hard cut, and `EngineType_NGP & 8 != 0` direct `Tq_xx_NGP` lookup
/// without any artificial `boost_mult` factor.
///
/// Returns the `/ 1.05` hook output matching `NGP.dll!0x1004b9d0`.
///
/// Provenance: ngp_dll:0x1004b9d0, ngp_dll:0x1004bcf7..0x1004be41
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn evaluate_engine_torque_ngp(
    cfg: &CarPhysicsConfig,
    omega: f32,
    throttle: f32,
    density_ratio: f32,
    health_mult: f32,
    boost_mult: f32,
    oil_friction_drag_nm: f32,
    torque_cut_active: bool,
) -> f32 {
    let omega = if omega.is_finite() { omega } else { 0.0 };
    let throttle = if throttle.is_finite() {
        throttle.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let density_ratio = if density_ratio.is_finite() {
        density_ratio.clamp(0.0, 2.0)
    } else {
        1.0
    };
    let health_mult = if health_mult.is_finite() {
        health_mult.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let boost_mult = if boost_mult.is_finite() {
        boost_mult.clamp(0.0, 2.0)
    } else {
        1.0
    };
    let oil_drag_mag = if oil_friction_drag_nm.is_finite() {
        oil_friction_drag_nm.max(0.0)
    } else {
        0.0
    };
    let eng = &cfg.engine;
    let rev_limit = eng.rpm_limit * RAD_PER_SEC_PER_RPM;
    let idle_omega = eng.idle_rpm * RAD_PER_SEC_PER_RPM;
    let abs_w = omega.abs();
    let clamped_w = abs_w.min(rev_limit);
    let sign_w = if omega > 0.0 {
        1.0
    } else if omega < 0.0 {
        -1.0
    } else {
        0.0
    };

    // Engine braking torque opposing rotation (`NGP!0x1004b9d0` line 605).
    let engine_brake = -(sign_w * clamped_w / rev_limit.max(1.0))
        * eng.engine_brake_coef
        * eng.max_torque_nm;

    let is_ngp_bit3 = (eng.engine_type_ngp & 8) != 0;
    let m = density_ratio * health_mult;
    let clamped_rpm = clamped_w * RPM_PER_RAD_PER_SEC;
    let net = if is_ngp_bit3 {
        // Exact `NGP.dll!0x1004bcf7..0x1004be41` (all 102 shipped NGP packs have bit 3 set):
        // no `boost_mult`, subtract oil/overheat friction BEFORE idle/throttle blend,
        // `< idle_omega` lug clamp at `min(104.71976, 0.95 * idle_omega)`, and immediate
        // hard cut `v = 0.0` above `rev_limit`.
        let mut v = eng.sample_full_torque_nm(clamped_rpm) * m;
        if torque_cut_active {
            let cut = if eng.torque_cut > 0.0 {
                eng.torque_cut
            } else {
                0.5
            };
            v *= cut;
        }
        v -= sign_w * oil_drag_mag;
        if omega < idle_omega {
            if omega < 104.719_76_f32.min(idle_omega * 0.95) {
                v = v.min(m * 0.05 * eng.max_torque_nm);
            }
            v + engine_brake
        } else {
            if omega > rev_limit {
                v = 0.0;
            }
            (1.0 - throttle) * engine_brake + throttle * v
        }
    } else {
        // Legacy vanilla stock engine path (`EngineType_NGP & 8 == 0`).
        let mut base_torque = eng.sample_full_torque_nm(clamped_rpm) * m * boost_mult;
        if torque_cut_active {
            let cut = if eng.torque_cut > 0.0 {
                eng.torque_cut
            } else {
                0.5
            };
            base_torque *= cut;
        }
        let raw_net = if omega < idle_omega {
            let idle_err = ((idle_omega - omega) / idle_omega.max(1.0)).clamp(0.0, 1.0);
            let idle_throttle =
                throttle.max((eng.idle_speed_throttle + 0.45 * idle_err).clamp(0.05, 0.85));
            base_torque * idle_throttle + engine_brake * (1.0 - idle_throttle)
        } else {
            let live_rpm = abs_w * RPM_PER_RAD_PER_SEC;
            let soft_window = if (eng.engine_type_ngp & 2) != 0 {
                25.0
            } else {
                300.0
            };
            let mask = evaluate_rev_limiter_cylinder_mask_with_window(
                live_rpm,
                eng.rpm_limit,
                soft_window,
                false,
            );
            let firing_frac = mask.iter().filter(|&&on| on).count() as f32 * 0.25;
            base_torque *= firing_frac;
            (1.0 - throttle) * engine_brake + throttle * base_torque
        };
        let drag_dir = if omega > 1.0 {
            1.0
        } else if omega < -1.0 {
            -1.0
        } else {
            0.0
        };
        raw_net - oil_drag_mag * drag_dir
    };

    // NGP calibration divisor (`return param_1 / 1.05` at `NGP!0x1004b9d0` line 679).
    net / 1.05
}

/// Evaluates NGP 7.5 brake + handbrake torque capacity (N·m) per wheel using live rotor
/// temperatures and updates the exact two-layer brake thermal & pad wear ODE (`NGP!0x10046930`,
/// `RBR!0x00504060`, `0x00503f60`).
///
/// Provenance: ngp_dll:0x10046930, rbr_sse_non4gb:0x00504060, rbr_sse_non4gb:0x00503f60
#[allow(clippy::too_many_arguments)]
pub fn step_brakes_and_thermal(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    wheel_omega: [f32; 4],
    car_speed_mps: f32,
    ambient_temp_k: f32,
    brake_input: f32,
    handbrake_input: f32,
    dt: f32,
) -> [f32; 4] {
    step_brakes_and_thermal_with_damage(
        cfg,
        state,
        wheel_omega,
        car_speed_mps,
        ambient_temp_k,
        brake_input,
        handbrake_input,
        true,
        dt,
    )
}

/// Evaluates two-layer brake thermal, pad-wear COF fade, and retail hydraulic front-brake circuit
/// loss (`NGP.dll!0x100469bf..0x100469ef`: when `!brake_circuit_intact`, footbrake line pressure
/// is zeroed strictly for front wheels LF/RF while rear footbrakes and handbrake remain active).
///
/// Provenance: ngp_dll:0x10046930, ngp_dll:0x100469bf, rbr_sse_non4gb:0x00504060, rbr_sse_non4gb:0x00503f60
#[allow(clippy::too_many_arguments)]
pub fn step_brakes_and_thermal_with_damage(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    wheel_omega: [f32; 4],
    car_speed_mps: f32,
    ambient_temp_k: f32,
    brake_input: f32,
    handbrake_input: f32,
    brake_circuit_intact: bool,
    dt: f32,
) -> [f32; 4] {
    if !dt.is_finite() || dt <= 0.0 {
        return [0.0; 4];
    }
    let dt = dt.min(0.25);
    let drv = &cfg.drive;
    let bf = &drv.brake_fade;
    let brake = if brake_input.is_finite() {
        brake_input.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let hb = if handbrake_input.is_finite() {
        handbrake_input.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let car_speed_abs = if car_speed_mps.is_finite() {
        car_speed_mps.abs()
    } else {
        0.0
    };
    let amb_k = if ambient_temp_k.is_finite() {
        ambient_temp_k.clamp(200.0, 400.0)
    } else {
        293.15
    };
    let mut out = [0.0f32; 4];

    for i in 0..4 {
        let w = &cfg.wheels[i];
        let bt = &w.brake_thermal;
        let omega_abs = if wheel_omega[i].is_finite() {
            wheel_omega[i].abs()
        } else {
            0.0
        };
        let foot_pressure = if w.is_front {
            if brake_circuit_intact {
                brake * drv.max_brake_pressure_front.max(0.0)
            } else {
                0.0
            }
        } else {
            brake * drv.max_brake_pressure_rear.max(0.0)
        };
        let hb_pressure = if !w.is_front {
            hb * drv.max_handbrake_pressure.max(0.0) * drv.handbrake_percentage
        } else {
            0.0
        };
        let caliper_pressure = foot_pressure + hb_pressure;
        let clamping_force = caliper_pressure * w.brake_piston_area;

        // 1. Live temperature + pad-wear COF (`RBR!0x00504060` + `0x00503f60`).
        //    Native updates pad wear across ALL temperatures (using `wear_curve[0]` below
        //    `BrakeTempWearThresholdLow_NGP`) whenever `wear < wear_limit`.
        let mut t_surf = if state.brake_surf_temp_k[i].is_finite() {
            state.brake_surf_temp_k[i]
        } else {
            amb_k
        };
        let mut t_core = if state.brake_core_temp_k[i].is_finite() {
            state.brake_core_temp_k[i]
        } else {
            amb_k
        };
        let wear_before = if state.brake_wear[i].is_finite() {
            state.brake_wear[i].max(0.0)
        } else {
            bf.wear_limit
        };
        let cof_temp = evaluate_brake_temp_cof(bf, t_surf, wear_before);
        if clamping_force > 0.0 && omega_abs > 0.0 && wear_before < bf.wear_limit {
            let wear_mult = if t_surf < bf.wear_temp_low_k {
                bf.wear_curve[0]
            } else if t_surf < bf.temp_high_k {
                let u_wear = ((t_surf - bf.wear_temp_low_k)
                    / (bf.temp_high_k - bf.wear_temp_low_k).max(1.0))
                .clamp(0.0, 1.0);
                sample_uniform_10(&bf.wear_curve, u_wear)
            } else {
                bf.wear_curve[9]
            };
            // Exact `RBR!0x00503f60` brake pad wear counter scale (`0.5 * 1.0e11`).
            let dw = 0.5
                * clamping_force
                * bf.force_wear_factor
                * omega_abs
                * w.brake_radius_eff
                * wear_mult
                * bf.wear_factor
                * 1.0e11
                * dt;
            if dw.is_finite() && dw > 0.0 {
                state.brake_wear[i] = (wear_before + dw).min(bf.wear_limit);
            }
        }

        // 2. Exact NGP 7.5 speed-dependent pad friction fade (`NGP!0x10046930`):
        //    `mu_eff = (1.0 - v_disc * vel_slope) * cof_temp` (no artificial 0.35 cap).
        let v_disc = omega_abs * w.brake_radius_eff;
        let vel_slope = if w.is_front {
            drv.front_brake_vel_slope
        } else {
            drv.rear_brake_vel_slope
        };
        let mu_eff = ((1.0 - v_disc * vel_slope) * cof_temp).max(0.0);
        state.brake_cof_live[i] = mu_eff;

        let mut torque = (mu_eff * clamping_force * w.brake_radius_eff).max(0.0);

        // 3. Exact NGP 7.5 two-layer rotor thermal ODE (`NGP!0x10046930`):
        //    `h_conv = (max(|v_car|, v_disc)^0.78 + 1.0) * BrakeConvFtr`
        //    At normal simulation timesteps (`max_rate * dt <= 0.45`, covering 300 Hz & 10 ms on
        //    shipped rotors), execute the exact 1-step explicit Euler matching `NGP!0x10046930`.
        //    Whenever `max_rate * dt > 0.45` (large `dt` or ultra-light rotors), use unconditionally
        //    stable 2x2 implicit backward Euler (M-matrix with exact secant radiative conductance
        //    `k_rad * (T_a + T_s) * (T_a^2 + T_s^2)`) so cooling is strictly monotonic for all `dt`.
        let v_air = car_speed_abs.max(v_disc);
        let h_conv = (v_air.powf(0.78) + 1.0) * bt.conv_factor;
        let q_heat_in = torque * omega_abs * bt.heat_abs_ratio;

        let c_total = (bt.mass_kg * bt.spec_heat).max(50.0);
        let c_surf = (c_total * bt.layer_mass_pct).max(5.0);
        let c_core = (c_total * (1.0 - bt.layer_mass_pct)).max(20.0);

        let g_cond = f64::from(bt.plate_area) * f64::from(bt.int_convec);
        let g_conv_s = f64::from(bt.plate_area) * f64::from(h_conv);
        let g_conv_c = f64::from(bt.vent_area) * f64::from(h_conv);
        let k_rad = f64::from(bt.plate_area) * BRAKE_RADIATION_COEFF;
        let t_a = f64::from(amb_k);
        let t_s0 = f64::from(t_surf).max(0.0);
        let g_rad_0 = k_rad * (t_a + t_s0) * (t_a * t_a + t_s0 * t_s0);
        let stiff_surf = (g_conv_s + g_cond + g_rad_0) / f64::from(c_surf);
        let stiff_core = (g_conv_c + g_cond) / f64::from(c_core);
        let max_rate = stiff_surf.max(stiff_core);
        let temp_floor = (amb_k - 5.0).min(1_400.0);

        if max_rate * f64::from(dt) <= 0.45 {
            let t_air4 = t_a.powi(4);
            let q_cond = bt.plate_area * bt.int_convec * (t_core - t_surf);
            let q_conv_surf = bt.plate_area * h_conv * (amb_k - t_surf);
            let t_surf4 = f64::from(t_surf).powi(4);
            let q_rad_surf = ((t_air4 - t_surf4) * k_rad) as f32;
            let q_conv_core = h_conv * bt.vent_area * (amb_k - t_core);

            let dt_surf = ((q_heat_in + q_conv_surf + q_cond + q_rad_surf) / c_surf) * dt;
            let dt_core = ((q_conv_core - q_cond) / c_core) * dt;
            t_surf = (t_surf + dt_surf).clamp(temp_floor, 1_500.0);
            t_core = (t_core + dt_core).clamp(temp_floor, 1_400.0);
        } else {
            let n_sub = ((dt / 0.025).ceil() as usize).clamp(1, 10);
            let h = f64::from(dt) / n_sub as f64;
            let inv_cs = h / f64::from(c_surf);
            let inv_cc = h / f64::from(c_core);
            let q_in = f64::from(q_heat_in);
            let mut ts = f64::from(t_surf);
            let mut tc = f64::from(t_core);
            let a12 = -inv_cs * g_cond;
            let a21 = -inv_cc * g_cond;
            let a22 = 1.0 + inv_cc * (g_conv_c + g_cond);
            for _ in 0..n_sub {
                let ts_pos = ts.max(0.0);
                let g_rad = k_rad * (t_a + ts_pos) * (t_a * t_a + ts_pos * ts_pos);
                let a11 = 1.0 + inv_cs * (g_conv_s + g_rad + g_cond);
                let b1 = ts + inv_cs * (q_in + (g_conv_s + g_rad) * t_a);
                let b2 = tc + inv_cc * (g_conv_c * t_a);
                let det = a11 * a22 - a12 * a21;
                let next_ts = (a22 * b1 - a12 * b2) / det;
                let next_tc = (a11 * b2 - a21 * b1) / det;
                ts = next_ts.clamp(f64::from(temp_floor), 1_500.0);
                tc = next_tc.clamp(f64::from(temp_floor), 1_400.0);
            }
            t_surf = ts as f32;
            t_core = tc as f32;
        }
        state.brake_surf_temp_k[i] = t_surf;
        state.brake_core_temp_k[i] = t_core;

        // 4. Spool center-diff handbrake transfer (`NGP!0x10046930` lines 264-269):
        //    When center diff is a locked Spool and handbrake does NOT release it, half of rear
        //    handbrake torque routes across the center spool to the corresponding front wheel.
        if !w.is_front
            && drv.drivetrain == DrivetrainType::Awd
            && drv.center_diff.kind == DiffType::Spool
            && hb_pressure > 0.0
            && hb <= drv.center_diff_handbrake_release
            && caliper_pressure > 1.0
        {
            let transfer = (hb_pressure / caliper_pressure) * 0.5 * torque;
            torque -= transfer;
            out[i - 2] += transfer;
        }
        out[i] += torque;
    }

    out
}

/// Stateless brake torque helper at nominal pad COF (kept for quick unit/diagnostic probes).
#[must_use]
pub fn evaluate_brake_torques(
    cfg: &CarPhysicsConfig,
    wheel_omega: [f32; 4],
    brake_input: f32,
    handbrake_input: f32,
) -> [f32; 4] {
    let mut tmp = PowertrainState::new(cfg);
    step_brakes_and_thermal(
        cfg,
        &mut tmp,
        wheel_omega,
        0.0,
        293.15,
        brake_input,
        handbrake_input,
        1.0 / 300.0,
    )
}

/// Computes differential locking torque (N·m) transferring torque from the faster side `omega_a`
/// to the slower side `omega_b`, matching `NGP.dll!0x10048e00` and `0x10046680` (`0.5 * T ± L`),
/// bounded by the exact explicit-step inertial locking limit `0.75 * i_reduced * |dw| / dt` so
/// stiff spools and mechanical LSDs never overshoot or pump energy across axles.
///
/// Provenance: ngp_dll:0x10048e00, ngp_dll:0x10046680, rbr_sse_non4gb:0x005376e0
#[allow(clippy::too_many_arguments)]
#[must_use]
fn diff_lock_torque(
    diff: DiffConfig,
    active_lock_nm: f32,
    input_torque: f32,
    lock_on_accel: bool,
    omega_a: f32,
    omega_b: f32,
    reaction_torques: Option<(f32, f32)>,
    engine_max_torque_nm: f32,
    max_torque_ref: f32,
    reduced_inertia: f32,
    dt: f32,
) -> f32 {
    let dw = omega_a - omega_b;
    if !dw.is_finite() || dw.abs() < 1e-4 {
        return 0.0;
    }
    let dir = dw.signum(); // positive -> subtract from A, add to B
    // Exact `NGP.dll!0x100491d1..0x1004921e` (`A2-O2-3`): select `lock_accel`/`lock_decel` for all
    // 3 diffs from the single pre-split `gearbox_out_torque >= 0.0` sign (`[ecx+0x37c]`).
    let lock = if lock_on_accel {
        diff.lock_accel
    } else {
        diff.lock_decel
    }
    .clamp(0.0, 0.99);

    let max_lock = match diff.kind {
        DiffType::None | DiffType::Open => 0.0,
        DiffType::Spool => (input_torque.abs() + max_torque_ref * 2.0).max(2_000.0),
        DiffType::Mechanical => {
            // Exact `NGP.dll!0x10048e00` (`iVar2 == 4`) + `0x10046680` (`0.5 * T_axle ± L`):
            // `TBR = (lock + 1) / (1 - lock)`,
            // `L = max(preload, max(0, (TBR * T_min - T_max) / (TBR + 1)))` (`0` if `T_min > 0 && T_max/T_min > TBR`).
            // Under equal grip (`T_a = T_b = 0.5 * |T_axle|`), this equals `0.5 * |T_axle| * (TBR - 1) / (TBR + 1)`.
            let tbr = ((lock + 1.0) / (1.0 - lock)).max(1.0);
            let bias_transfer = if let Some((ta, tb)) = reaction_torques {
                let a = if ta.is_finite() { ta.abs() } else { 0.0 };
                let b = if tb.is_finite() { tb.abs() } else { 0.0 };
                let t_min = a.min(b);
                let t_max = a.max(b);
                if t_min > 0.0 && (t_max / t_min) > tbr {
                    0.0
                } else {
                    ((tbr * t_min - t_max) / (tbr + 1.0)).max(0.0)
                }
            } else {
                0.5 * input_torque.abs() * ((tbr - 1.0) / (tbr + 1.0))
            };
            diff.preload_torque.max(bias_transfer)
        }
        DiffType::Viscous => {
            // Exact `NGP.dll!0x10048e00` (`0x10048f81`, `0x10049365`, `0x1004950d`): viscous
            // differential lock ALWAYS uses throttle knot 0 (`lock_accel`, stored at `[esp+ecx*4+0xa0]`)
            // regardless of `gearbox_out_torque` sign (all 7/7 viscous NGP cars author `lock_decel == 0.0`):
            // `sqrt(min(|dw|, 100.0)) * MaxTorque_NGP * 2.0 * lock_accel + preload`.
            let viscous_lock = diff.lock_accel.clamp(0.0, 1.0);
            dw.abs().min(100.0).sqrt() * engine_max_torque_nm * 2.0 * viscous_lock
                + diff.preload_torque
        }
        DiffType::Active => active_lock_nm.max(0.0),
    };

    // Exact inertial no-overshoot ceiling: torque needed to equalize `omega_a` and `omega_b`
    // in one substep `dt` is `reduced_inertia * |dw| / dt`. Capping at 75% guarantees dead-beat
    // locking with zero Nyquist oscillation on spools and high-preload mechanical diffs.
    let stable_cap = (0.75 * reduced_inertia * dw.abs() / dt.max(1e-5)).max(0.0);
    let ramp = if matches!(diff.kind, DiffType::Spool | DiffType::Viscous) {
        1.0
    } else {
        (dw.abs() / 0.5).tanh()
    };
    dir * (max_lock * ramp).min(stable_cap)
}

/// Splits an axle's total drive torque between left (`omega_l`) and right (`omega_r`) wheels
/// through differential `diff`.
#[allow(clippy::too_many_arguments)]
#[must_use]
fn split_axle_torque(
    diff: DiffConfig,
    active_lock_nm: f32,
    axle_torque: f32,
    lock_on_accel: bool,
    omega_l: f32,
    omega_r: f32,
    reaction_torques: Option<(f32, f32)>,
    engine_max_torque_nm: f32,
    max_torque_ref: f32,
    reduced_inertia: f32,
    dt: f32,
) -> (f32, f32) {
    let transfer = diff_lock_torque(
        diff,
        active_lock_nm,
        axle_torque,
        lock_on_accel,
        omega_l,
        omega_r,
        reaction_torques,
        engine_max_torque_nm,
        max_torque_ref,
        reduced_inertia,
        dt,
    );
    (axle_torque * 0.5 - transfer, axle_torque * 0.5 + transfer)
}

/// Retail `rbr_sse_non4gb:0x0050e060` (`rbr_turbo_compressor_step`): evaluates the 10×7
/// compressor map, computes compression work drawn from the rotor (`dE_c <= 0`), and merges
/// compressed air adiabatically into `intake_chamber` whenever not surging.
///
/// Provenance: rbr_sse_non4gb:0x0050e060, rbr_sse_non4gb:0x0050ced0
fn step_turbo_compressor(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    p_amb: f32,
    dt: f32,
) -> f32 {
    const T_IN: f32 = 293.14;
    let pr_c = (state.intake_chamber.pressure / p_amb.max(1_000.0)).max(0.0);
    let (mdot_c, eff_c, surge) =
        eval_compressor_map(state.turbo_omega, pr_c, cfg.engine.turbo.compressor_coeff);
    state.turbo_surge = surge;

    let (t_out, de_c) = if pr_c > 1.0 {
        let t_out = T_IN * (1.0 + (fast_pow_quarter(pr_c) - 1.0) / eff_c.max(0.1));
        let de = (gas_enthalpy_proxy(T_IN) - gas_enthalpy_proxy(t_out)) * mdot_c * dt;
        (t_out, de)
    } else {
        (T_IN * fast_pow_quarter(pr_c), 0.0)
    };

    if !surge && mdot_c > 0.0 {
        let mut parcel = GasChamber {
            mass: mdot_c * dt,
            temp: t_out,
            pressure: state.intake_chamber.pressure,
            volume: 0.0,
        };
        parcel.compute_volume(GAS_R_AIR);
        state.intake_chamber.add_adiabatic(parcel, GAS_R_AIR);
    }
    state.turbo_comp_flow_smooth =
        0.9 * state.turbo_comp_flow_smooth + 0.1 * if surge { 0.0 } else { mdot_c };
    de_c
}

/// Retail `rbr_sse_non4gb:0x0050e1f0` (turbine stage, discharging `exhaust_chamber` against live
/// ISA `p_amb` via `NGP!0x100602b0 -> 0x100601c0 -> 0x0052e760`) returning positive rotor energy
/// `dE_t >= 0` (J).
///
/// Provenance: rbr_sse_non4gb:0x0050e1f0, rbr_sse_non4gb:0x0050d090, rbr_sse_non4gb:0x0052e760,
/// ngp_dll:0x100601c0, ngp_dll:0x100602b0
fn step_turbo_turbine(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    p_amb: f32,
    dt: f32,
) -> f32 {
    let pr_t = (state.exhaust_chamber.pressure / p_amb.max(1_000.0)).max(0.0);
    let (mdot_t, eff_t) = eval_turbine_map(state.turbo_omega, pr_t, cfg.engine.turbo.turbine_coeff);
    let t_exh_before = state.exhaust_chamber.temp;
    let t_after_exp = if pr_t > 1.0 {
        fast_pow_quarter(1.0 / pr_t) * t_exh_before
    } else {
        t_exh_before
    };
    let mdot_blend = 0.99 * mdot_t + 0.01 * state.turbo_turb_flow_prev;
    let dm_t = state
        .exhaust_chamber
        .discharge_step(mdot_blend * dt, p_amb, GAS_R_AIR);
    state.turbo_turb_flow_prev = if dt > 1.0e-6 { dm_t / dt } else { 0.0 };
    let t_avg = 0.5 * (t_exh_before + state.exhaust_chamber.temp);
    (gas_enthalpy_proxy(t_avg) - gas_enthalpy_proxy(t_after_exp)) * dm_t * eff_t
}

/// Retail `rbr_sse_non4gb:0x00517d30` (`rbr_turbo_energy_step`) with NGP 7.5 1-byte patch
/// `0x00517ec6` (`0x68 -> 0x78`: wastegate senses pre-turbine `exhaust_chamber.pressure`) and
/// live ISA `p_amb` (`NGP!0x1004b690`, `0x100602b0`).
///
/// Returns legacy `boost_mult` (ignored by `EngineType_NGP & 8 != 0`; scales stock vanilla turbo torque).
///
/// Provenance: rbr_sse_non4gb:0x00517d30, rbr_sse_non4gb:0x0050e060, rbr_sse_non4gb:0x0050e1f0,
/// rbr_sse_non4gb:0x0052e760, ngp_dll:0x1004b690, ngp_dll:0x100602b0
fn step_turbocharger(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &VehicleDamageState,
    p_amb: f32,
    dt: f32,
) -> f32 {
    if !cfg.engine.is_turbo {
        state.turbo_omega = 0.0;
        state.turbo_spool = 0.0;
        state.turbo_rpm = 0.0;
        state.boost_bar = 0.0;
        state.turbo_bov_flow = 0.0;
        state.turbo_surge = false;
        return 1.0;
    }

    let tc = &cfg.engine.turbo;
    let i_turbo = tc.inertia_kg_m2.max(1.0e-5);
    let e0 = 0.5 * i_turbo * state.turbo_omega * state.turbo_omega;

    // 1. BOV + turbo hosing damage leak from `intake_chamber` (`0x00517d71..0x00517e88`).
    let dp_bov = state.intake_chamber.pressure - state.intake_manifold_pressure_pa;
    let mdot_bov = if dp_bov > tc.bov_min_pressure_pa && state.intake_chamber.pressure > p_amb {
        let c_bov = if dp_bov > tc.bov_max_pressure_pa {
            tc.bov_coeff
        } else {
            let span = (tc.bov_max_pressure_pa - tc.bov_min_pressure_pa).max(1.0);
            ((dp_bov - tc.bov_min_pressure_pa) / span) * tc.bov_coeff
        };
        (state.intake_chamber.pressure - p_amb) * c_bov * 0.05
    } else {
        0.0
    };
    state.turbo_bov_flow = mdot_bov;

    // Exact `RBR!0x00517ddc..0x00517e24` (`A2-O1-1`): intake boost leak reads `[CEngineDamage+0x64]`
    // (`turbo_hosing_damage`), decoupled from `turbo_damage` (`+0x6c`).
    let hosing_dmg = damage.turbo_hosing_damage.clamp(0.0, 1.0);
    let mdot_leak = if hosing_dmg > 0.0 && state.intake_chamber.pressure > p_amb {
        tc.hosing_damage_loss_coeff * hosing_dmg * (state.intake_chamber.pressure - p_amb) * 0.05
    } else {
        0.0
    };
    if mdot_bov + mdot_leak > 0.0 {
        let _ = state
            .intake_chamber
            .discharge_step((mdot_bov + mdot_leak) * dt, p_amb, GAS_R_AIR);
    }

    // 2. Wastegate discharge from `exhaust_chamber` (`0x00517e88..0x00517f49` + NGP 1-byte patch
    //    `0x00517ec6: 0x68->0x78` sensing `exhaust_chamber.pressure`).
    let p_target = eval_lut16(&tc.turbine_backpressure_lut, state.engine_omega.abs());
    let p_lo = p_target - tc.wg_min_delta_pa;
    let p_hi = p_target + tc.wg_max_delta_pa;
    let p_sense = state.exhaust_chamber.pressure;
    if p_sense > p_lo && state.exhaust_chamber.pressure > p_amb {
        let c_wg = if p_sense > p_hi {
            tc.wg_coeff
        } else {
            let span = (p_hi - p_lo).max(1.0);
            ((p_sense - p_lo) / span) * tc.wg_coeff
        };
        let mdot_wg = (state.exhaust_chamber.pressure - p_amb) * c_wg * 0.05;
        let _ = state
            .exhaust_chamber
            .discharge_step(mdot_wg * dt, p_amb, GAS_R_AIR);
    }

    // 3. Compressor stage (`0x0050e060`) and turbine stage (`0x0050e1f0`).
    let de_c = step_turbo_compressor(cfg, state, p_amb, dt);
    let de_t = step_turbo_turbine(cfg, state, p_amb, dt);

    // 4. Rotor kinetic energy & angular velocity update (`0x00517fbf..0x0051805f`).
    let p_fric = tc.friction_square * state.turbo_omega * state.turbo_omega
        + tc.friction_linear * state.turbo_omega;
    let e_new = e0 + (de_t + de_c) - p_fric * dt;
    state.turbo_omega = if e_new.is_finite() && e_new > 0.0 {
        (2.0 * e_new / i_turbo).sqrt().clamp(0.0, TURBO_OMEGA_MAX_RAD_S)
    } else {
        0.0
    };
    state.turbo_rpm = state.turbo_omega * RPM_PER_RAD_PER_SEC;
    state.boost_bar = ((state.intake_chamber.pressure - p_amb) / 100_000.0).max(0.0);
    state.turbo_spool = (state.turbo_omega / TURBO_MAP_TOP_RAD_S).clamp(0.0, 1.0);

    let boost_mult = (0.64 + 0.36 * state.turbo_spool) * (1.0 - 0.35 * hosing_dmg);
    boost_mult.clamp(0.25, 1.0)
}

/// Retail `rbr_sse_non4gb:0x005180d0` (`rbr_engine_intake_thermo_step`) & `0x00518d90`
/// (`rbr_engine_step_cylinder_cycle`): advances the 4-stroke crank angle, pulses exhaust gas
/// into `exhaust_chamber` on turbo cars, computes butterfly throttle manifold pressure drop,
/// inducts charge mass from `intake_chamber` (or ISA ambient for NA), accumulates combustion
/// heat (`m_fuel * DissipatedHeatFraction_NGP * 26_433_122`), feeds ALS/cut unburned exhaust
/// fuel, and rolls per-cylinder head-gasket overheat wear (`0x0050d870`).
///
/// Provenance: rbr_sse_non4gb:0x005180d0, rbr_sse_non4gb:0x00518d90, rbr_sse_non4gb:0x0050e370,
/// rbr_sse_non4gb:0x0050ebb0, rbr_sse_non4gb:0x0050d580, rbr_sse_non4gb:0x0050d7a0
#[allow(clippy::too_many_arguments)]
fn step_engine_intake_thermo(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &mut VehicleDamageState,
    throttle: f32,
    engine_running: bool,
    p_amb: f32,
    t_amb: f32,
    rho_amb: f32,
    dt: f32,
) {
    const CYL_PHASES: [u8; 4] = [0, 64, 128, 192];
    let omega_raw = state.engine_omega.clamp(-1_151.917_4, 1_151.917_4);
    if state.engine_step_tick == 0 {
        state.omega_smooth = omega_raw;
    } else {
        state.omega_smooth = 0.3 * omega_raw + 0.7 * state.omega_smooth;
    }
    state.engine_step_tick = state.engine_step_tick.wrapping_add(1);

    let full_cycles = advance_crank_angle(&mut state.crank_angle_rad, &mut state.crank_bin, omega_raw, dt);
    if omega_raw <= 0.0 {
        return;
    }

    let thr_open = engine_throttle_opening(throttle, cfg.engine.idle_speed_throttle);
    let v_cyl = cfg.engine.cylinder_volume_m3.max(1.0e-5);
    let a_inlet = cfg.engine.inlet_pipe_area_m2.max(1.0e-5);
    let c_inlet = cfg.engine.turbo.inlet_pipe_air_flow_coeff;
    let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
    let firing_min_omega = if cfg.engine.is_ngp_engine {
        0.75 * idle_omega
    } else {
        80.0
    };
    let rpm = omega_raw * RPM_PER_RAD_PER_SEC;
    let redline = cfg.engine.rpm_limit.max(1_000.0);
    let als_fac = if cfg.engine.als_enabled {
        evaluate_als_afterburn_factor(rpm, redline, throttle, engine_running)
    } else {
        1.0
    };
    let q_lhv = cfg.engine.thermal.dissipated_heat_fraction * NGP_COMBUSTION_LHV_J_KG;
    let dur = cfg.engine.head_gasket_durability.max(1.0);

    for (c, &phase) in CYL_PHASES.iter().enumerate() {
        let new_bin = state.crank_bin.wrapping_add(phase);
        let wrapped = new_bin < state.cyl_prev_bin[c];
        state.cyl_prev_bin[c] = new_bin;
        let firings = full_cycles + u32::from(wrapped);
        if firings == 0 {
            continue;
        }
        for _ in 0..firings {
            // 1. Exhaust pulse injection (`0x0051810f..0x005181e7`, turbo only).
            let (p_up, t_up) = if cfg.engine.is_turbo {
                let prev_m = state.cyl_charge_mass_kg[c];
                let prev_p_in = state.cyl_intake_pressure_pa[c];
                if prev_m > 0.0 && prev_p_in > 0.0 {
                    let mut exh_parcel = GasChamber {
                        mass: prev_m,
                        temp: 0.0,
                        pressure: 4.75 * prev_p_in,
                        volume: v_cyl,
                    };
                    exh_parcel.compute_temp(GAS_R_AIR);
                    state.exhaust_chamber.add_adiabatic(exh_parcel, GAS_R_AIR);
                }
                (state.intake_chamber.pressure, state.intake_chamber.temp)
            } else {
                (p_amb, t_amb)
            };

            // 2. Manifold pressure drop & volumetric efficiency (`0x0051824a..0x0051839e`).
            let ve = eval_lut16(&cfg.engine.volumetric_efficiency_lut, omega_raw).max(0.0);
            let p_drop = if omega_raw > 0.01 && ve > 0.001 && state.omega_smooth.abs() > 0.01 {
                let c_sound = (GAS_R_AIR * t_up.max(1.0)).sqrt();
                let flow_param =
                    (c_inlet / state.omega_smooth.abs()) * a_inlet * thr_open * c_sound / (v_cyl * ve);
                eval_uniform_lut(&NGP_THROTTLE_PRESSURE_DROP_LUT, flow_param, 0.0, 2.0)
            } else {
                1.0
            };
            state.intake_manifold_pressure_pa = p_up * p_drop;
            let cyl_p_in = p_up * (p_drop * ve);
            state.cyl_intake_pressure_pa[c] = cyl_p_in;

            // 3. Charge mass inducted (`0x00518387..0x005183fe`).
            let v_eff = fast_pow_5_7(p_drop * ve) * v_cyl;
            let dm_cyl = if cfg.engine.is_turbo {
                let dm = (v_eff / state.intake_chamber.volume.max(1.0e-5)) * state.intake_chamber.mass;
                state.intake_chamber.remove_adiabatic(dm, GAS_R_AIR);
                dm
            } else {
                v_eff * rho_amb
            };
            state.cyl_charge_mass_kg[c] = dm_cyl;

            // 4. Combustion heat release & stochastic misfire (`RBR!0x005184b0..0x005185fb`):
            //    `p_frac = clamp((cyl_p_in - 500) / 4300, 0, 1)`
            //    `misfire_prob = (1.0 - 0.995 * p_frac) + (cyl_dmg / 0.7)^2`
            //    When `rand_u01 <= misfire_prob`, skip combustion and dump unburned fuel to exhaust.
            let m_fuel = 0.1 * dm_cyl;
            let p_frac = ((cyl_p_in - 500.0) / 4300.0).clamp(0.0, 1.0);
            let dmg_ratio = damage.cylinder_damage[c].clamp(0.0, 1.0) / 0.70;
            let misfire_prob = (1.0 - 0.995 * p_frac) + dmg_ratio * dmg_ratio;
            state.lcg_seed = state
                .lcg_seed
                .wrapping_mul(0x0200_0081)
                .wrapping_sub(0x19dc_0be3);
            let rand_u01 = (state.lcg_seed % 100_001) as f32 * 1e-5;
            let cyl_ignited = rand_u01 > misfire_prob;
            let firing = engine_running
                && state.omega_smooth > firing_min_omega
                && state.cyl_firing[c]
                && cyl_ignited;
            state.cyl_stroke_firing[c] = firing;
            if firing {
                state.combustion_heat_accum_j += m_fuel * q_lhv;
                if cfg.engine.als_enabled && als_fac > 1.0 {
                    let m_unburned =
                        m_fuel * als_fac + if als_fac >= 2.0 { 0.0005 } else { 0.0 };
                    let extra = (m_unburned - m_fuel).max(0.0);
                    state.unburned_exhaust_fuel = (state.unburned_exhaust_fuel + extra).min(2.0);
                    state.als_exhaust_energy_j =
                        (state.als_exhaust_energy_j + extra * q_lhv).min(60_000.0);
                }
                // 5. Per-cylinder head-gasket overheat wear (`0x0050d870`, called at `0x005185fe`):
                //    `0x0050d6f0(0.95)` writes `cyl.burn = 0.90` on firing (`0.6*0.9 + 0.4 = 0.94`),
                //    `0.0` on non-firing (`0.40`).
                let t_block_k = state.engine_temp_k.max(state.engine_coolant_temp_k);
                if t_block_k > 400.0 && cyl_p_in > 0.0 {
                    let _ = step_cylinder_gasket_wear(
                        t_block_k,
                        0.94 * cyl_p_in,
                        &mut damage.cylinder_damage[c],
                        &mut state.cyl_gasket_survival[c],
                        &mut state.lcg_seed,
                        dur,
                    );
                }
            } else if engine_running && m_fuel > 0.0 {
                let m_unburned = m_fuel * als_fac.max(1.0)
                    + if cfg.engine.als_enabled && als_fac >= 2.0 {
                        0.0005
                    } else {
                        0.0
                    };
                state.unburned_exhaust_fuel = (state.unburned_exhaust_fuel + m_unburned).min(2.0);
                let t_block_k = state.engine_temp_k.max(state.engine_coolant_temp_k);
                if t_block_k > 400.0 && cyl_p_in > 0.0 {
                    let _ = step_cylinder_gasket_wear(
                        t_block_k,
                        0.40 * cyl_p_in,
                        &mut damage.cylinder_damage[c],
                        &mut state.cyl_gasket_survival[c],
                        &mut state.lcg_seed,
                        dur,
                    );
                }
            }
        }
    }
}

/// Evaluates RBR's parallel engine oil gallery hydraulic network, sump oil leakage, oil-starvation
/// cylinder friction, and high-temperature friction loss torque (`RBR!0x0050d410`, `0x0050e9f0`,
/// `0x00518b20`, `0x0050e660`).
///
/// Returns positive friction drag torque (N·m) opposing crankshaft rotation.
///
/// Provenance: rbr_sse_non4gb:0x0050d410, rbr_sse_non4gb:0x0050e9f0, rbr_sse_non4gb:0x00518b20, rbr_sse_non4gb:0x0050e660
pub fn step_engine_oil_network(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &mut VehicleDamageState,
    dt: f32,
) -> f32 {
    let th = &cfg.engine.thermal;

    // 1. Oil pump volumetric output (`RBR!0x0050d410`): zero if sump is empty or engine stopped.
    let pump_flow = if damage.oil_level > 0.0 && state.engine_omega > 0.0 {
        (th.oil_pump_output * state.engine_omega).abs()
    } else {
        0.0
    };

    // 2. Parallel gallery hydraulic resistance (`RBR!0x0050e9f0`):
    //    `R_i = lerp(MaxOilGalleryFlowPressure_i, MinOilGalleryFlowPressure_i, cyl_dmg_i)`
    //    `R_eff = 1 / sum(1 / R_i)` (including turbo oil gallery when turbocharged).
    let mut cyl_r = [0.0f32; 4];
    let mut inv_r_sum = 0.0f32;
    for (i, r_slot) in cyl_r.iter_mut().enumerate() {
        let dmg = damage.cylinder_damage[i].clamp(0.0, 1.0);
        let r_i = (th.cyl_oil_max_pressure[i]
            + (th.cyl_oil_min_pressure[i] - th.cyl_oil_max_pressure[i]) * dmg)
            .max(100.0);
        *r_slot = r_i;
        inv_r_sum += 1.0 / r_i;
    }
    let turbo_r = if cfg.engine.is_turbo {
        // Retail `RBR!0x0050eb1a`: reads `[CEngine::CDamage + 0x70]` (`turbo_oil_damage`).
        let tdmg = damage.turbo_oil_damage.clamp(0.0, 1.0);
        let r_t = (th.turbo_oil_max_pressure
            + (th.turbo_oil_min_pressure - th.turbo_oil_max_pressure) * tdmg)
            .max(100.0);
        inv_r_sum += 1.0 / r_t;
        Some(r_t)
    } else {
        None
    };
    let r_eff = if inv_r_sum > 1e-12 {
        1.0 / inv_r_sum
    } else {
        0.0
    };

    // 3. Gallery pressure, per-gallery flows, and sump oil drain (`RBR!0x00518b20` / `0x00518b39`).
    //    `effective_flow = pump_flow * [CEngine::CDamage + 0x5c]` (`oil_pump_health`).
    let oil_pump_health = damage.oil_pump_health.clamp(0.0, 1.0);
    let effective_flow = pump_flow * oil_pump_health;
    let oil_pressure = r_eff * effective_flow;
    state.oil_pressure_pa = oil_pressure;

    let mut cyl_flow = [0.0f32; 4];
    let mut oil_leak = pump_flow - (1.0 - damage.oil_sump_damage.clamp(0.0, 1.0)) * effective_flow;
    for i in 0..4 {
        let flow_i = oil_pressure / cyl_r[i];
        cyl_flow[i] = flow_i;
        oil_leak += flow_i * damage.cylinder_damage[i].clamp(0.0, 1.0);
    }
    if let Some(r_t) = turbo_r {
        // Retail `RBR!0x00518c90`: reads `[CEngine::CDamage + 0x70]` (`turbo_oil_damage`).
        let flow_t = oil_pressure / r_t;
        oil_leak += flow_t * damage.turbo_oil_damage.clamp(0.0, 1.0);
    }
    if oil_leak > 0.0 && th.oil_capacity_l > 0.0 && dt.is_finite() && dt > 0.0 {
        damage.oil_level = (damage.oil_level - (oil_leak * dt) / th.oil_capacity_l).clamp(0.0, 1.0);
    }

    // 4. Oil-starvation cylinder friction & high-temperature friction loss (`RBR!0x0050e660`).
    let mut friction_nm = 0.0f32;
    if pump_flow > 1.0e-5 {
        let inv_pump = 1.0 / pump_flow;
        for (flow_i, &min_pct) in cyl_flow.iter().zip(&th.cyl_oil_min_flow_pct) {
            let flow_ratio = ((flow_i * inv_pump) / min_pct.max(0.01)).clamp(0.0, 1.0);
            friction_nm += (1.0 - flow_ratio) * th.cyl_oil_friction_coeff;
        }
    } else if state.engine_omega.abs() > 1.0 && damage.oil_level <= 1.0e-5 {
        friction_nm += 4.0 * th.cyl_oil_friction_coeff;
    }

    if state.engine_temp_k > th.friction_loss_temp_k {
        friction_nm += (state.engine_temp_k - th.friction_loss_temp_k) * th.high_temp_friction_coeff;
    }

    state.oil_friction_torque_nm = friction_nm;
    friction_nm
}

/// Retail `rbr_sse_non4gb:0x00518610` (`rbr_engine_thermostat_circulation_step`): executes the
/// two-parcel radiator <-> engine coolant swap via `rbr_coolant_fluid_mix` (`0x0052e460`), losing
/// `10% * rad_dmg` of returning Parcel B mass whenever radiator mass exceeds
/// `lerp(m_rad_min, m_rad_hi, 1.0 - rad_dmg)`.
///
/// Provenance: rbr_sse_non4gb:0x00518610, rbr_sse_non4gb:0x0052e460
pub fn step_thermostat_circulation(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &VehicleDamageState,
    dt_cool: f32,
) {
    let th = &cfg.engine.thermal;
    let m_eng_max = th.engine_coolant_mass_kg.max(0.1);
    let m_rad_cap = th.radiator_coolant_mass_kg.max(th.radiator_coolant_mass_max_kg).max(0.5);
    let m_rad_min = th.radiator_coolant_mass_min_kg.clamp(0.0, m_rad_cap);
    let m_rad_hi = th.radiator_coolant_mass_max_kg.clamp(m_rad_min + 1.0e-4, m_rad_cap);

    let m_from_rad = (th.water_pump_flow_kg_s * dt_cool)
        .min(state.radiator_coolant_mass_kg.max(0.0))
        .min(m_eng_max);
    let parcel_a_m = m_from_rad;
    let parcel_a_t = state.radiator_coolant_temp_k;
    state.radiator_coolant_mass_kg = (state.radiator_coolant_mass_kg - m_from_rad).max(0.0);

    let space = (m_eng_max - state.engine_coolant_mass_kg).max(0.0);
    let m_from_eng = (m_from_rad - space).clamp(0.0, m_from_rad.min(state.engine_coolant_mass_kg.max(0.0)));
    let mut parcel_b_m = m_from_eng;
    let parcel_b_t = state.engine_coolant_temp_k;
    state.engine_coolant_mass_kg = (state.engine_coolant_mass_kg - m_from_eng).max(0.0);

    // Punctured radiator leak (`0x005186e1..0x005187d0`, `0x0050f010`).
    let rad_dmg = damage.radiator_damage.clamp(0.0, 1.0);
    let m_leak_thresh = m_rad_min + (1.0 - rad_dmg) * (m_rad_hi - m_rad_min);
    if rad_dmg > 0.0 && state.radiator_coolant_mass_kg > m_leak_thresh {
        state.radiator_leak_rate_kg_s = if dt_cool > 1.0e-6 {
            (rad_dmg / dt_cool) * m_from_eng
        } else {
            0.0
        };
        parcel_b_m *= 1.0 - 0.1 * rad_dmg;
    } else {
        state.radiator_leak_rate_kg_s = 0.0;
    }

    coolant_fluid_mix(
        parcel_a_m,
        parcel_a_t,
        &mut state.engine_coolant_mass_kg,
        &mut state.engine_coolant_temp_k,
    );
    coolant_fluid_mix(
        parcel_b_m,
        parcel_b_t,
        &mut state.radiator_coolant_mass_kg,
        &mut state.radiator_coolant_temp_k,
    );
    state.engine_coolant_mass_kg = state.engine_coolant_mass_kg.clamp(0.0, m_eng_max);
    state.radiator_coolant_mass_kg = state.radiator_coolant_mass_kg.clamp(0.0, m_rad_cap);
}

/// Retail `rbr_sse_non4gb:0x00518890` (`rbr_engine_cooling_thermostat_radiator`) + `0x00518610`
/// + `0x0052e460` + `0x0052e400` + `0x00518b20` + `NGP!0x1004d360` (live ISA ambient air).
///
/// Provenance: rbr_sse_non4gb:0x00518890, rbr_sse_non4gb:0x00518610, rbr_sse_non4gb:0x0052e460,
/// rbr_sse_non4gb:0x0052e400, rbr_sse_non4gb:0x00518b20, ngp_dll:0x1004d360
#[allow(clippy::too_many_arguments)]
fn step_engine_cooling(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &mut VehicleDamageState,
    _engine_torque_nm: f32,
    _throttle: f32,
    engine_firing: bool,
    car_speed_mps: f32,
    ambient_temp_k: f32,
    dt: f32,
) {
    if !dt.is_finite() || dt <= 0.0 {
        return;
    }
    let th = &cfg.engine.thermal;
    let amb_k = if ambient_temp_k.is_finite() {
        ambient_temp_k.clamp(200.0, 360.0)
    } else {
        293.15
    };
    let q_comb_j = state.combustion_heat_accum_j.max(0.0);
    state.combustion_heat_accum_j = 0.0;

    let m_eng_max = th.engine_coolant_mass_kg.max(0.1);
    let m_rad_cap = th
        .radiator_coolant_mass_kg
        .max(th.radiator_coolant_mass_max_kg)
        .max(0.5);
    let m_rad_min = th.radiator_coolant_mass_min_kg.clamp(0.0, m_rad_cap);
    let m_rad_hi = th
        .radiator_coolant_mass_max_kg
        .clamp(m_rad_min + 1.0e-4, m_rad_cap);

    // 1. Block -> jacket coolant heat transfer (`0x005188a9..0x00518906`).
    let eng_cool_m = if state.engine_coolant_mass_kg.is_finite() {
        state.engine_coolant_mass_kg.clamp(0.0, m_eng_max)
    } else {
        m_eng_max
    };
    state.engine_coolant_mass_kg = eng_cool_m;
    let q_e2c_j = if eng_cool_m > 0.001 {
        let q = (state.engine_temp_k - state.engine_coolant_temp_k)
            * th.heat_transfer_coeff
            * th.coolant_duct_area
            * dt;
        state.engine_coolant_temp_k += q / (COOLANT_CP_J_KG_K * eng_cool_m);
        q
    } else {
        0.0
    };

    // 2. Engine block temperature (`0x00518906..0x00518933`, `c_p_eng = 450 J/(kg·K)`),
    //    preserving tiny `12 W/K` passive ambient loss so dry parked blocks cool cleanly (`D2-R3-1`).
    let c_eng = (th.engine_mass_kg * ENGINE_BLOCK_CP_J_KG_K).max(2_000.0);
    let q_eng_to_air_j = 12.0 * (state.engine_temp_k - amb_k) * dt;
    state.engine_temp_k =
        (state.engine_temp_k + (q_comb_j - q_e2c_j - q_eng_to_air_j) / c_eng).clamp(amb_k, 1_200.0);
    if eng_cool_m <= 0.001 {
        let q_cool_air_j = 12.0 * (state.engine_coolant_temp_k - amb_k) * dt;
        state.engine_coolant_temp_k =
            (state.engine_coolant_temp_k - q_cool_air_j / (0.25 * COOLANT_CP_J_KG_K))
                .clamp(amb_k, 600.0);
    }

    // 3. Radiator -> ISA ambient air rejection (`0x00518933..0x00518a64`, `NGP!0x1004d360`).
    let rad_m = if state.radiator_coolant_mass_kg.is_finite() {
        state.radiator_coolant_mass_kg.clamp(0.0, m_rad_cap)
    } else {
        m_rad_cap
    };
    state.radiator_coolant_mass_kg = rad_m;
    if rad_m > 0.001 {
        let v_fwd = car_speed_mps.max(0.0);
        let h_air = th.base_air_cooling + th.velocity_air_cooling * v_fwd;
        let fill = ((rad_m - m_rad_min) / (m_rad_hi - m_rad_min).max(1.0e-4)).clamp(0.0, 1.0);
        let q_r2a_j = (state.radiator_coolant_temp_k - amb_k) * h_air * (fill * th.radiator_area) * dt;
        state.radiator_coolant_temp_k = (state.radiator_coolant_temp_k
            - q_r2a_j / (COOLANT_CP_J_KG_K * rad_m))
            .clamp(amb_k, 600.0);
    }

    // 4. Thermostat two-parcel circulation gate (`0x00518a64..0x00518a83` -> `0x00518610`).
    if state.engine_coolant_temp_k > th.thermostat_open_k && damage.water_pump_intact {
        step_thermostat_circulation(cfg, state, damage, dt);
    } else {
        state.radiator_leak_rate_kg_s = 0.0;
    }

    // 5. Pressurized coolant boil-off at `413.0 K` / `L_vap = 2.5e6` on BOTH parcels (`0x0052e400`).
    let _ = coolant_boiloff(
        &mut state.radiator_coolant_mass_kg,
        &mut state.radiator_coolant_temp_k,
    );
    let _ = coolant_boiloff(
        &mut state.engine_coolant_mass_kg,
        &mut state.engine_coolant_temp_k,
    );
    state.engine_coolant_temp_k = state.engine_coolant_temp_k.clamp(amb_k, 600.0);
    state.radiator_coolant_temp_k = state.radiator_coolant_temp_k.clamp(amb_k, 600.0);
    // Retail `RBR!0x00518890`/`0x00518b20` contain no synthetic `engine_health` overheat drain:
    // overheating destroys the engine strictly via head-gasket cylinder wear (`0x0050d870`) and
    // hot oil-starvation friction (`0x0050e660`).
    let _ = engine_firing;
}

/// Evaluates retail `RBR!0x0050e520` / `0x0051850b` unburned exhaust fuel reservoir and LCG
/// backfire pop trigger (fed by ALS lifted-throttle afterburn, high-RPM overrun, and rev-limiter
/// cut cylinders), consuming the reservoir and arming a cooldown on each pop.
///
/// Provenance: rbr_sse_non4gb:0x0050e520, rbr_sse_non4gb:0x0051845e, rbr_sse_non4gb:0x0051850b
fn step_exhaust_backfire(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    engine_running: bool,
    throttle: f32,
    dt: f32,
) {
    state.cyl_backfire = [false; 4];
    state.als_backfire_active = false;
    state.als_backfire_intensity = 0.0;
    if !engine_running || !dt.is_finite() || dt <= 0.0 {
        state.unburned_exhaust_fuel = 0.0;
        state.backfire_elapsed_s = 0.0;
        state.backfire_next_roll_s = 0.0;
        state.als_exhaust_energy_j = 0.0;
        return;
    }

    // Exact retail `rbr_sse_non4gb:0x0050e520` backfire pop roll:
    // if `fuel > 0.0`: when `elapsed > next_roll`, roll LCG `(seed * 0x02000081 - 0x19dc0be3) % 100001 * 1e-5`,
    // increment `next_roll += 0.1`, compare against `min(elapsed * 40.0, 1.0) * min(fuel * 999.9999, 0.9)`,
    // and on pop output `intensity = min(fuel * 50.0, 1.0)` and clear `(fuel, elapsed, next_roll)`.
    // (Fuel reservoir `[eng+0x10]` is populated per cylinder firing by `step_engine_intake_thermo` `0x0051845e`.)
    let _ = (cfg, throttle);
    if state.unburned_exhaust_fuel > 0.0 {
        if state.backfire_elapsed_s > state.backfire_next_roll_s {
            state.lcg_seed = state
                .lcg_seed
                .wrapping_mul(0x0200_0081)
                .wrapping_sub(0x19dc_0be3);
            let r01 = (state.lcg_seed % 100_001) as f32 * 1e-5;
            let threshold = (state.backfire_elapsed_s * 40.0).min(1.0)
                * (state.unburned_exhaust_fuel * 999.9999).min(0.9);
            state.backfire_next_roll_s += 0.1;
            if r01 < threshold {
                let cyl = usize::from(state.backfire_cyl_cursor) & 3;
                state.backfire_cyl_cursor = state.backfire_cyl_cursor.wrapping_add(1) & 3;
                state.cyl_backfire[cyl] = true;
                state.als_backfire_active = true;
                state.als_backfire_intensity = (state.unburned_exhaust_fuel * 50.0).min(1.0);
                state.unburned_exhaust_fuel = 0.0;
                state.backfire_elapsed_s = 0.0;
                state.backfire_next_roll_s = 0.0;
                return;
            }
        }
        state.backfire_elapsed_s += dt;
    } else {
        state.backfire_elapsed_s = 0.0;
        state.backfire_next_roll_s = 0.0;
    }
}

/// Inputs to one full Pillar 2/3 powertrain, active diff, brake thermal, cooling, and hydrolock step.
#[derive(Debug, Clone, Copy)]
pub struct PowertrainStepInput {
    pub wheel_omega: [f32; 4],
    pub car_speed_mps: f32,
    pub altitude_m: f32,
    /// Weather / time-of-day ambient temperature delta relative to ISA baseline (K).
    pub ambient_temp_offset_k: f32,
    /// Submerged water depth under chassis floor from `.col` water volumes (m; `> 0.48 m` risks hydrolock).
    pub water_depth_m: f32,
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub clutch: f32,
    pub auto_clutch: bool,
    /// Ignition starter button held (`NGP.dll!0x10045770`).
    pub ignition_starter: bool,
    /// Direct H-shifter gear gate (`Some(0)` Reverse, `Some(1)` Neutral, `Some(2..=7)` Gears 1..6;
    /// `None` for sequential/automatic mode — `RBR!0x00537a80` `RPL_FLAG_DIRECT_GEAR`).
    pub direct_gear: Option<usize>,
    pub dt: f32,
}

impl Default for PowertrainStepInput {
    fn default() -> Self {
        Self {
            wheel_omega: [0.0; 4],
            car_speed_mps: 0.0,
            altitude_m: 0.0,
            ambient_temp_offset_k: 0.0,
            water_depth_m: 0.0,
            throttle: 0.0,
            brake: 0.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_clutch: true,
            ignition_starter: false,
            direct_gear: None,
            dt: 1.0 / 300.0,
        }
    }
}

/// Exact retail `CEngine::IsAlive` omega threshold (`RBR!0x0050ecfe` patched by
/// `NGP.dll!0x1004b33c..0x1004b37c` & `0x100f55e3`, `A2-O4-4`):
/// `0.375 * idle_omega` unclamped when `is_ngp_engine`, else vanilla `40.0 rad/s`.
#[must_use]
pub fn engine_alive_omega_thresh(cfg: &CarPhysicsConfig) -> f32 {
    if cfg.engine.is_ngp_engine {
        0.375 * cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM
    } else {
        40.0
    }
}

/// Advances the full NGP 7.5 powertrain, turbo/ALS, dog-box shift actuator, clutch lock/slip,
/// active VCU differentials, two-layer brake thermal fade/wear, and engine cooling/damage.
///
/// Provenance: ngp_dll:0x1004b9d0, ngp_dll:0x10048e00, ngp_dll:0x10046930, ngp_dll:0x100473b0, ngp_dll:0x10045920, ngp_dll:0x10045770, rbr_sse_non4gb:0x00508570, rbr_sse_non4gb:0x0050ecf0, rbr_sse_non4gb:0x005376e0, rbr_sse_non4gb:0x005375b0, rbr_sse_non4gb:0x00517d30, rbr_sse_non4gb:0x00518890
pub fn step_powertrain(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &mut VehicleDamageState,
    input: PowertrainStepInput,
) -> DrivetrainOutput {
    if !input.dt.is_finite() || input.dt <= 0.0 {
        return DrivetrainOutput {
            engine_omega: state.engine_omega,
            engine_rpm: state.engine_omega * RPM_PER_RAD_PER_SEC,
            engine_torque_nm: 0.0,
            transmitted_clutch_torque_nm: 0.0,
            boost_bar: state.boost_bar,
            wheel_drive_torque: [0.0; 4],
            wheel_brake_torque_max: [0.0; 4],
            wheel_reflected_inertia: [0.0; 4],
        };
    }
    let finite_or = |v: f32, def: f32| if v.is_finite() { v } else { def };
    let dt = input.dt.clamp(1e-5, 0.05);
    let throttle = finite_or(input.throttle, 0.0).clamp(0.0, 1.0);
    let brake = finite_or(input.brake, 0.0).clamp(0.0, 1.0);
    let handbrake = finite_or(input.handbrake, 0.0).clamp(0.0, 1.0);
    let clutch_in = finite_or(input.clutch, 0.0).clamp(0.0, 1.0);
    let car_speed_mps = finite_or(input.car_speed_mps, 0.0);
    let altitude_m = finite_or(input.altitude_m, 0.0);
    let ambient_offset_k = finite_or(input.ambient_temp_offset_k, 0.0).clamp(-60.0, 60.0);
    let water_depth_m = finite_or(input.water_depth_m, 0.0).max(0.0);
    let wheel_omega = [
        finite_or(input.wheel_omega[0], 0.0),
        finite_or(input.wheel_omega[1], 0.0),
        finite_or(input.wheel_omega[2], 0.0),
        finite_or(input.wheel_omega[3], 0.0),
    ];

    let (isa_temp_k, pressure_pa, air_density_base) = isa_atmosphere(altitude_m);
    let ambient_temp_k = (isa_temp_k + ambient_offset_k).clamp(243.15, 325.0);
    let air_density = air_density_base * (isa_temp_k / ambient_temp_k);
    let density_ratio = (air_density / NGP_REF_AIR_DENSITY).clamp(0.55, 1.25);

    // Exact `NGP!0x10048e00` / `0x10046930` vs retail VCU `RBR!0x00537b85..0x00537b99` (`RP2-4`):
    // - Non-Active (mechanical/viscous/spool) center diffs use strict `handbrake > release`.
    // - Active center diff (`DiffType::Active`) uses retail VCU `comiss release, handbrake; jbe`,
    //   zeroing `center_active_lock_nm` whenever `handbrake >= release` (so `release == 1.0` releases at 1.0).
    let hb_decoupled = cfg.drive.drivetrain == DrivetrainType::Awd
        && handbrake > cfg.drive.center_diff_handbrake_release;
    let hb_active_center_released = cfg.drive.drivetrain == DrivetrainType::Awd
        && cfg.drive.center_diff.kind == DiffType::Active
        && handbrake >= cfg.drive.center_diff_handbrake_release;

    // Driven axle speed (`NGP.dll!0x100462ef..0x10046366`, `RBR!0x005067e6..0x00506810`, `A2-O5-1`):
    // retail computes symmetric wheel-count-weighted axle speed `0.5 * (omega_front + omega_rear)`
    // for AWD propshaft/clutch speed regardless of `TorqueSplit_NGP` (matching `vcu_omega` below).
    let omega_front = 0.5 * (wheel_omega[0] + wheel_omega[1]);
    let omega_rear = 0.5 * (wheel_omega[2] + wheel_omega[3]);
    let omega_driven = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => omega_front,
        DrivetrainType::Rwd => omega_rear,
        DrivetrainType::Awd => 0.5 * (omega_front + omega_rear),
    };

    // 1. Direct H-shifter gate (`RBR!0x00537a80` `RPL_FLAG_DIRECT_GEAR`) + sequential dog-box
    //    shift actuator (`RBR!0x00508570`) + missed-shift gearbox wear & 50 ms torque cut (`0x00537160`).
    let max_gear_idx = cfg.drive.gear_ratios.len().saturating_sub(1);
    if state.current_gear > max_gear_idx || state.target_gear > max_gear_idx {
        state.current_gear = state.current_gear.min(max_gear_idx);
        state.target_gear = state.target_gear.min(max_gear_idx);
        if state.current_gear == state.target_gear {
            state.gear_engaged = true;
            state.shift_timer_s = 0.0;
        }
    }
    state.last_shift_crunched = false;
    state.last_crunch_amplitude = 0.0;
    state.gear_grinding = false;
    state.gear_grind_intensity = 0.0;
    state.gear_grind_pitch = 0.0;
    // Exact `RBRControls.dll!0x1002f7ea..0x1002f7f0` (`A2-O4-1`): track every engaged non-Neutral
    // gear (including Reverse `0` so `Reverse -> 2nd` evaluates `3 > 0` as an upshift, while
    // passing through Neutral `1` retains the prior gear).
    if state.current_gear != 1 && state.gear_engaged {
        state.last_driven_gear = state.current_gear;
    }
    if cfg.drive.shift_latency_s.is_finite() && cfg.drive.shift_latency_s > 0.0 {
        state.shift_latency_s = cfg.drive.shift_latency_s;
    }
    let cur_held_direct = input.direct_gear.map(|g| g.min(max_gear_idx));
    if !damage.gear_actuator_intact {
        // Retail `RBR!0x0050858a..0x00508595 -> je 0x00508686` (`A2-O4-2`): broken sequential
        // actuator skips all shift progression and freezes `[CDriveState+0x55c]` (`gear_engaged`)
        // as-is (leaving Neutral, mid-shift disengaged, or popped-out gears disengaged).
        state.target_gear = state.current_gear;
        state.shift_timer_s = 0.0;
        state.sync_match_timer_s = 0.0;
        state.grind_grace_timer_s = 0.0;
        state.grind_target_gear = None;
        state.last_committed_gear = None;
    } else if let Some(req_raw) = cur_held_direct {
        // `RBRControls.dll!0x1002f2a8..0x1002f2b7` & `0x1002f7ea..0x1002f7f0`: once a shift is
        // committed into the dog-box actuator (`target_gear == last_committed_gear`), never abort
        // it mid-flight on clutch lift, throttle, or the 50 ms shift torque cut.
        let already_committed_or_engaged = (req_raw == state.current_gear && state.gear_engaged)
            || (state.last_committed_gear == Some(req_raw)
                && state.target_gear == req_raw
                && req_raw != 1);
        let use_clutch_bite = state.clutch_bite_mode != ClutchBiteMode::Normal
            && !input.auto_clutch
            && (req_raw == 0 || req_raw >= 2)
            && !already_committed_or_engaged;
        if use_clutch_bite {
            // Exact `RBRControls.dll!0x1002f3ed..0x1002f41f` (`A2-O3-2`): if `|total_ratio| < 1e-4`
            // (neutral/invalid ratio), expected shaft RPM is `0.0`; otherwise keep signed expected RPM
            // with NO synthetic `>= 300.0` floor and NO clutchless Reverse standstill bypass.
            let total_ratio = cfg.drive.total_ratio(req_raw);
            let signed_expected_rpm = if total_ratio.abs() >= 1e-4 {
                omega_driven * total_ratio * RPM_PER_RAD_PER_SEC
            } else {
                0.0
            };
            let engine_rpm = state.engine_omega.max(0.0) * RPM_PER_RAD_PER_SEC;
            {
                if state.grind_target_gear != Some(req_raw) {
                    state.sync_match_timer_s = 0.0;
                    state.grind_grace_timer_s = 0.0;
                    state.grind_target_gear = Some(req_raw);
                    if state.last_committed_gear != Some(req_raw) {
                        state.last_committed_gear = None;
                    }
                }
                let thresh = if state.clutch_bite_threshold.is_finite() {
                    state.clutch_bite_threshold.clamp(0.05, 0.95)
                } else {
                    0.50
                };
                // Exact `RBRControls.dll!0x1002f220..0x1002f22f` strict `seta` clutch check.
                let clutch_ok = clutch_in > thresh;
                let is_upshift = req_raw > state.last_driven_gear;
                // Exact `RBRControls.dll!0x1002f430..0x1002f767` (`A2-O3-2`): all gears (including
                // Reverse `req_raw == 0`) evaluate the same clutch/rev-match windows with no `>= 300`
                // floor and no clutchless Reverse standstill bypass.
                let matched = match state.clutch_bite_mode {
                    ClutchBiteMode::Synchro => {
                        if is_upshift {
                            clutch_ok
                                || (engine_rpm >= 0.90 * signed_expected_rpm
                                    && engine_rpm <= 1.05 * signed_expected_rpm
                                    && throttle <= 0.50)
                        } else {
                            clutch_ok
                                || (engine_rpm >= 0.98 * signed_expected_rpm
                                    && engine_rpm <= 1.25 * signed_expected_rpm)
                        }
                    }
                    ClutchBiteMode::Dogbox => {
                        if is_upshift {
                            clutch_ok
                                || (engine_rpm >= 0.60 * signed_expected_rpm
                                    && engine_rpm <= 1.60 * signed_expected_rpm
                                    && throttle <= 0.50)
                        } else {
                            clutch_ok
                                || (engine_rpm >= 0.80 * signed_expected_rpm
                                    && engine_rpm <= 1.80 * signed_expected_rpm)
                        }
                    }
                    ClutchBiteMode::Normal => true,
                };
                if matched {
                    state.grind_grace_timer_s = 0.0;
                    state.sync_match_timer_s += dt;
                    let commit_ready = match state.clutch_bite_mode {
                        ClutchBiteMode::Synchro => state.sync_match_timer_s > 0.004,
                        ClutchBiteMode::Dogbox | ClutchBiteMode::Normal => true,
                    };
                    if commit_ready {
                        state.request_shift(req_raw);
                        // Rev-matched / clutched shift succeeded cleanly — do not trigger legacy crunch.
                        state.shift_crunch_charged = true;
                        state.last_committed_gear = Some(req_raw);
                        if req_raw != 1 {
                            state.last_driven_gear = req_raw;
                        }
                        state.grind_target_gear = None;
                        state.sync_match_timer_s = 0.0;
                    }
                } else {
                    state.sync_match_timer_s = 0.0;
                    state.grind_grace_timer_s += dt;
                    state.last_committed_gear = None;
                    // Reject miss-shift into Neutral until driver clutches or rev-matches.
                    // Exact `RBRControls.dll!0x1002f483..0x1002f7d8` (`A2-O3-2`): failed Synchro/
                    // Dogbox gates play grind audio only and NEVER call `apply_gear_crunch_wear`.
                    // `A2-O4-3`: dropping to Neutral also clears any prior torque-overload pop-out latch.
                    state.current_gear = 1;
                    state.target_gear = 1;
                    state.gear_engaged = false;
                    state.gear_popped_out = false;
                    state.gear_popout_rattle_rads = 0.0;
                    state.shift_timer_s = 0.0;
                    state.shift_crunch_charged = false;
                    let grind_active = match state.clutch_bite_mode {
                        ClutchBiteMode::Synchro => true,
                        ClutchBiteMode::Dogbox => state.grind_grace_timer_s > 0.010,
                        ClutchBiteMode::Normal => false,
                    };
                    if grind_active {
                        let diff_rpm = (signed_expected_rpm - engine_rpm).abs();
                        if diff_rpm > 200.0 {
                            let intensity = ((diff_rpm - 200.0) / 1500.0).clamp(0.15, 1.0);
                            state.gear_grinding = true;
                            state.gear_grind_pitch = compute_gear_grind_pitch(diff_rpm);
                            state.gear_grind_intensity = intensity;
                        }
                    }
                }
            }
        } else {
            state.sync_match_timer_s = 0.0;
            state.grind_grace_timer_s = 0.0;
            state.grind_target_gear = None;
            if req_raw == 1 || state.last_committed_gear != Some(req_raw) {
                state.last_committed_gear = None;
            }
            let _ = state.admit_gear_request(
                cfg,
                damage,
                req_raw,
                car_speed_mps,
                omega_driven,
                clutch_in,
                input.auto_clutch,
                true,
            );
        }
    } else {
        state.sync_match_timer_s = 0.0;
        state.grind_grace_timer_s = 0.0;
        state.grind_target_gear = None;
        state.last_committed_gear = None;
    }

    if state.torque_cut_timer_s > 0.0 {
        state.torque_cut_timer_s = (state.torque_cut_timer_s - dt).max(0.0);
    }
    state.held_direct_gear = cur_held_direct;
    state.last_rejected_gear = None;
    state.queued_reverse_rejected_pending_tick = false;
    state.pending_reverse_wear_charged = false;
    let mut shift_completed_exempt = false;
    if !damage.gear_actuator_intact {
        // Retail `RBR!0x00508590 -> je 0x00508686` (`A2-O4-2`): never force `gear_engaged = true`.
        state.target_gear = state.current_gear;
        state.shift_timer_s = 0.0;
    } else if state.current_gear != state.target_gear
        || (!state.gear_engaged && !state.gear_popped_out)
    {
        state.gear_popped_out = false;
        // Settle both queued and held rejected-Reverse drops into Neutral identically (`last_rejected_gear`
        // only latches crunch wear so a held gate doesn't re-charge wear every tick).
        // Index per-gear `gear_health[target_gear]` so stripping one gear (e.g. Reverse) does not
        // slow shifts into healthy forward gears, while preserving legacy uniform `gearbox_health` edits (`D2-9`).
        let any_per_gear = damage
            .gear_health
            .iter()
            .any(|&h| h.is_finite() && h < 0.9999);
        let eff_gear_health = if any_per_gear {
            damage.gear_health[state.target_gear.min(9)]
        } else {
            damage.gearbox_health
        };
        let gb_wear_slow = 1.0 + 1.8 * (1.0 - eff_gear_health.clamp(0.15, 1.0));
        let t_dis = cfg.drive.gear_disengage_time_s * gb_wear_slow;
        let t_total =
            (cfg.drive.gear_disengage_time_s + cfg.drive.gear_engage_time_s) * gb_wear_slow;
        state.shift_timer_s += dt;
        if state.shift_timer_s >= t_total {
            shift_completed_exempt = state.shift_crunch_charged;
            // Unclutched manual sequential/H shift into gear (including Reverse `0`, `R1-A2-4`) under
            // heavy mismatch wears gearbox (skipped if admission already charged crunch for this shift).
            if !input.auto_clutch
                && state.current_gear != state.target_gear
                && (state.target_gear == 0 || state.target_gear >= 2)
                && clutch_in < 0.35
                && !state.shift_crunch_charged
            {
                let target_shaft = omega_driven * cfg.drive.total_ratio(state.target_gear);
                let mismatch = (state.engine_omega - target_shaft).abs();
                if mismatch > 140.0 {
                    let amp = apply_gear_crunch_wear(
                        cfg,
                        damage,
                        state.target_gear,
                        mismatch,
                        0.85,
                        &mut state.lcg_seed,
                    );
                    state.last_shift_crunched = true;
                    state.last_crunch_amplitude = amp;
                    shift_completed_exempt = true;
                }
            }
            state.current_gear = state.target_gear;
            state.gear_engaged = true;
            state.gear_sync_dirty = true;
            state.shift_timer_s = 0.0;
            state.shift_crunch_charged = false;
            if state.current_gear == 0 {
                state.last_rejected_gear = None;
                state.pending_reverse_wear_charged = false;
            }
        } else if state.shift_timer_s >= t_dis {
            if state.gear_engaged {
                state.gear_sync_dirty = true;
            }
            state.gear_engaged = false;
        }
    } else if !state.gear_popped_out {
        state.gear_engaged = true;
    }

    // 2. Over-rev oil drain (`NGP!0x1004ba6a..0x1004baad`: drains `[+0x58]` `oil_level` at
    //    `0.05 * dt` when `|omega| > 1.05 * rev_limit`, then kills engine `+0x74 = 0` & fires
    //    `CSigEngineFire(1.0)` when `oil_level < 0.101`), deep-water intake hydrolock, and oil gallery.
    let rev_limit = cfg.engine.rpm_limit * RAD_PER_SEC_PER_RPM;
    if state.engine_omega.abs() > rev_limit * 1.05 {
        damage.oil_level = (damage.oil_level - 0.05 * dt).clamp(0.0, 1.0);
    }
    // Exact `NGP.dll!0x1004b33c..0x1004b37c` -> `RBR!0x0050ecfe` (`A2-O4-4`): alive omega
    // threshold is `0.375 * idle_omega` unclamped when `is_ngp_engine`, else vanilla `40.0 rad/s`.
    let alive_omega_thresh = engine_alive_omega_thresh(cfg);
    // Retail RBR 1.02 + NGP 7.5 (`A2-O2-6`): no water intake sputter or engine hydrolock.
    let _ = water_depth_m;
    state.water_intake_load = 0.0;
    damage.hydrolocked = false;
    let water_sputter_mult = 1.0f32;

    let oil_friction_drag_nm = step_engine_oil_network(cfg, state, damage, dt);
    if damage.oil_level < 0.101 && damage.engine_alive {
        damage.engine_alive = false;
        damage.engine_fire_triggered = true;
    }
    // Exact retail `CEngine::IsAlive` (`RBR!0x0050ecf0..0x0050ed5d` + NGP `0x0050ecfe`):
    // spinning engines stay alive above `alive_omega_thresh` unless permanently killed (`!engine_alive`);
    // stalled engines require `oil_pump >= 0.10`, `oil_level >= 0.10`, `< 3` dead cyls.
    let blown_cyls = damage.cylinder_damage.iter().filter(|&&d| d > 0.70).count();
    let engine_alive = damage.engine_alive
        && (state.omega_smooth > alive_omega_thresh
            || (damage.oil_pump_health >= 0.10 && damage.oil_level >= 0.10 && blown_cyls < 3));

    // 3. Stall ring & NGP starter motor (`NGP!0x1004b9d0`, `0x1000199b` 107-sample ring at
    //    `MaxTimeStep = 1/720 s` -> `0.148611 s`, `0x10045770`, `A2-O1-5`).
    //    In manual-clutch mode (`!auto_clutch`), a stalled engine requires holding the Ignition
    //    Starter button (`ignition_starter = true`) to crank at `80 Nm` (`0x10045770`).
    let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
    // Exact `NGP.dll!0x1004ade0..0x1004ae49` (`A2-O5-6`): `DAT_10185aa4` (`stall_omega`) is
    // `0.5 * idle_omega` ONLY when `EngineType_NGP & 2 != 0`; otherwise vanilla `40.0 rad/s`.
    let stall_omega = if (cfg.engine.engine_type_ngp & 2) != 0 {
        idle_omega * 0.5
    } else {
        40.0
    };
    if state.engine_omega < stall_omega {
        // Respect any external pre-stall initialization on `state.low_rpm_steps`.
        if (state.low_rpm_steps as f32) > state.low_rpm_steps_f + 1.0 {
            state.low_rpm_steps_f = state.low_rpm_steps as f32;
        }
        state.low_rpm_steps_f = (state.low_rpm_steps_f + (dt * 720.0).max(0.0)).min(1_000_000.0);
        state.low_rpm_steps = state.low_rpm_steps_f.floor() as u32;
        if state.low_rpm_steps_f >= 107.0 {
            state.stalled = true;
        }
    } else {
        state.low_rpm_steps = 0;
        state.low_rpm_steps_f = 0.0;
        if engine_alive {
            state.stalled = false;
        }
    }
    // Exact `NGP.dll!0x10045770..0x1004591a` (hooks `RBR!0x00507a3d` -> `0x00506c90`, `A2-O3-1`):
    // cranking is gated strictly on `ignition_starter` (`[CDrive+0x50] != 0`, dropping vanilla's
    // Neutral+throttle branch) within a single `0.5 s < hold <= 2.5 s` window; hold timer resets
    // ONLY when `ignition_starter` is released (never auto-cranking or loop-resetting past `2.5 s`).
    let wants_crank = input.ignition_starter;
    if wants_crank {
        state.starter_hold_s = (state.starter_hold_s + dt).min(10.0);
    } else {
        state.starter_hold_s = 0.0;
    }
    let in_starter_window = state.starter_hold_s > 0.5 && state.starter_hold_s <= 2.5;
    // Exact `RBR!0x00506c90..0x00506d75` + `NGP.dll!0x10045770..0x100458e4` (`A2-O2-9`, `A2-R2-1`):
    // starter cranks whenever `starter_intact` (`[CDrive::CDamage + 0x7c]`) and `battery_health > 0.0`
    // (`[CDrive::CDamage + 0x8c]`), linearly scaling torque (`factor * 80.0 N·m`) down to `0.0` with
    // NO `>= 0.5` cutoff (the `0.5` threshold at `RBR!0x00504912` belongs solely to `CDrive::IsDrivable`).
    // Drains `battery_health` by `0.02 * factor * damage_scale * dt`.
    let battery_health = if damage.battery_health.is_finite() {
        damage.battery_health.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let starter_torque = if engine_alive
        && damage.starter_intact
        && battery_health > 0.0
        && state.engine_omega < idle_omega
        && wants_crank
        && in_starter_window
    {
        let health = battery_health;
        let knee = idle_omega * 0.75;
        let factor = if state.engine_omega > knee {
            let denom = (idle_omega - knee).max(1.0);
            ((1.0 - (state.engine_omega - knee) / denom) * health).max(0.0)
        } else {
            health
        };
        let damage_scale =
            crate::damage_graph::DamageDifficulty::from_u8(damage.damage_difficulty).drive_scale();
        damage.battery_health = (health - 0.02 * factor * damage_scale * dt).clamp(0.0, 1.0);
        let torque = (factor * 80.0).clamp(0.0, 80.0);
        if torque > 0.0 && state.engine_omega.abs() < 0.001 {
            state.engine_omega = 0.001;
        }
        state.starter_active = torque > 0.0;
        torque
    } else {
        state.starter_active = false;
        0.0
    };

    // 4. Adiabatic turbocharger gas-chamber ODE (`0x00517d30`, `NGP!0x1004b690`, `0x517ec6`),
    //    rev-limiter mask (`0x00536ee0`), per-cylinder intake/exhaust pulse & combustion heat
    //    (`0x005180d0`), and exhaust backfire pop roll (`0x0050e520`).
    let engine_running = engine_alive && !state.stalled;
    let torque_cut_active = state.torque_cut_timer_s > 0.0;
    let soft_rev_window = if (cfg.engine.engine_type_ngp & 2) != 0 {
        25.0
    } else {
        300.0
    };
    state.cyl_firing = evaluate_rev_limiter_cylinder_mask_with_window(
        state.engine_omega.abs() * RPM_PER_RAD_PER_SEC,
        cfg.engine.rpm_limit,
        soft_rev_window,
        torque_cut_active,
    );
    let boost_mult = if cfg.engine.is_turbo {
        step_turbocharger(cfg, state, damage, pressure_pa, dt)
    } else {
        state.turbo_omega = 0.0;
        state.turbo_spool = 0.0;
        state.turbo_rpm = 0.0;
        state.boost_bar = 0.0;
        state.turbo_bov_flow = 0.0;
        state.turbo_surge = false;
        1.0
    };
    let air_density_live = pressure_pa / (ambient_temp_k.max(200.0) * GAS_R_AIR);
    step_engine_intake_thermo(
        cfg,
        state,
        damage,
        throttle,
        engine_running,
        pressure_pa,
        ambient_temp_k,
        air_density_live,
        dt,
    );

    // 5. Net flywheel torque (`RBR!0x0050a1e0` caller restores `* 1.05` over `NGP!0x1004b9d0`'s
    //    `/ 1.05` hook output before applying `DriveTrainLoss_NGP`, and adds starter torque unscaled).
    let health_mult = if engine_alive {
        damage.engine_power_multiplier() * water_sputter_mult
    } else {
        0.0
    };
    step_exhaust_backfire(cfg, state, engine_running, throttle, dt);
    let engine_torque_nm = if !engine_alive {
        // Dead engine compression drag + oil friction drag.
        let drag_dir = if state.engine_omega > 1.0 {
            1.0
        } else if state.engine_omega < -1.0 {
            -1.0
        } else {
            0.0
        };
        -(state.engine_omega.signum() * (state.engine_omega.abs() / rev_limit.max(1.0)).min(1.0))
            * cfg.engine.engine_brake_coef
            * cfg.engine.max_torque_nm
            - oil_friction_drag_nm * drag_dir
    } else if state.stalled {
        // Exact `NGP.dll!0x1004bcbc..0x1004bcf2 -> 0x1004be28` (`A2-O1-3`): stalled engine applies
        // ONLY `stall_drag + starter_torque`, jumping past `0x1004bd9d` oil/overheat friction subtraction.
        let stall_drag = -state.engine_omega.signum()
            * 0.1
            * cfg.engine.max_torque_nm
            * if cfg.engine.is_turbo { 0.5 } else { 1.0 };
        stall_drag + starter_torque
    } else {
        // `evaluate_engine_torque_ngp` subtracts `oil_friction_drag_nm` before the idle/throttle
        // blend when `EngineType_NGP & 8 != 0` (`NGP.dll!0x1004bd96..0x1004bda5`).
        evaluate_engine_torque_ngp(
            cfg,
            state.engine_omega,
            throttle,
            density_ratio,
            health_mult,
            boost_mult,
            oil_friction_drag_nm,
            torque_cut_active,
        ) * 1.05
            + starter_torque
    };

    // 6. NGP 7.5 auto-clutch assist (`RBR!0x00537f5f -> 0x005375b0`, patched by `NGP.dll!0x1004ae0f`,
    //    `A2-O1-4` / `A2-O5-3`): runs EVERY tick regardless of gear/engaged state so Neutral rev-ups
    //    and mid-shift transitions slew `auto_clutch_pedal` smoothly and Neutral -> 1st/Reverse raises
    //    `target_auto_pedal = 1.0` (`0x5375c7..0x53760e`).
    let ratio = cfg.drive.total_ratio(state.current_gear);
    let shaft_omega = omega_driven * ratio;
    if input.auto_clutch {
        let target_auto_pedal = if state.current_gear == 1
            && (state.target_gear == 2 || state.target_gear == 0)
        {
            1.0
        } else {
            let (base_lo, base_hi) = if cfg.engine.is_ngp_engine {
                let lo = (idle_omega * 0.85).max(10.0);
                (lo, (idle_omega * 0.95).max(lo + 1.0))
            } else {
                (200.0, 275.0)
            };
            if state.engine_omega <= base_lo {
                1.0
            } else if state.engine_omega < base_hi {
                ((base_hi - state.engine_omega) / (base_hi - base_lo).max(1.0)).clamp(0.0, 1.0)
            } else {
                0.0
            }
        };
        // Depressing clutch happens immediately; releasing decrements at `clutch_help_decrement * dt`.
        if target_auto_pedal < state.auto_clutch_pedal {
            state.auto_clutch_pedal = (state.auto_clutch_pedal
                - cfg.drive.clutch_help_decrement * dt)
                .max(target_auto_pedal);
        } else {
            state.auto_clutch_pedal = target_auto_pedal;
        }
    } else {
        state.auto_clutch_pedal = 0.0;
    }
    let eff_clutch = if !state.gear_engaged || ratio.abs() <= 1e-4 {
        1.0
    } else if input.auto_clutch {
        clutch_in.max(state.auto_clutch_pedal)
    } else {
        clutch_in
    };

    let clutch_engage = (1.0 - eff_clutch).clamp(0.0, 1.0);
    state.clutch_engagement = clutch_engage;

    // 7. Coupled two-body clutch lock/slip solver (`NGP!0x100473b0`, `RBR!0x0050a1e0` line 89).
    //    Bounds the proportional slip gain strictly below the exact two-body reduced inertia
    //    `I_red_free / dt` (engine + gearbox input coupled against bare driven-wheel inertia
    //    reflected through `ratio^2`) so low-inertia S1600/WRC/Group-B cars in short 1st gear
    //    never overshoot or enter an accelerate/brake limit cycle.
    let i_eng = cfg.engine.inertia.max(0.05);
    let i_in = cfg.drive.gearbox_inertia_in.max(0.005);
    let i_eng_total = i_eng + i_in;
    let mut gearbox_out_torque = 0.0f32;
    let mut transmitted_clutch_torque_nm = 0.0f32;
    // `A2-O5-2` (`NGP.dll!0x100473b0..0x10047510`): no `0.01` deadband on `clutch_engage`;
    // any positive engagement `(0.0, 1.0]` enters the clutch solver with `clutch_capacity`.
    let in_gear_connected = state.gear_engaged && ratio.abs() > 1e-4;
    let engaged = in_gear_connected && clutch_engage > 0.0;

    let mut clutch_slip_power_w = 0.0f32;
    let mut clutch_is_rigidly_locked = false;
    let sign_i8 = |x: f32| -> i8 {
        if x > 0.0 {
            1
        } else if x < 0.0 {
            -1
        } else {
            0
        }
    };
    // Exact `NGP.dll!0x100473b0..0x100476fc` (`A2-O2-7`): clutch torque is capped strictly against
    // static `MaxClutchTorque * clutch_health * clutch_engage` with no thermal fade or slip wear.
    state.clutch_thermal_fade = 0.0;

    if engaged {
        // Exact `NGP.dll!0x1004ac30` (`0x1004ad66..0x1004ade7`, `0x1004b25b..0x1004b28a`) ->
        // `RBR!0x0050a333`: `(1.0 - pedal) * clutch_health * (MaxTorque_NGP * 3.0)` when
        // `EngineType_NGP & 2 != 0`, otherwise vanilla stock `900.0 N·m`, with no `0.1` floor.
        // `A2-O7-3` (Cat. 3a): sanitize non-finite `damage.clutch_health` before clamping.
        let safe_clutch_health = if damage.clutch_health.is_finite() {
            damage.clutch_health.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let base_clutch_cap = if cfg.engine.is_ngp_engine {
            cfg.engine.max_torque_nm.max(0.0) * 3.0
        } else {
            900.0
        };
        let clutch_capacity = (base_clutch_cap * safe_clutch_health * clutch_engage).max(0.0);
        let eta = (1.0 - cfg.engine.drivetrain_loss).clamp(0.5, 1.0);

        // Exact `NGP.dll!0x100473b0..0x100476fc` & `RBR!0x005093e4..0x005096a0` (`A2-O7-2`):
        // stateful `[gear_sync_dirty (+0x578), clutch_slip_dir (+0x368)]` latching clutch solver.
        // If wheel-side dynamics already drove `shaft_omega` across `engine_omega` since the
        // previous tick, recognize the zero-crossing before applying an opposing-sign slip torque.
        let mut from_slip_crossing = false;
        if state.clutch_slip_dir != 0
            && sign_i8(state.engine_omega - shaft_omega) != state.clutch_slip_dir
        {
            state.clutch_slip_dir = 0;
            state.gear_sync_dirty = true;
            from_slip_crossing = true;
        }
        let mut clutch_torque = 0.0f32;
        let mut popped_out = false;
        if state.clutch_slip_dir == 0 {
            let sync_dirty = state.gear_sync_dirty;
            let sync_dw = (shaft_omega - state.engine_omega).abs();
            let t_req = if sync_dirty {
                // `NGP!0x100474ab..0x100474e3`: fresh gear-engagement synchro tick computes
                // `engine_torque - (I_eng + I_gb_in) * (shaft_omega - engine_omega) / dt`.
                engine_torque_nm - i_eng_total * (shaft_omega - state.engine_omega) / dt
            } else {
                // `NGP!0x1004741b..0x10047428`: steady locked tick compares raw `engine_torque_nm`
                // (reflected `I_eng + I_gb_in` is already coupled into wheel spin inertia per `0x0050a3d5`).
                engine_torque_nm
            };
            if t_req.abs() > clutch_capacity {
                // `NGP!0x1004742a..0x10047455` / `0x100474fb..0x1004752e`: break lock and latch slip direction.
                let dir = sign_i8(t_req);
                state.clutch_slip_dir = dir;
                state.gear_sync_dirty = true;
                clutch_torque = f32::from(dir) * clutch_capacity;
                if !sync_dirty {
                    popped_out =
                        check_gear_torque_overload_popout(cfg, state, damage, clutch_torque);
                }
            } else {
                // `NGP!0x10047468..0x100474a2` / `0x10047534..0x1004753f` (`R1-A2-3`): stay locked
                // & snap `engine_omega = shaft_omega` verbatim (no `.max(0.0)` clamp on lock).
                clutch_torque = t_req;
                if !sync_dirty {
                    popped_out =
                        check_gear_torque_overload_popout(cfg, state, damage, clutch_torque);
                }
                if !popped_out {
                    state.engine_omega = shaft_omega;
                }
            }
            // `NGP!0x10047543..0x10047549 -> 0x10047700 -> RBR!0x00509210` (`R1-A2-3`):
            // both sync_dirty sub-branches charge synchro/dog-ring wear from
            // `|(i_eng + i_gb_in) * (shaft_omega - engine_omega)|` unless this shift was already
            // charged at admission/completion or cleanly committed through RBRControls clutch-bite.
            if sync_dirty && !from_slip_crossing && sync_dw > 1e-4 && !shift_completed_exempt {
                let amp = apply_gear_crunch_wear(
                    cfg,
                    damage,
                    state.current_gear,
                    sync_dw,
                    0.85,
                    &mut state.lcg_seed,
                );
                if !input.auto_clutch && clutch_in < 0.35 && sync_dw > 140.0 {
                    state.last_shift_crunched = true;
                    state.last_crunch_amplitude = amp;
                }
            }
        }

        if popped_out {
            // Exact `NGP.dll!0x100476bf..0x100476f7` & `RBR!0x005095e0` (`R1-A2-1`, `R2-A2-1`): clear
            // `clutch_slip_dir`, set `gear_sync_dirty`, and integrate raw `engine_omega + alpha * dt`
            // against `i_eng_total` with no `.max(0.0)` clamp.
            state.clutch_slip_dir = 0;
            state.gear_sync_dirty = true;
            let alpha_eng = engine_torque_nm / i_eng_total;
            state.engine_omega += alpha_eng * dt;
            transmitted_clutch_torque_nm = 0.0;
            gearbox_out_torque = 0.0;
        } else if state.clutch_slip_dir != 0 {
            // `NGP.dll!0x10047591..0x100476bc`: slipping phase integrates `engine_omega` with
            // `EngineInertia` (`i_eng`, `+0x664`) alone, zeroes on sign reversal (`0x10047633`),
            // snaps locked on `sign(omega_next - shaft_omega) != clutch_slip_dir` (`0x10047693`),
            // and never invokes `0x10047900` pop-out check.
            let t_slip = f32::from(state.clutch_slip_dir) * clutch_capacity;
            clutch_torque = t_slip;
            if (state.engine_omega - shaft_omega).abs() > 4.0 {
                clutch_slip_power_w = (t_slip * (state.engine_omega - shaft_omega)).abs();
            }
            let omega_prev = state.engine_omega;
            let alpha_eng = (engine_torque_nm - t_slip) / i_eng;
            let mut omega_next = omega_prev + alpha_eng * dt;
            if sign_i8(omega_prev) != sign_i8(omega_next) {
                omega_next = 0.0;
            }
            let omega_slip_next = omega_next - shaft_omega;
            if sign_i8(omega_slip_next) != state.clutch_slip_dir {
                // `NGP!0x10047693..0x100476b0` + `RBR!0x0050a3c0` (`R1-A2-3`):
                // locking on slip zero-crossing sets `clutch_slip_dir = 0`, stores raw `shaft_omega`,
                // and immediately couples `i_eng_total` into reflected inertia on this tick.
                state.gear_sync_dirty = true;
                state.clutch_slip_dir = 0;
                state.engine_omega = shaft_omega;
                clutch_is_rigidly_locked = true;
            } else {
                // `NGP!0x10047633..0x10047641` (`R2-A2-1`): preserve continuous negative `omega_next`
                // (sign-crossing clamp above already zeroes `0+ -> 0-` reversals).
                state.engine_omega = omega_next;
            }
            transmitted_clutch_torque_nm = clutch_torque;
            let raw_out = clutch_torque * ratio;
            gearbox_out_torque = if raw_out > 0.0 { raw_out * eta } else { raw_out };
        } else {
            // Rigidly locked branch (`clutch_slip_dir == 0`, `!popped_out`).
            clutch_is_rigidly_locked = true;
            transmitted_clutch_torque_nm = clutch_torque;
            let raw_out = clutch_torque * ratio;
            // Exact `NGP.dll!0x10047350..0x100473a6` (`DriveTrainLoss_NGP`, `A2-O2-4`):
            // multiplies by `(1 - loss / 100)` ONLY when `gearbox_out_torque > 0.0` (`raw_out > 0.0`).
            gearbox_out_torque = if raw_out > 0.0 { raw_out * eta } else { raw_out };
        }
    } else {
        if in_gear_connected {
            // In-gear with clutch pedal fully depressed (`clutch_capacity == 0.0`): mark
            // `gear_sync_dirty` so re-engaging the clutch computes the synchro impulse / slips
            // instead of teleporting `engine_omega` (`NGP!0x1004742a..0x100475be`).
            state.clutch_slip_dir = sign_i8(state.engine_omega - shaft_omega);
            state.gear_sync_dirty = true;
        } else {
            state.clutch_slip_dir = 0;
            state.gear_sync_dirty = true;
        }
        // Exact `NGP.dll!0x100475be..0x10047641` vs `0x100476bf..0x100476f7` & `RBR!0x005095ad..0x005095f1`
        // (`A2-O6-2`, `R2-A2-1`): in-gear open clutch integrates against `i_eng` with sign-crossing
        // zero clamp; Neutral / `!gear_engaged` integrates raw `omega + alpha*dt` against `i_eng_total`.
        let omega_prev = state.engine_omega;
        let eff_inertia = if in_gear_connected { i_eng } else { i_eng_total };
        let alpha_eng = engine_torque_nm / eff_inertia;
        let mut omega_next = omega_prev + alpha_eng * dt;
        if in_gear_connected && sign_i8(omega_prev) != sign_i8(omega_next) {
            omega_next = 0.0;
        }
        state.engine_omega = omega_next;
    }
    // Exact retail `RBR!0x00508686..0x00508750 -> 0x00505a10` (`[CDrive+0x1b4]`, `A4-R3-1` /
    // `A2-R3-3`): when popped out of an active gear (`!gear_engaged && current_gear == target_gear
    // && current_gear != 1`), compute propshaft mismatch `|engine_omega / raw_gear_ratio - fd_dg * omega_driven|`
    // (guarding `raw_gear_ratio != 0.0`) for `CCarSound::OnDrivetrainStateSignal` (`0x004ae510`).
    state.gear_popout_rattle_rads = if state.gear_popped_out
        && !state.gear_engaged
        && state.current_gear == state.target_gear
        && state.current_gear != 1
    {
        let fd_dg = cfg.drive.final_drive_ratio * cfg.drive.drop_gear_ratio;
        let total_ratio = cfg.drive.total_ratio(state.current_gear);
        let raw_gear_ratio = if fd_dg.is_finite() && fd_dg.abs() > 1e-4 {
            total_ratio / fd_dg
        } else {
            0.0
        };
        if raw_gear_ratio.is_finite() && raw_gear_ratio.abs() > 1e-4 {
            let diff = (state.engine_omega / raw_gear_ratio - fd_dg * omega_driven).abs();
            if diff.is_finite() { diff } else { 0.0 }
        } else {
            0.0
        }
    } else {
        0.0
    };

    // 7b. Retail `NGP.dll!0x100473b0..0x100476fc` (`A2-O2-7`): no clutch thermal fade or
    //     slip-power clutch wear (`clutch_health` changes only via impact `RBR!0x004eceb0`).
    let _ = clutch_slip_power_w;
    state.clutch_temp_k = ambient_temp_k;

    // 8. VCU Active Differential lock map evaluation (`RBR!0x005376e0` + `NGP!0x10048e00`):
    //    - Left-foot braking switches to `LFCenterDiff*` only when `LeftFootBrakeThreshold > 0`
    //      and BOTH throttle and brake strictly exceed it.
    //    - Exact `rbr_sse_non4gb:0x00504570` (`CDrive::SetDiffLock`): when `[CDrive::CDamage+0x90]`
    //      (`hydraulics_intact`) is `false`, lock pressure is forced directly to `0.0` (`0x504593..0x5045b8`);
    //      otherwise each active diff channel fades linearly over its own axle angular speed `|omega|`
    //      in `1.0..2.0 rad/s` (`0x5045ba..0x5045f4`, `RP-17`).
    let lft = cfg.drive.left_foot_brake_threshold;
    let left_foot_braking = lft > 0.0 && throttle > lft && brake > lft;
    let front_axle_omega = 0.5 * (wheel_omega[0] + wheel_omega[1]);
    let rear_axle_omega = 0.5 * (wheel_omega[2] + wheel_omega[3]);
    let center_axle_omega = 0.5 * (front_axle_omega + rear_axle_omega);
    let front_active_gate = (front_axle_omega.abs() - 1.0).clamp(0.0, 1.0);
    let rear_active_gate = (rear_axle_omega.abs() - 1.0).clamp(0.0, 1.0);
    let center_active_gate = (center_axle_omega.abs() - 1.0).clamp(0.0, 1.0);
    // Retail `NGP.dll!0x1004958b..0x100495c9`: broken non-Spool differentials degrade to Open
    // (`[+0x04]` = `diff_intact[0]` Center, `[+0x0c]` = `diff_intact[1]` Front, `[+0x14]` = `diff_intact[2]` Rear).
    let mut center_diff_eff = cfg.drive.center_diff;
    let center_diff_broken = !damage.diff_intact[0] && center_diff_eff.kind != DiffType::Spool;
    if center_diff_broken {
        center_diff_eff.kind = DiffType::Open;
        center_diff_eff.preload_torque = 0.0;
    }
    let mut front_diff_eff = cfg.drive.front_diff;
    let front_diff_broken = !damage.diff_intact[1] && front_diff_eff.kind != DiffType::Spool;
    if front_diff_broken {
        front_diff_eff.kind = DiffType::Open;
        front_diff_eff.preload_torque = 0.0;
    }
    let mut rear_diff_eff = cfg.drive.rear_diff;
    let rear_diff_broken = !damage.diff_intact[2] && rear_diff_eff.kind != DiffType::Spool;
    if rear_diff_broken {
        rear_diff_eff.kind = DiffType::Open;
        rear_diff_eff.preload_torque = 0.0;
    }
    // Exact `RBR!0x00537b70..0x00537c8c`, `0x00504540` (`.rdata!0x0072afcc = 0.3f`), and
    // `NGP.dll!0x100462ec..0x1004636d` (`A2-O4-5` / `R1-A2-2`): `[CDriveState+0x384]` uses
    // symmetric `0.5 * (omega_front + omega_rear)` for AWD (never `TorqueSplit_NGP`-weighted),
    // `omega_front` for FWD, and `omega_rear` for RWD, multiplied by `0.3`.
    let vcu_omega = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => omega_front,
        DrivetrainType::Rwd => omega_rear,
        DrivetrainType::Awd => 0.5 * (omega_front + omega_rear),
    };
    let vcu_speed_mps = vcu_omega * 0.3;
    let center_active_lock_nm = if !center_diff_broken
        && damage.hydraulics_intact
        && center_diff_eff.kind == DiffType::Active
    {
        let map = if left_foot_braking {
            cfg.drive
                .center_diff
                .lf_active_map
                .as_ref()
                .unwrap_or(&cfg.drive.center_diff.active_map)
        } else {
            &cfg.drive.center_diff.active_map
        };
        map.evaluate(throttle, brake, vcu_speed_mps)
            * center_active_gate
            * cfg.drive.center_diff.preload_torque
    } else {
        0.0
    };
    let front_active_lock_nm = if !front_diff_broken
        && damage.hydraulics_intact
        && front_diff_eff.kind == DiffType::Active
    {
        cfg.drive
            .front_diff
            .active_map
            .evaluate(throttle, brake, vcu_speed_mps)
            * front_active_gate
            * cfg.drive.front_diff.preload_torque
    } else {
        0.0
    };
    let rear_active_lock_nm = if !rear_diff_broken
        && damage.hydraulics_intact
        && rear_diff_eff.kind == DiffType::Active
    {
        cfg.drive
            .rear_diff
            .active_map
            .evaluate(throttle, brake, vcu_speed_mps)
            * rear_active_gate
            * cfg.drive.rear_diff.preload_torque
    } else {
        0.0
    };

    // 9. Two-layer brake thermal, temperature COF fade, pad wear, and Spool transfer (evaluated
    //    before differential reaction-torque reconstruction matching `NGP.dll!0x10048e00`).
    let wheel_brake_torque_max = step_brakes_and_thermal_with_damage(
        cfg,
        state,
        wheel_omega,
        car_speed_mps,
        ambient_temp_k,
        brake,
        handbrake,
        damage.brake_circuit_intact,
        dt,
    );

    // 10. Distribute `gearbox_out_torque` across front/rear axles (`TorqueSplit_NGP` `0x10045920`)
    //     and left/right wheels (`NGP!0x10048e00`).
    let engine_max_tq = cfg.engine.max_torque_nm;
    let torque_ref = engine_max_tq * ratio.abs().max(1.0);
    let i_front_w = 0.5 * (cfg.wheels[0].spin_inertia + cfg.wheels[1].spin_inertia);
    let i_rear_w = 0.5 * (cfg.wheels[2].spin_inertia + cfg.wheels[3].spin_inertia);
    let i_red_front = 0.5 * i_front_w;
    let i_red_rear = 0.5 * i_rear_w;
    let i_red_center = (2.0 * i_front_w * 2.0 * i_rear_w) / (2.0 * (i_front_w + i_rear_w)).max(0.2);

    state.center_diff_lock_nm = if hb_decoupled || hb_active_center_released {
        0.0
    } else {
        center_active_lock_nm
    };
    state.front_diff_lock_nm = front_active_lock_nm;
    state.rear_diff_lock_nm = rear_active_lock_nm;

    // Exact `NGP.dll!0x10049060..0x100491a0` per-wheel halfshaft reaction torque:
    // `last_wheel_reaction_torque_nm` stores signed `base_i = T_rr - T_road - I_w * alpha`
    // (where airborne wheels have `T_rr = T_road = 0`, so `base_i = -I_w * alpha`). Combining with
    // current-tick brake caliper torque cancels outboard braking against `T_road` (preventing
    // phantom braking lock) while allowing left-foot braking to load an airborne Torsen wheel.
    let r_share_exp = cfg.drive.center_torque_split_rear;
    let expected_drive = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => [0.5 * gearbox_out_torque, 0.5 * gearbox_out_torque, 0.0, 0.0],
        DrivetrainType::Rwd => [0.0, 0.0, 0.5 * gearbox_out_torque, 0.5 * gearbox_out_torque],
        DrivetrainType::Awd => [
            0.5 * (1.0 - r_share_exp) * gearbox_out_torque,
            0.5 * (1.0 - r_share_exp) * gearbox_out_torque,
            0.5 * r_share_exp * gearbox_out_torque,
            0.5 * r_share_exp * gearbox_out_torque,
        ],
    };
    let wheel_rx = state.last_wheel_reaction_torque_nm.map(|base| {
        std::array::from_fn::<f32, 4, _>(|i| {
            if !damage.driveshaft_intact[i] {
                return 0.0;
            }
            let b = if base[i].is_finite() { base[i] } else { 0.0 };
            let t_brk = wheel_brake_torque_max[i].max(0.0);
            let w = wheel_omega[i];
            let brake_signed = if w.abs() > 1e-3 {
                -w.signum() * t_brk
            } else {
                let net = expected_drive[i] + b;
                -net.clamp(-t_brk, t_brk)
            };
            (b + brake_signed).abs()
        })
    });
    let front_rx = wheel_rx.map(|r| (r[0], r[1]));
    let rear_rx = wheel_rx.map(|r| (r[2], r[3]));
    let center_rx = wheel_rx.map(|r| (r[0] + r[1], r[2] + r[3]));

    let mut wheel_drive_torque = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => {
            let lock_on_accel = gearbox_out_torque >= 0.0;
            let (lf, rf) = split_axle_torque(
                front_diff_eff,
                front_active_lock_nm,
                gearbox_out_torque,
                lock_on_accel,
                wheel_omega[0],
                wheel_omega[1],
                front_rx,
                engine_max_tq,
                torque_ref,
                i_red_front,
                dt,
            );
            [lf, rf, 0.0, 0.0]
        }
        DrivetrainType::Rwd => {
            let lock_on_accel = gearbox_out_torque >= 0.0;
            let (lb, rb) = split_axle_torque(
                rear_diff_eff,
                rear_active_lock_nm,
                gearbox_out_torque,
                lock_on_accel,
                wheel_omega[2],
                wheel_omega[3],
                rear_rx,
                engine_max_tq,
                torque_ref,
                i_red_rear,
                dt,
            );
            [0.0, 0.0, lb, rb]
        }
        DrivetrainType::Awd => {
            // Exact `NGP.dll!0x10049572..0x1004958b` + `0x10045ea0`: handbrake release zeroes only
            // center differential lock torque (leaving an open center diff with normal `(1-split)/split`
            // torque split rather than disconnecting the rear axle).
            let mut center = center_diff_eff;
            if hb_decoupled {
                center.kind = DiffType::Open;
                center.preload_torque = 0.0;
            }
            let lock_on_accel = gearbox_out_torque >= 0.0;
            let rear_share = cfg.drive.center_torque_split_rear;
            let front_share = 1.0 - rear_share;
            let transfer = diff_lock_torque(
                center,
                state.center_diff_lock_nm,
                gearbox_out_torque,
                lock_on_accel,
                omega_front,
                omega_rear,
                center_rx,
                engine_max_tq,
                torque_ref,
                i_red_center,
                dt,
            );
            let (front_t, rear_t) = (
                gearbox_out_torque * front_share - transfer,
                gearbox_out_torque * rear_share + transfer,
            );
            let (lf, rf) = split_axle_torque(
                front_diff_eff,
                front_active_lock_nm,
                front_t,
                lock_on_accel,
                wheel_omega[0],
                wheel_omega[1],
                front_rx,
                engine_max_tq,
                torque_ref * 0.5,
                i_red_front,
                dt,
            );
            let (lb, rb) = split_axle_torque(
                rear_diff_eff,
                rear_active_lock_nm,
                rear_t,
                lock_on_accel,
                wheel_omega[2],
                wheel_omega[3],
                rear_rx,
                engine_max_tq,
                torque_ref * 0.5,
                i_red_rear,
                dt,
            );
            [lf, rf, lb, rb]
        }
    };
    // Exact `NGP.dll!0x10049145..0x10049171` & `RBR!0x00505f6a`: broken corner halfshaft zeroes
    // drive torque on that wheel.
    for (tq, &intact) in wheel_drive_torque.iter_mut().zip(&damage.driveshaft_intact) {
        if !intact {
            *tq = 0.0;
        }
    }

    // 11. Engine block, jacket coolant, thermostat & radiator thermal ODE (`0x00518890`).
    let engine_firing = engine_alive && !state.stalled && state.engine_omega > 10.0;
    step_engine_cooling(
        cfg,
        state,
        damage,
        engine_torque_nm,
        throttle,
        engine_firing,
        car_speed_mps,
        ambient_temp_k,
        dt,
    );

    // Exact `RBR!0x0050a3b6..0x0050a443`: compute reflected drivetrain inertia
    // `(GearBoxInertiaOut + [I_eng + I_gb_in | I_gb_in | 0] * raw_gear^2) * (fd * dg)^2`
    // and clear `[CDriveState+0x578]` (`gear_sync_dirty = false`) at the end of the drivetrain step.
    let wheel_reflected_inertia = {
        let fd_dg = cfg.drive.final_drive_ratio * cfg.drive.drop_gear_ratio;
        let i_out = cfg.drive.gearbox_inertia_out.max(0.0);
        let refl_in = if !in_gear_connected {
            0.0
        } else if clutch_is_rigidly_locked {
            i_eng_total
        } else {
            i_in
        };
        let refl_total = i_out * fd_dg * fd_dg + refl_in * ratio * ratio;
        let shares = match cfg.drive.drivetrain {
            DrivetrainType::Fwd => [0.5, 0.5, 0.0, 0.0],
            DrivetrainType::Rwd => [0.0, 0.0, 0.5, 0.5],
            DrivetrainType::Awd => {
                let r = cfg.drive.center_torque_split_rear.clamp(0.0, 1.0);
                [0.5 * (1.0 - r), 0.5 * (1.0 - r), 0.5 * r, 0.5 * r]
            }
        };
        std::array::from_fn(|i| {
            if damage.driveshaft_intact[i] {
                refl_total * shares[i]
            } else {
                0.0
            }
        })
    };
    state.gear_sync_dirty = false;

    DrivetrainOutput {
        engine_omega: state.engine_omega,
        engine_rpm: state.engine_omega * RPM_PER_RAD_PER_SEC,
        engine_torque_nm,
        transmitted_clutch_torque_nm,
        boost_bar: state.boost_bar,
        wheel_drive_torque,
        wheel_brake_torque_max,
        wheel_reflected_inertia,
    }
}

/// Legacy stateless wrapper kept for backwards-compatible single-step tests.
#[derive(Debug, Clone, Copy)]
pub struct DrivetrainStepInput {
    pub engine_omega: f32,
    pub wheel_omega: [f32; 4],
    pub gear_idx: usize,
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub clutch: f32,
    pub dt: f32,
}

/// Retail gearbox torque-overload pop-out check (`RBR!0x00509120`, live under NGP via
/// `NGP!0x100473b0 -> 0x10047900 -> RBR!0x00509120`):
/// under `DamageDifficulty::Realistic` (`0x80000`), scales `GearListXXTorque{Min,Max}` by
/// `gearbox_oil_health * gear_health[g]` and disengages the gear (`gear_engaged = false` without
/// overwriting `current_gear`) with crunch cue whenever `applied_torque_nm` breaches `[min, max]`.
///
/// Provenance: rbr_sse_non4gb:0x00509120, ngp_dll:0x10047900
pub fn check_gear_torque_overload_popout(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &VehicleDamageState,
    applied_torque_nm: f32,
) -> bool {
    if damage.damage_difficulty != crate::damage_graph::DamageDifficulty::Realistic as u8 {
        return false;
    }
    if !state.gear_engaged || state.current_gear == 1 || !applied_torque_nm.is_finite() {
        return false;
    }
    let (t_min_base, t_max_base) = cfg.drive.gear_torque_limits_for_slot(state.current_gear);
    let gear_oil = damage.gearbox_oil_health.clamp(0.0, 1.0);
    let gear_hp = damage.gear_health[state.current_gear.min(9)].clamp(0.0, 1.0);
    let min_torque = gear_oil * t_min_base * gear_hp;
    let max_torque = gear_oil * t_max_base * gear_hp;
    if applied_torque_nm < min_torque || applied_torque_nm > max_torque {
        // Retail `0x00509120..0x00509207`: disengages `[edx+0x55c] = 0` without overwriting
        // `[edx+0x54c]` (`current_gear`), sets `[edx+0x578] = 1`, and invokes `0x005079b0(0.0f)`.
        state.gear_engaged = false;
        state.gear_sync_dirty = true;
        state.gear_popped_out = true;
        state.last_shift_crunched = true;
        true
    } else {
        false
    }
}

#[must_use]
pub fn step_drivetrain(cfg: &CarPhysicsConfig, input: DrivetrainStepInput) -> DrivetrainOutput {
    let mut state = PowertrainState::new(cfg);
    state.engine_omega = input.engine_omega;
    state.current_gear = input.gear_idx;
    state.target_gear = input.gear_idx;
    if cfg.engine.is_turbo {
        state.turbo_omega = TURBO_MAP_TOP_RAD_S;
        state.turbo_spool = 1.0;
        state.turbo_rpm = TURBO_MAP_TOP_RAD_S * RPM_PER_RAD_PER_SEC;
        state.intake_chamber.pressure = 250_000.0;
        state.intake_chamber.compute_mass(GAS_R_AIR);
    }
    let mut damage = VehicleDamageState::default();
    step_powertrain(
        cfg,
        &mut state,
        &mut damage,
        PowertrainStepInput {
            wheel_omega: input.wheel_omega,
            throttle: input.throttle,
            brake: input.brake,
            handbrake: input.handbrake,
            clutch: input.clutch,
            dt: input.dt,
            ..PowertrainStepInput::default()
        },
    )
}

#[cfg(test)]
mod rpl_damage_snapshot_tests {
    use super::*;

    #[test]
    fn pristine_vehicle_damage_roundtrips_rpl_snapshot() {
        let pristine = VehicleDamageState::default();
        let snap = pristine.to_rpl_damage_snapshot();
        assert!(snap.is_pristine());
        assert_eq!(snap, RplDamageSnapshot::default());
        let decoded = VehicleDamageState::from_rpl_damage_snapshot(&snap);
        assert_eq!(decoded.engine_health, pristine.engine_health);
        assert_eq!(decoded.cylinder_damage, pristine.cylinder_damage);
        assert_eq!(decoded.oil_level, pristine.oil_level);
        assert_eq!(decoded.clutch_health, pristine.clutch_health);
        assert_eq!(decoded.gearbox_health, pristine.gearbox_health);
        assert_eq!(decoded.hydrolocked, pristine.hydrolocked);
        assert_eq!(decoded.deform_zones, pristine.deform_zones);
        assert_eq!(decoded.deform_revision, 0);
        assert_eq!(decoded.panel_detached, pristine.panel_detached);
        assert_eq!(decoded.aero_front_damage, 0);
        assert_eq!(decoded.aero_rear_damage, 0);
        assert_eq!(decoded.windshield_damage, 0.0);
        assert_eq!(decoded.headlight_damage, [0.0, 0.0]);
    }

    #[test]
    fn damaged_vehicle_damage_roundtrips_binary_hgmd_snapshot() {
        let mut dmg = VehicleDamageState {
            engine_health: 0.64,
            cylinder_damage: [0.15, 0.80, 0.0, 0.42],
            turbo_damage: 0.55,
            radiator_damage: 0.37,
            oil_level: 0.71,
            oil_sump_damage: 0.28,
            clutch_health: 0.52,
            gearbox_health: 0.68,
            gear_health: [0.68; 10],
            hydraulics_intact: false,
            water_pump_intact: true,
            starter_health: 1.0,
            hydrolocked: false,
            aero_front_damage: 2,
            aero_rear_damage: 1,
            damper_fade: [0.10, 0.25, 0.40, 0.55],
            top_mount_damage: [0.20, 0.0, 0.35, 0.12],
            top_mount_damage_side: [0.05, 0.18, 0.0, 0.22],
            wheel_axial_damage: [0.44, 0.11, 0.0, 0.29],
            hub_damage: [-0.45, 0.30, -0.10, 0.60],
            rim_quadrant_damage: [[0.0; 4]; 4],
            deform_zones: [0.0; 64],
            deform_revision: 3,
            panel_detached: [true, false, false, true, true, false, true],
            panel_state: [2, 1, 0, 2, 2, 1, 2],
            windshield_damage: 5.0 / 9.0,
            headlight_damage: [1.0, 0.0],
            ..VehicleDamageState::default()
        };
        dmg.deform_zones[3] = 0.65;
        dmg.deform_zones[42] = 0.91;

        let encoded = dmg.to_rpl_damage_snapshot().encode();
        let parsed = RplDamageSnapshot::parse(&encoded).expect("parse binary HGMD");
        assert!(!parsed.is_pristine());
        let rt = VehicleDamageState::from_rpl_damage_snapshot(&parsed);

        assert!((rt.engine_health - dmg.engine_health).abs() < 1e-6);
        assert_eq!(rt.cylinder_damage, dmg.cylinder_damage);
        assert!((rt.turbo_damage - dmg.turbo_damage).abs() < 1e-6);
        assert!((rt.radiator_damage - dmg.radiator_damage).abs() < 1e-6);
        assert!((rt.oil_level - dmg.oil_level).abs() < 1e-6);
        assert!((rt.oil_sump_damage - dmg.oil_sump_damage).abs() < 1e-6);
        assert!((rt.clutch_health - dmg.clutch_health).abs() < 1e-6);
        assert!((rt.gearbox_health - dmg.gearbox_health).abs() < 1e-5);
        assert!(!rt.hydraulics_intact);
        assert!(!rt.hydrolocked);
        assert_eq!(rt.aero_front_damage, 2);
        assert_eq!(rt.aero_rear_damage, 1);
        assert_eq!(rt.damper_fade, dmg.damper_fade);
        assert_eq!(rt.top_mount_damage, dmg.top_mount_damage);
        assert_eq!(rt.top_mount_damage_side, dmg.top_mount_damage_side);
        assert_eq!(rt.steering_rod_damage, dmg.steering_rod_damage);
        assert_eq!(rt.rim_quadrant_damage, dmg.rim_quadrant_damage);
        assert_eq!(rt.wheel_axial_damage, [0.0; 4]);
        assert_eq!(rt.hub_damage, dmg.hub_damage);
        assert_eq!(rt.deform_zones, dmg.deform_zones);
        assert!(rt.deform_revision > 0);
        assert_eq!(rt.panel_detached, dmg.panel_detached);
        assert!((rt.windshield_damage - dmg.windshield_damage).abs() < 1e-5);
        assert_eq!(rt.headlight_damage, dmg.headlight_damage);

        // A2-R2-2: Catastrophic engine kill (`engine_alive = false`, oil/cylinders intact) round-trips
        // cleanly as `!engine_alive && !is_engine_alive()` without inventing non-retail `hydrolocked`.
        let kill = VehicleDamageState {
            engine_alive: false,
            ..VehicleDamageState::default()
        };
        let kill_rt = VehicleDamageState::from_rpl_damage_snapshot(
            &RplDamageSnapshot::parse(&kill.to_rpl_damage_snapshot().encode()).unwrap(),
        );
        assert!(!kill_rt.hydrolocked);
        assert!(!kill_rt.engine_alive);
        assert!(!kill_rt.is_engine_alive());
        // Stale `hydrolocked: true` with `engine_alive: true` must not kill the engine.
        let stale_hydro = VehicleDamageState {
            hydrolocked: true,
            ..VehicleDamageState::default()
        };
        assert!(stale_hydro.is_engine_alive());
        assert!(stale_hydro.is_car_drivable());
        assert_eq!(stale_hydro.part_severity_tier(23), 0);
        assert_eq!(stale_hydro.channel_damage_01(RepairChannel::EngineBlock), 0.0);

        // A2-R2-4: `overall_damage_01` includes `top_mount_damage_side` (`Case 10` `WheelTopMount`).
        let side_tm = VehicleDamageState {
            top_mount_damage_side: [1.0; 4],
            ..VehicleDamageState::default()
        };
        assert!(
            side_tm.overall_damage_01() > 0.02,
            "A2-R2-4: top_mount_damage_side must contribute to overall_damage_01, got {}",
            side_tm.overall_damage_01()
        );

        // Audit L1: `apply_to_rpl_damage_snapshot` must also overwrite `turbo_hosing_damage` so
        // applying a repaired `VehicleDamageState` clears stale hosing damage.
        let mut stale = RplDamageSnapshot::default();
        stale.engine.turbo_hosing_damage = 0.75;
        VehicleDamageState::default().apply_to_rpl_damage_snapshot(&mut stale);
        assert_eq!(stale.engine.turbo_hosing_damage, 0.0);
        let clean_rt = VehicleDamageState::from_rpl_damage_snapshot(&stale);
        assert_eq!(clean_rt.turbo_damage, 0.0);
    }

    #[test]
    fn rbrcontrols_synchro_vs_dogbox_clutch_bite_windows_timers_and_grind_pitch() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "ClutchBiteTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        // Verify exact `RBRControls.dll!0x1002f483` pitch formula.
        assert_eq!(compute_gear_grind_pitch(0.0), 0.0);
        assert_eq!(compute_gear_grind_pitch(200.0), 0.0);
        let p1700 = compute_gear_grind_pitch(1700.0);
        let expected_p1700 = 0.65 + 1.2 * 1.0f32.tanh();
        assert!((p1700 - expected_p1700).abs() < 1e-5);

        let wheel_omega = [60.0f32; 4]; // ~18 m/s
        let target_rpm_2nd = (60.0 * cfg.drive.total_ratio(3)).abs() * RPM_PER_RAD_PER_SEC;
        let target_rpm_3rd = (60.0 * cfg.drive.total_ratio(4)).abs() * RPM_PER_RAD_PER_SEC;
        assert!(target_rpm_3rd > 800.0 && target_rpm_2nd > target_rpm_3rd);

        // 1. Synchro: unclutched mismatched upshift 2nd -> 3rd rejects into Neutral & grinds immediately.
        let mut st = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        st.clutch_bite_mode = ClutchBiteMode::Synchro;
        st.clutch_bite_threshold = 0.50;
        st.current_gear = 3;
        st.target_gear = 3;
        st.gear_engaged = true;
        st.engine_omega = (target_rpm_3rd * 1.45) * RAD_PER_SEC_PER_RPM; // outside [0.90, 1.05]

        let inp_miss = PowertrainStepInput {
            wheel_omega,
            car_speed_mps: 18.0,
            throttle: 0.1,
            clutch: 0.0,
            auto_clutch: false,
            direct_gear: Some(4),
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        };
        let _ = step_powertrain(&cfg, &mut st, &mut dmg, inp_miss);
        assert_eq!(st.current_gear, 1, "Synchro miss-shift must drop to Neutral");
        assert!(st.gear_grinding, "Synchro miss-shift must grind immediately (0 ms)");
        assert!(st.gear_grind_pitch >= 0.65 && st.gear_grind_pitch <= 1.85);
        // `A2-O3-2` (`RBRControls.dll!0x1002f483..0x1002f7d8`): failed Synchro/Dogbox gate plays
        // grind audio only and never calls `apply_gear_crunch_wear`.
        assert_eq!(dmg.gearbox_health, 1.0);

        // Pressing clutch > threshold for > 4 ms engages 3rd cleanly and clears grinding.
        let inp_clutch = PowertrainStepInput {
            clutch: 0.75,
            ..inp_miss
        };
        for _ in 0..4 {
            let _ = step_powertrain(&cfg, &mut st, &mut dmg, inp_clutch);
        }
        assert_eq!(st.target_gear, 4, "Synchro must commit after > 4 ms with clutch > threshold");
        assert!(!st.gear_grinding);

        // 2. Synchro downshift 3rd -> 2nd: rev-matched at 1.10 * target_rpm WITH blip throttle (0.8) succeeds!
        let mut st_dn = PowertrainState::new(&cfg);
        let mut dmg_dn = VehicleDamageState::default();
        st_dn.clutch_bite_mode = ClutchBiteMode::Synchro;
        st_dn.current_gear = 4;
        st_dn.target_gear = 4;
        st_dn.gear_engaged = true;
        st_dn.engine_omega = (target_rpm_2nd * 1.10) * RAD_PER_SEC_PER_RPM;
        let inp_dn = PowertrainStepInput {
            wheel_omega,
            car_speed_mps: 18.0,
            throttle: 0.80,
            clutch: 0.0,
            auto_clutch: false,
            direct_gear: Some(3),
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        };
        for _ in 0..3 {
            st_dn.engine_omega = (target_rpm_2nd * 1.10) * RAD_PER_SEC_PER_RPM;
            let _ = step_powertrain(&cfg, &mut st_dn, &mut dmg_dn, inp_dn);
        }
        assert_eq!(st_dn.target_gear, 3, "Synchro downshift blip in [0.98, 1.25] must engage");
        assert!(!st_dn.gear_grinding);

        // 3. Dogbox: lift-off upshift at 0.75 * target_rpm engages immediately (0 ms) where Synchro rejects,
        //    and extreme mismatch waits > 10 ms before grinding!
        let mut st_dog = PowertrainState::new(&cfg);
        let mut dmg_dog = VehicleDamageState::default();
        st_dog.clutch_bite_mode = ClutchBiteMode::Dogbox;
        st_dog.current_gear = 3;
        st_dog.target_gear = 3;
        st_dog.gear_engaged = true;
        st_dog.engine_omega = (target_rpm_3rd * 0.75) * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(&cfg, &mut st_dog, &mut dmg_dog, inp_miss);
        assert_eq!(st_dog.target_gear, 4, "Dogbox lift-off upshift in [0.60, 1.60] must engage in 0 ms");
        assert!(!st_dog.gear_grinding);

        // Extreme Dogbox mismatch (2.2 * target_rpm): silent during 10 ms grace, grinds after > 10 ms.
        let mut st_dog_miss = PowertrainState::new(&cfg);
        let mut dmg_dog_miss = VehicleDamageState::default();
        st_dog_miss.clutch_bite_mode = ClutchBiteMode::Dogbox;
        st_dog_miss.current_gear = 3;
        st_dog_miss.target_gear = 3;
        st_dog_miss.gear_engaged = true;
        for step_idx in 0..5 {
            st_dog_miss.engine_omega = (target_rpm_3rd * 2.2) * RAD_PER_SEC_PER_RPM;
            let _ = step_powertrain(&cfg, &mut st_dog_miss, &mut dmg_dog_miss, inp_miss);
            if step_idx < 3 {
                assert!(!st_dog_miss.gear_grinding, "Dogbox must stay silent during <= 10 ms grace (step {step_idx})");
            }
        }
        assert!(st_dog_miss.gear_grinding, "Dogbox must grind after > 10 ms continuous mismatch");
        assert_eq!(st_dog_miss.current_gear, 1);

        // Returning shifter to Neutral clears grinding immediately.
        let _ = step_powertrain(
            &cfg,
            &mut st_dog_miss,
            &mut dmg_dog_miss,
            PowertrainStepInput {
                direct_gear: Some(1),
                ..inp_miss
            },
        );
        assert!(!st_dog_miss.gear_grinding);
        assert_eq!(st_dog_miss.gear_grind_intensity, 0.0);
    }

    #[test]
    fn audit_b_f1_committed_clutch_bite_shift_completes_through_clutch_lift_and_torque_cut() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "ClutchBiteCommitTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let wheel_omega = [60.0f32; 4];
        let target_rpm_3rd = (60.0 * cfg.drive.total_ratio(4)).abs() * RPM_PER_RAD_PER_SEC;
        let dt = 1.0 / 300.0;

        // 1. Clutched Synchro 2nd -> 3rd commit (> 4 ms), then immediate clutch lift & full throttle
        //    during actuator flight MUST finish engaging 3rd without aborting to Neutral or grinding.
        let mut st = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        st.clutch_bite_mode = ClutchBiteMode::Synchro;
        st.clutch_bite_threshold = 0.50;
        st.current_gear = 3;
        st.target_gear = 3;
        st.gear_engaged = true;
        st.gear_sync_dirty = false;
        st.engine_omega = (target_rpm_3rd * 1.30) * RAD_PER_SEC_PER_RPM;

        for _ in 0..3 {
            let _ = step_powertrain(
                &cfg,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    wheel_omega,
                    car_speed_mps: 18.0,
                    throttle: 0.0,
                    clutch: 0.85,
                    auto_clutch: false,
                    direct_gear: Some(4),
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert_eq!(st.target_gear, 4, "Shift should commit after > 4 ms clutched");
        assert!(!st.gear_engaged || st.current_gear != 4, "Actuator should still be in flight");

        // Now drop clutch to 0.0 and floor throttle mid-flight; shift must complete cleanly!
        for _ in 0..60 {
            let _ = step_powertrain(
                &cfg,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    wheel_omega,
                    car_speed_mps: 18.0,
                    throttle: 1.0,
                    clutch: 0.0,
                    auto_clutch: false,
                    direct_gear: Some(4),
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            assert!(!st.gear_grinding, "Committed in-flight shift must never grind");
            assert!(!st.last_shift_crunched, "Committed in-flight shift must never crunch");
        }
        assert_eq!(st.current_gear, 4, "Committed Synchro shift must finish engaging 3rd");
        assert!(st.gear_engaged);
        assert_eq!(dmg.gearbox_health, 1.0);

        // 2. Unclutched rev-matched Synchro upshift (0.94 * expected_rpm) survives the 50 ms torque cut.
        let mut st_rev = PowertrainState::new(&cfg);
        let mut dmg_rev = VehicleDamageState::default();
        st_rev.clutch_bite_mode = ClutchBiteMode::Synchro;
        st_rev.current_gear = 3;
        st_rev.target_gear = 3;
        st_rev.gear_engaged = true;
        st_rev.engine_omega = (target_rpm_3rd * 0.94) * RAD_PER_SEC_PER_RPM;

        for _ in 0..65 {
            let _ = step_powertrain(
                &cfg,
                &mut st_rev,
                &mut dmg_rev,
                PowertrainStepInput {
                    wheel_omega,
                    car_speed_mps: 18.0,
                    throttle: 0.15,
                    clutch: 0.0,
                    auto_clutch: false,
                    direct_gear: Some(4),
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            assert!(!st_rev.gear_grinding, "Rev-matched Synchro upshift must not grind mid-flight");
        }
        assert_eq!(st_rev.current_gear, 4, "Rev-matched Synchro upshift must engage 3rd");
        assert!(st_rev.gear_engaged);
    }

    #[test]
    fn audit_b_f2_signed_expected_rpm_blocks_opposing_shaft_engagement_and_sums_grind_diff() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "ClutchBiteSignTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let dt = 1.0 / 300.0;

        // 1. Rolling backward (-16 rad/s -> ~-5 m/s) and slotting 1st gear unclutched with engine
        //    spinning forward at |expected_rpm| MUST reject into Neutral and grind (opposing sign!).
        let neg_wheels = [-16.0f32; 4];
        let abs_expected_1st = (16.0 * cfg.drive.total_ratio(2)).abs() * RPM_PER_RAD_PER_SEC;
        let mut st = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        st.clutch_bite_mode = ClutchBiteMode::Synchro;
        st.current_gear = 1;
        st.target_gear = 1;
        st.gear_engaged = true;
        st.engine_omega = abs_expected_1st * RAD_PER_SEC_PER_RPM;

        for _ in 0..5 {
            let _ = step_powertrain(
                &cfg,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    wheel_omega: neg_wheels,
                    car_speed_mps: -5.0,
                    throttle: 0.0,
                    clutch: 0.0,
                    auto_clutch: false,
                    direct_gear: Some(2),
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert_eq!(st.current_gear, 1, "Unclutched 1st while rolling backward must stay in Neutral");
        assert_eq!(st.target_gear, 1);
        assert!(st.gear_grinding, "Opposing shaft rotation must grind");
        // `A2-O3-2` (`RBRControls.dll!0x1002f483..0x1002f7d8`): audio grind only, 0 gearbox wear.
        assert_eq!(dmg.gearbox_health, 1.0);

        // 2. Rolling forward slowly (+6.5 rad/s -> ~2.0 m/s) and slotting Reverse unclutched when
        //    engine_rpm equals |expected_rpm|: signed diff sums the two speeds instead of cancelling!
        let fwd_wheels = [6.5f32; 4];
        let abs_expected_rev = (6.5 * cfg.drive.total_ratio(0)).abs() * RPM_PER_RAD_PER_SEC;
        let mut st_rev = PowertrainState::new(&cfg);
        let mut dmg_rev = VehicleDamageState::default();
        st_rev.clutch_bite_mode = ClutchBiteMode::Synchro;
        st_rev.current_gear = 1;
        st_rev.target_gear = 1;
        st_rev.gear_engaged = true;
        st_rev.engine_omega = abs_expected_rev * RAD_PER_SEC_PER_RPM;

        let _ = step_powertrain(
            &cfg,
            &mut st_rev,
            &mut dmg_rev,
            PowertrainStepInput {
                wheel_omega: fwd_wheels,
                car_speed_mps: 2.0,
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                direct_gear: Some(0),
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(st_rev.current_gear, 1);
        assert!(
            st_rev.gear_grinding,
            "Forward roll + Reverse must sum opposing shaft RPMs ({:.0} + {:.0}) and grind",
            abs_expected_rev, abs_expected_rev
        );
        assert!(st_rev.gear_grind_intensity > 0.5);
        // `A2-O3-2` (`RBRControls.dll!0x1002f483..0x1002f7d8`): audio grind only, 0 gearbox wear.
        assert_eq!(dmg_rev.gearbox_health, 1.0);
    }

    #[test]
    fn heldout_rerbr_wave6_low_vcu_axle_omega_gate_rp17() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "VcuGateTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.drive.drivetrain = DrivetrainType::Awd;
        cfg.drive.center_diff.kind = DiffType::Active;
        cfg.drive.center_diff.preload_torque = 1_000.0;
        cfg.drive.center_diff.active_map = crate::car_config::ActiveDiffMap {
            throttle_lock: [1.0; 11],
            brake_lock: [0.0; 11],
            speed_knots_mps: [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0],
            speed_lock: [1.0; 11],
            lock_min: 0.0,
            lock_max: 1.0,
        };
        cfg.drive.front_diff.kind = DiffType::Open;
        cfg.drive.rear_diff.kind = DiffType::Open;
        cfg.drive.front_diff.preload_torque = 0.0;
        cfg.drive.rear_diff.preload_torque = 0.0;

        // 1. Slow car (`0.4 m/s < 1.0`) with spinning axles (`omega = 4.0 rad/s > 2.0`) and F/R delta:
        //    axle-omega gate is 1.0 -> center active diff transfers locking torque between axles!
        let mut st_spin = PowertrainState::new(&cfg);
        st_spin.current_gear = 1;
        st_spin.target_gear = 1;
        st_spin.gear_engaged = true;
        let out_spin = step_powertrain(
            &cfg,
            &mut st_spin,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [5.0, 5.0, 3.0, 3.0],
                car_speed_mps: 0.4,
                throttle: 0.8,
                clutch: 1.0,
                dt: 1.0 / 720.0,
                ..PowertrainStepInput::default()
            },
        );
        // 2. Fast car (`10.0 m/s`) with locked wheels (`omega = 0.0 rad/s`) and tiny diff delta:
        //    axle-omega gate is 0.0 -> zero active diff lock!
        let mut st_lock = PowertrainState::new(&cfg);
        st_lock.current_gear = 1;
        st_lock.target_gear = 1;
        st_lock.gear_engaged = true;
        let out_lock = step_powertrain(
            &cfg,
            &mut st_lock,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [0.4, 0.4, -0.4, -0.4],
                car_speed_mps: 10.0,
                throttle: 0.8,
                clutch: 1.0,
                dt: 1.0 / 720.0,
                ..PowertrainStepInput::default()
            },
        );
        let lock_transfer_spin = (out_spin.wheel_drive_torque[2] - out_spin.wheel_drive_torque[0]).abs();
        let lock_transfer_zero = (out_lock.wheel_drive_torque[2] - out_lock.wheel_drive_torque[0]).abs();
        assert!(
            lock_transfer_spin > 200.0 && lock_transfer_zero < 1e-3,
            "RP-17: VCU active diff gate must use axle |omega| (1..2 rad/s), not car_speed_mps: spin_xfer={lock_transfer_spin:.1}, locked_xfer={lock_transfer_zero:.3}"
        );
    }

    #[test]
    fn heldout_rerbr_round2_starter_past_stall_fade_rp2_2() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "StarterFadeTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
        let dt = 1.0 / 720.0;

        // 1. At `0.85 * idle_omega` (ABOVE `0.5 * idle_omega` stall threshold so `stalled == false`),
        //    holding manual starter in the `0.5..=2.5 s` window must still produce faded starter torque
        //    (`(1 - (0.85-0.75)/0.25) * 80 = 48 N·m`) and accelerate engine_omega faster than no starter.
        let mut st_with = PowertrainState::new(&cfg);
        st_with.current_gear = 1;
        st_with.target_gear = 1;
        st_with.gear_engaged = false;
        st_with.stalled = false;
        st_with.starter_hold_s = 1.0;
        st_with.engine_omega = idle_omega * 0.85;
        let mut dmg_with = VehicleDamageState::default();
        let _ = step_powertrain(
            &cfg,
            &mut st_with,
            &mut dmg_with,
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                ignition_starter: true,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        let mut st_without = PowertrainState::new(&cfg);
        st_without.current_gear = 1;
        st_without.target_gear = 1;
        st_without.gear_engaged = false;
        st_without.stalled = false;
        st_without.engine_omega = idle_omega * 0.85;
        let _ = step_powertrain(
            &cfg,
            &mut st_without,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                ignition_starter: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_with.starter_active,
            "RP2-2: starter must stay active at 0.85*idle_omega even after state.stalled clears"
        );
        assert!(
            st_with.engine_omega > st_without.engine_omega + 0.05,
            "RP2-2: starter torque must be summed into !state.stalled flywheel torque ({:.3} vs {:.3})",
            st_with.engine_omega,
            st_without.engine_omega
        );
        assert!(
            dmg_with.battery_health < 1.0 && dmg_with.starter_health == 1.0,
            "RP2-2/A2-O2-9: faded starter assist must drain battery_health (not starter_health)"
        );

        // A2-O2-9 / A2-R2-1: retail `NGP.dll!0x10045770` + `RBR!0x00506c90` cranks linearly down
        // to `battery_health > 0.0` (NO `>= 0.50` cutoff — `0.50` belongs strictly to
        // `CDrive::IsDrivable`), scales drain by `DamageDifficulty::drive_scale()`, and keeps
        // `CStarterDamage` / `RepairChannel::Starter` gated solely on `!starter_intact`.
        let mut st_low_bat = st_with;
        st_low_bat.engine_omega = 0.0;
        st_low_bat.stalled = true;
        st_low_bat.starter_hold_s = 1.0;
        let mut dmg_low_bat = VehicleDamageState {
            battery_health: 0.45,
            starter_health: 0.20, // dead legacy field must not affect RepairChannel::Starter
            ..VehicleDamageState::default()
        };
        assert_eq!(dmg_low_bat.part_severity_tier(33), 0, "CStarterDamage checks only !starter_intact");
        assert_eq!(dmg_low_bat.channel_damage_01(RepairChannel::Starter), 0.0, "A2-R2-1: RepairChannel::Starter ignores dead starter_health");
        assert_eq!(dmg_low_bat.part_severity_tier(34), 4, "CBatteryDamage reports tier 4 for battery < 0.50");
        let _ = step_powertrain(
            &cfg,
            &mut st_low_bat,
            &mut dmg_low_bat,
            PowertrainStepInput {
                clutch: 1.0,
                auto_clutch: false,
                ignition_starter: true,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_low_bat.starter_active && dmg_low_bat.battery_health < 0.45,
            "A2-R2-1: battery_health=0.45 must still crank linearly and drain battery (active={}, bat={:.6})",
            st_low_bat.starter_active,
            dmg_low_bat.battery_health
        );
        // Verify `drive_scale()` scaling across Off (0.0), Safe (0.2), Reduced (0.6), Realistic (1.0).
        let drain_for_diff = |diff_u8: u8| {
            let mut st_d = st_with;
            st_d.engine_omega = 0.0;
            st_d.stalled = true;
            st_d.starter_hold_s = 1.0;
            let mut dmg_d = VehicleDamageState {
                damage_difficulty: diff_u8,
                battery_health: 0.80,
                ..VehicleDamageState::default()
            };
            let _ = step_powertrain(
                &cfg,
                &mut st_d,
                &mut dmg_d,
                PowertrainStepInput {
                    clutch: 1.0,
                    auto_clutch: false,
                    ignition_starter: true,
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            0.80 - dmg_d.battery_health
        };
        let d_off = drain_for_diff(0);
        let d_safe = drain_for_diff(1);
        let d_red = drain_for_diff(2);
        let d_real = drain_for_diff(3);
        assert!(d_off.abs() < 1e-7, "Off damage must not drain battery, got {d_off}");
        assert!(
            (d_safe - 0.2 * d_real).abs() < 1e-6 && (d_red - 0.6 * d_real).abs() < 1e-6 && d_real > 0.0,
            "A2-O2-9: battery drain must scale linearly by drive_scale (safe={d_safe}, red={d_red}, real={d_real})"
        );

        // A2-O2-3: full `step_powertrain` AWD test where positive `gearbox_out_torque >= 0` plus
        // center-diff transfer drives `front_t < 0`, verifying front mechanical diff still selects
        // `lock_accel` (not `lock_decel`).
        let mut awd_cfg = cfg.clone();
        awd_cfg.drive.drivetrain = DrivetrainType::Awd;
        awd_cfg.drive.center_diff = DiffConfig {
            kind: DiffType::Mechanical,
            lock_accel: 0.90,
            lock_decel: 0.0,
            preload_torque: 1200.0,
            ..DiffConfig::default()
        };
        awd_cfg.drive.front_diff = DiffConfig {
            kind: DiffType::Mechanical,
            lock_accel: 0.85,
            lock_decel: 0.05,
            preload_torque: 0.0,
            ..DiffConfig::default()
        };
        awd_cfg.drive.rear_diff = DiffConfig {
            kind: DiffType::Open,
            ..DiffConfig::default()
        };
        let mut awd_cfg_low_accel = awd_cfg.clone();
        awd_cfg_low_accel.drive.front_diff.lock_accel = 0.05;
        let run_awd_front_split = |c: &CarPhysicsConfig| {
            let mut st_a = PowertrainState::new(c);
            st_a.current_gear = 3;
            st_a.target_gear = 3;
            st_a.engine_omega = 350.0;
            // Front spins much faster than rear -> center diff transfers large negative torque to
            // front axle (`front_t < 0`) while `gearbox_out_torque > 0`; LF != RF wheel speed
            // exercises front diff locking magnitude.
            let out = step_powertrain(
                c,
                &mut st_a,
                &mut VehicleDamageState::default(),
                PowertrainStepInput {
                    wheel_omega: [55.0, 35.0, 5.0, 5.0],
                    throttle: 0.50,
                    clutch: 0.95,
                    auto_clutch: false,
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            (
                out.wheel_drive_torque[0] + out.wheel_drive_torque[1],
                (out.wheel_drive_torque[1] - out.wheel_drive_torque[0]).abs(),
            )
        };
        let (front_sum_hi, front_lock_hi) = run_awd_front_split(&awd_cfg);
        let (_front_sum_lo, front_lock_lo) = run_awd_front_split(&awd_cfg_low_accel);
        assert!(
            front_sum_hi < -50.0 && front_lock_hi > front_lock_lo * 4.0,
            "A2-O2-3: negative post-split front_t ({front_sum_hi:.1}) under positive gearbox_out_torque must still use front lock_accel ({front_lock_hi:.1} vs {front_lock_lo:.1})"
        );

        // A2-O2-4: `DriveTrainLoss_NGP` (`NGP!0x10047350`) gates on `raw_out > 0.0` (gearbox_out_torque),
        // NOT `eff_clutch_torque > 0.0`: Reverse drive (`ratio < 0`, `raw_out < 0`) skips `eta`.
        let mut rev_cfg = cfg.clone();
        rev_cfg.engine.drivetrain_loss = 0.20;
        rev_cfg.drive.drivetrain = DrivetrainType::Rwd;
        let mut rev_zero_loss_cfg = rev_cfg.clone();
        rev_zero_loss_cfg.engine.drivetrain_loss = 0.0;
        let mut st_rev_l = PowertrainState::new(&rev_cfg);
        st_rev_l.current_gear = 0; // Reverse (negative ratio)
        st_rev_l.target_gear = 0;
        st_rev_l.engine_omega = 350.0;
        let mut st_rev_0 = st_rev_l;
        let rev_in = PowertrainStepInput {
            wheel_omega: [-10.0; 4],
            throttle: 1.0,
            clutch: 0.0,
            auto_clutch: false,
            dt,
            ..PowertrainStepInput::default()
        };
        let out_rev_l = step_powertrain(&rev_cfg, &mut st_rev_l, &mut VehicleDamageState::default(), rev_in);
        let out_rev_0 = step_powertrain(&rev_zero_loss_cfg, &mut st_rev_0, &mut VehicleDamageState::default(), rev_in);
        assert!(
            out_rev_l.wheel_drive_torque[2] < -50.0
                && (out_rev_l.wheel_drive_torque[2] - out_rev_0.wheel_drive_torque[2]).abs() < 1e-3,
            "A2-O2-4: Reverse drive (raw_out < 0) must not apply DriveTrainLoss_NGP ({} vs {})",
            out_rev_l.wheel_drive_torque[2],
            out_rev_0.wheel_drive_torque[2]
        );

        // 2. Above `idle_omega`, starter torque must drop to 0 (`starter_active == false`).
        st_with.engine_omega = idle_omega * 1.02;
        st_with.starter_hold_s = 1.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_with,
            &mut dmg_with,
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                ignition_starter: true,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            !st_with.starter_active,
            "RP2-2: starter must fade to zero at/above idle_omega"
        );
    }

    #[test]
    fn heldout_rerbr_round2_active_center_diff_hb_release_ge_rp2_4() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "ActiveHbReleaseTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.drive.drivetrain = DrivetrainType::Awd;
        cfg.drive.center_diff_handbrake_release = 1.0;
        cfg.drive.center_diff.kind = DiffType::Active;
        cfg.drive.center_diff.preload_torque = 1_000.0;
        cfg.drive.center_diff.active_map = crate::car_config::ActiveDiffMap {
            throttle_lock: [1.0; 11],
            brake_lock: [0.0; 11],
            speed_knots_mps: [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0],
            speed_lock: [1.0; 11],
            lock_min: 0.0,
            lock_max: 1.0,
        };
        cfg.drive.front_diff.kind = DiffType::Open;
        cfg.drive.rear_diff.kind = DiffType::Open;

        // 1. Active center diff with `release = 1.0`: full handbrake (`1.0 >= 1.0`) MUST zero
        //    `center_diff_lock_nm` (`RBR!0x00537b85..0x00537b99`).
        let mut st_act = PowertrainState::new(&cfg);
        st_act.current_gear = 2;
        st_act.target_gear = 2;
        st_act.gear_engaged = true;
        let _ = step_powertrain(
            &cfg,
            &mut st_act,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [6.0, 6.0, 3.0, 3.0],
                car_speed_mps: 10.0,
                throttle: 0.8,
                handbrake: 1.0,
                dt: 1.0 / 720.0,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            st_act.center_diff_lock_nm, 0.0,
            "RP2-4: Active center diff must release on handbrake >= release (1.0 >= 1.0)"
        );

        // 2. Non-Active (Mechanical) center diff with `release = 1.0`: retains strict `handbrake > release`
        //    so `1.0 > 1.0` stays coupled (`NGP.dll!0x10049572`).
        let mut cfg_mech = cfg;
        cfg_mech.drive.center_diff.kind = DiffType::Mechanical;
        cfg_mech.drive.center_diff.preload_torque = 400.0;
        let mut st_mech = PowertrainState::new(&cfg_mech);
        st_mech.current_gear = 2;
        st_mech.target_gear = 2;
        st_mech.gear_engaged = true;
        let out_mech = step_powertrain(
            &cfg_mech,
            &mut st_mech,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [6.0, 6.0, 3.0, 3.0],
                car_speed_mps: 10.0,
                throttle: 0.8,
                handbrake: 1.0,
                dt: 1.0 / 720.0,
                ..PowertrainStepInput::default()
            },
        );
        let xfer = (out_mech.wheel_drive_torque[2] - out_mech.wheel_drive_torque[0]).abs();
        assert!(
            xfer > 100.0,
            "RP2-4: Mechanical center diff with release=1.0 must stay coupled at handbrake=1.0 (xfer={xfer:.1})"
        );
    }

    #[test]
    fn ngp_frontier_als_gasket_gear_wear_and_rev_limiter() {
        // P-2: ALS exhaust afterburn factor scaled by redline_rpm / 8000 (`0x0050e470`, `NGP!0x1004ac30`).
        assert_eq!(evaluate_als_afterburn_factor(400.0, 8000.0, 0.0, true), 0.0);
        assert_eq!(evaluate_als_afterburn_factor(6000.0, 8000.0, 0.0, false), 0.0);
        let lifted_8k = evaluate_als_afterburn_factor(8000.0, 8000.0, 0.0, true);
        assert!((lifted_8k - 11.0).abs() < 1e-4, "expected 11.0x at lifted redline, got {lifted_8k}");
        // 6000 RPM diesel/low-rev car (`r = 0.75`): lifted at 6000 RPM must match 11.0x!
        let lifted_6k = evaluate_als_afterburn_factor(6000.0, 6000.0, 0.0, true);
        assert!((lifted_6k - 11.0).abs() < 1e-4, "redline-scaled ALS must reach 11.0x at 6000/6000, got {lifted_6k}");
        // WOT at low RPM (`t = 0, d = +1.0 > 0.4` -> `1 + 0.2*1.0 = 1.2`).
        let wot_low = evaluate_als_afterburn_factor(2000.0, 8000.0, 1.0, true);
        assert!((wot_low - 1.2).abs() < 1e-4, "expected 1.2x at WOT low RPM, got {wot_low}");

        // P-3: Head-gasket wear (`0x0050d870`) collapses T_high 104x->4x with prior damage AND
        // `NGP!0x100e73a0` divides `(r + 0.01)` increment by `headGasketDurability`.
        let mut dmg_fresh = 0.0f32;
        let mut surv_fresh = 1.0f32;
        let mut seed_a = 0x1234_5678u32;
        let p_fresh = step_cylinder_gasket_wear(500.0, 1_500_000.0, &mut dmg_fresh, &mut surv_fresh, &mut seed_a, 1.0);
        let mut dmg_prior = 0.10f32; // d = 1.0 -> T_high = 4 * T_low!
        let mut surv_prior = 1.0f32;
        let mut seed_b = 0x1234_5678u32;
        let p_prior = step_cylinder_gasket_wear(500.0, 1_500_000.0, &mut dmg_prior, &mut surv_prior, &mut seed_b, 1.0);
        assert!(
            p_prior > p_fresh * 100.0,
            "prior gasket damage must collapse T_high 104x->4x (p_fresh={p_fresh}, p_prior={p_prior})"
        );
        // Compare headGasketDurability=1 vs 10 under guaranteed hit (`load >> T_high` -> `prob = 1.0`).
        let mut dmg_dur1 = 0.0f32;
        let mut dmg_dur10 = 0.0f32;
        let mut s1 = 1.0f32;
        let mut s10 = 1.0f32;
        let mut seed1 = 0x9999_1111u32;
        let mut seed10 = 0x9999_1111u32;
        step_cylinder_gasket_wear(600.0, 50_000_000.0, &mut dmg_dur1, &mut s1, &mut seed1, 1.0);
        step_cylinder_gasket_wear(600.0, 50_000_000.0, &mut dmg_dur10, &mut s10, &mut seed10, 10.0);
        assert!(dmg_dur1 > 0.01 && (dmg_dur1 / dmg_dur10 - 10.0).abs() < 1e-4);

        // P-4 / D2-7: Per-gear gearbox crunch wear & NGP `I_in` cancellation (`0x00509210`,
        // `0x005094ca`, `NGP!0x10045550`): `impulse = I_in * dw` cancels against `s = I_in / 0.20`,
        // so light- and heavy-inertia cars incur identical wear & amplitude for the same `dw`
        // (and `GearBoxInertiaOut` is excluded).
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg_light = CarPhysicsConfig::from_documents(
            "GearWearTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg_light.engine.inertia = 0.09;
        cfg_light.drive.gearbox_inertia_in = 0.01; // I_in = 0.10 -> s = 0.5
        cfg_light.drive.gearbox_inertia_out = 0.50; // must be ignored!
        let mut cfg_heavy = cfg_light.clone();
        cfg_heavy.engine.inertia = 0.38;
        cfg_heavy.drive.gearbox_inertia_in = 0.02; // I_in = 0.40 -> s = 2.0
        cfg_heavy.drive.gearbox_inertia_out = 0.01;
        let mut dmg_l = VehicleDamageState::default();
        let mut dmg_h = VehicleDamageState::default();
        let mut sl = 0x5555_aaaa;
        let mut sh = 0x5555_aaaa;
        let amp_l = apply_gear_crunch_wear(&cfg_light, &mut dmg_l, 4, 250.0, 1.0, &mut sl);
        let amp_h = apply_gear_crunch_wear(&cfg_heavy, &mut dmg_h, 4, 250.0, 1.0, &mut sh);
        assert!(
            (dmg_l.gear_health[4] - dmg_h.gear_health[4]).abs() < 1e-6,
            "NGP!0x10045550 I_in cancellation must equalize light vs heavy inertia wear (light={}, heavy={})",
            dmg_l.gear_health[4],
            dmg_h.gear_health[4]
        );
        assert!(
            dmg_l.gear_health[4] < 1.0 && dmg_l.gear_health[4] > 0.999,
            "single 250 rad/s crunch wear should be realistic (~0.0005), got {}",
            dmg_l.gear_health[4]
        );
        assert_eq!(dmg_l.gear_health[2], 1.0, "crunching 3rd gear must leave 1st gear untouched");
        assert!((amp_l - amp_h).abs() < 1e-5 && amp_l > 0.99);
        // At 12 rad/s (~115 RPM), impulse*DAT_1018546c = 0.08 << 0.8 (must NOT saturate to 1.0!).
        let mut s_low = 0x5555_aaaa;
        let amp_low = apply_gear_crunch_wear(&cfg_light, &mut dmg_l, 4, 12.0, 1.0, &mut s_low);
        assert!(amp_low < 0.60, "12 rad/s crunch must not saturate (got {amp_low})");

        // P-6 / D2-10: 2-stage soft rev-limiter cylinder mask (`0x00536ee0`, `NGP!DAT_10185abc`).
        // Over-redline MUST take precedence over torque_cut_active!
        assert_eq!(evaluate_rev_limiter_cylinder_mask(7990.0, 8000.0, false), [true, true, true, true]);
        assert_eq!(evaluate_rev_limiter_cylinder_mask(8015.0, 8000.0, false), [true, false, true, false]);
        assert_eq!(evaluate_rev_limiter_cylinder_mask(8015.0, 8000.0, true), [true, false, true, false]);
        assert_eq!(evaluate_rev_limiter_cylinder_mask(8030.0, 8000.0, true), [false, false, false, false]);
        assert_eq!(evaluate_rev_limiter_cylinder_mask(5000.0, 8000.0, true), [false, true, false, true]);
        // Vanilla 300 RPM window (`EngineType_NGP & 2 == 0`).
        assert_eq!(
            evaluate_rev_limiter_cylinder_mask_with_window(8200.0, 8000.0, 300.0, false),
            [true, false, true, false]
        );
        assert_eq!(
            evaluate_rev_limiter_cylinder_mask_with_window(8310.0, 8000.0, 300.0, false),
            [false, false, false, false]
        );

        // D2-9 + A2-O7-6: per-gear `gear_health` accounting and sequential 1st->Neutral speed guard:
        // (a) retail `RBR!0x005370a0..0x00537108` guards ONLY sequential 1st->Neutral above
        //     `2.7777779 m/s` (`[0x741378]`, `10 km/h`) when `neutral_lock` is active; direct
        //     H-shifter Reverse (`0x00537ae3`) has NO fabricated `> 3.0 m/s` lockout,
        // (b) `apply_gear_crunch_wear` syncs `gearbox_health = min(gear_health)` without overwriting
        //     `.rpl` `gearbox_oil_health`,
        // (c) stripping Reverse must not slow healthy forward gear shifts (`gear_health[target_gear]`).
        let mut dmg_d29 = VehicleDamageState::default();
        dmg_d29.gear_health[4] = 0.50;
        dmg_d29.sync_gearbox_health_from_gears();
        let mut pt_d29 = PowertrainState::new(&cfg_light);
        pt_d29.current_gear = 2;
        pt_d29.target_gear = 2;
        pt_d29.neutral_lock = true;
        assert!(
            pt_d29.admit_gear_request(&cfg_light, &mut dmg_d29, 0, 15.0, 0.0, 1.0, false, true),
            "A2-O7-6: direct H-shifter Reverse must NOT be blocked by fabricated >3.0 m/s lockout"
        );
        assert_eq!(pt_d29.target_gear, 0);
        assert!(
            (dmg_d29.gear_health[0] - 1.0).abs() < 1e-6,
            "direct_gear with clutch pressed must not subtract unprompted wear on request (got {})",
            dmg_d29.gear_health[0]
        );
        assert!(
            (dmg_d29.gearbox_health - 0.50).abs() < 1e-6,
            "direct_gear must keep gearbox_health=min(gear_health)=0.50 (got {})",
            dmg_d29.gearbox_health
        );
        let snap_d29 = dmg_d29.to_rpl_damage_snapshot();
        assert!(
            (snap_d29.drivetrain.gearbox_oil_health - 1.0).abs() < 1e-6,
            "per-gear crunch must not overwrite gearbox_oil_health (got {})",
            snap_d29.drivetrain.gearbox_oil_health
        );
        assert!((snap_d29.drivetrain.gear_health[4] - 0.50).abs() < 1e-6);

        // Verify stripping Reverse (0.15) does NOT slow a shift into healthy 2nd gear (`target_gear = 3`).
        let mut dmg_rev_dead = VehicleDamageState::default();
        dmg_rev_dead.gear_health[0] = 0.15;
        dmg_rev_dead.sync_gearbox_health_from_gears();
        let mut pt_shift = PowertrainState::new(&cfg_light);
        pt_shift.current_gear = 2;
        pt_shift.target_gear = 3;
        pt_shift.gear_engaged = false;
        let t_nom = cfg_light.drive.gear_disengage_time_s + cfg_light.drive.gear_engage_time_s;
        let shift_in = PowertrainStepInput {
            wheel_omega: [20.0; 4],
            car_speed_mps: 5.0,
            throttle: 0.0,
            clutch: 1.0,
            auto_clutch: true,
            dt: 0.005,
            ..PowertrainStepInput::default()
        };
        let mut elapsed = 0.0;
        while elapsed < t_nom + 0.02 {
            step_powertrain(&cfg_light, &mut pt_shift, &mut dmg_rev_dead, shift_in);
            elapsed += 0.005;
        }
        assert!(
            pt_shift.gear_engaged && pt_shift.current_gear == 3,
            "dead Reverse gear must not slow healthy 1st->2nd shift beyond nominal time"
        );

        // D2-R2-1: Live `step_powertrain` overheat reachability on a real shipped NGP pack with
        // `radiator_damage = 1.0`: coolant must boil dry, `engine_temp_k` must climb > 500 K,
        // `cylinder_damage` must grow, and `[NGP] headGasketDurability = 10` must measurably reduce wear!
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if let Ok(vfs) = rbr_formats::vfs::RbrVfs::open_game_root(&game_root)
            && let Ok((pack_name, pack_src)) = crate::car_config::resolve_physics_for_car(
                &game_root,
                Some("Cars/XSARA/XSARA.sgc"),
                None,
            )
            && let Ok(mut cfg1) = crate::car_config::CarPhysicsConfig::load(
                &vfs,
                &pack_name,
                &pack_src,
                crate::surface::StageSurface::Tarmac,
            )
        {
            cfg1.engine.head_gasket_durability = 1.0;
            let mut cfg10 = cfg1.clone();
            cfg10.engine.head_gasket_durability = 10.0;
            let sim_overheat = |c: &CarPhysicsConfig| -> (f32, f32, f32, [f32; 4]) {
                let mut pt = PowertrainState::new(c);
                pt.current_gear = 5;
                pt.target_gear = 5;
                pt.gear_engaged = true;
                let cruise_omega = 4_000.0 * RAD_PER_SEC_PER_RPM;
                let mut dmg = VehicleDamageState {
                    radiator_damage: 1.0,
                    ..VehicleDamageState::default()
                };
                let ratio = c.drive.total_ratio(5).max(1.0);
                let w_om = cruise_omega / ratio;
                let step_in = PowertrainStepInput {
                    wheel_omega: [w_om; 4],
                    car_speed_mps: 25.0,
                    throttle: 1.0,
                    clutch: 0.0,
                    auto_clutch: true,
                    dt: 0.01,
                    ..PowertrainStepInput::default()
                };
                for _ in 0..26_000 {
                    // Keep block alive and RPM steady during controlled 260 s thermal durability soak.
                    dmg.engine_health = 1.0;
                    pt.engine_omega = cruise_omega;
                    step_powertrain(c, &mut pt, &mut dmg, step_in);
                }
                let cyl_sum: f32 = dmg.cylinder_damage.iter().sum();
                (pt.engine_temp_k, pt.engine_coolant_mass_kg, cyl_sum, dmg.cylinder_damage)
            };
            let (t1, m1, cyl1, d1) = sim_overheat(&cfg1);
            let (_, _, cyl10, d10) = sim_overheat(&cfg10);
            assert!(
                t1 > 550.0 && m1 < 0.01,
                "D2-R2-1: destroyed radiator WOT must boil coolant dry and heat block > 550 K (T={t1:.1} K, mass={m1:.3} kg)"
            );
            assert!(
                cyl1 > 0.05,
                "D2-R2-1: live step_powertrain overheat must accumulate cylinder_damage (T={t1:.1} K, cyl1={cyl1:.4}, per_cyl={d1:?})"
            );
            assert!(
                cyl10 < cyl1 * 0.75,
                "D2-R2-1: headGasketDurability=10 must measurably reduce live gasket wear (dur1={cyl1:.4} {d1:?}, dur10={cyl10:.4} {d10:?})"
            );

            // D2-R3-1: A dry-jacket stalled/stopped engine must cool back toward ambient and
            // MUST NOT drain `engine_health` while parked (`engine_firing == false`).
            let mut pt_park = PowertrainState::new(&cfg1);
            pt_park.engine_coolant_mass_kg = 0.0;
            pt_park.engine_coolant_temp_k = 420.0;
            pt_park.engine_temp_k = 480.0;
            pt_park.engine_omega = 0.0;
            pt_park.stalled = true;
            let mut dmg_park = VehicleDamageState {
                engine_health: 0.80,
                radiator_damage: 1.0,
                ..VehicleDamageState::default()
            };
            let park_in = PowertrainStepInput {
                auto_clutch: false,
                dt: 0.05,
                ..PowertrainStepInput::default()
            };
            for _ in 0..600 {
                step_powertrain(&cfg1, &mut pt_park, &mut dmg_park, park_in);
            }
            assert!(
                pt_park.engine_coolant_temp_k < 400.0,
                "D2-R3-1: dry jacket coolant temp must cool toward ambient when parked (got {:.1} K)",
                pt_park.engine_coolant_temp_k
            );
            assert!(
                (dmg_park.engine_health - 0.80).abs() < 1e-6,
                "D2-R3-1: stalled/parked engine must not drain engine_health (got {:.4})",
                dmg_park.engine_health
            );
        }
    }

    #[test]
    fn stage1b2_m4_active_diff_hydraulics_damage_lockout() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "HydraulicsLockoutTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.drive.drivetrain = DrivetrainType::Awd;
        let full_lock_map = crate::car_config::ActiveDiffMap {
            throttle_lock: [1.0; 11],
            brake_lock: [0.0; 11],
            speed_knots_mps: [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0],
            speed_lock: [1.0; 11],
            lock_min: 0.0,
            lock_max: 1.0,
        };
        cfg.drive.center_diff.kind = DiffType::Active;
        cfg.drive.center_diff.preload_torque = 1_000.0;
        cfg.drive.center_diff.active_map = full_lock_map;
        cfg.drive.front_diff.kind = DiffType::Active;
        cfg.drive.front_diff.preload_torque = 600.0;
        cfg.drive.front_diff.active_map = full_lock_map;
        cfg.drive.rear_diff.kind = DiffType::Active;
        cfg.drive.rear_diff.preload_torque = 600.0;
        cfg.drive.rear_diff.active_map = full_lock_map;

        let step_in = PowertrainStepInput {
            wheel_omega: [6.0, 4.0, 3.5, 2.5],
            car_speed_mps: 12.0,
            throttle: 0.9,
            clutch: 1.0,
            dt: 1.0 / 720.0,
            ..PowertrainStepInput::default()
        };

        let mut st_ok = PowertrainState::new(&cfg);
        st_ok.current_gear = 2;
        st_ok.target_gear = 2;
        st_ok.gear_engaged = true;
        let mut dmg_ok = VehicleDamageState::default();
        let out_ok = step_powertrain(&cfg, &mut st_ok, &mut dmg_ok, step_in);

        // Build failed-hydraulics damage via retail `RplDamageSnapshot` (`CDrive::CDamage+0x90 == 0`).
        let mut snap = RplDamageSnapshot::default();
        snap.drivetrain.hydraulics_intact = 0;
        let mut dmg_fail = VehicleDamageState::from_rpl_damage_snapshot(&snap);
        assert!(!dmg_fail.hydraulics_intact);
        assert_eq!(
            dmg_fail.to_rpl_damage_snapshot().drivetrain.hydraulics_intact,
            0,
            "failed hydraulics_intact must round-trip through RplDamageSnapshot"
        );

        let mut st_fail = PowertrainState::new(&cfg);
        st_fail.current_gear = 2;
        st_fail.target_gear = 2;
        st_fail.gear_engaged = true;
        let out_fail = step_powertrain(&cfg, &mut st_fail, &mut dmg_fail, step_in);

        // Intact hydraulics transfers strong locking torque across front/rear and left/right;
        // failed hydraulics (`0x00504570`) must zero all active diff lock pressure (L == R on each axle,
        // F/R delta purely from base torque split with zero active lock transfer).
        let lr_front_ok = (out_ok.wheel_drive_torque[1] - out_ok.wheel_drive_torque[0]).abs();
        let lr_front_fail = (out_fail.wheel_drive_torque[1] - out_fail.wheel_drive_torque[0]).abs();
        let lr_rear_fail = (out_fail.wheel_drive_torque[3] - out_fail.wheel_drive_torque[2]).abs();
        assert!(
            lr_front_ok > 100.0,
            "intact active front diff must transfer torque across L/R (got {lr_front_ok:.2})"
        );
        assert!(
            lr_front_fail < 1e-3 && lr_rear_fail < 1e-3,
            "failed hydraulics must zero active diff lock torque (front_lr={lr_front_fail:.3}, rear_lr={lr_rear_fail:.3})"
        );
    }

    #[test]
    fn stage1b2_l17_exhaust_backfire_exact_0x0050e520_lcg_and_intensity() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "BackfireTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut st = PowertrainState::new(&cfg);
        st.engine_omega = 5_000.0 * RAD_PER_SEC_PER_RPM;
        // Choose an LCG seed whose next roll `(seed*0x02000081 - 0x19dc0be3) % 100001 * 1e-5` is < 0.05.
        let mut seed = 1u32;
        loop {
            let next = seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
            if ((next % 100_001) as f32 * 1e-5) < 0.05 {
                break;
            }
            seed += 1;
        }
        st.lcg_seed = seed;
        // First step seeds elapsed > 0 with unburned fuel = 0.01 (below old heuristic 0.02 gate),
        // then second step rolls against exact `min(elapsed*40,1)*min(fuel*999.9999,0.9)`.
        st.unburned_exhaust_fuel = 0.01;
        // Step with dt = 0.05 at zero throttle so elapsed accumulates if needed and rolls.
        let mut popped_intensity = 0.0f32;
        for _ in 0..3 {
            st.unburned_exhaust_fuel = 0.01;
            st.lcg_seed = seed;
            step_exhaust_backfire(&cfg, &mut st, true, 0.5, 0.05);
            if st.als_backfire_active {
                popped_intensity = st.als_backfire_intensity;
                break;
            }
        }
        // `0x0050e5f1`: intensity = min(fuel * 50.0, 1.0) = 0.50 (after exponential decay or exact fuel=0.01).
        assert!(
            popped_intensity > 0.40 && popped_intensity <= 0.51,
            "RBR!0x0050e520 must pop on fuel=0.01 with intensity=min(fuel*50,1)~0.50, got {popped_intensity}"
        );
    }

    #[test]
    fn stage1b2_l19_coolant_boiloff_clamps_liquid_temp_at_413k() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "CoolantBoilTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut st = PowertrainState::new(&cfg);
        st.engine_omega = 6_000.0 * RAD_PER_SEC_PER_RPM;
        st.engine_temp_k = 540.0;
        st.engine_coolant_temp_k = 412.9;
        st.engine_coolant_mass_kg = 2.0;
        st.radiator_coolant_temp_k = 412.0;
        let mut dmg = VehicleDamageState {
            radiator_damage: 0.9,
            water_pump_intact: false,
            ..VehicleDamageState::default()
        };
        for _ in 0..10 {
            st.engine_temp_k = 540.0;
            step_engine_cooling(&cfg, &mut st, &mut dmg, 0.0, 1.0, true, 5.0, 293.15, 0.1);
            assert!(
                st.engine_coolant_mass_kg > 0.5,
                "expected liquid coolant remaining during short boil test"
            );
            assert!(
                st.engine_coolant_temp_k <= COOLANT_BOIL_TEMP_K + 1e-4,
                "RBR!0x0052e400 must clamp liquid coolant temp at 413.0 K while liquid remains, got {}",
                st.engine_coolant_temp_k
            );
        }
        assert!(
            st.engine_coolant_mass_kg < 1.99,
            "excess heat above 413.0 K must boil off liquid coolant mass (got {})",
            st.engine_coolant_mass_kg
        );
        // Verify exact latent heat ratio (L_vap = 2.5e6, c_p = 4180): 10 K excess on 2.0 kg boils 0.03344 kg.
        let mut m = 2.0f32;
        let mut t = 423.0f32;
        let dm = coolant_boiloff(&mut m, &mut t);
        assert!((t - 413.0).abs() < 1e-5);
        assert!((dm - (10.0 * 4180.0 * 2.0 / 2_500_000.0)).abs() < 1e-5);
    }

    #[test]
    fn ngp_torque_curve_skips_trailing_zero_knots_and_clamps_high_end_on_ds3_r3_max() {
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let ds3_dir = game_root.join("Physics/Citroen DS3 R3-MAX");
        if !ds3_dir.is_dir() {
            return;
        }
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).unwrap();
        let cfg = CarPhysicsConfig::load(
            &vfs,
            "Citroen DS3 R3-MAX",
            &rbr_formats::vfs::CarPhysicsSource::Directory(ds3_dir),
            crate::surface::StageSurface::Tarmac,
        )
        .unwrap();
        // `Citroen DS3 R3-MAX`: MaxTorque_NGP = 430 Nm, RPMLimit = 6800, last positive knot =
        // (6300 RPM, 0.565 = 242.95 Nm), followed by trailing (7000 RPM, 0.0) skipped by NGP!0x1004afb2.
        let tq_6300 = cfg.engine.sample_full_torque_nm(6_300.0);
        let tq_6800 = cfg.engine.sample_full_torque_nm(6_800.0);
        let tq_7500 = cfg.engine.sample_full_torque_nm(7_500.0);
        assert!(
            (tq_6300 - 242.95).abs() < 0.5,
            "expected ~242.95 Nm at 6300 RPM, got {tq_6300}"
        );
        assert!(
            (tq_6800 - tq_6300).abs() < 0.5 && tq_6800 > 240.0,
            "NGP!0x1004a7f0 + 0x1004afb2 must flat-clamp DS3 R3-MAX at 6800 RPM to ~242.95 Nm (not 69.41 Nm!), got {tq_6800}"
        );
        assert!(
            (tq_7500 - tq_6300).abs() < 0.5,
            "NGP!0x1004a814 must flat-clamp past final knot to y.last(), got {tq_7500}"
        );
    }

    #[test]
    fn adiabatic_turbo_ode_matches_c3_wrc_wot_spool_wastegate_and_bov() {
        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let c3_dir = game_root.join("Physics/Citroen C3 WRC 2017");
        if !c3_dir.is_dir() {
            return;
        }
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).unwrap();
        let cfg = CarPhysicsConfig::load(
            &vfs,
            "Citroen C3 WRC 2017",
            &rbr_formats::vfs::CarPhysicsSource::Directory(c3_dir),
            crate::surface::StageSurface::Gravel,
        )
        .unwrap();
        let mut st = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        let dt = 1.0 / 300.0;
        let omega = 4_200.0 * RAD_PER_SEC_PER_RPM;
        let w_om = omega / cfg.drive.total_ratio(4).max(1.0);
        let mut inp = PowertrainStepInput {
            wheel_omega: [w_om; 4],
            car_speed_mps: 25.0,
            throttle: 1.0,
            clutch: 0.0,
            auto_clutch: true,
            dt,
            ..PowertrainStepInput::default()
        };
        // 0.8 s WOT spool @ 4200 RPM -> ~+1.49 bar; settle to 2.0 s -> clean ~+1.59 bar without surge (NGP 0x517ec6).
        for _ in 0..240 {
            st.engine_omega = omega;
            let _ = step_powertrain(&cfg, &mut st, &mut dmg, inp);
        }
        assert!(
            st.boost_bar > 1.20 && st.boost_bar < 1.85,
            "expected C3 WRC 0.8 s WOT spool in (1.20, 1.85) bar, got boost={:.3} bar",
            st.boost_bar
        );
        for _ in 0..360 {
            st.engine_omega = omega;
            let _ = step_powertrain(&cfg, &mut st, &mut dmg, inp);
        }
        assert!(
            st.boost_bar > 1.35 && st.boost_bar < 1.85 && !st.turbo_surge,
            "expected C3 WRC steady WOT boost in (1.35, 1.85) bar without surge (NGP 0x517ec6), got boost={:.3} bar surge={}",
            st.boost_bar,
            st.turbo_surge
        );
        let boost_before_lift = st.boost_bar;

        // Throttle lift 1.0 -> 0.0: BOV must open (`turbo_bov_flow > 0.2 kg/s`) and vent boost rapidly.
        inp.throttle = 0.0;
        let mut peak_bov = 0.0f32;
        for _ in 0..60 {
            st.engine_omega = omega;
            let _ = step_powertrain(&cfg, &mut st, &mut dmg, inp);
            peak_bov = peak_bov.max(st.turbo_bov_flow);
        }
        assert!(
            peak_bov > 0.20,
            "expected BOV opening flow > 0.20 kg/s on throttle lift, got {peak_bov:.4}"
        );
        assert!(
            st.boost_bar < boost_before_lift * 0.55,
            "expected BOV to rapidly vent boost on throttle lift (before={boost_before_lift:.3}, after={:.3})",
            st.boost_bar
        );
    }

    #[test]
    fn two_parcel_thermostat_mixer_and_water_pump_gate() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "ThermoMixTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut st = PowertrainState::new(&cfg);
        let dmg_ok = VehicleDamageState::default();
        st.engine_coolant_mass_kg = cfg.engine.thermal.engine_coolant_mass_kg;
        st.engine_coolant_temp_k = 380.0;
        st.radiator_coolant_mass_kg = cfg.engine.thermal.radiator_coolant_mass_kg;
        st.radiator_coolant_temp_k = 340.0;
        let total_mass_before = st.engine_coolant_mass_kg + st.radiator_coolant_mass_kg;
        let total_enthalpy_before = st.engine_coolant_mass_kg * st.engine_coolant_temp_k
            + st.radiator_coolant_mass_kg * st.radiator_coolant_temp_k;
        step_thermostat_circulation(&cfg, &mut st, &dmg_ok, 0.1);
        let total_mass_after = st.engine_coolant_mass_kg + st.radiator_coolant_mass_kg;
        let total_enthalpy_after = st.engine_coolant_mass_kg * st.engine_coolant_temp_k
            + st.radiator_coolant_mass_kg * st.radiator_coolant_temp_k;
        assert!((total_mass_after - total_mass_before).abs() < 1e-4);
        assert!((total_enthalpy_after - total_enthalpy_before).abs() < 1e-2);
        assert!(st.engine_coolant_temp_k < 380.0 && st.radiator_coolant_temp_k > 340.0);

        // Damaged radiator loses 10% * rad_dmg of returning parcel mass (`0x00518610`).
        let dmg_leak = VehicleDamageState {
            radiator_damage: 1.0,
            ..VehicleDamageState::default()
        };
        let mass_pre_leak = st.engine_coolant_mass_kg + st.radiator_coolant_mass_kg;
        step_thermostat_circulation(&cfg, &mut st, &dmg_leak, 0.1);
        assert!(
            st.engine_coolant_mass_kg + st.radiator_coolant_mass_kg < mass_pre_leak - 1e-3
                && st.radiator_leak_rate_kg_s > 0.0,
            "damaged radiator must leak 10% * rad_dmg of returning coolant mass"
        );
    }

    #[test]
    fn bundle2_nrepair_34_classes_inclusive_thresholds_and_retail_quirks() {
        // Shared evaluator `0x00500380` uses inclusive `<=`.
        let mut dmg = VehicleDamageState {
            clutch_health: 0.40,
            ..VehicleDamageState::default()
        };
        assert_eq!(dmg.clutch_damage_level(), 4, "0x00500e90: 0.40 <= 0.40 -> tier 4");
        assert_eq!(dmg.part_severity_tier(32), 4);
        dmg.clutch_health = 0.60;
        assert_eq!(dmg.part_severity_tier(32), 3);
        dmg.clutch_health = 0.95;
        assert_eq!(dmg.part_severity_tier(32), 1);
        dmg.clutch_health = 0.951;
        assert_eq!(dmg.part_severity_tier(32), 0);

        // `CBodyWorkDamage::vfn_01` (`0x00500870`) clamps zones `<= 0.15f`, never zeroing.
        dmg.deform_zones = [0.72; 64];
        dmg.deform_zones[1] = 0.08;
        assert_eq!(dmg.part_severity_tier(29), 3);
        dmg.apply_nrepair(29);
        assert!((dmg.deform_zones[0] - 0.15).abs() < 1e-6);
        assert!((dmg.deform_zones[1] - 0.08).abs() < 1e-6);

        // `CGearboxDamage::vfn_01` (`0x005005f0`) repairs gears but leaves `gearbox_oil_health` intact!
        dmg.gear_health[2] = 0.45;
        dmg.gearbox_oil_health = 0.55;
        assert_eq!(dmg.part_severity_tier(30), 3);
        dmg.apply_nrepair(30);
        assert_eq!(dmg.gear_health[2], 1.0);
        assert!((dmg.gearbox_oil_health - 0.55).abs() < 1e-6);

        // Retail unsorted threshold quirks (`STAGE-B-S4-3`):
        // `CTurboHosingDamage` (`0x00500cb0`): `[0.0, 0.05, 0.02] -> [0, 2, 3]`
        dmg.turbo_hosing_damage = 0.03;
        assert_eq!(dmg.part_severity_tier(21), 2);
        dmg.turbo_hosing_damage = 0.08;
        assert_eq!(dmg.part_severity_tier(21), 0, "0x00500cb0 unsorted quirk: > 0.05 falls past table");
        // `CEngineRadiatorDamage` (`0x00500d60`): `[0.80, 0.09, 0.97, 0.995] -> [4, 3, 2, 1]`
        dmg.radiator_damage = 0.15; // 1 - 0.15 = 0.85 -> skips 0.80 and 0.09, hits 0.97 -> tier 2
        assert_eq!(dmg.part_severity_tier(10), 2);
        dmg.radiator_damage = 0.25; // 1 - 0.25 = 0.75 <= 0.80 -> tier 4
        assert_eq!(dmg.part_severity_tier(10), 4);

        // Tier-5 classes (`CBrakeCircuitDamage`, `CMountedBodyDamage`, `CHingedBodyDamage`, `CDriveShaftDamage`)
        dmg.brake_circuit_intact = false;
        assert_eq!(dmg.part_severity_tier(37), 5);
        assert_eq!(part_severity_label(5), "Lost");
        assert_eq!(part_severity_bstrings_key(5), "D_LOST");
        dmg.apply_nrepair(37);
        assert!(dmg.brake_circuit_intact);

        dmg.set_panel_state(SgcDetachablePanelKind::DoorLeft, 1); // loose DoorL -> HingedLock (`pid 41` -> tier 4)
        assert_eq!(dmg.part_severity_tier(41), 4);
        assert_eq!(dmg.part_severity_tier(40), 0);
        dmg.apply_nrepair(41);
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::DoorLeft), 0);
        dmg.set_panel_state(SgcDetachablePanelKind::DoorLeft, 2); // detached DoorL -> HingedBody (`pid 40` -> tier 5)
        assert_eq!(dmg.part_severity_tier(40), 5);

        // NGP `CWheelDamage` (`0x1005fc10` + `0x10063dc0`): 8-float mean across radial + axial quadrants.
        dmg.rim_quadrant_damage[1] = [0.60; 4];
        dmg.rim_axial_quadrant_damage[1] = [0.20; 4];
        assert!((dmg.wheel_rim_mean_damage_01(1) - 0.40).abs() < 1e-6);
        assert_eq!(dmg.part_severity_tier(125), 1, "0x100624c0: 0.40 <= 0.40 -> tier 1");
        dmg.rim_axial_quadrant_damage[1] = [0.60; 4];
        assert_eq!(dmg.part_severity_tier(125), 2, "0x100624c0: 0.60 <= 0.60 -> tier 2");
        dmg.apply_nrepair(125);
        assert_eq!(dmg.wheel_rim_mean_damage_01(1), 0.0);

        // Replay HGMD snapshot roundtrip preserves the 7 new retail damage fields.
        dmg.turbo_oil_damage = 0.42;
        dmg.diff_health = [0.7, 0.8, 0.9];
        dmg.brake_caliper_intact = [true, false, true, true];
        dmg.steering_rod_damage = [0.3, 0.1, 0.0, 0.2];
        dmg.control_arm_damage = [0.0, 0.6, 0.4, 0.0];
        dmg.rim_axial_quadrant_damage[0] = [0.1, 0.2, 0.3, 0.4];
        dmg.exhaust_spring_intact = false;
        let mut snap = rbr_formats::replay::RplDamageSnapshot::default();
        dmg.apply_to_rpl_damage_snapshot(&mut snap);
        let rt = VehicleDamageState::from_rpl_damage_snapshot(&snap);
        assert!((rt.turbo_oil_damage - 0.42).abs() < 1e-5);
        assert!((rt.diff_health[0] - 0.7).abs() < 1e-5);
        assert!(!rt.brake_caliper_intact[1]);

        // Retail `NRepair` parity checks (`0x00500d60`, `0x00500cb0`, `0x00500b90`, `0x00501520`):
        let mut dmg_r = VehicleDamageState {
            radiator_damage: 0.15,
            ..VehicleDamageState::default()
        };
        assert_eq!(dmg_r.part_severity_tier(10), 2);
        dmg_r.turbo_hosing_damage = 0.03;
        assert_eq!(dmg_r.part_severity_tier(21), 2);
        dmg_r.turbo_hosing_damage = 0.08;
        assert_eq!(dmg_r.part_severity_tier(21), 0);
        dmg_r.turbo_damage = 0.92;
        dmg_r.turbo_oil_damage = 0.0;
        assert_eq!(dmg_r.part_severity_tier(20), 0);
        dmg_r.turbo_damage = 0.0;
        dmg_r.turbo_oil_damage = 0.92;
        assert_eq!(dmg_r.part_severity_tier(20), 0);
        dmg_r.diff_intact = [true, false, true];
        dmg_r.diff_health = [1.0, 0.2, 1.0];
        assert_eq!(dmg_r.node_severity_tier(90, "FrontDiff"), 0);
        assert_eq!(dmg_r.node_severity_tier(91, "CenterDiff"), 4);
        assert!((rt.steering_rod_damage[0] - 0.3).abs() < 1e-5);
        assert!((rt.control_arm_damage[1] - 0.6).abs() < 1e-5);
        assert!((rt.rim_axial_quadrant_damage[0][3] - 0.4).abs() < 1e-5);
        assert!(!rt.exhaust_spring_intact);
    }

    #[test]
    fn audit_b1_h1_h2_m3_m4_m5_and_p3_drivetrain_parity() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "AuditB1Test".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.engine.is_turbo = true;
        let dt = 1.0 / 300.0;

        // H1-1: Broken brake circuit zeroes front footbrake torque while keeping rear & handbrake active.
        let mut pt = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState {
            brake_circuit_intact: false,
            ..VehicleDamageState::default()
        };
        let out_brk = step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            PowertrainStepInput {
                wheel_omega: [40.0; 4],
                car_speed_mps: 15.0,
                brake: 1.0,
                handbrake: 0.5,
                dt,
                ..Default::default()
            },
        );
        assert_eq!(out_brk.wheel_brake_torque_max[0], 0.0);
        assert_eq!(out_brk.wheel_brake_torque_max[1], 0.0);
        assert!(out_brk.wheel_brake_torque_max[2] > 0.0);
        assert!(out_brk.wheel_brake_torque_max[3] > 0.0);

        // H1-2: Broken gear actuator locks current gear against all shifts.
        let mut pt_act = PowertrainState::new(&cfg);
        pt_act.current_gear = 3;
        pt_act.target_gear = 3;
        let mut dmg_act = VehicleDamageState {
            gear_actuator_intact: false,
            ..VehicleDamageState::default()
        };
        assert!(!pt_act.admit_gear_request(&cfg, &mut dmg_act, 4, 20.0, 60.0, 0.0, true, false));
        let _ = step_powertrain(
            &cfg,
            &mut pt_act,
            &mut dmg_act,
            PowertrainStepInput {
                direct_gear: Some(4),
                dt: 0.05,
                ..Default::default()
            },
        );
        assert_eq!(pt_act.current_gear, 3);
        assert_eq!(pt_act.target_gear, 3);

        // H1-3: Broken corner driveshaft zeroes drive torque on that wheel.
        let mut pt_ds = PowertrainState::new(&cfg);
        pt_ds.current_gear = 2;
        pt_ds.target_gear = 2;
        pt_ds.engine_omega = 450.0;
        pt_ds.omega_smooth = 450.0;
        let mut dmg_ds = VehicleDamageState::default();
        dmg_ds.driveshaft_intact[0] = false;
        let out_ds = step_powertrain(
            &cfg,
            &mut pt_ds,
            &mut dmg_ds,
            PowertrainStepInput {
                wheel_omega: [25.0; 4],
                car_speed_mps: 8.0,
                throttle: 1.0,
                dt,
                ..Default::default()
            },
        );
        assert_eq!(out_ds.wheel_drive_torque[0], 0.0);
        assert!(out_ds.wheel_drive_torque[1] > 0.0);

        // H1-4: Broken non-Spool front diff (`diff_intact[1] = false`) degrades to Open (zero active lock).
        let mut cfg_diff = cfg.clone();
        cfg_diff.drive.front_diff.kind = DiffType::Active;
        cfg_diff.drive.front_diff.preload_torque = 400.0;
        let mut pt_df = PowertrainState::new(&cfg_diff);
        let mut dmg_df = VehicleDamageState::default();
        dmg_df.diff_intact[1] = false;
        let _ = step_powertrain(
            &cfg_diff,
            &mut pt_df,
            &mut dmg_df,
            PowertrainStepInput {
                wheel_omega: [30.0, 50.0, 40.0, 40.0],
                car_speed_mps: 15.0,
                throttle: 1.0,
                dt,
                ..Default::default()
            },
        );
        assert_eq!(pt_df.front_diff_lock_nm, 0.0);

        // H2: Over-rev drains oil_level (+0x58), and oil_level < 0.101 kills engine (+0x74=0) & triggers fire.
        let mut pt_ov = PowertrainState::new(&cfg);
        let mut dmg_ov = VehicleDamageState {
            oil_level: 0.11,
            ..VehicleDamageState::default()
        };
        let over_omega = cfg.engine.rpm_limit * RAD_PER_SEC_PER_RPM * 1.15;
        for _ in 0..100 {
            pt_ov.engine_omega = over_omega;
            pt_ov.omega_smooth = over_omega;
            let _ = step_powertrain(
                &cfg,
                &mut pt_ov,
                &mut dmg_ov,
                PowertrainStepInput {
                    clutch: 1.0,
                    auto_clutch: false,
                    dt,
                    ..Default::default()
                },
            );
        }
        assert!(dmg_ov.oil_level < 0.101);
        assert!(!dmg_ov.engine_alive);
        assert!(dmg_ov.engine_fire_triggered);
        assert!(!dmg_ov.is_car_drivable());

        // H2-b + M5: oil_pump_health scales oil_pressure_pa; turbo_oil_damage (not turbo_damage) leaks oil.
        let mut pt_oil1 = PowertrainState::new(&cfg);
        pt_oil1.engine_omega = 400.0;
        let mut dmg_oil1 = VehicleDamageState {
            oil_pump_health: 0.25,
            engine_health: 1.0,
            ..Default::default()
        };
        let _ = step_engine_oil_network(&cfg, &mut pt_oil1, &mut dmg_oil1, 0.01);
        let mut pt_oil2 = PowertrainState::new(&cfg);
        pt_oil2.engine_omega = 400.0;
        let mut dmg_oil2 = VehicleDamageState::default();
        let _ = step_engine_oil_network(&cfg, &mut pt_oil2, &mut dmg_oil2, 0.01);
        assert!((pt_oil1.oil_pressure_pa - 0.25 * pt_oil2.oil_pressure_pa).abs() < 1.0);

        let mut pt_t1 = PowertrainState::new(&cfg);
        pt_t1.engine_omega = 400.0;
        let mut dmg_t1 = VehicleDamageState {
            turbo_damage: 0.9,
            turbo_oil_damage: 0.0,
            ..Default::default()
        };
        let _ = step_engine_oil_network(&cfg, &mut pt_t1, &mut dmg_t1, 1.0);
        let mut pt_t2 = PowertrainState::new(&cfg);
        pt_t2.engine_omega = 400.0;
        let mut dmg_t2 = VehicleDamageState {
            turbo_damage: 0.0,
            turbo_oil_damage: 0.9,
            ..Default::default()
        };
        let _ = step_engine_oil_network(&cfg, &mut pt_t2, &mut dmg_t2, 1.0);
        assert!((dmg_t1.oil_level - 1.0).abs() < 1e-6, "turbo_damage (+0x6c) must not leak sump oil");
        assert!(dmg_t2.oil_level < 0.999, "turbo_oil_damage (+0x70) must leak sump oil");

        // M3: Spinning engine above alive_omega_thresh keeps firing even with oil_pump_health == 0.
        let mut pt_m3 = PowertrainState::new(&cfg);
        pt_m3.engine_omega = 400.0;
        pt_m3.omega_smooth = 400.0;
        let mut dmg_m3 = VehicleDamageState {
            oil_pump_health: 0.0,
            oil_level: 0.8,
            engine_alive: true,
            ..Default::default()
        };
        let out_m3 = step_powertrain(
            &cfg,
            &mut pt_m3,
            &mut dmg_m3,
            PowertrainStepInput {
                throttle: 1.0,
                clutch: 1.0,
                auto_clutch: false,
                dt,
                ..Default::default()
            },
        );
        assert!(out_m3.engine_torque_nm > 0.0, "spinning engine with oil_pump=0 must stay alive above omega thresh");

        // M4: Damaged cylinder (0.50 < 0.70) experiences stochastic misfire and dumps unburned fuel.
        let mut pt_m4 = PowertrainState::new(&cfg);
        pt_m4.engine_omega = 450.0;
        pt_m4.omega_smooth = 450.0;
        let mut dmg_m4 = VehicleDamageState {
            cylinder_damage: [0.55, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        for _ in 0..200 {
            step_engine_intake_thermo(
                &cfg,
                &mut pt_m4,
                &mut dmg_m4,
                1.0,
                true,
                101_325.0,
                293.15,
                1.225,
                dt,
            );
        }
        assert!(
            pt_m4.unburned_exhaust_fuel > 0.0,
            "stochastic misfire at cylinder_damage=0.55 must dump unburned fuel into exhaust"
        );

        // P-3 + A2-O3-4 + A2-R3-1 (`RBR!0x00537add`): `admit_gear_request` (DirectGear) must NOT
        // enforce sequential `gear_protection` (which lives exclusively in `VehicleSim::shift_down`).
        let mut pt_gp = PowertrainState::new(&cfg);
        pt_gp.current_gear = 5;
        pt_gp.target_gear = 5;
        pt_gp.gear_protection = true;
        let r5 = cfg.drive.gear_ratios[5];
        let r4 = cfg.drive.gear_ratios[4];
        let mut dmg_gp = VehicleDamageState::default();
        pt_gp.engine_omega = (cfg.engine.rpm_limit * 1.02 * (r5 / r4)) * RAD_PER_SEC_PER_RPM;
        assert!(
            pt_gp.admit_gear_request(&cfg, &mut dmg_gp, 4, 45.0, 10.0, 0.0, true, false),
            "A2-R3-1: DirectGear admit_gear_request must bypass sequential gear_protection (RBR!0x00537add)"
        );

        // A2-O3-1: NGP `0x10045770..0x1004591a` never auto-cranks stalled auto-clutch cars with
        // `ignition_starter = false`, and never loop-resets `starter_hold_s` past 2.5 s while held.
        let mut pt_ac = PowertrainState::new(&cfg);
        let mut dmg_ac = VehicleDamageState::default();
        pt_ac.stalled = true;
        pt_ac.engine_omega = 0.0;
        for _ in 0..300 {
            let _ = step_powertrain(
                &cfg,
                &mut pt_ac,
                &mut dmg_ac,
                PowertrainStepInput {
                    auto_clutch: true,
                    throttle: 0.9,
                    ignition_starter: false,
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert!(
            !pt_ac.starter_active && pt_ac.starter_hold_s == 0.0 && pt_ac.stalled,
            "A2-O3-1: auto_clutch + throttle without ignition_starter must never crank"
        );
        // Holding ignition_starter continuously past 2.5 s on an impeded stalled engine must stop
        // cranking at 2.5 s and NOT loop-reset `starter_hold_s` back into `(0.5, 2.5]`.
        let mut cranked_inside_window = false;
        for tick in 0..900 {
            pt_ac.engine_omega = 0.0;
            pt_ac.stalled = true;
            let _ = step_powertrain(
                &cfg,
                &mut pt_ac,
                &mut dmg_ac,
                PowertrainStepInput {
                    auto_clutch: true,
                    ignition_starter: true,
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            if tick == 300 {
                cranked_inside_window = pt_ac.starter_active;
            }
            if tick >= 760 {
                assert!(
                    !pt_ac.starter_active,
                    "A2-O3-1: starter must stay off past 2.5 s while ignition_starter stays held (tick {tick})"
                );
            }
        }
        assert!(
            cranked_inside_window && !pt_ac.starter_active && pt_ac.starter_hold_s > 2.5,
            "A2-O3-1: continuous ignition_starter hold must crank inside (0.5, 2.5] and never loop-reset past 2.5 s"
        );

        // A2-O3-2: RBRControls has no clutchless Reverse standstill bypass and no >= 300 RPM floor.
        let mut pt_cb = PowertrainState::new(&cfg);
        let mut dmg_cb = VehicleDamageState::default();
        pt_cb.clutch_bite_mode = ClutchBiteMode::Synchro;
        pt_cb.current_gear = 1;
        pt_cb.target_gear = 1;
        pt_cb.engine_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(
            &cfg,
            &mut pt_cb,
            &mut dmg_cb,
            PowertrainStepInput {
                wheel_omega: [0.0; 4],
                car_speed_mps: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                direct_gear: Some(0), // Reverse at standstill without clutch!
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(pt_cb.target_gear, 1, "A2-O3-2: Reverse at standstill without clutch must be rejected");
        assert_eq!(dmg_cb.gearbox_health, 1.0, "A2-O3-2: rejected Synchro Reverse inflicts zero wear");
        // Low-speed rev-match below 300 RPM (expected=200 RPM, engine=200 RPM) commits in Dogbox!
        let mut pt_lo = PowertrainState::new(&cfg);
        pt_lo.clutch_bite_mode = ClutchBiteMode::Dogbox;
        pt_lo.current_gear = 1;
        pt_lo.target_gear = 1;
        let w_200 = (200.0 * RAD_PER_SEC_PER_RPM) / cfg.drive.total_ratio(2);
        pt_lo.engine_omega = 200.0 * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(
            &cfg,
            &mut pt_lo,
            &mut dmg_cb,
            PowertrainStepInput {
                wheel_omega: [w_200; 4],
                car_speed_mps: 0.4,
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                direct_gear: Some(2),
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            pt_lo.target_gear, 2,
            "A2-O3-2: Dogbox rev-match at 200 RPM (< 300) must commit with no synthetic 300 RPM floor"
        );

        // L3: DamageDifficulty::Off (`drive_scale() == 0.0`) inflicts 0 gear-crunch wear,
        //     and `starter_intact == false` blocks cranking even if `starter_health == 1.0`.
        let mut dmg_off = VehicleDamageState {
            damage_difficulty: 0, // Off
            ..Default::default()
        };
        let mut seed = 1u32;
        let _ = apply_gear_crunch_wear(&cfg, &mut dmg_off, 4, 250.0, 1.0, &mut seed);
        assert_eq!(
            dmg_off.gear_health[4], 1.0,
            "L3: DamageDifficulty::Off (drive_scale=0.0) must inflict zero gear-crunch wear"
        );

        let mut pt_st = PowertrainState::new(&cfg);
        pt_st.engine_omega = 0.0;
        pt_st.starter_hold_s = 1.0;
        let mut dmg_st = VehicleDamageState {
            starter_intact: false,
            starter_health: 1.0,
            ..Default::default()
        };
        let _ = step_powertrain(
            &cfg,
            &mut pt_st,
            &mut dmg_st,
            PowertrainStepInput {
                ignition_starter: true,
                dt,
                ..Default::default()
            },
        );
        assert!(
            !pt_st.starter_active,
            "L3 (0x00506cd8): starter_intact=false must block cranking even when starter_health=1.0"
        );
    }

    #[test]
    fn residual_gear_torque_overload_popout_0x00509120() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "GearPopTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();

        // 1. Pristine gearbox (`oil = 1.0`, `gear_hp = 1.0`, `torque = 500 N·m`): stays in gear.
        let mut st = PowertrainState::new(&cfg);
        st.current_gear = 2;
        st.gear_engaged = true;
        let dmg_pristine = VehicleDamageState {
            damage_difficulty: crate::damage_graph::DamageDifficulty::Realistic as u8,
            ..Default::default()
        };
        assert!(!check_gear_torque_overload_popout(&cfg, &mut st, &dmg_pristine, 500.0));
        assert_eq!(st.current_gear, 2);
        assert!(!st.gear_popped_out);

        // 2. Worn gearbox (`oil = 0.2`, `gear_hp = 0.2` => max_limit = 400 N·m, min_limit = -320 N·m)
        //    under Realistic disengages without overwriting `current_gear` (`0x00509120`).
        let mut dmg_worn = dmg_pristine;
        dmg_worn.gearbox_oil_health = 0.2;
        dmg_worn.gear_health[2] = 0.2;
        assert!(check_gear_torque_overload_popout(&cfg, &mut st, &dmg_worn, 450.0));
        assert_eq!(st.current_gear, 2);
        assert!(!st.gear_engaged);
        assert!(st.gear_popped_out);
        assert!(st.last_shift_crunched);
        assert_eq!(st.last_crunch_amplitude, 0.0);

        // 3. Same worn gearbox under Safe/Reduced does NOT pop out (`0x80000` Realistic gate).
        for diff in [
            crate::damage_graph::DamageDifficulty::Off,
            crate::damage_graph::DamageDifficulty::Safe,
            crate::damage_graph::DamageDifficulty::Reduced,
        ] {
            let mut st_safe = PowertrainState::new(&cfg);
            st_safe.current_gear = 2;
            st_safe.gear_engaged = true;
            let mut dmg_safe = dmg_worn;
            dmg_safe.damage_difficulty = diff as u8;
            assert!(!check_gear_torque_overload_popout(&cfg, &mut st_safe, &dmg_safe, 450.0));
            assert_eq!(st_safe.current_gear, 2);
            assert!(!st_safe.gear_popped_out);
        }

        // 4. Negative engine-braking overload (`-350 < -320 N·m`) also pops disengaged.
        let mut st_neg = PowertrainState::new(&cfg);
        st_neg.current_gear = 2;
        st_neg.gear_engaged = true;
        assert!(check_gear_torque_overload_popout(&cfg, &mut st_neg, &dmg_worn, -350.0));
        assert_eq!(st_neg.current_gear, 2);
        assert!(!st_neg.gear_engaged);
        assert!(st_neg.gear_popped_out);
    }

    #[test]
    fn outer_r1_a2_turbo_hosing_stalled_crank_auto_clutch_and_stall_timer() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "OuterR1A2Test".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.engine.is_turbo = true;
        cfg.engine.turbo.hosing_damage_loss_coeff = 0.25;

        // A2-O1-1: `step_turbocharger` reads `turbo_hosing_damage`, NOT `turbo_damage`.
        let mut st_hosing = PowertrainState::new(&cfg);
        let mut st_turbo_only = PowertrainState::new(&cfg);
        st_hosing.intake_chamber.pressure = 220_000.0;
        st_hosing.intake_chamber.mass = 0.015;
        st_hosing.intake_manifold_pressure_pa = 220_000.0;
        st_turbo_only.intake_chamber.pressure = 220_000.0;
        st_turbo_only.intake_chamber.mass = 0.015;
        st_turbo_only.intake_manifold_pressure_pa = 220_000.0;
        let dmg_hosing = VehicleDamageState {
            turbo_hosing_damage: 1.0,
            turbo_damage: 0.0,
            ..VehicleDamageState::default()
        };
        let dmg_turbo_only = VehicleDamageState {
            turbo_hosing_damage: 0.0,
            turbo_damage: 1.0,
            ..VehicleDamageState::default()
        };
        let _ = step_turbocharger(&cfg, &mut st_hosing, &dmg_hosing, 101_325.0, 1.0 / 300.0);
        let _ = step_turbocharger(&cfg, &mut st_turbo_only, &dmg_turbo_only, 101_325.0, 1.0 / 300.0);
        assert!(
            st_hosing.intake_chamber.mass < st_turbo_only.intake_chamber.mass - 1e-6,
            "turbo_hosing_damage=1.0 must bleed intake chamber mass while turbo_damage=1.0 alone must not"
        );
        // Also verify `DamageCallbackKind::TurboHosing` writes `turbo_hosing_damage` without overwriting `turbo_damage`.
        let mut dmg_cb = VehicleDamageState::default();
        let mut detached = Vec::new();
        crate::damage_graph::execute_damage_callback(
            &mut dmg_cb,
            crate::damage_graph::DamageCallbackKind::TurboHosing,
            2.0,
            1.0,
            0.7,
            0,
            &mut detached,
        );
        assert!((dmg_cb.turbo_hosing_damage - 0.7).abs() < 1e-6);
        assert_eq!(dmg_cb.turbo_damage, 0.0);

        // A2-O1-3: Stalled cranking must NOT apply `oil_friction_drag_nm` (`NGP!0x1004bcbc -> 0x1004be28`).
        // Keep `oil_level >= 0.15` so `engine_alive` stays true while `oil_friction_drag_nm` is very large
        // on the overheated/low-oil engine (`engine_temp_k = 540 K`, `oil_level = 0.15`).
        let mut st_high_oil_drag = PowertrainState::new(&cfg);
        let mut st_zero_oil_drag = PowertrainState::new(&cfg);
        st_high_oil_drag.stalled = true;
        st_zero_oil_drag.stalled = true;
        st_high_oil_drag.starter_hold_s = 0.6;
        st_zero_oil_drag.starter_hold_s = 0.6;
        st_high_oil_drag.engine_omega = 20.0;
        st_zero_oil_drag.engine_omega = 20.0;
        st_high_oil_drag.engine_temp_k = 540.0;
        st_zero_oil_drag.engine_temp_k = 365.0;
        let mut dmg_high_drag = VehicleDamageState {
            oil_level: 0.15,
            ..VehicleDamageState::default()
        };
        let mut dmg_zero_drag = VehicleDamageState {
            oil_level: 1.0,
            ..VehicleDamageState::default()
        };
        let crank_in = PowertrainStepInput {
            clutch: 1.0,
            ignition_starter: true,
            dt: 1.0 / 300.0,
            ..PowertrainStepInput::default()
        };
        let _ = step_powertrain(&cfg, &mut st_high_oil_drag, &mut dmg_high_drag, crank_in);
        let _ = step_powertrain(&cfg, &mut st_zero_oil_drag, &mut dmg_zero_drag, crank_in);
        assert!(
            dmg_high_drag.engine_alive && dmg_zero_drag.engine_alive,
            "both stalled engines must remain alive for A2-O1-3 test"
        );
        assert!(
            (st_high_oil_drag.engine_omega - st_zero_oil_drag.engine_omega).abs() < 1e-4,
            "stalled cranking must ignore oil_friction_drag_nm (high_drag={} vs zero_drag={})",
            st_high_oil_drag.engine_omega,
            st_zero_oil_drag.engine_omega
        );

        // A2-O1-4: Retail auto-clutch (`RBR!0x005375b0` + `NGP!0x1004ae12`) uses `[0.85, 0.95] * idle_omega`
        // only (NGP) / `[200, 275]` rad/s (vanilla) — no non-retail launch-slip ramp and no coast/brake depression.
        cfg.engine.is_ngp_engine = true;
        let mut st_ac = PowertrainState::new(&cfg);
        st_ac.current_gear = 2;
        st_ac.target_gear = 2;
        st_ac.gear_engaged = true;
        st_ac.auto_clutch_pedal = 0.0;
        st_ac.engine_omega = 2000.0 * RAD_PER_SEC_PER_RPM;
        let mut dmg_ac = VehicleDamageState::default();
        let _ = step_powertrain(
            &cfg,
            &mut st_ac,
            &mut dmg_ac,
            PowertrainStepInput {
                throttle: 0.8,
                brake: 0.0,
                auto_clutch: true,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            st_ac.auto_clutch_pedal, 0.0,
            "auto-clutch must stay fully engaged (0.0) above 0.95 * idle_omega even under throttle at 0 m/s"
        );
        st_ac.engine_omega = 2000.0 * RAD_PER_SEC_PER_RPM;
        let _ = step_powertrain(
            &cfg,
            &mut st_ac,
            &mut dmg_ac,
            PowertrainStepInput {
                throttle: 0.0,
                brake: 0.8,
                auto_clutch: true,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            st_ac.auto_clutch_pedal, 0.0,
            "auto-clutch must NOT force clutch depression during coast/braking above 0.95 * idle_omega"
        );
        let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
        st_ac.engine_omega = 0.90 * idle_omega;
        let _ = step_powertrain(
            &cfg,
            &mut st_ac,
            &mut dmg_ac,
            PowertrainStepInput {
                throttle: 0.0,
                brake: 0.0,
                auto_clutch: true,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_ac.auto_clutch_pedal > 0.35 && st_ac.auto_clutch_pedal < 0.70,
            "auto-clutch at 0.90 * idle_omega must linearly interpolate near 0.5, got {}",
            st_ac.auto_clutch_pedal
        );

        // A2-O1-5: Stall threshold scales with `dt` to match NGP's `107 / 720 = 0.148611 s`
        // (`45` steps at `1/300 s`), NOT `107` raw steps (`0.3567 s`).
        let mut st_stall = PowertrainState::new(&cfg);
        st_stall.current_gear = 1;
        st_stall.target_gear = 1;
        st_stall.gear_engaged = false;
        let mut dmg_stall = VehicleDamageState::default();
        for _ in 0..44 {
            st_stall.engine_omega = 10.0; // well below stall_rpm_threshold
            let _ = step_powertrain(
                &cfg,
                &mut st_stall,
                &mut dmg_stall,
                PowertrainStepInput {
                    clutch: 1.0,
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert!(
            !st_stall.stalled,
            "44 ticks at 1/300 s (~105.6/720 s) must not stall before 107/720 s"
        );
        st_stall.engine_omega = 10.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_stall,
            &mut dmg_stall,
            PowertrainStepInput {
                clutch: 1.0,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_stall.stalled,
            "45 ticks at 1/300 s (108/720 s >= 107/720 s) must trigger stall"
        );
    }

    #[test]
    fn full_game_outer_r5_a2_1_2_3_6_drivetrain_invariants() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "OuterR5A2Test".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.drive.drivetrain = DrivetrainType::Awd;
        cfg.drive.center_torque_split_rear = 0.70;

        // `A2-O5-1` (`NGP!0x100462ef`): AWD `shaft_omega` uses symmetric `0.5 * (front + rear)`
        // regardless of asymmetric `center_torque_split_rear = 0.70`.
        let mut st_awd = PowertrainState::new(&cfg);
        st_awd.current_gear = 2;
        st_awd.target_gear = 2;
        st_awd.gear_engaged = true;
        let ratio = cfg.drive.total_ratio(2);
        // Put engine at exact symmetric axle speed `(10 + 30) * 0.5 * ratio = 20 * ratio`.
        st_awd.engine_omega = 20.0 * ratio;
        let mut dmg_awd = VehicleDamageState::default();
        let out_awd = step_powertrain(
            &cfg,
            &mut st_awd,
            &mut dmg_awd,
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 0.0,
                wheel_omega: [10.0, 10.0, 30.0, 30.0],
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        // With `omega_slip == 0.0` (symmetric avg = 20), transmitted torque comes solely from engine
        // idle/braking torque; with the buggy `0.70`-weighted average (`24.0`), `omega_slip = -4*ratio`
        // pulls large negative clutch slip torque (< -150 Nm)!
        assert!(
            out_awd.transmitted_clutch_torque_nm.abs() < 80.0,
            "A2-O5-1: symmetric AWD shaft_omega must have ~0 slip, got T_clutch={:.2}",
            out_awd.transmitted_clutch_torque_nm
        );

        // `A2-O5-2` (`NGP!0x100473b0`): `clutch_engage = 0.005` (`clutch = 0.995`) must enter clutch
        // solver with non-zero transmitted torque instead of deadbanding to `0.0`.
        let mut st_cl = PowertrainState::new(&cfg);
        st_cl.current_gear = 2;
        st_cl.target_gear = 2;
        st_cl.gear_engaged = true;
        st_cl.engine_omega = 400.0;
        let mut dmg_cl = VehicleDamageState::default();
        let out_cl = step_powertrain(
            &cfg,
            &mut st_cl,
            &mut dmg_cl,
            PowertrainStepInput {
                throttle: 0.8,
                clutch: 0.995,
                wheel_omega: [0.0; 4],
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            out_cl.transmitted_clutch_torque_nm > 1.0,
            "A2-O5-2: clutch_engage=0.005 must transmit torque, got {}",
            out_cl.transmitted_clutch_torque_nm
        );

        // `A2-O6-1` & `R1-A2-2`: `transmitted_clutch_torque_nm` parity across Neutral,
        // `!gear_engaged`, clutch depressed, actual overload popout (`gear_health`), drive, and overrun.
        let run_clutch_regime = |gear: usize,
                                 engaged: bool,
                                 throttle: f32,
                                 clutch: f32,
                                 eng_omega: f32,
                                 wheel_omega: f32,
                                 car_speed_mps: f32,
                                 gear_health_slot: f32| {
            let mut st = PowertrainState::new(&cfg);
            st.current_gear = gear;
            st.target_gear = gear;
            st.gear_engaged = engaged;
            if gear_health_slot < 0.5 {
                st.gear_sync_dirty = false;
            }
            st.engine_omega = eng_omega;
            let mut dmg = VehicleDamageState::default();
            dmg.gear_health[gear] = gear_health_slot;
            let out = step_powertrain(
                &cfg,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    throttle,
                    clutch,
                    car_speed_mps,
                    wheel_omega: [wheel_omega; 4],
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
            (st, out)
        };
        assert_eq!(run_clutch_regime(1, true, 1.0, 0.0, 400.0, 0.0, 0.0, 1.0).1.transmitted_clutch_torque_nm, 0.0, "Neutral must transmit 0 Nm");
        assert_eq!(run_clutch_regime(2, false, 1.0, 0.0, 400.0, 0.0, 0.0, 1.0).1.transmitted_clutch_torque_nm, 0.0, "!gear_engaged must transmit 0 Nm");
        assert_eq!(run_clutch_regime(2, true, 1.0, 1.0, 400.0, 0.0, 0.0, 1.0).1.transmitted_clutch_torque_nm, 0.0, "full clutch depression must transmit 0 Nm");
        assert!(run_clutch_regime(2, true, 0.0, 0.0, 300.0, 45.0, 15.0, 1.0).1.transmitted_clutch_torque_nm < -10.0, "overrun (wheels driving slower engine) must transmit negative torque");
        let (st_pop, out_pop) = run_clutch_regime(2, true, 1.0, 0.0, 600.0, 0.0, 5.0, 0.001);
        assert!(
            st_pop.gear_popped_out,
            "R1-A2-2: degraded gear_health[2]=0.001 under full launch torque MUST trigger gear popout"
        );
        assert_eq!(
            out_pop.transmitted_clutch_torque_nm, 0.0,
            "A2-O6-1: popped-out gear must zero transmitted clutch torque"
        );
        assert_eq!(
            st_pop.clutch_slip_dir, 0,
            "R1-A2-1: popped-out gear must reset clutch_slip_dir to 0 (NGP.dll!0x100476cf)"
        );

        // `A2-O6-2` & `R1-A2-1` (`NGP.dll!0x100475be` vs `0x100476bf`, `RBR!0x0050961b` vs `0x005095ad`):
        // Neutral and `!gear_engaged` divide by `EngineInertia + GearBoxInertiaIn` (`0.1 + 0.1 = 0.2`),
        // whereas in-gear with clutch depressed OR slipping (`clutch = 0.9999`) divides by
        // `EngineInertia` (`0.1`) alone -> continuous 2.0x ratio with zero discontinuity at `clutch = 1.0`.
        let mut cfg_in = cfg.clone();
        cfg_in.engine.inertia = 0.1;
        cfg_in.drive.gearbox_inertia_in = 0.1;
        let step_omega_delta = |gear: usize, engaged: bool, clutch: f32| -> f32 {
            let mut st = PowertrainState::new(&cfg_in);
            st.current_gear = gear;
            st.target_gear = gear;
            st.gear_engaged = engaged;
            st.engine_omega = 300.0;
            let mut dmg = VehicleDamageState::default();
            let _ = step_powertrain(
                &cfg_in,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    throttle: 1.0,
                    clutch,
                    wheel_omega: [0.0; 4],
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
            st.engine_omega - 300.0
        };
        let d_clutch_open = step_omega_delta(2, true, 1.0); // in-gear clutch open -> / 0.1
        let d_clutch_slip = step_omega_delta(2, true, 0.9999); // in-gear slipping clutch -> / 0.1
        let d_neutral = step_omega_delta(1, true, 0.0); // Neutral -> / 0.2
        let d_midshift = step_omega_delta(2, false, 0.0); // !gear_engaged -> / 0.2
        assert!(
            d_neutral > 0.1 && (d_clutch_open / d_neutral - 2.0).abs() < 1e-4,
            "A2-O6-2: in-gear clutch-open ({d_clutch_open:.5}) must be 2.0x Neutral ({d_neutral:.5})"
        );
        assert!(
            (d_clutch_slip / d_clutch_open - 1.0).abs() < 0.02,
            "R1-A2-1: slipping engaged clutch ({d_clutch_slip:.5}) must stay continuous with open clutch ({d_clutch_open:.5}) using i_eng"
        );
        assert!(
            (d_midshift - d_neutral).abs() < 1e-5,
            "A2-O6-2: !gear_engaged ({d_midshift:.5}) must match Neutral inertia ({d_neutral:.5})"
        );
        // `R2-A2-1`: verify popout tick uses `i_eng_total` (matching Neutral), zero-capacity worn
        // clutch (`clutch_health == 0.0`) uses `i_eng`, overrun slip uses `i_eng`, and low-torque
        // `(clutch_capacity, clutch_capacity + 1.0]` continuity uses `i_eng` (no `±1.0 Nm` deadband).
        {
            // (a) Popout tick inertia matches Neutral (`i_eng_total`):
            let mut st_p = PowertrainState::new(&cfg_in);
            st_p.current_gear = 2;
            st_p.target_gear = 2;
            st_p.gear_engaged = true;
            st_p.gear_sync_dirty = false;
            st_p.engine_omega = 300.0;
            let mut dmg_p = VehicleDamageState::default();
            dmg_p.gear_health[2] = 0.001;
            let _ = step_powertrain(
                &cfg_in,
                &mut st_p,
                &mut dmg_p,
                PowertrainStepInput {
                    throttle: 1.0,
                    clutch: 0.0,
                    wheel_omega: [0.0; 4],
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
            assert!(st_p.gear_popped_out);
            let d_pop_tick = st_p.engine_omega - 300.0;
            assert!(
                (d_pop_tick - d_neutral).abs() < 1e-5,
                "R2-A2-1: popout tick ({d_pop_tick:.5}) must divide by i_eng_total matching Neutral ({d_neutral:.5})"
            );

            // (b) Worn zero-capacity clutch (`clutch_health == 0.0`) with pedal released uses `i_eng`
            //     even when `t_req == 0.0` (`clutch_slip_dir == 0`), genuinely discriminating
            //     `|| clutch_capacity <= 0.0` (`R3-A2-1`).
            let mut cfg_z = cfg_in.clone();
            cfg_z.mass = 0.0;
            cfg_z.drive.gearbox_inertia_out = 0.0;
            for w in &mut cfg_z.wheels {
                w.spin_inertia = 0.0;
            }
            let ratio_z = cfg_z.drive.total_ratio(2);
            let mut st_w = PowertrainState::new(&cfg_z);
            st_w.current_gear = 2;
            st_w.target_gear = 2;
            st_w.gear_engaged = true;
            st_w.engine_omega = 300.0;
            let mut dmg_w = VehicleDamageState {
                clutch_health: 0.0,
                ..VehicleDamageState::default()
            };
            let _ = step_powertrain(
                &cfg_z,
                &mut st_w,
                &mut dmg_w,
                PowertrainStepInput {
                    throttle: 1.0,
                    clutch: 0.0,
                    wheel_omega: [300.0 / ratio_z; 4],
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
            // Exact `NGP.dll!0x1004741b..0x100475be` (`A2-O7-2`): with `clutch_health == 0.0`
            // (`clutch_capacity == 0.0`), positive `engine_torque_nm` exceeds `0.0`, latches
            // `clutch_slip_dir = 1`, and integrates `engine_omega` against `i_eng` alone.
            assert_eq!(
                st_w.clutch_slip_dir, 1,
                "A2-O7-2: zero-capacity worn clutch under positive torque must latch clutch_slip_dir==1"
            );
            let d_worn = st_w.engine_omega - 300.0;
            assert!(
                (d_worn - d_clutch_open).abs() < 1e-5,
                "A2-O7-2 / R2-A2-1: zero-capacity worn clutch ({d_worn:.5}) must divide by i_eng matching clutch-open ({d_clutch_open:.5})"
            );

            // (c) Overrun slip (`t_req < -clutch_capacity`) uses `i_eng` with `clutch_slip_dir == -1`:
            let ratio_1 = cfg_in.drive.total_ratio(2);
            let wheel_ov = 45.0; // shaft_omega >> 300 rad/s -> strong overrun slip
            let step_ov = |clutch: f32| {
                let mut st = PowertrainState::new(&cfg_in);
                st.current_gear = 2;
                st.target_gear = 2;
                st.gear_engaged = true;
                st.engine_omega = 300.0;
                let mut dmg = VehicleDamageState::default();
                let _ = step_powertrain(
                    &cfg_in,
                    &mut st,
                    &mut dmg,
                    PowertrainStepInput {
                        throttle: 0.0,
                        clutch,
                        car_speed_mps: 15.0,
                        wheel_omega: [wheel_ov; 4],
                        dt: 1.0 / 300.0,
                        ..PowertrainStepInput::default()
                    },
                );
                (st.engine_omega - 300.0, st.clutch_slip_dir)
            };
            let (d_ov_open, _) = step_ov(1.0);
            let (d_ov_slip, ov_dir) = step_ov(0.9999);
            assert_eq!(ov_dir, -1, "R2-A2-1: overrun slip must set clutch_slip_dir = -1");
            assert!(
                d_ov_open < -0.01 && (d_ov_slip / d_ov_open - 1.0).abs() < 0.05,
                "R2-A2-1: overrun slipping clutch ({d_ov_slip:.5}) must stay continuous with clutch-open ({d_ov_open:.5}) using i_eng"
            );

            // (d) Low-torque symmetric `(clutch_capacity, clutch_capacity + 1.0]` AND
            //     `[-clutch_capacity - 1.0, -clutch_capacity)` continuity (`R2-A2-1`, `R3-A2-2`):
            // Bisect `throttle` in `[0.0, 1.0]` at matched shaft speed (`omega_slip == 0`) for both
            // `+0.60 Nm` (drive) and `-0.60 Nm` (overrun) while `clutch = 0.9999` gives
            // `clutch_capacity <= 0.25 Nm`.
            let shaft_matched = 300.0 / ratio_1;
            let eval_open_torque = |th: f32| -> (f32, f32) {
                let mut st_hi = PowertrainState::new(&cfg_in);
                st_hi.current_gear = 2;
                st_hi.target_gear = 2;
                st_hi.gear_engaged = true;
                st_hi.engine_omega = 300.0;
                let mut dmg_hi = VehicleDamageState::default();
                let out_open = step_powertrain(
                    &cfg_in,
                    &mut st_hi,
                    &mut dmg_hi,
                    PowertrainStepInput {
                        throttle: th,
                        clutch: 1.0,
                        wheel_omega: [shaft_matched; 4],
                        dt: 1.0 / 300.0,
                        ..PowertrainStepInput::default()
                    },
                );
                (out_open.engine_torque_nm, st_hi.engine_omega - 300.0)
            };
            for (target_t, expected_dir, label) in [
                (0.60f32, 1i8, "positive drive"),
                (-0.60f32, -1i8, "negative overrun"),
            ] {
                let (mut lo_th, mut hi_th) = (0.0f32, 1.0f32);
                for _ in 0..28 {
                    let mid = 0.5 * (lo_th + hi_th);
                    if eval_open_torque(mid).0 < target_t {
                        lo_th = mid;
                    } else {
                        hi_th = mid;
                    }
                }
                let th_mid = 0.5 * (lo_th + hi_th);
                let (eng_t, d_open_lo) = eval_open_torque(th_mid);
                assert!(
                    (eng_t - target_t).abs() < 0.15,
                    "R2-A2-1 / R3-A2-2 setup ({label}): bisected eng_t must land near {target_t:.2} Nm, got {eng_t:.4}"
                );
                let mut st_sl = PowertrainState::new(&cfg_in);
                st_sl.current_gear = 2;
                st_sl.target_gear = 2;
                st_sl.gear_engaged = true;
                st_sl.engine_omega = 300.0;
                let mut dmg_sl = VehicleDamageState::default();
                let out_sl = step_powertrain(
                    &cfg_in,
                    &mut st_sl,
                    &mut dmg_sl,
                    PowertrainStepInput {
                        throttle: th_mid,
                        clutch: 0.9999,
                        wheel_omega: [shaft_matched; 4],
                        dt: 1.0 / 300.0,
                        ..PowertrainStepInput::default()
                    },
                );
                let d_sl_lo = st_sl.engine_omega - 300.0;
                let expected_d_i_eng =
                    (eng_t - out_sl.transmitted_clutch_torque_nm) / 0.1 * (1.0 / 300.0);
                assert_eq!(
                    st_sl.clutch_slip_dir, expected_dir,
                    "R2-A2-1 / R3-A2-2 ({label}): eng_t={eng_t:.3} exceeding ±clutch_cap must set clutch_slip_dir={expected_dir}"
                );
                assert!(
                    (d_sl_lo - expected_d_i_eng).abs() < 1e-4
                        && d_open_lo * (expected_dir as f32) > 0.0,
                    "R2-A2-1 / R3-A2-2 ({label}): low-torque slip (eng_t={eng_t:.3}) must divide by i_eng ({expected_d_i_eng:.5}), got {d_sl_lo:.5}"
                );
            }
        }

        // `A2-O5-3` (`RBR!0x005375b0`): auto_clutch must update `auto_clutch_pedal` even in Neutral:
        // (a) Neutral revving above `base_hi` must slew `auto_clutch_pedal` down from `1.0`;
        // (b) Neutral -> 1st (`target_gear = 2`) must raise `auto_clutch_pedal` to `1.0`.
        let mut st_ac = PowertrainState::new(&cfg);
        st_ac.current_gear = 1;
        st_ac.target_gear = 1;
        st_ac.gear_engaged = true;
        st_ac.auto_clutch_pedal = 1.0;
        st_ac.engine_omega = 400.0;
        let mut dmg_ac = VehicleDamageState::default();
        let _ = step_powertrain(
            &cfg,
            &mut st_ac,
            &mut dmg_ac,
            PowertrainStepInput {
                auto_clutch: true,
                dt: 0.1,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_ac.auto_clutch_pedal < 0.95,
            "A2-O5-3: Neutral high-RPM must slew auto_clutch_pedal down, got {}",
            st_ac.auto_clutch_pedal
        );
        st_ac.target_gear = 2;
        let _ = step_powertrain(
            &cfg,
            &mut st_ac,
            &mut dmg_ac,
            PowertrainStepInput {
                auto_clutch: true,
                dt: 0.01,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            (st_ac.auto_clutch_pedal - 1.0).abs() < 1e-5,
            "A2-O5-3: Neutral -> 1st must set auto_clutch_pedal = 1.0, got {}",
            st_ac.auto_clutch_pedal
        );

        // `A2-O5-6` / `R1-A2-1`: Alive unloaded NGP engine (`engine_type_ngp = 2`, `oil_level = 0.20 >= 0.101`,
        // `damage.engine_alive == true`) under severe oil-starvation friction in Neutral must drop below
        // `stall_omega = 0.5 * idle_omega` and genuinely stall (not pin at `idle_omega * 0.5` as pre-599a975
        // did while `engine_alive && !stalled`), over-rev above `1.12 * rev_limit` must not be clamped,
        // and non-NGP (`engine_type_ngp & 2 == 0`) uses `stall_omega = 40.0 rad/s`.
        let mut cfg_ngp = cfg.clone();
        cfg_ngp.engine.engine_type_ngp = 2;
        cfg_ngp.engine.is_ngp_engine = true;
        cfg_ngp.engine.idle_rpm = 1200.0;
        let idle_omega_ngp = cfg_ngp.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
        let mut st_un = PowertrainState::new(&cfg_ngp);
        st_un.current_gear = 1;
        st_un.target_gear = 1;
        st_un.engine_omega = idle_omega_ngp * 0.55;
        st_un.omega_smooth = st_un.engine_omega;
        let mut dmg_un = VehicleDamageState {
            oil_level: 0.20, // >= 0.101 so `damage.engine_alive` stays `true`!
            oil_pump_health: 0.12, // triggers severe oil-starvation drag while staying >= 0.10
            cylinder_damage: [0.8, 0.8, 0.0, 0.0], // 2 dead cyls (< 3) so `engine_alive` stays true
            ..VehicleDamageState::default()
        };
        for _ in 0..300 {
            let _ = step_powertrain(
                &cfg_ngp,
                &mut st_un,
                &mut dmg_un,
                PowertrainStepInput {
                    throttle: 0.0,
                    clutch: 1.0,
                    dt: 1.0 / 300.0,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert!(
            dmg_un.engine_alive,
            "R1-A2-1: test precondition violated — engine_alive must remain true (oil_level={:.3})",
            dmg_un.oil_level
        );
        assert!(
            st_un.stalled && st_un.engine_omega < idle_omega_ngp * 0.5,
            "A2-O5-6/R1-A2-1: alive Neutral starved NGP engine must drop below 0.5*idle_omega and stall (stalled={}, omega={:.2}, half_idle={:.2})",
            st_un.stalled,
            st_un.engine_omega,
            idle_omega_ngp * 0.5
        );
        // Mechanical over-rev above `rev_limit * 1.12` must NOT be clipped by artificial `1.08`/`1.12` clamps:
        let rev_lim_omega = cfg_ngp.engine.rpm_limit * RAD_PER_SEC_PER_RPM;
        let mut st_or_dis = PowertrainState::new(&cfg_ngp);
        st_or_dis.current_gear = 1;
        st_or_dis.target_gear = 1;
        st_or_dis.engine_omega = rev_lim_omega * 1.25;
        st_or_dis.omega_smooth = st_or_dis.engine_omega;
        let mut dmg_or = VehicleDamageState::default();
        let _ = step_powertrain(
            &cfg_ngp,
            &mut st_or_dis,
            &mut dmg_or,
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 1.0,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_or_dis.engine_omega > rev_lim_omega * 1.15,
            "R1-A2-1: disengaged mechanical over-rev must not be clipped to 1.08*rev_limit (omega={:.2}, limit*1.15={:.2})",
            st_or_dis.engine_omega,
            rev_lim_omega * 1.15
        );
        let mut st_or_eng = PowertrainState::new(&cfg_ngp);
        st_or_eng.current_gear = 2;
        st_or_eng.target_gear = 2;
        st_or_eng.gear_engaged = true;
        st_or_eng.engine_omega = rev_lim_omega * 1.25;
        st_or_eng.omega_smooth = st_or_eng.engine_omega;
        let ratio_1 = cfg_ngp.drive.gear_ratios[2].abs() * cfg_ngp.drive.final_drive_ratio;
        let w_fast = st_or_eng.engine_omega / ratio_1;
        let _ = step_powertrain(
            &cfg_ngp,
            &mut st_or_eng,
            &mut dmg_or,
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 0.0,
                wheel_omega: [w_fast; 4],
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_or_eng.engine_omega > rev_lim_omega * 1.15,
            "R1-A2-1: engaged mechanical over-rev must not be clipped to 1.12*rev_limit (omega={:.2}, limit*1.15={:.2})",
            st_or_eng.engine_omega,
            rev_lim_omega * 1.15
        );
        // Non-NGP (`engine_type_ngp = 0`, `idle_rpm = 1200 -> 0.5*idle = 62.8 > 40.0`): at `omega = 50.0`,
        // `low_rpm_steps` must stay `0` because `50.0 >= 40.0`.
        let mut cfg_van = cfg.clone();
        cfg_van.engine.engine_type_ngp = 0;
        cfg_van.engine.idle_rpm = 1200.0;
        let mut st_van = PowertrainState::new(&cfg_van);
        st_van.engine_omega = 50.0;
        let mut dmg_van = VehicleDamageState::default();
        let _ = step_powertrain(
            &cfg_van,
            &mut st_van,
            &mut dmg_van,
            PowertrainStepInput {
                clutch: 1.0,
                dt: 1.0 / 300.0,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            st_van.low_rpm_steps, 0,
            "A2-O5-6: non-NGP engine at 50 rad/s (>= 40.0) must not count stall steps"
        );
    }

    #[test]
    fn full_game_outer_r7_a2_2_3_6_clutch_latch_nan_and_reverse() {
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "R7ClutchTest".into(),
            crate::surface::StageSurface::Tarmac,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        cfg.engine.is_ngp_engine = true;
        cfg.engine.max_torque_nm = 300.0;
        cfg.engine.inertia = 0.25;
        cfg.drive.gearbox_inertia_in = 0.05;
        let ratio = cfg.drive.total_ratio(2);
        let dt = 1.0 / 300.0;

        // 1. A2-O7-2: Stateful latching (`clutch_slip_dir`), slip integration with `i_eng` alone,
        //    and exact `engine_omega = shaft_omega` snap when `omega_slip` crosses zero.
        let mut st = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        st.current_gear = 2;
        st.target_gear = 2;
        st.gear_engaged = true;
        st.gear_sync_dirty = true;
        st.engine_omega = 350.0;
        let wheel_w = 200.0 / ratio;
        let out1 = step_powertrain(
            &cfg,
            &mut st,
            &mut dmg,
            PowertrainStepInput {
                wheel_omega: [wheel_w; 4],
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(st.clutch_slip_dir, 1, "A2-O7-2: sync mismatch must latch clutch_slip_dir = +1");
        assert!(
            dmg.gear_health[2] < 1.0,
            "R1-A2-3: sync_dirty clutch mismatch must charge RBR!0x00509210 gear wear (got {})",
            dmg.gear_health[2]
        );
        assert!(
            (out1.transmitted_clutch_torque_nm - 900.0).abs() < 1.0,
            "A2-O7-2: latched slip must deliver exact +clutch_capacity (900 Nm), got {}",
            out1.transmitted_clutch_torque_nm
        );
        let fd_dg = cfg.drive.final_drive_ratio * cfg.drive.drop_gear_ratio;
        let expected_locked_refl = (cfg.drive.gearbox_inertia_out
            + (cfg.engine.inertia + cfg.drive.gearbox_inertia_in) * (ratio / fd_dg).powi(2))
            * fd_dg
            * fd_dg;
        let mut locked = false;
        for _ in 0..40 {
            let out_k = step_powertrain(
                &cfg,
                &mut st,
                &mut dmg,
                PowertrainStepInput {
                    wheel_omega: [wheel_w; 4],
                    throttle: 0.0,
                    clutch: 0.0,
                    auto_clutch: false,
                    dt,
                    ..PowertrainStepInput::default()
                },
            );
            if st.clutch_slip_dir == 0 {
                assert!(
                    (st.engine_omega - 200.0).abs() < 1e-4,
                    "A2-O7-2: zero-crossing re-lock must snap engine_omega == shaft_omega (got {})",
                    st.engine_omega
                );
                let sum_refl: f32 = out_k.wheel_reflected_inertia.iter().sum();
                assert!(
                    (sum_refl - expected_locked_refl).abs() < 0.2,
                    "R1-A2-3: slip-to-lock zero-crossing tick must immediately couple i_eng_total ({expected_locked_refl}), got {sum_refl}"
                );
                locked = true;
                break;
            }
        }
        assert!(locked, "A2-O7-2: clutch must re-lock on omega_slip zero crossing");

        // `R1-A2-3` part 2: locked negative `shaft_omega` stores raw negative `shaft_omega` without `.max(0.0)`.
        let mut st_neg = PowertrainState::new(&cfg);
        let mut dmg_neg = VehicleDamageState::default();
        st_neg.current_gear = 2;
        st_neg.target_gear = 2;
        st_neg.gear_engaged = true;
        st_neg.clutch_slip_dir = 0;
        st_neg.gear_sync_dirty = false;
        st_neg.engine_omega = -15.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_neg,
            &mut dmg_neg,
            PowertrainStepInput {
                wheel_omega: [-15.0 / ratio; 4],
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            (st_neg.engine_omega - (-15.0)).abs() < 1e-3,
            "R1-A2-3: locked negative shaft_omega must not clamp engine_omega to 0.0 (got {})",
            st_neg.engine_omega
        );

        // `R2-A2-1`: slipping negative `engine_omega` (`clutch_slip_dir = -1`, `engine_omega < shaft_omega < 0`)
        // must preserve continuous negative `omega_next` (no `.max(0.0)` jump to `0.0` on `:5252`).
        let mut st_neg_slip = PowertrainState::new(&cfg);
        let mut dmg_neg_slip = VehicleDamageState::default();
        st_neg_slip.current_gear = 2;
        st_neg_slip.target_gear = 2;
        st_neg_slip.gear_engaged = true;
        st_neg_slip.clutch_slip_dir = -1;
        st_neg_slip.gear_sync_dirty = false;
        st_neg_slip.engine_omega = -40.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_neg_slip,
            &mut dmg_neg_slip,
            PowertrainStepInput {
                wheel_omega: [-5.0 / ratio; 4], // shaft_omega = -5.0 > engine_omega = -40.0
                throttle: 0.0,
                clutch: 0.9, // low clutch torque -> stays slipping below -5.0
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_neg_slip.clutch_slip_dir == -1 && st_neg_slip.engine_omega < -20.0,
            "R2-A2-1: negative-omega slip must remain negative without clamping to 0.0 (dir={}, omega={})",
            st_neg_slip.clutch_slip_dir,
            st_neg_slip.engine_omega
        );

        // `R3-A2-2`: Discriminate ALL remaining `R2-A2-1` branches (`:5224` popped_out, `:5283-5290`
        // Neutral/open-clutch negative preservation + `:5287` in-gear open-clutch sign-crossing zero clamp).
        // (a) `popped_out` (`:5224`) preserves negative `engine_omega` with no `.max(0.0)`.
        let mut st_pop = PowertrainState::new(&cfg);
        let mut dmg_pop = VehicleDamageState {
            damage_difficulty: crate::damage_graph::DamageDifficulty::Realistic as u8,
            ..VehicleDamageState::default()
        };
        dmg_pop.gear_health[2] = 0.001; // force torque-overload popout at low torque
        st_pop.current_gear = 2;
        st_pop.target_gear = 2;
        st_pop.gear_engaged = true;
        st_pop.clutch_slip_dir = 0;
        st_pop.gear_sync_dirty = false;
        st_pop.engine_omega = -15.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_pop,
            &mut dmg_pop,
            PowertrainStepInput {
                wheel_omega: [-15.0 / ratio; 4],
                throttle: 1.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_pop.gear_popped_out && st_pop.engine_omega < -10.0,
            "R3-A2-2(a): popped_out (:5224) must preserve negative engine_omega (pop={}, omega={})",
            st_pop.gear_popped_out,
            st_pop.engine_omega
        );
        // (b) Neutral (`!in_gear_connected`, `:5286`) preserves negative `engine_omega` AND allows raw
        //     `0+ -> 0-` crossing without zero-clamp (`NGP!0x100476bf..0x100476f7`).
        let mut st_neu_neg = PowertrainState::new(&cfg);
        st_neu_neg.current_gear = 1;
        st_neu_neg.target_gear = 1;
        st_neu_neg.engine_omega = -15.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_neu_neg,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_neu_neg.engine_omega < -10.0,
            "R3-A2-2(b1): Neutral (:5286) must preserve negative engine_omega (got {})",
            st_neu_neg.engine_omega
        );
        let mut st_neu_cross = PowertrainState::new(&cfg);
        st_neu_cross.current_gear = 1;
        st_neu_cross.target_gear = 1;
        st_neu_cross.stalled = true;
        st_neu_cross.engine_omega = 0.01;
        let _ = step_powertrain(
            &cfg,
            &mut st_neu_cross,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_neu_cross.engine_omega < 0.0,
            "R3-A2-2(b2): Neutral stalled drag (:5286) integrates raw omega+alpha*dt < 0 (got {})",
            st_neu_cross.engine_omega
        );
        // (c) In-gear open clutch (`in_gear_connected && clutch = 1.0`, `:5287`) preserves negative
        //     `engine_omega` while clamping `0+ -> 0-` reversal to exact `0.0` (`NGP!0x10047633`).
        let mut st_open_neg = PowertrainState::new(&cfg);
        st_open_neg.current_gear = 2;
        st_open_neg.target_gear = 2;
        st_open_neg.gear_engaged = true;
        st_open_neg.engine_omega = -15.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_open_neg,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [0.0; 4],
                throttle: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(
            st_open_neg.engine_omega < -10.0,
            "R3-A2-2(c1): in-gear open clutch must preserve negative engine_omega (got {})",
            st_open_neg.engine_omega
        );
        let mut st_open_cross = PowertrainState::new(&cfg);
        st_open_cross.current_gear = 2;
        st_open_cross.target_gear = 2;
        st_open_cross.gear_engaged = true;
        st_open_cross.stalled = true;
        st_open_cross.engine_omega = 0.01;
        let _ = step_powertrain(
            &cfg,
            &mut st_open_cross,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                wheel_omega: [0.0; 4],
                throttle: 0.0,
                clutch: 1.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(
            st_open_cross.engine_omega, 0.0,
            "R3-A2-2(c2): in-gear open clutch (:5287) must clamp 0+ -> 0- reversal to exact 0.0"
        );

        // `R2-A2-2`: slip-to-lock zero-crossing (`:5249`) on negative `shaft_omega` stores raw `-15.0`!
        let mut st_neg_lock = PowertrainState::new(&cfg);
        let mut dmg_neg_lock = VehicleDamageState::default();
        st_neg_lock.current_gear = 2;
        st_neg_lock.target_gear = 2;
        st_neg_lock.gear_engaged = true;
        st_neg_lock.clutch_slip_dir = 1;
        st_neg_lock.gear_sync_dirty = false;
        st_neg_lock.engine_omega = -14.5; // slightly above shaft_omega = -15.0 -> crosses on 1 tick
        let _ = step_powertrain(
            &cfg,
            &mut st_neg_lock,
            &mut dmg_neg_lock,
            PowertrainStepInput {
                wheel_omega: [-15.0 / ratio; 4],
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(st_neg_lock.clutch_slip_dir, 0);
        assert!(
            (st_neg_lock.engine_omega - (-15.0)).abs() < 1e-3,
            "R2-A2-2: slip-to-lock zero-crossing at negative shaft_omega must snap to -15.0 (got {})",
            st_neg_lock.engine_omega
        );

        // `R1-A2-4` & `R2-A2-4`: unclutched high-speed `select_gear(0)` shift completion into Reverse
        // crunches & wears `gear_health[0]` cleanly via `:4821` even when `clutch_slip_dir != 0`
        // (isolating `:4821` from `:5201-5214`!).
        let mut st_rev = PowertrainState::new(&cfg);
        let mut dmg_rev = VehicleDamageState::default();
        st_rev.current_gear = 1;
        st_rev.target_gear = 0;
        st_rev.gear_engaged = false;
        st_rev.clutch_slip_dir = 1; // bypass `:5201-5214` so `:4821` is solely tested!
        st_rev.shift_timer_s = 1.0; // complete shift on next step
        st_rev.engine_omega = 300.0;
        let _ = step_powertrain(
            &cfg,
            &mut st_rev,
            &mut dmg_rev,
            PowertrainStepInput {
                wheel_omega: [50.0; 4], // forward speed -> negative reverse target_shaft -> huge mismatch
                throttle: 0.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert_eq!(st_rev.current_gear, 0);
        assert!(
            st_rev.last_shift_crunched && dmg_rev.gear_health[0] < 1.0,
            "R1-A2-4 / R2-A2-4: unclutched shift completion (:4821) into Reverse (0) must crunch & wear gear_health[0] (crunch={}, health={})",
            st_rev.last_shift_crunched,
            dmg_rev.gear_health[0]
        );

        // 2. A2-O7-3: NaN `clutch_health` must sanitize to `0.0` without panicking.
        let mut st_nan = PowertrainState::new(&cfg);
        let mut dmg_nan = VehicleDamageState {
            clutch_health: f32::NAN,
            ..VehicleDamageState::default()
        };
        st_nan.current_gear = 2;
        st_nan.target_gear = 2;
        st_nan.gear_engaged = true;
        let out_nan = step_powertrain(
            &cfg,
            &mut st_nan,
            &mut dmg_nan,
            PowertrainStepInput {
                wheel_omega: [10.0; 4],
                throttle: 1.0,
                clutch: 0.0,
                auto_clutch: false,
                dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(out_nan.engine_omega.is_finite());
        assert_eq!(out_nan.transmitted_clutch_torque_nm, 0.0);
    }
}
