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
    /// Turbocharger damage / boost leak in `[0.0, 1.0]`.
    pub turbo_damage: f32,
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
    /// Per-wheel lateral axle impact damage in `[0.0, 1.0]` (`RBR!0x0053dd30`, `NGP!0x10187170`).
    pub wheel_axial_damage: [f32; 4],
    /// Per-wheel hub bending damage in `[-1.0, 1.0]` tilting wheel axis inclination (`RBR!0x0053ac50`, `0x0053ab00`).
    pub hub_damage: [f32; 4],
    /// Per-wheel 4-quadrant rim bend/collapse damage in `[0.0, 1.0]` (`RBR!0x005396e0`, `0x00539660`).
    pub rim_quadrant_damage: [[f32; 4]; 4],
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
}

impl Default for VehicleDamageState {
    fn default() -> Self {
        Self {
            engine_health: 1.0,
            cylinder_damage: [0.0; 4],
            turbo_damage: 0.0,
            radiator_damage: 0.0,
            oil_level: 1.0,
            oil_sump_damage: 0.0,
            clutch_health: 1.0,
            gearbox_health: 1.0,
            gear_health: [1.0; 10],
            hydraulics_intact: true,
            starter_health: 1.0,
            hydrolocked: false,
            aero_front_damage: 0,
            aero_rear_damage: 0,
            damper_fade: [0.0; 4],
            top_mount_damage: [0.0; 4],
            top_mount_damage_side: [0.0; 4],
            wheel_axial_damage: [0.0; 4],
            hub_damage: [0.0; 4],
            rim_quadrant_damage: [[0.0; 4]; 4],
            deform_zones: [0.0; 64],
            deform_revision: 0,
            panel_detached: [false; 7],
            panel_state: [0; 7],
            windshield_damage: 0.0,
            headlight_damage: [0.0; 2],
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
    OilSystem,
    Radiator,
    Gearbox,
    Clutch,
    Starter,
    Damper(usize),
    TopMount(usize),
    WheelHub(usize),
    WheelRim(usize),
    FrontBumper,
    RearBumper,
    Bonnet,
    RearWing,
    LeftDoor,
    RightDoor,
    Exhaust,
    Windshield,
    Headlights,
    Bodywork,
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
    /// (`RBR!0x0050ecf0`, `NGP!0x1004b9d0`: block health `>= 0.101`, oil `>= 0.10`,
    /// not hydrolocked, and fewer than 3 dead cylinders `> 0.7`).
    #[must_use]
    pub fn is_engine_alive(&self) -> bool {
        self.engine_health >= 0.101
            && self.oil_level >= 0.10
            && !self.hydrolocked
            && self.cylinder_damage.iter().filter(|&&d| d > 0.7).count() < 3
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

        for (zone, &d) in snap.zones.iter_mut().zip(self.deform_zones.iter()) {
            zone[1] = unit(d, 0.0);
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
        snap.engine.oil_pump_health = eh;
        snap.engine.aux_health = eh;
        snap.engine.oil_cooler_damage = unit(self.oil_sump_damage, 0.0);
        snap.engine.radiator_damage = unit(self.radiator_damage, 0.0);
        let td = unit(self.turbo_damage, 0.0);
        snap.engine.turbo_boost_damage = td;
        snap.engine.turbo_oil_damage = td;
        snap.engine.turbo_hosing_damage = td;
        snap.engine.engine_alive = u32::from(!self.hydrolocked && self.is_engine_alive());

        for c in 0..4 {
            snap.wheels[c][0] = unit(self.top_mount_damage[c], 0.0);
            snap.wheels[c][1] = unit(self.top_mount_damage_side[c], 0.0);
            snap.wheels[c][4] = if self.hub_damage[c].is_finite() {
                self.hub_damage[c].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            snap.wheels[c][5] = unit(self.wheel_axial_damage[c], 0.0);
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

        let broken_ws = (unit(self.windshield_damage, 0.0) * 9.0).round() as usize;
        for (i, slot) in snap.windshield.iter_mut().enumerate() {
            *slot = u32::from(i >= broken_ws);
        }

        snap.drivetrain.clutch_health = unit(self.clutch_health, 1.0);
        let gb = unit(self.gearbox_health, 1.0);
        let any_per_gear = self.gear_health.iter().any(|&h| h.is_finite() && h < 0.9999);
        if any_per_gear {
            for (dst, &src) in snap.drivetrain.gear_health.iter_mut().zip(self.gear_health.iter()) {
                *dst = unit(src, 1.0);
            }
        } else {
            snap.drivetrain.gear_health = [gb; 10];
            snap.drivetrain.gearbox_oil_health = gb;
        }
        snap.drivetrain.hydraulics_intact = u32::from(self.hydraulics_intact);

        let left_intact = u32::from(unit(self.headlight_damage[0], 0.0) < 0.5);
        let right_intact = u32::from(unit(self.headlight_damage[1], 0.0) < 0.5);
        snap.lights[0] = left_intact;
        snap.lights[1] = left_intact;
        snap.lights[2] = right_intact;
        snap.lights[3] = right_intact;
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

        let mut deform_zones = [0.0f32; 64];
        let mut any_deform = false;
        for (dst, zone) in deform_zones.iter_mut().zip(snap.zones.iter()) {
            let v = unit(zone[1], 0.0);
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
        let engine_health = unit(snap.engine.oil_pump_health, 1.0)
            .min(unit(snap.engine.aux_health, 1.0));
        let oil_sump_damage = unit(snap.engine.oil_cooler_damage, 0.0);
        let radiator_damage = unit(snap.engine.radiator_damage, 0.0);
        let turbo_damage = unit(snap.engine.turbo_boost_damage, 0.0)
            .max(unit(snap.engine.turbo_oil_damage, 0.0))
            .max(unit(snap.engine.turbo_hosing_damage, 0.0));
        let dead_by_other = engine_health < 0.101
            || oil_level < 0.10
            || cylinder_damage.iter().filter(|&&d| d > 0.7).count() >= 3;
        let hydrolocked = snap.engine.engine_alive == 0 && !dead_by_other;

        let clutch_health = unit(snap.drivetrain.clutch_health, 1.0);
        let mut gear_health = [1.0f32; 10];
        let mut min_gear = 1.0f32;
        for (dst, &src) in gear_health.iter_mut().zip(snap.drivetrain.gear_health.iter()) {
            let v = unit(src, 1.0);
            *dst = v;
            min_gear = min_gear.min(v);
        }
        let gearbox_health = min_gear.min(unit(snap.drivetrain.gearbox_oil_health, 1.0));
        let hydraulics_intact = snap.drivetrain.hydraulics_intact != 0;

        let mut damper_fade = [0.0f32; 4];
        let mut top_mount_damage = [0.0f32; 4];
        let mut top_mount_damage_side = [0.0f32; 4];
        let mut wheel_axial_damage = [0.0f32; 4];
        let mut hub_damage = [0.0f32; 4];
        for c in 0..4 {
            damper_fade[c] = unit(snap.shocks[c], 0.0);
            top_mount_damage[c] = unit(snap.wheels[c][0], 0.0);
            top_mount_damage_side[c] = unit(snap.wheels[c][1], 0.0);
            hub_damage[c] = if snap.wheels[c][4].is_finite() {
                snap.wheels[c][4].clamp(-1.0, 1.0)
            } else {
                0.0
            };
            wheel_axial_damage[c] = unit(snap.wheels[c][5], 0.0);
        }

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

        let left_broken = [snap.lights[0], snap.lights[1]]
            .iter()
            .filter(|&&v| v == 0)
            .count();
        let right_broken = [snap.lights[2], snap.lights[3]]
            .iter()
            .filter(|&&v| v == 0)
            .count();

        Self {
            engine_health,
            cylinder_damage,
            turbo_damage,
            radiator_damage,
            oil_level,
            oil_sump_damage,
            clutch_health,
            gearbox_health,
            gear_health,
            hydraulics_intact,
            starter_health: 1.0,
            hydrolocked,
            aero_front_damage,
            aero_rear_damage,
            damper_fade,
            top_mount_damage,
            top_mount_damage_side,
            wheel_axial_damage,
            hub_damage,
            rim_quadrant_damage: [[0.0; 4]; 4],
            deform_zones,
            deform_revision: u32::from(any_deform),
            panel_detached,
            panel_state,
            windshield_damage,
            headlight_damage: [left_broken as f32 * 0.5, right_broken as f32 * 0.5],
        }
    }
    /// Exact NGP 7.5 engine power multiplier from cylinder & block health (`NGP.dll!0x1004c830`).
    ///
    /// Native four-term penalty: `(1 - oil_level)*0.05 + radiator*0.10 + oil_sump*0.10 + (1 - engine_health)*0.10`.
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
        let eng = unit(self.engine_health, 1.0);
        let penalty = (1.0 - oil_lvl) * 0.05 + rad * 0.10 + sump * 0.10 + (1.0 - eng) * 0.10;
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
            + self.top_mount_damage.iter().copied().map(clamp_dmg).sum::<f32>()
            + self.wheel_axial_damage.iter().copied().map(clamp_dmg).sum::<f32>()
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

    /// Exact `NRepair::CClutchDamage` (`RBR!0x00500e90`) 4-tier clutch damage severity (`0` intact .. `4` fried).
    ///
    /// Provenance: rbr_sse_non4gb:0x00500e90
    #[must_use]
    pub fn clutch_damage_level(&self) -> u8 {
        let h = self.clutch_health;
        if h < 0.40 {
            4
        } else if h < 0.60 {
            3
        } else if h < 0.80 {
            2
        } else if h < 0.95 {
            1
        } else {
            0
        }
    }

    /// Maps an RBR `repair.ini` or fallback part name onto its canonical modeled [`RepairChannel`].
    ///
    /// Shipped auxiliary entries without independent state in [`VehicleDamageState`] (such as
    /// `gear_act`, `water_pump`, `intercooler`, `oil_pump`, `turbo_hosing`, `exhaust`, `bonnetlock`,
    /// `wheel_*`, `steeringrod_*`) return `None` so Service Park never bills the same modeled
    /// damage channel twice.
    ///
    /// Provenance: rbr_sse_non4gb:0x005b16f0, rbr_sse_non4gb:0x005b0dc0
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
        if matches!(low.as_str(), "oilcooler" | "oilsump" | "oil_sump" | "oil") {
            return Some(RepairChannel::OilSystem);
        }
        if low == "radiator" {
            return Some(RepairChannel::Radiator);
        }
        if low == "gearbox" {
            return Some(RepairChannel::Gearbox);
        }
        if low == "clutch" {
            return Some(RepairChannel::Clutch);
        }
        if matches!(low.as_str(), "starter" | "battery") {
            return Some(RepairChannel::Starter);
        }
        if let Some(wi) = wheel_index_from_part_name(&low) {
            if low.contains("damper") || low.contains("shock") || low.contains("spring") {
                return Some(RepairChannel::Damper(wi));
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
    /// Resolving by `physics_id` fixes retail `repair.ini` name copy-paste bugs (such as
    /// `TopMountLF` on `pid=130`) and keeps unmodeled auxiliary IDs (`11, 12, 21, 22, 31, 35..37,
    /// 41/43/45/47, 90..92`, suspension links `102..104 + 20*w`, and wear-managed tyre/brake
    /// nodes `106..109 + 20*w`) returning `None` so channels are never double-billed.
    ///
    /// Provenance: rbr_sse_non4gb:0x004f22b0, ngp_dll:0x10062fa0
    #[must_use]
    pub fn repair_channel_for_node(physics_id: i32, part_name: &str) -> Option<RepairChannel> {
        match physics_id {
            10 => Some(RepairChannel::Radiator),
            13 => Some(RepairChannel::OilSystem),
            20 => Some(RepairChannel::Turbo),
            23 => Some(RepairChannel::EngineBlock),
            28 => Some(RepairChannel::Windshield),
            29 => Some(RepairChannel::Bodywork),
            30 => Some(RepairChannel::Gearbox),
            32 => Some(RepairChannel::Clutch),
            33 | 34 => Some(RepairChannel::Starter),
            40 => Some(RepairChannel::LeftDoor),
            42 => Some(RepairChannel::RightDoor),
            44 => Some(RepairChannel::Bonnet),
            46 => Some(RepairChannel::Exhaust),
            50 => Some(RepairChannel::FrontBumper),
            51 => Some(RepairChannel::RearBumper),
            52 => Some(RepairChannel::RearWing),
            53 => Some(RepairChannel::Headlights),
            101 | 121 | 141 | 161 => Some(RepairChannel::Damper(((physics_id - 101) / 20) as usize)),
            105 | 115 | 125 | 145 | 165 => {
                let norm_id = if physics_id == 115 { 125 } else { physics_id };
                Some(RepairChannel::WheelRim(((norm_id - 105) / 20) as usize))
            }
            110 | 130 | 150 | 170 => {
                Some(RepairChannel::TopMount(((physics_id - 110) / 20) as usize))
            }
            111 | 131 | 151 | 171 => {
                Some(RepairChannel::WheelHub(((physics_id - 111) / 20) as usize))
            }
            // Known retail auxiliary / wear-managed IDs intentionally excluded from mechanical
            // `RepairChannel` billing (`RBR!0x004f22b0`).
            11 | 12 | 21 | 22 | 31 | 35..=37 | 41 | 43 | 45 | 47 | 90..=92 | 102..=104
            | 106..=109 | 116 | 122..=124 | 126..=129 | 142..=144 | 146..=149 | 162..=164
            | 166..=169 => None,
            _ => Self::repair_channel_for_part(part_name),
        }
    }

    /// Returns the live damage severity in `[0.0, 1.0]` for a canonical [`RepairChannel`].
    #[must_use]
    pub fn channel_damage_01(&self, channel: RepairChannel) -> f32 {
        match channel {
            RepairChannel::EngineBlock => {
                if self.hydrolocked {
                    return 1.0;
                }
                let cyl_avg = self.cylinder_damage.iter().copied().sum::<f32>() * 0.25;
                (1.0 - self.engine_health).max(cyl_avg).clamp(0.0, 1.0)
            }
            RepairChannel::Cylinder(idx) => self.cylinder_damage[idx].clamp(0.0, 1.0),
            RepairChannel::Turbo => self.turbo_damage.clamp(0.0, 1.0),
            RepairChannel::OilSystem => self
                .oil_sump_damage
                .max((1.0 - self.oil_level).clamp(0.0, 1.0))
                .clamp(0.0, 1.0),
            RepairChannel::Radiator => self.radiator_damage.clamp(0.0, 1.0),
            RepairChannel::Gearbox => (1.0 - self.gearbox_health).clamp(0.0, 1.0),
            RepairChannel::Clutch => (1.0 - self.clutch_health).clamp(0.0, 1.0),
            RepairChannel::Starter => (1.0 - self.starter_health).clamp(0.0, 1.0),
            RepairChannel::Damper(wi) => self.damper_fade[wi].clamp(0.0, 1.0),
            RepairChannel::TopMount(wi) => self.top_mount_damage[wi]
                .max(self.top_mount_damage_side[wi])
                .clamp(0.0, 1.0),
            RepairChannel::WheelHub(wi) => self.wheel_axial_damage[wi]
                .max(self.hub_damage[wi].abs())
                .clamp(0.0, 1.0),
            RepairChannel::WheelRim(wi) => self.rim_quadrant_damage[wi]
                .iter()
                .copied()
                .fold(0.0f32, f32::max)
                .clamp(0.0, 1.0),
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
            RepairChannel::Windshield => self.windshield_damage.clamp(0.0, 1.0),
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

    /// Repairs a single canonical [`RepairChannel`] without clearing unrelated subsystems.
    pub fn repair_channel(&mut self, channel: RepairChannel) {
        match channel {
            RepairChannel::EngineBlock => {
                self.engine_health = 1.0;
                self.cylinder_damage = [0.0; 4];
                self.hydrolocked = false;
            }
            RepairChannel::Cylinder(idx) => {
                self.cylinder_damage[idx] = 0.0;
            }
            RepairChannel::Turbo => {
                self.turbo_damage = 0.0;
            }
            RepairChannel::OilSystem => {
                self.oil_sump_damage = 0.0;
                self.oil_level = 1.0;
            }
            RepairChannel::Radiator => {
                self.radiator_damage = 0.0;
            }
            RepairChannel::Gearbox => {
                self.gearbox_health = 1.0;
                self.gear_health = [1.0; 10];
                self.hydraulics_intact = true;
            }
            RepairChannel::Clutch => {
                self.clutch_health = 1.0;
            }
            RepairChannel::Starter => {
                self.starter_health = 1.0;
            }
            RepairChannel::Damper(wi) => {
                self.damper_fade[wi] = 0.0;
            }
            RepairChannel::TopMount(wi) => {
                self.top_mount_damage[wi] = 0.0;
                self.top_mount_damage_side[wi] = 0.0;
            }
            RepairChannel::WheelHub(wi) => {
                self.wheel_axial_damage[wi] = 0.0;
                self.hub_damage[wi] = 0.0;
            }
            RepairChannel::WheelRim(wi) => {
                self.rim_quadrant_damage[wi] = [0.0; 4];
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
            RepairChannel::Windshield => {
                self.windshield_damage = 0.0;
            }
            RepairChannel::Headlights => {
                self.headlight_damage = [0.0; 2];
            }
            RepairChannel::Bodywork => {
                self.deform_zones = [0.0; 64];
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
    /// Remaining ignition torque-cut duration (s; set to `0.05 s` on shift in `0x00537160`).
    pub torque_cut_timer_s: f32,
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
    /// Consecutive steps with engine omega below stall threshold (`NGP!0x1004b9d0` 107-sample ring).
    pub low_rpm_steps: u32,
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
    /// Last engaged forward/reverse driven gear index (preserved across Neutral for upshift/downshift detection).
    last_driven_gear: usize,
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
        Self {
            engine_omega: cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM,
            turbo_spool: if cfg.engine.is_turbo { 0.08 } else { 0.0 },
            turbo_rpm: if cfg.engine.is_turbo { 22_000.0 } else { 0.0 },
            boost_bar: 0.0,
            clutch_slip_dir: 0,
            clutch_engagement: 1.0,
            current_gear: 2,
            target_gear: 2,
            shift_timer_s: 0.0,
            gear_engaged: true,
            torque_cut_timer_s: 0.0,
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
            stalled: false,
            starter_active: false,
            starter_hold_s: 0.0,
            last_wheel_reaction_torque_nm: None,
            clutch_bite_mode: ClutchBiteMode::Normal,
            clutch_bite_threshold: rbr_formats::sim_rig::DEFAULT_CLUTCH_BITE_THRESHOLD,
            gear_grinding: false,
            gear_grind_intensity: 0.0,
            gear_grind_pitch: 0.0,
            last_driven_gear: 2,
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
            cyl_gasket_survival: [1.0; 4],
            cyl_stroke_accum: 0.0,
            lcg_seed: 0x1234_5678,
            last_crunch_amplitude: 0.0,
            backfire_cyl_cursor: 0,
        }
    }

    /// Clears transient clutch-bite grinding timers & state while keeping user mode/threshold config.
    pub fn reset_clutch_bite_runtime(&mut self) {
        self.gear_grinding = false;
        self.gear_grind_intensity = 0.0;
        self.gear_grind_pitch = 0.0;
        self.last_driven_gear = self.current_gear.max(2);
        self.sync_match_timer_s = 0.0;
        self.grind_grace_timer_s = 0.0;
        self.grind_target_gear = None;
        self.last_committed_gear = None;
    }

    /// Clears transient exhaust-fuel, backfire cooldown, 4-stroke accumulator, and edge-triggered
    /// crunch/backfire flags on Call-for-Help (`reset_to_pose(..., false)`) so stale ALS fuel never
    /// pops at stationary idle after teleport (`D2-R2-3`).
    pub fn reset_transient_exhaust_and_stroke_state(&mut self) {
        self.unburned_exhaust_fuel = 0.0;
        self.backfire_elapsed_s = 0.0;
        self.backfire_next_roll_s = 0.0;
        self.cyl_stroke_accum = 0.0;
        self.als_backfire_active = false;
        self.als_backfire_intensity = 0.0;
        self.cyl_backfire = [false; 4];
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
        if target_gear == self.target_gear {
            return;
        }
        if target_gear == self.current_gear {
            self.target_gear = self.current_gear;
            self.shift_crunch_charged = false;
            if self.gear_engaged {
                self.shift_timer_s = 0.0;
                self.torque_cut_timer_s = 0.0;
            }
            return;
        }
        self.target_gear = target_gear;
        self.shift_timer_s = 0.0;
        self.shift_crunch_charged = false;
        // Exact `0x3d4ccccd` (0.05 s) ignition torque cut from `0x00537160`.
        self.torque_cut_timer_s = 0.05;
    }

    /// Drops an unsafe shift into Reverse (while moving forward above `3.0 m/s`) cleanly to Neutral,
    /// debouncing `-0.08` crunch wear across an unbroken physical H-shifter Reverse hold
    /// (`last_rejected_gear == Some(0)`), honoring `pending_reverse_wear_charged` for passive
    /// post-release speed crossings of an already-charged pending Reverse shift, arbitrating
    /// same-tick queued+held Reverse requests without double-charging, and preserving independent
    /// charges for standalone queued or fresh post-release Reverse requests.
    fn reject_reverse_shift(
        &mut self,
        damage: &mut VehicleDamageState,
        held_gate: bool,
        pending_passive: bool,
    ) {
        let already_rejected = self.last_rejected_gear == Some(0)
            || (pending_passive && self.pending_reverse_wear_charged);
        if !already_rejected {
            damage.gear_health[0] = (damage.gear_health[0] - 0.08).clamp(0.0, 1.0);
            damage.sync_gearbox_health_from_gears();
            self.last_shift_crunched = true;
            self.last_crunch_amplitude = 1.0;
        }
        // Always enforce Neutral if this is a fresh rejection OR another command (such as
        // `shift_up()` / `select_gear(2)`) moved `current_gear`/`target_gear` away from Neutral
        // while Reverse stayed held, without resetting `shift_timer_s` when Neutral is already settling.
        if !already_rejected || self.current_gear != 1 || self.target_gear != 1 {
            self.target_gear = 1;
            self.current_gear = 1;
            self.gear_engaged = false;
            self.shift_timer_s = 0.0;
            self.shift_crunch_charged = false;
            self.last_committed_gear = None;
        }
        self.pending_reverse_wear_charged = false;
        if held_gate || self.held_direct_gear == Some(0) {
            self.last_rejected_gear = Some(0);
        } else if !pending_passive {
            self.queued_reverse_rejected_pending_tick = true;
        }
    }

    /// Unified gear-request admission check shared by held H-shifter (`direct_gear`) and queued
    /// sequential/direct APIs (`select_gear`, `shift_down`).
    ///
    /// Cancels an outgoing pre-disengagement shift back to the currently engaged gear without
    /// crunch or Reverse lockout, rejects slamming Reverse while moving forward above `3.0 m/s`
    /// (charging crunch at most once per unbroken physical hold or same-tick queued+held pair, and
    /// once per standalone queued Reverse attempt), and applies unclutched H-shift mismatch crunch
    /// at most once per shift.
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
        let speed = if car_speed_mps.is_finite() {
            car_speed_mps
        } else {
            0.0
        };
        if req_gear == 0 && speed > 3.0 {
            self.reject_reverse_shift(damage, held_gate, false);
            return false;
        }
        // Only moving the physical gate off Reverse (handled above) or completing engagement into
        // Reverse disarms `last_rejected_gear`. Admitting a pending shift into Reverse when speed
        // briefly dips `<= 3.0 m/s` keeps the latch armed AND tags the pending Reverse shift with
        // `pending_reverse_wear_charged` so releasing the gate at `<= 3.0` and passively crossing
        // `> 3.0` later does not double-charge wear, while a fresh post-release request still pays.
        if req_gear != self.target_gear {
            let mut crunched = false;
            if held_gate && !auto_clutch && req_gear >= 2 && clutch < 0.45 {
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
        if req_gear == 0 {
            if self.last_rejected_gear == Some(0) {
                self.pending_reverse_wear_charged = true;
            } else if !held_gate || prev_held != Some(0) {
                self.pending_reverse_wear_charged = false;
            }
        } else {
            self.pending_reverse_wear_charged = false;
        }
        true
    }

    #[must_use]
    pub const fn shift_in_progress(&self) -> bool {
        self.current_gear != self.target_gear || !self.gear_engaged
    }
}

/// Output of one drivetrain + brake + thermal step for the 4 wheels (`[LF, RF, LB, RB]`).
#[derive(Debug, Clone, Copy)]
pub struct DrivetrainOutput {
    pub engine_omega: f32,
    pub engine_rpm: f32,
    pub engine_torque_nm: f32,
    pub boost_bar: f32,
    /// Net drive torque delivered to each wheel spin axis (N·m; positive = forward wheel spin).
    pub wheel_drive_torque: [f32; 4],
    /// Maximum resistive brake torque available at each wheel (N·m; always >= 0).
    pub wheel_brake_torque_max: [f32; 4],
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
    let delta = (rand01 * term * term).max(0.0);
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
            brake * drv.max_brake_pressure_front.max(0.0)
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
    let lock = if input_torque >= 0.0 {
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

/// Evaluates turbocharger rotor spool, wastegate regulation, BOV vent, and ALS pre-spool.
///
/// Provenance: rbr_sse_non4gb:0x00517d30
fn step_turbocharger(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &VehicleDamageState,
    throttle: f32,
    dt: f32,
) -> f32 {
    if !cfg.engine.is_turbo {
        state.turbo_spool = 0.0;
        state.turbo_rpm = 0.0;
        state.boost_bar = 0.0;
        return 1.0;
    }

    let rpm = state.engine_omega.abs() * RPM_PER_RAD_PER_SEC;
    let rpm_norm = ((rpm - 1_400.0) / (cfg.engine.rpm_limit * 0.45 - 1_400.0).max(1_000.0))
        .clamp(0.0, 1.0);
    let health = damage.engine_power_multiplier();
    let leak_scale = (1.0 - 0.65 * damage.turbo_damage.clamp(0.0, 1.0)).max(0.15);

    // Exact `RBR!0x0050e470` + `0x0051845e..0x005185fa` + `NGP!0x1004ac30`: redline-scaled
    // (`r = rpm_limit / 8000`) ALS exhaust afterburn fuel-energy factor and `0.1 * flow * 2.215e6` J
    // exhaust energy injection (backfire reservoir & LCG pop run in `step_exhaust_backfire`).
    let als_factor =
        evaluate_als_afterburn_factor(rpm, cfg.engine.rpm_limit, throttle, damage.is_engine_alive());
    let redline_scale = (cfg.engine.rpm_limit / 8_000.0).clamp(0.25, 2.5);
    let als_rpm_base = 2_600.0 * redline_scale;
    let als_active = cfg.engine.als_enabled && als_factor > 0.0 && rpm > als_rpm_base;
    let als_floor = if als_active {
        let rpm_ramp = ((rpm - als_rpm_base) / (1_500.0 * redline_scale)).clamp(0.0, 1.0);
        let flow = ((rpm / cfg.engine.rpm_limit.max(1_000.0)).clamp(0.0, 1.2)
            * (0.15 + 0.08 * (als_factor - 1.0).max(0.0))
            * 0.012)
            .max(0.0);
        let energy_inj_j = 0.1 * flow * 2.215e6 * dt;
        state.als_exhaust_energy_j = (state.als_exhaust_energy_j * (-3.5 * dt).exp() + energy_inj_j)
            .clamp(0.0, 60_000.0);
        (0.55 * rpm_ramp * (1.0 + 0.03 * (als_factor - 1.0).max(0.0))).clamp(0.0, 0.72)
    } else {
        state.als_exhaust_energy_j *= (-5.0 * dt).exp();
        0.0
    };
    let target_spool = (throttle * health).max(als_floor).clamp(0.0, 1.0);

    // Asymmetric spool-up vs throttle-lift BOV vent time constants (faster spool at higher RPM).
    let tau = if target_spool >= state.turbo_spool {
        (0.55 - 0.30 * rpm_norm).clamp(0.22, 0.58)
    } else if als_active {
        0.45
    } else {
        // Blow-off valve vents excess intake boost rapidly on throttle lift (`0x00517d30` line 66).
        0.16
    };
    let alpha = (dt / tau).clamp(0.0, 1.0);
    state.turbo_spool = (state.turbo_spool + (target_spool - state.turbo_spool) * alpha).clamp(0.0, 1.0);
    state.turbo_rpm = (18_000.0 + state.turbo_spool * (0.35 + 0.65 * rpm_norm) * 170_000.0).min(200_000.0);
    state.boost_bar = (state.turbo_spool * (0.25 + 0.75 * rpm_norm) * 1.55 * leak_scale).max(0.0);

    // Off-boost transient torque floor (~64%) ramping smoothly to 100% of `Tq_00..15_NGP` at full spool.
    let boost_mult = (0.64 + 0.36 * state.turbo_spool) * (1.0 - 0.35 * damage.turbo_damage.clamp(0.0, 1.0));
    boost_mult.clamp(0.25, 1.0)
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
        let tdmg = damage.turbo_damage.clamp(0.0, 1.0);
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

    // 3. Gallery pressure, per-gallery flows, and sump oil drain (`RBR!0x00518b20`).
    let engine_health = damage.engine_health.clamp(0.0, 1.0);
    let effective_flow = pump_flow * engine_health;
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
        let flow_t = oil_pressure / r_t;
        oil_leak += flow_t * damage.turbo_damage.clamp(0.0, 1.0);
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

/// Advances engine block, jacket coolant, thermostat, and radiator cooling ODE (`0x00518890`, `0x00518b20`).
///
/// Provenance: rbr_sse_non4gb:0x00518890, rbr_sse_non4gb:0x00518b20
#[allow(clippy::too_many_arguments)]
fn step_engine_cooling(
    cfg: &CarPhysicsConfig,
    state: &mut PowertrainState,
    damage: &mut VehicleDamageState,
    engine_torque_nm: f32,
    throttle: f32,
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
    let oil_fric_nm = state.oil_friction_torque_nm.max(0.0);
    // Use gross indicated torque (before subtracting overheat piston-seizure friction drag) plus
    // friction heat dissipation so high-temp seizure friction cannot paradoxically shut off
    // combustion heating or cylinder gasket loading while still firing at WOT (`D2-R2-1`).
    let gross_torque_nm = (engine_torque_nm + oil_fric_nm).max(0.0);
    let q_combustion = if engine_firing {
        let omega = state.engine_omega.abs();
        let gross_power_w = gross_torque_nm * omega;
        let fric_heat_w = oil_fric_nm * omega * 0.25;
        gross_power_w * th.dissipated_heat_fraction + fric_heat_w + 3_500.0
    } else {
        0.0
    };

    // 1. Engine block -> jacket coolant heat transfer (`0x005188a9..0x00518906`, `D2-R2-1`):
    //    Once jacket coolant boils dry (`<= 0.001 kg`, `0x795e94`), block-to-coolant transfer drops
    //    to `0` so sustained radiator destruction lets `engine_temp_k` climb into `500–600 K`.
    let nom_cool_mass = th.engine_coolant_mass_kg.max(0.5);
    let live_cool_mass = if state.engine_coolant_mass_kg.is_finite() {
        state.engine_coolant_mass_kg.clamp(0.0, nom_cool_mass)
    } else {
        nom_cool_mass
    };
    let cool_frac = (live_cool_mass / nom_cool_mass).clamp(0.0, 1.0);
    let q_eng_to_cool = if live_cool_mass > 0.001 {
        th.heat_transfer_coeff
            * th.coolant_duct_area
            * cool_frac.sqrt()
            * (state.engine_temp_k - state.engine_coolant_temp_k)
    } else {
        0.0
    };
    // Natural air convection off the engine block (~12 W/K): cools an idling/off block back to
    // ambient while allowing even low-power NA packs (e.g. Fiat 126 ~35 kW) to reach 600 K dry.
    let q_eng_to_air = 12.0 * (state.engine_temp_k - amb_k);
    let c_eng = (th.engine_mass_kg * 460.0).max(2_000.0);
    let c_cool = (live_cool_mass.max(0.25) * 4_180.0).max(1_000.0);
    let rad_dmg = damage.radiator_damage.clamp(0.0, 1.0);
    let rad_mass_live = th.radiator_coolant_mass_max_kg
        + (th.radiator_coolant_mass_min_kg - th.radiator_coolant_mass_max_kg) * rad_dmg;
    let c_rad = (rad_mass_live.min(th.radiator_coolant_mass_kg.max(th.radiator_coolant_mass_min_kg)) * 4_180.0)
        .max(1_000.0);

    // 2. Thermostat circulation between engine coolant and radiator (`0x00518890` lines 182-186).
    let thermo_open =
        ((state.engine_coolant_temp_k - th.thermostat_open_k) / 10.0).clamp(0.02, 1.0);
    let q_circ = th.water_pump_flow_kg_s
        * thermo_open
        * cool_frac
        * 4_180.0
        * (state.engine_coolant_temp_k - state.radiator_coolant_temp_k);

    // 3. Radiator -> ambient air rejection scaled by forward airspeed & radiator health (`0x00518890` line 177).
    let rad_health = (1.0 - 0.85 * damage.radiator_damage.clamp(0.0, 1.0)).max(0.10);
    let h_air = th.base_air_cooling + th.velocity_air_cooling * car_speed_mps.abs();
    let q_rad_to_air =
        h_air * th.radiator_area * rad_health * (state.radiator_coolant_temp_k - amb_k);

    // Passive ambient cooling on jacket coolant (`D2-R3-1`: negligible vs wet duct transfer, cools
    // a dry jacket cleanly back toward ambient instead of freezing permanently at ~418 K).
    let q_cool_to_air = 12.0 * (state.engine_coolant_temp_k - amb_k);

    state.engine_temp_k =
        (state.engine_temp_k + ((q_combustion - q_eng_to_cool - q_eng_to_air) / c_eng) * dt)
            .clamp(amb_k, 600.0);
    state.engine_coolant_temp_k =
        (state.engine_coolant_temp_k + ((q_eng_to_cool - q_circ - q_cool_to_air) / c_cool) * dt)
            .clamp(amb_k, 480.0);
    state.radiator_coolant_temp_k =
        (state.radiator_coolant_temp_k + ((q_circ - q_rad_to_air) / c_rad) * dt).clamp(amb_k, 450.0);

    // Retail jacket coolant boil-off (`rbr_sse_non4gb:0x0052e400`) + punctured-radiator leak:
    // when liquid coolant remains (`live_cool_mass > 0`) and `T > 393.15 K`, boil off
    // `m_boil = (T - 393.15) * c_p * m_cool / L_vap` and clamp liquid temperature at `393.15 K`
    // (`0x52e43c`). Dry jackets (`live_cool_mass == 0`) are not clamped so dry overheat & cooling
    // trajectories remain physically intact.
    if live_cool_mass > 0.0 {
        let mut mass = live_cool_mass;
        if state.engine_coolant_temp_k > 393.15 {
            let excess_k = state.engine_coolant_temp_k - 393.15;
            let m_boil = (excess_k * 4_180.0 * mass) / 2.26e6;
            mass = (mass - m_boil).max(0.0);
            state.engine_coolant_temp_k = 393.15;
        }
        if rad_dmg > 0.05 && state.engine_coolant_temp_k > 360.0 {
            mass = (mass - 0.045 * rad_dmg * rad_dmg * dt).max(0.0);
        }
        state.engine_coolant_mass_kg = mass;
    }

    // 4. Severe overheat damage above 120 °C (`393.15 K`, `RBR!0x00518b20`, `0x0050d870`,
    //    `NGP.dll!0x100e73a0` `headGasketDurability`). Gated on `engine_firing` so a stalled/parked
    //    engine never silently bleeds `engine_health` to `0.0` while stopped (`D2-R3-1`).
    if engine_firing && (state.engine_coolant_temp_k > 393.15 || state.engine_temp_k > 440.0) {
        let excess = ((state.engine_coolant_temp_k - 393.15).max(state.engine_temp_k - 440.0)) / 40.0;
        damage.engine_health = (damage.engine_health - excess * 0.025 * dt).clamp(0.0, 1.0);
    }
    // `RBR!0x005180d0` (`0x5185fe`) -> `0x0050d870`: roll per-cylinder head-gasket wear once per
    // 4-stroke combustion event (`rpm / 120` Hz per cylinder) using retail cylinder charge pressure
    // `(0.6 * burn_frac + 0.4) * p_manifold_pa` (`RBR!0x0050d89f..0x0050d8c1`, `0x00518333..0x00518417`:
    // ~98 kPa WOT NA to ~280–340 kPa WOT turbo; always below `t_low(400 K) = 405.2 kPa` at normal
    // temps, and actively blowing head gaskets during dry-block overheat `500–600 K` — `D2-R2-1`).
    let rpm = state.engine_omega.abs() * RPM_PER_RAD_PER_SEC;
    if engine_firing && rpm > 100.0 {
        state.cyl_stroke_accum += (rpm / 120.0) * dt;
        let strokes = (state.cyl_stroke_accum.floor() as u32).min(4);
        if strokes > 0 {
            state.cyl_stroke_accum -= strokes as f32;
            let t_block_k = state.engine_temp_k.max(state.engine_coolant_temp_k);
            let thr_01 = if throttle.is_finite() {
                throttle.clamp(0.0, 1.0)
            } else {
                0.0
            };
            if t_block_k > 400.0 && thr_01 > 0.05 {
                let p_atm_pa = 101_325.0f32;
                let p_manifold_pa =
                    p_atm_pa * (1.0 + state.boost_bar.max(0.0)) * (0.35 + 0.65 * thr_01);
                let cyl_charge_pa = (0.6 * 0.95 + 0.4) * p_manifold_pa;
                let dur = cfg.engine.head_gasket_durability.max(1.0);
                for _ in 0..strokes {
                    for c in 0..4 {
                        let _ = step_cylinder_gasket_wear(
                            t_block_k,
                            cyl_charge_pa,
                            &mut damage.cylinder_damage[c],
                            &mut state.cyl_gasket_survival[c],
                            &mut state.lcg_seed,
                            dur,
                        );
                    }
                }
            }
        }
    } else {
        state.cyl_stroke_accum = 0.0;
    }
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

    let rpm = state.engine_omega.abs() * RPM_PER_RAD_PER_SEC;
    let redline = cfg.engine.rpm_limit.max(1_000.0);
    let redline_scale = (redline / 8_000.0).clamp(0.25, 2.5);
    let als_factor = evaluate_als_afterburn_factor(rpm, redline, throttle, true);
    let als_active = cfg.engine.als_enabled && als_factor > 0.0 && rpm > 2_600.0 * redline_scale;

    // 1. Feed `[eng+0x10]` unburned fuel reservoir from ALS overrun, high-RPM lift, and cut cylinders.
    if als_active && als_factor > 5.0 && throttle < 0.35 {
        state.unburned_exhaust_fuel += (als_factor - 4.0) * 0.14 * dt;
    } else if als_factor > 4.5 && throttle < 0.20 {
        state.unburned_exhaust_fuel += (als_factor - 4.0) * 0.06 * dt;
    }
    let cut_cyls = state.cyl_firing.iter().filter(|&&on| !on).count() as f32;
    if cut_cyls > 0.0 && throttle > 0.15 {
        state.unburned_exhaust_fuel += cut_cyls * 0.04 * (rpm / redline).clamp(0.0, 1.2) * dt;
    }
    state.unburned_exhaust_fuel = state.unburned_exhaust_fuel.clamp(0.0, 2.0);

    // 2. Exact retail `rbr_sse_non4gb:0x0050e520` backfire pop roll:
    //    if `fuel > 0.0`: when `elapsed > next_roll`, roll LCG `(seed * 0x02000081 - 0x19dc0be3) % 100001 * 1e-5`,
    //    increment `next_roll += 0.1`, compare against `min(elapsed * 40.0, 1.0) * min(fuel * 999.9999, 0.9)`,
    //    and on pop output `intensity = min(fuel * 50.0, 1.0)` and clear `(fuel, elapsed, next_roll)`.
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
            boost_bar: state.boost_bar,
            wheel_drive_torque: [0.0; 4],
            wheel_brake_torque_max: [0.0; 4],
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

    let (isa_temp_k, _pressure_pa, air_density_base) = isa_atmosphere(altitude_m);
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

    // Driven axle speed (`NGP.dll!0x10049572..0x1004958b` + `0x10045ea0`: handbrake center-diff
    // release opens the center differential rather than disconnecting the rear axle, so AWD
    // `omega_driven` always remains kinematically coupled across front & rear by `TorqueSplit_NGP`).
    let omega_front = 0.5 * (wheel_omega[0] + wheel_omega[1]);
    let omega_rear = 0.5 * (wheel_omega[2] + wheel_omega[3]);
    let omega_driven = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => omega_front,
        DrivetrainType::Rwd => omega_rear,
        DrivetrainType::Awd => {
            let r_share = cfg.drive.center_torque_split_rear;
            (1.0 - r_share) * omega_front + r_share * omega_rear
        }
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
    if state.current_gear >= 2 && state.gear_engaged {
        state.last_driven_gear = state.current_gear;
    }
    let cur_held_direct = input.direct_gear.map(|g| g.min(max_gear_idx));
    if let Some(req_raw) = cur_held_direct {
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
            let signed_expected_rpm =
                omega_driven * cfg.drive.total_ratio(req_raw) * RPM_PER_RAD_PER_SEC;
            let engine_rpm = state.engine_omega.max(0.0) * RPM_PER_RAD_PER_SEC;
            if req_raw == 0 && car_speed_mps > 3.0 {
                state.sync_match_timer_s = 0.0;
                state.grind_grace_timer_s = 0.0;
                state.grind_target_gear = None;
                state.last_committed_gear = None;
                state.reject_reverse_shift(damage, true, false);
                let diff_rpm = (signed_expected_rpm - engine_rpm).abs().max(600.0);
                state.gear_grinding = true;
                state.gear_grind_pitch = compute_gear_grind_pitch(diff_rpm);
                state.gear_grind_intensity = ((diff_rpm - 200.0) / 1500.0).clamp(0.35, 1.0);
            } else {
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
                let is_upshift = req_raw >= 2
                    && state.last_driven_gear >= 2
                    && req_raw > state.last_driven_gear;
                // Keep `signed_expected_rpm` signed (`RBRControls.dll!0x1002f3ed..0x1002f497`) so
                // opposing shaft rotation (rolling backward + slotting 1st, or rolling forward +
                // slotting Reverse) fails rev-match and sums shaft speeds in `diff_rpm`.
                let matched = match state.clutch_bite_mode {
                    ClutchBiteMode::Synchro => {
                        if req_raw == 0 {
                            clutch_ok
                                || (car_speed_mps.abs() < 0.5
                                    && engine_rpm <= cfg.engine.idle_rpm * 1.15)
                        } else if is_upshift {
                            clutch_ok
                                || (signed_expected_rpm >= 300.0
                                    && engine_rpm >= 0.90 * signed_expected_rpm
                                    && engine_rpm <= 1.05 * signed_expected_rpm
                                    && throttle <= 0.50)
                        } else {
                            clutch_ok
                                || (signed_expected_rpm >= 300.0
                                    && engine_rpm >= 0.98 * signed_expected_rpm
                                    && engine_rpm <= 1.25 * signed_expected_rpm)
                        }
                    }
                    ClutchBiteMode::Dogbox => {
                        if req_raw == 0 {
                            clutch_ok
                                || (car_speed_mps.abs() < 0.5
                                    && engine_rpm <= cfg.engine.idle_rpm * 1.25)
                        } else if is_upshift {
                            clutch_ok
                                || (signed_expected_rpm >= 300.0
                                    && engine_rpm >= 0.60 * signed_expected_rpm
                                    && engine_rpm <= 1.60 * signed_expected_rpm
                                    && throttle <= 0.50)
                        } else {
                            clutch_ok
                                || (signed_expected_rpm >= 300.0
                                    && engine_rpm >= 0.80 * signed_expected_rpm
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
                        state.grind_target_gear = None;
                        state.sync_match_timer_s = 0.0;
                    }
                } else {
                    state.sync_match_timer_s = 0.0;
                    state.grind_grace_timer_s += dt;
                    state.last_committed_gear = None;
                    // Reject miss-shift into Neutral until driver clutches or rev-matches.
                    state.current_gear = 1;
                    state.target_gear = 1;
                    state.gear_engaged = false;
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
                            let dw_rad_s = diff_rpm * RAD_PER_SEC_PER_RPM;
                            let amp = apply_gear_crunch_wear(
                                cfg,
                                damage,
                                req_raw,
                                dw_rad_s,
                                0.35 * (dt * 300.0).clamp(0.1, 2.0),
                                &mut state.lcg_seed,
                            );
                            let intensity = ((diff_rpm - 200.0) / 1500.0).clamp(0.15, 1.0);
                            state.gear_grinding = true;
                            state.gear_grind_pitch = compute_gear_grind_pitch(diff_rpm);
                            state.gear_grind_intensity = intensity;
                            state.last_shift_crunched = true;
                            state.last_crunch_amplitude = amp;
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
    // Enforce identical forward-speed Reverse lockout for pending queued shifts (`select_gear(0)` /
    // `shift_down`) and held H-shifter gates (`direct_gear = Some(0)`) if forward speed exceeds
    // `3.0 m/s` before Reverse engages, without ejecting an already-engaged Reverse gear.
    if state.target_gear == 0
        && (state.current_gear != 0 || !state.gear_engaged)
        && car_speed_mps > 3.0
    {
        state.reject_reverse_shift(damage, cur_held_direct == Some(0), true);
    }
    // Update physical-hold tracking after enforcing any pending Reverse shift so releasing a
    // previously charged held Reverse mid-shift above 3 m/s never double-charges, and clear the
    // same-tick queued-rejection arbitration flag before the next tick.
    state.held_direct_gear = cur_held_direct;
    if cur_held_direct != Some(0) {
        state.last_rejected_gear = None;
    }
    state.queued_reverse_rejected_pending_tick = false;
    if state.current_gear != state.target_gear || !state.gear_engaged {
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
            // Unclutched manual sequential/H shift into gear under heavy mismatch can wear gearbox
            // (skipped if admission already charged crunch for this shift).
            if !input.auto_clutch
                && state.current_gear != state.target_gear
                && state.target_gear >= 2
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
                }
            }
            state.current_gear = state.target_gear;
            state.gear_engaged = true;
            state.shift_timer_s = 0.0;
            state.shift_crunch_charged = false;
            if state.current_gear == 0 {
                state.last_rejected_gear = None;
                state.pending_reverse_wear_charged = false;
            }
        } else if state.shift_timer_s >= t_dis {
            state.gear_engaged = false;
        }
    } else {
        state.gear_engaged = true;
    }

    // 2. Over-rev engine mechanical damage (`NGP!0x1004b9d0` lines 567-588), deep-water intake
    //    hydrolock (`RBR!0x004fb110`, `0x00518610`), and oil gallery network.
    let rev_limit = cfg.engine.rpm_limit * RAD_PER_SEC_PER_RPM;
    if state.engine_omega.abs() > rev_limit * 1.05 {
        damage.engine_health = (damage.engine_health - 0.05 * dt).clamp(0.0, 1.0);
    }
    const INTAKE_WATER_DEPTH_M: f32 = 0.48;
    if water_depth_m > INTAKE_WATER_DEPTH_M {
        let excess_depth = (water_depth_m - INTAKE_WATER_DEPTH_M).clamp(0.0, 1.2);
        // Exact `NGP.dll!0x1004ac30` (`0x1004b450..0x1004b47a`) -> `RBR!0x0050ecfe`: alive omega
        // threshold scales as `0.375 * idle_omega` when `EngineType_NGP & 2 != 0`, otherwise
        // restores vanilla's fixed `40.0 rad/s`.
        let alive_omega_thresh = if cfg.engine.is_ngp_engine {
            (0.375 * cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM).clamp(20.0, 80.0)
        } else {
            40.0
        };
        let running_factor = if state.engine_omega > alive_omega_thresh && !state.stalled {
            0.35 + 1.45 * throttle
        } else {
            0.08
        };
        let speed_splash = 1.0 + car_speed_mps.abs() * 0.08;
        state.water_intake_load =
            (state.water_intake_load + excess_depth * running_factor * speed_splash * 1.65 * dt)
                .clamp(0.0, 1.2);
        if state.water_intake_load >= 1.0 && !damage.hydrolocked {
            damage.hydrolocked = true;
            state.stalled = true;
            state.low_rpm_steps = 120;
            state.engine_omega *= 0.15;
            damage.engine_health = (damage.engine_health - 0.45).clamp(0.0, 1.0);
            for cyl in &mut damage.cylinder_damage {
                *cyl = (*cyl + 0.35).clamp(0.0, 1.0);
            }
        }
    } else if state.water_intake_load > 0.0 {
        // Slowly drains/evaporates water mist from intake tract once clear of deep water.
        state.water_intake_load = (state.water_intake_load - 0.22 * dt).max(0.0);
    }
    let water_sputter_mult = if state.water_intake_load >= 1.0 || damage.hydrolocked {
        0.0
    } else if state.water_intake_load > 0.45 {
        (1.0 - (state.water_intake_load - 0.45) / 0.55).clamp(0.15, 1.0)
    } else {
        1.0
    };

    let oil_friction_drag_nm = step_engine_oil_network(cfg, state, damage, dt);
    let engine_alive = damage.is_engine_alive();
    if damage.hydrolocked {
        state.stalled = true;
        state.low_rpm_steps = state.low_rpm_steps.max(107);
    }

    // 3. Stall ring & NGP starter motor (`NGP!0x1004b9d0` lines 620-634, `0x10045770`).
    //    In manual-clutch mode (`!auto_clutch`), a stalled engine requires holding the Ignition
    //    Starter button (`ignition_starter = true`) to crank at `80 Nm` (`0x10045770`).
    let idle_omega = cfg.engine.idle_rpm * RAD_PER_SEC_PER_RPM;
    let stall_omega = idle_omega * 0.5;
    if state.engine_omega < stall_omega {
        state.low_rpm_steps = state.low_rpm_steps.saturating_add(1);
        if state.low_rpm_steps >= 107 {
            state.stalled = true;
        }
    } else {
        state.low_rpm_steps = 0;
        if engine_alive {
            state.stalled = false;
        }
    }
    let auto_wants_crank = input.auto_clutch
        && (state.stalled || (state.starter_active && state.engine_omega < idle_omega * 0.90));
    let wants_crank = input.ignition_starter || auto_wants_crank;
    if wants_crank {
        state.starter_hold_s = (state.starter_hold_s + dt).min(10.0);
        if input.auto_clutch
            && !input.ignition_starter
            && state.stalled
            && state.starter_hold_s > 2.55
        {
            state.starter_hold_s = 0.0;
        }
    } else {
        state.starter_hold_s = 0.0;
    }
    let in_starter_window = state.starter_hold_s > 0.5 && state.starter_hold_s <= 2.5;
    // Exact `RBR!0x0050a25c` -> `NGP.dll!0x10045770..0x100458e4` (`RP2-2`): starter cranks
    // whenever ignition is held in `0.5..=2.5 s` and `engine_omega < idle_omega` (NOT gated on
    // `state.stalled`), so the `0.75..1.0 * idle_omega` linear fade stays active past `0.5 * idle_omega`.
    let starter_torque =
        if engine_alive && state.engine_omega < idle_omega && wants_crank && in_starter_window {
        // Exact `NGP.dll!0x100457ab..0x100458d8` (rev 779):
        // cranks only within `0.5..=2.5 s` hold window, linearly fades from `0.75 * idle_omega`
        // to `0.0` at `idle_omega`, drains `starter_health` at `0.02 * factor * dt`, and caps at `80 N·m`.
        let health = damage.starter_health.clamp(0.0, 1.0);
        let knee = idle_omega * 0.75;
        let factor = if state.engine_omega > knee {
            let denom = (idle_omega - knee).max(1.0);
            ((1.0 - (state.engine_omega - knee) / denom) * health).max(0.0)
        } else {
            health
        };
        damage.starter_health = (health - 0.02 * factor * dt).clamp(0.0, 1.0);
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

    // 4. Turbocharger spool / BOV / ALS ODE (`RBR!0x00517d30`).
    let engine_running = engine_alive && !state.stalled;
    let boost_mult = if engine_running {
        step_turbocharger(cfg, state, damage, throttle, dt)
    } else {
        state.turbo_spool = (state.turbo_spool - 2.5 * dt).max(0.0);
        state.turbo_rpm = state.turbo_spool * 180_000.0;
        state.boost_bar = 0.0;
        state.als_exhaust_energy_j = 0.0;
        0.62
    };

    // 5. Net flywheel torque (`RBR!0x0050a1e0` caller restores `* 1.05` over `NGP!0x1004b9d0`'s
    //    `/ 1.05` hook output before applying `DriveTrainLoss_NGP`, and adds starter torque unscaled).
    let health_mult = if engine_alive {
        damage.engine_power_multiplier() * water_sputter_mult
    } else {
        0.0
    };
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
        let drag_dir = if state.engine_omega > 1.0 {
            1.0
        } else if state.engine_omega < -1.0 {
            -1.0
        } else {
            0.0
        };
        let stall_drag = -state.engine_omega.signum()
            * 0.1
            * cfg.engine.max_torque_nm
            * if cfg.engine.is_turbo { 0.5 } else { 1.0 };
        stall_drag + starter_torque - oil_friction_drag_nm * drag_dir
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

    // 6. NGP 7.5 auto-clutch assist (`NGP.dll!0x1004ac30` -> `RBR!0x005375b0`: linear
    //    `0.85..0.95 * idle_omega` engagement ramp replacing stock `200..275 rad/s`).
    let ratio = cfg.drive.total_ratio(state.current_gear);
    let shaft_omega = omega_driven * ratio;
    let mut eff_clutch = clutch_in;
    if !state.gear_engaged || ratio.abs() <= 1e-4 {
        eff_clutch = 1.0;
    } else if input.auto_clutch {
        // Exact `NGP.dll!0x1004ac30` (`0x1004acda..0x1004ad20`): linear `0.85..0.95 * idle_omega`
        // anti-stall band when `EngineType_NGP & 2 != 0` (otherwise vanilla `200..275 rad/s`),
        // combined with RBR's standstill launch-slip band (`vcu/gear.rs` / `vcu/clutch.rs`) when
        // launching in-gear from below `idle_omega` so low-idle (`1000 RPM`) NGP cars rev above
        // the `< 0.95 * idle_omega` lug clamp instead of bogging at standstill.
        let (base_lo, base_hi) = if cfg.engine.is_ngp_engine {
            let lo = (idle_omega * 0.85).max(10.0);
            (lo, (idle_omega * 0.95).max(lo + 1.0))
        } else {
            (200.0, 275.0)
        };
        let target_auto_pedal = if (throttle < 0.05
            && shaft_omega.abs() < base_lo
            && (state.auto_clutch_pedal >= 0.99 || car_speed_mps.abs() > 0.05))
            || (throttle < 0.05 && state.engine_omega <= base_lo)
            || (brake > 0.20
                && throttle < 0.05
                && (car_speed_mps.abs() < 3.5 || state.engine_omega < base_lo))
        {
            1.0
        } else {
            let (launch_lo, launch_hi) = if cfg.engine.is_ngp_engine
                && state.auto_clutch_pedal > 0.05
                && throttle >= 0.05
                && shaft_omega.abs() < idle_omega
            {
                let slip_w = (1.0 - shaft_omega.abs() / idle_omega.max(1.0)).clamp(0.0, 1.0);
                let target_lo = (idle_omega * (1.10 + 1.15 * throttle))
                    .min(rev_limit * 0.40);
                let target_hi = (target_lo * 1.18).min(rev_limit * 0.48);
                (
                    base_lo + (target_lo - base_lo) * slip_w,
                    base_hi + (target_hi - base_hi) * slip_w,
                )
            } else {
                (base_lo, base_hi)
            };
            let ref_omega = state.engine_omega.max(shaft_omega.abs());
            if ref_omega <= launch_lo {
                1.0
            } else if ref_omega < launch_hi {
                ((launch_hi - ref_omega) / (launch_hi - launch_lo).max(1.0)).clamp(0.0, 1.0)
            } else {
                0.0
            }
        };
        // Exact `RBR!0x005375b0` `ClutchHelpDecrement_NGP` slew-rate limit on auto-clutch release:
        // depressing clutch happens immediately; releasing toward lock decrements at `clutch_help_decrement * dt`.
        if target_auto_pedal < state.auto_clutch_pedal {
            state.auto_clutch_pedal = (state.auto_clutch_pedal
                - cfg.drive.clutch_help_decrement * dt)
                .max(target_auto_pedal);
        } else {
            state.auto_clutch_pedal = target_auto_pedal;
        }
        eff_clutch = eff_clutch.max(state.auto_clutch_pedal);
    } else {
        state.auto_clutch_pedal = 0.0;
    }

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
    let engaged = state.gear_engaged && ratio.abs() > 1e-4 && clutch_engage > 0.01;

    let mut clutch_slip_power_w = 0.0f32;
    // Thermal clutch fade fraction above 200 °C (`473.15 K`): `0.0` cool -> up to `0.55` faded.
    let fade_frac = if state.clutch_temp_k > 473.15 {
        (0.55 * ((state.clutch_temp_k - 473.15) / 180.0).clamp(0.0, 1.0)).clamp(0.0, 0.55)
    } else {
        0.0
    };
    state.clutch_thermal_fade = fade_frac;
    let thermal_cap_mult = 1.0 - fade_frac;

    if engaged {
        // Exact `NGP.dll!0x1004ac30` (`0x1004ad66..0x1004ade7`, `0x1004b25b..0x1004b28a`) ->
        // `RBR!0x0050a333`: `(1.0 - pedal) * clutch_health * (MaxTorque_NGP * 3.0)` when
        // `EngineType_NGP & 2 != 0`, otherwise vanilla stock `900.0 N·m`, with no `0.1` floor.
        let base_clutch_cap = if cfg.engine.is_ngp_engine {
            cfg.engine.max_torque_nm.max(0.0) * 3.0
        } else {
            900.0
        };
        let clutch_capacity = base_clutch_cap
            * damage.clutch_health.clamp(0.0, 1.0)
            * thermal_cap_mult
            * clutch_engage;
        let omega_slip = state.engine_omega - shaft_omega;

        let i_axle = match cfg.drive.drivetrain {
            DrivetrainType::Fwd => cfg.wheels[0].spin_inertia + cfg.wheels[1].spin_inertia,
            DrivetrainType::Rwd => cfg.wheels[2].spin_inertia + cfg.wheels[3].spin_inertia,
            DrivetrainType::Awd => {
                cfg.wheels[0].spin_inertia
                    + cfg.wheels[1].spin_inertia
                    + cfg.wheels[2].spin_inertia
                    + cfg.wheels[3].spin_inertia
            }
        };
        let g_sq = (ratio * ratio).max(1e-4);
        let eta = (1.0 - cfg.engine.drivetrain_loss).clamp(0.5, 1.0);
        // Worst-case (sliding/airborne wheels) reflected inertia on the clutch input shaft.
        let i_shaft_free = (cfg.drive.gearbox_inertia_out + i_axle) / g_sq;
        let i_red_free = 1.0 / ((1.0 / i_eng_total) + (eta / i_shaft_free.max(1e-4)));
        // Grounded vehicle-mass reflected inertia for exact locked steady-state feedforward torque.
        let wheel_r = cfg.eff_wheel_radius.max(0.20);
        let i_shaft_veh =
            (cfg.drive.gearbox_inertia_out + i_axle + cfg.mass * wheel_r * wheel_r) / g_sq;
        let feed_frac = i_shaft_veh / (i_shaft_veh + eta * i_eng_total);

        let k_lock = 0.72 * i_red_free / dt;
        let t_req = engine_torque_nm * feed_frac + k_lock * omega_slip;
        let clutch_torque = t_req.clamp(-clutch_capacity, clutch_capacity);

        state.clutch_slip_dir = if t_req > clutch_capacity + 1.0 {
            1
        } else if t_req < -clutch_capacity - 1.0 {
            -1
        } else {
            0
        };
        if omega_slip.abs() > 4.0 {
            clutch_slip_power_w = (clutch_torque * omega_slip).abs();
        }

        let alpha_eng = (engine_torque_nm - clutch_torque) / i_eng_total;
        // In manual-clutch mode (`!auto_clutch`), allow the clutch load to lug engine RPM down to
        // `0.0` so dropping the clutch at low speed genuinely stalls the engine (`NGP!0x1004b9d0`)!
        let min_eng_omega = if engine_alive && !state.stalled && input.auto_clutch {
            idle_omega * 0.65
        } else {
            0.0
        };
        state.engine_omega =
            (state.engine_omega + alpha_eng * dt).clamp(min_eng_omega, rev_limit * 1.12);

        let raw_out = clutch_torque * ratio;
        gearbox_out_torque = if clutch_torque > 0.0 {
            raw_out * eta
        } else {
            raw_out
        };
    } else {
        state.clutch_slip_dir = 0;
        let alpha_eng = engine_torque_nm / i_eng;
        state.engine_omega = (state.engine_omega + alpha_eng * dt).clamp(
            if engine_alive && !state.stalled {
                idle_omega * 0.5
            } else {
                0.0
            },
            rev_limit * 1.08,
        );
    }

    // 7b. Clutch disc thermal ODE & permanent slip wear (heuristic thermal fade model;
    //     discrete `NRepair::CClutchDamage` thresholds live in `clutch_damage_level` `RBR!0x00500e90`).
    let inertia_scale = ((cfg.drive.gearbox_inertia_in + cfg.drive.gearbox_inertia_out) / 0.2)
        .clamp(0.4, 2.5);
    let c_clutch = 3_800.0 * inertia_scale;
    let h_cool_clutch = 42.0 + 1.8 * car_speed_mps.abs();
    let q_cool_clutch = h_cool_clutch * (state.clutch_temp_k - ambient_temp_k);
    state.clutch_temp_k =
        (state.clutch_temp_k + ((clutch_slip_power_w - q_cool_clutch) / c_clutch) * dt)
            .clamp(ambient_temp_k, 720.0);
    if state.clutch_temp_k > 473.15 && clutch_slip_power_w > 1_500.0 {
        let hot_factor = ((state.clutch_temp_k - 473.15) / 150.0).clamp(0.05, 2.0);
        let wear = (clutch_slip_power_w * 2.4e-7 * hot_factor * dt) / inertia_scale;
        damage.clutch_health = (damage.clutch_health - wear).clamp(0.0, 1.0);
    }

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
    let center_active_lock_nm =
        if damage.hydraulics_intact && cfg.drive.center_diff.kind == DiffType::Active {
            let map = if left_foot_braking {
                cfg.drive
                    .center_diff
                    .lf_active_map
                    .as_ref()
                    .unwrap_or(&cfg.drive.center_diff.active_map)
            } else {
                &cfg.drive.center_diff.active_map
            };
            map.evaluate(throttle, brake, car_speed_mps)
                * center_active_gate
                * cfg.drive.center_diff.preload_torque
        } else {
            0.0
        };
    let front_active_lock_nm =
        if damage.hydraulics_intact && cfg.drive.front_diff.kind == DiffType::Active {
            cfg.drive
                .front_diff
                .active_map
                .evaluate(throttle, brake, car_speed_mps)
                * front_active_gate
                * cfg.drive.front_diff.preload_torque
        } else {
            0.0
        };
    let rear_active_lock_nm =
        if damage.hydraulics_intact && cfg.drive.rear_diff.kind == DiffType::Active {
            cfg.drive
                .rear_diff
                .active_map
                .evaluate(throttle, brake, car_speed_mps)
                * rear_active_gate
                * cfg.drive.rear_diff.preload_torque
        } else {
            0.0
        };

    // 9. Two-layer brake thermal, temperature COF fade, pad wear, and Spool transfer (evaluated
    //    before differential reaction-torque reconstruction matching `NGP.dll!0x10048e00`).
    let wheel_brake_torque_max = step_brakes_and_thermal(
        cfg,
        state,
        wheel_omega,
        car_speed_mps,
        ambient_temp_k,
        brake,
        handbrake,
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

    let wheel_drive_torque = match cfg.drive.drivetrain {
        DrivetrainType::Fwd => {
            let (lf, rf) = split_axle_torque(
                cfg.drive.front_diff,
                front_active_lock_nm,
                gearbox_out_torque,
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
            let (lb, rb) = split_axle_torque(
                cfg.drive.rear_diff,
                rear_active_lock_nm,
                gearbox_out_torque,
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
            let mut center = cfg.drive.center_diff;
            if hb_decoupled {
                center.kind = DiffType::Open;
                center.preload_torque = 0.0;
            }
            let rear_share = cfg.drive.center_torque_split_rear;
            let front_share = 1.0 - rear_share;
            let transfer = diff_lock_torque(
                center,
                state.center_diff_lock_nm,
                gearbox_out_torque,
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
                cfg.drive.front_diff,
                front_active_lock_nm,
                front_t,
                wheel_omega[0],
                wheel_omega[1],
                front_rx,
                engine_max_tq,
                torque_ref * 0.5,
                i_red_front,
                dt,
            );
            let (lb, rb) = split_axle_torque(
                cfg.drive.rear_diff,
                rear_active_lock_nm,
                rear_t,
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

    DrivetrainOutput {
        engine_omega: state.engine_omega,
        engine_rpm: state.engine_omega * RPM_PER_RAD_PER_SEC,
        engine_torque_nm,
        boost_bar: state.boost_bar,
        wheel_drive_torque,
        wheel_brake_torque_max,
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

#[must_use]
pub fn step_drivetrain(cfg: &CarPhysicsConfig, input: DrivetrainStepInput) -> DrivetrainOutput {
    let mut state = PowertrainState::new(cfg);
    state.engine_omega = input.engine_omega;
    state.current_gear = input.gear_idx;
    state.target_gear = input.gear_idx;
    if cfg.engine.is_turbo {
        state.turbo_spool = 1.0;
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
        assert_eq!(rt.wheel_axial_damage, dmg.wheel_axial_damage);
        assert_eq!(rt.hub_damage, dmg.hub_damage);
        assert_eq!(rt.deform_zones, dmg.deform_zones);
        assert!(rt.deform_revision > 0);
        assert_eq!(rt.panel_detached, dmg.panel_detached);
        assert!((rt.windshield_damage - dmg.windshield_damage).abs() < 1e-5);
        assert_eq!(rt.headlight_damage, dmg.headlight_damage);

        // Separate hydrolocked case (engine killed while oil/block/cylinders remain above kill thresholds).
        let hydro = VehicleDamageState {
            hydrolocked: true,
            ..VehicleDamageState::default()
        };
        let hydro_rt = VehicleDamageState::from_rpl_damage_snapshot(
            &RplDamageSnapshot::parse(&hydro.to_rpl_damage_snapshot().encode()).unwrap(),
        );
        assert!(hydro_rt.hydrolocked);
        assert!(!hydro_rt.is_engine_alive());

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
        assert!(dmg.gearbox_health < 1.0);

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
        assert!(dmg.gearbox_health < 1.0);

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
        assert!(dmg_rev.gearbox_health < 1.0);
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
            dmg_with.starter_health < 1.0,
            "RP2-2: faded starter assist must drain starter_health"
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

        // D2-9: per-gear `gear_health` accounting:
        // (a) `reject_reverse_shift` must not double-penalize `gearbox_health` below `min(gear_health)`,
        // (b) stripping Reverse must not slow healthy forward gear shifts (`gear_health[target_gear]`),
        // (c) single-gear dog-ring crunch must not overwrite `.rpl` `gearbox_oil_health`.
        let mut dmg_d29 = VehicleDamageState::default();
        dmg_d29.gear_health[4] = 0.50;
        dmg_d29.sync_gearbox_health_from_gears();
        let mut pt_d29 = PowertrainState::new(&cfg_light);
        pt_d29.reject_reverse_shift(&mut dmg_d29, false, false);
        assert!((dmg_d29.gear_health[0] - 0.92).abs() < 1e-6);
        assert!(
            (dmg_d29.gearbox_health - 0.50).abs() < 1e-6,
            "reject_reverse_shift must sync gearbox_health=min(gear_health)=0.50, not double-subtract to 0.42 (got {})",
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
                let cruise_omega = 5_000.0 * RAD_PER_SEC_PER_RPM;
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
                for _ in 0..16_000 {
                    // Keep block alive and RPM steady during controlled 160 s thermal durability soak.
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
        cfg.drive.center_diff.active_map = full_lock_map.clone();
        cfg.drive.front_diff.kind = DiffType::Active;
        cfg.drive.front_diff.preload_torque = 600.0;
        cfg.drive.front_diff.active_map = full_lock_map.clone();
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
    fn stage1b2_l19_coolant_boiloff_clamps_liquid_temp_at_393_15k() {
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
        st.engine_temp_k = 520.0;
        st.engine_coolant_temp_k = 393.1;
        st.engine_coolant_mass_kg = 2.0;
        let mut dmg = VehicleDamageState {
            radiator_damage: 0.9,
            ..VehicleDamageState::default()
        };
        for _ in 0..10 {
            st.engine_temp_k = 520.0;
            step_engine_cooling(&cfg, &mut st, &mut dmg, 250_000.0, 293.15, true, 1.0, 5.0, 0.1);
            assert!(
                st.engine_coolant_mass_kg > 0.5,
                "expected liquid coolant remaining during short boil test"
            );
            assert!(
                st.engine_coolant_temp_k <= 393.15 + 1e-4,
                "RBR!0x0052e400 must clamp liquid coolant temp at 393.15 K while liquid remains, got {}",
                st.engine_coolant_temp_k
            );
        }
        assert!(
            st.engine_coolant_mass_kg < 1.99,
            "excess heat above 393.15 K must boil off liquid coolant mass (got {})",
            st.engine_coolant_mass_kg
        );
    }
}
