//! Binary-exact 64-zone chassis damage propagation graph, static zone-to-component binding table,
//! LCG impact jitter, difficulty scaling, and catastrophic engine-kill solver.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` (`rbr_sse_non4gb`) and `Plugins/NGP.dll`
//! (`ngp_dll`, NGP 7.5 rev 779):
//! - `rbr:0x004ebfb0`, `0x004f1000`: difficulty tier scaling (`Off / Safe / Reduced / Realistic`).
//! - `rbr:0x004ed370`: 57-edge directed zone adjacency graph (23 deform + 34 damage edges) and
//!   11 `catastrophic_weight = 1.0` overrides (all other 53 zones `0.5`).
//! - `rbr:0x004ef910`, `0x004ef720`: 69 static component bindings across 44 zones dispatching 25
//!   active callbacks (`0x004ec660..0x004ed300`, `0x004ef5f0`) plus 2 no-op stubs (`0x004ed2f0`, `0x004ed300`).
//! - `rbr:0x004ec560`: retail LCG (`seed * 0x0200_0081 - 0x19dc_0be3`, `[0.9, 1.1]` jitter).
//! - `rbr:0x004edee0`: monotonic 64-zone deformation with Stage A short-circuit `||` at `0x004edf66`
//!   (optional Stage B full propagation via `VehicleDamageState::stage_b_deform_propagate_all`).
//! - `rbr:0x004ef680`: catastrophic engine kill (`11_000 * mass_scale`) with 5% fire chance.
//! - `rbr:0x004f12a0`, `0x004ec140`: `CCarDamageHandler::ApplyImpact` & `0.08x` glancing wrapper.
//! - `ngp:0x100b79b0`, `0x100b7f20`, `0x100b8080`: `mass_scale = 0.000714 * car_mass_kg`.

use rbr_formats::sgc::SgcDetachablePanelKind;

use crate::body_collision::NGP_DAMAGE_REF_INV_MASS;
use crate::drivetrain::VehicleDamageState;

/// Default retail per-zone deformation sensitivity (`rbr_sse_non4gb:0x0073920c = 0.0005f`).
pub const BASE_DEFORM_FACTOR: f32 = 0.000_5;

/// Vanilla catastrophic engine-kill threshold at reference mass (`rbr_sse_non4gb:0x004f13a7 = 11000.0f`).
pub const BASE_CATASTROPHIC_THRESH_NS: f32 = 11_000.0;

/// Vanilla `CSigCarDamage` audio/visual signal threshold (`rbr_sse_non4gb:0x004f13d3 = 500.0f`).
pub const BASE_SIGNAL_THRESH_NS: f32 = 500.0;

/// Glancing / scrape impulse multiplier (`rbr_sse_non4gb:0x004ec140`, `0x00739020 = 0.08f`).
pub const SCRAPE_IMPULSE_SCALE: f32 = 0.08;

/// Retail damage difficulty tier (`CCarDamageHandler+0x3df0`, `rbr_sse_non4gb:0x004ebfb0`, `0x004f1000`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum DamageDifficulty {
    Off = 0,
    Safe = 1,
    Reduced = 2,
    Realistic = 3,
}

impl DamageDifficulty {
    /// Converts a raw tier (`0..=3`, clamping larger values to `Realistic`).
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Off,
            1 => Self::Safe,
            2 => Self::Reduced,
            _ => Self::Realistic,
        }
    }

    /// Primary chassis/component impulse multiplier (`rbr_sse_non4gb:0x004ebfb0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ebfb0
    #[must_use]
    pub const fn damage_scale(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Safe => 0.2,
            Self::Reduced => 0.7,
            Self::Realistic => 1.0,
        }
    }

    /// Wheel suspension damage multiplier (`rbr_sse_non4gb:0x004f1000`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f1000
    #[must_use]
    pub const fn wheel_scale(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Safe => 0.5,
            Self::Reduced => 0.8,
            Self::Realistic => 1.0,
        }
    }

    /// Shock absorber fade multiplier (`rbr_sse_non4gb:0x004f1000`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f1000
    #[must_use]
    pub const fn shock_scale(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Safe => 0.5,
            Self::Reduced => 0.95,
            Self::Realistic => 1.0,
        }
    }

    /// Drivetrain damage multiplier (`rbr_sse_non4gb:0x004f1000`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f1000
    #[must_use]
    pub const fn drive_scale(self) -> f32 {
        match self {
            Self::Off => 0.0,
            Self::Safe => 0.2,
            Self::Reduced => 0.6,
            Self::Realistic => 1.0,
        }
    }

    /// Whether catastrophic engine kill (`0x004ef680`) is armed (`+0x3ab0`, `Realistic` only).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f1000, rbr_sse_non4gb:0x004ef680
    #[must_use]
    pub const fn catastrophic_enabled(self) -> bool {
        matches!(self, Self::Realistic)
    }
}

/// All 11 zones whose `catastrophic_weight` is overridden from `0.5` to `1.0`
/// (`rbr_sse_non4gb:0x004ed7e8..0x004ed840`).
pub const CATASTROPHIC_WEIGHT_ONE_ZONES: [u8; 11] = [1, 7, 8, 9, 10, 11, 12, 13, 14, 26, 27];

/// Returns the retail `catastrophic_weight` for zone `zone` (`1.0` on the 11 nose/tail/underbody
/// zones, `0.5` on all other zones; `rbr_sse_non4gb:0x004ef450`, `0x004ed7e8..0x004ed840`).
///
/// Provenance: rbr_sse_non4gb:0x004ed370, rbr_sse_non4gb:0x004ef450
#[must_use]
pub const fn zone_catastrophic_weight(zone: u8) -> f32 {
    match zone {
        1 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 26 | 27 => 1.0,
        _ => 0.5,
    }
}

/// Returns the exact deform-neighbor `(weight, target_zone)` list for `zone`
/// (23 directed edges total across zones `1, 7, 8, 9, 10, 11`; `rbr_sse_non4gb:0x004ed370`).
///
/// Provenance: rbr_sse_non4gb:0x004ed370
#[must_use]
pub const fn zone_deform_neighbors(zone: u8) -> &'static [(f32, u8)] {
    match zone {
        1 => &[(0.7, 13), (0.7, 11), (0.7, 8), (0.5, 10)],
        7 => &[(0.7, 12), (0.7, 9), (0.7, 8), (0.5, 10)],
        8 => &[(0.7, 14), (0.7, 10), (0.4, 7), (0.4, 1)],
        9 => &[(0.7, 7), (0.5, 10), (0.5, 26), (0.4, 8)],
        10 => &[(0.7, 8), (0.3, 9), (0.3, 11)],
        11 => &[(0.7, 1), (0.5, 10), (0.5, 27), (0.4, 8)],
        _ => &[],
    }
}

/// Returns the exact damage-neighbor `(weight, target_zone)` list for `zone`
/// (34 directed edges total across zones `1, 7..=11, 21..=27`; `rbr_sse_non4gb:0x004ed370`).
///
/// Provenance: rbr_sse_non4gb:0x004ed370
#[must_use]
pub const fn zone_damage_neighbors(zone: u8) -> &'static [(f32, u8)] {
    match zone {
        1 => &[(0.3, 5), (0.3, 6), (0.3, 54)],
        7 => &[(0.3, 11), (0.3, 10), (0.3, 50)],
        8 => &[(0.3, 7), (0.3, 8), (0.3, 9)],
        9 => &[(0.3, 11), (0.3, 10), (0.3, 50)],
        10 => &[(0.3, 52), (0.3, 54), (0.3, 32), (0.3, 33)],
        11 => &[(0.3, 5), (0.3, 6), (0.3, 54)],
        21 => &[(0.6, 34)],
        22 => &[(0.4, 34)],
        23 => &[(0.4, 34)],
        24 => &[(0.4, 30), (0.1, 28), (0.4, 19)],
        25 => &[(0.4, 31), (0.1, 29), (0.4, 19)],
        26 => &[(0.3, 20), (0.1, 26), (0.3, 24)],
        27 => &[(0.3, 16), (0.1, 27), (0.3, 25)],
        _ => &[],
    }
}

/// Retail 29-case damage callback switch table (`rbr_sse_non4gb:0x004ef720` / `0x004ef898`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DamageCallbackKind {
    /// Case 0 (`0x004ec660`): radiator puncture damage (`diff >= 2`, cap `0.6`/`0.9`).
    Radiator = 0,
    /// Case 1 (`0x004ed020`): gearbox oil loss (`diff >= 2`, floor `0.4`/`0.0`).
    GearboxOil = 1,
    /// Case 2 (`0x004ef5f0`): sequential gear actuator break (`diff >= 2`, speech 8, ring `0x02`).
    GearActuator = 2,
    /// Case 3 (`0x004ec720`): turbo hosing damage.
    TurboHosing = 3,
    /// Case 4 (`0x004ec7b0`): differential break (`part_idx = 0..3`: Front/Center/Rear).
    DiffBreak = 4,
    /// Case 5 (`0x004ecfa0`): 4-segment windshield break (`diff >= 2`, `part_idx = 0..4`).
    Windshield4 = 5,
    /// Case 6 (`0x004ecfe0`): 5-segment windshield break (`part_idx = 0..5`).
    Windshield5 = 6,
    /// Case 7 (`0x004ecaa0`): hinged panel detach (`part_idx = 0..4`, ONLY if already unlocked).
    HingedDetach = 7,
    /// Case 8 (`0x004ecb20`): hinged panel unlock (unscales `damage_scale`; `diff >= 2` iff `part_idx == 2` Bonnet).
    HingedUnlock = 8,
    /// Case 9 (`0x004ed2f0`): no-op stub.
    NoOp9 = 9,
    /// Case 10 (`0x004eca00`): wheel top-mount deformation (`part_idx = 0..4`: LF/RF/LB/RB).
    WheelTopMount = 10,
    /// Case 11 (`0x004ec820`): starter motor break (`diff >= 2`).
    Starter = 11,
    /// Case 12 (`0x004ed300`): no-op stub (bound to zone 10).
    NoOp12 = 12,
    /// Case 13 (`0x004ec9a0`): brake hydraulic circuit break.
    BrakeCircuit = 13,
    /// Case 14 (`0x004ec890`): engine oil pump wear (`diff >= 2`).
    OilPump = 14,
    /// Case 15 (`0x004ec930`): water pump break (`diff >= 2`).
    WaterPump = 15,
    /// Case 16 (`0x004eceb0`): clutch health clamp to `0.30` (`diff >= 2`).
    ClutchClamp = 16,
    /// Case 17 (`0x004ecf20`): corner driveshaft break (`part_idx = 0..4`: LF/RF/LB/RB).
    DriveshaftBreak = 17,
    /// Case 19 (`0x004ecbb0`): front headlight glass lamp bank (`+0x3b60`, `part_idx = 0/1`).
    LightFrontGlass = 19,
    /// Case 20 (`0x004ecc30`): front headlight bulb lamp bank (`+0x3b40`, `part_idx = 0/1`).
    LightFrontBulb = 20,
    /// Case 21 (`0x004ecd30`): rear tail/brake lamp bank (`+0x3b80`, `part_idx = 0/1`).
    LightRearTail = 21,
    /// Case 22 (`0x004ecdb0`): rear lamp bank 2 (`+0x3bc0`, `part_idx = 0/1`).
    LightRearBank2 = 22,
    /// Case 24 (`0x004ece30`): front auxiliary/extra lamp bank (`+0x3be0`, `part_idx = 0/1`).
    LightFrontExtra = 24,
    /// Case 25 (`0x004ed160`): oil cooler damage (`diff >= 2`).
    OilCooler = 25,
    /// Case 26 (`0x004ed0f0`): active diff hydraulics break.
    Hydraulics = 26,
    /// Case 27 (`0x004ed200`): mounted panel 2-stage loosen/detach (unscales `damage_scale`; `0=FrontBumper, 1=RearBumper, 2=RearWing`).
    MountedPanel2Stage = 27,
    /// Case 28 (`0x004eccb0`): rear reverse lamp bank (`+0x3ba0`, `part_idx = 0/1`).
    LightRearReverse = 28,
}

impl DamageCallbackKind {
    /// Resolves a retail switch case ID (`0..=28`) into a callback (`rbr_sse_non4gb:0x004ef720`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ef720
    #[must_use]
    pub const fn from_case_id(id: u8) -> Option<Self> {
        match id {
            0 => Some(Self::Radiator),
            1 => Some(Self::GearboxOil),
            2 => Some(Self::GearActuator),
            3 => Some(Self::TurboHosing),
            4 => Some(Self::DiffBreak),
            5 => Some(Self::Windshield4),
            6 => Some(Self::Windshield5),
            7 => Some(Self::HingedDetach),
            8 => Some(Self::HingedUnlock),
            9 => Some(Self::NoOp9),
            10 => Some(Self::WheelTopMount),
            11 => Some(Self::Starter),
            12 => Some(Self::NoOp12),
            13 => Some(Self::BrakeCircuit),
            14 => Some(Self::OilPump),
            15 => Some(Self::WaterPump),
            16 => Some(Self::ClutchClamp),
            17 => Some(Self::DriveshaftBreak),
            19 => Some(Self::LightFrontGlass),
            20 => Some(Self::LightFrontBulb),
            21 => Some(Self::LightRearTail),
            22 => Some(Self::LightRearBank2),
            24 => Some(Self::LightFrontExtra),
            25 => Some(Self::OilCooler),
            26 => Some(Self::Hydraulics),
            27 => Some(Self::MountedPanel2Stage),
            28 => Some(Self::LightRearReverse),
            _ => None,
        }
    }
}

/// One static zone-to-component binding (`ZoneCallbackTable` entry, `rbr_sse_non4gb:0x004ef910`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ZoneBinding {
    pub cb: DamageCallbackKind,
    pub threshold_ns: f32,
    pub slope: f32,
    pub part_idx: u8,
}

macro_rules! zb {
    ($cb:expr, $t:expr, $s:expr, $p:expr) => {
        ZoneBinding {
            cb: $cb,
            threshold_ns: $t,
            slope: $s,
            part_idx: $p,
        }
    };
}

/// Returns all static component bindings registered on `zone` (`0..64`) by
/// `rbr_sse_non4gb:0x004ef910` (exact total = 69 bindings across 44 zones).
///
/// Provenance: rbr_sse_non4gb:0x004ef910, rbr_sse_non4gb:0x004ef720
#[must_use]
pub const fn zone_bindings(zone: u8) -> &'static [ZoneBinding] {
    use DamageCallbackKind as Cb;
    match zone {
        2 => &[zb!(Cb::MountedPanel2Stage, 4000.0, 1.0, 0)],
        3 => &[zb!(Cb::MountedPanel2Stage, 4000.0, 1.0, 0)],
        5 => &[
            zb!(Cb::LightFrontBulb, 50.0, 1.0, 1),
            zb!(Cb::LightFrontGlass, 50.0, 1.0, 1),
            zb!(Cb::MountedPanel2Stage, 2500.0, 1.0, 0),
        ],
        6 => &[
            zb!(Cb::Radiator, 2000.0, 0.0002, 0),
            zb!(Cb::WaterPump, 3000.0, 1.0, 0),
        ],
        7 => &[zb!(Cb::Radiator, 1500.0, 0.0002, 0)],
        8 => &[
            zb!(Cb::Radiator, 1500.0, 0.0002, 0),
            zb!(Cb::GearboxOil, 2000.0, 0.0001, 0),
            zb!(Cb::Starter, 3000.0, 1.0, 0),
        ],
        9 => &[
            zb!(Cb::Radiator, 1500.0, 0.0002, 0),
            zb!(Cb::GearboxOil, 2000.0, 0.0001, 0),
            zb!(Cb::GearActuator, 3000.0, 1.0, 0),
        ],
        10 => &[
            zb!(Cb::Radiator, 2000.0, 0.0002, 0),
            zb!(Cb::NoOp12, 3000.0, 1.0, 0),
            zb!(Cb::OilPump, 5000.0, 1.0, 0),
        ],
        11 => &[
            zb!(Cb::LightFrontBulb, 50.0, 1.0, 0),
            zb!(Cb::LightFrontGlass, 50.0, 1.0, 0),
            zb!(Cb::MountedPanel2Stage, 2500.0, 1.0, 0),
        ],
        12 => &[
            zb!(Cb::LightRearTail, 50.0, 1.0, 0),
            zb!(Cb::LightRearBank2, 50.0, 1.0, 0),
            zb!(Cb::LightRearReverse, 50.0, 1.0, 0),
            zb!(Cb::MountedPanel2Stage, 2000.0, 1.0, 1),
        ],
        13 => &[
            zb!(Cb::LightRearTail, 50.0, 1.0, 1),
            zb!(Cb::LightRearBank2, 50.0, 1.0, 1),
            zb!(Cb::LightRearReverse, 50.0, 1.0, 1),
            zb!(Cb::MountedPanel2Stage, 800.0, 1.0, 2),
        ],
        14 => &[zb!(Cb::MountedPanel2Stage, 800.0, 1.0, 2)],
        15 => &[zb!(Cb::MountedPanel2Stage, 2000.0, 1.0, 1)],
        16 => &[zb!(Cb::WheelTopMount, 3000.0, 0.00015, 1)],
        17 => &[zb!(Cb::HingedDetach, 8000.0, 1.0, 1)],
        18 => &[zb!(Cb::HingedUnlock, 8000.0, 1.0, 1)],
        19 => &[zb!(Cb::WheelTopMount, 3000.0, 0.00015, 3)],
        20 => &[zb!(Cb::WheelTopMount, 3000.0, 0.00015, 0)],
        21 => &[zb!(Cb::HingedDetach, 8000.0, 1.0, 0)],
        22 => &[zb!(Cb::HingedUnlock, 8000.0, 1.0, 0)],
        23 => &[zb!(Cb::WheelTopMount, 3000.0, 0.00015, 2)],
        26 => &[
            zb!(Cb::DriveshaftBreak, 2000.0, 1.0, 0),
            zb!(Cb::BrakeCircuit, 3000.0, 0.0005, 0),
        ],
        27 => &[
            zb!(Cb::DriveshaftBreak, 2000.0, 1.0, 1),
            zb!(Cb::BrakeCircuit, 3000.0, 0.0005, 1),
        ],
        28 => &[
            zb!(Cb::DriveshaftBreak, 2000.0, 1.0, 2),
            zb!(Cb::BrakeCircuit, 3000.0, 0.0005, 2),
        ],
        29 => &[
            zb!(Cb::DriveshaftBreak, 2000.0, 1.0, 3),
            zb!(Cb::BrakeCircuit, 3000.0, 0.0005, 3),
        ],
        32 => &[
            zb!(Cb::DiffBreak, 1400.0, 1.0, 0),
            zb!(Cb::GearboxOil, 1000.0, 0.0002, 0),
            zb!(Cb::GearActuator, 3000.0, 1.0, 0),
            zb!(Cb::ClutchClamp, 3000.0, 1.0, 0),
        ],
        33 => &[
            zb!(Cb::DiffBreak, 1400.0, 1.0, 1),
            zb!(Cb::GearboxOil, 1000.0, 0.0002, 0),
        ],
        34 => &[zb!(Cb::DiffBreak, 1400.0, 1.0, 2)],
        36 => &[zb!(Cb::Windshield4, 100.0, 1.0, 0)],
        37 => &[zb!(Cb::Windshield4, 100.0, 1.0, 1)],
        38 => &[zb!(Cb::Windshield4, 100.0, 1.0, 2)],
        39 => &[zb!(Cb::Windshield4, 100.0, 1.0, 3)],
        41 => &[zb!(Cb::MountedPanel2Stage, 800.0, 1.0, 2)],
        42 => &[zb!(Cb::HingedUnlock, 10000.0, 1.0, 2)],
        43 => &[zb!(Cb::HingedDetach, 10000.0, 1.0, 2)],
        44 => &[zb!(Cb::Windshield5, 10.0, 1.0, 0)],
        45 => &[zb!(Cb::Windshield5, 10.0, 1.0, 1)],
        46 => &[zb!(Cb::Windshield5, 10.0, 1.0, 2)],
        47 => &[zb!(Cb::Windshield5, 10.0, 1.0, 3)],
        48 => &[zb!(Cb::Windshield5, 10.0, 1.0, 4)],
        50 => &[zb!(Cb::ClutchClamp, 3000.0, 1.0, 0)],
        51 => &[zb!(Cb::GearboxOil, 1500.0, 0.0001, 0)],
        52 => &[zb!(Cb::GearboxOil, 1500.0, 0.0001, 0)],
        53 => &[zb!(Cb::GearboxOil, 1500.0, 0.0001, 0)],
        _ => &[],
    }
}

/// Computes NGP 7.5 rev 779's car-mass damage scale `0.000714 * car_mass_kg`
/// (`ngp_dll:0x100b79b0`, `0x100b7f20`, `0x100b8080`).
///
/// Provenance: ngp_dll:0x100b79b0, ngp_dll:0x100b7f20, ngp_dll:0x100b8080
#[must_use]
pub fn damage_mass_scale(car_mass_kg: f32) -> f32 {
    if car_mass_kg.is_finite() && car_mass_kg > 0.0 {
        (car_mass_kg * NGP_DAMAGE_REF_INV_MASS).max(1.0e-3)
    } else {
        1.0
    }
}

/// Exact retail LCG uniform draw in `[0.0, 1.0]` (`rbr_sse_non4gb:0x004ec560`, `0x004ebd70`).
#[must_use]
pub fn damage_lcg_unit(seed: &mut u32) -> f32 {
    *seed = seed.wrapping_mul(0x0200_0081).wrapping_sub(0x19dc_0be3);
    (*seed % 0x1_86a1) as f32 * 1.0e-5
}

/// Exact retail impact jitter in `[0.9, 1.1]` (`rbr_sse_non4gb:0x004ec560`).
///
/// Provenance: rbr_sse_non4gb:0x004ec560
#[must_use]
pub fn damage_lcg_jitter(seed: &mut u32) -> f32 {
    0.9_f32 + 0.200_000_05_f32 * damage_lcg_unit(seed)
}

/// Unscales a difficulty-scaled impulse back to raw N·s (`rbr_sse_non4gb:0x004ec630`), used by
/// hinged-panel unlock (case 8) and mounted-panel 2-stage detach (case 27).
///
/// Provenance: rbr_sse_non4gb:0x004ec630
#[must_use]
pub fn unscale_by_damage_scale(scaled_impulse_ns: f32, difficulty: DamageDifficulty) -> f32 {
    let s = difficulty.damage_scale();
    if s > 0.0 { scaled_impulse_ns / s } else { 0.0 }
}

fn update_single_deform_zone(damage: &mut VehicleDamageState, zone: usize, raw: f32) -> bool {
    if zone == 0 || zone >= 64 || !raw.is_finite() {
        return false;
    }
    if raw > damage.deform_raw[zone] {
        damage.deform_raw[zone] = raw;
        if damage.deform_zones[zone] < 1.0 {
            damage.deform_zones[zone] = raw.min(1.0);
            damage.deform_revision = damage.deform_revision.wrapping_add(1);
        }
        true
    } else {
        false
    }
}

/// Accumulates monotonic plastic body deformation on `zone` and its `deform_neighbors`
/// (`rbr_sse_non4gb:0x004edee0`), reproducing retail's C++ short-circuit `||` at `0x004edf66`:
/// neighbor propagation only executes when the primary zone (and earlier neighbors) failed to
/// exceed their previous `deform_raw`.
///
/// Provenance: rbr_sse_non4gb:0x004edee0
pub fn accumulate_deform_zone(
    damage: &mut VehicleDamageState,
    zone: u8,
    raw_impulse_ns: f32,
    mass_scale: f32,
) -> bool {
    if zone == 0 || zone >= 64 || !raw_impulse_ns.is_finite() || raw_impulse_ns <= 0.0 {
        return false;
    }
    let ms = if mass_scale.is_finite() && mass_scale > 0.0 {
        mass_scale
    } else {
        1.0
    };
    let deform_factor = BASE_DEFORM_FACTOR / ms;
    let raw = deform_factor * raw_impulse_ns;
    let mut any_updated = update_single_deform_zone(damage, usize::from(zone), raw);
    for &(weight, nb_zone) in zone_deform_neighbors(zone) {
        if nb_zone == 0 {
            break;
        }
        if !any_updated {
            // Exact retail binary short-circuit (`0x004edf66: test eax, eax; jne 0x4edfb7`).
            any_updated = update_single_deform_zone(damage, usize::from(nb_zone), weight * raw);
        }
    }
    any_updated
}

const fn hinged_panel_from_part(part_idx: u8) -> Option<SgcDetachablePanelKind> {
    match part_idx {
        0 => Some(SgcDetachablePanelKind::DoorLeft),
        1 => Some(SgcDetachablePanelKind::DoorRight),
        2 => Some(SgcDetachablePanelKind::Bonnet),
        3 => Some(SgcDetachablePanelKind::Exhaust),
        _ => None,
    }
}

const fn mounted_panel_from_part(part_idx: u8) -> Option<SgcDetachablePanelKind> {
    match part_idx {
        0 => Some(SgcDetachablePanelKind::FrontBumper),
        1 => Some(SgcDetachablePanelKind::RearBumper),
        2 => Some(SgcDetachablePanelKind::RearWing),
        _ => None,
    }
}

/// Executes one retail component damage callback (`rbr_sse_non4gb:0x004ec660..0x004ed300`, `0x004ef5f0`).
///
/// Returns the `CSigCarDamage` event code (`0..=5`) and appends any newly detached panel to
/// `newly_detached`.
///
/// Provenance: rbr_sse_non4gb:0x004ec660, rbr_sse_non4gb:0x004ec720, rbr_sse_non4gb:0x004ec7b0,
/// rbr_sse_non4gb:0x004ec820, rbr_sse_non4gb:0x004ec890, rbr_sse_non4gb:0x004ec930,
/// rbr_sse_non4gb:0x004ec9a0, rbr_sse_non4gb:0x004eca00, rbr_sse_non4gb:0x004ecaa0,
/// rbr_sse_non4gb:0x004ecb20, rbr_sse_non4gb:0x004ecbb0, rbr_sse_non4gb:0x004ecc30,
/// rbr_sse_non4gb:0x004eccb0, rbr_sse_non4gb:0x004ecd30, rbr_sse_non4gb:0x004ecdb0,
/// rbr_sse_non4gb:0x004ece30, rbr_sse_non4gb:0x004eceb0, rbr_sse_non4gb:0x004ecf20,
/// rbr_sse_non4gb:0x004ecfa0, rbr_sse_non4gb:0x004ecfe0, rbr_sse_non4gb:0x004ed020,
/// rbr_sse_non4gb:0x004ed0f0, rbr_sse_non4gb:0x004ed160, rbr_sse_non4gb:0x004ed200,
/// rbr_sse_non4gb:0x004ed2f0, rbr_sse_non4gb:0x004ed300, rbr_sse_non4gb:0x004ef5f0
pub fn execute_damage_callback(
    damage: &mut VehicleDamageState,
    cb: DamageCallbackKind,
    imp: f32,
    threshold: f32,
    slope: f32,
    part_idx: u8,
    newly_detached: &mut Vec<SgcDetachablePanelKind>,
) -> u8 {
    let diff = DamageDifficulty::from_u8(damage.damage_difficulty);
    let diff_u8 = diff as u8;
    match cb {
        DamageCallbackKind::Radiator => {
            if diff_u8 >= 2 && imp > threshold {
                let cap = if diff_u8 >= 3 { 0.9 } else { 0.6 };
                let next = (damage.radiator_damage + (imp - threshold) * slope).min(cap);
                if next > damage.radiator_damage {
                    damage.radiator_damage = next;
                    damage.push_damage_ring_event(0x00, part_idx);
                }
            }
            0
        }
        DamageCallbackKind::GearboxOil => {
            let floor = if diff_u8 >= 3 { 0.0 } else { 0.4 };
            if diff_u8 >= 2 && imp > threshold && damage.gearbox_oil_health > floor {
                let next = (damage.gearbox_oil_health - (imp - threshold) * slope).max(floor);
                damage.gearbox_oil_health = next;
                damage.gearbox_health = damage.gearbox_health.min(next);
                damage.push_damage_ring_event(0x01, part_idx);
                return 5;
            }
            0
        }
        DamageCallbackKind::GearActuator => {
            if diff_u8 >= 2 && imp > threshold && damage.gear_actuator_intact {
                damage.gear_actuator_intact = false;
                damage.last_damage_speech_code = Some(8);
                damage.push_damage_ring_event(0x02, part_idx);
            }
            0
        }
        DamageCallbackKind::TurboHosing => {
            if imp > threshold {
                let next = (damage.turbo_hosing_damage + (imp - threshold) * slope).min(1.0);
                if next > damage.turbo_hosing_damage {
                    damage.turbo_hosing_damage = next;
                    damage.push_damage_ring_event(0x03, part_idx);
                }
            }
            0
        }
        DamageCallbackKind::DiffBreak => {
            let p = usize::from(part_idx);
            if p < 3 && imp > threshold && damage.diff_intact[p] {
                damage.diff_intact[p] = false;
                damage.push_damage_ring_event(0x04, part_idx);
            }
            0
        }
        DamageCallbackKind::Windshield4 => {
            let p = usize::from(part_idx);
            if diff_u8 >= 2 && p < 4 && imp > threshold && damage.windshield_4[p] {
                damage.windshield_4[p] = false;
                damage.sync_windshield_damage_from_segments();
                return 3;
            }
            0
        }
        DamageCallbackKind::Windshield5 => {
            let p = usize::from(part_idx);
            if p < 5 && imp > threshold && damage.windshield_5[p] {
                damage.windshield_5[p] = false;
                damage.sync_windshield_damage_from_segments();
                return 4;
            }
            0
        }
        DamageCallbackKind::HingedDetach => {
            if imp > threshold
                && let Some(panel) = hinged_panel_from_part(part_idx)
                && damage.panel_state(panel) == 1
            {
                damage.set_panel_state(panel, 2);
                newly_detached.push(panel);
                damage.push_damage_ring_event(0x07, part_idx);
            }
            0
        }
        DamageCallbackKind::HingedUnlock => {
            let raw = unscale_by_damage_scale(imp, diff);
            let allowed = part_idx != 2 || diff_u8 >= 2;
            if allowed
                && raw > threshold
                && let Some(panel) = hinged_panel_from_part(part_idx)
                && damage.panel_state(panel) == 0
            {
                damage.set_panel_state(panel, 1);
                damage.push_damage_ring_event(0x08, part_idx);
            }
            0
        }
        DamageCallbackKind::NoOp9 | DamageCallbackKind::NoOp12 => 0,
        DamageCallbackKind::WheelTopMount => {
            let p = usize::from(part_idx);
            // Exact `RBR!0x004eca00..0x004eca45` (`Case 10`, `A2-O2-1`): lateral collision top-mount
            // damage writes `0x3c08` (`top_mount_damage_side[p]`), not vertical `0x3c04` (`top_mount_damage[p]`).
            if p < 4 && imp > threshold {
                let next = (damage.top_mount_damage_side[p] + (imp - threshold) * slope).min(1.0);
                if next > damage.top_mount_damage_side[p] {
                    damage.top_mount_damage_side[p] = next;
                    damage.push_damage_ring_event(0x0a, part_idx);
                }
            }
            0
        }
        DamageCallbackKind::Starter => {
            if diff_u8 >= 2 && imp > threshold && damage.starter_intact {
                damage.starter_intact = false;
                damage.push_damage_ring_event(0x0b, part_idx);
            }
            0
        }
        DamageCallbackKind::BrakeCircuit => {
            if imp > threshold && damage.brake_circuit_intact {
                damage.brake_circuit_intact = false;
                damage.push_damage_ring_event(0x0d, part_idx);
            }
            0
        }
        DamageCallbackKind::OilPump => {
            if diff_u8 >= 2 && imp > threshold {
                let next = (damage.oil_pump_health - (imp - threshold) * slope).max(0.0);
                if next < damage.oil_pump_health {
                    damage.oil_pump_health = next;
                    damage.push_damage_ring_event(0x0e, part_idx);
                }
            }
            0
        }
        DamageCallbackKind::WaterPump => {
            if diff_u8 >= 2 && imp > threshold && damage.water_pump_intact {
                damage.water_pump_intact = false;
                damage.push_damage_ring_event(0x0f, part_idx);
            }
            0
        }
        DamageCallbackKind::ClutchClamp => {
            if diff_u8 >= 2 && imp > threshold && damage.clutch_health > 0.30 {
                damage.clutch_health = 0.30;
                damage.push_damage_ring_event(0x10, part_idx);
            }
            0
        }
        DamageCallbackKind::DriveshaftBreak => {
            let p = usize::from(part_idx);
            if p < 4 && imp > threshold && damage.driveshaft_intact[p] {
                damage.driveshaft_intact[p] = false;
                damage.push_damage_ring_event(0x11, part_idx);
            }
            0
        }
        DamageCallbackKind::LightFrontGlass => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[1][p] {
                damage.lamp_banks[1][p] = false;
                damage.sync_headlight_damage_from_lamps();
                damage.push_damage_ring_event(0x13, part_idx);
                return 1;
            }
            0
        }
        DamageCallbackKind::LightFrontBulb => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[0][p] {
                damage.lamp_banks[0][p] = false;
                damage.sync_headlight_damage_from_lamps();
                damage.push_damage_ring_event(0x14, part_idx);
                return 1;
            }
            0
        }
        DamageCallbackKind::LightRearTail => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[2][p] {
                damage.lamp_banks[2][p] = false;
                damage.push_damage_ring_event(0x15, part_idx);
                return 2;
            }
            0
        }
        DamageCallbackKind::LightRearReverse => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[3][p] {
                damage.lamp_banks[3][p] = false;
                // Retail `0x004ecd08` pushes ring event `0x15` (shared with rear tail).
                damage.push_damage_ring_event(0x15, part_idx);
                return 2;
            }
            0
        }
        DamageCallbackKind::LightRearBank2 => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[4][p] {
                damage.lamp_banks[4][p] = false;
                damage.push_damage_ring_event(0x16, part_idx);
                return 2;
            }
            0
        }
        DamageCallbackKind::LightFrontExtra => {
            let p = usize::from(part_idx);
            if p < 2 && imp > threshold && damage.lamp_banks[5][p] {
                damage.lamp_banks[5][p] = false;
                damage.push_damage_ring_event(0x18, part_idx);
                return 1;
            }
            0
        }
        DamageCallbackKind::OilCooler => {
            if diff_u8 >= 2 && imp > threshold {
                let next = (damage.oil_cooler_damage + (imp - threshold) * slope).min(1.0);
                if next > damage.oil_cooler_damage {
                    damage.oil_cooler_damage = next;
                    damage.oil_sump_damage = damage.oil_sump_damage.max(next);
                    damage.push_damage_ring_event(0x19, part_idx);
                }
            }
            0
        }
        DamageCallbackKind::Hydraulics => {
            if imp > threshold && damage.hydraulics_intact {
                damage.hydraulics_intact = false;
                damage.push_damage_ring_event(0x1a, part_idx);
                return 5;
            }
            0
        }
        DamageCallbackKind::MountedPanel2Stage => {
            let raw = unscale_by_damage_scale(imp, diff);
            if let Some(panel) = mounted_panel_from_part(part_idx) {
                let cur = damage.panel_state(panel);
                let next = match cur {
                    0 if raw > 2.0 * threshold => 2,
                    0 if raw > threshold => 1,
                    1 if raw > threshold => 2,
                    _ => cur,
                };
                if next != cur {
                    damage.set_panel_state(panel, next);
                    if next == 2 {
                        newly_detached.push(panel);
                    }
                    damage.push_damage_ring_event(0x1b, part_idx);
                }
            }
            0
        }
    }
}

/// Dispatches all static component bindings on `zone` with exact LCG `[0.9, 1.1]` jitter and
/// NGP `mass_scale` threshold scaling (`rbr_sse_non4gb:0x004ec560`, `ngp_dll:0x100b79b0`).
///
/// Provenance: rbr_sse_non4gb:0x004ec560, ngp_dll:0x100b79b0
pub fn dispatch_zone_components(
    damage: &mut VehicleDamageState,
    zone: u8,
    scaled_impulse_ns: f32,
    mass_scale: f32,
    best_weight: &mut f32,
    newly_detached: &mut Vec<SgcDetachablePanelKind>,
) {
    if zone == 0 || zone >= 64 || !scaled_impulse_ns.is_finite() || scaled_impulse_ns <= 0.0 {
        return;
    }
    let ms = if mass_scale.is_finite() && mass_scale > 0.0 {
        mass_scale
    } else {
        1.0
    };
    for &entry in zone_bindings(zone) {
        let jitter = damage_lcg_jitter(&mut damage.damage_rng_seed);
        let j_imp = scaled_impulse_ns * jitter;
        // NGP (`0x100b79b0`) scales callback thresholds by `mass_scale`; slopes are unscaled.
        let thresh = entry.threshold_ns * ms;
        let code = execute_damage_callback(
            damage,
            entry.cb,
            j_imp,
            thresh,
            entry.slope,
            entry.part_idx,
            newly_detached,
        );
        if code != 0 && entry.slope >= *best_weight {
            damage.last_signal_event_code = code;
            damage.last_signal_part_idx = entry.part_idx;
            *best_weight = entry.slope;
        }
    }
}

/// Retail `catastrophic_engine_kill` (`rbr_sse_non4gb:0x004ef680`):
/// when `damage_difficulty == Realistic (3)`, `weighted_scaled_imp > thresh_ns` (`11_000 * mass_scale`),
/// and `engine_alive`, kills the engine/starter/electrical bus and rolls a 5% chance of engine fire.
///
/// Provenance: rbr_sse_non4gb:0x004ef680, ngp_dll:0x100ee0b0
pub fn catastrophic_engine_kill(
    damage: &mut VehicleDamageState,
    weighted_scaled_imp: f32,
    thresh_ns: f32,
) -> bool {
    let diff = DamageDifficulty::from_u8(damage.damage_difficulty);
    if !diff.catastrophic_enabled()
        || !damage.engine_alive
        || !weighted_scaled_imp.is_finite()
        || weighted_scaled_imp <= thresh_ns
    {
        return false;
    }
    damage.engine_alive = false;
    damage.engine_health = 0.0;
    damage.starter_intact = false;
    damage.electrical_intact = false;
    let roll = damage_lcg_unit(&mut damage.damage_rng_seed);
    if roll < 0.05 {
        damage.engine_fire_triggered = true;
    }
    true
}

/// Result summary of one `CCarDamageHandler::ApplyImpact` (`rbr_sse_non4gb:0x004f12a0`) evaluation.
#[derive(Debug, Clone, Default)]
pub struct DamageImpactResult {
    pub did_deform: bool,
    pub emitted_signal: bool,
    pub catastrophic_kill: bool,
    pub newly_detached: Vec<SgcDetachablePanelKind>,
}

/// Retail `CCarDamageHandler::ApplyImpact` (`rbr_sse_non4gb:0x004f12a0`, `ngp_dll:0x100b79b0`):
/// 1. Accumulates unscaled deformation on `def_zone` (+ `deform_neighbors` per `0x004edee0`).
/// 2. If `damage_scale > 0.0`: scales `impulse_ns` by `damage_scale`, dispatches `dmg_zone`
///    bindings and `def_zone`'s `damage_neighbors` bindings with LCG `[0.9, 1.1]` jitter,
///    and tests `catastrophic_engine_kill` against `11_000 * mass_scale`.
/// 3. Emits `CSigCarDamage` whenever `did_deform || impulse_ns > 500 * mass_scale`.
///
/// Provenance: rbr_sse_non4gb:0x004f12a0, rbr_sse_non4gb:0x004edee0, rbr_sse_non4gb:0x004ec560,
/// rbr_sse_non4gb:0x004ef680, ngp_dll:0x100b79b0
pub fn apply_impact_64zone(
    damage: &mut VehicleDamageState,
    dmg_zone: u8,
    def_zone: u8,
    impulse_ns: f32,
    car_mass_kg: f32,
) -> DamageImpactResult {
    let mut result = DamageImpactResult::default();
    if !impulse_ns.is_finite() || impulse_ns <= 0.0 {
        return result;
    }
    let ms = damage_mass_scale(car_mass_kg);
    let diff = DamageDifficulty::from_u8(damage.damage_difficulty);
    let damage_scale = diff.damage_scale();

    if (1..64).contains(&def_zone) {
        result.did_deform = accumulate_deform_zone(damage, def_zone, impulse_ns, ms);
    }

    if damage_scale > 0.0 {
        let scaled_imp = damage_scale * impulse_ns;
        let mut best_weight = 0.0f32;
        damage.last_signal_event_code = 0;
        damage.last_signal_part_idx = 0;

        if (1..64).contains(&dmg_zone) {
            dispatch_zone_components(
                damage,
                dmg_zone,
                scaled_imp,
                ms,
                &mut best_weight,
                &mut result.newly_detached,
            );
        }
        if (1..64).contains(&def_zone) {
            for &(w, nb) in zone_damage_neighbors(def_zone) {
                if (1..64).contains(&nb) {
                    dispatch_zone_components(
                        damage,
                        nb,
                        w * scaled_imp,
                        ms,
                        &mut best_weight,
                        &mut result.newly_detached,
                    );
                }
            }
        }
        // Exact `RBR!0x004f1390..0x004f13bc -> 0x004ef680` (`R1-A2-1`): catastrophic engine kill
        // runs for all valid zones `0..64` (including `def_zone == 0`, whose `catastrophic_weight`
        // is `0.5f`), while keeping `def_zone >= 64` OOB-guarded (`Clio_R3`).
        if def_zone < 64 {
            let cat_imp = zone_catastrophic_weight(def_zone) * scaled_imp;
            result.catastrophic_kill =
                catastrophic_engine_kill(damage, cat_imp, BASE_CATASTROPHIC_THRESH_NS * ms);
        }
    }

    result.emitted_signal = result.did_deform || impulse_ns > BASE_SIGNAL_THRESH_NS * ms;
    result
}

/// Retail `CCarDamageHandler::ScaleImpact0p08` (`rbr_sse_non4gb:0x004ec140`, vtable slot 2):
/// multiplies `impulse_ns` by `0.08` and forwards to [`apply_impact_64zone`].
///
/// Provenance: rbr_sse_non4gb:0x004ec140
pub fn apply_scrape_impact_64zone(
    damage: &mut VehicleDamageState,
    dmg_zone: u8,
    def_zone: u8,
    impulse_ns: f32,
    car_mass_kg: f32,
) -> DamageImpactResult {
    apply_impact_64zone(
        damage,
        dmg_zone,
        def_zone,
        impulse_ns * SCRAPE_IMPULSE_SCALE,
        car_mass_kg,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const REF_MASS_KG: f32 = 1.0 / NGP_DAMAGE_REF_INV_MASS;

    #[test]
    fn retail_64zone_graph_edge_and_binding_counts_match_binary_exact() {
        let deform_edges: usize = (0u8..64).map(|z| zone_deform_neighbors(z).len()).sum();
        let damage_edges: usize = (0u8..64).map(|z| zone_damage_neighbors(z).len()).sum();
        let cat_one_count = (0u8..64)
            .filter(|&z| (zone_catastrophic_weight(z) - 1.0).abs() < 1e-6)
            .count();
        let bound_zones = (0u8..64).filter(|&z| !zone_bindings(z).is_empty()).count();
        let total_bindings: usize = (0u8..64).map(|z| zone_bindings(z).len()).sum();

        assert_eq!(deform_edges, 23, "exact 0x004ed370 deform neighbor edges");
        assert_eq!(damage_edges, 34, "exact 0x004ed370 damage neighbor edges");
        assert_eq!(cat_one_count, 11, "exact 0x004ed7e8 catastrophic=1.0 zones");
        assert_eq!(bound_zones, 44, "exact 0x004ef910 bound zone count");
        assert_eq!(total_bindings, 69, "exact 0x004ef910 static binding count");
    }

    #[test]
    fn deform_0x004edee0_retail_short_circuit_neighbor_propagation() {
        // Retail (`0x004edf66` short-circuit `||`): first hit on zone 8 increases zone 8,
        // so deform neighbors (14, 10, 7, 1) do NOT update on the first hit.
        let mut dmg_a = VehicleDamageState::default();
        assert!(accumulate_deform_zone(&mut dmg_a, 8, 1_500.0, 1.0));
        assert!((dmg_a.deform_zones[8] - 0.75).abs() < 1e-5);
        assert_eq!(dmg_a.deform_zones[14], 0.0, "retail skips neighbor 14 on first hit");
        assert_eq!(dmg_a.deform_zones[10], 0.0, "retail skips neighbor 10 on first hit");

        // Second equal hit fails to beat zone 8's `deform_raw`, so first neighbor (14, w=0.7) updates,
        // and short-circuits before neighbor 10!
        assert!(accumulate_deform_zone(&mut dmg_a, 8, 1_500.0, 1.0));
        assert!((dmg_a.deform_zones[14] - 0.525).abs() < 1e-5);
        assert_eq!(dmg_a.deform_zones[10], 0.0, "retail stops after first updated neighbor");
    }

    #[test]
    fn callbacks_gear_actuator_case2_unscaled_panels_scrape_and_catastrophic_fire() {
        // 1. Case 2 (`0x004ef5f0`): Zone 9 hit > 3000 N·s breaks gear actuator + emits speech 8 + ring 0x02!
        let mut dmg = VehicleDamageState::default();
        assert!(dmg.gear_actuator_intact);
        let _ = apply_impact_64zone(&mut dmg, 9, 9, 4_000.0, REF_MASS_KG);
        assert!(!dmg.gear_actuator_intact, "0x004ef5f0 case 2 must break gear_actuator_intact");
        assert_eq!(dmg.last_damage_speech_code, Some(8));
        assert!(dmg.damage_event_ring.iter().any(|&(c, _)| c == 0x02));

        // 2. Callbacks 8 & 27 unscale by `damage_scale` (`0x004ec630`): Safe difficulty (0.2x) still
        //    loosens/detaches FrontBumper (`zone 11, t=2500`) and unlocks DoorLeft (`zone 22, t=8000`),
        //    while Bonnet unlock (`zone 42, p=2`) is explicitly gated on `diff >= 2`!
        let mut dmg_safe = VehicleDamageState {
            damage_difficulty: DamageDifficulty::Safe as u8,
            ..VehicleDamageState::default()
        };
        let _ = apply_impact_64zone(&mut dmg_safe, 11, 11, 3_500.0, REF_MASS_KG);
        assert_eq!(dmg_safe.panel_state(SgcDetachablePanelKind::FrontBumper), 1);
        let _ = apply_impact_64zone(&mut dmg_safe, 22, 22, 10_000.0, REF_MASS_KG);
        assert_eq!(dmg_safe.panel_state(SgcDetachablePanelKind::DoorLeft), 1);
        let _ = apply_impact_64zone(&mut dmg_safe, 42, 42, 15_000.0, REF_MASS_KG);
        assert_eq!(
            dmg_safe.panel_state(SgcDetachablePanelKind::Bonnet),
            0,
            "Bonnet unlock (part 2) must require difficulty >= Reduced (2)"
        );
        // Safe difficulty also blocks catastrophic engine kill even on huge impacts.
        let res_safe_huge = apply_impact_64zone(&mut dmg_safe, 8, 8, 25_000.0, REF_MASS_KG);
        assert!(!res_safe_huge.catastrophic_kill);
        assert!(dmg_safe.engine_alive);

        // 3. Scrape wrapper (`0x004ec140`, 0.08x) scales 10,000 N·s down to 800 N·s (no radiator damage
        //    on zone 8 since 800 * 1.1 < 1500, and deform = 0.0005 * 800 = 0.40).
        let mut dmg_scrape = VehicleDamageState::default();
        let _ = apply_scrape_impact_64zone(&mut dmg_scrape, 8, 8, 10_000.0, REF_MASS_KG);
        assert_eq!(dmg_scrape.radiator_damage, 0.0);
        assert!((dmg_scrape.deform_zones[8] - 0.40).abs() < 1e-5);

        // 4. Catastrophic kill (`0x004ef680`) kills engine/starter/electrical at > 11000 * mass_scale
        //    on zone 8 (cat_weight=1.0), NOT at 15000 on zone 20 (cat_weight=0.5 -> 7500 <= 11000),
        //    and triggers 5% fire across repeated LCG seeds.
        let mut dmg_side = VehicleDamageState::default();
        let r_side = apply_impact_64zone(&mut dmg_side, 20, 20, 15_000.0, REF_MASS_KG);
        assert!(!r_side.catastrophic_kill, "zone 20 cat_weight=0.5 -> 7500 <= 11000");
        assert!(dmg_side.engine_alive);

        let mut fires = 0usize;
        for seed in 1u32..=200 {
            let mut d = VehicleDamageState {
                damage_rng_seed: seed,
                ..VehicleDamageState::default()
            };
            let r = apply_impact_64zone(&mut d, 8, 8, 12_000.0, REF_MASS_KG);
            assert!(r.catastrophic_kill);
            assert!(!d.engine_alive && !d.starter_intact && !d.electrical_intact);
            if d.engine_fire_triggered {
                fires += 1;
            }
        }
        assert!(
            (2..=25).contains(&fires),
            "5% fire roll across 200 seeds should trigger ~10 times, got {fires}"
        );
    }

    #[test]
    fn is_car_drivable_matches_0x004ec0d0_exact_predicate() {
        let mut dmg = VehicleDamageState::default();
        assert!(dmg.is_car_drivable());

        // 2 broken driveshafts is STILL drivable (`<= 2`); 3 broken driveshafts is NOT drivable!
        dmg.driveshaft_intact[0] = false;
        dmg.driveshaft_intact[1] = false;
        assert!(dmg.is_car_drivable(), "2 broken driveshafts must still be drivable");
        dmg.driveshaft_intact[2] = false;
        assert!(!dmg.is_car_drivable(), "3 broken driveshafts must fail 0x004ec0d0");
        dmg.driveshaft_intact = [true; 4];
        assert!(dmg.is_car_drivable());

        // Gearbox oil zero kills drivability.
        dmg.gearbox_oil_health = 0.0;
        assert!(!dmg.is_car_drivable());
        dmg.gearbox_oil_health = 0.4;
        assert!(dmg.is_car_drivable());

        // Dead engine kills drivability.
        dmg.engine_alive = false;
        assert!(!dmg.is_car_drivable());
    }

    #[test]
    fn audit_b1_m2_lamp_and_gearbox_oil_intact_guards_and_ring_events() {
        let mut dmg = VehicleDamageState {
            damage_difficulty: DamageDifficulty::Realistic as u8,
            ..VehicleDamageState::default()
        };
        let mut detached = Vec::new();

        // 1st hit on front headlight glass breaks lamp, pushes 0x13, returns 1.
        let r1 = execute_damage_callback(
            &mut dmg,
            DamageCallbackKind::LightFrontGlass,
            500.0,
            50.0,
            1.0,
            0,
            &mut detached,
        );
        assert_eq!(r1, 1);
        assert!(!dmg.lamp_banks[1][0]);
        assert_eq!(dmg.damage_event_ring[0], (0x13, 0));
        assert_eq!(dmg.damage_event_cursor, 1);

        // 2nd identical hit must return 0 and NOT push a duplicate ring event!
        let r2 = execute_damage_callback(
            &mut dmg,
            DamageCallbackKind::LightFrontGlass,
            500.0,
            50.0,
            1.0,
            0,
            &mut detached,
        );
        assert_eq!(r2, 0);
        assert_eq!(dmg.damage_event_cursor, 1);

        // Rear reverse lamp pushes shared retail ring code 0x15 (`RBR!0x004ecd08`).
        let r_rev = execute_damage_callback(
            &mut dmg,
            DamageCallbackKind::LightRearReverse,
            500.0,
            50.0,
            1.0,
            1,
            &mut detached,
        );
        assert_eq!(r_rev, 2);
        assert_eq!(dmg.damage_event_ring[1], (0x15, 1));
        assert_eq!(dmg.damage_event_cursor, 2);

        // GearboxOil depleted to floor 0.0 must return 0 and not push duplicate 0x01.
        dmg.gearbox_oil_health = 0.0;
        let r_gb = execute_damage_callback(
            &mut dmg,
            DamageCallbackKind::GearboxOil,
            5000.0,
            1000.0,
            0.0002,
            0,
            &mut detached,
        );
        assert_eq!(r_gb, 0);
        assert_eq!(dmg.damage_event_cursor, 2);
    }

    #[test]
    fn bundle1_audit_l1_saturation_guards_prevent_duplicate_ring_events() {
        let mut dmg = VehicleDamageState {
            damage_difficulty: 3, // Realistic
            radiator_damage: 0.9, // Already at Realistic cap 0.9
            turbo_hosing_damage: 1.0,
            top_mount_damage_side: [1.0, 0.0, 0.0, 0.0],
            oil_pump_health: 0.0,
            oil_cooler_damage: 1.0,
            ..Default::default()
        };
        let mut detached = Vec::new();
        for cb in [
            DamageCallbackKind::Radiator,
            DamageCallbackKind::TurboHosing,
            DamageCallbackKind::WheelTopMount,
            DamageCallbackKind::OilPump,
            DamageCallbackKind::OilCooler,
        ] {
            let _ = execute_damage_callback(&mut dmg, cb, 9000.0, 100.0, 0.001, 0, &mut detached);
        }
        assert_eq!(
            dmg.damage_event_cursor, 0,
            "L1: saturated Radiator/TurboHosing/WheelTopMount/OilPump/OilCooler must not append duplicate ring events"
        );

        // A2-O2-1: `Case 10` (`WheelTopMount`) writes `0x3c08` (`top_mount_damage_side[p]`),
        // leaving vertical `0x3c04` (`top_mount_damage[p]`) untouched.
        let mut dmg_tm = VehicleDamageState {
            damage_difficulty: 3,
            ..Default::default()
        };
        let _ = execute_damage_callback(
            &mut dmg_tm,
            DamageCallbackKind::WheelTopMount,
            600.0,
            100.0,
            0.001,
            1,
            &mut detached,
        );
        assert!(
            (dmg_tm.top_mount_damage_side[1] - 0.5).abs() < 1e-6
                && dmg_tm.top_mount_damage[1] == 0.0,
            "A2-O2-1: WheelTopMount must write top_mount_damage_side[1]=0.5, keeping top_mount_damage[1]=0.0 (got side={}, up={})",
            dmg_tm.top_mount_damage_side[1],
            dmg_tm.top_mount_damage[1]
        );
    }
}
