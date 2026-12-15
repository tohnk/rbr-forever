//! Surface material tables (`Plugins/NGP.dll` rev 779 + `Physics/physics.lsp`) and tyre compound
//! lookup (`Physics/michelin/tyres.lsp` + `NGP.dll!0x1005ab90` overrides).
//!
//! In NGP 7.5 rev 779, `Physics/physics.lsp` intentionally stores placeholder `myStatic 0.3` values
//! and `NGP.dll!FUN_1004e3d0` populates the real 144 surface material slots (`0x160` bytes each)
//! after verifying `PhysicsRevision_NGP == 779 (0x30b)`. [`SurfaceDatabase::load_from_vfs`] parses
//! the user's `Plugins/NGP.dll` directly at runtime so all 144 surface materials carry exact
//! NGP 7.5 rev 779 friction, loose-soil sinkage, density, rolling resistance, wetness, and
//! micro-bump parameters, falling back cleanly to `physics.lsp` if `NGP.dll` is unavailable.

use std::collections::HashMap;
use std::path::Path;

use rbr_formats::lsp::{LspBlock, LspDocument, LspValue};
use rbr_formats::vfs::RbrVfs;

use crate::{PhysicsError, Result};

/// Exact RBR 1.02 / NGP 7.5 load lookup knots (`TyreDef + 0x1e4..0x200`, Newtons).
pub const RBR_LOAD_KNOTS_N: [f32; 8] = [
    0.0, 2_000.0, 3_000.0, 4_000.0, 5_000.0, 6_000.0, 9_000.0, 20_000.0,
];

/// Exact RBR 1.02 / NGP 7.5 tyre inflation pressure lookup knots (`TyreDef + 0x134..0x140`, Pa).
pub const RBR_PRESSURE_KNOTS_PA: [f32; 4] = [0.0, 150_000.0, 300_000.0, 500_000.0];

/// Exact NGP 7.5 reference inverse mass (`NGP.dll!0x1015f354`, `1 / 1400.56 kg`) used by
/// `NGP.dll!0x100b7f20` to scale tyre load knots and stiffnesses by `car_mass * NGP_TYRE_REF_INV_MASS`.
pub const NGP_TYRE_REF_INV_MASS: f32 = 0.000_714;

/// High-level rally stage surface category used to select `<surface>.lsp`, `setups/d_<surface>.lsp`,
/// and tyre compound.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StageSurface {
    Tarmac,
    Gravel,
    Snow,
}

impl StageSurface {
    #[must_use]
    pub const fn lsp_stem(self) -> &'static str {
        match self {
            Self::Tarmac => "tarmac",
            Self::Gravel => "gravel",
            Self::Snow => "snow",
        }
    }

    #[must_use]
    pub const fn default_tyre_index(self) -> usize {
        match self {
            Self::Tarmac => 0, // TyreType00 (tarmac_dry)
            Self::Gravel => 3, // TyreType03 (gravel_dry)
            Self::Snow => 6,   // TyreType06 (snow)
        }
    }
}

/// RBR `MaterialManager` `Type` category (`0..=5`) indexing `TyreType::SFric_T0..T5`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum SurfaceType {
    RoughOrUndefined = 0,
    Gravel = 1,
    Tarmac = 2,
    Snow = 3,
    Dirt = 4,
    Grass = 5,
}

impl SurfaceType {
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Gravel,
            2 => Self::Tarmac,
            3 => Self::Snow,
            4 => Self::Dirt,
            5 => Self::Grass,
            _ => Self::RoughOrUndefined,
        }
    }

    /// Baseline dry peak friction coefficient used only when `Plugins/NGP.dll` is unavailable.
    #[must_use]
    pub const fn baseline_grip(self) -> f32 {
        match self {
            Self::Tarmac => 1.30,
            Self::Gravel => 0.90,
            Self::Dirt => 0.80,
            Self::Snow => 0.86,
            Self::Grass => 0.65,
            Self::RoughOrUndefined => 0.75,
        }
    }

    /// Baseline RBR rolling-resistance parameter (dimensionless factor in `T_rr = -0.5 * L * rr * Fz`).
    #[must_use]
    pub const fn baseline_rolling_resistance(self) -> f32 {
        match self {
            Self::Tarmac => 0.04,
            Self::Gravel => 0.06,
            Self::Dirt => 0.07,
            Self::Snow => 0.08,
            Self::Grass => 0.10,
            Self::RoughOrUndefined => 0.10,
        }
    }
}

/// Decoded surface material entry from `NGP.dll!FUN_1004e3d0` / `Physics/physics.lsp` `MaterialManager`.
#[derive(Debug, Clone)]
pub struct SurfaceMaterial {
    pub id: u8,
    pub name: String,
    pub surface_type: SurfaceType,
    /// Solid-ground static peak friction (`myStatic`).
    pub grip_static: f32,
    /// Solid-ground kinetic sliding friction (`myKinetic`).
    pub grip_kinetic: f32,
    /// Loose-soil static peak friction (`myStaticSoil`; `0.0` on solid surfaces like tarmac).
    pub grip_static_soil: f32,
    /// Loose-soil kinetic sliding friction (`myKineticSoil`).
    pub grip_kinetic_soil: f32,
    /// Loose-soil sinkage compliance (`SinkFactor`, m/Pa).
    pub sink_factor: f32,
    /// Depth offset from visual mesh to compacted base layer (`SolidGroundOffset`, m, `<= 0`).
    pub solid_ground_offset: f32,
    /// Total loose-soil layer thickness (`SoilThickness`, m).
    pub soil_thickness: f32,
    /// Bulk loose-soil density for plowing/bulldozing resistance (`SoilDensity`, kg/m³).
    pub soil_density: f32,
    /// RBR rolling resistance coefficient (`RollingResistance`, used with `0.5 * contact_len * Fz`).
    pub rolling_resistance: f32,
    /// Surface micro-roughness wavelength/period (`BumpFrequency`, meters; `r = TAU / p[11]`,
    /// `NGP!0x1005e920`) and peak sine amplitude (`BumpAmplitude`, m).
    pub bump_frequency: f32,
    pub bump_amplitude: f32,
    /// Surface wetness factor (`WaterFactor`, `0.0` dry, `0.25` damp, `1.0` wet/snow).
    pub wetness: f32,
    /// Sidewall forced-convection wet cooling multiplier (`p[10]` in `NGP.dll!FUN_100b8730`;
    /// scales sidewall convection factor `6.0` by `1.0 + sidewall_wet_cooling` when in contact).
    pub sidewall_wet_cooling: f32,
    /// Chassis collision friction and restitution parameters (`CollMyHigh/Low`, `eHigh/Low`).
    pub coll_my_high: f32,
    pub coll_my_low: f32,
    pub restitution_high: f32,
    pub restitution_low: f32,
    /// Material bit flags (`VALID`, `SOFT`, `HARD`, `BENDABLE`).
    pub flags: u32,
    /// `true` when loaded directly from `Plugins/NGP.dll` rev 779 (`FUN_1004e3d0`).
    pub from_ngp_dll: bool,
}

impl SurfaceMaterial {
    #[must_use]
    pub fn fallback(id: u8) -> Self {
        Self {
            id,
            name: format!("Surface_{id}"),
            surface_type: SurfaceType::Gravel,
            grip_static: SurfaceType::Gravel.baseline_grip(),
            grip_kinetic: SurfaceType::Gravel.baseline_grip() * 0.84,
            grip_static_soil: SurfaceType::Gravel.baseline_grip() * 0.94,
            grip_kinetic_soil: SurfaceType::Gravel.baseline_grip() * 0.74,
            sink_factor: 2.0e-7,
            solid_ground_offset: -0.006,
            soil_thickness: 0.009,
            soil_density: 1300.0,
            rolling_resistance: SurfaceType::Gravel.baseline_rolling_resistance(),
            bump_frequency: 0.8,
            bump_amplitude: 0.0015,
            wetness: 0.0,
            sidewall_wet_cooling: 0.0,
            coll_my_high: 0.8,
            coll_my_low: 0.3,
            restitution_high: 0.05,
            restitution_low: 0.02,
            flags: 5,
            from_ngp_dll: false,
        }
    }

    /// Creates a clean tarmac surface material for deterministic tests without game files.
    #[must_use]
    pub fn synthetic_tarmac() -> Self {
        Self {
            id: 37,
            name: "Tarmac_Fine_Clean_Dry".to_string(),
            surface_type: SurfaceType::Tarmac,
            grip_static: 1.30,
            grip_kinetic: 1.04,
            grip_static_soil: 0.0,
            grip_kinetic_soil: 0.0,
            sink_factor: 0.0,
            solid_ground_offset: 0.0,
            soil_thickness: 0.0,
            soil_density: 0.0,
            rolling_resistance: 0.04,
            bump_frequency: 0.75,
            bump_amplitude: 0.0005,
            wetness: 0.0,
            sidewall_wet_cooling: 0.0,
            coll_my_high: 0.8,
            coll_my_low: 0.3,
            restitution_high: 0.05,
            restitution_low: 0.02,
            flags: 5,
            from_ngp_dll: false,
        }
    }

    /// Creates a clean gravel surface material for deterministic tests without game files.
    #[must_use]
    pub fn synthetic_gravel() -> Self {
        Self {
            id: 17,
            name: "Gravel_Fine_Shallow_Dry".to_string(),
            surface_type: SurfaceType::Gravel,
            grip_static: 0.90,
            grip_kinetic: 0.756,
            grip_static_soil: 0.855,
            grip_kinetic_soil: 0.6643,
            sink_factor: 2.0e-7,
            solid_ground_offset: -0.006,
            soil_thickness: 0.009,
            soil_density: 1300.0,
            rolling_resistance: 0.06,
            bump_frequency: 0.8,
            bump_amplitude: 0.0015,
            wetness: 0.0,
            sidewall_wet_cooling: 0.0,
            coll_my_high: 0.8,
            coll_my_low: 0.3,
            restitution_high: 0.05,
            restitution_low: 0.02,
            flags: 5,
            from_ngp_dll: false,
        }
    }

    /// Creates a clean snow surface material for deterministic tests without game files.
    #[must_use]
    pub fn synthetic_snow() -> Self {
        Self {
            id: 101,
            name: "SnowOnGravel_Shallow".to_string(),
            surface_type: SurfaceType::Snow,
            grip_static: 0.86,
            grip_kinetic: 0.7525,
            grip_static_soil: 0.817,
            grip_kinetic_soil: 0.6791,
            sink_factor: 1.5e-7,
            solid_ground_offset: -0.0124,
            soil_thickness: 0.013,
            soil_density: 1100.0,
            rolling_resistance: 0.08,
            bump_frequency: 1.0,
            bump_amplitude: 0.0001,
            wetness: 1.0,
            sidewall_wet_cooling: 1.0,
            coll_my_high: 0.8,
            coll_my_low: 0.3,
            restitution_high: 0.05,
            restitution_low: 0.02,
            flags: 5,
            from_ngp_dll: false,
        }
    }
}

/// Per-wheel NGP 7.5 tyre overrides parsed from `<car>/<surface>.lsp` (`Tyre` sub-block).
#[derive(Debug, Clone, Copy, Default)]
pub struct WheelTyreOverride {
    pub performance: Option<f32>,
    /// Positive multiplier scaling all four pressure lookup knots (`TyreDef+0xfc`, `NGP!0x1005add4`).
    pub pressure_func_ftr: Option<f32>,
    pub carcass_radius: Option<f32>,
    pub tread_depth: Option<f32>,
    pub carcass_thickness: Option<f32>,
    pub carcass_width: Option<f32>,
    pub tread_width: Option<f32>,
    pub sidewall_height: Option<f32>,
    pub tread_coverage: Option<f32>,
    pub carcass_stiffness_lateral: Option<f32>,
    pub carcass_stiffness_torsional: Option<f32>,
    pub carcass_stiffness_vertical: Option<f32>,
    pub hub_offset: Option<f32>,
    /// Per-car bulk tread-to-carcass thermal flow factor override (`TyreHeatFlowFtr_NGP`, default `800.0`).
    pub heat_flow_ftr: Option<f32>,
    /// Per-car camber/rolling flex-heat multiplier (`FlexHeatFtr_NGP`, `TyreDef+0x100`, `NGP.dll!0x1005bcd0`, default `1.0`).
    pub flex_heat_ftr: Option<f32>,
    /// Per-axle sidewall forced-convection cooling factor (`FrontTyreCoolingFtr_NGP` / `RearTyreCoolingFtr_NGP`,
    /// `NGP.dll!0x100455ac..0x1004561e`, `0x1004d519..0x1004d53e`, default `6.0`).
    pub sidewall_cooling_ftr: Option<f32>,
}

/// Parsed tyre compound definition from `Physics/michelin/tyres.lsp` (`TyreType00..06`),
/// enriched with exact NGP 7.5 Kelvin temperature knots and mass/performance scaling
/// (`NGP.dll!0x1005ab90`).
#[derive(Debug, Clone)]
pub struct TyreCompound {
    pub index: usize,
    pub name: String,
    pub carcass_radius: f32,
    /// Bare metal rim radius (`RimRadius` in `tyres.lsp`, default `0.240 m`) used when deflated/flat.
    pub rim_radius: f32,
    pub tread_depth: f32,
    /// Structural carcass thickness (`CarcassThickness` in `tyres.lsp`, default `0.005 m`).
    pub carcass_thickness: f32,
    pub carcass_width: f32,
    pub tread_width: f32,
    pub tread_coverage: f32,
    pub sidewall_height: f32,
    pub pressure_ratio: f32,
    pub tread_elasticity: f32,
    pub wetness_design: f32,
    pub carcass_stiffness_lateral: f32,
    pub carcass_stiffness_torsional: f32,
    pub carcass_stiffness_vertical: f32,
    /// Geometry-derived thermal masses (kg) and internal air cavity volume (m³) (`NGP!0x1005b053–0x1005b166`).
    pub mass_skin_kg: f32,
    pub mass_tread_kg: f32,
    pub mass_carcass_kg: f32,
    pub gas_volume_m3: f32,
    /// Per-car tyre grip/stiffness performance multiplier (`Performance_NGP`, default `1.0`).
    pub performance_scale: f32,
    /// Nominal operating temperature in Kelvin (`NGP.dll!0x1005ab90` lines 185-208).
    pub optimal_temp_k: f32,
    /// Surface friction multiplier for `SurfaceType` 0..5 (`SFric_T0..T5`).
    pub surface_friction: [f32; 6],
    /// Wetness slope per surface type (`WetSlope_T0..T5`).
    pub wet_slope: [f32; 6],
    /// Dry mechanical wear friction multiplier per surface type (`WearFtr_T0..T5`, `NGP.dll!0x100b8820`).
    pub wear_factor: [f32; 6],
    /// Wet mechanical wear multiplier scaling `temp_mult` (`WetWearFactor`, `NGP.dll!0x100b88e0`).
    pub wet_wear_factor: f32,
    /// Bulk tread-to-carcass thermal flow factor (`TyreHeatFlowFtr_NGP`, `NGP.dll!0x100455c0 = 800.0`).
    pub tyre_heat_flow_ftr: f32,
    /// Camber/rolling flex-heat multiplier (`FlexHeatFtr_NGP`, `TyreDef+0x100`, `NGP.dll!0x1005bcd0`, default `1.0`).
    pub flex_heat_ftr: f32,
    /// Per-axle sidewall forced-convection cooling coefficient (`FrontTyreCoolingFtr_NGP` / `RearTyreCoolingFtr_NGP`,
    /// `NGP.dll!0x100455ac..0x1004561e`, `0x1004d519..0x1004d53e`, default `6.0`).
    pub sidewall_cooling_ftr: f32,
    /// Contact-pressure conductance lookup knots (Pa, `[50k, 80k, 100k, 130k, 150k, 200k]` at `TyreDef+0x154..0x168`,
    /// scaled at car init by `(0.06615 / (w_avg * r_out)) * mass_scale`, `NGP.dll!0x1005b060..0x1005b19e`).
    pub conductance_pressure_knots_pa: [f32; 6],
    /// Inflation pressure knots (Pa, `[0, 150k, 300k, 500k] * PressureFuncFtr`) and stiffness factors (`StfFct_P0..3`).
    pub pressure_knots_pa: [f32; 4],
    pub stiffness_pressure_factor: [f32; 4],
    /// Exact NGP 7.5 temperature knots (Kelvin), rubber friction (`RubMyFct_T0..7`), and wear (`RubWear_T0..7`).
    pub temp_knots_k: [f32; 8],
    pub rubber_grip_temp_factor: [f32; 8],
    pub rubber_wear_temp_factor: [f32; 8],
    /// Exact load knots (N, `[0, 2k, 3k, 4k, 5k, 6k, 9k, 20k] * mass_scale`).
    pub load_knots_n: [f32; 8],
    /// Cornering stiffness across 8 load bins (`CrnStf_L0..L7`, N/rad).
    pub cornering_stiffness: [f32; 8],
    /// Longitudinal traction stiffness across 8 load bins (`TrctStf_L0..L7`, N).
    pub traction_stiffness: [f32; 8],
    /// Cornering load-sensitivity grip multiplier (`CrnMyFct_L0..L7`).
    pub cornering_grip_factor: [f32; 8],
    /// Traction load-sensitivity grip multiplier (`TrctMyFct_L0..L7`).
    pub traction_grip_factor: [f32; 8],
    /// Peak slip angle (rad) per load bin (`SlpPkCrn_L0..L7`).
    pub peak_slip_angle: [f32; 8],
    /// Peak longitudinal slip ratio per load bin (`SlpPkTrct_L0..L7`).
    pub peak_slip_ratio: [f32; 8],
}

#[inline]
fn sanitize_geom(v: f32, default: f32, lo: f32, hi: f32) -> f32 {
    if v.is_finite() {
        v.clamp(lo, hi)
    } else {
        default
    }
}

impl TyreCompound {
    /// Recomputes geometry-derived skin, bulk tread, carcass thermal masses (kg) and internal
    /// cavity air volume (m³), matching `NGP.dll!0x1005b053–0x1005b166`.
    ///
    /// Provenance: ngp_dll:0x1005ab90
    pub fn recompute_thermal_masses(&mut self) {
        use std::f32::consts::PI;
        let r_carc = sanitize_geom(self.carcass_radius, 0.30, 0.10, 2.0);
        let tread_d = sanitize_geom(self.tread_depth, 0.01, 0.001, 0.25);
        let r_out = r_carc + tread_d;
        let carc_t = sanitize_geom(self.carcass_thickness, 0.005, 0.001, 0.25);
        let two_t_carc = (2.0 * carc_t).min(r_carc * 0.5);
        let r_inner = (r_carc - two_t_carc).max(0.05);
        let hi_rim = (r_inner - 0.002).max(0.01);
        let lo_rim = 0.05f32.min(hi_rim);
        let sw = sanitize_geom(self.sidewall_height, 0.11, 0.02, 1.5);
        let r_rim_side = (r_out - sw).clamp(lo_rim, hi_rim);
        let w_tread = sanitize_geom(self.tread_width, 0.20, 0.05, 2.0);
        let w_carc = sanitize_geom(self.carcass_width, 0.22, 0.05, 2.0);
        let w_avg = 0.5 * (w_tread + w_carc);
        let cov = sanitize_geom(self.tread_coverage, 0.85, 0.05, 1.5);

        let ring_gas_area = PI * (r_inner * r_inner - r_rim_side * r_rim_side).max(1e-4);
        self.gas_volume_m3 = (ring_gas_area * w_avg).max(1e-4);

        let v_tread = PI * w_tread * cov * (r_out * r_out - r_carc * r_carc).max(1e-5);
        let m_tread_total = v_tread * 950.0;
        self.mass_skin_kg = (m_tread_total * 0.05 * 0.125).max(1e-3);
        self.mass_tread_kg = (m_tread_total * 0.95).max(0.1);

        let v_carc = PI * w_tread * (r_carc * r_carc - r_inner * r_inner).max(1e-5)
            + two_t_carc * ring_gas_area;
        self.mass_carcass_kg = (v_carc * 1645.0).max(0.5);
    }

    /// Applies NGP 7.5 car-mass scaling (`NGP.dll!0x100b7f20` / `0x1005ab90`), `PressureFuncFtr_NGP`,
    /// `Performance_NGP`, and per-wheel geometry overrides (`CarcassRadius_NGP`, `TreadWidth_NGP`, etc.).
    ///
    /// Provenance: ngp_dll:0x1005ab90, ngp_dll:0x100b7f20, ngp_dll:0x100b8080
    #[must_use]
    pub fn with_car_ngp_overrides(&self, car_mass_kg: f32, ov: &WheelTyreOverride) -> Self {
        let mut out = self.clone();

        // NGP.dll!0x100b7f20: `scale = 0.000714 / InverseMass = car_mass * 0.000714`
        let mass_scale = if car_mass_kg.is_finite() && car_mass_kg > 0.0 {
            (car_mass_kg * NGP_TYRE_REF_INV_MASS).clamp(0.25, 2.50)
        } else {
            1.0
        };
        for i in 0..8 {
            out.load_knots_n[i] *= mass_scale;
            out.cornering_stiffness[i] *= mass_scale;
            out.traction_stiffness[i] *= mass_scale;
        }
        out.carcass_stiffness_lateral *= mass_scale;
        out.carcass_stiffness_torsional *= mass_scale;
        out.carcass_stiffness_vertical *= mass_scale;

        // NGP.dll!0x1005add4-0x1005adf6: multiply all 4 pressure knots by positive `TyreDef+0xfc`.
        if let Some(k) = ov.pressure_func_ftr
            && k.is_finite()
            && k > 0.0
        {
            for p in &mut out.pressure_knots_pa {
                *p *= k;
            }
        }

        // NGP.dll!0x1005adf6-0x1005af37: positive `Performance_NGP` scales stiffness by `perf^2`;
        // nonpositive values (`<= 0.0`) fall back to `1.0` without scaling.
        let raw_perf = ov.performance.unwrap_or(out.performance_scale);
        let perf = if raw_perf.is_finite() && raw_perf > 0.0 {
            raw_perf.min(10.0)
        } else {
            1.0
        };
        out.performance_scale = perf;
        if raw_perf.is_finite() && raw_perf > 0.0 {
            let perf_sq = perf * perf;
            for i in 0..8 {
                out.cornering_stiffness[i] *= perf_sq;
                out.traction_stiffness[i] *= perf_sq;
            }
        }

        if let Some(v) = ov.carcass_radius
            && v.is_finite()
            && v > 0.1
        {
            out.carcass_radius = v.min(2.0);
        }
        if let Some(v) = ov.tread_depth
            && v.is_finite()
            && v > 0.0
        {
            out.tread_depth = v.clamp(0.001, 0.25);
        }
        if let Some(v) = ov.carcass_thickness
            && v.is_finite()
            && v > 0.0
            && (v - 0.005).abs() > f32::EPSILON
        {
            out.carcass_thickness = v.clamp(0.001, 0.25);
        }
        if let Some(v) = ov.carcass_width
            && v.is_finite()
            && v > 0.05
        {
            out.carcass_width = v.min(2.0);
        }
        if let Some(v) = ov.tread_width
            && v.is_finite()
            && v > 0.05
        {
            out.tread_width = v.min(2.0);
        }
        if let Some(v) = ov.sidewall_height
            && v.is_finite()
            && v > 0.02
        {
            out.sidewall_height = v.min(1.5);
        }
        if let Some(v) = ov.tread_coverage
            && v.is_finite()
            && v > 0.1
        {
            out.tread_coverage = v.min(1.5);
        }
        if let Some(v) = ov.carcass_stiffness_lateral
            && v.is_finite()
            && v > 1_000.0
        {
            out.carcass_stiffness_lateral = v.min(1.0e8);
        }
        if let Some(v) = ov.carcass_stiffness_torsional
            && v.is_finite()
            && v > 1_000.0
        {
            out.carcass_stiffness_torsional = v.min(1.0e8);
        }
        if let Some(v) = ov.carcass_stiffness_vertical
            && v.is_finite()
            && v > 1_000.0
        {
            out.carcass_stiffness_vertical = v.min(1.0e8);
        }
        if let Some(v) = ov.heat_flow_ftr
            && v.is_finite()
            && v > 0.0
        {
            out.tyre_heat_flow_ftr = v.clamp(10.0, 10_000.0);
        }
        // `NGP.dll!0x1005bd03..0x1005bd27`: positive `FlexHeatFtr_NGP` (`TyreDef+0x100`) overrides default `1.0`.
        if let Some(v) = ov.flex_heat_ftr
            && v.is_finite()
            && v > 0.0
        {
            out.flex_heat_ftr = v;
        }
        // `NGP.dll!0x100455ac..0x1004561e` (`A2-O1-3`): positive `FrontTyreCoolingFtr_NGP` /
        // `RearTyreCoolingFtr_NGP` overrides default `6.0` (0 / omitted keeps `6.0`).
        if let Some(v) = ov.sidewall_cooling_ftr
            && v.is_finite()
            && v > 0.0
        {
            out.sidewall_cooling_ftr = v;
        }

        // Exact `NGP.dll!0x1005b060..0x1005b19e` (`A2-O1-2`): scale the 6 thermal contact-pressure
        // conductance knots (`[TyreDef+0x154..0x168]`) by `(0.06615 / (w_avg * r_out)) * mass_scale`.
        let r_carc = sanitize_geom(out.carcass_radius, 0.30, 0.10, 2.0);
        let tread_d = sanitize_geom(out.tread_depth, 0.01, 0.001, 0.25);
        let r_out = r_carc + tread_d;
        let w_avg = 0.5
            * (sanitize_geom(out.tread_width, 0.20, 0.05, 2.0)
                + sanitize_geom(out.carcass_width, 0.22, 0.05, 2.0));
        let cond_p_scale = (f32::from_bits(0x3d87_79a6) / (w_avg * r_out).max(1e-4)) * mass_scale;
        for p in &mut out.conductance_pressure_knots_pa {
            *p *= cond_p_scale;
        }

        out.recompute_thermal_masses();
        out
    }

    /// Outer rolling radius `CarcassRadius + TreadDepth` (m).
    #[must_use]
    pub fn outer_radius(&self) -> f32 {
        (self.carcass_radius + self.tread_depth).max(0.18)
    }

    /// Piecewise-linear interpolation of an 8-element table against non-uniform `self.load_knots_n`
    /// (`RBR 0x00528980` exact lookup semantics).
    #[must_use]
    pub fn sample_load_curve(&self, table: &[f32; 8], normal_load_n: f32) -> f32 {
        interp_nonuniform(&self.load_knots_n, table, normal_load_n)
    }

    /// Interpolates pressure stiffness factor (`StfFct_P0..3`) against `pressure_knots_pa`.
    #[must_use]
    pub fn sample_pressure_stiffness(&self, pressure_pa: f32) -> f32 {
        interp_nonuniform(&self.pressure_knots_pa, &self.stiffness_pressure_factor, pressure_pa)
            .clamp(0.4, 1.8)
    }

    /// Interpolates rubber temperature friction multiplier (`RubMyFct_T0..7`) against NGP Kelvin knots.
    #[must_use]
    pub fn sample_temp_grip(&self, temp_k: f32) -> f32 {
        interp_nonuniform(&self.temp_knots_k, &self.rubber_grip_temp_factor, temp_k)
            .clamp(0.45, 1.15)
    }

    /// Interpolates rubber temperature wear multiplier (`RubWear_T0..7`) against NGP Kelvin knots
    /// (`RBR!0x0053436e–0x0053439c`).
    #[must_use]
    pub fn sample_temp_wear(&self, temp_k: f32) -> f32 {
        interp_nonuniform(&self.temp_knots_k, &self.rubber_wear_temp_factor, temp_k).max(0.0)
    }

    /// Computes RBR's surface-to-tyre compatibility multiplier (`SFric_T*` + `WetSlope_T* * water`),
    /// accounting for tyre `wetness_design` (`0x005358f0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005358f0
    #[must_use]
    pub fn surface_multiplier(&self, mat: &SurfaceMaterial) -> f32 {
        self.surface_multiplier_with_wetness(mat, 0.0)
    }

    /// Computes RBR's surface-to-tyre compatibility multiplier blended with NGP's dynamic stage
    /// `roadWetness` (`RBR!0x00534e70`, `0x00539900`, `0x005358f0`, `NGP.dll!0x10089ee0`, `0x100666f0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00534e70, rbr_sse_non4gb:0x00539900, rbr_sse_non4gb:0x005358f0, ngp_dll:0x10089ee0, ngp_dll:0x100666f0
    #[must_use]
    pub fn surface_multiplier_with_wetness(&self, mat: &SurfaceMaterial, weather_wetness: f32) -> f32 {
        let idx = (mat.surface_type as usize).min(5);
        let base = self.surface_friction[idx];
        let eff_wetness = mat.wetness.max(weather_wetness.clamp(0.0, 1.0));
        let wet_diff = (eff_wetness - self.wetness_design).abs();
        let wet_delta = self.wet_slope[idx] * wet_diff;
        (base + wet_delta).clamp(0.15, 1.35)
    }

    /// Exact NGP 7.5 rev 779 hardcoded tyre compound definition (`TyreType00..06`,
    /// `NGP.dll!0x1003f640` + `0x100b7a50` + `0x100b8220..0x100b88e0`).
    ///
    /// In retail NGP 7.5 rev 779, `NGP.dll` constructs all 7 compounds in memory and overwrites
    /// `CTyre::CDef` per wheel before per-car `*_NGP` overrides, superseding the vanilla 2004
    /// `Physics/michelin/tyres.lsp` tables.
    ///
    /// Provenance: ngp_dll:0x1003f640, ngp_dll:0x100b7a50, ngp_dll:0x1005ab90, ngp_dll:0x100b8820, ngp_dll:0x100b88e0
    #[must_use]
    pub fn ngp75_compound(index: usize) -> Self {
        let idx = index.min(6);
        let (temp_knots_k, optimal_temp_k) = ngp_temperature_profile(idx);
        const NGP_STF_FCT_P: [f32; 4] = [0.5, 0.9, 1.1, 1.2];
        const NGP_RUB_MY_STD: [f32; 8] = [0.838, 0.938, 0.975, 1.0, 1.0, 0.975, 0.925, 0.85];
        const NGP_RUB_WEAR: [f32; 8] = [0.338, 0.438, 0.475, 0.5, 0.5, 0.525, 0.575, 0.65];
        const NGP_CRN_MY: [f32; 8] = [
            1.09, 1.034868, 1.005851, 0.975307, 0.943156, 0.909312, 0.802437, 0.389937,
        ];
        const NGP_TRCT_MY: [f32; 8] = [
            1.01, 1.007475, 1.004956, 1.002444, 0.999938, 0.997438, 0.994944, 0.992457,
        ];
        const NGP_WET_SLOPE_STD: [f32; 6] = [-0.075, -0.075, -0.075, 0.0, -0.075, -0.075];

        let mut out = match idx {
            0 => Self {
                index: 0,
                name: "(tarmac_dry)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.24,
                tread_depth: 0.01,
                carcass_thickness: 0.005,
                carcass_width: 0.225,
                tread_width: 0.2,
                tread_coverage: 0.83,
                sidewall_height: 0.09,
                pressure_ratio: 0.7,
                tread_elasticity: 1_000_000.0,
                wetness_design: 0.0,
                carcass_stiffness_lateral: 410_000.0,
                carcass_stiffness_torsional: 80_000.0,
                carcass_stiffness_vertical: 250_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [0.9, 0.9, 1.0, 0.525, 0.9, 0.95],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.975, 0.975, 0.95, 0.975, 0.975, 0.975],
                wet_wear_factor: 1.0,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    60_000.0, 72_000.0, 77_800.0, 83_400.0, 88_800.0, 94_000.0, 109_000.0,
                    161_800.0,
                ],
                traction_stiffness: [
                    60_000.0, 61_000.0, 61_500.0, 62_000.0, 62_500.0, 63_000.0, 64_500.0, 70_000.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.14, 0.153, 0.16, 0.167, 0.175, 0.183, 0.208, 0.306],
                peak_slip_ratio: [0.15; 8],
            },
            1 => Self {
                index: 1,
                name: "(tarmac_inter)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.24,
                tread_depth: 0.01,
                carcass_thickness: 0.005,
                carcass_width: 0.225,
                tread_width: 0.2,
                tread_coverage: 0.805,
                sidewall_height: 0.09,
                pressure_ratio: 0.7,
                tread_elasticity: 950_000.0,
                wetness_design: 0.5,
                carcass_stiffness_lateral: 350_000.0,
                carcass_stiffness_torsional: 75_000.0,
                carcass_stiffness_vertical: 250_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [0.925, 0.925, 1.0, 0.55, 0.925, 0.975],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.963, 0.963, 0.95, 0.963, 0.963, 0.975],
                wet_wear_factor: 0.95,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    58_500.0, 70_200.0, 75_855.0, 81_315.0, 86_580.0, 91_650.0, 106_275.0,
                    157_755.0,
                ],
                traction_stiffness: [
                    58_500.0, 59_475.0, 59_962.5, 60_450.0, 60_937.5, 61_425.0, 62_887.5, 68_250.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.135, 0.148, 0.155, 0.162, 0.17, 0.178, 0.203, 0.301],
                peak_slip_ratio: [0.113; 8],
            },
            2 => Self {
                index: 2,
                name: "(tarmac_wet)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.24,
                tread_depth: 0.01,
                carcass_thickness: 0.005,
                carcass_width: 0.225,
                tread_width: 0.2,
                tread_coverage: 0.78,
                sidewall_height: 0.09,
                pressure_ratio: 0.7,
                tread_elasticity: 900_000.0,
                wetness_design: 1.0,
                carcass_stiffness_lateral: 300_000.0,
                carcass_stiffness_torsional: 70_000.0,
                carcass_stiffness_vertical: 250_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [0.95, 0.95, 1.0, 0.575, 0.95, 1.0],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.95, 0.95, 0.95, 0.95, 0.95, 0.975],
                wet_wear_factor: 0.90,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    57_000.0, 68_400.0, 73_910.0, 79_230.0, 84_360.0, 89_300.0, 103_550.0,
                    153_710.0,
                ],
                traction_stiffness: [
                    57_000.0, 57_950.0, 58_425.0, 58_900.0, 59_375.0, 59_850.0, 61_275.0, 66_500.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.13, 0.143, 0.15, 0.157, 0.165, 0.173, 0.198, 0.296],
                peak_slip_ratio: [0.075; 8],
            },
            3 => Self {
                index: 3,
                name: "(gravel_dry)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.2,
                tread_depth: 0.01,
                carcass_thickness: 0.009,
                carcass_width: 0.205,
                tread_width: 0.18,
                tread_coverage: 0.65,
                sidewall_height: 0.133,
                pressure_ratio: 0.7,
                tread_elasticity: 1_500_000.0,
                wetness_design: 0.0,
                carcass_stiffness_lateral: 256_000.0,
                carcass_stiffness_torsional: 75_000.0,
                carcass_stiffness_vertical: 200_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [1.0, 1.0, 0.875, 0.6, 1.0, 1.0],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.95, 0.95, 0.95, 0.95, 0.95, 0.975],
                wet_wear_factor: 0.95,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    30_000.0, 36_000.0, 38_900.0, 41_700.0, 44_400.0, 47_000.0, 54_500.0, 80_900.0,
                ],
                traction_stiffness: [
                    30_000.0, 30_500.0, 30_750.0, 31_000.0, 31_250.0, 31_500.0, 32_250.0, 35_000.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.22, 0.233, 0.24, 0.247, 0.255, 0.263, 0.288, 0.386],
                peak_slip_ratio: [0.35; 8],
            },
            4 => Self {
                index: 4,
                name: "(gravel_inter)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.2,
                tread_depth: 0.01,
                carcass_thickness: 0.009,
                carcass_width: 0.205,
                tread_width: 0.18,
                tread_coverage: 0.625,
                sidewall_height: 0.133,
                pressure_ratio: 0.7,
                tread_elasticity: 1_425_000.0,
                wetness_design: 0.5,
                carcass_stiffness_lateral: 256_000.0,
                carcass_stiffness_torsional: 75_000.0,
                carcass_stiffness_vertical: 200_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [1.0, 1.0, 0.85, 0.625, 1.0, 1.0],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.95, 0.95, 0.95, 0.95, 0.95, 0.975],
                wet_wear_factor: 0.90,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    29_250.0, 35_100.0, 37_927.5, 40_657.5, 43_290.0, 45_825.0, 53_137.5, 78_877.5,
                ],
                traction_stiffness: [
                    29_250.0, 29_737.5, 29_981.3, 30_225.0, 30_468.8, 30_712.5, 31_443.8, 34_125.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.215, 0.228, 0.235, 0.242, 0.25, 0.258, 0.283, 0.381],
                peak_slip_ratio: [0.24; 8],
            },
            5 => Self {
                index: 5,
                name: "(gravel_wet)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.2,
                tread_depth: 0.01,
                carcass_thickness: 0.009,
                carcass_width: 0.205,
                tread_width: 0.18,
                tread_coverage: 0.6,
                sidewall_height: 0.133,
                pressure_ratio: 0.7,
                tread_elasticity: 1_350_000.0,
                wetness_design: 1.0,
                carcass_stiffness_lateral: 256_000.0,
                carcass_stiffness_torsional: 75_000.0,
                carcass_stiffness_vertical: 200_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [1.0, 1.0, 0.825, 0.65, 1.0, 1.0],
                wet_slope: NGP_WET_SLOPE_STD,
                wear_factor: [0.95, 0.95, 0.95, 0.95, 0.95, 0.975],
                wet_wear_factor: 0.85,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: NGP_RUB_MY_STD,
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    28_500.0, 34_200.0, 36_955.0, 39_615.0, 42_180.0, 44_650.0, 51_775.0, 76_855.0,
                ],
                traction_stiffness: [
                    28_500.0, 28_975.0, 29_212.5, 29_450.0, 29_687.5, 29_925.0, 30_637.5, 33_250.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                peak_slip_angle: [0.21, 0.223, 0.23, 0.237, 0.245, 0.253, 0.278, 0.376],
                peak_slip_ratio: [0.12; 8],
            },
            _ => Self {
                index: 6,
                name: "(snow)".to_string(),
                carcass_radius: 0.305,
                rim_radius: 0.2,
                tread_depth: 0.01,
                carcass_thickness: 0.005,
                carcass_width: 0.205,
                tread_width: 0.18,
                tread_coverage: 0.5,
                sidewall_height: 0.133,
                pressure_ratio: 0.8,
                tread_elasticity: 5_000_000.0,
                wetness_design: 0.0,
                carcass_stiffness_lateral: 302_000.0,
                carcass_stiffness_torsional: 80_000.0,
                carcass_stiffness_vertical: 300_000.0,
                mass_skin_kg: 0.0216,
                mass_tread_kg: 3.283,
                mass_carcass_kg: 7.707,
                gas_volume_m3: 0.01054,
                performance_scale: 1.0,
                optimal_temp_k,
                surface_friction: [0.95, 0.95, 0.75, 1.0, 0.95, 1.0],
                wet_slope: [0.0; 6],
                wear_factor: [0.95, 0.95, 1.05, 0.95, 0.95, 0.975],
                wet_wear_factor: 1.0,
                tyre_heat_flow_ftr: 800.0,
                flex_heat_ftr: 1.0,
                sidewall_cooling_ftr: 6.0,
                conductance_pressure_knots_pa: [
                    50_000.0, 80_000.0, 100_000.0, 130_000.0, 150_000.0, 200_000.0,
                ],
                pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
                stiffness_pressure_factor: NGP_STF_FCT_P,
                temp_knots_k,
                rubber_grip_temp_factor: [1.0; 8],
                rubber_wear_temp_factor: NGP_RUB_WEAR,
                load_knots_n: RBR_LOAD_KNOTS_N,
                cornering_stiffness: [
                    31_500.0, 37_800.0, 40_845.0, 43_785.0, 46_620.0, 49_350.0, 57_225.0, 84_945.0,
                ],
                traction_stiffness: [
                    36_000.0, 36_600.0, 36_900.0, 37_200.0, 37_500.0, 37_800.0, 38_700.0, 42_000.0,
                ],
                cornering_grip_factor: NGP_CRN_MY,
                traction_grip_factor: NGP_TRCT_MY,
                #[allow(clippy::approx_constant)]
                peak_slip_angle: [0.25, 0.263, 0.27, 0.277, 0.285, 0.293, 0.318, 0.416],
                peak_slip_ratio: [0.30; 8],
            },
        };
        out.recompute_thermal_masses();
        out
    }

    #[must_use]
    pub fn default_for(surface: StageSurface) -> Self {
        Self::ngp75_compound(surface.default_tyre_index())
    }
}

/// Complete surface material and tyre compound database loaded from `Plugins/NGP.dll` + `physics.rbz`.
#[derive(Debug, Clone)]
pub struct SurfaceDatabase {
    pub gravity_z: f32,
    materials: HashMap<u8, SurfaceMaterial>,
    pub tyres: Vec<TyreCompound>,
    ngp_material_count: usize,
}

impl SurfaceDatabase {
    /// Loads `Plugins/NGP.dll`, `Physics/physics.lsp`, and `Physics/michelin/tyres.lsp` from `game_root`.
    pub fn load_from_game_root(game_root: &Path) -> Result<Self> {
        let vfs = RbrVfs::open_game_root(game_root)?;
        Self::load_from_vfs(&vfs)
    }

    pub fn load_from_vfs(vfs: &RbrVfs) -> Result<Self> {
        let phys_bytes = vfs
            .read("Physics/physics.lsp")
            .map_err(|_| PhysicsError::MissingAsset("Physics/physics.lsp".to_string()))?;
        let phys_text = rbr_formats::reader::decode_latin1(&phys_bytes);
        let phys_doc = LspDocument::parse_str(&phys_text)?;

        let gravity_z = phys_doc
            .root_block()
            .and_then(|root| root.field_vec3("vecGravity"))
            .map_or(-9.81, |g| g[2] as f32);

        // Extract `; id <N>` annotations from the raw physics.lsp text so each MaterialManager
        // entry binds cleanly to its byte ID in stage `.mat` tiles.
        let comment_ids = parse_material_id_comments(&phys_text);
        let mut materials = HashMap::new();

        if let Some(root) = phys_doc.root_block()
            && let Some(mm) = root.sub_block("MaterialManager")
        {
            let mut i = 0usize;
            while i + 1 < mm.body.len() {
                if let LspValue::Atom(key) = &mm.body[i]
                    && let Some(list) = mm.body[i + 1].as_list()
                    && let Some(blk) = LspBlock::from_list(list)
                {
                    if let Some(&id) = comment_ids
                        .get(&key.to_ascii_lowercase())
                        .or_else(|| comment_ids.get(&blk.header.to_ascii_lowercase()))
                    {
                        let mat = build_surface_material_from_lsp(id, blk.header, &blk);
                        materials.insert(id, mat);
                    }
                    i += 2;
                    continue;
                }
                i += 1;
            }
        }

        // Overlay bit-exact NGP 7.5 rev 779 surface parameters from `Plugins/NGP.dll!FUN_1004e3d0`
        // when present in the user's RBR installation.
        let mut ngp_material_count = 0usize;
        if let Ok(ngp_bytes) = vfs.read("Plugins/NGP.dll") {
            let ngp_mats = extract_ngp_dll_materials(&ngp_bytes);
            ngp_material_count = ngp_mats.len();
            for (id, raw) in ngp_mats {
                let name = materials
                    .get(&id)
                    .map_or_else(|| format!("NGP_Surface_{id}"), |m| m.name.clone());
                materials.insert(id, raw.into_surface_material(id, name));
            }
        }

        // Parse tyre compounds from `Physics/michelin/tyres.lsp` (or `pirelli/tyres.lsp`), then
        // overlay exact NGP 7.5 rev 779 in-memory compounds (`NGP.dll!0x1003f640` + `0x100b7a50`
        // + `0x100b8220..0x100b88e0`) whenever `Plugins/NGP.dll` is present.
        let mut tyres = Vec::new();
        let tyre_bytes = vfs
            .read("Physics/michelin/tyres.lsp")
            .or_else(|_| vfs.read("Physics/pirelli/tyres.lsp"))
            .ok();
        if let Some(bytes) = tyre_bytes
            && let Ok(doc) = LspDocument::parse_bytes(&bytes)
            && let Some(root) = doc.root_block()
        {
            for idx in 0..7 {
                let key = format!("TyreType{idx:02}");
                if let Some(blk) = root.sub_block(&key) {
                    tyres.push(parse_tyre_compound(idx, &blk));
                }
            }
        }
        if ngp_material_count > 0 {
            let mut ngp_tyres = Vec::with_capacity(7);
            for idx in 0..7 {
                let mut compound = TyreCompound::ngp75_compound(idx);
                if let Some(existing) = tyres.iter().find(|t| t.index == idx)
                    && !existing.name.is_empty()
                {
                    compound.name = existing.name.clone();
                }
                ngp_tyres.push(compound);
            }
            tyres = ngp_tyres;
        }

        if materials.is_empty() {
            return Err(PhysicsError::InvalidData(
                "Physics/physics.lsp yielded zero surface materials".to_string(),
            ));
        }

        Ok(Self {
            gravity_z,
            materials,
            tyres,
            ngp_material_count,
        })
    }

    /// Inserts or replaces a surface material entry (useful for synthetic test stages).
    pub fn insert_material(&mut self, mat: SurfaceMaterial) {
        self.materials.insert(mat.id, mat);
    }

    #[must_use]
    pub fn get_material(&self, id: u8) -> Option<&SurfaceMaterial> {
        self.materials.get(&id)
    }

    #[must_use]
    pub fn material(&self, id: u8) -> SurfaceMaterial {
        self.materials
            .get(&id)
            .cloned()
            .unwrap_or_else(|| SurfaceMaterial::fallback(id))
    }

    #[must_use]
    pub fn material_count(&self) -> usize {
        self.materials.len()
    }

    /// Number of surface materials overlaid directly from `Plugins/NGP.dll` rev 779 (`144` when loaded).
    #[must_use]
    pub const fn ngp_material_count(&self) -> usize {
        self.ngp_material_count
    }

    #[must_use]
    pub fn tyre_for_surface(&self, surface: StageSurface) -> TyreCompound {
        let idx = surface.default_tyre_index();
        self.tyres
            .iter()
            .find(|t| t.index == idx)
            .cloned()
            .unwrap_or_else(|| TyreCompound::default_for(surface))
    }
}

impl Default for SurfaceDatabase {
    fn default() -> Self {
        let mut materials = HashMap::new();
        let tarmac = SurfaceMaterial::synthetic_tarmac();
        let gravel = SurfaceMaterial::synthetic_gravel();
        let snow = SurfaceMaterial::synthetic_snow();
        materials.insert(tarmac.id, tarmac);
        materials.insert(gravel.id, gravel);
        materials.insert(snow.id, snow);
        Self {
            gravity_z: -9.81,
            materials,
            tyres: (0..7).map(TyreCompound::ngp75_compound).collect(),
            ngp_material_count: 0,
        }
    }
}

/// Raw decoded call record from `NGP.dll!FUN_1004e3d0` -> `FUN_100b8730`.
#[derive(Debug, Clone, Copy)]
struct NgpRawMaterial {
    surface_type: u8,
    flags: u32,
    args: [f32; 17],
}

impl NgpRawMaterial {
    /// Maps `FUN_100b8730` stack arguments `p[0..17]` (verified against RBR's `Material`
    /// reflection table at `0x007cade8..0x007caf08`) into [`SurfaceMaterial`].
    fn into_surface_material(self, id: u8, name: String) -> SurfaceMaterial {
        let p = self.args;
        SurfaceMaterial {
            id,
            name,
            surface_type: SurfaceType::from_u8(self.surface_type),
            grip_static: p[0],
            grip_kinetic: p[1],
            grip_static_soil: p[2],
            grip_kinetic_soil: p[3],
            sink_factor: p[4],
            solid_ground_offset: p[5],
            soil_thickness: p[6],
            soil_density: p[7],
            rolling_resistance: p[8],
            wetness: p[9],
            // p[10] -> +0x28 sidewall wet-cooling multiplier; p[11] -> +0xd8 BumpFrequency (wavelength m); p[12] -> +0xc8 BumpAmplitude
            sidewall_wet_cooling: p[10],
            bump_frequency: p[11],
            bump_amplitude: p[12],
            coll_my_high: p[13],
            coll_my_low: p[14],
            restitution_high: p[15],
            restitution_low: p[16],
            flags: self.flags,
            from_ngp_dll: true,
        }
    }
}

/// Extracts all authentic NGP 7.5 rev 779 surface materials directly from `Plugins/NGP.dll`
/// by locating `FUN_1004e3d0`'s `cmpl $0x30b, %eax; jne rel32` revision guard and decoding every
/// `FUN_100b8730` call in the verified rev-779 branch.
///
/// Provenance: ngp_dll:0x1004e3d0
fn extract_ngp_dll_materials(bytes: &[u8]) -> HashMap<u8, NgpRawMaterial> {
    let mut out = HashMap::new();
    // Pattern: `3d 0b 03 00 00 0f 85 <rel32>` (`cmpl $779, %eax; jne fallback_branch`)
    const PAT: [u8; 7] = [0x3d, 0x0b, 0x03, 0x00, 0x00, 0x0f, 0x85];
    let Some(pos) = bytes.windows(PAT.len()).position(|w| w == PAT) else {
        return out;
    };
    if pos + 11 > bytes.len() {
        return out;
    }
    let rel = i32::from_le_bytes(bytes[pos + 7..pos + 11].try_into().unwrap_or([0; 4]));
    let Some(end_off) = (pos + 11).checked_add_signed(rel as isize) else {
        return out;
    };
    if end_off <= pos || end_off > bytes.len() {
        return out;
    }

    // Back up before `cmpl $0x30b` to the first `push flags; push type; sub esp, 0x44; lea ecx, [esi+0x24]`.
    let search_lo = pos.saturating_sub(140);
    const FIRST_MARK: [u8; 6] = [0x83, 0xec, 0x44, 0x8d, 0x4e, 0x24];
    let Some(rel_mark) = bytes[search_lo..pos]
        .windows(FIRST_MARK.len())
        .rposition(|w| w == FIRST_MARK)
    else {
        return out;
    };
    let start_off = (search_lo + rel_mark).saturating_sub(4);

    let mut cur_flags = 0u32;
    let mut cur_type = 0u8;
    let mut cur_disp: Option<i32> = None;
    let mut arg_vals = [0.0f32; 17];
    let mut arg_mask = 0u32;

    let mut i = start_off;
    while i < end_off {
        let b = bytes[i];
        if b == 0x6a
            && i + 7 <= end_off
            && bytes[i + 2] == 0x6a
            && bytes[i + 4..i + 7] == [0x83, 0xec, 0x44]
        {
            cur_flags = bytes[i + 1] as i8 as i32 as u32;
            cur_type = bytes[i + 3];
            arg_vals = [0.0; 17];
            arg_mask = 0;
            i += 7;
        } else if i + 3 <= end_off && bytes[i] == 0x8d && bytes[i + 1] == 0x4e {
            cur_disp = Some(i32::from(bytes[i + 2] as i8));
            i += 3;
        } else if i + 6 <= end_off && bytes[i] == 0x8d && bytes[i + 1] == 0x8e {
            cur_disp = Some(i32::from_le_bytes(
                bytes[i + 2..i + 6].try_into().unwrap_or([0; 4]),
            ));
            i += 6;
        } else if i + 8 <= end_off
            && bytes[i] == 0xc7
            && bytes[i + 1] == 0x44
            && bytes[i + 2] == 0x24
        {
            let off = bytes[i + 3] as usize;
            let val = f32::from_le_bytes(bytes[i + 4..i + 8].try_into().unwrap_or([0; 4]));
            if off.is_multiple_of(4) && off / 4 < 17 {
                arg_vals[off / 4] = val;
                arg_mask |= 1u32 << (off / 4);
            }
            i += 8;
        } else if i + 7 <= end_off
            && bytes[i] == 0xc7
            && bytes[i + 1] == 0x04
            && bytes[i + 2] == 0x24
        {
            let val = f32::from_le_bytes(bytes[i + 3..i + 7].try_into().unwrap_or([0; 4]));
            arg_vals[0] = val;
            arg_mask |= 1u32;
            i += 7;
        } else if i + 11 <= end_off && bytes[i..i + 7] == PAT {
            i += 11;
        } else if b == 0xe8 && i + 5 <= end_off {
            if let Some(disp) = cur_disp
                && arg_mask == (1u32 << 17) - 1
                && disp >= 0x24
                && (disp - 0x24) % 0x160 == 0
            {
                let slot = (disp - 0x24) / 0x160;
                if let Ok(id) = u8::try_from(slot) {
                    out.insert(
                        id,
                        NgpRawMaterial {
                            surface_type: cur_type,
                            flags: cur_flags,
                            args: arg_vals,
                        },
                    );
                }
            }
            cur_disp = None;
            arg_mask = 0;
            i += 5;
        } else {
            i += 1;
        }
    }
    out
}

/// Exact NGP 7.5 Kelvin temperature knots and initial/operating temperature per `TyreType00..06`
/// (`NGP.dll!0x1005ab90` lines 158-217).
fn ngp_temperature_profile(tyre_index: usize) -> ([f32; 8], f32) {
    let base = if tyre_index <= 2 {
        [293.15, 313.15, 323.15, 333.15, 363.15, 373.15, 383.15, 403.15]
    } else {
        [298.15, 318.15, 328.15, 338.15, 368.15, 378.15, 388.15, 408.15]
    };
    let (shift, opt_k) = match tyre_index {
        0 => (0.0, 338.15),   // tarmac dry (0x43a91333)
        1 => (-10.0, 328.15), // tarmac inter (0x43a41333)
        2 => (-20.0, 318.15), // tarmac wet (0x439f1333)
        3 => (0.0, 343.15),   // gravel dry (0x43ab9333)
        5 => (-20.0, 323.15), // gravel wet (0x43a19333)
        _ => (-10.0, 333.15), // gravel inter (4) & snow (6) (0x43a69333)
    };
    let mut knots = base;
    for k in &mut knots {
        *k += shift;
    }
    (knots, opt_k)
}

/// Exact piecewise-linear lookup with endpoint clamping (`RBR 0x00528980`).
#[inline]
fn interp_nonuniform<const N: usize>(knots: &[f32; N], values: &[f32; N], x: f32) -> f32 {
    if x <= knots[0] {
        return values[0];
    }
    for i in 0..(N - 1) {
        if x <= knots[i + 1] {
            let span = (knots[i + 1] - knots[i]).max(1e-6);
            let t = ((x - knots[i]) / span).clamp(0.0, 1.0);
            return values[i] + (values[i + 1] - values[i]) * t;
        }
    }
    values[N - 1]
}

fn parse_material_id_comments(text: &str) -> HashMap<String, u8> {
    let mut map = HashMap::new();
    for line in text.lines() {
        let Some(semi) = line.find(';') else {
            continue;
        };
        let comment = &line[semi + 1..];
        let Some(id_pos) = comment.to_ascii_lowercase().find("id ") else {
            continue;
        };
        let digits: String = comment[id_pos + 3..]
            .chars()
            .skip_while(|c| c.is_ascii_whitespace())
            .take_while(char::is_ascii_digit)
            .collect();
        let Ok(id) = digits.parse::<u8>() else {
            continue;
        };
        let before = line[..semi].trim();
        if let Some(key) = before.split_whitespace().next() {
            map.insert(key.to_ascii_lowercase(), id);
        }
        if let Some(q0) = before.find('"')
            && let Some(q1) = before[q0 + 1..].find('"')
        {
            let quoted = &before[q0 + 1..q0 + 1 + q1];
            map.insert(quoted.to_ascii_lowercase(), id);
        }
    }
    map
}

fn build_surface_material_from_lsp(id: u8, name: &str, blk: &LspBlock<'_>) -> SurfaceMaterial {
    let type_raw = blk.field_f64("Type").unwrap_or(0.0).round() as u8;
    let surface_type = SurfaceType::from_u8(type_raw);
    let low = name.to_ascii_lowercase();

    let raw_my_static = blk.field_f64("myStatic").unwrap_or(0.3) as f32;
    let raw_water = blk.field_f64("WaterFactor").map(|v| v as f32);

    // If physics.lsp has authentic non-placeholder friction (vanilla RBR or custom physics.lsp),
    // respect its numbers directly; otherwise synthesize NGP-like fallback until NGP.dll overlays it.
    if (raw_my_static - 0.3).abs() > 0.01 && raw_my_static > 0.1 {
        let grip_static = raw_my_static;
        let grip_kinetic = blk
            .field_f64("myKinetic")
            .map_or(grip_static * 0.84, |v| v as f32);
        return SurfaceMaterial {
            id,
            name: name.to_string(),
            surface_type,
            grip_static,
            grip_kinetic,
            grip_static_soil: blk.field_f64("myStaticSoil").unwrap_or(0.0) as f32,
            grip_kinetic_soil: blk.field_f64("myKineticSoil").unwrap_or(0.0) as f32,
            sink_factor: blk.field_f64("SinkFactor").unwrap_or(0.0) as f32,
            solid_ground_offset: blk.field_f64("SolidGroundOffset").unwrap_or(0.0) as f32,
            soil_thickness: blk.field_f64("SoilThickness").unwrap_or(0.0) as f32,
            soil_density: blk.field_f64("SoilDensity").unwrap_or(0.0) as f32,
            rolling_resistance: blk
                .field_f64("RollingResistance")
                .map_or(surface_type.baseline_rolling_resistance(), |v| v as f32),
            bump_frequency: blk.field_f64("BumpFrequency").unwrap_or(0.5) as f32,
            bump_amplitude: blk.field_f64("BumpAmplitude").unwrap_or(0.001) as f32,
            wetness: raw_water.unwrap_or(0.0),
            sidewall_wet_cooling: 0.0,
            coll_my_high: blk.field_f64("CollMyHigh").unwrap_or(0.8) as f32,
            coll_my_low: blk.field_f64("CollMyLow").unwrap_or(0.3) as f32,
            restitution_high: blk.field_f64("eHigh").unwrap_or(0.05) as f32,
            restitution_low: blk.field_f64("eLow").unwrap_or(0.02) as f32,
            flags: blk.field_f64("Flags").unwrap_or(5.0).round() as u32,
            from_ngp_dll: false,
        };
    }

    let wetness = raw_water.unwrap_or(if low.contains("wet") || low.contains("water") {
        1.0
    } else if low.contains("damp") {
        0.25
    } else if surface_type == SurfaceType::Snow {
        1.0
    } else {
        0.0
    });

    let mut grip = surface_type.baseline_grip();
    if low.contains("ice") {
        grip *= 0.62;
    } else if low.contains("deeper") {
        grip *= 0.95;
    } else if low.contains("covered") {
        grip *= 0.90;
    } else if low.contains("sprinkled") {
        grip *= 0.94;
    } else if low.contains("soft") {
        grip *= 0.88;
    }
    grip *= 1.0 - wetness * 0.16;

    let mut rr = surface_type.baseline_rolling_resistance();
    if low.contains("deeper") || low.contains("snowwall") {
        rr *= 1.35;
    } else if low.contains("deep") {
        rr *= 1.15;
    }

    let (soil_thick, sink_factor, soil_density, ground_off) = match surface_type {
        SurfaceType::Gravel | SurfaceType::Dirt => (0.012, 2.0e-7, 1300.0, -0.008),
        SurfaceType::Snow => (0.015, 1.6e-7, 1150.0, -0.012),
        _ => (0.0, 0.0, 0.0, 0.0),
    };

    SurfaceMaterial {
        id,
        name: name.to_string(),
        surface_type,
        grip_static: grip,
        grip_kinetic: grip * 0.83,
        grip_static_soil: if soil_thick > 0.0 { grip * 0.94 } else { 0.0 },
        grip_kinetic_soil: if soil_thick > 0.0 { grip * 0.74 } else { 0.0 },
        sink_factor,
        solid_ground_offset: ground_off,
        soil_thickness: soil_thick,
        soil_density,
        rolling_resistance: rr,
        bump_frequency: blk.field_f64("BumpFrequency").unwrap_or(0.5) as f32,
        bump_amplitude: blk.field_f64("BumpAmplitude").unwrap_or(0.001) as f32,
        wetness,
        sidewall_wet_cooling: 0.0,
        coll_my_high: 0.8,
        coll_my_low: 0.3,
        restitution_high: 0.05,
        restitution_low: 0.02,
        flags: 5,
        from_ngp_dll: false,
    }
}

fn parse_tyre_compound(index: usize, blk: &LspBlock<'_>) -> TyreCompound {
    let fallback = TyreCompound::ngp75_compound(index);
    let (temp_knots_k, optimal_temp_k) = ngp_temperature_profile(index);

    let mut surface_friction = fallback.surface_friction;
    let mut wet_slope = fallback.wet_slope;
    let mut wear_factor = fallback.wear_factor;
    for t in 0..6 {
        if let Some(v) = blk.field_f64(&format!("SFric_T{t}")) {
            surface_friction[t] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("WetSlope_T{t}")) {
            wet_slope[t] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("WearFtr_T{t}")) {
            wear_factor[t] = v as f32;
        }
    }
    let wet_wear_factor = blk
        .field_f64("WetWearFactor")
        .map_or(fallback.wet_wear_factor, |v| v as f32);

    let mut stiffness_pressure_factor = fallback.stiffness_pressure_factor;
    for (p, dst) in stiffness_pressure_factor.iter_mut().enumerate() {
        if let Some(v) = blk.field_f64(&format!("StfFct_P{p}")) {
            *dst = v as f32;
        }
    }

    let mut rubber_grip_temp_factor = fallback.rubber_grip_temp_factor;
    let mut rubber_wear_temp_factor = fallback.rubber_wear_temp_factor;
    for t in 0..8 {
        if let Some(v) = blk.field_f64(&format!("RubMyFct_T{t}")) {
            rubber_grip_temp_factor[t] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("RubWear_T{t}")) {
            rubber_wear_temp_factor[t] = v as f32;
        }
    }

    let mut cornering_stiffness = fallback.cornering_stiffness;
    let mut traction_stiffness = fallback.traction_stiffness;
    let mut cornering_grip_factor = fallback.cornering_grip_factor;
    let mut traction_grip_factor = fallback.traction_grip_factor;
    let mut peak_slip_angle = fallback.peak_slip_angle;
    let mut peak_slip_ratio = fallback.peak_slip_ratio;
    for l in 0..8 {
        if let Some(v) = blk.field_f64(&format!("CrnStf_L{l}")) {
            cornering_stiffness[l] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("TrctStf_L{l}")) {
            traction_stiffness[l] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("CrnMyFct_L{l}")) {
            cornering_grip_factor[l] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("TrctMyFct_L{l}")) {
            traction_grip_factor[l] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("SlpPkCrn_L{l}")) {
            peak_slip_angle[l] = v as f32;
        }
        if let Some(v) = blk.field_f64(&format!("SlpPkTrct_L{l}")) {
            peak_slip_ratio[l] = v as f32;
        }
    }

    let mut out = TyreCompound {
        index,
        name: blk.header.to_string(),
        carcass_radius: sanitize_geom(
            blk.field_f64("CarcassRadius")
                .unwrap_or(f64::from(fallback.carcass_radius)) as f32,
            fallback.carcass_radius,
            0.10,
            2.0,
        ),
        rim_radius: sanitize_geom(
            blk.field_f64("RimRadius")
                .unwrap_or(f64::from(fallback.rim_radius)) as f32,
            fallback.rim_radius,
            0.05,
            1.8,
        ),
        tread_depth: sanitize_geom(
            blk.field_f64("TreadDepth")
                .unwrap_or(f64::from(fallback.tread_depth)) as f32,
            fallback.tread_depth,
            0.001,
            0.25,
        ),
        carcass_thickness: sanitize_geom(
            blk.field_f64("CarcassThickness")
                .unwrap_or(f64::from(fallback.carcass_thickness)) as f32,
            fallback.carcass_thickness,
            0.001,
            0.25,
        ),
        carcass_width: sanitize_geom(
            blk.field_f64("CarcassWidth")
                .unwrap_or(f64::from(fallback.carcass_width)) as f32,
            fallback.carcass_width,
            0.05,
            2.0,
        ),
        tread_width: sanitize_geom(
            blk.field_f64("TreadWidth")
                .unwrap_or(f64::from(fallback.tread_width)) as f32,
            fallback.tread_width,
            0.05,
            2.0,
        ),
        tread_coverage: sanitize_geom(
            blk.field_f64("TreadCoverage")
                .unwrap_or(f64::from(fallback.tread_coverage)) as f32,
            fallback.tread_coverage,
            0.05,
            1.5,
        ),
        sidewall_height: sanitize_geom(
            blk.field_f64("SideWallHeight")
                .unwrap_or(f64::from(fallback.sidewall_height)) as f32,
            fallback.sidewall_height,
            0.02,
            1.5,
        ),
        pressure_ratio: blk
            .field_f64("PressureRatio")
            .unwrap_or(f64::from(fallback.pressure_ratio)) as f32,
        tread_elasticity: blk
            .field_f64("TreadElasticity")
            .unwrap_or(f64::from(fallback.tread_elasticity)) as f32,
        wetness_design: blk
            .field_f64("WetnessDesign")
            .unwrap_or(f64::from(fallback.wetness_design)) as f32,
        carcass_stiffness_lateral: sanitize_geom(
            blk.field_f64("CarcassStiffnessLateral")
                .unwrap_or(f64::from(fallback.carcass_stiffness_lateral)) as f32,
            fallback.carcass_stiffness_lateral,
            1_000.0,
            1.0e8,
        ),
        carcass_stiffness_torsional: sanitize_geom(
            blk.field_f64("CarcassStiffnessTorsional")
                .unwrap_or(f64::from(fallback.carcass_stiffness_torsional)) as f32,
            fallback.carcass_stiffness_torsional,
            1_000.0,
            1.0e8,
        ),
        carcass_stiffness_vertical: sanitize_geom(
            blk.field_f64("CarcassStiffnessVertical")
                .unwrap_or(f64::from(fallback.carcass_stiffness_vertical)) as f32,
            fallback.carcass_stiffness_vertical,
            1_000.0,
            1.0e8,
        ),
        mass_skin_kg: fallback.mass_skin_kg,
        mass_tread_kg: fallback.mass_tread_kg,
        mass_carcass_kg: fallback.mass_carcass_kg,
        gas_volume_m3: fallback.gas_volume_m3,
        performance_scale: 1.0,
        optimal_temp_k,
        surface_friction,
        wet_slope,
        wear_factor,
        wet_wear_factor,
        tyre_heat_flow_ftr: fallback.tyre_heat_flow_ftr,
        flex_heat_ftr: blk
            .field_f64("FlexHeatFtr_NGP")
            .filter(|v| v.is_finite() && *v > 0.0)
            .map_or(fallback.flex_heat_ftr, |v| v as f32),
        sidewall_cooling_ftr: fallback.sidewall_cooling_ftr,
        conductance_pressure_knots_pa: fallback.conductance_pressure_knots_pa,
        pressure_knots_pa: RBR_PRESSURE_KNOTS_PA,
        stiffness_pressure_factor,
        temp_knots_k,
        rubber_grip_temp_factor,
        rubber_wear_temp_factor,
        load_knots_n: RBR_LOAD_KNOTS_N,
        cornering_stiffness,
        traction_stiffness,
        cornering_grip_factor,
        traction_grip_factor,
        peak_slip_angle,
        peak_slip_ratio,
    };
    out.recompute_thermal_masses();
    out
}
