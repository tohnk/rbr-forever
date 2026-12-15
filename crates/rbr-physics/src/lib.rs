//! Native NGP 7.5 vehicle dynamics, stage `.col`/`.mat` BVH collision, and surface/tyre physics.
//!
//! # Coordinate Convention
//!
//! Physics operates strictly in **RBR's native right-handed Z-up world frame** (`+Z` up, gravity
//! `(0, 0, -9.81)`), matching `.col`, `.trk`, `.lbs` drivelines, and car `.lsp` `_VF` coordinates
//! (`+X` left, `-Y` forward, `+Z` up).
//!
//! Conversion to `rbr-render`'s left-handed Y-up frame swaps Y and Z (`P = diag_swap(y, z)`):
//! - Points/vectors: [`phys_to_render`] `(x, y, z) -> (x, z, y)` and [`render_to_phys`] (self-inverse).
//! - Rigid-body frames: [`body_to_render_mat4`] computes `P * M_phys * P^{-1}`, which has
//!   determinant `+1` (no winding flip) for every 3D orientation.

pub mod body_collision;
pub mod car_config;
pub mod collision;
pub mod damage_graph;
pub mod drivetrain;
pub mod surface;
pub mod tyre;
pub mod vehicle;

use glam::{Mat4, Quat, Vec3};
use thiserror::Error;

pub use body_collision::{
    ChassisHull, ChassisHullEdge, ChassisHullFace, ChassisImpactEvent, ChassisProbe,
    ChassisStepReport, DamageZone, DynamicPropBody, DynamicPropKind, GatheredWorldContact,
    HullRayHit, MAX_DYNAMIC_PROPS, NGP_DAMAGE_REF_INV_MASS, STATIC_HARD_CONTACT_MIN_APPROACH_MPS,
    SweptHullContact, WorldChassisHull, apply_zone_impact_damage,
    apply_zone_impact_damage_for_mass, build_chassis_probes, classify_legacy_damage_zone,
    collect_swept_hull_contacts, collide_dynamic_props_with_chassis,
    generate_hull_world_contacts, integrate_remaining_substep_pose,
    interpolate_pose_to_toi, prune_bendable_and_min_toi, push_dynamic_prop,
    solve_hard_contact_impulse, solve_hard_contact_impulse_classified, step_chassis_collision,
    step_chassis_collision_with_toi, step_dynamic_props,
};
pub use car_config::{
    ActiveDiffMap, BrakeFadeConfig, BrakeThermalWheelConfig, CarPhysicsConfig, ChassisBoundsConfig,
    DiffConfig, DiffType, DriveConfig, DrivetrainType, EngineConfig, EngineThermalConfig,
    GearTorqueSummary, HingedBodyConfig, HingedStopSpringConfig, MountedBodyConfig,
    PhysicsPackSummary, StaticGeometryReadout, StrutKinematicsConfig, StrutPose, SuspensionEval,
    TurboConfig, WheelConfig, list_physics_packs, resolve_physics_for_car,
};
pub use collision::{
    BrakeWallHit, BreakablePropSpec, ChassisHit, CollisionObjectKind, DampingVolumeHit,
    LBS_PROP_KEY_BIT, StageCollision, StageSurfaceOutcome, SurfaceHit, WorldCollisionTriangle,
    lbs_prop_key, segment_triangle_contact,
};
pub use damage_graph::{
    BASE_CATASTROPHIC_THRESH_NS, BASE_DEFORM_FACTOR, BASE_SIGNAL_THRESH_NS,
    CATASTROPHIC_WEIGHT_ONE_ZONES, DamageCallbackKind, DamageDifficulty, DamageImpactResult,
    SCRAPE_IMPULSE_SCALE, ZoneBinding, accumulate_deform_zone, apply_impact_64zone,
    apply_scrape_impact_64zone, catastrophic_engine_kill, damage_lcg_jitter, damage_lcg_unit,
    damage_mass_scale, dispatch_zone_components, execute_damage_callback, unscale_by_damage_scale,
    zone_bindings, zone_catastrophic_weight, zone_damage_neighbors, zone_deform_neighbors,
};
pub use drivetrain::{
    COOLANT_BOIL_TEMP_K, COOLANT_CP_J_KG_K, COOLANT_LATENT_HEAT_J_KG, ClutchBiteMode,
    DrivetrainOutput, DrivetrainStepInput, ENGINE_BLOCK_CP_J_KG_K, GAS_R_AIR, GasChamber,
    NGP_REF_AIR_DENSITY, NREPAIR_SEVERITY_WEIGHTS, PowertrainState, PowertrainStepInput,
    RepairChannel, VehicleDamageState, advance_crank_angle, apply_gear_crunch_wear,
    compute_gear_grind_pitch, coolant_boiloff, coolant_fluid_mix, engine_throttle_opening,
    eval_compressor_map, eval_lut16, eval_nrepair_threshold_table, eval_turbine_map,
    eval_uniform_lut, evaluate_als_afterburn_factor, evaluate_brake_temp_cof,
    evaluate_engine_torque, evaluate_engine_torque_full, evaluate_engine_torque_ngp,
    evaluate_rev_limiter_cylinder_mask, fast_pow_1_5, fast_pow_5_7, fast_pow_quarter,
    gas_enthalpy_proxy, isa_atmosphere, ngp_classify_5tier, part_severity_bstrings_key,
    part_severity_label, step_brakes_and_thermal, step_cylinder_gasket_wear, step_drivetrain,
    step_powertrain, step_thermostat_circulation, turbo_map_speed_bracket,
    check_gear_torque_overload_popout,
};
pub use surface::{
    StageSurface, SurfaceDatabase, SurfaceMaterial, SurfaceType, TyreCompound, WheelTyreOverride,
};
pub use tyre::{
    ATMOSPHERIC_PRESSURE_PA, TyreDynamicState, TyreForces, TyrePunctureState, TyreStepInput,
    contact_conductance, contact_conductance_with_knots, eval_rbr_slip_curve, evaluate_tyre_forces, ngp_inclination_grip_scale,
    step_tyre_forces, step_tyre_thermal, step_tyre_thermal_full, step_tyre_wear,
    step_static_scrub_aligning_torque,
};
pub use vehicle::{
    CarInputs, FIXED_DT, FfbSettings, PassengerGForceState, StageWearState, VehicleSim,
    VehicleSnapshot, VehicleState, VehicleStateFingerprint, WheelId, WheelState,
    compute_wheel_rim_floor_radii, flat_test_stage, flat_test_stage_with_surfaces,
    hinged_aero_flap_torque, hinged_frame_rot_bf_to_rf, hinged_parent_inertial_accel,
    hinged_stop_spring_torque, probe_wheel_three_ray_contact, step_hinged_panel_1dof,
};

/// Errors produced while loading stage collision, surface tables, or car physics packs.
#[derive(Debug, Error)]
pub enum PhysicsError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("format parse error: {0}")]
    Format(#[from] rbr_formats::FormatError),
    #[error("missing physics asset: {0}")]
    MissingAsset(String),
    #[error("invalid physics data: {0}")]
    InvalidData(String),
}

pub type Result<T> = std::result::Result<T, PhysicsError>;

/// Converts a position or vector from RBR Physics RH Z-up `(x, y_horiz, z_up)` to
/// `rbr-render` LH Y-up `(x, y_up, z_horiz)`.
#[inline]
#[must_use]
pub const fn phys_to_render(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

/// Converts a position or vector from `rbr-render` LH Y-up `(x, y_up, z_horiz)` to
/// RBR Physics RH Z-up `(x, y_horiz, z_up)`.
#[inline]
#[must_use]
pub const fn render_to_phys(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

/// Builds the exact `rbr-render` LH Y-up 4x4 transform matrix (`det = +1`) for a vehicle whose
/// `.sgc` origin (at `_VF (0, 0, 0)`) is at `car_origin_phys` with orientation `rot_phys` in
/// physics RH Z-up world space.
///
/// Car `_VF` axes are `+X` left, `+Y` backward (`-Y` forward), `+Z` up; car `.sgc` axes are
/// `+X` left, `+Y` up, `+Z` backward (`-Z` forward). Conjugating by the Y/Z swap `P` preserves
/// handedness (`det = +1`) for all 3D yaw/pitch/roll states.
#[must_use]
pub fn body_to_render_mat4(car_origin_phys: Vec3, rot_phys: Quat) -> Mat4 {
    let body_left = phys_to_render(rot_phys * Vec3::X);
    let body_up = phys_to_render(rot_phys * Vec3::Z);
    let body_back = phys_to_render(rot_phys * Vec3::Y);
    let origin = phys_to_render(car_origin_phys);
    Mat4::from_cols(
        body_left.extend(0.0),
        body_up.extend(0.0),
        body_back.extend(0.0),
        origin.extend(1.0),
    )
}

/// Builds a physics Z-up orientation quaternion facing horizontal unit direction `forward_phys`
/// with world `+Z` up (so local `-Y` maps to `forward_phys`, local `+Z` maps to `+Z`, and
/// local `+X` maps to `forward_phys.cross(Z)`? Wait: verify RH basis `left × back = up`!).
///
/// Check: `back = -forward_phys`, `up = Vec3::Z`, `left = back.cross(up)`?
/// Let's verify with `forward = (0, -1, 0)` (identity):
/// `back = (0, 1, 0)`, `up = (0, 0, 1)` -> `back × up = (1, 0, 0) = +X = left`!
/// `left × back = (1, 0, 0) × (0, 1, 0) = (0, 0, 1) = up`! Exact right-handed basis!
#[must_use]
pub fn orientation_from_forward_phys(forward_phys: Vec3) -> Quat {
    let fwd = Vec3::new(forward_phys.x, forward_phys.y, 0.0).normalize_or(Vec3::NEG_Y);
    let back = -fwd;
    let up = Vec3::Z;
    let left = back.cross(up).normalize_or(Vec3::X);
    let mat = glam::Mat3::from_cols(left, back, up);
    Quat::from_mat3(&mat).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn body_to_render_is_proper_rotation_for_all_axes() {
        let cases = [
            Quat::IDENTITY,
            Quat::from_rotation_z(1.23),
            Quat::from_rotation_x(0.35),
            Quat::from_rotation_y(-0.22),
            orientation_from_forward_phys(Vec3::new(0.6, 0.8, 0.0)),
            Quat::from_euler(glam::EulerRot::ZYX, 0.9, -0.15, 0.25),
        ];
        for rot in cases {
            let m = body_to_render_mat4(Vec3::new(10.0, 20.0, 30.0), rot);
            let det = m.determinant();
            assert!((det - 1.0).abs() < 1e-4, "expected det=+1, got {det}");

            // Verify P * (rot * v_vf + origin) == m * P(v_vf) for an arbitrary car-local point.
            let p_vf = Vec3::new(0.75, -2.32, 0.31);
            let origin = Vec3::new(10.0, 20.0, 30.0);
            let via_phys = phys_to_render(rot * p_vf + origin);
            let via_mat = m.transform_point3(phys_to_render(p_vf));
            assert!(
                (via_phys - via_mat).length() < 1e-4,
                "isomorphism mismatch: {via_phys:?} vs {via_mat:?}"
            );
        }
    }
}
