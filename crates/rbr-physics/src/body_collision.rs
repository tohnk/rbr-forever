//! Multi-contact rigid-body chassis collision solver, wall-scraping friction, bendable/breakable
//! trackside objects, `.col` brake walls, `.col` water hydrodynamic drag, and zone-based impact
//! damage routing.
//!
//! Independently derived from:
//! - `RichardBurnsRally_SSE.exe!0x004fc1a0` (`CCollisionSolver` impulse, speed-blended restitution
//!   & coupled Coulomb tangential friction)
//! - `RichardBurnsRally_SSE.exe!0x0052a0e0` (`CRigidBody::ApplyCollisionImpulse`, `0.6` angular
//!   impulse damping)
//! - `RichardBurnsRally_SSE.exe!0x004fb890` & `0x004fc590` (multi-contact penetration projection,
//!   `0.03 m` per-substep position correction clamp)
//! - `RichardBurnsRally_SSE.exe!0x0052b9f0` (`CRigidBody::SolveRestingContact` resting stiffness
//!   `m*g/0.03`, `1.5*m*g` cap, separating-velocity ramp, wall-scraping friction, and `+BENDABLE`
//!   compliance `k = eLow`, `F_max = eHigh`)
//! - `RichardBurnsRally_SSE.exe!0x004e7ad0` (`.col` brake-wall ribbon `wall_friction` drag + `(0,0,-0.3)` lever torque + yaw damping)
//! - `RichardBurnsRally_SSE.exe!0x004e7dc0` (high-spin `> 5 rad/s` quadratic angular damping)
//! - `RichardBurnsRally_SSE.exe!0x004e3a10` / `0x004e4570` / `Physics/physics.lsp` (`BrakeWallBuffer/Factor/Damping = 2.0`)
//! - `RichardBurnsRally_SSE.exe!0x004fb110` / `0x004fb220` (`.col` water surface quads + hydrodynamic splash drag)
//! - `RichardBurnsRally_SSE.exe!0x004f12a0` / `0x004ef680` / `NGP.dll!0x1018544c` (`500 N·s`
//!   damage threshold, `11000 N·s` catastrophic scale, and neighbor zone propagation)

use std::collections::BTreeSet;

use glam::{Mat4, Quat, Vec2, Vec3};
use rbr_formats::sgc::SgcDetachablePanelKind;

use crate::body_to_render_mat4;
use crate::car_config::ChassisBoundsConfig;
use crate::collision::{CollisionObjectKind, StageCollision};
use crate::drivetrain::VehicleDamageState;

/// Maximum concurrent 6-DOF tumbling breakable props and detached car panels (`MAX_DYNAMIC_PROPS`).
pub const MAX_DYNAMIC_PROPS: usize = 48;

/// Category of a live 6-DOF tumbling prop spawned from a knocked trackside obstacle or detached car panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DynamicPropKind {
    /// Knocked-down `.fnc` fence post or wooden stake.
    FencePost,
    /// Knocked-down `.trk` / BTB `CollisionModel==1` trackside prop / marker / bale.
    BreakableProp,
    /// Detached rally car body panel (`RBR!0x0046b160`, `0x0051fd00`).
    DetachedCarPanel(SgcDetachablePanelKind),
}

/// Live 6-DOF tumbling rigid body for knocked breakable props and detached car panels
/// (`RBR!0x0051fd00` `CMountedRigidBody::DetachFromParent` velocity/spin handoff).
///
/// Provenance: rbr_sse_non4gb:0x0051fd00, rbr_sse_non4gb:0x00522100
#[derive(Debug, Clone, Copy)]
pub struct DynamicPropBody {
    pub id: u32,
    pub kind: DynamicPropKind,
    /// Center position in physics RH Z-up world space (m).
    pub pos_phys: Vec3,
    /// Rigid-body orientation in physics RH Z-up world space.
    pub rot_phys: Quat,
    /// Linear velocity in physics RH Z-up world space (m/s).
    pub vel_phys: Vec3,
    /// Angular velocity in physics RH Z-up world space (rad/s).
    pub ang_vel_phys: Vec3,
    /// Box half-extents in local coordinates `(half_x, half_y, half_z)` (m) for ground contact & rendering.
    pub half_extents: Vec3,
    /// Linear RGB tint for generic breakable prop geometry.
    pub color_rgb: [f32; 3],
    /// Seconds elapsed since detachment/knockdown.
    pub age_s: f32,
    /// `true` once settled cleanly on terrain.
    pub settled: bool,
}

impl DynamicPropBody {
    /// Converts this body's physics Z-up pose into an `rbr-render` LH Y-up 4×4 matrix (`det = +1`).
    #[must_use]
    pub fn render_model_matrix(&self) -> Mat4 {
        body_to_render_mat4(self.pos_phys, self.rot_phys)
    }

    /// Spawns a tumbling detached car panel inheriting the parent chassis's world velocity and
    /// angular velocity (`RBR!0x0051fd00` lines 53-77) plus a small outward separation impulse.
    ///
    /// Provenance: rbr_sse_non4gb:0x0051fd00, rbr_sse_non4gb:0x0046b160
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn new_detached_panel(
        id: u32,
        panel: SgcDetachablePanelKind,
        car_origin_phys: Vec3,
        car_cog_phys: Vec3,
        car_rot_phys: Quat,
        car_vel_phys: Vec3,
        car_ang_vel_phys: Vec3,
        bounds: &ChassisBoundsConfig,
    ) -> Self {
        let (local_pos, half_extents, kick_local, spin_local) = match panel {
            SgcDetachablePanelKind::FrontBumper => (
                Vec3::new(0.0, bounds.front_y, bounds.bottom_z + 0.16),
                Vec3::new(bounds.half_width * 0.92, 0.22, 0.18),
                Vec3::new(0.4, -2.5, 2.2),
                Vec3::new(4.5, 2.2, 3.0),
            ),
            SgcDetachablePanelKind::RearBumper => (
                Vec3::new(0.0, bounds.rear_y, bounds.bottom_z + 0.18),
                Vec3::new(bounds.half_width * 0.90, 0.22, 0.18),
                Vec3::new(-0.4, 2.6, 2.1),
                Vec3::new(-4.0, 2.5, -2.8),
            ),
            SgcDetachablePanelKind::RearWing => (
                Vec3::new(0.0, bounds.rear_y + 0.05, bounds.beltline_z + 0.26),
                Vec3::new(bounds.half_width * 0.85, 0.16, 0.08),
                Vec3::new(0.2, 2.2, 3.4),
                Vec3::new(6.0, 3.5, 2.5),
            ),
            SgcDetachablePanelKind::Bonnet => (
                Vec3::new(0.0, bounds.front_y * 0.65, bounds.beltline_z + 0.06),
                Vec3::new(bounds.half_width * 0.82, 0.58, 0.06),
                Vec3::new(0.0, 1.0, 4.2),
                Vec3::new(-5.8, 1.2, 1.5),
            ),
            SgcDetachablePanelKind::DoorLeft => (
                Vec3::new(bounds.half_width, 0.0, bounds.beltline_z * 0.72),
                Vec3::new(0.08, 0.52, 0.36),
                Vec3::new(2.8, 0.4, 1.8),
                Vec3::new(2.0, 5.2, 3.2),
            ),
            SgcDetachablePanelKind::DoorRight => (
                Vec3::new(-bounds.half_width, 0.0, bounds.beltline_z * 0.72),
                Vec3::new(0.08, 0.52, 0.36),
                Vec3::new(-2.8, 0.4, 1.8),
                Vec3::new(2.0, -5.2, -3.2),
            ),
            SgcDetachablePanelKind::Exhaust => (
                Vec3::new(0.25, bounds.rear_y - 0.15, bounds.bottom_z + 0.05),
                Vec3::new(0.10, 0.45, 0.08),
                Vec3::new(0.3, 1.8, 1.4),
                Vec3::new(3.0, 6.0, 2.0),
            ),
        };
        let world_pos = car_origin_phys + car_rot_phys * local_pos;
        let r = world_pos - car_cog_phys;
        let inherited_vel = car_vel_phys + car_ang_vel_phys.cross(r);
        let vel_phys = inherited_vel + car_rot_phys * kick_local;
        let ang_vel_phys = car_ang_vel_phys + car_rot_phys * spin_local;
        Self {
            id,
            kind: DynamicPropKind::DetachedCarPanel(panel),
            pos_phys: world_pos,
            rot_phys: car_rot_phys,
            vel_phys,
            ang_vel_phys,
            half_extents,
            color_rgb: [0.85, 0.18, 0.14],
            age_s: 0.0,
            settled: false,
        }
    }
}

/// Pushes a dynamic prop into the bounded ring buffer (`MAX_DYNAMIC_PROPS`).
pub fn push_dynamic_prop(props: &mut Vec<DynamicPropBody>, body: DynamicPropBody) {
    if props.len() >= MAX_DYNAMIC_PROPS {
        // Evict the oldest settled prop first, else the oldest entry overall.
        if let Some(idx) = props.iter().position(|p| p.settled) {
            props.remove(idx);
        } else {
            props.remove(0);
        }
    }
    props.push(body);
}

/// Steps all active 6-DOF tumbling breakable props and detached car panels under gravity,
/// terrain bounce/restitution, Coulomb ground friction, and settle-sleep damping.
///
/// Non-finite or non-positive `dt` values are rejected without mutating any body. Support casts
/// sweep strictly from the body's previous vertical footprint downward so props never teleport
/// onto overhead bridge decks or roofs.
pub fn step_dynamic_props(props: &mut [DynamicPropBody], stage: &StageCollision, dt: f32) {
    if !dt.is_finite() || dt <= 0.0 {
        return;
    }
    let dt = dt.min(0.05);
    let gravity_z = stage.surfaces().gravity_z;
    for body in props.iter_mut() {
        if !(body.pos_phys.is_finite()
            && body.vel_phys.is_finite()
            && body.ang_vel_phys.is_finite()
            && body.half_extents.is_finite())
        {
            continue;
        }
        body.age_s += dt;
        if body.settled {
            continue;
        }

        let prev_pos = body.pos_phys;
        let rot0 = crate::collision::normalize_quat_or_identity(body.rot_phys);

        body.vel_phys.z += gravity_z * dt;
        // Mild aerodynamic drag on flying panels/posts.
        let drag = (1.0 - 0.35 * dt).clamp(0.5, 1.0);
        body.vel_phys *= drag;
        body.pos_phys += body.vel_phys * dt;

        let w = body.ang_vel_phys;
        let dq = Quat::from_xyzw(w.x * 0.5 * dt, w.y * 0.5 * dt, w.z * 0.5 * dt, 0.0) * rot0;
        let next_rot = rot0 + dq;
        let next_lsq = next_rot.length_squared();
        body.rot_phys = if next_lsq.is_finite() && next_lsq > 1e-12 {
            next_rot * next_lsq.sqrt().recip()
        } else {
            rot0
        };

        // Approximate bottom support radius along world Z from oriented box half-extents.
        let r_x = body.rot_phys * Vec3::X;
        let r_y = body.rot_phys * Vec3::Y;
        let r_z = body.rot_phys * Vec3::Z;
        let support_z = (r_x.z.abs() * body.half_extents.x.abs()
            + r_y.z.abs() * body.half_extents.y.abs()
            + r_z.z.abs() * body.half_extents.z.abs())
            .max(0.06);

        // Sweep from the body's previous center (plus modest embedded tolerance) down through the
        // predicted bottom footprint so overhead decks above the prop are never hit.
        let sweep_top_z = prev_pos.z + support_z.min(0.35);
        let sweep_bot_z = body.pos_phys.z - support_z - 0.02;
        if sweep_top_z > sweep_bot_z
            && let Some(hit) = stage.raycast_segment(
                Vec3::new(prev_pos.x, prev_pos.y, sweep_top_z),
                Vec3::new(body.pos_phys.x, body.pos_phys.y, sweep_bot_z),
            )
        {
            let min_z = hit.position.z + support_z;
            if body.pos_phys.z <= min_z {
                body.pos_phys.z = min_z;
                let n = hit.normal.normalize_or(Vec3::Z);
                let v_n = body.vel_phys.dot(n);
                if v_n < 0.0 {
                    let restitution = if (-v_n) > 1.2 { 0.32 } else { 0.0 };
                    body.vel_phys -= n * ((1.0 + restitution) * v_n);
                }
                // Ground friction & angular tumble damping on contact.
                let v_t = body.vel_phys - n * body.vel_phys.dot(n);
                let fric = (1.0 - 6.5 * dt).clamp(0.0, 1.0);
                body.vel_phys = n * body.vel_phys.dot(n) + v_t * fric;
                body.ang_vel_phys *= (1.0 - 5.5 * dt).clamp(0.0, 1.0);

                if body.vel_phys.length_squared() < 0.04 && body.ang_vel_phys.length_squared() < 0.12
                {
                    body.vel_phys = Vec3::ZERO;
                    body.ang_vel_phys = Vec3::ZERO;
                    body.settled = true;
                }
            }
        }
    }
}

/// Minimum effective inverse reduced mass (`MinInvEffRedMass` in `Physics/physics.lsp`).
pub const MIN_INV_EFF_RED_MASS: f32 = 1.0e-5;
/// RBR angular collision impulse damping factor (`RichardBurnsRally_SSE.exe!0x0052a0e0` lines 93-96
/// and `0x0052a500` effective inverse mass scaling).
pub const ANGULAR_IMPULSE_SCALE: f32 = 0.6;
/// Minimum normal closing speed (m/s) required for hard collision impulse on static contacts
/// (`RichardBurnsRally_SSE.exe!0x004fc1a0` lines 51-56: `v_n < -1.0` unless both dynamic-body flags
/// `0x800` and `0x1000` are set).
pub const STATIC_HARD_CONTACT_MIN_APPROACH_MPS: f32 = 1.0;
/// Maximum position depenetration correction per physics substep (`RichardBurnsRally_SSE.exe!0x004fb890`).
pub const MAX_PENETRATION_CORRECTION_M: f32 = 0.03;
/// Minimum normal impulse (N·s) that registers as a discrete damage/audio impact event
/// (`RichardBurnsRally_SSE.exe!0x004f12a0`, `NGP.dll!0x1018544c = 500.0f`).
pub const IMPACT_DAMAGE_THRESHOLD_NS: f32 = 500.0;
/// Reference severe/catastrophic impact impulse scale (N·s) (`RichardBurnsRally_SSE.exe!0x004ef680` `0x462be000`).
pub const IMPACT_CATASTROPHIC_NS: f32 = 11_000.0;

/// Brake-wall corridor parameters from `Physics/physics.lsp`.
pub const BRAKE_WALL_BUFFER_M: f32 = 2.0;
pub const BRAKE_WALL_FACTOR: f32 = 2.0;
pub const BRAKE_WALL_DAMPING: f32 = 2.0;

/// Car-body collision damage zone mapped from `_VF` probe location (`RBR!0x004e6000`, `0x004f12a0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DamageZone {
    FrontCenter,
    FrontLeft,
    FrontRight,
    RearCenter,
    RearLeft,
    RearRight,
    SideLeft,
    SideRight,
    Roof,
    Underbody,
}

/// One hull probe point on the rally chassis envelope in car `_VF` space.
#[derive(Debug, Clone, Copy)]
pub struct ChassisProbe {
    pub point_vf: Vec3,
    pub zone: DamageZone,
}

/// Summary of chassis collision, brake-wall, water, and prop events during one physics substep.
#[derive(Debug, Clone, Copy, Default)]
pub struct ChassisStepReport {
    pub active_contacts: u32,
    pub peak_impulse_ns: f32,
    pub total_impulse_ns: f32,
    pub broken_props_delta: u32,
    pub water_depth_m: f32,
    pub brake_wall_active: bool,
    pub spectator_zone_hit: bool,
    /// Peak impact impulse (N·s) accumulated near each wheel corner `[LF, RF, LB, RB]`.
    pub wheel_corner_impulses_ns: [f32; 4],
}

/// Generates the 20-point 3D rally chassis hull contact grid in car `_VF` space from
/// [`ChassisBoundsConfig`] (`common.lsp` `MountedBody` + wheel track geometry).
#[must_use]
pub fn build_chassis_probes(bounds: &ChassisBoundsConfig, cog_vf: Vec3) -> [ChassisProbe; 20] {
    let hw = bounds.half_width;
    let fy = bounds.front_y;
    let ry = bounds.rear_y;
    let bz = bounds.bottom_z;
    let mz = bounds.beltline_z;
    let rz = bounds.roof_z;
    let sill_z = (bz + 0.08).min(mz - 0.10);
    let y_front_mid = cog_vf.y + (fy - cog_vf.y) * 0.45;
    let y_rear_mid = cog_vf.y + (ry - cog_vf.y) * 0.45;
    let roof_hw = hw * 0.68;
    let roof_fy = cog_vf.y + (fy - cog_vf.y) * 0.42;
    let roof_ry = cog_vf.y + (ry - cog_vf.y) * 0.72;

    [
        // 0..3: Front lower bumper (FL, FC, FR)
        ChassisProbe { point_vf: Vec3::new(hw * 0.80, fy, bz), zone: DamageZone::FrontLeft },
        ChassisProbe { point_vf: Vec3::new(0.0, fy, bz), zone: DamageZone::FrontCenter },
        ChassisProbe { point_vf: Vec3::new(-hw * 0.80, fy, bz), zone: DamageZone::FrontRight },
        // 3..6: Front mid-beltline / radiator & headlight corners (FL, FC, FR)
        ChassisProbe { point_vf: Vec3::new(hw, fy + 0.12, mz), zone: DamageZone::FrontLeft },
        ChassisProbe { point_vf: Vec3::new(0.0, fy + 0.04, mz), zone: DamageZone::FrontCenter },
        ChassisProbe { point_vf: Vec3::new(-hw, fy + 0.12, mz), zone: DamageZone::FrontRight },
        // 6..9: Rear lower bumper (RL, RC, RR)
        ChassisProbe { point_vf: Vec3::new(hw * 0.80, ry, bz + 0.04), zone: DamageZone::RearLeft },
        ChassisProbe { point_vf: Vec3::new(0.0, ry, bz + 0.04), zone: DamageZone::RearCenter },
        ChassisProbe { point_vf: Vec3::new(-hw * 0.80, ry, bz + 0.04), zone: DamageZone::RearRight },
        // 9..12: Rear mid-beltline / tail & rear wing corners (RL, RC, RR)
        ChassisProbe { point_vf: Vec3::new(hw, ry - 0.10, mz), zone: DamageZone::RearLeft },
        ChassisProbe { point_vf: Vec3::new(0.0, ry - 0.04, mz), zone: DamageZone::RearCenter },
        ChassisProbe { point_vf: Vec3::new(-hw, ry - 0.10, mz), zone: DamageZone::RearRight },
        // 12..16: Left & right door sills (front-mid, rear-mid)
        ChassisProbe { point_vf: Vec3::new(hw, y_front_mid, sill_z), zone: DamageZone::SideLeft },
        ChassisProbe { point_vf: Vec3::new(hw, y_rear_mid, sill_z), zone: DamageZone::SideLeft },
        ChassisProbe { point_vf: Vec3::new(-hw, y_front_mid, sill_z), zone: DamageZone::SideRight },
        ChassisProbe { point_vf: Vec3::new(-hw, y_rear_mid, sill_z), zone: DamageZone::SideRight },
        // 16..20: Roof / rollcage corners
        ChassisProbe { point_vf: Vec3::new(roof_hw, roof_fy, rz), zone: DamageZone::Roof },
        ChassisProbe { point_vf: Vec3::new(-roof_hw, roof_fy, rz), zone: DamageZone::Roof },
        ChassisProbe { point_vf: Vec3::new(roof_hw, roof_ry, rz), zone: DamageZone::Roof },
        ChassisProbe { point_vf: Vec3::new(-roof_hw, roof_ry, rz), zone: DamageZone::Roof },
    ]
}

/// Multiplies world vector `v_world` by the rigid body's world-frame inverse inertia tensor
/// `R * diag(inv_inertia_local) * R^T`.
#[inline]
fn world_inv_inertia_mul(rot: Quat, inv_inertia_local: Vec3, v_world: Vec3) -> Vec3 {
    let local = rot.conjugate() * v_world;
    rot * (local * inv_inertia_local)
}

/// Solves one hard rigid-body collision impulse with speed-blended restitution and coupled
/// Coulomb tangential friction (`RichardBurnsRally_SSE.exe!0x004fc1a0` + `0x0052a500` + `0x0052a0e0`),
/// applying the static-contact approach gate (`v_n < -1.0 m/s`, `0x004fc1a0` lines 51-56).
///
/// For dynamic-vs-dynamic contacts (both `0x800` and `0x1000` flags set, firing for any `v_n < 0.0`),
/// use [`solve_hard_contact_impulse_classified`].
///
/// Returns `(normal_impulse_ns, applied_impulse_vec)`.
///
/// Provenance: rbr_sse_non4gb:0x004fc1a0, rbr_sse_non4gb:0x004f4390, rbr_sse_non4gb:0x0052a500, rbr_sse_non4gb:0x0052a0e0
#[allow(clippy::too_many_arguments)]
pub fn solve_hard_contact_impulse(
    contact_pos: Vec3,
    normal: Vec3,
    cog_pos: Vec3,
    rot: Quat,
    inv_mass: f32,
    inv_inertia_local: Vec3,
    coll_my_low: f32,
    coll_my_high: f32,
    restitution_low: f32,
    restitution_high: f32,
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
) -> (f32, Vec3) {
    solve_hard_contact_impulse_classified(
        contact_pos,
        normal,
        cog_pos,
        rot,
        inv_mass,
        inv_inertia_local,
        coll_my_low,
        coll_my_high,
        restitution_low,
        restitution_high,
        false,
        linear_vel,
        angular_vel,
    )
}

/// Solves one hard rigid-body collision impulse (`RBR!0x004fc1a0` + `0x0052a500` + `0x0052a0e0`)
/// with explicit contact-class gating:
/// - `both_dynamic == false` (static terrain/wall contact): fires only when `v_n < -1.0 m/s`;
///   slower static contacts rely on `0x0052b9f0` resting penalty.
/// - `both_dynamic == true` (two-body contact, flags `0x800 | 0x1000`): fires for any `v_n < 0.0`.
///
/// Non-finite inputs or degenerate normals return `(0.0, Vec3::ZERO)` without mutating velocities.
///
/// Provenance: rbr_sse_non4gb:0x004fc1a0, rbr_sse_non4gb:0x004f4390, rbr_sse_non4gb:0x0052a500, rbr_sse_non4gb:0x0052a0e0
#[allow(clippy::too_many_arguments)]
pub fn solve_hard_contact_impulse_classified(
    contact_pos: Vec3,
    normal: Vec3,
    cog_pos: Vec3,
    rot: Quat,
    inv_mass: f32,
    inv_inertia_local: Vec3,
    coll_my_low: f32,
    coll_my_high: f32,
    restitution_low: f32,
    restitution_high: f32,
    both_dynamic: bool,
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
) -> (f32, Vec3) {
    if !(contact_pos.is_finite()
        && normal.is_finite()
        && cog_pos.is_finite()
        && rot.is_finite()
        && inv_mass.is_finite()
        && inv_mass >= 0.0
        && inv_inertia_local.is_finite()
        && linear_vel.is_finite()
        && angular_vel.is_finite())
    {
        return (0.0, Vec3::ZERO);
    }
    let Some(normal) = normal.try_normalize() else {
        return (0.0, Vec3::ZERO);
    };
    let rot = crate::collision::normalize_quat_or_identity(rot);
    let inv_inertia_local = inv_inertia_local.max(Vec3::ZERO);
    let mu_low = if coll_my_low.is_finite() { coll_my_low } else { 0.0 };
    let mu_high = if coll_my_high.is_finite() { coll_my_high } else { 0.0 };
    let e_low = if restitution_low.is_finite() { restitution_low } else { 0.0 };
    let e_high = if restitution_high.is_finite() { restitution_high } else { 0.0 };

    let r = contact_pos - cog_pos;
    let v_rel = *linear_vel + angular_vel.cross(r);
    let v_n = v_rel.dot(normal);
    if v_n >= 0.0 || (!both_dynamic && v_n >= -STATIC_HARD_CONTACT_MIN_APPROACH_MPS) {
        return (0.0, Vec3::ZERO);
    }

    // Tangential velocity component and direction (`FUN_004fc1a0` lines 64-78).
    let v_t = v_rel - normal * v_n;
    let vt_len = v_t.length();
    let has_tangent = vt_len > 0.001;
    let t_dir = if has_tangent {
        v_t / vt_len
    } else {
        Vec3::ZERO
    };

    // Speed-dependent material interpolation (`FUN_004fc1a0` lines 80-89):
    // `alpha = clamp(-v_n * 0.05, 0..1)` transitions from `low` (0 m/s) to `high` (20 m/s).
    let alpha = (-v_n * 0.05).clamp(0.0, 1.0);
    let mu = (mu_low + (mu_high - mu_low) * alpha).clamp(0.0, 2.5);
    let restitution = (e_low + (e_high - e_low) * alpha).clamp(0.0, 0.6);

    // Effective inverse mass along normal `K_nn` (`FUN_004f4390`, `FUN_0052b990`, `FUN_0052a500`:
    // rotational term scaled by `0.6` to match `0x0052a0e0`'s angular impulse damping).
    let r_x_n = r.cross(normal);
    let k_nn = (inv_mass
        + ANGULAR_IMPULSE_SCALE
            * world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                .cross(r)
                .dot(normal))
    .max(MIN_INV_EFF_RED_MASS);

    let j_n = -(1.0 + restitution) * v_n / k_nn;
    let mut impulse = normal * j_n;

    // Coupled Coulomb tangential friction impulse (`FUN_004fc1a0` lines 95-144).
    if has_tangent {
        let r_x_t = r.cross(t_dir);
        let k_tt = (inv_mass
            + ANGULAR_IMPULSE_SCALE
                * world_inv_inertia_mul(rot, inv_inertia_local, r_x_t)
                    .cross(r)
                    .dot(t_dir))
        .max(MIN_INV_EFF_RED_MASS);
        let k_tn = ANGULAR_IMPULSE_SCALE
            * world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                .cross(r)
                .dot(t_dir);

        let vt_after_n = k_tn * j_n + vt_len;
        let jt_stick = (vt_after_n / k_tt).abs();
        let mut jt_mag = jt_stick.min(j_n.abs() * mu);
        // Flip friction direction if normal-impulse angular coupling reversed tangential slip.
        if vt_after_n < 0.0 {
            jt_mag = -jt_mag;
        }
        impulse -= t_dir * jt_mag;
    }

    // Apply linear and `0.6`-damped angular impulse (`FUN_0052a0e0` lines 93-104).
    *linear_vel += impulse * inv_mass;
    let delta_omega = world_inv_inertia_mul(rot, inv_inertia_local, r.cross(impulse));
    *angular_vel += delta_omega * ANGULAR_IMPULSE_SCALE;

    (j_n.abs(), impulse)
}

/// Evaluates resting-contact penalty force and wall-scraping Coulomb friction for either a hard
/// surface (`is_bendable == false`) or a `+BENDABLE` foliage/sapling surface (`is_bendable == true`),
/// implementing `RichardBurnsRally_SSE.exe!0x0052b9f0`.
///
/// Provenance: rbr_sse_non4gb:0x0052b9f0
#[allow(clippy::too_many_arguments)]
fn compute_resting_or_bendable_force(
    penetration_m: f32,
    normal: Vec3,
    v_contact: Vec3,
    mass_kg: f32,
    dt: f32,
    coll_my_low: f32,
    coll_my_high: f32,
    bend_stiffness_n_m: f32,
    bend_max_force_n: f32,
    is_bendable: bool,
) -> Vec3 {
    if penetration_m <= 0.0 {
        return Vec3::ZERO;
    }
    let v_n = v_contact.dot(normal);

    // Separating-velocity fade ramp (`FUN_0052b9f0` lines 53-69).
    let sep_ramp = if v_n > 0.001 {
        let speed = v_contact.length();
        let v_n_eff = if speed > 1.0 {
            (v_contact / speed).dot(normal) * v_n
        } else {
            v_n
        };
        ((0.4 - v_n_eff) * 2.5).clamp(0.0, 1.0)
    } else {
        1.0
    };
    if sep_ramp <= 0.0 {
        return Vec3::ZERO;
    }

    let mg = mass_kg * 9.81;
    let (k_n, f_n) = if !is_bendable {
        // Hard surface resting stiffness `m*g / 0.03`, capped at `1.5 * m * g` (`14.715 * m`).
        let pen_clamped = penetration_m.min(0.02);
        let k = mg / 0.03;
        let f = (pen_clamped * k * sep_ramp).min(1.5 * mg * sep_ramp);
        (k, f)
    } else {
        // `+BENDABLE` foliage/sapling (`FUN_0052b9f0` lines 80-90): `k = eLow`, cap `min(eHigh, 5*m*g)`.
        let k = bend_stiffness_n_m.max(5_000.0);
        let cap = bend_max_force_n.max(250.0);
        let f = (penetration_m * k * sep_ramp)
            .min(cap * sep_ramp)
            .min(5.0 * mg * sep_ramp);
        (k, f)
    };

    if f_n <= 0.0 {
        return Vec3::ZERO;
    }

    let mut force = normal * f_n;

    // Wall-scraping / foliage-dragging tangential friction (`FUN_0052b9f0` lines 92-129).
    let v_t = v_contact - normal * v_n;
    let vt_len = v_t.length();
    if vt_len > 0.0001 {
        let t_hat = v_t / vt_len;
        let mu_avg = (0.5 * (coll_my_high + coll_my_low)).clamp(0.0, 5.0);
        let mut f_t = (dt * vt_len * k_n * 3.0).min(f_n * mu_avg);
        if is_bendable && f_t < f_n {
            let drag_frac = (vt_len * 0.2).clamp(0.0, 1.0);
            f_t = f_t.max(f_n * drag_frac);
        }
        force -= t_hat * f_t;
    }

    force
}

/// Routes a chassis impact impulse (N·s) in a given [`DamageZone`] into [`VehicleDamageState`],
/// matching `RichardBurnsRally_SSE.exe!0x004f12a0` (500 N·s threshold + neighbor propagation),
/// `0x004edee0` (64-zone monotonic body deformation), `0x004ef680` (`11,000 N·s` severe scale),
/// and `0x0046b160` / `0x004ec040` / `0x004ec070` (panel detachment thresholds).
///
/// Returns any car panels newly detached by this impact.
///
/// Provenance: rbr_sse_non4gb:0x004f12a0, rbr_sse_non4gb:0x004edee0, rbr_sse_non4gb:0x004ef680,
/// rbr_sse_non4gb:0x0046b160, ngp_dll:0x1018544c
pub fn apply_zone_impact_damage(
    zone: DamageZone,
    impulse_ns: f32,
    damage: &mut VehicleDamageState,
) -> Vec<SgcDetachablePanelKind> {
    let mut newly_detached = Vec::new();
    if impulse_ns <= IMPACT_DAMAGE_THRESHOLD_NS {
        return newly_detached;
    }
    let sev = ((impulse_ns - IMPACT_DAMAGE_THRESHOLD_NS)
        / (IMPACT_CATASTROPHIC_NS - IMPACT_DAMAGE_THRESHOLD_NS))
        .clamp(0.0, 1.0);

    // Visual body crumple scales faster than fatal mechanical failure so real rally wall hits
    // visibly deform the `.sgc` mesh (`RBR!0x004edee0` monotonic max per zone).
    let def_level = (sev * 1.45).clamp(0.0, 1.0);
    let def_neighbor = (def_level * 0.65).clamp(0.0, 1.0);
    let accum = |dmg: &mut VehicleDamageState, z: usize, add: f32| {
        let cur = dmg.deform_zones.get(z).copied().unwrap_or(0.0);
        // Exact `RBR!0x004edee0`: strictly monotonic peak deformation per zone (no repeated-hit
        // fatigue inflation under identical impulses).
        let next = cur.max(add);
        dmg.record_zone_deform(z, next);
    };

    let prev_z1 = damage.deform_zones[1];
    let prev_z2 = damage.deform_zones[2];
    let prev_z3 = damage.deform_zones[3];
    let prev_z4 = damage.deform_zones[4];
    let prev_aero_front = damage.aero_front_damage;
    let prev_aero_rear = damage.aero_rear_damage;

    match zone {
        DamageZone::FrontCenter => {
            damage.radiator_damage = (damage.radiator_damage + sev * 0.95).clamp(0.0, 1.0);
            damage.engine_health = (damage.engine_health - sev * 0.55).clamp(0.0, 1.0);
            damage.turbo_damage = (damage.turbo_damage + sev * 0.45).clamp(0.0, 1.0);
            if sev > 0.30 {
                let cyl_add = (sev - 0.30) * 0.70;
                for c in &mut damage.cylinder_damage {
                    *c = (*c + cyl_add).clamp(0.0, 1.0);
                }
            }
            if impulse_ns > 5_000.0 {
                damage.aero_front_damage = damage.aero_front_damage.max(2);
            } else if impulse_ns > 1_800.0 {
                damage.aero_front_damage = damage.aero_front_damage.max(1);
            }
            damage.headlight_damage[0] = (damage.headlight_damage[0] + sev * 0.70).clamp(0.0, 1.0);
            damage.headlight_damage[1] = (damage.headlight_damage[1] + sev * 0.70).clamp(0.0, 1.0);
            if sev > 0.25 {
                damage.windshield_damage =
                    (damage.windshield_damage + (sev - 0.25) * 1.20).clamp(0.0, 1.0);
            }
            for z in [1, 5, 6, 7, 8] {
                accum(damage, z, def_level);
            }
            for z in [9, 10] {
                accum(damage, z, def_neighbor);
            }
        }
        DamageZone::FrontLeft | DamageZone::FrontRight => {
            let wi = if zone == DamageZone::FrontLeft { 0 } else { 1 };
            damage.damper_fade[wi] = (damage.damper_fade[wi] + sev * 0.75).clamp(0.0, 1.0);
            // Neighbor zone propagation into radiator & engine (`FUN_004f12a0` lines 158-167).
            damage.radiator_damage = (damage.radiator_damage + sev * 0.35).clamp(0.0, 1.0);
            damage.engine_health = (damage.engine_health - sev * 0.18).clamp(0.0, 1.0);
            if impulse_ns > 5_500.0 {
                damage.aero_front_damage = damage.aero_front_damage.max(2);
            } else if impulse_ns > 2_000.0 {
                damage.aero_front_damage = damage.aero_front_damage.max(1);
            }
            damage.headlight_damage[wi] = (damage.headlight_damage[wi] + sev * 0.95).clamp(0.0, 1.0);
            if sev > 0.35 {
                damage.windshield_damage =
                    (damage.windshield_damage + (sev - 0.35) * 0.85).clamp(0.0, 1.0);
            }
            let (side_z, sub_zones) = if zone == DamageZone::FrontLeft {
                (4, [6, 7, 13, 14])
            } else {
                (3, [8, 9, 15, 16])
            };
            accum(damage, 1, def_level);
            accum(damage, side_z, def_neighbor);
            for z in sub_zones {
                accum(damage, z, def_level);
            }
        }
        DamageZone::RearCenter => {
            if impulse_ns > 5_000.0 {
                damage.aero_rear_damage = damage.aero_rear_damage.max(2);
            } else if impulse_ns > 1_800.0 {
                damage.aero_rear_damage = damage.aero_rear_damage.max(1);
            }
            for z in [2, 21, 22, 23, 24] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::RearLeft | DamageZone::RearRight => {
            let wi = if zone == DamageZone::RearLeft { 2 } else { 3 };
            damage.damper_fade[wi] = (damage.damper_fade[wi] + sev * 0.75).clamp(0.0, 1.0);
            if impulse_ns > 5_500.0 {
                damage.aero_rear_damage = damage.aero_rear_damage.max(2);
            } else if impulse_ns > 2_200.0 {
                damage.aero_rear_damage = damage.aero_rear_damage.max(1);
            }
            let (side_z, sub_zones) = if zone == DamageZone::RearLeft {
                (4, [21, 22, 25, 26])
            } else {
                (3, [23, 24, 27, 28])
            };
            accum(damage, 2, def_level);
            accum(damage, side_z, def_neighbor);
            for z in sub_zones {
                accum(damage, z, def_level);
            }
        }
        DamageZone::SideLeft => {
            damage.damper_fade[0] = (damage.damper_fade[0] + sev * 0.40).clamp(0.0, 1.0);
            damage.damper_fade[2] = (damage.damper_fade[2] + sev * 0.40).clamp(0.0, 1.0);
            for z in [4, 17, 18] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::SideRight => {
            damage.damper_fade[1] = (damage.damper_fade[1] + sev * 0.40).clamp(0.0, 1.0);
            damage.damper_fade[3] = (damage.damper_fade[3] + sev * 0.40).clamp(0.0, 1.0);
            for z in [3, 19, 20] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::Roof | DamageZone::Underbody => {
            if sev > 0.30 {
                let s = sev - 0.30;
                damage.engine_health = (damage.engine_health - s * 0.25).clamp(0.0, 1.0);
                damage.radiator_damage = (damage.radiator_damage + s * 0.20).clamp(0.0, 1.0);
            }
            if zone == DamageZone::Roof {
                damage.windshield_damage =
                    (damage.windshield_damage + sev * 1.35).clamp(0.0, 1.0);
                for z in [29, 30, 31, 32] {
                    accum(damage, z, def_level);
                }
            } else {
                accum(damage, 1, def_level * 0.35);
                accum(damage, 2, def_level * 0.35);
            }
        }
    }

    // Evaluate panel detachment thresholds (`RBR!0x0046b160`, `0x004ec040`, `0x004ec070`).
    // Require a relevant zone impact that either crosses the cumulative threshold freshly or
    // delivers a substantial new hit (`def_level >= threshold * 0.5`), so individually repaired
    // panels in Service Park are not immediately re-detached by unrelated hits (e.g. a roof tap)
    // reading pre-existing unrepaired `deform_zones` from an earlier stage.
    let mut try_detach = |panel: SgcDetachablePanelKind, cond: bool| {
        if cond && !damage.panel_detached[panel.index()] {
            damage.panel_detached[panel.index()] = true;
            newly_detached.push(panel);
        }
    };
    let hit_front = matches!(
        zone,
        DamageZone::FrontCenter | DamageZone::FrontLeft | DamageZone::FrontRight
    );
    let hit_rear = matches!(
        zone,
        DamageZone::RearCenter | DamageZone::RearLeft | DamageZone::RearRight
    );
    let hit_left = matches!(
        zone,
        DamageZone::SideLeft | DamageZone::FrontLeft | DamageZone::RearLeft
    );
    let hit_right = matches!(
        zone,
        DamageZone::SideRight | DamageZone::FrontRight | DamageZone::RearRight
    );
    let zone_triggered = |prev: f32, curr: f32, impact_lvl: f32, thresh: f32| -> bool {
        curr >= thresh && (prev < thresh || impact_lvl >= thresh * 0.5)
    };
    let left_impact_lvl = if zone == DamageZone::SideLeft {
        def_level
    } else {
        def_neighbor
    };
    let right_impact_lvl = if zone == DamageZone::SideRight {
        def_level
    } else {
        def_neighbor
    };
    try_detach(
        SgcDetachablePanelKind::FrontBumper,
        hit_front
            && (zone_triggered(prev_z1, damage.deform_zones[1], def_level, 0.45)
                || (damage.aero_front_damage >= 2
                    && (prev_aero_front < 2 || impulse_ns > 5_000.0))),
    );
    try_detach(
        SgcDetachablePanelKind::Bonnet,
        hit_front && zone_triggered(prev_z1, damage.deform_zones[1], def_level, 0.72),
    );
    try_detach(
        SgcDetachablePanelKind::RearBumper,
        hit_rear
            && (zone_triggered(prev_z2, damage.deform_zones[2], def_level, 0.45)
                || (damage.aero_rear_damage >= 2 && (prev_aero_rear < 2 || impulse_ns > 5_000.0))),
    );
    try_detach(
        SgcDetachablePanelKind::RearWing,
        hit_rear
            && (zone_triggered(prev_z2, damage.deform_zones[2], def_level, 0.62)
                || (damage.aero_rear_damage >= 2 && (prev_aero_rear < 2 || impulse_ns > 5_000.0))),
    );
    try_detach(
        SgcDetachablePanelKind::Exhaust,
        hit_rear && zone_triggered(prev_z2, damage.deform_zones[2], def_level, 0.68),
    );
    try_detach(
        SgcDetachablePanelKind::DoorLeft,
        hit_left && zone_triggered(prev_z4, damage.deform_zones[4], left_impact_lvl, 0.78),
    );
    try_detach(
        SgcDetachablePanelKind::DoorRight,
        hit_right && zone_triggered(prev_z3, damage.deform_zones[3], right_impact_lvl, 0.78),
    );

    newly_detached
}

/// Evaluates all chassis hull contacts, bumper-edge sweeps (catching thin poles/trees), bendable
/// foliage, breakable props/fences, `.col` brake walls, `.col` water hydrodynamic drag, and
/// high-spin angular damping for one physics substep.
///
/// Provenance: rbr_sse_non4gb:0x004fc1a0, rbr_sse_non4gb:0x004fb890, rbr_sse_non4gb:0x0052b9f0,
/// rbr_sse_non4gb:0x004e7ad0, rbr_sse_non4gb:0x004e7dc0, rbr_sse_non4gb:0x004f12a0
#[allow(clippy::too_many_arguments)]
pub fn step_chassis_collision(
    stage: &StageCollision,
    bounds: &ChassisBoundsConfig,
    cog_vf: Vec3,
    mass_kg: f32,
    inertia_diag: Vec3,
    dt: f32,
    cog_pos: &mut Vec3,
    rot: Quat,
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
    total_force: &mut Vec3,
    total_torque: &mut Vec3,
    damage: &mut VehicleDamageState,
    knocked_props: &mut BTreeSet<u32>,
    dynamic_props: &mut Vec<DynamicPropBody>,
    next_dynamic_prop_id: &mut u32,
) -> ChassisStepReport {
    let mut report = ChassisStepReport::default();
    if !dt.is_finite()
        || dt <= 0.0
        || !cog_pos.is_finite()
        || !rot.is_finite()
        || !linear_vel.is_finite()
        || !angular_vel.is_finite()
    {
        return report;
    }
    let rot = crate::collision::normalize_quat_or_identity(rot);
    let safe_mass = if mass_kg.is_finite() {
        mass_kg.max(1.0)
    } else {
        1_200.0
    };
    let inv_mass = 1.0 / safe_mass;
    let inv_inertia_local = Vec3::new(
        1.0 / if inertia_diag.x.is_finite() { inertia_diag.x.max(1.0) } else { 1_000.0 },
        1.0 / if inertia_diag.y.is_finite() { inertia_diag.y.max(1.0) } else { 500.0 },
        1.0 / if inertia_diag.z.is_finite() { inertia_diag.z.max(1.0) } else { 1_500.0 },
    );
    let cog_val = *cog_pos;
    let car_origin = cog_val - rot * cog_vf;
    let probes = build_chassis_probes(bounds, cog_vf);

    // Phase 1: Gather the full contact manifold (20 outward probes + 4 horizontal bumper sweeps)
    // before mutating rigid-body velocities or routing damage so symmetric hits have zero
    // probe-enumeration order bias.
    struct GatheredContact {
        hit: crate::collision::ChassisHit,
        pen: f32,
        zone: DamageZone,
    }
    let mut contacts: Vec<GatheredContact> = Vec::with_capacity(24);

    // Pass 1: 20 outward rays from CoG to hull probes.
    for probe in probes {
        let p_world = car_origin + rot * probe.point_vf;
        if let Some(hit) = stage.raycast_chassis_segment(cog_val, p_world, knocked_props) {
            let probe_len = (p_world - cog_val).length();
            let pen = ((1.0 - hit.surface.t) * probe_len).clamp(0.0, 0.45);
            if pen > 1e-4 {
                contacts.push(GatheredContact {
                    hit,
                    pen,
                    zone: probe.zone,
                });
            }
        }
    }

    // Pass 2: Horizontal bumper-edge sweeps across front & rear beltlines so narrow tree trunks
    // and poles (e.g. BTB `colBox = 0.10 m`) can never pass between corner and center probes.
    let bumper_sweeps = [
        (probes[4].point_vf, probes[3].point_vf, DamageZone::FrontLeft, true),
        (probes[4].point_vf, probes[5].point_vf, DamageZone::FrontRight, true),
        (probes[10].point_vf, probes[9].point_vf, DamageZone::RearLeft, false),
        (probes[10].point_vf, probes[11].point_vf, DamageZone::RearRight, false),
    ];
    for (a_vf, b_vf, side_zone, is_front) in bumper_sweeps {
        let a_w = car_origin + rot * a_vf;
        let b_w = car_origin + rot * b_vf;
        if let Some(edge_hit) = stage.raycast_chassis_segment(a_w, b_w, knocked_props) {
            let hit_vf = rot.conjugate() * (edge_hit.surface.position - car_origin);
            let outer_y = if is_front { bounds.front_y } else { bounds.rear_y };
            let inner_vf = Vec3::new(hit_vf.x, cog_vf.y, hit_vf.z);
            let outer_vf = Vec3::new(hit_vf.x, outer_y, hit_vf.z);
            let inner_w = car_origin + rot * inner_vf;
            let outer_w = car_origin + rot * outer_vf;
            let zone = if hit_vf.x.abs() < bounds.half_width * 0.35 {
                if is_front {
                    DamageZone::FrontCenter
                } else {
                    DamageZone::RearCenter
                }
            } else {
                side_zone
            };
            if let Some(long_hit) = stage.raycast_chassis_segment(inner_w, outer_w, knocked_props) {
                let len = (outer_w - inner_w).length();
                let pen = ((1.0 - long_hit.surface.t) * len).clamp(0.0, 0.45);
                if pen > 1e-4 {
                    contacts.push(GatheredContact {
                        hit: long_hit,
                        pen,
                        zone,
                    });
                }
            } else {
                contacts.push(GatheredContact {
                    hit: edge_hit,
                    pen: 0.025,
                    zone,
                });
            }
        }
    }

    let spawn_detached_panels = |panels: Vec<SgcDetachablePanelKind>,
                                 lin_now: Vec3,
                                 ang_now: Vec3,
                                 dp: &mut Vec<DynamicPropBody>,
                                 nid: &mut u32| {
        for panel in panels {
            let id = *nid;
            *nid = nid.wrapping_add(1);
            push_dynamic_prop(
                dp,
                DynamicPropBody::new_detached_panel(
                    id,
                    panel,
                    car_origin,
                    cog_val,
                    rot,
                    lin_now,
                    ang_now,
                    bounds,
                ),
            );
        }
    };

    // Collect hard-contact penetration push vectors for `FUN_004fb890` position projection.
    let mut hard_pushes: [Vec3; 24] = [Vec3::ZERO; 24];
    let mut hard_push_count = 0usize;

    // Phase 2a: Simultaneous, order-independent hard rigid-body impulse solve over all
    // `Terrain | RigidProp` contacts (`RBR!0x004fc1a0` + `0x0052a500` + `0x0052a0e0`).
    struct HardContactWork {
        idx: usize,
        r: Vec3,
        normal: Vec3,
        v_n_target: f32,
        mu: f32,
        k_nn: f32,
        jn_acc: f32,
        jt_acc: Vec3,
    }
    let mut hard_work: Vec<HardContactWork> = Vec::new();
    for (idx, c) in contacts.iter().enumerate() {
        if !matches!(
            c.hit.object_kind,
            CollisionObjectKind::Terrain | CollisionObjectKind::RigidProp
        ) {
            continue;
        }
        report.active_contacts += 1;
        let normal = c.hit.surface.normal;
        let r = c.hit.surface.position - cog_val;
        let v_rel = *linear_vel + angular_vel.cross(r);
        let v_n = v_rel.dot(normal);
        if v_n < -STATIC_HARD_CONTACT_MIN_APPROACH_MPS {
            let mat = &c.hit.surface.material;
            let alpha = (-v_n * 0.05).clamp(0.0, 1.0);
            let mu = (mat.coll_my_low + (mat.coll_my_high - mat.coll_my_low) * alpha).clamp(0.0, 2.5);
            let restitution = (mat.restitution_low
                + (mat.restitution_high - mat.restitution_low) * alpha)
                .clamp(0.0, 0.6);
            let r_x_n = r.cross(normal);
            let k_nn = (inv_mass
                + ANGULAR_IMPULSE_SCALE
                    * world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                        .cross(r)
                        .dot(normal))
            .max(MIN_INV_EFF_RED_MASS);
            hard_work.push(HardContactWork {
                idx,
                r,
                normal,
                v_n_target: -restitution * v_n,
                mu,
                k_nn,
                jn_acc: 0.0,
                jt_acc: Vec3::ZERO,
            });
        }
        if c.pen > 0.005 && hard_push_count < hard_pushes.len() {
            hard_pushes[hard_push_count] = normal * (c.pen - 0.005);
            hard_push_count += 1;
        }
    }

    if hard_work.len() == 1 {
        // Exact single-contact native `RBR!0x004fc1a0` path.
        let c = &contacts[hard_work[0].idx];
        let mat = &c.hit.surface.material;
        let (j_n, _) = solve_hard_contact_impulse_classified(
            c.hit.surface.position,
            c.hit.surface.normal,
            cog_val,
            rot,
            inv_mass,
            inv_inertia_local,
            mat.coll_my_low,
            mat.coll_my_high,
            mat.restitution_low,
            mat.restitution_high,
            false,
            linear_vel,
            angular_vel,
        );
        hard_work[0].jn_acc = j_n;
    } else if hard_work.len() > 1 {
        // Projected simultaneous Jacobi solver: every contact sees the identical iteration-start
        // velocity, preserving exact left/right symmetry and zero probe-order bias.
        let inv_n = 1.0 / (hard_work.len() as f32);
        const JACOBI_ITERS: usize = 16;
        for _ in 0..JACOBI_ITERS {
            let v_cur = *linear_vel;
            let w_cur = *angular_vel;
            let mut sum_imp = Vec3::ZERO;
            let mut sum_ang_imp = Vec3::ZERO;
            for hc in &mut hard_work {
                let v_rel = v_cur + w_cur.cross(hc.r);
                let v_n = v_rel.dot(hc.normal);
                let djn_raw = (hc.v_n_target - v_n) / hc.k_nn;
                let jn_new = (hc.jn_acc + djn_raw * inv_n).max(0.0);
                let djn = jn_new - hc.jn_acc;
                hc.jn_acc = jn_new;

                let mut djt_vec = Vec3::ZERO;
                let v_t = v_rel - hc.normal * v_n;
                let vt_len = v_t.length();
                if vt_len > 0.001 && jn_new > 0.0 {
                    let t_dir = v_t / vt_len;
                    let r_x_n = hc.r.cross(hc.normal);
                    let r_x_t = hc.r.cross(t_dir);
                    let k_tt = (inv_mass
                        + ANGULAR_IMPULSE_SCALE
                            * world_inv_inertia_mul(rot, inv_inertia_local, r_x_t)
                                .cross(hc.r)
                                .dot(t_dir))
                    .max(MIN_INV_EFF_RED_MASS);
                    let k_tn = ANGULAR_IMPULSE_SCALE
                        * world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                            .cross(hc.r)
                            .dot(t_dir);
                    let vt_after_n = k_tn * djn + vt_len;
                    let djt = -(vt_after_n / k_tt) * inv_n;
                    let jt_cand = hc.jt_acc + t_dir * djt;
                    let max_jt = hc.mu * jn_new;
                    let jt_new = if jt_cand.length_squared() > max_jt * max_jt {
                        jt_cand.normalize_or_zero() * max_jt
                    } else {
                        jt_cand
                    };
                    djt_vec = jt_new - hc.jt_acc;
                    hc.jt_acc = jt_new;
                } else if jn_new == 0.0 && hc.jt_acc != Vec3::ZERO {
                    djt_vec = -hc.jt_acc;
                    hc.jt_acc = Vec3::ZERO;
                }

                let delta_imp = hc.normal * djn + djt_vec;
                sum_imp += delta_imp;
                sum_ang_imp += hc.r.cross(delta_imp);
            }
            *linear_vel += sum_imp * inv_mass;
            let delta_w = world_inv_inertia_mul(rot, inv_inertia_local, sum_ang_imp);
            *angular_vel += delta_w * ANGULAR_IMPULSE_SCALE;
            if sum_imp.length_squared() < 1e-4 && sum_ang_imp.length_squared() < 1e-4 {
                break;
            }
        }
    }

    // Route damage, corner impulses, and detached panels from the converged per-contact impulses,
    // aggregating simultaneous contacts per `DamageZone` so impact severity and damage are
    // symmetric and invariant to how many probes share a flat surface.
    let mut hard_tick_impulse = 0.0f32;
    let mut zone_impulses = [0.0f32; 10];
    const ALL_ZONES: [DamageZone; 10] = [
        DamageZone::FrontLeft,
        DamageZone::FrontCenter,
        DamageZone::FrontRight,
        DamageZone::SideLeft,
        DamageZone::SideRight,
        DamageZone::RearLeft,
        DamageZone::RearCenter,
        DamageZone::RearRight,
        DamageZone::Roof,
        DamageZone::Underbody,
    ];
    for hc in &hard_work {
        let j_n = hc.jn_acc;
        if j_n > 0.0 {
            let zone = contacts[hc.idx].zone;
            hard_tick_impulse += j_n;
            report.total_impulse_ns += j_n;
            let z_idx = match zone {
                DamageZone::FrontLeft => 0,
                DamageZone::FrontCenter => 1,
                DamageZone::FrontRight => 2,
                DamageZone::SideLeft => 3,
                DamageZone::SideRight => 4,
                DamageZone::RearLeft => 5,
                DamageZone::RearCenter => 6,
                DamageZone::RearRight => 7,
                DamageZone::Roof => 8,
                DamageZone::Underbody => 9,
            };
            zone_impulses[z_idx] += j_n;
            match zone {
                DamageZone::FrontLeft => report.wheel_corner_impulses_ns[0] += j_n,
                DamageZone::FrontRight => report.wheel_corner_impulses_ns[1] += j_n,
                DamageZone::RearLeft => report.wheel_corner_impulses_ns[2] += j_n,
                DamageZone::RearRight => report.wheel_corner_impulses_ns[3] += j_n,
                _ => {}
            }
        }
    }
    report.peak_impulse_ns = report.peak_impulse_ns.max(hard_tick_impulse);
    for (z_idx, &zone_imp) in zone_impulses.iter().enumerate() {
        if zone_imp > 0.0 {
            let detached = apply_zone_impact_damage(ALL_ZONES[z_idx], zone_imp, damage);
            spawn_detached_panels(
                detached,
                *linear_vel,
                *angular_vel,
                dynamic_props,
                next_dynamic_prop_id,
            );
        }
    }

    // Resting contact stiffness & wall-scraping friction (`FUN_0052b9f0`) over all hard contacts,
    // evaluated symmetrically from the post-impulse velocities.
    for c in &contacts {
        if !matches!(
            c.hit.object_kind,
            CollisionObjectKind::Terrain | CollisionObjectKind::RigidProp
        ) {
            continue;
        }
        let normal = c.hit.surface.normal;
        let r = c.hit.surface.position - cog_val;
        let mat = &c.hit.surface.material;
        let v_c = *linear_vel + angular_vel.cross(r);
        let f_rest = compute_resting_or_bendable_force(
            c.pen,
            normal,
            v_c,
            safe_mass,
            dt,
            mat.coll_my_low,
            mat.coll_my_high,
            0.0,
            0.0,
            false,
        );
        *total_force += f_rest;
        *total_torque += r.cross(f_rest);
    }

    // Phase 2b: Bendable foliage & coupled simultaneous breakable-prop solver.
    // Each distinct `prop_id` is modeled as an independent rigid mass (`v_prop` starting at 0)
    // coupled to the car through Projected Simultaneous Jacobi so unrelated props never dilute
    // each other's impulse, L/R symmetry is preserved, and knockdown is evaluated per prop.
    struct PropSolveState {
        prop_id: u32,
        mass_kg: f32,
        inv_mass: f32,
        very_soft: bool,
        vel: Vec3,
        total_jn: f32,
        min_vn: f32,
        max_pen: f32,
        max_pen_normal: Vec3,
        rep_normal: Vec3,
        rep_pos: Vec3,
    }
    struct BreakContactWork {
        idx: usize,
        prop_slot: usize,
        r: Vec3,
        normal: Vec3,
        restitution: f32,
        k_eff: f32,
        jn_acc: f32,
    }
    let v_pre_break = *linear_vel;
    let w_pre_break = *angular_vel;
    let mut prop_states: Vec<PropSolveState> = Vec::new();
    let mut break_work: Vec<BreakContactWork> = Vec::new();

    for (idx, c) in contacts.iter().enumerate() {
        let normal = c.hit.surface.normal;
        let r = c.hit.surface.position - cog_val;
        let mat = &c.hit.surface.material;
        match c.hit.object_kind {
            CollisionObjectKind::BendableProp => {
                report.active_contacts += 1;
                let v_c = v_pre_break + w_pre_break.cross(r);
                let f_bend = compute_resting_or_bendable_force(
                    c.pen,
                    normal,
                    v_c,
                    safe_mass,
                    dt,
                    mat.coll_my_low,
                    mat.coll_my_high,
                    mat.restitution_low,
                    mat.restitution_high,
                    true,
                );
                *total_force += f_bend;
                *total_torque += r.cross(f_bend);
            }
            CollisionObjectKind::BreakableProp {
                prop_id,
                mass_kg: prop_mass,
                very_soft,
            } => {
                report.active_contacts += 1;
                let v_c = v_pre_break + w_pre_break.cross(r);
                let v_n = v_c.dot(normal);
                let prop_slot = if let Some(slot) =
                    prop_states.iter().position(|ps| ps.prop_id == prop_id)
                {
                    if v_n < prop_states[slot].min_vn {
                        prop_states[slot].min_vn = v_n;
                        prop_states[slot].rep_normal = normal;
                        prop_states[slot].rep_pos = c.hit.surface.position;
                    }
                    if c.pen > prop_states[slot].max_pen {
                        prop_states[slot].max_pen = c.pen;
                        prop_states[slot].max_pen_normal = normal;
                    }
                    slot
                } else {
                    let slot = prop_states.len();
                    prop_states.push(PropSolveState {
                        prop_id,
                        mass_kg: prop_mass,
                        inv_mass: 1.0 / prop_mass.max(1.0),
                        very_soft,
                        vel: Vec3::ZERO,
                        total_jn: 0.0,
                        min_vn: v_n,
                        max_pen: c.pen,
                        max_pen_normal: normal,
                        rep_normal: normal,
                        rep_pos: c.hit.surface.position,
                    });
                    slot
                };
                // Keep initially tangent or separating contacts in the coupled solve so rotational
                // coupling from another simultaneous hit can activate them; use the approach gate
                // only for the restitution bounce target.
                let r_x_n = r.cross(normal);
                let k_car = (inv_mass
                    + ANGULAR_IMPULSE_SCALE
                        * world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                            .cross(r)
                            .dot(normal))
                .max(MIN_INV_EFF_RED_MASS);
                let k_eff = k_car + prop_states[prop_slot].inv_mass;
                break_work.push(BreakContactWork {
                    idx,
                    prop_slot,
                    r,
                    normal,
                    restitution: if v_n < -0.05 { 0.08 } else { 0.0 },
                    k_eff,
                    jn_acc: 0.0,
                });
            }
            CollisionObjectKind::SoftDampingProp | CollisionObjectKind::SpectatorZone { .. } => {
                // Handled via solid OBB/sphere overlap in Phase 2c below.
            }
            CollisionObjectKind::Terrain | CollisionObjectKind::RigidProp => {}
        }
    }

    if break_work.len() == 1 {
        let bc = &mut break_work[0];
        let v_c = *linear_vel + angular_vel.cross(bc.r);
        let v_n = v_c.dot(bc.normal);
        let v_n_target = if bc.restitution > 0.0 {
            -bc.restitution * v_n
        } else {
            0.0
        };
        let j_n = ((v_n_target - v_n) / bc.k_eff).max(0.0);
        bc.jn_acc = j_n;
        if j_n > 0.0 {
            let imp = bc.normal * j_n;
            *linear_vel += imp * inv_mass;
            let delta_w = world_inv_inertia_mul(rot, inv_inertia_local, bc.r.cross(imp));
            *angular_vel += delta_w * ANGULAR_IMPULSE_SCALE;
            let ps = &mut prop_states[bc.prop_slot];
            ps.vel -= imp * ps.inv_mass;
        }
    } else if break_work.len() > 1 {
        // Two-phase Poisson breakable-prop solver with active-set damped Projected Simultaneous
        // Jacobi (`omega = 1 / active_n`):
        //   1. Inelastic compression phase (`v_n_target = 0.0` on all contacts). Because the
        //      target is zero, the PSD LCP is the KKT system of an unconditionally feasible
        //      convex QP (`min_{j >= 0} 0.5 j^T K j + j^T (J u_0)`), so opposing contacts on the
        //      same prop or overlapping multi-face colliders can never create a Farkas-infeasible
        //      restitution nullspace or pump canceling impulses.
        //   2. Poisson restitution phase (`j_r = e * j_comp` for initially approaching contacts),
        //      suppressing rebound on any `prop_slot` whose own restitution immediately penetrates
        //      an opposing contact on that same prop, followed by a single unconditionally
        //      feasible inelastic non-penetration projection for cross-prop coupling.
        const BREAK_JACOBI_ITERS: usize = 512;
        let mut prop_dv = vec![Vec3::ZERO; prop_states.len()];
        let mut djn_raw_buf = vec![0.0f32; break_work.len()];
        let mut phase_jn = vec![0.0f32; break_work.len()];

        let solve_inelastic_phase = |break_work: &[BreakContactWork],
                                     prop_states: &mut [PropSolveState],
                                     linear_vel: &mut Vec3,
                                     angular_vel: &mut Vec3,
                                     phase_jn: &mut [f32],
                                     prop_dv: &mut [Vec3],
                                     djn_raw_buf: &mut [f32]| {
            phase_jn.fill(0.0);
            for _ in 0..BREAK_JACOBI_ITERS {
                let v_cur = *linear_vel;
                let w_cur = *angular_vel;
                let mut active_n = 0usize;
                let mut max_compl_err = 0.0f32;
                for ((bc, &jn_acc), djn_raw) in break_work
                    .iter()
                    .zip(phase_jn.iter())
                    .zip(djn_raw_buf.iter_mut())
                {
                    let ps = &prop_states[bc.prop_slot];
                    let v_rel = (v_cur + w_cur.cross(bc.r)) - ps.vel;
                    let v_n = v_rel.dot(bc.normal);
                    let raw = -v_n / bc.k_eff;
                    *djn_raw = raw;
                    let compl_err = if jn_acc > 0.0 {
                        v_n.abs()
                    } else {
                        (-v_n).max(0.0)
                    };
                    if compl_err > max_compl_err {
                        max_compl_err = compl_err;
                    }
                    if jn_acc > 0.0 || raw > 0.0 {
                        active_n += 1;
                    }
                }
                if active_n == 0 {
                    break;
                }
                let omega = 1.0 / (active_n as f32);
                let mut sum_imp = Vec3::ZERO;
                let mut sum_ang_imp = Vec3::ZERO;
                let mut max_abs_djn = 0.0f32;
                prop_dv.fill(Vec3::ZERO);
                for ((bc, jn_acc), &raw) in break_work
                    .iter()
                    .zip(phase_jn.iter_mut())
                    .zip(djn_raw_buf.iter())
                {
                    let jn_new = (*jn_acc + raw * omega).max(0.0);
                    let djn = jn_new - *jn_acc;
                    *jn_acc = jn_new;
                    if djn != 0.0 {
                        let abs_djn = djn.abs();
                        if abs_djn > max_abs_djn {
                            max_abs_djn = abs_djn;
                        }
                        let dimp = bc.normal * djn;
                        sum_imp += dimp;
                        sum_ang_imp += bc.r.cross(dimp);
                        prop_dv[bc.prop_slot] -= dimp * prop_states[bc.prop_slot].inv_mass;
                    }
                }
                *linear_vel += sum_imp * inv_mass;
                let delta_w = world_inv_inertia_mul(rot, inv_inertia_local, sum_ang_imp);
                *angular_vel += delta_w * ANGULAR_IMPULSE_SCALE;
                for (ps, dv) in prop_states.iter_mut().zip(prop_dv.iter()) {
                    ps.vel += *dv;
                }
                if max_compl_err < 1e-4 && max_abs_djn < 1e-3 {
                    break;
                }
            }
        };

        // Stage 1: Inelastic compression solve (`v_n_target = 0.0`).
        solve_inelastic_phase(
            &break_work,
            &mut prop_states,
            linear_vel,
            angular_vel,
            &mut phase_jn,
            &mut prop_dv,
            &mut djn_raw_buf,
        );
        for (bc, &jn_c) in break_work.iter_mut().zip(phase_jn.iter()) {
            bc.jn_acc = jn_c;
        }

        // Stage 2: Poisson restitution (`j_r = e * j_comp`) for non-self-blocking props,
        // followed by inelastic non-penetration projection.
        let mut rest_jn = vec![0.0f32; break_work.len()];
        for (bc, rj) in break_work.iter().zip(rest_jn.iter_mut()) {
            if bc.restitution > 0.0 && bc.jn_acc > 0.0 {
                *rj = bc.restitution * bc.jn_acc;
            }
        }
        for (p, ps) in prop_states.iter().enumerate() {
            let mut sum_imp_p = Vec3::ZERO;
            let mut sum_ang_p = Vec3::ZERO;
            for (bc, &rj) in break_work.iter().zip(rest_jn.iter()) {
                if bc.prop_slot == p && rj > 0.0 {
                    let imp = bc.normal * rj;
                    sum_imp_p += imp;
                    sum_ang_p += bc.r.cross(imp);
                }
            }
            if sum_imp_p == Vec3::ZERO && sum_ang_p == Vec3::ZERO {
                continue;
            }
            let dv_car_p = sum_imp_p * inv_mass;
            let dw_car_p =
                world_inv_inertia_mul(rot, inv_inertia_local, sum_ang_p) * ANGULAR_IMPULSE_SCALE;
            let dv_prop_p = -sum_imp_p * ps.inv_mass;
            let v_car_tent = *linear_vel + dv_car_p;
            let w_car_tent = *angular_vel + dw_car_p;
            let v_prop_tent = ps.vel + dv_prop_p;
            let self_blocked = break_work.iter().any(|bc| {
                if bc.prop_slot != p {
                    return false;
                }
                let dv_rel_p = (dv_car_p + dw_car_p.cross(bc.r)) - dv_prop_p;
                let v_rel_tent = (v_car_tent + w_car_tent.cross(bc.r)) - v_prop_tent;
                dv_rel_p.dot(bc.normal) < -1e-5 && v_rel_tent.dot(bc.normal) < -1e-5
            });
            if self_blocked {
                for (bc, rj) in break_work.iter().zip(rest_jn.iter_mut()) {
                    if bc.prop_slot == p {
                        *rj = 0.0;
                    }
                }
            }
        }

        let mut any_rest = false;
        let mut sum_rest_imp = Vec3::ZERO;
        let mut sum_rest_ang = Vec3::ZERO;
        prop_dv.fill(Vec3::ZERO);
        for (bc, &rj) in break_work.iter_mut().zip(rest_jn.iter()) {
            if rj > 0.0 {
                any_rest = true;
                bc.jn_acc += rj;
                let imp = bc.normal * rj;
                sum_rest_imp += imp;
                sum_rest_ang += bc.r.cross(imp);
                prop_dv[bc.prop_slot] -= imp * prop_states[bc.prop_slot].inv_mass;
            }
        }
        if any_rest {
            *linear_vel += sum_rest_imp * inv_mass;
            let delta_w = world_inv_inertia_mul(rot, inv_inertia_local, sum_rest_ang);
            *angular_vel += delta_w * ANGULAR_IMPULSE_SCALE;
            for (ps, dv) in prop_states.iter_mut().zip(prop_dv.iter()) {
                ps.vel += *dv;
            }
            solve_inelastic_phase(
                &break_work,
                &mut prop_states,
                linear_vel,
                angular_vel,
                &mut phase_jn,
                &mut prop_dv,
                &mut djn_raw_buf,
            );
            for (bc, &jn_p) in break_work.iter_mut().zip(phase_jn.iter()) {
                bc.jn_acc += jn_p;
            }
        }
    }

    let mut break_zone_impulses = [0.0f32; 10];
    for bc in &break_work {
        let j_n = bc.jn_acc;
        if j_n > 0.0 {
            prop_states[bc.prop_slot].total_jn += j_n;
            report.total_impulse_ns += j_n;
            let zone = contacts[bc.idx].zone;
            let z_idx = match zone {
                DamageZone::FrontLeft => 0,
                DamageZone::FrontCenter => 1,
                DamageZone::FrontRight => 2,
                DamageZone::SideLeft => 3,
                DamageZone::SideRight => 4,
                DamageZone::RearLeft => 5,
                DamageZone::RearCenter => 6,
                DamageZone::RearRight => 7,
                DamageZone::Roof => 8,
                DamageZone::Underbody => 9,
            };
            break_zone_impulses[z_idx] += j_n;
            match zone {
                DamageZone::FrontLeft => report.wheel_corner_impulses_ns[0] += j_n,
                DamageZone::FrontRight => report.wheel_corner_impulses_ns[1] += j_n,
                DamageZone::RearLeft => report.wheel_corner_impulses_ns[2] += j_n,
                DamageZone::RearRight => report.wheel_corner_impulses_ns[3] += j_n,
                _ => {}
            }
        }
    }
    for (z_idx, &zone_imp) in break_zone_impulses.iter().enumerate() {
        if zone_imp > 0.0 {
            let detached = apply_zone_impact_damage(ALL_ZONES[z_idx], zone_imp, damage);
            spawn_detached_panels(
                detached,
                *linear_vel,
                *angular_vel,
                dynamic_props,
                next_dynamic_prop_id,
            );
        }
    }

    for ps in &prop_states {
        let prop_id = ps.prop_id;
        let prop_mass = ps.mass_kg;
        let very_soft = ps.very_soft;
        let j_n = ps.total_jn;
        let v_n = ps.min_vn;
        let normal = ps.rep_normal;
        let contact_pos = ps.rep_pos;
        if j_n > 0.0 {
            report.peak_impulse_ns = report.peak_impulse_ns.max(j_n);
        }

        // Determine knock-through threshold based on prop class (`physics.lsp` `Solid`).
        let break_impulse = if very_soft {
            35.0
        } else if prop_mass <= 120.0 {
            180.0
        } else {
            2_200.0
        };
        let speed_breaks = if very_soft {
            v_n < -1.5
        } else if prop_mass <= 120.0 {
            v_n < -2.5
        } else {
            false
        };
        if j_n >= break_impulse || speed_breaks {
            if knocked_props.insert(prop_id) {
                report.broken_props_delta += 1;
                let id = *next_dynamic_prop_id;
                *next_dynamic_prop_id = next_dynamic_prop_id.wrapping_add(1);
                let spec_opt = stage.breakable_prop_spec(prop_id);
                let eff_mass = spec_opt.map_or(prop_mass, |s| s.mass_kg).max(6.0);
                let is_post = spec_opt.map_or(very_soft || prop_mass <= 45.0, |s| s.is_fence);
                let launch_dir = (-normal).normalize_or(Vec3::Y);
                let car_spd = linear_vel.length();
                let launch_spd = (car_spd * 0.85 + (j_n / eff_mass.max(8.0)).min(14.0))
                    .clamp(3.0, 26.0);
                let up_kick = (2.4 + car_spd * 0.14).clamp(2.2, 6.0);
                let lateral = Vec3::Z.cross(launch_dir).normalize_or(Vec3::X);
                let side_bias = if (prop_id & 1) == 0 { 1.0 } else { -1.0 };
                let prop_vel = *linear_vel * 0.35
                    + launch_dir * launch_spd
                    + lateral * (side_bias * 1.4)
                    + Vec3::Z * up_kick;
                let prop_ang = Vec3::new(
                    side_bias * (4.5 + (prop_id % 5) as f32),
                    -launch_dir.x * 7.5 + 3.0,
                    side_bias * 5.0,
                );
                let (kind, pos_phys, rot_phys, half_extents, color_rgb) =
                    if let Some(spec) = spec_opt {
                        (
                            if spec.is_fence {
                                DynamicPropKind::FencePost
                            } else {
                                DynamicPropKind::BreakableProp
                            },
                            spec.center_phys,
                            spec.rot_phys,
                            spec.half_extents,
                            spec.color_rgb,
                        )
                    } else if is_post {
                        (
                            DynamicPropKind::FencePost,
                            contact_pos + Vec3::Z * 0.45,
                            Quat::IDENTITY,
                            Vec3::new(0.07, 0.07, 0.55),
                            [0.58, 0.42, 0.25],
                        )
                    } else {
                        (
                            DynamicPropKind::BreakableProp,
                            contact_pos + Vec3::Z * 0.38,
                            Quat::IDENTITY,
                            Vec3::new(0.26, 0.26, 0.38),
                            [0.85, 0.32, 0.16],
                        )
                    };
                push_dynamic_prop(
                    dynamic_props,
                    DynamicPropBody {
                        id,
                        kind,
                        pos_phys,
                        rot_phys,
                        vel_phys: prop_vel,
                        ang_vel_phys: prop_ang,
                        half_extents,
                        color_rgb,
                        age_s: 0.0,
                        settled: false,
                    },
                );
            }
        } else if ps.max_pen > 0.005 && hard_push_count < hard_pushes.len() {
            hard_pushes[hard_push_count] = ps.max_pen_normal * (ps.max_pen - 0.005);
            hard_push_count += 1;
        }
    }

    // Phase 2c: Solid OBB/sphere damping and spectator volumes (`RBR!0x004f3950` -> `0x0052c220`).
    // Detects both straddling AND wholly-contained cars inside snowbanks and spectator zones.
    let car_box_center_vf = Vec3::new(
        0.0,
        0.5 * (bounds.front_y + bounds.rear_y),
        0.5 * (bounds.bottom_z + bounds.roof_z),
    );
    let car_box_half = Vec3::new(
        bounds.half_width.abs().max(0.2),
        (0.5 * (bounds.rear_y - bounds.front_y).abs()).max(0.5),
        (0.5 * (bounds.roof_z - bounds.bottom_z).abs()).max(0.2),
    );
    let car_box_center = car_origin + rot * car_box_center_vf;
    for dhit in stage.query_damping_volumes(car_box_center, rot, car_box_half) {
        report.active_contacts += 1;
        if dhit.is_spectator {
            report.spectator_zone_hit = true;
        }
        let r = dhit.contact_pos - cog_val;
        let v_c = *linear_vel + angular_vel.cross(r);
        let speed = v_c.length();
        let push = (dhit.volume_factor * 0.5).clamp(0.0, 1.0) * 5_000.0;
        let mut f = dhit.push_normal * push;
        if speed > 0.0001 {
            let drag = (dhit.depth_01 * 5.0).min(1.0) * speed.min(10.0) * 50.0;
            f -= (v_c / speed) * drag;
        }
        *total_force += f;
        *total_torque += r.cross(f);
    }

    // Pass 3: Multi-contact penetration projection (`RichardBurnsRally_SSE.exe!0x004fb890`).
    if hard_push_count > 0 {
        let mut sum = Vec3::ZERO;
        for p in &hard_pushes[..hard_push_count] {
            sum += *p;
        }
        let len_sq = sum.length_squared();
        if len_sq > 1.0e-5 {
            let dir = sum / len_sq.sqrt();
            let mut max_proj = 0.0f32;
            for p in &hard_pushes[..hard_push_count] {
                max_proj = max_proj.max(p.dot(dir));
            }
            let corr = max_proj.clamp(0.0, MAX_PENETRATION_CORRECTION_M);
            *cog_pos += dir * corr;
        }
    }

    // Pass 4: `.col` stage boundary brake-wall ribbon friction (`RBR!0x004e4570` / `0x004e7ad0`),
    // outward-velocity braking (`RBR!0x00529640`), and swept outer-edge crossing (`RBR!0x004e3a10`).
    // Per `RBR!0x004e4570` + `0x004ea300` + `0x004e3a10`, segments with bit `0x4000` (`soft_only`)
    // are signal-only: they emit `CSigCarBrakeWallPenetration` and return `0`, applying neither
    // `0x004e7ad0` friction nor `0x00529640`/`0x004e3a10` boundary forces.
    let cog_xy = Vec2::new(cog_pos.x, cog_pos.y);
    if let Some(bw) = stage.query_brake_wall(cog_xy, BRAKE_WALL_BUFFER_M)
        && !bw.soft_only
    {
        report.brake_wall_active = true;
        let mg = safe_mass * 9.81;

        // 4a. Exact `RBR!0x004e7ad0` (`wall_friction`) progressive off-track slowing force +
        //     `LEVER_ARM = (0, 0, -0.3)` torque + yaw damping when inside the brake-wall ribbon.
        //     Planar zero-Z drag is intentionally preserved (documented Tier 3 divergence vs
        //     native `0x004e7ad0` scaling 3D velocity by `-f_mag / |v_horiz|`).
        if bw.ribbon_penetration > 0.0 {
            let v_horiz = Vec3::new(linear_vel.x, linear_vel.y, 0.0);
            let v_len = v_horiz.length();
            if v_len > 0.001 {
                let wall_weight = (bw.ribbon_penetration * 3.0).clamp(0.0, 1.0);
                let low_speed_weight = (v_len * 2.0).clamp(0.0, 1.0);
                let high_speed_weight = (v_len * 0.01).clamp(0.0, 1.0);
                let support_z = (total_force.z + mg).max(0.0);
                let f_mag = (high_speed_weight * 0.5 + low_speed_weight * 0.3)
                    * wall_weight
                    * support_z;
                let f_wall = -(v_horiz / v_len) * f_mag;
                let lever = Vec3::new(0.0, 0.0, -0.3);
                let mut t_wall = lever.cross(f_wall);
                let yaw_weight = (angular_vel.z * 2.5).clamp(-1.0, 1.0);
                t_wall.z += yaw_weight * low_speed_weight * wall_weight * support_z * -0.3;
                *total_force += f_wall;
                *total_torque += t_wall;
            }
        }

        // 4b. Exact `RBR!0x00529640` outward-velocity brake-wall stop (`BrakeWallBuffer = 2.0 m`,
        //     `BrakeWallFactor = 2.0`): acts ONLY on outward velocity (`v_in < 0.0`), applying
        //     zero lateral restoring force when moving parallel or inward.
        let n3 = Vec3::new(bw.inward_normal.x, bw.inward_normal.y, 0.0);
        let v_in = linear_vel.dot(n3);
        if v_in < 0.0 {
            let d_rem = bw.dist_to_outer_m - BRAKE_WALL_BUFFER_M;
            let mut dv = -v_in;
            if d_rem > 0.01 {
                let a = (v_in * v_in) / (d_rem * 2.0);
                if a > 1e-6 && dt < (-v_in) / a {
                    dv = (a * BRAKE_WALL_FACTOR * dt).min(-v_in);
                }
            }
            *linear_vel += n3 * dv;
        }
    }

    // 4c. Swept outer brake-wall edge crossing guard (`RBR!0x004e3a10`): catches fast excursions
    // across a non-`soft_only` outer edge in a single substep.
    let next_cog_xy = cog_xy + Vec2::new(linear_vel.x, linear_vel.y) * dt;
    if let Some((hit_xy, n_in, _t)) = stage.query_brake_wall_outer_crossing(cog_xy, next_cog_xy) {
        let n3 = Vec3::new(n_in.x, n_in.y, 0.0);
        let v_in = linear_vel.dot(n3);
        if v_in < 0.0 {
            report.brake_wall_active = true;
            *linear_vel -= n3 * v_in;
            cog_pos.x = hit_xy.x + n_in.x * 0.02;
            cog_pos.y = hit_xy.y + n_in.y * 0.02;
        }
    }

    // Pass 5: `.col` water volume hydrodynamic splash drag (`RBR!0x004fb110` quads):
    // quadratic fluid drag `0.5 * rho_water * Cd_splash * A_submerged * v^2` opposing horizontal
    // velocity plus hydrodynamic yaw damping.
    let hull_bottom_z = cog_pos.z - (cog_vf.z - bounds.bottom_z).max(0.10);
    let water_depth = stage.query_water_depth(Vec3::new(cog_pos.x, cog_pos.y, hull_bottom_z));
    report.water_depth_m = water_depth;
    if water_depth > 0.0 {
        let v_horiz = Vec3::new(linear_vel.x, linear_vel.y, 0.0);
        let v_len = v_horiz.length();
        if v_len > 0.001 {
            let submerged_area = (bounds.half_width * 2.0) * water_depth.clamp(0.0, 0.55);
            let rho_water = 1_000.0f32;
            let cd_splash = 0.45f32;
            let drag_mag = (0.5 * rho_water * cd_splash * submerged_area * v_len * v_len)
                .min(2.5 * mass_kg * 9.81);
            *total_force -= (v_horiz / v_len) * drag_mag;
            total_torque.z += -angular_vel.z * submerged_area * 1_800.0;
        }
    }

    // Pass 6: High-spin quadratic angular velocity damping (`RichardBurnsRally_SSE.exe!0x004e7dc0`
    // lines 322-330): `-5.0 * (|omega| - 5.0)^2 * omega_hat` when `|omega| > 5.0 rad/s`.
    let w_mag = angular_vel.length();
    if w_mag > 5.0 {
        let excess = w_mag - 5.0;
        let damp_torque = -5.0 * excess * excess / w_mag;
        *total_torque += *angular_vel * damp_torque;
    }

    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car_config::CarPhysicsConfig;
    use crate::surface::TyreCompound;
    use crate::vehicle::{CarInputs, VehicleSim, flat_test_stage};

    #[test]
    fn impact_accumulates_64_zone_deformation_and_detaches_panels() {
        let mut dmg = VehicleDamageState::default();
        assert_eq!(dmg.deform_revision, 0);
        // Sub-threshold impact (< 500 N·s) produces no deformation.
        let d0 = apply_zone_impact_damage(DamageZone::FrontCenter, 400.0, &mut dmg);
        assert!(d0.is_empty());
        assert_eq!(dmg.deform_revision, 0);

        // Moderate front hit (~4,500 N·s) deforms zone 1 and detaches front bumper (not bonnet).
        let d1 = apply_zone_impact_damage(DamageZone::FrontCenter, 4_500.0, &mut dmg);
        assert!(dmg.deform_zones[1] > 0.45, "zone 1 deform={}", dmg.deform_zones[1]);
        assert!(dmg.deform_revision > 0);
        assert!(d1.contains(&SgcDetachablePanelKind::FrontBumper));
        assert!(dmg.is_panel_detached(SgcDetachablePanelKind::FrontBumper));
        assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::Bonnet));

        // Severe second front hit (~8,000 N·s) detaches bonnet without re-emitting front bumper.
        let d2 = apply_zone_impact_damage(DamageZone::FrontCenter, 8_000.0, &mut dmg);
        assert!(d2.contains(&SgcDetachablePanelKind::Bonnet));
        assert!(!d2.contains(&SgcDetachablePanelKind::FrontBumper));
    }

    #[test]
    fn dynamic_prop_launches_tumbles_bounces_and_settles_on_terrain() {
        let stage = flat_test_stage(0);
        let bounds = ChassisBoundsConfig::default();
        let mut props = vec![DynamicPropBody::new_detached_panel(
            1,
            SgcDetachablePanelKind::FrontBumper,
            Vec3::new(0.0, 0.0, 0.5),
            Vec3::new(0.0, 0.0, 0.9),
            Quat::IDENTITY,
            Vec3::new(0.0, -14.0, 0.0),
            Vec3::ZERO,
            &bounds,
        )];
        let start_pos = props[0].pos_phys;
        let start_rot = props[0].rot_phys;
        for _ in 0..900 {
            step_dynamic_props(&mut props, &stage, 1.0 / 300.0);
        }
        let end = &props[0];
        let horiz_dist = Vec2::new(end.pos_phys.x - start_pos.x, end.pos_phys.y - start_pos.y).length();
        assert!(
            horiz_dist > 3.0,
            "detached bumper should travel forward >3 m, got {horiz_dist:.2} m"
        );
        assert!(
            end.pos_phys.z >= 0.0 && end.pos_phys.z < 1.0,
            "bumper should rest on ground, got z={:.3}",
            end.pos_phys.z
        );
        assert!(
            end.rot_phys.angle_between(start_rot) > 0.2,
            "detached bumper should have tumbled"
        );
        assert!(end.settled, "detached bumper should settle cleanly within 3s");
    }

    #[test]
    fn steering_wheel_and_vehicle_light_states_track_driver_inputs() {
        use crate::surface::StageSurface;
        use rbr_formats::lsp::LspDocument;

        let stage = flat_test_stage(0);
        let empty = LspDocument::parse_str("").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "test_car".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .expect("default CarPhysicsConfig");
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        assert!(!sim.state.headlights_on);
        sim.toggle_headlights();
        assert!(sim.state.headlights_on);

        // Brake + full left steer -> brake lights ON, steering wheel rotates toward +270°.
        let inputs = CarInputs {
            throttle: 0.0,
            brake: 0.8,
            steer: 1.0,
            handbrake: 0.0,
            clutch: 0.0,
            auto_shift: false,
            ..CarInputs::default()
        };
        for _ in 0..120 {
            sim.step_fixed(&stage, inputs, 1.0 / 300.0);
        }
        assert!(sim.state.brake_lights_on);
        assert!(!sim.state.reverse_lights_on);
        assert!(
            sim.state.steer_wheel_angle_rad > 2.5,
            "expected cockpit wheel to rotate >2.5 rad left, got {}",
            sim.state.steer_wheel_angle_rad
        );

        // Shift down twice (1st -> N -> R) and release brake -> reverse lights ON, brake lights OFF.
        sim.shift_down();
        sim.shift_down();
        let rev_in = CarInputs {
            auto_shift: false,
            ..CarInputs::default()
        };
        for _ in 0..180 {
            sim.step_fixed(&stage, rev_in, 1.0 / 300.0);
        }
        assert_eq!(sim.state.gear_idx, 0);
        assert!(sim.state.reverse_lights_on);
        assert!(!sim.state.brake_lights_on);
    }

    #[test]
    fn front_and_roof_impacts_damage_headlights_and_windshield_with_service_repair() {
        let mut dmg = VehicleDamageState::default();
        assert_eq!(dmg.windshield_damage, 0.0);
        assert_eq!(dmg.headlight_damage, [0.0, 0.0]);

        // Heavy front-left strike damages left headlamp much more than right and cracks windshield.
        let _ = apply_zone_impact_damage(DamageZone::FrontLeft, 6_500.0, &mut dmg);
        assert!(
            dmg.headlight_damage[0] > 0.45 && dmg.headlight_damage[0] > dmg.headlight_damage[1] * 2.0,
            "left headlight should take primary FrontLeft impact: {:?}",
            dmg.headlight_damage
        );
        assert!(
            dmg.windshield_damage > 0.10,
            "heavy FrontLeft impact should begin fracturing windshield: {}",
            dmg.windshield_damage
        );

        // Roof rollover heavily shatters the windshield.
        let prev_ws = dmg.windshield_damage;
        let _ = apply_zone_impact_damage(DamageZone::Roof, 5_000.0, &mut dmg);
        assert!(
            dmg.windshield_damage > prev_ws + 0.35,
            "roof impact should strongly fracture windshield ({prev_ws} -> {})",
            dmg.windshield_damage
        );
        assert!(dmg.part_damage_01("windshield") > 0.5);
        assert!(dmg.part_damage_01("headlight") > 0.45);

        // Service Park repairs cleanly restore windshield and headlamps.
        dmg.repair_part("windshield");
        dmg.repair_part("headlight");
        assert_eq!(dmg.windshield_damage, 0.0);
        assert_eq!(dmg.headlight_damage, [0.0, 0.0]);
    }
}
