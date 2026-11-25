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
pub fn step_dynamic_props(props: &mut [DynamicPropBody], stage: &StageCollision, dt: f32) {
    let gravity_z = stage.surfaces().gravity_z;
    for body in props.iter_mut() {
        body.age_s += dt;
        if body.settled {
            continue;
        }

        body.vel_phys.z += gravity_z * dt;
        // Mild aerodynamic drag on flying panels/posts.
        let drag = (1.0 - 0.35 * dt).clamp(0.5, 1.0);
        body.vel_phys *= drag;
        body.pos_phys += body.vel_phys * dt;

        let w = body.ang_vel_phys;
        let dq = Quat::from_xyzw(w.x * 0.5 * dt, w.y * 0.5 * dt, w.z * 0.5 * dt, 0.0) * body.rot_phys;
        body.rot_phys = (body.rot_phys + dq).normalize();

        // Approximate bottom support radius along world Z from oriented box half-extents.
        let r_x = body.rot_phys * Vec3::X;
        let r_y = body.rot_phys * Vec3::Y;
        let r_z = body.rot_phys * Vec3::Z;
        let support_z = (r_x.z.abs() * body.half_extents.x
            + r_y.z.abs() * body.half_extents.y
            + r_z.z.abs() * body.half_extents.z)
            .max(0.06);

        if let Some(hit) = stage.ground_below(body.pos_phys.x, body.pos_phys.y, body.pos_phys.z + 1.0)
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
/// RBR angular collision impulse damping factor (`RichardBurnsRally_SSE.exe!0x0052a0e0` lines 93-96).
pub const ANGULAR_IMPULSE_SCALE: f32 = 0.6;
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
/// Coulomb tangential friction (`RichardBurnsRally_SSE.exe!0x004fc1a0` + `0x0052a0e0`).
///
/// Returns `(normal_impulse_ns, applied_impulse_vec)`.
///
/// Provenance: rbr_sse_non4gb:0x004fc1a0, rbr_sse_non4gb:0x004f4390, rbr_sse_non4gb:0x0052a0e0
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
    let r = contact_pos - cog_pos;
    let v_rel = *linear_vel + angular_vel.cross(r);
    let v_n = v_rel.dot(normal);
    if v_n >= 0.0 {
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
    let mu = (coll_my_low + (coll_my_high - coll_my_low) * alpha).clamp(0.0, 2.5);
    let restitution = (restitution_low + (restitution_high - restitution_low) * alpha).clamp(0.0, 0.6);

    // Effective inverse mass along normal `K_nn` (`FUN_004f4390`, `FUN_0052b990`).
    let r_x_n = r.cross(normal);
    let k_nn = (inv_mass
        + world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
            .cross(r)
            .dot(normal))
    .max(MIN_INV_EFF_RED_MASS);

    let j_n = -(1.0 + restitution) * v_n / k_nn;
    let mut impulse = normal * j_n;

    // Coupled Coulomb tangential friction impulse (`FUN_004fc1a0` lines 95-144).
    if has_tangent {
        let r_x_t = r.cross(t_dir);
        let k_tt = (inv_mass
            + world_inv_inertia_mul(rot, inv_inertia_local, r_x_t)
                .cross(r)
                .dot(t_dir))
        .max(MIN_INV_EFF_RED_MASS);
        let k_tn = world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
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
        // Combine monotonic impulse peak (`0x004edee0`) with cumulative repeated-hit fatigue.
        let next = cur.max(add).max((cur + add * 0.55).min(1.0));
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
    let inv_mass = 1.0 / mass_kg.max(1.0);
    let inv_inertia_local = Vec3::new(
        1.0 / inertia_diag.x.max(1.0),
        1.0 / inertia_diag.y.max(1.0),
        1.0 / inertia_diag.z.max(1.0),
    );
    let car_origin = *cog_pos - rot * cog_vf;
    let probes = build_chassis_probes(bounds, cog_vf);

    // Collect hard-contact penetration push vectors for `FUN_004fb890` position projection.
    let mut hard_pushes: [Vec3; 24] = [Vec3::ZERO; 24];
    let mut hard_push_count = 0usize;

    // Helper closure logic executed per detected chassis hit.
    let handle_hit = |hit: crate::collision::ChassisHit,
                          pen: f32,
                          zone: DamageZone,
                          cog_pos_val: Vec3,
                          lin_v: &mut Vec3,
                          ang_v: &mut Vec3,
                          tot_f: &mut Vec3,
                          tot_t: &mut Vec3,
                          dmg: &mut VehicleDamageState,
                          knocked: &mut BTreeSet<u32>,
                          dyn_props: &mut Vec<DynamicPropBody>,
                          next_id: &mut u32,
                          rep: &mut ChassisStepReport,
                          pushes: &mut [Vec3; 24],
                          push_cnt: &mut usize| {
        let normal = hit.surface.normal;
        let contact_pos = hit.surface.position;
        let mat = &hit.surface.material;
        let r = contact_pos - cog_pos_val;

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
                        cog_pos_val,
                        rot,
                        lin_now,
                        ang_now,
                        bounds,
                    ),
                );
            }
        };

        match hit.object_kind {
            CollisionObjectKind::Terrain | CollisionObjectKind::RigidProp => {
                rep.active_contacts += 1;

                // 1. Hard rigid-body impulse + coupled Coulomb friction (`FUN_004fc1a0`).
                let (j_n, _) = solve_hard_contact_impulse(
                    contact_pos,
                    normal,
                    cog_pos_val,
                    rot,
                    inv_mass,
                    inv_inertia_local,
                    mat.coll_my_low,
                    mat.coll_my_high,
                    mat.restitution_low,
                    mat.restitution_high,
                    lin_v,
                    ang_v,
                );
                if j_n > 0.0 {
                    rep.peak_impulse_ns = rep.peak_impulse_ns.max(j_n);
                    rep.total_impulse_ns += j_n;
                    match zone {
                        DamageZone::FrontLeft => rep.wheel_corner_impulses_ns[0] += j_n,
                        DamageZone::FrontRight => rep.wheel_corner_impulses_ns[1] += j_n,
                        DamageZone::RearLeft => rep.wheel_corner_impulses_ns[2] += j_n,
                        DamageZone::RearRight => rep.wheel_corner_impulses_ns[3] += j_n,
                        _ => {}
                    }
                    let detached = apply_zone_impact_damage(zone, j_n, dmg);
                    spawn_detached_panels(detached, *lin_v, *ang_v, dyn_props, next_id);
                }

                // 2. Resting contact stiffness & wall-scraping friction (`FUN_0052b9f0`).
                let v_c = *lin_v + ang_v.cross(r);
                let f_rest = compute_resting_or_bendable_force(
                    pen,
                    normal,
                    v_c,
                    mass_kg,
                    dt,
                    mat.coll_my_low,
                    mat.coll_my_high,
                    0.0,
                    0.0,
                    false,
                );
                *tot_f += f_rest;
                *tot_t += r.cross(f_rest);

                // 3. Record penetration push vector beyond `5 mm` slop (`FUN_004fb890`).
                if pen > 0.005 && *push_cnt < pushes.len() {
                    pushes[*push_cnt] = normal * (pen - 0.005);
                    *push_cnt += 1;
                }
            }
            CollisionObjectKind::BendableProp => {
                rep.active_contacts += 1;
                // Compliant `+BENDABLE` foliage / sapling (`FUN_0052b9f0` lines 80-124):
                // no hard bounce or position snap — smooth spring capped by `mat.restitution_high`.
                let v_c = *lin_v + ang_v.cross(r);
                let f_bend = compute_resting_or_bendable_force(
                    pen,
                    normal,
                    v_c,
                    mass_kg,
                    dt,
                    mat.coll_my_low,
                    mat.coll_my_high,
                    mat.restitution_low,
                    mat.restitution_high,
                    true,
                );
                *tot_f += f_bend;
                *tot_t += r.cross(f_bend);
            }
            CollisionObjectKind::BreakableProp {
                prop_id,
                mass_kg: prop_mass,
                very_soft,
            } => {
                rep.active_contacts += 1;
                let v_c = *lin_v + ang_v.cross(r);
                let v_n = v_c.dot(normal);
                let r_x_n = r.cross(normal);
                let k_car = (inv_mass
                    + world_inv_inertia_mul(rot, inv_inertia_local, r_x_n)
                        .cross(r)
                        .dot(normal))
                .max(MIN_INV_EFF_RED_MASS);
                let inv_m_eff = k_car + 1.0 / prop_mass.max(1.0);
                let j_n = if v_n < -0.05 {
                    (-(1.0 + 0.08) * v_n / inv_m_eff).max(0.0)
                } else {
                    0.0
                };
                if j_n > 0.0 {
                    let impulse = normal * j_n;
                    *lin_v += impulse * inv_mass;
                    let delta_w = world_inv_inertia_mul(rot, inv_inertia_local, r.cross(impulse));
                    *ang_v += delta_w * ANGULAR_IMPULSE_SCALE;
                    rep.peak_impulse_ns = rep.peak_impulse_ns.max(j_n);
                    rep.total_impulse_ns += j_n;
                    match zone {
                        DamageZone::FrontLeft => rep.wheel_corner_impulses_ns[0] += j_n,
                        DamageZone::FrontRight => rep.wheel_corner_impulses_ns[1] += j_n,
                        DamageZone::RearLeft => rep.wheel_corner_impulses_ns[2] += j_n,
                        DamageZone::RearRight => rep.wheel_corner_impulses_ns[3] += j_n,
                        _ => {}
                    }
                    let detached = apply_zone_impact_damage(zone, j_n, dmg);
                    spawn_detached_panels(detached, *lin_v, *ang_v, dyn_props, next_id);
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
                    if knocked.insert(prop_id) {
                        rep.broken_props_delta += 1;
                        // Spawn a live 6-DOF tumbling rigid body so the struck fence post or
                        // BTB `CollisionModel=1 / Moveable=1` KSH prop visibly flies, tumbles,
                        // bounces, and settles with exact box geometry and orientation!
                        let id = *next_id;
                        *next_id = next_id.wrapping_add(1);
                        let spec_opt = stage.breakable_prop_spec(prop_id);
                        let eff_mass = spec_opt.map_or(prop_mass, |s| s.mass_kg).max(6.0);
                        let is_post = spec_opt.map_or(very_soft || prop_mass <= 45.0, |s| s.is_fence);
                        let launch_dir = (-normal).normalize_or(Vec3::Y);
                        let car_spd = lin_v.length();
                        let launch_spd = (car_spd * 0.85 + (j_n / eff_mass.max(8.0)).min(14.0))
                            .clamp(3.0, 26.0);
                        let up_kick = (2.4 + car_spd * 0.14).clamp(2.2, 6.0);
                        let lateral = Vec3::Z.cross(launch_dir).normalize_or(Vec3::X);
                        let side_bias = if (prop_id & 1) == 0 { 1.0 } else { -1.0 };
                        let prop_vel = *lin_v * 0.35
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
                            dyn_props,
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
                } else if pen > 0.005 && *push_cnt < pushes.len() {
                    // Heavy unbroken post/fence resists further penetration.
                    pushes[*push_cnt] = normal * (pen - 0.005);
                    *push_cnt += 1;
                }
            }
            CollisionObjectKind::SoftDampingProp | CollisionObjectKind::SpectatorZone { .. } => {
                rep.active_contacts += 1;
                if matches!(hit.object_kind, CollisionObjectKind::SpectatorZone { .. }) {
                    rep.spectator_zone_hit = true;
                }
                // Soft snowbank / foliage / spectator damping volume (`RBR!0x0052c220` lines 497-519):
                // restoring push `clamp(pen * 0.5, 0..1) * 5000 N` + drag `-50 * min(pen * 5, 1) * min(|v|, 10)`.
                let v_c = *lin_v + ang_v.cross(r);
                let speed = v_c.length();
                let push = (pen * 0.5).clamp(0.0, 1.0) * 5_000.0;
                let mut f = normal * push;
                if speed > 0.001 {
                    let drag = (pen * 5.0).min(1.0) * speed.min(10.0) * 50.0;
                    f -= (v_c / speed) * drag;
                }
                *tot_f += f;
                *tot_t += r.cross(f);
            }
        }
    };

    // Pass 1: 20 outward rays from CoG to hull probes.
    for probe in probes {
        let p_world = car_origin + rot * probe.point_vf;
        if let Some(hit) = stage.raycast_chassis_segment(*cog_pos, p_world, knocked_props) {
            let probe_len = (p_world - *cog_pos).length();
            let pen = ((1.0 - hit.surface.t) * probe_len).clamp(0.0, 0.45);
            if pen > 1e-4 {
                handle_hit(
                    hit,
                    pen,
                    probe.zone,
                    *cog_pos,
                    linear_vel,
                    angular_vel,
                    total_force,
                    total_torque,
                    damage,
                    knocked_props,
                    dynamic_props,
                    next_dynamic_prop_id,
                    &mut report,
                    &mut hard_pushes,
                    &mut hard_push_count,
                );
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
            // Re-cast longitudinally from inner body toward the struck lateral X to obtain an
            // accurate impact normal and penetration depth.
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
                    handle_hit(
                        long_hit,
                        pen,
                        zone,
                        *cog_pos,
                        linear_vel,
                        angular_vel,
                        total_force,
                        total_torque,
                        damage,
                        knocked_props,
                        dynamic_props,
                        next_dynamic_prop_id,
                        &mut report,
                        &mut hard_pushes,
                        &mut hard_push_count,
                    );
                }
            } else {
                // Edge clipped tangent to a thin post: use edge hit with shallow 2.5 cm penetration.
                handle_hit(
                    edge_hit,
                    0.025,
                    zone,
                    *cog_pos,
                    linear_vel,
                    angular_vel,
                    total_force,
                    total_torque,
                    damage,
                    knocked_props,
                    dynamic_props,
                    next_dynamic_prop_id,
                    &mut report,
                    &mut hard_pushes,
                    &mut hard_push_count,
                );
            }
        }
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

    // Pass 4: `.col` stage boundary brake-wall friction (`RBR!0x004e7ad0` inside the ribbon quad)
    // and outer boundary restoring pushback (`RBR!0x004e3a10` + `BrakeWallBuffer/Factor/Damping = 2.0`).
    let cog_xy = Vec2::new(cog_pos.x, cog_pos.y);
    if let Some(bw) = stage.query_brake_wall(cog_xy, BRAKE_WALL_BUFFER_M) {
        report.brake_wall_active = true;
        let mg = mass_kg * 9.81;

        // 4a. Exact `RBR!0x004e7ad0` (`wall_friction`) progressive off-track slowing force +
        //     `LEVER_ARM = (0, 0, -0.3)` torque + yaw damping when inside the brake-wall ribbon.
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

        // 4b. Outer boundary hard-edge restoring pushback & velocity damping (`BrakeWallBuffer`).
        if bw.outer_penetration_m > 0.0 {
            let n3 = Vec3::new(bw.inward_normal.x, bw.inward_normal.y, 0.0);
            let v_in = linear_vel.dot(n3);
            let f_restore = (bw.outer_penetration_m / BRAKE_WALL_BUFFER_M).clamp(0.0, 2.5)
                * BRAKE_WALL_FACTOR
                * mg;
            let f_damp = if v_in < 0.0 {
                -v_in * mass_kg * BRAKE_WALL_DAMPING
            } else {
                0.0
            };
            *total_force += n3 * (f_restore + f_damp).min(6.0 * mg);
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
