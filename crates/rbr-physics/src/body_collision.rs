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

use glam::{DQuat, DVec3, Mat4, Quat, Vec2, Vec3};
use rbr_formats::sgc::{SgcCollisionMesh, SgcDetachablePanelKind, SgcScene};

use crate::body_to_render_mat4;
use crate::car_config::ChassisBoundsConfig;
use crate::collision::{CollisionObjectKind, SURFACE_FLAG_BENDABLE, StageCollision};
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
    /// Unified render `source_prop_id` linking this tumbling rigid body back to its authored stage
    /// mesh (`prop_id` on BTB `CollisionModel == 1`, or `lbs_prop_key(object_id)` on classic `.lbs`
    /// `(1,6)` `InteractiveObjects`, `RR-10`).
    pub source_prop_id: Option<u32>,
    /// Initial center position in physics RH Z-up world space at the instant of knockdown (m).
    pub initial_pos_phys: Vec3,
    /// Initial orientation in physics RH Z-up world space at the instant of knockdown.
    pub initial_rot_phys: Quat,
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
    /// Retail `Physics/physics.lsp` local inverse inertia diagonal `(1/Ix, 1/Iy, 1/Iz)` (`RBR!0x0046e7a4`).
    pub inv_inertia_diag: Vec3,
    /// Retail `Physics/physics.lsp` sleep settle delay (s), linear sleep velocity (m/s),
    /// and angular sleep velocity (rad/s) (`RBR!0x0046e7a4`, `0x0052c4a0`).
    pub sleep_delay_s: f32,
    pub linear_sleep_vel: f32,
    pub angular_sleep_vel: f32,
    /// Consecutive ground-contact seconds spent below sleep velocity thresholds.
    pub low_vel_elapsed_s: f32,
}

impl DynamicPropBody {
    /// Converts this body's physics Z-up pose into an `rbr-render` LH Y-up 4×4 matrix (`det = +1`).
    #[must_use]
    pub fn render_model_matrix(&self) -> Mat4 {
        body_to_render_mat4(self.pos_phys, self.rot_phys)
    }

    /// Computes the LH Y-up world-space rigid delta matrix (`live * initial.inverse()`) so an
    /// authored `.lbs` `(1,6)` or BTB static placement matrix `init_mat` transforms smoothly with
    /// zero discontinuity at impact while preserving scale and handedness (`RR-10`).
    #[must_use]
    pub fn render_delta_matrix(&self) -> Mat4 {
        let init = body_to_render_mat4(self.initial_pos_phys, self.initial_rot_phys);
        self.render_model_matrix() * init.inverse()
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
            source_prop_id: None,
            initial_pos_phys: world_pos,
            initial_rot_phys: car_rot_phys,
            pos_phys: world_pos,
            rot_phys: car_rot_phys,
            vel_phys,
            ang_vel_phys,
            half_extents,
            color_rgb: [0.85, 0.18, 0.14],
            age_s: 0.0,
            settled: false,
            inv_inertia_diag: crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
            sleep_delay_s: crate::collision::BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
            linear_sleep_vel: crate::collision::BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
            angular_sleep_vel: crate::collision::BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
            low_vel_elapsed_s: 0.0,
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
            if body.pos_phys.z <= min_z + 0.005 {
                if body.pos_phys.z < min_z {
                    body.pos_phys.z = min_z;
                }
                let n = hit.normal.normalize_or(Vec3::Z);
                let v_n = body.vel_phys.dot(n);
                let mut impulse_world = Vec3::ZERO;
                if v_n < 0.0 {
                    let restitution = if (-v_n) > 1.2 { 0.32 } else { 0.0 };
                    let dv_n = -n * ((1.0 + restitution) * v_n);
                    body.vel_phys += dv_n;
                    impulse_world += dv_n;
                }
                // Ground friction & inverse-inertia-weighted angular tumble response (`RBR!0x0046e7a4`).
                let v_t = body.vel_phys - n * body.vel_phys.dot(n);
                let fric = (1.0 - 6.5 * dt).clamp(0.0, 1.0);
                let dv_t = v_t * (fric - 1.0);
                body.vel_phys = n * body.vel_phys.dot(n) + v_t * fric;
                impulse_world += dv_t;

                let inv_i = if body.inv_inertia_diag.is_finite() {
                    body.inv_inertia_diag.clamp(Vec3::splat(1e-4), Vec3::splat(25.0))
                } else {
                    crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA
                };
                // Contact torque `r_bottom × impulse` mapped through world `R * diag(inv_I) * R^T`.
                let r_contact = -n * support_z;
                let torque_imp_world = r_contact.cross(impulse_world);
                let torque_imp_local = body.rot_phys.conjugate() * torque_imp_world;
                let dw_world = body.rot_phys * (torque_imp_local * inv_i * 0.25);
                if dw_world.is_finite() {
                    body.ang_vel_phys = (body.ang_vel_phys + dw_world).clamp_length_max(40.0);
                }
                // Local angular contact damping scaled mildly by inertia (`higher inertia = slower spin decay`).
                let local_w = body.rot_phys.conjugate() * body.ang_vel_phys;
                let damp_scale = Vec3::new(
                    (1.0 - (5.5 + inv_i.x.min(3.0) * 0.5) * dt).clamp(0.0, 1.0),
                    (1.0 - (5.5 + inv_i.y.min(3.0) * 0.5) * dt).clamp(0.0, 1.0),
                    (1.0 - (5.5 + inv_i.z.min(3.0) * 0.5) * dt).clamp(0.0, 1.0),
                );
                body.ang_vel_phys = body.rot_phys * (local_w * damp_scale);

                // Retail `physics.lsp` sleep thresholds & settle delay (`sleep_delay_s`, `linear_sleep_vel`,
                // `angular_sleep_vel` from `BreakablePropSpec`, `RBR!0x0046e7a4` / `0x0052c4a0`).
                let lin_thresh = body.linear_sleep_vel.max(0.05);
                let ang_thresh = body.angular_sleep_vel.max(0.05);
                if body.vel_phys.length_squared() < lin_thresh * lin_thresh
                    && body.ang_vel_phys.length_squared() < ang_thresh * ang_thresh
                {
                    body.low_vel_elapsed_s += dt;
                    if body.low_vel_elapsed_s >= body.sleep_delay_s.max(0.0) {
                        body.vel_phys = Vec3::ZERO;
                        body.ang_vel_phys = Vec3::ZERO;
                        body.settled = true;
                    }
                } else {
                    body.low_vel_elapsed_s = 0.0;
                }
            } else if body.pos_phys.z > min_z + 0.03 {
                body.low_vel_elapsed_s = 0.0;
            }
        } else {
            body.low_vel_elapsed_s = 0.0;
        }
    }
}

/// Secondary dynamic-body vs car-chassis re-collision pass (`RBR!0x004e2850`, `0x004e32a0`):
/// deflects active tumbling `DynamicPropBody` instances (knocked breakable props & detached body
/// panels once clear of initial spawn `age_s >= 0.15 s`) off the live car [`ChassisHull`] (or
/// [`ChassisBoundsConfig`] OBB fallback) without tunneling.
///
/// Provenance: rbr_sse_non4gb:0x004e2850, rbr_sse_non4gb:0x004e32a0
#[allow(clippy::too_many_arguments)]
pub fn collide_dynamic_props_with_chassis(
    props: &mut [DynamicPropBody],
    chassis_origin_phys: Vec3,
    chassis_cog_phys: Vec3,
    chassis_rot_phys: Quat,
    chassis_vel_phys: Vec3,
    chassis_ang_vel_phys: Vec3,
    chassis_bounds: &ChassisBoundsConfig,
    chassis_hull: Option<&ChassisHull>,
) -> usize {
    let rot_inv = crate::collision::normalize_quat_or_identity(chassis_rot_phys).conjugate();
    let box_min = Vec3::new(
        -chassis_bounds.half_width.abs(),
        chassis_bounds.front_y.min(chassis_bounds.rear_y),
        chassis_bounds.bottom_z.min(chassis_bounds.roof_z),
    );
    let box_max = Vec3::new(
        chassis_bounds.half_width.abs(),
        chassis_bounds.front_y.max(chassis_bounds.rear_y),
        chassis_bounds.bottom_z.max(chassis_bounds.roof_z),
    );
    let mut hit_count = 0usize;
    for body in props.iter_mut() {
        if body.age_s < 0.15
            || !(body.pos_phys.is_finite()
                && body.vel_phys.is_finite()
                && body.half_extents.is_finite())
        {
            continue;
        }
        let prop_r = body.half_extents.length().clamp(0.08, 0.85);
        let p_local = rot_inv * (body.pos_phys - chassis_origin_phys);
        let contact_local: Option<(Vec3, f32)> = if let Some(hull) = chassis_hull
            && !hull.faces.is_empty()
        {
            let mut max_sd = f32::NEG_INFINITY;
            let mut best_n = Vec3::Z;
            let mut inside = true;
            for face in &hull.faces {
                let sd = face.normal_vf.dot(p_local) - (face.plane_d + prop_r);
                if sd > 0.0 {
                    inside = false;
                    break;
                }
                if sd > max_sd {
                    max_sd = sd;
                    best_n = face.normal_vf;
                }
            }
            if inside && max_sd < 0.0 {
                Some((best_n.normalize_or(Vec3::Z), -max_sd))
            } else {
                None
            }
        } else {
            let closest = p_local.clamp(box_min, box_max);
            let diff = p_local - closest;
            let dist_sq = diff.length_squared();
            if dist_sq < prop_r * prop_r {
                if dist_sq > 1e-8 {
                    let dist = dist_sq.sqrt();
                    Some((diff / dist, prop_r - dist))
                } else {
                    // Center inside AABB: push along shallowest of all 6 faces (`A2-O4-7`).
                    let dx_lo = (p_local.x - box_min.x).abs();
                    let dx_hi = (box_max.x - p_local.x).abs();
                    let dy_lo = (p_local.y - box_min.y).abs();
                    let dy_hi = (box_max.y - p_local.y).abs();
                    let dz_lo = (p_local.z - box_min.z).abs();
                    let dz_hi = (box_max.z - p_local.z).abs();
                    let (n, depth) = [
                        (Vec3::NEG_X, dx_lo),
                        (Vec3::X, dx_hi),
                        (Vec3::NEG_Y, dy_lo),
                        (Vec3::Y, dy_hi),
                        (Vec3::NEG_Z, dz_lo),
                        (Vec3::Z, dz_hi),
                    ]
                    .into_iter()
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .unwrap_or((Vec3::Z, 0.1));
                    Some((n, depth + prop_r))
                }
            } else {
                None
            }
        };

        if let Some((n_local, pen)) = contact_local {
            let n_world = (chassis_rot_phys * n_local).normalize_or(Vec3::Z);
            body.pos_phys += n_world * (pen + 0.005);
            let chassis_point_vel =
                chassis_vel_phys + chassis_ang_vel_phys.cross(body.pos_phys - chassis_cog_phys);
            let v_rel = body.vel_phys - chassis_point_vel;
            let vn = v_rel.dot(n_world);
            if vn < 0.0 {
                let restitution = 0.35;
                let dv = -n_world * ((1.0 + restitution) * vn);
                body.vel_phys += dv;
                let spin_axis = n_world.cross(v_rel).normalize_or(Vec3::Z);
                body.ang_vel_phys = (body.ang_vel_phys + spin_axis * (vn.abs() * 1.5))
                    .clamp_length_max(30.0);
            }
            body.settled = false;
            body.low_vel_elapsed_s = 0.0;
            hit_count += 1;
        }
    }
    hit_count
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

/// Retail `0x004f9cd0` runtime hull vertex slot cap (`<= 32`; 108/108 cars have `14..=22`).
pub const MAX_HULL_VERTICES: usize = 32;
/// Retail `0x004f9cd0` runtime hull face cap (`0x38 = 56`; 108/108 cars have `24..=32`).
pub const MAX_HULL_FACES: usize = 56;
/// Retail `0x004f7140` runtime hull edge table cap (`0x54 = 84`).
pub const MAX_HULL_EDGES: usize = 84;
/// Retail `0x004fa572` coplanar edge pruning cosine threshold (`cos(10°) = cos(0.174532935 rad)`).
pub const COPLANAR_EDGE_COS_THRESH: f32 = 0.984_807_7;
/// Retail `0x00737b90` UV byte normalization reciprocal (`1.0 / 256.0`).
pub const HULL_UV_INV_256: f32 = 1.0 / 256.0;
/// Retail `0x00738294` interior damage raycast anchor `(0, 0, 0.35)` in `_VF` (`0x004e6000`).
pub const DAMAGE_LOOKUP_ANCHOR_VF: Vec3 = Vec3::new(0.0, 0.0, 0.35);
/// Retail `0x0072ad94` initial `min_toi` sentinel (`2.0f`).
pub const TOI_INIT_SENTINEL: f32 = 2.0;
/// Retail `0x0072e954` maximum valid TOI triggering rollback (`1.1f`).
pub const TOI_MAX_VALID: f32 = 1.1;
/// Retail `0x0072b068` due-event TOI grouping window (`0.1f`, `0x004fca20`).
pub const TOI_DUE_WINDOW: f32 = 0.1;

/// Exact handoff payload from chassis collision / `.sgc` UV lookup (`0x004e6000` / `0x004e6100`
/// / `0x0052a0e0`) into the 64-zone `CarDamageHandler::apply_impact` (`0x004f12a0`).
///
/// Provenance: rbr_sse_non4gb:0x004e6000, rbr_sse_non4gb:0x004e6100, rbr_sse_non4gb:0x0052a0e0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChassisImpactEvent {
    /// Primary 64-zone mechanical/component damage zone ID from `coll2.tga` (`hull+0x688`, `arg1`/`eax`).
    /// Retail treats `0` or `>= 64` as no-op (`0x004f1327..0x004f132c`).
    pub damage_zone_id: u8,
    /// Visual deform / panel / linked-component zone ID from `coll.tga` (`hull+0x689`, `arg2`/`ebx`).
    /// Retail treats `0` or `>= 64` as no-op (`0x004f12d1..0x004f12d8`).
    pub deform_zone_id: u8,
    /// Solved normal contact impulse magnitude in N·s (`arg4`).
    pub impulse_ns: f32,
    /// Impact point in car-local `_VF` coordinates (`+X` left, `-Y` forward, `+Z` up).
    pub local_pos: Vec3,
    /// World-space outward contact normal pointing into the car body.
    pub normal: Vec3,
    /// World-space contact point (`arg7`).
    pub world_pos: Vec3,
    /// Dominant resolved surface material ID (`arg3`, `blend < 0.5 ? mat0 : mat1`).
    pub surface_material_id: u8,
    /// Legacy coarse [`DamageZone`] classification (for wheel-corner puncture & fallback paths).
    pub legacy_zone: DamageZone,
}

/// One triangle face of a compiled [`ChassisHull`] (`rbr_sse_non4gb:0x004f9cd0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChassisHullFace {
    pub v: [u8; 3],
    pub uv: [u8; 3],
    pub normal_vf: Vec3,
    pub plane_d: f32,
}

/// One non-coplanar hull edge of a compiled [`ChassisHull`] (`rbr_sse_non4gb:0x004f7140`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChassisHullEdge {
    pub v: [u8; 2],
    pub uv: [u8; 2],
    pub f: [u8; 2],
}

/// Result of raycasting a car-local `_VF` segment against [`ChassisHull`] (`rbr_sse_non4gb:0x004f8280`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HullRayHit {
    pub t: f32,
    pub pos_vf: Vec3,
    pub normal_vf: Vec3,
    pub face_idx: usize,
    /// Primary 64-zone mechanical damage node ID from `coll2.tga` (`hull+0x688`).
    pub damage_zone_id: u8,
    /// Visual deform / panel zone ID from `coll.tga` (`hull+0x689`).
    pub deform_zone_id: u8,
}

/// World-transformed snapshot of a [`ChassisHull`] (`rbr_sse_non4gb:0x004f6610`).
#[derive(Debug, Clone)]
pub struct WorldChassisHull {
    pub vertices_world: Vec<Vec3>,
    pub center_world: Vec3,
    pub aabb_min: Vec3,
    pub aabb_max: Vec3,
}

/// Compiled runtime convex chassis collision hull built from `.sgc` chunk `(16, 0)` `c_e_body`
/// with embedded `coll2.tga` (64-zone mechanical damage) and `coll.tga` (deform/panel) UV maps.
///
/// Provenance: hedgehog3d_dll:0x1001ec90, rbr_sse_non4gb:0x004f9cd0, rbr_sse_non4gb:0x004f7140,
/// rbr_sse_non4gb:0x004f6610, rbr_sse_non4gb:0x004e0950, rbr_sse_non4gb:0x004e0840,
/// rbr_sse_non4gb:0x004f7fe0, rbr_sse_non4gb:0x004f8280, rbr_sse_non4gb:0x004f8560,
/// rbr_sse_non4gb:0x004f8850, rbr_sse_non4gb:0x004e6000, ngp_dll:0x1002e6e0, ngp_dll:0x1002e670
#[derive(Debug, Clone, PartialEq)]
pub struct ChassisHull {
    pub vertices_vf: Vec<Vec3>,
    pub aabb_min_vf: Vec3,
    pub aabb_max_vf: Vec3,
    pub center_vf: Vec3,
    pub half_extents_vf: Vec3,
    pub faces: Vec<ChassisHullFace>,
    pub edges: Vec<ChassisHullEdge>,
    /// Quantized `(u, v)` bytes `(uv * 255.0).clamp(0.0, 255.0) as u8` (`HedgeHog3D.dll!0x1001ef30`).
    pub uv_bytes: Vec<[u8; 2]>,
    /// First UV index assigned to each vertex (`hull+0x690`, `0x004e0950`).
    pub vertex_to_uv: Vec<u8>,
    /// Map 1 width (`coll2.tga`, `hull+0x404`, `256` on 108/108 cars).
    pub damage_map_w: u16,
    /// Map 1 bytes (`coll2.tga`, `hull+0x408` -> `hull+0x688` = primary 64-zone mechanical damage ID).
    pub damage_map: Vec<u8>,
    /// Map 2 width (`coll.tga`, `hull+0x406`, `32` on 106/108 cars).
    pub deform_map_w: u16,
    /// Map 2 bytes (`coll.tga`, `hull+0x40c` -> `hull+0x689` = deform / panel zone ID).
    pub deform_map: Vec<u8>,
}

impl ChassisHull {
    /// Compiles a runtime [`ChassisHull`] from a parsed `.sgc` chunk `(16, 0)` collision mesh,
    /// applying `NodeTM * ObjectOffset`, `(x, y, z) -> (x, z, y)` `_VF` swap, `u8` UV quantization,
    /// face packing (`<= 56`), edge adjacency construction (`<= 84`), and `10°` coplanar edge pruning.
    ///
    /// Provenance: hedgehog3d_dll:0x1001ec90, rbr_sse_non4gb:0x004f9cd0, rbr_sse_non4gb:0x004f7140
    #[must_use]
    pub fn from_sgc(mesh: &SgcCollisionMesh) -> Option<Self> {
        let raw_verts = mesh.transformed_vertices_phys();
        if raw_verts.is_empty() || mesh.faces.is_empty() {
            return None;
        }
        let vc = raw_verts.len().min(MAX_HULL_VERTICES);
        let mut vertices_vf = Vec::with_capacity(vc);
        let mut aabb_min_vf = Vec3::splat(f32::INFINITY);
        let mut aabb_max_vf = Vec3::splat(f32::NEG_INFINITY);
        for &p in &raw_verts[..vc] {
            let v = Vec3::from(p);
            if !v.is_finite() {
                return None;
            }
            aabb_min_vf = aabb_min_vf.min(v);
            aabb_max_vf = aabb_max_vf.max(v);
            vertices_vf.push(v);
        }
        let center_vf = (aabb_min_vf + aabb_max_vf) * 0.5;
        let half_extents_vf = (aabb_max_vf - aabb_min_vf) * 0.5;

        // Quantize UVs to `[0, 255]` (`HedgeHog3D.dll!0x1001ef30`, safely clamping out-of-range
        // raw floats such as `-0.0027` or `1.0003` present on 106/108 shipped cars).
        let uv_cap = mesh.uvs.len().min(256);
        let mut uv_bytes = Vec::with_capacity(uv_cap.max(1));
        if uv_cap == 0 {
            uv_bytes.push([0, 0]);
        } else {
            for &uv in &mesh.uvs[..uv_cap] {
                let ub = if uv[0].is_finite() {
                    (uv[0] * 255.0).clamp(0.0, 255.0) as u8
                } else {
                    0
                };
                let vb = if uv[1].is_finite() {
                    (uv[1] * 255.0).clamp(0.0, 255.0) as u8
                } else {
                    0
                };
                uv_bytes.push([ub, vb]);
            }
        }

        let mut vertex_to_uv = vec![0u8; vc];
        let mut vertex_uv_set = vec![false; vc];
        let mut faces = Vec::with_capacity(mesh.faces.len().min(MAX_HULL_FACES));

        for f in &mesh.faces {
            if faces.len() >= MAX_HULL_FACES {
                break;
            }
            let [i0, i1, i2] = f.vertices;
            if i0 as usize >= vc || i1 as usize >= vc || i2 as usize >= vc {
                continue;
            }
            let v0 = vertices_vf[i0 as usize];
            let v1 = vertices_vf[i1 as usize];
            let v2 = vertices_vf[i2 as usize];
            let Some(normal_vf) = (v1 - v0).cross(v2 - v0).try_normalize() else {
                continue;
            };
            let u0 = (f.uvs[0] as usize).min(uv_bytes.len() - 1) as u8;
            let u1 = (f.uvs[1] as usize).min(uv_bytes.len() - 1) as u8;
            let u2 = (f.uvs[2] as usize).min(uv_bytes.len() - 1) as u8;
            for &(vi, ui) in &[(i0 as usize, u0), (i1 as usize, u1), (i2 as usize, u2)] {
                if !vertex_uv_set[vi] {
                    vertex_to_uv[vi] = ui;
                    vertex_uv_set[vi] = true;
                }
            }
            faces.push(ChassisHullFace {
                v: [i0 as u8, i1 as u8, i2 as u8],
                uv: [u0, u1, u2],
                normal_vf,
                plane_d: normal_vf.dot(v0),
            });
        }
        if faces.is_empty() {
            return None;
        }

        // Build edge adjacency table (`0x004f7140`) in deterministic face order and prune interior
        // coplanar edges (`dot(n0, n1) > cos(10°)`, `0x004fa572..0x004fa675`).
        let mut raw_edges: Vec<ChassisHullEdge> = Vec::with_capacity(MAX_HULL_EDGES);
        for (fi, face) in faces.iter().enumerate() {
            let fi_u8 = fi as u8;
            let pairs = [
                (face.v[0], face.v[1], face.uv[0], face.uv[1]),
                (face.v[1], face.v[2], face.uv[1], face.uv[2]),
                (face.v[2], face.v[0], face.uv[2], face.uv[0]),
            ];
            for (va, vb, ua, ub) in pairs {
                if let Some(existing) = raw_edges
                    .iter_mut()
                    .find(|e| (e.v[0] == va && e.v[1] == vb) || (e.v[0] == vb && e.v[1] == va))
                {
                    if existing.f[1] == u8::MAX {
                        existing.f[1] = fi_u8;
                    }
                } else {
                    raw_edges.push(ChassisHullEdge {
                        v: [va, vb],
                        uv: [ua, ub],
                        f: [fi_u8, u8::MAX],
                    });
                }
            }
        }
        let mut edges = Vec::with_capacity(raw_edges.len().min(MAX_HULL_EDGES));
        for e in raw_edges {
            if edges.len() >= MAX_HULL_EDGES {
                break;
            }
            if e.f[1] != u8::MAX {
                let n0 = faces[e.f[0] as usize].normal_vf;
                let n1 = faces[e.f[1] as usize].normal_vf;
                if n0.dot(n1) > COPLANAR_EDGE_COS_THRESH {
                    continue;
                }
            }
            edges.push(e);
        }

        let (damage_map_w, damage_map) = match &mesh.damage_map {
            Some(m) if m.width > 0 && m.data.len() == (m.width as usize) * (m.width as usize) => {
                (m.width as u16, m.data.clone())
            }
            _ => (0, Vec::new()),
        };
        let (deform_map_w, deform_map) = match &mesh.deform_map {
            Some(m) if m.width > 0 && m.data.len() == (m.width as usize) * (m.width as usize) => {
                (m.width as u16, m.data.clone())
            }
            _ => (0, Vec::new()),
        };

        Some(Self {
            vertices_vf,
            aabb_min_vf,
            aabb_max_vf,
            center_vf,
            half_extents_vf,
            faces,
            edges,
            uv_bytes,
            vertex_to_uv,
            damage_map_w,
            damage_map,
            deform_map_w,
            deform_map,
        })
    }

    /// Parses `.sgc` bytes and compiles the car's `c_e_body` [`ChassisHull`] if present.
    #[must_use]
    pub fn from_sgc_bytes(data: &[u8]) -> Option<Self> {
        let scene = SgcScene::parse(data).ok()?;
        let body = scene.body_collision_mesh()?;
        Self::from_sgc(body)
    }

    /// Transforms this hull into world physics RH Z-up space (`rbr_sse_non4gb:0x004f6610`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f6610
    #[must_use]
    pub fn transform_to_world(&self, car_origin: Vec3, rot: Quat) -> WorldChassisHull {
        let mut vertices_world = Vec::with_capacity(self.vertices_vf.len());
        let mut aabb_min = Vec3::splat(f32::INFINITY);
        let mut aabb_max = Vec3::splat(f32::NEG_INFINITY);
        for &v in &self.vertices_vf {
            let w = car_origin + rot * v;
            aabb_min = aabb_min.min(w);
            aabb_max = aabb_max.max(w);
            vertices_world.push(w);
        }
        let center_world = car_origin + rot * self.center_vf;
        WorldChassisHull {
            vertices_world,
            center_world,
            aabb_min,
            aabb_max,
        }
    }

    /// Samples both embedded byte lookup textures (`coll2.tga` -> `damage_zone_id`, `coll.tga` ->
    /// `deform_zone_id`) using retail's exact `1/256` point-sample equation (`[0x00737b90]`).
    ///
    /// Returns `(damage_zone_id, deform_zone_id)`. Values `>= 64` (such as `Clio_R3`'s `244`/`247`)
    /// are returned verbatim here and safely ignored by the `zone > 0 && zone < 64` guard in
    /// `CarDamageHandler::apply_impact` (`0x004f12a0`).
    #[must_use]
    pub fn sample_zone_maps(&self, u_byte_f: f32, v_byte_f: f32) -> (u8, u8) {
        if !u_byte_f.is_finite() || !v_byte_f.is_finite() {
            return (0, 0);
        }
        let u = (u_byte_f * HULL_UV_INV_256).clamp(0.0, 255.0 * HULL_UV_INV_256);
        let v = (v_byte_f * HULL_UV_INV_256).clamp(0.0, 255.0 * HULL_UV_INV_256);

        let damage_zone = if self.damage_map_w > 0 && !self.damage_map.is_empty() {
            let w = usize::from(self.damage_map_w);
            let ix = ((u * w as f32) as usize).min(w - 1);
            let iy = ((v * w as f32) as usize).min(w - 1);
            self.damage_map.get(iy * w + ix).copied().unwrap_or(0)
        } else {
            0
        };
        let deform_zone = if self.deform_map_w > 0 && !self.deform_map.is_empty() {
            let w = usize::from(self.deform_map_w);
            let ix = ((u * w as f32) as usize).min(w - 1);
            let iy = ((v * w as f32) as usize).min(w - 1);
            self.deform_map.get(iy * w + ix).copied().unwrap_or(0)
        } else {
            0
        };
        (damage_zone, deform_zone)
    }

    /// Retail `rbr_sse_non4gb:0x004e0950` (`rbr_ksh_hull_vertex_uv_lookup`): looks up
    /// `(damage_zone_id, deform_zone_id)` at vertex index `v_idx`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e0950
    #[must_use]
    pub fn lookup_vertex_zones(&self, v_idx: usize) -> (u8, u8) {
        let Some(&uv_idx) = self.vertex_to_uv.get(v_idx) else {
            return (0, 0);
        };
        let Some(&uv) = self.uv_bytes.get(usize::from(uv_idx)) else {
            return (0, 0);
        };
        self.sample_zone_maps(f32::from(uv[0]), f32::from(uv[1]))
    }

    /// Retail `rbr_sse_non4gb:0x004e0840` (`rbr_ksh_hull_interp_edge_uv`): interpolates quantized
    /// UVs along `edges[edge_idx]` with parameter `t ∈ [0, 1]` (`t = 0` at `v1`, `t = 1` at `v0`,
    /// matching retail `(1 - t) * uv(v1) + t * uv(v0)`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004e0840
    #[must_use]
    pub fn lookup_edge_zones(&self, edge_idx: usize, t: f32) -> (u8, u8) {
        let Some(edge) = self.edges.get(edge_idx) else {
            return (0, 0);
        };
        let uv0 = self
            .uv_bytes
            .get(usize::from(edge.uv[0]))
            .copied()
            .unwrap_or([0, 0]);
        let uv1 = self
            .uv_bytes
            .get(usize::from(edge.uv[1]))
            .copied()
            .unwrap_or([0, 0]);
        let t_c = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
        let inv_t = 1.0 - t_c;
        let u = inv_t * f32::from(uv1[0]) + t_c * f32::from(uv0[0]);
        let v = inv_t * f32::from(uv1[1]) + t_c * f32::from(uv0[1]);
        self.sample_zone_maps(u, v)
    }

    /// Retail `rbr_sse_non4gb:0x004f8560` (`rbr_damage_mesh_uv_project`) with NGP 7.5 live clamp
    /// (`ngp_dll:0x1002e6e0`, `0x1002e670`): clamps `|hit_vf - v1| <= edge_len` so `t ∈ [0, 1]`
    /// never reads out-of-bounds in `coll.tga` / `coll2.tga`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004f8560, ngp_dll:0x1002e6e0, ngp_dll:0x1002e670
    #[must_use]
    pub fn project_edge_uv(&self, edge_idx: usize, hit_vf: Vec3) -> (u8, u8) {
        let Some(edge) = self.edges.get(edge_idx) else {
            return (0, 0);
        };
        let v0 = self.vertices_vf[usize::from(edge.v[0])];
        let v1 = self.vertices_vf[usize::from(edge.v[1])];
        let edge_len = (v1 - v0).length();
        if !edge_len.is_finite() || edge_len <= 1.0e-6 || !hit_vf.is_finite() {
            return self.lookup_vertex_zones(usize::from(edge.v[0]));
        }
        // Exact NGP `0x1002e6e0` / `0x1002e670`: `min(sqrt_f64(|hit - v1|^2) as f32, edge_len)`.
        let diff = (hit_vf - v1).as_dvec3();
        let hit_dist = (diff.length_squared().sqrt() as f32).min(edge_len);
        let t = (hit_dist / edge_len).clamp(0.0, 1.0);
        self.lookup_edge_zones(edge_idx, t)
    }

    /// Retail `rbr_sse_non4gb:0x004f7fe0` (`rbr_ksh_hull_point_in_face_barycentric`): computes
    /// barycentric coordinates `(b0, b1, b2)` of `pt_vf` projected onto `faces[face_idx]`,
    /// returning `Some` iff `pt_vf` lies inside the triangle.
    ///
    /// Provenance: rbr_sse_non4gb:0x004f7fe0
    #[must_use]
    pub fn point_in_face_barycentric(&self, face_idx: usize, pt_vf: Vec3) -> Option<(f32, f32, f32)> {
        let face = self.faces.get(face_idx)?;
        if !pt_vf.is_finite() {
            return None;
        }
        let v0 = self.vertices_vf[usize::from(face.v[0])];
        let v1 = self.vertices_vf[usize::from(face.v[1])];
        let v2 = self.vertices_vf[usize::from(face.v[2])];
        let e0 = v1 - v0;
        let e1 = v2 - v0;
        let vp = pt_vf - v0;
        let d00 = e0.dot(e0);
        let d01 = e0.dot(e1);
        let d11 = e1.dot(e1);
        let d20 = vp.dot(e0);
        let d21 = vp.dot(e1);
        let denom = d00 * d11 - d01 * d01;
        if !denom.is_finite() || denom.abs() <= 1.0e-12 {
            return None;
        }
        let inv = 1.0 / denom;
        let b1 = (d11 * d20 - d01 * d21) * inv;
        let b2 = (d00 * d21 - d01 * d20) * inv;
        let b0 = 1.0 - b1 - b2;
        const EPS: f32 = 1.0e-4;
        if b0 >= -EPS && b1 >= -EPS && b2 >= -EPS {
            let b1_c = b1.clamp(0.0, 1.0);
            let b2_c = b2.clamp(0.0, 1.0 - b1_c);
            let b0_c = (1.0 - b1_c - b2_c).max(0.0);
            Some((b0_c, b1_c, b2_c))
        } else {
            None
        }
    }

    /// Retail `rbr_sse_non4gb:0x004f8280` (`rbr_ksh_hull_segment_raycast`) & `0x004f5ff0`:
    /// casts segment `start_vf -> end_vf` against outward-facing hull triangles (back-face culled
    /// on entry), interpolating barycentric UVs and sampling `(damage_zone_id, deform_zone_id)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004f8280, rbr_sse_non4gb:0x004f5ff0
    #[must_use]
    pub fn raycast_segment_uv(&self, start_vf: Vec3, end_vf: Vec3) -> Option<HullRayHit> {
        if !start_vf.is_finite() || !end_vf.is_finite() {
            return None;
        }
        let dir = end_vf - start_vf;
        if dir.length_squared() <= 1.0e-12 {
            return None;
        }
        let mut best_t = 1.000_01f32;
        let mut best: Option<HullRayHit> = None;

        for (fi, face) in self.faces.iter().enumerate() {
            // Entry-only front-face test: inward ray must oppose outward face normal.
            if dir.dot(face.normal_vf) >= -1.0e-7 {
                continue;
            }
            let v0 = self.vertices_vf[usize::from(face.v[0])];
            let v1 = self.vertices_vf[usize::from(face.v[1])];
            let v2 = self.vertices_vf[usize::from(face.v[2])];
            let e1 = v1 - v0;
            let e2 = v2 - v0;
            let pvec = dir.cross(e2);
            let det = e1.dot(pvec);
            if !det.is_finite() || det.abs() < 1.0e-9 {
                continue;
            }
            let inv_det = 1.0 / det;
            let tvec = start_vf - v0;
            let b1 = tvec.dot(pvec) * inv_det;
            if !(-1.0e-4..=1.0 + 1.0e-4).contains(&b1) {
                continue;
            }
            let qvec = tvec.cross(e1);
            let b2 = dir.dot(qvec) * inv_det;
            if b2 < -1.0e-4 || b1 + b2 > 1.0 + 1.0e-4 {
                continue;
            }
            let t = e2.dot(qvec) * inv_det;
            if !t.is_finite() || t < 0.0 || t > best_t {
                continue;
            }
            let b1_c = b1.clamp(0.0, 1.0);
            let b2_c = b2.clamp(0.0, 1.0 - b1_c);
            let b0_c = (1.0 - b1_c - b2_c).max(0.0);

            let uv0 = self.uv_bytes[usize::from(face.uv[0])];
            let uv1 = self.uv_bytes[usize::from(face.uv[1])];
            let uv2 = self.uv_bytes[usize::from(face.uv[2])];
            let u = b0_c * f32::from(uv0[0]) + b1_c * f32::from(uv1[0]) + b2_c * f32::from(uv2[0]);
            let v = b0_c * f32::from(uv0[1]) + b1_c * f32::from(uv1[1]) + b2_c * f32::from(uv2[1]);
            let (damage_zone_id, deform_zone_id) = self.sample_zone_maps(u, v);

            best_t = t;
            best = Some(HullRayHit {
                t: t.clamp(0.0, 1.0),
                pos_vf: start_vf + dir * t.clamp(0.0, 1.0),
                normal_vf: face.normal_vf,
                face_idx: fi,
                damage_zone_id,
                deform_zone_id,
            });
        }
        best
    }

    /// Retail `rbr_sse_non4gb:0x004f8850` (`rbr_ksh_hull_point_penetration`): tests `pt_vf` against
    /// all outward halfspace planes, returning `(shallowest_outward_normal, penetration_depth)` if
    /// `pt_vf` lies inside the convex hull.
    ///
    /// Provenance: rbr_sse_non4gb:0x004f8850
    #[must_use]
    pub fn point_penetration(&self, pt_vf: Vec3) -> Option<(Vec3, f32)> {
        if !pt_vf.is_finite() || self.faces.is_empty() {
            return None;
        }
        let mut max_signed_dist = f32::NEG_INFINITY;
        let mut best_normal = Vec3::Z;
        for face in &self.faces {
            let signed_dist = face.normal_vf.dot(pt_vf) - face.plane_d;
            if signed_dist > 0.0 {
                return None;
            }
            if signed_dist > max_signed_dist {
                max_signed_dist = signed_dist;
                best_normal = face.normal_vf;
            }
        }
        Some((best_normal, -max_signed_dist))
    }

    /// Retail `rbr_sse_non4gb:0x004e6000` (`rbr_car_damage_uv_zone_lookup`) & `0x00526010`:
    /// casts an inward segment ray from `10.0 * normalize(local_pos_vf)` toward the interior
    /// hull anchor `(0.0, 0.0, 0.35)` (`[0x00738294]`) to read `(damage_zone_id, deform_zone_id)`
    /// (`coll2.tga`, `coll.tga`). Falls back to `self.center_vf` or nearest vertex if a synthetic
    /// hull does not enclose `(0, 0, 0.35)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e6000, rbr_sse_non4gb:0x00526010
    #[must_use]
    pub fn lookup_damage_zones_for_local_point(&self, local_pos_vf: Vec3) -> (u8, u8) {
        if !local_pos_vf.is_finite() || self.vertices_vf.is_empty() {
            return (0, 0);
        }
        let ray_start = if local_pos_vf.length_squared() > 1.0e-6 {
            local_pos_vf.normalize() * 10.0
        } else {
            Vec3::ZERO
        };
        if let Some(hit) = self.raycast_segment_uv(ray_start, DAMAGE_LOOKUP_ANCHOR_VF) {
            return (hit.damage_zone_id, hit.deform_zone_id);
        }
        if let Some(hit) = self.raycast_segment_uv(ray_start, self.center_vf) {
            return (hit.damage_zone_id, hit.deform_zone_id);
        }
        // Fallback: nearest hull vertex UV (`0x004e0950`).
        let mut best_vi = 0usize;
        let mut best_d2 = f32::INFINITY;
        for (vi, &v) in self.vertices_vf.iter().enumerate() {
            let d2 = v.distance_squared(local_pos_vf);
            if d2 < best_d2 {
                best_d2 = d2;
                best_vi = vi;
            }
        }
        self.lookup_vertex_zones(best_vi)
    }
}

/// Maps a car-local `_VF` impact position to a coarse [`DamageZone`] for wheel-corner puncture
/// routing and synthetic/no-`.sgc` fallback paths.
#[must_use]
pub fn classify_legacy_damage_zone(local_pos_vf: Vec3, bounds: &ChassisBoundsConfig) -> DamageZone {
    if !local_pos_vf.is_finite() {
        return DamageZone::FrontCenter;
    }
    let y_mid = 0.5 * (bounds.front_y + bounds.rear_y);
    let y_span = (bounds.rear_y - bounds.front_y).abs().max(1.0);
    if local_pos_vf.z >= bounds.roof_z - 0.18 {
        return DamageZone::Roof;
    }
    if local_pos_vf.z <= bounds.bottom_z - 0.04
        && local_pos_vf.y > bounds.front_y + 0.35
        && local_pos_vf.y < bounds.rear_y - 0.35
    {
        return DamageZone::Underbody;
    }
    let front_cut = y_mid - y_span * 0.22;
    let rear_cut = y_mid + y_span * 0.22;
    let side_cut = bounds.half_width.abs() * 0.35;
    if local_pos_vf.y <= front_cut {
        if local_pos_vf.x > side_cut {
            DamageZone::FrontLeft
        } else if local_pos_vf.x < -side_cut {
            DamageZone::FrontRight
        } else {
            DamageZone::FrontCenter
        }
    } else if local_pos_vf.y >= rear_cut {
        if local_pos_vf.x > side_cut {
            DamageZone::RearLeft
        } else if local_pos_vf.x < -side_cut {
            DamageZone::RearRight
        } else {
            DamageZone::RearCenter
        }
    } else if local_pos_vf.x >= 0.0 {
        DamageZone::SideLeft
    } else {
        DamageZone::SideRight
    }
}

/// Summary of chassis collision, brake-wall, water, and prop events during one physics substep.
#[derive(Debug, Clone, Default)]
pub struct ChassisStepReport {
    pub active_contacts: u32,
    pub peak_impulse_ns: f32,
    pub total_impulse_ns: f32,
    pub broken_props_delta: u32,
    pub water_depth_m: f32,
    pub brake_wall_active: bool,
    /// `true` when overlapping a signal-only `0x4000` brake-wall segment (Rally School obstacle).
    pub soft_brake_wall_hit: bool,
    /// `true` when overlapping a `0x8000` respawn-on-contact brake-wall segment (`RBR!0x004e4570`).
    pub brake_wall_respawn_hit: bool,
    pub spectator_zone_hit: bool,
    /// Peak impact impulse (N·s) accumulated near each wheel corner `[LF, RF, LB, RB]`.
    pub wheel_corner_impulses_ns: [f32; 4],
    /// `true` when swept TOI rollback (`0x00526d20` -> `0x0052cfd0` -> `0x0052d110`) fired on this substep.
    pub toi_rollback_triggered: bool,
    /// Minimum non-bendable swept TOI observed on this substep (`2.0` if none, `0.0..=1.0` when rolled back).
    pub min_toi: f32,
    /// Discrete hard/breakable/scrape impact events emitted for 64-zone `CarDamageHandler::apply_impact` (`0x004f12a0`).
    pub impact_events: Vec<ChassisImpactEvent>,
    /// `true` when any resting/bendable scrape contact emitted a `CSigCarDamage` signal (`0x004ec140 -> 0x004f12a0`, `A2-O3-2`).
    pub scrape_emitted_signal: bool,
    /// `true` when any resting/bendable scrape contact deformed a 64-zone body panel (`A2-O3-2`).
    pub scrape_did_deform: bool,
    /// `true` when any resting/bendable scrape contact triggered catastrophic engine kill (`A2-O3-2`).
    pub scrape_catastrophic_kill: bool,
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
    // Exact `RBR!0x0052bb88` (`comiss [esi+0x14], 0.0; jbe 0x52bbe3`, `A2-O3-4`): only `+BENDABLE`
    // surfaces with `eHigh > 0.0` use the foliage spring (`k = eLow`, cap `min(eHigh, 5*m*g)`)
    // without synthetic `5000`/`250` floors; `eHigh <= 0.0` (including NGP-zeroed `Metal_Barrier`
    // `id=64`) falls through to the hard resting stiffness branch (`m*g / 0.03`, cap `1.5*m*g`).
    let (k_n, f_n) = if is_bendable && bend_max_force_n > 0.0 {
        let k = bend_stiffness_n_m.max(0.0);
        let cap = bend_max_force_n;
        let f = (penetration_m * k * sep_ramp)
            .min(cap * sep_ramp)
            .min(5.0 * mg * sep_ramp);
        (k, f)
    } else {
        // Hard surface resting stiffness `m*g / 0.03`, capped at `1.5 * m * g` (`14.715 * m`).
        let pen_clamped = penetration_m.min(0.02);
        let k = mg / 0.03;
        let f = (pen_clamped * k * sep_ramp).min(1.5 * mg * sep_ramp);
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
        // Retail `RBR!0x0052bd4f..0x0052bd5a` (`R1-A2-1`): foliage tangential drag floor
        // `(vt_len * 0.2).clamp(0, 1)` runs ONLY when `eLow > 0.0` (`bend_stiffness_n_m > 0.0`).
        if is_bendable && bend_stiffness_n_m > 0.0 && f_t < f_n {
            let drag_frac = (vt_len * 0.2).clamp(0.0, 1.0);
            f_t = f_t.max(f_n * drag_frac);
        }
        force -= t_hat * f_t;
    }

    force
}

/// NGP 7.5 car-mass reference inverse mass (`0.000714 kg^-1 ≈ 1 / 1400.56 kg`;
/// `NGP.dll!0x100b8080` `0x1015f354`, `0x100b7f20`).
pub const NGP_DAMAGE_REF_INV_MASS: f32 = 0.000_714;

/// Routes a chassis impact impulse (N·s) in a given [`DamageZone`] into [`VehicleDamageState`]
/// at the nominal vanilla reference mass (`1 / 0.000714 ≈ 1400.56 kg`).
///
/// For live vehicles, prefer [`apply_zone_impact_damage_for_mass`] which scales all impact
/// thresholds by NGP's car-mass ratio `car_mass_kg * 0.000714` (`NGP.dll!0x1003f640`,
/// `0x100b7f20`, `0x100b8080`, `0x100b79b0`).
pub fn apply_zone_impact_damage(
    zone: DamageZone,
    impulse_ns: f32,
    damage: &mut VehicleDamageState,
) -> Vec<SgcDetachablePanelKind> {
    apply_zone_impact_damage_for_mass(zone, impulse_ns, 1.0 / NGP_DAMAGE_REF_INV_MASS, damage)
}

/// Routes a chassis impact impulse (N·s) in a given [`DamageZone`] into [`VehicleDamageState`],
/// scaling all NGP impact thresholds by `mass_scale = car_mass_kg * 0.000714` (`NGP.dll!0x1003f640`,
/// `0x100b7f20`, `0x100b8080`, `0x100b79b0`, `0x100f816a`), matching
/// `RichardBurnsRally_SSE.exe!0x004f12a0` (`500 * ms` threshold + neighbor propagation),
/// `0x004edee0` (64-zone monotonic body deformation), `0x004ef680` (`11,000 * ms` severe scale),
/// and `0x0046b160` / `0x004ec040` / `0x004ec070` (panel detachment thresholds).
///
/// Returns any car panels newly detached by this impact.
///
/// Provenance: rbr_sse_non4gb:0x004f12a0, rbr_sse_non4gb:0x004edee0, rbr_sse_non4gb:0x004ef680,
/// rbr_sse_non4gb:0x0046b160, ngp_dll:0x100b7f20, ngp_dll:0x100b8080, ngp_dll:0x1018544c
pub fn apply_zone_impact_damage_for_mass(
    zone: DamageZone,
    impulse_ns: f32,
    car_mass_kg: f32,
    damage: &mut VehicleDamageState,
) -> Vec<SgcDetachablePanelKind> {
    apply_zone_impact_damage_for_mass_with_cooldown(zone, impulse_ns, car_mass_kg, damage, None)
}

pub(crate) fn apply_zone_impact_damage_for_mass_with_cooldown(
    zone: DamageZone,
    impulse_ns: f32,
    car_mass_kg: f32,
    damage: &mut VehicleDamageState,
    mut loosen_cooldown_s: Option<&mut [f32; 7]>,
) -> Vec<SgcDetachablePanelKind> {
    let mut newly_detached = Vec::new();
    let ms = if car_mass_kg.is_finite() && car_mass_kg > 0.0 {
        (car_mass_kg * NGP_DAMAGE_REF_INV_MASS).clamp(0.1, 10.0)
    } else {
        1.0
    };
    let thresh_ns = IMPACT_DAMAGE_THRESHOLD_NS * ms;
    let cat_ns = IMPACT_CATASTROPHIC_NS * ms;
    if !impulse_ns.is_finite() || impulse_ns <= thresh_ns {
        return newly_detached;
    }
    let sev = ((impulse_ns - thresh_ns) / (cat_ns - thresh_ns)).clamp(0.0, 1.0);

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

    let diff = crate::damage_graph::DamageDifficulty::from_u8(damage.damage_difficulty);
    let mech_scale = diff.damage_scale();
    let shock_scale = diff.shock_scale();
    let mech_sev = sev * mech_scale;
    let shock_sev = sev * shock_scale;

    let prev_z1 = damage.deform_zones[1];
    let prev_z2 = damage.deform_zones[2];
    let prev_z3 = damage.deform_zones[3];
    let prev_z4 = damage.deform_zones[4];

    match zone {
        DamageZone::FrontCenter => {
            if mech_scale > 0.0 {
                damage.radiator_damage = (damage.radiator_damage + mech_sev * 0.95).clamp(0.0, 1.0);
                damage.engine_health = (damage.engine_health - mech_sev * 0.55).clamp(0.0, 1.0);
                damage.turbo_damage = (damage.turbo_damage + mech_sev * 0.45).clamp(0.0, 1.0);
                damage.turbo_hosing_damage =
                    (damage.turbo_hosing_damage + mech_sev * 0.45).clamp(0.0, 1.0);
                if sev > 0.30 {
                    let cyl_add = (sev - 0.30) * 0.70 * mech_scale;
                    for c in &mut damage.cylinder_damage {
                        *c = (*c + cyl_add).clamp(0.0, 1.0);
                    }
                }
                damage.headlight_damage[0] =
                    (damage.headlight_damage[0] + mech_sev * 0.70).clamp(0.0, 1.0);
                damage.headlight_damage[1] =
                    (damage.headlight_damage[1] + mech_sev * 0.70).clamp(0.0, 1.0);
                if sev > 0.25 {
                    damage.windshield_damage =
                        (damage.windshield_damage + (sev - 0.25) * 1.20 * mech_scale)
                            .clamp(0.0, 1.0);
                }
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
            if shock_scale > 0.0 {
                damage.damper_fade[wi] =
                    (damage.damper_fade[wi] + shock_sev * 0.75).clamp(0.0, 1.0);
            }
            if mech_scale > 0.0 {
                // Neighbor zone propagation into radiator & engine (`FUN_004f12a0` lines 158-167).
                damage.radiator_damage = (damage.radiator_damage + mech_sev * 0.35).clamp(0.0, 1.0);
                damage.engine_health = (damage.engine_health - mech_sev * 0.18).clamp(0.0, 1.0);
                damage.headlight_damage[wi] =
                    (damage.headlight_damage[wi] + mech_sev * 0.95).clamp(0.0, 1.0);
                if sev > 0.35 {
                    damage.windshield_damage =
                        (damage.windshield_damage + (sev - 0.35) * 0.85 * mech_scale)
                            .clamp(0.0, 1.0);
                }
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
            for z in [2, 21, 22, 23, 24] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::RearLeft | DamageZone::RearRight => {
            let wi = if zone == DamageZone::RearLeft { 2 } else { 3 };
            if shock_scale > 0.0 {
                damage.damper_fade[wi] =
                    (damage.damper_fade[wi] + shock_sev * 0.75).clamp(0.0, 1.0);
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
            if shock_scale > 0.0 {
                damage.damper_fade[0] = (damage.damper_fade[0] + shock_sev * 0.40).clamp(0.0, 1.0);
                damage.damper_fade[2] = (damage.damper_fade[2] + shock_sev * 0.40).clamp(0.0, 1.0);
            }
            for z in [4, 17, 18] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::SideRight => {
            if shock_scale > 0.0 {
                damage.damper_fade[1] = (damage.damper_fade[1] + shock_sev * 0.40).clamp(0.0, 1.0);
                damage.damper_fade[3] = (damage.damper_fade[3] + shock_sev * 0.40).clamp(0.0, 1.0);
            }
            for z in [3, 19, 20] {
                accum(damage, z, def_level);
            }
        }
        DamageZone::Roof | DamageZone::Underbody => {
            if mech_scale > 0.0 && sev > 0.30 {
                let s = (sev - 0.30) * mech_scale;
                damage.engine_health = (damage.engine_health - s * 0.25).clamp(0.0, 1.0);
                damage.radiator_damage = (damage.radiator_damage + s * 0.20).clamp(0.0, 1.0);
            }
            if zone == DamageZone::Roof {
                if mech_scale > 0.0 {
                    damage.windshield_damage =
                        (damage.windshield_damage + mech_sev * 1.35).clamp(0.0, 1.0);
                }
                for z in [29, 30, 31, 32] {
                    accum(damage, z, def_level);
                }
            } else {
                accum(damage, 1, def_level * 0.35);
                accum(damage, 2, def_level * 0.35);
            }
        }
    }

    if mech_scale <= 0.0 {
        return newly_detached;
    }

    // Evaluate retail 2-stage panel failure (`RBR!0x0046b160`, `0x004ed200`, `0x004ecb20`,
    // `0x00521d90`, `0x0051f350`):
    // - Mounted (`FrontBumper`, `RearBumper`, `RearWing`): single hit `> 2.0 * thresh` (`detach_cond`)
    //   jumps `0 -> 2` (instant detach); `> thresh` (`loose_cond`) transitions `0 -> 1` (loose/dangling);
    //   a distinct second `> thresh` hit (outside post-loosen cooldown) transitions `1 -> 2` (detach).
    // - Hinged (`Bonnet`, `DoorLeft`, `DoorRight`, `Exhaust`): `loose_cond` pops the latch `0 -> 1`
    //   (flapping on 1 hinge); second distinct hit or catastrophic `detach_cond` breaks the hinge `-> 2`.
    // - `set_panel_state` atomically syncs `aero_front_damage` (`FrontBumper`) and `aero_rear_damage`
    //   (`RearWing`) (`0/1/2`, matching `mounted_panels[0|2]` & `NGP!0x100470f0`).
    let curr_z1 = damage.deform_zones[1];
    let curr_z2 = damage.deform_zones[2];
    let curr_z3 = damage.deform_zones[3];
    let curr_z4 = damage.deform_zones[4];
    let mut try_panel_damage =
        |panel: SgcDetachablePanelKind, loose_cond: bool, detach_cond: bool| {
            let cur = damage.panel_state(panel);
            if cur >= 2 {
                return;
            }
            let pi = panel.index();
            let in_cooldown = loosen_cooldown_s
                .as_deref()
                .is_some_and(|cd| cd[pi] > 0.0);
            if detach_cond || (cur == 1 && loose_cond && !in_cooldown) {
                damage.set_panel_state(panel, 2);
                if let Some(cd) = loosen_cooldown_s.as_deref_mut() {
                    cd[pi] = 0.0;
                }
                newly_detached.push(panel);
            } else if cur == 0 && loose_cond {
                damage.set_panel_state(panel, 1);
                if let Some(cd) = loosen_cooldown_s.as_deref_mut() {
                    cd[pi] = 0.25;
                }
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
    let front_catastrophic = impulse_ns
        > if zone == DamageZone::FrontCenter {
            5_000.0 * ms
        } else {
            5_500.0 * ms
        };
    let rear_catastrophic = impulse_ns
        > if zone == DamageZone::RearCenter {
            5_000.0 * ms
        } else {
            5_500.0 * ms
        };
    try_panel_damage(
        SgcDetachablePanelKind::FrontBumper,
        hit_front && def_level >= 0.225,
        hit_front && (zone_triggered(prev_z1, curr_z1, def_level, 0.45) || front_catastrophic),
    );
    try_panel_damage(
        SgcDetachablePanelKind::Bonnet,
        hit_front && def_level >= 0.396,
        hit_front && zone_triggered(prev_z1, curr_z1, def_level, 0.72),
    );
    try_panel_damage(
        SgcDetachablePanelKind::RearBumper,
        hit_rear && def_level >= 0.225,
        hit_rear && (zone_triggered(prev_z2, curr_z2, def_level, 0.45) || rear_catastrophic),
    );
    try_panel_damage(
        SgcDetachablePanelKind::RearWing,
        hit_rear && def_level >= 0.31,
        hit_rear && (zone_triggered(prev_z2, curr_z2, def_level, 0.62) || rear_catastrophic),
    );
    try_panel_damage(
        SgcDetachablePanelKind::Exhaust,
        hit_rear && def_level >= 0.374,
        hit_rear && zone_triggered(prev_z2, curr_z2, def_level, 0.68),
    );
    try_panel_damage(
        SgcDetachablePanelKind::DoorLeft,
        hit_left && left_impact_lvl >= 0.429,
        hit_left && zone_triggered(prev_z4, curr_z4, left_impact_lvl, 0.78),
    );
    try_panel_damage(
        SgcDetachablePanelKind::DoorRight,
        hit_right && right_impact_lvl >= 0.429,
        hit_right && zone_triggered(prev_z3, curr_z3, right_impact_lvl, 0.78),
    );

    newly_detached
}

/// Swept vertex/probe contact collected across `(prev_pose -> curr_pose)` (`rbr_sse_non4gb:0x004e3070`).
#[derive(Debug, Clone)]
pub struct SweptHullContact {
    pub hit: crate::collision::ChassisHit,
    /// Normalized time-of-impact fraction along the substep (`0.0..=1.0`, `ev+0x94`).
    pub toi: f32,
    /// `true` when surface carries bendable flags (`0x2000 | 0x4000` / `BendableProp`) and must be
    /// pruned before TOI rollback (`rbr_sse_non4gb:0x004fc500`).
    pub is_bendable: bool,
    pub r_d: DVec3,
    pub normal_d: DVec3,
    pub local_pos_vf: Vec3,
    pub damage_zone_id: u8,
    pub deform_zone_id: u8,
    pub legacy_zone: DamageZone,
}

/// Static overlap world contact generated by [`generate_hull_world_contacts`] (`rbr_sse_non4gb:0x0051bd30`).
#[derive(Debug, Clone)]
pub struct GatheredWorldContact {
    pub hit: crate::collision::ChassisHit,
    pub r_d: DVec3,
    pub normal_d: DVec3,
    pub pen: f32,
    pub local_pos_vf: Vec3,
    pub damage_zone_id: u8,
    pub deform_zone_id: u8,
    pub zone: DamageZone,
}

/// Retail `rbr_sse_non4gb:0x004fc500` (`rbr_collision_solver_prune_and_min_toi`): removes all
/// bendable (`flags & 0x6000`) and non-finite TOI contacts and returns the minimum remaining TOI,
/// initialized from `2.0f` (`[0x0072ad94]`).
///
/// Provenance: rbr_sse_non4gb:0x004fc500
pub fn prune_bendable_and_min_toi(contacts: &mut Vec<SweptHullContact>) -> f32 {
    let mut min_toi = TOI_INIT_SENTINEL;
    contacts.retain(|c| !c.is_bendable && c.toi.is_finite());
    for c in contacts.iter() {
        if c.toi < min_toi {
            min_toi = c.toi;
        }
    }
    min_toi
}

/// Retail `rbr_sse_non4gb:0x0052cfd0` (`rbr_rigid_body_interpolate_to_toi`): rolls back rigid-body
/// position via linear lerp and orientation via antipodal-aligned NLERP (`t ∈ [0, 1]`).
/// Velocities are intentionally NOT modified (matching `0x0052cfd0`).
///
/// Provenance: rbr_sse_non4gb:0x0052cfd0
#[must_use]
pub fn interpolate_pose_to_toi(
    prev_cog_pos: Vec3,
    prev_rot: Quat,
    curr_cog_pos: Vec3,
    curr_rot: Quat,
    toi: f32,
) -> (Vec3, Quat) {
    let t = if toi.is_finite() {
        toi.clamp(0.0, 1.0)
    } else {
        1.0
    };
    let inv_t = 1.0 - t;
    let pos = prev_cog_pos * inv_t + curr_cog_pos * t;
    let q_prev = crate::collision::normalize_quat_or_identity(prev_rot);
    let q_curr_raw = crate::collision::normalize_quat_or_identity(curr_rot);
    // Align antipodal sign so extreme angular deltas can never cancel to zero norm.
    let q_curr = if q_prev.dot(q_curr_raw) < 0.0 {
        -q_curr_raw
    } else {
        q_curr_raw
    };
    let q_lerp = Quat::from_xyzw(
        q_curr.x * t + q_prev.x * inv_t,
        q_curr.y * t + q_prev.y * inv_t,
        q_curr.z * t + q_prev.z * inv_t,
        q_curr.w * t + q_prev.w * inv_t,
    );
    let lsq = q_lerp.length_squared();
    let rot = if lsq.is_finite() && lsq > 1.0e-12 {
        q_lerp * lsq.sqrt().recip()
    } else {
        q_prev
    };
    (pos, rot)
}

/// Retail `rbr_sse_non4gb:0x0052d110` (`rbr_rigid_body_integrate_remaining_substep`): purely
/// kinematic re-integration over `rem_dt = (1 - cur_toi) * dt` using post-impulse velocities
/// (Hamilton left-product `dq * q` with `dq = (0.5 * rem_dt * omega, 1.0)`, `pos += vel * rem_dt`,
/// NO force/gravity/tyre re-evaluation).
///
/// Provenance: rbr_sse_non4gb:0x0052d110
pub fn integrate_remaining_substep_pose(
    cog_pos: &mut Vec3,
    rot: &mut Quat,
    linear_vel: Vec3,
    angular_vel: Vec3,
    cur_toi: f32,
    dt: f32,
) {
    if !cur_toi.is_finite()
        || cur_toi >= 1.0
        || !dt.is_finite()
        || dt <= 0.0
        || !linear_vel.is_finite()
        || !angular_vel.is_finite()
    {
        return;
    }
    let rem_dt = (1.0 - cur_toi.clamp(0.0, 1.0)) * dt;
    if rem_dt <= 0.0 {
        return;
    }
    let q0 = crate::collision::normalize_quat_or_identity(*rot);
    let dq = Quat::from_xyzw(
        0.5 * rem_dt * angular_vel.x,
        0.5 * rem_dt * angular_vel.y,
        0.5 * rem_dt * angular_vel.z,
        1.0,
    );
    // Exact retail `0x00483dd0` left-product `dq * q0`.
    let next_q = dq * q0;
    let lsq = next_q.length_squared();
    *rot = if lsq.is_finite() && lsq > 1.0e-12 {
        next_q * lsq.sqrt().recip()
    } else {
        q0
    };
    *cog_pos += linear_vel * rem_dt;
}

/// Retail `rbr_sse_non4gb:0x004e3070` (`CBody::vfn+0xd8` swept vertex raycast): casts each hull
/// vertex (or 20-probe fallback point when `chassis_hull` is `None`) from its previous-substep
/// world position to its trial current-substep world position, capturing `ev.toi ∈ [0, 1]`.
///
/// Provenance: rbr_sse_non4gb:0x004e3070
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn collect_swept_hull_contacts(
    stage: &StageCollision,
    chassis_hull: Option<&ChassisHull>,
    bounds: &ChassisBoundsConfig,
    cog_vf: Vec3,
    prev_cog_pos: Vec3,
    prev_rot: Quat,
    curr_cog_pos: Vec3,
    curr_rot: Quat,
    knocked_props: &BTreeSet<u32>,
) -> Vec<SweptHullContact> {
    let mut out = Vec::new();
    let prev_rot_d = sanitize_quat_f64(prev_rot);
    let curr_rot_d = sanitize_quat_f64(curr_rot);
    let prev_cog_d = prev_cog_pos.as_dvec3();
    let curr_cog_d = curr_cog_pos.as_dvec3();
    let cog_vf_d = cog_vf.as_dvec3();

    let mut test_point = |local_vf: Vec3, dmg_z: u8, def_z: u8, legacy_zone: DamageZone| {
        let rel_vf_d = local_vf.as_dvec3() - cog_vf_d;
        let prev_w = prev_cog_d + prev_rot_d * rel_vf_d;
        let curr_w = curr_cog_d + curr_rot_d * rel_vf_d;
        let sweep_d = curr_w - prev_w;
        if sweep_d.length_squared() <= 1.0e-12 {
            return;
        }
        if let Some((hit, normal_d, t_d)) =
            stage.raycast_chassis_segment_f64(prev_w, sweep_d, knocked_props)
        {
            let toi = (t_d as f32).clamp(0.0, 1.0);
            let is_bendable = matches!(hit.object_kind, CollisionObjectKind::BendableProp)
                || (hit.surface.material.flags & SURFACE_FLAG_BENDABLE) != 0;
            // Lever arm relative to interpolated CoG at TOI.
            let cog_at_toi = prev_cog_d + (curr_cog_d - prev_cog_d) * t_d;
            let hit_w = prev_w + sweep_d * t_d;
            let r_d = hit_w - cog_at_toi;
            out.push(SweptHullContact {
                hit,
                toi,
                is_bendable,
                r_d,
                normal_d,
                local_pos_vf: local_vf,
                damage_zone_id: dmg_z,
                deform_zone_id: def_z,
                legacy_zone,
            });
        }
    };

    if let Some(hull) = chassis_hull {
        for (vi, &v_vf) in hull.vertices_vf.iter().enumerate() {
            let (dmg_z, def_z) = hull.lookup_vertex_zones(vi);
            let legacy = classify_legacy_damage_zone(v_vf, bounds);
            test_point(v_vf, dmg_z, def_z, legacy);
        }
    } else {
        for probe in build_chassis_probes(bounds, cog_vf) {
            test_point(probe.point_vf, 0, 0, probe.zone);
        }
    }
    out
}

/// Retail `rbr_sse_non4gb:0x0051bd30` (`rbr_rigid_body_generate_world_contacts`): 3-pass convex
/// hull world contact generator:
/// 1. Pass 1 — Vertex rays `hull_center_world -> vertex_world[i]` (`0x004e0950` vertex UV zones).
/// 2. Pass 2 — Bi-directional edge rays `v_a -> v_b` & `v_b -> v_a` + midpoint refinement ray
///    `(m + n) -> m` across non-coplanar edges (`0x004e0840` / `0x004f8560` + NGP `0x1002e6e0`).
/// 3. Pass 3 — Fallback triangle overlap (`0x004febc0` -> `0x004fe2d0`) ONLY if Passes 1 & 2 find 0 hits.
///
/// Provenance: rbr_sse_non4gb:0x0051bd30, rbr_sse_non4gb:0x004febc0, rbr_sse_non4gb:0x004fe2d0
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn generate_hull_world_contacts(
    stage: &StageCollision,
    hull: &ChassisHull,
    bounds: &ChassisBoundsConfig,
    cog_vf: Vec3,
    cog_d: DVec3,
    rot_d: DQuat,
    knocked_props: &BTreeSet<u32>,
) -> Vec<GatheredWorldContact> {
    let mut contacts = Vec::with_capacity(32);
    let rot_d_conj = rot_d.conjugate();
    let cog_vf_d = cog_vf.as_dvec3();
    let center_rel_d = rot_d * (hull.center_vf.as_dvec3() - cog_vf_d);
    let center_w_d = cog_d + center_rel_d;

    // Precompute world vertices in `f64` for translation-invariant raycasts.
    let verts_rel_d: Vec<DVec3> = hull
        .vertices_vf
        .iter()
        .map(|v| rot_d * (v.as_dvec3() - cog_vf_d))
        .collect();

    // Pass 1: Vertex rays `hull_center -> vertex[i]` (`0x51bdf3..0x51bf56`).
    for (vi, &v_vf) in hull.vertices_vf.iter().enumerate() {
        let dir_d = verts_rel_d[vi] - center_rel_d;
        if dir_d.length_squared() <= 1.0e-10 {
            continue;
        }
        if let Some((hit, normal_d, t_d)) =
            stage.raycast_chassis_segment_f64(center_w_d, dir_d, knocked_props)
        {
            let seg_len = dir_d.length() as f32;
            let pen = ((1.0 - t_d as f32) * seg_len).clamp(0.0, 0.45);
            if pen > 1.0e-4 {
                let (dmg_z, def_z) = hull.lookup_vertex_zones(vi);
                let r_d = center_rel_d + dir_d * t_d;
                let local_pos_vf = (rot_d_conj * r_d + cog_vf_d).as_vec3();
                contacts.push(GatheredWorldContact {
                    hit,
                    r_d,
                    normal_d,
                    pen,
                    local_pos_vf,
                    damage_zone_id: dmg_z,
                    deform_zone_id: def_z,
                    zone: classify_legacy_damage_zone(v_vf, bounds),
                });
            }
        }
    }

    // Pass 2: Bi-directional non-coplanar edge rays `v_a -> v_b` & `v_b -> v_a` (`0x51c0dc..0x51c51a`).
    for (ei, edge) in hull.edges.iter().enumerate() {
        let va_rel = verts_rel_d[usize::from(edge.v[0])];
        let vb_rel = verts_rel_d[usize::from(edge.v[1])];
        let ab_d = vb_rel - va_rel;
        if ab_d.length_squared() <= 1.0e-10 {
            continue;
        }
        let fwd = stage.raycast_chassis_segment_f64(cog_d + va_rel, ab_d, knocked_props);
        let rev = stage.raycast_chassis_segment_f64(cog_d + vb_rel, -ab_d, knocked_props);
        if let (Some((h1, n1_d, t1_d)), Some((_h2, n2_d, t2_d))) = (fwd, rev) {
            let p1_rel = va_rel + ab_d * t1_d;
            let p2_rel = vb_rel - ab_d * t2_d;
            let mid_rel = (p1_rel + p2_rel) * 0.5;
            let n_sum = n1_d + n2_d;
            let n_l1 = n_sum.x.abs() + n_sum.y.abs() + n_sum.z.abs();
            let refine_n_d = if n_l1 < 1.0 {
                (center_rel_d - mid_rel).normalize_or(n1_d)
            } else {
                n_sum.normalize_or(n1_d)
            };
            // Refinement ray `(m + n) -> m` (`0x51c240..0x51c290`) recovers exact front face normal & depth.
            let ref_start_d = cog_d + mid_rel + refine_n_d;
            let ref_dir_d = -refine_n_d;
            let (final_hit, final_n_d, final_r_d, pen) =
                if let Some((rhit, rn_d, rt_d)) =
                    stage.raycast_chassis_segment_f64(ref_start_d, ref_dir_d, knocked_props)
                {
                    let r_d = mid_rel + refine_n_d * (1.0 - rt_d);
                    let depth = ((1.0 - rt_d) as f32).clamp(0.005, 0.45);
                    (rhit, rn_d, r_d, depth)
                } else {
                    (h1, refine_n_d, mid_rel, 0.025)
                };
            let hit_vf = (rot_d_conj * final_r_d + cog_vf_d).as_vec3();
            let (dmg_z, def_z) = hull.project_edge_uv(ei, hit_vf);
            contacts.push(GatheredWorldContact {
                hit: final_hit,
                r_d: final_r_d,
                normal_d: final_n_d,
                pen,
                local_pos_vf: hit_vf,
                damage_zone_id: dmg_z,
                deform_zone_id: def_z,
                zone: classify_legacy_damage_zone(hit_vf, bounds),
            });
        }
    }

    // Pass 3: Fallback triangle overlap (`0x004febc0` -> `0x004fe2d0`), ONLY when Passes 1 & 2
    // returned zero hits (`0x51bf68` / `0x51c522`).
    if contacts.is_empty() {
        let rot = rot_d.as_quat();
        let car_origin = (cog_d - rot_d * cog_vf_d).as_vec3();
        let world_hull = hull.transform_to_world(car_origin, rot);
        for (hit, pen) in stage.collect_hull_fallback_contacts(
            world_hull.center_world,
            &world_hull.vertices_world,
            world_hull.aabb_min,
            world_hull.aabb_max,
            knocked_props,
        ) {
            let r_d = hit.surface.position.as_dvec3() - cog_d;
            let local_pos_vf = (rot_d_conj * r_d + cog_vf_d).as_vec3();
            let (dmg_z, def_z) = hull.lookup_damage_zones_for_local_point(local_pos_vf);
            contacts.push(GatheredWorldContact {
                normal_d: hit.surface.normal.as_dvec3().normalize_or(DVec3::Z),
                hit,
                r_d,
                pen: pen.clamp(0.0, 0.45),
                local_pos_vf,
                damage_zone_id: dmg_z,
                deform_zone_id: def_z,
                zone: classify_legacy_damage_zone(local_pos_vf, bounds),
            });
        }
    }

    contacts
}

#[inline]
fn sanitize_quat_f64(rot: Quat) -> DQuat {
    let lsq_f = rot.length_squared();
    if lsq_f.is_finite() && lsq_f > 1e-12 {
        let qd = DQuat::from_xyzw(
            f64::from(rot.x),
            f64::from(rot.y),
            f64::from(rot.z),
            f64::from(rot.w),
        );
        let lsq_d = qd.length_squared();
        if lsq_d.is_finite() && lsq_d > 1e-24 {
            qd * lsq_d.sqrt().recip()
        } else {
            DQuat::IDENTITY
        }
    } else {
        DQuat::IDENTITY
    }
}

/// Retail `rbr_sse_non4gb:0x00526d20` + `0x00525640` + `0x004fca20` + `0x00525760` + `0x0052753a`:
/// executes Pass 0 swept TOI rollback (max 1 iteration, bendable pruning, aligned NLERP rollback,
/// due-event solve within `ev.toi - 0.1 <= toi`, and purely kinematic remaining-substep
/// re-integration) followed by the post-TOI static overlap / resting / depenetration / brake-wall /
/// water / high-spin pass.
///
/// Provenance: rbr_sse_non4gb:0x00526d20, rbr_sse_non4gb:0x004fc500, rbr_sse_non4gb:0x00525640,
/// rbr_sse_non4gb:0x0052cfd0, rbr_sse_non4gb:0x004fca20, rbr_sse_non4gb:0x00525760,
/// rbr_sse_non4gb:0x0052d110, rbr_sse_non4gb:0x004e3070
#[allow(clippy::too_many_arguments)]
pub fn step_chassis_collision_with_toi(
    stage: &StageCollision,
    chassis_hull: Option<&ChassisHull>,
    bounds: &ChassisBoundsConfig,
    cog_vf: Vec3,
    mass_kg: f32,
    inertia_diag: Vec3,
    dt: f32,
    prev_cog_pos: Vec3,
    prev_rot: Quat,
    cog_pos: &mut Vec3,
    rot: &mut Quat,
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
    support_force_z: Option<f32>,
    total_force: &mut Vec3,
    total_torque: &mut Vec3,
    damage: &mut VehicleDamageState,
    knocked_props: &mut BTreeSet<u32>,
    dynamic_props: &mut Vec<DynamicPropBody>,
    next_dynamic_prop_id: &mut u32,
    panel_loosen_cooldown_s: &mut [f32; 7],
) -> ChassisStepReport {
    let mut report = ChassisStepReport {
        min_toi: TOI_INIT_SENTINEL,
        ..ChassisStepReport::default()
    };
    if !dt.is_finite()
        || dt <= 0.0
        || !prev_cog_pos.is_finite()
        || !prev_rot.is_finite()
        || !cog_pos.is_finite()
        || !rot.is_finite()
        || !linear_vel.is_finite()
        || !angular_vel.is_finite()
    {
        return report;
    }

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

    // Pass 0: Swept TOI detection & 1-iteration rollback/re-integration (`0x00526d20`).
    let moved_sq = (*cog_pos - prev_cog_pos).length_squared();
    let rotated = prev_rot.angle_between(*rot);
    if moved_sq > 1.0e-10 || (rotated.is_finite() && rotated > 1.0e-6) {
        let mut swept = collect_swept_hull_contacts(
            stage,
            chassis_hull,
            bounds,
            cog_vf,
            prev_cog_pos,
            prev_rot,
            *cog_pos,
            *rot,
            knocked_props,
        );
        let min_toi = prune_bendable_and_min_toi(&mut swept);
        report.min_toi = min_toi;
        if min_toi.is_finite() && min_toi <= TOI_MAX_VALID {
            let toi = min_toi.clamp(0.0, 1.0);
            // Check due events within `ev.toi - 0.1 <= toi` (`0x004fca20`) for any genuine closing hit.
            let has_closing_due = swept.iter().any(|c| {
                if c.toi - TOI_DUE_WINDOW > toi {
                    return false;
                }
                let r = c.r_d.as_vec3();
                let n = c.normal_d.as_vec3();
                let v_n = (*linear_vel + angular_vel.cross(r)).dot(n);
                match c.hit.object_kind {
                    CollisionObjectKind::Terrain | CollisionObjectKind::RigidProp => {
                        v_n < -STATIC_HARD_CONTACT_MIN_APPROACH_MPS
                    }
                    CollisionObjectKind::BreakableProp { .. } => v_n < -0.05,
                    _ => false,
                }
            });
            if has_closing_due {
                // 1. Roll back pose to TOI (`0x0052cfd0` — velocities untouched).
                let (toi_pos, toi_rot) =
                    interpolate_pose_to_toi(prev_cog_pos, prev_rot, *cog_pos, *rot, toi);
                *cog_pos = toi_pos;
                *rot = toi_rot;
                report.toi_rollback_triggered = true;
                report.min_toi = toi;

                // 2. Convert due swept events (`ev.toi - 0.1 <= toi`) into contacts at TOI pose
                //    and solve impulses identically to the static hard/breakable solver (`0x004fca20`).
                let due_contacts: Vec<GatheredWorldContact> = swept
                    .into_iter()
                    .filter(|c| c.toi - TOI_DUE_WINDOW <= toi)
                    .map(|c| GatheredWorldContact {
                        hit: c.hit,
                        r_d: c.r_d,
                        normal_d: c.normal_d,
                        pen: 0.0,
                        local_pos_vf: c.local_pos_vf,
                        damage_zone_id: c.damage_zone_id,
                        deform_zone_id: c.deform_zone_id,
                        zone: c.legacy_zone,
                    })
                    .collect();
                let toi_rot_d = sanitize_quat_f64(toi_rot);
                let toi_car_origin = toi_pos - toi_rot * cog_vf;
                let mut dummy_pushes = Vec::new();
                solve_hard_and_breakable_contacts(
                    stage,
                    chassis_hull,
                    bounds,
                    safe_mass,
                    inv_mass,
                    inv_inertia_local,
                    toi_pos,
                    toi_car_origin,
                    toi_rot,
                    toi_rot_d,
                    &due_contacts,
                    linear_vel,
                    angular_vel,
                    damage,
                    knocked_props,
                    dynamic_props,
                    next_dynamic_prop_id,
                    panel_loosen_cooldown_s,
                    &mut dummy_pushes,
                    &mut report,
                );

                // 3. Re-integrate remaining substep `(1 - toi) * dt` kinematically (`0x0052d110`).
                integrate_remaining_substep_pose(cog_pos, rot, *linear_vel, *angular_vel, toi, dt);
            }
        }
    }

    // Post-TOI static overlap / resting / bendable / breakable / damping / depenetration /
    // brake-wall / water / high-spin pass (`0x0052753a..0x005275cd`).
    step_chassis_collision_static_core(
        stage,
        chassis_hull,
        bounds,
        cog_vf,
        mass_kg,
        inertia_diag,
        dt,
        cog_pos,
        *rot,
        linear_vel,
        angular_vel,
        support_force_z,
        total_force,
        total_torque,
        damage,
        knocked_props,
        dynamic_props,
        next_dynamic_prop_id,
        panel_loosen_cooldown_s,
        &mut report,
    );
    report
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
    let mut local_cooldown = [0.0f32; 7];
    step_chassis_collision_with_cooldown(
        stage,
        bounds,
        cog_vf,
        mass_kg,
        inertia_diag,
        dt,
        cog_pos,
        rot,
        linear_vel,
        angular_vel,
        total_force,
        total_torque,
        damage,
        knocked_props,
        dynamic_props,
        next_dynamic_prop_id,
        &mut local_cooldown,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn step_chassis_collision_with_cooldown(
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
    panel_loosen_cooldown_s: &mut [f32; 7],
) -> ChassisStepReport {
    let mut report = ChassisStepReport {
        min_toi: TOI_INIT_SENTINEL,
        ..ChassisStepReport::default()
    };
    step_chassis_collision_static_core(
        stage,
        None,
        bounds,
        cog_vf,
        mass_kg,
        inertia_diag,
        dt,
        cog_pos,
        rot,
        linear_vel,
        angular_vel,
        None,
        total_force,
        total_torque,
        damage,
        knocked_props,
        dynamic_props,
        next_dynamic_prop_id,
        panel_loosen_cooldown_s,
        &mut report,
    );
    report
}

#[allow(clippy::too_many_arguments)]
fn step_chassis_collision_static_core(
    stage: &StageCollision,
    chassis_hull: Option<&ChassisHull>,
    bounds: &ChassisBoundsConfig,
    cog_vf: Vec3,
    mass_kg: f32,
    inertia_diag: Vec3,
    dt: f32,
    cog_pos: &mut Vec3,
    rot: Quat,
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
    support_force_z: Option<f32>,
    total_force: &mut Vec3,
    total_torque: &mut Vec3,
    damage: &mut VehicleDamageState,
    knocked_props: &mut BTreeSet<u32>,
    dynamic_props: &mut Vec<DynamicPropBody>,
    next_dynamic_prop_id: &mut u32,
    panel_loosen_cooldown_s: &mut [f32; 7],
    report: &mut ChassisStepReport,
) {
    if !dt.is_finite()
        || dt <= 0.0
        || !cog_pos.is_finite()
        || !rot.is_finite()
        || !linear_vel.is_finite()
        || !angular_vel.is_finite()
    {
        return;
    }
    let rot_d = sanitize_quat_f64(rot);
    let rot_d_conj = rot_d.conjugate();
    let rot = rot_d.as_quat();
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
    let cog_d = cog_val.as_dvec3();
    let cog_vf_d = cog_vf.as_dvec3();
    let car_origin = cog_val - rot * cog_vf;

    // Phase 1: Gather the full contact manifold (either compiled `.sgc` `ChassisHull` 3-pass
    // `0x0051bd30` or 20-probe + 4-bumper-sweep fallback when `chassis_hull` is `None`).
    let contacts: Vec<GatheredWorldContact> = if let Some(hull) = chassis_hull {
        generate_hull_world_contacts(stage, hull, bounds, cog_vf, cog_d, rot_d, knocked_props)
    } else {
        let probes = build_chassis_probes(bounds, cog_vf);
        let mut fallback = Vec::with_capacity(24);
        // Pass 1: 20 outward rays from CoG to hull probes.
        for probe in probes {
            let rel_dir_d = rot_d * (probe.point_vf.as_dvec3() - cog_vf_d);
            if let Some((hit, normal_d, t_d)) =
                stage.raycast_chassis_segment_f64(cog_d, rel_dir_d, knocked_props)
            {
                let probe_len = rel_dir_d.length() as f32;
                let pen = ((1.0 - t_d as f32) * probe_len).clamp(0.0, 0.45);
                if pen > 1e-4 {
                    let r_d = rel_dir_d * t_d;
                    let local_pos_vf = (rot_d_conj * r_d + cog_vf_d).as_vec3();
                    fallback.push(GatheredWorldContact {
                        hit,
                        r_d,
                        normal_d,
                        pen,
                        local_pos_vf,
                        damage_zone_id: 0,
                        deform_zone_id: 0,
                        zone: probe.zone,
                    });
                }
            }
        }
        // Pass 2: Horizontal bumper-edge sweeps across front & rear beltlines.
        let bumper_sweeps = [
            (probes[4].point_vf, probes[3].point_vf, DamageZone::FrontLeft, true),
            (probes[4].point_vf, probes[5].point_vf, DamageZone::FrontRight, true),
            (probes[10].point_vf, probes[9].point_vf, DamageZone::RearLeft, false),
            (probes[10].point_vf, probes[11].point_vf, DamageZone::RearRight, false),
        ];
        for (a_vf, b_vf, side_zone, is_front) in bumper_sweeps {
            let a_rel_d = rot_d * (a_vf.as_dvec3() - cog_vf_d);
            let b_rel_d = rot_d * (b_vf.as_dvec3() - cog_vf_d);
            let sweep_dir_d = b_rel_d - a_rel_d;
            if let Some((edge_hit, edge_normal_d, edge_t_d)) =
                stage.raycast_chassis_segment_f64(cog_d + a_rel_d, sweep_dir_d, knocked_props)
            {
                let edge_r_d = a_rel_d + sweep_dir_d * edge_t_d;
                let hit_vf = (rot_d_conj * edge_r_d + cog_vf_d).as_vec3();
                let outer_y = if is_front { bounds.front_y } else { bounds.rear_y };
                let inner_vf = Vec3::new(hit_vf.x, cog_vf.y, hit_vf.z);
                let outer_vf = Vec3::new(hit_vf.x, outer_y, hit_vf.z);
                let inner_rel_d = rot_d * (inner_vf.as_dvec3() - cog_vf_d);
                let outer_rel_d = rot_d * (outer_vf.as_dvec3() - cog_vf_d);
                let long_dir_d = outer_rel_d - inner_rel_d;
                let zone = if hit_vf.x.abs() < bounds.half_width * 0.35 {
                    if is_front {
                        DamageZone::FrontCenter
                    } else {
                        DamageZone::RearCenter
                    }
                } else {
                    side_zone
                };
                if let Some((long_hit, long_normal_d, long_t_d)) =
                    stage.raycast_chassis_segment_f64(cog_d + inner_rel_d, long_dir_d, knocked_props)
                {
                    let len = long_dir_d.length() as f32;
                    let pen = ((1.0 - long_t_d as f32) * len).clamp(0.0, 0.45);
                    if pen > 1e-4 {
                        let r_d = inner_rel_d + long_dir_d * long_t_d;
                        let local_pos_vf = (rot_d_conj * r_d + cog_vf_d).as_vec3();
                        fallback.push(GatheredWorldContact {
                            hit: long_hit,
                            r_d,
                            normal_d: long_normal_d,
                            pen,
                            local_pos_vf,
                            damage_zone_id: 0,
                            deform_zone_id: 0,
                            zone,
                        });
                    }
                } else {
                    fallback.push(GatheredWorldContact {
                        hit: edge_hit,
                        r_d: edge_r_d,
                        normal_d: edge_normal_d,
                        pen: 0.025,
                        local_pos_vf: hit_vf,
                        damage_zone_id: 0,
                        deform_zone_id: 0,
                        zone,
                    });
                }
            }
        }
        fallback
    };

    // Collect hard-contact penetration push vectors for `FUN_004fb890` position projection.
    let mut hard_pushes: Vec<Vec3> = Vec::with_capacity(32);

    // Phase 2a & 2b (impulses + damage + breakable props).
    solve_hard_and_breakable_contacts(
        stage,
        chassis_hull,
        bounds,
        safe_mass,
        inv_mass,
        inv_inertia_local,
        cog_val,
        car_origin,
        rot,
        rot_d,
        &contacts,
        linear_vel,
        angular_vel,
        damage,
        knocked_props,
        dynamic_props,
        next_dynamic_prop_id,
        panel_loosen_cooldown_s,
        &mut hard_pushes,
        report,
    );

    // Retail `CBody` resting contacts + `720 Hz` scrape cadence (`RBR!0x004fbf00`, `0x004fc730`,
    // `0x005274ca`, `A2-O3-1..4`, `R1-A2-2`).
    apply_resting_contacts_and_scrape_ticks(
        chassis_hull,
        bounds,
        safe_mass,
        car_origin,
        cog_val,
        rot,
        dt,
        &contacts,
        *linear_vel,
        *angular_vel,
        damage,
        dynamic_props,
        next_dynamic_prop_id,
        total_force,
        total_torque,
        report,
    );

    // Phase 2c: Solid OBB/sphere damping and spectator volumes (`RBR!0x004f3950` -> `0x0052c220`).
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

    // Pass 3: Multi-contact penetration projection (`RichardBurnsRally_SSE.exe!0x004fb890`,
    // capped at `8` pushes per `0x004fb863`: `cmp edx, 0x8; jae 0x4fb888`, `A2-O3-1`).
    apply_retail_penetration_pushes(&hard_pushes, cog_pos);

    // Pass 4: `.col` stage boundary brake-wall ribbon friction (`RBR!0x004e4570` / `0x004e7ad0`),
    // outward-velocity braking (`RBR!0x00529640`), and swept outer-edge crossing (`RBR!0x004e3a10`).
    let cog_xy = Vec2::new(cog_pos.x, cog_pos.y);
    if let Some(bw) = stage.query_brake_wall(cog_xy, BRAKE_WALL_BUFFER_M) {
        if bw.soft_only {
            report.soft_brake_wall_hit = true;
        }
        if bw.respawn_on_contact {
            report.brake_wall_respawn_hit = true;
        }
        if !bw.soft_only {
            report.brake_wall_active = true;
            let mg = safe_mass * 9.81;

            if bw.ribbon_penetration > 0.0 {
                let v_horiz = Vec3::new(linear_vel.x, linear_vel.y, 0.0);
                let v_len = v_horiz.length();
                if v_len > 0.001 {
                    let wall_weight = (bw.ribbon_penetration * 3.0).clamp(0.0, 1.0);
                    let low_speed_weight = (v_len * 2.0).clamp(0.0, 1.0);
                    let high_speed_weight = (v_len * 0.01).clamp(0.0, 1.0);
                    let support_z = support_force_z
                        .unwrap_or(total_force.z + mg)
                        .max(0.0);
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

            let n3 = Vec3::new(bw.inward_normal.x, bw.inward_normal.y, 0.0);
            let v_in = linear_vel.dot(n3);
            if v_in < 0.0 {
                let d_rem = bw.dist_to_outer_m - BRAKE_WALL_BUFFER_M;
                let mut dv = -v_in;
                if d_rem > 0.01 {
                    let a = (v_in * v_in) / (d_rem * 2.0);
                    if a > 1e-6 && dt < (-v_in) / a {
                        dv = a * BRAKE_WALL_FACTOR * dt;
                    }
                }
                *linear_vel += n3 * dv;
            }
        }
    }

    // 4c. Swept outer brake-wall edge crossing guard (`RBR!0x004e3a10`).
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

    // Pass 5: `.col` water volume depth query for splash FX & deep-water stuck detection
    // (`RBR!0x0053dad0..0x0053daf6`, `A2-O2-6`: retail RBR + NGP 7.5 applies no hydrodynamic
    // hull drag or yaw damping forces; `water_depth` feeds splash particles & stuck timer only).
    let hull_bottom_z = cog_pos.z - (cog_vf.z - bounds.bottom_z).max(0.10);
    report.water_depth_m = stage.query_water_depth(Vec3::new(cog_pos.x, cog_pos.y, hull_bottom_z));

    // Pass 6: High-spin quadratic angular velocity damping (`RichardBurnsRally_SSE.exe!0x004e7dc0`).
    let w_mag = angular_vel.length();
    if w_mag > 5.0 {
        let excess = w_mag - 5.0;
        let damp_torque = -5.0 * excess * excess / w_mag;
        *total_torque += *angular_vel * damp_torque;
    }
}

#[allow(clippy::too_many_arguments)]
fn solve_hard_and_breakable_contacts(
    stage: &StageCollision,
    chassis_hull: Option<&ChassisHull>,
    bounds: &ChassisBoundsConfig,
    safe_mass: f32,
    inv_mass: f32,
    inv_inertia_local: Vec3,
    cog_val: Vec3,
    car_origin: Vec3,
    rot: Quat,
    rot_d: DQuat,
    contacts: &[GatheredWorldContact],
    linear_vel: &mut Vec3,
    angular_vel: &mut Vec3,
    damage: &mut VehicleDamageState,
    knocked_props: &mut BTreeSet<u32>,
    dynamic_props: &mut Vec<DynamicPropBody>,
    next_dynamic_prop_id: &mut u32,
    panel_loosen_cooldown_s: &mut [f32; 7],
    hard_pushes: &mut Vec<Vec3>,
    report: &mut ChassisStepReport,
) {
    let rot_d_conj = rot_d.conjugate();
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
        ) || (c.hit.surface.material.flags & SURFACE_FLAG_BENDABLE) != 0
        {
            continue;
        }
        report.active_contacts += 1;
        let normal = c.hit.surface.normal;
        let r = c.r_d.as_vec3();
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
        if c.pen > 0.005 && hard_pushes.len() < 8 {
            hard_pushes.push(normal * (c.pen - 0.005));
        }
    }

    if hard_work.len() == 1 {
        let c = &contacts[hard_work[0].idx];
        let mat = &c.hit.surface.material;
        let (j_n, _) = solve_hard_contact_impulse_classified(
            cog_val + hard_work[0].r,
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

    let emit_impact_event = |c: &GatheredWorldContact, j_n: f32, out: &mut Vec<ChassisImpactEvent>| {
        let (dmg_z, def_z) = if c.damage_zone_id != 0 || c.deform_zone_id != 0 {
            (c.damage_zone_id, c.deform_zone_id)
        } else if let Some(hull) = chassis_hull {
            hull.lookup_damage_zones_for_local_point(c.local_pos_vf)
        } else {
            (0, 0)
        };
        let surf_id = if c.hit.surface.layer_blend < 0.5 {
            c.hit.surface.surface_id_0
        } else {
            c.hit.surface.surface_id_1
        };
        out.push(ChassisImpactEvent {
            damage_zone_id: dmg_z,
            deform_zone_id: def_z,
            impulse_ns: j_n,
            local_pos: c.local_pos_vf,
            normal: c.hit.surface.normal,
            world_pos: c.hit.surface.position,
            surface_material_id: surf_id,
            legacy_zone: c.zone,
        });
    };

    let mut hard_tick_impulse = 0.0f32;
    let mut zone_impulses = [0.0f32; 10];
    let mut retail_graph_events: Vec<(u8, u8, f32)> = Vec::new();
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
            let c = &contacts[hc.idx];
            emit_impact_event(c, j_n, &mut report.impact_events);
            let ev = report.impact_events.last().copied();
            let zone = c.zone;
            hard_tick_impulse += j_n;
            report.total_impulse_ns += j_n;
            // `A2-O2-2`: When an `.sgc` hull is loaded, route ALL impacts (including `(0, 0)` UV
            // padding zones on cars like `impreza_2003_kazhol`) through retail `apply_impact_64zone`
            // (`RBR!0x004f12a0`), never falling back to synthetic 10-zone mechanical heuristics.
            if let Some(ev) = ev
                && chassis_hull.is_some()
            {
                retail_graph_events.push((ev.damage_zone_id, ev.deform_zone_id, j_n));
            } else {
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
            }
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
    for (dmg_z, def_z, imp) in retail_graph_events {
        let res = crate::damage_graph::apply_impact_64zone(damage, dmg_z, def_z, imp, safe_mass);
        spawn_detached_panels(
            res.newly_detached,
            *linear_vel,
            *angular_vel,
            dynamic_props,
            next_dynamic_prop_id,
        );
    }
    for (z_idx, &zone_imp) in zone_impulses.iter().enumerate() {
        if zone_imp > 0.0 {
            let detached = apply_zone_impact_damage_for_mass_with_cooldown(
                ALL_ZONES[z_idx],
                zone_imp,
                safe_mass,
                damage,
                Some(panel_loosen_cooldown_s),
            );
            spawn_detached_panels(
                detached,
                *linear_vel,
                *angular_vel,
                dynamic_props,
                next_dynamic_prop_id,
            );
        }
    }

    // Phase 2b: Coupled simultaneous breakable-prop solver.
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
        r_d: DVec3,
        normal_d: DVec3,
        restitution: f32,
        k_eff: f32,
        jn_acc: f32,
    }
    let v_pre_break = *linear_vel;
    let w_pre_break = *angular_vel;
    let v_pre_break_d = v_pre_break.as_dvec3();
    let w_pre_break_d = w_pre_break.as_dvec3();
    let mut prop_states: Vec<PropSolveState> = Vec::new();
    let mut break_work: Vec<BreakContactWork> = Vec::new();

    for (idx, c) in contacts.iter().enumerate() {
        let normal = c.normal_d.as_vec3();
        let r = c.r_d.as_vec3();
        if let CollisionObjectKind::BreakableProp {
            prop_id,
            mass_kg: prop_mass,
            very_soft,
        } = c.hit.object_kind
        {
            report.active_contacts += 1;
            let n_d = c.normal_d;
            let v_n_d = (v_pre_break_d + w_pre_break_d.cross(c.r_d)).dot(n_d);
            let v_n = v_n_d as f32;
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
                r_d: c.r_d,
                normal_d: n_d,
                restitution: if v_n_d < -0.05 { 0.08 } else { 0.0 },
                k_eff,
                jn_acc: 0.0,
            });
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
        let m = break_work.len();
        let num_blocks = 2 + prop_states.len();
        let d = 3 * num_blocks;
        let safe_mass_d = f64::from(safe_mass);
        let inv_mass_d = 1.0 / safe_mass_d;
        let sqrt_m = safe_mass_d.sqrt();
        let sqrt_inv_m = inv_mass_d.sqrt();
        let inv_inertia_d = inv_inertia_local.as_dvec3();
        let sqrt_inv_i = DVec3::new(
            inv_inertia_d.x.sqrt(),
            inv_inertia_d.y.sqrt(),
            inv_inertia_d.z.sqrt(),
        );
        let sqrt_i = DVec3::new(
            1.0 / sqrt_inv_i.x,
            1.0 / sqrt_inv_i.y,
            1.0 / sqrt_inv_i.z,
        );
        let ang_scale_d = f64::from(ANGULAR_IMPULSE_SCALE);
        let sqrt_ang = ang_scale_d.sqrt();
        let inv_sqrt_ang = 1.0 / sqrt_ang;
        let v0_d = v_pre_break_d;
        let w0_d = w_pre_break_d;
        let prop_inv_mass_d: Vec<f64> = prop_states
            .iter()
            .map(|ps| 1.0 / f64::from(ps.mass_kg.max(1.0)))
            .collect();

        let normals_d: Vec<DVec3> = break_work.iter().map(|bc| bc.normal_d).collect();
        let levers_d: Vec<DVec3> = break_work.iter().map(|bc| bc.r_d).collect();

        let mut u_w0 = vec![0.0_f64; d];
        let v_w0 = v0_d * sqrt_m;
        u_w0[0] = v_w0.x;
        u_w0[1] = v_w0.y;
        u_w0[2] = v_w0.z;
        let w_w0 = ((rot_d_conj * w0_d) * sqrt_i) * inv_sqrt_ang;
        u_w0[3] = w_w0.x;
        u_w0[4] = w_w0.y;
        u_w0[5] = w_w0.z;

        let eps_f32 = f64::from(f32::EPSILON);
        let mut axis_scales: Vec<[f64; 3]> = Vec::with_capacity(num_blocks);
        axis_scales.push([1.0, 1.0, 1.0]);
        axis_scales.push([
            sqrt_i.x * inv_sqrt_ang,
            sqrt_i.y * inv_sqrt_ang,
            sqrt_i.z * inv_sqrt_ang,
        ]);
        for _ in 0..prop_states.len() {
            axis_scales.push([1.0, 1.0, 1.0]);
        }

        let mut b_cols: Vec<Vec<f64>> = Vec::with_capacity(m);
        let mut block_deltas: Vec<Vec<f64>> = Vec::with_capacity(m);
        for (i, bc) in break_work.iter().enumerate() {
            let mut col = vec![0.0_f64; d];
            let mut bdelta = vec![0.0_f64; num_blocks];
            let n = normals_d[i];
            let r = levers_d[i];
            let n_len = n.length();
            let r_len = r.length();
            let n_w = n * sqrt_inv_m;
            col[0] = n_w.x;
            col[1] = n_w.y;
            col[2] = n_w.z;
            bdelta[0] = n_len * eps_f32 * sqrt_inv_m;

            let rxn_local = rot_d_conj * r.cross(n);
            let a_w = (rxn_local * sqrt_inv_i) * sqrt_ang;
            col[3] = a_w.x;
            col[4] = a_w.y;
            col[5] = a_w.z;
            bdelta[1] = r_len * n_len * eps_f32;

            let sqrt_inv_pm = prop_inv_mass_d[bc.prop_slot].sqrt();
            let p_w = -n * sqrt_inv_pm;
            let base = 6 + 3 * bc.prop_slot;
            col[base] = p_w.x;
            col[base + 1] = p_w.y;
            col[base + 2] = p_w.z;
            bdelta[2 + bc.prop_slot] = n_len * eps_f32 * sqrt_inv_pm;

            b_cols.push(col);
            block_deltas.push(bdelta);
        }
        let block_unc = BlockUncertainty {
            axis_scales,
            deltas: block_deltas,
        };

        let restitutions: Vec<f64> = break_work
            .iter()
            .map(|bc| f64::from(bc.restitution))
            .collect();
        let j_final = solve_poisson_breakable_impulses(
            &b_cols,
            &block_unc,
            d,
            &u_w0,
            &restitutions,
        );

        let mut sum_imp_d = DVec3::ZERO;
        let mut sum_ang_d = DVec3::ZERO;
        let mut prop_dv_d = vec![DVec3::ZERO; prop_states.len()];
        for (i, bc) in break_work.iter_mut().enumerate() {
            let j_n = j_final[i].max(0.0);
            bc.jn_acc = j_n as f32;
            if j_n > 0.0 {
                let imp = normals_d[i] * j_n;
                sum_imp_d += imp;
                sum_ang_d += levers_d[i].cross(imp);
                prop_dv_d[bc.prop_slot] -= imp * prop_inv_mass_d[bc.prop_slot];
            }
        }
        *linear_vel = (v0_d + sum_imp_d * inv_mass_d).as_vec3();
        let dw_d = world_inv_inertia_mul_d(rot_d, inv_inertia_d, sum_ang_d) * ang_scale_d;
        *angular_vel = (w0_d + dw_d).as_vec3();
        for (ps, dv) in prop_states.iter_mut().zip(prop_dv_d.iter()) {
            ps.vel = dv.as_vec3();
        }
    }

    // Exact `RBR!0x004f4dd3..0x004f4e87` (`A2-O4-6`): route `BreakableProp` impacts on
    // `.sgc`-equipped cars (`chassis_hull.is_some()`) through the 64-zone damage graph identically
    // to hard contacts, reserving the 10-zone fallback strictly for non-hull contacts.
    let mut break_retail_graph_events: Vec<(u8, u8, f32)> = Vec::new();
    let mut break_zone_impulses = [0.0f32; 10];
    for bc in &break_work {
        let j_n = bc.jn_acc;
        if j_n > 0.0 {
            let c = &contacts[bc.idx];
            emit_impact_event(c, j_n, &mut report.impact_events);
            let ev = report.impact_events.last().copied();
            prop_states[bc.prop_slot].total_jn += j_n;
            report.total_impulse_ns += j_n;
            let zone = c.zone;
            // `A2-O2-2`: same unconditional retail 64-zone routing for breakable-prop impacts.
            if let Some(ev) = ev
                && chassis_hull.is_some()
            {
                break_retail_graph_events.push((ev.damage_zone_id, ev.deform_zone_id, j_n));
            } else {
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
            }
            match zone {
                DamageZone::FrontLeft => report.wheel_corner_impulses_ns[0] += j_n,
                DamageZone::FrontRight => report.wheel_corner_impulses_ns[1] += j_n,
                DamageZone::RearLeft => report.wheel_corner_impulses_ns[2] += j_n,
                DamageZone::RearRight => report.wheel_corner_impulses_ns[3] += j_n,
                _ => {}
            }
        }
    }
    for (dmg_z, def_z, imp) in break_retail_graph_events {
        let res = crate::damage_graph::apply_impact_64zone(damage, dmg_z, def_z, imp, safe_mass);
        spawn_detached_panels(
            res.newly_detached,
            *linear_vel,
            *angular_vel,
            dynamic_props,
            next_dynamic_prop_id,
        );
    }
    for (z_idx, &zone_imp) in break_zone_impulses.iter().enumerate() {
        if zone_imp > 0.0 {
            let detached = apply_zone_impact_damage_for_mass_with_cooldown(
                ALL_ZONES[z_idx],
                zone_imp,
                safe_mass,
                damage,
                Some(panel_loosen_cooldown_s),
            );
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
                let source_prop_id = if let Some(oid) = spec_opt.and_then(|s| s.lbs_object_id) {
                    let key = crate::collision::lbs_prop_key(oid);
                    knocked_props.insert(key);
                    Some(key)
                } else {
                    Some(prop_id)
                };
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
                let (inv_inertia_diag, sleep_delay_s, linear_sleep_vel, angular_sleep_vel) =
                    if let Some(spec) = spec_opt {
                        (
                            spec.inv_inertia_diag,
                            spec.sleep_delay_s,
                            spec.linear_sleep_vel,
                            spec.angular_sleep_vel,
                        )
                    } else {
                        (
                            crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
                            crate::collision::BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
                            crate::collision::BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
                            crate::collision::BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
                        )
                    };
                let spin_scale = Vec3::new(
                    inv_inertia_diag.x.cbrt(),
                    inv_inertia_diag.y.cbrt(),
                    inv_inertia_diag.z.cbrt(),
                )
                .clamp(Vec3::splat(0.35), Vec3::splat(2.5));
                let prop_ang = prop_ang * spin_scale;
                push_dynamic_prop(
                    dynamic_props,
                    DynamicPropBody {
                        id,
                        kind,
                        source_prop_id,
                        initial_pos_phys: pos_phys,
                        initial_rot_phys: rot_phys,
                        pos_phys,
                        rot_phys,
                        vel_phys: prop_vel,
                        ang_vel_phys: prop_ang,
                        half_extents,
                        color_rgb,
                        age_s: 0.0,
                        settled: false,
                        inv_inertia_diag,
                        sleep_delay_s,
                        linear_sleep_vel,
                        angular_sleep_vel,
                        low_vel_elapsed_s: 0.0,
                    },
                );
            }
        } else if ps.max_pen > 0.005 && hard_pushes.len() < 8 {
            hard_pushes.push(ps.max_pen_normal * (ps.max_pen - 0.005));
        }
    }
}

#[inline]
fn dot_f64(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

/// Applies the `f64` world-space inverse inertia tensor `R * diag(inv_inertia_local) * R^T` to `v`.
#[inline]
fn world_inv_inertia_mul_d(rot: DQuat, inv_inertia_local: DVec3, v: DVec3) -> DVec3 {
    let local = rot.conjugate() * v;
    rot * (local * inv_inertia_local)
}

/// High-relative-accuracy one-sided Jacobi thin SVD of a `d x m` column-major matrix `b_cols`
/// (`m <= 24`), orthogonalizing columns directly without ever forming `B^T B`.
/// Returns `(sigmas, u_cols, v_cols)` where `B ≈ sum_k sigmas[k] * u_cols[k] * v_cols[k]^T`.
fn one_sided_jacobi_svd(b_cols: &[Vec<f64>], d: usize) -> (Vec<f64>, Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let m = b_cols.len();
    let mut w: Vec<Vec<f64>> = b_cols.to_vec();
    let mut v: Vec<Vec<f64>> = (0..m)
        .map(|col| {
            let mut e = vec![0.0_f64; m];
            e[col] = 1.0;
            e
        })
        .collect();

    if m > 1 {
        for _ in 0..64 {
            let mut converged = true;
            for p in 0..m {
                for q in (p + 1)..m {
                    let alpha = dot_f64(&w[p], &w[p]);
                    let beta = dot_f64(&w[q], &w[q]);
                    let ab = (alpha * beta).sqrt();
                    if ab <= 1e-300 {
                        continue;
                    }
                    let gamma = dot_f64(&w[p], &w[q]);
                    if gamma.abs() <= 1e-15 * ab {
                        continue;
                    }
                    converged = false;
                    let zeta = (beta - alpha) / (2.0 * gamma);
                    let t = if zeta >= 0.0 {
                        1.0 / (zeta + zeta.hypot(1.0))
                    } else {
                        -1.0 / (-zeta + zeta.hypot(1.0))
                    };
                    let c = 1.0 / (1.0 + t * t).sqrt();
                    let s = t * c;
                    let (left_w, right_w) = w.split_at_mut(q);
                    let wp = &mut left_w[p];
                    let wq = &mut right_w[0];
                    for r in 0..d {
                        let a = wp[r];
                        let b = wq[r];
                        wp[r] = c * a - s * b;
                        wq[r] = s * a + c * b;
                    }
                    let (left_v, right_v) = v.split_at_mut(q);
                    let vp = &mut left_v[p];
                    let vq = &mut right_v[0];
                    for r in 0..m {
                        let a = vp[r];
                        let b = vq[r];
                        vp[r] = c * a - s * b;
                        vq[r] = s * a + c * b;
                    }
                }
            }
            if converged {
                break;
            }
        }
    }

    let mut sigmas = Vec::with_capacity(m);
    let mut u_cols = Vec::with_capacity(m);
    for col in w {
        let sigma = dot_f64(&col, &col).sqrt();
        sigmas.push(sigma);
        if sigma > 1e-300 {
            u_cols.push(col.into_iter().map(|x| x / sigma).collect());
        } else {
            u_cols.push(vec![0.0_f64; d]);
        }
    }
    (sigmas, u_cols, v)
}

/// Error-free Knuth `TwoSum`: returns `(s, e)` with `s + e == a + b` exactly.
#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let bb = s - a;
    let e = (a - (s - bb)) + (b - bb);
    (s, e)
}

/// Error-free Dekker/Veltkamp `TwoProd` via hardware FMA: `p + e == a * b` exactly.
#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    let e = a.mul_add(b, -p);
    (p, e)
}

/// Accumulates `(x_hi, x_lo)` into a double-double `(acc_hi, acc_lo)` (~106-bit precision).
#[inline]
fn dd_acc(acc_hi: &mut f64, acc_lo: &mut f64, x_hi: f64, x_lo: f64) {
    let (s, e) = two_sum(*acc_hi, x_hi);
    let (hi, lo) = two_sum(s, *acc_lo + e + x_lo);
    *acc_hi = hi;
    *acc_lo = lo;
}

/// Full 106-bit IEEE double-double addition (`a + b`).
#[inline]
fn dd_add(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (s1, s2) = two_sum(a.0, b.0);
    let (t1, t2) = two_sum(a.1, b.1);
    let (s1, s2) = two_sum(s1, s2 + t1);
    two_sum(s1, s2 + t2)
}

/// Full 106-bit IEEE double-double subtraction (`a - b`).
#[inline]
fn dd_sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    dd_add(a, (-b.0, -b.1))
}

/// Full 106-bit IEEE double-double multiplication (`a * b`).
#[inline]
fn dd_mul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (p, e) = two_prod(a.0, b.0);
    two_sum(p, e + a.0 * b.1 + a.1 * b.0)
}

/// Full 106-bit IEEE double-double division (`a / b`).
#[inline]
fn dd_div(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let q1 = a.0 / b.0;
    let r1 = dd_sub(a, dd_mul((q1, 0.0), b));
    let q2 = r1.0 / b.0;
    let r2 = dd_sub(r1, dd_mul((q2, 0.0), b));
    let q3 = r2.0 / b.0;
    let (s, e) = two_sum(q1, q2);
    two_sum(s, e + q3)
}

/// Full 106-bit IEEE double-double square root (`sqrt(a)`).
#[inline]
fn dd_sqrt(a: (f64, f64)) -> (f64, f64) {
    if a.0 <= 0.0 {
        return (0.0, 0.0);
    }
    let x = a.0.sqrt();
    let r1 = dd_sub(a, two_prod(x, x));
    let y = two_sum(x, r1.0 / (2.0 * x));
    let r2 = dd_sub(a, dd_mul(y, y));
    dd_add(y, dd_div(r2, (2.0 * y.0, 2.0 * y.1)))
}

#[inline]
fn dd_dot_pairs(a: &[(f64, f64)], b: &[(f64, f64)]) -> (f64, f64) {
    let mut acc = (0.0_f64, 0.0_f64);
    for (&x, &y) in a.iter().zip(b.iter()) {
        acc = dd_add(acc, dd_mul(x, y));
    }
    acc
}

/// 106-bit double-double one-sided Jacobi thin SVD on double-double input columns, using exact
/// power-of-two pre-scaling to avoid overflow/underflow on extreme-condition or noise-whitened
/// matrices (`kappa` up to `2^40+`).
#[allow(clippy::type_complexity)]
fn one_sided_jacobi_svd_dd_pairs(
    b_cols_dd: &[Vec<(f64, f64)>],
    d: usize,
) -> (Vec<(f64, f64)>, Vec<Vec<(f64, f64)>>, Vec<Vec<(f64, f64)>>) {
    let m = b_cols_dd.len();
    let max_entry = b_cols_dd
        .iter()
        .flat_map(|col| col.iter())
        .map(|&(h, _)| h.abs())
        .fold(0.0_f64, f64::max);
    let mut v: Vec<Vec<(f64, f64)>> = (0..m)
        .map(|col| {
            let mut e = vec![(0.0_f64, 0.0_f64); m];
            e[col] = (1.0, 0.0);
            e
        })
        .collect();
    if max_entry <= 0.0 || !max_entry.is_finite() {
        return (
            vec![(0.0_f64, 0.0_f64); m],
            vec![vec![(0.0_f64, 0.0_f64); d]; m],
            v,
        );
    }
    // Exact power-of-two scaling (`2^shift`) introduces zero rounding error while keeping
    // squared column norms safely away from IEEE-754 overflow and subnormal underflow.
    let exp_unbiased = ((max_entry.to_bits() >> 52) & 0x7ff) as i32 - 1023;
    let shift = (-exp_unbiased).clamp(-900, 900);
    let scale_in = 2.0_f64.powi(shift);
    let scale_out = 2.0_f64.powi(-shift);

    let mut w: Vec<Vec<(f64, f64)>> = b_cols_dd
        .iter()
        .map(|col| {
            col.iter()
                .map(|&(h, l)| (h * scale_in, l * scale_in))
                .collect()
        })
        .collect();

    if m > 1 {
        for _ in 0..80 {
            let mut converged = true;
            for p in 0..m {
                for q in (p + 1)..m {
                    let alpha = dd_dot_pairs(&w[p], &w[p]);
                    let beta = dd_dot_pairs(&w[q], &w[q]);
                    let ab = dd_sqrt(dd_mul(alpha, beta));
                    if ab.0 <= 1e-250 {
                        continue;
                    }
                    let gamma = dd_dot_pairs(&w[p], &w[q]);
                    if gamma.0.abs() <= 1e-30 * ab.0 || gamma.0.abs() <= 1e-290 {
                        continue;
                    }
                    converged = false;
                    let two_gamma = (2.0 * gamma.0, 2.0 * gamma.1);
                    let tau = dd_div(dd_sub(beta, alpha), two_gamma);
                    let t = if tau.0.abs() > 1e150 {
                        dd_div((0.5, 0.0), tau)
                    } else {
                        let abs_tau = if tau.0 < 0.0 {
                            (-tau.0, -tau.1)
                        } else {
                            tau
                        };
                        let denom = dd_add(abs_tau, dd_sqrt(dd_add((1.0, 0.0), dd_mul(tau, tau))));
                        let mag = dd_div((1.0, 0.0), denom);
                        if tau.0 < 0.0 {
                            (-mag.0, -mag.1)
                        } else {
                            mag
                        }
                    };
                    let c = dd_div((1.0, 0.0), dd_sqrt(dd_add((1.0, 0.0), dd_mul(t, t))));
                    let s = dd_mul(t, c);
                    let (left_w, right_w) = w.split_at_mut(q);
                    for (wp, wq) in left_w[p].iter_mut().zip(right_w[0].iter_mut()) {
                        let a = *wp;
                        let b = *wq;
                        *wp = dd_sub(dd_mul(c, a), dd_mul(s, b));
                        *wq = dd_add(dd_mul(s, a), dd_mul(c, b));
                    }
                    let (left_v, right_v) = v.split_at_mut(q);
                    for (vp, vq) in left_v[p].iter_mut().zip(right_v[0].iter_mut()) {
                        let a = *vp;
                        let b = *vq;
                        *vp = dd_sub(dd_mul(c, a), dd_mul(s, b));
                        *vq = dd_add(dd_mul(s, a), dd_mul(c, b));
                    }
                }
            }
            if converged {
                break;
            }
        }
    }

    let mut sigmas = Vec::with_capacity(m);
    let mut u_cols = Vec::with_capacity(m);
    for col in w {
        let sigma_scaled = dd_sqrt(dd_dot_pairs(&col, &col));
        sigmas.push((sigma_scaled.0 * scale_out, sigma_scaled.1 * scale_out));
        if sigma_scaled.0 > 1e-300 {
            u_cols.push(col.into_iter().map(|x| dd_div(x, sigma_scaled)).collect());
        } else {
            u_cols.push(vec![(0.0_f64, 0.0_f64); d]);
        }
    }
    (sigmas, u_cols, v)
}

/// Compensated (`Dot2`, ~106-bit mantissa) dot product of two `f64` slices.
#[inline]
fn dd_dot_f64(a: &[f64], b: &[f64]) -> f64 {
    let mut hi = 0.0_f64;
    let mut lo = 0.0_f64;
    for (&x, &y) in a.iter().zip(b.iter()) {
        let (p, e) = two_prod(x, y);
        dd_acc(&mut hi, &mut lo, p, e);
    }
    hi + lo
}

/// Compensated dot product of an `f64` column `a` against a double-double vector `(b_hi, b_lo)`.
#[inline]
fn dd_dot_vec_dd(a: &[f64], b_hi: &[f64], b_lo: &[f64]) -> f64 {
    let mut hi = 0.0_f64;
    let mut lo = 0.0_f64;
    for (&x, (&yh, &yl)) in a.iter().zip(b_hi.iter().zip(b_lo.iter())) {
        let (p, e) = two_prod(x, yh);
        dd_acc(&mut hi, &mut lo, p, e + x * yl);
    }
    hi + lo
}

/// Compensated matrix-vector product `y = B x` returning `(y_hi, y_lo)` in ~106-bit precision.
fn dd_matvec(b_cols: &[Vec<f64>], d: usize, x: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut y_hi = vec![0.0_f64; d];
    let mut y_lo = vec![0.0_f64; d];
    for (col, &xi) in b_cols.iter().zip(x.iter()) {
        if xi != 0.0 {
            for ((yh, yl), &c) in y_hi.iter_mut().zip(y_lo.iter_mut()).zip(col.iter()) {
                let (p, e) = two_prod(c, xi);
                dd_acc(yh, yl, p, e);
            }
        }
    }
    (y_hi, y_lo)
}

/// Compensated residual `r = u + B x` returning `(r_hi, r_lo)` in ~106-bit precision.
fn dd_residual_vec(b_cols: &[Vec<f64>], d: usize, u: &[f64], x: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut r_hi = u.to_vec();
    let mut r_lo = vec![0.0_f64; d];
    for (col, &xi) in b_cols.iter().zip(x.iter()) {
        if xi != 0.0 {
            for ((rh, rl), &c) in r_hi.iter_mut().zip(r_lo.iter_mut()).zip(col.iter()) {
                let (p, e) = two_prod(c, xi);
                dd_acc(rh, rl, p, e);
            }
        }
    }
    (r_hi, r_lo)
}

/// Compensated residual `r = u + B (x_hi + x_lo)` returning `(r_hi, r_lo)` in ~106-bit precision.
fn dd_residual_vec_dd(
    b_cols: &[Vec<f64>],
    d: usize,
    u: &[f64],
    x_hi: &[f64],
    x_lo: &[f64],
) -> (Vec<f64>, Vec<f64>) {
    let mut r_hi = u.to_vec();
    let mut r_lo = vec![0.0_f64; d];
    for (col, (&xh, &xl)) in b_cols.iter().zip(x_hi.iter().zip(x_lo.iter())) {
        if xh != 0.0 || xl != 0.0 {
            for ((rh, rl), &c) in r_hi.iter_mut().zip(r_lo.iter_mut()).zip(col.iter()) {
                let (p, e) = two_prod(c, xh);
                dd_acc(rh, rl, p, e + c * xl);
            }
        }
    }
    (r_hi, r_lo)
}

/// `O(3)`-rotation-invariant and eigenspace-basis-invariant 3D vector-block geometric uncertainty.
struct BlockUncertainty {
    /// Per-block axis unweighting `[s_x, s_y, s_z]` applied to rows `3*b..3*b+3` before computing
    /// the rotation-invariant Euclidean block norm (`[1,1,1]` for linear blocks, `[sqrt(I/ang)]`
    /// for body-frame angular torque).
    axis_scales: Vec<[f64; 3]>,
    /// `deltas[col][block]`: isotropic Euclidean `f32` uncertainty bound of contact `col` in block `block`.
    deltas: Vec<Vec<f64>>,
}

/// Converts per-block unweighted physical uncertainties into a single column Euclidean uncertainty
/// bound `delta_B[col]` in `B`'s own Delassus metric (`||Delta b_col||_2 <= delta_B[col]`).
fn column_delassus_deltas(unc: &BlockUncertainty, m: usize, d: usize) -> Vec<f64> {
    let mut delta_b = vec![0.0_f64; m];
    for (i, dcol) in unc.deltas.iter().enumerate().take(m) {
        let mut sum_sq = 0.0_f64;
        for (blk, scale) in unc.axis_scales.iter().enumerate() {
            if 3 * blk + 3 > d || blk >= dcol.len() {
                break;
            }
            let inv_min_scale = scale
                .iter()
                .copied()
                .filter(|s| s.is_finite() && s.abs() > 1e-300)
                .map(|s| 1.0 / s.abs())
                .fold(0.0_f64, f64::max);
            let db = dcol[blk] * inv_min_scale;
            sum_sq += db * db;
        }
        delta_b[i] = sum_sq.sqrt();
    }
    delta_b
}

/// Exact noise-whitened certified operator `U_+` obtained from the 106-bit generalized SVD of
/// `(B, D_B)`, i.e. 106-bit SVD of `B * D_B^{-1}`.
struct CertifiedOperator {
    /// Orthonormal left singular basis `U_+` (`cert_rank` vectors of length `d`) in 106-bit DD.
    u_cert_dd: Vec<Vec<(f64, f64)>>,
    /// Exact algebraic largest singular value `sigma_max(B)`.
    sigma_max_b: f64,
    /// `true` iff at least one algebraic nonzero mode of raw `B` fell at or below `BLOCK_TAU`.
    dropped_nonzero: bool,
}

/// Computes the exact noise-whitened certified left subspace `U_+` via the 106-bit SVD of
/// `B * D_B^{-1}`, directly diagonalizing the signal-to-noise Rayleigh quotient
/// `||B v||_2 / ||D_B v||_2` without any singular-value clustering threshold.
///
/// A mode `(s_tilde, u_tilde)` is certified iff `s_tilde > BLOCK_TAU` (`5.0`) and its physical
/// sensitivity satisfies `||B^T u_tilde||_2 > 1e-13 * sigma_max(B)`. The certified rank and output
/// subspace `span(U_+)` are strictly invariant under 3D orthogonal rotations `O(3)` and all `m!`
/// contact permutations, including arbitrarily close or exact repeated weak modes down to `2^-40`.
fn certify_operator_whitened(
    b_cols: &[Vec<f64>],
    unc: &BlockUncertainty,
    d: usize,
) -> CertifiedOperator {
    const BLOCK_TAU: f64 = 5.0;
    let m = b_cols.len();
    if m == 0 || d == 0 {
        return CertifiedOperator {
            u_cert_dd: Vec::new(),
            sigma_max_b: 0.0,
            dropped_nonzero: false,
        };
    }
    let b_dd: Vec<Vec<(f64, f64)>> = b_cols
        .iter()
        .map(|col| col.iter().map(|&x| (x, 0.0)).collect())
        .collect();
    let (s_raw_dd, u_raw_dd, _) = one_sided_jacobi_svd_dd_pairs(&b_dd, d);
    let sigma_max_b = s_raw_dd.iter().map(|s| s.0).fold(0.0_f64, f64::max);
    if sigma_max_b <= 1e-300 {
        return CertifiedOperator {
            u_cert_dd: Vec::new(),
            sigma_max_b: 0.0,
            dropped_nonzero: false,
        };
    }
    let alg_tol = 1e-13 * sigma_max_b;
    let raw_nonzero_rank = s_raw_dd.iter().filter(|s| s.0 > alg_tol).count();
    if raw_nonzero_rank == 0 {
        return CertifiedOperator {
            u_cert_dd: Vec::new(),
            sigma_max_b,
            dropped_nonzero: false,
        };
    }

    let delta_b = column_delassus_deltas(unc, m, d);
    let mut exact_cols: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut noisy_cols: Vec<(Vec<(f64, f64)>, f64)> = Vec::new();
    for (col_f64, (col_dd, &db)) in b_cols.iter().zip(b_dd.iter().zip(delta_b.iter())) {
        let col_norm = dot_f64(col_f64, col_f64).sqrt();
        if col_norm <= 1e-300 {
            continue;
        }
        if db <= 1e-300 {
            exact_cols.push(col_dd.clone());
        } else {
            noisy_cols.push((col_dd.clone(), db));
        }
    }

    if noisy_cols.is_empty() {
        let u_cert_dd: Vec<Vec<(f64, f64)>> = s_raw_dd
            .iter()
            .zip(u_raw_dd)
            .filter_map(|(s, u)| (s.0 > alg_tol).then_some(u))
            .collect();
        return CertifiedOperator {
            u_cert_dd,
            sigma_max_b,
            dropped_nonzero: false,
        };
    }

    let mut u_cert_dd: Vec<Vec<(f64, f64)>> = Vec::with_capacity(raw_nonzero_rank);
    if !exact_cols.is_empty() {
        let (s_ex, u_ex, _) = one_sided_jacobi_svd_dd_pairs(&exact_cols, d);
        for (s, u) in s_ex.iter().zip(u_ex) {
            if s.0 > alg_tol {
                u_cert_dd.push(u);
            }
        }
    }

    let mut whitened_cols: Vec<Vec<(f64, f64)>> = Vec::with_capacity(noisy_cols.len());
    for (mut col_dd, db) in noisy_cols {
        if !u_cert_dd.is_empty() {
            for _ in 0..2 {
                for q in &u_cert_dd {
                    let proj = dd_dot_pairs(q, &col_dd);
                    for (c_i, &q_i) in col_dd.iter_mut().zip(q.iter()) {
                        *c_i = dd_sub(*c_i, dd_mul(proj, q_i));
                    }
                }
            }
        }
        let inv_db = (db, 0.0);
        let w_col: Vec<(f64, f64)> = col_dd.into_iter().map(|x| dd_div(x, inv_db)).collect();
        whitened_cols.push(w_col);
    }

    let (s_tilde, u_tilde, _) = one_sided_jacobi_svd_dd_pairs(&whitened_cols, d);
    for (st, mut ut) in s_tilde.iter().zip(u_tilde) {
        if st.0 > BLOCK_TAU {
            let mut phys_norm_sq = (0.0_f64, 0.0_f64);
            for col in &b_dd {
                let dp = dd_dot_pairs(&ut, col);
                phys_norm_sq = dd_add(phys_norm_sq, dd_mul(dp, dp));
            }
            if dd_sqrt(phys_norm_sq).0 > alg_tol {
                if !u_cert_dd.is_empty() {
                    for _ in 0..2 {
                        for q in &u_cert_dd {
                            let proj = dd_dot_pairs(q, &ut);
                            for (u_i, &q_i) in ut.iter_mut().zip(q.iter()) {
                                *u_i = dd_sub(*u_i, dd_mul(proj, q_i));
                            }
                        }
                    }
                    let nrm = dd_sqrt(dd_dot_pairs(&ut, &ut));
                    if nrm.0 <= 1e-12 {
                        continue;
                    }
                    for u_i in &mut ut {
                        *u_i = dd_div(*u_i, nrm);
                    }
                }
                u_cert_dd.push(ut);
            }
        }
    }

    let dropped_nonzero = u_cert_dd.len() < raw_nonzero_rank;
    CertifiedOperator {
        u_cert_dd,
        sigma_max_b,
        dropped_nonzero,
    }
}

/// Projects `B` into orthonormal 106-bit certified coordinates `B_proj = U_+^T B`.
fn project_columns_dd(
    b_cols: &[Vec<f64>],
    u_cert_dd: &[Vec<(f64, f64)>],
) -> Vec<Vec<(f64, f64)>> {
    let r_dim = u_cert_dd.len();
    b_cols
        .iter()
        .map(|col| {
            let col_dd: Vec<(f64, f64)> = col.iter().map(|&x| (x, 0.0)).collect();
            let mut proj = Vec::with_capacity(r_dim);
            for u_r in u_cert_dd {
                proj.push(dd_dot_pairs(u_r, &col_dd));
            }
            proj
        })
        .collect()
}

/// Projects velocity `u_w` into orthonormal 106-bit certified coordinates `u_proj = U_+^T u_w`.
fn project_vec_dd(u_w: &[f64], u_cert_dd: &[Vec<(f64, f64)>]) -> Vec<(f64, f64)> {
    let u_dd: Vec<(f64, f64)> = u_w.iter().map(|&x| (x, 0.0)).collect();
    u_cert_dd
        .iter()
        .map(|u_r| dd_dot_pairs(u_r, &u_dd))
        .collect()
}

/// Solves `min ||u_w_dd + B_dd x||_2` for minimum-Euclidean-norm `x` in 106-bit precision.
fn solve_ls_min_norm_dd_pairs(
    b_cols_dd: &[Vec<(f64, f64)>],
    d: usize,
    u_w_dd: &[(f64, f64)],
) -> Option<(Vec<f64>, Vec<f64>)> {
    let m = b_cols_dd.len();
    let (s_dd, u_dd, v_dd) = one_sided_jacobi_svd_dd_pairs(b_cols_dd, d);
    let smax_dd = s_dd.iter().map(|s| s.0).fold(0.0_f64, f64::max);
    if smax_dd <= 1e-300 {
        return None;
    }
    let mut x_dd = vec![(0.0_f64, 0.0_f64); m];
    for k in 0..m {
        if s_dd[k].0 > 1e-13 * smax_dd {
            let dot_u = dd_dot_pairs(&u_dd[k], u_w_dd);
            let coeff = dd_div((-dot_u.0, -dot_u.1), s_dd[k]);
            for (xi, &vr) in x_dd.iter_mut().zip(v_dd[k].iter()) {
                *xi = dd_add(*xi, dd_mul(coeff, vr));
            }
        }
    }
    Some((
        x_dd.iter().map(|p| p.0).collect(),
        x_dd.iter().map(|p| p.1).collect(),
    ))
}

/// Computes the exact minimum-L2-norm least-squares solution `(x_hi, x_lo) = B_cert^+ (-u_w)` in
/// double-double (~106-bit) precision via unsquared one-sided Jacobi SVD, upgrading automatically
/// to 106-bit `one_sided_jacobi_svd_dd` on ill-conditioned (`kappa > 1e4`), inconsistent
/// overdetermined (`r != 0`), or noise-whitened mode-dropped faces.
fn solve_ls_min_norm_b_dd(
    b_cols: &[Vec<f64>],
    unc: Option<&BlockUncertainty>,
    d: usize,
    u_w: &[f64],
) -> (Vec<f64>, Vec<f64>) {
    let m = b_cols.len();
    if let Some(unc) = unc {
        let cert = certify_operator_whitened(b_cols, unc, d);
        if cert.u_cert_dd.is_empty() {
            return (vec![0.0_f64; m], vec![0.0_f64; m]);
        }
        if cert.dropped_nonzero {
            let b_proj_dd = project_columns_dd(b_cols, &cert.u_cert_dd);
            let u_proj_dd = project_vec_dd(u_w, &cert.u_cert_dd);
            return solve_ls_min_norm_dd_pairs(&b_proj_dd, cert.u_cert_dd.len(), &u_proj_dd)
                .unwrap_or_else(|| (vec![0.0_f64; m], vec![0.0_f64; m]));
        }
    }

    let (sigmas, u_cols, v_cols) = one_sided_jacobi_svd(b_cols, d);
    let sigma_max = sigmas.iter().copied().fold(0.0_f64, f64::max);
    if sigma_max <= 1e-300 {
        return (vec![0.0_f64; m], vec![0.0_f64; m]);
    }
    let kept: Vec<usize> = (0..m)
        .filter(|&k| sigmas[k] > 1e-13 * sigma_max)
        .collect();
    if kept.is_empty() {
        return (vec![0.0_f64; m], vec![0.0_f64; m]);
    }
    let solve_dd_direct = || -> Option<(Vec<f64>, Vec<f64>)> {
        let b_dd: Vec<Vec<(f64, f64)>> = b_cols
            .iter()
            .map(|col| col.iter().map(|&x| (x, 0.0)).collect())
            .collect();
        let uw_dd: Vec<(f64, f64)> = u_w.iter().map(|&x| (x, 0.0)).collect();
        solve_ls_min_norm_dd_pairs(&b_dd, d, &uw_dd)
    };

    let sigma_min_kept = kept
        .iter()
        .map(|&k| sigmas[k])
        .fold(f64::INFINITY, f64::min);
    if sigma_min_kept < 1e-4 * sigma_max
        && let Some(res) = solve_dd_direct()
    {
        return res;
    }

    let mut x_hi = vec![0.0_f64; m];
    let mut x_lo = vec![0.0_f64; m];
    for &k in &kept {
        let coeff = -dd_dot_f64(&u_cols[k], u_w) / sigmas[k];
        for ((xh, xl), &vr) in x_hi.iter_mut().zip(x_lo.iter_mut()).zip(v_cols[k].iter()) {
            let (p, e) = two_prod(coeff, vr);
            dd_acc(xh, xl, p, e);
        }
    }
    let u_norm_sq = dot_f64(u_w, u_w);
    let mut final_res = 0.0_f64;
    for _ in 0..2 {
        let (r_hi, r_lo) = dd_residual_vec_dd(b_cols, d, u_w, &x_hi, &x_lo);
        let res_before: f64 = r_hi
            .iter()
            .zip(r_lo.iter())
            .map(|(h, l)| {
                let s = h + l;
                s * s
            })
            .sum();
        final_res = res_before;
        if res_before <= 1e-300 {
            break;
        }
        let mut cand_hi = x_hi.clone();
        let mut cand_lo = x_lo.clone();
        for &k in &kept {
            let coeff = -dd_dot_vec_dd(&u_cols[k], &r_hi, &r_lo) / sigmas[k];
            for ((xh, xl), &vr) in cand_hi
                .iter_mut()
                .zip(cand_lo.iter_mut())
                .zip(v_cols[k].iter())
            {
                let (p, e) = two_prod(coeff, vr);
                dd_acc(xh, xl, p, e);
            }
        }
        let (r2_hi, r2_lo) = dd_residual_vec_dd(b_cols, d, u_w, &cand_hi, &cand_lo);
        let res_after: f64 = r2_hi
            .iter()
            .zip(r2_lo.iter())
            .map(|(h, l)| {
                let s = h + l;
                s * s
            })
            .sum();
        if res_after < res_before {
            x_hi = cand_hi;
            x_lo = cand_lo;
            final_res = res_after;
        } else {
            break;
        }
    }
    // Inconsistent overdetermined face (`r != 0`): upgrade to 106-bit SVD so `f64`
    // `u_cols` orthogonality drift never pollutes `B^T r` against an orthogonal residual.
    if final_res > 1e-24 * u_norm_sq.max(1e-30)
        && let Some(res) = solve_dd_direct()
    {
        return res;
    }
    (x_hi, x_lo)
}

/// Exact `f64` NNLS / PSD LCP solver for `min_{j >= 0} 0.5 ||u_w + B j||_2^2` over small manifolds
/// (`m <= 24`). Enforces:
/// 1. Exact raw-operator non-approaching guard (`B^T u_w >= 0 => j = 0`), preventing positive work
///    on all-separating manifolds.
/// 2. Single consistent certified operator across full manifold, active faces, and KKT checks:
///    exact `(B, u_w)` when no nonzero mode is dropped, or exact 106-bit projected `(B_eff, u_eff)`
///    in noise-whitened `U_+` coordinates when a `f32`-noise mode is dropped.
/// 3. Double-double (`Dot2`) residual & gradient evaluation so large cancelling impulses on a
///    shared axis never inflate `g_tol` to mask a certified micro-wedge.
fn solve_nnls_b(
    b_cols: &[Vec<f64>],
    unc: Option<&BlockUncertainty>,
    d: usize,
    u_w: &[f64],
) -> Vec<f64> {
    let m = b_cols.len();
    if m == 0 {
        return Vec::new();
    }
    // Raw non-approaching passivity guard: when every physical contact is separating or tangent,
    // any nonzero `j >= 0` strictly increases kinetic energy under raw `B`.
    if b_cols.iter().all(|col| dd_dot_f64(col, u_w) >= 0.0) {
        return vec![0.0_f64; m];
    }

    // Use the exact raw `(b_cols, u_w)` whenever no nonzero mode was dropped (preserving full
    // exact precision on underdetermined `m > d` manifolds and micro-wedges); when a nonzero
    // `f32`-noise mode WAS dropped, project BOTH `B` and `u_w` consistently into 106-bit
    // orthonormal `U_+` coordinates so full-manifold gradients and active-face solves share the
    // identical certified operator.
    let (b_eff_owned, u_eff, d_eff): (Option<Vec<Vec<f64>>>, Vec<f64>, usize) =
        if let Some(unc) = unc {
            let cert = certify_operator_whitened(b_cols, unc, d);
            if cert.u_cert_dd.is_empty() {
                return vec![0.0_f64; m];
            }
            if cert.dropped_nonzero {
                let r_dim = cert.u_cert_dd.len();
                let b_proj_dd = project_columns_dd(b_cols, &cert.u_cert_dd);
                let u_proj_dd = project_vec_dd(u_w, &cert.u_cert_dd);
                let b_proj: Vec<Vec<f64>> = b_proj_dd
                    .into_iter()
                    .map(|col| col.into_iter().map(|(h, l)| h + l).collect())
                    .collect();
                let u_proj: Vec<f64> = u_proj_dd.into_iter().map(|(h, l)| h + l).collect();
                (Some(b_proj), u_proj, r_dim)
            } else {
                (None, u_w.to_vec(), d)
            }
        } else {
            (None, u_w.to_vec(), d)
        };
    let b_eff: &[Vec<f64>] = b_eff_owned.as_deref().unwrap_or(b_cols);
    let b_eff_frob_sq: f64 = b_eff.iter().map(|col| dot_f64(col, col)).sum();
    if b_eff_frob_sq <= 1e-300 {
        return vec![0.0_f64; m];
    }

    let b0: Vec<f64> = b_eff.iter().map(|col| dd_dot_f64(col, &u_eff)).collect();
    let b_scale = b0
        .iter()
        .map(|v| v.abs())
        .fold(0.0_f64, f64::max)
        .max(1e-12);
    let col_sq_max = b_eff
        .iter()
        .map(|col| dot_f64(col, col))
        .fold(0.0_f64, f64::max)
        .max(1e-300);
    let j_scale_base = b_scale / col_sq_max;

    let mut j_hi = vec![0.0_f64; m];
    let mut j_lo = vec![0.0_f64; m];
    let mut free = vec![false; m];
    let mut r_hi = vec![0.0_f64; d_eff];
    let mut r_lo = vec![0.0_f64; d_eff];
    let mut abs_r = vec![0.0_f64; d_eff];
    let mut g = vec![0.0_f64; m];
    let mut g_tol = vec![0.0_f64; m];

    let eval_grad = |jh_cur: &[f64],
                     jl_cur: &[f64],
                     r_hi_buf: &mut [f64],
                     r_lo_buf: &mut [f64],
                     abs_r_buf: &mut [f64],
                     g_buf: &mut [f64],
                     g_tol_buf: &mut [f64]| {
        r_hi_buf.copy_from_slice(&u_eff);
        r_lo_buf.fill(0.0);
        for (ar, &ur) in abs_r_buf.iter_mut().zip(u_eff.iter()) {
            *ar = ur.abs();
        }
        for (col, (&jh, &jl)) in b_eff.iter().zip(jh_cur.iter().zip(jl_cur.iter())) {
            if jh != 0.0 || jl != 0.0 {
                let aji = (jh + jl).abs();
                for (((rh, rl), ar), &c) in r_hi_buf
                    .iter_mut()
                    .zip(r_lo_buf.iter_mut())
                    .zip(abs_r_buf.iter_mut())
                    .zip(col.iter())
                {
                    let (p, e) = two_prod(c, jh);
                    dd_acc(rh, rl, p, e + c * jl);
                    *ar += c.abs() * aji;
                }
            }
        }
        for ((gi, ti), col) in g_buf.iter_mut().zip(g_tol_buf.iter_mut()).zip(b_eff.iter()) {
            *gi = dd_dot_vec_dd(col, r_hi_buf, r_lo_buf);
            let mut rem_bound = 0.0_f64;
            let mut cancel_bound = 0.0_f64;
            for ((&c, (&rh, &rl)), &ar) in col
                .iter()
                .zip(r_hi_buf.iter().zip(r_lo_buf.iter()))
                .zip(abs_r_buf.iter())
            {
                let ac = c.abs();
                rem_bound += ac * (rh + rl).abs();
                cancel_bound += ac * ar;
            }
            // Double-double `(j_hi, j_lo)`, active-face SVD, and `dd_dot_vec_dd` keep both
            // orthogonal-residual and cancellation gradient errors at `O(eps_dd)`, so tight
            // `1e-25 * rem_bound + 1e-28 * cancel_bound` never masks rotated micro-wedges.
            *ti = (1e-25 * rem_bound + 1e-28 * cancel_bound).max(1e-30);
        }
    };

    eval_grad(&j_hi, &j_lo, &mut r_hi, &mut r_lo, &mut abs_r, &mut g, &mut g_tol);
    if g.iter().zip(g_tol.iter()).all(|(&v, &t)| v >= -t) {
        return vec![0.0_f64; m];
    }

    for _outer in 0..128 {
        eval_grad(&j_hi, &j_lo, &mut r_hi, &mut r_lo, &mut abs_r, &mut g, &mut g_tol);
        let obj_before: f64 = r_hi
            .iter()
            .zip(r_lo.iter())
            .map(|(h, l)| {
                let s = h + l;
                s * s
            })
            .sum();
        let mut min_g = f64::INFINITY;
        let mut min_idx: Option<usize> = None;
        for (i, ((&is_free, &gi), &ti)) in free.iter().zip(g.iter()).zip(g_tol.iter()).enumerate() {
            if !is_free && gi < -ti && gi < min_g {
                min_g = gi;
                min_idx = Some(i);
            }
        }
        let Some(best_i) = min_idx else {
            break;
        };
        let prev_jh = j_hi.clone();
        let prev_jl = j_lo.clone();
        let prev_free = free.clone();
        let tie_tol = (1e-12 * min_g.abs()).max(g_tol[best_i]);
        for ((is_free, &gi), &ti) in free.iter_mut().zip(g.iter()).zip(g_tol.iter()) {
            if !*is_free && gi < -ti && gi <= min_g + tie_tol {
                *is_free = true;
            }
        }

        for _inner in 0..(2 * m + 16) {
            let idx: Vec<usize> = free
                .iter()
                .enumerate()
                .filter_map(|(i, &f)| f.then_some(i))
                .collect();
            if idx.is_empty() {
                break;
            }
            let b_sub: Vec<Vec<f64>> = idx.iter().map(|&i| b_eff[i].clone()).collect();
            // Active faces solve in double-double on the exact same certified operator `b_eff`.
            let (xf_hi, xf_lo) = solve_ls_min_norm_b_dd(&b_sub, None, d_eff, &u_eff);
            let x_f: Vec<f64> = xf_hi.iter().zip(xf_lo.iter()).map(|(h, l)| h + l).collect();
            let x_scale = x_f
                .iter()
                .map(|v| v.abs())
                .fold(j_scale_base, f64::max);
            let j_tol = 1e-13 * x_scale;

            if x_f.iter().all(|&xi| xi >= -j_tol) {
                j_hi.fill(0.0);
                j_lo.fill(0.0);
                for (&ia, (&xh, &xl)) in idx.iter().zip(xf_hi.iter().zip(xf_lo.iter())) {
                    if xh + xl > 0.0 {
                        j_hi[ia] = xh;
                        j_lo[ia] = xl;
                    }
                }
                break;
            }

            let mut alpha = 1.0_f64;
            for (&ia, &xi) in idx.iter().zip(x_f.iter()) {
                if xi <= 0.0 {
                    let ji = j_hi[ia] + j_lo[ia];
                    let denom = ji - xi;
                    if denom > 0.0 {
                        alpha = alpha.min((ji / denom).clamp(0.0, 1.0));
                    } else {
                        alpha = 0.0;
                    }
                }
            }

            let mut dropped = false;
            if alpha > 1e-15 {
                for (&ia, &xi) in idx.iter().zip(x_f.iter()) {
                    let ji = j_hi[ia] + j_lo[ia];
                    let next = (ji + alpha * (xi - ji)).max(0.0);
                    j_hi[ia] = next;
                    j_lo[ia] = 0.0;
                    if next <= 1e-13 * x_scale && xi <= 0.0 {
                        j_hi[ia] = 0.0;
                        j_lo[ia] = 0.0;
                        free[ia] = false;
                        dropped = true;
                    }
                }
            } else {
                for (&ia, &xi) in idx.iter().zip(x_f.iter()) {
                    if (j_hi[ia] + j_lo[ia]) <= 1e-13 * x_scale && xi < -j_tol {
                        j_hi[ia] = 0.0;
                        j_lo[ia] = 0.0;
                        free[ia] = false;
                        dropped = true;
                    }
                }
            }
            if !dropped {
                let min_x = x_f.iter().copied().fold(f64::INFINITY, f64::min);
                for (&ia, &xi) in idx.iter().zip(x_f.iter()) {
                    if xi <= min_x + j_tol {
                        j_hi[ia] = 0.0;
                        j_lo[ia] = 0.0;
                        free[ia] = false;
                    }
                }
            }
        }
        eval_grad(&j_hi, &j_lo, &mut r_hi, &mut r_lo, &mut abs_r, &mut g, &mut g_tol);
        let obj_after: f64 = r_hi
            .iter()
            .zip(r_lo.iter())
            .map(|(h, l)| {
                let s = h + l;
                s * s
            })
            .sum();
        if obj_after > obj_before + 1e-12 * obj_before.max(1e-30) {
            j_hi = prev_jh;
            j_lo = prev_jl;
            break;
        }
        let max_dj = j_hi
            .iter()
            .zip(prev_jh.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f64, f64::max);
        let j_cur_max = j_hi.iter().copied().fold(0.0_f64, f64::max);
        if free == prev_free && max_dj <= 1e-15 * j_cur_max.max(j_scale_base) {
            break;
        }
    }

    let mut j: Vec<f64> = j_hi.iter().zip(j_lo.iter()).map(|(h, l)| h + l).collect();
    let zero_lo = vec![0.0_f64; m];

    // Verify KKT complementarity on `b_eff`; polish with spectral projected gradient if needed.
    let compl_err = |jh_cur: &[f64],
                     jl_cur: &[f64],
                     r_hi_buf: &mut [f64],
                     r_lo_buf: &mut [f64],
                     abs_r_buf: &mut [f64],
                     g_buf: &mut [f64],
                     g_tol_buf: &mut [f64]|
     -> f64 {
        eval_grad(jh_cur, jl_cur, r_hi_buf, r_lo_buf, abs_r_buf, g_buf, g_tol_buf);
        let j_max = jh_cur.iter().copied().fold(j_scale_base, f64::max);
        let j_eps = 1e-12 * j_max;
        let mut worst_ratio = 0.0_f64;
        for ((&ji, &gi), (col, &ti)) in jh_cur
            .iter()
            .zip(g_buf.iter())
            .zip(b_eff.iter().zip(g_tol_buf.iter()))
        {
            let err = if ji > j_eps { gi.abs() } else { (-gi).max(0.0) };
            // Active variables quantized in `f64` have irreducible gradient floor
            // `O(eps_mach * |B_i|^T (|u| + |B| |j|))`; never trigger SPG on `f64` representation noise.
            let cancel_floor = if ji > j_eps {
                let c_bound: f64 = col
                    .iter()
                    .zip(abs_r_buf.iter())
                    .map(|(c, a)| c.abs() * a)
                    .sum();
                1e-12 * c_bound
            } else {
                0.0
            };
            let scale = (1e4 * ti).max(1e-9 * b_scale).max(cancel_floor);
            let ratio = err / scale;
            if ratio > worst_ratio {
                worst_ratio = ratio;
            }
        }
        worst_ratio
    };
    if compl_err(&j_hi, &j_lo, &mut r_hi, &mut r_lo, &mut abs_r, &mut g, &mut g_tol) > 1.0
        && b_eff_frob_sq > 1e-300
    {
        let step = 1.0 / b_eff_frob_sq;
        for _ in 0..4096 {
            let ratio =
                compl_err(&j, &zero_lo, &mut r_hi, &mut r_lo, &mut abs_r, &mut g, &mut g_tol);
            if ratio <= 1e-2 {
                break;
            }
            for (ji, &gi) in j.iter_mut().zip(g.iter()) {
                *ji = (*ji - step * gi).max(0.0);
            }
        }
    }

    j
}

/// Jointly sparsifies the entire `k`-dimensional exact 106-bit nullspace `V_0` of `b_op_dd`
/// while preserving `V_0^T V_0 = I_k` to 106-bit precision.
///
/// Uses the basis-invariant coordinate leverage norm `rho_i = sqrt(sum_c V_0[c][i]^2)` to detect
/// coordinates with tiny `O(eps_dd * kappa)` noise (`0 < rho_i <= 1e-16`), and drops a coordinate
/// set outside `S` iff `B_S` itself has exact 106-bit nullity `k` (`s_sub <= 1e-28 * smax_dd`).
/// Because all `k` replacement vectors come from a single 106-bit SVD of `B_S`, the sparsified
/// basis stays strictly orthonormal (`V_0^T V_0 = I_k`) and exact `0.0` outside `S` for any
/// nullspace dimension `k >= 1`, while genuine sub-ULP slivers leave `nullity(B_S) < k` and are
/// rejected untouched.
fn sparsify_nullspace_basis_dd(
    b_op_dd: &[Vec<(f64, f64)>],
    d_op: usize,
    smax_dd: f64,
    v_null_dd: &mut Vec<Vec<(f64, f64)>>,
) {
    let m = b_op_dd.len();
    let k = v_null_dd.len();
    if k == 0 || m <= k {
        return;
    }
    let mut rho = vec![0.0_f64; m];
    for i in 0..m {
        let sq: f64 = v_null_dd
            .iter()
            .map(|vn| {
                let x = vn[i].0 + vn[i].1;
                x * x
            })
            .sum();
        rho[i] = sq.sqrt();
    }
    let mut tiny: Vec<usize> = (0..m)
        .filter(|&i| rho[i] > 0.0 && rho[i] <= 1e-16)
        .collect();
    if tiny.is_empty() {
        return;
    }
    tiny.sort_by(|&a, &b| rho[a].total_cmp(&rho[b]));

    let try_support = |support: &[usize]| -> Option<Vec<Vec<(f64, f64)>>> {
        if support.len() < k {
            return None;
        }
        let b_sub_dd: Vec<Vec<(f64, f64)>> =
            support.iter().map(|&i| b_op_dd[i].clone()).collect();
        let (s_sub, _, v_sub) = one_sided_jacobi_svd_dd_pairs(&b_sub_dd, d_op);
        let null_sub: Vec<usize> = (0..support.len())
            .filter(|&c| s_sub[c].0 <= 1e-28 * smax_dd)
            .collect();
        if null_sub.len() != k {
            return None;
        }
        let mut embedded: Vec<Vec<(f64, f64)>> = Vec::with_capacity(k);
        for c in null_sub {
            let mut vec_m = vec![(0.0_f64, 0.0_f64); m];
            for (&idx, &val) in support.iter().zip(v_sub[c].iter()) {
                vec_m[idx] = val;
            }
            embedded.push(vec_m);
        }
        Some(embedded)
    };

    // Fast path: drop all tiny coordinates together when every one of them is an independent
    // zero-load coordinate (single 106-bit SVD).
    let bulk_support: Vec<usize> = (0..m).filter(|&i| rho[i] > 1e-16).collect();
    if let Some(embedded) = try_support(&bulk_support) {
        *v_null_dd = embedded;
        return;
    }

    // Fallback for mixed cases (some tiny coordinates are independent zeros, others are genuine
    // sub-ULP slivers): greedily test dropping from smallest `rho_i` upward.
    let mut support: Vec<usize> = (0..m).filter(|&i| rho[i] > 0.0).collect();
    let mut best_basis: Option<Vec<Vec<(f64, f64)>>> = None;
    for idx in tiny {
        let trial: Vec<usize> = support.iter().copied().filter(|&s| s != idx).collect();
        if let Some(embedded) = try_support(&trial) {
            support = trial;
            best_basis = Some(embedded);
        }
    }
    if let Some(embedded) = best_basis {
        *v_null_dd = embedded;
    }
}

/// Computes the unique minimum-L2-norm nonnegative realization
/// `j* = argmin_{j >= 0, B_cert j = B_cert j_in} 0.5 ||j||_2^2` via finite primal active-set QP
/// directly in the exact orthonormal 106-bit nullspace parameterization `j(z) = j_in + V_0 z >= 0`.
fn project_min_norm_b(
    b_cols: &[Vec<f64>],
    unc: Option<&BlockUncertainty>,
    d: usize,
    j_in: &[f64],
) -> Vec<f64> {
    let m = b_cols.len();
    if m == 0 || j_in.iter().all(|&v| v <= 0.0) {
        return vec![0.0_f64; m];
    }

    let (b_op_dd, d_op, u_cert_dd_opt, sigma_max_b) = if let Some(unc) = unc {
        let cert = certify_operator_whitened(b_cols, unc, d);
        if cert.u_cert_dd.is_empty() {
            return vec![0.0_f64; m];
        }
        if cert.dropped_nonzero {
            let r_dim = cert.u_cert_dd.len();
            let b_proj_dd = project_columns_dd(b_cols, &cert.u_cert_dd);
            (b_proj_dd, r_dim, Some(cert.u_cert_dd), cert.sigma_max_b)
        } else {
            let b_dd: Vec<Vec<(f64, f64)>> = b_cols
                .iter()
                .map(|col| col.iter().map(|&x| (x, 0.0)).collect())
                .collect();
            (b_dd, d, None, cert.sigma_max_b)
        }
    } else {
        let b_dd: Vec<Vec<(f64, f64)>> = b_cols
            .iter()
            .map(|col| col.iter().map(|&x| (x, 0.0)).collect())
            .collect();
        (b_dd, d, None, 0.0)
    };

    let (s_dd, _u_dd, v_dd) = one_sided_jacobi_svd_dd_pairs(&b_op_dd, d_op);
    let smax_dd = s_dd.iter().map(|s| s.0).fold(0.0_f64, f64::max);
    if smax_dd <= 1e-300 {
        return vec![0.0_f64; m];
    }
    let sigma_max = if sigma_max_b > 0.0 {
        sigma_max_b
    } else {
        smax_dd
    };
    let mut v_null_dd: Vec<Vec<(f64, f64)>> = s_dd
        .iter()
        .zip(v_dd)
        .filter_map(|(s, v)| (s.0 <= 1e-13 * smax_dd).then_some(v))
        .collect();
    let k = v_null_dd.len();
    if k == 0 {
        return j_in.to_vec();
    }
    if k == m {
        return vec![0.0_f64; m];
    }

    // Jointly sparsify exact independent zero coordinates across the entire `k`-dimensional
    // nullspace without breaking `V_0^T V_0 = I_k`.
    sparsify_nullspace_basis_dd(&b_op_dd, d_op, smax_dd, &mut v_null_dd);

    let v_null: Vec<Vec<f64>> = v_null_dd
        .into_iter()
        .map(|vn| vn.into_iter().map(|(h, l)| h + l).collect())
        .collect();
    let k = v_null.len();
    if k == 0 {
        return j_in.to_vec();
    }

    // Orthonormal nullspace basis `V_0` (`m x k`, columns `v_null[0..k]`),
    // `z_0 = V_0^T j_in`, primal variable `z in R^k` with `j(z) = j_in + V_0 z >= 0`.
    let j_norm_in = dot_f64(j_in, j_in).sqrt();
    let z0: Vec<f64> = v_null.iter().map(|vn| dd_dot_f64(vn, j_in)).collect();
    let z0_norm = dot_f64(&z0, &z0).sqrt();
    if z0_norm <= 1e-14 * j_norm_in.max(1e-30) {
        return j_in.to_vec();
    }

    let mut z = vec![0.0_f64; k];
    let mut j = j_in.to_vec();
    let mut active = vec![false; m];
    let mut dj = vec![0.0_f64; m];
    let mut ratios = vec![f64::INFINITY; m];

    for _iter in 0..256 {
        let a_idx: Vec<usize> = active
            .iter()
            .enumerate()
            .filter_map(|(i, &is_act)| is_act.then_some(i))
            .collect();
        let s = a_idx.len();

        let mut grad = vec![0.0_f64; k];
        for (gr, (&zc, &z0c)) in grad.iter_mut().zip(z.iter().zip(z0.iter())) {
            *gr = zc + z0c;
        }
        let d_vec: Vec<f64> = if s == 0 {
            grad.iter().map(|&g| -g).collect()
        } else {
            let g_cols: Vec<Vec<f64>> = a_idx
                .iter()
                .map(|&i| v_null.iter().map(|vn| vn[i]).collect())
                .collect();
            let (gs, gu, gv) = one_sided_jacobi_svd(&g_cols, k);
            let gs_max = gs.iter().copied().fold(0.0_f64, f64::max);
            let gs_tol = 1e-13 * gs_max;
            let mut dz_ker: Vec<f64> = grad.iter().map(|&g| -g).collect();
            let mut dz_range = vec![0.0_f64; k];
            let neg_ja: Vec<f64> = a_idx.iter().map(|&i| -j[i]).collect();
            for ((&sig, u), v) in gs.iter().zip(gu.iter()).zip(gv.iter()) {
                if sig > gs_tol {
                    let proj_ker = dot_f64(u, &dz_ker);
                    for (dk, &ur) in dz_ker.iter_mut().zip(u.iter()) {
                        *dk -= proj_ker * ur;
                    }
                    let coeff_r = dot_f64(v, &neg_ja) / sig;
                    for (dr, &ur) in dz_range.iter_mut().zip(u.iter()) {
                        *dr += coeff_r * ur;
                    }
                }
            }
            dz_ker
                .iter()
                .zip(dz_range.iter())
                .map(|(a, b)| a + b)
                .collect()
        };

        let d_norm = dot_f64(&d_vec, &d_vec).sqrt();
        if d_norm <= 1e-13 * (j_norm_in + 1e-15) {
            if s == 0 {
                break;
            }
            let g_cols: Vec<Vec<f64>> = a_idx
                .iter()
                .map(|&i| v_null.iter().map(|vn| vn[i]).collect())
                .collect();
            let neg_grad: Vec<f64> = grad.iter().map(|&g| -g).collect();
            let mu = solve_nnls_b(&g_cols, None, k, &neg_grad);
            let (df_hi, df_lo) = dd_residual_vec(&g_cols, k, &neg_grad, &mu);
            let d_feas: Vec<f64> = df_hi.iter().zip(df_lo.iter()).map(|(h, l)| h + l).collect();
            let df_norm = dot_f64(&d_feas, &d_feas).sqrt();
            let grad_norm = dot_f64(&grad, &grad).sqrt();
            let mu_norm = dot_f64(&mu, &mu).sqrt();
            if df_norm <= 1e-11 * grad_norm.max(1e-15) + 1e-13 * mu_norm {
                break;
            }
            let mut released = false;
            for (&i, gcol) in a_idx.iter().zip(g_cols.iter()) {
                if dd_dot_f64(gcol, &d_feas) > 1e-12 * df_norm {
                    active[i] = false;
                    released = true;
                }
            }
            if !released {
                let max_gd = g_cols
                    .iter()
                    .map(|gcol| dd_dot_f64(gcol, &d_feas))
                    .fold(f64::NEG_INFINITY, f64::max);
                if max_gd <= 0.0 {
                    break;
                }
                for (&i, gcol) in a_idx.iter().zip(g_cols.iter()) {
                    if dd_dot_f64(gcol, &d_feas) >= max_gd - 1e-12 * df_norm {
                        active[i] = false;
                    }
                }
            }
            continue;
        }

        // Compute `dj = V_0 d` and exact step length `alpha in [0, 1]` to the first boundary.
        // Test `dj[i] < -1e-25 * d_norm` so genuine sub-ULP slivers (e.g. `2^-48 ~ 2.5e-15`) still
        // block immediately while any residual `O(1e-30..1e-160)` underflow on an independent
        // zero-load column can never pin a cancelling cycle.
        for (i, dji) in dj.iter_mut().enumerate() {
            let mut hi = 0.0_f64;
            let mut lo = 0.0_f64;
            for (vn, &dc) in v_null.iter().zip(d_vec.iter()) {
                let (p, e) = two_prod(vn[i], dc);
                dd_acc(&mut hi, &mut lo, p, e);
            }
            *dji = hi + lo;
        }
        let mut alpha = 1.0_f64;
        ratios.fill(f64::INFINITY);
        for i in 0..m {
            if !active[i] && dj[i] < -1e-25 * d_norm {
                let cand = (j[i] / (-dj[i])).clamp(0.0, 1.0);
                ratios[i] = cand;
                if cand < alpha {
                    alpha = cand;
                }
            }
        }
        for (zc, &dc) in z.iter_mut().zip(d_vec.iter()) {
            *zc += alpha * dc;
        }
        for (i, ji) in j.iter_mut().enumerate() {
            let mut hi = j_in[i];
            let mut lo = 0.0_f64;
            for (vn, &zc) in v_null.iter().zip(z.iter()) {
                let (p, e) = two_prod(vn[i], zc);
                dd_acc(&mut hi, &mut lo, p, e);
            }
            *ji = hi + lo;
        }
        if alpha < 1.0 {
            let ratio_tol = 1e-12 * alpha.max(1e-12);
            for i in 0..m {
                if !active[i] && ratios[i] <= alpha + ratio_tol {
                    active[i] = true;
                    j[i] = 0.0;
                }
            }
        }
    }

    // Reject if any active-set iterate went meaningfully negative (never silently clamp away a
    // violated boundary).
    let min_j = j.iter().copied().fold(f64::INFINITY, f64::min);
    if min_j < -1e-11 * j_norm_in.max(1e-12) {
        return j_in.to_vec();
    }
    for ji in &mut j {
        *ji = ji.max(0.0);
    }

    // Retained-wrench feasibility & norm check directly against compensated `B (j - j_in)`
    // (using exact 106-bit `U_+` projection when a noise mode was dropped).
    let dj_out: Vec<f64> = j.iter().zip(j_in.iter()).map(|(a, b)| a - b).collect();
    let (w_in_hi, w_in_lo) = dd_matvec(b_cols, d, j_in);
    let (w_df_hi, w_df_lo) = dd_matvec(b_cols, d, &dj_out);
    let retained_ok = if let Some(u_cert_dd) = &u_cert_dd_opt {
        let w_in_dd: Vec<(f64, f64)> = w_in_hi.iter().copied().zip(w_in_lo.iter().copied()).collect();
        let w_df_dd: Vec<(f64, f64)> = w_df_hi.iter().copied().zip(w_df_lo.iter().copied()).collect();
        u_cert_dd.iter().all(|u_r| {
            let before = dd_dot_pairs(u_r, &w_in_dd);
            let diff = dd_dot_pairs(u_r, &w_df_dd);
            let b_val = (before.0 + before.1).abs();
            let d_val = (diff.0 + diff.1).abs();
            d_val <= 1e-9 * b_val.max(1e-12) + 1e-12 * sigma_max * j_norm_in
        })
    } else {
        let w_in_inf = w_in_hi
            .iter()
            .zip(w_in_lo.iter())
            .map(|(h, l)| (h + l).abs())
            .fold(0.0_f64, f64::max);
        let w_df_inf = w_df_hi
            .iter()
            .zip(w_df_lo.iter())
            .map(|(h, l)| (h + l).abs())
            .fold(0.0_f64, f64::max);
        w_df_inf <= 1e-9 * w_in_inf.max(1e-12) + 1e-15 * sigma_max * j_norm_in
    };
    let j_out_norm = dot_f64(&j, &j).sqrt();
    if retained_ok && j_out_norm <= j_norm_in * (1.0 + 1e-9) + 1e-12 {
        j
    } else {
        j_in.to_vec()
    }
}

/// Two-phase Poisson coupled breakable-prop impulse solver wrapped in a strict raw-operator
/// passivity guard: if `BlockUncertainty` mode-dropping causes either the projected compression
/// impulse (Step 1), post-restitution NNLS projection (Step 2), or canonical min-norm final
/// impulse (Step 3) to exceed raw kinetic energy (`ke0` / `ke1`), re-solves the entire two-phase
/// pass on exact raw `B` (`unc = None`).
fn solve_poisson_breakable_impulses(
    b_cols: &[Vec<f64>],
    block_unc: &BlockUncertainty,
    d: usize,
    u_w0: &[f64],
    restitutions: &[f64],
) -> Vec<f64> {
    let m = b_cols.len();
    if m == 0 {
        return Vec::new();
    }
    let raw_ke_after = |u_base: &[f64], j_vec: &[f64]| -> f64 {
        let (r_hi, r_lo) = dd_residual_vec(b_cols, d, u_base, j_vec);
        r_hi.iter()
            .zip(r_lo.iter())
            .map(|(&h, &l)| {
                let s = h + l;
                s * s
            })
            .sum()
    };
    let ke0 = dot_f64(u_w0, u_w0);
    let ke0_tol = 1e-12 * ke0.max(1e-30);

    let run_poisson = |unc_opt: Option<&BlockUncertainty>| -> Option<Vec<f64>> {
        // Step 1: Exact inelastic compression NNLS + canonical minimum-norm realization.
        let j_comp_raw = solve_nnls_b(b_cols, unc_opt, d, u_w0);
        let j_comp_proj = project_min_norm_b(b_cols, unc_opt, d, &j_comp_raw);
        let j_comp = if raw_ke_after(u_w0, &j_comp_proj) <= ke0 + ke0_tol {
            j_comp_proj
        } else if unc_opt.is_some() {
            return None;
        } else if raw_ke_after(u_w0, &j_comp_raw) <= ke0 + ke0_tol {
            // Even under `unc_opt = None`, `project_min_norm_b` drops modes `<= 1e-13 * sigma_max`;
            // never accept a projection that injects raw kinetic energy above `ke0`.
            j_comp_raw
        } else {
            vec![0.0_f64; m]
        };

        // Step 2: Unvetoed Poisson restitution + exact inelastic non-penetration NNLS.
        let j_rest: Vec<f64> = restitutions
            .iter()
            .zip(j_comp.iter())
            .map(|(&e, &jc)| e * jc)
            .collect();
        let mut j_sum: Vec<f64> = j_comp
            .iter()
            .zip(j_rest.iter())
            .map(|(c, r)| c + r)
            .collect();
        if j_rest.iter().any(|&r| r > 0.0) {
            let (u1_hi, u1_lo) = dd_residual_vec(b_cols, d, u_w0, &j_sum);
            let u_w1: Vec<f64> = u1_hi.iter().zip(u1_lo.iter()).map(|(h, l)| h + l).collect();
            if b_cols.iter().any(|col| dd_dot_f64(col, &u_w1) < -1e-12) {
                let j_proj = solve_nnls_b(b_cols, unc_opt, d, &u_w1);
                let ke1 = dot_f64(&u_w1, &u_w1);
                let ke1_ok = raw_ke_after(&u_w1, &j_proj) <= ke1 + 1e-12 * ke1.max(1e-30);
                if ke1_ok {
                    for (s, p) in j_sum.iter_mut().zip(j_proj.iter()) {
                        *s += *p;
                    }
                } else if unc_opt.is_some() {
                    return None;
                }
            }
        }

        // Step 3: Canonical minimum-L2-norm nonnegative realization (zero cancelling nullspace),
        // unconditionally enforcing raw passivity against pre-collision energy `ke0`.
        let j_final = project_min_norm_b(b_cols, unc_opt, d, &j_sum);
        if raw_ke_after(u_w0, &j_final) <= ke0 + ke0_tol {
            Some(j_final)
        } else if unc_opt.is_some() {
            None
        } else if raw_ke_after(u_w0, &j_sum) <= ke0 + ke0_tol {
            Some(j_sum)
        } else if raw_ke_after(u_w0, &j_comp) <= ke0 + ke0_tol {
            Some(j_comp)
        } else {
            Some(vec![0.0_f64; m])
        }
    };

    run_poisson(Some(block_unc))
        .unwrap_or_else(|| run_poisson(None).unwrap_or_else(|| vec![0.0_f64; m]))
}

const RETAIL_MAX_RESTING_CONTACTS: usize = 8;
const RETAIL_MAX_PENETRATION_PUSHES: usize = 8;

/// Retail `RBR!0x004fb863` / `0x004fb890` (`A2-O3-1`): projects chassis position along the sum
/// direction of at most `8` accumulated hard penetration pushes.
fn apply_retail_penetration_pushes(hard_pushes: &[Vec3], cog_pos: &mut Vec3) {
    if hard_pushes.is_empty() {
        return;
    }
    let pushes = &hard_pushes[..hard_pushes.len().min(RETAIL_MAX_PENETRATION_PUSHES)];
    let mut sum = Vec3::ZERO;
    for &p in pushes {
        sum += p;
    }
    let len_sq = sum.length_squared();
    if len_sq > 1.0e-5 {
        let dir = sum / len_sq.sqrt();
        let mut max_proj = 0.0f32;
        for &p in pushes {
            max_proj = max_proj.max(p.dot(dir));
        }
        let corr = max_proj.clamp(0.0, MAX_PENETRATION_CORRECTION_M);
        *cog_pos += dir * corr;
    }
}

/// Retail `RBR!0x004fc730 -> 0x004fbd30` (`0x004fbf00` 8-slot resting contact cap on static-world
/// contacts excluding dynamic `BreakableProp`s, `A2-O3-1`, `R1-A2-2`) + `0x005274ca -> 0x0052be51`
/// `720 Hz` scrape damage cadence (`A2-O3-2`, `A2-O3-3`, `A2-O3-4`).
#[allow(clippy::too_many_arguments)]
fn apply_resting_contacts_and_scrape_ticks(
    chassis_hull: Option<&ChassisHull>,
    bounds: &ChassisBoundsConfig,
    safe_mass: f32,
    car_origin: Vec3,
    cog_val: Vec3,
    rot: Quat,
    dt: f32,
    contacts: &[GatheredWorldContact],
    linear_vel: Vec3,
    angular_vel: Vec3,
    damage: &mut VehicleDamageState,
    dynamic_props: &mut Vec<DynamicPropBody>,
    next_dynamic_prop_id: &mut u32,
    total_force: &mut Vec3,
    total_torque: &mut Vec3,
    report: &mut ChassisStepReport,
) {
    let mut resting_buf: [Option<&GatheredWorldContact>; RETAIL_MAX_RESTING_CONTACTS] =
        [None; RETAIL_MAX_RESTING_CONTACTS];
    let mut resting_len = 0usize;
    for c in contacts {
        if matches!(
            c.hit.object_kind,
            CollisionObjectKind::Terrain
                | CollisionObjectKind::RigidProp
                | CollisionObjectKind::BendableProp
        ) {
            resting_buf[resting_len] = Some(c);
            resting_len += 1;
            if resting_len == RETAIL_MAX_RESTING_CONTACTS {
                break;
            }
        }
    }
    let scrape_ticks: u32 = if resting_len > 0 && dt.is_finite() && dt > 0.0 {
        let total_ticks = damage.scrape_tick_accum + dt * 720.0;
        let ticks = (total_ticks.floor() as u32).min(32);
        damage.scrape_tick_accum = (total_ticks - ticks as f32).clamp(0.0, 1.0);
        ticks
    } else {
        damage.scrape_tick_accum = 0.0;
        0
    };

    for c in resting_buf[..resting_len].iter().flatten() {
        let normal = c.normal_d.as_vec3();
        let r = c.r_d.as_vec3();
        let mat = &c.hit.surface.material;
        let is_bendable = matches!(c.hit.object_kind, CollisionObjectKind::BendableProp)
            || (mat.flags & SURFACE_FLAG_BENDABLE) != 0;
        if is_bendable {
            report.active_contacts += 1;
        }
        let v_c = linear_vel + angular_vel.cross(r);
        let (bend_k, bend_cap) = if is_bendable {
            (mat.restitution_low, mat.restitution_high)
        } else {
            (0.0, 0.0)
        };
        // Exact `RBR!0x0052bd10..0x0052bd4c` & `NGP!0x1004e417` (`A2-O4-4`): resting/bendable
        // tangential friction evaluates with retail's `720 Hz` inner physics step (`1/720 s`),
        // NOT the `300 Hz` chassis substep `dt`.
        const RETAIL_CONTACT_INNER_DT: f32 = 1.0 / 720.0;
        let f_rest = compute_resting_or_bendable_force(
            c.pen,
            normal,
            v_c,
            safe_mass,
            RETAIL_CONTACT_INNER_DT,
            mat.coll_my_low,
            mat.coll_my_high,
            bend_k,
            bend_cap,
            is_bendable,
        );
        *total_force += f_rest;
        *total_torque += r.cross(f_rest);

        // Exact `RBR!0x0052bb8a..0x0052bc45 -> 0x0052bdf5..0x0052be51 -> 0x004ec140`:
        // both hard resting contacts AND `+BENDABLE` contacts feed `0.08 * |F_contact|`
        // into `ApplyImpact` (`0x004f12a0`) at `720 Hz`, propagating `CSigCarDamage`
        // impulse/deform/catastrophic flags and detached panels.
        let f_mag = f_rest.length();
        if f_mag > 0.0
            && f_mag.is_finite()
            && scrape_ticks > 0
            && let Some(hull) = chassis_hull
        {
            let (dmg_z, def_z) = if c.damage_zone_id != 0 || c.deform_zone_id != 0 {
                (c.damage_zone_id, c.deform_zone_id)
            } else {
                hull.lookup_damage_zones_for_local_point(c.local_pos_vf)
            };
            let scrape_imp = f_mag * crate::damage_graph::SCRAPE_IMPULSE_SCALE;
            let surf_id = if c.hit.surface.layer_blend < 0.5 {
                c.hit.surface.surface_id_0
            } else {
                c.hit.surface.surface_id_1
            };
            for _ in 0..scrape_ticks {
                let res = crate::damage_graph::apply_scrape_impact_64zone(
                    damage, dmg_z, def_z, f_mag, safe_mass,
                );
                if res.did_deform {
                    report.scrape_did_deform = true;
                }
                if res.catastrophic_kill {
                    report.scrape_catastrophic_kill = true;
                }
                if res.emitted_signal {
                    report.scrape_emitted_signal = true;
                    report.peak_impulse_ns = report.peak_impulse_ns.max(scrape_imp);
                    report.total_impulse_ns += scrape_imp;
                    // Exact `RBR!0x0052bdff..0x0052be51` -> `0x004ec140` -> `0x004f12a0` (`A2-O4-2`):
                    // emit one `ChassisImpactEvent` per signaling `720 Hz` tick so
                    // `sum(impact_events.impulse_ns) == total_impulse_ns`.
                    report.impact_events.push(ChassisImpactEvent {
                        damage_zone_id: dmg_z,
                        deform_zone_id: def_z,
                        impulse_ns: scrape_imp,
                        local_pos: c.local_pos_vf,
                        normal: c.hit.surface.normal,
                        world_pos: c.hit.surface.position,
                        surface_material_id: surf_id,
                        legacy_zone: c.zone,
                    });
                }
                for panel in res.newly_detached {
                    let id = *next_dynamic_prop_id;
                    *next_dynamic_prop_id = next_dynamic_prop_id.wrapping_add(1);
                    push_dynamic_prop(
                        dynamic_props,
                        DynamicPropBody::new_detached_panel(
                            id,
                            panel,
                            car_origin,
                            cog_val,
                            rot,
                            linear_vel,
                            angular_vel,
                            bounds,
                        ),
                    );
                }
            }
        }
    }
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

    #[test]
    fn unsquared_nnls_and_primal_projector_preserve_weak_modes_and_strip_flat_face_cycles() {
        // 1. Long flat face (`B = [(1,0), (-1,1e-8), (0,-1)]` in 2D and 24-contact 3D):
        //    primal nullspace active-set must hit the exact unique minimum without losing Y wrench.
        const EPS: f64 = 1e-8;
        let basis = [
            [1.0, 0.0, 0.0],
            [-1.0, EPS, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        for (d, groups, copies) in [(2usize, 3usize, 1usize), (3, 4, 6)] {
            for ty in [5e-6_f64, 2e-5] {
                let y = ty / EPS;
                let want_g = [1.0 + y, y, 0.0, 0.2];
                let null_g = [y, y, ty, 0.0];
                for reverse in [false, true] {
                    let mut ix: Vec<usize> = (0..groups)
                        .flat_map(|g| std::iter::repeat_n(g, copies))
                        .collect();
                    if reverse {
                        ix.reverse();
                    }
                    let b: Vec<Vec<f64>> = ix.iter().map(|&i| basis[i][..d].to_vec()).collect();
                    let want: Vec<f64> = ix.iter().map(|&i| want_g[i] / (copies as f64)).collect();
                    let j_in: Vec<f64> = ix
                        .iter()
                        .map(|&i| (want_g[i] + null_g[i]) / (copies as f64))
                        .collect();
                    let got = project_min_norm_b(&b, None, d, &j_in);
                    let err = got
                        .iter()
                        .zip(want.iter())
                        .map(|(a, b)| (a - b).abs())
                        .fold(0.0_f64, f64::max);
                    assert!(
                        err < 1e-7,
                        "d={d} copies={copies} ty={ty:e} rev={reverse}: err={err:e}, got={:?}",
                        &got[..3]
                    );
                }
            }
        }

        // 2. Full-rank 3D block small mode (`t = 1e-6`, both axis-aligned and 45°-rotated) must
        //    stay certified and keep unique loads unredistributed.
        for t in [9.9e-6_f64, 1e-6] {
            for yaw in [0.0_f64, std::f64::consts::FRAC_PI_4] {
                let (s, c) = yaw.sin_cos();
                let rot2 = |x: f64, y: f64| vec![c * x - s * y, s * x + c * y, 0.0];
                let b = vec![rot2(0.04, 0.04 * t), rot2(0.04, -0.04 * t)];
                let unc = BlockUncertainty {
                    axis_scales: vec![[1.0, 1.0, 1.0]],
                    deltas: b
                        .iter()
                        .map(|col| vec![dot_f64(col, col).sqrt() * f64::from(f32::EPSILON)])
                        .collect(),
                };
                let u = rot2(-128.0, -64.0);
                let j = solve_nnls_b(&b, Some(&unc), 3, &u);
                let proj = project_min_norm_b(&b, Some(&unc), 3, &j);
                assert!(
                    (proj[0] - j[0]).abs() < 1e-6 && proj[1] == 0.0,
                    "t={t:e} yaw={yaw}: unique full-rank load redistributed: j={j:?}, proj={proj:?}"
                );
            }
        }

        // 3. Coupled fast row + `1e-11` wedge AND two certified wedges sharing a dominant X axis.
        for (theta, vy) in [(1e-9_f64, 0.04_f64), (1e-9, 0.001), (1e-11, 0.04)] {
            let b_cpl = vec![
                vec![1.0, theta, 0.0],
                vec![-1.0, theta, 0.0],
                vec![0.5, 0.25, 1.0],
            ];
            let u_cpl = [-30.0, -15.0 - vy, -60.0];
            let j_cpl = solve_nnls_b(&b_cpl, None, 3, &u_cpl);
            let (r_hi, r_lo) = dd_residual_vec(&b_cpl, 3, &u_cpl, &j_cpl);
            let r_norm: f64 = r_hi
                .iter()
                .zip(r_lo.iter())
                .map(|(h, l)| (h + l) * (h + l))
                .sum::<f64>()
                .sqrt();
            assert!(
                r_norm < 1e-5,
                "coupled theta={theta:e} vy={vy:e} residual too large: {r_norm:e}, j={j_cpl:?}"
            );
        }
        let b_two = vec![
            vec![1.0, 1e-6, 0.0],
            vec![-1.0, 1e-6, 0.0],
            vec![1.0, 0.0, 1e-6],
            vec![-1.0, 0.0, 1e-6],
        ];
        let u_two = [0.0, -0.04, -0.001];
        let j_two = solve_nnls_b(&b_two, None, 3, &u_two);
        let (r2_hi, r2_lo) = dd_residual_vec(&b_two, 3, &u_two, &j_two);
        let r2_err = r2_hi
            .iter()
            .zip(r2_lo.iter())
            .map(|(h, l)| (h + l).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            r2_err < 1e-7,
            "two wedges sharing fast axis failed: j={j_two:?}, err={r2_err:e}"
        );

        // 4. Dyadic non-axis-aligned exact cycle (`e = 2^-30, 2^-39`) and sub-ULP (`2^-48`) boundary.
        for p in [30i32, 39] {
            let e = 2.0_f64.powi(-p);
            let b_dy = vec![vec![1.0, 1.0], vec![-1.0 + e, -1.0 - e], vec![-e, e]];
            let got = project_min_norm_b(&b_dy, None, 2, &[3.0, 2.0, 1.0]);
            let err = got
                .iter()
                .zip([2.0, 1.0, 0.0])
                .map(|(a, b)| (a - b).abs())
                .fold(0.0_f64, f64::max);
            assert!(err < 1e-7, "dyadic p={p} failed: got={got:?}, err={err:e}");
        }
        let e48 = 2.0_f64.powi(-48);
        let b48 = vec![vec![1.0, 0.0], vec![-1.0, e48], vec![0.0, -1.0]];
        let j48_in = [1e12, 1e12, 0.0];
        let j48 = project_min_norm_b(&b48, None, 2, &j48_in);
        let (w48_in_h, w48_in_l) = dd_matvec(&b48, 2, &j48_in);
        let (w48_out_h, w48_out_l) = dd_matvec(&b48, 2, &j48);
        let w48_err = (0..2)
            .map(|r| ((w48_out_h[r] + w48_out_l[r]) - (w48_in_h[r] + w48_in_l[r])).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            w48_err < 1e-12,
            "sub-ULP 2^-48 zero-load boundary violated: j={j48:?}, err={w48_err:e}"
        );
    }

    #[test]
    fn r10_basis_invariant_rank_guarded_poisson_zero_col_and_double_double_wedges() {
        // 1. Repeated weak singular values (`sigma = 8e-7`) must certify the identical rank
        //    across arbitrary 3D orthogonal rotations of the columns (basis-invariant weighted L2).
        let s = 8.0e-7_f64;
        let a = s * std::f64::consts::FRAC_1_SQRT_2;
        let c = s * 0.5;
        let base_cols = [
            DVec3::new(1.0, a, c),
            DVec3::new(1.0, -a, c),
            DVec3::new(-1.0, 0.0, c),
            DVec3::new(-1.0, 0.0, c),
        ];
        for step in 0..=32 {
            let x = step as f64 * 0.073;
            let q = DQuat::from_rotation_y(x)
                * DQuat::from_rotation_x(x * 3.13)
                * DQuat::from_rotation_z(x * 6.23);
            let cols: Vec<Vec<f64>> = base_cols.iter().map(|&v| (q * v).to_array().to_vec()).collect();
            let unc = BlockUncertainty {
                axis_scales: vec![[1.0; 3]],
                deltas: cols
                    .iter()
                    .map(|col| vec![dot_f64(col, col).sqrt() * f64::from(f32::EPSILON)])
                    .collect(),
            };
            let kept = certify_operator_whitened(&cols, &unc, 3).u_cert_dd.len();
            assert_eq!(kept, 3, "step={step}: repeated weak singular value rank drifted");
        }

        // 2. Post-projection passivity guard: when mode-dropping allows `project_min_norm_b` to
        //    inject raw energy along a dropped nonzero mode, `solve_poisson_breakable_impulses`
        //    must reject it and fall back to exact raw `B`.
        let t = 2.0_f64.powi(-19);
        let e = 2.0_f64.powi(-22);
        let b_pass: Vec<Vec<f64>> = [
            [1.0, t, 0.0, e, 0.0, 0.0],
            [-1.0, t, 0.0, e, 0.0, 0.0],
            [1.0, 2.0 * t, 0.0, 0.0, 0.0, 0.0],
            [-1.0, 2.0 * t, 0.0, 0.0, 0.0, 0.0],
            [1.0, 2.0 * t, 1.0, -e, 0.0, 0.0],
            [1.0, 0.0, 1.0, e, 0.0, 0.0],
        ]
        .map(|v| v.to_vec())
        .to_vec();
        let unc_pass = BlockUncertainty {
            axis_scales: vec![[1.0; 3]; 2],
            deltas: vec![vec![f64::from(f32::EPSILON); 2]; b_pass.len()],
        };
        let u_pass = [0.0, -1.0, 2.0, 40.0, 0.0, 0.0];
        let j_pass =
            solve_poisson_breakable_impulses(&b_pass, &unc_pass, 6, &u_pass, &[0.0; 6]);
        let ke0 = 0.5 * dot_f64(&u_pass, &u_pass);
        let (rh, rl) = dd_residual_vec(&b_pass, 6, &u_pass, &j_pass);
        let ke1: f64 = 0.5 * rh.iter().zip(rl.iter()).map(|(h, l)| (h + l).powi(2)).sum::<f64>();
        assert!(
            ke1 <= ke0 + 1e-12 * ke0,
            "guarded Poisson solve must stay passive: ke0={ke0}, ke1={ke1}, j={j_pass:?}"
        );

        // 3. Independent zero-load column (`j[3] == 0`) must not pin an exact `[1, 1, 1, 0]` cycle.
        let b_zero: Vec<Vec<f64>> = [[-2., -2., 0.], [-2., -1., 0.], [4., 3., 0.], [-1., 2., 1.]]
            .map(|c| c.to_vec())
            .to_vec();
        let j_zero = project_min_norm_b(&b_zero, None, 3, &[3000., 2000., 1000., 0.]);
        assert!(
            j_zero
                .iter()
                .zip([2000., 1000., 0., 0.])
                .all(|(&got, want)| (got - want).abs() < 1e-8),
            "independent zero-load column pinned cycle: got={j_zero:?}"
        );

        // 4. Asymmetric shared-axis two-wedge manifolds down to `t = 1e-11` (`kappa = 1e11`):
        //    double-double active-face SVD must preserve exact inactive gradient signs.
        for f in [0.73_f64, 1.39] {
            for t_w in [1e-8_f64, 1e-9, 1e-11] {
                for (vx, vy, vz) in [(0.0173, 0.04, 0.04), (0.3137, 3.25, 3.25)] {
                    let b_w: Vec<Vec<f64>> = [
                        [1.0, t_w, 0.0],
                        [-1.0, t_w, 0.0],
                        [1.0, 0.0, t_w * f],
                        [-1.0, 0.0, t_w * f],
                    ]
                    .map(|c| c.to_vec())
                    .to_vec();
                    let u_w = [vx, -vy, -vz];
                    let j_w = solve_nnls_b(&b_w, None, 3, &u_w);
                    let (wh, wl) = dd_residual_vec(&b_w, 3, &u_w, &j_w);
                    let rz = (wh[2] + wl[2]).abs();
                    assert!(
                        rz < 1e-6,
                        "asymmetric two-wedge f={f} t={t_w:e} u={u_w:?}: r_z={rz:e}, j={j_w:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn r11_cross_block_rank_raw_passivity_fallback_rational_zero_col_and_hadamard_wedges() {
        // 1. Equal weak modes spanning linear and torque blocks must certify identically under
        //    45-degree eigenspace basis rotations (`Weyl` Delassus-metric norm).
        let t = 3.3e-7_f64;
        let a_scale = (2.0_f64 / 1_000.0).sqrt();
        let s_car = 1_000.0_f64.sqrt().recip();
        let eps = f64::from(f32::EPSILON);
        let ns = [1.0_f64, 1.0, -1.0, -1.0].map(|p| DVec3::new(p * (1.0 - t * t).sqrt(), t, 0.0));
        let rs = [0usize, 1, 2, 3].map(|i| {
            -ns[i] + ns[i].cross(DVec3::Z) * if i % 2 == 0 { t } else { -t }
        });
        let mut b_cb = Vec::with_capacity(4);
        let mut deltas_cb = Vec::with_capacity(4);
        for (&n, &r) in ns.iter().zip(rs.iter()) {
            let mut col = vec![0.0_f64; 9];
            col[..3].copy_from_slice(&(n * s_car).to_array());
            col[3..6].copy_from_slice(&(r.cross(n) * a_scale).to_array());
            col[6..9].copy_from_slice(&(-n * s_car).to_array());
            b_cb.push(col);
            deltas_cb.push(vec![
                n.length() * eps * s_car,
                n.length() * r.length() * eps,
                n.length() * eps * s_car,
            ]);
        }
        let unc_cb = BlockUncertainty {
            axis_scales: vec![[1.0; 3], [a_scale.recip(); 3], [1.0; 3]],
            deltas: deltas_cb,
        };
        // `sigma_cb = 2 * 3.3e-7 * sqrt(2/1000) ~ 2.95e-8 < 5 * delta_b ~ 3.77e-8`, so both
        // weak cross-block modes fall below `BLOCK_TAU` identically under any 3D rotation or
        // contact permutation (certified rank = 1, only the strong mode).
        let cert_cb = certify_operator_whitened(&b_cb, &unc_cb, 9).u_cert_dd.len();
        assert_eq!(cert_cb, 1, "cross-block equal weak modes below BLOCK_TAU must certify rank 1: {cert_cb}");
        let mut b_cb_perm = b_cb.clone();
        b_cb_perm.swap(0, 2);
        b_cb_perm.swap(1, 3);
        let cert_cb_perm = certify_operator_whitened(&b_cb_perm, &unc_cb, 9).u_cert_dd.len();
        assert_eq!(cert_cb_perm, cert_cb, "contact permutation changed cross-block certified rank");

        // 2. Unchecked raw fallback passivity: even when a mode `e = 2^-48 < 1e-13 * sigma_max`
        //    causes `project_min_norm_b(None)` to raise kinetic energy, the solver must stay passive.
        let t_f = 2.0_f64.powi(-43);
        let e_f = 2.0_f64.powi(-48);
        let b_fb: Vec<Vec<f64>> = [
            [1.0, t_f, 0.0, e_f, 0.0, 0.0],
            [-1.0, t_f, 0.0, e_f, 0.0, 0.0],
            [1.0, 2.0 * t_f, 0.0, 0.0, 0.0, 0.0],
            [-1.0, 2.0 * t_f, 0.0, 0.0, 0.0, 0.0],
            [1.0, 2.0 * t_f, 1.0, -e_f, 0.0, 0.0],
            [1.0, 0.0, 1.0, e_f, 0.0, 0.0],
        ]
        .map(|v| v.to_vec())
        .to_vec();
        let unc_fb = BlockUncertainty {
            axis_scales: vec![[1.0; 3]; 2],
            deltas: vec![vec![0.0, 1e-7]; 6],
        };
        let u_fb = [0.0, -1.0, 2.0, 100.0, 0.0, 0.0];
        let j_fb = solve_poisson_breakable_impulses(&b_fb, &unc_fb, 6, &u_fb, &[0.0; 6]);
        let ke0_fb = dot_f64(&u_fb, &u_fb);
        let (rh, rl) = dd_residual_vec(&b_fb, 6, &u_fb, &j_fb);
        let ke1_fb: f64 = rh.iter().zip(rl.iter()).map(|(h, l)| (h + l).powi(2)).sum();
        assert!(
            ke1_fb <= ke0_fb * (1.0 + 1e-12),
            "raw fallback injected kinetic energy: {ke1_fb} > {ke0_fb}"
        );

        // 3. Ill-conditioned rational cycle with independent zero-load column (`z = 2^-20`).
        let b_rat: Vec<Vec<f64>> = [
            [-14.0, -14.0, 0.0],
            [-14.0, 7.0, 0.0],
            [16.0, 1.0, 0.0],
            [-2.0, 2.0, 2.0_f64.powi(-20)],
        ]
        .map(|v| v.to_vec())
        .to_vec();
        let j_rat = project_min_norm_b(&b_rat, None, 3, &[7000.0, 8500.0, 10500.0, 0.0]);
        assert!(
            j_rat
                .iter()
                .zip([2500.0, 1000.0, 0.0, 0.0])
                .all(|(&got, want)| (got - want).abs() < 1e-6),
            "rational cycle pinned by ill-conditioned zero-load column: got={j_rat:?}"
        );

        // 4. Hadamard-rotated asymmetric two-wedge manifold with large orthogonal velocity (`16.0`).
        let hadamard = |v: [f64; 4]| {
            [
                (v[0] + v[1] + v[2] + v[3]) * 0.5,
                (v[0] - v[1] + v[2] - v[3]) * 0.5,
                (v[0] + v[1] - v[2] - v[3]) * 0.5,
                (v[0] - v[1] - v[2] + v[3]) * 0.5,
            ]
        };
        let tw = 2.0_f64.powi(-30);
        let raw_cols = [
            [1.0, tw, 0.0, 0.0],
            [-1.0, tw, 0.0, 0.0],
            [1.0, 0.0, 0.75 * tw, 0.0],
            [-1.0, 0.0, 0.75 * tw, 0.0],
        ];
        let b_had: Vec<Vec<f64>> = raw_cols.map(|c| hadamard(c).to_vec()).to_vec();
        let u_raw = [0.1875, -0.25, -2.0_f64.powi(-13), 16.0];
        let u_had = hadamard(u_raw);
        let j_had = solve_nnls_b(&b_had, None, 4, &u_had);
        let (hh, hl) = dd_residual_vec(&b_had, 4, &u_had, &j_had);
        let r_unrot = hadamard([hh[0] + hl[0], hh[1] + hl[1], hh[2] + hl[2], hh[3] + hl[3]]);
        assert!(
            r_unrot[1].abs().max(r_unrot[2].abs()) < 1e-6,
            "Hadamard-rotated two-wedge omitted active wedge: r={r_unrot:?}, j={j_had:?}"
        );
    }

    #[test]
    fn r12_permutation_invariant_cluster_certification_and_hadamard_rotated_zero_column() {
        // 1. All 24 permutations of four contacts with three nearby weak modes spaced by
        //    `0.75e-6` must produce identical certified rank and post-impact energy.
        let s = 1_000.0_f64.sqrt().recip();
        let a = 0.05_f64;
        let base_sigma = 5e-8_f64;
        let y = base_sigma / (2.0 * 2.0_f64.sqrt() * s);
        let z = y * (1.0 + 0.75e-6);
        let k_arm = base_sigma / (2.0 * a) * (1.0 + 1.50e-6);
        let normal = [0usize, 1, 2, 3].map(|i| {
            DVec3::new(
                (if i < 2 { 1.0 } else { -1.0 }) * (1.0 - y * y - z * z).sqrt(),
                y,
                if i % 2 == 0 { z } else { -z },
            )
        });
        let lever = [0usize, 1, 2, 3].map(|i| {
            let n = normal[i];
            let k = if i == 0 || i == 3 { k_arm } else { -k_arm };
            -n * (if i == 0 { 1.83 } else { 0.3 }) + n.cross(DVec3::Z) * k
        });
        let b: [Vec<f64>; 4] = [0usize, 1, 2, 3].map(|i| {
            let n = normal[i];
            let r = lever[i];
            (n * s)
                .to_array()
                .into_iter()
                .chain((r.cross(n) * a).to_array())
                .chain((-n * s).to_array())
                .collect()
        });
        let eps = f64::from(f32::EPSILON);
        let delta = lever.map(|r| vec![eps * s, eps * r.length(), eps * s]);
        let u = [0.0, -0.12 / s, -0.03 / s, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut ref_res: Option<(usize, f64)> = None;
        for i in 0..4 {
            for j in 0..4 {
                for k in 0..4 {
                    for l in 0..4 {
                        let p = [i, j, k, l];
                        if (0..4).any(|x| p.iter().filter(|&&v| v == x).count() != 1) {
                            continue;
                        }
                        let bp = p.map(|idx| b[idx].clone());
                        let unc = BlockUncertainty {
                            axis_scales: vec![[1.0; 3], [1.0 / a; 3], [1.0; 3]],
                            deltas: p.map(|idx| delta[idx].clone()).to_vec(),
                        };
                        let cert = certify_operator_whitened(&bp, &unc, 9).u_cert_dd.len();
                        let j_out = solve_poisson_breakable_impulses(&bp, &unc, 9, &u, &[0.0; 4]);
                        let (rh, rl) = dd_residual_vec(&bp, 9, &u, &j_out);
                        let ke2: f64 = rh.iter().zip(rl.iter()).map(|(h, l)| (h + l).powi(2)).sum();
                        if let Some((r0, k0)) = ref_res {
                            assert_eq!(cert, r0, "perm={p:?} changed certified rank");
                            assert!((ke2 - k0).abs() < 1e-5, "perm={p:?} changed ke2: {ke2} vs {k0}");
                        } else {
                            ref_res = Some((cert, ke2));
                        }
                    }
                }
            }
        }

        // 2. Hadamard-rotated rational cycles with tiny independent 4th column (`z = 2^-24, 2^-36`)
        //    must sparsify the independent zero coordinate to exact `0.0` and strip the cycle.
        let had = |v: [f64; 4]| {
            [
                (v[0] + v[1] + v[2] + v[3]) * 0.5,
                (v[0] - v[1] + v[2] - v[3]) * 0.5,
                (v[0] + v[1] - v[2] - v[3]) * 0.5,
                (v[0] - v[1] - v[2] + v[3]) * 0.5,
            ]
        };
        for ep in [24i32, 36] {
            let raw = [
                [-14.0, -14.0, 0.0, 0.0],
                [-14.0, 7.0, 0.0, 0.0],
                [16.0, 1.0, 0.0, 0.0],
                [-4.0, -2.0, 2.0_f64.powi(-ep), 0.0],
            ];
            let b_rot: Vec<Vec<f64>> = raw.map(|v| had(v).to_vec()).to_vec();
            let got = project_min_norm_b(&b_rot, None, 4, &[7000.0, 8500.0, 10500.0, 0.0]);
            assert!(
                got.iter()
                    .zip([2500.0, 1000.0, 0.0, 0.0])
                    .all(|(&g, w)| (g - w).abs() < 1e-6),
                "ep={ep}: Hadamard-rotated zero coordinate pinned cycle: got={got:?}"
            );
        }
    }

    #[test]
    fn r13_whitened_operator_certification_and_multi_nullspace_sparsification() {
        let had = |v: [f64; 4]| {
            [
                (v[0] + v[1] + v[2] + v[3]) * 0.5,
                (v[0] - v[1] + v[2] - v[3]) * 0.5,
                (v[0] + v[1] - v[2] - v[3]) * 0.5,
                (v[0] - v[1] - v[2] + v[3]) * 0.5,
            ]
        };
        let perms4: Vec<[usize; 4]> = (0usize..256)
            .filter_map(|mask| {
                let p = std::array::from_fn(|k| (mask >> (2 * k)) & 3);
                (p.into_iter().fold(0u8, |acc, k| acc | (1 << k)) == 15).then_some(p)
            })
            .collect();

        // 1. Exact repeated weak modes across `2^-20..2^-40`: 106-bit noise-whitened SVD must
        //    certify identical rank (3) and post-impact energy across all 24 permutations.
        let r = [
            [1.0, -2.0, -3.0, -4.0],
            [2.0, 1.0, -4.0, 3.0],
            [3.0, 4.0, 1.0, -2.0],
            [4.0, -3.0, 2.0, 1.0],
        ];
        let to6 = |x: [f64; 4]| {
            let [a, b, c, d] = had(x);
            [a, b, c, d, 0.0, 0.0]
        };
        let u6 = to6([0.0, -1.0, -1.0, -1.0]);
        for ep in [20i32, 24, 30, 36, 40] {
            let q = 2.0_f64.powi(-ep);
            let weak = q * 30.0_f64.sqrt();
            let noise = [1.7, 0.5, 0.5, 0.5].map(|x| x * weak / 5.0);
            let b: [Vec<f64>; 4] = std::array::from_fn(|i| {
                to6([r[0][i], q * r[1][i], q * r[2][i], q * r[3][i]]).to_vec()
            });
            let mut ref_res: Option<(usize, f64)> = None;
            for &p in &perms4 {
                let bp = p.map(|i| b[i].clone());
                let unc = BlockUncertainty {
                    axis_scales: vec![[1.0; 3]; 2],
                    deltas: p.map(|i| vec![noise[i], 0.0]).to_vec(),
                };
                let rank = certify_operator_whitened(&bp, &unc, 6).u_cert_dd.len();
                let j = solve_poisson_breakable_impulses(&bp, &unc, 6, &u6, &[0.0; 4]);
                let (h, l) = dd_residual_vec(&bp, 6, &u6, &j);
                let ke2: f64 = h.iter().zip(l).map(|(a, b)| (a + b).powi(2)).sum();
                assert_eq!(rank, 3, "ep={ep} perm={p:?}: expected rank 3");
                if let Some((r0, k0)) = ref_res {
                    assert_eq!(rank, r0);
                    assert!(
                        (ke2 - k0).abs() < 1e-6,
                        "ep={ep} perm={p:?}: ke2={ke2} != {k0}"
                    );
                } else {
                    ref_res = Some((rank, ke2));
                }
            }
        }

        // 2. Physically shaped weak modes across the old `1e-10` cluster boundary must be
        //    strictly permutation-invariant across rotations and gap values.
        let s = 1_000.0_f64.sqrt().recip();
        let a = 0.05_f64;
        let sigma = 5e-8_f64;
        let eps = f64::from(f32::EPSILON);
        for k in [0i32, 2, 7, 15, 31] {
            for gap in [0.0, 0.5e-10, 1.0e-10, 1.5e-10] {
                let y = sigma / (2.0 * 2.0_f64.sqrt() * s);
                let z = y * (1.0 + gap);
                let arm = sigma / (2.0 * a) * (1.0 + 2.0 * gap);
                let t = f64::from(k) * 0.019;
                let q = DQuat::from_rotation_x(t * 3.13)
                    * DQuat::from_rotation_y(t)
                    * DQuat::from_rotation_z(t * 6.23);
                let n0 = [0usize, 1, 2, 3].map(|i| {
                    DVec3::new(
                        (if i < 2 { 1.0 } else { -1.0 }) * (1.0 - y * y - z * z).sqrt(),
                        y,
                        if i % 2 == 0 { z } else { -z },
                    )
                });
                let lever = [0usize, 1, 2, 3].map(|i| {
                    q * (-n0[i] * (if i == 0 { 1.83 } else { 0.3 })
                        + n0[i].cross(DVec3::Z) * (if i == 0 || i == 3 { arm } else { -arm }))
                });
                let normal = n0.map(|ni| q * ni);
                let b: [Vec<f64>; 4] = [0usize, 1, 2, 3].map(|i| {
                    (normal[i] * s)
                        .to_array()
                        .into_iter()
                        .chain((lever[i].cross(normal[i]) * a).to_array())
                        .chain((-normal[i] * s).to_array())
                        .collect()
                });
                let delta: [Vec<f64>; 4] = std::array::from_fn(|i| {
                    let nl = normal[i].length();
                    vec![nl * eps * s, lever[i].length() * nl * eps, nl * eps * s]
                });
                let [ux, uy, uz] = (q * DVec3::new(0.0, -0.12 / s, -0.03 / s)).to_array();
                let u9 = [ux, uy, uz, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                let mut ref_res: Option<(usize, f64)> = None;
                for &p in &perms4 {
                    let bp = p.map(|i| b[i].clone());
                    let unc = BlockUncertainty {
                        axis_scales: vec![[1.0; 3], [20.0; 3], [1.0; 3]],
                        deltas: p.map(|i| delta[i].clone()).to_vec(),
                    };
                    let rank = certify_operator_whitened(&bp, &unc, 9).u_cert_dd.len();
                    let j = solve_poisson_breakable_impulses(&bp, &unc, 9, &u9, &[0.0; 4]);
                    let (h, l) = dd_residual_vec(&bp, 9, &u9, &j);
                    let ke2: f64 = h.iter().zip(l).map(|(a, b)| (a + b).powi(2)).sum();
                    if let Some((r0, k0)) = ref_res {
                        assert_eq!(rank, r0, "k={k} gap={gap:e} perm={p:?}: rank mismatch");
                        assert!(
                            (ke2 - k0).abs() < 1e-4,
                            "k={k} gap={gap:e} perm={p:?}: ke2={ke2} != {k0}"
                        );
                    } else {
                        ref_res = Some((rank, ke2));
                    }
                }
            }
        }

        // 3. Multi-nullspace (2D) Hadamard-rotated cycle with independent zero-load 5th column:
        //    joint subspace sparsification must preserve `V_0^T V_0 = I_2` and match the exact
        //    analytic Euclidean minimum-norm impulse.
        let j_in = [7000.0, 8500.0, 10500.0, 2000.0, 0.0];
        let j3_exact = 292_000.0 / 461.0;
        let want = [
            (60_500.0 - 4.0 * j3_exact) / 21.0,
            (25_000.0 - 2.0 * j3_exact) / 21.0,
            0.0,
            j3_exact,
            0.0,
        ];
        for ep in [24i32, 30, 36] {
            let raw = [
                [-14.0, -14.0, 0.0, 0.0],
                [-14.0, 7.0, 0.0, 0.0],
                [16.0, 1.0, 0.0, 0.0],
                [-4.0, -2.0, 0.0, 0.0],
                [-4.0, -4.0, 2.0_f64.powi(-ep), 0.0],
            ];
            let b_2d: Vec<Vec<f64>> = raw.map(|v| had(v).to_vec()).to_vec();
            let got = project_min_norm_b(&b_2d, None, 4, &j_in);
            let max_err = got
                .iter()
                .zip(want.iter())
                .fold(0.0_f64, |acc, (g, w)| acc.max((g - w).abs()));
            assert!(
                max_err < 1e-8,
                "ep={ep}: 2D nullspace sparsification broke Euclidean min-norm: got={got:?} want={want:?}"
            );
        }
    }

    #[test]
    fn two_stage_loose_panel_transitions_service_park_cost_and_spring_tether() {
        let mut dmg = VehicleDamageState::default();
        // Moderate front hit (~2,600 N·s -> def_level ~0.254 >= 0.225, < 0.45):
        // FrontBumper transitions 0 -> 1 (loose/dangling, NOT detached yet!).
        let d1 = apply_zone_impact_damage(DamageZone::FrontCenter, 2_600.0, &mut dmg);
        assert!(d1.is_empty(), "single moderate hit must loosen, not detach, FrontBumper");
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::FrontBumper), 1);
        assert!(dmg.is_panel_loose(SgcDetachablePanelKind::FrontBumper));
        assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::FrontBumper));
        // Audit E (`E2-M4`): loose FrontBumper Service Park cost must be exact 0.4 (`2/5`), not 0.5.
        assert!(
            (dmg.part_damage_01("FrontBumper") - 0.4).abs() < 1e-5,
            "loose FrontBumper Service Park cost must be exact 0.4 (2/5), got {}",
            dmg.part_damage_01("FrontBumper")
        );
        // Audit E (`E2-M4`): two moderate 3,300 N·s RearCenter hits loosen then detach RearWing
        // AND sync `aero_rear_damage` to `2` (0% downforce on a wingless car).
        let mut wing_dmg = VehicleDamageState::default();
        assert!(apply_zone_impact_damage(DamageZone::RearCenter, 3_300.0, &mut wing_dmg).is_empty());
        assert_eq!(wing_dmg.panel_state(SgcDetachablePanelKind::RearWing), 1);
        assert_eq!(wing_dmg.aero_rear_damage, 1);
        assert!((wing_dmg.part_damage_01("RearWing") - 0.4).abs() < 1e-5);
        let d_wing2 = apply_zone_impact_damage(DamageZone::RearCenter, 3_300.0, &mut wing_dmg);
        assert!(d_wing2.contains(&SgcDetachablePanelKind::RearWing));
        assert_eq!(wing_dmg.panel_state(SgcDetachablePanelKind::RearWing), 2);
        assert_eq!(wing_dmg.aero_rear_damage, 2);

        // Audit E (`E2-H2`): multi-zone single-substep moderate hit (`FrontLeft` + `FrontCenter`
        // both 2,600 N·s sharing a cooldown array) must loosen FrontBumper (`0 -> 1`) without
        // immediately detaching (`1 -> 2`) within the same impact.
        let mut mz_dmg = VehicleDamageState::default();
        let mut cd = [0.0f32; 7];
        let ref_mass = 1.0 / NGP_DAMAGE_REF_INV_MASS;
        assert!(
            apply_zone_impact_damage_for_mass_with_cooldown(
                DamageZone::FrontLeft,
                2_600.0,
                ref_mass,
                &mut mz_dmg,
                Some(&mut cd),
            )
            .is_empty()
        );
        assert_eq!(mz_dmg.panel_state(SgcDetachablePanelKind::FrontBumper), 1);
        assert!(
            apply_zone_impact_damage_for_mass_with_cooldown(
                DamageZone::FrontCenter,
                2_600.0,
                ref_mass,
                &mut mz_dmg,
                Some(&mut cd),
            )
            .is_empty(),
            "same-impact multi-zone FrontLeft+FrontCenter hit must not escalate 0 -> 1 -> 2"
        );
        assert_eq!(mz_dmg.panel_state(SgcDetachablePanelKind::FrontBumper), 1);
        // After cooldown expires, a distinct second moderate hit cleanly detaches `1 -> 2`.
        cd = [0.0; 7];
        assert!(
            apply_zone_impact_damage_for_mass_with_cooldown(
                DamageZone::FrontCenter,
                2_600.0,
                ref_mass,
                &mut mz_dmg,
                Some(&mut cd),
            )
            .contains(&SgcDetachablePanelKind::FrontBumper)
        );
        assert_eq!(mz_dmg.panel_state(SgcDetachablePanelKind::FrontBumper), 2);
        // RearBumper loose cost = 0.4 (`2/5` per `RBR!0x00501360`), detached = 1.0 (`5/5`).
        let d_rear1 = apply_zone_impact_damage(DamageZone::RearCenter, 2_600.0, &mut dmg);
        assert!(d_rear1.is_empty());
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::RearBumper), 1);
        assert!(
            (dmg.part_damage_01("RearBumper") - 0.4).abs() < 1e-5,
            "loose RearBumper Service Park cost must be 0.4 (2/5)"
        );

        // HGMD binary snapshot roundtrip preserves intermediate loose state `1`!
        let enc = dmg.to_rpl_damage_snapshot().encode();
        let parsed = rbr_formats::replay::RplDamageSnapshot::parse(&enc).unwrap();
        let rt = VehicleDamageState::from_rpl_damage_snapshot(&parsed);
        assert_eq!(rt.panel_state(SgcDetachablePanelKind::FrontBumper), 1);
        assert_eq!(rt.panel_state(SgcDetachablePanelKind::RearBumper), 1);

        // Second moderate hit transitions loose panel `1 -> 2` (detached, cost 1.0)!
        let d_rear2 = apply_zone_impact_damage(DamageZone::RearCenter, 2_600.0, &mut dmg);
        assert!(d_rear2.contains(&SgcDetachablePanelKind::RearBumper));
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::RearBumper), 2);
        assert!((dmg.part_damage_01("RearBumper") - 1.0).abs() < 1e-5);

        // Service Park repair resets loose/detached panel cleanly back to state 0.
        dmg.repair_part("FrontBumper");
        dmg.repair_part("RearBumper");
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::FrontBumper), 0);
        assert_eq!(dmg.panel_state(SgcDetachablePanelKind::RearBumper), 0);

        // Loose panel spring-damper / aerodynamic flapping steps non-zero angle in VehicleSim!
        let stage = flat_test_stage(0);
        let empty = rbr_formats::lsp::LspDocument::parse_str("").unwrap();
        let cfg = CarPhysicsConfig::from_documents(
            "test_car".to_string(),
            crate::StageSurface::Gravel,
            &empty,
            &empty,
            None,
            None,
        )
        .expect("default CarPhysicsConfig");
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(crate::StageSurface::Gravel),
            &stage,
            Vec3::new(0.0, 0.0, 0.2),
            Vec3::NEG_Y,
        );
        let mut loose_dmg = VehicleDamageState::default();
        loose_dmg.set_panel_state(SgcDetachablePanelKind::FrontBumper, 1);
        loose_dmg.set_panel_state(SgcDetachablePanelKind::Bonnet, 1);
        sim.set_damage(loose_dmg);
        sim.state.linear_vel_phys = Vec3::new(0.0, -20.0, 0.0);
        for _ in 0..90 {
            sim.step_fixed(&stage, CarInputs::default(), 1.0 / 300.0);
        }
        assert!(
            sim.state.panel_loose_angle_rad[SgcDetachablePanelKind::FrontBumper.index()].abs() > 1e-3,
            "loose FrontBumper must oscillate on spring-damper tether"
        );
        assert!(
            sim.state.panel_loose_angle_rad[SgcDetachablePanelKind::Bonnet.index()] > 1e-2,
            "loose Bonnet must lift/flap under forward airflow"
        );
    }

    #[test]
    fn stage1b2_l18_brake_wall_stop_matches_unclamped_0x00529640() {
        use rbr_formats::col::{BrakeWall, BrakeWallNode, BrakeWallSegment, ColChunk, ColFile};
        // Outer edge along y = -8.0 (`inward_normal = +Y`), ribbon from y = 0..-8.
        // Place car at y = -5.94 -> `dist_to_outer = 2.06 m`, `d_rem = 2.06 - 2.00 = 0.06 m > 0.01`.
        // With `v_in = -30.0`, `dt = 1/300`:
        //   a = 30^2 / (2 * 0.06) = 7500 m/s^2, t_stop = 30 / 7500 = 0.004 s > dt (0.003333 s).
        // Retail `0x00529640` applies `dv = a * 2.0 * dt = 50.0` (NOT capped at `-v_in = 30.0`),
        // yielding `v_y = -30.0 + 50.0 = +20.0`.
        let root = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 3,
            tree_path: 0,
            vertices: Vec::new(),
            bvh_nodes: Vec::new(),
            triangles: Vec::new(),
            has_brake_wall: true,
            brake_wall: Some(BrakeWall {
                vertices: Vec::new(),
                nodes: vec![BrakeWallNode {
                    center: [0.0, -4.0],
                    half_extents: [10.0, 4.0],
                    leaf_start: 0,
                    leaf_count: 1,
                    left_child: None,
                    right_child: None,
                }],
                leaf_segment_indices: vec![0],
                segments: vec![BrakeWallSegment {
                    inner_a: [10.0, 0.0],
                    outer_a: [10.0, -8.0],
                    inner_b: [-10.0, 0.0],
                    outer_b: [-10.0, -8.0],
                    inward_normal: [0.0, 1.0],
                    soft_only: false,
                    respawn_on_contact: false,
                }],
            }),
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
        };
        let stage = StageCollision::from_parts(
            ColFile {
                root,
                subchunks: Vec::new(),
            },
            None,
            crate::surface::SurfaceDatabase::default(),
        );
        let doc = rbr_formats::lsp::LspDocument::parse_str("((\"PhysicsEngine\"))").unwrap();
        let cfg = crate::car_config::CarPhysicsConfig::from_documents(
            "BwStopTest".into(),
            crate::surface::StageSurface::Gravel,
            &doc,
            &doc,
            None,
            None,
        )
        .unwrap();
        let mut cog_pos = Vec3::new(0.0, -5.94, 4.0);
        let mut linear_vel = Vec3::new(0.0, -30.0, 0.0);
        let mut angular_vel = Vec3::ZERO;
        let mut total_force = Vec3::ZERO;
        let mut total_torque = Vec3::ZERO;
        let mut damage = VehicleDamageState::default();
        let mut knocked = BTreeSet::new();
        let mut dyn_props = Vec::new();
        let mut next_id = 1u32;
        let _ = step_chassis_collision(
            &stage,
            &cfg.chassis,
            cfg.cog_vf,
            cfg.mass,
            cfg.inertia_diag,
            1.0 / 300.0,
            &mut cog_pos,
            Quat::IDENTITY,
            &mut linear_vel,
            &mut angular_vel,
            &mut total_force,
            &mut total_torque,
            &mut damage,
            &mut knocked,
            &mut dyn_props,
            &mut next_id,
        );
        assert!(
            (linear_vel.y - 20.0).abs() < 0.2,
            "RBR!0x00529640 applies unclamped dv = a*2*dt (expected v_y ~ +20.0, not capped 0.0), got {}",
            linear_vel.y
        );
    }

    #[test]
    fn toi_rollback_prevents_tunneling_through_thin_wall_at_40_mps() {
        // Thin 0.04 m rigid wall at y in [-12.04, -12.00]; at 40 m/s over dt=1/300 s (0.1333 m),
        // the front bumper sweeps completely past the thin wall in one substep if TOI is absent.
        let mut stage = crate::flat_test_stage(53);
        stage.add_synthetic_prop_box(
            Vec3::new(-4.0, -12.04, 0.0),
            Vec3::new(4.0, -12.00, 3.0),
            31,
            CollisionObjectKind::RigidProp,
        );
        let bounds = ChassisBoundsConfig::default(); // front_y = -3.05
        let cog_vf = Vec3::new(0.0, -1.40, 0.35);
        let dt = 1.0 / 300.0;

        // Place car so front bumper starts at y = -11.95 (0.05 m before wall at -12.00).
        // `car_origin.y = cog_pos.y - cog_vf.y`, `front_world_y = car_origin.y + bounds.front_y`.
        let prev_cog = Vec3::new(0.0, -11.95 - bounds.front_y + cog_vf.y, 0.55);
        let prev_rot = Quat::IDENTITY;
        let vel0 = Vec3::new(0.0, -40.0, 0.0);
        // Trial pose moves 0.1333 m past wall front face -> front bumper at -12.0833 (past -12.04!).
        let trial_cog = prev_cog + vel0 * dt;

        // Discriminating control: without TOI (`step_chassis_collision` at trial pose), the 0.03 m
        // depenetration clamp cannot recover a 0.083 m overshoot and leaves the bumper past the wall.
        let mut cog_no_toi = trial_cog;
        let mut vel_no_toi = vel0;
        let mut ang_no_toi = Vec3::ZERO;
        let mut f_no_toi = Vec3::ZERO;
        let mut t_no_toi = Vec3::ZERO;
        let mut dmg_no_toi = VehicleDamageState::default();
        let mut knocked_no_toi = BTreeSet::new();
        let mut dyn_no_toi = Vec::new();
        let mut next_id_no_toi = 1u32;
        let _ = step_chassis_collision(
            &stage,
            &bounds,
            cog_vf,
            1_230.0,
            Vec3::new(1_800.0, 520.0, 2_100.0),
            dt,
            &mut cog_no_toi,
            prev_rot,
            &mut vel_no_toi,
            &mut ang_no_toi,
            &mut f_no_toi,
            &mut t_no_toi,
            &mut dmg_no_toi,
            &mut knocked_no_toi,
            &mut dyn_no_toi,
            &mut next_id_no_toi,
        );
        let no_toi_front_y = (cog_no_toi.y - cog_vf.y) + bounds.front_y;
        assert!(
            no_toi_front_y < -12.04,
            "control check: without TOI rollback, 40 m/s trial step penetrates past thin 0.04 m wall (got {no_toi_front_y})"
        );

        let mut cog_toi = trial_cog;
        let mut rot_toi = prev_rot;
        let mut vel_toi = vel0;
        let mut ang_toi = Vec3::ZERO;
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        let mut damage = VehicleDamageState::default();
        let mut knocked = BTreeSet::new();
        let mut dyn_props = Vec::new();
        let mut next_id = 1u32;
        let mut cooldown = [0.0f32; 7];

        let report = step_chassis_collision_with_toi(
            &stage,
            None,
            &bounds,
            cog_vf,
            1_230.0,
            Vec3::new(1_800.0, 520.0, 2_100.0),
            dt,
            prev_cog,
            prev_rot,
            &mut cog_toi,
            &mut rot_toi,
            &mut vel_toi,
            &mut ang_toi,
            None,
            &mut force,
            &mut torque,
            &mut damage,
            &mut knocked,
            &mut dyn_props,
            &mut next_id,
            &mut cooldown,
        );

        assert!(
            report.toi_rollback_triggered,
            "expected TOI rollback on 40 m/s thin wall strike"
        );
        assert!(
            report.min_toi > 0.25 && report.min_toi < 0.50,
            "expected toi ~ 0.05/0.1333 = 0.375, got {}",
            report.min_toi
        );
        assert!(
            vel_toi.y >= -0.05,
            "expected TOI impulse to stop/reverse approach velocity, got v_y={}",
            vel_toi.y
        );
        let final_front_y = (cog_toi.y - cog_vf.y) + bounds.front_y;
        assert!(
            final_front_y >= -12.005,
            "expected front bumper to stay on approach side of wall (y >= -12.005), got {final_front_y}"
        );
        assert!(
            !report.impact_events.is_empty(),
            "expected ChassisImpactEvent emitted for 64-zone damage handoff"
        );
    }

    #[test]
    fn toi_helpers_prune_bendable_align_antipodal_quats_and_reintegrate_kinematically() {
        // 1. Bendable contacts (`flags & 0x6000` / `BendableProp`) and NaN TOI are pruned (`0x004fc500`).
        let mut stage = crate::flat_test_stage(53);
        stage.add_synthetic_prop_box(
            Vec3::new(-3.0, -12.10, 0.0),
            Vec3::new(3.0, -12.00, 3.0),
            31,
            CollisionObjectKind::BendableProp,
        );
        let bounds = ChassisBoundsConfig::default();
        let cog_vf = Vec3::new(0.0, -1.40, 0.35);
        let prev_cog = Vec3::new(0.0, -11.95 - bounds.front_y + cog_vf.y, 0.55);
        let curr_cog = prev_cog + Vec3::new(0.0, -0.15, 0.0);
        let mut swept = collect_swept_hull_contacts(
            &stage,
            None,
            &bounds,
            cog_vf,
            prev_cog,
            Quat::IDENTITY,
            curr_cog,
            Quat::IDENTITY,
            &BTreeSet::new(),
        );
        assert!(
            !swept.is_empty(),
            "expected swept contacts against bendable prop before pruning"
        );
        let min_toi = prune_bendable_and_min_toi(&mut swept);
        assert!(swept.is_empty(), "bendable contacts must be pruned by 0x004fc500");
        assert!((min_toi - TOI_INIT_SENTINEL).abs() < 1e-6);

        // 2. Antipodal quaternion NLERP stays unit-length & finite (`0x0052cfd0`).
        let q0 = Quat::IDENTITY;
        let q1 = -Quat::from_rotation_z(0.2);
        let (p_mid, q_mid) = interpolate_pose_to_toi(Vec3::ZERO, q0, Vec3::new(2.0, 0.0, 0.0), q1, 0.5);
        assert!((p_mid.x - 1.0).abs() < 1e-6);
        assert!((q_mid.length() - 1.0).abs() < 1e-5);
        assert!(q_mid.angle_between(Quat::from_rotation_z(0.1)) < 1e-3);

        // 3. Kinematic remaining-substep re-integration (`0x0052d110`): no-op at toi >= 1.0,
        //    exact pos + v * rem_dt and dq * q at toi = 0.25.
        let mut pos = Vec3::new(1.0, 2.0, 3.0);
        let mut rot = Quat::IDENTITY;
        integrate_remaining_substep_pose(&mut pos, &mut rot, Vec3::new(10.0, 0.0, 0.0), Vec3::Z, 1.0, 0.01);
        assert_eq!(pos, Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(rot, Quat::IDENTITY);
        integrate_remaining_substep_pose(&mut pos, &mut rot, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 2.0), 0.25, 0.01);
        assert!((pos.x - 1.075).abs() < 1e-6);
        assert!(rot.angle_between(Quat::from_rotation_z(0.015)) < 1e-4);
    }

    #[test]
    fn sgc_chassis_hull_uv_lookup_and_ngp_edge_clamp() {
        let accent_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Cars/ACCENT/ACCENT.sgc");
        if !accent_path.is_file() {
            return;
        }
        let bytes = std::fs::read(&accent_path).expect("read ACCENT.sgc");
        let hull = ChassisHull::from_sgc_bytes(&bytes).expect("compile ACCENT ChassisHull");
        assert!(hull.vertices_vf.len() <= MAX_HULL_VERTICES);
        assert!(hull.faces.len() <= MAX_HULL_FACES);
        assert!(hull.edges.len() <= MAX_HULL_EDGES);
        assert!(hull.damage_map_w == 256 && hull.deform_map_w == 32);

        // Inward ray `0x004e6000` hits distinct zones on front bumper, rear, left, right, and roof.
        // Note: `coll.tga` (`deform_zone_id`, `.1`) tiles the full exterior shell, whereas
        // `coll2.tga` (`damage_zone_id`, `.0`) paints localized internal components (so bare
        // roof/trunk sheet metal legitimately reads `0` on `coll2.tga` and nonzero on `coll.tga`).
        let front = hull.lookup_damage_zones_for_local_point(Vec3::new(0.0, -3.1, 0.2));
        let rear = hull.lookup_damage_zones_for_local_point(Vec3::new(0.0, 0.75, 0.4));
        let left = hull.lookup_damage_zones_for_local_point(Vec3::new(0.85, -1.2, 0.5));
        let right = hull.lookup_damage_zones_for_local_point(Vec3::new(-0.85, -1.2, 0.5));
        let roof = hull.lookup_damage_zones_for_local_point(Vec3::new(0.0, -1.2, 1.25));
        assert!(front.0 > 0 && front.0 < 64 && front.1 > 0 && front.1 < 64, "front={front:?}");
        assert!(left.0 > 0 && left.0 < 64 && left.1 > 0 && left.1 < 64, "left={left:?}");
        assert!(right.0 > 0 && right.0 < 64 && right.1 > 0 && right.1 < 64, "right={right:?}");
        assert!(rear.1 > 0 && rear.1 < 64, "rear={rear:?}");
        assert!(roof.1 > 0 && roof.1 < 64, "roof={roof:?}");
        assert_ne!(front.0, left.0, "front and left must hit distinct coll2.tga mechanical zones");
        assert_ne!(left.0, right.0, "left and right must hit distinct coll2.tga mechanical zones");
        assert_ne!(front.1, rear.1, "front and rear must hit distinct coll.tga deform zones");
        assert_ne!(roof.1, front.1, "roof and front must hit distinct coll.tga deform zones");

        // NGP `0x1002e6e0` edge clamp: projecting a point far beyond edge length clamps t = 1.0 cleanly.
        let far_pt = hull.vertices_vf[usize::from(hull.edges[0].v[0])] + Vec3::new(100.0, 0.0, 0.0);
        let clamped = hull.project_edge_uv(0, far_pt);
        let at_one = hull.lookup_edge_zones(0, 1.0);
        assert_eq!(clamped, at_one, "NGP 0x1002e6e0 must clamp |hit - v1| <= edge_len (t = 1.0)");

        // Clio_R3 regression: bytes >= 64 (244, 247) parse and lookup without panic.
        let clio_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Cars/Clio_R3/Clio_R3.sgc");
        if clio_path.is_file() {
            let clio_bytes = std::fs::read(&clio_path).expect("read Clio_R3.sgc");
            let clio_hull = ChassisHull::from_sgc_bytes(&clio_bytes).expect("Clio_R3 ChassisHull");
            let _ = clio_hull.lookup_damage_zones_for_local_point(Vec3::new(0.0, -3.0, 0.4));
        }

        // Point-in-hull halfspace penetration (`0x004f8850`) succeeds inside center and returns None outside.
        let pen = hull.point_penetration(hull.center_vf);
        assert!(pen.is_some_and(|(_, d)| d > 0.1), "expected positive penetration at hull center");
        assert!(hull.point_penetration(Vec3::new(0.0, -10.0, 0.4)).is_none());
    }

    #[test]
    fn live_sgc_hull_toi_crash_routes_into_64zone_damage_graph() {
        use std::sync::Arc;
        use crate::collision::CollisionObjectKind;
        use crate::surface::StageSurface;
        use rbr_formats::lsp::LspDocument;

        let accent_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Cars/ACCENT/ACCENT.sgc");
        if !accent_path.is_file() {
            return;
        }
        let bytes = std::fs::read(&accent_path).expect("read ACCENT.sgc");
        let hull = Arc::new(ChassisHull::from_sgc_bytes(&bytes).expect("compile ACCENT hull"));
        let empty = LspDocument::parse_str("").unwrap();
        let mut cfg = CarPhysicsConfig::from_documents(
            "accent_hull_crash".to_string(),
            StageSurface::Tarmac,
            &empty,
            &empty,
            None,
            None,
        )
        .unwrap();
        cfg.chassis_hull = Some(hull);

        let mut stage = flat_test_stage(53);
        stage.add_synthetic_prop_box(
            Vec3::new(-6.0, -8.0, -0.5),
            Vec3::new(6.0, -6.5, 3.0),
            32,
            CollisionObjectKind::RigidProp,
        );
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Tarmac),
            &stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        sim.state.linear_vel_phys = Vec3::new(0.0, -16.0, 0.0);
        for _ in 0..180 {
            sim.step_fixed(&stage, CarInputs::default(), crate::vehicle::FIXED_DT);
        }
        // Impact with real `.sgc` `ChassisHull` must route through `damage_graph::apply_impact_64zone`,
        // populating authentic retail front zones (e.g. `deform_raw` > 0 and `deform_revision` > 0).
        let max_deform: f32 = sim
            .state
            .damage
            .deform_zones
            .iter()
            .copied()
            .fold(0.0, f32::max);
        let max_raw: f32 = sim
            .state
            .damage
            .deform_raw
            .iter()
            .copied()
            .fold(0.0, f32::max);
        assert!(
            max_deform > 0.25 && max_raw >= max_deform && sim.state.damage.deform_revision > 0,
            "live .sgc hull crash must deform retail zones via apply_impact_64zone: max_deform={max_deform}, max_raw={max_raw}, rev={}",
            sim.state.damage.deform_revision
        );
        assert!(
            sim.state.damage.radiator_damage > 0.0
                || !sim.state.damage.engine_alive
                || sim.state.damage.panel_state(SgcDetachablePanelKind::FrontBumper) > 0,
            "frontal 16 m/s crash on ACCENT.sgc hull must damage front retail components"
        );
    }

    #[test]
    fn bundle4_audit_dynamic_prop_uses_physics_lsp_inertia_and_sleep_delay() {
        let stage = flat_test_stage(53);
        let mk = |inv_i: Vec3, sleep_delay_s: f32| DynamicPropBody {
            id: 1,
            kind: DynamicPropKind::BreakableProp,
            source_prop_id: None,
            initial_pos_phys: Vec3::new(0.0, 0.0, 0.4),
            initial_rot_phys: Quat::IDENTITY,
            pos_phys: Vec3::new(0.0, 0.0, 0.4),
            rot_phys: Quat::IDENTITY,
            vel_phys: Vec3::new(0.2, 0.0, 0.0),
            ang_vel_phys: Vec3::ZERO,
            half_extents: Vec3::splat(0.4),
            color_rgb: [1.0; 3],
            age_s: 0.0,
            settled: false,
            inv_inertia_diag: inv_i,
            sleep_delay_s,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            low_vel_elapsed_s: 0.0,
        };
        // Traffic cone (`inv_I=(1,1,1.5)`, `sleep_delay=0.75 s`) vs banner stand (`inv_I=0.01`, `sleep_delay=1.0 s`).
        let mut cone = [mk(Vec3::new(1.0, 1.0, 1.5), 0.75)];
        let mut banner = [mk(Vec3::splat(0.01), 1.0)];
        // Step 0.05 s: cone's higher inv_inertia picks up measurably larger ground contact spin,
        // and neither prop settles before its `sleep_delay_s`.
        step_dynamic_props(&mut cone, &stage, 0.05);
        step_dynamic_props(&mut banner, &stage, 0.05);
        assert!(
            cone[0].ang_vel_phys.length() > banner[0].ang_vel_phys.length() * 5.0,
            "higher inv_inertia must yield greater contact tumble: cone={:?} banner={:?}",
            cone[0].ang_vel_phys,
            banner[0].ang_vel_phys
        );
        assert!(!cone[0].settled && !banner[0].settled);

        // Advance to 0.80 s: cone (0.75 s) settles while banner (1.0 s) is still awake.
        for _ in 0..15 {
            step_dynamic_props(&mut cone, &stage, 0.05);
            step_dynamic_props(&mut banner, &stage, 0.05);
        }
        assert!(cone[0].settled, "cone must settle after 0.75 s delay");
        assert!(!banner[0].settled, "banner must remain awake before 1.0 s delay");

        // Advance another 0.30 s: banner now settles cleanly.
        for _ in 0..6 {
            step_dynamic_props(&mut banner, &stage, 0.05);
        }
        assert!(banner[0].settled, "banner must settle after 1.0 s delay");
    }

    #[test]
    fn residual_tumbling_prop_recollides_with_chassis_obb_without_tunneling() {
        let bounds = ChassisBoundsConfig {
            front_y: -2.2,
            rear_y: 2.0,
            half_width: 0.9,
            bottom_z: 0.2,
            beltline_z: 0.8,
            roof_z: 1.4,
            front_bumper_vf: Vec3::new(0.0, -2.2, 0.5),
            rear_bumper_vf: Vec3::new(0.0, 2.0, 0.5),
            rear_wing_vf: Vec3::new(0.0, 1.9, 1.3),
        };
        let mut props = [DynamicPropBody {
            id: 77,
            source_prop_id: Some(77),
            kind: DynamicPropKind::BreakableProp,
            initial_pos_phys: Vec3::new(0.0, -2.35, 0.7),
            initial_rot_phys: Quat::IDENTITY,
            pos_phys: Vec3::new(0.0, -2.35, 0.7), // overlapping front bumper with prop_r ~ 0.35
            rot_phys: Quat::IDENTITY,
            vel_phys: Vec3::new(0.0, 12.0, 0.0), // heading directly into chassis (+Y)
            ang_vel_phys: Vec3::ZERO,
            half_extents: Vec3::splat(0.20),
            color_rgb: [1.0; 3],
            age_s: 0.5,
            settled: false,
            inv_inertia_diag: crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            low_vel_elapsed_s: 0.0,
        }];
        let hits = collide_dynamic_props_with_chassis(
            &mut props,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::ZERO,
            Vec3::ZERO,
            &bounds,
            None,
        );
        assert_eq!(hits, 1, "overlapping tumbling prop must collide with chassis");
        assert!(
            props[0].vel_phys.y < 0.0,
            "prop velocity must bounce back away from front bumper (-Y), got {:?}",
            props[0].vel_phys
        );
        assert!(
            props[0].pos_phys.y < bounds.front_y - 0.30,
            "prop must be depenetrated outside front bumper, got y={}",
            props[0].pos_phys.y
        );

        // Phase 2 L3: Purely yawing chassis (`v_lin = 0`, `omega = (0,0,+4)`) sweeping its front
        // corner into a stationary side prop (`pos = (+0.95, -2.0, 0.7)`) must impart positive
        // lateral velocity from `omega x r = (+8.0, +3.8, 0)` instead of treating chassis as static.
        let mut side_props = [DynamicPropBody {
            id: 78,
            source_prop_id: Some(78),
            kind: DynamicPropKind::BreakableProp,
            initial_pos_phys: Vec3::new(1.05, -2.0, 0.7),
            initial_rot_phys: Quat::IDENTITY,
            pos_phys: Vec3::new(1.05, -2.0, 0.7),
            rot_phys: Quat::IDENTITY,
            vel_phys: Vec3::ZERO,
            ang_vel_phys: Vec3::ZERO,
            half_extents: Vec3::splat(0.20),
            color_rgb: [1.0; 3],
            age_s: 0.5,
            settled: false,
            inv_inertia_diag: crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            low_vel_elapsed_s: 0.0,
        }];
        let yaw_hits = collide_dynamic_props_with_chassis(
            &mut side_props,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 4.0),
            &bounds,
            None,
        );
        assert_eq!(yaw_hits, 1);
        assert!(
            side_props[0].vel_phys.x > 5.0,
            "pure chassis yaw must sweep front-right prop outward (+X), got {:?}",
            side_props[0].vel_phys
        );

        // A2-O4-7: non-hull AABB depenetration must test all 6 faces including NEG_Z (`dz_lo`).
        let mut under_props = [DynamicPropBody {
            id: 79,
            source_prop_id: Some(79),
            kind: DynamicPropKind::BreakableProp,
            initial_pos_phys: Vec3::new(0.0, 0.0, bounds.bottom_z + 0.01),
            initial_rot_phys: Quat::IDENTITY,
            pos_phys: Vec3::new(0.0, 0.0, bounds.bottom_z + 0.01),
            rot_phys: Quat::IDENTITY,
            vel_phys: Vec3::ZERO,
            ang_vel_phys: Vec3::ZERO,
            half_extents: Vec3::splat(0.15),
            color_rgb: [1.0; 3],
            age_s: 0.5,
            settled: false,
            inv_inertia_diag: crate::collision::BreakablePropSpec::DEFAULT_INV_INERTIA,
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            low_vel_elapsed_s: 0.0,
        }];
        let under_hits = collide_dynamic_props_with_chassis(
            &mut under_props,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::ZERO,
            Vec3::ZERO,
            &bounds,
            None,
        );
        assert_eq!(under_hits, 1);
        assert!(
            under_props[0].pos_phys.x.abs() < 1e-4 && under_props[0].pos_phys.z < bounds.bottom_z,
            "A2-O4-7: prop 1cm inside bottom AABB face must expel along -Z, got {:?}",
            under_props[0].pos_phys
        );

        // A2-O4-6: BreakableProp hit with `chassis_hull.is_some()` must route through 64-zone damage graph.
        let accent_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Cars/ACCENT/ACCENT.sgc");
        if accent_path.is_file() {
            use std::sync::Arc;
            use crate::collision::CollisionObjectKind;
            use crate::surface::StageSurface;
            use rbr_formats::lsp::LspDocument;
            let bytes = std::fs::read(&accent_path).expect("read ACCENT.sgc");
            let hull = Arc::new(ChassisHull::from_sgc_bytes(&bytes).expect("compile ACCENT hull"));
            let empty = LspDocument::parse_str("").unwrap();
            let mut cfg = CarPhysicsConfig::from_documents(
                "accent_breakable_64zone".to_string(),
                StageSurface::Tarmac,
                &empty,
                &empty,
                None,
                None,
            )
            .unwrap();
            cfg.chassis_hull = Some(hull);
            let mut stage_bp = flat_test_stage(54);
            stage_bp.add_synthetic_prop_box(
                Vec3::new(-4.0, -7.0, -0.5),
                Vec3::new(4.0, -5.0, 2.5),
                32,
                CollisionObjectKind::BreakableProp {
                    prop_id: 42,
                    mass_kg: 120.0,
                    very_soft: false,
                },
            );
            let mut sim_bp = VehicleSim::new(
                cfg,
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage_bp,
                Vec3::new(0.0, 0.0, 0.1),
                Vec3::NEG_Y,
            );
            sim_bp.state.linear_vel_phys = Vec3::new(0.0, -28.0, 0.0);
            for _ in 0..90 {
                sim_bp.step_fixed(&stage_bp, CarInputs::default(), crate::vehicle::FIXED_DT);
            }
            let max_deform: f32 = sim_bp
                .state
                .damage
                .deform_zones
                .iter()
                .copied()
                .fold(0.0, f32::max);
            assert!(
                max_deform > 0.0
                    && sim_bp.state.damage.deform_revision > 0
                    && sim_bp.state.damage.damage_rng_seed != 1,
                "A2-O4-6/A2-R4-1: BreakableProp hit with chassis_hull must route through 64-zone damage graph \
                 (max_deform={max_deform}, rev={}, rng_seed={})",
                sim_bp.state.damage.deform_revision,
                sim_bp.state.damage.damage_rng_seed
            );

            // A2-R4-1: Sub-456.96 N*s BreakableProp impact (`mass_kg = 10 kg` at `-12 m/s`, ~120 N*s):
            // 10-zone fallback returns early with 0 deformation below `456.96 N*s`, whereas 64-zone
            // `accumulate_deform_zone` still deforms and advances `damage_rng_seed`.
            let mut stage_light = flat_test_stage(54);
            stage_light.add_synthetic_prop_box(
                Vec3::new(-4.0, -7.0, -0.5),
                Vec3::new(4.0, -5.0, 2.5),
                32,
                CollisionObjectKind::BreakableProp {
                    prop_id: 43,
                    mass_kg: 10.0,
                    very_soft: false,
                },
            );
            let mut sim_light = VehicleSim::new(
                sim_bp.config.clone(),
                TyreCompound::default_for(StageSurface::Tarmac),
                &stage_light,
                Vec3::new(0.0, 0.0, 0.1),
                Vec3::NEG_Y,
            );
            sim_light.state.linear_vel_phys = Vec3::new(0.0, -12.0, 0.0);
            for _ in 0..90 {
                sim_light.step_fixed(&stage_light, CarInputs::default(), crate::vehicle::FIXED_DT);
            }
            let max_deform_light: f32 = sim_light
                .state
                .damage
                .deform_zones
                .iter()
                .copied()
                .fold(0.0, f32::max);
            assert!(
                max_deform_light > 0.0
                    && sim_light.state.damage.deform_revision > 0
                    && sim_light.state.damage.damage_rng_seed != 1,
                "A2-R4-1: sub-456.96 N*s BreakableProp hit must still deform via 64-zone graph \
                 (max_deform={max_deform_light}, rev={}, rng_seed={})",
                sim_light.state.damage.deform_revision,
                sim_light.state.damage.damage_rng_seed
            );
        }
    }

    #[test]
    fn a2_o3_4_bendable_ehigh_branch_matches_retail_0x52bb88() {
        // Small bendable (`eLow < 5000`, `eHigh < 250`) uses exact `eLow`/`eHigh` without synthetic floor.
        let f_small_bend = compute_resting_or_bendable_force(
            0.05,
            Vec3::X,
            Vec3::ZERO,
            1200.0,
            1.0 / 300.0,
            0.5,
            0.5,
            1000.0,
            80.0,
            true,
        );
        assert!(
            (f_small_bend.x - 50.0).abs() < 1e-3,
            "A2-O3-4: k=1000 * 0.05 must equal 50 N (no 5000/250 floor), got {}",
            f_small_bend.x
        );
    // Zero-eHigh bendable (`eHigh == 0, eLow == 0`) branches `RBR!0x0052bb88` (`jbe 0x52bbe3`) to
        // hard resting spring AND skips foliage drag floor at `RBR!0x0052bd4f` (`eLow <= 0.0`, `R1-A2-1`).
        let f_zero_ehigh = compute_resting_or_bendable_force(
            0.01,
            Vec3::X,
            Vec3::new(0.0, 5.0, 0.0),
            1200.0,
            1.0 / 300.0,
            0.05,
            0.05,
            0.0,
            0.0,
            true,
        );
        let expected_hard = 0.01 * (1200.0 * 9.81 / 0.03);
        assert!(
            (f_zero_ehigh.x - expected_hard).abs() < 1.0,
            "A2-O3-4: eHigh==0 must fall through to hard resting spring ({expected_hard} N), got {}",
            f_zero_ehigh.x
        );
        assert!(
            f_zero_ehigh.y.abs() <= expected_hard * 0.05 + 1.0,
            "R1-A2-1: eLow==0 must skip foliage drag floor (expected |fy| <= {:.1} N, got {:.1} N)",
            expected_hard * 0.05,
            f_zero_ehigh.y.abs()
        );
    }

    #[test]
    fn r1_a2_2_and_3_resting_cap_breakable_filter_720hz_scrape_and_push_cap_e2e() {
        let mk_contact = |kind: CollisionObjectKind, pen: f32| -> GatheredWorldContact {
            let mut mat = crate::surface::SurfaceMaterial::synthetic_tarmac();
            mat.coll_my_low = 0.1;
            mat.coll_my_high = 0.1;
            GatheredWorldContact {
                hit: crate::collision::ChassisHit {
                    surface: crate::collision::SurfaceHit {
                        position: Vec3::ZERO,
                        normal: Vec3::X,
                        t: 0.0,
                        surface_id_0: 1,
                        surface_id_1: 1,
                        layer_blend: 0.0,
                        primary_surface_id: 1,
                        material: mat,
                        bump_layers: [(0.0, 0.0); 2],
                        shading_depth: 1.0,
                        flags: (false, false),
                    },
                    object_kind: kind,
                },
                r_d: glam::DVec3::ZERO,
                normal_d: glam::DVec3::X,
                pen,
                local_pos_vf: Vec3::new(0.0, -2.0, 0.5),
                damage_zone_id: 1,
                deform_zone_id: 1,
                zone: DamageZone::FrontCenter,
            }
        };
        let bounds = ChassisBoundsConfig::default();
        let hull = ChassisHull {
            vertices_vf: Vec::new(),
            aabb_min_vf: Vec3::splat(-1.0),
            aabb_max_vf: Vec3::splat(1.0),
            center_vf: Vec3::ZERO,
            half_extents_vf: Vec3::ONE,
            faces: Vec::new(),
            edges: Vec::new(),
            uv_bytes: Vec::new(),
            vertex_to_uv: Vec::new(),
            damage_map_w: 0,
            damage_map: Vec::new(),
            deform_map_w: 0,
            deform_map: Vec::new(),
        };

        // 1. `R1-A2-2`: 8 `BreakableProp` hits ahead of 2 `Terrain` contacts MUST NOT starve the
        //    2 `Terrain` contacts out of the 8-slot resting contact array (`RBR!0x004fc730`).
        let mut mixed = Vec::new();
        for i in 0..8 {
            mixed.push(mk_contact(
                CollisionObjectKind::BreakableProp {
                    prop_id: i,
                    mass_kg: 10.0,
                    very_soft: false,
                },
                0.02,
            ));
        }
        mixed.push(mk_contact(CollisionObjectKind::Terrain, 0.02));
        mixed.push(mk_contact(CollisionObjectKind::Terrain, 0.02));
        let mut dmg = crate::drivetrain::VehicleDamageState::default();
        let mut dyn_props = Vec::new();
        let mut next_id = 1u32;
        let mut f_mixed = Vec3::ZERO;
        let mut t_mixed = Vec3::ZERO;
        let mut rep_mixed = ChassisStepReport::default();
        apply_resting_contacts_and_scrape_ticks(
            Some(&hull),
            &bounds,
            1200.0,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0 / 300.0,
            &mixed,
            Vec3::ZERO,
            Vec3::ZERO,
            &mut dmg,
            &mut dyn_props,
            &mut next_id,
            &mut f_mixed,
            &mut t_mixed,
            &mut rep_mixed,
        );
        let one_hard = 0.02 * (1200.0 * 9.81 / 0.03);
        assert!(
            (f_mixed.x - 2.0 * one_hard).abs() < 2.0,
            "R1-A2-2: 8 BreakableProp hits must not starve 2 Terrain contacts (expected {:.1}, got {:.1})",
            2.0 * one_hard,
            f_mixed.x
        );
        // `A2-O3-2` + `R1-A2-3`: high resting force (`0.08 * 7848 = 627.8 N > 500 N`) sets
        // `scrape_emitted_signal`, `peak_impulse_ns`, `total_impulse_ns`, and `impact_events`!
        assert!(
            rep_mixed.scrape_emitted_signal
                && rep_mixed.peak_impulse_ns > 500.0
                && rep_mixed.total_impulse_ns >= rep_mixed.peak_impulse_ns
                && !rep_mixed.impact_events.is_empty(),
            "A2-O3-2 / R1-A2-3: scrape >500 N must populate signal, peak/total impulse, and impact_events ({rep_mixed:?})"
        );

        // 2. `A2-O3-1` + `R1-A2-3`: 10 `Terrain` contacts are capped strictly at 8 (`8 * one_hard`).
        let ten_terrain: Vec<_> = (0..10)
            .map(|_| mk_contact(CollisionObjectKind::Terrain, 0.02))
            .collect();
        let mut f_ten = Vec3::ZERO;
        let mut t_ten = Vec3::ZERO;
        let mut rep_ten = ChassisStepReport::default();
        let mut dmg_ten = crate::drivetrain::VehicleDamageState::default();
        apply_resting_contacts_and_scrape_ticks(
            Some(&hull),
            &bounds,
            1200.0,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0 / 300.0,
            &ten_terrain,
            Vec3::ZERO,
            Vec3::ZERO,
            &mut dmg_ten,
            &mut dyn_props,
            &mut next_id,
            &mut f_ten,
            &mut t_ten,
            &mut rep_ten,
        );
        assert!(
            (f_ten.x - 8.0 * one_hard).abs() < 4.0,
            "A2-O3-1: 10 Terrain contacts must be capped at 8 (expected {:.1}, got {:.1})",
            8.0 * one_hard,
            f_ten.x
        );

        // 3. `A2-O3-3` + `R1-A2-3` + `A2-O4-2`: 5 `300 Hz` steps execute exactly `12` `720 Hz`
        //    scrape ticks (`12 * scrape_imp` in BOTH `total_impulse_ns` AND `impact_events`).
        let one_terrain = [mk_contact(CollisionObjectKind::Terrain, 0.02)];
        let mut dmg_720 = crate::drivetrain::VehicleDamageState::default();
        let mut sum_imp = 0.0f32;
        let mut sum_event_imp = 0.0f32;
        let mut total_events = 0usize;
        for _ in 0..5 {
            let mut f = Vec3::ZERO;
            let mut t = Vec3::ZERO;
            let mut r = ChassisStepReport::default();
            apply_resting_contacts_and_scrape_ticks(
                Some(&hull),
                &bounds,
                1200.0,
                Vec3::ZERO,
                Vec3::ZERO,
                Quat::IDENTITY,
                1.0 / 300.0,
                &one_terrain,
                Vec3::ZERO,
                Vec3::ZERO,
                &mut dmg_720,
                &mut dyn_props,
                &mut next_id,
                &mut f,
                &mut t,
                &mut r,
            );
            sum_imp += r.total_impulse_ns;
            total_events += r.impact_events.len();
            sum_event_imp += r.impact_events.iter().map(|e| e.impulse_ns).sum::<f32>();
        }
        let expected_12 = 12.0 * (one_hard * crate::damage_graph::SCRAPE_IMPULSE_SCALE);
        assert!(
            (sum_imp - expected_12).abs() < 5.0,
            "A2-O3-3: 5 steps at 300 Hz must execute exactly 12 720 Hz scrape ticks (expected {expected_12:.1}, got {sum_imp:.1})"
        );
        assert_eq!(
            total_events, 12,
            "A2-O4-2: 12 signaling 720 Hz scrape ticks must emit 12 ChassisImpactEvents, got {total_events}"
        );
        assert!(
            (sum_event_imp - sum_imp).abs() < 1e-2,
            "A2-O4-2: sum(impact_events.impulse_ns) ({sum_event_imp:.2}) must match total_impulse_ns ({sum_imp:.2})"
        );

        // 3b. `A2-O4-4`: resting tangential friction in the linear ramp regime uses `1/720 s`
        //     (`408.75 N` at `v_t = 0.25 m/s`, `1200 kg`, NOT `981.0 N` from `1/300 s`)!
        let mut f_slide = Vec3::ZERO;
        let mut t_slide = Vec3::ZERO;
        let mut rep_slide = ChassisStepReport::default();
        let mut dmg_slide = crate::drivetrain::VehicleDamageState::default();
        let mut slide_c = mk_contact(CollisionObjectKind::Terrain, 0.02);
        slide_c.hit.surface.material.coll_my_low = 0.5;
        slide_c.hit.surface.material.coll_my_high = 0.5;
        apply_resting_contacts_and_scrape_ticks(
            Some(&hull),
            &bounds,
            1200.0,
            Vec3::ZERO,
            Vec3::ZERO,
            Quat::IDENTITY,
            1.0 / 300.0,
            &[slide_c],
            Vec3::new(0.0, 0.25, 0.0),
            Vec3::ZERO,
            &mut dmg_slide,
            &mut dyn_props,
            &mut next_id,
            &mut f_slide,
            &mut t_slide,
            &mut rep_slide,
        );
        let exp_ft = (1.0 / 720.0) * 0.25 * (1200.0 * 9.81 / 0.03) * 3.0;
        assert!(
            (f_slide.y.abs() - exp_ft).abs() < 2.0,
            "A2-O4-4: resting linear friction must use 1/720 s ({exp_ft:.2} N, NOT 981 N), got {:.2}",
            f_slide.y.abs()
        );

        // 4. `A2-O3-1` + `R1-A2-3`: 10 penetration pushes (8 small + 2 large) cap strictly at 8.
        let mut pushes = vec![Vec3::new(0.01, 0.0, 0.0); 8];
        pushes.push(Vec3::new(0.10, 0.0, 0.0));
        pushes.push(Vec3::new(0.10, 0.0, 0.0));
        let mut cog = Vec3::ZERO;
        apply_retail_penetration_pushes(&pushes, &mut cog);
        assert!(
            (cog.x - 0.01).abs() < 1e-5,
            "A2-O3-1: 8-push cap must ignore pushes[8..10] (expected 0.01, got {})",
            cog.x
        );
    }
}
