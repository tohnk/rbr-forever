//! Analytical 2-bone arm IK, cubic Bezier gear/handbrake reach curves, `InCarShake` spine/head
//! sway, and co-driver `14.133 s` loop wrap for interior rally crew characters.
//!
//! Independently derived from `LocoMotion.dll`:
//! - `0x1001ea00`: `LM_Driver.ini` `[Animation Tangents]` & `[Animation Lengths]` loader
//! - `0x10022b90`: Paired Hand+Elbow cubic Bezier trajectory evaluation
//! - `0x10022e30`: `CLM_CharacterIncarPeople::Update` (left-hand wheel lock + right-arm reach)
//! - `0x10022ce0` -> `0x10022380`: Analytical law-of-cosines 2-bone arm IK solver
//! - `0x10023000`: `CSigIncarShake` clamped spine (`B_spine01`/`B_spine02`) &
//!   head (`B_head`) inertial sway followed by arm IK re-anchoring
//! - `0x1001e360`: `CLM_CharacterCoDriver::Update` (`424/30 = 14.1333332 s` animation loop wrap)
//!
//! Provenance: locomotion_dll:0x1001e360, locomotion_dll:0x1001ea00, locomotion_dll:0x10021ea0, locomotion_dll:0x10022380, locomotion_dll:0x10022b90, locomotion_dll:0x10022ce0, locomotion_dll:0x10023000, locomotion_dll:0x10027190

use std::collections::BTreeMap;

use glam::{Mat4, Quat, Vec3};
use rbr_formats::digidash::LmDriverConfig;
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgs::{SgsCharacter, SgsPosedMesh};

use crate::renderer::DriverAnimInput;
use crate::scene::DriverRigAnchors;

/// Physical full-lock steering wheel half-range (`±270°` = `540°` lock-to-lock, `vehicle.rs:2773`).
pub const PHYSICS_STEER_WHEEL_LOCK_RAD: f32 = 270.0 * std::f32::consts::PI / 180.0;

/// Maps physical steering wheel angle (`±270°`) to exact `LocoMotion.dll!0x10020ad8` visual wheel
/// rotation (`steer_norm * Max Steeringwheel degrees`).
#[must_use]
pub fn visual_steer_wheel_angle_rad(phys_steer_rad: f32, lm: &LmDriverConfig) -> f32 {
    let norm = if phys_steer_rad.is_finite() {
        (phys_steer_rad / PHYSICS_STEER_WHEEL_LOCK_RAD).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let max_rad = lm.max_steeringwheel_deg.clamp(20.0, 270.0).to_radians();
    norm * max_rad
}

/// Exact retail co-driver animation loop wrap period in seconds (`LocoMotion.dll!0x1001e360`,
/// `.rdata:0x1005971c` = `0x41622222` = `424.0 / 30.0 = 14.1333332`).
pub const CODRIVER_LOOP_PERIOD_S: f32 = 424.0 / 30.0;

/// Evaluates a cubic Hermite/Bezier transition curve (`LocoMotion.dll!0x10022b90`) between
/// endpoints `(p0, p1)` with endpoint tangents `(t0, t1)` (in `.sgs` millimeter units matching
/// `Misc/LM_Driver.ini` `[Animation Tangents]`).
///
/// Provenance: locomotion_dll:0x10022b90
#[must_use]
pub fn eval_cubic_bezier_pos(p0: Vec3, t0: Vec3, p1: Vec3, t1: Vec3, u: f32) -> Vec3 {
    let t = if u.is_finite() { u.clamp(0.0, 1.0) } else { 0.0 };
    let omt = 1.0 - t;
    let c1 = p0 + t0 * (1.0 / 3.0);
    let c2 = p1 - t1 * (1.0 / 3.0);
    p0 * (omt * omt * omt)
        + c1 * (3.0 * omt * omt * t)
        + c2 * (3.0 * omt * t * t)
        + p1 * (t * t * t)
}

/// Analytical law-of-cosines 2-bone arm IK solver (`LocoMotion.dll!0x10022ce0` -> `0x10022380`).
///
/// Given `(shoulder, elbow, hand)` current world-space positions, target wrist position
/// `target_hand`, and elbow pole-vector hint `elbow_hint`, returns `(new_elbow, new_hand)` while
/// strictly preserving bone lengths `|new_elbow - shoulder| == |elbow - shoulder|` and
/// `|new_hand - new_elbow| == |hand - elbow|`.
///
/// Provenance: locomotion_dll:0x10022380, locomotion_dll:0x10022ce0
#[must_use]
pub fn solve_two_bone_arm_positions(
    shoulder: Vec3,
    elbow: Vec3,
    hand: Vec3,
    target_hand: Vec3,
    elbow_hint: Vec3,
) -> Option<(Vec3, Vec3)> {
    let l1 = shoulder.distance(elbow);
    let l2 = elbow.distance(hand);
    if !l1.is_finite() || !l2.is_finite() || l1 < 1e-2 || l2 < 1e-2 {
        return None;
    }
    let raw_to_t = target_hand - shoulder;
    let raw_dist = raw_to_t.length();
    if !raw_dist.is_finite() || raw_dist < 1e-4 {
        return None;
    }
    let min_reach = (l1 - l2).abs() + 0.5;
    let max_reach = (l1 + l2 - 0.5).max(min_reach + 1e-3);
    let d = raw_dist.clamp(min_reach, max_reach);
    let to_t = raw_to_t / raw_dist;

    // Project elbow pole hint onto the plane perpendicular to shoulder -> target.
    let proj_perp = |pt: Vec3| -> Option<Vec3> {
        let v = pt - shoulder;
        let perp = v - to_t * v.dot(to_t);
        let len = perp.length();
        (len.is_finite() && len > 1e-3).then(|| perp / len)
    };
    let bend_dir = proj_perp(elbow_hint)
        .or_else(|| proj_perp(elbow))
        .unwrap_or_else(|| {
            let ref_axis = if to_t.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
            to_t.cross(ref_axis).normalize_or(Vec3::Z)
        });

    let cos_a = ((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)).clamp(-1.0, 1.0);
    let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();

    let new_elbow = shoulder + to_t * (l1 * cos_a) + bend_dir * (l1 * sin_a);
    let new_hand = shoulder + to_t * d;
    if !new_elbow.is_finite() || !new_hand.is_finite() {
        return None;
    }
    Some((new_elbow, new_hand))
}

fn find_bone_id(ch: &SgsCharacter, name_lower: &str) -> Option<u32> {
    ch.bones
        .iter()
        .find(|b| b.name_lower == name_lower)
        .map(|b| b.bone_id)
}

fn bone_descendants(ch: &SgsCharacter, root_id: u32) -> Vec<u32> {
    let mut out = vec![root_id];
    let mut i = 0;
    while i < out.len() {
        let cur = out[i];
        i += 1;
        for b in &ch.bones {
            if b.parent_id == cur && !out.contains(&b.bone_id) {
                out.push(b.bone_id);
            }
        }
    }
    out
}

fn safe_rotation_arc(from: Vec3, to: Vec3) -> Quat {
    let a = from.normalize_or_zero();
    let b = to.normalize_or_zero();
    if a.length_squared() < 0.5 || b.length_squared() < 0.5 {
        return Quat::IDENTITY;
    }
    let dot = a.dot(b).clamp(-1.0, 1.0);
    if dot > 0.99999 {
        return Quat::IDENTITY;
    }
    if dot < -0.99999 {
        let ortho = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let axis = a.cross(ortho).normalize_or(Vec3::Z);
        return Quat::from_axis_angle(axis, std::f32::consts::PI);
    }
    Quat::from_rotation_arc(a, b)
}

/// Applies analytical 2-bone arm IK directly to a character's resolved bone world matrices
/// (`LocoMotion.dll!0x10022ce0` -> `0x10022380`), preserving forearm child wrist & finger meshes.
fn apply_arm_ik_to_worlds(
    ch: &SgsCharacter,
    worlds: &mut BTreeMap<u32, [[f32; 4]; 4]>,
    arm_bones: [&str; 3],
    target_hand_pos: Vec3,
    target_hand_rot: Option<Quat>,
    elbow_hint: Vec3,
) {
    let [upper_name, lower_name, hand_name] = arm_bones;
    let (Some(u_id), Some(f_id), Some(h_id)) = (
        find_bone_id(ch, upper_name),
        find_bone_id(ch, lower_name),
        find_bone_id(ch, hand_name),
    ) else {
        return;
    };
    let (Some(&u_raw), Some(&f_raw), Some(&h_raw)) =
        (worlds.get(&u_id), worlds.get(&f_id), worlds.get(&h_id))
    else {
        return;
    };
    let m_u = Mat4::from_cols_array_2d(&u_raw);
    let m_f = Mat4::from_cols_array_2d(&f_raw);
    let m_h = Mat4::from_cols_array_2d(&h_raw);

    let s = m_u.w_axis.truncate();
    let e = m_f.w_axis.truncate();
    let h = m_h.w_axis.truncate();

    let Some((e_new, h_new)) = solve_two_bone_arm_positions(s, e, h, target_hand_pos, elbow_hint)
    else {
        return;
    };

    // 1. Rotate upper arm about shoulder `s` so `e` aligns with `e_new`.
    let q1 = safe_rotation_arc(e - s, e_new - s);
    let delta_u = Mat4::from_translation(s) * Mat4::from_quat(q1) * Mat4::from_translation(-s);
    let m_u_new = delta_u * m_u;
    let m_f_mid = delta_u * m_f;
    let m_h_mid = delta_u * m_h;
    let h_mid = m_h_mid.w_axis.truncate();

    // 2. Rotate forearm about `e_new` so `h_mid` aligns with `h_new`.
    let q2 = safe_rotation_arc(h_mid - e_new, h_new - e_new);
    let delta_f =
        Mat4::from_translation(e_new) * Mat4::from_quat(q2) * Mat4::from_translation(-e_new);
    let m_f_new = delta_f * m_f_mid;
    let m_h_after_arm = delta_f * m_h_mid;

    let delta_arm = delta_f * delta_u;
    worlds.insert(u_id, m_u_new.to_cols_array_2d());
    worlds.insert(f_id, m_f_new.to_cols_array_2d());

    // 3. Re-anchor hand + wrist + finger subtree cleanly onto `h_new` with optional target rotation,
    //    and transform intermediate forearm twist bones (`B_hand rotation L/R` in `richard.sgs`,
    //    which skin 15 wrist/sleeve vertices per arm!) by `delta_arm` + half axial wrist twist (`D4-2`).
    let hand_desc = bone_descendants(ch, h_id);
    let desired_h = if let Some(rot) = target_hand_rot {
        let (scale, _, _) = m_h.to_scale_rotation_translation();
        let safe_scale = if scale.is_finite() && scale.length_squared() > 1e-6 {
            scale
        } else {
            Vec3::ONE
        };
        Mat4::from_scale_rotation_translation(safe_scale, rot, h_new)
    } else {
        let mut out = m_h_after_arm;
        out.w_axis = h_new.extend(1.0);
        out
    };
    let forearm_axis = (h_new - e_new).normalize_or_zero();
    let half_twist_mat = if target_hand_rot.is_some() && forearm_axis.length_squared() > 0.5 {
        let (_, r_arm, _) = m_h_after_arm.to_scale_rotation_translation();
        let (_, r_des, _) = desired_h.to_scale_rotation_translation();
        let q_rel = r_des * r_arm.conjugate();
        // Swing-twist decomposition: extract axial twist around `forearm_axis` and apply half
        // (guarded against 180 deg perpendicular wrist swing where `q_twist` has zero norm — `D4-R2-2`).
        let proj = forearm_axis * Vec3::new(q_rel.x, q_rel.y, q_rel.z).dot(forearm_axis);
        let q_raw = Quat::from_xyzw(proj.x, proj.y, proj.z, q_rel.w);
        let q_twist = if q_raw.length_squared() > 1e-8 {
            q_raw.normalize()
        } else {
            Quat::IDENTITY
        };
        let q_half = Quat::IDENTITY.slerp(q_twist, 0.5);
        Mat4::from_translation(e_new) * Mat4::from_quat(q_half) * Mat4::from_translation(-e_new)
    } else {
        Mat4::IDENTITY
    };
    for desc_id in bone_descendants(ch, f_id) {
        if desc_id == f_id || hand_desc.contains(&desc_id) {
            continue;
        }
        if let Some(&orig_raw) = worlds.get(&desc_id) {
            let orig = Mat4::from_cols_array_2d(&orig_raw);
            worlds.insert(
                desc_id,
                (half_twist_mat * delta_arm * orig).to_cols_array_2d(),
            );
        }
    }
    let delta_h = if m_h.determinant().abs() > 1e-8 {
        desired_h * m_h.inverse()
    } else {
        Mat4::from_translation(h_new - h)
    };
    for desc_id in hand_desc {
        if let Some(&orig_raw) = worlds.get(&desc_id) {
            let orig = Mat4::from_cols_array_2d(&orig_raw);
            worlds.insert(desc_id, (delta_h * orig).to_cols_array_2d());
        }
    }
}

/// Applies clamped `CSigIncarShake` inertial sway (`LocoMotion.dll!0x10023000`)
/// to `B_spine01`, `B_spine02`, and `B_head` in **character world space** (`+X = left`, `+Y = up`,
/// `-Z = forward`, `+Z = backward` in `richard.sgs`/`robert.sgs`), conjugated into each bone's
/// parent frame so permuted 3ds Max bone-local axes never cross-couple braking into head yaw or
/// cornering into forward pitch (`D4-3`).
///
/// `shake_accel_local = [lat_g, vert_g, long_g]` (clamped to `[-2.5, 2.5]` g):
/// - Braking (`long_g < 0`) pitches spine/head forward (`-Z`, `Rx < 0`) with `0` sideways/yaw drift.
/// - Leftward acceleration (`lat_g > 0`, centrifugal push right `-X`) leans spine/head right (`-X`,
///   `Rz > 0`) with `0` forward lunge.
pub fn apply_incar_shake_to_locals(
    ch: &SgsCharacter,
    locals: &mut BTreeMap<u32, [[f32; 4]; 4]>,
    shake_accel_local: [f32; 3],
) {
    let lat_g = if shake_accel_local[0].is_finite() {
        shake_accel_local[0].clamp(-2.5, 2.5)
    } else {
        0.0
    };
    let vert_g = if shake_accel_local[1].is_finite() {
        shake_accel_local[1].clamp(-2.5, 2.5)
    } else {
        0.0
    };
    let long_g = if shake_accel_local[2].is_finite() {
        shake_accel_local[2].clamp(-2.5, 2.5)
    } else {
        0.0
    };
    if lat_g.abs() < 1e-4 && vert_g.abs() < 1e-4 && long_g.abs() < 1e-4 {
        return;
    }

    // Retail clamped sway angles (`0x10023000`): spine absorbs lean & pitch, head lags slightly further.
    let bones_and_weights: [(&str, f32, f32); 3] = [
        ("b_spine01", 0.35, 8.0f32.to_radians()),
        ("b_spine02", 0.40, 10.0f32.to_radians()),
        ("b_head", 0.65, 15.0f32.to_radians()),
    ];
    for (bone_name, weight, max_rad) in bones_and_weights {
        let Some(bone) = ch.bones.iter().find(|b| b.name_lower == bone_name) else {
            continue;
        };
        let id = bone.bone_id;
        let Some(&orig_raw) = locals.get(&id) else {
            continue;
        };
        // Resolve current parent world orientation top-down (`b_spine01 -> b_spine02 -> b_head`)
        // so the character-world rotation `q_world` conjugates cleanly into `parent`'s frame.
        let cur_worlds = ch.resolve_world_matrices_from_locals(locals);
        let p_rot = cur_worlds
            .get(&bone.parent_id)
            .map(|raw| {
                let (_, q, _) = Mat4::from_cols_array_2d(raw).to_scale_rotation_translation();
                if q.is_finite() && q.length_squared() > 0.5 {
                    q.normalize()
                } else {
                    Quat::IDENTITY
                }
            })
            .unwrap_or(Quat::IDENTITY);

        // Character world space (`+X = left, +Y = up, -Z = forward`):
        // - `Rx(pitch)` tilts `+Y` toward `+Z` (`pitch < 0` on braking -> pitches forward `-Z`).
        // - `Rz(roll)` tilts `+Y` toward `-X` (`roll > 0` on `+lat_g` -> leans right `-X`).
        let pitch_world = ((long_g * 0.14 + vert_g * 0.06) * weight).clamp(-max_rad, max_rad);
        let roll_world = (lat_g * 0.16 * weight).clamp(-max_rad, max_rad);
        let q_world = Quat::from_rotation_z(roll_world) * Quat::from_rotation_x(pitch_world);
        let q_local = (p_rot.conjugate() * q_world * p_rot).normalize();

        let orig = Mat4::from_cols_array_2d(&orig_raw);
        let trans = orig.w_axis;
        let mut adjusted = orig;
        adjusted.w_axis = Vec3::ZERO.extend(1.0);
        adjusted = Mat4::from_quat(q_local) * adjusted;
        adjusted.w_axis = trans;
        locals.insert(id, adjusted.to_cols_array_2d());
    }
}

/// Applies exact retail `CPassenger` 2-body car-local displacements `(torso_pos_vf, head_pos_vf)`
/// (`RBR!0x00523210` `CSigIncarShake` -> `LocoMotion.dll!0x10023000` / `0x10022f20`, clamped to
/// `[-0.2, +0.2]`) across the 5-bone spine/neck/head chain plus damped pelvis translation in
/// character world space (`+X` left, `+Y` up, `-Z` forward); hands are subsequently re-anchored
/// by 2-bone arm IK.
///
/// Provenance: rbr_sse_non4gb:0x00523210, locomotion_dll:0x10022230, locomotion_dll:0x10022f20, locomotion_dll:0x10023000
pub fn apply_passenger_gforce_shake_to_locals(
    ch: &SgsCharacter,
    locals: &mut BTreeMap<u32, [[f32; 4]; 4]>,
    torso_pos_vf: Vec3,
    head_pos_vf: Vec3,
) {
    if !torso_pos_vf.is_finite() || !head_pos_vf.is_finite() {
        return;
    }
    let torso = torso_pos_vf.clamp(Vec3::splat(-0.2), Vec3::splat(0.2));
    let head = head_pos_vf.clamp(Vec3::splat(-0.2), Vec3::splat(0.2));
    if torso.length_squared() < 1e-8 && head.length_squared() < 1e-8 {
        return;
    }

    // 1. Damped pelvis linear shift (`LocoMotion!0x10022f20`): map car-local `_VF`
    //    `(+X left, -Y fwd, +Z up)` into character space `(+X left, +Y up, -Z fwd)`.
    let pelvis_shift_char = Vec3::new(torso.x, torso.z, torso.y) * 0.35;
    if let Some(pelvis) = ch.bones.iter().find(|b| {
        matches!(
            b.name_lower.as_str(),
            "b_pelvis" | "pelvis" | "bip01 pelvis" | "b_hips"
        )
    }) && let Some(&orig_raw) = locals.get(&pelvis.bone_id)
    {
        let mut mat = Mat4::from_cols_array_2d(&orig_raw);
        let cur_worlds = ch.resolve_world_matrices_from_locals(locals);
        let p_rot = cur_worlds
            .get(&pelvis.parent_id)
            .map(|raw| {
                let (_, q, _) = Mat4::from_cols_array_2d(raw).to_scale_rotation_translation();
                if q.is_finite() && q.length_squared() > 0.5 {
                    q.normalize()
                } else {
                    Quat::IDENTITY
                }
            })
            .unwrap_or(Quat::IDENTITY);
        let local_delta = p_rot.conjugate() * pelvis_shift_char;
        mat.w_axis = (mat.w_axis.truncate() + local_delta).extend(1.0);
        locals.insert(pelvis.bone_id, mat.to_cols_array_2d());
    }

    // 2. 5-bone spine/neck/head inertial lean chain (`LocoMotion!0x10023000`, `[ebx+0x240..+0x250]`):
    //    distribute torso deflection progressively across lower/mid/upper spine and relative
    //    head-minus-torso deflection across neck + head.
    let head_rel = head - torso * 0.45;
    let chain: [(&[&str], Vec3, f32, f32); 5] = [
        (&["b_spine", "spine", "bip01 spine"], torso, 0.28, 6.0f32.to_radians()),
        (&["b_spine01", "b_spine1", "spine1", "bip01 spine1"], torso, 0.34, 8.0f32.to_radians()),
        (&["b_spine02", "b_spine2", "spine2", "bip01 spine2"], torso, 0.38, 10.0f32.to_radians()),
        (&["b_neck", "neck", "bip01 neck"], head_rel, 0.42, 12.0f32.to_radians()),
        (&["b_head", "head", "bip01 head"], head_rel, 0.58, 16.0f32.to_radians()),
    ];
    for (aliases, disp_vf, weight, max_rad) in chain {
        let Some(bone) = ch
            .bones
            .iter()
            .find(|b| aliases.iter().any(|&a| b.name_lower == a))
        else {
            continue;
        };
        let id = bone.bone_id;
        let Some(&orig_raw) = locals.get(&id) else {
            continue;
        };
        let cur_worlds = ch.resolve_world_matrices_from_locals(locals);
        let p_rot = cur_worlds
            .get(&bone.parent_id)
            .map(|raw| {
                let (_, q, _) = Mat4::from_cols_array_2d(raw).to_scale_rotation_translation();
                if q.is_finite() && q.length_squared() > 0.5 {
                    q.normalize()
                } else {
                    Quat::IDENTITY
                }
            })
            .unwrap_or(Quat::IDENTITY);
        let roll_world = (-disp_vf.x * 4.5 * weight).clamp(-max_rad, max_rad);
        let pitch_world = ((disp_vf.y * 4.5 + disp_vf.z * 1.5) * weight).clamp(-max_rad, max_rad);
        let q_world = Quat::from_rotation_z(roll_world) * Quat::from_rotation_x(pitch_world);
        let q_local = (p_rot.conjugate() * q_world * p_rot).normalize();
        let orig = Mat4::from_cols_array_2d(&orig_raw);
        let trans = orig.w_axis;
        let mut adjusted = orig;
        adjusted.w_axis = Vec3::ZERO.extend(1.0);
        adjusted = Mat4::from_quat(q_local) * adjusted;
        adjusted.w_axis = trans;
        locals.insert(id, adjusted.to_cols_array_2d());
    }
}

/// Evaluates the full interior driver pose with:
/// 1. Base steering-wheel pose normalized across the full `±270°` steering lock (`LocoMotion.dll!0x10020ad8`)
///    plus rigid rim-anchored steering-hand tracking when car wheel anchors are provided (`D4-12`),
/// 2. Shifting/handbrake arm cubic Bezier transition using `Misc/LM_Driver.ini` `[Animation Tangents]`
///    & `[Animation Lengths]` (`LocoMotion.dll!0x1001ea00`, `0x10022b90`), targeting car-authored
///    `D_hand R_gear` / `D_hand R_handbrake` dummies (and using the LEFT arm on RHD cars like
///    `MAZDA_323_BFMR` while locking the RIGHT hand to the wheel — `D4-12`),
/// 3. `CSigIncarShake` spine/head inertial sway (`LocoMotion.dll!0x10023000`),
/// 4. Analytical 2-bone arm IK (`LocoMotion.dll!0x10022ce0` -> `0x10022380`) anchoring BOTH hands.
///
/// Provenance: locomotion_dll:0x10022e30, locomotion_dll:0x10022380, locomotion_dll:0x10023000, locomotion_dll:0x10020ad8
#[must_use]
pub fn evaluate_driver_pose_with_ik(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    lm: &LmDriverConfig,
    drv: DriverAnimInput,
    anchors: Option<&DriverRigAnchors>,
    scale: f32,
) -> Vec<SgsPosedMesh> {
    evaluate_driver_pose_with_ik_and_passenger(ch, anim, lm, drv, anchors, scale, None)
}

/// Evaluates the interior driver pose with steering/gear/handbrake arm IK plus optional
/// retail 2-body `CPassenger` car-local G-force displacements `(torso_pos_vf, head_pos_vf)`
/// (`RBR!0x00523210` -> `LocoMotion.dll!0x10023000`).
#[must_use]
pub fn evaluate_driver_pose_with_ik_and_passenger(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    lm: &LmDriverConfig,
    drv: DriverAnimInput,
    anchors: Option<&DriverRigAnchors>,
    scale: f32,
    passenger_vf: Option<(Vec3, Vec3)>,
) -> Vec<SgsPosedMesh> {
    let worlds = evaluate_driver_bone_worlds_with_ik_and_passenger(
        ch,
        anim,
        lm,
        drv,
        anchors,
        scale,
        passenger_vf,
    );
    ch.skin_pose_from_bone_worlds(&worlds, scale)
}

#[cfg_attr(not(test), allow(dead_code))]
fn evaluate_driver_bone_worlds_with_ik(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    lm: &LmDriverConfig,
    drv: DriverAnimInput,
    anchors: Option<&DriverRigAnchors>,
    scale: f32,
) -> BTreeMap<u32, [[f32; 4]; 4]> {
    evaluate_driver_bone_worlds_with_ik_and_passenger(ch, anim, lm, drv, anchors, scale, None)
}

fn evaluate_driver_bone_worlds_with_ik_and_passenger(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    lm: &LmDriverConfig,
    drv: DriverAnimInput,
    anchors: Option<&DriverRigAnchors>,
    scale: f32,
    passenger_vf: Option<(Vec3, Vec3)>,
) -> BTreeMap<u32, [[f32; 4]; 4]> {
    let safe_scale = if scale.is_finite() && scale > 1e-6 {
        scale
    } else {
        0.001
    };
    let norm_steer = if drv.steer_wheel_angle_rad.is_finite() {
        (drv.steer_wheel_angle_rad / PHYSICS_STEER_WHEEL_LOCK_RAD).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let visual_steer_rad = visual_steer_wheel_angle_rad(drv.steer_wheel_angle_rad, lm);
    let center_t = lm.frame_normal / 30.0;
    let steer_t = (center_t - norm_steer * center_t).clamp(0.0, center_t * 2.0);

    // 1. Evaluate base steering pose across full `±270°` steering sweep (`LocoMotion.dll!0x10020ad8`).
    let mut locals = ch.evaluate_bone_local_matrices_by_id(anim, steer_t, false);
    let base_worlds = ch.resolve_world_matrices_from_locals(&locals);

    let get_world = |worlds: &BTreeMap<u32, [[f32; 4]; 4]>, name: &str| -> Option<Mat4> {
        let id = find_bone_id(ch, name)?;
        worlds.get(&id).map(Mat4::from_cols_array_2d)
    };
    let mut hand_l_base = get_world(&base_worlds, "b_hand l");
    let elbow_l_base = get_world(&base_worlds, "b_lower arm l").map(|m| m.w_axis.truncate());
    let mut hand_r_base = get_world(&base_worlds, "b_hand r");
    let elbow_r_base = get_world(&base_worlds, "b_lower arm r").map(|m| m.w_axis.truncate());

    // When car steering-wheel hub & axis are available (`D4-12`), rigidly rotate the neutral
    // frame-5 steering hands by exact `-visual_steer_rad` (`LocoMotion.dll!0x10020d03`) so both
    // hands stay glued to the rotating wheel rim at every steering angle!
    let mut rim_anchored = false;
    if let Some(anc) = anchors
        && let (Some(wc_m), Some(wa)) = (anc.wheel_center_local_m, anc.wheel_axis_local)
        && wc_m.is_finite()
        && wa.length_squared() > 0.5
    {
        let neutral_worlds = ch.evaluate_bone_world_matrices_by_id(anim, center_t, false);
        let wc = wc_m / safe_scale;
        let rim_rot = Quat::from_axis_angle(wa.normalize(), -visual_steer_rad);
        let rotate_hand = |m: Mat4| -> Mat4 {
            let (s, r, p) = m.to_scale_rotation_translation();
            let p_rot = wc + rim_rot * (p - wc);
            Mat4::from_scale_rotation_translation(s, (rim_rot * r).normalize(), p_rot)
        };
        if let Some(hl_n) = get_world(&neutral_worlds, "b_hand l") {
            hand_l_base = Some(rotate_hand(hl_n));
            rim_anchored = true;
        }
        if let Some(hr_n) = get_world(&neutral_worlds, "b_hand r") {
            hand_r_base = Some(rotate_hand(hr_n));
            rim_anchored = true;
        }
    }

    let is_rhd = anchors.is_some_and(|a| a.is_rhd);
    let (wheel_bones, reach_bones, wheel_hand_base, wheel_elbow_base, reach_hand_base, reach_elbow_base) =
        if is_rhd {
            (
                ["b_upper arm r", "b_lower arm r", "b_hand r"],
                ["b_upper arm l", "b_lower arm l", "b_hand l"],
                hand_r_base,
                elbow_r_base,
                hand_l_base,
                elbow_l_base,
            )
        } else {
            (
                ["b_upper arm l", "b_lower arm l", "b_hand l"],
                ["b_upper arm r", "b_lower arm r", "b_hand r"],
                hand_l_base,
                elbow_l_base,
                hand_r_base,
                elbow_r_base,
            )
        };

    let reach_shoulder = get_world(&base_worlds, reach_bones[0]).map(|m| m.w_axis.truncate());
    let mirror_x_if_rhd = |v: Vec3| -> Vec3 {
        if is_rhd {
            Vec3::new(-v.x, v.y, v.z)
        } else {
            v
        }
    };
    let resolve_car_anchor = |opt_m: Option<Vec3>| -> Option<Vec3> {
        let p_sgs = opt_m? / safe_scale;
        if !p_sgs.is_finite() {
            return None;
        }
        if let Some(sh) = reach_shoulder {
            let d = sh.distance(p_sgs);
            if !(150.0..=850.0).contains(&d) {
                return None;
            }
        }
        Some(p_sgs)
    };

    // 2. Determine shifting/handbrake arm Bezier target (`0x10022b90`), honoring car-authored
    //    `D_hand R_gear` / `D_hand R_handbrake` anchors & RHD left-arm layout (`D4-12`).
    let mut reach_target: Option<(Vec3, Option<Quat>, Vec3)> = None;
    if drv.handbrake_01 > 0.05 {
        let a = ((drv.handbrake_01 - 0.05) / 0.95).clamp(0.0, 1.0);
        let reach_len = lm.len_steer_to_handbrake.max(0.05);
        let pull_len = lm.len_handbrake_to_pulled.max(0.05);
        let split = reach_len / (reach_len + pull_len);

        let hb_start_w = ch.evaluate_bone_world_matrices_by_id(
            anim,
            lm.frame_handbrake / 30.0,
            false,
        );
        let hb_pulled_w = ch.evaluate_bone_world_matrices_by_id(
            anim,
            lm.frame_handbrake_pulled / 30.0,
            false,
        );
        if let (Some(h_steer), Some(e_steer), Some(h_hb), Some(e_hb), Some(h_pull), Some(e_pull)) = (
            reach_hand_base,
            reach_elbow_base,
            get_world(&hb_start_w, "b_hand r"),
            get_world(&hb_start_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
            get_world(&hb_pulled_w, "b_hand r"),
            get_world(&hb_pulled_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
        ) {
            let (_, rot_steer, pos_steer) = h_steer.to_scale_rotation_translation();
            let (_, rot_hb, sga_pos_hb) = h_hb.to_scale_rotation_translation();
            let (_, rot_pull, sga_pos_pull) = h_pull.to_scale_rotation_translation();
            let base_hb = mirror_x_if_rhd(sga_pos_hb);
            let pull_delta = mirror_x_if_rhd(sga_pos_pull - sga_pos_hb);
            let pos_hb = resolve_car_anchor(anchors.and_then(|anc| anc.handbrake_pos_local_m))
                .unwrap_or(base_hb);
            let pos_pull = pos_hb + pull_delta;
            let anchor_shift = pos_hb - base_hb;
            let e_hb_adj = mirror_x_if_rhd(e_hb) + anchor_shift * 0.5;
            let e_pull_adj = mirror_x_if_rhd(e_pull) + anchor_shift * 0.5;

            let t_hand_from = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_from_steer));
            let t_elbow_from = mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_from_steer));
            let t_hb_to_steer = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_handbrake_to_steer));
            let t_elbow_hb_to_steer =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_handbrake_to_steer));
            let t_hb_to_pull = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_handbrake_to_pulled));
            let t_pull_to_hb = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_pulled_to_handbrake));
            let t_elbow_hb_to_pull =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_handbrake_to_pulled));
            let t_elbow_pull_to_hb =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_pulled_to_handbrake));

            let (pos, rot, elbow_hint) = if a <= split {
                let u = (a / split.max(1e-4)).clamp(0.0, 1.0);
                // Exact `LocoMotion.dll!0x1001fca9..0x1001fcc0`: pass `Hand/Elbow From Handbrake
                // to Steeringwheel` unnegated into Hermite `m1`, matching gearshift `0x1001f44b`.
                (
                    eval_cubic_bezier_pos(pos_steer, t_hand_from, pos_hb, t_hb_to_steer, u),
                    (!is_rhd).then(|| rot_steer.slerp(rot_hb, u)),
                    eval_cubic_bezier_pos(e_steer, t_elbow_from, e_hb_adj, t_elbow_hb_to_steer, u),
                )
            } else {
                let u = ((a - split) / (1.0 - split).max(1e-4)).clamp(0.0, 1.0);
                // Exact `LocoMotion.dll!0x100200fe..0x10020111`: evaluate full INI cubic Hermite
                // splines for both hand and elbow during handbrake pull.
                (
                    eval_cubic_bezier_pos(pos_hb, t_hb_to_pull, pos_pull, t_pull_to_hb, u),
                    (!is_rhd).then(|| rot_hb.slerp(rot_pull, u)),
                    eval_cubic_bezier_pos(
                        e_hb_adj,
                        t_elbow_hb_to_pull,
                        e_pull_adj,
                        t_elbow_pull_to_hb,
                        u,
                    ),
                )
            };
            reach_target = Some((pos, rot, elbow_hint));
        }
    } else if drv.gear_shift_timer_s > 0.0 {
        let reach_len = lm.len_steer_to_gear.max(0.05);
        let push_len = lm.len_gear_to_pushed.max(0.05);
        let total_dur = (reach_len * 2.0 + push_len).max(0.25);
        let elapsed = (total_dur - drv.gear_shift_timer_s).clamp(0.0, total_dur);

        let gear_w = ch.evaluate_bone_world_matrices_by_id(anim, lm.frame_gear / 30.0, false);
        let pushed_w =
            ch.evaluate_bone_world_matrices_by_id(anim, lm.frame_gear_pushed / 30.0, false);
        if let (Some(h_steer), Some(e_steer), Some(h_gear), Some(e_gear), Some(h_push), Some(e_push)) = (
            reach_hand_base,
            reach_elbow_base,
            get_world(&gear_w, "b_hand r"),
            get_world(&gear_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
            get_world(&pushed_w, "b_hand r"),
            get_world(&pushed_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
        ) {
            let (_, rot_steer, pos_steer) = h_steer.to_scale_rotation_translation();
            let (_, rot_gear, sga_pos_gear) = h_gear.to_scale_rotation_translation();
            let (_, rot_push, sga_pos_push) = h_push.to_scale_rotation_translation();
            let base_gear = mirror_x_if_rhd(sga_pos_gear);
            let push_delta = mirror_x_if_rhd(sga_pos_push - sga_pos_gear);
            let pos_gear = resolve_car_anchor(anchors.and_then(|anc| anc.gear_pos_local_m))
                .unwrap_or(base_gear);
            let pos_push = pos_gear + push_delta;
            let anchor_shift = pos_gear - base_gear;
            let e_gear_adj = mirror_x_if_rhd(e_gear) + anchor_shift * 0.5;
            let e_push_adj = mirror_x_if_rhd(e_push) + anchor_shift * 0.5;

            let t_hand_from = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_from_steer));
            let t_elbow_from = mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_from_steer));
            let t_gear_to_steer = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_gear_to_steer));
            let t_elbow_gear_to_steer =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_gear_to_steer));
            let t_gear_to_push = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_gear_to_pushed));
            let t_push_to_gear = mirror_x_if_rhd(Vec3::from(lm.tangent_hand_pushed_to_gear));
            let t_elbow_gear_to_push =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_gear_to_pushed));
            let t_elbow_push_to_gear =
                mirror_x_if_rhd(Vec3::from(lm.tangent_elbow_pushed_to_gear));

            // Exact `LocoMotion.dll!0x10022b90..0x10022c3a` (`D4-7`): pass `t_gear_to_steer`
            // unnegated on outbound (`c1 = p0 + (0,0,+100)`, `c2 = p1 - (0,0,-100) = p1 + (0,0,+100)`
            // arcing `+75 mm` back past the steering wheel rim!) and evaluate return at `1.0 - u`
            // on the exact same curve (`0x10022bd8`).
            let (pos, rot, elbow_hint) = if elapsed <= reach_len {
                let u = (elapsed / reach_len).clamp(0.0, 1.0);
                (
                    eval_cubic_bezier_pos(pos_steer, t_hand_from, pos_gear, t_gear_to_steer, u),
                    (!is_rhd).then(|| rot_steer.slerp(rot_gear, u)),
                    eval_cubic_bezier_pos(
                        e_steer,
                        t_elbow_from,
                        e_gear_adj,
                        t_elbow_gear_to_steer,
                        u,
                    ),
                )
            } else if elapsed <= reach_len + push_len {
                let u = ((elapsed - reach_len) / push_len).clamp(0.0, 1.0);
                let tri = if u <= 0.5 { u * 2.0 } else { (1.0 - u) * 2.0 };
                // Exact `LocoMotion.dll!0x1001f866..0x1001f879`: evaluate full INI cubic Hermite
                // splines for both hand and elbow during gear push.
                (
                    eval_cubic_bezier_pos(
                        pos_gear,
                        t_gear_to_push,
                        pos_push,
                        t_push_to_gear,
                        tri,
                    ),
                    (!is_rhd).then(|| rot_gear.slerp(rot_push, tri)),
                    eval_cubic_bezier_pos(
                        e_gear_adj,
                        t_elbow_gear_to_push,
                        e_push_adj,
                        t_elbow_push_to_gear,
                        tri,
                    ),
                )
            } else {
                let u = ((elapsed - reach_len - push_len) / reach_len).clamp(0.0, 1.0);
                let rev_u = 1.0 - u;
                (
                    eval_cubic_bezier_pos(
                        pos_steer,
                        t_hand_from,
                        pos_gear,
                        t_gear_to_steer,
                        rev_u,
                    ),
                    (!is_rhd).then(|| rot_gear.slerp(rot_steer, u)),
                    eval_cubic_bezier_pos(
                        e_steer,
                        t_elbow_from,
                        e_gear_adj,
                        t_elbow_gear_to_steer,
                        rev_u,
                    ),
                )
            };
            reach_target = Some((pos, rot, elbow_hint));
        }
    }

    // 3. Apply `CSigIncarShake` spine & head inertial sway (`0x10023000`) and
    //    re-resolve world matrices before arm IK so shoulders shift realistically while hands stay locked.
    let has_shake = if let Some((torso_vf, head_vf)) = passenger_vf
        && (torso_vf.length_squared() > 1e-8 || head_vf.length_squared() > 1e-8)
    {
        apply_passenger_gforce_shake_to_locals(ch, &mut locals, torso_vf, head_vf);
        true
    } else {
        let legacy_shake = drv.shake_accel_local.iter().any(|v| v.is_finite() && v.abs() > 1e-4);
        if legacy_shake {
            apply_incar_shake_to_locals(ch, &mut locals, drv.shake_accel_local);
        }
        legacy_shake
    };
    let mut worlds = if has_shake {
        ch.resolve_world_matrices_from_locals(&locals)
    } else {
        base_worlds
    };

    // 4. Re-anchor the wheel-holding hand (left on LHD, right on RHD) onto the steering rim.
    if (has_shake || rim_anchored)
        && let (Some(hw), Some(ew)) = (wheel_hand_base, wheel_elbow_base)
    {
        let (_, rot_w, pos_w) = hw.to_scale_rotation_translation();
        apply_arm_ik_to_worlds(ch, &mut worlds, wheel_bones, pos_w, Some(rot_w), ew);
    }

    // 5. Solve shifting/handbrake arm onto Bezier target OR lock onto steering rim.
    if let Some((pos_r, rot_r, elbow_r)) = reach_target {
        apply_arm_ik_to_worlds(ch, &mut worlds, reach_bones, pos_r, rot_r, elbow_r);
    } else if (has_shake || rim_anchored)
        && let (Some(hr), Some(er)) = (reach_hand_base, reach_elbow_base)
    {
        let (_, rot_r, pos_r) = hr.to_scale_rotation_translation();
        apply_arm_ik_to_worlds(ch, &mut worlds, reach_bones, pos_r, Some(rot_r), er);
    }

    worlds
}

/// Evaluates the interior co-driver pose with retail `14.133 s` loop wrap (`LocoMotion.dll!0x1001e360`)
/// and shared `CSigIncarShake` spine/head sway (`LocoMotion.dll!0x10023000`).
///
/// Provenance: locomotion_dll:0x1001e360, locomotion_dll:0x10023000
#[must_use]
pub fn evaluate_codriver_pose_with_shake(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    elapsed_s: f32,
    time_offset_s: f32,
    drv: DriverAnimInput,
    scale: f32,
) -> Vec<SgsPosedMesh> {
    evaluate_codriver_pose_with_passenger(ch, anim, elapsed_s, time_offset_s, drv, scale, None)
}

/// Evaluates the co-driver pose gated by Stage A/B [`rbr_formats::FidelityMode`] (`STAGE-B-S2-4`):
/// - Stage A (`AuthenticNgp75`): suppresses both 2-body `CPassenger` and fallback `shake_accel_local`
///   to match retail `RBR!0x00523210` hardcoding `car_id = 0` (leaving co-driver unshaken).
/// - Stage B (`StageBEnhanced`): restores live co-driver interior G-force shake (`0x10023000`).
///
/// Provenance: rbr_sse_non4gb:0x00523210, locomotion_dll:0x1001e360, locomotion_dll:0x10023000
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn evaluate_codriver_pose_with_fidelity(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    elapsed_s: f32,
    time_offset_s: f32,
    drv: DriverAnimInput,
    scale: f32,
    passenger_vf: Option<(Vec3, Vec3)>,
    fidelity_mode: rbr_formats::FidelityMode,
) -> Vec<SgsPosedMesh> {
    if fidelity_mode.fixes_passenger_proper_accel_and_codriver_shake() {
        evaluate_codriver_pose_with_passenger(
            ch,
            anim,
            elapsed_s,
            time_offset_s,
            drv,
            scale,
            passenger_vf,
        )
    } else {
        let mut no_shake = drv;
        no_shake.shake_accel_local = [0.0; 3];
        evaluate_codriver_pose_with_passenger(
            ch,
            anim,
            elapsed_s,
            time_offset_s,
            no_shake,
            scale,
            None,
        )
    }
}

/// Evaluates the co-driver pose with optional 2-body `CPassenger` car-local G-force displacements
/// `(torso_pos_vf, head_pos_vf)` (`RBR!0x00523210` -> `LocoMotion.dll!0x10023000`).
pub fn evaluate_codriver_pose_with_passenger(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    elapsed_s: f32,
    time_offset_s: f32,
    drv: DriverAnimInput,
    scale: f32,
    passenger_vf: Option<(Vec3, Vec3)>,
) -> Vec<SgsPosedMesh> {
    let raw_t = if elapsed_s.is_finite() { elapsed_s } else { 0.0 }
        + if time_offset_s.is_finite() { time_offset_s } else { 0.0 };
    let wrapped_t = raw_t.rem_euclid(CODRIVER_LOOP_PERIOD_S);
    let mut locals = ch.evaluate_bone_local_matrices_by_id(anim, wrapped_t, true);
    if let Some((torso_vf, head_vf)) = passenger_vf
        && (torso_vf.length_squared() > 1e-8 || head_vf.length_squared() > 1e-8)
    {
        apply_passenger_gforce_shake_to_locals(ch, &mut locals, torso_vf, head_vf);
    } else {
        let has_shake = drv.shake_accel_local.iter().any(|v| v.is_finite() && v.abs() > 1e-4);
        if has_shake {
            apply_incar_shake_to_locals(ch, &mut locals, drv.shake_accel_local);
        }
    }
    let worlds = ch.resolve_world_matrices_from_locals(&locals);
    ch.skin_pose_from_bone_worlds(&worlds, scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytical_two_bone_arm_ik_preserves_lengths_and_reaches_target() {
        let shoulder = Vec3::new(0.0, 0.0, 0.0);
        let elbow = Vec3::new(0.0, -300.0, 0.0);
        let hand = Vec3::new(0.0, -300.0, 280.0);
        let l1 = shoulder.distance(elbow);
        let l2 = elbow.distance(hand);

        let target = Vec3::new(120.0, -180.0, 320.0);
        let hint = Vec3::new(60.0, -350.0, 80.0);
        let (e_new, h_new) =
            solve_two_bone_arm_positions(shoulder, elbow, hand, target, hint).expect("IK solves");

        assert!(
            (shoulder.distance(e_new) - l1).abs() < 1e-3,
            "upper arm length must be invariant: {} vs {l1}",
            shoulder.distance(e_new)
        );
        assert!(
            (e_new.distance(h_new) - l2).abs() < 1e-3,
            "forearm length must be invariant: {} vs {l2}",
            e_new.distance(h_new)
        );
        assert!(
            h_new.distance(target) < 1e-3,
            "hand must reach reachable target: dist={}",
            h_new.distance(target)
        );
    }

    #[test]
    fn cubic_bezier_matches_endpoints_and_deflects_along_lm_driver_tangents() {
        let p0 = Vec3::new(0.0, 0.0, 0.0);
        let p1 = Vec3::new(200.0, -100.0, 0.0);
        let t0 = Vec3::new(0.0, 0.0, 300.0);
        let t1 = Vec3::new(0.0, 0.0, -300.0);
        assert!(eval_cubic_bezier_pos(p0, t0, p1, t1, 0.0).distance(p0) < 1e-5);
        assert!(eval_cubic_bezier_pos(p0, t0, p1, t1, 1.0).distance(p1) < 1e-5);
        let mid = eval_cubic_bezier_pos(p0, t0, p1, t1, 0.5);
        assert!(
            mid.z > 50.0,
            "LM_Driver.ini Z tangents must bow midpoint outward past steering rim, got z={}",
            mid.z
        );
    }

    #[test]
    fn richard_left_hand_stays_locked_during_gearshift_and_incar_shake() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let sgs_path = root.join("SGS/richard.sgs");
        let sga_path = root.join("SGA/richard.sga");
        if !sgs_path.is_file() || !sga_path.is_file() {
            return;
        }
        let ch = SgsCharacter::parse(&std::fs::read(&sgs_path).unwrap()).unwrap();
        let anim = SgaAnimation::parse(&std::fs::read(&sga_path).unwrap()).unwrap();
        let lm = LmDriverConfig::default();

        // Steer left + shift gear: left hand must stay anchored to steering pose while right hand moves!
        let steer_only = DriverAnimInput {
            steer_wheel_angle_rad: 0.6,
            gear_shift_timer_s: 0.0,
            handbrake_01: 0.0,
            shake_accel_local: [0.0; 3],
        };
        let shifting = DriverAnimInput {
            gear_shift_timer_s: 0.35,
            ..steer_only
        };
        let posed_steer =
            evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, steer_only, None, 0.001);
        let posed_shift =
            evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, shifting, None, 0.001);
        assert_eq!(posed_steer.len(), posed_shift.len());

        // Right arm must move measurably during Bezier gearshift reach.
        let mut max_disp = 0.0f32;
        for (a, b) in posed_steer[0].positions.iter().zip(&posed_shift[0].positions) {
            max_disp = max_disp.max(Vec3::from(*a).distance(Vec3::from(*b)));
        }
        assert!(
            max_disp > 0.05,
            "Bezier gearshift IK must move right arm measurably (max_disp={max_disp:.4}m)"
        );

        // With lateral/longitudinal `InCarShake`, head/spine vertices sway while keeping finite positions.
        let shaking = DriverAnimInput {
            shake_accel_local: [1.5, 0.4, -1.2],
            ..steer_only
        };
        let posed_shake =
            evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, shaking, None, 0.001);
        let mut shake_disp = 0.0f32;
        for (a, b) in posed_steer[0].positions.iter().zip(&posed_shake[0].positions) {
            let va = Vec3::from(*a);
            let vb = Vec3::from(*b);
            assert!(vb.is_finite());
            shake_disp = shake_disp.max(va.distance(vb));
        }
        assert!(
            shake_disp > 0.008,
            "InCarShake must visibly sway driver spine/head (max_disp={shake_disp:.4}m)"
        );

        // D4-3: World-space InCarShake axis verification on real `richard.sgs`:
        // - Pure braking (`long_g = -1.5`): head pitches forward (`dz < -5 mm`) with negligible sideways drift (`|dx| < 2 mm`).
        // - Pure lateral g (`lat_g = +1.5`): head leans right (`dx < -5 mm`) with negligible forward lunge (`|dz| < 3 mm`).
        let base_locals = ch.evaluate_bone_local_matrices_by_id(Some(&anim), lm.frame_normal / 30.0, false);
        let base_worlds = ch.resolve_world_matrices_from_locals(&base_locals);
        let head_id = find_bone_id(&ch, "b_head").expect("b_head bone");
        let base_head_pos = Mat4::from_cols_array_2d(&base_worlds[&head_id]).w_axis.truncate();

        let mut brake_locals = base_locals.clone();
        apply_incar_shake_to_locals(&ch, &mut brake_locals, [0.0, 0.0, -1.5]);
        let brake_worlds = ch.resolve_world_matrices_from_locals(&brake_locals);
        let brake_head_delta =
            Mat4::from_cols_array_2d(&brake_worlds[&head_id]).w_axis.truncate() - base_head_pos;
        assert!(
            brake_head_delta.z < -5.0 && brake_head_delta.x.abs() < 2.0,
            "D4-3: pure braking must pitch head forward (-Z) without sideways lean: delta={brake_head_delta:?}"
        );

        let mut lat_locals = base_locals.clone();
        apply_incar_shake_to_locals(&ch, &mut lat_locals, [1.5, 0.0, 0.0]);
        let lat_worlds = ch.resolve_world_matrices_from_locals(&lat_locals);
        let lat_head_delta =
            Mat4::from_cols_array_2d(&lat_worlds[&head_id]).w_axis.truncate() - base_head_pos;
        assert!(
            lat_head_delta.x < -5.0 && lat_head_delta.z.abs() < 3.0,
            "D4-3: pure +lat_g must lean head right (-X) without forward lunge: delta={lat_head_delta:?}"
        );

        // D4-2: Intermediate forearm twist bone `B_hand rotation R` MUST move rigidly with
        // `B_lower arm R` / `B_hand R` during right-arm gearshift IK (instead of staying frozen
        // at steering pose and tearing the wrist).
        if let Some(twist_r_id) = find_bone_id(&ch, "b_hand rotation r") {
            let mut ik_worlds = base_worlds.clone();
            let hr_id = find_bone_id(&ch, "b_hand r").unwrap();
            let er_id = find_bone_id(&ch, "b_lower arm r").unwrap();
            let orig_twist_m = Mat4::from_cols_array_2d(&ik_worlds[&twist_r_id]);
            let orig_twist_pos = orig_twist_m.w_axis.truncate();
            let orig_hand_pos = Mat4::from_cols_array_2d(&ik_worlds[&hr_id]).w_axis.truncate();
            let orig_elbow_pos = Mat4::from_cols_array_2d(&ik_worlds[&er_id]).w_axis.truncate();
            let orig_dist_elbow = orig_twist_pos.distance(orig_elbow_pos);
            let orig_dist_hand = orig_twist_pos.distance(orig_hand_pos);

            let gear_w = ch.evaluate_bone_world_matrices_by_id(Some(&anim), lm.frame_gear / 30.0, false);
            let gear_h = Mat4::from_cols_array_2d(&gear_w[&hr_id]).w_axis.truncate();
            let gear_e = Mat4::from_cols_array_2d(&gear_w[&er_id]).w_axis.truncate();
            apply_arm_ik_to_worlds(
                &ch,
                &mut ik_worlds,
                ["b_upper arm r", "b_lower arm r", "b_hand r"],
                gear_h,
                None,
                gear_e,
            );
            let new_twist_m = Mat4::from_cols_array_2d(&ik_worlds[&twist_r_id]);
            let new_twist_pos = new_twist_m.w_axis.truncate();
            let new_hand_pos = Mat4::from_cols_array_2d(&ik_worlds[&hr_id]).w_axis.truncate();
            let new_elbow_pos = Mat4::from_cols_array_2d(&ik_worlds[&er_id]).w_axis.truncate();
            let new_dist_elbow = new_twist_pos.distance(new_elbow_pos);
            let new_dist_hand = new_twist_pos.distance(new_hand_pos);
            let rot_angle = orig_twist_m
                .x_axis
                .truncate()
                .normalize()
                .angle_between(new_twist_m.x_axis.truncate().normalize());
            assert!(
                (new_dist_elbow - orig_dist_elbow).abs() < 1.0
                    && (new_dist_hand - orig_dist_hand).abs() < 1.0,
                "D4-2: B_hand rotation R must preserve rigid forearm attachment (elbow {orig_dist_elbow:.1}->{new_dist_elbow:.1} mm, hand {orig_dist_hand:.1}->{new_dist_hand:.1} mm)"
            );
            assert!(
                new_twist_pos.distance(orig_twist_pos) > 10.0 && rot_angle > 0.25,
                "D4-2: B_hand rotation R must translate & rotate with forearm IK (disp={:.1} mm, rot={:.1} deg)",
                new_twist_pos.distance(orig_twist_pos),
                rot_angle.to_degrees()
            );
        }

        // D4-12: Steering normalization across full `±270°` lock (no saturation at `±60°`),
        // rim-locked steering hands, and RHD left-arm gearshift toward car-authored gear dummy!
        let rhd_gear_m = Vec3::new(0.28, 0.48, -0.22); // +X = driver's LEFT on RHD `MAZDA_323_BFMR`
        let wheel_hub_m = Vec3::new(0.0, 0.765, -0.244);
        let rhd_anchors = DriverRigAnchors {
            is_rhd: true,
            gear_pos_local_m: Some(rhd_gear_m),
            handbrake_pos_local_m: Some(Vec3::new(0.26, 0.40, -0.10)),
            wheel_center_local_m: Some(wheel_hub_m),
            wheel_axis_local: Some(Vec3::Z),
        };
        let steer_60 = DriverAnimInput {
            steer_wheel_angle_rad: 60.0_f32.to_radians(),
            gear_shift_timer_s: 0.0,
            handbrake_01: 0.0,
            shake_accel_local: [0.0; 3],
        };
        let steer_270 = DriverAnimInput {
            steer_wheel_angle_rad: 270.0_f32.to_radians(),
            ..steer_60
        };
        let w60 = evaluate_driver_bone_worlds_with_ik(
            &ch,
            Some(&anim),
            &lm,
            steer_60,
            Some(&rhd_anchors),
            0.001,
        );
        let w270 = evaluate_driver_bone_worlds_with_ik(
            &ch,
            Some(&anim),
            &lm,
            steer_270,
            Some(&rhd_anchors),
            0.001,
        );
        let hl_id = find_bone_id(&ch, "b_hand l").unwrap();
        let hr_id = find_bone_id(&ch, "b_hand r").unwrap();
        let hl_60 = Mat4::from_cols_array_2d(&w60[&hl_id]).w_axis.truncate();
        let hl_270 = Mat4::from_cols_array_2d(&w270[&hl_id]).w_axis.truncate();
        assert!(
            hl_60.distance(hl_270) > 25.0,
            "D4-12: hands must keep rotating smoothly past 60 deg up to 270 deg lock (disp={:.1} mm)",
            hl_60.distance(hl_270)
        );
        // RHD gearshift: LEFT arm reaches toward car-authored `+X` gear anchor while RIGHT hand stays locked!
        let rhd_shift = DriverAnimInput {
            steer_wheel_angle_rad: 0.0,
            gear_shift_timer_s: lm.len_steer_to_gear + lm.len_gear_to_pushed * 0.5,
            handbrake_01: 0.0,
            shake_accel_local: [0.0; 3],
        };
        let rhd_idle = DriverAnimInput {
            gear_shift_timer_s: 0.0,
            ..rhd_shift
        };
        let w_idle = evaluate_driver_bone_worlds_with_ik(
            &ch,
            Some(&anim),
            &lm,
            rhd_idle,
            Some(&rhd_anchors),
            0.001,
        );
        let w_shift = evaluate_driver_bone_worlds_with_ik(
            &ch,
            Some(&anim),
            &lm,
            rhd_shift,
            Some(&rhd_anchors),
            0.001,
        );
        let hl_idle = Mat4::from_cols_array_2d(&w_idle[&hl_id]).w_axis.truncate();
        let hr_idle = Mat4::from_cols_array_2d(&w_idle[&hr_id]).w_axis.truncate();
        let hl_shift = Mat4::from_cols_array_2d(&w_shift[&hl_id]).w_axis.truncate();
        let hr_shift = Mat4::from_cols_array_2d(&w_shift[&hr_id]).w_axis.truncate();
        assert!(
            hr_idle.distance(hr_shift) < 1.0,
            "D4-12 RHD: RIGHT hand must remain locked on steering wheel during shift (drift={:.2} mm)",
            hr_idle.distance(hr_shift)
        );
        assert!(
            hl_shift.distance(rhd_gear_m * 1000.0) < 60.0 && hl_shift.x > hl_idle.x,
            "D4-12 RHD: LEFT hand must reach car-authored +X gear anchor (hl_shift={hl_shift:?}, target={:?})",
            rhd_gear_m * 1000.0
        );

        // Verify real shipped RHD car `MAZDA_323_BFMR` loads with `is_rhd == true` and valid gear anchor.
        let mazda = "Cars/MAZDA_323_BFMR/MAZDA_323_BFMR.sgc";
        if root.join(mazda).is_file() {
            let mut scene = crate::scene::SceneData::new();
            let mut opts = crate::car_loader::CarLoadOptions::new(mazda);
            opts.dynamic_car = true;
            crate::car_loader::load_car_into_scene(&root, &opts, &mut scene).expect("load MAZDA_323_BFMR");
            let drv_inst = scene
                .animated_characters
                .iter()
                .find(|c| c.behavior == crate::scene::CharacterBehaviorKind::InteriorDriver)
                .expect("MAZDA_323_BFMR interior driver");
            let anc = drv_inst.driver_anchors.expect("driver_anchors populated");
            assert!(anc.is_rhd, "MAZDA_323_BFMR must be detected as RHD");
            let gear_m = anc.gear_pos_local_m.expect("MAZDA_323_BFMR D_hand R_gear anchor");
            assert!(
                gear_m.x > 0.10,
                "MAZDA_323_BFMR gearstick must sit on driver's LEFT (+X), got {gear_m:?}"
            );
        }
    }

    #[test]
    fn stage1b3_m9_handbrake_reach_uses_unnegated_hermite_tangents() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let sgs_path = root.join("SGS/richard.sgs");
        let sga_path = root.join("SGA/richard.sga");
        if !sgs_path.is_file() || !sga_path.is_file() {
            return;
        }
        let ch = SgsCharacter::parse(&std::fs::read(&sgs_path).unwrap()).unwrap();
        let anim = SgaAnimation::parse(&std::fs::read(&sga_path).unwrap()).unwrap();
        let lm_pos = LmDriverConfig {
            tangent_hand_from_steer: [0.0, 0.0, 0.0],
            tangent_elbow_from_steer: [0.0, 0.0, 0.0],
            tangent_hand_handbrake_to_steer: [0.0, 0.0, 300.0],
            tangent_elbow_handbrake_to_steer: [0.0, 0.0, 300.0],
            ..LmDriverConfig::default()
        };

        let mut lm_zero = lm_pos.clone();
        lm_zero.tangent_hand_handbrake_to_steer = [0.0, 0.0, 0.0];
        lm_zero.tangent_elbow_handbrake_to_steer = [0.0, 0.0, 0.0];

        // Midpoint of steering -> handbrake reach (`a = 0.5 * split`):
        // Unnegated Hermite `m1 = +300` contributes `-0.125 * 300 = -37.5 mm` along Z relative to `m1 = 0`,
        // whereas negated `-m1` erroneously pushes `+37.5 mm` along Z (`+75 mm` discrepancy).
        let reach_len = lm_pos.len_steer_to_handbrake.max(0.05);
        let pull_len = lm_pos.len_handbrake_to_pulled.max(0.05);
        let split = reach_len / (reach_len + pull_len);
        let inp = DriverAnimInput {
            steer_wheel_angle_rad: 0.0,
            gear_shift_timer_s: 0.0,
            handbrake_01: 0.05 + 0.95 * 0.5 * split,
            shake_accel_local: [0.0; 3],
        };
        let w_pos = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_pos, inp, None, 0.001);
        let w_zero = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_zero, inp, None, 0.001);
        let hr_id = find_bone_id(&ch, "b_hand r").unwrap();
        let hz_pos = Mat4::from_cols_array_2d(&w_pos[&hr_id]).w_axis.z;
        let hz_zero = Mat4::from_cols_array_2d(&w_zero[&hr_id]).w_axis.z;
        assert!(
            hz_pos < hz_zero - 15.0,
            "M9: unnegated m1=+300 must shift midpoint Z negatively per LM!0x1001fca9 (hz_pos={hz_pos:.2}, hz_zero={hz_zero:.2})"
        );
    }

    #[test]
    fn stage1b3_l9_driver_ik_pull_and_push_hold_use_ini_hermite_tangents() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let sgs_path = root.join("SGS/richard.sgs");
        let sga_path = root.join("SGA/richard.sga");
        if !sgs_path.is_file() || !sga_path.is_file() {
            return;
        }
        let ch = SgsCharacter::parse(&std::fs::read(&sgs_path).unwrap()).unwrap();
        let anim = SgaAnimation::parse(&std::fs::read(&sga_path).unwrap()).unwrap();
        let hr_id = find_bone_id(&ch, "b_hand r").unwrap();
        let er_id = find_bone_id(&ch, "b_lower arm r").unwrap();

        // 1. Handbrake pull hold phase (`a > split`): must consume `tangent_hand_pulled_to_handbrake`
        //    and `tangent_elbow_handbrake_to_pulled` / `tangent_elbow_pulled_to_handbrake`.
        let lm_a = LmDriverConfig {
            tangent_hand_handbrake_to_pulled: [0.0; 3],
            tangent_hand_pulled_to_handbrake: [0.0, 0.0, 0.0],
            tangent_elbow_handbrake_to_pulled: [0.0, 0.0, 0.0],
            tangent_elbow_pulled_to_handbrake: [0.0, 0.0, 0.0],
            ..LmDriverConfig::default()
        };
        let mut lm_b = lm_a.clone();
        lm_b.tangent_hand_pulled_to_handbrake = [0.0, 0.0, 320.0];
        lm_b.tangent_elbow_handbrake_to_pulled = [0.0, 320.0, 0.0];
        lm_b.tangent_elbow_pulled_to_handbrake = [0.0, -320.0, 0.0];

        let split = lm_a.len_steer_to_handbrake / (lm_a.len_steer_to_handbrake + lm_a.len_handbrake_to_pulled);
        let a_pull = 0.5 * (split + 1.0);
        let inp_hb = DriverAnimInput {
            steer_wheel_angle_rad: 0.0,
            gear_shift_timer_s: 0.0,
            handbrake_01: 0.05 + 0.95 * a_pull,
            shake_accel_local: [0.0; 3],
        };
        let wa = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_a, inp_hb, None, 0.001);
        let wb = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_b, inp_hb, None, 0.001);
        let dh_hb = (Mat4::from_cols_array_2d(&wa[&hr_id]).w_axis.truncate()
            - Mat4::from_cols_array_2d(&wb[&hr_id]).w_axis.truncate())
        .length();
        let de_hb = (Mat4::from_cols_array_2d(&wa[&er_id]).w_axis.truncate()
            - Mat4::from_cols_array_2d(&wb[&er_id]).w_axis.truncate())
        .length();
        assert!(
            dh_hb > 10.0 && de_hb > 5.0,
            "L9: handbrake pull phase must use INI pulled_to_handbrake hand & elbow Hermite tangents (dh={dh_hb:.2}, de={de_hb:.2})"
        );

        // 2. Gear push hold phase (`reach_len < elapsed < reach_len + push_len`):
        let lm_ga = LmDriverConfig {
            tangent_hand_gear_to_pushed: [0.0; 3],
            tangent_hand_pushed_to_gear: [0.0; 3],
            tangent_elbow_gear_to_pushed: [0.0; 3],
            tangent_elbow_pushed_to_gear: [0.0; 3],
            ..LmDriverConfig::default()
        };
        let mut lm_gb = lm_ga.clone();
        lm_gb.tangent_hand_pushed_to_gear = [0.0, 0.0, 320.0];
        lm_gb.tangent_elbow_gear_to_pushed = [0.0, 320.0, 0.0];
        lm_gb.tangent_elbow_pushed_to_gear = [0.0, -320.0, 0.0];

        let inp_gear = DriverAnimInput {
            steer_wheel_angle_rad: 0.0,
            gear_shift_timer_s: lm_ga.len_steer_to_gear + 0.75 * lm_ga.len_gear_to_pushed,
            handbrake_01: 0.0,
            shake_accel_local: [0.0; 3],
        };
        let wga = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_ga, inp_gear, None, 0.001);
        let wgb = evaluate_driver_bone_worlds_with_ik(&ch, Some(&anim), &lm_gb, inp_gear, None, 0.001);
        let dh_g = (Mat4::from_cols_array_2d(&wga[&hr_id]).w_axis.truncate()
            - Mat4::from_cols_array_2d(&wgb[&hr_id]).w_axis.truncate())
        .length();
        let de_g = (Mat4::from_cols_array_2d(&wga[&er_id]).w_axis.truncate()
            - Mat4::from_cols_array_2d(&wgb[&er_id]).w_axis.truncate())
        .length();
        assert!(
            dh_g > 10.0 && de_g > 5.0,
            "L9: gear push phase must use INI pushed_to_gear hand & elbow Hermite tangents (dh={dh_g:.2}, de={de_g:.2})"
        );
    }

    #[test]
    fn stage1b3_l10_codriver_loop_period_exact_424_over_30() {
        assert!(
            (CODRIVER_LOOP_PERIOD_S - (424.0 / 30.0)).abs() < 1e-6,
            "L10: LocoMotion.dll!0x1005971c loop period is 424/30 = 14.1333332s, got {CODRIVER_LOOP_PERIOD_S}"
        );
    }

    #[test]
    fn stage_b_s2_4_codriver_shake_gated_by_fidelity_mode() {
        use rbr_formats::FidelityMode;

        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let sgs_path = root.join("SGS/richard.sgs");
        let sga_path = root.join("SGA/richard.sga");
        if !sgs_path.is_file() || !sga_path.is_file() {
            return;
        }
        let ch = SgsCharacter::parse(&std::fs::read(&sgs_path).unwrap()).unwrap();
        let anim = SgaAnimation::parse(&std::fs::read(&sga_path).unwrap()).unwrap();

        let calm_drv = DriverAnimInput {
            steer_wheel_angle_rad: 0.0,
            gear_shift_timer_s: 0.0,
            handbrake_01: 0.0,
            shake_accel_local: [0.0; 3],
        };
        let shaken_drv = DriverAnimInput {
            shake_accel_local: [18.0, -15.0, 12.0],
            ..calm_drv
        };
        let passenger_vf = Some((Vec3::new(0.08, -0.06, 0.04), Vec3::new(0.12, -0.10, 0.06)));

        let baseline = evaluate_codriver_pose_with_passenger(
            &ch,
            Some(&anim),
            1.5,
            0.0,
            calm_drv,
            0.001,
            None,
        );
        let stage_a = evaluate_codriver_pose_with_fidelity(
            &ch,
            Some(&anim),
            1.5,
            0.0,
            shaken_drv,
            0.001,
            passenger_vf,
            FidelityMode::AuthenticNgp75,
        );
        let stage_b = evaluate_codriver_pose_with_fidelity(
            &ch,
            Some(&anim),
            1.5,
            0.0,
            shaken_drv,
            0.001,
            passenger_vf,
            FidelityMode::StageBEnhanced,
        );

        let max_diff = |a: &[SgsPosedMesh], b: &[SgsPosedMesh]| -> f32 {
            a.iter()
                .zip(b.iter())
                .flat_map(|(ma, mb)| ma.positions.iter().zip(mb.positions.iter()))
                .map(|(pa, pb)| Vec3::from(*pa).distance(Vec3::from(*pb)))
                .fold(0.0f32, f32::max)
        };
        assert_eq!(
            max_diff(&baseline, &stage_a),
            0.0,
            "Stage A must suppress both 2-body and fallback co-driver shake (RBR!0x00523210)"
        );
        assert!(
            max_diff(&baseline, &stage_b) > 0.01,
            "Stage B must displace co-driver spine/head vertices under passenger G-force"
        );
    }
}
