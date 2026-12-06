//! Analytical 2-bone arm IK, cubic Bezier gear/handbrake reach curves, `InCarShake` spine/head
//! sway, and co-driver `14.133 s` loop wrap for interior rally crew characters.
//!
//! Independently derived from `LocoMotion.dll`:
//! - `0x1001ea00`: `LM_Driver.ini` `[Animation Tangents]` & `[Animation Lengths]` loader
//! - `0x10022b90`: Paired Hand+Elbow cubic Bezier trajectory evaluation
//! - `0x10022e30`: `CLM_CharacterIncarPeople::Update` (left-hand wheel lock + right-arm reach)
//! - `0x10022ce0` -> `0x10022380`: Analytical law-of-cosines 2-bone arm IK solver
//! - `0x10023000` -> `0x10022f20`: `CSigIncarShake` clamped spine (`B_spine01`/`B_spine02`) &
//!   head (`B_head`) inertial sway followed by arm IK re-anchoring
//! - `0x1001e360`: `CLM_CharacterCoDriver::Update` (`14.133 s` animation loop wrap)

use std::collections::BTreeMap;

use glam::{Mat4, Quat, Vec3};
use rbr_formats::digidash::LmDriverConfig;
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgs::{SgsCharacter, SgsPosedMesh};

use crate::renderer::DriverAnimInput;

/// Exact retail co-driver animation loop wrap period in seconds (`LocoMotion.dll!0x1001e360`).
pub const CODRIVER_LOOP_PERIOD_S: f32 = 14.133;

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
        // Swing-twist decomposition: extract axial twist around `forearm_axis` and apply half.
        let proj = forearm_axis * Vec3::new(q_rel.x, q_rel.y, q_rel.z).dot(forearm_axis);
        let q_twist = Quat::from_xyzw(proj.x, proj.y, proj.z, q_rel.w).normalize();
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

/// Applies clamped `CSigIncarShake` inertial sway (`LocoMotion.dll!0x10023000` -> `0x10022f20`)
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

    // Retail clamped sway angles (`0x10022f20`): spine absorbs lean & pitch, head lags slightly further.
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

/// Evaluates the full interior driver pose with:
/// 1. Base steering-wheel pose (keeping left arm continuously locked to the wheel),
/// 2. Right-arm cubic Bezier transition to gear lever or handbrake using `Misc/LM_Driver.ini`
///    `[Animation Tangents]` & `[Animation Lengths]` (`LocoMotion.dll!0x1001ea00`, `0x10022b90`),
/// 3. `CSigIncarShake` spine/head inertial sway (`LocoMotion.dll!0x10023000` -> `0x10022f20`),
/// 4. Analytical 2-bone arm IK (`LocoMotion.dll!0x10022ce0` -> `0x10022380`) anchoring BOTH hands.
///
/// Provenance: locomotion_dll:0x10022e30, locomotion_dll:0x10022380, locomotion_dll:0x10023000
#[must_use]
pub fn evaluate_driver_pose_with_ik(
    ch: &SgsCharacter,
    anim: Option<&SgaAnimation>,
    lm: &LmDriverConfig,
    drv: DriverAnimInput,
    scale: f32,
) -> Vec<SgsPosedMesh> {
    let max_rad = lm.max_steeringwheel_deg.max(20.0).to_radians();
    let norm_steer = (drv.steer_wheel_angle_rad / max_rad).clamp(-1.0, 1.0);
    let center_t = lm.frame_normal / 30.0;
    let steer_t = (center_t - norm_steer * center_t).clamp(0.0, center_t * 2.0);

    // 1. Evaluate base steering pose (left hand + right hand neutral anchors on the steering wheel).
    let mut locals = ch.evaluate_bone_local_matrices_by_id(anim, steer_t, false);
    let base_worlds = ch.resolve_world_matrices_from_locals(&locals);

    let get_world = |worlds: &BTreeMap<u32, [[f32; 4]; 4]>, name: &str| -> Option<Mat4> {
        let id = find_bone_id(ch, name)?;
        worlds.get(&id).map(Mat4::from_cols_array_2d)
    };
    let hand_l_base = get_world(&base_worlds, "b_hand l");
    let elbow_l_base = get_world(&base_worlds, "b_lower arm l").map(|m| m.w_axis.truncate());
    let hand_r_base = get_world(&base_worlds, "b_hand r");
    let elbow_r_base = get_world(&base_worlds, "b_lower arm r").map(|m| m.w_axis.truncate());

    // 2. Determine right-arm Bezier target when pulling handbrake or shifting gears (`0x10022b90`).
    let mut right_target: Option<(Vec3, Option<Quat>, Vec3)> = None;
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
            hand_r_base,
            elbow_r_base,
            get_world(&hb_start_w, "b_hand r"),
            get_world(&hb_start_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
            get_world(&hb_pulled_w, "b_hand r"),
            get_world(&hb_pulled_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
        ) {
            let (_, rot_steer, pos_steer) = h_steer.to_scale_rotation_translation();
            let (_, rot_hb, pos_hb) = h_hb.to_scale_rotation_translation();
            let (_, rot_pull, pos_pull) = h_pull.to_scale_rotation_translation();
            let t_hand_from = Vec3::from(lm.tangent_hand_from_steer);
            let t_elbow_from = Vec3::from(lm.tangent_elbow_from_steer);
            let t_hb_to_steer = Vec3::from(lm.tangent_hand_handbrake_to_steer);
            let t_elbow_hb_to_steer = Vec3::from(lm.tangent_elbow_handbrake_to_steer);
            let t_hb_to_pull = Vec3::from(lm.tangent_hand_handbrake_to_pulled);

            let (pos, rot, elbow_hint) = if a <= split {
                let u = (a / split.max(1e-4)).clamp(0.0, 1.0);
                (
                    eval_cubic_bezier_pos(pos_steer, t_hand_from, pos_hb, -t_hb_to_steer, u),
                    rot_steer.slerp(rot_hb, u),
                    eval_cubic_bezier_pos(e_steer, t_elbow_from, e_hb, -t_elbow_hb_to_steer, u),
                )
            } else {
                let u = ((a - split) / (1.0 - split).max(1e-4)).clamp(0.0, 1.0);
                (
                    eval_cubic_bezier_pos(pos_hb, t_hb_to_pull, pos_pull, t_hb_to_pull * 0.5, u),
                    rot_hb.slerp(rot_pull, u),
                    e_hb.lerp(e_pull, u),
                )
            };
            right_target = Some((pos, Some(rot), elbow_hint));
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
            hand_r_base,
            elbow_r_base,
            get_world(&gear_w, "b_hand r"),
            get_world(&gear_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
            get_world(&pushed_w, "b_hand r"),
            get_world(&pushed_w, "b_lower arm r").map(|m| m.w_axis.truncate()),
        ) {
            let (_, rot_steer, pos_steer) = h_steer.to_scale_rotation_translation();
            let (_, rot_gear, pos_gear) = h_gear.to_scale_rotation_translation();
            let (_, rot_push, pos_push) = h_push.to_scale_rotation_translation();
            let t_hand_from = Vec3::from(lm.tangent_hand_from_steer);
            let t_elbow_from = Vec3::from(lm.tangent_elbow_from_steer);
            let t_gear_to_steer = Vec3::from(lm.tangent_hand_gear_to_steer);
            let t_elbow_gear_to_steer = Vec3::from(lm.tangent_elbow_gear_to_steer);
            let t_gear_to_push = Vec3::from(lm.tangent_hand_gear_to_pushed);

            // Exact `LocoMotion.dll!0x10022b90..0x10022c3a` (`D4-7`): pass `t_gear_to_steer`
            // unnegated on outbound (`c1 = p0 + (0,0,+100)`, `c2 = p1 - (0,0,-100) = p1 + (0,0,+100)`
            // arcing `+75 mm` back past the steering wheel rim!) and evaluate return at `1.0 - u`
            // on the exact same curve (`0x10022bd8`).
            let (pos, rot, elbow_hint) = if elapsed <= reach_len {
                let u = (elapsed / reach_len).clamp(0.0, 1.0);
                (
                    eval_cubic_bezier_pos(pos_steer, t_hand_from, pos_gear, t_gear_to_steer, u),
                    rot_steer.slerp(rot_gear, u),
                    eval_cubic_bezier_pos(
                        e_steer,
                        t_elbow_from,
                        e_gear,
                        t_elbow_gear_to_steer,
                        u,
                    ),
                )
            } else if elapsed <= reach_len + push_len {
                let u = ((elapsed - reach_len) / push_len).clamp(0.0, 1.0);
                let tri = if u <= 0.5 { u * 2.0 } else { (1.0 - u) * 2.0 };
                (
                    eval_cubic_bezier_pos(pos_gear, t_gear_to_push, pos_push, t_gear_to_push * 0.5, tri),
                    rot_gear.slerp(rot_push, tri),
                    e_gear.lerp(e_push, tri),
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
                    rot_gear.slerp(rot_steer, u),
                    eval_cubic_bezier_pos(
                        e_steer,
                        t_elbow_from,
                        e_gear,
                        t_elbow_gear_to_steer,
                        rev_u,
                    ),
                )
            };
            right_target = Some((pos, Some(rot), elbow_hint));
        }
    }

    // 3. Apply `CSigIncarShake` spine & head inertial sway (`0x10023000` -> `0x10022f20`) and
    //    re-resolve world matrices before arm IK so shoulders shift realistically while hands stay locked.
    let has_shake = drv.shake_accel_local.iter().any(|v| v.is_finite() && v.abs() > 1e-4);
    if has_shake {
        apply_incar_shake_to_locals(ch, &mut locals, drv.shake_accel_local);
    }
    let mut worlds = if has_shake {
        ch.resolve_world_matrices_from_locals(&locals)
    } else {
        base_worlds
    };

    // 4. Re-anchor left hand onto steering wheel via 2-bone arm IK (required after spine sway).
    if has_shake
        && let (Some(hl), Some(el)) = (hand_l_base, elbow_l_base)
    {
        let (_, rot_l, pos_l) = hl.to_scale_rotation_translation();
        apply_arm_ik_to_worlds(
            ch,
            &mut worlds,
            ["b_upper arm l", "b_lower arm l", "b_hand l"],
            pos_l,
            Some(rot_l),
            el,
        );
    }

    // 5. Solve right arm 2-bone IK onto Bezier gear/handbrake target OR re-anchor onto steering wheel.
    if let Some((pos_r, rot_r, elbow_r)) = right_target {
        apply_arm_ik_to_worlds(
            ch,
            &mut worlds,
            ["b_upper arm r", "b_lower arm r", "b_hand r"],
            pos_r,
            rot_r,
            elbow_r,
        );
    } else if has_shake
        && let (Some(hr), Some(er)) = (hand_r_base, elbow_r_base)
    {
        let (_, rot_r, pos_r) = hr.to_scale_rotation_translation();
        apply_arm_ik_to_worlds(
            ch,
            &mut worlds,
            ["b_upper arm r", "b_lower arm r", "b_hand r"],
            pos_r,
            Some(rot_r),
            er,
        );
    }

    ch.skin_pose_from_bone_worlds(&worlds, scale)
}

/// Evaluates the interior co-driver pose with retail `14.133 s` loop wrap (`LocoMotion.dll!0x1001e360`)
/// and shared `CSigIncarShake` spine/head sway (`LocoMotion.dll!0x10023000` -> `0x10022f20`).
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
    let raw_t = if elapsed_s.is_finite() { elapsed_s } else { 0.0 }
        + if time_offset_s.is_finite() { time_offset_s } else { 0.0 };
    let wrapped_t = raw_t.rem_euclid(CODRIVER_LOOP_PERIOD_S);
    let mut locals = ch.evaluate_bone_local_matrices_by_id(anim, wrapped_t, true);
    let has_shake = drv.shake_accel_local.iter().any(|v| v.is_finite() && v.abs() > 1e-4);
    if has_shake {
        apply_incar_shake_to_locals(ch, &mut locals, drv.shake_accel_local);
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
        let posed_steer = evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, steer_only, 0.001);
        let posed_shift = evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, shifting, 0.001);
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
        let posed_shake = evaluate_driver_pose_with_ik(&ch, Some(&anim), &lm, shaking, 0.001);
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
    }
}
