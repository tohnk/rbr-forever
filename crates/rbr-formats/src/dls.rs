//! `.dls` (`"MINAATAD"`, version `18.0`) animation/driveline/pacenote/trigger/TV-camera parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_00479020`: main `.dls` loader (checks `"MINAATAD"` = `0x414e494d, 0x44415441`, major `18`,
//!   minor `0`, 10 section offsets, section 1 camera splines, section 2 56-byte camera nodes,
//!   section 3 24-byte camera descriptors)
//! - `FUN_00475d40`: binary-search lookup of camera nodes by ID
//! - `FUN_005e96f0`: particle emitter table (section 4, `12`-byte entries)

use std::collections::HashMap;
use std::f32::consts::PI;

use crate::reader::Reader;
use crate::{FormatError, Result};

const DLS_MAGIC: &[u8; 8] = b"MINAATAD";

/// One entry in an animation set's driveline cut / event channel (`hdr[2]` at `hdr[10]`, 12 bytes on disk).
///
/// Historically named `DlsPacenoteEntry`; binary analysis of `RBR!0x00479020` confirms this channel
/// stores driveline camera/animation cut intervals `(anim_idx, distance_m, is_exit)` while actual
/// co-driver pacenotes live in `triggers` (`hdr[6]` at `hdr[14]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsPacenoteEntry {
    pub note_type: u32,
    pub distance: f32,
    pub flags: u32,
}

/// One animation target binding (`hdr[1]` at `hdr[9]`, 8 bytes on disk) mapping an animation index
/// to a camera/prop node ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DlsAnimId {
    pub target_id: u32,
    pub kind: u32,
}

/// One typed driveline camera cut trigger (`hdr[2]` at `hdr[10]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCameraCut {
    pub anim_idx: u32,
    pub distance_m: f32,
    pub is_exit: bool,
}

/// One 44-byte spline control key from `.dls` section 1 (`RBR!0x004791d0..0x00479283`).
///
/// Exact binary layout:
/// - `dword 0`: `flags` (`0x200` = linear `0x00473c90`, `0x400` = step/hold, `0` = cubic Hermite `0x00474790`)
/// - `dwords 1..=3`: `pos_phys` (RBR RH Z-up world position)
/// - `dwords 4..=6`: `in_tangent_phys` (stored **negated** at load per `0x00479222..0x00479247`)
/// - `dwords 7..=9`: `out_tangent_phys`
/// - `dword 10`: `cum_arc_len_m` (cumulative arc length indexed by `0x00476c70`)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsSplineKey {
    pub flags: u32,
    pub pos_phys: [f32; 3],
    pub in_tangent_phys: [f32; 3],
    pub out_tangent_phys: [f32; 3],
    pub cum_arc_len_m: f32,
}

/// One camera motion spline parsed from `.dls` section 1 (`section_offsets[1]`, `RBR!0x004791d0`).
#[derive(Debug, Clone)]
pub struct DlsCameraSpline {
    pub group_id: u32,
    pub spline_id: u32,
    /// Keyframe positions in RBR Physics RH Z-up world space (mirrors `keys[i].pos_phys`).
    pub points_phys: Vec<[f32; 3]>,
    /// Full decoded 44-byte Hermite/linear/step spline keys (`RBR!0x004791d0`).
    pub keys: Vec<DlsSplineKey>,
}

impl DlsCameraSpline {
    /// Total authored cumulative arc length in meters (`keys.last().cum_arc_len_m`).
    #[must_use]
    pub fn total_length_m(&self) -> f32 {
        self.keys
            .last()
            .map_or(0.0, |k| if k.cum_arc_len_m.is_finite() { k.cum_arc_len_m.max(0.0) } else { 0.0 })
    }

    /// Evaluates the 3D spline position in RBR RH Z-up space at arc-length distance `dist_m`
    /// (`RBR!0x00476c70` -> `0x004753a0` -> `0x00474790` / `0x00473c90`).
    #[must_use]
    pub fn eval_at_distance(&self, dist_m: f32) -> Option<[f32; 3]> {
        let valid_v3 = |p: [f32; 3]| p[0].is_finite() && p[1].is_finite() && p[2].is_finite();
        if self.keys.is_empty() {
            return self.points_phys.first().copied().filter(|&p| valid_v3(p));
        }
        if self.keys.len() == 1 || !dist_m.is_finite() {
            return Some(self.keys[0].pos_phys).filter(|&p| valid_v3(p));
        }
        let d_first = self.keys[0].cum_arc_len_m;
        if !d_first.is_finite() || dist_m <= d_first {
            return Some(self.keys[0].pos_phys).filter(|&p| valid_v3(p));
        }
        let last = self.keys[self.keys.len() - 1];
        if !last.cum_arc_len_m.is_finite() || dist_m >= last.cum_arc_len_m {
            return Some(last.pos_phys).filter(|&p| valid_v3(p));
        }
        // Locate segment `[i0, i1]` bracketing `dist_m`.
        let idx = self
            .keys
            .partition_point(|k| k.cum_arc_len_m.is_finite() && k.cum_arc_len_m <= dist_m);
        let i1 = idx.clamp(1, self.keys.len() - 1);
        let k0 = self.keys[i1 - 1];
        let k1 = self.keys[i1];
        if !valid_v3(k0.pos_phys) || !valid_v3(k1.pos_phys) {
            return valid_v3(k0.pos_phys)
                .then_some(k0.pos_phys)
                .or_else(|| valid_v3(k1.pos_phys).then_some(k1.pos_phys));
        }
        let span = k1.cum_arc_len_m - k0.cum_arc_len_m;
        if !span.is_finite() || span <= 1e-6 {
            return Some(k0.pos_phys);
        }
        let u = ((dist_m - k0.cum_arc_len_m) / span).clamp(0.0, 1.0);
        // `RBR!0x004753a0`: tests `flags & 0x200` (linear, `0x475408`) BEFORE `flags & 0x400`
        // (step, `0x475433`), else cubic Hermite (`0x00474790`).
        if (k0.flags & 0x200) != 0 {
            return Some([
                k0.pos_phys[0] + (k1.pos_phys[0] - k0.pos_phys[0]) * u,
                k0.pos_phys[1] + (k1.pos_phys[1] - k0.pos_phys[1]) * u,
                k0.pos_phys[2] + (k1.pos_phys[2] - k0.pos_phys[2]) * u,
            ]);
        }
        if (k0.flags & 0x400) != 0 {
            return Some(k0.pos_phys);
        }
        if !valid_v3(k0.out_tangent_phys) || !valid_v3(k1.in_tangent_phys) {
            return Some([
                k0.pos_phys[0] + (k1.pos_phys[0] - k0.pos_phys[0]) * u,
                k0.pos_phys[1] + (k1.pos_phys[1] - k0.pos_phys[1]) * u,
                k0.pos_phys[2] + (k1.pos_phys[2] - k0.pos_phys[2]) * u,
            ]);
        }
        // Retail cubic Hermite (`RBR!0x00474790`):
        // P(u) = (2u³ - 3u² + 1)P0 + (-2u³ + 3u²)P1 + (u³ - 2u² + u)out_tan0 + (u³ - u²)in_tan1
        let u2 = u * u;
        let u3 = u2 * u;
        let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        let h01 = -2.0 * u3 + 3.0 * u2;
        let h10 = u3 - 2.0 * u2 + u;
        let h11 = u3 - u2;
        let out = [
            h00 * k0.pos_phys[0] + h01 * k1.pos_phys[0] + h10 * k0.out_tangent_phys[0] + h11 * k1.in_tangent_phys[0],
            h00 * k0.pos_phys[1] + h01 * k1.pos_phys[1] + h10 * k0.out_tangent_phys[1] + h11 * k1.in_tangent_phys[1],
            h00 * k0.pos_phys[2] + h01 * k1.pos_phys[2] + h10 * k0.out_tangent_phys[2] + h11 * k1.in_tangent_phys[2],
        ];
        if valid_v3(out) { Some(out) } else { Some(k0.pos_phys) }
    }
}

/// One animated scalar property keyframe parsed from `.dls` Section 0 `hdr[5]`/`hdr[13]`
/// (`prop_kind 1..=12`, `RBR!0x00477a50` / `0x00477d80`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsPropertyKey {
    pub ktype: u32,
    pub time: f32,
    pub value: f32,
    pub tangents: [f32; 4],
}

/// One animated property channel (`prop_kind 1..=12`: `1..3 = pos X/Y/Z`, `4 = spline_dist`,
/// `5..7 = euler X/Y/Z deg`, `12 = fov_deg`) inside a [`DlsAnimationSet`].
#[derive(Debug, Clone, PartialEq)]
pub struct DlsPropertyChannel {
    pub target_id: u32,
    pub prop_kind: u32,
    pub flags: u32,
    pub keys: Vec<DlsPropertyKey>,
}

/// Retail 1D cubic Hermite evaluator (`rbr_sse_non4gb:0x00474a30`).
#[inline]
fn eval_dls_hermite_1d(u: f32, p0: f32, p1: f32, m0: f32, m1: f32) -> f32 {
    let u2 = u * u;
    let u3 = u2 * u;
    (2.0 * u3 - 3.0 * u2 + 1.0) * p0
        + (3.0 * u2 - 2.0 * u3) * p1
        + (u3 - 2.0 * u2 + u) * m0
        + (u3 - u2) * m1
}

impl DlsPropertyChannel {
    /// Evaluates this property channel at timeline position `t` (clamped at endpoints) matching
    /// retail `rbr_sse_non4gb:0x00478140` + `0x00474a30`:
    /// - `(ktype & 0x200) != 0` (checked first, `0x4781ef`): linear interpolation,
    /// - `(ktype & 0x400) != 0` (checked second, `0x478237`): step hold at `a.value`,
    /// - otherwise: 2D parametric cubic Hermite `(T(u), V(u))` solved via 3 bisection steps
    ///   (`ebp = 3`, `0x478290..0x4782ee`) + 1 secant step (`0x4782f0..0x478360`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00478140, rbr_sse_non4gb:0x00474a30
    #[must_use]
    pub fn sample(&self, t: f32) -> Option<f32> {
        if self.keys.is_empty() || !t.is_finite() {
            return None;
        }
        if self.keys.len() == 1 || t <= self.keys[0].time {
            return Some(self.keys[0].value);
        }
        let last = self.keys[self.keys.len() - 1];
        if t >= last.time {
            return Some(last.value);
        }
        let idx = self.keys.partition_point(|k| k.time <= t);
        let i1 = idx.clamp(1, self.keys.len() - 1);
        let a = self.keys[i1 - 1];
        let b = self.keys[i1];
        let span = b.time - a.time;
        if (a.ktype & 0x200) != 0 {
            if !span.is_finite() || span <= 1e-6 {
                return Some(a.value);
            }
            let u = ((t - a.time) / span).clamp(0.0, 1.0);
            let v = a.value + (b.value - a.value) * u;
            return Some(if v.is_finite() { v } else { a.value });
        }
        if (a.ktype & 0x400) != 0 || !span.is_finite() || span <= 1e-6 {
            return Some(a.value);
        }

        // Retail `0x0047823c..0x0047836f`: 3-step bisection on T(u) followed by 1 secant step.
        let eval_t = |u: f32| eval_dls_hermite_1d(u, a.time, b.time, a.tangents[2], b.tangents[0]);
        let mut lo = 0.0f32;
        let mut hi = 1.0f32;
        let mut mid = 0.5f32;
        let mut t_mid = eval_t(mid);
        for _ in 0..3 {
            if t > t_mid {
                lo = mid;
            } else {
                hi = mid;
            }
            mid = (hi - lo) * 0.5 + lo;
            t_mid = eval_t(mid);
        }
        let t_lo = eval_t(lo);
        let t_hi = eval_t(hi);
        let denom = t_hi - t_lo;
        let u = if denom.is_finite() && denom.abs() > 1e-12 {
            lo + (t - t_lo) * (hi - lo) / denom
        } else {
            mid
        };
        let v = eval_dls_hermite_1d(u, a.value, b.value, a.tangents[3], b.tangents[1]);
        Some(if v.is_finite() { v } else { a.value })
    }
}

/// One 56-byte trackside camera/prop node from `.dls` section 2 (`section_offsets[2]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCameraNode {
    pub id: u32,
    pub sub_id: u32,
    pub path_group: u32,
    pub path_spline: u32,
    /// Camera eye position in RBR Physics RH Z-up world space.
    pub pos_phys: [f32; 3],
    /// Initial Euler orientation converted to radians (`deg * PI / 180`, matching `RBR!0x00479020`).
    pub euler_rad: [f32; 3],
    pub extra: [f32; 3],
    pub flags: u32,
}

/// One 24-byte trackside TV camera descriptor from `.dls` section 3 (`section_offsets[3]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCameraDescriptor {
    pub cam_id: u32,
    /// `0xffff_ffff` tracks the player car; otherwise looks at a specific node ID.
    pub target_id: u32,
    pub fov_deg: f32,
    pub zoom_or_lead: f32,
    pub flags: u32,
    pub param5: f32,
}

impl DlsCameraDescriptor {
    /// True when this TV camera descriptor carries retail's knockable cameraman bit (`flags & 0x1`,
    /// preserved in RAM `cam+0x10 & 0x1` at `RBR!0x0047a138` and tested by `RBR!0x00486970`).
    #[inline]
    #[must_use]
    pub const fn is_knockable_cam(&self) -> bool {
        (self.flags & 0x1) != 0
    }

    /// True when this TV camera descriptor carries retail's helicopter camera bit (`flags & 0x2`,
    /// mapped to `0x4` at `RBR!0x0047a13b..0x0047a14e` and consumed by `CSoundEffects::UpdateHeli`
    /// `RBR!0x004d5800`).
    #[inline]
    #[must_use]
    pub const fn is_helicopter_cam(&self) -> bool {
        (self.flags & 0x2) != 0
    }

    /// Decodes retail TV camera dispatch mode (`RBR!0x00474ee0`, `0x00489f70..0x0048a14c`).
    #[inline]
    #[must_use]
    pub const fn tv_mode(&self) -> DlsTvCameraMode {
        match self.target_id {
            // Exact `RBR!0x00489f8c..0x0048a010` (`A6-O2-1`): `-16` (`0xffff_fff0`) = Mode 4
            // (`Bonnet`, `0x00485120`), `-15` (`0xffff_fff1`) = Mode 6 (`Backseat`, `0x00486290`).
            0xffff_fff0 => DlsTvCameraMode::CutToOnboardMode4,
            0xffff_fff1 => DlsTvCameraMode::CutToBackseatMode6,
            0xffff_fff2 => DlsTvCameraMode::CutToChaseMode1,
            u32::MAX if self.is_helicopter_cam() => DlsTvCameraMode::Helicopter,
            u32::MAX => DlsTvCameraMode::TracksideFollowCar,
            0 => DlsTvCameraMode::TracksideFixed,
            _ => DlsTvCameraMode::TracksideLookAtNode,
        }
    }
}

/// One driveline-keyframed acoustic reflection sample parsed from `.dls` Section 0 `hdr[5]/hdr[13]`
/// channels (`prop_kind 21..=24`, `RBR!0x00477e46 -> 0x004acba4`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsReflectionKey {
    pub distance_m: f32,
    pub value: f32,
}

/// Driveline-keyframed stereo environmental reflection curves (`prop_kind 21..=24`) authored in
/// every shipped `.dls` stage (`ReflDistL`, `ReflDistR`, `ReflGainL`, `ReflGainR`; `RBR!0x00477e46`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DlsAcousticReflections {
    pub dist_l: Vec<DlsReflectionKey>,
    pub dist_r: Vec<DlsReflectionKey>,
    pub gain_l: Vec<DlsReflectionKey>,
    pub gain_r: Vec<DlsReflectionKey>,
}

impl DlsAcousticReflections {
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.dist_l.is_empty()
            && self.dist_r.is_empty()
            && self.gain_l.is_empty()
            && self.gain_r.is_empty()
    }

    /// Evaluates `(dist_l_m, dist_r_m, gain_l, gain_r)` at `distance_m` along the stage driveline
    /// via piecewise-linear interpolation over the authored `.dls` keyframes.
    ///
    /// Exact `RBR!0x00477e46..0x00477e68`, `0x004acc2d..0x004accec` (`A1-O4-5`): preserves sub-meter
    /// distances (`>= 0.0`, no `1.0 m` floor) and caps upper delay distance at `0x60c0` samples
    /// (`24768 * 340 / 44100 ≈ 190.955 m`).
    #[must_use]
    pub fn sample(&self, distance_m: f32) -> (f32, f32, f32, f32) {
        const MAX_REFL_DIST_M: f32 = 24_768.0 * 340.0 / 44_100.0;
        let dl = eval_reflection_curve(&self.dist_l, distance_m, 25.0).clamp(0.0, MAX_REFL_DIST_M);
        let dr = eval_reflection_curve(&self.dist_r, distance_m, 25.0).clamp(0.0, MAX_REFL_DIST_M);
        let gl = eval_reflection_curve(&self.gain_l, distance_m, 0.0).clamp(0.0, 1.0);
        let gr = eval_reflection_curve(&self.gain_r, distance_m, 0.0).clamp(0.0, 1.0);
        (dl, dr, gl, gr)
    }
}

fn eval_reflection_curve(keys: &[DlsReflectionKey], dist_m: f32, default: f32) -> f32 {
    if keys.is_empty() || !dist_m.is_finite() {
        return default;
    }
    if keys.len() == 1 || dist_m <= keys[0].distance_m {
        return if keys[0].value.is_finite() {
            keys[0].value
        } else {
            default
        };
    }
    let last = keys[keys.len() - 1];
    if dist_m >= last.distance_m {
        return if last.value.is_finite() {
            last.value
        } else {
            default
        };
    }
    let idx = keys.partition_point(|k| k.distance_m <= dist_m);
    let i1 = idx.clamp(1, keys.len() - 1);
    let a = keys[i1 - 1];
    let b = keys[i1];
    let span = b.distance_m - a.distance_m;
    if !span.is_finite() || span <= 1e-5 {
        return if a.value.is_finite() { a.value } else { default };
    }
    let t = ((dist_m - a.distance_m) / span).clamp(0.0, 1.0);
    let v = a.value + (b.value - a.value) * t;
    if v.is_finite() { v } else { default }
}

/// Explicit retail TV camera mode decoded from `.dls` Section 3 descriptors
/// (`RBR!0x00474ee0` + `0x00489f70..0x0048a14c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DlsTvCameraMode {
    /// Fixed-angle trackside camera (`target_id == 0`, uses authored `euler_rad`).
    TracksideFixed,
    /// Trackside camera aimed at a static `DlsCameraNode` (`target_id > 0`, not a sentinel).
    TracksideLookAtNode,
    /// Trackside camera tracking the player car (`target_id == 0xffff_ffff`, non-helicopter).
    TracksideFollowCar,
    /// Helicopter chase camera (`target_id == 0xffff_ffff` with `flags & 0x2 != 0`).
    Helicopter,
    /// Broadcast cut to onboard/bonnet Mode 4 (`target_id == 0xffff_fff0 (-16)`, `RBR!0x00485120`).
    CutToOnboardMode4,
    /// Broadcast cut to interior backseat Mode 6 (`target_id == 0xffff_fff1 (-15)`, `RBR!0x00486290`).
    CutToBackseatMode6,
    /// Broadcast cut to chase Mode 1 (`target_id == 0xffff_fff2 (-14)`).
    CutToChaseMode1,
}

impl DlsTvCameraMode {
    /// Returns `true` when this zone cuts away from trackside TV to an onboard/backseat/chase car
    /// camera (`RBR!0x00474ee0` returns `-16`/`-15`/`-14`, rejecting roadside spectator sirens).
    #[inline]
    #[must_use]
    pub const fn is_car_cut(self) -> bool {
        matches!(
            self,
            Self::CutToOnboardMode4 | Self::CutToBackseatMode6 | Self::CutToChaseMode1
        )
    }
}

/// One speed-lead character/prop animation trigger parsed from `.dls` Section 0 `hdr[3]`/`hdr[11]`
/// (`RBR!0x00477ff0..0x0047807b`: fires `CSigTrigger` once `car_dist > distance_m - lead_s * speed`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsAnimationTrigger {
    /// Resolved `.lbs` `(2, 14)` animated object ID from `anim_ids[anim_idx].target_id`.
    pub object_id: u32,
    pub kind: u32,
    pub distance_m: f32,
    pub lead_s: f32,
}

/// One resolved trackside TV camera zone covering driveline distances `[enter_m, exit_m]`.
#[derive(Debug, Clone, PartialEq)]
pub struct DlsTvCameraZone {
    pub cam_id: u32,
    pub enter_m: f32,
    pub exit_m: f32,
    /// Authored camera eye position in RBR Physics RH Z-up world space.
    pub pos_phys: [f32; 3],
    pub euler_rad: [f32; 3],
    pub fov_deg: f32,
    /// Handheld camera shake intensity `[0.0, 1.0]` (`desc.param3` at `[cam+0x0c]`, consumed by
    /// `RBR!0x0048a096` -> `0x0049f6e0` / `0x0049fbc0`).
    pub zoom_or_lead: f32,
    /// Near clip plane (`desc.param5`, loaded into `cam+0x290` at `RBR!0x0048a149`).
    pub near_clip: f32,
    /// Decoded retail TV camera dispatch mode (`RBR!0x00474ee0`, `0x00489f70`).
    pub mode: DlsTvCameraMode,
    /// True when `mode` tracks the player car from trackside or helicopter (`target_id == 0xffff_ffff`).
    pub track_player_car: bool,
    /// True when the authored `.dls` Section-3 descriptor sets helicopter flag `flags & 0x2`
    /// (`RBR!0x0047a13b` -> `CSoundEffects::UpdateHeli` `0x004d5800`).
    pub is_helicopter: bool,
    /// True when the authored `.dls` Section-3 descriptor sets knockable trackside cameraman bit
    /// `flags & 0x1` (`RBR!0x0047a138` -> `0x00486970` / `0x00475150` / `0x00474f20`).
    pub is_knockable: bool,
    /// Resolved authored target node position in RBR Physics RH Z-up space when `mode == TracksideLookAtNode`.
    pub target_pos_phys: Option<[f32; 3]>,
    /// Optional crane/dolly spline waypoints in RBR Physics RH Z-up space.
    pub path_points_phys: Vec<[f32; 3]>,
}

/// One authored Rally School gate record parsed from an animation set's exercise block (`hdr[16]`,
/// `RBR!0x00498840`, 40 bytes on disk).
#[derive(Debug, Clone, PartialEq)]
pub struct DlsSchoolGate {
    /// Gate kind (`4` / `5` = stop-box `<= 1 km/h` gate in `0x00498e10`; `1/6` = brake,
    /// `2/7` = throttle, `3/8` = handbrake `> 0.04` in `0x00498bb0`).
    pub gate_type: u32,
    pub grade_tiers: u32,
    pub distance_m: f32,
    /// Graded radial tolerances `[gold_m, silver_m, bronze_m]` evaluated by `RBR!0x004986a0`.
    pub thresholds_m: [f32; 3],
    /// Gate flag word (`word 6`, stored at `gate+0xc` in `RBR!0x00498840`; bit `0x4` marks a
    /// prohibition gate evaluated inverted in `RBR!0x00498310`).
    pub flags: u32,
    /// Optional DLS Section 7 string-pool override `bstrings` key on gate fail (`+0x1c >= 0`).
    pub fail_key: Option<String>,
    /// Optional DLS Section 7 string-pool override `bstrings` key on early gate hit (`+0x20 >= 0`).
    pub early_key: Option<String>,
    /// Optional DLS Section 7 string-pool override `bstrings` key on late gate hit (`+0x24 >= 0`).
    pub late_key: Option<String>,
    /// Retail `-2` (`0xFFFFFFFE`) sentinel suppressing the failure bullet line (`0x00542330`).
    pub suppress_fail: bool,
    /// Retail `-2` (`0xFFFFFFFE`) sentinel suppressing the early bullet line (`0x00542330`).
    pub suppress_early: bool,
    /// Retail `-2` (`0xFFFFFFFE`) sentinel suppressing the late bullet line (`0x00542330`).
    pub suppress_late: bool,
}

/// One authored Rally School speed zone parsed from an animation set's exercise block (`hdr[16]`,
/// `RBR!0x00498840`, 24 bytes on disk).
#[derive(Debug, Clone, PartialEq)]
pub struct DlsSchoolSpeedZone {
    pub target_speed_kmh: f32,
    pub start_m: f32,
    pub end_m: f32,
    pub min_speed_kmh: f32,
    pub max_speed_kmh: f32,
    /// Optional DLS Section 7 string-pool override `bstrings` key on speed-zone failure (`+0x0c > 0`,
    /// e.g. `RS_SPDCHK_F` or `RS_SPDCHKBRK_F`, resolved via `0x00475c90`).
    pub fail_key: Option<String>,
}

/// One authored Rally School distance-triggered instructor voiceover cue parsed from the 3rd array
/// (`n_cues * 8` bytes: `distance_m: f32`, `str_off: u32`) of `.dls` `hdr[16]` (`RBR!0x00498840`).
///
/// Provenance: rbr_sse_non4gb:0x00498840, rbr_sse_non4gb:0x004992a0, rbr_sse_non4gb:0x004b80c0
#[derive(Debug, Clone, PartialEq)]
pub struct DlsSchoolInstructorCue {
    pub distance_m: f32,
    /// Raw resolved DLS string-pool cue sequence (e.g. `"299 300"`, `"305 306"`, `"501"`).
    pub clip_sequence: String,
    /// Parsed numeric `Audio/RS/<Lang>/<id>.ogg` clip IDs (`0x004b80c0`).
    pub clip_ids: Vec<u32>,
}

/// Parses a Rally School DLS cue string (e.g. `"299 300"` or `"501"`) into numeric Ogg clip IDs
/// matching `rbr_sse_non4gb:0x004b80c0`.
#[must_use]
pub fn parse_school_cue_clip_ids(raw: &str) -> Vec<u32> {
    raw.split_whitespace()
        .filter_map(|tok| tok.parse::<u32>().ok())
        .filter(|&id| id > 0)
        .collect()
}

/// Authored Rally School exercise block parsed from `.dls` `hdr[16]` (`RBR!0x00498840`).
#[derive(Debug, Clone, PartialEq)]
pub struct DlsSchoolExercise {
    pub gates: Vec<DlsSchoolGate>,
    pub speed_zones: Vec<DlsSchoolSpeedZone>,
    pub instructor_cues: Vec<DlsSchoolInstructorCue>,
    pub time_thresholds_s: [f32; 3],
}

/// One sorted pacenote or stage timing trigger (`local_140[13]`, 12 bytes on disk).
///
/// Verified against real vanilla (`track-10_O.dls`) and RSF (`127-Loch Ard/track-127_N.dls`) stages:
/// - `field0`: note / marker type ID (`21` = Start, `23` = Split, `22` = Finish, `24` = Stop Control,
///   `0..=11` / `25..=26` / `102` / `112` = corners, `13` = distance call, `14..=20` / `27..=32` = hazards/line)
/// - `field1`: modifier bitflags (see [`crate::pacenote::flags`]: `0x0001` Narrows, `0x0002` Wide Out,
///   `0x0004` Tightens, `0x0008` HasTake, `0x0020` Don't Cut, `0x0040` Cut, `0x0080` Tightens Bad,
///   `0x0100` Sticky/NoLink, `0x0400` Long, `0x0800` Plus, `0x1000` Minus, `0x2000` Maybe)
/// - `field2`: raw IEEE-754 `f32` bits of the driveline distance in meters (`distance_m()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DlsTriggerEntry {
    pub field0: u32,
    pub field1: u32,
    pub field2: u32,
}

impl DlsTriggerEntry {
    #[inline]
    #[must_use]
    pub const fn note_id(&self) -> u32 {
        // RSF PaceNote plugin `EXTENDED_ID` flag (`0x4000`) stores the 12-bit extended ID in
        // bits 19..=30; otherwise the standard 1.02 note ID lives in `field0 & 0xffff`.
        if (self.field1 & 0x4000) != 0 {
            (self.field1 >> 19) & 0x0fff
        } else {
            self.field0 & 0xffff
        }
    }

    #[inline]
    #[must_use]
    pub const fn flags(&self) -> u32 {
        self.field1
    }

    #[inline]
    #[must_use]
    pub fn distance_m(&self) -> f32 {
        f32::from_bits(self.field2)
    }

    /// Decodes `PaceNote.dll` signed centi-unit control value from the upper 16 bits of `field0`
    /// (`PaceNote.dll!0x10033a04..0x10033a70`: `movswl 0x2(%ebx), %eax; cvtdq2ps; divss [100.0f]`).
    #[inline]
    #[must_use]
    pub fn control_value(&self) -> f32 {
        f32::from((self.field0 >> 16) as i16) / 100.0
    }

    /// Decodes a `PaceNote.dll` dynamic callout control note (`0x0fea CALLOUT_ADJUST`,
    /// `0x0feb EMPTY_CALL`, `0x0ff5 CALLOUT_TIME`, `0x0ff6 CALLOUT_DISTANCE`) if this trigger
    /// carries one (`D1-1`).
    #[inline]
    #[must_use]
    pub fn as_control_note(&self) -> Option<DlsControlNote> {
        let d = self.distance_m();
        let id = self.note_id();
        if !d.is_finite() || !matches!(id, 0x0fea | 0x0feb | 0x0ff5 | 0x0ff6) {
            return None;
        }
        Some(DlsControlNote {
            note_id: id,
            flags: crate::pacenote::flags::sanitize_callout_flags(self.flags()),
            distance_m: d.max(0.0),
            value: self.control_value(),
        })
    }

    /// Encodes a [`DlsControlNote`] back into a 12-byte `PaceNote.dll` trigger entry preserving
    /// the signed centi-unit payload in `field0 >> 16` (`PaceNote.dll!0x10033a04`).
    #[must_use]
    pub fn from_control_note(cn: DlsControlNote) -> Self {
        let clean = crate::pacenote::flags::sanitize_callout_flags(cn.flags);
        let dist = if cn.distance_m.is_finite() {
            cn.distance_m.max(0.0)
        } else {
            0.0
        };
        let centi = if cn.value.is_finite() {
            (cn.value * 100.0).round().clamp(f32::from(i16::MIN), f32::from(i16::MAX)) as i16
        } else {
            0
        };
        let field0 = (u32::from(centi as u16) << 16) | (cn.note_id & 0xffff);
        Self {
            field0,
            field1: clean,
            field2: dist.to_bits(),
        }
    }

    /// Encodes a [`DlsCalloutNote`] into a 12-byte retail / `PaceNote.dll` trigger entry
    /// (`PaceNote.dll!0x1000ee40..0x1000ef21`, `BtbFile::writePaceNote!0x1002f687..0x1002f695`).
    ///
    /// When `note.note_id` is an extended ID (`33..0x0fea`) with a distinct legacy `standard=`
    /// fallback ID (`<= 32`), encodes `field0 = standard_id` and packs `note_id` in `field1`
    /// bits `19..=30` with `flags::EXTENDED_ID` (`0x4000`) set so vanilla RBR falls back cleanly
    /// while `PaceNote.dll` and our loader decode the exact extended ID.
    #[must_use]
    pub fn from_callout_note(note: DlsCalloutNote, standard_fallback_id: Option<u32>) -> Self {
        let clean = crate::pacenote::flags::sanitize_callout_flags(note.flags);
        let dist = if note.distance_m.is_finite() {
            note.distance_m.max(0.0)
        } else {
            0.0
        };
        let (field0, field1) = if note.note_id > 32
            && note.note_id < 0x0fea
            && let Some(std_id) =
                standard_fallback_id.filter(|&s| s <= 32 && s != note.note_id)
        {
            (
                std_id & 0x7fff,
                clean
                    | crate::pacenote::flags::EXTENDED_ID
                    | ((note.note_id & 0x0fff) << crate::pacenote::flags::EXTENDED_ID_SHIFT),
            )
        } else {
            (note.note_id & 0xffff, clean)
        };
        Self {
            field0,
            field1,
            field2: dist.to_bits(),
        }
    }
}

/// Decoded stage timing markers (`Start`, `Split 1`, `Split 2`, `Finish`, `Stop Control`)
/// extracted from the `"Driveline"` animation set's `triggers` table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsStageMarkers {
    pub start_m: f32,
    pub split1_m: Option<f32>,
    pub split2_m: Option<f32>,
    pub finish_m: f32,
    pub stop_control_m: Option<f32>,
}

/// One decoded co-driver pacenote sorted by driveline distance (`distance_m`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCalloutNote {
    pub note_id: u32,
    pub flags: u32,
    pub distance_m: f32,
}

/// One decoded `PaceNote.dll` dynamic callout control note (`0x0fea CALLOUT_ADJUST`,
/// `0x0feb EMPTY_CALL`, `0x0ff5 CALLOUT_TIME`, `0x0ff6 CALLOUT_DISTANCE`) with signed
/// centi-unit payload (`PaceNote.dll!0x10033a04..0x10033a70`, `D1-1`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsControlNote {
    pub note_id: u32,
    pub flags: u32,
    pub distance_m: f32,
    /// Decoded signed parameter value (`(field0 >> 16) as i16 as f32 / 100.0`):
    /// - `0x0fea CALLOUT_ADJUST`: deceleration `a` (m/s^2)
    /// - `0x0ff5 CALLOUT_TIME`: lead time shift (s, signed)
    /// - `0x0ff6 CALLOUT_DISTANCE`: lead distance shift (m, signed)
    /// - `0x0feb EMPTY_CALL`: unused (`0.0`)
    pub value: f32,
}

/// One named timeline/camera event inside an animation set (`local_140[14]`, 20 bytes on disk,
/// `RBR!0x0047af90` / `0x00478fb0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DlsNamedEvent {
    pub name: String,
    pub field1: u32,
    pub field2: u32,
    pub field3: u32,
    pub flags: u32,
}

impl DlsNamedEvent {
    /// Decoded timeline start time (`f32::from_bits(field1)`).
    #[inline]
    #[must_use]
    pub fn start_t(&self) -> f32 {
        let v = f32::from_bits(self.field1);
        if v.is_finite() { v } else { 0.0 }
    }

    /// Decoded timeline end time (`f32::from_bits(field2)`).
    #[inline]
    #[must_use]
    pub fn end_t(&self) -> f32 {
        let v = f32::from_bits(self.field2);
        if v.is_finite() { v } else { self.start_t() }
    }

    /// Decoded playback speed (`f32::from_bits(field3)`).
    #[inline]
    #[must_use]
    pub fn speed(&self) -> f32 {
        let v = f32::from_bits(self.field3);
        if v.is_finite() { v } else { 0.0 }
    }

    /// True when playback wraps (`flags & 0x1 != 0 && flags & 0x2 == 0`, `RBR!0x0047a570`).
    #[inline]
    #[must_use]
    pub const fn is_loop(&self) -> bool {
        (self.flags & 0x1) != 0 && (self.flags & 0x2) == 0
    }

    /// True when playback reverses direction at bounds (`flags & 0x2 != 0`, `RBR!0x0047a570`).
    #[inline]
    #[must_use]
    pub const fn is_ping_pong(&self) -> bool {
        (self.flags & 0x2) != 0
    }
}

/// One animation set from `.dls` section 0 (e.g. `"Driveline"` / `"MainMenu"`).
#[derive(Debug, Clone)]
pub struct DlsAnimationSet {
    pub name: String,
    pub anim_id_count: u32,
    pub anim_ids: Vec<DlsAnimId>,
    pub pacenotes: Vec<DlsPacenoteEntry>,
    pub camera_cuts: Vec<DlsCameraCut>,
    /// Speed-lead character/prop animation triggers (`hdr[3]` at `hdr[11]`, `RBR!0x00477ff0`).
    pub animation_triggers: Vec<DlsAnimationTrigger>,
    /// Animated camera/node scalar property channels (`prop_kind 1..=12`, `RBR!0x00477a50`).
    pub property_channels: Vec<DlsPropertyChannel>,
    /// Stage far-clip / draw-distance channel (`prop_kind == 16`, `RBR!0x00477d80`; present in
    /// `64/90` shipped `.dls` files, typically `250..1505 m`).
    pub far_clip_channel: Option<DlsPropertyChannel>,
    pub triggers: Vec<DlsTriggerEntry>,
    pub named_events: Vec<DlsNamedEvent>,
    pub spline_data_offset: u32,
}

/// One respawn sphere (`x, y, z, radius`) from section 6 (`local_38`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsSphere {
    pub center: [f32; 3],
    pub radius: f32,
}

/// One particle emitter entry from section 4 (`local_40`, `RBR!0x005e96f0`, `0x005e94f3`).
///
/// Provenance: rbr_sse_non4gb:0x005e96f0, rbr_sse_non4gb:0x005e9490
#[derive(Debug, Clone, PartialEq)]
pub struct DlsParticleEmitter {
    pub name: String,
    pub dummy_id: u32,
    /// Squared camera activation distance in `m^2` (`RBR!0x005e980d` / `0x005e94f3`: e.g. `10000.0`
    /// = `100 m` for `Chimney`, `90000.0` = `300 m` for `Chimney_Smoke`).
    pub max_dist_sq: f32,
}

impl DlsParticleEmitter {
    /// Camera activation radius in meters (`sqrt(max_dist_sq)`).
    #[must_use]
    pub fn max_distance_m(&self) -> f32 {
        if self.max_dist_sq.is_finite() {
            self.max_dist_sq.max(0.0).sqrt()
        } else {
            0.0
        }
    }
}

/// One sound/ambient/flyby emitter record from section 5 (`section_offsets[5]`, 28 bytes on disk,
/// `RBR!0x00479020` lines 730–782 — e.g. `"Heli"` flyby zones).
#[derive(Debug, Clone, PartialEq)]
pub struct DlsSoundEmitter {
    pub node_id: u32,
    pub name: String,
    pub volume: f32,
    /// Post-volume scalar field (`+0x0c`), copied as `f32` via `movss` in `RBR!0x0047a24d`.
    pub param0: f32,
    /// `[min_dist, max_dist, driveline_trigger_m]` or 3D spatial parameters.
    pub params: [f32; 3],
}

/// One named node reference from section 9 (`section_offsets[9]`, 8 bytes on disk, `RBR!0x00479020`
/// lines 180–199 & `0x005fe890` — e.g. `start_animation1`, `start_animation2`, `end_animation0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DlsNamedNodeRef {
    pub node_id: u32,
    pub name: String,
}

/// Evaluated camera pose produced by [`DlsCameraTimelinePlayer::evaluate`] in both RBR Physics
/// RH Z-up space (`eye_phys`, `target_phys`) and `rbr-render` LH Y-up space (`eye_render`,
/// `target_render`), matching `RBR!0x0047a570`, `0x00477a50`, `0x00476c70`, and `0x00474ee0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCameraPose {
    pub eye_phys: [f32; 3],
    pub target_phys: [f32; 3],
    pub eye_render: [f32; 3],
    pub target_render: [f32; 3],
    /// Authored horizontal field of view in degrees (retail default `64.0`).
    pub fov_h_deg: f32,
    /// Clamped camera near clip plane in meters.
    pub near_clip: f32,
    pub cam_id: u32,
    pub timeline_t: f32,
}

impl DlsCameraPose {
    /// Converts retail horizontal `fov_h_deg` to vertical `fov_y` in radians for `aspect = w / h`.
    #[must_use]
    pub fn fov_y_rad(&self, aspect: f32) -> f32 {
        let safe_aspect = if aspect.is_finite() && aspect > 0.2 {
            aspect.clamp(0.5, 4.0)
        } else {
            16.0 / 9.0
        };
        let half_h = (self.fov_h_deg.clamp(20.0, 120.0) * 0.5).to_radians();
        (2.0 * (half_h.tan() / safe_aspect).atan()).clamp(0.25, 1.85)
    }
}

/// Maximum queued transition slots in retail's 4-slot DLS event queue (`RBR!0x00478fb0`).
pub const DLS_EVENT_QUEUE_CAP: usize = 4;

/// One pending transition entry in [`DlsCameraTimelinePlayer`]'s 4-slot FIFO queue
/// (`RBR!0x00478fb0` / `0x004764c0` — e.g. `"%s_Exit"` -> `"%s_%s"` transitions).
#[derive(Debug, Clone, PartialEq)]
pub struct DlsQueuedEvent {
    pub set_name: String,
    pub event_name: String,
    pub start_t: f32,
    pub end_t: f32,
    pub speed: f32,
    pub flags: u32,
    pub direction: f32,
}

/// Retail `.dls` named-event camera timeline player (`RBR!0x004789b0`, `0x0047af90`, `0x00478fb0`,
/// `0x004764c0`, `0x0047a570`) driving `sescenes/{frontend,service,prize}.arp` 3D cameras.
#[derive(Debug, Clone, PartialEq)]
pub struct DlsCameraTimelinePlayer {
    pub set_name: String,
    pub event_name: String,
    pub start_t: f32,
    pub end_t: f32,
    pub speed: f32,
    pub flags: u32,
    pub current_t: f32,
    pub direction: f32,
    /// Up to 4 FIFO-queued follow-up events popped automatically when the current one-shot clip
    /// reaches its terminal bound (`RBR!0x00478fb0`, `0x004764c0`).
    pub queued_events: Vec<DlsQueuedEvent>,
    /// Set to `true` when an activated event carries `flags & 0x8` (`0x00478a6f`: reset driveline
    /// triggers via `0x004783b0(0)`). Callers consume with `take_reset_driveline_triggers()`.
    pub reset_driveline_triggers_pending: bool,
}

impl DlsCameraTimelinePlayer {
    /// Starts playing named event `event_name` inside animation set `set_name` of `dls`
    /// (`RBR!0x004789b0` + `0x0047af90` + `0x00478a40`). Falls back to the first named event in
    /// `set_name` if `event_name` is absent, returning `None` when `set_name` itself is missing or
    /// has no named events (`A6-O4-6`: never silently substitutes an unrelated animation set).
    #[must_use]
    pub fn from_dls(dls: &DlsFile, set_name: &str, event_name: &str) -> Option<Self> {
        let set = dls
            .animation_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(set_name))?;
        let ev = set
            .named_events
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(event_name))
            .or_else(|| set.named_events.first())?;
        let start_t = ev.start_t();
        let end_t = ev.end_t().max(start_t);
        let speed = ev.speed();
        let rev_flag = (ev.flags & 0x4) != 0;
        let direction = if rev_flag { -1.0 } else { 1.0 };
        let current_t = if rev_flag { end_t } else { start_t };
        Some(Self {
            set_name: set.name.clone(),
            event_name: ev.name.clone(),
            start_t,
            end_t,
            speed: speed.abs(),
            flags: ev.flags,
            current_t,
            direction,
            queued_events: Vec::new(),
            reset_driveline_triggers_pending: (ev.flags & 0x8) != 0,
        })
    }

    /// Returns `true` when the player is idle (zero speed or finished a one-shot clip).
    #[must_use]
    pub fn is_idle(&self) -> bool {
        if !self.speed.is_finite() || self.speed == 0.0 {
            return true;
        }
        if (self.flags & 0x3) == 0 {
            let vel = self.speed * self.direction;
            return (vel > 0.0 && self.current_t >= self.end_t)
                || (vel < 0.0 && self.current_t <= self.start_t)
                || (self.end_t - self.start_t) <= 1e-6;
        }
        false
    }

    /// Returns and clears the `flags & 0x8` driveline-trigger reset request (`RBR!0x00478a88`).
    pub fn take_reset_driveline_triggers(&mut self) -> bool {
        std::mem::take(&mut self.reset_driveline_triggers_pending)
    }

    /// Enqueues a named event onto the retail 4-slot FIFO transition queue (`RBR!0x00478fb0`),
    /// optionally played in reverse (`direction = -1.0` starting from `end_t`). Matches retail
    /// `0x00478ffd..0x00479012`: when the player is currently idle and the queue is empty, pops
    /// and activates the event immediately instead of waiting for `advance`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00478fb0, rbr_sse_non4gb:0x004764c0, rbr_sse_non4gb:0x00478a40
    pub fn enqueue_named_event(
        &mut self,
        dls: &DlsFile,
        set_name: &str,
        event_name: &str,
        reverse: bool,
    ) -> bool {
        if self.queued_events.len() >= DLS_EVENT_QUEUE_CAP {
            return false;
        }
        let Some(set) = dls
            .animation_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(set_name))
        else {
            return false;
        };
        let Some(ev) = set
            .named_events
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(event_name))
        else {
            return false;
        };
        let start_t = ev.start_t();
        let end_t = ev.end_t().max(start_t);
        let rev = reverse || (ev.flags & 0x4) != 0;
        let was_empty = self.queued_events.is_empty();
        self.queued_events.push(DlsQueuedEvent {
            set_name: set.name.clone(),
            event_name: ev.name.clone(),
            start_t,
            end_t,
            speed: ev.speed().abs(),
            flags: ev.flags,
            direction: if rev { -1.0 } else { 1.0 },
        });
        if was_empty && self.is_idle() {
            let _ = self.pop_next_queued();
        }
        true
    }

    /// Number of queued transition clips awaiting playback (`0..=4`).
    #[must_use]
    pub fn queued_len(&self) -> usize {
        self.queued_events.len()
    }

    fn pop_next_queued(&mut self) -> bool {
        if self.queued_events.is_empty() {
            return false;
        }
        let next = self.queued_events.remove(0);
        let rev = next.direction < 0.0 || (next.flags & 0x4) != 0;
        self.set_name = next.set_name;
        self.event_name = next.event_name;
        self.start_t = next.start_t;
        self.end_t = next.end_t;
        self.speed = next.speed.abs();
        self.flags = next.flags;
        self.direction = if rev { -1.0 } else { 1.0 };
        self.current_t = if rev { next.end_t } else { next.start_t };
        if (next.flags & 0x8) != 0 {
            self.reset_driveline_triggers_pending = true;
        }
        true
    }

    /// Switches to another named event in `dls` (no-op if already playing that exact event).
    pub fn set_event(&mut self, dls: &DlsFile, set_name: &str, event_name: &str) -> bool {
        if self.set_name.eq_ignore_ascii_case(set_name)
            && self.event_name.eq_ignore_ascii_case(event_name)
        {
            return false;
        }
        if let Some(next) = Self::from_dls(dls, set_name, event_name) {
            *self = next;
            return true;
        }
        false
    }

    /// Advances timeline `current_t` by `dt` seconds matching retail `RBR!0x0047a570` and pops
    /// the next queued transition clip (`RBR!0x004764c0`) when a one-shot clip finishes.
    /// - `flags & 0x2 != 0`: ping-pong (`t = bound; direction = -direction`)
    /// - `flags & 0x1 != 0`: loop wrap (`t = opposite_bound`)
    /// - `flags == 0`: one-shot clamp to `[start_t, end_t]` (or pop next queued clip).
    pub fn advance(&mut self, dt: f32) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        if !self.speed.is_finite() || self.speed == 0.0 {
            let _ = self.pop_next_queued();
            return;
        }
        let span = self.end_t - self.start_t;
        if !span.is_finite() || span <= 1e-6 {
            self.current_t = self.start_t;
            if (self.flags & 0x3) == 0 {
                let _ = self.pop_next_queued();
            }
            return;
        }
        let mut t = self.current_t + dt * self.speed * self.direction;
        if (self.flags & 0x2) != 0 {
            // Ping-pong (`0x2` / `0x3`, `RBR!0x0047a5d7` flips velocity sign regardless of speed sign).
            let mut iters = 0u8;
            while (t > self.end_t || t < self.start_t) && iters < 8 {
                if t > self.end_t {
                    t = self.end_t - (t - self.end_t);
                    self.direction = -self.direction;
                } else if t < self.start_t {
                    t = self.start_t + (self.start_t - t);
                    self.direction = -self.direction;
                }
                iters += 1;
            }
            self.current_t = t.clamp(self.start_t, self.end_t);
        } else if (self.flags & 0x1) != 0 {
            // Loop wrap (`0x1`).
            self.current_t = self.start_t + (t - self.start_t).rem_euclid(span);
        } else {
            // One-shot clamp (`0x0`), popping any queued follow-up event (`0x004764c0`).
            let vel = self.speed * self.direction;
            let finished = (vel > 0.0 && t >= self.end_t) || (vel < 0.0 && t <= self.start_t);
            self.current_t = t.clamp(self.start_t, self.end_t);
            if finished {
                let _ = self.pop_next_queued();
            }
        }
    }

    /// Evaluates the active `.dls` camera cut, spline/position/Euler/FOV property channels, and
    /// target node at `self.current_t` (`RBR!0x00477a50`, `0x00476c70`, `0x00474ee0`).
    #[must_use]
    pub fn evaluate(
        &self,
        dls: &DlsFile,
        fallback_car_pos_phys: Option<[f32; 3]>,
    ) -> Option<DlsCameraPose> {
        let set = dls
            .animation_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(&self.set_name))?;
        let t = self.current_t;
        // Pick the latest non-exit camera cut at or before `t` (with 0.05 tolerance for exact start cuts).
        let active_cam_id = set
            .camera_cuts
            .iter()
            .filter(|c| !c.is_exit && c.distance_m.is_finite() && c.distance_m <= t + 0.05)
            .max_by(|a, b| a.distance_m.total_cmp(&b.distance_m))
            .or_else(|| set.camera_cuts.iter().find(|c| !c.is_exit))
            .and_then(|c| set.anim_ids.get(c.anim_idx as usize))
            .map(|a| a.target_id)
            .or_else(|| dls.camera_descriptors.first().map(|d| d.cam_id))?;

        let node = dls.camera_nodes.iter().find(|n| n.id == active_cam_id)?;
        let desc = dls
            .camera_descriptors
            .iter()
            .find(|d| d.cam_id == active_cam_id);

        let eye_phys = eval_dls_node_pos_phys(dls, set, node, t);
        let mut fov_h_deg = desc.map_or(64.0, |d| {
            if d.fov_deg.is_finite() && d.fov_deg >= 15.0 && d.fov_deg <= 125.0 {
                d.fov_deg
            } else {
                64.0
            }
        });
        if let Some(ch) = set
            .property_channels
            .iter()
            .find(|c| c.target_id == active_cam_id && c.prop_kind == 12)
            && let Some(v) = ch.sample(t)
            && v.is_finite()
            && (15.0..=125.0).contains(&v)
        {
            fov_h_deg = v;
        }
        // Exact `NGP.dll!0x100089bd..0x100089ee` (`rbr_stage_load_dls` hook) & `RBR!0x0048a149`
        // (`A1-O3-4`): substitute `0.5 m` (`DAT_10185000`) whenever DLS Section-3 `desc.param5 <= 0.01 m`
        // (or non-finite), otherwise copy `desc.param5` verbatim without synthetic floor/cap.
        let near_clip = desc
            .map(|d| {
                if !d.param5.is_finite() || d.param5 <= 0.01 {
                    0.5
                } else {
                    d.param5
                }
            })
            .unwrap_or(0.5);

        let target_id = desc.map_or(0, |d| d.target_id);
        let target_phys = if target_id == u32::MAX {
            fallback_car_pos_phys.unwrap_or([eye_phys[0], eye_phys[1] + 5.0, eye_phys[2]])
        } else if target_id != 0 {
            if let Some(tnode) = dls.camera_nodes.iter().find(|n| n.id == target_id) {
                eval_dls_node_pos_phys(dls, set, tnode, t)
            } else if let Some(car_pos) = fallback_car_pos_phys {
                [car_pos[0], car_pos[1], car_pos[2] + 0.65]
            } else {
                let fwd = eval_dls_node_euler_forward(set, node, t);
                [
                    eye_phys[0] + fwd[0] * 20.0,
                    eye_phys[1] + fwd[1] * 20.0,
                    eye_phys[2] + fwd[2] * 20.0,
                ]
            }
        } else {
            let fwd = eval_dls_node_euler_forward(set, node, t);
            [
                eye_phys[0] + fwd[0] * 20.0,
                eye_phys[1] + fwd[1] * 20.0,
                eye_phys[2] + fwd[2] * 20.0,
            ]
        };

        Some(DlsCameraPose {
            eye_phys,
            target_phys,
            eye_render: [eye_phys[0], eye_phys[2], eye_phys[1]],
            target_render: [target_phys[0], target_phys[2], target_phys[1]],
            fov_h_deg,
            near_clip,
            cam_id: active_cam_id,
            timeline_t: t,
        })
    }
}

fn eval_dls_node_pos_phys(
    dls: &DlsFile,
    set: &DlsAnimationSet,
    node: &DlsCameraNode,
    t: f32,
) -> [f32; 3] {
    // 1. Check `prop_kind == 4` (`spline_dist`, `RBR!0x00476c70`) when node binds a camera spline.
    if (node.path_group != 0 || node.path_spline != 0)
        && let Some(spline_ch) = set
            .property_channels
            .iter()
            .find(|c| c.target_id == node.id && c.prop_kind == 4)
        && let Some(dist_m) = spline_ch.sample(t)
        && let Some(spline) = dls
            .camera_splines
            .iter()
            .find(|s| s.group_id == node.path_group && s.spline_id == node.path_spline)
        && let Some(pos) = spline.eval_at_distance(dist_m)
    {
        return pos;
    }
    // 2. Otherwise start from node base position and overlay `prop_kind 1/2/3` (`X/Y/Z`).
    let mut pos = node.pos_phys;
    for ch in &set.property_channels {
        if ch.target_id != node.id {
            continue;
        }
        match ch.prop_kind {
            1 => {
                if let Some(v) = ch.sample(t) {
                    pos[0] = v;
                }
            }
            2 => {
                if let Some(v) = ch.sample(t) {
                    pos[1] = v;
                }
            }
            3 => {
                if let Some(v) = ch.sample(t) {
                    pos[2] = v;
                }
            }
            _ => {}
        }
    }
    pos
}

fn eval_dls_node_euler_forward(
    set: &DlsAnimationSet,
    node: &DlsCameraNode,
    t: f32,
) -> [f32; 3] {
    let mut euler = node.euler_rad;
    for ch in &set.property_channels {
        if ch.target_id != node.id {
            continue;
        }
        match ch.prop_kind {
            5 => {
                if let Some(deg) = ch.sample(t) {
                    euler[0] = deg.to_radians();
                }
            }
            6 => {
                if let Some(deg) = ch.sample(t) {
                    euler[1] = deg.to_radians();
                }
            }
            7 => {
                if let Some(deg) = ch.sample(t) {
                    euler[2] = deg.to_radians();
                }
            }
            _ => {}
        }
    }
    // Exact retail `RBR!0x00474420` `Rx(-ex) * Ry(-ey) * Rz(-ez)` Row 1 (Forward) (`Audit C L8`):
    // `M[1,0] = sz*cx - cz*sx*sy`, `M[1,1] = cz*cx + sz*sx*sy`, `M[1,2] = -sx*cy`.
    let ex = if euler[0].is_finite() { euler[0] } else { 0.0 };
    let ey = if euler[1].is_finite() { euler[1] } else { 0.0 };
    let ez = if euler[2].is_finite() { euler[2] } else { 0.0 };
    let (sx, cx) = ex.sin_cos();
    let (sy, cy) = ey.sin_cos();
    let (sz, cz) = ez.sin_cos();
    let fx = sz * cx - cz * sx * sy;
    let fy = cz * cx + sz * sx * sy;
    let fz = -sx * cy;
    let len = (fx * fx + fy * fy + fz * fz).sqrt();
    if len.is_finite() && len > 1e-6 {
        [fx / len, fy / len, fz / len]
    } else {
        [0.0, 1.0, 0.0]
    }
}

/// Complete parsed `.dls` (`MINAATAD`) file.
#[derive(Debug, Clone)]
pub struct DlsFile {
    pub major_version: u32,
    pub minor_version: u32,
    pub section_offsets: [i32; 10],
    pub strings: Vec<String>,
    pub animation_sets: Vec<DlsAnimationSet>,
    pub camera_splines: Vec<DlsCameraSpline>,
    pub camera_nodes: Vec<DlsCameraNode>,
    pub camera_descriptors: Vec<DlsCameraDescriptor>,
    pub particle_emitters: Vec<DlsParticleEmitter>,
    pub sound_emitters: Vec<DlsSoundEmitter>,
    pub respawn_spheres: Vec<DlsSphere>,
    /// Optional Finish Stop-Control Zone sphere from Section 8 (`section_offsets[8]`, `RBR!0x00478b50`).
    pub stop_control_sphere: Option<DlsSphere>,
    pub named_nodes: Vec<DlsNamedNodeRef>,
    /// Optional Rally School exercise gate/speed-zone definition parsed from `hdr[16]`
    /// (`RBR!0x00498840`).
    pub school_exercise: Option<DlsSchoolExercise>,
    /// Authored driveline stereo environmental reflection curves (`prop_kind 21..=24` in Section 0
    /// `hdr[5]/hdr[13]`, `RBR!0x00477e46 -> 0x004acba4`).
    pub acoustic_reflections: DlsAcousticReflections,
}

impl DlsFile {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<8>()?;
        if &magic != DLS_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "MINAATAD",
                actual: format!("{magic:02x?}"),
            });
        }
        let major_version = r.read_u32()?;
        let minor_version = r.read_u32()?;
        if major_version != 18 {
            return Err(FormatError::UnsupportedVersion {
                format: "dls",
                version: major_version,
            });
        }

        let mut section_offsets = [0i32; 10];
        for slot in &mut section_offsets {
            *slot = r.read_i32()?;
        }

        // Section 7 (`local_34`): null-terminated string pool (`u32 byte_len` + bytes).
        let str_pool_off = checked_section_offset(data.len(), section_offsets[7], "dls.strings")?;
        let mut sr = Reader::new(data);
        sr.seek(str_pool_off)?;
        let str_pool_len = sr.read_u32()? as usize;
        let str_pool_bytes = sr.read_bytes(str_pool_len)?;
        let strings = str_pool_bytes
            .split(|&b| b == 0)
            .filter(|s| !s.is_empty())
            .map(crate::reader::decode_latin1)
            .collect::<Vec<_>>();

        const MAX_DLS_STRING_COPY_BYTES: usize = 16 * 1024 * 1024;
        const MAX_DLS_TOTAL_RECORDS: usize = 500_000;
        let mut string_cache: HashMap<u32, String> = HashMap::new();
        let mut copied_string_bytes: usize = 0;
        let mut total_records: usize = 0;

        let mut read_pool_str = |rel: u32| -> Result<String> {
            let s = if let Some(cached) = string_cache.get(&rel) {
                cached.clone()
            } else {
                let off = rel as usize;
                let decoded = if off >= str_pool_bytes.len() {
                    format!("<invalid_str@{off:#x}>")
                } else {
                    let slice = &str_pool_bytes[off..];
                    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
                    crate::reader::decode_latin1(&slice[..end])
                };
                string_cache.insert(rel, decoded.clone());
                decoded
            };
            copied_string_bytes = copied_string_bytes.saturating_add(s.len());
            if copied_string_bytes > MAX_DLS_STRING_COPY_BYTES {
                return Err(FormatError::InvalidData {
                    context: "dls.strings",
                    detail: "decoded string references exceed memory budget".to_string(),
                });
            }
            Ok(s)
        };

        let mut add_records = |n: usize, ctx: &'static str| -> Result<()> {
            total_records = total_records.saturating_add(n);
            if total_records > MAX_DLS_TOTAL_RECORDS {
                return Err(FormatError::InvalidData {
                    context: ctx,
                    detail: format!("total DLS record count exceeds budget ({total_records})"),
                });
            }
            Ok(())
        };

        // Section 0 (`local_50[0]`): animation / driveline sets.
        let mut animation_sets = Vec::new();
        let mut school_exercise: Option<DlsSchoolExercise> = None;
        let mut acoustic_reflections = DlsAcousticReflections::default();
        if section_offsets[0] >= 0 {
            let sec0_off = checked_section_offset(data.len(), section_offsets[0], "dls.sets")?;
            let mut r0 = Reader::new(data);
            r0.seek(sec0_off)?;
            let set_count = r0.read_u32()? as usize;
            if set_count > 4096 || set_count.saturating_mul(8) > r0.remaining() {
                return Err(FormatError::InvalidData {
                    context: "dls.sets",
                    detail: format!("implausible animation set count: {set_count}"),
                });
            }
            let mut set_offs = Vec::with_capacity(set_count);
            let mut seen_set_offs = std::collections::HashSet::with_capacity(set_count);
            for _ in 0..set_count {
                let off = r0.read_u32()? as usize;
                let _unk = r0.read_u32()?;
                if seen_set_offs.insert(off) {
                    set_offs.push(off);
                }
            }

            for set_off in set_offs {
                let mut hr = Reader::new(data);
                hr.seek(set_off)?;
                let mut hdr = [0u32; 17];
                for word in &mut hdr {
                    *word = hr.read_u32()?;
                }
                let name = read_pool_str(hdr[0])?;
                let anim_id_count = hdr[1];

                // `hdr[1]` count at `hdr[9]`: animation target ID bindings (8 bytes each).
                let mut anim_ids = Vec::new();
                if hdr[1] > 0 {
                    let cnt = hdr[1] as usize;
                    let mut ar = Reader::new(data);
                    ar.seek(hdr[9] as usize)?;
                    let need = cnt.checked_mul(8).ok_or_else(|| FormatError::InvalidData {
                        context: "dls.anim_ids",
                        detail: format!("overflowing anim_id count {cnt}"),
                    })?;
                    if need > ar.remaining() {
                        return Err(FormatError::UnexpectedEof {
                            offset: ar.pos(),
                            needed: need,
                            available: ar.remaining(),
                        });
                    }
                    add_records(cnt, "dls.anim_ids")?;
                    anim_ids.reserve(cnt);
                    for _ in 0..cnt {
                        let target_id = ar.read_u32()?;
                        let kind = ar.read_u32()?;
                        anim_ids.push(DlsAnimId { target_id, kind });
                    }
                }

                // `hdr[2]` count at `hdr[10]` (`local_140[9]`): driveline camera/animation cuts (12 bytes each).
                let mut pacenotes = Vec::new();
                let mut camera_cuts = Vec::new();
                if hdr[2] > 0 {
                    let cnt = hdr[2] as usize;
                    let mut pr = Reader::new(data);
                    pr.seek(hdr[10] as usize)?;
                    let need = cnt.checked_mul(12).ok_or_else(|| FormatError::InvalidData {
                        context: "dls.cuts",
                        detail: format!("overflowing camera cut count {cnt}"),
                    })?;
                    if need > pr.remaining() {
                        return Err(FormatError::UnexpectedEof {
                            offset: pr.pos(),
                            needed: need,
                            available: pr.remaining(),
                        });
                    }
                    add_records(cnt, "dls.cuts")?;
                    pacenotes.reserve(cnt);
                    camera_cuts.reserve(cnt);
                    for _ in 0..cnt {
                        let note_type = pr.read_u32()?;
                        let distance = pr.read_f32()?;
                        let flags = pr.read_u32()?;
                        pacenotes.push(DlsPacenoteEntry {
                            note_type,
                            distance,
                            flags,
                        });
                        camera_cuts.push(DlsCameraCut {
                            anim_idx: note_type,
                            distance_m: distance,
                            is_exit: flags != 0,
                        });
                    }
                }

                // `hdr[3]` count at `hdr[11]`: 12-byte speed-lead animation trigger channels
                // `{anim_idx: u32, distance_m: f32, lead_s: f32}` (`RBR!0x00477ff0..0x0047807b`).
                let mut animation_triggers = Vec::new();
                if hdr[3] > 0 {
                    let cnt = hdr[3] as usize;
                    let mut atr = Reader::new(data);
                    atr.seek(hdr[11] as usize)?;
                    let need = cnt.checked_mul(12).ok_or_else(|| FormatError::InvalidData {
                        context: "dls.anim_triggers",
                        detail: format!("overflowing animation trigger count {cnt}"),
                    })?;
                    if need > atr.remaining() {
                        return Err(FormatError::UnexpectedEof {
                            offset: atr.pos(),
                            needed: need,
                            available: atr.remaining(),
                        });
                    }
                    add_records(cnt, "dls.anim_triggers")?;
                    animation_triggers.reserve(cnt);
                    for _ in 0..cnt {
                        let anim_idx = atr.read_u32()?;
                        let distance_m = atr.read_f32()?;
                        let lead_s = atr.read_f32()?;
                        if let Some(binding) = anim_ids.get(anim_idx as usize)
                            && distance_m.is_finite()
                            && lead_s.is_finite()
                        {
                            animation_triggers.push(DlsAnimationTrigger {
                                object_id: binding.target_id,
                                kind: binding.kind,
                                distance_m,
                                lead_s,
                            });
                        }
                    }
                }

                // `hdr[5]` count at `hdr[13]`: sequential packed animated property channels
                // (16-byte header `<target_id, prop_kind, n_keys, flags>` + `n_keys * 28`-byte
                // keyframes `<ktype, dist_m, val, tangents[4]>`). `prop_kind 1..=12` drive
                // camera/node animation (`RBR!0x00477a50`); `prop_kind 21..=24` encode
                // stage-baked stereo reflection distance/gain (`RBR!0x00477e46 -> 0x004acba4`).
                let mut property_channels = Vec::new();
                let mut far_clip_channel: Option<DlsPropertyChannel> = None;
                if hdr[5] > 0 {
                    let ch_count = hdr[5] as usize;
                    if ch_count > 16_384 {
                        return Err(FormatError::InvalidData {
                            context: "dls.prop_channels",
                            detail: format!("implausible property channel count {ch_count}"),
                        });
                    }
                    let mut cr = Reader::new(data);
                    cr.seek(hdr[13] as usize)?;
                    let mut set_refl = DlsAcousticReflections::default();
                    for _ in 0..ch_count {
                        let target_id = cr.read_u32()?;
                        let prop_kind = cr.read_u32()?;
                        let n_keys_u32 = cr.read_u32()?;
                        let ch_flags = cr.read_u32()?;
                        let n_keys = n_keys_u32 as usize;
                        if n_keys > 100_000 {
                            return Err(FormatError::InvalidData {
                                context: "dls.prop_channels",
                                detail: format!("implausible keyframe count {n_keys}"),
                            });
                        }
                        let need = n_keys * 28;
                        if need > cr.remaining() {
                            return Err(FormatError::UnexpectedEof {
                                offset: cr.pos(),
                                needed: need,
                                available: cr.remaining(),
                            });
                        }
                        if matches!(prop_kind, 21..=24) {
                            add_records(n_keys, "dls.reflections")?;
                            let mut keys = Vec::with_capacity(n_keys);
                            for _ in 0..n_keys {
                                let _ktype = cr.read_u32()?;
                                let distance_m = cr.read_f32()?;
                                let value = cr.read_f32()?;
                                cr.skip(16)?;
                                if distance_m.is_finite() && value.is_finite() {
                                    keys.push(DlsReflectionKey { distance_m, value });
                                }
                            }
                            keys.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
                            match prop_kind {
                                21 => set_refl.dist_l = keys,
                                22 => set_refl.dist_r = keys,
                                23 => set_refl.gain_l = keys,
                                24 => set_refl.gain_r = keys,
                                _ => {}
                            }
                        } else if matches!(prop_kind, 1..=12 | 16) {
                            add_records(n_keys, "dls.prop_channels")?;
                            let mut keys = Vec::with_capacity(n_keys);
                            for _ in 0..n_keys {
                                let ktype = cr.read_u32()?;
                                let time = cr.read_f32()?;
                                let value = cr.read_f32()?;
                                let t0 = cr.read_f32()?;
                                let t1 = cr.read_f32()?;
                                let t2 = cr.read_f32()?;
                                let t3 = cr.read_f32()?;
                                if time.is_finite() && value.is_finite() {
                                    keys.push(DlsPropertyKey {
                                        ktype,
                                        time,
                                        value,
                                        tangents: [t0, t1, t2, t3],
                                    });
                                }
                            }
                            keys.sort_by(|a, b| a.time.total_cmp(&b.time));
                            let ch = DlsPropertyChannel {
                                target_id,
                                prop_kind,
                                flags: ch_flags,
                                keys,
                            };
                            if prop_kind == 16 {
                                far_clip_channel = Some(ch);
                            } else {
                                property_channels.push(ch);
                            }
                        } else {
                            cr.skip(need)?;
                        }
                    }
                    if !set_refl.is_empty()
                        && (acoustic_reflections.is_empty()
                            || name.eq_ignore_ascii_case("Driveline"))
                    {
                        acoustic_reflections = set_refl;
                    }
                }

                // `hdr[6]` count at `hdr[14]` (`local_140[13]`): sorted 12-byte trigger records.
                let mut triggers = Vec::new();
                if hdr[6] > 0 {
                    let cnt = hdr[6] as usize;
                    let mut tr = Reader::new(data);
                    tr.seek(hdr[14] as usize)?;
                    let need = cnt.checked_mul(12).ok_or_else(|| FormatError::InvalidData {
                        context: "dls.triggers",
                        detail: format!("overflowing trigger count {cnt}"),
                    })?;
                    if need > tr.remaining() {
                        return Err(FormatError::UnexpectedEof {
                            offset: tr.pos(),
                            needed: need,
                            available: tr.remaining(),
                        });
                    }
                    add_records(cnt, "dls.triggers")?;
                    triggers.reserve(cnt);
                    for _ in 0..cnt {
                        triggers.push(DlsTriggerEntry {
                            field0: tr.read_u32()?,
                            field1: tr.read_u32()?,
                            field2: tr.read_u32()?,
                        });
                    }
                }

                // `hdr[7]` count at `hdr[15]` (`local_140[14]`): 20-byte named event records.
                let mut named_events = Vec::new();
                if hdr[7] > 0 {
                    let cnt = hdr[7] as usize;
                    let mut er = Reader::new(data);
                    er.seek(hdr[15] as usize)?;
                    let need = cnt.checked_mul(20).ok_or_else(|| FormatError::InvalidData {
                        context: "dls.named_events",
                        detail: format!("overflowing named event count {cnt}"),
                    })?;
                    if need > er.remaining() {
                        return Err(FormatError::UnexpectedEof {
                            offset: er.pos(),
                            needed: need,
                            available: er.remaining(),
                        });
                    }
                    add_records(cnt, "dls.named_events")?;
                    named_events.reserve(cnt);
                    for _ in 0..cnt {
                        let name_off = er.read_u32()?;
                        let field1 = er.read_u32()?;
                        let field2 = er.read_u32()?;
                        let field3 = er.read_u32()?;
                        let flags = er.read_u32()?;
                        named_events.push(DlsNamedEvent {
                            name: read_pool_str(name_off)?,
                            field1,
                            field2,
                            field3,
                            flags,
                        });
                    }
                }

                // `hdr[16]`: optional Rally School exercise block (`RBR!0x00498840`, magic = 6).
                // Retail skips `magic_ver != 6` cleanly (`0x00498882`, e.g. RSF `track-127_{N,O}.dls`,
                // `track-151_{M,O}.dls`), while OOB `hdr[16]` offsets, `>256` counts, truncated
                // `magic_ver == 6` tables, or string-pool budget overflows must return `Err` (`A1-O5-1`).
                if hdr[16] > 0 {
                    let hdr16_off = hdr[16] as usize;
                    if hdr16_off.saturating_add(28) > data.len() {
                        return Err(FormatError::UnexpectedEof {
                            offset: hdr16_off,
                            needed: 28,
                            available: data.len().saturating_sub(hdr16_off),
                        });
                    }
                    let mut exr = Reader::new(data);
                    exr.seek(hdr16_off)?;
                    let magic_ver = exr.read_u32()?;
                    if magic_ver == 6 {
                        let n_gates = exr.read_u32()?;
                        let n_zones = exr.read_u32()?;
                        let n_cues = exr.read_u32()?;
                        let t0 = exr.read_f32()?;
                        let t1 = exr.read_f32()?;
                        let t2 = exr.read_f32()?;
                        let ng = n_gates as usize;
                        let nz = n_zones as usize;
                        let nc = n_cues as usize;
                        if ng > 256 || nz > 256 || nc > 256 {
                            return Err(FormatError::InvalidData {
                                context: "dls.school_exercise",
                                detail: format!(
                                    "school exercise table count out of bounds (gates={ng}, zones={nz}, cues={nc})"
                                ),
                            });
                        }
                        let bytes_needed = ng
                            .checked_mul(40)
                            .and_then(|g| nz.checked_mul(24).and_then(|z| g.checked_add(z)))
                            .and_then(|gz| nc.checked_mul(8).and_then(|c| gz.checked_add(c)))
                            .ok_or_else(|| FormatError::InvalidData {
                                context: "dls.school_exercise",
                                detail: "overflowing school exercise section size".to_string(),
                            })?;
                        if bytes_needed > exr.remaining() {
                            return Err(FormatError::UnexpectedEof {
                                offset: exr.pos(),
                                needed: bytes_needed,
                                available: exr.remaining(),
                            });
                        }
                        add_records(ng + nz + nc, "dls.school_exercise")?;
                        let mut gates = Vec::with_capacity(ng);
                        for _ in 0..ng {
                            let gate_type = exr.read_u32()?;
                            let grade_tiers = exr.read_u32()?;
                            let distance_m = exr.read_f32()?;
                            let thr0 = exr.read_f32()?;
                            let thr1 = exr.read_f32()?;
                            let thr2 = exr.read_f32()?;
                            let flags = exr.read_u32()?;
                            let fail_off = exr.read_i32()?;
                            let early_off = exr.read_i32()?;
                            let late_off = exr.read_i32()?;
                            let resolve_opt =
                                |off: i32,
                                 rps: &mut dyn FnMut(u32) -> Result<String>|
                                 -> Result<(Option<String>, bool)> {
                                    if off == -2 {
                                        Ok((None, true))
                                    } else if off >= 0 {
                                        let s = rps(off as u32)?;
                                        let key = (!s.is_empty() && !s.starts_with("<invalid_str@"))
                                            .then_some(s);
                                        Ok((key, false))
                                    } else {
                                        Ok((None, false))
                                    }
                                };
                            let (fail_key, suppress_fail) =
                                resolve_opt(fail_off, &mut read_pool_str)?;
                            let (early_key, suppress_early) =
                                resolve_opt(early_off, &mut read_pool_str)?;
                            let (late_key, suppress_late) =
                                resolve_opt(late_off, &mut read_pool_str)?;
                            gates.push(DlsSchoolGate {
                                gate_type,
                                grade_tiers,
                                distance_m,
                                thresholds_m: [thr0, thr1, thr2],
                                flags,
                                fail_key,
                                early_key,
                                late_key,
                                suppress_fail,
                                suppress_early,
                                suppress_late,
                            });
                        }
                        let mut speed_zones = Vec::with_capacity(nz);
                        for _ in 0..nz {
                            let target_speed_kmh = exr.read_f32()?;
                            let start_m = exr.read_f32()?;
                            let end_m = exr.read_f32()?;
                            let fail_key_off = exr.read_i32()?;
                            let min_speed_kmh = exr.read_f32()?;
                            let max_speed_kmh = exr.read_f32()?;
                            // `RBR!0x00498a1b..0x00498ac3`: defaults to `target ± 20 km/h`
                            // and only overrides when BOTH raw bounds are non-zero (e.g.
                            // Rally School `B2` zone 1 has `target=20, min=0, max=0` -> `0..40`).
                            let (eff_min, eff_max) =
                                if min_speed_kmh != 0.0 && max_speed_kmh != 0.0 {
                                    (min_speed_kmh, max_speed_kmh)
                                } else {
                                    ((target_speed_kmh - 20.0).max(0.0), target_speed_kmh + 20.0)
                                };
                            let fail_key = if fail_key_off > 0 {
                                let s = read_pool_str(fail_key_off as u32)?;
                                (!s.is_empty() && !s.starts_with("<invalid_str@")).then_some(s)
                            } else {
                                None
                            };
                            speed_zones.push(DlsSchoolSpeedZone {
                                target_speed_kmh,
                                start_m,
                                end_m,
                                min_speed_kmh: eff_min,
                                max_speed_kmh: eff_max,
                                fail_key,
                            });
                        }
                        let mut instructor_cues = Vec::with_capacity(nc);
                        for _ in 0..nc {
                            let distance_m = exr.read_f32()?;
                            let cue_str_off = exr.read_u32()?;
                            let raw_seq = read_pool_str(cue_str_off)?;
                            let clip_sequence = if raw_seq.starts_with("<invalid_str@") {
                                String::new()
                            } else {
                                raw_seq
                            };
                            let clip_ids = parse_school_cue_clip_ids(&clip_sequence);
                            if distance_m.is_finite() && !clip_ids.is_empty() {
                                instructor_cues.push(DlsSchoolInstructorCue {
                                    distance_m,
                                    clip_sequence,
                                    clip_ids,
                                });
                            }
                        }
                        if school_exercise.is_none() || name.eq_ignore_ascii_case("Driveline") {
                            school_exercise = Some(DlsSchoolExercise {
                                gates,
                                speed_zones,
                                instructor_cues,
                                time_thresholds_s: [t0, t1, t2],
                            });
                        }
                    }
                }

                animation_sets.push(DlsAnimationSet {
                    name,
                    anim_id_count,
                    anim_ids,
                    pacenotes,
                    camera_cuts,
                    animation_triggers,
                    property_channels,
                    far_clip_channel,
                    triggers,
                    named_events,
                    spline_data_offset: hdr[16],
                });
            }
        }

        // Section 1 (`section_offsets[1]`): camera path splines (`RBR!0x00479020`).
        let mut camera_splines = Vec::new();
        if section_offsets[1] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[1], "dls.splines")?;
            let mut spr = Reader::new(data);
            spr.seek(off)?;
            let count = spr.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.splines",
                    detail: format!("implausible spline count: {count}"),
                });
            }
            let min_need = count.checked_mul(12).ok_or_else(|| FormatError::InvalidData {
                context: "dls.splines",
                detail: format!("overflowing spline count {count}"),
            })?;
            if min_need > spr.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: spr.pos(),
                    needed: min_need,
                    available: spr.remaining(),
                });
            }
            camera_splines.reserve(count);
            for _ in 0..count {
                let group_id = spr.read_u32()?;
                let spline_id = spr.read_u32()?;
                let key_count = spr.read_u32()? as usize;
                if key_count > 100_000 {
                    return Err(FormatError::InvalidData {
                        context: "dls.splines",
                        detail: format!("implausible spline key count {key_count}"),
                    });
                }
                let need = key_count * 44;
                if need > spr.remaining() {
                    return Err(FormatError::UnexpectedEof {
                        offset: spr.pos(),
                        needed: need,
                        available: spr.remaining(),
                    });
                }
                add_records(key_count, "dls.splines")?;
                let mut points_phys = Vec::with_capacity(key_count);
                let mut keys = Vec::with_capacity(key_count);
                let mut prev_arc_m = 0.0f32;
                for _ in 0..key_count {
                    // `RBR!0x004791d0..0x00479283`: 44-byte spline key:
                    // dword 0 = flags (`0`=Hermite, `0x200`=linear, `0x400`=step),
                    // dwords 1..=3 = pos_phys, dwords 4..=6 = in_tangent (negated at load!),
                    // dwords 7..=9 = out_tangent, dword 10 = cum_arc_len_m.
                    let flags = spr.read_u32()?;
                    let pos_raw = spr.read_vec3()?;
                    let in_raw = spr.read_vec3()?;
                    let out_raw = spr.read_vec3()?;
                    let arc_raw = spr.read_f32()?;
                    let san_v3 = |v: [f32; 3]| {
                        [
                            if v[0].is_finite() { v[0] } else { 0.0 },
                            if v[1].is_finite() { v[1] } else { 0.0 },
                            if v[2].is_finite() { v[2] } else { 0.0 },
                        ]
                    };
                    let pos_phys = san_v3(pos_raw);
                    let in_clean = san_v3(in_raw);
                    let out_tangent_phys = san_v3(out_raw);
                    let cum_arc_len_m = if arc_raw.is_finite() {
                        arc_raw.max(prev_arc_m)
                    } else {
                        prev_arc_m
                    };
                    prev_arc_m = cum_arc_len_m;
                    points_phys.push(pos_phys);
                    keys.push(DlsSplineKey {
                        flags,
                        pos_phys,
                        in_tangent_phys: [-in_clean[0], -in_clean[1], -in_clean[2]],
                        out_tangent_phys,
                        cum_arc_len_m,
                    });
                }
                camera_splines.push(DlsCameraSpline {
                    group_id,
                    spline_id,
                    points_phys,
                    keys,
                });
            }
        }

        // Section 2 (`section_offsets[2]`): 56-byte camera/prop nodes (`RBR!0x00479020`).
        let mut camera_nodes = Vec::new();
        if section_offsets[2] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[2], "dls.cam_nodes")?;
            let mut nr = Reader::new(data);
            nr.seek(off)?;
            let count = nr.read_u32()? as usize;
            if count > 16_384 {
                return Err(FormatError::InvalidData {
                    context: "dls.cam_nodes",
                    detail: format!("implausible camera node count: {count}"),
                });
            }
            let need = count.checked_mul(56).ok_or_else(|| FormatError::InvalidData {
                context: "dls.cam_nodes",
                detail: format!("overflowing camera node count {count}"),
            })?;
            if need > nr.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: nr.pos(),
                    needed: need,
                    available: nr.remaining(),
                });
            }
            add_records(count, "dls.cam_nodes")?;
            camera_nodes.reserve(count);
            for _ in 0..count {
                let id = nr.read_u32()?;
                let sub_id = nr.read_u32()?;
                let path_group = nr.read_u32()?;
                let path_spline = nr.read_u32()?;
                let pos_phys = nr.read_vec3()?;
                let euler_deg = nr.read_vec3()?;
                let extra = nr.read_vec3()?;
                let flags = nr.read_u32()?;
                camera_nodes.push(DlsCameraNode {
                    id,
                    sub_id,
                    path_group,
                    path_spline,
                    pos_phys,
                    euler_rad: [
                        euler_deg[0] * (PI / 180.0),
                        euler_deg[1] * (PI / 180.0),
                        euler_deg[2] * (PI / 180.0),
                    ],
                    extra,
                    flags,
                });
            }
        }

        // Section 3 (`section_offsets[3]`): 24-byte TV camera descriptors (`RBR!0x00479020`).
        let mut camera_descriptors = Vec::new();
        if section_offsets[3] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[3], "dls.cam_descs")?;
            let mut cr = Reader::new(data);
            cr.seek(off)?;
            let count = cr.read_u32()? as usize;
            if count > 16_384 {
                return Err(FormatError::InvalidData {
                    context: "dls.cam_descs",
                    detail: format!("implausible camera descriptor count: {count}"),
                });
            }
            let need = count.checked_mul(24).ok_or_else(|| FormatError::InvalidData {
                context: "dls.cam_descs",
                detail: format!("overflowing camera descriptor count {count}"),
            })?;
            if need > cr.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: cr.pos(),
                    needed: need,
                    available: cr.remaining(),
                });
            }
            add_records(count, "dls.cam_descs")?;
            camera_descriptors.reserve(count);
            for _ in 0..count {
                let cam_id = cr.read_u32()?;
                let target_id = cr.read_u32()?;
                let fov_deg = cr.read_f32()?;
                let zoom_or_lead = cr.read_f32()?;
                let flags = cr.read_u32()?;
                let param5 = cr.read_f32()?;
                camera_descriptors.push(DlsCameraDescriptor {
                    cam_id,
                    target_id,
                    fov_deg,
                    zoom_or_lead,
                    flags,
                    param5,
                });
            }
        }

        // Section 4 (`local_40`): particle emitters (`FUN_005e96f0`).
        let mut particle_emitters = Vec::new();
        if section_offsets[4] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[4], "dls.emitters")?;
            let mut er = Reader::new(data);
            er.seek(off)?;
            let count = er.read_u32()? as usize;
            if count > 4096 || count.saturating_mul(12) > er.remaining() {
                return Err(FormatError::InvalidData {
                    context: "dls.emitters",
                    detail: format!("implausible emitter count: {count}"),
                });
            }
            add_records(count, "dls.emitters")?;
            particle_emitters.reserve(count);
            for _ in 0..count {
                let name_off = er.read_u32()?;
                let dummy_id = er.read_u32()?;
                let max_dist_sq = er.read_f32()?;
                particle_emitters.push(DlsParticleEmitter {
                    name: read_pool_str(name_off)?,
                    dummy_id,
                    max_dist_sq,
                });
            }
        }

        // Section 5 (`local_3c`): 28-byte sound/flyby emitters (`RBR!0x00479020`).
        let mut sound_emitters = Vec::new();
        if section_offsets[5] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[5], "dls.sound_emitters")?;
            let mut sr5 = Reader::new(data);
            sr5.seek(off)?;
            let count = sr5.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.sound_emitters",
                    detail: format!("implausible sound emitter count: {count}"),
                });
            }
            let need = count.checked_mul(28).ok_or_else(|| FormatError::InvalidData {
                context: "dls.sound_emitters",
                detail: format!("overflowing sound emitter count {count}"),
            })?;
            if need > sr5.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: sr5.pos(),
                    needed: need,
                    available: sr5.remaining(),
                });
            }
            add_records(count, "dls.sound_emitters")?;
            sound_emitters.reserve(count);
            for _ in 0..count {
                let node_id = sr5.read_u32()?;
                let name_off = sr5.read_u32()?;
                let volume = sr5.read_f32()?;
                let param0 = sr5.read_f32()?;
                let params = sr5.read_vec3()?;
                sound_emitters.push(DlsSoundEmitter {
                    node_id,
                    name: read_pool_str(name_off)?,
                    volume,
                    param0,
                    params,
                });
            }
        }

        // Section 6 (`local_38`): respawn spheres (`[f32; 4]`).
        let mut respawn_spheres = Vec::new();
        if section_offsets[6] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[6], "dls.respawn")?;
            let mut rr = Reader::new(data);
            rr.seek(off)?;
            let count = rr.read_u32()? as usize;
            if count > 4096 || count.saturating_mul(16) > rr.remaining() {
                return Err(FormatError::InvalidData {
                    context: "dls.respawn",
                    detail: format!("implausible respawn sphere count: {count}"),
                });
            }
            add_records(count, "dls.respawn")?;
            respawn_spheres.reserve(count);
            for _ in 0..count {
                let center = rr.read_vec3()?;
                let radius = rr.read_f32()?;
                respawn_spheres.push(DlsSphere { center, radius });
            }
        }

        // Section 8 (`local_30`): optional Finish Stop-Control Zone sphere (`-1` if absent,
        // `RBR!0x00478b50`).
        let stop_control_sphere = if section_offsets[8] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[8], "dls.stop_control")?;
            let mut hr = Reader::new(data);
            hr.seek(off)?;
            let center = hr.read_vec3()?;
            let radius = hr.read_f32()?;
            Some(DlsSphere { center, radius })
        } else {
            None
        };

        // Section 9 (`local_2c`): named node references `(node_id, str_off)` (`RBR!0x00479020`, `0x005fe890`).
        let mut named_nodes = Vec::new();
        if section_offsets[9] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[9], "dls.named_nodes")?;
            let mut nr9 = Reader::new(data);
            nr9.seek(off)?;
            let count = nr9.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.named_nodes",
                    detail: format!("implausible named node count: {count}"),
                });
            }
            let need = count.checked_mul(8).ok_or_else(|| FormatError::InvalidData {
                context: "dls.named_nodes",
                detail: format!("overflowing named node count {count}"),
            })?;
            if need > nr9.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: nr9.pos(),
                    needed: need,
                    available: nr9.remaining(),
                });
            }
            add_records(count, "dls.named_nodes")?;
            named_nodes.reserve(count);
            for _ in 0..count {
                let node_id = nr9.read_u32()?;
                let name_off = nr9.read_u32()?;
                named_nodes.push(DlsNamedNodeRef {
                    node_id,
                    name: read_pool_str(name_off)?,
                });
            }
        }

        Ok(Self {
            major_version,
            minor_version,
            section_offsets,
            strings,
            animation_sets,
            camera_splines,
            camera_nodes,
            camera_descriptors,
            particle_emitters,
            sound_emitters,
            respawn_spheres,
            stop_control_sphere,
            named_nodes,
            school_exercise,
            acoustic_reflections,
        })
    }

    /// Returns true if `pos_phys` (RBR Physics RH Z-up world space) lies inside any `.dls`
    /// Section-6 spectator/siren sphere (`RBR!0x004d5d8f -> 0x00477310`).
    #[must_use]
    pub fn contains_siren_sphere(&self, pos_phys: [f32; 3]) -> bool {
        if !pos_phys.iter().all(|v| v.is_finite()) {
            return false;
        }
        self.respawn_spheres.iter().any(|s| {
            if !s.radius.is_finite() || s.radius <= 0.0 {
                return false;
            }
            let dx = pos_phys[0] - s.center[0];
            let dy = pos_phys[1] - s.center[1];
            let dz = pos_phys[2] - s.center[2];
            dx * dx + dy * dy + dz * dz <= s.radius * s.radius
        })
    }

    /// Returns the parsed Rally School exercise block (`hdr[16]`, `RBR!0x00498840`) if present.
    #[must_use]
    pub fn school_exercise(&self) -> Option<&DlsSchoolExercise> {
        self.school_exercise.as_ref()
    }

    /// Resolves a `.dls` section-9 named node (`start_animation1`, `end_animation0`, etc.) to its
    /// authored 56-byte `DlsCameraNode` 3D pose from section 2 (`RBR!0x00479020`, `0x005fe890`).
    #[must_use]
    pub fn resolve_named_node(&self, name: &str) -> Option<DlsCameraNode> {
        let entry = self
            .named_nodes
            .iter()
            .find(|n| n.name.eq_ignore_ascii_case(name))?;
        self.camera_nodes.iter().copied().find(|c| c.id == entry.node_id)
    }

    /// Resolves all authored trackside TV camera zones along the `"Driveline"` animation set
    /// (`RBR!0x00479020`, `0x00475d40`), sorted ascending by `enter_m`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00479020, rbr_sse_non4gb:0x00475d40
    #[must_use]
    pub fn tv_camera_zones(&self) -> Vec<DlsTvCameraZone> {
        let Some(dl) = self.driveline_set() else {
            return Vec::new();
        };
        if self.camera_descriptors.is_empty() || self.camera_nodes.is_empty() {
            return Vec::new();
        }
        let node_by_id: HashMap<u32, DlsCameraNode> =
            self.camera_nodes.iter().copied().map(|n| (n.id, n)).collect();
        let desc_by_id: HashMap<u32, DlsCameraDescriptor> = self
            .camera_descriptors
            .iter()
            .copied()
            .map(|d| (d.cam_id, d))
            .collect();

        // Collect all camera cuts whose `anim_ids[anim_idx].target_id` matches a TV camera descriptor.
        let mut enters: Vec<(u32, f32, Option<f32>)> = Vec::new();
        for cut in &dl.camera_cuts {
            if !cut.distance_m.is_finite() {
                continue;
            }
            let Some(binding) = dl.anim_ids.get(cut.anim_idx as usize) else {
                continue;
            };
            let cam_id = binding.target_id;
            if !desc_by_id.contains_key(&cam_id) || !node_by_id.contains_key(&cam_id) {
                continue;
            }
            if !cut.is_exit {
                enters.push((cam_id, cut.distance_m, None));
            } else if let Some(slot) = enters
                .iter_mut()
                .rev()
                .find(|(id, _, exit)| *id == cam_id && exit.is_none())
            {
                slot.2 = Some(cut.distance_m);
            }
        }

        enters.sort_by(|a, b| a.1.total_cmp(&b.1));

        // Fill in implicit exit distances (as seen in `track-12_O.dls`) from the next camera's enter_m.
        const MAX_TOTAL_ZONE_SPLINE_POINTS: usize = 200_000;
        let spline_by_key: HashMap<(u32, u32), &[ [f32; 3] ]> = self
            .camera_splines
            .iter()
            .map(|s| ((s.group_id, s.spline_id), s.points_phys.as_slice()))
            .collect();
        let mut cloned_spline_points = 0usize;
        let mut zones = Vec::with_capacity(enters.len());
        for i in 0..enters.len() {
            let (cam_id, enter_m, explicit_exit) = enters[i];
            let next_enter = enters.get(i + 1).map_or(f32::INFINITY, |e| e.1);
            let exit_m = explicit_exit
                .filter(|&ex| ex > enter_m)
                .unwrap_or(next_enter);
            let node = node_by_id[&cam_id];
            let desc = desc_by_id[&cam_id];
            let path_points_phys = if node.path_group != 0 || node.path_spline != 0 {
                spline_by_key
                    .get(&(node.path_group, node.path_spline))
                    .and_then(|pts| {
                        let next_total = cloned_spline_points.saturating_add(pts.len());
                        if next_total <= MAX_TOTAL_ZONE_SPLINE_POINTS {
                            cloned_spline_points = next_total;
                            Some(pts.to_vec())
                        } else {
                            None
                        }
                    })
                    .unwrap_or_default()
            } else {
                Vec::new()
            };
            // `RBR!0x00474ee0` + `0x00489f70..0x0048a14c`:
            // - `-16 (0xffff_fff0)` / `-15 (0xffff_fff1)` cut to Onboard/Bumper Mode 4 (`0x00485120`)
            // - `-14 (0xffff_fff2)` cuts to Chase Mode 1 (`0x00486530`)
            // - `-1 (0xffff_ffff)` tracks the player car from trackside (or helicopter when `flags & 2`)
            // - other non-zero target IDs aim at a static `DlsCameraNode`
            // - `0` keeps fixed authored `euler_rad`.
            let mode = desc.tv_mode();
            let is_helicopter = mode == DlsTvCameraMode::Helicopter;
            let track_player_car = matches!(
                mode,
                DlsTvCameraMode::TracksideFollowCar | DlsTvCameraMode::Helicopter
            );
            let target_pos_phys = if mode == DlsTvCameraMode::TracksideLookAtNode {
                node_by_id.get(&desc.target_id).map(|n| n.pos_phys)
            } else {
                None
            };
            // Exact `NGP.dll!0x100089bd..0x100089ee` (`rbr_stage_load_dls` hook) & `RBR!0x0048a149`
            // (`A1-O3-4`): substitute `0.5 m` (`DAT_10185000`) whenever DLS Section-3 `desc.param5 <= 0.01 m`
            // (or non-finite), otherwise copy `desc.param5` verbatim without synthetic floor/cap.
            let near_clip = if !desc.param5.is_finite() || desc.param5 <= 0.01 {
                0.5
            } else {
                desc.param5
            };
            zones.push(DlsTvCameraZone {
                cam_id,
                enter_m,
                exit_m,
                pos_phys: node.pos_phys,
                euler_rad: node.euler_rad,
                fov_deg: if desc.fov_deg.is_finite()
                    && desc.fov_deg >= 10.0
                    && desc.fov_deg < 130.0
                {
                    desc.fov_deg
                } else {
                    60.0
                },
                zoom_or_lead: desc.zoom_or_lead,
                near_clip,
                mode,
                track_player_car,
                is_helicopter,
                is_knockable: desc.is_knockable_cam(),
                target_pos_phys,
                path_points_phys,
            });
        }
        zones
    }

    /// Evaluates the stage's DLS `prop_kind == 16` far-clip / draw-distance channel at
    /// `driveline_dist_m` (`RBR!0x00477d80`; present in `64/90` shipped `.dls` files).
    ///
    /// Provenance: rbr_sse_non4gb:0x00477d80
    #[must_use]
    pub fn eval_far_clip_m(&self, driveline_dist_m: f32) -> Option<f32> {
        let ch = self
            .driveline_set()
            .and_then(|s| s.far_clip_channel.as_ref())
            .or_else(|| {
                self.animation_sets
                    .iter()
                    .find_map(|s| s.far_clip_channel.as_ref())
            })?;
        let v = ch.sample(driveline_dist_m)?;
        (v.is_finite() && v > 10.0).then_some(v)
    }

    /// Finds the stage's driveline animation set (case-insensitive `"Driveline"` / `"DriveLine"`).
    #[must_use]
    pub fn driveline_set(&self) -> Option<&DlsAnimationSet> {
        self.animation_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case("Driveline"))
    }

    /// Returns the authored `Start (21)` trigger distance in meters from the `"Driveline"`
    /// animation set, independent of whether `Finish (22)` is present (`RBR!0x00476180`).
    #[must_use]
    pub fn start_marker_m(&self) -> Option<f32> {
        let dl = self.driveline_set()?;
        let mut start_m = None;
        for t in &dl.triggers {
            let d = t.distance_m();
            if d.is_finite() && t.note_id() == 21 {
                start_m = Some(d);
            }
        }
        start_m
    }

    /// Extracts sorted stage timing markers (`Start=21`, `Split=23`, `Finish=22`, `Stop=24`)
    /// from the `"Driveline"` animation set's trigger table, resolving each marker independently
    /// (`RBR!0x00476180` Start -> `0.0`, `0x004761d0 -> 0x0050ad40` Finish -> `fallback_finish_m`,
    /// `0x00476620` Split).
    #[must_use]
    pub fn stage_markers_with_fallback(&self, fallback_finish_m: Option<f32>) -> Option<DlsStageMarkers> {
        let dl = self.driveline_set()?;
        let mut start_m = None;
        let mut finish_m = None;
        let mut stop_m = None;
        let mut splits = Vec::new();
        for t in &dl.triggers {
            let d = t.distance_m();
            if !d.is_finite() {
                continue;
            }
            match t.note_id() {
                21 => start_m = Some(d),
                22 => finish_m = Some(d),
                23 => splits.push(d),
                24 => stop_m = Some(d),
                _ => {}
            }
        }
        splits.sort_by(f32::total_cmp);
        let start = start_m.unwrap_or(0.0);
        let finish = finish_m.or_else(|| fallback_finish_m.filter(|d| d.is_finite()))?;
        Some(DlsStageMarkers {
            start_m: start,
            split1_m: splits.first().copied(),
            split2_m: splits.get(1).copied(),
            finish_m: finish,
            stop_control_m: stop_m,
        })
    }

    /// Extracts sorted stage timing markers (`Start=21`, `Split=23`, `Finish=22`, `Stop=24`)
    /// from the `"Driveline"` animation set's trigger table when `Finish (22)` is authored.
    #[must_use]
    pub fn stage_markers(&self) -> Option<DlsStageMarkers> {
        self.stage_markers_with_fallback(None)
    }

    /// Extracts all co-driver callout notes (excluding stage timing IDs `21`, `23`, `24`,
    /// bare distance link placeholders `13`, and `PaceNote.dll` control/filename metadata IDs
    /// `0x0fea..=0x0fff`) sorted ascending by driveline distance in meters, with sanitized
    /// persistent modifier flags.
    #[must_use]
    pub fn callout_notes(&self) -> Vec<DlsCalloutNote> {
        let Some(dl) = self.driveline_set() else {
            return Vec::new();
        };
        let mut notes: Vec<DlsCalloutNote> = dl
            .triggers
            .iter()
            .filter_map(|t| {
                let d = t.distance_m();
                let id = t.note_id();
                if !d.is_finite()
                    || matches!(id, 13 | 21 | 23 | 24)
                    || crate::pacenote::is_non_callout_metadata_id(id)
                {
                    return None;
                }
                Some(DlsCalloutNote {
                    note_id: id,
                    flags: crate::pacenote::flags::sanitize_callout_flags(t.flags()),
                    distance_m: d,
                })
            })
            .collect();
        notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        notes
    }

    /// Extracts `PaceNote.dll` dynamic callout control notes (`0x0fea CALLOUT_ADJUST`,
    /// `0x0feb EMPTY_CALL`, `0x0ff5 CALLOUT_TIME`, `0x0ff6 CALLOUT_DISTANCE`;
    /// `PaceNote.dll!0x10033a04..0x10033a70`, `D1-1`) sorted ascending by driveline distance.
    #[must_use]
    pub fn callout_control_notes(&self) -> Vec<DlsControlNote> {
        let Some(dl) = self.driveline_set() else {
            return Vec::new();
        };
        let mut notes: Vec<DlsControlNote> = dl
            .triggers
            .iter()
            .filter_map(DlsTriggerEntry::as_control_note)
            .collect();
        notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        notes
    }

    /// Returns all `"Driveline"` speed-lead animation triggers (`hdr[3]`/`hdr[11]`, `RBR!0x00477ff0`).
    #[must_use]
    pub fn driveline_animation_triggers(&self) -> &[DlsAnimationTrigger] {
        self.driveline_set()
            .map_or(&[], |dl| dl.animation_triggers.as_slice())
    }

    /// Extracts runtime co-driver pacenotes **including** `DISTANCE_CALL (13)` markers (`RG-5`:
    /// retail `RBR!0x004b663f` uses `type 13` to clear pending `AND` links and mark explicit
    /// distance call boundaries), sorted ascending by driveline distance.
    #[must_use]
    pub fn callout_notes_for_runtime(&self) -> Vec<DlsCalloutNote> {
        let Some(dl) = self.driveline_set() else {
            return Vec::new();
        };
        let mut notes: Vec<DlsCalloutNote> = dl
            .triggers
            .iter()
            .filter_map(|t| {
                let d = t.distance_m();
                let id = t.note_id();
                if !d.is_finite()
                    || matches!(id, 21 | 23 | 24)
                    || crate::pacenote::is_non_callout_metadata_id(id)
                {
                    return None;
                }
                Some(DlsCalloutNote {
                    note_id: id,
                    flags: crate::pacenote::flags::sanitize_callout_flags(t.flags()),
                    distance_m: d,
                })
            })
            .collect();
        notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        notes
    }

    /// Rewrites ONLY the `"Driveline"` animation set's pacenote trigger table (`hdr[6]`/`hdr[14]`)
    /// inside an existing `.dls` byte stream, preserving all non-callout triggers (`13 | 21 | 23 |
    /// 24 | 0x0fea..=0x0fff`), stage markers, splines, cameras, emitters, named nodes, and Rally
    /// School exercise data while shifting all affected file offsets with checked arithmetic.
    ///
    /// Verified across all 90 shipped RSF/vanilla `.dls` files (including `hdr[6] == 0`
    /// `track-68_M.dls`, `0x0ffe`/`0x0fff` `track-151_{M,O}.dls`, and multi-set stages).
    pub fn patch_pacenote_triggers(
        original_bytes: &[u8],
        callout_notes: &[DlsCalloutNote],
        fallback_id_for: impl Fn(u32) -> Option<u32>,
    ) -> Result<Vec<u8>> {
        if original_bytes.len() < 56 {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: 56,
                available: original_bytes.len(),
            });
        }
        if &original_bytes[0..8] != DLS_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "MINAATAD",
                actual: format!("{:02x?}", &original_bytes[0..8]),
            });
        }
        let major_version = u32::from_le_bytes(original_bytes[8..12].try_into().unwrap());
        if major_version != 18 {
            return Err(FormatError::UnsupportedVersion {
                format: "dls",
                version: major_version,
            });
        }

        let mut section_offsets = [0i32; 10];
        for (i, slot) in section_offsets.iter_mut().enumerate() {
            let off = 16 + i * 4;
            *slot = i32::from_le_bytes(original_bytes[off..off + 4].try_into().unwrap());
        }
        let sec0_off = checked_section_offset(original_bytes.len(), section_offsets[0], "dls.sets")?;
        let str_pool_off =
            checked_section_offset(original_bytes.len(), section_offsets[7], "dls.strings")?;
        if str_pool_off + 4 > original_bytes.len() {
            return Err(FormatError::UnexpectedEof {
                offset: str_pool_off,
                needed: 4,
                available: original_bytes.len() - str_pool_off,
            });
        }
        let str_pool_len = u32::from_le_bytes(
            original_bytes[str_pool_off..str_pool_off + 4]
                .try_into()
                .unwrap(),
        ) as usize;
        if str_pool_off + 4 + str_pool_len > original_bytes.len() {
            return Err(FormatError::UnexpectedEof {
                offset: str_pool_off + 4,
                needed: str_pool_len,
                available: original_bytes.len().saturating_sub(str_pool_off + 4),
            });
        }
        let str_pool_bytes = &original_bytes[str_pool_off + 4..str_pool_off + 4 + str_pool_len];
        let read_pool_str = |rel: u32| -> String {
            let off = rel as usize;
            if off >= str_pool_bytes.len() {
                return String::new();
            }
            let slice = &str_pool_bytes[off..];
            let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
            crate::reader::decode_latin1(&slice[..end])
        };

        if sec0_off + 4 > original_bytes.len() {
            return Err(FormatError::UnexpectedEof {
                offset: sec0_off,
                needed: 4,
                available: original_bytes.len() - sec0_off,
            });
        }
        let set_count =
            u32::from_le_bytes(original_bytes[sec0_off..sec0_off + 4].try_into().unwrap()) as usize;
        let table_need = set_count
            .checked_mul(8)
            .and_then(|b| sec0_off.checked_add(4)?.checked_add(b))
            .ok_or_else(|| FormatError::InvalidData {
                context: "dls.patch",
                detail: format!("overflowing set_count {set_count}"),
            })?;
        if set_count > 4096 || table_need > original_bytes.len() {
            return Err(FormatError::InvalidData {
                context: "dls.patch",
                detail: format!("invalid set_count {set_count}"),
            });
        }

        let mut set_offs = Vec::with_capacity(set_count);
        let mut set_hdrs = Vec::with_capacity(set_count);
        let mut dl_idx: Option<usize> = None;
        for i in 0..set_count {
            let entry_off = sec0_off + 4 + i * 8;
            let set_off = u32::from_le_bytes(
                original_bytes[entry_off..entry_off + 4].try_into().unwrap(),
            ) as usize;
            if set_off + 68 > original_bytes.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: set_off,
                    needed: 68,
                    available: original_bytes.len().saturating_sub(set_off),
                });
            }
            let mut hdr = [0u32; 17];
            for (k, word) in hdr.iter_mut().enumerate() {
                let woff = set_off + k * 4;
                *word = u32::from_le_bytes(original_bytes[woff..woff + 4].try_into().unwrap());
            }
            let name = read_pool_str(hdr[0]);
            if dl_idx.is_none() && name.eq_ignore_ascii_case("driveline") {
                dl_idx = Some(i);
            }
            set_offs.push(set_off);
            set_hdrs.push(hdr);
        }
        let dl_idx = dl_idx.ok_or_else(|| FormatError::InvalidData {
            context: "dls.patch",
            detail: "no Driveline animation set found".to_string(),
        })?;
        let dl_set_off = set_offs[dl_idx];
        let dl_hdr = set_hdrs[dl_idx];
        let old_cnt = dl_hdr[6] as usize;
        let trig_off = dl_hdr[14] as usize;
        let old_bytes = old_cnt
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "dls.patch",
                detail: format!("overflowing trigger count {old_cnt}"),
            })?;
        let trig_end = trig_off
            .checked_add(old_bytes)
            .ok_or_else(|| FormatError::InvalidData {
                context: "dls.patch",
                detail: "overflowing trigger range".to_string(),
            })?;
        if trig_end > original_bytes.len()
            || trig_off < 56
            || table_need > trig_off
            || dl_set_off + 68 > trig_off
        {
            return Err(FormatError::InvalidData {
                context: "dls.patch",
                detail: format!(
                    "unexpected trigger slice {trig_off}..{trig_end} (sec0={sec0_off}, table_need={table_need}, dl_set={dl_set_off})"
                ),
            });
        }
        for (idx, &sec) in section_offsets.iter().enumerate() {
            if idx != 0 && sec >= 0 {
                let s = sec as usize;
                if s >= trig_off && s < trig_end {
                    return Err(FormatError::InvalidData {
                        context: "dls.patch",
                        detail: format!("section offset {s} overlaps trigger table {trig_off}..{trig_end}"),
                    });
                }
            }
        }
        for &soff in &set_offs {
            if soff < trig_end && soff + 68 > trig_off {
                return Err(FormatError::InvalidData {
                    context: "dls.patch",
                    detail: format!("animation set header {soff}..{} overlaps trigger table {trig_off}..{trig_end}", soff + 68),
                });
            }
        }
        for (i, hdr) in set_hdrs.iter().enumerate() {
            for (k, &val) in hdr.iter().enumerate().skip(9) {
                if i == dl_idx && k == 14 {
                    continue;
                }
                let non_empty = if k == 16 { val > 0 } else { hdr[k - 8] > 0 };
                let vu = val as usize;
                if (vu > trig_off && vu < trig_end) || (old_bytes > 0 && non_empty && vu == trig_off)
                {
                    return Err(FormatError::InvalidData {
                        context: "dls.patch",
                        detail: format!(
                            "animation set {i} subtable hdr[{k}]={vu} overlaps trigger table {trig_off}..{trig_end}"
                        ),
                    });
                }
            }
        }

        // Preserve non-callout triggers verbatim (stage markers 21/23/24, distance placeholders 13,
        // and PaceNote.dll 0x0fea..=0x0fff metadata records) while replacing all callout notes.
        let mut preserved = Vec::new();
        for i in 0..old_cnt {
            let o = trig_off + i * 12;
            let entry = DlsTriggerEntry {
                field0: u32::from_le_bytes(original_bytes[o..o + 4].try_into().unwrap()),
                field1: u32::from_le_bytes(original_bytes[o + 4..o + 8].try_into().unwrap()),
                field2: u32::from_le_bytes(original_bytes[o + 8..o + 12].try_into().unwrap()),
            };
            let id = entry.note_id();
            if matches!(id, 13 | 21 | 23 | 24) || crate::pacenote::is_non_callout_metadata_id(id) {
                preserved.push(entry);
            }
        }

        let mut merged = Vec::with_capacity(preserved.len() + callout_notes.len());
        merged.extend(preserved);
        for &note in callout_notes {
            if !note.distance_m.is_finite()
                || matches!(note.note_id, 13 | 21 | 23 | 24)
                || crate::pacenote::is_non_callout_metadata_id(note.note_id)
            {
                continue;
            }
            merged.push(DlsTriggerEntry::from_callout_note(
                note,
                fallback_id_for(note.note_id),
            ));
        }
        merged.sort_by(|a, b| a.distance_m().total_cmp(&b.distance_m()));

        let new_cnt = u32::try_from(merged.len()).map_err(|_| FormatError::InvalidData {
            context: "dls.patch",
            detail: "merged trigger count exceeds u32::MAX".to_string(),
        })?;
        let new_bytes = merged
            .len()
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "dls.patch",
                detail: "overflowing new trigger byte size".to_string(),
            })?;
        let delta = (new_bytes as isize) - (old_bytes as isize);

        let mut out = Vec::with_capacity(
            original_bytes
                .len()
                .checked_add_signed(delta)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "dls.patch",
                    detail: "output size overflow".to_string(),
                })?,
        );
        out.extend_from_slice(&original_bytes[..trig_off]);
        for entry in &merged {
            out.extend_from_slice(&entry.field0.to_le_bytes());
            out.extend_from_slice(&entry.field1.to_le_bytes());
            out.extend_from_slice(&entry.field2.to_le_bytes());
        }
        out.extend_from_slice(&original_bytes[trig_end..]);

        let shift_u32 = |val: u32| -> Result<u32> {
            let shifted = (val as usize)
                .checked_add_signed(delta)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "dls.patch",
                    detail: format!("offset {val} + {delta} underflow/overflow"),
                })?;
            u32::try_from(shifted).map_err(|_| FormatError::InvalidData {
                context: "dls.patch",
                detail: format!("shifted offset {shifted} exceeds u32::MAX"),
            })
        };
        let shift_i32 = |val: i32| -> Result<i32> {
            let shifted = (val as usize)
                .checked_add_signed(delta)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "dls.patch",
                    detail: format!("section offset {val} + {delta} underflow/overflow"),
                })?;
            i32::try_from(shifted).map_err(|_| FormatError::InvalidData {
                context: "dls.patch",
                detail: format!("shifted section offset {shifted} exceeds i32::MAX"),
            })
        };

        // 1. Shift top-level section offsets (`s != 0`, `>= 0`) at bytes 16..56.
        for (s, &raw) in section_offsets.iter().enumerate() {
            if s != 0 && raw >= 0 && (raw as usize) >= trig_end {
                let updated = shift_i32(raw)?;
                let pos = 16 + s * 4;
                out[pos..pos + 4].copy_from_slice(&updated.to_le_bytes());
            }
        }

        // 2. Shift Section 0 animation set directory entries and each set's `hdr[9..=16]`.
        let mut new_set_offs = Vec::with_capacity(set_count);
        for (i, &old_set_off) in set_offs.iter().enumerate() {
            let shifted_set_off = if old_set_off >= trig_end {
                shift_u32(old_set_off as u32)? as usize
            } else {
                old_set_off
            };
            let dir_pos = sec0_off + 4 + i * 8;
            out[dir_pos..dir_pos + 4].copy_from_slice(&(shifted_set_off as u32).to_le_bytes());
            new_set_offs.push(shifted_set_off);
        }

        for (i, (&new_set_off, old_hdr)) in new_set_offs.iter().zip(set_hdrs.iter()).enumerate() {
            if i == dl_idx {
                let cnt_pos = new_set_off + 6 * 4;
                out[cnt_pos..cnt_pos + 4].copy_from_slice(&new_cnt.to_le_bytes());
                for (k, &val) in old_hdr.iter().enumerate().skip(9) {
                    if k == 14 {
                        continue;
                    }
                    let vu = val as usize;
                    let non_empty = if k == 16 { val > 0 } else { old_hdr[k - 8] > 0 };
                    let should_shift =
                        vu > trig_end || (vu == trig_end && (old_bytes > 0 || non_empty));
                    if should_shift {
                        let updated = shift_u32(val)?;
                        let wpos = new_set_off + k * 4;
                        out[wpos..wpos + 4].copy_from_slice(&updated.to_le_bytes());
                    }
                }
            } else {
                for (k, &val) in old_hdr.iter().enumerate().skip(9) {
                    let vu = val as usize;
                    let non_empty = if k == 16 { val > 0 } else { old_hdr[k - 8] > 0 };
                    let should_shift = vu > trig_end
                        || (vu == trig_end && (old_bytes > 0 || i > dl_idx || non_empty));
                    if should_shift {
                        let updated = shift_u32(val)?;
                        let wpos = new_set_off + k * 4;
                        out[wpos..wpos + 4].copy_from_slice(&updated.to_le_bytes());
                    }
                }
            }
        }

        Ok(out)
    }
}

fn checked_section_offset(len: usize, raw: i32, context: &'static str) -> Result<usize> {
    if raw < 0 || (raw as usize) >= len {
        return Err(FormatError::InvalidData {
            context,
            detail: format!("section offset {raw} out of bounds (file len {len})"),
        });
    }
    Ok(raw as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_wrong_magic_or_version() {
        assert!(matches!(
            DlsFile::parse(b"BADMAGIC\x12\x00\x00\x00\x00\x00\x00\x00"),
            Err(FormatError::InvalidMagic { .. })
        ));
        assert!(matches!(
            DlsFile::parse(b"MINAATAD\x13\x00\x00\x00\x00\x00\x00\x00"),
            Err(FormatError::UnsupportedVersion { version: 19, .. })
        ));
    }

    #[test]
    fn parses_section5_and_section9_across_all_shipped_dls_stages() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps");
        if !dir.is_dir() {
            return;
        }
        let mut parsed = 0usize;
        let mut with_named = 0usize;
        let mut total_sound_emitters = 0usize;
        for entry in std::fs::read_dir(&dir).expect("read Maps") {
            let p = entry.expect("entry").path();
            if p.extension().and_then(|s| s.to_str()) != Some("dls") {
                continue;
            }
            let bytes = std::fs::read(&p).expect("read dls");
            let dls = DlsFile::parse(&bytes)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", p.display()));
            parsed += 1;
            if !dls.named_nodes.is_empty() {
                with_named += 1;
            }
            total_sound_emitters += dls.sound_emitters.len();
        }
        assert!(parsed >= 80, "expected >=80 shipped .dls files, got {parsed}");
        assert!(with_named >= 70, "expected >=70 stages with section 9 named nodes, got {with_named}");
        assert!(total_sound_emitters >= 4, "expected Heli emitters in section 5, got {total_sound_emitters}");

        // Verify track-10_O.dls section-9 named nodes (`start_animation1`, `end_animation1`)
        // cross-reference exact `node_id`s inside sibling `track-10_O.lbs` chunk `(2, 0x0e)`!
        let t10_dls = DlsFile::parse(&std::fs::read(dir.join("track-10_O.dls")).unwrap()).unwrap();
        let t10_lbs =
            crate::lbs::LbsFile::parse(&std::fs::read(dir.join("track-10_O.lbs")).unwrap())
                .unwrap();
        assert!(t10_dls.named_nodes.len() >= 4);
        for nn in &t10_dls.named_nodes {
            assert!(
                t10_lbs
                    .animated_placements
                    .iter()
                    .any(|p| p.node_id == nn.node_id),
                "DLS section-9 named node '{}' (id={}) should match an LBS (2, 0x0e) placement",
                nn.name,
                nn.node_id
            );
        }
    }

    #[test]
    fn dls_trigger_extended_id_encode_decode_roundtrip() {
        use crate::pacenote::flags;

        let std_note = DlsCalloutNote {
            note_id: 8,
            flags: flags::DONT_CUT | flags::LONG | flags::RUNTIME_VISITED | flags::RUNTIME_HIGH,
            distance_m: 142.5,
        };
        let t_std = DlsTriggerEntry::from_callout_note(std_note, None);
        assert_eq!(t_std.field0, 8);
        assert_eq!(t_std.field1, flags::DONT_CUT | flags::LONG);
        assert_eq!(t_std.note_id(), 8);
        assert!((t_std.distance_m() - 142.5).abs() < 1e-5);

        // Extended ID with legacy standard fallback (102 TWO_LEFT -> 0 HAIRPINLEFT).
        let ext_fb = DlsCalloutNote {
            note_id: 102,
            flags: flags::TIGHTENS_BAD | flags::NO_LINK,
            distance_m: 320.25,
        };
        let t_fb = DlsTriggerEntry::from_callout_note(ext_fb, Some(0));
        assert_eq!(t_fb.field0, 0);
        assert_ne!(t_fb.field1 & flags::EXTENDED_ID, 0);
        assert_eq!(t_fb.note_id(), 102);
        assert_eq!(
            flags::sanitize_callout_flags(t_fb.flags()),
            flags::TIGHTENS_BAD | flags::NO_LINK
        );

        // Extended ID without standard fallback (303 DOUBLE_CAUTION -> field0=303, no 0x4000).
        let ext_nofb = DlsCalloutNote {
            note_id: 303,
            flags: flags::MAYBE,
            distance_m: 500.0,
        };
        let t_nofb = DlsTriggerEntry::from_callout_note(ext_nofb, None);
        assert_eq!(t_nofb.field0, 303);
        assert_eq!(t_nofb.field1 & flags::EXTENDED_ID, 0);
        assert_eq!(t_nofb.note_id(), 303);
        assert_eq!(flags::sanitize_callout_flags(t_nofb.flags()), flags::MAYBE);
    }

    #[test]
    fn dls_patch_pacenote_triggers_corpus_roundtrip() {
        use crate::pacenote::{PaceNoteCatalog, flags};
        use std::path::Path;

        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let maps_dir = root.join("Maps");
        if !maps_dir.is_dir() {
            return;
        }
        let cat = PaceNoteCatalog::load_from_game_root(&root);
        let mut dls_paths = Vec::new();
        fn collect(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
            if let Ok(rd) = std::fs::read_dir(dir) {
                for e in rd.flatten() {
                    let p = e.path();
                    if p.is_dir() {
                        collect(&p, out);
                    } else if p
                        .extension()
                        .and_then(|x| x.to_str())
                        .is_some_and(|x| x.eq_ignore_ascii_case("dls"))
                    {
                        out.push(p);
                    }
                }
            }
        }
        collect(&maps_dir, &mut dls_paths);
        dls_paths.sort();
        assert!(dls_paths.len() >= 80, "expected >=80 shipped .dls files");

        for p in &dls_paths {
            let orig = std::fs::read(p).unwrap();
            let parsed = DlsFile::parse(&orig)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", p.display()));
            let orig_notes = parsed.callout_notes();
            // Zero 0x0fea..=0x0fff metadata ghosts may leak into callout_notes (esp. track-151_{M,O}.dls).
            assert!(
                orig_notes
                    .iter()
                    .all(|n| !crate::pacenote::is_non_callout_metadata_id(n.note_id)
                        && n.flags == flags::sanitize_callout_flags(n.flags)),
                "callout_notes leaked metadata or unsanitized flags in {}",
                p.display()
            );

            // Grow by +25 mixed standard + extended 0x4000 notes, then shrink to 1 note, then restore.
            let mut grown = orig_notes.clone();
            for k in 0..25u32 {
                let (nid, flg) = match k % 3 {
                    0 => (102, flags::DONT_CUT | flags::NO_LINK),
                    1 => (303, flags::MAYBE),
                    _ => (8, flags::LONG | flags::TIGHTENS),
                };
                grown.push(DlsCalloutNote {
                    note_id: nid,
                    flags: flg,
                    distance_m: 15.0 + k as f32 * 17.5,
                });
            }
            let grown_bytes = DlsFile::patch_pacenote_triggers(&orig, &grown, |id| {
                cat.standard_fallback_id(id)
            })
            .unwrap_or_else(|e| panic!("grow patch failed on {}: {e}", p.display()));
            let grown_parsed = DlsFile::parse(&grown_bytes)
                .unwrap_or_else(|e| panic!("reparse grown {} failed: {e}", p.display()));
            assert_eq!(grown_parsed.stage_markers(), parsed.stage_markers());
            assert_eq!(grown_parsed.tv_camera_zones(), parsed.tv_camera_zones());
            assert_eq!(grown_parsed.named_nodes, parsed.named_nodes);
            assert_eq!(grown_parsed.school_exercise, parsed.school_exercise);
            assert_eq!(grown_parsed.callout_notes().len(), grown.len());

            // Shrink to 1 note (preserving Finish=22 only when the stage originally had a Finish marker).
            let shrunk = if let Some(m) = parsed.stage_markers() {
                vec![DlsCalloutNote {
                    note_id: 22,
                    flags: 0,
                    distance_m: m.finish_m,
                }]
            } else {
                vec![DlsCalloutNote {
                    note_id: 8,
                    flags: flags::LONG,
                    distance_m: 120.0,
                }]
            };
            let shrunk_bytes = DlsFile::patch_pacenote_triggers(&grown_bytes, &shrunk, |id| {
                cat.standard_fallback_id(id)
            })
            .unwrap_or_else(|e| panic!("shrink patch failed on {}: {e}", p.display()));
            let shrunk_parsed = DlsFile::parse(&shrunk_bytes)
                .unwrap_or_else(|e| panic!("reparse shrunk {} failed: {e}", p.display()));
            assert_eq!(shrunk_parsed.callout_notes().len(), 1);
            assert_eq!(shrunk_parsed.stage_markers(), parsed.stage_markers());
            assert_eq!(shrunk_parsed.tv_camera_zones(), parsed.tv_camera_zones());
            assert_eq!(shrunk_parsed.named_nodes, parsed.named_nodes);
            assert_eq!(shrunk_parsed.school_exercise, parsed.school_exercise);

            // Restore original notes from shrunk_bytes -> exact callout_notes and file size match.
            let restored_bytes =
                DlsFile::patch_pacenote_triggers(&shrunk_bytes, &orig_notes, |id| {
                    cat.standard_fallback_id(id)
                })
                .unwrap_or_else(|e| panic!("restore patch failed on {}: {e}", p.display()));
            assert_eq!(
                restored_bytes.len(),
                orig.len(),
                "restored .dls byte length mismatch on {}",
                p.display()
            );
            let restored_parsed = DlsFile::parse(&restored_bytes)
                .unwrap_or_else(|e| panic!("reparse restored {} failed: {e}", p.display()));
            assert_eq!(restored_parsed.callout_notes(), orig_notes);
            assert_eq!(restored_parsed.stage_markers(), parsed.stage_markers());
            assert_eq!(restored_parsed.named_nodes, parsed.named_nodes);
        }
    }

    #[test]
    fn audit_h6_dls_patch_rejects_overlaps_and_shifts_multi_set_and_empty_trigger_tables() {
        // Build a synthetic minimal valid `.dls` with 2 animation sets:
        // Set 0 = "Other" placed AFTER Driveline's trigger table (`old_set_off == trig_end`),
        // Set 1 = "Driveline" placed before triggers (`dl_idx = 1 > 0`).
        let build_dls = |sec0_off: usize,
                         dl_set_off: usize,
                         other_set_off: usize,
                         trig_off: usize,
                         trig_cnt: u32,
                         dl_anim_cnt: u32,
                         dl_anim_off: usize,
                         str_pool_off: usize,
                         total_len: usize|
         -> Vec<u8> {
            let mut b = vec![0u8; total_len];
            b[0..8].copy_from_slice(DLS_MAGIC);
            b[8..12].copy_from_slice(&18u32.to_le_bytes());
            b[12..16].copy_from_slice(&0u32.to_le_bytes());
            for s in 0..10 {
                let v: i32 = match s {
                    0 => sec0_off as i32,
                    7 => str_pool_off as i32,
                    _ => -1,
                };
                b[16 + s * 4..20 + s * 4].copy_from_slice(&v.to_le_bytes());
            }
            // String pool: u32 byte length (16) followed by `0 = "Other\0", 6 = "Driveline\0"`.
            b[str_pool_off..str_pool_off + 4].copy_from_slice(&16u32.to_le_bytes());
            b[str_pool_off + 4..str_pool_off + 10].copy_from_slice(b"Other\0");
            b[str_pool_off + 10..str_pool_off + 20].copy_from_slice(b"Driveline\0");
            // Section 0 directory: 2 sets (set 0 = Other, set 1 = Driveline)
            b[sec0_off..sec0_off + 4].copy_from_slice(&2u32.to_le_bytes());
            b[sec0_off + 4..sec0_off + 8].copy_from_slice(&(other_set_off as u32).to_le_bytes());
            b[sec0_off + 12..sec0_off + 16].copy_from_slice(&(dl_set_off as u32).to_le_bytes());
            // Other header (68 bytes): name_off = 0
            b[other_set_off..other_set_off + 4].copy_from_slice(&0u32.to_le_bytes());
            // Driveline header (68 bytes): name_off = 6, hdr[1]=dl_anim_cnt, hdr[6]=trig_cnt, hdr[9]=dl_anim_off, hdr[14]=trig_off
            b[dl_set_off..dl_set_off + 4].copy_from_slice(&6u32.to_le_bytes());
            b[dl_set_off + 4..dl_set_off + 8].copy_from_slice(&dl_anim_cnt.to_le_bytes());
            b[dl_set_off + 24..dl_set_off + 28].copy_from_slice(&trig_cnt.to_le_bytes());
            b[dl_set_off + 36..dl_set_off + 40].copy_from_slice(&(dl_anim_off as u32).to_le_bytes());
            b[dl_set_off + 56..dl_set_off + 60].copy_from_slice(&(trig_off as u32).to_le_bytes());
            if dl_anim_cnt > 0 {
                // Sentinel anim_id (target_id=77, kind=3)
                b[dl_anim_off..dl_anim_off + 4].copy_from_slice(&77u32.to_le_bytes());
                b[dl_anim_off + 4..dl_anim_off + 8].copy_from_slice(&3u32.to_le_bytes());
            }
            for i in 0..trig_cnt as usize {
                let o = trig_off + i * 12;
                let e = DlsTriggerEntry::from_callout_note(
                    DlsCalloutNote { note_id: 4, flags: 0, distance_m: 100.0 + i as f32 * 50.0 },
                    Some(4),
                );
                b[o..o + 4].copy_from_slice(&e.field0.to_le_bytes());
                b[o + 4..o + 8].copy_from_slice(&e.field1.to_le_bytes());
                b[o + 8..o + 12].copy_from_slice(&e.field2.to_le_bytes());
            }
            b
        };

        // 1. Set 0 ("Other") sits right at `trig_end` while `dl_idx = 1`: grow & shrink must shift Set 0 cleanly.
        let valid_multi = build_dls(64, 96, 188, 164, 2, 0, 164, 256, 280);
        let p0 = DlsFile::parse(&valid_multi).expect("parse multi-set");
        assert_eq!(p0.callout_notes().len(), 2);
        let grown = DlsFile::patch_pacenote_triggers(
            &valid_multi,
            &[
                DlsCalloutNote { note_id: 1, flags: 0, distance_m: 50.0 },
                DlsCalloutNote { note_id: 2, flags: 0, distance_m: 100.0 },
                DlsCalloutNote { note_id: 3, flags: 0, distance_m: 150.0 },
                DlsCalloutNote { note_id: 4, flags: 0, distance_m: 200.0 },
            ],
            Some,
        )
        .expect("grow multi-set");
        let pg = DlsFile::parse(&grown).expect("reparse grown multi-set");
        assert_eq!(pg.callout_notes().len(), 4);
        assert_eq!(pg.animation_sets[0].name, "Other");
        let shrunk = DlsFile::patch_pacenote_triggers(&grown, &[], Some).expect("shrink multi-set");
        let ps = DlsFile::parse(&shrunk).expect("reparse shrunk multi-set");
        assert_eq!(ps.callout_notes().len(), 0);
        assert_eq!(ps.animation_sets[0].name, "Other");

        // 2. Empty trigger table (`old_bytes == 0`) with non-empty `anim_ids` (`hdr[9]`) at `trig_end`:
        //    inserting triggers must shift `hdr[9]` so `anim_ids` stay intact.
        let empty_trig = build_dls(64, 96, 176, 164, 0, 1, 164, 248, 272);
        let pe0 = DlsFile::parse(&empty_trig).expect("parse empty-trig dls");
        assert_eq!(pe0.animation_sets[1].anim_ids, vec![DlsAnimId { target_id: 77, kind: 3 }]);
        let inserted = DlsFile::patch_pacenote_triggers(
            &empty_trig,
            &[DlsCalloutNote { note_id: 5, flags: 0, distance_m: 120.0 }],
            Some,
        )
        .expect("insert into empty trigger table");
        let pe1 = DlsFile::parse(&inserted).expect("reparse inserted dls");
        assert_eq!(pe1.callout_notes().len(), 1);
        assert_eq!(pe1.animation_sets[1].anim_ids, vec![DlsAnimId { target_id: 77, kind: 3 }]);

        // 3. Malformed layouts: `sec0_off < trig_off < table_need` or overlapping set header -> Err (no panic).
        let mut bad_dir = valid_multi.clone();
        // Move `sec0_off` to 156 (`table_need = 156 + 4 + 16 = 176 > trig_off = 164`).
        bad_dir[16..20].copy_from_slice(&156i32.to_le_bytes());
        bad_dir[156..160].copy_from_slice(&2u32.to_le_bytes());
        bad_dir[160..164].copy_from_slice(&188u32.to_le_bytes());
        bad_dir[168..172].copy_from_slice(&96u32.to_le_bytes());
        assert!(DlsFile::patch_pacenote_triggers(&bad_dir, &[], Some).is_err());

        let mut bad_overlap = valid_multi.clone();
        // Place Set 0 header at `trig_off == 164` (overlapping 164..188) and at `140` (`140+68=208 > 164`).
        bad_overlap[68..72].copy_from_slice(&164u32.to_le_bytes());
        assert!(DlsFile::patch_pacenote_triggers(&bad_overlap, &[], Some).is_err());
        bad_overlap[68..72].copy_from_slice(&140u32.to_le_bytes());
        assert!(DlsFile::patch_pacenote_triggers(&bad_overlap, &[], Some).is_err());
    }

    #[test]
    fn dls_corpus_parses_acoustic_reflections_helicopter_cams_and_siren_spheres() {
        let maps_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if !maps_dir.exists() {
            return;
        }
        let mut dls_paths: Vec<std::path::PathBuf> = std::fs::read_dir(&maps_dir)
            .expect("read Maps dir")
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().and_then(|s| s.to_str()).is_some_and(|e| e.eq_ignore_ascii_case("dls")))
            .collect();
        dls_paths.sort();
        assert_eq!(dls_paths.len(), 86, "expected 86 shipped .dls stages");

        let mut with_all_refl = 0usize;
        let mut with_heli_cam = 0usize;
        let mut with_siren_sphere = 0usize;
        for path in &dls_paths {
            let bytes = std::fs::read(path).expect("read .dls");
            let dls = DlsFile::parse(&bytes).expect("parse .dls");
            if !dls.acoustic_reflections.dist_l.is_empty()
                && !dls.acoustic_reflections.dist_r.is_empty()
                && !dls.acoustic_reflections.gain_l.is_empty()
                && !dls.acoustic_reflections.gain_r.is_empty()
            {
                with_all_refl += 1;
                let (dl, dr, gl, gr) = dls.acoustic_reflections.sample(25.0);
                assert!(dl.is_finite() && (1.0..=250.0).contains(&dl));
                assert!(dr.is_finite() && (1.0..=250.0).contains(&dr));
                assert!(gl.is_finite() && (0.0..=1.0).contains(&gl));
                assert!(gr.is_finite() && (0.0..=1.0).contains(&gr));
            }
            if dls.camera_descriptors.iter().any(DlsCameraDescriptor::is_helicopter_cam) {
                with_heli_cam += 1;
            }
            if let Some(sphere) = dls.respawn_spheres.first() {
                with_siren_sphere += 1;
                assert!(dls.contains_siren_sphere(sphere.center));
                assert!(!dls.contains_siren_sphere([
                    sphere.center[0] + sphere.radius + 5000.0,
                    sphere.center[1],
                    sphere.center[2],
                ]));
            }
        }
        assert_eq!(with_all_refl, 86, "all 86 shipped .dls must parse prop_kind 21..24 reflections");
        assert_eq!(with_heli_cam, 50, "50/86 shipped .dls carry helicopter TV camera flag 0x2");
        assert_eq!(with_siren_sphere, 57, "57/86 shipped .dls carry Section-6 siren/respawn spheres");
    }

    #[test]
    fn dls_spline_hermite_arc_length_negated_in_tangent_and_named_events() {
        // Synthetic Hermite arc: straight chord midpoint is (5, 0, 0), but out_tan=(0, 12, 0) &
        // negated in_tan=(0, -12, 0) lifts midpoint to Y = +3.0 along exact 0x00474790 basis!
        let sp = DlsCameraSpline {
            group_id: 1,
            spline_id: 1,
            points_phys: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            keys: vec![
                DlsSplineKey {
                    flags: 0,
                    pos_phys: [0.0, 0.0, 0.0],
                    in_tangent_phys: [0.0, 0.0, 0.0],
                    out_tangent_phys: [0.0, 12.0, 0.0],
                    cum_arc_len_m: 0.0,
                },
                DlsSplineKey {
                    flags: 0,
                    pos_phys: [10.0, 0.0, 0.0],
                    in_tangent_phys: [0.0, -12.0, 0.0],
                    out_tangent_phys: [0.0, 0.0, 0.0],
                    cum_arc_len_m: 10.0,
                },
            ],
        };
        assert_eq!(sp.eval_at_distance(0.0), Some([0.0, 0.0, 0.0]));
        assert_eq!(sp.eval_at_distance(10.0), Some([10.0, 0.0, 0.0]));
        let mid = sp.eval_at_distance(5.0).expect("midpoint");
        assert!((mid[0] - 5.0).abs() < 1e-4);
        assert!(
            (mid[1] - 3.0).abs() < 1e-4,
            "Hermite basis (h10=0.125, h11=-0.125) must curve to Y=3.0, got {mid:?}"
        );

        let maps_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        let t69 = maps_dir.join("track-69_M.dls");
        if t69.is_file() {
            let dls = DlsFile::parse(&std::fs::read(&t69).expect("read track-69_M.dls"))
                .expect("parse track-69_M.dls");
            let spline = dls
                .camera_splines
                .iter()
                .find(|s| s.group_id == 258 && s.spline_id == 1)
                .expect("track-69_M.dls spline (258,1)");
            assert!(spline.keys.len() >= 2);
            for w in spline.keys.windows(2) {
                assert!(w[1].cum_arc_len_m >= w[0].cum_arc_len_m);
            }
            assert!(spline.total_length_m() > 40.0);
            let p0 = spline.eval_at_distance(0.0).expect("p0");
            let p_end = spline.eval_at_distance(spline.total_length_m()).expect("p_end");
            assert_eq!(p0, spline.keys[0].pos_phys);
            assert_eq!(p_end, spline.keys[spline.keys.len() - 1].pos_phys);
        }
        let t4 = maps_dir.join("track-4_M.dls");
        if t4.is_file() {
            let dls = DlsFile::parse(&std::fs::read(&t4).expect("read track-4_M.dls"))
                .expect("parse track-4_M.dls");
            let mm = dls
                .animation_sets
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case("MainMenu"))
                .expect("MainMenu animation set");
            let ev_main = mm
                .named_events
                .iter()
                .find(|e| e.name.eq_ignore_ascii_case("main_menu"))
                .expect("main_menu event");
            assert!(ev_main.is_loop());
            assert!(ev_main.end_t() > ev_main.start_t() && ev_main.speed() > 0.0);
        }
    }

    #[test]
    fn dls_named_event_loop_pingpong_oneshot_and_camera_poses() {
        let maps_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        let t4 = maps_dir.join("track-4_M.dls");
        let t69 = maps_dir.join("track-69_M.dls");
        let t68 = maps_dir.join("track-68_M.dls");
        if !(t4.is_file() && t69.is_file() && t68.is_file()) {
            return;
        }

        // 1. Frontend `track-4_M.dls` (`"MainMenu"`): `main_menu` loops (`0x1`), `qr_select_stage` ping-pongs (`0x2`).
        let d4 = DlsFile::parse(&std::fs::read(&t4).unwrap()).unwrap();
        let mut p_loop = DlsCameraTimelinePlayer::from_dls(&d4, "MainMenu", "main_menu").unwrap();
        let pose0 = p_loop.evaluate(&d4, None).expect("frontend main_menu pose0");
        assert!(pose0.eye_render.iter().all(|v| v.is_finite()));
        assert!((pose0.fov_h_deg - 64.0).abs() < 1e-3);
        p_loop.advance(35.0); // > 1.5 / 0.05 = 30 s -> wraps cleanly inside [40.0, 41.5]
        assert!(p_loop.current_t >= 40.0 && p_loop.current_t <= 41.5);

        let mut p_pp = DlsCameraTimelinePlayer::from_dls(&d4, "MainMenu", "qr_select_stage").unwrap();
        assert_eq!(p_pp.flags & 0x2, 0x2);
        p_pp.advance(35.0); // rebounds off 45.5 -> negative direction
        assert!(p_pp.direction < 0.0);
        assert!(p_pp.current_t >= 44.0 && p_pp.current_t <= 45.5);

        // 2. Service Park `track-69_M.dls` (`"Driveline"`): `service_main` moves along spline (258,1) aiming at node 2268.
        let d69 = DlsFile::parse(&std::fs::read(&t69).unwrap()).unwrap();
        let mut p_sp = DlsCameraTimelinePlayer::from_dls(&d69, "Driveline", "service_main").unwrap();
        let sp0 = p_sp.evaluate(&d69, None).expect("service_main pose0");
        p_sp.advance(5.0); // t = 2.0 + 0.5 = 2.5 -> moves along spline
        let sp1 = p_sp.evaluate(&d69, None).expect("service_main pose1");
        let moved = ((sp1.eye_phys[0] - sp0.eye_phys[0]).powi(2)
            + (sp1.eye_phys[1] - sp0.eye_phys[1]).powi(2)
            + (sp1.eye_phys[2] - sp0.eye_phys[2]).powi(2))
        .sqrt();
        assert!(moved > 5.0, "service_main camera must glide along spline (258,1), moved={moved:.2} m");
        assert!((sp0.target_phys[0] - 186.94).abs() < 0.2, "target must lock onto node 2268");

        // 3. Podium `track-68_M.dls` (`"Driveline"`): `first`/`second`/`third`/`loser` one-shot clamp (`0x0`).
        let d68 = DlsFile::parse(&std::fs::read(&t68).unwrap()).unwrap();
        for ev in ["first", "second", "third", "loser"] {
            let mut p_pod = DlsCameraTimelinePlayer::from_dls(&d68, "Driveline", ev).unwrap();
            let start_pose = p_pod.evaluate(&d68, None).expect("podium start pose");
            p_pod.advance(100.0); // one-shot clamps at end_t
            assert!((p_pod.current_t - p_pod.end_t).abs() < 1e-4, "{ev} must clamp at end_t");
            let end_pose = p_pod.evaluate(&d68, None).expect("podium end pose");
            assert!(start_pose.eye_render.iter().all(|v| v.is_finite()));
            assert!(end_pose.target_render.iter().all(|v| v.is_finite()));
        }
    }

    #[test]
    fn audit_c_l8_l9_fixed_camera_euler_y_and_spline_nan_and_negative_pingpong() {
        // L8: `RBR!0x00474420` Row 1 Forward depends on `euler[1]` (`ey`) whenever `ex != 0`.
        let set = DlsAnimationSet {
            name: "s".to_string(),
            anim_id_count: 0,
            anim_ids: Vec::new(),
            pacenotes: Vec::new(),
            camera_cuts: Vec::new(),
            animation_triggers: Vec::new(),
            property_channels: Vec::new(),
            far_clip_channel: None,
            triggers: Vec::new(),
            named_events: Vec::new(),
            spline_data_offset: 0,
        };
        let n0 = DlsCameraNode {
            id: 1,
            sub_id: 0,
            path_group: 0,
            path_spline: 0,
            pos_phys: [0.0; 3],
            euler_rad: [0.5, 0.0, 0.3],
            extra: [0.0; 3],
            flags: 0,
        };
        let n1 = DlsCameraNode {
            euler_rad: [0.5, 0.4, 0.3],
            ..n0
        };
        let f0 = eval_dls_node_euler_forward(&set, &n0, 0.0);
        let f1 = eval_dls_node_euler_forward(&set, &n1, 0.0);
        let diff = ((f0[0] - f1[0]).powi(2) + (f0[1] - f1[1]).powi(2) + (f0[2] - f1[2]).powi(2)).sqrt();
        assert!(diff > 0.15, "ey must affect fixed camera forward (diff={diff})");

        // L9a: NaN spline tangent falls back to finite linear interpolation.
        let sp = DlsCameraSpline {
            group_id: 1,
            spline_id: 1,
            points_phys: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            keys: vec![
                DlsSplineKey {
                    flags: 0,
                    pos_phys: [0.0, 0.0, 0.0],
                    in_tangent_phys: [0.0; 3],
                    out_tangent_phys: [f32::NAN, 0.0, 0.0],
                    cum_arc_len_m: 0.0,
                },
                DlsSplineKey {
                    flags: 0,
                    pos_phys: [10.0, 0.0, 0.0],
                    in_tangent_phys: [0.0; 3],
                    out_tangent_phys: [0.0; 3],
                    cum_arc_len_m: 10.0,
                },
            ],
        };
        let p = sp.eval_at_distance(5.0).expect("finite fallback");
        assert!(p.iter().all(|v| v.is_finite()) && (p[0] - 5.0).abs() < 1e-4);

        // L9b: Negative-speed ping-pong flips direction sign instead of stalling at `start_t`.
        let mut pl = DlsCameraTimelinePlayer {
            set_name: "s".to_string(),
            event_name: "e".to_string(),
            start_t: 0.0,
            end_t: 10.0,
            speed: -2.0,
            flags: 0x2,
            current_t: 1.0,
            direction: 1.0,
            queued_events: Vec::new(),
            reset_driveline_triggers_pending: false,
        };
        pl.advance(1.0); // 1.0 + (-2.0) = -1.0 -> bounces to +1.0 with direction = -1.0 (moving +t)
        assert!((pl.current_t - 1.0).abs() < 1e-4);
        assert!(pl.direction < 0.0);
        pl.advance(1.0); // 1.0 + (-2.0)*(-1.0) = 3.0!
        assert!((pl.current_t - 3.0).abs() < 1e-4, "must advance away from start_t, got {}", pl.current_t);
    }

    #[test]
    fn stage1b2_m1_dls_property_channel_hermite_and_flag_precedence() {
        // 1. Non-linear/non-step (`ktype = 0x101`) must use retail `0x00478140` 2D parametric
        //    cubic Hermite (`T(u), V(u)` via `0x00474a30`), NOT linear interpolation.
        let ch = DlsPropertyChannel {
            target_id: 1,
            prop_kind: 4,
            flags: 0,
            keys: vec![
                DlsPropertyKey {
                    ktype: 0x101,
                    time: 0.0,
                    value: 0.0,
                    tangents: [0.0, 0.0, 0.5, 4.0],
                },
                DlsPropertyKey {
                    ktype: 0x101,
                    time: 2.0,
                    value: 2.0,
                    tangents: [0.5, -2.0, 0.0, 0.0],
                },
            ],
        };
        // At u = 0.5: T(0.5) = 0.5*(0+2) + 0.125*(0.5 - 0.5) = 1.0 exactly,
        // so V(0.5) = 0.5*(0+2) + 0.125*(4.0 - (-2.0)) = 1.75 (linear would give 1.0).
        let v = ch.sample(1.0).expect("hermite midpoint");
        assert!(
            (v - 1.75).abs() < 1e-3,
            "expected retail 2D Hermite V(u=0.5)=1.75, got {v}"
        );

        // 2. Flag precedence (`0x4781ef` tests 0x200 linear BEFORE `0x478237` tests 0x400 step).
        let both_flags = DlsPropertyChannel {
            target_id: 1,
            prop_kind: 1,
            flags: 0,
            keys: vec![
                DlsPropertyKey {
                    ktype: 0x600,
                    time: 0.0,
                    value: 0.0,
                    tangents: [0.0; 4],
                },
                DlsPropertyKey {
                    ktype: 0x600,
                    time: 1.0,
                    value: 10.0,
                    tangents: [0.0; 4],
                },
            ],
        };
        let v_both = both_flags.sample(0.5).expect("0x600 midpoint");
        assert!(
            (v_both - 5.0).abs() < 1e-5,
            "ktype 0x600 (0x200|0x400) must take linear (5.0) before step (0.0), got {v_both}"
        );

        // 3. Shipped corpus regression check (`track-61_O.dls` prop_kind=4 spline distance).
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps/track-61_O.dls");
        if path.exists() {
            let bytes = std::fs::read(&path).expect("read track-61_O.dls");
            let dls = DlsFile::parse(&bytes).expect("parse track-61_O.dls");
            let mut found = false;
            for set in &dls.animation_sets {
                for chan in &set.property_channels {
                    if chan.prop_kind == 4
                        && let Some(first) = chan.keys.first()
                        && let Some(last) = chan.keys.last()
                        && first.time <= 2574.66
                        && last.time >= 2574.66
                    {
                        let s = chan.sample(2574.66).unwrap();
                        if (s - 1765.361).abs() < 0.2 {
                            found = true;
                        }
                    }
                }
            }
            assert!(
                found,
                "track-61_O.dls prop_kind=4 channel at t=2574.66 must match retail Hermite 1765.361 (not linear 2446.465)"
            );
        }
    }

    #[test]
    fn stage1b2_l1_dls_spline_linear_flag_precedes_step_flag() {
        let sp = DlsCameraSpline {
            group_id: 1,
            spline_id: 1,
            points_phys: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            keys: vec![
                DlsSplineKey {
                    flags: 0x600,
                    pos_phys: [0.0, 0.0, 0.0],
                    in_tangent_phys: [0.0; 3],
                    out_tangent_phys: [0.0; 3],
                    cum_arc_len_m: 0.0,
                },
                DlsSplineKey {
                    flags: 0x600,
                    pos_phys: [10.0, 0.0, 0.0],
                    in_tangent_phys: [0.0; 3],
                    out_tangent_phys: [0.0; 3],
                    cum_arc_len_m: 10.0,
                },
            ],
        };
        let p = sp.eval_at_distance(5.0).expect("0x600 midpoint");
        assert!(
            (p[0] - 5.0).abs() < 1e-4,
            "0x004753a0 tests 0x200 linear before 0x400 step; expected 5.0, got {}",
            p[0]
        );
    }

    #[test]
    fn bundle2_all_17_school_dls_parse_34_instructor_cues_and_gate_fail_keys() {
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if !maps.is_dir() {
            return;
        }
        // All 17 Rally School stages (`B1..B6, A1..A6, A8..A12`) and exact cue counts (`34` total).
        let expected: [(u32, usize); 17] = [
            (81, 1), (87, 6), (83, 2), (82, 6), (80, 1), (79, 0),
            (78, 2), (77, 3), (76, 4), (84, 1), (85, 1), (86, 2),
            (73, 2), (88, 1), (89, 1), (75, 1), (74, 0),
        ];
        let mut total_cues = 0usize;
        let mut saw_gate_key = false;
        let mut saw_zone_key = false;
        for (stage_id, exp_cues) in expected {
            let path = maps.join(format!("track-{stage_id}_M.dls"));
            let bytes = std::fs::read(&path).expect("read school dls");
            let dls = DlsFile::parse(&bytes).expect("parse school dls");
            let ex = dls.school_exercise().expect("school exercise block");
            assert_eq!(
                ex.instructor_cues.len(),
                exp_cues,
                "track-{stage_id}_M.dls cue count mismatch: {:?}",
                ex.instructor_cues
            );
            total_cues += ex.instructor_cues.len();
            if ex.gates.iter().any(|g| g.fail_key.is_some()) {
                saw_gate_key = true;
            }
            if ex.speed_zones.iter().any(|z| z.fail_key.is_some()) {
                saw_zone_key = true;
            }
        }
        assert_eq!(total_cues, 34, "all 17 Rally School .dls files must yield exactly 34 cues");
        assert!(saw_gate_key, "shipped school .dls gates must resolve DLS fail_key strings");
        assert!(saw_zone_key, "shipped school .dls speed zones must resolve DLS fail_key strings");

        // Verify multi-clip string parsing on B1 (`"299 300"`) and `"Driveline"` set preference on B2 (`87`).
        let b1 = DlsFile::parse(&std::fs::read(maps.join("track-81_M.dls")).unwrap()).unwrap();
        assert_eq!(b1.school_exercise().unwrap().instructor_cues[0].clip_ids, vec![299, 300]);
        let b2 = DlsFile::parse(&std::fs::read(maps.join("track-87_M.dls")).unwrap()).unwrap();
        assert_eq!(b2.school_exercise().unwrap().instructor_cues[0].clip_ids, vec![305, 306]);
    }

    #[test]
    fn bundle4_fix_dls_section4_particle_emitter_max_dist_sq_f32() {
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if !maps.is_dir() {
            return;
        }
        // `track-10_O.dls`: 5 `Chimney` emitters at `max_dist_sq = 10000.0` (100 m).
        let t10 = DlsFile::parse(&std::fs::read(maps.join("track-10_O.dls")).unwrap()).unwrap();
        assert_eq!(t10.particle_emitters.len(), 5);
        for em in &t10.particle_emitters {
            assert_eq!(em.name, "Chimney");
            assert!((em.max_dist_sq - 10_000.0).abs() < 1e-3);
            assert!((em.max_distance_m() - 100.0).abs() < 1e-3);
        }
        // `track-41_M.dls`: 18 `Chimney_Smoke` emitters at `max_dist_sq = 90000.0` (300 m).
        let t41 = DlsFile::parse(&std::fs::read(maps.join("track-41_M.dls")).unwrap()).unwrap();
        assert_eq!(t41.particle_emitters.len(), 18);
        for em in &t41.particle_emitters {
            assert_eq!(em.name, "Chimney_Smoke");
            assert!((em.max_dist_sq - 90_000.0).abs() < 1e-3);
            assert!((em.max_distance_m() - 300.0).abs() < 1e-3);
        }
    }

    #[test]
    fn bundle4_dls_prop_kind_16_far_clip_and_4slot_event_queue() {
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if maps.is_dir() {
            let mut with_far_clip = 0usize;
            for entry in std::fs::read_dir(&maps).unwrap().flatten() {
                let p = entry.path();
                if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("dls")) {
                    let bytes = std::fs::read(&p).unwrap();
                    let dls = DlsFile::parse(&bytes).unwrap();
                    if let Some(fc) = dls.eval_far_clip_m(100.0) {
                        assert!(
                            (100.0..=5000.0).contains(&fc),
                            "{:?}: implausible far_clip_m = {fc}",
                            p.file_name()
                        );
                        with_far_clip += 1;
                    }
                }
            }
            assert!(
                with_far_clip >= 60,
                "expected >= 60 shipped .dls stages with prop_kind 16 far_clip_channel, got {with_far_clip}"
            );

            // Verify 4-slot FIFO queue (`0x00478fb0`/`0x004764c0`) on `track-4_M.dls`.
            let d4 = DlsFile::parse(&std::fs::read(maps.join("track-4_M.dls")).unwrap()).unwrap();
            let mut pl = DlsCameraTimelinePlayer::from_dls(&d4, "MainMenu", "main_menu").unwrap();
            pl.flags = 0; // one-shot so completion pops queued events
            let set = d4
                .animation_sets
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case("MainMenu"))
                .unwrap();
            let ev_name = set.named_events[0].name.clone();
            assert!(pl.enqueue_named_event(&d4, "MainMenu", &ev_name, false));
            assert!(pl.enqueue_named_event(&d4, "MainMenu", &ev_name, true));
            assert!(pl.enqueue_named_event(&d4, "MainMenu", &ev_name, false));
            assert!(pl.enqueue_named_event(&d4, "MainMenu", &ev_name, false));
            assert!(!pl.enqueue_named_event(&d4, "MainMenu", &ev_name, false), "queue caps at 4 slots");
            assert_eq!(pl.queued_len(), 4);
            pl.advance(10_000.0);
            assert_eq!(pl.queued_len(), 3);
            pl.flags = 0;
            pl.advance(10_000.0);
            assert_eq!(pl.queued_len(), 2);
            assert!(pl.direction < 0.0, "second queued event plays in reverse");

            // Idle player (`speed == 0.0`) activates queued event immediately (`0x00478ffd`),
            // and `flags & 0x4` / `flags & 0x8` trigger reverse start + driveline reset (`0x00478a6f`).
            let mut d4_mod = d4.clone();
            if let Some(s) = d4_mod
                .animation_sets
                .iter_mut()
                .find(|s| s.name.eq_ignore_ascii_case("MainMenu"))
                && let Some(ev) = s.named_events.first_mut()
            {
                ev.flags = 0x4 | 0x8;
            }
            let mut idle_pl = DlsCameraTimelinePlayer::from_dls(&d4, "MainMenu", "main_menu").unwrap();
            idle_pl.speed = 0.0;
            assert!(idle_pl.enqueue_named_event(&d4_mod, "MainMenu", &ev_name, false));
            assert_eq!(idle_pl.queued_len(), 0, "idle player pops queued event immediately");
            assert!(idle_pl.direction < 0.0, "flags & 0x4 must start in reverse");
            assert!((idle_pl.current_t - idle_pl.end_t).abs() < 1e-5);
            assert!(idle_pl.take_reset_driveline_triggers(), "flags & 0x8 must set reset flag");
            assert!(!idle_pl.take_reset_driveline_triggers());
        }
    }

    #[test]
    fn outer_r3_a1_o3_4_dls_near_clip_verbatim_above_001() {
        // Exact `NGP.dll!0x100089cb..0x100089ee` & `RBR!0x0048a149` (`A1-O3-4`):
        // substitute `0.5` iff `param5 <= 0.01` (or non-finite); preserve all `> 0.01` verbatim
        // (including `0.011..0.027` shipped cams and `> 2.0`/`> 50.0` without artificial clamps).
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        if !maps.is_dir() {
            return;
        }
        let t36_path = maps.join("track-36_M.dls");
        if t36_path.is_file() {
            let mut d36 = DlsFile::parse(&std::fs::read(&t36_path).unwrap()).unwrap();
            let zones = d36.tv_camera_zones();
            let cam_tiny = zones
                .iter()
                .find(|z| z.cam_id == 78119)
                .expect("track-36_M.dls cam 78119");
            assert!(
                cam_tiny.near_clip > 0.01 && cam_tiny.near_clip < 0.02,
                "A1-O3-4: cam 78119 param5=0.011 must not be clamped up to 0.05, got {}",
                cam_tiny.near_clip
            );
            // Verify boundary values `0.01 -> 0.5`, `0.011 -> 0.011`, `60.0 -> 60.0` directly.
            if let Some(d) = d36.camera_descriptors.iter_mut().find(|d| d.cam_id == 78119) {
                d.param5 = 0.01;
            }
            let z = d36.tv_camera_zones().into_iter().find(|z| z.cam_id == 78119).unwrap();
            assert!((z.near_clip - 0.5).abs() < 1e-6, "param5=0.01 must map to 0.5, got {}", z.near_clip);
            if let Some(d) = d36.camera_descriptors.iter_mut().find(|d| d.cam_id == 78119) {
                d.param5 = 60.0;
            }
            let z2 = d36.tv_camera_zones().into_iter().find(|z| z.cam_id == 78119).unwrap();
            assert!((z2.near_clip - 60.0).abs() < 1e-5, "param5=60.0 must stay verbatim, got {}", z2.near_clip);
        }
        let d4_path = maps.join("track-4_M.dls");
        if d4_path.is_file() {
            let mut d4 = DlsFile::parse(&std::fs::read(&d4_path).unwrap()).unwrap();
            let pl = DlsCameraTimelinePlayer::from_dls(&d4, "MainMenu", "main_menu").unwrap();
            for d in &mut d4.camera_descriptors {
                d.param5 = 0.015;
            }
            let p1 = pl.evaluate(&d4, None).unwrap();
            assert!((p1.near_clip - 0.015).abs() < 1e-6, "timeline param5=0.015 got {}", p1.near_clip);
            for d in &mut d4.camera_descriptors {
                d.param5 = 0.01;
            }
            let p2 = pl.evaluate(&d4, None).unwrap();
            assert!((p2.near_clip - 0.5).abs() < 1e-6, "timeline param5=0.01 got {}", p2.near_clip);
            for d in &mut d4.camera_descriptors {
                d.param5 = 3.5;
            }
            let p3 = pl.evaluate(&d4, None).unwrap();
            assert!((p3.near_clip - 3.5).abs() < 1e-5, "timeline param5=3.5 got {}", p3.near_clip);
        }
    }

    #[test]
    fn a1_o3_4_independent_start_marker_and_finish_fallback() {
        let maps = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Maps");
        let d85_path = maps.join("track-85_M.dls");
        if d85_path.is_file() {
            let d85 = DlsFile::parse(&std::fs::read(&d85_path).unwrap()).unwrap();
            assert!(d85.stage_markers().is_none(), "track-85_M omits Finish(22)");
            let start = d85.start_marker_m().expect("track-85_M has Start(21)");
            assert!((start - 100.8455).abs() < 0.05, "expected ~100.846m, got {start}");
            let m = d85
                .stage_markers_with_fallback(Some(385.316))
                .expect("stage_markers_with_fallback must resolve Start(21) + fallback Finish");
            assert!((m.start_m - start).abs() < 1e-4);
            assert!((m.finish_m - 385.316).abs() < 1e-4);
            assert!(m.split1_m.is_none() && m.split2_m.is_none() && m.stop_control_m.is_none());
        }
        let d79_path = maps.join("track-79_M.dls");
        if d79_path.is_file() {
            let d79 = DlsFile::parse(&std::fs::read(&d79_path).unwrap()).unwrap();
            assert!(d79.start_marker_m().is_none(), "track-79_M omits Start(21)");
            let m = d79.stage_markers().expect("track-79_M has Finish(22)");
            assert_eq!(m.start_m, 0.0);
            assert!((m.finish_m - 2263.204).abs() < 0.1);
        }
    }

    #[test]
    fn a1_o4_3_rejects_truncated_and_oversized_dls_sections() {
        // Build a valid minimal DLS v18 file (`DLS_MAGIC = b"MINAATAD"`, major=18, minor=0,
        // 10 section offsets = 56-byte header, empty string pool at offset 56, section at offset 60),
        // then test every formerly-silently-skipped truncation and oversized-count path (`A1-O4-3` / `R1-A1-1`).
        let base_dls = |section_idx: usize, payload: &[u8]| -> Vec<u8> {
            let mut buf = Vec::new();
            buf.extend_from_slice(DLS_MAGIC);
            buf.extend_from_slice(&18u32.to_le_bytes()); // major_version == 18
            buf.extend_from_slice(&0u32.to_le_bytes()); // minor_version == 0
            let mut offs = [-1i32; 10];
            offs[7] = 56; // empty string pool (4-byte length = 0)
            offs[section_idx] = 60;
            for o in offs {
                buf.extend_from_slice(&o.to_le_bytes());
            }
            buf.extend_from_slice(&0u32.to_le_bytes()); // string pool len = 0
            buf.extend_from_slice(payload);
            buf
        };

        // Sanity check: empty valid section MUST parse `Ok` (proves header/magic/version are valid!).
        assert!(
            DlsFile::parse(&base_dls(1, &0u32.to_le_bytes())).is_ok(),
            "R1-A1-1: valid minimal DLS v18 baseline must parse Ok"
        );

        let assert_eof_or_invalid = |label: &str, res: crate::Result<DlsFile>| {
            let err = res.expect_err(label);
            assert!(
                matches!(
                    err,
                    FormatError::UnexpectedEof { .. } | FormatError::InvalidData { .. }
                ),
                "{label}: expected UnexpectedEof/InvalidData, got {err:?}"
            );
        };

        // 1..5. Truncated counts in Sections 1, 2, 3, 5, 9:
        assert_eof_or_invalid("sec1 trunc", DlsFile::parse(&base_dls(1, &5u32.to_le_bytes())));
        assert_eof_or_invalid("sec2 trunc", DlsFile::parse(&base_dls(2, &2u32.to_le_bytes())));
        assert_eof_or_invalid("sec3 trunc", DlsFile::parse(&base_dls(3, &2u32.to_le_bytes())));
        assert_eof_or_invalid("sec5 trunc", DlsFile::parse(&base_dls(5, &2u32.to_le_bytes())));
        assert_eof_or_invalid("sec9 trunc", DlsFile::parse(&base_dls(9, &2u32.to_le_bytes())));

        // Oversized count caps in Sections 0 (> 4096), 1 (> 4096), 2/3 (> 16_384), 5/9 (> 4096):
        assert!(matches!(
            DlsFile::parse(&base_dls(0, &5000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.sets", .. })
        ));
        assert!(matches!(
            DlsFile::parse(&base_dls(1, &5000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.splines", .. })
        ));
        assert!(matches!(
            DlsFile::parse(&base_dls(2, &20_000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.cam_nodes", .. })
        ));
        assert!(matches!(
            DlsFile::parse(&base_dls(3, &20_000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.cam_descs", .. })
        ));
        assert!(matches!(
            DlsFile::parse(&base_dls(5, &5000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.sound_emitters", .. })
        ));
        assert!(matches!(
            DlsFile::parse(&base_dls(9, &5000u32.to_le_bytes())),
            Err(FormatError::InvalidData { context: "dls.named_nodes", .. })
        ));

        // 6. Section 0 (`anim_sets`): valid dir entry `(set_off = 72, unk = 0)` + 17-u32 `hdr` (68 B -> ends at 140),
        //    with `hdr[1] = 2` (`anim_ids`) pointing at EOF (`hdr[9] == 140`):
        let build_sec0 = |hdr: [u32; 17], tail: &[u8]| -> Vec<u8> {
            let mut s0 = Vec::new();
            s0.extend_from_slice(&1u32.to_le_bytes()); // set_count = 1 (at offset 60..64)
            s0.extend_from_slice(&72u32.to_le_bytes()); // set_off = 72 (at offset 64..68)
            s0.extend_from_slice(&0u32.to_le_bytes()); // unk = 0 (at offset 68..72)
            for h in hdr {
                s0.extend_from_slice(&h.to_le_bytes()); // 17 * 4 = 68 B (offset 72..140)
            }
            s0.extend_from_slice(tail); // starts at offset 140
            base_dls(0, &s0)
        };
        // Sanity check: empty valid animation set parses Ok!
        assert!(
            DlsFile::parse(&build_sec0([0u32; 17], &[])).is_ok(),
            "R1-A1-1: valid empty Section 0 animation set must parse Ok"
        );

        let mut hdr_anim_eof = [0u32; 17];
        hdr_anim_eof[1] = 2;
        hdr_anim_eof[9] = 140; // exact EOF, 0 bytes for 2*8 = 16 B
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_anim_eof, &[])),
            Err(FormatError::UnexpectedEof { needed: 16, available: 0, .. })
        ));

        // 7. Section 0 (`anim_sets`) with `hdr[5]` (`property_channels`): cap (> 16_384) & mid-channel truncation:
        let mut hdr_prop_cap = [0u32; 17];
        hdr_prop_cap[5] = 20_000;
        hdr_prop_cap[13] = 140;
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_prop_cap, &[])),
            Err(FormatError::InvalidData { context: "dls.prop_channels", .. })
        ));

        let mut hdr_prop_trunc = [0u32; 17];
        hdr_prop_trunc[5] = 1;
        hdr_prop_trunc[13] = 140;
        let mut ch_tail = Vec::new();
        ch_tail.extend_from_slice(&1u32.to_le_bytes()); // target_id
        ch_tail.extend_from_slice(&21u32.to_le_bytes()); // prop_kind
        ch_tail.extend_from_slice(&4u32.to_le_bytes()); // n_keys (4 * 28 = 112 B missing)
        ch_tail.extend_from_slice(&0u32.to_le_bytes()); // flags
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_prop_trunc, &ch_tail)),
            Err(FormatError::UnexpectedEof { needed: 112, available: 0, .. })
        ));

        // `A1-O6-2`: `prop_channels` `n_keys > 100_000` and `splines` `key_count > 100_000` bounds.
        let mut ch_cap_tail = Vec::new();
        ch_cap_tail.extend_from_slice(&1u32.to_le_bytes());
        ch_cap_tail.extend_from_slice(&21u32.to_le_bytes());
        ch_cap_tail.extend_from_slice(&100_001u32.to_le_bytes());
        ch_cap_tail.extend_from_slice(&0u32.to_le_bytes());
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_prop_trunc, &ch_cap_tail)),
            Err(FormatError::InvalidData { context: "dls.prop_channels", .. })
        ));

        let mut sec1_payload = Vec::new();
        sec1_payload.extend_from_slice(&1u32.to_le_bytes()); // spline count = 1
        sec1_payload.extend_from_slice(&0u32.to_le_bytes()); // group_id
        sec1_payload.extend_from_slice(&0u32.to_le_bytes()); // spline_id
        sec1_payload.extend_from_slice(&100_001u32.to_le_bytes()); // key_count > 100_000
        assert!(matches!(
            DlsFile::parse(&base_dls(1, &sec1_payload)),
            Err(FormatError::InvalidData { context: "dls.splines", .. })
        ));

        // 8. `A1-O5-1`: `hdr[16]` Rally School block returns `Err` on OOB offset, `>256` count,
        //    or truncated `magic_ver == 6` tables, while keeping `magic_ver != 6` as `Ok` skip.
        let mut hdr_sch_oob = [0u32; 17];
        hdr_sch_oob[16] = 140; // exact EOF -> 28 B missing
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_sch_oob, &[])),
            Err(FormatError::UnexpectedEof { needed: 28, available: 0, .. })
        ));

        let mut hdr_sch_non6 = [0u32; 17];
        hdr_sch_non6[16] = 140;
        let non6_tail = [0u8; 28]; // magic_ver == 0 (like track-127_N.dls)
        assert!(
            DlsFile::parse(&build_sec0(hdr_sch_non6, &non6_tail)).is_ok(),
            "A1-O5-1: magic_ver != 6 must remain an Ok skip per RBR!0x00498882"
        );

        let mut sch_cap_tail = Vec::new();
        sch_cap_tail.extend_from_slice(&6u32.to_le_bytes()); // magic_ver = 6
        sch_cap_tail.extend_from_slice(&300u32.to_le_bytes()); // ng > 256
        sch_cap_tail.extend_from_slice(&[0u8; 20]);
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_sch_non6, &sch_cap_tail)),
            Err(FormatError::InvalidData { context: "dls.school_exercise", .. })
        ));

        let mut sch_trunc_tail = Vec::new();
        sch_trunc_tail.extend_from_slice(&6u32.to_le_bytes()); // magic_ver = 6
        sch_trunc_tail.extend_from_slice(&1u32.to_le_bytes()); // 1 gate = 40 B missing
        sch_trunc_tail.extend_from_slice(&[0u8; 20]);
        assert!(matches!(
            DlsFile::parse(&build_sec0(hdr_sch_non6, &sch_trunc_tail)),
            Err(FormatError::UnexpectedEof { needed: 40, available: 0, .. })
        ));
    }
}
