//! `openRBRVR` (v2.2.4) cross-platform stereo projection, `worldScale` IPD scaling, `3dof` mode,
//! IIR exponential high-pass `HorizonLockFilter`, flat floating 3D `menuQuad`/`overlayQuad`
//! geometry, `DesktopMirrorCrop` UV sub-frustum math, and Phase B [`VrRuntimeBackend`] trait.
//!
//! Provenance: `Plugins/openRBRVR.dll` (`0x1005e7f0..0x1005e99d`, `0x1005d074..0x1005d170`,
//! `0x10063bd0..0x10064711`, `0x100738b0..0x10073ac9`, `0x10073050..0x10073160`).

use std::f32::consts::{PI, TAU};

use bytemuck::{Pod, Zeroable};
use glam::{EulerRot, Mat4, Quat, Vec3};
use rbr_formats::openrbrvr::{
    OpenRbrVrConfig, VR_HORIZON_LOCK_PITCH, VR_HORIZON_LOCK_ROLL, VR_HORIZON_LOCK_YAW,
    VrDesktopEye, VrDesktopWindowMode,
};

use crate::camera::{Camera, FrustumPlanes};

/// Retail `openRBRVR.dll` VR near clip plane (`0.01 m`, `0x3c23d70a`).
pub const VR_NEAR_PLANE_M: f32 = 0.01;
/// Retail `openRBRVR.dll` VR far clip plane (`10000.0 m`, `0x461c4000`).
pub const VR_FAR_PLANE_M: f32 = 10_000.0;
/// Default simulated interpupillary distance (`64 mm`).
pub const DEFAULT_VR_IPD_M: f32 = 0.064;
/// Default simulated symmetric HMD horizontal FOV (`90°`).
pub const DEFAULT_VR_FOV_DEG: f32 = 90.0;

/// Active VR presentation output mode in the cross-platform `rbr-render` Phase A core.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VrOutputMode {
    /// Disabled (100% Stage A zero-delta single-view baseline; `0 B` VR VRAM).
    #[default]
    Off,
    /// Side-by-side stereo (`Left Eye` left half, `Right Eye` right half) + floating 3D HUD/menu quad.
    SideBySide,
    /// Desktop companion mirror cropping the left VR eye per `desktopWindowSize`/`OffsetX`/`OffsetY`.
    LeftEyeMirror,
    /// Desktop companion mirror cropping the right VR eye per `desktopWindowSize`/`OffsetX`/`OffsetY`.
    RightEyeMirror,
    /// Desktop companion bonnet camera mirror (`desktopWindowMode = 'static'`).
    BonnetMirror,
}

impl VrOutputMode {
    #[must_use]
    pub const fn is_active(self) -> bool {
        !matches!(self, Self::Off)
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Off => Self::SideBySide,
            Self::SideBySide => Self::LeftEyeMirror,
            Self::LeftEyeMirror => Self::RightEyeMirror,
            Self::RightEyeMirror => Self::BonnetMirror,
            Self::BonnetMirror => Self::Off,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Off => Self::BonnetMirror,
            Self::SideBySide => Self::Off,
            Self::LeftEyeMirror => Self::SideBySide,
            Self::RightEyeMirror => Self::LeftEyeMirror,
            Self::BonnetMirror => Self::RightEyeMirror,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::SideBySide => "SIDE-BY-SIDE STEREO",
            Self::LeftEyeMirror => "LEFT EYE MIRROR",
            Self::RightEyeMirror => "RIGHT EYE MIRROR",
            Self::BonnetMirror => "BONNET MIRROR",
        }
    }

    #[must_use]
    pub fn from_cli_str(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "off" | "0" | "false" => Some(Self::Off),
            "sbs" | "stereo" | "side-by-side" | "side_by_side" | "on" | "1" => {
                Some(Self::SideBySide)
            }
            "mirror" | "left" | "vreye" | "left_mirror" => Some(Self::LeftEyeMirror),
            "right" | "right_mirror" => Some(Self::RightEyeMirror),
            "bonnet" | "static" => Some(Self::BonnetMirror),
            _ => None,
        }
    }

    #[must_use]
    pub fn from_config_desktop_mode(mode: VrDesktopWindowMode, eye: VrDesktopEye) -> Self {
        match mode {
            VrDesktopWindowMode::Off => Self::SideBySide,
            VrDesktopWindowMode::VrEye => match eye {
                VrDesktopEye::Left => Self::LeftEyeMirror,
                VrDesktopEye::Right => Self::RightEyeMirror,
            },
            VrDesktopWindowMode::Static => Self::BonnetMirror,
        }
    }
}

/// Asymmetric per-eye FOV tangents (`tan(angleLeft/Right/Down/Up)`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrFovTangents {
    pub tan_left: f32,
    pub tan_right: f32,
    pub tan_down: f32,
    pub tan_up: f32,
}

impl VrFovTangents {
    /// Symmetric tangents from horizontal FOV in degrees and eye aspect ratio (`w / h`).
    #[must_use]
    pub fn symmetric(fov_x_deg: f32, aspect: f32) -> Self {
        let safe_fov = if fov_x_deg.is_finite() {
            fov_x_deg.clamp(30.0, 150.0)
        } else {
            DEFAULT_VR_FOV_DEG
        };
        let safe_aspect = if aspect.is_finite() {
            aspect.clamp(0.25, 4.0)
        } else {
            1.0
        };
        let tx = (safe_fov.to_radians() * 0.5).tan();
        let ty = tx / safe_aspect;
        Self {
            tan_left: -tx,
            tan_right: tx,
            tan_down: -ty,
            tan_up: ty,
        }
    }

    /// Reversed-Z LH projection matrix for these tangents (`VR_NEAR_PLANE_M` -> `1.0`, `VR_FAR_PLANE_M` -> `0.0`).
    #[must_use]
    pub fn to_reversed_z_projection(self, near: f32, far: f32) -> Mat4 {
        Camera::reversed_z_perspective_from_tangents(
            self.tan_left,
            self.tan_right,
            self.tan_down,
            self.tan_up,
            near,
            far,
        )
    }
}

/// One stereo eye's local pose (relative to the seated head origin) and FOV tangents.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrEyePose {
    /// Local eye position in metres (`[x_right, y_up, z_fwd]`).
    pub position_m: [f32; 3],
    /// Local orientation quaternion `[x, y, z, w]`.
    pub orientation_xyzw: [f32; 4],
    pub fov: VrFovTangents,
}

/// Frame timing returned by a [`VrRuntimeBackend`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrFrameTiming {
    pub predicted_display_time_ns: i64,
    pub refresh_hz: f32,
    pub should_render: bool,
}

/// Per-frame stereo pose pair produced by a [`VrRuntimeBackend`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrStereoFrame {
    pub timing: VrFrameTiming,
    pub eyes: [VrEyePose; 2],
}

/// Phase B runtime adapter boundary (zero C SDK dependencies in default builds).
///
/// Phase A ships [`SimulatedHeadTrackerVrBackend`]; a future `#[cfg(feature = "openxr")]`
/// `OpenXrWgpuBackend` implements this exact trait without touching core rendering or non-OpenXR
/// builds on macOS / Linux / Windows.
pub trait VrRuntimeBackend {
    fn name(&self) -> &'static str;
    fn recenter(&mut self);
    fn begin_frame(
        &mut self,
        prediction_dampening_pct: u8,
        adjust_display_time_ms: i64,
    ) -> Option<VrStereoFrame>;
    fn eye_target_size(&self, super_sampling: f32) -> (u32, u32);
    fn acquire_eye_views(&mut self) -> Option<[&wgpu::TextureView; 2]>;
    fn end_frame(&mut self);
}

/// Phase A default cross-platform VR backend driving stereo eye poses from IPD, FOV, and 6-DOF
/// head-tracker input (returns `acquire_eye_views() == None` so `Renderer` renders SBS or mirror).
#[derive(Debug, Clone)]
pub struct SimulatedHeadTrackerVrBackend {
    pub ipd_m: f32,
    pub fov_x_deg: f32,
    pub eye_width: u32,
    pub eye_height: u32,
    pub refresh_hz: f32,
    pub head_position_m: [f32; 3],
    pub head_orientation: Quat,
    pub reference_position_m: [f32; 3],
    pub reference_yaw_rad: f32,
    frame_idx: i64,
}

impl Default for SimulatedHeadTrackerVrBackend {
    fn default() -> Self {
        Self {
            ipd_m: DEFAULT_VR_IPD_M,
            fov_x_deg: DEFAULT_VR_FOV_DEG,
            eye_width: 1280,
            eye_height: 720,
            refresh_hz: 90.0,
            head_position_m: [0.0; 3],
            head_orientation: Quat::IDENTITY,
            reference_position_m: [0.0; 3],
            reference_yaw_rad: 0.0,
            frame_idx: 0,
        }
    }
}

impl SimulatedHeadTrackerVrBackend {
    /// Updates raw head pose in metres / radians (`yaw_right`, `pitch_up`, `roll_cw`).
    pub fn set_head_pose(&mut self, pos_m: [f32; 3], yaw_rad: f32, pitch_rad: f32, roll_rad: f32) {
        self.head_position_m = pos_m;
        self.head_orientation = Quat::from_euler(EulerRot::YXZ, yaw_rad, -pitch_rad, -roll_rad);
    }
}

impl VrRuntimeBackend for SimulatedHeadTrackerVrBackend {
    fn name(&self) -> &'static str {
        "Simulated Stereo / HeadTracker (Phase A)"
    }

    fn recenter(&mut self) {
        self.reference_position_m = self.head_position_m;
        let (yaw, _, _) = self.head_orientation.to_euler(EulerRot::YXZ);
        self.reference_yaw_rad = yaw;
    }

    fn begin_frame(
        &mut self,
        prediction_dampening_pct: u8,
        adjust_display_time_ms: i64,
    ) -> Option<VrStereoFrame> {
        self.frame_idx = self.frame_idx.wrapping_add(1);
        let period_ns = (1_000_000_000.0 / self.refresh_hz.max(30.0)) as i64;
        let damp = (100 - prediction_dampening_pct.min(100)) as i64;
        let predicted = self.frame_idx * period_ns
            + (period_ns * damp) / 100
            + adjust_display_time_ms * 1_000_000;

        let aspect = self.eye_width.max(1) as f32 / self.eye_height.max(1) as f32;
        let fov = VrFovTangents::symmetric(self.fov_x_deg, aspect);
        let half_ipd = self.ipd_m.clamp(0.0, 0.12) * 0.5;
        let recenter_rot = Quat::from_rotation_y(-self.reference_yaw_rad);
        let rel_rot = recenter_rot * self.head_orientation;
        let rel_pos = recenter_rot
            * (Vec3::from(self.head_position_m) - Vec3::from(self.reference_position_m));
        let right = rel_rot * Vec3::X;
        let left_pos = rel_pos - right * half_ipd;
        let right_pos = rel_pos + right * half_ipd;
        let q = rel_rot.to_array();

        Some(VrStereoFrame {
            timing: VrFrameTiming {
                predicted_display_time_ns: predicted,
                refresh_hz: self.refresh_hz,
                should_render: true,
            },
            eyes: [
                VrEyePose {
                    position_m: left_pos.to_array(),
                    orientation_xyzw: q,
                    fov,
                },
                VrEyePose {
                    position_m: right_pos.to_array(),
                    orientation_xyzw: q,
                    fov,
                },
            ],
        })
    }

    fn eye_target_size(&self, super_sampling: f32) -> (u32, u32) {
        let ss = if super_sampling.is_finite() {
            super_sampling.clamp(0.25, 4.0)
        } else {
            1.0
        };
        let w = ((self.eye_width as f32) * ss).round().max(64.0) as u32;
        let h = ((self.eye_height as f32) * ss).round().max(64.0) as u32;
        (w, h)
    }

    fn acquire_eye_views(&mut self) -> Option<[&wgpu::TextureView; 2]> {
        None
    }

    fn end_frame(&mut self) {}
}

/// Applies `openRBRVR.dll` `worldScale` (`0x1005d074..0x1005d170`) and `3dof` (`0x1005e655`) to an
/// eye pose pair:
/// - `scaled_ipd = |pR - pL| * (1000.0 / world_scale.clamp(500, 1500))`
/// - `pL/pR = mid ∓ 0.5 * scaled_ipd * normalize(pR - pL)`
/// - When `three_dof == true`, zeroes head translation (`mid = 0`) while preserving IPD separation
///   and orientation.
#[must_use]
pub fn apply_world_scale_and_3dof(
    left: VrEyePose,
    right: VrEyePose,
    world_scale_milli: i32,
    three_dof: bool,
) -> [VrEyePose; 2] {
    let ws = world_scale_milli.clamp(500, 1500) as f32;
    let p_l = Vec3::from(left.position_m);
    let p_r = Vec3::from(right.position_m);
    let mid = if three_dof {
        Vec3::ZERO
    } else {
        (p_l + p_r) * 0.5
    };
    let delta = p_r - p_l;
    let ipd = delta.length();
    let (out_l, out_r) = if ipd > 1e-6 {
        let scaled_half = 0.5 * ipd * (1000.0 / ws);
        let dir = delta / ipd;
        (mid - dir * scaled_half, mid + dir * scaled_half)
    } else {
        (mid, mid)
    };
    [
        VrEyePose {
            position_m: out_l.to_array(),
            ..left
        },
        VrEyePose {
            position_m: out_r.to_array(),
            ..right
        },
    ]
}

/// Extracts forward-facing car Euler `[roll, pitch, yaw]` (radians, matching `EulerRot::YXZ` on
/// camera-aligned `[right, up, forward]` basis) from `VehicleState::render_body_matrix()`.
///
/// `body_to_render_mat4` stores `[body_left (-right), body_up (+up), body_back (-forward)]`, so
/// negating columns 0 and 2 yields the proper `SO(3)` forward-facing basis `[right, up, forward]`
/// whose `(yaw, pitch, roll)` aligns directly with `Camera`'s local `(up, right, forward)` axes.
#[must_use]
pub fn car_euler_rpy_from_render_body_matrix(body_mat: Mat4) -> [f32; 3] {
    let car_right = (-body_mat.x_axis.truncate()).normalize_or(Vec3::X);
    let car_up = body_mat.y_axis.truncate().normalize_or(Vec3::Y);
    let car_fwd = (-body_mat.z_axis.truncate()).normalize_or(Vec3::Z);
    let basis = glam::Mat3::from_cols(car_right, car_up, car_fwd);
    let (yaw, pitch, roll) = Quat::from_mat3(&basis).to_euler(EulerRot::YXZ);
    [roll, pitch, yaw]
}

/// Exponential IIR high-pass horizon-lock filter (`openRBRVR.dll` `0x10063bd0..0x10064711`).
///
/// Cancels rapid chassis bumps while letting sustained road slopes drift back smoothly at time
/// constant `tau` (`alpha = 1 - exp(-dt / tau)`), with `±π` shortest-arc unwrapping.
#[derive(Debug, Clone, Copy, Default)]
pub struct HorizonLockFilter {
    initialized: bool,
    filtered_roll: f32,
    filtered_pitch: f32,
    filtered_yaw: f32,
    last_residual_quat: Quat,
}

impl HorizonLockFilter {
    pub fn reset(&mut self) {
        self.initialized = false;
        self.filtered_roll = 0.0;
        self.filtered_pitch = 0.0;
        self.filtered_yaw = 0.0;
        self.last_residual_quat = Quat::IDENTITY;
    }

    #[must_use]
    pub const fn last_residual(&self) -> Quat {
        self.last_residual_quat
    }

    /// Steps the filter given raw car chassis Euler angles `[roll, pitch, yaw]` in radians,
    /// frame delta `dt_s`, lock bitmask (`0x01=Roll, 0x02=Pitch, 0x04=Yaw`), multiplier `[0, 1]`,
    /// and per-axis time constants `[tau_roll, tau_pitch, tau_yaw]` in seconds.
    ///
    /// Returns the high-pass residual Euler angles `[res_roll, res_pitch, res_yaw]` AND updates
    /// [`Self::last_residual`].
    pub fn step(
        &mut self,
        car_euler_rpy_rad: [f32; 3],
        dt_s: f32,
        lock_mask: u8,
        multiplier: f32,
        tau_rpy_s: [f32; 3],
    ) -> [f32; 3] {
        let [car_roll_rad, car_pitch_rad, car_yaw_rad] = car_euler_rpy_rad;
        let [tau_roll_s, tau_pitch_s, tau_yaw_s] = tau_rpy_s;
        if lock_mask == 0 || !multiplier.is_finite() || multiplier.abs() < 1e-6 {
            self.last_residual_quat = Quat::IDENTITY;
            return [0.0; 3];
        }
        let mult = multiplier.clamp(0.0, 1.0);
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.25)
        } else {
            1.0 / 90.0
        };
        let target_r = if (lock_mask & VR_HORIZON_LOCK_ROLL) != 0 && car_roll_rad.is_finite() {
            car_roll_rad * mult
        } else {
            0.0
        };
        let target_p = if (lock_mask & VR_HORIZON_LOCK_PITCH) != 0 && car_pitch_rad.is_finite() {
            car_pitch_rad * mult
        } else {
            0.0
        };
        let target_y = if (lock_mask & VR_HORIZON_LOCK_YAW) != 0 && car_yaw_rad.is_finite() {
            car_yaw_rad * mult
        } else {
            0.0
        };

        if !self.initialized {
            self.initialized = true;
            self.filtered_roll = target_r;
            self.filtered_pitch = target_p;
            self.filtered_yaw = target_y;
            self.last_residual_quat = Quat::IDENTITY;
            return [0.0; 3];
        }

        let step_axis = |prev: &mut f32, target: f32, tau: f32| -> f32 {
            let safe_tau = if tau.is_finite() {
                tau.clamp(0.005, 10.0)
            } else {
                1.0
            };
            let alpha = 1.0 - (-dt / safe_tau).exp();
            // Shortest-arc ±π unwrapping matching `fmod(angle - prev, 2π)` at `0x10063df0`.
            let unwrapped = *prev + wrap_angle_pi(target - *prev);
            let next_filtered = (1.0 - alpha) * *prev + alpha * unwrapped;
            let residual = unwrapped - next_filtered;
            *prev = wrap_angle_pi(next_filtered);
            residual
        };

        let res_r = if (lock_mask & VR_HORIZON_LOCK_ROLL) != 0 {
            step_axis(&mut self.filtered_roll, target_r, tau_roll_s)
        } else {
            0.0
        };
        let res_p = if (lock_mask & VR_HORIZON_LOCK_PITCH) != 0 {
            step_axis(&mut self.filtered_pitch, target_p, tau_pitch_s)
        } else {
            0.0
        };
        let res_y = if (lock_mask & VR_HORIZON_LOCK_YAW) != 0 {
            step_axis(&mut self.filtered_yaw, target_y, tau_yaw_s)
        } else {
            0.0
        };

        // Exact camera-local inverse of the high-frequency car bump `R_y(res_y)*R_x(res_p)*R_z(res_r)`:
        // right-multiplying `q_cam * last_residual_quat` cancels roll/pitch/yaw bumps at any heading.
        self.last_residual_quat = Quat::from_euler(EulerRot::YXZ, res_y, res_p, res_r).conjugate();
        [res_r, res_p, res_y]
    }
}

fn wrap_angle_pi(mut a: f32) -> f32 {
    if !a.is_finite() {
        return 0.0;
    }
    a = (a + PI).rem_euclid(TAU) - PI;
    a
}

/// Desktop companion mirror UV crop rectangle (`openRBRVR.dll` `0x10073050..0x10073160`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DesktopMirrorCrop {
    pub u0: f32,
    pub v0: f32,
    pub du: f32,
    pub dv: f32,
}

impl DesktopMirrorCrop {
    /// Computes clamped UV crop bounds `[u0, v0, du, dv]` in `[0, 1]` from percentage settings.
    #[must_use]
    pub fn from_config(size_pct: i32, offset_x_pct: i32, offset_y_pct: i32, aspect: f32) -> Self {
        let safe_aspect = if aspect.is_finite() {
            aspect.clamp(0.5, 4.0)
        } else {
            16.0 / 9.0
        };
        let size = size_pct.clamp(10, 100);
        let du = (size as f32 / 100.0).clamp(0.1, 1.0);
        let dv = (du / safe_aspect).clamp(0.05, 1.0);
        let max_ox = (100 - size).max(0);
        let max_oy = (100 - ((size as f32) / safe_aspect).trunc() as i32).max(0);
        let u0 = (offset_x_pct.clamp(0, max_ox) as f32 / 100.0).min(1.0 - du);
        let v0 = (offset_y_pct.clamp(0, max_oy) as f32 / 100.0).min(1.0 - dv);
        Self { u0, v0, du, dv }
    }

    /// Folds the UV crop rectangle directly into an eye's asymmetric FOV tangents.
    #[must_use]
    pub fn crop_tangents(self, fov: VrFovTangents) -> VrFovTangents {
        let tan_l = fov.tan_left + (fov.tan_right - fov.tan_left) * self.u0;
        let tan_r = fov.tan_left + (fov.tan_right - fov.tan_left) * (self.u0 + self.du);
        // `v = 0` is top (`tan_up`), `v = 1` is bottom (`tan_down`).
        let tan_u = fov.tan_up + (fov.tan_down - fov.tan_up) * self.v0;
        let tan_d = fov.tan_up + (fov.tan_down - fov.tan_up) * (self.v0 + self.dv);
        VrFovTangents {
            tan_left: tan_l,
            tan_right: tan_r,
            tan_down: tan_d,
            tan_up: tan_u,
        }
    }
}

/// Flat 4-vertex floating 3D quad geometry matching `openRBRVR.dll`
/// (`0x100738b0..0x10073ac9`, `0x100172a1..0x1001740a`, `0x10074320..0x100743b5`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VrQuadGeometry {
    /// Four corners in camera-local LH space (`[TL, TR, BR, BL]`): `[x, y, z]`.
    pub local_corners: [[f32; 3]; 4],
}

impl VrQuadGeometry {
    /// Retail `menuQuad`: `x = ±1.25 m`, `y = ±(1.25/aspect) m`, `z = 2.4 m`,
    /// transform `translate(0, -0.1, 0.65 - menuSize)`.
    #[must_use]
    pub fn menu_quad(aspect: f32, menu_size: f32) -> Self {
        let a = if aspect.is_finite() {
            aspect.clamp(0.5, 4.0)
        } else {
            16.0 / 9.0
        };
        let ms = if menu_size.is_finite() {
            menu_size.clamp(0.0, 2.5)
        } else {
            1.0
        };
        let hx = 1.25_f32;
        let hy = 1.25_f32 / a;
        let z = (2.4 + (0.65 - ms)).max(0.25);
        let ty = -0.1_f32;
        Self {
            local_corners: [
                [-hx, hy + ty, z],
                [hx, hy + ty, z],
                [hx, -hy + ty, z],
                [-hx, -hy + ty, z],
            ],
        }
    }

    /// Retail `overlayQuad`: `x = ±0.6 m`, `y = ±(0.6/aspect) m`, `z = 1.0 m`,
    /// transform `horizon_lock * scale(overlaySize, overlaySize, 1) * translate(tx, ty, tz)`.
    #[must_use]
    pub fn overlay_quad(
        aspect: f32,
        overlay_size: f32,
        translate_m: [f32; 3],
        horizon_lock: Quat,
    ) -> Self {
        let a = if aspect.is_finite() {
            aspect.clamp(0.5, 4.0)
        } else {
            16.0 / 9.0
        };
        let os = if overlay_size.is_finite() {
            overlay_size.clamp(0.05, 10.0)
        } else {
            1.0
        };
        let tx = if translate_m[0].is_finite() { translate_m[0] } else { 0.0 };
        let ty = if translate_m[1].is_finite() { translate_m[1] } else { 0.0 };
        let tz = if translate_m[2].is_finite() { translate_m[2] } else { 0.0 };
        let hx = 0.6_f32;
        let hy = 0.6_f32 / a;
        let base = [
            Vec3::new(-hx, hy, 1.0),
            Vec3::new(hx, hy, 1.0),
            Vec3::new(hx, -hy, 1.0),
            Vec3::new(-hx, -hy, 1.0),
        ];
        let mut corners = [[0.0_f32; 3]; 4];
        for (i, p) in base.into_iter().enumerate() {
            // Retail `openRBRVR.dll!0x10074326..0x10074395` scales columns 0/1 first, then translates:
            // `scale(os, os, 1) * translate(tx, ty, tz)` -> `((p.x + tx)*os, (p.y + ty)*os, p.z + tz)`.
            let scaled = Vec3::new((p.x + tx) * os, (p.y + ty) * os, (p.z + tz).max(0.2));
            // Retail `openRBRVR.dll!0x1001672a, 0x1007431e`: `horizon_lock` (`last_residual()`) is
            // the inverse residual `q_bump^{-1}` that keeps the horizon level in eye space, so a
            // car-anchored dashboard point tilts by `q_bump = horizon_lock.conjugate()` in eye
            // space — rotate `overlay_quad` by `horizon_lock.conjugate()` so HUD & cabin stay locked.
            let rot = horizon_lock.conjugate() * scaled;
            corners[i] = rot.to_array();
        }
        Self {
            local_corners: corners,
        }
    }
}

/// One resolved VR eye render slice.
#[derive(Debug, Clone, Copy)]
pub struct VrEyeViewSlice {
    pub eye_index: usize,
    pub viewport: [u32; 4],
    pub camera: Camera,
    pub view_proj: Mat4,
    pub inv_view_proj: Mat4,
    pub frustum: FrustumPlanes,
    /// Eye projection matrix used to project camera-local floating 3D HUD/menu quads.
    pub eye_local_proj: Mat4,
    /// Eye local offset from head center (meters) for stereo parallax on floating 3D quads.
    pub eye_local_offset: Vec3,
}

/// Complete VR frame render plan (`1` view for mirror modes, `2` views for `SideBySide`).
#[derive(Debug, Clone)]
pub struct VrFramePlan {
    pub views: Vec<VrEyeViewSlice>,
    pub use_floating_quad: bool,
}

/// Runtime state for `openRBRVR` owned by `Renderer` / `rbr-viewer`.
#[derive(Debug, Clone)]
pub struct VrRenderState {
    pub output_mode: VrOutputMode,
    pub config: OpenRbrVrConfig,
    pub ipd_m: f32,
    pub fov_x_deg: f32,
    pub horizon_lock: HorizonLockFilter,
    pub seat_offset_m: [f32; 3],
    pub is_replay: bool,
    pub debug_frame_ms: f32,
    /// Optional Bonnet/Hood camera used when `output_mode == VrOutputMode::BonnetMirror`
    /// (`desktopWindowMode = 'static'`).
    pub bonnet_camera: Option<Camera>,
}

impl Default for VrRenderState {
    fn default() -> Self {
        Self {
            output_mode: VrOutputMode::Off,
            config: OpenRbrVrConfig::default(),
            ipd_m: DEFAULT_VR_IPD_M,
            fov_x_deg: DEFAULT_VR_FOV_DEG,
            horizon_lock: HorizonLockFilter::default(),
            seat_offset_m: [0.0; 3],
            is_replay: false,
            debug_frame_ms: 0.0,
            bonnet_camera: None,
        }
    }
}

impl VrRenderState {
    /// Whether world dust/gravel particles should render per `renderParticles` &
    /// `alwaysRenderParticlesInReplay` (`HedgeHog3D.dll!0x10076672` parity).
    /// Windscreen rain/snow/cracks are never suppressed.
    #[must_use]
    pub const fn allows_world_particles(&self) -> bool {
        if !self.output_mode.is_active() {
            return true;
        }
        self.config.render_particles
            || (self.is_replay && self.config.always_render_particles_in_replay)
    }
}

/// Builds the stereo or desktop-mirror view plan for a VR frame.
#[must_use]
pub fn build_vr_frame_plan(
    state: &VrRenderState,
    head_cam: &Camera,
    target_w: u32,
    target_h: u32,
) -> VrFramePlan {
    let tw = target_w.max(1);
    let th = target_h.max(1);
    let far = head_cam.effective_far_plane().max(VR_FAR_PLANE_M);

    // Apply horizon-lock residual rotation in camera-local space (`q_cam * res_q`) so roll/pitch/yaw
    // chassis bumps cancel accurately regardless of car compass heading (`openRBRVR.dll!0x10016713`).
    let res_q = state.horizon_lock.last_residual();
    let cam_basis = glam::Mat3::from_cols(
        head_cam.right(),
        head_cam.up_vector(),
        head_cam.forward(),
    );
    let q_locked = Quat::from_mat3(&cam_basis) * res_q;
    let base_right = (q_locked * Vec3::X).normalize_or(head_cam.right());
    let base_up = (q_locked * Vec3::Y).normalize_or(head_cam.up_vector());
    let base_fwd = (q_locked * Vec3::Z).normalize_or(head_cam.forward());

    let desktop_aspect = (tw as f32) / (th as f32);
    let eye_aspect = match state.output_mode {
        VrOutputMode::SideBySide => ((tw / 2).max(1) as f32) / (th as f32),
        // Retail `openRBRVR.dll!0x10073080..0x10073134` crops the desktop mirror window out of a
        // 1:1 square VR eye (`du / dv == desktop_aspect`), so the uncropped mirror eye must use
        // `aspect = 1.0` to avoid double-dividing by `desktop_aspect`.
        VrOutputMode::LeftEyeMirror | VrOutputMode::RightEyeMirror => 1.0,
        VrOutputMode::BonnetMirror | VrOutputMode::Off => desktop_aspect,
    };
    let base_fov = VrFovTangents::symmetric(state.fov_x_deg, eye_aspect);
    let half_ipd = state.ipd_m.clamp(0.0, 0.12) * 0.5;
    let raw_left = VrEyePose {
        position_m: [-half_ipd, 0.0, 0.0],
        orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        fov: base_fov,
    };
    let raw_right = VrEyePose {
        position_m: [half_ipd, 0.0, 0.0],
        orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        fov: base_fov,
    };
    let [scaled_left, scaled_right] = apply_world_scale_and_3dof(
        raw_left,
        raw_right,
        state.config.world_scale,
        state.config.three_dof,
    );

    let make_eye_slice =
        |eye_index: usize, viewport: [u32; 4], pose: VrEyePose, fov: VrFovTangents| -> VrEyeViewSlice {
            let local_off = Vec3::from(pose.position_m);
            let world_eye = head_cam.eye
                + base_right * local_off.x
                + base_up * local_off.y
                + base_fwd * local_off.z;
            let mut cam =
                Camera::look_at_with_up(world_eye, world_eye + base_fwd, base_up, state.fov_x_deg);
            cam.near_plane = VR_NEAR_PLANE_M;
            cam.far_plane = far;
            let proj = fov.to_reversed_z_projection(VR_NEAR_PLANE_M, far);
            let vp = proj * cam.view_matrix();
            VrEyeViewSlice {
                eye_index,
                viewport,
                camera: cam,
                view_proj: vp,
                inv_view_proj: vp.inverse(),
                frustum: FrustumPlanes::from_reversed_z_view_proj(vp),
                eye_local_proj: proj,
                eye_local_offset: local_off,
            }
        };

    match state.output_mode {
        VrOutputMode::SideBySide => {
            let half_w = (tw / 2).max(1);
            let right_w = tw.saturating_sub(half_w);
            let l_slice = make_eye_slice(0, [0, 0, half_w, th], scaled_left, scaled_left.fov);
            let mut views = vec![l_slice];
            if right_w > 0 {
                let r_slice =
                    make_eye_slice(1, [half_w, 0, right_w, th], scaled_right, scaled_right.fov);
                views.push(r_slice);
            }
            VrFramePlan {
                views,
                use_floating_quad: true,
            }
        }
        VrOutputMode::LeftEyeMirror | VrOutputMode::RightEyeMirror => {
            let eye_idx = usize::from(state.output_mode == VrOutputMode::RightEyeMirror);
            let pose = if eye_idx == 0 {
                scaled_left
            } else {
                scaled_right
            };
            let crop = DesktopMirrorCrop::from_config(
                state.config.desktop_window_size,
                state.config.desktop_window_offset_x,
                state.config.desktop_window_offset_y,
                desktop_aspect,
            );
            let cropped_fov = crop.crop_tangents(pose.fov);
            let slice = make_eye_slice(eye_idx, [0, 0, tw, th], pose, cropped_fov);
            VrFramePlan {
                views: vec![slice],
                use_floating_quad: false,
            }
        }
        VrOutputMode::BonnetMirror => {
            let cam = state.bonnet_camera.unwrap_or(*head_cam);
            let proj = cam.projection_matrix(desktop_aspect);
            let vp = proj * cam.view_matrix();
            VrFramePlan {
                views: vec![VrEyeViewSlice {
                    eye_index: 0,
                    viewport: [0, 0, tw, th],
                    camera: cam,
                    view_proj: vp,
                    inv_view_proj: vp.inverse(),
                    frustum: FrustumPlanes::from_reversed_z_view_proj(vp),
                    eye_local_proj: proj,
                    eye_local_offset: Vec3::ZERO,
                }],
                use_floating_quad: false,
            }
        }
        VrOutputMode::Off => {
            let proj = head_cam.projection_matrix(desktop_aspect);
            let vp = proj * head_cam.view_matrix();
            VrFramePlan {
                views: vec![VrEyeViewSlice {
                    eye_index: 0,
                    viewport: [0, 0, tw, th],
                    camera: *head_cam,
                    view_proj: vp,
                    inv_view_proj: vp.inverse(),
                    frustum: FrustumPlanes::from_reversed_z_view_proj(vp),
                    eye_local_proj: proj,
                    eye_local_offset: Vec3::ZERO,
                }],
                use_floating_quad: false,
            }
        }
    }
}

/// GPU resources for compositing the floating 3D VR `menuQuad` / `overlayQuad` inside stereo eyes.
///
/// The offscreen overlay texture (`vr_overlay_tex`) is **lazily allocated** only when VR
/// `SideBySide` mode is actually rendered (`0 B` VRAM when VR is `Off`).
const VR_QUAD_WGSL: &str = r#"
struct VrQuadUniform {
    mvp: mat4x4<f32>,
};
@group(0) @binding(0) var<uniform> u_quad: VrQuadUniform;
@group(0) @binding(1) var t_overlay: texture_2d<f32>;
@group(0) @binding(2) var s_overlay: sampler;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) uv: vec2<f32>,
};
struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip = u_quad.mvp * vec4<f32>(in.pos, 1.0);
    out.uv = in.uv;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let c = textureSample(t_overlay, s_overlay, in.uv);
    if (c.a <= 0.002) {
        discard;
    }
    return c;
}
"#;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct VrQuadVertex {
    pos: [f32; 3],
    uv: [f32; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct VrQuadUniform {
    mvp: [[f32; 4]; 4],
}

pub(crate) struct VrQuadRenderer {
    bgl: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    uniform_bufs: [wgpu::Buffer; 2],
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    color_format: wgpu::TextureFormat,
    /// Lazily allocated offscreen overlay target (`None` => `0 B` VRAM when VR is Off).
    overlay_tex: Option<(u32, u32, wgpu::Texture, wgpu::TextureView, [wgpu::BindGroup; 2])>,
}

impl VrQuadRenderer {
    pub(crate) fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("vr_quad_shader"),
            source: wgpu::ShaderSource::Wgsl(VR_QUAD_WGSL.into()),
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("vr_quad_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: std::num::NonZeroU64::new(
                            std::mem::size_of::<VrQuadUniform>() as u64,
                        ),
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("vr_quad_pl"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("vr_quad_pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<VrQuadVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 12,
                            shader_location: 1,
                        },
                    ],
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    // `vr_overlay_tex` is cleared transparent and rendered with `SrcAlpha / OneMinusSrcAlpha`,
                    // storing premultiplied RGB `(rgb * a, a)`. Composite with premultiplied alpha to avoid
                    // darkening translucent HUD cards and SDF glyph edges by `a^2`.
                    blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("vr_quad_sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            ..Default::default()
        });
        let uniform_bufs = std::array::from_fn(|i| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(if i == 0 {
                    "vr_quad_u_left"
                } else {
                    "vr_quad_u_right"
                }),
                size: std::mem::size_of::<VrQuadUniform>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        let vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("vr_quad_vb"),
            size: (4 * std::mem::size_of::<VrQuadVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let indices: [u32; 6] = [0, 1, 2, 0, 2, 3];
        let ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("vr_quad_ib"),
            size: (indices.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        ib.slice(..)
            .get_mapped_range_mut()
            .expect("mapped vr quad IB")
            .copy_from_slice(bytemuck::cast_slice(&indices));
        ib.unmap();

        Self {
            bgl,
            pipeline,
            sampler,
            uniform_bufs,
            vb,
            ib,
            color_format,
            overlay_tex: None,
        }
    }

    /// Lazily allocates (or resizes) the transparent offscreen 2D HUD/menu texture.
    pub(crate) fn ensure_overlay_target(
        &mut self,
        device: &wgpu::Device,
        width: u32,
        height: u32,
    ) -> &wgpu::TextureView {
        let w = width.clamp(64, 2048);
        let h = height.clamp(64, 2048);
        let needs_new = self
            .overlay_tex
            .as_ref()
            .is_none_or(|(ow, oh, _, _, _)| *ow != w || *oh != h);
        if needs_new {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("vr_overlay_tex"),
                size: wgpu::Extent3d {
                    width: w,
                    height: h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: self.color_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
            let bgs = std::array::from_fn(|i| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("vr_quad_bg"),
                    layout: &self.bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: self.uniform_bufs[i].as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::TextureView(&view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::Sampler(&self.sampler),
                        },
                    ],
                })
            });
            self.overlay_tex = Some((w, h, tex, view, bgs));
        }
        &self.overlay_tex.as_ref().expect("overlay_tex allocated").3
    }

    /// Releases the lazy offscreen overlay texture when VR is turned off (`0 B` VRAM).
    pub(crate) fn release_overlay_target(&mut self) {
        self.overlay_tex = None;
    }

    pub(crate) const fn is_allocated(&self) -> bool {
        self.overlay_tex.is_some()
    }

    /// Composites the offscreen 2D HUD/menu texture onto `geom` inside each VR eye viewport.
    pub(crate) fn composite_into_eyes(
        &self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        views: &[VrEyeViewSlice],
        geom: VrQuadGeometry,
    ) {
        let Some((_, _, _, _, ref bgs)) = self.overlay_tex else {
            return;
        };
        let verts = [
            VrQuadVertex {
                pos: geom.local_corners[0],
                uv: [0.0, 0.0],
            },
            VrQuadVertex {
                pos: geom.local_corners[1],
                uv: [1.0, 0.0],
            },
            VrQuadVertex {
                pos: geom.local_corners[2],
                uv: [1.0, 1.0],
            },
            VrQuadVertex {
                pos: geom.local_corners[3],
                uv: [0.0, 1.0],
            },
        ];
        queue.write_buffer(&self.vb, 0, bytemuck::cast_slice(&verts));

        for (i, eye) in views.iter().take(2).enumerate() {
            // Translate quad from head space into eye-local space (`p_eye = p_head - eye_offset`).
            let mvp = eye.eye_local_proj * Mat4::from_translation(-eye.eye_local_offset);
            let u = VrQuadUniform {
                mvp: mvp.to_cols_array_2d(),
            };
            queue.write_buffer(&self.uniform_bufs[i], 0, bytemuck::bytes_of(&u));
        }

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_vr_quad_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.pipeline);
        pass.set_vertex_buffer(0, self.vb.slice(..));
        pass.set_index_buffer(self.ib.slice(..), wgpu::IndexFormat::Uint32);
        for (i, eye) in views.iter().take(2).enumerate() {
            let [vx, vy, vw, vh] = eye.viewport;
            if vw == 0 || vh == 0 {
                continue;
            }
            pass.set_viewport(vx as f32, vy as f32, vw as f32, vh as f32, 0.0, 1.0);
            pass.set_scissor_rect(vx, vy, vw, vh);
            pass.set_bind_group(0, &bgs[i], &[]);
            pass.draw_indexed(0..6, 0, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vr_tangent_projection_maps_near_far_and_asymmetry() {
        let fov = VrFovTangents {
            tan_left: -0.6,
            tan_right: 1.4,
            tan_down: -0.8,
            tan_up: 0.8,
        };
        let proj = fov.to_reversed_z_projection(VR_NEAR_PLANE_M, VR_FAR_PLANE_M);
        let p_near = proj.project_point3(Vec3::new(0.0, 0.0, VR_NEAR_PLANE_M));
        let p_far = proj.project_point3(Vec3::new(0.0, 0.0, VR_FAR_PLANE_M));
        assert!((p_near.z - 1.0).abs() < 1e-4, "near={}", p_near.z);
        assert!(p_far.z.abs() < 1e-4, "far={}", p_far.z);

        // Exact tangent edges map to NDC ±1.
        let p_left = proj.project_point3(Vec3::new(fov.tan_left, 0.0, 1.0));
        let p_right = proj.project_point3(Vec3::new(fov.tan_right, 0.0, 1.0));
        assert!((p_left.x + 1.0).abs() < 1e-5, "left edge={}", p_left.x);
        assert!((p_right.x - 1.0).abs() < 1e-5, "right edge={}", p_right.x);
    }

    #[test]
    fn vr_world_scale_and_3dof_behavior() {
        let fov = VrFovTangents::symmetric(90.0, 1.0);
        let left = VrEyePose {
            position_m: [0.10 - 0.032, 0.20, 0.30],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            fov,
        };
        let right = VrEyePose {
            position_m: [0.10 + 0.032, 0.20, 0.30],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            fov,
        };

        // worldScale = 500 -> 2x IPD (`0.128 m`), preserves head midpoint `(0.10, 0.20, 0.30)`.
        let [l500, r500] = apply_world_scale_and_3dof(left, right, 500, false);
        let ipd500 = (Vec3::from(r500.position_m) - Vec3::from(l500.position_m)).length();
        assert!((ipd500 - 0.128).abs() < 1e-5, "ipd500={ipd500}");
        let mid500 = (Vec3::from(r500.position_m) + Vec3::from(l500.position_m)) * 0.5;
        assert!((mid500 - Vec3::new(0.10, 0.20, 0.30)).length() < 1e-5);

        // worldScale = 1500 -> 2/3x IPD, and `3dof = true` zeroes head midpoint to `(0, 0, 0)`.
        let [l1500, r1500] = apply_world_scale_and_3dof(left, right, 1500, true);
        let ipd1500 = (Vec3::from(r1500.position_m) - Vec3::from(l1500.position_m)).length();
        assert!(
            (ipd1500 - 0.064 * (1000.0 / 1500.0)).abs() < 1e-5,
            "ipd1500={ipd1500}"
        );
        let mid1500 = (Vec3::from(r1500.position_m) + Vec3::from(l1500.position_m)) * 0.5;
        assert!(mid1500.length() < 1e-6, "3dof must zero translation: {mid1500:?}");
    }

    #[test]
    fn vr_horizon_lock_filter_highpass_decay_wrap_and_axis_isolation() {
        let mut f = HorizonLockFilter::default();
        let tau = 0.5_f32;
        let dt = 0.01_f32;
        // Initialize at 0.
        let r0 = f.step([0.0, 0.0, 0.0], dt, VR_HORIZON_LOCK_ROLL, 1.0, [tau; 3]);
        assert_eq!(r0, [0.0; 3]);

        // Sudden 0.2 rad roll bump: immediate residual ≈ 0.2 * exp(-dt/tau), pitch & yaw isolated to 0.
        let r1 = f.step([0.2, 0.5, 0.8], dt, VR_HORIZON_LOCK_ROLL, 1.0, [tau; 3]);
        assert!((r1[0] - 0.2 * (-dt / tau).exp()).abs() < 1e-4, "r1={r1:?}");
        assert_eq!(r1[1], 0.0);
        assert_eq!(r1[2], 0.0);

        // Sustained slope decays cleanly over 1.0 s (= 2*tau -> ~exp(-2) ≈ 0.1353 of step).
        let mut last = r1[0];
        for _ in 0..99 {
            last = f.step([0.2, 0.5, 0.8], dt, VR_HORIZON_LOCK_ROLL, 1.0, [tau; 3])[0];
        }
        assert!(
            (last - 0.2 * (-1.0 / tau).exp()).abs() < 1e-3,
            "sustained slope decay={last}"
        );

        // ±π wrap continuity on yaw: crossing +3.10 -> -3.10 (+0.083 rad step) stays continuous.
        let mut fy = HorizonLockFilter::default();
        let _ = fy.step([0.0, 0.0, 3.10], dt, VR_HORIZON_LOCK_YAW, 1.0, [tau; 3]);
        let ry = fy.step([0.0, 0.0, -3.10], dt, VR_HORIZON_LOCK_YAW, 1.0, [tau; 3]);
        assert!(
            ry[2].abs() < 0.2,
            "±π wrap must not spike by 2π, got {}",
            ry[2]
        );
    }

    #[test]
    fn vr_quad_geometry_and_desktop_mirror_crop() {
        let mq = VrQuadGeometry::menu_quad(16.0 / 9.0, 1.0);
        assert!((mq.local_corners[0][0] + 1.25).abs() < 1e-5);
        assert!((mq.local_corners[0][2] - 2.05).abs() < 1e-5); // 2.4 + 0.65 - 1.0 = 2.05

        let oq = VrQuadGeometry::overlay_quad(16.0 / 9.0, 2.0, [0.1, -0.2, 0.3], Quat::IDENTITY);
        // Retail `scale * translate` (`0x10074326..0x10074395`): `(-0.6 + 0.1) * 2.0 = -1.0`.
        assert!((oq.local_corners[0][0] - (-0.6 + 0.1) * 2.0).abs() < 1e-5);
        assert!((oq.local_corners[0][2] - 1.3).abs() < 1e-5);

        let crop = DesktopMirrorCrop::from_config(50, 25, 25, 1.0);
        assert!((crop.u0 - 0.25).abs() < 1e-5);
        assert!((crop.v0 - 0.25).abs() < 1e-5);
        assert!((crop.du - 0.50).abs() < 1e-5);
        assert!((crop.dv - 0.50).abs() < 1e-5);
        let base_fov = VrFovTangents::symmetric(90.0, 1.0); // [-1, 1] x [-1, 1]
        let sub = crop.crop_tangents(base_fov);
        assert!((sub.tan_left + 0.5).abs() < 1e-5);
        assert!((sub.tan_right - 0.5).abs() < 1e-5);
        assert!((sub.tan_down + 0.5).abs() < 1e-5);
        assert!((sub.tan_up - 0.5).abs() < 1e-5);

        // `16:9` desktop mirror crop preserves exact `16:9` aspect ratio without double-dividing.
        let mut st = VrRenderState {
            output_mode: VrOutputMode::LeftEyeMirror,
            fov_x_deg: 90.0,
            ..Default::default()
        };
        st.config.desktop_window_size = 100;
        st.config.desktop_window_offset_x = 0;
        st.config.desktop_window_offset_y = 22;
        let head = Camera::look_at(Vec3::ZERO, Vec3::Z, 90.0);
        let plan = build_vr_frame_plan(&st, &head, 1280, 720);
        assert_eq!(plan.views.len(), 1);
        let p = plan.views[0].eye_local_proj;
        let ratio = p.col(1).y / p.col(0).x; // `(2/(t-b)) / (2/(r-l)) = (r-l)/(t-b)`
        assert!(
            (ratio - (16.0 / 9.0)).abs() < 1e-4,
            "16:9 mirror aspect must be 16/9, got {ratio}"
        );
        // `target_w == 1` in SideBySide never emits out-of-bounds viewports (`x + w <= target_w`).
        let sbs_st = VrRenderState {
            output_mode: VrOutputMode::SideBySide,
            ..Default::default()
        };
        let tiny_plan = build_vr_frame_plan(&sbs_st, &head, 1, 720);
        for v in &tiny_plan.views {
            assert!(v.viewport[0] + v.viewport[2] <= 1);
        }
    }

    #[test]
    fn vr_horizon_lock_cancels_bumps_in_camera_local_space_at_all_headings() {
        for heading_deg in [0.0_f32, 90.0, 180.0, 270.0] {
            let yaw0 = heading_deg.to_radians();
            let mut st = VrRenderState {
                output_mode: VrOutputMode::SideBySide,
                ..Default::default()
            };
            let mask = VR_HORIZON_LOCK_ROLL | VR_HORIZON_LOCK_PITCH | VR_HORIZON_LOCK_YAW;
            let dt = 0.001_f32; // small dt so high-pass residual ≈ 99.9% of bump
            let _ = st.horizon_lock.step([0.0, 0.0, yaw0], dt, mask, 1.0, [1.0; 3]);
            // Sudden roll + pitch + yaw bump at this heading.
            let d_roll = 0.20_f32;
            let d_pitch = 0.15_f32;
            let d_yaw = 0.10_f32;
            let _ = st
                .horizon_lock
                .step([d_roll, d_pitch, yaw0 + d_yaw], dt, mask, 1.0, [1.0; 3]);
            let q_bumped = Quat::from_euler(EulerRot::YXZ, yaw0 + d_yaw, d_pitch, d_roll);
            let bumped_cam = Camera::look_at_with_up(
                Vec3::ZERO,
                q_bumped * Vec3::Z,
                q_bumped * Vec3::Y,
                90.0,
            );
            let plan = build_vr_frame_plan(&st, &bumped_cam, 1280, 720);
            let locked_cam = plan.views[0].camera;
            let q_level = Quat::from_rotation_y(yaw0);
            let want_fwd = q_level * Vec3::Z;
            let want_up = q_level * Vec3::Y;
            assert!(
                (locked_cam.forward() - want_fwd).length() < 0.01,
                "heading={heading_deg}° fwd mismatch: got {:?}, want {:?}",
                locked_cam.forward(),
                want_fwd
            );
            assert!(
                (locked_cam.up_vector() - want_up).length() < 0.01,
                "heading={heading_deg}° up mismatch: got {:?}, want {:?}",
                locked_cam.up_vector(),
                want_up
            );
            // Verify `overlay_quad` tilts identically to a car-anchored dashboard point in
            // horizon-locked eye space (`openRBRVR.dll!0x1001672a, 0x1007431e`, `VR-R2-M2`).
            let p_car = Vec3::new(-0.6, 0.6 / (16.0 / 9.0), 1.0);
            let p_world = q_bumped * p_car;
            let dash_in_eye = Vec3::new(
                p_world.dot(locked_cam.right()),
                p_world.dot(locked_cam.up_vector()),
                p_world.dot(locked_cam.forward()),
            );
            let ov_q = VrQuadGeometry::overlay_quad(
                16.0 / 9.0,
                1.0,
                [0.0; 3],
                st.horizon_lock.last_residual(),
            );
            let quad_corner = Vec3::from(ov_q.local_corners[0]);
            assert!(
                (quad_corner - dash_in_eye).length() < 0.01,
                "heading={heading_deg}° overlayQuad diverged from dashboard: quad={quad_corner:?}, dash={dash_in_eye:?}"
            );
        }

        // Recentering at 90° yaw rotates subsequent head translation into recentered frame.
        let mut backend = SimulatedHeadTrackerVrBackend::default();
        backend.set_head_pose([1.0, 0.0, 2.0], std::f32::consts::FRAC_PI_2, 0.0, 0.0);
        backend.recenter();
        // Move +1.0 m along world +X (which is forward when facing yaw=+90°).
        backend.set_head_pose([2.0, 0.0, 2.0], std::f32::consts::FRAC_PI_2, 0.0, 0.0);
        let frame = backend.begin_frame(0, 0).expect("frame");
        let mid = (Vec3::from(frame.eyes[0].position_m) + Vec3::from(frame.eyes[1].position_m)) * 0.5;
        assert!(mid.x.abs() < 1e-4 && (mid.z - 1.0).abs() < 1e-4, "mid={mid:?}");
    }
}
