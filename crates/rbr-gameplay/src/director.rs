//! 1:1 pure-Rust reimplementation of shipped `Plugins/DirectorsCut.dll` v1.0.0 core camera,
//! effects, recorder/FPV drone, and Easter Egg engine.
//!
//! All coordinates inside this module operate in retail RBR right-handed Z-up space
//! (`+X` Right, `+Y` Forward, `+Z` Up) with row-major 3×3 camera basis matrices
//! (`row 0 = Right`, `row 1 = Forward`, `row 2 = Up`), matching `DirectorsCut.dll` 1:1.
//! Conversion to `rbr-render`'s left-handed Y-up space is performed via [`rbr_to_render_vec3`].
//!
//! Provenance: directorscut_dll:0x10002fd0, directorscut_dll:0x10003150, directorscut_dll:0x10003210, directorscut_dll:0x100033b0, directorscut_dll:0x10003450, directorscut_dll:0x10003500, directorscut_dll:0x100039c0, directorscut_dll:0x10003aa0, directorscut_dll:0x10016ad0, directorscut_dll:0x10016d50, directorscut_dll:0x100170a0, directorscut_dll:0x10017150, directorscut_dll:0x100171d0, directorscut_dll:0x100174a0, directorscut_dll:0x10017540, directorscut_dll:0x100179f0, directorscut_dll:0x10017df0, directorscut_dll:0x100182b0, directorscut_dll:0x10018330, directorscut_dll:0x10018450, directorscut_dll:0x10019a30, directorscut_dll:0x1001a1a0, directorscut_dll:0x1001a810, directorscut_dll:0x1001ab10, directorscut_dll:0x1001b020, directorscut_dll:0x1001b350, directorscut_dll:0x1001b3f0, directorscut_dll:0x1001bb60, directorscut_dll:0x1001c0a0, directorscut_dll:0x1001d4c0, directorscut_dll:0x10024400, directorscut_dll:0x10024670, directorscut_dll:0x10025500, directorscut_dll:0x10025620, directorscut_dll:0x10027cb0, directorscut_dll:0x10028d70, directorscut_dll:0x10028e40, directorscut_dll:0x1002968a, directorscut_dll:0x10029890, directorscut_dll:0x10029d40, directorscut_dll:0x10029e50, directorscut_dll:0x1002a300, directorscut_dll:0x1002a570, directorscut_dll:0x1002a8d0, directorscut_dll:0x100845b0, directorscut_dll:0x10084720, directorscut_dll:0x10084810, directorscut_dll:0x10084d90, directorscut_dll:0x10085070, directorscut_dll:0x10085eb0, directorscut_dll:0x10086030, directorscut_dll:0x100863c0, directorscut_dll:0x10086b30, directorscut_dll:0x1009c150, directorscut_dll:0x1009c420, directorscut_dll:0x1009cbc0, directorscut_dll:0x1009cfa0, directorscut_dll:0x1009d2b0, directorscut_dll:0x1009db10, directorscut_dll:0x1009e490, directorscut_dll:0x1009eae0, directorscut_dll:0x1009ec80, directorscut_dll:0x1009f490, directorscut_dll:0x1009f770, directorscut_dll:0x1009f9b0, directorscut_dll:0x1009fc40, directorscut_dll:0x1009fd30, directorscut_dll:0x100a01b0, directorscut_dll:0x100a0420

use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use glam::{Quat, Vec3};
use rbr_formats::directorscut::{
    DC_SAVED_VIEW_SLOTS, DcCarCameraData, DcConfig, DcFreecamMode, DcFreecamType, DcHotkeys,
    DcLanguage, DcPaths, DcSavedView, DcSavedViews,
};

use crate::driveline::DrivelineTrack;

/// Maximum Recorder Cam samples (`12,000` at 20 Hz = `600 s`, `0x10019e30`).
pub const DC_RECORDER_MAX_SAMPLES: usize = 12_000;
/// Recorder Cam fixed capture & resampling period (`0.05 s` = 20 Hz, `0x10019e30`, `0x10084d90`).
pub const DC_RECORDER_STEP_S: f32 = 0.05;
/// Box-car smoothing preset durations `[Off, Soft, Medium, Hard, Very Hard]` (`0x100844c4`).
pub const DC_RECORDER_SMOOTH_DURATIONS_S: [f32; 5] = [0.0, 0.45, 0.90, 2.55, 4.55];
/// Default FOV & Near on-screen HUD auto-hide timer (`2.5 s`, `0x40200000` at `0x10024801`).
pub const DC_FOV_NEAR_HUD_DURATION_S: f32 = 2.5;
/// Default Chase camera FOV when Directors Cut is inactive (`[0x101013c4] = 75.0`).
pub const DC_DEFAULT_CHASE_FOV_DEG: f32 = 75.0;

/// Exact 5 RIP Richard FrontEnd Memorial camera scenes from `DirectorsCut.dll!0x101013d0`
/// (stride `0x34`: `pos`, row-major `Mat3`, `fov_x_deg`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcMemorialScene {
    pub pos: [f32; 3],
    pub rot: [f32; 9],
    pub fov_deg: f32,
}

pub const DC_RIP_RICHARD_SCENES: [DcMemorialScene; 5] = [
    DcMemorialScene {
        pos: [1.228_3, 44.74, -1.401_1],
        rot: [
            0.997_3, 0.054_03, -0.049_69, -0.034_16, 0.940_8, 0.337_1, 0.064_97, -0.334_5, 0.940_1,
        ],
        fov_deg: 13.2,
    },
    DcMemorialScene {
        pos: [0.08, 41.45, -1.18],
        rot: [
            1.0, 0.02, 0.01, -0.021, 0.998, 0.065, -0.009, -0.065, 0.998,
        ],
        fov_deg: 31.8,
    },
    DcMemorialScene {
        pos: [3.68, 42.86, -1.08],
        rot: [
            0.834, 0.551, 0.01, -0.551, 0.833, 0.044, 0.016, -0.042, 0.999,
        ],
        fov_deg: 36.53,
    },
    DcMemorialScene {
        pos: [-1.92, 99.56, -0.08],
        rot: [
            -0.969, -0.247, 0.01, 0.243, -0.958, -0.149, 0.047, -0.142, 0.989,
        ],
        fov_deg: 58.96,
    },
    DcMemorialScene {
        pos: [-3.82, 90.85, -1.27],
        rot: [
            0.889, -0.458, 0.01, 0.449, 0.876, 0.179, -0.091, -0.155, 0.984,
        ],
        fov_deg: 27.87,
    },
];

// ---------------------------------------------------------------------------
// Exact RBR RH Z-up Math (`0x10002fd0..0x10003aa0`, `0x1001d4c0`, `0x1009fc40`)
// ---------------------------------------------------------------------------

/// Converts a position or direction vector from RBR RH Z-up `(X=R, Y=F, Z=U)` to `rbr-render`
/// LH Y-up `(X=R, Y=U, Z=F)`.
#[must_use]
pub const fn rbr_to_render_vec3(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

/// Converts a position or direction vector from `rbr-render` LH Y-up `(X=R, Y=U, Z=F)` to RBR RH
/// Z-up `(X=R, Y=F, Z=U)`.
#[must_use]
pub const fn render_to_rbr_vec3(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

/// Row-major 3×3 camera or car basis matrix in RBR RH Z-up space (`Row0=R, Row1=F, Row2=U`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcMat3(pub [f32; 9]);

impl Default for DcMat3 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl DcMat3 {
    pub const IDENTITY: Self = Self([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);

    #[must_use]
    pub const fn row0(self) -> Vec3 {
        Vec3::new(self.0[0], self.0[1], self.0[2])
    }

    #[must_use]
    pub const fn row1(self) -> Vec3 {
        Vec3::new(self.0[3], self.0[4], self.0[5])
    }

    #[must_use]
    pub const fn row2(self) -> Vec3 {
        Vec3::new(self.0[6], self.0[7], self.0[8])
    }

    #[must_use]
    pub fn from_rows(r0: Vec3, r1: Vec3, r2: Vec3) -> Self {
        Self([r0.x, r0.y, r0.z, r1.x, r1.y, r1.z, r2.x, r2.y, r2.z])
    }

    /// Builds the RBR car matrix from physics quaternion `orientation_phys` (RH Z-up, car nose `-Y`):
    /// `Row0 = q*X`, `Row1 = q*Y`, `Row2 = q*Z`, so `M^T * v_local = q * v_local` and
    /// `M * v_world = q^{-1} * v_world`.
    #[must_use]
    pub fn from_car_quat(q: Quat) -> Self {
        let q = if q.is_finite() && q.length_squared() > 1e-12 {
            q.normalize()
        } else {
            Quat::IDENTITY
        };
        Self::from_rows(q * Vec3::X, q * Vec3::Y, q * Vec3::Z)
    }

    /// Matrix-vector product `M * v` (world -> local in camera/car basis).
    #[must_use]
    pub fn mul_vec(self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.row0().dot(v),
            self.row1().dot(v),
            self.row2().dot(v),
        )
    }

    /// Transpose matrix-vector product `M^T * v` (local -> world in camera/car basis).
    #[must_use]
    pub fn transpose_mul_vec(self, v: Vec3) -> Vec3 {
        self.row0() * v.x + self.row1() * v.y + self.row2() * v.z
    }

    #[must_use]
    pub fn transpose(self) -> Self {
        let m = self.0;
        Self([m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]])
    }

    /// Row-major matrix multiply `A * B` (`DirectorsCut.dll!0x10003210`).
    #[must_use]
    pub fn mul_mat(self, rhs: Self) -> Self {
        let a = self.0;
        let b = rhs.0;
        let mut out = [0.0f32; 9];
        for r in 0..3 {
            for c in 0..3 {
                out[r * 3 + c] =
                    a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
            }
        }
        Self(out)
    }

    /// Exact `DirectorsCut.dll!0x10002fd0` (`EulerToMat3(rx=pitch, ry=roll, rz=yaw)`):
    /// `M = R_x(-rx) * R_y(-ry) * R_z(-rz)`.
    #[must_use]
    pub fn from_euler(euler: Vec3) -> Self {
        let (sa, ca) = (-euler.x).sin_cos();
        let (sb, cb) = (-euler.y).sin_cos();
        let (sc, cc) = (-euler.z).sin_cos();
        Self([
            cb * cc,
            cb * sc,
            -sb,
            sa * sb * cc - ca * sc,
            sa * sb * sc + ca * cc,
            sa * cb,
            ca * sb * cc + sa * sc,
            ca * sb * sc - sa * cc,
            ca * cb,
        ])
    }

    /// Exact `DirectorsCut.dll!0x10003150` (`Mat3ToEuler(M) -> (rx=pitch, ry=roll, rz=yaw)`).
    #[must_use]
    pub fn to_euler(self) -> Vec3 {
        let m = self.0;
        let ry = -(-m[2]).clamp(-1.0, 1.0).asin();
        let rx = -m[5].atan2(m[8]);
        let rz = -m[1].atan2(m[0]);
        Vec3::new(rx, ry, rz)
    }

    /// Exact `DirectorsCut.dll!0x100033b0` (`ApplyLocalEuler`): `EulerToMat3(d_euler) * M`.
    #[must_use]
    pub fn apply_local_euler(self, d_euler: Vec3) -> Self {
        Self::from_euler(d_euler).mul_mat(self)
    }

    /// Re-orthonormalizes basis rows to prevent long-session float drift while preserving handedness.
    #[must_use]
    pub fn orthonormalized(self) -> Self {
        let r1 = self.row1().normalize_or(Vec3::Y);
        let r0 = r1.cross(self.row2()).normalize_or(Vec3::X);
        let r2 = r0.cross(r1).normalize_or(Vec3::Z);
        Self::from_rows(r0, r1, r2)
    }
}

/// Exact `DirectorsCut.dll!0x1009fc40` (`VecToEuler(cam_pos, target) -> (pitch, 0, yaw)`).
#[must_use]
pub fn dc_vec_to_euler(cam_pos: Vec3, target: Vec3) -> Vec3 {
    let d = target - cam_pos;
    let horiz = d.x.hypot(d.y);
    let rz = d.x.atan2(d.y);
    let rx = -d.z.atan2(horiz);
    Vec3::new(rx, 0.0, rz)
}

/// Exact `DirectorsCut.dll!0x1001d4c0` (`CameraLookAt(cam_pos, target)`).
#[must_use]
pub fn dc_camera_look_at(cam_pos: Vec3, target: Vec3) -> DcMat3 {
    DcMat3::from_euler(dc_vec_to_euler(cam_pos, target))
}

/// Wraps angle delta into `(-PI, PI]` for shortest-arc yaw interpolation.
#[must_use]
pub fn wrap_angle_pi(mut a: f32) -> f32 {
    if !a.is_finite() {
        return 0.0;
    }
    while a > PI {
        a -= TAU;
    }
    while a <= -PI {
        a += TAU;
    }
    a
}

/// Exact `DirectorsCut.dll!0x100039c0`: linear interpolation on pitch/roll and shortest-arc on yaw.
#[must_use]
pub fn dc_euler_lerp_shortest_yaw(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    let dy = wrap_angle_pi(b.z - a.z);
    Vec3::new(
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        wrap_angle_pi(a.z + dy * t),
    )
}

#[must_use]
fn smoothstep01(t: f32) -> f32 {
    let x = t.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Static 200-entry deterministic 1D cosine-interpolated Perlin noise matching `0x10003aa0`.
#[derive(Debug, Clone)]
pub struct DcPerlin1D {
    table: [f32; 200],
}

impl Default for DcPerlin1D {
    fn default() -> Self {
        let mut table = [0.0f32; 200];
        // MSVC CRT LCG (`holdrand = holdrand * 214013 + 2531011; (holdrand >> 16) & 0x7fff`)
        let mut state: u32 = 1;
        for slot in &mut table {
            state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
            let r = ((state >> 16) & 0x7fff) as f32 / 32767.0;
            *slot = r;
        }
        Self { table }
    }
}

impl DcPerlin1D {
    /// Evaluates periodic 1D cosine-interpolated noise in `[-1.0, +1.0]` (`0x10003aa0`).
    #[must_use]
    pub fn sample(&self, phase: f32) -> f32 {
        let p = phase.rem_euclid(200.0);
        let i0 = (p.floor() as usize) % 200;
        let i1 = (i0 + 1) % 200;
        let frac = p - p.floor();
        let u = (1.0 - (frac * PI).cos()) * 0.5;
        let v = self.table[i0] * (1.0 - u) + self.table[i1] * u;
        v * 2.0 - 1.0
    }
}

// ---------------------------------------------------------------------------
// PID Controller (`0x100a01b0`, `0x100a0420`, `0x10003450`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcPidParams {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub v_max: f32,
    pub a_max: f32,
    pub drift_amp: f32,
    pub drift_freq: f32,
    pub avg_n: usize,
}

impl DcPidParams {
    #[must_use]
    pub const fn default_motion() -> Self {
        Self {
            kp: 8.0,
            ki: 0.0,
            kd: 5.0,
            v_max: 50.0,
            a_max: 10.0,
            drift_amp: 0.0,
            drift_freq: 0.0,
            avg_n: 5,
        }
    }

    #[must_use]
    pub const fn default_autofov() -> Self {
        Self {
            kp: 8.0,
            ki: 0.0,
            kd: 5.0,
            v_max: 180.0,
            a_max: 75.0,
            drift_amp: 0.0,
            drift_freq: 0.0,
            avg_n: 5,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct DcPidState {
    pub value: f32,
    pub velocity: f32,
    pub integral: f32,
    pub prev_err: f32,
    pub angle_blend: f32,
    pub initialized: bool,
    window: [f32; 16],
    window_len: usize,
    window_cursor: usize,
}

impl DcPidState {
    pub fn reset(&mut self, initial_value: f32) {
        self.value = initial_value;
        self.velocity = 0.0;
        self.integral = 0.0;
        self.prev_err = 0.0;
        self.angle_blend = 0.0;
        self.initialized = true;
        self.window = [0.0; 16];
        self.window_len = 0;
        self.window_cursor = 0;
    }

    fn push_moving_avg(&mut self, v: f32, n: usize) -> f32 {
        let cap = n.clamp(1, 16);
        self.window[self.window_cursor % cap] = v;
        self.window_cursor = (self.window_cursor + 1) % cap;
        if self.window_len < cap {
            self.window_len += 1;
        }
        let sum: f32 = self.window[..self.window_len].iter().sum();
        sum / self.window_len as f32
    }

    /// Retail `LinearPID` (`0x100a0420..0x100a051a` + `MovAvg` `0x10003450`):
    /// clamps acceleration to `[-a_max, +a_max]`, runs `MovAvg` on acceleration,
    /// integrates `vel = clamp(vel + avg_acc * dt, -v_max, v_max)` and `val += vel * dt`,
    /// skipping integration unless `0.0 < dt < 0.2`.
    pub fn step_linear(&mut self, target: f32, dt: f32, p: &DcPidParams) -> f32 {
        if !self.initialized {
            self.reset(target);
            return target;
        }
        if !(dt > 0.0 && f64::from(dt) < 0.2) {
            return self.value;
        }
        let err = target - self.value;
        self.integral += err * dt;
        let deriv = (err - self.prev_err) / dt;
        self.prev_err = err;
        let acc = (p.kp * err + p.ki * self.integral + p.kd * deriv).clamp(-p.a_max, p.a_max);
        let avg_acc = self.push_moving_avg(acc, p.avg_n);
        self.velocity = (self.velocity + avg_acc * dt).clamp(-p.v_max, p.v_max);
        self.value += self.velocity * dt;
        self.value
    }

    /// Retail `AnglePID` (`0x100a01b0..0x100a0417`): shortest-arc angular error,
    /// deadzone taper (`0x100a0236..0x100a027d`), velocity-gated blend `[esi+0x338]`
    /// (`0x100a027d..0x100a0309`), acceleration clamp `[-a_max, +a_max]`, and integration
    /// only when `0.0 < dt < 0.2`.
    pub fn step_angle(&mut self, target: f32, dt: f32, deadzone: f32, p: &DcPidParams) -> f32 {
        if !self.initialized {
            self.reset(target);
            return target;
        }
        let err = wrap_angle_pi(target - self.value);
        let over = (err.abs() - deadzone).max(0.0);
        let dz_scale = if over <= 0.0 {
            0.05
        } else if over < deadzone {
            over / deadzone
        } else {
            1.0
        };
        if self.velocity.abs() > 0.3 {
            self.angle_blend = (self.angle_blend - dt * 0.5).clamp(0.0, 1.0);
        } else {
            self.angle_blend = (self.angle_blend + dt * 0.5).clamp(0.0, 1.0);
        }
        if !(dt > 0.0 && f64::from(dt) < 0.2) {
            return self.value;
        }
        self.integral += err * dt;
        let deriv = (err - self.prev_err) / dt;
        self.prev_err = err;
        let acc =
            (p.kp * err + p.ki * self.integral + p.kd * deriv).clamp(-p.a_max, p.a_max) * dz_scale;
        self.velocity = (self.velocity + acc * dt).clamp(-p.v_max, p.v_max);
        let raw_target = self.value + err;
        let integrated = self.value + self.velocity * dt;
        let blended = raw_target + (integrated - raw_target) * self.angle_blend;
        self.value = wrap_angle_pi(blended);
        self.value
    }
}

// ---------------------------------------------------------------------------
// Camera Enums, Settings (`DCSettings` `0x1010112c`) & Runtime Telemetry
// ---------------------------------------------------------------------------

/// All 9 camera types registered in `DirectorsCut.dll!0x10018450`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DcCameraId {
    Freecam = 0,
    Roadside = 1,
    AutoStage = 2,
    Cam360 = 3,
    Chase = 4,
    Onboard = 5,
    Helmet = 6,
    Transition = 7,
    Recorder = 8,
}

impl DcCameraId {
    pub const ALL: [Self; 9] = [
        Self::Freecam,
        Self::Roadside,
        Self::AutoStage,
        Self::Cam360,
        Self::Chase,
        Self::Onboard,
        Self::Helmet,
        Self::Transition,
        Self::Recorder,
    ];

    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[must_use]
    pub const fn from_index(i: usize) -> Self {
        match i % 9 {
            0 => Self::Freecam,
            1 => Self::Roadside,
            2 => Self::AutoStage,
            3 => Self::Cam360,
            4 => Self::Chase,
            5 => Self::Onboard,
            6 => Self::Helmet,
            7 => Self::Transition,
            _ => Self::Recorder,
        }
    }

    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Freecam => "Freecam",
            Self::Roadside => "Roadside",
            Self::AutoStage => "Auto Stage",
            Self::Cam360 => "360 View",
            Self::Chase => "Chase",
            Self::Onboard => "Onboard",
            Self::Helmet => "Head",
            Self::Transition => "Transition",
            Self::Recorder => "Recorder",
        }
    }

    /// Exact retail `cam+0x2e8` mode capability (`0x1001b537`, `0x1001bb60`):
    /// `0` = Setup+Action, `1` = Action-only, `2` = Setup+Action+Recording.
    #[must_use]
    pub const fn mode_capability(self) -> u8 {
        match self {
            Self::AutoStage | Self::Chase | Self::Helmet => 1,
            Self::Recorder => 2,
            Self::Freecam | Self::Roadside | Self::Cam360 | Self::Onboard | Self::Transition => 0,
        }
    }

    #[must_use]
    pub const fn supports_setup_mode(self) -> bool {
        self.mode_capability() != 1
    }
}

/// Active Directors Cut runtime mode badge (`[DCCore+0xf8]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcRunMode {
    Setup,
    Action,
    Recording,
}

/// Roadside sub-mode (`[DCSettings+0x1e8]`, `0x1009f490`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcRoadsideMode {
    #[default]
    FollowCar = 0,
    Static = 1,
    StaticFlip = 2,
}

impl DcRoadsideMode {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v.rem_euclid(3) {
            1 => Self::Static,
            2 => Self::StaticFlip,
            _ => Self::FollowCar,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::FollowCar => "Follow Car",
            Self::Static => "Static",
            Self::StaticFlip => "Static+Flip",
        }
    }
}

/// AutoFOV mode (`[DCSettings+0x10]`, `0x1009c88e`, `0x1009f770`, `0x1009f9b0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcAutoFovMode {
    #[default]
    Manual = 0,
    Constant = 1,
    Hysteresis = 2,
    Pid = 3,
}

impl DcAutoFovMode {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Constant,
            2 => Self::Hysteresis,
            3 => Self::Pid,
            _ => Self::Manual,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Manual => "Manual",
            Self::Constant => "Constant",
            Self::Hysteresis => "Hysteresis",
            Self::Pid => "PID",
        }
    }
}

/// Camera shake mode (`[DCSettings+0x174]`, `0x1009e490`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcShakeMode {
    #[default]
    Perlin = 0,
    SineWave = 1,
    Combined = 2,
}

impl DcShakeMode {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v.rem_euclid(3) {
            1 => Self::SineWave,
            2 => Self::Combined,
            _ => Self::Perlin,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Perlin => "Perlin",
            Self::SineWave => "Sine Wave",
            Self::Combined => "Combined",
        }
    }
}

/// 360 View pivot mode (`[DCSettings+0x1e4]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Dc360Mode {
    #[default]
    Car = 0,
    Static = 1,
}

impl Dc360Mode {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Car => "Car",
            Self::Static => "Static",
        }
    }
}

/// Chase Cam mode (`0 = Behind`, `1 = Ahead`, `0x1009ec80`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcChaseMode {
    #[default]
    Behind = 0,
    Ahead = 1,
}

impl DcChaseMode {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Behind => "Behind",
            Self::Ahead => "Ahead",
        }
    }
}

/// Ambient WAV sound selector (`0x10086b30`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcAmbientSound {
    #[default]
    Heli1 = 0,
    Heli2 = 1,
    Crowd = 2,
}

impl DcAmbientSound {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v.rem_euclid(3) {
            1 => Self::Heli2,
            2 => Self::Crowd,
            _ => Self::Heli1,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Heli1 => "Heli 1",
            Self::Heli2 => "Heli 2",
            Self::Crowd => "Crowd",
        }
    }

    #[must_use]
    pub const fn filename(self) -> &'static str {
        match self {
            Self::Heli1 => "heli1.wav",
            Self::Heli2 => "heli2.wav",
            Self::Crowd => "crowd1.wav",
        }
    }
}

/// Recorder box-car smoothing preset (`0..=4`, `0x100844c4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcSmoothLevel {
    Off = 0,
    Soft = 1,
    #[default]
    Medium = 2,
    Hard = 3,
    VeryHard = 4,
}

impl DcSmoothLevel {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v.rem_euclid(5) {
            0 => Self::Off,
            1 => Self::Soft,
            2 => Self::Medium,
            3 => Self::Hard,
            _ => Self::VeryHard,
        }
    }

    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Soft => "Soft",
            Self::Medium => "Medium",
            Self::Hard => "Hard",
            Self::VeryHard => "Very Hard",
        }
    }
}

/// Per-camera `DCSettings` (`0x1010112c`, size `0x238`, initialized by `0x10016d50` + per-camera overrides).
#[derive(Debug, Clone, PartialEq)]
pub struct DcCameraSettings {
    // AutoFOV
    pub auto_fov_min: f32,
    pub auto_fov_max: f32,
    pub auto_fov_range: f32,
    pub auto_fov_mode: DcAutoFovMode,
    // Transition
    pub trans_active_pos: bool,
    pub trans_active_rot: bool,
    pub trans_active_fov: bool,
    pub trans_extrapolating: bool,
    pub trans_duration_s: f32,
    pub trans_dist_start: f32,
    pub trans_dist_end: f32,
    pub trans_use_distance: bool,
    pub trans_look_at_car: bool,
    // Framing (`+0x3c..+0x50`, radians & meters)
    pub framing_pitch_rad: f32,
    pub framing_roll_rad: f32,
    pub framing_yaw_rad: f32,
    pub framing_pos: Vec3,
    // 6x PID blocks (`+0x54..+0x140`)
    pub pid_rot_x: DcPidParams,
    pub pid_rot_z: DcPidParams,
    pub pid_pos_x: DcPidParams,
    pub pid_pos_y: DcPidParams,
    pub pid_pos_z: DcPidParams,
    pub pid_autofov: DcPidParams,
    pub pid_pos_enabled: bool,
    pub pid_rot_enabled: bool,
    pub pid_pos_drift: bool,
    pub pid_rot_drift: bool,
    pub pid_start_from_target: bool,
    // Shake (`+0x15c..+0x174`)
    pub shake_enabled: bool,
    pub shake_magnitude_rad: f32,
    pub shake_freq_hz: f32,
    pub shake_car_dist_thres: f32,
    pub shake_fade_out_s: f32,
    pub shake_fade_in_s: f32,
    pub shake_mode: DcShakeMode,
    // Onboard gimbal diminish (`+0x178..+0x180`)
    pub dimish_sideslip: f32,
    pub dimish_pitch: f32,
    pub dimish_roll: f32,
    // Helmet (`+0x184..+0x190`)
    pub look_ahead_time_s: f32,
    pub head_offset_lr: f32,
    pub head_offset_bf: f32,
    pub head_offset_du: f32,
    // Car model & sound (`+0x194..+0x198`)
    pub show_internals: bool,
    pub set_internals_sound: bool,
    // Recorder (`+0x1ac..+0x1c8`)
    pub smooth_rot: DcSmoothLevel,
    pub smooth_pos: DcSmoothLevel,
    pub smooth_fov: DcSmoothLevel,
    pub rec_look_at_car: bool,
    pub rec_pos_enabled: bool,
    pub rec_rot_enabled: bool,
    pub rec_use_recorded_fov: bool,
    pub rec_rotation_only: bool,
    // 360 View (`+0x1cc..+0x1e4`)
    pub cam360_duration_s: f32,
    pub cam360_height_m: f32,
    pub cam360_radius_m: f32,
    pub cam360_pivot: Vec3,
    pub cam360_mode: Dc360Mode,
    // Roadside (`+0x1e8`, `+0x1f4..+0x1fc`)
    pub roadside_mode: DcRoadsideMode,
    pub offset_car: Vec3,
    // Dynamic near clip (`+0x200`)
    pub dynamic_near_clip: bool,
    // Chase (`+0x208..+0x234`)
    pub chase_mode: DcChaseMode,
    pub chase_delay_s: f32,
    pub chase_sideslip_factor: f32,
    pub chase_angle_smooth: bool,
    pub chase_angle_smooth_rates: Vec3,
    pub chase_extra_euler_rad: Vec3,
    // Camera base defaults
    pub default_base_near: f32,
    pub default_fov_deg: Option<f32>,
}

impl DcCameraSettings {
    /// Base `DCSettings` constructor (`DirectorsCut.dll!0x10016d50`).
    #[must_use]
    pub fn base_defaults() -> Self {
        Self {
            auto_fov_min: 1.0,
            auto_fov_max: 90.0,
            auto_fov_range: 6.0,
            auto_fov_mode: DcAutoFovMode::Manual,
            trans_active_pos: false,
            trans_active_rot: false,
            trans_active_fov: false,
            trans_extrapolating: false,
            trans_duration_s: 10.0,
            trans_dist_start: 100.0,
            trans_dist_end: 200.0,
            trans_use_distance: false,
            trans_look_at_car: false,
            framing_pitch_rad: 0.0,
            framing_roll_rad: 0.0,
            framing_yaw_rad: 0.0,
            framing_pos: Vec3::ZERO,
            pid_rot_x: DcPidParams::default_motion(),
            pid_rot_z: DcPidParams::default_motion(),
            pid_pos_x: DcPidParams::default_motion(),
            pid_pos_y: DcPidParams::default_motion(),
            pid_pos_z: DcPidParams::default_motion(),
            pid_autofov: DcPidParams::default_autofov(),
            pid_pos_enabled: false,
            pid_rot_enabled: false,
            pid_pos_drift: false,
            pid_rot_drift: false,
            pid_start_from_target: true,
            shake_enabled: false,
            shake_magnitude_rad: 0.004_363_323, // ~0.25 deg
            shake_freq_hz: 4.0,
            shake_car_dist_thres: 0.0,
            shake_fade_out_s: 2.0,
            shake_fade_in_s: 0.3,
            shake_mode: DcShakeMode::Perlin,
            dimish_sideslip: 0.0,
            dimish_pitch: 0.0,
            dimish_roll: 0.0,
            look_ahead_time_s: 1.5,
            head_offset_lr: 0.0,
            head_offset_bf: 0.0,
            head_offset_du: 0.0,
            show_internals: false,
            set_internals_sound: false,
            smooth_rot: DcSmoothLevel::Medium,
            smooth_pos: DcSmoothLevel::Soft,
            smooth_fov: DcSmoothLevel::Medium,
            rec_look_at_car: false,
            rec_pos_enabled: true,
            rec_rot_enabled: true,
            rec_use_recorded_fov: true,
            rec_rotation_only: false,
            cam360_duration_s: 28.0,
            cam360_height_m: 1.0,
            cam360_radius_m: 5.0,
            cam360_pivot: Vec3::ZERO,
            cam360_mode: Dc360Mode::Car,
            roadside_mode: DcRoadsideMode::FollowCar,
            offset_car: Vec3::ZERO,
            dynamic_near_clip: false,
            chase_mode: DcChaseMode::Behind,
            chase_delay_s: 0.38,
            chase_sideslip_factor: 0.25,
            chase_angle_smooth: false,
            chase_angle_smooth_rates: Vec3::new(10.0, 10.0, 5.0),
            chase_extra_euler_rad: Vec3::ZERO,
            default_base_near: 0.5,
            default_fov_deg: None,
        }
    }

    /// Per-camera exact factory defaults (`0x100170a0`..`0x10018330`).
    #[must_use]
    pub fn for_camera(cam: DcCameraId, car_data: &DcCarCameraData) -> Self {
        let mut s = Self::base_defaults();
        match cam {
            DcCameraId::Freecam => {
                s.default_base_near = 1.0;
            }
            DcCameraId::Roadside => {
                s.auto_fov_max = 90.0;
                s.auto_fov_range = 7.5;
                s.dynamic_near_clip = true;
                s.shake_car_dist_thres = 5.0;
                s.shake_fade_out_s = 0.5;
                s.shake_fade_in_s = 0.2;
                s.roadside_mode = DcRoadsideMode::FollowCar;
                s.default_base_near = 1.0;
            }
            DcCameraId::AutoStage => {
                s.auto_fov_max = 65.0;
                s.auto_fov_range = 7.5;
                s.auto_fov_mode = DcAutoFovMode::Constant;
                s.shake_car_dist_thres = 0.0;
                s.shake_fade_out_s = 0.5;
                s.shake_fade_in_s = 0.2;
                s.roadside_mode = DcRoadsideMode::FollowCar;
                s.dynamic_near_clip = true;
                s.default_base_near = 2.0;
            }
            DcCameraId::Cam360 => {
                s.cam360_duration_s = 28.0;
                s.cam360_height_m = 1.0;
                s.cam360_radius_m = 5.0;
                s.cam360_mode = Dc360Mode::Car;
                s.default_base_near = 1.0;
                s.default_fov_deg = Some(50.0);
            }
            DcCameraId::Chase => {
                s.framing_pitch_rad = -0.069_813_17; // -4 deg
                s.framing_pos = Vec3::new(0.0, 0.0, -0.15);
                s.chase_delay_s = 0.38;
                s.chase_sideslip_factor = 0.25;
                s.dynamic_near_clip = true;
                s.chase_angle_smooth_rates = Vec3::new(10.0, 10.0, 5.0);
                s.default_base_near = 1.0;
                s.default_fov_deg = Some(35.0);
            }
            DcCameraId::Onboard => {
                s.default_base_near = 0.1;
                s.default_fov_deg = Some(40.0);
            }
            DcCameraId::Helmet => {
                s.look_ahead_time_s = 1.5;
                s.show_internals = true;
                s.set_internals_sound = true;
                s.default_base_near = 0.1;
                s.default_fov_deg = Some(car_data.cam_internal_fov_deg);
            }
            DcCameraId::Transition => {
                s.trans_active_pos = true;
                s.trans_active_rot = true;
                s.trans_active_fov = true;
                s.trans_extrapolating = false;
                s.trans_duration_s = 8.0;
                s.default_base_near = 0.5;
            }
            DcCameraId::Recorder => {
                s.auto_fov_max = 90.0;
                s.smooth_rot = DcSmoothLevel::Medium;
                s.smooth_pos = DcSmoothLevel::Soft;
                s.smooth_fov = DcSmoothLevel::Medium;
                s.rec_look_at_car = false;
                s.rec_pos_enabled = true;
                s.rec_rot_enabled = true;
                s.rec_use_recorded_fov = true;
                s.dynamic_near_clip = true;
                s.default_base_near = 2.0;
            }
        }
        s
    }
}

/// Active output camera pose produced by `DirectorsCut` in RBR RH Z-up space (`DCCamPose`, `0x101066a8`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCamPose {
    pub pos: Vec3,
    pub rot: DcMat3,
    pub euler: Vec3,
    pub fov_deg: f32,
    pub base_near: f32,
    pub effective_near: f32,
    /// Projected car screen NDC `(x, y)` in `[-1, +1]` (or outside if behind/offscreen).
    pub car_screen_ndc: [f32; 2],
    /// Car position in camera-local coordinates `(Right, Forward, Up)`.
    pub car_in_cam_local: Vec3,
    /// Compass bearing angle in degrees (`0x100556d8`: `-(car_az - cam_az)`).
    pub compass_angle_deg: f32,
    /// Relative car heading vs camera-to-car XY vector in degrees (`0x1009d230`, `[0x1010671c]`).
    pub car_rel_yaw_deg: f32,
    /// Euclidean distance from camera to car in meters.
    pub car_distance_m: f32,
}

impl Default for DcCamPose {
    fn default() -> Self {
        Self {
            pos: Vec3::new(0.0, -5.0, 2.0),
            rot: DcMat3::IDENTITY,
            euler: Vec3::ZERO,
            fov_deg: DC_DEFAULT_CHASE_FOV_DEG,
            base_near: 0.5,
            effective_near: 0.5,
            car_screen_ndc: [0.0, 0.0],
            car_in_cam_local: Vec3::ZERO,
            compass_angle_deg: 0.0,
            car_rel_yaw_deg: 0.0,
            car_distance_m: 0.0,
        }
    }
}

impl DcCamPose {
    /// Converts this RBR RH Z-up pose into `(eye, right, up, forward)` in `rbr-render` LH Y-up space.
    #[must_use]
    pub fn to_render_basis(&self) -> (Vec3, Vec3, Vec3, Vec3) {
        let eye = rbr_to_render_vec3(self.pos);
        let right = rbr_to_render_vec3(self.rot.row0()).normalize_or(Vec3::X);
        let fwd = rbr_to_render_vec3(self.rot.row1()).normalize_or(Vec3::Z);
        let up = rbr_to_render_vec3(self.rot.row2()).normalize_or(Vec3::Y);
        (eye, right, up, fwd)
    }

    pub fn sync_euler_from_rot(&mut self) {
        self.euler = self.rot.to_euler();
    }

    pub fn set_euler(&mut self, euler: Vec3) {
        self.euler = euler;
        self.rot = DcMat3::from_euler(euler);
    }

    /// Computes projected car NDC, Car Compass angle (`0x100556d8`), and relative car yaw (`0x1009d230`).
    pub fn update_car_projection(&mut self, car_pos: Vec3, car_mat: DcMat3, aspect: f32) {
        let delta = car_pos - self.pos;
        self.car_distance_m = delta.length();
        let local = self.rot.mul_vec(delta);
        self.car_in_cam_local = local;
        let half_fov_rad = (self.fov_deg.clamp(0.5, 179.0) * 0.5).to_radians();
        let tan_half = half_fov_rad.tan().max(1e-5);
        let denom_x = (tan_half * local.y).abs().max(1e-5);
        let inv_aspect = if aspect.is_finite() && aspect > 0.01 {
            1.0 / aspect
        } else {
            9.0 / 16.0
        };
        let denom_y = (denom_x * inv_aspect).max(1e-5);
        self.car_screen_ndc = [local.x / denom_x, local.z / denom_y];

        // Compass angle (`0x100556d8`): `-(atan2(to_car.y, to_car.x) - atan2(cam_fwd.y, cam_fwd.x))`
        let fwd = self.rot.row1();
        let car_az = delta.y.atan2(delta.x);
        let cam_az = fwd.y.atan2(fwd.x);
        self.compass_angle_deg = wrap_angle_pi(-(car_az - cam_az)).to_degrees();

        // Car Rel. Yaw (`0x1009d230..0x1009d295`, `[0x1010671c]`): signed angle in degrees between
        // `car_mat.row1` (`v1`) and `(car - cam).xy` (`v2`): `+acos` iff `v1.y*v2.x - v1.x*v2.y > 0`.
        let car_fwd = car_mat.row1();
        let cross_z = car_fwd.y * delta.x - car_fwd.x * delta.y;
        let dot_xy = car_fwd.x * delta.x + car_fwd.y * delta.y;
        self.car_rel_yaw_deg = cross_z.atan2(dot_xy).to_degrees();
    }
}

/// Car pose sample at any replay/live timestamp in RBR RH Z-up physics coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCarSample {
    /// World car origin in RBR RH Z-up.
    pub origin_phys: Vec3,
    /// Car physics orientation quaternion (RH Z-up, nose `-Y`).
    pub orientation_phys: Quat,
    /// Cumulative stage driveline distance in meters.
    pub stage_dist_m: f32,
}

impl DcCarSample {
    #[must_use]
    pub fn car_mat(self) -> DcMat3 {
        DcMat3::from_car_quat(self.orientation_phys)
    }

    #[must_use]
    pub fn point_center_world(self, car_data: &DcCarCameraData) -> Vec3 {
        let m = self.car_mat();
        self.origin_phys + m.transpose_mul_vec(Vec3::from(car_data.point_center))
    }

    #[must_use]
    pub fn cam_internal_world(self, car_data: &DcCarCameraData, head_offset: Vec3) -> Vec3 {
        let m = self.car_mat();
        let local = Vec3::from(car_data.cam_internal_pos) + head_offset;
        self.origin_phys + m.transpose_mul_vec(local)
    }
}

/// Per-frame context supplied by `rbr-viewer` to `DcCore::tick`.
#[derive(Debug, Clone)]
pub struct DcFrameContext {
    pub dt_s: f32,
    pub replay_time_s: f32,
    pub replay_speed: f32,
    pub replay_paused: bool,
    pub is_replay: bool,
    pub is_driving_or_replay: bool,
    pub is_btb_stage: bool,
    pub stage_id: u32,
    pub car_slot: u32,
    pub aspect: f32,
    pub window_focused: bool,
    pub car: DcCarSample,
    /// Optional car pose sampled at `replay_time_s - chase_delay` (Behind) or `+ chase_delay` (Ahead).
    pub car_chase_offset: Option<DcCarSample>,
    /// Optional car pose sampled at `replay_time_s + look_ahead_time` (Helmet).
    pub car_helmet_ahead: Option<DcCarSample>,
    /// Optional car pose sampled at `replay_time_s + 0.5 s` (AutoFOV modes 2/3).
    pub car_autofov_ahead: Option<DcCarSample>,
}

/// Per-frame continuous Freecam input state polled from keyboard, raw mouse, wheel, and gamepad.
#[derive(Debug, Clone, Copy, Default)]
pub struct DcFreecamInput {
    pub move_fwd: bool,
    pub move_back: bool,
    pub move_left: bool,
    pub move_right: bool,
    pub move_up: bool,
    pub move_down: bool,
    pub roll_key: bool,
    pub shift_held: bool,
    pub ctrl_held: bool,
    pub lmb_held: bool,
    pub rmb_held: bool,
    pub mouse_dx: f32,
    pub mouse_dy: f32,
    pub wheel_steps: f32,
    // Gamepad / XBOX inputs (`[-1, 1]` sticks, `[0, 1]` triggers)
    pub xbox_lx: f32,
    pub xbox_ly: f32,
    pub xbox_rx: f32,
    pub xbox_ry: f32,
    pub xbox_lt: f32,
    pub xbox_rt: f32,
    pub xbox_lb: bool,
    pub xbox_rb: bool,
    pub xbox_x: bool,
    pub xbox_y: bool,
    pub xbox_dpad_up: bool,
    pub xbox_dpad_down: bool,
}

// ---------------------------------------------------------------------------
// Recorder Cam + FPV Drone (`0x100845b0..0x10085d10`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
struct DcRecPosSample {
    t: f32,
    pos: Vec3,
    stage_dist: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct DcRecRotSample {
    t: f32,
    euler: Vec3,
    fov: f32,
    stage_dist: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct DcRecPlaySample {
    t: f32,
    pos: Vec3,
    euler: Vec3,
    fov: f32,
    yaw_rate: f32,
}

/// FPV Drone playback parameters (`0x101013a0..0x101013b0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcDroneParams {
    pub enabled: bool,
    pub roll_sensitivity: f32,
    pub roll_precision: f32,
    pub max_roll_angle_rad: f32,
    pub pitch_angle_rad: f32,
}

impl Default for DcDroneParams {
    fn default() -> Self {
        Self {
            enabled: false,
            roll_sensitivity: 1.6,
            roll_precision: 10.0,
            max_roll_angle_rad: FRAC_PI_4, // 45 deg
            pitch_angle_rad: 0.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct DcRecorderState {
    pos_raw: Vec<DcRecPosSample>,
    rot_raw: Vec<DcRecRotSample>,
    resampled: Vec<DcRecPlaySample>,
    smoothed: Vec<DcRecPlaySample>,
    pub is_recording: bool,
    pub is_playback_ready: bool,
    pub recorded_car_slot: u32,
    pub start_dist_m: f32,
    pub end_dist_m: f32,
    last_rec_time_s: f32,
    drone_prev_roll: f32,
}

impl DcRecorderState {
    pub fn clear(&mut self) {
        self.pos_raw.clear();
        self.rot_raw.clear();
        self.resampled.clear();
        self.smoothed.clear();
        self.is_recording = false;
        self.is_playback_ready = false;
        self.start_dist_m = 0.0;
        self.end_dist_m = 0.0;
        self.last_rec_time_s = -1.0;
        self.drone_prev_roll = 0.0;
    }

    #[must_use]
    pub fn has_recording(&self) -> bool {
        self.is_playback_ready && !self.smoothed.is_empty()
    }

    pub fn start_recording(&mut self, car_slot: u32, rotation_only: bool) {
        let slot_mismatch = self.recorded_car_slot != car_slot;
        self.is_recording = true;
        self.last_rec_time_s = -1.0;
        // Exact `DirectorsCut.dll!0x1001c310..0x1001c378` (`REG-A4-1`): on `car_slot` mismatch,
        // discard prior position/playback buffers and never reuse prior slot's path.
        if slot_mismatch || !(rotation_only && !self.pos_raw.is_empty()) {
            self.pos_raw.clear();
            self.smoothed.clear();
            self.is_playback_ready = false;
            self.start_dist_m = 0.0;
            self.end_dist_m = 0.0;
        }
        self.recorded_car_slot = car_slot;
        self.rot_raw.clear();
    }

    /// Captures one 20 Hz sample (`0x10019e30` / `0x100845b0`); returns `true` if cap `12,000` reached.
    pub fn capture_sample(
        &mut self,
        replay_time_s: f32,
        stage_dist_m: f32,
        pose: &DcCamPose,
        rotation_only: bool,
    ) -> bool {
        if !self.is_recording {
            return false;
        }
        let should_push = self.last_rec_time_s < 0.0
            || (replay_time_s == 0.0 && self.rot_raw.is_empty())
            || (replay_time_s - self.last_rec_time_s) >= DC_RECORDER_STEP_S - 1e-5;
        if !should_push {
            return false;
        }
        self.last_rec_time_s = replay_time_s;
        if !(rotation_only && !self.pos_raw.is_empty()) {
            if self.pos_raw.is_empty() {
                self.start_dist_m = stage_dist_m;
            }
            self.end_dist_m = stage_dist_m;
            self.pos_raw.push(DcRecPosSample {
                t: replay_time_s,
                pos: pose.pos,
                stage_dist: stage_dist_m,
            });
        }
        self.rot_raw.push(DcRecRotSample {
            t: replay_time_s,
            euler: pose.rot.to_euler(),
            fov: pose.fov_deg,
            stage_dist: stage_dist_m,
        });
        self.rot_raw.len() >= DC_RECORDER_MAX_SAMPLES
    }

    /// Stops recording, resamples onto 20 Hz grid (`0x10084d90`), and runs box-car smoothing (`0x10085070`).
    pub fn stop_and_finalize(&mut self, settings: &DcCameraSettings) {
        self.is_recording = false;
        if self.pos_raw.is_empty() || self.rot_raw.is_empty() {
            self.is_playback_ready = false;
            return;
        }
        self.pos_raw.sort_by(|a, b| a.t.total_cmp(&b.t));
        self.rot_raw.sort_by(|a, b| a.t.total_cmp(&b.t));
        self.start_dist_m = self.pos_raw.first().map_or(0.0, |s| s.stage_dist);
        self.end_dist_m = self.pos_raw.last().map_or(0.0, |s| s.stage_dist);
        self.resample_20hz();
        self.apply_smoothing(settings);
        self.is_playback_ready = !self.smoothed.is_empty();
    }

    fn resample_20hz(&mut self) {
        self.resampled.clear();
        let t_min = self.pos_raw[0].t.max(self.rot_raw[0].t);
        let t_max = self
            .pos_raw
            .last()
            .unwrap()
            .t
            .min(self.rot_raw.last().unwrap().t);
        if t_max < t_min {
            let p0 = self.pos_raw[0];
            let r0 = self.rot_raw[0];
            self.resampled.push(DcRecPlaySample {
                t: p0.t,
                pos: p0.pos,
                euler: r0.euler,
                fov: r0.fov,
                yaw_rate: 0.0,
            });
            return;
        }
        let steps = (((t_max - t_min) / DC_RECORDER_STEP_S).floor() as usize)
            .min(DC_RECORDER_MAX_SAMPLES - 1);
        for i in 0..=steps {
            let t = t_min + i as f32 * DC_RECORDER_STEP_S;
            let pos = sample_pos_linear(&self.pos_raw, t);
            let (euler, fov) = sample_rot_linear(&self.rot_raw, t);
            self.resampled.push(DcRecPlaySample {
                t,
                pos,
                euler,
                fov,
                yaw_rate: 0.0,
            });
        }
    }

    /// Re-runs centered odd-width box-car smoothing (`0x10085070`) and computes yaw rate for FPV Drone.
    pub fn apply_smoothing(&mut self, settings: &DcCameraSettings) {
        if self.resampled.is_empty() {
            self.smoothed.clear();
            return;
        }
        let win_for = |lvl: DcSmoothLevel| -> usize {
            let dur = DC_RECORDER_SMOOTH_DURATIONS_S[lvl.index()];
            if dur <= 0.0 {
                1
            } else {
                ((dur / DC_RECORDER_STEP_S) as usize) | 1
            }
        };
        let w_pos = win_for(settings.smooth_pos);
        let w_rot = win_for(settings.smooth_rot);
        // Faithful 1:1 retail quirk (`STAGE-B-S6-17`, `0x1008514c`): `0x10085070` reuses
        // `smoothingRotation` (`+0x1ac`) in `ecx` instead of loading `smoothingFov` (`+0x1b4`).
        let w_fov = w_rot;

        let n = self.resampled.len();
        self.smoothed.clear();
        self.smoothed.reserve(n);

        for i in 0..n {
            // Position box-car
            let hp = w_pos / 2;
            let p_lo = i.saturating_sub(hp);
            let p_hi = (i + hp + 1).min(n);
            let mut pos_sum = Vec3::ZERO;
            for s in &self.resampled[p_lo..p_hi] {
                pos_sum += s.pos;
            }
            let pos = pos_sum / (p_hi - p_lo) as f32;

            // Rotation box-car (shortest-arc unwrap around center sample)
            let hr = w_rot / 2;
            let r_lo = i.saturating_sub(hr);
            let r_hi = (i + hr + 1).min(n);
            let center_yaw = self.resampled[i].euler.z;
            let mut pitch_sum = 0.0f32;
            let mut roll_sum = 0.0f32;
            let mut yaw_off_sum = 0.0f32;
            for s in &self.resampled[r_lo..r_hi] {
                pitch_sum += s.euler.x;
                roll_sum += s.euler.y;
                yaw_off_sum += wrap_angle_pi(s.euler.z - center_yaw);
            }
            let r_cnt = (r_hi - r_lo) as f32;
            let euler = Vec3::new(
                pitch_sum / r_cnt,
                roll_sum / r_cnt,
                wrap_angle_pi(center_yaw + yaw_off_sum / r_cnt),
            );

            // FOV box-car
            let hf = w_fov / 2;
            let f_lo = i.saturating_sub(hf);
            let f_hi = (i + hf + 1).min(n);
            let fov_sum: f32 = self.resampled[f_lo..f_hi].iter().map(|s| s.fov).sum();
            let fov = fov_sum / (f_hi - f_lo) as f32;

            self.smoothed.push(DcRecPlaySample {
                t: self.resampled[i].t,
                pos,
                euler,
                fov,
                yaw_rate: 0.0,
            });
        }

        // Compute smoothed yaw rate `(prev_yaw - cur_yaw) / dt` (`0x10085070`) for FPV Drone.
        for i in 1..n {
            let dy = wrap_angle_pi(self.smoothed[i - 1].euler.z - self.smoothed[i].euler.z);
            self.smoothed[i].yaw_rate = dy / DC_RECORDER_STEP_S;
        }
        if n > 1 {
            self.smoothed[0].yaw_rate = self.smoothed[1].yaw_rate;
        }
    }

    /// Evaluates playback sample at `t_s` (`0x10084810`) and optionally applies FPV Drone roll/pitch.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_playback(
        &mut self,
        t_s: f32,
        dt_s: f32,
        car_slot: u32,
        car_pos: Vec3,
        settings: &DcCameraSettings,
        drone: &DcDroneParams,
        pose: &mut DcCamPose,
    ) -> bool {
        if !self.is_playback_ready || self.smoothed.is_empty() || self.recorded_car_slot != car_slot
        {
            return false;
        }
        let s = sample_play_linear(&self.smoothed, t_s);
        if settings.rec_pos_enabled {
            pose.pos = s.pos;
        }
        let mut euler = if settings.rec_look_at_car {
            dc_vec_to_euler(pose.pos, car_pos)
        } else if settings.rec_rot_enabled {
            s.euler
        } else {
            pose.rot.to_euler()
        };
        if drone.enabled {
            let max_r = drone.max_roll_angle_rad.abs();
            let roll_target = (s.yaw_rate * drone.roll_sensitivity).clamp(-max_r, max_r);
            // Retail `DirectorsCut.dll!0x10084b2e..0x10084b4b` (`A4-O1-8`): unclamped `dt_s * roll_precision`.
            let roll = if dt_s > 0.0 && dt_s <= 0.4 {
                let step = dt_s * drone.roll_precision;
                self.drone_prev_roll + (roll_target - self.drone_prev_roll) * step
            } else {
                roll_target
            };
            self.drone_prev_roll = roll;
            euler.y = roll;
            euler.x -= drone.pitch_angle_rad;
        }
        pose.set_euler(euler);
        if settings.rec_use_recorded_fov {
            pose.fov_deg = s.fov.clamp(0.5, 180.0);
        }
        true
    }

    /// Evaluates smoothed recorded position only (`DirectorsCut.dll!0x10019dd0..0x10019e27` ->
    /// `0x10084810` -> `0x100847d0`, `A4-O1-4`, `REG-A4-1`): used ONLY during active
    /// `is_recording && rec_rotation_only`, writing `pose.pos` unconditionally whenever `apply_rot == 0`.
    pub fn evaluate_playback_pos_only(
        &self,
        t_s: f32,
        car_slot: u32,
        pose: &mut DcCamPose,
    ) -> bool {
        if !self.is_playback_ready || self.smoothed.is_empty() || self.recorded_car_slot != car_slot
        {
            return false;
        }
        let s = sample_play_linear(&self.smoothed, t_s);
        pose.pos = s.pos;
        true
    }

    /// Evaluates position-only from recorded flight path during `recordRotationOnly` re-recording.
    #[must_use]
    pub fn sample_recorded_pos(&self, t_s: f32) -> Option<Vec3> {
        if self.pos_raw.is_empty() {
            return None;
        }
        Some(sample_pos_linear(&self.pos_raw, t_s))
    }
}

fn sample_pos_linear(samples: &[DcRecPosSample], t: f32) -> Vec3 {
    if samples.is_empty() {
        return Vec3::ZERO;
    }
    if samples.len() == 1 || t <= samples[0].t {
        return samples[0].pos;
    }
    let last = samples.len() - 1;
    if t >= samples[last].t {
        return samples[last].pos;
    }
    let idx = samples.partition_point(|s| s.t < t).saturating_sub(1);
    let a = samples[idx];
    let b = samples[(idx + 1).min(last)];
    let span = (b.t - a.t).max(1e-6);
    let u = ((t - a.t) / span).clamp(0.0, 1.0);
    a.pos.lerp(b.pos, u)
}

fn sample_rot_linear(samples: &[DcRecRotSample], t: f32) -> (Vec3, f32) {
    if samples.is_empty() {
        return (Vec3::ZERO, 60.0);
    }
    if samples.len() == 1 || t <= samples[0].t {
        return (samples[0].euler, samples[0].fov);
    }
    let last = samples.len() - 1;
    if t >= samples[last].t {
        return (samples[last].euler, samples[last].fov);
    }
    let idx = samples.partition_point(|s| s.t < t).saturating_sub(1);
    let a = samples[idx];
    let b = samples[(idx + 1).min(last)];
    let span = (b.t - a.t).max(1e-6);
    let u = ((t - a.t) / span).clamp(0.0, 1.0);
    (
        dc_euler_lerp_shortest_yaw(a.euler, b.euler, u),
        a.fov + (b.fov - a.fov) * u,
    )
}

fn sample_play_linear(samples: &[DcRecPlaySample], t: f32) -> DcRecPlaySample {
    if samples.is_empty() {
        return DcRecPlaySample {
            t,
            pos: Vec3::ZERO,
            euler: Vec3::ZERO,
            fov: 60.0,
            yaw_rate: 0.0,
        };
    }
    if samples.len() == 1 || t <= samples[0].t {
        return samples[0];
    }
    let last = samples.len() - 1;
    if t >= samples[last].t {
        return samples[last];
    }
    let t0 = samples[0].t;
    let fidx = ((t - t0) / DC_RECORDER_STEP_S).max(0.0);
    let idx = (fidx.floor() as usize).min(last - 1);
    let u = (fidx - idx as f32).clamp(0.0, 1.0);
    let a = samples[idx];
    let b = samples[idx + 1];
    DcRecPlaySample {
        t,
        pos: a.pos.lerp(b.pos, u),
        euler: dc_euler_lerp_shortest_yaw(a.euler, b.euler, u),
        fov: a.fov + (b.fov - a.fov) * u,
        yaw_rate: a.yaw_rate + (b.yaw_rate - a.yaw_rate) * u,
    }
}

// ---------------------------------------------------------------------------
// Auto Stage Camera Placement (`0x10085eb0`, `0x10086030`, `0x100863c0`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcAutoStageCamPoint {
    pub pos: Vec3,
    pub dist_m: f32,
}

#[derive(Debug, Clone)]
pub struct DcAutoStageState {
    pub camera_interval_m: f32,
    pub side_offset_m: f32,
    pub cameras: Vec<DcAutoStageCamPoint>,
    pub active_idx: Option<usize>,
    rng_state: u64,
    phase_jitter_m: f32,
}

impl Default for DcAutoStageState {
    fn default() -> Self {
        Self {
            camera_interval_m: 150.0,
            side_offset_m: 3.5,
            cameras: Vec::new(),
            active_idx: None,
            rng_state: 0x5EED_DC01_1000_2024,
            phase_jitter_m: 0.0,
        }
    }
}

impl DcAutoStageState {
    fn next_f32(&mut self) -> f32 {
        // SplitMix64 deterministic PRNG (zero external deps)
        self.rng_state = self.rng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.rng_state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 40) as u32) as f32 / ((1u32 << 24) as f32)
    }

    fn uniform(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.next_f32()
    }

    /// Generates auto stage camera placements along `driveline` (`0x10086030` + `0x10085eb0`).
    pub fn generate(&mut self, driveline: &DrivelineTrack, car_start_dist_m: f32) {
        self.cameras.clear();
        self.active_idx = None;
        let pts = driveline.samples();
        if pts.len() < 2 {
            return;
        }
        let interval = self.camera_interval_m.clamp(10.0, 2000.0);
        let side_off = self.side_offset_m.clamp(0.0, 5.0);

        // Retail `0x10086120..0x1008615e`: reflect `phase_jitter_m` symmetrically around `±(interval * 0.5)`.
        let jitter = self.uniform(30.0, 60.0);
        self.phase_jitter_m += jitter;
        let half = interval * 0.5;
        if self.phase_jitter_m > half {
            self.phase_jitter_m = half - (self.phase_jitter_m - half);
        } else if self.phase_jitter_m < -half {
            self.phase_jitter_m = -half - (self.phase_jitter_m + half);
        }

        // Retail `0x10086174..0x100862ce`: discrete `±20.0` initial offset (forced `+1.0` if
        // `pts[1].distance_m > car_start_dist_m - 20.0`), cam 0 placed WITHOUT `phase_jitter_m`,
        // then `phase_jitter_m` added only after cam 0.
        let sign = if pts[1].distance_m > car_start_dist_m - 20.0 || self.next_f32() >= 0.5 {
            1.0
        } else {
            -1.0
        };
        let mut next_target_dist = (car_start_dist_m + sign * 20.0).max(0.0);

        for i in 1..pts.len() {
            let p_prev = pts[i - 1];
            let p_cur = pts[i];
            if p_cur.distance_m + 1e-3 < next_target_dist {
                continue;
            }
            let d = p_cur.position - p_prev.position;
            let len = d.x.hypot(d.y);
            let (nx, ny) = if len > 1e-4 {
                (d.y / len, -d.x / len)
            } else {
                (1.0, 0.0)
            };
            let side = if self.next_f32() < 0.5 { -1.0 } else { 1.0 };
            let rx = self.uniform(-1.0, 1.0);
            let ry = self.uniform(-1.0, 1.0);
            let rz = self.uniform(-0.5, 0.5);
            let cam_pos = Vec3::new(
                p_cur.position.x + side * side_off * nx + rx,
                p_cur.position.y + side * side_off * ny + ry,
                p_cur.position.z + 1.8 + rz,
            );
            let is_first = self.cameras.is_empty();
            self.cameras.push(DcAutoStageCamPoint {
                pos: cam_pos,
                dist_m: p_cur.distance_m,
            });
            next_target_dist = if is_first {
                p_cur.distance_m + interval + self.phase_jitter_m
            } else {
                p_cur.distance_m + interval
            };
        }
    }

    /// Selects active auto-stage camera (`0x100863c0`); returns `(pos, switched)` on camera cut.
    pub fn select_active(&mut self, car_dist_m: f32) -> Option<(Vec3, bool)> {
        if self.cameras.is_empty() {
            return None;
        }
        let mut best_idx = 0usize;
        let mut best_d = f32::INFINITY;
        for (i, c) in self.cameras.iter().enumerate() {
            let d = (car_dist_m - c.dist_m).abs();
            if d < best_d {
                best_d = d;
                best_idx = i;
            }
        }
        let interval = self.camera_interval_m.clamp(10.0, 2000.0);
        if best_idx + 1 < self.cameras.len()
            && car_dist_m + interval * 0.5 >= self.cameras[best_idx + 1].dist_m
        {
            best_idx += 1;
        }
        let switched = self.active_idx != Some(best_idx);
        self.active_idx = Some(best_idx);
        Some((self.cameras[best_idx].pos, switched))
    }
}

// ---------------------------------------------------------------------------
// Freecam Dynamics State (`0x10028d70..0x1002b100`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct DcFlyAxis {
    vel: f32,
    was_idle: bool,
    dir_pos: bool,
}

impl Default for DcFlyAxis {
    fn default() -> Self {
        // Exact `DirectorsCut.dll` `.data` `0x101010a5..0x101010a7 = [1,1,1]` (`dir_pos = true`)
        // and `.bss` `0x10107685..0x10107687 = [0,0,0]` (`was_idle = false`, `REG-A4-2`).
        Self {
            vel: 0.0,
            was_idle: false,
            dir_pos: true,
        }
    }
}

impl DcFlyAxis {
    fn reset(&mut self) {
        self.vel = 0.0;
        self.was_idle = false;
        self.dir_pos = true;
    }

    /// Flying-mode integrator with retail idle-latch + direction flag (`DirectorsCut.dll!0x10028d70..0x10028e35`, `A4-O1-1`):
    /// braking from positive velocity holds at `0.0` until both keys are released for at least one
    /// idle tick (`was_idle`), after which pressing `neg` flips `dir_pos = false` (`[-max_v, 0]`).
    fn step_flying(&mut self, pos: bool, neg: bool, accel: f32, max_v: f32, dt: f32) -> f32 {
        if self.was_idle && neg && self.vel == 0.0 {
            self.dir_pos = false;
        }
        if self.was_idle && pos && self.vel == 0.0 {
            self.dir_pos = true;
        }
        self.was_idle = !pos && !neg && self.vel == 0.0;
        let dir = (i32::from(pos) - i32::from(neg)) as f32;
        self.vel += dir * accel * (dt / (1.0 / 60.0));
        self.vel = if self.dir_pos {
            self.vel.clamp(0.0, max_v)
        } else {
            self.vel.clamp(-max_v, 0.0)
        };
        self.vel
    }
}

#[derive(Debug, Clone)]
struct DcFreecamState {
    esdf_speed: f32,
    fly_fb: DcFlyAxis,
    fly_lr: DcFlyAxis,
    fly_ud: DcFlyAxis,
    /// XBOX trigger integrator velocity (`[esi+0x14]`), idle latch (`[0x10107688]`),
    /// and direction flag (`[0x101010a8]`, default `true` = forward `[0, 100]`).
    xbox_trig_vel: f32,
    xbox_trig_was_idle: bool,
    xbox_trig_dir_pos: bool,
    xbox_yaw_rate: f32,
    xbox_pitch_rate: f32,
    xbox_hold_time: f32,
    mouse_target_euler: Option<Vec3>,
    mouse_cur_euler: Vec3,
    mouse_pan_vel: Vec3,
    fov_target_deg: Option<f32>,
    saved_last_pose: Option<DcCamPose>,
}

impl Default for DcFreecamState {
    fn default() -> Self {
        Self {
            esdf_speed: 20.0,
            fly_fb: DcFlyAxis::default(),
            fly_lr: DcFlyAxis::default(),
            fly_ud: DcFlyAxis::default(),
            xbox_trig_vel: 0.0,
            // Exact `DirectorsCut.dll!0x1002ae93..0x1002af5d` (`.bss` `0x10107688 = 0x00`, `A4-O2-1`).
            xbox_trig_was_idle: false,
            xbox_trig_dir_pos: true,
            xbox_yaw_rate: 0.0,
            xbox_pitch_rate: 0.0,
            xbox_hold_time: 0.0,
            mouse_target_euler: None,
            mouse_cur_euler: Vec3::ZERO,
            mouse_pan_vel: Vec3::ZERO,
            fov_target_deg: None,
            saved_last_pose: None,
        }
    }
}

impl DcFreecamState {
    fn reset_velocities(&mut self) {
        self.fly_fb.reset();
        self.fly_lr.reset();
        self.fly_ud.reset();
        self.xbox_trig_vel = 0.0;
        self.xbox_trig_was_idle = false;
        self.xbox_trig_dir_pos = true;
        self.xbox_yaw_rate = 0.0;
        self.xbox_pitch_rate = 0.0;
        self.xbox_hold_time = 0.0;
        self.mouse_target_euler = None;
        self.mouse_pan_vel = Vec3::ZERO;
        self.fov_target_deg = None;
    }
}

// ---------------------------------------------------------------------------
// Per-Camera Persistent Runtime Data (Onboard mount, Transition views, Shake, AutoFOV, Chase)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct DcEffectRuntime {
    // AutoFOV
    autofov_dist_filt: f32,
    autofov_hyst_target_fov: f32,
    autofov_hyst_elapsed: f32,
    autofov_hyst_active: bool,
    autofov_pid: DcPidState,
    // Shake
    perlin: DcPerlin1D,
    shake_time_s: f32,
    shake_perlin_phase: [f32; 3],
    shake_in_range: bool,
    shake_t_enter: f32,
    shake_t_exit: f32,
    // 360 View
    cam360_start_angle: f32,
    cam360_t0: f32,
    cam360_last_duration: f32,
    cam360_initialized: bool,
    cam360_pos_perlin_phase: [f32; 3],
    cam360_rot_perlin_phase: [f32; 2],
    pid_pos_x: DcPidState,
    pid_pos_y: DcPidState,
    pid_pos_z: DcPidState,
    pid_rot_x: DcPidState,
    pid_rot_z: DcPidState,
    // Chase
    chase_prev_delayed_pos: Option<Vec3>,
    chase_slip_filtered: f32,
    chase_blend_alpha: f32,
    chase_smooth_euler: Option<Vec3>,
    // Helmet
    helmet_look_blend: f32,
    helmet_yaw_deg: f32,
    helmet_pitch_deg: f32,
    helmet_ee_1090_blend: f32,
    // Transition
    trans_start_pose: Option<DcCamPose>,
    trans_end_pose: Option<DcCamPose>,
    trans_t0: f32,
    trans_started: bool,
    // Onboard local mount
    onboard_local_pos: Vec3,
    onboard_local_mat: DcMat3,
    onboard_initialized: bool,
    // Roadside remembered pose
    roadside_setup_pose: DcCamPose,
    roadside_initialized: bool,
    // Car velocity/sideslip
    prev_car_pos: Option<Vec3>,
    car_world_vel: Vec3,
    car_local_vel: Vec3,
    car_sideslip_rad: f32,
    car_planar_speed: f32,
}

impl Default for DcEffectRuntime {
    fn default() -> Self {
        Self {
            autofov_dist_filt: 15.0,
            autofov_hyst_target_fov: 45.0,
            autofov_hyst_elapsed: 0.0,
            autofov_hyst_active: false,
            autofov_pid: DcPidState::default(),
            perlin: DcPerlin1D::default(),
            shake_time_s: 0.0,
            shake_perlin_phase: [0.0, 50.0, 100.0],
            shake_in_range: true,
            shake_t_enter: 0.0,
            shake_t_exit: -100.0,
            cam360_start_angle: 0.0,
            cam360_t0: 0.0,
            cam360_last_duration: 28.0,
            cam360_initialized: false,
            cam360_pos_perlin_phase: [0.0, 50.0, 100.0],
            cam360_rot_perlin_phase: [25.0, 75.0],
            pid_pos_x: DcPidState::default(),
            pid_pos_y: DcPidState::default(),
            pid_pos_z: DcPidState::default(),
            pid_rot_x: DcPidState::default(),
            pid_rot_z: DcPidState::default(),
            chase_prev_delayed_pos: None,
            chase_slip_filtered: 0.0,
            chase_blend_alpha: 0.0,
            chase_smooth_euler: None,
            helmet_look_blend: 0.0,
            helmet_yaw_deg: 0.0,
            helmet_pitch_deg: 0.0,
            helmet_ee_1090_blend: 0.0,
            trans_start_pose: None,
            trans_end_pose: None,
            trans_t0: 0.0,
            trans_started: false,
            onboard_local_pos: Vec3::new(2.0, 3.0, 0.5),
            onboard_local_mat: DcMat3::IDENTITY,
            onboard_initialized: false,
            roadside_setup_pose: DcCamPose::default(),
            roadside_initialized: false,
            prev_car_pos: None,
            car_world_vel: Vec3::ZERO,
            car_local_vel: Vec3::ZERO,
            car_sideslip_rad: 0.0,
            car_planar_speed: 0.0,
        }
    }
}

impl DcEffectRuntime {
    fn reset_on_camera_cut(&mut self, current_fov: f32) {
        self.autofov_dist_filt = 15.0;
        self.autofov_hyst_active = false;
        self.autofov_hyst_target_fov = current_fov;
        self.autofov_hyst_elapsed = 0.0;
        self.autofov_pid.reset(current_fov);
        self.cam360_initialized = false;
        self.pid_pos_x.initialized = false;
        self.pid_pos_y.initialized = false;
        self.pid_pos_z.initialized = false;
        self.pid_rot_x.initialized = false;
        self.pid_rot_z.initialized = false;
        self.chase_prev_delayed_pos = None;
        self.chase_smooth_euler = None;
        self.trans_started = false;
    }
}

/// Toast notification active in `DCNotifier` (`0x100554d0`, `0x10093f00`).
#[derive(Debug, Clone, PartialEq)]
pub struct DcToast {
    pub message: String,
    pub duration_s: f32,
    pub elapsed_s: f32,
}

impl DcToast {
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.duration_s == f32::MAX || self.elapsed_s < self.duration_s
    }
}

/// Active Debug Data readout snapshot (`0x100793b0`, toggled by `Ctrl+H`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DcDebugTelemetry {
    pub cam_pos: Vec3,
    pub cam_near: f32,
    pub cam_near_raw: f32,
    pub cam_fov: f32,
    pub car_rel_yaw_deg: f32,
    pub on_screen_ndc: [f32; 2],
    pub chase_blend: f32,
    pub helmet_yaw_deg: f32,
    pub helmet_pitch_deg: f32,
    pub helmet_blend: f32,
    pub main_loop_id: u32,
    pub replay_loop_id: u32,
}

/// Complete 1:1 `DirectorsCut.dll` runtime engine (`DCCore`, `0x10106418`).
#[derive(Debug, Clone)]
pub struct DcCore {
    pub paths: DcPaths,
    pub config: DcConfig,
    pub hotkeys: DcHotkeys,
    pub language: DcLanguage,
    pub saved_views: DcSavedViews,
    pub car_data: DcCarCameraData,

    pub active: bool,
    pub active_cam: DcCameraId,
    pub is_action_mode: bool,
    pub pose: DcCamPose,
    pub per_cam_settings: [DcCameraSettings; 9],
    pub selected_view_slot: usize,
    pub move_ahead_distance_m: f32,
    pub drone: DcDroneParams,
    pub recorder: DcRecorderState,
    pub last_car_slot: u32,
    pub auto_stage: DcAutoStageState,

    // Overlay & UI visibility flags
    pub show_main_menu: bool,
    pub show_help: bool,
    pub show_hotkeys: bool,
    pub show_compass: bool,
    pub show_debug_data: bool,
    pub fov_near_hud_timer_s: f32,
    pub toast: Option<DcToast>,

    // Ambient sound (`0x10086b30`)
    pub ambient_sound: DcAmbientSound,
    pub ambient_sound_playing: bool,

    // FrontEnd RIP Richard memorial showcase (`0x10025500`, `0x10027cb0`)
    pub memorial_active: bool,
    pub memorial_scene_idx: usize,

    // Debug counters
    main_loop_id: u32,
    replay_loop_id: u32,
    last_stage_id: Option<u32>,
    freecam: DcFreecamState,
    fx: DcEffectRuntime,
}

impl DcCore {
    /// Initializes `DcCore` loading `config.dc.ini`, `hotkeys.dc.toml`, `eng.toml`, and `data/cache/views`.
    #[must_use]
    pub fn new(paths: DcPaths) -> Self {
        let config = DcConfig::load_or_default(&paths);
        let hotkeys = DcHotkeys::load_or_default(&paths);
        let language = DcLanguage::load_or_empty(&paths);
        let saved_views = DcSavedViews::load_or_default(&paths);
        let car_data = DcCarCameraData::default();
        let per_cam_settings =
            std::array::from_fn(|i| DcCameraSettings::for_camera(DcCameraId::from_index(i), &car_data));
        let mut core = Self {
            paths,
            config,
            hotkeys,
            language,
            saved_views,
            car_data,
            active: false,
            active_cam: DcCameraId::Freecam,
            is_action_mode: false,
            pose: DcCamPose::default(),
            per_cam_settings,
            selected_view_slot: 0,
            move_ahead_distance_m: 100.0, // `0x101010c4` = 100.0 m
            drone: DcDroneParams::default(),
            recorder: DcRecorderState::default(),
            last_car_slot: 0,
            auto_stage: DcAutoStageState::default(),
            show_main_menu: false,
            show_help: false,
            show_hotkeys: false,
            show_compass: false,
            show_debug_data: false,
            fov_near_hud_timer_s: 0.0,
            toast: None,
            ambient_sound: DcAmbientSound::Heli1,
            ambient_sound_playing: false,
            memorial_active: false,
            memorial_scene_idx: 0,
            main_loop_id: 0,
            replay_loop_id: 0,
            last_stage_id: None,
            freecam: DcFreecamState::default(),
            fx: DcEffectRuntime::default(),
        };
        core.pose.fov_deg = core.config.default_chase_cam_fov;
        core
    }

    /// Updates car camera anchors & Helmet default FOV when loading a new car (`0x1001dbb0`).
    pub fn set_car_data(&mut self, car_data: DcCarCameraData) {
        self.car_data = car_data;
        self.per_cam_settings[DcCameraId::Helmet.index()].default_fov_deg =
            Some(car_data.cam_internal_fov_deg);
    }

    /// Resets stage-scoped caches (`AutoStage`, `Recorder`, `Roadside`) when entering a new stage (`0x1001c33a`).
    pub fn on_stage_change(&mut self, stage_id: u32, driveline: Option<&DrivelineTrack>, car_dist: f32) {
        if self.last_stage_id != Some(stage_id) {
            self.last_stage_id = Some(stage_id);
            self.recorder.clear();
            self.fx.roadside_initialized = false;
            self.fx.onboard_initialized = false;
            self.fx.trans_start_pose = None;
            self.fx.trans_end_pose = None;
            if let Some(dl) = driveline {
                self.auto_stage.generate(dl, car_dist);
            } else {
                self.auto_stage.cameras.clear();
            }
        }
    }

    /// Ensures Auto Stage cameras exist for the current stage driveline.
    pub fn ensure_auto_stage_generated(&mut self, driveline: &DrivelineTrack, car_dist: f32) {
        if self.auto_stage.cameras.is_empty() && driveline.len() >= 2 {
            self.auto_stage.generate(driveline, car_dist);
        }
    }

    /// Handles entering Replay mode (`0x10023ed0`): displays the `7.0s` startup hint toast.
    pub fn on_enter_replay(&mut self) {
        if !self.config.is_enabled {
            return;
        }
        let next_key = self.hotkeys.display(rbr_formats::directorscut::DcHotkeyAction::ChangeCamNext);
        self.push_toast(
            format!("To enable DC, press {next_key}\nTo deactivate, press the hotkey for changing RBR Cameras."),
            7.0,
        );
    }

    #[must_use]
    pub fn settings(&self) -> &DcCameraSettings {
        &self.per_cam_settings[self.active_cam.index()]
    }

    #[must_use]
    pub fn settings_mut(&mut self) -> &mut DcCameraSettings {
        &mut self.per_cam_settings[self.active_cam.index()]
    }

    #[must_use]
    pub fn run_mode(&self) -> DcRunMode {
        if self.active_cam == DcCameraId::Recorder && self.recorder.is_recording {
            DcRunMode::Recording
        } else if self.is_action_mode || !self.active_cam.supports_setup_mode() {
            DcRunMode::Action
        } else {
            DcRunMode::Setup
        }
    }

    /// Retail mode badge visibility (`0x10024898..0x100248d2`): visible whenever Main Menu is open
    /// or camera is in Setup/Recording mode (hidden in clean Action mode with menu closed).
    #[must_use]
    pub fn mode_badge_visible(&self) -> bool {
        self.active && (self.show_main_menu || self.run_mode() != DcRunMode::Action)
    }

    #[must_use]
    pub fn show_internals(&self) -> bool {
        self.active && self.settings().show_internals
    }

    #[must_use]
    pub fn set_internals_sound(&self) -> bool {
        self.active && self.settings().set_internals_sound
    }

    /// Returns desired ambient WAV filename when active & unpaused (`0x10086ec0`).
    #[must_use]
    pub fn active_ambient_wav(&self, paused: bool) -> Option<&'static str> {
        if self.active && self.ambient_sound_playing && !paused {
            Some(self.ambient_sound.filename())
        } else {
            None
        }
    }

    #[must_use]
    pub fn esdf_speed(&self) -> f32 {
        self.freecam.esdf_speed
    }

    pub fn set_esdf_speed(&mut self, speed: f32) {
        self.freecam.esdf_speed = speed.clamp(0.2, 300.0);
    }

    pub fn push_toast(&mut self, msg: impl Into<String>, duration_s: f32) {
        self.toast = Some(DcToast {
            message: msg.into(),
            duration_s,
            elapsed_s: 0.0,
        });
    }

    pub fn trigger_fov_near_hud(&mut self) {
        self.fov_near_hud_timer_s = DC_FOV_NEAR_HUD_DURATION_S;
    }

    /// Deactivates Directors Cut (`0x1001a810`), hiding overlays and stopping ambient WAVs.
    pub fn deactivate(&mut self) {
        if self.active && self.active_cam == DcCameraId::Freecam && self.config.freecam_remember_last_position {
            self.freecam.saved_last_pose = Some(self.pose);
        }
        if self.active && self.active_cam == DcCameraId::Roadside && self.config.roadside_remember_last_position {
            self.fx.roadside_setup_pose = self.pose;
            self.fx.roadside_initialized = true;
        }
        self.active = false;
        self.show_main_menu = false;
        self.show_help = false;
        self.show_hotkeys = false;
        self.show_compass = false;
        self.ambient_sound_playing = false;
        // Exact `DirectorsCut.dll!0x1001a965..0x1001a971 -> 0x10084720` (`A4-O2-2`): finalize any
        // active recording before leaving DC instead of silently discarding raw path samples.
        if self.recorder.is_recording {
            let rec_settings = self.per_cam_settings[DcCameraId::Recorder.index()].clone();
            self.recorder.stop_and_finalize(&rec_settings);
        }
        self.freecam.reset_velocities();
    }

    /// Activates camera `cam` (`0x1001b3f0`), seeding pose/FOV/near and mode toast cleanly.
    pub fn activate_camera(
        &mut self,
        cam: DcCameraId,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        is_replay: bool,
    ) {
        // Save outgoing pose for Freecam / Roadside if configured.
        if self.active {
            if self.active_cam == DcCameraId::Freecam && self.config.freecam_remember_last_position {
                self.freecam.saved_last_pose = Some(self.pose);
            } else if self.active_cam == DcCameraId::Roadside
                && self.config.roadside_remember_last_position
            {
                self.fx.roadside_setup_pose = self.pose;
                self.fx.roadside_initialized = true;
            }
        }
        self.ambient_sound_playing = false;
        // Exact `DirectorsCut.dll!0x10019020..0x1001902e -> 0x10084720` (`A4-O2-2`).
        if self.recorder.is_recording {
            let rec_settings = self.per_cam_settings[DcCameraId::Recorder.index()].clone();
            self.recorder.stop_and_finalize(&rec_settings);
        }
        self.freecam.reset_velocities();

        let was_active = self.active;
        self.active = true;
        self.active_cam = cam;
        let cap = cam.mode_capability();
        self.is_action_mode = cap == 1;

        let s = self.per_cam_settings[cam.index()].clone();
        self.pose.base_near = s.default_base_near;
        self.pose.effective_near = s.default_base_near;
        if let Some(fov) = s.default_fov_deg {
            self.pose.fov_deg = fov;
        } else if !was_active {
            self.pose.fov_deg = self.config.default_chase_cam_fov;
        }

        let car_center = car.point_center_world(&self.car_data);
        match cam {
            DcCameraId::Freecam => {
                if self.config.freecam_remember_last_position
                    && let Some(saved) = self.freecam.saved_last_pose
                {
                    self.pose = saved;
                } else if !was_active {
                    self.move_to_car(0, car, driveline);
                }
            }
            DcCameraId::Roadside => {
                if self.config.roadside_remember_last_position && self.fx.roadside_initialized {
                    self.pose = self.fx.roadside_setup_pose;
                } else if !was_active {
                    self.move_to_car(0, car, driveline);
                    self.fx.roadside_setup_pose = self.pose;
                    self.fx.roadside_initialized = true;
                } else {
                    self.fx.roadside_setup_pose = self.pose;
                    self.fx.roadside_initialized = true;
                }
            }
            DcCameraId::AutoStage => {
                if let Some(dl) = driveline {
                    self.ensure_auto_stage_generated(dl, car.stage_dist_m);
                }
                if let Some((pos, _)) = self.auto_stage.select_active(car.stage_dist_m) {
                    self.pose.pos = pos;
                    self.pose.rot = dc_camera_look_at(pos, car_center);
                    self.pose.sync_euler_from_rot();
                }
            }
            DcCameraId::Cam360 => {
                // `0x10017230`: if < 2.5m from car on Setup enter, auto MoveToCar(0)
                if !was_active || (self.pose.pos - car_center).length() < 2.5 {
                    self.move_to_car(0, car, driveline);
                }
                self.fx.cam360_initialized = false;
            }
            DcCameraId::Onboard => {
                if !self.fx.onboard_initialized {
                    let car_mat = car.car_mat();
                    let w_pos = car_center + car_mat.transpose_mul_vec(Vec3::new(2.0, 3.0, 0.5));
                    let w_tgt = car_center + car_mat.transpose_mul_vec(Vec3::new(0.0, -4.0, 0.5));
                    let w_mat = dc_camera_look_at(w_pos, w_tgt);
                    self.pose.pos = w_pos;
                    self.pose.rot = w_mat;
                    self.pose.sync_euler_from_rot();
                    self.capture_onboard_mount(car);
                }
            }
            DcCameraId::Transition => {
                if !was_active {
                    self.move_to_car(0, car, driveline);
                }
                if self.fx.trans_start_pose.is_none() {
                    self.fx.trans_start_pose = Some(self.pose);
                    let mut end = self.pose;
                    end.pos += Vec3::new(2.0, 2.0, 0.0);
                    self.fx.trans_end_pose = Some(end);
                }
                self.fx.trans_started = false;
            }
            DcCameraId::Chase | DcCameraId::Helmet | DcCameraId::Recorder => {
                if cam == DcCameraId::Recorder && !was_active {
                    self.move_to_car(0, car, driveline);
                }
            }
        }
        self.fx.reset_on_camera_cut(self.pose.fov_deg);

        // Retail toast duration (`0x1001b558..0x1001b588`): sticky `FLT_MAX` in Setup mode for
        // non-Freecam cameras, `5.0s` in Action mode or Freecam.
        if is_replay {
            let mode_key = self
                .hotkeys
                .display(rbr_formats::directorscut::DcHotkeyAction::SetCamMode);
            if cam != DcCameraId::Freecam && !self.is_action_mode {
                self.push_toast(
                    format!(
                        "{} (Setup Mode)\nPress {mode_key} to start Action Mode.",
                        cam.name()
                    ),
                    f32::MAX,
                );
            } else {
                self.push_toast(format!("Camera: {}", cam.name()), 5.0);
            }
        }
    }

    /// `CHANGE_CAM_NEXT` / `CHANGE_CAM_PREVIOUS` (`0x1001b350`): Replay-only camera cycle.
    pub fn change_camera_delta(
        &mut self,
        delta: i32,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        is_replay: bool,
    ) {
        if !self.config.is_enabled || !is_replay {
            return;
        }
        if !self.active {
            let cam = self.active_cam;
            self.activate_camera(cam, car, driveline, true);
        } else {
            let idx = (self.active_cam.index() as i32 + delta).rem_euclid(9) as usize;
            self.activate_camera(DcCameraId::from_index(idx), car, driveline, true);
        }
    }

    /// `TOGGLE_FREECAM` (`F9`, `0x1001ab10`): checks Easter Egg Lady first, works in Replay & Driving!
    pub fn toggle_freecam(
        &mut self,
        stage_id: u32,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        is_replay: bool,
    ) {
        if !self.config.is_enabled {
            return;
        }
        // Easter Egg Lady (`0x10025620`): stage 424 + DC active + 360 View + Setup mode
        if self.active
            && stage_id == 424
            && self.active_cam == DcCameraId::Cam360
            && !self.is_action_mode
        {
            let s = self.settings_mut();
            s.cam360_duration_s = 42.0;
            s.cam360_height_m = 0.4;
            s.cam360_radius_m = 2.0;
            s.cam360_mode = Dc360Mode::Static;
            s.cam360_pivot = Vec3::new(-1037.049, -1268.64, 333.1);
            self.pose.fov_deg = 64.0;
            self.show_main_menu = false;
            self.is_action_mode = true;
            self.fx.cam360_initialized = false;
            self.push_toast("Easter Egg Lady :-)", 7.5);
            return;
        }

        if self.active && self.active_cam == DcCameraId::Freecam {
            self.freecam.saved_last_pose = None;
            self.deactivate();
            self.push_toast("Freecam mode disabled.\nFreecam is reset.", 5.0);
        } else {
            self.activate_camera(DcCameraId::Freecam, car, driveline, is_replay);
            let menu_key = self
                .hotkeys
                .display(rbr_formats::directorscut::DcHotkeyAction::ToggleShowMainMenu);
            self.push_toast(
                format!("Freecam mode enabled.\nPress {menu_key} to show / hide menu"),
                5.0,
            );
        }
    }

    /// `TOGGLE_FREECAM_MODE` (`F8`, `0x1001b020..0x1001b045`): gates strictly on Freecam active
    /// (`[esi+0xf4] != 0`) and toggles Static <-> Flying. Returns `true` if toggled.
    pub fn toggle_freecam_mode(&mut self) -> bool {
        if !self.active || self.active_cam != DcCameraId::Freecam {
            return false;
        }
        self.config.freecam_mode = match self.config.freecam_mode {
            DcFreecamMode::Static => DcFreecamMode::Flying,
            DcFreecamMode::Flying => DcFreecamMode::Static,
        };
        self.freecam.reset_velocities();
        self.push_toast(
            format!("Freecam Mode: {}", self.config.freecam_mode.label()),
            4.0,
        );
        true
    }

    /// `SET_CAM_MODE` (`SPACE`, `0x1001bb60`): toggles Setup <-> Action mode.
    pub fn set_cam_mode(&mut self, action: bool, car: &DcCarSample) {
        if !self.active {
            return;
        }
        if !self.active_cam.supports_setup_mode() {
            self.is_action_mode = true;
            return;
        }
        if self.active_cam == DcCameraId::Recorder && self.recorder.is_recording {
            let s = self.settings().clone();
            self.recorder.stop_and_finalize(&s);
        }
        let prev = self.is_action_mode;
        self.is_action_mode = action;
        if action && !prev {
            self.freecam.reset_velocities();
            if self.active_cam == DcCameraId::Roadside {
                self.fx.roadside_setup_pose = self.pose;
                self.fx.roadside_initialized = true;
            } else if self.active_cam == DcCameraId::Cam360
                && self.settings().cam360_mode == Dc360Mode::Static
                && self.settings().cam360_pivot == Vec3::ZERO
            {
                let p = self.pose.pos;
                self.settings_mut().cam360_pivot = p;
            } else if self.active_cam == DcCameraId::Onboard && !self.fx.onboard_initialized {
                self.capture_onboard_mount(car);
            }
            self.fx.reset_on_camera_cut(self.pose.fov_deg);
            self.toast = None;
        } else if !action && prev {
            self.freecam.reset_velocities();
            if self.active_cam == DcCameraId::Roadside && self.fx.roadside_initialized {
                self.pose = self.fx.roadside_setup_pose;
            }
        }
    }

    /// `MOVE_TO_CAR` (`0`: Move & Look, `1`: Look Only, `2`: Move Ahead `move_ahead_distance_m`, `0x1001c0a0`).
    pub fn move_to_car(
        &mut self,
        mode: u8,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
    ) {
        let car_center = car.point_center_world(&self.car_data);
        match mode {
            0 => {
                self.pose.pos = car_center + Vec3::new(4.5, 5.5, 1.25);
                self.pose.fov_deg = 45.0;
                self.pose.rot = dc_camera_look_at(self.pose.pos, car_center);
                self.pose.sync_euler_from_rot();
            }
            1 => {
                self.pose.rot = dc_camera_look_at(self.pose.pos, car_center);
                self.pose.sync_euler_from_rot();
            }
            _ => {
                let target_dist = car.stage_dist_m + self.move_ahead_distance_m.clamp(0.0, 500.0);
                if let Some(dl) = driveline
                    && let Some((pos, _tangent)) = dl.sample_at_distance(target_dist)
                {
                    self.pose.pos = pos + Vec3::new(0.0, 0.0, 2.0);
                } else {
                    let fwd = -(car.car_mat().row1());
                    self.pose.pos = car_center + fwd * self.move_ahead_distance_m + Vec3::new(0.0, 0.0, 2.0);
                }
                self.pose.rot = dc_camera_look_at(self.pose.pos, car_center);
                self.pose.sync_euler_from_rot();
            }
        }
        self.freecam.mouse_target_euler = Some(self.pose.euler);
        self.freecam.mouse_cur_euler = self.pose.euler;
    }

    /// Captures car-local mount pose for Onboard Cam (`0x10017df0` / `0x100180b0`).
    pub fn capture_onboard_mount(&mut self, car: &DcCarSample) {
        let car_center = car.point_center_world(&self.car_data);
        let car_mat = car.car_mat();
        self.fx.onboard_local_pos = car_mat.mul_vec(self.pose.pos - car_center);
        self.fx.onboard_local_mat = self.pose.rot.mul_mat(car_mat.transpose()).orthonormalized();
        self.fx.onboard_initialized = true;
    }

    /// Camera-specific special action A (`Ctrl+2` = `slot 0`, `Ctrl+3` = `slot 1`, `vfn_28`).
    pub fn cam_special_a(&mut self, slot: u8, car: &DcCarSample, driveline: Option<&DrivelineTrack>) {
        if !self.active {
            return;
        }
        match (self.active_cam, slot) {
            (DcCameraId::AutoStage, 0) => {
                if let Some(dl) = driveline {
                    self.auto_stage.generate(dl, car.stage_dist_m);
                    self.push_toast("Auto Stage cameras repositioned.", 3.5);
                }
            }
            (DcCameraId::Cam360, 0) => {
                let p = self.pose.pos;
                self.settings_mut().cam360_pivot = p;
                self.settings_mut().cam360_mode = Dc360Mode::Static;
                self.push_toast("360 Pivot point set.", 4.0);
            }
            (DcCameraId::Transition, 0) => {
                self.fx.trans_start_pose = Some(self.pose);
                self.push_toast("Transition Start view set.", 3.5);
            }
            (DcCameraId::Transition, 1) => {
                self.fx.trans_end_pose = Some(self.pose);
                self.push_toast("Transition End view set.", 3.5);
            }
            (DcCameraId::Onboard, 0) => {
                self.capture_onboard_mount(car);
                self.is_action_mode = true;
                self.push_toast("Onboard view locked.", 3.5);
            }
            (DcCameraId::Recorder, 0) => {
                self.toggle_recorder(car);
            }
            (DcCameraId::Chase, 0) => {
                let next = match self.settings().chase_mode {
                    DcChaseMode::Behind => DcChaseMode::Ahead,
                    DcChaseMode::Ahead => DcChaseMode::Behind,
                };
                self.settings_mut().chase_mode = next;
                self.push_toast(format!("Chase Mode: {}", next.label()), 3.5);
            }
            _ => {}
        }
    }

    /// Camera-specific special action B (`Shift+2` = `slot 0`, `Shift+3` = `slot 1`, `vfn_2c`).
    pub fn cam_special_b(&mut self, slot: u8) {
        if !self.active {
            return;
        }
        if self.active_cam == DcCameraId::Transition {
            match slot {
                0 => {
                    if let Some(p) = self.fx.trans_start_pose {
                        self.pose = p;
                        self.is_action_mode = false;
                        self.push_toast("Showing Transition Start view.", 3.5);
                    }
                }
                1 => {
                    if let Some(p) = self.fx.trans_end_pose {
                        self.pose = p;
                        self.is_action_mode = false;
                        self.push_toast("Showing Transition End view.", 3.5);
                    }
                }
                _ => {}
            }
        }
    }

    /// Starts or stops Recorder capture (`0x1001c2f0`, `0x10083410` / `0x10084720`, `REG-A4-1`).
    pub fn toggle_recorder(&mut self, car: &DcCarSample) {
        if self.recorder.is_recording {
            let s = self.settings().clone();
            self.recorder.stop_and_finalize(&s);
            self.push_toast("Recording stopped.", 3.5);
        } else {
            self.is_action_mode = false;
            let car_slot = self.last_car_slot;
            if self.recorder.recorded_car_slot != car_slot {
                // Exact `DirectorsCut.dll!0x1001c33a`: clear `rec_rotation_only` on car-slot mismatch.
                self.settings_mut().rec_rotation_only = false;
            }
            let rot_only = self.settings().rec_rotation_only && self.recorder.has_recording();
            self.recorder.start_recording(car_slot, rot_only);
            let _ = car;
            self.push_toast("Recording started...", 3.5);
        }
    }

    /// Saves current camera pose into `selected_view_slot` (`0..9`) and writes `data/cache/views`.
    pub fn save_view_slot(&mut self) {
        let slot = self.selected_view_slot.min(DC_SAVED_VIEW_SLOTS - 1);
        self.saved_views.slots[slot] = DcSavedView {
            pos: self.pose.pos.to_array(),
            rot: self.pose.rot.0,
            fov: self.pose.fov_deg,
            near: self.pose.base_near,
            is_valid: true,
        };
        let _ = self.saved_views.save_atomic(&self.paths);
        self.push_toast(format!("Saved View {}", slot + 1), 3.5);
    }

    /// Loads `selected_view_slot` (`0..9`) into active camera pose.
    pub fn load_view_slot(&mut self) -> bool {
        let slot = self.selected_view_slot.min(DC_SAVED_VIEW_SLOTS - 1);
        let v = self.saved_views.slots[slot];
        if !v.is_valid {
            self.push_toast(format!("View {} is empty.", slot + 1), 3.5);
            return false;
        }
        self.pose.pos = Vec3::from(v.pos);
        self.pose.rot = DcMat3(v.rot).orthonormalized();
        self.pose.sync_euler_from_rot();
        self.pose.fov_deg = v.fov.clamp(0.5, 180.0);
        self.pose.base_near = v.near.clamp(0.01, 5.0);
        self.pose.effective_near = self.pose.base_near;
        if self.active_cam == DcCameraId::Roadside {
            self.fx.roadside_setup_pose = self.pose;
            self.fx.roadside_initialized = true;
        }
        self.push_toast(format!("Loaded View {}", slot + 1), 3.5);
        true
    }

    /// Saves `config.dc.ini` atomically (`0x100973c0`).
    pub fn save_config(&mut self) {
        let _ = self.config.save_atomic(&self.paths);
        self.push_toast("Settings saved.", 3.5);
    }

    /// Restores factory plugin & Freecam defaults (`0x10022cc0`).
    pub fn restore_factory_defaults(&mut self) {
        self.config = DcConfig::default();
        self.freecam.esdf_speed = 20.0;
        self.auto_stage.camera_interval_m = 150.0;
        self.auto_stage.side_offset_m = 3.5;
        self.move_ahead_distance_m = 100.0;
        self.drone = DcDroneParams::default();
        self.per_cam_settings = std::array::from_fn(|i| {
            DcCameraSettings::for_camera(DcCameraId::from_index(i), &self.car_data)
        });
        self.push_toast("Factory settings restored.", 4.0);
    }

    /// Toggles FrontEnd RIP Richard Memorial showcase (`0x10025500`).
    pub fn toggle_memorial(&mut self) {
        self.memorial_active = !self.memorial_active;
        self.memorial_scene_idx = 0;
        if self.memorial_active {
            self.apply_memorial_scene();
        }
    }

    /// Cycles the 5 RIP Richard Memorial scenes (`0x10042ff0`).
    pub fn cycle_memorial_scene(&mut self) {
        if !self.memorial_active {
            return;
        }
        self.memorial_scene_idx = (self.memorial_scene_idx + 1) % DC_RIP_RICHARD_SCENES.len();
        self.apply_memorial_scene();
    }

    fn apply_memorial_scene(&mut self) {
        let s = DC_RIP_RICHARD_SCENES[self.memorial_scene_idx % DC_RIP_RICHARD_SCENES.len()];
        self.pose.pos = Vec3::from(s.pos);
        self.pose.rot = DcMat3(s.rot).orthonormalized();
        self.pose.sync_euler_from_rot();
        self.pose.fov_deg = s.fov_deg;
        self.pose.base_near = 0.25;
        self.pose.effective_near = 0.25;
    }

    /// Returns the Debug Data telemetry snapshot (`0x100793b0`).
    #[must_use]
    pub fn debug_telemetry(&self) -> DcDebugTelemetry {
        DcDebugTelemetry {
            cam_pos: self.pose.pos,
            cam_near: self.pose.effective_near,
            cam_near_raw: self.pose.base_near,
            cam_fov: self.pose.fov_deg,
            car_rel_yaw_deg: self.pose.car_rel_yaw_deg,
            on_screen_ndc: self.pose.car_screen_ndc,
            chase_blend: self.fx.chase_blend_alpha,
            helmet_yaw_deg: self.fx.helmet_yaw_deg,
            helmet_pitch_deg: self.fx.helmet_pitch_deg,
            helmet_blend: self.fx.helmet_look_blend,
            main_loop_id: self.main_loop_id,
            replay_loop_id: self.replay_loop_id,
        }
    }

    /// Per-frame update matching `DCCore::OnFrameTick` (`0x10024670`) + `UpdateActiveCamera` (`0x10019a30`).
    pub fn tick(&mut self, ctx: &DcFrameContext, input: &DcFreecamInput) {
        let dt = if ctx.dt_s.is_finite() {
            ctx.dt_s.clamp(0.0, 0.25)
        } else {
            0.0
        };
        // Retail `0x10019ac0..0x10019b3f`: replay clock (`[0x10104e58]`) freezes while paused
        // (`0.0`) and scales with replay playback speed; wall `dt` drives Freecam & HUD timers.
        let replay_dt = if ctx.replay_paused {
            0.0
        } else if ctx.replay_speed.is_finite() {
            dt * ctx.replay_speed
        } else {
            dt
        };
        self.main_loop_id = self.main_loop_id.wrapping_add(1);
        self.last_car_slot = ctx.car_slot;
        if ctx.is_replay {
            self.replay_loop_id = self.replay_loop_id.wrapping_add(1);
        }

        // Advance toast & FOV/Near HUD timers even while DC is inactive.
        if let Some(t) = self.toast.as_mut() {
            if t.duration_s != f32::MAX {
                t.elapsed_s += dt;
            }
            if !t.is_active() {
                self.toast = None;
            }
        }
        if self.fov_near_hud_timer_s > 0.0 {
            self.fov_near_hud_timer_s = (self.fov_near_hud_timer_s - dt).max(0.0);
        }

        if !self.active || !ctx.is_driving_or_replay {
            return;
        }

        // Update car velocity & sideslip (`0x1009c150`)
        let car_center = ctx.car.point_center_world(&self.car_data);
        let car_mat = ctx.car.car_mat();
        if let Some(prev) = self.fx.prev_car_pos
            && replay_dt > 1e-5
        {
            let v_world = (car_center - prev) / replay_dt;
            let v_local = car_mat.mul_vec(v_world);
            self.fx.car_world_vel = v_world;
            self.fx.car_local_vel = v_local;
            self.fx.car_planar_speed = v_world.x.hypot(v_world.y);
            if v_local.y.abs() >= 0.5 && v_local.x.abs() >= 0.2 {
                self.fx.car_sideslip_rad = -v_local.x.atan2(v_local.y);
            } else {
                self.fx.car_sideslip_rad = 0.0;
            }
        }
        self.fx.prev_car_pos = Some(car_center);

        // If Recorder is actively recording, capture on current Setup camera (`0x10019dd3..0x10019e22`,
        // `REG-A4-1`): only active `is_recording && rec_rotation_only` evaluates smoothed playback
        // position (`0x10084810` with `apply_rot = 0`); slot mismatches are rejected without
        // mutating `recorded_car_slot` or falling back to raw un-slot-checked samples.
        if self.active_cam == DcCameraId::Recorder && self.recorder.is_recording {
            let s = self.settings().clone();
            let rot_only = s.rec_rotation_only;
            let locked_by_playback = rot_only
                && self
                    .recorder
                    .evaluate_playback_pos_only(ctx.replay_time_s, ctx.car_slot, &mut self.pose);
            if ctx.window_focused {
                self.step_freecam(dt, input, locked_by_playback);
            }
            if !ctx.replay_paused
                && self
                    .recorder
                    .capture_sample(ctx.replay_time_s, ctx.car.stage_dist_m, &self.pose, rot_only)
            {
                self.recorder.stop_and_finalize(&s);
                self.push_toast("Max recording limit reached (12,000 samples).", 4.0);
            }
            self.apply_dynamic_near(car_center);
            self.pose.update_car_projection(car_center, car_mat, ctx.aspect);
            return;
        }

        // Action Mode vs Setup Mode dispatch (`0x10019a30` -> `0x1009c420`):
        // In Setup Mode (`!in_action`), `0x10019e0c` skips `0x10084810` completely and runs
        // `0x10019f51` (`step_freecam`) with unconstrained position even when `rec_rotation_only`
        // is enabled (`REG-A4-1`).
        let in_action = self.is_action_mode || !self.active_cam.supports_setup_mode();
        if !in_action || self.active_cam == DcCameraId::Freecam {
            if ctx.window_focused {
                self.step_freecam(dt, input, false);
            }
            if self.active_cam == DcCameraId::Roadside {
                self.fx.roadside_setup_pose = self.pose;
                self.fx.roadside_initialized = true;
            }
            self.apply_dynamic_near(car_center);
            self.pose.update_car_projection(car_center, car_mat, ctx.aspect);
            return;
        }

        // Retail `0x10029b50..0x10029cf8`: in Action Mode, plain wheel adjusts FOV when
        // `!Shift && !Roll && AutoFOV == Manual`, and FOV lerp ticks every frame even when `wheel == 0`.
        if ctx.window_focused {
            self.step_wheel_fov_and_near(
                dt,
                input,
                self.settings().auto_fov_mode == DcAutoFovMode::Manual,
                true,
            );
        }

        // 1. Run active Action Camera controller (`0x1009c420`)
        let settings = self.settings().clone();
        let mut cam_cut = false;
        match self.active_cam {
            DcCameraId::Freecam => {}
            DcCameraId::Roadside => {
                self.update_roadside(car_center, car_mat, &settings);
            }
            DcCameraId::AutoStage => {
                if let Some((pos, switched)) = self.auto_stage.select_active(ctx.car.stage_dist_m) {
                    self.pose.pos = pos;
                    self.fx.roadside_setup_pose.pos = pos;
                    if switched {
                        cam_cut = true;
                    }
                }
                self.update_roadside(car_center, car_mat, &settings);
            }
            DcCameraId::Cam360 => {
                self.update_cam360(ctx.replay_time_s, replay_dt, car_center, &settings);
            }
            DcCameraId::Chase => {
                self.update_chase(replay_dt, ctx, car_center, car_mat, &settings);
            }
            DcCameraId::Onboard => {
                self.update_onboard(car_center, car_mat, &settings);
            }
            DcCameraId::Helmet => {
                self.update_helmet(replay_dt, ctx, car_center, car_mat, &settings);
            }
            DcCameraId::Transition => {
                self.update_transition(ctx.replay_time_s, ctx.car.stage_dist_m, car_center, &settings);
            }
            DcCameraId::Recorder => {
                self.recorder.evaluate_playback(
                    ctx.replay_time_s,
                    replay_dt,
                    ctx.car_slot,
                    car_center,
                    &settings,
                    &self.drone,
                    &mut self.pose,
                );
            }
        }
        if cam_cut {
            self.fx.reset_on_camera_cut(self.pose.fov_deg);
        }

        // 2. Shared Post-Camera Pipeline (`0x1009c420`): AutoFOV -> Framing -> Shake -> Dynamic Near
        self.apply_autofov(replay_dt, ctx, car_center, &settings);
        self.apply_framing(&settings);
        self.apply_camera_shake(replay_dt, car_center, &settings);
        self.apply_dynamic_near(car_center);
        self.pose.update_car_projection(car_center, car_mat, ctx.aspect);
    }

    // --- Freecam Controller (`0x10028d70..0x1002b100`) ---

    fn step_wheel_fov_and_near(
        &mut self,
        dt: f32,
        input: &DcFreecamInput,
        allow_fov: bool,
        action_mode: bool,
    ) {
        if input.wheel_steps.abs() > 1e-5 {
            if input.ctrl_held && input.shift_held {
                // Ctrl+Shift+Wheel Near (`0x10029d40`, 1 wheel notch = 120 raw -> `0.06 m`)
                let delta = input.wheel_steps * 120.0 * 0.0005;
                let next = (self.pose.base_near + delta).clamp(0.01, 5.0);
                if (next - self.pose.base_near).abs() > 1e-6 {
                    self.pose.base_near = next;
                    self.trigger_fov_near_hud();
                }
            } else if allow_fov
                && !input.shift_held
                && !input.roll_key
                && (action_mode || input.ctrl_held)
            {
                // Setup: `Ctrl+Wheel` (`0x10029890`); Action: plain `Wheel` when `!Shift && !Roll` (`0x10029b50`).
                let fov = self.pose.fov_deg;
                let base = self.freecam.fov_target_deg.unwrap_or(fov);
                let step =
                    input.wheel_steps * 120.0 * self.config.mouse_fov_sensitivity * (fov / 5.0);
                let target = (base - step).clamp((fov - 25.0).max(0.5), (fov + 25.0).min(180.0));
                self.freecam.fov_target_deg = Some(target);
                self.trigger_fov_near_hud();
            }
        }
        if let Some(target) = self.freecam.fov_target_deg {
            let alpha = (dt * self.config.mouse_fov_precision).clamp(0.0, 1.0);
            self.pose.fov_deg =
                (self.pose.fov_deg + (target - self.pose.fov_deg) * alpha).clamp(0.5, 180.0);
            if (self.pose.fov_deg - target).abs() < 0.005 {
                self.pose.fov_deg = target;
                self.freecam.fov_target_deg = None;
            }
        }
    }

    fn step_freecam(&mut self, dt: f32, input: &DcFreecamInput, lock_pos: bool) {
        // Always allow FOV/Near wheel adjustments (`0x10029890`, `0x10029d40`)
        self.step_wheel_fov_and_near(dt, input, true, false);

        // Retail `0x100297a0..0x10029879`: `FREECAM_ROLL` (`R`) + Mouse Wheel (`wheel_raw * 0.0005`).
        if !input.ctrl_held && !input.shift_held && input.roll_key && input.wheel_steps.abs() > 1e-5
        {
            let d_roll = input.wheel_steps * 120.0 * 0.0005;
            self.pose.rot = self
                .pose
                .rot
                .apply_local_euler(Vec3::new(0.0, d_roll, 0.0))
                .orthonormalized();
            self.pose.sync_euler_from_rot();
            self.freecam.mouse_target_euler = Some(self.pose.euler);
            self.freecam.mouse_cur_euler = self.pose.euler;
        }

        // Plain mouse wheel (no Ctrl, no Roll): ESDF adjusts speed (`0x1002968a`), Legacy moves forward/back (`0x1002a570`)
        if !input.ctrl_held && !input.roll_key && input.wheel_steps.abs() > 1e-5 {
            match self.config.freecam_type {
                DcFreecamType::Esdf => {
                    // Faithful 1:1 retail quirk (`STAGE-B-S6-18`, `0x1002968a`):
                    // `s > 20.0` shadows `s > 100.0`, yielding step 1.0 / 3.5 / 2.5.
                    let s = self.freecam.esdf_speed;
                    let step = if s < 5.0 {
                        1.0
                    } else if s > 20.0 {
                        2.5
                    } else {
                        3.5
                    };
                    self.freecam.esdf_speed = (s + input.wheel_steps * step).clamp(0.2, 300.0);
                }
                DcFreecamType::Legacy if !lock_pos => {
                    let mult = if input.shift_held {
                        self.config.legacy_mouse_wheel_move_speed_fast
                    } else {
                        self.config.legacy_mouse_wheel_move_speed_slow
                    };
                    let dist = input.wheel_steps * 120.0 * mult;
                    self.pose.pos += self.pose.rot.row1() * dist;
                }
                _ => {}
            }
        }

        // Mouse Rotation (LMB, `0x10029e50..0x1002a26c`): no `[-1.55, 1.55]` pitch clamp in retail.
        if input.lmb_held && (input.mouse_dx.abs() > 1e-5 || input.mouse_dy.abs() > 1e-5) {
            let fov_scale = (self.pose.fov_deg / 55.0).clamp(0.04, 1.5);
            let mag = input.mouse_dx.hypot(input.mouse_dy);
            let speed = (mag + 1.0).powf(self.config.mouse_rotation_sensitivity_speed)
                * 0.004
                * self.config.mouse_sensitivity
                * fov_scale;
            let pitch_sign = if self.config.mouse_invert_pitch_rotation {
                -1.0
            } else {
                1.0
            };
            let mut target = self.freecam.mouse_target_euler.unwrap_or_else(|| {
                self.freecam.mouse_cur_euler = self.pose.rot.to_euler();
                self.freecam.mouse_cur_euler
            });
            target.z = wrap_angle_pi(target.z + input.mouse_dx * speed);
            target.x += input.mouse_dy * speed * pitch_sign;
            self.freecam.mouse_target_euler = Some(target);
        }
        if let Some(target) = self.freecam.mouse_target_euler {
            let alpha = (dt * self.config.mouse_rotation_precision).clamp(0.0, 1.0);
            self.freecam.mouse_cur_euler =
                dc_euler_lerp_shortest_yaw(self.freecam.mouse_cur_euler, target, alpha);
            self.pose.set_euler(self.freecam.mouse_cur_euler);
            if !input.lmb_held
                && (self.freecam.mouse_cur_euler.x - target.x).abs() < 1e-4
                && wrap_angle_pi(self.freecam.mouse_cur_euler.z - target.z).abs() < 1e-4
            {
                self.freecam.mouse_target_euler = None;
            }
        }

        // Mouse Panning (RMB, `0x1002a300..0x1002a359`): `+1.0` when `mouse_invert_pitch_panning == true`.
        if !lock_pos {
            let pan_target = if input.rmb_held {
                let pitch_sign = if self.config.mouse_invert_pitch_panning {
                    1.0
                } else {
                    -1.0
                };
                Vec3::new(
                    -input.mouse_dx * 0.06 * self.config.mouse_sensitivity,
                    0.0,
                    input.mouse_dy * 0.06 * self.config.mouse_sensitivity * pitch_sign,
                )
            } else {
                Vec3::ZERO
            };
            let pan_alpha = (dt * 10.0).clamp(0.0, 1.0);
            self.freecam.mouse_pan_vel += (pan_target - self.freecam.mouse_pan_vel) * pan_alpha;
            if self.freecam.mouse_pan_vel.length_squared() > 1e-8 {
                let v = self.freecam.mouse_pan_vel;
                self.pose.pos += self.pose.rot.row0() * v.x + self.pose.rot.row2() * v.z;
            }
        }

        // ESDF Movement (`0x10028d70..0x100295a0`):
        // `DcFlyAxis::step_flying` scales raw sensitivity by `60.0 * dt` (`divss [0x100e51dc]=1/60`)
        // with `v_max_fb = 300.0` (`[0x101010cc]`).
        if self.config.freecam_type == DcFreecamType::Esdf && !lock_pos && dt > 0.0 {
            let flying = self.config.freecam_mode == DcFreecamMode::Flying;
            let v_max_fb = if flying {
                300.0
            } else {
                self.freecam.esdf_speed
            };
            let v_fb = if flying {
                self.freecam.fly_fb.step_flying(
                    input.move_fwd,
                    input.move_back,
                    self.config.esdf_sensitivity_fb,
                    v_max_fb,
                    dt,
                )
            } else if input.move_fwd ^ input.move_back {
                let dir = if input.move_fwd { 1.0 } else { -1.0 };
                // Retail `DirectorsCut.dll!0x10028ea3..0x10028ee9` (`A4-O1-7`): signed `vel / v_max_fb` (no `.abs()`).
                let accel = (1.0 - self.freecam.fly_fb.vel / v_max_fb.max(0.2)).max(0.1)
                    * 92.592_6;
                self.freecam.fly_fb.vel =
                    (self.freecam.fly_fb.vel + dir * accel * dt).clamp(-v_max_fb, v_max_fb);
                self.freecam.fly_fb.vel
            } else {
                self.freecam.fly_fb.vel = 0.0;
                0.0
            };

            let v_max_lr = if flying {
                self.config.esdf_max_speed_lr
            } else {
                self.config
                    .esdf_max_speed_lr
                    .min((self.freecam.esdf_speed * 0.5).max(0.2))
            };
            let v_lr = if flying && self.config.esdf_lr_fly_enabled {
                self.freecam.fly_lr.step_flying(
                    input.move_right,
                    input.move_left,
                    self.config.esdf_sensitivity_lr,
                    v_max_lr,
                    dt,
                )
            } else if input.move_right ^ input.move_left {
                let lr_accel = self.config.esdf_sensitivity_ud * 80.0; // retail `0x10029010`
                let dir = if input.move_right { 1.0 } else { -1.0 };
                self.freecam.fly_lr.vel =
                    (self.freecam.fly_lr.vel + dir * lr_accel * dt).clamp(-v_max_lr, v_max_lr);
                self.freecam.fly_lr.vel
            } else {
                self.freecam.fly_lr.vel = 0.0;
                0.0
            };

            let v_max_ud = if flying {
                self.config.esdf_max_speed_ud
            } else {
                self.config
                    .esdf_max_speed_ud
                    .min((self.freecam.esdf_speed * 0.5).max(0.2))
            };
            let v_ud = if flying && self.config.esdf_ud_fly_enabled {
                self.freecam.fly_ud.step_flying(
                    input.move_up,
                    input.move_down,
                    self.config.esdf_sensitivity_ud,
                    v_max_ud,
                    dt,
                )
            } else if input.move_up ^ input.move_down {
                let ud_accel = self.config.esdf_sensitivity_ud * 200.0;
                let dir = if input.move_up { 1.0 } else { -1.0 };
                self.freecam.fly_ud.vel =
                    (self.freecam.fly_ud.vel + dir * ud_accel * dt).clamp(-v_max_ud, v_max_ud);
                self.freecam.fly_ud.vel
            } else {
                self.freecam.fly_ud.vel = 0.0;
                0.0
            };

            let world_delta = (self.pose.rot.row1() * v_fb
                + self.pose.rot.row0() * v_lr
                + self.pose.rot.row2() * v_ud)
                * dt;
            self.pose.pos += world_delta;
        }

        // XBOX Freecam (`0x1002a8d0..0x1002b100`)
        if self.config.freecam_type == DcFreecamType::Xbox && dt > 0.0 {
            let dz = self.config.xbox_deadzone_thumbs;
            let filt = |v: f32| if v.abs() < dz { 0.0 } else { v };
            let lx = filt(input.xbox_lx);
            let ly = filt(input.xbox_ly);
            let rx = filt(input.xbox_rx);
            let ry = filt(input.xbox_ry);

            if self.config.freecam_mode == DcFreecamMode::Flying {
                let yaw_t = lx * self.config.xbox_max_rotate_speed_fly_mode;
                self.freecam.xbox_yaw_rate += (yaw_t - self.freecam.xbox_yaw_rate)
                    * self.config.xbox_rotate_acceleration_fly_mode
                    * dt;
                // Retail `0x1002a91c` divides `sThumbLY` by `-32767.0`, then `0x1002aa11`/`0x1002ab89`
                // negates `ly_dll` (`+ly` for `+1.0 = up`), whereas vertical pan (`0x1002ada3`) keeps `-ry`.
                if self.config.xbox_pitch_fly_mode_enabled {
                    let pitch_t = ly * self.config.xbox_max_rotate_speed_fly_mode;
                    self.freecam.xbox_pitch_rate += (pitch_t - self.freecam.xbox_pitch_rate)
                        * (0.5 * self.config.xbox_rotate_acceleration_fly_mode)
                        * dt;
                } else {
                    self.freecam.xbox_pitch_rate = ly.signum() * ly.abs().powi(3) * 0.35;
                }
                let mut e = self.pose.rot.to_euler();
                e.z = wrap_angle_pi(e.z + self.freecam.xbox_yaw_rate * dt);
                e.x += self.freecam.xbox_pitch_rate * dt;
                self.pose.set_euler(e);
            } else {
                if lx.abs() > 0.9 {
                    self.freecam.xbox_hold_time += dt;
                } else {
                    self.freecam.xbox_hold_time = 0.0;
                }
                let boost = if self.freecam.xbox_hold_time > 0.25 {
                    1.0 + ((self.freecam.xbox_hold_time - 0.25) * 0.85).min(2.0)
                } else {
                    1.0
                };
                let dyaw = lx.signum() * (lx.abs() * boost).powi(3) * 0.8 * dt;
                let dpitch = ly.signum() * ly.abs().powi(3) * 0.35 * dt;
                if dyaw.abs() > 1e-6 || dpitch.abs() > 1e-6 {
                    let mut e = self.pose.rot.to_euler();
                    e.z = wrap_angle_pi(e.z + dyaw);
                    e.x += dpitch;
                    self.pose.set_euler(e);
                }
            }

            if !lock_pos {
                // Retail `0x1002ae93..0x1002afbd`: two-flag idle/direction latch (`[0x10107688]` /
                // `[0x101010a8]`) clamping `vel` to `[0, 100]` (`dir_pos=true`) or `[-100, 0]`
                // (`dir_pos=false`), flipping direction only after a zero-velocity idle frame.
                let delta_v = (input.xbox_rt - input.xbox_lt) * self.config.xbox_speed_sensitivity;
                let prev_v = self.freecam.xbox_trig_vel;
                if self.freecam.xbox_trig_was_idle {
                    if input.xbox_lt > 0.0 && prev_v == 0.0 {
                        self.freecam.xbox_trig_dir_pos = false;
                    }
                    if input.xbox_rt > 0.0 && prev_v == 0.0 {
                        self.freecam.xbox_trig_dir_pos = true;
                    }
                }
                self.freecam.xbox_trig_was_idle =
                    input.xbox_lt == 0.0 && input.xbox_rt == 0.0 && prev_v == 0.0;
                let next_v = prev_v + delta_v;
                self.freecam.xbox_trig_vel = if self.freecam.xbox_trig_dir_pos {
                    next_v.clamp(0.0, 100.0)
                } else {
                    next_v.clamp(-100.0, 0.0)
                };
                let fwd_v = self.freecam.xbox_trig_vel;
                // Retail `0x1002add3..0x1002ae65`: right stick pan scales by `0.25 * esdf_speed`.
                let pan_scale = 0.25 * self.freecam.esdf_speed;
                let pan_r = rx * pan_scale * dt;
                let pan_u = -ry * pan_scale * dt;
                self.pose.pos += self.pose.rot.row1() * (fwd_v * dt)
                    + self.pose.rot.row0() * pan_r
                    + self.pose.rot.row2() * pan_u;
            }

            // FOV (`X`/`Y` when `!LB && !RB`), Roll (`LB + X/Y`: `X` -> `+0.01`, `Y` -> `-0.01` `0x1002b09c`), Near (`LB + DPad U/D`)
            if input.xbox_lb {
                if input.xbox_x || input.xbox_y {
                    let dr = if input.xbox_x { 0.01 } else { -0.01 };
                    self.pose.rot = self
                        .pose
                        .rot
                        .apply_local_euler(Vec3::new(0.0, dr, 0.0))
                        .orthonormalized();
                    self.pose.sync_euler_from_rot();
                }
                if input.xbox_dpad_up || input.xbox_dpad_down {
                    let dn = if input.xbox_dpad_up { 0.02 } else { -0.02 };
                    self.pose.base_near = (self.pose.base_near + dn).clamp(0.01, 5.0);
                    self.trigger_fov_near_hud();
                }
            } else if !input.xbox_rb && (input.xbox_x || input.xbox_y) {
                let df = if input.xbox_x {
                    self.config.xbox_fov_sensitivity
                } else {
                    -self.config.xbox_fov_sensitivity
                };
                self.pose.fov_deg = (self.pose.fov_deg + df).clamp(0.5, 180.0);
                self.trigger_fov_near_hud();
            }
        }
    }

    // --- Action Camera Controllers (`0x1009c420`) ---

    fn update_roadside(&mut self, car_center: Vec3, car_mat: DcMat3, s: &DcCameraSettings) {
        self.pose.pos = self.fx.roadside_setup_pose.pos;
        match s.roadside_mode {
            DcRoadsideMode::FollowCar => {
                let target = car_center + car_mat.transpose_mul_vec(s.offset_car);
                self.pose.set_euler(dc_vec_to_euler(self.pose.pos, target));
            }
            DcRoadsideMode::Static => {
                self.pose.rot = self.fx.roadside_setup_pose.rot;
                self.pose.sync_euler_from_rot();
            }
            DcRoadsideMode::StaticFlip => {
                let setup_mat = self.fx.roadside_setup_pose.rot;
                let d = car_center - self.pose.pos;
                if d.dot(setup_mat.row1()) < 0.0 {
                    self.pose.rot = DcMat3::from_euler(Vec3::new(0.0, 0.0, PI)).mul_mat(setup_mat);
                } else {
                    self.pose.rot = setup_mat;
                }
                self.pose.sync_euler_from_rot();
            }
        }
    }

    fn update_cam360(&mut self, t_s: f32, dt: f32, car_center: Vec3, s: &DcCameraSettings) {
        let dur = s.cam360_duration_s.clamp(1.0, 180.0);
        if !self.fx.cam360_initialized || (dur - self.fx.cam360_last_duration).abs() > 1e-4 {
            let r0 = self.pose.rot.row0();
            self.fx.cam360_start_angle = PI - r0.y.atan2(r0.x);
            self.fx.cam360_t0 = t_s;
            self.fx.cam360_last_duration = dur;
            self.fx.cam360_initialized = true;
        }
        let theta = self.fx.cam360_start_angle + TAU * (t_s - self.fx.cam360_t0) / dur;
        let pivot = match s.cam360_mode {
            Dc360Mode::Car => car_center,
            Dc360Mode::Static => s.cam360_pivot,
        };
        let mut ideal_pos = Vec3::new(
            pivot.x + theta.sin() * s.cam360_radius_m,
            pivot.y + theta.cos() * s.cam360_radius_m,
            pivot.z + s.cam360_height_m,
        );
        // Retail `0x1009d499..0x1009d6cb`: both `pid_pos_drift` and `LinearPID` are skipped when
        // `!s.pid_pos_enabled`; `0x1009d6d1..0x1009daf1`: both `pid_rot_drift` and `AnglePID`
        // are skipped when `cam360_mode == Static` or `!s.pid_rot_enabled`.
        // When `!s.pid_start_from_target` (`0x1009d4bc..0x1009d62e` & `0x1009d761..0x1009d8d5`,
        // `A4-O1-5`), seed uninitialized PIDs from live `pose.pos` / `pose.rot` instead of snapping.
        let prev_euler = self.pose.rot.to_euler();
        self.pose.pos = if s.pid_pos_enabled {
            if s.pid_pos_drift {
                let pids = [&s.pid_pos_x, &s.pid_pos_y, &s.pid_pos_z];
                let mut offsets = [0.0f32; 3];
                for i in 0..3 {
                    self.fx.cam360_pos_perlin_phase[i] = (self.fx.cam360_pos_perlin_phase[i]
                        + dt * pids[i].drift_freq * 4.0)
                        .rem_euclid(200.0);
                    offsets[i] = self.fx.perlin.sample(self.fx.cam360_pos_perlin_phase[i])
                        * pids[i].drift_amp;
                }
                ideal_pos += Vec3::from(offsets);
            }
            if !s.pid_start_from_target {
                if !self.fx.pid_pos_x.initialized {
                    self.fx.pid_pos_x.reset(self.pose.pos.x);
                }
                if !self.fx.pid_pos_y.initialized {
                    self.fx.pid_pos_y.reset(self.pose.pos.y);
                }
                if !self.fx.pid_pos_z.initialized {
                    self.fx.pid_pos_z.reset(self.pose.pos.z);
                }
            }
            Vec3::new(
                self.fx.pid_pos_x.step_linear(ideal_pos.x, dt, &s.pid_pos_x),
                self.fx.pid_pos_y.step_linear(ideal_pos.y, dt, &s.pid_pos_y),
                self.fx.pid_pos_z.step_linear(ideal_pos.z, dt, &s.pid_pos_z),
            )
        } else {
            ideal_pos
        };
        let mut target_euler = dc_vec_to_euler(self.pose.pos, pivot);
        let final_euler = if s.pid_rot_enabled && s.cam360_mode == Dc360Mode::Car {
            if s.pid_rot_drift {
                let rot_pids = [&s.pid_rot_x, &s.pid_rot_z];
                let mut rot_off = [0.0f32; 2];
                for i in 0..2 {
                    self.fx.cam360_rot_perlin_phase[i] = (self.fx.cam360_rot_perlin_phase[i]
                        + dt * rot_pids[i].drift_freq * 4.0)
                        .rem_euclid(200.0);
                    rot_off[i] = self.fx.perlin.sample(self.fx.cam360_rot_perlin_phase[i])
                        * rot_pids[i].drift_amp;
                }
                target_euler.x += rot_off[0];
                target_euler.z = wrap_angle_pi(target_euler.z + rot_off[1]);
            }
            if !s.pid_start_from_target {
                if !self.fx.pid_rot_x.initialized {
                    self.fx.pid_rot_x.reset(prev_euler.x);
                }
                if !self.fx.pid_rot_z.initialized {
                    self.fx.pid_rot_z.reset(prev_euler.z);
                }
            }
            Vec3::new(
                self.fx
                    .pid_rot_x
                    .step_angle(target_euler.x, dt, 0.0, &s.pid_rot_x),
                0.0,
                self.fx
                    .pid_rot_z
                    .step_angle(target_euler.z, dt, 0.0, &s.pid_rot_z),
            )
        } else {
            target_euler
        };
        self.pose.set_euler(final_euler);
    }

    fn update_chase(
        &mut self,
        dt: f32,
        ctx: &DcFrameContext,
        car_center: Vec3,
        car_mat: DcMat3,
        s: &DcCameraSettings,
    ) {
        let delay = s.chase_delay_s.clamp(0.2, 4.0);
        let sign = match s.chase_mode {
            DcChaseMode::Behind => 1.0f32,
            DcChaseMode::Ahead => -1.0f32,
        };
        let delayed = ctx.car_chase_offset.unwrap_or(ctx.car);
        let mut delayed_pos = delayed.point_center_world(&self.car_data);
        let delayed_mat = delayed.car_mat();

        // Delayed car sideslip (`0x1009eae0`)
        if let Some(prev_d) = self.fx.chase_prev_delayed_pos
            && dt > 1e-5
        {
            let dv_local = delayed_mat.mul_vec((delayed_pos - prev_d) / dt);
            let slip = if dv_local.y.abs() >= 0.5 && dv_local.x.abs() >= 0.2 {
                -dv_local.x.atan2(dv_local.y)
            } else {
                0.0
            };
            let tau_step = (dt / 0.15).clamp(0.0, 1.0);
            self.fx.chase_slip_filtered += (slip - self.fx.chase_slip_filtered) * tau_step;
        }
        self.fx.chase_prev_delayed_pos = Some(delayed_pos);

        // Retail `0x1009eed1..0x1009f06d`: stationary fallback pose uses `offset_car` directly
        // (`(offset_car.x, sign*5.0 + offset_car.y, offset_car.z)`), no hardcoded `+1.2`/`+1.0`.
        let stat_pos = car_center
            + car_mat.transpose_mul_vec(Vec3::new(
                s.offset_car.x,
                sign * 5.0 + s.offset_car.y,
                s.offset_car.z,
            ));

        if dt > 0.0 {
            if self.fx.car_planar_speed < 1.0 {
                self.fx.chase_blend_alpha =
                    (self.fx.chase_blend_alpha - (1.5 / delay) * dt).clamp(0.0, 1.0);
            } else {
                self.fx.chase_blend_alpha = (self.fx.chase_blend_alpha + 0.35 * dt).clamp(0.0, 1.0);
            }
        }

        // Retail `0x1009f1ad..0x1009f2af`: minimum 3.75 m 3D separation guard (`sqrt(dx^2+dy^2+dz^2)`)
        // on `delayed_pos` directly (`offset_car.z` is applied only inside `stat_pos` at `0x1009f037`).
        let diff_3d = car_center - delayed_pos;
        let dist_3d = diff_3d.length();
        if dist_3d < 3.75 && f64::from(dist_3d) > 0.01 {
            let inv_d = 1.0 / dist_3d;
            delayed_pos.x = car_center.x - diff_3d.x * inv_d * 3.75;
            delayed_pos.y = car_center.y - diff_3d.y * inv_d * 3.75;
        }

        // Retail `0x1009f42b..0x1009f46d`: blend position ONLY between `stat_pos` and `delayed_pos`.
        self.pose.pos = stat_pos.lerp(delayed_pos, self.fx.chase_blend_alpha);

        // Retail `0x1009f2d3..0x1009f428`: orientation comes solely from `delayed_euler`
        // (+ optional `chase_angle_smooth`); `stat_euler` is computed and discarded.
        let base_yaw = if s.chase_mode == DcChaseMode::Behind {
            PI
        } else {
            0.0
        };
        let slip_adj = -(1.0 - s.chase_sideslip_factor.clamp(0.0, 1.0)) * self.fx.chase_slip_filtered;
        let local_e = Vec3::new(
            s.chase_extra_euler_rad.x,
            s.chase_extra_euler_rad.y,
            base_yaw + s.chase_extra_euler_rad.z + slip_adj,
        );
        let delayed_cam_mat = DcMat3::from_euler(local_e).mul_mat(delayed_mat);
        let target_euler = delayed_cam_mat.to_euler();

        let final_euler = if s.chase_angle_smooth && dt > 0.0 {
            let cur = self.fx.chase_smooth_euler.unwrap_or(target_euler);
            let rx = cur.x + (target_euler.x - cur.x) * (dt * s.chase_angle_smooth_rates.x).clamp(0.0, 1.0);
            let ry = cur.y + (target_euler.y - cur.y) * (dt * s.chase_angle_smooth_rates.y).clamp(0.0, 1.0);
            let rz = wrap_angle_pi(
                cur.z
                    + wrap_angle_pi(target_euler.z - cur.z)
                        * (dt * s.chase_angle_smooth_rates.z).clamp(0.0, 1.0),
            );
            let e = Vec3::new(rx, ry, rz);
            self.fx.chase_smooth_euler = Some(e);
            e
        } else {
            self.fx.chase_smooth_euler = Some(target_euler);
            target_euler
        };
        self.pose.set_euler(final_euler);
    }

    fn update_onboard(&mut self, car_center: Vec3, car_mat: DcMat3, s: &DcCameraSettings) {
        self.pose.pos = car_center + car_mat.transpose_mul_vec(self.fx.onboard_local_pos);
        let mut world_mat = self.fx.onboard_local_mat.mul_mat(car_mat).orthonormalized();
        let car_euler = car_mat.to_euler();
        let d_euler = Vec3::new(
            car_euler.x * s.dimish_pitch.clamp(0.0, 1.0),
            car_euler.y * s.dimish_roll.clamp(0.0, 1.0),
            -self.fx.car_sideslip_rad * s.dimish_sideslip.clamp(0.0, 1.0),
        );
        if d_euler.length_squared() > 1e-10 {
            world_mat = world_mat.apply_local_euler(d_euler).orthonormalized();
        }
        self.pose.rot = world_mat;
        self.pose.sync_euler_from_rot();
    }

    fn update_helmet(
        &mut self,
        dt: f32,
        ctx: &DcFrameContext,
        car_center: Vec3,
        car_mat: DcMat3,
        s: &DcCameraSettings,
    ) {
        let head_off = Vec3::new(s.head_offset_lr, s.head_offset_bf, s.head_offset_du);
        self.pose.pos = ctx.car.cam_internal_world(&self.car_data, head_off);

        let t_ahead = s.look_ahead_time_s.clamp(0.2, 10.0);
        let p_straight = car_center + car_mat.transpose_mul_vec(Vec3::new(0.0, -10.0, 0.5));

        let mut p_future = p_straight;
        let mut valid_ahead = false;
        if let Some(fut) = ctx.car_helmet_ahead
            && ctx.replay_speed > 0.0
        {
            let fut_center = fut.point_center_world(&self.car_data);
            let delta = fut_center - car_center;
            let dist = delta.length();
            if dist >= 0.5 && dist <= (2.0 * self.fx.car_planar_speed * t_ahead).max(0.5) {
                let dir_local = car_mat.mul_vec(delta / dist);
                // Car forward is `-Y` in car-local frame
                let yaw_signed_deg = dir_local.x.atan2(-dir_local.y).to_degrees();
                let pitch_signed_deg = dir_local
                    .z
                    .atan2(dir_local.x.hypot(dir_local.y))
                    .to_degrees();
                self.fx.helmet_yaw_deg = yaw_signed_deg;
                self.fx.helmet_pitch_deg = pitch_signed_deg;
                if yaw_signed_deg.abs() <= 80.0 && pitch_signed_deg.abs() <= 25.5 {
                    p_future = fut_center;
                    valid_ahead = true;
                }
            }
        }
        if dt > 0.0 {
            if valid_ahead {
                self.fx.helmet_look_blend = (self.fx.helmet_look_blend + 0.4 * dt).clamp(0.0, 1.0);
            } else {
                self.fx.helmet_look_blend = (self.fx.helmet_look_blend - 0.22 * dt).clamp(0.0, 1.0);
            }
        }
        let mut target = p_straight.lerp(p_future, self.fx.helmet_look_blend);

        // Stage 1090 (`0x442`) Helmet gaze Easter Egg (`0x1009e222..0x1009e474`):
        // selects point 1 (`d <= 2500`: `(585.99, 38.51, 148.0)`) vs point 2 (`d > 2500`:
        // `(1117.98, 337.19, 133.15)`) unconditionally (`0x1009e277..0x1009e2d4`), ramps blend
        // `+0.65*dt` inside `(2040,2120)`/`(2540,2740)` and `-0.85*dt` outside (`0x1009e2dc..0x1009e340`).
        if ctx.stage_id == 1090 {
            let d = ctx.car.stage_dist_m;
            let in_zone = (d > 2040.0 && d < 2120.0) || (d > 2540.0 && d < 2740.0);
            let ee_p = if d > 2500.0 {
                Vec3::new(1117.98, 337.19, 133.15)
            } else {
                Vec3::new(585.99, 38.51, 148.0)
            };
            if dt > 0.0 {
                let delta = if in_zone { 0.65 * dt } else { -0.85 * dt };
                self.fx.helmet_ee_1090_blend = (self.fx.helmet_ee_1090_blend + delta).clamp(0.0, 1.0);
            }
            if self.fx.helmet_ee_1090_blend > 0.0 {
                target = target.lerp(ee_p, self.fx.helmet_ee_1090_blend);
            }
        } else {
            self.fx.helmet_ee_1090_blend = 0.0;
        }

        self.pose.set_euler(dc_vec_to_euler(self.pose.pos, target));
    }

    fn update_transition(
        &mut self,
        t_s: f32,
        stage_dist_m: f32,
        car_center: Vec3,
        s: &DcCameraSettings,
    ) {
        let (Some(start), Some(end)) = (self.fx.trans_start_pose, self.fx.trans_end_pose) else {
            return;
        };
        if !self.fx.trans_started {
            self.fx.trans_t0 = t_s;
            self.fx.trans_started = true;
        }
        let u = if s.trans_use_distance {
            if stage_dist_m < s.trans_dist_start {
                return;
            }
            if stage_dist_m > s.trans_dist_end && !s.trans_extrapolating {
                return;
            }
            // Retail `0x1009cd21..0x1009cd25`: divides `stage_dist_m` by `trans_dist_end` directly.
            stage_dist_m / s.trans_dist_end.max(1e-4)
        } else {
            let elapsed = t_s - self.fx.trans_t0;
            let dur = s.trans_duration_s.max(0.05);
            if elapsed > dur && !s.trans_extrapolating {
                return;
            }
            elapsed / dur
        };

        // Retail `0x1009cd11..0x1009cdc4`: interpolated position is always computed and passed to
        // `dc_vec_to_euler` when `trans_look_at_car`, even when `!trans_active_pos`.
        let interp_pos = start.pos + (end.pos - start.pos) * u;
        if s.trans_active_pos {
            self.pose.pos = interp_pos;
        }
        if s.trans_active_fov {
            self.pose.fov_deg = (start.fov_deg + (end.fov_deg - start.fov_deg) * u).clamp(0.01, 200.0);
        }
        if s.trans_active_rot {
            if s.trans_look_at_car {
                self.pose.set_euler(dc_vec_to_euler(interp_pos, car_center));
            } else {
                let e0 = start.rot.to_euler();
                let e1 = end.rot.to_euler();
                self.pose.set_euler(dc_euler_lerp_shortest_yaw(e0, e1, u));
            }
        }
    }

    // --- Shared Post-Camera Pipeline (`0x1009c420`) ---

    fn apply_autofov(
        &mut self,
        dt: f32,
        ctx: &DcFrameContext,
        car_center: Vec3,
        s: &DcCameraSettings,
    ) {
        let min_f = s.auto_fov_min.clamp(0.5, 90.0);
        let max_f = s.auto_fov_max.clamp(min_f, 180.0);
        let range = s.auto_fov_range.clamp(0.5, 25.0);
        match s.auto_fov_mode {
            DcAutoFovMode::Manual => {}
            DcAutoFovMode::Constant => {
                // `0x1009c88e..0x1009c9fa`
                if dt <= 0.0 {
                    return;
                }
                let d = (car_center - self.pose.pos).length().max(0.1);
                let tau = (0.35 - (d - 8.5) * 0.15 / 31.5).clamp(0.2, 0.35);
                let step = (dt / tau).clamp(0.0, 1.0);
                self.fx.autofov_dist_filt += (d - self.fx.autofov_dist_filt) * step;
                let fov = (2.0 * (range / (2.0 * self.fx.autofov_dist_filt.max(0.1))).atan())
                    .to_degrees()
                    .clamp(min_f, max_f);
                self.pose.fov_deg = fov;
            }
            DcAutoFovMode::Hysteresis => {
                // Retail `0x1009f89a..0x1009f999`: clears `active` when `pose.fov_deg == target_fov`,
                // skips trigger re-eval while active, and eases out from live `pose.fov_deg` toward
                // `target_fov` by `clamp(elapsed / 7.0, 0, 1)`.
                if self.fx.autofov_hyst_active
                    && (self.pose.fov_deg - self.fx.autofov_hyst_target_fov).abs() <= 1e-6
                {
                    self.fx.autofov_hyst_active = false;
                    self.fx.autofov_hyst_elapsed = 0.0;
                }
                let ahead_pos = ctx
                    .car_autofov_ahead
                    .map_or(car_center, |c| c.point_center_world(&self.car_data));
                let d_ahead = (ahead_pos - self.pose.pos).length().max(0.1);
                let w_cur = 2.0 * d_ahead * (self.pose.fov_deg.to_radians() * 0.5).tan();
                let fov_ideal = (2.0 * (range / (2.0 * d_ahead)).atan()).to_degrees();
                let mut triggered_this_tick = false;
                if !self.fx.autofov_hyst_active {
                    if range - w_cur > 2.0 {
                        // Retail `0x1009f8fc..0x1009f909` (`A4-O1-2`): `d_ahead >= 10.0` (inclusive).
                        self.fx.autofov_hyst_target_fov = (fov_ideal
                            * if d_ahead >= 10.0 { 1.2 } else { 1.0 })
                        .clamp(min_f, max_f);
                        self.fx.autofov_hyst_elapsed = 0.0;
                        self.fx.autofov_hyst_active = true;
                        triggered_this_tick = true;
                    } else if range - w_cur < 2.0 {
                        self.fx.autofov_hyst_target_fov = (fov_ideal * 0.8).clamp(min_f, max_f);
                        self.fx.autofov_hyst_elapsed = 0.0;
                        self.fx.autofov_hyst_active = true;
                        triggered_this_tick = true;
                    }
                }
                self.fx.autofov_hyst_target_fov =
                    self.fx.autofov_hyst_target_fov.clamp(min_f, max_f);
                // Retail `0x1009f947..0x1009f983` (`A4-O1-2`): trigger tick evaluates at `elapsed = 0.0`
                // (`u = 0.0`) without adding `dt` until the subsequent frame.
                if self.fx.autofov_hyst_active && dt > 0.0 && !triggered_this_tick {
                    self.fx.autofov_hyst_elapsed += dt;
                    if self.fx.autofov_hyst_elapsed >= 7.0 {
                        // Retail `0x1009f96e..0x1009f999`: immediately snap to `target_fov` and
                        // clear `active` + timer on the exact `elapsed >= 7.0` tick.
                        self.pose.fov_deg = self.fx.autofov_hyst_target_fov;
                        self.fx.autofov_hyst_active = false;
                        self.fx.autofov_hyst_elapsed = 0.0;
                    } else {
                        let u = (self.fx.autofov_hyst_elapsed / 7.0).clamp(0.0, 1.0);
                        self.pose.fov_deg = (self.pose.fov_deg
                            + (self.fx.autofov_hyst_target_fov - self.pose.fov_deg) * u)
                            .clamp(min_f, max_f);
                    }
                }
            }
            DcAutoFovMode::Pid => {
                // Retail `0x1009fb30..0x1009fc2d` (`A4-O1-3`): pass unclamped `fov_ideal` into
                // `LinearPID` and write the clamped FOV back into `autofov_pid.value` (`0x1009fc25`)
                // so PID state never winds up beyond `[min_f, max_f]`.
                let ahead_pos = ctx
                    .car_autofov_ahead
                    .map_or(car_center, |c| c.point_center_world(&self.car_data));
                let d_ahead = (ahead_pos - self.pose.pos).length().max(0.1);
                let fov_ideal = (2.0 * (range / (2.0 * d_ahead)).atan()).to_degrees();
                let clamped = self
                    .fx
                    .autofov_pid
                    .step_linear(fov_ideal, dt, &s.pid_autofov)
                    .clamp(min_f, max_f);
                self.fx.autofov_pid.value = clamped;
                self.pose.fov_deg = clamped;
            }
        }
    }

    fn apply_framing(&mut self, s: &DcCameraSettings) {
        if s.framing_pos.length_squared() > 1e-10 {
            self.pose.pos += self.pose.rot.transpose_mul_vec(s.framing_pos);
        }
        let d_e = Vec3::new(s.framing_pitch_rad, s.framing_roll_rad, s.framing_yaw_rad);
        if d_e.length_squared() > 1e-10 {
            self.pose.rot = self.pose.rot.apply_local_euler(d_e).orthonormalized();
            self.pose.sync_euler_from_rot();
        }
    }

    fn apply_camera_shake(&mut self, dt: f32, car_center: Vec3, s: &DcCameraSettings) {
        if !s.shake_enabled || s.shake_magnitude_rad <= 0.0 || s.shake_freq_hz <= 0.0 {
            return;
        }
        if dt > 0.0 {
            self.fx.shake_time_s += dt;
        }
        let t = self.fx.shake_time_s;
        let dist = (car_center - self.pose.pos).length();
        // Retail `0x1009e50f..0x1009e5a6`: `u_in` smoothstep fade-in remains active even when `thres <= 0.0`.
        let env = if s.shake_car_dist_thres > 0.0 {
            let now_in = dist <= s.shake_car_dist_thres;
            if now_in && !self.fx.shake_in_range {
                self.fx.shake_t_enter = t;
            } else if !now_in && self.fx.shake_in_range {
                self.fx.shake_t_exit = t;
            }
            self.fx.shake_in_range = now_in;
            if !now_in && t > self.fx.shake_t_exit + s.shake_fade_out_s.max(0.01) {
                return;
            }
            let u_in = smoothstep01((t - self.fx.shake_t_enter) / s.shake_fade_in_s.max(0.01));
            let u_out = if now_in {
                0.0
            } else {
                smoothstep01((t - self.fx.shake_t_exit) / s.shake_fade_out_s.max(0.01))
            };
            (u_in - u_out).clamp(0.0, 1.0)
        } else {
            smoothstep01((t - self.fx.shake_t_enter) / s.shake_fade_in_s.max(0.01))
        };
        let amp = env * s.shake_magnitude_rad;
        if amp <= 1e-7 {
            return;
        }

        let mut sine_e = Vec3::ZERO;
        if matches!(s.shake_mode, DcShakeMode::SineWave | DcShakeMode::Combined) {
            const FREQ_MULT: [f32; 5] = [1.0, 1.5, 1.0, 4.0, 3.0];
            const AMP_MULT: [f32; 5] = [1.0, 0.2, 0.8, 0.05, 0.1];
            // Retail `0x1009e6ec` (`[esp+edi+0x64]` for sx/sy) & `0x1009e74e` (`[esp+edi+0x60]` for sz).
            const PHASE_X: [f32; 5] = [FRAC_PI_4, FRAC_PI_2, PI / 8.0, PI / 12.0, PI / 8.0];
            const PHASE_Z: [f32; 5] = [FRAC_PI_4, FRAC_PI_4, FRAC_PI_2, PI / 8.0, PI / 12.0];
            let mut sx = 0.0f32;
            let mut sy = 0.0f32;
            let mut sz = 0.0f32;
            for i in 0..5 {
                let w = TAU * s.shake_freq_hz * FREQ_MULT[i] * t;
                let a = amp * AMP_MULT[i];
                sx += a * (w * PHASE_X[i]).sin();
                sy += a * (w * PHASE_X[i] + FRAC_PI_2).sin();
                sz += a * (w * PHASE_Z[i] + FRAC_PI_4).sin();
            }
            sine_e = Vec3::new(sx, sy, sz);
        }

        let mut perlin_e = Vec3::ZERO;
        if matches!(s.shake_mode, DcShakeMode::Perlin | DcShakeMode::Combined) {
            let step = dt.max(0.0) * s.shake_freq_hz * 4.0;
            for p in &mut self.fx.shake_perlin_phase {
                *p = (*p + step).rem_euclid(200.0);
            }
            perlin_e = Vec3::new(
                self.fx.perlin.sample(self.fx.shake_perlin_phase[0]) * amp,
                self.fx.perlin.sample(self.fx.shake_perlin_phase[1]) * amp,
                self.fx.perlin.sample(self.fx.shake_perlin_phase[2]) * amp,
            );
        }

        let shake_e = match s.shake_mode {
            DcShakeMode::Perlin => perlin_e,
            DcShakeMode::SineWave => sine_e,
            DcShakeMode::Combined => (sine_e + perlin_e) * 0.5,
        };
        self.pose.rot = self.pose.rot.apply_local_euler(shake_e).orthonormalized();
        self.pose.sync_euler_from_rot();
    }

    fn apply_dynamic_near(&mut self, _car_center: Vec3) {
        // Retail `0x10019f56`: `cmp dword ptr [0x1010132c], 0; je 0x1001a0b6` where
        // `[0x1010132c] == 0` in `.data` with zero writers, so retail never shrinks near below `base_near`.
        let base = self.pose.base_near.clamp(0.01, 5.0);
        self.pose.effective_near = base;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driveline::DrivelineSample;

    fn sample_car(pos: Vec3, yaw_z: f32, dist: f32) -> DcCarSample {
        DcCarSample {
            origin_phys: pos,
            orientation_phys: Quat::from_rotation_z(yaw_z),
            stage_dist_m: dist,
        }
    }

    fn sample_driveline() -> DrivelineTrack {
        let mut points = Vec::new();
        for i in 0..=40 {
            let y = i as f32 * 25.0;
            points.push(DrivelineSample {
                position: Vec3::new((y * 0.01).sin() * 15.0, y, 0.0),
                tangent: Vec3::Y,
                distance_m: y,
            });
        }
        DrivelineTrack::from_samples(points)
    }

    fn test_core() -> DcCore {
        DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_test")))
    }

    #[test]
    fn euler_mat3_roundtrip_and_look_at_matches_0x10002fd0() {
        let e = Vec3::new(-0.35, 0.18, 1.12);
        let m = DcMat3::from_euler(e);
        // Orthonormal right-handed basis (`det == +1`)
        assert!((m.row0().length() - 1.0).abs() < 1e-5);
        assert!((m.row1().length() - 1.0).abs() < 1e-5);
        assert!((m.row2().length() - 1.0).abs() < 1e-5);
        assert!((m.row0().cross(m.row1()).dot(m.row2()) - 1.0).abs() < 1e-5);

        let e_rt = m.to_euler();
        assert!((e_rt.x - e.x).abs() < 1e-5);
        assert!((e_rt.y - e.y).abs() < 1e-5);
        assert!((e_rt.z - e.z).abs() < 1e-5);

        // LookAt points Row1 directly at target
        let cam = Vec3::new(10.0, -4.0, 3.0);
        let tgt = Vec3::new(22.0, 11.0, 9.0);
        let look = dc_camera_look_at(cam, tgt);
        let expected_fwd = (tgt - cam).normalize();
        assert!((look.row1() - expected_fwd).length() < 1e-5);
    }

    #[test]
    fn all_nine_cameras_and_effects_execute_cleanly_with_retail_invariants() {
        let mut core = test_core();
        let dl = sample_driveline();
        let car = sample_car(Vec3::new(0.0, 200.0, 0.0), 0.0, 200.0);
        core.on_stage_change(41, Some(&dl), 200.0);
        assert!(!core.auto_stage.cameras.is_empty());

        let base_ctx = |t: f32| DcFrameContext {
            dt_s: 1.0 / 60.0,
            replay_time_s: t,
            replay_speed: 1.0,
            replay_paused: false,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 0,
            aspect: 16.0 / 9.0,
            window_focused: true,
            car,
            car_chase_offset: Some(sample_car(Vec3::new(0.0, 190.0, 0.0), 0.0, 190.0)),
            car_helmet_ahead: Some(sample_car(Vec3::new(5.0, 230.0, 0.0), 0.1, 230.0)),
            car_autofov_ahead: Some(sample_car(Vec3::new(0.0, 210.0, 0.0), 0.0, 210.0)),
        };

        for cam in DcCameraId::ALL {
            core.activate_camera(cam, &car, Some(&dl), true);
            core.set_cam_mode(true, &car);
            core.tick(&base_ctx(1.0), &DcFreecamInput::default());
            assert!(core.pose.pos.is_finite(), "cam {:?} pos non-finite", cam);
            assert!(core.pose.fov_deg.is_finite(), "cam {:?} fov non-finite", cam);
            assert!(core.pose.effective_near >= 0.01 && core.pose.effective_near <= 5.0);
        }

        // Verify Helmet cam sets showInternals & setInternalsSound = true (`0x100182b0`)
        core.activate_camera(DcCameraId::Helmet, &car, Some(&dl), true);
        assert!(core.show_internals());
        assert!(core.set_internals_sound());
    }

    #[test]
    fn recorder_20hz_boxcar_smooth_and_fpv_drone_roll() {
        let mut core = test_core();
        let car = sample_car(Vec3::new(0.0, 50.0, 0.0), 0.0, 50.0);
        core.activate_camera(DcCameraId::Recorder, &car, None, true);
        core.toggle_recorder(&car);
        assert!(core.recorder.is_recording);

        // Record 2 seconds of yaw turning right at 0.5 rad/s
        for i in 0..=40 {
            let t = i as f32 * 0.05;
            core.pose.pos = Vec3::new(t * 10.0, 50.0, 5.0);
            core.pose.set_euler(Vec3::new(0.0, 0.0, -0.5 * t));
            let ctx = DcFrameContext {
                dt_s: 0.05,
                replay_time_s: t,
                replay_speed: 1.0,
                replay_paused: false,
                is_replay: true,
                is_driving_or_replay: true,
                is_btb_stage: false,
                stage_id: 41,
                car_slot: 0,
                aspect: 16.0 / 9.0,
                window_focused: false,
                car,
                car_chase_offset: None,
                car_helmet_ahead: None,
                car_autofov_ahead: None,
            };
            core.tick(&ctx, &DcFreecamInput::default());
        }
        core.toggle_recorder(&car);
        assert!(core.recorder.has_recording());

        // Playback with FPV Drone enabled produces non-zero banked roll & pitch offset
        core.drone.enabled = true;
        core.drone.pitch_angle_rad = 0.15;
        core.set_cam_mode(true, &car);
        let ctx = DcFrameContext {
            dt_s: 0.05,
            replay_time_s: 1.0,
            replay_speed: 1.0,
            replay_paused: false,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 0,
            aspect: 16.0 / 9.0,
            window_focused: false,
            car,
            car_chase_offset: None,
            car_helmet_ahead: None,
            car_autofov_ahead: None,
        };
        core.tick(&ctx, &DcFreecamInput::default());
        assert!(core.pose.euler.y.abs() > 0.1, "expected drone roll, got {}", core.pose.euler.y);
        assert!(core.pose.euler.x < -0.05, "expected drone pitch offset, got {}", core.pose.euler.x);
    }

    #[test]
    fn easter_egg_lady_stage_424_and_rip_richard_memorial() {
        let mut core = test_core();
        let car = sample_car(Vec3::ZERO, 0.0, 0.0);
        core.activate_camera(DcCameraId::Cam360, &car, None, true);
        core.show_main_menu = true;
        core.toggle_freecam(424, &car, None, true);
        assert_eq!(core.active_cam, DcCameraId::Cam360);
        assert!(core.is_action_mode);
        assert!(!core.show_main_menu);
        assert!((core.pose.fov_deg - 64.0).abs() < 1e-4);
        assert!((core.settings().cam360_pivot - Vec3::new(-1037.049, -1268.64, 333.1)).length() < 1e-3);
        assert_eq!(core.toast.as_ref().map(|t| t.message.as_str()), Some("Easter Egg Lady :-)"));

        // RIP Richard memorial 5-scene cycle
        core.toggle_memorial();
        assert!(core.memorial_active);
        assert!((core.pose.fov_deg - 13.2).abs() < 1e-3);
        core.cycle_memorial_scene();
        assert!((core.pose.fov_deg - 31.8).abs() < 1e-3);
    }

    #[test]
    fn esdf_flying_zero_crossing_latch_and_retail_wheel_step() {
        let mut core = test_core();
        let car = sample_car(Vec3::ZERO, 0.0, 0.0);
        core.config.freecam_type = DcFreecamType::Esdf;
        core.config.freecam_mode = DcFreecamMode::Flying;
        core.activate_camera(DcCameraId::Freecam, &car, None, true);
        core.set_esdf_speed(120.0);
        let ctx = DcFrameContext {
            dt_s: 1.0 / 60.0,
            replay_time_s: 0.0,
            replay_speed: 1.0,
            replay_paused: false,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 0,
            aspect: 16.0 / 9.0,
            window_focused: true,
            car,
            car_chase_offset: None,
            car_helmet_ahead: None,
            car_autofov_ahead: None,
        };
        // Retail `0x1002968a` (`STAGE-B-S6-18`): `s > 20` shadows `s > 100`, so wheel adds 2.5 (not 5.0)
        let inp = DcFreecamInput {
            wheel_steps: 1.0,
            ..Default::default()
        };
        core.tick(&ctx, &inp);
        assert!((core.esdf_speed() - 122.5).abs() < 1e-4);
    }

    #[test]
    fn t4c_checkpoint_l1_defaults_replay_clock_freecam_pid_and_cameras() {
        let car_data = DcCarCameraData::default();
        // T4C-L1-5: Freecam near = 1.0, Roadside keeps shake_magnitude_rad = 0.004363323, base_defaults trans_active_* = false
        let base = DcCameraSettings::base_defaults();
        assert!(!base.trans_active_pos && !base.trans_active_rot && !base.trans_active_fov);
        let fc = DcCameraSettings::for_camera(DcCameraId::Freecam, &car_data);
        assert!((fc.default_base_near - 1.0).abs() < 1e-6);
        let rs = DcCameraSettings::for_camera(DcCameraId::Roadside, &car_data);
        assert!((rs.shake_magnitude_rad - 0.004_363_323).abs() < 1e-6);
        let tr = DcCameraSettings::for_camera(DcCameraId::Transition, &car_data);
        assert!(tr.trans_active_pos && tr.trans_active_rot && tr.trans_active_fov);

        // T4C-L1-8: LinearPID clamps acceleration (not velocity), averages acceleration, skips dt >= 0.2
        let mut pid = DcPidState::default();
        let params = DcPidParams {
            kp: 100.0,
            ki: 0.0,
            kd: 0.0,
            v_max: 50.0,
            a_max: 10.0,
            drift_amp: 0.0,
            drift_freq: 0.0,
            avg_n: 5,
        };
        assert!((pid.step_linear(0.0, 0.01, &params) - 0.0).abs() < 1e-6);
        let v_skip = pid.step_linear(10.0, 0.2, &params);
        assert!((v_skip - 0.0).abs() < 1e-6, "dt >= 0.2 must skip integration");
        let v_step = pid.step_linear(10.0, 0.1, &params);
        // acc clamped to 10.0 -> vel = 1.0 -> val = 0.1
        assert!((v_step - 0.1).abs() < 1e-5, "expected 0.1, got {v_step}");

        // T4C-L1-6 + T4C-L1-7 + T4C-L1-15: Pause freezes Shake/AutoFOV; Action plain wheel FOV + every-frame lerp; R+Wheel roll; Dynamic Near disabled
        let mut core = test_core();
        let car = sample_car(Vec3::new(0.0, 10.0, 0.0), 0.0, 10.0);
        // ToggleFreecam exact toast & ToggleFreecamMode Freecam-only gate
        core.activate_camera(DcCameraId::Roadside, &car, None, true);
        assert!(!core.toggle_freecam_mode(), "F8 must gate strictly on Freecam active");
        core.toggle_freecam(41, &car, None, true);
        assert!(core.active_cam == DcCameraId::Freecam);
        assert!(core
            .toast
            .as_ref()
            .is_some_and(|t| t.message.contains("Freecam mode enabled.\nPress ") && t.message.contains(" to show / hide menu")));
        assert!(core.toggle_freecam_mode());

        // R + Wheel rolls camera (`0x100297a0`), mouse pitch is uncapped (`0x1002a1a4`), panning invert sign (`0x1002a33e`)
        let roll0 = core.pose.euler.y;
        let ctx_fc = DcFrameContext {
            dt_s: 1.0 / 60.0,
            replay_time_s: 0.0,
            replay_speed: 1.0,
            replay_paused: true,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 0,
            aspect: 16.0 / 9.0,
            window_focused: true,
            car,
            car_chase_offset: None,
            car_helmet_ahead: None,
            car_autofov_ahead: None,
        };
        core.tick(
            &ctx_fc,
            &DcFreecamInput {
                roll_key: true,
                wheel_steps: 2.0,
                ..Default::default()
            },
        );
        assert!((core.pose.euler.y - roll0).abs() > 0.05, "R+Wheel must roll camera");

        // Dynamic Near must stay disabled (effective_near == base_near even when car is 1m away)
        core.activate_camera(DcCameraId::Roadside, &car, None, true);
        core.pose.pos = car.point_center_world(&core.car_data) + Vec3::new(1.0, 0.0, 0.0);
        core.pose.base_near = 1.0;
        core.set_cam_mode(true, &car);
        let base_fov = core.pose.fov_deg;
        // Action Mode plain wheel adjusts FOV without Ctrl, and continues lerping on next frame with wheel == 0
        core.tick(
            &ctx_fc,
            &DcFreecamInput {
                wheel_steps: 1.0,
                ..Default::default()
            },
        );
        assert!((core.pose.effective_near - 1.0).abs() < 1e-6, "Dynamic Near disabled in retail");
        let fov_after_wheel = core.pose.fov_deg;
        assert!(fov_after_wheel < base_fov, "Action mode plain wheel must adjust FOV");
        core.tick(&ctx_fc, &DcFreecamInput::default());
        assert!(core.pose.fov_deg < fov_after_wheel, "Action mode FOV lerp must tick when wheel == 0");

        // T4C-L1-6: Shake freezes on replay_paused == true
        core.settings_mut().shake_enabled = true;
        core.settings_mut().shake_magnitude_rad = 0.05;
        core.settings_mut().shake_car_dist_thres = 0.0;
        core.tick(&ctx_fc, &DcFreecamInput::default());
        let rot_paused_1 = core.pose.rot;
        core.tick(&ctx_fc, &DcFreecamInput::default());
        assert_eq!(core.pose.rot, rot_paused_1, "Shake must freeze when replay_paused");

        // T4C-L1-10: Chase uses offset_car directly (no hardcoded +1.2/+1.0) and 3D 3.75m guard
        core.activate_camera(DcCameraId::Chase, &car, None, true);
        core.settings_mut().framing_pos = Vec3::ZERO;
        core.settings_mut().framing_pitch_rad = 0.0;
        let chase_ctx = DcFrameContext {
            replay_paused: true,
            car_chase_offset: Some(sample_car(Vec3::new(0.0, 10.0, 4.0), 0.0, 10.0)),
            ..ctx_fc
        };
        core.fx.chase_blend_alpha = 1.0;
        core.tick(&chase_ctx, &DcFreecamInput::default());
        // 3D dist = 4.0 >= 3.75 -> delayed_pos.xy is NOT pushed out even though 2D xy dist is 0
        let cc = car.point_center_world(&core.car_data);
        assert!((core.pose.pos.x - cc.x).abs() < 1e-4);
        assert!((core.pose.pos.z - (cc.z + 4.0)).abs() < 1e-4);

        // T4C-L1-11: AutoStage cam 0 placed without phase_jitter_m
        let dl = sample_driveline();
        let mut auto = DcAutoStageState::default();
        auto.generate(&dl, 100.0);
        assert!(!auto.cameras.is_empty());
        assert!(
            (auto.cameras[0].dist_m - 100.0).abs() <= 45.0,
            "cam 0 should be near start_dist ± 20m (snapped to driveline), got {}",
            auto.cameras[0].dist_m
        );

        // T4C-L1-12: Helmet Stage 1090 smooth release on exit & exact (1117.98, 337.19, 133.15) target
        core.activate_camera(DcCameraId::Helmet, &car, None, true);
        let mut h_ctx = DcFrameContext {
            replay_paused: false,
            stage_id: 1090,
            car: sample_car(Vec3::new(1110.0, 330.0, 130.0), 0.0, 2600.0),
            ..ctx_fc
        };
        // Two frames inside zone (+0.65*dt each) > one frame outside (-0.85*dt) so exit blend decays smoothly.
        core.tick(&h_ctx, &DcFreecamInput::default());
        core.tick(&h_ctx, &DcFreecamInput::default());
        assert!(core.fx.helmet_ee_1090_blend > 0.0);
        let blend_in = core.fx.helmet_ee_1090_blend;
        h_ctx.car.stage_dist_m = 2800.0;
        core.tick(&h_ctx, &DcFreecamInput::default());
        assert!(
            core.fx.helmet_ee_1090_blend > 0.0 && core.fx.helmet_ee_1090_blend < blend_in,
            "Helmet 1090 exit must smoothly decay blend (in={blend_in}, out={})",
            core.fx.helmet_ee_1090_blend
        );

        // T4C-L1-13: Transition distance u = stage_dist_m / trans_dist_end & look-at uses interp_pos
        core.activate_camera(DcCameraId::Transition, &car, None, true);
        let mut start_p = core.pose;
        start_p.pos = Vec3::new(0.0, 0.0, 5.0);
        let mut end_p = core.pose;
        end_p.pos = Vec3::new(100.0, 0.0, 5.0);
        core.fx.trans_start_pose = Some(start_p);
        core.fx.trans_end_pose = Some(end_p);
        core.settings_mut().trans_use_distance = true;
        core.settings_mut().trans_dist_start = 100.0;
        core.settings_mut().trans_dist_end = 200.0;
        core.settings_mut().trans_active_pos = true;
        core.set_cam_mode(true, &car);
        let t_ctx = DcFrameContext {
            replay_paused: false,
            car: sample_car(Vec3::new(0.0, 100.0, 0.0), 0.0, 100.0),
            ..ctx_fc
        };
        core.tick(&t_ctx, &DcFreecamInput::default());
        // Retail u = 100 / 200 = 0.5 -> x = 50.0 (not 0.0)
        assert!((core.pose.pos.x - 50.0).abs() < 1e-3, "got x={}", core.pose.pos.x);

        // T4C-L1-16: Empty slice helpers must not panic & car_rel_yaw_deg sign (`0x1009d248`)
        assert_eq!(sample_pos_linear(&[], 1.0), Vec3::ZERO);
        assert_eq!(sample_rot_linear(&[], 1.0).0, Vec3::ZERO);
        assert_eq!(sample_play_linear(&[], 1.0).pos, Vec3::ZERO);
        let mut p_yaw = DcCamPose {
            pos: Vec3::ZERO,
            ..Default::default()
        };
        let car_m_x = DcMat3::from_rows(Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::Z);
        p_yaw.update_car_projection(Vec3::new(0.0, 1.0, 0.0), car_m_x, 16.0 / 9.0);
        assert!(
            (p_yaw.car_rel_yaw_deg - (-90.0)).abs() < 1e-3,
            "v1=(1,0), v2=(0,1) must give -90 deg per 0x1009d248, got {}",
            p_yaw.car_rel_yaw_deg
        );

        // Reg R1 discriminating tests (`T4C-L1-7-ESDF`, `T4C-L1-7-XBOX-LATCH`, `T4C-L1-7-XBOX-SIGN`,
        // `T4C-L1-8 AnglePID`, `T4C-L1-9-DRIFT`, `T4C-L1-10-CHASEZ`, `T4C-L1-12` X/Y, `T4C-L1-14` Hysteresis).
        // 1. ESDF Flying sensitivity single 60x scaling (not 3600x)
        let mut c_esdf = DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_reg1_esdf")));
        c_esdf.config.freecam_type = DcFreecamType::Esdf;
        c_esdf.config.freecam_mode = DcFreecamMode::Flying;
        c_esdf.config.esdf_sensitivity_fb = 0.08;
        c_esdf.activate_camera(DcCameraId::Freecam, &car, None, true);
        let dt60 = 1.0 / 60.0;
        let ctx60 = DcFrameContext {
            dt_s: dt60,
            replay_time_s: dt60,
            is_replay: true,
            replay_paused: false,
            stage_id: 41,
            car,
            car_chase_offset: None,
            car_helmet_ahead: None,
            ..ctx_fc
        };
        c_esdf.tick(
            &ctx60,
            &DcFreecamInput {
                move_fwd: true,
                ..Default::default()
            },
        );
        assert!(
            (c_esdf.freecam.fly_fb.vel - 0.08).abs() < 1e-4,
            "1 tick at sens=0.08, dt=1/60 must be 0.08 m/s (not 4.8), got {}",
            c_esdf.freecam.fly_fb.vel
        );

        // 2. XBOX two-flag trigger latch (`0x1002ae93..0x1002afbd`) & pitch/pan opposite signs
        c_esdf.config.freecam_type = DcFreecamType::Xbox;
        c_esdf.config.xbox_speed_sensitivity = 0.25;
        c_esdf.freecam.xbox_trig_vel = 0.1;
        c_esdf.freecam.xbox_trig_dir_pos = true;
        c_esdf.freecam.xbox_trig_was_idle = false;
        let lt_in = DcFreecamInput {
            xbox_lt: 1.0,
            ..Default::default()
        };
        c_esdf.tick(&ctx60, &lt_in);
        assert_eq!(c_esdf.freecam.xbox_trig_vel, 0.0, "crossing zero clamps to 0");
        c_esdf.tick(&ctx60, &lt_in);
        assert_eq!(
            c_esdf.freecam.xbox_trig_vel, 0.0,
            "holding LT after crossing zero must stay clamped at 0 until triggers release"
        );
        c_esdf.tick(&ctx60, &DcFreecamInput::default()); // idle release frame
        c_esdf.tick(&ctx60, &lt_in);
        assert!(
            (c_esdf.freecam.xbox_trig_vel - (-0.25)).abs() < 1e-5,
            "after idle release, LT reverses to -0.25, got {}",
            c_esdf.freecam.xbox_trig_vel
        );
        c_esdf.freecam.reset_velocities();
        c_esdf.pose.pos = Vec3::ZERO;
        c_esdf.pose.set_euler(Vec3::ZERO);
        c_esdf.config.freecam_mode = DcFreecamMode::Static;
        c_esdf.tick(
            &ctx60,
            &DcFreecamInput {
                xbox_ly: 1.0,
                xbox_ry: 1.0,
                ..Default::default()
            },
        );
        assert!(c_esdf.pose.euler.x > 0.0, "+ly must pitch positive per 0x1002ab89");
        assert!(c_esdf.pose.pos.z < 0.0, "+ry must pan -row2 per 0x1002ada3");

        // 3. AnglePID wrap-around across +-PI (`0x100a01b0`)
        let mut apid = DcPidState::default();
        let ap = DcPidParams {
            kp: 4.0,
            kd: 0.5,
            a_max: 20.0,
            ..DcPidParams::default_motion()
        };
        let a0 = apid.step_angle(3.10, 0.05, 0.0, &ap);
        assert!((a0 - 3.10).abs() < 1e-5);
        let a1 = apid.step_angle(-3.10, 0.05, 0.0, &ap);
        assert!(
            a1.abs() > 2.5,
            "AnglePID must take short path across +-PI, got {a1}"
        );

        // 4. Cam360 drift gated by pid_pos_enabled & (pid_rot_enabled && Car mode)
        c_esdf.activate_camera(DcCameraId::Cam360, &car, None, true);
        c_esdf.set_cam_mode(true, &car);
        c_esdf.settings_mut().framing_pos = Vec3::ZERO;
        c_esdf.settings_mut().framing_pitch_rad = 0.0;
        c_esdf.settings_mut().framing_yaw_rad = 0.0;
        c_esdf.settings_mut().cam360_mode = Dc360Mode::Static;
        c_esdf.settings_mut().cam360_pivot = Vec3::ZERO;
        c_esdf.settings_mut().pid_pos_enabled = false;
        c_esdf.settings_mut().pid_pos_drift = true;
        c_esdf.settings_mut().pid_pos_x.drift_amp = 5.0;
        c_esdf.settings_mut().pid_pos_x.drift_freq = 2.0;
        c_esdf.settings_mut().pid_rot_enabled = true;
        c_esdf.settings_mut().pid_rot_drift = true;
        c_esdf.settings_mut().pid_rot_x.drift_amp = 1.0;
        c_esdf.settings_mut().pid_rot_x.drift_freq = 2.0;
        c_esdf.tick(&ctx60, &DcFreecamInput::default());
        let expected_h = c_esdf.settings().cam360_height_m;
        let expected_r = c_esdf.settings().cam360_radius_m;
        assert!(
            (c_esdf.pose.pos.z - expected_h).abs() < 1e-4
                && (c_esdf.pose.pos.x.hypot(c_esdf.pose.pos.y) - expected_r).abs() < 1e-3,
            "pid_pos_drift must not perturb pos when !pid_pos_enabled"
        );
        let exact_look = dc_vec_to_euler(c_esdf.pose.pos, Vec3::ZERO);
        assert!(
            (c_esdf.pose.euler - exact_look).length() < 1e-4,
            "pid_rot_drift must not perturb rot in Static mode"
        );

        // 5. Chase delayed_pos ignores offset_car.z (`0x1009f037` vs `0x1009f1ed`)
        c_esdf.activate_camera(DcCameraId::Chase, &car, None, true);
        c_esdf.settings_mut().offset_car = Vec3::new(0.0, 0.0, 2.0);
        c_esdf.settings_mut().framing_pos = Vec3::ZERO;
        c_esdf.settings_mut().framing_pitch_rad = 0.0;
        c_esdf.car_data.point_center = [0.0; 3];
        c_esdf.fx.chase_blend_alpha = 1.0;
        let ch_ctx = DcFrameContext {
            replay_paused: true,
            car: sample_car(Vec3::ZERO, 0.0, 10.0),
            car_chase_offset: Some(sample_car(Vec3::new(0.0, 3.5, 0.0), 0.0, 5.0)),
            ..ctx60
        };
        c_esdf.tick(&ch_ctx, &DcFreecamInput::default());
        assert!(
            c_esdf.pose.pos.z.abs() < 1e-4 && (c_esdf.pose.pos.y - 3.75).abs() < 1e-3,
            "delayed_pos must NOT include offset_car.z and must push 3.5m -> 3.75m, got {:?}",
            c_esdf.pose.pos
        );

        // 6. Helmet Stage 1090 gaze aims toward (1117.98, 337.19, 133.15), not swapped (337.19, 1117.98)
        c_esdf.activate_camera(DcCameraId::Helmet, &car, None, true);
        c_esdf.car_data.cam_internal_pos = [0.0; 3];
        c_esdf.fx.helmet_ee_1090_blend = 1.0;
        let h1090 = DcFrameContext {
            replay_paused: true,
            stage_id: 1090,
            car: sample_car(Vec3::new(1000.0, 337.19, 133.15), 0.0, 2600.0),
            ..ctx60
        };
        c_esdf.tick(&h1090, &DcFreecamInput::default());
        let expected_1090 = dc_vec_to_euler(
            Vec3::new(1000.0, 337.19, 133.15),
            Vec3::new(1117.98, 337.19, 133.15),
        );
        assert!(
            (c_esdf.pose.euler.z - expected_1090.z).abs() < 1e-3,
            "Helmet 1090 yaw must point to X=1117.98, Y=337.19 (got {}, expected {})",
            c_esdf.pose.euler.z,
            expected_1090.z
        );

        // 7. AutoFOV Mode 2 Hysteresis eases out from live FOV, does not retrigger while active,
        //    and resets once `pose.fov_deg == target_fov` (`0x1009f89a..0x1009f999`).
        c_esdf.activate_camera(DcCameraId::Roadside, &car, None, true);
        c_esdf.set_cam_mode(true, &car);
        c_esdf.settings_mut().auto_fov_mode = DcAutoFovMode::Hysteresis;
        c_esdf.settings_mut().auto_fov_min = 10.0;
        c_esdf.settings_mut().auto_fov_max = 80.0;
        c_esdf.pose.pos = Vec3::ZERO;
        c_esdf.fx.roadside_setup_pose.pos = Vec3::ZERO;
        c_esdf.pose.fov_deg = 70.0;
        let mut af_ctx = DcFrameContext {
            dt_s: 0.25,
            replay_time_s: 1.0,
            replay_paused: false,
            car: sample_car(Vec3::new(0.0, 200.0, 0.0), 0.0, 200.0),
            ..ctx60
        };
        c_esdf.tick(&af_ctx, &DcFreecamInput::default());
        assert!(c_esdf.fx.autofov_hyst_active);
        // Retail `0x1009f947..0x1009f983` (`A4-O1-2`): trigger tick leaves `elapsed == 0.0` (`u == 0.0`).
        assert_eq!(c_esdf.fx.autofov_hyst_elapsed, 0.0);
        assert_eq!(c_esdf.pose.fov_deg, 70.0);
        // Second tick advances elapsed to 0.25 s, easing out from 70.0 toward 10.0.
        af_ctx.replay_time_s = 1.25;
        c_esdf.tick(&af_ctx, &DcFreecamInput::default());
        assert!(c_esdf.fx.autofov_hyst_active);
        let fov_step1 = c_esdf.pose.fov_deg;
        let el_step1 = c_esdf.fx.autofov_hyst_elapsed;
        assert!(fov_step1 < 70.0 && fov_step1 > 10.0);
        // Third tick while active advances elapsed without retriggering, easing out from fov_step1
        af_ctx.replay_time_s = 1.50;
        c_esdf.tick(&af_ctx, &DcFreecamInput::default());
        assert!(c_esdf.fx.autofov_hyst_active);
        assert!(
            c_esdf.fx.autofov_hyst_elapsed > el_step1 + 0.2,
            "hysteresis must not retrigger while active (el1={el_step1}, el2={})",
            c_esdf.fx.autofov_hyst_elapsed
        );
        // Ease-out from fov_step1 toward 10.0 by u=elapsed/7.0 differs strictly from linear 70 -> 10
        assert!(c_esdf.pose.fov_deg < fov_step1);
        // Advance elapsed to 6.75 while pose.fov_deg != target_fov: one 0.25 s tick hits exact 7.0 s
        // where DLL (`0x1009f96e..0x1009f999`) snaps to target_fov and clears active + elapsed immediately.
        c_esdf.fx.autofov_hyst_elapsed = 6.75;
        af_ctx.replay_time_s = 1.75;
        c_esdf.tick(&af_ctx, &DcFreecamInput::default());
        assert_eq!(c_esdf.pose.fov_deg, c_esdf.fx.autofov_hyst_target_fov);
        assert!(
            !c_esdf.fx.autofov_hyst_active,
            "hysteresis must clear immediately at elapsed >= 7.0 (`0x1009f98f`)"
        );
        assert_eq!(c_esdf.fx.autofov_hyst_elapsed, 0.0);
        // Fast-forward replay_dt = 7.0 f32 rounding case (`REG2-L1-1` / `REG3-L1-1` + `A4-O1-2`):
        // `pose.fov_deg = 150.0, d_ahead = 20.0, range = 5.0` -> `target_fov ≈ 11.400027`, where
        // `150.0_f32 + (target_fov - 150.0_f32) * 1.0_f32 != target_fov` (`|diff| > 1e-6`),
        // proving direct `pose.fov_deg = target_fov` snap (`0x1009f999`) on the tick following trigger!
        c_esdf.settings_mut().auto_fov_min = 10.0;
        c_esdf.settings_mut().auto_fov_max = 180.0;
        c_esdf.settings_mut().auto_fov_range = 5.0;
        c_esdf.pose.fov_deg = 150.0;
        let af_ff = DcFrameContext {
            dt_s: 0.25,
            replay_speed: 28.0, // replay_dt = 7.0 s
            replay_time_s: 9.0,
            replay_paused: false,
            car: sample_car(Vec3::new(0.0, 20.0, 0.0), 0.0, 20.0),
            ..ctx60
        };
        // Tick 1 triggers hysteresis at elapsed=0 (pose stays 150.0); Tick 2 advances elapsed by 7.0 s and snaps!
        c_esdf.tick(&af_ff, &DcFreecamInput::default());
        assert_eq!(c_esdf.pose.fov_deg, 150.0);
        assert!(c_esdf.fx.autofov_hyst_active);
        let af_ff2 = DcFrameContext {
            replay_time_s: 16.0,
            ..af_ff
        };
        c_esdf.tick(&af_ff2, &DcFreecamInput::default());
        let tgt = c_esdf.fx.autofov_hyst_target_fov;
        assert!(tgt > 10.5 && tgt < 12.5, "expected ~11.4 deg target, got {tgt}");
        assert_ne!(
            150.0_f32 + (tgt - 150.0_f32) * 1.0_f32,
            tgt,
            "chosen f32 pair must distinguish direct snap from u=1.0 lerp"
        );
        assert_eq!(c_esdf.pose.fov_deg, tgt);
        assert!(!c_esdf.fx.autofov_hyst_active);
        assert_eq!(c_esdf.fx.autofov_hyst_elapsed, 0.0);
    }

    #[test]
    fn full_game_outer_r1_a4_director_parity_regressions() {
        // A4-O1-1 + REG-A4-2: `DcFlyAxis::step_flying` idle-latch + direction flag (`0x10028d70..0x10028e35`,
        // `.data` `dir_pos = true`, `.bss` `was_idle = false`):
        // 1) From fresh `DcFlyAxis::default()` (`vel=0, was_idle=false, dir_pos=true`), pressing `neg`
        //    stays clamped at `0.0` until an idle tick (`!pos && !neg`) arms `was_idle = true`!
        let mut ax = DcFlyAxis::default();
        assert_eq!(
            ax.step_flying(false, true, 10.0, 100.0, 1.0 / 60.0),
            0.0,
            "REG-A4-2: fresh DcFlyAxis (was_idle=false, dir_pos=true) must stay 0.0 on neg before idle tick"
        );
        // 2) After idle tick, simultaneous `pos && neg` chooses `dir_pos = true` (`0x10028da8`), net accel 0.
        assert_eq!(ax.step_flying(false, false, 10.0, 100.0, 1.0 / 60.0), 0.0);
        assert_eq!(ax.step_flying(true, true, 10.0, 100.0, 1.0 / 60.0), 0.0);
        assert!(ax.dir_pos, "REG-A4-2: pos && neg after idle must select dir_pos=true");
        // 3) Accelerate forward -> brake to 0 while holding neg -> MUST stay at 0 until released!
        let v1 = ax.step_flying(true, false, 10.0, 100.0, 1.0 / 60.0);
        assert!((v1 - 10.0).abs() < 1e-4);
        let v_stop1 = ax.step_flying(false, true, 10.0, 100.0, 1.0 / 60.0);
        assert_eq!(v_stop1, 0.0);
        let v_hold = ax.step_flying(false, true, 10.0, 100.0, 1.0 / 60.0);
        assert_eq!(v_hold, 0.0);
        // 4) Release both keys for one idle tick -> sets was_idle = true -> pressing neg moves negative!
        assert_eq!(ax.step_flying(false, false, 10.0, 100.0, 1.0 / 60.0), 0.0);
        let v_rev = ax.step_flying(false, true, 10.0, 100.0, 1.0 / 60.0);
        assert!((v_rev - (-10.0)).abs() < 1e-4, "expected -10.0 after idle release, got {v_rev}");
        assert!((ax.step_flying(false, false, 10.0, 100.0, 1.0 / 60.0) - (-10.0)).abs() < 1e-4);
        // 5) REG-A4-R2-2: `DcFlyAxis::reset()` restores `.bss` `was_idle = false` & `dir_pos = true`
        //    (so pressing `neg` right after `reset()` stays at `0.0` until an idle tick).
        ax.was_idle = true;
        ax.reset();
        assert_eq!(
            ax.step_flying(false, true, 10.0, 100.0, 1.0 / 60.0),
            0.0,
            "REG-A4-R2-2: DcFlyAxis::reset() must reset was_idle=false so immediate neg stays 0.0"
        );

        // A4-O1-2: AutoFOV Hysteresis `d_ahead >= 10.0` inclusive boundary gets 1.2x multiplier.
        let mut c = DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_a4_o1_2")));
        let car_10m = sample_car(Vec3::new(0.0, 10.0, 0.0), 0.0, 10.0);
        c.activate_camera(DcCameraId::Roadside, &car_10m, None, true);
        c.set_cam_mode(true, &car_10m);
        c.settings_mut().auto_fov_mode = DcAutoFovMode::Hysteresis;
        c.settings_mut().auto_fov_range = 6.0;
        c.settings_mut().auto_fov_min = 1.0;
        c.settings_mut().auto_fov_max = 90.0;
        let car_center_10m = car_10m.point_center_world(&c.car_data);
        c.pose.pos = car_center_10m - Vec3::new(0.0, 10.0, 0.0);
        c.fx.roadside_setup_pose.pos = c.pose.pos;
        c.pose.fov_deg = 5.0; // narrow -> range - w_cur > 2.0 triggers widen at exact d_ahead == 10.0
        let ctx_10m = DcFrameContext {
            dt_s: 0.1,
            replay_time_s: 1.0,
            replay_speed: 1.0,
            replay_paused: false,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 1,
            aspect: 16.0 / 9.0,
            window_focused: true,
            car: car_10m,
            car_chase_offset: None,
            car_helmet_ahead: None,
            car_autofov_ahead: None,
        };
        c.tick(&ctx_10m, &DcFreecamInput::default());
        let expected_ideal = (2.0 * (6.0f32 / 20.0).atan()).to_degrees();
        assert!(
            (c.fx.autofov_hyst_target_fov - expected_ideal * 1.2).abs() < 1e-3,
            "A4-O1-2: d_ahead == 10.0 must apply 1.2x widen factor (got {}, expected {})",
            c.fx.autofov_hyst_target_fov,
            expected_ideal * 1.2
        );

        // A4-O1-3: AutoFOV PID clamps `autofov_pid.value` back into `[min_f, max_f]` (no windup).
        c.settings_mut().auto_fov_mode = DcAutoFovMode::Pid;
        c.settings_mut().auto_fov_min = 20.0;
        c.settings_mut().auto_fov_max = 40.0;
        c.fx.autofov_pid.reset(39.0);
        let close_ctx = DcFrameContext {
            car: sample_car(Vec3::new(0.0, 1.0, 0.0), 0.0, 1.0), // fov_ideal >> 40 deg
            ..ctx_10m.clone()
        };
        for step in 0..20 {
            let mut sc = close_ctx.clone();
            sc.replay_time_s = 2.0 + step as f32 * 0.05;
            c.tick(&sc, &DcFreecamInput::default());
            assert!(
                c.fx.autofov_pid.value <= 40.0 + 1e-5,
                "A4-O1-3: autofov_pid.value must clamp to max_f=40.0, got {}",
                c.fx.autofov_pid.value
            );
        }

        // A4-O1-4 + REG-A4-1: Retail `0x10019dd3..0x10019e22` & `0x1001c310..0x1001c378`:
        // 1) In Setup Mode (`!is_action_mode && !is_recording`) with `rec_rotation_only = true`,
        //    position stays free (does NOT snap to smoothed path).
        // 2) During active `is_recording && rec_rotation_only` on matching `car_slot`, smoothed
        //    playback position writes `pose.pos` unconditionally even if `rec_pos_enabled = false`.
        // 3) On mismatched `car_slot`, playback does NOT overwrite `pose.pos` or mutate `recorded_car_slot`.
        let mut c_rec = DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_a4_o1_4")));
        c_rec.activate_camera(DcCameraId::Recorder, &car_10m, None, true);
        c_rec.recorder.start_recording(1, false);
        for i in 0..10 {
            let p = DcCamPose {
                pos: Vec3::new(i as f32 * 2.0, 0.0, 5.0),
                ..Default::default()
            };
            c_rec.recorder.capture_sample(i as f32 * 0.05, i as f32, &p, false);
        }
        let s_rec = c_rec.settings().clone();
        c_rec.recorder.stop_and_finalize(&s_rec);
        assert!(c_rec.recorder.is_playback_ready);
        c_rec.settings_mut().rec_rotation_only = true;
        c_rec.settings_mut().rec_pos_enabled = false;
        c_rec.is_action_mode = false;
        // 1) Setup mode (`!is_recording`): free position preserved (NOT snapped to x=8).
        c_rec.pose.pos = Vec3::new(999.0, 999.0, 999.0);
        let setup_ctx = DcFrameContext {
            replay_time_s: 0.20,
            car_slot: 1,
            ..ctx_10m.clone()
        };
        c_rec.tick(&setup_ctx, &DcFreecamInput::default());
        assert!(
            (c_rec.pose.pos.x - 999.0).abs() < 1e-3,
            "REG-A4-1: Setup mode (!is_recording) must not snap pose.pos to smoothed path, got {:?}",
            c_rec.pose.pos
        );
        // 2) Active `is_recording && rec_rotation_only` on matching `car_slot=1` with `rec_pos_enabled=false`:
        //    must still evaluate smoothed playback position (`0x100847dd`).
        c_rec.toggle_recorder(&car_10m); // uses `last_car_slot == 1` -> keeps `rec_rotation_only == true`
        assert!(c_rec.recorder.is_recording && c_rec.settings().rec_rotation_only);
        c_rec.pose.pos = Vec3::new(999.0, 999.0, 999.0);
        c_rec.tick(&setup_ctx, &DcFreecamInput::default());
        assert!(
            (c_rec.pose.pos.x - 8.0).abs() < 1.5 && (c_rec.pose.pos.z - 5.0).abs() < 0.1,
            "REG-A4-1: active rot-only recording on matching car_slot must ride smoothed path even when rec_pos_enabled=false, got {:?}",
            c_rec.pose.pos
        );
        // 3) Mismatched `car_slot=2` during tick must NOT rewrite `recorded_car_slot` or snap `pose.pos`.
        c_rec.pose.pos = Vec3::new(777.0, 777.0, 777.0);
        let mismatch_ctx = DcFrameContext {
            car_slot: 2,
            ..setup_ctx.clone()
        };
        c_rec.tick(&mismatch_ctx, &DcFreecamInput::default());
        assert_eq!(c_rec.recorder.recorded_car_slot, 1, "REG-A4-1: tick must not overwrite recorded_car_slot on mismatch");
        assert!(
            (c_rec.pose.pos.x - 777.0).abs() < 1e-3,
            "REG-A4-1: mismatched car_slot tick must not snap pose.pos from slot-1 path, got {:?}",
            c_rec.pose.pos
        );
        // 4) REG-A4-R2-2: Stopping and restarting recording after `last_car_slot` changed to `2`
        //    must clear `rec_rotation_only`, discard slot-1 `pos_raw`/playback, and bind slot `2`
        //    (`DirectorsCut.dll!0x1001c2f0..0x1001c378`).
        c_rec.toggle_recorder(&car_10m); // stop active slot-1 rot-only recording -> finalized slot-1 path
        assert!(!c_rec.recorder.is_recording && c_rec.settings().rec_rotation_only);
        c_rec.toggle_recorder(&car_10m); // start recording on `last_car_slot == 2 != recorded_car_slot == 1`
        assert!(
            c_rec.recorder.is_recording
                && !c_rec.settings().rec_rotation_only
                && c_rec.recorder.recorded_car_slot == 2
                && !c_rec.recorder.is_playback_ready
                && c_rec.recorder.pos_raw.is_empty()
                && !c_rec.recorder.has_recording(),
            "REG-A4-R2-2: toggle_recorder on mismatched car_slot must clear rec_rotation_only and discard old slot-1 path"
        );

        // A4-O1-5: Cam360 `pid_start_from_target = false` seeds PIDs from live pose instead of snapping.
        let mut c360 = DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_a4_o1_5")));
        c360.activate_camera(DcCameraId::Cam360, &car_10m, None, true);
        c360.set_cam_mode(true, &car_10m);
        c360.settings_mut().pid_pos_enabled = true;
        c360.settings_mut().pid_rot_enabled = true;
        c360.settings_mut().pid_start_from_target = false;
        c360.fx.pid_pos_x.initialized = false;
        c360.fx.pid_pos_y.initialized = false;
        c360.fx.pid_pos_z.initialized = false;
        c360.fx.pid_rot_x.initialized = false;
        c360.fx.pid_rot_z.initialized = false;
        c360.pose.pos = Vec3::new(50.0, 50.0, 20.0);
        c360.tick(&ctx_10m, &DcFreecamInput::default());
        assert!(
            (c360.pose.pos - Vec3::new(50.0, 50.0, 20.0)).length() < 5.0,
            "A4-O1-5: pid_start_from_target=false must start near current pose (50,50,20), got {:?}",
            c360.pose.pos
        );

        // A4-O1-7: Static ESDF backward acceleration uses signed `vel / v_max_fb` (not `.abs()`),
        // giving faster backward acceleration than forward when `vel < 0`.
        let mut c_fwd = DcCore::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_a4_o1_7")));
        c_fwd.config.freecam_type = DcFreecamType::Esdf;
        c_fwd.config.freecam_mode = DcFreecamMode::Static;
        c_fwd.activate_camera(DcCameraId::Freecam, &car_10m, None, true);
        let mut c_bwd = c_fwd.clone();
        c_fwd.freecam.fly_fb.vel = 10.0;
        c_bwd.freecam.fly_fb.vel = -10.0;
        c_fwd.step_freecam(0.02, &DcFreecamInput { move_fwd: true, ..Default::default() }, false);
        c_bwd.step_freecam(0.02, &DcFreecamInput { move_back: true, ..Default::default() }, false);
        let dv_fwd = c_fwd.freecam.fly_fb.vel - 10.0;
        let dv_bwd = (-10.0) - c_bwd.freecam.fly_fb.vel;
        assert!(
            dv_bwd > dv_fwd * 2.5,
            "A4-O1-7: signed vel/v_max gives 1.5x accel at -10 vs 0.5x at +10 (dv_bwd={dv_bwd:.4}, dv_fwd={dv_fwd:.4})"
        );

        // A4-O1-8: FPV Drone roll step is unclamped `dt_s * roll_precision` (`0x10084b2e..0x10084b4b`).
        let mut rec_drone = DcRecorderState::default();
        rec_drone.start_recording(1, false);
        for i in 0..=40 {
            let t = i as f32 * 0.05;
            let mut p = DcCamPose {
                pos: Vec3::new(t * 10.0, 50.0, 5.0),
                ..Default::default()
            };
            p.set_euler(Vec3::new(0.0, 0.0, -t));
            rec_drone.capture_sample(t, t * 10.0, &p, false);
        }
        let rec_settings = DcCameraSettings::for_camera(DcCameraId::Recorder, &DcCarCameraData::default());
        rec_drone.stop_and_finalize(&rec_settings);
        let mut drone_pose = DcCamPose::default();
        let drone = DcDroneParams {
            enabled: true,
            roll_sensitivity: 1.0,
            roll_precision: 10.0, // dt_s=0.2 -> step = 2.0 > 1.0 (unclamped overshoot!)
            max_roll_angle_rad: 0.5,
            pitch_angle_rad: 0.0,
        };
        assert!(rec_drone.evaluate_playback(
            1.0,
            0.2,
            1,
            Vec3::ZERO,
            &rec_settings,
            &drone,
            &mut drone_pose,
        ));
        assert!(
            drone_pose.euler.y.abs() > 0.5 + 0.1,
            "A4-O1-8: unclamped step=2.0 must overshoot max_roll_angle_rad=0.5, got {}",
            drone_pose.euler.y
        );
    }

    #[test]
    fn full_game_outer_r2_a4_1_2_freecam_xbox_trig_idle_and_recorder_finalize_on_exit() {
        // A4-O2-1: `DcFreecamState::{default, reset_velocities}` initializes `xbox_trig_was_idle = false`
        // matching `DirectorsCut.dll!0x1002ae93..0x1002af5d` (`.bss` `0x10107688 = 0x00`).
        let mut fc = DcFreecamState::default();
        assert!(!fc.xbox_trig_was_idle, "A4-O2-1: cold xbox_trig_was_idle must be false");
        fc.xbox_trig_was_idle = true;
        fc.reset_velocities();
        assert!(!fc.xbox_trig_was_idle, "A4-O2-1: reset_velocities must set xbox_trig_was_idle = false");

        // A4-O2-2: Deactivating DC or switching cameras while `recorder.is_recording == true`
        // calls `stop_and_finalize` so `is_playback_ready` becomes `true` (instead of dropping samples).
        let mut core = DcCore::new(DcPaths::new(None, std::path::Path::new("/nonexistent")));
        let car = DcCarSample {
            origin_phys: Vec3::ZERO,
            orientation_phys: glam::Quat::IDENTITY,
            stage_dist_m: 10.0,
        };
        core.activate_camera(DcCameraId::Recorder, &car, None, true);
        core.recorder.start_recording(0, false);
        for i in 0..8 {
            let t = i as f32 * 0.05;
            let p = DcCamPose {
                pos: Vec3::new(t * 5.0, 20.0, 3.0),
                ..Default::default()
            };
            core.recorder.capture_sample(t, 10.0 + t * 5.0, &p, false);
        }
        assert!(core.recorder.is_recording && !core.recorder.is_playback_ready);
        core.activate_camera(DcCameraId::Freecam, &car, None, true);
        assert!(
            !core.recorder.is_recording && core.recorder.is_playback_ready,
            "A4-O2-2: switching away from active Recorder must finalize path (ready={})",
            core.recorder.is_playback_ready
        );

        // Same on `deactivate()` (which also backs `!config.is_enabled` in `DcGameplay::tick`).
        core.activate_camera(DcCameraId::Recorder, &car, None, true);
        core.recorder.start_recording(0, false);
        for i in 0..8 {
            let t = i as f32 * 0.05;
            let p = DcCamPose {
                pos: Vec3::new(t * 4.0, 30.0, 4.0),
                ..Default::default()
            };
            core.recorder.capture_sample(t, 20.0 + t * 4.0, &p, false);
        }
        core.deactivate();
        assert!(
            !core.recorder.is_recording && core.recorder.is_playback_ready,
            "A4-O2-2: deactivating DC during active recording must finalize path"
        );
    }
}
