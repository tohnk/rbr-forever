//! Trackside broadcast TV camera controller driven by `.dls` authored camera zones
//! (`RBR!0x00479020`, `0x00475d40`, `0x00489f70`) with automatic driveline fallback for BTB/RX stages.

use std::collections::HashMap;

use glam::Vec3;
use rbr_formats::dls::{
    DlsCameraNode, DlsCameraSpline, DlsFile, DlsPropertyChannel, DlsTvCameraMode, DlsTvCameraZone,
};
use rbr_physics::phys_to_render;

use crate::driveline::DrivelineTrack;

/// Evaluated trackside TV broadcast camera pose in `rbr-render` LH Y-up world space.
#[derive(Debug, Clone, Copy)]
pub struct TvCameraFrame {
    pub eye_render: Vec3,
    pub target_render: Vec3,
    /// Camera reference `up` vector in `rbr-render` LH Y-up world space (carries retail handheld
    /// shake roll perturbation from `RBR!0x0049fbc0`).
    pub up_render: Vec3,
    /// Authored camera eye position in RBR Physics RH Z-up world space (for `.dls` Sec6 siren checks).
    pub eye_phys: Vec3,
    pub fov_deg: f32,
    /// Authored `.dls` near clip plane (`param5`, metres, `RBR!0x00489f70`).
    pub near_clip: f32,
    pub active_cam_id: u32,
    pub zone_index: usize,
    pub total_zones: usize,
    pub authored_dls: bool,
    /// Exact retail `.dls` Section-3 TV camera mode (`RBR!0x00474ee0` / `0x00489f70`):
    /// distinguishes trackside fixed/node/follow, helicopter, onboard cut (`-16/-15`), and chase cut (`-14`).
    pub mode: DlsTvCameraMode,
    /// True when the active `.dls` Section-3 TV camera descriptor is a helicopter camera
    /// (`RBR!0x0047a13b` -> `CSoundEffects::UpdateHeli` `0x004d5800`).
    pub is_helicopter: bool,
    /// True when the active camera tracks the player car from trackside/helicopter (`target_id == -1`).
    pub track_player_car: bool,
    /// True when a knockable trackside cameraman (`flags & 0x1`) has been knocked down by a close
    /// high-speed car pass (`RBR!0x00486970` -> `0x00475150` / `0x00474f20`).
    pub knocked_down: bool,
}

impl TvCameraFrame {
    /// True when this TV camera zone is an authored car-mounted cut sentinel (`-16/-15` onboard
    /// Mode 4 or `-14` chase Mode 1, `RBR!0x00474ee0`). Retail spectator sirens (`0x004d5d6f`)
    /// fire ONLY when `!is_car_cut()`.
    #[must_use]
    pub const fn is_car_cut(&self) -> bool {
        matches!(
            self.mode,
            DlsTvCameraMode::CutToOnboardMode4
                | DlsTvCameraMode::CutToBackseatMode6
                | DlsTvCameraMode::CutToChaseMode1
        )
    }
}

/// Retail 3-band Catmull-Rom random handheld camera shake oscillator
/// (`RBR!0x0049faf0` ctor, `0x0049f6e0` update, `0x0049f870` Catmull-Rom eval,
/// `0x0049fbc0` handheld shake, `0x0049fad0` knockback tumble band).
///
/// Provenance: rbr_sse_non4gb:0x0049f6e0, rbr_sse_non4gb:0x0049fbc0, rbr_sse_non4gb:0x0049fad0
#[derive(Debug, Clone)]
pub struct HandheldShakeOscillator {
    rng_state: u32,
    pool: [Vec3; 7],
    band_idx: [[usize; 4]; 3],
    phase: [f32; 3],
    var_hz: f32,
}

impl Default for HandheldShakeOscillator {
    fn default() -> Self {
        Self::new()
    }
}

impl HandheldShakeOscillator {
    #[must_use]
    pub fn new() -> Self {
        let mut osc = Self {
            rng_state: 0x51a7_c0de,
            pool: [Vec3::ZERO; 7],
            band_idx: [[0, 1, 2, 3], [0, 1, 2, 3], [3, 4, 5, 6]],
            phase: [0.0; 3],
            var_hz: 0.0,
        };
        osc.reseed();
        osc
    }

    fn next_rand_u15(&mut self) -> u32 {
        // MSVC CRT `rand()` LCG (`0x729540`) for deterministic, retail-range `[0, 32767]` draws.
        self.rng_state = self
            .rng_state
            .wrapping_mul(214_013)
            .wrapping_add(2_531_011);
        (self.rng_state >> 16) & 0x7fff
    }

    pub fn reseed(&mut self) {
        self.rng_state = 0x51a7_c0de;
        for i in 0..self.pool.len() {
            let x = (self.next_rand_u15() as f32) * (2.0 / 32_767.0) - 1.0;
            let y = (self.next_rand_u15() as f32) * (2.0 / 32_767.0) - 1.0;
            let z = (self.next_rand_u15() as f32) * (2.0 / 32_767.0) - 1.0;
            self.pool[i] = Vec3::new(x, y, z);
        }
        self.band_idx = [[0, 1, 2, 3], [0, 1, 2, 3], [3, 4, 5, 6]];
        self.phase = [0.0; 3];
        self.var_hz = 0.0;
    }

    /// Advances the 3 Catmull-Rom shake bands (`0.6 Hz`, `3.0 Hz`, `var_hz`; `RBR!0x0049f6e0`).
    pub fn update(&mut self, dt: f32) {
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let freqs = [0.6_f32, 3.0_f32, self.var_hz.max(0.0)];
        for (b, &hz) in freqs.iter().enumerate() {
            self.phase[b] += dt * hz;
            if self.phase[b] >= 1.0 {
                self.phase[b] = 0.0;
                let r = self.next_rand_u15() as f32;
                let pick = ((r * (1.0 / 32_768.0) * 7.0) as usize).min(6);
                let w = &mut self.band_idx[b];
                w[0] = w[1];
                w[1] = w[2];
                w[2] = w[3];
                w[3] = pick;
            }
        }
    }

    /// Evaluates the retail handheld camera shake offset (`RBR!0x0049fbc0`):
    /// `eval_band(0) * (0.1 * intensity) + eval_band(1) * (0.04 * intensity)`.
    #[must_use]
    pub fn eval_handheld_offset(&self, shake_intensity: f32) -> Vec3 {
        let s = if shake_intensity.is_finite() {
            shake_intensity
        } else {
            0.0
        };
        self.eval_band(0) * (0.1 * s) + self.eval_band(1) * (0.04 * s)
    }

    /// Evaluates Catmull-Rom cubic Hermite over band `b`'s 4 control points (`RBR!0x0049f870`).
    fn eval_band(&self, b: usize) -> Vec3 {
        let t = self.phase[b].clamp(0.0, 1.0);
        let t2 = t * t;
        let t3 = t2 * t;
        let p0 = self.pool[self.band_idx[b][0]];
        let p1 = self.pool[self.band_idx[b][1]];
        let p2 = self.pool[self.band_idx[b][2]];
        let p3 = self.pool[self.band_idx[b][3]];
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h10 = t3 - 2.0 * t2 + t;
        let h11 = t3 - t2;
        let m1 = 0.5 * (p2 - p0);
        let m2 = 0.5 * (p3 - p1);
        p1 * h00 + p2 * h01 + m1 * h10 + m2 * h11
    }
}

/// Per-zone runtime state for knockable trackside cameramen (`RBR!0x00475150` / `0x00474f20`).
#[derive(Debug, Clone, Copy, Default)]
struct KnockbackZoneState {
    knocked_down: bool,
    timer: f32,
    look_vec: Vec3,
    up_normal: Vec3,
    shake_offset: Vec3,
}

/// Retained `.dls` `"Driveline"` animation channels, camera splines, and node lookup tables
/// (`RBR!0x0047a570 -> 0x004783b0 -> 0x00478140` + `0x00474a30` cubic Hermite, `A4-O4-3`).
#[derive(Debug, Clone)]
struct DlsDrivelineAnim {
    property_channels: Vec<DlsPropertyChannel>,
    camera_splines: Vec<DlsCameraSpline>,
    camera_nodes: HashMap<u32, DlsCameraNode>,
    target_ids: HashMap<u32, u32>,
}

impl DlsDrivelineAnim {
    fn from_dls(dls: &DlsFile) -> Option<Self> {
        let dl = dls.driveline_set()?;
        if dl.property_channels.is_empty() {
            return None;
        }
        Some(Self {
            property_channels: dl.property_channels.clone(),
            camera_splines: dls.camera_splines.clone(),
            camera_nodes: dls.camera_nodes.iter().copied().map(|n| (n.id, n)).collect(),
            target_ids: dls
                .camera_descriptors
                .iter()
                .map(|d| (d.cam_id, d.target_id))
                .collect(),
        })
    }

    fn eval_node_pos_phys(&self, node_id: u32, fallback_pos: [f32; 3], dist_m: f32) -> Option<Vec3> {
        let node = self.camera_nodes.get(&node_id);
        // 1. `prop_kind == 4`: spline arc-length distance (`RBR!0x00476c70`, `DlsCameraSpline::eval_at_distance`).
        if let Some(n) = node
            && (n.path_group != 0 || n.path_spline != 0)
            && let Some(spline_ch) = self
                .property_channels
                .iter()
                .find(|c| c.target_id == node_id && c.prop_kind == 4)
            && let Some(arc_m) = spline_ch.sample(dist_m)
            && let Some(spline) = self
                .camera_splines
                .iter()
                .find(|s| s.group_id == n.path_group && s.spline_id == n.path_spline)
            && let Some(pos) = spline.eval_at_distance(arc_m)
        {
            return Some(Vec3::from(pos));
        }
        // 2. `prop_kind 1..=3`: animated X / Y / Z coordinates (`RBR!0x00478140`).
        let mut pos = node.map_or(fallback_pos, |n| n.pos_phys);
        let mut any_xyz = false;
        for ch in &self.property_channels {
            if ch.target_id != node_id {
                continue;
            }
            match ch.prop_kind {
                1 => {
                    if let Some(v) = ch.sample(dist_m) {
                        pos[0] = v;
                        any_xyz = true;
                    }
                }
                2 => {
                    if let Some(v) = ch.sample(dist_m) {
                        pos[1] = v;
                        any_xyz = true;
                    }
                }
                3 => {
                    if let Some(v) = ch.sample(dist_m) {
                        pos[2] = v;
                        any_xyz = true;
                    }
                }
                _ => {}
            }
        }
        any_xyz.then(|| Vec3::from(pos))
    }

    fn eval_fov_deg(&self, cam_id: u32, dist_m: f32) -> Option<f32> {
        let ch = self
            .property_channels
            .iter()
            .find(|c| c.target_id == cam_id && c.prop_kind == 12)?;
        let v = ch.sample(dist_m)?;
        (v.is_finite() && v > 0.0 && v < 180.0).then_some(v)
    }

    fn eval_euler_rad(&self, cam_id: u32, base_euler: [f32; 3], dist_m: f32) -> [f32; 3] {
        let mut euler = base_euler;
        for ch in &self.property_channels {
            if ch.target_id != cam_id {
                continue;
            }
            match ch.prop_kind {
                5 => {
                    if let Some(deg) = ch.sample(dist_m) {
                        euler[0] = deg.to_radians();
                    }
                }
                6 => {
                    if let Some(deg) = ch.sample(dist_m) {
                        euler[1] = deg.to_radians();
                    }
                }
                7 => {
                    if let Some(deg) = ch.sample(dist_m) {
                        euler[2] = deg.to_radians();
                    }
                }
                _ => {}
            }
        }
        euler
    }
}

/// Evaluates trackside TV replay cameras along the stage driveline.
#[derive(Debug, Clone)]
pub struct TracksideTvCameraController {
    zones: Vec<DlsTvCameraZone>,
    dls_anim: Option<DlsDrivelineAnim>,
    authored_dls: bool,
    shake: HandheldShakeOscillator,
    knockback: Vec<KnockbackZoneState>,
    last_up_phys: Vec3,
}

impl TracksideTvCameraController {
    /// Builds a TV camera controller from a classic/RSF `.dls` file, falling back to procedural
    /// driveline trackside cameras if the `.dls` has no authored TV camera zones.
    #[must_use]
    pub fn from_dls_or_driveline(dls: Option<&DlsFile>, driveline: &DrivelineTrack) -> Self {
        if let Some(dls) = dls {
            let zones = dls.tv_camera_zones();
            if !zones.is_empty() {
                let mut ctrl = Self::from_zones(zones, true);
                ctrl.dls_anim = DlsDrivelineAnim::from_dls(dls);
                return ctrl;
            }
        }
        let zones = synthesize_driveline_tv_cameras(driveline);
        Self::from_zones(zones, false)
    }

    /// Builds a TV camera controller directly from resolved `DlsTvCameraZone` records.
    #[must_use]
    pub fn from_zones(zones: Vec<DlsTvCameraZone>, authored_dls: bool) -> Self {
        let n = zones.len();
        Self {
            zones,
            dls_anim: None,
            authored_dls,
            shake: HandheldShakeOscillator::new(),
            knockback: vec![KnockbackZoneState::default(); n],
            last_up_phys: Vec3::Z,
        }
    }

    #[must_use]
    pub fn zone_count(&self) -> usize {
        self.zones.len()
    }

    #[must_use]
    pub const fn is_authored_dls(&self) -> bool {
        self.authored_dls
    }

    /// Resets handheld shake and trackside cameraman knockback state across stage restarts,
    /// recoveries, or replay seeks/wraps.
    pub fn reset(&mut self) {
        self.shake.reseed();
        for kb in &mut self.knockback {
            *kb = KnockbackZoneState::default();
        }
        self.last_up_phys = Vec3::Z;
    }

    /// Evaluates the active trackside TV camera for the car at `(driveline_dist_m, car_pos_phys)`.
    ///
    /// Exact retail `VCCamera::UpdateTV` (`RBR!0x00489f70`, `0x00474ee0`):
    /// - Empty/NULL active zone falls back to Chase Mode 1 (`RBR!0x0048a15b`, `near_clip = 1.0`).
    /// - `CutToOnboardMode4` (`-16`/`-15`) & `CutToChaseMode1` (`-14`): car-mounted cut overrides.
    /// - `TracksideFollowCar` & `Helicopter` (`target_id == -1`): exact look-at to `car_pos_phys`
    ///   when `param3 == 0.0`, or 3-band Catmull-Rom handheld shake (`0x0049f6e0` + `0x0049fbc0`,
    ///   scales `0.1 * param3` & `0.04 * param3`) when `param3 != 0.0`. `fov_deg` and `near_clip`
    ///   are copied verbatim (`0x0048a140..0x0048a14f`) with NO distance-based FOV zoom or
    ///   non-spline helicopter standoff (`flags & 0x2` only drives heli audio `0x004d5800`).
    /// - `TracksideLookAtNode` (`target_pos_phys = Some(pos)`) & `TracksideFixed` (`target_id == 0`):
    ///   checks knockable trackside cameraman near-miss (`0x00486970` -> `0x00475150` / `0x00474f20`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00474ee0, rbr_sse_non4gb:0x00489f70, rbr_sse_non4gb:0x0049f6e0, rbr_sse_non4gb:0x0049fbc0, rbr_sse_non4gb:0x0049fad0, rbr_sse_non4gb:0x00486970, rbr_sse_non4gb:0x00475150, rbr_sse_non4gb:0x00474f20
    #[must_use]
    pub fn evaluate(
        &mut self,
        driveline_dist_m: f32,
        car_pos_phys: Vec3,
        car_vel_phys: Vec3,
        dt: f32,
    ) -> TvCameraFrame {
        if self.zones.is_empty() {
            // Retail `RBR!0x00489f86 -> 0x0048a15b`: NULL active TV camera falls back to Chase
            // Mode 1 (`0x00486530`) with `near_clip = 1.0`.
            let eye_phys = car_pos_phys + Vec3::new(0.0, 5.0, 2.0);
            return TvCameraFrame {
                eye_render: phys_to_render(eye_phys),
                target_render: phys_to_render(car_pos_phys + Vec3::new(0.0, 0.0, 0.8)),
                up_render: Vec3::Y,
                eye_phys,
                fov_deg: 55.0,
                near_clip: 1.0,
                active_cam_id: 0,
                zone_index: 0,
                total_zones: 0,
                authored_dls: false,
                mode: DlsTvCameraMode::CutToChaseMode1,
                is_helicopter: false,
                track_player_car: false,
                knocked_down: false,
            };
        }

        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };

        // Select the latest-entered authored zone containing `driveline_dist_m` (matching retail's
        // sequential cut stream `RBR!0x004783b0` when an inner zone overlaps an outer zone); if
        // outside intervals, pick nearest.
        let zone_idx = self
            .zones
            .iter()
            .rposition(|z| driveline_dist_m >= z.enter_m && driveline_dist_m <= z.exit_m)
            .unwrap_or_else(|| {
                self.zones
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        let da = (Vec3::from(a.pos_phys) - car_pos_phys).length_squared();
                        let db = (Vec3::from(b.pos_phys) - car_pos_phys).length_squared();
                        da.total_cmp(&db)
                    })
                    .map_or(0, |(i, _)| i)
            });

        let z = &self.zones[zone_idx];

        // Evaluate authored `"Driveline"` `DlsPropertyChannel` curves (`RBR!0x0047a570 -> 0x004783b0
        // -> 0x00478140` + `0x00474a30` cubic Hermite, `A4-O4-3`):
        // - `prop_kind 4` (spline arc-length distance) & `prop_kind 1..=3` (camera XYZ)
        // - `prop_kind 12` (FOV zoom) & `prop_kind 5..=7` (animated Euler angles)
        // - `TracksideLookAtNode` target node `prop_kind 1..=4`
        // Fall back to static/linear polyline only when no authored channel drives the camera node.
        let base_eye_phys = self
            .dls_anim
            .as_ref()
            .and_then(|anim| anim.eval_node_pos_phys(z.cam_id, z.pos_phys, driveline_dist_m))
            .unwrap_or_else(|| {
                if z.path_points_phys.len() >= 2 && z.exit_m.is_finite() && z.exit_m > z.enter_m {
                    let u = ((driveline_dist_m - z.enter_m) / (z.exit_m - z.enter_m)).clamp(0.0, 1.0);
                    sample_polyline(&z.path_points_phys, u)
                } else {
                    Vec3::from(z.pos_phys)
                }
            });

        let mut eye_phys = base_eye_phys;
        let mut up_phys = Vec3::Z;
        let mut knocked_down = false;
        let fov_deg = self
            .dls_anim
            .as_ref()
            .and_then(|anim| anim.eval_fov_deg(z.cam_id, driveline_dist_m))
            .unwrap_or(z.fov_deg);
        let eff_euler_rad = self
            .dls_anim
            .as_ref()
            .map_or(z.euler_rad, |anim| anim.eval_euler_rad(z.cam_id, z.euler_rad, driveline_dist_m));

        // Retail `RBR!0x00473e30..0x00473f47` (`A4-O3-3`): orthonormal look-at basis helper
        // `right = norm(fwd x up_in)`, `up_out = norm(right x fwd)` stored into `[CCamera+0xe4..0xec]`.
        let ortho_up = |eye: Vec3, tgt: Vec3, up_in: Vec3| -> Vec3 {
            let fwd = (tgt - eye).try_normalize().unwrap_or(Vec3::Y);
            let right = fwd.cross(up_in).try_normalize().unwrap_or_else(|| {
                let fallback = if fwd.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
                fwd.cross(fallback).normalize_or(Vec3::X)
            });
            right.cross(fwd).normalize_or(up_in)
        };

        let target_phys = match z.mode {
            DlsTvCameraMode::TracksideFollowCar | DlsTvCameraMode::Helicopter => {
                // `RBR!0x0048a08c..0x0048a11b`: `target_id == -1`.
                let shake_intensity = if z.zoom_or_lead.is_finite() {
                    z.zoom_or_lead
                } else {
                    0.0
                };
                if shake_intensity != 0.0 {
                    // `RBR!0x0049f6e0` + `0x0049fbc0` + `0x0049fe8f -> 0x00473e30`: 3-band Catmull-Rom handheld shake.
                    self.shake.update(dt);
                    let dir = (car_pos_phys - base_eye_phys).normalize_or(Vec3::Y);
                    let s_sum = self.shake.eval_handheld_offset(shake_intensity);
                    eye_phys = base_eye_phys + s_sum;
                    let target = eye_phys + dir + s_sum;
                    let up_hint = (Vec3::Z + s_sum * 0.5).normalize_or(Vec3::Z);
                    up_phys = ortho_up(eye_phys, target, up_hint);
                    target
                } else {
                    // Exact look-at to `car_pos_phys` (`0x0048a0d7..0x0048a113 -> 0x00473e30`).
                    up_phys = ortho_up(eye_phys, car_pos_phys, Vec3::Z);
                    car_pos_phys
                }
            }
            DlsTvCameraMode::CutToOnboardMode4
            | DlsTvCameraMode::CutToBackseatMode6
            | DlsTvCameraMode::CutToChaseMode1 => {
                // Car-mounted cut sentinel (`-16/-15` onboard Mode 4, `-14` chase Mode 1): viewer
                // replaces the camera pose directly from the live/replay car mount; supply a sane
                // car-tracking fallback pose for headless callers.
                car_pos_phys + Vec3::new(0.0, 0.0, 0.85)
            }
            DlsTvCameraMode::TracksideLookAtNode => {
                // `RBR!0x0048a11d` -> `0x00486970` + `0x00474f20..0x00474f64 -> 0x00473e30`
                // (non-null target node takes look-at branch; evaluate animated target node
                // `prop_kind 1..=4` from `"Driveline"` when present per `A4-O4-3`).
                let anim_target = self.dls_anim.as_ref().and_then(|anim| {
                    let tid = *anim.target_ids.get(&z.cam_id)?;
                    if tid == 0 || tid == u32::MAX {
                        return None;
                    }
                    let base = z.target_pos_phys.unwrap_or([0.0; 3]);
                    anim.eval_node_pos_phys(tid, base, driveline_dist_m)
                });
                let target = anim_target
                    .or_else(|| z.target_pos_phys.map(Vec3::from))
                    .unwrap_or_else(|| eye_phys + fixed_basis_from_euler(eff_euler_rad).0 * 40.0);
                up_phys = ortho_up(eye_phys, target, Vec3::Z);
                target
            }
            DlsTvCameraMode::TracksideFixed => {
                // `RBR!0x0048a11d` -> `0x00486970` (knockable cameraman check) + `0x00474f20`.
                let kb = &mut self.knockback[zone_idx];
                if z.is_knockable && !kb.knocked_down {
                    let speed = car_vel_phys.length();
                    if speed.is_finite() && speed >= 16.666_668 {
                        let to_cam = base_eye_phys - car_pos_phys;
                        let dist = to_cam.length();
                        if dist.is_finite() && (0.01..=5.0).contains(&dist) {
                            let dot = (to_cam / dist).dot(car_vel_phys / speed);
                            if dot < -0.7 {
                                // Trigger `RBR!0x00475150`: `flags |= 2`, `timer = 2.0`,
                                // `var_hz = timer^3`, capture tumble basis scaled by `dist / speed`.
                                let (fwd, up) = fixed_basis_from_euler(eff_euler_rad);
                                let scale = dist / speed;
                                kb.knocked_down = true;
                                kb.timer = 2.0;
                                kb.look_vec = fwd * scale;
                                kb.up_normal = up;
                                self.shake.var_hz = kb.timer * kb.timer * kb.timer;
                                let band2_init = self.shake.eval_band(2);
                                kb.shake_offset = band2_init - kb.look_vec;
                            }
                        }
                    }
                }
                if kb.knocked_down {
                    knocked_down = true;
                    // `RBR!0x00474f74..0x00475108`: tumble while `timer > 0.0`, decay at `1.5/s`.
                    if kb.timer > 0.0 {
                        self.shake.var_hz = kb.timer * kb.timer * kb.timer;
                        self.shake.update(dt);
                        let mut look = self.shake.eval_band(2) - kb.shake_offset;
                        let up_dot = look.dot(kb.up_normal);
                        if up_dot < 0.0 {
                            look += kb.up_normal * (-2.0 * up_dot);
                        }
                        kb.look_vec = look;
                        kb.timer = (kb.timer - 1.5 * dt).max(0.0);
                    }
                    // Exact `RBR!0x004750a3..0x004750e5 -> 0x00473e30..0x00473f47` (`A4-O2-5`):
                    // parallel-transport orthogonalized `up_ortho = normalize(right x fwd)` back
                    // into `self.last_up_phys` (`[CCamera+0x70+0xe4..+0xec]`) so a tumble pitching
                    // across `+Z` rolls smoothly inverted instead of flipping 180 degrees.
                    let fwd = kb.look_vec.normalize_or(Vec3::Y);
                    let right = fwd.cross(self.last_up_phys).try_normalize().unwrap_or_else(|| {
                        let fallback = if fwd.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
                        fwd.cross(fallback).normalize_or(Vec3::X)
                    });
                    up_phys = right.cross(fwd).normalize_or(self.last_up_phys);
                    eye_phys + fwd
                } else {
                    let (fwd_phys, basis_up) = fixed_basis_from_euler(eff_euler_rad);
                    up_phys = basis_up;
                    eye_phys + fwd_phys * 40.0
                }
            }
        };

        self.last_up_phys = up_phys;
        // `A4-O4-1`: `phys_to_render` `(x, z, y)` is the exact linear basis shared with
        // `eye_render`/`target_render`, preserving orthogonality and preventing 180-deg flips.
        let up_render = phys_to_render(up_phys).normalize_or(Vec3::Y);

        TvCameraFrame {
            eye_render: phys_to_render(eye_phys),
            target_render: phys_to_render(target_phys),
            up_render,
            eye_phys,
            fov_deg,
            near_clip: z.near_clip,
            active_cam_id: z.cam_id,
            zone_index: zone_idx,
            total_zones: self.zones.len(),
            authored_dls: self.authored_dls,
            mode: z.mode,
            is_helicopter: z.is_helicopter,
            track_player_car: z.track_player_car,
            knocked_down,
        }
    }
}

/// Converts a `.dls` `DlsCameraNode::euler_rad` orientation to `(forward, up)` unit vectors in
/// RBR Physics RH Z-up coordinates (`RBR!0x00474420` / `0x004745a0` `Rx(-ex)*Ry(-ey)*Rz(-ez)`).
#[must_use]
pub fn fixed_basis_from_euler(euler_rad: [f32; 3]) -> (Vec3, Vec3) {
    let ex = if euler_rad[0].is_finite() {
        euler_rad[0]
    } else {
        0.0
    };
    let ey = if euler_rad[1].is_finite() {
        euler_rad[1]
    } else {
        0.0
    };
    let ez = if euler_rad[2].is_finite() {
        euler_rad[2]
    } else {
        0.0
    };
    let (sx, cx) = ex.sin_cos();
    let (sy, cy) = ey.sin_cos();
    let (sz, cz) = ez.sin_cos();
    let fwd = Vec3::new(sz * cx - cz * sx * sy, cz * cx + sz * sx * sy, -sx * cy)
        .normalize_or(Vec3::Y);
    let up = Vec3::new(sz * sx + cz * cx * sy, cz * sx - sz * cx * sy, cx * cy)
        .normalize_or(Vec3::Z);
    (fwd, up)
}

fn sample_polyline(pts: &[[f32; 3]], u01: f32) -> Vec3 {
    let seg_f = u01.clamp(0.0, 1.0) * (pts.len() - 1) as f32;
    let i0 = (seg_f.floor() as usize).min(pts.len() - 2);
    let frac = (seg_f - i0 as f32).clamp(0.0, 1.0);
    Vec3::from(pts[i0]).lerp(Vec3::from(pts[i0 + 1]), frac)
}

/// Synthesizes well-framed trackside broadcast TV camera positions every ~150 m along a driveline
/// for BTB/RX stages that ship without `.dls` files.
fn synthesize_driveline_tv_cameras(driveline: &DrivelineTrack) -> Vec<DlsTvCameraZone> {
    let total = driveline.total_length_m();
    if total < 20.0 {
        return Vec::new();
    }
    let spacing = 150.0f32;
    let count = ((total / spacing).ceil() as usize).clamp(1, 250);
    let mut zones = Vec::with_capacity(count);
    for i in 0..count {
        let enter_m = i as f32 * spacing;
        let exit_m = if i + 1 == count {
            total + 200.0
        } else {
            (i + 1) as f32 * spacing
        };
        let cam_dist = (enter_m + spacing * 0.62).min(total);
        let Some((pos_phys, tangent_phys)) = driveline.sample_at_distance(cam_dist) else {
            continue;
        };
        let side = if i % 2 == 0 { 1.0f32 } else { -1.0f32 };
        let left = Vec3::new(-tangent_phys.y, tangent_phys.x, 0.0).normalize_or(Vec3::X);
        let pos = pos_phys + left * (side * 11.5) + Vec3::new(0.0, 0.0, 4.2);
        zones.push(DlsTvCameraZone {
            cam_id: 90_000 + i as u32,
            enter_m,
            exit_m,
            pos_phys: pos.to_array(),
            euler_rad: [0.0; 3],
            fov_deg: 56.0,
            zoom_or_lead: 0.0,
            near_clip: 0.5,
            mode: rbr_formats::dls::DlsTvCameraMode::TracksideFollowCar,
            track_player_car: true,
            is_helicopter: false,
            is_knockable: false,
            target_pos_phys: None,
            path_points_phys: Vec::new(),
        });
    }
    zones
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1b1_m7_m8_verbatim_fov_static_non_spline_heli_and_empty_chase_fallback() {
        // M7a: `TracksideFollowCar` with `param3 = 0.5` at 100 m must preserve authored `fov_deg`
        // verbatim (`RBR!0x0048a140`, NO distance-based telephoto zoom) AND apply handheld shake.
        let mut tv_shake = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 1001,
                enter_m: 0.0,
                exit_m: 500.0,
                pos_phys: [0.0, 0.0, 4.0],
                euler_rad: [0.0; 3],
                fov_deg: 64.0,
                zoom_or_lead: 0.5,
                near_clip: 0.5,
                mode: DlsTvCameraMode::TracksideFollowCar,
                track_player_car: true,
                is_helicopter: false,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        let f = tv_shake.evaluate(
            100.0,
            Vec3::new(0.0, -100.0, 0.0),
            Vec3::new(0.0, -25.0, 0.0),
            0.05,
        );
        assert!(
            (f.fov_deg - 64.0).abs() < 1e-4,
            "M7: retail copies authored fov_deg verbatim (64.0), got {}",
            f.fov_deg
        );
        assert!(
            (f.eye_phys - Vec3::new(0.0, 0.0, 4.0)).length() > 1e-4,
            "M7: param3=0.5 must apply retail handheld shake perturbation to eye_phys"
        );

        // M7b: Non-spline helicopter camera (`track-52` cam `62542` pattern) must stay at authored
        // `pos_phys` rather than teleporting to a fabricated 16..34 m standoff.
        let mut heli = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 62542,
                enter_m: 0.0,
                exit_m: 500.0,
                pos_phys: [80.0, -20.0, 35.0],
                euler_rad: [0.0; 3],
                fov_deg: 15.0,
                zoom_or_lead: 0.0,
                near_clip: 0.5,
                mode: DlsTvCameraMode::Helicopter,
                track_player_car: true,
                is_helicopter: true,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        let hf = heli.evaluate(
            50.0,
            Vec3::new(0.0, -50.0, 0.0),
            Vec3::new(0.0, -20.0, 0.0),
            0.016,
        );
        assert!(
            (hf.eye_phys - Vec3::new(80.0, -20.0, 35.0)).length() < 1e-3,
            "M7: non-spline heli cam must stay at authored pos_phys, got {:?}",
            hf.eye_phys
        );

        // M8a: Knockable trackside cameraman (`flags & 0x1`) triggers tumble when car blasts past
        // at >= 16.67 m/s within 5 m with `dot(normalize(cam - car), vel_dir) < -0.7`.
        let mut kb = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 2002,
                enter_m: 0.0,
                exit_m: 200.0,
                pos_phys: [0.0, 0.0, 2.0],
                euler_rad: [0.0; 3],
                fov_deg: 55.0,
                zoom_or_lead: 0.0,
                near_clip: 0.5,
                mode: DlsTvCameraMode::TracksideFixed,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: true,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        // Slow pass (10 m/s < 16.67 m/s): must NOT knock down.
        let slow = kb.evaluate(10.0, Vec3::new(0.0, -3.0, 2.0), Vec3::new(0.0, -10.0, 0.0), 0.02);
        assert!(!slow.knocked_down);
        // High-speed pass (20 m/s, car just passed cam at y=-3 going -Y -> cam-car=(0,+3,0), dot=-1.0 < -0.7): knocks down!
        let hit = kb.evaluate(10.0, Vec3::new(0.0, -3.0, 2.0), Vec3::new(0.0, -20.0, 0.0), 0.02);
        assert!(hit.knocked_down, "M8: high-speed near pass must knock down flags&1 cameraman");
        let hit2 = kb.evaluate(11.0, Vec3::new(0.0, -5.0, 2.0), Vec3::new(0.0, -20.0, 0.0), 0.1);
        assert!(hit2.knocked_down);
        assert!(
            (hit2.target_render - slow.target_render).length() > 1e-3,
            "M8: knocked-down cameraman must tumble aim vector"
        );
        kb.reset();
        let after_reset = kb.evaluate(10.0, Vec3::new(0.0, -10.0, 2.0), Vec3::ZERO, 0.02);
        assert!(!after_reset.knocked_down);

        // M8b: Empty TV camera zone list must fall back to Chase Mode 1 (`RBR!0x0048a15b`) with
        // `near_clip == 1.0`.
        let mut empty = TracksideTvCameraController::from_zones(Vec::new(), false);
        let ef = empty.evaluate(10.0, Vec3::ZERO, Vec3::ZERO, 0.016);
        assert_eq!(ef.mode, DlsTvCameraMode::CutToChaseMode1);
        assert!((ef.near_clip - 1.0).abs() < 1e-4);

        // A6-O2-1 / A4 test strengthening: `CutToBackseatMode6` (`0xffff_fff1`) evaluates cleanly
        // through `TracksideTvCameraController::evaluate` and reports `is_car_cut() == true`.
        let mut backseat_tv = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 43_791,
                enter_m: 0.0,
                exit_m: 200.0,
                pos_phys: [0.0; 3],
                euler_rad: [0.0; 3],
                fov_deg: 55.0,
                zoom_or_lead: 0.0,
                near_clip: 1.0,
                mode: DlsTvCameraMode::CutToBackseatMode6,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        let bf = backseat_tv.evaluate(50.0, Vec3::new(0.0, -50.0, 0.0), Vec3::ZERO, 0.016);
        assert_eq!(bf.mode, DlsTvCameraMode::CutToBackseatMode6);
        assert!(bf.is_car_cut(), "CutToBackseatMode6 must report is_car_cut() == true");

        // A4-O4-1: TracksideFixed with |ex| > 45 deg (`track-69` cam 2263: [85.9, 0, 90] deg) must
        // map `up_render = phys_to_render(up_phys)` orthogonally without a 180-deg flip.
        let mut pitched_tv = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 2263,
                enter_m: 0.0,
                exit_m: 100.0,
                pos_phys: [10.0, 20.0, 5.0],
                euler_rad: [85.9_f32.to_radians(), 0.0, 90.0_f32.to_radians()],
                fov_deg: 50.0,
                zoom_or_lead: 0.0,
                near_clip: 0.5,
                mode: DlsTvCameraMode::TracksideFixed,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: false,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        let pf = pitched_tv.evaluate(10.0, Vec3::ZERO, Vec3::ZERO, 0.016);
        let fwd_r = (pf.target_render - pf.eye_render).normalize();
        assert!(
            fwd_r.dot(pf.up_render).abs() < 1e-4,
            "A4-O4-1: fwd_render and up_render must be orthogonal (dot={})",
            fwd_r.dot(pf.up_render)
        );

        // A4-O4-3: Real shipped `track-10_O.dls` evaluates authored `"Driveline"` `prop_kind == 12`
        // FOV zoom (`cam_id = 32024`: ~10.39 deg -> 40.0 deg across 6157.88..6269.68 m).
        let dls_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps/track-10_O.dls");
        if dls_path.is_file() {
            let dls = DlsFile::parse(&std::fs::read(&dls_path).unwrap()).unwrap();
            let dl = DrivelineTrack::from_samples(vec![
                crate::driveline::DrivelineSample {
                    distance_m: 0.0,
                    position: Vec3::ZERO,
                    tangent: Vec3::NEG_Y,
                },
                crate::driveline::DrivelineSample {
                    distance_m: 8000.0,
                    position: Vec3::new(0.0, -8000.0, 0.0),
                    tangent: Vec3::NEG_Y,
                },
            ]);
            let mut ctrl = TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);
            // Find any authored zone in `track-10_O.dls` that has a non-constant `prop_kind == 12` FOV channel.
            let zones = dls.tv_camera_zones();
            let fov_zone = zones
                .iter()
                .find(|z| {
                    ctrl.dls_anim.as_ref().is_some_and(|a| {
                        let lo = a.eval_fov_deg(z.cam_id, z.enter_m + 1.0);
                        let hi = a.eval_fov_deg(z.cam_id, (z.exit_m - 1.0).max(z.enter_m + 2.0));
                        matches!((lo, hi), (Some(a), Some(b)) if (a - b).abs() > 5.0)
                    })
                })
                .expect("track-10_O.dls must contain a prop_kind=12 FOV zoom zone");
            let d_start = fov_zone.enter_m + 1.0;
            let d_end = (fov_zone.exit_m - 1.0).max(d_start + 1.0);
            let f_start = ctrl.evaluate(d_start, Vec3::ZERO, Vec3::ZERO, 0.016);
            let f_end = ctrl.evaluate(d_end, Vec3::ZERO, Vec3::ZERO, 0.016);
            assert!(
                (f_start.fov_deg - f_end.fov_deg).abs() > 5.0,
                "A4-O4-3: authored prop_kind=12 FOV zoom must animate across zone {} (start={}, end={})",
                fov_zone.cam_id,
                f_start.fov_deg,
                f_end.fov_deg
            );
            // `A4-O4-3-TEST` / `A4-R4-BLK-1`: on `track-10_O.dls` `cam_id = 29818` also has an authored
            // `prop_kind == 4` spline arc-length channel animating `eye_render` — verify exact Hermite
            // spline position at `d_start` and confirm it diverges sharply from linear `sample_polyline`.
            let cam_node = dls
                .camera_nodes
                .iter()
                .find(|n| n.id == fov_zone.cam_id)
                .expect("cam node for fov_zone");
            let cam_spline = dls
                .camera_splines
                .iter()
                .find(|s| s.group_id == cam_node.path_group && s.spline_id == cam_node.path_spline)
                .expect("camera spline for fov_zone");
            let dl_set = dls
                .animation_sets
                .iter()
                .find(|s| s.name.eq_ignore_ascii_case("Driveline"))
                .expect("Driveline animation set");
            let pk4_ch = dl_set
                .property_channels
                .iter()
                .find(|c| c.target_id == fov_zone.cam_id && c.prop_kind == 4)
                .expect("authored prop_kind=4 spline channel on fov_zone");
            let expected_arc_m = pk4_ch.sample(d_start).expect("pk4 sample at d_start");
            let expected_start_eye =
                phys_to_render(Vec3::from(cam_spline.eval_at_distance(expected_arc_m).unwrap()));
            let u_start = ((d_start - fov_zone.enter_m) / (fov_zone.exit_m - fov_zone.enter_m)).clamp(0.0, 1.0);
            let fallback_poly_eye = phys_to_render(sample_polyline(&fov_zone.path_points_phys, u_start));
            assert!(
                (f_start.eye_render - expected_start_eye).length() < 0.5
                    && (f_start.eye_render - fallback_poly_eye).length() > 50.0,
                "A4-O4-3-TEST: prop_kind=4 must evaluate Hermite spline arc_m={expected_arc_m} (err={}, poly_gap={})",
                (f_start.eye_render - expected_start_eye).length(),
                (f_start.eye_render - fallback_poly_eye).length()
            );
            assert!(
                (f_start.eye_render - f_end.eye_render).length() > 1.0,
                "A4-O4-3-TEST: authored prop_kind=4 spline channel must animate eye_render across zone {} (delta={})",
                fov_zone.cam_id,
                (f_start.eye_render - f_end.eye_render).length()
            );
        }

        // `A4-O4-3-TEST` (shipped `.dls` real-asset checks for XYZ `prop_kind 1..=3` & animated targets):
        for (rel, expected_cam) in [
            ("../../out/rbr_game/Maps/track-68_M.dls", 2315u32),
            ("../../out/rbr_game/Maps/track-51_N.dls", 83292u32),
        ] {
            let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
            if p.is_file() {
                let dls = DlsFile::parse(&std::fs::read(&p).unwrap()).unwrap();
                let dl = DrivelineTrack::from_samples(vec![
                    crate::driveline::DrivelineSample {
                        distance_m: 0.0,
                        position: Vec3::ZERO,
                        tangent: Vec3::NEG_Y,
                    },
                    crate::driveline::DrivelineSample {
                        distance_m: 8000.0,
                        position: Vec3::new(0.0, -8000.0, 0.0),
                        tangent: Vec3::NEG_Y,
                    },
                ]);
                let mut ctrl = TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);
                let z = dls
                    .tv_camera_zones()
                    .into_iter()
                    .find(|z| z.cam_id == expected_cam)
                    .expect("expected authored animated-target zone");
                let d0 = z.enter_m;
                let d1 = if z.exit_m.is_finite() {
                    z.exit_m.max(d0 + 5.0)
                } else {
                    d0 + 200.0
                };
                let f0 = ctrl.evaluate(d0, Vec3::ZERO, Vec3::ZERO, 0.016);
                assert_eq!(f0.active_cam_id, expected_cam);
                let mut max_target_delta = 0.0f32;
                for s in 1..=16 {
                    let frac = s as f32 / 16.0;
                    let fs = ctrl.evaluate(d0 + (d1 - d0) * frac, Vec3::ZERO, Vec3::ZERO, 0.016);
                    if fs.active_cam_id == expected_cam {
                        max_target_delta =
                            max_target_delta.max((fs.target_render - f0.target_render).length());
                    }
                }
                assert!(
                    max_target_delta > 0.02,
                    "A4-O4-3-TEST: shipped {rel} cam {expected_cam} animated TracksideLookAtNode target must move across zone (max_delta={max_target_delta})"
                );
            }
        }

        // `A4-O4-3-TEST` (CI-safe synthetic DLS): discriminates `.rposition` overlap resolution,
        // `prop_kind == 4` spline arc-length `eye_render`, `prop_kind 1..=3` XYZ eye & target,
        // `prop_kind 5..=7` Euler orientation, `prop_kind == 12` FOV, and animated `TracksideLookAtNode`.
        use rbr_formats::dls::{
            DlsAnimId, DlsAnimationSet, DlsCameraCut, DlsCameraDescriptor, DlsCameraNode,
            DlsCameraSpline, DlsPropertyChannel, DlsPropertyKey, DlsSplineKey,
        };
        let lin_ch = |target_id: u32, prop_kind: u32, t0: f32, v0: f32, t1: f32, v1: f32| {
            DlsPropertyChannel {
                target_id,
                prop_kind,
                flags: 0,
                keys: vec![
                    DlsPropertyKey { ktype: 0x200, time: t0, value: v0, tangents: [0.0; 4] },
                    DlsPropertyKey { ktype: 0x200, time: t1, value: v1, tangents: [0.0; 4] },
                ],
            }
        };
        let synth_dls = DlsFile {
            major_version: 18,
            minor_version: 0,
            section_offsets: [-1; 10],
            strings: Vec::new(),
            animation_sets: vec![DlsAnimationSet {
                name: "Driveline".to_string(),
                anim_id_count: 5,
                anim_ids: [100u32, 101, 200, 300, 400]
                    .into_iter()
                    .map(|target_id| DlsAnimId { target_id, kind: 0 })
                    .collect(),
                pacenotes: Vec::new(),
                camera_cuts: vec![
                    // Overlapping zones `[0..100]` (`cam 100`) and `[20..100]` (`cam 101`):
                    // `.rposition` MUST select later-entered `cam 101` at `d = 50`!
                    DlsCameraCut { anim_idx: 0, distance_m: 0.0, is_exit: false },
                    DlsCameraCut { anim_idx: 0, distance_m: 100.0, is_exit: true },
                    DlsCameraCut { anim_idx: 1, distance_m: 20.0, is_exit: false },
                    DlsCameraCut { anim_idx: 1, distance_m: 100.0, is_exit: true },
                    // XYZ camera (`cam 200`, looking at animated target node `201`) over `[100..200]`
                    DlsCameraCut { anim_idx: 2, distance_m: 100.0, is_exit: false },
                    DlsCameraCut { anim_idx: 2, distance_m: 200.0, is_exit: true },
                    // Fixed Euler camera (`cam 300`, `target_id = 0` -> fixed Euler, `prop_kind 5..=7`) over `[200..300]`
                    DlsCameraCut { anim_idx: 3, distance_m: 200.0, is_exit: false },
                    DlsCameraCut { anim_idx: 3, distance_m: 300.0, is_exit: true },
                    // Partial-channel camera (`cam 400`, `target_id = 0`) over `[300..400]`:
                    // only `pk=1` (X) and `pk=7` (Z-yaw) animated -> static Y/Z & pitch/roll MUST stay intact!
                    DlsCameraCut { anim_idx: 4, distance_m: 300.0, is_exit: false },
                    DlsCameraCut { anim_idx: 4, distance_m: 400.0, is_exit: true },
                ],
                animation_triggers: Vec::new(),
                property_channels: vec![
                    // cam 101: reversed `prop_kind == 4` spline arc-length `50 -> 0 m` (diverges 50 m
                    // from linear `sample_polyline` fallback `0 -> 50 m`!) + `prop_kind == 12` FOV `20 -> 60 deg`
                    lin_ch(101, 4, 20.0, 50.0, 100.0, 0.0),
                    lin_ch(101, 12, 20.0, 20.0, 100.0, 60.0),
                    // cam 200: `prop_kind 1..=3` XYZ eye `(0,0,5) -> (30,-40,15)`
                    lin_ch(200, 1, 100.0, 0.0, 200.0, 30.0),
                    lin_ch(200, 2, 100.0, 0.0, 200.0, -40.0),
                    lin_ch(200, 3, 100.0, 5.0, 200.0, 15.0),
                    // target node 201: `prop_kind 1..=3` XYZ target `(5, -10, 1) -> (-15, -60, 4)`
                    lin_ch(201, 1, 100.0, 5.0, 200.0, -15.0),
                    lin_ch(201, 2, 100.0, -10.0, 200.0, -60.0),
                    lin_ch(201, 3, 100.0, 1.0, 200.0, 4.0),
                    // cam 300: `prop_kind 5..=7` Euler rotation `(0,0,0) -> (25, 15, 70)` deg
                    lin_ch(300, 5, 200.0, 0.0, 300.0, 25.0),
                    lin_ch(300, 6, 200.0, 0.0, 300.0, 15.0),
                    lin_ch(300, 7, 200.0, 0.0, 300.0, 70.0),
                    // cam 400: partial channels (`pk=1` X `10 -> 20`, `pk=7` yaw `0 -> 45` deg)
                    lin_ch(400, 1, 300.0, 10.0, 400.0, 20.0),
                    lin_ch(400, 7, 300.0, 0.0, 400.0, 45.0),
                ],
                far_clip_channel: None,
                triggers: Vec::new(),
                named_events: Vec::new(),
                spline_data_offset: 0,
            }],
            camera_splines: vec![DlsCameraSpline {
                group_id: 1,
                spline_id: 1,
                points_phys: vec![[0.0, 0.0, 5.0], [50.0, 0.0, 5.0]],
                keys: vec![
                    DlsSplineKey {
                        flags: 0x200,
                        pos_phys: [0.0, 0.0, 5.0],
                        in_tangent_phys: [0.0; 3],
                        out_tangent_phys: [0.0; 3],
                        cum_arc_len_m: 0.0,
                    },
                    DlsSplineKey {
                        flags: 0x200,
                        pos_phys: [50.0, 0.0, 5.0],
                        in_tangent_phys: [0.0; 3],
                        out_tangent_phys: [0.0; 3],
                        cum_arc_len_m: 50.0,
                    },
                ],
            }],
            camera_nodes: vec![
                DlsCameraNode { id: 100, sub_id: 0, path_group: 0, path_spline: 0, pos_phys: [0.0, 0.0, 2.0], euler_rad: [0.0; 3], extra: [0.0; 3], flags: 0 },
                DlsCameraNode { id: 101, sub_id: 0, path_group: 1, path_spline: 1, pos_phys: [0.0, 0.0, 5.0], euler_rad: [0.0; 3], extra: [0.0; 3], flags: 0 },
                DlsCameraNode { id: 200, sub_id: 0, path_group: 0, path_spline: 0, pos_phys: [0.0, 0.0, 5.0], euler_rad: [0.0; 3], extra: [0.0; 3], flags: 0 },
                DlsCameraNode { id: 201, sub_id: 0, path_group: 0, path_spline: 0, pos_phys: [5.0, -10.0, 1.0], euler_rad: [0.0; 3], extra: [0.0; 3], flags: 0 },
                DlsCameraNode { id: 300, sub_id: 0, path_group: 0, path_spline: 0, pos_phys: [0.0, -250.0, 5.0], euler_rad: [0.0; 3], extra: [0.0; 3], flags: 0 },
                DlsCameraNode { id: 400, sub_id: 0, path_group: 0, path_spline: 0, pos_phys: [10.0, -350.0, 7.0], euler_rad: [0.25, -0.30, 0.0], extra: [0.0; 3], flags: 0 },
            ],
            camera_descriptors: vec![
                DlsCameraDescriptor { cam_id: 100, target_id: u32::MAX, fov_deg: 50.0, zoom_or_lead: 0.0, flags: 0, param5: 0.0 },
                DlsCameraDescriptor { cam_id: 101, target_id: u32::MAX, fov_deg: 40.0, zoom_or_lead: 0.0, flags: 0, param5: 0.0 },
                DlsCameraDescriptor { cam_id: 200, target_id: 201, fov_deg: 45.0, zoom_or_lead: 0.0, flags: 0, param5: 0.0 },
                DlsCameraDescriptor { cam_id: 300, target_id: 0, fov_deg: 45.0, zoom_or_lead: 0.0, flags: 0, param5: 0.0 },
                DlsCameraDescriptor { cam_id: 400, target_id: 0, fov_deg: 45.0, zoom_or_lead: 0.0, flags: 0, param5: 0.0 },
            ],
            particle_emitters: Vec::new(),
            sound_emitters: Vec::new(),
            respawn_spheres: Vec::new(),
            stop_control_sphere: None,
            named_nodes: Vec::new(),
            school_exercise: None,
            acoustic_reflections: Default::default(),
        };
        let synth_dl = DrivelineTrack::from_samples(vec![
            crate::driveline::DrivelineSample { distance_m: 0.0, position: Vec3::ZERO, tangent: Vec3::NEG_Y },
            crate::driveline::DrivelineSample { distance_m: 400.0, position: Vec3::new(0.0, -400.0, 0.0), tangent: Vec3::NEG_Y },
        ]);
        let mut sctrl = TracksideTvCameraController::from_dls_or_driveline(Some(&synth_dls), &synth_dl);
        // 1. Overlapping zones -> `.rposition` picks cam 101; reversed `prop_kind == 4` moves
        //    `eye_render` from `(50,0,5)` to `(0.0625,0,5)` (49.9 m from `sample_polyline`),
        //    `prop_kind == 12` animates FOV `20 -> 60`.
        let s101_a = sctrl.evaluate(20.0, Vec3::ZERO, Vec3::ZERO, 0.016);
        let s101_b = sctrl.evaluate(99.9, Vec3::ZERO, Vec3::ZERO, 0.016);
        assert_eq!(s101_a.active_cam_id, 101, "A4-O4-3-TEST: .rposition must select overlapping later zone 101");
        assert_eq!(s101_b.active_cam_id, 101);
        assert!((s101_a.fov_deg - 20.0).abs() < 0.1 && (s101_b.fov_deg - 60.0).abs() < 0.2);
        assert!(
            (s101_a.eye_render - phys_to_render(Vec3::new(50.0, 0.0, 5.0))).length() < 1e-3
                && (s101_b.eye_render - phys_to_render(Vec3::new(0.0625, 0.0, 5.0))).length() < 1e-3,
            "A4-O4-3-TEST: reversed prop_kind=4 spline must evaluate (50,0,5)->(0.0625,0,5) (got a={:?}, b={:?})",
            s101_a.eye_render,
            s101_b.eye_render
        );
        // 2. `prop_kind 1..=3` XYZ camera eye AND animated `TracksideLookAtNode` target (`target_id = 201`):
        //    exact vector match discriminates every individual axis `pk = 1, 2, 3`.
        let s200_a = sctrl.evaluate(100.5, Vec3::ZERO, Vec3::ZERO, 0.016);
        let s200_b = sctrl.evaluate(199.5, Vec3::ZERO, Vec3::ZERO, 0.016);
        assert_eq!(s200_a.active_cam_id, 200);
        let f200 = 99.5_f32 / 100.0;
        let exp_s200_eye = phys_to_render(Vec3::new(30.0 * f200, -40.0 * f200, 5.0 + 10.0 * f200));
        let exp_s200_tgt = phys_to_render(Vec3::new(
            5.0 - 20.0 * f200,
            -10.0 - 50.0 * f200,
            1.0 + 3.0 * f200,
        ));
        assert!(
            (s200_b.eye_render - exp_s200_eye).length() < 1e-2,
            "A4-O4-3-TEST: prop_kind 1..=3 eye_render must match exact XYZ ({:?} vs {:?})",
            s200_b.eye_render,
            exp_s200_eye
        );
        assert!(
            (s200_b.target_render - exp_s200_tgt).length() < 1e-2,
            "A4-O4-3-TEST: animated TracksideLookAtNode target must match exact XYZ ({:?} vs {:?})",
            s200_b.target_render,
            exp_s200_tgt
        );
        // 3. `prop_kind 5..=7` Euler animation: exact `(dir, up)` match discriminates every
        //    individual Euler channel `pk = 5, 6, 7`.
        let s300_a = sctrl.evaluate(200.5, Vec3::ZERO, Vec3::ZERO, 0.016);
        let s300_b = sctrl.evaluate(299.5, Vec3::ZERO, Vec3::ZERO, 0.016);
        assert_eq!(s300_a.active_cam_id, 300);
        let dir_b = (s300_b.target_render - s300_b.eye_render).normalize();
        let f300 = 99.5_f32 / 100.0;
        let (exp_fwd_phys, exp_up_phys) = fixed_basis_from_euler([
            (25.0 * f300).to_radians(),
            (15.0 * f300).to_radians(),
            (70.0 * f300).to_radians(),
        ]);
        let exp_dir_b = phys_to_render(exp_fwd_phys).normalize();
        let exp_up_b = phys_to_render(exp_up_phys).normalize();
        assert!(
            (dir_b - exp_dir_b).length() < 1e-2 && (s300_b.up_render - exp_up_b).length() < 1e-2,
            "A4-O4-3-TEST: prop_kind 5..=7 must match exact fixed_basis_from_euler (dir_err={}, up_err={})",
            (dir_b - exp_dir_b).length(),
            (s300_b.up_render - exp_up_b).length()
        );
        // 4. Partial-channel preservation (`cam 400`): un-keyframed static `pos_phys` (`y=-350, z=7`)
        //    and non-zero `euler_rad` (`[0.25, -0.30, _]`) MUST stay intact alongside animated `pk=1, 7`.
        let s400 = sctrl.evaluate(350.0, Vec3::ZERO, Vec3::ZERO, 0.016);
        assert_eq!(s400.active_cam_id, 400);
        let exp_s400_eye = phys_to_render(Vec3::new(15.0, -350.0, 7.0));
        assert!(
            (s400.eye_render - exp_s400_eye).length() < 1e-3,
            "partial-channel cam 400 must preserve static Y/Z (-350, 7) with animated X=15: got {:?}",
            s400.eye_render
        );
        let (exp400_fwd, exp400_up) = fixed_basis_from_euler([0.25, -0.30, 22.5_f32.to_radians()]);
        let dir400 = (s400.target_render - s400.eye_render).normalize();
        assert!(
            (dir400 - phys_to_render(exp400_fwd).normalize()).length() < 1e-3
                && (s400.up_render - phys_to_render(exp400_up).normalize()).length() < 1e-3,
            "partial-channel cam 400 must preserve non-zero static pitch/roll [0.25, -0.30] with animated yaw"
        );
    }

    #[test]
    fn full_game_outer_r2_a4_5_knocked_down_tumble_parallel_transports_up_without_flip() {
        // A4-O2-5 (`RBR!0x004750a3..0x004750e5 -> 0x00473e30`): pitching `look_vec` across `+Z`
        // during knocked-down cameraman tumble must parallel-transport `last_up_phys` smoothly
        // (keeping `right = fwd x up` continuous without a 180-degree roll flip).
        let mut ctrl = TracksideTvCameraController::from_zones(
            vec![DlsTvCameraZone {
                cam_id: 10,
                enter_m: 0.0,
                exit_m: 100.0,
                pos_phys: [0.0, 0.0, 2.0],
                euler_rad: [0.0, 0.0, 0.0],
                fov_deg: 50.0,
                zoom_or_lead: 0.0,
                near_clip: 0.5,
                mode: DlsTvCameraMode::TracksideFixed,
                track_player_car: false,
                is_helicopter: false,
                is_knockable: true,
                target_pos_phys: None,
                path_points_phys: Vec::new(),
            }],
            true,
        );
        // Prime steady fixed zone (`last_up_phys = Vec3::Z`).
        let _ = ctrl.evaluate(10.0, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 0.016);
        ctrl.knockback[0].knocked_down = true;
        ctrl.knockback[0].timer = 0.0; // static look_vec override so we drive pitch across +Z deterministically
        ctrl.knockback[0].look_vec = Vec3::new(0.0, 0.707, 0.707);
        let f1 = ctrl.evaluate(10.0, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 0.016);
        let fwd1 = (f1.target_render - f1.eye_render).normalize();
        let right1 = fwd1.cross(f1.up_render).normalize();

        ctrl.knockback[0].look_vec = Vec3::new(0.0, -0.1, 0.995);
        let f2 = ctrl.evaluate(10.0, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 0.016);
        let fwd2 = (f2.target_render - f2.eye_render).normalize();
        let right2 = fwd2.cross(f2.up_render).normalize();

        assert!(
            right1.dot(right2) > 0.95,
            "A4-O2-5: pitching knocked-down camera across +Z must keep right vector continuous (dot={}, r1={:?}, r2={:?})",
            right1.dot(right2),
            right1,
            right2
        );
    }

    #[test]
    fn full_game_outer_r3_a4_3_follow_and_look_at_node_orthogonal_up_basis() {
        // A4-O3-3 (`RBR!0x00474f70..0x00475060 -> 0x00473e30`): `TracksideFollowCar` &
        // `TracksideLookAtNode` must build an orthonormal up vector perpendicular to `fwd`,
        // instead of emitting raw `Vec3::Y` even when pitched steeply up/down.
        for mode in [
            DlsTvCameraMode::TracksideFollowCar,
            DlsTvCameraMode::TracksideLookAtNode,
        ] {
            let mut ctrl = TracksideTvCameraController::from_zones(
                vec![DlsTvCameraZone {
                    cam_id: 20,
                    enter_m: 0.0,
                    exit_m: 100.0,
                    pos_phys: [0.0, 0.0, 20.0],
                    euler_rad: [0.0, 0.0, 0.0],
                    fov_deg: 50.0,
                    zoom_or_lead: 0.0,
                    near_clip: 0.5,
                    mode,
                    track_player_car: mode == DlsTvCameraMode::TracksideFollowCar,
                    is_helicopter: false,
                    is_knockable: false,
                    target_pos_phys: Some([0.0, 20.0, 0.0]),
                    path_points_phys: Vec::new(),
                }],
                false,
            );
            let shot = ctrl.evaluate(10.0, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 0.016);
            let fwd = (shot.target_render - shot.eye_render).normalize();
            let dot = fwd.dot(shot.up_render).abs();
            assert!(
                dot < 1e-4 && (shot.up_render.length() - 1.0).abs() < 1e-4,
                "A4-O3-3 ({mode:?}): up_render must be unit-length and orthogonal to fwd (dot={dot}, up={:?})",
                shot.up_render
            );
        }
    }
}
