//! Trackside broadcast TV camera controller driven by `.dls` authored camera zones
//! (`RBR!0x00479020`, `0x00475d40`) with automatic driveline fallback for BTB/RX stages.

use glam::Vec3;
use rbr_formats::dls::{DlsFile, DlsTvCameraMode, DlsTvCameraZone};
use rbr_physics::phys_to_render;

use crate::driveline::DrivelineTrack;

/// Evaluated trackside TV broadcast camera pose in `rbr-render` LH Y-up world space.
#[derive(Debug, Clone, Copy)]
pub struct TvCameraFrame {
    pub eye_render: Vec3,
    pub target_render: Vec3,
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
}

impl TvCameraFrame {
    /// True when this TV camera zone is an authored car-mounted cut sentinel (`-16/-15` onboard
    /// Mode 4 or `-14` chase Mode 1, `RBR!0x00474ee0`). Retail spectator sirens (`0x004d5d6f`)
    /// fire ONLY when `!is_car_cut()`.
    #[must_use]
    pub const fn is_car_cut(&self) -> bool {
        matches!(
            self.mode,
            DlsTvCameraMode::CutToOnboardMode4 | DlsTvCameraMode::CutToChaseMode1
        )
    }
}

/// Evaluates trackside TV replay cameras along the stage driveline.
#[derive(Debug, Clone)]
pub struct TracksideTvCameraController {
    zones: Vec<DlsTvCameraZone>,
    authored_dls: bool,
    smoothed_target_phys: Option<Vec3>,
    smoothed_eye_phys: Option<Vec3>,
    last_zone_idx: Option<usize>,
}

impl TracksideTvCameraController {
    /// Builds a TV camera controller from a classic/RSF `.dls` file, falling back to procedural
    /// driveline trackside cameras if the `.dls` has no authored TV camera zones.
    #[must_use]
    pub fn from_dls_or_driveline(dls: Option<&DlsFile>, driveline: &DrivelineTrack) -> Self {
        if let Some(dls) = dls {
            let zones = dls.tv_camera_zones();
            if !zones.is_empty() {
                return Self {
                    zones,
                    authored_dls: true,
                    smoothed_target_phys: None,
                    smoothed_eye_phys: None,
                    last_zone_idx: None,
                };
            }
        }
        let zones = synthesize_driveline_tv_cameras(driveline);
        Self::from_zones(zones, false)
    }

    /// Builds a TV camera controller directly from resolved `DlsTvCameraZone` records.
    #[must_use]
    pub fn from_zones(zones: Vec<DlsTvCameraZone>, authored_dls: bool) -> Self {
        Self {
            zones,
            authored_dls,
            smoothed_target_phys: None,
            smoothed_eye_phys: None,
            last_zone_idx: None,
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

    /// Resets smoothed aim state across stage restarts, recoveries, or replay seeks/wraps so the
    /// next `evaluate` snaps cleanly even if the car remains inside the same camera zone.
    pub fn reset(&mut self) {
        self.smoothed_target_phys = None;
        self.smoothed_eye_phys = None;
        self.last_zone_idx = None;
    }

    /// Evaluates the active trackside TV camera for the car at `(driveline_dist_m, car_pos_phys)`.
    ///
    /// Respects all `.dls` camera target modes (`RBR!0x00474ee0`, `0x00489f70`, `0x0049f6e0`):
    /// 1. `CutToOnboardMode4` (`-16`/`-15`) & `CutToChaseMode1` (`-14`): car-mounted cut overrides.
    /// 2. `Helicopter` (`-1` + helicopter flag): elevated aerial follow camera (`0x0049f6e0`).
    /// 3. `TracksideFollowCar` (`-1`): broadcast pan + telephoto zoom.
    /// 4. `TracksideLookAtNode` (`target_pos_phys = Some(pos)`): aims statically at authored target node.
    /// 5. `TracksideFixed` (`target_id == 0`): aims statically along authored `euler_rad`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00474ee0, rbr_sse_non4gb:0x00489f70, rbr_sse_non4gb:0x0049f6e0
    #[must_use]
    pub fn evaluate(
        &mut self,
        driveline_dist_m: f32,
        car_pos_phys: Vec3,
        car_vel_phys: Vec3,
        dt: f32,
    ) -> TvCameraFrame {
        if self.zones.is_empty() {
            let eye_phys = car_pos_phys + Vec3::new(10.0, 12.0, 4.5);
            return TvCameraFrame {
                eye_render: phys_to_render(eye_phys),
                target_render: phys_to_render(car_pos_phys + Vec3::new(0.0, 0.0, 0.8)),
                eye_phys,
                fov_deg: 55.0,
                near_clip: 0.15,
                active_cam_id: 0,
                zone_index: 0,
                total_zones: 0,
                authored_dls: false,
                mode: DlsTvCameraMode::TracksideFollowCar,
                is_helicopter: false,
                track_player_car: true,
            };
        }

        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };

        // Select the authored zone containing `driveline_dist_m`; if outside intervals, pick nearest.
        let zone_idx = self
            .zones
            .iter()
            .position(|z| driveline_dist_m >= z.enter_m && driveline_dist_m <= z.exit_m)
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
        let cut_switched = self.last_zone_idx != Some(zone_idx);
        self.last_zone_idx = Some(zone_idx);

        // Crane/dolly spline interpolation when the `.dls` node references a camera path spline,
        // or smooth aerial follow when `mode == DlsTvCameraMode::Helicopter` without a spline
        // (`RBR!0x0049f6e0` / `0x0049fbc0`).
        let mut eye_phys =
            if z.path_points_phys.len() >= 2 && z.exit_m.is_finite() && z.exit_m > z.enter_m {
                let u = ((driveline_dist_m - z.enter_m) / (z.exit_m - z.enter_m)).clamp(0.0, 1.0);
                sample_polyline(&z.path_points_phys, u)
            } else {
                Vec3::from(z.pos_phys)
            };

        if z.mode == DlsTvCameraMode::Helicopter && z.path_points_phys.len() < 2 {
            // Aerial helicopter camera follows the car smoothly from an elevated vantage derived
            // from the authored node's altitude above the road, keeping clear lateral standoff.
            let node_pos = Vec3::from(z.pos_phys);
            let node_rel = node_pos - car_pos_phys;
            let desired_height = node_rel.z.clamp(12.0, 45.0);
            let horiz = Vec3::new(node_rel.x, node_rel.y, 0.0);
            let desired_eye = if cut_switched || horiz.length() <= 65.0 {
                // While near the authored aerial node, hold its elevated side offset and glide with the car.
                let side_dir = horiz.normalize_or(Vec3::new(0.6, 0.8, 0.0));
                let standoff = horiz.length().clamp(16.0, 34.0);
                car_pos_phys + side_dir * standoff + Vec3::new(0.0, 0.0, desired_height)
            } else {
                let lead_xy = Vec3::new(car_vel_phys.x, car_vel_phys.y, 0.0) * 0.45;
                let dir = horiz.normalize_or(Vec3::new(0.6, 0.8, 0.0));
                car_pos_phys + lead_xy + dir * 24.0 + Vec3::new(0.0, 0.0, desired_height)
            };
            eye_phys = match self.smoothed_eye_phys {
                Some(prev)
                    if !cut_switched
                        && prev.is_finite()
                        && prev.distance_squared(desired_eye) <= 80.0 * 80.0 =>
                {
                    let alpha = 1.0 - (-dt * 2.8).exp();
                    prev.lerp(desired_eye, alpha)
                }
                _ => desired_eye,
            };
            self.smoothed_eye_phys = Some(eye_phys);
        } else {
            self.smoothed_eye_phys = None;
        }

        let (target_phys, fov_deg) = match z.mode {
            DlsTvCameraMode::TracksideFollowCar | DlsTvCameraMode::Helicopter => {
                // Subtle look-ahead + smooth broadcast pan damping; snap immediately on camera cut
                // or large position jump (> 25 m, e.g. same-zone restart/seek/teleport).
                let desired_target_phys =
                    car_pos_phys + Vec3::new(0.0, 0.0, 0.85) + car_vel_phys * 0.06;
                let target_phys = match self.smoothed_target_phys {
                    Some(prev)
                        if !cut_switched
                            && prev.is_finite()
                            && prev.distance_squared(desired_target_phys) <= 25.0 * 25.0 =>
                    {
                        let alpha = 1.0 - (-dt * 14.0).exp();
                        prev.lerp(desired_target_phys, alpha)
                    }
                    _ => desired_target_phys,
                };
                self.smoothed_target_phys = Some(target_phys);

                // Dynamic broadcast telephoto zoom applies to ground trackside pan cams (`TracksideFollowCar`);
                // helicopter cameras (`RBR!0x0049f6e0`) keep their authored aerial lens FOV.
                let fov_deg = if z.mode == DlsTvCameraMode::TracksideFollowCar {
                    let dist_to_car = (target_phys - eye_phys).length();
                    let zoom_factor = (z.zoom_or_lead.clamp(0.0, 0.65))
                        * ((dist_to_car - 18.0) / 90.0).clamp(0.0, 1.0);
                    (z.fov_deg * (1.0 - zoom_factor * 0.55)).clamp(10.0, 88.0)
                } else {
                    z.fov_deg.clamp(10.0, 88.0)
                };
                (target_phys, fov_deg)
            }
            DlsTvCameraMode::CutToOnboardMode4 | DlsTvCameraMode::CutToChaseMode1 => {
                // Car-mounted cut sentinel (`-16/-15` onboard Mode 4, `-14` chase Mode 1): viewer
                // replaces the camera pose directly from the live/replay car mount; supply a sane
                // car-tracking fallback pose for headless callers.
                self.smoothed_target_phys = None;
                (
                    car_pos_phys + Vec3::new(0.0, 0.0, 0.85),
                    z.fov_deg.clamp(10.0, 88.0),
                )
            }
            DlsTvCameraMode::TracksideLookAtNode => {
                self.smoothed_target_phys = None;
                let target = z.target_pos_phys.map_or_else(
                    || eye_phys + fixed_forward_from_euler(z.euler_rad) * 40.0,
                    Vec3::from,
                );
                (target, z.fov_deg.clamp(10.0, 88.0))
            }
            DlsTvCameraMode::TracksideFixed => {
                // Fixed-angle `.dls` camera (`target_id == 0`): aim strictly along authored orientation.
                self.smoothed_target_phys = None;
                let fwd_phys = fixed_forward_from_euler(z.euler_rad);
                (eye_phys + fwd_phys * 40.0, z.fov_deg.clamp(10.0, 88.0))
            }
        };

        TvCameraFrame {
            eye_render: phys_to_render(eye_phys),
            target_render: phys_to_render(target_phys),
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
        }
    }
}

/// Converts a `.dls` `DlsCameraNode::euler_rad` orientation to a unit look direction in RBR
/// Physics RH Z-up coordinates (`RBR!0x00474420` `Rx(-ex)*Ry(-ey)*Rz(-ez)` Row 1 Forward, `Audit C L8`).
fn fixed_forward_from_euler(euler_rad: [f32; 3]) -> Vec3 {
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
    Vec3::new(sz * cx - cz * sx * sy, cz * cx + sz * sx * sy, -sx * cy).normalize_or(Vec3::Y)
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
            zoom_or_lead: 0.30,
            near_clip: 0.15,
            mode: rbr_formats::dls::DlsTvCameraMode::TracksideFollowCar,
            track_player_car: true,
            is_helicopter: false,
            target_pos_phys: None,
            path_points_phys: Vec::new(),
        });
    }
    zones
}
