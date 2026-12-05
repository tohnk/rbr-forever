//! Trackside broadcast TV camera controller driven by `.dls` authored camera zones
//! (`RBR!0x00479020`, `0x00475d40`) with automatic driveline fallback for BTB/RX stages.

use glam::Vec3;
use rbr_formats::dls::{DlsFile, DlsTvCameraZone};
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
    pub active_cam_id: u32,
    pub zone_index: usize,
    pub total_zones: usize,
    pub authored_dls: bool,
    /// True when the active `.dls` Section-3 TV camera descriptor has helicopter flag `flags & 0x2`
    /// (`RBR!0x0047a13b` -> `CSoundEffects::UpdateHeli` `0x004d5800`).
    pub is_helicopter: bool,
    /// True when the active camera tracks the player car (`RBR!0x00474ee0`, gating spectator siren).
    pub track_player_car: bool,
}

/// Evaluates trackside TV replay cameras along the stage driveline.
#[derive(Debug, Clone)]
pub struct TracksideTvCameraController {
    zones: Vec<DlsTvCameraZone>,
    authored_dls: bool,
    smoothed_target_phys: Option<Vec3>,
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
                    last_zone_idx: None,
                };
            }
        }
        let zones = synthesize_driveline_tv_cameras(driveline);
        Self {
            zones,
            authored_dls: false,
            smoothed_target_phys: None,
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
        self.last_zone_idx = None;
    }

    /// Evaluates the active trackside TV camera for the car at `(driveline_dist_m, car_pos_phys)`.
    ///
    /// Respects all three `.dls` camera target modes (`RBR!0x00479020`, `0x00475d40`):
    /// 1. `track_player_car` (`0xffff_fff0..=0xffff_fff2` / `0xffff_ffff`): broadcast pan + zoom.
    /// 2. `target_pos_phys = Some(pos)`: aims statically at the resolved authored target node.
    /// 3. Fixed-angle (`target_id == 0` / unresolved non-player target): aims statically along the
    ///    camera node's authored `euler_rad` orientation without car-tracking drift.
    ///
    /// Provenance: rbr_sse_non4gb:0x00479020, rbr_sse_non4gb:0x00475d40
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
                active_cam_id: 0,
                zone_index: 0,
                total_zones: 0,
                authored_dls: false,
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

        // Crane/dolly spline interpolation when the `.dls` node references a camera path spline.
        let eye_phys = if z.path_points_phys.len() >= 2 && z.exit_m.is_finite() && z.exit_m > z.enter_m
        {
            let u = ((driveline_dist_m - z.enter_m) / (z.exit_m - z.enter_m)).clamp(0.0, 1.0);
            sample_polyline(&z.path_points_phys, u)
        } else {
            Vec3::from(z.pos_phys)
        };

        let (target_phys, fov_deg) = if z.track_player_car {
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

            // Dynamic broadcast telephoto zoom: tighter FOV when car is far, wider as it passes.
            let dist_to_car = (target_phys - eye_phys).length();
            let zoom_factor =
                (z.zoom_or_lead.clamp(0.0, 0.65)) * ((dist_to_car - 18.0) / 90.0).clamp(0.0, 1.0);
            let fov_deg = (z.fov_deg * (1.0 - zoom_factor * 0.55)).clamp(10.0, 88.0);
            (target_phys, fov_deg)
        } else if let Some(target_node_pos) = z.target_pos_phys {
            self.smoothed_target_phys = None;
            (Vec3::from(target_node_pos), z.fov_deg.clamp(10.0, 88.0))
        } else {
            // Fixed-angle `.dls` camera (`target_id == 0`): aim strictly along authored orientation.
            self.smoothed_target_phys = None;
            let fwd_phys = fixed_forward_from_euler(z.euler_rad);
            (eye_phys + fwd_phys * 40.0, z.fov_deg.clamp(10.0, 88.0))
        };

        TvCameraFrame {
            eye_render: phys_to_render(eye_phys),
            target_render: phys_to_render(target_phys),
            eye_phys,
            fov_deg,
            active_cam_id: z.cam_id,
            zone_index: zone_idx,
            total_zones: self.zones.len(),
            authored_dls: self.authored_dls,
            is_helicopter: z.is_helicopter,
            track_player_car: z.track_player_car,
        }
    }
}

/// Converts a `.dls` `DlsCameraNode::euler_rad` orientation to a unit look direction in RBR
/// Physics RH Z-up coordinates (`Rz(-z) * Rx(-x) * Ry(-y) * +Y`, verified across shipped `.dls`).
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
    let rot = glam::Quat::from_rotation_z(-ez)
        * glam::Quat::from_rotation_x(-ex)
        * glam::Quat::from_rotation_y(-ey);
    (rot * Vec3::Y).normalize_or(Vec3::Y)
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
