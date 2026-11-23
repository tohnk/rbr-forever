//! Left-handed Y-up camera with reversed-Z perspective projection matching RBR / D3D9 & `wgpu`.

use glam::{Mat4, Vec3, Vec4};

use crate::scene::StageStartPose;

/// Near clip plane in metres.
pub const NEAR_PLANE: f32 = 0.15;
/// Far clip plane in metres (covers full rally stage + superbowl horizon).
pub const FAR_PLANE: f32 = 12_000.0;
/// Reversed-Z depth buffer clear value (`0.0` = far plane, `1.0` = near plane).
pub const DEPTH_CLEAR: f32 = 0.0;

/// Built-in deterministic camera views derived from stage start pose & car placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraPreset {
    /// Standing just behind and above the start line looking down the stage.
    Start,
    /// Low rally chase camera directly behind the car.
    Chase,
    /// Elevated 3/4 trackside overview showing stage terrain, road, foliage, and car.
    Overview,
    /// Close-up front-quarter hero shot of the car on the road.
    Car,
}

impl CameraPreset {
    #[must_use]
    pub fn from_str_opt(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "start" => Some(Self::Start),
            "chase" => Some(Self::Chase),
            "overview" => Some(Self::Overview),
            "car" | "hero" => Some(Self::Car),
            _ => None,
        }
    }
}

/// Interactive / deterministic 3D camera in RBR's left-handed Y-up world coordinates.
#[derive(Debug, Clone, Copy)]
pub struct Camera {
    pub eye: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    /// Horizontal field of view in degrees.
    pub fov_x_deg: f32,
}

impl Camera {
    /// Builds a camera looking from `eye` toward `target`.
    #[must_use]
    pub fn look_at(eye: Vec3, target: Vec3, fov_x_deg: f32) -> Self {
        let dir = (target - eye).normalize_or(Vec3::Z);
        let pitch = dir.y.clamp(-0.999, 0.999).asin();
        let yaw = dir.x.atan2(dir.z);
        Self {
            eye,
            yaw,
            pitch,
            fov_x_deg,
        }
    }

    /// Computes a deterministic preset camera relative to the stage start pose.
    #[must_use]
    pub fn from_preset(preset: CameraPreset, start: StageStartPose) -> Self {
        let fwd = Vec3::new(start.forward.x, 0.0, start.forward.z).normalize_or(Vec3::Z);
        // Left-handed Y-up: right = up × forward
        let right = Vec3::Y.cross(fwd).normalize_or(Vec3::X);
        let pos = start.position;

        match preset {
            CameraPreset::Start => {
                let eye = pos - fwd * 7.2 + Vec3::Y * 2.5 + right * 0.4;
                let target = pos + fwd * 18.0 + Vec3::Y * 1.1;
                Self::look_at(eye, target, 62.0)
            }
            CameraPreset::Chase => {
                let eye = pos - fwd * 5.8 + Vec3::Y * 2.1;
                let target = pos + fwd * 8.0 + Vec3::Y * 0.9;
                Self::look_at(eye, target, 65.0)
            }
            CameraPreset::Overview => {
                let eye = pos - fwd * 22.0 + right * 18.0 + Vec3::Y * 14.0;
                let target = pos + fwd * 14.0 + Vec3::Y * 1.0;
                Self::look_at(eye, target, 58.0)
            }
            CameraPreset::Car => {
                // Front-left 3/4 hero shot framing the entire car nose-to-tail on the road.
                let eye = pos + fwd * 5.4 - right * 3.5 + Vec3::Y * 1.45;
                let target = pos + fwd * 0.4 + Vec3::Y * 0.68;
                Self::look_at(eye, target, 52.0)
            }
        }
    }

    /// Unit forward vector in left-handed Y-up space.
    #[must_use]
    pub fn forward(&self) -> Vec3 {
        let cp = self.pitch.cos();
        Vec3::new(self.yaw.sin() * cp, self.pitch.sin(), self.yaw.cos() * cp).normalize_or(Vec3::Z)
    }

    /// Unit right vector in left-handed Y-up space (`Y × forward`).
    #[must_use]
    pub fn right(&self) -> Vec3 {
        Vec3::Y.cross(self.forward()).normalize_or(Vec3::X)
    }

    /// Left-handed view matrix.
    #[must_use]
    pub fn view_matrix(&self) -> Mat4 {
        Mat4::look_to_lh(self.eye, self.forward(), Vec3::Y)
    }

    /// Reversed-Z left-handed perspective projection (`1.0` at near, `0.0` at far).
    #[must_use]
    pub fn projection_matrix(&self, aspect: f32) -> Mat4 {
        let aspect = aspect.max(0.01);
        let fov_x = self.fov_x_deg.to_radians();
        let fov_y = 2.0 * ((fov_x * 0.5).tan() / aspect).atan();
        // Swapping near & far in `perspective_lh` produces exact D3D/wgpu reversed-Z (`z in 0..1`).
        Mat4::perspective_lh(fov_y, aspect, FAR_PLANE, NEAR_PLANE)
    }

    /// Combined view-projection matrix.
    #[must_use]
    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        self.projection_matrix(aspect) * self.view_matrix()
    }
}

/// Six normalized inward-pointing clip planes `(nx, ny, nz, d)` where `n·p + d >= 0` is inside.
#[derive(Debug, Clone, Copy)]
pub struct FrustumPlanes {
    /// Order: `[left, right, bottom, top, plane_z0, plane_zw]`.
    pub planes: [Vec4; 6],
}

impl FrustumPlanes {
    /// Extracts the 6 frustum planes from a WebGPU / Metal `[0, 1]` clip-space view-projection
    /// matrix (valid for both reversed-Z perspective and standard `[0, 1]` orthographic cascades).
    #[must_use]
    pub fn from_view_proj_01(vp: Mat4) -> Self {
        let r0 = vp.row(0);
        let r1 = vp.row(1);
        let r2 = vp.row(2);
        let r3 = vp.row(3);
        let raw = [
            r3 + r0, // left:   x >= -w
            r3 - r0, // right:  x <=  w
            r3 + r1, // bottom: y >= -w
            r3 - r1, // top:    y <=  w
            r2,      // z >= 0 (far in reversed-Z, near in standard ortho)
            r3 - r2, // z <= w (near in reversed-Z, far in standard ortho)
        ];
        let mut planes = [Vec4::ZERO; 6];
        for (dst, p) in planes.iter_mut().zip(raw) {
            let len = Vec3::new(p.x, p.y, p.z).length();
            *dst = if len > 1e-8 { p / len } else { p };
        }
        Self { planes }
    }

    /// Exact Gribb-Hartmann frustum planes for a reversed-Z perspective `view_proj`.
    #[must_use]
    pub fn from_reversed_z_view_proj(vp: Mat4) -> Self {
        Self::from_view_proj_01(vp)
    }

    /// Exact Gribb-Hartmann frustum planes for a `[0, 1]` orthographic shadow cascade `view_proj`.
    #[must_use]
    pub fn from_standard_ortho_view_proj(vp: Mat4) -> Self {
        Self::from_view_proj_01(vp)
    }

    /// Conservative AABB-vs-frustum overlap test using the positive-vertex (p-vertex) rule.
    /// Returns `false` only when the entire AABB lies strictly outside at least one clip plane.
    #[must_use]
    pub fn intersects_aabb(&self, min: Vec3, max: Vec3) -> bool {
        for p in &self.planes {
            let px = if p.x >= 0.0 { max.x } else { min.x };
            let py = if p.y >= 0.0 { max.y } else { min.y };
            let pz = if p.z >= 0.0 { max.z } else { min.z };
            if p.x * px + p.y * py + p.z * pz + p.w < 0.0 {
                return false;
            }
        }
        true
    }
}

/// Squared Euclidean distance from `point` to the closest point on the AABB `[min, max]`.
/// Returns `0.0` when `point` lies inside the box.
#[must_use]
pub fn aabb_distance_sq(point: Vec3, min: Vec3, max: Vec3) -> f32 {
    let clamped = point.clamp(min, max);
    (point - clamped).length_squared()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reversed_z_maps_near_to_one_and_far_to_zero() {
        let cam = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0);
        let vp = cam.view_projection(16.0 / 9.0);
        let p_near = vp.project_point3(Vec3::new(0.0, 0.0, NEAR_PLANE));
        let p_far = vp.project_point3(Vec3::new(0.0, 0.0, FAR_PLANE));
        assert!((p_near.z - 1.0).abs() < 1e-4, "near z={}", p_near.z);
        assert!(p_far.z.abs() < 1e-4, "far z={}", p_far.z);
    }

    #[test]
    fn frustum_culling_classifies_boxes_accurately_for_reversed_z_and_ortho() {
        let cam = Camera::look_at(Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 2.0, 10.0), 60.0);
        let vp = cam.view_projection(16.0 / 9.0);
        let fr = FrustumPlanes::from_reversed_z_view_proj(vp);

        // Inside ahead of camera
        assert!(fr.intersects_aabb(Vec3::new(-1.0, 1.0, 10.0), Vec3::new(1.0, 3.0, 12.0)));
        // Straddling the right clip plane
        assert!(fr.intersects_aabb(Vec3::new(4.0, 1.0, 10.0), Vec3::new(20.0, 3.0, 12.0)));
        // Strictly behind camera
        assert!(!fr.intersects_aabb(Vec3::new(-2.0, 0.0, -20.0), Vec3::new(2.0, 4.0, -5.0)));
        // Strictly to the far left outside FOV
        assert!(!fr.intersects_aabb(Vec3::new(-50.0, 0.0, 10.0), Vec3::new(-30.0, 4.0, 12.0)));
        // Strictly above top plane
        assert!(!fr.intersects_aabb(Vec3::new(-1.0, 40.0, 10.0), Vec3::new(1.0, 50.0, 12.0)));
        // Strictly beyond far plane
        assert!(!fr.intersects_aabb(
            Vec3::new(-1.0, 0.0, FAR_PLANE + 100.0),
            Vec3::new(1.0, 5.0, FAR_PLANE + 200.0)
        ));

        // Standard orthographic shadow frustum
        let ortho_vp = Mat4::orthographic_lh(-25.0, 25.0, -25.0, 25.0, 1.0, 200.0)
            * Mat4::look_to_lh(Vec3::ZERO, Vec3::Z, Vec3::Y);
        let ofr = FrustumPlanes::from_standard_ortho_view_proj(ortho_vp);
        assert!(ofr.intersects_aabb(Vec3::new(-5.0, -5.0, 50.0), Vec3::new(5.0, 5.0, 60.0)));
        assert!(!ofr.intersects_aabb(Vec3::new(30.0, -5.0, 50.0), Vec3::new(40.0, 5.0, 60.0)));
        assert!(!ofr.intersects_aabb(Vec3::new(-5.0, -5.0, 210.0), Vec3::new(5.0, 5.0, 230.0)));

        // Closest-point AABB distance
        assert_eq!(aabb_distance_sq(Vec3::ZERO, Vec3::splat(-1.0), Vec3::splat(1.0)), 0.0);
        assert!((aabb_distance_sq(Vec3::new(4.0, 0.0, 0.0), Vec3::splat(-1.0), Vec3::splat(1.0)) - 9.0).abs() < 1e-5);
    }
}
