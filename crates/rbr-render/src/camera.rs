//! Left-handed Y-up camera with reversed-Z perspective projection matching RBR / D3D9 & `wgpu`.
//!
//! Provenance: hedgehog3d_dll:0x100142d0, hedgehog3d_dll:0x10066dc0, ngp_dll:0x10073f50, ngp_dll:0x100f1e90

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
    /// World-space reference up vector (defaults to `Vec3::Y` for horizon-level cameras; car-mounted
    /// cameras supply transformed car-body up so the view rolls with the chassis).
    pub up: Vec3,
    /// Horizontal field of view in degrees.
    pub fov_x_deg: f32,
    /// Near clip plane in metres (floored at `0.1 m` with no upper cap per `HedgeHog3D.dll!0x10066dc8`).
    pub near_plane: f32,
    /// Far clip plane in metres (clamped to `[250.0, FAR_PLANE]`, modulated by DLS `prop_kind == 16`).
    pub far_plane: f32,
    /// Optional orthonormal LH Y-up basis `[right, up, forward]` bypassing Euler zenith clamping
    /// for 3-DOF rolled/inverted cameras (e.g., `DirectorsCut.dll` camera matrices).
    explicit_basis: Option<[Vec3; 3]>,
}

impl Camera {
    /// Builds a horizon-level camera looking from `eye` toward `target`.
    #[must_use]
    pub fn look_at(eye: Vec3, target: Vec3, fov_x_deg: f32) -> Self {
        Self::look_at_with_up(eye, target, Vec3::Y, fov_x_deg)
    }

    /// Builds a camera looking from `eye` toward `target` with explicit world-space reference `up`.
    #[must_use]
    pub fn look_at_with_up(eye: Vec3, target: Vec3, up: Vec3, fov_x_deg: f32) -> Self {
        let dir = (target - eye).normalize_or(Vec3::Z);
        let pitch = dir.y.clamp(-0.999, 0.999).asin();
        let yaw = dir.x.atan2(dir.z);
        let safe_up = if up.is_finite() && up.length_squared() > 1e-8 {
            up.normalize()
        } else {
            Vec3::Y
        };
        Self {
            eye,
            yaw,
            pitch,
            up: safe_up,
            fov_x_deg,
            near_plane: NEAR_PLANE,
            far_plane: FAR_PLANE,
            explicit_basis: None,
        }
    }

    /// Builds a camera from an explicit orthonormal LH Y-up basis `(right, up, forward)` without
    /// clamping zenith/nadir pitch (used by `DirectorsCut.dll` 3×3 camera matrices).
    #[must_use]
    pub fn from_basis(
        eye: Vec3,
        right: Vec3,
        up: Vec3,
        fwd: Vec3,
        fov_x_deg: f32,
        near_plane: f32,
    ) -> Self {
        let f = if fwd.is_finite() && fwd.length_squared() > 1e-8 {
            fwd.normalize()
        } else {
            Vec3::Z
        };
        let u_hint = if up.is_finite() && up.length_squared() > 1e-8 {
            up.normalize()
        } else {
            Vec3::Y
        };
        let r_cand = if right.is_finite() && right.length_squared() > 1e-8 {
            right.normalize()
        } else {
            u_hint.cross(f).normalize_or(Vec3::X)
        };
        // Enforce orthonormal LH basis (`up × forward = right`, `forward × right = up`).
        let r = r_cand.normalize_or(Vec3::X);
        let u = f.cross(r).normalize_or(u_hint);
        let r = u.cross(f).normalize_or(r);
        let pitch = f.y.clamp(-1.0, 1.0).asin();
        let yaw = f.x.atan2(f.z);
        Self {
            eye: if eye.is_finite() { eye } else { Vec3::ZERO },
            yaw,
            pitch,
            up: u,
            fov_x_deg: if fov_x_deg.is_finite() {
                fov_x_deg.clamp(0.5, 179.0)
            } else {
                60.0
            },
            near_plane: if near_plane.is_finite() {
                near_plane.max(0.01)
            } else {
                NEAR_PLANE
            },
            far_plane: FAR_PLANE,
            explicit_basis: Some([r, u, f]),
        }
    }

    /// Clears any explicit 3-DOF orthonormal camera basis set via [`Self::from_basis`], returning
    /// the camera to yaw/pitch + `up` orientation.
    pub fn clear_explicit_basis(&mut self) {
        self.explicit_basis = None;
    }

    /// Returns `true` when this camera is driven by an explicit 3-DOF orthonormal basis.
    #[must_use]
    pub const fn has_explicit_basis(&self) -> bool {
        self.explicit_basis.is_some()
    }

    /// Retail Mode 9 Top-Down Overview camera (`RBR!0x00485090`):
    /// `eye = target + (0, cam_radius * 10.0, 0.1)` in LH Y-up render space, `fov = 45°`, `near = 1.0 m`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00485090
    #[must_use]
    pub fn top_down_overview(target_render: Vec3, cam_radius_m: f32) -> Self {
        let r = if cam_radius_m.is_finite() {
            cam_radius_m.clamp(3.0, 7.0)
        } else {
            4.4
        };
        let eye = target_render + Vec3::new(0.0, r * 10.0, 0.1);
        Self::look_at(eye, target_render, 45.0).with_near_plane(1.0)
    }

    /// Retail Mode 11 Driveline Intro Fly-In camera (`RBR!0x00488690`):
    /// raises `eye` by `+2.0 m` Y, offsets aim target by `-aim_y_offset_m` Y (matching `0x00486530`
    /// signed law-of-sines offset), and sets `near = 0.8 m`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00488690, rbr_sse_non4gb:0x00486530
    #[must_use]
    pub fn driveline_fly_in(
        eye_render: Vec3,
        target_render: Vec3,
        aim_y_offset_m: f32,
        fov_x_deg: f32,
    ) -> Self {
        let aim_off = if aim_y_offset_m.is_finite() {
            aim_y_offset_m
        } else {
            -0.84
        };
        Self::look_at(
            eye_render + Vec3::Y * 2.0,
            target_render + Vec3::Y * (-aim_off),
            fov_x_deg,
        )
        .with_near_plane(0.8)
    }

    /// Retail Rally School TV preview-window cutout framing offset (`RBR!0x00486af0`):
    /// given normalized viewport cutout `[x, y, w, h]` in `[0, 1]` (top-left origin), rotates camera
    /// yaw and pitch so the target shifts smoothly into the unobstructed preview window center.
    ///
    /// Provenance: rbr_sse_non4gb:0x00486af0
    #[must_use]
    pub fn apply_viewport_cutout_offset(&self, cutout_norm_rect: [f32; 4], aspect: f32) -> Self {
        if !cutout_norm_rect.iter().all(|v| v.is_finite()) {
            return *self;
        }
        let cx = (cutout_norm_rect[0] + 0.5 * cutout_norm_rect[2]).clamp(0.0, 1.0);
        let cy = (cutout_norm_rect[1] + 0.5 * cutout_norm_rect[3]).clamp(0.0, 1.0);
        let norm_x = cx - 0.5;
        let norm_y = cy - 0.5;
        let safe_aspect = if aspect.is_finite() && aspect > 0.2 {
            aspect.clamp(0.5, 4.0)
        } else {
            4.0 / 3.0
        };
        let fov_x_rad = self.fov_x_deg.clamp(20.0, 120.0).to_radians();
        let fov_y_rad = 2.0 * ((fov_x_rad * 0.5).tan() / safe_aspect).atan();
        // Shifting target RIGHT (+norm_x in screen) rotates camera LEFT (-yaw);
        // shifting target DOWN (+norm_y in screen) rotates camera UP (+pitch).
        let mut out = *self;
        out.yaw -= norm_x * fov_x_rad;
        out.pitch = (out.pitch + norm_y * fov_y_rad).clamp(-1.45, 1.45);
        out
    }

    /// Returns this camera with a custom near clip plane (`HedgeHog3D.dll!0x10066dc8` `A5-O4-1`:
    /// `max(near, 0.1)` with zero upper cap; NaN/Inf falls back to `NEAR_PLANE`).
    #[must_use]
    pub fn with_near_plane(mut self, near_plane: f32) -> Self {
        self.near_plane = if near_plane.is_finite() {
            near_plane.max(0.1)
        } else {
            NEAR_PLANE
        };
        self
    }

    /// Effective sanitized near clip plane in metres (`>= 0.01` for explicit-basis cameras such as
    /// `DirectorsCut` `0x101013b8`, `>= 0.1` for standard RBR cameras per `HedgeHog3D.dll!0x10066dc8`).
    #[must_use]
    pub fn effective_near_plane(&self) -> f32 {
        let floor = if self.explicit_basis.is_some() {
            0.01
        } else {
            0.1
        };
        if self.near_plane.is_finite() {
            self.near_plane.max(floor)
        } else {
            NEAR_PLANE
        }
    }

    /// Returns this camera with a custom far clip plane (clamped safely to `[250.0, FAR_PLANE]`).
    #[must_use]
    pub fn with_far_plane(mut self, far_plane: f32) -> Self {
        self.far_plane = if far_plane.is_finite() {
            far_plane.clamp(250.0, FAR_PLANE)
        } else {
            FAR_PLANE
        };
        self
    }

    /// Effective sanitized far clip plane in metres (`[250.0, FAR_PLANE]`).
    #[must_use]
    pub fn effective_far_plane(&self) -> f32 {
        if self.far_plane.is_finite() {
            self.far_plane.clamp(250.0, FAR_PLANE)
        } else {
            FAR_PLANE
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
        if let Some([_, _, f]) = self.explicit_basis {
            return f;
        }
        let cp = self.pitch.cos();
        Vec3::new(self.yaw.sin() * cp, self.pitch.sin(), self.yaw.cos() * cp).normalize_or(Vec3::Z)
    }

    /// Unit right vector in left-handed Y-up space (`up × forward`), honoring camera roll.
    #[must_use]
    pub fn right(&self) -> Vec3 {
        if let Some([r, _, _]) = self.explicit_basis {
            return r;
        }
        let fwd = self.forward();
        let ref_up = if self.up.is_finite() && self.up.length_squared() > 1e-8 {
            self.up.normalize()
        } else {
            Vec3::Y
        };
        let r = ref_up.cross(fwd);
        if r.length_squared() > 1e-8 {
            return r.normalize();
        }
        let fallback = Vec3::Y.cross(fwd);
        if fallback.length_squared() > 1e-8 {
            fallback.normalize()
        } else {
            Vec3::X.cross(fwd).normalize_or(Vec3::X)
        }
    }

    /// Orthonormal camera up vector in left-handed space (`forward × right`).
    #[must_use]
    pub fn up_vector(&self) -> Vec3 {
        if let Some([_, u, _]) = self.explicit_basis {
            return u;
        }
        let fwd = self.forward();
        let right = self.right();
        fwd.cross(right).normalize_or(Vec3::Y)
    }

    /// Left-handed view matrix honoring `self.up` roll.
    #[must_use]
    pub fn view_matrix(&self) -> Mat4 {
        if let Some([r, u, f]) = self.explicit_basis {
            return Mat4::from_cols(
                Vec4::new(r.x, u.x, f.x, 0.0),
                Vec4::new(r.y, u.y, f.y, 0.0),
                Vec4::new(r.z, u.z, f.z, 0.0),
                Vec4::new(-r.dot(self.eye), -u.dot(self.eye), -f.dot(self.eye), 1.0),
            );
        }
        Mat4::look_to_lh(self.eye, self.forward(), self.up_vector())
    }

    /// Reversed-Z left-handed perspective projection (`1.0` at near, `0.0` at far).
    #[must_use]
    pub fn projection_matrix(&self, aspect: f32) -> Mat4 {
        let aspect = if aspect.is_finite() {
            aspect.clamp(0.01, 100.0)
        } else {
            16.0 / 9.0
        };
        let fov_x_deg = if self.fov_x_deg.is_finite() {
            self.fov_x_deg.clamp(0.5, 179.0)
        } else {
            60.0
        };
        let fov_x = fov_x_deg.to_radians();
        let fov_y = (2.0 * ((fov_x * 0.5).tan() / aspect).atan()).clamp(0.01, std::f32::consts::PI - 0.01);
        // Swapping near & far in `perspective_lh` produces exact D3D/wgpu reversed-Z (`z in 0..1`).
        Mat4::perspective_lh(fov_y, aspect, self.effective_far_plane(), self.effective_near_plane())
    }

    /// Reversed-Z left-handed off-axis perspective projection (`1.0` at `near`, `0.0` at `far`).
    ///
    /// Maps view-space `[left, right] × [bottom, top]` at `z = +near` to NDC `[-1, +1] × [-1, +1]`.
    /// Shared by `openRBRTriples` asymmetric monitor frustums and `openRBRVR` stereo eye tangents.
    #[must_use]
    pub fn reversed_z_perspective_off_axis(
        left: f32,
        right: f32,
        bottom: f32,
        top: f32,
        near: f32,
        far: f32,
    ) -> Mat4 {
        let n = if near.is_finite() {
            near.max(0.005)
        } else {
            NEAR_PLANE
        };
        let f = if far.is_finite() {
            far.max(n + 1.0)
        } else {
            FAR_PLANE
        };
        let w = right - left;
        let h = top - bottom;
        if !w.is_finite() || !h.is_finite() || w.abs() < 1e-6 || h.abs() < 1e-6 {
            return Mat4::perspective_lh(60.0f32.to_radians(), 16.0 / 9.0, f, n);
        }
        let inv_w = 1.0 / w;
        let inv_h = 1.0 / h;
        let inv_fn = 1.0 / (f - n);
        // Column-major LH `+Z`-forward (`w_clip = +z`):
        //   x_ndc = (2n/(r-l))*(x/z) - (r+l)/(r-l)
        //   y_ndc = (2n/(t-b))*(y/z) - (t+b)/(t-b)
        //   z_ndc = (-n/(f-n)) + (n*f/(f-n))/z   =>  z=n -> 1.0,  z=f -> 0.0
        Mat4::from_cols(
            Vec4::new(2.0 * n * inv_w, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 2.0 * n * inv_h, 0.0, 0.0),
            Vec4::new(-(right + left) * inv_w, -(top + bottom) * inv_h, -n * inv_fn, 1.0),
            Vec4::new(0.0, 0.0, n * f * inv_fn, 0.0),
        )
    }

    /// Reversed-Z left-handed perspective projection built directly from asymmetric FOV tangents
    /// (`tan_left < tan_right`, `tan_down < tan_up`, e.g. OpenXR `tan(angleLeft/Right/Down/Up)`).
    #[must_use]
    pub fn reversed_z_perspective_from_tangents(
        tan_left: f32,
        tan_right: f32,
        tan_down: f32,
        tan_up: f32,
        near: f32,
        far: f32,
    ) -> Mat4 {
        let n = if near.is_finite() {
            near.max(0.005)
        } else {
            NEAR_PLANE
        };
        Self::reversed_z_perspective_off_axis(
            tan_left * n,
            tan_right * n,
            tan_down * n,
            tan_up * n,
            n,
            far,
        )
    }

    /// Rotates the camera orientation around its orthonormal local up vector (`self.up_vector()`).
    /// Positive `yaw_right_rad` turns the view RIGHT (`+self.right()`), negative turns LEFT.
    #[must_use]
    pub fn rotated_view_yaw(&self, yaw_right_rad: f32) -> Self {
        if !yaw_right_rad.is_finite() || yaw_right_rad.abs() < 1e-7 {
            return *self;
        }
        let up = self.up_vector();
        let fwd = self.forward();
        // In LH Y-up (+Z forward, +X right), `Quat::from_axis_angle(up, +a) * fwd` turns toward +right.
        let rot = glam::Quat::from_axis_angle(up, yaw_right_rad);
        let new_fwd = (rot * fwd).normalize_or(fwd);
        let mut out = Self::look_at_with_up(self.eye, self.eye + new_fwd, up, self.fov_x_deg);
        out.near_plane = self.near_plane;
        out.far_plane = self.far_plane;
        out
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
    /// Precomputed component-wise `abs(plane.xyz)` for branchless center/half-extents tests.
    pub abs_planes: [Vec3; 6],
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
        let mut abs_planes = [Vec3::ZERO; 6];
        for ((dst, abs_dst), p) in planes.iter_mut().zip(abs_planes.iter_mut()).zip(raw) {
            let len = Vec3::new(p.x, p.y, p.z).length();
            let norm = if len > 1e-8 { p / len } else { p };
            *dst = norm;
            *abs_dst = Vec3::new(norm.x.abs(), norm.y.abs(), norm.z.abs());
        }
        Self { planes, abs_planes }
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
    #[inline]
    #[must_use]
    pub fn intersects_aabb(&self, min: Vec3, max: Vec3) -> bool {
        let center = (min + max) * 0.5;
        let half = (max - min).abs() * 0.5;
        self.intersects_aabb_center_extents(center, half)
    }

    /// Branchless 6-dot AABB-vs-frustum overlap test for precomputed `(center, half_extents)` where
    /// `half_extents >= 0`.
    #[inline]
    #[must_use]
    pub fn intersects_aabb_center_extents(&self, center: Vec3, half: Vec3) -> bool {
        for i in 0..6 {
            let p = self.planes[i];
            let a = self.abs_planes[i];
            if p.x * center.x
                + p.y * center.y
                + p.z * center.z
                + p.w
                + (a.x * half.x + a.y * half.y + a.z * half.z)
                < 0.0
            {
                return false;
            }
        }
        true
    }
}

/// Squared Euclidean distance from `point` to the closest point on the AABB `[min, max]`.
/// Returns `0.0` when `point` lies inside the box or when any coordinate is non-finite.
#[must_use]
pub fn aabb_distance_sq(point: Vec3, min: Vec3, max: Vec3) -> f32 {
    if !point.is_finite() || !min.is_finite() || !max.is_finite() {
        return 0.0;
    }
    let lo = min.min(max);
    let hi = min.max(max);
    let d = (lo - point).max(Vec3::ZERO).max(point - hi);
    d.length_squared()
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

    #[test]
    fn fast_s5r1_camera_honors_roll_up_and_custom_near_plane() {
        // 1. 90-degree clockwise roll (camera roof points along +X while looking along +Z):
        // in LH Y-up space, right = (+X) x (+Z) = -Y and true up = +X.
        let rolled = Camera::look_at_with_up(Vec3::ZERO, Vec3::Z, Vec3::X, 60.0);
        assert!((rolled.right() - Vec3::NEG_Y).length() < 1e-5, "right={:?}", rolled.right());
        assert!((rolled.up_vector() - Vec3::X).length() < 1e-5, "up={:?}", rolled.up_vector());
        let vp_level = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0).view_projection(16.0 / 9.0);
        let vp_rolled = rolled.view_projection(16.0 / 9.0);
        let pt = Vec3::new(0.0, 1.0, 5.0);
        let ndc_level = vp_level.project_point3(pt);
        let ndc_rolled = vp_rolled.project_point3(pt);
        assert!(ndc_level.x.abs() < 1e-4 && ndc_level.y > 0.2);
        // Under 90-degree CW roll, world +Y maps to camera -X (left side of screen).
        assert!(
            ndc_rolled.x < -0.2 && ndc_rolled.y.abs() < 1e-4,
            "rolled projection must rotate world +Y onto -X: {ndc_rolled:?}"
        );

        // 2. Inverted rollover (`up = -Y`) must cleanly flip camera basis without NaN.
        let inverted = Camera::look_at_with_up(Vec3::ZERO, Vec3::Z, Vec3::NEG_Y, 60.0);
        assert!((inverted.right() - Vec3::NEG_X).length() < 1e-5);
        assert!((inverted.up_vector() - Vec3::NEG_Y).length() < 1e-5);
        assert!(inverted.view_projection(16.0 / 9.0).is_finite());

        // 3. Degenerate collinear / zero / NaN `up` vectors fall back safely to finite orthonormal basis.
        for bad_up in [Vec3::Z, Vec3::NEG_Z, Vec3::ZERO, Vec3::splat(f32::NAN)] {
            let c = Camera::look_at_with_up(Vec3::ZERO, Vec3::Z, bad_up, 60.0);
            assert!(c.right().is_finite() && (c.right().length() - 1.0).abs() < 1e-5);
            assert!(c.up_vector().is_finite() && (c.up_vector().length() - 1.0).abs() < 1e-5);
            assert!(c.right().dot(c.forward()).abs() < 1e-5);
            assert!(c.view_projection(16.0 / 9.0).is_finite());
        }

        // 4. Custom `<car>.ini` / `.dls` `Near` (`HedgeHog3D.dll!0x10066dc8` `A5-O4-1`:
        //    floored at `0.1 m` with zero upper cap; e.g. `0.0831 -> 0.1`, `0.105` vs default `0.15`, `5.0 -> 5.0`):
        let cam_default = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0);
        let cam_near = cam_default.with_near_plane(0.105);
        assert!((cam_near.effective_near_plane() - 0.105).abs() < 1e-6);
        let vp_near = cam_near.view_projection(16.0 / 9.0);
        let p_at_custom_near = vp_near.project_point3(Vec3::new(0.0, 0.0, 0.105));
        assert!(
            (p_at_custom_near.z - 1.0).abs() < 1e-4,
            "custom near plane must map to reversed-Z 1.0, got {}",
            p_at_custom_near.z
        );
        // Box at z in [0.11, 0.13] is clipped by default 0.15 near plane, but visible at 0.105.
        let fr_default = FrustumPlanes::from_reversed_z_view_proj(cam_default.view_projection(16.0 / 9.0));
        let fr_custom = FrustumPlanes::from_reversed_z_view_proj(vp_near);
        assert!(!fr_default.intersects_aabb(Vec3::new(-0.01, -0.01, 0.11), Vec3::new(0.01, 0.01, 0.13)));
        assert!(fr_custom.intersects_aabb(Vec3::new(-0.01, -0.01, 0.11), Vec3::new(0.01, 0.01, 0.13)));

        // Retail `HedgeHog3D.dll!0x10066dc8` floor at 0.1 m, unclamped above, and NaN safety.
        assert!((cam_default.with_near_plane(0.0831).effective_near_plane() - 0.1).abs() < 1e-6);
        assert!((cam_default.with_near_plane(0.001).effective_near_plane() - 0.1).abs() < 1e-6);
        assert!((cam_default.with_near_plane(5.0).effective_near_plane() - 5.0).abs() < 1e-6);
        assert!((cam_default.with_near_plane(60.0).effective_near_plane() - 60.0).abs() < 1e-6);
        assert!((cam_default.with_near_plane(f32::NAN).effective_near_plane() - NEAR_PLANE).abs() < 1e-6);
        // `openRBRTriples.dll!0x1003a697` (`vmaxss 0.01f`, zero upper cap): off-axis and tangent
        // projections must not clamp `near = 60.0` down to `50.0` (`z = 60.0` maps to reversed-Z `1.0`).
        let proj_off = Camera::reversed_z_perspective_off_axis(-60.0, 60.0, -45.0, 45.0, 60.0, 5000.0);
        let z_off_60 = proj_off.project_point3(Vec3::new(0.0, 0.0, 60.0)).z;
        assert!(
            (z_off_60 - 1.0).abs() < 1e-4,
            "off-axis projection must preserve near=60.0 without 50.0 cap (z_ndc={z_off_60})"
        );
        let proj_tan = Camera::reversed_z_perspective_from_tangents(-1.0, 1.0, -0.75, 0.75, 60.0, 5000.0);
        let z_tan_60 = proj_tan.project_point3(Vec3::new(0.0, 0.0, 60.0)).z;
        assert!(
            (z_tan_60 - 1.0).abs() < 1e-4,
            "tangent projection must preserve near=60.0 without 50.0 cap (z_ndc={z_tan_60})"
        );
    }

    #[test]
    fn bundle4_camera_topdown_flyin_and_rally_school_cutout_offset() {
        let target = Vec3::new(10.0, 2.0, 30.0);
        let td = Camera::top_down_overview(target, 4.4);
        assert!((td.eye.y - (target.y + 44.0)).abs() < 1e-4);
        assert!((td.effective_near_plane() - 1.0).abs() < 1e-6);
        assert!(td.view_projection(16.0 / 9.0).is_finite());
        assert!(td.right().is_finite() && (td.right().length() - 1.0).abs() < 1e-4);

        let fi = Camera::driveline_fly_in(Vec3::new(10.0, 2.0, 10.0), target, -0.84, 75.0);
        assert!((fi.eye.y - 4.0).abs() < 1e-4);
        assert!((fi.effective_near_plane() - 0.8).abs() < 1e-6);
        assert!(fi.view_projection(16.0 / 9.0).is_finite());

        // Cutout in top-right quadrant [0.5, 0.0, 0.5, 0.5] (center (0.75, 0.25)) shifts projected
        // target NDC toward (+X, +Y).
        let base = Camera::look_at(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), 60.0);
        let shifted = base.apply_viewport_cutout_offset([0.5, 0.0, 0.5, 0.5], 4.0 / 3.0);
        let ndc = shifted
            .view_projection(4.0 / 3.0)
            .project_point3(Vec3::new(0.0, 0.0, 10.0));
        assert!(
            ndc.x > 0.25 && ndc.y > 0.25,
            "0x00486af0 cutout [0.5, 0.0, 0.5, 0.5] must shift target NDC toward (+X, +Y), got {ndc:?}"
        );
    }

    #[test]
    fn t4c_l2_4_explicit_basis_preserves_near_plane_down_to_0_01() {
        let dc_cam = Camera::from_basis(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, 60.0, 0.02);
        assert!(
            (dc_cam.effective_near_plane() - 0.02).abs() < 1e-6,
            "DC explicit_basis camera must preserve near=0.02 without clamping to 0.1"
        );
        let proj = dc_cam.projection_matrix(16.0 / 9.0);
        let z_at_002 = proj.project_point3(Vec3::new(0.0, 0.0, 0.02)).z;
        assert!(
            (z_at_002 - 1.0).abs() < 1e-4,
            "reversed-Z projection must map z=0.02 to 1.0, got {z_at_002}"
        );
        let std_cam = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0).with_near_plane(0.02);
        assert!(
            (std_cam.effective_near_plane() - 0.1).abs() < 1e-6,
            "standard RBR camera must still keep 0.1m floor"
        );
    }
}
