//! `openRBRTriples` (v0.3.2) multi-viewport off-axis frustum projection, bezel/angle yaw math,
//! half-Hz side-monitor cadence, and 7-row live tuning overlay.
//!
//! Provenance: `Plugins/openRBRTriples.dll` (`0x1003a600..0x1003a9a0`, `0x10025060..0x10025314`,
//! `0x1001fb00`, `0x1003b8c0..0x1003bcbc`).

use glam::Mat4;
#[cfg(test)]
use glam::Vec3;
use rbr_formats::triples::{TriplesConfig, TriplesHalfHzMode, TriplesScreenConfig};

use crate::camera::{Camera, FrustumPlanes};

/// Retail screen slot index matching `openRBRTriples.dll` (`0=Center, 1=Left, 2=Right`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum TriplesScreenSlot {
    Center = 0,
    Left = 1,
    Right = 2,
}

impl TriplesScreenSlot {
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Center => "CENTER",
            Self::Left => "LEFT",
            Self::Right => "RIGHT",
        }
    }
}

/// One resolved monitor slice inside a triple-screen frame.
#[derive(Debug, Clone, Copy)]
pub struct TriplesViewSlice {
    pub slot: TriplesScreenSlot,
    /// Pixel viewport `[x, y, width, height]` inside the active render target.
    pub viewport: [u32; 4],
    pub camera: Camera,
    pub view_proj: Mat4,
    pub inv_view_proj: Mat4,
    pub frustum: FrustumPlanes,
    /// Whether this side screen's refresh is deferred this frame under `side_monitors_half_hz`.
    pub half_hz_deferred: bool,
}

/// Complete triple-screen viewport layout for one frame.
#[derive(Debug, Clone)]
pub struct TriplesFramePlan {
    /// Active monitor views ordered `[Center, Left?, Right?]` so slot `0` is always center.
    pub views: Vec<TriplesViewSlice>,
    /// Center monitor pixel viewport `[x, y, w, h]` used to clamp all 2D overlays (HUD, RBRHUD,
    /// GaugerPlugin, virtual mirror, menus, windscreen).
    pub center_ui_viewport: [u32; 4],
}

/// 7-row live tuning overlay mirroring `openRBRTriples.dll`'s ImGui tuning panel
/// (`0x1003b9b0..0x1003bcbc`: `left.fov ±0.01`, `left.angle ±0.1°`, `right.fov ±0.01`,
/// `right.angle ±0.1°`, `horizon ±0.001`, `half_hz`, `Save current settings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TriplesTuningOverlay {
    pub open: bool,
    pub selected_row: usize,
    pub saved_flash_frames: u32,
}

impl TriplesTuningOverlay {
    pub const ROW_COUNT: usize = 7;

    pub fn move_up(&mut self) {
        self.selected_row = (self.selected_row + Self::ROW_COUNT - 1) % Self::ROW_COUNT;
    }

    pub fn move_down(&mut self) {
        self.selected_row = (self.selected_row + 1) % Self::ROW_COUNT;
    }

    /// Applies one Left (`dir = -1`) or Right (`dir = +1`) adjustment step to `state`.
    /// Returns `true` if row 6 ("Save current settings") was triggered.
    pub fn adjust(&mut self, dir: i32, state: &mut TriplesRenderState) -> bool {
        let sign = if dir >= 0 { 1.0 } else { -1.0 };
        match self.selected_row {
            0 => {
                if let Some(l) = state.config.left.as_mut() {
                    l.fov = (l.fov + sign * 0.01).clamp(-0.5, 0.5);
                }
                false
            }
            1 => {
                if let Some(l) = state.config.left.as_mut() {
                    l.angle = (l.angle + sign * 0.1).clamp(-45.0, 45.0);
                }
                false
            }
            2 => {
                if let Some(r) = state.config.right.as_mut() {
                    r.fov = (r.fov + sign * 0.01).clamp(-0.5, 0.5);
                }
                false
            }
            3 => {
                if let Some(r) = state.config.right.as_mut() {
                    r.angle = (r.angle + sign * 0.1).clamp(-45.0, 45.0);
                }
                false
            }
            4 => {
                state.car_cam_horizon_adj =
                    (state.car_cam_horizon_adj + sign as f32 * 0.001).clamp(-0.5, 0.5);
                false
            }
            5 => {
                let next = if dir >= 0 {
                    state.config.half_hz_mode().next()
                } else {
                    state.config.half_hz_mode().prev()
                };
                state.config.set_half_hz_mode(next);
                false
            }
            6 => dir >= 0,
            _ => false,
        }
    }
}

/// Runtime state for `openRBRTriples` owned by `Renderer` / `rbr-viewer`.
#[derive(Debug, Clone)]
pub struct TriplesRenderState {
    pub enabled: bool,
    pub config: TriplesConfig,
    /// Per-car/camera `openRBRTriples_horizonAdjustment` added to each screen's `horizon`.
    pub car_cam_horizon_adj: f32,
    pub is_btb_stage: bool,
    pub frame_counter: u64,
    pub tuning_overlay: TriplesTuningOverlay,
}

impl Default for TriplesRenderState {
    fn default() -> Self {
        Self {
            enabled: false,
            config: TriplesConfig::default(),
            car_cam_horizon_adj: 0.0,
            is_btb_stage: false,
            frame_counter: 0,
            tuning_overlay: TriplesTuningOverlay::default(),
        }
    }
}

/// Computes the exact `openRBRTriples` per-screen camera and off-axis reversed-Z projection matrix.
///
/// Faithfully implements `openRBRTriples.dll` (`0x1003a600..0x1003a9a0` & `0x10025060`), folding
/// `cropx`/`cropy` directly into the sub-frustum so zero offscreen blit render targets are needed.
#[must_use]
pub fn compute_triples_screen_view_proj(
    base_cam: &Camera,
    slot: TriplesScreenSlot,
    screen: &TriplesScreenConfig,
    center: &TriplesScreenConfig,
    car_cam_horizon_adj: f32,
) -> (Camera, Mat4) {
    let cw = center.w.max(1) as f32;
    let ch = center.h.max(1) as f32;
    let center_aspect = (cw / ch).clamp(0.25, 8.0);

    // Derive vertical FOV from the base camera's horizontal FOV at the center monitor's aspect.
    let base_fov_x_rad = if base_cam.fov_x_deg.is_finite() {
        base_cam.fov_x_deg.clamp(15.0, 165.0).to_radians()
    } else {
        60.0f32.to_radians()
    };
    let half_tan_x = (base_fov_x_rad * 0.5).tan();
    let half_tan_y = (half_tan_x / center_aspect).clamp(0.01, 20.0);
    let hfov_rad = 2.0 * (half_tan_y * center_aspect).atan();

    let n = base_cam.effective_near_plane().max(0.01);
    let f = base_cam.effective_far_plane().max(10_000.0);

    let mut t = half_tan_y * n;
    let mut b = -t;
    let mut r = t * center_aspect;
    let mut l = -r;
    let full_w = 2.0 * r;

    // Asymmetric inner-edge frustum shift (`openRBRTriples.dll` `0x1003a75f..0x1003a78c`):
    // In retail's LH row-major matrix, `m20 = +(l+r)/(r-l)` with `w = +z`.
    // In standard LH column-major off-axis (`col2.x = -(l+r)/(r-l)`), shifting projected NDC by
    // `+fov` on the left screen corresponds to `l' = l - fov * W` (expanding/shifting inner edge
    // right), and on the right screen (`fov` shift on `l`) corresponds to `r' = r - fov * W`.
    let fov_adj = if screen.fov.is_finite() {
        (screen.fov as f32).clamp(-0.49, 0.49)
    } else {
        0.0
    };
    match slot {
        TriplesScreenSlot::Left => {
            l -= fov_adj * full_w;
        }
        TriplesScreenSlot::Right => {
            r -= fov_adj * full_w;
        }
        TriplesScreenSlot::Center => {}
    }

    // Vertical horizon shift (`0x1003a7aa..0x1003a7c0`): positive `horizon` raises the world
    // horizon upward in NDC (`+y_ndc`), corresponding to shifting the frustum window down by
    // `h_shift = (screen.horizon + car_cam_horizon_adj) * n`.
    let horz = (if screen.horizon.is_finite() {
        screen.horizon as f32
    } else {
        0.0
    }) + (if car_cam_horizon_adj.is_finite() {
        car_cam_horizon_adj
    } else {
        0.0
    });
    let h_shift = horz * n;
    b -= h_shift;
    t -= h_shift;

    // Fold `cropx`/`cropy` + `screen.w`/`screen.h` inside the `center.w x center.h` RT directly
    // into the sub-frustum (`0x1001fb00` StretchRect `src = [max(0,cropx), max(0,cropy), ...]`).
    let sw = if screen.w > 0 { screen.w as f32 } else { cw };
    let sh = if screen.h > 0 { screen.h as f32 } else { ch };
    let src_x0 = (screen.cropx.max(0) as f32).min(cw - 1.0);
    let src_y0 = (screen.cropy.max(0) as f32).min(ch - 1.0);
    let src_x1 = (src_x0 + sw).min(cw).max(src_x0 + 1.0);
    let src_y1 = (src_y0 + sh).min(ch).max(src_y0 + 1.0);
    let u0 = src_x0 / cw;
    let u1 = src_x1 / cw;
    let v0 = src_y0 / ch; // top = 0 -> frustum `t`
    let v1 = src_y1 / ch; // bottom = 1 -> frustum `b`
    let sub_l = l + (r - l) * u0;
    let sub_r = l + (r - l) * u1;
    let sub_t = t + (b - t) * v0;
    let sub_b = t + (b - t) * v1;

    // Per-screen yaw around camera up (`0x10025060`):
    // Left screen turns LEFT (`-(hfov + rad(angle))`), Right screen turns RIGHT (`+(hfov + rad(angle))`).
    let angle_rad = if screen.angle.is_finite() {
        (screen.angle as f32).to_radians()
    } else {
        0.0
    };
    let yaw_right_rad = match slot {
        TriplesScreenSlot::Center => angle_rad,
        TriplesScreenSlot::Left => -(hfov_rad + angle_rad),
        TriplesScreenSlot::Right => hfov_rad + angle_rad,
    };
    let cam = base_cam.rotated_view_yaw(yaw_right_rad);
    let proj = Camera::reversed_z_perspective_off_axis(sub_l, sub_r, sub_b, sub_t, n, f);
    let vp = proj * cam.view_matrix();
    (cam, vp)
}

/// Builds the full multi-viewport plan for a triple-screen frame laid out across `target_w x target_h`.
#[must_use]
pub fn build_triples_frame_plan(
    state: &TriplesRenderState,
    base_cam: &Camera,
    target_w: u32,
    target_h: u32,
) -> TriplesFramePlan {
    let tw = target_w.max(1);
    let th = target_h.max(1);
    let cfg = &state.config;

    let left_w_cfg = cfg.left.map_or(0, |s| s.w.max(1)) as u64;
    let center_w_cfg = cfg.center.w.max(1) as u64;
    let right_w_cfg = cfg.right.map_or(0, |s| s.w.max(1)) as u64;
    let total_w_cfg = (left_w_cfg + center_w_cfg + right_w_cfg).max(1);
    let center_h_cfg = cfg.center.h.max(1) as f32;

    // Partition `target_w` proportionally across [Left?, Center, Right?] with zero seam gaps.
    let left_px_w = if cfg.left.is_some() {
        ((tw as u64 * left_w_cfg) / total_w_cfg).max(1) as u32
    } else {
        0
    };
    let right_px_w = if cfg.right.is_some() {
        ((tw as u64 * right_w_cfg) / total_w_cfg).max(1) as u32
    } else {
        0
    };
    let center_px_x = left_px_w.min(tw.saturating_sub(1));
    let center_px_w = tw
        .saturating_sub(left_px_w)
        .saturating_sub(right_px_w)
        .max(1);
    let right_px_x = (center_px_x + center_px_w).min(tw.saturating_sub(1));
    let right_px_w = tw.saturating_sub(right_px_x);

    let map_screen_rect = |dst_x: u32, dst_w: u32, scr: &TriplesScreenConfig| -> [u32; 4] {
        let scale_y = th as f32 / center_h_cfg;
        let y_px = ((scr.y.max(0) as f32) * scale_y).round() as u32;
        let y_clamped = y_px.min(th.saturating_sub(1));
        let h_raw = if scr.h > 0 {
            ((scr.h as f32) * scale_y).round().max(1.0) as u32
        } else {
            th
        };
        let h_clamped = h_raw.min(th.saturating_sub(y_clamped)).max(1);
        [dst_x, y_clamped, dst_w.max(1), h_clamped]
    };

    let center_rect = map_screen_rect(center_px_x, center_px_w, &cfg.center);

    let half_hz_active = match cfg.half_hz_mode() {
        TriplesHalfHzMode::Off => false,
        TriplesHalfHzMode::On => true,
        TriplesHalfHzMode::BtbOnly => state.is_btb_stage,
    };

    let mut views = Vec::with_capacity(3);
    // Slot 0: Center (always active, never half-Hz deferred).
    let (c_cam, c_vp) = compute_triples_screen_view_proj(
        base_cam,
        TriplesScreenSlot::Center,
        &cfg.center,
        &cfg.center,
        state.car_cam_horizon_adj,
    );
    views.push(TriplesViewSlice {
        slot: TriplesScreenSlot::Center,
        viewport: center_rect,
        camera: c_cam,
        view_proj: c_vp,
        inv_view_proj: c_vp.inverse(),
        frustum: FrustumPlanes::from_reversed_z_view_proj(c_vp),
        half_hz_deferred: false,
    });

    if let Some(left) = &cfg.left
        && left_px_w > 0
    {
        let rect = map_screen_rect(0, left_px_w, left);
        let (cam, vp) = compute_triples_screen_view_proj(
            base_cam,
            TriplesScreenSlot::Left,
            left,
            &cfg.center,
            state.car_cam_horizon_adj,
        );
        views.push(TriplesViewSlice {
            slot: TriplesScreenSlot::Left,
            viewport: rect,
            camera: cam,
            view_proj: vp,
            inv_view_proj: vp.inverse(),
            frustum: FrustumPlanes::from_reversed_z_view_proj(vp),
            half_hz_deferred: half_hz_active && (state.frame_counter & 1) == 1,
        });
    }

    if let Some(right) = &cfg.right
        && right_px_w > 0
    {
        let rect = map_screen_rect(right_px_x, right_px_w, right);
        let (cam, vp) = compute_triples_screen_view_proj(
            base_cam,
            TriplesScreenSlot::Right,
            right,
            &cfg.center,
            state.car_cam_horizon_adj,
        );
        views.push(TriplesViewSlice {
            slot: TriplesScreenSlot::Right,
            viewport: rect,
            camera: cam,
            view_proj: vp,
            inv_view_proj: vp.inverse(),
            frustum: FrustumPlanes::from_reversed_z_view_proj(vp),
            half_hz_deferred: half_hz_active && (state.frame_counter & 1) == 0,
        });
    }

    TriplesFramePlan {
        views,
        center_ui_viewport: center_rect,
    }
}

/// Emits the 7-row `openRBRTriples` live tuning overlay into `HudBatch` (zero extra pipelines).
pub(crate) fn emit_triples_tuning_overlay(
    b: &mut crate::hud::HudBatch<'_>,
    state: &TriplesRenderState,
    sw: f32,
    sh: f32,
) {
    if !state.tuning_overlay.open {
        return;
    }
    let s = (sh / 720.0).clamp(0.65, 2.0);
    let panel_w = (430.0 * s).min(sw * 0.92);
    let row_h = 24.0 * s;
    let header_h = 34.0 * s;
    let footer_h = 24.0 * s;
    let panel_h = header_h + (TriplesTuningOverlay::ROW_COUNT as f32) * row_h + footer_h + 14.0 * s;
    let px = (sw - panel_w) * 0.5;
    let py = 24.0 * s;

    b.rect(px, py, panel_w, panel_h, [0.02, 0.03, 0.05, 0.88]);
    b.rect_outline(px, py, panel_w, panel_h, 1.5 * s, [0.22, 0.55, 0.95, 0.95]);
    b.text_shadow_bold(
        px + 12.0 * s,
        py + 9.0 * s,
        "OPENRBRTRIPLES LIVE TUNING  [F8 CLOSE]",
        1.15 * s,
        [0.92, 0.96, 1.0, 1.0],
    );

    let lf = state.config.left.map_or(0.0, |l| l.fov);
    let la = state.config.left.map_or(0.0, |l| l.angle);
    let rf = state.config.right.map_or(0.0, |r| r.fov);
    let ra = state.config.right.map_or(0.0, |r| r.angle);
    let save_label = if state.tuning_overlay.saved_flash_frames > 0 {
        "SAVED!"
    } else {
        "[ENTER / RIGHT]"
    };
    let rows: [(&str, String); 7] = [
        ("Left Screen FOV", format!("{lf:+.3}")),
        ("Left Screen Angle", format!("{la:+.1} deg")),
        ("Right Screen FOV", format!("{rf:+.3}")),
        ("Right Screen Angle", format!("{ra:+.1} deg")),
        (
            "Horizon Adjustment",
            format!("{:+.3}", state.car_cam_horizon_adj),
        ),
        (
            "Side Monitors Half Hz",
            state.config.half_hz_mode().label().to_string(),
        ),
        ("Save Current Settings", save_label.to_string()),
    ];

    for (idx, (label, val)) in rows.iter().enumerate() {
        let ry = py + header_h + idx as f32 * row_h;
        let selected = idx == state.tuning_overlay.selected_row;
        if selected {
            b.rect(
                px + 6.0 * s,
                ry,
                panel_w - 12.0 * s,
                row_h - 2.0 * s,
                [0.14, 0.34, 0.62, 0.72],
            );
        }
        let col = if selected {
            [1.0, 0.96, 0.72, 1.0]
        } else {
            [0.84, 0.88, 0.94, 0.96]
        };
        let ts = 1.05 * s;
        b.text_shadow(px + 14.0 * s, ry + 5.0 * s, label, ts, col);
        let vw = b.text_width(val, ts);
        b.text_shadow(px + panel_w - 14.0 * s - vw, ry + 5.0 * s, val, ts, col);
    }

    b.text(
        px + 14.0 * s,
        py + panel_h - footer_h + 4.0 * s,
        "UP/DOWN SELECT   LEFT/RIGHT ADJUST   ENTER SAVE",
        0.85 * s,
        [0.62, 0.72, 0.84, 0.92],
    );
}

/// Helper verifying whether a world point lies inside the projected NDC box `[-1, 1] × [-1, 1] × [0, 1]`.
#[cfg(test)]
fn project_point(vp: Mat4, p: Vec3) -> Vec3 {
    vp.project_point3(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn off_axis_reversed_z_matches_symmetric_perspective_and_maps_near_far() {
        let n = 0.15_f32;
        let f = 10_000.0_f32;
        let aspect = 16.0_f32 / 9.0;
        let fov_y = 50.0_f32.to_radians();
        let t = (fov_y * 0.5).tan() * n;
        let r = t * aspect;

        let sym = Mat4::perspective_lh(fov_y, aspect, f, n);
        let off = Camera::reversed_z_perspective_off_axis(-r, r, -t, t, n, f);
        for c in 0..4 {
            assert!(
                (sym.col(c) - off.col(c)).length() < 1e-5,
                "col {c} mismatch: sym={:?} off={:?}",
                sym.col(c),
                off.col(c)
            );
        }

        let cam = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0).with_near_plane(n);
        let vp = off * cam.view_matrix();
        let p_near = project_point(vp, Vec3::new(0.0, 0.0, n));
        let p_far = project_point(vp, Vec3::new(0.0, 0.0, f));
        assert!((p_near.z - 1.0).abs() < 1e-4, "near z={}", p_near.z);
        assert!(p_far.z.abs() < 1e-4, "far z={}", p_far.z);
    }

    #[test]
    fn triples_yaw_seam_continuity_asymmetry_horizon_and_crop() {
        let cfg = TriplesConfig::default_triple(1920, 1080);
        let base = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0);

        let (c_cam, c_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Center,
            &cfg.center,
            &cfg.center,
            0.0,
        );
        let (l_cam, l_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Left,
            cfg.left.as_ref().unwrap(),
            &cfg.center,
            0.0,
        );
        let (r_cam, r_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Right,
            cfg.right.as_ref().unwrap(),
            &cfg.center,
            0.0,
        );

        // Left screen looks LEFT (`forward.x < 0`), Right screen looks RIGHT (`forward.x > 0`).
        assert!(l_cam.forward().x < -0.5, "left fwd={:?}", l_cam.forward());
        assert!(r_cam.forward().x > 0.5, "right fwd={:?}", r_cam.forward());
        assert!(c_cam.forward().x.abs() < 1e-5);

        // Exact seam continuity when angle == 0 & fov == 0:
        // Point on center monitor's left edge (`x = -z * tan(30°)`) projects to `x_ndc = -1.0`
        // on center AND `x_ndc = +1.0` on left!
        let seam_pt = Vec3::new(-10.0 * (30.0f32.to_radians()).tan(), 0.0, 10.0);
        let c_ndc = project_point(c_vp, seam_pt);
        let l_ndc = project_point(l_vp, seam_pt);
        assert!((c_ndc.x + 1.0).abs() < 1e-4, "center left edge={}", c_ndc.x);
        assert!((l_ndc.x - 1.0).abs() < 1e-4, "left right edge={}", l_ndc.x);

        // Right seam continuity: point on center right edge projects to `+1.0` on center and `-1.0` on right.
        let r_seam_pt = Vec3::new(10.0 * (30.0f32.to_radians()).tan(), 0.0, 10.0);
        assert!((project_point(c_vp, r_seam_pt).x - 1.0).abs() < 1e-4);
        assert!((project_point(r_vp, r_seam_pt).x + 1.0).abs() < 1e-4);

        // Positive horizon raises projected Y in NDC (`+y_ndc`).
        let (_, c_vp_horz) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Center,
            &cfg.center,
            &cfg.center,
            0.05,
        );
        assert!(
            project_point(c_vp_horz, Vec3::new(0.0, 0.0, 10.0)).y > 0.05,
            "positive horizon must lift world horizon upward in NDC"
        );

        // Asymmetric `fov` on left screen shifts `x_ndc` rightward; on right screen shifts leftward.
        let mut left_asym = cfg.left.unwrap();
        left_asym.fov = 0.08;
        let (_, l_vp_asym) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Left,
            &left_asym,
            &cfg.center,
            0.0,
        );
        let left_mid = l_cam.forward() * 10.0;
        assert!(project_point(l_vp_asym, left_mid).x > 0.05);

        // `cropx`/`cropy` sub-frustum equivalence: cropping right half (`cropx=960, w=960`) maps
        // the center world point `(0, 0, 10)` to the left edge (`x_ndc = -1.0`) of the cropped view.
        let mut cropped = cfg.center;
        cropped.cropx = 960;
        cropped.w = 960;
        let (_, crop_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Center,
            &cropped,
            &cfg.center,
            0.0,
        );
        assert!(
            (project_point(crop_vp, Vec3::new(0.0, 0.0, 10.0)).x + 1.0).abs() < 1e-4,
            "cropx=960, w=960 must map optical axis to x_ndc=-1"
        );
    }

    #[test]
    fn triples_frame_plan_partitions_width_and_alternates_half_hz() {
        let mut state = TriplesRenderState {
            enabled: true,
            config: TriplesConfig::default_triple(1920, 1080),
            is_btb_stage: true,
            ..Default::default()
        };
        let cam = Camera::look_at(Vec3::ZERO, Vec3::Z, 60.0);
        let plan0 = build_triples_frame_plan(&state, &cam, 1920, 360);
        assert_eq!(plan0.views.len(), 3);
        assert_eq!(plan0.center_ui_viewport, [640, 0, 640, 360]);
        assert!(!plan0.views[0].half_hz_deferred);
        assert!(!plan0.views[1].half_hz_deferred);
        assert!(plan0.views[2].half_hz_deferred);

        state.frame_counter = 1;
        let plan1 = build_triples_frame_plan(&state, &cam, 1920, 360);
        assert!(plan1.views[1].half_hz_deferred);
        assert!(!plan1.views[2].half_hz_deferred);
    }
}
