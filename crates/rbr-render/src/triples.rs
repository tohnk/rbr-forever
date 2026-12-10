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
    // into the sub-frustum (`0x1001fb90..0x1001fbcf` StretchRect computes `src.right = min(cw,
    // signed_cropx + screen.w)` BEFORE clamping `src.left >= 0`).
    let sw = if screen.w > 0 { screen.w as f32 } else { cw };
    let sh = if screen.h > 0 { screen.h as f32 } else { ch };
    let raw_x0 = screen.cropx as f32;
    let raw_y0 = screen.cropy as f32;
    let src_x0 = raw_x0.max(0.0).min(cw - 1.0);
    let src_y0 = raw_y0.max(0.0).min(ch - 1.0);
    let src_x1 = (raw_x0 + sw).min(cw).max(src_x0 + 1.0);
    let src_y1 = (raw_y0 + sh).min(ch).max(src_y0 + 1.0);
    let u0 = src_x0 / cw;
    let u1 = src_x1 / cw;
    let v0 = src_y0 / ch; // top = 0 -> frustum `t`
    let v1 = src_y1 / ch; // bottom = 1 -> frustum `b`
    let sub_l = l + (r - l) * u0;
    let sub_r = l + (r - l) * u1;
    let sub_t = t + (b - t) * v0;
    let sub_b = t + (b - t) * v1;

    // Per-screen yaw around camera up (`0x10025247..0x1002527f`):
    // Retail negates `angle_rad` ONLY for `slot == 2` (Right); both Center and Left turn LEFT
    // for positive `angle` (`-angle_rad` in `Camera` right-positive yaw convention).
    let angle_rad = if screen.angle.is_finite() {
        (screen.angle as f32).to_radians()
    } else {
        0.0
    };
    let yaw_right_rad = match slot {
        TriplesScreenSlot::Center => -angle_rad,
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

    let center_w_cfg = cfg.center.w.max(1) as u64;
    let left_w_cfg = cfg
        .left
        .map_or(0, |s| if s.w > 0 { s.w as u64 } else { center_w_cfg });
    let right_w_cfg = cfg
        .right
        .map_or(0, |s| if s.w > 0 { s.w as u64 } else { center_w_cfg });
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

const TRIPLES_HALF_HZ_BLIT_WGSL: &str = r#"
@group(0) @binding(0) var t_src: texture_2d<f32>;
@group(0) @binding(1) var s_src: sampler;

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    var out: VsOut;
    let x = f32(i32(vid & 1u) * 4 - 1);
    let y = f32(i32(vid & 2u) * 2 - 1);
    out.clip = vec4<f32>(x, y, 0.0, 1.0);
    out.uv = vec2<f32>(x * 0.5 + 0.5, 0.5 - y * 0.5);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(t_src, s_src, in.uv);
}
"#;

struct TriplesHalfHzTargets {
    width: u32,
    height: u32,
    _live_tex: wgpu::Texture,
    live_view: wgpu::TextureView,
    live_bg: wgpu::BindGroup,
    _retained_tex: wgpu::Texture,
    retained_view: wgpu::TextureView,
    retained_bg: wgpu::BindGroup,
    /// Whether `[left, right]` side monitors have at least one retained frame cached.
    primed: [bool; 2],
}

/// Lazy offscreen side-monitor retention cache for `openRBRTriples` `side_monitors_half_hz`
/// (`openRBRTriples.dll!0x10039748..0x100397a4`, `0x1001fb80..0x1001fc5a`).
///
/// Allocates **0 B** VRAM whenever Triples is `Off` or `half_hz` is inactive, works identically
/// under hardware MSAA `1×` and `4×` without requiring `COPY_SRC` on swapchain textures, and
/// skips 3D scene rendering for the deferred alternating side monitor once primed.
pub(crate) struct TriplesHalfHzCache {
    bgl: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    color_format: wgpu::TextureFormat,
    targets: Option<TriplesHalfHzTargets>,
}

impl TriplesHalfHzCache {
    pub(crate) fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("triples_half_hz_blit_shader"),
            source: wgpu::ShaderSource::Wgsl(TRIPLES_HALF_HZ_BLIT_WGSL.into()),
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("triples_half_hz_blit_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("triples_half_hz_blit_pl"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("triples_half_hz_blit_pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::REPLACE),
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
            label: Some("triples_half_hz_blit_sampler"),
            mag_filter: wgpu::FilterMode::Nearest,
            min_filter: wgpu::FilterMode::Nearest,
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            ..Default::default()
        });
        Self {
            bgl,
            pipeline,
            sampler,
            color_format,
            targets: None,
        }
    }

    pub(crate) const fn is_allocated(&self) -> bool {
        self.targets.is_some()
    }

    pub(crate) fn primed_for(&self, width: u32, height: u32) -> [bool; 2] {
        let w = width.max(1);
        let h = height.max(1);
        self.targets
            .as_ref()
            .filter(|t| t.width == w && t.height == h)
            .map_or([false, false], |t| t.primed)
    }

    pub(crate) fn release(&mut self) {
        self.targets = None;
    }

    pub(crate) fn invalidate(&mut self) {
        if let Some(t) = self.targets.as_mut() {
            t.primed = [false, false];
        }
    }

    /// Lazily allocates or resizes the `live` and `retained` color targets and returns
    /// `(&live_view, [left_primed, right_primed])`.
    pub(crate) fn prepare(
        &mut self,
        device: &wgpu::Device,
        width: u32,
        height: u32,
    ) -> (&wgpu::TextureView, [bool; 2]) {
        let w = width.max(1);
        let h = height.max(1);
        let needs_new = self
            .targets
            .as_ref()
            .is_none_or(|t| t.width != w || t.height != h);
        if needs_new {
            let make_tex = |label: &str| {
                let tex = device.create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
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
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some(label),
                    layout: &self.bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(&self.sampler),
                        },
                    ],
                });
                (tex, view, bg)
            };
            let (live_tex, live_view, live_bg) = make_tex("triples_half_hz_live");
            let (retained_tex, retained_view, retained_bg) = make_tex("triples_half_hz_retained");
            self.targets = Some(TriplesHalfHzTargets {
                width: w,
                height: h,
                _live_tex: live_tex,
                live_view,
                live_bg,
                _retained_tex: retained_tex,
                retained_view,
                retained_bg,
                primed: [false, false],
            });
        }
        let t = self.targets.as_ref().expect("targets allocated");
        (&t.live_view, t.primed)
    }

    /// Saves freshly rendered side viewports from `live_view` into `retained_view` and composites
    /// all viewports (fresh from `live_view`, deferred from `retained_view`) into `dst_view`.
    ///
    /// Each entry in `views` is `(viewport, slot, skipped_scene_render)`.
    pub(crate) fn composite_and_retain(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        dst_view: &wgpu::TextureView,
        views: &[([u32; 4], TriplesScreenSlot, bool)],
    ) {
        let Some(t) = self.targets.as_mut() else {
            return;
        };
        // 1. Copy freshly rendered side screens into `retained_view`.
        let any_fresh_side = views
            .iter()
            .any(|&(_, slot, skipped)| slot != TriplesScreenSlot::Center && !skipped);
        if any_fresh_side {
            let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("triples_half_hz_retain_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &t.retained_view,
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
            rpass.set_pipeline(&self.pipeline);
            rpass.set_bind_group(0, &t.live_bg, &[]);
            for &(vp, slot, skipped) in views {
                if slot == TriplesScreenSlot::Center || skipped || vp[2] == 0 || vp[3] == 0 {
                    continue;
                }
                rpass.set_scissor_rect(vp[0], vp[1], vp[2], vp[3]);
                rpass.draw(0..3, 0..1);
                match slot {
                    TriplesScreenSlot::Left => t.primed[0] = true,
                    TriplesScreenSlot::Right => t.primed[1] = true,
                    TriplesScreenSlot::Center => {}
                }
            }
        }

        // 2. Composite center + fresh side(s) from `live_view` and deferred side from `retained_view`.
        let mut cpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("triples_half_hz_composite_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: dst_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        cpass.set_pipeline(&self.pipeline);
        for &(vp, _, skipped) in views {
            if vp[2] == 0 || vp[3] == 0 {
                continue;
            }
            cpass.set_scissor_rect(vp[0], vp[1], vp[2], vp[3]);
            cpass.set_bind_group(0, if skipped { &t.retained_bg } else { &t.live_bg }, &[]);
            cpass.draw(0..3, 0..1);
        }
    }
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

        // Positive `center.angle` yaws Center LEFT (`0x1002526a`), projecting `(0,0,10)` to `+x_ndc`.
        let mut center_angled = cfg.center;
        center_angled.angle = 3.0;
        let (ca_cam, ca_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Center,
            &center_angled,
            &cfg.center,
            0.0,
        );
        assert!(ca_cam.forward().x < -0.04, "center +angle must yaw left");
        assert!(
            project_point(ca_vp, Vec3::new(0.0, 0.0, 10.0)).x > 0.05,
            "positive center.angle must project straight-ahead to +x_ndc"
        );

        // Negative `cropx` narrows `src_x1 = signed_cropx + w` before clamping `src_x0 = 0` (`0x1001fb90`).
        let mut neg_crop = cfg.center;
        neg_crop.cropx = -960;
        neg_crop.w = 1920; // src = [0, 960] (left half), so optical axis projects to +1.0
        let (_, neg_crop_vp) = compute_triples_screen_view_proj(
            &base,
            TriplesScreenSlot::Center,
            &neg_crop,
            &cfg.center,
            0.0,
        );
        assert!(
            (project_point(neg_crop_vp, Vec3::new(0.0, 0.0, 10.0)).x - 1.0).abs() < 1e-4,
            "cropx=-960, w=1920 must crop [0..960] so optical axis lands at x_ndc=+1"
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
