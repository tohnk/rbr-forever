//! Retail `filter.rbz` post-processing image filter pipeline (`CPC_ImageFilter` & `NFilter::*`).
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `0x0044d1dd..0x0044d22c`: `[Settings] EnableFilters` (default `false`)
//! - `0x00622a40`: `CPC_ImageFilter::Init` registering 6 active filters (`1..=6`; `CPaintingFilter`
//!   and `CTVFilter` are uninstantiated dead classes in retail)
//! - `0x00624f60`: `CSepiaFilter` (`goodsepia.hlsl`)
//! - `0x00623e90`: `CGaussianFilter` (`downsample.ps` + `v_bloom.hlsl` + `h_bloom.hlsl` + `combine.hlsl`)
//! - `0x00624ce0`: `CRobertsFilter` (`roberts.ps`)
//! - `0x00624910` / `0x006249c0`: `CRadialFilter` (`warpspeed.hlsl`, `speed >= 10 -> min((s-10)*0.01, 0.4)`)
//! - `0x006233d0`: `CNegativeFilter` (`negative.hlsl`)
//! - `0x006255a0` / `0x006254f0`: `CTrailFilter` (`trail.hlsl` + `trail_dim.hlsl`, crash impulse `> 7000 -> 4.0 s`)
//!
//! Zero-overhead-when-OFF contract:
//! - When `RetailImageFilter::Off` is active, **0** offscreen textures are allocated and **0**
//!   post-process render passes execute (hardware MSAA resolves directly into `target_view`).
//! - All 5 pipelines compile ONCE in `PostProcessRenderer::new` (`0` rebuilds on `reload_scene`).
//!
//! Provenance: rbr_sse_non4gb:0x00622a40, rbr_sse_non4gb:0x006233d0, rbr_sse_non4gb:0x00623e90, rbr_sse_non4gb:0x00624910, rbr_sse_non4gb:0x006249c0, rbr_sse_non4gb:0x00624ce0, rbr_sse_non4gb:0x00624f60, rbr_sse_non4gb:0x006254f0, rbr_sse_non4gb:0x006255a0

use bytemuck::{Pod, Zeroable};

/// Retail `CPC_ImageFilter` active filter slot (`0..=6`, `RBR!0x00622a40`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum RetailImageFilter {
    #[default]
    Off = 0,
    Sepia = 1,
    Glow = 2,
    RobertsEdge = 3,
    WarpSpeed = 4,
    Negative = 5,
    FakeMotionBlur = 6,
}

impl RetailImageFilter {
    pub const ALL: [Self; 7] = [
        Self::Off,
        Self::Sepia,
        Self::Glow,
        Self::RobertsEdge,
        Self::WarpSpeed,
        Self::Negative,
        Self::FakeMotionBlur,
    ];

    /// Exact retail `CPC_ImageFilter::GetFilterName` (`RBR!0x00621d60`) display label.
    #[must_use]
    pub const fn display_name(self) -> &'static str {
        match self {
            Self::Off => "",
            Self::Sepia => "SepiaFilter",
            Self::Glow => "Glow",
            Self::RobertsEdge => "Edge Detection (Roberts)",
            Self::WarpSpeed => "Warp Speed",
            Self::Negative => "Negative",
            Self::FakeMotionBlur => "Fake motion blur",
        }
    }

    /// Short uppercase UI label for menu rows & badges.
    #[must_use]
    pub const fn menu_label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Sepia => "SEPIA",
            Self::Glow => "GLOW",
            Self::RobertsEdge => "ROBERTS EDGE",
            Self::WarpSpeed => "WARP SPEED",
            Self::Negative => "NEGATIVE",
            Self::FakeMotionBlur => "FAKE MOTION BLUR",
        }
    }

    /// Advances to the next retail filter slot (`0 -> 1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 0`, `RBR!0x00621770`).
    #[must_use]
    pub const fn next(self) -> Self {
        Self::from_index((self as usize + 1) % Self::ALL.len())
    }

    /// Cycles by signed delta (`+1` / `-1`).
    #[must_use]
    pub const fn cycle(self, delta: i32) -> Self {
        let len = Self::ALL.len() as i32;
        let idx = ((self as i32) + delta).rem_euclid(len) as usize;
        Self::from_index(idx)
    }

    #[must_use]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            1 => Self::Sepia,
            2 => Self::Glow,
            3 => Self::RobertsEdge,
            4 => Self::WarpSpeed,
            5 => Self::Negative,
            6 => Self::FakeMotionBlur,
            _ => Self::Off,
        }
    }
}

/// Retail `CRadialFilter::OnCarVelocity` (`RBR!0x006249c0`):
/// `fRadWidth = (speed < 10.0) ? 0.0 : min((speed - 10.0) * 0.01, 0.4)` (saturates at `50 m/s = 180 km/h`).
#[must_use]
pub fn compute_warp_speed_rad_width(speed_mps: f32) -> f32 {
    if !speed_mps.is_finite() || speed_mps < 10.0 {
        0.0
    } else {
        ((speed_mps - 10.0) * 0.01).clamp(0.0, 0.4)
    }
}

/// Retail `CTrailFilter::Update` (`RBR!0x00625520`): `fTrailFade = timer * 0.125` (`0.5 -> 0.0` over `4 s`).
#[must_use]
pub fn compute_crash_trail_fade(timer_s: f32) -> f32 {
    if !timer_s.is_finite() || timer_s <= 0.0 {
        0.0
    } else {
        (timer_s * 0.125).clamp(0.0, 0.5)
    }
}

/// Retail `CTrailFilter::OnCollisionImpulse` (`RBR!0x006254f0`) trigger threshold (`7000.0 N·s`).
pub const RETAIL_TRAIL_CRASH_IMPULSE_NS: f32 = 7000.0;
/// Retail `CTrailFilter` post-crash blur hold duration (`4.0 s`).
pub const RETAIL_TRAIL_DURATION_S: f32 = 4.0;

/// Computes per-viewport half-texel-inset UV clamp bounds `[u0, v0, u1, v1]` for multi-view isolation.
fn compute_uv_bounds(vp: [u32; 4], tw: u32, th: u32, multi: bool) -> [f32; 4] {
    if !multi {
        return [0.0, 0.0, 1.0, 1.0];
    }
    let iw = 1.0 / tw.max(1) as f32;
    let ih = 1.0 / th.max(1) as f32;
    let u0 = ((vp[0] as f32 + 0.5) * iw).clamp(0.0, 1.0);
    let v0 = ((vp[1] as f32 + 0.5) * ih).clamp(0.0, 1.0);
    let u1 = (((vp[0] + vp[2]) as f32 - 0.5) * iw).clamp(u0, 1.0);
    let v1 = (((vp[1] + vp[3]) as f32 - 0.5) * ih).clamp(v0, 1.0);
    [u0, v0, u1, v1]
}

const MAX_PP_VIEWS: usize = 3;

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct PostProcessUniform {
    params: [f32; 4],
    flags: [f32; 4],
    uv_bounds: [f32; 4],
    /// Secondary texture UV clamp box (`A5-O2-1`: quarter-res `q_bounds` for `Glow` combine so
    /// bilinear sampling of `glow_a` never bleeds across VR SBS / openRBRTriples seams).
    secondary_uv_bounds: [f32; 4],
}

struct GlowTargets {
    width: u32,
    height: u32,
    _tex_a: wgpu::Texture,
    view_a: wgpu::TextureView,
    _tex_b: wgpu::Texture,
    view_b: wgpu::TextureView,
}

struct TrailTargets {
    _tex_a: wgpu::Texture,
    view_a: wgpu::TextureView,
    _tex_b: wgpu::Texture,
    view_b: wgpu::TextureView,
    prev_is_b: bool,
    primed: bool,
}

struct PostProcessTargets {
    width: u32,
    height: u32,
    _scene_tex: wgpu::Texture,
    scene_view: wgpu::TextureView,
    glow: Option<GlowTargets>,
    trail: Option<TrailTargets>,
}

/// Zero-overhead-when-OFF GPU post-processor implementing all 6 active retail `filter.rbz` effects.
pub(crate) struct PostProcessRenderer {
    color_format: wgpu::TextureFormat,
    srgb_target: bool,
    bgl: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    single_pass_pipeline: wgpu::RenderPipeline,
    glow_downsample_pipeline: wgpu::RenderPipeline,
    glow_blur_pipeline: wgpu::RenderPipeline,
    glow_combine_pipeline: wgpu::RenderPipeline,
    trail_blend_pipeline: wgpu::RenderPipeline,
    main_uniform_bufs: [wgpu::Buffer; MAX_PP_VIEWS],
    aux_uniform_buf: wgpu::Buffer,
    blur_v_uniform_bufs: [wgpu::Buffer; MAX_PP_VIEWS],
    targets: Option<PostProcessTargets>,
    active_filter: RetailImageFilter,
    car_speed_mps: f32,
    crash_trail_timer_s: f32,
}

impl PostProcessRenderer {
    pub(crate) const PIPELINE_COUNT: usize = 5;

    pub(crate) fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let srgb_target = color_format.has_srgb_suffix();
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("pp_linear_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("pp_bgl"),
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
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("pp_pipeline_layout"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_post_process_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("post_process.wgsl").into()),
        });
        let make_pipe = |label: &str, entry: &str, target_fmt: wgpu::TextureFormat| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_fullscreen"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &[],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(entry),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: target_fmt,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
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
            })
        };

        let single_pass_pipeline = make_pipe("pp_single_pass", "fs_single_pass", color_format);
        let glow_downsample_pipeline = make_pipe(
            "pp_glow_downsample",
            "fs_glow_downsample",
            wgpu::TextureFormat::Rgba8Unorm,
        );
        let glow_blur_pipeline = make_pipe(
            "pp_glow_blur",
            "fs_glow_blur",
            wgpu::TextureFormat::Rgba8Unorm,
        );
        let glow_combine_pipeline = make_pipe("pp_glow_combine", "fs_glow_combine", color_format);
        let trail_blend_pipeline = make_pipe(
            "pp_trail_blend",
            "fs_trail_blend",
            wgpu::TextureFormat::Rgba8Unorm,
        );

        let make_ubo = |label: &str| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: std::mem::size_of::<PostProcessUniform>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };

        Self {
            color_format,
            srgb_target,
            bgl,
            sampler,
            single_pass_pipeline,
            glow_downsample_pipeline,
            glow_blur_pipeline,
            glow_combine_pipeline,
            trail_blend_pipeline,
            main_uniform_bufs: std::array::from_fn(|_| make_ubo("pp_main_ubo")),
            aux_uniform_buf: make_ubo("pp_aux_ubo"),
            blur_v_uniform_bufs: std::array::from_fn(|_| make_ubo("pp_blur_v_ubo")),
            targets: None,
            active_filter: RetailImageFilter::Off,
            car_speed_mps: 0.0,
            crash_trail_timer_s: 0.0,
        }
    }

    #[must_use]
    pub(crate) const fn active_filter(&self) -> RetailImageFilter {
        self.active_filter
    }

    #[must_use]
    pub(crate) const fn is_active(&self) -> bool {
        !matches!(self.active_filter, RetailImageFilter::Off)
    }

    #[must_use]
    pub(crate) const fn has_allocated_targets(&self) -> bool {
        self.targets.is_some()
    }

    #[must_use]
    pub(crate) const fn crash_trail_timer_s(&self) -> f32 {
        self.crash_trail_timer_s
    }

    pub(crate) fn set_filter(&mut self, filter: RetailImageFilter) {
        if self.active_filter != filter {
            self.active_filter = filter;
            if matches!(filter, RetailImageFilter::Off) {
                // Free all offscreen post-process targets immediately when OFF!
                self.targets = None;
            } else if let Some(t) = self.targets.as_mut() {
                if !matches!(filter, RetailImageFilter::Glow) {
                    t.glow = None;
                }
                if !matches!(filter, RetailImageFilter::FakeMotionBlur) {
                    t.trail = None;
                } else if let Some(tr) = t.trail.as_mut() {
                    tr.primed = false;
                }
            }
        }
    }

    pub(crate) fn set_car_speed_mps(&mut self, speed_mps: f32) {
        self.car_speed_mps = if speed_mps.is_finite() {
            speed_mps.abs().clamp(0.0, 200.0)
        } else {
            0.0
        };
    }

    /// Triggers retail `CTrailFilter::OnCollisionImpulse` (`RBR!0x006254f0`) when `impulse_ns > 7000`.
    pub(crate) fn notify_crash_impulse(&mut self, impulse_ns: f32) {
        if impulse_ns.is_finite() && impulse_ns > RETAIL_TRAIL_CRASH_IMPULSE_NS {
            self.crash_trail_timer_s = RETAIL_TRAIL_DURATION_S;
        }
    }

    /// Advances `CTrailFilter::Update(dt)` (`RBR!0x00625520`).
    pub(crate) fn step(&mut self, dt: f32) {
        if dt.is_finite() && dt > 0.0 && self.crash_trail_timer_s > 0.0 {
            self.crash_trail_timer_s = (self.crash_trail_timer_s - dt.clamp(0.0, 0.25)).max(0.0);
        }
    }

    /// Invalidates cached `CTrailFilter` history (called while pause/menu overlay is open so
    /// resuming never blends against a stale pre-pause frame).
    pub(crate) fn invalidate_trail_history(&mut self) {
        if let Some(t) = self.targets.as_mut()
            && let Some(tr) = t.trail.as_mut()
        {
            tr.primed = false;
        }
    }

    /// Resets transient history/timers on scene reload without rebuilding any GPU pipelines.
    pub(crate) fn reset_for_scene(&mut self) {
        self.car_speed_mps = 0.0;
        self.crash_trail_timer_s = 0.0;
        self.invalidate_trail_history();
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) fn is_trail_primed(&self) -> bool {
        self.targets
            .as_ref()
            .and_then(|t| t.trail.as_ref())
            .is_some_and(|tr| tr.primed)
    }

    fn create_rt(
        device: &wgpu::Device,
        label: &str,
        width: u32,
        height: u32,
        format: wgpu::TextureFormat,
    ) -> (wgpu::Texture, wgpu::TextureView) {
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d {
                width: width.max(1),
                height: height.max(1),
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        (tex, view)
    }

    /// Ensures offscreen post-process targets exist for the active filter (`None` when `Off`)
    /// and returns the intermediate scene resolve view to render 3D + flares + windscreen into.
    pub(crate) fn prepare_scene_target(
        &mut self,
        device: &wgpu::Device,
        width: u32,
        height: u32,
    ) -> Option<&wgpu::TextureView> {
        if matches!(self.active_filter, RetailImageFilter::Off) {
            self.targets = None;
            return None;
        }
        let w = width.max(1);
        let h = height.max(1);
        let recreate = self
            .targets
            .as_ref()
            .is_none_or(|t| t.width != w || t.height != h);
        if recreate {
            let (scene_tex, scene_view) =
                Self::create_rt(device, "pp_scene_resolve", w, h, self.color_format);
            self.targets = Some(PostProcessTargets {
                width: w,
                height: h,
                _scene_tex: scene_tex,
                scene_view,
                glow: None,
                trail: None,
            });
        }
        let t = self.targets.as_mut()?;
        if matches!(self.active_filter, RetailImageFilter::Glow) && t.glow.is_none() {
            let qw = (w / 4).max(1);
            let qh = (h / 4).max(1);
            let (tex_a, view_a) =
                Self::create_rt(device, "pp_glow_a", qw, qh, wgpu::TextureFormat::Rgba8Unorm);
            let (tex_b, view_b) =
                Self::create_rt(device, "pp_glow_b", qw, qh, wgpu::TextureFormat::Rgba8Unorm);
            t.glow = Some(GlowTargets {
                width: qw,
                height: qh,
                _tex_a: tex_a,
                view_a,
                _tex_b: tex_b,
                view_b,
            });
        }
        if matches!(self.active_filter, RetailImageFilter::FakeMotionBlur) && t.trail.is_none() {
            let (tex_a, view_a) =
                Self::create_rt(device, "pp_trail_a", w, h, wgpu::TextureFormat::Rgba8Unorm);
            let (tex_b, view_b) =
                Self::create_rt(device, "pp_trail_b", w, h, wgpu::TextureFormat::Rgba8Unorm);
            t.trail = Some(TrailTargets {
                _tex_a: tex_a,
                view_a,
                _tex_b: tex_b,
                view_b,
                prev_is_b: true,
                primed: false,
            });
        }
        Some(&t.scene_view)
    }

    fn make_bg(
        bgl: &wgpu::BindGroupLayout,
        sampler: &wgpu::Sampler,
        device: &wgpu::Device,
        primary: &wgpu::TextureView,
        secondary: &wgpu::TextureView,
        ubo: &wgpu::Buffer,
    ) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pp_bg"),
            layout: bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(primary),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(secondary),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: ubo.as_entire_binding(),
                },
            ],
        })
    }

    fn run_fullscreen_pass(
        encoder: &mut wgpu::CommandEncoder,
        label: &str,
        dst: &wgpu::TextureView,
        pipeline: &wgpu::RenderPipeline,
        bg: &wgpu::BindGroup,
        scissor: Option<[u32; 4]>,
        clear: bool,
    ) {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some(label),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: dst,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: if clear {
                        wgpu::LoadOp::Clear(wgpu::Color::BLACK)
                    } else {
                        wgpu::LoadOp::Load
                    },
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        if let Some([sx, sy, sw, sh]) = scissor {
            if sw == 0 || sh == 0 {
                return;
            }
            pass.set_scissor_rect(sx, sy, sw, sh);
        }
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, bg, &[]);
        pass.draw(0..3, 0..1);
    }

    /// Executes the active retail image filter from `pp_scene_resolve` into `target_view`,
    /// isolating per-viewport UV clamp boxes & radial centers when `viewports.len() > 1`
    /// (VR SBS eyes or openRBRTriples monitors).
    pub(crate) fn render(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        viewports: &[[u32; 4]],
    ) {
        let filter = self.active_filter;
        if matches!(filter, RetailImageFilter::Off) {
            return;
        }
        let srgb_flag = if self.srgb_target { 1.0 } else { 0.0 };
        let Some(t) = self.targets.as_mut() else {
            return;
        };
        let full_w = t.width.max(1);
        let full_h = t.height.max(1);
        let inv_w = 1.0 / full_w as f32;
        let inv_h = 1.0 / full_h as f32;
        let multi = viewports.len() > 1;
        let effective_vps: &[[u32; 4]] = if viewports.is_empty() {
            &[[0, 0, full_w, full_h]]
        } else {
            &viewports[..viewports.len().min(MAX_PP_VIEWS)]
        };
        let uv_bounds_for = |vp: [u32; 4], tw: u32, th: u32| -> [f32; 4] {
            compute_uv_bounds(vp, tw, th, multi)
        };

        match filter {
            RetailImageFilter::Off => {}
            RetailImageFilter::Sepia
            | RetailImageFilter::RobertsEdge
            | RetailImageFilter::WarpSpeed
            | RetailImageFilter::Negative => {
                let param0 = if matches!(filter, RetailImageFilter::WarpSpeed) {
                    compute_warp_speed_rad_width(self.car_speed_mps)
                } else {
                    0.0
                };
                for (i, &vp) in effective_vps.iter().enumerate() {
                    if vp[2] == 0 || vp[3] == 0 {
                        continue;
                    }
                    let bounds = uv_bounds_for(vp, full_w, full_h);
                    let u = PostProcessUniform {
                        params: [filter as u8 as f32, param0, inv_w, inv_h],
                        flags: [0.0, 0.0, srgb_flag, 0.0],
                        uv_bounds: bounds,
                        secondary_uv_bounds: bounds,
                    };
                    queue.write_buffer(&self.main_uniform_bufs[i], 0, bytemuck::bytes_of(&u));
                    let bg = Self::make_bg(
                        &self.bgl,
                        &self.sampler,
                        device,
                        &t.scene_view,
                        &t.scene_view,
                        &self.main_uniform_bufs[i],
                    );
                    Self::run_fullscreen_pass(
                        encoder,
                        "rbr_pp_single_pass",
                        target_view,
                        &self.single_pass_pipeline,
                        &bg,
                        if multi { Some(vp) } else { None },
                        i == 0,
                    );
                }
            }
            RetailImageFilter::Glow => {
                let Some(glow) = t.glow.as_ref() else {
                    return;
                };
                let gw = glow.width.max(1);
                let gh = glow.height.max(1);
                let q_inv_w = 1.0 / gw as f32;
                let q_inv_h = 1.0 / gh as f32;
                // Compute scaled quarter-res scissors for multi-view isolation.
                let mut q_vps: [[u32; 4]; MAX_PP_VIEWS] = [[0, 0, gw, gh]; MAX_PP_VIEWS];
                for (i, &vp) in effective_vps.iter().enumerate() {
                    let qx = ((vp[0] as u64 * gw as u64) / full_w as u64) as u32;
                    let qy = ((vp[1] as u64 * gh as u64) / full_h as u64) as u32;
                    let qx1 = ((((vp[0] + vp[2]) as u64 * gw as u64) / full_w as u64) as u32).min(gw);
                    let qy1 = ((((vp[1] + vp[3]) as u64 * gh as u64) / full_h as u64) as u32).min(gh);
                    q_vps[i] = [qx.min(gw.saturating_sub(1)), qy.min(gh.saturating_sub(1)), qx1.saturating_sub(qx), qy1.saturating_sub(qy)];
                    let q_bounds = uv_bounds_for(q_vps[i], gw, gh);
                    let u_main = PostProcessUniform {
                        params: [2.0, 0.0, inv_w, inv_h],
                        flags: [0.0, 0.0, srgb_flag, 0.0],
                        uv_bounds: uv_bounds_for(vp, full_w, full_h),
                        secondary_uv_bounds: q_bounds,
                    };
                    // Retail `CGaussianFilter::Render` (`RBR!0x0062407b`, `STAGE-B-S6-6`): binds
                    // `v_bloom` before the ping-pong branch so `h_bloom` is never bound (all 8
                    // quarter-res ping-pong passes run vertical blur).
                    let u_v = PostProcessUniform {
                        params: [2.0, 0.0, q_inv_w, q_inv_h],
                        flags: [0.0, 1.0, 0.0, 0.0],
                        uv_bounds: q_bounds,
                        secondary_uv_bounds: q_bounds,
                    };
                    queue.write_buffer(&self.main_uniform_bufs[i], 0, bytemuck::bytes_of(&u_main));
                    queue.write_buffer(&self.blur_v_uniform_bufs[i], 0, bytemuck::bytes_of(&u_v));
                }

                // Pass 0: bright-pass downsample `scene -> glow_a`.
                for (i, _) in effective_vps.iter().enumerate() {
                    let bg_ds = Self::make_bg(
                        &self.bgl,
                        &self.sampler,
                        device,
                        &t.scene_view,
                        &t.scene_view,
                        &self.main_uniform_bufs[i],
                    );
                    Self::run_fullscreen_pass(
                        encoder,
                        "rbr_pp_glow_downsample",
                        &glow.view_a,
                        &self.glow_downsample_pipeline,
                        &bg_ds,
                        if multi { Some(q_vps[i]) } else { None },
                        i == 0,
                    );
                }
                // Retail `0x0062407b`: 8 vertical-only `v_bloom` ping-pong passes (`glow_a <-> glow_b`).
                let bg_ab: Vec<wgpu::BindGroup> = (0..effective_vps.len())
                    .map(|i| {
                        Self::make_bg(
                            &self.bgl,
                            &self.sampler,
                            device,
                            &glow.view_a,
                            &glow.view_a,
                            &self.blur_v_uniform_bufs[i],
                        )
                    })
                    .collect();
                let bg_ba: Vec<wgpu::BindGroup> = (0..effective_vps.len())
                    .map(|i| {
                        Self::make_bg(
                            &self.bgl,
                            &self.sampler,
                            device,
                            &glow.view_b,
                            &glow.view_b,
                            &self.blur_v_uniform_bufs[i],
                        )
                    })
                    .collect();
                for _ in 0..4 {
                    for (i, bg_v) in bg_ab.iter().enumerate() {
                        Self::run_fullscreen_pass(
                            encoder,
                            "rbr_pp_glow_blur_v1",
                            &glow.view_b,
                            &self.glow_blur_pipeline,
                            bg_v,
                            if multi { Some(q_vps[i]) } else { None },
                            i == 0,
                        );
                    }
                    for (i, bg_v) in bg_ba.iter().enumerate() {
                        Self::run_fullscreen_pass(
                            encoder,
                            "rbr_pp_glow_blur_v2",
                            &glow.view_a,
                            &self.glow_blur_pipeline,
                            bg_v,
                            if multi { Some(q_vps[i]) } else { None },
                            i == 0,
                        );
                    }
                }
                // Final combine: `scene + glow_a * 0.2 -> target_view`.
                for (i, &vp) in effective_vps.iter().enumerate() {
                    let bg_combine = Self::make_bg(
                        &self.bgl,
                        &self.sampler,
                        device,
                        &t.scene_view,
                        &glow.view_a,
                        &self.main_uniform_bufs[i],
                    );
                    Self::run_fullscreen_pass(
                        encoder,
                        "rbr_pp_glow_combine",
                        target_view,
                        &self.glow_combine_pipeline,
                        &bg_combine,
                        if multi { Some(vp) } else { None },
                        i == 0,
                    );
                }
            }
            RetailImageFilter::FakeMotionBlur => {
                let Some(trail) = t.trail.as_mut() else {
                    return;
                };
                let fade = if trail.primed {
                    compute_crash_trail_fade(self.crash_trail_timer_s)
                } else {
                    0.0
                };
                let u_blend = PostProcessUniform {
                    params: [6.0, fade, inv_w, inv_h],
                    flags: [0.0, 0.0, srgb_flag, 0.0],
                    uv_bounds: [0.0, 0.0, 1.0, 1.0],
                    secondary_uv_bounds: [0.0, 0.0, 1.0, 1.0],
                };
                let u_blit = PostProcessUniform {
                    params: [6.0, 0.0, inv_w, inv_h],
                    flags: [0.0, 0.0, srgb_flag, 0.0],
                    uv_bounds: [0.0, 0.0, 1.0, 1.0],
                    secondary_uv_bounds: [0.0, 0.0, 1.0, 1.0],
                };
                queue.write_buffer(&self.aux_uniform_buf, 0, bytemuck::bytes_of(&u_blend));
                queue.write_buffer(&self.main_uniform_bufs[0], 0, bytemuck::bytes_of(&u_blit));

                let (prev_view, dst_view) = if trail.prev_is_b {
                    (&trail.view_b, &trail.view_a)
                } else {
                    (&trail.view_a, &trail.view_b)
                };
                let bg_blend = Self::make_bg(
                    &self.bgl,
                    &self.sampler,
                    device,
                    &t.scene_view,
                    prev_view,
                    &self.aux_uniform_buf,
                );
                Self::run_fullscreen_pass(
                    encoder,
                    "rbr_pp_trail_blend",
                    dst_view,
                    &self.trail_blend_pipeline,
                    &bg_blend,
                    None,
                    true,
                );
                let bg_blit = Self::make_bg(
                    &self.bgl,
                    &self.sampler,
                    device,
                    dst_view,
                    dst_view,
                    &self.main_uniform_bufs[0],
                );
                Self::run_fullscreen_pass(
                    encoder,
                    "rbr_pp_trail_blit",
                    target_view,
                    &self.single_pass_pipeline,
                    &bg_blit,
                    None,
                    true,
                );
                trail.prev_is_b = !trail.prev_is_b;
                trail.primed = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1d_b3_post_process_filter_curves_and_retail_names() {
        assert_eq!(RetailImageFilter::Off.display_name(), "");
        assert_eq!(RetailImageFilter::Sepia.display_name(), "SepiaFilter");
        assert_eq!(RetailImageFilter::Glow.display_name(), "Glow");
        assert_eq!(
            RetailImageFilter::RobertsEdge.display_name(),
            "Edge Detection (Roberts)"
        );
        assert_eq!(RetailImageFilter::WarpSpeed.display_name(), "Warp Speed");
        assert_eq!(RetailImageFilter::Negative.display_name(), "Negative");
        assert_eq!(
            RetailImageFilter::FakeMotionBlur.display_name(),
            "Fake motion blur"
        );
        assert_eq!(RetailImageFilter::FakeMotionBlur.next(), RetailImageFilter::Off);

        // `CRadialFilter::OnCarVelocity` (`RBR!0x006249c0`): 0 below 10 m/s, linear to 0.4 at 50 m/s.
        assert_eq!(compute_warp_speed_rad_width(0.0), 0.0);
        assert_eq!(compute_warp_speed_rad_width(9.99), 0.0);
        assert!((compute_warp_speed_rad_width(30.0) - 0.2).abs() < 1e-6);
        assert!((compute_warp_speed_rad_width(50.0) - 0.4).abs() < 1e-6);
        assert!((compute_warp_speed_rad_width(90.0) - 0.4).abs() < 1e-6);

        // `CTrailFilter::Update` (`RBR!0x00625520`): `timer * 0.125` (`0.5 -> 0.0` over `4 s`).
        assert_eq!(compute_crash_trail_fade(0.0), 0.0);
        assert!((compute_crash_trail_fade(4.0) - 0.5).abs() < 1e-6);
        assert!((compute_crash_trail_fade(2.0) - 0.25).abs() < 1e-6);

        // A5-O2-1: Glow quarter-res `secondary_uv_bounds` clamps SBS view 0's rightmost full-res
        // pixel (`639.5 / 1280 = 159.875 / 320`) down to `159.5 / 320`, preventing bilinear bleed
        // from view 1's leftmost texel `160`!
        let q_bounds = compute_uv_bounds([0, 0, 160, 180], 320, 180, true);
        let full_right_u = 639.5f32 / 1280.0;
        let clamped_u = full_right_u.clamp(q_bounds[0], q_bounds[2]);
        assert!(
            clamped_u <= 159.5 / 320.0 + 1e-6 && full_right_u > 159.5 / 320.0,
            "A5-O2-1: quarter-res secondary_uv_bounds must clamp seam u ({full_right_u} -> {clamped_u})"
        );
        assert!(
            include_str!("post_process.wgsl").contains("pp.secondary_uv_bounds"),
            "A5-O2-1: fs_glow_combine must clamp tex_secondary UV against pp.secondary_uv_bounds"
        );
    }
}
