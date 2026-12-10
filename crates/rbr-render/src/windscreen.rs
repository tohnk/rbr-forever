//! 2D interior windscreen raindrop accumulation, wiper-blade arc clearing, fading wiper trails,
//! and impact-driven cracked glass (`Textures/WS_Broken.dds`) overlay.
//!
//! Independently derived from RBR's `NParticleSystem2D::CParticleSystem` (`RBR!0x00450d60`,
//! `0x00451770`, `0x00451e00`, `0x00451f00`, `0x005f23f0`, `0x005f3960`, `0x005f5960`,
//! `0x005f5c30`, `0x005f5ff0`, `0x005f6820`, `0x005f7d40`).
//!
//! Provenance: rbr_sse_non4gb:0x00450d60, rbr_sse_non4gb:0x00451770, rbr_sse_non4gb:0x00451e00, rbr_sse_non4gb:0x00451f00, rbr_sse_non4gb:0x005f2270, rbr_sse_non4gb:0x005f23f0, rbr_sse_non4gb:0x005f3960, rbr_sse_non4gb:0x005f5960, rbr_sse_non4gb:0x005f5c30, rbr_sse_non4gb:0x005f5ff0, rbr_sse_non4gb:0x005f6820, rbr_sse_non4gb:0x005f7d40

use bytemuck::{Pod, Zeroable};

use rbr_formats::ini::Part2DConfig;

use crate::particle_atlas::{
    ShippedSpriteAtlases, WINDSCREEN_LAYER_SIZE, WS_LAYER_BROKEN, WS_LAYER_BUG_SPLASH,
    WS_LAYER_CAM_ADD, WS_LAYER_CAM_SUB, WS_LAYER_RAIN2_ADD, WS_LAYER_RAIN2_SUB,
    WS_LAYER_RAIN3_ADD, WS_LAYER_RAIN3_SUB, WS_LAYER_RAIN_ADD, WS_LAYER_RAIN_END_ADD,
    WS_LAYER_RAIN_END_SUB, WS_LAYER_RAIN_STREAK, WS_LAYER_RAIN_STREAK_SUB, WS_LAYER_RAIN_SUB,
    WS_LAYER_SNOW_ADD, WS_LAYER_SNOW_SUB, WS_LAYER_WIPER_EDGE_ADD, WS_LAYER_WIPER_EDGE_SUB,
    WS_LAYER_WIPER_TRAIL,
};

const MAX_DROPS: usize = 220;
const MAX_WIPER_TRAILS: usize = 48;
const MAX_WIPER_BEADS: usize = 32;
const MAX_BUG_SPLASHES: usize = 16;
/// Maximum screen-space quads across Add, ReverseSubtract, and Alpha passes (0 new pipelines).
const MAX_WS_QUADS: usize = MAX_DROPS * 3 + MAX_WIPER_TRAILS + MAX_WIPER_BEADS * 2 + MAX_BUG_SPLASHES + 4;

/// Asymmetric twin parallel wiper pivots & inner/outer radii in normalized windscreen UV
/// `(x in 0..1, y in 0..1 top->bottom)` matching retail `RBR!0x005f8a50` (`DAT_0167e820` /
/// `DAT_0167e828` in `0x005f5960`: left `(0.30, 0.0)` `R ∈ [0.27, 0.94]`, right `(1.10, 0.0)`
/// `R ∈ [0.50, 0.92]` in bottom-up windscreen UV -> `v = 1.0` in top-down UV).
const LEFT_WIPER_PIVOT: [f32; 2] = [0.30, 1.0];
const LEFT_WIPER_R_MIN: f32 = 0.27;
const LEFT_WIPER_R_MAX: f32 = 0.94;
const RIGHT_WIPER_PIVOT: [f32; 2] = [1.10, 1.0];
const RIGHT_WIPER_R_MIN: f32 = 0.50;
const RIGHT_WIPER_R_MAX: f32 = 0.92;

/// Retail median `.sgc` `k_windscreen` geometric aspect `W / H` across all 108 shipped cars
/// (`HedgeHog3D.dll!0x100201b0` + `RBR!0x005f6930`: `1.441..=2.434`, median `1.633`).
const MEDIAN_WINDSCREEN_QUAD_ASPECT: f32 = 1.633;

/// Aspect-compensated horizontal span factor shared identically by wiper droplet clearing and
/// rendered wiper-trail arcs so wiper sweeps stay circular across 4:3, 16:9, and 21:9 viewports
/// while scaling proportionally to per-car `.sgc` `k_windscreen` quad aspect (`RBR!0x005f6930`).
pub(crate) fn effective_wiper_x_scale_with_car(
    aspect: f32,
    car_windscreen_aspect: Option<f32>,
) -> f32 {
    let a = if aspect.is_finite() { aspect.max(0.5) } else { 16.0 / 9.0 };
    let car_factor = car_windscreen_aspect
        .filter(|v| v.is_finite() && *v > 0.5)
        .map_or(1.0, |ws| (ws.clamp(1.0, 3.0) / MEDIAN_WINDSCREEN_QUAD_ASPECT).clamp(0.70, 1.45));
    ((0.96 * car_factor) / a).clamp(0.35, 1.25)
}

#[cfg(test)]
fn effective_wiper_x_scale(aspect: f32) -> f32 {
    effective_wiper_x_scale_with_car(aspect, None)
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct WsVertex {
    pos_ndc: [f32; 2],
    uv: [f32; 2],
    color: [f32; 4],
    params: [f32; 2],
}

#[derive(Debug, Clone, Copy)]
struct WindscreenDrop {
    /// Normalized screen UV `[0..1, 0..1]` (`0,0` = top-left, `1,1` = bottom-right).
    u: f32,
    v: f32,
    radius: f32,
    age_s: f32,
    life_s: f32,
    /// `true` once car airflow (`speed_mps * 0.036 > 0.25`, `RBR!0x005f6820`/`0x005f3960`) turns
    /// this drop into an upward-running rain streak (`RainTrailMid` + `RainTrailEnd`).
    streaking: bool,
    is_snow: bool,
    /// Retail 3-tier rain sprite variant (`0=WS_Rain`, `1=WS_Rain2`, `2=WS_Rain3`; `RBR!0x00452020`).
    tier: u8,
    /// `true` for Mode-7 external camera lens droplets (`WS_rain_blur{_sub}` / `Camera Dirt`).
    camera_lens: bool,
    /// Previous signed side relative to left/right wiper blades (`RBR!0x005f5960` bits `2`/`3`).
    side_left: bool,
    side_right: bool,
}

#[derive(Debug, Clone, Copy)]
struct WiperEdgeBead {
    u: f32,
    v: f32,
    radius: f32,
    age_s: f32,
    life_s: f32,
}

#[derive(Debug, Clone, Copy)]
struct BugSplash {
    u: f32,
    v: f32,
    radius: f32,
    age_s: f32,
    life_s: f32,
    side_left: bool,
    side_right: bool,
    color: [f32; 4],
}

#[derive(Debug, Clone, Copy)]
struct WiperTrailQuad {
    pivot: [f32; 2],
    r_min: f32,
    r_max: f32,
    angle_a: f32,
    angle_b: f32,
    age_s: f32,
    life_s: f32,
}

/// Live cockpit windscreen overlay parameters fed from physics/weather/camera state each frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct WindscreenOverlayInput {
    /// `true` when rendering from an interior cockpit/backseat view (or forced in tests).
    pub visible: bool,
    /// Active rain/snow precipitation density in `[0.0, 1.0]`.
    pub precip_intensity: f32,
    /// `true` for snow precipitation (`WS_Snow_add`), `false` for rain (`WS_Rain_*`).
    pub is_snow: bool,
    /// Current forward vehicle speed (m/s), used for airflow streaking (`speed * 0.036 > 0.25`).
    pub speed_mps: f32,
    /// Water wading splash depth (m); bursts droplets onto windscreen when splashing through fords.
    pub water_depth_m: f32,
    /// Live wiper sweep angle in `[0.0, 1.38]` rad (`0.0` = parked right, `1.10` = full left sweep).
    pub wiper_angle_rad: f32,
    /// `true` while wipers are actively sweeping.
    pub wipers_active: bool,
    /// Windshield fracture severity in `[0.0, 1.0]` (`Textures/WS_Broken.dds`, `RBR!0x00451770`).
    pub crack_damage: f32,
}

/// GPU sub-renderer for 2D windscreen rain droplets, wiper-cleared arcs, smear trails, and cracks.
///
/// Uses retail's 3 distinct blend states (`RBR!0x00451c60..0x00451dfa`):
/// - `additive_pipeline` (`[esi+0x5c]`: `SRCALPHA + ONE`, `Add`) for `WS_Rain_Add`, `WS_Rain_Adddropline`, `WS_Snow_add`, `WS_Wiper_Trail`
/// - `rev_subtract_pipeline` (`[esi+0x60]`: `SRCALPHA + ONE`, `ReverseSubtract`) for `WS_Rain_Sub`
/// - `alpha_pipeline` (`[esi+0x64]`: `SRCALPHA + INVSRCALPHA`, `Add`) for `WS_Broken`
pub(crate) struct WindscreenRenderer {
    additive_pipeline: wgpu::RenderPipeline,
    rev_subtract_pipeline: wgpu::RenderPipeline,
    alpha_pipeline: wgpu::RenderPipeline,
    tex_bg: wgpu::BindGroup,
    tex: wgpu::Texture,
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    verts_cpu: Vec<WsVertex>,
    add_index_range: std::ops::Range<u32>,
    sub_index_range: std::ops::Range<u32>,
    alpha_index_range: std::ops::Range<u32>,

    drops: Vec<WindscreenDrop>,
    trails: Vec<WiperTrailQuad>,
    wiper_beads: Vec<WiperEdgeBead>,
    bug_splashes: Vec<BugSplash>,
    spawn_accum: f32,
    bug_spawn_accum: f32,
    lens_dirt_accum: f32,
    part2d_config: Part2DConfig,
    camera_lens_mode: bool,
    camera_dirt_rate: f32,
    rng_state: u32,
    prev_wiper_angle_rad: f32,
    last_trail_blade_ang: f32,
    last_viewport_aspect: f32,
    car_windscreen_aspect: Option<f32>,
    wiper_pivots: [[f32; 2]; 2],
    last_input: WindscreenOverlayInput,
    wiped_count_total: u64,
}

impl WindscreenRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        color_format: wgpu::TextureFormat,
        atlases: &ShippedSpriteAtlases,
    ) -> Self {
        let (tex, tex_view) = ShippedSpriteAtlases::upload_rgba8_array(
            device,
            queue,
            "windscreen_atlas_2d_array",
            WINDSCREEN_LAYER_SIZE,
            &atlases.windscreen_layers,
        );
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("windscreen_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("windscreen_tex_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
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
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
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
        let ws_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("windscreen_uniform_buf"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let ws_encode_srgb = [if color_format.has_srgb_suffix() { 0.0f32 } else { 1.0 }, 0.0, 0.0, 0.0];
        queue.write_buffer(&ws_uniform_buf, 0, bytemuck::cast_slice(&ws_encode_srgb));
        let tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("windscreen_tex_bg"),
            layout: &tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&tex_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: ws_uniform_buf.as_entire_binding(),
                },
            ],
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_windscreen_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("windscreen.wgsl").into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("windscreen_pipeline_layout"),
            bind_group_layouts: &[Some(&tex_bgl)],
            immediate_size: 0,
        });

        let make_ws_pipeline = |label: &str, blend: wgpu::BlendState| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_windscreen"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &[Some(wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<WsVertex>() as wgpu::BufferAddress,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &[
                            wgpu::VertexAttribute {
                                offset: 0,
                                shader_location: 0,
                                format: wgpu::VertexFormat::Float32x2,
                            },
                            wgpu::VertexAttribute {
                                offset: 8,
                                shader_location: 1,
                                format: wgpu::VertexFormat::Float32x2,
                            },
                            wgpu::VertexAttribute {
                                offset: 16,
                                shader_location: 2,
                                format: wgpu::VertexFormat::Float32x4,
                            },
                            wgpu::VertexAttribute {
                                offset: 32,
                                shader_location: 3,
                                format: wgpu::VertexFormat::Float32x2,
                            },
                        ],
                    })],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_windscreen"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_format,
                        blend: Some(blend),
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
        let additive_pipeline = make_ws_pipeline(
            "windscreen_additive_pipeline",
            wgpu::BlendState {
                color: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::SrcAlpha,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
                alpha: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::Zero,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
            },
        );
        let rev_subtract_pipeline = make_ws_pipeline(
            "windscreen_rev_subtract_pipeline",
            wgpu::BlendState {
                color: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::SrcAlpha,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::ReverseSubtract,
                },
                alpha: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::Zero,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
            },
        );
        let alpha_pipeline = make_ws_pipeline(
            "windscreen_alpha_pipeline",
            wgpu::BlendState::ALPHA_BLENDING,
        );

        let vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("windscreen_vb"),
            size: (MAX_WS_QUADS * 4 * std::mem::size_of::<WsVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut idx_data = Vec::with_capacity(MAX_WS_QUADS * 6);
        for q in 0..MAX_WS_QUADS as u32 {
            let b = q * 4;
            idx_data.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("windscreen_ib"),
            size: (idx_data.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        ib.slice(..)
            .get_mapped_range_mut()
            .expect("mapped windscreen IB")
            .copy_from_slice(bytemuck::cast_slice(&idx_data));
        ib.unmap();

        Self {
            additive_pipeline,
            rev_subtract_pipeline,
            alpha_pipeline,
            tex_bg,
            tex,
            vb,
            ib,
            verts_cpu: Vec::with_capacity(MAX_WS_QUADS * 4),
            add_index_range: 0..0,
            sub_index_range: 0..0,
            alpha_index_range: 0..0,
            drops: Vec::with_capacity(MAX_DROPS),
            trails: Vec::with_capacity(MAX_WIPER_TRAILS),
            wiper_beads: Vec::with_capacity(MAX_WIPER_BEADS),
            bug_splashes: Vec::with_capacity(MAX_BUG_SPLASHES),
            spawn_accum: 0.0,
            bug_spawn_accum: 0.0,
            lens_dirt_accum: 0.0,
            part2d_config: Part2DConfig::default(),
            camera_lens_mode: false,
            camera_dirt_rate: 0.0,
            rng_state: 0x2004_05f5,
            prev_wiper_angle_rad: 0.0,
            last_trail_blade_ang: blade_polar_angle(0.0),
            last_viewport_aspect: 16.0 / 9.0,
            car_windscreen_aspect: None,
            wiper_pivots: [LEFT_WIPER_PIVOT, RIGHT_WIPER_PIVOT],
            last_input: WindscreenOverlayInput::default(),
            wiped_count_total: 0,
        }
    }

    /// Exact retail `NParticleSystem2D` LCG step (`RBR!0x005f71c0`:
    /// `state = state * 0x0200_0081 - 0x19dc_0be3; (state % 0x7fff) / 32766.0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005f71c0
    fn next_rand(&mut self) -> f32 {
        self.rng_state = self
            .rng_state
            .wrapping_mul(0x0200_0081)
            .wrapping_sub(0x19dc_0be3);
        ((self.rng_state % 0x7fff) as f32) * (1.0 / 32_766.0)
    }

    pub(crate) fn clear(&mut self) {
        self.drops.clear();
        self.trails.clear();
        self.wiper_beads.clear();
        self.bug_splashes.clear();
        self.spawn_accum = 0.0;
        self.bug_spawn_accum = 0.0;
        self.lens_dirt_accum = 0.0;
        self.add_index_range = 0..0;
        self.sub_index_range = 0..0;
        self.alpha_index_range = 0..0;
        self.wiped_count_total = 0;
        self.prev_wiper_angle_rad = 0.0;
        self.last_trail_blade_ang = blade_polar_angle(0.0);
        self.last_input = WindscreenOverlayInput::default();
    }

    /// Full scene-swap reset clearing droplets, trails, wiper state, and PRNG seed.
    pub(crate) fn reset_for_scene(&mut self) {
        self.clear();
        self.rng_state = 0x2004_05f5;
        self.last_viewport_aspect = 16.0 / 9.0;
        self.car_windscreen_aspect = None;
        self.wiper_pivots = [LEFT_WIPER_PIVOT, RIGHT_WIPER_PIVOT];
        self.camera_lens_mode = false;
        self.camera_dirt_rate = 0.0;
    }

    /// Applies parsed `Misc/Part2D.ini` 12-channel windscreen parameters (`RBR!0x005f7d40`).
    pub(crate) fn set_part2d_config(&mut self, cfg: Part2DConfig) {
        self.part2d_config = cfg;
    }

    /// Configures Mode-7 external bonnet/bumper camera lens rain & dirt (`RBR!0x005f6ef0`,
    /// `0x005f7040`): when `active == true`, only Slot 0 (`WS_rain_blur{_sub}`) and Slot 11
    /// (`Camera Dirt`) render instead of interior windscreen channels.
    pub(crate) fn set_camera_lens_mode(&mut self, active: bool, dirt_rate: f32) {
        // Retail `RBR!0x005f6f6c`: evict Mode-7 camera lens dirt drops on camera mode transition.
        if active != self.camera_lens_mode {
            self.drops.retain(|d| !d.camera_lens);
            self.lens_dirt_accum = 0.0;
        }
        self.camera_lens_mode = active;
        self.camera_dirt_rate = if dirt_rate.is_finite() {
            dirt_rate.clamp(0.0, 40.0)
        } else {
            0.0
        };
    }

    /// Applies the loaded car's geometric `k_windscreen` quad aspect `W / H` (`RBR!0x005f6930`).
    pub(crate) fn set_car_windscreen_aspect(&mut self, aspect: Option<f32>) {
        self.car_windscreen_aspect = aspect.filter(|v| v.is_finite() && (0.5..=4.0).contains(v));
    }

    /// Applies per-car projected 3D wiper dummy pivots (`LocoMotion.dll!0x1001c340` ->
    /// `RBR!0x005f8590`), falling back to `0x005f8a50` defaults `(0.30, 1.0)` / `(1.10, 1.0)`.
    pub(crate) fn set_car_wiper_pivots(&mut self, pivots: Option<[[f32; 2]; 2]>) {
        self.wiper_pivots = pivots
            .filter(|p| {
                p.iter()
                    .all(|xy| xy[0].is_finite() && xy[1].is_finite() && (-0.5..=1.5).contains(&xy[0]) && (0.4..=1.5).contains(&xy[1]))
            })
            .unwrap_or([LEFT_WIPER_PIVOT, RIGHT_WIPER_PIVOT]);
    }

    /// Refreshes the shipped `WS_Broken.dds` / raindrop sprite array in-place without rebuilding pipelines.
    pub(crate) fn reload_atlases(&self, queue: &wgpu::Queue, atlases: &ShippedSpriteAtlases) {
        ShippedSpriteAtlases::write_rgba8_array_layers(
            queue,
            &self.tex,
            WINDSCREEN_LAYER_SIZE,
            &atlases.windscreen_layers,
        );
    }

    /// Advances 2D windscreen droplet accumulation, airflow streaking (`RBR!0x005f3960`,
    /// `0x005f6820`), and dual wiper-blade sweep clearing (`RBR!0x005f5960`, `0x005f5ff0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005f23f0, rbr_sse_non4gb:0x005f3960, rbr_sse_non4gb:0x005f5960, rbr_sse_non4gb:0x005f5ff0, rbr_sse_non4gb:0x005f6820
    pub(crate) fn step(&mut self, dt: f32, raw_input: WindscreenOverlayInput) {
        if !self.spawn_accum.is_finite() {
            self.spawn_accum = 0.0;
        }
        if !self.prev_wiper_angle_rad.is_finite() {
            self.prev_wiper_angle_rad = 0.0;
        }
        if !self.last_trail_blade_ang.is_finite() {
            self.last_trail_blade_ang = blade_polar_angle(self.prev_wiper_angle_rad);
        }
        let san = |v: f32, lo: f32, hi: f32, default: f32| -> f32 {
            if v.is_finite() { v.clamp(lo, hi) } else { default }
        };
        let input = WindscreenOverlayInput {
            visible: raw_input.visible,
            is_snow: raw_input.is_snow,
            precip_intensity: san(raw_input.precip_intensity, 0.0, 1.0, 0.0),
            speed_mps: san(raw_input.speed_mps, -200.0, 200.0, 0.0),
            water_depth_m: san(raw_input.water_depth_m, 0.0, 5.0, 0.0),
            wipers_active: raw_input.wipers_active,
            wiper_angle_rad: san(raw_input.wiper_angle_rad, 0.0, 1.65, self.prev_wiper_angle_rad),
            crack_damage: san(raw_input.crack_damage, 0.0, 1.0, 0.0),
        };
        self.last_input = input;
        let dt = if dt.is_finite() { dt.clamp(0.0, 0.10) } else { 0.0 };
        let x_scale =
            effective_wiper_x_scale_with_car(self.last_viewport_aspect, self.car_windscreen_aspect);

        // Map `wiper_angle_rad` (`0.0` parked right .. `1.10` full sweep left) into 2D screen polar
        // blade angle relative to bottom-hinged pivots (`0.22 rad` near right edge -> `2.42 rad` left).
        let cur_blade_ang = blade_polar_angle(input.wiper_angle_rad);
        let prev_blade_ang = blade_polar_angle(self.prev_wiper_angle_rad);
        let blade_moved = (cur_blade_ang - prev_blade_ang).abs() > 1e-5;

        // Spawn fading `Effect Wiper Trail` smear quads (`RBR!0x005f5ff0`: Life=0.6s, Alpha=0x40)
        // and `Effect Wiper Top`/`Wiper Edge` water beads (`0x005f55d0`/`0x005f5150`) whenever
        // accumulated blade arc exceeds `0.02 rad` in interior cockpit mode.
        let trail_arc = (cur_blade_ang - self.last_trail_blade_ang).abs();
        let left_pivot = self.wiper_pivots[0];
        let right_pivot = self.wiper_pivots[1];
        let trail_life = self.part2d_config.channels[6].life_time_s.clamp(0.15, 2.0);
        if !self.camera_lens_mode && trail_arc > 0.02 {
            if input.precip_intensity > 0.05 || !self.drops.is_empty() {
                for (pivot, r_min, r_max) in [
                    (left_pivot, LEFT_WIPER_R_MIN, LEFT_WIPER_R_MAX),
                    (right_pivot, RIGHT_WIPER_R_MIN, RIGHT_WIPER_R_MAX),
                ] {
                    if self.trails.len() >= MAX_WIPER_TRAILS {
                        self.trails.remove(0);
                    }
                    self.trails.push(WiperTrailQuad {
                        pivot,
                        r_min,
                        r_max,
                        angle_a: self.last_trail_blade_ang,
                        angle_b: cur_blade_ang,
                        age_s: 0.0,
                        life_s: trail_life,
                    });
                    // Leading edge / top-of-blade bead ridge (`Part2D.ini` slots 4 & 5).
                    let r_frac = 0.25 + self.next_rand() * 0.72;
                    let pt = polar_point(pivot, cur_blade_ang, r_min + (r_max - r_min) * r_frac, x_scale);
                    if self.wiper_beads.len() >= MAX_WIPER_BEADS {
                        self.wiper_beads.remove(0);
                    }
                    let r_bead = self.next_rand();
                    let bead_radius = (self.part2d_config.channels[5].size.max(0.006))
                        * (0.85 + 0.5 * r_bead);
                    let bead_life = self.part2d_config.channels[5].life_time_s.clamp(0.18, 1.2);
                    self.wiper_beads.push(WiperEdgeBead {
                        u: pt[0],
                        v: pt[1],
                        radius: bead_radius,
                        age_s: 0.0,
                        life_s: bead_life,
                    });
                }
            }
            self.last_trail_blade_ang = cur_blade_ang;
        }
        self.prev_wiper_angle_rad = input.wiper_angle_rad;

        // Update fading wiper trails & leading-edge beads.
        for tr in &mut self.trails {
            tr.age_s += dt;
        }
        self.trails.retain(|tr| tr.age_s < tr.life_s);
        for b in &mut self.wiper_beads {
            b.age_s += dt;
        }
        self.wiper_beads.retain(|b| b.age_s < b.life_s);

        // Spawn new rain/snow/lens droplets (`RBR!0x005f23f0`) proportional to precipitation + water splash.
        let speed_factor = (input.speed_mps.abs() * 0.036).clamp(0.0, 1.0); // `0x005f6820`
        let min_move_speed = self.part2d_config.min_car_speed_mps.clamp(2.0, 30.0);
        let splash_rate = if input.water_depth_m > 0.06 && input.speed_mps.abs() > 4.0 {
            (input.water_depth_m * input.speed_mps.abs() * 14.0).min(120.0)
        } else {
            0.0
        };
        let precip_rate = input.precip_intensity * (24.0 + 48.0 * speed_factor);
        self.spawn_accum += (precip_rate + splash_rate) * dt;
        let ch0_life = self.part2d_config.channels[0].life_time_s.clamp(1.0, 12.0);
        while self.spawn_accum >= 1.0 && self.drops.len() < MAX_DROPS {
            self.spawn_accum -= 1.0;
            let u = 0.03 + self.next_rand() * 0.94;
            let v = if self.camera_lens_mode {
                0.04 + self.next_rand() * 0.90
            } else {
                0.03 + self.next_rand() * 0.69
            };
            let tier_roll = self.next_rand();
            let tier = if tier_roll < 0.45 {
                0
            } else if tier_roll < 0.80 {
                1
            } else {
                2
            };
            let tier_scale = match tier {
                0 => 0.88,
                1 => 1.08,
                _ => 1.28,
            };
            let radius = (0.0085 + self.next_rand() * 0.012)
                * tier_scale
                * if input.is_snow {
                    1.35
                } else if self.camera_lens_mode {
                    1.45
                } else {
                    1.0
                };
            let side_left = point_blade_side([u, v], left_pivot, cur_blade_ang, x_scale);
            let side_right = point_blade_side([u, v], right_pivot, cur_blade_ang, x_scale);
            let life_s = (ch0_life.max(4.0)) + self.next_rand() * 5.0;
            self.drops.push(WindscreenDrop {
                u,
                v,
                radius,
                age_s: 0.0,
                life_s,
                streaking: false,
                is_snow: input.is_snow && !self.camera_lens_mode,
                tier,
                camera_lens: self.camera_lens_mode,
                side_left,
                side_right,
            });
        }
        if self.drops.len() >= MAX_DROPS {
            self.spawn_accum = 0.0;
        }

        // Mode-7 Camera Dirt (`RBR!0x005f7040`, `0x005f25b0`, Slot 11): wheel spray onto external
        // bonnet/bumper lens with retail `FLT_MAX` lifetime (`0x0074ea74`) & 8-slot ring eviction.
        if self.camera_lens_mode && self.camera_dirt_rate > 0.01 {
            const MAX_CAMERA_LENS_DIRT_SLOTS: usize = 8;
            self.lens_dirt_accum += self.camera_dirt_rate * dt;
            while self.lens_dirt_accum >= 1.0 && self.drops.len() < MAX_DROPS {
                self.lens_dirt_accum -= 1.0;
                let lens_dirt_count = self
                    .drops
                    .iter()
                    .filter(|d| d.camera_lens && d.life_s == f32::MAX)
                    .count();
                if lens_dirt_count >= MAX_CAMERA_LENS_DIRT_SLOTS
                    && let Some(oldest_idx) = self
                        .drops
                        .iter()
                        .position(|d| d.camera_lens && d.life_s == f32::MAX)
                {
                    self.drops.remove(oldest_idx);
                }
                let u = 0.05 + self.next_rand() * 0.90;
                let v = 0.15 + self.next_rand() * 0.80;
                let radius = (self.part2d_config.channels[11].size.max(0.012)) * (0.9 + self.next_rand() * 0.9);
                self.drops.push(WindscreenDrop {
                    u,
                    v,
                    radius,
                    age_s: 0.0,
                    life_s: f32::MAX,
                    streaking: false,
                    is_snow: false,
                    tier: 2,
                    camera_lens: true,
                    side_left: false,
                    side_right: false,
                });
            }
            if self.drops.len() >= MAX_DROPS {
                self.lens_dirt_accum = 0.0;
            }
        }

        // Dry-weather high-speed Bug Splash (`RBR!0x005f2080..0x005f23e0`, `CParticleEffectBugSplash`,
        // vt `0x0074eff4`, Slot 7, `WS_Bug_Splash.dds`): retail `emit_delay = base / speed_factor`
        // (`0x005f2240`) with 4 palette colors (`Alpha/Red/Green/Blue`..`3`).
        if !self.camera_lens_mode
            && input.precip_intensity < 0.05
            && !input.is_snow
            && input.speed_mps.abs() > min_move_speed * 1.4
        {
            let speed_factor =
                ((input.speed_mps.abs() - min_move_speed) / min_move_speed.max(1.0)).clamp(0.05, 4.0);
            let base_delay = self.part2d_config.channels[7].min_emit_delay_s.max(0.05);
            let emit_delay = (base_delay / speed_factor).max(0.05);
            let bug_rate = (1.0 / emit_delay).clamp(0.0, 2.0) * 0.15;
            self.bug_spawn_accum += bug_rate * dt;
            while self.bug_spawn_accum >= 1.0 && self.bug_splashes.len() < MAX_BUG_SPLASHES {
                self.bug_spawn_accum -= 1.0;
                let u = 0.08 + self.next_rand() * 0.84;
                let v = 0.08 + self.next_rand() * 0.62;
                let side_left = point_blade_side([u, v], left_pivot, cur_blade_ang, x_scale);
                let side_right = point_blade_side([u, v], right_pivot, cur_blade_ang, x_scale);
                let palette_idx = ((self.next_rand() * 4.0) as usize).min(3);
                let color = self.part2d_config.bug_splash_palette[palette_idx];
                self.bug_splashes.push(BugSplash {
                    u,
                    v,
                    radius: self.part2d_config.channels[7].size.clamp(0.012, 0.045),
                    age_s: 0.0,
                    life_s: self.part2d_config.channels[7].life_time_s.clamp(8.0, 35.0),
                    side_left,
                    side_right,
                    color,
                });
            }
        }
        let mut bugs_wiped = 0u64;
        self.bug_splashes.retain_mut(|b| {
            b.age_s += dt;
            if b.age_s >= b.life_s {
                return false;
            }
            let new_l = point_blade_side([b.u, b.v], left_pivot, cur_blade_ang, x_scale);
            let new_r = point_blade_side([b.u, b.v], right_pivot, cur_blade_ang, x_scale);
            if (blade_moved || input.wipers_active)
                && ((new_l != b.side_left
                    && point_in_wiper_band(
                        [b.u, b.v],
                        left_pivot,
                        LEFT_WIPER_R_MIN,
                        LEFT_WIPER_R_MAX,
                        x_scale,
                    ))
                    || (new_r != b.side_right
                        && point_in_wiper_band(
                            [b.u, b.v],
                            right_pivot,
                            RIGHT_WIPER_R_MIN,
                            RIGHT_WIPER_R_MAX,
                            x_scale,
                        )))
            {
                bugs_wiped += 1;
                return false;
            }
            b.side_left = new_l;
            b.side_right = new_r;
            true
        });

        // Update droplets: airflow streaking (`0x005f3960` `0.25 < speed_factor`) & wiper-arc sweep
        // removal (`0x005f5960`: blade side sign-flip inside `(r_in^2, r_out^2)`).
        let mut wiped_this_step = bugs_wiped;
        self.drops.retain_mut(|d| {
            d.age_s += dt;
            if d.age_s >= d.life_s {
                return false;
            }
            if !d.is_snow && !d.camera_lens {
                if (speed_factor > 0.25 || input.speed_mps.abs() > min_move_speed) && d.radius > 0.0145 {
                    d.streaking = true;
                }
                if d.streaking {
                    // Airflow pushes streaking water drops upward and slightly outward on the glass.
                    d.v -= (0.14 + 0.42 * speed_factor) * dt;
                    d.u += (d.u - 0.5) * 0.18 * speed_factor * dt;
                } else {
                    // Gravity slowly pulls stationary drops slightly downward.
                    d.v += 0.008 * dt;
                }
            } else if d.camera_lens {
                // Sticky Mode-7 lens dirt spots (`life_s == f32::MAX`, `0x005f25bb`) stay fixed on
                // the lens until ring-evicted or camera changes; lens raindrops slowly slide down.
                if d.life_s != f32::MAX {
                    d.v += 0.025 * dt;
                }
            } else {
                d.v += 0.012 * dt;
            }

            if d.v < -0.04 || d.v > 1.04 || d.u < -0.04 || d.u > 1.04 {
                return false;
            }

            // Check both twin wiper arcs (`RBR!0x005f5960` / `0x005f3960`) in interior cockpit mode.
            if !d.camera_lens && !self.camera_lens_mode {
                let new_l = point_blade_side([d.u, d.v], left_pivot, cur_blade_ang, x_scale);
                let new_r = point_blade_side([d.u, d.v], right_pivot, cur_blade_ang, x_scale);
                if blade_moved || input.wipers_active {
                    if new_l != d.side_left
                        && point_in_wiper_band(
                            [d.u, d.v],
                            left_pivot,
                            LEFT_WIPER_R_MIN,
                            LEFT_WIPER_R_MAX,
                            x_scale,
                        )
                    {
                        wiped_this_step += 1;
                        return false;
                    }
                    if new_r != d.side_right
                        && point_in_wiper_band(
                            [d.u, d.v],
                            right_pivot,
                            RIGHT_WIPER_R_MIN,
                            RIGHT_WIPER_R_MAX,
                            x_scale,
                        )
                    {
                        wiped_this_step += 1;
                        return false;
                    }
                }
                d.side_left = new_l;
                d.side_right = new_r;
            }
            true
        });
        self.wiped_count_total += wiped_this_step;
    }

    /// Uploads current windscreen droplet, wiper-trail, and crack quads partitioned by retail
    /// D3D9 blend state (`Add`, `ReverseSubtract`, `Alpha`; `RBR!0x00451e00`, `0x00451f00`).
    pub(crate) fn upload(&mut self, queue: &wgpu::Queue, width: u32, height: u32) {
        self.verts_cpu.clear();
        self.add_index_range = 0..0;
        self.sub_index_range = 0..0;
        self.alpha_index_range = 0..0;
        if !self.last_input.visible {
            return;
        }
        let aspect = (width.max(1) as f32) / (height.max(1) as f32);
        self.last_viewport_aspect = aspect;
        let x_scale = effective_wiper_x_scale_with_car(aspect, self.car_windscreen_aspect);
        let mut quads = 0usize;

        // Pass 1 (`[esi+0x5c]` Additive `SRCALPHA + ONE`): wiper smear trails + wiper edge beads
        // + 3-tier rain/streak+end/snow/camera-lens add quads.
        let add_start = (quads * 6) as u32;
        if !self.camera_lens_mode {
            for tr in &self.trails {
                if quads >= MAX_WS_QUADS - 2 {
                    break;
                }
                let fade = (1.0 - tr.age_s / tr.life_s).clamp(0.0, 1.0);
                // Retail `Part2D.ini` `[Effect Wiper Trail]` `Alpha = 16/255 (~0.063..0.18)` additive over DXT1 RGB.
                let alpha = fade * 0.16;
                if alpha < 0.008 {
                    continue;
                }
                let p0 = polar_point(tr.pivot, tr.angle_a, tr.r_min, x_scale);
                let p1 = polar_point(tr.pivot, tr.angle_a, tr.r_max, x_scale);
                let p2 = polar_point(tr.pivot, tr.angle_b, tr.r_max, x_scale);
                let p3 = polar_point(tr.pivot, tr.angle_b, tr.r_min, x_scale);
                push_uv_quad(
                    &mut self.verts_cpu,
                    [p0, p1, p2, p3],
                    [0.92, 0.96, 1.0, alpha],
                    WS_LAYER_WIPER_TRAIL as f32,
                    3.0,
                );
                quads += 1;
            }
            for b in &self.wiper_beads {
                if quads >= MAX_WS_QUADS - 2 {
                    break;
                }
                let fade = (1.0 - b.age_s / b.life_s).clamp(0.0, 1.0);
                if fade < 0.05 {
                    continue;
                }
                let rx = b.radius / aspect.max(0.5);
                let ry = b.radius;
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(b.u, b.v, rx, ry),
                    [0.95, 0.98, 1.0, fade * 0.55],
                    WS_LAYER_WIPER_EDGE_ADD as f32,
                    0.0,
                );
                quads += 1;
            }
        }
        for d in &self.drops {
            if self.camera_lens_mode != d.camera_lens {
                continue;
            }
            if quads + 2 >= MAX_WS_QUADS - 1 {
                break;
            }
            let fade_in = (d.age_s / 0.12).clamp(0.0, 1.0);
            let fade_out = if d.life_s == f32::MAX {
                1.0
            } else {
                ((d.life_s - d.age_s) / 0.65).clamp(0.0, 1.0)
            };
            let alpha = fade_in * fade_out;
            if alpha < 0.02 {
                continue;
            }
            let rx = d.radius / aspect.max(0.5);
            let ry = if d.streaking { d.radius * 2.8 } else { d.radius };

            if d.camera_lens {
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v, rx, ry),
                    [0.94, 0.96, 1.0, alpha * 0.72],
                    WS_LAYER_CAM_ADD as f32,
                    4.0,
                );
                quads += 1;
            } else if d.streaking {
                let corners = rect_corners(d.u, d.v, rx * 0.72, ry);
                push_uv_quad(
                    &mut self.verts_cpu,
                    corners,
                    [0.95, 0.98, 1.0, alpha * 0.78],
                    WS_LAYER_RAIN_STREAK as f32,
                    0.0,
                );
                quads += 1;
                // Tail bead (`Part2D.ini` slot 8 `CParticleEffectRainTrailEnd`: `WS_Rain_addenddrop.dds`).
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v + ry * 0.85, rx * 0.85, d.radius * 0.95),
                    [0.96, 0.98, 1.0, alpha * 0.70],
                    WS_LAYER_RAIN_END_ADD as f32,
                    0.0,
                );
                quads += 1;
            } else if d.is_snow {
                let corners = rect_corners(d.u, d.v, rx, ry);
                push_uv_quad(
                    &mut self.verts_cpu,
                    corners,
                    [0.97, 0.98, 1.0, alpha * 0.75],
                    WS_LAYER_SNOW_ADD as f32,
                    0.0,
                );
                quads += 1;
            } else {
                let add_layer = match d.tier {
                    0 => WS_LAYER_RAIN_ADD,
                    1 => WS_LAYER_RAIN2_ADD,
                    _ => WS_LAYER_RAIN3_ADD,
                };
                let add_corners = rect_corners(d.u, d.v, rx, ry);
                push_uv_quad(
                    &mut self.verts_cpu,
                    add_corners,
                    [0.96, 0.98, 1.0, alpha * 0.85],
                    add_layer as f32,
                    0.0,
                );
                quads += 1;
            }
        }
        self.add_index_range = add_start..(quads * 6) as u32;

        // Pass 2 (`[esi+0x60]` ReverseSubtract `dst - src * src_alpha`): `WS_Rain{,2,3}_Sub`,
        // `WS_Rain_Subdropline`/`Subenddrop`, `WS_Wiper_Edge_Sub`, `WS_snow_sub`, and `WS_rain_blur_sub`.
        let sub_start = (quads * 6) as u32;
        if !self.camera_lens_mode {
            for b in &self.wiper_beads {
                if quads >= MAX_WS_QUADS - 2 {
                    break;
                }
                let fade = (1.0 - b.age_s / b.life_s).clamp(0.0, 1.0);
                if fade < 0.05 {
                    continue;
                }
                let rx = b.radius / aspect.max(0.5);
                let ry = b.radius;
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(b.u, b.v + ry * 0.12, rx * 1.04, ry * 1.04),
                    [1.0, 1.0, 1.0, fade * 0.42],
                    WS_LAYER_WIPER_EDGE_SUB as f32,
                    1.0,
                );
                quads += 1;
            }
        }
        for d in &self.drops {
            if self.camera_lens_mode != d.camera_lens {
                continue;
            }
            if quads + 2 >= MAX_WS_QUADS - 1 {
                break;
            }
            let fade_in = (d.age_s / 0.12).clamp(0.0, 1.0);
            let fade_out = if d.life_s == f32::MAX {
                1.0
            } else {
                ((d.life_s - d.age_s) / 0.65).clamp(0.0, 1.0)
            };
            let alpha = fade_in * fade_out;
            if alpha < 0.02 {
                continue;
            }
            let rx = d.radius / aspect.max(0.5);
            let ry = if d.streaking { d.radius * 2.8 } else { d.radius };
            if d.camera_lens {
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v + ry * 0.12, rx * 1.05, ry * 1.05),
                    [1.0, 1.0, 1.0, alpha * 0.48],
                    WS_LAYER_CAM_SUB as f32,
                    5.0,
                );
                quads += 1;
            } else if d.streaking {
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v + ry * 0.05, rx * 0.76, ry * 1.02),
                    [1.0, 1.0, 1.0, alpha * 0.42],
                    WS_LAYER_RAIN_STREAK_SUB as f32,
                    1.0,
                );
                quads += 1;
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v + ry * 0.88, rx * 0.88, d.radius),
                    [1.0, 1.0, 1.0, alpha * 0.44],
                    WS_LAYER_RAIN_END_SUB as f32,
                    1.0,
                );
                quads += 1;
            } else if d.is_snow {
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(d.u, d.v + ry * 0.10, rx * 1.04, ry * 1.04),
                    [1.0, 1.0, 1.0, alpha * 0.25],
                    WS_LAYER_SNOW_SUB as f32,
                    1.0,
                );
                quads += 1;
            } else {
                let sub_layer = match d.tier {
                    0 => WS_LAYER_RAIN_SUB,
                    1 => WS_LAYER_RAIN2_SUB,
                    _ => WS_LAYER_RAIN3_SUB,
                };
                let sub_corners = rect_corners(d.u, d.v + ry * 0.14, rx * 1.05, ry * 1.05);
                push_uv_quad(
                    &mut self.verts_cpu,
                    sub_corners,
                    [1.0, 1.0, 1.0, alpha * 0.58],
                    sub_layer as f32,
                    1.0,
                );
                quads += 1;
            }
        }
        self.sub_index_range = sub_start..(quads * 6) as u32;

        // Pass 3 (`[esi+0x64]` Standard Alpha Blend): `WS_Bug_Splash` + full-windscreen `WS_Broken.dds`.
        let alpha_start = (quads * 6) as u32;
        if !self.camera_lens_mode {
            for bug in &self.bug_splashes {
                if quads + 1 >= MAX_WS_QUADS {
                    break;
                }
                let fade = ((bug.life_s - bug.age_s) / 2.0).clamp(0.0, 1.0);
                let rx = bug.radius / aspect.max(0.5);
                let ry = bug.radius;
                push_uv_quad(
                    &mut self.verts_cpu,
                    rect_corners(bug.u, bug.v, rx, ry),
                    [
                        bug.color[0],
                        bug.color[1],
                        bug.color[2],
                        (bug.color[3] * fade * 0.85).clamp(0.0, 1.0),
                    ],
                    WS_LAYER_BUG_SPLASH as f32,
                    6.0,
                );
                quads += 1;
            }
        }
        if !self.camera_lens_mode && self.last_input.crack_damage > 0.04 && quads < MAX_WS_QUADS {
            let dmg = self.last_input.crack_damage.clamp(0.0, 1.0);
            let crack_alpha = (0.35 + 0.60 * dmg).clamp(0.0, 0.95);
            let corners = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
            push_uv_quad(
                &mut self.verts_cpu,
                corners,
                [1.0, 1.0, 1.0, crack_alpha],
                WS_LAYER_BROKEN as f32,
                2.0,
            );
            quads += 1;
        }
        self.alpha_index_range = alpha_start..(quads * 6) as u32;

        if !self.verts_cpu.is_empty() {
            queue.write_buffer(&self.vb, 0, bytemuck::cast_slice(&self.verts_cpu));
        }
    }

    /// Uploads and renders active 2D windscreen droplets, wiper trails, and glass cracks in a
    /// lightweight depth-less overlay pass directly over the 3D cockpit frame (under the HUD).
    pub(crate) fn render(
        &mut self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        width: u32,
        height: u32,
        viewport_rect: Option<[u32; 4]>,
    ) {
        self.render_multi(
            queue,
            encoder,
            target_view,
            width,
            height,
            &[viewport_rect],
        );
    }

    /// Uploads `self.vb` ONCE (avoiding duplicate per-eye buffer overwrites before `queue.submit`)
    /// and draws active 2D windscreen overlays across one or more viewports in a single render pass.
    pub(crate) fn render_multi(
        &mut self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        width: u32,
        height: u32,
        viewports: &[Option<[u32; 4]>],
    ) {
        let Some(&first_vp) = viewports.first() else {
            return;
        };
        let (lw, lh) = match first_vp {
            Some([_, _, vw, vh]) if vw > 0 && vh > 0 => (vw, vh),
            _ => (width, height),
        };
        self.upload(queue, lw, lh);
        if self.add_index_range.is_empty()
            && self.sub_index_range.is_empty()
            && self.alpha_index_range.is_empty()
        {
            return;
        }
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_windscreen_pass"),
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
        pass.set_bind_group(0, &self.tex_bg, &[]);
        pass.set_vertex_buffer(0, self.vb.slice(..));
        pass.set_index_buffer(self.ib.slice(..), wgpu::IndexFormat::Uint32);
        for &viewport_rect in viewports {
            if let Some([vx, vy, vw, vh]) = viewport_rect {
                if vw == 0 || vh == 0 {
                    continue;
                }
                pass.set_viewport(vx as f32, vy as f32, vw as f32, vh as f32, 0.0, 1.0);
                pass.set_scissor_rect(vx, vy, vw, vh);
            } else {
                pass.set_viewport(0.0, 0.0, width.max(1) as f32, height.max(1) as f32, 0.0, 1.0);
                pass.set_scissor_rect(0, 0, width.max(1), height.max(1));
            }
            if !self.add_index_range.is_empty() {
                pass.set_pipeline(&self.additive_pipeline);
                pass.draw_indexed(self.add_index_range.clone(), 0, 0..1);
            }
            if !self.sub_index_range.is_empty() {
                pass.set_pipeline(&self.rev_subtract_pipeline);
                pass.draw_indexed(self.sub_index_range.clone(), 0, 0..1);
            }
            if !self.alpha_index_range.is_empty() {
                pass.set_pipeline(&self.alpha_pipeline);
                pass.draw_indexed(self.alpha_index_range.clone(), 0, 0..1);
            }
        }
    }

    #[must_use]
    pub(crate) fn active_drop_count(&self) -> usize {
        self.drops.len()
    }

    #[must_use]
    pub(crate) const fn wiped_count_total(&self) -> u64 {
        self.wiped_count_total
    }
}

/// Converts `VehicleState::wiper_angle_rad` (`0.0..1.10`) into screen-space polar blade angle
/// sweeping counter-clockwise from right-parked (`0.22 rad`) to left-apex (`2.42 rad`).
fn blade_polar_angle(wiper_angle_rad: f32) -> f32 {
    let t = (wiper_angle_rad / 1.10).clamp(0.0, 1.35);
    0.22 + t * 2.08
}

/// Returns signed half-plane side of `pt` relative to the wiper blade ray from `pivot` at `angle`
/// (`RBR!0x005f5960` cross-product sign check `FUN_005f16e0 > 0.0`).
fn point_blade_side(pt: [f32; 2], pivot: [f32; 2], angle: f32, x_scale: f32) -> bool {
    let dx = (pt[0] - pivot[0]) / x_scale;
    let dy = pivot[1] - pt[1]; // +Y upward from bottom pivot
    let bx = angle.cos();
    let by = angle.sin();
    // 2D cross product `blade × delta`
    (bx * dy - by * dx) > 0.0
}

fn point_in_wiper_band(
    pt: [f32; 2],
    pivot: [f32; 2],
    r_min: f32,
    r_max: f32,
    x_scale: f32,
) -> bool {
    let dx = (pt[0] - pivot[0]) / x_scale;
    let dy = pivot[1] - pt[1];
    if dy < 0.0 {
        return false;
    }
    let r2 = dx * dx + dy * dy;
    r2 > r_min * r_min && r2 < r_max * r_max
}

fn polar_point(pivot: [f32; 2], angle: f32, r: f32, x_scale: f32) -> [f32; 2] {
    [
        pivot[0] + angle.cos() * r * x_scale,
        pivot[1] - angle.sin() * r,
    ]
}

fn rect_corners(u: f32, v: f32, rx: f32, ry: f32) -> [[f32; 2]; 4] {
    [
        [u - rx, v - ry],
        [u + rx, v - ry],
        [u + rx, v + ry],
        [u - rx, v + ry],
    ]
}

fn push_uv_quad(
    verts: &mut Vec<WsVertex>,
    uv_pts: [[f32; 2]; 4],
    color: [f32; 4],
    layer: f32,
    blend_mode: f32,
) {
    let uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    for i in 0..4 {
        let ndc = [uv_pts[i][0] * 2.0 - 1.0, 1.0 - uv_pts[i][1] * 2.0];
        verts.push(WsVertex {
            pos_ndc: ndc,
            uv: uvs[i],
            color,
            params: [layer, blend_mode],
        });
    }
}

/// Exact retail Mode-7 external camera-lens wheel-spray dirt rate (`RBR!0x005f7040` `OnCameraDirt`).
///
/// When `precip_intensity > 0`, `wheel_slip >= 1.0`, `cos_ang = -dot(cam_fwd, norm(wheel_vel)) > 0`,
/// and `dist_sq(wheel, cam) <= 25.0` (`<= 5.0 m`), evaluates retail's spawn interval
/// `lerp(min_delay, max_delay, clamp(1.0 - (5.0 - dist) * (slip - 1.0) * cos_ang * 0.0040816325, 0, 1))`
/// and returns its reciprocal rate (`drops/sec`).
///
/// Provenance: rbr_sse_non4gb:0x005f7040
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn eval_camera_lens_dirt_rate(
    precip_intensity: f32,
    wheel_pos_r: glam::Vec3,
    wheel_vel_r: glam::Vec3,
    wheel_slip: f32,
    cam_pos_r: glam::Vec3,
    cam_fwd_r: glam::Vec3,
    min_delay_s: f32,
    max_delay_s: f32,
) -> f32 {
    if !precip_intensity.is_finite()
        || precip_intensity <= 0.01
        || !wheel_slip.is_finite()
        || wheel_slip < 1.0
    {
        return 0.0;
    }
    let dist_sq = wheel_pos_r.distance_squared(cam_pos_r);
    if !dist_sq.is_finite() || dist_sq > 25.0 {
        return 0.0;
    }
    let vel_dir = wheel_vel_r.normalize_or_zero();
    if vel_dir.length_squared() < 0.5 {
        return 0.0;
    }
    let cos_ang = -cam_fwd_r.normalize_or_zero().dot(vel_dir);
    if cos_ang <= 0.0 {
        return 0.0;
    }
    let dist = dist_sq.sqrt();
    let t = (1.0 - (5.0 - dist) * (wheel_slip - 1.0) * cos_ang * 0.004_081_632_5).clamp(0.0, 1.0);
    let min_d = min_delay_s.clamp(0.02, 5.0);
    let max_d = max_delay_s.max(min_d);
    let delay = min_d + (max_d - min_d) * t;
    (1.0 / delay).clamp(0.0, 35.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn s5b_l15_aspect_aware_wiper_band_matches_polar_point_across_aspects() {
        for aspect in [4.0 / 3.0, 16.0 / 9.0, 21.0 / 9.0] {
            let x_scale = effective_wiper_x_scale(aspect);
            let mid_r = 0.5 * (LEFT_WIPER_R_MIN + LEFT_WIPER_R_MAX);
            let ang = 0.9f32;
            let pt = polar_point(LEFT_WIPER_PIVOT, ang, mid_r, x_scale);
            assert!(
                point_in_wiper_band(pt, LEFT_WIPER_PIVOT, LEFT_WIPER_R_MIN, LEFT_WIPER_R_MAX, x_scale),
                "polar_point on wiper arm must lie inside wiper band at aspect={aspect:.2} (x_scale={x_scale:.3})"
            );
            // Slightly ahead vs behind blade angle must report opposite blade sides.
            let p_before = polar_point(LEFT_WIPER_PIVOT, ang - 0.15, mid_r, x_scale);
            let p_after = polar_point(LEFT_WIPER_PIVOT, ang + 0.15, mid_r, x_scale);
            assert_ne!(
                point_blade_side(p_before, LEFT_WIPER_PIVOT, ang, x_scale),
                point_blade_side(p_after, LEFT_WIPER_PIVOT, ang, x_scale)
            );
        }
        // Ultrawide 21:9 produces a strictly narrower horizontal sweep scale than 4:3.
        assert!(effective_wiper_x_scale(21.0 / 9.0) < effective_wiper_x_scale(4.0 / 3.0));
    }

    fn render_windscreen_over_bg(
        ws: &mut WindscreenRenderer,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        bg_linear: f64,
        w: u32,
        h: u32,
    ) -> Vec<u8> {
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("ws_test_target"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        {
            let _clear = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("ws_clear"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: bg_linear,
                            g: bg_linear,
                            b: bg_linear,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
        }
        ws.render(queue, &mut enc, &view, w, h, None);
        let bytes_per_row = (w * 4).div_ceil(256) * 256;
        let staging = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ws_readback"),
            size: u64::from(bytes_per_row * h),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bytes_per_row),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        queue.submit(std::iter::once(enc.finish()));
        let slice = staging.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        let mapped = slice.get_mapped_range().expect("mapped windscreen readback");
        let mut out = vec![0u8; (w * h * 4) as usize];
        for row in 0..h as usize {
            let src = &mapped[row * bytes_per_row as usize..row * bytes_per_row as usize + (w * 4) as usize];
            out[row * (w * 4) as usize..(row + 1) * (w * 4) as usize].copy_from_slice(src);
        }
        drop(mapped);
        staging.unmap();
        out
    }

    #[test]
    fn stage1b3_m10_windscreen_additive_brightens_and_revsub_darkens() {
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let mut atlases = ShippedSpriteAtlases::load(None);
        // Dim snow/add texture (sRGB 72/255 = 0.065 linear, glint ~0.40 linear << bg 0.75 linear):
        // Under ALPHA_BLENDING over bg=0.75 (~224 sRGB), blending ~0.40 over 0.75 DARKENS (< 224),
        // whereas retail Additive (SRCALPHA + ONE) STRICTLY BRIGHTENS (> 224)!
        for px in atlases.windscreen_layers[WS_LAYER_SNOW_ADD as usize].as_chunks_mut::<4>().0 {
            px.copy_from_slice(&[72, 72, 72, 255]);
        }
        let mut ws = WindscreenRenderer::new(&device, &queue, wgpu::TextureFormat::Rgba8UnormSrgb, &atlases);
        ws.last_input.visible = true;
        ws.drops.push(WindscreenDrop {
            u: 0.5,
            v: 0.35,
            radius: 0.30,
            age_s: 0.5,
            life_s: 5.0,
            streaking: false,
            is_snow: true,
            tier: 0,
            camera_lens: false,
            side_left: false,
            side_right: false,
        });
        let rgba = render_windscreen_over_bg(&mut ws, &device, &queue, 0.75, 32, 32);
        let bg_px = rgba[0]; // top-left untouched pixel (~224)
        let center_px = rgba[(11 * 32 + 16) * 4]; // v=0.35 -> y=11, x=16
        assert!(
            center_px > bg_px + 6,
            "M10: additive WS_Snow_add (RGB 72 over bg {bg_px}) must strictly brighten via SRCALPHA+ONE (pre-fix alpha-blend darkens it!), got {center_px}"
        );
    }

    #[test]
    fn stage1b3_m11_wiper_trail_samples_rgb_streaks_on_opaque_dxt1() {
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let mut atlases = ShippedSpriteAtlases::load(None);
        // Simulate DXT1 WS_Wiper_Trail.dds: alpha is 255 everywhere, top half (v < 0.5) RGB=0, bottom half (v >= 0.5) RGB=255.
        let sz = WINDSCREEN_LAYER_SIZE as usize;
        let layer = &mut atlases.windscreen_layers[WS_LAYER_WIPER_TRAIL as usize];
        for y in 0..sz {
            for x in 0..sz {
                let v = if y < sz / 2 { 0u8 } else { 255u8 };
                let o = (y * sz + x) * 4;
                layer[o..o + 4].copy_from_slice(&[v, v, v, 255]);
            }
        }
        let mut ws = WindscreenRenderer::new(&device, &queue, wgpu::TextureFormat::Rgba8UnormSrgb, &atlases);
        ws.last_input.visible = true;
        // Full-arc trail centered straight up (angle 1.2..1.94 rad -> u in [0.35..0.65], radial v=0..1 spans outer->inner):
        // At x=32, y=22 lies inside top/outer half (tex uv.y ~ 0.25 -> RGB=0) and y=34 lies inside bottom/inner half (tex uv.y ~ 0.75 -> RGB=255),
        // BOTH strictly inside the quad and above glass_mask cutoff!
        ws.trails.push(WiperTrailQuad {
            pivot: [0.5, 1.0],
            r_min: 0.26,
            r_max: 0.74,
            angle_a: 1.0,
            angle_b: 2.14,
            age_s: 0.0,
            life_s: 1.0,
        });
        let rgba = render_windscreen_over_bg(&mut ws, &device, &queue, 0.0, 64, 64);
        // Check symmetric interior points on the vertical centerline (x = 32):
        // p0 (uv=0,0) = inner R_MIN (0.26 -> y=47), p1 (uv=1,0) = outer R_MAX (0.74 -> y=17),
        // p2 (uv=1,1) = outer, p3 (uv=0,1) = inner -> uv.y goes along angle_a -> angle_b (right to left!).
        // So x=40 (near angle_a, uv.y ~ 0.25 -> RGB=0) vs x=24 (near angle_b, uv.y ~ 0.75 -> RGB=255) at y=30 (mid-radius)!
        let right_px = rgba[(30 * 64 + 40) * 4];
        let left_px = rgba[(30 * 64 + 24) * 4];
        assert!(
            right_px <= 2 && left_px >= 12,
            "M11: DXT1 WS_Wiper_Trail (a=255, split RGB 0/255) must yield dark right={right_px} and lit left={left_px} (pre-fix ignores RGB so right==left)"
        );
    }

    #[test]
    fn stage1b3_l11_windscreen_asymmetric_retail_wiper_pivots_and_unmasked_crack() {
        // 1. Asymmetric twin parallel wiper pivots matching `RBR!0x005f8a50`:
        //    left (0.30, 1.0) R in [0.27, 0.94], right (1.10, 1.0) R in [0.50, 0.92].
        assert!((LEFT_WIPER_PIVOT[0] - 0.30).abs() < 1e-4 && (LEFT_WIPER_PIVOT[1] - 1.0).abs() < 1e-4);
        assert!((RIGHT_WIPER_PIVOT[0] - 1.10).abs() < 1e-4 && (RIGHT_WIPER_PIVOT[1] - 1.0).abs() < 1e-4);
        // 2. Cracked glass (`WS_Broken.dds`, params.y = 2.0) must not be masked off at v = 0.85.
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let mut atlases = ShippedSpriteAtlases::load(None);
        for px in atlases.windscreen_layers[WS_LAYER_BROKEN as usize].as_chunks_mut::<4>().0 {
            px.copy_from_slice(&[255, 255, 255, 255]);
        }
        let mut ws = WindscreenRenderer::new(&device, &queue, wgpu::TextureFormat::Rgba8UnormSrgb, &atlases);
        ws.last_input.visible = true;
        ws.last_input.crack_damage = 1.0;
        let rgba = render_windscreen_over_bg(&mut ws, &device, &queue, 0.0, 32, 32);
        let bottom_px = rgba[(28 * 32 + 16) * 4]; // v = 28.5/32 = 0.89 (below old glass_mask 0.80 cutoff!)
        assert!(
            bottom_px > 120,
            "L11: WS_Broken.dds crack overlay must not be clipped out at v=0.89 by glass_mask (got {bottom_px})"
        );
    }

    #[test]
    fn stage1d_b3_car_windscreen_quad_aspect_scales_wiper_sweep() {
        let base = effective_wiper_x_scale_with_car(16.0 / 9.0, None);
        let median = effective_wiper_x_scale_with_car(16.0 / 9.0, Some(MEDIAN_WINDSCREEN_QUAD_ASPECT));
        assert!(
            (base - median).abs() < 1e-6,
            "median k_windscreen aspect ({MEDIAN_WINDSCREEN_QUAD_ASPECT}) must match default sweep (base={base}, median={median})"
        );
        let narrow = effective_wiper_x_scale_with_car(16.0 / 9.0, Some(1.42));
        let wide = effective_wiper_x_scale_with_car(16.0 / 9.0, Some(2.04));
        assert!(
            narrow < base && base < wide,
            "wider k_windscreen quad must widen wiper sweep (narrow={narrow}, base={base}, wide={wide})"
        );
        let fallback_nan = effective_wiper_x_scale_with_car(16.0 / 9.0, Some(f32::NAN));
        assert!((fallback_nan - base).abs() < 1e-6);
    }

    #[test]
    fn stage1d_b4_camera_lens_dirt_and_12_channel_windscreen() {
        let r_zero = eval_camera_lens_dirt_rate(
            0.0,
            glam::Vec3::new(0.0, 0.0, 2.0),
            glam::Vec3::new(0.0, 0.0, -10.0),
            3.0,
            glam::Vec3::ZERO,
            glam::Vec3::Z,
            0.05,
            0.5,
        );
        assert_eq!(r_zero, 0.0);
        let r_active = eval_camera_lens_dirt_rate(
            0.8,
            glam::Vec3::new(0.0, 0.0, 2.0),
            glam::Vec3::new(0.0, 0.0, -12.0),
            5.0,
            glam::Vec3::ZERO,
            glam::Vec3::Z,
            0.05,
            0.5,
        );
        assert!(r_active > 0.0 && r_active <= 35.0);

        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let atlases = ShippedSpriteAtlases::load(None);
        let mut ws = WindscreenRenderer::new(&device, &queue, wgpu::TextureFormat::Rgba8UnormSrgb, &atlases);
        ws.set_part2d_config(Part2DConfig::default());
        ws.set_camera_lens_mode(true, 10.0);
        ws.step(
            0.1,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 0.8,
                ..Default::default()
            },
        );
        ws.upload(&queue, 1280, 720);
        assert!(ws.active_drop_count() > 0 && !ws.add_index_range.is_empty());
        assert!(!ws.sub_index_range.is_empty());
    }
}
