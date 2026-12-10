//! Isolated 3D Car Turntable Studio Renderer for the Launcher (`SingleStage`) and `Garage`.
//!
//! Owns strictly isolated GPU buffers, textures, a `512×512` overhead shadow map, a 4× MSAA
//! `Rgba8UnormSrgb` offscreen RTT (clamped proportionally to max `1024×512`, `StoreOp::Discard`
//! for TBDR zero-writeback), a procedural brushed circular plinth, and a 6-vertex overlay composite
//! pipeline. Opening `[TAB]` mid-stage never touches the driving stage's GPU state; closing the
//! menu or launching a stage calls [`CarTurntableRenderer::clear_car`] so driving overhead is
//! `0` bytes VRAM and `0` GPU passes.

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use rbr_formats::ini::{CarLightFlareDef, CarLightKind};
use wgpu::util::DeviceExt;

use crate::car_loader::TyreKind;
use crate::renderer::upload_texture;
use crate::scene::{
    ArticulatedWheelLink, BRAKEDISC_SLOT_BASE, DETACHABLE_PANEL_SLOT_BASE, GRUNK_SLOT_BASE,
    GpuVertex, INTERIOR_STEERING_WHEEL_SLOT, INTERIOR_WIPER_LEFT_SLOT, INTERIOR_WIPER_RIGHT_SLOT,
    MAX_MODEL_SLOTS, RenderLayer, STEERING_WHEEL_SLOT, SUSP_LINK_SLOT_BASE, SceneData,
    WIPER_LEFT_SLOT, WIPER_RIGHT_SLOT, eval_articulated_link_local_matrix,
};

const TURNTABLE_SHADOW_SIZE: u32 = 512;
const TURNTABLE_MAX_RTT_W: u32 = 1024;
const TURNTABLE_MAX_RTT_H: u32 = 512;
const PLINTH_RADIUS_M: f32 = 2.95;
const REFLECTION_CLIP_RADIUS_M: f32 = 2.88;
const DRAW_UNIFORM_STRIDE: usize = 256;

/// Cache key identifying a car mesh + tyre compound currently loaded on the studio turntable.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct TurntableCarKey {
    pub sgc_path: String,
    pub tyre: TyreKind,
}

/// Interactive camera orbit, zoom, lighting, and live Garage suspension stance for the turntable.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurntablePose {
    /// Turntable rotation yaw in radians around `+Y` (default `0.62`, front-left 3/4 hero angle).
    pub yaw_rad: f32,
    /// Camera elevation pitch in radians (`[0.06, 0.78]`, default `0.22`).
    pub pitch_rad: f32,
    /// Camera zoom factor (`[0.65, 1.85]`, default `1.0`).
    pub zoom_factor: f32,
    /// Live showroom headlights + taillights toggle (`SwitchBox` + headlamp floor cone).
    pub headlights: bool,
    /// Live Garage front camber inclination in radians (clamped `±8°`).
    pub front_camber_rad: f32,
    /// Live Garage front body ride-height delta in meters (clamped `±0.035`).
    pub front_ride_delta_m: f32,
    /// Live Garage rear body ride-height delta in meters (clamped `±0.035`).
    pub rear_ride_delta_m: f32,
    /// Subtle front road-wheel hero steer angle in radians (clamped `±25°`).
    pub front_steer_rad: f32,
}

impl Default for TurntablePose {
    fn default() -> Self {
        Self {
            yaw_rad: 0.62,
            pitch_rad: 0.22,
            zoom_factor: 1.0,
            headlights: false,
            front_camber_rad: 0.0,
            front_ride_delta_m: 0.0,
            rear_ride_delta_m: 0.0,
            front_steer_rad: 0.14,
        }
    }
}

impl TurntablePose {
    /// Returns a copy with all fields clamped and guaranteed finite (NaN/Inf safe).
    #[must_use]
    pub fn sanitized(self) -> Self {
        let def = Self::default();
        let yaw = if self.yaw_rad.is_finite() {
            self.yaw_rad.rem_euclid(std::f32::consts::TAU)
        } else {
            def.yaw_rad
        };
        let pitch = if self.pitch_rad.is_finite() {
            self.pitch_rad.clamp(0.06, 0.78)
        } else {
            def.pitch_rad
        };
        let zoom = if self.zoom_factor.is_finite() {
            self.zoom_factor.clamp(0.65, 1.85)
        } else {
            def.zoom_factor
        };
        let max_camber = 8.0_f32.to_radians();
        let camber = if self.front_camber_rad.is_finite() {
            self.front_camber_rad.clamp(-max_camber, max_camber)
        } else {
            0.0
        };
        let front_ride = if self.front_ride_delta_m.is_finite() {
            self.front_ride_delta_m.clamp(-0.035, 0.035)
        } else {
            0.0
        };
        let rear_ride = if self.rear_ride_delta_m.is_finite() {
            self.rear_ride_delta_m.clamp(-0.035, 0.035)
        } else {
            0.0
        };
        let max_steer = 25.0_f32.to_radians();
        let steer = if self.front_steer_rad.is_finite() {
            self.front_steer_rad.clamp(-max_steer, max_steer)
        } else {
            def.front_steer_rad
        };
        Self {
            yaw_rad: yaw,
            pitch_rad: pitch,
            zoom_factor: zoom,
            headlights: self.headlights,
            front_camber_rad: camber,
            front_ride_delta_m: front_ride,
            rear_ride_delta_m: rear_ride,
            front_steer_rad: steer,
        }
    }
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct TurntableFrameUniform {
    view_proj: [[f32; 4]; 4],
    shadow_vp: [[f32; 4]; 4],
    camera_pos: [f32; 4],
    car_box: [f32; 4],
    wheel_xz_01: [f32; 4],
    wheel_xz_23: [f32; 4],
    headlight_l: [f32; 4],
    headlight_r: [f32; 4],
    headlight_fwd: [f32; 4],
    models: [[[f32; 4]; 4]; MAX_MODEL_SLOTS],
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct TurntableDrawUniform {
    params: [f32; 4],
    extra: [f32; 4],
    base_tint: [f32; 4],
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct TurntableOverlayUniform {
    rect_ndc: [f32; 4],
    params: [f32; 4],
}

struct TurntableDrawItem {
    first_index: u32,
    index_count: u32,
    vertex_offset: i32,
    layer: RenderLayer,
    tex_idx: usize,
    transform_slot: u32,
    light_switch: Option<(CarLightKind, bool)>,
    bounds_center: Vec3,
    uniform_offset: u32,
    refl_uniform_offset: u32,
}

struct TurntableGpuCar {
    key: TurntableCarKey,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    draw_uniform_buffer: wgpu::Buffer,
    draw_uniform_bind_group: wgpu::BindGroup,
    tex_bind_groups: Vec<wgpu::BindGroup>,
    draws: Vec<TurntableDrawItem>,
    center_xz: Vec3,
    ground_y: f32,
    center_y: f32,
    height: f32,
    half_width: f32,
    half_length: f32,
    wheel_pivots: [Vec3; 4],
    brakedisc_pivots: [Vec3; 4],
    grunk_pivots: [Vec3; 4],
    articulated_links: Vec<ArticulatedWheelLink>,
    wheels_centered: bool,
    steering_node: Option<Mat4>,
    wiper_left_node: Option<Mat4>,
    wiper_right_node: Option<Mat4>,
    interior_steering_node: Option<Mat4>,
    interior_wiper_left_node: Option<Mat4>,
    interior_wiper_right_node: Option<Mat4>,
    headlight_l_local: Vec3,
    headlight_r_local: Vec3,
}

struct TurntableRttTargets {
    width: u32,
    height: u32,
    msaa: Option<(wgpu::Texture, wgpu::TextureView)>,
    _resolved_tex: wgpu::Texture,
    resolved_view: wgpu::TextureView,
    _depth_tex: wgpu::Texture,
    depth_view: wgpu::TextureView,
    overlay_bind_group: wgpu::BindGroup,
}

pub(crate) struct CarTurntableRenderer {
    frame_bgl: wgpu::BindGroupLayout,
    draw_bgl: wgpu::BindGroupLayout,
    tex_bgl: wgpu::BindGroupLayout,
    overlay_bgl: wgpu::BindGroupLayout,

    shadow_opaque_pipeline: wgpu::RenderPipeline,
    shadow_cutout_pipeline: wgpu::RenderPipeline,
    backdrop_pipeline: wgpu::RenderPipeline,
    refl_opaque_pipeline: wgpu::RenderPipeline,
    refl_cutout_pipeline: wgpu::RenderPipeline,
    plinth_pipeline: wgpu::RenderPipeline,
    opaque_pipeline: wgpu::RenderPipeline,
    cutout_pipeline: wgpu::RenderPipeline,
    transparent_pipeline: wgpu::RenderPipeline,
    overlay_pipeline: wgpu::RenderPipeline,

    frame_buffer: wgpu::Buffer,
    frame_bind_group: wgpu::BindGroup,
    shadow_frame_bind_group: wgpu::BindGroup,
    _shadow_tex: wgpu::Texture,
    shadow_view: wgpu::TextureView,
    sampler: wgpu::Sampler,
    white_tex_bg: wgpu::BindGroup,

    plinth_vb: wgpu::Buffer,
    plinth_ib: wgpu::Buffer,
    plinth_index_count: u32,
    plinth_draw_bg: wgpu::BindGroup,

    overlay_uniform_buf: wgpu::Buffer,
    encode_srgb: bool,
    msaa_samples: u32,

    rtt: Option<TurntableRttTargets>,
    car: Option<TurntableGpuCar>,
    pose: TurntablePose,
    last_rendered_size: (u32, u32),
}

impl CarTurntableRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        color_format: wgpu::TextureFormat,
        msaa_samples: u32,
    ) -> Self {
        let msaa_samples = crate::renderer::sanitize_msaa_samples(msaa_samples);
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("turntable_wgsl"),
            source: wgpu::ShaderSource::Wgsl(include_str!("turntable.wgsl").into()),
        });

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("turntable_linear_sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("turntable_shadow_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        let shadow_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("turntable_shadow_map"),
            size: wgpu::Extent3d {
                width: TURNTABLE_SHADOW_SIZE,
                height: TURNTABLE_SHADOW_SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let shadow_view = shadow_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("turntable_frame_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
            ],
        });

        let draw_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("turntable_draw_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<TurntableDrawUniform>() as u64,
                    ),
                },
                count: None,
            }],
        });

        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("turntable_tex_bgl"),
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

        let overlay_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("turntable_overlay_bgl"),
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
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });

        let shadow_frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("turntable_shadow_frame_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("turntable_frame_uniform"),
            size: std::mem::size_of::<TurntableFrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_shadow_frame_bg"),
            layout: &shadow_frame_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_buffer.as_entire_binding(),
            }],
        });
        let frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_frame_bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&shadow_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                },
            ],
        });

        // 1x1 white fallback texture bind group
        let white_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("turntable_white_tex"),
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &white_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &[255u8, 255, 255, 255],
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4),
                rows_per_image: Some(1),
            },
            wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
        );
        let white_view = white_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let white_tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_white_bg"),
            layout: &tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&white_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });

        // Procedural brushed circular turntable plinth + studio floor mesh (`y = 0`)
        let (plinth_verts, plinth_inds) = build_studio_plinth_mesh();
        let plinth_vb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_plinth_vb"),
            contents: bytemuck::cast_slice(&plinth_verts),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let plinth_ib = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_plinth_ib"),
            contents: bytemuck::cast_slice(&plinth_inds),
            usage: wgpu::BufferUsages::INDEX,
        });
        let mut plinth_uniform_bytes = vec![0u8; DRAW_UNIFORM_STRIDE];
        let plinth_u = TurntableDrawUniform {
            params: [0.0, 2.0, 0.0, 0.45],
            extra: [0.0, 0.0, 0.0, 1.0],
            base_tint: [1.0, 1.0, 1.0, 1.0],
        };
        let raw_plinth = bytemuck::bytes_of(&plinth_u);
        plinth_uniform_bytes[..raw_plinth.len()].copy_from_slice(raw_plinth);
        let plinth_draw_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_plinth_draw_u"),
            contents: &plinth_uniform_bytes,
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let plinth_draw_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_plinth_draw_bg"),
            layout: &draw_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &plinth_draw_buf,
                    offset: 0,
                    size: wgpu::BufferSize::new(
                        std::mem::size_of::<TurntableDrawUniform>() as u64,
                    ),
                }),
            }],
        });

        let shadow_mesh_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("turntable_shadow_mesh_pl"),
            bind_group_layouts: &[Some(&shadow_frame_bgl), Some(&draw_bgl), Some(&tex_bgl)],
            immediate_size: 0,
        });
        let mesh_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("turntable_mesh_pl"),
            bind_group_layouts: &[Some(&frame_bgl), Some(&draw_bgl), Some(&tex_bgl)],
            immediate_size: 0,
        });
        let backdrop_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("turntable_backdrop_pl"),
            bind_group_layouts: &[],
            immediate_size: 0,
        });
        let overlay_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("turntable_overlay_pl"),
            bind_group_layouts: &[Some(&overlay_bgl)],
            immediate_size: 0,
        });

        let rtt_format = wgpu::TextureFormat::Rgba8UnormSrgb;

        let shadow_opaque_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("turntable_shadow_opaque"),
                layout: Some(&shadow_mesh_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow"),
                    buffers: &[Some(GpuVertex::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: None,
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 1.5,
                        clamp: 0.0,
                    },
                }),
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            });

        let shadow_cutout_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("turntable_shadow_cutout"),
                layout: Some(&shadow_mesh_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow"),
                    buffers: &[Some(GpuVertex::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_shadow_cutout"),
                    targets: &[],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 1.5,
                        clamp: 0.0,
                    },
                }),
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            });

        let backdrop_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("turntable_backdrop"),
            layout: Some(&backdrop_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_backdrop"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_backdrop"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: rtt_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: msaa_samples,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            multiview_mask: None,
            cache: None,
        });

        let make_mesh_pipeline = |label: &str,
                                  front_face: wgpu::FrontFace,
                                  cull_mode: Option<wgpu::Face>,
                                  blend: Option<wgpu::BlendState>,
                                  depth_write: bool,
                                  depth_compare: wgpu::CompareFunction| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&mesh_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_mesh"),
                    buffers: &[Some(GpuVertex::LAYOUT)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_mesh"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: rtt_format,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face,
                    cull_mode,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(depth_compare),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: msaa_samples,
                    mask: !0,
                    alpha_to_coverage_enabled: false,
                },
                multiview_mask: None,
                cache: None,
            })
        };

        let refl_opaque_pipeline = make_mesh_pipeline(
            "turntable_refl_opaque",
            wgpu::FrontFace::Ccw,
            Some(wgpu::Face::Back),
            None,
            true,
            wgpu::CompareFunction::LessEqual,
        );
        let refl_cutout_pipeline = make_mesh_pipeline(
            "turntable_refl_cutout",
            wgpu::FrontFace::Ccw,
            None,
            None,
            true,
            wgpu::CompareFunction::LessEqual,
        );
        // Plinth blends over the mirrored reflection (`ALPHA_BLENDING`) and stamps exact `y = 0` depth
        // (`CompareFunction::Always`, `depth_write = true`) so the real car depth-tests against the floor!
        let plinth_pipeline = make_mesh_pipeline(
            "turntable_plinth",
            wgpu::FrontFace::Cw,
            None,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            true,
            wgpu::CompareFunction::Always,
        );
        let opaque_pipeline = make_mesh_pipeline(
            "turntable_opaque",
            wgpu::FrontFace::Cw,
            Some(wgpu::Face::Back),
            None,
            true,
            wgpu::CompareFunction::LessEqual,
        );
        let cutout_pipeline = make_mesh_pipeline(
            "turntable_cutout",
            wgpu::FrontFace::Cw,
            None,
            None,
            true,
            wgpu::CompareFunction::LessEqual,
        );
        let transparent_pipeline = make_mesh_pipeline(
            "turntable_transparent",
            wgpu::FrontFace::Cw,
            None,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            false,
            wgpu::CompareFunction::LessEqual,
        );

        let overlay_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("turntable_overlay_pipeline"),
            layout: Some(&overlay_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_overlay"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_overlay"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        let overlay_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("turntable_overlay_u"),
            size: std::mem::size_of::<TurntableOverlayUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            frame_bgl,
            draw_bgl,
            tex_bgl,
            overlay_bgl,
            shadow_opaque_pipeline,
            shadow_cutout_pipeline,
            backdrop_pipeline,
            refl_opaque_pipeline,
            refl_cutout_pipeline,
            plinth_pipeline,
            opaque_pipeline,
            cutout_pipeline,
            transparent_pipeline,
            overlay_pipeline,
            frame_buffer,
            frame_bind_group,
            shadow_frame_bind_group,
            _shadow_tex: shadow_tex,
            shadow_view,
            sampler,
            white_tex_bg,
            plinth_vb,
            plinth_ib,
            plinth_index_count: plinth_inds.len() as u32,
            plinth_draw_bg,
            overlay_uniform_buf,
            encode_srgb: !color_format.has_srgb_suffix(),
            msaa_samples,
            rtt: None,
            car: None,
            pose: TurntablePose::default(),
            last_rendered_size: (0, 0),
        }
    }

    pub(crate) fn set_car(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        supports_bc: bool,
        key: TurntableCarKey,
        scene: &SceneData,
        fallback_bounds: (Vec3, Vec3),
    ) {
        // Drop previous preview car GPU resources BEFORE allocating new ones (no peak VRAM doubling).
        self.car = None;

        if scene.vertices.is_empty() || scene.indices.is_empty() || scene.draws.is_empty() {
            return;
        }

        // Compute tight finite AABB from uploaded car vertices in car-local space (body, wheels, panels).
        let mut bmin = Vec3::splat(f32::INFINITY);
        let mut bmax = Vec3::splat(f32::NEG_INFINITY);
        for d in &scene.draws {
            let in_car_local = d.transform_slot <= 5
                || (d.transform_slot >= DETACHABLE_PANEL_SLOT_BASE
                    && d.transform_slot < DETACHABLE_PANEL_SLOT_BASE + 7)
                || (d.transform_slot >= BRAKEDISC_SLOT_BASE
                    && d.transform_slot < SUSP_LINK_SLOT_BASE + 16);
            if !in_car_local {
                continue;
            }
            let wheel_offset = if scene.car_wheels_centered && (2..=5).contains(&d.transform_slot) {
                scene.car_wheel_pivots[(d.transform_slot - 2) as usize]
            } else {
                Vec3::ZERO
            };
            let start = d.first_index as usize;
            let end = start.saturating_add(d.index_count as usize).min(scene.indices.len());
            for &idx in &scene.indices[start..end] {
                let vi = (idx as usize).saturating_add(d.vertex_offset as usize);
                if let Some(v) = scene.vertices.get(vi) {
                    let p = Vec3::from(v.position) + wheel_offset;
                    if p.is_finite() {
                        bmin = bmin.min(p);
                        bmax = bmax.max(p);
                    }
                }
            }
        }
        if !bmin.is_finite() || !bmax.is_finite() || (bmax - bmin).length_squared() < 0.05 {
            bmin = fallback_bounds.0;
            bmax = fallback_bounds.1;
        }
        if !bmin.is_finite() || !bmax.is_finite() || (bmax - bmin).length_squared() < 0.05 {
            bmin = Vec3::new(-0.95, 0.0, -2.15);
            bmax = Vec3::new(0.95, 1.42, 2.15);
        }

        let center_xz = Vec3::new(0.5 * (bmin.x + bmax.x), 0.0, 0.5 * (bmin.z + bmax.z));
        let ground_y = -bmin.y;
        let extent = (bmax - bmin).max(Vec3::splat(0.2));
        let height = extent.y.clamp(0.8, 2.2);
        let center_y = 0.5 * height;
        let half_width = (0.5 * extent.x).clamp(0.65, 1.35);
        let half_length = (0.5 * extent.z).clamp(1.5, 2.8);

        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_car_vb"),
            contents: bytemuck::cast_slice(&scene.vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_car_ib"),
            contents: bytemuck::cast_slice(&scene.indices),
            usage: wgpu::BufferUsages::INDEX,
        });

        let mut tex_bind_groups = Vec::with_capacity(scene.textures.len().max(1));
        for tex_asset in &scene.textures {
            let view = upload_texture(device, queue, tex_asset, supports_bc);
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("turntable_car_tex_bg"),
                layout: &self.tex_bgl,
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
            tex_bind_groups.push(bg);
        }

        // Allocate 2 dynamic uniform slots per draw (normal + mirrored plinth reflection).
        let draw_count = scene.draws.len();
        let mut uniform_blob = vec![0u8; draw_count.max(1) * 2 * DRAW_UNIFORM_STRIDE];
        let mut draws = Vec::with_capacity(draw_count);

        for (i, d) in scene.draws.iter().enumerate() {
            let normal_off = i * 2 * DRAW_UNIFORM_STRIDE;
            let refl_off = normal_off + DRAW_UNIFORM_STRIDE;
            let cutoff = if d.alpha_cutout || d.layer == RenderLayer::Cutout {
                d.alpha_ref.clamp(0.05, 0.95)
            } else {
                0.0
            };
            let kind = if d.is_rearview_mirror { 3.0 } else { 1.0 };
            // Map `car_loader` Phong exponent (`12..104`: rubber=14, paint=68, chrome=92, glass=104) to `0..1`.
            let gloss = ((d.shininess - 12.0) / 92.0).clamp(0.0, 1.0);
            let normal_u = TurntableDrawUniform {
                params: [cutoff, kind, d.transform_slot as f32, gloss],
                extra: [d.emissive_boost.max(0.0), 0.0, 0.0, 1.0],
                base_tint: d.base_color,
            };
            let refl_u = TurntableDrawUniform {
                params: normal_u.params,
                extra: [d.emissive_boost.max(0.0), 1.0, 0.0, 1.0],
                base_tint: d.base_color,
            };
            let nb = bytemuck::bytes_of(&normal_u);
            let rb = bytemuck::bytes_of(&refl_u);
            uniform_blob[normal_off..normal_off + nb.len()].copy_from_slice(nb);
            uniform_blob[refl_off..refl_off + rb.len()].copy_from_slice(rb);

            draws.push(TurntableDrawItem {
                first_index: d.first_index,
                index_count: d.index_count,
                vertex_offset: d.vertex_offset as i32,
                layer: d.layer,
                tex_idx: d.tex0,
                transform_slot: d.transform_slot,
                light_switch: d.light_switch,
                bounds_center: d.bounds_center,
                uniform_offset: normal_off as u32,
                refl_uniform_offset: refl_off as u32,
            });
        }

        let draw_uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("turntable_car_draw_uniforms"),
            contents: &uniform_blob,
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let draw_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_car_draw_bg"),
            layout: &self.draw_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &draw_uniform_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(
                        std::mem::size_of::<TurntableDrawUniform>() as u64,
                    ),
                }),
            }],
        });

        let (headlight_l_local, headlight_r_local) =
            resolve_headlamp_anchors(&scene.car_light_flares, half_width, half_length);

        self.car = Some(TurntableGpuCar {
            key,
            vertex_buffer,
            index_buffer,
            draw_uniform_buffer,
            draw_uniform_bind_group,
            tex_bind_groups,
            draws,
            center_xz,
            ground_y,
            center_y,
            height,
            half_width,
            half_length,
            wheel_pivots: scene.car_wheel_pivots,
            brakedisc_pivots: scene.car_brakedisc_pivots,
            grunk_pivots: scene.car_grunk_pivots,
            articulated_links: scene.car_articulated_links.clone(),
            wheels_centered: scene.car_wheels_centered,
            steering_node: scene.car_steering_node_matrix,
            wiper_left_node: scene.car_wiper_left_node.map(|(m, _)| m),
            wiper_right_node: scene.car_wiper_right_node.map(|(m, _)| m),
            interior_steering_node: scene.car_interior_steering_node_matrix,
            interior_wiper_left_node: scene.car_interior_wiper_left_node.map(|(m, _)| m),
            interior_wiper_right_node: scene.car_interior_wiper_right_node.map(|(m, _)| m),
            headlight_l_local,
            headlight_r_local,
        });
    }

    /// Drops the preview car GPU buffers and offscreen RTT targets immediately so driving uses
    /// `0` preview VRAM and `0` GPU passes.
    pub(crate) fn clear_car(&mut self) {
        self.car = None;
        self.rtt = None;
        self.last_rendered_size = (0, 0);
    }

    pub(crate) fn set_pose(&mut self, pose: TurntablePose) {
        self.pose = pose.sanitized();
    }

    #[must_use]
    pub(crate) fn car_key(&self) -> Option<&TurntableCarKey> {
        self.car.as_ref().map(|c| &c.key)
    }

    #[must_use]
    pub(crate) const fn has_car(&self) -> bool {
        self.car.is_some()
    }

    fn ensure_rtt(&mut self, device: &wgpu::Device, target_w: u32, target_h: u32) {
        if let Some(rtt) = &self.rtt
            && rtt.width == target_w
            && rtt.height == target_h
        {
            return;
        }
        let rtt_format = wgpu::TextureFormat::Rgba8UnormSrgb;
        let size = wgpu::Extent3d {
            width: target_w,
            height: target_h,
            depth_or_array_layers: 1,
        };
        let msaa = (self.msaa_samples > 1).then(|| {
            let msaa_tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("turntable_rtt_msaa"),
                size,
                mip_level_count: 1,
                sample_count: self.msaa_samples,
                dimension: wgpu::TextureDimension::D2,
                format: rtt_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                texture_binding_view_dimension: None,
                view_formats: &[],
            });
            let msaa_view = msaa_tex.create_view(&wgpu::TextureViewDescriptor::default());
            (msaa_tex, msaa_view)
        });

        let resolved_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("turntable_rtt_resolved"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: rtt_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let resolved_view = resolved_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("turntable_rtt_depth"),
            size,
            mip_level_count: 1,
            sample_count: self.msaa_samples,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let overlay_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("turntable_overlay_bg"),
            layout: &self.overlay_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&resolved_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.overlay_uniform_buf.as_entire_binding(),
                },
            ],
        });

        self.rtt = Some(TurntableRttTargets {
            width: target_w,
            height: target_h,
            msaa,
            _resolved_tex: resolved_tex,
            resolved_view,
            _depth_tex: depth_tex,
            depth_view,
            overlay_bind_group,
        });
    }

    /// Renders the overhead shadow map and 4× MSAA studio RTT for the active preview car.
    pub(crate) fn render_offscreen(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        viewport_rect: [f32; 4],
    ) -> bool {
        if self.car.is_none() {
            return false;
        }
        let raw_w = viewport_rect[2].round().max(1.0);
        let raw_h = viewport_rect[3].round().max(1.0);
        if !raw_w.is_finite() || !raw_h.is_finite() || raw_w < 32.0 || raw_h < 32.0 {
            return false;
        }
        let scale = (TURNTABLE_MAX_RTT_W as f32 / raw_w)
            .min(TURNTABLE_MAX_RTT_H as f32 / raw_h)
            .min(1.0);
        let rtt_w = ((raw_w * scale).round() as u32).clamp(64, TURNTABLE_MAX_RTT_W);
        let rtt_h = ((raw_h * scale).round() as u32).clamp(64, TURNTABLE_MAX_RTT_H);

        self.ensure_rtt(device, rtt_w, rtt_h);
        self.last_rendered_size = (rtt_w, rtt_h);

        let pose = self.pose.sanitized();
        let Some(car) = self.car.as_ref() else {
            return false;
        };
        let Some(rtt) = self.rtt.as_ref() else {
            return false;
        };

        // Fixed `fov_y = 28°` standard-Z `[0.25, 45.0]` LH perspective framed directly on car
        // height and horizontal diagonal (so the car fills ~65% of the viewport cleanly across
        // wide `2.5:1..3.4:1` preview cards without clipping roof, wheels, or bumpers).
        let aspect = (rtt_w as f32 / rtt_h as f32).max(0.25);
        let fov_y = 28.0_f32.to_radians();
        let half_fov_y = 0.5 * fov_y;
        let half_fov_x = (half_fov_y.tan() * aspect).atan();
        let dist_v = (0.5 * car.height + 0.58) / half_fov_y.tan();
        let dist_h = (car.half_width.hypot(car.half_length) * 1.15) / half_fov_x.tan().max(0.2);
        let fit_dist = dist_v.max(dist_h) * 1.10 * pose.zoom_factor;

        let target = Vec3::new(0.0, car.center_y * 0.76, 0.0);
        let eye = target
            + Vec3::new(
                0.0,
                fit_dist * pose.pitch_rad.sin(),
                -fit_dist * pose.pitch_rad.cos(),
            );
        let view = Mat4::look_at_lh(eye, target, Vec3::Y);
        let proj = Mat4::perspective_lh(fov_y, aspect, 0.25, 45.0);
        let view_proj = proj * view;

        // Overhead key shadow camera
        let key_eye = Vec3::new(3.5, 7.2, -2.7);
        let shadow_view = Mat4::look_at_lh(key_eye, Vec3::ZERO, Vec3::Y);
        let shadow_proj = Mat4::orthographic_lh(-3.2, 3.2, -3.2, 3.2, 0.5, 16.0);
        let shadow_vp = shadow_proj * shadow_view;

        // Model matrices: plinth + car body + 4 wheels with live Garage camber/ride-height stance
        let car_rot = Mat4::from_rotation_y(pose.yaw_rad);
        let base_center = Mat4::from_translation(Vec3::new(
            -car.center_xz.x,
            car.ground_y,
            -car.center_xz.z,
        ));
        let avg_ride = 0.5 * (pose.front_ride_delta_m + pose.rear_ride_delta_m);
        let rake_pitch = ((pose.rear_ride_delta_m - pose.front_ride_delta_m) / 2.5).clamp(-0.04, 0.04);
        // LH `.sgc` local space has front = -Z, rear = +Z; `from_rotation_x(a)` gives
        // `y' = y cos(a) - z sin(a)`, so negating `rake_pitch` pitches nose (-Z) down & tail (+Z) up
        // when rear ride height exceeds front ride height.
        let body_mat = car_rot
            * Mat4::from_translation(Vec3::new(0.0, avg_ride, 0.0))
            * Mat4::from_rotation_x(-rake_pitch)
            * base_center;

        let mut models = [Mat4::IDENTITY; MAX_MODEL_SLOTS];
        models[0] = car_rot;
        models[1] = body_mat;
        for i in 0..4 {
            let pivot = car.wheel_pivots[i];
            let steer_i = if i < 2 { pose.front_steer_rad } else { 0.0 };
            // LH `.sgc` space (+X left, +Y up): negative camber leans wheel top inward toward x = 0.
            let camber_z = match i {
                0 => -pose.front_camber_rad,
                1 => pose.front_camber_rad,
                _ => 0.0,
            };
            let wheel_rot = Mat4::from_rotation_y(-steer_i) * Mat4::from_rotation_z(camber_z);
            let local_wheel = if car.wheels_centered {
                Mat4::from_translation(pivot) * wheel_rot
            } else {
                Mat4::from_translation(pivot) * wheel_rot * Mat4::from_translation(-pivot)
            };
            models[2 + i] = car_rot * base_center * local_wheel;
            let bd_pivot = car.brakedisc_pivots[i];
            let local_bd =
                Mat4::from_translation(bd_pivot) * wheel_rot * Mat4::from_translation(-bd_pivot);
            models[BRAKEDISC_SLOT_BASE as usize + i] = car_rot * base_center * local_bd;
            let gr_pivot = car.grunk_pivots[i];
            let local_gr =
                Mat4::from_translation(gr_pivot) * wheel_rot * Mat4::from_translation(-gr_pivot);
            models[GRUNK_SLOT_BASE as usize + i] = car_rot * base_center * local_gr;
            for part in 0..4usize {
                models[SUSP_LINK_SLOT_BASE as usize + i * 4 + part] = body_mat;
            }
        }
        for link in &car.articulated_links {
            let ci = link.corner as usize;
            let steer_i = if ci < 2 { pose.front_steer_rad } else { 0.0 };
            let camber_z = match ci {
                0 => -pose.front_camber_rad,
                1 => pose.front_camber_rad,
                _ => 0.0,
            };
            let wheel_rot = Mat4::from_rotation_y(-steer_i) * Mat4::from_rotation_z(camber_z);
            let gr_pivot = car.grunk_pivots[ci];
            let local_gr =
                Mat4::from_translation(gr_pivot) * wheel_rot * Mat4::from_translation(-gr_pivot);
            let local_link = eval_articulated_link_local_matrix(link, local_gr);
            let slot = SUSP_LINK_SLOT_BASE as usize + ci * 4 + link.part as usize;
            models[slot] = car_rot * base_center * local_link;
        }
        for m in &mut models[6..=10] {
            *m = Mat4::ZERO;
        }
        models[STEERING_WHEEL_SLOT as usize] = car
            .steering_node
            .map_or(body_mat, |n| body_mat * n);
        for pi in 0..7 {
            models[DETACHABLE_PANEL_SLOT_BASE as usize + pi] = body_mat;
        }
        models[WIPER_LEFT_SLOT as usize] = car
            .wiper_left_node
            .map_or(body_mat, |n| body_mat * n);
        models[WIPER_RIGHT_SLOT as usize] = car
            .wiper_right_node
            .map_or(body_mat, |n| body_mat * n);
        models[INTERIOR_STEERING_WHEEL_SLOT as usize] = car
            .interior_steering_node
            .or(car.steering_node)
            .map_or(body_mat, |n| body_mat * n);
        models[INTERIOR_WIPER_LEFT_SLOT as usize] = car
            .interior_wiper_left_node
            .or(car.wiper_left_node)
            .map_or(body_mat, |n| body_mat * n);
        models[INTERIOR_WIPER_RIGHT_SLOT as usize] = car
            .interior_wiper_right_node
            .or(car.wiper_right_node)
            .map_or(body_mat, |n| body_mat * n);

        // Compute rotated world-space wheel contact centers & headlamp anchors for floor AO / spill
        let mut wheel_world = [Vec3::ZERO; 4];
        for (i, slot) in wheel_world.iter_mut().enumerate() {
            let fallback = match i {
                0 => Vec3::new(car.half_width * 0.85, 0.0, -car.half_length * 0.62),
                1 => Vec3::new(-car.half_width * 0.85, 0.0, -car.half_length * 0.62),
                2 => Vec3::new(car.half_width * 0.85, 0.0, car.half_length * 0.62),
                _ => Vec3::new(-car.half_width * 0.85, 0.0, car.half_length * 0.62),
            };
            let src = if car.wheel_pivots[i].length_squared() > 0.05 {
                car.wheel_pivots[i]
            } else {
                fallback
            };
            *slot = (car_rot * base_center).transform_point3(src);
        }
        let hl_l_w = body_mat.transform_point3(car.headlight_l_local);
        let hl_r_w = body_mat.transform_point3(car.headlight_r_local);
        let hl_fwd_w = (car_rot.transform_vector3(Vec3::NEG_Z)).normalize_or(Vec3::NEG_Z);

        let frame_u = TurntableFrameUniform {
            view_proj: view_proj.to_cols_array_2d(),
            shadow_vp: shadow_vp.to_cols_array_2d(),
            camera_pos: [eye.x, eye.y, eye.z, REFLECTION_CLIP_RADIUS_M],
            car_box: [
                car.half_width,
                car.half_length,
                if pose.headlights { 1.0 } else { 0.0 },
                pose.yaw_rad,
            ],
            wheel_xz_01: [
                wheel_world[0].x,
                wheel_world[0].z,
                wheel_world[1].x,
                wheel_world[1].z,
            ],
            wheel_xz_23: [
                wheel_world[2].x,
                wheel_world[2].z,
                wheel_world[3].x,
                wheel_world[3].z,
            ],
            headlight_l: [
                hl_l_w.x,
                hl_l_w.y,
                hl_l_w.z,
                if pose.headlights { 1.0 } else { 0.0 },
            ],
            headlight_r: [
                hl_r_w.x,
                hl_r_w.y,
                hl_r_w.z,
                if pose.headlights { 1.0 } else { 0.0 },
            ],
            headlight_fwd: [hl_fwd_w.x, hl_fwd_w.y, hl_fwd_w.z, PLINTH_RADIUS_M],
            models: std::array::from_fn(|i| models[i].to_cols_array_2d()),
        };
        queue.write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&frame_u));

        let is_draw_visible = |d: &TurntableDrawItem| -> bool {
            let Some((kind, pred_on)) = d.light_switch else {
                return true;
            };
            let active = match kind {
                CarLightKind::Headlight | CarLightKind::Taillight => pose.headlights,
                CarLightKind::Brake | CarLightKind::Reverse => false,
                CarLightKind::LightGlass => true,
            };
            active == pred_on
        };

        // Pass 1: 512x512 overhead key shadow map (opaque + cutout car geometry)
        {
            let mut spass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("turntable_shadow_pass"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            spass.set_bind_group(0, &self.shadow_frame_bind_group, &[]);
            spass.set_vertex_buffer(0, car.vertex_buffer.slice(..));
            spass.set_index_buffer(car.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

            spass.set_pipeline(&self.shadow_opaque_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Opaque || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                spass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.uniform_offset]);
                spass.set_bind_group(2, tex_bg, &[]);
                spass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }
            spass.set_pipeline(&self.shadow_cutout_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Cutout || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                spass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.uniform_offset]);
                spass.set_bind_group(2, tex_bg, &[]);
                spass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }
        }

        // Back-to-front sort transparent glass draws for clean cabin/window layering
        let mut trans_indices: Vec<(usize, f32)> = car
            .draws
            .iter()
            .enumerate()
            .filter(|(_, d)| d.layer == RenderLayer::Transparent && is_draw_visible(d))
            .map(|(i, d)| {
                let slot = (d.transform_slot as usize).min(MAX_MODEL_SLOTS - 1);
                let wp = models[slot].transform_point3(d.bounds_center);
                (i, (wp - eye).length_squared())
            })
            .collect();
        trans_indices.sort_by(|a, b| b.1.total_cmp(&a.1));

        // Pass 2: Studio RTT pass (4x MSAA resolve when enabled, direct 1x render otherwise)
        {
            let (color_view, resolve_target, store_op) = match &rtt.msaa {
                Some((_, msaa_view)) => (msaa_view, Some(&rtt.resolved_view), wgpu::StoreOp::Discard),
                None => (&rtt.resolved_view, None, wgpu::StoreOp::Store),
            };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("turntable_studio_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: color_view,
                    depth_slice: None,
                    resolve_target,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.015,
                            g: 0.020,
                            b: 0.030,
                            a: 1.0,
                        }),
                        store: store_op,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &rtt.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });

            // 2a. Fullscreen studio cyclorama gradient
            pass.set_pipeline(&self.backdrop_pipeline);
            pass.draw(0..3, 0..1);

            // 2b. Mirrored opaque + cutout reflection beneath the brushed plinth
            pass.set_bind_group(0, &self.frame_bind_group, &[]);
            pass.set_vertex_buffer(0, car.vertex_buffer.slice(..));
            pass.set_index_buffer(car.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

            pass.set_pipeline(&self.refl_opaque_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Opaque || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                pass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.refl_uniform_offset]);
                pass.set_bind_group(2, tex_bg, &[]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }
            pass.set_pipeline(&self.refl_cutout_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Cutout || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                pass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.refl_uniform_offset]);
                pass.set_bind_group(2, tex_bg, &[]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }

            // 2c. Circular brushed slate plinth + studio floor (blends over reflection, stamps y = 0 depth)
            pass.set_pipeline(&self.plinth_pipeline);
            pass.set_bind_group(0, &self.frame_bind_group, &[]);
            pass.set_bind_group(1, &self.plinth_draw_bg, &[0]);
            pass.set_bind_group(2, &self.white_tex_bg, &[]);
            pass.set_vertex_buffer(0, self.plinth_vb.slice(..));
            pass.set_index_buffer(self.plinth_ib.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..self.plinth_index_count, 0, 0..1);

            // 2d. Real car geometry (Opaque -> Cutout -> sorted Transparent glass)
            pass.set_vertex_buffer(0, car.vertex_buffer.slice(..));
            pass.set_index_buffer(car.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

            pass.set_pipeline(&self.opaque_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Opaque || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                pass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.uniform_offset]);
                pass.set_bind_group(2, tex_bg, &[]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }

            pass.set_pipeline(&self.cutout_pipeline);
            for d in &car.draws {
                if d.layer != RenderLayer::Cutout || !is_draw_visible(d) {
                    continue;
                }
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                pass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.uniform_offset]);
                pass.set_bind_group(2, tex_bg, &[]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }

            pass.set_pipeline(&self.transparent_pipeline);
            for (idx, _) in trans_indices {
                let d = &car.draws[idx];
                let tex_bg = car
                    .tex_bind_groups
                    .get(d.tex_idx)
                    .unwrap_or(&self.white_tex_bg);
                pass.set_bind_group(1, &car.draw_uniform_bind_group, &[d.uniform_offset]);
                pass.set_bind_group(2, tex_bg, &[]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }
        }

        let _ = (&self.frame_bgl, &car.draw_uniform_buffer);
        true
    }

    /// Composites the resolved 3D turntable studio RTT onto `target_view` inside `viewport_rect`
    /// immediately after `hud_renderer.render(...)`.
    pub(crate) fn render_overlay(
        &self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        viewport: (u32, u32),
        viewport_rect: [f32; 4],
        hovered: bool,
    ) {
        let Some(rtt) = self.rtt.as_ref() else {
            return;
        };
        let sw = viewport.0.max(1) as f32;
        let sh = viewport.1.max(1) as f32;
        let [rx, ry, rw, rh] = viewport_rect;
        if !(rx.is_finite() && ry.is_finite() && rw.is_finite() && rh.is_finite() && rw > 1.0 && rh > 1.0) {
            return;
        }
        let x0 = (rx / sw) * 2.0 - 1.0;
        let x1 = ((rx + rw) / sw) * 2.0 - 1.0;
        let y_top = 1.0 - (ry / sh) * 2.0;
        let y_bot = 1.0 - ((ry + rh) / sh) * 2.0;
        let u = TurntableOverlayUniform {
            rect_ndc: [x0, y_bot, x1, y_top],
            params: [
                if self.encode_srgb { 1.0 } else { 0.0 },
                if hovered { 1.0 } else { 0.0 },
                (rw / rh).max(0.5),
                0.0,
            ],
        };
        queue.write_buffer(&self.overlay_uniform_buf, 0, bytemuck::bytes_of(&u));

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("turntable_overlay_pass"),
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
        pass.set_pipeline(&self.overlay_pipeline);
        pass.set_bind_group(0, &rtt.overlay_bind_group, &[]);
        pass.draw(0..6, 0..1);
    }
}

fn resolve_headlamp_anchors(
    flares: &[CarLightFlareDef],
    half_width: f32,
    half_length: f32,
) -> (Vec3, Vec3) {
    let mut left = Vec3::new(half_width * 0.62, 0.62, -half_length * 0.92);
    let mut right = Vec3::new(-half_width * 0.62, 0.62, -half_length * 0.92);
    let mut found_l = false;
    let mut found_r = false;
    for f in flares {
        if f.kind != CarLightKind::Headlight {
            continue;
        }
        let p = Vec3::from(f.pos);
        if !p.is_finite() {
            continue;
        }
        if p.x >= 0.0 && !found_l {
            left = p;
            found_l = true;
        } else if p.x < 0.0 && !found_r {
            right = p;
            found_r = true;
        }
    }
    (left, right)
}

/// Builds a lightweight circular plinth (`r = 2.95 m`) + surrounding studio floor plane (`r = 12 m`)
/// at `y = 0` (`~132` triangles total).
fn build_studio_plinth_mesh() -> (Vec<GpuVertex>, Vec<u32>) {
    const SEGMENTS: u32 = 64;
    let make_v = |x: f32, y: f32, z: f32| GpuVertex {
        position: [x, y, z],
        normal: [0.0, 1.0, 0.0],
        color: [1.0, 1.0, 1.0, 1.0],
        uv0: [0.5, 0.5],
        uv1: [0.5, 0.5],
        uv2: [0.5, 0.5],
        uv3: [0.5, 0.5],
        weights: [0.0, 0.0],
    };

    let mut verts = Vec::with_capacity((1 + SEGMENTS * 2) as usize);
    let mut inds = Vec::with_capacity((SEGMENTS * 9) as usize);

    // Center vertex (0)
    verts.push(make_v(0.0, 0.0, 0.0));
    // Inner plinth ring (1..=SEGMENTS)
    for i in 0..SEGMENTS {
        let a = (i as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
        verts.push(make_v(a.cos() * PLINTH_RADIUS_M, 0.0, a.sin() * PLINTH_RADIUS_M));
    }
    // Outer studio floor ring (SEGMENTS+1..=2*SEGMENTS)
    let outer_r = 12.0f32;
    for i in 0..SEGMENTS {
        let a = (i as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
        verts.push(make_v(a.cos() * outer_r, -0.002, a.sin() * outer_r));
    }

    for i in 0..SEGMENTS {
        let next = (i + 1) % SEGMENTS;
        let p0 = 1 + i;
        let p1 = 1 + next;
        let o0 = 1 + SEGMENTS + i;
        let o1 = 1 + SEGMENTS + next;
        // Inner plinth fan
        inds.extend_from_slice(&[0, p0, p1]);
        // Outer studio surround ring
        inds.extend_from_slice(&[p0, o0, o1, p0, o1, p1]);
    }

    (verts, inds)
}
