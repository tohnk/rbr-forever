//! Native `wgpu` Metal/Vulkan/DX12 renderer with hardware BC1/BC2/BC3 texture compression
//! (plus automatic CPU RGBA8 fallback) and both headless offscreen & interactive surface output.

use std::collections::BTreeMap;

use bytemuck::{Pod, Zeroable};
use rbr_formats::dds::{DdsFormat, DdsImage};
use rbr_formats::digidash::{LmDriverConfig, load_lm_driver_config};
use rbr_formats::ini::{CarLightFlareDef, CarLightKind, TrackWeatherPreset};
use rbr_formats::sgc::SgcDetachablePanelKind;
use wgpu::util::DeviceExt;

use crate::camera::{Camera, DEPTH_CLEAR, FrustumPlanes, aabb_distance_sq};
use crate::effects::{EffectsRenderer, WheelEffectInput};
use crate::hud::{
    HudRenderer, HudState, LoadingOverlayState, MenuOverlayState, UiLocaleLabels,
    car_turntable_rects,
};
use crate::live_world::LiveWorldRenderer;
use crate::mirror::{
    MIRROR_RTT_HEIGHT, MIRROR_RTT_WIDTH, RearviewMirrorRenderer, compute_rearview_camera,
};
use crate::particle_atlas::ShippedSpriteAtlases;
use crate::postprocess::{
    HDR_FORMAT, PostProcessRenderer, adapter_supports_hdr_msaa_4x, sanitize_msaa_samples,
};
use crate::scene::{
    AnimatedCharacterInstance, Atmosphere, BtbShaderMode, CharacterBehaviorKind, CrewRole,
    DETACHABLE_PANEL_SLOT_BASE, DeformableCarMesh, DetachedPanelPose, DrawSurface,
    DynamicPropRenderItem, FrameRenderStats, GpuVertex, LodClass, MAX_MODEL_SLOTS, RenderLayer,
    STEERING_WHEEL_SLOT, SceneData, StartClockDisplayState, TextureAsset, VehicleLightState,
    WIPER_LEFT_SLOT, WIPER_RIGHT_SLOT,
};
use crate::turntable::{CarTurntableRenderer, TurntableCarKey, TurntablePose};
use crate::windscreen::{WindscreenOverlayInput, WindscreenRenderer};
use crate::{RenderError, Result};

/// Number of directional shadow-map cascades (near car/road, mid trees/buildings, far terrain).
pub const SHADOW_CASCADE_COUNT: usize = 3;
/// Resolution per cascade of the directional CSM shadow array (`2048 × 2048 × 3` `Depth32Float`).
const SHADOW_MAP_SIZE: u32 = 2048;
/// Orthographic half-extents (meters) for `[near, mid, far]` directional shadow cascades.
const SHADOW_CASCADE_HALF_EXTENTS: [f32; SHADOW_CASCADE_COUNT] = [20.0, 80.0, 240.0];
/// Forward offsets (meters) ahead of focus along flat camera view direction for each cascade.
const SHADOW_CASCADE_FWD_OFFSETS: [f32; SHADOW_CASCADE_COUNT] = [5.0, 48.0, 155.0];
/// Light-space depth ranges `(pullback_toward_sun, push_past_focus)` per cascade (meters).
const SHADOW_CASCADE_DEPTH_SPANS: [(f32, f32); SHADOW_CASCADE_COUNT] =
    [(180.0, 110.0), (260.0, 170.0), (380.0, 260.0)];

/// Renderer initialization configuration.
#[derive(Debug, Clone, Copy)]
pub struct RendererConfig {
    /// Target color texture format (e.g. `Rgba8UnormSrgb` for headless PNG, or surface format for window).
    pub color_format: wgpu::TextureFormat,
    /// Multisample anti-aliasing sample count for the 3D HDR scene pass (`4` or `1`).
    pub msaa_samples: u32,
    /// Enables multipass Jimenez dual-filter bloom before GT-Filmic tone mapping.
    pub bloom_enabled: bool,
}

impl Default for RendererConfig {
    fn default() -> Self {
        Self {
            color_format: wgpu::TextureFormat::Rgba8UnormSrgb,
            msaa_samples: 4,
            bloom_enabled: true,
        }
    }
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct FrameUniform {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    cascade_view_proj: [[[f32; 4]; 4]; SHADOW_CASCADE_COUNT],
    cascade_splits: [f32; 4],
    eye_pos: [f32; 4],
    sun_dir: [f32; 4],
    ambient_color: [f32; 4],
    diffuse_color: [f32; 4],
    fog_color: [f32; 4],
    fog_params: [f32; 4],
    sky_zenith: [f32; 4],
    sky_horizon: [f32; 4],
    shadow_params: [f32; 4],
    weather_params: [f32; 4],
    headlight_pos_l: [f32; 4],
    headlight_dir_l: [f32; 4],
    headlight_pos_r: [f32; 4],
    headlight_dir_r: [f32; 4],
    headlight_color: [f32; 4],
    headlight_params: [f32; 4],
    models: [[[f32; 4]; 4]; MAX_MODEL_SLOTS],
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct ShadowCascadeUniform {
    light_view_proj: [[f32; 4]; 4],
    meta: [u32; 4],
}

struct HeadlightUniforms {
    pos_l: [f32; 4],
    dir_l: [f32; 4],
    pos_r: [f32; 4],
    dir_r: [f32; 4],
    color: [f32; 4],
    params: [f32; 4],
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct DrawUniform {
    base_color: [f32; 4],
    flags: [f32; 4],
    extra: [f32; 4],
    spec_color: [f32; 4],
}

/// Live control inputs driving interior driver arm/steering/gearshift/handbrake pose blending
/// via `Misc/LM_Driver.ini` (`LocoMotion.dll!0x1001ea00`).
#[derive(Debug, Clone, Copy, Default)]
pub struct DriverAnimInput {
    pub steer_wheel_angle_rad: f32,
    /// Remaining duration (seconds) of an active gearshift pulse (`> 0.0` reaches for gear lever).
    pub gear_shift_timer_s: f32,
    /// Normalized handbrake pull (`0.0..=1.0`).
    pub handbrake_01: f32,
}

struct GpuDraw {
    layer: RenderLayer,
    lod: LodClass,
    bounds_center: glam::Vec3,
    bounds_min: glam::Vec3,
    bounds_max: glam::Vec3,
    max_draw_dist: f32,
    vertex_offset: i32,
    first_index: u32,
    index_count: u32,
    tex_set_idx: usize,
    uniform_offset: u32,
    transform_slot: u32,
    alpha_cutout: bool,
    light_switch: Option<(CarLightKind, bool)>,
    crew_role: Option<CrewRole>,
    is_rearview_mirror: bool,
    is_player_car: bool,
    start_clock_lamp: Option<bool>,
    animated_char_idx: Option<usize>,
    source_prop_id: Option<u32>,
}

/// GPU-resident scene and render pipelines backed by `wgpu`.
pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    color_format: wgpu::TextureFormat,
    msaa_samples: u32,
    bloom_enabled: bool,
    supports_bc: bool,
    adapter_name: String,

    shadow_opaque_pipeline: wgpu::RenderPipeline,
    shadow_cutout_pipeline: wgpu::RenderPipeline,
    sky_pipeline: wgpu::RenderPipeline,
    opaque_pipeline: wgpu::RenderPipeline,
    cutout_pipeline: wgpu::RenderPipeline,
    transparent_pipeline: wgpu::RenderPipeline,
    /// 1× `Rgba16Float` pipelines used for the 1× rearview mirror RTT pass when `msaa_samples > 1`.
    mirror_pipelines_1x: Option<(
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
        wgpu::RenderPipeline,
    )>,

    frame_buffer: wgpu::Buffer,
    frame_bind_group: wgpu::BindGroup,
    shadow_frame_bind_group: wgpu::BindGroup,
    shadow_cascade_buffers: [wgpu::Buffer; SHADOW_CASCADE_COUNT],
    shadow_cascade_bind_groups: [wgpu::BindGroup; SHADOW_CASCADE_COUNT],
    shadow_cascade_views: [wgpu::TextureView; SHADOW_CASCADE_COUNT],
    shadows_enabled: bool,
    culling_enabled: bool,
    last_frame_stats: FrameRenderStats,

    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    draw_uniform_bind_group: wgpu::BindGroup,
    tex_set_bind_groups: Vec<wgpu::BindGroup>,
    white_tex_set_idx: usize,
    draws: Vec<GpuDraw>,
    knocked_props: std::collections::BTreeSet<u32>,

    atmosphere: Atmosphere,
    models: [glam::Mat4; MAX_MODEL_SLOTS],
    car_static_body_matrix: glam::Mat4,
    car_is_dynamic: bool,
    car_wheel_pivots: [glam::Vec3; 4],
    car_steering_node_matrix: Option<glam::Mat4>,
    steer_wheel_angle_rad: f32,
    car_wiper_left_node: Option<(glam::Mat4, f32)>,
    car_wiper_right_node: Option<(glam::Mat4, f32)>,
    wiper_angle_rad: f32,
    car_panel_pivots: [glam::Vec3; 7],
    detached_panels: [DetachedPanelPose; 7],
    car_light_flares: Vec<CarLightFlareDef>,
    car_lights: VehicleLightState,
    headlight_damage: [f32; 2],
    deformable_car_meshes: Vec<DeformableCarMesh>,
    applied_deform_revision: Option<u32>,
    animated_characters: Vec<AnimatedCharacterInstance>,
    lm_driver_config: LmDriverConfig,
    driver_anim: DriverAnimInput,
    hide_driver_in_cockpit: bool,
    start_clock_matrix: Option<glam::Mat4>,
    start_clock_state: StartClockDisplayState,
    car_interior_mirror_pos: Option<glam::Vec3>,
    has_3d_mirror_mesh: bool,
    mirror_enabled: bool,
    virtual_mirror_visible: bool,
    mirror_renderer: RearviewMirrorRenderer,
    ghost_wheel_pivots: [glam::Vec3; 4],
    postprocess: PostProcessRenderer,
    live_world_renderer: LiveWorldRenderer,
    effects_renderer: EffectsRenderer,
    windscreen_renderer: WindscreenRenderer,
    shipped_sprite_textures_loaded: usize,
    hud_renderer: HudRenderer,
    turntable_renderer: CarTurntableRenderer,
    hud_state: Option<HudState>,
    menu_state: Option<MenuOverlayState>,
    loading_state: Option<LoadingOverlayState>,
}

impl Renderer {
    /// Creates a headless GPU device + renderer and uploads `scene` to VRAM.
    pub fn new_headless(scene: &SceneData) -> Result<Self> {
        Self::new_headless_with_config(scene, RendererConfig::default())
    }

    /// Creates a headless GPU device + renderer with an explicit [`RendererConfig`].
    pub fn new_headless_with_config(
        scene: &SceneData,
        mut config: RendererConfig,
    ) -> Result<Self> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor::default());
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        }))
        .ok_or_else(|| RenderError::Gpu("no compatible GPU adapter found".to_string()))?;

        let (device, queue, supports_bc) = request_device(&adapter)?;
        let adapter_name = format!("{} ({:?})", adapter.get_info().name, adapter.get_info().backend);
        let requested_msaa = sanitize_msaa_samples(config.msaa_samples);
        config.msaa_samples = if requested_msaa > 1 && adapter_supports_hdr_msaa_4x(&adapter) {
            requested_msaa
        } else {
            1
        };
        Self::from_device(device, queue, supports_bc, adapter_name, config, scene)
    }

    /// Creates a renderer using an externally created device/queue (for interactive `winit` surfaces).
    pub fn from_device(
        device: wgpu::Device,
        queue: wgpu::Queue,
        supports_bc: bool,
        adapter_name: String,
        config: RendererConfig,
        scene: &SceneData,
    ) -> Result<Self> {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        // Basic `@binding(0) frame` layout shared by effects & car light flares.
        let shadow_frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_frame_bgl"),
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

        // Shadow depth-pass layout: `@binding(0) frame` + `@binding(3) shadow_cascade` (per-cascade matrix).
        let shadow_pass_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow_pass_bgl"),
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
                    binding: 3,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: wgpu::BufferSize::new(
                            std::mem::size_of::<ShadowCascadeUniform>() as u64,
                        ),
                    },
                    count: None,
                },
            ],
        });

        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame_bgl"),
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
                        view_dimension: wgpu::TextureViewDimension::D2Array,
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

        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tex_bgl"),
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
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let draw_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("draw_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<DrawUniform>() as u64
                    ),
                },
                count: None,
            }],
        });

        let sky_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky_layout"),
            bind_group_layouts: &[&frame_bgl],
            push_constant_ranges: &[],
        });
        let shadow_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow_layout"),
            bind_group_layouts: &[&shadow_pass_bgl, &tex_bgl, &draw_bgl],
            push_constant_ranges: &[],
        });
        let geom_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("geom_layout"),
            bind_group_layouts: &[&frame_bgl, &tex_bgl, &draw_bgl],
            push_constant_ranges: &[],
        });

        let shadow_depth_state = Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::LessEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState {
                constant: 2,
                slope_scale: 2.0,
                clamp: 0.0,
            },
        });
        let shadow_opaque_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("shadow_opaque_pipeline"),
                layout: Some(&shadow_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow"),
                    buffers: &[GpuVertex::LAYOUT],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: None,
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: shadow_depth_state.clone(),
                multisample: wgpu::MultisampleState::default(),
                multiview: None,
                cache: None,
            });
        let shadow_cutout_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("shadow_cutout_pipeline"),
                layout: Some(&shadow_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow_cutout"),
                    buffers: &[GpuVertex::LAYOUT],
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
                depth_stencil: shadow_depth_state,
                multisample: wgpu::MultisampleState::default(),
                multiview: None,
                cache: None,
            });

        let msaa_samples = sanitize_msaa_samples(config.msaa_samples);

        let make_sky_pipeline = |label: &str, sample_count: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&sky_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_sky"),
                    buffers: &[],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_sky"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: HDR_FORMAT,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: false,
                    depth_compare: wgpu::CompareFunction::Always,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                multiview: None,
                cache: None,
            })
        };

        let make_geom_pipeline = |label: &str,
                                  cull_mode: Option<wgpu::Face>,
                                  depth_write: bool,
                                  blend: Option<wgpu::BlendState>,
                                  sample_count: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&geom_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    buffers: &[GpuVertex::LAYOUT],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: HDR_FORMAT,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: depth_write,
                    depth_compare: wgpu::CompareFunction::Greater,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: sample_count,
                    ..Default::default()
                },
                multiview: None,
                cache: None,
            })
        };

        let sky_pipeline = make_sky_pipeline("sky_pipeline", msaa_samples);
        let opaque_pipeline = make_geom_pipeline(
            "opaque_pipeline",
            Some(wgpu::Face::Back),
            true,
            None,
            msaa_samples,
        );
        let cutout_pipeline =
            make_geom_pipeline("cutout_pipeline", None, true, None, msaa_samples);
        let transparent_pipeline = make_geom_pipeline(
            "transparent_pipeline",
            None,
            false,
            Some(wgpu::BlendState::ALPHA_BLENDING),
            msaa_samples,
        );
        let mirror_pipelines_1x = if msaa_samples > 1 {
            Some((
                make_sky_pipeline("mirror_sky_pipeline_1x", 1),
                make_geom_pipeline(
                    "mirror_opaque_pipeline_1x",
                    Some(wgpu::Face::Back),
                    true,
                    None,
                    1,
                ),
                make_geom_pipeline("mirror_cutout_pipeline_1x", None, true, None, 1),
            ))
        } else {
            None
        };

        // 3-cascade directional CSM shadow map (`2048 × 2048 × 3` `Depth32Float` array).
        let shadow_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow_csm_array_tex"),
            size: wgpu::Extent3d {
                width: SHADOW_MAP_SIZE,
                height: SHADOW_MAP_SIZE,
                depth_or_array_layers: SHADOW_CASCADE_COUNT as u32,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_array_view = shadow_tex.create_view(&wgpu::TextureViewDescriptor {
            label: Some("shadow_csm_array_view"),
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            base_array_layer: 0,
            array_layer_count: Some(SHADOW_CASCADE_COUNT as u32),
            ..Default::default()
        });
        let shadow_cascade_views: [wgpu::TextureView; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|layer| {
                shadow_tex.create_view(&wgpu::TextureViewDescriptor {
                    label: Some("shadow_cascade_layer_view"),
                    dimension: Some(wgpu::TextureViewDimension::D2),
                    base_array_layer: layer as u32,
                    array_layer_count: Some(1),
                    ..Default::default()
                })
            });
        let shadow_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow_cmp_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Nearest,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame_uniform_buf"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow_frame_bg"),
            layout: &shadow_frame_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: frame_buffer.as_entire_binding(),
            }],
        });
        let shadow_cascade_buffers: [wgpu::Buffer; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|_| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("shadow_cascade_uniform_buf"),
                    size: std::mem::size_of::<ShadowCascadeUniform>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            });
        let shadow_cascade_bind_groups: [wgpu::BindGroup; SHADOW_CASCADE_COUNT] =
            std::array::from_fn(|c| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("shadow_cascade_pass_bg"),
                    layout: &shadow_pass_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: frame_buffer.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: shadow_cascade_buffers[c].as_entire_binding(),
                        },
                    ],
                })
            });
        let frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("frame_bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&shadow_array_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&shadow_sampler),
                },
            ],
        });

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("rbr_sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });

        // Upload all scene textures plus neutral internal fallbacks (flat tangent normal & black).
        let mut tex_views: Vec<wgpu::TextureView> = Vec::with_capacity(scene.textures.len() + 2);
        for asset in &scene.textures {
            tex_views.push(upload_texture(&device, &queue, asset, supports_bc));
        }
        if tex_views.is_empty() {
            tex_views.push(upload_rgba8(&device, &queue, "<white>", 1, 1, &[255, 255, 255, 255]));
        }
        let scene_tex_max = tex_views.len().saturating_sub(1);
        let default_normal_idx = tex_views.len();
        tex_views.push(upload_rgba8(
            &device,
            &queue,
            "<flat_normal>",
            1,
            1,
            &[128, 128, 255, 255],
        ));
        let default_black_idx = tex_views.len();
        tex_views.push(upload_rgba8(
            &device,
            &queue,
            "<black>",
            1,
            1,
            &[0, 0, 0, 255],
        ));

        // Upload scene vertex & index buffers (provide non-empty 1-element dummy if scene is empty).
        let dummy_v = [GpuVertex {
            position: [0.0; 3],
            normal: [0.0, 1.0, 0.0],
            color: [1.0; 4],
            uv0: [0.0; 2],
            uv1: [0.0; 2],
            uv2: [0.0; 2],
            uv3: [0.0; 2],
        }];
        let vbytes: &[u8] = if scene.vertices.is_empty() {
            bytemuck::cast_slice(&dummy_v)
        } else {
            bytemuck::cast_slice(&scene.vertices)
        };
        let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("scene_vb"),
            contents: vbytes,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        });

        let dummy_i = [0u32; 3];
        let ibytes: &[u8] = if scene.indices.is_empty() {
            bytemuck::cast_slice(&dummy_i)
        } else {
            bytemuck::cast_slice(&scene.indices)
        };
        let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("scene_ib"),
            contents: ibytes,
            usage: wgpu::BufferUsages::INDEX,
        });

        // Sort draws by (layer, tex0, tex1, tex2, tex3) to minimize pipeline and bind-group switches.
        let mut sorted_draws: Vec<&DrawSurface> = scene.draws.iter().collect();
        sorted_draws.sort_by_key(|d| {
            (
                d.layer,
                d.tex0,
                d.tex1.unwrap_or(0),
                d.tex2.unwrap_or(0),
                d.tex3.unwrap_or(0),
            )
        });

        let align = device.limits().min_uniform_buffer_offset_alignment.max(256) as usize;
        let draw_stride = align.max(std::mem::size_of::<DrawUniform>().next_multiple_of(align));
        let total_uniform_bytes = (sorted_draws.len().max(1)) * draw_stride;
        let mut uniform_blob = vec![0u8; total_uniform_bytes];

        let mut tex_set_cache: BTreeMap<(usize, usize, usize, usize), usize> = BTreeMap::new();
        let mut tex_set_bind_groups: Vec<wgpu::BindGroup> = Vec::new();
        let mut gpu_draws: Vec<GpuDraw> = Vec::with_capacity(sorted_draws.len());

        for (i, d) in sorted_draws.iter().enumerate() {
            let t0 = d.tex0.min(scene_tex_max);
            let t1 = d.tex1.unwrap_or(0).min(scene_tex_max);
            let t2 = match d.tex2 {
                Some(idx) => idx.min(scene_tex_max),
                None if d.btb_shader_mode == BtbShaderMode::MultiplyAdd => 0,
                None => default_normal_idx,
            };
            let t3 = match d.tex3 {
                Some(idx) => idx.min(scene_tex_max),
                None if d.btb_shader_mode == BtbShaderMode::MultiplyAdd => default_black_idx,
                None => 0,
            };
            let set_idx = *tex_set_cache.entry((t0, t1, t2, t3)).or_insert_with(|| {
                let idx = tex_set_bind_groups.len();
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("tex_set_bg"),
                    layout: &tex_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&tex_views[t0]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::TextureView(&tex_views[t1]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::TextureView(&tex_views[t2]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: wgpu::BindingResource::TextureView(&tex_views[t3]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 4,
                            resource: wgpu::BindingResource::Sampler(&sampler),
                        },
                    ],
                });
                tex_set_bind_groups.push(bg);
                idx
            });

            let second_tex_flag = if !d.has_second_tex {
                0.0
            } else if d.vert_lerp_blend {
                2.0
            } else {
                1.0
            };
            let u = DrawUniform {
                base_color: d.base_color,
                flags: [
                    second_tex_flag,
                    if d.alpha_cutout { 1.0 } else { 0.0 },
                    d.alpha_ref,
                    if d.lit { 1.0 } else { 0.0 },
                ],
                extra: [
                    if d.is_rearview_mirror {
                        2.0
                    } else if d.is_sky {
                        1.0
                    } else {
                        0.0
                    },
                    d.shininess,
                    d.transform_slot as f32,
                    d.btb_shader_mode as u32 as f32,
                ],
                spec_color: [
                    d.specular_color[0],
                    d.specular_color[1],
                    d.specular_color[2],
                    d.emissive_boost,
                ],
            };
            let off = i * draw_stride;
            let raw = bytemuck::bytes_of(&u);
            uniform_blob[off..off + raw.len()].copy_from_slice(raw);

            let (bounds_min, bounds_max) = scene.resolve_draw_bounds(d);
            let bounds_center = if bounds_min.is_finite() && bounds_max.is_finite() {
                (bounds_min + bounds_max) * 0.5
            } else {
                d.bounds_center
            };
            gpu_draws.push(GpuDraw {
                layer: d.layer,
                lod: d.lod,
                bounds_center,
                bounds_min,
                bounds_max,
                max_draw_dist: d.max_draw_dist,
                vertex_offset: d.vertex_offset as i32,
                first_index: d.first_index,
                index_count: d.index_count,
                tex_set_idx: set_idx,
                uniform_offset: off as u32,
                transform_slot: d.transform_slot,
                alpha_cutout: d.alpha_cutout,
                light_switch: d.light_switch,
                crew_role: d.crew_role,
                is_rearview_mirror: d.is_rearview_mirror,
                is_player_car: d.is_player_car,
                start_clock_lamp: d.start_clock_lamp,
                animated_char_idx: d.animated_char_idx,
                source_prop_id: d.source_prop_id,
            });
        }

        // Ensure a pure white `(0, 0, default_normal, 0)` texture set exists for dynamic prop boxes.
        let white_tex_set_idx = *tex_set_cache
            .entry((0, 0, default_normal_idx, 0))
            .or_insert_with(|| {
                let idx = tex_set_bind_groups.len();
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("white_tex_set_bg"),
                    layout: &tex_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&tex_views[0]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::TextureView(&tex_views[0]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::TextureView(
                                &tex_views[default_normal_idx],
                            ),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: wgpu::BindingResource::TextureView(&tex_views[0]),
                        },
                        wgpu::BindGroupEntry {
                            binding: 4,
                            resource: wgpu::BindingResource::Sampler(&sampler),
                        },
                    ],
                });
                tex_set_bind_groups.push(bg);
                idx
            });

        let draw_uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("draw_uniform_buf"),
            contents: &uniform_blob,
            usage: wgpu::BufferUsages::UNIFORM,
        });
        let draw_uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("draw_uniform_bg"),
            layout: &draw_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &draw_uniform_buffer,
                    offset: 0,
                    size: wgpu::BufferSize::new(std::mem::size_of::<DrawUniform>() as u64),
                }),
            }],
        });

        let prop_draw_uniform = DrawUniform {
            base_color: [1.0, 1.0, 1.0, 1.0],
            flags: [0.0, 0.0, 0.0, 1.0], // lit = 1.0 (uses per-vertex RGB color)
            extra: [0.0, 12.0, 0.0, 0.0], // slot 0 = world space
            spec_color: [0.4, 0.4, 0.4, 0.0],
        };
        let clock_draw_uniform = DrawUniform {
            base_color: [1.0, 1.0, 1.0, 1.0],
            flags: [0.0, 0.0, 0.0, 0.0], // opaque unlit LED board (`HedgeHog3D.dll!0x100706c0`)
            extra: [0.0, 0.0, 0.0, 0.0],
            spec_color: [1.0, 1.0, 1.0, 1.85], // HDR self-lit LEDs feeding subtle night bloom
        };
        let live_world_renderer = LiveWorldRenderer::new(
            &device,
            &queue,
            &shadow_frame_bgl,
            &draw_bgl,
            &tex_bgl,
            &sampler,
            &tex_views[0],
            HDR_FORMAT,
            msaa_samples,
            bytemuck::bytes_of(&prop_draw_uniform),
            bytemuck::bytes_of(&clock_draw_uniform),
            scene.game_root.as_deref(),
        );
        let mirror_renderer = RearviewMirrorRenderer::new(
            &device,
            &frame_bgl,
            &tex_bgl,
            &shadow_array_view,
            &shadow_sampler,
            &sampler,
            &tex_views[0],
            config.color_format,
            std::mem::size_of::<FrameUniform>() as u64,
        );
        let has_3d_mirror_mesh = gpu_draws.iter().any(|d| d.is_rearview_mirror);
        let lm_driver_config = scene
            .game_root
            .as_deref()
            .map(load_lm_driver_config)
            .unwrap_or_default();

        let initial_body = scene.car_initial_body_matrix;
        let mut models = [glam::Mat4::IDENTITY; MAX_MODEL_SLOTS];
        models[0] = glam::Mat4::IDENTITY;
        for m in &mut models[1..=5] {
            *m = initial_body;
        }
        for m in &mut models[6..=10] {
            *m = glam::Mat4::ZERO;
        }
        models[STEERING_WHEEL_SLOT as usize] = scene
            .car_steering_node_matrix
            .map_or(initial_body, |n| initial_body * n);
        for pi in 0..7 {
            models[DETACHABLE_PANEL_SLOT_BASE as usize + pi] = initial_body;
        }
        models[WIPER_LEFT_SLOT as usize] = scene
            .car_wiper_left_node
            .map_or(initial_body, |(n, _)| initial_body * n);
        models[WIPER_RIGHT_SLOT as usize] = scene
            .car_wiper_right_node
            .map_or(initial_body, |(n, _)| initial_body * n);

        let atlases = ShippedSpriteAtlases::load(scene.game_root.as_deref());
        let shipped_sprite_textures_loaded = atlases.shipped_textures_loaded;
        let mut effects_renderer = EffectsRenderer::new(
            &device,
            &queue,
            &shadow_frame_bgl,
            HDR_FORMAT,
            msaa_samples,
            &atlases,
        );
        effects_renderer.set_precipitation(
            scene.atmosphere.weather_kind.is_snow(),
            scene.atmosphere.precipitation_intensity,
        );
        let postprocess = PostProcessRenderer::new(&device, &queue, config.color_format, msaa_samples);
        let windscreen_renderer =
            WindscreenRenderer::new(&device, &queue, config.color_format, &atlases);
        let hud_renderer =
            HudRenderer::new(&device, &queue, config.color_format, scene.game_root.as_deref());
        let turntable_renderer = CarTurntableRenderer::new(&device, &queue, config.color_format);

        Ok(Self {
            device,
            queue,
            color_format: config.color_format,
            msaa_samples,
            bloom_enabled: config.bloom_enabled,
            supports_bc,
            adapter_name,
            shadow_opaque_pipeline,
            shadow_cutout_pipeline,
            sky_pipeline,
            opaque_pipeline,
            cutout_pipeline,
            transparent_pipeline,
            mirror_pipelines_1x,
            frame_buffer,
            frame_bind_group,
            shadow_frame_bind_group,
            shadow_cascade_buffers,
            shadow_cascade_bind_groups,
            shadow_cascade_views,
            shadows_enabled: true,
            culling_enabled: true,
            last_frame_stats: FrameRenderStats::default(),
            vertex_buffer,
            index_buffer,
            draw_uniform_bind_group,
            tex_set_bind_groups,
            white_tex_set_idx,
            draws: gpu_draws,
            knocked_props: std::collections::BTreeSet::new(),
            atmosphere: scene.atmosphere,
            models,
            car_static_body_matrix: scene.car_initial_body_matrix,
            car_is_dynamic: scene.car_is_dynamic,
            car_wheel_pivots: scene.car_wheel_pivots,
            car_steering_node_matrix: scene.car_steering_node_matrix,
            steer_wheel_angle_rad: 0.0,
            car_wiper_left_node: scene.car_wiper_left_node,
            car_wiper_right_node: scene.car_wiper_right_node,
            wiper_angle_rad: 0.0,
            car_panel_pivots: scene.car_panel_pivots,
            detached_panels: [DetachedPanelPose::default(); 7],
            car_light_flares: scene.car_light_flares.clone(),
            car_lights: VehicleLightState::default(),
            headlight_damage: [0.0; 2],
            deformable_car_meshes: scene.deformable_car_meshes.clone(),
            applied_deform_revision: Some(0),
            animated_characters: scene.animated_characters.clone(),
            lm_driver_config,
            driver_anim: DriverAnimInput::default(),
            hide_driver_in_cockpit: false,
            start_clock_matrix: scene.start_clock_matrix,
            start_clock_state: StartClockDisplayState::default(),
            car_interior_mirror_pos: scene.car_crew_anchors.interior_mirror_pos,
            has_3d_mirror_mesh,
            mirror_enabled: true,
            virtual_mirror_visible: false,
            mirror_renderer,
            ghost_wheel_pivots: scene.ghost_wheel_pivots,
            postprocess,
            live_world_renderer,
            effects_renderer,
            windscreen_renderer,
            shipped_sprite_textures_loaded,
            hud_renderer,
            turntable_renderer,
            hud_state: None,
            menu_state: None,
            loading_state: None,
        })
    }

    /// Enables or disables real-time 3-cascade directional sunlight shadow maps.
    pub fn set_shadows_enabled(&mut self, enabled: bool) {
        self.shadows_enabled = enabled;
    }

    /// Returns the active renderer configuration (color format, MSAA sample count, bloom toggle).
    #[must_use]
    pub const fn config(&self) -> RendererConfig {
        RendererConfig {
            color_format: self.color_format,
            msaa_samples: self.msaa_samples,
            bloom_enabled: self.bloom_enabled,
        }
    }

    /// Returns the active 3D scene MSAA sample count (`4` or `1`).
    #[must_use]
    pub const fn msaa_samples(&self) -> u32 {
        self.msaa_samples
    }

    /// Returns whether multipass HDR bloom is enabled.
    #[must_use]
    pub const fn bloom_enabled(&self) -> bool {
        self.bloom_enabled
    }

    /// Enables or disables multipass HDR bloom before GT-Filmic tone mapping.
    pub fn set_bloom_enabled(&mut self, enabled: bool) {
        self.bloom_enabled = enabled;
    }

    /// Enables or disables 6-plane AABB frustum and distance-LOD culling (enabled by default).
    pub fn set_culling_enabled(&mut self, enabled: bool) {
        self.culling_enabled = enabled;
    }

    /// Returns draw/triangle submission and frustum/LOD culling telemetry from the most recent frame.
    #[must_use]
    pub fn last_frame_stats(&self) -> FrameRenderStats {
        self.last_frame_stats
    }

    /// Updates dynamic tyre skidmark ribbons and surface-aware dust/gravel/snow/water/smoke
    /// wheel-spray particles for the latest simulation step.
    pub fn update_effects(&mut self, wheels: &[WheelEffectInput; 4], dt: f32) {
        self.effects_renderer.update(wheels, dt);
    }

    /// Hides static stage prop draw surfaces whose `source_prop_id` has been knocked loose into
    /// dynamic tumbling prop rendering.
    pub fn set_knocked_props(&mut self, props: &std::collections::BTreeSet<u32>) {
        if &self.knocked_props != props {
            self.knocked_props.clone_from(props);
        }
    }

    /// Clears all persistent skidmarks, particle trails, dynamic tumbling props, knocked-prop hide
    /// flags, triggered trackside character timers, and 2D windscreen droplets (e.g. stage restart).
    pub fn clear_effects(&mut self) {
        self.effects_renderer.clear();
        self.windscreen_renderer.clear();
        self.live_world_renderer.clear_dynamic_props();
        self.knocked_props.clear();
        self.reset_triggered_characters();
    }

    /// Breaks continuous skidmark ribbon anchors across vehicle teleports (Call-for-Help /
    /// spectator recovery) so grounded wheels never bridge a stretched skidmark across the jump.
    pub fn break_skid_anchors(&mut self) {
        self.effects_renderer.break_skid_anchors();
    }

    /// Resets proximity-triggered trackside character/wildlife timestamps (e.g. on stage restart
    /// or replay discontinuity/rewind) so characters re-trigger cleanly at earlier timestamps,
    /// and immediately re-skins any previously triggered character back to its idle pose/AABB so
    /// characters currently beyond the 125 m skinning radius do not remain frozen at their bolted
    /// end-pose.
    pub fn reset_triggered_characters(&mut self) {
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        let mut gpu_scratch: Vec<GpuVertex> = Vec::new();
        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            if ch.triggered_elapsed_s.take().is_none() {
                continue;
            }
            let posed_meshes =
                ch.character
                    .evaluate_pose(ch.animation.as_ref(), ch.time_offset_s, true, ch.unit_scale);
            let world_det = ch.world_matrix.determinant();
            let normal_mat = if world_det.is_finite() && world_det.abs() > 1e-8 {
                glam::Mat3::from_mat4(ch.world_matrix).inverse().transpose()
            } else {
                glam::Mat3::IDENTITY
            };
            let flip_winding = world_det.is_finite() && world_det < 0.0;
            let mut char_min = glam::Vec3::splat(f32::INFINITY);
            let mut char_max = glam::Vec3::splat(f32::NEG_INFINITY);

            for (mesh_idx, vstart, base_verts) in &ch.mesh_slices {
                let Some(posed) = posed_meshes.get(*mesh_idx) else {
                    continue;
                };
                let n = posed.positions.len().min(base_verts.len());
                if n == 0 {
                    continue;
                }
                gpu_scratch.clear();
                gpu_scratch.reserve(n);
                for ((&base_v, &pos), &norm) in base_verts
                    .iter()
                    .zip(posed.positions.iter())
                    .zip(posed.normals.iter())
                    .take(n)
                {
                    let mut v = base_v;
                    let wp = ch.world_matrix.transform_point3(glam::Vec3::from(pos));
                    if wp.is_finite() {
                        char_min = char_min.min(wp);
                        char_max = char_max.max(wp);
                    }
                    let mut wn = normal_mat.mul_vec3(glam::Vec3::from(norm));
                    if flip_winding {
                        wn = -wn;
                    }
                    v.position = wp.to_array();
                    v.normal = wn.normalize_or(glam::Vec3::Y).to_array();
                    gpu_scratch.push(v);
                }
                let byte_offset = u64::from(*vstart) * vstride;
                self.queue.write_buffer(
                    &self.vertex_buffer,
                    byte_offset,
                    bytemuck::cast_slice(&gpu_scratch),
                );
            }

            if ch.transform_slot == 0 && char_min.is_finite() && char_max.is_finite() {
                let pad = glam::Vec3::splat(0.45);
                let bmin = char_min - pad;
                let bmax = char_max + pad;
                let bctr = (bmin + bmax) * 0.5;
                for d in &mut self.draws {
                    if d.animated_char_idx == Some(char_idx) {
                        d.bounds_min = bmin;
                        d.bounds_max = bmax;
                        d.bounds_center = bctr;
                    }
                }
            }
        }
    }

    /// Advances 2D interior windscreen raindrop accumulation, airflow streaking, wiper clearing,
    /// and cracked-glass overlay (`RBR!0x00451770`, `0x005f23f0`, `0x005f3960`, `0x005f5960`).
    pub fn update_windscreen(&mut self, dt: f32, input: WindscreenOverlayInput) {
        self.windscreen_renderer.step(dt, input);
    }

    /// Clears all active 2D windscreen droplets and fading wiper trails.
    pub fn clear_windscreen(&mut self) {
        self.windscreen_renderer.clear();
    }

    /// Returns the number of active 2D raindrops/snowflakes currently clinging to the windscreen.
    #[must_use]
    pub fn windscreen_drop_count(&self) -> usize {
        self.windscreen_renderer.active_drop_count()
    }

    /// Returns the cumulative number of windscreen droplets cleared by sweeping wiper blades.
    #[must_use]
    pub const fn windscreen_wiped_total(&self) -> u64 {
        self.windscreen_renderer.wiped_count_total()
    }

    /// Returns how many authentic shipped `.dds` sprite textures were decoded from
    /// `Textures/particles.dat` and `Textures/WS_Broken.dds` (`11` when all shipped assets load).
    #[must_use]
    pub const fn shipped_sprite_textures_loaded(&self) -> usize {
        self.shipped_sprite_textures_loaded
    }

    /// Returns `(skid_segment_count, active_particle_count)` for diagnostics and verification.
    #[must_use]
    pub fn effect_counts(&self) -> (usize, usize) {
        self.effects_renderer.counts()
    }

    /// Sets or clears the 2D GPU rally HUD overlay drawn on top of subsequent frames.
    pub fn set_hud(&mut self, hud: Option<HudState>) {
        self.hud_state = hud;
    }

    /// Sets or clears the interactive native GPU Stage & Car Launcher menu overlay.
    pub fn set_menu(&mut self, menu: Option<MenuOverlayState>) {
        self.menu_state = menu;
    }

    /// Sets or clears the full-screen async loading progress overlay.
    pub fn set_loading(&mut self, loading: Option<LoadingOverlayState>) {
        self.loading_state = loading;
    }

    /// Uploads an isolated preview car onto the Launcher/Garage 3D studio turntable without
    /// modifying any loaded stage geometry, textures, or dynamic vehicle matrices.
    pub fn set_turntable_car(
        &mut self,
        key: TurntableCarKey,
        scene: &SceneData,
        bounds: (glam::Vec3, glam::Vec3),
    ) {
        self.turntable_renderer.set_car(
            &self.device,
            &self.queue,
            self.supports_bc,
            key,
            scene,
            bounds,
        );
    }

    /// Releases the turntable preview car's GPU buffers and offscreen RTT targets immediately
    /// (called on menu close or stage launch for `0` driving VRAM / GPU overhead).
    pub fn clear_turntable_car(&mut self) {
        self.turntable_renderer.clear_car();
    }

    /// Updates live 3D turntable orbit yaw/pitch/zoom, headlights, and Garage camber/ride stance.
    pub fn set_turntable_pose(&mut self, pose: TurntablePose) {
        self.turntable_renderer.set_pose(pose);
    }

    /// Returns the `(sgc_path, tyre)` key currently loaded on the turntable, if any.
    #[must_use]
    pub fn turntable_car_key(&self) -> Option<&TurntableCarKey> {
        self.turntable_renderer.car_key()
    }

    /// Returns `true` if a preview car is currently uploaded to the isolated turntable renderer.
    #[must_use]
    pub const fn has_turntable_car(&self) -> bool {
        self.turntable_renderer.has_car()
    }

    /// Updates dynamic vehicle body and 4-wheel (`[LF, RF, LB, RB]`) transforms for the next frame.
    ///
    /// - `body_mat`: car-to-world transform in LH Y-up render space (`det = +1`)
    /// - `wheel_steer`: road-wheel steer angle in radians (positive turns left)
    /// - `wheel_spin`: accumulated wheel rotation in radians (positive rolls forward)
    /// - `wheel_jounce`: suspension vertical offset from static ride height in meters (positive moves wheel up)
    pub fn set_vehicle_pose(
        &mut self,
        body_mat: glam::Mat4,
        wheel_steer: [f32; 4],
        wheel_spin: [f32; 4],
        wheel_jounce: [f32; 4],
    ) {
        self.models[0] = glam::Mat4::IDENTITY;
        self.models[1] = body_mat;
        for i in 0..4 {
            let pivot = self.car_wheel_pivots[i];
            let local_wheel = glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i])
                * glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_x(-wheel_spin[i])
                * glam::Mat4::from_translation(-pivot);
            self.models[2 + i] = body_mat * local_wheel;
        }
        self.refresh_steering_and_panel_models();
    }

    /// Updates cockpit/exterior steering wheel rotation (`±270°` per `Misc/LM_Driver.ini.sample`).
    /// Positive `steer_wheel_angle_rad` turns the top of the wheel left (`+X` in `.sgc` LH space).
    pub fn set_steering_wheel_angle(&mut self, steer_wheel_angle_rad: f32) {
        self.steer_wheel_angle_rad = if steer_wheel_angle_rad.is_finite() {
            steer_wheel_angle_rad.clamp(-std::f32::consts::TAU, std::f32::consts::TAU)
        } else {
            0.0
        };
        self.refresh_steering_and_panel_models();
    }

    /// Updates animated left/right windshield wiper sweep angle (`0.0..=1.38 rad`, `RBR!0x005f4840`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005f4840, rbr_sse_non4gb:0x005f4a30
    pub fn set_wiper_angle(&mut self, angle_rad: f32) {
        self.wiper_angle_rad = if angle_rad.is_finite() {
            angle_rad.clamp(0.0, 1.65)
        } else {
            0.0
        };
        self.refresh_steering_and_panel_models();
    }

    /// Applies a `Maps/TrackSettings*.ini` weather, fog, wet-surface specular, and precipitation
    /// preset live (`HedgeHog3D.dll!0x100526f0`, `RBR!0x005e2850`).
    ///
    /// Provenance: hedgehog3d_dll:0x100526f0, hedgehog3d_dll:0x10067930, rbr_sse_non4gb:0x005e2850
    pub fn set_weather_preset(&mut self, preset: &TrackWeatherPreset) {
        let prev_night = self.atmosphere.night_dusk_factor;
        let mut atmo = Atmosphere::from_weather_preset(preset);
        atmo.night_dusk_factor = prev_night;
        self.atmosphere = atmo;
        self.effects_renderer
            .set_precipitation(preset.kind.is_snow(), atmo.precipitation_intensity);
    }

    /// Advances falling 3D rain streaks or swirling snowflakes (`RBR!0x005e2850`).
    pub fn update_precipitation(&mut self, dt: f32, vehicle_vel_render: glam::Vec3) {
        self.effects_renderer
            .step_precipitation(dt, vehicle_vel_render);
    }

    /// Returns whether left/right animated `.sgc` windshield wiper nodes were bound on the active car.
    #[must_use]
    pub fn has_wipers(&self) -> bool {
        self.car_wiper_left_node.is_some() || self.car_wiper_right_node.is_some()
    }

    /// Returns the number of active falling precipitation billboards submitted on the last frame.
    #[must_use]
    pub fn active_precip_count(&self) -> usize {
        self.effects_renderer.active_precip_count()
    }

    /// Updates active brake, reverse, and headlight illumination states (`HedgeHog3D.dll!0x10068e30`).
    pub fn set_vehicle_lights(&mut self, lights: VehicleLightState) {
        self.car_lights = lights;
    }

    /// Sets dusk/night atmospheric darkness (`0.0` daylight .. `0.7` twilight .. `1.0` full night).
    pub fn set_night_dusk(&mut self, factor: f32) {
        self.atmosphere.night_dusk_factor = if factor.is_finite() {
            factor.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }

    /// Returns the active dusk/night atmospheric darkness factor (`0.0..=1.0`).
    #[must_use]
    pub const fn night_dusk(&self) -> f32 {
        self.atmosphere.night_dusk_factor
    }

    /// Sets left and right headlamp damage attenuation (`0.0` intact .. `1.0` smashed).
    pub fn set_headlight_damage(&mut self, left_dmg: f32, right_dmg: f32) {
        let l = if left_dmg.is_finite() {
            left_dmg.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let r = if right_dmg.is_finite() {
            right_dmg.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.headlight_damage = [l, r];
    }

    /// Updates the live localized UI chrome labels rendered by the 2D HUD / Launcher overlay.
    pub fn set_ui_locale(&mut self, labels: UiLocaleLabels) {
        self.hud_renderer.set_ui_locale(labels);
    }

    /// Current GPU quad buffer capacity of the 2D HUD / menu overlay renderer.
    #[must_use]
    pub const fn hud_quad_capacity(&self) -> usize {
        self.hud_renderer.quad_capacity()
    }

    /// Number of 2D HUD / menu quads emitted on the most recent rendered frame.
    #[must_use]
    pub const fn last_hud_quad_count(&self) -> usize {
        self.hud_renderer.last_quad_count()
    }

    /// Number of additive car/start-clock light flare quads emitted on the most recent frame.
    #[must_use]
    pub const fn last_flare_quad_count(&self) -> u32 {
        self.live_world_renderer.active_flare_quads()
    }

    /// Returns whether a car light-switch draw (`e_light_*_lit`, brake, reverse) should be visible,
    /// extinguishing `_lit` headlight meshes when the front bumper is detached or that side's
    /// headlamp is smashed (`damage >= 0.99`).
    fn is_light_switch_visible(&self, d: &GpuDraw) -> bool {
        let Some((kind, pred_on)) = d.light_switch else {
            return true;
        };
        let active = if kind == CarLightKind::Headlight {
            let front_bumper_detached =
                self.detached_panels[SgcDetachablePanelKind::FrontBumper.index()].detached;
            let side_smashed = if d.transform_slot != 0 && d.bounds_center.x > 0.08 {
                self.headlight_damage[0] >= 0.99
            } else if d.transform_slot != 0 && d.bounds_center.x < -0.08 {
                self.headlight_damage[1] >= 0.99
            } else {
                self.headlight_damage[0] >= 0.99 && self.headlight_damage[1] >= 0.99
            };
            self.car_lights.headlights && !front_bumper_detached && !side_smashed
        } else {
            self.car_lights.is_kind_on(kind)
        };
        active == pred_on
    }

    /// Computes world-space left & right dynamic car headlight spotlight uniforms
    /// (`RBR!0x00469210`, `HedgeHog3D.dll!0x10016fd0`).
    fn compute_headlight_uniforms(&self) -> HeadlightUniforms {
        let night = self.atmosphere.night_dusk_factor.clamp(0.0, 1.0);
        let front_bumper_detached =
            self.detached_panels[SgcDetachablePanelKind::FrontBumper.index()].detached;
        let base_on = self.car_lights.headlights && !front_bumper_detached;
        let body_mat = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };

        // Resolve left & right headlamp bulb anchors from `<car>.ini` `[Point_light_lf]`/`[Point_light_rf]`
        // (`RBR!0x00469210`), falling back cleanly to RBR's binary defaults `(±0.55, 0.62, -1.95)`.
        let mut left_local = glam::Vec3::new(0.55, 0.62, -1.95);
        let mut right_local = glam::Vec3::new(-0.55, 0.62, -1.95);
        let mut beam_rgb = [1.0f32, 0.96, 0.86];
        let mut found_rgb = false;
        let mut found_l = false;
        let mut found_r = false;
        for f in &self.car_light_flares {
            if f.kind != CarLightKind::Headlight {
                continue;
            }
            let max_rgb = f.color_rgb[0].max(f.color_rgb[1]).max(f.color_rgb[2]);
            if !found_rgb && max_rgb >= 0.05 {
                beam_rgb = [
                    f.color_rgb[0].clamp(0.5, 1.0),
                    f.color_rgb[1].clamp(0.5, 1.0),
                    f.color_rgb[2].clamp(0.5, 1.0),
                ];
                found_rgb = true;
            }
            let part = f.car_part.to_ascii_lowercase();
            let p = glam::Vec3::from(f.pos);
            if !found_l && (part.contains("_lf") || (!part.contains("_rf") && p.x >= 0.0)) {
                left_local = p;
                found_l = true;
            } else if !found_r && (part.contains("_rf") || (!part.contains("_lf") && p.x < 0.0)) {
                right_local = p;
                found_r = true;
            }
        }

        // Aim beams slightly downward onto the road ahead (~4.5 deg pitch) with gentle left/right spread.
        let aim_l_world = body_mat
            .transform_vector3(glam::Vec3::new(0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::Z);
        let aim_r_world = body_mat
            .transform_vector3(glam::Vec3::new(-0.04, -0.08, -1.0))
            .normalize_or(glam::Vec3::Z);
        let pos_l_world = body_mat.transform_point3(left_local);
        let pos_r_world = body_mat.transform_point3(right_local);

        // Boost perceived beam punch cleanly in dusk/night/fog/rain while keeping daylight realistic.
        let env_boost = 1.0 + night * 1.15 + self.atmosphere.overcast_factor * 0.25;
        let int_l = if base_on {
            ((1.0 - self.headlight_damage[0]) * env_boost).max(0.0)
        } else {
            0.0
        };
        let int_r = if base_on {
            ((1.0 - self.headlight_damage[1]) * env_boost).max(0.0)
        } else {
            0.0
        };
        let range = 95.0f32;
        let outer_cos = 26.0f32.to_radians().cos();
        let inner_cos = 11.0f32.to_radians().cos();

        HeadlightUniforms {
            pos_l: [pos_l_world.x, pos_l_world.y, pos_l_world.z, int_l],
            dir_l: [aim_l_world.x, aim_l_world.y, aim_l_world.z, range],
            pos_r: [pos_r_world.x, pos_r_world.y, pos_r_world.z, int_r],
            dir_r: [aim_r_world.x, aim_r_world.y, aim_r_world.z, range],
            color: [beam_rgb[0], beam_rgb[1], beam_rgb[2], outer_cos],
            params: [inner_cos, night, self.atmosphere.wetness, 0.0],
        }
    }

    /// Updates the 7 detachable car body panel transforms (`RBR!0x0046b160`, `0x0051fd00`).
    /// Attached panels move with the car body; detached panels render their actual `.sgc` panel
    /// geometry at their live 6-DOF tumbling rigid-body pose!
    pub fn set_detached_panels(&mut self, panels: [DetachedPanelPose; 7]) {
        self.detached_panels = panels;
        self.refresh_steering_and_panel_models();
    }

    fn refresh_steering_and_panel_models(&mut self) {
        let body_mat = self.models[1];
        if let Some(node_m) = self.car_steering_node_matrix {
            // In LH `.sgc` space (+X left, +Y up, -Z forward), rotating around +Z by `-angle`
            // moves the top of the steering wheel (+Y) toward +X (left).
            self.models[STEERING_WHEEL_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(-self.steer_wheel_angle_rad);
        } else {
            self.models[STEERING_WHEEL_SLOT as usize] = body_mat;
        }
        for pi in 0..7 {
            let slot = DETACHABLE_PANEL_SLOT_BASE as usize + pi;
            let state = self.detached_panels[pi];
            if state.detached {
                self.models[slot] = match state.world_matrix {
                    Some(prop_world) => {
                        prop_world * glam::Mat4::from_translation(-self.car_panel_pivots[pi])
                    }
                    None => glam::Mat4::ZERO,
                };
            } else {
                self.models[slot] = body_mat;
            }
        }
        if let Some((node_m, sign)) = self.car_wiper_left_node {
            self.models[WIPER_LEFT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[WIPER_LEFT_SLOT as usize] = body_mat;
        }
        if let Some((node_m, sign)) = self.car_wiper_right_node {
            self.models[WIPER_RIGHT_SLOT as usize] =
                body_mat * node_m * glam::Mat4::from_rotation_z(sign * self.wiper_angle_rad);
        } else {
            self.models[WIPER_RIGHT_SLOT as usize] = body_mat;
        }
    }

    /// Forces the next [`Self::update_car_deformation`] call to re-evaluate and re-upload GPU
    /// mesh vertices even if the restored `VehicleDamageState::deform_revision` matches the
    /// previously uploaded revision (e.g. after branching from a checkpoint into a different dent).
    pub fn invalidate_car_deformation(&mut self) {
        self.applied_deform_revision = None;
    }

    /// Re-evaluates live `.sgc` car body vertex deformation (`HedgeHog3D.dll!0x10003b80`) whenever
    /// `revision` changes and streams updated vertices directly into the GPU vertex buffer.
    ///
    /// Returns the maximum vertex displacement applied (in meters), or `0.0` if unchanged.
    ///
    /// Provenance: hedgehog3d_dll:0x10003b80, hedgehog3d_dll:0x1000acf0
    pub fn update_car_deformation(&mut self, zone_damage: &[f32; 64], revision: u32) -> f32 {
        if self.applied_deform_revision == Some(revision) || self.deformable_car_meshes.is_empty() {
            return 0.0;
        }
        self.applied_deform_revision = Some(revision);

        let mut max_disp = 0.0f32;
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        let mut local_scratch: Vec<[f32; 3]> = Vec::new();
        let mut gpu_scratch: Vec<GpuVertex> = Vec::new();

        for mesh in &self.deformable_car_meshes {
            let n = mesh.base_vertices.len().min(mesh.local_base_positions.len());
            if n == 0 {
                continue;
            }
            local_scratch.resize(n, [0.0; 3]);
            let disp = mesh
                .deform
                .evaluate(&mesh.local_base_positions[..n], zone_damage, &mut local_scratch);
            max_disp = max_disp.max(disp);

            gpu_scratch.clear();
            gpu_scratch.reserve(n);
            for ((&base_v, &local_p), &base_local_p) in mesh
                .base_vertices
                .iter()
                .zip(local_scratch.iter())
                .zip(mesh.local_base_positions.iter())
                .take(n)
            {
                let mut v = base_v;
                let lp = glam::Vec3::from(local_p);
                let base_lp = glam::Vec3::from(base_local_p);
                let delta = (lp - base_lp).length();
                v.position = mesh.mesh_mat.transform_point3(lp).to_array();
                if delta > 0.002 {
                    // Subtle crease darkening proportional to local metal crumple (`<= 28%`).
                    let shade = (1.0 - (delta * 2.2).min(0.28)).clamp(0.72, 1.0);
                    v.color = [shade, shade, shade, v.color[3]];
                }
                gpu_scratch.push(v);
            }

            let byte_offset = u64::from(mesh.vertex_start) * vstride;
            self.queue.write_buffer(
                &self.vertex_buffer,
                byte_offset,
                bytemuck::cast_slice(&gpu_scratch),
            );
        }
        max_disp
    }

    /// Uploads live 6-DOF tumbling non-car breakable prop boxes (knocked fence posts & props).
    pub fn update_dynamic_props(&mut self, items: &[DynamicPropRenderItem]) {
        self.live_world_renderer
            .update_dynamic_props(&self.queue, items);
    }

    /// Sets the live 3D stage-start digital countdown clock state (`HedgeHog3D.dll!0x100706c0`,
    /// `0x10070b20`, `Textures/start_clock_digits.dds`).
    pub fn set_start_clock_state(&mut self, state: StartClockDisplayState) {
        self.start_clock_state = state;
    }

    /// Controls whether the interior driver mesh (`CrewRole::Driver`) is hidden to prevent
    /// camera clipping in driver-eye `Cockpit` view (`HedgeHog3D.dll!0x10007620`).
    pub fn set_hide_driver_in_cockpit(&mut self, hide: bool) {
        self.hide_driver_in_cockpit = hide;
    }

    /// Enables or disables the offscreen rearview mirror RTT pass and top-center virtual interior
    /// mirror overlay.
    pub fn set_rearview_mirror(&mut self, enabled: bool, show_virtual_overlay: bool) {
        self.mirror_enabled = enabled;
        self.virtual_mirror_visible = show_virtual_overlay;
    }

    /// Updates live steering, gearshift, and handbrake inputs for `Misc/LM_Driver.ini` interior
    /// driver animation (`LocoMotion.dll!0x1001ea00`).
    pub fn set_driver_anim_input(&mut self, input: DriverAnimInput) {
        self.driver_anim = input;
    }

    /// Returns whether the loaded stage contains a 3D `START_CLOCK` prop (`HedgeHog3D.dll!0x100706c0`).
    #[must_use]
    pub const fn has_start_clock(&self) -> bool {
        self.start_clock_matrix.is_some()
    }

    /// Returns whether `Textures/start_clock_digits.dds` was loaded from shipped game assets.
    #[must_use]
    pub const fn start_clock_shipped_dds_loaded(&self) -> bool {
        self.live_world_renderer.start_clock_shipped_dds_loaded()
    }

    /// Returns the number of loaded interior crew characters (`Driver` + `CoDriver`).
    #[must_use]
    pub fn crew_character_count(&self) -> usize {
        self.animated_characters
            .iter()
            .filter(|c| {
                matches!(
                    c.behavior,
                    CharacterBehaviorKind::InteriorDriver | CharacterBehaviorKind::InteriorCoDriver
                )
            })
            .count()
    }

    /// Returns how many reactive trackside spectators/marshals/wildlife have triggered from car proximity.
    #[must_use]
    pub fn triggered_character_count(&self) -> usize {
        self.animated_characters
            .iter()
            .filter(|c| c.triggered_elapsed_s.is_some())
            .count()
    }

    /// Evaluates `.sga`-driven linear-blend skinning (`HedgeHog3D.dll!0x1007f4c0`) for interior
    /// driver/co-driver crew (`Misc/LM_Driver.ini`, `LocoMotion.dll!0x1001ea00`) and nearby
    /// trackside marshals, photographers, and wildlife hazards (`HedgeHog3D.dll!0x10059230`),
    /// streaming updated vertex poses directly into VRAM.
    ///
    /// Provenance: hedgehog3d_dll:0x10005890, hedgehog3d_dll:0x1007f4c0, locomotion_dll:0x10018130, locomotion_dll:0x1001ea00
    pub fn update_animated_characters(&mut self, elapsed_s: f32) {
        if self.animated_characters.is_empty() {
            return;
        }
        let vstride = std::mem::size_of::<GpuVertex>() as u64;
        let mut gpu_scratch: Vec<GpuVertex> = Vec::new();
        let body_mat = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        let car_pos = body_mat.w_axis.truncate();
        let lm = &self.lm_driver_config;
        let drv = self.driver_anim;

        for (char_idx, ch) in self.animated_characters.iter_mut().enumerate() {
            // Distance-cull CPU skinning for distant world-static trackside characters (`> 125m`)
            // so 40+ authored stage characters stay fast at 60+ fps.
            if ch.transform_slot == 0 {
                let ch_pos = ch.world_matrix.w_axis.truncate();
                let dist = ch_pos.distance(car_pos);
                if ch.trigger_radius_m > 0.0
                    && ch.triggered_elapsed_s.is_none()
                    && dist <= ch.trigger_radius_m
                {
                    ch.triggered_elapsed_s = Some(elapsed_s);
                }
                if dist > 125.0 {
                    continue;
                }
            }

            let (active_anim, sample_time, looping) = match ch.behavior {
                CharacterBehaviorKind::InteriorDriver => {
                    // Map `LM_Driver.ini` frames (`30 fps`) directly onto `SGA/richard.sga`:
                    // handbrake pull -> frames 30..40; gearshift pulse -> frames 15..25;
                    // normal steering -> frame 5 modulated smoothly by steering angle.
                    let t = if drv.handbrake_01 > 0.12 {
                        let a = ((drv.handbrake_01 - 0.12) / 0.88).clamp(0.0, 1.0);
                        (lm.frame_handbrake_start
                            + (lm.frame_handbrake_pulled - lm.frame_handbrake_start) * a)
                            / 30.0
                    } else if drv.gear_shift_timer_s > 0.0 {
                        let dur = (lm.len_steer_to_gear + lm.len_gear_to_pushed).max(0.2);
                        let phase = (1.0 - (drv.gear_shift_timer_s / dur).clamp(0.0, 1.0)) * 2.0;
                        let tri = if phase <= 1.0 { phase } else { 2.0 - phase };
                        (lm.frame_gear_start
                            + (lm.frame_gear_pushed - lm.frame_gear_start) * tri.clamp(0.0, 1.0))
                            / 30.0
                    } else {
                        let max_rad = lm.max_steeringwheel_deg.max(20.0).to_radians();
                        let norm_steer = (drv.steer_wheel_angle_rad / max_rad).clamp(-1.0, 1.0);
                        // In `SGA/richard.sga` (verified per-frame): frame 0 (`0.0s`) = full left
                        // lock (`steer > 0`), frame 5 (`Normal = 0.167s`) = straight ahead, frame 10
                        // (`0.333s`) = full right lock (`steer < 0`).
                        let center_t = lm.frame_normal / 30.0;
                        (center_t - norm_steer * center_t).clamp(0.0, center_t * 2.0)
                    };
                    (ch.animation.as_ref(), t, false)
                }
                CharacterBehaviorKind::InteriorCoDriver => {
                    (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                }
                CharacterBehaviorKind::TracksideReactive | CharacterBehaviorKind::WildlifeHazard => {
                    if let (Some(trig_t), Some(act)) = (ch.triggered_elapsed_s, ch.action_animation.as_ref()) {
                        let dt_trig = (elapsed_s - trig_t).max(0.0);
                        (Some(act), dt_trig, false)
                    } else {
                        (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                    }
                }
                CharacterBehaviorKind::StartMarshal => {
                    if self.start_clock_state.active {
                        let dur = ch.animation.as_ref().map_or(0.0, |a| a.duration().max(0.0));
                        if self.start_clock_state.green_light {
                            (ch.animation.as_ref(), dur, false)
                        } else {
                            let rem_s = self.start_clock_state.minutes as f32 * 60.0
                                + self.start_clock_state.seconds as f32
                                + self.start_clock_state.centiseconds as f32 * 0.01;
                            let frac = (1.0 - rem_s.clamp(0.0, 5.0) / 5.0).clamp(0.0, 1.0);
                            (ch.animation.as_ref(), frac * dur, false)
                        }
                    } else {
                        (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                    }
                }
                CharacterBehaviorKind::StaticLoop => {
                    (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true)
                }
            };

            let posed_meshes =
                ch.character
                    .evaluate_pose(active_anim, sample_time, looping, ch.unit_scale);
            let world_det = ch.world_matrix.determinant();
            let normal_mat = if world_det.is_finite() && world_det.abs() > 1e-8 {
                glam::Mat3::from_mat4(ch.world_matrix).inverse().transpose()
            } else {
                glam::Mat3::IDENTITY
            };
            let flip_winding = world_det.is_finite() && world_det < 0.0;
            let mut char_min = glam::Vec3::splat(f32::INFINITY);
            let mut char_max = glam::Vec3::splat(f32::NEG_INFINITY);

            for (mesh_idx, vstart, base_verts) in &ch.mesh_slices {
                let Some(posed) = posed_meshes.get(*mesh_idx) else {
                    continue;
                };
                let n = posed.positions.len().min(base_verts.len());
                if n == 0 {
                    continue;
                }
                gpu_scratch.clear();
                gpu_scratch.reserve(n);
                for ((&base_v, &pos), &norm) in base_verts
                    .iter()
                    .zip(posed.positions.iter())
                    .zip(posed.normals.iter())
                    .take(n)
                {
                    let mut v = base_v;
                    let wp = ch.world_matrix.transform_point3(glam::Vec3::from(pos));
                    if wp.is_finite() {
                        char_min = char_min.min(wp);
                        char_max = char_max.max(wp);
                    }
                    let mut wn = normal_mat.mul_vec3(glam::Vec3::from(norm));
                    if flip_winding {
                        wn = -wn;
                    }
                    v.position = wp.to_array();
                    v.normal = wn.normalize_or(glam::Vec3::Y).to_array();
                    gpu_scratch.push(v);
                }
                let byte_offset = u64::from(*vstart) * vstride;
                self.queue.write_buffer(
                    &self.vertex_buffer,
                    byte_offset,
                    bytemuck::cast_slice(&gpu_scratch),
                );
            }

            // Keep world-space culling AABB synchronized with live root motion (birds flying
            // up to 147 m, bolting deer 14 m, dodging marshals 6-8 m).
            if ch.transform_slot == 0 && char_min.is_finite() && char_max.is_finite() {
                let pad = glam::Vec3::splat(0.45);
                let bmin = char_min - pad;
                let bmax = char_max + pad;
                let bctr = (bmin + bmax) * 0.5;
                for d in &mut self.draws {
                    if d.animated_char_idx == Some(char_idx) {
                        d.bounds_min = bmin;
                        d.bounds_max = bmax;
                        d.bounds_center = bctr;
                    }
                }
            }
        }
    }

    /// Returns `(deformable_car_meshes, animated_characters, active_dynamic_props, active_light_flares)`
    /// for telemetry and verification tests.
    #[must_use]
    pub fn live_world_stats(&self) -> (usize, usize, usize, usize) {
        (
            self.deformable_car_meshes.len(),
            self.animated_characters.len(),
            self.live_world_renderer.active_prop_count(),
            self.live_world_renderer.active_flare_count(),
        )
    }

    /// Updates or hides the translucent ghost car transforms (slots `6..=10`).
    pub fn set_ghost_pose(
        &mut self,
        visible: bool,
        body_mat: glam::Mat4,
        wheel_steer: [f32; 4],
        wheel_spin: [f32; 4],
        wheel_jounce: [f32; 4],
    ) {
        if !visible {
            for m in &mut self.models[6..11] {
                *m = glam::Mat4::ZERO;
            }
            return;
        }
        self.models[6] = body_mat;
        for i in 0..4 {
            let pivot = self.ghost_wheel_pivots[i];
            let local_wheel = glam::Mat4::from_translation(pivot + glam::Vec3::Y * wheel_jounce[i])
                * glam::Mat4::from_rotation_y(-wheel_steer[i])
                * glam::Mat4::from_rotation_x(-wheel_spin[i])
                * glam::Mat4::from_translation(-pivot);
            self.models[7 + i] = body_mat * local_wheel;
        }
    }

    #[must_use]
    pub fn device(&self) -> &wgpu::Device {
        &self.device
    }

    #[must_use]
    pub fn queue(&self) -> &wgpu::Queue {
        &self.queue
    }

    #[must_use]
    pub fn supports_bc(&self) -> bool {
        self.supports_bc
    }

    #[must_use]
    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    /// Renders one frame into `target_view` of dimensions `width × height`.
    pub fn render_to_view(
        &mut self,
        target_view: &wgpu::TextureView,
        width: u32,
        height: u32,
        camera: &Camera,
    ) {
        // Fast path during full-screen async loading: clear directly to dark slate and render the
        // SDF loading progress card without burning shadow-map, 4× MSAA 3D, or bloom GPU passes.
        if let Some(loading) = self.loading_state.as_ref() {
            let mut encoder = self
                .device
                .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                    label: Some("rbr_loading_encoder"),
                });
            {
                let _clear = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_loading_clear"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: target_view,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color {
                                r: 0.006,
                                g: 0.010,
                                b: 0.018,
                                a: 1.0,
                            }),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
            }
            self.hud_renderer.render(
                &self.device,
                &self.queue,
                &mut encoder,
                target_view,
                (width, height),
                None,
                None,
                Some(loading),
            );
            self.last_frame_stats = FrameRenderStats::default();
            self.queue.submit(std::iter::once(encoder.finish()));
            return;
        }

        self.postprocess.ensure_targets(&self.device, width, height);
        let aspect = width as f32 / height.max(1) as f32;
        let vp = camera.view_projection(aspect);
        let inv_vp = vp.inverse();

        let atmo = self.atmosphere;
        let sun_dir = atmo
            .sun_to_dir
            .normalize_or(glam::Vec3::new(0.55, 0.72, -0.42).normalize());
        // Ensure sun has reasonable elevation so shadows project cleanly onto roads & terrain.
        let shadow_sun_dir = if sun_dir.y < 0.25 {
            glam::Vec3::new(sun_dir.x, 0.45, sun_dir.z).normalize_or(glam::Vec3::Y)
        } else {
            sun_dir
        };

        // Build 3 world-anchored, texel-snapped directional CSM shadow cascades:
        //   Cascade 0: crisp near window (20 m half-extent, ~2 cm/texel) centered on the car/camera
        //   Cascade 1: mid-range window (80 m half-extent) covering trackside trees & road ahead
        //   Cascade 2: far canopy/hills window (240 m half-extent) extending shadows to ~395 m
        let car_pos = self.models[1].w_axis.truncate();
        let has_car = self.models[1].w_axis.w > 0.5
            && (self.models[1] != glam::Mat4::IDENTITY || car_pos.length_squared() > 1e-4);
        let cam_fwd = camera.forward();
        let cam_fwd_flat = glam::Vec3::new(cam_fwd.x, 0.0, cam_fwd.z).normalize_or(glam::Vec3::Z);
        let base_focus = if has_car && car_pos.distance(camera.eye) < 110.0 {
            car_pos
        } else {
            camera.eye
        };
        let mut cascade_vps = [glam::Mat4::IDENTITY; SHADOW_CASCADE_COUNT];
        for c in 0..SHADOW_CASCADE_COUNT {
            let fwd_off = if c == 0 && !(has_car && car_pos.distance(camera.eye) < 110.0) {
                10.0
            } else {
                SHADOW_CASCADE_FWD_OFFSETS[c]
            };
            let focus = base_focus + cam_fwd_flat * fwd_off;
            let (depth_back, depth_front) = SHADOW_CASCADE_DEPTH_SPANS[c];
            cascade_vps[c] = compute_shadow_view_proj(
                focus,
                shadow_sun_dir,
                SHADOW_CASCADE_HALF_EXTENTS[c],
                depth_back,
                depth_front,
            );
            let cascade_u = ShadowCascadeUniform {
                light_view_proj: cascade_vps[c].to_cols_array_2d(),
                meta: [c as u32, 0, 0, 0],
            };
            self.queue.write_buffer(
                &self.shadow_cascade_buffers[c],
                0,
                bytemuck::bytes_of(&cascade_u),
            );
        }

        let overlay_active = self.menu_state.is_some() || self.loading_state.is_some();
        let pacenote_editor_active = self
            .hud_state
            .as_ref()
            .is_some_and(|h| h.pacenote_editor.is_some());
        let hud_allows_virtual_mirror = self
            .hud_state
            .as_ref()
            .is_none_or(|h| h.hud_config.show_virtual_mirror);
        let virtual_mirror_drawn = self.virtual_mirror_visible
            && hud_allows_virtual_mirror
            && !overlay_active
            && !pacenote_editor_active;
        let render_mirror_rtt = self.mirror_enabled
            && (virtual_mirror_drawn || self.has_3d_mirror_mesh)
            && (self.car_is_dynamic || self.car_static_body_matrix != glam::Mat4::IDENTITY);
        let hl = self.compute_headlight_uniforms();
        let frame_u = FrameUniform {
            view_proj: vp.to_cols_array_2d(),
            inv_view_proj: inv_vp.to_cols_array_2d(),
            cascade_view_proj: cascade_vps.map(|m| m.to_cols_array_2d()),
            cascade_splits: [
                SHADOW_CASCADE_HALF_EXTENTS[0],
                SHADOW_CASCADE_HALF_EXTENTS[1],
                SHADOW_CASCADE_HALF_EXTENTS[2],
                SHADOW_CASCADE_COUNT as f32,
            ],
            eye_pos: camera.eye.extend(1.0).to_array(),
            sun_dir: sun_dir.extend(0.0).to_array(),
            ambient_color: [
                atmo.ambient_color[0] * atmo.car_ambient_scale,
                atmo.ambient_color[1] * atmo.car_ambient_scale,
                atmo.ambient_color[2] * atmo.car_ambient_scale,
                1.0,
            ],
            diffuse_color: [
                atmo.diffuse_color[0] * atmo.car_diffuse_scale,
                atmo.diffuse_color[1] * atmo.car_diffuse_scale,
                atmo.diffuse_color[2] * atmo.car_diffuse_scale,
                1.0,
            ],
            fog_color: [
                atmo.fog_color[0],
                atmo.fog_color[1],
                atmo.fog_color[2],
                atmo.fog_start,
            ],
            fog_params: [
                atmo.fog_end,
                atmo.fog_density,
                atmo.overcast_factor,
                atmo.sun_intensity,
            ],
            sky_zenith: [atmo.sky_zenith[0], atmo.sky_zenith[1], atmo.sky_zenith[2], 1.0],
            sky_horizon: [
                atmo.sky_horizon[0],
                atmo.sky_horizon[1],
                atmo.sky_horizon[2],
                1.0,
            ],
            shadow_params: [
                if self.shadows_enabled { 1.0 } else { 0.0 },
                1.0 / SHADOW_MAP_SIZE as f32,
                atmo.car_shadow_alpha,
                0.042,
            ],
            weather_params: [
                atmo.wetness,
                atmo.specular_alpha,
                atmo.specular_glossiness,
                atmo.terrain_reflectance,
            ],
            headlight_pos_l: hl.pos_l,
            headlight_dir_l: hl.dir_l,
            headlight_pos_r: hl.pos_r,
            headlight_dir_r: hl.dir_r,
            headlight_color: hl.color,
            headlight_params: [
                hl.params[0],
                hl.params[1],
                hl.params[2],
                if render_mirror_rtt { 1.0 } else { 0.0 },
            ],
            models: self.models.map(|m| m.to_cols_array_2d()),
        };
        self.queue
            .write_buffer(&self.frame_buffer, 0, bytemuck::bytes_of(&frame_u));
        self.effects_renderer.upload(&self.queue, camera);
        let detached_flags = self.detached_panels.map(|p| p.detached);
        let flare_body = if self.car_is_dynamic {
            self.models[1]
        } else {
            self.car_static_body_matrix
        };
        self.live_world_renderer.update_start_clock(
            &self.queue,
            self.start_clock_matrix,
            self.start_clock_state,
        );
        self.live_world_renderer.update_light_flares(
            &self.queue,
            camera,
            flare_body,
            &self.car_light_flares,
            self.car_lights,
            detached_flags,
            self.headlight_damage,
            atmo.wetness,
            self.start_clock_matrix,
            self.start_clock_state,
        );

        let mut stats = FrameRenderStats {
            total_draws: self.draws.iter().filter(|d| d.index_count > 0).count(),
            ..FrameRenderStats::default()
        };
        let main_frustum = FrustumPlanes::from_reversed_z_view_proj(vp);

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("rbr_frame_encoder"),
            });

        // 0. Real-time 3-cascade directional sunlight shadow map depth passes (`2048×2048 × 3`).
        if self.shadows_enabled {
            for (c, &cascade_vp) in cascade_vps.iter().enumerate() {
                let cascade_frustum = FrustumPlanes::from_standard_ortho_view_proj(cascade_vp);
                let mut spass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_shadow_csm_pass"),
                    color_attachments: &[],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &self.shadow_cascade_views[c],
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                spass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
                spass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
                let mut cur_cutout: Option<bool> = None;
                let mut cur_tex_set: Option<usize> = None;
                for d in &self.draws {
                    // Skip empty, sky, transparent, ghost slots (6..=10), inactive light switches,
                    // or evicted detached panel slots whose matrix was zeroed.
                    if d.index_count == 0
                        || d.layer == RenderLayer::Sky
                        || d.layer == RenderLayer::Transparent
                        || d.lod == LodClass::Far
                        || (6..=10).contains(&d.transform_slot)
                    {
                        continue;
                    }
                    if let Some(want_green) = d.start_clock_lamp
                        && (!self.start_clock_state.active
                            || self.start_clock_state.green_light != want_green)
                    {
                        continue;
                    }
                    if let Some(pid) = d.source_prop_id
                        && self.knocked_props.contains(&pid)
                    {
                        continue;
                    }
                    if !self.is_light_switch_visible(d) {
                        continue;
                    }
                    if d.transform_slot >= DETACHABLE_PANEL_SLOT_BASE
                        && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                    {
                        continue;
                    }
                    if d.transform_slot == 0 && self.culling_enabled {
                        // In far cascade 2, skip tiny short-range shrub cutouts that cannot cast
                        // perceptible shadows at 23 cm/texel resolution.
                        if c == 2
                            && d.alpha_cutout
                            && d.max_draw_dist > 0.0
                            && d.max_draw_dist <= 225.0
                        {
                            stats.shadow_draws_culled += 1;
                            continue;
                        }
                        if !cascade_frustum.intersects_aabb(d.bounds_min, d.bounds_max) {
                            stats.shadow_draws_culled += 1;
                            continue;
                        }
                    }
                    let use_cutout = d.alpha_cutout;
                    if cur_cutout != Some(use_cutout) {
                        let pipe = if use_cutout {
                            &self.shadow_cutout_pipeline
                        } else {
                            &self.shadow_opaque_pipeline
                        };
                        spass.set_pipeline(pipe);
                        spass.set_bind_group(0, &self.shadow_cascade_bind_groups[c], &[]);
                        cur_cutout = Some(use_cutout);
                    }
                    if cur_tex_set != Some(d.tex_set_idx) {
                        spass.set_bind_group(1, &self.tex_set_bind_groups[d.tex_set_idx], &[]);
                        cur_tex_set = Some(d.tex_set_idx);
                    }
                    spass.set_bind_group(2, &self.draw_uniform_bind_group, &[d.uniform_offset]);
                    spass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.shadow_cascade_draws[c] += 1;
                }
            }
        }

        // 0b. Offscreen Rearview Mirror RTT pass (`384 × 112`) feeding both 3D interior mirror
        // glass (`i_mirror_intglass`) and the top-center virtual interior mirror overlay.
        if render_mirror_rtt {
            let mirror_cam = compute_rearview_camera(flare_body, self.car_interior_mirror_pos);
            let mirror_aspect = MIRROR_RTT_WIDTH as f32 / MIRROR_RTT_HEIGHT as f32;
            let mirror_vp = mirror_cam.view_projection(mirror_aspect);
            let mirror_frustum = FrustumPlanes::from_reversed_z_view_proj(mirror_vp);
            let mut mirror_u = frame_u;
            mirror_u.view_proj = mirror_vp.to_cols_array_2d();
            mirror_u.inv_view_proj = mirror_vp.inverse().to_cols_array_2d();
            mirror_u.eye_pos = mirror_cam.eye.extend(1.0).to_array();
            self.queue.write_buffer(
                &self.mirror_renderer.frame_buffer,
                0,
                bytemuck::bytes_of(&mirror_u),
            );

            let (m_sky_pipe, m_opaque_pipe, m_cutout_pipe) = match self.mirror_pipelines_1x.as_ref()
            {
                Some((sky, opq, cut)) => (sky, opq, cut),
                None => (&self.sky_pipeline, &self.opaque_pipeline, &self.cutout_pipeline),
            };
            let mut mpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("rbr_rearview_mirror_rtt_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.mirror_renderer.color_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.mirror_renderer.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(DEPTH_CLEAR),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            mpass.set_pipeline(m_sky_pipe);
            mpass.set_bind_group(0, &self.mirror_renderer.frame_bind_group, &[]);
            mpass.draw(0..3, 0..1);

            mpass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
            mpass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
            let mut m_layer: Option<RenderLayer> = None;
            let mut m_tex: Option<usize> = None;
            for d in &self.draws {
                // Skip player's own cabin/wheels/crew/mirror (both dynamic & static) and coarse
                // `LodClass::Far` (>550 m) terrain so the 420 m-capped rear lens stays clean.
                if d.index_count == 0
                    || d.layer == RenderLayer::Transparent
                    || d.lod == LodClass::Far
                    || d.crew_role.is_some()
                    || d.is_rearview_mirror
                    || d.is_player_car
                    || (1..=5).contains(&d.transform_slot)
                    || d.transform_slot >= STEERING_WHEEL_SLOT
                {
                    continue;
                }
                if let Some(want_green) = d.start_clock_lamp
                    && (!self.start_clock_state.active
                        || self.start_clock_state.green_light != want_green)
                {
                    continue;
                }
                if let Some(pid) = d.source_prop_id
                    && self.knocked_props.contains(&pid)
                {
                    continue;
                }
                if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                    if self.culling_enabled
                        && !mirror_frustum.intersects_aabb(d.bounds_min, d.bounds_max)
                    {
                        continue;
                    }
                    let dist_sq = aabb_distance_sq(mirror_cam.eye, d.bounds_min, d.bounds_max);
                    if dist_sq > 420.0 * 420.0 {
                        continue;
                    }
                    if self.culling_enabled
                        && d.max_draw_dist > 0.0
                        && dist_sq > d.max_draw_dist * d.max_draw_dist
                    {
                        continue;
                    }
                }
                if m_layer != Some(d.layer) {
                    let pipe = match d.layer {
                        RenderLayer::Sky | RenderLayer::Opaque => m_opaque_pipe,
                        RenderLayer::Cutout => m_cutout_pipe,
                        RenderLayer::Transparent => unreachable!(),
                    };
                    mpass.set_pipeline(pipe);
                    mpass.set_bind_group(0, &self.mirror_renderer.frame_bind_group, &[]);
                    m_layer = Some(d.layer);
                }
                if m_tex != Some(d.tex_set_idx) {
                    mpass.set_bind_group(1, &self.tex_set_bind_groups[d.tex_set_idx], &[]);
                    m_tex = Some(d.tex_set_idx);
                }
                mpass.set_bind_group(2, &self.draw_uniform_bind_group, &[d.uniform_offset]);
                mpass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
            }
        }

        {
            let (hdr_view, hdr_resolve, hdr_store, depth_view) =
                self.postprocess.main_pass_attachments();
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("rbr_main_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: hdr_view,
                    resolve_target: hdr_resolve,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: hdr_store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(DEPTH_CLEAR),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });

            // 1. Procedural sky gradient background
            pass.set_pipeline(&self.sky_pipeline);
            pass.set_bind_group(0, &self.frame_bind_group, &[]);
            pass.draw(0..3, 0..1);

            // 2. Scene geometry passes (Sky -> Opaque -> Cutout -> Transparent)
            pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
            pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

            let mut cur_layer: Option<RenderLayer> = None;
            let mut cur_tex_set: Option<usize> = None;
            let mut transparent_draws: Vec<(usize, f32)> = Vec::new();

            for (draw_idx, d) in self.draws.iter().enumerate() {
                if d.index_count == 0 {
                    continue;
                }
                if let Some(want_green) = d.start_clock_lamp
                    && (!self.start_clock_state.active
                        || self.start_clock_state.green_light != want_green)
                {
                    continue;
                }
                if let Some(pid) = d.source_prop_id
                    && self.knocked_props.contains(&pid)
                {
                    continue;
                }
                if self.hide_driver_in_cockpit && d.crew_role == Some(CrewRole::Driver) {
                    continue;
                }
                if !self.is_light_switch_visible(d) {
                    continue;
                }
                if d.transform_slot != 0
                    && self.models[d.transform_slot as usize] == glam::Mat4::ZERO
                {
                    continue;
                }
                if d.transform_slot == 0 && d.layer != RenderLayer::Sky {
                    if self.culling_enabled
                        && !main_frustum.intersects_aabb(d.bounds_min, d.bounds_max)
                    {
                        stats.main_draws_culled_frustum += 1;
                        continue;
                    }
                    let dist_sq = aabb_distance_sq(camera.eye, d.bounds_min, d.bounds_max);
                    if self.culling_enabled
                        && d.max_draw_dist > 0.0
                        && dist_sq > d.max_draw_dist * d.max_draw_dist
                    {
                        stats.main_draws_culled_lod += 1;
                        continue;
                    }
                    if d.lod != LodClass::Always {
                        // Use closest-point distance for `Near` so large chunks never pop early,
                        // and center distance for classic `Far` horizon meshes.
                        let dist = if d.lod == LodClass::Near {
                            dist_sq.sqrt()
                        } else {
                            d.bounds_center.distance(camera.eye)
                        };
                        if !d.lod.visible_at(dist) {
                            stats.main_draws_culled_lod += 1;
                            continue;
                        }
                    }
                }
                // Defer `RenderLayer::Transparent` draws until after opaque dynamic props / start
                // clock / skidmarks, then submit them strictly back-to-front by camera distance.
                if d.layer == RenderLayer::Transparent {
                    let world_c = if d.transform_slot == 0 {
                        d.bounds_center
                    } else {
                        self.models[d.transform_slot as usize].transform_point3(d.bounds_center)
                    };
                    let d2 = (world_c - camera.eye).length_squared();
                    transparent_draws.push((draw_idx, if d2.is_finite() { d2 } else { 0.0 }));
                    continue;
                }
                if cur_layer != Some(d.layer) {
                    let pipe = match d.layer {
                        RenderLayer::Sky | RenderLayer::Opaque => &self.opaque_pipeline,
                        RenderLayer::Cutout => &self.cutout_pipeline,
                        RenderLayer::Transparent => unreachable!(),
                    };
                    pass.set_pipeline(pipe);
                    pass.set_bind_group(0, &self.frame_bind_group, &[]);
                    cur_layer = Some(d.layer);
                }
                if d.is_rearview_mirror && render_mirror_rtt {
                    pass.set_bind_group(1, &self.mirror_renderer.tex_set_bg, &[]);
                    cur_tex_set = None;
                } else if cur_tex_set != Some(d.tex_set_idx) {
                    pass.set_bind_group(1, &self.tex_set_bind_groups[d.tex_set_idx], &[]);
                    cur_tex_set = Some(d.tex_set_idx);
                }
                pass.set_bind_group(2, &self.draw_uniform_bind_group, &[d.uniform_offset]);
                pass.draw_indexed(
                    d.first_index..d.first_index + d.index_count,
                    d.vertex_offset,
                    0..1,
                );
                stats.main_draws_submitted += 1;
                stats.main_tris_submitted += u64::from(d.index_count / 3);
            }

            // 2a-2c. Flush opaque/cutout START_CLOCK, dynamic tumbling props, and road skidmarks
            // BEFORE RenderLayer::Transparent so foreground car glass & ghost car blend over them.
            self.live_world_renderer.draw_start_clock(
                &mut pass,
                &self.cutout_pipeline,
                &self.frame_bind_group,
            );
            self.live_world_renderer.draw_dynamic_props(
                &mut pass,
                &self.opaque_pipeline,
                &self.frame_bind_group,
                &self.tex_set_bind_groups[self.white_tex_set_idx],
            );
            self.effects_renderer
                .draw_skidmarks(&mut pass, &self.shadow_frame_bind_group);

            // 2d. Back-to-front sorted `RenderLayer::Transparent` draws (car windows, ghost, decals).
            if !transparent_draws.is_empty() {
                transparent_draws.sort_by(|a, b| b.1.total_cmp(&a.1));
                pass.set_pipeline(&self.transparent_pipeline);
                pass.set_bind_group(0, &self.frame_bind_group, &[]);
                pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
                pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
                let mut t_tex_set: Option<usize> = None;
                for (draw_idx, _) in transparent_draws {
                    let d = &self.draws[draw_idx];
                    if d.is_rearview_mirror && render_mirror_rtt {
                        pass.set_bind_group(1, &self.mirror_renderer.tex_set_bg, &[]);
                        t_tex_set = None;
                    } else if t_tex_set != Some(d.tex_set_idx) {
                        pass.set_bind_group(1, &self.tex_set_bind_groups[d.tex_set_idx], &[]);
                        t_tex_set = Some(d.tex_set_idx);
                    }
                    pass.set_bind_group(2, &self.draw_uniform_bind_group, &[d.uniform_offset]);
                    pass.draw_indexed(
                        d.first_index..d.first_index + d.index_count,
                        d.vertex_offset,
                        0..1,
                    );
                    stats.main_draws_submitted += 1;
                    stats.main_tris_submitted += u64::from(d.index_count / 3);
                }
            }

            // 3. Translucent wheel-spray particles, 3D precipitation, and additive car light flares.
            self.effects_renderer
                .draw_particles(&mut pass, &self.shadow_frame_bind_group);
            self.effects_renderer
                .draw_precipitation(&mut pass, &self.shadow_frame_bind_group);
            self.live_world_renderer
                .draw_light_flares(&mut pass, &self.shadow_frame_bind_group);
        }

        // 3b. Multipass dual-filter bloom + GT-Filmic tone mapping into final LDR `target_view`.
        self.postprocess.execute_bloom_and_tonemap(
            &self.queue,
            &mut encoder,
            target_view,
            self.bloom_enabled,
            atmo.night_dusk_factor,
        );

        // 4. 2D interior windscreen raindrop accumulation, wiper trails, and cracked glass
        // (`WS_Broken.dds`); suppressed while the full-screen launcher menu or loading screen is active.
        if !overlay_active {
            self.windscreen_renderer
                .render(&self.queue, &mut encoder, target_view, width, height);
        }

        // 4b. Top-center virtual interior rearview mirror bezel when active in interior cameras.
        if render_mirror_rtt && virtual_mirror_drawn {
            let hud_scale = self
                .hud_state
                .as_ref()
                .map_or(1.0, |h| h.hud_config.sanitized_scale());
            self.mirror_renderer.render_overlay(
                &self.queue,
                &mut encoder,
                target_view,
                width,
                height,
                hud_scale,
            );
        }

        let turntable_overlay = if self.loading_state.is_none()
            && self.turntable_renderer.has_car()
            && let Some(menu) = self.menu_state.as_ref()
            && let Some(cp) = menu.car_preview.as_ref()
            && cp.has_model
            && let Some(rects) = car_turntable_rects((width, height), menu)
        {
            if self.turntable_renderer.render_offscreen(
                &self.device,
                &self.queue,
                &mut encoder,
                rects.viewport,
            ) {
                Some((rects.viewport, cp.hovered))
            } else {
                None
            }
        } else {
            None
        };

        if self.hud_state.is_some() || self.menu_state.is_some() || self.loading_state.is_some() {
            self.hud_renderer.render(
                &self.device,
                &self.queue,
                &mut encoder,
                target_view,
                (width, height),
                self.hud_state.as_ref(),
                self.menu_state.as_ref(),
                self.loading_state.as_ref(),
            );
        } else {
            self.hud_renderer.clear_last_quad_count();
        }

        if let Some((viewport_rect, hovered)) = turntable_overlay {
            self.turntable_renderer.render_overlay(
                &self.queue,
                &mut encoder,
                target_view,
                (width, height),
                viewport_rect,
                hovered,
            );
        }

        self.last_frame_stats = stats;
        self.queue.submit(std::iter::once(encoder.finish()));
    }

    /// Renders a frame headlessly into an offscreen texture and returns tightly-packed `RGBA8` bytes.
    pub fn render_to_rgba8(&mut self, width: u32, height: u32, camera: &Camera) -> Result<Vec<u8>> {
        let max_dim = self.device.limits().max_texture_dimension_2d.max(1);
        if width == 0 || height == 0 || width > max_dim || height > max_dim {
            return Err(RenderError::Gpu(format!(
                "invalid offscreen render dimensions {width}x{height} (must be in 1..={max_dim})"
            )));
        }
        let unpadded_bpr = width
            .checked_mul(4)
            .ok_or_else(|| RenderError::Gpu(format!("render width overflow: {width}")))?;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let padded_bpr = unpadded_bpr
            .checked_add(align - 1)
            .map(|v| (v / align) * align)
            .ok_or_else(|| RenderError::Gpu(format!("padded row stride overflow: {width}")))?;
        let readback_size = u64::from(padded_bpr)
            .checked_mul(u64::from(height))
            .ok_or_else(|| RenderError::Gpu(format!("readback buffer size overflow: {width}x{height}")))?;

        let color_tex = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen_color"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.color_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let color_view = color_tex.create_view(&wgpu::TextureViewDescriptor::default());
        self.render_to_view(&color_view, width, height, camera);

        let readback_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("offscreen_readback"),
            size: readback_size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("readback_encoder"),
            });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &color_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback_buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bpr),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(std::iter::once(encoder.finish()));

        let slice = readback_buf.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        self.device.poll(wgpu::Maintain::Wait);
        rx.recv()
            .map_err(|e| RenderError::Gpu(format!("readback channel error: {e}")))?
            .map_err(|e| RenderError::Gpu(format!("buffer map failed: {e}")))?;

        let mapped = slice.get_mapped_range();
        let mut rgba = Vec::with_capacity((width * height * 4) as usize);
        let is_bgra = matches!(
            self.color_format,
            wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
        );
        for row in 0..height as usize {
            let start = row * padded_bpr as usize;
            let row_bytes = &mapped[start..start + unpadded_bpr as usize];
            if is_bgra {
                for px in row_bytes.as_chunks::<4>().0 {
                    rgba.extend_from_slice(&[px[2], px[1], px[0], px[3]]);
                }
            } else {
                rgba.extend_from_slice(row_bytes);
            }
        }
        drop(mapped);
        readback_buf.unmap();
        Ok(rgba)
    }
}

/// Builds a world-anchored, texel-snapped directional sunlight orthographic view-projection matrix
/// in LH Y-up space centered near `focus` with half-extent `half_ext` (meters).
///
/// Using a fixed world-origin light view matrix ensures snapping `focus` in light space locks
/// shadow texels to a world-space grid, eliminating shadow-edge shimmering while driving.
fn compute_shadow_view_proj(
    focus: glam::Vec3,
    sun_to_dir: glam::Vec3,
    half_ext: f32,
    depth_back: f32,
    depth_front: f32,
) -> glam::Mat4 {
    let sun_dir = sun_to_dir.normalize_or(glam::Vec3::Y);
    let up = if sun_dir.y.abs() > 0.96 {
        glam::Vec3::Z
    } else {
        glam::Vec3::Y
    };
    let view = glam::Mat4::look_to_lh(glam::Vec3::ZERO, -sun_dir, up);
    let focus_ls = view.transform_point3(focus);
    let texel_world = (2.0 * half_ext) / SHADOW_MAP_SIZE as f32;
    let snapped_x = (focus_ls.x / texel_world).floor() * texel_world;
    let snapped_y = (focus_ls.y / texel_world).floor() * texel_world;
    let z_near = focus_ls.z - depth_back;
    let z_far = focus_ls.z + depth_front;
    let proj = glam::Mat4::orthographic_lh(
        snapped_x - half_ext,
        snapped_x + half_ext,
        snapped_y - half_ext,
        snapped_y + half_ext,
        z_near,
        z_far,
    );
    proj * view
}

/// Requests a `wgpu::Device` enabling `TEXTURE_COMPRESSION_BC` whenever the adapter supports it.
pub fn request_device(adapter: &wgpu::Adapter) -> Result<(wgpu::Device, wgpu::Queue, bool)> {
    let supports_bc = adapter
        .features()
        .contains(wgpu::Features::TEXTURE_COMPRESSION_BC);
    let required_features = if supports_bc {
        wgpu::Features::TEXTURE_COMPRESSION_BC
    } else {
        wgpu::Features::empty()
    };

    let (device, queue) = pollster::block_on(adapter.request_device(
        &wgpu::DeviceDescriptor {
            label: Some("rbr_device"),
            required_features,
            required_limits: wgpu::Limits::default(),
            memory_hints: wgpu::MemoryHints::Performance,
        },
        None,
    ))
    .map_err(|e| RenderError::Gpu(format!("request_device failed: {e}")))?;
    Ok((device, queue, supports_bc))
}

pub(crate) fn upload_texture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    asset: &TextureAsset,
    supports_bc: bool,
) -> wgpu::TextureView {
    match asset {
        TextureAsset::Rgba8 {
            name,
            width,
            height,
            data,
        } => upload_rgba8(device, queue, name, *width, *height, data),
        TextureAsset::Dds { name, image } => upload_dds(device, queue, name, image, supports_bc),
    }
}

fn upload_dds(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    image: &DdsImage,
    supports_bc: bool,
) -> wgpu::TextureView {
    let max_dim = device.limits().max_texture_dimension_2d.max(1);
    let base_mip_idx = image
        .mips
        .iter()
        .position(|m| m.width > 0 && m.height > 0 && m.width <= max_dim && m.height <= max_dim)
        .unwrap_or(0);
    let Some(base_mip) = image
        .mips
        .get(base_mip_idx)
        .filter(|m| m.width > 0 && m.height > 0)
    else {
        return upload_rgba8(device, queue, name, 1, 1, &[255, 0, 255, 255]);
    };

    let can_hw_bc = supports_bc
        && image.format.is_block_compressed()
        && base_mip.width > 0
        && base_mip.height > 0
        && base_mip.width <= max_dim
        && base_mip.height <= max_dim
        && base_mip.width.is_multiple_of(4)
        && base_mip.height.is_multiple_of(4);

    if can_hw_bc {
        let wgpu_fmt = match image.format {
            DdsFormat::Bc1 => wgpu::TextureFormat::Bc1RgbaUnormSrgb,
            DdsFormat::Bc2 => wgpu::TextureFormat::Bc2RgbaUnormSrgb,
            DdsFormat::Bc3 => wgpu::TextureFormat::Bc3RgbaUnormSrgb,
            _ => unreachable!(),
        };
        // Only upload mip levels whose physical size matches standard halving from `base_mip`.
        let mut valid_mips = Vec::new();
        let mut ew = base_mip.width;
        let mut eh = base_mip.height;
        for m in &image.mips[base_mip_idx..] {
            if m.width != ew || m.height != eh {
                break;
            }
            valid_mips.push(m);
            if ew == 1 && eh == 1 {
                break;
            }
            ew = (ew / 2).max(1);
            eh = (eh / 2).max(1);
        }
        let mip_count = valid_mips.len().max(1) as u32;
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(name),
            size: wgpu::Extent3d {
                width: base_mip.width,
                height: base_mip.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: mip_count,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu_fmt,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });

        for (level, mip) in valid_mips.iter().enumerate() {
            // wgpu requires block-aligned physical copy extents for BC textures (multiples of 4).
            let copy_w = mip.width.div_ceil(4) * 4;
            let copy_h = mip.height.div_ceil(4) * 4;
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &tex,
                    mip_level: level as u32,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &mip.data,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(image.format.bytes_per_row(mip.width)),
                    rows_per_image: Some(mip.height.div_ceil(4)),
                },
                wgpu::Extent3d {
                    width: copy_w,
                    height: copy_h,
                    depth_or_array_layers: 1,
                },
            );
        }
        return tex.create_view(&wgpu::TextureViewDescriptor::default());
    }

    // Fallback: CPU-decode the largest fitting mip level to RGBA8UnormSrgb (downscaling in
    // `upload_rgba8` if even mip 0 exceeds `max_texture_dimension_2d`).
    if let Ok(rgba) = image.decode_rgba8(base_mip_idx) {
        return upload_rgba8(device, queue, name, base_mip.width, base_mip.height, &rgba);
    }
    upload_rgba8(device, queue, name, 1, 1, &[255, 0, 255, 255])
}

fn downsample_rgba8_box(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut dst = vec![0u8; (nw as usize) * (nh as usize) * 4];
    for y in 0..nh as usize {
        let sy0 = (y * 2).min(h as usize - 1);
        let sy1 = (sy0 + 1).min(h as usize - 1);
        for x in 0..nw as usize {
            let sx0 = (x * 2).min(w as usize - 1);
            let sx1 = (sx0 + 1).min(w as usize - 1);
            let i00 = (sy0 * w as usize + sx0) * 4;
            let i10 = (sy0 * w as usize + sx1) * 4;
            let i01 = (sy1 * w as usize + sx0) * 4;
            let i11 = (sy1 * w as usize + sx1) * 4;
            let o = (y * nw as usize + x) * 4;
            for c in 0..4 {
                let sum = u32::from(src[i00 + c])
                    + u32::from(src[i10 + c])
                    + u32::from(src[i01 + c])
                    + u32::from(src[i11 + c]);
                dst[o + c] = (sum / 4) as u8;
            }
        }
    }
    (nw, nh, dst)
}

fn upload_rgba8(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    name: &str,
    width: u32,
    height: u32,
    rgba: &[u8],
) -> wgpu::TextureView {
    let max_dim = device.limits().max_texture_dimension_2d.max(1);
    let mut w = width.max(1);
    let mut h = height.max(1);
    let expected = (w as usize)
        .checked_mul(h as usize)
        .and_then(|px| px.checked_mul(4));
    if expected != Some(rgba.len()) {
        return upload_rgba8(device, queue, name, 1, 1, &[255, 0, 255, 255]);
    }
    let mut owned: Option<Vec<u8>> = None;
    while w > max_dim || h > max_dim {
        let src: &[u8] = owned.as_deref().unwrap_or(rgba);
        let (nw, nh, dst) = downsample_rgba8_box(src, w, h);
        w = nw;
        h = nh;
        owned = Some(dst);
    }
    let mip_level_count = w.max(h).ilog2() + 1;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(name),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });

    let mut cur_w = w;
    let mut cur_h = h;
    let mut mip_owned: Option<Vec<u8>> = owned;
    for level in 0..mip_level_count {
        let bytes: &[u8] = mip_owned.as_deref().unwrap_or(rgba);
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cur_w * 4),
                rows_per_image: Some(cur_h),
            },
            wgpu::Extent3d {
                width: cur_w,
                height: cur_h,
                depth_or_array_layers: 1,
            },
        );
        if level + 1 < mip_level_count {
            let (nw, nh, next_bytes) = downsample_rgba8_box(bytes, cur_w, cur_h);
            cur_w = nw;
            cur_h = nh;
            mip_owned = Some(next_bytes);
        }
    }
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csm_texel_snapping_eliminates_subtexel_shadow_swim() {
        let sun_dir = glam::Vec3::new(0.42, 0.78, -0.46).normalize();
        let world_pt = glam::Vec3::new(12.3, 1.5, -7.8);
        let half_ext = SHADOW_CASCADE_HALF_EXTENTS[0];
        let vp_a = compute_shadow_view_proj(glam::Vec3::new(10.0, 0.0, -5.0), sun_dir, half_ext, 180.0, 110.0);
        let vp_b = compute_shadow_view_proj(glam::Vec3::new(11.37, 0.25, -4.19), sun_dir, half_ext, 180.0, 110.0);

        let ndc_a = vp_a.project_point3(world_pt);
        let ndc_b = vp_b.project_point3(world_pt);
        assert!(ndc_a.z > 0.1 && ndc_a.z < 0.9, "depth in range: {}", ndc_a.z);
        assert!(ndc_b.z > 0.1 && ndc_b.z < 0.9, "depth in range: {}", ndc_b.z);

        // Convert NDC [-1..1] to shadow-map texel coordinates [0..2048]; the shift between frames
        // must be an EXACT integer number of texels (fractional part difference < 1e-3).
        let tex_a_x = (ndc_a.x * 0.5 + 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_b_x = (ndc_b.x * 0.5 + 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_a_y = (0.5 - ndc_a.y * 0.5) * SHADOW_MAP_SIZE as f32;
        let tex_b_y = (0.5 - ndc_b.y * 0.5) * SHADOW_MAP_SIZE as f32;
        let dx = (tex_b_x - tex_a_x) - (tex_b_x - tex_a_x).round();
        let dy = (tex_b_y - tex_a_y) - (tex_b_y - tex_a_y).round();
        assert!(dx.abs() < 1e-3, "non-integer texel drift dx={dx}");
        assert!(dy.abs() < 1e-3, "non-integer texel drift dy={dy}");
    }

    #[test]
    fn s5b_l13_downsample_rgba8_box_averages_2x2_and_handles_odd_dimensions() {
        // 4x4 checkerboard of white (255) and black (0) -> 2x2 uniform mid-gray (128).
        let mut src = vec![0u8; 4 * 4 * 4];
        for y in 0..4 {
            for x in 0..4 {
                let c = if (x + y) % 2 == 0 { 255u8 } else { 0u8 };
                let idx = (y * 4 + x) * 4;
                src[idx..idx + 4].copy_from_slice(&[c, c, c, 255]);
            }
        }
        let (w1, h1, m1) = downsample_rgba8_box(&src, 4, 4);
        assert_eq!((w1, h1), (2, 2));
        for px in m1.as_chunks::<4>().0 {
            assert!((127..=128).contains(&px[0]) && px[3] == 255);
        }
        let (w2, h2, m2) = downsample_rgba8_box(&m1, w1, h1);
        assert_eq!((w2, h2), (1, 1));
        assert!((127..=128).contains(&m2[0]));

        // Non-power-of-two 3x1 -> 1x1 without panic.
        let odd = vec![200u8, 100, 50, 255, 100, 200, 150, 255, 0, 0, 0, 255];
        let (wo, ho, mo) = downsample_rgba8_box(&odd, 3, 1);
        assert_eq!((wo, ho), (1, 1));
        assert_eq!(mo.len(), 4);
    }
}
