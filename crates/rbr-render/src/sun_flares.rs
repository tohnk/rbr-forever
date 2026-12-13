//! Retail screen-space sun lens-flare chain (`Misc/PCFlares.ini` + `Textures/flare/*.dds`),
//! same-frame `20×20` depth-buffer occlusion compute pass, and additive dazzle veil
//! (`HedgeHog3D.dll!0x100729c0..0x100744d5`).
//!
//! Provenance: hedgehog3d_dll:0x100729c0, hedgehog3d_dll:0x10073720, hedgehog3d_dll:0x100740e0

use std::fs;
use std::path::Path;

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::ini::PcFlaresConfig;

use crate::particle_atlas::resample_rgba8;

/// Uniform texel resolution for the 4-layer `Textures/flare/*.dds` array (`128×128 × 4`).
const FLARE_TEX_SIZE: u32 = 128;
const FLARE_TEX_LAYERS: u32 = 4;
/// Maximum screen-space flare quads (`16` configured flares + `1` fullscreen additive dazzle veil).
const MAX_SUN_QUADS: usize = 17;

/// Maximum concurrent views supported in a single frame (`1` single, `2` VR SBS, `3` Triples).
const MAX_SUN_VIEWS: usize = 3;

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct SunOccParams {
    sun_px: [f32; 2],
    vp_min: [u32; 2],
    vp_max: [u32; 2],
    target_vis_scale: f32,
    fade_step: f32,
    offscreen_fade: f32,
    in_front: u32,
    reset_slew: u32,
    encode_srgb: u32,
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct SunVisState {
    current_vis: f32,
    eff_alpha: f32,
    raw_vis: f32,
    encode_srgb: f32,
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct SunFlareVertex {
    ndc_pos: [f32; 2],
    uv: [f32; 2],
    color_rgb: [f32; 3],
    /// Per-quad alpha coefficient multiplied by GPU-computed `state.eff_alpha` in `vs_sun_flare`.
    alpha_scale: f32,
    /// Texture array layer (`0..3` for flare sprites, `-1.0` for fullscreen additive dazzle veil).
    layer: f32,
}

impl SunFlareVertex {
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x2,
            1 => Float32x2,
            2 => Float32x3,
            3 => Float32,
            4 => Float32,
        ],
    };
}

const SUN_OCC_SHADER_1X_WGSL: &str = r#"
struct SunOccParams {
    sun_px: vec2<f32>,
    vp_min: vec2<u32>,
    vp_max: vec2<u32>,
    target_vis_scale: f32,
    fade_step: f32,
    offscreen_fade: f32,
    in_front: u32,
    reset_slew: u32,
    encode_srgb: u32,
};

struct SunVisState {
    current_vis: f32,
    eff_alpha: f32,
    raw_vis: f32,
    encode_srgb: f32,
};

@group(0) @binding(0) var<uniform> params: SunOccParams;
@group(0) @binding(1) var<storage, read_write> state: SunVisState;
@group(1) @binding(0) var depth_tex: texture_depth_2d;

@compute @workgroup_size(1)
fn cs_sun_occ() {
    state.encode_srgb = select(0.0, 1.0, params.encode_srgb != 0u);
    if (params.in_front == 0u || params.offscreen_fade <= 0.0) {
        state.current_vis = 0.0;
        state.eff_alpha = 0.0;
        state.raw_vis = 0.0;
        return;
    }
    let cx = i32(round(params.sun_px.x));
    let cy = i32(round(params.sun_px.y));
    let min_x = i32(params.vp_min.x);
    let min_y = i32(params.vp_min.y);
    let max_x = i32(params.vp_max.x);
    let max_y = i32(params.vp_max.y);
    var passed: u32 = 0u;
    for (var dy: i32 = -10; dy < 10; dy = dy + 1) {
        for (var dx: i32 = -10; dx < 10; dx = dx + 1) {
            let px = cx + dx;
            let py = cy + dy;
            if (px >= min_x && px <= max_x && py >= min_y && py <= max_y) {
                let d = textureLoad(depth_tex, vec2<i32>(px, py), 0);
                // Reversed-Z sky/clouds/superbowl write no depth (`d == 0.0`).
                if (d <= 1e-6) {
                    passed = passed + 1u;
                }
            }
        }
    }
    let raw_vis = f32(passed) * 0.0025;
    let target_vis = clamp(params.target_vis_scale * raw_vis, 0.0, 1.0);
    var cur = state.current_vis;
    if (params.reset_slew != 0u || params.fade_step <= 0.0) {
        cur = target_vis;
    } else {
        let delta = target_vis - cur;
        if (abs(delta) <= params.fade_step) {
            cur = target_vis;
        } else {
            cur = cur + select(-params.fade_step, params.fade_step, delta > 0.0);
        }
    }
    state.current_vis = clamp(cur, 0.0, 1.0);
    state.eff_alpha = state.current_vis * params.offscreen_fade;
    state.raw_vis = raw_vis;
}
"#;

const SUN_OCC_SHADER_4X_WGSL: &str = r#"
struct SunOccParams {
    sun_px: vec2<f32>,
    vp_min: vec2<u32>,
    vp_max: vec2<u32>,
    target_vis_scale: f32,
    fade_step: f32,
    offscreen_fade: f32,
    in_front: u32,
    reset_slew: u32,
    encode_srgb: u32,
};

struct SunVisState {
    current_vis: f32,
    eff_alpha: f32,
    raw_vis: f32,
    encode_srgb: f32,
};

@group(0) @binding(0) var<uniform> params: SunOccParams;
@group(0) @binding(1) var<storage, read_write> state: SunVisState;
@group(1) @binding(0) var depth_tex: texture_depth_multisampled_2d;

@compute @workgroup_size(1)
fn cs_sun_occ() {
    state.encode_srgb = select(0.0, 1.0, params.encode_srgb != 0u);
    if (params.in_front == 0u || params.offscreen_fade <= 0.0) {
        state.current_vis = 0.0;
        state.eff_alpha = 0.0;
        state.raw_vis = 0.0;
        return;
    }
    let cx = i32(round(params.sun_px.x));
    let cy = i32(round(params.sun_px.y));
    let min_x = i32(params.vp_min.x);
    let min_y = i32(params.vp_min.y);
    let max_x = i32(params.vp_max.x);
    let max_y = i32(params.vp_max.y);
    var passed: u32 = 0u;
    for (var dy: i32 = -10; dy < 10; dy = dy + 1) {
        for (var dx: i32 = -10; dx < 10; dx = dx + 1) {
            let px = cx + dx;
            let py = cy + dy;
            if (px >= min_x && px <= max_x && py >= min_y && py <= max_y) {
                let d = textureLoad(depth_tex, vec2<i32>(px, py), 0);
                if (d <= 1e-6) {
                    passed = passed + 1u;
                }
            }
        }
    }
    let raw_vis = f32(passed) * 0.0025;
    let target_vis = clamp(params.target_vis_scale * raw_vis, 0.0, 1.0);
    var cur = state.current_vis;
    if (params.reset_slew != 0u || params.fade_step <= 0.0) {
        cur = target_vis;
    } else {
        let delta = target_vis - cur;
        if (abs(delta) <= params.fade_step) {
            cur = target_vis;
        } else {
            cur = cur + select(-params.fade_step, params.fade_step, delta > 0.0);
        }
    }
    state.current_vis = clamp(cur, 0.0, 1.0);
    state.eff_alpha = state.current_vis * params.offscreen_fade;
    state.raw_vis = raw_vis;
}
"#;

const SUN_FLARE_RENDER_WGSL: &str = r#"
struct SunVisState {
    current_vis: f32,
    eff_alpha: f32,
    raw_vis: f32,
    encode_srgb: f32,
};

@group(0) @binding(0) var<storage, read> state: SunVisState;
@group(0) @binding(1) var flare_tex: texture_2d_array<f32>;
@group(0) @binding(2) var flare_sampler: sampler;

struct VsIn {
    @location(0) ndc_pos: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color_rgb: vec3<f32>,
    @location(3) alpha_scale: f32,
    @location(4) layer: f32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color_rgb: vec3<f32>,
    @location(2) alpha: f32,
    @location(3) layer: f32,
};

@vertex
fn vs_sun_flare(in: VsIn) -> VsOut {
    var out: VsOut;
    let eff = state.eff_alpha;
    if (eff <= 0.001) {
        // Collapse offscreen so occluded / overcast / behind-camera frames burn 0 fragments.
        out.clip_pos = vec4<f32>(0.0, 0.0, 2.0, 1.0);
        out.uv = in.uv;
        out.color_rgb = vec3<f32>(0.0);
        out.alpha = 0.0;
        out.layer = in.layer;
        return out;
    }
    out.clip_pos = vec4<f32>(in.ndc_pos, 0.0, 1.0);
    out.uv = in.uv;
    out.color_rgb = in.color_rgb;
    out.alpha = clamp(in.alpha_scale * eff, 0.0, 1.0);
    out.layer = in.layer;
    return out;
}

fn sf_linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

fn sf_finish_rgb(rgb_in: vec3<f32>) -> vec3<f32> {
    let rgb = clamp(rgb_in, vec3<f32>(0.0), vec3<f32>(1.0));
    if (state.encode_srgb > 0.5) {
        return vec3<f32>(
            sf_linear_to_srgb_1d(rgb.r),
            sf_linear_to_srgb_1d(rgb.g),
            sf_linear_to_srgb_1d(rgb.b),
        );
    }
    return rgb;
}

@fragment
fn fs_sun_flare(in: VsOut) -> @location(0) vec4<f32> {
    if (in.layer < -0.5) {
        // Retail `SetGammaRamp` dazzle veil (`HedgeHog3D.dll!0x10073bb0`) in linear additive target.
        return vec4<f32>(sf_finish_rgb(in.color_rgb), in.alpha);
    }
    let layer_idx = i32(clamp(floor(in.layer + 0.5), 0.0, 3.0));
    let s = textureSampleLevel(flare_tex, flare_sampler, in.uv, layer_idx, 0.0);
    return vec4<f32>(sf_finish_rgb(s.rgb * in.color_rgb), in.alpha);
}
"#;

struct SunViewSlot {
    occ_params_buf: wgpu::Buffer,
    occ_params_bg: wgpu::BindGroup,
    state_buf: wgpu::Buffer,
    render_bg: wgpu::BindGroup,
    vb: wgpu::Buffer,
    needs_slew_reset: bool,
}

/// Screen-space sun lens-flare chain & depth-occlusion pass (`HedgeHog3D.dll!0x100729c0`).
pub(crate) struct SunFlareRenderer {
    config: PcFlaresConfig,
    occ_pipeline: wgpu::ComputePipeline,
    occ_depth_bgl: wgpu::BindGroupLayout,
    cached_depth_bg: Option<wgpu::BindGroup>,

    render_pipeline: wgpu::RenderPipeline,
    flare_tex: wgpu::Texture,
    slots: [SunViewSlot; MAX_SUN_VIEWS],
    ib: wgpu::Buffer,
    verts_cpu: Vec<SunFlareVertex>,

    shipped_dds_loaded: usize,
    encode_srgb: bool,
}

impl SunFlareRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        color_format: wgpu::TextureFormat,
        msaa_samples: u32,
        game_root: Option<&Path>,
    ) -> Self {
        let config = game_root
            .map(PcFlaresConfig::load_from_game_root)
            .unwrap_or_default();
        let (layers, shipped_dds_loaded) = load_flare_tex_layers(game_root);

        let flare_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("sun_flare_2d_array"),
            size: wgpu::Extent3d {
                width: FLARE_TEX_SIZE,
                height: FLARE_TEX_SIZE,
                depth_or_array_layers: FLARE_TEX_LAYERS,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        upload_flare_layers(queue, &flare_tex, &layers);
        let flare_view = flare_tex.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            ..Default::default()
        });
        let flare_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("sun_flare_mirror_sampler"),
            address_mode_u: wgpu::AddressMode::MirrorRepeat,
            address_mode_v: wgpu::AddressMode::MirrorRepeat,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let occ_params_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sun_occ_params_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let occ_depth_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sun_occ_depth_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: msaa_samples > 1,
                },
                count: None,
            }],
        });

        let occ_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sun_occ_compute_shader"),
            source: wgpu::ShaderSource::Wgsl(
                if msaa_samples > 1 {
                    SUN_OCC_SHADER_4X_WGSL
                } else {
                    SUN_OCC_SHADER_1X_WGSL
                }
                .into(),
            ),
        });
        let occ_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sun_occ_compute_layout"),
            bind_group_layouts: &[Some(&occ_params_bgl), Some(&occ_depth_bgl)],
            immediate_size: 0,
        });
        let occ_pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("sun_occ_compute_pipeline"),
            layout: Some(&occ_layout),
            module: &occ_shader,
            entry_point: Some("cs_sun_occ"),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            cache: None,
        });

        let render_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sun_flare_render_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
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
            ],
        });

        let slots = std::array::from_fn(|_| {
            let occ_params_buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("sun_occ_params_buf"),
                size: std::mem::size_of::<SunOccParams>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let state_buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("sun_vis_state_buf"),
                size: std::mem::size_of::<SunVisState>() as u64,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            queue.write_buffer(&state_buf, 0, bytemuck::bytes_of(&SunVisState::zeroed()));
            let occ_params_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("sun_occ_params_bg"),
                layout: &occ_params_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: occ_params_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: state_buf.as_entire_binding(),
                    },
                ],
            });
            let render_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("sun_flare_render_bg"),
                layout: &render_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: state_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&flare_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&flare_sampler),
                    },
                ],
            });
            let vb = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("sun_flare_vb"),
                size: (MAX_SUN_QUADS * 4 * std::mem::size_of::<SunFlareVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            SunViewSlot {
                occ_params_buf,
                occ_params_bg,
                state_buf,
                render_bg,
                vb,
                needs_slew_reset: true,
            }
        });

        let render_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sun_flare_render_shader"),
            source: wgpu::ShaderSource::Wgsl(SUN_FLARE_RENDER_WGSL.into()),
        });
        let render_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sun_flare_render_layout"),
            bind_group_layouts: &[Some(&render_bgl)],
            immediate_size: 0,
        });
        let render_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sun_flare_render_pipeline"),
            layout: Some(&render_layout),
            vertex: wgpu::VertexState {
                module: &render_shader,
                entry_point: Some("vs_sun_flare"),
                buffers: &[Some(SunFlareVertex::LAYOUT)],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &render_shader,
                entry_point: Some("fs_sun_flare"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::SrcAlpha,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
                        alpha: wgpu::BlendComponent::OVER,
                    }),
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

        let mut inds = Vec::with_capacity(MAX_SUN_QUADS * 6);
        for q in 0..MAX_SUN_QUADS as u32 {
            let b = q * 4;
            inds.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("sun_flare_ib"),
            size: (inds.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        ib.slice(..)
            .get_mapped_range_mut()
            .expect("mapped sun flare IB")
            .copy_from_slice(bytemuck::cast_slice(&inds));
        ib.unmap();

        Self {
            config,
            occ_pipeline,
            occ_depth_bgl,
            cached_depth_bg: None,
            render_pipeline,
            flare_tex,
            slots,
            ib,
            verts_cpu: Vec::with_capacity(MAX_SUN_QUADS * 4),
            shipped_dds_loaded,
            encode_srgb: !color_format.has_srgb_suffix(),
        }
    }

    /// Rebinds the cached depth-buffer occlusion bind group whenever `FrameTargets` recreates
    /// `depth_view` (window resize / first frame), avoiding per-frame bind-group allocation.
    pub(crate) fn update_depth_view(
        &mut self,
        device: &wgpu::Device,
        depth_view: &wgpu::TextureView,
    ) {
        self.cached_depth_bg = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sun_occ_depth_bg"),
            layout: &self.occ_depth_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(depth_view),
            }],
        }));
    }

    /// Refreshes `Misc/PCFlares.ini` and `Textures/flare/*.dds` when `game_root` transitions
    /// without rebuilding any GPU pipelines.
    pub(crate) fn reload_assets(&mut self, queue: &wgpu::Queue, game_root: Option<&Path>) {
        self.config = game_root
            .map(PcFlaresConfig::load_from_game_root)
            .unwrap_or_default();
        let (layers, loaded) = load_flare_tex_layers(game_root);
        upload_flare_layers(queue, &self.flare_tex, &layers);
        self.shipped_dds_loaded = loaded;
        for slot in &mut self.slots {
            slot.needs_slew_reset = true;
        }
    }

    pub(crate) fn reset_for_scene(&mut self, queue: &wgpu::Queue) {
        for slot in &mut self.slots {
            queue.write_buffer(&slot.state_buf, 0, bytemuck::bytes_of(&SunVisState::zeroed()));
            slot.needs_slew_reset = true;
        }
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) fn all_slots_need_slew_reset(&self) -> bool {
        self.slots.iter().all(|s| s.needs_slew_reset)
    }

    #[must_use]
    pub(crate) const fn shipped_dds_loaded(&self) -> usize {
        self.shipped_dds_loaded
    }

    /// Dispatches the 1-workgroup `20×20` depth-buffer occlusion compute shader and renders
    /// the additive `Misc/PCFlares.ini` flare chain + fullscreen dazzle veil directly into
    /// `target_view` scoped to `viewport` (`[vx, vy, vw, vh]`) for view slot `slot_idx` (`0..3`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn render(
        &mut self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        slot_idx: usize,
        viewport: [u32; 4],
        camera_eye: Vec3,
        camera_fwd: Vec3,
        view_proj: Mat4,
        sun_to_dir: Vec3,
        car_shadow_alpha: f32,
        night_dusk: f32,
        dt_s: f32,
    ) {
        let Some(ref depth_bg) = self.cached_depth_bg else {
            return;
        };
        let [vx, vy, vw, vh] = viewport;
        if vw == 0 || vh == 0 || slot_idx >= MAX_SUN_VIEWS {
            return;
        }
        let w = vw as f32;
        let h = vh as f32;
        let sun = sun_to_dir.normalize_or(Vec3::Y);
        let in_front_dot = sun.dot(camera_fwd);
        let far_sun = camera_eye + sun * 5000.0;
        let clip = view_proj * far_sun.extend(1.0);
        let (ndc_x, ndc_y, offscreen_fade, in_front) = if in_front_dot > 0.01 && clip.w > 1e-4 {
            let nx = clip.x / clip.w;
            let ny = clip.y / clip.w;
            let fade = (1.0 - nx.abs().max(ny.abs())).clamp(0.0, 1.0);
            (nx, ny, fade, fade > 0.0)
        } else {
            (0.0, 0.0, 0.0, false)
        };

        let half_w = w * 0.5;
        let half_h = h * 0.5;
        let sun_px_local_x = (ndc_x + 1.0) * half_w;
        let sun_px_local_y = half_h - ndc_y * half_h;

        let night_atten = 1.0 - ((night_dusk.clamp(0.0, 1.0) - 0.15) / 0.55).clamp(0.0, 1.0);
        let target_vis_scale = (car_shadow_alpha.clamp(0.0, 1.0) * 2.0 * night_atten).clamp(0.0, 2.0);
        let fade_step = if dt_s.is_finite() && dt_s > 0.0 {
            (self.config.fade_speed * dt_s.min(0.25)).max(0.0)
        } else {
            0.0
        };
        let slot = &mut self.slots[slot_idx];
        let params = SunOccParams {
            sun_px: [vx as f32 + sun_px_local_x, vy as f32 + sun_px_local_y],
            vp_min: [vx, vy],
            vp_max: [vx + vw - 1, vy + vh - 1],
            target_vis_scale,
            fade_step,
            offscreen_fade,
            in_front: u32::from(in_front),
            reset_slew: u32::from(slot.needs_slew_reset),
            encode_srgb: u32::from(self.encode_srgb),
        };
        slot.needs_slew_reset = false;
        queue.write_buffer(&slot.occ_params_buf, 0, bytemuck::bytes_of(&params));

        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("rbr_sun_flare_occlusion_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(&self.occ_pipeline);
            cpass.set_bind_group(0, &slot.occ_params_bg, &[]);
            cpass.set_bind_group(1, depth_bg, &[]);
            cpass.dispatch_workgroups(1, 1, 1);
        }

        if !in_front || target_vis_scale <= 0.001 {
            return;
        }

        self.verts_cpu.clear();
        let axis_x = w - 2.0 * sun_px_local_x;
        let axis_y = h - 2.0 * sun_px_local_y;
        let res_scale = w / 1024.0;
        let size_edge_factor = 0.5 * (offscreen_fade + 0.2);

        for entry in self.config.flares.iter().take(MAX_SUN_QUADS - 1) {
            let cx = sun_px_local_x + entry.position * axis_x;
            let cy = sun_px_local_y + entry.position * axis_y;
            let half_sz = entry.size.max(1.0) * res_scale * size_edge_factor;
            let x0 = ((cx - half_sz) / half_w) - 1.0;
            let x1 = ((cx + half_sz) / half_w) - 1.0;
            let y0 = 1.0 - ((cy - half_sz) / half_h);
            let y1 = 1.0 - ((cy + half_sz) / half_h);
            let uv_max = if entry.mirror_texture { 2.0 } else { 1.0 };
            let alpha_scale = (f32::from(entry.alpha) / 256.0) * self.config.max_flare_alpha;
            let rgb = [
                (f32::from(entry.red) / 255.0).clamp(0.0, 1.0).powf(2.2),
                (f32::from(entry.green) / 255.0).clamp(0.0, 1.0).powf(2.2),
                (f32::from(entry.blue) / 255.0).clamp(0.0, 1.0).powf(2.2),
            ];
            let layer = flare_texture_layer(&entry.texture) as f32;
            for (ndc, uv) in [
                ([x0, y0], [0.0, 0.0]),
                ([x1, y0], [uv_max, 0.0]),
                ([x1, y1], [uv_max, uv_max]),
                ([x0, y1], [0.0, uv_max]),
            ] {
                self.verts_cpu.push(SunFlareVertex {
                    ndc_pos: ndc,
                    uv,
                    color_rgb: rgb,
                    alpha_scale,
                    layer,
                });
            }
        }

        // Fullscreen additive neutral-white dazzle veil matching retail `SetGammaRamp` lift (`0x10073bb0`):
        // applies `Max_Dazzle * eff_alpha` uniformly across R/G/B with no 0.55x reduction or warm tint.
        let dazzle_alpha = self.config.max_dazzle.clamp(0.0, 1.0);
        if dazzle_alpha > 0.001 {
            for (ndc, uv) in [
                ([-1.0, 1.0], [0.0, 0.0]),
                ([1.0, 1.0], [1.0, 0.0]),
                ([1.0, -1.0], [1.0, 1.0]),
                ([-1.0, -1.0], [0.0, 1.0]),
            ] {
                self.verts_cpu.push(SunFlareVertex {
                    ndc_pos: ndc,
                    uv,
                    color_rgb: [1.0, 1.0, 1.0],
                    alpha_scale: dazzle_alpha,
                    layer: -1.0,
                });
            }
        }

        let quad_count = self.verts_cpu.len() / 4;
        if quad_count == 0 {
            return;
        }
        queue.write_buffer(&slot.vb, 0, bytemuck::cast_slice(&self.verts_cpu));

        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_sun_flare_pass"),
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
        rpass.set_viewport(vx as f32, vy as f32, w, h, 0.0, 1.0);
        rpass.set_scissor_rect(vx, vy, vw, vh);
        rpass.set_pipeline(&self.render_pipeline);
        rpass.set_bind_group(0, &slot.render_bg, &[]);
        rpass.set_vertex_buffer(0, slot.vb.slice(..));
        rpass.set_index_buffer(self.ib.slice(..), wgpu::IndexFormat::Uint32);
        rpass.draw_indexed(0..(quad_count * 6) as u32, 0, 0..1);
    }
}

fn flare_texture_layer(name: &str) -> u32 {
    let low = name.trim().to_ascii_lowercase();
    if low.contains("sunflare") {
        0
    } else if low.contains("flare02") {
        1
    } else if low.contains("flare03") {
        2
    } else if low.contains("flare04") {
        3
    } else {
        1
    }
}

fn upload_flare_layers(queue: &wgpu::Queue, tex: &wgpu::Texture, layers: &[Vec<u8>]) {
    for (i, data) in layers.iter().enumerate() {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: tex,
                mip_level: 0,
                origin: wgpu::Origin3d {
                    x: 0,
                    y: 0,
                    z: i as u32,
                },
                aspect: wgpu::TextureAspect::All,
            },
            data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(FLARE_TEX_SIZE * 4),
                rows_per_image: Some(FLARE_TEX_SIZE),
            },
            wgpu::Extent3d {
                width: FLARE_TEX_SIZE,
                height: FLARE_TEX_SIZE,
                depth_or_array_layers: 1,
            },
        );
    }
}

fn load_flare_tex_layers(game_root: Option<&Path>) -> (Vec<Vec<u8>>, usize) {
    let names = ["sunflare02.dds", "flare02.dds", "flare03.dds", "flare04.dds"];
    let mut loaded = 0usize;
    let mut layers = Vec::with_capacity(FLARE_TEX_LAYERS as usize);

    for (idx, fname) in names.iter().enumerate() {
        let mut decoded = None;
        if let Some(root) = game_root {
            for dir in ["Textures/flare", "Textures/Flare"] {
                let p = root.join(dir).join(fname);
                if let Ok(bytes) = fs::read(&p)
                    && let Ok(dds) = DdsImage::parse(&bytes)
                    && let Ok(rgba) = dds.decode_rgba8(0)
                {
                    decoded = Some(resample_rgba8(
                        &rgba,
                        dds.width,
                        dds.height,
                        FLARE_TEX_SIZE,
                        FLARE_TEX_SIZE,
                    ));
                    break;
                }
            }
        }
        if let Some(rgba) = decoded {
            loaded += 1;
            layers.push(rgba);
        } else {
            layers.push(gen_fallback_flare_layer(idx as u32, FLARE_TEX_SIZE));
        }
    }
    (layers, loaded)
}

fn gen_fallback_flare_layer(layer: u32, size: u32) -> Vec<u8> {
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32;
            let v = (y as f32 + 0.5) / size as f32;
            let intensity = match layer {
                0 => {
                    // Full centered radial sun starburst (`sunflare02.dds`).
                    let dx = u * 2.0 - 1.0;
                    let dy = v * 2.0 - 1.0;
                    let r = dx.hypot(dy).min(1.0);
                    let ang = dy.atan2(dx);
                    let rays = 0.72 + 0.28 * (ang * 6.0).cos().abs().powf(3.0);
                    ((-r * r * 9.0).exp() + (1.0 - r).powf(2.4) * 0.55 * rays).clamp(0.0, 1.0)
                }
                1 => {
                    // Quarter soft disc centered at `(1, 1)` for `MirrorRepeat` UV `[0..2]` (`flare02.dds`).
                    let r = (1.0 - u).hypot(1.0 - v).min(1.0);
                    (1.0 - r).powf(1.8)
                }
                2 => {
                    // Quarter crisp ring centered at `(1, 1)` (`flare03.dds`).
                    let r = (1.0 - u).hypot(1.0 - v);
                    ((-((r - 0.72) / 0.14).powi(2)).exp() * 0.85
                        + (1.0 - r.min(1.0)).powf(2.6) * 0.20)
                        .clamp(0.0, 1.0)
                }
                _ => {
                    // Quarter soft halo ring centered at `(1, 1)` (`flare04.dds`).
                    let r = (1.0 - u).hypot(1.0 - v);
                    ((-((r - 0.55) / 0.24).powi(2)).exp() * 0.75).clamp(0.0, 1.0)
                }
            };
            let c = (intensity.clamp(0.0, 1.0) * 255.0).round() as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[c, c, c, 255]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage1b3_l6_sun_dazzle_veil_neutral_white_unscaled_max_dazzle() {
        let instance = wgpu::Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
            .expect("adapter");
        let (device, queue, _) = crate::renderer::request_device(&adapter).expect("device");
        let mut sf = SunFlareRenderer::new(
            &device,
            &queue,
            wgpu::TextureFormat::Rgba8Unorm,
            1,
            None,
        );
        sf.config.flares.clear();
        sf.config.max_dazzle = 0.30;

        let (w, h) = (32u32, 32u32);
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("sf_test_depth"),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());
        sf.update_depth_view(&device, &depth_view);

        let color_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("sf_test_color"),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let color_view = color_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        // Clear color to neutral 0.25 and depth to 0.0 (reversed-Z sky = unoccluded sun).
        {
            let _pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("sf_test_clear"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &color_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r: 0.25, g: 0.25, b: 0.25, a: 1.0 }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
        }
        let cam = crate::Camera::look_at(Vec3::ZERO, Vec3::Z * 10.0, 60.0);
        let vp = cam.view_projection(1.0);
        sf.render(
            &queue,
            &mut enc,
            &color_view,
            0,
            [0, 0, w, h],
            cam.eye,
            Vec3::Z,
            vp,
            Vec3::Z,
            0.5, // car_shadow_alpha * 2.0 = 1.0 -> eff_alpha = 1.0
            0.0,
            0.0,
        );
        let bytes_per_row = (w * 4).div_ceil(256) * 256;
        let staging = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("sf_test_readback"),
            size: u64::from(bytes_per_row * h),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        enc.copy_texture_to_buffer(
            color_tex.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bytes_per_row),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        queue.submit(Some(enc.finish()));
        let slice = staging.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        let data = slice.get_mapped_range().expect("mapped sun flare readback");
        let o = 16 * bytes_per_row as usize + 16 * 4;
        let (r, g, b) = (data[o], data[o + 1], data[o + 2]);
        drop(data);
        staging.unmap();
        // Neutral white lift of 0.30 over 0.25 = 0.55 (~140/255) on all 3 channels equally;
        // pre-fix lifts by 0.30 * 0.55 = 0.165 (~106/255) with warm tint (r > b).
        assert_eq!(r, g, "L6: dazzle veil must be neutral white (r={r}, g={g}, b={b})");
        assert_eq!(g, b, "L6: dazzle veil must be neutral white (r={r}, g={g}, b={b})");
        assert!(
            r >= 132,
            "L6: Max_Dazzle=0.30 over 0.25 bg must lift to ~140 (pre-fix 0.55x gives ~106), got {r}"
        );
    }
}
