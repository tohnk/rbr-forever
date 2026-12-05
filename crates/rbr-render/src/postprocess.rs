//! Offscreen HDR (`Rgba16Float`) MSAA frame targets, Jimenez dual-filter multipass bloom pyramid,
//! and Gran Turismo / Uchimura (2017) filmic tone-mapping pass.

use bytemuck::{Pod, Zeroable};

/// Linear floating-point HDR render-target format used by the 3D scene and rearview mirror RTT.
pub const HDR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

/// Optional thin-lens Depth-of-Field parameters evaluated in linear HDR before GT-Filmic tonemapping.
///
/// When `strength <= 1e-4` (default), `rbr_main_pass` keeps `depth_ops.store = StoreOp::Discard`
/// and `rbr_tonemap_pass` binds the unchanged `tonemap_pipeline` (`0.00 ms` overhead, bit-identical).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepthOfFieldParams {
    /// Focal plane distance in camera-view meters (`0.5..=500.0`).
    pub focus_dist_m: f32,
    /// Aperture blur strength (`0.0` = OFF .. `1.0` = strong cinematic bokeh).
    pub strength: f32,
}

impl Default for DepthOfFieldParams {
    fn default() -> Self {
        Self {
            focus_dist_m: 12.0,
            strength: 0.0,
        }
    }
}

impl DepthOfFieldParams {
    #[must_use]
    pub fn sanitized(self) -> Self {
        let focus_dist_m = if self.focus_dist_m.is_finite() && self.focus_dist_m > 0.0 {
            self.focus_dist_m.clamp(0.5, 500.0)
        } else {
            12.0
        };
        let strength = if self.strength.is_finite() {
            self.strength.clamp(0.0, 1.0)
        } else {
            0.0
        };
        Self {
            focus_dist_m,
            strength,
        }
    }

    #[must_use]
    pub fn is_active(self) -> bool {
        self.strength.is_finite() && self.strength > 1e-4
    }
}

/// Maximum bloom pyramid mip count (`1/2, 1/4, 1/8, 1/16, 1/32`).
const BLOOM_MIP_COUNT: u32 = 5;

/// Checks whether `adapter` supports 4× MSAA rendering and resolve on `Rgba16Float` + `Depth32Float`.
#[must_use]
pub fn adapter_supports_hdr_msaa_4x(adapter: &wgpu::Adapter) -> bool {
    let hdr_caps = adapter.get_texture_format_features(HDR_FORMAT);
    let depth_caps = adapter.get_texture_format_features(wgpu::TextureFormat::Depth32Float);
    let hdr_ok = hdr_caps.allowed_usages.contains(
        wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
    ) && hdr_caps.flags.contains(
        wgpu::TextureFormatFeatureFlags::FILTERABLE
            | wgpu::TextureFormatFeatureFlags::BLENDABLE
            | wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4
            | wgpu::TextureFormatFeatureFlags::MULTISAMPLE_RESOLVE,
    );
    let depth_ok = depth_caps
        .allowed_usages
        .contains(wgpu::TextureUsages::RENDER_ATTACHMENT)
        && depth_caps
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
    hdr_ok && depth_ok
}

/// Sanitizes requested MSAA sample count to a core-WebGPU-valid value (`4` or `1`).
#[must_use]
pub const fn sanitize_msaa_samples(samples: u32) -> u32 {
    if samples >= 4 { 4 } else { 1 }
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct PostProcessUniform {
    /// `[exposure, bloom_intensity, threshold, knee]`
    bloom_a: [f32; 4],
    /// `[scatter, encode_srgb, dof_focus_dist_m, dof_strength]`
    bloom_b: [f32; 4],
    /// `[near_plane, far_plane, max_blur_px, 0.0]`
    dof_c: [f32; 4],
}

/// Depth-of-Field fused tonemap WGSL source (compiled with either `texture_depth_2d` at 1× MSAA
/// or `texture_depth_multisampled_2d` at 4× MSAA).
fn build_dof_tonemap_wgsl(sample_count: u32) -> String {
    let (depth_decl, center_depth_fn, tap_depth_fn) = if sample_count > 1 {
        (
            "@group(2) @binding(0) var depth_tex: texture_depth_multisampled_2d;",
            "fn load_center_depth(px: vec2<i32>) -> f32 {\n\
                 let d0 = textureLoad(depth_tex, px, 0);\n\
                 let d1 = textureLoad(depth_tex, px, 1);\n\
                 let d2 = textureLoad(depth_tex, px, 2);\n\
                 let d3 = textureLoad(depth_tex, px, 3);\n\
                 return max(max(d0, d1), max(d2, d3));\n\
             }",
            "fn load_tap_depth(px: vec2<i32>) -> f32 {\n\
                 return textureLoad(depth_tex, px, 0);\n\
             }",
        )
    } else {
        (
            "@group(2) @binding(0) var depth_tex: texture_depth_2d;",
            "fn load_center_depth(px: vec2<i32>) -> f32 {\n\
                 return textureLoad(depth_tex, px, 0);\n\
             }",
            "fn load_tap_depth(px: vec2<i32>) -> f32 {\n\
                 return textureLoad(depth_tex, px, 0);\n\
             }",
        )
    };

    format!(
        r#"
struct PostProcessUniform {{
    bloom_a: vec4<f32>,
    bloom_b: vec4<f32>,
    dof_c: vec4<f32>,
}};

@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var linear_samp: sampler;
@group(0) @binding(2) var<uniform> u_pp: PostProcessUniform;
@group(1) @binding(0) var bloom_tex: texture_2d<f32>;
{depth_decl}

struct VsOut {{
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
}};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vid: u32) -> VsOut {{
    var pos = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let p = pos[vid];
    var out: VsOut;
    out.clip_pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}}

{center_depth_fn}
{tap_depth_fn}

fn linear_view_depth(z_ndc: f32, near_p: f32, far_p: f32) -> f32 {{
    let z = clamp(z_ndc, 0.0, 1.0);
    return (near_p * far_p) / max(near_p + z * (far_p - near_p), 1e-4);
}}

fn uchimura_1d(x_in: f32) -> f32 {{
    let x = max(x_in, 0.0);
    let p = 1.0;
    let a = 1.0;
    let m = 0.22;
    let l = 0.4;
    let c = 1.18;
    let l0 = ((p - m) * l) / a;
    let s0 = m + l0;
    let s1 = m + a * l0;
    let c2 = (a * p) / (p - s1);
    let cp = -c2 / p;

    let w0 = 1.0 - smoothstep(0.0, m, x);
    let w2 = step(m + l0, x);
    let w1 = 1.0 - w0 - w2;

    let toe = select(0.0, m * pow(max(x / m, 1e-6), c), x > 0.0);
    let lin = m + a * (x - m);
    let shd = p - (p - s1) * exp(cp * (x - s0));
    return clamp(toe * w0 + lin * w1 + shd * w2, 0.0, 1.0);
}}

fn tonemap_gt_filmic(hdr: vec3<f32>) -> vec3<f32> {{
    let c = max(hdr, vec3<f32>(0.0));
    var mapped = vec3<f32>(uchimura_1d(c.r), uchimura_1d(c.g), uchimura_1d(c.b));
    let peak = max(c.r, max(c.g, c.b));
    if (peak > 1.0) {{
        let desat = (peak - 1.0) / (peak + 4.5);
        mapped = mix(mapped, vec3<f32>(uchimura_1d(peak)), desat);
    }}
    return mapped;
}}

fn linear_to_srgb_1d(c: f32) -> f32 {{
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}}

@fragment
fn fs_tonemap_dof(in: VsOut) -> @location(0) vec4<f32> {{
    let dims_u = max(textureDimensions(src_tex), vec2<u32>(1u));
    let dims = vec2<f32>(dims_u);
    let dims_i = vec2<i32>(dims_u);
    let px_f = clamp(in.uv * dims - vec2<f32>(0.5), vec2<f32>(0.0), dims - vec2<f32>(1.0));
    let px_i = clamp(vec2<i32>(round(px_f)), vec2<i32>(0), dims_i - vec2<i32>(1));

    let focus_dist = max(u_pp.bloom_b.z, 0.5);
    let strength = clamp(u_pp.bloom_b.w, 0.0, 1.0);
    let near_p = max(u_pp.dof_c.x, 0.02);
    let far_p = max(u_pp.dof_c.y, 100.0);
    let max_blur_px = clamp(u_pp.dof_c.z, 0.0, 28.0);
    let coc_scale = strength * 1.45;

    let z_c = linear_view_depth(load_center_depth(px_i), near_p, far_p);
    let coc_c = clamp((1.0 - focus_dist / max(z_c, near_p)) * coc_scale, -1.0, 1.0);
    let abs_coc_c = abs(coc_c);

    let center_hdr = clamp(textureSampleLevel(src_tex, linear_samp, in.uv, 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
    var acc = center_hdr;
    var w_sum = 1.0;

    let blur_r = max_blur_px * max(abs_coc_c, 0.25 * strength);
    if (blur_r > 0.5) {{
        let golden = 2.39996323;
        for (var i = 0; i < 16; i = i + 1) {{
            let fi = f32(i);
            let r_norm = sqrt((fi + 0.5) / 16.0);
            let theta = fi * golden;
            let offset_px = vec2<f32>(cos(theta), sin(theta)) * (r_norm * blur_r);
            let tap_i = clamp(vec2<i32>(round(px_f + offset_px)), vec2<i32>(0), dims_i - vec2<i32>(1));
            let tap_uv = (vec2<f32>(tap_i) + vec2<f32>(0.5)) / dims;

            let z_i = linear_view_depth(load_tap_depth(tap_i), near_p, far_p);
            let coc_i = clamp((1.0 - focus_dist / max(z_i, near_p)) * coc_scale, -1.0, 1.0);
            var eff_coc = abs(coc_i);
            // Prevent out-of-focus background from haloing over sharp foreground surfaces.
            if (z_i > z_c + 0.15) {{
                eff_coc = min(eff_coc, abs_coc_c * 1.6);
            }}
            let tap_r = eff_coc * max_blur_px;
            let sample_r = r_norm * blur_r;
            // Gate by `tap_r` so strictly in-focus pixels (`tap_r == 0`) stay tack-sharp across
            // all aperture strengths even when `sample_r < 1.25 px`.
            let w = smoothstep(sample_r - 1.25, sample_r + 1.25, tap_r)
                * smoothstep(0.15, 0.75, tap_r);
            if (w > 1e-4) {{
                let tap_hdr = clamp(textureSampleLevel(src_tex, linear_samp, tap_uv, 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
                acc += tap_hdr * w;
                w_sum += w;
            }}
        }}
    }}

    let hdr_scene = acc / max(w_sum, 1e-4);
    let bloom = max(textureSampleLevel(bloom_tex, linear_samp, in.uv, 0.0).rgb, vec3<f32>(0.0));
    let combined = (hdr_scene + bloom * u_pp.bloom_a.y) * u_pp.bloom_a.x;
    var mapped = tonemap_gt_filmic(combined);
    if (u_pp.bloom_b.y > 0.5) {{
        mapped = vec3<f32>(
            linear_to_srgb_1d(mapped.r),
            linear_to_srgb_1d(mapped.g),
            linear_to_srgb_1d(mapped.b),
        );
    }}
    return vec4<f32>(mapped, 1.0);
}}
"#
    )
}

/// Resolution-dependent HDR MSAA/resolved targets, depth buffer, bloom mip pyramid, and cached
/// bind groups (allocated lazily and rebuilt only when viewport dimensions change).
struct PostProcessTargets {
    size: (u32, u32),
    /// `Some` when `sample_count == 4` (discarded on tile resolve); `None` when `sample_count == 1`.
    hdr_msaa_view: Option<wgpu::TextureView>,
    hdr_resolved_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    /// Per-mip single-level views of the `1/2..1/32` bloom pyramid (empty when `width < 4 || height < 4`).
    bloom_mip_views: Vec<wgpu::TextureView>,
    /// Bind group sampling `hdr_resolved_view` (used by bloom prefilter and tonemap pass).
    hdr_src_bg: wgpu::BindGroup,
    /// Bind groups sampling `bloom_mip_views[i]` (used by downsample/upsample passes).
    bloom_src_bgs: Vec<wgpu::BindGroup>,
    /// `@group(1)` bind group sampling `bloom_mip_views[0]` for `rbr_tonemap_pass` when bloom is active.
    tonemap_bloom_bg: Option<wgpu::BindGroup>,
    /// `@group(2)` bind group sampling `depth_view` for the optional fused DOF+tonemap pass.
    depth_bg: wgpu::BindGroup,
}

/// Post-processing GPU pipeline managing HDR MSAA targets, bloom pyramid, and filmic tone mapping.
pub(crate) struct PostProcessRenderer {
    sample_count: u32,
    encode_srgb: bool,
    linear_sampler: wgpu::Sampler,
    uniform_buf: wgpu::Buffer,
    last_uniform_bytes: Option<[u8; 48]>,
    src_bgl: wgpu::BindGroupLayout,
    bloom_input_bgl: wgpu::BindGroupLayout,
    depth_input_bgl: wgpu::BindGroupLayout,
    black_bloom_bg: wgpu::BindGroup,
    bloom_prefilter_pipeline: wgpu::RenderPipeline,
    bloom_downsample_pipeline: wgpu::RenderPipeline,
    bloom_upsample_pipeline: wgpu::RenderPipeline,
    tonemap_pipeline: wgpu::RenderPipeline,
    dof_tonemap_pipeline: wgpu::RenderPipeline,
    targets: Option<PostProcessTargets>,
}

impl PostProcessRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        output_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        let sample_count = sanitize_msaa_samples(sample_count);
        let encode_srgb = !output_format.is_srgb();

        let linear_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("postprocess_linear_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Nearest,
            ..Default::default()
        });

        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("postprocess_uniform_buf"),
            size: std::mem::size_of::<PostProcessUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let src_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("postprocess_src_bgl"),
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

        let bloom_input_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("postprocess_bloom_input_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            }],
        });

        let depth_input_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("postprocess_depth_input_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: sample_count > 1,
                },
                count: None,
            }],
        });

        // 1×1 black `Rgba16Float` fallback bound when bloom is disabled or viewport < 4×4.
        let black_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("postprocess_black_bloom_fallback"),
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: HDR_FORMAT,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let zero_fp16 = [0u8; 8];
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &black_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &zero_fp16,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(8),
                rows_per_image: Some(1),
            },
            wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
        );
        let black_view = black_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let black_bloom_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("postprocess_black_bloom_bg"),
            layout: &bloom_input_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&black_view),
            }],
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_postprocess_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("postprocess.wgsl").into()),
        });

        let bloom_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("postprocess_bloom_layout"),
            bind_group_layouts: &[&src_bgl],
            push_constant_ranges: &[],
        });
        let tonemap_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("postprocess_tonemap_layout"),
            bind_group_layouts: &[&src_bgl, &bloom_input_bgl],
            push_constant_ranges: &[],
        });
        let dof_tonemap_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("postprocess_dof_tonemap_layout"),
            bind_group_layouts: &[&src_bgl, &bloom_input_bgl, &depth_input_bgl],
            push_constant_ranges: &[],
        });
        let dof_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rbr_postprocess_dof_shader"),
            source: wgpu::ShaderSource::Wgsl(build_dof_tonemap_wgsl(sample_count).into()),
        });

        let make_pp_pipe = |label: &str,
                            layout: &wgpu::PipelineLayout,
                            entry_point: &str,
                            format: wgpu::TextureFormat,
                            blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_fullscreen"),
                    buffers: &[],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(entry_point),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend,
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
                multiview: None,
                cache: None,
            })
        };

        let bloom_prefilter_pipeline = make_pp_pipe(
            "bloom_prefilter_pipeline",
            &bloom_layout,
            "fs_bloom_prefilter",
            HDR_FORMAT,
            None,
        );
        let bloom_downsample_pipeline = make_pp_pipe(
            "bloom_downsample_pipeline",
            &bloom_layout,
            "fs_bloom_downsample",
            HDR_FORMAT,
            None,
        );
        let bloom_upsample_pipeline = make_pp_pipe(
            "bloom_upsample_pipeline",
            &bloom_layout,
            "fs_bloom_upsample",
            HDR_FORMAT,
            Some(wgpu::BlendState {
                color: wgpu::BlendComponent {
                    src_factor: wgpu::BlendFactor::One,
                    dst_factor: wgpu::BlendFactor::One,
                    operation: wgpu::BlendOperation::Add,
                },
                alpha: wgpu::BlendComponent::OVER,
            }),
        );
        let tonemap_pipeline = make_pp_pipe(
            "tonemap_pipeline",
            &tonemap_layout,
            "fs_tonemap",
            output_format,
            None,
        );
        let dof_tonemap_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("dof_tonemap_pipeline"),
            layout: Some(&dof_tonemap_layout),
            vertex: wgpu::VertexState {
                module: &dof_shader,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &dof_shader,
                entry_point: Some("fs_tonemap_dof"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: output_format,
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
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Self {
            sample_count,
            encode_srgb,
            linear_sampler,
            uniform_buf,
            last_uniform_bytes: None,
            src_bgl,
            bloom_input_bgl,
            depth_input_bgl,
            black_bloom_bg,
            bloom_prefilter_pipeline,
            bloom_downsample_pipeline,
            bloom_upsample_pipeline,
            tonemap_pipeline,
            dof_tonemap_pipeline,
            targets: None,
        }
    }

    /// Ensures HDR color/MSAA targets, depth buffer, and bloom pyramid match `width × height`.
    pub(crate) fn ensure_targets(&mut self, device: &wgpu::Device, width: u32, height: u32) {
        let w = width.max(1);
        let h = height.max(1);
        if self.targets.as_ref().is_some_and(|t| t.size == (w, h)) {
            return;
        }
        // Release old textures before allocating new ones to avoid doubling transient peak VRAM.
        self.targets = None;

        let hdr_msaa_view = if self.sample_count > 1 {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("rbr_hdr_msaa_color"),
                size: wgpu::Extent3d {
                    width: w,
                    height: h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: self.sample_count,
                dimension: wgpu::TextureDimension::D2,
                format: HDR_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            });
            Some(tex.create_view(&wgpu::TextureViewDescriptor::default()))
        } else {
            None
        };

        let hdr_resolved_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rbr_hdr_resolved_color"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: HDR_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let hdr_resolved_view = hdr_resolved_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rbr_main_depth_tex"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: self.sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let depth_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("postprocess_depth_bg"),
            layout: &self.depth_input_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&depth_view),
            }],
        });

        let hdr_src_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("postprocess_hdr_src_bg"),
            layout: &self.src_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&hdr_resolved_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.linear_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.uniform_buf.as_entire_binding(),
                },
            ],
        });

        let mut bloom_mip_views = Vec::new();
        let mut bloom_src_bgs = Vec::new();
        let mut tonemap_bloom_bg = None;

        if w >= 4 && h >= 4 {
            let bw = (w / 2).max(1);
            let bh = (h / 2).max(1);
            let mut mip_count = 1u32;
            let mut mw = bw;
            let mut mh = bh;
            while mip_count < BLOOM_MIP_COUNT && (mw > 2 || mh > 2) {
                mw = (mw / 2).max(1);
                mh = (mh / 2).max(1);
                mip_count += 1;
            }
            let bloom_tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("rbr_bloom_pyramid"),
                size: wgpu::Extent3d {
                    width: bw,
                    height: bh,
                    depth_or_array_layers: 1,
                },
                mip_level_count: mip_count,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: HDR_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            for level in 0..mip_count {
                let view = bloom_tex.create_view(&wgpu::TextureViewDescriptor {
                    label: Some("rbr_bloom_mip_view"),
                    base_mip_level: level,
                    mip_level_count: Some(1),
                    ..Default::default()
                });
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("postprocess_bloom_src_bg"),
                    layout: &self.src_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(&self.linear_sampler),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: self.uniform_buf.as_entire_binding(),
                        },
                    ],
                });
                bloom_mip_views.push(view);
                bloom_src_bgs.push(bg);
            }
            tonemap_bloom_bg = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("postprocess_tonemap_bloom_bg"),
                layout: &self.bloom_input_bgl,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&bloom_mip_views[0]),
                }],
            }));
        }

        self.targets = Some(PostProcessTargets {
            size: (w, h),
            hdr_msaa_view,
            hdr_resolved_view,
            depth_view,
            bloom_mip_views,
            hdr_src_bg,
            bloom_src_bgs,
            tonemap_bloom_bg,
            depth_bg,
        });
    }

    /// Returns `(color_view, resolve_target, color_store_op, depth_view)` for `rbr_main_pass`.
    pub(crate) fn main_pass_attachments(
        &self,
    ) -> (
        &wgpu::TextureView,
        Option<&wgpu::TextureView>,
        wgpu::StoreOp,
        &wgpu::TextureView,
    ) {
        let t = self.targets.as_ref().expect("postprocess targets ensured");
        if let Some(msaa_view) = t.hdr_msaa_view.as_ref() {
            // Discard transient MSAA samples after resolving into `hdr_resolved_view` so Apple
            // Silicon TBDR keeps 4x color+depth in on-chip tile memory without DRAM writeback.
            (
                msaa_view,
                Some(&t.hdr_resolved_view),
                wgpu::StoreOp::Discard,
                &t.depth_view,
            )
        } else {
            (
                &t.hdr_resolved_view,
                None,
                wgpu::StoreOp::Store,
                &t.depth_view,
            )
        }
    }

    /// Runs the multipass bloom pyramid (when enabled & viewport >= 4×4) and composites +
    /// GT-Filmic tone-maps `hdr_resolved` into `target_view`, optionally fusing depth-aware HDR
    /// Depth-of-Field when `dof.is_active()` and `viewport >= 4×4`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn execute_bloom_and_tonemap(
        &mut self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        bloom_enabled: bool,
        night_dusk: f32,
        dof: DepthOfFieldParams,
        near_plane: f32,
        far_plane: f32,
    ) {
        let t = self.targets.as_ref().expect("postprocess targets ensured");
        let night = if night_dusk.is_finite() {
            night_dusk.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let run_bloom = bloom_enabled && !t.bloom_mip_views.is_empty();
        let safe_dof = dof.sanitized();
        let run_dof = safe_dof.is_active() && t.size.0 >= 4 && t.size.1 >= 4;
        let max_blur_px = if run_dof {
            (24.0 * (t.size.1 as f32 / 720.0) * safe_dof.strength).clamp(0.0, 28.0)
        } else {
            0.0
        };

        // Day-snow guarantee: at night=0.0, threshold - knee = 1.15 - 0.15 = 1.00, so all pre-lit
        // snow/sky/diffuse surfaces (<= 1.0) produce exact 0.0 bloom while sun/clearcoat/lamps pop.
        // At night=0.94, threshold - knee = 0.75 lets headlamps, brake lamps & wet reflections glow.
        let threshold = 1.15 + (0.88 - 1.15) * night;
        let knee = 0.15 + (0.18 - 0.15) * night;
        let bloom_intensity = if run_bloom {
            0.10 + (0.28 - 0.10) * night
        } else {
            0.0
        };
        let u = PostProcessUniform {
            bloom_a: [1.0, bloom_intensity, threshold, knee],
            bloom_b: [
                0.85,
                if self.encode_srgb { 1.0 } else { 0.0 },
                safe_dof.focus_dist_m,
                if run_dof { safe_dof.strength } else { 0.0 },
            ],
            dof_c: [near_plane.clamp(0.02, 2.0), far_plane.max(100.0), max_blur_px, 0.0],
        };
        let bytes = bytemuck::bytes_of(&u);
        let mut key = [0u8; 48];
        key.copy_from_slice(bytes);
        if self.last_uniform_bytes != Some(key) {
            queue.write_buffer(&self.uniform_buf, 0, bytes);
            self.last_uniform_bytes = Some(key);
        }

        if run_bloom {
            // 1. Prefilter: hdr_resolved -> bloom mip 0
            {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_bloom_prefilter_pass"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &t.bloom_mip_views[0],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                pass.set_pipeline(&self.bloom_prefilter_pipeline);
                pass.set_bind_group(0, &t.hdr_src_bg, &[]);
                pass.draw(0..3, 0..1);
            }

            // 2. Downsample pyramid: mip[i-1] -> mip[i]
            for i in 1..t.bloom_mip_views.len() {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_bloom_downsample_pass"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &t.bloom_mip_views[i],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                pass.set_pipeline(&self.bloom_downsample_pipeline);
                pass.set_bind_group(0, &t.bloom_src_bgs[i - 1], &[]);
                pass.draw(0..3, 0..1);
            }

            // 3. Upsample pyramid (additive tent blend): mip[i+1] -> mip[i]
            for i in (0..t.bloom_mip_views.len().saturating_sub(1)).rev() {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("rbr_bloom_upsample_pass"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &t.bloom_mip_views[i],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Load,
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                pass.set_pipeline(&self.bloom_upsample_pipeline);
                pass.set_bind_group(0, &t.bloom_src_bgs[i + 1], &[]);
                pass.draw(0..3, 0..1);
            }
        }

        // 4. Composite HDR + Bloom -> GT-Filmic tonemap -> LDR target_view
        let bloom_bg = if run_bloom {
            t.tonemap_bloom_bg.as_ref().unwrap_or(&self.black_bloom_bg)
        } else {
            &self.black_bloom_bg
        };
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_tonemap_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
        });
        if run_dof {
            pass.set_pipeline(&self.dof_tonemap_pipeline);
            pass.set_bind_group(0, &t.hdr_src_bg, &[]);
            pass.set_bind_group(1, bloom_bg, &[]);
            pass.set_bind_group(2, &t.depth_bg, &[]);
        } else {
            pass.set_pipeline(&self.tonemap_pipeline);
            pass.set_bind_group(0, &t.hdr_src_bg, &[]);
            pass.set_bind_group(1, bloom_bg, &[]);
        }
        pass.draw(0..3, 0..1);
    }
}
