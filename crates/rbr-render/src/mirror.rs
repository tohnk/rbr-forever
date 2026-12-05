//! Offscreen `wgpu` rearview mirror render-to-texture (RTT) pass + top-center virtual interior
//! mirror bezel overlay with authentic horizontal mirror reflection (`u -> 1.0 - u`).
//!
//! Feeds both 3D cockpit mirror glass meshes (`i_mirror_intglass`, `i_mirrorglass_*`) via a
//! standard `tex_bgl` bind group AND a crisp toggleable virtual rearview mirror bar in interior
//! camera views (`Cockpit` / `Bonnet` / `Bumper`).

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};

use crate::camera::Camera;

/// Offscreen RTT resolution for the rearview mirror pass (`3.43:1` wide interior mirror aspect).
pub const MIRROR_RTT_WIDTH: u32 = 384;
pub const MIRROR_RTT_HEIGHT: u32 = 112;

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct MirrorOverlayUniform {
    /// `[x_ndc_min, y_ndc_min, x_ndc_max, y_ndc_max]`
    rect_ndc: [f32; 4],
    /// `[exposure, encode_srgb, 0.0, 0.0]`
    params: [f32; 4],
}

const MIRROR_OVERLAY_WGSL: &str = r#"
struct OverlayRect {
    rect_ndc: vec4<f32>,
    params: vec4<f32>,
};

@group(0) @binding(0)
var t_mirror: texture_2d<f32>;
@group(0) @binding(1)
var s_mirror: sampler;
@group(0) @binding(2)
var<uniform> u_rect: OverlayRect;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_mirror(@builtin(vertex_index) vid: u32) -> VsOut {
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 1.0),
    );
    let c = corners[vid];
    let x = mix(u_rect.rect_ndc.x, u_rect.rect_ndc.z, c.x);
    let y = mix(u_rect.rect_ndc.w, u_rect.rect_ndc.y, c.y);
    var out: VsOut;
    out.pos = vec4<f32>(x, y, 0.0, 1.0);
    out.uv = c;
    return out;
}

fn uchimura_1d(x_in: f32) -> f32 {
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
}

fn tonemap_gt_filmic(hdr: vec3<f32>) -> vec3<f32> {
    let c = max(hdr, vec3<f32>(0.0));
    var mapped = vec3<f32>(uchimura_1d(c.r), uchimura_1d(c.g), uchimura_1d(c.b));
    let peak = max(c.r, max(c.g, c.b));
    if (peak > 1.0) {
        let desat = (peak - 1.0) / (peak + 4.5);
        mapped = mix(mapped, vec3<f32>(uchimura_1d(peak)), desat);
    }
    return mapped;
}

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@fragment
fn fs_mirror(in: VsOut) -> @location(0) vec4<f32> {
    let bx = 0.016;
    let by = 0.055;
    let encode_srgb = u_rect.params.y > 0.5;
    // Sleek dark carbon/chrome interior mirror housing bezel
    if (in.uv.x < bx || in.uv.x > 1.0 - bx || in.uv.y < by || in.uv.y > 1.0 - by) {
        let rim = select(0.05, 0.22,
            in.uv.x < bx * 0.4 || in.uv.x > 1.0 - bx * 0.4 ||
            in.uv.y < by * 0.4 || in.uv.y > 1.0 - by * 0.4);
        var bezel = vec3<f32>(rim, rim * 1.04, rim * 1.10);
        if (encode_srgb) {
            bezel = vec3<f32>(
                linear_to_srgb_1d(bezel.r),
                linear_to_srgb_1d(bezel.g),
                linear_to_srgb_1d(bezel.b),
            );
        }
        return vec4<f32>(bezel, 0.96);
    }
    let inner_u = (in.uv.x - bx) / (1.0 - 2.0 * bx);
    let inner_v = (in.uv.y - by) / (1.0 - 2.0 * by);
    // Authentic horizontal mirror flip (`1.0 - inner_u`) so objects on the left stay on the left!
    let sample_uv = vec2<f32>(1.0 - inner_u, inner_v);
    let col = textureSampleLevel(t_mirror, s_mirror, sample_uv, 0.0);
    let mapped = tonemap_gt_filmic(col.rgb * u_rect.params.x);
    // Subtle anti-glare mirror glass cool tint + top sunstrip vignette
    let vignette = 1.0 - 0.14 * pow(abs(inner_u * 2.0 - 1.0), 2.5);
    let top_tint = mix(0.86, 1.0, smoothstep(0.0, 0.22, inner_v));
    var tinted = mapped * vec3<f32>(0.94, 0.98, 1.0) * vignette * top_tint;
    if (encode_srgb) {
        tinted = vec3<f32>(
            linear_to_srgb_1d(tinted.r),
            linear_to_srgb_1d(tinted.g),
            linear_to_srgb_1d(tinted.b),
        );
    }
    return vec4<f32>(tinted, 1.0);
}
"#;

/// Computes the rear-facing virtual camera placed inside the vehicle's upper cabin / rear-roof
/// looking straight backward (`-car_forward`, slightly pitched down onto the trailing rally stage).
#[must_use]
pub fn compute_rearview_camera(body_mat: Mat4, mirror_local_pos: Option<Vec3>) -> Camera {
    // Car `.sgc` local forward is `-Z`, so car local backward is `+Z`.
    let anchor = mirror_local_pos.unwrap_or(Vec3::new(0.0, 1.24, 0.05));
    // Place the lens cleanly at the upper roofline height so rear rollcage/seat never blocks it.
    let eye_local = Vec3::new(anchor.x * 0.35, anchor.y.max(1.26), anchor.z.clamp(-0.2, 0.4));
    let eye = body_mat.transform_point3(eye_local);
    let car_back = body_mat
        .transform_vector3(Vec3::Z)
        .normalize_or(Vec3::NEG_Z);
    let car_up = body_mat
        .transform_vector3(Vec3::Y)
        .normalize_or(Vec3::Y);
    let target = eye + car_back * 45.0 - car_up * 1.4;
    // Wide panoramic horizontal FOV (~92° at 384×112 -> ~33° vertical FOV) matching a rally mirror,
    // aligned with the car's own roll axis (`car_up`).
    Camera::look_at_with_up(eye, target, car_up, 92.0)
}

/// GPU resources for the offscreen rearview mirror RTT target and top-center virtual mirror overlay.
pub(crate) struct RearviewMirrorRenderer {
    pub color_view: wgpu::TextureView,
    pub depth_view: wgpu::TextureView,
    pub frame_buffer: wgpu::Buffer,
    pub frame_bind_group: wgpu::BindGroup,
    /// `tex_bgl`-compatible bind group allowing 3D cockpit mirror glass meshes to sample RTT directly.
    pub tex_set_bg: wgpu::BindGroup,
    overlay_pipeline: wgpu::RenderPipeline,
    overlay_bind_group: wgpu::BindGroup,
    overlay_rect_buf: wgpu::Buffer,
    last_overlay_uniform: Option<[u8; 32]>,
    encode_srgb: bool,
}

impl RearviewMirrorRenderer {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        device: &wgpu::Device,
        frame_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        shadow_array_view: &wgpu::TextureView,
        shadow_sampler: &wgpu::Sampler,
        env_cube_view: &wgpu::TextureView,
        env_sampler: &wgpu::Sampler,
        sampler: &wgpu::Sampler,
        white_view: &wgpu::TextureView,
        color_format: wgpu::TextureFormat,
        frame_uniform_size: u64,
    ) -> Self {
        let color_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rearview_mirror_color"),
            size: wgpu::Extent3d {
                width: MIRROR_RTT_WIDTH,
                height: MIRROR_RTT_HEIGHT,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: crate::postprocess::HDR_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let color_view = color_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rearview_mirror_depth"),
            size: wgpu::Extent3d {
                width: MIRROR_RTT_WIDTH,
                height: MIRROR_RTT_HEIGHT,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let frame_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rearview_mirror_frame_u"),
            size: frame_uniform_size,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let frame_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rearview_mirror_frame_bg"),
            layout: frame_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: frame_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(shadow_array_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(shadow_sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(env_cube_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::Sampler(env_sampler),
                },
            ],
        });

        let tex_set_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rearview_mirror_tex_set_bg"),
            layout: tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(white_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(white_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(white_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
            ],
        });

        let overlay_rect_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rearview_mirror_overlay_rect"),
            size: std::mem::size_of::<MirrorOverlayUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let overlay_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("rearview_mirror_overlay_bgl"),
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
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });

        let overlay_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rearview_mirror_overlay_bg"),
            layout: &overlay_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: overlay_rect_buf.as_entire_binding(),
                },
            ],
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rearview_mirror_overlay_shader"),
            source: wgpu::ShaderSource::Wgsl(MIRROR_OVERLAY_WGSL.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rearview_mirror_overlay_layout"),
            bind_group_layouts: &[&overlay_bgl],
            push_constant_ranges: &[],
        });
        let overlay_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("rearview_mirror_overlay_pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_mirror"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_mirror"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Self {
            color_view,
            depth_view,
            frame_buffer,
            frame_bind_group,
            tex_set_bg,
            overlay_pipeline,
            overlay_bind_group,
            overlay_rect_buf,
            last_overlay_uniform: None,
            encode_srgb: !color_format.is_srgb(),
        }
    }
}

/// Computes the exact top-center virtual interior rearview mirror bezel rectangle `[x, y, w, h]`
/// in screen pixels shared by both [`RearviewMirrorRenderer::render_overlay`] and the 2D HUD
/// layout (`HudRenderer::render`) so the Pacenote Card and Center Banner always clear the mirror.
#[must_use]
pub fn virtual_mirror_rect(sw: f32, sh: f32, hud_scale: f32) -> [f32; 4] {
    let base_s = crate::hud::hud_ui_scale(sw, sh);
    let ms = base_s * crate::hud::sanitize_hud_scale(hud_scale);
    // Preserve exact `384×112` (`3.43:1`) inner mirror glass aspect across all viewport widths,
    // accounting for the shader bezel margins (`bx = 0.016`, `by = 0.055`).
    let mw = (290.0 * ms).min(sw * 0.44);
    let mh = mw * (0.968 / 0.890) * (MIRROR_RTT_HEIGHT as f32 / MIRROR_RTT_WIDTH as f32);
    let mx = (sw - mw) * 0.5;
    let my = 14.0 * base_s;
    [mx, my, mw, mh]
}

impl RearviewMirrorRenderer {
    /// Draws the top-center virtual interior rearview mirror bezel over `target_view`.
    pub(crate) fn render_overlay(
        &mut self,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        viewport_w: u32,
        viewport_h: u32,
        hud_scale: f32,
    ) {
        let sw = viewport_w.max(1) as f32;
        let sh = viewport_h.max(1) as f32;
        let [mx, my, mw, mh] = virtual_mirror_rect(sw, sh, hud_scale);

        let x0 = (mx / sw) * 2.0 - 1.0;
        let x1 = ((mx + mw) / sw) * 2.0 - 1.0;
        let y_top = 1.0 - (my / sh) * 2.0;
        let y_bot = 1.0 - ((my + mh) / sh) * 2.0;
        let u = MirrorOverlayUniform {
            rect_ndc: [x0, y_bot, x1, y_top],
            params: [1.0, if self.encode_srgb { 1.0 } else { 0.0 }, 0.0, 0.0],
        };
        let bytes = bytemuck::bytes_of(&u);
        let mut key = [0u8; 32];
        key.copy_from_slice(bytes);
        if self.last_overlay_uniform != Some(key) {
            queue.write_buffer(&self.overlay_rect_buf, 0, bytes);
            self.last_overlay_uniform = Some(key);
        }

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_virtual_mirror_overlay_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target_view,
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
        pass.set_pipeline(&self.overlay_pipeline);
        pass.set_bind_group(0, &self.overlay_bind_group, &[]);
        pass.draw(0..6, 0..1);
    }
}
