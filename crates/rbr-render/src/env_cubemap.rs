//! Dynamic time-sliced `128 × 128` 6-face × 5-mip car environment cubemap
//! (`HedgeHog3D.dll!0x10047c70..0x10047ce9`, `0x10069cf0..0x1006a2a0`).
//!
//! Renders the live surrounding stage (sky, horizon, terrain, buildings, overhead forest canopy,
//! weather/overcast/dusk/night) centered on the player's car at 1 face/frame (`10 Hz` @ 60 FPS),
//! with immediate 6-face priming on scene load, `reload_scene`, `>12 m` teleports/rewinds/scrubs,
//! or atmosphere/weather/night transitions. Reuses `Renderer`'s existing 1× LDR geometry
//! pipelines plus a single 4-tap bilinear mipgen pass (`+1` compiled pipeline, `0` rebuilt on reload).
//!
//! Provenance: hedgehog3d_dll:0x10047c70, hedgehog3d_dll:0x10069cf0, hedgehog3d_dll:0x1006a2b0, hedgehog3d_dll:0x100976a0, ngp_dll:0x100746e0, ngp_dll:0x100f1e90

use std::f32::consts::FRAC_PI_2;

use glam::{Mat4, Vec3};

use crate::camera::FAR_PLANE;
use crate::scene::Atmosphere;

/// Cubemap face resolution (`128 × 128`, matching retail `HedgeHog3D.dll!0x10047c70`).
pub const ENV_CUBE_SIZE: u32 = 128;
/// Mip chain levels per face (`128, 64, 32, 16, 8` -> `max_mip = 4.0`).
pub const ENV_CUBE_MIP_COUNT: u32 = 5;
/// Maximum mip index (`ENV_CUBE_MIP_COUNT - 1`).
pub const ENV_CUBE_MAX_MIP: f32 = (ENV_CUBE_MIP_COUNT - 1) as f32;
/// Cubemap near clip distance (meters) — starts outside the car cabin probe center.
pub const ENV_CUBE_NEAR_PLANE: f32 = 0.25;
/// Distance jump threshold (meters) that triggers an instant 6-face re-prime (teleports/rewinds/scrubs).
const TELEPORT_REPRIME_DIST_M: f32 = 12.0;

const MIPGEN_WGSL: &str = r#"
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var linear_samp: sampler;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_mip(@builtin(vertex_index) vid: u32) -> VsOut {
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
}

@fragment
fn fs_mip(in: VsOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(max(textureDimensions(src_tex), vec2<u32>(1u)));
    let half_t = vec2<f32>(0.5) / dims;
    let uv = in.uv;
    // 4-tap bilinear box filter (16 source texels per pixel via linear filtering) for fast,
    // smooth roughness-mapped HDR specular mips with minimal TBDR pass cost.
    let s0 = clamp(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-half_t.x, -half_t.y), 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
    let s1 = clamp(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( half_t.x, -half_t.y), 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
    let s2 = clamp(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>(-half_t.x,  half_t.y), 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
    let s3 = clamp(textureSampleLevel(src_tex, linear_samp, uv + vec2<f32>( half_t.x,  half_t.y), 0.0).rgb, vec3<f32>(0.0), vec3<f32>(16.0));
    let res = (s0 + s1 + s2 + s3) * 0.25;
    return vec4<f32>(max(res, vec3<f32>(0.0)), 1.0);
}
"#;

/// Exact 6 WebGPU/Metal/D3D LH Y-up cubemap face basis `(forward, up)` vectors:
/// `0 = +X, 1 = -X, 2 = +Y, 3 = -Y, 4 = +Z, 5 = -Z`.
///
/// Built directly for `Mat4::look_to_lh` + reversed-Z `Mat4::perspective_lh(FRAC_PI_2, 1.0, FAR, NEAR)`
/// (avoiding `Camera::look_at_with_up`'s `±0.999` pitch clamp on `±Y`).
pub const ENV_CUBE_FACE_DIRS: [(Vec3, Vec3); 6] = [
    (Vec3::X, Vec3::Y),     // 0: +X (right_lh = -Z, up = +Y)
    (Vec3::NEG_X, Vec3::Y), // 1: -X (right_lh = +Z, up = +Y)
    (Vec3::Y, Vec3::NEG_Z), // 2: +Y (right_lh = +X, up = -Z -> +v = +Z)
    (Vec3::NEG_Y, Vec3::Z), // 3: -Y (right_lh = +X, up = +Z -> +v = -Z)
    (Vec3::Z, Vec3::Y),     // 4: +Z (right_lh = +X, up = +Y)
    (Vec3::NEG_Z, Vec3::Y), // 5: -Z (right_lh = -X, up = +Y)
];

/// Computes the exact reversed-Z LH Y-up `view_proj` matrix for cubemap face `face_idx` (`0..6`)
/// centered at `probe_pos`.
#[must_use]
pub fn compute_env_face_view_proj(probe_pos: Vec3, face_idx: usize) -> Mat4 {
    let (dir, up) = ENV_CUBE_FACE_DIRS[face_idx.min(5)];
    let pos = if probe_pos.is_finite() {
        probe_pos
    } else {
        Vec3::ZERO
    };
    let view = Mat4::look_to_lh(pos, dir, up);
    // Reversed-Z (`1.0` at near -> `0.0` at far) matches `Renderer`'s `CompareFunction::Greater` pipelines.
    let proj = Mat4::perspective_lh(FRAC_PI_2, 1.0, FAR_PLANE, ENV_CUBE_NEAR_PLANE);
    proj * view
}

/// Quantized atmosphere fingerprint used to detect weather/dusk/night transitions without
/// falsely re-priming all 6 faces when callers invoke `set_night_dusk(same_value)` every frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct AtmosphereCubeKey {
    weather_kind: rbr_formats::ini::WeatherPresetKind,
    night_q: i32,
    overcast_q: i32,
    wetness_q: i32,
    sky_z: [i32; 3],
    sky_h: [i32; 3],
    fog: [i32; 3],
    sun: [i32; 3],
    cloud_name: [u8; 32],
    scatter_mode: u32,
    use_fog: bool,
    sky_sat_q: i32,
    sky_scale_q: i32,
    cloud_scale_q: i32,
    ext_q: i32,
    insc_q: i32,
}

impl AtmosphereCubeKey {
    #[must_use]
    pub(crate) fn from_atmosphere(a: &Atmosphere) -> Self {
        let q = |v: f32| {
            if v.is_finite() {
                (v * 200.0).round() as i32
            } else {
                0
            }
        };
        Self {
            weather_kind: a.weather_kind,
            night_q: q(a.night_dusk_factor),
            overcast_q: q(a.overcast_factor),
            wetness_q: q(a.wetness),
            sky_z: [q(a.sky_zenith[0]), q(a.sky_zenith[1]), q(a.sky_zenith[2])],
            sky_h: [q(a.sky_horizon[0]), q(a.sky_horizon[1]), q(a.sky_horizon[2])],
            fog: [q(a.fog_color[0]), q(a.fog_color[1]), q(a.fog_color[2])],
            sun: [q(a.sun_to_dir.x), q(a.sun_to_dir.y), q(a.sun_to_dir.z)],
            cloud_name: a.cloud_name_buf,
            scatter_mode: a.scatter_mode,
            use_fog: a.scattering.raw_use_fog,
            sky_sat_q: q(a.scattering.raw_skybox_saturation),
            sky_scale_q: q(a.scattering.skybox_scale),
            cloud_scale_q: q(a.scattering.cloud_scale),
            ext_q: q(a.scattering.extinction),
            insc_q: q(a.scattering.inscattering),
        }
    }
}

/// Persistent GPU resources & face scheduler for the dynamic car environment cubemap.
pub(crate) struct EnvCubemapRenderer {
    pub env_cube_view: wgpu::TextureView,
    pub env_sampler: wgpu::Sampler,
    pub face_mip_views: [[wgpu::TextureView; ENV_CUBE_MIP_COUNT as usize]; 6],
    pub depth_view: wgpu::TextureView,
    pub face_frame_buffers: [wgpu::Buffer; 6],
    pub face_frame_bind_groups: [wgpu::BindGroup; 6],
    mipgen_pipeline: wgpu::RenderPipeline,
    mip_src_bgs: [[wgpu::BindGroup; (ENV_CUBE_MIP_COUNT - 1) as usize]; 6],
    needs_full_prime: bool,
    next_face: usize,
    last_probe_pos: Option<Vec3>,
    last_atmo_key: Option<AtmosphereCubeKey>,
}

impl EnvCubemapRenderer {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame_bgl: &wgpu::BindGroupLayout,
        shadow_map_view: &wgpu::TextureView,
        shadow_sampler: &wgpu::Sampler,
        color_format: wgpu::TextureFormat,
        frame_uniform_size: u64,
    ) -> Self {
        let env_cube_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("car_env_cubemap"),
            size: wgpu::Extent3d {
                width: ENV_CUBE_SIZE,
                height: ENV_CUBE_SIZE,
                depth_or_array_layers: 6,
            },
            mip_level_count: ENV_CUBE_MIP_COUNT,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: color_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let env_cube_view = env_cube_tex.create_view(&wgpu::TextureViewDescriptor {
            label: Some("car_env_cubemap_cube_view"),
            dimension: Some(wgpu::TextureViewDimension::Cube),
            base_array_layer: 0,
            array_layer_count: Some(6),
            base_mip_level: 0,
            mip_level_count: Some(ENV_CUBE_MIP_COUNT),
            ..Default::default()
        });
        let face_mip_views: [[wgpu::TextureView; ENV_CUBE_MIP_COUNT as usize]; 6] =
            std::array::from_fn(|face| {
                std::array::from_fn(|mip| {
                    env_cube_tex.create_view(&wgpu::TextureViewDescriptor {
                        label: Some("car_env_cubemap_face_mip_view"),
                        dimension: Some(wgpu::TextureViewDimension::D2),
                        base_array_layer: face as u32,
                        array_layer_count: Some(1),
                        base_mip_level: mip as u32,
                        mip_level_count: Some(1),
                        ..Default::default()
                    })
                })
            });

        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("car_env_cubemap_depth"),
            size: wgpu::Extent3d {
                width: ENV_CUBE_SIZE,
                height: ENV_CUBE_SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let env_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("car_env_cubemap_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });

        // Persistent 1×1×6 black cube fallback bound during cubemap RTT passes so rendering
        // into `face_mip_views[f][0]` NEVER aliases `env_cube_view` (0 WGPU read/write hazards).
        let default_cube_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("car_env_cubemap_default_black"),
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 6,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: color_format,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        let zeros = [0u8; 4 * 6];
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &default_cube_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &zeros,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4),
                rows_per_image: Some(1),
            },
            wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 6,
            },
        );
        let default_cube_view = default_cube_tex.create_view(&wgpu::TextureViewDescriptor {
            label: Some("car_env_cubemap_default_black_view"),
            dimension: Some(wgpu::TextureViewDimension::Cube),
            base_array_layer: 0,
            array_layer_count: Some(6),
            base_mip_level: 0,
            mip_level_count: Some(1),
            ..Default::default()
        });

        let face_frame_buffers: [wgpu::Buffer; 6] = std::array::from_fn(|_| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("car_env_cubemap_face_frame_u"),
                size: frame_uniform_size,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        let face_frame_bind_groups: [wgpu::BindGroup; 6] = std::array::from_fn(|face| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("car_env_cubemap_face_frame_bg"),
                layout: frame_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: face_frame_buffers[face].as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(shadow_map_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(shadow_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::TextureView(&default_cube_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: wgpu::BindingResource::Sampler(&env_sampler),
                    },
                ],
            })
        });

        let mip_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("car_env_mipgen_bgl"),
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
        let mip_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("car_env_mipgen_shader"),
            source: wgpu::ShaderSource::Wgsl(MIPGEN_WGSL.into()),
        });
        let mip_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("car_env_mipgen_layout"),
            bind_group_layouts: &[Some(&mip_bgl)],
            immediate_size: 0,
        });
        let mipgen_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("car_env_mipgen_pipeline"),
            layout: Some(&mip_layout),
            vertex: wgpu::VertexState {
                module: &mip_shader,
                entry_point: Some("vs_mip"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &mip_shader,
                entry_point: Some("fs_mip"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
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
            multiview_mask: None,
            cache: None,
        });
        let mip_src_bgs: [[wgpu::BindGroup; (ENV_CUBE_MIP_COUNT - 1) as usize]; 6] =
            std::array::from_fn(|face| {
                std::array::from_fn(|mip| {
                    device.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("car_env_mipgen_src_bg"),
                        layout: &mip_bgl,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: wgpu::BindingResource::TextureView(
                                    &face_mip_views[face][mip],
                                ),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: wgpu::BindingResource::Sampler(&env_sampler),
                            },
                        ],
                    })
                })
            });

        Self {
            env_cube_view,
            env_sampler,
            face_mip_views,
            depth_view,
            face_frame_buffers,
            face_frame_bind_groups,
            mipgen_pipeline,
            mip_src_bgs,
            needs_full_prime: true,
            next_face: 0,
            last_probe_pos: None,
            last_atmo_key: None,
        }
    }

    /// Resets priming state (called on `reload_scene`, `clear_effects`, and `break_skid_anchors`).
    pub(crate) fn reset_for_scene(&mut self) {
        self.needs_full_prime = true;
        self.next_face = 0;
        self.last_probe_pos = None;
        self.last_atmo_key = None;
    }

    #[cfg(test)]
    pub(crate) const fn needs_full_prime(&self) -> bool {
        self.needs_full_prime
    }

    #[cfg(test)]
    pub(crate) const fn has_cached_probe_state(&self) -> bool {
        self.last_probe_pos.is_some() && self.last_atmo_key.is_some()
    }

    /// Decides which cubemap face indices to render on this frame:
    /// - Full 6-face prime `[0..6]` on scene load, teleport (`>12 m`), or atmosphere/weather/night change
    /// - `0` faces when paused while full-screen launcher/loading/setup overlay is active (once primed)
    /// - `1` amortized round-robin face otherwise (`10 Hz` @ 60 FPS).
    pub(crate) fn plan_faces(
        &mut self,
        probe_pos: Vec3,
        atmo_key: AtmosphereCubeKey,
        overlay_active: bool,
    ) -> [Option<usize>; 6] {
        let teleported = self.last_probe_pos.is_some_and(|prev| {
            !prev.is_finite()
                || !probe_pos.is_finite()
                || prev.distance_squared(probe_pos)
                    > TELEPORT_REPRIME_DIST_M * TELEPORT_REPRIME_DIST_M
        });
        let atmo_changed = self.last_atmo_key.is_some_and(|prev| prev != atmo_key);
        if teleported || atmo_changed {
            self.needs_full_prime = true;
        }
        self.last_probe_pos = Some(probe_pos);
        self.last_atmo_key = Some(atmo_key);

        if self.needs_full_prime {
            self.needs_full_prime = false;
            self.next_face = 0;
            return [Some(0), Some(1), Some(2), Some(3), Some(4), Some(5)];
        }
        if overlay_active {
            return [None; 6];
        }
        let face = self.next_face % 6;
        self.next_face = (face + 1) % 6;
        [Some(face), None, None, None, None, None]
    }

    /// Downsamples mip `0 -> 1 -> ... -> 4` (`128 -> 8`) for cubemap face `face`.
    pub(crate) fn generate_mips(&self, encoder: &mut wgpu::CommandEncoder, face: usize) {
        for src_mip in 0..(ENV_CUBE_MIP_COUNT as usize - 1) {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("car_env_cubemap_mipgen_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.face_mip_views[face][src_mip + 1],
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
            pass.set_pipeline(&self.mipgen_pipeline);
            pass.set_bind_group(0, &self.mip_src_bgs[face][src_mip], &[]);
            pass.draw(0..3, 0..1);
        }
    }
}
