//! Live rally world visual systems:
//! 1. `.sgs` + `.sga` skinned trackside marshals & spectators (`HedgeHog3D.dll!0x1007f4c0`,
//!    `LocoMotion.dll!0x10018130`) streamed into the scene vertex buffer each frame.
//! 2. Tumbling 6-DOF breakable trackside prop geometry (`DynamicPropRenderItem` lit oriented boxes).
//! 3. Emissive additive radial billboard flares for car brake, reverse, tail, and headlights
//!    (`HedgeHog3D.dll!0x10016fd0`).

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::ini::{CarLightFlareDef, CarLightKind};
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgc::SgcDetachablePanelKind;
use rbr_formats::sgs::SgsCharacter;

use crate::camera::Camera;
use crate::scene::{
    AnimatedCharacterInstance, BtbShaderMode, DrawSurface, DynamicPropRenderItem, GpuVertex,
    LodClass, RenderLayer, SceneData, TextureAsset, VehicleLightState,
};
use crate::{RenderError, Result};

const MAX_DYNAMIC_PROP_BOXES: usize = 48;
const VERTS_PER_BOX: usize = 24;
const INDICES_PER_BOX: usize = 36;
const MAX_LIGHT_FLARES: usize = 64;

/// Loads an `.sgs` skinned character + optional `.sga` animation clip into `scene`, resolving
/// character textures from `game_root/SGS/textures/` and placing the character at `world_matrix`.
///
/// Provenance: hedgehog3d_dll:0x100072a0, hedgehog3d_dll:0x1000b490, hedgehog3d_dll:0x1007f4c0, locomotion_dll:0x10018130
pub fn load_animated_character_into_scene(
    game_root: &Path,
    sgs_rel_path: &str,
    sga_rel_path: Option<&str>,
    world_matrix: Mat4,
    time_offset_s: f32,
    scene: &mut SceneData,
) -> Result<()> {
    let sgs_path = resolve_rel_ci(game_root, sgs_rel_path).ok_or_else(|| {
        RenderError::Io(std::io::Error::new(
            std::io::ErrorKind::NotFound,
            format!("character .sgs not found: {sgs_rel_path}"),
        ))
    })?;
    let sgs_bytes = fs::read(&sgs_path)?;
    let character = SgsCharacter::parse(&sgs_bytes)?;

    let animation = if let Some(sga_rel) = sga_rel_path {
        if let Some(sga_path) = resolve_rel_ci(game_root, sga_rel) {
            fs::read(&sga_path).ok().and_then(|b| SgaAnimation::parse(&b).ok())
        } else {
            None
        }
    } else {
        None
    };

    // Index `SGS/textures/` (and `Textures/`) once per load for character DDS materials.
    let tex_index = index_sgs_textures(game_root);
    let mut mat_tex_map: BTreeMap<String, (usize, [f32; 3])> = BTreeMap::new();
    let mut loaded_tex_cache: BTreeMap<String, usize> = BTreeMap::new();

    for mat in &character.materials {
        let mut tex_idx = 0usize;
        if let Some(fname) = mat.diffuse_texture() {
            let stem = Path::new(&fname.replace('\\', "/"))
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if let Some(&cached) = loaded_tex_cache.get(&stem) {
                tex_idx = cached;
            } else if let Some(path) = tex_index.get(&stem)
                && let Ok(bytes) = fs::read(path)
                && let Ok(dds) = DdsImage::parse(&bytes)
            {
                let idx = scene.push_texture(TextureAsset::Dds {
                    name: fname.to_string(),
                    image: dds,
                });
                loaded_tex_cache.insert(stem, idx);
                tex_idx = idx;
            }
        }
        mat_tex_map.insert(mat.name.to_ascii_lowercase(), (tex_idx, mat.diffuse));
    }

    // Evaluate initial pose at `time_offset_s` (`.sgs` units are millimeters -> `0.001` meters).
    let unit_scale = 0.001f32;
    let initial_pose = character.evaluate_pose(animation.as_ref(), time_offset_s, true, unit_scale);
    let normal_mat = Mat3::from_mat4(world_matrix).inverse().transpose();
    let flip_winding = world_matrix.determinant() < 0.0;
    let bounds_center = world_matrix.w_axis.truncate();

    let mut mesh_slices = Vec::with_capacity(character.meshes.len());

    for (mesh_idx, mesh) in character.meshes.iter().enumerate() {
        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            continue;
        }
        let posed = &initial_pose[mesh_idx];
        let vbase = scene.vertices.len() as u32;
        let mut base_verts = Vec::with_capacity(mesh.positions.len());

        for vi in 0..mesh.positions.len() {
            let wp = world_matrix.transform_point3(Vec3::from(posed.positions[vi]));
            let mut wn = normal_mat.mul_vec3(Vec3::from(posed.normals[vi]));
            if flip_winding {
                wn = -wn;
            }
            let uv = mesh.uvs.get(vi).copied().unwrap_or([0.0, 0.0]);
            let v = GpuVertex {
                position: wp.to_array(),
                normal: wn.normalize_or(Vec3::Y).to_array(),
                color: [1.0, 1.0, 1.0, 1.0],
                uv0: uv,
                uv1: uv,
            };
            base_verts.push(v);
            scene.vertices.push(v);
        }
        mesh_slices.push((vbase, base_verts));

        if mesh.face_blocks.is_empty() {
            let ibase = scene.indices.len() as u32;
            push_sgs_indices(&mut scene.indices, &mesh.indices, flip_winding);
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Opaque,
                lod: LodClass::Always,
                bounds_center,
                bounds_min: bounds_center - Vec3::new(1.2, 0.2, 1.2),
                bounds_max: bounds_center + Vec3::new(1.2, 2.4, 1.2),
                max_draw_dist: 0.0,
                vertex_offset: vbase,
                first_index: ibase,
                index_count: (mesh.indices.len() / 3 * 3) as u32,
                tex0: 0,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [0.3, 0.3, 0.3],
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: true,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: [0.75, 0.72, 0.68, 1.0],
                shininess: 8.0,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
            });
            continue;
        }

        for fb in &mesh.face_blocks {
            if fb.prim_count == 0 {
                continue;
            }
            let start = fb.start_index as usize;
            let count = (fb.prim_count as usize) * 3;
            if start + count > mesh.indices.len() {
                continue;
            }
            let (tex0, diff) = mat_tex_map
                .get(&fb.material_name.to_ascii_lowercase())
                .copied()
                .unwrap_or((0, [0.75, 0.72, 0.68]));

            let ibase = scene.indices.len() as u32;
            push_sgs_indices(
                &mut scene.indices,
                &mesh.indices[start..start + count],
                flip_winding,
            );
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Opaque,
                lod: LodClass::Always,
                bounds_center,
                bounds_min: bounds_center - Vec3::new(1.2, 0.2, 1.2),
                bounds_max: bounds_center + Vec3::new(1.2, 2.4, 1.2),
                max_draw_dist: 0.0,
                vertex_offset: vbase,
                first_index: ibase,
                index_count: count as u32,
                tex0,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [0.25, 0.25, 0.25],
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: true,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: if tex0 != 0 {
                    [1.0, 1.0, 1.0, 1.0]
                } else {
                    [diff[0], diff[1], diff[2], 1.0]
                },
                shininess: 10.0,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
            });
        }
    }

    scene.animated_characters.push(AnimatedCharacterInstance {
        name: sgs_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("character")
            .to_string(),
        character,
        animation,
        world_matrix,
        unit_scale,
        time_offset_s,
        mesh_slices,
    });
    Ok(())
}

/// Spawns authentic animated RBR start-line countdown marshal + trackside spectators along the
/// opening meters of the stage, snapping each character cleanly onto the terrain height returned
/// by `ground_y_at(x, z)`.
///
/// Returns the number of characters successfully loaded and placed.
pub fn spawn_stage_start_marshals<F>(
    game_root: &Path,
    scene: &mut SceneData,
    mut ground_y_at: F,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    let pose = scene.start_pose;
    let fwd = Vec3::new(pose.forward.x, 0.0, pose.forward.z).normalize_or(Vec3::Z);
    let right = Vec3::Y.cross(fwd).normalize_or(Vec3::X);

    // Candidate placements: (sgs, sga, forward_m, right_m, face_toward_road_sign, time_offset)
    let specs: [(&str, &str, f32, f32, f32, f32); 3] = [
        // Start-line countdown marshal standing ahead-left of the car facing the start line.
        ("SGS/ar_marshal_00.sgs", "SGA/anim_countdown.sga", 4.2, -2.7, 1.0, 0.0),
        // Right-shoulder trackside spectator cheering/idling ahead of the start.
        ("SGS/br_spectator_00.sgs", "SGA/anim_left_idle.sga", 9.5, 3.6, -1.0, 1.3),
        // Left-shoulder rally photographer taking pictures along the opening straight.
        ("SGS/br_spectator_01.sgs", "SGA/anim_right_take_picture.sga", 14.0, -3.8, 1.0, 2.7),
    ];

    let mut spawned = 0usize;
    for (sgs, sga, fwd_off, right_off, face_sign, phase) in specs {
        let base_pos = pose.position + fwd * fwd_off + right * right_off;
        let y = ground_y_at(base_pos.x, base_pos.z, pose.position.y);
        let pos = Vec3::new(base_pos.x, y, base_pos.z);

        // Face inward toward the road / car (`face_sign > 0` => standing on left, face right).
        let look = (right * face_sign - fwd * 0.35).normalize_or(right);
        let char_right = Vec3::Y.cross(look).normalize_or(fwd);
        let world_mat = Mat4::from_cols(
            char_right.extend(0.0),
            Vec3::Y.extend(0.0),
            look.extend(0.0),
            pos.extend(1.0),
        );
        if load_animated_character_into_scene(game_root, sgs, Some(sga), world_mat, phase, scene)
            .is_ok()
        {
            spawned += 1;
        }
    }
    spawned
}

fn push_sgs_indices(dst: &mut Vec<u32>, src: &[u16], flip_winding: bool) {
    dst.reserve(src.len());
    for tri in src.as_chunks::<3>().0 {
        if flip_winding {
            dst.push(u32::from(tri[0]));
            dst.push(u32::from(tri[2]));
            dst.push(u32::from(tri[1]));
        } else {
            dst.push(u32::from(tri[0]));
            dst.push(u32::from(tri[1]));
            dst.push(u32::from(tri[2]));
        }
    }
}

fn resolve_rel_ci(base: &Path, rel: &str) -> Option<PathBuf> {
    let direct = base.join(rel);
    if direct.is_file() {
        return Some(direct);
    }
    let mut cur = base.to_path_buf();
    for seg in rel.replace('\\', "/").split('/').filter(|s| !s.is_empty()) {
        let next = cur.join(seg);
        if next.exists() {
            cur = next;
            continue;
        }
        let target = seg.to_ascii_lowercase();
        let mut found = None;
        if let Ok(rd) = fs::read_dir(&cur) {
            for e in rd.flatten() {
                if e.file_name()
                    .to_str()
                    .is_some_and(|n| n.to_ascii_lowercase() == target)
                {
                    found = Some(e.path());
                    break;
                }
            }
        }
        cur = found?;
    }
    cur.is_file().then_some(cur)
}

fn index_sgs_textures(game_root: &Path) -> BTreeMap<String, PathBuf> {
    let mut out = BTreeMap::new();
    for rel in ["SGS/textures", "Textures"] {
        let dir = game_root.join(rel);
        let Ok(rd) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in rd.flatten() {
            let p = entry.path();
            if p.is_file()
                && p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("dds"))
                && let Some(stem) = p.file_stem().and_then(|s| s.to_str())
            {
                out.entry(stem.to_ascii_lowercase()).or_insert(p);
            }
        }
    }
    out
}

// ---- GPU Dynamic Tumbling Props + Emissive Car Light Flares ----

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct FlareVertex {
    position: [f32; 3],
    uv: [f32; 2],
    color: [f32; 4],
}

impl FlareVertex {
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x2,
            2 => Float32x4,
        ],
    };
}

const FLARE_SHADER_WGSL: &str = r#"
struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    cascade_view_proj: array<mat4x4<f32>, 3>,
    cascade_splits: vec4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
    ambient_color: vec4<f32>,
    diffuse_color: vec4<f32>,
    fog_color: vec4<f32>,
    fog_params: vec4<f32>,
    sky_zenith: vec4<f32>,
    sky_horizon: vec4<f32>,
    shadow_params: vec4<f32>,
    weather_params: vec4<f32>,
    headlight_pos_l: vec4<f32>,
    headlight_dir_l: vec4<f32>,
    headlight_pos_r: vec4<f32>,
    headlight_dir_r: vec4<f32>,
    headlight_color: vec4<f32>,
    headlight_params: vec4<f32>,
    models: array<mat4x4<f32>, 22>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
};

@vertex
fn vs_flare(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    return out;
}

@fragment
fn fs_flare(in: VsOut) -> @location(0) vec4<f32> {
    let d = length(in.uv * 2.0 - vec2<f32>(1.0));
    if (d > 1.0) {
        discard;
    }
    let core = exp(-d * d * 7.5);
    let halo = pow(max(1.0 - d, 0.0), 2.2) * 0.65;
    let intensity = (core + halo) * in.color.a;
    return vec4<f32>(in.color.rgb * intensity, intensity);
}
"#;

/// GPU sub-renderer managing dynamic tumbling breakable props and additive car light flares.
pub(crate) struct LiveWorldRenderer {
    // Dynamic tumbling boxes rendered via main `opaque_pipeline`
    prop_vb: wgpu::Buffer,
    prop_ib: wgpu::Buffer,
    prop_draw_bg: wgpu::BindGroup,
    prop_verts_cpu: Vec<GpuVertex>,
    prop_indices_cpu: Vec<u32>,
    active_prop_indices: u32,

    // Emissive car light flares rendered with additive blending
    flare_pipeline: wgpu::RenderPipeline,
    flare_vb: wgpu::Buffer,
    flare_ib: wgpu::Buffer,
    flare_verts_cpu: Vec<FlareVertex>,
    active_flare_indices: u32,
}

impl LiveWorldRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        shadow_frame_bgl: &wgpu::BindGroupLayout,
        draw_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        draw_uniform_bytes: &[u8],
    ) -> Self {
        let prop_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("live_world_prop_vb"),
            size: (MAX_DYNAMIC_PROP_BOXES * VERTS_PER_BOX * std::mem::size_of::<GpuVertex>())
                as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let prop_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("live_world_prop_ib"),
            size: (MAX_DYNAMIC_PROP_BOXES * INDICES_PER_BOX * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let prop_draw_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("live_world_prop_draw_u"),
            size: draw_uniform_bytes.len().max(256) as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: true,
        });
        {
            let mut view = prop_draw_buf.slice(..).get_mapped_range_mut();
            view[..draw_uniform_bytes.len()].copy_from_slice(draw_uniform_bytes);
        }
        prop_draw_buf.unmap();
        let prop_draw_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("live_world_prop_draw_bg"),
            layout: draw_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &prop_draw_buf,
                    offset: 0,
                    size: wgpu::BufferSize::new(draw_uniform_bytes.len() as u64),
                }),
            }],
        });

        let flare_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("car_light_flare_shader"),
            source: wgpu::ShaderSource::Wgsl(FLARE_SHADER_WGSL.into()),
        });
        let flare_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("car_light_flare_layout"),
            bind_group_layouts: &[shadow_frame_bgl],
            push_constant_ranges: &[],
        });
        let flare_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("car_light_flare_pipeline"),
            layout: Some(&flare_layout),
            vertex: wgpu::VertexState {
                module: &flare_shader,
                entry_point: Some("vs_flare"),
                buffers: &[FlareVertex::LAYOUT],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &flare_shader,
                entry_point: Some("fs_flare"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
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
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Greater,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        let flare_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("car_light_flare_vb"),
            size: (MAX_LIGHT_FLARES * 4 * std::mem::size_of::<FlareVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut flare_idx = Vec::with_capacity(MAX_LIGHT_FLARES * 6);
        for q in 0..MAX_LIGHT_FLARES as u32 {
            let b = q * 4;
            flare_idx.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let flare_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("car_light_flare_ib"),
            size: (flare_idx.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        flare_ib
            .slice(..)
            .get_mapped_range_mut()
            .copy_from_slice(bytemuck::cast_slice(&flare_idx));
        flare_ib.unmap();

        Self {
            prop_vb,
            prop_ib,
            prop_draw_bg,
            prop_verts_cpu: Vec::with_capacity(MAX_DYNAMIC_PROP_BOXES * VERTS_PER_BOX),
            prop_indices_cpu: Vec::with_capacity(MAX_DYNAMIC_PROP_BOXES * INDICES_PER_BOX),
            active_prop_indices: 0,
            flare_pipeline,
            flare_vb,
            flare_ib,
            flare_verts_cpu: Vec::with_capacity(MAX_LIGHT_FLARES * 4),
            active_flare_indices: 0,
        }
    }

    /// Rebuilds the dynamic tumbling prop vertex/index buffers for the latest physics state.
    pub(crate) fn update_dynamic_props(
        &mut self,
        queue: &wgpu::Queue,
        items: &[DynamicPropRenderItem],
    ) {
        self.prop_verts_cpu.clear();
        self.prop_indices_cpu.clear();
        for item in items.iter().take(MAX_DYNAMIC_PROP_BOXES) {
            append_oriented_box(
                &mut self.prop_verts_cpu,
                &mut self.prop_indices_cpu,
                item.model_matrix,
                item.half_extents,
                item.color_rgb,
            );
        }
        self.active_prop_indices = self.prop_indices_cpu.len() as u32;
        if !self.prop_verts_cpu.is_empty() {
            queue.write_buffer(&self.prop_vb, 0, bytemuck::cast_slice(&self.prop_verts_cpu));
            queue.write_buffer(
                &self.prop_ib,
                0,
                bytemuck::cast_slice(&self.prop_indices_cpu),
            );
        }
    }

    /// Rebuilds camera-facing additive car light flare quads (`HedgeHog3D.dll!0x10016fd0`) plus
    /// vertically stretched wet-road light reflection flares (`HedgeHog3D.dll!0x10018670`).
    ///
    /// Provenance: hedgehog3d_dll:0x10016fd0, hedgehog3d_dll:0x10018670
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_light_flares(
        &mut self,
        queue: &wgpu::Queue,
        camera: &Camera,
        car_body_mat: Mat4,
        flares: &[CarLightFlareDef],
        lights: VehicleLightState,
        panel_detached: [bool; 7],
        wetness: f32,
    ) {
        self.flare_verts_cpu.clear();
        let cam_fwd = camera.forward();
        let cam_right = Vec3::Y.cross(cam_fwd).normalize_or(Vec3::X);
        let cam_up = cam_fwd.cross(cam_right).normalize_or(Vec3::Y);
        let car_ground_y = car_body_mat.w_axis.y;
        let mut count = 0usize;

        for flare in flares {
            if count >= MAX_LIGHT_FLARES {
                break;
            }
            if !lights.is_kind_on(flare.kind) {
                continue;
            }
            // Hide front/rear bumper flares if that bumper detached.
            if flare.kind == CarLightKind::Headlight
                && panel_detached[SgcDetachablePanelKind::FrontBumper.index()]
            {
                continue;
            }
            let world_pos = car_body_mat.transform_point3(Vec3::from(flare.pos));
            // Pull flare 6 cm toward camera so it sits cleanly in front of the lamp glass without Z-fighting.
            let to_cam = (camera.eye - world_pos).normalize_or(Vec3::Y);
            let center = world_pos + to_cam * 0.06;
            let half = flare.size.clamp(0.08, 0.55);
            let r_vec = cam_right * half;
            let u_vec = cam_up * half;
            let alpha = match flare.kind {
                CarLightKind::Brake => 1.35,
                CarLightKind::Headlight => 1.45,
                CarLightKind::Reverse => 1.15,
                CarLightKind::Taillight => 0.85,
                CarLightKind::LightGlass => continue,
            };
            let col = [
                flare.color_rgb[0],
                flare.color_rgb[1],
                flare.color_rgb[2],
                alpha,
            ];
            let corners = [
                (center - r_vec - u_vec, [0.0, 1.0]),
                (center + r_vec - u_vec, [1.0, 1.0]),
                (center + r_vec + u_vec, [1.0, 0.0]),
                (center - r_vec + u_vec, [0.0, 0.0]),
            ];
            for (p, uv) in corners {
                self.flare_verts_cpu.push(FlareVertex {
                    position: p.to_array(),
                    uv,
                    color: col,
                });
            }
            count += 1;

            // Wet-road vertical reflection streak mirrored across road plane (`HedgeHog3D.dll!0x10018670`:
            // `refl = p - 2*h*Y`, lower stretch proportional to `cam_dist * 0.3`).
            if wetness > 0.25 && count < MAX_LIGHT_FLARES {
                let h_above = (world_pos.y - car_ground_y).clamp(0.15, 1.6);
                let cam_dist = (camera.eye - world_pos).length();
                let stretch = (cam_dist * 0.12).clamp(0.28, 1.35);
                let ground_pt = Vec3::new(world_pos.x, car_ground_y + 0.04, world_pos.z);
                let refl_center = ground_pt + to_cam * 0.10 - Vec3::Y * (h_above * 0.12);
                let rx = cam_right * (half * 0.85);
                let ry = Vec3::Y * (stretch * 0.45);
                let refl_alpha = alpha * wetness * 0.36;
                let rcol = [
                    flare.color_rgb[0],
                    flare.color_rgb[1],
                    flare.color_rgb[2],
                    refl_alpha,
                ];
                let r_corners = [
                    (refl_center - rx - ry, [0.0, 1.0]),
                    (refl_center + rx - ry, [1.0, 1.0]),
                    (refl_center + rx + ry * 0.35, [1.0, 0.0]),
                    (refl_center - rx + ry * 0.35, [0.0, 0.0]),
                ];
                for (p, uv) in r_corners {
                    self.flare_verts_cpu.push(FlareVertex {
                        position: p.to_array(),
                        uv,
                        color: rcol,
                    });
                }
                count += 1;
            }
        }
        self.active_flare_indices = (count * 6) as u32;
        if !self.flare_verts_cpu.is_empty() {
            queue.write_buffer(
                &self.flare_vb,
                0,
                bytemuck::cast_slice(&self.flare_verts_cpu),
            );
        }
    }

    pub(crate) fn draw_dynamic_props<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        opaque_pipeline: &'a wgpu::RenderPipeline,
        frame_bg: &'a wgpu::BindGroup,
        white_tex_bg: &'a wgpu::BindGroup,
    ) {
        if self.active_prop_indices == 0 {
            return;
        }
        pass.set_pipeline(opaque_pipeline);
        pass.set_bind_group(0, frame_bg, &[]);
        pass.set_bind_group(1, white_tex_bg, &[]);
        pass.set_bind_group(2, &self.prop_draw_bg, &[0]);
        pass.set_vertex_buffer(0, self.prop_vb.slice(..));
        pass.set_index_buffer(self.prop_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.active_prop_indices, 0, 0..1);
    }

    pub(crate) fn draw_light_flares<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        shadow_frame_bg: &'a wgpu::BindGroup,
    ) {
        if self.active_flare_indices == 0 {
            return;
        }
        pass.set_pipeline(&self.flare_pipeline);
        pass.set_bind_group(0, shadow_frame_bg, &[]);
        pass.set_vertex_buffer(0, self.flare_vb.slice(..));
        pass.set_index_buffer(self.flare_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.active_flare_indices, 0, 0..1);
    }

    #[must_use]
    pub(crate) const fn active_prop_count(&self) -> usize {
        (self.active_prop_indices as usize) / INDICES_PER_BOX
    }

    #[must_use]
    pub(crate) const fn active_flare_count(&self) -> usize {
        (self.active_flare_indices as usize) / 6
    }
}

fn append_oriented_box(
    verts: &mut Vec<GpuVertex>,
    indices: &mut Vec<u32>,
    model: Mat4,
    he: Vec3,
    rgb: [f32; 3],
) {
    let base = verts.len() as u32;
    let hx = he.x.max(0.03);
    let hy = he.y.max(0.03);
    let hz = he.z.max(0.03);
    let nmat = Mat3::from_mat4(model);

    // 6 faces in LH CW front-face order: (normal, 4 corners)
    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        ([0.0, 1.0, 0.0], [[-hx, hy, -hz], [-hx, hy, hz], [hx, hy, hz], [hx, hy, -hz]]),
        ([0.0, -1.0, 0.0], [[-hx, -hy, hz], [-hx, -hy, -hz], [hx, -hy, -hz], [hx, -hy, hz]]),
        ([1.0, 0.0, 0.0], [[hx, -hy, -hz], [hx, hy, -hz], [hx, hy, hz], [hx, -hy, hz]]),
        ([-1.0, 0.0, 0.0], [[-hx, -hy, hz], [-hx, hy, hz], [-hx, hy, -hz], [-hx, -hy, -hz]]),
        ([0.0, 0.0, 1.0], [[hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz], [-hx, -hy, hz]]),
        ([0.0, 0.0, -1.0], [[-hx, -hy, -hz], [-hx, hy, -hz], [hx, hy, -hz], [hx, -hy, -hz]]),
    ];

    let color = [rgb[0], rgb[1], rgb[2], 1.0];
    for (fi, (n_loc, corners)) in faces.iter().enumerate() {
        let wn = nmat.mul_vec3(Vec3::from(*n_loc)).normalize_or(Vec3::Y).to_array();
        let fbase = base + (fi as u32) * 4;
        for c in corners {
            let wp = model.transform_point3(Vec3::from(*c)).to_array();
            verts.push(GpuVertex {
                position: wp,
                normal: wn,
                color,
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
            });
        }
        indices.extend_from_slice(&[fbase, fbase + 1, fbase + 2, fbase, fbase + 2, fbase + 3]);
    }
}
