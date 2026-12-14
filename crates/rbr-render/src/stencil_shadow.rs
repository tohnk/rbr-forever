//! Retail `HedgeHog3D.dll` car stencil shadow volume extrusion and multiplicative shadow-quad
//! compositor (`CHH_ShadowGeometry`, `0x1003f690`, `0x10040df0`, `0x10041810`, `0x100682b0`,
//! `0x10068a40`, `0x1006ada0`).
//!
//! Direct disassembly of `HedgeHog3D.dll!0x10040df0` proves retail does **not** extract silhouette
//! edges (legacy `0x1003ffd0` is dead with 0 PE references). Instead, every lit triangle
//! (`dot(face_normal, L_local) <= 0.0`, where `L_world = -sun_dir_world`) is extruded along
//! `L_local * 20.0` (`CHH_Car+0x1b4 = 20.0f`) into a 6-vertex, 7-triangle open-bottom triangular
//! prism (front cap + 3 side quads, no back cap) rendered in 2-pass Z-pass stencil (`INCRSAT`
//! front-faces then `DECRSAT` back-faces) followed by a fullscreen multiplicative shadow quad
//! where `0 < stencil` (`CompareFunction::Less` with `ref = 0`, resetting stencil to `0`).
//!
//! Provenance: hedgehog3d_dll:0x10015820, hedgehog3d_dll:0x1003f690, hedgehog3d_dll:0x1003ff50, hedgehog3d_dll:0x10040df0, hedgehog3d_dll:0x10041810, hedgehog3d_dll:0x100682b0, hedgehog3d_dll:0x10068a40, hedgehog3d_dll:0x1006ada0

use glam::{Mat3, Mat4, Vec3};

use crate::scene::{CarShadowVolumeMesh, MAX_MODEL_SLOTS};

/// Exact retail extrusion length in meters (`CHH_Car+0x1b4`, initialized from `0x101b43a8 = 20.0f`
/// in `HedgeHog3D.dll!0x10014a0a`; `SetShadowExtrusionLength` `0x10015810` has 0 callers).
pub const RETAIL_SHADOW_EXTRUSION_LENGTH_M: f32 = 20.0;

/// Minimum `Car_Shadow_Alpha` that produces a `< 255` multiplicative `TFACTOR` byte
/// (`round((1 - a) * 255) < 255` iff `a > 1/510`).
pub const MIN_VISIBLE_CAR_SHADOW_ALPHA: f32 = 1.0 / 510.0;

/// Vertices emitted per extruded lit triangle (3 base + 3 extruded).
pub const PRISM_VERTS_PER_LIT_FACE: usize = 6;

/// Indices emitted per extruded lit triangle (1 front cap + 3 side quads = 7 triangles = 21 indices).
pub const PRISM_INDICES_PER_LIT_FACE: usize = 21;

/// Exact LH CW outward index template for one 6-vertex, 7-triangle open-bottom prism
/// (`HedgeHog3D.dll!0x10041810`): front cap `(0,1,2)` + 3 side quads, no back cap.
pub const PRISM_INDEX_TEMPLATE: [u32; PRISM_INDICES_PER_LIT_FACE] = [
    0, 1, 2, // front cap
    0, 4, 1, // side quad 0->1 tri A
    0, 3, 4, // side quad 0->1 tri B
    1, 5, 2, // side quad 1->2 tri A
    1, 4, 5, // side quad 1->2 tri B
    2, 3, 0, // side quad 2->0 tri A
    2, 5, 3, // side quad 2->0 tri B
];

const INITIAL_PRISM_CAPACITY: usize = 4_096;

/// Extrudes all lit triangles across `meshes` into world-space 6-vertex open-bottom prisms
/// (`HedgeHog3D.dll!0x10015820` -> `0x10040df0`).
///
/// Returns the total number of lit triangles extruded (`out_verts.len() == lit_faces * 6`).
///
/// Provenance: hedgehog3d_dll:0x10015820, hedgehog3d_dll:0x10040df0
pub fn build_stencil_shadow_prisms(
    meshes: &[CarShadowVolumeMesh],
    models: &[Mat4; MAX_MODEL_SLOTS],
    sun_dir_world: Vec3,
    extrusion_len_m: f32,
    out_verts: &mut Vec<[f32; 3]>,
) -> u32 {
    out_verts.clear();
    if meshes.is_empty() || !extrusion_len_m.is_finite() || extrusion_len_m <= 0.0 {
        return 0;
    }
    // Retail `0x1006ae7a..0x1006aeb9`: `L_world = -sun_dir_world` (points FROM sun toward ground).
    let sun_unit = if sun_dir_world.is_finite() && sun_dir_world.length_squared() > 1e-12 {
        sun_dir_world.normalize()
    } else {
        Vec3::Y
    };
    let l_world = -sun_unit;

    let mut lit_faces: u32 = 0;
    for mesh in meshes {
        let slot = mesh.transform_slot as usize;
        if slot >= MAX_MODEL_SLOTS || mesh.vertices.is_empty() || mesh.faces.is_empty() {
            continue;
        }
        let model = models[slot];
        // Hidden/inactive slots (e.g. hidden detachable panel) carry `Mat4::ZERO`.
        if model == Mat4::ZERO || !model.is_finite() {
            continue;
        }
        let m3 = Mat3::from_mat4(model);
        let det = m3.determinant();
        if !det.is_finite() || det.abs() <= 1e-8 {
            continue;
        }
        let inv_m3 = m3.inverse();
        // Retail `0x10040e67..0x10040f08`: transform light direction by 3×3 inverse linear matrix
        // (no translation), then normalize (zero vector if degenerate).
        let l_raw = inv_m3.mul_vec3(l_world);
        let l_len = l_raw.length();
        let l_local = if l_len.is_finite() && l_len > 0.0 {
            l_raw / l_len
        } else {
            Vec3::ZERO
        };
        let extrude_local = l_local * extrusion_len_m;

        for face in &mesh.faces {
            let n = Vec3::from(face.normal);
            // Exact retail `0x100410a3`: inclusive `dot(N_face, L_local) <= 0.0f`.
            if n.dot(l_local) <= 0.0 {
                let [i0, i1, i2] = face.vertices;
                let (Some(&p0), Some(&p1), Some(&p2)) = (
                    mesh.vertices.get(i0 as usize),
                    mesh.vertices.get(i1 as usize),
                    mesh.vertices.get(i2 as usize),
                ) else {
                    continue;
                };
                let v0 = Vec3::from(p0);
                let v1 = Vec3::from(p1);
                let v2 = Vec3::from(p2);
                let w0 = model.transform_point3(v0);
                let w1 = model.transform_point3(v1);
                let w2 = model.transform_point3(v2);
                let w3 = model.transform_point3(v0 + extrude_local);
                let w4 = model.transform_point3(v1 + extrude_local);
                let w5 = model.transform_point3(v2 + extrude_local);
                if !(w0.is_finite()
                    && w1.is_finite()
                    && w2.is_finite()
                    && w3.is_finite()
                    && w4.is_finite()
                    && w5.is_finite())
                {
                    continue;
                }
                out_verts.push(w0.to_array());
                out_verts.push(w1.to_array());
                out_verts.push(w2.to_array());
                out_verts.push(w3.to_array());
                out_verts.push(w4.to_array());
                out_verts.push(w5.to_array());
                lit_faces = lit_faces.saturating_add(1);
            }
        }
    }
    lit_faces
}

/// GPU pipelines and auto-growing dynamic VB / static `u32` IB for retail car stencil shadows.
pub(crate) struct StencilShadowRenderer {
    volume_pass1_pipeline: wgpu::RenderPipeline,
    volume_pass2_pipeline: wgpu::RenderPipeline,
    shadow_quad_pipeline: wgpu::RenderPipeline,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    prism_capacity: usize,
    active_index_count: u32,
    cpu_verts: Vec<[f32; 3]>,
}

impl StencilShadowRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        frame_bgl: &wgpu::BindGroupLayout,
        color_format: wgpu::TextureFormat,
        depth_stencil_format: wgpu::TextureFormat,
        msaa_samples: u32,
    ) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("stencil_shadow_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("stencil_shadow.wgsl").into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("stencil_shadow_layout"),
            bind_group_layouts: &[Some(frame_bgl)],
            immediate_size: 0,
        });
        let pos_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<[f32; 3]>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[wgpu::VertexAttribute {
                offset: 0,
                shader_location: 0,
                format: wgpu::VertexFormat::Float32x3,
            }],
        };

        let make_volume_pipeline = |label: &str,
                                    cull_mode: wgpu::Face,
                                    stencil_front: wgpu::StencilFaceState,
                                    stencil_back: wgpu::StencilFaceState| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_volume"),
                    buffers: &[Some(pos_layout.clone())],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_volume"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_format,
                        blend: None,
                        write_mask: wgpu::ColorWrites::empty(),
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Cw,
                    cull_mode: Some(cull_mode),
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_stencil_format,
                    depth_write_enabled: Some(false),
                    // Retail D3D9 `ZFUNC = LESSEQUAL (4)` translated to reversed-Z `GreaterEqual`.
                    depth_compare: Some(wgpu::CompareFunction::GreaterEqual),
                    stencil: wgpu::StencilState {
                        front: stencil_front,
                        back: stencil_back,
                        read_mask: 0xFF,
                        write_mask: 0xFF,
                    },
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: msaa_samples,
                    ..Default::default()
                },
                multiview_mask: None,
                cache: None,
            })
        };

        // Pass 1 (`[CHH_ShadowGeometry+0x160]`, `0x1003f851`, `0x10041415`):
        // Draw CW front faces (`cull_mode = Back`), `STENCILPASS = INCRSAT (IncrementClamp)`.
        let volume_pass1_pipeline = make_volume_pipeline(
            "stencil_shadow_volume_pass1_pipeline",
            wgpu::Face::Back,
            wgpu::StencilFaceState {
                compare: wgpu::CompareFunction::Always,
                fail_op: wgpu::StencilOperation::Keep,
                depth_fail_op: wgpu::StencilOperation::Keep,
                pass_op: wgpu::StencilOperation::IncrementClamp,
            },
            wgpu::StencilFaceState::IGNORE,
        );

        // Pass 2 (`[CHH_ShadowGeometry+0x164]`, `0x1003f8af`, `0x1004155c`):
        // Draw CCW back faces (`cull_mode = Front`), `STENCILPASS = DECRSAT (DecrementClamp)`.
        let volume_pass2_pipeline = make_volume_pipeline(
            "stencil_shadow_volume_pass2_pipeline",
            wgpu::Face::Front,
            wgpu::StencilFaceState::IGNORE,
            wgpu::StencilFaceState {
                compare: wgpu::CompareFunction::Always,
                fail_op: wgpu::StencilOperation::Keep,
                depth_fail_op: wgpu::StencilOperation::Keep,
                pass_op: wgpu::StencilOperation::DecrementClamp,
            },
        );

        // Shadow Quad (`[scene+0x26c]`, `0x100682b0`, `0x10068a40`):
        // Fullscreen multiplicative quad where `0 < stencil` (`CompareFunction::Less` with ref=0),
        // atomically clearing stencil back to `0` (`pass_op: Zero`) for multi-view safety.
        let quad_stencil_face = wgpu::StencilFaceState {
            compare: wgpu::CompareFunction::Less,
            fail_op: wgpu::StencilOperation::Keep,
            depth_fail_op: wgpu::StencilOperation::Keep,
            pass_op: wgpu::StencilOperation::Zero,
        };
        let shadow_quad_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("stencil_shadow_quad_pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_quad"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_quad"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::Dst,
                            dst_factor: wgpu::BlendFactor::Zero,
                            operation: wgpu::BlendOperation::Add,
                        },
                        alpha: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::Zero,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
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
                format: depth_stencil_format,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: wgpu::StencilState {
                    front: quad_stencil_face,
                    back: quad_stencil_face,
                    read_mask: 0xFF,
                    write_mask: 0xFF,
                },
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: msaa_samples,
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });

        let (vertex_buffer, index_buffer) = allocate_prism_buffers(device, INITIAL_PRISM_CAPACITY);

        Self {
            volume_pass1_pipeline,
            volume_pass2_pipeline,
            shadow_quad_pipeline,
            vertex_buffer,
            index_buffer,
            prism_capacity: INITIAL_PRISM_CAPACITY,
            active_index_count: 0,
            cpu_verts: Vec::with_capacity(INITIAL_PRISM_CAPACITY * PRISM_VERTS_PER_LIT_FACE),
        }
    }

    pub(crate) fn clear(&mut self) {
        self.active_index_count = 0;
        self.cpu_verts.clear();
    }

    /// Extrudes and uploads the current frame's world-space shadow-volume prisms once per frame
    /// (shared across all Triples/VR views).
    pub(crate) fn upload_frame(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        meshes: &[CarShadowVolumeMesh],
        models: &[Mat4; MAX_MODEL_SLOTS],
        sun_dir_world: Vec3,
    ) {
        let lit_faces = build_stencil_shadow_prisms(
            meshes,
            models,
            sun_dir_world,
            RETAIL_SHADOW_EXTRUSION_LENGTH_M,
            &mut self.cpu_verts,
        ) as usize;
        if lit_faces == 0 {
            self.active_index_count = 0;
            return;
        }
        if lit_faces > self.prism_capacity {
            let new_cap = lit_faces.next_power_of_two().max(INITIAL_PRISM_CAPACITY);
            let (vb, ib) = allocate_prism_buffers(device, new_cap);
            self.vertex_buffer = vb;
            self.index_buffer = ib;
            self.prism_capacity = new_cap;
        }
        queue.write_buffer(&self.vertex_buffer, 0, bytemuck::cast_slice(&self.cpu_verts));
        self.active_index_count = (lit_faces * PRISM_INDICES_PER_LIT_FACE) as u32;
    }

    /// Issues the exact retail 2-pass Z-pass stencil volume + fullscreen multiplicative shadow
    /// quad inside the active render pass (respecting the current viewport & scissor rect).
    /// Returns `true` when 3 draws were submitted.
    pub(crate) fn draw<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        frame_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if self.active_index_count == 0 {
            return false;
        }
        pass.set_bind_group(0, frame_bg, &[]);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

        // Pass 1: front-facing CW prism faces -> `INCRSAT`.
        pass.set_pipeline(&self.volume_pass1_pipeline);
        pass.draw_indexed(0..self.active_index_count, 0, 0..1);

        // Pass 2: back-facing CCW prism faces -> `DECRSAT`.
        pass.set_pipeline(&self.volume_pass2_pipeline);
        pass.draw_indexed(0..self.active_index_count, 0, 0..1);

        // Shadow quad: multiply where `0 < stencil` and clear stencil to `0`.
        pass.set_pipeline(&self.shadow_quad_pipeline);
        pass.set_stencil_reference(0);
        pass.draw(0..3, 0..1);
        true
    }
}

fn allocate_prism_buffers(
    device: &wgpu::Device,
    prism_capacity: usize,
) -> (wgpu::Buffer, wgpu::Buffer) {
    let vb_bytes =
        (prism_capacity * PRISM_VERTS_PER_LIT_FACE * std::mem::size_of::<[f32; 3]>()) as u64;
    let vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("stencil_shadow_vb"),
        size: vb_bytes.max(16),
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let mut indices = Vec::with_capacity(prism_capacity * PRISM_INDICES_PER_LIT_FACE);
    for i in 0..prism_capacity as u32 {
        let base = i * PRISM_VERTS_PER_LIT_FACE as u32;
        for &t in &PRISM_INDEX_TEMPLATE {
            indices.push(base + t);
        }
    }
    let index_buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("stencil_shadow_ib"),
        size: (indices.len() * std::mem::size_of::<u32>()) as u64,
        usage: wgpu::BufferUsages::INDEX,
        mapped_at_creation: true,
    });
    index_buffer
        .slice(..)
        .get_mapped_range_mut()
        .expect("mapped stencil shadow IB")
        .copy_from_slice(bytemuck::cast_slice(&indices));
    index_buffer.unmap();
    (vertex_buffer, index_buffer)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::CarShadowFace;

    #[test]
    fn stencil_prism_extrusion_matches_retail_0x10040df0_winding_facing_and_slots() {
        // Horizontal roof triangle in LH Y-up (`+X` right, `+Y` up, `+Z` forward):
        // CW from above -> outward normal `(0, +1, 0)`.
        let mesh = CarShadowVolumeMesh {
            name: "s_e_body".to_string(),
            transform_slot: 1,
            vertices: vec![[0.0, 1.0, 0.0], [0.0, 1.0, 1.0], [1.0, 1.0, 0.0]],
            faces: vec![
                // Lit face (+Y normal, dot(N, L=-Y) = -1.0 <= 0.0)
                CarShadowFace {
                    vertices: [0, 1, 2],
                    normal: [0.0, 1.0, 0.0],
                },
                // Back-facing face (-Y normal, dot(N, L=-Y) = +1.0 > 0.0 -> skipped)
                CarShadowFace {
                    vertices: [0, 2, 1],
                    normal: [0.0, -1.0, 0.0],
                },
                // Grazing face (+X normal, dot(N, L=-Y) = 0.0 <= 0.0 -> inclusive!)
                CarShadowFace {
                    vertices: [0, 1, 2],
                    normal: [1.0, 0.0, 0.0],
                },
            ],
        };
        let hidden_panel = CarShadowVolumeMesh {
            name: "s_bonnet".to_string(),
            transform_slot: 12,
            vertices: vec![[0.0, 1.0, 0.0], [0.0, 1.0, 1.0], [1.0, 1.0, 0.0]],
            faces: vec![CarShadowFace {
                vertices: [0, 1, 2],
                normal: [0.0, 1.0, 0.0],
            }],
        };
        let mut models = [Mat4::IDENTITY; MAX_MODEL_SLOTS];
        models[1] = Mat4::from_translation(Vec3::new(10.0, 0.0, 5.0));
        models[12] = Mat4::ZERO; // hidden/detached panel must be skipped cleanly

        let mut verts = Vec::new();
        let lit = build_stencil_shadow_prisms(
            &[mesh, hidden_panel],
            &models,
            Vec3::Y, // sun overhead -> L_world = (0, -1, 0)
            RETAIL_SHADOW_EXTRUSION_LENGTH_M,
            &mut verts,
        );
        // 2 lit faces from `s_e_body` (lit + grazing inclusive), 0 from zeroed `s_bonnet`.
        assert_eq!(lit, 2);
        assert_eq!(verts.len(), 12);

        // Verify all 7 prism triangles have outward-pointing LH CW normals `(pB - pA) x (pC - pA)`
        // relative to prism interior centroid!
        let p: [Vec3; 6] = std::array::from_fn(|i| Vec3::from(verts[i]));
        assert!((p[0] - Vec3::new(10.0, 1.0, 5.0)).length() < 1e-5);
        assert!((p[3] - Vec3::new(10.0, 1.0 - RETAIL_SHADOW_EXTRUSION_LENGTH_M, 5.0)).length() < 1e-5);
        let center = (p[0] + p[1] + p[2] + p[3] + p[4] + p[5]) / 6.0;
        for tri in PRISM_INDEX_TEMPLATE.as_chunks::<3>().0 {
            let a = p[tri[0] as usize];
            let b = p[tri[1] as usize];
            let c = p[tri[2] as usize];
            let n_cw = (b - a).cross(c - a);
            let tri_c = (a + b + c) / 3.0;
            assert!(
                n_cw.dot(tri_c - center) > 0.0,
                "prism tri {tri:?} must point outward in LH CW, got n={n_cw:?}"
            );
        }
    }
}
