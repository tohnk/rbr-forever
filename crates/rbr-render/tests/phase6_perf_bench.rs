//! Phase 6 Track 3 Bundle B repeatable performance benchmark & deterministic regression-gate suite.
//!
//! All assertions are **100% deterministic** (structural counts, vertex/draw/state-switch budgets,
//! cache hit/miss/eviction invariants, pipeline reuse counts, and baked-vs-instanced / reload pixel
//! parity) so `cargo test --workspace --release` never flakes on busy machines.
//!
//! Run with opt-in full timing readout (1280x720, 30 frames, MSAA 4x & 1x):
//! ```text
//! RBR_PERF_FULL=1 cargo test --release -p rbr-render --test phase6_perf_bench -- --nocapture
//! ```

use std::collections::{BTreeSet, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Instant;

use glam::{Mat4, Quat, Vec3};
use rbr_render::scene::TextureAsset;
use rbr_render::{
    AssetCache, BtbShaderMode, Camera, CameraPreset, CarLoadOptions, DEFAULT_MAX_CACHE_BYTES,
    DrawSurface, DynamicPropRenderItem, EffectSurfaceKind, GpuInstance, GpuVertex,
    InstancedDrawGroup, LoadingOverlayState, LodClass, RenderError, RenderLayer, Renderer,
    RendererConfig, SceneData, StageLoadOptions, StartClockDisplayState, StaticInstance, TyreKind,
    VehicleLightState, WheelEffectInput, WindscreenOverlayInput, load_car_into_scene,
    load_car_into_scene_with_cache, load_stage, load_stage_with_cache,
    spawn_stage_start_marshals_with_cache,
};

fn game_root() -> Option<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir
        .parent()?
        .parent()?
        .join("out")
        .join("rbr_game");
    root.is_dir().then_some(root)
}

fn texture_fingerprint(tex: &TextureAsset) -> (u32, u32, u64) {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut mix = |bytes: &[u8]| {
        for &b in bytes.iter().take(4096) {
            hash ^= u64::from(b);
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
        hash ^= bytes.len() as u64;
    };
    match tex {
        TextureAsset::Dds { image, .. } => {
            if let Some(m0) = image.mips.first() {
                mix(&m0.data);
            }
            (image.width, image.height, hash)
        }
        TextureAsset::SharedDds { image, .. } => {
            if let Some(m0) = image.mips.first() {
                mix(&m0.data);
            }
            (image.width, image.height, hash)
        }
        TextureAsset::Rgba8 {
            width,
            height,
            data,
            ..
        } => {
            mix(data);
            (*width, *height, hash)
        }
        TextureAsset::SharedRgba8Mips { mips, .. } => {
            if let Some(m0) = mips.first() {
                mix(&m0.data);
                (m0.width, m0.height, hash)
            } else {
                (0, 0, hash)
            }
        }
    }
}

fn count_diff_pixels(a: &[u8], b: &[u8], tol: u8) -> usize {
    assert_eq!(a.len(), b.len());
    let mut diffs = 0usize;
    for (pa, pb) in a.as_chunks::<4>().0.iter().zip(b.as_chunks::<4>().0.iter()) {
        if pa[0].abs_diff(pb[0]) > tol
            || pa[1].abs_diff(pb[1]) > tol
            || pa[2].abs_diff(pb[2]) > tol
            || pa[3].abs_diff(pb[3]) > tol
        {
            diffs += 1;
        }
    }
    diffs
}

fn distinct_quantized_rgb(rgba: &[u8]) -> usize {
    let mut set: HashSet<[u8; 3]> = HashSet::new();
    for px in rgba.as_chunks::<4>().0 {
        set.insert([px[0] >> 3, px[1] >> 3, px[2] >> 3]);
    }
    set.len()
}

fn make_vertex(pos: [f32; 3], normal: [f32; 3], color: [f32; 4], uv: [f32; 2]) -> GpuVertex {
    GpuVertex {
        position: pos,
        normal,
        color,
        uv0: uv,
        uv1: uv,
        uv2: uv,
        uv3: uv,
        weights: [0.0; 2],
    }
}

/// Returns a unit cube centered at origin with outward normals and UVs.
fn unit_cube_mesh() -> (Vec<GpuVertex>, Vec<u32>) {
    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        // +Z
        (
            [0.0, 0.0, 1.0],
            [
                [-0.5, -0.5, 0.5],
                [0.5, -0.5, 0.5],
                [0.5, 0.5, 0.5],
                [-0.5, 0.5, 0.5],
            ],
        ),
        // -Z
        (
            [0.0, 0.0, -1.0],
            [
                [0.5, -0.5, -0.5],
                [-0.5, -0.5, -0.5],
                [-0.5, 0.5, -0.5],
                [0.5, 0.5, -0.5],
            ],
        ),
        // +X
        (
            [1.0, 0.0, 0.0],
            [
                [0.5, -0.5, 0.5],
                [0.5, -0.5, -0.5],
                [0.5, 0.5, -0.5],
                [0.5, 0.5, 0.5],
            ],
        ),
        // -X
        (
            [-1.0, 0.0, 0.0],
            [
                [-0.5, -0.5, -0.5],
                [-0.5, -0.5, 0.5],
                [-0.5, 0.5, 0.5],
                [-0.5, 0.5, -0.5],
            ],
        ),
        // +Y
        (
            [0.0, 1.0, 0.0],
            [
                [-0.5, 0.5, 0.5],
                [0.5, 0.5, 0.5],
                [0.5, 0.5, -0.5],
                [-0.5, 0.5, -0.5],
            ],
        ),
        // -Y
        (
            [0.0, -1.0, 0.0],
            [
                [-0.5, -0.5, -0.5],
                [0.5, -0.5, -0.5],
                [0.5, -0.5, 0.5],
                [-0.5, -0.5, 0.5],
            ],
        ),
    ];
    let uvs = [[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
    let mut verts = Vec::with_capacity(24);
    let mut inds = Vec::with_capacity(36);
    for (n, corners) in faces {
        let base = verts.len() as u32;
        for (c, uv) in corners.iter().zip(uvs.iter()) {
            verts.push(make_vertex(*c, n, [1.0, 1.0, 1.0, 1.0], *uv));
        }
        inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    (verts, inds)
}

/// Crossed double-sided foliage card mesh centered at origin.
fn foliage_card_mesh() -> (Vec<GpuVertex>, Vec<u32>) {
    let quads: [([f32; 3], [[f32; 3]; 4]); 2] = [
        (
            [0.0, 0.0, 1.0],
            [
                [-0.6, 0.0, 0.0],
                [0.6, 0.0, 0.0],
                [0.6, 1.8, 0.0],
                [-0.6, 1.8, 0.0],
            ],
        ),
        (
            [1.0, 0.0, 0.0],
            [
                [0.0, 0.0, -0.6],
                [0.0, 0.0, 0.6],
                [0.0, 1.8, 0.6],
                [0.0, 1.8, -0.6],
            ],
        ),
    ];
    let uvs = [[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
    let mut verts = Vec::with_capacity(8);
    let mut inds = Vec::with_capacity(12);
    for (n, corners) in quads {
        let base = verts.len() as u32;
        for (c, uv) in corners.iter().zip(uvs.iter()) {
            verts.push(make_vertex(*c, n, [1.0, 1.0, 1.0, 1.0], *uv));
        }
        inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    (verts, inds)
}

fn transform_normal_cofactor(mat: Mat4, n: Vec3) -> Vec3 {
    let m0 = mat.x_axis.truncate();
    let m1 = mat.y_axis.truncate();
    let m2 = mat.z_axis.truncate();
    let c0 = m1.cross(m2);
    let c1 = m2.cross(m0);
    let c2 = m0.cross(m1);
    let det = m0.dot(c0);
    let n_raw = (c0 * n.x + c1 * n.y + c2 * n.z) * if det < 0.0 { -1.0 } else { 1.0 };
    let len2 = n_raw.length_squared();
    if len2 > 1e-12 {
        n_raw / len2.sqrt()
    } else {
        Vec3::Y
    }
}

fn compute_mesh_aabb(verts: &[GpuVertex], mat: Mat4) -> (Vec3, Vec3) {
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    for v in verts {
        let p = mat.transform_point3(Vec3::from(v.position));
        mn = mn.min(p);
        mx = mx.max(p);
    }
    (mn, mx)
}

fn make_cutout_checker_tex(name: &str, rgb: [u8; 3], soft_fringe: bool) -> TextureAsset {
    let size = 32u32;
    let mut data = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let cx = (x as f32 + 0.5) / size as f32 - 0.5;
            let cy = (y as f32 + 0.5) / size as f32 - 0.5;
            let r = (cx * cx + cy * cy).sqrt();
            let alpha = if soft_fringe {
                if r < 0.28 {
                    255
                } else if r < 0.44 {
                    // Smooth semi-transparent fringe (`0.15..0.55`) exercising Pass-2 Transparent!
                    let t = (0.44 - r) / (0.44 - 0.28);
                    (t * 200.0).clamp(0.0, 255.0) as u8
                } else {
                    0
                }
            } else if r < 0.38 && ((x / 4 + y / 4) % 2 == 0 || r < 0.24) {
                255
            } else {
                0
            };
            let idx = ((y * size + x) * 4) as usize;
            data[idx] = rgb[0];
            data[idx + 1] = rgb[1];
            data[idx + 2] = rgb[2];
            data[idx + 3] = alpha;
        }
    }
    TextureAsset::Rgba8 {
        name: name.to_string(),
        width: size,
        height: size,
        data,
    }
}

fn make_base_draw(
    layer: RenderLayer,
    vertex_offset: u32,
    first_index: u32,
    index_count: u32,
    tex0: usize,
) -> DrawSurface {
    DrawSurface {
        layer,
        lod: LodClass::Always,
        bounds_center: Vec3::ZERO,
        bounds_min: Vec3::splat(f32::INFINITY),
        bounds_max: Vec3::splat(f32::NEG_INFINITY),
        min_draw_dist: 0.0,
        max_draw_dist: 0.0,
        vertex_offset,
        first_index,
        index_count,
        tex0,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [0.0; 3],
        alpha_cutout: false,
        alpha_ref: 0.5,
        lit: true,
        is_sky: false,
        emissive_boost: 0.0,
        base_color: [1.0, 1.0, 1.0, 1.0],
        shininess: 16.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_rearview_mirror: false,
        is_player_car: false,
        start_clock_lamp: None,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: rbr_render::CarViewScope::Both,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        lamp_role: None,
        car_plastic_opacity: false,
        ..DrawSurface::default()
    }
}

struct SyntheticGroupSpec<'a> {
    verts: &'a [GpuVertex],
    inds: &'a [u32],
    layer: RenderLayer,
    tex0: usize,
    alpha_cutout: bool,
    has_transparent_pass: bool,
    btb_up_normal: bool,
    btb_vertex_shade: bool,
    lit: bool,
    placements: Vec<(Mat4, f32)>,
}

/// Builds an identical synthetic scene twice: `(baked_scene, instanced_scene)`.
fn build_synthetic_baked_and_instanced_scenes() -> (SceneData, SceneData) {
    let mut baked = SceneData::new();
    let mut inst = SceneData::new();

    for sc in [&mut baked, &mut inst] {
        sc.textures.push(TextureAsset::solid_rgba("ground", [120, 128, 110, 255]));
        sc.textures.push(TextureAsset::solid_rgba("opaque_box", [205, 115, 70, 255]));
        sc.textures.push(TextureAsset::solid_rgba("ds_solid", [85, 140, 200, 255]));
        sc.textures.push(make_cutout_checker_tex("cutout_leaf", [70, 165, 65], false));
        sc.textures.push(make_cutout_checker_tex("fringe_leaf", [190, 160, 60], true));

        // Ground plane + 4 identical-material static roadside markers (testing DrawUniform dedup).
        let g_voff = sc.vertices.len() as u32;
        let g_ioff = sc.indices.len() as u32;
        sc.vertices.extend_from_slice(&[
            make_vertex([-30.0, 0.0, -5.0], [0.0, 1.0, 0.0], [1.0; 4], [0.0, 0.0]),
            make_vertex([30.0, 0.0, -5.0], [0.0, 1.0, 0.0], [1.0; 4], [8.0, 0.0]),
            make_vertex([30.0, 0.0, 40.0], [0.0, 1.0, 0.0], [1.0; 4], [8.0, 8.0]),
            make_vertex([-30.0, 0.0, 40.0], [0.0, 1.0, 0.0], [1.0; 4], [0.0, 8.0]),
        ]);
        sc.indices.extend_from_slice(&[0, 2, 1, 0, 3, 2]);
        sc.draws.push(make_base_draw(RenderLayer::Opaque, g_voff, g_ioff, 6, 0));

        let (cube_v, cube_i) = unit_cube_mesh();
        for idx in 0..4 {
            let x = -5.5 + idx as f32 * 3.6;
            let mat = Mat4::from_translation(Vec3::new(x, 0.25, 4.5))
                * Mat4::from_scale(Vec3::new(0.45, 0.5, 0.45));
            let voff = sc.vertices.len() as u32;
            let ioff = sc.indices.len() as u32;
            for v in &cube_v {
                let mut wv = *v;
                wv.position = mat.transform_point3(Vec3::from(v.position)).to_array();
                wv.normal = transform_normal_cofactor(mat, Vec3::from(v.normal)).to_array();
                sc.vertices.push(wv);
            }
            sc.indices.extend_from_slice(&cube_i);
            let mut d = make_base_draw(RenderLayer::Opaque, voff, ioff, cube_i.len() as u32, 1);
            let (mn, mx) = compute_mesh_aabb(&cube_v, mat);
            d.bounds_min = mn;
            d.bounds_max = mx;
            d.bounds_center = (mn + mx) * 0.5;
            sc.draws.push(d);
        }
    }

    let (cube_v, cube_i) = unit_cube_mesh();
    let (card_v, card_i) = foliage_card_mesh();
    let sun_l = baked.atmosphere.sun_to_dir.normalize();

    let groups = [
        // 1. Opaque lit boxes: rotated + non-uniformly scaled + 2 culled (behind camera & far LODOut)
        SyntheticGroupSpec {
            verts: &cube_v,
            inds: &cube_i,
            layer: RenderLayer::Opaque,
            tex0: 1,
            alpha_cutout: false,
            has_transparent_pass: false,
            btb_up_normal: false,
            btb_vertex_shade: false,
            lit: true,
            placements: vec![
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.1, 1.8, 0.7),
                        Quat::from_rotation_y(0.45),
                        Vec3::new(-3.8, 0.9, 9.5),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(0.8, 1.3, 1.4),
                        Quat::from_euler(glam::EulerRot::YXZ, -0.6, 0.12, 0.08),
                        Vec3::new(-1.3, 0.7, 11.0),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.5, 0.9, 0.9),
                        Quat::from_rotation_y(1.1),
                        Vec3::new(1.2, 0.5, 10.5),
                    ),
                    0.0,
                ),
                // Culled: behind camera
                (Mat4::from_translation(Vec3::new(0.0, 1.0, -30.0)), 0.0),
                // Culled: beyond max_draw_dist
                (Mat4::from_translation(Vec3::new(0.0, 1.0, 28.0)), 10.0),
            ],
        },
        // 2. Double-sided solid (Cutout && !alpha_cutout) with btb_vertex_shade + mirrored det < 0!
        SyntheticGroupSpec {
            verts: &cube_v,
            inds: &cube_i,
            layer: RenderLayer::Cutout,
            tex0: 2,
            alpha_cutout: false,
            has_transparent_pass: false,
            btb_up_normal: false,
            btb_vertex_shade: true,
            lit: false,
            placements: vec![
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(-1.0, 1.6, 0.8), // det < 0 mirrored!
                        Quat::from_rotation_y(0.35),
                        Vec3::new(3.5, 0.8, 10.0),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.2, 1.4, -0.9), // det < 0 mirrored!
                        Quat::from_rotation_y(-0.8),
                        Vec3::new(5.2, 0.7, 12.5),
                    ),
                    0.0,
                ),
                // Culled: outside left frustum
                (Mat4::from_translation(Vec3::new(-60.0, 1.0, 10.0)), 0.0),
            ],
        },
        // 3. Alpha-cutout foliage cards with btb_up_normal + btb_vertex_shade + mirrored det < 0
        SyntheticGroupSpec {
            verts: &card_v,
            inds: &card_i,
            layer: RenderLayer::Cutout,
            tex0: 3,
            alpha_cutout: true,
            has_transparent_pass: false,
            btb_up_normal: true,
            btb_vertex_shade: true,
            lit: false,
            placements: vec![
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(-1.3, 1.4, 1.1),
                        Quat::from_rotation_y(0.3),
                        Vec3::new(-4.8, 0.0, 13.5),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.2, 1.6, 1.2),
                        Quat::from_rotation_y(0.95),
                        Vec3::new(-2.2, 0.0, 14.5),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.1, 1.5, -1.2),
                        Quat::from_rotation_y(-0.4),
                        Vec3::new(0.4, 0.0, 14.0),
                    ),
                    0.0,
                ),
                // Culled: beyond max_draw_dist
                (Mat4::from_translation(Vec3::new(2.0, 0.0, 32.0)), 8.0),
            ],
        },
        // 4. Cutout + Pass-2 Transparent fringe cards (btb_up_normal + btb_vertex_shade + det < 0)
        SyntheticGroupSpec {
            verts: &card_v,
            inds: &card_i,
            layer: RenderLayer::Cutout,
            tex0: 4,
            alpha_cutout: true,
            has_transparent_pass: true,
            btb_up_normal: true,
            btb_vertex_shade: true,
            lit: false,
            placements: vec![
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(-1.15, 1.5, 1.15),
                        Quat::from_rotation_y(0.5),
                        Vec3::new(2.6, 0.0, 13.5),
                    ),
                    0.0,
                ),
                (
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(1.3, 1.35, 1.0),
                        Quat::from_rotation_y(-0.7),
                        Vec3::new(4.9, 0.0, 15.0),
                    ),
                    0.0,
                ),
            ],
        },
    ];

    for g in &groups {
        // Instanced scene: ONE local-space mesh template + N StaticInstances.
        let voff = inst.vertices.len() as u32;
        let ioff = inst.indices.len() as u32;
        inst.vertices.extend_from_slice(g.verts);
        inst.indices.extend_from_slice(g.inds);
        let instances = g
            .placements
            .iter()
            .map(|&(mat, max_d)| {
                let (mn, mx) = compute_mesh_aabb(g.verts, mat);
                StaticInstance {
                    gpu: GpuInstance::from_mat4(mat),
                    bounds_min: mn,
                    bounds_max: mx,
                    min_draw_dist: 0.0,
                    max_draw_dist: max_d,
                    lod: LodClass::Always,
                    source_prop_id: None,
                }
            })
            .collect();
        inst.instanced_groups.push(InstancedDrawGroup {
            layer: g.layer,
            vertex_offset: voff,
            first_index: ioff,
            index_count: g.inds.len() as u32,
            tex0: g.tex0,
            tex1: None,
            tex2: None,
            tex3: None,
            has_second_tex: false,
            vert_lerp_blend: false,
            btb_shader_mode: BtbShaderMode::Standard,
            specular_color: [0.0; 3],
            alpha_cutout: g.alpha_cutout,
            alpha_ref: 0.5,
            has_transparent_pass: g.has_transparent_pass,
            btb_up_normal: g.btb_up_normal,
            btb_vertex_shade: g.btb_vertex_shade,
            lit: g.lit,
            base_color: [1.0, 1.0, 1.0, 1.0],
            shininess: 16.0,
            uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
            uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
            instances,
        });

        // Baked scene: per-instance world-space baked DrawSurfaces matching shader math identically.
        for &(mat, max_d) in &g.placements {
            let bvoff = baked.vertices.len() as u32;
            let bioff = baked.indices.len() as u32;
            for v in g.verts {
                let mut wv = *v;
                wv.position = mat.transform_point3(Vec3::from(v.position)).to_array();
                let wn = if g.btb_up_normal {
                    Vec3::Y
                } else {
                    transform_normal_cofactor(mat, Vec3::from(v.normal))
                };
                wv.normal = wn.to_array();
                if g.btb_vertex_shade {
                    let ndl = wn.dot(sun_l).max(0.0);
                    let hemi = wn.y * 0.5 + 0.5;
                    let shade = (0.42 + 0.42 * ndl + 0.20 * hemi).clamp(0.32, 1.0);
                    wv.color = [shade, shade, shade, v.color[3]];
                }
                baked.vertices.push(wv);
            }
            baked.indices.extend_from_slice(g.inds);
            let (mn, mx) = compute_mesh_aabb(g.verts, mat);
            let mut d = make_base_draw(g.layer, bvoff, bioff, g.inds.len() as u32, g.tex0);
            d.alpha_cutout = g.alpha_cutout;
            d.lit = g.lit;
            d.bounds_min = mn;
            d.bounds_max = mx;
            d.bounds_center = (mn + mx) * 0.5;
            d.max_draw_dist = max_d;
            baked.draws.push(d.clone());

            if g.has_transparent_pass {
                let mut td = d;
                td.layer = RenderLayer::Transparent;
                td.alpha_cutout = false;
                td.alpha_ref = 0.0;
                baked.draws.push(td);
            }
        }
    }

    (baked, inst)
}

fn build_synthetic_scene_b(game_root: Option<PathBuf>) -> SceneData {
    let mut scene = SceneData::new();
    scene.game_root = game_root;
    scene.textures.push(TextureAsset::solid_rgba("road_b", [75, 80, 95, 255]));
    scene.textures.push(TextureAsset::solid_rgba("pillar_b", [220, 185, 70, 255]));
    scene.vertices.extend_from_slice(&[
        make_vertex([-20.0, 0.0, -5.0], [0.0, 1.0, 0.0], [1.0; 4], [0.0, 0.0]),
        make_vertex([20.0, 0.0, -5.0], [0.0, 1.0, 0.0], [1.0; 4], [4.0, 0.0]),
        make_vertex([20.0, 0.0, 30.0], [0.0, 1.0, 0.0], [1.0; 4], [4.0, 4.0]),
        make_vertex([-20.0, 0.0, 30.0], [0.0, 1.0, 0.0], [1.0; 4], [0.0, 4.0]),
    ]);
    scene.indices.extend_from_slice(&[0, 2, 1, 0, 3, 2]);
    scene.draws.push(make_base_draw(RenderLayer::Opaque, 0, 0, 6, 0));

    let (cube_v, cube_i) = unit_cube_mesh();
    let voff = scene.vertices.len() as u32;
    let ioff = scene.indices.len() as u32;
    scene.vertices.extend_from_slice(&cube_v);
    scene.indices.extend_from_slice(&cube_i);
    let mut instances = Vec::new();
    for i in -2..=2 {
        let mat = Mat4::from_scale_rotation_translation(
            Vec3::new(0.8, 2.2, 0.8),
            Quat::from_rotation_y(i as f32 * 0.25),
            Vec3::new(i as f32 * 2.5, 1.1, 10.0),
        );
        let (mn, mx) = compute_mesh_aabb(&cube_v, mat);
        instances.push(StaticInstance {
            gpu: GpuInstance::from_mat4(mat),
            bounds_min: mn,
            bounds_max: mx,
            min_draw_dist: 0.0,
            max_draw_dist: 0.0,
            lod: LodClass::Always,
            source_prop_id: None,
        });
    }
    scene.instanced_groups.push(InstancedDrawGroup {
        layer: RenderLayer::Opaque,
        vertex_offset: voff,
        first_index: ioff,
        index_count: cube_i.len() as u32,
        tex0: 1,
        tex1: None,
        tex2: None,
        tex3: None,
        has_second_tex: false,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [0.0; 3],
        alpha_cutout: false,
        alpha_ref: 0.5,
        has_transparent_pass: false,
        btb_up_normal: false,
        btb_vertex_shade: false,
        lit: true,
        base_color: [1.0, 1.0, 1.0, 1.0],
        shininess: 24.0,
        uv_address_u: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        uv_address_v: rbr_formats::lbs::LbsUvAddressMode::Repeat,
        instances,
    });
    scene
}

#[test]
fn p6_perf_synthetic_instancing_sorting_hsr_and_reload_parity() {
    let (baked_scene, inst_scene) = build_synthetic_baked_and_instanced_scenes();
    let cam = Camera::look_at(Vec3::new(0.0, 3.2, -1.5), Vec3::new(0.0, 1.0, 11.0), 58.0);
    let cfg = RendererConfig {
        msaa_samples: 4,
        ..RendererConfig::default()
    };

    let mut baked_r =
        Renderer::new_headless_with_config(&baked_scene, cfg).expect("baked renderer");
    let mut inst_r =
        Renderer::new_headless_with_config(&inst_scene, cfg).expect("instanced renderer");

    let baked_rgba = baked_r
        .render_to_rgba8(320, 180, &cam)
        .expect("render baked");
    let inst_rgba = inst_r
        .render_to_rgba8(320, 180, &cam)
        .expect("render instanced");

    // 1. Baked vs instanced pixel parity (rotations, non-uniform scale, mirrored det<0, HSR cutout,
    //    Pass-2 transparent fringe, btb_up_normal, btb_vertex_shade, 3-cascade CSM shadows).
    let diff_px = count_diff_pixels(&baked_rgba, &inst_rgba, 2);
    let total_px = 320 * 180;
    let diff_pct = (diff_px as f64 / total_px as f64) * 100.0;
    assert!(
        diff_pct <= 0.05,
        "baked vs instanced pixel parity failed: {diff_px}/{total_px} ({diff_pct:.4}% > 0.05%)"
    );

    // 2. Deterministic state-switch & culling gates.
    let stats = inst_r.last_frame_stats();
    assert!(
        stats.unique_draw_uniforms < stats.total_draws,
        "expected DrawUniform dedup (unique={} total={})",
        stats.unique_draw_uniforms,
        stats.total_draws
    );
    assert!(
        stats.instanced_draws_submitted >= 4,
        "expected >=4 instanced draws, got {}",
        stats.instanced_draws_submitted
    );
    assert!(
        stats.instances_submitted > stats.instanced_draws_submitted,
        "expected instances_submitted ({}) > instanced_draws_submitted ({})",
        stats.instances_submitted,
        stats.instanced_draws_submitted
    );
    assert!(
        stats.instances_culled >= 4,
        "expected >=4 culled instances (out-of-frustum + max_draw_dist), got {}",
        stats.instances_culled
    );
    let shadow_inst_total: usize = stats.shadow_instanced_draws.iter().sum();
    assert!(
        shadow_inst_total >= 1,
        "expected instanced shadow draws >= 1, got {:?}",
        stats.shadow_instanced_draws
    );
    assert!(
        stats.pipeline_switches <= 20,
        "pipeline_switches {} exceeded bound 20",
        stats.pipeline_switches
    );
    let shadow_draws_total: usize = stats.shadow_cascade_draws.iter().sum();
    assert!(shadow_draws_total > 0, "expected shadow draws > 0");
    assert!(
        stats.shadow_bind_group_switches < shadow_draws_total * 2,
        "expected shadow_bind_group_switches ({}) < 2 * shadow_draws ({})",
        stats.shadow_bind_group_switches,
        shadow_draws_total * 2
    );

    // 3. Zero-pipeline-rebuild & zero-stale-state `reload_scene` gate (incl. lazy game_root atlas).
    let compiled_before = inst_r.pipelines_compiled();
    assert!(compiled_before >= 29, "unexpected compiled pipeline count: {compiled_before}");
    assert_eq!(inst_r.pipelines_reused(), 0);
    assert_eq!(inst_r.scene_reloads(), 0);
    assert_eq!(inst_r.game_root_atlas_uploads(), 0);

    // Dirty every transient state knob before reloading.
    let mut knocked = BTreeSet::new();
    knocked.insert(7);
    knocked.insert(42);
    inst_r.set_knocked_props(&knocked);
    inst_r.set_vehicle_lights(VehicleLightState {
        brake: true,
        reverse: true,
        headlights: true,
    });
    inst_r.set_start_clock_state(StartClockDisplayState {
        active: true,
        minutes: 0,
        seconds: 3,
        centiseconds: 25,
        green_light: false,
    });
    inst_r.set_night_dusk(0.85);
    inst_r.set_loading(Some(LoadingOverlayState {
        mode_label: "LOADING".to_string(),
        stage_name: "STALE STAGE".to_string(),
        car_name: "STALE CAR".to_string(),
        condition_label: "WET".to_string(),
        phase_label: "WORKING".to_string(),
        tip_text: "TIP".to_string(),
        progress_01: 0.5,
        cancellable: true,
        elapsed_s: 1.5,
    }));
    for step in 0..4 {
        let z = 6.0 + step as f32 * 0.8;
        let wheel_fx = [WheelEffectInput {
            grounded: true,
            contact_pos: Vec3::new(0.0, 0.0, z),
            contact_normal: Vec3::Y,
            spray_origin: Vec3::new(0.0, 0.25, z),
            velocity: Vec3::new(0.0, 0.0, 22.0),
            slip_ratio: 0.75,
            slip_angle: 0.28,
            normal_load: 3500.0,
            tyre_width: 0.24,
            surface: EffectSurfaceKind::Gravel,
            water_depth_m: 0.0,
            ..Default::default()
        }; 4];
        inst_r.update_effects(&wheel_fx, 0.05);
    }
    assert!(inst_r.effect_counts() != (0, 0), "expected dirty effects before reload");
    for _ in 0..8 {
        inst_r.update_windscreen(
            0.08,
            WindscreenOverlayInput {
                visible: true,
                precip_intensity: 1.0,
                is_snow: false,
                speed_mps: 20.0,
                water_depth_m: 0.0,
                wiper_angle_rad: 0.2,
                wipers_active: false,
                crack_damage: 0.4,
            },
        );
    }
    assert!(inst_r.windscreen_drop_count() > 0, "expected dirty raindrops before reload");
    inst_r.update_dynamic_props(&[DynamicPropRenderItem {
        model_matrix: Mat4::from_translation(Vec3::new(0.0, 1.0, 8.0)),
        half_extents: Vec3::splat(0.4),
        color_rgb: [1.0, 0.2, 0.2],
    }]);
    inst_r.set_ghost_pose(
        true,
        Mat4::from_translation(Vec3::new(1.0, 0.5, 7.0)),
        [0.0; 4],
        [0.0; 4],
        [0.0; 4],
    );

    let shipped_root = game_root();
    let scene_b = build_synthetic_scene_b(shipped_root.clone());
    inst_r.reload_scene(&scene_b);

    assert_eq!(inst_r.pipelines_compiled(), compiled_before);
    assert_eq!(inst_r.pipelines_reused(), compiled_before);
    assert_eq!(inst_r.scene_reloads(), 1);
    assert_eq!(inst_r.windscreen_drop_count(), 0);
    assert_eq!(inst_r.effect_counts(), (0, 0));
    assert_eq!(inst_r.live_world_stats().2, 0);
    assert!(inst_r.night_dusk().abs() < 1e-6);
    if shipped_root.is_some() {
        assert_eq!(
            inst_r.game_root_atlas_uploads(),
            1,
            "lazy game_root atlas upgrade must fire once on None -> Some(root)"
        );
    }

    let reloaded_rgba = inst_r
        .render_to_rgba8(320, 180, &cam)
        .expect("render reloaded scene_b");
    let mut fresh_r =
        Renderer::new_headless_with_config(&scene_b, inst_r.config()).expect("fresh scene_b");
    let fresh_rgba = fresh_r
        .render_to_rgba8(320, 180, &cam)
        .expect("render fresh scene_b");

    let reload_diff = count_diff_pixels(&reloaded_rgba, &fresh_rgba, 0);
    assert_eq!(
        reload_diff, 0,
        "reloaded scene_b must be bit-exact (0 diff px at tol=0) vs fresh Renderer::new_headless, got {reload_diff}"
    );

    // Reloading again with the same game_root must NOT re-upload game-root atlases.
    inst_r.reload_scene(&scene_b);
    assert_eq!(inst_r.scene_reloads(), 2);
    assert_eq!(inst_r.pipelines_compiled(), compiled_before);
    assert_eq!(inst_r.pipelines_reused(), compiled_before * 2);
    if shipped_root.is_some() {
        assert_eq!(inst_r.game_root_atlas_uploads(), 1);
    }
}

fn load_stage_car_and_marshals(
    root: &Path,
    stage_spec: &str,
    condition: &str,
    car_sgc: &str,
    tyre: TyreKind,
    cache: &AssetCache,
) -> SceneData {
    let mut stage_opts = StageLoadOptions::new(stage_spec);
    stage_opts.condition = condition.to_string();
    let mut scene = load_stage_with_cache(root, &stage_opts, &mut |_, _| {}, None, cache)
        .unwrap_or_else(|e| panic!("load_stage_with_cache({stage_spec}, {condition}): {e}"));
    let mut car_opts = CarLoadOptions::new(car_sgc);
    car_opts.tyre = tyre;
    car_opts.dynamic_car = true;
    load_car_into_scene_with_cache(root, &car_opts, &mut scene, &mut |_, _| {}, None, cache)
        .unwrap_or_else(|e| panic!("load_car_into_scene_with_cache({car_sgc}, {tyre:?}): {e}"));
    let _ = spawn_stage_start_marshals_with_cache(root, &mut scene, |_, _, y| y, cache);
    scene
}

#[test]
fn p6_perf_asset_cache_hits_key_isolation_lru_and_cancel() {
    let Some(root) = game_root() else {
        return;
    };

    let cache = Arc::new(AssetCache::new(DEFAULT_MAX_CACHE_BYTES));
    let harwood = "Maps/track-41_O";
    let xsara = "Cars/XSARA/XSARA.sgc";

    // 1. Cold load -> misses > 0, strictly bounded.
    let dry_tarmac = load_stage_car_and_marshals(&root, harwood, "dry", xsara, TyreKind::Tarmac, &cache);
    let s1 = cache.stats();
    assert!(s1.misses > 0, "expected cold misses > 0, got {s1:?}");
    assert!(s1.texture_misses > 0, "expected cold texture_misses > 0");
    assert!(s1.archive_index_misses > 0, "expected cold archive_index_misses > 0");
    assert!(s1.bytes_cached <= s1.max_bytes);
    assert!(s1.entries_cached > 0);

    // 2. Warm identical reload -> 0 new misses, non-zero texture/mesh/archive hits.
    let _warm = load_stage_car_and_marshals(&root, harwood, "dry", xsara, TyreKind::Tarmac, &cache);
    let s2 = cache.stats();
    assert_eq!(
        s2.misses, s1.misses,
        "warm identical reload must incur 0 new misses (before={}, after={})",
        s1.misses, s2.misses
    );
    assert!(s2.texture_hits > s1.texture_hits, "expected warm texture_hits");
    assert!(s2.archive_index_hits > s1.archive_index_hits, "expected warm archive_index_hits");
    assert!(s2.mesh_hits > s1.mesh_hits, "expected warm mesh_hits");
    assert!(s2.bytes_cached <= s2.max_bytes);

    // 3. Key isolation: switch condition `dry -> wet` & tyre `Tarmac -> Snow`.
    let wet_snow = load_stage_car_and_marshals(&root, harwood, "wet", xsara, TyreKind::Snow, &cache);
    let s3 = cache.stats();
    assert!(
        s3.misses > s2.misses,
        "switching dry->wet + Tarmac->Snow must miss changed condition/tyre assets (s2={s2:?}, s3={s3:?})"
    );
    // Verify texture list and vertex/index counts match a fresh uncached wet+Snow load exactly.
    let mut fresh_wet_opts = StageLoadOptions::new(harwood);
    fresh_wet_opts.condition = "wet".to_string();
    let mut fresh_wet = load_stage(&root, &fresh_wet_opts).expect("fresh wet stage");
    let mut fresh_snow_opts = CarLoadOptions::new(xsara);
    fresh_snow_opts.tyre = TyreKind::Snow;
    fresh_snow_opts.dynamic_car = true;
    load_car_into_scene(&root, &fresh_snow_opts, &mut fresh_wet).expect("fresh snow car");
    let _ = spawn_stage_start_marshals_with_cache(
        &root,
        &mut fresh_wet,
        |_, _, y| y,
        &AssetCache::new(DEFAULT_MAX_CACHE_BYTES),
    );
    let wet_fps: Vec<(u32, u32, u64)> = wet_snow.textures.iter().map(texture_fingerprint).collect();
    let fresh_fps: Vec<(u32, u32, u64)> = fresh_wet.textures.iter().map(texture_fingerprint).collect();
    let dry_fps: Vec<(u32, u32, u64)> = dry_tarmac.textures.iter().map(texture_fingerprint).collect();
    assert_eq!(wet_fps, fresh_fps, "cached wet+Snow texture bytes must match uncached load exactly");
    assert_eq!(wet_snow.vertices.len(), fresh_wet.vertices.len());
    assert_eq!(wet_snow.indices.len(), fresh_wet.indices.len());
    assert_ne!(
        dry_fps, wet_fps,
        "wet Harwood must decode distinct condition texture payloads from dry"
    );
    assert_ne!(
        (dry_tarmac.vertices.len(), dry_tarmac.indices.len()),
        (wet_snow.vertices.len(), wet_snow.indices.len()),
        "TyreKind::Tarmac vs Snow must emit distinct wheel geometry (never cached as baked SceneData)"
    );

    // 4. Hard memory cap + LRU eviction (`1 MiB`).
    let tiny = AssetCache::new(1024 * 1024);
    let _ = load_stage_car_and_marshals(&root, harwood, "dry", xsara, TyreKind::Tarmac, &tiny);
    let stiny = tiny.stats();
    assert!(stiny.evictions > 0, "expected LRU evictions under 1 MiB cap, got {stiny:?}");
    assert!(
        stiny.bytes_cached <= stiny.max_bytes,
        "bytes_cached ({}) exceeded max_bytes ({})",
        stiny.bytes_cached,
        stiny.max_bytes
    );

    // 5. Cooperative cancellation safety: pre-set AtomicBool returns Cancelled with zero mutation.
    let before_cancel = cache.stats();
    let cancelled = AtomicBool::new(true);
    let stage_err = load_stage_with_cache(
        &root,
        &StageLoadOptions::new(harwood),
        &mut |_, _| {},
        Some(&cancelled),
        &cache,
    );
    assert!(matches!(stage_err, Err(RenderError::Cancelled)));
    let mut dummy_scene = SceneData::new();
    let car_err = load_car_into_scene_with_cache(
        &root,
        &CarLoadOptions::new(xsara),
        &mut dummy_scene,
        &mut |_, _| {},
        Some(&cancelled),
        &cache,
    );
    assert!(matches!(car_err, Err(RenderError::Cancelled)));
    assert_eq!(
        cache.stats(),
        before_cancel,
        "pre-cancelled loads must not mutate or poison AssetCache"
    );

    // 6. 4-thread concurrent load safety against one shared Arc<AssetCache>.
    let mut handles = Vec::new();
    for _ in 0..4 {
        let r = root.clone();
        let c = Arc::clone(&cache);
        handles.push(std::thread::spawn(move || {
            let sc = load_stage_car_and_marshals(&r, harwood, "dry", xsara, TyreKind::Tarmac, &c);
            assert!(sc.vertices.len() > 10_000);
        }));
    }
    for h in handles {
        h.join().expect("concurrent cache loader thread must succeed");
    }
    assert!(cache.stats().bytes_cached <= cache.stats().max_bytes);
}

fn measure_gpu_ms(
    renderer: &mut Renderer,
    width: u32,
    height: u32,
    cam: &Camera,
    frames: usize,
) -> (f64, f64, f64) {
    let target_tex = renderer.device().create_texture(&wgpu::TextureDescriptor {
        label: Some("perf_bench_color"),
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: renderer.config().color_format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        texture_binding_view_dimension: None,
        view_formats: &[],
    });
    let view = target_tex.create_view(&wgpu::TextureViewDescriptor::default());

    // Warmup 2 frames.
    for _ in 0..2 {
        renderer.render_to_view(&view, width, height, cam);
        let _ = renderer.device().poll(wgpu::PollType::wait_indefinitely());
    }

    let mut samples = Vec::with_capacity(frames);
    let t_batch = Instant::now();
    for _ in 0..frames {
        let t0 = Instant::now();
        renderer.render_to_view(&view, width, height, cam);
        let _ = renderer.device().poll(wgpu::PollType::wait_indefinitely());
        samples.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    let avg_ms = (t_batch.elapsed().as_secs_f64() * 1000.0) / frames.max(1) as f64;
    samples.sort_by(|a, b| a.total_cmp(b));
    let p50 = samples[samples.len() / 2];
    let p95 = samples[((samples.len() as f64 * 0.95) as usize).min(samples.len() - 1)];
    (p50, p95, avg_ms)
}

#[test]
fn p6_perf_shipped_bareyo_and_harwood_regression_gate() {
    let Some(root) = game_root() else {
        return;
    };
    let harwood_spec = "Maps/track-41_O";
    let bareyo_spec = "RX_CONTENT/Tracks/Bareyo";
    let bareyo2_spec = "RX_CONTENT/Tracks/Bareyo II";
    let xsara = "Cars/XSARA/XSARA.sgc";
    if !root.join("RX_CONTENT/Tracks/Bareyo/track.ini").is_file() {
        return;
    }

    let full = std::env::var_os("RBR_PERF_FULL").is_some();
    let (w, h, frames) = if full { (1280, 720, 30) } else { (640, 360, 5) };
    let cache = AssetCache::new(DEFAULT_MAX_CACHE_BYTES);

    // 1. Cold Harwood + GPU Renderer init (ONLY Renderer created for all 5 stage loads!).
    let t0 = Instant::now();
    let harwood_cold = load_stage_car_and_marshals(&root, harwood_spec, "dry", xsara, TyreKind::Tarmac, &cache);
    let harwood_cold_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let harwood_verts = harwood_cold.vertices.len();

    let t_gpu = Instant::now();
    let mut renderer = Renderer::new_headless_with_config(
        &harwood_cold,
        RendererConfig {
            msaa_samples: 4,
            ..RendererConfig::default()
        },
    )
    .expect("create headless Renderer on Harwood");
    let gpu_init_ms = t_gpu.elapsed().as_secs_f64() * 1000.0;
    let compiled_pipelines = renderer.pipelines_compiled();
    let harwood_cam = Camera::from_preset(CameraPreset::Start, harwood_cold.start_pose);
    let (harwood_p50, harwood_p95, harwood_avg) = measure_gpu_ms(&mut renderer, w, h, &harwood_cam, frames);
    let harwood_stats = renderer.last_frame_stats();

    // 2. Cold Bareyo + GPU reload_scene (swap #1).
    let t0 = Instant::now();
    let bareyo_cold = load_stage_car_and_marshals(&root, bareyo_spec, "dry", xsara, TyreKind::Tarmac, &cache);
    let bareyo_cold_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let bareyo_verts = bareyo_cold.vertices.len();
    let bareyo_inst_groups = bareyo_cold.instanced_groups.len();
    let bareyo_grouped_clones: usize = bareyo_cold
        .instanced_groups
        .iter()
        .map(|g| g.instances.len())
        .sum();
    let bareyo_cam = Camera::from_preset(CameraPreset::Start, bareyo_cold.start_pose);

    let t_reload = Instant::now();
    renderer.reload_scene(&bareyo_cold);
    let bareyo_cold_reload_ms = t_reload.elapsed().as_secs_f64() * 1000.0;
    let bareyo_first_rgba = renderer
        .render_to_rgba8(w, h, &bareyo_cam)
        .expect("render Bareyo swap #1");
    let (bareyo_p50, bareyo_p95, bareyo_avg) = measure_gpu_ms(&mut renderer, w, h, &bareyo_cam, frames);
    let bareyo_stats = renderer.last_frame_stats();

    // Bareyo deterministic structural, instancing, draw & state-switch gates:
    assert!(
        bareyo_verts < 500_000,
        "Bareyo vertex collapse regression: {bareyo_verts} >= 500,000 (baseline 1,118,390)"
    );
    assert!(
        bareyo_inst_groups >= 10,
        "Bareyo instanced groups {} < 10",
        bareyo_inst_groups
    );
    assert!(
        bareyo_grouped_clones >= 10_000,
        "Bareyo grouped clones {} < 10,000",
        bareyo_grouped_clones
    );
    assert!(
        bareyo_stats.instanced_draws_submitted >= 1,
        "Bareyo instanced_draws_submitted == 0"
    );
    assert!(
        bareyo_stats.instances_submitted > bareyo_stats.instanced_draws_submitted * 2,
        "Bareyo instances_submitted ({}) <= 2 * instanced_draws_submitted ({})",
        bareyo_stats.instances_submitted,
        bareyo_stats.instanced_draws_submitted
    );
    assert!(
        bareyo_stats.instances_culled > 0,
        "Bareyo instances_culled must be > 0"
    );
    let bareyo_shadow_inst: usize = bareyo_stats.shadow_instanced_draws.iter().sum();
    assert!(
        bareyo_shadow_inst >= 1,
        "Bareyo shadow_instanced_draws sum must be >= 1"
    );
    assert!(
        bareyo_stats.total_draws < 2_000,
        "Bareyo total_draws {} >= 2,000 (baseline 2,487)",
        bareyo_stats.total_draws
    );
    assert!(
        bareyo_stats.unique_draw_uniforms * 2 < bareyo_stats.total_draws,
        "Bareyo DrawUniform dedup weak: unique={} total={}",
        bareyo_stats.unique_draw_uniforms,
        bareyo_stats.total_draws
    );
    // Tight budget (20 base + up to 2 switches for backface-culled `car_transparent_pipeline`).
    assert!(
        bareyo_stats.pipeline_switches <= 22,
        "Bareyo pipeline_switches {} > 22",
        bareyo_stats.pipeline_switches
    );
    let bareyo_total_sub = bareyo_stats.main_draws_submitted
        + bareyo_stats.shadow_cascade_draws.iter().sum::<usize>()
        + bareyo_stats.mirror_draws_submitted;
    assert!(
        bareyo_stats.bind_group_switches < bareyo_total_sub * 2,
        "Bareyo bind_group_switches ({}) >= 2 * submitted ({})",
        bareyo_stats.bind_group_switches,
        bareyo_total_sub * 2
    );

    // Visual sanity + culling parity on Bareyo.
    let colors = distinct_quantized_rgb(&bareyo_first_rgba);
    assert!(
        colors > 80,
        "Bareyo rendered frame too uniform ({colors} quantized colors)"
    );
    renderer.set_culling_enabled(false);
    let bareyo_unculled_rgba = renderer
        .render_to_rgba8(w, h, &bareyo_cam)
        .expect("render Bareyo unculled");
    renderer.set_culling_enabled(true);
    let cull_diff = count_diff_pixels(&bareyo_unculled_rgba, &bareyo_first_rgba, 16);
    let cull_diff_pct = (cull_diff as f64 / (w * h) as f64) * 100.0;
    assert!(
        cull_diff_pct < 0.5,
        "Bareyo culling visual loss {cull_diff_pct:.4}% >= 0.5% ({cull_diff} px)"
    );

    // 3. Warm Harwood reload (swap #2) — Harwood + Bareyo both fit in 512 MiB!
    let before_hw_warm = cache.stats();
    let t0 = Instant::now();
    let harwood_warm = load_stage_car_and_marshals(&root, harwood_spec, "dry", xsara, TyreKind::Tarmac, &cache);
    let harwood_warm_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let after_hw_warm = cache.stats();
    assert_eq!(
        after_hw_warm.misses, before_hw_warm.misses,
        "warm Harwood reload after Bareyo must have 0 misses (before={}, after={}, bytes={}/{})",
        before_hw_warm.misses, after_hw_warm.misses, after_hw_warm.bytes_cached, after_hw_warm.max_bytes
    );
    let t_reload = Instant::now();
    renderer.reload_scene(&harwood_warm);
    let harwood_warm_reload_ms = t_reload.elapsed().as_secs_f64() * 1000.0;

    // 4. Warm Bareyo reload (swap #3) — verifies texture_hits >= 250, mesh_hits >= 1000, 0 misses,
    //    AND bit-exact 0-diff parity vs swap #1!
    let before_b_warm = cache.stats();
    let t0 = Instant::now();
    let bareyo_warm = load_stage_car_and_marshals(&root, bareyo_spec, "dry", xsara, TyreKind::Tarmac, &cache);
    let bareyo_warm_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let after_b_warm = cache.stats();
    let b_tex_hits = after_b_warm.texture_hits - before_b_warm.texture_hits;
    let b_mesh_hits = after_b_warm.mesh_hits - before_b_warm.mesh_hits;
    assert_eq!(
        after_b_warm.misses, before_b_warm.misses,
        "warm Bareyo reload must have 0 new misses (before={}, after={})",
        before_b_warm.misses, after_b_warm.misses
    );
    assert!(
        b_tex_hits >= 250,
        "warm Bareyo texture_hits ({b_tex_hits}) < 250"
    );
    assert!(
        b_mesh_hits >= 1_000,
        "warm Bareyo mesh_hits ({b_mesh_hits}) < 1,000"
    );
    assert!(after_b_warm.bytes_cached <= after_b_warm.max_bytes);

    let t_reload = Instant::now();
    renderer.reload_scene(&bareyo_warm);
    let bareyo_warm_reload_ms = t_reload.elapsed().as_secs_f64() * 1000.0;
    let bareyo_second_rgba = renderer
        .render_to_rgba8(w, h, &bareyo_cam)
        .expect("render Bareyo swap #3");
    let swap_diff = count_diff_pixels(&bareyo_first_rgba, &bareyo_second_rgba, 0);
    assert_eq!(
        swap_diff, 0,
        "Bareyo render after Harwood -> Bareyo -> Harwood -> Bareyo must be bit-exact (0 diff), got {swap_diff}"
    );

    // 5. Bareyo II load + swap #4 (exercises LRU cap eviction cleanly across 2 heavy BTB stages!).
    let has_bareyo2 = root.join("RX_CONTENT/Tracks/Bareyo II/track.ini").is_file();
    let (b2_cold_ms, b2_reload_ms, b2_p50, b2_p95, b2_avg, b2_verts, b2_stats) = if has_bareyo2 {
        let t0 = Instant::now();
        let b2 = load_stage_car_and_marshals(&root, bareyo2_spec, "dry", xsara, TyreKind::Tarmac, &cache);
        let load_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let b2_cam = Camera::from_preset(CameraPreset::Start, b2.start_pose);
        let t_r = Instant::now();
        renderer.reload_scene(&b2);
        let rel_ms = t_r.elapsed().as_secs_f64() * 1000.0;
        let (p50, p95, avg) = measure_gpu_ms(&mut renderer, w, h, &b2_cam, frames);
        (load_ms, rel_ms, p50, p95, avg, b2.vertices.len(), renderer.last_frame_stats())
    } else {
        renderer.reload_scene(&bareyo_warm);
        (0.0, 0.0, bareyo_p50, bareyo_p95, bareyo_avg, bareyo_verts, bareyo_stats)
    };

    let merged = renderer.merge_cache_stats(cache.stats());
    assert_eq!(merged.pipelines_compiled, compiled_pipelines);
    assert_eq!(merged.scene_reloads, 4);
    assert_eq!(merged.pipelines_reused, compiled_pipelines * 4);
    assert!(merged.bytes_cached <= merged.max_bytes);
    if has_bareyo2 {
        assert!(
            merged.evictions > 0,
            "loading Harwood + Bareyo + Bareyo II into 512 MiB cache must trigger bounded LRU eviction"
        );
    }

    // Optional MSAA 1x readout when `RBR_PERF_FULL=1`.
    let mut msaa1x_summary = String::new();
    if full {
        let mut r1x = Renderer::new_headless_with_config(
            &harwood_warm,
            RendererConfig {
                msaa_samples: 1,
                ..RendererConfig::default()
            },
        )
        .expect("MSAA 1x renderer");
        let (hw1_p50, _, hw1_avg) = measure_gpu_ms(&mut r1x, w, h, &harwood_cam, frames);
        r1x.reload_scene(&bareyo_warm);
        let (b1_p50, _, b1_avg) = measure_gpu_ms(&mut r1x, w, h, &bareyo_cam, frames);
        msaa1x_summary = format!(
            "MSAA 1x ({w}x{h}): Harwood p50={hw1_p50:.2}ms avg={hw1_avg:.2}ms ({:.1} FPS) | Bareyo p50={b1_p50:.2}ms avg={b1_avg:.2}ms ({:.1} FPS)",
            1000.0 / hw1_avg,
            1000.0 / b1_avg,
        );
    }

    let hit_pct = if merged.hits + merged.misses > 0 {
        (merged.hits as f64 / (merged.hits + merged.misses) as f64) * 100.0
    } else {
        0.0
    };

    println!("\n=== Phase 6 Track 3 Bundle B Perf Summary ({w}x{h} MSAA 4x, {frames} frames) ===");
    println!(
        "| Stage | Cold CPU | Warm CPU | GPU Init/Reload | Frame p50/p95/avg (FPS) | Verts | Total/Main Draws | Instanced (Draws/Insts) | PipeSw | BGSw |"
    );
    println!("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    println!(
        "| Harwood | {harwood_cold_ms:.1}ms | {harwood_warm_ms:.1}ms | init {gpu_init_ms:.1}ms / reload {harwood_warm_reload_ms:.1}ms | {harwood_p50:.2}/{harwood_p95:.2}/{harwood_avg:.2}ms ({:.1}) | {harwood_verts} | {}/{} | {}/{} | {} | {} |",
        1000.0 / harwood_avg,
        harwood_stats.total_draws,
        harwood_stats.main_draws_submitted,
        harwood_stats.instanced_draws_submitted,
        harwood_stats.instances_submitted,
        harwood_stats.pipeline_switches,
        harwood_stats.bind_group_switches,
    );
    println!(
        "| Bareyo | {bareyo_cold_ms:.1}ms | {bareyo_warm_ms:.1}ms | cold-rel {bareyo_cold_reload_ms:.1}ms / warm-rel {bareyo_warm_reload_ms:.1}ms | {bareyo_p50:.2}/{bareyo_p95:.2}/{bareyo_avg:.2}ms ({:.1}) | {bareyo_verts} | {}/{} | {}/{} | {} | {} |",
        1000.0 / bareyo_avg,
        bareyo_stats.total_draws,
        bareyo_stats.main_draws_submitted,
        bareyo_stats.instanced_draws_submitted,
        bareyo_stats.instances_submitted,
        bareyo_stats.pipeline_switches,
        bareyo_stats.bind_group_switches,
    );
    if has_bareyo2 {
        println!(
            "| Bareyo II | {b2_cold_ms:.1}ms | — | reload {b2_reload_ms:.1}ms | {b2_p50:.2}/{b2_p95:.2}/{b2_avg:.2}ms ({:.1}) | {b2_verts} | {}/{} | {}/{} | {} | {} |",
            1000.0 / b2_avg,
            b2_stats.total_draws,
            b2_stats.main_draws_submitted,
            b2_stats.instanced_draws_submitted,
            b2_stats.instances_submitted,
            b2_stats.pipeline_switches,
            b2_stats.bind_group_switches,
        );
    }
    println!(
        "Cache: hits={} misses={} ({hit_pct:.1}% hit) evictions={} entries={} bytes={:.1}/{:.1} MiB | Bareyo warm hits: tex={b_tex_hits} mesh={b_mesh_hits}",
        merged.hits,
        merged.misses,
        merged.evictions,
        merged.entries_cached,
        merged.bytes_cached as f64 / (1024.0 * 1024.0),
        merged.max_bytes as f64 / (1024.0 * 1024.0),
    );
    println!(
        "Pipelines: compiled={} reused={} scene_reloads={} game_root_atlas_uploads={}",
        merged.pipelines_compiled,
        merged.pipelines_reused,
        merged.scene_reloads,
        renderer.game_root_atlas_uploads(),
    );
    if !msaa1x_summary.is_empty() {
        println!("{msaa1x_summary}");
    }
}
