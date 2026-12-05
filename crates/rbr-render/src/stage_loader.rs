//! Loads RBR 1.02 + RSF stages (`.lbs`/`.lb2`, `.ini`, `_textures.rbz`, `TextureFilenameMap*.ini`,
//! `TrackSettings*.ini`, `.dls`) into a GPU-ready [`SceneData`].

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use glam::{Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::dls::DlsFile;
use rbr_formats::ini::TextureFilenameMap;
use rbr_formats::lbs::{LbsStageGeometry, LbsTextureRef, LbsVertex};
use rbr_formats::trk::TrkFile;
use rbr_formats::vfs::{OpenRbzArchive, list_rbz_entries};

use crate::asset_cache::{AssetCache, CachedTexture, StampedPath, global_asset_cache};
use crate::scene::{
    Atmosphere, BtbShaderMode, DrawSurface, GpuInstance, GpuVertex, InstancedDrawGroup, LodClass,
    RenderLayer, SceneData, StageStartPose, StaticInstance, TextureAsset, transform_aabb,
};
use crate::{RenderError, Result};

/// Guard against stray corrupted vertices in some community stages (e.g. `f32::MAX`).
const STAGE_COORD_LIMIT: f32 = 50_000.0;

/// Options controlling stage loading.
#[derive(Debug, Clone)]
pub struct StageLoadOptions {
    /// Relative stage stem under `game_root` without extension (e.g. `"Maps/track-10_O"` or
    /// `"Maps/127-Loch Ard/track-127_N"`).
    pub stage_stem: String,
    /// Preferred moisture / condition subfolder inside `*_textures.rbz` (e.g. `"dry"`, `"damp"`, `"wet"`).
    pub condition: String,
}

impl StageLoadOptions {
    #[must_use]
    pub fn new(stage_stem: impl Into<String>) -> Self {
        Self {
            stage_stem: stage_stem.into(),
            condition: "dry".to_string(),
        }
    }
}

/// Loads a classic `.lbs` or BTB/RX (`RX_CONTENT/Tracks/...`) stage from `game_root` into a
/// fresh [`SceneData`], using the process-wide [`global_asset_cache`].
pub fn load_stage(game_root: &Path, opts: &StageLoadOptions) -> Result<SceneData> {
    load_stage_with_cache(game_root, opts, &mut |_, _| {}, None, global_asset_cache())
}

/// Loads a classic `.lbs` or BTB/RX stage while emitting monotonic `0.0..=1.0` progress callbacks
/// and honoring optional cooperative cancellation via `cancel`, using [`global_asset_cache`].
pub fn load_stage_with_progress(
    game_root: &Path,
    opts: &StageLoadOptions,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<SceneData> {
    load_stage_with_cache(game_root, opts, progress, cancel, global_asset_cache())
}

/// Loads a classic `.lbs` or BTB/RX stage using an explicit bounded [`AssetCache`].
pub fn load_stage_with_cache(
    game_root: &Path,
    opts: &StageLoadOptions,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
    cache: &AssetCache,
) -> Result<SceneData> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }
    if let Some(btb_dir) = rbr_formats::btb::resolve_btb_stage_dir(game_root, &opts.stage_stem) {
        let mut scene =
            crate::btb_loader::load_btb_stage_with_cache(&btb_dir, progress, cancel, cache)?;
        scene.game_root = Some(game_root.to_path_buf());
        return Ok(scene);
    }

    progress(0.05, "READING STAGE GEOMETRY");
    let stem_path = resolve_stage_stem(game_root, &opts.stage_stem)?;
    let lbs_path = stem_path.with_extension("lbs");
    let lb2_path = stem_path.with_extension("lb2");
    let lbs_stamped = StampedPath::from_path(&lbs_path);
    let lb2_stamped = lb2_path.is_file().then(|| StampedPath::from_path(&lb2_path)).flatten();

    let stage: Arc<LbsStageGeometry> = if let Some(ref lbs_sp) = lbs_stamped
        && let Some(cached) = cache.get_lbs(lbs_sp, lb2_stamped.as_ref())
    {
        cached
    } else {
        let lbs_bytes = fs::read(&lbs_path)?;
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        progress(0.14, "PARSING STAGE MESHES");
        let parsed = if lb2_path.is_file() {
            let lb2_bytes = fs::read(&lb2_path)?;
            LbsStageGeometry::parse_split(&lbs_bytes, &lb2_bytes)?
        } else {
            LbsStageGeometry::parse(&lbs_bytes)?
        };
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(parsed);
        if let Some(ref lbs_sp) = lbs_stamped {
            cache.insert_lbs(lbs_sp, lb2_stamped.as_ref(), Arc::clone(&arc));
        }
        arc
    };
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }

    let mut scene = SceneData::new();
    scene.game_root = Some(game_root.to_path_buf());
    scene.atmosphere = load_stage_atmosphere(game_root, &stem_path, &opts.condition);
    scene.start_pose = compute_start_pose(&stem_path, &stage);
    scene.stage_animated_placements = stage.header.animated_placements.clone();
    scene.stage_region = stage
        .header
        .textures
        .iter()
        .find_map(|t| {
            let low = t.filename.to_ascii_lowercase();
            if low.contains("arctic") || low.contains("ar_superbowl") {
                Some("arctic")
            } else if low.contains("canberra") || low.contains("au_superbowl") {
                Some("canberra")
            } else if low.contains("hokkaido") || low.contains("ho_superbowl") {
                Some("hokkaido")
            } else if low.contains("montblanc") || low.contains("cote") || low.contains("mo_superbowl") {
                Some("montblanc")
            } else if low.contains("pirelli") || low.contains("br_superbowl") {
                Some("pirelli")
            } else if low.contains("ramada") || low.contains("us_superbowl") {
                Some("ramada")
            } else {
                None
            }
        })
        .unwrap_or_else(|| rbr_formats::scripts::infer_stage_script_region(&opts.stage_stem))
        .to_string();

    // Build texture lookup index from stage `_textures.rbz`, sibling `*_textures.rbz`,
    // `TextureFilenameMap*.ini`, and loose textures, plus sibling `<stem>.ini` `OpacityMap` metadata.
    progress(0.20, "INDEXING STAGE TEXTURES");
    let mut tex_index = StageTextureIndex::build(game_root, &stem_path, &opts.condition, cache);
    let stage_opacity_map = load_stage_opacity_map(&stem_path);
    let total_tex = stage.header.textures.len();
    let mut lbs_tex_map: Vec<(usize, bool)> = Vec::with_capacity(total_tex);
    scene.stage_textures_total = total_tex;

    for (tex_i, tex_ref) in stage.header.textures.iter().enumerate() {
        if tex_i % 4 == 0 && is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let is_trans = is_texture_transparent(tex_ref, &stage_opacity_map);
        if let Some(asset) = tex_index.load_texture(&tex_ref.filename, cache, cancel)? {
            let idx = scene.push_texture(asset);
            scene.stage_textures_resolved += 1;
            lbs_tex_map.push((idx, is_trans));
        } else {
            lbs_tex_map.push((0, is_trans));
        }
        if total_tex > 0 && (tex_i % 4 == 0 || tex_i + 1 == total_tex) {
            let frac = 0.22 + 0.62 * ((tex_i + 1) as f32 / total_tex as f32);
            let msg = format!("LOADING STAGE TEXTURES ({}/{})", tex_i + 1, total_tex);
            progress(frac, &msg);
        }
    }
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }
    progress(0.88, "BUILDING STAGE TERRAIN & OBJECTS");

    // 1. VisibleObjects (distant horizon / superbowl)
    if let Some(vo) = &stage.visible_objects {
        for mesh in &vo.meshes {
            let (tex0, t0_trans) = resolve_tex_slot(&lbs_tex_map, mesh.tex_idx0);
            let (tex1, has_second) = match mesh.tex_idx1 {
                Some(i) if i >= 0 => {
                    let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(i));
                    (Some(idx), true)
                }
                _ => (None, false),
            };
            push_simple_mesh(
                &mut scene,
                &mesh.vertices,
                &mesh.indices,
                None,
                DrawSpec {
                    layer: RenderLayer::Sky,
                    lod: LodClass::Always,
                    bounds_center: Vec3::from(mesh.center_pos),
                    tex0,
                    tex1,
                    has_second_tex: has_second,
                    alpha_cutout: t0_trans,
                    alpha_ref: 0.35,
                    is_sky: true,
                    emissive_boost: 0.0,
                    start_clock_lamp: None,
                },
            );
        }
    }

    // 2. GeomBlocks (terrain & road with 9 vertex stream types + LOD buckets)
    for block in &stage.geom_blocks {
        let block_center = Vec3::from(block.center);
        // Upload each populated stream once per GeomBlock so RenderChunks share vertex/index ranges.
        let mut stream_bases: [Option<(u32, u32)>; 9] = [None; 9];
        for (s_idx, stream_opt) in block.streams.iter().enumerate() {
            let Some(stream) = stream_opt else {
                continue;
            };
            let vbase = scene.vertices.len() as u32;
            let ibase = scene.indices.len() as u32;
            scene.vertices.reserve(stream.vertices.len());
            for v in &stream.vertices {
                scene.vertices.push(convert_lbs_vertex(v));
            }
            scene.indices.reserve(stream.indices.len());
            for &idx in &stream.indices {
                scene.indices.push(u32::from(idx));
            }
            stream_bases[s_idx] = Some((vbase, ibase));
        }

        for rc in &block.render_chunks {
            if rc.prim_count == 0 {
                continue;
            }
            let Some((vbase, ibase)) = stream_bases[usize::from(rc.buffer_type)] else {
                continue;
            };
            let Some(stream) = &block.streams[usize::from(rc.buffer_type)] else {
                continue;
            };
            // Skip chunks with corrupted out-of-stage bounding centers.
            let rc_center = Vec3::from(rc.center);
            if !is_valid_stage_pos(rc_center) || !is_valid_stage_pos(block_center) {
                continue;
            }
            // Verify first few vertices aren't garbage.
            let start = rc.start_index as usize;
            let count = (rc.prim_count as usize) * 3;
            if start + count > stream.indices.len() {
                continue;
            }
            if let Some(&first_vi) = stream.indices.get(start)
                && let Some(fv) = stream.vertices.get(usize::from(first_vi))
                && !is_valid_stage_pos(Vec3::from(fv.position))
            {
                continue;
            }

            let (tex0, t0_trans) = if rc.num_textures >= 1 {
                resolve_tex_slot(&lbs_tex_map, Some(rc.tex_idx0))
            } else {
                (0, false)
            };
            let (tex1, has_second) = if rc.num_textures >= 2 {
                let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(rc.tex_idx1));
                (Some(idx), true)
            } else {
                (None, false)
            };

            let lod = match rc.lod_group {
                1 => LodClass::Near,
                3 => LodClass::Far,
                _ => LodClass::Always,
            };
            let is_cutout = t0_trans && !has_second;
            let layer = if is_cutout {
                RenderLayer::Cutout
            } else {
                RenderLayer::Opaque
            };

            scene.draws.push(DrawSurface {
                layer,
                lod,
                bounds_center: block_center,
                bounds_min: Vec3::splat(f32::INFINITY),
                bounds_max: Vec3::splat(f32::NEG_INFINITY),
                max_draw_dist: 0.0,
                vertex_offset: vbase,
                first_index: ibase + rc.start_index,
                index_count: rc.prim_count * 3,
                tex0,
                tex1,
                tex2: None,
                tex3: None,
                has_second_tex: has_second,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [1.0, 1.0, 1.0],
                alpha_cutout: is_cutout,
                alpha_ref: 0.35,
                lit: false,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: [1.0; 4],
                shininess: 0.0,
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
                car_view_scope: crate::scene::CarViewScope::Both,
            });
        }
    }

    // 3. ObjectBlocks (trees, bushes, fences, trackside buildings/walls)
    for mesh in &stage.object_meshes {
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            continue;
        }
        let center = Vec3::from(mesh.center);
        if !is_valid_stage_pos(center) {
            continue;
        }
        let (tex0, t0_trans) = resolve_tex_slot(&lbs_tex_map, mesh.tex_idx0);
        let (tex1, has_second) = match mesh.tex_idx1 {
            Some(i) if i >= 0 => {
                let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(i));
                (Some(idx), true)
            }
            _ => (None, false),
        };
        // `RF-10`: `flags2 & 1` (`is_two_sided()`) encodes `D3DCULL_NONE`, not alpha-test;
        // list 1 and transparent textures drive alpha cutout.
        let is_cutout = mesh.list_index == 1 || t0_trans;
        push_simple_mesh(
            &mut scene,
            &mesh.vertices,
            &mesh.indices,
            None,
            DrawSpec {
                layer: if is_cutout {
                    RenderLayer::Cutout
                } else {
                    RenderLayer::Opaque
                },
                lod: LodClass::Always,
                bounds_center: center,
                tex0,
                tex1,
                has_second_tex: has_second,
                alpha_cutout: is_cutout,
                alpha_ref: 0.42,
                is_sky: false,
                emissive_boost: 0.0,
                start_clock_lamp: None,
            },
        );
    }

    // 4. InteractiveObjects (start clock, rally triangles, signs, barriers, gantries)
    for io in &stage.interactive_objects {
        let is_start_clock = io.name.eq_ignore_ascii_case("START_CLOCK");
        let valid_mats: Vec<Mat4> = io
            .instances
            .iter()
            .filter_map(|inst| {
                let mat = Mat4::from_cols_array_2d(&inst.to_col_major_mat4());
                let pos = mat.w_axis.truncate();
                if is_valid_stage_pos(pos) {
                    if is_start_clock && scene.start_clock_matrix.is_none() {
                        scene.start_clock_matrix = Some(mat);
                    }
                    Some(mat)
                } else {
                    None
                }
            })
            .collect();
        if valid_mats.is_empty() {
            continue;
        }

        // Promote repeated non-START_CLOCK InteractiveObjects (`>= 2` placements) to GPU
        // instancing (`Harwood` IO draws drop `773 -> 31`, `-96%`) while keeping singletons and
        // `START_CLOCK` (dynamic red/green launch lamps) in `scene.draws`.
        if !is_start_clock && valid_mats.len() >= 2 {
            for mesh in &io.meshes {
                if mesh.vertices.is_empty() || mesh.indices.len() < 3 {
                    continue;
                }
                let tri_count = mesh.indices.len() / 3;
                if tri_count == 0 {
                    continue;
                }
                let (tex0, t0_trans) = resolve_tex_slot(&lbs_tex_map, mesh.tex_idx0);
                let (tex1, has_second) = match mesh.tex_idx1 {
                    Some(i) if i >= 0 => {
                        let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(i));
                        (Some(idx), true)
                    }
                    _ => (None, false),
                };

                let vbase = scene.vertices.len() as u32;
                let mut local_min = Vec3::splat(f32::INFINITY);
                let mut local_max = Vec3::splat(f32::NEG_INFINITY);
                scene.vertices.reserve(mesh.vertices.len());
                for v in &mesh.vertices {
                    let mut gv = convert_lbs_vertex(v);
                    let lp = Vec3::from(gv.position);
                    if !is_valid_stage_pos(lp) {
                        gv.position = [0.0, 0.0, 0.0];
                    } else {
                        local_min = local_min.min(lp);
                        local_max = local_max.max(lp);
                    }
                    scene.vertices.push(gv);
                }
                if !local_min.is_finite() || !local_max.is_finite() {
                    local_min = Vec3::splat(-1.0);
                    local_max = Vec3::splat(1.0);
                }

                let ibase = scene.indices.len() as u32;
                scene.indices.reserve(tri_count * 3);
                for tri in mesh.indices.as_chunks::<3>().0 {
                    scene.indices.push(u32::from(tri[0]));
                    scene.indices.push(u32::from(tri[1]));
                    scene.indices.push(u32::from(tri[2]));
                }

                let mut pos_instances = Vec::with_capacity(valid_mats.len());
                let mut neg_instances = Vec::new();
                for &mat in &valid_mats {
                    let (bmin, bmax) = transform_aabb(mat, local_min, local_max);
                    if !is_valid_stage_pos(bmin) || !is_valid_stage_pos(bmax) {
                        continue;
                    }
                    let inst = StaticInstance {
                        gpu: GpuInstance::from_mat4(mat),
                        bounds_min: bmin,
                        bounds_max: bmax,
                        max_draw_dist: 0.0,
                        lod: LodClass::Always,
                    };
                    if mat.determinant() < 0.0 {
                        neg_instances.push(inst);
                    } else {
                        pos_instances.push(inst);
                    }
                }

                let make_group = |first_index: u32, instances: Vec<StaticInstance>| InstancedDrawGroup {
                    layer: if t0_trans {
                        RenderLayer::Cutout
                    } else {
                        RenderLayer::Opaque
                    },
                    vertex_offset: vbase,
                    first_index,
                    index_count: (tri_count * 3) as u32,
                    tex0,
                    tex1,
                    tex2: None,
                    tex3: None,
                    has_second_tex: has_second,
                    vert_lerp_blend: false,
                    btb_shader_mode: BtbShaderMode::Standard,
                    specular_color: [1.0, 1.0, 1.0],
                    alpha_cutout: t0_trans,
                    alpha_ref: 0.4,
                    has_transparent_pass: false,
                    btb_up_normal: false,
                    btb_vertex_shade: false,
                    lit: false,
                    base_color: [1.0; 4],
                    shininess: 0.0,
                    instances,
                };
                if !pos_instances.is_empty() {
                    scene
                        .instanced_groups
                        .push(make_group(ibase, pos_instances));
                }
                if !neg_instances.is_empty() {
                    let neg_ibase = scene.indices.len() as u32;
                    scene.indices.reserve(tri_count * 3);
                    for tri in mesh.indices.as_chunks::<3>().0 {
                        scene.indices.push(u32::from(tri[0]));
                        scene.indices.push(u32::from(tri[2]));
                        scene.indices.push(u32::from(tri[1]));
                    }
                    scene
                        .instanced_groups
                        .push(make_group(neg_ibase, neg_instances));
                }
            }
            continue;
        }

        for mat in valid_mats {
            let pos = mat.w_axis.truncate();
            for mesh in &io.meshes {
                if mesh.vertices.is_empty() || mesh.indices.is_empty() {
                    continue;
                }
                let mut start_clock_lamp: Option<bool> = None;
                let mut emissive_boost = 0.0f32;
                if is_start_clock
                    && let Some(ti) = mesh.tex_idx0
                    && ti >= 0
                    && let Some(tinfo) = stage.header.textures.get(ti as usize)
                {
                    let tlow = tinfo.filename.to_ascii_lowercase();
                    // Skip static placeholder digits quad (replaced by LiveWorldRenderer's
                    // dynamic 3D LED board per `HedgeHog3D.dll!0x100706c0`).
                    if tlow.contains("digits_placeholder") {
                        continue;
                    }
                    // Gate static red/green launch lamps dynamically by `StartClockDisplayState`
                    // so both lamps never render simultaneously lit.
                    if tlow.contains("redlight_on") {
                        start_clock_lamp = Some(false);
                        emissive_boost = 2.2;
                    } else if tlow.contains("greenlight_on") {
                        start_clock_lamp = Some(true);
                        emissive_boost = 2.2;
                    }
                }
                let (tex0, t0_trans) = resolve_tex_slot(&lbs_tex_map, mesh.tex_idx0);
                let (tex1, has_second) = match mesh.tex_idx1 {
                    Some(i) if i >= 0 => {
                        let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(i));
                        (Some(idx), true)
                    }
                    _ => (None, false),
                };
                push_simple_mesh(
                    &mut scene,
                    &mesh.vertices,
                    &mesh.indices,
                    Some(mat),
                    DrawSpec {
                        layer: if t0_trans {
                            RenderLayer::Cutout
                        } else {
                            RenderLayer::Opaque
                        },
                        lod: LodClass::Always,
                        bounds_center: pos,
                        tex0,
                        tex1,
                        has_second_tex: has_second,
                        alpha_cutout: t0_trans,
                        alpha_ref: 0.4,
                        is_sky: false,
                        emissive_boost,
                        start_clock_lamp,
                    },
                );
            }
        }
    }

    Ok(scene)
}

struct DrawSpec {
    layer: RenderLayer,
    lod: LodClass,
    bounds_center: Vec3,
    tex0: usize,
    tex1: Option<usize>,
    has_second_tex: bool,
    alpha_cutout: bool,
    alpha_ref: f32,
    is_sky: bool,
    emissive_boost: f32,
    start_clock_lamp: Option<bool>,
}

fn push_simple_mesh(
    scene: &mut SceneData,
    vertices: &[LbsVertex],
    indices: &[u16],
    transform: Option<Mat4>,
    spec: DrawSpec,
) {
    if vertices.is_empty() || indices.len() < 3 {
        return;
    }
    let flip_winding = transform.is_some_and(|m| m.determinant() < 0.0);
    let vbase = scene.vertices.len() as u32;
    let ibase = scene.indices.len() as u32;

    scene.vertices.reserve(vertices.len());
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);
    for v in vertices {
        let mut gv = convert_lbs_vertex(v);
        if let Some(m) = transform {
            let p = m.transform_point3(Vec3::from(gv.position));
            gv.position = p.to_array();
        }
        let vp = Vec3::from(gv.position);
        if !is_valid_stage_pos(vp) {
            gv.position = spec.bounds_center.to_array();
        } else {
            bmin = bmin.min(vp);
            bmax = bmax.max(vp);
        }
        scene.vertices.push(gv);
    }

    let tri_count = indices.len() / 3;
    scene.indices.reserve(tri_count * 3);
    for tri in indices.as_chunks::<3>().0 {
        if flip_winding {
            scene.indices.push(u32::from(tri[0]));
            scene.indices.push(u32::from(tri[2]));
            scene.indices.push(u32::from(tri[1]));
        } else {
            scene.indices.push(u32::from(tri[0]));
            scene.indices.push(u32::from(tri[1]));
            scene.indices.push(u32::from(tri[2]));
        }
    }

    let (bounds_min, bounds_max, bounds_center) = if bmin.is_finite() && bmax.is_finite() {
        (bmin, bmax, (bmin + bmax) * 0.5)
    } else {
        (
            spec.bounds_center - Vec3::ONE,
            spec.bounds_center + Vec3::ONE,
            spec.bounds_center,
        )
    };

    scene.draws.push(DrawSurface {
        layer: spec.layer,
        lod: spec.lod,
        bounds_center,
        bounds_min,
        bounds_max,
        max_draw_dist: 0.0,
        vertex_offset: vbase,
        first_index: ibase,
        index_count: (tri_count * 3) as u32,
        tex0: spec.tex0,
        tex1: spec.tex1,
        tex2: None,
        tex3: None,
        has_second_tex: spec.has_second_tex,
        vert_lerp_blend: false,
        btb_shader_mode: BtbShaderMode::Standard,
        specular_color: [1.0, 1.0, 1.0],
        alpha_cutout: spec.alpha_cutout,
        alpha_ref: spec.alpha_ref,
        lit: false,
        is_sky: spec.is_sky,
        emissive_boost: spec.emissive_boost,
        base_color: [1.0; 4],
        shininess: 0.0,
        transform_slot: 0,
        light_switch: None,
        detachable_panel: None,
        crew_role: None,
        is_rearview_mirror: false,
        is_player_car: false,
        start_clock_lamp: spec.start_clock_lamp,
        animated_char_idx: None,
        source_prop_id: None,
        car_wear_flags: 0,
        car_view_scope: crate::scene::CarViewScope::Both,
    });
}

fn convert_lbs_vertex(v: &LbsVertex) -> GpuVertex {
    let uv1 = if v.has_uv1 { v.uv1 } else { v.uv0 };
    GpuVertex {
        position: v.position,
        normal: if v.has_normal {
            v.normal
        } else {
            [0.0, 1.0, 0.0]
        },
        color: v.color_rgba_f32(),
        uv0: v.uv0,
        uv1,
        uv2: v.uv0,
        uv3: v.uv0,
    }
}

fn is_valid_stage_pos(p: Vec3) -> bool {
    p.is_finite() && p.abs().max_element() <= STAGE_COORD_LIMIT
}

fn resolve_tex_slot(map: &[(usize, bool)], idx: Option<i32>) -> (usize, bool) {
    let Some(i) = idx else {
        return (0, false);
    };
    if i < 0 {
        return (0, false);
    }
    map.get(i as usize).copied().unwrap_or((0, false))
}

fn load_stage_opacity_map(stem_path: &Path) -> BTreeMap<String, bool> {
    let mut out = BTreeMap::new();
    let Ok(bytes) = fs::read(stem_path.with_extension("ini")) else {
        return out;
    };
    let doc = rbr_formats::ini::IniDoc::parse_bytes(&bytes);
    for sec in doc.sections() {
        let Some(op) = sec.get_bool("OpacityMap") else {
            continue;
        };
        let key = sec.name.trim().replace('\\', "/").to_ascii_lowercase();
        if key.is_empty() || key == "textureinfo" {
            continue;
        }
        let base = key.rsplit('/').next().unwrap_or(&key).to_string();
        out.insert(base.clone(), op);
        if let Some((stem, _)) = base.rsplit_once('.') {
            out.entry(stem.to_string()).or_insert(op);
        }
    }
    out
}

fn is_texture_transparent(tex: &LbsTextureRef, opacity_map: &BTreeMap<String, bool>) -> bool {
    if tex.is_transparent() {
        return true;
    }
    let norm = tex.filename.trim().replace('\\', "/").to_ascii_lowercase();
    let base = norm.rsplit('/').next().unwrap_or(&norm);
    if let Some(&op) = opacity_map
        .get(base)
        .or_else(|| {
            base.strip_suffix(".tga")
                .and_then(|s| opacity_map.get(&format!("{s}.dds")))
        })
        .or_else(|| base.rsplit_once('.').and_then(|(s, _)| opacity_map.get(s)))
    {
        return op;
    }
    // Narrowed substring fallback for stages lacking sibling `<stem>.ini` (excluding opaque wood
    // tree trunks and `"street"`).
    base.contains("transparent")
        || base.contains("foliage")
        || base.contains("fence")
        || base.contains("bush")
        || base.contains("leaf")
        || base.contains("branch")
        || (base.contains("tree") && !base.contains("trunk") && !base.contains("street"))
}

fn resolve_stage_stem(game_root: &Path, stage_stem: &str) -> Result<PathBuf> {
    let cleaned = stage_stem
        .trim()
        .replace('\\', "/")
        .trim_end_matches(".lbs")
        .trim_end_matches(".LBS")
        .to_string();
    let direct = game_root.join(&cleaned);
    if direct.with_extension("lbs").is_file() {
        return Ok(direct);
    }
    let direct_abs = PathBuf::from(&cleaned);
    if direct_abs.with_extension("lbs").is_file() {
        return Ok(direct_abs);
    }
    Err(RenderError::Io(std::io::Error::new(
        std::io::ErrorKind::NotFound,
        format!("stage .lbs not found for stem '{stage_stem}' under {}", game_root.display()),
    )))
}

fn compute_start_pose(stem_path: &Path, stage: &LbsStageGeometry) -> StageStartPose {
    // 1. Primary source: `.lbs` StartLocation chunk `(2, 0x0b)` — exact Y-up start line
    //    position and yaw heading used by both vanilla 1.02 and RSF Wallaby stages.
    if let Some(sl) = stage.header.start_location {
        let pos = Vec3::from(sl.position);
        let fwd = Vec3::new(sl.yaw_rad.sin(), 0.0, sl.yaw_rad.cos()).normalize_or(Vec3::Z);
        if is_valid_stage_pos(pos) {
            return StageStartPose {
                position: pos,
                forward: fwd,
            };
        }
    }

    // 2. Fallback: .lbs driveline or sibling .trk driveline (physics Z-up -> render Y-up).
    let mut pts: Vec<([f32; 3], [f32; 3], f32)> = stage
        .header
        .driveline
        .iter()
        .map(|p| (p.position, p.tangent, p.distance))
        .collect();

    if pts.is_empty()
        && let Ok(trk_bytes) = fs::read(stem_path.with_extension("trk"))
        && let Ok(trk) = TrkFile::parse(&trk_bytes)
    {
        pts = trk
            .driveline
            .iter()
            .map(|p| (p.position, p.tangent, p.distance))
            .collect();
    }

    if pts.is_empty() {
        return StageStartPose::default();
    }

    // Look for Start marker in sibling .dls driveline set (note_id 21 = Stage Start in triggers,
    // otherwise pick a point ~25m down the driveline on the main road).
    let mut target_dist: Option<f32> = None;
    if let Ok(dls_bytes) = fs::read(stem_path.with_extension("dls"))
        && let Ok(dls) = DlsFile::parse(&dls_bytes)
        && let Some(markers) = dls.stage_markers()
    {
        target_dist = Some(markers.start_m);
    }

    let chosen_idx = if let Some(d) = target_dist {
        pts.iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| (a.2 - d).abs().total_cmp(&(b.2 - d).abs()))
            .map_or(0, |(i, _)| i)
    } else {
        // Pick ~25m into the driveline so the car sits cleanly on the road past any dead end.
        pts.iter().position(|p| p.2 >= 25.0).unwrap_or(0)
    };
    let chosen = pts[chosen_idx];

    // .lbs/.trk driveline points are stored in physics Z-up coordinates (x, y_horiz, z_up);
    // convert to HedgeHog3D Y-up render space: (x, z, y).
    let pos = Vec3::new(chosen.0[0], chosen.0[2], chosen.0[1]);
    let mut fwd = Vec3::new(chosen.1[0], 0.0, chosen.1[1]);
    if fwd.length_squared() < 1e-6 && pts.len() >= 2 {
        let (a, b) = if chosen_idx + 1 < pts.len() {
            (pts[chosen_idx].0, pts[chosen_idx + 1].0)
        } else {
            (pts[chosen_idx - 1].0, pts[chosen_idx].0)
        };
        fwd = Vec3::new(b[0] - a[0], 0.0, b[1] - a[1]);
    }
    let forward = fwd.normalize_or(Vec3::Z);

    StageStartPose {
        position: pos,
        forward,
    }
}

fn load_stage_atmosphere(game_root: &Path, stem_path: &Path, condition: &str) -> Atmosphere {
    let rel_stem = stem_path
        .strip_prefix(game_root)
        .unwrap_or(stem_path)
        .to_string_lossy()
        .replace('\\', "/");
    let (weather_kind, condition_wetness) = match condition.trim().to_ascii_lowercase().as_str() {
        "wet" => (rbr_formats::ini::WeatherPresetKind::LightRain, 0.85),
        "damp" => (rbr_formats::ini::WeatherPresetKind::Overcast, 0.45),
        _ => (rbr_formats::ini::WeatherPresetKind::Clear, 0.0),
    };
    let preset = rbr_formats::ini::load_track_weather_preset(
        game_root,
        &rel_stem,
        weather_kind,
        condition_wetness,
    );
    Atmosphere::from_weather_preset(&preset)
}

/// Multi-source case-insensitive texture index for a stage (`_textures.rbz`, RSF deduplicated
/// sibling archives via `TextureFilenameMap.dat` / `TextureFilenameMap*.ini`, and loose `.dds`).
struct StageTextureIndex {
    /// Lowercased basename (e.g. `"ar_superbowl_1.dds"`) -> `(priority, source)`.
    by_basename: BTreeMap<String, (u8, TexSource)>,
    /// Lowercased stem without final extension -> `(priority, source)`.
    by_stem: BTreeMap<String, (u8, TexSource)>,
    /// Full normalized entry path -> `TexSource` (for `TextureFilenameMap` remaps).
    by_path: BTreeMap<String, TexSource>,
    /// Cached global `Maps/TextureFilenameMap.dat` (zero-copy `Arc` hit on warm reloads).
    base_remap: Option<Arc<TextureFilenameMap>>,
    /// Optional stage-folder `TextureFilenameMap*.dat`/`.ini` overlays taking precedence over `base_remap`.
    overlay_remap: TextureFilenameMap,
    /// Pre-stamped archive paths avoiding repeated `canonicalize` + `metadata` per texture lookup.
    archive_stamps: HashMap<PathBuf, StampedPath>,
    /// Lazily-opened reusable `.rbz` archive handles (opened at most once per archive per stage
    /// load on cache misses; zero opens on warm cache hits!).
    open_archives: HashMap<PathBuf, OpenRbzArchive>,
    /// Lowercased `<stage_stem>_textures` prefix (e.g. `"track-23_o_textures"`).
    stem_tex_prefix: String,
    /// Lowercased preferred weather/surface condition (`"dry"`, `"damp"`, `"wet"`, `"new"`).
    cond: String,
}

#[derive(Debug, Clone)]
enum TexSource {
    Loose(PathBuf),
    Rbz { archive: PathBuf, entry: String },
}

impl StageTextureIndex {
    fn build(
        game_root: &Path,
        stem_path: &Path,
        preferred_condition: &str,
        cache: &AssetCache,
    ) -> Self {
        let stem_lower = stem_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let cond = preferred_condition.to_ascii_lowercase();
        let mut idx = Self {
            by_basename: BTreeMap::new(),
            by_stem: BTreeMap::new(),
            by_path: BTreeMap::new(),
            base_remap: None,
            overlay_remap: TextureFilenameMap::default(),
            archive_stamps: HashMap::new(),
            open_archives: HashMap::new(),
            stem_tex_prefix: format!("{stem_lower}_textures"),
            cond: cond.clone(),
        };

        // 1. Load binary `Maps/TextureFilenameMap.dat` (RSF weather-variant deduplication) via cache.
        let maps_dir = game_root.join("Maps");
        let maps_dat = maps_dir.join("TextureFilenameMap.dat");
        if let Some(sp) = StampedPath::from_path(&maps_dat) {
            if let Some(cached) = cache.get_tex_map(&sp) {
                idx.base_remap = Some(cached);
            } else if let Ok(bytes) = fs::read(&maps_dat) {
                let parsed = Arc::new(TextureFilenameMap::parse_dat_bytes(&bytes));
                cache.insert_tex_map(&sp, Arc::clone(&parsed));
                idx.base_remap = Some(parsed);
            }
        }

        // 2. Load stage-folder `TextureFilenameMap*.dat` / `TextureFilenameMap*.ini` overlays.
        if let Some(dir) = stem_path.parent()
            && let Ok(rd) = fs::read_dir(dir)
        {
            let mut map_files: Vec<PathBuf> = rd
                .flatten()
                .map(|e| e.path())
                .filter(|p| {
                    p.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|name| {
                            let low = name.to_ascii_lowercase();
                            low.starts_with("texturefilenamemap")
                                && (low.ends_with(".ini") || (low.ends_with(".dat") && p != &maps_dat))
                        })
                })
                .collect();
            map_files.sort();
            for p in map_files {
                if let Some(sp) = StampedPath::from_path(&p) {
                    if let Some(cached) = cache.get_tex_map(&sp) {
                        idx.overlay_remap.extend((*cached).clone());
                    } else if let Ok(bytes) = fs::read(&p) {
                        let parsed = if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("dat")) {
                            TextureFilenameMap::parse_dat_bytes(&bytes)
                        } else {
                            TextureFilenameMap::parse_bytes(&bytes)
                        };
                        cache.insert_tex_map(&sp, Arc::new(parsed.clone()));
                        idx.overlay_remap.extend(parsed);
                    }
                }
            }
        }

        // 3. Primary `_textures.rbz` for this exact stem.
        let primary_rbz = PathBuf::from(format!("{}_textures.rbz", stem_path.display()));
        if primary_rbz.is_file() {
            idx.index_rbz(&primary_rbz, &cond, 0, cache);
        }

        // Collect any sibling archive stems explicitly targeted by remaps for this stage
        // (e.g., `track-23_o_textures/... -> track-23_e_textures/...`).
        let mut remap_target_archives: std::collections::BTreeSet<String> =
            std::collections::BTreeSet::new();
        let prefix_slash = format!("{}/", idx.stem_tex_prefix);
        let mut scan_remap = |map: &TextureFilenameMap| {
            for (k, v) in map.iter() {
                if k.starts_with(&prefix_slash)
                    && let Some((first_seg, _)) = v.split_once('/')
                    && first_seg.ends_with("_textures")
                    && first_seg != idx.stem_tex_prefix
                {
                    remap_target_archives.insert(format!("{first_seg}.rbz"));
                }
            }
        };
        if let Some(ref base) = idx.base_remap {
            scan_remap(base);
        }
        scan_remap(&idx.overlay_remap);

        // Same-track prefix in root `Maps/` (e.g. `track-23_O` -> `track-23_`), so weather-variant
        // siblings (`track-23_E_textures.rbz`, `track-23_M_textures.rbz`) are indexed without
        // scanning all 90 unrelated stages in `Maps/`.
        let same_track_prefix = stem_lower
            .rsplit_once('_')
            .map(|(head, _)| format!("{head}_"));

        // 4. Sibling `*_textures.rbz` in the same stage folder (or matching siblings in `Maps/`).
        if let Some(dir) = stem_path.parent() {
            let in_root_maps = dir == maps_dir;
            let mut siblings = Vec::new();
            if let Ok(rd) = fs::read_dir(dir) {
                for entry in rd.flatten() {
                    let p = entry.path();
                    if p == primary_rbz {
                        continue;
                    }
                    let Some(name) = p.file_name().and_then(|n| n.to_str()) else {
                        continue;
                    };
                    let low = name.to_ascii_lowercase();
                    if !low.ends_with("_textures.rbz") {
                        continue;
                    }
                    let allowed = if !in_root_maps {
                        true
                    } else {
                        remap_target_archives.contains(&low)
                            || same_track_prefix
                                .as_deref()
                                .is_some_and(|pref| low.starts_with(pref))
                    };
                    if allowed {
                        siblings.push(p);
                    }
                }
            }
            siblings.sort();
            for sib in siblings {
                idx.index_rbz(&sib, &cond, 10, cache);
            }
            // Loose .dds files inside stage subfolder (or Textures/)
            if !in_root_maps {
                idx.index_loose_dir(dir, 2);
            }
        }

        let global_tex = game_root.join("Textures");
        if global_tex.is_dir() {
            idx.index_loose_dir(&global_tex, 20);
        }

        idx
    }

    fn index_rbz(&mut self, archive: &Path, cond: &str, base_prio: u8, cache: &AssetCache) {
        let stamped = StampedPath::from_path(archive);
        let entries: Arc<[String]> = if let Some(ref sp) = stamped
            && let Some(cached) = cache.get_archive_dir(sp)
        {
            cached
        } else {
            let Ok(list) = list_rbz_entries(archive) else {
                return;
            };
            let arc: Arc<[String]> = list.into();
            if let Some(ref sp) = stamped {
                cache.insert_archive_dir(sp, Arc::clone(&arc));
            }
            arc
        };
        if let Some(sp) = stamped {
            self.archive_stamps.insert(archive.to_path_buf(), sp);
        }
        let archive_stem = archive
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let archive_prefix = if archive_stem.is_empty() {
            String::new()
        } else {
            format!("{archive_stem}/")
        };
        for entry in entries.iter() {
            let norm = entry.replace('\\', "/").to_ascii_lowercase();
            if !norm.ends_with(".dds") {
                continue;
            }
            let cond_penalty: u8 = if norm.contains(&format!("/{cond}/")) || norm.starts_with(&format!("{cond}/")) {
                0
            } else if cond == "wet" && (norm.contains("/damp/") || norm.starts_with("damp/")) {
                1
            } else if norm.contains("/dry/") || norm.contains("/normal/") {
                if cond == "wet" { 2 } else { 1 }
            } else if norm.contains("/new/") {
                3
            } else {
                4
            };
            let prio = base_prio.saturating_add(cond_penalty);
            let src = TexSource::Rbz {
                archive: archive.to_path_buf(),
                entry: entry.clone(),
            };
            if !archive_prefix.is_empty() && !norm.starts_with(&archive_prefix) {
                self.by_path
                    .entry(format!("{archive_prefix}{norm}"))
                    .or_insert_with(|| src.clone());
            }
            self.insert(norm, prio, src);
        }
    }

    fn index_loose_dir(&mut self, dir: &Path, base_prio: u8) {
        let mut stack = vec![dir.to_path_buf()];
        while let Some(cur) = stack.pop() {
            let Ok(rd) = fs::read_dir(&cur) else {
                continue;
            };
            for entry in rd.flatten() {
                let p = entry.path();
                if p.is_dir() {
                    stack.push(p);
                } else if p
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("dds"))
                {
                    let norm = p.to_string_lossy().replace('\\', "/").to_ascii_lowercase();
                    self.insert(norm, base_prio, TexSource::Loose(p));
                }
            }
        }
    }

    fn insert(&mut self, norm_path: String, prio: u8, src: TexSource) {
        self.by_path
            .entry(norm_path.clone())
            .or_insert_with(|| src.clone());
        let base = norm_path
            .rsplit('/')
            .next()
            .unwrap_or(&norm_path)
            .to_string();
        let should_replace = self
            .by_basename
            .get(&base)
            .is_none_or(|(old_p, _)| prio < *old_p);
        if should_replace {
            self.by_basename.insert(base.clone(), (prio, src.clone()));
        }
        if let Some(stem) = base.strip_suffix(".dds") {
            let should_replace_stem = self
                .by_stem
                .get(stem)
                .is_none_or(|(old_p, _)| prio < *old_p);
            if should_replace_stem {
                self.by_stem.insert(stem.to_string(), (prio, src));
            }
        }
    }

    fn has_remaps(&self) -> bool {
        !self.overlay_remap.is_empty() || self.base_remap.as_deref().is_some_and(|m| !m.is_empty())
    }

    fn lookup_remap(&self, key: &str) -> Option<&str> {
        self.overlay_remap
            .resolve(key)
            .or_else(|| self.base_remap.as_deref().and_then(|m| m.resolve(key)))
    }

    fn resolve_remapped_source(&self, probe: &str) -> Option<&TexSource> {
        let mut cur = self.lookup_remap(probe)?;
        for _ in 0..3 {
            if let Some(src) = self.by_path.get(cur) {
                return Some(src);
            }
            let prefixed = format!("{}/{}", self.stem_tex_prefix, cur);
            if let Some(src) = self.by_path.get(&prefixed) {
                return Some(src);
            }
            if let Some(next) = self
                .lookup_remap(cur)
                .or_else(|| self.lookup_remap(&prefixed))
            {
                cur = next;
            } else {
                break;
            }
        }
        None
    }

    fn load_texture(
        &mut self,
        raw_name: &str,
        cache: &AssetCache,
        cancel: Option<&AtomicBool>,
    ) -> Result<Option<TextureAsset>> {
        let norm = raw_name.trim().replace('\\', "/").to_ascii_lowercase();
        let base = norm.rsplit('/').next().unwrap_or(&norm);

        let mut candidates = Vec::with_capacity(4);
        candidates.push(base.to_string());
        if let Some(s) = base.strip_suffix(".tga") {
            candidates.push(format!("{s}.dds"));
        }
        if let Some(s) = base.strip_suffix(".bmp") {
            candidates.push(format!("{s}.dds"));
        }

        let mut found: Option<TexSource> = None;

        // 1. Exact condition-qualified path in primary archive (if present verbatim).
        for cand in &candidates {
            let exact = format!("{}/{}/{}", self.stem_tex_prefix, self.cond, cand);
            if let Some(src) = self.by_path.get(&exact) {
                found = Some(src.clone());
                break;
            }
        }

        // 2. Authoritative `TextureFilenameMap.dat` / `TextureFilenameMap*.ini` remaps
        // (checked BEFORE generic basename fallback so e.g. `151-Bergheim` `wet->damp`
        // remaps never fall back to `dry/`).
        if found.is_none() && self.has_remaps() {
            'remap_outer: for cand in &candidates {
                let probes = [
                    format!("{}/{}/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}/normal/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}/new/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}", self.stem_tex_prefix, cand),
                ];
                for probe in &probes {
                    if let Some(src) = self.resolve_remapped_source(probe) {
                        found = Some(src.clone());
                        break 'remap_outer;
                    }
                }
            }
            if found.is_none() {
                found = self.resolve_remapped_source(&norm).cloned();
            }
        }

        // 3. Priority-ordered basename & stem fallback across primary + same-track sibling archives.
        if found.is_none() {
            for cand in &candidates {
                if let Some((_, src)) = self.by_basename.get(cand) {
                    found = Some(src.clone());
                    break;
                }
            }
        }
        if found.is_none()
            && let Some(stem) = base.rsplit_once('.').map(|(s, _)| s)
            && let Some((_, src)) = self.by_stem.get(stem)
        {
            found = Some(src.clone());
        }

        let Some(src) = found else {
            return Ok(None);
        };
        let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
        match src {
            TexSource::Loose(p) => {
                let sp = StampedPath::from_path(&p);
                if let Some(ref sp) = sp
                    && let Some(CachedTexture::Dds(img)) = cache.get_loose_texture(sp)
                {
                    return Ok(Some(TextureAsset::SharedDds {
                        name: raw_name.to_string(),
                        image: img,
                    }));
                }
                if is_cancelled() {
                    return Err(RenderError::Cancelled);
                }
                let Ok(bytes) = fs::read(&p) else {
                    return Ok(None);
                };
                let Ok(image) = DdsImage::parse(&bytes) else {
                    return Ok(None);
                };
                if is_cancelled() {
                    return Err(RenderError::Cancelled);
                }
                let arc = Arc::new(image);
                if let Some(ref sp) = sp {
                    cache.insert_loose_texture(sp, CachedTexture::Dds(Arc::clone(&arc)));
                }
                Ok(Some(TextureAsset::SharedDds {
                    name: raw_name.to_string(),
                    image: arc,
                }))
            }
            TexSource::Rbz { archive, entry } => {
                let sp = self
                    .archive_stamps
                    .get(&archive)
                    .cloned()
                    .or_else(|| StampedPath::from_path(&archive));
                if let Some(ref sp) = sp
                    && let Some(CachedTexture::Dds(img)) = cache.get_archive_texture(sp, &entry)
                {
                    return Ok(Some(TextureAsset::SharedDds {
                        name: raw_name.to_string(),
                        image: img,
                    }));
                }
                if is_cancelled() {
                    return Err(RenderError::Cancelled);
                }
                let rbz = match self.open_archives.entry(archive.clone()) {
                    std::collections::hash_map::Entry::Occupied(o) => o.into_mut(),
                    std::collections::hash_map::Entry::Vacant(v) => {
                        let Ok(opened) = OpenRbzArchive::open(&archive) else {
                            return Ok(None);
                        };
                        v.insert(opened)
                    }
                };
                let Ok(bytes) = rbz.read_entry(&entry) else {
                    return Ok(None);
                };
                let Ok(image) = DdsImage::parse(&bytes) else {
                    return Ok(None);
                };
                if is_cancelled() {
                    return Err(RenderError::Cancelled);
                }
                let arc = Arc::new(image);
                if let Some(ref sp) = sp {
                    cache.insert_archive_texture(sp, &entry, CachedTexture::Dds(Arc::clone(&arc)));
                }
                Ok(Some(TextureAsset::SharedDds {
                    name: raw_name.to_string(),
                    image: arc,
                }))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn s5b_l11_stage_opacity_map_ini_authoritative_and_narrowed_fallback() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_s5b_l11_opacity_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        let stem = tmp.join("test_stage");
        fs::write(
            stem.with_extension("ini"),
            "[FENCE01.tga]\r\nOpacityMap=false\r\n[ObjectTexturePlateOpaque.dds]\r\nOpacityMap=true\r\n",
        )
        .unwrap();

        let map = load_stage_opacity_map(&stem);
        let make_ref = |name: &str| LbsTextureRef {
            filename: name.to_string(),
            flags: [0; 4],
        };
        // INI OpacityMap=false overrides "fence" substring fallback; OpacityMap=true enables cutout.
        assert!(!is_texture_transparent(&make_ref("FENCE01.tga"), &map));
        assert!(is_texture_transparent(&make_ref("ObjectTexturePlateOpaque.dds"), &map));

        // Fallback (when absent from INI) excludes wood tree trunks and "street" while keeping foliage.
        let empty = BTreeMap::new();
        assert!(!is_texture_transparent(&make_ref("br_trees_n_02_trunk_opt.dds"), &empty));
        assert!(!is_texture_transparent(&make_ref("street_curb_01.dds"), &empty));
        assert!(is_texture_transparent(&make_ref("pine_tree_canopy.dds"), &empty));
        let _ = fs::remove_dir_all(&tmp);
    }
}
