//! Loads RBR 1.02 + RSF stages (`.lbs`/`.lb2`, `.ini`, `_textures.rbz`, `TextureFilenameMap*.ini`,
//! `TrackSettings*.ini`, `.dls`) into a GPU-ready [`SceneData`].

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use glam::{Mat4, Vec3};
use rbr_formats::dat::DatArchive;
use rbr_formats::dds::DdsImage;
use rbr_formats::dls::DlsFile;
use rbr_formats::fnc::FncFile;
use rbr_formats::ini::{IniDoc, TextureFilenameMap, parse_stage_texture_info};
use rbr_formats::lbs::{
    LbsStageGeometry, LbsTextureRef, LbsUvAddressMode, LbsVertex, decode_lbs_flags2,
};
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
/// High-bit tag matching `rbr_physics::LBS_PROP_KEY_BIT` so classic `.lbs` `(1,6)` placements
/// never collide with sequential BTB `CollisionModel == 1` `prop_id` values (`RR-10`).
const LBS_PROP_KEY_BIT: u32 = 0x8000_0000;

/// Road/surface wear texture variant inside `Maps/*_textures.rbz` (`RR-11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum StageWear {
    New,
    #[default]
    Normal,
    Worn,
}

impl StageWear {
    #[must_use]
    pub const fn as_folder(self) -> &'static str {
        match self {
            Self::New => "new",
            Self::Normal => "normal",
            Self::Worn => "worn",
        }
    }
}

/// Options controlling stage loading.
#[derive(Debug, Clone)]
pub struct StageLoadOptions {
    /// Relative stage stem under `game_root` without extension (e.g. `"Maps/track-10_O"` or
    /// `"Maps/127-Loch Ard/track-127_N"`).
    pub stage_stem: String,
    /// Preferred moisture / condition subfolder inside `*_textures.rbz` (e.g. `"dry"`, `"damp"`, `"wet"`).
    pub condition: String,
    /// Preferred surface wear variant (`new`/`normal`/`worn`, default `Normal`; `RR-11`).
    pub wear: StageWear,
}

impl StageLoadOptions {
    #[must_use]
    pub fn new(stage_stem: impl Into<String>) -> Self {
        Self {
            stage_stem: stage_stem.into(),
            condition: "dry".to_string(),
            wear: StageWear::Normal,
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
    scene.stage_animation_groups = stage.header.animation_groups.clone();
    if let Ok(dls_bytes) = fs::read(stem_path.with_extension("dls"))
        && let Ok(dls) = DlsFile::parse(&dls_bytes)
        && let Some(dl) = dls.driveline_set()
    {
        scene.stage_animation_triggers = dl.animation_triggers.clone();
    }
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
    // `TextureFilenameMap*.ini`, and loose textures, plus sibling `<stem>.ini` `OpacityMap` and
    // `ShadowTexture*` / `SpecularTexture*` metadata (`RR-8`, `RR-11`).
    progress(0.20, "INDEXING STAGE TEXTURES");
    let mut tex_index =
        StageTextureIndex::build(game_root, &stem_path, &opts.condition, opts.wear, cache);
    let stage_ini_doc = fs::read(stem_path.with_extension("ini"))
        .ok()
        .map(|b| IniDoc::parse_bytes(&b));
    let stage_opacity_map = stage_ini_doc
        .as_ref()
        .map(extract_stage_opacity_map)
        .unwrap_or_default();
    let stage_tex_info = stage_ini_doc
        .as_ref()
        .map(parse_stage_texture_info)
        .unwrap_or_default();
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
    // Load classic `.lbs` `ShadowTexture<N>` (raw `shadow_*.dat` linear L8 lightmaps or DDS)
    // & `SpecularTexture<N>` (`RR-8`).
    let mut shadow_tex_map: Vec<Option<usize>> =
        Vec::with_capacity(stage_tex_info.shadow_textures.len());
    for name in &stage_tex_info.shadow_textures {
        if name.is_empty() {
            shadow_tex_map.push(None);
            continue;
        }
        if let Some(asset) = tex_index.load_shadow_texture(name, cache, cancel)? {
            shadow_tex_map.push(Some(scene.push_linear_texture(asset)));
        } else {
            shadow_tex_map.push(None);
        }
    }
    let mut spec_tex_map: Vec<Option<usize>> =
        Vec::with_capacity(stage_tex_info.specular_textures.len());
    for name in &stage_tex_info.specular_textures {
        if name.is_empty() {
            spec_tex_map.push(None);
            continue;
        }
        if let Some(asset) = tex_index.load_texture(name, cache, cancel)? {
            spec_tex_map.push(Some(scene.push_texture(asset)));
        } else {
            spec_tex_map.push(None);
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
                    uv_address_u: LbsUvAddressMode::Repeat,
                    uv_address_v: LbsUvAddressMode::Repeat,
                    two_pass_foliage: false,
                },
            );
        }
    }

    // 2. GeomBlocks (terrain & road with 9 vertex stream types + LOD buckets + Shadow/Specular maps)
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
                scene.vertices.push(convert_lbs_geom_vertex(v));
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
            let tex2 = if rc.has_shadow && rc.shadow_tex_idx >= 0 {
                shadow_tex_map
                    .get(rc.shadow_tex_idx as usize)
                    .copied()
                    .flatten()
            } else {
                None
            };
            let tex3 = if rc.has_specular && rc.spec_tex_idx >= 0 {
                spec_tex_map
                    .get(rc.spec_tex_idx as usize)
                    .copied()
                    .flatten()
            } else {
                None
            };
            let shader_mode = if tex2.is_some() || tex3.is_some() {
                BtbShaderMode::LbsShadowSpec
            } else {
                BtbShaderMode::Standard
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
                min_draw_dist: 0.0,
                max_draw_dist: 0.0,
                vertex_offset: vbase,
                first_index: ibase + rc.start_index,
                index_count: rc.prim_count * 3,
                tex0,
                tex1,
                tex2,
                tex3,
                has_second_tex: has_second,
                vert_lerp_blend: false,
                btb_shader_mode: shader_mode,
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
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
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
        // `RF-10` / `RR-11`: `decode_lbs_flags2` (`HedgeHog3D.dll!0x10050d10..0x10050d96`):
        // - bit 0 (`two_sided`) selects `D3DCULL_NONE` (`double_sided_opaque_pipeline` for solids)
        // - bits 4/6 & 5/7 select per-draw UV `Repeat`/`Mirror`/`Clamp`
        // - transparent foliage uses two-pass core (`200/255`) + alpha-blended fringe (`0.0`).
        let (two_sided, addr_u, addr_v) = decode_lbs_flags2(mesh.flags2);
        let is_cutout = mesh.list_index == 1 || t0_trans;
        let layer = if is_cutout || two_sided {
            RenderLayer::Cutout
        } else {
            RenderLayer::Opaque
        };
        push_simple_mesh(
            &mut scene,
            &mesh.vertices,
            &mesh.indices,
            None,
            DrawSpec {
                layer,
                lod: LodClass::Always,
                bounds_center: center,
                tex0,
                tex1,
                has_second_tex: has_second,
                alpha_cutout: is_cutout,
                alpha_ref: if is_cutout { 200.0 / 255.0 } else { 0.0 },
                is_sky: false,
                emissive_boost: 0.0,
                start_clock_lamp: None,
                uv_address_u: addr_u,
                uv_address_v: addr_v,
                two_pass_foliage: is_cutout,
            },
        );
    }

    // 4. InteractiveObjects (start clock, rally triangles, signs, barriers, gantries)
    for io in &stage.interactive_objects {
        let is_start_clock = io.name.eq_ignore_ascii_case("START_CLOCK");
        let valid_insts: Vec<(u32, Mat4)> = io
            .instances
            .iter()
            .filter_map(|inst| {
                let mat = Mat4::from_cols_array_2d(&inst.to_col_major_mat4());
                let pos = mat.w_axis.truncate();
                if is_valid_stage_pos(pos) {
                    if is_start_clock && scene.start_clock_matrix.is_none() {
                        scene.start_clock_matrix = Some(mat);
                    }
                    Some((inst.id, mat))
                } else {
                    None
                }
            })
            .collect();
        if valid_insts.is_empty() {
            continue;
        }

        // `RR-10`: Place ALL non-`START_CLOCK` InteractiveObjects (both repeated and singletons)
        // into `scene.instanced_groups` with `source_prop_id = LBS_PROP_KEY_BIT | inst.id`, so
        // knocked classic props dynamically replace their static placement matrix with the live
        // 6-DOF tumbling matrix while rendering their authentic textured `.lbs` mesh!
        if !is_start_clock {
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
                let (two_sided, addr_u, addr_v) = decode_lbs_flags2(mesh.flags2);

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

                let mut pos_instances = Vec::with_capacity(valid_insts.len());
                let mut neg_instances = Vec::new();
                for &(inst_id, mat) in &valid_insts {
                    let (bmin, bmax) = transform_aabb(mat, local_min, local_max);
                    if !is_valid_stage_pos(bmin) || !is_valid_stage_pos(bmax) {
                        continue;
                    }
                    let source_prop_id =
                        (inst_id != 0).then_some(LBS_PROP_KEY_BIT | (inst_id & !LBS_PROP_KEY_BIT));
                    let inst = StaticInstance {
                        gpu: GpuInstance::from_mat4(mat),
                        bounds_min: bmin,
                        bounds_max: bmax,
                        min_draw_dist: 0.0,
                        max_draw_dist: 0.0,
                        lod: LodClass::Always,
                        source_prop_id,
                    };
                    if mat.determinant() < 0.0 {
                        neg_instances.push(inst);
                    } else {
                        pos_instances.push(inst);
                    }
                }

                let make_group = |first_index: u32, instances: Vec<StaticInstance>| InstancedDrawGroup {
                    layer: if t0_trans || two_sided {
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
                    alpha_ref: if t0_trans { 0.4 } else { 0.0 },
                    has_transparent_pass: false,
                    btb_up_normal: false,
                    btb_vertex_shade: false,
                    lit: false,
                    base_color: [1.0; 4],
                    shininess: 0.0,
                    uv_address_u: addr_u,
                    uv_address_v: addr_v,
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

        for &(_, mat) in &valid_insts {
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
                let (two_sided, addr_u, addr_v) = decode_lbs_flags2(mesh.flags2);
                push_simple_mesh(
                    &mut scene,
                    &mesh.vertices,
                    &mesh.indices,
                    Some(mat),
                    DrawSpec {
                        layer: if t0_trans || two_sided {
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
                        alpha_ref: if t0_trans { 0.4 } else { 0.0 },
                        is_sky: false,
                        emissive_boost,
                        start_clock_lamp,
                        uv_address_u: addr_u,
                        uv_address_v: addr_v,
                        two_pass_foliage: false,
                    },
                );
            }
        }
    }

    // 5. Classic `.lbs` `(1, 8)` Water surfaces (`HedgeHog3D.dll!0x10057080`, `RR-4`)
    for face in &stage.water_faces {
        for wm in &face.meshes {
            if wm.vertices.is_empty() || wm.indices.len() < 3 {
                continue;
            }
            let (tex0, _) = resolve_tex_slot(&lbs_tex_map, wm.tex0.map(|t| t.tex_idx));
            let (tex1, has_second) = match wm.tex1 {
                Some(t) if t.tex_idx >= 0 => {
                    let (idx, _) = resolve_tex_slot(&lbs_tex_map, Some(t.tex_idx));
                    (Some(idx), true)
                }
                _ => (None, false),
            };
            let scroll0 = wm.tex0.and_then(|t| t.uv_scroll).unwrap_or([0.04, 0.02]);
            let scroll1 = wm.tex1.and_then(|t| t.uv_scroll).unwrap_or([-0.02, 0.03]);
            let (_, addr_u, addr_v) = decode_lbs_flags2(wm.flags2);
            let vbase = scene.vertices.len() as u32;
            let ibase = scene.indices.len() as u32;
            let mut bmin = Vec3::splat(f32::INFINITY);
            let mut bmax = Vec3::splat(f32::NEG_INFINITY);
            scene.vertices.reserve(wm.vertices.len());
            for v in &wm.vertices {
                let mut gv = convert_lbs_vertex(v);
                gv.uv2 = scroll0;
                gv.uv3 = scroll1;
                let vp = Vec3::from(gv.position);
                if is_valid_stage_pos(vp) {
                    bmin = bmin.min(vp);
                    bmax = bmax.max(vp);
                } else {
                    gv.position = [0.0, 0.0, 0.0];
                }
                scene.vertices.push(gv);
            }
            let tri_count = wm.indices.len() / 3;
            scene.indices.reserve(tri_count * 3);
            for tri in wm.indices.as_chunks::<3>().0 {
                scene.indices.push(u32::from(tri[0]));
                scene.indices.push(u32::from(tri[1]));
                scene.indices.push(u32::from(tri[2]));
            }
            if bmin.is_finite() && bmax.is_finite() {
                scene.draws.push(DrawSurface {
                    layer: RenderLayer::Transparent,
                    lod: LodClass::Always,
                    bounds_center: (bmin + bmax) * 0.5,
                    bounds_min: bmin,
                    bounds_max: bmax,
                    min_draw_dist: 0.0,
                    max_draw_dist: 0.0,
                    vertex_offset: vbase,
                    first_index: ibase,
                    index_count: (tri_count * 3) as u32,
                    tex0,
                    tex1,
                    tex2: None,
                    tex3: None,
                    has_second_tex: has_second,
                    vert_lerp_blend: false,
                    btb_shader_mode: BtbShaderMode::LbsWater,
                    specular_color: [1.0, 1.0, 1.0],
                    alpha_cutout: false,
                    alpha_ref: 0.0,
                    lit: false,
                    is_sky: false,
                    emissive_boost: 0.0,
                    base_color: [0.88, 0.94, 0.98, 0.78],
                    shininess: 64.0,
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
                    uv_address_u: addr_u,
                    uv_address_v: addr_v,
                    lamp_role: None,
                    car_plastic_opacity: false,
                });
            }
        }
    }

    // 6. Classic `.fnc` stage fences + `Textures/fence.dat` (`RBR!0x00604610..0x006058c0`, `RR-4`)
    append_fnc_stage_fences(game_root, &stem_path, &mut scene);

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
    uv_address_u: LbsUvAddressMode,
    uv_address_v: LbsUvAddressMode,
    two_pass_foliage: bool,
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

    let draw = DrawSurface {
        layer: spec.layer,
        lod: spec.lod,
        bounds_center,
        bounds_min,
        bounds_max,
        min_draw_dist: 0.0,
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
        uv_address_u: spec.uv_address_u,
        uv_address_v: spec.uv_address_v,
        lamp_role: None,
        car_plastic_opacity: false,
    };
    scene.draws.push(draw.clone());
    if spec.two_pass_foliage {
        // Retail `HedgeHog3D.dll!0x10050df6..0x10051097` two-pass foliage fringe (`AlphaRef=0, ZWrite=0`).
        let mut fringe = draw;
        fringe.layer = RenderLayer::Transparent;
        fringe.alpha_cutout = false;
        fringe.alpha_ref = 0.0;
        scene.draws.push(fringe);
    }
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
        weights: [0.0, 0.0],
    }
}

/// Converts a classic `.lbs` `GeomBlocks` vertex while forwarding baked `uv_shadow` (`uv2`),
/// dedicated `uv_spec` (`uv3`), and `[shadow_strength, spec_strength]` (`weights`) for
/// `BtbShaderMode::LbsShadowSpec` (`RR-8`, `RR2-3`).
fn convert_lbs_geom_vertex(v: &LbsVertex) -> GpuVertex {
    let uv1 = if v.has_uv1 { v.uv1 } else { v.uv0 };
    let uv3 = if v.has_specular { v.uv_spec } else { v.uv0 };
    let sh_str = if v.shadow_strength.is_finite() {
        v.shadow_strength.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let sp_str = if v.has_specular && v.spec_strength.is_finite() {
        v.spec_strength.clamp(0.0, 1.0)
    } else {
        0.0
    };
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
        uv2: v.uv_shadow,
        uv3,
        weights: [sh_str, sp_str],
    }
}

/// Builds renderable posts and textured span quads for sibling `<stem>.fnc` stage fences using
/// `Textures/fence.dat` (`RBR!0x00604610`, `0x00604960`, `0x006058c0`, `RR-4`).
fn append_fnc_stage_fences(game_root: &Path, stem_path: &Path, scene: &mut SceneData) {
    let fnc_path = stem_path.with_extension("fnc");
    let Ok(fnc_bytes) = fs::read(&fnc_path) else {
        return;
    };
    let Ok(fnc) = FncFile::parse(&fnc_bytes) else {
        return;
    };
    if fnc.fences.is_empty() {
        return;
    }

    // Load referenced `.fnc` textures from `Textures/fence.dat` (`CHELALIC` `.dat` archive).
    let dat_bytes = fs::read(game_root.join("Textures/fence.dat")).ok();
    let dat_archive = dat_bytes
        .as_deref()
        .and_then(|b| DatArchive::parse(b).ok());
    let mut fnc_tex_slots: Vec<usize> = Vec::with_capacity(fnc.texture_names.len());
    for raw_name in &fnc.texture_names {
        let base_dds = format!("{}.dds", raw_name.trim());
        let mut slot = 0usize;
        if let (Some(bytes), Some(arch)) = (dat_bytes.as_deref(), dat_archive.as_ref())
            && let Some(entry) = arch
                .entries
                .iter()
                .find(|e| !e.is_dir && e.name.eq_ignore_ascii_case(&base_dds))
            && let Some(slice) = arch.entry_bytes(bytes, entry)
            && let Ok(dds) = DdsImage::parse(slice)
        {
            slot = scene.push_texture(TextureAsset::Dds {
                name: base_dds.clone(),
                image: dds,
            });
        }
        fnc_tex_slots.push(slot);
    }

    let resolve_fnc_tex = |idx: u32| -> usize {
        fnc_tex_slots
            .get(idx as usize)
            .copied()
            .unwrap_or_else(|| fnc_tex_slots.first().copied().unwrap_or(0))
    };
    let decode_bgra = |c: u32| -> [f32; 4] {
        let [b, g, r, a] = c.to_le_bytes();
        let af = if a == 0 { 1.0 } else { f32::from(a) / 255.0 };
        [
            f32::from(r) / 255.0,
            f32::from(g) / 255.0,
            f32::from(b) / 255.0,
            af,
        ]
    };

    /// Retail `g_fenceTypes` table (`RichardBurnsRally_SSE.exe!0x007d81a0`, stride `0x2c`, `RR2-2`):
    /// 0-based indexed by `chain.attrs[0]` (span ribbon style) and `chain.attrs[1]` (post UV style).
    #[derive(Clone, Copy)]
    struct RetailFenceStyle {
        band_height: f32,
        u0: f32,
        v0: f32,
        u1: f32,
        v1: f32,
        layers: u32,
        layer_step: f32,
    }
    const RETAIL_FENCE_STYLES: [RetailFenceStyle; 15] = [
        // 0: rally tape (0.074 m band, 14x U tile)
        RetailFenceStyle { band_height: 0.074, u0: 0.0,   v0: 0.0,   u1: 14.0,  v1: 1.0,    layers: 1, layer_step: 0.0 },
        // 1: rally tape wide (0.074 m band, 28x U tile)
        RetailFenceStyle { band_height: 0.074, u0: 0.0,   v0: 0.0,   u1: 28.0,  v1: 1.0,    layers: 1, layer_step: 0.0 },
        // 2: crowd netting (0.900 m band, 32x U, 27.125x V tile)
        RetailFenceStyle { band_height: 0.900, u0: 0.0,   v0: 0.0,   u1: 32.0,  v1: 27.125, layers: 1, layer_step: 0.0 },
        // 3: crowd netting wide (0.900 m band, 64x U, 27.125x V tile)
        RetailFenceStyle { band_height: 0.900, u0: 0.0,   v0: 0.0,   u1: 64.0,  v1: 27.125, layers: 1, layer_step: 0.0 },
        // 4..5: post UV sub-rect 0 (`Signs_road.dds` strip)
        RetailFenceStyle { band_height: 0.074, u0: 0.961, v0: 0.031, u1: 0.992, v1: 0.730,  layers: 1, layer_step: 0.0 },
        RetailFenceStyle { band_height: 0.900, u0: 0.961, v0: 0.031, u1: 0.992, v1: 0.730,  layers: 1, layer_step: 0.0 },
        // 6..7: post UV sub-rect 1
        RetailFenceStyle { band_height: 0.074, u0: 0.816, v0: 0.031, u1: 0.848, v1: 0.730,  layers: 1, layer_step: 0.0 },
        RetailFenceStyle { band_height: 0.900, u0: 0.816, v0: 0.031, u1: 0.848, v1: 0.730,  layers: 1, layer_step: 0.0 },
        // 8..9: post UV sub-rect 2
        RetailFenceStyle { band_height: 0.074, u0: 0.863, v0: 0.027, u1: 0.895, v1: 0.730,  layers: 1, layer_step: 0.0 },
        RetailFenceStyle { band_height: 0.900, u0: 0.863, v0: 0.027, u1: 0.895, v1: 0.730,  layers: 1, layer_step: 0.0 },
        // 10..11: post UV sub-rect 3
        RetailFenceStyle { band_height: 0.074, u0: 0.910, v0: 0.027, u1: 0.941, v1: 0.730,  layers: 1, layer_step: 0.0 },
        RetailFenceStyle { band_height: 0.900, u0: 0.910, v0: 0.027, u1: 0.941, v1: 0.730,  layers: 1, layer_step: 0.0 },
        // 12..13: barbed wire (2 layers dropped by 0.4 m, 0.074 m band)
        RetailFenceStyle { band_height: 0.074, u0: 0.0,   v0: 0.0,   u1: 14.0,  v1: 1.0,    layers: 2, layer_step: 0.4 },
        RetailFenceStyle { band_height: 0.074, u0: 0.0,   v0: 0.0,   u1: 28.0,  v1: 1.0,    layers: 2, layer_step: 0.4 },
        // 14: barbed wire post UV sub-rect
        RetailFenceStyle { band_height: 0.074, u0: 0.0,   v0: 0.0,   u1: 1.0,   v1: 1.0,    layers: 2, layer_step: 0.4 },
    ];
    /// Retail span top elevation above post foot (`RBR!0x00604610` `[0x795e14] = 1.0f`).
    const SPAN_TOP_Y: f32 = 1.0;
    /// Retail post height & half-width (`RBR!0x00604960` `[0x72e954] = 1.1f`, `[0x73569c] = 0.015f`).
    const POST_HEIGHT: f32 = 1.1;
    const ROD_HW: f32 = 0.015;

    for chain in &fnc.fences {
        if chain.posts.len() < 2 {
            continue;
        }
        let span_style = RETAIL_FENCE_STYLES
            .get(chain.attrs[0] as usize)
            .copied()
            .unwrap_or(RETAIL_FENCE_STYLES[0]);
        let post_style = RETAIL_FENCE_STYLES
            .get(chain.attrs[1] as usize)
            .copied()
            .unwrap_or(RETAIL_FENCE_STYLES[4]);
        let span_tex = resolve_fnc_tex(chain.attrs[2]);
        let post_tex = resolve_fnc_tex(chain.attrs[3]);

        // 1. Span quads connecting consecutive posts (`EmitRails` / `E90Seg::Emit`) using the retail
        //    style band `[top - band_height, top]` across `span_style.layers` (1 for tape/net, 2 for wire).
        let svbase = scene.vertices.len() as u32;
        let sibase = scene.indices.len() as u32;
        let mut smin = Vec3::splat(f32::INFINITY);
        let mut smax = Vec3::splat(f32::NEG_INFINITY);
        let mut span_v_local = 0u32;
        for w in chain.posts.windows(2) {
            let p0 = Vec3::from(w[0].position);
            let p1 = Vec3::from(w[1].position);
            if !is_valid_stage_pos(p0) || !is_valid_stage_pos(p1) {
                continue;
            }
            let span_len = p0.distance(p1);
            if !span_len.is_finite() || span_len < 0.05 || span_len > 60.0 {
                continue;
            }
            let dir = (p1 - p0) / span_len;
            let n = Vec3::Y.cross(dir).normalize_or(Vec3::X).to_array();
            let c0 = decode_bgra(w[0].color_bgra);
            let c1 = decode_bgra(w[1].color_bgra);
            let uvs = [
                [span_style.u0, span_style.v1],
                [span_style.u0, span_style.v0],
                [span_style.u1, span_style.v0],
                [span_style.u1, span_style.v1],
            ];
            let cols = [c0, c0, c1, c1];

            for layer in 0..span_style.layers {
                let top_y = SPAN_TOP_Y - (layer as f32) * span_style.layer_step;
                let bot_y = top_y - span_style.band_height;
                let pts = [
                    p0 + Vec3::Y * bot_y,
                    p0 + Vec3::Y * top_y,
                    p1 + Vec3::Y * top_y,
                    p1 + Vec3::Y * bot_y,
                ];
                for p in pts {
                    smin = smin.min(p);
                    smax = smax.max(p);
                }
                for k in 0..4 {
                    scene.vertices.push(GpuVertex {
                        position: pts[k].to_array(),
                        normal: n,
                        color: cols[k],
                        uv0: uvs[k],
                        uv1: uvs[k],
                        uv2: uvs[k],
                        uv3: uvs[k],
                        weights: [0.0, 0.0],
                    });
                }
                scene.indices.extend_from_slice(&[
                    span_v_local,
                    span_v_local + 1,
                    span_v_local + 2,
                    span_v_local,
                    span_v_local + 2,
                    span_v_local + 3,
                ]);
                span_v_local += 4;
            }
        }
        let span_icount = scene.indices.len() as u32 - sibase;
        if span_icount > 0 && smin.is_finite() && smax.is_finite() {
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Cutout,
                lod: LodClass::Near,
                bounds_center: (smin + smax) * 0.5,
                bounds_min: smin,
                bounds_max: smax,
                min_draw_dist: 0.0,
                max_draw_dist: 260.0,
                vertex_offset: svbase,
                first_index: sibase,
                index_count: span_icount,
                tex0: span_tex,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [1.0, 1.0, 1.0],
                alpha_cutout: true,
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
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
            });
        }

        // 2. Vertical 4-sided post rods (`CFenceRenderer::EmitPosts`, height 1.1 m, half-width 0.015 m)
        //    mapped to the post style's UV sub-rect from `RBR!0x007d81a0`.
        let pvbase = scene.vertices.len() as u32;
        let pibase = scene.indices.len() as u32;
        let mut pmin = Vec3::splat(f32::INFINITY);
        let mut pmax = Vec3::splat(f32::NEG_INFINITY);
        let mut post_v_local = 0u32;
        for post in &chain.posts {
            let foot = Vec3::from(post.position);
            if !is_valid_stage_pos(foot) {
                continue;
            }
            let top = foot + Vec3::Y * POST_HEIGHT;
            let col = decode_bgra(post.color_bgra);
            let offsets = [
                Vec3::new(-ROD_HW, 0.0, -ROD_HW),
                Vec3::new(ROD_HW, 0.0, -ROD_HW),
                Vec3::new(ROD_HW, 0.0, ROD_HW),
                Vec3::new(-ROD_HW, 0.0, ROD_HW),
            ];
            let normals = [
                [0.0, 0.0, -1.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [-1.0, 0.0, 0.0],
            ];
            for side in 0..4 {
                let a = offsets[side];
                let b = offsets[(side + 1) % 4];
                let pts = [foot + a, top + a, top + b, foot + b];
                for p in pts {
                    pmin = pmin.min(p);
                    pmax = pmax.max(p);
                }
                let (pu0, pu1) = if side % 2 == 0 {
                    (post_style.u0, post_style.u1)
                } else {
                    (post_style.u1, post_style.u0)
                };
                let uvs = [
                    [pu0, post_style.v1],
                    [pu0, post_style.v0],
                    [pu1, post_style.v0],
                    [pu1, post_style.v1],
                ];
                for k in 0..4 {
                    scene.vertices.push(GpuVertex {
                        position: pts[k].to_array(),
                        normal: normals[side],
                        color: col,
                        uv0: uvs[k],
                        uv1: uvs[k],
                        uv2: uvs[k],
                        uv3: uvs[k],
                        weights: [0.0, 0.0],
                    });
                }
                scene.indices.extend_from_slice(&[
                    post_v_local,
                    post_v_local + 1,
                    post_v_local + 2,
                    post_v_local,
                    post_v_local + 2,
                    post_v_local + 3,
                ]);
                post_v_local += 4;
            }
        }
        let post_icount = scene.indices.len() as u32 - pibase;
        if post_icount > 0 && pmin.is_finite() && pmax.is_finite() {
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Cutout,
                lod: LodClass::Near,
                bounds_center: (pmin + pmax) * 0.5,
                bounds_min: pmin,
                bounds_max: pmax,
                min_draw_dist: 0.0,
                max_draw_dist: 220.0,
                vertex_offset: pvbase,
                first_index: pibase,
                index_count: post_icount,
                tex0: post_tex,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [1.0, 1.0, 1.0],
                alpha_cutout: false,
                alpha_ref: 0.0,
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
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Clamp,
                lamp_role: None,
                car_plastic_opacity: false,
            });
        }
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

fn extract_stage_opacity_map(doc: &IniDoc) -> BTreeMap<String, bool> {
    let mut out = BTreeMap::new();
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
    /// Raw `.dat` shadow lightmap streams (`shadow_0.dat` / `shadow_1.dat`, `RR-8`).
    shadow_by_path: BTreeMap<String, TexSource>,
    shadow_by_basename: BTreeMap<String, (u8, TexSource)>,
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
    /// Lowercased preferred surface wear folder (`"new"`, `"normal"`, `"worn"`; `RR-11`).
    wear: String,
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
        preferred_wear: StageWear,
        cache: &AssetCache,
    ) -> Self {
        let stem_lower = stem_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let cond = preferred_condition.to_ascii_lowercase();
        let wear = preferred_wear.as_folder().to_string();
        let mut idx = Self {
            by_basename: BTreeMap::new(),
            by_stem: BTreeMap::new(),
            by_path: BTreeMap::new(),
            shadow_by_path: BTreeMap::new(),
            shadow_by_basename: BTreeMap::new(),
            base_remap: None,
            overlay_remap: TextureFilenameMap::default(),
            archive_stamps: HashMap::new(),
            open_archives: HashMap::new(),
            stem_tex_prefix: format!("{stem_lower}_textures"),
            cond: cond.clone(),
            wear: wear.clone(),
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
            idx.index_rbz(&primary_rbz, &cond, &wear, 0, cache);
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
                idx.index_rbz(&sib, &cond, &wear, 20, cache);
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

    fn index_rbz(
        &mut self,
        archive: &Path,
        cond: &str,
        wear: &str,
        base_prio: u8,
        cache: &AssetCache,
    ) {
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
        let cond_seg = format!("/{cond}/");
        let cond_pref = format!("{cond}/");
        let wear_seg = format!("/{wear}/");
        let wear_pref = format!("{wear}/");
        for entry in entries.iter() {
            let norm = entry.replace('\\', "/").to_ascii_lowercase();
            if norm.ends_with(".dat") {
                let src = TexSource::Rbz {
                    archive: archive.to_path_buf(),
                    entry: entry.clone(),
                };
                self.shadow_by_path
                    .entry(norm.clone())
                    .or_insert_with(|| src.clone());
                if !archive_prefix.is_empty() && !norm.starts_with(&archive_prefix) {
                    self.shadow_by_path
                        .entry(format!("{archive_prefix}{norm}"))
                        .or_insert_with(|| src.clone());
                }
                let base = norm.rsplit('/').next().unwrap_or(&norm).to_string();
                let replace = self
                    .shadow_by_basename
                    .get(&base)
                    .is_none_or(|(old_p, _)| base_prio < *old_p);
                if replace {
                    self.shadow_by_basename.insert(base, (base_prio, src));
                }
                continue;
            }
            if !norm.ends_with(".dds") {
                continue;
            }
            let has_cond = norm.contains(&cond_seg) || norm.starts_with(&cond_pref);
            let has_wear = norm.contains(&wear_seg) || norm.starts_with(&wear_pref);
            let has_any_wear = norm.contains("/new/")
                || norm.starts_with("new/")
                || norm.contains("/normal/")
                || norm.starts_with("normal/")
                || norm.contains("/worn/")
                || norm.starts_with("worn/");
            let cond_penalty: u8 = if has_cond {
                if has_wear {
                    0
                } else if !has_any_wear {
                    1
                } else if norm.contains("/normal/") {
                    2
                } else {
                    3
                }
            } else if cond == "wet" && (norm.contains("/damp/") || norm.starts_with("damp/")) {
                if has_wear { 4 } else { 5 }
            } else if norm.contains("/dry/") || norm.starts_with("dry/") {
                let base = if cond == "wet" { 7 } else { 5 };
                if has_wear { base } else { base + 1 }
            } else if has_wear {
                9
            } else {
                11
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
                } else if let Some(ext) = p.extension().and_then(|e| e.to_str()) {
                    if ext.eq_ignore_ascii_case("dds") {
                        let norm = p.to_string_lossy().replace('\\', "/").to_ascii_lowercase();
                        self.insert(norm, base_prio, TexSource::Loose(p));
                    } else if ext.eq_ignore_ascii_case("dat") {
                        let norm = p.to_string_lossy().replace('\\', "/").to_ascii_lowercase();
                        let base = norm.rsplit('/').next().unwrap_or(&norm).to_string();
                        let src = TexSource::Loose(p);
                        self.shadow_by_path
                            .entry(norm)
                            .or_insert_with(|| src.clone());
                        let replace = self
                            .shadow_by_basename
                            .get(&base)
                            .is_none_or(|(old_p, _)| base_prio < *old_p);
                        if replace {
                            self.shadow_by_basename.insert(base, (base_prio, src));
                        }
                    }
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

        // 1. Exact condition + wear qualified path in primary archive (`RR-11`).
        for cand in &candidates {
            let exact_wear = format!("{}/{}/{}/{}", self.stem_tex_prefix, self.cond, self.wear, cand);
            if let Some(src) = self.by_path.get(&exact_wear) {
                found = Some(src.clone());
                break;
            }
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
                    format!("{}/{}/{}/{}", self.stem_tex_prefix, self.cond, self.wear, cand),
                    format!("{}/{}/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}/normal/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}/new/{}", self.stem_tex_prefix, self.cond, cand),
                    format!("{}/{}/worn/{}", self.stem_tex_prefix, self.cond, cand),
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

    /// Loads a classic `.lbs` `ShadowTexture<N>` stream (`shadow_0.dat` / `shadow_1.dat`),
    /// decoding retail's raw `(u32 w, u32 h, L8[w*h])` lightmap header (`RR-8`), with fallback to
    /// standard DDS textures for custom stages.
    fn load_shadow_texture(
        &mut self,
        raw_name: &str,
        cache: &AssetCache,
        cancel: Option<&AtomicBool>,
    ) -> Result<Option<TextureAsset>> {
        let norm = raw_name.trim().replace('\\', "/").to_ascii_lowercase();
        let base = norm.rsplit('/').next().unwrap_or(&norm);
        if !base.ends_with(".dat") {
            return self.load_texture(raw_name, cache, cancel);
        }
        let exact = format!("{}/{}", self.stem_tex_prefix, base);
        let found = self
            .shadow_by_path
            .get(&exact)
            .cloned()
            .or_else(|| self.shadow_by_path.get(&norm).cloned())
            .or_else(|| {
                self.lookup_remap(&exact)
                    .and_then(|t| self.shadow_by_path.get(t).cloned())
            })
            .or_else(|| self.shadow_by_basename.get(base).map(|(_, s)| s.clone()));
        let Some(src) = found else {
            return self.load_texture(raw_name, cache, cancel);
        };
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err(RenderError::Cancelled);
        }
        let bytes = match src {
            TexSource::Loose(p) => {
                let Ok(b) = fs::read(&p) else {
                    return Ok(None);
                };
                b
            }
            TexSource::Rbz { archive, entry } => {
                let rbz = match self.open_archives.entry(archive.clone()) {
                    std::collections::hash_map::Entry::Occupied(o) => o.into_mut(),
                    std::collections::hash_map::Entry::Vacant(v) => {
                        let Ok(opened) = OpenRbzArchive::open(&archive) else {
                            return Ok(None);
                        };
                        v.insert(opened)
                    }
                };
                let Ok(b) = rbz.read_entry(&entry) else {
                    return Ok(None);
                };
                b
            }
        };
        if let Some(asset) = decode_shadow_dat(raw_name, &bytes) {
            return Ok(Some(asset));
        }
        if let Ok(image) = DdsImage::parse(&bytes) {
            return Ok(Some(TextureAsset::Dds {
                name: raw_name.to_string(),
                image,
            }));
        }
        Ok(None)
    }
}

fn decode_shadow_dat(raw_name: &str, bytes: &[u8]) -> Option<TextureAsset> {
    if bytes.len() < 8 {
        return None;
    }
    let width = u32::from_le_bytes(bytes[0..4].try_into().ok()?);
    let height = u32::from_le_bytes(bytes[4..8].try_into().ok()?);
    if width == 0 || height == 0 || width > 8192 || height > 8192 {
        return None;
    }
    let px = (width as usize).checked_mul(height as usize)?;
    let l8 = bytes.get(8..8usize.checked_add(px)?)?;
    let mut data = Vec::with_capacity(px.checked_mul(4)?);
    for &v in l8 {
        data.extend_from_slice(&[v, v, v, 255]);
    }
    Some(TextureAsset::Rgba8 {
        name: raw_name.to_string(),
        width,
        height,
        data,
    })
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

        let ini_text = fs::read_to_string(stem.with_extension("ini")).unwrap();
        let doc = IniDoc::parse_str(&ini_text);
        let map = extract_stage_opacity_map(&doc);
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
