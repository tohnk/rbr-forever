//! Loads BTB / `rbr_rx.dll` stages (`RX_CONTENT/Tracks/<stage>/`) into a GPU-ready [`SceneData`].
//!
//! Independently derived from `Plugins/rbr_rx.dll` (`RXTRACK::LoadTrack` `0x1001fff0`,
//! `LoadMaterials` `0x1001d7e0`, `LoadGeometry` `0x1001eaa0`, `LoadSpawn` `0x1001f350`) and
//! `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx`:
//! - Parses `.x` (`xof 0303bin 0032`) meshes + `DeclData` (`BLENDWEIGHT` + `TEXCOORD1`) and
//!   `.xform` 64-byte D3D9 instance matrices from `Objects.zip`.
//! - Resolves `.dds`, `.jpg`, and `.png` diffuse/secondary textures from `Textures.zip`.
//! - Bakes directional sun + hemisphere ambient shading into vertex RGB while preserving
//!   `vertex.color.a` for `BTB_DiffuseVertLerp` blending (`colorA * (1 - w) + colorB * w`).
//! - Batches instanced geometry spatially by `(material, 250m grid cell, LOD)` for high FPS.
//!
//! Provenance: rbr_rx_dll:0x1001fff0, rbr_rx_dll:0x1001d7e0, rbr_rx_dll:0x1001eaa0, rbr_rx_dll:0x100183e0, rbr_rx_dll:0x10015890, rbr_rx_dll:0x10015600, rbr_rx_dll:0x10016700, rbr_rx_dll:0x10019c70, rbr_rx_dll:0x1001d510, rbr_rx_dll:0x100205b0, rbr_rx_dll:0x10020740

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use glam::{Mat4, Vec3};
use rbr_formats::btb::{BtbStage, BtbZipBundle, basename_lower};
use rbr_formats::dds::DdsImage;
use rbr_formats::lbs::LbsUvAddressMode;
use rbr_formats::xfile::{XMesh, parse_xforms};

use crate::asset_cache::{AssetCache, CachedTexture, StampedPath, global_asset_cache};
use crate::scene::{
    Atmosphere, BtbShaderMode, DrawSurface, GpuInstance, GpuVertex, InstancedDrawGroup, LodClass,
    RenderLayer, RetailScatteringConstants, Rgba8MipLevel, SceneData, StageStartPose,
    StaticInstance, TextureAsset, build_rgba8_mip_chain, transform_aabb,
};
use crate::{RenderError, Result};

const BTB_COORD_LIMIT: f32 = 50_000.0;
/// Minimum total visible static placements of a non-terrain, non-movable BTB `.x` mesh before
/// promoting it to GPU instancing (below 16, cross-mesh `(material, 160m cell)` batching yields
/// fewer draw calls than per-mesh instanced groups).
const BTB_INSTANCE_MIN_COUNT: usize = 16;

#[derive(Clone, Copy)]
struct ResolvedBtbMaterial {
    tex0: usize,
    tex1: Option<usize>,
    tex2: Option<usize>,
    tex3: Option<usize>,
    has_second_tex: bool,
    btb_shader_mode: BtbShaderMode,
    /// Per-material `ambient` RGB from `materials.ini` (`rbr_rx.dll!0x10015890`, default `[0.4; 3]`).
    ambient: [f32; 3],
    specular_power: f32,
    alpha_cutout: bool,
    is_up_normal: bool,
    is_sky: bool,
}

fn resolve_btb_material(
    btb: &BtbStage,
    xmat_key: &str,
    scene: &mut SceneData,
    tex_zip: &mut BtbZipBundle,
    resolve_tex: &mut impl FnMut(&mut SceneData, &mut BtbZipBundle, &str, bool) -> Option<usize>,
) -> ResolvedBtbMaterial {
    if let Some(bm) = btb.material(xmat_key) {
        if bm.is_sky {
            let t0 = resolve_tex(scene, tex_zip, &bm.diffuse_basename, false).unwrap_or(0);
            return ResolvedBtbMaterial {
                tex0: t0,
                tex1: None,
                tex2: None,
                tex3: None,
                has_second_tex: false,
                btb_shader_mode: BtbShaderMode::Standard,
                ambient: bm.ambient,
                specular_power: 8.0,
                alpha_cutout: false,
                is_up_normal: bm.is_up_normal,
                is_sky: true,
            };
        }
        let t0 = resolve_tex(scene, tex_zip, &bm.diffuse_basename, false).unwrap_or(0);
        let t1 = bm
            .second_diffuse_basename
            .as_deref()
            .and_then(|b| resolve_tex(scene, tex_zip, b, false));
        let use_second = bm.is_vert_lerp && t1.is_some();
        let (mode, t2, t3) = if bm.is_multiply_add {
            let mult = bm
                .multiplier_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, false));
            let add = bm
                .additive_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, false));
            (BtbShaderMode::MultiplyAdd, mult, add)
        } else if bm.has_bump && bm.has_specular {
            // `RR-5`: Upload BTB normal maps in linear UNORM space (`BTB_DiffuseBump*.fx`).
            let norm = bm
                .normal_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, true));
            let spec = bm
                .specular_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, false));
            (BtbShaderMode::BumpSpecular, norm, spec)
        } else if bm.has_bump {
            let norm = bm
                .normal_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, true));
            (BtbShaderMode::Bump, norm, None)
        } else if bm.has_specular {
            let spec = bm
                .specular_basename
                .as_deref()
                .and_then(|b| resolve_tex(scene, tex_zip, b, false));
            (BtbShaderMode::Specular, None, spec)
        } else {
            (BtbShaderMode::Standard, None, None)
        };
        ResolvedBtbMaterial {
            tex0: t0,
            tex1: t1,
            tex2: t2,
            tex3: t3,
            has_second_tex: use_second,
            btb_shader_mode: mode,
            ambient: bm.ambient,
            specular_power: bm.specular_power,
            alpha_cutout: bm.is_transparent,
            is_up_normal: bm.is_up_normal,
            is_sky: false,
        }
    } else {
        let t0 = resolve_tex(scene, tex_zip, xmat_key, false).unwrap_or(0);
        ResolvedBtbMaterial {
            tex0: t0,
            tex1: None,
            tex2: None,
            tex3: None,
            has_second_tex: false,
            btb_shader_mode: BtbShaderMode::Standard,
            ambient: [0.4, 0.4, 0.4],
            specular_power: 8.0,
            alpha_cutout: false,
            is_up_normal: false,
            is_sky: false,
        }
    }
}

struct BatchAccum {
    verts: Vec<GpuVertex>,
    indices: Vec<u32>,
    min_pos: Vec3,
    max_pos: Vec3,
    has_bounds: bool,
    layer: RenderLayer,
    lod: LodClass,
    min_draw_dist: f32,
    max_draw_dist: f32,
    tex0: usize,
    tex1: Option<usize>,
    tex2: Option<usize>,
    tex3: Option<usize>,
    has_second_tex: bool,
    btb_shader_mode: BtbShaderMode,
    ambient: [f32; 3],
    specular_power: f32,
    alpha_cutout: bool,
    is_sky: bool,
    source_prop_id: Option<u32>,
}

impl BatchAccum {
    fn include_pos(&mut self, p: Vec3) {
        if !self.has_bounds {
            self.min_pos = p;
            self.max_pos = p;
            self.has_bounds = true;
        } else {
            self.min_pos = self.min_pos.min(p);
            self.max_pos = self.max_pos.max(p);
        }
    }
}

/// Loads a BTB/RX stage directory into a [`SceneData`] ready for [`crate::Renderer`], using
/// [`global_asset_cache`].
pub fn load_btb_stage(stage_dir: &Path) -> Result<SceneData> {
    load_btb_stage_with_cache(stage_dir, &mut |_, _| {}, None, global_asset_cache())
}

/// Loads a BTB/RX stage directory while reporting monotonic `0.0..=1.0` progress and checking
/// optional cooperative cancellation via `cancel`, using [`global_asset_cache`].
pub fn load_btb_stage_with_progress(
    stage_dir: &Path,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<SceneData> {
    load_btb_stage_with_cache(stage_dir, progress, cancel, global_asset_cache())
}

/// Loads a BTB/RX stage directory using an explicit bounded [`AssetCache`].
pub fn load_btb_stage_with_cache(
    stage_dir: &Path,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
    cache: &AssetCache,
) -> Result<SceneData> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }
    progress(0.05, "OPENING BTB STAGE ARCHIVES");
    let (canon_dir, ini_stamps) = AssetCache::btb_meta_stamps(stage_dir);
    let btb: Arc<BtbStage> = if let Some(cached) = cache.get_btb_meta(&canon_dir, ini_stamps) {
        cached
    } else {
        let parsed = BtbStage::load_metadata(stage_dir)?;
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(parsed);
        cache.insert_btb_meta(&canon_dir, ini_stamps, Arc::clone(&arc));
        arc
    };

    let objs_zip_path = rbr_formats::vfs::resolve_path_ci(&btb.dir, "Objects.zip")
        .unwrap_or_else(|| btb.dir.join("Objects.zip"));
    let objs_loose_dir = rbr_formats::vfs::resolve_path_ci(&btb.dir, "Objects")
        .unwrap_or_else(|| btb.dir.join("Objects"));
    let objs_stamp = StampedPath::from_path(&objs_zip_path);
    let objs_cached_dir = objs_stamp.as_ref().and_then(|sp| cache.get_archive_dir(sp));
    let mut objs_zip = BtbZipBundle::open_with_cached_entries(
        &objs_zip_path,
        &objs_loose_dir,
        objs_cached_dir.as_deref(),
    )?;
    if objs_cached_dir.is_none()
        && let Some(ref sp) = objs_stamp
    {
        cache.insert_archive_dir(sp, objs_zip.entry_names().into());
    }

    let tex_zip_path = rbr_formats::vfs::resolve_path_ci(&btb.dir, "Textures.zip")
        .unwrap_or_else(|| btb.dir.join("Textures.zip"));
    let tex_loose_dir = rbr_formats::vfs::resolve_path_ci(&btb.dir, "Textures")
        .unwrap_or_else(|| btb.dir.join("Textures"));
    let tex_stamp = StampedPath::from_path(&tex_zip_path);
    let tex_cached_dir = tex_stamp.as_ref().and_then(|sp| cache.get_archive_dir(sp));
    let mut tex_zip = BtbZipBundle::open_with_cached_entries(
        &tex_zip_path,
        &tex_loose_dir,
        tex_cached_dir.as_deref(),
    )?;
    if tex_cached_dir.is_none()
        && let Some(ref sp) = tex_stamp
    {
        cache.insert_archive_dir(sp, tex_zip.entry_names().into());
    }
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }

    let mut scene = SceneData::new();
    let sun_to_dir = Vec3::from(btb.sun_dir).normalize_or(Vec3::new(0.55, 0.72, 0.42));
    // Exact `rbr_rx.dll!0x1001d622..0x1001d68f` (`D4-11`): track-local `<track>/FX/scattering.h`
    // takes precedence over `RX_CONTENT/COMMON/FX/scattering.h`. Shipped BTB stages such as
    // `Bareyo` and `Bareyo II` override `Scattering(...)` to `return vColor;` (no-op).
    let scattering_noop = btb_track_scattering_is_noop(&btb.dir);
    let mut rx_scattering = RetailScatteringConstants::for_btb_rx(sun_to_dir);
    if scattering_noop {
        rx_scattering.raw_use_fog = false;
    }
    let mut btb_atmo = Atmosphere {
        sun_to_dir,
        ambient_color: [0.40, 0.40, 0.40],
        diffuse_color: [0.96, 0.93, 0.87],
        car_ambient_scale: 1.0,
        car_diffuse_scale: 1.0,
        use_fog: !scattering_noop,
        fog_color: [0.51, 0.58, 0.66],
        fog_start: 0.0,
        fog_end: 4000.0,
        sky_zenith: [0.22, 0.44, 0.76],
        sky_horizon: [0.74, 0.82, 0.90],
        scatter_mode: 2,
        scattering: rx_scattering,
        ..Atmosphere::default()
    };
    btb_atmo.set_cloud_name("us_clear02");
    scene.atmosphere = btb_atmo;

    // Start pose from `spawn.ini` (identical LH Y-up position & yaw convention to `.lbs` StartLocation).
    let spawn_pos = Vec3::from(btb.spawn.position_render);
    let spawn_fwd = Vec3::new(btb.spawn.yaw_rad.sin(), 0.0, btb.spawn.yaw_rad.cos())
        .normalize_or(Vec3::Z);
    scene.start_pose = StageStartPose {
        position: spawn_pos,
        forward: spawn_fwd,
    };

    // Load textures lazily on demand and deduplicate by `(lowercased basename, is_linear)` (`RR-5`).
    let mut tex_slots: HashMap<(String, bool), Option<usize>> = HashMap::new();
    let mut tex_total = 0usize;
    let mut tex_resolved = 0usize;

    let mut resolve_tex = |scene: &mut SceneData,
                           tex_zip: &mut BtbZipBundle,
                           basename: &str,
                           linear: bool|
     -> Option<usize> {
        let key = basename_lower(basename);
        if key.is_empty() {
            return None;
        }
        let cache_key = (key.clone(), linear);
        if let Some(&slot) = tex_slots.get(&cache_key) {
            return slot;
        }
        tex_total += 1;
        if let Some(asset) =
            decode_btb_texture_cached(tex_zip, tex_stamp.as_ref(), &key, cache, cancel)
        {
            let slot = if linear {
                scene.push_linear_texture(asset)
            } else {
                scene.push_texture(asset)
            };
            tex_slots.insert(cache_key, Some(slot));
            tex_resolved += 1;
            Some(slot)
        } else {
            tex_slots.insert(cache_key, None);
            None
        }
    };

    // Local per-stage memo table backed by cross-reload `AssetCache` (`Arc<XMesh>`).
    let mut mesh_cache: HashMap<String, Option<Arc<XMesh>>> = HashMap::new();
    // Spatial + interned-material + quantized LODOut + LODIn buckets (+ optional movable KSH prop ID) key.
    type BtbBatchKey = (usize, i32, i32, u16, u16, Option<u32>, bool);
    let mut batches: BTreeMap<BtbBatchKey, BatchAccum> = BTreeMap::new();
    let mut mat_key_ids: HashMap<String, usize> = HashMap::new();
    // Tracks the exact same `next_prop_id` counter over `CollisionModel == 1 | 2` as
    // `StageCollision::load_btb_stage` (`rbr_rx.dll!0x1001dee0`).
    let mut next_prop_id = 1u32;

    struct LoadedBtbObj {
        obj_idx: usize,
        xforms: Arc<[[f32; 16]]>,
        prop_id_base: Option<u32>,
        is_terrain: bool,
        lod_out_bucket: u16,
        lod: LodClass,
        obj_min_dist: f32,
        obj_max_dist: f32,
    }
    let mut loaded_objs: Vec<LoadedBtbObj> = Vec::with_capacity(btb.objects.len());
    let mut stem_inst_counts: HashMap<String, usize> = HashMap::new();

    let total_objs = btb.objects.len();
    for (obj_i, obj) in btb.objects.iter().enumerate() {
        if obj_i % 4 == 0 && is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        if total_objs > 0 && (obj_i % 4 == 0 || obj_i + 1 == total_objs) {
            let frac = 0.12 + 0.42 * ((obj_i + 1) as f32 / total_objs as f32);
            let msg = format!("LOADING BTB OBJECTS ({}/{})", obj_i + 1, total_objs);
            progress(frac, &msg);
        }
        let mut loaded_xforms: Option<Arc<[[f32; 16]]>> = None;
        let prop_id_base = if obj.collision_model == 1 || obj.collision_model == 2 {
            let has_col_bounds = if obj.col_box.is_some() {
                true
            } else {
                if !mesh_cache.contains_key(&obj.file_stem) {
                    let loaded = load_xmesh_cached(
                        &mut objs_zip,
                        objs_stamp.as_ref(),
                        &obj.file_stem,
                        cache,
                        cancel,
                    )?;
                    mesh_cache.insert(obj.file_stem.clone(), loaded);
                }
                mesh_cache
                    .get(&obj.file_stem)
                    .and_then(|m| m.as_ref())
                    .is_some_and(|m| !m.positions.is_empty())
            };
            if has_col_bounds {
                let xforms = load_xforms_cached(
                    &mut objs_zip,
                    objs_stamp.as_ref(),
                    &obj.xform_stem,
                    cache,
                    cancel,
                )?;
                let base = next_prop_id;
                next_prop_id = next_prop_id.saturating_add(xforms.len() as u32);
                loaded_xforms = Some(xforms);
                Some(base)
            } else {
                None
            }
        } else {
            None
        };

        if !obj.visible {
            continue;
        }
        if !mesh_cache.contains_key(&obj.file_stem) {
            let loaded = load_xmesh_cached(
                &mut objs_zip,
                objs_stamp.as_ref(),
                &obj.file_stem,
                cache,
                cancel,
            )?;
            mesh_cache.insert(obj.file_stem.clone(), loaded);
        }
        if mesh_cache.get(&obj.file_stem).and_then(|m| m.as_ref()).is_none() {
            continue;
        }

        let xforms = match loaded_xforms {
            Some(xf) => xf,
            None => load_xforms_cached(
                &mut objs_zip,
                objs_stamp.as_ref(),
                &obj.xform_stem,
                cache,
                cancel,
            )?,
        };

        // Exact `rbr_rx.dll!0x100168a6` / `0x100169f4` / `0x100184ef` runtime LOD culling:
        // renders iff strictly `LODIn <= dist < LODOut` uniformly across all objects (including
        // `t_*` terrain). Skip entries with `LODOut <= 0`, non-finite `LODOut`, or inverted
        // `LODIn >= LODOut` BEFORE clamping (after `next_prop_id` reservation above so KSH prop
        // IDs remain in strict lockstep with `StageCollision`).
        let is_terrain = obj.file_stem.to_ascii_lowercase().starts_with("t_");
        let raw_lod_in = if obj.lod_in.is_finite() && obj.lod_in > 0.0 {
            obj.lod_in
        } else {
            0.0
        };
        if !obj.lod_out.is_finite() || obj.lod_out <= 0.0 || raw_lod_in >= obj.lod_out {
            continue;
        }
        let d = obj.lod_out.min(50_000.0);
        let lod_out_bucket = (d / 15.0).round().clamp(1.0, 4000.0) as u16;
        let lod = if d < 600.0 {
            LodClass::Near
        } else {
            LodClass::Always
        };
        let obj_max_dist = d;
        let obj_min_dist = raw_lod_in.min(obj_max_dist);
        if !is_terrain && obj.collision_model != 1 {
            *stem_inst_counts.entry(obj.file_stem.clone()).or_insert(0) += xforms.len();
        }
        loaded_objs.push(LoadedBtbObj {
            obj_idx: obj_i,
            xforms,
            prop_id_base,
            is_terrain,
            lod_out_bucket,
            lod,
            obj_min_dist,
            obj_max_dist,
        });
    }

    // Group eligible repeated non-terrain, non-movable BTB meshes (`>= BTB_INSTANCE_MIN_COUNT`)
    // for GPU instancing while preserving per-entry `(max_draw_dist, lod)` on each placement.
    struct InstancedTemplateSubmesh {
        mat: ResolvedBtbMaterial,
        vertex_offset: u32,
        first_index: u32,
        index_count: u32,
        local_min: Vec3,
        local_max: Vec3,
        pos_instances: Vec<StaticInstance>,
        neg_instances: Vec<StaticInstance>,
    }
    let mut instanced_templates: BTreeMap<String, Vec<InstancedTemplateSubmesh>> = BTreeMap::new();
    let mut vert_dedup: HashMap<(u32, u32, u32), u32> = HashMap::new();
    let mut resolved_mats_cache: HashMap<String, ResolvedBtbMaterial> = HashMap::new();

    let total_loaded = loaded_objs.len();
    for (li, entry) in loaded_objs.iter().enumerate() {
        if li % 8 == 0 && is_cancelled() {
            return Err(crate::RenderError::Cancelled);
        }
        if total_loaded > 0 && (li % 8 == 0 || li + 1 == total_loaded) {
            let frac = 0.54 + 0.36 * ((li + 1) as f32 / total_loaded as f32);
            progress(frac, "BUILDING BTB STAGE GEOMETRY");
        }
        let obj = &btb.objects[entry.obj_idx];
        let Some(mesh) = mesh_cache.get(&obj.file_stem).and_then(|m| m.as_ref()) else {
            continue;
        };

        let has_sky_mat = mesh
            .materials
            .iter()
            .any(|m| btb.material(&m.texture_name).is_some_and(|bm| bm.is_sky));
        let can_instance = !entry.is_terrain
            && !has_sky_mat
            && obj.collision_model != 1
            && stem_inst_counts
                .get(&obj.file_stem)
                .copied()
                .unwrap_or(0)
                >= BTB_INSTANCE_MIN_COUNT;

        if can_instance {
            let submeshes = instanced_templates
                .entry(obj.file_stem.clone())
                .or_insert_with(|| {
                    // Split template triangles by material index with indexed `(vi, ni)` dedup.
                    let mat_count = mesh.materials.len().max(1);
                    let mut per_mat_verts: Vec<Vec<GpuVertex>> = vec![Vec::new(); mat_count];
                    let mut per_mat_inds: Vec<Vec<u32>> = vec![Vec::new(); mat_count];
                    let mut per_mat_min: Vec<Vec3> = vec![Vec3::splat(f32::INFINITY); mat_count];
                    let mut per_mat_max: Vec<Vec3> = vec![Vec3::splat(f32::NEG_INFINITY); mat_count];
                    let mut per_mat_resolved: Vec<ResolvedBtbMaterial> =
                        Vec::with_capacity(mat_count);
                    for m_idx in 0..mat_count {
                        let xmat_key = mesh
                            .materials
                            .get(m_idx)
                            .map_or("", |m| m.texture_name.as_str());
                        let low = xmat_key.to_ascii_lowercase();
                        let rm = *resolved_mats_cache.entry(low).or_insert_with(|| {
                            resolve_btb_material(
                                &btb,
                                xmat_key,
                                &mut scene,
                                &mut tex_zip,
                                &mut resolve_tex,
                            )
                        });
                        per_mat_resolved.push(rm);
                    }

                    vert_dedup.clear();
                    for (tri_i, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
                        let mat_idx = (mesh.tri_materials.get(tri_i).copied().unwrap_or(0) as usize)
                            .min(mat_count - 1);
                        let rm = per_mat_resolved[mat_idx];
                        if rm.is_sky {
                            continue;
                        }
                        let tri_verts = [i0, i1, i2];
                        let tri_norms = match mesh.tri_normal_indices.get(tri_i).copied() {
                            Some([n0, n1, n2]) => [n0, n1, n2],
                            None => tri_verts,
                        };
                        let mut valid = true;
                        let mut local_ids = [0u32; 3];
                        for k in 0..3 {
                            let vi = tri_verts[k] as usize;
                            let Some(&raw_p) = mesh.positions.get(vi) else {
                                valid = false;
                                break;
                            };
                            let lp = Vec3::from(raw_p);
                            if !lp.is_finite() || lp.abs().max_element() > BTB_COORD_LIMIT {
                                valid = false;
                                break;
                            }
                            let ni = tri_norms[k];
                            let key = (mat_idx as u32, tri_verts[k], ni);
                            let idx = if let Some(&existing) = vert_dedup.get(&key) {
                                existing
                            } else {
                                let raw_n = if rm.is_up_normal {
                                    [0.0, 1.0, 0.0]
                                } else {
                                    mesh.normals
                                        .get(ni as usize)
                                        .copied()
                                        .map(|n| Vec3::from(n).normalize_or(Vec3::Y).to_array())
                                        .unwrap_or([0.0, 1.0, 0.0])
                                };
                                let raw0 = mesh.uv0.get(vi).copied().unwrap_or([0.0, 0.0]);
                                let raw1 = mesh.uv1.get(vi).copied().unwrap_or(raw0);
                                let raw2 = mesh.uv2.get(vi).copied().unwrap_or(raw1);
                                let raw3 = mesh.uv3.get(vi).copied().unwrap_or(raw2);
                                let [uv0, uv1, uv2, uv3] = map_btb_uv_channels(
                                    rm.btb_shader_mode,
                                    rm.has_second_tex,
                                    [raw0, raw1, raw2, raw3],
                                );
                                let blend = mesh.blend_weights.get(vi).copied().unwrap_or(0.0);
                                let alpha = if rm.has_second_tex { blend } else { 1.0 };
                                let v_idx = per_mat_verts[mat_idx].len() as u32;
                                per_mat_verts[mat_idx].push(GpuVertex {
                                    position: raw_p,
                                    normal: raw_n,
                                    color: [1.0, 1.0, 1.0, alpha],
                                    uv0,
                                    uv1,
                                    uv2,
                                    uv3,
                                    weights: [0.0, 0.0],
                                });
                                per_mat_min[mat_idx] = per_mat_min[mat_idx].min(lp);
                                per_mat_max[mat_idx] = per_mat_max[mat_idx].max(lp);
                                vert_dedup.insert(key, v_idx);
                                v_idx
                            };
                            local_ids[k] = idx;
                        }
                        if valid {
                            per_mat_inds[mat_idx].extend_from_slice(&local_ids);
                        }
                    }

                    let mut out = Vec::new();
                    for m_idx in 0..mat_count {
                        if per_mat_inds[m_idx].is_empty() {
                            continue;
                        }
                        let vbase = scene.vertices.len() as u32;
                        let ibase = scene.indices.len() as u32;
                        let icount = per_mat_inds[m_idx].len() as u32;
                        scene.vertices.extend_from_slice(&per_mat_verts[m_idx]);
                        scene.indices.extend_from_slice(&per_mat_inds[m_idx]);
                        out.push(InstancedTemplateSubmesh {
                            mat: per_mat_resolved[m_idx],
                            vertex_offset: vbase,
                            first_index: ibase,
                            index_count: icount,
                            local_min: per_mat_min[m_idx],
                            local_max: per_mat_max[m_idx],
                            pos_instances: Vec::new(),
                            neg_instances: Vec::new(),
                        });
                    }
                    out
                });

            if submeshes.is_empty() {
                continue;
            }
            for raw_xf in entry.xforms.iter() {
                let mat4 = Mat4::from_cols_array(raw_xf);
                let sample_p = mesh
                    .positions
                    .first()
                    .map_or(Vec3::ZERO, |&p| mat4.transform_point3(Vec3::from(p)));
                if !sample_p.is_finite() || sample_p.abs().max_element() > BTB_COORD_LIMIT {
                    continue;
                }
                let det = mat4.determinant();
                let gpu = GpuInstance::from_mat4(mat4);
                for sm in submeshes.iter_mut() {
                    let (bmin, bmax) = transform_aabb(mat4, sm.local_min, sm.local_max);
                    if !bmin.is_finite()
                        || !bmax.is_finite()
                        || bmin.abs().max_element() > BTB_COORD_LIMIT
                        || bmax.abs().max_element() > BTB_COORD_LIMIT
                    {
                        continue;
                    }
                    let inst = StaticInstance {
                        gpu,
                        bounds_min: bmin,
                        bounds_max: bmax,
                        min_draw_dist: entry.obj_min_dist,
                        max_draw_dist: entry.obj_max_dist,
                        lod: entry.lod,
                        source_prop_id: None,
                    };
                    if det < 0.0 {
                        sm.neg_instances.push(inst);
                    } else {
                        sm.pos_instances.push(inst);
                    }
                }
            }
            continue;
        }

        // Non-instanced path (terrain, movable KSH props, and <16-instance meshes merged spatially):
        // pre-resolve each mesh material once outside the instance & triangle loops, and deduplicate
        // vertices by `(mat_idx, vi, ni)` per placement to cut VB bloat by ~5.6x!
        let cell_size = if entry.is_terrain { 120.0 } else { 160.0 };
        let mat_count = mesh.materials.len().max(1);
        let mut mesh_mat_ids: Vec<usize> = Vec::with_capacity(mat_count);
        let mut mesh_mat_resolved: Vec<ResolvedBtbMaterial> = Vec::with_capacity(mat_count);
        for m_idx in 0..mat_count {
            let xmat_key = mesh
                .materials
                .get(m_idx)
                .map_or("", |m| m.texture_name.as_str());
            let low = xmat_key.to_ascii_lowercase();
            let rm = *resolved_mats_cache.entry(low.clone()).or_insert_with(|| {
                resolve_btb_material(&btb, xmat_key, &mut scene, &mut tex_zip, &mut resolve_tex)
            });
            let next_id = mat_key_ids.len();
            let mat_id = *mat_key_ids.entry(low).or_insert(next_id);
            mesh_mat_ids.push(mat_id);
            mesh_mat_resolved.push(rm);
        }

        // `rbr_rx.dll!0x1001dc40` (`ReadClones`): instance count comes from `.xform` byte
        // size (`len / 64`), ignoring stale `cloneCount` values in `objectlist.ini`.
        for (inst_i, raw_xf) in entry.xforms.iter().enumerate() {
            let instance_prop_id = if obj.collision_model == 1 {
                entry.prop_id_base.map(|base| base.saturating_add(inst_i as u32))
            } else {
                None
            };
            let mat4 = Mat4::from_cols_array(raw_xf);
            let det = mat4.determinant();
            let flip_winding = det < 0.0;
            let normal_mat = if det.abs() > 1e-8 {
                glam::Mat3::from_mat4(mat4).inverse().transpose()
            } else {
                glam::Mat3::from_mat4(mat4)
            };

            // Anchor grid cell using the transformed origin or first vertex.
            let sample_p = mesh
                .positions
                .first()
                .map_or(Vec3::ZERO, |&p| mat4.transform_point3(Vec3::from(p)));
            if !sample_p.is_finite() || sample_p.abs().max_element() > BTB_COORD_LIMIT {
                continue;
            }
            let cell_x = (sample_p.x / cell_size).floor() as i32;
            let cell_z = (sample_p.z / cell_size).floor() as i32;

            vert_dedup.clear();
            for (tri_i, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
                let mat_idx = (mesh.tri_materials.get(tri_i).copied().unwrap_or(0) as usize)
                    .min(mat_count - 1);
                let rm = mesh_mat_resolved[mat_idx];
                let is_up_normal = rm.is_up_normal;

                let lod_in_bucket = entry.obj_min_dist.round().clamp(0.0, u16::MAX as f32) as u16;
                let batch_key = (
                    mesh_mat_ids[mat_idx],
                    cell_x,
                    cell_z,
                    entry.lod_out_bucket,
                    lod_in_bucket,
                    instance_prop_id,
                    entry.is_terrain,
                );
                let batch = batches.entry(batch_key).or_insert_with(|| {
                    // `RR-5`: Shipped `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx` sets `CullMode = NONE`
                    // on EVERY technique (`Default`, `DefaultUp`, `Transparent`, instanced); route
                    // non-sky BTB batches to `RenderLayer::Cutout` and `BTB_Sky` (`rbr_rx.dll!0x100205b0`)
                    // to `RenderLayer::Sky`.
                    let layer = if rm.is_sky {
                        RenderLayer::Sky
                    } else {
                        RenderLayer::Cutout
                    };
                    BatchAccum {
                        verts: Vec::new(),
                        indices: Vec::new(),
                        min_pos: Vec3::ZERO,
                        max_pos: Vec3::ZERO,
                        has_bounds: false,
                        layer,
                        lod: entry.lod,
                        min_draw_dist: entry.obj_min_dist,
                        max_draw_dist: entry.obj_max_dist,
                        tex0: rm.tex0,
                        tex1: rm.tex1,
                        tex2: rm.tex2,
                        tex3: rm.tex3,
                        has_second_tex: rm.has_second_tex,
                        btb_shader_mode: rm.btb_shader_mode,
                        ambient: rm.ambient,
                        specular_power: rm.specular_power,
                        alpha_cutout: rm.alpha_cutout,
                        is_sky: rm.is_sky,
                        source_prop_id: instance_prop_id,
                    }
                });
                if entry.obj_max_dist == 0.0 {
                    batch.max_draw_dist = 0.0;
                } else if batch.max_draw_dist > 0.0 {
                    batch.max_draw_dist = batch.max_draw_dist.max(entry.obj_max_dist);
                }

                let n_idx = mesh.tri_normal_indices.get(tri_i).copied();
                let tri_verts = if flip_winding {
                    [i0, i2, i1]
                } else {
                    [i0, i1, i2]
                };
                let tri_norms = match n_idx {
                    Some([n0, n1, n2]) => {
                        if flip_winding {
                            [n0, n2, n1]
                        } else {
                            [n0, n1, n2]
                        }
                    }
                    None => tri_verts,
                };

                // Pre-validate all 3 positions before mutating `batch.verts` so invalid triangles
                // never leave stray unreferenced vertices in the vertex buffer.
                let mut world_pos = [Vec3::ZERO; 3];
                let mut valid = true;
                for k in 0..3 {
                    let vi = tri_verts[k] as usize;
                    let Some(&raw_p) = mesh.positions.get(vi) else {
                        valid = false;
                        break;
                    };
                    let wp = mat4.transform_point3(Vec3::from(raw_p));
                    if !wp.is_finite() || wp.abs().max_element() > BTB_COORD_LIMIT {
                        valid = false;
                        break;
                    }
                    world_pos[k] = wp;
                }
                if !valid {
                    continue;
                }

                let mut out_ids = [0u32; 3];
                for k in 0..3 {
                    let key = (mat_idx as u32, tri_verts[k], tri_norms[k]);
                    let v_id = if let Some(&existing) = vert_dedup.get(&key) {
                        existing
                    } else {
                        let vi = tri_verts[k] as usize;
                        let wp = world_pos[k];
                        let wn = if is_up_normal {
                            // `BTB_Diffuse.fx` `VShaderUp`: foliage `DefaultUp`/`TransparentUp` uses `N=(0,1,0)`.
                            Vec3::Y
                        } else {
                            let raw_n = mesh
                                .normals
                                .get(tri_norms[k] as usize)
                                .copied()
                                .unwrap_or([0.0, 1.0, 0.0]);
                            normal_mat.mul_vec3(Vec3::from(raw_n)).normalize_or(Vec3::Y)
                        };
                        let raw0 = mesh.uv0.get(vi).copied().unwrap_or([0.0, 0.0]);
                        let raw1 = mesh.uv1.get(vi).copied().unwrap_or(raw0);
                        let raw2 = mesh.uv2.get(vi).copied().unwrap_or(raw1);
                        let raw3 = mesh.uv3.get(vi).copied().unwrap_or(raw2);
                        let [uv0, uv1, uv2, uv3] = map_btb_uv_channels(
                            batch.btb_shader_mode,
                            batch.has_second_tex,
                            [raw0, raw1, raw2, raw3],
                        );
                        let blend = mesh.blend_weights.get(vi).copied().unwrap_or(0.0);

                        // Exact `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx` pixel shader lighting (`D4-9`):
                        // `color.rgb *= (material.ambient + max(0, dot(N, -SunDir)))` (NO premature
                        // `<= 1.0` clamp; `scattering.h:46` saturates at the end!), keeping `color[3] = blend`.
                        let ndl = wn.dot(sun_to_dir).max(0.0);
                        let amb = batch.ambient;
                        let shade_r = (amb[0] + ndl).max(0.0);
                        let shade_g = (amb[1] + ndl).max(0.0);
                        let shade_b = (amb[2] + ndl).max(0.0);
                        let alpha = if batch.has_second_tex { blend } else { 1.0 };

                        let next_id = batch.verts.len() as u32;
                        batch.include_pos(wp);
                        batch.verts.push(GpuVertex {
                            position: wp.to_array(),
                            normal: wn.to_array(),
                            color: [shade_r, shade_g, shade_b, alpha],
                            uv0,
                            uv1,
                            uv2,
                            uv3,
                            weights: [0.0, 0.0],
                        });
                        vert_dedup.insert(key, next_id);
                        next_id
                    };
                    out_ids[k] = v_id;
                }
                batch.indices.extend_from_slice(&out_ids);
            }
        }
    }

    // Flush GPU instanced BTB groups (splitting any negative-determinant mirrored instances into a
    // sibling group sharing `vertex_offset` with lazily reversed triangle winding).
    for submeshes in instanced_templates.into_values() {
        for sm in submeshes {
            let make_group = |first_index: u32, instances: Vec<StaticInstance>| InstancedDrawGroup {
                layer: RenderLayer::Cutout,
                vertex_offset: sm.vertex_offset,
                first_index,
                index_count: sm.index_count,
                tex0: sm.mat.tex0,
                tex1: sm.mat.tex1,
                tex2: sm.mat.tex2,
                tex3: sm.mat.tex3,
                has_second_tex: sm.mat.has_second_tex,
                vert_lerp_blend: sm.mat.has_second_tex,
                btb_shader_mode: sm.mat.btb_shader_mode,
                // Carry per-material `ambient` (`rbr_rx.dll!0x10015890`) in `specular_color` slot
                // (`BTB_Diffuse*Specular*.fx` never multiplies INI `SpecularColor`).
                specular_color: sm.mat.ambient,
                alpha_cutout: sm.mat.alpha_cutout,
                alpha_ref: if sm.mat.alpha_cutout {
                    200.0 / 255.0
                } else {
                    0.0
                },
                has_transparent_pass: sm.mat.alpha_cutout,
                btb_up_normal: sm.mat.is_up_normal,
                btb_vertex_shade: true,
                lit: false,
                base_color: [1.0, 1.0, 1.0, 1.0],
                shininess: sm.mat.specular_power,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                instances,
            };
            if !sm.pos_instances.is_empty() {
                scene
                    .instanced_groups
                    .push(make_group(sm.first_index, sm.pos_instances));
            }
            if !sm.neg_instances.is_empty() {
                let neg_ibase = scene.indices.len() as u32;
                let start = sm.first_index as usize;
                let end = start + sm.index_count as usize;
                scene.indices.reserve(sm.index_count as usize);
                for tri_i in (start..end).step_by(3) {
                    if tri_i + 2 < end {
                        let i0 = scene.indices[tri_i];
                        let i1 = scene.indices[tri_i + 1];
                        let i2 = scene.indices[tri_i + 2];
                        scene.indices.extend_from_slice(&[i0, i2, i1]);
                    }
                }
                scene
                    .instanced_groups
                    .push(make_group(neg_ibase, sm.neg_instances));
            }
        }
    }

    if is_cancelled() {
        return Err(crate::RenderError::Cancelled);
    }
    progress(0.92, "FLUSHING BTB STAGE BATCHES");
    // Flush batched geometry into `SceneData`.
    for batch in batches.into_values() {
        if batch.indices.is_empty() {
            continue;
        }
        let vbase = scene.vertices.len() as u32;
        let ibase = scene.indices.len() as u32;
        let icount = batch.indices.len() as u32;
        let center = (batch.min_pos + batch.max_pos) * 0.5;
        scene.vertices.extend_from_slice(&batch.verts);
        scene.indices.extend_from_slice(&batch.indices);
        if batch.alpha_cutout {
            // Exact two-pass `BTB_Diffuse.fx` `technique Transparent` parity:
            // Pass 1 writes depth for opaque cores (`AlphaRef = 200/255`), and Pass 2 alpha-blends
            // soft-alpha road decals (`Skidmark01.dds`, `marcas_ruedas2.dds`, `piedrecitas.dds`)
            // and leaf fringes (`alpha < 200/255`) with `depth_compare = Greater` (no double-blend).
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Cutout,
                lod: batch.lod,
                bounds_center: center,
                bounds_min: batch.min_pos,
                bounds_max: batch.max_pos,
                min_draw_dist: batch.min_draw_dist,
                max_draw_dist: batch.max_draw_dist,
                vertex_offset: vbase,
                first_index: ibase,
                index_count: icount,
                tex0: batch.tex0,
                tex1: batch.tex1,
                tex2: batch.tex2,
                tex3: batch.tex3,
                has_second_tex: batch.has_second_tex,
                vert_lerp_blend: batch.has_second_tex,
                btb_shader_mode: batch.btb_shader_mode,
                specular_color: batch.ambient,
                alpha_cutout: true,
                alpha_ref: 200.0 / 255.0,
                lit: false,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: [1.0, 1.0, 1.0, 1.0],
                shininess: batch.specular_power,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
                crew_role: None,
                is_rearview_mirror: false,
                is_player_car: false,
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: batch.source_prop_id,
                car_wear_flags: 0,
                car_view_scope: crate::scene::CarViewScope::Both,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
                ..DrawSurface::default()
            });
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Transparent,
                lod: batch.lod,
                bounds_center: center,
                bounds_min: batch.min_pos,
                bounds_max: batch.max_pos,
                min_draw_dist: batch.min_draw_dist,
                max_draw_dist: batch.max_draw_dist,
                vertex_offset: vbase,
                first_index: ibase,
                index_count: icount,
                tex0: batch.tex0,
                tex1: batch.tex1,
                tex2: batch.tex2,
                tex3: batch.tex3,
                has_second_tex: batch.has_second_tex,
                vert_lerp_blend: batch.has_second_tex,
                btb_shader_mode: batch.btb_shader_mode,
                specular_color: batch.ambient,
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: false,
                is_sky: batch.is_sky,
                emissive_boost: 0.0,
                base_color: [1.0, 1.0, 1.0, 1.0],
                shininess: batch.specular_power,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
                crew_role: None,
                is_rearview_mirror: false,
                is_player_car: false,
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: batch.source_prop_id,
                car_wear_flags: 0,
                car_view_scope: crate::scene::CarViewScope::Both,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
                ..DrawSurface::default()
            });
        } else {
            scene.draws.push(DrawSurface {
                layer: batch.layer,
                lod: batch.lod,
                bounds_center: center,
                bounds_min: batch.min_pos,
                bounds_max: batch.max_pos,
                min_draw_dist: batch.min_draw_dist,
                max_draw_dist: batch.max_draw_dist,
                vertex_offset: vbase,
                first_index: ibase,
                index_count: icount,
                tex0: batch.tex0,
                tex1: batch.tex1,
                tex2: batch.tex2,
                tex3: batch.tex3,
                has_second_tex: batch.has_second_tex,
                vert_lerp_blend: batch.has_second_tex,
                btb_shader_mode: batch.btb_shader_mode,
                specular_color: batch.ambient,
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: false,
                is_sky: batch.is_sky,
                emissive_boost: 0.0,
                base_color: [1.0, 1.0, 1.0, 1.0],
                shininess: batch.specular_power,
                transform_slot: 0,
                light_switch: None,
                detachable_panel: None,
                crew_role: None,
                is_rearview_mirror: false,
                is_player_car: false,
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: batch.source_prop_id,
                car_wear_flags: 0,
                car_view_scope: crate::scene::CarViewScope::Both,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
                ..DrawSurface::default()
            });
        }
    }

    scene.stage_textures_total = tex_total;
    scene.stage_textures_resolved = tex_resolved;
    Ok(scene)
}

fn load_xmesh_cached(
    objs_zip: &mut BtbZipBundle,
    objs_stamp: Option<&StampedPath>,
    file_stem: &str,
    cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Result<Option<Arc<XMesh>>> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    let fname = format!("{file_stem}.x");
    if let (Some(sp), Some(entry)) = (objs_stamp, objs_zip.resolve_entry_name(&fname).map(str::to_string)) {
        if let Some(cached) = cache.get_btb_xmesh(sp, &entry) {
            return Ok(Some(cached));
        }
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let Some(raw) = objs_zip.read_archive_entry(&entry) else {
            return Ok(None);
        };
        let Ok(parsed) = XMesh::parse(&raw) else {
            return Ok(None);
        };
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(parsed);
        cache.insert_btb_xmesh(sp, &entry, Arc::clone(&arc));
        return Ok(Some(arc));
    }
    if let Some(loose_path) = objs_zip.resolve_loose_path(&fname) {
        let sp = StampedPath::from_path(&loose_path);
        if let Some(ref sp) = sp
            && let Some(cached) = cache.get_btb_xmesh(sp, "")
        {
            return Ok(Some(cached));
        }
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let Ok(raw) = fs::read(&loose_path) else {
            return Ok(None);
        };
        let Ok(parsed) = XMesh::parse(&raw) else {
            return Ok(None);
        };
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(parsed);
        if let Some(ref sp) = sp {
            cache.insert_btb_xmesh(sp, "", Arc::clone(&arc));
        }
        return Ok(Some(arc));
    }
    Ok(None)
}

fn load_xforms_cached(
    objs_zip: &mut BtbZipBundle,
    objs_stamp: Option<&StampedPath>,
    xform_stem: &str,
    cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Result<Arc<[[f32; 16]]>> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    let fname = format!("{xform_stem}.xform");
    if let (Some(sp), Some(entry)) = (objs_stamp, objs_zip.resolve_entry_name(&fname).map(str::to_string)) {
        if let Some(cached) = cache.get_btb_xforms(sp, &entry) {
            return Ok(cached);
        }
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        if let Some(raw) = objs_zip.read_archive_entry(&entry)
            && let Ok(parsed) = parse_xforms(&raw)
        {
            if is_cancelled() {
                return Err(RenderError::Cancelled);
            }
            let arc: Arc<[[f32; 16]]> = parsed.into();
            cache.insert_btb_xforms(sp, &entry, Arc::clone(&arc));
            return Ok(arc);
        }
    } else if let Some(loose_path) = objs_zip.resolve_loose_path(&fname) {
        let sp = StampedPath::from_path(&loose_path);
        if let Some(ref sp) = sp
            && let Some(cached) = cache.get_btb_xforms(sp, "")
        {
            return Ok(cached);
        }
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        if let Ok(raw) = fs::read(&loose_path)
            && let Ok(parsed) = parse_xforms(&raw)
        {
            if is_cancelled() {
                return Err(RenderError::Cancelled);
            }
            let arc: Arc<[[f32; 16]]> = parsed.into();
            if let Some(ref sp) = sp {
                cache.insert_btb_xforms(sp, "", Arc::clone(&arc));
            }
            return Ok(arc);
        }
    }
    Ok(Arc::from([Mat4::IDENTITY.to_cols_array()]))
}

fn cached_tex_to_asset(name: &str, cached: CachedTexture) -> TextureAsset {
    match cached {
        CachedTexture::Dds(image) => TextureAsset::SharedDds {
            name: name.to_string(),
            image,
        },
        CachedTexture::Rgba8Mips(mips) => TextureAsset::SharedRgba8Mips {
            name: name.to_string(),
            mips,
        },
    }
}

fn decode_btb_texture_bytes(bytes: &[u8]) -> Option<CachedTexture> {
    if bytes.starts_with(b"DDS ")
        && let Ok(dds) = DdsImage::parse(bytes)
    {
        return Some(CachedTexture::Dds(Arc::new(dds)));
    }
    if let Ok(img) = image::load_from_memory(bytes) {
        let rgba = img.to_rgba8();
        let (width, height) = rgba.dimensions();
        let mips: Arc<[Rgba8MipLevel]> =
            build_rgba8_mip_chain(width, height, rgba.into_raw()).into();
        return Some(CachedTexture::Rgba8Mips(mips));
    }
    None
}

fn decode_btb_texture_cached(
    tex_zip: &mut BtbZipBundle,
    tex_stamp: Option<&StampedPath>,
    basename_lower: &str,
    cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Option<TextureAsset> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return None;
    }
    if let (Some(sp), Some(entry)) = (
        tex_stamp,
        tex_zip.resolve_entry_name(basename_lower).map(str::to_string),
    ) {
        if let Some(cached) = cache.get_archive_texture(sp, &entry) {
            return Some(cached_tex_to_asset(basename_lower, cached));
        }
        if is_cancelled() {
            return None;
        }
        let bytes = tex_zip.read_archive_entry(&entry)?;
        let decoded = decode_btb_texture_bytes(&bytes)?;
        if is_cancelled() {
            return None;
        }
        cache.insert_archive_texture(sp, &entry, decoded.clone());
        return Some(cached_tex_to_asset(basename_lower, decoded));
    }
    if let Some(loose_path) = tex_zip.resolve_loose_path(basename_lower) {
        let sp = StampedPath::from_path(&loose_path);
        if let Some(ref sp) = sp
            && let Some(cached) = cache.get_loose_texture(sp)
        {
            return Some(cached_tex_to_asset(basename_lower, cached));
        }
        if is_cancelled() {
            return None;
        }
        let bytes = fs::read(&loose_path).ok()?;
        let decoded = decode_btb_texture_bytes(&bytes)?;
        if is_cancelled() {
            return None;
        }
        if let Some(ref sp) = sp {
            cache.insert_loose_texture(sp, decoded.clone());
        }
        return Some(cached_tex_to_asset(basename_lower, decoded));
    }
    None
}

/// Maps decoded `.x` `TEXCOORD0..3` channels onto logical GPU texture samplers
/// `[tex0(diffuse), tex1(lerp), tex2(bump/multiply), tex3(specular/add)]` matching all 10 shipped
/// `RX_CONTENT/COMMON/FX/BTB_Diffuse*.fx` HLSL shaders.
fn map_btb_uv_channels(
    mode: BtbShaderMode,
    has_second_tex: bool,
    raw: [[f32; 2]; 4],
) -> [[f32; 2]; 4] {
    let [r0, r1, r2, r3] = raw;
    match (mode, has_second_tex) {
        (BtbShaderMode::Standard, false) => [r0, r0, r0, r0],
        (BtbShaderMode::Standard, true) => [r0, r1, r0, r0],
        (BtbShaderMode::Bump, false) => [r0, r0, r1, r0],
        (BtbShaderMode::Bump, true) => [r0, r2, r1, r0],
        (BtbShaderMode::Specular, false) => [r0, r0, r0, r1],
        (BtbShaderMode::Specular, true) => [r0, r2, r0, r1],
        (BtbShaderMode::BumpSpecular | BtbShaderMode::MultiplyAdd, false) => [r0, r0, r1, r2],
        (BtbShaderMode::BumpSpecular | BtbShaderMode::MultiplyAdd, true) => [r0, r3, r1, r2],
        (
            BtbShaderMode::LbsShadowSpec
            | BtbShaderMode::LbsWater
            | BtbShaderMode::LbsFoliageSway,
            _,
        ) => [r0, r1, r2, r3],
    }
}

/// Detects a track-local `<track>/FX/scattering.h` no-op override (`rbr_rx.dll!0x1001d622`,
/// `D4-11`): returns `true` when the file exists and defines `Scattering(...)` as a direct
/// pass-through (`{ return vColor; }`), as shipped by `Bareyo` and `Bareyo II`.
fn btb_track_scattering_is_noop(track_dir: &Path) -> bool {
    let candidates = [
        track_dir.join("FX/scattering.h"),
        track_dir.join("fx/scattering.h"),
        track_dir.join("FX/Scattering.h"),
    ];
    let Some(bytes) = candidates.iter().find_map(|p| fs::read(p).ok()) else {
        return false;
    };
    let text = String::from_utf8_lossy(&bytes);
    // Strip `//` line comments and `/* ... */` block comments cleanly.
    let mut stripped = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '/' && chars.peek() == Some(&'/') {
            for nc in chars.by_ref() {
                if nc == '\n' {
                    stripped.push('\n');
                    break;
                }
            }
        } else if c == '/' && chars.peek() == Some(&'*') {
            let _ = chars.next();
            while let Some(nc) = chars.next() {
                if nc == '*' && chars.peek() == Some(&'/') {
                    let _ = chars.next();
                    break;
                }
            }
        } else {
            stripped.push(c);
        }
    }
    let Some(fn_idx) = stripped.find("Scattering") else {
        return false;
    };
    let rest = &stripped[fn_idx..];
    let Some(open_brace) = rest.find('{') else {
        return false;
    };
    let after_open = &rest[open_brace + 1..];
    let Some(close_brace) = after_open.find('}') else {
        return false;
    };
    let body_compact: String = after_open[..close_brace]
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect();
    body_compact.eq_ignore_ascii_case("returnvcolor;")
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::PathBuf;

    use super::*;

    #[test]
    fn fast_s6_1_map_btb_uv_channels_matches_all_ten_shipped_btb_fx_shaders() {
        let r0 = [0.1, 0.2];
        let r1 = [0.3, 0.4];
        let r2 = [0.5, 0.6];
        let r3 = [0.7, 0.8];
        let raw = [r0, r1, r2, r3];

        // BTB_Diffuse / BTB_DiffuseVertLerp
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Standard, false, raw), [r0, r0, r0, r0]);
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Standard, true, raw), [r0, r1, r0, r0]);
        // BTB_DiffuseBump / BTB_DiffuseBumpVertLerp (bump=TEXCOORD1, lerp=TEXCOORD2)
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Bump, false, raw), [r0, r0, r1, r0]);
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Bump, true, raw), [r0, r2, r1, r0]);
        // BTB_DiffuseSpecular / BTB_DiffuseSpecularVertLerp (spec=TEXCOORD1, lerp=TEXCOORD2)
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Specular, false, raw), [r0, r0, r0, r1]);
        assert_eq!(map_btb_uv_channels(BtbShaderMode::Specular, true, raw), [r0, r2, r0, r1]);
        // BTB_DiffuseBumpSpecular / BTB_DiffuseBumpSpecularVertLerp (bump=1, spec=2, lerp=3)
        assert_eq!(map_btb_uv_channels(BtbShaderMode::BumpSpecular, false, raw), [r0, r0, r1, r2]);
        assert_eq!(map_btb_uv_channels(BtbShaderMode::BumpSpecular, true, raw), [r0, r3, r1, r2]);
        // BTB_DiffuseMultiplyAdd / BTB_DiffuseMultiplyAddVertLerp (mult=1, add=2, lerp=3)
        assert_eq!(map_btb_uv_channels(BtbShaderMode::MultiplyAdd, false, raw), [r0, r0, r1, r2]);
        assert_eq!(map_btb_uv_channels(BtbShaderMode::MultiplyAdd, true, raw), [r0, r3, r1, r2]);
    }

    fn minimal_x_mesh_bytes() -> Vec<u8> {
        let mut b = b"xof 0303bin 0032".to_vec();
        b.extend(1u16.to_le_bytes());
        b.extend(4u32.to_le_bytes());
        b.extend(b"Mesh");
        b.extend(10u16.to_le_bytes());
        b.extend(3u16.to_le_bytes());
        b.extend(3u32.to_le_bytes());
        b.extend(7u16.to_le_bytes());
        b.extend(9u32.to_le_bytes());
        for f in [-1.0f32, 0.0, -1.0, 1.0, 0.0, -1.0, 0.0, 1.0, 1.0] {
            b.extend(f.to_le_bytes());
        }
        b.extend(6u16.to_le_bytes());
        b.extend(5u32.to_le_bytes());
        for i in [1u32, 3, 0, 1, 2] {
            b.extend(i.to_le_bytes());
        }
        b.extend(11u16.to_le_bytes());
        b
    }

    #[test]
    fn visible_movable_ksh_prop_emits_unbatched_source_prop_id_matching_physics() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("btb_prop_id_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("Objects")).unwrap();
        fs::write(dir.join("materials.ini"), "").unwrap();
        // Object_0: invisible CollisionModel=2 proxy -> consumes prop_id 1
        // Object_1: visible CollisionModel=1 movable prop with 2 instances -> prop_ids 2 and 3
        fs::write(
            dir.join("objectlist.ini"),
            "[OBJECTS]\nCount=2\n\
             [Object_0]\nFile=proxy\nXform=proxy\nCollisionModel=2\nVisible=0\ncolBox=2 2 2\n\
             [Object_1]\nFile=cone\nXform=cone\nCollisionModel=1\nVisible=1\ncolBox=1 1 1\n",
        )
        .unwrap();
        fs::write(dir.join("Objects/cone.x"), minimal_x_mesh_bytes()).unwrap();
        let xf0: Vec<u8> = Mat4::IDENTITY
            .to_cols_array()
            .into_iter()
            .flat_map(f32::to_le_bytes)
            .collect();
        fs::write(dir.join("Objects/proxy.xform"), &xf0).unwrap();
        let mut xf_two = Vec::new();
        for x in [2.0f32, 8.0] {
            for f in Mat4::from_translation(Vec3::new(x, 0.0, 0.0)).to_cols_array() {
                xf_two.extend_from_slice(&f.to_le_bytes());
            }
        }
        fs::write(dir.join("Objects/cone.xform"), &xf_two).unwrap();

        let scene = load_btb_stage(&dir).expect("load synthetic BTB stage");
        let prop_ids: Vec<u32> = scene
            .draws
            .iter()
            .filter_map(|d| d.source_prop_id)
            .collect();
        assert_eq!(prop_ids, vec![2, 3]);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn btb_track_local_noop_scattering_header_disables_rx_fog() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("btb_noop_scatter_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("FX")).unwrap();
        assert!(
            !btb_track_scattering_is_noop(&dir),
            "absent FX/scattering.h must keep COMMON/FX scattering enabled"
        );
        fs::write(
            dir.join("FX/scattering.h"),
            "#define SCATTERING\nfloat4 Scattering(float3 p, float3 e, float3 l, float4 vColor)\n{\n    // pass-through\n    return vColor;\n}\n",
        )
        .unwrap();
        assert!(
            btb_track_scattering_is_noop(&dir),
            "no-op pass-through FX/scattering.h must disable RX fog/inscatter"
        );
        let _ = fs::remove_dir_all(&dir);

        // Also check shipped Bareyo stage if installed.
        let bareyo = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/RX_CONTENT/Tracks/Bareyo");
        if bareyo.join("FX/scattering.h").is_file() {
            assert!(btb_track_scattering_is_noop(&bareyo));
        }
    }
}
