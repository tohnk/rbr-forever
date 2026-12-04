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

use std::collections::{BTreeMap, HashMap};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

use glam::{Mat4, Vec3};
use rbr_formats::btb::{BtbStage, BtbZipBundle, basename_lower};
use rbr_formats::dds::DdsImage;
use rbr_formats::xfile::{XMesh, parse_xforms};

use crate::Result;
use crate::scene::{
    Atmosphere, BtbShaderMode, DrawSurface, GpuVertex, LodClass, RenderLayer, SceneData,
    StageStartPose, TextureAsset,
};

const BTB_COORD_LIMIT: f32 = 50_000.0;

struct BatchAccum {
    verts: Vec<GpuVertex>,
    indices: Vec<u32>,
    min_pos: Vec3,
    max_pos: Vec3,
    has_bounds: bool,
    layer: RenderLayer,
    lod: LodClass,
    max_draw_dist: f32,
    tex0: usize,
    tex1: Option<usize>,
    tex2: Option<usize>,
    tex3: Option<usize>,
    has_second_tex: bool,
    btb_shader_mode: BtbShaderMode,
    specular_color: [f32; 3],
    specular_power: f32,
    alpha_cutout: bool,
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

/// Loads a BTB/RX stage directory into a [`SceneData`] ready for [`crate::Renderer`].
pub fn load_btb_stage(stage_dir: &Path) -> Result<SceneData> {
    load_btb_stage_with_progress(stage_dir, &mut |_, _| {}, None)
}

/// Loads a BTB/RX stage directory while reporting monotonic `0.0..=1.0` progress and checking
/// optional cooperative cancellation via `cancel`.
pub fn load_btb_stage_with_progress(
    stage_dir: &Path,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<SceneData> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(crate::RenderError::Cancelled);
    }
    progress(0.05, "OPENING BTB STAGE ARCHIVES");
    let btb = BtbStage::load_metadata(stage_dir)?;
    let mut objs_zip = btb.open_objects_archive()?;
    let mut tex_zip = btb.open_textures_archive()?;
    if is_cancelled() {
        return Err(crate::RenderError::Cancelled);
    }

    let mut scene = SceneData::new();
    let sun_to_dir = Vec3::from(btb.sun_dir).normalize_or(Vec3::new(0.55, 0.72, 0.42));
    scene.atmosphere = Atmosphere {
        sun_to_dir,
        ambient_color: [0.50, 0.52, 0.56],
        diffuse_color: [0.96, 0.93, 0.87],
        car_ambient_scale: 1.0,
        car_diffuse_scale: 1.0,
        fog_color: [0.68, 0.76, 0.84],
        fog_start: 180.0,
        fog_end: 2400.0,
        sky_zenith: [0.22, 0.44, 0.76],
        sky_horizon: [0.74, 0.82, 0.90],
        ..Atmosphere::default()
    };

    // Start pose from `spawn.ini` (identical LH Y-up position & yaw convention to `.lbs` StartLocation).
    let spawn_pos = Vec3::from(btb.spawn.position_render);
    let spawn_fwd = Vec3::new(btb.spawn.yaw_rad.sin(), 0.0, btb.spawn.yaw_rad.cos())
        .normalize_or(Vec3::Z);
    scene.start_pose = StageStartPose {
        position: spawn_pos,
        forward: spawn_fwd,
    };

    // Load textures lazily on demand and deduplicate by lowercased basename (`None` caches misses).
    let mut tex_slots: HashMap<String, Option<usize>> = HashMap::new();
    let mut tex_total = 0usize;
    let mut tex_resolved = 0usize;

    let mut resolve_tex =
        |scene: &mut SceneData, tex_zip: &mut BtbZipBundle, basename: &str| -> Option<usize> {
            let key = basename_lower(basename);
            if key.is_empty() {
                return None;
            }
            if let Some(&slot) = tex_slots.get(&key) {
                return slot;
            }
            tex_total += 1;
            if let Some(asset) = decode_btb_texture(tex_zip, &key) {
                let slot = scene.push_texture(asset);
                tex_slots.insert(key, Some(slot));
                tex_resolved += 1;
                Some(slot)
            } else {
                tex_slots.insert(key, None);
                None
            }
        };

    // Cache decoded `.x` meshes since multiple `Object_*` entries can reference the same mesh.
    let mut mesh_cache: HashMap<String, Option<XMesh>> = HashMap::new();
    // Spatial + material + LOD-tier (+ optional movable KSH prop ID) draw batch key.
    // Keeping visible `CollisionModel == 1` instances unmerged under `Some(prop_id)` allows
    // `Renderer::set_knocked_props` to hide each knocked static prop cleanly on dynamic handoff.
    type BtbBatchKey = (String, i32, i32, u8, Option<u32>, bool);
    let mut batches: BTreeMap<BtbBatchKey, BatchAccum> = BTreeMap::new();
    // Tracks the exact same `next_prop_id` counter over `CollisionModel == 1 | 2` as
    // `StageCollision::load_btb_stage` (`rbr_rx.dll!0x1001dee0`).
    let mut next_prop_id = 1u32;

    let total_objs = btb.objects.len();
    for (obj_i, obj) in btb.objects.iter().enumerate() {
        if obj_i % 4 == 0 && is_cancelled() {
            return Err(crate::RenderError::Cancelled);
        }
        if total_objs > 0 && (obj_i % 4 == 0 || obj_i + 1 == total_objs) {
            let frac = 0.12 + 0.76 * ((obj_i + 1) as f32 / total_objs as f32);
            let msg = format!("LOADING BTB OBJECTS ({}/{})", obj_i + 1, total_objs);
            progress(frac, &msg);
        }
        let mut loaded_xforms: Option<Vec<[f32; 16]>> = None;
        let prop_id_base = if obj.collision_model == 1 || obj.collision_model == 2 {
            let has_col_bounds = if obj.col_box.is_some() {
                true
            } else {
                mesh_cache
                    .entry(obj.file_stem.clone())
                    .or_insert_with(|| {
                        objs_zip
                            .read_by_basename(&format!("{}.x", obj.file_stem))
                            .and_then(|raw| XMesh::parse(&raw).ok())
                    })
                    .as_ref()
                    .is_some_and(|m| !m.positions.is_empty())
            };
            if has_col_bounds {
                let xforms = objs_zip
                    .read_by_basename(&format!("{}.xform", obj.xform_stem))
                    .and_then(|raw| parse_xforms(&raw).ok())
                    .unwrap_or_else(|| vec![Mat4::IDENTITY.to_cols_array()]);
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
        let mesh_opt = mesh_cache
            .entry(obj.file_stem.clone())
            .or_insert_with(|| {
                objs_zip
                    .read_by_basename(&format!("{}.x", obj.file_stem))
                    .and_then(|raw| XMesh::parse(&raw).ok())
            });
        let Some(mesh) = mesh_opt.as_ref() else {
            continue;
        };

        let xforms = loaded_xforms.unwrap_or_else(|| {
            objs_zip
                .read_by_basename(&format!("{}.xform", obj.xform_stem))
                .and_then(|raw| parse_xforms(&raw).ok())
                .unwrap_or_else(|| vec![Mat4::IDENTITY.to_cols_array()])
        });

        let is_terrain = obj.file_stem.to_ascii_lowercase().starts_with("t_");
        let (lod_tier, lod, obj_max_dist) = if is_terrain || obj.lod_out <= 0.0 || obj.lod_out >= 1200.0 {
            (0u8, LodClass::Always, 0.0f32)
        } else if obj.lod_out <= 180.0 {
            (1u8, LodClass::Near, (obj.lod_out + 45.0).max(120.0))
        } else if obj.lod_out <= 360.0 {
            (2u8, LodClass::Near, obj.lod_out + 55.0)
        } else if obj.lod_out < 600.0 {
            (3u8, LodClass::Near, obj.lod_out + 60.0)
        } else {
            (4u8, LodClass::Always, obj.lod_out + 80.0)
        };
        let cell_size = if is_terrain { 120.0 } else { 80.0 };

        // `rbr_rx.dll!0x1001dc40` (`ReadClones`): instance count comes from `.xform` byte
        // size (`len / 64`), ignoring stale `cloneCount` values in `objectlist.ini`.
        for (inst_i, raw_xf) in xforms.iter().enumerate() {
            let instance_prop_id = if obj.collision_model == 1 {
                prop_id_base.map(|base| base.saturating_add(inst_i as u32))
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

            for (tri_i, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
                let mat_idx = mesh.tri_materials.get(tri_i).copied().unwrap_or(0) as usize;
                let xmat_key = mesh
                    .materials
                    .get(mat_idx)
                    .map_or("", |m| m.texture_name.as_str());
                let btb_mat = btb.material(xmat_key);
                if btb_mat.is_some_and(|bm| bm.is_sky) {
                    continue;
                }
                let is_up_normal = btb_mat.is_some_and(|bm| bm.is_up_normal);

                let batch_key = (
                    xmat_key.to_ascii_lowercase(),
                    cell_x,
                    cell_z,
                    lod_tier,
                    instance_prop_id,
                    is_terrain,
                );
                let batch = batches.entry(batch_key).or_insert_with(|| {
                    let (
                        tex0,
                        tex1,
                        tex2,
                        tex3,
                        has_second,
                        btb_shader_mode,
                        specular_color,
                        specular_power,
                        alpha_cutout,
                    ) = if let Some(bm) = btb_mat {
                        let t0 = resolve_tex(&mut scene, &mut tex_zip, &bm.diffuse_basename)
                            .unwrap_or(0);
                        let t1 = bm
                            .second_diffuse_basename
                            .as_deref()
                            .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                        let use_second = bm.is_vert_lerp && t1.is_some();
                        let (mode, t2, t3) = if bm.is_multiply_add {
                            let mult = bm
                                .multiplier_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            let add = bm
                                .additive_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            (BtbShaderMode::MultiplyAdd, mult, add)
                        } else if bm.has_bump && bm.has_specular {
                            let norm = bm
                                .normal_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            let spec = bm
                                .specular_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            (BtbShaderMode::BumpSpecular, norm, spec)
                        } else if bm.has_bump {
                            let norm = bm
                                .normal_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            (BtbShaderMode::Bump, norm, None)
                        } else if bm.has_specular {
                            let spec = bm
                                .specular_basename
                                .as_deref()
                                .and_then(|b| resolve_tex(&mut scene, &mut tex_zip, b));
                            (BtbShaderMode::Specular, None, spec)
                        } else {
                            (BtbShaderMode::Standard, None, None)
                        };
                        (
                            t0,
                            t1,
                            t2,
                            t3,
                            use_second,
                            mode,
                            bm.specular_color,
                            bm.specular_power,
                            bm.is_transparent,
                        )
                    } else {
                        let t0 = resolve_tex(&mut scene, &mut tex_zip, xmat_key).unwrap_or(0);
                        (
                            t0,
                            None,
                            None,
                            None,
                            false,
                            BtbShaderMode::Standard,
                            [0.5, 0.5, 0.5],
                            8.0,
                            false,
                        )
                    };
                    // `BTB_Diffuse*.fx` uses `CullMode = NONE`: using `RenderLayer::Cutout` gives
                    // double-sided rendering with depth write, while `alpha_cutout` gates `discard`.
                    let layer = if alpha_cutout || !is_terrain {
                        RenderLayer::Cutout
                    } else {
                        RenderLayer::Opaque
                    };
                    BatchAccum {
                        verts: Vec::new(),
                        indices: Vec::new(),
                        min_pos: Vec3::ZERO,
                        max_pos: Vec3::ZERO,
                        has_bounds: false,
                        layer,
                        lod,
                        max_draw_dist: obj_max_dist,
                        tex0,
                        tex1,
                        tex2,
                        tex3,
                        has_second_tex: has_second,
                        btb_shader_mode,
                        specular_color,
                        specular_power,
                        alpha_cutout,
                        source_prop_id: instance_prop_id,
                    }
                });
                if obj_max_dist == 0.0 {
                    batch.max_draw_dist = 0.0;
                } else if batch.max_draw_dist > 0.0 {
                    batch.max_draw_dist = batch.max_draw_dist.max(obj_max_dist);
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
                            [Some(n0), Some(n2), Some(n1)]
                        } else {
                            [Some(n0), Some(n1), Some(n2)]
                        }
                    }
                    None => [Some(tri_verts[0]), Some(tri_verts[1]), Some(tri_verts[2])],
                };

                let base_v = batch.verts.len() as u32;
                let mut valid = true;
                let mut local_verts = [GpuVertex {
                    position: [0.0; 3],
                    normal: [0.0, 1.0, 0.0],
                    color: [1.0; 4],
                    uv0: [0.0; 2],
                    uv1: [0.0; 2],
                    uv2: [0.0; 2],
                    uv3: [0.0; 2],
                }; 3];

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
                    let wn = if is_up_normal {
                        // `BTB_Diffuse.fx` `VShaderUp`: foliage `DefaultUp`/`TransparentUp` uses `N=(0,1,0)`.
                        Vec3::Y
                    } else {
                        let raw_n = tri_norms[k]
                            .and_then(|ni| mesh.normals.get(ni as usize).copied())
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

                    // Bake crisp directional sun + hemisphere lighting (`BTB_Diffuse*.fx` PShader)
                    // into RGB while keeping `color[3] = blend` for `BTB_DiffuseVertLerp`.
                    let ndl = wn.dot(sun_to_dir).max(0.0);
                    let hemi = wn.y * 0.5 + 0.5;
                    let shade = (0.42 + 0.42 * ndl + 0.20 * hemi).clamp(0.32, 1.0);
                    let alpha = if batch.has_second_tex { blend } else { 1.0 };

                    local_verts[k] = GpuVertex {
                        position: wp.to_array(),
                        normal: wn.to_array(),
                        color: [shade, shade, shade, alpha],
                        uv0,
                        uv1,
                        uv2,
                        uv3,
                    };
                }

                if valid {
                    for lv in &local_verts {
                        batch.include_pos(Vec3::from(lv.position));
                        batch.verts.push(*lv);
                    }
                    batch.indices.extend_from_slice(&[base_v, base_v + 1, base_v + 2]);
                }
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
                specular_color: batch.specular_color,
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
            });
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Transparent,
                lod: batch.lod,
                bounds_center: center,
                bounds_min: batch.min_pos,
                bounds_max: batch.max_pos,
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
                specular_color: batch.specular_color,
                alpha_cutout: false,
                alpha_ref: 0.0,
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
            });
        } else {
            scene.draws.push(DrawSurface {
                layer: batch.layer,
                lod: batch.lod,
                bounds_center: center,
                bounds_min: batch.min_pos,
                bounds_max: batch.max_pos,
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
                specular_color: batch.specular_color,
                alpha_cutout: false,
                alpha_ref: 0.0,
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
            });
        }
    }

    scene.stage_textures_total = tex_total;
    scene.stage_textures_resolved = tex_resolved;
    Ok(scene)
}

fn decode_btb_texture(tex_zip: &mut BtbZipBundle, basename_lower: &str) -> Option<TextureAsset> {
    let bytes = tex_zip.read_by_basename(basename_lower)?;
    if bytes.starts_with(b"DDS ")
        && let Ok(dds) = DdsImage::parse(&bytes)
    {
        return Some(TextureAsset::Dds {
            name: basename_lower.to_string(),
            image: dds,
        });
    }
    if let Ok(img) = image::load_from_memory(&bytes) {
        let rgba = img.to_rgba8();
        let (width, height) = rgba.dimensions();
        return Some(TextureAsset::Rgba8 {
            name: basename_lower.to_string(),
            width,
            height,
            data: rgba.into_raw(),
        });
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
    }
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
}
