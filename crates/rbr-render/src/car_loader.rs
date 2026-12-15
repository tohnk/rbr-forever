//! Loads RBR 1.02 and RSF custom cars (`.sgc` + `<car>.ini` + `Textures/*.dds`) into [`SceneData`].
//!
//! Provenance: hedgehog3d_dll:0x1001e090, hedgehog3d_dll:0x1001fde0, hedgehog3d_dll:0x1001fc70, hedgehog3d_dll:0x10017f50, hedgehog3d_dll:0x100165d0, hedgehog3d_dll:0x10018b00, hedgehog3d_dll:0x1003e190, hedgehog3d_dll:0x1007b3e0, hedgehog3d_dll:0x1007b930, hedgehog3d_dll:0x1007d380, hedgehog3d_dll:0x10016fd0, hedgehog3d_dll:0x10068e30, hedgehog3d_dll:0x1000a7c0, rbr_sse_non4gb:0x00469210, rbr_sse_non4gb:0x0046b160, rbr_sse_non4gb:0x0046d980, rbr_sse_non4gb:0x005f4a30, locomotion_dll:0x1001d630

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use glam::{Mat3, Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::ini::{
    CarIniData, CarLightKind, CarShaderSettings, GhostCarSettings, IniDoc, parse_car_ini,
    parse_car_shader_settings, parse_ghost_car_settings,
};
use rbr_formats::lbs::LbsUvAddressMode;
use rbr_formats::rbrhud::{
    CarFixSet, MudSurfaceKind, MudTextureTable, RbrHudCarGauges, RbrHudConfig,
    TextureMigrationTable,
};
use rbr_formats::sgc::{SgcCarPartKind, SgcMaterial, SgcMesh, SgcScene, SgcWiperSide};

use crate::asset_cache::{AssetCache, CachedTexture, StampedPath, global_asset_cache};
use crate::rbrhud::{
    RbrHudGaugeSceneTarget, apply_texture_migrations_rgba, bake_permanent_drawables_rgba,
    load_rgba8_image,
};
use crate::scene::{
    ArticulatedWheelLink, BRAKEDISC_SLOT_BASE, BtbShaderMode, CAR_SHADER_CLASS_GENERIC,
    CAR_SHADER_CLASS_GLASS, CAR_SHADER_CLASS_INT_GLASS, CAR_SHADER_CLASS_PAINT,
    CAR_SHADER_CLASS_PAINT_INT, CAR_SHADER_CLASS_PLASTIC, CAR_SHADER_CLASS_RIM_LIGHT,
    CAR_SHADER_CLASS_SHIFT, CAR_SHADER_CLASS_TEXTURE, CAR_WEAR_FLAG_EMISSIVE_MASK,
    CAR_WEAR_FLAG_GLASS, CAR_WEAR_FLAG_GLOSS, CAR_WEAR_FLAG_HEMI_AMBIENT,
    CAR_WEAR_FLAG_INTERIOR_NO_FOG, CAR_WEAR_FLAG_MUD, CAR_WEAR_FLAG_SCRAPE,
    CAR_WEAR_FLAG_TIRE_DIRT,
    CAR_WEAR_WINDOW_SLOT_SHIFT, CarCrewAnchors, CarLampRole, CarViewScope, CrewRole,
    DETACHABLE_PANEL_SLOT_BASE, DeformableCarMesh, DrawSurface, GRUNK_SLOT_BASE, GpuVertex,
    INTERIOR_STEERING_WHEEL_SLOT, INTERIOR_WIPER_LEFT_SLOT, INTERIOR_WIPER_RIGHT_SLOT, LodClass,
    RenderLayer, STEERING_WHEEL_SLOT, SUSP_LINK_SLOT_BASE, SceneData, StageStartPose, TextureAsset,
    WIPER_LEFT_SLOT, WIPER_RIGHT_SLOT,
};
use crate::{RenderError, Result};

/// Active tyre compound mesh set to display on the car.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TyreKind {
    Tarmac,
    Gravel,
    Snow,
}

/// Options controlling car loading and placement.
#[derive(Debug, Clone)]
pub struct CarLoadOptions {
    /// Relative path to `.sgc` under `game_root` (e.g. `"Cars/xsara/xsara.sgc"` or
    /// `"Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"`).
    pub sgc_path: String,
    pub tyre: TyreKind,
    /// Optional explicit placement pose; defaults to `scene.start_pose`.
    pub pose_override: Option<StageStartPose>,
    /// When `true`, keeps car vertices in car-local `.sgc` space and tags body/wheel draws with
    /// dynamic transform slots (`1` = body, `2..=5` = LF/RF/LB/RB wheels) so `Renderer::set_vehicle_pose`
    /// can animate the car and wheels at zero geometry rebuild cost.
    pub dynamic_car: bool,
    /// When `true`, loads the car as a translucent cyan ghost into dynamic slots `6..=10`.
    pub as_ghost: bool,
    /// When `true`, skips interior crew `.sgs` rigging and CPU `deformable_car_meshes` cloning
    /// for faster Launcher/Garage 3D turntable previews.
    pub preview_only: bool,
    /// When `true`, selects `<car>_shader_settings_overcast.ini` (plus matching `car_fixes/`).
    pub weather_overcast: bool,
    /// When `true`, selects wet variants in `Plugins/RBRHUD/mud_textures.ini` (`*_wet`).
    pub weather_wet: bool,
    /// When `true` (default), applies non-destructive in-memory `Plugins/RBRHUD/car_fixes/` and
    /// `mud_textures.ini` overrides when `Plugins/RBRHUD/` exists.
    pub apply_rbrhud_fixes: bool,
    /// When `true` (default), activates RSF `Plugins/RBRHUD/gauges/<car>/` live 3D cockpit gauges
    /// and dual-layer `emissive_mask` textures (`--no-rbrhud-gauges` disables).
    pub enable_rbrhud_gauges: bool,
    /// Optional explicit gauge variant folder (e.g. `"default"`, `"race"`, `"flipped"`).
    pub rbrhud_gauge_variant: Option<String>,
}

impl CarLoadOptions {
    #[must_use]
    pub fn new(sgc_path: impl Into<String>) -> Self {
        Self {
            sgc_path: sgc_path.into(),
            tyre: TyreKind::Tarmac,
            pose_override: None,
            dynamic_car: false,
            as_ghost: false,
            preview_only: false,
            weather_overcast: false,
            weather_wet: false,
            apply_rbrhud_fixes: true,
            enable_rbrhud_gauges: true,
            rbrhud_gauge_variant: None,
        }
    }
}

/// Loads a car `.sgc` model + its `.dds` textures and appends its geometry onto `scene`
/// resting flush on the road at `pose_override.unwrap_or(scene.start_pose)`, using
/// [`global_asset_cache`].
pub fn load_car_into_scene(
    game_root: &Path,
    opts: &CarLoadOptions,
    scene: &mut SceneData,
) -> Result<()> {
    load_car_into_scene_with_cache(
        game_root,
        opts,
        scene,
        &mut |_, _| {},
        None,
        global_asset_cache(),
    )
}

/// Loads a car `.sgc` model + textures while reporting monotonic `0.0..=1.0` progress and checking
/// optional cooperative cancellation via `cancel`, using [`global_asset_cache`].
pub fn load_car_into_scene_with_progress(
    game_root: &Path,
    opts: &CarLoadOptions,
    scene: &mut SceneData,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<()> {
    load_car_into_scene_with_cache(
        game_root,
        opts,
        scene,
        progress,
        cancel,
        global_asset_cache(),
    )
}

fn load_ini_doc_cached(
    path: Option<PathBuf>,
    cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Result<Option<Arc<IniDoc>>> {
    let Some(path) = path else {
        return Ok(None);
    };
    let sp = StampedPath::from_path(&path);
    if let Some(ref sp) = sp
        && let Some(cached) = cache.get_ini_doc(sp)
    {
        return Ok(Some(cached));
    }
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err(RenderError::Cancelled);
    }
    let Ok(bytes) = fs::read(&path) else {
        return Ok(None);
    };
    let doc = Arc::new(IniDoc::parse_bytes(&bytes));
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err(RenderError::Cancelled);
    }
    if let Some(ref sp) = sp {
        cache.insert_ini_doc(sp, Arc::clone(&doc));
    }
    Ok(Some(doc))
}

/// Loads a car `.sgc` model + textures using an explicit bounded [`AssetCache`].
///
/// Only immutable source assets (`.sgc`, sibling `.ini` files, `.dds` textures) are cached;
/// `opts.tyre`, `opts.dynamic_car`, `opts.as_ghost`, `opts.preview_only`, and `opts.pose_override`
/// are always evaluated freshly onto `scene`.
pub fn load_car_into_scene_with_cache(
    game_root: &Path,
    opts: &CarLoadOptions,
    scene: &mut SceneData,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
    cache: &AssetCache,
) -> Result<()> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }
    progress(0.08, "PARSING CAR MODEL");
    let sgc_path = resolve_car_sgc(game_root, &opts.sgc_path)?;
    let car_dir = sgc_path.parent().unwrap_or(game_root);
    let sgc_sp = StampedPath::from_path(&sgc_path);
    let car_scene: Arc<SgcScene> = if let Some(ref sp) = sgc_sp
        && let Some(cached) = cache.get_car_sgc(sp)
    {
        cached
    } else {
        let sgc_bytes = fs::read(&sgc_path)?;
        let parsed = SgcScene::parse(&sgc_bytes)?;
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(parsed);
        if let Some(ref sp) = sgc_sp {
            cache.insert_car_sgc(sp, Arc::clone(&arc));
        }
        arc
    };
    if is_cancelled() {
        return Err(RenderError::Cancelled);
    }
    let mesh_nodes = car_scene.compute_mesh_node_matrices();
    let mesh_worlds = car_scene.compute_mesh_world_matrices();

    // Optional sibling `<car>.ini` (FaceBlock overrides, cameras, SwitchBox light rules),
    // `<car>_settings.ini` (`[Light0..N]` flares per `HedgeHog3D.dll!0x10016fd0`), and
    // `<car>_shaders.ini` (authoritative RBR/RSF material definitions & `[TSDefault]` livery paths).
    let stem_lower = sgc_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let car_folder_name = car_dir
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or(&stem_lower);
    let car_fix_set = if !opts.as_ghost && opts.apply_rbrhud_fixes {
        CarFixSet::discover(game_root, car_folder_name)
    } else {
        None
    };

    let base_car_ini = load_ini_doc_cached(
        find_sibling_file(car_dir, &format!("{stem_lower}.ini")),
        cache,
        cancel,
    )?;
    // Apply non-destructive in-memory `Plugins/RBRHUD/car_fixes/<car>/<car>.ini` overlay
    // without mutating `out/rbr_game/Cars/` or the cached base `Arc<IniDoc>`.
    let car_ini: Option<Arc<IniDoc>> = match (
        base_car_ini,
        car_fix_set
            .as_ref()
            .and_then(|f| f.load_ini_overlay(&format!("{stem_lower}.ini"))),
    ) {
        (Some(base), Some(ov)) => Some(Arc::new(base.merge_overlay(&ov))),
        (base, _) => base,
    };
    let settings_ini = load_ini_doc_cached(
        find_sibling_file(car_dir, &format!("{stem_lower}_settings.ini")),
        cache,
        cancel,
    )?;
    let shaders_ini = load_ini_doc_cached(
        find_sibling_file(car_dir, &format!("{stem_lower}_shaders.ini"))
            .or_else(|| find_any_shaders_ini(car_dir)),
        cache,
        cancel,
    )?;
    let shader_settings_name = if opts.weather_overcast {
        format!("{stem_lower}_shader_settings_overcast.ini")
    } else {
        format!("{stem_lower}_shader_settings_clear.ini")
    };
    let base_shader_settings_ini = load_ini_doc_cached(
        find_sibling_file(car_dir, &shader_settings_name)
            .or_else(|| find_sibling_file(car_dir, &format!("{stem_lower}_shader_settings_clear.ini")))
            .or_else(|| find_any_shader_settings_ini(car_dir)),
        cache,
        cancel,
    )?;
    let shader_settings_ini: Option<Arc<IniDoc>> = match (
        base_shader_settings_ini,
        car_fix_set
            .as_ref()
            .and_then(|f| f.load_ini_overlay(&shader_settings_name)),
    ) {
        (Some(base), Some(ov)) => Some(Arc::new(base.merge_overlay(&ov))),
        (base, _) => base,
    };
    let shader_settings: Option<CarShaderSettings> =
        shader_settings_ini.as_deref().map(parse_car_shader_settings);
    let ghost_settings: GhostCarSettings = if opts.as_ghost {
        load_ini_doc_cached(
            find_sibling_file(&game_root.join("Cars"), "ghostcarsettings.ini"),
            cache,
            cancel,
        )?
        .as_deref()
        .map(parse_ghost_car_settings)
        .unwrap_or_default()
    } else {
        GhostCarSettings::default()
    };
    let has_ghost_mesh = opts.as_ghost
        && car_scene.meshes.iter().any(|m| {
            m.name.to_ascii_lowercase().starts_with("ghost_")
                && !m.positions.is_empty()
                && !m.indices.is_empty()
        });
    let parsed_car_ini = car_ini.as_deref().map(parse_car_ini);
    let ext_parts = CarPartPresence::detect(&car_scene);

    // Build merged material specs and resolve GPU textures only for non-ghost cars (ghost cars
    // hardcode `tex0: 0` with translucent cyan shading, so decoding/uploading car DDS textures
    // would waste VRAM and inflate `car_textures_total`/`resolved`).
    let mut mat_map: BTreeMap<String, ResolvedCarMaterial> = BTreeMap::new();
    let mut wear_tex = CarWearTextures::default();
    if !opts.as_ghost {
        let mud_surface = match opts.tyre {
            TyreKind::Gravel => MudSurfaceKind::Gravel,
            TyreKind::Tarmac => MudSurfaceKind::Tarmac,
            TyreKind::Snow => MudSurfaceKind::Snow,
        };
        let mud_table = if opts.apply_rbrhud_fixes {
            MudTextureTable::load(game_root)
        } else {
            None
        };
        let tex_index = CarTextureIndex::build(
            game_root,
            car_dir,
            car_folder_name,
            shaders_ini.as_deref(),
            car_fix_set.as_ref(),
            mud_table.as_ref(),
            mud_surface,
            opts.weather_wet,
        );

        // Precedence 1 (highest): RSF `Plugins/RBRHUD/gauges/<car>/` live 3D cockpit gauges,
        // `texture_migrations.ini` hood/chassis preservation, `type = permanent` bake, and
        // linear `emissive_mask` binding (`CarTextureNoDirtEmMask.pso`).
        let mut gauge_overrides: BTreeMap<String, (usize, Option<usize>)> = BTreeMap::new();
        if opts.enable_rbrhud_gauges
            && !opts.preview_only
            && RbrHudConfig::load_or_default(game_root).gauges_enabled
            && let Some(car_gauges) = RbrHudCarGauges::discover(
                game_root,
                car_folder_name,
                opts.rbrhud_gauge_variant.as_deref(),
            )
        {
            let migrations = TextureMigrationTable::load(game_root);
            for tgt in &car_gauges.targets {
                let Some((rem_w, rem_h, mut base_rgba)) = load_rgba8_image(&tgt.remapped_path)
                else {
                    continue;
                };
                if let Some(ref mig) = migrations
                    && !mig.valid_rects(&tgt.config.target_texture).is_empty()
                    && let Some(orig_asset) =
                        tex_index.load_texture(&tgt.config.target_texture, cache, cancel)?
                    && let Some((src_w, src_h, src_rgba)) = texture_asset_to_rgba8(&orig_asset)
                {
                    let _ = apply_texture_migrations_rgba(
                        &mut base_rgba,
                        rem_w,
                        rem_h,
                        &src_rgba,
                        src_w,
                        src_h,
                        mig,
                        &tgt.config.target_texture,
                    );
                }

                let need_atlas =
                    tgt.config.is_dynamic() || !tgt.config.permanent_drawables.is_empty();
                let atlas_loaded = if need_atlas {
                    load_rgba8_image(&tgt.atlas_texture_path)
                } else {
                    None
                };
                if !tgt.config.permanent_drawables.is_empty()
                    && let Some((aw, ah, ref atlas_rgba)) = atlas_loaded
                {
                    bake_permanent_drawables_rgba(
                        &mut base_rgba,
                        rem_w,
                        rem_h,
                        atlas_rgba,
                        aw,
                        ah,
                        &tgt.atlas,
                        &tgt.config.permanent_drawables,
                    );
                }

                let gauge_tex_idx = scene.push_texture(TextureAsset::Rgba8 {
                    name: format!("rbrhud_gauge:{}", tgt.config.target_texture),
                    width: rem_w,
                    height: rem_h,
                    data: base_rgba.clone(),
                });
                if tgt.config.is_dynamic()
                    && let Some((aw, ah, atlas_rgba)) = atlas_loaded
                {
                    scene.rbrhud_gauges.push(RbrHudGaugeSceneTarget {
                        tex_idx: gauge_tex_idx,
                        orig_width: rem_w,
                        orig_height: rem_h,
                        base_rgba,
                        atlas_width: aw,
                        atlas_height: ah,
                        atlas_rgba,
                        atlas: tgt.atlas.clone(),
                        config: tgt.config.clone(),
                    });
                }

                let em_tex_idx = tgt.emissive_mask_path.as_deref().and_then(|em_path| {
                    let sp = StampedPath::from_path(em_path);
                    let dds_opt = if let Some(ref sp) = sp
                        && let Some(CachedTexture::Dds(img)) = cache.get_loose_texture(sp)
                    {
                        Some(img)
                    } else if let Ok(bytes) = fs::read(em_path)
                        && let Ok(dds) = DdsImage::parse(&bytes)
                    {
                        let arc = Arc::new(dds);
                        if let Some(ref sp) = sp {
                            cache.insert_loose_texture(sp, CachedTexture::Dds(Arc::clone(&arc)));
                        }
                        Some(arc)
                    } else {
                        None
                    };
                    dds_opt.map(|image| {
                        scene.push_linear_texture(TextureAsset::SharedDds {
                            name: format!("rbrhud_em_mask:{}", tgt.config.target_texture),
                            image,
                        })
                    })
                });

                let key_low = Path::new(&tgt.config.target_texture)
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or(&tgt.config.target_texture)
                    .to_ascii_lowercase();
                gauge_overrides.insert(key_low.clone(), (gauge_tex_idx, em_tex_idx));
                if let Some(stem) = key_low.strip_suffix(".dds") {
                    gauge_overrides.insert(stem.to_string(), (gauge_tex_idx, em_tex_idx));
                }
            }
        }

        let mut mat_specs: BTreeMap<String, CarMaterialSpec> = BTreeMap::new();
        for mat in &car_scene.materials {
            let key = mat.name.to_ascii_lowercase();
            mat_specs.insert(key, CarMaterialSpec::from_sgc(mat));
        }
        if let Some(sh) = shaders_ini.as_deref() {
            merge_shaders_ini_materials(sh, &mut mat_specs);
        }
        let total_mats = mat_specs.len();
        let mut loaded_tex_cache: BTreeMap<String, usize> = BTreeMap::new();
        for (mat_i, (key, spec)) in mat_specs.iter().enumerate() {
            if mat_i % 4 == 0 && is_cancelled() {
                return Err(RenderError::Cancelled);
            }
            let resolved = resolve_material_spec(
                spec,
                &tex_index,
                &gauge_overrides,
                &mut loaded_tex_cache,
                scene,
                cache,
                cancel,
            )?;
            mat_map.insert(key.clone(), resolved);
            if total_mats > 0 && (mat_i % 4 == 0 || mat_i + 1 == total_mats) {
                let frac = 0.22 + 0.58 * ((mat_i + 1) as f32 / total_mats as f32);
                let msg = format!("LOADING CAR TEXTURES ({}/{})", mat_i + 1, total_mats);
                progress(frac, &msg);
            }
        }
        if !opts.preview_only {
            wear_tex = resolve_car_wear_textures(
                shaders_ini.as_deref(),
                &tex_index,
                &mut loaded_tex_cache,
                scene,
                cache,
                cancel,
            )?;
        }
        if is_cancelled() {
            return Err(RenderError::Cancelled);
        }
        progress(0.85, "BUILDING CAR MESHES & CREW");
    }

    // Resolve canonical 4-corner wheel hub rest positions in raw car space FIRST (`RR-2`, `RR2-4`),
    // then derive `ground_offset_y` from `target_hub.y - wheel_half_height` of the active tyre
    // meshes so cars with dropped/stacked raw wheel nodes (e.g. `i20_WRC_20` tarmac `rb`/`rf`) sit
    // flush on the road instead of hovering ~9.8 cm above it.
    let raw_rest_wheel_hubs =
        resolve_car_rest_wheel_hubs(&car_scene, &mesh_worlds, opts.tyre, Mat4::IDENTITY);

    // Compute minimum Y of the active tarmac/gravel/snow wheels (or all exterior meshes)
    // in car-local space so tyres sit flush on the stage road surface.
    let mut min_y = f32::INFINITY;
    let mut wheel_min_y = f32::INFINITY;
    for (mesh, world_arr) in car_scene.meshes.iter().zip(&mesh_worlds) {
        let Some((scope, _)) = classify_car_mesh_scope(
            mesh,
            opts.tyre,
            car_ini.as_deref(),
            parsed_car_ini.as_ref(),
            opts.as_ghost,
            opts.preview_only,
            ext_parts,
        ) else {
            continue;
        };
        if scope == CarViewScope::InteriorOnly {
            continue;
        }
        let m = Mat4::from_cols_array_2d(world_arr);
        let wheel_slot = classify_wheel_slot(&mesh.name);
        let mut mesh_y_min = f32::INFINITY;
        let mut mesh_y_max = f32::NEG_INFINITY;
        for p in &mesh.positions {
            let wp = m.transform_point3(Vec3::from(*p));
            if wp.is_finite() {
                min_y = min_y.min(wp.y);
                mesh_y_min = mesh_y_min.min(wp.y);
                mesh_y_max = mesh_y_max.max(wp.y);
            }
        }
        if let Some(wi) = wheel_slot
            && mesh_y_min.is_finite()
            && mesh_y_max.is_finite()
        {
            let eff_y_min = if let Some(target_hub) = raw_rest_wheel_hubs[wi] {
                let half_h = 0.5 * (mesh_y_max - mesh_y_min);
                target_hub.y - half_h
            } else {
                mesh_y_min
            };
            wheel_min_y = wheel_min_y.min(eff_y_min);
        }
    }
    let ground_offset_y = if wheel_min_y.is_finite() {
        -wheel_min_y
    } else if min_y.is_finite() {
        -min_y
    } else {
        0.0
    };

    // Build car-to-world placement matrix:
    // In RBR .sgc car space: forward = -Z, up = +Y, left = +X, right = -X (LH Y-up).
    // Stage frame: `fwd` = road tangent, `up` = +Y, `right = up × fwd` (LH Y-up).
    // Mapping: car +X -> -right, car +Y -> +up, car +Z -> -fwd.
    // Determinant = det([-right, +up, -fwd]) = +det([right, up, fwd]) = +1 (proper rotation!).
    let pose = opts.pose_override.unwrap_or(scene.start_pose);
    let fwd = Vec3::new(pose.forward.x, 0.0, pose.forward.z).normalize_or(Vec3::Z);
    let right = Vec3::Y.cross(fwd).normalize_or(Vec3::X);
    let car_origin_static = pose.position + Vec3::Y * (ground_offset_y + 0.02);
    let car_to_world_static = Mat4::from_cols(
        (-right).extend(0.0),
        Vec3::Y.extend(0.0),
        (-fwd).extend(0.0),
        car_origin_static.extend(1.0),
    );
    let local_shift = Mat4::from_translation(Vec3::Y * ground_offset_y);
    if scene.game_root.is_none() {
        scene.game_root = Some(game_root.to_path_buf());
    }
    if !opts.as_ghost {
        scene.car_ground_offset_y = ground_offset_y;
        scene.car_is_dynamic = opts.dynamic_car;
        scene.car_light_flare_dir = Some(car_dir.join("Textures"));
        if let Some(ref cini) = parsed_car_ini {
            let mut flares = cini.resolve_light_flares(settings_ini.as_deref());
            for f in &mut flares {
                f.pos[1] += ground_offset_y;
            }
            scene.car_light_flares = flares;
        } else {
            scene.car_light_flares.clear();
        }
        scene.car_ini = parsed_car_ini.clone();
    }
    let base_transform = if opts.as_ghost {
        local_shift
    } else if opts.dynamic_car {
        scene.car_initial_body_matrix = Mat4::from_cols(
            (-right).extend(0.0),
            Vec3::Y.extend(0.0),
            (-fwd).extend(0.0),
            pose.position.extend(1.0),
        );
        local_shift
    } else {
        scene.car_initial_body_matrix = Mat4::from_cols(
            (-right).extend(0.0),
            Vec3::Y.extend(0.0),
            (-fwd).extend(0.0),
            pose.position.extend(1.0),
        );
        car_to_world_static
    };

    // Shift resolved 4-corner wheel hub rest positions into `local_shift` car space (`RR-2`, `RR2-4`).
    let rest_wheel_hubs =
        raw_rest_wheel_hubs.map(|h| h.map(|p| p + Vec3::Y * ground_offset_y));

    // Track wheel, brake-disc, & detachable panel mesh bounds in car-local Y-up space for exact dynamic pivots.
    let mut wheel_mins = [Vec3::splat(f32::INFINITY); 4];
    let mut wheel_maxs = [Vec3::splat(f32::NEG_INFINITY); 4];
    let mut brakedisc_mins = [Vec3::splat(f32::INFINITY); 4];
    let mut brakedisc_maxs = [Vec3::splat(f32::NEG_INFINITY); 4];
    let mut panel_mins = [Vec3::splat(f32::INFINITY); 7];
    let mut panel_maxs = [Vec3::splat(f32::NEG_INFINITY); 7];
    let mut panel_node_origins: [Option<Vec3>; 7] = [None; 7];
    let mut has_embedded_crew = false;
    // Pre-scan sibling `e_brakedisc_{lf,rf,lb,rb}_lit` vertex counts so coplanar identical cold
    // rotors (`SwitchBox=brakedisc_*`, 91 shipped pairs) are tagged `BrakeDiscCold` to prevent
    // Z-fighting when glowing, while keeping caliper-bearing cold meshes (`Lotus_Exige`) visible.
    let mut lit_brakedisc_verts = [0usize; 4];
    let mut windscreen_basis: Option<(Vec3, Vec3, Vec3)> = None;
    if !opts.as_ghost && !opts.preview_only {
        for m in &car_scene.meshes {
            let low = m.name.to_ascii_lowercase();
            if low.contains("brakedisc")
                && low.ends_with("_lit")
                && let Some(corner) = classify_brakedisc_slot(&low)
            {
                lit_brakedisc_verts[corner] = lit_brakedisc_verts[corner].max(m.positions.len());
            }
        }
    }

    // Emit GPU draws for every visible exterior (`e_*`) & interior (`i_*`) mesh & face block.
    for (mesh_idx, ((mesh, node_arr), world_arr)) in car_scene
        .meshes
        .iter()
        .zip(&mesh_nodes)
        .zip(&mesh_worlds)
        .enumerate()
    {
        if mesh_idx.is_multiple_of(8)
            && cancel.is_some_and(|c| c.load(Ordering::Relaxed))
        {
            return Err(RenderError::Cancelled);
        }
        // Bundle 3 (`HedgeHog3D.dll!0x100201b0` + `RBR!0x005f6930` & `0x1000aab0` + `0x10074ad0`):
        // extract `k_windscreen` geometric quad aspect and `pc_e_premove` Z-only cabin particle
        // occlusion shell BEFORE `classify_car_mesh_scope` (keeping `classify_car_mesh_scope`
        // returning `None` for both helper meshes).
        if !opts.as_ghost && !opts.preview_only {
            let low_helper = mesh.name.to_ascii_lowercase();
            if low_helper == "k_windscreen" && mesh.positions.len() == 4 {
                let node_m = Mat4::from_cols_array_2d(&mesh.node_matrix_col_major());
                let corners: [Vec3; 4] = std::array::from_fn(|i| {
                    node_m.transform_point3(Vec3::from(mesh.positions[i]))
                });
                if corners.iter().all(|c| c.is_finite()) {
                    // Exact `RBR!0x005f6930` (`NParticleSystem2D::OnWindscreenData`) corner basis:
                    // `p_br = min_y(x > 0)`, `p_bl = min_y(x <= 0)`, `p_tr = max_y(x > 0)`,
                    // `aspect = |p_bl - p_br| / |p_tr - p_br|`.
                    let mut p_br: Option<Vec3> = None;
                    let mut p_bl: Option<Vec3> = None;
                    let mut p_tr: Option<Vec3> = None;
                    for &c in &corners {
                        if c.x > 0.0 {
                            if p_br.is_none_or(|cur| c.y < cur.y) {
                                p_br = Some(c);
                            }
                            if p_tr.is_none_or(|cur| c.y > cur.y) {
                                p_tr = Some(c);
                            }
                        } else if p_bl.is_none_or(|cur| c.y < cur.y) {
                            p_bl = Some(c);
                        }
                    }
                    if let (Some(br), Some(bl), Some(tr)) = (p_br, p_bl, p_tr) {
                        let w = (bl - br).length();
                        let h = (tr - br).length();
                        if h > 1e-4 && w > 1e-4 {
                            windscreen_basis = Some((br, bl, tr));
                            let asp = w / h;
                            if asp.is_finite() && (0.5..=4.0).contains(&asp) {
                                scene.windscreen_quad_aspect = Some(asp);
                            }
                        }
                    }
                    if mesh.uvs.len() >= 2 {
                        let du = mesh.uvs[1][0] - mesh.uvs[0][0];
                        let dv = mesh.uvs[1][1] - mesh.uvs[0][1];
                        let uv_len = du.hypot(dv);
                        let world_len = (corners[1] - corners[0]).length();
                        if world_len > 1e-4 && uv_len.is_finite() {
                            scene.windscreen_uv_world_scale = Some(uv_len / world_len);
                        }
                    }
                }
                continue;
            }
            if low_helper == "pc_e_premove" && !mesh.positions.is_empty() && mesh.indices.len() >= 3
            {
                let mesh_mat = base_transform * Mat4::from_cols_array_2d(world_arr);
                let flip_winding = mesh_mat.determinant() < 0.0;
                let vbase = scene.vertices.len() as u32;
                let ibase = scene.indices.len() as u32;
                let mut bmin = Vec3::splat(f32::INFINITY);
                let mut bmax = Vec3::splat(f32::NEG_INFINITY);
                scene.vertices.reserve(mesh.positions.len());
                for &p in &mesh.positions {
                    let wp = mesh_mat.transform_point3(Vec3::from(p));
                    let safe_p = if wp.is_finite() {
                        bmin = bmin.min(wp);
                        bmax = bmax.max(wp);
                        wp.to_array()
                    } else {
                        [0.0, 0.0, 0.0]
                    };
                    scene.vertices.push(GpuVertex {
                        position: safe_p,
                        normal: [0.0, 1.0, 0.0],
                        color: [1.0, 1.0, 1.0, 1.0],
                        uv0: [0.0, 0.0],
                        uv1: [0.0, 0.0],
                        uv2: [0.0, 0.0],
                        uv3: [0.0, 0.0],
                        weights: [0.0, 0.0],
                    });
                }
                let tri_count = mesh.indices.len() / 3;
                push_indices(&mut scene.indices, &mesh.indices, flip_winding);
                scene.draws.push(DrawSurface {
                    layer: RenderLayer::ParticleOcclusion,
                    lod: LodClass::Always,
                    bounds_center: pose.position,
                    bounds_min: bmin,
                    bounds_max: bmax,
                    vertex_offset: vbase,
                    first_index: ibase,
                    index_count: (tri_count * 3) as u32,
                    tex0: 0,
                    transform_slot: if opts.dynamic_car { 1 } else { 0 },
                    is_player_car: true,
                    car_view_scope: CarViewScope::ExteriorOnly,
                    cull_backface: false,
                    ..DrawSurface::default()
                });
                continue;
            }
        }
        let Some((mesh_view_scope, default_hidden_in_cockpit)) =
            (if opts.as_ghost && has_ghost_mesh {
                let low_name = mesh.name.to_ascii_lowercase();
                low_name
                    .starts_with("ghost_")
                    .then_some((CarViewScope::Both, false))
            } else {
                classify_car_mesh_scope(
                    mesh,
                    opts.tyre,
                    car_ini.as_deref(),
                    parsed_car_ini.as_ref(),
                    opts.as_ghost,
                    opts.preview_only,
                    ext_parts,
                )
            })
        else {
            continue;
        };
        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            continue;
        }

        let mesh_low = mesh.name.to_ascii_lowercase();
        let is_interior_mesh = mesh_low.starts_with("i_");
        let embedded_crew_role = if opts.as_ghost {
            None
        } else if mesh_low == "e_codriver"
            || mesh_low.starts_with("e_codriver_")
            || mesh_low == "i_codriver"
            || mesh_low.starts_with("i_codriver_")
        {
            if !is_interior_mesh {
                has_embedded_crew = true;
            }
            Some(CrewRole::CoDriver)
        } else if mesh_low == "e_drivers"
            || mesh_low == "e_driver"
            || mesh_low.starts_with("e_driver_")
            || mesh_low == "i_drivers"
            || mesh_low == "i_driver"
            || mesh_low.starts_with("i_driver_")
        {
            if !is_interior_mesh {
                has_embedded_crew = true;
            }
            Some(CrewRole::Driver)
        } else {
            None
        };

        let wheel_slot = classify_wheel_slot(&mesh.name);
        let brakedisc_slot = if !opts.as_ghost {
            classify_brakedisc_slot(&mesh_low)
        } else {
            None
        };
        let grunk_slot = if !opts.as_ghost && opts.dynamic_car {
            classify_grunk_slot(&mesh_low)
        } else {
            None
        };
        let susp_link_slot = if !opts.as_ghost && opts.dynamic_car {
            classify_susp_link_slot(&mesh_low)
        } else {
            None
        };
        let lamp_role = if opts.as_ghost {
            None
        } else {
            classify_car_lamp_role(
                &mesh_low,
                car_ini.as_deref(),
                mesh.positions.len(),
                &lit_brakedisc_verts,
            )
        };
        let car_part = if opts.dynamic_car && !opts.as_ghost {
            mesh.classify_car_part()
        } else {
            SgcCarPartKind::Chassis
        };
        let detachable_panel = match car_part {
            SgcCarPartKind::Detachable(p) => Some(p),
            _ => None,
        };
        let wiper_side = match car_part {
            SgcCarPartKind::Wiper(side) => Some(side),
            _ => None,
        };
        let is_steering_wheel = car_part == SgcCarPartKind::SteeringWheel;

        let is_dynamic = opts.dynamic_car || opts.as_ghost;
        let slot_offset = if opts.as_ghost { 5 } else { 0 };
        let transform_slot = if is_dynamic {
            if let Some(w) = wheel_slot {
                2 + w as u32 + slot_offset
            } else if let Some(bd) = brakedisc_slot {
                BRAKEDISC_SLOT_BASE + bd as u32
            } else if let Some(gr) = grunk_slot {
                GRUNK_SLOT_BASE + gr as u32
            } else if let Some((c, part)) = susp_link_slot {
                SUSP_LINK_SLOT_BASE + (c as u32) * 4 + u32::from(part)
            } else if is_steering_wheel {
                if is_interior_mesh {
                    INTERIOR_STEERING_WHEEL_SLOT
                } else {
                    STEERING_WHEEL_SLOT
                }
            } else if let Some(side) = wiper_side {
                match (side, is_interior_mesh) {
                    (SgcWiperSide::Left, true) => INTERIOR_WIPER_LEFT_SLOT,
                    (SgcWiperSide::Left, false) => WIPER_LEFT_SLOT,
                    (SgcWiperSide::Right, true) => INTERIOR_WIPER_RIGHT_SLOT,
                    (SgcWiperSide::Right, false) => WIPER_RIGHT_SLOT,
                }
            } else if let Some(panel) = detachable_panel {
                DETACHABLE_PANEL_SLOT_BASE + panel.index() as u32
            } else {
                1 + slot_offset
            }
        } else {
            0
        };

        // Steering wheel & windshield wiper vertices live in spindle-local `object_offset` space
        // while `models[11|20|21]` carry `body_mat * node_matrix * R_z(angle)`.
        // Store `e_*` and `i_*` `NodeTM`s independently (55/108 cars have `e_steeringwheel` vs
        // `i_steeringwheel` differing by >1 mm, and 123 wiper pairs differ up to 0.34 m).
        let (mesh_mat, runtime_node_mat) = if is_steering_wheel {
            let node_m = local_shift * Mat4::from_cols_array_2d(node_arr);
            if is_interior_mesh {
                scene.car_interior_steering_node_matrix = Some(node_m);
                if scene.car_steering_node_matrix.is_none() {
                    scene.car_steering_node_matrix = Some(node_m);
                }
            } else {
                scene.car_steering_node_matrix = Some(node_m);
            }
            (
                Mat4::from_cols_array_2d(&mesh.object_offset.to_col_major_mat4()),
                Some(node_m),
            )
        } else if let Some(side) = wiper_side {
            let node_m = local_shift * Mat4::from_cols_array_2d(node_arr);
            let obj_m = Mat4::from_cols_array_2d(&mesh.object_offset.to_col_major_mat4());
            let mut centroid = Vec3::ZERO;
            let mut count = 0u32;
            for p in &mesh.positions {
                let lp = obj_m.transform_point3(Vec3::from(*p));
                if lp.is_finite() {
                    centroid += lp;
                    count += 1;
                }
            }
            let c_local = if count > 0 {
                centroid / count as f32
            } else {
                Vec3::X * 0.25
            };
            // Auto-detect rotation sign around wiper spindle local +Z so `angle > 0` always
            // sweeps the blade UPWARD across the windscreen (`+Y` in car space) on all 110 cars.
            let y_plus = node_m
                .transform_point3(Mat4::from_rotation_z(0.55).transform_point3(c_local))
                .y;
            let y_minus = node_m
                .transform_point3(Mat4::from_rotation_z(-0.55).transform_point3(c_local))
                .y;
            let sweep_sign = if y_plus >= y_minus { 1.0 } else { -1.0 };
            match (side, is_interior_mesh) {
                (SgcWiperSide::Left, true) => {
                    scene.car_interior_wiper_left_node = Some((node_m, sweep_sign));
                    if scene.car_wiper_left_node.is_none() {
                        scene.car_wiper_left_node = Some((node_m, sweep_sign));
                    }
                }
                (SgcWiperSide::Right, true) => {
                    scene.car_interior_wiper_right_node = Some((node_m, sweep_sign));
                    if scene.car_wiper_right_node.is_none() {
                        scene.car_wiper_right_node = Some((node_m, sweep_sign));
                    }
                }
                (SgcWiperSide::Left, false) => {
                    scene.car_wiper_left_node = Some((node_m, sweep_sign));
                }
                (SgcWiperSide::Right, false) => {
                    scene.car_wiper_right_node = Some((node_m, sweep_sign));
                }
            }
            (obj_m, Some(node_m))
        } else {
            (base_transform * Mat4::from_cols_array_2d(world_arr), None)
        };
        // `RR-1`: 3ds Max `.sgc` exporter already pre-inverts local triangle winding on negative-
        // determinant reflected nodes (verified across 347 meshes on 80/108 shipped cars, plus
        // `PORSCHE911_SCRS_GrpB.sgc` wipers) while storing standard outward normals mapped by
        // `M^{-T}`. Never negate `n`, and only flip indices when `combined_det < 0` AND transformed
        // geometric CW face normals actually disagree with `inv(M)^T * n`.
        let final_mat = match runtime_node_mat {
            Some(nm) => nm * mesh_mat,
            None => mesh_mat,
        };
        let combined_det = final_mat.determinant();
        let mesh_det = mesh_mat.determinant();
        let normal_mat = if mesh_det.abs() > 1e-8 {
            Mat3::from_mat4(mesh_mat).inverse().transpose()
        } else {
            Mat3::from_mat4(mesh_mat)
        };
        let flip_winding = if combined_det < 0.0 {
            let final_normal_mat = if combined_det.abs() > 1e-8 {
                Mat3::from_mat4(final_mat).inverse().transpose()
            } else {
                Mat3::from_mat4(final_mat)
            };
            let mut agree_sum = 0.0f32;
            for tri in mesh.indices.as_chunks::<3>().0 {
                let (i0, i1, i2) = (usize::from(tri[0]), usize::from(tri[1]), usize::from(tri[2]));
                let (Some(&p0r), Some(&p1r), Some(&p2r)) = (
                    mesh.positions.get(i0),
                    mesh.positions.get(i1),
                    mesh.positions.get(i2),
                ) else {
                    continue;
                };
                let p0 = final_mat.transform_point3(Vec3::from(p0r));
                let p1 = final_mat.transform_point3(Vec3::from(p1r));
                let p2 = final_mat.transform_point3(Vec3::from(p2r));
                let fn_cw = (p1 - p0).cross(p2 - p0);
                if fn_cw.length_squared() < 1e-12 {
                    continue;
                }
                let n0 = final_normal_mat.mul_vec3(Vec3::from(
                    mesh.normals.get(i0).copied().unwrap_or([0.0, 1.0, 0.0]),
                ));
                let n1 = final_normal_mat.mul_vec3(Vec3::from(
                    mesh.normals.get(i1).copied().unwrap_or([0.0, 1.0, 0.0]),
                ));
                let n2 = final_normal_mat.mul_vec3(Vec3::from(
                    mesh.normals.get(i2).copied().unwrap_or([0.0, 1.0, 0.0]),
                ));
                agree_sum += fn_cw.dot(n0 + n1 + n2);
            }
            agree_sum < 0.0
        } else {
            false
        };
        let vbase = scene.vertices.len() as u32;
        let car_local_mat = local_shift * Mat4::from_cols_array_2d(world_arr);

        // `RR-2`: For wheel meshes (`e_wheel_*`), re-center vertices around their own local centroid
        // so dynamic wheels live at `(0, 0, 0)` (placed by `car_wheel_pivots[wi]` / live physics hubs),
        // and rotate 180° around Y if a stacked/wrong-side wheel mesh faces inward toward the chassis.
        let wheel_recenter = if let Some(wi) = wheel_slot {
            let mut wmin = Vec3::splat(f32::INFINITY);
            let mut wmax = Vec3::splat(f32::NEG_INFINITY);
            let mut n_sum = Vec3::ZERO;
            let car_nmat = {
                let d = car_local_mat.determinant();
                if d.abs() > 1e-8 {
                    Mat3::from_mat4(car_local_mat).inverse().transpose()
                } else {
                    Mat3::from_mat4(car_local_mat)
                }
            };
            for (i, p) in mesh.positions.iter().enumerate() {
                let lp = car_local_mat.transform_point3(Vec3::from(*p));
                if lp.is_finite() {
                    wmin = wmin.min(lp);
                    wmax = wmax.max(lp);
                }
                if let Some(&rn) = mesh.normals.get(i) {
                    let wn = car_nmat.mul_vec3(Vec3::from(rn));
                    if wn.is_finite() {
                        n_sum += wn;
                    }
                }
            }
            if wmin.is_finite() && wmax.is_finite() {
                let orig_centroid = 0.5 * (wmin + wmax);
                let target_hub = rest_wheel_hubs[wi].unwrap_or(orig_centroid);
                let side_sign = if wi == 0 || wi == 2 { 1.0f32 } else { -1.0f32 };
                let moved = orig_centroid.distance(target_hub) > 0.20;
                let avg_nx = n_sum.x / (mesh.positions.len().max(1) as f32);
                let turn_180 = moved && (avg_nx * side_sign) < -0.02;
                Some((orig_centroid, target_hub, turn_180))
            } else {
                None
            }
        } else {
            None
        };
        let static_car_frame = base_transform * local_shift.inverse();
        let window_slot = detect_car_window_slot(&mesh.name);
        let window_centroid = if window_slot.is_some() {
            let mut wmin = Vec3::splat(f32::INFINITY);
            let mut wmax = Vec3::splat(f32::NEG_INFINITY);
            for p in &mesh.positions {
                let lp = car_local_mat.transform_point3(Vec3::from(*p));
                if lp.is_finite() {
                    wmin = wmin.min(lp);
                    wmax = wmax.max(lp);
                }
            }
            if wmin.is_finite() && wmax.is_finite() {
                Some(0.5 * (wmin + wmax))
            } else {
                None
            }
        } else {
            None
        };

        scene.vertices.reserve(mesh.positions.len());
        for i in 0..mesh.positions.len() {
            let raw_n = mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
            let (pos, n) = if let Some((orig_c, target_hub, turn_180)) = wheel_recenter {
                let mut lp = car_local_mat.transform_point3(Vec3::from(mesh.positions[i])) - orig_c;
                let car_nmat = {
                    let d = car_local_mat.determinant();
                    if d.abs() > 1e-8 {
                        Mat3::from_mat4(car_local_mat).inverse().transpose()
                    } else {
                        Mat3::from_mat4(car_local_mat)
                    }
                };
                let mut ln = car_nmat.mul_vec3(Vec3::from(raw_n));
                if turn_180 {
                    lp = Vec3::new(-lp.x, lp.y, -lp.z);
                    ln = Vec3::new(-ln.x, ln.y, -ln.z);
                }
                if is_dynamic {
                    (lp, ln)
                } else {
                    let p_car = lp + target_hub;
                    (
                        static_car_frame.transform_point3(p_car),
                        Mat3::from_mat4(static_car_frame).mul_vec3(ln),
                    )
                }
            } else {
                (
                    mesh_mat.transform_point3(Vec3::from(mesh.positions[i])),
                    normal_mat.mul_vec3(Vec3::from(raw_n)),
                )
            };
            if is_dynamic && mesh_view_scope != CarViewScope::InteriorOnly && pos.is_finite() {
                if let Some(wi) = wheel_slot {
                    if let Some((_, target_hub, _)) = wheel_recenter {
                        wheel_mins[wi] = wheel_mins[wi].min(target_hub);
                        wheel_maxs[wi] = wheel_maxs[wi].max(target_hub);
                    } else {
                        wheel_mins[wi] = wheel_mins[wi].min(pos);
                        wheel_maxs[wi] = wheel_maxs[wi].max(pos);
                    }
                } else if let Some(bi) = brakedisc_slot {
                    brakedisc_mins[bi] = brakedisc_mins[bi].min(pos);
                    brakedisc_maxs[bi] = brakedisc_maxs[bi].max(pos);
                } else if let Some(panel) = detachable_panel {
                    let pi = panel.index();
                    panel_mins[pi] = panel_mins[pi].min(pos);
                    panel_maxs[pi] = panel_maxs[pi].max(pos);
                    if panel_node_origins[pi].is_none() {
                        let raw_node_m = Mat4::from_cols_array_2d(node_arr);
                        let raw_origin = raw_node_m.w_axis.truncate();
                        if raw_origin.is_finite() && raw_origin.length_squared() > 1e-4 {
                            let shifted = (local_shift * raw_node_m).w_axis.truncate();
                            if shifted.is_finite() {
                                panel_node_origins[pi] = Some(shifted);
                            }
                        }
                    }
                }
            }
            let normal = n.normalize_or(Vec3::Y).to_array();
            let uv = mesh.uvs.get(i).copied().unwrap_or([0.0, 0.0]);
            // Precompute retail `HedgeHog3D.dll!0x100165d0..0x10016850` planar `WS_Broken.dds`
            // crack UVs into `uv1`/`uv2` on car windows (`RR-15`):
            // - Front/rear (`slot 0/5`): left half centered at `0.375` (`[0.0, 0.5]`),
            //   right half centered at `0.625` (`[0.5, 1.0]`).
            // - Side windows (`slot 1..=4`): centered at `0.375` (odd) or `0.625` (even), never `0.5`.
            let (uv1, uv2) = if let (Some(slot), Some(c)) = (window_slot, window_centroid) {
                let lp = car_local_mat.transform_point3(Vec3::from(mesh.positions[i]));
                let v = 0.5 - (lp.y - c.y) * 2.0;
                if slot == 0 || slot == 5 {
                    let u0 = ((lp.x - c.x) * 0.6 + 0.375).min(0.5);
                    let u1 = ((lp.x - c.x) * 0.6 + 0.625).max(0.5);
                    ([u0, v], [u1, v])
                } else {
                    let side_base = if slot % 2 == 1 { 0.375 } else { 0.625 };
                    let u0 = (lp.z - c.z) * 0.8 + side_base;
                    ([u0, v], [u0, v])
                }
            } else {
                (uv, uv)
            };
            scene.vertices.push(GpuVertex {
                position: pos.to_array(),
                normal,
                color: [1.0, 1.0, 1.0, 1.0],
                uv0: uv,
                uv1,
                uv2,
                uv3: [0.0, 0.0],
                weights: [0.0, 0.0],
            });
        }

        // Attach matching `(17, 0)` `CHH_ShadowGeometry` stencil shadow volumes (`HedgeHog3D.dll!0x1001fac0`,
        // `0x1001fb30`, `0x1003ff50`). Retail `0x1001fb30` (`0x1001fc52..0x1001fc63`) attaches at
        // most ONE `(17, 0)` per exterior `e_*` mesh (first-match wins, returning immediately while
        // refcounting `[sv+0x150]`). Ghost cars never load or cast stencil shadows (`0x1001f3f1`).
        if !opts.as_ghost && mesh_view_scope != CarViewScope::InteriorOnly {
            for sv in &car_scene.shadow_volumes {
                if sv.vertices.is_empty()
                    || sv.faces.is_empty()
                    || !sv.matches_exterior_geom_name(&mesh.name)
                {
                    continue;
                }
                let sv_local_rel = Mat4::from_cols_array_2d(&sv.node_matrix_col_major())
                    * Mat4::from_cols_array_2d(&sv.object_offset.to_col_major_mat4());
                let inv_transpose_3 = |m: Mat4| -> Mat3 {
                    let d = m.determinant();
                    if d.abs() > 1e-8 {
                        Mat3::from_mat4(m).inverse().transpose()
                    } else {
                        Mat3::from_mat4(m)
                    }
                };
                let mut baked_verts = Vec::with_capacity(sv.vertices.len());
                let mut baked_faces = Vec::with_capacity(sv.faces.len());
                if let Some((orig_c, target_hub, turn_180)) = wheel_recenter {
                    let s_car_local =
                        local_shift * Mat4::from_cols_array_2d(node_arr) * sv_local_rel;
                    let s_nmat = inv_transpose_3(s_car_local);
                    let static_nmat = Mat3::from_mat4(static_car_frame);
                    for &v in &sv.vertices {
                        let mut lp = s_car_local.transform_point3(Vec3::from(v)) - orig_c;
                        if turn_180 {
                            lp = Vec3::new(-lp.x, lp.y, -lp.z);
                        }
                        let pos = if is_dynamic {
                            lp
                        } else {
                            static_car_frame.transform_point3(lp + target_hub)
                        };
                        baked_verts.push(pos.to_array());
                    }
                    for f in &sv.faces {
                        let mut ln = s_nmat.mul_vec3(Vec3::from(f.normal));
                        if turn_180 {
                            ln = Vec3::new(-ln.x, ln.y, -ln.z);
                        }
                        let n = if is_dynamic {
                            ln
                        } else {
                            static_nmat.mul_vec3(ln)
                        };
                        baked_faces.push(crate::scene::CarShadowFace {
                            vertices: f.vertices,
                            normal: n.normalize_or(Vec3::Y).to_array(),
                        });
                    }
                } else {
                    // Retail `0x100029d0 -> 0x1003ff50`: `M_shadow = M_e_node * sv.node_matrix * sv.object_offset`
                    // (never double-applying the parent `e_*` mesh's `object_offset`).
                    let s_mat = if is_dynamic && runtime_node_mat.is_some() {
                        sv_local_rel
                    } else {
                        base_transform * Mat4::from_cols_array_2d(node_arr) * sv_local_rel
                    };
                    let s_nmat = inv_transpose_3(s_mat);
                    for &v in &sv.vertices {
                        baked_verts.push(s_mat.transform_point3(Vec3::from(v)).to_array());
                    }
                    for f in &sv.faces {
                        let n = s_nmat.mul_vec3(Vec3::from(f.normal)).normalize_or(Vec3::Y);
                        baked_faces.push(crate::scene::CarShadowFace {
                            vertices: f.vertices,
                            normal: n.to_array(),
                        });
                    }
                }
                scene
                    .car_shadow_volumes
                    .push(crate::scene::CarShadowVolumeMesh {
                        name: sv.name.clone(),
                        transform_slot,
                        vertices: baked_verts,
                        faces: baked_faces,
                    });
                // Retail `0x1001fb30` (`0x1001fc63 ret 4`): first matching `(17, 0)` wins per `e_*` mesh.
                break;
            }
        }

        // Retain CPU deformation data for deformable non-ghost dynamic car meshes
        // (`HedgeHog3D.dll!0x1000acf0` + `0x10003b80`).
        if opts.dynamic_car
            && !opts.as_ghost
            && !opts.preview_only
            && !is_steering_wheel
            && wiper_side.is_none()
            && wheel_slot.is_none()
            && let Some(ref deform) = mesh.deform
            && !deform.displacements.is_empty()
            && !deform.zone_weights.is_empty()
        {
            scene.deformable_car_meshes.push(DeformableCarMesh {
                vertex_start: vbase,
                base_vertices: scene.vertices[vbase as usize..].to_vec(),
                local_base_positions: mesh.positions.clone(),
                mesh_mat,
                deform: deform.clone(),
            });
        }

        let light_switch = if opts.as_ghost {
            None
        } else {
            resolve_mesh_light_switch(&mesh_low, parsed_car_ini.as_ref())
        };
        let emissive_boost = match light_switch {
            _ if matches!(lamp_role, Some(CarLampRole::BrakeDiscLit(_))) => 2.25,
            Some((CarLightKind::Headlight, true)) if is_interior_mesh => 1.25,
            Some((_, true)) => 1.65,
            _ if is_interior_mesh && is_cockpit_cluster_mesh(&mesh_low) => -0.82,
            _ => 0.0,
        };
        let is_window_mesh = mesh_low.contains("window")
            || mesh_low.contains("windscreen")
            || mesh_low.contains("glass");

        if mesh.face_blocks.is_empty() {
            let ibase = scene.indices.len() as u32;
            push_indices(&mut scene.indices, &mesh.indices, flip_winding);
            let index_count = (mesh.indices.len() / 3 * 3) as u32;
            let (w_tex1, w_tex2, mut car_wear_flags) = if opts.as_ghost || opts.preview_only {
                (None, None, 0)
            } else {
                classify_car_wear_binding(
                    &wear_tex,
                    "",
                    &mesh_low,
                    "",
                    wheel_slot.is_some(),
                    is_window_mesh,
                    window_slot,
                    light_switch.is_some(),
                )
            };
            if !opts.as_ghost && !opts.preview_only {
                let (shader_class, hemi_ambient) = classify_retail_car_shader(
                    "",
                    is_interior_mesh,
                    is_window_mesh,
                    false,
                    "",
                );
                car_wear_flags |= (shader_class & 0x7) << CAR_SHADER_CLASS_SHIFT;
                if hemi_ambient {
                    car_wear_flags |= CAR_WEAR_FLAG_HEMI_AMBIENT;
                }
                if mesh_view_scope == CarViewScope::InteriorOnly
                    || shader_class == CAR_SHADER_CLASS_INT_GLASS
                {
                    car_wear_flags |= CAR_WEAR_FLAG_INTERIOR_NO_FOG;
                }
            }
            scene.draws.push(DrawSurface {
                layer: if opts.as_ghost || is_window_mesh {
                    RenderLayer::Transparent
                } else {
                    RenderLayer::Opaque
                },
                lod: LodClass::Always,
                bounds_center: pose.position,
                bounds_min: Vec3::splat(f32::INFINITY),
                bounds_max: Vec3::splat(f32::NEG_INFINITY),
                min_draw_dist: 0.0,
                max_draw_dist: 0.0,
                vertex_offset: vbase,
                first_index: ibase,
                index_count,
                tex0: 0,
                tex1: w_tex1,
                tex2: w_tex2,
                tex3: None,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: [1.0, 1.0, 1.0],
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: true,
                is_sky: false,
                emissive_boost,
                base_color: if opts.as_ghost {
                    [0.36, 0.86, 1.0, 0.34]
                } else {
                    [0.7, 0.7, 0.72, if is_window_mesh { 0.4 } else { 1.0 }]
                },
                shininess: 32.0,
                transform_slot,
                light_switch,
                detachable_panel,
                crew_role: embedded_crew_role,
                is_player_car: !opts.as_ghost,
                // Retail `0x1001e430`: only explicit `CarRim`/`CarTire` FaceBlocks enter `[car+0xf4]`
                // (pre-shadow); empty-FaceBlock fallback meshes never enter `[car+0xf4]`.
                is_car_wheel_shadow_receiver: false,
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: None,
                car_wear_flags,
                car_view_scope: mesh_view_scope,
                cockpit_part: if opts.as_ghost {
                    crate::scene::CockpitPartKind::None
                } else if is_steering_wheel {
                    crate::scene::CockpitPartKind::SteeringWheel
                } else if wiper_side.is_some() {
                    crate::scene::CockpitPartKind::Wiper
                } else if window_slot == Some(0) {
                    crate::scene::CockpitPartKind::Windscreen
                } else {
                    crate::scene::CockpitPartKind::None
                },
                default_hidden_in_cockpit,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role,
                car_plastic_opacity: false,
                ..DrawSurface::default()
            });
            continue;
        }

        for (fb_idx, fb) in mesh.face_blocks.iter().enumerate() {
            if fb.prim_count == 0 {
                continue;
            }
            let start = fb.start_index as usize;
            let count = (fb.prim_count as usize) * 3;
            if start + count > mesh.indices.len() {
                continue;
            }

            // Look up optional INI material override (e.g. `FaceBlock0_Material`)
            let ini_mat_name = car_ini
                .as_ref()
                .and_then(|ini| ini.section(&mesh.name))
                .and_then(|sec| sec.get_unquoted(&format!("FaceBlock{fb_idx}_Material")));
            // Retail `HedgeHog3D.dll!0x10036500` (`A5-O3-1`/`A5-O3-2`): preserves exact case for
            // `std::map<std::string, Factory*>` lookup over the 15 registered shaders, falling
            // back to `CHH_ShaderDiffuse` (`0x10036120`) on any unregistered/case-mismatched name.
            let ini_shader = car_ini
                .as_ref()
                .and_then(|ini| ini.section(&mesh.name))
                .and_then(|sec| sec.get_unquoted(&format!("FaceBlock{fb_idx}_Shader")))
                .map(str::trim)
                .unwrap_or("");

            if ini_mat_name.is_some_and(|m| m.eq_ignore_ascii_case("null"))
                || ini_shader.eq_ignore_ascii_case("invisible")
            {
                continue;
            }

            let mat_name_low = ini_mat_name
                .map(str::to_ascii_lowercase)
                .unwrap_or_else(|| fb.material_name.to_ascii_lowercase());
            let resolved = ini_mat_name
                .and_then(|n| mat_map.get(&n.to_ascii_lowercase()))
                .or_else(|| mat_map.get(&fb.material_name.to_ascii_lowercase()))
                .copied()
                .unwrap_or(ResolvedCarMaterial {
                    tex0: 0,
                    emissive_mask_tex: None,
                    ambient: [0.0, 0.0, 0.0],
                    diffuse: [0.75, 0.75, 0.78],
                    specular: [0.0, 0.0, 0.0],
                    shine_strength: 0.0,
                    opacity: 1.0,
                    transparent: false,
                    shininess: 24.0,
                    two_sided: false,
                    diffuse_amount: 1.0,
                    specular_enabled: false,
                });

            let is_diffuse_shader = !opts.as_ghost
                && (ini_shader == "Diffuse"
                    || (!ini_shader.is_empty() && !is_registered_retail_car_shader(ini_shader)));

            // `A5-O4-3` (`HedgeHog3D.dll!0x1007d050..0x1007e9b3`) + `A5-O3-2` (`0x10036500`):
            // when `<car>.ini` authors an explicit `FaceBlock*_Shader`, honor it strictly by exact
            // case-sensitive registry match (`CarGlass`/`CarIntGlass` -> glass; unregistered names
            // fall back to `CHH_ShaderDiffuse` -> NOT glass); fall back to mesh/material heuristics
            // only when `ini_shader` is empty.
            let is_glass = if is_diffuse_shader {
                false
            } else if !ini_shader.is_empty() {
                matches!(ini_shader, "CarGlass" | "CarIntGlass")
            } else {
                is_window_mesh || mat_name_low.contains("glass")
            };
            // `RR-12` & `A5-R4-1` (`HedgeHog3D.dll!0x1003f4b0..0x1003f55a`, `0x1007dc04..0x1007dc2e`):
            // - `CShaderCarPlastic::Load` uses `ZWrite=TRUE, AlphaTest>0, AlphaBlend=SRCALPHA/INVSRCALPHA, Cull=NONE`
            //   (`car_plastic_blend_pipeline`).
            // - All other non-diffuse transparent car materials (`CarGlass`, `CarTextureNoDirt`, `CarTire`,
            //   `CarTexture`, `CarLight`, `CarRim`, `Texture`, `CarColor`) use
            //   `ZWrite=FALSE, AlphaTest>0, AlphaBlend=SRCALPHA/INVSRCALPHA` -> `RenderLayer::Transparent`
            //   (NEVER opaque `RenderLayer::Cutout` hard-discard at `0.35`!).
            let is_car_transparent = !opts.as_ghost && !is_diffuse_shader && resolved.transparent;
            let is_car_plastic_opacity = is_car_transparent
                && !is_glass
                && ini_shader != "CarRim"
                && ini_shader != "CarTire"
                && (ini_shader == "CarPlastic"
                    || (ini_shader.is_empty() && mat_name_low.contains("plastic")));

            let layer = if is_diffuse_shader {
                // Retail `CHH_ShaderDiffuse` (`HedgeHog3D.dll!0x10036200` / `0x10036310`):
                // transparent iff `1 - Transparency < 1.0`, otherwise solid or two-sided cutout.
                if resolved.opacity < 0.995 {
                    RenderLayer::Transparent
                } else if resolved.two_sided {
                    RenderLayer::Cutout
                } else {
                    RenderLayer::Opaque
                }
            } else if is_glass || resolved.transparent {
                RenderLayer::Transparent
            } else if resolved.two_sided {
                // Retail `HedgeHog3D.dll!0x1003eca0`: `(Requirements & 1) != 0` sets `D3DCULL_NONE`
                // on all shader classes, not only `CHH_ShaderDiffuse` (`alpha_cutout` stays false
                // for opaque two-sided draws).
                RenderLayer::Cutout
            } else {
                RenderLayer::Opaque
            };

            // `RR-9`: apply per-car `<car>_shader_settings_*.ini` `(Ka, Kd, Kf, Fresnel, CookTorrance)`
            // when present; default `[1.0, 1.0, 1.0]` preserves existing balance while keeping
            // semantic material shininess tiers (`104.0` glass, `68.0` paint, `14.0` matte) intact.
            let (mat_lighting_scale, car_shader_params, car_cook_torrance_bm) = if opts.as_ghost {
                // `RR-14`: pass `GhostCarSettings.ini` `FadeDistance` in `specular_color[0]`.
                ([ghost_settings.fade_distance, 1.0, 1.0], [0.0, 1.0, 3.0, 0.55], [1.3, 35.0])
            } else if is_diffuse_shader {
                // Retail `HedgeHog3D.dll!0x1003f1e0` / `0x1003ec60` (`CHH_ShaderDiffuse`):
                // forward authored `Ambient` luminance into `Ka` and `Specular * ShineStrength`
                // into `ct_ks` (zeroed when `!specular_enabled`); `ct_m = 35.0 > 1.0` selects
                // `DrawSurface.shininess` (`Power = Shininess * 100`) in `shader.wgsl`.
                let amb_luma = (0.299 * resolved.ambient[0]
                    + 0.587 * resolved.ambient[1]
                    + 0.114 * resolved.ambient[2])
                    .clamp(0.0, 2.0);
                let ka = if amb_luma > 1e-4 { amb_luma } else { 1.0 };
                let spec_ks = if resolved.specular_enabled {
                    ((0.299 * resolved.specular[0]
                        + 0.587 * resolved.specular[1]
                        + 0.114 * resolved.specular[2])
                        * resolved.shine_strength)
                        .clamp(0.0, 4.0)
                } else {
                    0.0
                };
                ([ka, 1.0, 0.0], [0.0, 1.0, 3.0, spec_ks], [1.3, 35.0])
            } else if ini_shader == "Texture" {
                // Retail `CHH_ShaderTexture` (`HedgeHog3D.dll!0x10036500`, `A5-O3-1`): pure diffuse
                // textured shader (not a `CShaderCarBase` subclass — zero EnvCube & no shader_settings).
                ([1.0, 1.0, 0.0], [0.0, 1.0, 3.0, 0.0], [-1.0, -1.0])
            } else if let Some(ss) = shader_settings.as_ref() {
                let lookup_key = if !ini_shader.is_empty() {
                    ini_shader
                } else if is_glass {
                    if is_interior_mesh {
                        "carintglass"
                    } else {
                        "carglass"
                    }
                } else if mesh_low.starts_with("e_") {
                    "carpaint"
                } else {
                    ""
                };
                if let Some(p) = ss.lookup(lookup_key) {
                    // Exact `HedgeHog3D.dll!0x1007b55d..0x1007bc34` (`D4-1` & `D4-6`): preserve
                    // authored `0.0` values for `Ka`/`Kd`/`Kf`/`CookTorranceB`/`Ks`/`M` (e.g.
                    // `i20_wrc_21` `Ka = 20.0`, 1,865 `CookTorranceB = 0`, 378 `Kf = 0`).
                    let ka = if p.ka.is_finite() {
                        p.ka.clamp(0.0, 20.0)
                    } else {
                        1.0
                    };
                    let kd = if p.kd.is_finite() {
                        p.kd.clamp(0.0, 20.0)
                    } else {
                        1.0
                    };
                    let ct_b = if p.cook_torrance_b.is_finite() {
                        p.cook_torrance_b.clamp(0.0, 16.0)
                    } else {
                        1.3
                    };
                    let ct_m = if p.cook_torrance_m.is_finite() && p.cook_torrance_m >= 0.0 {
                        p.cook_torrance_m.clamp(0.0, 128.0)
                    } else {
                        35.0
                    };
                    // Retail `CShaderCarBase` (`HedgeHog3D.dll!0x1007bc34`): upload `Kf` verbatim
                    // into `c79.y` without pre-multiplying by `FresnelMax` (`FresnelMax` is applied
                    // strictly as the upper clamp bound in `shader.wgsl`).
                    let fresnel_scale = if p.kf.is_finite() && p.kf > 0.0 {
                        p.kf.clamp(0.0, 4.0)
                    } else {
                        0.0
                    };
                    let fmin = if p.fresnel_min.is_finite() {
                        p.fresnel_min.clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let fmax = if p.fresnel_max.is_finite() {
                        p.fresnel_max.clamp(fmin, 2.0)
                    } else {
                        1.0
                    };
                    // Exact `HedgeHog3D.dll!0x1007b5db..0x1007b608` (`A5-O2-1`): accepts `FresnelPower >= 0.0`
                    // verbatim (12 shipped cars author `0.0`, 6 Group B cars author `0.36`); default `3.0`.
                    let fpow = resolve_car_fresnel_power(p.fresnel_power);
                    let ct_ks = if p.cook_torrance_ks.is_finite() {
                        p.cook_torrance_ks.clamp(0.0, 4.0)
                    } else {
                        0.55
                    };
                    ([ka, kd, fresnel_scale], [fmin, fmax, fpow, ct_ks], [ct_b, ct_m])
                } else {
                    ([1.0, 1.0, 1.0], [0.0, 1.0, 3.0, 0.55], [-1.0, -1.0])
                }
            } else {
                ([1.0, 1.0, 1.0], [0.0, 1.0, 3.0, 0.55], [-1.0, -1.0])
            };

            let alpha = if resolved.tex0 == 0 && (is_window_mesh || is_glass) {
                resolved.opacity.min(0.42)
            } else {
                1.0
            };

            let ibase = scene.indices.len() as u32;
            push_indices(
                &mut scene.indices,
                &mesh.indices[start..start + count],
                flip_winding,
            );
            let index_count = count as u32;
            let draw_vbase = vbase;

            let (w_tex1, w_tex2, mut car_wear_flags) = if opts.as_ghost || opts.preview_only {
                (None, None, 0)
            } else {
                classify_car_wear_binding(
                    &wear_tex,
                    ini_shader,
                    &mesh_low,
                    &mat_name_low,
                    wheel_slot.is_some(),
                    is_glass,
                    window_slot,
                    light_switch.is_some(),
                )
            };
            let (draw_tex3, draw_emissive_boost) = if !opts.as_ghost
                && let Some(em_idx) = resolved.emissive_mask_tex
            {
                car_wear_flags |= CAR_WEAR_FLAG_EMISSIVE_MASK;
                // Suppress heuristic negative cluster glow when authoritative RBRHUD `emissive_mask`
                // controls exact illuminated gauge pixels (`CarTextureNoDirtEmMask.pso`).
                (Some(em_idx), if emissive_boost < 0.0 { 0.0 } else { emissive_boost })
            } else {
                (None, emissive_boost)
            };
            if !opts.as_ghost && !opts.preview_only {
                let (shader_class, hemi_ambient) = if is_diffuse_shader {
                    // Retail `CHH_ShaderDiffuse` (`0x1003f1e0` + `0x1003ec60`): fixed-function
                    // Diffuse + optional Specular, zero EnvCube.
                    let cls = if resolved.specular_enabled {
                        CAR_SHADER_CLASS_PLASTIC
                    } else {
                        CAR_SHADER_CLASS_TEXTURE
                    };
                    (cls, false)
                } else {
                    classify_retail_car_shader(
                        ini_shader,
                        is_interior_mesh,
                        is_glass,
                        false,
                        &mat_name_low,
                    )
                };
                car_wear_flags |= (shader_class & 0x7) << CAR_SHADER_CLASS_SHIFT;
                if hemi_ambient {
                    car_wear_flags |= CAR_WEAR_FLAG_HEMI_AMBIENT;
                }
                if mesh_view_scope == CarViewScope::InteriorOnly
                    || shader_class == CAR_SHADER_CLASS_INT_GLASS
                {
                    car_wear_flags |= CAR_WEAR_FLAG_INTERIOR_NO_FOG;
                }
            }
            let is_int_glass_shader =
                ((car_wear_flags >> CAR_SHADER_CLASS_SHIFT) & 0x7) == CAR_SHADER_CLASS_INT_GLASS;
            scene.draws.push(DrawSurface {
                layer: if opts.as_ghost {
                    RenderLayer::Transparent
                } else {
                    layer
                },
                lod: LodClass::Always,
                bounds_center: pose.position,
                bounds_min: Vec3::splat(f32::INFINITY),
                bounds_max: Vec3::splat(f32::NEG_INFINITY),
                min_draw_dist: 0.0,
                max_draw_dist: 0.0,
                vertex_offset: draw_vbase,
                first_index: ibase,
                index_count,
                tex0: if opts.as_ghost || is_diffuse_shader {
                    0
                } else {
                    resolved.tex0
                },
                tex1: w_tex1,
                tex2: w_tex2,
                tex3: draw_tex3,
                has_second_tex: false,
                vert_lerp_blend: false,
                btb_shader_mode: BtbShaderMode::Standard,
                specular_color: mat_lighting_scale,
                // `A5-R4-1`: on `RenderLayer::Transparent`, setting `alpha_cutout = true` with
                // `alpha_ref = 0.004` (`AlphaTest > 0`) for non-glass transparent car draws preserves
                // `CarPaint`/`CarPaintInt` texture alpha in `shader.wgsl:958, 970` (`draw.flags.y >= 0.5`)
                // and keeps `car_plastic_blend_pipeline` (`car_plastic_opacity`, `fs_main_cutout`)
                // discarding `alpha < 0.004`.
                alpha_cutout: if opts.as_ghost || is_diffuse_shader {
                    false
                } else {
                    is_car_transparent && !is_glass
                },
                alpha_ref: if is_car_transparent && !is_glass {
                    0.004
                } else {
                    0.35
                },
                lit: true,
                is_sky: false,
                emissive_boost: draw_emissive_boost,
                base_color: if opts.as_ghost {
                    [
                        ghost_settings.ambient[0],
                        ghost_settings.ambient[1],
                        ghost_settings.ambient[2],
                        ghost_settings.max_opacity,
                    ]
                } else if is_diffuse_shader {
                    // Retail `0x1003f1e0` untextured `CHH_ShaderDiffuse`: `(Diffuse.rgb, 1 - Transparency)`.
                    [
                        resolved.diffuse[0],
                        resolved.diffuse[1],
                        resolved.diffuse[2],
                        resolved.opacity,
                    ]
                } else if resolved.tex0 != 0 {
                    // Retail `0x1003f300` textured `Diffuse.rgb = mat.Diffuse * (1 - Amount) + Amount`
                    // (equals `[1, 1, 1]` verbatim at default `Amount = 1.0`).
                    let amt = resolved.diffuse_amount.clamp(0.0, 1.0);
                    let inv = 1.0 - amt;
                    [
                        resolved.diffuse[0] * inv + amt,
                        resolved.diffuse[1] * inv + amt,
                        resolved.diffuse[2] * inv + amt,
                        alpha,
                    ]
                } else {
                    [
                        resolved.diffuse[0],
                        resolved.diffuse[1],
                        resolved.diffuse[2],
                        alpha,
                    ]
                },
                shininess: if is_diffuse_shader {
                    if resolved.specular_enabled {
                        resolved.shininess.clamp(0.0, 128.0)
                    } else {
                        0.0
                    }
                } else if is_glass && !is_int_glass_shader {
                    104.0
                } else if is_int_glass_shader {
                    14.0
                } else if mat_name_low.contains("chrome")
                    || mat_name_low.contains("reflect")
                    || mesh_low.contains("light")
                {
                    92.0
                } else if wheel_slot.is_some()
                    || mesh_low.contains("seat")
                    || mesh_low.contains("tyre")
                    || mesh_low.contains("tire")
                    || mat_name_low.contains("rubber")
                    || mat_name_low.contains("dash")
                {
                    14.0
                } else if matches!(ini_shader, "CarPaint" | "CarPaintInt") {
                    // Retail `HedgeHog3D.dll!0x1007d6ab`: `CShaderCarPaintInternal` (`CarPaintInt`)
                    // and `CarPaint` on cockpit-visible painted panels (`i_bonnet`, `i_body_ext`,
                    // `i_mirror_l/r`, `i_door_l/r`) keep glossy clearcoat + env cubemap reflections.
                    68.0
                } else if mesh_low.starts_with("i_")
                    || mesh_low.contains("interior")
                    || mesh_low.contains("cockpit")
                {
                    14.0
                } else if mesh_low.starts_with("e_")
                    || mesh_low.contains("body")
                    || mesh_low.contains("bonnet")
                    || mesh_low.contains("hood")
                    || mesh_low.contains("bumper")
                    || mesh_low.contains("door")
                    || mesh_low.contains("wing")
                {
                    68.0
                } else {
                    resolved.shininess.clamp(12.0, 56.0)
                },
                transform_slot,
                light_switch,
                detachable_panel,
                crew_role: embedded_crew_role,
                is_player_car: !opts.as_ghost,
                // Retail `HedgeHog3D.dll!0x1001e090` + `0x1001e430` (`0x1001e564..0x1001e648`):
                // strictly explicit `CarRim`/`CarTire` shaders on exterior buckets `{1, 2, 3, 8}`
                // (`e_*`, `pc*`, `ghost_*`, `*_wheel_*`, `*mudflap*`, excluding `i_*`, `d_*`, `k_*`,
                // `*sparewheel*`, `pc_e_premove`) enter `[car+0xf4]` (pre-shadow at `0x1006ae01`),
                // bypassing `IsTransparent` (`0x1001e5b8`). Empty/missing shaders fall through to
                // `[car+0xb4]`/`[+0xc4]` (post-shadow).
                is_car_wheel_shadow_receiver: !opts.as_ghost
                    && matches!(retail_hh_car_mesh_bucket(&mesh.name), 1 | 2 | 3 | 8)
                    && matches!(ini_shader, "CarRim" | "CarTire"),
                start_clock_lamp: None,
                animated_char_idx: None,
                source_prop_id: None,
                car_wear_flags,
                car_view_scope: mesh_view_scope,
                cockpit_part: if opts.as_ghost {
                    crate::scene::CockpitPartKind::None
                } else if is_steering_wheel {
                    crate::scene::CockpitPartKind::SteeringWheel
                } else if wiper_side.is_some() {
                    crate::scene::CockpitPartKind::Wiper
                } else if window_slot == Some(0) {
                    crate::scene::CockpitPartKind::Windscreen
                } else {
                    crate::scene::CockpitPartKind::None
                },
                default_hidden_in_cockpit,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role,
                car_plastic_opacity: is_car_plastic_opacity,
                cull_backface: !opts.as_ghost
                    && !resolved.two_sided
                    && layer == RenderLayer::Transparent
                    && (mesh_low.starts_with("e_")
                        || mesh_low.starts_with("pc_")
                        || mesh_low.starts_with("i_")),
                car_shader_params,
                car_cook_torrance_bm,
                ..DrawSurface::default()
            });
        }
    }

    if !opts.as_ghost {
        // Extract LocoMotion car dummy anchors (`D_driver_use`, `D_codriver_use`, `D_hand L/R`,
        // `D_hand R_gear`, `D_hand R_handbrake` — `LocoMotion.dll!0x1001d630`).
        let mut anchors = CarCrewAnchors::default();
        let resolve_shifted = |name: &str| -> Option<Mat4> {
            car_scene
                .find_node_world_matrix(name)
                .map(|m| local_shift * Mat4::from_cols_array_2d(&m))
        };
        anchors.driver_node = resolve_shifted("D_driver_use");
        anchors.codriver_node = resolve_shifted("D_codriver_use");
        anchors.hand_l_pos = resolve_shifted("D_hand L").map(|m| m.w_axis.truncate());
        anchors.hand_r_pos = resolve_shifted("D_hand R").map(|m| m.w_axis.truncate());
        anchors.hand_r_gear_pos = resolve_shifted("D_hand R_gear")
            .or_else(|| resolve_shifted("Point_gearbox"))
            .map(|m| m.w_axis.truncate());
        anchors.hand_r_handbrake_pos =
            resolve_shifted("D_hand R_handbrake").map(|m| m.w_axis.truncate());
        scene.car_crew_anchors = anchors;

        // Retail `LocoMotion.dll!0x1001c340` -> `RBR!0x005f8590`: project per-car 3D wiper dummy
        // pivots onto the `k_windscreen` `(p_br, p_bl, p_tr)` quad basis into normalized 2D UV.
        if let Some((p_br, p_bl, p_tr)) = windscreen_basis {
            let left_3d = car_scene
                .find_node_world_matrix("e_wiper_l")
                .or_else(|| car_scene.find_node_world_matrix("i_wiper_l"))
                .map(|m| Mat4::from_cols_array_2d(&m).w_axis.truncate());
            let right_3d = car_scene
                .find_node_world_matrix("e_wiper_r")
                .or_else(|| car_scene.find_node_world_matrix("i_wiper_r"))
                .map(|m| Mat4::from_cols_array_2d(&m).w_axis.truncate());
            if let (Some(l3), Some(r3)) = (left_3d, right_3d) {
                scene.windscreen_wiper_pivots =
                    project_wiper_pivots_onto_windscreen(p_br, p_bl, p_tr, l3, r3);
            }
        }

        // Engine bay anchor (`[Point_engine]`) for radiator steam / engine fire (`RBR!0x005dca90`).
        scene.car_engine_point = parsed_car_ini
            .as_ref()
            .and_then(|ci| ci.engine_point)
            .or_else(|| car_scene.find_point_helper_pos("Point_engine"))
            .map(|p| local_shift.transform_point3(Vec3::from(p)))
            .or_else(|| resolve_shifted("Point_engine").map(|m| m.w_axis.truncate()));

        // Dynamic roof whip antenna 4-node chains (`HedgeHog3D.dll!0x10018b00`):
        // strictly read from `<car>.ini` `[Point_antenna_%02d]` (never falling back to unused
        // `.sgc` donor-chassis helpers, which float above roofs or duplicate static meshes on
        // 20 shipped RSF cars), filtering degenerate zero-length mod chains (`500_Abarth_R3T`,
        // `Citroen_C3_WRC17`).
        let antenna_chains: Vec<[Vec3; 4]> = parsed_car_ini
            .as_ref()
            .map(|ci| {
                ci.antenna_chains
                    .iter()
                    .map(|chain| chain.map(|p| local_shift.transform_point3(Vec3::from(p))))
                    .filter(|chain| (chain[3] - chain[0]).length_squared() >= 1e-6)
                    .collect()
            })
            .unwrap_or_default();
        scene.car_antenna_chains = antenna_chains;

        // Attach authentic animated interior driver (`SGS/richard.sgs`) & co-driver (`SGS/robert.sgs`)
        // matching `RBR!0x00466710` (`scripts/richard.lua`, `scripts/robert.lua`), unless the car
        // already includes active embedded static crew meshes (e.g. `fiesta_rally2_23` `e_drivers`).
        if !has_embedded_crew && !opts.preview_only {
            crate::live_world::load_interior_crew_into_scene_with_cache(
                game_root,
                opts.dynamic_car,
                if opts.dynamic_car {
                    Mat4::IDENTITY
                } else {
                    car_to_world_static * local_shift.inverse()
                },
                scene,
                cache,
            );
        }
    }

    if opts.as_ghost {
        scene.ghost_wheels_centered = true;
        for wi in 0..4 {
            if let Some(hub) = rest_wheel_hubs[wi] {
                scene.ghost_wheel_pivots[wi] = hub;
            } else if wheel_mins[wi].x.is_finite() && wheel_maxs[wi].x.is_finite() {
                scene.ghost_wheel_pivots[wi] = (wheel_mins[wi] + wheel_maxs[wi]) * 0.5;
            }
        }
    } else if opts.dynamic_car {
        scene.car_wheels_centered = true;
        for wi in 0..4 {
            if let Some(hub) = rest_wheel_hubs[wi] {
                scene.car_wheel_pivots[wi] = hub;
            } else if wheel_mins[wi].x.is_finite() && wheel_maxs[wi].x.is_finite() {
                scene.car_wheel_pivots[wi] = (wheel_mins[wi] + wheel_maxs[wi]) * 0.5;
            }
            if brakedisc_mins[wi].x.is_finite() && brakedisc_maxs[wi].x.is_finite() {
                scene.car_brakedisc_pivots[wi] = (brakedisc_mins[wi] + brakedisc_maxs[wi]) * 0.5;
            } else {
                scene.car_brakedisc_pivots[wi] = scene.car_wheel_pivots[wi];
            }
            const CORNER_TAGS: [&str; 4] = ["lf", "rf", "lb", "rb"];
            let grunk_name = format!("e_wheelgrunk_{}", CORNER_TAGS[wi]);
            scene.car_grunk_pivots[wi] = car_scene
                .find_node_world_matrix(&grunk_name)
                .map(|m| (local_shift * Mat4::from_cols_array_2d(&m)).col(3).truncate())
                .filter(|p| p.is_finite())
                .unwrap_or(scene.car_brakedisc_pivots[wi]);
        }
        // Extract articulated 2-point aim suspension linkages (`locomotion_dll:0x1001b880`, `0x1001ba50`).
        scene.car_articulated_links.clear();
        const CORNER_TAGS: [&str; 4] = ["lf", "rf", "lb", "rb"];
        const PART_NAMES: [&str; 4] = ["hang", "prop", "stag", "susp"];
        for (ci, ctag) in CORNER_TAGS.iter().enumerate() {
            for (pi, ptag) in PART_NAMES.iter().enumerate() {
                let link_name = format!("e_wheel{ptag}_{ctag}");
                let point_name = format!("Point_e_wheel{ptag}_{ctag}");
                if let (Some(lm), Some(pm)) = (
                    car_scene.find_node_world_matrix(&link_name),
                    car_scene.find_node_world_matrix(&point_name),
                ) {
                    let link_pos = (local_shift * Mat4::from_cols_array_2d(&lm)).col(3).truncate();
                    let target_pos = (local_shift * Mat4::from_cols_array_2d(&pm)).col(3).truncate();
                    if link_pos.is_finite() && target_pos.is_finite() {
                        scene.car_articulated_links.push(ArticulatedWheelLink {
                            corner: ci as u8,
                            part: pi as u8,
                            link_rest_pos: link_pos,
                            target_rest_pos: target_pos,
                            link_is_on_grunk: pi < 3,
                        });
                    }
                }
            }
        }
        for pi in 0..7 {
            if panel_mins[pi].x.is_finite() && panel_maxs[pi].x.is_finite() {
                let min = panel_mins[pi];
                let max = panel_maxs[pi];
                let cen = (min + max) * 0.5;
                scene.car_panel_pivots[pi] = cen;
                // Hinged panels (`Bonnet`, `DoorLeft`, `DoorRight`, `Exhaust`) pivot around their
                // authored `.sgc` `NodeTM` hinge origin (or AABB hinge edge when `NodeTM == 0`,
                // e.g. `124_Abarth_RGT`) in car-local `+X=left, +Y=up, -Z=forward` coordinates.
                let fallback_hinge = match rbr_formats::sgc::SgcDetachablePanelKind::ALL[pi] {
                    rbr_formats::sgc::SgcDetachablePanelKind::Bonnet => Vec3::new(cen.x, max.y, max.z),
                    rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft => {
                        Vec3::new(max.x, cen.y, min.z)
                    }
                    rbr_formats::sgc::SgcDetachablePanelKind::DoorRight => {
                        Vec3::new(min.x, cen.y, min.z)
                    }
                    rbr_formats::sgc::SgcDetachablePanelKind::Exhaust => {
                        Vec3::new(cen.x, cen.y, min.z)
                    }
                    rbr_formats::sgc::SgcDetachablePanelKind::FrontBumper
                    | rbr_formats::sgc::SgcDetachablePanelKind::RearBumper
                    | rbr_formats::sgc::SgcDetachablePanelKind::RearWing => cen,
                };
                let is_hinged = matches!(
                    rbr_formats::sgc::SgcDetachablePanelKind::ALL[pi],
                    rbr_formats::sgc::SgcDetachablePanelKind::Bonnet
                        | rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft
                        | rbr_formats::sgc::SgcDetachablePanelKind::DoorRight
                        | rbr_formats::sgc::SgcDetachablePanelKind::Exhaust
                );
                let hinge = if is_hinged
                    && let Some(orig) = panel_node_origins[pi]
                    && orig.clamp(min, max).distance(orig) <= 0.50
                    && (!matches!(
                        rbr_formats::sgc::SgcDetachablePanelKind::ALL[pi],
                        rbr_formats::sgc::SgcDetachablePanelKind::Exhaust
                    ) || orig.z <= cen.z)
                {
                    orig
                } else {
                    fallback_hinge
                };
                scene.car_panel_hinge_pivots[pi] = hinge;
                if matches!(
                    rbr_formats::sgc::SgcDetachablePanelKind::ALL[pi],
                    rbr_formats::sgc::SgcDetachablePanelKind::Bonnet
                ) {
                    scene.car_bonnet_hinge_sign = if hinge.z >= cen.z { 1.0 } else { -1.0 };
                }
            }
        }
    }

    Ok(())
}

/// Classifies an `.sgc` exterior spinning wheel mesh name into `[LF=0, RF=1, LB=2, RB=3]`.
///
/// Requires the `"e_wheel_"` prefix (with underscore) so stationary knuckle/arch meshes like
/// `e_wheelgrunk_lf` are excluded from the wheel pivot and spin transform.
fn classify_wheel_slot(name: &str) -> Option<usize> {
    let low = name.to_ascii_lowercase();
    if !low.starts_with("e_wheel_") {
        return None;
    }
    if low.ends_with("_lf") {
        Some(0)
    } else if low.ends_with("_rf") {
        Some(1)
    } else if low.ends_with("_lb") || low.ends_with("_lr") {
        Some(2)
    } else if low.ends_with("_rb") || low.ends_with("_rr") {
        Some(3)
    } else {
        None
    }
}

/// Classifies an `.sgc` exterior wheel knuckle/upright mesh (`e_wheelgrunk_*`) into
/// `[LF=0, RF=1, LB=2, RB=3]` (`locomotion_dll:0x1001d370`, `110/110` `.sgc`).
fn classify_grunk_slot(low: &str) -> Option<usize> {
    if !low.starts_with("e_wheelgrunk") {
        return None;
    }
    if low.ends_with("_lf") || low.contains("_lf_") {
        Some(0)
    } else if low.ends_with("_rf") || low.contains("_rf_") {
        Some(1)
    } else if low.ends_with("_lb") || low.ends_with("_lr") || low.contains("_lb_") {
        Some(2)
    } else if low.ends_with("_rb") || low.ends_with("_rr") || low.contains("_rb_") {
        Some(3)
    } else {
        None
    }
}

/// Classifies an `.sgc` articulated suspension linkage mesh (`e_wheel{hang,prop,stag,susp}_*`)
/// into `(corner 0..4, part 0..4)` (`locomotion_dll:0x1001b880`, `110/110` `.sgc`).
fn classify_susp_link_slot(low: &str) -> Option<(usize, u8)> {
    let part = if low.starts_with("e_wheelhang") {
        0
    } else if low.starts_with("e_wheelprop") {
        1
    } else if low.starts_with("e_wheelstag") {
        2
    } else if low.starts_with("e_wheelsusp") {
        3
    } else {
        return None;
    };
    let corner = if low.ends_with("_lf") || low.contains("_lf_") {
        0
    } else if low.ends_with("_rf") || low.contains("_rf_") {
        1
    } else if low.ends_with("_lb") || low.ends_with("_lr") || low.contains("_lb_") {
        2
    } else if low.ends_with("_rb") || low.ends_with("_rr") || low.contains("_rb_") {
        3
    } else {
        return None;
    };
    Some((corner, part))
}

/// Classifies an `.sgc` exterior brake-disc/upright mesh (`e_brakedisc_*`) into `[LF=0, RF=1, LB=2, RB=3]`
/// (`RR-2`: 108/108 cars contain `e_brakedisc_*` meshes that must follow corner jounce + steer).
fn classify_brakedisc_slot(low: &str) -> Option<usize> {
    if !low.starts_with("e_brakedisc") {
        return None;
    }
    if low.ends_with("_lf") || low.contains("_lf_") {
        Some(0)
    } else if low.ends_with("_rf") || low.contains("_rf_") {
        Some(1)
    } else if low.ends_with("_lb") || low.ends_with("_lr") || low.contains("_lb_") {
        Some(2)
    } else if low.ends_with("_rb") || low.ends_with("_rr") || low.contains("_rb_") {
        Some(3)
    } else {
        None
    }
}

/// Classifies lamp glass covers (`lightglass_*`), night lightpods (`extralight`, `RR-12`), and
/// hot/cold brake rotor meshes (`e_brakedisc_{lf,rf,lb,rb}[_lit]`).
fn classify_car_lamp_role(
    low: &str,
    car_ini: Option<&IniDoc>,
    mesh_vert_count: usize,
    lit_brakedisc_verts: &[usize; 4],
) -> Option<CarLampRole> {
    if low.contains("extralight") {
        return Some(CarLampRole::ExtraLightPod);
    }
    if low.contains("brakedisc")
        && let Some(corner) = classify_brakedisc_slot(low)
    {
        let corner_u8 = corner as u8;
        if low.ends_with("_lit") {
            return Some(CarLampRole::BrakeDiscLit(corner_u8));
        }
        // Hide the cold rotor while glowing (`>= 573.15 K`) when `<car>.ini` binds it to
        // `SwitchBox=brake_*` OR when a sibling `_lit` rotor has matching geometry (eliminating
        // coplanar Z-fighting across 91 shipped `SwitchBox=brakedisc_*` pairs while keeping
        // caliper+rotor cold meshes like `Lotus_Exige` visible).
        let sw_is_brake = car_ini
            .and_then(|ini| ini.section(low))
            .and_then(|sec| sec.get_unquoted("SwitchBox"))
            .is_some_and(|sb| {
                let s = sb.trim().to_ascii_lowercase();
                s.starts_with("brake_") && !s.starts_with("brakedisc_")
            });
        let lit_verts = lit_brakedisc_verts[corner];
        let coplanar_lit_sibling = lit_verts > 0 && mesh_vert_count <= lit_verts.saturating_mul(5) / 4;
        if sw_is_brake || coplanar_lit_sibling {
            return Some(CarLampRole::BrakeDiscCold(corner_u8));
        }
    }
    if low.contains("lightglass") {
        if low.ends_with("_lf") || low.contains("_lf_") {
            return Some(CarLampRole::LightGlassFrontLeft);
        }
        if low.ends_with("_rf") || low.contains("_rf_") {
            return Some(CarLampRole::LightGlassFrontRight);
        }
        if low.ends_with("_lb") || low.ends_with("_lr") || low.contains("_lb_") {
            return Some(CarLampRole::LightGlassRearLeft);
        }
        if low.ends_with("_rb") || low.ends_with("_rr") || low.contains("_rb_") {
            return Some(CarLampRole::LightGlassRearRight);
        }
    }
    None
}

/// Resolves canonical 4-corner wheel rest hub positions `[LF, RF, LB, RB]` in `local_shift` car space
/// (`RR-2`). Rejects stacked wheelsets (e.g. `DS3_WRC`, `POLO_R_WRC_2016`, `fiesta_rally2_23`,
/// `i20_WRC_20`) and shifted centroids (`208_T16_R5_evo`), falling back cleanly to another valid
/// wheelset, `Point_e_wheel_{lf,rf,lb,rb}` nodes, or `e_brakedisc_{lf,rf,lb,rb}` centroids.
fn resolve_car_rest_wheel_hubs(
    car_scene: &SgcScene,
    mesh_worlds: &[[[f32; 4]; 4]],
    primary_tyre: TyreKind,
    local_shift: Mat4,
) -> [Option<Vec3>; 4] {
    let hubs_separated = |h: &[Option<Vec3>; 4]| -> bool {
        let [Some(lf), Some(rf), Some(lb), Some(rb)] = *h else {
            return false;
        };
        let pts = [lf, rf, lb, rb];
        for i in 0..4 {
            if !pts[i].is_finite() {
                return false;
            }
            for j in (i + 1)..4 {
                if pts[i].distance(pts[j]) <= 0.30 {
                    return false;
                }
            }
        }
        true
    };
    let hubs_valid = |h: &[Option<Vec3>; 4]| -> bool {
        if !hubs_separated(h) {
            return false;
        }
        let [Some(lf), Some(rf), Some(lb), Some(rb)] = *h else {
            return false;
        };
        // In RBR `.sgc` car space: `+X` left, `-X` right, `-Z` front, `+Z` rear.
        lf.x > 0.25 && lb.x > 0.25 && rf.x < -0.25 && rb.x < -0.25
    };

    let mut point_hubs = [None; 4];
    for (i, name) in [
        "Point_e_wheel_lf",
        "Point_e_wheel_rf",
        "Point_e_wheel_lb",
        "Point_e_wheel_rb",
    ]
    .iter()
    .enumerate()
    {
        if let Some(m) = car_scene.find_node_world_matrix(name) {
            let p = (local_shift * Mat4::from_cols_array_2d(&m)).w_axis.truncate();
            if p.is_finite() {
                point_hubs[i] = Some(p);
            }
        }
    }

    let class_centroids = |kind: TyreKind| -> [Option<Vec3>; 4] {
        let tag = match kind {
            TyreKind::Tarmac => "tarmac",
            TyreKind::Gravel => "gravel",
            TyreKind::Snow => "snow",
        };
        let mut mins = [Vec3::splat(f32::INFINITY); 4];
        let mut maxs = [Vec3::splat(f32::NEG_INFINITY); 4];
        for (mesh, world_arr) in car_scene.meshes.iter().zip(mesh_worlds) {
            let low = mesh.name.to_ascii_lowercase();
            let Some(wi) = classify_wheel_slot(&low) else {
                continue;
            };
            if !low.contains(tag) {
                continue;
            }
            let m = local_shift * Mat4::from_cols_array_2d(world_arr);
            for p in &mesh.positions {
                let lp = m.transform_point3(Vec3::from(*p));
                if lp.is_finite() {
                    mins[wi] = mins[wi].min(lp);
                    maxs[wi] = maxs[wi].max(lp);
                }
            }
        }
        std::array::from_fn(|i| {
            (mins[i].x.is_finite() && maxs[i].x.is_finite()).then(|| 0.5 * (mins[i] + maxs[i]))
        })
    };

    let order = match primary_tyre {
        TyreKind::Tarmac => [TyreKind::Tarmac, TyreKind::Gravel, TyreKind::Snow],
        TyreKind::Gravel => [TyreKind::Gravel, TyreKind::Tarmac, TyreKind::Snow],
        TyreKind::Snow => [TyreKind::Snow, TyreKind::Gravel, TyreKind::Tarmac],
    };
    for k in order {
        let c = class_centroids(k);
        if hubs_separated(&c) {
            // Re-match by nearest `Point_e_wheel_*` BEFORE checking `+X` left / `-X` right (`RR2-4`)
            // so cars like `i20_WRC_20` whose gravel `lb` and `rf` sit at swapped corners keep
            // their outer `±0.84 m` wheel track instead of falling back to inner brake pins (`±0.616 m`).
            if hubs_valid(&point_hubs) {
                let pts = [c[0].unwrap(), c[1].unwrap(), c[2].unwrap(), c[3].unwrap()];
                let remapped: [Option<Vec3>; 4] = std::array::from_fn(|wi| {
                    let target = point_hubs[wi].unwrap();
                    pts.iter()
                        .copied()
                        .min_by(|a, b| a.distance_squared(target).total_cmp(&b.distance_squared(target)))
                });
                if hubs_valid(&remapped) {
                    return remapped;
                }
            }
            if hubs_valid(&c) {
                return c;
            }
        }
    }

    if hubs_valid(&point_hubs) {
        return point_hubs;
    }

    // Final fallback: `e_brakedisc_{lf,rf,lb,rb}` centroids.
    let mut bd_mins = [Vec3::splat(f32::INFINITY); 4];
    let mut bd_maxs = [Vec3::splat(f32::NEG_INFINITY); 4];
    for (mesh, world_arr) in car_scene.meshes.iter().zip(mesh_worlds) {
        let low = mesh.name.to_ascii_lowercase();
        let Some(wi) = classify_brakedisc_slot(&low) else {
            continue;
        };
        let m = local_shift * Mat4::from_cols_array_2d(world_arr);
        for p in &mesh.positions {
            let lp = m.transform_point3(Vec3::from(*p));
            if lp.is_finite() {
                bd_mins[wi] = bd_mins[wi].min(lp);
                bd_maxs[wi] = bd_maxs[wi].max(lp);
            }
        }
    }
    let bd_hubs: [Option<Vec3>; 4] = std::array::from_fn(|i| {
        (bd_mins[i].x.is_finite() && bd_maxs[i].x.is_finite()).then(|| 0.5 * (bd_mins[i] + bd_maxs[i]))
    });
    if hubs_valid(&bd_hubs) {
        return bd_hubs;
    }
    point_hubs
}

fn push_indices(dst: &mut Vec<u32>, src: &[u16], flip_winding: bool) {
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

/// Resolves a car mesh's `SwitchBox` visibility rule `(CarLightKind, predicate_on)` from
/// `<car>.ini` (`HedgeHog3D.dll!0x10068e30`) with safe fallback for `*_lit` lamp meshes.
fn resolve_mesh_light_switch(
    mesh_low: &str,
    car_ini: Option<&CarIniData>,
) -> Option<(CarLightKind, bool)> {
    // Exclude hot brake discs (`e_brakedisc_*`) so pedal brake lights only toggle rear tail/brake lamps.
    if mesh_low.contains("brakedisc") || mesh_low.contains("extralight") {
        return None;
    }
    if mesh_low == "i_display_lit" || mesh_low == "i_light_int_on" {
        return Some((CarLightKind::Headlight, true));
    }
    if let Some(ini) = car_ini
        && let Some(rule) = ini.light_switches.get(mesh_low)
    {
        return Some((rule.kind, rule.predicate_on));
    }
    if mesh_low.ends_with("_lit") {
        if mesh_low.contains("brake") {
            return Some((CarLightKind::Brake, true));
        }
        if mesh_low.contains("reverse") {
            return Some((CarLightKind::Reverse, true));
        }
        if mesh_low.contains("_lb") || mesh_low.contains("_rb") {
            return Some((CarLightKind::Taillight, true));
        }
        if mesh_low.contains("light") {
            return Some((CarLightKind::Headlight, true));
        }
    }
    None
}

#[derive(Debug, Clone, Copy)]
struct CarPartPresence {
    ext_steering_wheel: bool,
    ext_wiper_l: bool,
    ext_wiper_r: bool,
    ext_interior_mirror: bool,
}

/// Identifies dedicated interior gauge-cluster / LCD submeshes that should receive subtle
/// dusk/night & headlight-responsive cockpit backlighting (`shader.wgsl` negative `spec_color.w`).
fn is_cockpit_cluster_mesh(mesh_low: &str) -> bool {
    let trimmed = mesh_low.trim();
    matches!(
        trimmed,
        "i_dials"
            | "i_budíky"
            | "i_lcd"
            | "i_body_lcd"
            | "i_hud"
            | "i_body_kijelzo"
            | "i_bodymuszerfal"
            | "i_int_0_dash"
            | "i_tach"
            | "i_diales"
            | "i_displej"
            | "i_pøístroje"
            | "i_ecran_rally3"
            | "i_dashboard"
    ) || trimmed.contains("kijelzo")
        || trimmed.contains("muszerfal")
        || trimmed.contains("budík")
        || trimmed.contains("dials")
        || trimmed.contains("displej")
}

/// Exact retail `HedgeHog3D.dll!0x1001e090` (`hh_classify_car_mesh_bucket`) classifier:
/// `_stricmp` for exact literals (`"pc_e_premove"`, `"k_windscreen"`), case-sensitive `strstr`
/// for substrings (`"sparewheel"`, `"mudflap"`, `"_wheel_"`), and `_strnicmp` for prefixes
/// (`"e_"`, `"pc"`, `"i_"`, `"d_"`, `"ghost_"`, `"k_"`).
fn retail_hh_car_mesh_bucket(name: &str) -> u8 {
    let b = name.as_bytes();
    if name.eq_ignore_ascii_case("pc_e_premove") {
        10
    } else if name.contains("sparewheel") {
        9
    } else if name.contains("mudflap") {
        8
    } else if name.contains("_wheel_") {
        3
    } else if b.len() >= 2 && (b[..2].eq_ignore_ascii_case(b"e_") || b[..2].eq_ignore_ascii_case(b"pc"))
    {
        1
    } else if b.len() >= 2 && b[..2].eq_ignore_ascii_case(b"i_") {
        0
    } else if b.len() >= 2 && b[..2].eq_ignore_ascii_case(b"d_") {
        4
    } else if b.len() >= 6 && b[..6].eq_ignore_ascii_case(b"ghost_") {
        2
    } else if name.eq_ignore_ascii_case("k_windscreen") {
        5
    } else if b.len() >= 2 && b[..2].eq_ignore_ascii_case(b"k_") {
        7
    } else {
        6
    }
}

impl CarPartPresence {
    fn detect(car_scene: &SgcScene) -> Self {
        let mut ext_steering_wheel = false;
        let mut ext_wiper_l = false;
        let mut ext_wiper_r = false;
        let mut ext_interior_mirror = false;

        for m in &car_scene.meshes {
            let low = m.name.to_ascii_lowercase();
            if low == "e_steeringwheel" {
                ext_steering_wheel = true;
            } else if low == "e_wiper_l" {
                ext_wiper_l = true;
            } else if low == "e_wiper_r" {
                ext_wiper_r = true;
            } else if low == "e_mirror_int" {
                ext_interior_mirror = true;
            }
        }

        Self {
            ext_steering_wheel,
            ext_wiper_l,
            ext_wiper_r,
            ext_interior_mirror,
        }
    }
}

fn classify_car_mesh_scope(
    mesh: &SgcMesh,
    tyre: TyreKind,
    car_ini: Option<&IniDoc>,
    parsed_car_ini: Option<&CarIniData>,
    as_ghost: bool,
    preview_only: bool,
    parts: CarPartPresence,
) -> Option<(CarViewScope, bool)> {
    let low = mesh.name.to_ascii_lowercase();
    let is_interior_fallback_for_ext = !as_ghost
        && ((low == "i_steeringwheel" && !parts.ext_steering_wheel)
            || (low == "i_wiper_l" && !parts.ext_wiper_l)
            || (low == "i_wiper_r" && !parts.ext_wiper_r)
            || (low == "i_mirror_int" && !parts.ext_interior_mirror));

    // Retail `HedgeHog3D.dll!0x1001e168`: `e_*` and `pc_*` (excluding `pc_e_premove` filtered below)
    // map to the exterior car geometry bucket (`1`), while `i_*` maps to interior bucket (`0`).
    let is_ext = low.starts_with("e_") || low.starts_with("pc_");
    let is_int = low.starts_with("i_");
    if !is_ext && !is_int {
        return None;
    }

    // Ghost & garage turntable previews stay strictly exterior-only (zero interior vertex overhead).
    if is_int && (as_ghost || preview_only) {
        return is_interior_fallback_for_ext.then_some((CarViewScope::Both, false));
    }

    // Skip shadow planes, lightcones, spare wheels, and premove helpers.
    if low.contains("shadow")
        || low.contains("lightcone")
        || low.contains("sparewheel")
        || low.contains("premove")
    {
        return None;
    }

    // Retail `HedgeHog3D.dll!0x1001fe4a..0x1001fec7` interior bucket (`0 = i_*`) exact skip list:
    // excludes `i_wing`, `i_bumper*`, `i_window_lf`, `i_window_rf` (keeps side mirror sightlines
    // clean) plus interior wheel duplicates.
    if is_int
        && (low.contains("i_wing")
            || low.contains("i_bumper")
            || low.contains("i_window_lf")
            || low.contains("i_window_rf")
            || low.contains("wheel_"))
    {
        return None;
    }

    // Retail `HedgeHog3D.dll!0x1001fc70` + `0x10005bc0` + `0x10068e30`: `CGeomObjectCarSwitched`
    // starts hidden (`is_visible = 0`) and only turns on when `SwitchBox` matches `Predicate`
    // (`"on"` or `"off"`). Sections with `Switch = true` and `Predicate = NotUsed` (disabled
    // static crew, lightpods, plates, `_lit` lamps) stay hidden — with explicit allowances for:
    // 1. Illuminated interior display overlays (`i_display_lit` with `SwitchBox = light`).
    // 2. Toggleable interior cockpit parts (`i_steeringwheel`, `i_wiper_l`, `i_wiper_r`, `i_window_f`)
    //    retained as `default_hidden_in_cockpit = true` so `NGPCarMenu` `Show` (`2`) can force them
    //    visible in cockpit view (`D1-8`).
    let mut default_hidden_in_cockpit = false;
    if let Some(ini) = car_ini
        && let Some(sec) = ini.section(&mesh.name)
        && sec.get_bool("Switch") == Some(true)
    {
        let pred = sec.get_unquoted("Predicate").unwrap_or("").trim();
        let sb = sec.get_unquoted("SwitchBox").unwrap_or("").trim();
        let is_int_dash_light = low == "i_display_lit" && sb.eq_ignore_ascii_case("light");
        let is_toggleable_int_cockpit_part = !as_ghost
            && !preview_only
            && matches!(
                low.as_str(),
                "i_steeringwheel" | "i_wiper_l" | "i_wiper_r" | "i_window_f"
            );
        if !is_int_dash_light {
            let pred_valid = pred.eq_ignore_ascii_case("on") || pred.eq_ignore_ascii_case("off");
            let is_night_extralight = !as_ghost && !preview_only && low.contains("extralight");
            if !is_night_extralight && (!pred_valid || sb.is_empty()) {
                if is_toggleable_int_cockpit_part {
                    default_hidden_in_cockpit = true;
                } else {
                    return None;
                }
            }
            if !default_hidden_in_cockpit {
                let is_known_light = parsed_car_ini
                    .and_then(|c| c.light_switches.get(&low))
                    .is_some();
                let is_cold_brakedisc =
                    low.contains("brakedisc") && pred.eq_ignore_ascii_case("off");
                let is_hot_brakedisc = !as_ghost
                    && !preview_only
                    && low.contains("brakedisc")
                    && low.ends_with("_lit")
                    && pred.eq_ignore_ascii_case("on");
                if !is_night_extralight
                    && !is_known_light
                    && !is_cold_brakedisc
                    && !is_hot_brakedisc
                {
                    if is_toggleable_int_cockpit_part {
                        default_hidden_in_cockpit = true;
                    } else {
                        return None;
                    }
                }
            }
        }
    }

    // Keep `_lit` light meshes for live SwitchBox lighting AND hot thermal brake discs (`!as_ghost && !preview_only`).
    if low.ends_with("_lit") {
        if as_ghost {
            return None;
        }
        if low.contains("brakedisc") {
            if preview_only {
                return None;
            }
        } else {
            resolve_mesh_light_switch(&low, parsed_car_ini)?;
        }
    }

    if is_int {
        return Some((
            if default_hidden_in_cockpit {
                CarViewScope::InteriorOnly
            } else if is_interior_fallback_for_ext {
                CarViewScope::Both
            } else {
                CarViewScope::InteriorOnly
            },
            default_hidden_in_cockpit,
        ));
    }

    // Keep only the active tyre compound wheels.
    if low.contains("wheel_tarmac") && tyre != TyreKind::Tarmac {
        return None;
    }
    if low.contains("wheel_gravel") && tyre != TyreKind::Gravel {
        return None;
    }
    if low.contains("wheel_snow") && tyre != TyreKind::Snow {
        return None;
    }

    if as_ghost || preview_only || low.starts_with("e_wheel_") {
        Some((CarViewScope::Both, false))
    } else {
        Some((CarViewScope::ExteriorOnly, false))
    }
}

#[derive(Debug, Clone)]
struct CarMaterialSpec {
    diffuse_tex: Option<String>,
    /// Retail `CHH_Material::LoadFromIni` (`0x1003ecc0`) `Ambient` RGB.
    ambient: [f32; 3],
    diffuse: [f32; 3],
    /// Retail `Specular` RGB (`0x1003f1e0` / `0x1003f300` multiplied by `shine_strength`).
    specular: [f32; 3],
    /// Retail `ShineStrength` scalar (`0.0..=1.0`).
    shine_strength: f32,
    opacity: f32,
    transparent: bool,
    /// Retail `Power = (Shininess * 100.0).clamp(0.0, 128.0)` (`0x1003f1e0` / `0x1003f300`).
    shininess: f32,
    /// Retail `0x1003eca0`: `(Requirements & 1) != 0` disables backface culling (`D3DCULL_NONE`).
    two_sided: bool,
    /// Retail `0x1003f0f0` `<mat>_diffuse_bitmap` `Amount` (default `1.0`).
    diffuse_amount: f32,
    /// Retail `0x1003ec60`: `D3DRS_SPECULARENABLE = Shininess > 0 && any(Specular > 0)`.
    specular_enabled: bool,
}

impl Default for CarMaterialSpec {
    fn default() -> Self {
        Self {
            diffuse_tex: None,
            ambient: [0.0, 0.0, 0.0],
            diffuse: [0.75, 0.75, 0.78],
            specular: [0.0, 0.0, 0.0],
            shine_strength: 0.0,
            opacity: 1.0,
            transparent: false,
            shininess: 24.0,
            two_sided: false,
            diffuse_amount: 1.0,
            specular_enabled: false,
        }
    }
}

impl CarMaterialSpec {
    fn from_sgc(mat: &SgcMaterial) -> Self {
        Self {
            diffuse_tex: mat.diffuse_texture().map(str::to_string),
            ambient: [0.0, 0.0, 0.0],
            diffuse: mat.diffuse,
            specular: [0.0, 0.0, 0.0],
            shine_strength: 0.0,
            opacity: if mat.opacity > 0.01 && mat.opacity <= 1.0 {
                mat.opacity
            } else {
                1.0
            },
            transparent: mat.is_transparent(),
            shininess: if mat.shininess > 1.0 {
                mat.shininess
            } else {
                32.0
            },
            two_sided: false,
            diffuse_amount: 1.0,
            specular_enabled: false,
        }
    }
}

/// Retail `LocoMotion.dll!0x1001c340` (`lm_car_compute_windscreen_wiper_pivots`) ->
/// `RBR!0x005f8590`: projects per-car 3D wiper dummy node origins `(left_3d, right_3d)` onto
/// the car's `k_windscreen` quad basis `(p_br, p_bl, p_tr)` into top-down normalized UV
/// `[left_uv, right_uv]` (`u in [0..1]` left->right, `v in [0..1]` top->bottom).
///
/// Provenance: locomotion_dll:0x1001c340, rbr_sse_non4gb:0x005f8590, rbr_sse_non4gb:0x005f6930
fn project_wiper_pivots_onto_windscreen(
    p_br: Vec3,
    p_bl: Vec3,
    p_tr: Vec3,
    left_3d: Vec3,
    right_3d: Vec3,
) -> Option<[[f32; 2]; 2]> {
    let w = (p_bl - p_br).length();
    let h = (p_tr - p_br).length();
    if !w.is_finite() || !h.is_finite() || w < 1e-4 || h < 1e-4 {
        return None;
    }
    let u_axis = (p_bl - p_br) / w;
    let v_axis = (p_tr - p_br) / h;
    let proj = |p: Vec3| -> Option<[f32; 2]> {
        if !p.is_finite() {
            return None;
        }
        let d = p - p_br;
        let u = 1.0 - d.dot(u_axis) / w;
        let v = 1.0 - d.dot(v_axis) / h;
        if u.is_finite() && v.is_finite() && (-0.35..=1.35).contains(&u) && (0.55..=1.35).contains(&v)
        {
            Some([u, v])
        } else {
            None
        }
    };
    Some([proj(left_3d)?, proj(right_3d)?])
}

#[derive(Debug, Clone, Copy)]
struct ResolvedCarMaterial {
    tex0: usize,
    emissive_mask_tex: Option<usize>,
    ambient: [f32; 3],
    diffuse: [f32; 3],
    specular: [f32; 3],
    shine_strength: f32,
    opacity: f32,
    transparent: bool,
    shininess: f32,
    two_sided: bool,
    diffuse_amount: f32,
    specular_enabled: bool,
}

fn find_sibling_file(dir: &Path, target_lower: &str) -> Option<PathBuf> {
    let direct = dir.join(target_lower);
    if direct.is_file() {
        return Some(direct);
    }
    let rd = fs::read_dir(dir).ok()?;
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_file()
            && p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.to_ascii_lowercase() == target_lower)
        {
            return Some(p);
        }
    }
    None
}

fn find_any_shaders_ini(dir: &Path) -> Option<PathBuf> {
    let mut matches: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.is_file()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.to_ascii_lowercase().ends_with("_shaders.ini"))
        })
        .collect();
    matches.sort();
    matches.into_iter().next()
}

fn find_any_shader_settings_ini(dir: &Path) -> Option<PathBuf> {
    let mut matches: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.is_file()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| {
                        let low = n.to_ascii_lowercase();
                        low.contains("_shader_settings") && low.ends_with(".ini")
                    })
        })
        .collect();
    matches.sort_by_key(|p| {
        let is_clear = p
            .file_name()
            .and_then(|n| n.to_str())
            .is_some_and(|n| n.to_ascii_lowercase().contains("_clear"));
        (!is_clear, p.clone())
    });
    matches.into_iter().next()
}

fn parse_rgb_triplet(raw: &str) -> Option<[f32; 3]> {
    let mut it = raw.split_whitespace();
    let r = it.next()?.parse::<f32>().ok()?;
    let g = it.next()?.parse::<f32>().ok()?;
    let b = it.next()?.parse::<f32>().ok()?;
    if r.is_finite() && g.is_finite() && b.is_finite() {
        Some([r.clamp(0.0, 1.0), g.clamp(0.0, 1.0), b.clamp(0.0, 1.0)])
    } else {
        None
    }
}

/// Parses RBR `<car>_shaders.ini` material definitions and overlays them onto `specs`.
fn merge_shaders_ini_materials(
    shaders_ini: &IniDoc,
    specs: &mut BTreeMap<String, CarMaterialSpec>,
) {
    let mut diffuse_bitmaps: BTreeMap<String, String> = BTreeMap::new();
    let mut diffuse_amounts: BTreeMap<String, f32> = BTreeMap::new();
    let mut opacity_bitmaps: BTreeMap<String, String> = BTreeMap::new();
    let mut material_keys: Vec<String> = Vec::new();

    for sec in shaders_ini.sections() {
        let low = sec.name.to_ascii_lowercase();
        if let Some(mat) = low.strip_suffix("_diffuse_bitmap") {
            if let Some(fname) = sec.get_unquoted("Filename").map(str::trim)
                && !fname.is_empty()
            {
                diffuse_bitmaps.insert(mat.to_string(), fname.to_string());
                material_keys.push(mat.to_string());
            }
            if let Some(amt) = sec.get_f32("Amount")
                && amt.is_finite()
            {
                diffuse_amounts.insert(mat.to_string(), amt.clamp(0.0, 1.0));
                material_keys.push(mat.to_string());
            }
        } else if let Some(mat) = low.strip_suffix("_opacity_bitmap") {
            if let Some(fname) = sec.get_unquoted("Filename").map(str::trim)
                && !fname.is_empty()
            {
                opacity_bitmaps.insert(mat.to_string(), fname.to_string());
                material_keys.push(mat.to_string());
            }
        } else if !low.is_empty()
            && !matches!(
                low.as_str(),
                "texturesets" | "textures" | "tsdefault" | "default material"
            )
            && !low.ends_with("_bitmap")
            && (sec.get("DiffuseChannel").is_some()
                || sec.get("Diffuse").is_some()
                || sec.get("OpacityChannel").is_some())
        {
            material_keys.push(low);
        }
    }
    material_keys.sort();
    material_keys.dedup();

    for mat_key in material_keys {
        let sec = shaders_ini.section(&mat_key);
        let opacity_channel = sec.and_then(|s| s.get_bool("OpacityChannel")).unwrap_or(false);
        let transparency_opt = sec
            .and_then(|s| s.get_f32("Transparency"))
            .map(|v| v.clamp(0.0, 1.0));
        let ambient_opt = sec
            .and_then(|s| s.get_unquoted("Ambient"))
            .and_then(parse_rgb_triplet);
        let diffuse_opt = sec
            .and_then(|s| s.get_unquoted("Diffuse"))
            .and_then(parse_rgb_triplet);
        let specular_opt = sec
            .and_then(|s| s.get_unquoted("Specular"))
            .and_then(parse_rgb_triplet);
        let shine_strength_opt = sec
            .and_then(|s| s.get_f32("ShineStrength"))
            .filter(|v| v.is_finite())
            .map(|v| v.clamp(0.0, 10.0));
        let raw_shininess_opt = sec
            .and_then(|s| s.get_f32("Shininess"))
            .filter(|v| v.is_finite());
        // Retail `HedgeHog3D.dll!0x1003f2ab..0x1003f2f3`: unconditional `(Shininess * 100.0).clamp(0, 128)`.
        let shininess_opt = raw_shininess_opt.map(|raw_shine| (raw_shine * 100.0).clamp(0.0, 128.0));
        // Retail `HedgeHog3D.dll!0x1003eca0`: `(Requirements & 1) != 0 -> D3DCULL_NONE`.
        let two_sided_opt = sec
            .and_then(|s| s.get_unquoted("Requirements"))
            .and_then(|v| v.trim().parse::<i64>().ok())
            .map(|req| (req & 1) != 0);
        let diffuse_amount_opt = diffuse_amounts.get(&mat_key).copied();

        // `HedgeHog3D.dll!0x1003e1c3` & `0x1007b413` unconditionally bind `<mat>_diffuse_bitmap`
        // whenever present without checking `DiffuseChannel = false`.
        let shader_tex = diffuse_bitmaps
            .get(&mat_key)
            .or_else(|| opacity_bitmaps.get(&mat_key))
            .cloned();

        let has_opacity_map = opacity_bitmaps.contains_key(&mat_key);
        let transparency = transparency_opt.unwrap_or(0.0);
        let transparent = opacity_channel
            || has_opacity_map
            || transparency > 0.01
            || mat_key.contains("transparent")
            || mat_key.contains("window")
            || mat_key.contains("windscreen")
            || mat_key.contains("glass");
        let opacity_opt = transparency_opt.map(|t| {
            if t > 0.01 {
                (1.0 - t).clamp(0.05, 1.0)
            } else {
                1.0
            }
        });

        if let Some(existing) = specs.get_mut(&mat_key) {
            if let Some(tex) = shader_tex {
                existing.diffuse_tex = Some(tex);
            }
            if let Some(a) = ambient_opt {
                existing.ambient = a;
            }
            if let Some(d) = diffuse_opt {
                existing.diffuse = d;
            }
            if let Some(sp) = specular_opt {
                existing.specular = sp;
            }
            if let Some(ss) = shine_strength_opt {
                existing.shine_strength = ss;
            }
            if let Some(o) = opacity_opt {
                existing.opacity = o;
            }
            existing.transparent |= transparent;
            if let Some(sh) = shininess_opt {
                existing.shininess = sh;
            }
            if let Some(ts) = two_sided_opt {
                existing.two_sided = ts;
            }
            if let Some(amt) = diffuse_amount_opt {
                existing.diffuse_amount = amt;
            }
            // Retail `0x1003f280..0x1003f2a6` + `0x1003ec60`: `D3DMATERIAL8.Specular = Specular * ShineStrength`,
            // so `D3DRS_SPECULARENABLE` requires `Power > 0 && ShineStrength > 0 && any(Specular > 0)`.
            existing.specular_enabled = existing.shininess > 0.0
                && existing.shine_strength > 0.0
                && (existing.specular[0] > 0.0
                    || existing.specular[1] > 0.0
                    || existing.specular[2] > 0.0);
        } else {
            let spec_rgb = specular_opt.unwrap_or([0.0, 0.0, 0.0]);
            let shine_strength = shine_strength_opt.unwrap_or(0.0);
            let power = shininess_opt.unwrap_or(24.0);
            let spec_enabled = raw_shininess_opt.unwrap_or(0.0) > 0.0
                && shine_strength > 0.0
                && (spec_rgb[0] > 0.0 || spec_rgb[1] > 0.0 || spec_rgb[2] > 0.0);
            specs.insert(
                mat_key,
                CarMaterialSpec {
                    diffuse_tex: shader_tex,
                    ambient: ambient_opt.unwrap_or([0.0, 0.0, 0.0]),
                    diffuse: diffuse_opt.unwrap_or([0.75, 0.75, 0.78]),
                    specular: spec_rgb,
                    shine_strength,
                    opacity: opacity_opt.unwrap_or(1.0),
                    transparent,
                    shininess: power,
                    two_sided: two_sided_opt.unwrap_or(false),
                    diffuse_amount: diffuse_amount_opt.unwrap_or(1.0),
                    specular_enabled: spec_enabled,
                },
            );
        }
    }
}

fn texture_asset_to_rgba8(asset: &TextureAsset) -> Option<(u32, u32, Vec<u8>)> {
    match asset {
        TextureAsset::Rgba8 {
            width,
            height,
            data,
            ..
        } => Some((*width, *height, data.clone())),
        TextureAsset::Dds { image, .. } => {
            let rgba = image.decode_rgba8(0).ok()?;
            Some((image.width, image.height, rgba))
        }
        TextureAsset::SharedDds { image, .. } => {
            let rgba = image.decode_rgba8(0).ok()?;
            Some((image.width, image.height, rgba))
        }
        TextureAsset::SharedRgba8Mips { mips, .. } => {
            let m0 = mips.first()?;
            Some((m0.width, m0.height, m0.data.clone()))
        }
    }
}

fn resolve_material_spec(
    spec: &CarMaterialSpec,
    tex_index: &CarTextureIndex,
    gauge_overrides: &BTreeMap<String, (usize, Option<usize>)>,
    loaded_cache: &mut BTreeMap<String, usize>,
    scene: &mut SceneData,
    asset_cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Result<ResolvedCarMaterial> {
    let mut tex0 = 0usize;
    let mut emissive_mask_tex = None;
    if let Some(fname) = spec.diffuse_tex.as_deref() {
        scene.car_textures_total += 1;
        let norm = fname.trim().replace('\\', "/").to_ascii_lowercase();
        let base = norm.rsplit('/').next().unwrap_or(&norm);
        let alias_base = tex_index
            .ts_aliases
            .get(&norm)
            .or_else(|| tex_index.ts_aliases.get(base))
            .map(|rel| rel.rsplit('/').next().unwrap_or(rel).to_ascii_lowercase());
        let gauge_hit = gauge_overrides
            .get(base)
            .or_else(|| {
                alias_base
                    .as_deref()
                    .and_then(|ab| gauge_overrides.get(ab))
            })
            .or_else(|| {
                base.rsplit_once('.')
                    .and_then(|(s, _)| gauge_overrides.get(s))
            })
            .or_else(|| {
                alias_base
                    .as_deref()
                    .and_then(|ab| ab.rsplit_once('.'))
                    .and_then(|(s, _)| gauge_overrides.get(s))
            })
            .copied();

        if let Some((g_idx, em_idx)) = gauge_hit {
            tex0 = g_idx;
            emissive_mask_tex = em_idx;
            scene.car_textures_resolved += 1;
        } else {
            let key = fname.to_ascii_lowercase();
            if let Some(&cached) = loaded_cache.get(&key) {
                tex0 = cached;
                if cached != 0 {
                    scene.car_textures_resolved += 1;
                }
            } else if let Some(asset) = tex_index.load_texture(fname, asset_cache, cancel)? {
                let idx = scene.push_texture(asset);
                loaded_cache.insert(key, idx);
                tex0 = idx;
                scene.car_textures_resolved += 1;
            } else {
                loaded_cache.insert(key, 0);
            }
        }
    }

    Ok(ResolvedCarMaterial {
        tex0,
        emissive_mask_tex,
        ambient: spec.ambient,
        diffuse: spec.diffuse,
        specular: spec.specular,
        shine_strength: spec.shine_strength,
        opacity: spec.opacity,
        transparent: spec.transparent,
        shininess: spec.shininess,
        two_sided: spec.two_sided,
        diffuse_amount: spec.diffuse_amount,
        specular_enabled: spec.specular_enabled,
    })
}

/// Optional progressive wear texture indices loaded once per player car (`HedgeHog3D.dll`).
#[derive(Debug, Default, Clone, Copy)]
struct CarWearTextures {
    dirt: Option<usize>,
    tire_dirt: Option<usize>,
    scrape: Option<usize>,
    internal_scrape: Option<usize>,
    gloss: Option<usize>,
    ws_broken: Option<usize>,
}

/// Maps car window mesh names via exact case-sensitive retail `HedgeHog3D.dll!0x10018330`
/// (`0x101d77c8`, `A5-O3-3`) 12-entry `WS_Broken.dds` window crack table (`strcmp`, no substring
/// wildcarding): `0 = front`, `1 = RF`, `2 = RB`, `3 = LF`, `4 = LB`, `5 = rear`.
fn detect_car_window_slot(mesh_name: &str) -> Option<u32> {
    match mesh_name {
        "e_window_f" | "i_window_f" => Some(0),
        "e_window_rf" | "i_window_rf" => Some(1),
        "e_window_rb" | "i_window_rb" => Some(2),
        "e_window_lf" | "i_window_lf" => Some(3),
        "e_window_lb" | "i_window_lb" => Some(4),
        "e_window_b" | "i_window_b" => Some(5),
        _ => None,
    }
}

/// Resolves car wear maps via `<car>_shaders.ini` `FriendlyName` (`Dirt`, `TireDirt`, `Scrape`,
/// `InternalScrape`) with filename-suffix fallbacks covering 108/108 shipped cars, plus
/// `Textures/WS_Broken.dds` for 3D cracked windows.
fn resolve_car_wear_textures(
    shaders_ini: Option<&IniDoc>,
    tex_index: &CarTextureIndex,
    loaded_cache: &mut BTreeMap<String, usize>,
    scene: &mut SceneData,
    asset_cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> Result<CarWearTextures> {
    let mut dirt_cands: Vec<String> = Vec::new();
    let mut tire_dirt_cands: Vec<String> = Vec::new();
    let mut scrape_cands: Vec<String> = Vec::new();
    let mut int_scrape_cands: Vec<String> = Vec::new();
    let mut gloss_cands: Vec<String> = Vec::new();

    if let Some(sh) = shaders_ini {
        for sec in sh.sections() {
            let Some(friendly) = sec.get_unquoted("FriendlyName") else {
                continue;
            };
            let fname = sec
                .get_unquoted("FileName")
                .filter(|s| !s.is_empty())
                .unwrap_or(&sec.name)
                .to_string();
            match friendly.trim().to_ascii_lowercase().as_str() {
                "dirt" => dirt_cands.push(fname),
                "tiredirt" => tire_dirt_cands.push(fname),
                "scrape" => scrape_cands.push(fname),
                "internalscrape" => int_scrape_cands.push(fname),
                "gloss" => gloss_cands.push(fname),
                _ => {}
            }
        }
    }

    // Filename suffix fallbacks (catch missing `FriendlyName` or dead primary INI entries like
    // `Favorit_shaders.ini` `[Favorit_internal_scrape.dds]` -> `[Favorit_internal_car_scrape.dds]`).
    let find_suffix = |suffix: &str, exclude: Option<&str>| -> Option<String> {
        tex_index
            .by_basename
            .keys()
            .find(|k| {
                k.ends_with(suffix) && exclude.is_none_or(|ex| !k.contains(ex))
            })
            .cloned()
    };
    if let Some(f) = find_suffix("_external_mud.dds", Some("dynamic"))
        .or_else(|| find_suffix("_external_mad.dds", Some("dynamic")))
    {
        dirt_cands.push(f);
    }
    if let Some(f) = find_suffix("_external_dynamic_mud.dds", None) {
        tire_dirt_cands.push(f);
    }
    if let Some(f) = find_suffix("_external_scrape.dds", None) {
        scrape_cands.push(f);
    }
    if let Some(f) = find_suffix("_internal_scrape.dds", None) {
        int_scrape_cands.push(f);
    }

    let mut load_first = |cands: &[String]| -> Result<Option<usize>> {
        for fname in cands {
            let key = fname.to_ascii_lowercase();
            if let Some(&cached) = loaded_cache.get(&key) {
                if cached != 0 {
                    return Ok(Some(cached));
                }
                continue;
            }
            if let Some(asset) = tex_index.load_texture(fname, asset_cache, cancel)? {
                let idx = scene.push_texture(asset);
                loaded_cache.insert(key, idx);
                return Ok(Some(idx));
            }
            loaded_cache.insert(key, 0);
        }
        Ok(None)
    };

    Ok(CarWearTextures {
        dirt: load_first(&dirt_cands)?,
        tire_dirt: load_first(&tire_dirt_cands)?,
        scrape: load_first(&scrape_cands)?,
        internal_scrape: load_first(&int_scrape_cands)?,
        gloss: load_first(&gloss_cands)?,
        ws_broken: load_first(&["Textures/WS_Broken.dds".to_string()])?,
    })
}

/// Maps a car `<car>.ini` `FresnelPower` entry to its runtime shader exponent matching
/// `HedgeHog3D.dll!0x1007b5db..0x1007b608` (`A5-O2-1`): accepts `>= 0.0` verbatim (including `0.0`
/// on 12 shipped cars and `0.36` on 6 Group B cars), falling back to `3.0` only for negative/NaN.
#[inline]
fn resolve_car_fresnel_power(raw: f32) -> f32 {
    if raw.is_finite() && raw >= 0.0 {
        raw.clamp(0.0, 16.0)
    } else {
        3.0
    }
}

/// Exact case-sensitive `15`-entry shader registry in `HedgeHog3D.dll!0x10036500` (`A5-O3-1`/`A5-O3-2`):
/// any non-empty `FaceBlock*_Shader` missing from this table falls back to `CHH_ShaderDiffuse`.
#[inline]
fn is_registered_retail_car_shader(ini_shader: &str) -> bool {
    matches!(
        ini_shader,
        "Diffuse"
            | "Texture"
            | "CarColor"
            | "CarColorNoDirt"
            | "CarGlass"
            | "CarIntGlass"
            | "CarLight"
            | "CarPaint"
            | "CarPaintInt"
            | "CarPlastic"
            | "CarRim"
            | "CarTexture"
            | "CarTextureNoDirt"
            | "CarTire"
            | "GhostCar"
    )
}

/// Maps a car face-block's `<car>.ini` `FaceBlock*_Shader` (preserving exact case per
/// `HedgeHog3D.dll!0x10036500`, `A5-O3-1`/`A5-O3-2`) to its retail `CShaderCar*` material class
/// (`CAR_SHADER_CLASS_*`, `HedgeHog3D.dll!0x101b210c..0x101b23e0`) and whether it uses hemisphere
/// ambient (`true` for `CarPaint`, `CarPaintInt`, `CarTexture`, `CarTire`).
fn classify_retail_car_shader(
    ini_shader: &str,
    is_interior_mesh: bool,
    is_glass: bool,
    is_cutout: bool,
    mat_name_low: &str,
) -> (u32, bool) {
    match ini_shader {
        "CarPaint" => (CAR_SHADER_CLASS_PAINT, true),
        "CarPaintInt" => (CAR_SHADER_CLASS_PAINT_INT, true),
        "CarIntGlass" => (CAR_SHADER_CLASS_INT_GLASS, false),
        "CarGlass" => (CAR_SHADER_CLASS_GLASS, false),
        "CarRim" | "CarLight" => (CAR_SHADER_CLASS_RIM_LIGHT, false),
        "CarPlastic" => (CAR_SHADER_CLASS_PLASTIC, false),
        "CarTexture" | "CarTire" => (CAR_SHADER_CLASS_TEXTURE, true),
        "CarTextureNoDirt" | "CarColor" | "CarColorNoDirt" | "Texture" | "Diffuse" | "GhostCar" => {
            (CAR_SHADER_CLASS_TEXTURE, false)
        }
        "" => {
            if is_glass && !is_cutout {
                if is_interior_mesh {
                    (CAR_SHADER_CLASS_INT_GLASS, false)
                } else {
                    (CAR_SHADER_CLASS_GLASS, false)
                }
            } else if mat_name_low.contains("plastic") {
                (CAR_SHADER_CLASS_PLASTIC, false)
            } else {
                (CAR_SHADER_CLASS_GENERIC, true)
            }
        }
        // Any non-empty unregistered/case-mismatched name falls back to `CHH_ShaderDiffuse`
        // (`HedgeHog3D.dll!0x100366a0`: diffuse-only, zero EnvCube, zero hemisphere ambient).
        _ => (CAR_SHADER_CLASS_TEXTURE, false),
    }
}

#[allow(clippy::too_many_arguments)]
fn classify_car_wear_binding(
    wear: &CarWearTextures,
    ini_shader: &str,
    mesh_low: &str,
    mat_name_low: &str,
    is_wheel: bool,
    is_glass: bool,
    window_slot: Option<u32>,
    is_light: bool,
) -> (Option<usize>, Option<usize>, u32) {
    // Retail `HedgeHog3D.dll!0x10018330` (`A5-O3-3`, `R1-A5-1`): `CHH_CarPartWindow` binds
    // `WS_Broken.dds` to the exact 12 `[e,i]_window_{f,lf,lb,rf,rb,b}` meshes across glass AND
    // non-glass window shaders (`CarTextureNoDirt`, `Texture`, `CarPlastic`), while preserving
    // `CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_SCRAPE` on opaque `CarPaint` trim FaceBlocks (`RENAULT_CLIO`,
    // `TOYOTA_CELICA_TA64_GrpB`, `YARIS_WRC18`).
    if let Some(slot) = window_slot
        && (is_glass || matches!(ini_shader, "CarTextureNoDirt" | "Texture" | "CarPlastic"))
        && let Some(ws) = wear.ws_broken
    {
        return (
            Some(ws),
            None,
            CAR_WEAR_FLAG_GLASS | ((slot & 7) << CAR_WEAR_WINDOW_SLOT_SHIFT),
        );
    }
    if ini_shader == "CarRim" {
        // Retail `CShaderCarRim::Load` (`HedgeHog3D.dll!0x1007df85`): binds optional `Gloss`
        // texture (`t2.w`) without mud attenuation.
        return match wear.gloss {
            Some(g) => (Some(g), None, CAR_WEAR_FLAG_GLOSS),
            None => (None, None, 0),
        };
    }
    if is_glass
        || is_light
        || matches!(
            ini_shader,
            "CarTextureNoDirt"
                | "CarColorNoDirt"
                | "CarGlass"
                | "CarIntGlass"
                | "CarLight"
                | "CarPlastic"
                | "Texture"
                | "Diffuse"
                | "GhostCar"
        )
        || ini_shader.eq_ignore_ascii_case("invisible")
        || (!ini_shader.is_empty() && !is_registered_retail_car_shader(ini_shader))
    {
        return (None, None, 0);
    }
    if ini_shader == "CarPaintInt" {
        return match wear.internal_scrape {
            Some(s) => (None, Some(s), CAR_WEAR_FLAG_SCRAPE),
            None => (None, None, 0),
        };
    }
    if ini_shader == "CarTire"
        || (ini_shader.is_empty()
            && is_wheel
            && !mat_name_low.contains("rim")
            && !mat_name_low.contains("brake"))
    {
        return match wear.tire_dirt.or(wear.dirt) {
            Some(t) => (Some(t), None, CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_TIRE_DIRT),
            None => (None, None, 0),
        };
    }
    if matches!(ini_shader, "CarTexture" | "CarColor") {
        return match wear.dirt {
            Some(d) => (Some(d), None, CAR_WEAR_FLAG_MUD),
            None => (None, None, 0),
        };
    }
    // Exact retail `CarPlastic.pso` (`ps_1_1`) and RSF `RBRHUD` `CarPlastic.pso` (`ps_3_0`,
    // `A5-O2-2`) sample diffuse `t0`/`s0` exclusively (zero dirt or scrape wear textures).
    let is_ext_paint = ini_shader == "CarPaint"
        || (ini_shader.is_empty()
            && !is_wheel
            && mesh_low.starts_with("e_")
            && !mesh_low.contains("light")
            && !mesh_low.contains("shadow"));
    if is_ext_paint {
        let mut flags = 0u32;
        if wear.dirt.is_some() {
            flags |= CAR_WEAR_FLAG_MUD;
        }
        if wear.scrape.is_some() {
            flags |= CAR_WEAR_FLAG_SCRAPE;
        }
        return (wear.dirt, wear.scrape, flags);
    }
    (None, None, 0)
}

fn resolve_case_insensitive_rel(base: &Path, rel: &str) -> Option<PathBuf> {
    let direct = base.join(rel);
    if direct.is_file() {
        return Some(direct);
    }
    let mut cur = base.to_path_buf();
    for seg in rel.split('/').filter(|s| !s.is_empty() && *s != ".") {
        let next_direct = cur.join(seg);
        if next_direct.exists() {
            cur = next_direct;
            continue;
        }
        let seg_low = seg.to_ascii_lowercase();
        let mut found = None;
        if let Ok(rd) = fs::read_dir(&cur) {
            for entry in rd.flatten() {
                if entry
                    .file_name()
                    .to_str()
                    .is_some_and(|n| n.to_ascii_lowercase() == seg_low)
                {
                    found = Some(entry.path());
                    break;
                }
            }
        }
        cur = found?;
    }
    cur.is_file().then_some(cur)
}

fn resolve_car_sgc(game_root: &Path, sgc_rel: &str) -> Result<PathBuf> {
    let cleaned = sgc_rel.trim().replace('\\', "/");
    let direct = game_root.join(&cleaned);
    if direct.is_file() {
        return Ok(direct);
    }
    let abs = PathBuf::from(&cleaned);
    if abs.is_file() {
        return Ok(abs);
    }
    // Case-insensitive relative lookup for Linux ext4/btrfs where `Cars/Cars.ini`
    // (`Cars\impreza03\impreza03.sgc`) differs in casing from `Cars/IMPREZA03/impreza03.sgc`.
    if let Some(found) = rbr_formats::vfs::resolve_path_ci(game_root, &cleaned)
        && found.is_file()
    {
        return Ok(found);
    }
    // Convenience: allow passing just the car folder name (e.g. `"xsara"` or `"124_Abarth_RGT"`).
    let folder = rbr_formats::vfs::resolve_path_ci(game_root, &format!("Cars/{cleaned}"))
        .unwrap_or_else(|| game_root.join("Cars").join(&cleaned));
    if folder.is_dir()
        && let Ok(rd) = fs::read_dir(&folder)
    {
        let mut sgc_candidates: Vec<PathBuf> = rd
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.is_file()
                    && p.extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("sgc"))
            })
            .collect();
        sgc_candidates.sort();
        if let Some(p) = sgc_candidates.into_iter().next() {
            return Ok(p);
        }
    }
    Err(RenderError::Io(std::io::Error::new(
        std::io::ErrorKind::NotFound,
        format!("car .sgc not found for '{sgc_rel}' under {}", game_root.display()),
    )))
}

struct CarTextureIndex {
    game_root: PathBuf,
    car_folder: String,
    ts_aliases: BTreeMap<String, String>,
    by_basename: BTreeMap<String, PathBuf>,
    by_stem: BTreeMap<String, PathBuf>,
    car_fixes: Option<CarFixSet>,
    mud_table: Option<MudTextureTable>,
    mud_surface: MudSurfaceKind,
    weather_wet: bool,
}

impl CarTextureIndex {
    #[allow(clippy::too_many_arguments)]
    fn build(
        game_root: &Path,
        car_dir: &Path,
        car_folder: &str,
        shaders_ini: Option<&IniDoc>,
        car_fixes: Option<&CarFixSet>,
        mud_table: Option<&MudTextureTable>,
        mud_surface: MudSurfaceKind,
        weather_wet: bool,
    ) -> Self {
        let mut ts_aliases = BTreeMap::new();
        if let Some(sh) = shaders_ini {
            let ts_name = sh
                .section("TextureSets")
                .and_then(|s| s.get_unquoted("TextureSet0"))
                .unwrap_or("TSDefault");
            if let Some(ts_sec) = sh.section(ts_name).or_else(|| sh.section("TSDefault")) {
                for (k, v) in ts_sec.iter() {
                    let norm_val = v.trim().trim_matches('"').replace('\\', "/");
                    if !norm_val.is_empty() {
                        ts_aliases.insert(k.trim().to_ascii_lowercase(), norm_val);
                    }
                }
            }
        }

        let mut idx = Self {
            game_root: game_root.to_path_buf(),
            car_folder: car_folder.to_string(),
            ts_aliases,
            by_basename: BTreeMap::new(),
            by_stem: BTreeMap::new(),
            car_fixes: car_fixes.cloned(),
            mud_table: mud_table.cloned(),
            mud_surface,
            weather_wet,
        };
        // Car-local directory first (highest precedence), then global Cars/Textures & Textures.
        idx.index_dir(car_dir);
        let cars_tex = game_root.join("Cars").join("Textures");
        if cars_tex.is_dir() {
            idx.index_dir(&cars_tex);
        }
        let global_tex = game_root.join("Textures");
        if global_tex.is_dir() {
            idx.index_dir(&global_tex);
        }
        idx
    }

    fn index_dir(&mut self, dir: &Path) {
        let mut queue = std::collections::VecDeque::from([dir.to_path_buf()]);
        while let Some(cur) = queue.pop_front() {
            let Ok(rd) = fs::read_dir(&cur) else {
                continue;
            };
            let mut subdirs: Vec<PathBuf> = Vec::new();
            let mut files: Vec<PathBuf> = Vec::new();
            for entry in rd.flatten() {
                let p = entry.path();
                if p.is_dir() {
                    subdirs.push(p);
                } else {
                    files.push(p);
                }
            }
            // Deterministic traversal prioritizing `Textures/` ahead of `Options/` / `Wheels_textures/`.
            subdirs.sort_by(|a, b| {
                let rank = |p: &Path| -> (u8, String) {
                    let name = p
                        .file_name()
                        .and_then(|n| n.to_str())
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    let prio = if name == "textures" {
                        0
                    } else if name.contains("option") {
                        2
                    } else {
                        1
                    };
                    (prio, name)
                };
                rank(a).cmp(&rank(b))
            });
            files.sort();
            for p in files {
                if p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("dds"))
                    && let Some(fname) = p.file_name().and_then(|n| n.to_str())
                {
                    let low = fname.to_ascii_lowercase();
                    self.by_basename.entry(low.clone()).or_insert_with(|| p.clone());
                    if let Some(stem) = low.strip_suffix(".dds") {
                        self.by_stem.entry(stem.to_string()).or_insert_with(|| p.clone());
                    }
                }
            }
            for sd in subdirs {
                queue.push_back(sd);
            }
        }
    }

    fn load_texture(
        &self,
        raw_name: &str,
        asset_cache: &AssetCache,
        cancel: Option<&AtomicBool>,
    ) -> Result<Option<TextureAsset>> {
        let norm = raw_name.trim().replace('\\', "/").to_ascii_lowercase();
        let base = norm.rsplit('/').next().unwrap_or(&norm);

        // 0a. RSF `Plugins/RBRHUD/mud_textures.ini` + `MudTextures/` surface × wet override
        //     (`RBRHUD.dll!0x10346fb3`, ahead of base car disk load).
        let alias_rel = self
            .ts_aliases
            .get(&norm)
            .or_else(|| self.ts_aliases.get(base));
        let mud_override = self.mud_table.as_ref().and_then(|mt| {
            mt.resolve_for_car(&self.car_folder, &norm, self.mud_surface, self.weather_wet)
                .or_else(|| {
                    alias_rel.and_then(|rel| {
                        mt.resolve_for_car(&self.car_folder, rel, self.mud_surface, self.weather_wet)
                    })
                })
        });

        // 0b. RSF `Plugins/RBRHUD/car_fixes/<car>/` `.dds` texture replacement (in-memory redirect).
        let fix_override = self.car_fixes.as_ref().and_then(|cf| {
            cf.resolve_texture(base)
                .or_else(|| alias_rel.and_then(|rel| cf.resolve_texture(rel)))
                .map(Path::to_path_buf)
        });

        // 1. Honor `[TSDefault]` livery path aliases relative to `game_root` next.
        let alias_path = alias_rel.and_then(|rel| resolve_case_insensitive_rel(&self.game_root, rel));

        // 2. Fallback to direct `game_root`-relative path or local/global basename/stem index.
        let path_owned = mud_override.or(fix_override).or(alias_path).or_else(|| {
            if norm.contains('/') {
                resolve_case_insensitive_rel(&self.game_root, &norm)
            } else {
                None
            }
        });
        let path: &Path = if let Some(p) = path_owned.as_deref() {
            p
        } else {
            let Some(p) = self
                .by_basename
                .get(base)
                .or_else(|| self.by_stem.get(base))
                .or_else(|| {
                    base.strip_suffix(".tga")
                        .and_then(|s| self.by_basename.get(&format!("{s}.dds")))
                })
                .or_else(|| {
                    base.rsplit_once('.')
                        .and_then(|(s, _)| self.by_stem.get(s))
                })
            else {
                return Ok(None);
            };
            p.as_path()
        };
        let sp = StampedPath::from_path(path);
        if let Some(ref sp) = sp
            && let Some(CachedTexture::Dds(img)) = asset_cache.get_loose_texture(sp)
        {
            return Ok(Some(TextureAsset::SharedDds {
                name: raw_name.to_string(),
                image: img,
            }));
        }
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err(RenderError::Cancelled);
        }
        let Ok(bytes) = fs::read(path) else {
            return Ok(None);
        };
        let Ok(image) = DdsImage::parse(&bytes) else {
            return Ok(None);
        };
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err(RenderError::Cancelled);
        }
        let arc = Arc::new(image);
        if let Some(ref sp) = sp {
            asset_cache.insert_loose_texture(sp, CachedTexture::Dds(Arc::clone(&arc)));
        }
        Ok(Some(TextureAsset::SharedDds {
            name: raw_name.to_string(),
            image: arc,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn s5b_l13_l15_shaders_ini_diffuse_channel_false_preserves_sgc_and_deterministic_index() {
        // 1. L13: DiffuseChannel=false still binds *_diffuse_bitmap and preserves SGC fields when omitted.
        let ini_text = concat!(
            "[body_diffuse_bitmap]\n",
            "FileName = body_albedo.dds\n",
            "[body]\n",
            "DiffuseChannel = false\n",
        );
        let doc = IniDoc::parse_bytes(ini_text.as_bytes());
        let mut specs = BTreeMap::new();
        specs.insert(
            "body".to_string(),
            CarMaterialSpec {
                diffuse_tex: None,
                diffuse: [0.25, 0.50, 0.75],
                opacity: 0.42,
                shininess: 38.0,
                transparent: false,
                ..CarMaterialSpec::default()
            },
        );
        merge_shaders_ini_materials(&doc, &mut specs);
        let m = specs.get("body").expect("body spec");
        assert_eq!(m.diffuse_tex.as_deref(), Some("body_albedo.dds"));
        assert!((m.diffuse[0] - 0.25).abs() < 1e-6 && (m.diffuse[2] - 0.75).abs() < 1e-6);
        assert!((m.opacity - 0.42).abs() < 1e-6);
        assert!((m.shininess - 38.0).abs() < 1e-6);

        // 2. L15a: CarTextureIndex walks breadth-first with Textures/ prioritized ahead of Options/.
        let tmp = std::env::temp_dir().join(format!(
            "rbr_s5b_l15_car_tex_idx_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        let car_dir = tmp.join("Cars/TestCar");
        fs::create_dir_all(car_dir.join("Options/AltLivery")).unwrap();
        fs::create_dir_all(car_dir.join("Textures")).unwrap();
        let opt_dds = car_dir.join("Options/AltLivery/shared.dds");
        let tex_dds = car_dir.join("Textures/shared.dds");
        fs::write(&opt_dds, b"opt").unwrap();
        fs::write(&tex_dds, b"tex").unwrap();

        let idx = CarTextureIndex::build(
            &tmp,
            &car_dir,
            "TestCar",
            None,
            None,
            None,
            MudSurfaceKind::Tarmac,
            false,
        );
        let chosen = idx.by_basename.get("shared.dds").expect("shared.dds indexed");
        assert_eq!(
            chosen, &tex_dds,
            "Textures/ must win deterministically over Options/ even though 'Options' < 'Textures' alphabetically"
        );
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn retail_car_wear_textures_and_window_uvs_resolve_across_shipped_edge_cases() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Cars/XSARA/XSARA.sgc").is_file() {
            return;
        }
        // Check stock XSARA, A8-mud IMPREZA03, missing-TireDirt-tag RENAULT_CLIO, and optional NGP cars.
        for rel in [
            "Cars/XSARA/XSARA.sgc",
            "Cars/IMPREZA03/IMPREZA03.sgc",
            "Cars/RENAULT_CLIO/RENAULT_CLIO.sgc",
            "Cars/126P/126P.sgc",
        ] {
            if !root.join(rel).is_file() {
                continue;
            }
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(rel);
            opts.tyre = TyreKind::Gravel;
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect("load player car");
            assert!(
                scene
                    .draws
                    .iter()
                    .any(|d| (d.car_wear_flags & CAR_WEAR_FLAG_MUD) != 0 && d.tex1.is_some()),
                "{rel} must resolve at least one mud draw with tex1"
            );
            assert!(
                scene
                    .draws
                    .iter()
                    .any(|d| (d.car_wear_flags & CAR_WEAR_FLAG_SCRAPE) != 0 && d.tex2.is_some()),
                "{rel} must resolve at least one scrape draw with tex2"
            );
            assert!(
                scene
                    .draws
                    .iter()
                    .any(|d| (d.car_wear_flags & CAR_WEAR_FLAG_GLASS) != 0 && d.tex1.is_some()),
                "{rel} must resolve 3D cracked glass draw with WS_Broken.dds"
            );
            // Pristine scrape-enabled car vertices must start with uv3.x == 0.0 (zero phantom scrape).
            for d in scene
                .draws
                .iter()
                .filter(|d| (d.car_wear_flags & CAR_WEAR_FLAG_SCRAPE) != 0)
            {
                let start = d.first_index as usize;
                let end = start + d.index_count as usize;
                for &idx in &scene.indices[start..end] {
                    let v = scene.vertices[d.vertex_offset as usize + idx as usize];
                    assert_eq!(
                        v.uv3[0], 0.0,
                        "{rel} pristine scrape draw vertex must start with zero scrape weight"
                    );
                }
            }
            // Preview/turntable and ghost cars must bind zero wear flags and zero extra wear textures.
            let mut prev_scene = SceneData::new();
            let mut prev_opts = CarLoadOptions::new(rel);
            prev_opts.preview_only = true;
            load_car_into_scene(&root, &prev_opts, &mut prev_scene).expect("load preview car");
            assert!(
                prev_scene.draws.iter().all(|d| d.car_wear_flags == 0),
                "{rel} preview_only must keep car_wear_flags == 0"
            );
            let mut ghost_scene = SceneData::new();
            let mut ghost_opts = CarLoadOptions::new(rel);
            ghost_opts.as_ghost = true;
            load_car_into_scene(&root, &ghost_opts, &mut ghost_scene).expect("load ghost car");
            assert!(
                ghost_scene.draws.iter().all(|d| d.car_wear_flags == 0),
                "{rel} as_ghost must keep car_wear_flags == 0"
            );
        }
    }

    #[test]
    fn shipped_cars_interior_cockpit_scope_pivots_and_crew_invariants() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let cars = [
            "Cars/XSARA/XSARA.sgc",
            "Cars/LANCER_EVO_VII/LANCER_EVO_VII.sgc",
            "Cars/POLO_R_WRC_2016/POLO_R_WRC_2016.sgc",
            "Cars/Clio4_R3T/Clio4_R3T.sgc",
            "Cars/BMW_M3_E30/BMW_M3_E30.sgc",
            "Cars/207_s2000_2012/207_s2000_2012.sgc",
            "Cars/evo_IX/evo_IX.sgc",
            "Cars/fiesta_rally2_23/fiesta_rally2_23.sgc",
            "Cars/5GTT/5GTT.sgc",
            "Cars/HONDA_Civic_R3/HONDA_Civic_R3.sgc",
        ];
        for rel in cars {
            if !root.join(rel).is_file() {
                continue;
            }
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(rel);
            opts.tyre = TyreKind::Gravel;
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect(rel);

            let int_draws = scene
                .draws
                .iter()
                .filter(|d| d.car_view_scope == CarViewScope::InteriorOnly)
                .count();
            let ext_draws = scene
                .draws
                .iter()
                .filter(|d| d.car_view_scope == CarViewScope::ExteriorOnly)
                .count();
            assert!(int_draws > 0, "{rel} must emit InteriorOnly cockpit draws");
            assert!(ext_draws > 0, "{rel} must emit ExteriorOnly draws");
            assert!(
                scene.car_interior_steering_node_matrix.is_some(),
                "{rel} must capture interior steering NodeTM"
            );

            if rel.contains("5GTT") {
                let ext_sw = scene
                    .car_steering_node_matrix
                    .expect("5GTT e_steeringwheel NodeTM");
                let int_sw = scene
                    .car_interior_steering_node_matrix
                    .expect("5GTT i_steeringwheel NodeTM");
                let delta = (ext_sw.w_axis.truncate() - int_sw.w_axis.truncate()).length();
                assert!(
                    delta > 0.02,
                    "5GTT exterior vs interior steering NodeTM should preserve distinct pivots (delta={delta:.4} m)"
                );
            }
            if rel.contains("fiesta_rally2_23") {
                assert!(
                    scene.draws.iter().any(|d| {
                        d.car_view_scope == CarViewScope::InteriorOnly
                            && d.crew_role == Some(CrewRole::Driver)
                    }),
                    "fiesta_rally2_23 i_drivers must carry CrewRole::Driver so cockpit view hides it"
                );
            }
            if rel.contains("BMW_M3_E30")
                || rel.contains("Clio4_R3T")
                || rel.contains("207_s2000_2012")
            {
                assert!(
                    scene.draws.iter().any(|d| {
                        d.car_view_scope == CarViewScope::InteriorOnly
                            && (d.emissive_boost < 0.0
                                || (d.car_wear_flags & CAR_WEAR_FLAG_EMISSIVE_MASK) != 0)
                    }),
                    "{rel} dedicated interior cluster/LCD must enable dusk/night backlight or RBRHUD emissive mask"
                );
            }
            if rel.contains("HONDA_Civic_R3") {
                assert!(
                    scene.draws.iter().any(|d| {
                        d.car_view_scope == CarViewScope::InteriorOnly
                            && d.light_switch == Some((CarLightKind::Headlight, true))
                            && d.emissive_boost > 0.5
                    }),
                    "HONDA_Civic_R3 i_display_lit must bind Headlight switch + positive emissive"
                );
            }

            // preview_only & as_ghost must NEVER emit InteriorOnly draws.
            let mut prev = SceneData::new();
            let mut popts = CarLoadOptions::new(rel);
            popts.preview_only = true;
            load_car_into_scene(&root, &popts, &mut prev).expect(rel);
            assert!(
                prev.draws
                    .iter()
                    .all(|d| d.car_view_scope != CarViewScope::InteriorOnly),
                "{rel} preview_only must emit 0 InteriorOnly draws"
            );

            let mut ghost = SceneData::new();
            let mut gopts = CarLoadOptions::new(rel);
            gopts.as_ghost = true;
            load_car_into_scene(&root, &gopts, &mut ghost).expect(rel);
            assert!(
                ghost
                    .draws
                    .iter()
                    .all(|d| d.car_view_scope != CarViewScope::InteriorOnly),
                "{rel} as_ghost must emit 0 InteriorOnly draws"
            );
        }
    }

    #[test]
    fn audit_b_r1_r3_cockpit_dedicated_slots_and_painted_i_bonnet_shininess() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let xsara = "Cars/XSARA/XSARA.sgc";
        if !root.join(xsara).is_file() {
            return;
        }
        let mut scene = SceneData::new();
        let mut opts = CarLoadOptions::new(xsara);
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene).expect("load XSARA");

        // R-1: Exterior `e_steeringwheel`/`e_wiper_*` use slots 11/20/21 while InteriorOnly
        // `i_steeringwheel`/`i_wiper_*` use dedicated slots 22/23/24 so Cockpit mode never
        // overwrites CSM shadow slots.
        assert!(
            scene.draws.iter().any(|d| {
                d.car_view_scope == CarViewScope::ExteriorOnly
                    && d.transform_slot == STEERING_WHEEL_SLOT
            }),
            "XSARA e_steeringwheel must occupy exterior STEERING_WHEEL_SLOT"
        );
        assert!(
            scene.draws.iter().any(|d| {
                d.car_view_scope == CarViewScope::InteriorOnly
                    && d.transform_slot == INTERIOR_STEERING_WHEEL_SLOT
            }),
            "XSARA i_steeringwheel must occupy dedicated INTERIOR_STEERING_WHEEL_SLOT"
        );
        assert!(
            scene.draws.iter().any(|d| {
                d.car_view_scope == CarViewScope::InteriorOnly
                    && d.transform_slot == INTERIOR_WIPER_LEFT_SLOT
            }),
            "XSARA i_wiper_l must occupy dedicated INTERIOR_WIPER_LEFT_SLOT"
        );
        assert!(
            scene.draws.iter().all(|d| {
                !(d.car_view_scope == CarViewScope::InteriorOnly
                    && matches!(
                        d.transform_slot,
                        STEERING_WHEEL_SLOT | WIPER_LEFT_SLOT | WIPER_RIGHT_SLOT
                    ))
            }),
            "InteriorOnly steering/wiper meshes must never share exterior shadow slots 11/20/21"
        );

        // R-3: Cockpit painted exterior parts (`i_bonnet` with `CarPaintInt`) keep glossy `68.0`
        // shininess matching `HedgeHog3D.dll!0x1007d6ab` (`CShaderCarPaintInternal`), while matte
        // cabin interior meshes stay `14.0`.
        let has_glossy_interior_paint = scene.draws.iter().any(|d| {
            d.car_view_scope == CarViewScope::InteriorOnly && (d.shininess - 68.0).abs() < 0.5
        });
        let has_matte_interior_cabin = scene.draws.iter().any(|d| {
            d.car_view_scope == CarViewScope::InteriorOnly && (d.shininess - 14.0).abs() < 0.5
        });
        assert!(
            has_glossy_interior_paint,
            "XSARA cockpit CarPaintInt panels (i_bonnet/i_mirror/i_door) must retain shininess 68.0"
        );
        assert!(
            has_matte_interior_cabin,
            "XSARA matte cockpit cabin trim must remain shininess 14.0"
        );

        // R-5: Favorit_shaders.ini lists non-existent `[Favorit_internal_scrape.dds]` before
        // existing `[Favorit_internal_car_scrape.dds]`; candidate resolution must resolve the second!
        let favorit = "Cars/Favorit/Favorit.sgc";
        if root.join(favorit).is_file() {
            let mut fav_scene = SceneData::new();
            let mut fopts = CarLoadOptions::new(favorit);
            fopts.dynamic_car = true;
            load_car_into_scene(&root, &fopts, &mut fav_scene).expect("load Favorit");
            assert!(
                fav_scene.draws.iter().any(|d| {
                    d.car_view_scope == CarViewScope::InteriorOnly
                        && (d.car_wear_flags & CAR_WEAR_FLAG_SCRAPE) != 0
                }),
                "R-5: Favorit interior scrape texture must resolve Favorit_internal_car_scrape.dds"
            );
        }

        // R-6 + A5-R4-1 (`HedgeHog3D.dll!0x1003f4ea..0x1003f50d`): Non-glass transparent car draws
        // (e.g. `e_bumpervents` `CarTexture`, `e_lightglass_*` `CarPlastic`) route to
        // `RenderLayer::Transparent` (`ALPHA_BLENDING`, NOT opaque `Cutout`) and must NOT receive
        // `CarGlass` shininess (`104.0` -> `env_mip = 0.0` mirror cubemap), while real `CarGlass`
        // transparent draws retain `104.0`.
        let accent = "Cars/ACCENT/accent.sgc";
        if root.join(accent).is_file() {
            let mut acc_scene = SceneData::new();
            let mut aopts = CarLoadOptions::new(accent);
            aopts.dynamic_car = true;
            load_car_into_scene(&root, &aopts, &mut acc_scene).expect("load ACCENT");
            let non_glass_trans: Vec<_> = acc_scene
                .draws
                .iter()
                .filter(|d| {
                    let cls = (d.car_wear_flags >> CAR_SHADER_CLASS_SHIFT)
                        & crate::scene::CAR_SHADER_CLASS_MASK;
                    d.layer == RenderLayer::Transparent
                        && cls != CAR_SHADER_CLASS_GLASS
                        && cls != CAR_SHADER_CLASS_INT_GLASS
                })
                .collect();
            assert!(
                !non_glass_trans.is_empty(),
                "ACCENT must contain non-glass RenderLayer::Transparent draws (e.g. e_bumpervents, e_lightglass_*)"
            );
            assert!(
                non_glass_trans.iter().all(|d| d.shininess < 100.0),
                "R-6: non-glass transparent car draws must not receive CarGlass shininess 104.0"
            );
            assert!(
                acc_scene.draws.iter().any(|d| {
                    let cls = (d.car_wear_flags >> CAR_SHADER_CLASS_SHIFT)
                        & crate::scene::CAR_SHADER_CLASS_MASK;
                    d.layer == RenderLayer::Transparent
                        && cls == CAR_SHADER_CLASS_GLASS
                        && (d.shininess - 104.0).abs() < 0.5
                }),
                "R-6: real RenderLayer::Transparent CarGlass draws must retain CarGlass shininess 104.0"
            );
        }
    }

    #[test]
    fn retail_invisible_shader_faceblocks_are_skipped() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        let yaris = "Cars/YARIS_WRC18/yaris_wrc.sgc";
        if root.join(yaris).is_file() {
            // YARIS_WRC18 cold `e_brakedisc_{lf,rf,lb,rb}` meshes carry ONLY `FaceBlock0_Shader=Invisible`,
            // so skipping `Invisible` emits 0 brakedisc draws instead of 4,656 placeholder indices.
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(yaris);
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect("load YARIS_WRC18");
            let loaded_cold_brakedisc_indices: usize = scene
                .draws
                .iter()
                .filter(|d| {
                    d.transform_slot >= BRAKEDISC_SLOT_BASE
                        && d.transform_slot < BRAKEDISC_SLOT_BASE + 4
                        && !matches!(d.lamp_role, Some(CarLampRole::BrakeDiscLit(_)))
                })
                .map(|d| d.index_count as usize)
                .sum();
            assert_eq!(
                loaded_cold_brakedisc_indices, 0,
                "YARIS_WRC18 cold brakediscs have only FaceBlock0_Shader=Invisible and must emit 0 indices"
            );
        }

        let evo = "Cars/LANCER_EVO_X/lancer_evo_X.sgc";
        if root.join(evo).is_file() {
            let sgc = SgcScene::parse(&std::fs::read(root.join(evo)).expect("read lancer_evo_X.sgc"))
                .expect("parse lancer_evo_X.sgc");
            let ini = IniDoc::parse_bytes(
                &std::fs::read(root.join("Cars/LANCER_EVO_X/lancer_evo_X.ini"))
                    .expect("read lancer_evo_X.ini"),
            );
            let mut expected_non_inv = 0usize;
            let mut skipped_inv = 0usize;
            for mesh in &sgc.meshes {
                let low = mesh.name.to_ascii_lowercase();
                if !low.contains("brakedisc") || low.ends_with("_lit") {
                    continue;
                }
                let sec = ini.section(&mesh.name);
                for (i, fb) in mesh.face_blocks.iter().enumerate() {
                    let count = fb.prim_count as usize * 3;
                    let sh = sec
                        .and_then(|s| s.get_unquoted(&format!("FaceBlock{i}_Shader")))
                        .unwrap_or("");
                    if sh.eq_ignore_ascii_case("invisible") {
                        skipped_inv += count;
                    } else {
                        expected_non_inv += count;
                    }
                }
            }
            assert!(skipped_inv > 0 && expected_non_inv > 0);
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(evo);
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect("load LANCER_EVO_X");
            let loaded_cold_brakedisc_indices: usize = scene
                .draws
                .iter()
                .filter(|d| {
                    d.transform_slot >= BRAKEDISC_SLOT_BASE
                        && d.transform_slot < BRAKEDISC_SLOT_BASE + 4
                        && !matches!(d.lamp_role, Some(CarLampRole::BrakeDiscLit(_)))
                })
                .map(|d| d.index_count as usize)
                .sum();
            assert_eq!(
                loaded_cold_brakedisc_indices, expected_non_inv,
                "LANCER_EVO_X cold brakediscs must keep visible FaceBlock0 ({expected_non_inv}) and skip Invisible FaceBlock1 ({skipped_inv})"
            );
        }
    }

    #[test]
    fn retail_car_shader_class_routing_all_ten_families() {
        assert_eq!(
            classify_retail_car_shader("CarPaint", false, false, false, ""),
            (CAR_SHADER_CLASS_PAINT, true)
        );
        assert_eq!(
            classify_retail_car_shader("CarPaintInt", true, false, false, ""),
            (CAR_SHADER_CLASS_PAINT_INT, true)
        );
        assert_eq!(
            classify_retail_car_shader("CarGlass", false, true, false, ""),
            (CAR_SHADER_CLASS_GLASS, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarIntGlass", true, true, false, ""),
            (CAR_SHADER_CLASS_INT_GLASS, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarRim", false, false, false, ""),
            (CAR_SHADER_CLASS_RIM_LIGHT, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarLight", false, false, false, ""),
            (CAR_SHADER_CLASS_RIM_LIGHT, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarPlastic", false, false, false, ""),
            (CAR_SHADER_CLASS_PLASTIC, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarTexture", false, false, false, ""),
            (CAR_SHADER_CLASS_TEXTURE, true)
        );
        assert_eq!(
            classify_retail_car_shader("CarTire", false, false, false, ""),
            (CAR_SHADER_CLASS_TEXTURE, true)
        );
        assert_eq!(
            classify_retail_car_shader("CarTextureNoDirt", true, false, false, ""),
            (CAR_SHADER_CLASS_TEXTURE, false)
        );
        assert_eq!(
            classify_retail_car_shader("CarColorNoDirt", true, false, false, ""),
            (CAR_SHADER_CLASS_TEXTURE, false)
        );
        // `A5-O3-1`: `Texture` (`CHH_ShaderTexture`) routes to `CAR_SHADER_CLASS_TEXTURE` (no EnvCube/hemi).
        assert_eq!(
            classify_retail_car_shader("Texture", false, false, false, ""),
            (CAR_SHADER_CLASS_TEXTURE, false)
        );
    }

    #[test]
    fn stage1b3_m1_car_kf_passed_verbatim_without_fresnel_max_blend() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let abarth = "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc";
        if !root.join(abarth).is_file() {
            return;
        }
        let mut scene = SceneData::new();
        let mut opts = CarLoadOptions::new(abarth);
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene).expect("load 124_Abarth_RGT");
        let paint_kf: Vec<f32> = scene
            .draws
            .iter()
            .filter(|d| ((d.car_wear_flags >> CAR_SHADER_CLASS_SHIFT) & 0x7) == CAR_SHADER_CLASS_PAINT)
            .map(|d| d.specular_color[2])
            .collect();
        assert!(!paint_kf.is_empty(), "expected CarPaint draws on 124_Abarth_RGT");
        for kf in paint_kf {
            assert!(
                (kf - 0.21).abs() < 1e-4,
                "M1: 124_Abarth_RGT CarPaint Kf=0.21 (FresnelMax=1.30) must be stored verbatim as 0.21 (pre-fix gave 0.24465), got {kf}"
            );
        }
    }

    #[test]
    fn stage1b3_m2_pc_prefix_meshes_included_in_exterior_scope() {
        let make_mesh = |name: &str| SgcMesh {
            kind: rbr_formats::sgc::SgcChunkKind::Mesh(1),
            name: name.to_string(),
            node_id: 1,
            parent_id: 0,
            object_offset: rbr_formats::sgc::SgcPrs::default(),
            node_matrix_rows: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
            aabb_min: [0.0; 3],
            aabb_max: [0.0; 3],
            stream_flags: 0,
            positions: Vec::new(),
            normals: Vec::new(),
            uvs: Vec::new(),
            colors_bgra: Vec::new(),
            indices: Vec::new(),
            face_blocks: Vec::new(),
            deform: None,
        };
        let parts = CarPartPresence {
            ext_steering_wheel: false,
            ext_wiper_l: false,
            ext_wiper_r: false,
            ext_interior_mirror: false,
        };
        let pc_win = make_mesh("pc_e_window_f");
        assert_eq!(
            classify_car_mesh_scope(&pc_win, TyreKind::Tarmac, None, None, false, false, parts),
            Some((CarViewScope::ExteriorOnly, false)),
            "M2: pc_* exterior mesh (HedgeHog3D!0x1001e168) must be included in ExteriorOnly scope"
        );
        let pc_premove = make_mesh("pc_e_premove");
        assert_eq!(
            classify_car_mesh_scope(&pc_premove, TyreKind::Tarmac, None, None, false, false, parts),
            None,
            "M2: pc_e_premove helper must remain excluded"
        );
    }

    #[test]
    fn outer_r3_a5_1_2_3_exact_shader_registry_texture_and_window_crack_table() {
        let wear = CarWearTextures {
            dirt: Some(1),
            tire_dirt: None,
            scrape: Some(2),
            internal_scrape: Some(3),
            gloss: Some(4),
            ws_broken: Some(5),
        };
        // `A5-O3-1` & `A5-O3-2` (`HedgeHog3D.dll!0x10036500`): exact case-sensitive 15-name registry;
        // `Texture` is registered diffuse-textured with zero dirt/scrape; unregistered / wrong-case
        // names (`Carpaint`, `CarPaint transparent`, `CarPaint1`, `Shader#1`) miss the map and fall
        // back to `CHH_ShaderDiffuse` (zero wear, zero EnvCube, zero hemi ambient).
        assert!(is_registered_retail_car_shader("Texture"));
        assert!(is_registered_retail_car_shader("CarPaint"));
        assert!(!is_registered_retail_car_shader("Carpaint"));
        assert!(!is_registered_retail_car_shader("CarPaint transparent"));
        assert!(!is_registered_retail_car_shader("CarPaint1"));
        assert!(!is_registered_retail_car_shader("Shader#1"));
        assert_eq!(
            classify_car_wear_binding(&wear, "CarPaint", "e_hood", "body", false, false, None, false),
            (Some(1), Some(2), CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_SCRAPE),
            "exact CarPaint must bind exterior dirt + scrape"
        );
        assert_eq!(
            classify_car_wear_binding(&wear, "CarPaintInt", "i_door", "int", false, false, None, false),
            (None, Some(3), CAR_WEAR_FLAG_SCRAPE),
            "exact CarPaintInt must bind internal scrape"
        );
        for fallback in ["Texture", "Carpaint", "CarPaint transparent", "CarPaint1", "Shader#1"] {
            assert_eq!(
                classify_car_wear_binding(&wear, fallback, "e_hood", "body", false, false, None, false),
                (None, None, 0),
                "A5-O3-1/2: '{fallback}' must NOT bind CarPaint dirt/scrape"
            );
            assert_eq!(
                classify_retail_car_shader(fallback, false, false, false, ""),
                (CAR_SHADER_CLASS_TEXTURE, false),
                "A5-O3-1/2: '{fallback}' must route to non-hemi CAR_SHADER_CLASS_TEXTURE"
            );
        }

        // `A5-O3-3` (`HedgeHog3D.dll!0x10018330`, `0x101d77c8`): exact 12-name window table +
        // unconditional `WS_Broken.dds` binding regardless of `is_glass` (covering `CarTextureNoDirt`/`Texture`).
        assert_eq!(detect_car_window_slot("e_window_f"), Some(0));
        assert_eq!(detect_car_window_slot("i_window_rf"), Some(1));
        assert_eq!(detect_car_window_slot("e_window_rb"), Some(2));
        assert_eq!(detect_car_window_slot("i_window_lf"), Some(3));
        assert_eq!(detect_car_window_slot("e_window_lb"), Some(4));
        assert_eq!(detect_car_window_slot("i_window_b"), Some(5));
        assert_eq!(detect_car_window_slot("pc_e_window_f"), None);
        assert_eq!(detect_car_window_slot("e_window_frame"), None);
        assert_eq!(detect_car_window_slot("e_window_net"), None);
        assert_eq!(detect_car_window_slot("E_WINDOW_F"), None);
        assert_eq!(
            classify_car_wear_binding(
                &wear,
                "CarTextureNoDirt",
                "i_window_lf",
                "int_win",
                false,
                false, // non-glass shader!
                Some(3),
                false,
            ),
            (
                Some(5),
                None,
                CAR_WEAR_FLAG_GLASS | (3 << CAR_WEAR_WINDOW_SLOT_SHIFT)
            ),
            "A5-O3-3: non-glass CarTextureNoDirt on exact i_window_lf MUST bind WS_Broken.dds slot 3"
        );
        // `R1-A5-1`: opaque `CarPaint` FaceBlock on an exact-12 window mesh (`RENAULT_CLIO`
        // `e_window_lb` `FB0=CarPaint, FB1=CarGlass`) MUST retain `MUD | SCRAPE` instead of
        // being preempted by `WS_Broken.dds`!
        assert_eq!(
            classify_car_wear_binding(
                &wear,
                "CarPaint",
                "e_window_lb",
                "body",
                false,
                false,
                Some(4),
                false,
            ),
            (Some(1), Some(2), CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_SCRAPE),
            "R1-A5-1: CarPaint FB0 on e_window_lb must retain MUD | SCRAPE (not WS_Broken.dds)"
        );
        assert_eq!(
            classify_car_wear_binding(
                &wear,
                "CarGlass",
                "e_window_lb",
                "glass",
                false,
                true,
                Some(4),
                false,
            ),
            (
                Some(5),
                None,
                CAR_WEAR_FLAG_GLASS | (4 << CAR_WEAR_WINDOW_SLOT_SHIFT)
            ),
            "R1-A5-1: CarGlass FB1 on e_window_lb must still bind WS_Broken.dds slot 4"
        );
    }

    #[test]
    fn stage1d_b3_shaders_ini_full_spec_and_shipped_premove_windscreen_extraction() {
        // 1. Full `<car>_shaders.ini` spec (`HedgeHog3D.dll!0x1003f1e0` / `0x1003eca0` / `0x1003ec60`).
        let ini_text = b"\
[body_two_sided]
Ambient = 0.12 0.14 0.16
Diffuse = 0.80 0.20 0.10
Specular = 0.90 0.85 0.80
Shininess = 0.68
ShineStrength = 1.4
Requirements = 1
DiffuseChannel = true

[body_two_sided_diffuse_bitmap]
Filename = body.dds
Amount = 0.5

[matte_diffuse]
Diffuse = 0.25 0.30 0.35
Specular = 0.0 0.0 0.0
Shininess = 0.0
Requirements = 0
";
        let ini = IniDoc::parse_bytes(ini_text);
        let mut specs = BTreeMap::new();
        merge_shaders_ini_materials(&ini, &mut specs);

        let body = specs.get("body_two_sided").expect("body_two_sided spec");
        assert!((body.ambient[0] - 0.12).abs() < 1e-4 && (body.ambient[2] - 0.16).abs() < 1e-4);
        assert!((body.diffuse[0] - 0.80).abs() < 1e-4);
        assert!((body.specular[0] - 0.90).abs() < 1e-4);
        assert!((body.shininess - 68.0).abs() < 1e-3, "Shininess 0.68 * 100 -> Power 68.0");
        assert!((body.shine_strength - 1.4).abs() < 1e-4);
        assert!(body.two_sided, "Requirements & 1 must set two_sided=true");
        assert!((body.diffuse_amount - 0.5).abs() < 1e-4);
        assert!(body.specular_enabled, "Shininess>0 && Specular>0 enables specular");

        let matte = specs.get("matte_diffuse").expect("matte_diffuse spec");
        assert!(matte.diffuse_tex.is_none());
        assert!(!matte.two_sided);
        assert!(!matte.specular_enabled);

        // 2. Shipped car corpus check: `pc_e_premove` -> `RenderLayer::ParticleOcclusion` and
        //    `k_windscreen` -> `scene.windscreen_quad_aspect` & `windscreen_uv_world_scale`.
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let xsara = "Cars/xsara/xsara.sgc";
        if root.join(xsara).is_file() {
            let mut scene = SceneData::new();
            let mut opts = CarLoadOptions::new(xsara);
            opts.dynamic_car = true;
            load_car_into_scene(&root, &opts, &mut scene).expect("load xsara");
            let premove_draws: Vec<_> = scene
                .draws
                .iter()
                .filter(|d| d.layer == RenderLayer::ParticleOcclusion)
                .collect();
            assert!(
                !premove_draws.is_empty(),
                "xsara pc_e_premove must emit RenderLayer::ParticleOcclusion draws"
            );
            assert!(
                premove_draws
                    .iter()
                    .all(|d| d.car_view_scope == CarViewScope::ExteriorOnly && !d.cull_backface),
                "pc_e_premove draws must be ExteriorOnly and double-sided (cull_backface=false)"
            );
            let aspect = scene
                .windscreen_quad_aspect
                .expect("xsara k_windscreen must populate windscreen_quad_aspect");
            assert!(
                (1.2..=2.8).contains(&aspect),
                "xsara k_windscreen aspect must lie in realistic rally range (got {aspect})"
            );
            let uv_scale = scene
                .windscreen_uv_world_scale
                .expect("xsara k_windscreen must populate windscreen_uv_world_scale");
            assert!(uv_scale.is_finite() && uv_scale > 0.1 && uv_scale < 10.0);
        }
    }

    #[test]
    fn bundle3c_audit_m1_shine_strength_zero_disables_specular_0x1003ec60() {
        // Verbatim pattern from shipped `Cars/XSARA/xsara_shaders.ini` `[Material #4]`
        // (`1,813 / 3,372` shipped material sections have `Shininess > 0`, `Specular > 0`, `ShineStrength = 0`).
        let ini_text = b"
[Material #4]
Ambient = 0.2 0.2 0.2
Diffuse = 0.588 0.588 0.588
Specular = 0.9 0.9 0.9
Shininess = 0.1
ShineStrength = 0

[GlossyDiffuse]
Ambient = 0.3 0.3 0.3
Diffuse = 0.6 0.6 0.6
Specular = 0.8 0.8 0.8
Shininess = 0.4
ShineStrength = 0.5
";
        let ini = IniDoc::parse_bytes(ini_text);
        let mut specs = BTreeMap::new();
        merge_shaders_ini_materials(&ini, &mut specs);
        let mat4 = specs.get("material #4").expect("material #4");
        assert!(
            !mat4.specular_enabled,
            "0x1003ec60: ShineStrength == 0 zeroes D3DMATERIAL8.Specular and must disable specular_enabled"
        );

        // Also test update branch (`existing` present before `merge_shaders_ini_materials`).
        let mut specs_existing = BTreeMap::new();
        specs_existing.insert(
            "material #4".to_string(),
            CarMaterialSpec {
                specular_enabled: true,
                ..CarMaterialSpec::default()
            },
        );
        merge_shaders_ini_materials(&ini, &mut specs_existing);
        assert!(
            !specs_existing["material #4"].specular_enabled,
            "0x1003ec60: update branch must also clear specular_enabled when ShineStrength == 0"
        );

        let glossy = specs.get("glossydiffuse").expect("glossydiffuse");
        assert!(glossy.specular_enabled);
        assert!((glossy.shine_strength - 0.5).abs() < 1e-5);
        assert!((glossy.shininess - 40.0).abs() < 1e-3);
    }

    #[test]
    fn bundle3c_audit_l3_l4_unconditional_shininess_scale_and_wiper_pivot_projection() {
        // L3 (`0x1003f2ab..0x1003f2f3`): unconditional `(Shininess * 100.0).clamp(0, 128)`.
        let ini = IniDoc::parse_bytes(
            b"[HiShine]\nDiffuse = 0.5 0.5 0.5\nShininess = 2.0\nSpecular = 1 1 1\nShineStrength = 1\n",
        );
        let mut specs = BTreeMap::new();
        merge_shaders_ini_materials(&ini, &mut specs);
        assert_eq!(
            specs["hishine"].shininess, 128.0,
            "L3: Shininess=2.0 must scale unconditionally by 100 and clamp to 128.0"
        );

        // L4 (`LocoMotion.dll!0x1001c340` -> `RBR!0x005f8590`): LHD vs mirrored RHD wiper dummy projection.
        let p_br = Vec3::new(0.65, 0.0, 0.0);
        let p_bl = Vec3::new(-0.65, 0.0, 0.0);
        let p_tr = Vec3::new(0.65, 0.80, 0.0);
        let lhd = project_wiper_pivots_onto_windscreen(
            p_br,
            p_bl,
            p_tr,
            Vec3::new(-0.26, 0.0, 0.0),
            Vec3::new(0.55, 0.0, 0.0),
        )
        .expect("LHD wiper pivots");
        let rhd = project_wiper_pivots_onto_windscreen(
            p_br,
            p_bl,
            p_tr,
            Vec3::new(-0.55, 0.0, 0.0),
            Vec3::new(0.26, 0.0, 0.0),
        )
        .expect("RHD wiper pivots");
        assert!((lhd[0][0] - 0.30).abs() < 0.02 && (lhd[0][1] - 1.0).abs() < 1e-4);
        assert!(
            rhd[0][0] < lhd[0][0] - 0.15 && rhd[1][0] < lhd[1][0] - 0.15,
            "L4: mirrored RHD wiper dummy nodes must shift projected UV pivots (lhd={lhd:?}, rhd={rhd:?})"
        );
    }

    #[test]
    fn pre_playtest_rnd01_shader_slots_and_rnd02_car_sgc_ci() {
        // RND-01: Main shader must allow all 64 model matrix slots (0..=63),
        // not clamp at 28u (which collapsed grunk 29..=32 and susp links 33..=48 onto slot 28).
        let main_wgsl = include_str!("shader.wgsl");
        assert!(
            !main_wgsl.contains(", 28u)"),
            "shader.wgsl must not clamp model slots at 28u"
        );
        assert!(
            main_wgsl.contains(", 63u)"),
            "shader.wgsl must clamp model slots to 63u (MAX_MODEL_SLOTS - 1)"
        );

        // RND-02: Case-insensitive car .sgc resolution across Cars/Cars.ini casing mismatches.
        let tmp = std::env::temp_dir().join(format!("rbr_car_sgc_ci_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("Cars/IMPREZA03")).unwrap();
        let on_disk = tmp.join("Cars/IMPREZA03/impreza03.sgc");
        fs::write(&on_disk, b"SGC").unwrap();
        let resolved_rel = resolve_car_sgc(&tmp, "Cars\\impreza03\\IMPREZA03.SGC").expect("CI rel .sgc");
        assert!(resolved_rel.is_file());
        let resolved_folder = resolve_car_sgc(&tmp, "impreza03").expect("CI folder .sgc");
        assert!(resolved_folder.is_file());
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_r2_a5_fresnel_zero_verbatim_and_wgsl_pow_guard() {
        // A5-O2-1 (`HedgeHog3D!0x1007b5db..0x1007b608`): `FresnelPower = 0.0` (12 shipped cars)
        // and `0.36` (6 Group B cars) must pass through verbatim without `0.5` floor or `pow(0, 0)`.
        assert_eq!(resolve_car_fresnel_power(0.0), 0.0);
        assert!((resolve_car_fresnel_power(0.36) - 0.36).abs() < 1e-6);
        assert_eq!(resolve_car_fresnel_power(-0.5), 3.0);
        assert_eq!(resolve_car_fresnel_power(f32::NAN), 3.0);

        let main_wgsl = include_str!("shader.wgsl");
        assert!(
            !main_wgsl.contains("max(draw.car_shader_params.z, 0.5)"),
            "shader.wgsl must not clamp FresnelPower to 0.5"
        );
        assert!(
            main_wgsl.contains("let fpow = max(draw.car_shader_params.z, 0.0);"),
            "shader.wgsl must preserve FresnelPower down to 0.0"
        );
        assert!(
            main_wgsl.contains("fpow <= 1e-4"),
            "shader.wgsl must guard pow(0.0, 0.0) when FresnelPower == 0.0"
        );
        // `A5-O6-4` & `R1-A5-4`: `RLDoubleTexture.pso` outputs `mix(t0.a * v0.a, t1.a * v0.a, t1.a * v0.a)`
        // rather than unconditionally forcing `alpha = 1.0;` across ALL THREE fragment entry points
        // (`fs_main_opaque`, `fs_cutout_depth`, `fs_main_cutout`) verified independently.
        let after_opaque = main_wgsl
            .split("fn fs_main_opaque")
            .nth(1)
            .expect("fs_main_opaque present in shader.wgsl");
        let (opaque_fn, after_cutout_depth) = after_opaque
            .split_once("fn fs_cutout_depth")
            .expect("fs_cutout_depth present after fs_main_opaque in shader.wgsl");
        let (cutout_depth_fn, main_cutout_fn) = after_cutout_depth
            .split_once("fn fs_main_cutout")
            .expect("fs_main_cutout present after fs_cutout_depth in shader.wgsl");
        for (name, body) in [
            ("fs_main_opaque", opaque_fn),
            ("fs_cutout_depth", cutout_depth_fn),
            ("fs_main_cutout", main_cutout_fn),
        ] {
            assert!(
                !body.contains("alpha = 1.0;"),
                "R1-A5-4: {name} must not force double-textured alpha to 1.0"
            );
            assert!(
                body.contains("clamp(mix(a0, a1, w) * draw.base_color.a, 0.0, 1.0)"),
                "R1-A5-4: {name} must compute RLDoubleTexture.pso alpha lerp"
            );
        }
    }

    #[test]
    fn outer_r4_a5_o4_3_and_5_carplastic_dirt_non_glass_transparent_and_flare_dir() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        let impreza = "Cars/IMPREZA03/IMPREZA03.sgc";
        if !root.join(impreza).is_file() {
            return;
        }
        let mut scene = SceneData::new();
        let mut opts = CarLoadOptions::new(impreza);
        opts.dynamic_car = true;
        load_car_into_scene(&root, &opts, &mut scene).expect("load IMPREZA03");

        // `A5-O4-5`: car loader records per-car `Textures/` directory for `CarLightFlareDef::texture`.
        assert!(
            scene.car_light_flare_dir.as_ref().is_some_and(|p| p.is_dir()),
            "A5-O4-5: load_car_into_scene must record car_light_flare_dir for per-car flare textures"
        );

        // `A5-O2-2`: Retail `PixelShaders/fog/CarPlastic.pso` (`ps_1_1`) and RSF `RBRHUD`
        // `CarPlastic.pso` (`ps_3_0`) sample diffuse `t0`/`s0` only (zero dirt or scrape wear),
        // while non-glass transparent `CarPlastic` materials (`IMPREZA03` `e_lightglass_*`) also
        // never get mis-tagged as cracked glass (`CAR_WEAR_FLAG_GLASS == 0`).
        let wt = CarWearTextures {
            dirt: Some(10),
            tire_dirt: Some(12),
            scrape: Some(11),
            internal_scrape: Some(14),
            gloss: Some(15),
            ws_broken: Some(13),
        };
        let (t1, t2, flags) = classify_car_wear_binding(
            &wt,
            "CarPlastic",
            "e_bumper_f",
            "plastic_trim",
            false,
            false,
            None,
            false,
        );
        assert_eq!(t1, None, "A5-O2-2: CarPlastic must not bind dirt texture");
        assert_eq!(t2, None, "A5-O2-2: CarPlastic must not bind scrape texture");
        assert_eq!(flags, 0, "A5-O2-2: CarPlastic must have zero wear flags");

        // On shipped `IMPREZA03`, `[e_lightglass_*]` uses `FaceBlock0_Material = external transparent::carpaint`
        // (`resolved.transparent == true`) with `FaceBlock0_Shader = CarPlastic` (`CAR_SHADER_CLASS_PLASTIC`):
        // it must stay clean (zero mud/scrape/glass wear flags) matching retail `CarPlastic.pso`.
        let transparent_carplastic_clean = scene.draws.iter().any(|d| {
            let cls =
                (d.car_wear_flags >> CAR_SHADER_CLASS_SHIFT) & crate::scene::CAR_SHADER_CLASS_MASK;
            d.layer == RenderLayer::Transparent
                && cls == CAR_SHADER_CLASS_PLASTIC
                && (d.car_wear_flags & (CAR_WEAR_FLAG_MUD | CAR_WEAR_FLAG_SCRAPE | CAR_WEAR_FLAG_GLASS))
                    == 0
        });
        assert!(
            transparent_carplastic_clean,
            "A5-O2-2: IMPREZA03 transparent CarPlastic draws (e_lightglass_*) must remain free of mud/scrape/glass wear"
        );

        // `A5-R4-1`: Non-glass, non-plastic `transparent::*` car draws (`CarTextureNoDirt`, `CarTire`,
        // `CarPaint transparent`, etc.) must route to `RenderLayer::Transparent` (`ALPHA_BLENDING`,
        // `alpha_ref = 0.004`), NEVER to opaque `RenderLayer::Cutout` with `alpha_cutout = true`!
        let bad_cutout_car_draws = scene
            .draws
            .iter()
            .filter(|d| d.layer == RenderLayer::Cutout && d.alpha_cutout)
            .count();
        assert_eq!(
            bad_cutout_car_draws, 0,
            "A5-R4-1: IMPREZA03 must have 0 transparent car draws misrouted to opaque RenderLayer::Cutout + alpha_cutout"
        );
        let abarth = "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc";
        if root.join(abarth).is_file() {
            let mut s2 = SceneData::new();
            let mut o2 = CarLoadOptions::new(abarth);
            o2.dynamic_car = true;
            load_car_into_scene(&root, &o2, &mut s2).expect("load 124_Abarth_RGT");
            let bad_abarth = s2
                .draws
                .iter()
                .filter(|d| d.layer == RenderLayer::Cutout && d.alpha_cutout)
                .count();
            assert_eq!(
                bad_abarth, 0,
                "A5-R4-1: 124_Abarth_RGT CarTextureNoDirt/transparent draws must use RenderLayer::Transparent, not Cutout"
            );
            let non_glass_non_plastic_trans = s2.draws.iter().any(|d| {
                let cls = (d.car_wear_flags >> CAR_SHADER_CLASS_SHIFT)
                    & crate::scene::CAR_SHADER_CLASS_MASK;
                d.layer == RenderLayer::Transparent
                    && !d.car_plastic_opacity
                    && cls != CAR_SHADER_CLASS_GLASS
                    && cls != CAR_SHADER_CLASS_INT_GLASS
                    && d.alpha_cutout
                    && (d.alpha_ref - 0.004).abs() < 1e-4
            });
            assert!(
                non_glass_non_plastic_trans,
                "A5-R4-1: 124_Abarth_RGT must emit non-glass non-plastic RenderLayer::Transparent car draws with alpha_ref=0.004"
            );
        }
    }

    #[test]
    fn tier4b_r1_retail_hh_car_mesh_bucket_matches_0x1001e090_all_11_buckets() {
        // Exact retail `HedgeHog3D.dll!0x1001e090` (`0x1001e090..0x1001e228`) buckets 0..=10.
        assert_eq!(retail_hh_car_mesh_bucket("i_steeringwheel"), 0);
        assert_eq!(retail_hh_car_mesh_bucket("I_DASH"), 0);
        assert_eq!(retail_hh_car_mesh_bucket("e_body"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("E_BONNET"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("pc_mirror"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("PC_EXTRA"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("ghost_body"), 2);
        assert_eq!(retail_hh_car_mesh_bucket("GHOST_WHEEL"), 2);
        assert_eq!(retail_hh_car_mesh_bucket("e_wheel_tarmac_lf"), 3);
        assert_eq!(retail_hh_car_mesh_bucket("d_damage"), 4);
        assert_eq!(retail_hh_car_mesh_bucket("D_CRASH"), 4);
        assert_eq!(retail_hh_car_mesh_bucket("k_windscreen"), 5);
        assert_eq!(retail_hh_car_mesh_bucket("K_WINDSCREEN"), 5);
        // `0x1001e211..0x1001e228`: `_strnicmp(name, "k_", 2); neg eax; sbb eax, eax; add eax, 7`
        // -> 7 for `k_*`, 6 for all other names (`T4B-R1-G-1`).
        assert_eq!(retail_hh_car_mesh_bucket("unclassified_mesh"), 6);
        assert_eq!(retail_hh_car_mesh_bucket("k_crack_f"), 7);
        assert_eq!(retail_hh_car_mesh_bucket("K_WINDOW_L"), 7);
        assert_eq!(retail_hh_car_mesh_bucket("e_mudflap_lf"), 8);
        assert_eq!(retail_hh_car_mesh_bucket("e_sparewheel_gravel"), 9);
        assert_eq!(retail_hh_car_mesh_bucket("pc_e_premove"), 10);
        assert_eq!(retail_hh_car_mesh_bucket("PC_E_PREMOVE"), 10);
        // Case-sensitive `strstr` for `sparewheel` / `mudflap` / `_wheel_`:
        assert_eq!(retail_hh_car_mesh_bucket("e_WHEEL_tarmac_lf"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("e_MUDFLAP_lf"), 1);
        assert_eq!(retail_hh_car_mesh_bucket("e_SPAREWHEEL"), 1);
    }
}
