//! Live rally world visual systems:
//! 1. `.sgs` + `.sga` skinned interior driver/co-driver crew (`RBR!0x00466710`,
//!    `HedgeHog3D.dll!0x10007620`, `0x10066260`, `LocoMotion.dll!0x1001ea00`, `0x1001d630`).
//! 2. Stage-authored trackside marshals, photographers, spectators & wildlife hazards decoded from
//!    `.lbs` chunk `(2, 0x0e)` (`HedgeHog3D.dll!0x10059230`) + `Scripts.rbz` (`RBR!0x0043cdd0`) +
//!    `.dls` section 9 (`RBR!0x00479020`, `0x005fe890`).
//! 3. 3D stage-start digital countdown clock & red/green launch traffic light
//!    (`HedgeHog3D.dll!0x100706c0`, `0x10070b20`, `Textures/start_clock_digits.dds`).
//! 4. Tumbling 6-DOF breakable trackside prop geometry (`DynamicPropRenderItem` lit oriented boxes).
//! 5. Emissive additive radial billboard flares for car brake, reverse, tail, headlight, and start-clock lamps.
//!
//! Provenance: hedgehog3d_dll:0x10059230, hedgehog3d_dll:0x100706c0, hedgehog3d_dll:0x10070b20, hedgehog3d_dll:0x10018670, locomotion_dll:0x1001d630, locomotion_dll:0x100236a0, rbr_sse_non4gb:0x0043d0a0, rbr_sse_non4gb:0x0043d550, rbr_sse_non4gb:0x00445090, rbr_sse_non4gb:0x00445380, rbr_sse_non4gb:0x00445910, rbr_sse_non4gb:0x00466710, rbr_sse_non4gb:0x005693f0, rbr_sse_non4gb:0x005f71e0, rbr_sse_non4gb:0x005f7670, rbr_sse_non4gb:0x00601a60, rbr_sse_non4gb:0x00603fe0, rbr_sse_non4gb:0x00605100, rbr_sse_non4gb:0x00605670

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use glam::{EulerRot, Mat3, Mat4, Vec3};
use rbr_formats::dds::DdsImage;
use rbr_formats::ini::{CarLightFlareDef, CarLightKind, IniDoc};
use rbr_formats::lbs::{LbsAnimatedPlacement, LbsAnimationGroup, LbsUvAddressMode};
use rbr_formats::scripts::ScriptsIndex;
use rbr_formats::sga::SgaAnimation;
use rbr_formats::sgs::SgsCharacter;

use crate::asset_cache::{AssetCache, CachedTexture, StampedPath, global_asset_cache};
use crate::camera::Camera;
use crate::scene::{
    AnimatedCharacterInstance, BtbShaderMode, CarLightDamageState, CharacterBehaviorKind, CrewRole,
    DrawSurface, DynamicPropRenderItem, GpuVertex, LodClass, RenderLayer, SceneData,
    StartClockDisplayState, TextureAsset, VehicleLightState,
};
use crate::{RenderError, Result};

const MAX_DYNAMIC_PROP_BOXES: usize = 48;
const VERTS_PER_BOX: usize = 24;
const INDICES_PER_BOX: usize = 36;
const MAX_LIGHT_FLARES: usize = 72;
const START_CLOCK_DIGITS: usize = 8;
/// Exact UV width per glyph in `Textures/start_clock_digits.dds` (`80 / 1024 = 0.078125`,
/// verified in `HedgeHog3D.dll!0x10070b20`).
const START_CLOCK_GLYPH_U_STEP: f32 = 0.078_125;

/// Optional overrides for loading an `.sgs` skinned character into [`SceneData`].
#[derive(Debug, Clone)]
pub struct CharacterSpawnOptions<'a> {
    pub sga_rel_path: Option<&'a str>,
    pub action_sga_rel_path: Option<&'a str>,
    pub secondary_action_sga_rel_path: Option<&'a str>,
    pub world_matrix: Mat4,
    pub transform_slot: u32,
    pub crew_role: Option<CrewRole>,
    pub behavior: CharacterBehaviorKind,
    pub trigger_radius_m: f32,
    pub time_offset_s: f32,
    pub ambient_tint: [f32; 4],
    /// Optional explicit unit scale (`None` auto-detects mm `0.001` vs cm `0.01` vs m `1.0`).
    pub unit_scale_override: Option<f32>,
    /// Original `.lbs` `(2, 14)` `node_id` for `.dls` `AnimationTrigger` velocity-lead matching (`RR-13`).
    pub node_id: Option<u32>,
    /// Bypasses `125 m` CPU skinning cull and `220 m` draw cull (`LoadCharacterNoCull`).
    pub no_cull: bool,
    /// Starts hidden until activated at runtime (car-flip spectators, rescue helicopter).
    pub hidden: bool,
    /// Pre-rolled armed flag for `BirdStrike` (`1 / spawn_prob_denom` roll).
    pub birdstrike_armed: bool,
    /// Seeded windscreen UV `(u ∈ [0.1,0.9], v ∈ [0.3,0.7])` for `BirdStrike`.
    pub birdstrike_uv: [f32; 2],
    /// Optional driver-local car cabin anchors for `InteriorDriver` IK (`D4-12`).
    pub driver_anchors: Option<crate::scene::DriverRigAnchors>,
    /// True when the character's Lua `CreateCollisionMesh()` returned nonzero (`RBR!0x00440980`).
    pub create_collision_mesh: bool,
    /// Optional target Lua state from `run_*.lua` `Trigger(state, isStart)` (`RBR!0x00443d00`).
    pub trigger_next_state: Option<u32>,
}

impl Default for CharacterSpawnOptions<'_> {
    fn default() -> Self {
        Self {
            sga_rel_path: None,
            action_sga_rel_path: None,
            secondary_action_sga_rel_path: None,
            world_matrix: Mat4::IDENTITY,
            transform_slot: 0,
            crew_role: None,
            behavior: CharacterBehaviorKind::StaticLoop,
            trigger_radius_m: 0.0,
            time_offset_s: 0.0,
            ambient_tint: [1.0, 1.0, 1.0, 1.0],
            unit_scale_override: None,
            node_id: None,
            no_cull: false,
            hidden: false,
            birdstrike_armed: false,
            birdstrike_uv: [0.5, 0.5],
            driver_anchors: None,
            create_collision_mesh: false,
            trigger_next_state: None,
        }
    }
}

/// Shared asset cache for bulk-spawning trackside characters cleanly without re-reading disk.
struct CharacterAssetCache<'a> {
    tex_index: BTreeMap<String, PathBuf>,
    uploaded_tex: BTreeMap<String, usize>,
    sgs_cache: BTreeMap<String, Arc<SgsCharacter>>,
    sga_cache: BTreeMap<String, Arc<SgaAnimation>>,
    asset_cache: &'a AssetCache,
}

impl<'a> CharacterAssetCache<'a> {
    fn new(game_root: &Path, asset_cache: &'a AssetCache) -> Self {
        Self {
            tex_index: index_sgs_textures(game_root),
            uploaded_tex: BTreeMap::new(),
            sgs_cache: BTreeMap::new(),
            sga_cache: BTreeMap::new(),
            asset_cache,
        }
    }

    fn load_sgs(&mut self, game_root: &Path, rel: &str) -> Result<Arc<SgsCharacter>> {
        let key = rel.replace('\\', "/").to_ascii_lowercase();
        if let Some(cached) = self.sgs_cache.get(&key) {
            return Ok(Arc::clone(cached));
        }
        let sgs_path = resolve_rel_ci(game_root, rel).ok_or_else(|| {
            RenderError::Io(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                format!("character .sgs not found: {rel}"),
            ))
        })?;
        let sp = StampedPath::from_path(&sgs_path);
        let arc = if let Some(ref sp) = sp
            && let Some(cached) = self.asset_cache.get_sgs(sp)
        {
            cached
        } else {
            let sgs_bytes = fs::read(&sgs_path)?;
            let parsed = Arc::new(SgsCharacter::parse(&sgs_bytes)?);
            if let Some(ref sp) = sp {
                self.asset_cache.insert_sgs(sp, Arc::clone(&parsed));
            }
            parsed
        };
        self.sgs_cache.insert(key, Arc::clone(&arc));
        Ok(arc)
    }

    fn load_sga(&mut self, game_root: &Path, rel: &str) -> Option<Arc<SgaAnimation>> {
        let key = rel.replace('\\', "/").to_ascii_lowercase();
        if let Some(cached) = self.sga_cache.get(&key) {
            return Some(Arc::clone(cached));
        }
        let path = resolve_rel_ci(game_root, rel)?;
        let sp = StampedPath::from_path(&path);
        let arc = if let Some(ref sp) = sp
            && let Some(cached) = self.asset_cache.get_sga(sp)
        {
            cached
        } else {
            let bytes = fs::read(&path).ok()?;
            let parsed = Arc::new(SgaAnimation::parse(&bytes).ok()?);
            if let Some(ref sp) = sp {
                self.asset_cache.insert_sga(sp, Arc::clone(&parsed));
            }
            parsed
        };
        self.sga_cache.insert(key, Arc::clone(&arc));
        Some(arc)
    }
}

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
    let mut cache = CharacterAssetCache::new(game_root, global_asset_cache());
    load_character_cached(
        game_root,
        sgs_rel_path,
        &CharacterSpawnOptions {
            sga_rel_path,
            world_matrix,
            time_offset_s,
            ..CharacterSpawnOptions::default()
        },
        &mut cache,
        scene,
    )
}

fn load_character_cached(
    game_root: &Path,
    sgs_rel_path: &str,
    opts: &CharacterSpawnOptions<'_>,
    cache: &mut CharacterAssetCache<'_>,
    scene: &mut SceneData,
) -> Result<()> {
    let character_arc = cache.load_sgs(game_root, sgs_rel_path)?;
    let animation_arc = opts
        .sga_rel_path
        .and_then(|rel| cache.load_sga(game_root, rel));
    let action_animation_arc = opts
        .action_sga_rel_path
        .and_then(|rel| cache.load_sga(game_root, rel));
    let secondary_action_animation_arc = opts
        .secondary_action_sga_rel_path
        .and_then(|rel| cache.load_sga(game_root, rel));
    let character = (*character_arc).clone();
    let animation = animation_arc.map(|a| (*a).clone());
    let action_animation = action_animation_arc.map(|a| (*a).clone());
    let secondary_action_animation = secondary_action_animation_arc.map(|a| (*a).clone());

    // Optional sibling `<stem>_shaders.ini` (e.g. `SGS/rescuechopper_shaders.ini` `[Rotor]`
    // `OpacityChannel = true`) identifies alpha-blended `.sgs` materials cleanly.
    let sgs_shaders_ini = {
        let norm = sgs_rel_path.replace('\\', "/");
        let stem = norm
            .strip_suffix(".sgs")
            .or_else(|| norm.strip_suffix(".SGS"))
            .unwrap_or(&norm);
        let sh_rel = format!("{stem}_shaders.ini");
        resolve_rel_ci(game_root, &sh_rel)
            .and_then(|p| fs::read(p).ok())
            .map(|b| IniDoc::parse_bytes(&b))
    };

    let mut mat_tex_map: BTreeMap<String, (usize, [f32; 3], bool)> = BTreeMap::new();
    for mat in &character.materials {
        let mut tex_idx = 0usize;
        if let Some(fname) = mat.diffuse_texture() {
            let stem = Path::new(&fname.replace('\\', "/"))
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if let Some(&cached) = cache.uploaded_tex.get(&stem) {
                tex_idx = cached;
            } else if let Some(path) = cache.tex_index.get(&stem) {
                let sp = StampedPath::from_path(path);
                let dds_opt = if let Some(ref sp) = sp
                    && let Some(CachedTexture::Dds(img)) = cache.asset_cache.get_loose_texture(sp)
                {
                    Some(img)
                } else if let Ok(bytes) = fs::read(path)
                    && let Ok(dds) = DdsImage::parse(&bytes)
                {
                    let arc = Arc::new(dds);
                    if let Some(ref sp) = sp {
                        cache
                            .asset_cache
                            .insert_loose_texture(sp, CachedTexture::Dds(Arc::clone(&arc)));
                    }
                    Some(arc)
                } else {
                    None
                };
                if let Some(image) = dds_opt {
                    let idx = scene.push_texture(TextureAsset::SharedDds {
                        name: fname.to_string(),
                        image,
                    });
                    cache.uploaded_tex.insert(stem, idx);
                    tex_idx = idx;
                }
            }
        }
        let is_transparent = sgs_shaders_ini
            .as_ref()
            .and_then(|doc| doc.section(&mat.name))
            .is_some_and(|sec| sec.get_bool("OpacityChannel") == Some(true));
        mat_tex_map.insert(
            mat.name.to_ascii_lowercase(),
            (tex_idx, mat.diffuse, is_transparent),
        );
    }

    // Calibrate coordinate unit scale cleanly from raw mesh dimensions (most `.sgs` characters
    // are authored in millimeters `~1750` -> `0.001` m; small species like `bird_03.sgs` may use cm).
    let unit_scale = opts
        .unit_scale_override
        .unwrap_or_else(|| infer_sgs_unit_scale(&character, sgs_rel_path));
    let initial_pose =
        character.evaluate_pose(animation.as_ref(), opts.time_offset_s, true, unit_scale);
    let world_det = opts.world_matrix.determinant();
    let normal_mat = if world_det.is_finite() && world_det.abs() > 1e-8 {
        Mat3::from_mat4(opts.world_matrix).inverse().transpose()
    } else {
        Mat3::IDENTITY
    };
    let flip_winding = world_det.is_finite() && world_det < 0.0;
    let bounds_center = opts.world_matrix.w_axis.truncate();
    let tint = opts.ambient_tint;

    let mut mesh_slices = Vec::with_capacity(character.meshes.len());

    let char_idx = scene.animated_characters.len();

    for (mesh_idx, mesh) in character.meshes.iter().enumerate() {
        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            continue;
        }
        let posed = &initial_pose[mesh_idx];
        let vbase = scene.vertices.len() as u32;
        let mut base_verts = Vec::with_capacity(mesh.positions.len());
        let mut mesh_min = Vec3::splat(f32::INFINITY);
        let mut mesh_max = Vec3::splat(f32::NEG_INFINITY);

        for vi in 0..mesh.positions.len() {
            let wp = opts.world_matrix.transform_point3(Vec3::from(posed.positions[vi]));
            if wp.is_finite() {
                mesh_min = mesh_min.min(wp);
                mesh_max = mesh_max.max(wp);
            }
            // `M^{-T}` already reflects outward normals under negative-determinant transforms;
            // never negate a second time after triangle winding is flipped.
            let wn = normal_mat.mul_vec3(Vec3::from(posed.normals[vi]));
            let uv = mesh.uvs.get(vi).copied().unwrap_or([0.0, 0.0]);
            let v = GpuVertex {
                position: wp.to_array(),
                normal: wn.normalize_or(Vec3::Y).to_array(),
                color: tint,
                uv0: uv,
                uv1: uv,
                uv2: uv,
                uv3: uv,
                weights: [0.0, 0.0],
            };
            base_verts.push(v);
            scene.vertices.push(v);
        }
        mesh_slices.push((mesh_idx, vbase, base_verts));

        let (draw_bounds_min, draw_bounds_max, draw_center) = if opts.transform_slot == 0 {
            if mesh_min.is_finite() && mesh_max.is_finite() {
                let pad = Vec3::splat(0.45);
                let bmin = mesh_min - pad;
                let bmax = mesh_max + pad;
                (bmin, bmax, (bmin + bmax) * 0.5)
            } else {
                (
                    bounds_center - Vec3::new(1.8, 0.4, 1.8),
                    bounds_center + Vec3::new(1.8, 2.8, 1.8),
                    bounds_center,
                )
            }
        } else {
            (
                Vec3::splat(f32::INFINITY),
                Vec3::splat(f32::NEG_INFINITY),
                bounds_center,
            )
        };

        if mesh.face_blocks.is_empty() {
            let ibase = scene.indices.len() as u32;
            push_sgs_indices(&mut scene.indices, &mesh.indices, flip_winding);
            scene.draws.push(DrawSurface {
                layer: RenderLayer::Opaque,
                lod: LodClass::Always,
                bounds_center: draw_center,
                bounds_min: draw_bounds_min,
                bounds_max: draw_bounds_max,
                min_draw_dist: 0.0,
                max_draw_dist: if opts.transform_slot == 0 && !opts.no_cull {
                    220.0
                } else {
                    0.0
                },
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
                specular_color: [1.0, 1.0, 0.15],
                alpha_cutout: false,
                alpha_ref: 0.0,
                lit: true,
                is_sky: false,
                emissive_boost: 0.0,
                base_color: [0.75, 0.72, 0.68, 1.0],
                shininess: 8.0,
                transform_slot: opts.transform_slot,
                light_switch: None,
                detachable_panel: None,
                crew_role: opts.crew_role,
                // Retail `HedgeHog3D.dll!0x10015530` (`0x10015616..0x10015633`): `Driver` and
                // `CoDriver` render inside `CHH_Car::Render(car, 1)` AFTER `0x10068a40` shadow
                // quad so the car roof never self-shadows the cabin crew.
                is_player_car: opts.crew_role.is_some(),
                start_clock_lamp: None,
                animated_char_idx: Some(char_idx),
                source_prop_id: None,
                car_wear_flags: 0,
                car_view_scope: crate::scene::CarViewScope::Both,
                uv_address_u: LbsUvAddressMode::Repeat,
                uv_address_v: LbsUvAddressMode::Repeat,
                lamp_role: None,
                car_plastic_opacity: false,
                ..DrawSurface::default()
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
            let (tex0, diff, is_transparent) = mat_tex_map
                .get(&fb.material_name.to_ascii_lowercase())
                .copied()
                .unwrap_or((0, [0.75, 0.72, 0.68], false));

            let ibase = scene.indices.len() as u32;
            push_sgs_indices(
                &mut scene.indices,
                &mesh.indices[start..start + count],
                flip_winding,
            );
            scene.draws.push(DrawSurface {
                layer: if is_transparent {
                    RenderLayer::Transparent
                } else {
                    RenderLayer::Opaque
                },
                lod: LodClass::Always,
                bounds_center: draw_center,
                bounds_min: draw_bounds_min,
                bounds_max: draw_bounds_max,
                min_draw_dist: 0.0,
                max_draw_dist: if opts.transform_slot == 0 && !opts.no_cull {
                    220.0
                } else {
                    0.0
                },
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
                specular_color: [1.0, 1.0, 0.15],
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
                transform_slot: opts.transform_slot,
                light_switch: None,
                detachable_panel: None,
                crew_role: opts.crew_role,
                // Retail `HedgeHog3D.dll!0x10015530` (`0x10015616..0x10015633`): `Driver` and
                // `CoDriver` render inside `CHH_Car::Render(car, 1)` AFTER `0x10068a40` shadow
                // quad so the car roof never self-shadows the cabin crew.
                is_player_car: opts.crew_role.is_some(),
                start_clock_lamp: None,
                animated_char_idx: Some(char_idx),
                source_prop_id: None,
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

    let name = Path::new(&sgs_rel_path.replace('\\', "/"))
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("character")
        .to_string();

    scene.animated_characters.push(AnimatedCharacterInstance {
        name,
        character,
        animation,
        action_animation,
        secondary_action_animation,
        world_matrix: opts.world_matrix,
        rest_world_matrix: opts.world_matrix,
        transform_slot: opts.transform_slot,
        unit_scale,
        time_offset_s: opts.time_offset_s,
        behavior: opts.behavior,
        trigger_radius_m: opts.trigger_radius_m,
        triggered_elapsed_s: None,
        node_id: opts.node_id,
        no_cull: opts.no_cull,
        hidden: opts.hidden,
        birdstrike_stage: 0,
        birdstrike_uv: opts.birdstrike_uv,
        birdstrike_armed: opts.birdstrike_armed,
        event_elapsed_s: 0.0,
        driver_anchors: opts.driver_anchors,
        create_collision_mesh: opts.create_collision_mesh,
        trigger_next_state: opts.trigger_next_state,
        mesh_slices,
    });
    Ok(())
}

/// Auto-calibrates `.sgs` raw coordinate units by evaluating the character's rest pose at
/// `scale = 1.0` (so `skin_init_matrix` scaling on `kangaroo_01.sgs` / `sheep_01_02.sgs` and
/// centimeter authoring on `cow_01.sgs` / `deer_01.sgs` all resolve to plausible physical meters).
fn infer_sgs_unit_scale(character: &SgsCharacter, sgs_rel_path: &str) -> f32 {
    let rest_pose = character.evaluate_pose(None, 0.0, false, 1.0);
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    for pm in &rest_pose {
        for p in &pm.positions {
            let v = Vec3::from(*p);
            if v.is_finite() {
                mn = mn.min(v);
                mx = mx.max(v);
            }
        }
    }
    let (span, height) = if mn.is_finite() && mx.is_finite() {
        let ext = mx - mn;
        (ext.max_element(), ext.y.max(1e-4))
    } else {
        (1750.0, 1750.0)
    };
    let low = sgs_rel_path.to_ascii_lowercase();
    if low.contains("bird") {
        // Real rally crow/seagull wingspan ~0.65m
        if span > 10.0 {
            (0.65 / span).clamp(0.0005, 0.05)
        } else {
            0.65 / span.max(0.2)
        }
    } else if low.contains("rabbit") {
        (0.55 / span).clamp(0.00005, 1.0)
    } else if height > 500.0 {
        // Millimeter-authored humans, marshals, crew, and `kangaroo_01` (`skin_init_matrix` 10×).
        0.001
    } else if height > 40.0 {
        // Centimeter-authored wildlife (`cow_01` height ~176 cm, `deer_01`, etc.).
        0.01
    } else if height > 4.0 {
        // Decimeter-authored wildlife (`sheep_01_02` after `0.0778×` `skin_init_matrix`).
        0.1
    } else {
        1.0
    }
}

/// Loads authentic interior rally driver (`SGS/richard.sgs` + `SGA/richard.sga`) and co-driver
/// (`SGS/robert.sgs` + `SGA/robert.sga`) anchored to the car's `.sgc` `D_driver_use` &
/// `D_codriver_use` dummy nodes (`RBR!0x00466710`, `HedgeHog3D.dll!0x10007620`, `0x10066260`,
/// `LocoMotion.dll!0x1001d630`).
///
/// Provenance: rbr_sse_non4gb:0x00466710, hedgehog3d_dll:0x10007620, hedgehog3d_dll:0x10066260, locomotion_dll:0x1001d630
pub fn load_interior_crew_into_scene(
    game_root: &Path,
    dynamic_car: bool,
    static_world_from_car: Mat4,
    scene: &mut SceneData,
) -> usize {
    load_interior_crew_into_scene_with_cache(
        game_root,
        dynamic_car,
        static_world_from_car,
        scene,
        global_asset_cache(),
    )
}

/// Loads interior driver and co-driver crew characters using an explicit bounded [`AssetCache`].
pub fn load_interior_crew_into_scene_with_cache(
    game_root: &Path,
    dynamic_car: bool,
    static_world_from_car: Mat4,
    scene: &mut SceneData,
    asset_cache: &AssetCache,
) -> usize {
    let mut cache = CharacterAssetCache::new(game_root, asset_cache);
    let slot = if dynamic_car { 1 } else { 0 };
    let mut loaded = 0usize;

    let seats = [
        (
            "SGS/richard.sgs",
            "SGA/richard.sga",
            scene.car_crew_anchors.driver_node,
            CrewRole::Driver,
            CharacterBehaviorKind::InteriorDriver,
            5.0 / 30.0, // `Misc/LM_Driver.ini` Normal = frame 5
        ),
        (
            "SGS/robert.sgs",
            "SGA/robert.sga",
            scene.car_crew_anchors.codriver_node,
            CrewRole::CoDriver,
            CharacterBehaviorKind::InteriorCoDriver,
            0.0,
        ),
    ];

    for (sgs, sga, anchor_opt, role, behavior, initial_t) in seats {
        let Some(mut anchor) = anchor_opt else {
            continue;
        };
        let raw_anchor_x = anchor.w_axis.x;
        // Auto-fit `SGS/richard.sgs` (whose frame-5 neutral hand midpoint sits at
        // `(+0.005, +0.765, -0.244)` in driver-anchor space) onto the specific car's
        // `D_hand L` / `D_hand R` steering wheel rim (`LocoMotion.dll!0x1001d630`).
        if role == CrewRole::Driver
            && let (Some(hl), Some(hr)) = (
                scene.car_crew_anchors.hand_l_pos,
                scene.car_crew_anchors.hand_r_pos,
            )
        {
            let hand_mid_rel = (hl + hr) * 0.5 - anchor.w_axis.truncate();
            let richard_neutral_mid = Vec3::new(0.005, 0.765, -0.244);
            let fit_delta = (hand_mid_rel - richard_neutral_mid)
                .clamp(Vec3::splat(-0.075), Vec3::splat(0.075));
            anchor = Mat4::from_translation(fit_delta) * anchor;
        }
        // Extract driver-local cabin anchors (`D_hand R_gear`, `D_hand R_handbrake`, steering
        // wheel hub & axis, and RHD layout flag when `D_driver_use.x < -0.05` — `D4-12`).
        let driver_anchors = if role == CrewRole::Driver {
            let det = anchor.determinant();
            let inv = if det.is_finite() && det.abs() > 1e-6 {
                Some(anchor.inverse())
            } else {
                None
            };
            let (wheel_center_local_m, wheel_axis_local) = if let (Some(inv_m), Some(sw_m)) = (
                inv.filter(|_| det > 0.5),
                scene
                    .car_interior_steering_node_matrix
                    .or(scene.car_steering_node_matrix),
            ) && sw_m.determinant() > 0.5
            {
                let wc = inv_m.transform_point3(sw_m.w_axis.truncate());
                let wa = inv_m
                    .transform_vector3(sw_m.z_axis.truncate())
                    .normalize_or_zero();
                if wc.is_finite() && wa.length_squared() > 0.5 {
                    (Some(wc), Some(wa))
                } else {
                    (None, None)
                }
            } else {
                (None, None)
            };
            Some(crate::scene::DriverRigAnchors {
                is_rhd: raw_anchor_x < -0.05,
                gear_pos_local_m: inv.and_then(|inv_m| {
                    scene
                        .car_crew_anchors
                        .hand_r_gear_pos
                        .map(|p| inv_m.transform_point3(p))
                        .filter(|p| p.is_finite())
                }),
                handbrake_pos_local_m: inv.and_then(|inv_m| {
                    scene
                        .car_crew_anchors
                        .hand_r_handbrake_pos
                        .map(|p| inv_m.transform_point3(p))
                        .filter(|p| p.is_finite())
                }),
                wheel_center_local_m,
                wheel_axis_local,
            })
        } else {
            None
        };
        let world_matrix = if dynamic_car {
            anchor
        } else {
            static_world_from_car * anchor
        };
        let opts = CharacterSpawnOptions {
            sga_rel_path: Some(sga),
            action_sga_rel_path: None,
            world_matrix,
            transform_slot: slot,
            crew_role: Some(role),
            behavior,
            trigger_radius_m: 0.0,
            time_offset_s: initial_t,
            ambient_tint: [0.95, 0.95, 0.95, 1.0],
            unit_scale_override: None,
            node_id: None,
            driver_anchors,
            ..CharacterSpawnOptions::default()
        };
        if load_character_cached(game_root, sgs, &opts, &mut cache, scene).is_ok() {
            loaded += 1;
        }
    }
    loaded
}

/// Spawns authentic stage-authored trackside marshals, photographers/media, spectators, and
/// wildlife hazards decoded from `.lbs` chunk `(2, 0x0e)` (`HedgeHog3D.dll!0x10059230`) +
/// `Scripts.rbz` (`RBR!0x0043cdd0`), falling back to start-line marshals/spectators for stages
/// without chunk `(2, 0x0e)` (such as BTB/RX stages).
///
/// Provenance: hedgehog3d_dll:0x10059230, rbr_sse_non4gb:0x0043cdd0, rbr_sse_non4gb:0x00479020
pub fn spawn_stage_start_marshals<F>(
    game_root: &Path,
    scene: &mut SceneData,
    ground_y_at: F,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    spawn_stage_start_marshals_with_cache(game_root, scene, ground_y_at, global_asset_cache())
}

/// Spawns stage-authored trackside marshals/spectators/wildlife using an explicit [`AssetCache`].
pub fn spawn_stage_start_marshals_with_cache<F>(
    game_root: &Path,
    scene: &mut SceneData,
    ground_y_at: F,
    asset_cache: &AssetCache,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    spawn_stage_start_marshals_with_options(game_root, scene, ground_y_at, asset_cache, false)
}

/// Spawns stage-authored trackside actors plus living-world set-pieces (`CarFlipSpectator`,
/// `RescueHelicopter`), optionally enabling Rally School Perfect-medal (`medal == 4`,
/// `RBR!0x00569c42`) `redbull_0..4` celebration actors (`LOAD_REDBULL_BURNS/PLAYER/CAN*`).
pub fn spawn_stage_start_marshals_with_options<F>(
    game_root: &Path,
    scene: &mut SceneData,
    mut ground_y_at: F,
    asset_cache: &AssetCache,
    allow_redbull_celebration: bool,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    let lbs_spawned = spawn_lbs_animated_world_filtered(
        game_root,
        scene,
        &mut ground_y_at,
        asset_cache,
        false,
        allow_redbull_celebration,
    );
    let mut spawned = if lbs_spawned > 0 {
        lbs_spawned
    } else {
        // Graceful fallback for BTB/RX stages lacking `.lbs` chunk `(2, 0x0e)`.
        let pose = scene.start_pose;
        let fwd = Vec3::new(pose.forward.x, 0.0, pose.forward.z).normalize_or(Vec3::Z);
        let right = Vec3::Y.cross(fwd).normalize_or(Vec3::X);

        let specs: [(&str, &str, f32, f32, f32, f32); 3] = [
            ("SGS/ar_marshal_00.sgs", "SGA/anim_countdown.sga", 4.2, -2.7, 1.0, 0.0),
            ("SGS/br_spectator_00.sgs", "SGA/anim_left_idle.sga", 9.5, 3.6, -1.0, 1.3),
            ("SGS/br_spectator_01.sgs", "SGA/anim_right_take_picture.sga", 14.0, -3.8, 1.0, 2.7),
        ];

        let mut cache = CharacterAssetCache::new(game_root, asset_cache);
        let mut count = 0usize;
        for (sgs, sga, fwd_off, right_off, face_sign, phase) in specs {
            let base_pos = pose.position + fwd * fwd_off + right * right_off;
            let y = ground_y_at(base_pos.x, base_pos.z, pose.position.y);
            let pos = Vec3::new(base_pos.x, y, base_pos.z);

            let look = (right * face_sign - fwd * 0.35).normalize_or(right);
            let char_right = Vec3::Y.cross(look).normalize_or(fwd);
            let world_mat = Mat4::from_cols(
                char_right.extend(0.0),
                Vec3::Y.extend(0.0),
                look.extend(0.0),
                pos.extend(1.0),
            );
            let opts = CharacterSpawnOptions {
                sga_rel_path: Some(sga),
                world_matrix: world_mat,
                time_offset_s: if count == 0 { 0.0 } else { phase },
                behavior: if count == 0 {
                    CharacterBehaviorKind::StartMarshal
                } else {
                    CharacterBehaviorKind::StaticLoop
                },
                ..CharacterSpawnOptions::default()
            };
            if load_character_cached(game_root, sgs, &opts, &mut cache, scene).is_ok() {
                count += 1;
            }
        }
        count
    };

    // Preload hidden Stage A retail living-world set-piece actors (`RBR!0x00445380` car-flip
    // regional spectators + `RBR!0x0049bc90` rescue helicopter) so activation is zero-hitch.
    spawned += preload_living_world_setpieces(game_root, scene, asset_cache);
    spawned
}

/// Spawns retail 3D backdrop scene actors (`frontend` Burns/Reid/Player, `service` mechanics,
/// `prize` Burns Armani/prizegirl/podium crew from `.lbs` `(2, 14)`) while skipping driving
/// set-pieces (`RescueHelicopter`, `CarFlipSpectator`) and BTB fallback marshals.
pub fn spawn_backdrop_scene_actors_with_cache<F>(
    game_root: &Path,
    scene: &mut SceneData,
    mut ground_y_at: F,
    asset_cache: &AssetCache,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    spawn_lbs_animated_world_filtered(
        game_root,
        scene,
        &mut ground_y_at,
        asset_cache,
        true,
        false,
    )
}

/// Preloads the 5 hidden regional car-flip spectators (`load_car_flip1..5.lua`, skipping retail
/// frontend/Rally School track IDs `{4, 68, 69, 72..=89}` per `RBR!0x00445380`) and the hidden
/// Rescue Helicopter (`load_rescuechopper.lua`, `SGS/rescuechopper.sgs`, `scale = 1.0`,
/// `no_cull = true`) so activating them during a run requires zero mid-frame GPU buffer rebuilds.
fn preload_living_world_setpieces(
    game_root: &Path,
    scene: &mut SceneData,
    asset_cache: &AssetCache,
) -> usize {
    let scripts = ScriptsIndex::load(game_root);
    if scripts.is_empty() {
        return 0;
    }
    let region = scene.stage_region.clone();
    let mut cache = CharacterAssetCache::new(game_root, asset_cache);
    let mut added = 0usize;

    // 1. Car-flip regional spectators (`anim_flip_car_01..05.sga`).
    let skip_car_flip = scene
        .stage_track_id
        .is_some_and(|id| matches!(id, 4 | 68 | 69 | 72..=89));
    if !skip_car_flip {
        let anchor = Mat4::from_translation(scene.start_pose.position);
        for slot in 0u8..5 {
            let script_name = format!("load_car_flip{}.lua", slot + 1);
            let Some(spec) = scripts.resolve_character_script(&region, &script_name) else {
                continue;
            };
            let sgs_choice = &spec.sgs_candidates[(slot as usize) % spec.sgs_candidates.len()];
            let flip_sga = format!("SGA/anim_flip_car_0{}.sga", slot + 1);
            let opts = CharacterSpawnOptions {
                sga_rel_path: spec.end_sga.as_deref().or(Some(flip_sga.as_str())),
                action_sga_rel_path: spec.action_sga.as_deref().or(Some(flip_sga.as_str())),
                world_matrix: anchor,
                transform_slot: 0,
                crew_role: None,
                behavior: CharacterBehaviorKind::CarFlipSpectator { slot },
                trigger_radius_m: 0.0,
                time_offset_s: 0.0,
                ambient_tint: [1.0; 4],
                unit_scale_override: Some(0.001),
                node_id: None,
                no_cull: false,
                hidden: true,
                birdstrike_armed: false,
                birdstrike_uv: [0.5, 0.5],
                secondary_action_sga_rel_path: None,
                driver_anchors: None,
                create_collision_mesh: false,
                trigger_next_state: None,
            };
            if load_character_cached(game_root, sgs_choice, &opts, &mut cache, scene).is_ok() {
                added += 1;
            }
        }
    }

    // 2. Rescue Helicopter (`SGS/rescuechopper.sgs` + `fly_in` / `takeoff` / `idle`, `no_cull = true`).
    if let Some(heli_spec) = scripts.resolve_character_script(&region, "load_rescuechopper.lua")
        && let Some(sgs_choice) = heli_spec.sgs_candidates.first()
    {
        let opts = CharacterSpawnOptions {
            sga_rel_path: heli_spec.idle_sga.as_deref().or(Some("SGA/rescuechopper.sga")),
            action_sga_rel_path: heli_spec
                .action_sga
                .as_deref()
                .or(Some("SGA/rescuechopper_fly_in.sga")),
            secondary_action_sga_rel_path: heli_spec
                .extra_action_sgas
                .first()
                .map(String::as_str)
                .or(Some("SGA/rescuechopper_takeoff.sga")),
            world_matrix: Mat4::from_translation(scene.start_pose.position + Vec3::Y * 10.0),
            transform_slot: 0,
            crew_role: None,
            behavior: CharacterBehaviorKind::RescueHelicopter,
            trigger_radius_m: 0.0,
            time_offset_s: 0.0,
            ambient_tint: [1.0; 4],
            unit_scale_override: Some(1.0),
            node_id: None,
            no_cull: true,
            hidden: true,
            birdstrike_armed: false,
            birdstrike_uv: [0.5, 0.5],
            driver_anchors: None,
            create_collision_mesh: false,
            trigger_next_state: None,
        };
        if load_character_cached(game_root, sgs_choice, &opts, &mut cache, scene).is_ok() {
            added += 1;
        }
    }

    added
}

fn spawn_lbs_animated_world_filtered<F>(
    game_root: &Path,
    scene: &mut SceneData,
    ground_y_at: &mut F,
    asset_cache: &AssetCache,
    include_backdrop_actors: bool,
    allow_redbull_arches: bool,
) -> usize
where
    F: FnMut(f32, f32, f32) -> f32,
{
    if scene.stage_animated_placements.is_empty() {
        return 0;
    }
    let scripts_rbz = game_root.join("Scripts.rbz");
    let scripts_sp = StampedPath::from_path(&scripts_rbz);
    let scripts: Arc<ScriptsIndex> = if let Some(ref sp) = scripts_sp
        && let Some(cached) = asset_cache.get_scripts_index(sp)
    {
        cached
    } else {
        let loaded = Arc::new(ScriptsIndex::load(game_root));
        if let Some(ref sp) = scripts_sp
            && !loaded.is_empty()
        {
            asset_cache.insert_scripts_index(sp, Arc::clone(&loaded));
        }
        loaded
    };
    if scripts.is_empty() {
        return 0;
    }
    let placements = scene.stage_animated_placements.clone();
    let anim_groups: BTreeMap<u32, LbsAnimationGroup> = scene
        .stage_animation_groups
        .iter()
        .cloned()
        .map(|g| (g.group_id, g))
        .collect();
    let region = scene.stage_region.clone();
    let start_pos = scene.start_pose.position;

    // `RR-13`: Roll `.lbs` `(2, 15)` `LbsAnimationGroup` random trigger groups deterministically
    // within `[min_active, max_active]` (`HedgeHog3D.dll!0x10059690`) and keep ALL surviving
    // `(2, 14)` trackside actors along the entire stage instead of truncating at a static 44 cap.
    // Runtime GPU skinning in `Renderer::update_animated_characters` streams only actors within
    // camera proximity (`<= 125 m`).
    let mut ungrouped_valid: Vec<usize> = Vec::new();
    let mut grouped_members: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (i, pl) in placements.iter().enumerate() {
        let p = Vec3::from(pl.position);
        if !p.is_finite() || p.length() > 50_000.0 {
            continue;
        }
        let base = pl.load_script_basename();
        let is_backdrop_actor =
            base.contains("frontend") || base.contains("prize") || base.contains("mechanic");
        if is_backdrop_actor && !include_backdrop_actors {
            continue;
        }
        if base.contains("redbull") && !allow_redbull_arches {
            continue;
        }
        if pl.group_id != 0 && anim_groups.contains_key(&pl.group_id) {
            grouped_members.entry(pl.group_id).or_default().push(i);
        } else {
            ungrouped_valid.push(i);
        }
    }

    let mut active_indices: Vec<usize> = ungrouped_valid;
    for (gid, mut members) in grouped_members {
        let Some(grp) = anim_groups.get(&gid) else {
            continue;
        };
        if grp.max_active == 0 {
            // Retail non-random groups (`start_race`, `end_race`, `marshal_*`, `birdstrike`) encode
            // `min_active == 0, max_active == 0` and always spawn every member (`RR-13`).
            active_indices.extend(members);
            continue;
        }
        let lo = (grp.min_active as usize).min(members.len());
        let hi = (grp.max_active as usize).clamp(lo, members.len());
        let span = hi.saturating_sub(lo);
        // Deterministic FNV-style mix over group_id + member count so stages roll reproducibly.
        let mut h = gid.wrapping_mul(0x9e37_79b9) ^ (members.len() as u32).wrapping_mul(0x85eb_ca6b);
        h ^= h >> 16;
        let target_n = if span == 0 {
            lo
        } else {
            lo + (h as usize) % (span + 1)
        };
        // Deterministic shuffle by `(node_id ^ h)` before selecting `target_n` members.
        members.sort_by_key(|&idx| {
            placements[idx]
                .node_id
                .wrapping_mul(0x27d4_eb2d)
                ^ h
        });
        active_indices.extend(members.into_iter().take(target_n));
    }

    // Prioritize start-line marshals & ground wildlife hazards first, then retain all remaining
    // trackside spectators/marshals up to a generous 320-actor ceiling (covering every shipped stage).
    active_indices.sort_by(|&a, &b| {
        let rank = |idx: usize| -> (u8, u32) {
            let pl = &placements[idx];
            let base = pl.load_script_basename();
            let d = Vec3::from(pl.position).distance(start_pos);
            let tier = if base.contains("start_race") || d <= 90.0 {
                0
            } else if is_wildlife_script(&base) && !base.contains("bird") {
                1
            } else if base.contains("birdstrike") {
                2
            } else if !base.contains("bird") {
                3
            } else {
                4
            };
            (tier, (d.clamp(0.0, 50_000.0) * 10.0) as u32)
        };
        rank(a).cmp(&rank(b))
    });
    const MAX_STAGE_ACTORS: usize = 320;
    active_indices.truncate(MAX_STAGE_ACTORS);
    let chosen_indices = active_indices;

    let mut cache = CharacterAssetCache::new(game_root, asset_cache);
    let mut spawned = 0usize;

    for (order, &idx) in chosen_indices.iter().enumerate() {
        let pl: &LbsAnimatedPlacement = &placements[idx];
        let base = pl.load_script_basename();
        let Some(spec) = scripts.resolve_character_script(&region, &base) else {
            continue;
        };
        let sgs_choice = &spec.sgs_candidates[(pl.node_id as usize) % spec.sgs_candidates.len()];

        let is_birdstrike = base.contains("birdstrike");
        let is_bird = base.contains("bird") || sgs_choice.to_ascii_lowercase().contains("bird");
        let is_wild = is_wildlife_script(&base);
        let is_start = base.contains("start_race") || pl.name.to_ascii_lowercase().contains("start");

        // Use authored Y directly for elevated birds/rooftops; gently validate terrain height
        // for ground-dwelling marshals/spectators if authored Y drifted far from collision mesh.
        let mut pos = Vec3::from(pl.position);
        if !is_bird {
            let gy = ground_y_at(pos.x, pos.z, pos.y);
            if (gy - pos.y).abs() < 1.25 {
                pos.y = gy;
            }
        }
        let san_angle = |deg: f32| if deg.is_finite() { deg.to_radians() } else { 0.0 };
        let san_scale = |s: f32| if s.is_finite() { s.clamp(0.5, 2.0) } else { 1.0 };
        let pitch = san_angle(pl.euler_deg[0]);
        let yaw = san_angle(pl.euler_deg[1]);
        let roll = san_angle(pl.euler_deg[2]);
        let scl = Vec3::new(
            san_scale(pl.scale[0]),
            san_scale(pl.scale[1]),
            san_scale(pl.scale[2]),
        );
        let world_mat =
            Mat4::from_scale_rotation_translation(scl, glam::Quat::from_euler(EulerRot::YXZ, yaw, pitch, roll), pos);

        let behavior = if is_start {
            CharacterBehaviorKind::StartMarshal
        } else if is_birdstrike {
            CharacterBehaviorKind::BirdStrike {
                spawn_prob_denom: spec.spawn_prob_denom.max(1),
                placement_idx: order as u32,
            }
        } else if is_wild {
            CharacterBehaviorKind::WildlifeHazard
        } else if spec.action_sga.is_some() {
            CharacterBehaviorKind::TracksideReactive
        } else {
            CharacterBehaviorKind::StaticLoop
        };
        let trigger_radius = match behavior {
            CharacterBehaviorKind::BirdStrike { .. } => 45.0,
            CharacterBehaviorKind::WildlifeHazard => 58.0,
            CharacterBehaviorKind::TracksideReactive => 42.0,
            _ => 0.0,
        };
        let idle_sga = spec
            .idle_sga
            .as_deref()
            .or(spec.action_sga.as_deref())
            .or(spec.end_sga.as_deref());
        let action_sga = if matches!(
            behavior,
            CharacterBehaviorKind::TracksideReactive
                | CharacterBehaviorKind::WildlifeHazard
                | CharacterBehaviorKind::BirdStrike { .. }
        ) {
            spec.action_sga.as_deref()
        } else {
            None
        };
        let secondary_action_sga = if matches!(behavior, CharacterBehaviorKind::BirdStrike { .. }) {
            spec.extra_action_sgas.first().map(String::as_str)
        } else {
            None
        };

        // Deterministic stage + placement seed for Stage A birdstrike spawn roll (`1 / denom`)
        // and windscreen impact UV (`x ∈ [0.1, 0.9], y ∈ [0.3, 0.7]`, `RBR!0x005f71e0`).
        let seed_hash = {
            let mut h = pl.node_id.wrapping_mul(0x9e37_79b9)
                ^ (order as u32).wrapping_mul(0x85eb_ca6b)
                ^ scene.stage_track_id.unwrap_or(0).wrapping_mul(0xc2b2_ae35);
            h ^= h >> 16;
            h = h.wrapping_mul(0x7feb_352d);
            h ^ (h >> 15)
        };
        let denom = spec.spawn_prob_denom.max(1);
        let birdstrike_armed = is_birdstrike && (seed_hash % denom == 0);
        let u_frac = ((seed_hash & 0xFFFF) as f32) / 65535.0;
        let v_frac = (((seed_hash >> 16) & 0xFFFF) as f32) / 65535.0;
        let birdstrike_uv = [0.1 + 0.8 * u_frac, 0.3 + 0.4 * v_frac];

        let opts = CharacterSpawnOptions {
            sga_rel_path: idle_sga,
            action_sga_rel_path: action_sga,
            secondary_action_sga_rel_path: secondary_action_sga,
            world_matrix: world_mat,
            transform_slot: 0,
            crew_role: None,
            behavior,
            trigger_radius_m: trigger_radius,
            time_offset_s: if is_start || is_birdstrike {
                0.0
            } else {
                (order as f32 * 0.73) % 4.0
            },
            ambient_tint: pl.ambient_rgba_f32(),
            unit_scale_override: if is_birdstrike { Some(0.01) } else { None },
            node_id: Some(pl.node_id),
            no_cull: spec.no_cull,
            hidden: is_birdstrike,
            birdstrike_armed,
            birdstrike_uv,
            driver_anchors: None,
            create_collision_mesh: spec.create_collision_mesh,
            trigger_next_state: spec.trigger_next_state,
        };
        if load_character_cached(game_root, sgs_choice, &opts, &mut cache, scene).is_ok() {
            spawned += 1;
        }
    }

    spawned
}

fn is_wildlife_script(base_lower: &str) -> bool {
    base_lower.contains("deer")
        || base_lower.contains("moose")
        || base_lower.contains("cow")
        || base_lower.contains("kangaroo")
        || base_lower.contains("rabbit")
        || base_lower.contains("sheep")
        || base_lower.contains("bird")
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
        let Some(dir) = rbr_formats::vfs::resolve_path_ci(game_root, rel) else {
            continue;
        };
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

// ---- GPU Dynamic Tumbling Props + 3D Stage-Start Digital Clock + Emissive Light Flares ----

const DROP_SHADOW_COLS: usize = 5;
const DROP_SHADOW_ROWS: usize = 9;
const DROP_SHADOW_VERTS: usize = DROP_SHADOW_COLS * DROP_SHADOW_ROWS;
const DROP_SHADOW_INDICES: usize = (DROP_SHADOW_COLS - 1) * (DROP_SHADOW_ROWS - 1) * 6;

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct FlareVertex {
    position: [f32; 3],
    uv: [f32; 2],
    color: [f32; 4],
    /// `0.0 = Textures/flare/sunflare02.dds` (car/start-clock flares), `1.0 = Textures/reflection_flare.tga` (wet-road streaks).
    tex_kind: f32,
}

impl FlareVertex {
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x2,
            2 => Float32x4,
            3 => Float32,
        ],
    };
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
struct DropShadowVertex {
    position: [f32; 3],
    uv: [f32; 2],
    alpha: f32,
}

impl DropShadowVertex {
    const LAYOUT: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &wgpu::vertex_attr_array![
            0 => Float32x3,
            1 => Float32x2,
            2 => Float32,
        ],
    };
}

const FLARE_SHADER_WGSL: &str = r#"
struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    shadow_view_proj: mat4x4<f32>,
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
    car_wear_mud: vec4<f32>,
    car_window_cracks: vec4<f32>,
    env_params: vec4<f32>,
    models: array<mat4x4<f32>, 64>,
    cam_fwd: vec4<f32>,
    scatter_sun_c41: vec4<f32>,
    scatter_sun_c55: vec4<f32>,
    scatter_terr_c56: vec4<f32>,
    scatter_beta_dr_c59: vec4<f32>,
    scatter_beta_dm_c60: vec4<f32>,
    scatter_brm_c61: vec4<f32>,
    scatter_hg_c63: vec4<f32>,
    retail_fog_color: vec4<f32>,
    retail_fog_params: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;

@group(1) @binding(0)
var sunflare_tex: texture_2d<f32>;
@group(1) @binding(1)
var refl_flare_tex: texture_2d<f32>;
@group(1) @binding(2)
var flare_sampler: sampler;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) tex_kind: f32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec4<f32>,
    @location(2) tex_kind: f32,
    @location(3) world_pos: vec3<f32>,
};

@vertex
fn vs_flare(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.uv = in.uv;
    out.color = in.color;
    out.tex_kind = in.tex_kind;
    out.world_pos = in.position;
    return out;
}

fn linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

fn encode_if_non_srgb(rgb_in: vec3<f32>) -> vec3<f32> {
    let rgb = clamp(rgb_in, vec3<f32>(0.0), vec3<f32>(1.0));
    if (frame.sun_dir.w > 0.5) {
        return vec3<f32>(
            linear_to_srgb_1d(rgb.r),
            linear_to_srgb_1d(rgb.g),
            linear_to_srgb_1d(rgb.b),
        );
    }
    return rgb;
}

// Retail linear fog transmittance (`HedgeHog3D.dll!0x10014710`, `0x1009024c`):
// attenuates additive car light flares cleanly toward 0 in dense stage fog without grey boxes.
fn eval_flare_fog_factor(world_pos: vec3<f32>) -> f32 {
    let dist = length(world_pos - frame.eye_pos.xyz);
    if (frame.retail_fog_params.w > 0.5) {
        let fog_start = frame.retail_fog_color.w;
        let fog_end = frame.retail_fog_params.x;
        let span = fog_end - fog_start;
        if (abs(span) <= 1e-4) {
            return 0.0;
        }
        return clamp((fog_end - dist) / span, 0.0, 1.0);
    }
    if (frame.fog_params.y > 0.0001) {
        let fog_start = frame.fog_color.w;
        let fog_end = frame.fog_params.x;
        let span = fog_end - fog_start;
        if (span > 1e-4) {
            let t = clamp((dist - fog_start) / span, 0.0, 1.0) * clamp(frame.fog_params.y, 0.0, 1.0);
            return clamp(1.0 - t, 0.0, 1.0);
        }
    }
    return 1.0;
}

@fragment
fn fs_flare(in: VsOut) -> @location(0) vec4<f32> {
    let s_sun = textureSample(sunflare_tex, flare_sampler, in.uv);
    let s_ref = textureSample(refl_flare_tex, flare_sampler, in.uv);
    let fog_f = eval_flare_fog_factor(in.world_pos);
    // Decode sRGB flare vertex colours to linear before modulating sRGB-sampled textures (`Audit C M9a`).
    let lin_col = pow(max(in.color.rgb, vec3<f32>(0.0)), vec3<f32>(2.2));
    if (in.tex_kind >= 0.5) {
        // Retail `Textures/reflection_flare.tga` (`HedgeHog3D.dll!0x10018670`):
        // white RGB + downward-tapering alpha streak.
        let a = s_ref.a * in.color.a * fog_f;
        let rgb = encode_if_non_srgb(lin_col * s_ref.rgb * a);
        return vec4<f32>(rgb, clamp(a, 0.0, 1.0));
    }
    // Retail `HedgeHog3D.dll!0x10017b43..0x10017b6f` (`InitLights`, `A5-R4-2`):
    // `ALPHAOP = MODULATE(TEX, DIFFUSE)` + `SRCALPHA/ONE`. Multiplying `s_sun.a` cleanly masks
    // alpha-shaped per-car `Cars/*/Textures/Light*` flares (`116/123` have bright RGB to corners
    // with falloff strictly in alpha) while preserving `sunflare02.dds` (`A = 255` everywhere).
    let rgb_lin = lin_col * s_sun.rgb * s_sun.a * in.color.a * fog_f;
    let peak = max(rgb_lin.r, max(rgb_lin.g, rgb_lin.b));
    return vec4<f32>(encode_if_non_srgb(rgb_lin), clamp(peak, 0.0, 1.0));
}
"#;

const DROP_SHADOW_SHADER_WGSL: &str = r#"
struct FrameUniform {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    shadow_view_proj: mat4x4<f32>,
    eye_pos: vec4<f32>,
    sun_dir: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> frame: FrameUniform;

@group(1) @binding(0)
var drop_shadow_tex: texture_2d<f32>;
@group(1) @binding(1)
var drop_shadow_sampler: sampler;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) alpha: f32,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) alpha: f32,
};

@vertex
fn vs_drop_shadow(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.uv = in.uv;
    out.alpha = in.alpha;
    return out;
}

fn ds_linear_to_srgb_1d(c: f32) -> f32 {
    let x = clamp(c, 0.0, 1.0);
    return select(1.055 * pow(max(x, 1e-6), 1.0 / 2.4) - 0.055, 12.92 * x, x <= 0.0031308);
}

@fragment
fn fs_drop_shadow(in: VsOut) -> @location(0) vec4<f32> {
    let s = textureSample(drop_shadow_tex, drop_shadow_sampler, in.uv);
    let a = clamp(s.a * in.alpha, 0.0, 1.0);
    if (a <= 0.002) {
        discard;
    }
    var rgb = clamp(s.rgb, vec3<f32>(0.0), vec3<f32>(1.0));
    if (frame.sun_dir.w > 0.5) {
        rgb = vec3<f32>(
            ds_linear_to_srgb_1d(rgb.r),
            ds_linear_to_srgb_1d(rgb.g),
            ds_linear_to_srgb_1d(rgb.b),
        );
    }
    return vec4<f32>(rgb, a);
}
"#;

/// GPU sub-renderer managing dynamic tumbling breakable props, the 3D stage-start digital
/// countdown clock (`HedgeHog3D.dll!0x100706c0`, `0x10070b20`), retail `Textures/car_dpshad2.tga`
/// under-car ground-conforming drop shadow (`RBR!0x00601a60`, `0x00603fe0`, `0x00605670`), and textured additive
/// car / start-clock / wet-road reflection light flares (`sunflare02.dds` & `reflection_flare.tga`).
pub(crate) struct LiveWorldRenderer {
    // Dynamic tumbling boxes rendered via main `opaque_pipeline`
    prop_vb: wgpu::Buffer,
    prop_ib: wgpu::Buffer,
    prop_draw_bg: wgpu::BindGroup,
    prop_verts_cpu: Vec<GpuVertex>,
    active_prop_indices: u32,

    // 3D Stage-Start Digital Clock (`Textures/start_clock_digits.dds`, 8 quads = 32 verts / 48 inds)
    clock_vb: wgpu::Buffer,
    clock_ib: wgpu::Buffer,
    clock_draw_bg: wgpu::BindGroup,
    clock_tex_bg: wgpu::BindGroup,
    clock_verts_cpu: Vec<GpuVertex>,
    clock_active: bool,
    last_clock_key: Option<([u32; 16], StartClockDisplayState)>,
    clock_shipped_dds_loaded: bool,

    // Textured emissive car, start-clock & wet-road reflection flares (`sunflare02.dds` + per-car
    // `Light*.{tga,dds}` `HedgeHog3D.dll!0x10015f9b` + `reflection_flare.tga`).
    flare_tex_bgl: wgpu::BindGroupLayout,
    flare_sampler: wgpu::Sampler,
    flare_tex_bg: wgpu::BindGroup,
    car_flare_tex_bgs: Vec<(String, wgpu::BindGroup)>,
    flare_batches: Vec<(usize, std::ops::Range<u32>)>,
    car_flare_fades: Vec<Option<f32>>,
    flare_pipeline: wgpu::RenderPipeline,
    flare_vb: wgpu::Buffer,
    flare_ib: wgpu::Buffer,
    flare_verts_cpu: Vec<FlareVertex>,
    active_flare_indices: u32,
    sunflare_dds_loaded: bool,
    refl_flare_tga_loaded: bool,

    // Retail ground-conforming under-car drop shadow (`Textures/car_dpshad2.tga`, `RBR!0x00601a60`, `0x00603fe0`, `0x00605670`)
    drop_shadow_tex_bgl: wgpu::BindGroupLayout,
    drop_shadow_tex_bg: wgpu::BindGroup,
    drop_shadow_pipeline: wgpu::RenderPipeline,
    drop_shadow_vb: wgpu::Buffer,
    drop_shadow_ib: wgpu::Buffer,
    drop_shadow_verts_cpu: Vec<DropShadowVertex>,
    drop_shadow_active: bool,
    drop_shadow_tga_loaded: bool,
}

/// Computes the `[0.0, 1.0]` intensity attenuation factor for a car light flare given
/// `[left_headlight_damage, right_headlight_damage]` (each `0.0` intact .. `1.0` smashed).
///
/// Non-headlight flares (`Brake`, `Reverse`, `Taillight`) are unaffected (`1.0`). Headlight side
/// follows `.sgc` car-local conventions (`_lf` / `+X` = left, `_rf` / `-X` = right; centered
/// generic lamps average both sides).
#[must_use]
pub(crate) fn headlight_flare_damage_scale(
    flare: &CarLightFlareDef,
    headlight_damage: [f32; 2],
) -> f32 {
    if flare.kind != CarLightKind::Headlight {
        return 1.0;
    }
    let dmg_l = if headlight_damage[0].is_finite() {
        headlight_damage[0].clamp(0.0, 1.0)
    } else {
        0.0
    };
    let dmg_r = if headlight_damage[1].is_finite() {
        headlight_damage[1].clamp(0.0, 1.0)
    } else {
        0.0
    };
    let dmg = if contains_ascii_ci(flare.car_part.as_bytes(), b"_lf") {
        dmg_l
    } else if contains_ascii_ci(flare.car_part.as_bytes(), b"_rf") {
        dmg_r
    } else if flare.pos[0] > 0.05 {
        dmg_l
    } else if flare.pos[0] < -0.05 {
        dmg_r
    } else {
        0.5 * (dmg_l + dmg_r)
    };
    (1.0 - dmg).clamp(0.0, 1.0)
}

#[inline]
pub(crate) fn contains_ascii_ci(haystack: &[u8], needle_lower: &[u8]) -> bool {
    if needle_lower.is_empty() || haystack.len() < needle_lower.len() {
        return false;
    }
    haystack
        .windows(needle_lower.len())
        .any(|w| w.iter().zip(needle_lower).all(|(a, b)| a.to_ascii_lowercase() == *b))
}

impl LiveWorldRenderer {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        shadow_frame_bgl: &wgpu::BindGroupLayout,
        draw_bgl: &wgpu::BindGroupLayout,
        tex_bgl: &wgpu::BindGroupLayout,
        sampler: &wgpu::Sampler,
        white_view: &wgpu::TextureView,
        color_format: wgpu::TextureFormat,
        depth_stencil_format: wgpu::TextureFormat,
        sample_count: u32,
        draw_uniform_bytes: &[u8],
        clock_draw_uniform_bytes: &[u8],
        game_root: Option<&Path>,
    ) -> Self {
        let prop_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("live_world_prop_vb"),
            size: (MAX_DYNAMIC_PROP_BOXES * VERTS_PER_BOX * std::mem::size_of::<GpuVertex>())
                as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut static_prop_idx = Vec::with_capacity(MAX_DYNAMIC_PROP_BOXES * INDICES_PER_BOX);
        for box_i in 0..MAX_DYNAMIC_PROP_BOXES as u32 {
            let box_base = box_i * VERTS_PER_BOX as u32;
            for face_i in 0..6u32 {
                let fb = box_base + face_i * 4;
                static_prop_idx.extend_from_slice(&[fb, fb + 1, fb + 2, fb, fb + 2, fb + 3]);
            }
        }
        let prop_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("live_world_prop_ib"),
            size: (static_prop_idx.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        prop_ib
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped prop IB")
            .copy_from_slice(bytemuck::cast_slice(&static_prop_idx));
        prop_ib.unmap();

        let make_draw_bg = |label: &str, bytes: &[u8]| -> wgpu::BindGroup {
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: bytes.len().max(256) as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: true,
            });
            {
                let mut view = buf.slice(..).get_mapped_range_mut().expect("mapped draw UBO");
                view.slice(..bytes.len()).copy_from_slice(bytes);
            }
            buf.unmap();
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: draw_bgl,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &buf,
                        offset: 0,
                        size: wgpu::BufferSize::new(bytes.len() as u64),
                    }),
                }],
            })
        };

        let prop_draw_bg = make_draw_bg("live_world_prop_draw_bg", draw_uniform_bytes);
        let clock_draw_bg = make_draw_bg("start_clock_draw_bg", clock_draw_uniform_bytes);

        // Load `Textures/start_clock_digits.dds` (1024×128 DXT3) or procedural 7-segment fallback,
        // respecting the device's `max_texture_dimension_2d` limit.
        let max_dim = device.limits().max_texture_dimension_2d.max(1);
        let (clock_rgba, cw, ch, clock_shipped_dds_loaded) =
            load_start_clock_digits_rgba(game_root, max_dim);
        let clock_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("start_clock_digits_tex"),
            size: wgpu::Extent3d {
                width: cw,
                height: ch,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &clock_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &clock_rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cw * 4),
                rows_per_image: Some(ch),
            },
            wgpu::Extent3d {
                width: cw,
                height: ch,
                depth_or_array_layers: 1,
            },
        );
        let clock_view = clock_tex.create_view(&wgpu::TextureViewDescriptor::default());
        let clock_tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("start_clock_tex_bg"),
            layout: tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&clock_view),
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

        let clock_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("start_clock_vb"),
            size: (START_CLOCK_DIGITS * 4 * std::mem::size_of::<GpuVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut clock_idx = Vec::with_capacity(START_CLOCK_DIGITS * 6);
        for d in 0..START_CLOCK_DIGITS as u32 {
            let b = d * 4;
            clock_idx.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
        }
        let clock_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("start_clock_ib"),
            size: (clock_idx.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        clock_ib
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped clock IB")
            .copy_from_slice(bytemuck::cast_slice(&clock_idx));
        clock_ib.unmap();

        let flare_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("live_world_clamp_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let flare_tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("car_light_flare_tex_bgl"),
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
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let (flare_tex_bg, sunflare_dds_loaded, refl_flare_tga_loaded) =
            build_flare_tex_bind_group(device, queue, &flare_tex_bgl, &flare_sampler, game_root);

        let flare_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("car_light_flare_shader"),
            source: wgpu::ShaderSource::Wgsl(FLARE_SHADER_WGSL.into()),
        });
        let flare_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("car_light_flare_layout"),
            bind_group_layouts: &[Some(shadow_frame_bgl), Some(&flare_tex_bgl)],
            immediate_size: 0,
        });
        let flare_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("car_light_flare_pipeline"),
            layout: Some(&flare_layout),
            vertex: wgpu::VertexState {
                module: &flare_shader,
                entry_point: Some("vs_flare"),
                buffers: &[Some(FlareVertex::LAYOUT)],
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
                format: depth_stencil_format,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Greater),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview_mask: None,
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
            .expect("mapped flare IB")
            .copy_from_slice(bytemuck::cast_slice(&flare_idx));
        flare_ib.unmap();

        let drop_shadow_tex_bgl =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("car_drop_shadow_tex_bgl"),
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
        let (drop_shadow_tex_bg, drop_shadow_tga_loaded) = build_drop_shadow_tex_bind_group(
            device,
            queue,
            &drop_shadow_tex_bgl,
            &flare_sampler,
            game_root,
        );
        let drop_shadow_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("car_drop_shadow_shader"),
            source: wgpu::ShaderSource::Wgsl(DROP_SHADOW_SHADER_WGSL.into()),
        });
        let drop_shadow_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("car_drop_shadow_layout"),
            bind_group_layouts: &[Some(shadow_frame_bgl), Some(&drop_shadow_tex_bgl)],
            immediate_size: 0,
        });
        let drop_shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("car_drop_shadow_pipeline"),
            layout: Some(&drop_shadow_layout),
            vertex: wgpu::VertexState {
                module: &drop_shadow_shader,
                entry_point: Some("vs_drop_shadow"),
                buffers: &[Some(DropShadowVertex::LAYOUT)],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &drop_shadow_shader,
                entry_point: Some("fs_drop_shadow"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                front_face: wgpu::FrontFace::Cw,
                cull_mode: Some(wgpu::Face::Back),
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_stencil_format,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::GreaterEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState {
                    // Reversed-Z (`GreaterEqual`): positive bias pulls the decal toward camera (`Audit C M2`).
                    constant: 2,
                    slope_scale: 1.0,
                    clamp: 0.0,
                },
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });
        let drop_shadow_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("car_drop_shadow_vb"),
            size: (DROP_SHADOW_VERTS * std::mem::size_of::<DropShadowVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut ds_idx = Vec::with_capacity(DROP_SHADOW_INDICES);
        for r in 0..(DROP_SHADOW_ROWS - 1) as u32 {
            for c in 0..(DROP_SHADOW_COLS - 1) as u32 {
                let i00 = r * DROP_SHADOW_COLS as u32 + c;
                let i10 = i00 + 1;
                let i01 = i00 + DROP_SHADOW_COLS as u32;
                let i11 = i01 + 1;
                ds_idx.extend_from_slice(&[i00, i01, i11, i00, i11, i10]);
            }
        }
        let drop_shadow_ib = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("car_drop_shadow_ib"),
            size: (ds_idx.len() * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX,
            mapped_at_creation: true,
        });
        drop_shadow_ib
            .slice(..)
            .get_mapped_range_mut()
            .expect("mapped drop shadow IB")
            .copy_from_slice(bytemuck::cast_slice(&ds_idx));
        drop_shadow_ib.unmap();

        Self {
            prop_vb,
            prop_ib,
            prop_draw_bg,
            prop_verts_cpu: Vec::with_capacity(MAX_DYNAMIC_PROP_BOXES * VERTS_PER_BOX),
            active_prop_indices: 0,
            clock_vb,
            clock_ib,
            clock_draw_bg,
            clock_tex_bg,
            clock_verts_cpu: Vec::with_capacity(START_CLOCK_DIGITS * 4),
            clock_active: false,
            last_clock_key: None,
            clock_shipped_dds_loaded,
            flare_tex_bgl,
            flare_sampler,
            flare_tex_bg,
            car_flare_tex_bgs: Vec::new(),
            flare_batches: Vec::new(),
            car_flare_fades: Vec::new(),
            flare_pipeline,
            flare_vb,
            flare_ib,
            flare_verts_cpu: Vec::with_capacity(MAX_LIGHT_FLARES * 4),
            active_flare_indices: 0,
            sunflare_dds_loaded,
            refl_flare_tga_loaded,
            drop_shadow_tex_bgl,
            drop_shadow_tex_bg,
            drop_shadow_pipeline,
            drop_shadow_vb,
            drop_shadow_ib,
            drop_shadow_verts_cpu: Vec::with_capacity(DROP_SHADOW_VERTS),
            drop_shadow_active: false,
            drop_shadow_tga_loaded,
        }
    }

    /// Updates the 8 digital quads (`MM:SS:CC`) on the stage's 3D `START_CLOCK` prop using
    /// exact `HedgeHog3D.dll!0x10070b20` geometry & `0.078125` UV stride.
    ///
    /// Provenance: hedgehog3d_dll:0x100706c0, hedgehog3d_dll:0x10070b20
    pub(crate) fn update_start_clock(
        &mut self,
        queue: &wgpu::Queue,
        clock_matrix: Option<Mat4>,
        state: StartClockDisplayState,
    ) {
        let Some(mat) = clock_matrix.filter(|_| state.active) else {
            self.clock_active = false;
            self.last_clock_key = None;
            return;
        };
        let key = (mat.to_cols_array().map(f32::to_bits), state);
        if self.clock_active && self.last_clock_key == Some(key) {
            return;
        }
        self.clock_verts_cpu.clear();
        let glyphs = state.glyph_indices();
        // Verified against `START_CLOCK_DIGITS_PLACEHOLDER` in `track-10_O.lbs` & `HedgeHog3D.dll!0x10070b20`:
        // Left-to-right X = [-0.4719 .. +0.5083] (8 * 0.122525), Top-to-bottom Y = [0.4008 .. 0.1730], Z = -0.168.
        let x_left = -0.4719f32;
        let step_x = 0.122_525f32;
        let y_top = 0.4008f32;
        let y_bot = 0.1730f32;
        let z_front = -0.168f32;
        let normal = Mat3::from_mat4(mat)
            .mul_vec3(Vec3::NEG_Z)
            .normalize_or(Vec3::NEG_Z)
            .to_array();
        let col = if state.green_light {
            [0.82, 1.0, 0.86, 1.0]
        } else {
            [1.0, 0.90, 0.72, 1.0]
        };

        for (i, &g) in glyphs.iter().enumerate() {
            let x0 = x_left + i as f32 * step_x;
            let x1 = x0 + step_x;
            let u0 = g as f32 * START_CLOCK_GLYPH_U_STEP;
            let u1 = (g + 1) as f32 * START_CLOCK_GLYPH_U_STEP;
            let p_tl = mat.transform_point3(Vec3::new(x0, y_top, z_front)).to_array();
            let p_tr = mat.transform_point3(Vec3::new(x1, y_top, z_front)).to_array();
            let p_br = mat.transform_point3(Vec3::new(x1, y_bot, z_front)).to_array();
            let p_bl = mat.transform_point3(Vec3::new(x0, y_bot, z_front)).to_array();
            for (pos, uv) in [
                (p_tl, [u0, 0.0]),
                (p_tr, [u1, 0.0]),
                (p_br, [u1, 1.0]),
                (p_bl, [u0, 1.0]),
            ] {
                self.clock_verts_cpu.push(GpuVertex {
                    position: pos,
                    normal,
                    color: col,
                    uv0: uv,
                    uv1: uv,
                    uv2: uv,
                    uv3: uv,
                    weights: [0.0, 0.0],
                });
            }
        }
        queue.write_buffer(&self.clock_vb, 0, bytemuck::cast_slice(&self.clock_verts_cpu));
        self.clock_active = true;
        self.last_clock_key = Some(key);
    }

    /// Refreshes `Textures/start_clock_digits.dds` when `game_root` transitions without rebuilding pipelines.
    pub(crate) fn reload_start_clock_texture(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        tex_bgl: &wgpu::BindGroupLayout,
        sampler: &wgpu::Sampler,
        white_view: &wgpu::TextureView,
        game_root: Option<&Path>,
    ) {
        let max_dim = device.limits().max_texture_dimension_2d.max(1);
        let (clock_rgba, cw, ch, clock_shipped_dds_loaded) =
            load_start_clock_digits_rgba(game_root, max_dim);
        let clock_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("start_clock_digits_tex"),
            size: wgpu::Extent3d {
                width: cw,
                height: ch,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &clock_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &clock_rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cw * 4),
                rows_per_image: Some(ch),
            },
            wgpu::Extent3d {
                width: cw,
                height: ch,
                depth_or_array_layers: 1,
            },
        );
        let clock_view = clock_tex.create_view(&wgpu::TextureViewDescriptor::default());
        self.clock_tex_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("start_clock_tex_bg"),
            layout: tex_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&clock_view),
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
        self.clock_shipped_dds_loaded = clock_shipped_dds_loaded;
        let (flare_tex_bg, sunflare_dds_loaded, refl_flare_tga_loaded) =
            build_flare_tex_bind_group(
                device,
                queue,
                &self.flare_tex_bgl,
                &self.flare_sampler,
                game_root,
            );
        self.flare_tex_bg = flare_tex_bg;
        self.sunflare_dds_loaded = sunflare_dds_loaded;
        self.refl_flare_tga_loaded = refl_flare_tga_loaded;
        let (drop_shadow_tex_bg, drop_shadow_tga_loaded) = build_drop_shadow_tex_bind_group(
            device,
            queue,
            &self.drop_shadow_tex_bgl,
            &self.flare_sampler,
            game_root,
        );
        self.drop_shadow_tex_bg = drop_shadow_tex_bg;
        self.drop_shadow_tga_loaded = drop_shadow_tga_loaded;
    }

    /// Loads per-car `[LightN] Texture = ...` flare bind groups from `car_tex_dir` / `game_root`
    /// (`HedgeHog3D.dll!0x10017150`, `0x10015f9b`, `A5-O4-5`).
    pub(crate) fn reload_car_light_flare_textures(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        game_root: Option<&Path>,
        car_tex_dir: Option<&Path>,
        flares: &[CarLightFlareDef],
    ) {
        self.car_flare_tex_bgs.clear();
        self.car_flare_fades.clear();
        let (ref_rgba, rw, rh, _) = load_reflection_flare_rgba(game_root);
        let ref_view = upload_live_rgba8(device, queue, "car_light_refl_tex", rw, rh, &ref_rgba, true);
        let mut seen = std::collections::HashSet::new();
        for f in flares {
            let key = f.texture.trim().to_ascii_lowercase();
            if key.is_empty() || !seen.insert(key.clone()) {
                continue;
            }
            if let Some((rgba, w, h)) = load_car_light_sprite_rgba(game_root, car_tex_dir, &f.texture) {
                let view = upload_live_rgba8(device, queue, &f.texture, w, h, &rgba, true);
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("car_light_per_tex_bg"),
                    layout: &self.flare_tex_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::TextureView(&ref_view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::Sampler(&self.flare_sampler),
                        },
                    ],
                });
                self.car_flare_tex_bgs.push((key, bg));
            }
        }
    }

    /// Resets per-light flare fade state across stage restart, replay seek/wrap, or CFH reset (`A5-O4-2`/`A5-O4-5`).
    pub(crate) fn reset_car_flare_fades(&mut self) {
        self.car_flare_fades.clear();
    }

    #[cfg(test)]
    pub(crate) fn car_flare_fades_is_empty(&self) -> bool {
        self.car_flare_fades.is_empty()
    }

    /// Clears transient per-scene geometry/state when swapping stages via `Renderer::reload_scene`.
    pub(crate) fn clear_transient_scene_state(&mut self) {
        self.clear_dynamic_props();
        self.clock_verts_cpu.clear();
        self.clock_active = false;
        self.last_clock_key = None;
        self.flare_verts_cpu.clear();
        self.flare_batches.clear();
        self.car_flare_fades.clear();
        self.active_flare_indices = 0;
        self.drop_shadow_verts_cpu.clear();
        self.drop_shadow_active = false;
    }

    /// Rebuilds the `5×9` terrain-conforming retail `Textures/car_dpshad2.tga` under-car drop
    /// shadow (`RBR!0x00601a60`, `0x00603fe0`, `0x00605670`): car-local `x ∈ [-1.0, +1.0]`, `z ∈ [-2.3, +1.9]`,
    /// upright cull (`car_up.y <= 0`), roll attenuation `asin(car_up.y) * (2/PI)`, height fade
    /// `clamp(1 - (height - 0.5) * 2, 0, 1)`, and `Car_Deep_Shadow_Alpha`.
    pub(crate) fn update_car_drop_shadow(
        &mut self,
        queue: &wgpu::Queue,
        body_mat: Mat4,
        deep_shadow_alpha: f32,
        ground_grid_override: Option<&[[f32; DROP_SHADOW_COLS]; DROP_SHADOW_ROWS]>,
        default_ground_y: f32,
    ) {
        self.drop_shadow_active = false;
        if !deep_shadow_alpha.is_finite() || deep_shadow_alpha <= 0.002 {
            return;
        }
        let car_pos = body_mat.w_axis.truncate();
        if !car_pos.is_finite() || body_mat.w_axis.w < 0.5 {
            return;
        }
        let car_up = body_mat.y_axis.truncate().normalize_or(Vec3::Y);
        // Upright cull (`RBR!0x00601a9f`): flipped cars emit 0 drop-shadow triangles.
        if !car_up.is_finite() || car_up.y <= 0.0 {
            return;
        }
        let upright = car_up.y.clamp(0.0, 1.0).asin() * std::f32::consts::FRAC_2_PI;
        let center_ground_y = ground_grid_override
            .map_or(default_ground_y, |g| g[DROP_SHADOW_ROWS / 2][DROP_SHADOW_COLS / 2]);
        let height = car_pos.y - center_ground_y;
        let height_fade = (1.0 - (height - 0.5) * 2.0).clamp(0.0, 1.0);
        let final_alpha = deep_shadow_alpha.clamp(0.0, 1.0) * upright * height_fade;
        if final_alpha <= 0.002 {
            return;
        }

        let right_xz = Vec3::new(body_mat.x_axis.x, 0.0, body_mat.x_axis.z).normalize_or(Vec3::X);
        let raw_back = Vec3::new(body_mat.z_axis.x, 0.0, body_mat.z_axis.z);
        let back_xz = (raw_back - right_xz * raw_back.dot(right_xz))
            .normalize_or(Vec3::new(-right_xz.z, 0.0, right_xz.x));

        self.drop_shadow_verts_cpu.clear();
        for iz in 0..DROP_SHADOW_ROWS {
            let v = iz as f32 / (DROP_SHADOW_ROWS - 1) as f32;
            let lz = -2.3 + v * 4.2; // front nose (-2.3 m) -> v=0.0, rear tail (+1.9 m) -> v=1.0
            for ix in 0..DROP_SHADOW_COLS {
                let u = ix as f32 / (DROP_SHADOW_COLS - 1) as f32;
                let lx = -1.0 + u * 2.0; // [-1.0 .. +1.0] m width
                let wp = car_pos + right_xz * lx + back_xz * lz;
                let gy = ground_grid_override.map_or(default_ground_y, |g| g[iz][ix]);
                self.drop_shadow_verts_cpu.push(DropShadowVertex {
                    position: [wp.x, gy + 0.025, wp.z],
                    uv: [u, v],
                    alpha: final_alpha,
                });
            }
        }
        queue.write_buffer(
            &self.drop_shadow_vb,
            0,
            bytemuck::cast_slice(&self.drop_shadow_verts_cpu),
        );
        self.drop_shadow_active = true;
    }

    pub(crate) fn draw_car_drop_shadow<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        shadow_frame_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if !self.drop_shadow_active {
            return false;
        }
        pass.set_pipeline(&self.drop_shadow_pipeline);
        pass.set_bind_group(0, shadow_frame_bg, &[]);
        pass.set_bind_group(1, &self.drop_shadow_tex_bg, &[]);
        pass.set_vertex_buffer(0, self.drop_shadow_vb.slice(..));
        pass.set_index_buffer(self.drop_shadow_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..DROP_SHADOW_INDICES as u32, 0, 0..1);
        true
    }

    pub(crate) fn draw_start_clock<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        pipeline: &'a wgpu::RenderPipeline,
        bind_pipeline: bool,
    ) -> bool {
        if !self.clock_active {
            return false;
        }
        if bind_pipeline {
            pass.set_pipeline(pipeline);
        }
        pass.set_bind_group(1, &self.clock_tex_bg, &[]);
        pass.set_bind_group(2, &self.clock_draw_bg, &[0]);
        pass.set_vertex_buffer(0, self.clock_vb.slice(..));
        pass.set_index_buffer(self.clock_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..(START_CLOCK_DIGITS * 6) as u32, 0, 0..1);
        true
    }

    /// Clears all active dynamic tumbling props (e.g. on stage restart / `clear_effects`).
    pub(crate) fn clear_dynamic_props(&mut self) {
        self.prop_verts_cpu.clear();
        self.active_prop_indices = 0;
    }

    /// Rebuilds the dynamic tumbling prop vertex buffer for the latest physics state (using the
    /// static pre-uploaded `prop_ib`).
    pub(crate) fn update_dynamic_props(
        &mut self,
        queue: &wgpu::Queue,
        items: &[DynamicPropRenderItem],
    ) {
        self.prop_verts_cpu.clear();
        let mut boxes = 0usize;
        for item in items.iter().take(MAX_DYNAMIC_PROP_BOXES) {
            append_oriented_box(
                &mut self.prop_verts_cpu,
                item.model_matrix,
                item.half_extents,
                item.color_rgb,
            );
            boxes += 1;
        }
        self.active_prop_indices = (boxes * INDICES_PER_BOX) as u32;
        if !self.prop_verts_cpu.is_empty() {
            queue.write_buffer(&self.prop_vb, 0, bytemuck::cast_slice(&self.prop_verts_cpu));
        }
    }

    /// Rebuilds camera-facing additive car light flare quads (`HedgeHog3D.dll!0x10016fd0`),
    /// wet-road light reflection flares (`HedgeHog3D.dll!0x10018670`), and the 3D start-clock
    /// red/green launch traffic light flare (`HedgeHog3D.dll!0x10070b20`).
    ///
    /// Provenance: hedgehog3d_dll:0x10016fd0, hedgehog3d_dll:0x10018670, hedgehog3d_dll:0x10070b20
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_light_flares(
        &mut self,
        queue: &wgpu::Queue,
        camera: &Camera,
        extra_view_fwds: &[Vec3],
        car_body_mat: Mat4,
        flares: &[CarLightFlareDef],
        lights: VehicleLightState,
        car_light_damage: CarLightDamageState,
        headlight_damage: [f32; 2],
        wetness: f32,
        ground_grid: Option<&[[f32; 5]; 9]>,
        start_clock_matrix: Option<Mat4>,
        start_clock_state: StartClockDisplayState,
        dt_s: f32,
    ) {
        self.flare_verts_cpu.clear();
        self.flare_batches.clear();
        let cam_right = camera.right();
        let cam_up = camera.up_vector();
        let cam_fwd = camera.forward();
        let multi_view_wide = !extra_view_fwds.is_empty();
        let flare_billboard_basis = |world_pos: Vec3| -> (Vec3, Vec3) {
            if multi_view_wide {
                // Spherical eye-facing billboard basis for multi-view (`openRBRTriples` / VR) so
                // angled side monitors (`±60°`) avoid `cos(angle)` billboard foreshortening.
                let fwd_to_p = (world_pos - camera.eye).normalize_or(cam_fwd);
                let eff_right = cam_up.cross(fwd_to_p).normalize_or(cam_right);
                let eff_up = fwd_to_p.cross(eff_right).normalize_or(cam_up);
                (eff_right, eff_up)
            } else {
                (cam_right, cam_up)
            }
        };
        let fallback_ground_y = car_body_mat.w_axis.y;
        let mut count = 0usize;
        let dt = if dt_s.is_finite() && dt_s > 0.0 {
            dt_s.min(10.0)
        } else {
            0.0
        };
        let push_batch = |batches: &mut Vec<(usize, std::ops::Range<u32>)>, bg_idx: usize, quad_idx: usize| {
            let start = (quad_idx * 6) as u32;
            let end = start + 6;
            if let Some(last) = batches.last_mut()
                && last.0 == bg_idx
                && last.1.end == start
            {
                last.1.end = end;
            } else {
                batches.push((bg_idx, start..end));
            }
        };

        // Emit start-clock red/green launch traffic light additive flare FIRST (`HedgeHog3D.dll!0x10070b20`)
        // so high-flare custom cars can never starve the start-line traffic light at `MAX_LIGHT_FLARES`.
        if let Some(cmat) = start_clock_matrix
            && start_clock_state.active
            && count < MAX_LIGHT_FLARES
        {
            let local_lamp = if start_clock_state.green_light {
                Vec3::new(-0.27, 0.0749, -0.172)
            } else {
                Vec3::new(0.27, 0.0749, -0.172)
            };
            let world_lamp = cmat.transform_point3(local_lamp);
            let front_dir = Mat3::from_mat4(cmat).mul_vec3(Vec3::NEG_Z).normalize_or(Vec3::NEG_Z);
            let to_cam = (camera.eye - world_lamp).normalize_or(Vec3::Y);
            let facing = front_dir.dot(to_cam);
            if facing > 0.05 {
                let center = world_lamp + to_cam * 0.08;
                let half = 0.28 * (0.45 + 0.55 * facing);
                let (eff_right, eff_up) = flare_billboard_basis(world_lamp);
                let r_vec = eff_right * half;
                let u_vec = eff_up * half;
                let col = if start_clock_state.green_light {
                    [0.14, 1.0, 0.22, 1.65 * facing]
                } else {
                    [1.0, 0.14, 0.08, 1.65 * facing]
                };
                for (p, uv) in [
                    (center - r_vec - u_vec, [0.0, 1.0]),
                    (center + r_vec - u_vec, [1.0, 1.0]),
                    (center + r_vec + u_vec, [1.0, 0.0]),
                    (center - r_vec + u_vec, [0.0, 0.0]),
                ] {
                    self.flare_verts_cpu.push(FlareVertex {
                        position: p.to_array(),
                        uv,
                        color: col,
                        tex_kind: 0.0,
                    });
                }
                push_batch(&mut self.flare_batches, 0, count);
                count += 1;
            }
        }

        if self.car_flare_fades.len() != flares.len() {
            self.car_flare_fades.resize(flares.len(), None);
        }
        let body_rot = Mat3::from_mat4(car_body_mat);
        for (fi, flare) in flares.iter().enumerate() {
            if count >= MAX_LIGHT_FLARES {
                break;
            }
            if flare.kind == CarLightKind::LightGlass || !flare.size.is_finite() || flare.size <= 0.0 {
                self.car_flare_fades[fi] = Some(0.0);
                continue;
            }
            let part_b = flare.car_part.as_bytes();
            let is_left = contains_ascii_ci(part_b, b"_lf")
                || contains_ascii_ci(part_b, b"_lb")
                || contains_ascii_ci(part_b, b"_lr")
                || flare.pos[0] > 0.08;
            let is_right = contains_ascii_ci(part_b, b"_rf")
                || contains_ascii_ci(part_b, b"_rb")
                || contains_ascii_ci(part_b, b"_rr")
                || flare.pos[0] < -0.08;
            let lamp_works = match flare.kind {
                CarLightKind::Headlight => {
                    if is_left {
                        car_light_damage.headlight_works[0]
                    } else if is_right {
                        car_light_damage.headlight_works[1]
                    } else {
                        car_light_damage.headlight_works[0] || car_light_damage.headlight_works[1]
                    }
                }
                CarLightKind::Brake | CarLightKind::Taillight => {
                    if is_left {
                        car_light_damage.taillight_works[0]
                    } else if is_right {
                        car_light_damage.taillight_works[1]
                    } else {
                        car_light_damage.taillight_works[0] || car_light_damage.taillight_works[1]
                    }
                }
                CarLightKind::Reverse => {
                    if is_left {
                        car_light_damage.reverse_works[0]
                    } else if is_right {
                        car_light_damage.reverse_works[1]
                    } else {
                        car_light_damage.reverse_works[0] || car_light_damage.reverse_works[1]
                    }
                }
                CarLightKind::LightGlass => false,
            };
            let dmg_scale = headlight_flare_damage_scale(flare, headlight_damage);
            // A broken/smashed bulb extinguishes immediately without waiting for `fade_out_time_s`.
            if !lamp_works || dmg_scale <= 0.01 {
                self.car_flare_fades[fi] = Some(0.0);
                continue;
            }
            let want_on = lights.is_kind_on(flare.kind);
            // Exact `HedgeHog3D.dll!0x10015aa2..0x10015ad8` (`A5-O4-5` / `A5-R4-3`): per-light
            // `Fade In Time` / `Fade Out Time` linear ramp when `dt > 0`. When `dt <= 0` (pause /
            // camera editor), snap ONLY uninitialized (`None`) flares and HOLD initialized (`Some`)
            // mid-fade values frozen so pausing never snaps partially-faded flares!
            let prev_opt = self.car_flare_fades[fi];
            let fade = if dt <= 0.0 {
                prev_opt.unwrap_or(if want_on { 1.0 } else { 0.0 })
            } else {
                let prev = prev_opt.unwrap_or(0.0);
                if want_on {
                    if flare.fade_in_time_s > 1e-4 {
                        (prev + dt / flare.fade_in_time_s).min(1.0)
                    } else {
                        1.0
                    }
                } else if flare.fade_out_time_s > 1e-4 {
                    (prev - dt / flare.fade_out_time_s).max(0.0)
                } else {
                    0.0
                }
            };
            self.car_flare_fades[fi] = Some(fade);
            if fade <= 1e-4 {
                continue;
            }
            let world_pos = car_body_mat.transform_point3(Vec3::from(flare.pos));
            let to_cam = (camera.eye - world_pos).normalize_or(Vec3::Y);
            // Exact `HedgeHog3D.dll!0x10015bde..0x10015c4d` (`A5-O4-5`): gate on BOTH
            // `dot(to_cam, world_n) > 0` AND `dot(-cam_fwd, world_n) > 0`.
            let local_n = Vec3::from(flare.normal);
            let facing = if local_n.is_finite() && local_n.length_squared() > 1e-4 {
                let world_n = body_rot.mul_vec3(local_n).normalize_or(Vec3::Y);
                let f = world_n.dot(to_cam);
                let cam_facing_any = (-cam_fwd).dot(world_n) > 0.0
                    || extra_view_fwds.iter().any(|&fwd| (-fwd).dot(world_n) > 0.0);
                if f <= 0.0 || !cam_facing_any {
                    continue;
                }
                f.clamp(0.0, 1.0)
            } else {
                1.0
            };
            // Exact `HedgeHog3D.dll!0x10015c53..0x10015d25` (`[0x101b41e8] = 0.2f`, `[0x101b4398] = 114.75`):
            // pull 0.20 m toward eye, half-size = `Size * facing`, alpha = `facing * fade * (114.75 / 255.0)`.
            let center = world_pos + to_cam * 0.20;
            let half = flare.size * facing;
            if half <= 1e-4 {
                continue;
            }
            let (eff_right, eff_up) = flare_billboard_basis(world_pos);
            let r_vec = eff_right * half;
            let u_vec = eff_up * half;
            let alpha = facing * fade * (114.75 / 255.0) * dmg_scale;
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
            let tex_key = flare.texture.trim().to_ascii_lowercase();
            let bg_idx = self
                .car_flare_tex_bgs
                .iter()
                .position(|(k, _)| k == &tex_key)
                .map_or(0, |i| i + 1);
            for (p, uv) in corners {
                self.flare_verts_cpu.push(FlareVertex {
                    position: p.to_array(),
                    uv,
                    color: col,
                    tex_kind: 0.0,
                });
            }
            push_batch(&mut self.flare_batches, bg_idx, count);
            count += 1;

            if wetness > 0.25 && count < MAX_LIGHT_FLARES {
                // Anchor wet-road light reflection on probed terrain Y beneath front/rear end
                // (`Audit C L2`) and attenuate smoothly when airborne over jumps.
                let probed_ground_y = ground_grid.map_or(fallback_ground_y, |g| {
                    let row = if flare.pos[2] < 0.0 { 0 } else { 8 };
                    let gy = g[row][2];
                    if gy.is_finite() { gy } else { fallback_ground_y }
                });
                let air_height = (world_pos.y - probed_ground_y).max(0.0);
                let air_fade = (1.0 - (air_height - 1.0).max(0.0) * 0.85).clamp(0.0, 1.0);
                if air_fade > 0.02 {
                    let cam_dist = (camera.eye - world_pos).length();
                    let stretch = (cam_dist * 0.12).clamp(0.28, 1.35);
                    let horiz_right = Vec3::Y.cross(to_cam).normalize_or(cam_right);
                    let horiz_to_cam = Vec3::new(to_cam.x, 0.0, to_cam.z).normalize_or_zero();
                    let rx = horiz_right * (half * 0.85);
                    let bottom_y = probed_ground_y + 0.03;
                    let top_y = bottom_y + stretch * 0.65;
                    let base_pt =
                        Vec3::new(world_pos.x, bottom_y, world_pos.z) + horiz_to_cam * 0.10;
                    let top_pt = Vec3::new(world_pos.x, top_y, world_pos.z) + horiz_to_cam * 0.10;
                    let refl_alpha = alpha * wetness * 0.28 * air_fade;
                    let rcol = [
                        flare.color_rgb[0],
                        flare.color_rgb[1],
                        flare.color_rgb[2],
                        refl_alpha,
                    ];
                    let r_corners = [
                        (base_pt - rx, [0.0, 1.0]),
                        (base_pt + rx, [1.0, 1.0]),
                        (top_pt + rx, [1.0, 0.0]),
                        (top_pt - rx, [0.0, 0.0]),
                    ];
                    for (p, uv) in r_corners {
                        self.flare_verts_cpu.push(FlareVertex {
                            position: p.to_array(),
                            uv,
                            color: rcol,
                            tex_kind: 1.0,
                        });
                    }
                    push_batch(&mut self.flare_batches, 0, count);
                    count += 1;
                }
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

    pub(crate) const fn active_flare_quads(&self) -> u32 {
        self.active_flare_indices / 6
    }

    pub(crate) fn draw_dynamic_props<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        opaque_pipeline: &'a wgpu::RenderPipeline,
        bind_pipeline: bool,
        white_tex_bg: &'a wgpu::BindGroup,
    ) -> bool {
        if self.active_prop_indices == 0 {
            return false;
        }
        if bind_pipeline {
            pass.set_pipeline(opaque_pipeline);
        }
        pass.set_bind_group(1, white_tex_bg, &[]);
        pass.set_bind_group(2, &self.prop_draw_bg, &[0]);
        pass.set_vertex_buffer(0, self.prop_vb.slice(..));
        pass.set_index_buffer(self.prop_ib.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.active_prop_indices, 0, 0..1);
        true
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
        for (bg_idx, range) in &self.flare_batches {
            let bg = if *bg_idx == 0 {
                &self.flare_tex_bg
            } else {
                &self.car_flare_tex_bgs[*bg_idx - 1].1
            };
            pass.set_bind_group(1, bg, &[]);
            pass.draw_indexed(range.clone(), 0, 0..1);
        }
    }

    #[must_use]
    pub(crate) const fn drop_shadow_shipped_tga_loaded(&self) -> bool {
        self.drop_shadow_tga_loaded
    }

    #[must_use]
    pub(crate) const fn drop_shadow_active(&self) -> bool {
        self.drop_shadow_active
    }

    #[must_use]
    pub(crate) const fn flare_shipped_textures_loaded(&self) -> (bool, bool) {
        (self.sunflare_dds_loaded, self.refl_flare_tga_loaded)
    }

    #[must_use]
    pub(crate) const fn active_prop_count(&self) -> usize {
        (self.active_prop_indices as usize) / INDICES_PER_BOX
    }

    #[must_use]
    pub(crate) const fn active_flare_count(&self) -> usize {
        (self.active_flare_indices as usize) / 6
    }

    #[must_use]
    pub(crate) const fn start_clock_shipped_dds_loaded(&self) -> bool {
        self.clock_shipped_dds_loaded
    }
}

/// Loads `Textures/start_clock_digits.dds` (`1024×128` `DXT3`) as RGBA8, falling back to a crisp
/// procedural 7-segment digit strip matching the exact `0.078125` (`80/1024`) UV stride.
fn load_start_clock_digits_rgba(
    game_root: Option<&Path>,
    max_dim: u32,
) -> (Vec<u8>, u32, u32, bool) {
    let max_dim = max_dim.max(1);
    if let Some(root) = game_root
        && let Some(path) = resolve_rel_ci(root, "Textures/start_clock_digits.dds")
        && let Ok(bytes) = fs::read(path)
        && let Ok(dds) = DdsImage::parse(&bytes)
        && !dds.mips.is_empty()
    {
        let mip_idx = dds
            .mips
            .iter()
            .position(|m| m.width <= max_dim && m.height <= max_dim)
            .unwrap_or(0);
        if let Ok(mut rgba) = dds.decode_rgba8(mip_idx) {
            let mut w = dds.mips[mip_idx].width.max(1);
            let mut h = dds.mips[mip_idx].height.max(1);
            while w > max_dim || h > max_dim {
                let nw = (w / 2).max(1);
                let nh = (h / 2).max(1);
                let mut dst = vec![0u8; (nw as usize) * (nh as usize) * 4];
                for y in 0..nh as usize {
                    let sy0 = (y * 2).min(h as usize - 1);
                    let sy1 = (sy0 + 1).min(h as usize - 1);
                    for x in 0..nw as usize {
                        let sx0 = (x * 2).min(w as usize - 1);
                        let sx1 = (sx0 + 1).min(w as usize - 1);
                        let i00 = (sy0 * w as usize + sx0) * 4;
                        let i10 = (sy0 * w as usize + sx1) * 4;
                        let i01 = (sy1 * w as usize + sx0) * 4;
                        let i11 = (sy1 * w as usize + sx1) * 4;
                        let o = (y * nw as usize + x) * 4;
                        for c in 0..4 {
                            let sum = u32::from(rgba[i00 + c])
                                + u32::from(rgba[i10 + c])
                                + u32::from(rgba[i01 + c])
                                + u32::from(rgba[i11 + c]);
                            dst[o + c] = (sum / 4) as u8;
                        }
                    }
                }
                rgba = dst;
                w = nw;
                h = nh;
            }
            return (rgba, w, h, true);
        }
    }
    // Procedural fallback: 1024×128 opaque dark LED board with 11 crisp 7-segment glyphs
    // (`0..9` + `:`) at 80px stride, matching shipped opaque `start_clock_digits.dds` (`HedgeHog3D.dll!0x100706c0`).
    let (w, h) = (1024u32, 128u32);
    let mut img = vec![0u8; (w * h * 4) as usize];
    for px in img.as_chunks_mut::<4>().0 {
        px.copy_from_slice(&[8, 10, 14, 255]);
    }
    let seg_masks: [u8; 10] = [
        0b111_0111, // 0
        0b010_0100, // 1
        0b101_1101, // 2
        0b110_1101, // 3
        0b010_1110, // 4
        0b110_1011, // 5
        0b111_1011, // 6
        0b010_0101, // 7
        0b111_1111, // 8
        0b110_1111, // 9
    ];
    let mut fill_rect = |x0: u32, y0: u32, x1: u32, y1: u32, rgba: [u8; 4]| {
        for y in y0.min(h)..y1.min(h) {
            for x in x0.min(w)..x1.min(w) {
                let idx = ((y * w + x) * 4) as usize;
                img[idx..idx + 4].copy_from_slice(&rgba);
            }
        }
    };
    let lit = [255, 224, 96, 255];
    for (g, &mask) in seg_masks.iter().enumerate() {
        let ox = g as u32 * 80;
        if (mask & 1) != 0 {
            fill_rect(ox + 16, 12, ox + 64, 24, lit);
        }
        if (mask & 2) != 0 {
            fill_rect(ox + 12, 20, ox + 22, 62, lit);
        }
        if (mask & 4) != 0 {
            fill_rect(ox + 58, 20, ox + 68, 62, lit);
        }
        if (mask & 8) != 0 {
            fill_rect(ox + 16, 58, ox + 64, 70, lit);
        }
        if (mask & 16) != 0 {
            fill_rect(ox + 12, 66, ox + 22, 108, lit);
        }
        if (mask & 32) != 0 {
            fill_rect(ox + 58, 66, ox + 68, 108, lit);
        }
        if (mask & 64) != 0 {
            fill_rect(ox + 16, 104, ox + 64, 116, lit);
        }
    }
    // Glyph 10: colon `:`
    let ox = 10 * 80;
    fill_rect(ox + 34, 34, ox + 46, 48, lit);
    fill_rect(ox + 34, 80, ox + 46, 94, lit);
    (img, w, h, false)
}

fn upload_live_rgba8(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    width: u32,
    height: u32,
    rgba: &[u8],
    srgb: bool,
) -> wgpu::TextureView {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: width.max(1),
            height: height.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: if srgb {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        },
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        texture_binding_view_dimension: None,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &tex,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        rgba,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(width.max(1) * 4),
            rows_per_image: Some(height.max(1)),
        },
        wgpu::Extent3d {
            width: width.max(1),
            height: height.max(1),
            depth_or_array_layers: 1,
        },
    );
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

fn load_car_light_sprite_rgba(
    game_root: Option<&Path>,
    car_tex_dir: Option<&Path>,
    texture_name: &str,
) -> Option<(Vec<u8>, u32, u32)> {
    let clean = texture_name.trim().replace('\\', "/");
    let fname = Path::new(&clean).file_name()?.to_str()?;
    let stem = Path::new(fname).file_stem()?.to_str()?;
    let candidates = [fname.to_string(), format!("{stem}.dds"), format!("{stem}.tga")];
    let decode = |path: &Path| -> Option<(Vec<u8>, u32, u32)> {
        let bytes = std::fs::read(path).ok()?;
        if let Ok(dds) = DdsImage::parse(&bytes)
            && let Ok(rgba) = dds.decode_rgba8(0)
        {
            return Some((rgba, dds.width, dds.height));
        }
        crate::particle_atlas::decode_tga_rgba8(&bytes).map(|(w, h, rgba)| (rgba, w, h))
    };
    for search_dir in [car_tex_dir, game_root] {
        let Some(dir) = search_dir else {
            continue;
        };
        for cand in &candidates {
            if let Some(p) = rbr_formats::vfs::resolve_path_ci(dir, cand)
                && let Some(dec) = decode(&p)
            {
                return Some(dec);
            }
            let sub = format!("Textures/{cand}");
            if let Some(p) = rbr_formats::vfs::resolve_path_ci(dir, &sub)
                && let Some(dec) = decode(&p)
            {
                return Some(dec);
            }
        }
    }
    None
}

fn load_sunflare02_rgba(game_root: Option<&Path>) -> (Vec<u8>, u32, u32, bool) {
    if let Some(root) = game_root
        && let Some(path) = rbr_formats::vfs::resolve_path_ci(root, "Textures/flare/sunflare02.dds")
        && let Ok(bytes) = std::fs::read(path)
        && let Ok(dds) = DdsImage::parse(&bytes)
        && let Ok(rgba) = dds.decode_rgba8(0)
    {
        return (rgba, dds.width, dds.height, true);
    }
    let size = 64u32;
    let mut out = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (y as f32 + 0.5) / size as f32 * 2.0 - 1.0;
            let d = u.hypot(v).min(1.0);
            let core = (-d * d * 7.5).exp();
            let halo = (1.0 - d).max(0.0).powf(2.2) * 0.65;
            let val = ((core + halo).clamp(0.0, 1.0) * 255.0).round() as u8;
            let idx = ((y * size + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[val, val, val, 255]);
        }
    }
    (out, size, size, false)
}

fn load_reflection_flare_rgba(game_root: Option<&Path>) -> (Vec<u8>, u32, u32, bool) {
    if let Some(root) = game_root
        && let Some(path) = rbr_formats::vfs::resolve_path_ci(root, "Textures/reflection_flare.tga")
        && let Ok(bytes) = std::fs::read(path)
        && let Some((w, h, rgba)) = crate::particle_atlas::decode_tga_rgba8(&bytes)
    {
        return (rgba, w, h, true);
    }
    let w = 32u32;
    let h = 64u32;
    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        let v_profile = (v / 0.15).clamp(0.0, 1.0) * (1.0 - ((v - 0.15) / 0.65).clamp(0.0, 1.0)).powf(1.8);
        for x in 0..w {
            let u = ((x as f32 + 0.5) / w as f32) * 2.0 - 1.0;
            let horiz = (-u * u * 5.0).exp();
            let a = ((horiz * v_profile).clamp(0.0, 1.0) * 250.0).round() as u8;
            let idx = ((y * w + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[255, 255, 255, a]);
        }
    }
    (out, w, h, false)
}

fn load_car_drop_shadow_rgba(game_root: Option<&Path>) -> (Vec<u8>, u32, u32, bool) {
    if let Some(root) = game_root
        && let Some(path) = rbr_formats::vfs::resolve_path_ci(root, "Textures/car_dpshad2.tga")
        && let Ok(bytes) = std::fs::read(path)
        && let Some((w, h, rgba)) = crate::particle_atlas::decode_tga_rgba8(&bytes)
    {
        return (rgba, w, h, true);
    }
    let w = 64u32;
    let h = 128u32;
    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32; // 0 = nose, 1 = tail
        let half_w = 0.68 + 0.14 * v; // slightly narrower at nose matching retail `car_dpshad2.tga`
        let dy = ((v - 0.5) / 0.44).abs();
        for x in 0..w {
            let dx = (((x as f32 + 0.5) / w as f32) * 2.0 - 1.0).abs() / half_w;
            let dist = (dx.powf(4.0) + dy.powf(4.0)).powf(0.25);
            let a = ((1.0 - ((dist - 0.62) / 0.38).clamp(0.0, 1.0)).powf(1.4) * 157.0).round() as u8;
            let idx = ((y * w + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[0, 0, 0, a]);
        }
    }
    (out, w, h, false)
}

fn build_flare_tex_bind_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    bgl: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    game_root: Option<&Path>,
) -> (wgpu::BindGroup, bool, bool) {
    let (sun_rgba, sw, sh, sun_ok) = load_sunflare02_rgba(game_root);
    let (ref_rgba, rw, rh, ref_ok) = load_reflection_flare_rgba(game_root);
    let sun_view = upload_live_rgba8(device, queue, "sunflare02_tex", sw, sh, &sun_rgba, true);
    let ref_view = upload_live_rgba8(device, queue, "reflection_flare_tex", rw, rh, &ref_rgba, true);
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("car_light_flare_tex_bg"),
        layout: bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&sun_view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(&ref_view),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
        ],
    });
    (bg, sun_ok, ref_ok)
}

fn build_drop_shadow_tex_bind_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    bgl: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    game_root: Option<&Path>,
) -> (wgpu::BindGroup, bool) {
    let (rgba, w, h, ok) = load_car_drop_shadow_rgba(game_root);
    let view = upload_live_rgba8(device, queue, "car_dpshad2_tex", w, h, &rgba, false);
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("car_drop_shadow_tex_bg"),
        layout: bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
        ],
    });
    (bg, ok)
}

fn append_oriented_box(
    verts: &mut Vec<GpuVertex>,
    model: Mat4,
    he: Vec3,
    rgb: [f32; 3],
) {
    let hx = he.x.max(0.03);
    let hy = he.y.max(0.03);
    let hz = he.z.max(0.03);
    let nmat = Mat3::from_mat4(model);

    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        ([0.0, 1.0, 0.0], [[-hx, hy, -hz], [-hx, hy, hz], [hx, hy, hz], [hx, hy, -hz]]),
        ([0.0, -1.0, 0.0], [[-hx, -hy, hz], [-hx, -hy, -hz], [hx, -hy, -hz], [hx, -hy, hz]]),
        ([1.0, 0.0, 0.0], [[hx, -hy, -hz], [hx, hy, -hz], [hx, hy, hz], [hx, -hy, hz]]),
        ([-1.0, 0.0, 0.0], [[-hx, -hy, hz], [-hx, hy, hz], [-hx, hy, -hz], [-hx, -hy, -hz]]),
        ([0.0, 0.0, 1.0], [[hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz], [-hx, -hy, hz]]),
        ([0.0, 0.0, -1.0], [[-hx, -hy, -hz], [-hx, hy, -hz], [hx, hy, -hz], [hx, -hy, -hz]]),
    ];

    let color = [rgb[0], rgb[1], rgb[2], 1.0];
    for (n_loc, corners) in &faces {
        let wn = nmat.mul_vec3(Vec3::from(*n_loc)).normalize_or(Vec3::Y).to_array();
        for c in corners {
            let wp = model.transform_point3(Vec3::from(*c)).to_array();
            verts.push(GpuVertex {
                position: wp,
                normal: wn,
                color,
                uv0: [0.5, 0.5],
                uv1: [0.5, 0.5],
                uv2: [0.5, 0.5],
                uv3: [0.5, 0.5],
                weights: [0.0, 0.0],
            });
        }
    }
}

/// Evaluates a named bone's world-space position on an [`AnimatedCharacterInstance`]
/// (e.g. Rescue Helicopter `"default"` body bone `RBR!0x004525d0` and `"Stretcher"` bone `0x00452610`).
///
/// Provenance: rbr_sse_non4gb:0x004525d0, rbr_sse_non4gb:0x00452610
#[must_use]
pub fn eval_character_bone_world_pos(
    ch: &AnimatedCharacterInstance,
    bone_name: &str,
    elapsed_s: f32,
) -> Option<Vec3> {
    let (anim, local_t, looping) = match ch.behavior {
        CharacterBehaviorKind::RescueHelicopter => {
            // Retail `rescuechopper_fly_in.sga` (0..21.33s), then `rescuechopper_takeoff.sga` or idle hover.
            let fly_len = ch
                .action_animation
                .as_ref()
                .map_or(21.33, |a| a.duration().max(0.1));
            if ch.event_elapsed_s < fly_len && ch.action_animation.is_some() {
                (ch.action_animation.as_ref(), ch.event_elapsed_s, false)
            } else if ch.secondary_action_animation.is_some() {
                (
                    ch.secondary_action_animation.as_ref(),
                    (ch.event_elapsed_s - fly_len).max(0.0),
                    false,
                )
            } else {
                (ch.animation.as_ref(), ch.event_elapsed_s, true)
            }
        }
        _ => (ch.animation.as_ref(), elapsed_s + ch.time_offset_s, true),
    };
    let local = ch
        .character
        .bone_world_position_elapsed(anim, local_t, looping, ch.unit_scale, bone_name)?;
    let wp = ch.world_matrix.transform_point3(Vec3::from(local));
    wp.is_finite().then_some(wp)
}

/// Retail `0x005721c0` 3D pacenote billboard visual style (normalized sRGB plate tint,
/// foreground icon cell, and horizontal flip flag).
///
/// Provenance: rbr_sse_non4gb:0x005721c0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pacenote3dStyle {
    pub rgb_srgb: [f32; 3],
    pub icon: crate::hud_icons::HudPacenoteIcon,
    pub flip_x: bool,
}

/// Complete 33-entry retail `rbr_hud_pacenote_icon_and_color_lookup` (`RBR!0x005721c0`,
/// jump tables `0x0057254c`/`0x00572588`/`0x005725ac`/`0x00572604`).
///
/// Returns `None` for non-visual pacenote IDs (`13, 15, 21..=24, 29..=31`, etc.) where retail
/// returns `sprite == 0` and skips 3D billboard emission.
///
/// Provenance: rbr_sse_non4gb:0x005721c0
#[must_use]
pub const fn lookup_pacenote_3d_style(note_id: u32) -> Option<Pacenote3dStyle> {
    use crate::hud_icons::HudPacenoteIcon;
    let s = match note_id {
        0 => Pacenote3dStyle { rgb_srgb: [1.00, 0.00, 0.00], icon: HudPacenoteIcon::Hairpin, flip_x: true },
        11 => Pacenote3dStyle { rgb_srgb: [1.00, 0.00, 0.00], icon: HudPacenoteIcon::Hairpin, flip_x: false },
        1 => Pacenote3dStyle { rgb_srgb: [0.95, 0.20, 0.20], icon: HudPacenoteIcon::Square90, flip_x: true },
        10 => Pacenote3dStyle { rgb_srgb: [0.95, 0.20, 0.20], icon: HudPacenoteIcon::Square90, flip_x: false },
        2 => Pacenote3dStyle { rgb_srgb: [1.00, 0.45, 0.25], icon: HudPacenoteIcon::Corner3Tight, flip_x: true },
        9 => Pacenote3dStyle { rgb_srgb: [1.00, 0.45, 0.25], icon: HudPacenoteIcon::Corner3Tight, flip_x: false },
        3 => Pacenote3dStyle { rgb_srgb: [1.00, 0.70, 0.35], icon: HudPacenoteIcon::Corner4Medium, flip_x: true },
        8 => Pacenote3dStyle { rgb_srgb: [1.00, 0.70, 0.35], icon: HudPacenoteIcon::Corner4Medium, flip_x: false },
        4 => Pacenote3dStyle { rgb_srgb: [0.95, 0.85, 0.50], icon: HudPacenoteIcon::Corner5Fast, flip_x: true },
        7 => Pacenote3dStyle { rgb_srgb: [0.95, 0.85, 0.50], icon: HudPacenoteIcon::Corner5Fast, flip_x: false },
        5 => Pacenote3dStyle { rgb_srgb: [0.85, 0.90, 0.70], icon: HudPacenoteIcon::Corner6Easy, flip_x: true },
        6 => Pacenote3dStyle { rgb_srgb: [0.85, 0.90, 0.70], icon: HudPacenoteIcon::Corner6Easy, flip_x: false },
        12 => Pacenote3dStyle { rgb_srgb: [0.65, 0.80, 0.80], icon: HudPacenoteIcon::Twisty, flip_x: false },
        14 => Pacenote3dStyle { rgb_srgb: [0.70, 0.70, 0.70], icon: HudPacenoteIcon::Narrows, flip_x: false },
        16 => Pacenote3dStyle { rgb_srgb: [0.70, 0.70, 0.70], icon: HudPacenoteIcon::Crest, flip_x: false },
        17 => Pacenote3dStyle { rgb_srgb: [0.65, 0.85, 1.00], icon: HudPacenoteIcon::WaterSplash, flip_x: false },
        18 => Pacenote3dStyle { rgb_srgb: [1.00, 0.45, 0.25], icon: HudPacenoteIcon::Caution, flip_x: false },
        19 | 20 => Pacenote3dStyle { rgb_srgb: [0.85, 0.60, 0.80], icon: HudPacenoteIcon::Crest, flip_x: false },
        25 => Pacenote3dStyle { rgb_srgb: [0.95, 0.95, 0.85], icon: HudPacenoteIcon::Flat, flip_x: false },
        26 => Pacenote3dStyle { rgb_srgb: [0.95, 0.95, 0.85], icon: HudPacenoteIcon::Flat, flip_x: true },
        27 => Pacenote3dStyle { rgb_srgb: [0.65, 0.85, 1.00], icon: HudPacenoteIcon::Bridge, flip_x: false },
        28 => Pacenote3dStyle { rgb_srgb: [0.70, 0.70, 0.70], icon: HudPacenoteIcon::Straight, flip_x: false },
        32 => Pacenote3dStyle { rgb_srgb: [1.00, 0.00, 0.00], icon: HudPacenoteIcon::Caution, flip_x: false },
        _ => return None,
    };
    Some(s)
}

/// One upcoming 3D in-world floating pacenote billboard input (`RBR!0x00576680`, `0x00574440`).
#[derive(Debug, Clone, Copy)]
pub struct PacenoteBillboardInput {
    /// Stable per-note key for the 8-slot `0.02 m`/frame smooth-settle ring buffer.
    pub stable_key: u64,
    /// Retail pacenote type ID (`0..=32` mapped via [`lookup_pacenote_3d_style`]).
    pub note_id: u32,
    /// Driveline distance along stage (m).
    pub distance_m: f32,
    /// Ground-snapped road world position in LH Y-up render space (before `+2.0 m + stack_y` lift).
    pub ground_pos_render: Vec3,
    /// `true` when ground raycast (`±10 m`) hit terrain/road surface.
    pub ground_hit: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct PacenoteSettleSlot {
    key: u64,
    pos: Vec3,
    settled: bool,
    occupied: bool,
}

/// CPU state & geometry builder for retail 3D in-world floating pacenote billboards
/// (`RBR!0x00576680`, `0x00574440`, `0x005721c0`), rendered on `Renderer::transparent_pipeline`
/// (`0` new GPU pipelines!).
///
/// Provenance: rbr_sse_non4gb:0x00576680, rbr_sse_non4gb:0x00574440, rbr_sse_non4gb:0x005721c0
#[derive(Debug, Clone)]
pub struct PacenoteBillboardManager {
    slots: [PacenoteSettleSlot; 8],
    next_slot: usize,
    pub plate_verts: Vec<GpuVertex>,
    pub icon_verts: Vec<GpuVertex>,
}

impl Default for PacenoteBillboardManager {
    fn default() -> Self {
        Self::new()
    }
}

impl PacenoteBillboardManager {
    pub const MAX_BILLBOARDS: usize = 4;

    #[must_use]
    pub fn new() -> Self {
        Self {
            slots: [PacenoteSettleSlot::default(); 8],
            next_slot: 0,
            plate_verts: Vec::with_capacity(Self::MAX_BILLBOARDS * 4),
            icon_verts: Vec::with_capacity(Self::MAX_BILLBOARDS * 4),
        }
    }

    pub fn clear(&mut self) {
        self.slots = [PacenoteSettleSlot::default(); 8];
        self.next_slot = 0;
        self.plate_verts.clear();
        self.icon_verts.clear();
    }

    /// Evaluates up to 4 upcoming pacenotes in reverse slot order (`3..0`, matching `0x00576680`),
    /// applies `< 5.0 m -> +2.0 m` Y stacking, 8-slot `0.02 m`/frame smooth settle,
    /// `clamp((dist - car_dist - 5.0) * 0.05, 0.0, 1.0)` fade, and builds cylindrical camera-facing
    /// Quad 1 (tinted plate) + Quad 2 (foreground icon offset `-0.1 * cam_fwd`).
    pub fn build_billboards(
        &mut self,
        notes: &[PacenoteBillboardInput],
        car_dist_m: f32,
        cam_fwd: Vec3,
    ) {
        self.plate_verts.clear();
        self.icon_verts.clear();
        if notes.is_empty() || !car_dist_m.is_finite() || !cam_fwd.is_finite() {
            return;
        }
        let fwd = cam_fwd.normalize_or(Vec3::NEG_Z);
        // LH Y-up camera right = up × forward (`RBR!0x005745f0`) so UV u=0..1 maps screen left->right.
        let right_base = Vec3::Y.cross(fwd).normalize_or(Vec3::X);
        let up = Vec3::Y;

        // `0x00576680`: reset stacking state & iterate slots in reverse (`3..=0`).
        let mut prev_dist = 999_999.0f32;
        let mut stack_y_offset = 0.0f32;
        let mut prev_ground = Vec3::ZERO;

        let count = notes.len().min(Self::MAX_BILLBOARDS);
        for note in notes[..count].iter().rev() {
            let Some(style) = lookup_pacenote_3d_style(note.note_id) else {
                continue;
            };
            if !note.distance_m.is_finite() || !note.ground_pos_render.is_finite() {
                continue;
            }
            let (eval_dist, base_ground) = if (prev_dist - note.distance_m).abs() < 5.0 {
                stack_y_offset += 2.0;
                (prev_dist, prev_ground)
            } else {
                prev_dist = note.distance_m;
                prev_ground = note.ground_pos_render;
                stack_y_offset = 0.0;
                (note.distance_m, note.ground_pos_render)
            };

            let target_pos = base_ground + Vec3::Y * (2.0 + stack_y_offset);

            // 8-slot `0.02 m`/frame smooth-settle ring buffer (`RBR!0x00574440`).
            let settled_pos = if let Some(slot) = self
                .slots
                .iter_mut()
                .find(|s| s.occupied && s.key == note.stable_key)
            {
                if !slot.settled && note.ground_hit {
                    let delta = target_pos - slot.pos;
                    let dist = delta.length();
                    if dist <= 0.02 {
                        slot.pos = target_pos;
                        slot.settled = true;
                    } else {
                        slot.pos += (delta / dist) * 0.02;
                    }
                } else {
                    // Retail `0x005750c7 -> 0x005745ff`: both settled slots and unsettled misses
                    // follow `target_pos` directly instead of freezing on a stale slot position.
                    slot.pos = target_pos;
                }
                slot.pos
            } else {
                let idx = self.next_slot % self.slots.len();
                self.next_slot = self.next_slot.wrapping_add(1);
                self.slots[idx] = PacenoteSettleSlot {
                    key: note.stable_key,
                    pos: target_pos,
                    settled: false,
                    occupied: true,
                };
                target_pos
            };

            // Retail distance fade (`0x00574649`: 0% at <= 5 m, 100% at >= 25 m).
            let alpha = ((eval_dist - car_dist_m - 5.0) * 0.05).clamp(0.0, 1.0);
            if alpha <= 0.01 {
                continue;
            }

            // Quad 1: Tinted background plate (`0x4fd`, half ≈ 0.96 m = 48 px * 0.02).
            let plate_r = right_base * 0.96;
            let plate_u = up * 0.96;
            let plate_col = [style.rgb_srgb[0], style.rgb_srgb[1], style.rgb_srgb[2], alpha];
            push_billboard_gpu_quad(
                &mut self.plate_verts,
                settled_pos,
                plate_r,
                plate_u,
                [0.0, 0.0],
                [1.0, 1.0],
                plate_col,
            );

            // Quad 2: Foreground pacenote icon (`0.72 m` = 0.75x of plate, offset `-0.1 * cam_fwd`).
            let (uv0, uv1) = style.icon.cell_uvs(style.flip_x);
            let icon_center = settled_pos - fwd * 0.1;
            let icon_r = right_base * 0.72;
            let icon_u = up * 0.72;
            let icon_col = [1.0, 1.0, 1.0, alpha];
            push_billboard_gpu_quad(
                &mut self.icon_verts,
                icon_center,
                icon_r,
                icon_u,
                uv0,
                uv1,
                icon_col,
            );
        }
    }
}

fn push_billboard_gpu_quad(
    out: &mut Vec<GpuVertex>,
    center: Vec3,
    right: Vec3,
    up: Vec3,
    uv0: [f32; 2],
    uv1: [f32; 2],
    color: [f32; 4],
) {
    let corners = [
        (center - right + up, [uv0[0], uv0[1]]),
        (center + right + up, [uv1[0], uv0[1]]),
        (center + right - up, [uv1[0], uv1[1]]),
        (center - right - up, [uv0[0], uv1[1]]),
    ];
    for (p, uv) in corners {
        out.push(GpuVertex {
            position: p.to_array(),
            normal: [0.0, 1.0, 0.0],
            uv0: uv,
            uv1: uv,
            uv2: uv,
            uv3: uv,
            color,
            weights: [0.0, 0.0],
        });
    }
}

/// Generates a crisp procedural 64×64 rounded-rectangle plate sprite (`0x4fd` equivalent)
/// with antialiased edges and subtle border framing for 3D in-world pacenote billboards.
#[must_use]
pub fn generate_rounded_plate_rgba(size: u32) -> Vec<u8> {
    let sz = size.max(16);
    let mut out = vec![0u8; (sz * sz * 4) as usize];
    let inv = 2.0 / sz as f32;
    let half_box = 0.80f32;
    let corner_r = 0.16f32;
    for y in 0..sz {
        let ny = (y as f32 + 0.5) * inv - 1.0;
        for x in 0..sz {
            let nx = (x as f32 + 0.5) * inv - 1.0;
            let qx = nx.abs() - (half_box - corner_r);
            let qy = ny.abs() - (half_box - corner_r);
            let outside = qx.max(0.0).hypot(qy.max(0.0));
            let inside = qx.max(qy).min(0.0);
            let sdf = outside + inside - corner_r;
            let alpha = ((0.03 - sdf) / 0.06).clamp(0.0, 1.0);
            let border: f32 = if sdf > -0.09 { 0.82 } else { 1.0 };
            let c = (border * 255.0).round() as u8;
            let a = (alpha * 242.0).round() as u8;
            let idx = ((y * sz + x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&[c, c, c, a]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use rbr_formats::ini::{CarLightFlareDef, CarLightKind};

    use super::headlight_flare_damage_scale;

    fn make_flare(kind: CarLightKind, car_part: &str, pos: [f32; 3]) -> CarLightFlareDef {
        CarLightFlareDef {
            id: 0,
            kind,
            pos,
            normal: [0.0, 0.0, -1.0],
            color_rgb: [1.0, 0.96, 0.86],
            size: 0.28,
            car_part: car_part.to_string(),
            texture: "Light.tga".to_string(),
            fade_in_time_s: 1.0,
            fade_out_time_s: 1.0,
        }
    }

    #[test]
    fn fast_s5r1_headlight_flare_damage_scale_attenuates_per_side() {
        let lf = make_flare(CarLightKind::Headlight, "light_lf", [0.55, 0.62, -1.95]);
        let rf = make_flare(CarLightKind::Headlight, "light_rf", [-0.55, 0.62, -1.95]);
        let pos_left = make_flare(CarLightKind::Headlight, "light", [0.50, 0.62, -1.95]);
        let pos_right = make_flare(CarLightKind::Headlight, "light", [-0.50, 0.62, -1.95]);
        let center = make_flare(CarLightKind::Headlight, "light", [0.0, 0.62, -1.95]);
        let brake = make_flare(CarLightKind::Brake, "brake_lb", [0.55, 0.65, 1.95]);

        // Left smashed, right intact: left drops to 0.0, right stays 1.0.
        assert!((headlight_flare_damage_scale(&lf, [1.0, 0.0]) - 0.0).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&rf, [1.0, 0.0]) - 1.0).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&pos_left, [1.0, 0.0]) - 0.0).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&pos_right, [1.0, 0.0]) - 1.0).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&center, [1.0, 0.0]) - 0.5).abs() < 1e-6);

        // Partial damage scales smoothly; non-headlight flares stay 1.0; NaN stays safe 1.0.
        assert!((headlight_flare_damage_scale(&lf, [0.4, 0.8]) - 0.6).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&rf, [0.4, 0.8]) - 0.2).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&brake, [1.0, 1.0]) - 1.0).abs() < 1e-6);
        assert!((headlight_flare_damage_scale(&lf, [f32::NAN, 1.0]) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn s5b_m11_wet_reflection_quad_survives_90deg_roll_and_stays_above_ground() {
        use glam::Vec3;

        use crate::camera::Camera;

        let world_pos = Vec3::new(0.55, 0.65, -2.0);
        let car_ground_y = 0.0f32;
        let rolled_cam = Camera::look_at_with_up(
            Vec3::new(0.0, 1.2, -8.0),
            Vec3::new(0.0, 0.65, -2.0),
            Vec3::X, // 90° roll!
            60.0,
        );
        let to_cam = (rolled_cam.eye - world_pos).normalize();
        let cam_right = rolled_cam.right();
        let horiz_right = Vec3::Y.cross(to_cam).normalize_or(cam_right);
        let rx = horiz_right * 0.25;
        let bottom_y = car_ground_y + 0.03;
        let top_y = bottom_y + 0.50;
        let p0 = Vec3::new(world_pos.x, bottom_y, world_pos.z) - rx;
        let p1 = Vec3::new(world_pos.x, bottom_y, world_pos.z) + rx;
        let p2 = Vec3::new(world_pos.x, top_y, world_pos.z) + rx;
        let area = (p1 - p0).cross(p2 - p0).length();
        assert!(
            area > 0.20,
            "wet-road reflection quad must keep non-zero area under 90° camera roll (area={area})"
        );
        assert!(p0.y > car_ground_y && p1.y > car_ground_y && p2.y > car_ground_y);
        // Contrast: naive `cam_right` under 90° roll is nearly collinear with `Vec3::Y`!
        let naive_area = (cam_right * 0.50).cross(Vec3::Y * 0.50).length();
        assert!(naive_area < 0.05, "expected naive cam_right to collapse under 90° roll");
    }

    #[test]
    fn redbull_celebration_actors_gated_by_allow_flag_on_rally_school_track() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Maps/track-80_M.lbs").is_file() {
            return;
        }
        let cache = super::AssetCache::new(crate::DEFAULT_MAX_CACHE_BYTES);
        let opts = crate::StageLoadOptions::new("Maps/track-80_M");
        let mut s_driving = crate::load_stage_with_cache(&root, &opts, &mut |_, _| {}, None, &cache)
            .expect("load track-80_M");
        let mut s_celebrate = s_driving.clone();

        super::spawn_stage_start_marshals_with_options(&root, &mut s_driving, |_, _, y| y, &cache, false);
        super::spawn_stage_start_marshals_with_options(&root, &mut s_celebrate, |_, _, y| y, &cache, true);

        let driving_rb = s_driving
            .animated_characters
            .iter()
            .filter(|c| c.name.to_ascii_lowercase().contains("redbull"))
            .count();
        let celebrate_rb = s_celebrate
            .animated_characters
            .iter()
            .filter(|c| c.name.to_ascii_lowercase().contains("redbull"))
            .count();
        assert_eq!(
            driving_rb, 0,
            "normal driving must skip RBR!0x00569c42 redbull_* celebration actors"
        );
        assert!(
            celebrate_rb > 0,
            "allow_redbull_celebration=true must spawn track-80_M redbull_* celebration actors"
        );
    }

    #[test]
    fn stage1b3_l7_mirrored_animated_character_preserves_outward_normal() {
        use super::{Mat4, SceneData, Vec3, load_animated_character_into_scene};
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("SGS/richard.sgs").is_file() {
            return;
        }
        let mut s_id = SceneData::new();
        let mut s_mir = SceneData::new();
        load_animated_character_into_scene(&root, "SGS/richard.sgs", None, Mat4::IDENTITY, 0.0, &mut s_id)
            .expect("load identity richard.sgs");
        load_animated_character_into_scene(
            &root,
            "SGS/richard.sgs",
            None,
            Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0)),
            0.0,
            &mut s_mir,
        )
        .expect("load X-mirrored richard.sgs");
        assert_eq!(s_id.vertices.len(), s_mir.vertices.len());
        let mut checked = 0usize;
        for (vi, vm) in s_id.vertices.iter().zip(s_mir.vertices.iter()) {
            let ni = Vec3::from(vi.normal);
            let nm = Vec3::from(vm.normal);
            if ni.x.abs() > 0.5 && ni.y.abs() > 0.2 {
                // Under X reflection diag(-1, 1, 1), M^{-T} reflects X -> -X and keeps Y, Z unchanged!
                // Buggy extra `wn = -wn` leaves X unchanged and flips Y, Z inward.
                assert!(
                    (nm.x + ni.x).abs() < 1e-3 && (nm.y - ni.y).abs() < 1e-3,
                    "L7: mirrored character normal must equal M^{{-T}} * n (ni={ni:?}, nm={nm:?})"
                );
                checked += 1;
            }
        }
        assert!(checked > 10, "expected >=10 non-axial normals on richard.sgs, got {checked}");
    }

    #[test]
    fn stage1d_b4_pacenote_3d_billboards_style_stacking_settle_and_fade() {
        use super::{
            PacenoteBillboardInput, PacenoteBillboardManager, Vec3, generate_rounded_plate_rgba,
            lookup_pacenote_3d_style,
        };
        // Complete 33-entry retail `0x005721c0` parity checks.
        let hp_l = lookup_pacenote_3d_style(0).expect("hairpin left");
        let hp_r = lookup_pacenote_3d_style(11).expect("hairpin right");
        assert!(hp_l.flip_x && !hp_r.flip_x && hp_l.rgb_srgb == [1.0, 0.0, 0.0]);
        assert!(lookup_pacenote_3d_style(32).is_some());
        for skipped in [13, 15, 21, 22, 23, 24, 29, 30, 31] {
            assert!(lookup_pacenote_3d_style(skipped).is_none());
        }

        // Distance fade (`<=5m -> 0`, `15m -> 0.5`, `>=25m -> 1.0`) + `<5m` stacking (`+2m Y`).
        let mut mgr = PacenoteBillboardManager::new();
        let notes = [
            PacenoteBillboardInput {
                stable_key: 1,
                note_id: 2,
                distance_m: 15.0,
                ground_pos_render: Vec3::new(0.0, 1.0, -15.0),
                ground_hit: true,
            },
            PacenoteBillboardInput {
                stable_key: 2,
                note_id: 18,
                distance_m: 17.5, // within 5 m of note 1 -> stacks +2.0 m Y!
                ground_pos_render: Vec3::new(0.0, 1.0, -17.5),
                ground_hit: true,
            },
        ];
        mgr.build_billboards(&notes, 0.0, Vec3::NEG_Z);
        assert_eq!(mgr.plate_verts.len(), 8);
        assert_eq!(mgr.icon_verts.len(), 8);
        // Reverse iteration: note 2 (dist 17.5) is first at y = 1 + 2 = 3.0; note 1 stacks at y = 1 + 4 = 5.0.
        let y0 = 0.5 * (mgr.plate_verts[0].position[1] + mgr.plate_verts[2].position[1]);
        let y1 = 0.5 * (mgr.plate_verts[4].position[1] + mgr.plate_verts[6].position[1]);
        assert!((y1 - y0 - 2.0).abs() < 1e-4, "expected +2.0 m stack, got y0={y0}, y1={y1}");
        // LH Y-up handedness regression (H1): looking along -Z, camera right is -X (`Y × -Z = -X`),
        // so u=0 lies at +X (screen left) and u=1 lies at -X (screen right), never horizontally mirrored!
        let v_u0 = mgr.plate_verts[0];
        let v_u1 = mgr.plate_verts[1];
        assert!(
            v_u0.uv0[0] == 0.0 && v_u1.uv0[0] == 1.0 && v_u1.position[0] < v_u0.position[0],
            "billboard UV u=0->u=1 must run screen left->right (+X->-X when cam_fwd=-Z): u0={:?} u1={:?}",
            v_u0.position,
            v_u1.position
        );
        // Alpha at dist 17.5 - 0 - 5 = 12.5 * 0.05 = 0.625.
        assert!((mgr.plate_verts[0].color[3] - 0.625).abs() < 1e-4);
        // Quad 2 offset toward camera by -0.1 * cam_fwd = +0.1 Z.
        assert!((mgr.icon_verts[0].position[2] - mgr.plate_verts[0].position[2] - 0.1).abs() < 1e-4);

        // Smooth settle 0.02 m/frame on height update.
        let moved = [PacenoteBillboardInput {
            stable_key: 2,
            note_id: 18,
            distance_m: 30.0,
            ground_pos_render: Vec3::new(0.0, 2.0, -17.5), // +1.0 m jump
            ground_hit: true,
        }];
        mgr.build_billboards(&moved, 0.0, Vec3::NEG_Z);
        let y_stepped = 0.5 * (mgr.plate_verts[0].position[1] + mgr.plate_verts[2].position[1]);
        assert!((y_stepped - (y0 + 0.02)).abs() < 1e-4, "expected +0.02 m settle step, got {y_stepped}");

        // Unsettled `!ground_hit` regression (M5): follows `target_pos` instead of freezing stale slot pos.
        let missed = [PacenoteBillboardInput {
            stable_key: 2,
            note_id: 18,
            distance_m: 30.0,
            ground_pos_render: Vec3::new(0.0, 5.0, -17.5),
            ground_hit: false,
        }];
        mgr.build_billboards(&missed, 0.0, Vec3::NEG_Z);
        let y_missed = 0.5 * (mgr.plate_verts[0].position[1] + mgr.plate_verts[2].position[1]);
        assert!((y_missed - 7.0).abs() < 1e-4, "unsettled !ground_hit must follow target_pos=7.0, got {y_missed}");

        let plate = generate_rounded_plate_rgba(64);
        assert_eq!(plate.len(), 64 * 64 * 4);
        assert!(plate[(32 * 64 + 32) * 4 + 3] > 200);
        assert_eq!(plate[3], 0);
    }
}
