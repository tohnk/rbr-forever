//! Stage terrain, trackside prop, fence, brake-wall, and water-volume collision engine.
//!
//! Backed by:
//! - `.col` (`OC7R`) terrain BVH, 2D brake-wall tree (`RBR!0x004e4220`/`0x004e3a10`), and 64-byte
//!   water surface quads (`RBR!0x004fb110`/`0x004fb220`)
//! - `.mat` 16×16 surface maps (`RBR!0x004fe810` + `NGP!0x1004dfb0`)
//! - `.trk` chunk `(3, 0x16)` trackside shape collision meshes (trees, rocks, buildings, bendable
//!   saplings/bushes, breakable rally signs/logs/fences, spectator zones; `RBR!0x0046e300`)
//! - `.fnc` stage fence chains (`RBR!0x006038c0`, converted from LH Y-up render to RH Z-up physics)
//! - BTB/RX `CollisionModel == 0` terrain meshes and `CollisionModel == 1 | 2` KSH prop boxes
//!   (`rbr_rx.dll!0x1001dee0` `WriteKSH`)
//!
//! Coordinates are strictly in RBR Physics **RH Z-up** space (`+Z` up), matching `.col` vertices.

use std::collections::{BTreeSet, HashMap};
use std::fs;
use std::path::Path;

use glam::{Mat4, Quat, Vec2, Vec3};
use rbr_formats::btb::{BtbStage, is_btb_stage_dir};
use rbr_formats::col::{
    Aabb, BrakeWall, BrakeWallSegment, BvhNodeKind, ColChunk, ColFile, ColTriangle, WaterVolume,
};
use rbr_formats::fnc::FncFile;
use rbr_formats::mat::{MatFile, MaterialSet};
use rbr_formats::trk::{ShapeBounds, TrkFile};
use rbr_formats::xfile::{XMesh, parse_xforms};

use crate::render_to_phys;
use crate::surface::{StageSurface, SurfaceDatabase, SurfaceMaterial, SurfaceType};
use crate::{PhysicsError, Result};

/// RBR `SurfaceMaterial::flags` bit for bendable/compliant foliage & saplings (`FUN_004f4ac0`).
pub const SURFACE_FLAG_BENDABLE: u32 = 0x8;
/// RBR trackside `.trk` `surface_flag` identifying spectator safety zones (`FUN_0052c220`).
pub const SURFACE_FLAG_SPECTATOR: u8 = 200;

/// Physical interaction class of a collided stage surface or trackside object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CollisionObjectKind {
    /// Static stage terrain, road, banks, or ditches from `.col` / BTB `CollisionModel == 0`.
    Terrain,
    /// Solid immovable trackside obstacle (large trees, boulders, concrete walls, buildings, BTB `CollisionModel == 2`).
    RigidProp,
    /// Compliant `+BENDABLE` foliage, saplings, bushes, or small stumps (`RBR!0x0052b9f0` spring/cap).
    BendableProp,
    /// Soft damping volume such as Finland snowbanks (`SNOWWALLSC.KSH`, `RBR!0x0052c220` / `0x004f3950`).
    SoftDampingProp,
    /// Knockable / breakable prop (`.trk` `object_kind > 0`, `.fnc` fence panels, BTB `CollisionModel == 1`).
    BreakableProp {
        prop_id: u32,
        mass_kg: f32,
        very_soft: bool,
    },
    /// Spectator boundary volume (`surface_flag == 200`, `RBR!0x0052c220` / `0x004e8fa0`).
    SpectatorZone { prop_id: u32 },
}

/// Result of a chassis body segment query against BOTH stage terrain and trackside objects.
#[derive(Debug, Clone)]
pub struct ChassisHit {
    pub surface: SurfaceHit,
    pub object_kind: CollisionObjectKind,
}

/// Result of a 2D `.col` brake-wall corridor query (`RBR!0x004e3a10` / `0x004e3f10` / `0x004e4570`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeWallHit {
    /// Unit normal in XY pointing from the outer brake wall back toward the stage road.
    pub inward_normal: Vec2,
    /// Normalized `[0.0, 1.0]` penetration inside the `[inner, outer]` brake-wall ribbon quad
    /// (`0.0` at the inner edge, `1.0` at the outer wall) feeding `RBR!0x004e7ad0` `wall_friction`.
    pub ribbon_penetration: f32,
    /// Penetration depth inside the outer `BrakeWallBuffer` boundary zone (m, `>= 0.0`).
    pub outer_penetration_m: f32,
    /// `true` when bit `0x4000` marks a soft-only segment.
    pub soft_only: bool,
}

/// Result of a segment/ray collision hit against the stage `.col` mesh + `.mat` surface map.
#[derive(Debug, Clone)]
pub struct SurfaceHit {
    /// World hit position in physics RH Z-up space.
    pub position: Vec3,
    /// Unit surface normal pointing toward the ray origin (or upward for terrain).
    pub normal: Vec3,
    /// Normalized parameter along segment `start + dir * t` (`0.0..=1.0`).
    pub t: f32,
    /// Primary surface material ID sampled from `.mat` layer 0.
    pub surface_id_0: u8,
    /// Secondary surface material ID sampled from `.mat` layer 1.
    pub surface_id_1: u8,
    /// Blend weight `[0.0, 1.0]` between layer 0 (`0.0`) and layer 1 (`1.0`).
    pub layer_blend: f32,
    /// Dominant surface ID (`surface_id_1` if `layer_blend > 0.5 && surface_id_1 != 0`, else `surface_id_0`).
    pub primary_surface_id: u8,
    /// Blended surface physics properties resolved via [`SurfaceDatabase`].
    pub material: SurfaceMaterial,
    /// Per-vertex shading/depth factor (`0.0..=1.0`, `FUN_004fe810` `param_3[8]`).
    pub shading_depth: f32,
    /// Low/high bit 15 flags from `ColTriangle::flags_raw`.
    pub flags: (bool, bool),
}

struct TopNode {
    aabb: Aabb,
    kind: TopNodeKind,
}

enum TopNodeKind {
    Internal { left: usize, right: usize },
    Chunk { chunk_idx: usize },
}

#[derive(Debug, Clone, Copy)]
struct BtbColTri {
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    surface_id: u8,
}

#[derive(Debug, Clone, Copy)]
enum BtbNodeKind {
    Internal { left: usize, right: usize },
    Leaf { start: usize, count: usize },
}

#[derive(Debug, Clone, Copy)]
struct BtbBvhNode {
    aabb: Aabb,
    kind: BtbNodeKind,
}

#[derive(Debug, Clone)]
struct BtbCollisionBvh {
    tris: Vec<BtbColTri>,
    nodes: Vec<BtbBvhNode>,
}

#[derive(Debug, Clone, Copy)]
struct PropColTri {
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
}

#[derive(Debug, Clone, Default)]
struct TracksideCollisionBvh {
    tris: Vec<PropColTri>,
    nodes: Vec<BtbBvhNode>,
    instance_count: usize,
}

#[derive(Debug, Clone, Copy)]
struct WaterVolumeEntry {
    volume: WaterVolume,
    min_xy: [f32; 2],
    max_xy: [f32; 2],
}

/// Exact geometry and physical metadata for a knockable/moveable trackside or BTB KSH prop
/// (`rbr_rx.dll!0x1001dee0` `CollisionModel == 1 | Moveable == 1`, `.trk`, `.fnc`).
#[derive(Debug, Clone, Copy)]
pub struct BreakablePropSpec {
    /// Center position in physics RH Z-up world space (m).
    pub center_phys: Vec3,
    /// Initial world orientation in physics RH Z-up space.
    pub rot_phys: Quat,
    /// Box half-extents `(half_x, half_y, half_z)` in physics RH Z-up space (m).
    pub half_extents: Vec3,
    /// Mass in kg (derived from `colBox` volume or `physics.lsp` `Solid`).
    pub mass_kg: f32,
    /// Linear RGB tint for live 6-DOF tumbling rendering.
    pub color_rgb: [f32; 3],
    /// `true` for narrow fence posts/stakes, `false` for bales/markers/boxes.
    pub is_fence: bool,
}

/// Acceleration structure over a stage's `.col` root + subchunk BVHs (or BTB/RX triangle BVH),
/// trackside object BVHs (`.trk`, `.fnc`, BTB `CollisionModel == 1|2`), `.col` brake walls,
/// `.col` water volumes, and active surface material lookup.
#[derive(Debug, Clone)]
pub struct StageCollision {
    chunks: Vec<ColChunk>,
    top_bvh: Vec<TopNode>,
    material_set: Option<MaterialSet>,
    btb_bvh: Option<BtbCollisionBvh>,
    props_bvh: TracksideCollisionBvh,
    breakable_props: HashMap<u32, BreakablePropSpec>,
    brake_wall: Option<BrakeWall>,
    water_volumes: Vec<WaterVolumeEntry>,
    wet_water_volumes: Vec<WaterVolumeEntry>,
    wet_weather_active: bool,
    surfaces: SurfaceDatabase,
    dominant_surface: StageSurface,
}

impl std::fmt::Debug for TopNode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TopNode").field("aabb", &self.aabb).finish()
    }
}

impl Clone for TopNode {
    fn clone(&self) -> Self {
        Self {
            aabb: self.aabb,
            kind: match self.kind {
                TopNodeKind::Internal { left, right } => TopNodeKind::Internal { left, right },
                TopNodeKind::Chunk { chunk_idx } => TopNodeKind::Chunk { chunk_idx },
            },
        }
    }
}

/// How a stage's dominant [`StageSurface`] was determined.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StageSurfaceOutcome {
    /// Determined from explicit readable stage surface metadata (classic `.mat` material map
    /// backed by `SurfaceDatabase`, or BTB `track.ini` `[INFO].physics`).
    Explicit(StageSurface),
    /// Determined via default Gravel fallback because no surface sidecar exists (genuine
    /// `.col`-only classic stage without `.mat`, or BTB stage without `track.ini` / `[INFO].physics`).
    DefaultFallback(StageSurface),
}

impl StageSurfaceOutcome {
    #[must_use]
    pub const fn surface(self) -> StageSurface {
        match self {
            Self::Explicit(s) | Self::DefaultFallback(s) => s,
        }
    }

    #[must_use]
    pub const fn is_explicit(self) -> bool {
        matches!(self, Self::Explicit(_))
    }
}

impl StageCollision {
    /// Resolves the canonical [`StageSurface`] (`Tarmac` / `Gravel` / `Snow`) and provenance
    /// (`Explicit` vs `DefaultFallback`) for a classic or BTB/RX stage without loading
    /// `.col`/`.trk`/`.fnc` geometry or building BVHs.
    ///
    /// Returns `None` when stage assets are absent, an existing `.mat` / `track.ini` cannot be
    /// read or parsed (matching [`Self::load_stage`]), an explicit BTB `[INFO].physics` value is
    /// unrecognized, or non-zero `.mat` tile IDs cannot be classified by `surfaces`.
    #[must_use]
    pub fn resolve_stage_surface_detailed(
        stage_base_path: &Path,
        weather: &str,
        wear: &str,
        surfaces: &SurfaceDatabase,
    ) -> Option<StageSurfaceOutcome> {
        if is_btb_stage_dir(stage_base_path) {
            let btb = BtbStage::load_metadata(stage_base_path).ok()?;
            return match btb.info.physics_source {
                rbr_formats::btb::BtbPhysicsSource::Unreadable => None,
                rbr_formats::btb::BtbPhysicsSource::DefaultFallback => {
                    Some(StageSurfaceOutcome::DefaultFallback(StageSurface::Gravel))
                }
                rbr_formats::btb::BtbPhysicsSource::Explicit => match btb.info.physics.as_str() {
                    "tarmac" | "asphalt" => {
                        Some(StageSurfaceOutcome::Explicit(StageSurface::Tarmac))
                    }
                    "snow" | "ice" => Some(StageSurfaceOutcome::Explicit(StageSurface::Snow)),
                    "gravel" | "dirt" => Some(StageSurfaceOutcome::Explicit(StageSurface::Gravel)),
                    _ => None,
                },
            };
        }
        let col_path = stage_base_path.with_extension("col");
        let mat_path = stage_base_path.with_extension("mat");
        if fs::symlink_metadata(&mat_path).is_ok() {
            if !fs::metadata(&mat_path).is_ok_and(|m| m.is_file()) {
                return None;
            }
            let raw = fs::read(&mat_path).ok()?;
            let mat = MatFile::parse(&raw).ok()?;
            let material_set = mat
                .find_set(weather, wear)
                .or_else(|| mat.find_set("dry", "new"))
                .or_else(|| mat.sets.first())?;
            let surf = detect_dominant_surface_strict(material_set, surfaces)?;
            return Some(StageSurfaceOutcome::Explicit(surf));
        }
        if !col_path.is_file() {
            return None;
        }
        Some(StageSurfaceOutcome::DefaultFallback(StageSurface::Gravel))
    }

    /// Resolves the canonical [`StageSurface`] (`Tarmac` / `Gravel` / `Snow`) for a classic or
    /// BTB/RX stage using the exact same `.mat` / BTB metadata rules as [`Self::load_stage`],
    /// without loading `.col`/`.trk`/`.fnc` geometry or building BVHs.
    #[must_use]
    pub fn resolve_stage_surface(
        stage_base_path: &Path,
        weather: &str,
        wear: &str,
        surfaces: &SurfaceDatabase,
    ) -> Option<StageSurface> {
        Self::resolve_stage_surface_detailed(stage_base_path, weather, wear, surfaces)
            .map(StageSurfaceOutcome::surface)
    }

    /// Loads `<stage_stem>.col` and sibling `<stage_stem>.mat` (or a BTB/RX stage directory under
    /// `RX_CONTENT/Tracks/<stage>/`) along with `SurfaceDatabase`.
    pub fn load_stage(
        stage_base_path: &Path,
        weather: &str,
        wear: &str,
        surfaces: SurfaceDatabase,
    ) -> Result<Self> {
        if is_btb_stage_dir(stage_base_path) {
            return Self::load_btb_stage(stage_base_path, surfaces);
        }

        let col_path = stage_base_path.with_extension("col");
        if !col_path.is_file() {
            return Err(PhysicsError::MissingAsset(col_path.display().to_string()));
        }
        let col = ColFile::parse(&fs::read(&col_path)?)?;

        let mat_path = stage_base_path.with_extension("mat");
        let mat = if fs::symlink_metadata(&mat_path).is_ok() {
            if !fs::metadata(&mat_path).is_ok_and(|m| m.is_file()) {
                return Err(PhysicsError::InvalidData(format!(
                    "non-regular .mat sidecar: {}",
                    mat_path.display()
                )));
            }
            Some(MatFile::parse(&fs::read(&mat_path)?)?)
        } else {
            None
        };
        let material_set = mat.as_ref().and_then(|m| {
            m.find_set(weather, wear)
                .or_else(|| m.find_set("dry", "new"))
                .or_else(|| m.sets.first())
                .cloned()
        });

        let mut stage = Self::from_parts(col, material_set, surfaces);
        stage.set_wet_weather_active(weather.eq_ignore_ascii_case("wet"));

        // Load sibling trackside `.trk` shape collision meshes (`RBR!0x0046e300`) and `.fnc`
        // stage fences (`RBR!0x006038c0`) into the unified trackside prop BVH.
        let mut prop_tris = Vec::new();
        let mut next_prop_id = 1u32;
        let mut instance_count = 0usize;

        let trk_path = stage_base_path.with_extension("trk");
        if trk_path.is_file()
            && let Ok(raw) = fs::read(&trk_path)
            && let Ok(trk) = TrkFile::parse(&raw)
        {
            append_trk_props(
                &trk,
                &stage.surfaces,
                &mut prop_tris,
                &mut next_prop_id,
                &mut instance_count,
            );
        }

        let fnc_path = stage_base_path.with_extension("fnc");
        if fnc_path.is_file()
            && let Ok(raw) = fs::read(&fnc_path)
            && let Ok(fnc) = FncFile::parse(&raw)
        {
            append_fnc_props(
                &fnc,
                &mut prop_tris,
                &mut next_prop_id,
                &mut instance_count,
            );
        }

        stage.props_bvh = build_prop_bvh(prop_tris, instance_count);
        Ok(stage)
    }

    /// Loads collision triangles directly from a BTB/RX stage (`objectlist.ini` objects with
    /// `CollisionModel == 0`, transformed by `.xform` and swapped `(x, y, z) -> (x, z, y)` into
    /// RH Z-up physics space per `rbr_rx.dll!0x10022770`, with `mat.ini` 16×16 surface IDs, plus
    /// `CollisionModel == 1|2` KSH `colBox` prop boxes per `rbr_rx.dll!0x1001dee0`).
    ///
    /// Provenance: rbr_rx_dll:0x10022770, rbr_rx_dll:0x10022c10, rbr_rx_dll:0x1001dee0
    pub fn load_btb_stage(stage_dir: &Path, surfaces: SurfaceDatabase) -> Result<Self> {
        let btb = BtbStage::load_metadata(stage_dir)?;
        let mut objs_zip = btb.open_objects_archive()?;

        let dominant_surface = match btb.info.physics.as_str() {
            "tarmac" | "asphalt" => StageSurface::Tarmac,
            "snow" | "ice" => StageSurface::Snow,
            _ => StageSurface::Gravel,
        };
        // Default RBR material ID fallback when a BTB surface has no mat.ini mapping.
        let default_surface_id: u8 = match dominant_surface {
            StageSurface::Tarmac => 53,
            StageSurface::Snow => 103,
            StageSurface::Gravel => 69,
        };

        let mut mesh_cache: HashMap<String, Option<XMesh>> = HashMap::new();
        let mut tris: Vec<BtbColTri> = Vec::with_capacity(65_536);
        let mut prop_tris: Vec<PropColTri> = Vec::with_capacity(8_192);
        let mut breakable_props: HashMap<u32, BreakablePropSpec> = HashMap::new();
        let mut next_prop_id = 1u32;
        let mut prop_instances = 0usize;

        for obj in &btb.objects {
            // `rbr_rx.dll!0x10022770` (`col.cpp!LoadGeometry`): visible `CollisionModel == 0`
            // objects feed static `.col` terrain geometry.
            // `rbr_rx.dll!0x1001dee0` (`WriteKSH`): `CollisionModel == 1 | 2` objects (often
            // invisible `obj_coll_*` proxies with `colBox`) feed solid/moveable KSH props.
            if obj.collision_model == 0 && obj.visible {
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

                let xforms = objs_zip
                    .read_by_basename(&format!("{}.xform", obj.xform_stem))
                    .and_then(|raw| parse_xforms(&raw).ok())
                    .unwrap_or_else(|| vec![Mat4::IDENTITY.to_cols_array()]);

                // `rbr_rx.dll!0x1001dc40` (`ReadClones`): instance count comes from `.xform` byte
                // size (`len / 64`), ignoring stale `cloneCount` values in `objectlist.ini`.
                for raw_xf in &xforms {
                    let m = Mat4::from_cols_array(raw_xf);
                    for (tri_i, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
                        if i0 == i1 || i1 == i2 || i0 == i2 {
                            continue;
                        }
                        let (Some(&p0), Some(&p1), Some(&p2)) = (
                            mesh.positions.get(i0 as usize),
                            mesh.positions.get(i1 as usize),
                            mesh.positions.get(i2 as usize),
                        ) else {
                            continue;
                        };
                        let w0 = m.transform_point3(Vec3::from(p0));
                        let w1 = m.transform_point3(Vec3::from(p1));
                        let w2 = m.transform_point3(Vec3::from(p2));
                        // Swap Y/Z from BTB LH Y-up to RBR Physics RH Z-up (`FUN_10022770`).
                        let v0 = Vec3::new(w0.x, w0.z, w0.y);
                        let v1 = Vec3::new(w1.x, w1.z, w1.y);
                        let v2 = Vec3::new(w2.x, w2.z, w2.y);

                        let mat_idx = mesh.tri_materials.get(tri_i).copied().unwrap_or(0) as usize;
                        let surface_id = mesh
                            .materials
                            .get(mat_idx)
                            .and_then(|xm| btb.mat_map_for_material(&xm.texture_name))
                            .map(|mm| {
                                let uv0 = mesh.uv0.get(i0 as usize).copied().unwrap_or([0.5, 0.5]);
                                let uv1 = mesh.uv0.get(i1 as usize).copied().unwrap_or([0.5, 0.5]);
                                let uv2 = mesh.uv0.get(i2 as usize).copied().unwrap_or([0.5, 0.5]);
                                let u = (uv0[0] + uv1[0] + uv2[0]) / 3.0;
                                let v = (uv0[1] + uv1[1] + uv2[1]) / 3.0;
                                let sampled = mm.sample_uv(u, v);
                                if sampled == 0 { default_surface_id } else { sampled }
                            })
                            .unwrap_or(default_surface_id);

                        tris.push(BtbColTri {
                            v0,
                            v1,
                            v2,
                            surface_id,
                        });
                    }
                }
            } else if obj.collision_model == 1 || obj.collision_model == 2 {
                // `rbr_rx.dll!0x1001dee0` (`WriteKSH`): build local BTB Y-up box from `colBox`
                // (`x in [-fx/2, fx/2]`, `y in [-0.05*fy, fy]`, `z in [-fz/2, fz/2]`), or fall back
                // to the `.x` mesh AABB when `colBox` is omitted.
                let local_bounds = if let Some([fx, fy, fz]) = obj.col_box {
                    let hx = (fx.abs() * 0.5).max(0.02);
                    let hy = fy.abs().max(0.10);
                    let hz = (fz.abs() * 0.5).max(0.02);
                    Some((Vec3::new(-hx, -0.05 * hy, -hz), Vec3::new(hx, hy, hz)))
                } else {
                    let mesh_opt = mesh_cache
                        .entry(obj.file_stem.clone())
                        .or_insert_with(|| {
                            objs_zip
                                .read_by_basename(&format!("{}.x", obj.file_stem))
                                .and_then(|raw| XMesh::parse(&raw).ok())
                        });
                    mesh_opt.as_ref().and_then(|mesh| {
                        if mesh.positions.is_empty() {
                            return None;
                        }
                        let mut bmin = Vec3::splat(f32::INFINITY);
                        let mut bmax = Vec3::splat(f32::NEG_INFINITY);
                        for &p in &mesh.positions {
                            let v = Vec3::from(p);
                            bmin = bmin.min(v);
                            bmax = bmax.max(v);
                        }
                        // `rbr_rx.dll!0x1001dee0` (`WriteKSH`) centers `.x` mesh fallback AABBs.
                        let center = (bmin + bmax) * 0.5;
                        Some((bmin - center, bmax - center))
                    })
                };

                let Some((bmin, bmax)) = local_bounds else {
                    continue;
                };

                let xforms = objs_zip
                    .read_by_basename(&format!("{}.xform", obj.xform_stem))
                    .and_then(|raw| parse_xforms(&raw).ok())
                    .unwrap_or_else(|| vec![Mat4::IDENTITY.to_cols_array()]);

                let is_moveable = obj.collision_model == 1 || obj.moveable;
                let local_size = (bmax - bmin).abs();
                let box_vol = (local_size.x * local_size.y * local_size.z).max(0.01);
                let prop_mass_kg = (box_vol * 95.0).clamp(6.0, 90.0);
                let very_soft = prop_mass_kg < 25.0;
                let half_extents_phys = Vec3::new(
                    (local_size.x * 0.5).clamp(0.04, 2.0),
                    (local_size.z * 0.5).clamp(0.04, 2.0),
                    (local_size.y * 0.5).clamp(0.04, 2.0),
                );
                let low_stem = obj.file_stem.to_ascii_lowercase();
                let color_rgb = if low_stem.contains("bale") || low_stem.contains("hay") {
                    [0.78, 0.66, 0.28]
                } else if low_stem.contains("cone") || low_stem.contains("sign") {
                    [0.92, 0.36, 0.12]
                } else {
                    [0.72, 0.54, 0.32]
                };
                for raw_xf in &xforms {
                    let m = Mat4::from_cols_array(raw_xf);
                    let prop_id = next_prop_id;
                    next_prop_id = next_prop_id.saturating_add(1);
                    prop_instances += 1;
                    let kind = if is_moveable {
                        CollisionObjectKind::BreakableProp {
                            prop_id,
                            mass_kg: prop_mass_kg,
                            very_soft,
                        }
                    } else {
                        CollisionObjectKind::RigidProp
                    };
                    // Transform the 8 BTB Y-up box corners via `.xform` and swap Y/Z into RH Z-up.
                    let corners_btb = [
                        Vec3::new(bmin.x, bmin.y, bmin.z),
                        Vec3::new(bmax.x, bmin.y, bmin.z),
                        Vec3::new(bmin.x, bmin.y, bmax.z),
                        Vec3::new(bmax.x, bmin.y, bmax.z),
                        Vec3::new(bmin.x, bmax.y, bmin.z),
                        Vec3::new(bmax.x, bmax.y, bmin.z),
                        Vec3::new(bmin.x, bmax.y, bmax.z),
                        Vec3::new(bmax.x, bmax.y, bmax.z),
                    ];
                    let c: [Vec3; 8] = std::array::from_fn(|k| {
                        let w = m.transform_point3(corners_btb[k]);
                        Vec3::new(w.x, w.z, w.y)
                    });
                    if is_moveable {
                        let center_phys = c.iter().copied().sum::<Vec3>() * 0.125;
                        let fwd_btb = m.transform_vector3(Vec3::Z);
                        let yaw_phys = fwd_btb.z.atan2(fwd_btb.x) - std::f32::consts::FRAC_PI_2;
                        breakable_props.insert(
                            prop_id,
                            BreakablePropSpec {
                                center_phys,
                                rot_phys: Quat::from_rotation_z(yaw_phys),
                                half_extents: half_extents_phys,
                                mass_kg: prop_mass_kg,
                                color_rgb,
                                is_fence: half_extents_phys.x < 0.15 && half_extents_phys.y < 0.15,
                            },
                        );
                    }
                    push_box_triangles(&c, 31, kind, prop_id, &mut prop_tris);
                }
            }
        }

        let btb_bvh = build_btb_bvh(tris);
        let props_bvh = build_prop_bvh(prop_tris, prop_instances);
        Ok(Self {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: Some(btb_bvh),
            props_bvh,
            breakable_props,
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces,
            dominant_surface,
        })
    }

    /// Builds a `StageCollision` directly from parsed `.col`, optional `.mat` set, and `SurfaceDatabase`.
    #[must_use]
    pub fn from_parts(
        col: ColFile,
        material_set: Option<MaterialSet>,
        surfaces: SurfaceDatabase,
    ) -> Self {
        let mut brake_wall = col.root.brake_wall.clone();
        let mut water_volumes: Vec<WaterVolumeEntry> = col
            .root
            .water_volumes
            .iter()
            .copied()
            .map(WaterVolumeEntry::from_volume)
            .collect();
        let mut wet_water_volumes: Vec<WaterVolumeEntry> = col
            .root
            .wet_water_volumes
            .iter()
            .copied()
            .map(WaterVolumeEntry::from_volume)
            .collect();

        let mut chunks = Vec::with_capacity(col.subchunks.len() + 1);
        if !col.root.triangles.is_empty() && !col.root.bvh_nodes.is_empty() {
            chunks.push(col.root);
        }
        for sub in col.subchunks {
            if brake_wall.is_none() && sub.brake_wall.is_some() {
                brake_wall = sub.brake_wall.clone();
            }
            for &wv in &sub.water_volumes {
                water_volumes.push(WaterVolumeEntry::from_volume(wv));
            }
            for &wv in &sub.wet_water_volumes {
                wet_water_volumes.push(WaterVolumeEntry::from_volume(wv));
            }
            if !sub.triangles.is_empty() && !sub.bvh_nodes.is_empty() {
                chunks.push(sub);
            }
        }

        let mut chunk_entries: Vec<(usize, Aabb, Vec3)> = chunks
            .iter()
            .enumerate()
            .map(|(idx, c)| {
                let aabb = c.bvh_nodes[0].aabb;
                let center = (Vec3::from(aabb.min) + Vec3::from(aabb.max)) * 0.5;
                (idx, aabb, center)
            })
            .collect();

        let mut top_bvh = Vec::with_capacity(chunk_entries.len().saturating_mul(2));
        if !chunk_entries.is_empty() {
            build_top_bvh(&mut chunk_entries, &mut top_bvh);
        }

        let dominant_surface = detect_dominant_surface(material_set.as_ref(), &surfaces);

        Self {
            chunks,
            top_bvh,
            material_set,
            btb_bvh: None,
            props_bvh: TracksideCollisionBvh::default(),
            breakable_props: HashMap::new(),
            brake_wall,
            water_volumes,
            wet_water_volumes,
            wet_weather_active: false,
            surfaces,
            dominant_surface,
        }
    }

    #[must_use]
    pub const fn dominant_surface(&self) -> StageSurface {
        self.dominant_surface
    }

    #[must_use]
    pub fn surfaces(&self) -> &SurfaceDatabase {
        &self.surfaces
    }

    #[must_use]
    pub fn chunk_count(&self) -> usize {
        if self.btb_bvh.is_some() {
            1
        } else {
            self.chunks.len()
        }
    }

    #[must_use]
    pub fn total_triangles(&self) -> usize {
        if let Some(btb) = &self.btb_bvh {
            btb.tris.len()
        } else {
            self.chunks.iter().map(|c| c.triangles.len()).sum()
        }
    }

    /// Number of trackside prop triangles loaded from `.trk`, `.fnc`, and BTB `CollisionModel == 1|2`.
    #[must_use]
    pub fn prop_triangle_count(&self) -> usize {
        self.props_bvh.tris.len()
    }

    /// Number of placed trackside prop/fence instances loaded into the stage collision world.
    #[must_use]
    pub fn prop_instance_count(&self) -> usize {
        self.props_bvh.instance_count
    }

    /// Looks up exact geometry/mass metadata for a moveable/breakable prop by `prop_id`.
    #[must_use]
    pub fn breakable_prop_spec(&self, prop_id: u32) -> Option<BreakablePropSpec> {
        self.breakable_props.get(&prop_id).copied()
    }

    /// Number of registered dynamic/moveable BTB/KSH prop metadata entries.
    #[must_use]
    pub fn breakable_prop_spec_count(&self) -> usize {
        self.breakable_props.len()
    }

    /// Number of decoded 2D `.col` brake-wall segments.
    #[must_use]
    pub fn brake_wall_segment_count(&self) -> usize {
        self.brake_wall.as_ref().map_or(0, |bw| bw.segments.len())
    }

    /// Enables or disables `.col` v4 wet-weather-only water volumes (`RBR!0x004fdff0`: active only
    /// when weather condition == Wet).
    pub fn set_wet_weather_active(&mut self, active: bool) {
        self.wet_weather_active = active;
    }

    #[must_use]
    pub const fn wet_weather_active(&self) -> bool {
        self.wet_weather_active
    }

    /// Number of currently active `.col` water surface volumes (permanent + wet-only when wet).
    #[must_use]
    pub fn water_volume_count(&self) -> usize {
        self.water_volumes.len()
            + if self.wet_weather_active {
                self.wet_water_volumes.len()
            } else {
                0
            }
    }

    /// Number of permanent `.col` water volumes (always active).
    #[must_use]
    pub fn permanent_water_volume_count(&self) -> usize {
        self.water_volumes.len()
    }

    /// Number of wet-only `.col` v4 water volumes (active only when `wet_weather_active()`).
    #[must_use]
    pub fn wet_only_water_volume_count(&self) -> usize {
        self.wet_water_volumes.len()
    }

    /// Appends a synthetic axis-aligned box obstacle (in RH Z-up space) into the trackside prop
    /// BVH and rebuilds the prop BVH. Useful for deterministic collision & damage tests.
    pub fn add_synthetic_prop_box(
        &mut self,
        min: Vec3,
        max: Vec3,
        surface_id: u8,
        kind: CollisionObjectKind,
    ) {
        let prop_id = match kind {
            CollisionObjectKind::BreakableProp { prop_id, .. }
            | CollisionObjectKind::SpectatorZone { prop_id } => prop_id,
            _ => (self.props_bvh.instance_count as u32).saturating_add(1),
        };
        let corners = [
            Vec3::new(min.x, min.y, min.z),
            Vec3::new(max.x, min.y, min.z),
            Vec3::new(min.x, max.y, min.z),
            Vec3::new(max.x, max.y, min.z),
            Vec3::new(min.x, min.y, max.z),
            Vec3::new(max.x, min.y, max.z),
            Vec3::new(min.x, max.y, max.z),
            Vec3::new(max.x, max.y, max.z),
        ];
        push_box_triangles(&corners, surface_id, kind, prop_id, &mut self.props_bvh.tris);
        self.props_bvh.instance_count += 1;
        let tris = std::mem::take(&mut self.props_bvh.tris);
        self.props_bvh = build_prop_bvh(tris, self.props_bvh.instance_count);
    }

    /// Appends a synthetic rotated box (e.g. an angled bank or wall) into the trackside prop BVH.
    pub fn add_synthetic_oriented_box(
        &mut self,
        center: Vec3,
        half_extents: Vec3,
        yaw_rad: f32,
        surface_id: u8,
        kind: CollisionObjectKind,
    ) {
        let prop_id = match kind {
            CollisionObjectKind::BreakableProp { prop_id, .. }
            | CollisionObjectKind::SpectatorZone { prop_id } => prop_id,
            _ => (self.props_bvh.instance_count as u32).saturating_add(1),
        };
        let rot = Quat::from_rotation_z(yaw_rad);
        let hx = half_extents.x;
        let hy = half_extents.y;
        let hz = half_extents.z;
        let local = [
            Vec3::new(-hx, -hy, -hz),
            Vec3::new(hx, -hy, -hz),
            Vec3::new(-hx, hy, -hz),
            Vec3::new(hx, hy, -hz),
            Vec3::new(-hx, -hy, hz),
            Vec3::new(hx, -hy, hz),
            Vec3::new(-hx, hy, hz),
            Vec3::new(hx, hy, hz),
        ];
        let corners: [Vec3; 8] = std::array::from_fn(|k| center + rot * local[k]);
        if let CollisionObjectKind::BreakableProp {
            prop_id: pid,
            mass_kg,
            very_soft,
        } = kind
        {
            self.breakable_props.insert(
                pid,
                BreakablePropSpec {
                    center_phys: center,
                    rot_phys: rot,
                    half_extents,
                    mass_kg,
                    color_rgb: if very_soft {
                        [0.92, 0.42, 0.14]
                    } else {
                        [0.78, 0.66, 0.28]
                    },
                    is_fence: half_extents.x < 0.15 && half_extents.y < 0.15,
                },
            );
        }
        push_box_triangles(&corners, surface_id, kind, prop_id, &mut self.props_bvh.tris);
        self.props_bvh.instance_count += 1;
        let tris = std::mem::take(&mut self.props_bvh.tris);
        self.props_bvh = build_prop_bvh(tris, self.props_bvh.instance_count);
    }

    /// Appends a synthetic horizontal water surface quad at elevation `surface_z` (RH Z-up).
    pub fn add_synthetic_water_volume(
        &mut self,
        min_x: f32,
        min_y: f32,
        max_x: f32,
        max_y: f32,
        surface_z: f32,
    ) {
        let wv = WaterVolume {
            vertices: [
                [min_x, min_y, surface_z, 0.0],
                [max_x, min_y, surface_z, 0.0],
                [max_x, max_y, surface_z, 0.0],
                [min_x, max_y, surface_z, 0.0],
            ],
        };
        self.water_volumes.push(WaterVolumeEntry::from_volume(wv));
    }

    /// Appends a synthetic 2D `.col` brake-wall segment (`outer_a -> outer_b`, inward normal
    /// `normalize(dy, -dx)` pointing toward the stage road).
    pub fn add_synthetic_brake_wall_segment(
        &mut self,
        outer_a: Vec2,
        outer_b: Vec2,
        ribbon_width_m: f32,
    ) {
        let d = outer_b - outer_a;
        let len = d.length().max(1e-5);
        let n = Vec2::new(d.y / len, -d.x / len);
        let inner_a = outer_a + n * ribbon_width_m;
        let inner_b = outer_b + n * ribbon_width_m;
        let seg = BrakeWallSegment {
            inner_a: inner_a.to_array(),
            inner_b: inner_b.to_array(),
            outer_a: outer_a.to_array(),
            outer_b: outer_b.to_array(),
            inward_normal: n.to_array(),
            soft_only: false,
        };
        let bw = self.brake_wall.get_or_insert_with(|| BrakeWall {
            vertices: Vec::new(),
            nodes: Vec::new(),
            leaf_segment_indices: Vec::new(),
            segments: Vec::new(),
        });
        let seg_idx = bw.segments.len();
        bw.segments.push(seg);
        // Rebuild a single-leaf root node covering all synthetic segments.
        let mut min_xy = Vec2::splat(f32::INFINITY);
        let mut max_xy = Vec2::splat(f32::NEG_INFINITY);
        for s in &bw.segments {
            for pt in [s.inner_a, s.inner_b, s.outer_a, s.outer_b] {
                let v = Vec2::from(pt);
                min_xy = min_xy.min(v);
                max_xy = max_xy.max(v);
            }
        }
        bw.leaf_segment_indices.push(seg_idx);
        bw.nodes = vec![rbr_formats::col::BrakeWallNode {
            center: ((min_xy + max_xy) * 0.5).to_array(),
            half_extents: ((max_xy - min_xy) * 0.5 + Vec2::splat(1.0)).to_array(),
            leaf_start: 0,
            leaf_count: bw.leaf_segment_indices.len(),
            left_child: None,
            right_child: None,
        }];
    }

    /// Queries the water immersion depth (m, `>= 0.0`) at `pos_phys` against `.col` water volumes
    /// (`RichardBurnsRally_SSE.exe!0x004fb110` / `0x004e7ad0` / `0x004fdff0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004fb110, rbr_sse_non4gb:0x004fb220, rbr_sse_non4gb:0x004fdff0
    #[must_use]
    pub fn query_water_depth(&self, pos_phys: Vec3) -> f32 {
        let mut best_depth = 0.0f32;
        let active_wet = if self.wet_weather_active {
            self.wet_water_volumes.as_slice()
        } else {
            &[]
        };
        for wv in self.water_volumes.iter().chain(active_wet.iter()) {
            if pos_phys.x < wv.min_xy[0]
                || pos_phys.x > wv.max_xy[0]
                || pos_phys.y < wv.min_xy[1]
                || pos_phys.y > wv.max_xy[1]
            {
                continue;
            }
            if let Some(surface_z) = wv.volume.surface_z_if_inside(pos_phys.x, pos_phys.y) {
                let depth = surface_z - pos_phys.z;
                if depth > 0.0 && depth < 3.5 {
                    best_depth = best_depth.max(depth);
                }
            }
        }
        best_depth
    }

    /// Queries the `.col` 2D brake-wall BVH (`RBR!0x004e3f10`, `0x004e3a10`, `0x004e4570`) around `pos_xy`.
    ///
    /// Tests BOTH:
    /// 1. Exact 4-edge convex quad containment inside `[inner_a, outer_a, inner_b, outer_b]`
    ///    yielding `ribbon_penetration` in `[0.0, 1.0]` for `RBR!0x004e7ad0` (`wall_friction`), and
    /// 2. Outer wall proximity within `buffer_m` (`BrakeWallBuffer = 2.0 m`) yielding
    ///    `outer_penetration_m` for the outer stage boundary restoring stop.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e3f10, rbr_sse_non4gb:0x004e3a10, rbr_sse_non4gb:0x004e4570
    #[must_use]
    pub fn query_brake_wall(&self, pos_xy: Vec2, buffer_m: f32) -> Option<BrakeWallHit> {
        let bw = self.brake_wall.as_ref()?;
        if bw.nodes.is_empty() {
            return None;
        }
        let search_half = buffer_m + 10.0;
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        let mut best: Option<BrakeWallHit> = None;
        let max_visits = bw.nodes.len().saturating_mul(2).max(64);
        let mut visits = 0usize;
        while sp > 0 && visits < max_visits {
            visits += 1;
            sp -= 1;
            let Some(node) = bw.nodes.get(stack[sp]) else {
                continue;
            };
            if (pos_xy.x - node.center[0]).abs() > node.half_extents[0] + search_half
                || (pos_xy.y - node.center[1]).abs() > node.half_extents[1] + search_half
            {
                continue;
            }
            if node.leaf_count > 0 {
                let slice = &bw.leaf_segment_indices[node.leaf_start..node.leaf_start + node.leaf_count];
                for &seg_idx in slice {
                    let seg = bw.segments[seg_idx];
                    let v0 = Vec2::from(seg.inner_a);
                    let v1 = Vec2::from(seg.outer_a);
                    let v2 = Vec2::from(seg.inner_b);
                    let v3 = Vec2::from(seg.outer_b);
                    let n = Vec2::from(seg.inward_normal);

                    // 1. Exact 4-edge brake-wall quad test (`RBR!0x004e4570`):
                    let ex1 = v1.x - v0.x;
                    let ey1 = v1.y - v0.y;
                    let ey2 = v3.y - v1.y;
                    let nx = -(v3.x - v1.x);
                    let px = pos_xy.x - v1.x;
                    let py = pos_xy.y - v1.y;
                    let qx = pos_xy.x - v2.x;
                    let qy = pos_xy.y - v2.y;
                    let inside_quad = py * -ex1 + px * ey1 > 0.0
                        && py * nx + px * ey2 > 0.0
                        && qy * -(v2.x - v3.x) + qx * (v2.y - v3.y) > 0.0
                        && qy * -(v0.x - v2.x) + qx * (v0.y - v2.y) > 0.0;

                    let signed_dist = (pos_xy - v1).dot(n);
                    let along_w = -(n.y * ey1 + n.x * ex1);
                    let ribbon_pen = if inside_quad && along_w > 1e-4 {
                        (1.0 - signed_dist / along_w).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };

                    // 2. Outer wall boundary buffer (`-8.0 m .. buffer_m`).
                    let ab = v3 - v1;
                    let ab_len_sq = ab.length_squared();
                    let u = if ab_len_sq > 1e-4 {
                        (pos_xy - v1).dot(ab) / ab_len_sq
                    } else {
                        -1.0
                    };
                    let outer_pen = if (-0.05..=1.05).contains(&u)
                        && (-8.0..buffer_m).contains(&signed_dist)
                    {
                        (buffer_m - signed_dist).max(0.0)
                    } else {
                        0.0
                    };

                    if ribbon_pen > 0.0 || outer_pen > 0.0 {
                        let cand = BrakeWallHit {
                            inward_normal: n,
                            ribbon_penetration: if outer_pen > 0.0 {
                                ribbon_pen.max(1.0)
                            } else {
                                ribbon_pen
                            },
                            outer_penetration_m: outer_pen,
                            soft_only: seg.soft_only,
                        };
                        let better = best.as_ref().is_none_or(|prev| {
                            cand.outer_penetration_m > prev.outer_penetration_m
                                || (cand.outer_penetration_m == prev.outer_penetration_m
                                    && cand.ribbon_penetration > prev.ribbon_penetration)
                        });
                        if better {
                            best = Some(cand);
                        }
                    }
                }
            } else {
                if let Some(l) = node.left_child
                    && sp < stack.len()
                {
                    stack[sp] = l;
                    sp += 1;
                }
                if let Some(r) = node.right_child
                    && sp < stack.len()
                {
                    stack[sp] = r;
                    sp += 1;
                }
            }
        }
        best
    }

    /// Casts a chassis body probe segment `start -> end` against BOTH stage terrain and trackside
    /// props (`.trk`, `.fnc`, BTB `CollisionModel == 1|2`), ignoring any knocked-down prop IDs in
    /// `ignored_props`.
    #[must_use]
    pub fn raycast_chassis_segment(
        &self,
        start: Vec3,
        end: Vec3,
        ignored_props: &BTreeSet<u32>,
    ) -> Option<ChassisHit> {
        let terrain_hit = self.raycast_segment(start, end);
        let max_t = terrain_hit.as_ref().map_or(1.000_01, |h| h.t);
        if let Some(prop_hit) = self.raycast_props(start, end, max_t, ignored_props) {
            return Some(prop_hit);
        }
        terrain_hit.map(|surface| ChassisHit {
            surface,
            object_kind: CollisionObjectKind::Terrain,
        })
    }

    fn raycast_props(
        &self,
        start: Vec3,
        end: Vec3,
        max_t: f32,
        ignored_props: &BTreeSet<u32>,
    ) -> Option<ChassisHit> {
        if self.props_bvh.nodes.is_empty() {
            return None;
        }
        let dir = end - start;
        if dir.length_squared() <= 1e-12 {
            return None;
        }
        let inv_dir = Vec3::new(
            if dir.x.abs() > 1e-12 { 1.0 / dir.x } else { f32::INFINITY },
            if dir.y.abs() > 1e-12 { 1.0 / dir.y } else { f32::INFINITY },
            if dir.z.abs() > 1e-12 { 1.0 / dir.z } else { f32::INFINITY },
        );

        let mut best_t = max_t;
        let mut best_normal = Vec3::Z;
        let mut best_tri_idx = 0usize;
        let mut found = false;

        let mut stack = [0usize; 96];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.props_bvh.nodes[stack[sp]];
            if !ray_intersects_aabb(start, inv_dir, best_t, &node.aabb) {
                continue;
            }
            match node.kind {
                BtbNodeKind::Internal { left, right } => {
                    if sp + 2 <= stack.len() {
                        stack[sp] = left;
                        stack[sp + 1] = right;
                        sp += 2;
                    }
                }
                BtbNodeKind::Leaf { start: s, count } => {
                    for idx in s..s + count {
                        let tri = &self.props_bvh.tris[idx];
                        if tri.prop_id != 0 && ignored_props.contains(&tri.prop_id) {
                            continue;
                        }
                        if let Some((t, _, _, n)) =
                            intersect_segment_triangle(start, dir, tri.v0, tri.v1, tri.v2, best_t)
                        {
                            best_t = t;
                            best_normal = n;
                            best_tri_idx = idx;
                            found = true;
                        }
                    }
                }
            }
        }

        if !found {
            return None;
        }
        let tri = &self.props_bvh.tris[best_tri_idx];
        let pos = start + dir * best_t;
        let mut normal = best_normal.normalize_or(Vec3::Z);
        if normal.dot(dir) > 0.0 {
            normal = -normal;
        }
        let material = self.surfaces.material(tri.surface_id);
        Some(ChassisHit {
            surface: SurfaceHit {
                position: pos,
                normal,
                t: best_t,
                surface_id_0: tri.surface_id,
                surface_id_1: tri.surface_id,
                layer_blend: 0.0,
                primary_surface_id: tri.surface_id,
                material,
                shading_depth: 0.0,
                flags: (false, false),
            },
            object_kind: tri.kind,
        })
    }

    /// Casts a line segment `start -> end` in physics RH Z-up space and returns the closest hit
    /// (`t` in `[0.0, 1.0]`).
    #[must_use]
    pub fn raycast_segment(&self, start: Vec3, end: Vec3) -> Option<SurfaceHit> {
        if let Some(btb) = &self.btb_bvh {
            return self.raycast_btb(btb, start, end);
        }
        if self.top_bvh.is_empty() {
            return None;
        }
        let dir = end - start;
        let len_sq = dir.length_squared();
        if len_sq <= 1e-12 {
            return None;
        }
        let inv_dir = Vec3::new(
            if dir.x.abs() > 1e-12 { 1.0 / dir.x } else { f32::INFINITY },
            if dir.y.abs() > 1e-12 { 1.0 / dir.y } else { f32::INFINITY },
            if dir.z.abs() > 1e-12 { 1.0 / dir.z } else { f32::INFINITY },
        );

        let mut best = BestHit {
            t: 1.000_01,
            b1: 0.0,
            b2: 0.0,
            normal: Vec3::Z,
            chunk_idx: 0,
            tri_idx: 0,
            found: false,
        };

        let mut top_stack = [0usize; 64];
        let mut top_sp = 0usize;
        top_stack[0] = 0;
        top_sp += 1;

        while top_sp > 0 {
            top_sp -= 1;
            let node = &self.top_bvh[top_stack[top_sp]];
            if !ray_intersects_aabb(start, inv_dir, best.t, &node.aabb) {
                continue;
            }
            match node.kind {
                TopNodeKind::Internal { left, right } => {
                    if top_sp + 2 <= top_stack.len() {
                        top_stack[top_sp] = left;
                        top_stack[top_sp + 1] = right;
                        top_sp += 2;
                    }
                }
                TopNodeKind::Chunk { chunk_idx } => {
                    self.raycast_chunk(chunk_idx, start, dir, inv_dir, &mut best);
                }
            }
        }

        if !best.found {
            return None;
        }

        let chunk = &self.chunks[best.chunk_idx];
        let tri = chunk.triangles[best.tri_idx];
        let pos = start + dir * best.t;
        let mut normal = best.normal.normalize_or(Vec3::Z);
        // Orient surface normal toward the incoming ray origin so single-sided or inverted
        // terrain triangles always push wheels/chassis out cleanly.
        if normal.dot(dir) > 0.0 {
            normal = -normal;
        }

        let (u0, v0) = tri.material_layer0_uv(best.b1, best.b2);
        let (u1, v1) = tri.material_layer1_uv(best.b1, best.b2);
        let layer_blend = tri.layer_blend(best.b1, best.b2);
        let shading_depth = tri.shading_depth(best.b1, best.b2);

        let (surface_id_0, surface_id_1) = match &self.material_set {
            Some(set) => (
                set.sample_uv_ngp(tri.material_maps[0], u0, v0),
                set.sample_uv_ngp(tri.material_maps[1], u1, v1),
            ),
            None => (0, 0),
        };
        let primary_surface_id = if layer_blend > 0.5 && surface_id_1 != 0 {
            surface_id_1
        } else if surface_id_0 != 0 {
            surface_id_0
        } else {
            surface_id_1
        };
        let material = self.blend_surface_material(surface_id_0, surface_id_1, layer_blend);

        Some(SurfaceHit {
            position: pos,
            normal,
            t: best.t,
            surface_id_0,
            surface_id_1,
            layer_blend,
            primary_surface_id,
            material,
            shading_depth,
            flags: (tri.flag_low_bit15(), tri.flag_high_bit15()),
        })
    }

    /// Queries the ground surface directly below `(x, y)` starting from `z_hint + 1.1` down to
    /// `z_hint - 25.0` (staying below overhead start tents, gantries, and bridge decks).
    #[must_use]
    pub fn ground_below(&self, x: f32, y: f32, z_hint: f32) -> Option<SurfaceHit> {
        self.raycast_segment(
            Vec3::new(x, y, z_hint + 1.1),
            Vec3::new(x, y, z_hint - 25.0),
        )
    }

    fn blend_surface_material(&self, id0: u8, id1: u8, blend: f32) -> SurfaceMaterial {
        let m0 = self.surfaces.material(id0);
        if id1 == 0 || id1 == id0 || blend <= 0.01 {
            return m0;
        }
        let m1 = self.surfaces.material(id1);
        let w = blend.clamp(0.0, 1.0);
        let dominant = if w > 0.5 { &m1 } else { &m0 };
        SurfaceMaterial {
            id: dominant.id,
            name: dominant.name.clone(),
            surface_type: dominant.surface_type,
            grip_static: m0.grip_static * (1.0 - w) + m1.grip_static * w,
            grip_kinetic: m0.grip_kinetic * (1.0 - w) + m1.grip_kinetic * w,
            grip_static_soil: m0.grip_static_soil * (1.0 - w) + m1.grip_static_soil * w,
            grip_kinetic_soil: m0.grip_kinetic_soil * (1.0 - w) + m1.grip_kinetic_soil * w,
            sink_factor: m0.sink_factor * (1.0 - w) + m1.sink_factor * w,
            solid_ground_offset: m0.solid_ground_offset * (1.0 - w) + m1.solid_ground_offset * w,
            soil_thickness: m0.soil_thickness * (1.0 - w) + m1.soil_thickness * w,
            soil_density: m0.soil_density * (1.0 - w) + m1.soil_density * w,
            rolling_resistance: m0.rolling_resistance * (1.0 - w) + m1.rolling_resistance * w,
            bump_frequency: m0.bump_frequency * (1.0 - w) + m1.bump_frequency * w,
            bump_amplitude: m0.bump_amplitude * (1.0 - w) + m1.bump_amplitude * w,
            wetness: m0.wetness * (1.0 - w) + m1.wetness * w,
            coll_my_high: m0.coll_my_high * (1.0 - w) + m1.coll_my_high * w,
            coll_my_low: m0.coll_my_low * (1.0 - w) + m1.coll_my_low * w,
            restitution_high: m0.restitution_high * (1.0 - w) + m1.restitution_high * w,
            restitution_low: m0.restitution_low * (1.0 - w) + m1.restitution_low * w,
            flags: dominant.flags,
            from_ngp_dll: m0.from_ngp_dll || m1.from_ngp_dll,
        }
    }

    fn raycast_chunk(
        &self,
        chunk_idx: usize,
        start: Vec3,
        dir: Vec3,
        inv_dir: Vec3,
        best: &mut BestHit,
    ) {
        let chunk = &self.chunks[chunk_idx];
        let mut stack = [0usize; 64];
        let mut sp = 0usize;
        stack[0] = 0;
        sp += 1;

        let max_visits = chunk.bvh_nodes.len().saturating_mul(2).max(64);
        let mut visits = 0usize;
        while sp > 0 && visits < max_visits {
            visits += 1;
            sp -= 1;
            let Some(node) = chunk.bvh_nodes.get(stack[sp]) else {
                continue;
            };
            if !ray_intersects_aabb(start, inv_dir, best.t, &node.aabb) {
                continue;
            }
            match node.kind {
                BvhNodeKind::Internal {
                    left_child,
                    right_child,
                    ..
                } => {
                    if let Some(l) = left_child
                        && sp < stack.len()
                    {
                        stack[sp] = l;
                        sp += 1;
                    }
                    if let Some(r) = right_child
                        && sp < stack.len()
                    {
                        stack[sp] = r;
                        sp += 1;
                    }
                }
                BvhNodeKind::Leaf {
                    first_tri,
                    tri_count,
                } => {
                    for ti in first_tri..first_tri + tri_count {
                        let Some(tri): Option<&ColTriangle> = chunk.triangles.get(ti) else {
                            break;
                        };
                        let (Some(&p0), Some(&p1), Some(&p2)) = (
                            chunk.vertices.get(tri.indices[0] as usize),
                            chunk.vertices.get(tri.indices[1] as usize),
                            chunk.vertices.get(tri.indices[2] as usize),
                        ) else {
                            continue;
                        };
                        let v0 = Vec3::from(p0);
                        let v1 = Vec3::from(p1);
                        let v2 = Vec3::from(p2);
                        if let Some((t, b1, b2, normal)) =
                            intersect_segment_triangle(start, dir, v0, v1, v2, best.t)
                        {
                            best.t = t;
                            best.b1 = b1;
                            best.b2 = b2;
                            best.normal = normal;
                            best.chunk_idx = chunk_idx;
                            best.tri_idx = ti;
                            best.found = true;
                        }
                    }
                }
                BvhNodeKind::ExternalPlaceholder { .. } => {}
            }
        }
    }
}

struct BestHit {
    t: f32,
    b1: f32,
    b2: f32,
    normal: Vec3,
    chunk_idx: usize,
    tri_idx: usize,
    found: bool,
}

fn build_top_bvh(entries: &mut [(usize, Aabb, Vec3)], nodes: &mut Vec<TopNode>) -> usize {
    let mut bounds = entries[0].1;
    for (_, aabb, _) in &entries[1..] {
        bounds = union_aabb(&bounds, aabb);
    }

    if entries.len() == 1 {
        let idx = nodes.len();
        nodes.push(TopNode {
            aabb: bounds,
            kind: TopNodeKind::Chunk {
                chunk_idx: entries[0].0,
            },
        });
        return idx;
    }

    let extent = Vec3::from(bounds.max) - Vec3::from(bounds.min);
    let axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };

    let mid = entries.len() / 2;
    entries.select_nth_unstable_by(mid, |a, b| a.2[axis].total_cmp(&b.2[axis]));

    let my_idx = nodes.len();
    nodes.push(TopNode {
        aabb: bounds,
        kind: TopNodeKind::Internal { left: 0, right: 0 },
    });
    let (left_slice, right_slice) = entries.split_at_mut(mid);
    let left = build_top_bvh(left_slice, nodes);
    let right = build_top_bvh(right_slice, nodes);
    nodes[my_idx].kind = TopNodeKind::Internal { left, right };
    my_idx
}

fn union_aabb(a: &Aabb, b: &Aabb) -> Aabb {
    Aabb {
        min: [
            a.min[0].min(b.min[0]),
            a.min[1].min(b.min[1]),
            a.min[2].min(b.min[2]),
        ],
        max: [
            a.max[0].max(b.max[0]),
            a.max[1].max(b.max[1]),
            a.max[2].max(b.max[2]),
        ],
    }
}

#[inline]
fn ray_intersects_aabb(origin: Vec3, inv_dir: Vec3, max_t: f32, aabb: &Aabb) -> bool {
    let mut tmin = 0.0f32;
    let mut tmax = max_t;

    for axis in 0..3 {
        let inv = inv_dir[axis];
        if inv.is_infinite() {
            if origin[axis] < aabb.min[axis] || origin[axis] > aabb.max[axis] {
                return false;
            }
        } else {
            let t1 = (aabb.min[axis] - origin[axis]) * inv;
            let t2 = (aabb.max[axis] - origin[axis]) * inv;
            let lo = t1.min(t2);
            let hi = t1.max(t2);
            tmin = tmin.max(lo);
            tmax = tmax.min(hi);
            if tmax < tmin {
                return false;
            }
        }
    }
    true
}

/// Möller–Trumbore double-sided segment-triangle intersection returning `(t, b1, b2, unnormalized_normal)`.
#[inline]
fn intersect_segment_triangle(
    origin: Vec3,
    dir: Vec3,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    max_t: f32,
) -> Option<(f32, f32, f32, Vec3)> {
    const EPS: f32 = 1e-7;
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < EPS {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = origin - v0;
    let b1 = tvec.dot(pvec) * inv_det;
    if !(-1e-5..=1.0 + 1e-5).contains(&b1) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let b2 = dir.dot(qvec) * inv_det;
    if b2 < -1e-5 || b1 + b2 > 1.0 + 1e-5 {
        return None;
    }
    let t = e2.dot(qvec) * inv_det;
    if t < 0.0 || t > max_t {
        return None;
    }
    Some((t, b1.clamp(0.0, 1.0), b2.clamp(0.0, 1.0), e1.cross(e2)))
}

#[inline]
const fn classify_surface_votes(tarmac: usize, gravel: usize, snow: usize) -> StageSurface {
    if snow >= tarmac && snow >= gravel && snow > 0 {
        StageSurface::Snow
    } else if tarmac > gravel {
        StageSurface::Tarmac
    } else {
        StageSurface::Gravel
    }
}

fn detect_dominant_surface_strict(
    set: &MaterialSet,
    surfaces: &SurfaceDatabase,
) -> Option<StageSurface> {
    let lower_name = set.name.to_ascii_lowercase();
    if lower_name.contains("arctic") || lower_name.contains("snow") {
        return Some(StageSurface::Snow);
    }
    let mut tarmac = 0usize;
    let mut gravel = 0usize;
    let mut snow = 0usize;
    let mut unknown = 0usize;
    for tile in &set.maps {
        for &cell in &tile.cells {
            if cell == 0 {
                continue;
            }
            let Some(mat) = surfaces.get_material(cell) else {
                unknown += 1;
                continue;
            };
            match mat.surface_type {
                SurfaceType::Tarmac => tarmac += 1,
                SurfaceType::Snow => snow += 1,
                SurfaceType::Gravel | SurfaceType::Dirt => gravel += 1,
                SurfaceType::Grass | SurfaceType::RoughOrUndefined => {}
            }
        }
    }
    let winner = classify_surface_votes(tarmac, gravel, snow);
    if unknown > 0 {
        // Reject authority whenever unknown material IDs could change the winner under ANY
        // category assignment, which also ensures exact parity with `detect_dominant_surface`
        // (whose fallback classifies unknown IDs as Gravel).
        if classify_surface_votes(tarmac + unknown, gravel, snow) != winner
            || classify_surface_votes(tarmac, gravel + unknown, snow) != winner
            || classify_surface_votes(tarmac, gravel, snow + unknown) != winner
        {
            return None;
        }
    }
    if detect_dominant_surface(Some(set), surfaces) != winner {
        return None;
    }
    Some(winner)
}

fn detect_dominant_surface(
    mat_set: Option<&MaterialSet>,
    surfaces: &SurfaceDatabase,
) -> StageSurface {
    let Some(set) = mat_set else {
        return StageSurface::Gravel;
    };
    let lower_name = set.name.to_ascii_lowercase();
    if lower_name.contains("arctic") || lower_name.contains("snow") {
        return StageSurface::Snow;
    }
    let mut tarmac = 0usize;
    let mut gravel = 0usize;
    let mut snow = 0usize;
    for tile in &set.maps {
        for &cell in &tile.cells {
            if cell == 0 {
                continue;
            }
            match surfaces.material(cell).surface_type {
                SurfaceType::Tarmac => tarmac += 1,
                SurfaceType::Snow => snow += 1,
                SurfaceType::Gravel | SurfaceType::Dirt => gravel += 1,
                SurfaceType::Grass | SurfaceType::RoughOrUndefined => {}
            }
        }
    }
    if snow >= tarmac && snow >= gravel && snow > 0 {
        StageSurface::Snow
    } else if tarmac > gravel {
        StageSurface::Tarmac
    } else {
        StageSurface::Gravel
    }
}

impl StageCollision {

    fn raycast_btb(&self, btb: &BtbCollisionBvh, start: Vec3, end: Vec3) -> Option<SurfaceHit> {
        if btb.nodes.is_empty() {
            return None;
        }
        let dir = end - start;
        if dir.length_squared() <= 1e-12 {
            return None;
        }
        let inv_dir = Vec3::new(
            if dir.x.abs() > 1e-12 { 1.0 / dir.x } else { f32::INFINITY },
            if dir.y.abs() > 1e-12 { 1.0 / dir.y } else { f32::INFINITY },
            if dir.z.abs() > 1e-12 { 1.0 / dir.z } else { f32::INFINITY },
        );

        let mut best_t = 1.000_01f32;
        let mut best_normal = Vec3::Z;
        let mut best_surf = 0u8;
        let mut found = false;

        let mut stack = [0usize; 96];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &btb.nodes[stack[sp]];
            if !ray_intersects_aabb(start, inv_dir, best_t, &node.aabb) {
                continue;
            }
            match node.kind {
                BtbNodeKind::Internal { left, right } => {
                    if sp + 2 <= stack.len() {
                        stack[sp] = left;
                        stack[sp + 1] = right;
                        sp += 2;
                    }
                }
                BtbNodeKind::Leaf { start: s, count } => {
                    for tri in &btb.tris[s..s + count] {
                        if let Some((t, _, _, n)) =
                            intersect_segment_triangle(start, dir, tri.v0, tri.v1, tri.v2, best_t)
                        {
                            best_t = t;
                            best_normal = n;
                            best_surf = tri.surface_id;
                            found = true;
                        }
                    }
                }
            }
        }

        if !found {
            return None;
        }
        let pos = start + dir * best_t;
        let mut normal = best_normal.normalize_or(Vec3::Z);
        if normal.dot(dir) > 0.0 {
            normal = -normal;
        }
        let material = self.surfaces.material(best_surf);
        Some(SurfaceHit {
            position: pos,
            normal,
            t: best_t,
            surface_id_0: best_surf,
            surface_id_1: best_surf,
            layer_blend: 0.0,
            primary_surface_id: best_surf,
            material,
            shading_depth: 0.0,
            flags: (false, false),
        })
    }
}

fn tri_aabb(t: &BtbColTri) -> Aabb {
    let min = t.v0.min(t.v1).min(t.v2);
    let max = t.v0.max(t.v1).max(t.v2);
    Aabb {
        min: min.to_array(),
        max: max.to_array(),
    }
}

fn build_btb_bvh(mut tris: Vec<BtbColTri>) -> BtbCollisionBvh {
    let mut nodes = Vec::with_capacity((tris.len() / 4).max(16));
    if !tris.is_empty() {
        let len = tris.len();
        build_btb_bvh_rec(&mut tris, 0, len, &mut nodes);
    }
    BtbCollisionBvh { tris, nodes }
}

fn build_btb_bvh_rec(
    tris: &mut [BtbColTri],
    start: usize,
    count: usize,
    nodes: &mut Vec<BtbBvhNode>,
) -> usize {
    let mut aabb = tri_aabb(&tris[start]);
    for tri in &tris[start + 1..start + count] {
        aabb = union_aabb(&aabb, &tri_aabb(tri));
    }

    let node_idx = nodes.len();
    if count <= 8 {
        nodes.push(BtbBvhNode {
            aabb,
            kind: BtbNodeKind::Leaf { start, count },
        });
        return node_idx;
    }

    let ext = [
        aabb.max[0] - aabb.min[0],
        aabb.max[1] - aabb.min[1],
        aabb.max[2] - aabb.min[2],
    ];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };

    let mid = count / 2;
    tris[start..start + count].select_nth_unstable_by(mid, |a, b| {
        let ca = a.v0[axis] + a.v1[axis] + a.v2[axis];
        let cb = b.v0[axis] + b.v1[axis] + b.v2[axis];
        ca.total_cmp(&cb)
    });

    nodes.push(BtbBvhNode {
        aabb,
        kind: BtbNodeKind::Leaf { start: 0, count: 0 },
    });
    let left = build_btb_bvh_rec(tris, start, mid, nodes);
    let right = build_btb_bvh_rec(tris, start + mid, count - mid, nodes);
    nodes[node_idx].kind = BtbNodeKind::Internal { left, right };
    node_idx
}

impl WaterVolumeEntry {
    fn from_volume(volume: WaterVolume) -> Self {
        let (min_xy, max_xy) = volume.xy_bounds();
        Self {
            volume,
            min_xy,
            max_xy,
        }
    }
}

/// Emits the 12 triangles of a hexahedron given its 8 world-space corners ordered
/// `[000, 100, 010, 110, 001, 101, 011, 111]`.
fn push_box_triangles(
    c: &[Vec3; 8],
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
    out: &mut Vec<PropColTri>,
) {
    const FACES: [[usize; 3]; 12] = [
        [0, 2, 3], [0, 3, 1], // -Z
        [4, 5, 7], [4, 7, 6], // +Z
        [0, 1, 5], [0, 5, 4], // -Y
        [2, 6, 7], [2, 7, 3], // +Y
        [0, 4, 6], [0, 6, 2], // -X
        [1, 3, 7], [1, 7, 5], // +X
    ];
    for [a, b, d] in FACES {
        out.push(PropColTri {
            v0: c[a],
            v1: c[b],
            v2: c[d],
            surface_id,
            kind,
            prop_id,
        });
    }
}

/// Maps `.trk` chunk `(3, 0x16)` `object_kind` and `surface_flag` to [`CollisionObjectKind`]
/// using the `"Solid"` mass table from `Physics/physics.lsp` and `RBR!0x004f4ac0` / `0x0052c220`.
fn classify_trk_object(
    object_kind: u32,
    surface_flag: u8,
    prop_id: u32,
    surfaces: &SurfaceDatabase,
) -> CollisionObjectKind {
    if object_kind == 0 {
        if surface_flag == SURFACE_FLAG_SPECTATOR {
            return CollisionObjectKind::SpectatorZone { prop_id };
        }
        let mat = surfaces.material(surface_flag);
        if (mat.flags & SURFACE_FLAG_BENDABLE) != 0 {
            return CollisionObjectKind::BendableProp;
        }
        return CollisionObjectKind::RigidProp;
    }
    let (mass_kg, very_soft) = match object_kind {
        1 => (5.0, true),     // TRAFFIC_CONE / red flags / warning triangles (InvMass 0.2)
        2 => (3000.0, false), // PIG / heavy pig fence (InvMass 0.000333)
        3 => (10.0, true),    // STREET_SIGN / standard rally sign / light wooden fence (InvMass 0.1)
        6 => (100.0, false),  // BANNER_FENCE (InvMass 0.01)
        7 => (33.3, false),   // LOG (InvMass 0.03)
        8 => (1000.0, false), // LOG_POLE (InvMass 0.001)
        9 => (333.3, false),  // WOODEN_FENCE_BAR (InvMass 0.003)
        10 => (2000.0, false), // WOODEN_FENCE_POLE (InvMass 0.0005)
        _ => (50.0, false),
    };
    CollisionObjectKind::BreakableProp {
        prop_id,
        mass_kg,
        very_soft,
    }
}

fn append_trk_props(
    trk: &TrkFile,
    surfaces: &SurfaceDatabase,
    out: &mut Vec<PropColTri>,
    next_prop_id: &mut u32,
    instance_count: &mut usize,
) {
    for mesh in &trk.shape_meshes {
        if mesh.instances.is_empty() {
            continue;
        }
        let has_mesh = !mesh.vertices.is_empty() && !mesh.triangles.is_empty();
        // Bounds-only `.trk` shapes (`SNOWWALLSC.KSH`, `SPECTATORCOLLISION.KSH`) have 0 mesh
        // triangles and carry an OBB (`center`, `half_extents`) for `CDampingCollision` (`FUN_004f3950`).
        let damping_obb = if !has_mesh {
            match mesh.bounds {
                ShapeBounds::Aabb { min: center, max: half_extents } => {
                    Some((Vec3::from(center), Vec3::from(half_extents).abs()))
                }
                ShapeBounds::Sphere { center, radius } => {
                    Some((Vec3::from(center), Vec3::splat(radius.abs())))
                }
                ShapeBounds::None => None,
            }
        } else {
            None
        };
        if !has_mesh && damping_obb.is_none() {
            continue;
        }

        for inst in &mesh.instances {
            let prop_id = *next_prop_id;
            *next_prop_id = next_prop_id.saturating_add(1);
            *instance_count += 1;

            let pos = Vec3::from(inst.position);
            let scale = Vec3::from(inst.scale);
            let q_raw = Quat::from_xyzw(
                inst.rotation_quat[0],
                inst.rotation_quat[1],
                inst.rotation_quat[2],
                inst.rotation_quat[3],
            );
            let rot = if q_raw.length_squared() > 1e-6 {
                q_raw.normalize()
            } else {
                Quat::IDENTITY
            };

            if let Some((center, half)) = damping_obb {
                let kind = if mesh.surface_flag == SURFACE_FLAG_SPECTATOR {
                    CollisionObjectKind::SpectatorZone { prop_id }
                } else {
                    CollisionObjectKind::SoftDampingProp
                };
                let bmin = center - half;
                let bmax = center + half;
                let local = [
                    Vec3::new(bmin.x, bmin.y, bmin.z),
                    Vec3::new(bmax.x, bmin.y, bmin.z),
                    Vec3::new(bmin.x, bmax.y, bmin.z),
                    Vec3::new(bmax.x, bmax.y, bmin.z),
                    Vec3::new(bmin.x, bmin.y, bmax.z),
                    Vec3::new(bmax.x, bmin.y, bmax.z),
                    Vec3::new(bmin.x, bmax.y, bmax.z),
                    Vec3::new(bmax.x, bmax.y, bmax.z),
                ];
                let corners: [Vec3; 8] = std::array::from_fn(|k| pos + rot * (local[k] * scale));
                let stored_id = match kind {
                    CollisionObjectKind::SpectatorZone { .. } => prop_id,
                    _ => 0,
                };
                push_box_triangles(&corners, mesh.surface_flag, kind, stored_id, out);
                continue;
            }

            let kind = classify_trk_object(mesh.object_kind, mesh.surface_flag, prop_id, surfaces);
            for tri in &mesh.triangles {
                let (Some(&v0), Some(&v1), Some(&v2)) = (
                    mesh.vertices.get(tri.indices[0] as usize),
                    mesh.vertices.get(tri.indices[1] as usize),
                    mesh.vertices.get(tri.indices[2] as usize),
                ) else {
                    continue;
                };
                let w0 = pos + rot * (Vec3::from(v0) * scale);
                let w1 = pos + rot * (Vec3::from(v1) * scale);
                let w2 = pos + rot * (Vec3::from(v2) * scale);
                let surf = if mesh.surface_flag != 0 {
                    mesh.surface_flag
                } else if tri.material != 255 {
                    tri.material
                } else {
                    0
                };
                out.push(PropColTri {
                    v0: w0,
                    v1: w1,
                    v2: w2,
                    surface_id: surf,
                    kind,
                    prop_id: match kind {
                        CollisionObjectKind::BreakableProp { .. }
                        | CollisionObjectKind::SpectatorZone { .. } => prop_id,
                        _ => 0,
                    },
                });
            }
        }
    }
}

fn append_fnc_props(
    fnc: &FncFile,
    out: &mut Vec<PropColTri>,
    next_prop_id: &mut u32,
    instance_count: &mut usize,
) {
    const FENCE_HEIGHT_M: f32 = 1.15;
    for chain in &fnc.fences {
        if chain.posts.len() < 2 {
            continue;
        }
        for seg in chain.posts.windows(2) {
            // `.fnc` post positions are stored in LH Y-up render space (`FUN_006038c0`);
            // convert to RH Z-up physics space via `render_to_phys` (`(x, y, z) -> (x, z, y)`).
            let p0 = render_to_phys(Vec3::from(seg[0].position));
            let p1 = render_to_phys(Vec3::from(seg[1].position));
            let span_sq = (p1 - p0).length_squared();
            if !(0.04..=225.0).contains(&span_sq) {
                continue;
            }
            let prop_id = *next_prop_id;
            *next_prop_id = next_prop_id.saturating_add(1);
            *instance_count += 1;

            let kind = CollisionObjectKind::BreakableProp {
                prop_id,
                mass_kg: 35.0,
                very_soft: false,
            };
            let t0 = p0 + Vec3::new(0.0, 0.0, FENCE_HEIGHT_M);
            let t1 = p1 + Vec3::new(0.0, 0.0, FENCE_HEIGHT_M);
            // Wooden fence panel (`surface_id = 59` `Trunk_Small` / wood friction).
            out.push(PropColTri {
                v0: p0,
                v1: p1,
                v2: t1,
                surface_id: 59,
                kind,
                prop_id,
            });
            out.push(PropColTri {
                v0: p0,
                v1: t1,
                v2: t0,
                surface_id: 59,
                kind,
                prop_id,
            });
        }
    }
}

fn prop_tri_aabb(t: &PropColTri) -> Aabb {
    let min = t.v0.min(t.v1).min(t.v2);
    let max = t.v0.max(t.v1).max(t.v2);
    Aabb {
        min: min.to_array(),
        max: max.to_array(),
    }
}

fn build_prop_bvh(mut tris: Vec<PropColTri>, instance_count: usize) -> TracksideCollisionBvh {
    let mut nodes = Vec::with_capacity((tris.len() / 4).max(16));
    if !tris.is_empty() {
        let len = tris.len();
        build_prop_bvh_rec(&mut tris, 0, len, &mut nodes);
    }
    TracksideCollisionBvh {
        tris,
        nodes,
        instance_count,
    }
}

fn build_prop_bvh_rec(
    tris: &mut [PropColTri],
    start: usize,
    count: usize,
    nodes: &mut Vec<BtbBvhNode>,
) -> usize {
    let mut aabb = prop_tri_aabb(&tris[start]);
    for tri in &tris[start + 1..start + count] {
        aabb = union_aabb(&aabb, &prop_tri_aabb(tri));
    }

    let node_idx = nodes.len();
    if count <= 8 {
        nodes.push(BtbBvhNode {
            aabb,
            kind: BtbNodeKind::Leaf { start, count },
        });
        return node_idx;
    }

    let ext = [
        aabb.max[0] - aabb.min[0],
        aabb.max[1] - aabb.min[1],
        aabb.max[2] - aabb.min[2],
    ];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };

    let mid = count / 2;
    tris[start..start + count].select_nth_unstable_by(mid, |a, b| {
        let ca = a.v0[axis] + a.v1[axis] + a.v2[axis];
        let cb = b.v0[axis] + b.v1[axis] + b.v2[axis];
        ca.total_cmp(&cb)
    });

    nodes.push(BtbBvhNode {
        aabb,
        kind: BtbNodeKind::Leaf { start: 0, count: 0 },
    });
    let left = build_prop_bvh_rec(tris, start, mid, nodes);
    let right = build_prop_bvh_rec(tris, start + mid, count - mid, nodes);
    nodes[node_idx].kind = BtbNodeKind::Internal { left, right };
    node_idx
}

#[cfg(test)]
mod tests {
    use super::*;
    use rbr_formats::col::{BvhNode, ColChunk};

    #[test]
    fn raycast_hits_synthetic_plane_and_samples_mat() {
        let chunk = ColChunk {
            file_offset: 0,
            version: 4,
            kind: 1,
            tree_path: 0,
            vertices: vec![
                [-10.0, -10.0, 2.0],
                [10.0, -10.0, 2.0],
                [0.0, 10.0, 2.0],
            ],
            bvh_nodes: vec![BvhNode {
                aabb: Aabb {
                    min: [-10.0, -10.0, 1.9],
                    max: [10.0, 10.0, 2.1],
                },
                flags_raw: 1,
                kind: BvhNodeKind::Leaf {
                    first_tri: 0,
                    tri_count: 1,
                },
            }],
            triangles: vec![ColTriangle {
                indices: [0, 1, 2],
                flags_raw: 0,
                material_maps: [0, 0],
                packed_uvs: [0x00, 0x0F, 0xF0, 0, 0, 0],
            }],
            has_brake_wall: false,
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
        };
        let col = ColFile {
            root: chunk,
            subchunks: Vec::new(),
        };
        let mut cells = [37u8; 256];
        cells[0] = 65;
        let mat_set = MaterialSet {
            name: "standard dry new".to_string(),
            maps: vec![rbr_formats::mat::MaterialMapTile {
                width: 16,
                height: 16,
                cells,
            }],
        };

        let stage = StageCollision::from_parts(col, Some(mat_set), SurfaceDatabase::default());
        let hit = stage
            .raycast_segment(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, -5.0))
            .expect("should hit z=2 plane");
        assert!((hit.position.z - 2.0).abs() < 1e-4);
        assert!((hit.normal.z - 1.0).abs() < 1e-4);
        assert_eq!(hit.primary_surface_id, 37);

        // Ray missing the triangle returns None.
        assert!(
            stage
                .raycast_segment(Vec3::new(50.0, 50.0, 5.0), Vec3::new(50.0, 50.0, -5.0))
                .is_none()
        );
    }
}
