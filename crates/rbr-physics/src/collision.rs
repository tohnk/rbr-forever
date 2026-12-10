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

use glam::{DMat3, DMat4, DVec3, Mat3, Mat4, Quat, Vec2, Vec3};
use rbr_formats::btb::{BtbStage, is_btb_stage_dir};
use rbr_formats::col::{
    Aabb, BrakeWall, BrakeWallSegment, BvhNodeKind, ColChunk, ColFile, ColTriangle, WaterVolume,
};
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

/// World-space collision triangle returned by [`StageCollision::query_aabb_triangles`]
/// (`rbr_sse_non4gb:0x004ff070`).
#[derive(Debug, Clone, Copy)]
pub struct WorldCollisionTriangle {
    pub vertices: [Vec3; 3],
    pub normal: Vec3,
    pub surface_id: u8,
    pub object_kind: CollisionObjectKind,
    pub flags: (bool, bool),
}

/// Result of a 2D `.col` brake-wall corridor query (`RBR!0x004e3a10` / `0x004e3f10` / `0x004e4570`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeWallHit {
    /// Unit normal in XY pointing from the outer brake wall back toward the stage road.
    pub inward_normal: Vec2,
    /// Normalized `[0.0, 1.0]` penetration inside the `[inner, outer]` brake-wall ribbon quad
    /// (`0.0` at the inner edge, `1.0` at the outer wall) feeding `RBR!0x004e7ad0` `wall_friction`.
    pub ribbon_penetration: f32,
    /// Perpendicular distance (m, `>= 0.0`) from the query point to the outer brake-wall edge
    /// (`RBR!0x004e4570` `param_2[5]`, passed into `RBR!0x00529640`).
    pub dist_to_outer_m: f32,
    /// Penetration depth inside the outer `BrakeWallBuffer` boundary zone (m, `>= 0.0`; always `0.0`
    /// for `soft_only` segments).
    pub outer_penetration_m: f32,
    /// `true` when bit `0x4000` marks a non-blocking signal-only segment (`RBR!0x004e4570` / `0x004e3a10`).
    pub soft_only: bool,
    /// `true` when bit `0x8000` marks an instant off-stage / respawn-on-contact boundary (`RBR!0x004e4570`).
    pub respawn_on_contact: bool,
}

/// Result of an OBB/sphere solid damping or spectator volume overlap (`RBR!0x004f3950`,
/// `0x004f3030`, `0x004f2ce0`, `0x0052c220`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DampingVolumeHit {
    /// World-space contact/application point inside the overlapping volume (m).
    pub contact_pos: Vec3,
    /// Unit push direction pointing out of the damping volume toward the vehicle.
    pub push_normal: Vec3,
    /// Normalized immersion depth in `[0.0, 1.0]` (`RBR!0x0052c220` `*(entry + 0x30)`).
    pub depth_01: f32,
    /// Overlap volume factor (`RBR!0x0052c220` `*(entry + 0x38)`): `clamp(v * 0.5, 0..1) * 5000 N`.
    pub volume_factor: f32,
    /// Authored `.trk` `surface_flag` (`200` = spectator boundary zone).
    pub surface_flag: u8,
    /// `true` when this volume is a spectator safety zone (`surface_flag == 200`).
    pub is_spectator: bool,
}

#[derive(Debug, Clone, Copy)]
enum DampingVolumeShape {
    Obb {
        center: Vec3,
        axes: [Vec3; 3],
        half_extents: Vec3,
    },
    Sphere {
        center: Vec3,
        radius: f32,
    },
}

#[derive(Debug, Clone, Copy)]
struct DampingVolume {
    shape: DampingVolumeShape,
    aabb: Aabb,
    surface_flag: u8,
    is_spectator: bool,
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
    /// Per-layer `(bump_wavelength_m, weighted_bump_amplitude)` pairs (`NGP.dll!0x1005e990..0x1005eab2`,
    /// `RP2-3`) so each material's bump sine evaluates at its own wavelength instead of lerping against `0.0`.
    pub bump_layers: [(f32, f32); 2],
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

/// Exact compressed Shewchuk expansions for a [`PropColTri`] whose anchor vertex or edges have
/// non-zero `f64` rounding residuals, guaranteeing `v0 + e1 == v1` and `v0 + e2 == v2` identically
/// as real numbers across all prop builders (BTB affine boxes, `.trk` meshes, `.fnc` fences, and
/// synthetic axis-aligned/oriented boxes).
#[derive(Debug, Clone)]
struct ExactPropTri {
    v0: [Vec<f64>; 3],
    e1: [Vec<f64>; 3],
    e2: [Vec<f64>; 3],
    v0_tail: DVec3,
    v0_tail_abs: DVec3,
    e1_tail_abs: DVec3,
    e2_tail_abs: DVec3,
}

#[derive(Debug, Clone)]
struct PropColTri {
    /// World-space anchor vertex in `f64` (top compressed component of exact anchor).
    v0: DVec3,
    /// World edge `v1 - v0` in `f64` (top compressed component of exact edge).
    e1: DVec3,
    /// World edge `v2 - v0` in `f64` (top compressed component of exact edge).
    e2: DVec3,
    /// Precomputed translation-invariant unit normal `normalize(e1 x e2)` in `f64`.
    unit_normal: DVec3,
    /// Exact Shewchuk expansions whenever any axis of `v0`, `e1`, or `e2` has a non-zero `f64`
    /// rounding residual (`None` when all 9 coordinates fit exactly in `f64`).
    exact: Option<Box<ExactPropTri>>,
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
}

impl PropColTri {
    #[cfg(test)]
    #[inline]
    fn from_origin_edges(
        v0: DVec3,
        e1: DVec3,
        e2: DVec3,
        surface_id: u8,
        kind: CollisionObjectKind,
        prop_id: u32,
    ) -> Self {
        let unit_normal = e1.cross(e2).normalize_or_zero();
        Self {
            v0,
            e1,
            e2,
            unit_normal,
            exact: None,
            surface_id,
            kind,
            prop_id,
        }
    }

    fn from_exact_expansions(
        mut v0_exp: [Vec<f64>; 3],
        mut e1_exp: [Vec<f64>; 3],
        mut e2_exp: [Vec<f64>; 3],
        surface_id: u8,
        kind: CollisionObjectKind,
        prop_id: u32,
    ) -> Option<Self> {
        let mut has_tail = false;
        for exp in v0_exp
            .iter_mut()
            .chain(e1_exp.iter_mut())
            .chain(e2_exp.iter_mut())
        {
            if exp.iter().any(|v| !v.is_finite()) {
                return None;
            }
            compress_expansion(exp);
            if exp.iter().any(|v| !v.is_finite()) {
                return None;
            }
            if exp.len() > 1 {
                has_tail = true;
            }
        }
        let top = |e: &[f64]| e.last().copied().unwrap_or(0.0);
        let tail_sum = |e: &[f64]| -> f64 {
            if e.len() > 1 {
                e[..e.len() - 1].iter().copied().sum()
            } else {
                0.0
            }
        };
        let tail_abs = |e: &[f64]| -> f64 {
            if e.len() > 1 {
                e[..e.len() - 1].iter().map(|v| v.abs()).sum()
            } else {
                0.0
            }
        };
        let v0 = DVec3::new(top(&v0_exp[0]), top(&v0_exp[1]), top(&v0_exp[2]));
        let e1 = DVec3::new(top(&e1_exp[0]), top(&e1_exp[1]), top(&e1_exp[2]));
        let e2 = DVec3::new(top(&e2_exp[0]), top(&e2_exp[1]), top(&e2_exp[2]));
        let unit_normal = e1.cross(e2).normalize_or_zero();
        let exact = if has_tail {
            Some(Box::new(ExactPropTri {
                v0_tail: DVec3::new(
                    tail_sum(&v0_exp[0]),
                    tail_sum(&v0_exp[1]),
                    tail_sum(&v0_exp[2]),
                ),
                v0_tail_abs: DVec3::new(
                    tail_abs(&v0_exp[0]),
                    tail_abs(&v0_exp[1]),
                    tail_abs(&v0_exp[2]),
                ),
                e1_tail_abs: DVec3::new(
                    tail_abs(&e1_exp[0]),
                    tail_abs(&e1_exp[1]),
                    tail_abs(&e1_exp[2]),
                ),
                e2_tail_abs: DVec3::new(
                    tail_abs(&e2_exp[0]),
                    tail_abs(&e2_exp[1]),
                    tail_abs(&e2_exp[2]),
                ),
                v0: v0_exp,
                e1: e1_exp,
                e2: e2_exp,
            }))
        } else {
            None
        };
        Some(Self {
            v0,
            e1,
            e2,
            unit_normal,
            exact,
            surface_id,
            kind,
            prop_id,
        })
    }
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

/// High-bit tag distinguishing classic `.lbs`/`.trk` `InteractiveObjects` IDs from sequential
/// BTB `CollisionModel == 1` `prop_id` values in unified `source_prop_id` / `knocked_props` sets.
pub const LBS_PROP_KEY_BIT: u32 = 0x8000_0000;

/// Encodes a classic `.lbs` `(1,6)` / `.trk` `ShapeInstance::object_id` into the unified
/// `source_prop_id` namespace without colliding with sequential BTB `prop_id`s (`1..N`).
#[inline]
#[must_use]
pub const fn lbs_prop_key(object_id: u32) -> u32 {
    LBS_PROP_KEY_BIT | (object_id & !LBS_PROP_KEY_BIT)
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
    /// Original `.trk` / `.lbs` `(1,6)` placement ID when sourced from a classic stage (`RR-10`).
    pub lbs_object_id: Option<u32>,
    /// Exact `Physics/physics.lsp` local inverse inertia diagonal `(1/Ix, 1/Iy, 1/Iz)` (`RBR!0x0046e7a4`).
    pub inv_inertia_diag: Vec3,
    /// Retail `Physics/physics.lsp` sleep settle delay (s), linear sleep velocity (m/s), and angular sleep velocity (rad/s).
    pub sleep_delay_s: f32,
    pub linear_sleep_vel: f32,
    pub angular_sleep_vel: f32,
}

impl BreakablePropSpec {
    /// Default inertia & sleep thresholds for BTB / synthetic breakable props.
    pub const DEFAULT_INV_INERTIA: Vec3 = Vec3::new(0.1, 0.1, 0.1);
    pub const DEFAULT_SLEEP_DELAY_S: f32 = 0.75;
    pub const DEFAULT_LINEAR_SLEEP_VEL: f32 = 0.5;
    pub const DEFAULT_ANGULAR_SLEEP_VEL: f32 = 1.0;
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
    damping_volumes: Vec<DampingVolume>,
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

fn resolve_stage_ext_ci(stage_base_path: &Path, ext_no_dot: &str) -> std::path::PathBuf {
    let direct = stage_base_path.with_extension(ext_no_dot);
    if fs::symlink_metadata(&direct).is_ok() {
        return direct;
    }
    if let (Some(parent), Some(fname)) = (
        direct.parent().filter(|p| !p.as_os_str().is_empty()),
        direct.file_name().and_then(|n| n.to_str()),
    ) && let Some(found) = rbr_formats::vfs::resolve_path_ci(parent, fname)
    {
        return found;
    }
    direct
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
        let col_path = resolve_stage_ext_ci(stage_base_path, "col");
        let mat_path = resolve_stage_ext_ci(stage_base_path, "mat");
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

    /// Resolves `<stage_stem>.col` with NGP's automatic `<stage_stem>.colx` override
    /// (`NGP.dll!0x1009a0f0`). When `ngp_disable_colx` (`[NGP] XXX`) is `false` and a regular file
    /// `<stage_stem>.colx` exists on disk, returns `.colx`; otherwise falls back to `.col`.
    ///
    /// Provenance: ngp_dll:0x1009a0f0
    #[must_use]
    pub fn resolve_stage_col_path(stage_base_path: &Path, ngp_disable_colx: bool) -> std::path::PathBuf {
        if !ngp_disable_colx {
            let colx = resolve_stage_ext_ci(stage_base_path, "colx");
            if colx.is_file() {
                return colx;
            }
        }
        resolve_stage_ext_ci(stage_base_path, "col")
    }

    /// Loads `<stage_stem>.col` (preferring `<stage_stem>.colx` when present per `NGP!0x1009a0f0`)
    /// and sibling `<stage_stem>.mat` (or a BTB/RX stage directory under `RX_CONTENT/Tracks/<stage>/`)
    /// along with `SurfaceDatabase`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004fdff0, ngp_dll:0x1009a0f0
    pub fn load_stage(
        stage_base_path: &Path,
        weather: &str,
        wear: &str,
        surfaces: SurfaceDatabase,
    ) -> Result<Self> {
        Self::load_stage_with_colx(stage_base_path, weather, wear, surfaces, false)
    }

    /// Loads stage collision geometry with explicit control over NGP's `[NGP] XXX` `.colx`
    /// override disable flag (`NGP.dll!0x1009a0f0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004fdff0, ngp_dll:0x1009a0f0
    pub fn load_stage_with_colx(
        stage_base_path: &Path,
        weather: &str,
        wear: &str,
        surfaces: SurfaceDatabase,
        ngp_disable_colx: bool,
    ) -> Result<Self> {
        if is_btb_stage_dir(stage_base_path) {
            return Self::load_btb_stage(stage_base_path, surfaces);
        }

        let col_path = Self::resolve_stage_col_path(stage_base_path, ngp_disable_colx);
        if !col_path.is_file() {
            return Err(PhysicsError::MissingAsset(col_path.display().to_string()));
        }
        let col = ColFile::parse(&fs::read(&col_path)?)?;

        let mat_path = resolve_stage_ext_ci(stage_base_path, "mat");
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

        // Load sibling trackside `.trk` shape collision meshes (`RBR!0x0046e300`) into the unified
        // trackside prop BVH, solid damping volume list (`RBR!0x004f3950`), and breakable prop
        // metadata map. Retail `.fnc` rally tape/netting/barbed-wire (`NStickSystem`,
        // `RBR!0x006009b0..0x00600c85`) uses non-blocking sensor `CDummyObject`s with zero contact
        // manifolds / zero chassis impulse — handled visually by `rbr-render::fence_cloth`.
        let mut prop_tris = Vec::new();
        let mut damping_volumes = Vec::new();
        let mut breakable_props = HashMap::new();
        let mut next_prop_id = 1u32;
        let mut instance_count = 0usize;

        let trk_path = resolve_stage_ext_ci(stage_base_path, "trk");
        if trk_path.is_file()
            && let Ok(raw) = fs::read(&trk_path)
            && let Ok(trk) = TrkFile::parse(&raw)
        {
            append_trk_props(
                &trk,
                &stage.surfaces,
                &mut prop_tris,
                &mut damping_volumes,
                &mut breakable_props,
                &mut next_prop_id,
                &mut instance_count,
            );
        }

        stage.props_bvh = build_prop_bvh(prop_tris, instance_count);
        stage.damping_volumes = damping_volumes;
        stage.breakable_props = breakable_props;
        Ok(stage)
    }

    /// Loads collision triangles directly from a BTB/RX stage (`objectlist.ini` objects with
    /// `CollisionModel == 0`, transformed by `.xform` and swapped `(x, y, z) -> (x, z, y)` into
    /// RH Z-up physics space per `rbr_rx.dll!0x10022770`, with `mat.ini` 16×16 surface IDs, plus
    /// `CollisionModel == 1|2` KSH `colBox` prop boxes per `rbr_rx.dll!0x1001dee0`).
    ///
    /// Provenance: rbr_rx_dll:0x10022770, rbr_rx_dll:0x10022c10, rbr_rx_dll:0x1001dee0, rbr_rx_dll:0x1001dc40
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
            // `rbr_rx.dll!0x1001eaa0` (`RXTRACK::LoadGeometry`, asm `0x1001efbc..0x1001f082`)
            // pushes ONLY `Visible != 0` objects into `this + 0xc60`, which `0x1001fff0` passes to
            // `0x10022c10 -> 0x10022bb0 -> 0x10022770` (`col.cpp!LoadGeometry`, gated on
            // `CollisionModel == 0`). Invisible `CollisionModel == 0` entries are never added to
            // `this + 0xc60` in shipped `rbr_rx.dll`.
            // `rbr_rx.dll!0x1001dee0` (`WriteKSH`): runs BEFORE the `Visible` gate for
            // `CollisionModel == 1 | 2` objects (often invisible `obj_coll_*` proxies with
            // `colBox`) and sets the movable flag strictly from `CollisionModel == 1`.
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
                    let neg_det = m.determinant() < 0.0;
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
                        // Mirror negative-determinant instances by swapping `(v1, v2)` to match
                        // `btb_loader.rs` and preserve consistent outward winding.
                        let v0 = Vec3::new(w0.x, w0.z, w0.y);
                        let (v1, v2) = if neg_det {
                            (Vec3::new(w2.x, w2.z, w2.y), Vec3::new(w1.x, w1.z, w1.y))
                        } else {
                            (Vec3::new(w1.x, w1.z, w1.y), Vec3::new(w2.x, w2.z, w2.y))
                        };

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

                // `rbr_rx.dll!0x1001dee0` (`WriteKSH`): movable flag is strictly
                // `*(int *)(obj + 0x64) == 1` (`CollisionModel == 1`), never `CollisionModel == 2`.
                let is_moveable = obj.collision_model == 1;
                let local_size = (bmax - bmin).abs();
                let local_half_btb = local_size * 0.5;
                let base_box_vol = (local_size.x * local_size.y * local_size.z).max(0.01);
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

                    // Extract full 3D column scales and orthonormal basis in RH Z-up physics space
                    // matching `rbr_rx.dll!0x1001dee0` (BTB X -> phys X, BTB Z -> phys Y, BTB Y -> phys Z).
                    let ax_p = render_to_phys(m.transform_vector3(Vec3::X));
                    let ay_p = render_to_phys(m.transform_vector3(Vec3::Z));
                    let az_p = render_to_phys(m.transform_vector3(Vec3::Y));
                    let sx = ax_p.length().max(1e-4);
                    let sy = ay_p.length().max(1e-4);
                    let sz = az_p.length().max(1e-4);
                    let half_extents_phys = Vec3::new(
                        (local_half_btb.x * sx).max(0.04),
                        (local_half_btb.z * sy).max(0.04),
                        (local_half_btb.y * sz).max(0.04),
                    );
                    let scaled_vol = (base_box_vol * sx * sy * sz).max(0.01);
                    let prop_mass_kg = (scaled_vol * 95.0).clamp(6.0, 90.0);
                    let very_soft = prop_mass_kg < 25.0;

                    let kind = if is_moveable {
                        CollisionObjectKind::BreakableProp {
                            prop_id,
                            mass_kg: prop_mass_kg,
                            very_soft,
                        }
                    } else {
                        CollisionObjectKind::RigidProp
                    };
                    // Transform the 8 BTB Y-up box corners via `.xform` in `f64` (computing edges
                    // via the linear 3x3 part so distant stage coordinates never tilt normals).
                    let corners_btb_d = [
                        DVec3::new(f64::from(bmin.x), f64::from(bmin.y), f64::from(bmin.z)),
                        DVec3::new(f64::from(bmax.x), f64::from(bmin.y), f64::from(bmin.z)),
                        DVec3::new(f64::from(bmin.x), f64::from(bmin.y), f64::from(bmax.z)),
                        DVec3::new(f64::from(bmax.x), f64::from(bmin.y), f64::from(bmax.z)),
                        DVec3::new(f64::from(bmin.x), f64::from(bmax.y), f64::from(bmin.z)),
                        DVec3::new(f64::from(bmax.x), f64::from(bmax.y), f64::from(bmin.z)),
                        DVec3::new(f64::from(bmin.x), f64::from(bmax.y), f64::from(bmax.z)),
                        DVec3::new(f64::from(bmax.x), f64::from(bmax.y), f64::from(bmax.z)),
                    ];
                    let m_d = DMat4::from_cols_array(&m.to_cols_array().map(f64::from));
                    let swap_yz = |v: DVec3| DVec3::new(v.x, v.z, v.y);
                    let c_d: [DVec3; 8] =
                        std::array::from_fn(|k| swap_yz(m_d.transform_point3(corners_btb_d[k])));
                    if is_moveable {
                        let center_phys = (c_d.iter().copied().sum::<DVec3>() * 0.125).as_vec3();
                        let rot_phys = orthonormal_quat_from_axes(ax_p, ay_p, az_p);
                        breakable_props.insert(
                            prop_id,
                            BreakablePropSpec {
                                center_phys,
                                rot_phys,
                                half_extents: half_extents_phys,
                                mass_kg: prop_mass_kg,
                                color_rgb,
                                is_fence: half_extents_phys.x < 0.15 && half_extents_phys.y < 0.15,
                                lbs_object_id: None,
                                inv_inertia_diag: BreakablePropSpec::DEFAULT_INV_INERTIA,
                                sleep_delay_s: BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
                                linear_sleep_vel: BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
                                angular_sleep_vel: BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
                            },
                        );
                    }
                    let cols_phys = [
                        swap_yz(m_d.x_axis.truncate()),
                        swap_yz(m_d.y_axis.truncate()),
                        swap_yz(m_d.z_axis.truncate()),
                    ];
                    let origin_phys = swap_yz(m_d.w_axis.truncate());
                    push_box_triangles_affine(
                        origin_phys,
                        &corners_btb_d,
                        cols_phys,
                        31,
                        kind,
                        prop_id,
                        &mut prop_tris,
                    );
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
            damping_volumes: Vec::new(),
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

        for chunk in &mut chunks {
            refit_col_chunk_aabbs(chunk);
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
            damping_volumes: Vec::new(),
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

    /// Number of registered solid OBB/sphere damping and spectator volumes (`RBR!0x004f3950`).
    #[must_use]
    pub fn damping_volume_count(&self) -> usize {
        self.damping_volumes.len()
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
    /// BVH (or solid damping/spectator volume list for `SoftDampingProp` / `SpectatorZone`) and
    /// rebuilds the prop BVH. Useful for deterministic collision & damage tests.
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
        let bmin = min.min(max);
        let bmax = min.max(max);
        if matches!(
            kind,
            CollisionObjectKind::SoftDampingProp | CollisionObjectKind::SpectatorZone { .. }
        ) {
            let center = (bmin + bmax) * 0.5;
            let half_extents = ((bmax - bmin) * 0.5).max(Vec3::splat(1e-3));
            let is_spectator = matches!(kind, CollisionObjectKind::SpectatorZone { .. })
                || surface_id == SURFACE_FLAG_SPECTATOR;
            self.damping_volumes.push(DampingVolume {
                shape: DampingVolumeShape::Obb {
                    center,
                    axes: [Vec3::X, Vec3::Y, Vec3::Z],
                    half_extents,
                },
                aabb: Aabb {
                    min: bmin.to_array(),
                    max: bmax.to_array(),
                },
                surface_flag: if is_spectator {
                    SURFACE_FLAG_SPECTATOR
                } else {
                    surface_id
                },
                is_spectator,
            });
            self.props_bvh.instance_count += 1;
            return;
        }
        let bmin_d = bmin.as_dvec3();
        let bmax_d = bmax.as_dvec3();
        if let CollisionObjectKind::BreakableProp {
            prop_id: pid,
            mass_kg,
            very_soft,
        } = kind
        {
            let center = (bmin + bmax) * 0.5;
            let half_extents = ((bmax - bmin) * 0.5).max(Vec3::splat(0.04));
            self.breakable_props.insert(
                pid,
                BreakablePropSpec {
                    center_phys: center,
                    rot_phys: Quat::IDENTITY,
                    half_extents,
                    mass_kg,
                    color_rgb: if very_soft {
                        [0.92, 0.42, 0.14]
                    } else {
                        [0.78, 0.66, 0.28]
                    },
                    is_fence: half_extents.x < 0.15 && half_extents.y < 0.15,
                    lbs_object_id: None,
                    inv_inertia_diag: BreakablePropSpec::DEFAULT_INV_INERTIA,
                    sleep_delay_s: BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
                    linear_sleep_vel: BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
                    angular_sleep_vel: BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
                },
            );
        }
        push_axis_box_triangles_d(
            bmin_d,
            bmax_d,
            surface_id,
            kind,
            prop_id,
            &mut self.props_bvh.tris,
        );
        self.props_bvh.instance_count += 1;
        let tris = std::mem::take(&mut self.props_bvh.tris);
        self.props_bvh = build_prop_bvh(tris, self.props_bvh.instance_count);
    }

    /// Appends a synthetic rotated box (e.g. an angled bank or wall) into the trackside prop BVH
    /// (or solid damping/spectator volume list for `SoftDampingProp` / `SpectatorZone`).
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
        let hx = half_extents.x.abs();
        let hy = half_extents.y.abs();
        let hz = half_extents.z.abs();
        if matches!(
            kind,
            CollisionObjectKind::SoftDampingProp | CollisionObjectKind::SpectatorZone { .. }
        ) {
            let axes = [rot * Vec3::X, rot * Vec3::Y, rot * Vec3::Z];
            let he = Vec3::new(hx, hy, hz).max(Vec3::splat(1e-3));
            let aabb = obb_world_aabb(center, axes, he);
            let is_spectator = matches!(kind, CollisionObjectKind::SpectatorZone { .. })
                || surface_id == SURFACE_FLAG_SPECTATOR;
            self.damping_volumes.push(DampingVolume {
                shape: DampingVolumeShape::Obb {
                    center,
                    axes,
                    half_extents: he,
                },
                aabb,
                surface_flag: if is_spectator {
                    SURFACE_FLAG_SPECTATOR
                } else {
                    surface_id
                },
                is_spectator,
            });
            self.props_bvh.instance_count += 1;
            return;
        }
        let center_d = center.as_dvec3();
        let rot_d = DMat3::from_rotation_z(f64::from(yaw_rad));
        let half_d = DVec3::new(f64::from(hx), f64::from(hy), f64::from(hz));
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
                    half_extents: Vec3::new(hx, hy, hz),
                    mass_kg,
                    color_rgb: if very_soft {
                        [0.92, 0.42, 0.14]
                    } else {
                        [0.78, 0.66, 0.28]
                    },
                    is_fence: hx < 0.15 && hy < 0.15,
                    lbs_object_id: None,
                    inv_inertia_diag: BreakablePropSpec::DEFAULT_INV_INERTIA,
                    sleep_delay_s: BreakablePropSpec::DEFAULT_SLEEP_DELAY_S,
                    linear_sleep_vel: BreakablePropSpec::DEFAULT_LINEAR_SLEEP_VEL,
                    angular_sleep_vel: BreakablePropSpec::DEFAULT_ANGULAR_SLEEP_VEL,
                },
            );
        }
        push_oriented_box_triangles_d(
            center_d,
            rot_d,
            half_d,
            surface_id,
            kind,
            prop_id,
            &mut self.props_bvh.tris,
        );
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
            respawn_on_contact: false,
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
    /// Stays monotonically active below a selected water surface (rejecting only when a solid
    /// terrain deck intervenes above a deep `> 3.5 m` point, e.g. under a stacked bridge).
    ///
    /// Provenance: rbr_sse_non4gb:0x004fb110, rbr_sse_non4gb:0x004fb220, rbr_sse_non4gb:0x004fdff0
    #[must_use]
    pub fn query_water_depth(&self, pos_phys: Vec3) -> f32 {
        if !pos_phys.is_finite() {
            return 0.0;
        }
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
                if depth > 0.0 && depth.is_finite() {
                    // Reject overhead water separated by a solid deck strictly inside the open
                    // vertical interval `(pos_phys.z, surface_z)` without endpoint epsilons that
                    // miss near-endpoint decks or round away at high altitude.
                    let occluded_by_ceiling = depth > 3.5
                        && self.has_terrain_in_open_vertical_interval(
                            pos_phys.x,
                            pos_phys.y,
                            pos_phys.z,
                            surface_z,
                        );
                    if !occluded_by_ceiling {
                        best_depth = best_depth.max(depth);
                    }
                }
            }
        }
        best_depth
    }

    /// Queries solid `.trk` bounds-only OBB/sphere damping and spectator volumes overlapping the
    /// vehicle's oriented bounding box (`RBR!0x004f3950`, `0x004f3030`, `0x004f2ce0`).
    ///
    /// Returns up to 8 simultaneous overlapping volumes (matching `0x004f3950`'s 8-slot cap).
    ///
    /// Provenance: rbr_sse_non4gb:0x004f3950, rbr_sse_non4gb:0x004f3030, rbr_sse_non4gb:0x004f2ce0
    #[must_use]
    pub fn query_damping_volumes(
        &self,
        car_center: Vec3,
        car_rot: Quat,
        car_half_extents: Vec3,
    ) -> Vec<DampingVolumeHit> {
        let mut hits = Vec::new();
        if self.damping_volumes.is_empty()
            || !car_center.is_finite()
            || !car_rot.is_finite()
            || !car_half_extents.is_finite()
        {
            return hits;
        }
        let rot = normalize_quat_or_identity(car_rot);
        let car_axes = [rot * Vec3::X, rot * Vec3::Y, rot * Vec3::Z];
        let car_he = car_half_extents.abs().max(Vec3::splat(1e-3));
        let car_aabb = obb_world_aabb(car_center, car_axes, car_he);

        for vol in &self.damping_volumes {
            if hits.len() >= 8 {
                break;
            }
            if !aabbs_overlap(&car_aabb, &vol.aabb) {
                continue;
            }
            let overlap = match vol.shape {
                DampingVolumeShape::Obb {
                    center,
                    axes,
                    half_extents,
                } => overlap_obb_obb(car_center, car_axes, car_he, center, axes, half_extents),
                DampingVolumeShape::Sphere { center, radius } => {
                    overlap_obb_sphere(car_center, car_axes, car_he, center, radius)
                }
            };
            if let Some((contact_pos, push_normal, depth_01, volume_factor)) = overlap {
                hits.push(DampingVolumeHit {
                    contact_pos,
                    push_normal,
                    depth_01,
                    volume_factor,
                    surface_flag: vol.surface_flag,
                    is_spectator: vol.is_spectator,
                });
            }
        }
        hits
    }

    /// Queries the `.col` 2D brake-wall BVH (`RBR!0x004e4570` / `0x004e3dc0`) at `pos_xy`.
    ///
    /// Tests exact 4-edge convex quad containment inside `[inner_a, outer_a, inner_b, outer_b]`,
    /// returning `ribbon_penetration` in `[0.0, 1.0]`, `dist_to_outer_m >= 0.0`, and
    /// `outer_penetration_m = (buffer_m - dist_to_outer_m).max(0.0)` (always `0.0` for `soft_only`
    /// segments, and never overwriting `ribbon_penetration`).
    ///
    /// Uses unbounded-depth stack + unique-node visited tracking so deep trees (depth >= 64) and
    /// DAGs with shared subtrees never silently drop reachable leaves.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e3dc0, rbr_sse_non4gb:0x004e3f10, rbr_sse_non4gb:0x004e3a10, rbr_sse_non4gb:0x004e4570
    #[must_use]
    pub fn query_brake_wall(&self, pos_xy: Vec2, buffer_m: f32) -> Option<BrakeWallHit> {
        if !pos_xy.is_finite() || !buffer_m.is_finite() {
            return None;
        }
        let bw = self.brake_wall.as_ref()?;
        if bw.nodes.is_empty() {
            return None;
        }
        let search_half = buffer_m.max(0.0) + 10.0;
        let mut stack = NodeStack::new();
        let mut visited = VisitedBitset::new(bw.nodes.len());
        stack.push(0);

        // Native `RBR!0x004e3dc0` pushes `left_child` then `right_child` onto its LIFO stack
        // (emitting `[right, left]` when both overlap), and `RBR!0x004e4570` returns immediately
        // on the first segment containing `pos_xy` (so an earlier `0x4000` soft-only segment
        // suppresses braking even if a regular segment overlaps the same point).
        while let Some(node_idx) = stack.pop() {
            if !visited.test_and_set(node_idx) {
                continue;
            }
            let Some(node) = bw.nodes.get(node_idx) else {
                continue;
            };
            if (pos_xy.x - node.center[0]).abs() > node.half_extents[0] + search_half
                || (pos_xy.y - node.center[1]).abs() > node.half_extents[1] + search_half
            {
                continue;
            }
            if node.leaf_count > 0 {
                let Some(end) = node.leaf_start.checked_add(node.leaf_count) else {
                    continue;
                };
                let Some(slice) = bw.leaf_segment_indices.get(node.leaf_start..end) else {
                    continue;
                };
                for &seg_idx in slice {
                    let Some(&seg) = bw.segments.get(seg_idx) else {
                        continue;
                    };
                    let v0 = Vec2::from(seg.inner_a);
                    let v1 = Vec2::from(seg.outer_a);
                    let v2 = Vec2::from(seg.inner_b);
                    let v3 = Vec2::from(seg.outer_b);
                    let n = Vec2::from(seg.inward_normal);
                    if !(v0.is_finite()
                        && v1.is_finite()
                        && v2.is_finite()
                        && v3.is_finite()
                        && n.is_finite())
                    {
                        continue;
                    }

                    // Exact 4-edge brake-wall quad test (`RBR!0x004e4570`):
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
                    if !inside_quad {
                        continue;
                    }

                    let signed_dist = (pos_xy - v1).dot(n).max(0.0);
                    let along_w = -(n.y * ey1 + n.x * ex1);
                    let ribbon_pen = if along_w > 1e-4 {
                        (1.0 - signed_dist / along_w).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let outer_pen = if !seg.soft_only && buffer_m > 0.0 && signed_dist < buffer_m {
                        (buffer_m - signed_dist).max(0.0)
                    } else {
                        0.0
                    };

                    return Some(BrakeWallHit {
                        inward_normal: n,
                        ribbon_penetration: ribbon_pen,
                        dist_to_outer_m: signed_dist,
                        outer_penetration_m: outer_pen,
                        soft_only: seg.soft_only,
                        respawn_on_contact: seg.respawn_on_contact,
                    });
                }
            } else {
                // Push left first so right is popped first (matching native `RBR!0x004e3dc0` LIFO order).
                if let Some(l) = node.left_child {
                    stack.push(l);
                }
                if let Some(r) = node.right_child {
                    stack.push(r);
                }
            }
        }
        None
    }

    /// Swept 2D outer brake-wall edge crossing test (`RBR!0x004e3a10`): returns the earliest
    /// crossing `(hit_xy, inward_normal, t)` along `prev_xy -> cur_xy` against non-`soft_only`
    /// (`(flag & 0x4000) == 0`) outer brake-wall edges.
    ///
    /// Provenance: rbr_sse_non4gb:0x004e3a10
    #[must_use]
    pub fn query_brake_wall_outer_crossing(
        &self,
        prev_xy: Vec2,
        cur_xy: Vec2,
    ) -> Option<(Vec2, Vec2, f32)> {
        if !prev_xy.is_finite() || !cur_xy.is_finite() {
            return None;
        }
        let d = cur_xy - prev_xy;
        if d.length_squared() <= 1e-10 {
            return None;
        }
        let bw = self.brake_wall.as_ref()?;
        if bw.nodes.is_empty() {
            return None;
        }
        let seg_min = prev_xy.min(cur_xy);
        let seg_max = prev_xy.max(cur_xy);
        let seg_center = (seg_min + seg_max) * 0.5;
        let seg_half = (seg_max - seg_min) * 0.5 + Vec2::splat(2.0);

        let mut stack = NodeStack::new();
        let mut visited = VisitedBitset::new(bw.nodes.len());
        stack.push(0);

        let mut best: Option<(Vec2, Vec2, f32)> = None;
        while let Some(node_idx) = stack.pop() {
            if !visited.test_and_set(node_idx) {
                continue;
            }
            let Some(node) = bw.nodes.get(node_idx) else {
                continue;
            };
            if (seg_center.x - node.center[0]).abs() > node.half_extents[0] + seg_half.x
                || (seg_center.y - node.center[1]).abs() > node.half_extents[1] + seg_half.y
            {
                continue;
            }
            if node.leaf_count > 0 {
                let Some(end) = node.leaf_start.checked_add(node.leaf_count) else {
                    continue;
                };
                let Some(slice) = bw.leaf_segment_indices.get(node.leaf_start..end) else {
                    continue;
                };
                for &seg_idx in slice {
                    let Some(&seg) = bw.segments.get(seg_idx) else {
                        continue;
                    };
                    if seg.soft_only {
                        continue;
                    }
                    let a = Vec2::from(seg.outer_a);
                    let b = Vec2::from(seg.outer_b);
                    let edge = b - a;
                    let edge_len_sq = edge.length_squared();
                    if !edge_len_sq.is_finite() || edge_len_sq <= 1e-10 {
                        continue;
                    }
                    let inv_len = edge_len_sq.sqrt().recip();
                    let n = Vec2::new(edge.y * inv_len, -edge.x * inv_len);
                    let denom = d.dot(n);
                    // Only catch OUTWARD exits across the outer edge (`d · n < 0`, `d0 >= 0`, `d1 < 0`)
                    // so an earlier inward entry edge never masks a later outward exit edge.
                    if denom >= -1e-6 {
                        continue;
                    }
                    let d0 = (prev_xy - a).dot(n);
                    let d1 = (cur_xy - a).dot(n);
                    if !(d0 >= -1e-5 && d1 < 0.0) {
                        continue;
                    }
                    let t = (-d0 / denom).clamp(0.0, 1.0);
                    let hit = prev_xy + d * t;
                    let proj = (hit - a).dot(edge);
                    if proj >= 0.0 && proj <= edge_len_sq && best.is_none_or(|b| t < b.2) {
                        best = Some((hit, n, t));
                    }
                }
            } else {
                if let Some(l) = node.left_child {
                    stack.push(l);
                }
                if let Some(r) = node.right_child {
                    stack.push(r);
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
        if !start.is_finite() || !end.is_finite() {
            return None;
        }
        let start_d = start.as_dvec3();
        let end_d = end.as_dvec3();
        let dir_d = end_d - start_d;
        self.raycast_chassis_segment_endpoints_f64(start_d, dir_d, Some(end_d), ignored_props)
            .map(|(hit, _, _)| hit)
    }

    /// High-precision chassis probe segment cast (`start_d + t * dir_d`, `t in [0, 1]`),
    /// returning `(hit, unit_normal_d, t_d)` without world-origin `f32` cancellation in either
    /// terrain/prop hit distances, prop edge normals, or relative lever arms.
    /// Uses exact unrounded terminal plane classification (`sa + dir · n`) so `start_d + dir_d`
    /// rounding can never shift a segment endpoint across a grazing plane.
    pub(crate) fn raycast_chassis_segment_f64(
        &self,
        start_d: DVec3,
        dir_d: DVec3,
        ignored_props: &BTreeSet<u32>,
    ) -> Option<(ChassisHit, DVec3, f64)> {
        self.raycast_chassis_segment_endpoints_f64(start_d, dir_d, None, ignored_props)
    }

    fn raycast_chassis_segment_endpoints_f64(
        &self,
        start_d: DVec3,
        dir_d: DVec3,
        end_d: Option<DVec3>,
        ignored_props: &BTreeSet<u32>,
    ) -> Option<(ChassisHit, DVec3, f64)> {
        if !start_d.is_finite()
            || !dir_d.is_finite()
            || !end_d.unwrap_or(start_d + dir_d).is_finite()
        {
            return None;
        }
        let terrain_hit = self.raycast_segment_f64(start_d, dir_d, end_d);
        let max_t_d = terrain_hit.as_ref().map_or(1.0_f64, |(_, _, t)| *t);
        if let Some(prop_hit) =
            self.raycast_props_f64(start_d, dir_d, end_d, max_t_d, ignored_props)
        {
            return Some(prop_hit);
        }
        terrain_hit.map(|(surface, n_d, t_d)| {
            (
                ChassisHit {
                    surface,
                    object_kind: CollisionObjectKind::Terrain,
                },
                n_d,
                t_d,
            )
        })
    }

    fn raycast_props_f64(
        &self,
        start_d: DVec3,
        dir_d: DVec3,
        end_d: Option<DVec3>,
        max_t_d: f64,
        ignored_props: &BTreeSet<u32>,
    ) -> Option<(ChassisHit, DVec3, f64)> {
        if self.props_bvh.nodes.is_empty()
            || !start_d.is_finite()
            || !dir_d.is_finite()
            || dir_d.length_squared() <= 1e-18
        {
            return None;
        }
        let inv_dir_d = DVec3::new(
            if dir_d.x.abs() > 1e-300 {
                1.0 / dir_d.x
            } else {
                f64::INFINITY
            },
            if dir_d.y.abs() > 1e-300 {
                1.0 / dir_d.y
            } else {
                f64::INFINITY
            },
            if dir_d.z.abs() > 1e-300 {
                1.0 / dir_d.z
            } else {
                f64::INFINITY
            },
        );

        // Allow a 1e-14 relative tie margin for interior terrain hits; exact closed-endpoint
        // hits at `t = 0.0` or `t = 1.0` are settled with error-free Shewchuk `orient3d`.
        let mut best_t = if max_t_d >= 1.0 {
            1.0
        } else {
            (max_t_d + 1e-14 * max_t_d).min(1.0)
        };
        let mut best_normal = DVec3::Z;
        let mut best_tri_idx = 0usize;
        let mut found = false;

        let mut stack = NodeStack::new();
        stack.push(0);

        while let Some(node_idx) = stack.pop() {
            let Some(node) = self.props_bvh.nodes.get(node_idx) else {
                continue;
            };
            if !ray_intersects_aabb_f64(start_d, inv_dir_d, best_t, &node.aabb) {
                continue;
            }
            match node.kind {
                BtbNodeKind::Internal { left, right } => {
                    stack.push(left);
                    stack.push(right);
                }
                BtbNodeKind::Leaf { start: s, count } => {
                    let end = s.saturating_add(count).min(self.props_bvh.tris.len());
                    if s >= end {
                        continue;
                    }
                    for idx in s..end {
                        let tri = &self.props_bvh.tris[idx];
                        if tri.prop_id != 0 && ignored_props.contains(&tri.prop_id) {
                            continue;
                        }
                        if let Some((t, n)) =
                            intersect_segment_prop_tri_f64(start_d, dir_d, end_d, tri, best_t)
                        {
                            best_t = t.clamp(0.0, 1.0);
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
        let pos_d = start_d + dir_d * best_t;
        let pos = pos_d.as_vec3();
        if !pos.is_finite() {
            return None;
        }
        let normal_d = best_normal.normalize_or(DVec3::Z);
        let normal = normal_d.as_vec3();
        let material = self.surfaces.material(tri.surface_id);
        let bump_layers = [(material.bump_frequency, material.bump_amplitude), (0.0, 0.0)];
        Some((
            ChassisHit {
                surface: SurfaceHit {
                    position: pos,
                    normal,
                    t: best_t as f32,
                    surface_id_0: tri.surface_id,
                    surface_id_1: tri.surface_id,
                    layer_blend: 0.0,
                    primary_surface_id: tri.surface_id,
                    material,
                    bump_layers,
                    shading_depth: 0.0,
                    flags: (false, false),
                },
                object_kind: tri.kind,
            },
            normal_d,
            best_t,
        ))
    }

    /// Registers a retail `"animationobject"` (`def_id = 9`, `RBR!0x00440980` / `0x00440a20`)
    /// spectator/marshal collision sphere (`center = pos_phys + (0, 0, 1.0)`, `radius = 0.3 m`)
    /// for a stage animated character whose `load_*.lua` returns `CreateCollisionMesh() != 0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00440980, rbr_sse_non4gb:0x00440a20, rbr_sse_non4gb:0x00441480
    pub fn add_animated_character_proxy(&mut self, pos_phys: Vec3) {
        if !pos_phys.is_finite() {
            return;
        }
        let center = pos_phys + Vec3::new(0.0, 0.0, 1.0);
        let radius = 0.3f32;
        let aabb = Aabb {
            min: (center - Vec3::splat(radius)).to_array(),
            max: (center + Vec3::splat(radius)).to_array(),
        };
        self.damping_volumes.push(DampingVolume {
            shape: DampingVolumeShape::Sphere { center, radius },
            aabb,
            surface_flag: SURFACE_FLAG_SPECTATOR,
            is_spectator: true,
        });
    }

    /// Retail `CCollisionSystem::PushSphereOutOfTriangles` (`RBR!0x004fe5e0`) used by the 3-stage
    /// chase camera occlusion pipeline (`0x00488840`) to push a camera sphere of radius `radius_m`
    /// out of solid stage terrain and rigid prop triangles.
    ///
    /// Returns `(pushed_pos_phys, did_hit)`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004fe5e0, rbr_sse_non4gb:0x00488840
    #[must_use]
    pub fn push_sphere_out_of_triangles(&self, pos_phys: Vec3, radius_m: f32) -> (Vec3, bool) {
        self.push_sphere_out_of_triangles_with_fidelity(
            pos_phys,
            radius_m,
            rbr_formats::FidelityMode::AuthenticNgp75,
        )
    }

    /// Fidelity-aware chase-camera sphere push-out (`RBR!0x004fe5e0`, `STAGE-B-S2-4`):
    /// - Stage A (`AuthenticNgp75`): pushes along `tri.normal` by `(r - plane_d)` when `0 < plane_d < r`.
    /// - Stage B (`StageBEnhanced`): pushes along the exact closest-point separation vector
    ///   `(cur - closest).normalize()` by `(r - dist)`, avoiding sudden lateral snaps when skimming
    ///   triangle edges/corners while keeping backfaces ignored (`plane_d <= 0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004fe5e0, rbr_sse_non4gb:0x00488840
    #[must_use]
    pub fn push_sphere_out_of_triangles_with_fidelity(
        &self,
        pos_phys: Vec3,
        radius_m: f32,
        fidelity: rbr_formats::FidelityMode,
    ) -> (Vec3, bool) {
        if !pos_phys.is_finite() || !radius_m.is_finite() || radius_m <= 1e-5 {
            return (pos_phys, false);
        }
        let r = radius_m.abs();
        let empty = BTreeSet::new();
        let mut tris = Vec::new();
        self.query_aabb_triangles(
            pos_phys - Vec3::splat(r),
            pos_phys + Vec3::splat(r),
            &empty,
            256,
            &mut tris,
        );
        let mut cur = pos_phys;
        let mut hit = false;
        let r_sq = r * r;
        let use_closest_push = fidelity.fixes_chase_cam_closest_point_sphere_push();
        for tri in &tris {
            if matches!(
                tri.object_kind,
                CollisionObjectKind::BendableProp
                    | CollisionObjectKind::SoftDampingProp
                    | CollisionObjectKind::SpectatorZone { .. }
            ) {
                continue;
            }
            let [v0, v1, v2] = tri.vertices;
            let closest = closest_point_on_triangle(cur, v0, v1, v2);
            let diff = cur - closest;
            let dist_sq = diff.length_squared();
            if dist_sq >= r_sq {
                continue;
            }
            let n = tri.normal;
            let plane_d = (cur - v0).dot(n);
            if plane_d > 0.0 && plane_d < r {
                if use_closest_push {
                    let dist = dist_sq.sqrt();
                    let push_dir = if dist > 1e-5 { diff / dist } else { n };
                    cur += (r - dist) * push_dir;
                } else {
                    cur += (r - plane_d) * n;
                }
                hit = true;
            }
        }
        (cur, hit)
    }

    /// Casts a line segment `start -> end` in physics RH Z-up space and returns the closest hit
    /// (`t` in `[0.0, 1.0]`).
    #[must_use]
    pub fn raycast_segment(&self, start: Vec3, end: Vec3) -> Option<SurfaceHit> {
        if !start.is_finite() || !end.is_finite() {
            return None;
        }
        let start_d = start.as_dvec3();
        let end_d = end.as_dvec3();
        let dir_d = end_d - start_d;
        self.raycast_segment_f64(start_d, dir_d, Some(end_d))
            .map(|(hit, _, _)| hit)
    }

    fn raycast_segment_f64(
        &self,
        start_d: DVec3,
        dir_d: DVec3,
        end_d: Option<DVec3>,
    ) -> Option<(SurfaceHit, DVec3, f64)> {
        if !start_d.is_finite()
            || !dir_d.is_finite()
            || !end_d.unwrap_or(start_d + dir_d).is_finite()
        {
            return None;
        }
        if let Some(btb) = &self.btb_bvh {
            return self.raycast_btb_f64(btb, start_d, dir_d, end_d);
        }
        if self.top_bvh.is_empty() {
            return None;
        }
        let len_sq = dir_d.length_squared();
        if !len_sq.is_finite() || len_sq <= 1e-18 {
            return None;
        }
        let inv_dir_d = DVec3::new(
            if dir_d.x.abs() > 1e-300 {
                1.0 / dir_d.x
            } else {
                f64::INFINITY
            },
            if dir_d.y.abs() > 1e-300 {
                1.0 / dir_d.y
            } else {
                f64::INFINITY
            },
            if dir_d.z.abs() > 1e-300 {
                1.0 / dir_d.z
            } else {
                f64::INFINITY
            },
        );

        let mut best = BestHit {
            t: 1.0,
            b1: 0.0,
            b2: 0.0,
            normal: DVec3::Z,
            chunk_idx: 0,
            tri_idx: 0,
            found: false,
        };

        let mut top_stack = NodeStack::new();
        top_stack.push(0);

        while let Some(top_idx) = top_stack.pop() {
            let Some(node) = self.top_bvh.get(top_idx) else {
                continue;
            };
            if !ray_intersects_aabb_f64(start_d, inv_dir_d, best.t, &node.aabb) {
                continue;
            }
            match node.kind {
                TopNodeKind::Internal { left, right } => {
                    top_stack.push(left);
                    top_stack.push(right);
                }
                TopNodeKind::Chunk { chunk_idx } => {
                    self.raycast_chunk(chunk_idx, start_d, dir_d, end_d, inv_dir_d, &mut best);
                }
            }
        }

        if !best.found {
            return None;
        }

        let chunk = &self.chunks[best.chunk_idx];
        let tri = chunk.triangles[best.tri_idx];
        let pos = (start_d + dir_d * best.t).as_vec3();
        // `best.normal` is already oriented toward the incoming ray origin using the exact
        // crossing sign inside `intersect_segment_triangle_f64`.
        let normal_d = best.normal.normalize_or(DVec3::Z);
        let normal = normal_d.as_vec3();

        let b1_f = best.b1 as f32;
        let b2_f = best.b2 as f32;
        let (u0, v0) = tri.material_layer0_uv(b1_f, b2_f);
        let (u1, v1) = tri.material_layer1_uv(b1_f, b2_f);
        let layer_blend = tri.layer_blend(b1_f, b2_f);
        let shading_depth = tri.shading_depth(b1_f, b2_f);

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
        let (material, bump_layers) =
            self.blend_surface_material_with_bumps(surface_id_0, surface_id_1, layer_blend);

        Some((
            SurfaceHit {
                position: pos,
                normal,
                t: best.t as f32,
                surface_id_0,
                surface_id_1,
                layer_blend,
                primary_surface_id,
                material,
                bump_layers,
                shading_depth,
                flags: (tri.flag_low_bit15(), tri.flag_high_bit15()),
            },
            normal_d,
            best.t,
        ))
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

    /// Collects terrain (`.col` / BTB) and non-ignored trackside prop triangles whose BVH leaves
    /// overlap `[aabb_min, aabb_max]`, matching `rbr_sse_non4gb:0x004ff070` (`rbr_col_query_aabb_leaves`).
    ///
    /// Output is bounded by `max_triangles` (`0` = no output) in deterministic BVH traversal order.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ff070
    pub fn query_aabb_triangles(
        &self,
        aabb_min: Vec3,
        aabb_max: Vec3,
        ignored_props: &BTreeSet<u32>,
        max_triangles: usize,
        out: &mut Vec<WorldCollisionTriangle>,
    ) {
        if max_triangles == 0 || !aabb_min.is_finite() || !aabb_max.is_finite() {
            return;
        }
        let q_min = aabb_min.min(aabb_max);
        let q_max = aabb_min.max(aabb_max);
        let query_aabb = Aabb {
            min: q_min.to_array(),
            max: q_max.to_array(),
        };

        let tri_overlaps_query = |v0: Vec3, v1: Vec3, v2: Vec3| -> bool {
            let tmin = v0.min(v1).min(v2);
            let tmax = v0.max(v1).max(v2);
            tmin.x <= q_max.x
                && tmax.x >= q_min.x
                && tmin.y <= q_max.y
                && tmax.y >= q_min.y
                && tmin.z <= q_max.z
                && tmax.z >= q_min.z
        };

        if let Some(btb) = &self.btb_bvh {
            if !btb.nodes.is_empty() {
                let mut stack = NodeStack::new();
                stack.push(0);
                while let Some(node_idx) = stack.pop() {
                    if out.len() >= max_triangles {
                        return;
                    }
                    let Some(node) = btb.nodes.get(node_idx) else {
                        continue;
                    };
                    if !aabbs_overlap(&query_aabb, &node.aabb) {
                        continue;
                    }
                    match node.kind {
                        BtbNodeKind::Internal { left, right } => {
                            stack.push(left);
                            stack.push(right);
                        }
                        BtbNodeKind::Leaf { start: s, count } => {
                            let end = s.saturating_add(count).min(btb.tris.len());
                            for tri in &btb.tris[s.min(end)..end] {
                                if out.len() >= max_triangles {
                                    return;
                                }
                                if !tri_overlaps_query(tri.v0, tri.v1, tri.v2) {
                                    continue;
                                }
                                // BTB `.x` triangles are DirectX LH CW; after Y/Z swap in
                                // `load_btb_stage`, `(v2 - v0) × (v1 - v0)` points outward (`+Z`
                                // up on flat terrain), matching `.col` at `query_aabb_triangles`.
                                let n = (tri.v2 - tri.v0)
                                    .cross(tri.v1 - tri.v0)
                                    .normalize_or_zero();
                                if n.length_squared() > 0.25 {
                                    out.push(WorldCollisionTriangle {
                                        vertices: [tri.v0, tri.v1, tri.v2],
                                        normal: n,
                                        surface_id: tri.surface_id,
                                        object_kind: CollisionObjectKind::Terrain,
                                        flags: (false, false),
                                    });
                                }
                            }
                        }
                    }
                }
            }
        } else if !self.top_bvh.is_empty() {
            let mut top_stack = NodeStack::new();
            top_stack.push(0);
            while let Some(top_idx) = top_stack.pop() {
                if out.len() >= max_triangles {
                    return;
                }
                let Some(tnode) = self.top_bvh.get(top_idx) else {
                    continue;
                };
                if !aabbs_overlap(&query_aabb, &tnode.aabb) {
                    continue;
                }
                match tnode.kind {
                    TopNodeKind::Internal { left, right } => {
                        top_stack.push(left);
                        top_stack.push(right);
                    }
                    TopNodeKind::Chunk { chunk_idx } => {
                        let Some(chunk) = self.chunks.get(chunk_idx) else {
                            continue;
                        };
                        if chunk.bvh_nodes.is_empty() {
                            continue;
                        }
                        let mut stack = NodeStack::new();
                        let mut visited = VisitedBitset::new(chunk.bvh_nodes.len());
                        stack.push(0);
                        while let Some(node_idx) = stack.pop() {
                            if out.len() >= max_triangles {
                                return;
                            }
                            if !visited.test_and_set(node_idx) {
                                continue;
                            }
                            let Some(bnode) = chunk.bvh_nodes.get(node_idx) else {
                                continue;
                            };
                            if !aabbs_overlap(&query_aabb, &bnode.aabb) {
                                continue;
                            }
                            match bnode.kind {
                                BvhNodeKind::Internal {
                                    left_child,
                                    right_child,
                                    ..
                                } => {
                                    if let Some(l) = left_child {
                                        stack.push(l);
                                    }
                                    if let Some(r) = right_child {
                                        stack.push(r);
                                    }
                                }
                                BvhNodeKind::Leaf {
                                    first_tri,
                                    tri_count,
                                } => {
                                    let end = first_tri
                                        .saturating_add(tri_count)
                                        .min(chunk.triangles.len());
                                    for ti in first_tri.min(end)..end {
                                        if out.len() >= max_triangles {
                                            return;
                                        }
                                        let Some(tri) = chunk.triangles.get(ti) else {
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
                                        if !tri_overlaps_query(v0, v1, v2) {
                                            continue;
                                        }
                                        let n = (v2 - v0).cross(v1 - v0).normalize_or_zero();
                                        if n.length_squared() <= 0.25 {
                                            continue;
                                        }
                                        let (u0, v0_uv) = tri.material_layer0_uv(1.0 / 3.0, 1.0 / 3.0);
                                        let surface_id = self
                                            .material_set
                                            .as_ref()
                                            .map_or(0, |s| s.sample_uv_ngp(tri.material_maps[0], u0, v0_uv));
                                        out.push(WorldCollisionTriangle {
                                            vertices: [v0, v1, v2],
                                            normal: n,
                                            surface_id,
                                            object_kind: CollisionObjectKind::Terrain,
                                            flags: (tri.flag_low_bit15(), tri.flag_high_bit15()),
                                        });
                                    }
                                }
                                BvhNodeKind::ExternalPlaceholder { .. } => {}
                            }
                        }
                    }
                }
            }
        }

        // Also include non-ignored trackside prop triangles overlapping the query AABB.
        if !self.props_bvh.nodes.is_empty() && out.len() < max_triangles {
            let mut stack = NodeStack::new();
            stack.push(0);
            while let Some(node_idx) = stack.pop() {
                if out.len() >= max_triangles {
                    return;
                }
                let Some(node) = self.props_bvh.nodes.get(node_idx) else {
                    continue;
                };
                if !aabbs_overlap(&query_aabb, &node.aabb) {
                    continue;
                }
                match node.kind {
                    BtbNodeKind::Internal { left, right } => {
                        stack.push(left);
                        stack.push(right);
                    }
                    BtbNodeKind::Leaf { start: s, count } => {
                        let end = s.saturating_add(count).min(self.props_bvh.tris.len());
                        for tri in &self.props_bvh.tris[s.min(end)..end] {
                            if out.len() >= max_triangles {
                                return;
                            }
                            if tri.prop_id != 0 && ignored_props.contains(&tri.prop_id) {
                                continue;
                            }
                            let v0 = tri.v0.as_vec3();
                            let v1 = (tri.v0 + tri.e1).as_vec3();
                            let v2 = (tri.v0 + tri.e2).as_vec3();
                            if !tri_overlaps_query(v0, v1, v2) {
                                continue;
                            }
                            let n = tri.unit_normal.as_vec3();
                            if n.length_squared() > 0.25 {
                                out.push(WorldCollisionTriangle {
                                    vertices: [v0, v1, v2],
                                    normal: n,
                                    surface_id: tri.surface_id,
                                    object_kind: tri.kind,
                                    flags: (false, false),
                                });
                            }
                        }
                    }
                }
            }
        }
    }

    /// Pass-3 world triangle overlap fallback (`rbr_sse_non4gb:0x004febc0` -> `0x004fe2d0`),
    /// invoked ONLY when vertex rays and edge rays return zero hits for a convex hull.
    ///
    /// Tests segments from `hull_center` to each world hull vertex against overlapping AABB
    /// triangles with retail penetration gating `1e-5 <= pen <= 0.5 m`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004febc0, rbr_sse_non4gb:0x004fe2d0
    #[must_use]
    pub fn collect_hull_fallback_contacts(
        &self,
        hull_center: Vec3,
        hull_verts_world: &[Vec3],
        hull_aabb_min: Vec3,
        hull_aabb_max: Vec3,
        ignored_props: &BTreeSet<u32>,
    ) -> Vec<(ChassisHit, f32)> {
        let mut tris = Vec::with_capacity(64);
        self.query_aabb_triangles(hull_aabb_min, hull_aabb_max, ignored_props, 256, &mut tris);
        if tris.is_empty() {
            return Vec::new();
        }
        let mut contacts = Vec::new();
        for tri in &tris {
            for &v_world in hull_verts_world {
                if let Some((pos, normal, pen)) =
                    segment_triangle_contact(hull_center, v_world, tri.vertices, tri.normal)
                {
                    let material = self.surfaces.material(tri.surface_id);
                    let bump_layers =
                        [(material.bump_frequency, material.bump_amplitude), (0.0, 0.0)];
                    contacts.push((
                        ChassisHit {
                            surface: SurfaceHit {
                                position: pos,
                                normal,
                                t: 0.0,
                                surface_id_0: tri.surface_id,
                                surface_id_1: tri.surface_id,
                                layer_blend: 0.0,
                                primary_surface_id: tri.surface_id,
                                material,
                                bump_layers,
                                shading_depth: 0.0,
                                flags: tri.flags,
                            },
                            object_kind: tri.object_kind,
                        },
                        pen,
                    ));
                    if contacts.len() >= 16 {
                        return contacts;
                    }
                }
            }
        }
        contacts
    }

    /// Returns `true` iff any solid terrain triangle intersects the vertical line `(x, y)` at a
    /// height strictly inside the open interval `(z_lo, z_hi)`.
    ///
    /// Filtering during traversal ensures a coplanar floor/ceiling at `z_lo` or `z_hi` neither
    /// falsely reports occlusion nor hides an interior deck strictly between `z_lo` and `z_hi`,
    /// and evaluating plane height in `f64` preserves strict inequality at high altitudes.
    fn has_terrain_in_open_vertical_interval(&self, x: f32, y: f32, z_lo: f32, z_hi: f32) -> bool {
        if !(x.is_finite() && y.is_finite() && z_lo.is_finite() && z_hi.is_finite()) || z_lo >= z_hi
        {
            return false;
        }
        let xd = f64::from(x);
        let yd = f64::from(y);
        let z_lo_d = f64::from(z_lo);
        let z_hi_d = f64::from(z_hi);

        if let Some(btb) = &self.btb_bvh {
            if btb.nodes.is_empty() {
                return false;
            }
            let mut stack = NodeStack::new();
            stack.push(0);
            while let Some(node_idx) = stack.pop() {
                let Some(node) = btb.nodes.get(node_idx) else {
                    continue;
                };
                if !aabb_overlaps_open_vertical_line(&node.aabb, x, y, z_lo, z_hi) {
                    continue;
                }
                match node.kind {
                    BtbNodeKind::Internal { left, right } => {
                        stack.push(left);
                        stack.push(right);
                    }
                    BtbNodeKind::Leaf { start: s, count } => {
                        let end = s.saturating_add(count).min(btb.tris.len());
                        if s >= end {
                            continue;
                        }
                        for tri in &btb.tris[s..end] {
                            if triangle_hits_open_vertical_interval(
                                xd, yd, z_lo_d, z_hi_d, tri.v0, tri.v1, tri.v2,
                            ) {
                                return true;
                            }
                        }
                    }
                }
            }
            return false;
        }

        if self.top_bvh.is_empty() {
            return false;
        }
        let mut top_stack = NodeStack::new();
        top_stack.push(0);
        while let Some(top_idx) = top_stack.pop() {
            let Some(node) = self.top_bvh.get(top_idx) else {
                continue;
            };
            if !aabb_overlaps_open_vertical_line(&node.aabb, x, y, z_lo, z_hi) {
                continue;
            }
            match node.kind {
                TopNodeKind::Internal { left, right } => {
                    top_stack.push(left);
                    top_stack.push(right);
                }
                TopNodeKind::Chunk { chunk_idx } => {
                    let Some(chunk) = self.chunks.get(chunk_idx) else {
                        continue;
                    };
                    if chunk.bvh_nodes.is_empty() {
                        continue;
                    }
                    let mut stack = NodeStack::new();
                    let mut visited = VisitedBitset::new(chunk.bvh_nodes.len());
                    stack.push(0);
                    while let Some(node_idx) = stack.pop() {
                        if !visited.test_and_set(node_idx) {
                            continue;
                        }
                        let Some(bnode) = chunk.bvh_nodes.get(node_idx) else {
                            continue;
                        };
                        if !aabb_overlaps_open_vertical_line(&bnode.aabb, x, y, z_lo, z_hi) {
                            continue;
                        }
                        match bnode.kind {
                            BvhNodeKind::Internal {
                                left_child,
                                right_child,
                                ..
                            } => {
                                if let Some(l) = left_child {
                                    stack.push(l);
                                }
                                if let Some(r) = right_child {
                                    stack.push(r);
                                }
                            }
                            BvhNodeKind::Leaf {
                                first_tri,
                                tri_count,
                            } => {
                                let end =
                                    first_tri.saturating_add(tri_count).min(chunk.triangles.len());
                                if first_tri >= end {
                                    continue;
                                }
                                for ti in first_tri..end {
                                    let Some(tri) = chunk.triangles.get(ti) else {
                                        break;
                                    };
                                    let (Some(&p0), Some(&p1), Some(&p2)) = (
                                        chunk.vertices.get(tri.indices[0] as usize),
                                        chunk.vertices.get(tri.indices[1] as usize),
                                        chunk.vertices.get(tri.indices[2] as usize),
                                    ) else {
                                        continue;
                                    };
                                    if triangle_hits_open_vertical_interval(
                                        xd,
                                        yd,
                                        z_lo_d,
                                        z_hi_d,
                                        Vec3::from(p0),
                                        Vec3::from(p1),
                                        Vec3::from(p2),
                                    ) {
                                        return true;
                                    }
                                }
                            }
                            BvhNodeKind::ExternalPlaceholder { .. } => {}
                        }
                    }
                }
            }
        }
        false
    }

    #[cfg(test)]
    fn blend_surface_material(&self, id0: u8, id1: u8, blend: f32) -> SurfaceMaterial {
        self.blend_surface_material_with_bumps(id0, id1, blend).0
    }

    fn blend_surface_material_with_bumps(
        &self,
        id0: u8,
        id1: u8,
        blend: f32,
    ) -> (SurfaceMaterial, [(f32, f32); 2]) {
        let m0 = self.surfaces.material(id0);
        // Exact `NGP.dll!0x1005e946..0x1005e951` (`RP-18`): secondary sentinel `0xFE (254)`
        // maps to primary surface `id0` just like `0`.
        if id1 == 0 || id1 == 254 || id1 == id0 || blend <= 0.01 {
            let bumps = [(m0.bump_frequency, m0.bump_amplitude), (0.0, 0.0)];
            return (m0, bumps);
        }
        let m1 = self.surfaces.material(id1);
        let w = blend.clamp(0.0, 1.0);
        let dominant = if w > 0.5 { &m1 } else { &m0 };
        // `RP2-3`: never lerp a nonzero wavelength against `0.0` (which shrinks the period and
        // aliases bump frequency up to 20×); preserve per-layer `(period, weighted_amp)` pairs
        // matching `NGP.dll!0x1005e990..0x1005eab2`.
        let bump_frequency = if m0.bump_frequency <= 1e-4 {
            m1.bump_frequency
        } else if m1.bump_frequency <= 1e-4 {
            m0.bump_frequency
        } else {
            m0.bump_frequency * (1.0 - w) + m1.bump_frequency * w
        };
        let bumps = [
            (m0.bump_frequency, m0.bump_amplitude * (1.0 - w)),
            (m1.bump_frequency, m1.bump_amplitude * w),
        ];
        (
            SurfaceMaterial {
                id: dominant.id,
                name: dominant.name.clone(),
                surface_type: dominant.surface_type,
                grip_static: m0.grip_static * (1.0 - w) + m1.grip_static * w,
                grip_kinetic: m0.grip_kinetic * (1.0 - w) + m1.grip_kinetic * w,
                grip_static_soil: m0.grip_static_soil * (1.0 - w) + m1.grip_static_soil * w,
                grip_kinetic_soil: m0.grip_kinetic_soil * (1.0 - w) + m1.grip_kinetic_soil * w,
                sink_factor: m0.sink_factor * (1.0 - w) + m1.sink_factor * w,
                solid_ground_offset: m0.solid_ground_offset * (1.0 - w)
                    + m1.solid_ground_offset * w,
                soil_thickness: m0.soil_thickness * (1.0 - w) + m1.soil_thickness * w,
                soil_density: m0.soil_density * (1.0 - w) + m1.soil_density * w,
                rolling_resistance: m0.rolling_resistance * (1.0 - w) + m1.rolling_resistance * w,
                bump_frequency,
                bump_amplitude: m0.bump_amplitude * (1.0 - w) + m1.bump_amplitude * w,
                wetness: m0.wetness * (1.0 - w) + m1.wetness * w,
                sidewall_wet_cooling: m0.sidewall_wet_cooling * (1.0 - w)
                    + m1.sidewall_wet_cooling * w,
                coll_my_high: m0.coll_my_high * (1.0 - w) + m1.coll_my_high * w,
                coll_my_low: m0.coll_my_low * (1.0 - w) + m1.coll_my_low * w,
                restitution_high: m0.restitution_high * (1.0 - w) + m1.restitution_high * w,
                restitution_low: m0.restitution_low * (1.0 - w) + m1.restitution_low * w,
                flags: dominant.flags,
                from_ngp_dll: m0.from_ngp_dll || m1.from_ngp_dll,
            },
            bumps,
        )
    }

    fn raycast_chunk(
        &self,
        chunk_idx: usize,
        start_d: DVec3,
        dir_d: DVec3,
        end_d: Option<DVec3>,
        inv_dir_d: DVec3,
        best: &mut BestHit,
    ) {
        let Some(chunk) = self.chunks.get(chunk_idx) else {
            return;
        };
        if chunk.bvh_nodes.is_empty() {
            return;
        }
        let mut stack = NodeStack::new();
        let mut visited = VisitedBitset::new(chunk.bvh_nodes.len());
        stack.push(0);

        while let Some(node_idx) = stack.pop() {
            if !visited.test_and_set(node_idx) {
                continue;
            }
            let Some(node) = chunk.bvh_nodes.get(node_idx) else {
                continue;
            };
            if !ray_intersects_aabb_f64(start_d, inv_dir_d, best.t, &node.aabb) {
                continue;
            }
            match node.kind {
                BvhNodeKind::Internal {
                    left_child,
                    right_child,
                    ..
                } => {
                    if let Some(l) = left_child {
                        stack.push(l);
                    }
                    if let Some(r) = right_child {
                        stack.push(r);
                    }
                }
                BvhNodeKind::Leaf {
                    first_tri,
                    tri_count,
                } => {
                    let end = first_tri.saturating_add(tri_count).min(chunk.triangles.len());
                    if first_tri >= end {
                        continue;
                    }
                    for ti in first_tri..end {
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
                            intersect_segment_triangle_f64(start_d, dir_d, end_d, v0, v1, v2, best.t)
                        {
                            best.t = t.clamp(0.0, 1.0);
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

/// Stack-backed traversal stack that stays allocation-free up to depth 128 and spills cleanly to a
/// `Vec` for arbitrarily deep validated trees without ever silently dropping children.
struct NodeStack {
    inline: [usize; 128],
    inline_len: usize,
    spill: Vec<usize>,
}

impl NodeStack {
    #[inline]
    fn new() -> Self {
        Self {
            inline: [0; 128],
            inline_len: 0,
            spill: Vec::new(),
        }
    }

    #[inline]
    fn push(&mut self, idx: usize) {
        if self.inline_len < self.inline.len() {
            self.inline[self.inline_len] = idx;
            self.inline_len += 1;
        } else {
            self.spill.push(idx);
        }
    }

    #[inline]
    fn pop(&mut self) -> Option<usize> {
        if let Some(v) = self.spill.pop() {
            Some(v)
        } else if self.inline_len > 0 {
            self.inline_len -= 1;
            Some(self.inline[self.inline_len])
        } else {
            None
        }
    }
}

/// Per-query visited node bitset (stack-allocated for `<= 4096` nodes, heap fallback beyond) so
/// shared-subtree DAGs visit each unique node at most once in O(N) without losing any reachable leaf.
struct VisitedBitset {
    inline: [u64; 64],
    heap: Vec<u64>,
    len: usize,
}

impl VisitedBitset {
    #[inline]
    fn new(node_count: usize) -> Self {
        let words = node_count.div_ceil(64);
        let heap = if words > 64 { vec![0u64; words] } else { Vec::new() };
        Self {
            inline: [0u64; 64],
            heap,
            len: node_count,
        }
    }

    /// Marks `idx` as visited and returns `true` iff it had not yet been visited.
    #[inline]
    fn test_and_set(&mut self, idx: usize) -> bool {
        if idx >= self.len {
            return false;
        }
        let word = idx >> 6;
        let bit = 1u64 << (idx & 63);
        let slot = if self.heap.is_empty() {
            &mut self.inline[word]
        } else {
            &mut self.heap[word]
        };
        if (*slot & bit) != 0 {
            false
        } else {
            *slot |= bit;
            true
        }
    }
}

struct BestHit {
    t: f64,
    b1: f64,
    b2: f64,
    normal: DVec3,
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

/// Conservatively widens `.col` BVH leaf and ancestor AABBs bottom-up to enclose every finite
/// vertex of their referenced triangles. Shipped RBR `.col` maps contain quantized leaf AABBs
/// up to ~1 ULP narrower than their own triangle vertices; refitting at load time guarantees
/// exact vertex containment without adding world-coordinate slab padding.
fn refit_col_chunk_aabbs(chunk: &mut ColChunk) {
    let n = chunk.bvh_nodes.len();
    if n == 0 {
        return;
    }
    let mut state = vec![0u8; n];
    let mut stack: Vec<(usize, bool)> = Vec::with_capacity(64);
    stack.push((0, false));
    while let Some((idx, expanded)) = stack.pop() {
        if idx >= n {
            continue;
        }
        if expanded {
            let (left_c, right_c) = match chunk.bvh_nodes[idx].kind {
                BvhNodeKind::Internal {
                    left_child,
                    right_child,
                    ..
                } => (left_child, right_child),
                _ => (None, None),
            };
            let mut aabb = chunk.bvh_nodes[idx].aabb;
            if let Some(l) = left_c
                && l < n
            {
                aabb = union_aabb(&aabb, &chunk.bvh_nodes[l].aabb);
            }
            if let Some(r) = right_c
                && r < n
            {
                aabb = union_aabb(&aabb, &chunk.bvh_nodes[r].aabb);
            }
            chunk.bvh_nodes[idx].aabb = aabb;
            state[idx] = 2;
            continue;
        }
        if state[idx] != 0 {
            continue;
        }
        state[idx] = 1;
        match chunk.bvh_nodes[idx].kind {
            BvhNodeKind::Leaf {
                first_tri,
                tri_count,
            } => {
                let end = first_tri.saturating_add(tri_count).min(chunk.triangles.len());
                if first_tri < end {
                    let mut aabb = chunk.bvh_nodes[idx].aabb;
                    for ti in first_tri..end {
                        let tri = chunk.triangles[ti];
                        for vi in tri.indices {
                            if let Some(&p) = chunk.vertices.get(vi as usize)
                                && p[0].is_finite()
                                && p[1].is_finite()
                                && p[2].is_finite()
                            {
                                aabb.min[0] = aabb.min[0].min(p[0]);
                                aabb.min[1] = aabb.min[1].min(p[1]);
                                aabb.min[2] = aabb.min[2].min(p[2]);
                                aabb.max[0] = aabb.max[0].max(p[0]);
                                aabb.max[1] = aabb.max[1].max(p[1]);
                                aabb.max[2] = aabb.max[2].max(p[2]);
                            }
                        }
                    }
                    chunk.bvh_nodes[idx].aabb = aabb;
                }
                state[idx] = 2;
            }
            BvhNodeKind::Internal {
                left_child,
                right_child,
                ..
            } => {
                stack.push((idx, true));
                if let Some(l) = left_child
                    && l < n
                    && state[l] == 0
                {
                    stack.push((l, false));
                }
                if let Some(r) = right_child
                    && r < n
                    && state[r] == 0
                {
                    stack.push((r, false));
                }
            }
            BvhNodeKind::ExternalPlaceholder { .. } => {
                state[idx] = 2;
            }
        }
    }
}

#[inline]
fn ray_intersects_aabb_f64(origin: DVec3, inv_dir: DVec3, max_t: f64, aabb: &Aabb) -> bool {
    const SLAB_EPS: f64 = 1e-12;
    let mut tmin = -SLAB_EPS;
    let mut tmax = max_t + SLAB_EPS;

    for axis in 0..3 {
        let lo_a = f64::from(aabb.min[axis]);
        let hi_a = f64::from(aabb.max[axis]);
        let inv = inv_dir[axis];
        if inv.is_infinite() {
            if origin[axis] < lo_a || origin[axis] > hi_a {
                return false;
            }
        } else {
            let t1 = (lo_a - origin[axis]) * inv;
            let t2 = (hi_a - origin[axis]) * inv;
            if !t1.is_finite() || !t2.is_finite() {
                return true;
            }
            let lo = t1.min(t2) - SLAB_EPS;
            let hi = t1.max(t2) + SLAB_EPS;
            tmin = tmin.max(lo);
            tmax = tmax.min(hi);
            if tmax < tmin {
                return false;
            }
        }
    }
    true
}

/// Retail `rbr_sse_non4gb:0x004fe2d0` (`rbr_col_segment_triangle_contact`): tests segment
/// `seg_a -> seg_b` against triangle `tri`, returning `(contact_pos, outward_normal, penetration_m)`
/// when the segment crosses the triangle face with `1e-5 <= penetration_m <= 0.5 m`.
///
/// Provenance: rbr_sse_non4gb:0x004fe2d0
#[must_use]
pub fn segment_triangle_contact(
    seg_a: Vec3,
    seg_b: Vec3,
    tri: [Vec3; 3],
    tri_normal_hint: Vec3,
) -> Option<(Vec3, Vec3, f32)> {
    if !(seg_a.is_finite()
        && seg_b.is_finite()
        && tri[0].is_finite()
        && tri[1].is_finite()
        && tri[2].is_finite())
    {
        return None;
    }
    let start_d = seg_a.as_dvec3();
    let end_d = seg_b.as_dvec3();
    let dir_d = end_d - start_d;
    if dir_d.length_squared() <= 1e-12 {
        return None;
    }
    let (t, _b1, _b2, normal_d) =
        intersect_segment_triangle_f64(start_d, dir_d, Some(end_d), tri[0], tri[1], tri[2], 1.0)?;
    let mut n = normal_d.normalize_or_zero().as_vec3();
    if n.length_squared() <= 0.25 {
        n = tri_normal_hint.normalize_or_zero();
    }
    if n.length_squared() <= 0.25 {
        return None;
    }
    // Orient normal toward `seg_a` (the interior/hull-center origin of the segment).
    if (seg_b - seg_a).dot(n) > 0.0 {
        n = -n;
    }
    let hit_pos = (start_d + dir_d * t).as_vec3();
    // Penetration depth is the signed projection of the protruding endpoint `seg_b` behind the plane.
    let pen = -(seg_b - hit_pos).dot(n);
    if !pen.is_finite() || !(1.0e-5..=0.5).contains(&pen) {
        return None;
    }
    Some((hit_pos, n, pen))
}

/// Möller–Trumbore double-sided segment-triangle intersection in `f64` returning
/// `(t, b1, b2, unnormalized_normal)`. Rejects non-finite intermediates and enforces exact
/// closed-segment plane & edge classification (`RBR!0x004fe810`) via two-sided Shewchuk
/// expansions on grazing and boundary-touching rays (eliminating division-by-`det` barycentric
/// drift, same-side phantom hits, and endpoint rounding misses).
#[inline]
#[allow(clippy::too_many_arguments)]
fn intersect_segment_triangle_f64(
    origin: DVec3,
    dir: DVec3,
    end_d: Option<DVec3>,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    max_t: f64,
) -> Option<(f64, f64, f64, DVec3)> {
    const BARY_EPS: f64 = 1e-9;
    const BOUNDARY_BAND: f64 = 1e-4;
    if !(v0.is_finite() && v1.is_finite() && v2.is_finite()) {
        return None;
    }
    let v0_d = v0.as_dvec3();
    let e1 = v1.as_dvec3() - v0_d;
    let e2 = v2.as_dvec3() - v0_d;
    let normal = e1.cross(e2);
    if !normal.is_finite() {
        return None;
    }
    let n_len_sq = normal.length_squared();
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    let tvec = origin - v0_d;
    let e1_sq = e1.length_squared();
    let e2_sq = e2.length_squared();
    let dir_sq = dir.length_squared();
    let l_span_sq = e1_sq.max(e2_sq).max(tvec.length_squared());
    let is_grazing = n_len_sq <= 0.0
        || !det.is_finite()
        || det.abs() < 1e-12
        || det * det < 1e-10 * l_span_sq * e1_sq.max(e2_sq) * dir_sq;

    if is_grazing {
        let sa_approx = tvec.dot(normal);
        let sb_approx = if let Some(end) = end_d {
            (end - v0_d).dot(normal)
        } else {
            sa_approx + dir.dot(normal)
        };
        let end_span = end_d.map_or(0.0, |e| (e - v0_d).length());
        // Bound cross-product cancellation using `|e1| * |e2|` (never rounded `|e1 × e2|`), so
        // nearly collinear sliver triangles always fall through to the exact Shewchuk kernel.
        let cross_scale = (e1_sq * e2_sq).sqrt();
        let err_bound = 1e-10 * (tvec.length().max(end_span) + dir.length()) * cross_scale;
        if (sa_approx > err_bound && sb_approx > err_bound)
            || (sa_approx < -err_bound && sb_approx < -err_bound)
        {
            return None;
        }
        let x0 = f64::from(v0.x);
        let y0 = f64::from(v0.y);
        let z0 = f64::from(v0.z);
        let e1x = two_diff_exp(f64::from(v1.x), x0);
        let e1y = two_diff_exp(f64::from(v1.y), y0);
        let e1z = two_diff_exp(f64::from(v1.z), z0);
        let e2x = two_diff_exp(f64::from(v2.x), x0);
        let e2y = two_diff_exp(f64::from(v2.y), y0);
        let e2z = two_diff_exp(f64::from(v2.z), z0);
        let r0x = two_diff_exp(origin.x, x0);
        let r0y = two_diff_exp(origin.y, y0);
        let r0z = two_diff_exp(origin.z, z0);
        let (t, b1_c, b2_c, oriented_normal) = if let Some(end) = end_d {
            let dx = two_diff_exp(end.x, origin.x);
            let dy = two_diff_exp(end.y, origin.y);
            let dz = two_diff_exp(end.z, origin.z);
            let bx = two_diff_exp(end.x, x0);
            let by = two_diff_exp(end.y, y0);
            let bz = two_diff_exp(end.z, z0);
            exact_segment_triangle_hit(
                [&e1x, &e1y, &e1z],
                [&e2x, &e2y, &e2z],
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                Some([&bx, &by, &bz]),
                max_t,
            )?
        } else {
            let dx = [dir.x];
            let dy = [dir.y];
            let dz = [dir.z];
            exact_segment_triangle_hit(
                [&e1x, &e1y, &e1z],
                [&e2x, &e2y, &e2z],
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                None,
                max_t,
            )?
        };
        let pos = origin + dir * t;
        if !pos.is_finite() {
            return None;
        }
        let out_normal = if oriented_normal.is_finite() && oriented_normal.length_squared() > 0.0 {
            oriented_normal
        } else {
            normal
        };
        return Some((t, b1_c, b2_c, out_normal));
    }

    let inv_det = 1.0 / det;
    let b1 = tvec.dot(pvec) * inv_det;
    if !b1.is_finite() || !(-BARY_EPS..=1.0 + BARY_EPS).contains(&b1) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let b2 = dir.dot(qvec) * inv_det;
    if !b2.is_finite() || b2 < -BARY_EPS || b1 + b2 > 1.0 + BARY_EPS {
        return None;
    }
    let mut t = e2.dot(qvec) * inv_det;
    if !t.is_finite() || t < -BOUNDARY_BAND || t > max_t + BOUNDARY_BAND {
        return None;
    }
    if t <= BOUNDARY_BAND || t >= 1.0 - BOUNDARY_BAND {
        let (sa_exp, sb_exp) = orient3d_segment_expansions(v0, v1, v2, origin, dir, end_d);
        let sa = expansion_sign(&sa_exp);
        let sb = expansion_sign(&sb_exp);
        if sa * sb > 0 || (sa == 0 && sb == 0) {
            return None;
        }
        if sa == 0 {
            t = 0.0;
        } else if sb == 0 {
            t = 1.0;
        } else if !(0.0..=1.0).contains(&t) {
            let sa_f = expansion_approx(&sa_exp);
            let sb_f = expansion_approx(&sb_exp);
            let denom = sa_f - sb_f;
            t = if denom.is_finite() && denom != 0.0 {
                (sa_f / denom).clamp(0.0, 1.0)
            } else {
                t.clamp(0.0, 1.0)
            };
        }
    }
    if t < 0.0 || t > max_t {
        return None;
    }
    let pos = origin + dir * t;
    if !pos.is_finite() {
        return None;
    }
    let b1_c = b1.clamp(0.0, 1.0);
    let b2_c = b2.clamp(0.0, 1.0 - b1_c);
    // On the non-grazing fast path, `det = -dir · normal` has exact sign; `det > 0` means
    // `normal` already faces the incoming ray origin.
    let oriented_normal = if det < 0.0 { -normal } else { normal };
    Some((t, b1_c, b2_c, oriented_normal))
}

/// High-precision `f64` Möller–Trumbore intersection against a translation-invariant `PropColTri`.
/// Preserves exact local-frame normals, contact distances, and two-sided Shewchuk plane & edge
/// classification on grazing and boundary-touching rays even kilometers from stage origin.
/// Exact Shewchuk segment intersection against a `PropColTri` using its exact anchor and edge
/// expansions when present (or exact `f64` `v0, e1, e2` directly when no rounding tail exists).
fn exact_prop_tri_hit(
    origin: DVec3,
    dir: DVec3,
    end_d: Option<DVec3>,
    tri: &PropColTri,
    max_t: f64,
) -> Option<(f64, DVec3)> {
    let (t, _, _, oriented_normal) = if let Some(ex) = tri.exact.as_deref() {
        let r0x = sub_scalar_from_exp(origin.x, &ex.v0[0]);
        let r0y = sub_scalar_from_exp(origin.y, &ex.v0[1]);
        let r0z = sub_scalar_from_exp(origin.z, &ex.v0[2]);
        let e1 = [ex.e1[0].as_slice(), ex.e1[1].as_slice(), ex.e1[2].as_slice()];
        let e2 = [ex.e2[0].as_slice(), ex.e2[1].as_slice(), ex.e2[2].as_slice()];
        if let Some(end) = end_d {
            let dx = two_diff_exp(end.x, origin.x);
            let dy = two_diff_exp(end.y, origin.y);
            let dz = two_diff_exp(end.z, origin.z);
            let bx = sub_scalar_from_exp(end.x, &ex.v0[0]);
            let by = sub_scalar_from_exp(end.y, &ex.v0[1]);
            let bz = sub_scalar_from_exp(end.z, &ex.v0[2]);
            exact_segment_triangle_hit(
                e1,
                e2,
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                Some([&bx, &by, &bz]),
                max_t,
            )?
        } else {
            let dx = [dir.x];
            let dy = [dir.y];
            let dz = [dir.z];
            exact_segment_triangle_hit(
                e1,
                e2,
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                None,
                max_t,
            )?
        }
    } else {
        let e1x = [tri.e1.x];
        let e1y = [tri.e1.y];
        let e1z = [tri.e1.z];
        let e2x = [tri.e2.x];
        let e2y = [tri.e2.y];
        let e2z = [tri.e2.z];
        let r0x = two_diff_exp(origin.x, tri.v0.x);
        let r0y = two_diff_exp(origin.y, tri.v0.y);
        let r0z = two_diff_exp(origin.z, tri.v0.z);
        if let Some(end) = end_d {
            let dx = two_diff_exp(end.x, origin.x);
            let dy = two_diff_exp(end.y, origin.y);
            let dz = two_diff_exp(end.z, origin.z);
            let bx = two_diff_exp(end.x, tri.v0.x);
            let by = two_diff_exp(end.y, tri.v0.y);
            let bz = two_diff_exp(end.z, tri.v0.z);
            exact_segment_triangle_hit(
                [&e1x, &e1y, &e1z],
                [&e2x, &e2y, &e2z],
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                Some([&bx, &by, &bz]),
                max_t,
            )?
        } else {
            let dx = [dir.x];
            let dy = [dir.y];
            let dz = [dir.z];
            exact_segment_triangle_hit(
                [&e1x, &e1y, &e1z],
                [&e2x, &e2y, &e2z],
                [&r0x, &r0y, &r0z],
                [&dx, &dy, &dz],
                None,
                max_t,
            )?
        }
    };
    let unit = oriented_normal.normalize_or(tri.unit_normal);
    Some((t, unit))
}

#[inline]
fn intersect_segment_prop_tri_f64(
    origin: DVec3,
    dir: DVec3,
    end_d: Option<DVec3>,
    tri: &PropColTri,
    max_t: f64,
) -> Option<(f64, DVec3)> {
    const BOUNDARY_BAND: f64 = 1e-4;
    if !(tri.v0.is_finite() && tri.e1.is_finite() && tri.e2.is_finite()) {
        return None;
    }
    let (v0_tail, v0_tail_abs, e1_tail_sq, e2_tail_sq) = if let Some(ex) = tri.exact.as_deref() {
        (
            ex.v0_tail,
            ex.v0_tail_abs,
            ex.e1_tail_abs.length_squared(),
            ex.e2_tail_abs.length_squared(),
        )
    } else {
        (DVec3::ZERO, DVec3::ZERO, 0.0, 0.0)
    };
    let pvec = dir.cross(tri.e2);
    let det = tri.e1.dot(pvec);
    let tvec = (origin - tri.v0) - v0_tail;
    let e1_sq = tri.e1.length_squared();
    let e2_sq = tri.e2.length_squared();
    let dir_sq = dir.length_squared();
    let l_span_sq = e1_sq.max(e2_sq).max(tvec.length_squared());
    let is_grazing = tri.unit_normal.length_squared() <= 0.0
        || !det.is_finite()
        || det.abs() < 1e-12
        || det * det < 1e-10 * l_span_sq * e1_sq.max(e2_sq) * dir_sq
        || v0_tail_abs.length_squared() > 1e-24 * e1_sq.min(e2_sq)
        || e1_tail_sq > 1e-24 * e1_sq
        || e2_tail_sq > 1e-24 * e2_sq;

    if is_grazing {
        let normal = tri.e1.cross(tri.e2);
        if !normal.is_finite() {
            return None;
        }
        let end_tvec = end_d.map(|e| (e - tri.v0) - v0_tail);
        let sa_approx = tvec.dot(normal);
        let sb_approx = if let Some(et) = end_tvec {
            et.dot(normal)
        } else {
            sa_approx + dir.dot(normal)
        };
        let end_span = end_tvec.map_or(0.0, DVec3::length);
        let cross_scale = (e1_sq * e2_sq).sqrt();
        let err_bound = (1e-10 * (tvec.length().max(end_span) + dir.length())
            + 4.0 * v0_tail_abs.length())
            * cross_scale;
        if (sa_approx > err_bound && sb_approx > err_bound)
            || (sa_approx < -err_bound && sb_approx < -err_bound)
        {
            return None;
        }
        return exact_prop_tri_hit(origin, dir, end_d, tri, max_t);
    }

    let inv_det = 1.0 / det;
    let b1 = tvec.dot(pvec) * inv_det;
    if !b1.is_finite() || !(-BOUNDARY_BAND..=1.0 + BOUNDARY_BAND).contains(&b1) {
        return None;
    }
    let qvec = tvec.cross(tri.e1);
    let b2 = dir.dot(qvec) * inv_det;
    if !b2.is_finite() || b2 < -BOUNDARY_BAND || b1 + b2 > 1.0 + BOUNDARY_BAND {
        return None;
    }
    let t = tri.e2.dot(qvec) * inv_det;
    if !t.is_finite() || t < -BOUNDARY_BAND || t > max_t + BOUNDARY_BAND {
        return None;
    }
    if b1 <= BOUNDARY_BAND
        || b2 <= BOUNDARY_BAND
        || b1 + b2 >= 1.0 - BOUNDARY_BAND
        || t <= BOUNDARY_BAND
        || t >= 1.0 - BOUNDARY_BAND
        || t >= max_t - BOUNDARY_BAND
    {
        return exact_prop_tri_hit(origin, dir, end_d, tri, max_t);
    }
    if t < 0.0 || t > max_t {
        return None;
    }
    let oriented_normal = if det < 0.0 {
        -tri.unit_normal
    } else {
        tri.unit_normal
    };
    Some((t, oriented_normal))
}

#[inline]
fn aabb_overlaps_open_vertical_line(aabb: &Aabb, x: f32, y: f32, z_lo: f32, z_hi: f32) -> bool {
    const XY_PAD: f32 = 1e-4;
    x >= aabb.min[0] - XY_PAD
        && x <= aabb.max[0] + XY_PAD
        && y >= aabb.min[1] - XY_PAD
        && y <= aabb.max[1] + XY_PAD
        && aabb.max[2] > z_lo
        && aabb.min[2] < z_hi
}

#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    let err = (a - (x - bv)) + (b - bv);
    (x, err)
}

#[inline]
fn two_diff_exp(a: f64, b: f64) -> [f64; 2] {
    let (hi, lo) = two_sum(a, -b);
    [lo, hi]
}

#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    let err = a.mul_add(b, -x);
    (x, err)
}

/// Shewchuk Algorithm 23 (`compress`) on an arbitrary-length non-overlapping expansion: strips
/// zeros, preserves the exact real sum identically, and guarantees the last element approximates
/// the sum within 1 ULP.
fn compress_expansion(e: &mut Vec<f64>) {
    e.retain(|&v| v != 0.0);
    let n = e.len();
    if n == 0 {
        e.push(0.0);
        return;
    }
    if n == 1 || e.iter().any(|v| !v.is_finite()) {
        return;
    }
    let mut g = vec![0.0f64; n];
    let mut q = e[n - 1];
    let mut bottom = n - 1;
    for i in (0..n - 1).rev() {
        let (q_new, h) = two_sum(q, e[i]);
        if h != 0.0 {
            g[bottom] = q_new;
            bottom -= 1;
            q = h;
        } else {
            q = q_new;
        }
    }
    g[bottom] = q;
    let mut top = 0usize;
    for &gi in &g[bottom + 1..n] {
        let (q_new, h) = two_sum(gi, q);
        if h != 0.0 {
            e[top] = h;
            top += 1;
        }
        q = q_new;
    }
    e[top] = q;
    e.truncate(top + 1);
    if e.len() > 1 {
        e.retain(|&v| v != 0.0);
        if e.is_empty() {
            e.push(0.0);
        }
    }
}

/// Exact Shewchuk expansion of `scalar - sum(exp)`.
#[inline]
fn sub_scalar_from_exp(scalar: f64, exp: &[f64]) -> Vec<f64> {
    let mut acc = vec![scalar];
    let mut tmp = Vec::with_capacity(exp.len() + 1);
    for &c in exp {
        if c != 0.0 {
            grow_expansion(&acc, -c, &mut tmp);
            std::mem::swap(&mut acc, &mut tmp);
        }
    }
    acc
}

#[inline]
fn grow_prod_term(acc: &mut Vec<f64>, tmp: &mut Vec<f64>, a: f64, b: f64) {
    if a == 0.0 || b == 0.0 {
        return;
    }
    let (hi, lo) = two_prod(a, b);
    if lo != 0.0 {
        grow_expansion(acc, lo, tmp);
        std::mem::swap(acc, tmp);
    }
    if hi != 0.0 {
        grow_expansion(acc, hi, tmp);
        std::mem::swap(acc, tmp);
    }
}

/// Exact Shewchuk expansion of `origin + local.x * cols[0] + local.y * cols[1] + local.z * cols[2]`
/// for arbitrary finite `f64` vectors and matrix columns (using `two_prod` + `grow_expansion`).
fn exact_affine_point_exp(origin: DVec3, local: DVec3, cols: [DVec3; 3]) -> [Vec<f64>; 3] {
    std::array::from_fn(|axis| {
        let mut acc = Vec::with_capacity(8);
        let mut tmp = Vec::with_capacity(8);
        let o = origin[axis];
        if o != 0.0 {
            acc.push(o);
        }
        for col_i in 0..3 {
            grow_prod_term(&mut acc, &mut tmp, local[col_i], cols[col_i][axis]);
        }
        compress_expansion(&mut acc);
        acc
    })
}

/// Computes exact-zero and exact-unit rotation basis columns `[c0, c1, c2]` directly from a raw
/// `[f32; 4]` quaternion `(x, y, z, w)` via the rational formula `R(q) = N(q) / ||q||^2` without
/// intermediate `sqrt` normalization. Uses the exact same `f32` validity guard as
/// `normalize_quat_or_identity` (`lsq.is_finite() && lsq > 1e-12`) so static collision triangles,
/// breakable-prop handoff poses, and damping OBBs always agree on accept vs. identity fallback,
/// while preserving raw `[f32; 4]` components for exact basis arithmetic on accepted inputs.
fn quat_basis_cols_d(q_raw: [f32; 4]) -> [DVec3; 3] {
    let lsq_f32 = Quat::from_array(q_raw).length_squared();
    if !(lsq_f32.is_finite() && lsq_f32 > 1e-12) {
        return [DVec3::X, DVec3::Y, DVec3::Z];
    }
    let x = f64::from(q_raw[0]);
    let y = f64::from(q_raw[1]);
    let z = f64::from(q_raw[2]);
    let w = f64::from(q_raw[3]);
    let x2 = x * x;
    let y2 = y * y;
    let z2 = z * z;
    let w2 = w * w;
    let sum4 = |a: f64, b: f64, c: f64, d: f64| -> Vec<f64> {
        let mut acc = Vec::with_capacity(4);
        let mut tmp = Vec::with_capacity(4);
        for v in [a, b, c, d] {
            if v != 0.0 {
                grow_expansion(&acc, v, &mut tmp);
                std::mem::swap(&mut acc, &mut tmp);
            }
        }
        compress_expansion(&mut acc);
        acc
    };
    let n2_exp = sum4(w2, x2, y2, z2);
    let n2 = expansion_approx(&n2_exp);
    if !(n2.is_finite() && n2 > 0.0) {
        return [DVec3::X, DVec3::Y, DVec3::Z];
    }
    let div_n2 = |num_exp: Vec<f64>| -> f64 {
        if expansion_sign(&num_exp) == 0 {
            return 0.0;
        }
        if expansion_sign(&expansion_sub(&num_exp, &n2_exp)) == 0 {
            return 1.0;
        }
        if expansion_sign(&expansion_sum(&num_exp, &n2_exp)) == 0 {
            return -1.0;
        }
        expansion_approx(&num_exp) / n2
    };
    let xy = x * y;
    let xz = x * z;
    let yz = y * z;
    let wx = w * x;
    let wy = w * y;
    let wz = w * z;
    [
        DVec3::new(
            div_n2(sum4(w2, x2, -y2, -z2)),
            div_n2(sum4(2.0 * xy, 2.0 * wz, 0.0, 0.0)),
            div_n2(sum4(2.0 * xz, -2.0 * wy, 0.0, 0.0)),
        ),
        DVec3::new(
            div_n2(sum4(2.0 * xy, -2.0 * wz, 0.0, 0.0)),
            div_n2(sum4(w2, -x2, y2, -z2)),
            div_n2(sum4(2.0 * yz, 2.0 * wx, 0.0, 0.0)),
        ),
        DVec3::new(
            div_n2(sum4(2.0 * xz, 2.0 * wy, 0.0, 0.0)),
            div_n2(sum4(2.0 * yz, -2.0 * wx, 0.0, 0.0)),
            div_n2(sum4(w2, -x2, -y2, z2)),
        ),
    ]
}

/// Exact Shewchuk expansion of `cols * (lv1 - lv0)` (using `two_diff_exp` per local axis and
/// `two_prod` per matrix entry), guaranteeing `exact_affine_point_exp(o, lv0, cols) +
/// exact_mat3_diff_exp(lv1, lv0, cols) == exact_affine_point_exp(o, lv1, cols)` identically.
fn exact_mat3_diff_exp(lv1: DVec3, lv0: DVec3, cols: [DVec3; 3]) -> [Vec<f64>; 3] {
    let dl = [
        two_diff_exp(lv1.x, lv0.x),
        two_diff_exp(lv1.y, lv0.y),
        two_diff_exp(lv1.z, lv0.z),
    ];
    std::array::from_fn(|axis| {
        let mut acc = Vec::with_capacity(12);
        let mut tmp = Vec::with_capacity(12);
        for col_i in 0..3 {
            let c = cols[col_i][axis];
            if c == 0.0 {
                continue;
            }
            for &d_part in &dl[col_i] {
                grow_prod_term(&mut acc, &mut tmp, d_part, c);
            }
        }
        compress_expansion(&mut acc);
        acc
    })
}

fn grow_expansion(e: &[f64], b: f64, out: &mut Vec<f64>) {
    out.clear();
    let mut q = b;
    for &ei in e {
        let (q_new, h) = two_sum(q, ei);
        q = q_new;
        if h != 0.0 {
            out.push(h);
        }
    }
    if q != 0.0 || out.is_empty() {
        out.push(q);
    }
}

fn expansion_sum(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut acc = a.to_vec();
    let mut tmp = Vec::with_capacity(acc.len() + b.len());
    for &bi in b {
        if bi != 0.0 {
            grow_expansion(&acc, bi, &mut tmp);
            std::mem::swap(&mut acc, &mut tmp);
        }
    }
    acc
}

fn expansion_sub(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut acc = a.to_vec();
    let mut tmp = Vec::with_capacity(acc.len() + b.len());
    for &bi in b {
        if bi != 0.0 {
            grow_expansion(&acc, -bi, &mut tmp);
            std::mem::swap(&mut acc, &mut tmp);
        }
    }
    acc
}

fn expansion_mul(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut acc = Vec::new();
    let mut tmp = Vec::new();
    for &ai in a {
        if ai == 0.0 {
            continue;
        }
        for &bi in b {
            if bi == 0.0 {
                continue;
            }
            let (hi, lo) = two_prod(ai, bi);
            if lo != 0.0 {
                grow_expansion(&acc, lo, &mut tmp);
                std::mem::swap(&mut acc, &mut tmp);
            }
            if hi != 0.0 {
                grow_expansion(&acc, hi, &mut tmp);
                std::mem::swap(&mut acc, &mut tmp);
            }
        }
    }
    acc
}

fn expansion_sign(e: &[f64]) -> i8 {
    for &v in e.iter().rev() {
        if !v.is_finite() {
            return 0;
        }
        if v > 0.0 {
            return 1;
        }
        if v < 0.0 {
            return -1;
        }
    }
    0
}

fn expansion_approx(e: &[f64]) -> f64 {
    e.iter().copied().sum()
}

/// Error-free Shewchuk segment-triangle intersection kernel returning exact
/// `(t, b1, b2, oriented_normal)` for grazing, near-degenerate, or boundary-touching segments
/// without division-by-`det` cancellation. `oriented_normal` is computed from the exact normal
/// expansion `(nx, ny, nz)` and oriented toward the incoming ray origin via the exact crossing
/// sign `s_det = sign(-d · n_exact)`.
#[allow(clippy::too_many_arguments)]
fn exact_segment_triangle_hit(
    e1: [&[f64]; 3],
    e2: [&[f64]; 3],
    r0: [&[f64]; 3],
    d: [&[f64]; 3],
    end_rel: Option<[&[f64]; 3]>,
    max_t: f64,
) -> Option<(f64, f64, f64, DVec3)> {
    let nx = expansion_sub(&expansion_mul(e1[1], e2[2]), &expansion_mul(e1[2], e2[1]));
    let ny = expansion_sub(&expansion_mul(e1[2], e2[0]), &expansion_mul(e1[0], e2[2]));
    let nz = expansion_sub(&expansion_mul(e1[0], e2[1]), &expansion_mul(e1[1], e2[0]));

    let sa_exp = expansion_sum(
        &expansion_sum(&expansion_mul(r0[0], &nx), &expansion_mul(r0[1], &ny)),
        &expansion_mul(r0[2], &nz),
    );
    let (sb_exp, det_exp) = if let Some(b) = end_rel {
        let sb = expansion_sum(
            &expansion_sum(&expansion_mul(b[0], &nx), &expansion_mul(b[1], &ny)),
            &expansion_mul(b[2], &nz),
        );
        let det = expansion_sub(&sa_exp, &sb);
        (sb, det)
    } else {
        let sd = expansion_sum(
            &expansion_sum(&expansion_mul(d[0], &nx), &expansion_mul(d[1], &ny)),
            &expansion_mul(d[2], &nz),
        );
        let sb = expansion_sum(&sa_exp, &sd);
        let det: Vec<f64> = sd.into_iter().map(|x| -x).collect();
        (sb, det)
    };

    let sa = expansion_sign(&sa_exp);
    let sb = expansion_sign(&sb_exp);
    let s_det = expansion_sign(&det_exp);
    if s_det == 0 || sa * sb > 0 || (sa == 0 && sb == 0) {
        return None;
    }

    let t = if sa == 0 {
        0.0
    } else if sb == 0 {
        1.0
    } else {
        let sa_f = expansion_approx(&sa_exp);
        let sb_f = expansion_approx(&sb_exp);
        let denom = sa_f - sb_f;
        if denom.is_finite() && denom != 0.0 {
            (sa_f / denom).clamp(0.0, 1.0)
        } else {
            return None;
        }
    };
    if t < 0.0 || t > max_t {
        return None;
    }

    // Exact Plücker/Cramer barycentric numerators (zero division error):
    //   u1 = r0 · (d × e2) = b1 * det
    //   u2 = d  · (r0 × e1) = b2 * det
    //   u0 = det - u1 - u2 = (1 - b1 - b2) * det
    let px = expansion_sub(&expansion_mul(d[1], e2[2]), &expansion_mul(d[2], e2[1]));
    let py = expansion_sub(&expansion_mul(d[2], e2[0]), &expansion_mul(d[0], e2[2]));
    let pz = expansion_sub(&expansion_mul(d[0], e2[1]), &expansion_mul(d[1], e2[0]));
    let u1_exp = expansion_sum(
        &expansion_sum(&expansion_mul(r0[0], &px), &expansion_mul(r0[1], &py)),
        &expansion_mul(r0[2], &pz),
    );
    let s1 = expansion_sign(&u1_exp);
    if s1 * s_det < 0 {
        return None;
    }

    let qx = expansion_sub(&expansion_mul(r0[1], e1[2]), &expansion_mul(r0[2], e1[1]));
    let qy = expansion_sub(&expansion_mul(r0[2], e1[0]), &expansion_mul(r0[0], e1[2]));
    let qz = expansion_sub(&expansion_mul(r0[0], e1[1]), &expansion_mul(r0[1], e1[0]));
    let u2_exp = expansion_sum(
        &expansion_sum(&expansion_mul(d[0], &qx), &expansion_mul(d[1], &qy)),
        &expansion_mul(d[2], &qz),
    );
    let s2 = expansion_sign(&u2_exp);
    if s2 * s_det < 0 {
        return None;
    }

    let u0_exp = expansion_sub(&expansion_sub(&det_exp, &u1_exp), &u2_exp);
    let s0 = expansion_sign(&u0_exp);
    if s0 * s_det < 0 {
        return None;
    }

    let det_f = expansion_approx(&det_exp);
    let b1 = if det_f.is_finite() && det_f != 0.0 {
        (expansion_approx(&u1_exp) / det_f).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let b2 = if det_f.is_finite() && det_f != 0.0 {
        (expansion_approx(&u2_exp) / det_f).clamp(0.0, 1.0 - b1)
    } else {
        0.0
    };
    let n_exact = DVec3::new(
        expansion_approx(&nx),
        expansion_approx(&ny),
        expansion_approx(&nz),
    );
    let max_c = n_exact.abs().max_element();
    let n_unit = if max_c > 0.0 && max_c.is_finite() {
        (n_exact / max_c).normalize_or_zero()
    } else {
        DVec3::ZERO
    };
    let oriented_normal = if s_det < 0 { -n_unit } else { n_unit };
    Some((t, b1, b2, oriented_normal))
}

fn orient2d_sign_exact(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> i8 {
    let acx = two_diff_exp(ax, cx);
    let bcy = two_diff_exp(by, cy);
    let acy = two_diff_exp(ay, cy);
    let bcx = two_diff_exp(bx, cx);
    let lhs = expansion_mul(&acx, &bcy);
    let rhs = expansion_mul(&acy, &bcx);
    expansion_sign(&expansion_sub(&lhs, &rhs))
}

/// Exact Shewchuk error-free `f64` expansions `(sa_exp, sb_exp)` for a segment against triangle
/// `(v0, v1, v2)`. For endpoint-defined casts (`end_d = Some(end)`), evaluates `(end - v0) · n`
/// directly; for direction-defined casts (`end_d = None`), evaluates exact unrounded
/// `sa_exp + (dir · n)` so `origin + dir` rounding never shifts the terminal plane sign.
fn orient3d_segment_expansions(
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    origin: DVec3,
    dir: DVec3,
    end_d: Option<DVec3>,
) -> (Vec<f64>, Vec<f64>) {
    let x0 = f64::from(v0.x);
    let y0 = f64::from(v0.y);
    let z0 = f64::from(v0.z);
    let e1x = two_diff_exp(f64::from(v1.x), x0);
    let e1y = two_diff_exp(f64::from(v1.y), y0);
    let e1z = two_diff_exp(f64::from(v1.z), z0);
    let e2x = two_diff_exp(f64::from(v2.x), x0);
    let e2y = two_diff_exp(f64::from(v2.y), y0);
    let e2z = two_diff_exp(f64::from(v2.z), z0);

    let nx = expansion_sub(&expansion_mul(&e1y, &e2z), &expansion_mul(&e1z, &e2y));
    let ny = expansion_sub(&expansion_mul(&e1z, &e2x), &expansion_mul(&e1x, &e2z));
    let nz = expansion_sub(&expansion_mul(&e1x, &e2y), &expansion_mul(&e1y, &e2x));

    let ax = two_diff_exp(origin.x, x0);
    let ay = two_diff_exp(origin.y, y0);
    let az = two_diff_exp(origin.z, z0);
    let sa_exp = expansion_sum(
        &expansion_sum(&expansion_mul(&ax, &nx), &expansion_mul(&ay, &ny)),
        &expansion_mul(&az, &nz),
    );
    let sb_exp = if let Some(end) = end_d {
        let bx = two_diff_exp(end.x, x0);
        let by = two_diff_exp(end.y, y0);
        let bz = two_diff_exp(end.z, z0);
        expansion_sum(
            &expansion_sum(&expansion_mul(&bx, &nx), &expansion_mul(&by, &ny)),
            &expansion_mul(&bz, &nz),
        )
    } else {
        let sd_exp = expansion_sum(
            &expansion_sum(
                &expansion_mul(&[dir.x], &nx),
                &expansion_mul(&[dir.y], &ny),
            ),
            &expansion_mul(&[dir.z], &nz),
        );
        expansion_sum(&sa_exp, &sd_exp)
    };
    (sa_exp, sb_exp)
}

/// Exact sign of `(p - v0) · ((v1 - v0) × (v2 - v0))` using Shewchuk error-free `f64`
/// expansions (zero rounding error across all finite `f32` coordinates).
fn orient3d_sign_exact(v0: Vec3, v1: Vec3, v2: Vec3, px: f64, py: f64, pz: f64) -> i8 {
    let x0 = f64::from(v0.x);
    let y0 = f64::from(v0.y);
    let z0 = f64::from(v0.z);
    let e1x = two_diff_exp(f64::from(v1.x), x0);
    let e1y = two_diff_exp(f64::from(v1.y), y0);
    let e1z = two_diff_exp(f64::from(v1.z), z0);
    let e2x = two_diff_exp(f64::from(v2.x), x0);
    let e2y = two_diff_exp(f64::from(v2.y), y0);
    let e2z = two_diff_exp(f64::from(v2.z), z0);
    let dx = two_diff_exp(px, x0);
    let dy = two_diff_exp(py, y0);
    let dz = two_diff_exp(pz, z0);

    let nx = expansion_sub(&expansion_mul(&e1y, &e2z), &expansion_mul(&e1z, &e2y));
    let ny = expansion_sub(&expansion_mul(&e1z, &e2x), &expansion_mul(&e1x, &e2z));
    let nz = expansion_sub(&expansion_mul(&e1x, &e2y), &expansion_mul(&e1y, &e2x));

    let t0 = expansion_mul(&dx, &nx);
    let t1 = expansion_mul(&dy, &ny);
    let t2 = expansion_mul(&dz, &nz);
    expansion_sign(&expansion_sum(&expansion_sum(&t0, &t1), &t2))
}

#[inline]
fn triangle_hits_open_vertical_interval(
    x: f64,
    y: f64,
    z_lo: f64,
    z_hi: f64,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
) -> bool {
    if !(v0.is_finite() && v1.is_finite() && v2.is_finite()) {
        return false;
    }
    let (x0, y0) = (f64::from(v0.x), f64::from(v0.y));
    let (x1, y1) = (f64::from(v1.x), f64::from(v1.y));
    let (x2, y2) = (f64::from(v2.x), f64::from(v2.y));

    // Exact 2D XY triangle containment (vertical/degenerate triangles have det_sign == 0).
    let det_sign = orient2d_sign_exact(x0, y0, x1, y1, x2, y2);
    if det_sign == 0 {
        return false;
    }
    let s0 = orient2d_sign_exact(x0, y0, x1, y1, x, y);
    if s0 * det_sign < 0 {
        return false;
    }
    let s1 = orient2d_sign_exact(x1, y1, x2, y2, x, y);
    if s1 * det_sign < 0 {
        return false;
    }
    let s2 = orient2d_sign_exact(x2, y2, x0, y0, x, y);
    if s2 * det_sign < 0 {
        return false;
    }

    // Exact open-interval crossing: `(x, y, z_lo)` and `(x, y, z_hi)` must lie strictly on
    // opposite sides of the triangle plane (coplanar or sloped planes touching an endpoint
    // evaluate to exact zero and are NOT treated as interior occluders).
    let lo_sign = orient3d_sign_exact(v0, v1, v2, x, y, z_lo);
    if lo_sign == 0 {
        return false;
    }
    let hi_sign = orient3d_sign_exact(v0, v1, v2, x, y, z_hi);
    lo_sign * hi_sign < 0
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

    fn raycast_btb_f64(
        &self,
        btb: &BtbCollisionBvh,
        start_d: DVec3,
        dir_d: DVec3,
        end_d: Option<DVec3>,
    ) -> Option<(SurfaceHit, DVec3, f64)> {
        if btb.nodes.is_empty() || dir_d.length_squared() <= 1e-18 {
            return None;
        }
        let inv_dir_d = DVec3::new(
            if dir_d.x.abs() > 1e-300 {
                1.0 / dir_d.x
            } else {
                f64::INFINITY
            },
            if dir_d.y.abs() > 1e-300 {
                1.0 / dir_d.y
            } else {
                f64::INFINITY
            },
            if dir_d.z.abs() > 1e-300 {
                1.0 / dir_d.z
            } else {
                f64::INFINITY
            },
        );

        let mut best_t = 1.0_f64;
        let mut best_normal = DVec3::Z;
        let mut best_surf = 0u8;
        let mut found = false;

        let mut stack = NodeStack::new();
        stack.push(0);

        while let Some(node_idx) = stack.pop() {
            let Some(node) = btb.nodes.get(node_idx) else {
                continue;
            };
            if !ray_intersects_aabb_f64(start_d, inv_dir_d, best_t, &node.aabb) {
                continue;
            }
            match node.kind {
                BtbNodeKind::Internal { left, right } => {
                    stack.push(left);
                    stack.push(right);
                }
                BtbNodeKind::Leaf { start: s, count } => {
                    let end = s.saturating_add(count).min(btb.tris.len());
                    if s >= end {
                        continue;
                    }
                    for tri in &btb.tris[s..end] {
                        if let Some((t, _, _, n)) = intersect_segment_triangle_f64(
                            start_d, dir_d, end_d, tri.v0, tri.v1, tri.v2, best_t,
                        ) {
                            best_t = t.clamp(0.0, 1.0);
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
        let pos = (start_d + dir_d * best_t).as_vec3();
        let normal_d = best_normal.normalize_or(DVec3::Z);
        let normal = normal_d.as_vec3();
        let material = self.surfaces.material(best_surf);
        let bump_layers = [(material.bump_frequency, material.bump_amplitude), (0.0, 0.0)];
        Some((
            SurfaceHit {
                position: pos,
                normal,
                t: best_t as f32,
                surface_id_0: best_surf,
                surface_id_1: best_surf,
                layer_blend: 0.0,
                primary_surface_id: best_surf,
                material,
                bump_layers,
                shading_depth: 0.0,
                flags: (false, false),
            },
            normal_d,
            best_t,
        ))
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

/// Opposite-corner pure-axis-edge triangulation of a hexahedron whose 8 corners are ordered
/// `[000, 100, 010, 110, 001, 101, 011, 111]`. Every triangle's two edges `(b - a, d - a)` lie
/// strictly along distinct single local axes (never summed diagonals), preserving outward winding
/// and preventing diagonal-sum rounding from collapsing affine faces or tilting oriented faces.
const BOX_FACES: [[usize; 3]; 12] = [
    [0, 2, 1], [3, 1, 2], // -Z (axis/oriented) / -Y (BTB)
    [4, 5, 6], [7, 6, 5], // +Z / +Y
    [0, 1, 4], [5, 4, 1], // -Y / -Z
    [2, 6, 3], [7, 3, 6], // +Y / +Z
    [0, 4, 2], [6, 2, 4], // -X
    [1, 3, 5], [7, 5, 3], // +X
];

fn push_axis_box_triangles_d(
    bmin: DVec3,
    bmax: DVec3,
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
    out: &mut Vec<PropColTri>,
) {
    let corners = [
        DVec3::new(bmin.x, bmin.y, bmin.z),
        DVec3::new(bmax.x, bmin.y, bmin.z),
        DVec3::new(bmin.x, bmax.y, bmin.z),
        DVec3::new(bmax.x, bmax.y, bmin.z),
        DVec3::new(bmin.x, bmin.y, bmax.z),
        DVec3::new(bmax.x, bmin.y, bmax.z),
        DVec3::new(bmin.x, bmax.y, bmax.z),
        DVec3::new(bmax.x, bmax.y, bmax.z),
    ];
    let cols = [DVec3::X, DVec3::Y, DVec3::Z];
    for [a, b, d] in BOX_FACES {
        let le1 = corners[b] - corners[a];
        let le2 = corners[d] - corners[a];
        if le1.cross(le2) == DVec3::ZERO {
            continue;
        }
        let v0_exp = [vec![corners[a].x], vec![corners[a].y], vec![corners[a].z]];
        let e1_exp = exact_mat3_diff_exp(corners[b], corners[a], cols);
        let e2_exp = exact_mat3_diff_exp(corners[d], corners[a], cols);
        if let Some(tri) = PropColTri::from_exact_expansions(
            v0_exp, e1_exp, e2_exp, surface_id, kind, prop_id,
        ) {
            out.push(tri);
        }
    }
}

fn push_oriented_box_triangles_d(
    center: DVec3,
    rot: DMat3,
    half: DVec3,
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
    out: &mut Vec<PropColTri>,
) {
    let local = [
        DVec3::new(-half.x, -half.y, -half.z),
        DVec3::new(half.x, -half.y, -half.z),
        DVec3::new(-half.x, half.y, -half.z),
        DVec3::new(half.x, half.y, -half.z),
        DVec3::new(-half.x, -half.y, half.z),
        DVec3::new(half.x, -half.y, half.z),
        DVec3::new(-half.x, half.y, half.z),
        DVec3::new(half.x, half.y, half.z),
    ];
    let cols = [rot.x_axis, rot.y_axis, rot.z_axis];
    for [a, b, d] in BOX_FACES {
        let le1 = local[b] - local[a];
        let le2 = local[d] - local[a];
        if le1.cross(le2) == DVec3::ZERO {
            continue;
        }
        let v0_exp = exact_affine_point_exp(center, local[a], cols);
        let e1_exp = exact_mat3_diff_exp(local[b], local[a], cols);
        let e2_exp = exact_mat3_diff_exp(local[d], local[a], cols);
        if let Some(tri) = PropColTri::from_exact_expansions(
            v0_exp, e1_exp, e2_exp, surface_id, kind, prop_id,
        ) {
            out.push(tri);
        }
    }
}

/// Returns `true` iff `a × b == 0` in exact Shewchuk arithmetic (or either vector is non-finite).
fn dvec3_cross_is_exact_zero(a: DVec3, b: DVec3) -> bool {
    if !a.is_finite() || !b.is_finite() || a == DVec3::ZERO || b == DVec3::ZERO {
        return true;
    }
    let a_sq = a.length_squared();
    let b_sq = b.length_squared();
    let n = a.cross(b);
    if n.is_finite()
        && a_sq.is_finite()
        && b_sq.is_finite()
        && a_sq > 0.0
        && b_sq > 0.0
        && n.length_squared() > 1e-20 * a_sq * b_sq
    {
        return false;
    }
    let nx = expansion_sub(&expansion_mul(&[a.y], &[b.z]), &expansion_mul(&[a.z], &[b.y]));
    let ny = expansion_sub(&expansion_mul(&[a.z], &[b.x]), &expansion_mul(&[a.x], &[b.z]));
    let nz = expansion_sub(&expansion_mul(&[a.x], &[b.y]), &expansion_mul(&[a.y], &[b.x]));
    expansion_sign(&nx) == 0 && expansion_sign(&ny) == 0 && expansion_sign(&nz) == 0
}

#[allow(clippy::too_many_arguments)]
fn push_box_triangles_affine(
    origin_phys: DVec3,
    local_corners: &[DVec3; 8],
    cols_phys: [DVec3; 3],
    surface_id: u8,
    kind: CollisionObjectKind,
    prop_id: u32,
    out: &mut Vec<PropColTri>,
) {
    for [a, b, d] in BOX_FACES {
        let le1 = local_corners[b] - local_corners[a];
        let le2 = local_corners[d] - local_corners[a];
        let local_n = le1.cross(le2);
        if local_n == DVec3::ZERO {
            continue;
        }
        // Each triangle in `BOX_FACES` spans one local coordinate plane using two pure single-axis
        // edges along distinct axes `(ax0, ax1)`. Skip any face whose two spanning transform
        // columns are linearly dependent in exact arithmetic, and build exact matching expansions
        // for anchor and edges so `v0 + e1 == v1` and `v0 + e2 == v2` identically.
        let (ax0, ax1) = if local_n.x != 0.0 {
            (1, 2)
        } else if local_n.y != 0.0 {
            (0, 2)
        } else {
            (0, 1)
        };
        if dvec3_cross_is_exact_zero(cols_phys[ax0], cols_phys[ax1]) {
            continue;
        }
        let v0_exp = exact_affine_point_exp(origin_phys, local_corners[a], cols_phys);
        let e1_exp = exact_mat3_diff_exp(local_corners[b], local_corners[a], cols_phys);
        let e2_exp = exact_mat3_diff_exp(local_corners[d], local_corners[a], cols_phys);
        if let Some(tri) = PropColTri::from_exact_expansions(
            v0_exp, e1_exp, e2_exp, surface_id, kind, prop_id,
        ) {
            out.push(tri);
        }
    }
}

/// Returns `true` iff the source `.trk` triangle `(v0, v1, v2)` scaled by `scale_d` has exact
/// zero area before rotation (either collinear source vertices or a zero scale axis collapsing the
/// triangle plane). Rejecting exact zero-area faces before `rot_d` prevents floating-point
/// rotation rounding of collinear edges from inventing a spurious nonzero-area face while
/// preserving genuine thin slivers.
fn trk_scaled_triangle_has_exact_zero_area(
    v0: [f32; 3],
    v1: [f32; 3],
    v2: [f32; 3],
    scale_d: DVec3,
) -> bool {
    let a = Vec3::from(v0).as_dvec3();
    let b = Vec3::from(v1).as_dvec3();
    let c = Vec3::from(v2).as_dvec3();
    let se1 = (b - a) * scale_d;
    let se2 = (c - a) * scale_d;
    if !se1.is_finite() || !se2.is_finite() || se1 == DVec3::ZERO || se2 == DVec3::ZERO {
        return true;
    }
    let se1_sq = se1.length_squared();
    let se2_sq = se2.length_squared();
    let n = se1.cross(se2);
    if n.is_finite()
        && se1_sq.is_finite()
        && se2_sq.is_finite()
        && se1_sq > 0.0
        && se2_sq > 0.0
        && n.length_squared() > 1e-20 * se1_sq * se2_sq
    {
        return false;
    }
    let e1x = two_diff_exp(b.x, a.x);
    let e1y = two_diff_exp(b.y, a.y);
    let e1z = two_diff_exp(b.z, a.z);
    let e2x = two_diff_exp(c.x, a.x);
    let e2y = two_diff_exp(c.y, a.y);
    let e2z = two_diff_exp(c.z, a.z);
    let nx = expansion_sub(&expansion_mul(&e1y, &e2z), &expansion_mul(&e1z, &e2y));
    let ny = expansion_sub(&expansion_mul(&e1z, &e2x), &expansion_mul(&e1x, &e2z));
    let nz = expansion_sub(&expansion_mul(&e1x, &e2y), &expansion_mul(&e1y, &e2x));
    let nx_zero = scale_d.y == 0.0 || scale_d.z == 0.0 || expansion_sign(&nx) == 0;
    let ny_zero = scale_d.z == 0.0 || scale_d.x == 0.0 || expansion_sign(&ny) == 0;
    let nz_zero = scale_d.x == 0.0 || scale_d.y == 0.0 || expansion_sign(&nz) == 0;
    nx_zero && ny_zero && nz_zero
}

/// Exact `Physics/physics.lsp` dynamic prop parameters for retail `.trk` `object_kind` and
/// `RBR!0x005267d0` (`"CONE"` / `"BANNER_STAND"`) substring overrides.
///
/// Provenance: rbr_sse_non4gb:0x0046e7a4, rbr_sse_non4gb:0x0046ea6c, rbr_sse_non4gb:0x005267d0
#[derive(Debug, Clone, Copy)]
struct TrkBreakableParams {
    mass_kg: f32,
    very_soft: bool,
    inv_inertia_diag: Vec3,
    sleep_delay_s: f32,
    linear_sleep_vel: f32,
    angular_sleep_vel: f32,
    effective_kind: u32,
}

fn trk_breakable_params(object_kind: u32, mesh_name: &str) -> Option<TrkBreakableParams> {
    // Retail `RBR!0x005267d0` (`OnStuffAddSingle`): explicit case-sensitive `strstr` overrides
    // BEFORE dispatching the `.trk` `def_id` factory (fixes `4` shipped `object_kind == 0`
    // `BANNER_STAND_TEST_COL.KSH` instances).
    if mesh_name.contains("CONE") {
        return Some(TrkBreakableParams {
            mass_kg: 5.0,
            very_soft: true,
            inv_inertia_diag: Vec3::new(1.0, 1.0, 1.5),
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            effective_kind: 1,
        });
    }
    if mesh_name.contains("BANNER_STAND") {
        return Some(TrkBreakableParams {
            mass_kg: 100.0,
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.01),
            sleep_delay_s: 1.0,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 6.0,
            effective_kind: 6,
        });
    }
    // Retail `RBR!0x0046e7a4..0x0046e809` jump table (`0x0046ea6c`): ONLY `object_kind` in
    // `{1, 2, 3, 6, 7, 8, 9, 10}` map to breakable `Physics/physics.lsp` defs. Kinds `0`, `4`,
    // `5`, and `>= 11` (critically `object_kind == 15` `HO_BUSH01.KSH`, 24,341 Hokkaido instances)
    // fall through to `def_id = 1` (`GENERIC` static / bendable).
    match object_kind {
        1 => Some(TrkBreakableParams {
            mass_kg: 5.0, // TRAFFIC_CONE (InvMass 0.2)
            very_soft: true,
            inv_inertia_diag: Vec3::new(1.0, 1.0, 1.5),
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            effective_kind: 1,
        }),
        2 => Some(TrkBreakableParams {
            mass_kg: 3003.0, // PIG (InvMass 0.000333)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.00125),
            sleep_delay_s: 1.0,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 9.0,
            effective_kind: 2,
        }),
        3 => Some(TrkBreakableParams {
            mass_kg: 10.0, // STREET_SIGN (InvMass 0.1)
            very_soft: true,
            inv_inertia_diag: Vec3::splat(0.5),
            sleep_delay_s: 0.75,
            linear_sleep_vel: 0.5,
            angular_sleep_vel: 1.0,
            effective_kind: 3,
        }),
        6 => Some(TrkBreakableParams {
            mass_kg: 100.0, // BANNER_FENCE (InvMass 0.01)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.01),
            sleep_delay_s: 1.0,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 6.0,
            effective_kind: 6,
        }),
        7 => Some(TrkBreakableParams {
            mass_kg: 33.33, // LOG (InvMass 0.03)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.075),
            sleep_delay_s: 0.5,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 6.0,
            effective_kind: 7,
        }),
        8 => Some(TrkBreakableParams {
            mass_kg: 1000.0, // LOG_POLE (InvMass 0.001)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.01),
            sleep_delay_s: 1.0,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 6.0,
            effective_kind: 8,
        }),
        9 => Some(TrkBreakableParams {
            mass_kg: 333.33, // WOODEN_FENCE_BAR (InvMass 0.003)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.003),
            sleep_delay_s: 0.5,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 6.0,
            effective_kind: 9,
        }),
        10 => Some(TrkBreakableParams {
            mass_kg: 2000.0, // WOODEN_FENCE_POLE (InvMass 0.0005)
            very_soft: false,
            inv_inertia_diag: Vec3::splat(0.002),
            sleep_delay_s: 1.0,
            linear_sleep_vel: 2.0,
            angular_sleep_vel: 3.0,
            effective_kind: 10,
        }),
        _ => None,
    }
}

/// Maps `.trk` chunk `(3, 0x16)` `object_kind`, mesh name, and `surface_flag` to
/// [`CollisionObjectKind`] using `RBR!0x0046e7a4`/`0x0046ea6c`, `0x005267d0`, and `Physics/physics.lsp`.
///
/// Provenance: rbr_sse_non4gb:0x0046e7a4, rbr_sse_non4gb:0x005267d0
fn classify_trk_object(
    object_kind: u32,
    mesh_name: &str,
    surface_flag: u8,
    prop_id: u32,
    surfaces: &SurfaceDatabase,
) -> (CollisionObjectKind, Option<TrkBreakableParams>) {
    if let Some(params) = trk_breakable_params(object_kind, mesh_name) {
        return (
            CollisionObjectKind::BreakableProp {
                prop_id,
                mass_kg: params.mass_kg,
                very_soft: params.very_soft,
            },
            Some(params),
        );
    }
    if surface_flag == SURFACE_FLAG_SPECTATOR {
        return (CollisionObjectKind::SpectatorZone { prop_id }, None);
    }
    let mat = surfaces.material(surface_flag);
    if (mat.flags & SURFACE_FLAG_BENDABLE) != 0 {
        return (CollisionObjectKind::BendableProp, None);
    }
    (CollisionObjectKind::RigidProp, None)
}

fn append_trk_props(
    trk: &TrkFile,
    surfaces: &SurfaceDatabase,
    out: &mut Vec<PropColTri>,
    damping_volumes: &mut Vec<DampingVolume>,
    breakable_props: &mut HashMap<u32, BreakablePropSpec>,
    next_prop_id: &mut u32,
    instance_count: &mut usize,
) {
    for mesh in &trk.shape_meshes {
        if mesh.instances.is_empty() {
            continue;
        }
        let has_mesh = !mesh.vertices.is_empty() && !mesh.triangles.is_empty();
        // Bounds-only `.trk` shapes (`SNOWWALLSC.KSH`, `SPECTATORCOLLISION.KSH`) have 0 mesh
        // triangles and carry an OBB or Sphere for `CDampingCollision` (`RBR!0x004f3950`).
        let is_damping_bounds = !has_mesh && !matches!(mesh.bounds, ShapeBounds::None);
        if !has_mesh && !is_damping_bounds {
            continue;
        }

        // Precompute local mesh AABB once per shape class for breakable prop dynamic handoff
        // (including `object_kind == 0` meshes promoted by `0x005267d0` `"CONE"`/`"BANNER_STAND"`).
        let is_breakable_mesh = trk_breakable_params(mesh.object_kind, &mesh.name).is_some();
        let local_mesh_aabb = if has_mesh && is_breakable_mesh {
            let mut bmin = Vec3::splat(f32::INFINITY);
            let mut bmax = Vec3::splat(f32::NEG_INFINITY);
            for &v in &mesh.vertices {
                let p = Vec3::from(v);
                if p.is_finite() {
                    bmin = bmin.min(p);
                    bmax = bmax.max(p);
                }
            }
            if bmin.is_finite() && bmax.is_finite() {
                Some(((bmin + bmax) * 0.5, ((bmax - bmin) * 0.5).max(Vec3::splat(0.05))))
            } else {
                None
            }
        } else {
            None
        };

        for inst in &mesh.instances {
            let prop_id = *next_prop_id;
            *next_prop_id = next_prop_id.saturating_add(1);
            *instance_count += 1;

            let pos = Vec3::from(inst.position);
            let scale = Vec3::from(inst.scale);
            let q_raw = Quat::from_array(inst.rotation_quat);
            let rot = normalize_quat_or_identity(q_raw);
            let rot_cols = quat_basis_cols_d(inst.rotation_quat);

            if is_damping_bounds {
                let is_spectator = mesh.surface_flag == SURFACE_FLAG_SPECTATOR;
                match mesh.bounds {
                    ShapeBounds::Aabb {
                        min: center,
                        max: half_extents,
                    } => {
                        let world_center = pos + rot * (Vec3::from(center) * scale);
                        let axes = [rot * Vec3::X, rot * Vec3::Y, rot * Vec3::Z];
                        let he = (Vec3::from(half_extents).abs() * scale.abs()).max(Vec3::splat(1e-3));
                        let aabb = obb_world_aabb(world_center, axes, he);
                        damping_volumes.push(DampingVolume {
                            shape: DampingVolumeShape::Obb {
                                center: world_center,
                                axes,
                                half_extents: he,
                            },
                            aabb,
                            surface_flag: mesh.surface_flag,
                            is_spectator,
                        });
                    }
                    ShapeBounds::Sphere { center, radius } => {
                        let world_center = pos + rot * (Vec3::from(center) * scale);
                        let r = (radius.abs() * scale.abs().max_element()).max(1e-3);
                        damping_volumes.push(DampingVolume {
                            shape: DampingVolumeShape::Sphere {
                                center: world_center,
                                radius: r,
                            },
                            aabb: Aabb {
                                min: (world_center - Vec3::splat(r)).to_array(),
                                max: (world_center + Vec3::splat(r)).to_array(),
                            },
                            surface_flag: mesh.surface_flag,
                            is_spectator,
                        });
                    }
                    ShapeBounds::None => {}
                }
                continue;
            }

            let (kind, brk_params) = classify_trk_object(
                mesh.object_kind,
                &mesh.name,
                mesh.surface_flag,
                prop_id,
                surfaces,
            );
            if let CollisionObjectKind::BreakableProp {
                prop_id: pid,
                mass_kg,
                very_soft,
            } = kind
                && let Some((local_center, local_half)) = local_mesh_aabb
                && let Some(params) = brk_params
            {
                let center_phys = pos + rot * (local_center * scale);
                let half_extents = (local_half * scale.abs()).max(Vec3::splat(0.05));
                let is_fence = matches!(params.effective_kind, 3 | 6 | 8 | 9 | 10)
                    || (half_extents.x.min(half_extents.y) < 0.16);
                let color_rgb = match params.effective_kind {
                    1 => [0.92, 0.36, 0.12],
                    3 => [0.85, 0.78, 0.22],
                    6 => [0.88, 0.88, 0.90],
                    _ if very_soft => [0.86, 0.42, 0.16],
                    _ => [0.58, 0.42, 0.25],
                };
                breakable_props.insert(
                    pid,
                    BreakablePropSpec {
                        center_phys,
                        rot_phys: rot,
                        half_extents,
                        mass_kg,
                        color_rgb,
                        is_fence,
                        lbs_object_id: (inst.object_id != 0).then_some(inst.object_id),
                        inv_inertia_diag: params.inv_inertia_diag,
                        sleep_delay_s: params.sleep_delay_s,
                        linear_sleep_vel: params.linear_sleep_vel,
                        angular_sleep_vel: params.angular_sleep_vel,
                    },
                );
            }
            let pos_d = pos.as_dvec3();
            let scale_d = scale.as_dvec3();
            for tri in &mesh.triangles {
                let (Some(&v0), Some(&v1), Some(&v2)) = (
                    mesh.vertices.get(tri.indices[0] as usize),
                    mesh.vertices.get(tri.indices[1] as usize),
                    mesh.vertices.get(tri.indices[2] as usize),
                ) else {
                    continue;
                };
                if trk_scaled_triangle_has_exact_zero_area(v0, v1, v2, scale_d) {
                    continue;
                }
                let lv0 = Vec3::from(v0).as_dvec3() * scale_d;
                let lv1 = Vec3::from(v1).as_dvec3() * scale_d;
                let lv2 = Vec3::from(v2).as_dvec3() * scale_d;
                let w0_exp = exact_affine_point_exp(pos_d, lv0, rot_cols);
                let e1_exp = exact_mat3_diff_exp(lv1, lv0, rot_cols);
                let e2_exp = exact_mat3_diff_exp(lv2, lv0, rot_cols);
                let surf = if mesh.surface_flag != 0 {
                    mesh.surface_flag
                } else if tri.material != 255 {
                    tri.material
                } else {
                    0
                };
                if let Some(prop_tri) = PropColTri::from_exact_expansions(
                    w0_exp,
                    e1_exp,
                    e2_exp,
                    surf,
                    kind,
                    match kind {
                        CollisionObjectKind::BreakableProp { .. }
                        | CollisionObjectKind::SpectatorZone { .. } => prop_id,
                        _ => 0,
                    },
                ) {
                    out.push(prop_tri);
                }
            }
        }
    }
}

/// Builds a right-handed unit quaternion (`det = +1`) preserving the `az_p` up direction and
/// `ax_p`/`ay_p` orientation from three possibly non-uniformly scaled RH Z-up basis vectors.
fn orthonormal_quat_from_axes(ax_p: Vec3, ay_p: Vec3, az_p: Vec3) -> Quat {
    let ez = az_p.normalize_or(Vec3::Z);
    let ax_orth = ax_p - ez * ax_p.dot(ez);
    let mut ex = if ax_orth.length_squared() > 1e-8 {
        ax_orth.normalize()
    } else {
        let fallback = if ez.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (fallback - ez * fallback.dot(ez)).normalize_or(Vec3::X)
    };
    let mut ey = ez.cross(ex);
    if ey.dot(ay_p) < 0.0 {
        ex = -ex;
        ey = -ey;
    }
    normalize_quat_or_identity(Quat::from_mat3(&Mat3::from_cols(ex, ey, ez)))
}

#[inline]
pub(crate) fn normalize_quat_or_identity(q: Quat) -> Quat {
    let lsq = q.length_squared();
    if lsq.is_finite() && lsq > 1e-12 {
        q * lsq.sqrt().recip()
    } else {
        Quat::IDENTITY
    }
}

#[inline]
fn obb_world_aabb(center: Vec3, axes: [Vec3; 3], half_extents: Vec3) -> Aabb {
    let ext = axes[0].abs() * half_extents.x
        + axes[1].abs() * half_extents.y
        + axes[2].abs() * half_extents.z;
    Aabb {
        min: (center - ext).to_array(),
        max: (center + ext).to_array(),
    }
}

#[inline]
fn aabbs_overlap(a: &Aabb, b: &Aabb) -> bool {
    a.min[0] <= b.max[0]
        && a.max[0] >= b.min[0]
        && a.min[1] <= b.max[1]
        && a.max[1] >= b.min[1]
        && a.min[2] <= b.max[2]
        && a.max[2] >= b.min[2]
}

/// Exact 15-axis Separating Axis Theorem OBB-vs-OBB overlap (`RBR!0x004f3030`).
/// Returns `(contact_pos, push_normal, depth_01, volume_factor)` on overlap.
///
/// Provenance: rbr_sse_non4gb:0x004f3030
fn overlap_obb_obb(
    c_a: Vec3,
    u_a: [Vec3; 3],
    e_a: Vec3,
    c_b: Vec3,
    u_b: [Vec3; 3],
    e_b: Vec3,
) -> Option<(Vec3, Vec3, f32, f32)> {
    let t_world = c_b - c_a;
    let ea = [e_a.x, e_a.y, e_a.z];
    let eb = [e_b.x, e_b.y, e_b.z];
    let t_a = [t_world.dot(u_a[0]), t_world.dot(u_a[1]), t_world.dot(u_a[2])];

    let mut r = [[0.0f32; 3]; 3];
    let mut abs_r = [[0.0f32; 3]; 3];
    let mut parallel = false;
    for i in 0..3 {
        for j in 0..3 {
            let dot = u_a[i].dot(u_b[j]);
            r[i][j] = dot;
            let ad = dot.abs();
            if ad > 0.999_999 {
                parallel = true;
            }
            abs_r[i][j] = ad + 1e-6;
        }
    }

    let mut min_pen = f32::INFINITY;
    let mut best_axis = Vec3::ZERO;

    // 3 face axes of A (car)
    for i in 0..3 {
        let ra = ea[i];
        let rb = eb[0] * abs_r[i][0] + eb[1] * abs_r[i][1] + eb[2] * abs_r[i][2];
        let dist = t_a[i].abs();
        let pen = ra + rb - dist;
        if pen < 0.0 {
            return None;
        }
        if pen < min_pen {
            min_pen = pen;
            best_axis = if t_a[i] >= 0.0 { -u_a[i] } else { u_a[i] };
        }
    }

    // 3 face axes of B (volume)
    for j in 0..3 {
        let ra = ea[0] * abs_r[0][j] + ea[1] * abs_r[1][j] + ea[2] * abs_r[2][j];
        let rb = eb[j];
        let proj = t_world.dot(u_b[j]);
        let pen = ra + rb - proj.abs();
        if pen < 0.0 {
            return None;
        }
        if pen < min_pen {
            min_pen = pen;
            best_axis = if proj >= 0.0 { -u_b[j] } else { u_b[j] };
        }
    }

    // 9 edge-cross axes (`RBR!0x004f3030` skips when `parallel`)
    if !parallel {
        for i in 0..3 {
            let i1 = (i + 1) % 3;
            let i2 = (i + 2) % 3;
            for j in 0..3 {
                let j1 = (j + 1) % 3;
                let j2 = (j + 2) % 3;
                let ra = ea[i1] * abs_r[i2][j] + ea[i2] * abs_r[i1][j];
                let rb = eb[j1] * abs_r[i][j2] + eb[j2] * abs_r[i][j1];
                let proj = (t_a[i2] * r[i1][j] - t_a[i1] * r[i2][j]).abs();
                if proj > ra + rb {
                    return None;
                }
            }
        }
    }

    // Immersion depth & volume factor matching `RBR!0x004f3030` + `0x0052c220`.
    let dist = t_world.length();
    let max_reach = if dist > 1e-5 {
        let dir = t_world / dist;
        let reach_a = ea[0] * dir.dot(u_a[0]).abs()
            + ea[1] * dir.dot(u_a[1]).abs()
            + ea[2] * dir.dot(u_a[2]).abs();
        let reach_b = eb[0] * dir.dot(u_b[0]).abs()
            + eb[1] * dir.dot(u_b[1]).abs()
            + eb[2] * dir.dot(u_b[2]).abs();
        reach_a + reach_b
    } else {
        0.0
    };
    let depth_01 = if max_reach > 1e-5 {
        (1.0 - (dist / max_reach).min(1.0)).clamp(0.0, 1.0)
    } else {
        1.0
    };
    // Wholly centered inside volume (`dist < 1e-4`): zero lateral push bias, full fluid drag.
    let push_normal = if dist < 1e-4 {
        Vec3::ZERO
    } else {
        best_axis.normalize_or(Vec3::Z)
    };
    let volume_factor = (e_a.x * e_a.y * e_a.z * 4.0 * depth_01).min(2.0);
    let contact_pos = c_a - push_normal * (min_pen.min(e_a.min_element()) * 0.5);
    Some((contact_pos, push_normal, depth_01, volume_factor))
}

/// Exact OBB-vs-Sphere overlap matching retail `rbr_sse_non4gb:0x004f2ce0`:
/// - Expanded-box containment `|local_i| < e_i + r` (`0x4f2d67..0x4f2d9c`),
/// - Wholly-inside branch `|local_i| < e_i - r` on all 3 axes (`depth_01 = 1.0`, `contact = c_s`),
/// - Partial branch `depth_01 = max_i(1 - |local_i| / (e_i + r))` (`0x4f2e4f..0x4f2ec1`),
/// - Explicitly sets `volume_factor = 0.0` (`0x4f2f23..0x4f2f29`) so `0x0052c220` applies viscous
///   drag only with zero `5,000 N` restoring push,
/// - Normalizes `contact - c_s` when `|contact - c_s|^2 > 0.9`, else falls back to `Vec3::Z`
///   (`0x4f2faf..0x4f300d`).
///
/// Provenance: rbr_sse_non4gb:0x004f2ce0
fn overlap_obb_sphere(
    c_a: Vec3,
    u_a: [Vec3; 3],
    e_a: Vec3,
    c_s: Vec3,
    radius: f32,
) -> Option<(Vec3, Vec3, f32, f32)> {
    let rel = c_s - c_a;
    let local = Vec3::new(rel.dot(u_a[0]), rel.dot(u_a[1]), rel.dot(u_a[2]));
    let abs_x = local.x.abs();
    let abs_y = local.y.abs();
    let abs_z = local.z.abs();
    let rx = e_a.x + radius;
    let ry = e_a.y + radius;
    let rz = e_a.z + radius;
    if !(abs_x < rx && abs_y < ry && abs_z < rz) {
        return None;
    }

    let (contact_pos, depth_01) =
        if (e_a.x - abs_x) > radius && (e_a.y - abs_y) > radius && (e_a.z - abs_z) > radius {
            (c_s, 1.0f32)
        } else {
            let best_extent = if abs_x > abs_y {
                if abs_z > abs_x { e_a.z } else { e_a.x }
            } else if abs_z > abs_y {
                e_a.z
            } else {
                e_a.y
            };
            let dx = if rx > 1e-6 { 1.0 - abs_x / rx } else { 1.0 };
            let dy = if ry > 1e-6 { 1.0 - abs_y / ry } else { 1.0 };
            let dz = if rz > 1e-6 { 1.0 - abs_z / rz } else { 1.0 };
            let depth = dx.max(dy).max(dz).clamp(0.0, 1.0);
            let dir = rel.normalize_or_zero();
            (c_a + dir * best_extent, depth)
        };

    // Retail `0x4f2f23..0x4f2f29`: `volume_factor = 0.0` on sphere damping volumes.
    let volume_factor = 0.0f32;
    let diff = contact_pos - c_s;
    let dist_sq = diff.length_squared();
    let push_normal = if dist_sq > 0.9 {
        diff / dist_sq.sqrt()
    } else {
        Vec3::Z
    };
    Some((contact_pos, push_normal, depth_01, volume_factor))
}

fn prop_tri_aabb(t: &PropColTri) -> Aabb {
    let v1 = t.v0 + t.e1;
    let v2 = t.v0 + t.e2;
    let min_d = t.v0.min(v1).min(v2);
    let max_d = t.v0.max(v1).max(v2);
    let pad = |x: f64| x.abs() * 1e-5 + 1e-3;
    Aabb {
        min: [
            (min_d.x - pad(min_d.x)) as f32,
            (min_d.y - pad(min_d.y)) as f32,
            (min_d.z - pad(min_d.z)) as f32,
        ],
        max: [
            (max_d.x + pad(max_d.x)) as f32,
            (max_d.y + pad(max_d.y)) as f32,
            (max_d.z + pad(max_d.z)) as f32,
        ],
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
        let ca = 3.0 * a.v0[axis] + a.e1[axis] + a.e2[axis];
        let cb = 3.0 * b.v0[axis] + b.e1[axis] + b.e2[axis];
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

/// Exact Voronoi-region closest point on triangle `(a, b, c)` to point `p` (Ericson).
fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3).max(1e-12);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6).max(1e-12);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6)).max(1e-12);
        return b + (c - b) * w;
    }
    let denom = (va + vb + vc).max(1e-12);
    let v = vb / denom;
    let w = vc / denom;
    a + ab * v + ac * w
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

    #[test]
    fn r14_direction_defined_chassis_cast_exact_unrounded_terminal_plane() {
        let make_col = |v: [Vec3; 3], with_terrain: bool| ColFile {
            root: ColChunk {
                file_offset: 0,
                version: 4,
                kind: 3,
                tree_path: 0,
                vertices: v.map(|p| p.to_array()).to_vec(),
                bvh_nodes: with_terrain
                    .then_some(BvhNode {
                        aabb: Aabb {
                            min: v[0].min(v[1]).min(v[2]).to_array(),
                            max: v[0].max(v[1]).max(v[2]).to_array(),
                        },
                        flags_raw: 1,
                        kind: BvhNodeKind::Leaf {
                            first_tri: 0,
                            tri_count: 1,
                        },
                    })
                    .into_iter()
                    .collect(),
                triangles: with_terrain
                    .then_some(ColTriangle {
                        indices: [0, 1, 2],
                        flags_raw: 0,
                        material_maps: [0, 0],
                        packed_uvs: [0; 6],
                    })
                    .into_iter()
                    .collect(),
                has_brake_wall: false,
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
            },
            subchunks: Vec::new(),
        };
        let make_three = |v: [Vec3; 3]| {
            let classic = StageCollision::from_parts(make_col(v, true), None, SurfaceDatabase::default());
            let mut btb = StageCollision::from_parts(make_col(v, true), None, SurfaceDatabase::default());
            btb.btb_bvh = Some(build_btb_bvh(vec![BtbColTri {
                v0: v[0],
                v1: v[1],
                v2: v[2],
                surface_id: 31,
            }]));
            let mut prop = StageCollision::from_parts(make_col(v, false), None, SurfaceDatabase::default());
            let [a, b, c] = v.map(|p| p.as_dvec3());
            prop.props_bvh = build_prop_bvh(
                vec![PropColTri::from_origin_edges(
                    a,
                    b - a,
                    c - a,
                    31,
                    CollisionObjectKind::RigidProp,
                    1,
                )],
                1,
            );
            [classic, btb, prop]
        };
        let ignored = BTreeSet::new();

        // 1. Endpoint-on-plane & sub-ULP crossing where `f64` `start + dir` rounds back to start side.
        let v1 = [
            Vec3::new(2.0, 0.0, -1.0),
            Vec3::new(0.0, 2.0, -1.0),
            Vec3::new(1.0, 1.0, 1.0),
        ];
        let start1 = DVec3::new(0.875, 0.875, 0.0);
        let e1 = 2.0_f64.powi(-56);
        let stages1 = make_three(v1);
        for bump in [0, 1] {
            let dir = DVec3::new(0.125 + 6.0 * e1, 0.125 + f64::from(bump - 6) * e1, 0.0);
            for (kind_i, stage) in stages1.iter().enumerate() {
                let t = stage
                    .raycast_chassis_segment_f64(start1, dir, &ignored)
                    .map(|h| h.2);
                assert_eq!(
                    t,
                    Some(1.0),
                    "bump={bump} kind={kind_i}: direction-defined terminal plane rounded off"
                );
            }
        }

        // 2. Grazing interior crossing at exact `t = 0.8` on `x + y = 2048` where `start + dir`
        //    rounds strictly onto the start side of the plane.
        let v2 = [
            Vec3::new(1028.0, 1020.0, -4.0),
            Vec3::new(1020.0, 1028.0, -4.0),
            Vec3::new(1024.0, 1024.0, 4.0),
        ];
        let e2 = 2.0_f64.powi(-43);
        let start2 = DVec3::new(1024.0, 1024.0 - e2, 0.0);
        let dir2 = DVec3::new(0.125 + e2, -0.125 + e2 / 4.0, 0.0);
        let stages2 = make_three(v2);
        for (kind_i, stage) in stages2.iter().enumerate() {
            let hit = stage
                .raycast_chassis_segment_f64(start2, dir2, &ignored)
                .expect("direction-defined grazing crossing at t=0.8 must hit");
            assert!(
                (hit.2 - 0.8).abs() < 1e-12,
                "kind={kind_i}: expected t=0.8, got {}",
                hit.2
            );
        }

        // 3. Grazing crossing strictly outside a triangle edge by ~3 cm (where `f64` Möller-Trumbore
        //    `b1` flips sign under `det ~ 1.5e-12` cancellation) must be rejected by exact Plücker
        //    edge containment across classic terrain, BTB terrain, and props.
        let e_out = 2.0_f64.powi(-49);
        let start_out = DVec3::new(1024.0, -e_out, 7853.0 / 1024.0);
        let dir_out = DVec3::new(0.125 + e_out, -0.125 + e_out / 4.0, 0.0);
        let v_out = [
            Vec3::new(1013.0, 11.0, -12.0),
            Vec3::new(1035.0, -11.0, -24.0),
            Vec3::new(1026.0, -2.0, 11.0),
        ];
        for (kind_i, stage) in make_three(v_out).iter().enumerate() {
            assert!(
                stage
                    .raycast_chassis_segment_f64(start_out, dir_out, &ignored)
                    .is_none(),
                "kind={kind_i}: grazing crossing 3 cm outside edge produced phantom hit"
            );
        }

        // 4. Grazing crossing strictly inside a triangle face (where `f64` Möller-Trumbore `b1`
        //    rounds negative under `det ~ 1.6e-12` or `det ~ 4.3e-13`) must still hit at `t = 0.8`.
        for (e_in, z_in, v_in) in [
            (
                2.0_f64.powi(-48),
                1237.0 / 256.0,
                [
                    Vec3::new(1017.0, 7.0, -12.0),
                    Vec3::new(1031.0, -7.0, -24.0),
                    Vec3::new(1025.0, -1.0, 7.0),
                ],
            ),
            (
                2.0_f64.powi(-49),
                -0.4130859375,
                [
                    Vec3::new(1013.0, 11.0, -11.0),
                    Vec3::new(1035.0, -11.0, -23.0),
                    Vec3::new(1036.0, -12.0, 11.0),
                ],
            ),
        ] {
            let start_in = DVec3::new(1024.0, -e_in, z_in);
            let dir_in = DVec3::new(0.125 + e_in, -0.125 + e_in / 4.0, 0.0);
            for (kind_i, stage) in make_three(v_in).iter().enumerate() {
                let hit = stage
                    .raycast_chassis_segment_f64(start_in, dir_in, &ignored)
                    .expect("grazing crossing strictly inside face must hit");
                assert!(
                    (hit.2 - 0.8).abs() < 1e-12,
                    "kind={kind_i}: expected t=0.8, got {}",
                    hit.2
                );
            }
        }

        // 5. Nearly collinear sliver triangles (`h = 2^-30 + 2^-53`) where `f64` `e1 × e2` cancels
        //    must not be rejected by the same-side shortcut on exact endpoints or interior hits.
        let h_sliv = f32::from_bits(2.0_f32.powi(-30).to_bits() + 1);
        let v_sliv = [Vec3::Z * h_sliv, Vec3::new(1.0, 3.0, 1.0), Vec3::new(2.0, 6.0, 2.0)];
        let b_sliv = Vec3::new(1.5, 3.0, 1.0);
        for (a, b, want_t) in [(v_sliv[1], b_sliv, 0.0), (b_sliv, v_sliv[1], 1.0)] {
            for (kind_i, stage) in make_three(v_sliv).iter().enumerate() {
                let got_ep = stage
                    .raycast_chassis_segment(a, b, &ignored)
                    .map(|h| f64::from(h.surface.t));
                let got_dir = stage
                    .raycast_chassis_segment_f64(a.as_dvec3(), b.as_dvec3() - a.as_dvec3(), &ignored)
                    .map(|h| h.2);
                assert_eq!(got_ep, Some(want_t), "sliver ep kind={kind_i}");
                assert_eq!(got_dir, Some(want_t), "sliver dir kind={kind_i}");
            }
        }
        let v_sliv64 = v_sliv.map(|p| p * 64.0);
        let p_sliv = DVec3::new(64.0, 192.0, 64.0 + 2.0_f64.powi(-26));
        let d_sliv = DVec3::new(0.125, 0.375 + 2.0_f64.powi(-17), 0.125);
        let a_sliv = p_sliv - 0.5 * d_sliv;
        for (kind_i, stage) in make_three(v_sliv64).iter().enumerate() {
            let got = stage
                .raycast_chassis_segment_f64(a_sliv, d_sliv, &ignored)
                .map(|h| h.2);
            assert_eq!(got, Some(0.5), "sliver interior kind={kind_i}");
        }

        // 6. Newly reachable exact grazing hits must return normals oriented toward the exact
        //    incoming side identically for both triangle windings across classic, BTB, and props.
        let e_g = 2.0_f64.powi(-56);
        let v_g = [
            Vec3::new(3.0, -1.0, 0.0),
            Vec3::new(5.0, 0.0, -1.0),
            Vec3::new(-8.0, 1.0, 1.0),
        ];
        let n_ref = DVec3::new(1.0, 3.0, 5.0);
        let bases = DVec3::new(0.25, 0.125, -0.125);
        for k in -2..=2 {
            for l in -2..=2 {
                for m in -2..=2 {
                    let sd = 4 * k + 6 * l + 10 * m;
                    if sd == 0 {
                        continue;
                    }
                    let a_g = DVec3::new(-0.5 * f64::from(sd) * e_g, 0.0, 0.0);
                    let d_g = bases
                        + DVec3::new(f64::from(4 * k), f64::from(2 * l), f64::from(2 * m)) * e_g;
                    for (wind_i, verts) in [v_g, [v_g[0], v_g[2], v_g[1]]].into_iter().enumerate() {
                        for (kind_i, stage) in make_three(verts).iter().enumerate() {
                            let (_, normal_d, t) = stage
                                .raycast_chassis_segment_f64(a_g, d_g, &ignored)
                                .expect("exact grazing interior hit");
                            assert_eq!(t, 0.5);
                            assert_eq!(
                                normal_d.dot(n_ref).signum(),
                                -f64::from(sd).signum(),
                                "sd={sd} wind={wind_i} kind={kind_i}: backward grazing normal {normal_d:?}"
                            );
                        }
                    }
                }
            }
        }

        // 7. Nondegenerate sliver whose `f64` cross product rounds to zero (`exact det = -1.11e-16`)
        //    must route to `exact_segment_triangle_hit` across classic, BTB, and props, while a
        //    genuinely collinear control still misses.
        let q_z = 2.0_f32.powi(-30) + 2.0_f32.powi(-51);
        let eps_z = 2.0_f32.powi(-23);
        let a_z = Vec3::new(q_z, q_z, 0.0);
        let b_z = Vec3::new(1.0, 1.0 + eps_z, 0.0);
        let c_z = 2.0 * b_z;
        let p_z = a_z.as_dvec3() * 0.5 + b_z.as_dvec3() * 0.25 + c_z.as_dvec3() * 0.25;
        let dz = Vec3::Z * 0.25;
        for (kind_i, stage) in make_three([a_z, b_z, c_z]).iter().enumerate() {
            let t0 = stage
                .raycast_chassis_segment(b_z, b_z + dz, &ignored)
                .map(|h| f64::from(h.surface.t));
            let t1 = stage
                .raycast_chassis_segment(b_z + dz, b_z, &ignored)
                .map(|h| f64::from(h.surface.t));
            let tm = stage
                .raycast_chassis_segment_f64(p_z - dz.as_dvec3(), DVec3::Z * 0.5, &ignored)
                .map(|h| h.2);
            assert_eq!(
                (t0, t1, tm),
                (Some(0.0), Some(1.0), Some(0.5)),
                "kind={kind_i}: rounded-zero cross product sliver missed"
            );
        }
        for (kind_i, stage) in make_three([Vec3::ZERO, b_z, c_z]).iter().enumerate() {
            assert!(
                stage.raycast_chassis_segment(b_z, b_z + dz, &ignored).is_none()
                    && stage.raycast_chassis_segment(b_z + dz, b_z, &ignored).is_none()
                    && stage
                        .raycast_chassis_segment_f64(
                            0.75 * b_z.as_dvec3() - dz.as_dvec3(),
                            DVec3::Z * 0.5,
                            &ignored,
                        )
                        .is_none(),
                "kind={kind_i}: truly collinear triangle produced phantom hit"
            );
        }

        // 8. Exact zero-area `.trk` faces (collinear vertices or zero scale axis) must be
        //    rejected before rotation so `rot_d` rounding of edges never invents a phantom face,
        //    while rotated nondegenerate faces still hit cleanly.
        let mut trk_tris_col = Vec::new();
        let mut trk_damping = Vec::new();
        let mut trk_break = HashMap::new();
        let mut next_pid = 1u32;
        let mut inst_cnt = 0usize;
        let q_yaw = [0.0_f32, 0.0, 0.049_979_17, 0.998_750_27];
        let trk_collinear = TrkFile {
            shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                name: "R18_COLLINEAR.KSH".to_string(),
                object_kind: 8,
                surface_flag: 31,
                is_special: false,
                bounds: rbr_formats::trk::ShapeBounds::None,
                vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [3.0, 0.0, 0.0]],
                triangles: vec![rbr_formats::trk::ShapeTriangle {
                    material: 31,
                    indices: [0, 1, 2],
                }],
                instances: vec![rbr_formats::trk::ShapeInstance {
                    object_id: 42,
                    position: [0.0, 0.0, 0.0],
                    scale: [1.0, 1.0, 1.0],
                    rotation_quat: q_yaw,
                }],
            }],
            ..TrkFile::default()
        };
        append_trk_props(
            &trk_collinear,
            &SurfaceDatabase::default(),
            &mut trk_tris_col,
            &mut trk_damping,
            &mut trk_break,
            &mut next_pid,
            &mut inst_cnt,
        );
        assert!(
            trk_tris_col.is_empty(),
            "rotated collinear .trk triangle must be rejected before rotation"
        );

        let trk_zero_scale = TrkFile {
            shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                name: "R18_ZERO_SCALE.KSH".to_string(),
                object_kind: 8,
                surface_flag: 31,
                is_special: false,
                bounds: rbr_formats::trk::ShapeBounds::None,
                vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                triangles: vec![rbr_formats::trk::ShapeTriangle {
                    material: 31,
                    indices: [0, 1, 2],
                }],
                instances: vec![rbr_formats::trk::ShapeInstance {
                    object_id: 43,
                    position: [0.0, 0.0, 0.0],
                    scale: [1.0, 0.0, 1.0],
                    rotation_quat: q_yaw,
                }],
            }],
            ..TrkFile::default()
        };
        append_trk_props(
            &trk_zero_scale,
            &SurfaceDatabase::default(),
            &mut trk_tris_col,
            &mut trk_damping,
            &mut trk_break,
            &mut next_pid,
            &mut inst_cnt,
        );
        assert!(
            trk_tris_col.is_empty(),
            "zero-scale-axis collapsed .trk triangle must be rejected before rotation"
        );

        // 9. Affine BTB boxes check per-face transform column linear dependence in exact
        //    arithmetic and emit pure single-axis edges with exact 4-term affine anchors: a rank-1
        //    transform emits 0 faces, while a rank-2 transform preserves all 4 nonzero-area X-Z
        //    triangles with zero diagonal collapse or corner-rounding drift (at origin or far
        //    translations).
        let width_b = f64::from(f32::from_bits(0x3d80_0001));
        let corners_btb = [
            DVec3::new(-0.5 * width_b, -1.0, -8.0),
            DVec3::new(0.5 * width_b, -1.0, -8.0),
            DVec3::new(-0.5 * width_b, -1.0, 8.0),
            DVec3::new(0.5 * width_b, -1.0, 8.0),
            DVec3::new(-0.5 * width_b, 1.0, -8.0),
            DVec3::new(0.5 * width_b, 1.0, -8.0),
            DVec3::new(-0.5 * width_b, 1.0, 8.0),
            DVec3::new(0.5 * width_b, 1.0, 8.0),
        ];
        let k_col = f64::from(f32::from_bits(0x3f80_0001));
        let k_col2 = f64::from(f32::from_bits(0x3f80_0002));
        let swap_yz = |v: DVec3| DVec3::new(v.x, v.z, v.y);
        for (z_col_z, expected_tris) in [(k_col, 0usize), (k_col2, 4usize)] {
            let m_d = DMat4::from_cols_array(&[
                1.0, 0.0, k_col, 0.0,
                0.0, 0.0, 0.0, 0.0,
                1.0, 0.0, z_col_z, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ]);
            let cols_p = [
                swap_yz(m_d.x_axis.truncate()),
                swap_yz(m_d.y_axis.truncate()),
                swap_yz(m_d.z_axis.truncate()),
            ];
            let mut box_tris = Vec::new();
            push_box_triangles_affine(
                DVec3::ZERO,
                &corners_btb,
                cols_p,
                31,
                CollisionObjectKind::RigidProp,
                1,
                &mut box_tris,
            );
            assert_eq!(
                box_tris.len(),
                expected_tris,
                "z_col_z={z_col_z}: unexpected affine box face count"
            );
            for t in &box_tris {
                assert!(
                    !dvec3_cross_is_exact_zero(t.e1, t.e2),
                    "z_col_z={z_col_z}: stored affine box triangle collapsed to exact zero area"
                );
            }
        }

        // 10. Round 19 regression: rank-2 near-singular BTB box whose diagonal `u + v` rounds
        //     parallel to `v` and whose `f64` corner sum rounds by `2^-51` (half the sliver width)
        //     must retain 4 exact nonzero-area triangles and accurately classify interior (`q`,
        //     `-q`, `(0.1, 0.1)`, `(0.9, 0.9)`) vs exterior (`(-0.2, 0.8)`, `(1.2, 0.2)`) points
        //     for both endpoint-defined and direction-defined casts, at origin and translated.
        let e_f = f64::from(f32::EPSILON);
        let col_x_r20 = DVec3::new(1.0, 1.0 + e_f, 0.0);
        let col_z_r20 = DVec3::new(1.0 + e_f, 1.0 + 2.0 * e_f, 0.0);
        let v_r20 = 16.0 * col_z_r20;
        for origin_shift in [DVec3::ZERO, DVec3::new(1000.0, -2500.0, 0.0)] {
            let mut r20_tris = Vec::new();
            push_box_triangles_affine(
                origin_shift,
                &corners_btb,
                [col_x_r20, DVec3::ZERO, col_z_r20],
                31,
                CollisionObjectKind::RigidProp,
                1,
                &mut r20_tris,
            );
            assert_eq!(r20_tris.len(), 4);
            assert!(
                r20_tris
                    .iter()
                    .all(|t| !dvec3_cross_is_exact_zero(t.e1, t.e2)),
                "all 4 rank-2 box triangles must preserve exact nonzero area"
            );
            let r20_stage = StageCollision {
                chunks: Vec::new(),
                top_bvh: Vec::new(),
                material_set: None,
                btb_bvh: None,
                props_bvh: build_prop_bvh(r20_tris, 1),
                damping_volumes: Vec::new(),
                breakable_props: HashMap::new(),
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
                wet_weather_active: false,
                surfaces: SurfaceDatabase::default(),
                dominant_surface: StageSurface::Gravel,
            };
            let q_d = DVec3::new(0.0, -2.0_f64.powi(-52), 0.0);
            let cases_r20: Vec<(DVec3, bool, &str)> = if origin_shift == DVec3::ZERO {
                vec![
                    (q_d, true, "q (s=0.25)"),
                    (-q_d, true, "-q (s=0.75)"),
                    (2.0 * q_d, true, "2q (s=0.0 edge)"),
                    (-2.0 * q_d, true, "-2q (s=1.0 edge)"),
                    (3.0 * q_d, false, "3q (s=-0.25 outside)"),
                    (-3.0 * q_d, false, "-3q (s=1.25 outside)"),
                    // Exact `s=0.25, t~0.4385` and `s=0.0, t~0.4395` (`s+t < 0.5`, which misses
                    // both triangles if `v0` rounds by `2^-51` without `v0_tail`).
                    (
                        -0.0625 * v_r20 + q_d,
                        true,
                        "-v/16+q (s=0.25, t=0.4385)",
                    ),
                    (
                        -0.0625 * v_r20 + 2.0 * q_d,
                        true,
                        "-v/16+2q (s=0.0 edge, s+t<0.5)",
                    ),
                    (
                        -0.0625 * v_r20 + 3.0 * q_d,
                        false,
                        "-v/16+3q (s=-0.25 outside)",
                    ),
                ]
            } else {
                vec![
                    // At `(1000, -2500)`, naive `f64` corner sum rounds by `~2^-42` (512x wider
                    // than the sliver) and misses even the exact center unless `v0_tail` is exact.
                    (origin_shift, true, "translated center (s=0.5, t=0.5)"),
                    (
                        origin_shift + 0.25 * v_r20,
                        true,
                        "translated +v/4 (s=0.5, t=0.75)",
                    ),
                    (
                        origin_shift - 0.25 * v_r20,
                        true,
                        "translated -v/4 (s=0.5, t=0.25)",
                    ),
                    (
                        origin_shift + DVec3::new(0.0, 2.0_f64.powi(-41), 0.0),
                        false,
                        "translated +1 ULP outside",
                    ),
                ]
            };
            for &(pt, expect_hit, label) in &cases_r20 {
                let start_d = pt + 0.25 * DVec3::Z;
                let dir_d = -0.5 * DVec3::Z;
                let dir_hit = r20_stage.raycast_chassis_segment_f64(start_d, dir_d, &ignored);
                assert_eq!(
                    dir_hit.as_ref().map(|&(_, _, t)| t),
                    expect_hit.then_some(0.5),
                    "origin={origin_shift:?} {label}: direction cast mismatch"
                );
                if let Some((_, n_d, _)) = dir_hit {
                    assert!(
                        n_d.z > 0.999_999,
                        "origin={origin_shift:?} {label}: hit normal must face +Z, got {n_d:?}"
                    );
                }
                if origin_shift == DVec3::ZERO && (label.starts_with("q ") || label.starts_with("-q ")) {
                    let pt_f = pt.as_vec3();
                    let ep_hit = r20_stage.raycast_chassis_segment(
                        pt_f + 0.25 * Vec3::Z,
                        pt_f - 0.25 * Vec3::Z,
                        &ignored,
                    );
                    assert_eq!(
                        ep_hit.as_ref().map(|h| h.surface.t),
                        Some(0.5),
                        "{label}: public endpoint cast mismatch"
                    );
                }
            }
        }

        // 11. Round 20 & 21 unified regression: exact matching anchor+edge expansions across
        //     `.trk` meshes (all cyclic vertex orders), synthetic axis-aligned boxes, and
        //     synthetic oriented boxes (zero-yaw shifted center AND full 63-case rotated tangent
        //     grid with 0/63 false tangent hits).
        let vx_r20 = -f32::from_bits(0x3580_0001);
        let target_e = Vec3::new(1032.0 + 2.0_f32.powi(-13), 2.0, 0.0);
        let step_e = Vec3::new(0.125, 0.0, 2.0_f32.powi(-21));
        let side_e = 2.0_f32.powi(-13);
        for indices in [[0u32, 1, 2], [1, 2, 0], [2, 0, 1]] {
            let mut r20_trk_tris = Vec::new();
            let mut r20_trk_damp = Vec::new();
            let mut r20_trk_break = HashMap::new();
            let mut r20_pid = 1u32;
            let mut r20_inst = 0usize;
            let trk_edge = TrkFile {
                shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                    name: "R20_EDGE.KSH".to_string(),
                    object_kind: 8,
                    surface_flag: 31,
                    is_special: false,
                    bounds: rbr_formats::trk::ShapeBounds::None,
                    vertices: vec![[vx_r20, 0.0, 0.0], [8.0, 0.0, 0.0], [8.0, 4.0, 0.0]],
                    triangles: vec![rbr_formats::trk::ShapeTriangle {
                        material: 31,
                        indices,
                    }],
                    instances: vec![rbr_formats::trk::ShapeInstance {
                        object_id: 42,
                        position: [1024.0, 0.0, 0.0],
                        scale: [1.0 + 2.0_f32.powi(-16), 1.0, 1.0],
                        rotation_quat: [0.0, 0.0, 0.0, 1.0],
                    }],
                }],
                ..TrkFile::default()
            };
            append_trk_props(
                &trk_edge,
                &SurfaceDatabase::default(),
                &mut r20_trk_tris,
                &mut r20_trk_damp,
                &mut r20_trk_break,
                &mut r20_pid,
                &mut r20_inst,
            );
            let trk_edge_stage = StageCollision {
                chunks: Vec::new(),
                top_bvh: Vec::new(),
                material_set: None,
                btb_bvh: None,
                props_bvh: build_prop_bvh(r20_trk_tris, r20_inst),
                damping_volumes: Vec::new(),
                breakable_props: HashMap::new(),
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
                wet_weather_active: false,
                surfaces: SurfaceDatabase::default(),
                dominant_surface: StageSurface::Gravel,
            };
            for (dx, expect) in [(-side_e, Some(0.5)), (0.0, Some(0.5)), (side_e, None)] {
                let off = Vec3::new(dx, 0.0, 0.0);
                let a = target_e + step_e + off;
                let b = target_e - step_e + off;
                assert_eq!(
                    trk_edge_stage
                        .raycast_chassis_segment(a, b, &ignored)
                        .map(|h| f64::from(h.surface.t)),
                    expect,
                    "indices={indices:?} dx={dx}: .trk closed outer edge endpoint mismatch"
                );
                assert_eq!(
                    trk_edge_stage
                        .raycast_chassis_segment_f64(
                            a.as_dvec3(),
                            b.as_dvec3() - a.as_dvec3(),
                            &ignored,
                        )
                        .map(|(_, _, t)| t),
                    expect,
                    "indices={indices:?} dx={dx}: .trk closed outer edge direction mismatch"
                );
            }
        }

        // Round 21 `.trk` cyclic vertex-order invariance (exact edges, anchor residual 2^-46 m).
        let s_r21 = 1.0 + f32::EPSILON;
        let edge_r21 = Vec3::new(1024.0, 0.5, 0.5);
        let out_r21 = edge_r21 + 0.25 * Vec3::X;
        let step_r21 = Vec3::new(-0.125, 0.125 - 2.0_f32.powi(-20), 0.0);
        let mid_a = edge_r21 - step_r21;
        let mid_b = edge_r21 + step_r21;
        for indices in [[0u32, 1, 2], [1, 2, 0], [2, 0, 1]] {
            let mut tris = Vec::new();
            let mut damp = Vec::new();
            let mut brk = HashMap::new();
            let mut pid = 1u32;
            let mut inst = 0usize;
            let trk_cyc = TrkFile {
                shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                    name: "R21_CYCLIC.KSH".to_string(),
                    object_kind: 8,
                    surface_flag: 31,
                    is_special: false,
                    bounds: rbr_formats::trk::ShapeBounds::None,
                    vertices: vec![[s_r21, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                    triangles: vec![rbr_formats::trk::ShapeTriangle {
                        material: 31,
                        indices,
                    }],
                    instances: vec![rbr_formats::trk::ShapeInstance {
                        object_id: 43,
                        position: [1024.0, 0.0, 0.0],
                        scale: [s_r21, 1.0, 1.0],
                        rotation_quat: [0.0, 0.0, 0.0, 1.0],
                    }],
                }],
                ..TrkFile::default()
            };
            append_trk_props(
                &trk_cyc,
                &SurfaceDatabase::default(),
                &mut tris,
                &mut damp,
                &mut brk,
                &mut pid,
                &mut inst,
            );
            let stage = StageCollision {
                chunks: Vec::new(),
                top_bvh: Vec::new(),
                material_set: None,
                btb_bvh: None,
                props_bvh: build_prop_bvh(tris, inst),
                damping_volumes: Vec::new(),
                breakable_props: HashMap::new(),
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
                wet_weather_active: false,
                surfaces: SurfaceDatabase::default(),
                dominant_surface: StageSurface::Gravel,
            };
            for (a, b, expect) in [
                (edge_r21, out_r21, Some(0.0)),
                (out_r21, edge_r21, Some(1.0)),
                (mid_a, mid_b, Some(0.5)),
                (mid_b, mid_a, Some(0.5)),
            ] {
                assert_eq!(
                    stage
                        .raycast_chassis_segment(a, b, &ignored)
                        .map(|h| f64::from(h.surface.t)),
                    expect,
                    "indices={indices:?}: .trk cyclic endpoint cast mismatch"
                );
                assert_eq!(
                    stage
                        .raycast_chassis_segment_f64(
                            a.as_dvec3(),
                            b.as_dvec3() - a.as_dvec3(),
                            &ignored,
                        )
                        .map(|(_, _, t)| t),
                    expect,
                    "indices={indices:?}: .trk cyclic direction cast mismatch"
                );
            }
        }

        // Synthetic axis-aligned box: exact supplied min/max faces (`x = 2^-53..1`).
        let mut synth_axis = StageCollision {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: None,
            props_bvh: TracksideCollisionBvh::default(),
            damping_volumes: Vec::new(),
            breakable_props: HashMap::new(),
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces: SurfaceDatabase::default(),
            dominant_surface: StageSurface::Gravel,
        };
        synth_axis.add_synthetic_prop_box(
            Vec3::new(2.0_f32.powi(-53), -1.0, -1.0),
            Vec3::ONE,
            31,
            CollisionObjectKind::RigidProp,
        );
        let face_p = Vec3::new(1.0, 0.0, 0.25);
        let out_p = face_p + 0.25 * Vec3::X;
        assert_eq!(
            synth_axis
                .raycast_chassis_segment(out_p, face_p, &ignored)
                .map(|h| h.surface.t),
            Some(1.0)
        );
        assert_eq!(
            synth_axis
                .raycast_chassis_segment(face_p, out_p, &ignored)
                .map(|h| h.surface.t),
            Some(0.0)
        );
        assert_eq!(
            synth_axis
                .raycast_chassis_segment_f64(
                    out_p.as_dvec3(),
                    face_p.as_dvec3() - out_p.as_dvec3(),
                    &ignored,
                )
                .map(|(_, _, t)| t),
            Some(1.0)
        );
        assert_eq!(
            synth_axis
                .raycast_chassis_segment_f64(
                    face_p.as_dvec3(),
                    out_p.as_dvec3() - face_p.as_dvec3(),
                    &ignored,
                )
                .map(|(_, _, t)| t),
            Some(0.0)
        );

        // Zero-yaw synthetic oriented box with sub-ULP shifted center (`+X` face at `1 + 2^-54`).
        let mut synth_shift = StageCollision {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: None,
            props_bvh: TracksideCollisionBvh::default(),
            damping_volumes: Vec::new(),
            breakable_props: HashMap::new(),
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces: SurfaceDatabase::default(),
            dominant_surface: StageSurface::Gravel,
        };
        synth_shift.add_synthetic_oriented_box(
            Vec3::new(2.0_f32.powi(-54), 0.0, 0.0),
            Vec3::ONE,
            0.0,
            31,
            CollisionObjectKind::RigidProp,
        );
        let inside_p = face_p - 0.25 * Vec3::X;
        assert!(synth_shift.raycast_chassis_segment(inside_p, face_p, &ignored).is_none());
        assert!(synth_shift.raycast_chassis_segment(face_p, inside_p, &ignored).is_none());
        assert!(
            synth_shift
                .raycast_chassis_segment_f64(
                    inside_p.as_dvec3(),
                    face_p.as_dvec3() - inside_p.as_dvec3(),
                    &ignored,
                )
                .is_none()
        );
        assert!(
            synth_shift
                .raycast_chassis_segment_f64(
                    face_p.as_dvec3(),
                    inside_p.as_dvec3() - face_p.as_dvec3(),
                    &ignored,
                )
                .is_none()
        );
        assert_eq!(
            synth_shift
                .raycast_chassis_segment_f64(
                    face_p.as_dvec3(),
                    DVec3::new(2.0_f64.powi(-53), 0.25, 0.0),
                    &ignored,
                )
                .map(|(_, _, t)| t),
            Some(0.5)
        );

        // Rotated synthetic oriented box: exact anchor+edge expansions eliminate ALL 63/63
        // coplanar tangent false hits across the full `(yaw, hy)` grid.
        for yaw_r20 in [0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.7_f32] {
            let rot_r20 = DMat3::from_rotation_z(f64::from(yaw_r20));
            for hy_r20 in [0.3, 0.6, 0.7, 0.75, 0.9, 1.3, 1.7, 2.5, 3.0_f32] {
                let mut synth_rot = StageCollision {
                    chunks: Vec::new(),
                    top_bvh: Vec::new(),
                    material_set: None,
                    btb_bvh: None,
                    props_bvh: TracksideCollisionBvh::default(),
                    damping_volumes: Vec::new(),
                    breakable_props: HashMap::new(),
                    brake_wall: None,
                    water_volumes: Vec::new(),
                    wet_water_volumes: Vec::new(),
                    wet_weather_active: false,
                    surfaces: SurfaceDatabase::default(),
                    dominant_surface: StageSurface::Gravel,
                };
                synth_rot.add_synthetic_oriented_box(
                    Vec3::ZERO,
                    Vec3::new(1.0, hy_r20, 1.0),
                    yaw_r20,
                    31,
                    CollisionObjectKind::RigidProp,
                );
                assert!(
                    synth_rot
                        .raycast_chassis_segment_f64(
                            rot_r20.x_axis,
                            0.25 * rot_r20.y_axis,
                            &ignored,
                        )
                        .is_none(),
                    "yaw={yaw_r20}, hy={hy_r20}: coplanar tangent cast along rotated synthetic box face must not cross surface"
                );
            }
        }
    }

    #[test]
    fn r22_trk_quarter_turn_coplanar_and_baked_parity() {
        let q = std::f32::consts::FRAC_1_SQRT_2;
        let build_stage_pts = |local: [[f32; 3]; 3], baked: bool| -> StageCollision {
            let vertices = if baked {
                local.map(|[x, y, z]| [-y, x, z]).to_vec()
            } else {
                local.to_vec()
            };
            let rotation_quat = if baked {
                [0.0, 0.0, 0.0, 1.0]
            } else {
                [0.0, 0.0, q, q]
            };
            let trk = TrkFile {
                shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                    name: "QUARTER.KSH".to_string(),
                    object_kind: 0,
                    surface_flag: 31,
                    is_special: false,
                    bounds: rbr_formats::trk::ShapeBounds::None,
                    vertices,
                    triangles: vec![rbr_formats::trk::ShapeTriangle {
                        material: 31,
                        indices: [0, 1, 2],
                    }],
                    instances: vec![rbr_formats::trk::ShapeInstance {
                        object_id: 42,
                        position: [1024.0, 0.0, 0.0],
                        scale: [1.0, 1.0, 1.0],
                        rotation_quat,
                    }],
                }],
                ..TrkFile::default()
            };
            let mut tris = Vec::new();
            let mut damp = Vec::new();
            let mut brk = HashMap::new();
            let mut pid = 1u32;
            let mut inst = 0usize;
            append_trk_props(
                &trk,
                &SurfaceDatabase::default(),
                &mut tris,
                &mut damp,
                &mut brk,
                &mut pid,
                &mut inst,
            );
            assert_eq!(tris.len(), 1);
            StageCollision {
                chunks: Vec::new(),
                top_bvh: Vec::new(),
                material_set: None,
                btb_bvh: None,
                props_bvh: build_prop_bvh(tris, inst),
                damping_volumes: damp,
                breakable_props: brk,
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
                wet_weather_active: false,
                surfaces: SurfaceDatabase::default(),
                dominant_surface: StageSurface::Gravel,
            }
        };

        let step_once = |stage: &StageCollision, start_pos: Vec3, start_v: Vec3, body_rot: Quat| {
            let bounds = crate::car_config::ChassisBoundsConfig {
                beltline_z: 0.0,
                bottom_z: -0.5,
                roof_z: 0.6,
                front_y: -1.5,
                rear_y: 1.25,
                half_width: 0.75,
                ..crate::car_config::ChassisBoundsConfig::default()
            };
            let mut pos = start_pos;
            let mut vlin = start_v;
            let mut vang = Vec3::ZERO;
            let mut f = Vec3::ZERO;
            let mut tau = Vec3::ZERO;
            let mut dmg = crate::VehicleDamageState::default();
            let mut broken = BTreeSet::new();
            let mut dyn_props = Vec::new();
            let mut next_dyn = 1u32;
            let report = crate::body_collision::step_chassis_collision(
                stage,
                &bounds,
                Vec3::ZERO,
                1200.0,
                Vec3::splat(900.0),
                crate::FIXED_DT,
                &mut pos,
                body_rot,
                &mut vlin,
                &mut vang,
                &mut f,
                &mut tau,
                &mut dmg,
                &mut broken,
                &mut dyn_props,
                &mut next_dyn,
            );
            (report.active_contacts, pos, vlin, vang, f, tau)
        };

        let ignored = BTreeSet::new();

        // 1. Coplanar vertical face through rotation origin (Round 22 regression).
        let vertical_local = [[0.0_f32, -1.0, -1.0], [0.0, 1.0, -1.0], [0.0, 0.0, 1.0]];
        let baked_stage = build_stage_pts(vertical_local, true);
        let inst_stage = build_stage_pts(vertical_local, false);
        let p = Vec3::new(1024.0, 0.0, 0.0);
        let edge = p + 0.25 * Vec3::X;
        let cases = [
            (p - 0.25 * Vec3::X, p + 0.25 * Vec3::X, None),
            (p + 0.25 * Vec3::X, p - 0.25 * Vec3::X, None),
            (p - 0.25 * Vec3::Y, p + 0.25 * Vec3::Y, Some(0.5)),
            (edge - 0.25 * Vec3::Y, edge, Some(1.0)),
            (edge, edge - 0.25 * Vec3::Y, Some(0.0)),
        ];
        for (a, b, want) in cases {
            for (tag, st) in [("baked", &baked_stage), ("instanced", &inst_stage)] {
                assert_eq!(
                    st.raycast_chassis_segment(a, b, &ignored)
                        .map(|h| f64::from(h.surface.t)),
                    want,
                    "{tag} endpoint cast {a:?} -> {b:?}"
                );
                assert_eq!(
                    st.raycast_chassis_segment_f64(a.as_dvec3(), (b - a).as_dvec3(), &ignored)
                        .map(|(_, _, t)| t),
                    want,
                    "{tag} direction cast {a:?} -> {b:?}"
                );
            }
        }
        let want_coplanar = step_once(
            &baked_stage,
            Vec3::new(1023.25, 0.0, 0.0),
            10.0 * Vec3::X,
            Quat::from_xyzw(0.0, 0.0, q, q),
        );
        let got_coplanar = step_once(
            &inst_stage,
            Vec3::new(1023.25, 0.0, 0.0),
            10.0 * Vec3::X,
            Quat::from_xyzw(0.0, 0.0, q, q),
        );
        assert_eq!(want_coplanar.0, 0);
        assert_eq!(got_coplanar, want_coplanar);

        // 2. Axis-offset horizontal face at z = 1 under 90° Z rotation (Round 23 regression):
        //    both exact closed endpoints and full chassis step must match the baked identity mesh.
        let offset_local = [[-1.0_f32, -1.0, 1.0], [1.0, -1.0, 1.0], [0.0, 1.0, 1.0]];
        let baked_off = build_stage_pts(offset_local, true);
        let inst_off = build_stage_pts(offset_local, false);
        let face_z = Vec3::new(1024.0, 0.0, 1.0);
        let below_z = face_z - 0.25 * Vec3::Z;
        for (a, b, want) in [(below_z, face_z, Some(1.0)), (face_z, below_z, Some(0.0))] {
            for (tag, st) in [("baked_off", &baked_off), ("inst_off", &inst_off)] {
                assert_eq!(
                    st.raycast_chassis_segment(a, b, &ignored)
                        .map(|h| f64::from(h.surface.t)),
                    want,
                    "{tag} endpoint cast {a:?} -> {b:?}"
                );
                assert_eq!(
                    st.raycast_chassis_segment_f64(a.as_dvec3(), (b - a).as_dvec3(), &ignored)
                        .map(|(_, _, t)| t),
                    want,
                    "{tag} direction cast {a:?} -> {b:?}"
                );
            }
        }
        let want_off = step_once(&baked_off, face_z, -10.0 * Vec3::Z, Quat::IDENTITY);
        let got_off = step_once(&inst_off, face_z, -10.0 * Vec3::Z, Quat::IDENTITY);
        assert!(want_off.0 > 0 && want_off.2.z > 0.0);
        assert_eq!(got_off, want_off);

        // 3. Exact `0.0` / `±1.0` coefficients across all 24 octahedral rotations and arbitrary
        //    pure-axis rotations.
        let octa: [[f32; 4]; 24] = [
            [0.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0],
            [q, 0.0, 0.0, q], [-q, 0.0, 0.0, q], [0.0, q, 0.0, q], [0.0, -q, 0.0, q],
            [0.0, 0.0, q, q], [0.0, 0.0, -q, q],
            [q, q, 0.0, 0.0], [q, -q, 0.0, 0.0], [q, 0.0, q, 0.0], [q, 0.0, -q, 0.0],
            [0.0, q, q, 0.0], [0.0, q, -q, 0.0],
            [0.5, 0.5, 0.5, 0.5], [-0.5, 0.5, 0.5, 0.5], [0.5, -0.5, 0.5, 0.5], [0.5, 0.5, -0.5, 0.5],
            [-0.5, -0.5, 0.5, 0.5], [-0.5, 0.5, -0.5, 0.5], [0.5, -0.5, -0.5, 0.5], [-0.5, -0.5, -0.5, 0.5],
        ];
        for q_o in octa {
            let cols = quat_basis_cols_d(q_o);
            for col in cols {
                for v in [col.x, col.y, col.z] {
                    assert!(
                        v == -1.0 || v == 0.0 || v == 1.0,
                        "octahedral q={q_o:?} produced non-exact basis entry {v:?}"
                    );
                }
            }
        }
        for deg in [1.0_f32, 17.0, 45.0, 90.0, 123.0, 180.0] {
            let half = (deg * std::f32::consts::PI / 180.0) * 0.5;
            let cols = quat_basis_cols_d([0.0, 0.0, half.sin(), half.cos()]);
            assert_eq!(cols[2], DVec3::Z);
            assert_eq!(cols[0].z, 0.0);
            assert_eq!(cols[1].z, 0.0);
        }

        // 4. Shared validity guard between static collision basis and breakable-prop handoff
        //    (Round 24 regression): overflowing (`[0,0,1e20,1e20]`) and cutoff-boundary
        //    (`[0,0,1e-6,1e-10]`) quaternions must make static hits and dynamic spawn agree.
        for (label, raw) in [
            ("overflow", [0.0_f32, 0.0, 1.0e20, 1.0e20]),
            ("cutoff", [0.0_f32, 0.0, 1.0e-6, 1.0e-10]),
        ] {
            let trk = TrkFile {
                shape_meshes: vec![rbr_formats::trk::ShapeCollisionMesh {
                    name: "BREAK_Q.KSH".to_string(),
                    object_kind: 1,
                    surface_flag: 31,
                    is_special: false,
                    bounds: rbr_formats::trk::ShapeBounds::None,
                    vertices: vec![[1.0, -2.0, -2.0], [1.0, 2.0, -2.0], [1.0, 0.0, 2.0]],
                    triangles: vec![rbr_formats::trk::ShapeTriangle {
                        material: 31,
                        indices: [0, 1, 2],
                    }],
                    instances: vec![rbr_formats::trk::ShapeInstance {
                        object_id: 42,
                        position: [1024.0, 0.0, 0.0],
                        scale: [1.0, 1.0, 1.0],
                        rotation_quat: raw,
                    }],
                }],
                ..TrkFile::default()
            };
            let mut tris = Vec::new();
            let mut damp = Vec::new();
            let mut brk = HashMap::new();
            let mut pid = 1u32;
            let mut inst = 0usize;
            append_trk_props(
                &trk,
                &SurfaceDatabase::default(),
                &mut tris,
                &mut damp,
                &mut brk,
                &mut pid,
                &mut inst,
            );
            let stage = StageCollision {
                chunks: Vec::new(),
                top_bvh: Vec::new(),
                material_set: None,
                btb_bvh: None,
                props_bvh: build_prop_bvh(tris, inst),
                damping_volumes: damp,
                breakable_props: brk,
                brake_wall: None,
                water_volumes: Vec::new(),
                wet_water_volumes: Vec::new(),
                wet_weather_active: false,
                surfaces: SurfaceDatabase::default(),
                dominant_surface: StageSurface::Gravel,
            };
            let origin = Vec3::new(1024.0, 0.0, 0.0);
            let spec = stage.breakable_prop_spec(1).expect("breakable prop spec");
            assert_eq!(spec.rot_phys, Quat::IDENTITY, "{label}: expected identity fallback");
            let hit = stage
                .raycast_chassis_segment(origin + 0.75 * Vec3::X, origin + 1.25 * Vec3::X, &ignored)
                .expect("static face must agree with identity fallback");
            assert!((hit.surface.position - spec.center_phys).length() <= 1.0e-4, "{label}");
        }
    }

    #[test]
    fn heldout_rerbr_wave6_low_surface_blend_id1_254_rp18() {
        let stage = StageCollision {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: None,
            props_bvh: build_prop_bvh(Vec::new(), 0),
            damping_volumes: Vec::new(),
            breakable_props: HashMap::new(),
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces: SurfaceDatabase::default(),
            dominant_surface: StageSurface::Tarmac,
        };
        let m_zero = stage.blend_surface_material(37, 0, 0.8);
        let m_254 = stage.blend_surface_material(37, 254, 0.8);
        assert_eq!(m_254.id, m_zero.id);
        assert!((m_254.grip_static - m_zero.grip_static).abs() < 1e-6);
        assert!((m_254.grip_kinetic - m_zero.grip_kinetic).abs() < 1e-6);

        // RP2-3: blending a smooth (`bump_frequency == 0.0`) material with a bumpy (`period > 0`)
        // material at small weight `w = 0.05` MUST NOT shrink wavelength toward `0.0` (`20x` chatter)
        // and must preserve both materials' independent `(period, weighted_amp)` layers!
        let mut sdb = SurfaceDatabase::default();
        let mut smooth = sdb.material(0);
        smooth.id = 1;
        smooth.bump_frequency = 0.0;
        smooth.bump_amplitude = 0.0;
        let mut rough = sdb.material(0);
        rough.id = 2;
        rough.bump_frequency = 0.80;
        rough.bump_amplitude = 0.04;
        sdb.insert_material(smooth);
        sdb.insert_material(rough);
        let stage_b = StageCollision {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: None,
            props_bvh: build_prop_bvh(Vec::new(), 0),
            damping_volumes: Vec::new(),
            breakable_props: HashMap::new(),
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces: sdb,
            dominant_surface: StageSurface::Gravel,
        };
        let (blended, layers) = stage_b.blend_surface_material_with_bumps(1, 2, 0.05);
        assert!(
            (blended.bump_frequency - 0.80).abs() < 1e-5,
            "RP2-3: bump_frequency must not lerp against 0.0 (got {})",
            blended.bump_frequency
        );
        assert!((layers[0].0).abs() < 1e-6 && (layers[0].1).abs() < 1e-6);
        assert!((layers[1].0 - 0.80).abs() < 1e-5 && (layers[1].1 - 0.002).abs() < 1e-6);
    }

    #[test]
    fn stage1b2_l16_overlap_obb_sphere_zero_volume_factor_and_z_fallback() {
        // 1. Overlapping sphere with `|contact - c_s|^2 <= 0.9` -> `volume_factor == 0.0` & `push_normal == Vec3::Z`.
        let hit_close = overlap_obb_sphere(
            Vec3::ZERO,
            [Vec3::X, Vec3::Y, Vec3::Z],
            Vec3::new(0.5, 0.5, 0.5),
            Vec3::new(0.1, 0.1, 0.1),
            1.5,
        )
        .expect("overlapping sphere damping volume");
        let (_contact, push_normal, depth_01, volume_factor) = hit_close;
        assert_eq!(
            volume_factor, 0.0,
            "RBR!0x004f2ce0 (`0x4f2f23`) zeroes volume_factor for sphere damping volumes so 0x0052c220 applies zero 5000N restoring push"
        );
        assert!(depth_01 > 0.0 && depth_01 <= 1.0);
        assert_eq!(
            push_normal,
            Vec3::Z,
            "RBR!0x004f2ce0 (`0x4f2faf..0x4f300d`) falls back to Vec3::Z when |contact - center|^2 <= 0.9"
        );

        // 2. Sphere wholly inside OBB (`e_i - |local_i| > r` on all 3 axes) -> `depth_01 == 1.0`, `volume_factor == 0.0`, `push_normal == Vec3::Z`.
        let hit_inside = overlap_obb_sphere(
            Vec3::ZERO,
            [Vec3::X, Vec3::Y, Vec3::Z],
            Vec3::new(2.0, 2.0, 2.0),
            Vec3::new(0.1, 0.1, 0.1),
            0.5,
        )
        .expect("wholly inside sphere");
        assert_eq!(hit_inside.2, 1.0);
        assert_eq!(hit_inside.3, 0.0);
        assert_eq!(hit_inside.1, Vec3::Z);
    }

    #[test]
    fn bundle4_fix_trk_object_kind15_bush_and_cone_banner_overrides() {
        let mut surfaces = SurfaceDatabase::default();
        // Surface 28 (Hokkaido bush `HO_BUSH01.KSH`) carries `SURFACE_FLAG_BENDABLE` in retail.
        let mut bush_mat = surfaces.material(28);
        bush_mat.flags |= SURFACE_FLAG_BENDABLE;
        surfaces.insert_material(bush_mat);

        // 1. `RBR!0x0046e7a4` (`0x0046ea6c`): `object_kind == 15` (`HO_BUSH01.KSH`, 24,341 Hokkaido
        //    instances) falls into `GENERIC` (`def_id = 1`) -> `BendableProp`, NEVER a 50 kg breakable box.
        let (bush_kind, bush_params) = classify_trk_object(15, "HO_BUSH01.KSH", 28, 7, &surfaces);
        assert_eq!(bush_kind, CollisionObjectKind::BendableProp);
        assert!(bush_params.is_none());

        // 2. `RBR!0x005267d0`: `"BANNER_STAND"` substring promotes `object_kind == 0` to `BANNER_FENCE` (100 kg).
        let (banner_kind, banner_params) =
            classify_trk_object(0, "BANNER_STAND_TEST_COL.KSH", 0, 11, &surfaces);
        assert_eq!(
            banner_kind,
            CollisionObjectKind::BreakableProp {
                prop_id: 11,
                mass_kg: 100.0,
                very_soft: false,
            }
        );
        let bp = banner_params.expect("BANNER_STAND params");
        assert!((bp.inv_inertia_diag.x - 0.01).abs() < 1e-6);
        assert_eq!(bp.sleep_delay_s, 1.0);

        // 3. `RBR!0x005267d0`: `"CONE"` substring overrides to `TRAFFIC_CONE` (5 kg, very_soft, inv_I=(1,1,1.5)).
        let (cone_kind, cone_params) = classify_trk_object(0, "RS_CONE_COL.KSH", 0, 12, &surfaces);
        assert_eq!(
            cone_kind,
            CollisionObjectKind::BreakableProp {
                prop_id: 12,
                mass_kg: 5.0,
                very_soft: true,
            }
        );
        let cp = cone_params.expect("CONE params");
        assert_eq!(cp.inv_inertia_diag, Vec3::new(1.0, 1.0, 1.5));
        assert_eq!(cp.sleep_delay_s, 0.75);
    }

    #[test]
    fn bundle4_push_sphere_out_of_triangles_and_animated_character_proxy() {
        // 1. Vertical wall triangle at x = 0 with normal (+1, 0, 0) (`RBR!0x004fe5e0`).
        let v0 = DVec3::new(0.0, -5.0, -5.0);
        let e1 = DVec3::new(0.0, 10.0, 0.0);
        let e2 = DVec3::new(0.0, 5.0, 10.0);
        let wall_tri = PropColTri {
            v0,
            e1,
            e2,
            unit_normal: e1.cross(e2).normalize(),
            exact: None,
            surface_id: 0,
            kind: CollisionObjectKind::RigidProp,
            prop_id: 1,
        };
        let mut stage = StageCollision {
            chunks: Vec::new(),
            top_bvh: Vec::new(),
            material_set: None,
            btb_bvh: None,
            props_bvh: build_prop_bvh(vec![wall_tri], 1),
            damping_volumes: Vec::new(),
            breakable_props: HashMap::new(),
            brake_wall: None,
            water_volumes: Vec::new(),
            wet_water_volumes: Vec::new(),
            wet_weather_active: false,
            surfaces: SurfaceDatabase::default(),
            dominant_surface: StageSurface::Gravel,
        };
        let (p_hit, did_hit) = stage.push_sphere_out_of_triangles(Vec3::new(0.2, 0.0, 0.0), 0.5);
        assert!(did_hit, "sphere at x=0.2, r=0.5 must collide with x=0 wall");
        assert!((p_hit.x - 0.5).abs() < 1e-4, "expected push-out to x=0.5, got {p_hit:?}");

        // Retail `0x004fe761` strictly ignores back-faces (`plane_d <= 0.0`).
        let (p_back, back_hit) = stage.push_sphere_out_of_triangles(Vec3::new(-0.2, 0.0, 0.0), 0.5);
        assert!(!back_hit, "back-face sphere at x=-0.2 must NOT be pushed further behind wall");
        assert!((p_back - Vec3::new(-0.2, 0.0, 0.0)).length() < 1e-5);

        let (p_clear, clear_hit) = stage.push_sphere_out_of_triangles(Vec3::new(0.8, 0.0, 0.0), 0.5);
        assert!(!clear_hit, "sphere at x=0.8, r=0.5 must be clear of x=0 wall");
        assert!((p_clear - Vec3::new(0.8, 0.0, 0.0)).length() < 1e-5);

        // `STAGE-B-S2-4`: grazing the bottom edge `z = -5.0` at `(0.05, 0.0, -5.45)` (`dist = 0.4528 < 0.5`):
        // Stage A over-pushes along `+X` by `0.45 m`, while Stage B applies minimal closest-point push (`~0.047 m`).
        let edge_pt = Vec3::new(0.05, 0.0, -5.45);
        let (p_edge_a, hit_a) = stage.push_sphere_out_of_triangles_with_fidelity(
            edge_pt,
            0.5,
            rbr_formats::FidelityMode::AuthenticNgp75,
        );
        let (p_edge_b, hit_b) = stage.push_sphere_out_of_triangles_with_fidelity(
            edge_pt,
            0.5,
            rbr_formats::FidelityMode::StageBEnhanced,
        );
        assert!(hit_a && hit_b);
        assert!((p_edge_a.x - 0.5).abs() < 1e-4, "Stage A must push to plane x=0.5: {p_edge_a:?}");
        assert!(
            (p_edge_b - edge_pt).length() < 0.06,
            "Stage B must apply minimal closest-point separation (<0.06 m), got {:?}",
            p_edge_b - edge_pt
        );
        assert!(
            (p_edge_b - Vec3::new(0.0, 0.0, -5.0)).length() >= 0.499,
            "Stage B pushed sphere must be clear of edge"
        );
        // Backface stays ignored in Stage B too.
        let (_, back_b) = stage.push_sphere_out_of_triangles_with_fidelity(
            Vec3::new(-0.2, 0.0, 0.0),
            0.5,
            rbr_formats::FidelityMode::StageBEnhanced,
        );
        assert!(!back_b);

        // 1b. Shipped `.col` terrain winding regression (`RBR!0x004fe733..0x004fe755`):
        // `(v2 - v0) × (v1 - v0)` must point +Z upward on >90% of `track-23_O.col` triangles,
        // push a sphere 0.2 m above the road strictly upward (+Z), and ignore a sphere below.
        let col_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps/track-23_O.col");
        if let Ok(raw) = fs::read(&col_path)
            && let Ok(col) = rbr_formats::col::ColFile::parse(&raw)
        {
            let col_stage = StageCollision::from_parts(col, None, SurfaceDatabase::default());
            let mut tris = Vec::new();
            let empty_ignored = BTreeSet::new();
            col_stage.query_aabb_triangles(
                Vec3::new(-10_000.0, -10_000.0, -10_000.0),
                Vec3::new(10_000.0, 10_000.0, 10_000.0),
                &empty_ignored,
                50_000,
                &mut tris,
            );
            let non_flat: Vec<&WorldCollisionTriangle> = tris
                .iter()
                .filter(|t| t.object_kind == CollisionObjectKind::Terrain && t.normal.z.abs() > 0.1)
                .collect();
            let up_count = non_flat.iter().filter(|t| t.normal.z > 0.0).count();
            assert!(
                !non_flat.is_empty() && (up_count as f32 / non_flat.len() as f32) > 0.90,
                "track-23_O.col terrain normals must be >90% +Z upward, got {up_count}/{}",
                non_flat.len()
            );
            if let Some(flat_tri) = non_flat.iter().find(|t| t.normal.z > 0.98) {
                let c = (flat_tri.vertices[0] + flat_tri.vertices[1] + flat_tri.vertices[2]) / 3.0;
                let above = c + Vec3::new(0.0, 0.0, 0.2);
                let (pushed_up, hit_up) = col_stage.push_sphere_out_of_triangles(above, 0.5);
                assert!(hit_up, "sphere 0.2 m above road triangle must collide");
                assert!(
                    pushed_up.z > above.z + 0.2,
                    "sphere above road must push strictly upward (+Z): {above:?} -> {pushed_up:?}"
                );
                let below = c - Vec3::new(0.0, 0.0, 0.2);
                let (pushed_dn, _hit_dn) = col_stage.push_sphere_out_of_triangles(below, 0.5);
                assert!(
                    pushed_dn.z >= below.z - 1e-4,
                    "sphere below road back-face must not be pushed further downward: {below:?} -> {pushed_dn:?}"
                );
            }
        }

        // 2. Animated character collision proxy (`0x00440980`: r=0.3 m at z=+1.0 m, spectator flag).
        let before = stage.damping_volume_count();
        stage.add_animated_character_proxy(Vec3::new(10.0, 20.0, 0.0));
        assert_eq!(stage.damping_volume_count(), before + 1);
        let hits = stage.query_damping_volumes(
            Vec3::new(10.0, 20.0, 1.0),
            Quat::IDENTITY,
            Vec3::new(0.8, 1.8, 0.6),
        );
        assert!(
            hits.iter().any(|h| h.is_spectator),
            "car overlapping animated character sphere at z=+1.0 must report spectator hit"
        );
    }

    #[test]
    fn residual_ngp_colx_override_resolver_0x1009a0f0() {
        let dir = std::env::temp_dir().join(format!(
            "rbr_colx_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        let base = dir.join("stage_test");
        let col = dir.join("stage_test.col");
        let colx = dir.join("stage_test.colx");
        fs::write(&col, b"COL").expect("write col");

        // Without .colx present, falls back to .col.
        assert_eq!(StageCollision::resolve_stage_col_path(&base, false), col);

        // With .colx present and `[NGP] XXX == 0`, selects .colx.
        fs::write(&colx, b"COLX").expect("write colx");
        assert_eq!(StageCollision::resolve_stage_col_path(&base, false), colx);

        // With `[NGP] XXX != 0` (`ngp_disable_colx = true`), ignores .colx and selects .col.
        assert_eq!(StageCollision::resolve_stage_col_path(&base, true), col);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn pre_playtest_phys_b2_btb_query_aabb_normals_point_up() {
        // DirectX LH CW floor quad in Y-up: p0=(0,0,0), p1=(0,0,10), p2=(10,0,0)
        // After Y/Z swap into RBR Physics RH Z-up (`v = (x, z, y)`):
        // v0=(0,0,0), v1=(0,10,0), v2=(10,0,0).
        // `(v2 - v0) × (v1 - v0) = (10,0,0) × (0,10,0) = (0,0,+100)` -> `+Z` up!
        let tri = BtbColTri {
            v0: Vec3::new(0.0, 0.0, 0.0),
            v1: Vec3::new(0.0, 10.0, 0.0),
            v2: Vec3::new(10.0, 0.0, 0.0),
            surface_id: 1,
        };
        let mut stage = StageCollision::from_parts(
            ColFile {
                root: ColChunk {
                    file_offset: 0,
                    version: 4,
                    kind: 3,
                    tree_path: 0,
                    vertices: Vec::new(),
                    bvh_nodes: Vec::new(),
                    triangles: Vec::new(),
                    has_brake_wall: false,
                    brake_wall: None,
                    water_volumes: Vec::new(),
                    wet_water_volumes: Vec::new(),
                },
                subchunks: Vec::new(),
            },
            None,
            SurfaceDatabase::default(),
        );
        stage.btb_bvh = Some(build_btb_bvh(vec![tri]));
        let mut out = Vec::new();
        let ignored = BTreeSet::new();
        stage.query_aabb_triangles(
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(2.0, 2.0, 2.0),
            &ignored,
            16,
            &mut out,
        );
        assert_eq!(out.len(), 1);
        assert!(
            out[0].normal.z > 0.99,
            "BTB terrain normal in query_aabb_triangles must point +Z up (got {:?})",
            out[0].normal
        );
        // Push-out for a chase camera slightly above the BTB road must stay above ground (+Z),
        // not get pushed underground (-Z).
        let (pushed, _) = stage.push_sphere_out_of_triangles(Vec3::new(2.0, 2.0, 0.15), 0.35);
        assert!(
            pushed.z >= 0.34,
            "BTB camera push-out must stay above road (+Z), got {pushed:?}"
        );
    }
}
