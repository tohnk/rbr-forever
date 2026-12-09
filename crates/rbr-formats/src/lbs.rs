//! `.lbs` / `.lb2` chunked stage geometry & metadata container parser.
//!
//! Independently derived from `HedgeHog3D.dll`:
//! - `0x10052220` (master `.lbs` chunk switch)
//! - `0x100553b0` (`GeomBlocks (1,0)` + 9 vertex-stream readers `0x1005f1e0`..`0x1005fd60`)
//! - `0x10034e60` + `0x10085400` (`RenderChunk` 112-byte header & `DrawIndexedPrimitive` mapping)
//! - `0x101d8340` (`D3DVERTEXELEMENT9` vertex declaration table for all 9 GeomBlock + ObjectBlock + VO/IO formats)
//! - `0x100569f0` / `0x10056150` (`ObjectBlocks (1,1)`)
//! - `0x10058820` / `0x10058a90` (`VisibleObjects (1,3)` superbowl / horizon scenery)
//! - `0x10057fd0` / `0x10058170` (`InteractiveObjects (1,6)` instanced stage props)
//!
//! Top-level framing matches `.trk`:
//! - `header_size: u32` (`8`)
//! - `chunk_type: u32`
//! - `chunk_id: u32`
//! - `payload_size: u32`
//! - `payload: [u8; payload_size]`
//!
//! Supports NGP's split `.lbs` + `.lb2` layout (documented in `ReadMe.NGP.txt`, where
//! `splitlbs.exe` moves large visible/geom/object chunks into a sibling `.lb2` file).

use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::Path;

use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

/// Exact byte strides of the 9 `GeomBlocks` vertex streams (`HedgeHog3D.dll!0x1005f1e0`..`0x1005fd60`).
///
/// Provenance: hedgehog3d_dll:0x1005f1e0
pub const GEOM_STREAM_STRIDES: [usize; 9] = [16, 24, 48, 36, 60, 32, 56, 44, 68];

/// Known `.lbs` / `.lb2` chunk `(type, id)` classifications observed across vanilla & RSF stages.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LbsChunkKind {
    /// `(9, 9)`: Wallaby exporter metadata string (e.g. `"Map built by Wallaby 0.2.9"`).
    ExporterInfo,
    /// `(2, 0x0b)`: 88-byte track header / start-location block.
    TrackHeader,
    /// `(2, 0x0c)`: driveline points (`HedgeHog3D.dll` chunk `(2, 12)`).
    DrivelinePoints,
    /// `(2, 0x0d)`: driveline spline (`u32 count` + `count * 28` bytes: `pos, tangent, distance`).
    Driveline,
    /// `(0, 0x17)`: texture descriptor table (`u32 count` + `[u32; 4] flags` + `cstr name`).
    Textures,
    /// `(2, 0x0a)`: camera / visibility metadata.
    VisibilityMeta,
    /// `(1, 0x02)`: cloud dome meshes (`HedgeHog3D.dll!0x10058a90`).
    Clouds,
    /// `(1, 0x04)`: clipping planes (`HedgeHog3D.dll` chunk `(1, 4)`).
    ClipPlanes,
    /// `(1, 0x03)`: visible object definitions (superbowl / distant horizon meshes).
    VisibleObjects,
    /// `(1, 0x06)`: interactive / dynamic object definitions (signs, gantries, barriers).
    InteractiveObjects,
    /// `(1, 0x07)`: planar reflection surface faces (`HedgeHog3D.dll!0x100578d0`).
    Reflection,
    /// `(1, 0x08)`: water surface faces (`HedgeHog3D.dll!0x10057080`).
    Water,
    /// `(1, 0x00)`: terrain & road geometry blocks (9 vertex stream formats + 112-byte RenderChunks).
    GeomBlocks,
    /// `(1, 0x01)`: trackside foliage & static object geometry blocks (with sway vectors).
    ObjectBlocks,
    /// `(2, 0x0f)`: object groups.
    ObjectGroups,
    /// `(2, 0x0e)`: animations / placements.
    Placements,
    /// `(2, 0x10)`: extra track parameters.
    TrackParams,
    /// `(2, 0x12)`: per-GeomBlock culling OBBs (`GeomBlock_count × 60 B`; loaded by
    /// `HedgeHog3D.dll!0x10051eb0`, unread at runtime).
    BlockCullingObbs,
    /// Unclassified `(type, id)`.
    Unknown(u32, u32),
}

impl LbsChunkKind {
    #[must_use]
    pub const fn from_pair(chunk_type: u32, chunk_id: u32) -> Self {
        match (chunk_type, chunk_id) {
            (9, 0x09) => Self::ExporterInfo,
            (2, 0x0b) => Self::TrackHeader,
            (2, 0x0c) => Self::DrivelinePoints,
            (2, 0x0d) => Self::Driveline,
            (0, 0x17) => Self::Textures,
            (2, 0x0a) => Self::VisibilityMeta,
            (1, 0x02) => Self::Clouds,
            (1, 0x04) => Self::ClipPlanes,
            (1, 0x03) => Self::VisibleObjects,
            (1, 0x06) => Self::InteractiveObjects,
            (1, 0x07) => Self::Reflection,
            (1, 0x08) => Self::Water,
            (1, 0x00) => Self::GeomBlocks,
            (1, 0x01) => Self::ObjectBlocks,
            (2, 0x0f) => Self::ObjectGroups,
            (2, 0x0e) => Self::Placements,
            (2, 0x10) => Self::TrackParams,
            (2, 0x12) => Self::BlockCullingObbs,
            _ => Self::Unknown(chunk_type, chunk_id),
        }
    }
}

/// Chunk directory entry in an `.lbs` / `.lb2` file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LbsChunkIndex {
    pub kind: LbsChunkKind,
    pub chunk_type: u32,
    pub chunk_id: u32,
    pub payload_offset: usize,
    pub payload_size: usize,
}

/// One driveline point from `.lbs` chunk `(2, 0x0d)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsDrivelinePoint {
    pub position: [f32; 3],
    pub tangent: [f32; 3],
    pub distance: f32,
}

/// One texture reference from `.lbs` chunk `(0, 0x17)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LbsTextureRef {
    /// `[mip_or_type, unk1, unk2, has_alpha_flag]`
    pub flags: [u32; 4],
    pub filename: String,
}

impl LbsTextureRef {
    /// Returns `true` if the texture entry is marked transparent/alpha-tested in `.lbs` (`flags[3] != 0`).
    #[must_use]
    pub const fn is_transparent(&self) -> bool {
        self.flags[3] != 0
    }
}

/// UV sampler address mode decoded from `.lbs` `flags2` (`HedgeHog3D.dll!0x10050d10..0x10050d96`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LbsUvAddressMode {
    #[default]
    Repeat,
    Mirror,
    Clamp,
}

/// Decodes `(two_sided, address_u, address_v)` from an `.lbs` `ObjectBlocks`/`SimpleMesh` `flags2`
/// word (`HedgeHog3D.dll!0x10050d10..0x10050d96`).
///
/// Provenance: hedgehog3d_dll:0x10050d10
#[inline]
#[must_use]
pub const fn decode_lbs_flags2(flags2: u32) -> (bool, LbsUvAddressMode, LbsUvAddressMode) {
    let two_sided = (flags2 & 0x01) != 0;
    let addr_u = if (flags2 & 0x10) != 0 {
        LbsUvAddressMode::Clamp
    } else if (flags2 & 0x40) != 0 {
        LbsUvAddressMode::Mirror
    } else {
        LbsUvAddressMode::Repeat
    };
    let addr_v = if (flags2 & 0x20) != 0 {
        LbsUvAddressMode::Clamp
    } else if (flags2 & 0x80) != 0 {
        LbsUvAddressMode::Mirror
    } else {
        LbsUvAddressMode::Repeat
    };
    (two_sided, addr_u, addr_v)
}

/// Unified decoded vertex shared across `GeomBlocks`, `ObjectBlocks`, `VisibleObjects`,
/// `Clouds`, `Water`, `Reflection`, and `InteractiveObjects`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Packed `D3DCOLOR` (`0xAARRGGBB` little-endian `B, G, R, A` in memory).
    pub color_bgra: u32,
    pub uv0: [f32; 2],
    pub uv1: [f32; 2],
    pub uv_spec: [f32; 2],
    pub spec_strength: f32,
    pub uv_shadow: [f32; 2],
    pub shadow_strength: f32,
    /// Foliage sway `[amplitude, frequency, phase]` from `ObjectBlocks` streams (`flags & 0x04`).
    pub sway: [f32; 3],
    pub has_normal: bool,
    pub has_uv1: bool,
    pub has_specular: bool,
    pub has_sway: bool,
}

impl LbsVertex {
    /// Converts `D3DCOLOR` (`0xAARRGGBB`) to normalized `[r, g, b, a]` in `0.0..=1.0`.
    #[must_use]
    pub fn color_rgba_f32(&self) -> [f32; 4] {
        let [b, g, r, a] = self.color_bgra.to_le_bytes();
        [
            f32::from(r) / 255.0,
            f32::from(g) / 255.0,
            f32::from(b) / 255.0,
            f32::from(a) / 255.0,
        ]
    }
}

/// One of the 9 vertex/index buffer pairs inside a `GeomBlock`.
#[derive(Debug, Clone)]
pub struct LbsGeomStream {
    pub stream_type: u8,
    pub indices: Vec<u16>,
    pub vertices: Vec<LbsVertex>,
}

/// Decoded 112-byte (`0x70`) `RenderChunk` header from `GeomBlocks (1, 0)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsRenderChunk {
    /// Selects which of the parent `GeomBlock`'s 9 vertex/index streams (`0..=8`) this chunk draws.
    pub buffer_type: u8,
    pub vs_id: u32,
    pub ps_id: u32,
    pub start_index: u32,
    pub prim_count: u32,
    pub num_vertices: u32,
    pub min_vertex_index: u32,
    pub center: [f32; 3],
    pub half_extents: [f32; 3],
    pub has_shadow: bool,
    pub shadow_tex_idx: i32,
    pub has_specular: bool,
    pub spec_tex_idx: i32,
    pub num_textures: u32,
    pub tex_idx0: i32,
    pub tex_idx1: i32,
    pub is_animated: bool,
    /// Texture 0 UV scroll rates `[du0, dv0]` (units/s) from `RenderChunk` `raw[0x54..0x5c]`
    /// (`HedgeHog3D.dll!0x10035013..0x10035112`, `RL*Anim.vso` `c85.yz`).
    pub uv0_scroll: [f32; 2],
    /// Texture 1 UV scroll rates `[du1, dv1]` (units/s) from `RenderChunk` `raw[0x5c..0x64]`
    /// (`RLDoubleTexture*Anim.vso` `c86.yz`).
    pub uv1_scroll: [f32; 2],
    /// Specular texture UV scroll rates `[du_spec, dv_spec]` (units/s) from `RenderChunk`
    /// `raw[0x64..0x6c]` (`RL*Specular*Anim.vso` `c87.yz`).
    pub uv_spec_scroll: [f32; 2],
    /// `1` = near/detail pass, `2` = always-drawn/alpha pass, `3` = far/LOD pass.
    pub lod_group: u8,
}

/// One terrain/road spatial block from `GeomBlocks (1, 0)`.
#[derive(Debug, Clone)]
pub struct LbsGeomBlock {
    pub streams: [Option<LbsGeomStream>; 9],
    pub render_chunks: Vec<LbsRenderChunk>,
    pub center: [f32; 3],
    pub half_extents: [f32; 3],
}

/// One static/foliage object mesh inside an `ObjectBlocks (1, 1)` cell.
#[derive(Debug, Clone)]
pub struct LbsObjectMesh {
    /// `0` = first list (typically opaque), `1` = second list (typically foliage/transparent).
    pub list_index: u8,
    pub flags: u32,
    pub flags2: u32,
    pub tex_idx0: Option<i32>,
    pub tex_idx1: Option<i32>,
    pub is_compressed: bool,
    pub indices: Vec<u16>,
    pub vertices: Vec<LbsVertex>,
    pub center: [f32; 3],
    pub half_extents: [f32; 3],
}

impl LbsObjectMesh {
    /// Returns `true` if `flags2 & 0x01 != 0` (`D3DCULL_NONE` two-sided rendering per
    /// `HedgeHog3D.dll!0x10050d10..0x10050d96`).
    #[must_use]
    pub const fn is_two_sided(&self) -> bool {
        (self.flags2 & 0x01) != 0
    }

    #[must_use]
    pub const fn uv_address_u(&self) -> LbsUvAddressMode {
        decode_lbs_flags2(self.flags2).1
    }

    #[must_use]
    pub const fn uv_address_v(&self) -> LbsUvAddressMode {
        decode_lbs_flags2(self.flags2).2
    }
}

/// Simple textured mesh used by `VisibleObjects (1, 3)`, `Clouds (1, 2)`, and `InteractiveObjects (1, 6)`.
#[derive(Debug, Clone)]
pub struct LbsSimpleMesh {
    pub center_pos: [f32; 3],
    pub flags: u32,
    pub flags2: u32,
    pub tex_idx0: Option<i32>,
    pub tex_idx1: Option<i32>,
    pub indices: Vec<u16>,
    pub vertices: Vec<LbsVertex>,
}

/// One texture slot + optional UV-scroll rate (`flags & 0x80`) on a Water `(1, 8)` or
/// Reflection `(1, 7)` surface item (`HedgeHog3D.dll!0x10057080` / `0x100578d0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsSurfaceTexture {
    pub tex_idx: i32,
    pub uv_scroll: Option<[f32; 2]>,
}

/// One renderable mesh inside a Water `(1, 8)` or Reflection `(1, 7)` face.
#[derive(Debug, Clone)]
pub struct LbsSurfaceMesh {
    pub flags: u32,
    pub flags2: u32,
    pub tex0: Option<LbsSurfaceTexture>,
    pub tex1: Option<LbsSurfaceTexture>,
    pub tex2: Option<LbsSurfaceTexture>,
    pub indices: Vec<u16>,
    pub vertices: Vec<LbsVertex>,
}

/// One named Water `(1, 8)` or Reflection `(1, 7)` surface group (e.g. `"RIVER"`).
#[derive(Debug, Clone)]
pub struct LbsSurfaceFace {
    pub name: String,
    pub meshes: Vec<LbsSurfaceMesh>,
}

/// Superbowl / distant horizon object from `VisibleObjects (1, 3)`.
#[derive(Debug, Clone, Default)]
pub struct LbsVisibleObject {
    pub name: String,
    pub meshes: Vec<LbsSimpleMesh>,
}

/// One placement instance of an `InteractiveObjects (1, 6)` prop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsPropInstance {
    pub id: u32,
    /// Raw 4×4 `D3DMATRIX` stored row-major (row 3 holds `[tx, ty, tz, 1.0]`).
    pub d3d_matrix: [[f32; 4]; 4],
}

impl LbsPropInstance {
    /// Converts the row-vector `D3DMATRIX` into a column-major matrix (`cols[col][row]`)
    /// where `cols[3]` is the translation vector `[tx, ty, tz, 1.0]`.
    #[must_use]
    pub const fn to_col_major_mat4(&self) -> [[f32; 4]; 4] {
        // In D3D9 row-vector convention, p' = p * M_d3d, so M_col = M_d3d^T.
        // Because `d3d_matrix[row][col]` is stored in memory identically to `cols[row][col]`
        // (i.e. `d3d_matrix[3]` is `[tx, ty, tz, 1.0]`), the memory layout IS ALREADY column-major
        // for `M_d3d^T`!
        self.d3d_matrix
    }
}

/// One instanced stage prop definition from `InteractiveObjects (1, 6)`.
#[derive(Debug, Clone)]
pub struct LbsInteractiveObject {
    pub name: String,
    pub kind_byte: u8,
    pub meshes: Vec<LbsSimpleMesh>,
    pub instances: Vec<LbsPropInstance>,
}

/// Decoded `.lbs` chunk `(1, 4)` `ClipPlanes` (`HedgeHog3D.dll!0x100590b0`, `0x10028c80`,
/// `0x10028ed0`): depth-only occlusion geometry drawn right after `SuperBowl` and before
/// `Reflection` & `Terrain` (Pass 1: `two_sided_indices` with `D3DCULL_NONE`; Pass 2:
/// `one_sided_indices` with `D3DCULL_CCW`).
///
/// Provenance: hedgehog3d_dll:0x100590b0, hedgehog3d_dll:0x10028c80, hedgehog3d_dll:0x10028ed0
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LbsClipPlanes {
    /// First triangle index list in chunk (`count_a * 3`, `D3DCULL_CCW` backface-culled).
    pub one_sided_indices: Vec<u16>,
    /// Second triangle index list in chunk (`count_b * 3`, `D3DCULL_NONE` two-sided).
    pub two_sided_indices: Vec<u16>,
    /// Shared stage LH Y-up XYZ vertices in meters.
    pub vertices: Vec<[f32; 3]>,
}

/// One spatial visibility cell AABB from `.lbs` chunk `(2, 0x0a)` `VisibilityMeta`
/// (`HedgeHog3D.dll!0x10056d90` -> `0x10024820`, `9..=361` cells across `86/86` stages).
///
/// Provenance: hedgehog3d_dll:0x10056d90, hedgehog3d_dll:0x10024820
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsVisibilityAabb {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

/// Global stage bounding box from `.lbs` chunk `(2, 0x10)` `TrackParams`
/// (`HedgeHog3D.dll!0x100597c0`, exact `24` bytes across `86/86` stages).
///
/// Provenance: hedgehog3d_dll:0x100597c0
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsTrackParams {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

/// Full decoded stage geometry from an `.lbs` (and optional `.lb2`) stage container.
#[derive(Debug, Clone, Default)]
pub struct LbsStageGeometry {
    pub header: LbsFile,
    pub geom_blocks: Vec<LbsGeomBlock>,
    pub object_meshes: Vec<LbsObjectMesh>,
    pub visible_objects: Option<LbsVisibleObject>,
    pub clouds: Vec<LbsVisibleObject>,
    pub water_faces: Vec<LbsSurfaceFace>,
    pub reflection_faces: Vec<LbsSurfaceFace>,
    pub interactive_objects: Vec<LbsInteractiveObject>,
    pub clip_planes: Option<LbsClipPlanes>,
    pub visibility_aabbs: Vec<LbsVisibilityAabb>,
    pub track_params: Option<LbsTrackParams>,
}

impl LbsStageGeometry {
    /// Parses full stage metadata AND all renderable geometry chunks from `.lbs` bytes.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        out.parse_into(data)?;
        Ok(out)
    }

    /// Parses a split `.lbs` + `.lb2` pair into a single [`LbsStageGeometry`].
    pub fn parse_split(lbs_data: &[u8], lb2_data: &[u8]) -> Result<Self> {
        let mut out = Self::parse(lbs_data)?;
        out.parse_into(lb2_data)?;
        Ok(out)
    }

    fn parse_into(&mut self, data: &[u8]) -> Result<()> {
        let start_chunk_idx = self.header.chunks.len();
        self.header.parse_into(data)?;
        let new_chunks = self.header.chunks[start_chunk_idx..].to_vec();
        for chunk in new_chunks {
            let payload = &data[chunk.payload_offset..chunk.payload_offset + chunk.payload_size];
            match chunk.kind {
                LbsChunkKind::GeomBlocks => {
                    self.geom_blocks.extend(parse_geom_blocks_chunk(payload)?);
                }
                LbsChunkKind::ObjectBlocks => {
                    self.object_meshes
                        .extend(parse_object_blocks_chunk(payload)?);
                }
                LbsChunkKind::VisibleObjects => {
                    self.visible_objects = Some(parse_visible_objects_chunk(payload)?);
                }
                LbsChunkKind::Clouds => {
                    self.clouds.push(parse_clouds_chunk(payload)?);
                }
                LbsChunkKind::Water => {
                    self.water_faces.extend(parse_surface_faces_chunk(payload)?);
                }
                LbsChunkKind::Reflection => {
                    self.reflection_faces
                        .extend(parse_surface_faces_chunk(payload)?);
                }
                LbsChunkKind::InteractiveObjects => {
                    self.interactive_objects
                        .extend(parse_interactive_objects_chunk(payload)?);
                }
                LbsChunkKind::ClipPlanes => {
                    self.clip_planes = Some(parse_clip_planes_chunk(payload)?);
                }
                LbsChunkKind::VisibilityMeta => {
                    self.visibility_aabbs = parse_visibility_meta_chunk(payload)?;
                }
                LbsChunkKind::TrackParams => {
                    self.track_params = Some(parse_track_params_chunk(payload)?);
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Returns total triangle count across `GeomBlocks` (active RenderChunks), `ObjectBlocks`,
    /// `VisibleObjects`, and instanced `InteractiveObjects`.
    #[must_use]
    pub fn total_triangles(&self) -> usize {
        let gb: usize = self
            .geom_blocks
            .iter()
            .flat_map(|b| &b.render_chunks)
            .map(|rc| rc.prim_count as usize)
            .sum();
        let ob: usize = self.object_meshes.iter().map(|m| m.indices.len() / 3).sum();
        let vo: usize = self
            .visible_objects
            .as_ref()
            .map_or(0, |v| v.meshes.iter().map(|m| m.indices.len() / 3).sum());
        let io: usize = self
            .interactive_objects
            .iter()
            .map(|o| {
                let tris: usize = o.meshes.iter().map(|m| m.indices.len() / 3).sum();
                tris * o.instances.len()
            })
            .sum();
        gb + ob + vo + io
    }
}

/// Stage start-line pose from `.lbs` chunk `(2, 0x0b)` (88 bytes, Y-up render coordinates).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LbsStartLocation {
    /// Start position in Y-up render coordinates (`vals[16..19]`).
    pub position: [f32; 3],
    /// Full 3D Euler/axis-angle rotation `[pitch, yaw, roll]` (`vals[19..22]`).
    pub rotation: [f32; 3],
    /// Heading yaw in radians (`vals[20]`; forward vector = `[yaw.sin(), 0.0, yaw.cos()]`).
    pub yaw_rad: f32,
}

/// One authored trackside animated character/hazard placement from `.lbs` chunk `(2, 0x0e)`
/// (`HedgeHog3D.dll!0x10059230`, verified across all 88 shipped `.lbs` stages — 7,041 placements).
///
/// Provenance: hedgehog3d_dll:0x10059230
#[derive(Debug, Clone, PartialEq)]
pub struct LbsAnimatedPlacement {
    pub name: String,
    pub node_id: u32,
    pub flags: u32,
    pub group_id: u32,
    /// Relative script path (e.g. `"MAPS/GENERIC OBJECTS/SCRIPTS/LOAD_MARSHAL_WALK.LUA"`).
    pub load_script: String,
    /// Relative run state-machine script (e.g. `"MAPS/GENERIC OBJECTS/SCRIPTS/RUN_THREESTATE.LUA"`).
    pub run_script: String,
    /// World placement position `[x, y, z]` in HedgeHog3D Y-up render space.
    pub position: [f32; 3],
    /// Euler orientation `[pitch, yaw, roll]` in degrees.
    pub euler_deg: [f32; 3],
    /// Local scale `[sx, sy, sz]` (typically `[1.0, 1.0, 1.0]`).
    pub scale: [f32; 3],
    /// World-space bounding box minimum `[x, y, z]`.
    pub bounds_min: [f32; 3],
    /// World-space bounding box extents `[dx, dy, dz]`.
    pub bounds_size: [f32; 3],
    /// Baked ambient vertex tint in `0xAARRGGBB` (`D3DCOLOR`) format.
    pub ambient_argb: u32,
}

impl LbsAnimatedPlacement {
    /// Returns the lowercased basename of `load_script` (e.g. `"load_marshal_walk.lua"`).
    #[must_use]
    pub fn load_script_basename(&self) -> String {
        self.load_script
            .replace('\\', "/")
            .rsplit('/')
            .next()
            .unwrap_or("")
            .to_ascii_lowercase()
    }

    /// Returns the lowercased basename of `run_script` (e.g. `"run_threestate.lua"`).
    #[must_use]
    pub fn run_script_basename(&self) -> String {
        self.run_script
            .replace('\\', "/")
            .rsplit('/')
            .next()
            .unwrap_or("")
            .to_ascii_lowercase()
    }

    /// Converts `ambient_argb` (`0xAARRGGBB`) into normalized `[r, g, b, a]` in `0.0..=1.0`.
    #[must_use]
    pub fn ambient_rgba_f32(&self) -> [f32; 4] {
        let r = ((self.ambient_argb >> 16) & 0xff) as f32 / 255.0;
        let g = ((self.ambient_argb >> 8) & 0xff) as f32 / 255.0;
        let b = (self.ambient_argb & 0xff) as f32 / 255.0;
        let a = ((self.ambient_argb >> 24) & 0xff) as f32 / 255.0;
        [r, g, b, a]
    }
}

/// One authored trackside animation group from `.lbs` chunk `(2, 0x0f)`
/// (`HedgeHog3D.dll!0x10059690`, verified across all 88 shipped `.lbs` stages — 1,525 groups).
///
/// Provenance: hedgehog3d_dll:0x10059690
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LbsAnimationGroup {
    pub name: String,
    pub group_id: u32,
    pub min_active: u32,
    pub max_active: u32,
}

/// Complete parsed `.lbs` container (with decoded metadata chunks + byte ranges for heavy geometry chunks).
#[derive(Debug, Clone, Default)]
pub struct LbsFile {
    pub chunks: Vec<LbsChunkIndex>,
    pub exporter_info: Option<String>,
    pub start_location: Option<LbsStartLocation>,
    pub textures: Vec<LbsTextureRef>,
    pub driveline: Vec<LbsDrivelinePoint>,
    pub animated_placements: Vec<LbsAnimatedPlacement>,
    pub animation_groups: Vec<LbsAnimationGroup>,
}

impl LbsFile {
    /// Parses an `.lbs` (or `.lb2`) byte buffer, verifying exact framing through EOF.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        out.parse_into(data)?;
        Ok(out)
    }

    /// Parses a split `.lbs` + `.lb2` pair (NGP `splitlbs.exe` format) into a single [`LbsFile`].
    pub fn parse_split(lbs_data: &[u8], lb2_data: &[u8]) -> Result<Self> {
        let mut out = Self::parse(lbs_data)?;
        out.parse_into(lb2_data)?;
        Ok(out)
    }

    /// Streams chunk headers from an `.lbs` file on disk and decodes ONLY chunk `(2, 0x0d)`
    /// (`LbsChunkKind::Driveline`), skipping multi-megabyte geometry chunks via `Seek`.
    pub fn read_driveline_from_file(path: &Path) -> Result<Vec<LbsDrivelinePoint>> {
        const MAX_HDR_SIZE: usize = 1024;
        const MAX_DRIVELINE_PAYLOAD: usize = 16 * 1024 * 1024;

        let file = File::open(path)?;
        let file_len = file.metadata()?.len();
        let mut reader = BufReader::with_capacity(16 * 1024, file);
        let mut pos: u64 = 0;

        while pos < file_len {
            if file_len - pos < 4 {
                return Err(FormatError::UnexpectedEof {
                    offset: pos as usize,
                    needed: 4,
                    available: (file_len - pos) as usize,
                });
            }
            let mut u32_buf = [0u8; 4];
            reader.read_exact(&mut u32_buf)?;
            let hdr_size = u32::from_le_bytes(u32_buf) as usize;
            pos += 4;

            if !(8..=MAX_HDR_SIZE).contains(&hdr_size)
                || (hdr_size as u64) + 4 > file_len.saturating_sub(pos)
            {
                return Err(FormatError::InvalidData {
                    context: "lbs",
                    detail: format!(
                        "invalid chunk header size {hdr_size} at offset {:#x}",
                        pos - 4
                    ),
                });
            }

            let mut pair_buf = [0u8; 8];
            reader.read_exact(&mut pair_buf)?;
            let chunk_type = u32::from_le_bytes([
                pair_buf[0],
                pair_buf[1],
                pair_buf[2],
                pair_buf[3],
            ]);
            let chunk_id = u32::from_le_bytes([
                pair_buf[4],
                pair_buf[5],
                pair_buf[6],
                pair_buf[7],
            ]);
            if hdr_size > 8 {
                reader.seek(SeekFrom::Current((hdr_size - 8) as i64))?;
            }
            pos += hdr_size as u64;

            reader.read_exact(&mut u32_buf)?;
            let payload_size = u32::from_le_bytes(u32_buf) as usize;
            pos += 4;

            if (payload_size as u64) > file_len.saturating_sub(pos) {
                return Err(FormatError::UnexpectedEof {
                    offset: pos as usize,
                    needed: payload_size,
                    available: file_len.saturating_sub(pos) as usize,
                });
            }

            if LbsChunkKind::from_pair(chunk_type, chunk_id) == LbsChunkKind::Driveline {
                if payload_size > MAX_DRIVELINE_PAYLOAD {
                    return Err(FormatError::InvalidData {
                        context: "lbs.driveline",
                        detail: format!("implausible driveline chunk size {payload_size}"),
                    });
                }
                let mut payload = vec![0u8; payload_size];
                reader.read_exact(&mut payload)?;
                return parse_driveline_chunk(&payload);
            }

            reader.seek(SeekFrom::Current(payload_size as i64))?;
            pos += payload_size as u64;
        }

        Ok(Vec::new())
    }

    fn parse_into(&mut self, data: &[u8]) -> Result<()> {
        let mut r = Reader::new(data);
        while !r.is_eof() {
            let hdr_size = r.read_u32()? as usize;
            if hdr_size < 8 || hdr_size > r.remaining() {
                return Err(FormatError::InvalidData {
                    context: "lbs",
                    detail: format!(
                        "invalid chunk header size {hdr_size} at offset {:#x}",
                        r.pos() - 4
                    ),
                });
            }
            let hdr_bytes = r.read_bytes(hdr_size)?;
            let mut hr = Reader::new(hdr_bytes);
            let chunk_type = hr.read_u32()?;
            let chunk_id = hr.read_u32()?;
            let payload_size = r.read_u32()? as usize;
            let payload_offset = r.pos();
            let payload = r.read_bytes(payload_size)?;

            let kind = LbsChunkKind::from_pair(chunk_type, chunk_id);
            self.chunks.push(LbsChunkIndex {
                kind,
                chunk_type,
                chunk_id,
                payload_offset,
                payload_size,
            });

            match kind {
                LbsChunkKind::ExporterInfo => {
                    let trimmed = payload
                        .iter()
                        .position(|&b| b == 0)
                        .map_or(payload, |end| &payload[..end]);
                    self.exporter_info = Some(decode_latin1(trimmed));
                }
                LbsChunkKind::TrackHeader => {
                    if payload.len() >= 88 {
                        let mut sr = Reader::new(payload);
                        sr.seek(64)?; // vals[16..19] = Y-up start position, vals[19..22] = rotation
                        let position = sr.read_vec3()?;
                        let rotation = sr.read_vec3()?;
                        let yaw_rad = rotation[1];
                        if position.iter().all(|v| v.is_finite())
                            && rotation.iter().all(|v| v.is_finite())
                        {
                            self.start_location = Some(LbsStartLocation {
                                position,
                                rotation,
                                yaw_rad,
                            });
                        }
                    }
                }
                LbsChunkKind::Textures => {
                    self.textures = parse_textures_chunk(payload)?;
                }
                LbsChunkKind::Driveline => {
                    self.driveline = parse_driveline_chunk(payload)?;
                }
                LbsChunkKind::Placements => {
                    self.animated_placements = parse_animated_placements_chunk(payload)?;
                }
                LbsChunkKind::ObjectGroups => {
                    self.animation_groups = parse_animation_groups_chunk(payload)?;
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Returns total payload bytes held in `GeomBlocks` + `ObjectBlocks`.
    #[must_use]
    pub fn geometry_bytes(&self) -> usize {
        self.chunks
            .iter()
            .filter(|c| matches!(c.kind, LbsChunkKind::GeomBlocks | LbsChunkKind::ObjectBlocks))
            .map(|c| c.payload_size)
            .sum()
    }
}

fn parse_textures_chunk(payload: &[u8]) -> Result<Vec<LbsTextureRef>> {
    let mut r = Reader::new(payload);
    let count = r.read_u32()? as usize;
    if count > 16_384 {
        return Err(FormatError::InvalidData {
            context: "lbs.textures",
            detail: format!("implausible texture count: {count}"),
        });
    }
    // Minimum record size: 4 * u32 flags (16 B) + 1 B NUL terminator = 17 B.
    let mut out = Vec::with_capacity(count.min(r.remaining() / 17));
    for _ in 0..count {
        let flags = [r.read_u32()?, r.read_u32()?, r.read_u32()?, r.read_u32()?];
        let filename = r.read_cstr()?;
        out.push(LbsTextureRef { flags, filename });
    }
    Ok(out)
}

fn parse_driveline_chunk(payload: &[u8]) -> Result<Vec<LbsDrivelinePoint>> {
    let mut r = Reader::new(payload);
    let count = r.read_u32()? as usize;
    let needed = count.checked_mul(28).ok_or_else(|| FormatError::InvalidData {
        context: "lbs.driveline",
        detail: format!("overflowing driveline count: {count}"),
    })?;
    if needed > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed,
            available: r.remaining(),
        });
    }
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let position = r.read_vec3()?;
        let tangent = r.read_vec3()?;
        let distance = r.read_f32()?;
        out.push(LbsDrivelinePoint {
            position,
            tangent,
            distance,
        });
    }
    Ok(out)
}

/// Parses `.lbs` chunk `(2, 0x0e)` animated character/hazard placements (`HedgeHog3D.dll!0x10059230`).
///
/// Provenance: hedgehog3d_dll:0x10059230
fn parse_animated_placements_chunk(payload: &[u8]) -> Result<Vec<LbsAnimatedPlacement>> {
    let mut r = Reader::new(payload);
    if r.remaining() < 4 {
        return Ok(Vec::new());
    }
    let count = r.read_u32()? as usize;
    if count > 16_384 {
        return Err(FormatError::InvalidData {
            context: "lbs.placements",
            detail: format!("implausible animated placement count: {count}"),
        });
    }
    // Minimum record size: 3 cstrs (3 B) + 4 u32s (16 B) + 5 vec3s (60 B) = 79 B.
    let mut out = Vec::with_capacity(count.min(r.remaining() / 79));
    for _ in 0..count {
        let name = r.read_cstr()?;
        let node_id = r.read_u32()?;
        let flags = r.read_u32()?;
        let group_id = r.read_u32()?;
        let load_script = r.read_cstr()?;
        let run_script = r.read_cstr()?;
        let position = r.read_vec3()?;
        let euler_deg = r.read_vec3()?;
        let scale = r.read_vec3()?;
        let bounds_min = r.read_vec3()?;
        let bounds_size = r.read_vec3()?;
        let ambient_argb = r.read_u32()?;
        out.push(LbsAnimatedPlacement {
            name,
            node_id,
            flags,
            group_id,
            load_script,
            run_script,
            position,
            euler_deg,
            scale,
            bounds_min,
            bounds_size,
            ambient_argb,
        });
    }
    Ok(out)
}

/// Parses `.lbs` chunk `(2, 0x0f)` animation trigger groups (`HedgeHog3D.dll!0x10059690`).
///
/// Provenance: hedgehog3d_dll:0x10059690
fn parse_animation_groups_chunk(payload: &[u8]) -> Result<Vec<LbsAnimationGroup>> {
    let mut r = Reader::new(payload);
    if r.remaining() < 4 {
        return Ok(Vec::new());
    }
    let count = r.read_u32()? as usize;
    if count > 16_384 {
        return Err(FormatError::InvalidData {
            context: "lbs.animation_groups",
            detail: format!("implausible animation group count: {count}"),
        });
    }
    // Minimum record size: 1 cstr (1 B) + 3 u32s (12 B) = 13 B.
    let mut out = Vec::with_capacity(count.min(r.remaining() / 13));
    for _ in 0..count {
        let name = r.read_cstr()?;
        let group_id = r.read_u32()?;
        let min_active = r.read_u32()?;
        let max_active = r.read_u32()?;
        out.push(LbsAnimationGroup {
            name,
            group_id,
            min_active,
            max_active,
        });
    }
    Ok(out)
}

fn read_u16_indices(r: &mut Reader<'_>, count: usize) -> Result<Vec<u16>> {
    let need = count.checked_mul(2).ok_or_else(|| FormatError::InvalidData {
        context: "lbs.indices",
        detail: format!("overflowing index count: {count}"),
    })?;
    if need > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: need,
            available: r.remaining(),
        });
    }
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(r.read_u16()?);
    }
    Ok(out)
}

fn read_geom_vertex(r: &mut Reader<'_>, stream_type: u8) -> Result<LbsVertex> {
    let position = r.read_vec3()?;
    match stream_type {
        // 0: 16B — pos, color
        0 => {
            let color_bgra = r.read_u32()?;
            Ok(LbsVertex {
                position,
                normal: [0.0, 1.0, 0.0],
                color_bgra,
                uv0: [0.0, 0.0],
                uv1: [0.0, 0.0],
                uv_spec: [0.0, 0.0],
                spec_strength: 0.0,
                uv_shadow: [0.0, 0.0],
                shadow_strength: 0.0,
                sway: [0.0, 0.0, 0.0],
                has_normal: false,
                has_uv1: false,
                has_specular: false,
                has_sway: false,
            })
        }
        // 1: 24B — pos, color, uv0
        1 => {
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            Ok(LbsVertex {
                position,
                normal: [0.0, 1.0, 0.0],
                color_bgra,
                uv0,
                uv1: [0.0, 0.0],
                uv_spec: [0.0, 0.0],
                spec_strength: 0.0,
                uv_shadow: [0.0, 0.0],
                shadow_strength: 0.0,
                sway: [0.0, 0.0, 0.0],
                has_normal: false,
                has_uv1: false,
                has_specular: false,
                has_sway: false,
            })
        }
        // 2: 48B — pos, normal, color, uv0, uv_spec, spec_str
        2 => {
            let normal = r.read_vec3()?;
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv_spec = [r.read_f32()?, r.read_f32()?];
            let spec_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal,
                color_bgra,
                uv0,
                uv1: [0.0, 0.0],
                uv_spec,
                spec_strength,
                uv_shadow: [0.0, 0.0],
                shadow_strength: 0.0,
                sway: [0.0, 0.0, 0.0],
                has_normal: true,
                has_uv1: false,
                has_specular: true,
                has_sway: false,
            })
        }
        // 3: 36B — pos, color, uv0, uv_shadow, shadow_str
        3 => {
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv_shadow = [r.read_f32()?, r.read_f32()?];
            let shadow_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal: [0.0, 1.0, 0.0],
                color_bgra,
                uv0,
                uv1: [0.0, 0.0],
                uv_spec: [0.0, 0.0],
                spec_strength: 0.0,
                uv_shadow,
                shadow_strength,
                sway: [0.0, 0.0, 0.0],
                has_normal: false,
                has_uv1: false,
                has_specular: false,
                has_sway: false,
            })
        }
        // 4: 60B — pos, normal, color, uv0, uv_spec, spec_str, uv_shadow, shadow_str
        4 => {
            let normal = r.read_vec3()?;
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv_spec = [r.read_f32()?, r.read_f32()?];
            let spec_strength = r.read_f32()?;
            let uv_shadow = [r.read_f32()?, r.read_f32()?];
            let shadow_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal,
                color_bgra,
                uv0,
                uv1: [0.0, 0.0],
                uv_spec,
                spec_strength,
                uv_shadow,
                shadow_strength,
                sway: [0.0, 0.0, 0.0],
                has_normal: true,
                has_uv1: false,
                has_specular: true,
                has_sway: false,
            })
        }
        // 5: 32B — pos, color, uv0, uv1
        5 => {
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv1 = [r.read_f32()?, r.read_f32()?];
            Ok(LbsVertex {
                position,
                normal: [0.0, 1.0, 0.0],
                color_bgra,
                uv0,
                uv1,
                uv_spec: [0.0, 0.0],
                spec_strength: 0.0,
                uv_shadow: [0.0, 0.0],
                shadow_strength: 0.0,
                sway: [0.0, 0.0, 0.0],
                has_normal: false,
                has_uv1: true,
                has_specular: false,
                has_sway: false,
            })
        }
        // 6: 56B — pos, normal, color, uv0, uv1, uv_spec, spec_str
        6 => {
            let normal = r.read_vec3()?;
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv1 = [r.read_f32()?, r.read_f32()?];
            let uv_spec = [r.read_f32()?, r.read_f32()?];
            let spec_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal,
                color_bgra,
                uv0,
                uv1,
                uv_spec,
                spec_strength,
                uv_shadow: [0.0, 0.0],
                shadow_strength: 0.0,
                sway: [0.0, 0.0, 0.0],
                has_normal: true,
                has_uv1: true,
                has_specular: true,
                has_sway: false,
            })
        }
        // 7: 44B — pos, color, uv0, uv1, uv_shadow, shadow_str
        7 => {
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv1 = [r.read_f32()?, r.read_f32()?];
            let uv_shadow = [r.read_f32()?, r.read_f32()?];
            let shadow_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal: [0.0, 1.0, 0.0],
                color_bgra,
                uv0,
                uv1,
                uv_spec: [0.0, 0.0],
                spec_strength: 0.0,
                uv_shadow,
                shadow_strength,
                sway: [0.0, 0.0, 0.0],
                has_normal: false,
                has_uv1: true,
                has_specular: false,
                has_sway: false,
            })
        }
        // 8: 68B — pos, normal, color, uv0, uv1, uv_spec, spec_str, uv_shadow, shadow_str
        8 => {
            let normal = r.read_vec3()?;
            let color_bgra = r.read_u32()?;
            let uv0 = [r.read_f32()?, r.read_f32()?];
            let uv1 = [r.read_f32()?, r.read_f32()?];
            let uv_spec = [r.read_f32()?, r.read_f32()?];
            let spec_strength = r.read_f32()?;
            let uv_shadow = [r.read_f32()?, r.read_f32()?];
            let shadow_strength = r.read_f32()?;
            Ok(LbsVertex {
                position,
                normal,
                color_bgra,
                uv0,
                uv1,
                uv_spec,
                spec_strength,
                uv_shadow,
                shadow_strength,
                sway: [0.0, 0.0, 0.0],
                has_normal: true,
                has_uv1: true,
                has_specular: true,
                has_sway: false,
            })
        }
        _ => Err(FormatError::InvalidData {
            context: "lbs.geom_vertex",
            detail: format!("invalid GeomBlocks stream type {stream_type}"),
        }),
    }
}

fn parse_geom_blocks_chunk(payload: &[u8]) -> Result<Vec<LbsGeomBlock>> {
    let mut r = Reader::new(payload);
    let block_count = r.read_u32()? as usize;
    // BTB (`rbr_rx.dll`) emits a 4-byte `(1, 0)` stub with `block_count == 0` and no trailing word.
    let _unk_header = if block_count == 0 && r.is_eof() {
        0
    } else {
        r.read_u32()?
    };
    if block_count > 65_536 || block_count.saturating_mul(100) > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "lbs.geom_blocks",
            detail: format!("implausible GeomBlock count {block_count}"),
        });
    }

    let mut blocks = Vec::with_capacity(block_count);
    for block_idx in 0..block_count {
        let mut streams: [Option<LbsGeomStream>; 9] = std::array::from_fn(|_| None);
        for (s_idx, &stride) in GEOM_STREAM_STRIDES.iter().enumerate() {
            let index_count = r.read_u32()? as usize;
            if index_count == 0 {
                let _zero_verts = r.read_u32()?;
                continue;
            }
            let indices = read_u16_indices(&mut r, index_count)?;
            let vertex_count = r.read_u32()? as usize;
            let vbytes = vertex_count
                .checked_mul(stride)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "lbs.geom_blocks",
                    detail: format!("overflowing vertex count {vertex_count}"),
                })?;
            if vbytes > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: vbytes,
                    available: r.remaining(),
                });
            }
            let mut vertices = Vec::with_capacity(vertex_count);
            for _ in 0..vertex_count {
                vertices.push(read_geom_vertex(&mut r, s_idx as u8)?);
            }
            for &idx in &indices {
                if usize::from(idx) >= vertices.len() {
                    return Err(FormatError::InvalidData {
                        context: "lbs.geom_blocks",
                        detail: format!(
                            "block {block_idx} stream {s_idx}: index {idx} out of bounds for {} vertices",
                            vertices.len()
                        ),
                    });
                }
            }
            streams[s_idx] = Some(LbsGeomStream {
                stream_type: s_idx as u8,
                indices,
                vertices,
            });
        }

        let rc_count = r.read_u32()? as usize;
        let rc_bytes = rc_count
            .checked_mul(0x70)
            .ok_or_else(|| FormatError::InvalidData {
                context: "lbs.geom_blocks",
                detail: format!("overflowing RenderChunk count {rc_count}"),
            })?;
        if rc_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: rc_bytes,
                available: r.remaining(),
            });
        }

        let mut render_chunks = Vec::with_capacity(rc_count);
        for _ in 0..rc_count {
            let raw = r.read_bytes(0x70)?;
            let mut hr = Reader::new(raw);
            let buffer_type_u32 = hr.read_u32()?;
            if buffer_type_u32 >= 9 {
                return Err(FormatError::InvalidData {
                    context: "lbs.render_chunk",
                    detail: format!("block {block_idx}: buffer_type {buffer_type_u32} >= 9"),
                });
            }
            let vs_id = hr.read_u32()?;
            let ps_id = hr.read_u32()?;
            let start_index = hr.read_u32()?;
            let prim_count = hr.read_u32()?;
            let num_vertices = hr.read_u32()?;
            let min_vertex_index = hr.read_u32()?;
            let center = hr.read_vec3()?;
            let half_extents = hr.read_vec3()?;
            let has_shadow = raw[0x35] != 0;
            hr.seek(0x38)?;
            let shadow_tex_idx = hr.read_i32()?;
            let has_specular = raw[0x3c] != 0;
            hr.seek(0x40)?;
            let spec_tex_idx = hr.read_i32()?;
            let num_textures = hr.read_u32()?;
            let tex_idx0 = hr.read_i32()?;
            let tex_idx1 = hr.read_i32()?;
            let is_animated = raw[0x50] != 0;
            hr.seek(0x54)?;
            let uv0_scroll = [hr.read_f32()?, hr.read_f32()?];
            let uv1_scroll = [hr.read_f32()?, hr.read_f32()?];
            let uv_spec_scroll = [hr.read_f32()?, hr.read_f32()?];
            let lod_group = raw[0x6c];

            let buffer_type = buffer_type_u32 as u8;
            if let Some(stream) = &streams[usize::from(buffer_type)] {
                let end_idx =
                    (start_index as usize).saturating_add((prim_count as usize).saturating_mul(3));
                if end_idx > stream.indices.len() {
                    return Err(FormatError::InvalidData {
                        context: "lbs.render_chunk",
                        detail: format!(
                            "block {block_idx} stream {buffer_type}: draw range {start_index}+{}*3 exceeds {} indices",
                            prim_count,
                            stream.indices.len()
                        ),
                    });
                }
            } else if prim_count > 0 {
                return Err(FormatError::InvalidData {
                    context: "lbs.render_chunk",
                    detail: format!(
                        "block {block_idx} stream {buffer_type}: draw of {prim_count} prims references absent stream"
                    ),
                });
            }

            render_chunks.push(LbsRenderChunk {
                buffer_type,
                vs_id,
                ps_id,
                start_index,
                prim_count,
                num_vertices,
                min_vertex_index,
                center,
                half_extents,
                has_shadow,
                shadow_tex_idx,
                has_specular,
                spec_tex_idx,
                num_textures,
                tex_idx0,
                tex_idx1,
                is_animated,
                uv0_scroll,
                uv1_scroll,
                uv_spec_scroll,
                lod_group,
            });
        }

        let center = r.read_vec3()?;
        let half_extents = r.read_vec3()?;
        blocks.push(LbsGeomBlock {
            streams,
            render_chunks,
            center,
            half_extents,
        });
    }

    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.geom_blocks",
            detail: format!("{} trailing bytes in GeomBlocks chunk", r.remaining()),
        });
    }
    Ok(blocks)
}

fn decode_simple_vertex_slice(
    raw: &[u8],
    flags: u32,
    stride: usize,
    vertex_count: usize,
    has_sway_tail: bool,
) -> Result<Vec<LbsVertex>> {
    if vertex_count == 0 {
        return Ok(Vec::new());
    }
    if stride < 12 {
        return Err(FormatError::InvalidData {
            context: "lbs.vertex",
            detail: format!("simple vertex stride {stride} < 12 bytes (flags={flags:#x})"),
        });
    }
    let needed = vertex_count
        .checked_mul(stride)
        .ok_or_else(|| FormatError::InvalidData {
            context: "lbs.vertex",
            detail: format!("overflowing vertex slice ({vertex_count} * {stride})"),
        })?;
    if needed > raw.len() {
        return Err(FormatError::UnexpectedEof {
            offset: 0,
            needed,
            available: raw.len(),
        });
    }
    let mut r = Reader::new(raw);
    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let start = r.pos();
        let position = r.read_vec3()?;
        // Decode in exact D3D9 FVF / `HedgeHog3D.dll!0x10057080` order (`RF2-1`):
        // `pos[12]` -> optional `normal[12]` (`flags & 0x02`) -> optional `color_bgra[4]`
        // (`flags & 0x04`) -> `uv0[8]` (`0x10`) -> `uv1[8]` (`0x20`) -> `uv_spec[8]+spec_str[4]`
        // (`0x40`) -> optional `sway[12]` (ObjectBlocks `(1,1)` only when `has_sway_tail`).
        let has_normal = (flags & 0x02) != 0 && stride.saturating_sub(r.pos() - start) >= 12;
        let normal = if has_normal {
            r.read_vec3()?
        } else {
            [0.0, 1.0, 0.0]
        };
        let color_bgra = if ((flags & 0x04) != 0 || !has_normal)
            && stride.saturating_sub(r.pos() - start) >= 4
        {
            r.read_u32()?
        } else {
            0xFFFF_FFFF
        };
        let uv0 = if (flags & 0x10) != 0 && stride.saturating_sub(r.pos() - start) >= 8 {
            [r.read_f32()?, r.read_f32()?]
        } else {
            [0.0, 0.0]
        };
        let has_uv1 = (flags & 0x20) != 0 && stride.saturating_sub(r.pos() - start) >= 8;
        let uv1 = if has_uv1 {
            [r.read_f32()?, r.read_f32()?]
        } else {
            [0.0, 0.0]
        };
        let has_specular = (flags & 0x40) != 0 && stride.saturating_sub(r.pos() - start) >= 12;
        let (uv_spec, spec_strength) = if has_specular {
            ([r.read_f32()?, r.read_f32()?], r.read_f32()?)
        } else {
            ([0.0, 0.0], 0.0)
        };
        let mut sway = [0.0f32; 3];
        let mut has_sway = false;
        let consumed_before_sway = r.pos() - start;
        if has_sway_tail
            && (flags & 0x04) != 0
            && stride.saturating_sub(consumed_before_sway) >= 12
        {
            sway = [r.read_f32()?, r.read_f32()?, r.read_f32()?];
            has_sway = true;
        }
        let consumed = r.pos() - start;
        if consumed > stride {
            return Err(FormatError::InvalidData {
                context: "lbs.vertex",
                detail: format!("consumed {consumed} bytes > stride {stride} (flags={flags:#x})"),
            });
        }
        r.skip(stride - consumed)?;
        vertices.push(LbsVertex {
            position,
            normal,
            color_bgra,
            uv0,
            uv1,
            uv_spec,
            spec_strength,
            uv_shadow: [0.0, 0.0],
            shadow_strength: 0.0,
            sway,
            has_normal,
            has_uv1,
            has_specular,
            has_sway,
        });
    }
    Ok(vertices)
}

fn parse_object_blocks_chunk(payload: &[u8]) -> Result<Vec<LbsObjectMesh>> {
    let mut r = Reader::new(payload);
    let block_count = r.read_u32()? as usize;
    if block_count > 65_536 {
        return Err(FormatError::InvalidData {
            context: "lbs.object_blocks",
            detail: format!("implausible ObjectBlocks count {block_count}"),
        });
    }
    let mut meshes = Vec::new();

    for _ in 0..block_count {
        let has_data = r.read_u32()?;
        if has_data == 0 {
            continue;
        }
        for list_index in 0..2u8 {
            let count = r.read_u32()? as usize;
            for _ in 0..count {
                let flags = r.read_u32()?;
                let flags2 = r.read_u32()?;
                let tex_idx0 = if (flags & 0x10) != 0 {
                    Some(r.read_i32()?)
                } else {
                    None
                };
                let tex_idx1 = if (flags & 0x20) != 0 {
                    Some(r.read_i32()?)
                } else {
                    None
                };
                let is_compressed = r.read_u32()? != 0;
                let stride = r.read_u32()? as usize;
                let _fvf = r.read_u32()?;
                let index_count = r.read_u32()? as usize;
                let indices = read_u16_indices(&mut r, index_count)?;

                let shadow_mode = r.read_u8()?;
                if shadow_mode == 2 {
                    let shadow_ic = r.read_u32()? as usize;
                    let shadow_bytes = shadow_ic.checked_mul(2).ok_or_else(|| {
                        FormatError::InvalidData {
                            context: "lbs.object_blocks",
                            detail: format!("overflowing shadow index count {shadow_ic}"),
                        }
                    })?;
                    r.skip(shadow_bytes)?;
                }

                let vertex_count = r.read_u32()? as usize;
                if is_compressed {
                    r.skip(24)?; // pos min/max or scale/offset
                    if (flags & 0x10) != 0 {
                        r.skip(16)?; // uv scale/offset
                    }
                }
                let vbytes = vertex_count
                    .checked_mul(stride)
                    .ok_or_else(|| FormatError::InvalidData {
                        context: "lbs.object_blocks",
                        detail: format!("overflowing vertex byte size ({vertex_count} * {stride})"),
                    })?;
                let raw_verts = r.read_bytes(vbytes)?;
                let vertices = if is_compressed {
                    Vec::new()
                } else {
                    let verts =
                        decode_simple_vertex_slice(raw_verts, flags, stride, vertex_count, true)?;
                    for &idx in &indices {
                        if usize::from(idx) >= verts.len() {
                            return Err(FormatError::InvalidData {
                                context: "lbs.object_blocks",
                                detail: format!(
                                    "object mesh index {idx} out of bounds for {} vertices",
                                    verts.len()
                                ),
                            });
                        }
                    }
                    verts
                };

                let center = r.read_vec3()?;
                let half_extents = r.read_vec3()?;

                meshes.push(LbsObjectMesh {
                    list_index,
                    flags,
                    flags2,
                    tex_idx0,
                    tex_idx1,
                    is_compressed,
                    indices,
                    vertices,
                    center,
                    half_extents,
                });
            }
        }
    }

    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.object_blocks",
            detail: format!("{} trailing bytes in ObjectBlocks chunk", r.remaining()),
        });
    }
    Ok(meshes)
}

fn read_simple_mesh(r: &mut Reader<'_>, with_center: bool) -> Result<LbsSimpleMesh> {
    let center_pos = if with_center {
        r.read_vec3()?
    } else {
        [0.0; 3]
    };
    let flags = r.read_u32()?;
    let flags2 = r.read_u32()?;
    let tex_idx0 = if (flags & 0x10) != 0 {
        Some(r.read_i32()?)
    } else {
        None
    };
    let tex_idx1 = if (flags & 0x20) != 0 {
        Some(r.read_i32()?)
    } else {
        None
    };
    let stride = r.read_u32()? as usize;
    let _fvf = r.read_u32()?;
    let index_count = r.read_u32()? as usize;
    let indices = read_u16_indices(r, index_count)?;
    let vertex_count = r.read_u32()? as usize;
    let vbytes = vertex_count
        .checked_mul(stride)
        .ok_or_else(|| FormatError::InvalidData {
            context: "lbs.simple_mesh",
            detail: format!("overflowing vertex byte size ({vertex_count} * {stride})"),
        })?;
    let raw_verts = r.read_bytes(vbytes)?;
    let vertices = decode_simple_vertex_slice(raw_verts, flags, stride, vertex_count, false)?;
    for &idx in &indices {
        if usize::from(idx) >= vertices.len() {
            return Err(FormatError::InvalidData {
                context: "lbs.simple_mesh",
                detail: format!(
                    "simple mesh index {idx} out of bounds for {} vertices",
                    vertices.len()
                ),
            });
        }
    }
    Ok(LbsSimpleMesh {
        center_pos,
        flags,
        flags2,
        tex_idx0,
        tex_idx1,
        indices,
        vertices,
    })
}

fn parse_visible_objects_chunk(payload: &[u8]) -> Result<LbsVisibleObject> {
    parse_sky_like_chunk(payload, true, "lbs.visible_objects")
}

fn parse_clouds_chunk(payload: &[u8]) -> Result<LbsVisibleObject> {
    parse_sky_like_chunk(payload, false, "lbs.clouds")
}

/// Parses `.lbs` VisibleObjects / Clouds mesh lists (`HedgeHog3D.dll!0x10058a90`).
///
/// Provenance: hedgehog3d_dll:0x10058a90
fn parse_sky_like_chunk(
    payload: &[u8],
    has_center: bool,
    context: &'static str,
) -> Result<LbsVisibleObject> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let count = r.read_u32()? as usize;
    let min_item = if has_center { 36 } else { 24 };
    let min_bytes = count
        .checked_mul(min_item)
        .ok_or_else(|| FormatError::InvalidData {
            context,
            detail: format!("overflowing sky/cloud mesh count {count}"),
        })?;
    if min_bytes > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: min_bytes,
            available: r.remaining(),
        });
    }
    let mut meshes = Vec::with_capacity(count);
    for _ in 0..count {
        meshes.push(read_simple_mesh(&mut r, has_center)?);
    }
    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context,
            detail: format!("{} trailing bytes in chunk", r.remaining()),
        });
    }
    Ok(LbsVisibleObject { name, meshes })
}

fn parse_surface_faces_chunk(payload: &[u8]) -> Result<Vec<LbsSurfaceFace>> {
    let mut r = Reader::new(payload);
    let face_count = r.read_u32()? as usize;
    let min_face_bytes = face_count
        .checked_mul(6)
        .ok_or_else(|| FormatError::InvalidData {
            context: "lbs.surface_faces",
            detail: format!("overflowing surface face count {face_count}"),
        })?;
    if min_face_bytes > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: min_face_bytes,
            available: r.remaining(),
        });
    }
    let mut faces = Vec::with_capacity(face_count);
    for _ in 0..face_count {
        let name = r.read_cstr()?;
        let _pad = r.read_u8()?;
        let item_count = r.read_u32()? as usize;
        let min_item_bytes = item_count
            .checked_mul(24)
            .ok_or_else(|| FormatError::InvalidData {
                context: "lbs.surface_faces",
                detail: format!("overflowing surface item count {item_count}"),
            })?;
        if min_item_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: min_item_bytes,
                available: r.remaining(),
            });
        }
        let mut meshes = Vec::with_capacity(item_count);
        for _ in 0..item_count {
            let flags = r.read_u32()?;
            let flags2 = r.read_u32()?;
            let read_tex = |r: &mut Reader<'_>, bit: u32| -> Result<Option<LbsSurfaceTexture>> {
                if (flags & bit) == 0 {
                    return Ok(None);
                }
                let tex_idx = r.read_i32()?;
                let uv_scroll = if (flags & 0x80) != 0 {
                    Some([r.read_f32()?, r.read_f32()?])
                } else {
                    None
                };
                Ok(Some(LbsSurfaceTexture { tex_idx, uv_scroll }))
            };
            let tex0 = read_tex(&mut r, 0x10)?;
            let tex1 = read_tex(&mut r, 0x20)?;
            let tex2 = read_tex(&mut r, 0x40)?;
            let stride = r.read_u32()? as usize;
            let _fvf = r.read_u32()?;
            let index_count = r.read_u32()? as usize;
            let indices = read_u16_indices(&mut r, index_count)?;
            let vertex_count = r.read_u32()? as usize;
            let vbytes = vertex_count
                .checked_mul(stride)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "lbs.surface_faces",
                    detail: format!("overflowing vertex byte size ({vertex_count} * {stride})"),
                })?;
            let raw_verts = r.read_bytes(vbytes)?;
            let vertices = decode_simple_vertex_slice(raw_verts, flags, stride, vertex_count, false)?;
            for &idx in &indices {
                if usize::from(idx) >= vertices.len() {
                    return Err(FormatError::InvalidData {
                        context: "lbs.surface_faces",
                        detail: format!(
                            "surface mesh index {idx} out of bounds for {} vertices",
                            vertices.len()
                        ),
                    });
                }
            }
            meshes.push(LbsSurfaceMesh {
                flags,
                flags2,
                tex0,
                tex1,
                tex2,
                indices,
                vertices,
            });
        }
        faces.push(LbsSurfaceFace { name, meshes });
    }
    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.surface_faces",
            detail: format!("{} trailing bytes in surface faces chunk", r.remaining()),
        });
    }
    Ok(faces)
}

fn parse_interactive_objects_chunk(payload: &[u8]) -> Result<Vec<LbsInteractiveObject>> {
    let mut r = Reader::new(payload);
    let count = r.read_u32()? as usize;
    let min_obj_bytes = count.checked_mul(10).ok_or_else(|| FormatError::InvalidData {
        context: "lbs.interactive_objects",
        detail: format!("overflowing interactive object count {count}"),
    })?;
    if min_obj_bytes > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: min_obj_bytes,
            available: r.remaining(),
        });
    }
    let mut objects = Vec::with_capacity(count);
    for _ in 0..count {
        let name = r.read_cstr()?;
        let kind_byte = r.read_u8()?;
        let mesh_count = r.read_u32()? as usize;
        let min_mesh_bytes = mesh_count
            .checked_mul(24)
            .ok_or_else(|| FormatError::InvalidData {
                context: "lbs.interactive_objects",
                detail: format!("overflowing mesh count {mesh_count}"),
            })?;
        if min_mesh_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: min_mesh_bytes,
                available: r.remaining(),
            });
        }
        let mut meshes = Vec::with_capacity(mesh_count);
        for _ in 0..mesh_count {
            meshes.push(read_simple_mesh(&mut r, false)?);
        }
        let inst_count = r.read_u32()? as usize;
        let inst_bytes = inst_count
            .checked_mul(68)
            .ok_or_else(|| FormatError::InvalidData {
                context: "lbs.interactive_objects",
                detail: format!("overflowing instance count {inst_count}"),
            })?;
        if inst_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: inst_bytes,
                available: r.remaining(),
            });
        }
        let mut instances = Vec::with_capacity(inst_count);
        for _ in 0..inst_count {
            let id = r.read_u32()?;
            let mut d3d_matrix = [[0.0f32; 4]; 4];
            for row in &mut d3d_matrix {
                for cell in row.iter_mut() {
                    *cell = r.read_f32()?;
                }
            }
            instances.push(LbsPropInstance { id, d3d_matrix });
        }
        objects.push(LbsInteractiveObject {
            name,
            kind_byte,
            meshes,
            instances,
        });
    }
    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.interactive_objects",
            detail: format!(
                "{} trailing bytes in InteractiveObjects chunk",
                r.remaining()
            ),
        });
    }
    Ok(objects)
}

/// Parses `.lbs` chunk `(1, 4)` `ClipPlanes` (`HedgeHog3D.dll!0x100590b0` + `0x10028c80`).
///
/// Provenance: hedgehog3d_dll:0x100590b0, hedgehog3d_dll:0x10028c80
fn parse_clip_planes_chunk(payload: &[u8]) -> Result<LbsClipPlanes> {
    let mut r = Reader::new(payload);
    let count_a = r.read_u32()? as usize;
    let idx_a_len = count_a.checked_mul(3).ok_or_else(|| FormatError::InvalidData {
        context: "lbs.clip_planes",
        detail: format!("overflowing one-sided triangle count {count_a}"),
    })?;
    let one_sided_indices = read_u16_indices(&mut r, idx_a_len)?;

    let count_b = r.read_u32()? as usize;
    let idx_b_len = count_b.checked_mul(3).ok_or_else(|| FormatError::InvalidData {
        context: "lbs.clip_planes",
        detail: format!("overflowing two-sided triangle count {count_b}"),
    })?;
    let two_sided_indices = read_u16_indices(&mut r, idx_b_len)?;

    let vertex_count = r.read_u32()? as usize;
    let vbytes = vertex_count
        .checked_mul(12)
        .ok_or_else(|| FormatError::InvalidData {
            context: "lbs.clip_planes",
            detail: format!("overflowing vertex count {vertex_count}"),
        })?;
    if vbytes > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: vbytes,
            available: r.remaining(),
        });
    }
    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        vertices.push(r.read_vec3()?);
    }
    for &idx in one_sided_indices.iter().chain(two_sided_indices.iter()) {
        if usize::from(idx) >= vertices.len() {
            return Err(FormatError::InvalidData {
                context: "lbs.clip_planes",
                detail: format!(
                    "clip-plane vertex index {idx} out of bounds for {} vertices",
                    vertices.len()
                ),
            });
        }
    }
    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.clip_planes",
            detail: format!("{} trailing bytes in ClipPlanes chunk", r.remaining()),
        });
    }
    Ok(LbsClipPlanes {
        one_sided_indices,
        two_sided_indices,
        vertices,
    })
}

/// Parses `.lbs` chunk `(2, 0x0a)` `VisibilityMeta` (`HedgeHog3D.dll!0x10056d90`).
///
/// Provenance: hedgehog3d_dll:0x10056d90
fn parse_visibility_meta_chunk(payload: &[u8]) -> Result<Vec<LbsVisibilityAabb>> {
    let mut r = Reader::new(payload);
    let count = r.read_u32()? as usize;
    let needed = count
        .checked_mul(24)
        .ok_or_else(|| FormatError::InvalidData {
            context: "lbs.visibility_meta",
            detail: format!("overflowing visibility AABB count {count}"),
        })?;
    if needed > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed,
            available: r.remaining(),
        });
    }
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let min = r.read_vec3()?;
        let max = r.read_vec3()?;
        out.push(LbsVisibilityAabb { min, max });
    }
    if !r.is_eof() {
        return Err(FormatError::InvalidData {
            context: "lbs.visibility_meta",
            detail: format!("{} trailing bytes in VisibilityMeta chunk", r.remaining()),
        });
    }
    Ok(out)
}

/// Parses `.lbs` chunk `(2, 0x10)` `TrackParams` (`HedgeHog3D.dll!0x100597c0`, exact `24` bytes).
///
/// Provenance: hedgehog3d_dll:0x100597c0
fn parse_track_params_chunk(payload: &[u8]) -> Result<LbsTrackParams> {
    if payload.len() != 24 {
        return Err(FormatError::InvalidData {
            context: "lbs.track_params",
            detail: format!("expected exact 24-byte TrackParams payload, got {}", payload.len()),
        });
    }
    let mut r = Reader::new(payload);
    let min = r.read_vec3()?;
    let max = r.read_vec3()?;
    Ok(LbsTrackParams { min, max })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_lbs_chunk(buf: &mut Vec<u8>, ct: u32, cid: u32, payload: &[u8]) {
        buf.extend_from_slice(&8u32.to_le_bytes());
        buf.extend_from_slice(&ct.to_le_bytes());
        buf.extend_from_slice(&cid.to_le_bytes());
        buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        buf.extend_from_slice(payload);
    }

    #[test]
    fn parses_synthetic_lbs_chunks_and_geom_block() {
        let mut buf = Vec::new();
        push_lbs_chunk(&mut buf, 9, 9, b"Map built by Wallaby 0.2.9");

        // Textures (0, 0x17)
        let mut tex = Vec::new();
        tex.extend_from_slice(&1u32.to_le_bytes());
        for f in [3u32, 1, 0, 0] {
            tex.extend_from_slice(&f.to_le_bytes());
        }
        tex.extend_from_slice(b"road.dds\0");
        push_lbs_chunk(&mut buf, 0, 0x17, &tex);

        // GeomBlocks (1, 0): 1 block, stream 1 (24B) populated with 1 triangle
        let mut gb = Vec::new();
        gb.extend_from_slice(&1u32.to_le_bytes()); // block_count
        gb.extend_from_slice(&0u32.to_le_bytes()); // unk
        // Stream 0 empty
        gb.extend_from_slice(&0u32.to_le_bytes());
        gb.extend_from_slice(&0u32.to_le_bytes());
        // Stream 1: 3 indices, 3 verts (24B each)
        gb.extend_from_slice(&3u32.to_le_bytes());
        for idx in [0u16, 1, 2] {
            gb.extend_from_slice(&idx.to_le_bytes());
        }
        gb.extend_from_slice(&3u32.to_le_bytes());
        for p in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]] {
            for c in p {
                gb.extend_from_slice(&c.to_le_bytes());
            }
            gb.extend_from_slice(&0xFFFF_FFFFu32.to_le_bytes()); // white
            gb.extend_from_slice(&0.5f32.to_le_bytes()); // u
            gb.extend_from_slice(&0.5f32.to_le_bytes()); // v
        }
        // Streams 2..=8 empty
        for _ in 2..9 {
            gb.extend_from_slice(&0u32.to_le_bytes());
            gb.extend_from_slice(&0u32.to_le_bytes());
        }
        // 1 RenderChunk (0x70 bytes)
        gb.extend_from_slice(&1u32.to_le_bytes());
        let mut rc = [0u8; 0x70];
        rc[0x00..0x04].copy_from_slice(&1u32.to_le_bytes()); // buffer_type = 1
        rc[0x0c..0x10].copy_from_slice(&0u32.to_le_bytes()); // start_index = 0
        rc[0x10..0x14].copy_from_slice(&1u32.to_le_bytes()); // prim_count = 1
        rc[0x14..0x18].copy_from_slice(&3u32.to_le_bytes()); // num_vertices = 3
        rc[0x44..0x48].copy_from_slice(&1u32.to_le_bytes()); // num_textures = 1
        rc[0x48..0x4c].copy_from_slice(&0i32.to_le_bytes()); // tex_idx0 = 0
        rc[0x6c] = 1; // lod_group = 1
        gb.extend_from_slice(&rc);
        // Block center + half_extents
        for f in [0.5f32, 0.0, 0.5, 1.0, 1.0, 1.0] {
            gb.extend_from_slice(&f.to_le_bytes());
        }
        push_lbs_chunk(&mut buf, 1, 0, &gb);

        let stage = LbsStageGeometry::parse(&buf).unwrap();
        assert_eq!(
            stage.header.exporter_info.as_deref(),
            Some("Map built by Wallaby 0.2.9")
        );
        assert_eq!(stage.header.textures.len(), 1);
        assert_eq!(stage.geom_blocks.len(), 1);
        assert_eq!(stage.total_triangles(), 1);
        assert_eq!(stage.geom_blocks[0].render_chunks[0].tex_idx0, 0);
    }

    #[test]
    fn parses_animated_placements_and_groups_across_all_shipped_lbs_stages() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps");
        if !dir.is_dir() {
            return;
        }
        let mut parsed = 0usize;
        let mut total_placements = 0usize;
        let mut total_groups = 0usize;
        for entry in std::fs::read_dir(&dir).expect("read Maps") {
            let p = entry.expect("entry").path();
            if p.extension().and_then(|s| s.to_str()) != Some("lbs") {
                continue;
            }
            let bytes = std::fs::read(&p).expect("read lbs");
            let lbs = LbsFile::parse(&bytes)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", p.display()));
            parsed += 1;
            total_placements += lbs.animated_placements.len();
            total_groups += lbs.animation_groups.len();
        }
        assert!(parsed >= 80, "expected >=80 shipped .lbs files, got {parsed}");
        assert!(
            total_placements >= 7000,
            "expected >=7000 animated placements across shipped .lbs stages, got {total_placements}"
        );
        assert!(
            total_groups >= 1500,
            "expected >=1500 animation groups across shipped .lbs stages, got {total_groups}"
        );
    }

    #[test]
    fn render_chunk_parses_animated_uv_scroll_without_shifting_lod_group() {
        let mut buf = Vec::new();
        push_lbs_chunk(&mut buf, 9, 9, b"Map built by Wallaby 0.2.9");
        let mut tex = Vec::new();
        tex.extend_from_slice(&1u32.to_le_bytes());
        for f in [3u32, 1, 0, 0] {
            tex.extend_from_slice(&f.to_le_bytes());
        }
        tex.extend_from_slice(b"road.dds\0");
        push_lbs_chunk(&mut buf, 0, 0x17, &tex);

        let mut gb = Vec::new();
        gb.extend_from_slice(&1u32.to_le_bytes()); // block_count
        gb.extend_from_slice(&0u32.to_le_bytes()); // unk
        // Stream 0 empty
        gb.extend_from_slice(&0u32.to_le_bytes());
        gb.extend_from_slice(&0u32.to_le_bytes());
        // Stream 1: 3 indices, 3 verts (24B each)
        gb.extend_from_slice(&3u32.to_le_bytes());
        for idx in [0u16, 1, 2] {
            gb.extend_from_slice(&idx.to_le_bytes());
        }
        gb.extend_from_slice(&3u32.to_le_bytes());
        for p in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]] {
            for c in p {
                gb.extend_from_slice(&c.to_le_bytes());
            }
            gb.extend_from_slice(&0xffff_ffffu32.to_le_bytes());
            gb.extend_from_slice(&0.5f32.to_le_bytes());
            gb.extend_from_slice(&0.5f32.to_le_bytes());
        }
        for _ in 2..9 {
            gb.extend_from_slice(&0u32.to_le_bytes());
            gb.extend_from_slice(&0u32.to_le_bytes());
        }
        gb.extend_from_slice(&1u32.to_le_bytes()); // 1 render chunk
        let mut rc = [0u8; 0x70];
        rc[0x00..0x04].copy_from_slice(&1u32.to_le_bytes()); // buffer_type = 1
        rc[0x04..0x08].copy_from_slice(&21u32.to_le_bytes()); // RLSingleTextureAnim vs_id
        rc[0x10..0x14].copy_from_slice(&1u32.to_le_bytes()); // prim_count = 1
        rc[0x14..0x18].copy_from_slice(&3u32.to_le_bytes()); // num_vertices = 3
        rc[0x44..0x48].copy_from_slice(&1u32.to_le_bytes()); // num_textures = 1
        rc[0x50] = 1; // is_animated = true
        rc[0x54..0x58].copy_from_slice(&0.25f32.to_le_bytes());
        rc[0x58..0x5c].copy_from_slice(&(-0.5f32).to_le_bytes());
        rc[0x5c..0x60].copy_from_slice(&0.125f32.to_le_bytes());
        rc[0x60..0x64].copy_from_slice(&0.75f32.to_le_bytes());
        rc[0x64..0x68].copy_from_slice(&(-0.1f32).to_le_bytes());
        rc[0x68..0x6c].copy_from_slice(&0.2f32.to_le_bytes());
        rc[0x6c] = 2; // lod_group = 2
        gb.extend_from_slice(&rc);
        for f in [0.5f32, 0.0, 0.5, 1.0, 1.0, 1.0] {
            gb.extend_from_slice(&f.to_le_bytes());
        }
        push_lbs_chunk(&mut buf, 1, 0, &gb);

        let stage = LbsStageGeometry::parse(&buf).expect("parse animated render chunk");
        let parsed = &stage.geom_blocks[0].render_chunks[0];
        assert!(parsed.is_animated);
        assert_eq!(parsed.vs_id, 21);
        assert_eq!(parsed.uv0_scroll, [0.25, -0.5]);
        assert_eq!(parsed.uv1_scroll, [0.125, 0.75]);
        assert_eq!(parsed.uv_spec_scroll, [-0.1, 0.2]);
        assert_eq!(parsed.lod_group, 2);
    }

    #[test]
    fn stage1d_b3_parses_clip_planes_visibility_meta_and_track_params_synthetic_and_corpus() {
        // 1. Synthetic valid + OOB rejection check.
        let mut cp = Vec::new();
        cp.extend_from_slice(&1u32.to_le_bytes()); // 1 one-sided tri
        for idx in [0u16, 1, 2] {
            cp.extend_from_slice(&idx.to_le_bytes());
        }
        cp.extend_from_slice(&1u32.to_le_bytes()); // 1 two-sided tri
        for idx in [1u16, 2, 3] {
            cp.extend_from_slice(&idx.to_le_bytes());
        }
        cp.extend_from_slice(&4u32.to_le_bytes());
        for p in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [1.0, 2.0, 0.0],
        ] {
            for c in p {
                cp.extend_from_slice(&c.to_le_bytes());
            }
        }
        let mut vis = Vec::new();
        vis.extend_from_slice(&2u32.to_le_bytes());
        for v in [
            -10.0f32, -5.0, -20.0, 10.0, 15.0, 20.0, 10.0, 0.0, 0.0, 30.0, 25.0, 40.0,
        ] {
            vis.extend_from_slice(&v.to_le_bytes());
        }
        let mut tp = Vec::new();
        for v in [-500.0f32, -50.0, -600.0, 500.0, 150.0, 600.0] {
            tp.extend_from_slice(&v.to_le_bytes());
        }
        let mut buf = Vec::new();
        push_lbs_chunk(&mut buf, 1, 4, &cp);
        push_lbs_chunk(&mut buf, 2, 0x0a, &vis);
        push_lbs_chunk(&mut buf, 2, 0x10, &tp);

        let stage = LbsStageGeometry::parse(&buf).expect("parse synthetic clip/vis/track_params");
        let parsed_cp = stage.clip_planes.as_ref().expect("clip_planes");
        assert_eq!(parsed_cp.one_sided_indices, vec![0, 1, 2]);
        assert_eq!(parsed_cp.two_sided_indices, vec![1, 2, 3]);
        assert_eq!(parsed_cp.vertices.len(), 4);
        assert_eq!(stage.visibility_aabbs.len(), 2);
        assert_eq!(stage.visibility_aabbs[0].min, [-10.0, -5.0, -20.0]);
        assert_eq!(stage.track_params.unwrap().max, [500.0, 150.0, 600.0]);

        // OOB clip-plane index must error cleanly.
        let mut bad_cp = cp.clone();
        bad_cp[4..6].copy_from_slice(&99u16.to_le_bytes());
        let mut bad_buf = Vec::new();
        push_lbs_chunk(&mut bad_buf, 1, 4, &bad_cp);
        assert!(LbsStageGeometry::parse(&bad_buf).is_err());

        // 2. Full 88-stage shipped corpus check (`out/rbr_game/Maps/*.lbs`).
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Maps");
        if !dir.is_dir() {
            return;
        }
        let mut total_lbs = 0usize;
        let mut clip_plane_stages = 0usize;
        let mut vis_meta_stages = 0usize;
        let mut track_params_stages = 0usize;
        let mut one_sided_tris = 0usize;
        let mut two_sided_tris = 0usize;
        for entry in std::fs::read_dir(&dir).expect("read Maps") {
            let p = entry.expect("entry").path();
            if p.extension().and_then(|s| s.to_str()) != Some("lbs") {
                continue;
            }
            let bytes = std::fs::read(&p).expect("read lbs");
            let lbs_file = LbsFile::parse(&bytes).expect("parse header");
            total_lbs += 1;
            for chunk in &lbs_file.chunks {
                let payload = &bytes[chunk.payload_offset..chunk.payload_offset + chunk.payload_size];
                match chunk.kind {
                    LbsChunkKind::ClipPlanes => {
                        let cp = parse_clip_planes_chunk(payload)
                            .unwrap_or_else(|e| panic!("{}: ClipPlanes err: {e}", p.display()));
                        if !cp.one_sided_indices.is_empty() || !cp.two_sided_indices.is_empty() {
                            clip_plane_stages += 1;
                        }
                        one_sided_tris += cp.one_sided_indices.len() / 3;
                        two_sided_tris += cp.two_sided_indices.len() / 3;
                    }
                    LbsChunkKind::VisibilityMeta => {
                        let aabbs = parse_visibility_meta_chunk(payload)
                            .unwrap_or_else(|e| panic!("{}: VisibilityMeta err: {e}", p.display()));
                        assert!(!aabbs.is_empty(), "{}: empty VisibilityMeta", p.display());
                        vis_meta_stages += 1;
                    }
                    LbsChunkKind::TrackParams => {
                        let tp = parse_track_params_chunk(payload)
                            .unwrap_or_else(|e| panic!("{}: TrackParams err: {e}", p.display()));
                        assert!(tp.min.iter().all(|v| v.is_finite()) && tp.max.iter().all(|v| v.is_finite()));
                        track_params_stages += 1;
                    }
                    _ => {}
                }
            }
        }
        assert!(total_lbs >= 88, "expected >= 88 .lbs files, got {total_lbs}");
        assert!(clip_plane_stages >= 66, "expected >= 66 ClipPlanes stages, got {clip_plane_stages}");
        assert!(vis_meta_stages >= 86, "expected >= 86 VisibilityMeta stages, got {vis_meta_stages}");
        assert!(track_params_stages >= 86, "expected >= 86 TrackParams stages, got {track_params_stages}");
        assert!(one_sided_tris >= 82 && two_sided_tris >= 4838);
    }
}
