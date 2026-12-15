//! `.col` (`"OC7R"`) stage terrain collision BVH, brake-wall, and water-volume parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_004fe570`: `"OC7R"` header (`magic`, `root_offset`, `sub_count`, `sub_table_offset`)
//! - `FUN_004fdff0`: chunk dispatcher (`version`, `kind`, `pool_slot`, `tree_path`, `vert_count`, `vert_off`, `tree_off`, brake-wall + water offsets)
//! - `FUN_004fd6b0`: 32-byte binary BVH nodes (`aabb: [f32; 6]`, `flags_and_count: u32`, `child_or_leaf_off: u32`)
//! - `FUN_004e4220`: brake wall tree
//! - `FUN_004fb220` / `FUN_004fb110`: 64-byte water surface planes/volumes

use crate::reader::Reader;
use crate::{FormatError, Result};

const COL_MAGIC: &[u8; 4] = b"OC7R";
const BVH_NODE_SIZE: usize = 32;
const LEAF_TRI_SIZE: usize = 18;
const MAX_COL_BVH_DEPTH: usize = 128;
const MAX_COL_NODES_PER_CHUNK: usize = 500_000;
const MAX_COL_TRIS_PER_CHUNK: usize = 1_000_000;
const MAX_BRAKE_WALL_NODES: usize = 100_000;
const MAX_BRAKE_WALL_LEAF_REFS: usize = 200_000;

/// Axis-aligned bounding box as stored in `.col` BVH nodes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

/// One 18-byte collision surface triangle inside a `.col` BVH leaf.
///
/// Exact field decoding derived from `RichardBurnsRally_SSE.exe!0x004fe810` and `0x004ffc90`:
/// - `[0..6]`: `indices: [u16; 3]` (`v0`, `v1`, `v2`)
/// - `[6..8]`: low `u16` of `flags_raw`: bits `0..5`, `5..10`, `10..15` = per-vertex layer blend weights
///   (`(1 - b1 - b2, b1, b2) * (1/31)`); bit `15` = low triangle flag (`param_3[0xd]`)
/// - `[8..10]`: high `u16` of `flags_raw`: bits `0..5`, `5..10`, `10..15` = per-vertex shading/depth
///   (`(1 - b1 - b2, b1, b2) * (1/31)`); bit `15` = high triangle flag (`param_3[0xe]`)
/// - `[10..12]`: `material_maps: [u8; 2]` (`.mat` tile indices for layers 0 and 1)
/// - `[12..18]`: `packed_uvs: [u8; 6]` (layer 0 = `[0..3]`, layer 1 = `[3..6]`; each byte packs
///   4-bit `u = (b & 0xf) / 15.0` and 4-bit `v = (b >> 4) / 15.0` for `(v0, v1, v2)`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ColTriangle {
    /// Vertex indices into the enclosing subchunk's vertex array.
    pub indices: [u16; 3],
    /// 4-byte packed flags/surface attributes observed in `leaf` bytes `[6..10]`.
    pub flags_raw: u32,
    /// Two `u8` material map tile IDs (indexing `.mat` tiles for UV layers 0 and 1).
    pub material_maps: [u8; 2],
    /// Six packed UV coordinate bytes indexing the 16x16 `.mat` tiles.
    pub packed_uvs: [u8; 6],
}

impl ColTriangle {
    /// Interpolates layer-0 `(u, v)` coordinates in `[0.0, 1.0]` for barycentrics `(b1, b2)`
    /// where `b0 = 1.0 - b1 - b2` weights `v0`, `b1` weights `v1`, and `b2` weights `v2`.
    #[must_use]
    pub fn material_layer0_uv(&self, b1: f32, b2: f32) -> (f32, f32) {
        interpolate_packed_uv([self.packed_uvs[0], self.packed_uvs[1], self.packed_uvs[2]], b1, b2)
    }

    /// Interpolates layer-1 `(u, v)` coordinates in `[0.0, 1.0]` for barycentrics `(b1, b2)`.
    #[must_use]
    pub fn material_layer1_uv(&self, b1: f32, b2: f32) -> (f32, f32) {
        interpolate_packed_uv([self.packed_uvs[3], self.packed_uvs[4], self.packed_uvs[5]], b1, b2)
    }

    /// Interpolates the `[0.0, 1.0]` material blend factor between layer 0 and layer 1 (`FUN_004fe810` `param_3[9]`).
    #[must_use]
    pub fn layer_blend(&self, b1: f32, b2: f32) -> f32 {
        interpolate_5bit_triple((self.flags_raw & 0xFFFF) as u16, b1, b2)
    }

    /// Interpolates the `[0.0, 1.0]` vertex shading/depth attribute (`FUN_004fe810` `param_3[8]`).
    #[must_use]
    pub fn shading_depth(&self, b1: f32, b2: f32) -> f32 {
        interpolate_5bit_triple((self.flags_raw >> 16) as u16, b1, b2)
    }

    /// Low `u16` bit 15 flag (`FUN_004fe810` `param_3[0xd]`).
    #[must_use]
    pub const fn flag_low_bit15(&self) -> bool {
        (self.flags_raw & 0x8000) != 0
    }

    /// High `u16` bit 15 flag (`FUN_004fe810` `param_3[0xe]`).
    #[must_use]
    pub const fn flag_high_bit15(&self) -> bool {
        (self.flags_raw & 0x8000_0000) != 0
    }
}

fn interpolate_packed_uv(bytes: [u8; 3], b1: f32, b2: f32) -> (f32, f32) {
    let b0 = 1.0 - (b1 + b2);
    let u = ((bytes[0] & 0x0F) as f32 * b0
        + (bytes[1] & 0x0F) as f32 * b1
        + (bytes[2] & 0x0F) as f32 * b2)
        * (1.0 / 15.0);
    let v = ((bytes[0] >> 4) as f32 * b0
        + (bytes[1] >> 4) as f32 * b1
        + (bytes[2] >> 4) as f32 * b2)
        * (1.0 / 15.0);
    (u, v)
}

fn interpolate_5bit_triple(word: u16, b1: f32, b2: f32) -> f32 {
    let b0 = 1.0 - (b1 + b2);
    let v0 = (word & 0x1F) as f32;
    let v1 = ((word >> 5) & 0x1F) as f32;
    let v2 = ((word >> 10) & 0x1F) as f32;
    (v0 * b0 + v1 * b1 + v2 * b2) * (1.0 / 31.0)
}

/// Decoded BVH node inside a `.col` chunk (`FUN_004fd6b0`).
#[derive(Debug, Clone, PartialEq)]
pub enum BvhNodeKind {
    /// Root-chunk placeholder node (`(flags & 0xffe00000) != 0` in `kind == 0|3`), replaced at runtime when its subchunk loads (`FUN_004fdff0`).
    ExternalPlaceholder {
        raw_offset: u32,
    },
    /// Internal binary node: `left_child` and `right_child` indices into `bvh_nodes` (or `None` if empty).
    Internal {
        raw_child_offset: u32,
        left_child: Option<usize>,
        right_child: Option<usize>,
    },
    /// Leaf node holding `triangles` (index range `[first_tri .. first_tri + tri_count)` into the chunk's triangle buffer).
    Leaf {
        first_tri: usize,
        tri_count: usize,
    },
}

/// One 32-byte BVH node.
#[derive(Debug, Clone, PartialEq)]
pub struct BvhNode {
    pub aabb: Aabb,
    pub flags_raw: u32,
    pub kind: BvhNodeKind,
}

/// One 64-byte water plane / surface descriptor (`FUN_004fb110`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WaterVolume {
    pub vertices: [[f32; 4]; 4],
}

impl WaterVolume {
    /// Returns the water surface elevation `z` (RH Z-up) if horizontal point `(x, y)` lies inside
    /// this water quad (`RichardBurnsRally_SSE.exe!0x004fb110`).
    #[must_use]
    pub fn surface_z_if_inside(&self, x: f32, y: f32) -> Option<f32> {
        // `A1-O5-3` (`RBR!0x004f56c0`): reject non-finite queries or quad vertices (`comiss` rejects `NaN`).
        if !x.is_finite() || !y.is_finite() || !self.vertices[0][2].is_finite() {
            return None;
        }
        let mut pos = 0u32;
        let mut neg = 0u32;
        for i in 0..4 {
            let a = self.vertices[i];
            let b = self.vertices[(i + 1) & 3];
            let cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
            if !cross.is_finite() {
                return None;
            }
            if cross > 1e-5 {
                pos += 1;
            } else if cross < -1e-5 {
                neg += 1;
            }
            if pos > 0 && neg > 0 {
                return None;
            }
        }
        Some(self.vertices[0][2])
    }

    /// Computes the horizontal XY AABB `([min_x, min_y], [max_x, max_y])` of this water quad.
    #[must_use]
    pub fn xy_bounds(&self) -> ([f32; 2], [f32; 2]) {
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for v in &self.vertices {
            if !v[0].is_finite() || !v[1].is_finite() {
                return ([f32::NAN, f32::NAN], [f32::NAN, f32::NAN]);
            }
            min_x = min_x.min(v[0]);
            min_y = min_y.min(v[1]);
            max_x = max_x.max(v[0]);
            max_y = max_y.max(v[1]);
        }
        ([min_x, min_y], [max_x, max_y])
    }
}

/// One decoded 2D brake-wall corridor ribbon segment (`RichardBurnsRally_SSE.exe!0x004e3a10`).
///
/// The brake wall stores interleaved `(inner_i, outer_i)` XY points along the stage corridor.
/// Segment `idx` (even) pairs `outer_a = vertices[idx + 1] -> outer_b = vertices[idx + 3]`
/// with inward unit normal `normalize(dy, -dx)` pointing back toward the stage road, and
/// `inner_a = vertices[idx] -> inner_b = vertices[idx + 2]` marking the start of the soft
/// off-track braking strip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeWallSegment {
    pub inner_a: [f32; 2],
    pub inner_b: [f32; 2],
    pub outer_a: [f32; 2],
    pub outer_b: [f32; 2],
    /// Inward unit normal in XY pointing from the outer brake wall back toward the stage road.
    pub inward_normal: [f32; 2],
    /// `true` when bit `0x4000` (`byte[1] & 0x40` in `FUN_004e3a10`) marks a soft-only segment.
    pub soft_only: bool,
    /// `true` when bit `0x8000` (`shrl $0xf` in `RBR!0x004e48ef..0x004e48f9`) flags off-track
    /// respawn / rescue timer activation on contact (`RBR!0x004ea3b5..0x004ea3ed`).
    pub respawn_on_contact: bool,
}

/// One 24-byte 2D BVH node in a `.col` brake-wall tree (`RichardBurnsRally_SSE.exe!0x004e3810`,
/// `0x004e3f10`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeWallNode {
    pub center: [f32; 2],
    pub half_extents: [f32; 2],
    pub leaf_start: usize,
    pub leaf_count: usize,
    pub left_child: Option<usize>,
    pub right_child: Option<usize>,
}

/// Decoded `.col` stage boundary brake-wall 2D BVH and polyline corridor
/// (`RichardBurnsRally_SSE.exe!0x004e4220`).
#[derive(Debug, Clone, PartialEq)]
pub struct BrakeWall {
    pub vertices: Vec<[f32; 2]>,
    pub nodes: Vec<BrakeWallNode>,
    /// Indices into `segments` stored per leaf node (`leaf_start..leaf_start + leaf_count`).
    pub leaf_segment_indices: Vec<usize>,
    pub segments: Vec<BrakeWallSegment>,
}

/// One `.col` collision chunk (either the root chunk `kind == 3` or a spatial subchunk `kind == 1|2`).
#[derive(Debug, Clone)]
pub struct ColChunk {
    pub file_offset: usize,
    pub version: u8,
    pub kind: u8,
    pub tree_path: u32,
    pub vertices: Vec<[f32; 3]>,
    pub bvh_nodes: Vec<BvhNode>,
    pub triangles: Vec<ColTriangle>,
    pub has_brake_wall: bool,
    pub brake_wall: Option<BrakeWall>,
    /// Permanent water volumes (v3 `+0x18/+0x1c`, v4 `+0x20/+0x24`; always active per `RBR!0x004fdff0`).
    pub water_volumes: Vec<WaterVolume>,
    /// Wet-weather-only water volumes (v4 `+0x18/+0x1c`; active only when weather == Wet per `RBR!0x004fdff0`).
    pub wet_water_volumes: Vec<WaterVolume>,
}

/// Complete parsed `.col` (`OC7R`) file.
#[derive(Debug, Clone)]
pub struct ColFile {
    pub root: ColChunk,
    pub subchunks: Vec<ColChunk>,
}

impl ColFile {
    /// Parses a stage `.col` OC7R collision file (`rbr_sse_non4gb:0x004fe570`, `0x004ffc60`, `0x004fdff0`, `0x004fe810`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004fe570, rbr_sse_non4gb:0x004ffc60, rbr_sse_non4gb:0x004fdff0, rbr_sse_non4gb:0x004fe810
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<4>()?;
        if &magic != COL_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "OC7R",
                actual: format!("{magic:02x?}"),
            });
        }
        let root_offset = r.read_u32()? as usize;
        let sub_count = r.read_u32()? as usize;
        let sub_table_offset = r.read_u32()? as usize;

        if sub_count > 65_536 {
            return Err(FormatError::InvalidData {
                context: "col",
                detail: format!("implausible subchunk count {sub_count}"),
            });
        }

        let mut sub_offsets = Vec::new();
        if sub_count > 0 {
            r.seek(sub_table_offset)?;
            let table_bytes = sub_count
                .checked_mul(4)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "col",
                    detail: format!("overflowing subchunk table count {sub_count}"),
                })?;
            if table_bytes > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: sub_table_offset,
                    needed: table_bytes,
                    available: r.remaining(),
                });
            }
            sub_offsets.reserve(sub_count);
            let mut seen = std::collections::HashSet::with_capacity(sub_count + 1);
            seen.insert(root_offset);
            for _ in 0..sub_count {
                let so = r.read_u32()? as usize;
                if !seen.insert(so) {
                    return Err(FormatError::InvalidData {
                        context: "col",
                        detail: format!("duplicate or aliased subchunk offset {so:#x}"),
                    });
                }
                sub_offsets.push(so);
            }
        }

        // Determine conservative upper bounds for each chunk slice using sorted chunk offsets.
        let mut all_starts = Vec::with_capacity(sub_offsets.len() + 1);
        all_starts.push(root_offset);
        all_starts.extend_from_slice(&sub_offsets);
        all_starts.sort_unstable();
        all_starts.dedup();

        let chunk_end = |start: usize| -> usize {
            match all_starts.binary_search(&start) {
                Ok(idx) if idx + 1 < all_starts.len() => all_starts[idx + 1],
                _ => data.len(),
            }
        };

        let root = parse_chunk(data, root_offset, chunk_end(root_offset))?;
        let mut subchunks = Vec::with_capacity(sub_offsets.len());
        for &so in &sub_offsets {
            subchunks.push(parse_chunk(data, so, chunk_end(so))?);
        }

        Ok(Self { root, subchunks })
    }

    #[must_use]
    pub fn total_vertices(&self) -> usize {
        self.root.vertices.len()
            + self.subchunks.iter().map(|c| c.vertices.len()).sum::<usize>()
    }

    #[must_use]
    pub fn total_triangles(&self) -> usize {
        self.root.triangles.len()
            + self.subchunks.iter().map(|c| c.triangles.len()).sum::<usize>()
    }

    #[must_use]
    pub fn total_bvh_nodes(&self) -> usize {
        self.root.bvh_nodes.len()
            + self.subchunks.iter().map(|c| c.bvh_nodes.len()).sum::<usize>()
    }
}

fn parse_chunk(data: &[u8], chunk_start: usize, chunk_limit: usize) -> Result<ColChunk> {
    if chunk_start >= data.len() || chunk_limit > data.len() || chunk_start > chunk_limit {
        return Err(FormatError::InvalidData {
            context: "col.chunk",
            detail: format!("chunk offset {chunk_start:#x} out of bounds (len {:#x})", data.len()),
        });
    }
    let slice = &data[chunk_start..chunk_limit];
    let mut r = Reader::new(slice);
    let version = r.read_u8()?;
    let kind = r.read_u8()?;
    let _pool_slot = r.read_u16()?;
    let tree_path = r.read_u32()?;
    let vert_count = r.read_u32()? as usize;
    let vert_offset = r.read_u32()? as usize;
    let tree_offset = r.read_u32()? as usize;

    let mut has_brake_wall = false;
    let mut brake_wall = None;
    let mut water_volumes = Vec::new();
    let mut wet_water_volumes = Vec::new();

    // Root chunk (`kind == 3`) holds optional brake-wall and water-volume descriptors (`FUN_004fdff0`).
    if kind == 3 {
        let mut wall_off = 0usize;
        match version {
            1 => {
                has_brake_wall = vert_offset > 0x14;
                if has_brake_wall {
                    wall_off = 0x14;
                }
            }
            2 => {
                wall_off = r.read_u32()? as usize;
                has_brake_wall = wall_off != 0;
            }
            3 => {
                wall_off = r.read_u32()? as usize;
                let water_cnt = r.read_u32()? as usize;
                let water_off = r.read_u32()? as usize;
                has_brake_wall = wall_off != 0;
                if water_cnt > 0 && water_off > 0 {
                    parse_water_volumes(slice, water_off, water_cnt, &mut water_volumes)?;
                }
            }
            4 => {
                wall_off = r.read_u32()? as usize;
                let wet_water_cnt = r.read_u32()? as usize;
                let wet_water_off = r.read_u32()? as usize;
                let perm_water_cnt = r.read_u32()? as usize;
                let perm_water_off = r.read_u32()? as usize;
                has_brake_wall = wall_off != 0;
                if wet_water_cnt > 0 && wet_water_off > 0 {
                    parse_water_volumes(slice, wet_water_off, wet_water_cnt, &mut wet_water_volumes)?;
                }
                if perm_water_cnt > 0 && perm_water_off > 0 {
                    parse_water_volumes(slice, perm_water_off, perm_water_cnt, &mut water_volumes)?;
                }
            }
            _ => {}
        }
        if wall_off != 0 {
            if wall_off.checked_add(16).is_none_or(|end| end > slice.len()) {
                return Err(FormatError::UnexpectedEof {
                    offset: wall_off,
                    needed: 16,
                    available: slice.len().saturating_sub(wall_off),
                });
            }
            brake_wall = Some(parse_brake_wall(slice, wall_off)?);
        }
    }

    // Parse vertex pool (`vert_count * 12` bytes of `[f32; 3]`).
    let mut vertices = Vec::new();
    if vert_count > 0 {
        let vert_bytes = vert_count
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "col.vertices",
                detail: format!("overflowing vertex count {vert_count}"),
            })?;
        if vert_offset
            .checked_add(vert_bytes)
            .is_none_or(|end| end > slice.len())
        {
            return Err(FormatError::UnexpectedEof {
                offset: vert_offset,
                needed: vert_bytes,
                available: slice.len().saturating_sub(vert_offset),
            });
        }
        vertices.reserve(vert_count);
        let mut vr = Reader::new(slice);
        vr.seek(vert_offset)?;
        for _ in 0..vert_count {
            vertices.push(vr.read_vec3()?);
        }
    }

    // Walk the binary BVH starting at `tree_offset` (`FUN_004fd6b0`).
    // In `FUN_004fdff0`, root/chunk0 passes `param_3 = 0xffe00000` (stopping on external subchunk placeholders),
    // while subchunks (`kind == 1|2`) pass `param_3 = 0`.
    let stop_mask: u32 = if matches!(kind, 0 | 3) {
        0xFFE0_0000
    } else {
        0
    };
    let mut bvh_nodes = Vec::new();
    let mut triangles = Vec::new();
    if tree_offset < slice.len() && slice.len() - tree_offset >= BVH_NODE_SIZE {
        let tree_slice = &slice[tree_offset..];
        let mut visited_offsets = std::collections::HashMap::<usize, usize>::new();
        let mut active_offsets = std::collections::HashSet::<usize>::new();
        let mut leaf_cache = std::collections::HashMap::<(usize, usize), usize>::new();
        walk_bvh_node(
            tree_slice,
            0,
            stop_mask,
            vertices.len(),
            0,
            &mut visited_offsets,
            &mut active_offsets,
            &mut leaf_cache,
            &mut bvh_nodes,
            &mut triangles,
        )?;
    }

    Ok(ColChunk {
        file_offset: chunk_start,
        version,
        kind,
        tree_path,
        vertices,
        bvh_nodes,
        triangles,
        has_brake_wall,
        brake_wall,
        water_volumes,
        wet_water_volumes,
    })
}

const BRAKE_WALL_NODE_SIZE: usize = 24;

/// Parses the `.col` brake-wall binary tree at `wall_off`
/// (`RichardBurnsRally_SSE.exe!0x004e4220`, `0x004e3810`, `0x004e3a10`).
///
/// Provenance: rbr_sse_non4gb:0x004e4220, rbr_sse_non4gb:0x004e3810, rbr_sse_non4gb:0x004e3a10
fn parse_brake_wall(chunk_slice: &[u8], wall_off: usize) -> Result<BrakeWall> {
    let wall_slice = &chunk_slice[wall_off..];
    let mut r = Reader::new(wall_slice);
    let total_size = r.read_u32()? as usize;
    let vert_count = r.read_u32()? as usize;
    let verts_off = r.read_u32()? as usize;
    let tree_off = r.read_u32()? as usize;

    let bounded = if total_size >= 16 && total_size <= wall_slice.len() {
        &wall_slice[..total_size]
    } else {
        wall_slice
    };

    let vert_bytes = vert_count
        .checked_mul(8)
        .ok_or_else(|| FormatError::InvalidData {
            context: "col.brake_wall",
            detail: format!("overflowing brake-wall vertex count {vert_count}"),
        })?;
    if vert_count > 1_000_000
        || verts_off
            .checked_add(vert_bytes)
            .is_none_or(|end| end > bounded.len())
    {
        return Err(FormatError::InvalidData {
            context: "col.brake_wall",
            detail: format!("invalid brake-wall vertex pool (count={vert_count}, off={verts_off:#x})"),
        });
    }

    let mut vertices = Vec::with_capacity(vert_count);
    let mut vr = Reader::new(bounded);
    vr.seek(verts_off)?;
    for _ in 0..vert_count {
        vertices.push([vr.read_f32()?, vr.read_f32()?]);
    }

    let mut nodes = Vec::new();
    let mut leaf_segment_indices = Vec::new();
    let mut segments = Vec::new();
    let mut seg_dedup = std::collections::HashMap::<u16, usize>::new();

    if tree_off
        .checked_add(BRAKE_WALL_NODE_SIZE)
        .is_some_and(|end| end <= bounded.len())
    {
        let tree_slice = &bounded[tree_off..];
        let mut visited = std::collections::HashMap::<usize, usize>::new();
        let mut active = std::collections::HashSet::<usize>::new();
        let mut leaf_cache = std::collections::HashMap::<(usize, usize), (usize, usize)>::new();
        walk_brake_wall_node(
            tree_slice,
            0,
            &vertices,
            0,
            &mut visited,
            &mut active,
            &mut leaf_cache,
            &mut nodes,
            &mut leaf_segment_indices,
            &mut segments,
            &mut seg_dedup,
        )?;
    }

    Ok(BrakeWall {
        vertices,
        nodes,
        leaf_segment_indices,
        segments,
    })
}

#[allow(clippy::too_many_arguments)]
fn walk_brake_wall_node(
    tree_slice: &[u8],
    node_off: usize,
    vertices: &[[f32; 2]],
    depth: usize,
    visited: &mut std::collections::HashMap<usize, usize>,
    active: &mut std::collections::HashSet<usize>,
    leaf_cache: &mut std::collections::HashMap<(usize, usize), (usize, usize)>,
    nodes: &mut Vec<BrakeWallNode>,
    leaf_segment_indices: &mut Vec<usize>,
    segments: &mut Vec<BrakeWallSegment>,
    seg_dedup: &mut std::collections::HashMap<u16, usize>,
) -> Result<usize> {
    if active.contains(&node_off) {
        return Err(FormatError::InvalidData {
            context: "col.brake_wall",
            detail: format!("cyclic brake-wall BVH edge at offset {node_off:#x}"),
        });
    }
    if let Some(&existing) = visited.get(&node_off) {
        return Ok(existing);
    }
    if depth >= MAX_COL_BVH_DEPTH {
        return Err(FormatError::InvalidData {
            context: "col.brake_wall",
            detail: format!("brake-wall BVH depth exceeds limit ({MAX_COL_BVH_DEPTH})"),
        });
    }
    if nodes.len() >= MAX_BRAKE_WALL_NODES {
        return Err(FormatError::InvalidData {
            context: "col.brake_wall",
            detail: format!("brake-wall BVH node count exceeds limit ({MAX_BRAKE_WALL_NODES})"),
        });
    }
    if node_off
        .checked_add(BRAKE_WALL_NODE_SIZE)
        .is_none_or(|end| end > tree_slice.len())
    {
        return Err(FormatError::UnexpectedEof {
            offset: node_off,
            needed: BRAKE_WALL_NODE_SIZE,
            available: tree_slice.len().saturating_sub(node_off),
        });
    }

    let mut r = Reader::new(&tree_slice[node_off..node_off + BRAKE_WALL_NODE_SIZE]);
    let center = [r.read_f32()?, r.read_f32()?];
    let half_extents = [r.read_f32()?, r.read_f32()?];
    let leaf_count = r.read_u32()? as usize;
    let child_or_leaf_off = r.read_u32()? as usize;

    let my_idx = nodes.len();
    active.insert(node_off);
    visited.insert(node_off, my_idx);
    nodes.push(BrakeWallNode {
        center,
        half_extents,
        leaf_start: 0,
        leaf_count: 0,
        left_child: None,
        right_child: None,
    });

    if leaf_count == 0 {
        if child_or_leaf_off != 0
            && child_or_leaf_off
                .checked_add(2 * BRAKE_WALL_NODE_SIZE)
                .is_some_and(|end| end <= tree_slice.len())
        {
            let left = walk_brake_wall_node(
                tree_slice,
                child_or_leaf_off,
                vertices,
                depth + 1,
                visited,
                active,
                leaf_cache,
                nodes,
                leaf_segment_indices,
                segments,
                seg_dedup,
            )?;
            let right = walk_brake_wall_node(
                tree_slice,
                child_or_leaf_off + BRAKE_WALL_NODE_SIZE,
                vertices,
                depth + 1,
                visited,
                active,
                leaf_cache,
                nodes,
                leaf_segment_indices,
                segments,
                seg_dedup,
            )?;
            nodes[my_idx].left_child = Some(left);
            nodes[my_idx].right_child = Some(right);
        }
    } else if let Some(leaf_bytes) = leaf_count.checked_mul(2)
        && child_or_leaf_off
            .checked_add(leaf_bytes)
            .is_some_and(|end| end <= tree_slice.len())
    {
        if let Some(&(cached_start, cached_count)) = leaf_cache.get(&(child_or_leaf_off, leaf_count))
        {
            nodes[my_idx].leaf_start = cached_start;
            nodes[my_idx].leaf_count = cached_count;
        } else {
            if leaf_segment_indices.len().saturating_add(leaf_count) > MAX_BRAKE_WALL_LEAF_REFS {
                active.remove(&node_off);
                return Err(FormatError::InvalidData {
                    context: "col.brake_wall",
                    detail: "brake-wall leaf reference count exceeds budget".to_string(),
                });
            }
            let leaf_start = leaf_segment_indices.len();
            let mut lr =
                Reader::new(&tree_slice[child_or_leaf_off..child_or_leaf_off + leaf_bytes]);
            for _ in 0..leaf_count {
                let raw = lr.read_u16()?;
                let idx = (raw & 0x3FFF) as usize;
                if idx + 3 >= vertices.len() {
                    continue;
                }
                let seg_idx = *seg_dedup.entry(raw).or_insert_with(|| {
                    let inner_a = vertices[idx];
                    let outer_a = vertices[idx + 1];
                    let inner_b = vertices[idx + 2];
                    let outer_b = vertices[idx + 3];
                    let dx = outer_b[0] - outer_a[0];
                    let dy = outer_b[1] - outer_a[1];
                    let len = (dx * dx + dy * dy).sqrt();
                    let inward_normal = if len > 1e-5 {
                        [dy / len, -dx / len]
                    } else {
                        [0.0, 1.0]
                    };
                    let id = segments.len();
                    segments.push(BrakeWallSegment {
                        inner_a,
                        inner_b,
                        outer_a,
                        outer_b,
                        inward_normal,
                        soft_only: (raw & 0x4000) != 0,
                        respawn_on_contact: (raw & 0x8000) != 0,
                    });
                    id
                });
                leaf_segment_indices.push(seg_idx);
            }
            let actual_count = leaf_segment_indices.len() - leaf_start;
            leaf_cache.insert((child_or_leaf_off, leaf_count), (leaf_start, actual_count));
            nodes[my_idx].leaf_start = leaf_start;
            nodes[my_idx].leaf_count = actual_count;
        }
    }

    active.remove(&node_off);
    Ok(my_idx)
}

fn parse_water_volumes(
    chunk_slice: &[u8],
    offset: usize,
    count: usize,
    out: &mut Vec<WaterVolume>,
) -> Result<()> {
    let needed = count
        .checked_mul(64)
        .ok_or_else(|| FormatError::InvalidData {
            context: "col.water",
            detail: format!("overflowing water volume count {count}"),
        })?;
    if offset
        .checked_add(needed)
        .is_none_or(|end| end > chunk_slice.len())
    {
        return Err(FormatError::UnexpectedEof {
            offset,
            needed,
            available: chunk_slice.len().saturating_sub(offset),
        });
    }
    let mut r = Reader::new(chunk_slice);
    r.seek(offset)?;
    out.reserve(count);
    for _ in 0..count {
        let v0 = r.read_vec4()?;
        let v1 = r.read_vec4()?;
        let v2 = r.read_vec4()?;
        let v3 = r.read_vec4()?;
        if ![v0, v1, v2, v3]
            .iter()
            .all(|v| v[0].is_finite() && v[1].is_finite() && v[2].is_finite())
        {
            return Err(FormatError::InvalidData {
                context: "col.water",
                detail: "non-finite water volume quad vertex".to_string(),
            });
        }
        out.push(WaterVolume {
            vertices: [v0, v1, v2, v3],
        });
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn walk_bvh_node(
    tree_slice: &[u8],
    node_rel_off: usize,
    stop_mask: u32,
    vert_count: usize,
    depth: usize,
    visited: &mut std::collections::HashMap<usize, usize>,
    active: &mut std::collections::HashSet<usize>,
    leaf_cache: &mut std::collections::HashMap<(usize, usize), usize>,
    nodes: &mut Vec<BvhNode>,
    triangles: &mut Vec<ColTriangle>,
) -> Result<usize> {
    if active.contains(&node_rel_off) {
        return Err(FormatError::InvalidData {
            context: "col.bvh",
            detail: format!("cyclic BVH node edge at offset {node_rel_off:#x}"),
        });
    }
    if let Some(&existing) = visited.get(&node_rel_off) {
        return Ok(existing);
    }
    if depth >= MAX_COL_BVH_DEPTH {
        return Err(FormatError::InvalidData {
            context: "col.bvh",
            detail: format!("BVH depth exceeds limit ({MAX_COL_BVH_DEPTH})"),
        });
    }
    if nodes.len() >= MAX_COL_NODES_PER_CHUNK {
        return Err(FormatError::InvalidData {
            context: "col.bvh",
            detail: format!("BVH node count exceeds limit ({MAX_COL_NODES_PER_CHUNK})"),
        });
    }
    if node_rel_off
        .checked_add(BVH_NODE_SIZE)
        .is_none_or(|end| end > tree_slice.len())
    {
        return Err(FormatError::UnexpectedEof {
            offset: node_rel_off,
            needed: BVH_NODE_SIZE,
            available: tree_slice.len().saturating_sub(node_rel_off),
        });
    }

    let mut r = Reader::new(&tree_slice[node_rel_off..node_rel_off + BVH_NODE_SIZE]);
    // `.col` BVH nodes store `[center_x, center_y, center_z, half_x, half_y, half_z]`
    // (verified to 1e-3 against subchunk vertex extents on real `.col` files).
    let center = r.read_vec3()?;
    let half = r.read_vec3()?;
    let aabb = Aabb {
        min: [center[0] - half[0], center[1] - half[1], center[2] - half[2]],
        max: [center[0] + half[0], center[1] + half[1], center[2] + half[2]],
    };
    let flags_raw = r.read_u32()?;
    let child_or_leaf_off = r.read_u32()?;

    let my_idx = nodes.len();
    visited.insert(node_rel_off, my_idx);

    if (stop_mask & flags_raw) != 0 {
        nodes.push(BvhNode {
            aabb,
            flags_raw,
            kind: BvhNodeKind::ExternalPlaceholder {
                raw_offset: child_or_leaf_off,
            },
        });
        return Ok(my_idx);
    }

    let tri_count = (flags_raw & 0x001F_FFFF) as usize;
    active.insert(node_rel_off);

    // Reserve slot first so children get stable indices.
    nodes.push(BvhNode {
        aabb,
        flags_raw,
        kind: BvhNodeKind::Internal {
            raw_child_offset: child_or_leaf_off,
            left_child: None,
            right_child: None,
        },
    });

    if tri_count == 0 {
        if child_or_leaf_off != 0 {
            let left_off = child_or_leaf_off as usize;
            if let Some(right_off) = left_off.checked_add(BVH_NODE_SIZE)
                && right_off
                    .checked_add(BVH_NODE_SIZE)
                    .is_some_and(|end| end <= tree_slice.len())
            {
                let left_idx = walk_bvh_node(
                    tree_slice,
                    left_off,
                    stop_mask,
                    vert_count,
                    depth + 1,
                    visited,
                    active,
                    leaf_cache,
                    nodes,
                    triangles,
                )?;
                let right_idx = walk_bvh_node(
                    tree_slice,
                    right_off,
                    stop_mask,
                    vert_count,
                    depth + 1,
                    visited,
                    active,
                    leaf_cache,
                    nodes,
                    triangles,
                )?;
                nodes[my_idx].kind = BvhNodeKind::Internal {
                    raw_child_offset: child_or_leaf_off,
                    left_child: Some(left_idx),
                    right_child: Some(right_idx),
                };
            }
        }
    } else {
        let leaf_off = child_or_leaf_off as usize;
        let needed = tri_count
            .checked_mul(LEAF_TRI_SIZE)
            .ok_or_else(|| FormatError::InvalidData {
                context: "col.bvh_leaf",
                detail: format!("overflowing leaf triangle count {tri_count}"),
            })?;
        if leaf_off
            .checked_add(needed)
            .is_none_or(|end| end > tree_slice.len())
        {
            active.remove(&node_rel_off);
            return Err(FormatError::UnexpectedEof {
                offset: leaf_off,
                needed,
                available: tree_slice.len().saturating_sub(leaf_off),
            });
        }
        let first_tri = if let Some(&cached_first) = leaf_cache.get(&(leaf_off, tri_count)) {
            cached_first
        } else {
            if triangles.len().saturating_add(tri_count) > MAX_COL_TRIS_PER_CHUNK {
                active.remove(&node_rel_off);
                return Err(FormatError::InvalidData {
                    context: "col.bvh_leaf",
                    detail: format!(
                        "chunk triangle count exceeds limit ({MAX_COL_TRIS_PER_CHUNK})"
                    ),
                });
            }
            let first = triangles.len();
            let mut lr = Reader::new(&tree_slice[leaf_off..leaf_off + needed]);
            for _ in 0..tri_count {
                let i0 = lr.read_u16()?;
                let i1 = lr.read_u16()?;
                let i2 = lr.read_u16()?;
                if i0 as usize >= vert_count
                    || i1 as usize >= vert_count
                    || i2 as usize >= vert_count
                {
                    active.remove(&node_rel_off);
                    return Err(FormatError::InvalidData {
                        context: "col.bvh_leaf",
                        detail: format!(
                            "triangle vertex index ({i0}, {i1}, {i2}) out of range (vert_count={vert_count})"
                        ),
                    });
                }
                let flags = lr.read_u32()?;
                let material_maps = lr.read_array::<2>()?;
                let packed_uvs = lr.read_array::<6>()?;
                triangles.push(ColTriangle {
                    indices: [i0, i1, i2],
                    flags_raw: flags,
                    material_maps,
                    packed_uvs,
                });
            }
            leaf_cache.insert((leaf_off, tri_count), first);
            first
        };
        nodes[my_idx].kind = BvhNodeKind::Leaf {
            first_tri,
            tri_count,
        };
    }

    active.remove(&node_rel_off);
    Ok(my_idx)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_magic() {
        assert!(matches!(
            ColFile::parse(b"NOPE000000000000"),
            Err(FormatError::InvalidMagic { .. })
        ));
    }

    #[test]
    fn water_volume_point_in_quad_checks_xy_and_elevation() {
        let wv = WaterVolume {
            vertices: [
                [10.0, 20.0, 5.5, 0.0],
                [20.0, 20.0, 5.5, 0.0],
                [20.0, 30.0, 5.5, 0.0],
                [10.0, 30.0, 5.5, 0.0],
            ],
        };
        assert_eq!(wv.surface_z_if_inside(15.0, 25.0), Some(5.5));
        assert_eq!(wv.surface_z_if_inside(9.0, 25.0), None);
        assert_eq!(wv.surface_z_if_inside(15.0, 31.0), None);
        // `A1-O5-3`: NaN query coords or non-finite quad vertices must return `None` / `Err`.
        assert_eq!(wv.surface_z_if_inside(f32::NAN, 25.0), None);
        assert_eq!(wv.surface_z_if_inside(15.0, f32::INFINITY), None);
        let nan_wv = WaterVolume {
            vertices: [
                [f32::NAN, 20.0, 5.5, 1.0],
                [20.0, 20.0, 5.5, 1.0],
                [20.0, 30.0, 5.5, 1.0],
                [10.0, 30.0, 5.5, 1.0],
            ],
        };
        assert_eq!(nan_wv.surface_z_if_inside(15.0, 25.0), None);
        assert!(nan_wv.xy_bounds().0[0].is_nan());
        let mut raw_nan = Vec::with_capacity(64);
        for v in &nan_wv.vertices {
            for &c in v {
                raw_nan.extend_from_slice(&c.to_le_bytes());
            }
        }
        let mut parsed_w = Vec::new();
        assert!(parse_water_volumes(&raw_nan, 0, 1, &mut parsed_w).is_err());
    }

    #[test]
    fn parses_synthetic_brake_wall_tree() {
        // 4 points (2 pairs): inner0=(0,10), outer0=(0,0), inner1=(10,10), outer1=(10,0).
        // Outer segment (0,0)->(10,0) has dx=10, dy=0 -> inward normal (0, -1)...
        // Wait: (10,0)->(0,0) has dx=-10, dy=0 -> inward normal (0, +1) pointing toward inner y=10!
        let pts: [[f32; 2]; 4] = [[10.0, 10.0], [10.0, 0.0], [0.0, 10.0], [0.0, 0.0]];
        let verts_off: u32 = 16;
        let tree_off: u32 = 16 + (pts.len() as u32) * 8; // 48
        let leaf_indices_rel: u32 = 24; // right after 24-byte root node
        let total_size: u32 = tree_off + 24 + 2;

        let mut buf = Vec::new();
        buf.extend_from_slice(&total_size.to_le_bytes());
        buf.extend_from_slice(&(pts.len() as u32).to_le_bytes());
        buf.extend_from_slice(&verts_off.to_le_bytes());
        buf.extend_from_slice(&tree_off.to_le_bytes());
        for [x, y] in pts {
            buf.extend_from_slice(&x.to_le_bytes());
            buf.extend_from_slice(&y.to_le_bytes());
        }
        // 24-byte leaf root node: center=(5,5), half=(6,6), leaf_count=1, indices_off=24.
        for f in [5.0f32, 5.0, 6.0, 6.0] {
            buf.extend_from_slice(&f.to_le_bytes());
        }
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&leaf_indices_rel.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());

        let bw = parse_brake_wall(&buf, 0).expect("parse synthetic brake wall");
        assert_eq!(bw.vertices.len(), 4);
        assert_eq!(bw.segments.len(), 1);
        assert_eq!(bw.segments[0].outer_a, [10.0, 0.0]);
        assert_eq!(bw.segments[0].outer_b, [0.0, 0.0]);
        assert!((bw.segments[0].inward_normal[1] - 1.0).abs() < 1e-5);
        assert!(!bw.segments[0].soft_only);
    }
}
