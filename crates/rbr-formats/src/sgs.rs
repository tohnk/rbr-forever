//! `.sgs` HedgeHog3D character / skeleton / skinned mesh parser and linear-blend skinning evaluator.
//!
//! Independently derived from `HedgeHog3D.dll` and `LocoMotion.dll`:
//! - `HedgeHog3D.dll!0x100072a0` (`CHH_3dsMaxCharacterLoader::LoadCharacterFromBuf`)
//! - `HedgeHog3D.dll!0x1000b490` (skinned character mesh loader; chunk `(0, 1|2|3)`)
//! - `HedgeHog3D.dll!0x1000bb50` (skin init TM, bone inverse-bind matrices, 32B per-vertex weights)
//! - `HedgeHog3D.dll!0x1007f4c0` (4-bone linear-blend skinning vertex kernel; bone offsets = `idx * 64`, `-64` unused)
//! - `LocoMotion.dll!0x10015280` / `0x10014c20` (bone hierarchy chunk `(18, 0)`)
//!
//! Verified across all 153 shipped `.sgs` character files under `SGS/`.

use std::collections::BTreeMap;

use crate::reader::Reader;
use crate::sga::{SgaAnimation, read_locomotion_mat4};
use crate::sgc::{
    SGC_MAGIC, SgcFaceBlock, SgcMaterial, SgcPrs, SgcTransformNode, parse_material_full,
    parse_transform_node_full, read_prs, SgcChunkKind,
};
use crate::{FormatError, Result};

/// One bone node from an `.sgs` skeleton hierarchy chunk `(18, 0)` (`LocoMotion.dll!0x10014c20`).
#[derive(Debug, Clone, PartialEq)]
pub struct SgsHierarchyBone {
    pub name: String,
    pub name_lower: String,
    pub bone_id: u32,
    pub parent_id: u32,
    /// Parent-relative 4×4 local transform matrix (`cols[col][row]`).
    pub local_matrix: [[f32; 4]; 4],
    pub flags: u32,
}

/// One skin bone entry inside `SgsSkinData` (`HedgeHog3D.dll!0x1000bb50`).
#[derive(Debug, Clone, PartialEq)]
pub struct SgsSkinBone {
    pub name: String,
    pub name_lower: String,
    /// Bone bind-pose world matrix (`bone_init_tm`, column-major `cols[col][row]`).
    pub init_matrix: [[f32; 4]; 4],
    /// Precomputed inverse of `init_matrix` (`inv(bone_init_tm)`).
    pub inv_init_matrix: [[f32; 4]; 4],
}

/// One 32-byte per-vertex skin weight record (`HedgeHog3D.dll!0x1000bb50` & `0x1007f4c0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgsSkinVertexWeight {
    pub weights: [f32; 4],
    /// Bone indices (`0..bones.len()`, or `-1` when unused — stored on disk as `idx * 64` or `-64`).
    pub bone_indices: [i16; 4],
}

/// Complete skinning modifier payload attached to an `.sgs` mesh (`sub == 2`).
#[derive(Debug, Clone, PartialEq)]
pub struct SgsSkinData {
    /// Mesh bind-pose transform (`skin_init_tm`, column-major `cols[col][row]`).
    pub skin_init_matrix: [[f32; 4]; 4],
    pub bones: Vec<SgsSkinBone>,
    pub vertex_weights: Vec<SgsSkinVertexWeight>,
}

/// One geometry mesh inside an `.sgs` character file (`HedgeHog3D.dll!0x1000b490`).
#[derive(Debug, Clone, PartialEq)]
pub struct SgsMesh {
    pub subtype: u32,
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    pub object_offset: SgcPrs,
    pub node_matrix: [[f32; 4]; 4],
    pub aabb_min: [f32; 3],
    pub aabb_max: [f32; 3],
    pub stream_flags: u32,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub colors_bgra: Vec<u32>,
    pub indices: Vec<u16>,
    pub face_blocks: Vec<SgcFaceBlock>,
    pub skin: Option<SgsSkinData>,
}

/// Posed vertex positions and normals returned by [`SgsCharacter::evaluate_pose`].
#[derive(Debug, Clone)]
pub struct SgsPosedMesh {
    pub mesh_index: usize,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
}

/// Complete parsed `.sgs` character asset (`HedgeHog3D.dll!0x100072a0`).
///
/// Provenance: hedgehog3d_dll:0x100072a0, hedgehog3d_dll:0x1000b490, hedgehog3d_dll:0x1000bb50, hedgehog3d_dll:0x1007f4c0
#[derive(Debug, Clone)]
pub struct SgsCharacter {
    pub start_time: f32,
    pub end_time: f32,
    pub bones: Vec<SgsHierarchyBone>,
    pub materials: Vec<SgcMaterial>,
    pub meshes: Vec<SgsMesh>,
    pub transform_nodes: Vec<SgcTransformNode>,
}

impl SgsCharacter {
    /// Parses a complete `.sgs` character file from bytes.
    ///
    /// Handles all 153 shipped `.sgs` files, including the 2 Warthog 3ds Max exporter-bugged
    /// trailing `t=22` shape chunks (`REDBULL_prize_01.sgs`, `moose_01.sgs`) whose written
    /// `payload_size` stops before an unframed tail.
    ///
    /// Provenance: hedgehog3d_dll:0x100072a0, hedgehog3d_dll:0x1000b490, hedgehog3d_dll:0x1000bb50, locomotion_dll:0x10014c20, locomotion_dll:0x10015280
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<23>()?;
        if &magic != SGC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "|-|3<|&3|-|()& 5<3|\\|3\\0",
                actual: format!("{magic:02x?}"),
            });
        }

        let mut start_time = 0.0f32;
        let mut end_time = 0.0f32;
        let mut bones = Vec::new();
        let mut materials = Vec::new();
        let mut meshes = Vec::new();
        let mut transform_nodes = Vec::new();

        while !r.is_eof() {
            if r.remaining() < 12 {
                break;
            }
            let hdr_size = r.read_u32()? as usize;
            if !(8..=256).contains(&hdr_size) || hdr_size > r.remaining() {
                // Two shipped legacy files (`REDBULL_prize_01.sgs`, `moose_01.sgs`) end with a
                // 3ds Max exporter bug where a final `(22, 0)` shape chunk omits its trailing bbox/
                // geometry bytes from `payload_size`. If we already parsed valid scene metadata,
                // stop cleanly at the unframed tail.
                if !bones.is_empty() || !meshes.is_empty() || !materials.is_empty() {
                    break;
                }
                return Err(FormatError::InvalidData {
                    context: "sgs",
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
            if payload_size > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: payload_size,
                    available: r.remaining(),
                });
            }
            let payload = r.read_bytes(payload_size)?;

            match (chunk_type, chunk_id) {
                (20, 0) => {
                    let mut pr = Reader::new(payload);
                    if pr.remaining() >= 8 {
                        start_time = pr.read_f32()?;
                        end_time = pr.read_f32()?;
                    }
                }
                (18, 0) => {
                    bones = parse_hierarchy_chunk(payload)?;
                }
                (5, 18) => {
                    materials.push(parse_material_full(payload)?);
                }
                (0, sub @ 1..=3) => {
                    meshes.push(parse_sgs_mesh(sub, payload)?);
                }
                (3, id @ (13 | 14)) | (22, id @ 0) => {
                    let kind = SgcChunkKind::from_pair(chunk_type, id);
                    if let Ok(node) = parse_transform_node_full(kind, payload) {
                        transform_nodes.push(node);
                    }
                }
                _ => {}
            }
        }

        Ok(Self {
            start_time,
            end_time,
            bones,
            materials,
            meshes,
            transform_nodes,
        })
    }

    /// Evaluates per-bone parent-relative local matrices keyed by bone ID (in `.sgs` raw units)
    /// using rest pose overridden by any matching tracks in `anim` at absolute clip `time`.
    #[must_use]
    pub fn evaluate_bone_local_matrices_by_id(
        &self,
        anim: Option<&SgaAnimation>,
        time: f32,
        looping: bool,
    ) -> BTreeMap<u32, [[f32; 4]; 4]> {
        let mut locals = BTreeMap::new();
        for b in &self.bones {
            let local = anim
                .and_then(|a| a.sample_bone_matrix(&b.name_lower, time, looping))
                .unwrap_or(b.local_matrix);
            locals.insert(b.bone_id, local);
        }
        locals
    }

    /// Resolves hierarchical world-space bone matrices from explicit parent-relative `locals`
    /// keyed by bone ID (in `.sgs` raw units).
    #[must_use]
    pub fn resolve_world_matrices_from_locals(
        &self,
        locals: &BTreeMap<u32, [[f32; 4]; 4]>,
    ) -> BTreeMap<u32, [[f32; 4]; 4]> {
        let mut by_id: BTreeMap<u32, (&SgsHierarchyBone, [[f32; 4]; 4])> = BTreeMap::new();
        for b in &self.bones {
            let local = locals.get(&b.bone_id).copied().unwrap_or(b.local_matrix);
            by_id.insert(b.bone_id, (b, local));
        }

        let mut world_by_id: BTreeMap<u32, [[f32; 4]; 4]> = BTreeMap::new();
        for b in &self.bones {
            resolve_bone_world(b.bone_id, &by_id, &mut world_by_id);
        }
        world_by_id
    }

    /// Evaluates hierarchical bone world matrices keyed by bone ID (in `.sgs` raw units)
    /// using rest pose overridden by any matching tracks in `anim` at absolute clip `time`.
    #[must_use]
    pub fn evaluate_bone_world_matrices_by_id(
        &self,
        anim: Option<&SgaAnimation>,
        time: f32,
        looping: bool,
    ) -> BTreeMap<u32, [[f32; 4]; 4]> {
        let locals = self.evaluate_bone_local_matrices_by_id(anim, time, looping);
        self.resolve_world_matrices_from_locals(&locals)
    }

    /// Evaluates hierarchical bone world matrices (in `.sgs` raw units, typically millimeters)
    /// using rest pose overridden by any matching tracks in `anim` at `time`.
    ///
    /// Provenance: locomotion_dll:0x10014c20, locomotion_dll:0x10014660
    #[must_use]
    pub fn evaluate_bone_world_matrices(
        &self,
        anim: Option<&SgaAnimation>,
        time: f32,
        looping: bool,
    ) -> BTreeMap<String, [[f32; 4]; 4]> {
        let world_by_id = self.evaluate_bone_world_matrices_by_id(anim, time, looping);
        let mut out = BTreeMap::new();
        for b in &self.bones {
            if let Some(&w) = world_by_id.get(&b.bone_id) {
                out.insert(b.name_lower.clone(), w);
            }
        }
        out
    }

    /// Returns a named bone's evaluated world-space origin `(x, y, z)` scaled by `scale` at
    /// absolute clip `time` (case-insensitive bone name lookup).
    #[must_use]
    pub fn bone_world_position(
        &self,
        anim: Option<&SgaAnimation>,
        time: f32,
        looping: bool,
        scale: f32,
        bone_name: &str,
    ) -> Option<[f32; 3]> {
        let target = bone_name.to_ascii_lowercase();
        let worlds = self.evaluate_bone_world_matrices(anim, time, looping);
        let m = worlds.get(&target)?;
        Some([m[3][0] * scale, m[3][1] * scale, m[3][2] * scale])
    }

    /// Returns a named bone's evaluated world-space origin `(x, y, z)` scaled by `scale` at
    /// clip-relative `elapsed_s` seconds from `anim.start_time`.
    #[must_use]
    pub fn bone_world_position_elapsed(
        &self,
        anim: Option<&SgaAnimation>,
        elapsed_s: f32,
        looping: bool,
        scale: f32,
        bone_name: &str,
    ) -> Option<[f32; 3]> {
        let time = anim.map_or(elapsed_s, |a| {
            if elapsed_s.is_finite() {
                a.start_time + elapsed_s
            } else {
                a.start_time
            }
        });
        self.bone_world_position(anim, time, looping, scale, bone_name)
    }

    /// Evaluates linear-blend skinning (`HedgeHog3D.dll!0x1007f4c0`) and animated unskinned
    /// hierarchy meshes (`subtype == 1`, e.g. `SGS/rescuechopper.sgs`) for all meshes at
    /// clip-relative `elapsed_s` seconds from `anim.start_time`.
    #[must_use]
    pub fn evaluate_pose_elapsed(
        &self,
        anim: Option<&SgaAnimation>,
        elapsed_s: f32,
        looping: bool,
        scale: f32,
    ) -> Vec<SgsPosedMesh> {
        let time = anim.map_or(elapsed_s, |a| {
            if elapsed_s.is_finite() {
                a.start_time + elapsed_s
            } else {
                a.start_time
            }
        });
        self.evaluate_pose(anim, time, looping, scale)
    }

    /// Evaluates linear-blend skinning (`HedgeHog3D.dll!0x1007f4c0`) and animated unskinned
    /// hierarchy meshes (`subtype == 1`) for all meshes at absolute clip `time`, scaling output
    /// vertices by `scale` (`0.001` converts `.sgs` millimeters to RBR meters).
    ///
    /// Provenance: hedgehog3d_dll:0x10005890, hedgehog3d_dll:0x1007f4c0
    #[must_use]
    pub fn evaluate_pose(
        &self,
        anim: Option<&SgaAnimation>,
        time: f32,
        looping: bool,
        scale: f32,
    ) -> Vec<SgsPosedMesh> {
        let world_by_id = self.evaluate_bone_world_matrices_by_id(anim, time, looping);
        self.skin_pose_from_bone_worlds(&world_by_id, scale)
    }

    /// Skins all meshes in this `.sgs` character from pre-resolved (e.g. IK/shake-adjusted)
    /// bone world matrices keyed by bone ID (`HedgeHog3D.dll!0x10005890`, `0x1007f4c0`).
    ///
    /// Provenance: hedgehog3d_dll:0x10005890, hedgehog3d_dll:0x1007f4c0
    #[must_use]
    pub fn skin_pose_from_bone_worlds(
        &self,
        world_by_id: &BTreeMap<u32, [[f32; 4]; 4]>,
        scale: f32,
    ) -> Vec<SgsPosedMesh> {
        let mut bone_worlds = BTreeMap::new();
        for b in &self.bones {
            if let Some(&w) = world_by_id.get(&b.bone_id) {
                bone_worlds.insert(b.name_lower.clone(), w);
            }
        }
        let mut posed = Vec::with_capacity(self.meshes.len());

        for (mesh_index, mesh) in self.meshes.iter().enumerate() {
            let mut out_pos = Vec::with_capacity(mesh.positions.len());
            let mut out_nrm = Vec::with_capacity(mesh.normals.len());

            if let Some(skin) = &mesh.skin
                && skin.vertex_weights.len() == mesh.positions.len()
            {
                let mut skin_mats = Vec::with_capacity(skin.bones.len());
                for sb in &skin.bones {
                    let bw = bone_worlds
                        .get(&sb.name_lower)
                        .copied()
                        .unwrap_or(sb.init_matrix);
                    // Column-vector form of HedgeHog3D.dll!0x10005890:
                    // skin_mat = bone_world * inv(bone_init) * skin_init
                    let m = mat4_mul(&mat4_mul(&bw, &sb.inv_init_matrix), &skin.skin_init_matrix);
                    skin_mats.push(m);
                }

                for (vi, &p) in mesh.positions.iter().enumerate() {
                    let n = mesh.normals.get(vi).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let sw = &skin.vertex_weights[vi];
                    let mut acc_p = [0.0f32; 3];
                    let mut acc_n = [0.0f32; 3];
                    let mut total_w = 0.0f32;

                    for k in 0..4 {
                        let bi = sw.bone_indices[k];
                        let w = sw.weights[k];
                        if bi >= 0 && (bi as usize) < skin_mats.len() && w > 0.0 {
                            let m = &skin_mats[bi as usize];
                            let tp = transform_point(m, p);
                            let tn = transform_dir(m, n);
                            acc_p[0] += tp[0] * w;
                            acc_p[1] += tp[1] * w;
                            acc_p[2] += tp[2] * w;
                            acc_n[0] += tn[0] * w;
                            acc_n[1] += tn[1] * w;
                            acc_n[2] += tn[2] * w;
                            total_w += w;
                        }
                    }

                    if total_w <= 1e-6 {
                        acc_p = p;
                        acc_n = n;
                    }
                    out_pos.push([acc_p[0] * scale, acc_p[1] * scale, acc_p[2] * scale]);
                    out_nrm.push(normalize3(acc_n));
                }
            } else {
                // Unskinned hierarchy mesh (`subtype == 1`, e.g. `SGS/rescuechopper.sgs`
                // `default`, `rotor`, `Stretcher`, `Cable`, `rotor_b`): resolve animated bone
                // world matrix by `node_id` (falling back to bone name, then static `node_matrix`),
                // then multiply by `ObjectOffsetTM`.
                let node_world = world_by_id
                    .get(&mesh.node_id)
                    .copied()
                    .or_else(|| bone_worlds.get(&mesh.name.to_ascii_lowercase()).copied())
                    .unwrap_or(mesh.node_matrix);
                let m = mat4_mul(&node_world, &mesh.object_offset.to_col_major_mat4());
                for (vi, &p) in mesh.positions.iter().enumerate() {
                    let n = mesh.normals.get(vi).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let tp = transform_point(&m, p);
                    let tn = normalize3(transform_dir(&m, n));
                    out_pos.push([tp[0] * scale, tp[1] * scale, tp[2] * scale]);
                    out_nrm.push(tn);
                }
            }

            posed.push(SgsPosedMesh {
                mesh_index,
                positions: out_pos,
                normals: out_nrm,
            });
        }

        posed
    }
}

fn resolve_bone_world(
    bone_id: u32,
    by_id: &BTreeMap<u32, (&SgsHierarchyBone, [[f32; 4]; 4])>,
    cache: &mut BTreeMap<u32, [[f32; 4]; 4]>,
) -> [[f32; 4]; 4] {
    if let Some(&m) = cache.get(&bone_id) {
        return m;
    }
    let mut chain = Vec::new();
    let mut cur = bone_id;
    for _ in 0..64 {
        if let Some(&cached) = cache.get(&cur) {
            let mut acc = cached;
            for mat in chain.into_iter().rev() {
                acc = mat4_mul(&acc, &mat);
            }
            cache.insert(bone_id, acc);
            return acc;
        }
        let Some(&(bone, local)) = by_id.get(&cur) else {
            break;
        };
        chain.push(local);
        if bone.parent_id == u32::MAX || bone.parent_id == cur || !by_id.contains_key(&bone.parent_id)
        {
            break;
        }
        cur = bone.parent_id;
    }
    let mut acc = MAT4_IDENTITY;
    for mat in chain.into_iter().rev() {
        acc = mat4_mul(&acc, &mat);
    }
    cache.insert(bone_id, acc);
    acc
}

/// Parses bone hierarchy chunk `(18, 0)` per `LocoMotion.dll!0x10014c20`.
fn parse_hierarchy_chunk(payload: &[u8]) -> Result<Vec<SgsHierarchyBone>> {
    let mut r = Reader::new(payload);
    if r.remaining() < 4 {
        return Ok(Vec::new());
    }
    let count = r.read_u32()? as usize;
    let mut bones = Vec::with_capacity(count.min(1024));
    for _ in 0..count {
        if r.remaining() < 12 {
            break;
        }
        let shs = r.read_u32()? as usize;
        if shs < 8 || shs > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "sgs.hierarchy",
                detail: format!("invalid bone subchunk header size {shs}"),
            });
        }
        let _sh = r.read_bytes(shs)?;
        let splen = r.read_u32()? as usize;
        let spl = r.read_bytes(splen)?;
        let mut sr = Reader::new(spl);
        let name = sr.read_cstr()?;
        let bone_id = sr.read_u32()?;
        let parent_id = sr.read_u32()?;
        let local_matrix = read_locomotion_mat4(&mut sr)?;
        let flags = if sr.remaining() >= 4 {
            sr.read_u32()?
        } else {
            0
        };
        let name_lower = name.to_ascii_lowercase();
        bones.push(SgsHierarchyBone {
            name,
            name_lower,
            bone_id,
            parent_id,
            local_matrix,
            flags,
        });
    }
    Ok(bones)
}

/// Parses an `.sgs` character geometry chunk `(0, 1|2|3)` per `HedgeHog3D.dll!0x1000b490` & `0x1000bb50`.
fn parse_sgs_mesh(subtype: u32, payload: &[u8]) -> Result<SgsMesh> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let node_id = r.read_u32()?;
    let parent_id = r.read_u32()?;
    let object_offset = read_prs(&mut r)?;
    let node_matrix = read_locomotion_mat4(&mut r)?;
    let aabb_min = r.read_vec3()?;
    let aabb_max = r.read_vec3()?;

    let vertex_count = r.read_u32()? as usize;
    let stream_flags = r.read_u32()?;

    let mut positions = Vec::new();
    let mut normals = Vec::new();
    if (stream_flags & 0x01) != 0 {
        let need = vertex_count.saturating_mul(24);
        if need > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: need,
                available: r.remaining(),
            });
        }
        positions.reserve(vertex_count);
        normals.reserve(vertex_count);
        for _ in 0..vertex_count {
            positions.push(r.read_vec3()?);
            normals.push(r.read_vec3()?);
        }
    }

    let mut uvs = Vec::new();
    if (stream_flags & 0x04) != 0 {
        let need = vertex_count.saturating_mul(8);
        if need > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: need,
                available: r.remaining(),
            });
        }
        uvs.reserve(vertex_count);
        for _ in 0..vertex_count {
            uvs.push([r.read_f32()?, r.read_f32()?]);
        }
    }

    let mut colors_bgra = Vec::new();
    if (stream_flags & 0x10) != 0 {
        let need = vertex_count.saturating_mul(4);
        if need > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: need,
                available: r.remaining(),
            });
        }
        colors_bgra.reserve(vertex_count);
        for _ in 0..vertex_count {
            colors_bgra.push(r.read_u32()?);
        }
    }

    let tri_count = r.read_u32()? as usize;
    let index_count = tri_count
        .checked_mul(3)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sgs.mesh",
            detail: format!("overflowing triangle count {tri_count}"),
        })?;
    let idx_bytes = index_count
        .checked_mul(2)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sgs.mesh",
            detail: format!("overflowing index count {index_count}"),
        })?;
    if idx_bytes > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: idx_bytes,
            available: r.remaining(),
        });
    }
    let mut indices = Vec::with_capacity(index_count);
    for _ in 0..index_count {
        let idx = r.read_u16()?;
        if usize::from(idx) >= positions.len() {
            return Err(FormatError::InvalidData {
                context: "sgs.mesh",
                detail: format!(
                    "mesh '{name}' index {idx} out of bounds for {} vertices",
                    positions.len()
                ),
            });
        }
        indices.push(idx);
    }

    let fb_count = r.read_u32()? as usize;
    if fb_count > 4096 || fb_count.saturating_mul(17) > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "sgs.mesh",
            detail: format!("implausible face block count {fb_count} in '{name}'"),
        });
    }
    let mut face_blocks = Vec::with_capacity(fb_count);
    for _ in 0..fb_count {
        let material_name = r.read_cstr()?;
        let prim_count = r.read_u32()?;
        let min_vertex_index = r.read_u32()?;
        let num_vertices = r.read_u32()?;
        let start_index = r.read_u32()?;
        let end_idx =
            (start_index as usize).saturating_add((prim_count as usize).saturating_mul(3));
        if end_idx > indices.len() {
            return Err(FormatError::InvalidData {
                context: "sgs.mesh.faceblock",
                detail: format!(
                    "mesh '{name}' faceblock '{material_name}' range {start_index}+{}*3 exceeds {} indices",
                    prim_count,
                    indices.len()
                ),
            });
        }
        face_blocks.push(SgcFaceBlock {
            material_name,
            prim_count,
            min_vertex_index,
            num_vertices,
            start_index,
        });
    }

    // Per HedgeHog3D.dll!0x100072a0 -> 0x1000b490:
    // subtype == 1 => static; subtype == 2 => skinned (FUN_1000bb50); subtype == 3 => morph + skin.
    if subtype == 3 {
        let morph_count = r.read_u32()? as usize;
        let morph_verts = r.read_u32()? as usize;
        let per_morph = morph_verts
            .checked_mul(12)
            .and_then(|v| v.checked_add(1))
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgs.morph",
                detail: format!("overflowing morph table ({morph_count} x {morph_verts})"),
            })?;
        let skip = morph_count
            .checked_mul(per_morph)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgs.morph",
                detail: format!("overflowing morph table ({morph_count} x {morph_verts})"),
            })?;
        if skip > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: skip,
                available: r.remaining(),
            });
        }
        r.skip(skip)?;
    }

    let skin = if subtype == 2 || subtype == 3 {
        Some(parse_skin_data(&mut r)?)
    } else {
        None
    };

    Ok(SgsMesh {
        subtype,
        name,
        node_id,
        parent_id,
        object_offset,
        node_matrix,
        aabb_min,
        aabb_max,
        stream_flags,
        positions,
        normals,
        uvs,
        colors_bgra,
        indices,
        face_blocks,
        skin,
    })
}

/// Parses skinning data (`HedgeHog3D.dll!0x1000bb50` + `0x1007f4c0`).
fn parse_skin_data(r: &mut Reader<'_>) -> Result<SgsSkinData> {
    let skin_init_matrix = read_locomotion_mat4(r)?;
    let bone_count = r.read_u32()? as usize;
    if bone_count > 1024 || bone_count.saturating_mul(49) > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "sgs.skin",
            detail: format!("implausible skin bone count {bone_count}"),
        });
    }
    let mut bones = Vec::with_capacity(bone_count);
    for _ in 0..bone_count {
        let name = r.read_cstr()?;
        let init_matrix = read_locomotion_mat4(r)?;
        let inv_init_matrix = mat4_inverse(&init_matrix).unwrap_or(MAT4_IDENTITY);
        let name_lower = name.to_ascii_lowercase();
        bones.push(SgsSkinBone {
            name,
            name_lower,
            init_matrix,
            inv_init_matrix,
        });
    }

    let vert_count = r.read_u32()? as usize;
    let need = vert_count
        .checked_mul(32)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sgs.skin",
            detail: format!("overflowing skin vertex count {vert_count}"),
        })?;
    if need > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: need,
            available: r.remaining(),
        });
    }
    let mut vertex_weights = Vec::with_capacity(vert_count);
    for _ in 0..vert_count {
        let weights = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
        let mut bone_indices = [-1i16; 4];
        for slot in &mut bone_indices {
            let raw_off = r.read_i32()?;
            // On-disk bone indices are pre-multiplied by 64 (0x40), with -64 (-0x40) for unused.
            if raw_off == -64 {
                *slot = -1;
            } else if raw_off >= 0 && raw_off % 64 == 0 {
                let bone_idx = (raw_off / 64) as usize;
                if bone_idx >= bones.len() {
                    return Err(FormatError::InvalidData {
                        context: "sgs.skin",
                        detail: format!(
                            "skin bone index {bone_idx} (raw offset {raw_off}) out of bounds for {} bones",
                            bones.len()
                        ),
                    });
                }
                *slot = bone_idx as i16;
            } else {
                return Err(FormatError::InvalidData {
                    context: "sgs.skin",
                    detail: format!("invalid skin bone offset {raw_off}"),
                });
            }
        }
        vertex_weights.push(SgsSkinVertexWeight {
            weights,
            bone_indices,
        });
    }

    Ok(SgsSkinData {
        skin_init_matrix,
        bones,
        vertex_weights,
    })
}

const MAT4_IDENTITY: [[f32; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn mat4_mul(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0f32; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] = a[0][r] * b[c][0]
                + a[1][r] * b[c][1]
                + a[2][r] * b[c][2]
                + a[3][r] * b[c][3];
        }
    }
    out
}

/// General 4×4 Gauss-Jordan inverse on column-major matrices (`cols[col][row]`).
fn mat4_inverse(m: &[[f32; 4]; 4]) -> Option<[[f32; 4]; 4]> {
    let mut aug = [[0.0f64; 8]; 4];
    for r in 0..4 {
        for c in 0..4 {
            aug[r][c] = f64::from(m[c][r]);
        }
        aug[r][4 + r] = 1.0;
    }
    for i in 0..4 {
        let mut piv = i;
        let mut best = aug[i][i].abs();
        for (r, row) in aug.iter().enumerate().skip(i + 1) {
            let v = row[i].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if best < 1e-12 {
            return None;
        }
        aug.swap(i, piv);
        let div = aug[i][i];
        for cell in &mut aug[i] {
            *cell /= div;
        }
        let pivot_row = aug[i];
        for (r, row) in aug.iter_mut().enumerate() {
            if r == i {
                continue;
            }
            let factor = row[i];
            for c in 0..8 {
                row[c] -= factor * pivot_row[c];
            }
        }
    }
    let mut out = [[0.0f32; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            out[c][r] = aug[r][4 + c] as f32;
        }
    }
    Some(out)
}

fn transform_point(m: &[[f32; 4]; 4], p: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0],
        m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1],
        m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2],
    ]
}

fn transform_dir(m: &[[f32; 4]; 4], v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let len_sq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if len_sq > 1e-12 {
        let inv = len_sq.sqrt().recip();
        [v[0] * inv, v[1] * inv, v[2] * inv]
    } else {
        [0.0, 1.0, 0.0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_all_shipped_sgs_files_and_skins_marshal_with_countdown_sga() {
        let sgs_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGS");
        let sga_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGA");
        if !sgs_dir.exists() {
            return;
        }
        let mut count = 0usize;
        let mut skinned_meshes = 0usize;
        for entry in std::fs::read_dir(&sgs_dir).expect("read SGS dir") {
            let path = entry.expect("dir entry").path();
            if path.extension().and_then(|s| s.to_str()) != Some("sgs") {
                continue;
            }
            let data = std::fs::read(&path).expect("read .sgs");
            let ch = SgsCharacter::parse(&data)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", path.display()));
            skinned_meshes += ch.meshes.iter().filter(|m| m.skin.is_some()).count();
            count += 1;
        }
        assert!(count >= 150, "expected >=150 shipped .sgs files, got {count}");
        assert!(
            skinned_meshes >= 140,
            "expected >=140 skinned meshes across shipped .sgs files, got {skinned_meshes}"
        );

        // Discriminating test: evaluate `ar_marshal_00.sgs` posed by `anim_countdown.sga` at
        // two different timestamps and assert plausible standing human height (~1.6–2.0 m)
        // AND real vertex displacement between t=0.0 and t=4.0.
        let marshal_path = sgs_dir.join("ar_marshal_00.sgs");
        let countdown_path = sga_dir.join("anim_countdown.sga");
        if marshal_path.exists() && countdown_path.exists() {
            let ch = SgsCharacter::parse(&std::fs::read(marshal_path).unwrap()).unwrap();
            let anim = SgaAnimation::parse(&std::fs::read(countdown_path).unwrap()).unwrap();
            let p0 = ch.evaluate_pose(Some(&anim), 0.0, true, 0.001);
            let p4 = ch.evaluate_pose(Some(&anim), 4.0, true, 0.001);
            assert!(!p0.is_empty() && !p0[0].positions.is_empty());

            let min_y = p0[0].positions.iter().map(|v| v[1]).fold(f32::INFINITY, f32::min);
            let max_y = p0[0].positions.iter().map(|v| v[1]).fold(f32::NEG_INFINITY, f32::max);
            assert!(
                (-0.1..=0.2).contains(&min_y) && (1.5..=2.1).contains(&max_y),
                "unexpected skinned marshal Y bounds: [{min_y}, {max_y}]"
            );

            let max_delta = p0[0]
                .positions
                .iter()
                .zip(p4[0].positions.iter())
                .map(|(a, b)| {
                    let dx = a[0] - b[0];
                    let dy = a[1] - b[1];
                    let dz = a[2] - b[2];
                    (dx * dx + dy * dy + dz * dz).sqrt()
                })
                .fold(0.0f32, f32::max);
            assert!(
                max_delta > 0.15,
                "expected marshal limbs to move >0.15 m between t=0s and t=4s, got {max_delta:.4} m"
            );
        }
    }

    #[test]
    fn rescuechopper_unskinned_hierarchy_animates_and_takeoff_elapsed_starts_at_negative_8s() {
        let sgs_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGS/rescuechopper.sgs");
        let fly_in_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGA/rescuechopper_fly_in.sga");
        let takeoff_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGA/rescuechopper_takeoff.sga");
        if !sgs_path.exists() || !fly_in_path.exists() || !takeoff_path.exists() {
            return;
        }
        let chopper = SgsCharacter::parse(&std::fs::read(sgs_path).unwrap()).unwrap();
        let fly_in = SgaAnimation::parse(&std::fs::read(fly_in_path).unwrap()).unwrap();
        let takeoff = SgaAnimation::parse(&std::fs::read(takeoff_path).unwrap()).unwrap();
        assert_eq!(chopper.meshes.len(), 5);
        assert!(chopper.meshes.iter().all(|m| m.skin.is_none()));

        // 1. Unskinned `subtype == 1` meshes (`default`, `rotor`, `Stretcher`, ...) must move
        //    hundreds of meters during `rescuechopper_fly_in.sga` (0 s -> 10 s).
        let p0 = chopper.evaluate_pose_elapsed(Some(&fly_in), 0.0, false, 1.0);
        let p10 = chopper.evaluate_pose_elapsed(Some(&fly_in), 10.0, false, 1.0);
        let default_disp = ((p10[0].positions[0][0] - p0[0].positions[0][0]).powi(2)
            + (p10[0].positions[0][1] - p0[0].positions[0][1]).powi(2)
            + (p10[0].positions[0][2] - p0[0].positions[0][2]).powi(2))
        .sqrt();
        assert!(
            default_disp > 100.0,
            "rescuechopper unskinned body must move >100 m from t=0 to t=10 s, got {default_disp:.2} m"
        );
        let root_start = chopper
            .bone_world_position_elapsed(Some(&fly_in), 0.0, false, 1.0, "default")
            .expect("default bone");
        assert!(
            root_start[2] < -300.0,
            "fly_in starts ~357 m out in -Z, got {root_start:?}"
        );

        // 2. `rescuechopper_takeoff.sga` has `start_time = -8.0`: elapsed `0.0` samples `t = -8.0`
        //    (local Stretcher track `y ≈ -1.61 m`) and elapsed `8.0` samples `t = 0.0` (`y ≈ -6.49 m`),
        //    lowering the composed world `Stretcher` bone by ~4.9 m!
        assert!(
            (takeoff.start_time - (-8.0)).abs() < 1e-3,
            "expected rescuechopper_takeoff start_time=-8.0, got {}",
            takeoff.start_time
        );
        let local_start = takeoff
            .sample_bone_matrix_elapsed("Stretcher", 0.0, false)
            .expect("local Stretcher at elapsed=0");
        let local_low = takeoff
            .sample_bone_matrix_elapsed("Stretcher", 8.0, false)
            .expect("local Stretcher at elapsed=8");
        assert!(
            local_start[3][1] > -2.0 && local_low[3][1] < -6.0,
            "local Stretcher track must lower from ~-1.61 m (got {:.2}) to ~-6.49 m (got {:.2})",
            local_start[3][1],
            local_low[3][1]
        );
        let st_start = chopper
            .bone_world_position_elapsed(Some(&takeoff), 0.0, false, 1.0, "Stretcher")
            .expect("Stretcher world at elapsed=0");
        let st_low = chopper
            .bone_world_position_elapsed(Some(&takeoff), 8.0, false, 1.0, "Stretcher")
            .expect("Stretcher world at elapsed=8");
        assert!(
            st_start[1] - st_low[1] > 4.5,
            "world Stretcher must descend >4.5 m between elapsed=0 ({:.2}) and elapsed=8 ({:.2})",
            st_start[1],
            st_low[1]
        );
    }
}
