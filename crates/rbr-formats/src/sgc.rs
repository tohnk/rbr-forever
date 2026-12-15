//! `.sgc` / `.sgs` HedgeHog3D scene container and full car mesh/material parser.
//!
//! Independently derived from `HedgeHog3D.dll`:
//! - `0x1001f2a0` (`CHH_CarLoader::LoadCarFromBuf`)
//! - `0x100072a0` (`CHH_3dsMaxCharacterLoader::LoadCharacterFromBuf`)
//! - `0x1000a7c0` (`CHH_CarLoader::LoadShadowGeometry`), `0x1001fac0` / `0x1001fb30` (`s_*` -> `e_*` attachment)
//! - `0x1000acf0` (car mesh loader) & `0x1000b490` (`HH_3DSMAXLoaderUTILS::LoadGeomObject`)
//! - `0x1000c310` (transform node loader), `0x1000c7a0` (56-byte PRS), `0x1000c6c0` (48-byte 3×4 matrix)
//! - `0x100029d0` (node hierarchy transform composition) & `0x1007b0b0` (FaceBlock draw call)
//!
//! Framing:
//! - 23-byte magic header: `"|-|3<|&3|-|()& 5<3|\\|3\0"` ("HEDGEHOG SCENE" in leetspeak)
//! - Sequence of variable-header chunks until EOF:
//!   - `header_size: u32` (typically `12` bytes: `chunk_type: u32`, `chunk_id: u32`, `version: u32`)
//!   - `header: [u8; header_size]`
//!   - `payload_size: u32`
//!   - `payload: [u8; payload_size]`

use std::collections::BTreeMap;

use crate::reader::Reader;
use crate::{FormatError, Result};

/// Exact 23-byte `.sgc` / `.sgs` signature stored at `HedgeHog3D.dll!0x101af738`.
pub const SGC_MAGIC: &[u8; 23] = b"|-|3<|&3|-|()& 5<3|\\|3\0";

/// Known `.sgc` chunk classifications from `CHH_CarLoader::LoadCarFromBuf` (`0x1001f2a0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgcChunkKind {
    /// `(0, 1|2|3|4)`: mesh object (body, wheel, damage/internal mesh).
    Mesh(u32),
    /// `(2, 11)`: camera transform node (`RF-13`).
    Camera,
    /// `(3, 13|14)`: transform / dummy / bone node.
    TransformNode(u32),
    /// `(5, 18)`: material definition (name + shader/texture slots + Phong scalars).
    Material,
    /// `(6, 21)`: keyframe / animation track.
    Animation,
    /// `(14, 0)`: scene/exporter metadata.
    SceneMeta,
    /// `(16, 0)`: collision mesh (`c_<part>`, `RF-13`).
    CollisionMesh,
    /// `(17, 0)`: shadow volume (`RF-13`).
    ShadowVolume,
    /// `(19, 47)`: named `Point_*` helper node (`Point_antenna_01..16`, `Point_engine`, `Point_gearbox`, etc.).
    PointHelper,
    /// `(18, 0)` / `(20, 0)` / `(240, 15)`: header/skeleton/palette blocks.
    Aux(u32, u32),
    /// Unclassified `(type, id)`.
    Unknown(u32, u32),
}

impl SgcChunkKind {
    #[must_use]
    pub const fn from_pair(chunk_type: u32, chunk_id: u32) -> Self {
        match (chunk_type, chunk_id) {
            (0, id) => Self::Mesh(id),
            (2, 11) => Self::Camera,
            (3, id @ (13 | 14)) => Self::TransformNode(id),
            (5, 18) => Self::Material,
            (6, 21) => Self::Animation,
            (14, 0) => Self::SceneMeta,
            (16, 0) => Self::CollisionMesh,
            (17, 0) => Self::ShadowVolume,
            (19, 47) => Self::PointHelper,
            (18 | 20 | 240, id) => Self::Aux(chunk_type, id),
            _ => Self::Unknown(chunk_type, chunk_id),
        }
    }
}

/// Chunk directory entry in an `.sgc` file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SgcChunkIndex {
    pub kind: SgcChunkKind,
    pub chunk_type: u32,
    pub chunk_id: u32,
    pub version: u32,
    pub payload_offset: usize,
    pub payload_size: usize,
}

/// Decoded material header from chunk `(5, 18)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SgcMaterialHeader {
    pub name: String,
    pub flags_or_tex_kind: u32,
    pub primary_texture: Option<String>,
}

/// Decoded mesh/node header from chunk `(0, _)` or `(3, 13|14)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SgcNamedNodeHeader {
    pub kind: SgcChunkKind,
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    pub payload_offset: usize,
    pub payload_size: usize,
}

/// Complete parsed `.sgc` scene container (header/index pass).
#[derive(Debug, Clone)]
pub struct SgcFile {
    pub chunks: Vec<SgcChunkIndex>,
    pub materials: Vec<SgcMaterialHeader>,
    pub meshes: Vec<SgcNamedNodeHeader>,
    pub transform_nodes: Vec<SgcNamedNodeHeader>,
}

/// 56-byte PRS transform decoded by `HedgeHog3D.dll!0x1000c7a0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgcPrs {
    pub position: [f32; 3],
    pub rot_angle: f32,
    pub rot_axis: [f32; 3],
    pub scale: [f32; 3],
    pub scale_angle: f32,
    pub scale_axis: [f32; 3],
}

impl Default for SgcPrs {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            rot_angle: 0.0,
            rot_axis: [1.0, 0.0, 0.0],
            scale: [1.0, 1.0, 1.0],
            scale_angle: 0.0,
            scale_axis: [1.0, 0.0, 0.0],
        }
    }
}

impl SgcPrs {
    /// Converts this PRS transform into a column-major 4×4 matrix (`cols[col][row]`) matching
    /// `HedgeHog3D.dll!0x1000c7a0` + `0x1008d420`: `T * R1 * (R2 * S * R2^T)` (`RF-13`).
    #[must_use]
    pub fn to_col_major_mat4(&self) -> [[f32; 4]; 4] {
        let axis_angle_mat3 = |axis: [f32; 3], angle: f32| -> [[f32; 3]; 3] {
            let half = angle * 0.5;
            let (s, c) = half.sin_cos();
            let mut ax = axis;
            let len_sq = ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2];
            if len_sq > 1e-12 {
                let inv = len_sq.sqrt().recip();
                ax[0] *= inv;
                ax[1] *= inv;
                ax[2] *= inv;
            }
            let (qx, qy, qz, qw) = (ax[0] * s, ax[1] * s, ax[2] * s, c);
            let (xx, yy, zz) = (qx * qx, qy * qy, qz * qz);
            let (xy, xz, yz) = (qx * qy, qx * qz, qy * qz);
            let (wx, wy, wz) = (qw * qx, qw * qy, qw * qz);
            // Row-indexed 3×3 rotation matrix `m[row][col]` for column-vector `v' = R * v`.
            [
                [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
                [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
                [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
            ]
        };
        let mul3 = |a: [[f32; 3]; 3], b: [[f32; 3]; 3]| -> [[f32; 3]; 3] {
            let mut out = [[0.0f32; 3]; 3];
            for r in 0..3 {
                for c in 0..3 {
                    out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
                }
            }
            out
        };

        let r1 = axis_angle_mat3(self.rot_axis, self.rot_angle);
        let [sx, sy, sz] = self.scale;
        let [tx, ty, tz] = self.position;

        let linear = if self.scale_angle.abs() > 1e-6 {
            let r2 = axis_angle_mat3(self.scale_axis, self.scale_angle);
            let r2_t = [
                [r2[0][0], r2[1][0], r2[2][0]],
                [r2[0][1], r2[1][1], r2[2][1]],
                [r2[0][2], r2[1][2], r2[2][2]],
            ];
            let s_r2t = [
                [sx * r2_t[0][0], sx * r2_t[0][1], sx * r2_t[0][2]],
                [sy * r2_t[1][0], sy * r2_t[1][1], sy * r2_t[1][2]],
                [sz * r2_t[2][0], sz * r2_t[2][1], sz * r2_t[2][2]],
            ];
            mul3(r1, mul3(r2, s_r2t))
        } else {
            [
                [r1[0][0] * sx, r1[0][1] * sy, r1[0][2] * sz],
                [r1[1][0] * sx, r1[1][1] * sy, r1[1][2] * sz],
                [r1[2][0] * sx, r1[2][1] * sy, r1[2][2] * sz],
            ]
        };

        [
            [linear[0][0], linear[1][0], linear[2][0], 0.0],
            [linear[0][1], linear[1][1], linear[2][1], 0.0],
            [linear[0][2], linear[1][2], linear[2][2], 0.0],
            [tx, ty, tz, 1.0],
        ]
    }
}

/// One texture slot inside a `(5, 18)` `.sgc` material chunk.
#[derive(Debug, Clone, PartialEq)]
pub struct SgcTextureSlot {
    /// Bit index in `tex_mask` (`0` = diffuse, `1` = opacity/alpha, `2` = bump/reflection).
    pub slot_bit: u8,
    pub filename: String,
    pub map_channel: u32,
    pub uv_offset: [f32; 2],
    pub uv_tile: [f32; 2],
    pub uv_angle: f32,
    pub wrap_u: u32,
    pub wrap_v: u32,
}

/// Full decoded material chunk `(5, 18)`.
#[derive(Debug, Clone, PartialEq)]
pub struct SgcMaterial {
    pub name: String,
    pub tex_mask: u32,
    pub textures: Vec<SgcTextureSlot>,
    pub flags: u32,
    pub ambient: [f32; 3],
    pub diffuse: [f32; 3],
    pub specular: [f32; 3],
    pub opacity: f32,
    pub shininess: f32,
    pub glossiness: f32,
}

impl SgcMaterial {
    /// Returns the diffuse texture filename (bit 0) if present.
    #[must_use]
    pub fn diffuse_texture(&self) -> Option<&str> {
        self.textures
            .iter()
            .find(|t| t.slot_bit == 0)
            .or_else(|| self.textures.first())
            .map(|t| t.filename.as_str())
    }

    /// Returns `true` if this material carries an explicit opacity/alpha map slot (bit 1)
    /// or its name indicates transparency.
    #[must_use]
    pub fn is_transparent(&self) -> bool {
        (self.tex_mask & 2) != 0
            || self.name.to_ascii_lowercase().contains("transparent")
            || self.name.to_ascii_lowercase().contains("window")
            || self.name.to_ascii_lowercase().contains("windscreen")
    }
}

/// Submesh draw range inside an [`SgcMesh`], matching `HedgeHog3D.dll!0x1000acf0` & `0x1007b0b0`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SgcFaceBlock {
    pub material_name: String,
    pub prim_count: u32,
    pub min_vertex_index: u32,
    pub num_vertices: u32,
    pub start_index: u32,
}

/// Decoded transform/dummy node from chunk `(3, 13|14)` or `(2, 11)`.
#[derive(Debug, Clone, PartialEq)]
pub struct SgcTransformNode {
    pub kind: SgcChunkKind,
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    pub prs: SgcPrs,
    /// Inherited `NodeTM` (48-byte 3×4 affine matrix from `FUN_1000c6c0` inside `FUN_1000c310`).
    pub node_matrix_rows: [[f32; 4]; 3],
}

impl SgcTransformNode {
    /// Converts the 3×4 `node_matrix_rows` from `FUN_1000c6c0` into a column-major 4×4 matrix.
    #[must_use]
    pub const fn node_matrix_col_major(&self) -> [[f32; 4]; 4] {
        let [r0, r1, r2] = self.node_matrix_rows;
        [
            [r0[0], r1[0], r2[0], 0.0],
            [r0[1], r1[1], r2[1], 0.0],
            [r0[2], r1[2], r2[2], 0.0],
            [r0[3], r1[3], r2[3], 1.0],
        ]
    }
}

/// One `(vertex_index, weight)` entry inside a deformation damage zone list
/// (`HedgeHog3D.dll!0x1000acf0` & `0x10003b80`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgcDeformZoneWeight {
    pub vertex_index: u32,
    pub weight: f32,
}

/// Pre-authored per-vertex crumple displacement vectors and 64-zone vertex-weight lists parsed
/// from a deformable `.sgc` car mesh (`HedgeHog3D.dll!0x1000bdd0`, `0x1000acf0`, `0x10003b80`).
///
/// Provenance: hedgehog3d_dll:0x1000acf0, hedgehog3d_dll:0x1000bdd0, hedgehog3d_dll:0x10003b80
#[derive(Debug, Clone, PartialEq)]
pub struct SgcDeformData {
    /// Per-vertex displacement vector per 1% of zone deformation (length == `positions.len()`).
    pub displacements: Vec<[f32; 3]>,
    /// Up to 64 damage zones, each holding `(vertex_index, weight)` pairs.
    pub zone_weights: Vec<Vec<SgcDeformZoneWeight>>,
}

impl SgcDeformData {
    /// Evaluates `HedgeHog3D.dll!0x10003b80` (`NHedgehog::CGeomObjectCar::UpdateDeformation`):
    /// `acc[v] = min(100.0, sum_z(weight * zone_damage[z] * 100.0))`
    /// `out_positions[v] = base_positions[v] + displacements[v] * acc[v]`.
    ///
    /// Returns the maximum vertex displacement magnitude applied (in `.sgc` meters).
    ///
    /// Provenance: hedgehog3d_dll:0x10003b80
    pub fn evaluate(
        &self,
        base_positions: &[[f32; 3]],
        zone_damage: &[f32; 64],
        out_positions: &mut [[f32; 3]],
    ) -> f32 {
        self.evaluate_internal(base_positions, zone_damage, out_positions, None)
    }

    /// Evaluates both deformed vertex positions and retail per-vertex scrape weights
    /// (`out_scrape[v] = clamp(acc[v] * 0.01, 0.0, 1.0)`, `HedgeHog3D.dll!0x10003b80` Stream 7).
    ///
    /// Provenance: hedgehog3d_dll:0x10003b80
    pub fn evaluate_with_scrape(
        &self,
        base_positions: &[[f32; 3]],
        zone_damage: &[f32; 64],
        out_positions: &mut [[f32; 3]],
        out_scrape: &mut [f32],
    ) -> f32 {
        self.evaluate_internal(base_positions, zone_damage, out_positions, Some(out_scrape))
    }

    fn evaluate_internal(
        &self,
        base_positions: &[[f32; 3]],
        zone_damage: &[f32; 64],
        out_positions: &mut [[f32; 3]],
        mut out_scrape: Option<&mut [f32]>,
    ) -> f32 {
        let n = base_positions
            .len()
            .min(self.displacements.len())
            .min(out_positions.len());
        if let Some(scrape) = out_scrape.as_deref_mut() {
            scrape.fill(0.0);
        }
        if n == 0 {
            return 0.0;
        }
        let mut acc = vec![0.0f32; n];
        // Exact `HedgeHog3D.dll!0x10003c7e` (`A1-O7-1`): active evaluation caps at `min(zone_count, 64)`
        // even when a shipped `.sgc` mesh authors `zone_count = 256`.
        for (zi, entries) in self.zone_weights.iter().take(64).enumerate() {
            let raw_dmg = zone_damage.get(zi).copied().unwrap_or(0.0);
            if !raw_dmg.is_finite() {
                continue;
            }
            let dmg = raw_dmg.clamp(0.0, 1.0);
            if dmg <= 1e-6 {
                continue;
            }
            let dmg_pct = dmg * 100.0;
            for entry in entries {
                if !entry.weight.is_finite() {
                    continue;
                }
                let vi = entry.vertex_index as usize;
                if vi < n {
                    // Exact `HedgeHog3D.dll!0x10003d16..0x10003d37` (`R1-A1-2`): skip only `NaN`,
                    // clamp `+inf` / `> 100.0` overflow to `100.0`, and clamp `-inf` to `0.0`.
                    let next = acc[vi] + entry.weight * dmg_pct;
                    if !next.is_nan() {
                        acc[vi] = if next > 100.0 {
                            100.0
                        } else if next.is_finite() {
                            next
                        } else {
                            0.0
                        };
                    }
                }
            }
        }
        let mut max_disp = 0.0f32;
        for vi in 0..n {
            let a = acc[vi];
            if let Some(scrape) = out_scrape.as_deref_mut()
                && vi < scrape.len()
            {
                scrape[vi] = (a * 0.01).clamp(0.0, 1.0);
            }
            let base = base_positions[vi];
            if a > 1e-5 {
                let d = self.displacements[vi];
                if d[0].is_finite() && d[1].is_finite() && d[2].is_finite() {
                    let dx = d[0] * a;
                    let dy = d[1] * a;
                    let dz = d[2] * a;
                    let px = base[0] + dx;
                    let py = base[1] + dy;
                    let pz = base[2] + dz;
                    if px.is_finite() && py.is_finite() && pz.is_finite() {
                        out_positions[vi] = [px, py, pz];
                        let mag = (dx * dx + dy * dy + dz * dz).sqrt();
                        if mag.is_finite() && mag > max_disp {
                            max_disp = mag;
                        }
                    } else {
                        out_positions[vi] = base;
                    }
                } else {
                    out_positions[vi] = base;
                }
            } else {
                out_positions[vi] = base;
            }
        }
        max_disp
    }
}

/// Detachable body panel categories matching `RBR!0x0046b160` (`e_bumper_f`, `e_bumper_b`,
/// `e_wing`, `e_bonnet`, `e_door_l`, `e_door_r`, `e_exhaust`).
///
/// Provenance: rbr_sse_non4gb:0x0046b160
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgcDetachablePanelKind {
    FrontBumper,
    RearBumper,
    RearWing,
    Bonnet,
    DoorLeft,
    DoorRight,
    Exhaust,
}

impl SgcDetachablePanelKind {
    /// All 7 detachable car panel categories in canonical slot order (`0..7`).
    pub const ALL: [Self; 7] = [
        Self::FrontBumper,
        Self::RearBumper,
        Self::RearWing,
        Self::Bonnet,
        Self::DoorLeft,
        Self::DoorRight,
        Self::Exhaust,
    ];

    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::FrontBumper => 0,
            Self::RearBumper => 1,
            Self::RearWing => 2,
            Self::Bonnet => 3,
            Self::DoorLeft => 4,
            Self::DoorRight => 5,
            Self::Exhaust => 6,
        }
    }
}

/// Left/right windshield wiper blade side (`e_wiper_l`/`i_wiper_l` and `e_wiper_r`/`i_wiper_r`,
/// present across `110/110` shipped RSF `.sgc` cars).
///
/// Provenance: rbr_sse_non4gb:0x005f4840, rbr_sse_non4gb:0x005f4a30, rbr_sse_non4gb:0x004ad490
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgcWiperSide {
    Left,
    Right,
}

/// Semantic role of an `.sgc` car mesh node for live animation, detachment, and rendering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgcCarPartKind {
    /// `e_steeringwheel` / `i_steeringwheel` (rotates around local Z by `±270°` per `LM_Driver.ini.sample`).
    SteeringWheel,
    /// `e_wiper_l`/`i_wiper_l` and `e_wiper_r`/`i_wiper_r` windshield wipers.
    Wiper(SgcWiperSide),
    /// Detachable exterior/interior panel linked to a rigid-body detachment slot (`RBR!0x0046b160`).
    Detachable(SgcDetachablePanelKind),
    /// Standard chassis/body/cockpit mesh.
    Chassis,
}

/// Fully decoded geometry mesh from chunk `(0, 1|2|3|4)`.
#[derive(Debug, Clone, PartialEq)]
pub struct SgcMesh {
    pub kind: SgcChunkKind,
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    /// Mesh-local `ObjectOffsetTM` (56-byte PRS, applied only to this mesh's own vertices).
    pub object_offset: SgcPrs,
    /// Inherited `NodeTM` (48-byte 3×4 affine matrix stored as 3 rows of 4 floats from `FUN_1000c6c0`).
    pub node_matrix_rows: [[f32; 4]; 3],
    pub aabb_min: [f32; 3],
    pub aabb_max: [f32; 3],
    pub stream_flags: u32,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub colors_bgra: Vec<u32>,
    pub indices: Vec<u16>,
    pub face_blocks: Vec<SgcFaceBlock>,
    /// Optional per-vertex deformation vectors and 64-zone weights (`HedgeHog3D.dll!0x1000acf0`).
    pub deform: Option<SgcDeformData>,
}

impl SgcMesh {
    /// Classifies this car mesh as a steering wheel, detachable panel, or rigid chassis part
    /// (`RBR!0x0046b160`).
    #[must_use]
    pub fn classify_car_part(&self) -> SgcCarPartKind {
        let lower = self.name.to_ascii_lowercase();
        if lower == "e_steeringwheel" || lower == "i_steeringwheel" {
            return SgcCarPartKind::SteeringWheel;
        }
        if lower == "e_wiper_l" || lower == "i_wiper_l" || lower == "d_wiper_l" {
            return SgcCarPartKind::Wiper(SgcWiperSide::Left);
        }
        if lower == "e_wiper_r" || lower == "i_wiper_r" || lower == "d_wiper_r" {
            return SgcCarPartKind::Wiper(SgcWiperSide::Right);
        }
        if lower == "e_bumper_f" || lower.starts_with("e_bumper_f_") {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::FrontBumper);
        }
        if lower == "e_bumper_b" || lower.starts_with("e_bumper_b_") {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::RearBumper);
        }
        if lower == "e_wing" || lower == "i_wing" {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::RearWing);
        }
        if lower == "e_bonnet" || lower == "i_bonnet" {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::Bonnet);
        }
        if lower == "e_door_l"
            || lower == "e_door_l_mat"
            || lower == "i_door_l"
            || lower == "i_door_l_mat"
        {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorLeft);
        }
        if lower == "e_door_r"
            || lower == "e_door_r_mat"
            || lower == "i_door_r"
            || lower == "i_door_r_mat"
        {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorRight);
        }
        if lower == "e_exhaust" {
            return SgcCarPartKind::Detachable(SgcDetachablePanelKind::Exhaust);
        }
        SgcCarPartKind::Chassis
    }

    /// Converts the 3×4 `node_matrix_rows` from `FUN_1000c6c0` into a column-major 4×4 matrix
    /// (`cols[col][row]`, compatible with `glam::Mat4::from_cols_array_2d`).
    #[must_use]
    pub const fn node_matrix_col_major(&self) -> [[f32; 4]; 4] {
        let [r0, r1, r2] = self.node_matrix_rows;
        [
            [r0[0], r1[0], r2[0], 0.0],
            [r0[1], r1[1], r2[1], 0.0],
            [r0[2], r1[2], r2[2], 0.0],
            [r0[3], r1[3], r2[3], 1.0],
        ]
    }
}

/// Square byte lookup map embedded inside an `.sgc` chunk `(16, 0)` collision mesh
/// (`coll.tga` deform/panel map or `coll2.tga` 64-zone mechanical damage map).
///
/// Provenance: hedgehog3d_dll:0x1000a3f0, hedgehog3d_dll:0x1001ec90
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SgcCollisionMap {
    pub name: String,
    pub width: u32,
    pub data: Vec<u8>,
}

/// Triangle face entry inside an `.sgc` chunk `(16, 0)` collision mesh
/// (`HedgeHog3D.dll!0x1000a3f0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SgcCollisionFace {
    pub vertices: [u32; 3],
    pub uvs: [u32; 3],
}

/// Fully decoded `(16, 0)` collision hull mesh with optional UV damage/deform lookup maps
/// (`HedgeHog3D.dll!0x1000a3f0`, `0x1001ec90`).
///
/// Map slot assignment matches `HedgeHog3D.dll!0x1001ef6e..0x1001ef8b`:
/// - `deform_map` (first `.sgc` map, `coll.tga`, `32×32` on 106/108 cars) -> RBR Map 2 (`hull+0x689`, deform/panel zone).
/// - `damage_map` (second `.sgc` map, `coll2.tga`, `256×256` on 108/108 cars) -> RBR Map 1 (`hull+0x688`, primary 64-zone mechanical damage node).
///
/// Provenance: hedgehog3d_dll:0x1000a3f0, hedgehog3d_dll:0x1001ec90
#[derive(Debug, Clone, PartialEq)]
pub struct SgcCollisionMesh {
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    pub object_offset: SgcPrs,
    pub node_matrix_rows: [[f32; 4]; 3],
    pub vertices: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub faces: Vec<SgcCollisionFace>,
    /// First map in chunk `(16, 0)` (`coll.tga` -> RBR deform/panel map `hull+0x40c`).
    pub deform_map: Option<SgcCollisionMap>,
    /// Second map in chunk `(16, 0)` (`coll2.tga` -> RBR mechanical damage map `hull+0x408`).
    pub damage_map: Option<SgcCollisionMap>,
}

impl SgcCollisionMesh {
    /// Converts the 3×4 `node_matrix_rows` from `FUN_1000c6c0` into a column-major 4×4 matrix
    /// (`cols[col][row]`, compatible with `glam::Mat4::from_cols_array_2d`).
    #[must_use]
    pub const fn node_matrix_col_major(&self) -> [[f32; 4]; 4] {
        let [r0, r1, r2] = self.node_matrix_rows;
        [
            [r0[0], r1[0], r2[0], 0.0],
            [r0[1], r1[1], r2[1], 0.0],
            [r0[2], r1[2], r2[2], 0.0],
            [r0[3], r1[3], r2[3], 1.0],
        ]
    }

    /// Transforms all local collision hull vertices by `NodeTM * ObjectOffset` and swaps
    /// `(x, y, z) -> (x, z, y)` into RBR physics RH Z-up car `_VF` space
    /// (`+X` left, `-Y` forward, `+Z` up), matching `HedgeHog3D.dll!0x1001ed80..0x1001ee39`.
    ///
    /// Provenance: hedgehog3d_dll:0x1001ec90
    #[must_use]
    pub fn transformed_vertices_phys(&self) -> Vec<[f32; 3]> {
        let m = mat4_mul(
            self.node_matrix_col_major(),
            self.object_offset.to_col_major_mat4(),
        );
        self.vertices
            .iter()
            .map(|&v| {
                let x = m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2] + m[3][0];
                let y = m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2] + m[3][1];
                let z = m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2] + m[3][2];
                // Swap Y and Z from LH Y-up to RBR physics RH Z-up `_VF`.
                [x, z, y]
            })
            .collect()
    }

    /// Parses one `(16, 0)` collision mesh chunk payload (`HedgeHog3D.dll!0x1000a3f0`).
    ///
    /// Trailing bytes after the second lookup map are ignored (17/108 shipped RSF cars carry
    /// 60 or 64,513 trailing bytes after `map1`, which retail `0x1000a797` skips via `payload_size`).
    ///
    /// Provenance: hedgehog3d_dll:0x1000a3f0
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let mut r = Reader::new(payload);
        let name = r.read_cstr()?;
        let node_id = r.read_u32()?;
        let parent_id = r.read_u32()?;
        let object_offset = read_prs(&mut r)?;

        let mut node_matrix_rows = [[0.0f32; 4]; 3];
        for row in &mut node_matrix_rows {
            for cell in row.iter_mut() {
                *cell = r.read_f32()?;
            }
        }

        let vertex_count = r.read_u32()? as usize;
        let v_bytes = vertex_count
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.collision_mesh",
                detail: format!("overflowing vertex count {vertex_count} in '{name}'"),
            })?;
        if v_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: v_bytes,
                available: r.remaining(),
            });
        }
        let mut vertices = Vec::with_capacity(vertex_count);
        for _ in 0..vertex_count {
            vertices.push(r.read_vec3()?);
        }

        let uv_count = r.read_u32()? as usize;
        let uv_bytes = uv_count
            .checked_mul(8)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.collision_mesh",
                detail: format!("overflowing UV count {uv_count} in '{name}'"),
            })?;
        if uv_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: uv_bytes,
                available: r.remaining(),
            });
        }
        let mut uvs = Vec::with_capacity(uv_count);
        for _ in 0..uv_count {
            uvs.push([r.read_f32()?, r.read_f32()?]);
        }

        let face_count = r.read_u32()? as usize;
        let face_stride = if uv_count > 0 { 24usize } else { 12usize };
        let face_bytes =
            face_count
                .checked_mul(face_stride)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "sgc.collision_mesh",
                    detail: format!("overflowing face count {face_count} in '{name}'"),
                })?;
        if face_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: face_bytes,
                available: r.remaining(),
            });
        }
        let mut faces = Vec::with_capacity(face_count);
        for _ in 0..face_count {
            let v0 = r.read_u32()?;
            let v1 = r.read_u32()?;
            let v2 = r.read_u32()?;
            if v0 as usize >= vertex_count
                || v1 as usize >= vertex_count
                || v2 as usize >= vertex_count
            {
                return Err(FormatError::InvalidData {
                    context: "sgc.collision_mesh",
                    detail: format!(
                        "collision mesh '{name}' face vertex indices ({v0}, {v1}, {v2}) out of bounds for {vertex_count} vertices"
                    ),
                });
            }
            let face_uvs = if uv_count > 0 {
                let u0 = r.read_u32()?;
                let u1 = r.read_u32()?;
                let u2 = r.read_u32()?;
                if u0 as usize >= uv_count || u1 as usize >= uv_count || u2 as usize >= uv_count {
                    return Err(FormatError::InvalidData {
                        context: "sgc.collision_mesh",
                        detail: format!(
                            "collision mesh '{name}' face UV indices ({u0}, {u1}, {u2}) out of bounds for {uv_count} UVs"
                        ),
                    });
                }
                [u0, u1, u2]
            } else {
                [0, 0, 0]
            };
            faces.push(SgcCollisionFace {
                vertices: [v0, v1, v2],
                uvs: face_uvs,
            });
        }

        let read_collision_map = |r: &mut Reader<'_>, mesh_name: &str| -> Result<Option<SgcCollisionMap>> {
            let map_name = r.read_cstr()?;
            let width = r.read_u32()?;
            let present = r.read_u8()?;
            if present == 0 {
                return Ok(None);
            }
            let w_usize = width as usize;
            let nbytes = w_usize
                .checked_mul(w_usize)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "sgc.collision_mesh",
                    detail: format!(
                        "overflowing map '{map_name}' width {width} in '{mesh_name}'"
                    ),
                })?;
            if nbytes > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: nbytes,
                    available: r.remaining(),
                });
            }
            let bytes = r.read_bytes(nbytes)?.to_vec();
            Ok(Some(SgcCollisionMap {
                name: map_name,
                width,
                data: bytes,
            }))
        };

        let mut deform_map = None;
        let mut damage_map = None;
        if r.remaining() >= 1 {
            let has_maps = r.read_u8()?;
            if has_maps == 1 {
                deform_map = read_collision_map(&mut r, &name)?;
                if r.remaining() > 0 {
                    damage_map = read_collision_map(&mut r, &name)?;
                }
            }
        }
        // Intentionally ignore any trailing bytes after map1 (`HedgeHog3D.dll!0x1000a797`).

        Ok(Self {
            name,
            node_id,
            parent_id,
            object_offset,
            node_matrix_rows,
            vertices,
            uvs,
            faces,
            deform_map,
            damage_map,
        })
    }
}

/// Triangle face entry inside an `.sgc` chunk `(17, 0)` shadow volume mesh
/// (`HedgeHog3D.dll!0x1000a7c0` / `0x10042130`, 24 bytes on disk).
///
/// Provenance: hedgehog3d_dll:0x1000a7c0, hedgehog3d_dll:0x10042130
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgcShadowFace {
    pub vertices: [u32; 3],
    pub normal: [f32; 3],
}

/// Optional stored edge entry inside an `.sgc` chunk `(17, 0)` shadow volume mesh
/// (`HedgeHog3D.dll!0x1000a7c0`, 16 bytes on disk; `f1 == u32::MAX` denotes an open boundary edge).
/// Live retail `0x10040df0` ignores this table and extrudes per-lit-triangle 7-tri open prisms.
///
/// Provenance: hedgehog3d_dll:0x1000a7c0
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SgcShadowEdge {
    pub v0: u32,
    pub v1: u32,
    pub f0: u32,
    pub f1: u32,
}

/// Fully decoded `(17, 0)` car stencil shadow volume mesh (`CHH_ShadowGeometry`,
/// `HedgeHog3D.dll!0x1000a7c0`, `0x1003f690`, `0x1003ff50`, `0x10040df0`, `0x10041810`).
///
/// Provenance: hedgehog3d_dll:0x1000a7c0, hedgehog3d_dll:0x1003f690, hedgehog3d_dll:0x1003ff50, hedgehog3d_dll:0x10040df0, hedgehog3d_dll:0x10041810
#[derive(Debug, Clone, PartialEq)]
pub struct SgcShadowVolume {
    pub name: String,
    pub node_id: u32,
    pub parent_id: u32,
    pub object_offset: SgcPrs,
    pub node_matrix_rows: [[f32; 4]; 3],
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<SgcShadowFace>,
    pub edges: Vec<SgcShadowEdge>,
}

impl SgcShadowVolume {
    /// Converts the 3×4 `node_matrix_rows` from `FUN_1000c6c0` into a column-major 4×4 matrix
    /// (`cols[col][row]`, compatible with `glam::Mat4::from_cols_array_2d`).
    #[must_use]
    pub const fn node_matrix_col_major(&self) -> [[f32; 4]; 4] {
        let [r0, r1, r2] = self.node_matrix_rows;
        [
            [r0[0], r1[0], r2[0], 0.0],
            [r0[1], r1[1], r2[1], 0.0],
            [r0[2], r1[2], r2[2], 0.0],
            [r0[3], r1[3], r2[3], 1.0],
        ]
    }

    /// Parses a chunk `(17, 0)` `ShadowVolume` payload matching `HedgeHog3D.dll!0x1000a7c0`.
    ///
    /// Provenance: hedgehog3d_dll:0x1000a7c0
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let mut r = Reader::new(payload);
        let name = r.read_cstr()?;
        let node_id = r.read_u32()?;
        let parent_id = r.read_u32()?;
        let object_offset = read_prs(&mut r)?;
        let mut node_matrix_rows = [[0.0f32; 4]; 3];
        for row in &mut node_matrix_rows {
            for cell in row.iter_mut() {
                *cell = r.read_f32()?;
            }
        }

        let vertex_count = r.read_u32()? as usize;
        let v_bytes = vertex_count
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.shadow_volume",
                detail: format!("overflowing vertex count {vertex_count} in '{name}'"),
            })?;
        if v_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: v_bytes,
                available: r.remaining(),
            });
        }
        let mut vertices = Vec::with_capacity(vertex_count);
        for _ in 0..vertex_count {
            vertices.push(r.read_vec3()?);
        }

        let face_count = r.read_u32()? as usize;
        let face_bytes = face_count
            .checked_mul(24)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.shadow_volume",
                detail: format!("overflowing face count {face_count} in '{name}'"),
            })?;
        if face_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: face_bytes,
                available: r.remaining(),
            });
        }
        let mut faces = Vec::with_capacity(face_count);
        for _ in 0..face_count {
            let v0 = r.read_u32()?;
            let v1 = r.read_u32()?;
            let v2 = r.read_u32()?;
            let normal = r.read_vec3()?;
            if v0 as usize >= vertex_count
                || v1 as usize >= vertex_count
                || v2 as usize >= vertex_count
            {
                return Err(FormatError::InvalidData {
                    context: "sgc.shadow_volume",
                    detail: format!(
                        "shadow volume '{name}' face vertex indices ({v0}, {v1}, {v2}) out of bounds for {vertex_count} vertices"
                    ),
                });
            }
            faces.push(SgcShadowFace {
                vertices: [v0, v1, v2],
                normal,
            });
        }

        let mut edges = Vec::new();
        if r.remaining() >= 4 {
            let edge_count = r.read_u32()? as usize;
            let edge_bytes =
                edge_count
                    .checked_mul(16)
                    .ok_or_else(|| FormatError::InvalidData {
                        context: "sgc.shadow_volume",
                        detail: format!("overflowing edge count {edge_count} in '{name}'"),
                    })?;
            if edge_bytes > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: edge_bytes,
                    available: r.remaining(),
                });
            }
            edges.reserve(edge_count);
            for _ in 0..edge_count {
                let v0 = r.read_u32()?;
                let v1 = r.read_u32()?;
                let f0 = r.read_u32()?;
                let f1 = r.read_u32()?;
                edges.push(SgcShadowEdge { v0, v1, f0, f1 });
            }
        }

        Ok(Self {
            name,
            node_id,
            parent_id,
            object_offset,
            node_matrix_rows,
            vertices,
            faces,
            edges,
        })
    }

    /// Exact retail `HedgeHog3D.dll!0x1001fb30` (`CHH_CarLoader::AttachShadowGeometryToGeomObject`)
    /// case-sensitive attachment match between an exterior visual mesh `geom_name` (`e_*`) and a
    /// shadow volume name (`s_*`).
    ///
    /// Matches iff `geom_name` starts with lowercase `'e'` (`0x65`), `self.name.len() >= 2`, and
    /// either:
    /// 1. `geom_name.len() >= 2 && geom_name.as_bytes()[2..] == self.name.as_bytes()[2..]`
    ///    (e.g. `e_bonnet` <-> `s_bonnet`, `e_wheel_tarmac_lf` <-> `s_wheel_tarmac_lf`), OR
    /// 2. `geom_name.as_bytes() == self.name.as_bytes()[2..]`
    ///    (e.g. `e_body` <-> `s_e_body`, `e_wing` <-> `s_e_wing`).
    ///
    /// Provenance: hedgehog3d_dll:0x1001fac0, hedgehog3d_dll:0x1001fb30
    #[must_use]
    pub fn matches_exterior_geom_name(&self, geom_name: &str) -> bool {
        let gb = geom_name.as_bytes();
        let sb = self.name.as_bytes();
        if gb.first() != Some(&b'e') || sb.len() < 2 {
            return false;
        }
        let s_suffix = &sb[2..];
        (gb.len() >= 2 && &gb[2..] == s_suffix) || gb == s_suffix
    }
}

/// Fully decoded `.sgc` car/object scene ready for rendering.
#[derive(Debug, Clone)]
pub struct SgcScene {
    pub materials: Vec<SgcMaterial>,
    pub meshes: Vec<SgcMesh>,
    pub transform_nodes: Vec<SgcTransformNode>,
    /// Named `(19, 47)` helper nodes decoded from `Aux(18, 0)` (`Point_antenna_*`, `Point_engine`, etc.).
    pub point_helpers: Vec<SgcTransformNode>,
    /// Decoded `(16, 0)` collision hull meshes (`c_e_body`, `c_e_bonnet`, `c_e_bumper_f`, etc.).
    pub collision_meshes: Vec<SgcCollisionMesh>,
    /// Decoded `(17, 0)` stencil shadow volume meshes (`s_e_body`, `s_bonnet`, `s_wheel_*`, etc.).
    pub shadow_volumes: Vec<SgcShadowVolume>,
}

impl SgcScene {
    /// Parses all materials, transform nodes, and mesh geometry from an `.sgc` buffer.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<23>()?;
        if &magic != SGC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "|-|3<|&3|-|()& 5<3|\\|3\\0",
                actual: format!("{magic:02x?}"),
            });
        }

        let mut materials = Vec::new();
        let mut meshes = Vec::new();
        let mut transform_nodes = Vec::new();
        let mut point_helpers = Vec::new();
        let mut collision_meshes = Vec::new();
        let mut shadow_volumes = Vec::new();

        while !r.is_eof() {
            let hdr_size = r.read_u32()? as usize;
            if hdr_size < 8 || hdr_size > r.remaining() {
                return Err(FormatError::InvalidData {
                    context: "sgc",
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
            let payload = r.read_bytes(payload_size)?;

            let kind = SgcChunkKind::from_pair(chunk_type, chunk_id);
            match kind {
                SgcChunkKind::Material => {
                    materials.push(parse_material_full(payload)?);
                }
                SgcChunkKind::Mesh(_) => {
                    meshes.push(parse_mesh_full(kind, payload)?);
                }
                SgcChunkKind::TransformNode(_) | SgcChunkKind::Camera => {
                    if let Ok(node) = parse_transform_node_full(kind, payload) {
                        transform_nodes.push(node);
                    }
                }
                SgcChunkKind::PointHelper => {
                    if let Ok(node) = parse_point_helper_node_full(kind, payload) {
                        point_helpers.push(node);
                    }
                }
                SgcChunkKind::Aux(18, 0) => {
                    parse_aux18_point_helpers(payload, &mut point_helpers);
                }
                SgcChunkKind::CollisionMesh => {
                    collision_meshes.push(SgcCollisionMesh::parse(payload)?);
                }
                SgcChunkKind::ShadowVolume => {
                    shadow_volumes.push(SgcShadowVolume::parse(payload)?);
                }
                _ => {}
            }
        }

        Ok(Self {
            materials,
            meshes,
            transform_nodes,
            point_helpers,
            collision_meshes,
            shadow_volumes,
        })
    }

    /// Returns the main chassis body collision hull (`c_e_body`, registered as `"MrCarCollision"`
    /// by `HedgeHog3D.dll!0x1001ec90`) if present.
    #[must_use]
    pub fn body_collision_mesh(&self) -> Option<&SgcCollisionMesh> {
        self.collision_meshes
            .iter()
            .find(|m| m.name.eq_ignore_ascii_case("c_e_body"))
    }

    /// Resolves the chained parent-to-mesh `NodeTM` (without `mesh.object_offset`) for every mesh
    /// in `self.meshes`. Useful for rotating a mesh such as `e_steeringwheel`/`i_steeringwheel`
    /// around its own pivot axis before applying `object_offset`.
    #[must_use]
    pub fn compute_mesh_node_matrices(&self) -> Vec<[[f32; 4]; 4]> {
        let mut local_node_tms: BTreeMap<u32, (u32, [[f32; 4]; 4])> = BTreeMap::new();
        for n in &self.transform_nodes {
            local_node_tms.insert(n.node_id, (n.parent_id, n.node_matrix_col_major()));
        }
        for m in &self.meshes {
            local_node_tms.insert(m.node_id, (m.parent_id, m.node_matrix_col_major()));
        }

        let mut world_cache: BTreeMap<u32, [[f32; 4]; 4]> = BTreeMap::new();
        let resolve_node = |start_id: u32,
                            cache: &mut BTreeMap<u32, [[f32; 4]; 4]>|
         -> [[f32; 4]; 4] {
            if let Some(&m) = cache.get(&start_id) {
                return m;
            }
            let mut chain = Vec::new();
            let mut cur = start_id;
            for _ in 0..64 {
                if let Some(&cached) = cache.get(&cur) {
                    let mut acc = cached;
                    for mat in chain.into_iter().rev() {
                        acc = mat4_mul(acc, mat);
                    }
                    cache.insert(start_id, acc);
                    return acc;
                }
                let Some(&(pid, mat)) = local_node_tms.get(&cur) else {
                    break;
                };
                if pid == u32::MAX || pid == cur || !local_node_tms.contains_key(&pid) {
                    if cur == start_id {
                        chain.push(mat);
                    }
                    break;
                }
                chain.push(mat);
                cur = pid;
            }
            let mut acc = MAT4_IDENTITY;
            for mat in chain.into_iter().rev() {
                acc = mat4_mul(acc, mat);
            }
            cache.insert(start_id, acc);
            acc
        };

        self.meshes
            .iter()
            .map(|m| resolve_node(m.node_id, &mut world_cache))
            .collect()
    }

    /// Resolves the final column-major world matrix for every mesh in `self.meshes`,
    /// following `HedgeHog3D.dll!0x100029d0` + `0x1000c310`:
    /// `mesh_world = chained_node_tm * mesh.object_offset`, skipping the car root (`parent == -1`).
    ///
    /// Provenance: hedgehog3d_dll:0x100029d0
    #[must_use]
    pub fn compute_mesh_world_matrices(&self) -> Vec<[[f32; 4]; 4]> {
        self.compute_mesh_node_matrices()
            .into_iter()
            .zip(self.meshes.iter())
            .map(|(node_world, m)| mat4_mul(node_world, m.object_offset.to_col_major_mat4()))
            .collect()
    }

    /// Resolves the chained car-local column-major 4×4 matrix of any named dummy or mesh node
    /// (case-insensitive, e.g. `"D_driver_use"`, `"D_codriver_use"`, `"D_hand L"`, `"D_hand R"`,
    /// `"D_hand R_gear"`, `"D_hand R_handbrake"` — `LocoMotion.dll!0x1001d630`).
    #[must_use]
    pub fn find_node_world_matrix(&self, target_name: &str) -> Option<[[f32; 4]; 4]> {
        let target_id = self
            .transform_nodes
            .iter()
            .find(|n| n.name.eq_ignore_ascii_case(target_name))
            .map(|n| n.node_id)
            .or_else(|| {
                self.meshes
                    .iter()
                    .find(|m| m.name.eq_ignore_ascii_case(target_name))
                    .map(|m| m.node_id)
            })?;

        let mut local_node_tms: BTreeMap<u32, (u32, [[f32; 4]; 4])> = BTreeMap::new();
        for n in &self.transform_nodes {
            local_node_tms.insert(n.node_id, (n.parent_id, n.node_matrix_col_major()));
        }
        for m in &self.meshes {
            local_node_tms.insert(m.node_id, (m.parent_id, m.node_matrix_col_major()));
        }

        let mut chain = Vec::new();
        let mut cur = target_id;
        for _ in 0..64 {
            let Some(&(pid, mat)) = local_node_tms.get(&cur) else {
                break;
            };
            if pid == u32::MAX || pid == cur || !local_node_tms.contains_key(&pid) {
                if cur == target_id {
                    chain.push(mat);
                }
                break;
            }
            chain.push(mat);
            cur = pid;
        }
        let mut acc = MAT4_IDENTITY;
        for mat in chain.into_iter().rev() {
            acc = mat4_mul(acc, mat);
        }
        Some(acc)
    }

    /// Returns the chained car-root `[x, y, z]` position of a named `(19, 47)` `Point_*` helper
    /// node (case-insensitive, e.g. `"Point_antenna_01"`, `"Point_engine"`), walking `parent_id`
    /// across `point_helpers`, `transform_nodes`, and `meshes` identically to
    /// [`Self::find_node_world_matrix`].
    #[must_use]
    pub fn find_point_helper_pos(&self, target_name: &str) -> Option<[f32; 3]> {
        let target_node = self
            .point_helpers
            .iter()
            .find(|n| n.name.eq_ignore_ascii_case(target_name))?;
        let target_id = target_node.node_id;

        let mut local_node_tms: BTreeMap<u32, (u32, [[f32; 4]; 4])> = BTreeMap::new();
        for n in &self.point_helpers {
            local_node_tms.insert(n.node_id, (n.parent_id, n.node_matrix_col_major()));
        }
        for n in &self.transform_nodes {
            local_node_tms
                .entry(n.node_id)
                .or_insert((n.parent_id, n.node_matrix_col_major()));
        }
        for m in &self.meshes {
            local_node_tms
                .entry(m.node_id)
                .or_insert((m.parent_id, m.node_matrix_col_major()));
        }

        let mut chain = Vec::new();
        let mut cur = target_id;
        for _ in 0..64 {
            let Some(&(pid, mat)) = local_node_tms.get(&cur) else {
                break;
            };
            if pid == u32::MAX || pid == cur || !local_node_tms.contains_key(&pid) {
                if cur == target_id {
                    chain.push(mat);
                }
                break;
            }
            chain.push(mat);
            cur = pid;
        }
        let mut acc = MAT4_IDENTITY;
        for mat in chain.into_iter().rev() {
            acc = mat4_mul(acc, mat);
        }
        Some([acc[3][0], acc[3][1], acc[3][2]])
    }
}

const MAT4_IDENTITY: [[f32; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn mat4_mul(a: [[f32; 4]; 4], b: [[f32; 4]; 4]) -> [[f32; 4]; 4] {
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

impl SgcFile {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<23>()?;
        if &magic != SGC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "|-|3<|&3|-|()& 5<3|\\|3\\0",
                actual: format!("{magic:02x?}"),
            });
        }

        let mut chunks = Vec::new();
        let mut materials = Vec::new();
        let mut meshes = Vec::new();
        let mut transform_nodes = Vec::new();

        while !r.is_eof() {
            let hdr_size = r.read_u32()? as usize;
            if hdr_size < 8 || hdr_size > r.remaining() {
                return Err(FormatError::InvalidData {
                    context: "sgc",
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
            let version = if hr.remaining() >= 4 {
                hr.read_u32()?
            } else {
                0
            };

            let payload_size = r.read_u32()? as usize;
            let payload_offset = r.pos();
            let payload = r.read_bytes(payload_size)?;

            let kind = SgcChunkKind::from_pair(chunk_type, chunk_id);
            chunks.push(SgcChunkIndex {
                kind,
                chunk_type,
                chunk_id,
                version,
                payload_offset,
                payload_size,
            });

            match kind {
                SgcChunkKind::Material => {
                    if let Ok(mat) = parse_material_header(payload) {
                        materials.push(mat);
                    }
                }
                SgcChunkKind::Mesh(_) => {
                    if let Ok(node) = parse_named_node(kind, payload, payload_offset, payload_size) {
                        meshes.push(node);
                    }
                }
                SgcChunkKind::TransformNode(_) => {
                    if let Ok(node) = parse_named_node(kind, payload, payload_offset, payload_size) {
                        transform_nodes.push(node);
                    }
                }
                _ => {}
            }
        }

        Ok(Self {
            chunks,
            materials,
            meshes,
            transform_nodes,
        })
    }
}

pub(crate) fn read_prs(r: &mut Reader<'_>) -> Result<SgcPrs> {
    let position = r.read_vec3()?;
    let rot_angle = r.read_f32()?;
    let rot_axis = r.read_vec3()?;
    let scale = r.read_vec3()?;
    let scale_angle = r.read_f32()?;
    let scale_axis = r.read_vec3()?;
    Ok(SgcPrs {
        position,
        rot_angle,
        rot_axis,
        scale,
        scale_angle,
        scale_axis,
    })
}

fn parse_aux18_point_helpers(payload: &[u8], out: &mut Vec<SgcTransformNode>) {
    let mut r = Reader::new(payload);
    let Ok(count) = r.read_u32() else {
        return;
    };
    let count = (count as usize).min(4096);
    for _ in 0..count {
        let Ok(hdr_size) = r.read_u32() else {
            break;
        };
        let hdr_size = hdr_size as usize;
        if hdr_size < 8 || hdr_size > r.remaining() {
            break;
        }
        let Ok(hdr_bytes) = r.read_bytes(hdr_size) else {
            break;
        };
        let mut hr = Reader::new(hdr_bytes);
        let Ok(ct) = hr.read_u32() else {
            break;
        };
        let Ok(cid) = hr.read_u32() else {
            break;
        };
        let Ok(psz) = r.read_u32() else {
            break;
        };
        let Ok(sub_payload) = r.read_bytes(psz as usize) else {
            break;
        };
        if ct == 19
            && cid == 47
            && let Ok(node) =
                parse_point_helper_node_full(SgcChunkKind::PointHelper, sub_payload)
        {
            out.push(node);
        }
    }
}

pub(crate) fn parse_point_helper_node_full(
    kind: SgcChunkKind,
    payload: &[u8],
) -> Result<SgcTransformNode> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let node_id = r.read_u32()?;
    let parent_id = r.read_u32()?;
    if r.remaining() < 48 {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed: 48,
            available: r.remaining(),
        });
    }
    let mut node_matrix_rows = [[0.0f32; 4]; 3];
    for row in &mut node_matrix_rows {
        for cell in row.iter_mut() {
            let v = r.read_f32()?;
            if !v.is_finite() {
                return Err(FormatError::InvalidData {
                    context: "sgc_point_helper",
                    detail: format!("non-finite transform entry in PointHelper '{name}'"),
                });
            }
            *cell = v;
        }
    }
    Ok(SgcTransformNode {
        kind,
        name,
        node_id,
        parent_id,
        prs: SgcPrs {
            position: [
                node_matrix_rows[0][3],
                node_matrix_rows[1][3],
                node_matrix_rows[2][3],
            ],
            ..SgcPrs::default()
        },
        node_matrix_rows,
    })
}

pub(crate) fn parse_transform_node_full(
    kind: SgcChunkKind,
    payload: &[u8],
) -> Result<SgcTransformNode> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let node_id = r.read_u32()?;
    let parent_id = r.read_u32()?;
    let prs = if r.remaining() >= 56 {
        read_prs(&mut r)?
    } else {
        SgcPrs::default()
    };
    let mut node_matrix_rows = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ];
    if r.remaining() >= 48 {
        for row in &mut node_matrix_rows {
            for cell in row.iter_mut() {
                *cell = r.read_f32()?;
            }
        }
    }
    Ok(SgcTransformNode {
        kind,
        name,
        node_id,
        parent_id,
        prs,
        node_matrix_rows,
    })
}

pub(crate) fn parse_material_full(payload: &[u8]) -> Result<SgcMaterial> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let tex_mask = if r.remaining() >= 4 {
        r.read_u32()?
    } else {
        0
    };

    let mut textures = Vec::new();
    for bit in 0..32u8 {
        if (tex_mask & (1u32 << bit)) != 0 {
            let filename = r.read_cstr()?;
            let map_channel = r.read_u32()?;
            let uv_offset = [r.read_f32()?, r.read_f32()?];
            let uv_tile = [r.read_f32()?, r.read_f32()?];
            let uv_angle = r.read_f32()?;
            let wrap_u = r.read_u32()?;
            let wrap_v = r.read_u32()?;
            textures.push(SgcTextureSlot {
                slot_bit: bit,
                filename,
                map_channel,
                uv_offset,
                uv_tile,
                uv_angle,
                wrap_u,
                wrap_v,
            });
        }
    }

    let (flags, ambient, diffuse, specular, opacity, shininess, glossiness) = if r.remaining() >= 52 {
        (
            r.read_u32()?,
            r.read_vec3()?,
            r.read_vec3()?,
            r.read_vec3()?,
            r.read_f32()?,
            r.read_f32()?,
            r.read_f32()?,
        )
    } else {
        (0, [0.5; 3], [0.8; 3], [0.5; 3], 1.0, 0.0, 0.0)
    };

    Ok(SgcMaterial {
        name,
        tex_mask,
        textures,
        flags,
        ambient,
        diffuse,
        specular,
        opacity,
        shininess,
        glossiness,
    })
}

fn parse_mesh_full(kind: SgcChunkKind, payload: &[u8]) -> Result<SgcMesh> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let node_id = r.read_u32()?;
    let parent_id = r.read_u32()?;
    let object_offset = read_prs(&mut r)?;

    let mut node_matrix_rows = [[0.0f32; 4]; 3];
    for row in &mut node_matrix_rows {
        for cell in row.iter_mut() {
            *cell = r.read_f32()?;
        }
    }

    let aabb_min = r.read_vec3()?;
    let aabb_max = r.read_vec3()?;

    let vertex_count = r.read_u32()? as usize;
    let stream_flags = r.read_u32()?;

    let mut positions = Vec::new();
    let mut normals = Vec::new();
    if (stream_flags & 0x01) != 0 {
        let need = vertex_count
            .checked_mul(24)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.mesh",
                detail: format!("overflowing vertex count {vertex_count}"),
            })?;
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
        let need = vertex_count
            .checked_mul(8)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.mesh",
                detail: format!("overflowing UV count {vertex_count}"),
            })?;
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
        let need = vertex_count
            .checked_mul(4)
            .ok_or_else(|| FormatError::InvalidData {
                context: "sgc.mesh",
                detail: format!("overflowing color count {vertex_count}"),
            })?;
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
            context: "sgc.mesh",
            detail: format!("overflowing triangle count {tri_count}"),
        })?;
    let idx_bytes = index_count
        .checked_mul(2)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sgc.mesh",
            detail: format!("overflowing index byte count {index_count}"),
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
                context: "sgc.mesh",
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
            context: "sgc.mesh",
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
                context: "sgc.mesh.faceblock",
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

    // Parse optional morph/deformation vectors (`FUN_1000bdd0`) and 64-zone vertex-weight lists
    // (`FUN_1000acf0`) appended to `Mesh(3)` deformable car meshes.
    let deform = if matches!(kind, SgcChunkKind::Mesh(3)) && r.remaining() >= 12 {
        parse_car_deform_tail(&mut r, positions.len())
    } else {
        None
    };

    Ok(SgcMesh {
        kind,
        name,
        node_id,
        parent_id,
        object_offset,
        node_matrix_rows,
        aabb_min,
        aabb_max,
        stream_flags,
        positions,
        normals,
        uvs,
        colors_bgra,
        indices,
        face_blocks,
        deform,
    })
}

/// Parses `.sgc` car morph displacements (`HedgeHog3D.dll!0x1000bdd0`) + 64-zone weight lists
/// (`HedgeHog3D.dll!0x1000acf0`).
fn parse_car_deform_tail(r: &mut Reader<'_>, expected_verts: usize) -> Option<SgcDeformData> {
    let morph_count = r.read_u32().ok()? as usize;
    let morph_verts = r.read_u32().ok()? as usize;
    if morph_count == 0 || morph_count > 16 || morph_verts != expected_verts {
        return None;
    }

    let mut displacements = Vec::new();
    for mi in 0..morph_count {
        let _flag = r.read_u8().ok()?;
        let need = morph_verts.checked_mul(12)?;
        if need > r.remaining() {
            return None;
        }
        if mi == 0 {
            displacements.reserve(morph_verts);
            for _ in 0..morph_verts {
                let v = r.read_vec3().ok()?;
                displacements.push([
                    if v[0].is_finite() { v[0] } else { 0.0 },
                    if v[1].is_finite() { v[1] } else { 0.0 },
                    if v[2].is_finite() { v[2] } else { 0.0 },
                ]);
            }
        } else {
            r.skip(need).ok()?;
        }
    }

    let mut zone_weights = Vec::new();
    if r.remaining() >= 4 {
        let zone_count = r.read_u32().ok()? as usize;
        // Exact `HedgeHog3D.dll!0x1000b38b..0x1000b486` (`A1-O7-1`): no 128 cap (229 shipped `.sgc`
        // meshes author `zone_count = 256`); bound only by remaining bytes (`4 B/zone` min) & 4096 safety cap.
        if zone_count <= 4096 && zone_count.saturating_mul(4) <= r.remaining() {
            zone_weights.reserve(zone_count);
            for _ in 0..zone_count {
                let cnt = r.read_u32().ok()? as usize;
                let need = cnt.checked_mul(8)?;
                if need > r.remaining() {
                    return None;
                }
                let mut entries = Vec::with_capacity(cnt);
                for _ in 0..cnt {
                    let vertex_index = r.read_u32().ok()?;
                    let raw_weight = r.read_f32().ok()?;
                    let weight = if raw_weight.is_finite() { raw_weight } else { 0.0 };
                    entries.push(SgcDeformZoneWeight {
                        vertex_index,
                        weight,
                    });
                }
                zone_weights.push(entries);
            }
        }
    }

    Some(SgcDeformData {
        displacements,
        zone_weights,
    })
}

fn parse_material_header(payload: &[u8]) -> Result<SgcMaterialHeader> {
    let mat = parse_material_full(payload)?;
    Ok(SgcMaterialHeader {
        name: mat.name,
        flags_or_tex_kind: mat.tex_mask,
        primary_texture: mat.textures.into_iter().next().map(|t| t.filename),
    })
}

fn parse_named_node(
    kind: SgcChunkKind,
    payload: &[u8],
    payload_offset: usize,
    payload_size: usize,
) -> Result<SgcNamedNodeHeader> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let node_id = r.read_u32()?;
    let parent_id = r.read_u32()?;
    Ok(SgcNamedNodeHeader {
        kind,
        name,
        node_id,
        parent_id,
        payload_offset,
        payload_size,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_chunk(buf: &mut Vec<u8>, ct: u32, cid: u32, payload: &[u8]) {
        buf.extend_from_slice(&12u32.to_le_bytes());
        buf.extend_from_slice(&ct.to_le_bytes());
        buf.extend_from_slice(&cid.to_le_bytes());
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        buf.extend_from_slice(payload);
    }

    #[test]
    fn parses_synthetic_sgc_scene_and_rejects_bad_magic() {
        assert!(matches!(
            SgcFile::parse(b"NOT_A_HEDGEHOG_SCENE_HEADER"),
            Err(FormatError::InvalidMagic { .. })
        ));

        let mut buf = Vec::from(SGC_MAGIC.as_slice());

        // Material chunk (5, 18) with 1 diffuse texture slot
        let mut mat = Vec::new();
        mat.extend_from_slice(b"external::carpaint\0");
        mat.extend_from_slice(&1u32.to_le_bytes());
        mat.extend_from_slice(b"car_ext.dds\0");
        mat.extend_from_slice(&0u32.to_le_bytes()); // map_channel
        for f in [0.0f32, 0.0, 1.0, 1.0, 0.0] {
            mat.extend_from_slice(&f.to_le_bytes());
        }
        mat.extend_from_slice(&3u32.to_le_bytes()); // wrap_u
        mat.extend_from_slice(&3u32.to_le_bytes()); // wrap_v
        mat.extend_from_slice(&0x8410u32.to_le_bytes()); // flags
        for f in [0.4f32, 0.4, 0.4, 0.8, 0.8, 0.8, 0.5, 0.5, 0.5, 1.0, 32.0, 0.5] {
            mat.extend_from_slice(&f.to_le_bytes());
        }
        push_chunk(&mut buf, 5, 18, &mat);

        // Mesh chunk (0, 1) with 3 verts + 1 triangle + 1 face block
        let mut mesh = Vec::new();
        mesh.extend_from_slice(b"e_body\0");
        mesh.extend_from_slice(&10u32.to_le_bytes()); // node_id
        mesh.extend_from_slice(&u32::MAX.to_le_bytes()); // parent_id
        // PRS (56 bytes): pos=(1,2,3), rot=0, axis=(1,0,0), scale=(1,1,1), scale_rot=0, axis=(1,0,0)
        for f in [1.0f32, 2.0, 3.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0] {
            mesh.extend_from_slice(&f.to_le_bytes());
        }
        // NodeTM 3x4 (48 bytes): translation (10, 20, 30)
        for f in [1.0f32, 0.0, 0.0, 10.0, 0.0, 1.0, 0.0, 20.0, 0.0, 0.0, 1.0, 30.0] {
            mesh.extend_from_slice(&f.to_le_bytes());
        }
        // AABB
        for f in [0.0f32, 0.0, 0.0, 1.0, 1.0, 1.0] {
            mesh.extend_from_slice(&f.to_le_bytes());
        }
        mesh.extend_from_slice(&3u32.to_le_bytes()); // vc
        mesh.extend_from_slice(&0x07u32.to_le_bytes()); // pos+norm + uv
        for p in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            for c in p {
                mesh.extend_from_slice(&c.to_le_bytes());
            }
            for n in [0.0f32, 0.0, 1.0] {
                mesh.extend_from_slice(&n.to_le_bytes());
            }
        }
        for uv in [[0.0f32, 0.0], [1.0, 0.0], [0.0, 1.0]] {
            mesh.extend_from_slice(&uv[0].to_le_bytes());
            mesh.extend_from_slice(&uv[1].to_le_bytes());
        }
        mesh.extend_from_slice(&1u32.to_le_bytes()); // tri_count
        for idx in [0u16, 1, 2] {
            mesh.extend_from_slice(&idx.to_le_bytes());
        }
        mesh.extend_from_slice(&1u32.to_le_bytes()); // fb_count
        mesh.extend_from_slice(b"external::carpaint\0");
        for u in [1u32, 0, 3, 0] {
            mesh.extend_from_slice(&u.to_le_bytes());
        }
        push_chunk(&mut buf, 0, 1, &mesh);

        let sgc = SgcFile::parse(&buf).unwrap();
        assert_eq!(sgc.chunks.len(), 2);
        assert_eq!(sgc.materials.len(), 1);
        assert_eq!(sgc.materials[0].name, "external::carpaint");
        assert_eq!(
            sgc.materials[0].primary_texture.as_deref(),
            Some("car_ext.dds")
        );

        let scene = SgcScene::parse(&buf).unwrap();
        assert_eq!(scene.meshes.len(), 1);
        assert_eq!(scene.meshes[0].positions.len(), 3);
        assert_eq!(scene.meshes[0].face_blocks.len(), 1);
        let mats = scene.compute_mesh_world_matrices();
        // Combined translation = NodeTM(10,20,30) + ObjectOffset(1,2,3) = (11,22,33)
        assert!((mats[0][3][0] - 11.0).abs() < 1e-5);
        assert!((mats[0][3][1] - 22.0).abs() < 1e-5);
        assert!((mats[0][3][2] - 33.0).abs() < 1e-5);
    }

    #[test]
    fn evaluates_sgc_deformation_and_verifies_shipped_car_deform_tables() {
        let base = [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let deform = SgcDeformData {
            displacements: vec![[0.0, 0.002, 0.0], [0.0, 0.0, -0.003]],
            zone_weights: vec![
                vec![],
                vec![
                    SgcDeformZoneWeight {
                        vertex_index: 0,
                        weight: 1.0,
                    },
                    SgcDeformZoneWeight {
                        vertex_index: 1,
                        weight: 0.5,
                    },
                ],
            ],
        };
        let mut zones = [0.0f32; 64];
        zones[1] = 1.0;
        let mut out = base;
        let max_d = deform.evaluate(&base, &zones, &mut out);
        // Vertex 0: 0.002 * 100 = 0.20 m; Vertex 1: -0.003 * 50 = -0.15 m
        assert!((out[0][1] - 0.20).abs() < 1e-5);
        assert!((out[1][2] + 0.15).abs() < 1e-5);
        assert!((max_d - 0.20).abs() < 1e-5);
        let mut scrape = [0.0f32; 2];
        let max_ds = deform.evaluate_with_scrape(&base, &zones, &mut out, &mut scrape);
        assert!((max_ds - 0.20).abs() < 1e-5);
        assert!((scrape[0] - 1.0).abs() < 1e-5, "full zone weight -> scrape 1.0");
        assert!((scrape[1] - 0.5).abs() < 1e-5, "half zone weight -> scrape 0.5");
        let zero_zones = [0.0f32; 64];
        let _ = deform.evaluate_with_scrape(&base, &zero_zones, &mut out, &mut scrape);
        assert_eq!(scrape, [0.0, 0.0], "pristine zones -> scrape 0.0");

        let accent = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Cars/ACCENT/ACCENT.sgc");
        if accent.exists() {
            let scene = SgcScene::parse(&std::fs::read(accent).unwrap()).unwrap();
            let body = scene
                .meshes
                .iter()
                .find(|m| m.name == "e_body")
                .expect("ACCENT e_body");
            let def = body.deform.as_ref().expect("ACCENT e_body deform data");
            assert_eq!(def.displacements.len(), body.positions.len());
            assert_eq!(def.zone_weights.len(), 64);
            let mut full = [1.0f32; 64];
            full[0] = 0.0;
            let mut deformed = body.positions.clone();
            let disp = def.evaluate(&body.positions, &full, &mut deformed);
            assert!(
                disp > 0.15 && disp < 0.50,
                "expected ACCENT e_body max deformation in 0.15..0.50 m, got {disp:.4}"
            );
            assert!(scene.meshes.iter().any(|m| {
                m.classify_car_part() == SgcCarPartKind::SteeringWheel
            }));
            assert!(scene.meshes.iter().any(|m| {
                m.classify_car_part()
                    == SgcCarPartKind::Detachable(SgcDetachablePanelKind::FrontBumper)
            }));
        }
    }

    #[test]
    fn classify_car_part_includes_interior_doors() {
        let make = |name: &str| SgcMesh {
            kind: SgcChunkKind::Mesh(1),
            name: name.to_string(),
            node_id: 0,
            parent_id: 0,
            object_offset: SgcPrs::default(),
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
        assert_eq!(
            make("i_door_l").classify_car_part(),
            SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorLeft)
        );
        assert_eq!(
            make("i_door_l_mat").classify_car_part(),
            SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorLeft)
        );
        assert_eq!(
            make("i_door_r").classify_car_part(),
            SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorRight)
        );
        assert_eq!(
            make("i_door_r_mat").classify_car_part(),
            SgcCarPartKind::Detachable(SgcDetachablePanelKind::DoorRight)
        );
    }

    #[test]
    fn audit_b_f8_nan_zone_damage_is_ignored_instead_of_clamping_to_100_percent() {
        let deform = SgcDeformData {
            displacements: vec![[1.0, 0.0, 0.0]],
            zone_weights: vec![vec![SgcDeformZoneWeight {
                vertex_index: 0,
                weight: 1.0,
            }]],
        };
        let base = [[0.0, 0.0, 0.0]];
        let mut out = base;
        let mut scrape = [1.0f32];
        let mut dmg = [0.0f32; 64];
        dmg[0] = f32::NAN;
        let disp = deform.evaluate_with_scrape(&base, &dmg, &mut out, &mut scrape);
        assert_eq!(disp, 0.0);
        assert_eq!(out[0], [0.0, 0.0, 0.0]);
        assert_eq!(scrape[0], 0.0);
    }

    #[test]
    fn parses_collision_mesh_chunk_with_uv_maps_and_trailing_bytes() {
        let mut payload = Vec::new();
        payload.extend_from_slice(b"c_e_body\0");
        payload.extend_from_slice(&42u32.to_le_bytes()); // node_id
        payload.extend_from_slice(&u32::MAX.to_le_bytes()); // parent_id
        // ObjectOffset PRS: pos=(0.1, 0.2, 0.3), rot=0, scale=(1,1,1)
        for f in [0.1f32, 0.2, 0.3, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0] {
            payload.extend_from_slice(&f.to_le_bytes());
        }
        // NodeTM 3x4: translation (1.0, 2.0, 3.0)
        for f in [1.0f32, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 2.0, 0.0, 0.0, 1.0, 3.0] {
            payload.extend_from_slice(&f.to_le_bytes());
        }
        // 3 vertices
        payload.extend_from_slice(&3u32.to_le_bytes());
        for v in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            for c in v {
                payload.extend_from_slice(&c.to_le_bytes());
            }
        }
        // 3 UVs
        payload.extend_from_slice(&3u32.to_le_bytes());
        for uv in [[0.0f32, 0.0], [1.0, 0.0], [0.0, 1.0]] {
            payload.extend_from_slice(&uv[0].to_le_bytes());
            payload.extend_from_slice(&uv[1].to_le_bytes());
        }
        // 1 face
        payload.extend_from_slice(&1u32.to_le_bytes());
        for idx in [0u32, 1, 2, 0, 1, 2] {
            payload.extend_from_slice(&idx.to_le_bytes());
        }
        // has_maps = 1
        payload.push(1);
        // map0: coll.tga (2x2) -> deform_map
        payload.extend_from_slice(b"coll.tga\0");
        payload.extend_from_slice(&2u32.to_le_bytes());
        payload.push(1);
        payload.extend_from_slice(&[1, 2, 3, 4]);
        // map1: coll2.tga (2x2) -> damage_map
        payload.extend_from_slice(b"coll2.tga\0");
        payload.extend_from_slice(&2u32.to_le_bytes());
        payload.push(1);
        payload.extend_from_slice(&[11, 12, 13, 14]);
        // Trailing bytes (matching 17/108 RSF cars) must be ignored cleanly.
        payload.extend_from_slice(&[0xAA; 60]);

        let mut buf = Vec::from(SGC_MAGIC.as_slice());
        push_chunk(&mut buf, 16, 0, &payload);
        let scene = SgcScene::parse(&buf).unwrap();
        let body = scene.body_collision_mesh().expect("c_e_body present");
        assert_eq!(body.vertices.len(), 3);
        assert_eq!(body.faces.len(), 1);
        let def_map = body.deform_map.as_ref().expect("deform_map");
        assert_eq!(def_map.name, "coll.tga");
        assert_eq!(def_map.data, vec![1, 2, 3, 4]);
        let dmg_map = body.damage_map.as_ref().expect("damage_map");
        assert_eq!(dmg_map.name, "coll2.tga");
        assert_eq!(dmg_map.data, vec![11, 12, 13, 14]);
        // Vertex 0: LH (1.1, 2.2, 3.3) -> RH Z-up _VF (1.1, 3.3, 2.2)
        let phys = body.transformed_vertices_phys();
        assert!((phys[0][0] - 1.1).abs() < 1e-5);
        assert!((phys[0][1] - 3.3).abs() < 1e-5);
        assert!((phys[0][2] - 2.2).abs() < 1e-5);
    }

    #[test]
    fn parses_shadow_volume_chunk_attachment_rules_and_shipped_corpus() {
        let mut payload = Vec::new();
        payload.extend_from_slice(b"s_e_body\0");
        payload.extend_from_slice(&7u32.to_le_bytes()); // node_id
        payload.extend_from_slice(&3u32.to_le_bytes()); // parent_id
        for f in [0.0f32, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0] {
            payload.extend_from_slice(&f.to_le_bytes());
        }
        for f in [1.0f32, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            payload.extend_from_slice(&f.to_le_bytes());
        }
        // 3 vertices
        payload.extend_from_slice(&3u32.to_le_bytes());
        for v in [[0.0f32, 1.0, 0.0], [0.0, 1.0, 1.0], [1.0, 1.0, 0.0]] {
            for c in v {
                payload.extend_from_slice(&c.to_le_bytes());
            }
        }
        // 1 face with +Y normal
        payload.extend_from_slice(&1u32.to_le_bytes());
        for idx in [0u32, 1, 2] {
            payload.extend_from_slice(&idx.to_le_bytes());
        }
        for c in [0.0f32, 1.0, 0.0] {
            payload.extend_from_slice(&c.to_le_bytes());
        }
        // 1 boundary edge
        payload.extend_from_slice(&1u32.to_le_bytes());
        for w in [0u32, 1, 0, u32::MAX] {
            payload.extend_from_slice(&w.to_le_bytes());
        }

        let mut buf = Vec::from(SGC_MAGIC.as_slice());
        push_chunk(&mut buf, 17, 0, &payload);
        let scene = SgcScene::parse(&buf).unwrap();
        assert_eq!(scene.shadow_volumes.len(), 1);
        let sv = &scene.shadow_volumes[0];
        assert_eq!(sv.name, "s_e_body");
        assert_eq!(sv.vertices.len(), 3);
        assert_eq!(sv.faces.len(), 1);
        assert_eq!(sv.faces[0].normal, [0.0, 1.0, 0.0]);
        assert_eq!(sv.edges.len(), 1);
        assert_eq!(sv.edges[0].f1, u32::MAX);
        // Retail `0x1001fb30` matching rules:
        assert!(sv.matches_exterior_geom_name("e_body"));
        assert!(!sv.matches_exterior_geom_name("i_body"));
        assert!(!sv.matches_exterior_geom_name("E_body"));
        let mut sv2 = sv.clone();
        sv2.name = "s_bonnet".to_string();
        assert!(sv2.matches_exterior_geom_name("e_bonnet"));
        assert!(!sv2.matches_exterior_geom_name("e_bumper_f"));

        // Reject out-of-bounds face vertex index.
        let mut bad = payload.clone();
        let face_v0_off = bad.len() - 4 - 16 - 24;
        bad[face_v0_off..face_v0_off + 4].copy_from_slice(&99u32.to_le_bytes());
        assert!(SgcShadowVolume::parse(&bad).is_err());

        // Corpus check across all shipped `.sgc` car files when `out/rbr_game/Cars` exists.
        let cars_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/Cars");
        if cars_dir.is_dir() {
            let mut sgc_files = Vec::new();
            if let Ok(entries) = std::fs::read_dir(&cars_dir) {
                for entry in entries.flatten() {
                    let p = entry.path();
                    if p.is_dir()
                        && let Ok(sub) = std::fs::read_dir(&p)
                    {
                        for fe in sub.flatten() {
                            let fp = fe.path();
                            if fp.extension().is_some_and(|e| e.eq_ignore_ascii_case("sgc")) {
                                sgc_files.push(fp);
                            }
                        }
                    }
                }
            }
            assert!(sgc_files.len() >= 100, "expected >= 100 shipped car .sgc files");
            let mut total_chunks = 0usize;
            for fp in &sgc_files {
                let bytes = std::fs::read(fp).expect("read shipped .sgc");
                let parsed = SgcScene::parse(&bytes)
                    .unwrap_or_else(|e| panic!("failed parsing {}: {e}", fp.display()));
                assert!(
                    !parsed.shadow_volumes.is_empty(),
                    "shipped car {} must contain >= 1 (17, 0) ShadowVolume chunk",
                    fp.display()
                );
                total_chunks += parsed.shadow_volumes.len();
            }
            assert!(total_chunks >= 2000, "expected >= 2000 shadow volume chunks, got {total_chunks}");
        }
    }

    #[test]
    fn a1_o6_4_deform_nonfinite_weight_and_displacement_do_not_crumple_or_emit_nan() {
        let deform = SgcDeformData {
            displacements: vec![[0.01, 0.0, 0.0], [f32::NAN, f32::INFINITY, 0.0]],
            zone_weights: vec![vec![
                SgcDeformZoneWeight { vertex_index: 0, weight: f32::NAN },
                SgcDeformZoneWeight { vertex_index: 1, weight: 1.0 },
            ]],
        };
        let base = vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]];
        let mut out = vec![[0.0; 3]; 2];
        let mut scrape = vec![0.0; 2];
        let mut zone_dmg = [0.0f32; 64];
        zone_dmg[0] = 0.5;
        let max_disp = deform.evaluate_with_scrape(&base, &zone_dmg, &mut out, &mut scrape);
        assert!(max_disp.is_finite());
        assert_eq!(out[0], base[0], "NaN weight must NOT clamp acc[0] to 100.0 crumple");
        assert_eq!(scrape[0], 0.0, "NaN weight must NOT set scrape to 1.0");
        assert_eq!(out[1], base[1], "NaN/Inf displacement must NOT write NaN to GPU vertex buffer");
        assert!(out.iter().all(|p| p.iter().all(|v| v.is_finite())));

        // Verify `parse_car_deform_tail` also sanitizes NaN displacement and NaN weight on parse.
        let mut tail = Vec::new();
        tail.extend_from_slice(&1u32.to_le_bytes()); // morph_count = 1
        tail.extend_from_slice(&1u32.to_le_bytes()); // morph_verts = 1
        tail.push(0u8); // flag
        tail.extend_from_slice(&f32::NAN.to_le_bytes());
        tail.extend_from_slice(&1.0f32.to_le_bytes());
        tail.extend_from_slice(&f32::INFINITY.to_le_bytes());
        tail.extend_from_slice(&1u32.to_le_bytes()); // zone_count = 1
        tail.extend_from_slice(&1u32.to_le_bytes()); // entry cnt = 1
        tail.extend_from_slice(&0u32.to_le_bytes()); // vertex_index = 0
        tail.extend_from_slice(&f32::NAN.to_le_bytes()); // weight = NaN
        let mut reader = Reader::new(&tail);
        let parsed = parse_car_deform_tail(&mut reader, 1).expect("parse deform tail");
        assert_eq!(parsed.displacements[0], [0.0, 1.0, 0.0]);
        assert_eq!(parsed.zone_weights[0][0].weight, 0.0);

        // `R1-A1-2` (`HedgeHog3D.dll!0x10003cf0..0x10003d37`): finite large weights whose
        // `weight * dmg_pct` overflows to `+inf` must clamp to `100.0` (full crumple / scrape `1.0`),
        // while `-inf` finite overflow clamps to `0.0` without poisoning output buffers.
        let deform_ovf = SgcDeformData {
            displacements: vec![[0.01, 0.0, 0.0], [0.01, 0.0, 0.0]],
            zone_weights: vec![vec![
                SgcDeformZoneWeight { vertex_index: 0, weight: 1.0e37 },
                SgcDeformZoneWeight { vertex_index: 1, weight: -1.0e37 },
            ]],
        };
        let mut out_ovf = vec![[0.0; 3]; 2];
        let mut scrape_ovf = vec![0.0; 2];
        let mut zd_ovf = [0.0f32; 64];
        zd_ovf[0] = 1.0;
        let max_d_ovf = deform_ovf.evaluate_with_scrape(&base, &zd_ovf, &mut out_ovf, &mut scrape_ovf);
        assert!((max_d_ovf - 1.0).abs() < 1e-4, "finite +inf overflow must clamp acc to 100.0 (disp=1.0), got {max_d_ovf}");
        assert_eq!(scrape_ovf[0], 1.0, "finite +inf overflow must produce scrape=1.0");
        assert!((out_ovf[0][0] - (base[0][0] + 1.0)).abs() < 1e-4);
        assert_eq!(scrape_ovf[1], 0.0, "finite -inf overflow must clamp to 0.0");
        assert_eq!(out_ovf[1], base[1]);
    }
}
