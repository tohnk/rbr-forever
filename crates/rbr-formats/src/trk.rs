//! `.trk` chunked track driveline and shape collision mesh parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_0046ed20`: chunk loop (`header_size: u32`, `chunk_type: u32`, `chunk_id: u32`, `payload_size: u32`)
//! - `FUN_0046a530`: chunk `(3, 0x14)` driveline points (`32` bytes each)
//! - `FUN_0046e300`: chunk `(3, 0x16)` shape collision meshes + object instances

use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};
use std::path::Path;

use crate::reader::Reader;
use crate::{FormatError, Result};

/// One sample point along a `.trk` driveline (`FUN_0046a530`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrkDrivelinePoint {
    pub position: [f32; 3],
    pub tangent: [f32; 3],
    pub distance: f32,
    pub attr_a: u16,
    pub attr_b: u16,
}

/// Optional bounding volume stored per shape collision mesh (`FUN_0046e300`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ShapeBounds {
    None,
    /// Axis-aligned bounding box stored on disk as `(center, half_extents)` in `.trk` local space
    /// (`min` holds the box center, `max` holds the positive half-extents — see `FUN_0046e300` and
    /// `rbr_physics::collision` AABB expansion).
    Aabb { min: [f32; 3], max: [f32; 3] },
    Sphere { center: [f32; 3], radius: f32 },
}

/// One triangle in a `.trk` shape collision mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShapeTriangle {
    pub material: u8,
    pub indices: [u32; 3],
}

/// One placed instance of a `.trk` shape collision mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapeInstance {
    pub object_id: u32,
    pub position: [f32; 3],
    pub scale: [f32; 3],
    pub rotation_quat: [f32; 4],
}

/// One shape collision mesh definition from chunk `(3, 0x16)`.
#[derive(Debug, Clone, PartialEq)]
pub struct ShapeCollisionMesh {
    pub name: String,
    pub object_kind: u32,
    pub surface_flag: u8,
    pub is_special: bool,
    pub bounds: ShapeBounds,
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<ShapeTriangle>,
    pub instances: Vec<ShapeInstance>,
}

/// Raw chunk descriptor retained for any additional or unknown `.trk` chunks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrkChunkHeader {
    pub chunk_type: u32,
    pub chunk_id: u32,
    pub payload_offset: usize,
    pub payload_size: usize,
}

/// Complete parsed `.trk` file.
#[derive(Debug, Clone, Default)]
pub struct TrkFile {
    pub chunks: Vec<TrkChunkHeader>,
    pub driveline: Vec<TrkDrivelinePoint>,
    pub shape_meshes: Vec<ShapeCollisionMesh>,
}

impl TrkFile {
    /// Parses a stage `.trk` file (`rbr_sse_non4gb:0x0046ed20`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0046ed20
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let mut out = Self::default();

        while !r.is_eof() {
            let hdr_size = r.read_u32()? as usize;
            if hdr_size < 8 || hdr_size > r.remaining() {
                return Err(FormatError::InvalidData {
                    context: "trk",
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

            out.chunks.push(TrkChunkHeader {
                chunk_type,
                chunk_id,
                payload_offset,
                payload_size,
            });

            if chunk_type == 3 && chunk_id == 0x14 {
                out.driveline = parse_driveline_chunk(payload)?;
            } else if chunk_type == 3 && chunk_id == 0x16 {
                out.shape_meshes = parse_shape_meshes_chunk(payload)?;
            }
        }

        Ok(out)
    }

    /// Returns total stage driveline length (distance of last driveline point).
    #[must_use]
    pub fn total_length(&self) -> f32 {
        self.driveline.last().map_or(0.0, |p| p.distance)
    }

    /// Streams chunk headers from a `.trk` file on disk and decodes ONLY chunk `(3, 0x14)`
    /// (driveline), skipping collision shape meshes via `Seek`.
    pub fn read_driveline_from_file(path: &Path) -> Result<Vec<TrkDrivelinePoint>> {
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
                    context: "trk",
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

            if chunk_type == 3 && chunk_id == 0x14 {
                if payload_size > MAX_DRIVELINE_PAYLOAD {
                    return Err(FormatError::InvalidData {
                        context: "trk.driveline",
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
}

/// Parses `.trk` driveline points (`rbr_sse_non4gb:0x0046a530`).
///
/// Provenance: rbr_sse_non4gb:0x0046a530
fn parse_driveline_chunk(payload: &[u8]) -> Result<Vec<TrkDrivelinePoint>> {
    let mut r = Reader::new(payload);
    let count = r.read_u32()? as usize;
    let needed = count.checked_mul(32).ok_or_else(|| FormatError::InvalidData {
        context: "trk.driveline",
        detail: format!("overflowing driveline count {count}"),
    })?;
    if needed > r.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: r.pos(),
            needed,
            available: r.remaining(),
        });
    }
    let mut pts = Vec::with_capacity(count);
    for _ in 0..count {
        let position = r.read_vec3()?;
        let tangent = r.read_vec3()?;
        let distance = r.read_f32()?;
        let attr_a = r.read_u16()?;
        let attr_b = r.read_u16()?;
        pts.push(TrkDrivelinePoint {
            position,
            tangent,
            distance,
            attr_a,
            attr_b,
        });
    }
    Ok(pts)
}

/// Parses `.trk` shape collision meshes (`rbr_sse_non4gb:0x0046e300`, `[x, y, z, w]` quat order).
///
/// Provenance: rbr_sse_non4gb:0x0046e300
fn parse_shape_meshes_chunk(payload: &[u8]) -> Result<Vec<ShapeCollisionMesh>> {
    let mut r = Reader::new(payload);
    let mesh_count = r.read_u32()? as usize;
    if mesh_count > 65_536 || mesh_count.saturating_mul(23) > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "trk.shape_meshes",
            detail: format!("implausible collision mesh count: {mesh_count}"),
        });
    }

    let mut meshes = Vec::with_capacity(mesh_count);
    for _ in 0..mesh_count {
        let name = r.read_cstr()?;
        let object_kind = r.read_u32()?;
        let surface_flag = r.read_u8()?;
        let is_special = r.read_u8()? != 0;
        let bounds = match r.read_u32()? {
            0 => ShapeBounds::None,
            1 => ShapeBounds::Aabb {
                min: r.read_vec3()?,
                max: r.read_vec3()?,
            },
            2 => ShapeBounds::Sphere {
                center: r.read_vec3()?,
                radius: r.read_f32()?,
            },
            other => {
                return Err(FormatError::InvalidData {
                    context: "trk.shape_meshes",
                    detail: format!("unknown bounding volume kind {other} in mesh '{name}'"),
                });
            }
        };

        let vert_count = r.read_u32()? as usize;
        let vert_bytes = vert_count
            .checked_mul(12)
            .ok_or_else(|| FormatError::InvalidData {
                context: "trk.shape_meshes",
                detail: format!("overflowing vertex count {vert_count}"),
            })?;
        if vert_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: vert_bytes,
                available: r.remaining(),
            });
        }
        let mut vertices = Vec::with_capacity(vert_count);
        for _ in 0..vert_count {
            vertices.push(r.read_vec3()?);
        }

        let tri_count = r.read_u32()? as usize;
        let tri_bytes = tri_count
            .checked_mul(13)
            .ok_or_else(|| FormatError::InvalidData {
                context: "trk.shape_meshes",
                detail: format!("overflowing triangle count {tri_count}"),
            })?;
        if tri_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: tri_bytes,
                available: r.remaining(),
            });
        }
        let mut triangles = Vec::with_capacity(tri_count);
        for _ in 0..tri_count {
            let material = r.read_u8()?;
            let i0 = r.read_u32()?;
            let i1 = r.read_u32()?;
            let i2 = r.read_u32()?;
            triangles.push(ShapeTriangle {
                material,
                indices: [i0, i1, i2],
            });
        }

        let inst_count = r.read_u32()? as usize;
        let inst_bytes = inst_count
            .checked_mul(44)
            .ok_or_else(|| FormatError::InvalidData {
                context: "trk.shape_meshes",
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
            let object_id = r.read_u32()?;
            let position = r.read_vec3()?;
            let scale = r.read_vec3()?;
            let rotation_quat = r.read_vec4()?;
            instances.push(ShapeInstance {
                object_id,
                position,
                scale,
                rotation_quat,
            });
        }

        meshes.push(ShapeCollisionMesh {
            name,
            object_kind,
            surface_flag,
            is_special,
            bounds,
            vertices,
            triangles,
            instances,
        });
    }

    Ok(meshes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_empty_and_synthetic_trk_driveline() {
        assert!(TrkFile::parse(&[]).unwrap().driveline.is_empty());

        let mut payload = Vec::new();
        payload.extend_from_slice(&1u32.to_le_bytes());
        for f in [1.0f32, 2.0, 3.0, 0.0, 1.0, 0.0, 42.5] {
            payload.extend_from_slice(&f.to_le_bytes());
        }
        payload.extend_from_slice(&7u16.to_le_bytes());
        payload.extend_from_slice(&9u16.to_le_bytes());

        let mut file = Vec::new();
        file.extend_from_slice(&8u32.to_le_bytes());
        file.extend_from_slice(&3u32.to_le_bytes());
        file.extend_from_slice(&0x14u32.to_le_bytes());
        file.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        file.extend_from_slice(&payload);

        let trk = TrkFile::parse(&file).unwrap();
        assert_eq!(trk.driveline.len(), 1);
        assert_eq!(trk.total_length(), 42.5);
        assert_eq!(trk.driveline[0].attr_a, 7);
        assert_eq!(trk.driveline[0].attr_b, 9);
    }
}
