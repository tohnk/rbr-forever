//! `.fnc` (version 2) stage fence geometry and texture list parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_006038c0`: version (`2`), fence count, per-fence header + 40-byte posts
//! - `FUN_006058c0`: texture count, fixed string stride, `Textures\<name>.dds` names

use crate::reader::Reader;
use crate::{FormatError, Result};

/// One post/node along a stage fence (`40` bytes on disk in `FUN_006038c0`, `RF-15`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FencePost {
    /// World-space post anchor position `(x, y, z)`.
    pub position: [f32; 3],
    /// Segment AABB center `(x, y, z)` between adjacent posts.
    pub segment_center: [f32; 3],
    /// Segment AABB half-extent `(hx, hy, hz)`.
    pub segment_half_extent: [f32; 3],
    /// Packed D3D9 BGRA vertex tint color (`0xAARRGGBB`).
    pub color_bgra: u32,
}

/// One contiguous fence chain in a `.fnc` file.
#[derive(Debug, Clone, PartialEq)]
pub struct FenceChain {
    pub attrs: [u32; 4],
    pub bbox_center: [f32; 3],
    pub bbox_extents: [f32; 3],
    pub posts: Vec<FencePost>,
}

/// Complete parsed `.fnc` file.
#[derive(Debug, Clone, PartialEq)]
pub struct FncFile {
    pub version: u32,
    pub fences: Vec<FenceChain>,
    pub texture_names: Vec<String>,
}

impl FncFile {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let version = r.read_u32()?;
        if version != 2 {
            return Err(FormatError::UnsupportedVersion {
                format: "fnc",
                version,
            });
        }
        let fence_count = r.read_u32()? as usize;
        if fence_count > 100_000 || fence_count.saturating_mul(44) > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "fnc",
                detail: format!("implausible fence count: {fence_count}"),
            });
        }

        let mut fences = Vec::with_capacity(fence_count);
        for _ in 0..fence_count {
            let post_count = r.read_u32()? as usize;
            let attrs = [r.read_u32()?, r.read_u32()?, r.read_u32()?, r.read_u32()?];
            let bbox_center = r.read_vec3()?;
            let bbox_extents = r.read_vec3()?;
            let needed = post_count.checked_mul(40).ok_or_else(|| FormatError::InvalidData {
                context: "fnc",
                detail: format!("overflowing post count: {post_count}"),
            })?;
            if needed > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed,
                    available: r.remaining(),
                });
            }
            let mut posts = Vec::with_capacity(post_count);
            for _ in 0..post_count {
                let position = r.read_vec3()?;
                let segment_center = r.read_vec3()?;
                let segment_half_extent = r.read_vec3()?;
                let color_bgra = r.read_u32()?;
                posts.push(FencePost {
                    position,
                    segment_center,
                    segment_half_extent,
                    color_bgra,
                });
            }
            fences.push(FenceChain {
                attrs,
                bbox_center,
                bbox_extents,
                posts,
            });
        }

        // Texture footer (`FUN_006058c0`): only present if fence_count > 0 and remaining >= 4.
        let mut texture_names = Vec::new();
        if fence_count > 0 && r.remaining() >= 4 {
            let tex_count = r.read_u32()? as usize;
            if tex_count > 0 {
                let name_stride = r.read_u32()? as usize;
                if name_stride == 0 {
                    return Err(FormatError::InvalidData {
                        context: "fnc.textures",
                        detail: format!("zero texture name stride for {tex_count} textures"),
                    });
                }
                let needed = tex_count.checked_mul(name_stride).ok_or_else(|| FormatError::InvalidData {
                    context: "fnc.textures",
                    detail: format!("overflowing texture table {tex_count} * {name_stride}"),
                })?;
                if needed > r.remaining() {
                    return Err(FormatError::UnexpectedEof {
                        offset: r.pos(),
                        needed,
                        available: r.remaining(),
                    });
                }
                texture_names.reserve(tex_count);
                for _ in 0..tex_count {
                    texture_names.push(r.read_fixed_cstr(name_stride)?);
                }
            }
        }

        Ok(Self {
            version,
            fences,
            texture_names,
        })
    }

    #[must_use]
    pub fn total_posts(&self) -> usize {
        self.fences.iter().map(|f| f.posts.len()).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_fnc_and_rejects_bad_version() {
        let mut buf = Vec::new();
        buf.extend_from_slice(&2u32.to_le_bytes()); // version
        buf.extend_from_slice(&1u32.to_le_bytes()); // 1 fence
        buf.extend_from_slice(&1u32.to_le_bytes()); // 1 post
        for a in [0u32, 4, 1, 0] {
            buf.extend_from_slice(&a.to_le_bytes());
        }
        for f in [1.0f32, 2.0, 3.0, 0.5, 0.5, 0.5] {
            buf.extend_from_slice(&f.to_le_bytes());
        }
        for f in [1.0f32, 2.0, 3.0, 1.0, 3.0, 3.0, 0.1, 0.1, 0.1] {
            buf.extend_from_slice(&f.to_le_bytes());
        }
        buf.extend_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
        // Footer: 1 texture, stride 8
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&8u32.to_le_bytes());
        buf.extend_from_slice(b"tape\0\0\0\0");

        let fnc = FncFile::parse(&buf).unwrap();
        assert_eq!(fnc.fences.len(), 1);
        assert_eq!(fnc.total_posts(), 1);
        assert_eq!(fnc.texture_names, vec!["tape"]);

        let mut bad = buf.clone();
        bad[0] = 99;
        assert!(matches!(
            FncFile::parse(&bad),
            Err(FormatError::UnsupportedVersion { version: 99, .. })
        ));
    }
}
