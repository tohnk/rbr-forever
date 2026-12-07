//! `.fnc` (version 2) stage fence geometry and texture list parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_006038c0`: version (`2`), fence count, per-fence header + 40-byte posts
//! - `FUN_006058c0`: texture count, fixed string stride, `Textures\<name>.dds` names

use crate::reader::Reader;
use crate::{FormatError, Result};

/// Retail `g_fenceTypes` table entry (`RichardBurnsRally_SSE.exe!0x007d81a0`, 15 entries × `0x2c` B).
///
/// Indexed 0-based by `FenceChain::attrs[0]` (span ribbon style) and `FenceChain::attrs[1]`
/// (post UV style). Controls Verlet cloth tessellation (`cols × rows × layers`), tape tearability,
/// ribbon height, and texture UV tiling.
///
/// Provenance: rbr_sse_non4gb:0x007d81a0, rbr_sse_non4gb:0x006029b0, rbr_sse_non4gb:0x00604610
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetailFenceStyle {
    pub id: u32,
    pub tearable: bool,
    pub cols: u8,
    pub rows: u8,
    pub band_height: f32,
    pub u0: f32,
    pub v0: f32,
    pub u1: f32,
    pub v1: f32,
    pub layers: u8,
    pub layer_step: f32,
}

/// Exact retail `g_fenceTypes` style table (`RichardBurnsRally_SSE.exe!0x007d81a0`, 1-based `id` `1..=15`).
///
/// Provenance: rbr_sse_non4gb:0x006029b0
pub const RETAIL_FENCE_STYLES: [RetailFenceStyle; 15] = [
    // 0: FENCE_TAPE (3 m, tearable 9×2, 0.074 m band, 14x U tile)
    RetailFenceStyle { id: 1, tearable: true, cols: 9, rows: 2, band_height: 0.074, u0: 0.0, v0: 0.0, u1: 14.0, v1: 1.0, layers: 1, layer_step: 0.0 },
    // 1: FENCE_TAPE (6 m, tearable 17×2, 0.074 m band, 28x U tile)
    RetailFenceStyle { id: 2, tearable: true, cols: 17, rows: 2, band_height: 0.074, u0: 0.0, v0: 0.0, u1: 28.0, v1: 1.0, layers: 1, layer_step: 0.0 },
    // 2: FENCE_NET (3 m, non-tearable 9×5, 0.900 m band, 32×27.125 UV)
    RetailFenceStyle { id: 3, tearable: false, cols: 9, rows: 5, band_height: 0.900, u0: 0.0, v0: 0.0, u1: 32.0, v1: 27.125, layers: 1, layer_step: 0.0 },
    // 3: FENCE_NET (6 m, non-tearable 9×5, 0.900 m band, 64×27.125 UV)
    RetailFenceStyle { id: 4, tearable: false, cols: 9, rows: 5, band_height: 0.900, u0: 0.0, v0: 0.0, u1: 64.0, v1: 27.125, layers: 1, layer_step: 0.0 },
    // 4..5: post UV sub-rect 0 (`Signs_road.dds` strip; `0x007d81a0`: tearable=1, rows=2/5)
    RetailFenceStyle { id: 5, tearable: true, cols: 0, rows: 2, band_height: 0.074, u0: 0.961, v0: 0.031, u1: 0.992, v1: 0.730, layers: 1, layer_step: 0.0 },
    RetailFenceStyle { id: 6, tearable: true, cols: 0, rows: 5, band_height: 0.900, u0: 0.961, v0: 0.031, u1: 0.992, v1: 0.730, layers: 1, layer_step: 0.0 },
    // 6..7: post UV sub-rect 1
    RetailFenceStyle { id: 7, tearable: true, cols: 0, rows: 2, band_height: 0.074, u0: 0.816, v0: 0.031, u1: 0.848, v1: 0.730, layers: 1, layer_step: 0.0 },
    RetailFenceStyle { id: 8, tearable: true, cols: 0, rows: 5, band_height: 0.900, u0: 0.816, v0: 0.031, u1: 0.848, v1: 0.730, layers: 1, layer_step: 0.0 },
    // 8..9: post UV sub-rect 2
    RetailFenceStyle { id: 9, tearable: true, cols: 0, rows: 2, band_height: 0.074, u0: 0.863, v0: 0.027, u1: 0.895, v1: 0.730, layers: 1, layer_step: 0.0 },
    RetailFenceStyle { id: 10, tearable: true, cols: 0, rows: 5, band_height: 0.900, u0: 0.863, v0: 0.027, u1: 0.895, v1: 0.730, layers: 1, layer_step: 0.0 },
    // 10..11: post UV sub-rect 3
    RetailFenceStyle { id: 11, tearable: true, cols: 0, rows: 2, band_height: 0.074, u0: 0.910, v0: 0.027, u1: 0.941, v1: 0.730, layers: 1, layer_step: 0.0 },
    RetailFenceStyle { id: 12, tearable: true, cols: 0, rows: 5, band_height: 0.900, u0: 0.910, v0: 0.027, u1: 0.941, v1: 0.730, layers: 1, layer_step: 0.0 },
    // 12..13: BARBED_WIRE (3/6 m, non-tearable, 2 layers dropped by 0.4 m, 0.074 m band)
    RetailFenceStyle { id: 13, tearable: false, cols: 9, rows: 2, band_height: 0.074, u0: 0.0, v0: 0.0, u1: 14.0, v1: 1.0, layers: 2, layer_step: 0.4 },
    RetailFenceStyle { id: 14, tearable: false, cols: 17, rows: 2, band_height: 0.074, u0: 0.0, v0: 0.0, u1: 28.0, v1: 1.0, layers: 2, layer_step: 0.4 },
    // 14: barbed wire post UV sub-rect (`0x007d81a0`: tearable=0, rows=2)
    RetailFenceStyle { id: 15, tearable: false, cols: 0, rows: 2, band_height: 0.074, u0: 0.0, v0: 0.0, u1: 1.0, v1: 1.0, layers: 2, layer_step: 0.4 },
];

/// Retail span top elevation above post foot (`RBR!0x00604610` `[0x795e14] = 1.0f`).
pub const FENCE_SPAN_TOP_Y: f32 = 1.0;
/// Retail post height (`RBR!0x00604960` `[0x72e954] = 1.1f`).
pub const FENCE_POST_HEIGHT: f32 = 1.1;
/// Retail post rod half-width (`RBR!0x00604960` `[0x73569c] = 0.015f`).
pub const FENCE_POST_ROD_HW: f32 = 0.015;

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

impl FenceChain {
    /// Resolved retail span ribbon style (`attrs[0]` indexed into [`RETAIL_FENCE_STYLES`]).
    #[must_use]
    pub fn span_style(&self) -> RetailFenceStyle {
        RETAIL_FENCE_STYLES
            .get(self.attrs[0] as usize)
            .copied()
            .filter(|s| s.cols >= 2 && s.rows >= 2)
            .unwrap_or(RETAIL_FENCE_STYLES[0])
    }

    /// Resolved retail post UV style (`attrs[1]` indexed into [`RETAIL_FENCE_STYLES`]).
    #[must_use]
    pub fn post_style(&self) -> RetailFenceStyle {
        RETAIL_FENCE_STYLES
            .get(self.attrs[1] as usize)
            .copied()
            .unwrap_or(RETAIL_FENCE_STYLES[4])
    }

    /// Span texture index in [`FncFile::texture_names`] (`attrs[2]`).
    #[must_use]
    pub const fn span_tex_idx(&self) -> u32 {
        self.attrs[2]
    }

    /// Post texture index in [`FncFile::texture_names`] (`attrs[3]`).
    #[must_use]
    pub const fn post_tex_idx(&self) -> u32 {
        self.attrs[3]
    }

    /// `true` for barbed wire styles (`attrs[0] ∈ {12, 13}`, skipping ambient wind/gravity in
    /// `NStickSystem::ApplyForces` `RBR!0x006080e0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x006080e0
    #[must_use]
    pub const fn is_barbed_wire(&self) -> bool {
        matches!(self.attrs[0], 12 | 13)
    }
}

/// Complete parsed `.fnc` file.
#[derive(Debug, Clone, PartialEq)]
pub struct FncFile {
    pub version: u32,
    pub fences: Vec<FenceChain>,
    pub texture_names: Vec<String>,
}

impl FncFile {
    /// Parses a `.fnc` v2 stage fence file (`rbr_sse_non4gb:0x006038c0`, `0x006058c0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x006038c0, rbr_sse_non4gb:0x006058c0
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

    #[test]
    fn stage1b2_l13_retail_fence_styles_match_0x007d81a0() {
        for (i, st) in RETAIL_FENCE_STYLES.iter().enumerate() {
            assert_eq!(
                st.id,
                (i as u32) + 1,
                "g_fenceTypes[{i}].id must be 1-based ({}) per 0x007d81a0",
                i + 1
            );
        }
        assert_eq!(RETAIL_FENCE_STYLES[12].id, 13);
        assert_eq!(RETAIL_FENCE_STYLES[13].id, 14);
        for i in [4usize, 6, 8, 10] {
            assert!(RETAIL_FENCE_STYLES[i].tearable);
            assert_eq!(RETAIL_FENCE_STYLES[i].rows, 2);
        }
        for i in [5usize, 7, 9, 11] {
            assert!(RETAIL_FENCE_STYLES[i].tearable);
            assert_eq!(RETAIL_FENCE_STYLES[i].rows, 5);
        }
        assert!(!RETAIL_FENCE_STYLES[14].tearable);
        assert_eq!(RETAIL_FENCE_STYLES[14].rows, 2);
    }
}
