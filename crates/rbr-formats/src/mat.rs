//! `.mat` stage surface material map parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_0046a460` (file loader)
//! - `FUN_0046a290` (binary set/map parser)
//!
//! Layout:
//! - `num_sets: u32`
//! - Repeated `num_sets` times:
//!   - `name: cstr` (e.g. `"standard dry new\0"`, `"standard damp worn\0"`)
//!   - `num_maps: u32`
//!   - Repeated `num_maps` times (stride `0x108` = 264 bytes):
//!     - `width: u32` (typically `16`)
//!     - `height: u32` (typically `16`)
//!     - `cells: [u8; 256]` (16x16 surface material ID grid; NGP enables full 2D `(x, y)` lookup)

use crate::reader::Reader;
use crate::{FormatError, Result};

/// A single 16x16 surface material lookup tile inside a `.mat` file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MaterialMapTile {
    pub width: u32,
    pub height: u32,
    pub cells: [u8; 256],
}

impl MaterialMapTile {
    /// Looks up the surface material ID at integer `(x, y)` using NGP's 2D indexing (`x, y` clamped to `0..16`).
    #[must_use]
    pub fn sample_2d(&self, x: usize, y: usize) -> u8 {
        let w = (self.width as usize).clamp(1, 16);
        let h = (self.height as usize).clamp(1, 16);
        let cx = x.min(w - 1);
        let cy = y.min(h - 1);
        self.cells[cy * w + cx]
    }

    /// Looks up the surface material ID at normalized `(u, v)` using NGP's exact `FUN_1004dfb0`
    /// 2D clamped indexing (`(int)(u * 16.0)` and `(int)(v * 16.0)` clamped to `0..=15`).
    ///
    /// Provenance: ngp_dll:0x1004dfb0
    #[must_use]
    pub fn sample_uv_ngp(&self, u: f32, v: f32) -> u8 {
        let ui = ((u * 16.0) as i32).clamp(0, 15) as usize;
        let vi = ((v * 16.0) as i32).clamp(0, 15) as usize;
        self.cells[vi * 16 + ui]
    }
}

/// One weather/wear condition set (e.g. `"standard dry new"`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MaterialSet {
    pub name: String,
    pub maps: Vec<MaterialMapTile>,
}

impl MaterialSet {
    /// Samples tile `tile_id` at `(u, v)` using NGP's `FUN_1004dfb0` rule, returning `0` if out of range.
    #[must_use]
    pub fn sample_uv_ngp(&self, tile_id: u8, u: f32, v: f32) -> u8 {
        self.maps
            .get(tile_id as usize)
            .map_or(0, |tile| tile.sample_uv_ngp(u, v))
    }
}

/// Complete parsed `.mat` file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MatFile {
    pub sets: Vec<MaterialSet>,
    /// Byte offset where the `num_sets` material table ended (before any trailing community `CMAP` block).
    pub table_end_offset: usize,
    /// `true` if a trailing RSF/community `CMAP` extension block was observed after the standard table.
    pub has_trailing_cmap: bool,
}

impl MatFile {
    /// Parses a stage `.mat` material table (`rbr_sse_non4gb:0x0046a460`, `0x0046a290`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0046a290, rbr_sse_non4gb:0x0046a460
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let num_sets = r.read_u32()? as usize;
        if num_sets > 1024 || num_sets.saturating_mul(5) > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "mat",
                detail: format!("implausible material set count: {num_sets}"),
            });
        }

        let mut sets = Vec::with_capacity(num_sets);
        for _ in 0..num_sets {
            let name = r.read_cstr()?;
            let num_maps = r.read_u32()? as usize;
            let needed = num_maps.checked_mul(0x108).ok_or_else(|| FormatError::InvalidData {
                context: "mat",
                detail: format!("overflowing map count {num_maps} in set '{name}'"),
            })?;
            if needed > r.remaining() {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed,
                    available: r.remaining(),
                });
            }

            let mut maps = Vec::with_capacity(num_maps);
            for _ in 0..num_maps {
                let width = r.read_u32()?;
                let height = r.read_u32()?;
                let cells = r.read_array::<256>()?;
                maps.push(MaterialMapTile {
                    width,
                    height,
                    cells,
                });
            }
            sets.push(MaterialSet { name, maps });
        }

        let table_end_offset = r.pos();
        let has_trailing_cmap = data[table_end_offset..].starts_with(b"CMAP");

        Ok(Self {
            sets,
            table_end_offset,
            has_trailing_cmap,
        })
    }

    /// Finds the first material set matching both weather and wear substrings (case-insensitive, mirroring `FUN_0046a290`).
    #[must_use]
    pub fn find_set(&self, cond_a: &str, cond_b: &str) -> Option<&MaterialSet> {
        let a = cond_a.to_ascii_lowercase();
        let b = cond_b.to_ascii_lowercase();
        self.sets.iter().find(|s| {
            let lower = s.name.to_ascii_lowercase();
            lower.contains(&a) && lower.contains(&b)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_synthetic_mat_and_rejects_truncated() {
        let mut buf = Vec::new();
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(b"standard dry new\0");
        buf.extend_from_slice(&1u32.to_le_bytes());
        buf.extend_from_slice(&16u32.to_le_bytes());
        buf.extend_from_slice(&16u32.to_le_bytes());
        let mut cells = [0x69u8; 256];
        cells[16 * 3 + 5] = 0x2A;
        buf.extend_from_slice(&cells);

        let mat = MatFile::parse(&buf).unwrap();
        assert_eq!(mat.sets.len(), 1);
        assert_eq!(mat.sets[0].name, "standard dry new");
        assert_eq!(mat.sets[0].maps[0].sample_2d(5, 3), 0x2A);
        assert!(mat.find_set("dry", "new").is_some());

        // Truncated tile must fail cleanly.
        assert!(MatFile::parse(&buf[..buf.len() - 1]).is_err());
    }
}
