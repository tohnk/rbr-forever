//! Retail rotating 3D stage-preview map (`Misc/maps.rmb` `MMBK` v1 / `MMAP` v2) and
//! 2D rally/world Bezier map bank (`Misc/maps.m2b` `BANK` v2).
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `0x004c0080`: loads `misc\maps.rmb` (`0x4d4d424b` `"MMBK"` v1) and `misc\maps.m2b`
//! - `0x00583690` (`rbr_menumap3d_validate_mmap_v2_header`): verifies `0x4d4d4150` `"MMAP"` v2
//! - `0x00583700` & `0x00596e40`: parses `MMAP` v2 48-byte header, 20-byte road-ribbon strip
//!   vertices `(x, y, z, u, v)`, 20-byte markers `(x, y, z, flags, marker_type)`, and 24-byte
//!   centerline points `(x, y, z, tx, ty, tz)` plus `stage_length_m`
//! - `0x00583cb0` & `0x00596b50`: tilts and rotates the 3D ribbon (`scale = 0.75`,
//!   `offset = (0, -1.5, 5.5)`, `fov_y = 1.1170107 rad`, `aspect = 4/3`, `near = 1.0`, `far = 200.0`)
//!   with Start (`21`), Finish (`22`), and Split (`23`) markers (swapping Start/Finish when reversed)
//! - `0x005832d0` / `0x00583120` / `0x00582920`: parses `BANK` v2 (`0x42414e4b`) country & world
//!   maps with `1/32` Q5 fixed-point cubic Bezier splines and map labels.

use std::path::Path;

use crate::reader::Reader;
use crate::splash::retail_base_track_id;
use crate::vfs::{read_rbz_entry, resolve_path_ci};
use crate::{FormatError, Result};

const MMBK_MAGIC: u32 = 0x4d4d_424b; // "KBMM" LE -> "MMBK"
const MMAP_MAGIC: u32 = 0x4d4d_4150; // "PAMM" LE -> "MMAP"
const BANK_MAGIC: u32 = 0x4241_4e4b; // "KNAB" LE -> "BANK"

/// Retail `MMAP` v2 Start marker ID (`rbr_sse_non4gb:0x005834d2` / `0x005842c0`).
pub const MENUMAP_MARKER_START: u32 = 21;
/// Retail `MMAP` v2 Finish marker ID (`rbr_sse_non4gb:0x005834db`).
pub const MENUMAP_MARKER_FINISH: u32 = 22;
/// Retail `MMAP` v2 Split marker ID (`rbr_sse_non4gb:0x005842c5`).
pub const MENUMAP_MARKER_SPLIT: u32 = 23;

/// One vertex of the `MMAP` v2 triangle-strip 3D stage road ribbon (`20` bytes on disk).
///
/// In `maps.rmb`, `pos = [x, y, z]` has normalized horizontal coordinates `x, y ∈ [-1, 1]` and
/// normalized elevation `z ∈ [-0.2, 0.2]`. `CPC_MenuMap3D::Load` (`0x00596ee0`) swaps `y` and `z`
/// into D3D Y-up coordinates `(x, z, y)` on upload.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MenuMap3DVertex {
    pub pos: [f32; 3],
    pub uv: [f32; 2],
}

/// One 3D marker along a stock stage in `maps.rmb` (`20` bytes on disk).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MenuMap3DMarker {
    pub pos: [f32; 3],
    pub flags: u32,
    pub marker_type: u32,
}

/// One 3D centerline point + tangent along a stock stage in `maps.rmb` (`24` bytes on disk).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MenuMap3DCenterline {
    pub pos: [f32; 3],
    pub tangent: [f32; 3],
}

/// Parsed `MMAP` v2 3D stage preview entry inside `Misc/maps.rmb`.
#[derive(Debug, Clone, PartialEq)]
pub struct MenuMap3DEntry {
    pub track_id: u32,
    pub vertices: Vec<MenuMap3DVertex>,
    pub markers: Vec<MenuMap3DMarker>,
    pub centerline: Vec<MenuMap3DCenterline>,
    pub stage_length_m: f32,
}

/// Parsed `Misc/maps.rmb` (`MMBK` v1) bank of stock 3D stage preview maps.
///
/// Provenance: rbr_sse_non4gb:0x004c0080, rbr_sse_non4gb:0x00583690, rbr_sse_non4gb:0x00583700, rbr_sse_non4gb:0x00596e40
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MenuMapBank {
    pub entries: Vec<MenuMap3DEntry>,
}

const MAX_MMBK_ENTRIES: usize = 512;
const MAX_MMAP_ITEMS: usize = 65_536;

impl MenuMapBank {
    /// Parses `Misc/maps.rmb` (`MMBK` v1 container of `MMAP` v2 entries).
    ///
    /// Provenance: rbr_sse_non4gb:0x004c0080, rbr_sse_non4gb:0x00583700, rbr_sse_non4gb:0x00596e40
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_u32()?;
        if magic != MMBK_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "MMBK (0x4d4d424b)",
                actual: format!("{magic:#010x}"),
            });
        }
        let version = r.read_u32()?;
        if version != 1 {
            return Err(FormatError::UnsupportedVersion {
                format: "maps.rmb MMBK",
                version,
            });
        }
        let _reserved = r.read_u32()?;
        let count = r.read_u32()? as usize;
        if count > MAX_MMBK_ENTRIES {
            return Err(FormatError::InvalidData {
                context: "maps.rmb",
                detail: format!("entry count {count} exceeds limit {MAX_MMBK_ENTRIES}"),
            });
        }

        let mut entries = Vec::with_capacity(count);
        for _ in 0..count {
            let track_id = r.read_u32()?;
            let byte_len = r.read_u32()? as usize;
            let blob = r.read_bytes(byte_len)?;
            entries.push(parse_mmap_v2_entry(track_id, blob)?);
        }
        Ok(Self { entries })
    }

    /// Loads `Misc/maps.rmb` from loose files first, then `misc.rbz`.
    pub fn load_from_game_root(game_root: &Path) -> Result<Self> {
        if let Some(loose) = resolve_path_ci(game_root, "Misc/maps.rmb") {
            let bytes = std::fs::read(&loose)?;
            return Self::parse(&bytes);
        }
        let misc_rbz = resolve_path_ci(game_root, "misc.rbz")
            .ok_or_else(|| FormatError::NotFound("misc.rbz (Misc/maps.rmb)".to_string()))?;
        let bytes = read_rbz_entry(&misc_rbz, "Misc/maps.rmb")?;
        Self::parse(&bytes)
    }

    /// Resolves `track_id` (including stock reverse IDs via `rbr_sse_non4gb:0x004a1560`)
    /// to `(entry, is_reversed)`.
    #[must_use]
    pub fn lookup_stage(&self, track_id: u32) -> Option<(&MenuMap3DEntry, bool)> {
        let (base_id, is_reversed) = retail_base_track_id(track_id);
        let entry = self.entries.iter().find(|e| e.track_id == base_id)?;
        Some((entry, is_reversed))
    }
}

fn parse_mmap_v2_entry(track_id: u32, blob: &[u8]) -> Result<MenuMap3DEntry> {
    if blob.len() < 48 {
        return Err(FormatError::UnexpectedEof {
            offset: 0,
            needed: 48,
            available: blob.len(),
        });
    }
    let mut hr = Reader::new(blob);
    let magic = hr.read_u32()?;
    if magic != MMAP_MAGIC {
        return Err(FormatError::InvalidMagic {
            expected: "MMAP (0x4d4d4150)",
            actual: format!("{magic:#010x}"),
        });
    }
    let version = hr.read_u32()?;
    if version != 2 {
        return Err(FormatError::UnsupportedVersion {
            format: "maps.rmb MMAP",
            version,
        });
    }
    let _flags = hr.read_u32()?;
    let vertex_count = hr.read_u32()? as usize;
    let vertex_offset = hr.read_u32()? as usize;
    let marker_count = hr.read_u32()? as usize;
    let marker_offset = hr.read_u32()? as usize;
    let centerline_count = hr.read_u32()? as usize;
    let centerline_offset = hr.read_u32()? as usize;
    let _extra_count = hr.read_u32()?;
    let _extra_offset = hr.read_u32()?;
    let stage_length_m = hr.read_f32()?;

    if vertex_count > MAX_MMAP_ITEMS
        || marker_count > MAX_MMAP_ITEMS
        || centerline_count > MAX_MMAP_ITEMS
    {
        return Err(FormatError::InvalidData {
            context: "maps.rmb.mmap",
            detail: format!(
                "implausible counts verts={vertex_count} markers={marker_count} cl={centerline_count}"
            ),
        });
    }

    let vertices = {
        let needed = vertex_count
            .checked_mul(20)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.verts",
                detail: "vertex byte length overflow".to_string(),
            })?;
        let end = vertex_offset
            .checked_add(needed)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.verts",
                detail: "vertex range overflow".to_string(),
            })?;
        if end > blob.len() {
            return Err(FormatError::UnexpectedEof {
                offset: vertex_offset,
                needed,
                available: blob.len().saturating_sub(vertex_offset),
            });
        }
        let mut vr = Reader::new(&blob[vertex_offset..end]);
        let mut out = Vec::with_capacity(vertex_count);
        for _ in 0..vertex_count {
            let x = vr.read_f32()?;
            let y = vr.read_f32()?;
            let z = vr.read_f32()?;
            let u = vr.read_f32()?;
            let v = vr.read_f32()?;
            out.push(MenuMap3DVertex {
                pos: [x, y, z],
                uv: [u, v],
            });
        }
        out
    };

    let markers = {
        let needed = marker_count
            .checked_mul(20)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.markers",
                detail: "marker byte length overflow".to_string(),
            })?;
        let end = marker_offset
            .checked_add(needed)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.markers",
                detail: "marker range overflow".to_string(),
            })?;
        if end > blob.len() {
            return Err(FormatError::UnexpectedEof {
                offset: marker_offset,
                needed,
                available: blob.len().saturating_sub(marker_offset),
            });
        }
        let mut mr = Reader::new(&blob[marker_offset..end]);
        let mut out = Vec::with_capacity(marker_count);
        for _ in 0..marker_count {
            let x = mr.read_f32()?;
            let y = mr.read_f32()?;
            let z = mr.read_f32()?;
            let flags = mr.read_u32()?;
            let marker_type = mr.read_u32()?;
            out.push(MenuMap3DMarker {
                pos: [x, y, z],
                flags,
                marker_type,
            });
        }
        out
    };

    let centerline = {
        let needed = centerline_count
            .checked_mul(24)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.centerline",
                detail: "centerline byte length overflow".to_string(),
            })?;
        let end = centerline_offset
            .checked_add(needed)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.rmb.centerline",
                detail: "centerline range overflow".to_string(),
            })?;
        if end > blob.len() {
            return Err(FormatError::UnexpectedEof {
                offset: centerline_offset,
                needed,
                available: blob.len().saturating_sub(centerline_offset),
            });
        }
        let mut cr = Reader::new(&blob[centerline_offset..end]);
        let mut out = Vec::with_capacity(centerline_count);
        for _ in 0..centerline_count {
            let px = cr.read_f32()?;
            let py = cr.read_f32()?;
            let pz = cr.read_f32()?;
            let tx = cr.read_f32()?;
            let ty = cr.read_f32()?;
            let tz = cr.read_f32()?;
            out.push(MenuMap3DCenterline {
                pos: [px, py, pz],
                tangent: [tx, ty, tz],
            });
        }
        out
    };

    Ok(MenuMap3DEntry {
        track_id,
        vertices,
        markers,
        centerline,
        stage_length_m,
    })
}

/// One cubic Bezier knot in `Misc/maps.m2b` (`16` bytes, Q5 `1/32` pixel coordinates; `0x00582920`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MenuMap2DKnot {
    pub pos: [f32; 2],
    pub in_handle: [f32; 2],
    pub out_handle: [f32; 2],
    pub arc_t: f32,
}

/// One named 2D Bezier spline in `Misc/maps.m2b` (`0x00583120`, `0x00582920`).
#[derive(Debug, Clone, PartialEq)]
pub struct MenuMap2DSpline {
    pub name: String,
    pub knots: Vec<MenuMap2DKnot>,
}

/// One 2D map label / pin in `Misc/maps.m2b` (`12` bytes, Q5 `1/32` coordinates; `0x00582d90`).
#[derive(Debug, Clone, PartialEq)]
pub struct MenuMap2DLabel {
    pub id: i32,
    pub kind: u32,
    pub pos: [f32; 2],
}

/// One country or `"world"` 2D map entry in `Misc/maps.m2b`.
#[derive(Debug, Clone, PartialEq)]
pub struct MenuMap2DEntry {
    pub name: String,
    pub splines: Vec<MenuMap2DSpline>,
    pub labels: Vec<MenuMap2DLabel>,
}

/// Parsed `Misc/maps.m2b` (`BANK` v2) 2D rally/world Bezier map bank (`rbr_sse_non4gb:0x005832d0`).
///
/// Provenance: rbr_sse_non4gb:0x005832d0, rbr_sse_non4gb:0x00583120, rbr_sse_non4gb:0x00582920
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MenuMap2DBank {
    pub entries: Vec<MenuMap2DEntry>,
}

const Q5_SCALE: f32 = 0.03125; // 1.0 / 32.0 (`rbr_sse_non4gb:0x0073b418`)

impl MenuMap2DSpline {
    /// Evaluates the cubic Bezier spline at knot parameter `u ∈ [0, knots.len() - 1]`
    /// matching `rbr_sse_non4gb:0x00582920`.
    #[must_use]
    pub fn evaluate(&self, u: f32) -> Option<[f32; 2]> {
        let n = self.knots.len();
        if n == 0 {
            return None;
        }
        if n == 1 || !u.is_finite() || u <= 0.0 {
            return Some(self.knots[0].pos);
        }
        let seg = u.floor() as usize;
        if seg >= n - 1 {
            return Some(self.knots[n - 1].pos);
        }
        let t = (u - seg as f32).clamp(0.0, 1.0);
        let omt = 1.0 - t;
        let b0 = omt * omt * omt;
        let b1 = 3.0 * omt * omt * t;
        let b2 = 3.0 * omt * t * t;
        let b3 = t * t * t;
        let k0 = &self.knots[seg];
        let k1 = &self.knots[seg + 1];
        let x = b0 * k0.pos[0] + b1 * k0.out_handle[0] + b2 * k1.in_handle[0] + b3 * k1.pos[0];
        let y = b0 * k0.pos[1] + b1 * k0.out_handle[1] + b2 * k1.in_handle[1] + b3 * k1.pos[1];
        Some([x, y])
    }
}

impl MenuMap2DBank {
    /// Parses `Misc/maps.m2b` (`BANK` v2).
    ///
    /// Provenance: rbr_sse_non4gb:0x005832d0, rbr_sse_non4gb:0x00583120
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_u32()?;
        if magic != BANK_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "BANK (0x42414e4b)",
                actual: format!("{magic:#010x}"),
            });
        }
        let version = r.read_u32()?;
        if version != 2 {
            return Err(FormatError::UnsupportedVersion {
                format: "maps.m2b BANK",
                version,
            });
        }
        let _reserved = r.read_u32()?;
        let count = r.read_u32()? as usize;
        if count == 0 || count > MAX_MMBK_ENTRIES {
            return Err(FormatError::InvalidData {
                context: "maps.m2b",
                detail: format!("implausible entry count {count}"),
            });
        }
        let mut offsets = Vec::with_capacity(count);
        for _ in 0..count {
            offsets.push(r.read_u32()? as usize);
        }

        let mut entries = Vec::with_capacity(count);
        for base in offsets {
            entries.push(parse_m2b_entry(data, base)?);
        }
        Ok(Self { entries })
    }

    /// Loads `Misc/maps.m2b` from loose files first, then `misc.rbz`.
    pub fn load_from_game_root(game_root: &Path) -> Result<Self> {
        if let Some(loose) = resolve_path_ci(game_root, "Misc/maps.m2b") {
            let bytes = std::fs::read(&loose)?;
            return Self::parse(&bytes);
        }
        let misc_rbz = resolve_path_ci(game_root, "misc.rbz")
            .ok_or_else(|| FormatError::NotFound("misc.rbz (Misc/maps.m2b)".to_string()))?;
        let bytes = read_rbz_entry(&misc_rbz, "Misc/maps.m2b")?;
        Self::parse(&bytes)
    }

    /// Looks up a 2D map entry by name (e.g. `"1"`..`"6"`, `"world"`).
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&MenuMap2DEntry> {
        self.entries.iter().find(|e| e.name.eq_ignore_ascii_case(name))
    }
}

fn parse_m2b_entry(data: &[u8], base: usize) -> Result<MenuMap2DEntry> {
    let end_hdr = base.checked_add(32).ok_or_else(|| FormatError::InvalidData {
        context: "maps.m2b.entry",
        detail: "entry header offset overflow".to_string(),
    })?;
    if end_hdr > data.len() {
        return Err(FormatError::UnexpectedEof {
            offset: base,
            needed: 32,
            available: data.len().saturating_sub(base),
        });
    }
    let mut hr = Reader::new(&data[base..end_hdr]);
    let name = hr.read_fixed_cstr(16)?;
    let spline_count = hr.read_u32()? as usize;
    let splines_rel = hr.read_u32()? as usize;
    let label_count = hr.read_u32()? as usize;
    let labels_rel = hr.read_u32()? as usize;

    if spline_count > MAX_MMAP_ITEMS || label_count > MAX_MMAP_ITEMS {
        return Err(FormatError::InvalidData {
            context: "maps.m2b.entry",
            detail: format!("implausible counts splines={spline_count} labels={label_count}"),
        });
    }

    let splines_off = base
        .checked_add(splines_rel)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.splines",
            detail: "spline table offset overflow".to_string(),
        })?;
    let splines_bytes = spline_count
        .checked_mul(28)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.splines",
            detail: "spline table size overflow".to_string(),
        })?;
    let splines_end = splines_off
        .checked_add(splines_bytes)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.splines",
            detail: "spline table end overflow".to_string(),
        })?;
    if splines_end > data.len() {
        return Err(FormatError::UnexpectedEof {
            offset: splines_off,
            needed: splines_bytes,
            available: data.len().saturating_sub(splines_off),
        });
    }

    let mut sr = Reader::new(&data[splines_off..splines_end]);
    let mut splines = Vec::with_capacity(spline_count);
    for _ in 0..spline_count {
        let sname = sr.read_fixed_cstr(16)?;
        let knot_count = sr.read_u32()? as usize;
        let knots_rel = sr.read_u32()? as usize;
        let _sample_count = sr.read_u32()?;
        if knot_count > MAX_MMAP_ITEMS {
            return Err(FormatError::InvalidData {
                context: "maps.m2b.knots",
                detail: format!("implausible knot count {knot_count}"),
            });
        }
        let knots_off = base
            .checked_add(knots_rel)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.m2b.knots",
                detail: "knots offset overflow".to_string(),
            })?;
        let knots_bytes = knot_count
            .checked_mul(16)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.m2b.knots",
                detail: "knots byte size overflow".to_string(),
            })?;
        let knots_end = knots_off
            .checked_add(knots_bytes)
            .ok_or_else(|| FormatError::InvalidData {
                context: "maps.m2b.knots",
                detail: "knots end overflow".to_string(),
            })?;
        if knots_end > data.len() {
            return Err(FormatError::UnexpectedEof {
                offset: knots_off,
                needed: knots_bytes,
                available: data.len().saturating_sub(knots_off),
            });
        }
        let mut kr = Reader::new(&data[knots_off..knots_end]);
        let mut knots = Vec::with_capacity(knot_count);
        for _ in 0..knot_count {
            let px = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let py = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let ix = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let iy = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let ox = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let oy = (kr.read_u16()? as i16) as f32 * Q5_SCALE;
            let arc_t = kr.read_f32()?;
            knots.push(MenuMap2DKnot {
                pos: [px, py],
                in_handle: [ix, iy],
                out_handle: [ox, oy],
                arc_t,
            });
        }
        splines.push(MenuMap2DSpline { name: sname, knots });
    }

    let labels_off = base
        .checked_add(labels_rel)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.labels",
            detail: "labels offset overflow".to_string(),
        })?;
    let labels_bytes = label_count
        .checked_mul(12)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.labels",
            detail: "labels byte size overflow".to_string(),
        })?;
    let labels_end = labels_off
        .checked_add(labels_bytes)
        .ok_or_else(|| FormatError::InvalidData {
            context: "maps.m2b.labels",
            detail: "labels end overflow".to_string(),
        })?;
    if labels_end > data.len() {
        return Err(FormatError::UnexpectedEof {
            offset: labels_off,
            needed: labels_bytes,
            available: data.len().saturating_sub(labels_off),
        });
    }
    let mut lr = Reader::new(&data[labels_off..labels_end]);
    let mut labels = Vec::with_capacity(label_count);
    for _ in 0..label_count {
        let id = lr.read_i32()?;
        let kind = lr.read_u32()?;
        let x = (lr.read_u16()? as i16) as f32 * Q5_SCALE;
        let y = (lr.read_u16()? as i16) as f32 * Q5_SCALE;
        labels.push(MenuMap2DLabel {
            id,
            kind,
            pos: [x, y],
        });
    }

    Ok(MenuMap2DEntry {
        name,
        splines,
        labels,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_rmb_and_m2b_reject_malformed_inputs_without_panic() {
        assert!(MenuMapBank::parse(&[]).is_err());
        assert!(MenuMapBank::parse(b"BAD!").is_err());
        assert!(MenuMap2DBank::parse(&[]).is_err());
        assert!(MenuMap2DBank::parse(b"KNAB\x02\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00").is_err());
    }

    #[test]
    fn shipped_maps_rmb_and_m2b_parse_all_entries_cleanly() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("misc.rbz").is_file() {
            return;
        }
        let bank = MenuMapBank::load_from_game_root(&root).expect("load Misc/maps.rmb");
        assert_eq!(bank.entries.len(), 25);
        for entry in &bank.entries {
            assert_eq!(entry.vertices.len(), 256);
            assert_eq!(entry.centerline.len(), 128);
            assert!(entry.stage_length_m > 1000.0 && entry.stage_length_m < 30_000.0);
            assert!(entry.markers.iter().any(|m| m.marker_type == MENUMAP_MARKER_START));
            assert!(entry.markers.iter().any(|m| m.marker_type == MENUMAP_MARKER_FINISH));
        }

        // Verify reverse-stage lookup parity (`rbr_sse_non4gb:0x004a1560`).
        let (e41, rev41) = bank.lookup_stage(41).expect("track 41");
        assert_eq!(e41.track_id, 41);
        assert!(!rev41);
        let (e46, rev46) = bank.lookup_stage(46).expect("track 46 -> 41 rev");
        assert_eq!(e46.track_id, 41);
        assert!(rev46);
        assert!(bank.lookup_stage(999).is_none());

        let m2b = MenuMap2DBank::load_from_game_root(&root).expect("load Misc/maps.m2b");
        assert_eq!(m2b.entries.len(), 7);
        let world = m2b.get("world").expect("world 2D map");
        assert_eq!(world.splines.len(), 12);
        assert_eq!(world.labels.len(), 6);
        assert!(world.splines[0].evaluate(0.5).is_some());
    }
}
