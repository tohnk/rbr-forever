//! Retail loading splash screens (`Textures/splash.dat` `CHELALIC` archive) and
//! stage-to-splash / reverse-to-base track ID resolution.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `0x00465760` (`rbr_mount_texture_dat_archives`): mounts `Textures\splash.dat`
//! - `0x00465a00` / `0x00465ac0`: formats `Textures\Splash\load_%02d.dds` and
//!   `Textures\Splash\car_%d_1024.dds`
//! - `0x0059acf0` (`CQRTrackLoaderDecorator`): stage `track_id` (`4..=72`) -> `load_%02d.dds`
//! - `0x005b35c0` (`C3DTrackLoaderDecorator`): rally season country splashes (`load_02..08.dds`)
//! - `0x004a1560`: maps reverse stage IDs (`14,15,24,25,35,36,45,46,55,56,65,66`) to their
//!   forward base `track_id` (`10,11,20,22,31,34,42,41,51,54,62,63`).

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;

use crate::dat::DatArchive;
use crate::dds::DdsImage;
use crate::reader::{Reader, decode_latin1};
use crate::vfs::resolve_path_ci;
use crate::{FormatError, Result};

/// Maps a stock RBR stage ID to its forward base track ID and `is_reversed` flag
/// (`rbr_sse_non4gb:0x004a1560`).
///
/// Provenance: rbr_sse_non4gb:0x004a1560
#[must_use]
pub const fn retail_base_track_id(track_id: u32) -> (u32, bool) {
    match track_id {
        14 => (10, true),
        15 => (11, true),
        24 => (20, true),
        25 => (22, true),
        35 => (31, true),
        36 => (34, true),
        45 => (42, true),
        46 => (41, true),
        55 => (51, true),
        56 => (54, true),
        65 => (62, true),
        66 => (63, true),
        other => (other, false),
    }
}

/// Exact retail `CQRTrackLoaderDecorator` (`rbr_sse_non4gb:0x0059acf0`) lookup from numeric
/// `track_id` to `Textures/Splash/LOAD_%02d.dds` index (`10..=60`, default `10`).
///
/// Provenance: rbr_sse_non4gb:0x0059acf0
#[must_use]
pub const fn retail_loading_splash_id(track_id: u32) -> u32 {
    match track_id {
        4 => 54,
        10 | 14 => 11,
        11 | 15 => 12,
        12 => 13,
        13 => 14,
        18 => 55,
        20 | 24 => 15,
        21 => 16,
        22 | 25 => 17,
        23 => 18,
        28 => 56,
        31 | 35 => 19,
        32 => 20,
        33 => 21,
        34 | 36 => 22,
        39 => 57,
        41 | 46 => 23,
        42 | 45 => 24,
        43 => 25,
        44 => 26,
        49 => 58,
        51 | 55 => 27,
        52 => 28,
        53 => 29,
        54 | 56 => 30,
        59 => 59,
        61 => 31,
        62 | 65 => 32,
        63 | 66 => 33,
        64 => 34,
        69 => 60,
        71 => 35,
        72 => 36,
        _ => 10,
    }
}

/// Exact retail `C3DTrackLoaderDecorator` (`rbr_sse_non4gb:0x005b35c0..0x005b3646`) country index
/// derived from `track_id / 10` (`10..=19` -> `0` Finland, `20..=29` -> `1` England, `30..=39` -> `2`
/// Australia/Canberra, `40..=49` -> `3` France, `50..=59` -> `4` Japan, `60..=69` -> `5` USA).
///
/// Provenance: rbr_sse_non4gb:0x005b35c0
#[must_use]
pub const fn retail_rally_country_from_track_id(track_id: u32) -> Option<usize> {
    match track_id / 10 {
        1 => Some(0),
        2 => Some(1),
        3 => Some(2),
        4 => Some(3),
        5 => Some(4),
        6 => Some(5),
        _ => None,
    }
}

/// Exact retail `C3DTrackLoaderDecorator` (`rbr_sse_non4gb:0x005b35c0`) Rally Season splash index:
/// `load_02.dds` when transitioning between countries, or `load_03..=08.dds` for country `0..=5`.
///
/// Provenance: rbr_sse_non4gb:0x005b35c0
#[must_use]
pub const fn retail_rally_country_splash_id(country_idx: usize, switched_country: bool) -> u32 {
    if switched_country {
        return 2;
    }
    match country_idx {
        0 => 3,
        1 => 4,
        2 => 5,
        3 => 6,
        4 => 7,
        5 => 8,
        _ => 10,
    }
}

/// Extracts a numeric RBR `track_id` from a stage spec string such as
/// `"Maps/track-41_O"`, `"track-10"`, or `"Map41"`.
#[must_use]
pub fn track_id_from_stage_spec(spec: &str) -> Option<u32> {
    let norm = spec.replace('\\', "/");
    let leaf = norm.rsplit('/').next().unwrap_or(&norm);
    let stem = leaf.split('.').next().unwrap_or(leaf);
    let lower = stem.to_ascii_lowercase();
    let rest = lower
        .strip_prefix("track-")
        .or_else(|| lower.strip_prefix("track_"))
        .or_else(|| lower.strip_prefix("map"))?;
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    if digits.is_empty() {
        return None;
    }
    digits.parse::<u32>().ok()
}

/// Decoded RGBA8 splash texture ready for GPU upload.
#[derive(Debug, Clone)]
pub struct DecodedSplashImage {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    pub load_id: u32,
}

/// Parsed `Textures/splash.dat` `CHELALIC` archive handle (owning the backing bytes so entries
/// can be decoded on demand without scanning all 36.7 MB into RGBA up front).
///
/// Provenance: rbr_sse_non4gb:0x00465760, rbr_sse_non4gb:0x00465a00, rbr_sse_non4gb:0x00465ac0
#[derive(Debug, Clone)]
pub struct SplashArchive {
    data: Vec<u8>,
    archive: DatArchive,
}

impl SplashArchive {
    /// Opens and indexes `Textures/splash.dat` from `game_root`.
    pub fn open_from_game_root(game_root: &Path) -> Result<Self> {
        let path = resolve_path_ci(game_root, "Textures/splash.dat")
            .ok_or_else(|| FormatError::NotFound("Textures/splash.dat".to_string()))?;
        let data = std::fs::read(&path)?;
        Self::from_bytes(data)
    }

    /// Parses an in-memory `Textures/splash.dat` byte buffer.
    pub fn from_bytes(data: Vec<u8>) -> Result<Self> {
        let archive = DatArchive::parse(&data)?;
        Ok(Self { data, archive })
    }

    /// Number of leaf DDS files indexed inside `splash.dat`.
    #[must_use]
    pub fn file_count(&self) -> usize {
        self.archive.entries.iter().filter(|e| !e.is_dir).count()
    }

    /// Looks up raw DDS bytes by filename (case-insensitive, matching leaf name).
    #[must_use]
    pub fn dds_bytes_by_name(&self, leaf_name: &str) -> Option<&[u8]> {
        let target = leaf_name.to_ascii_lowercase();
        let entry = self
            .archive
            .entries
            .iter()
            .find(|e| !e.is_dir && e.name.to_ascii_lowercase() == target)?;
        self.data.get(entry.abs_offset..entry.abs_offset.checked_add(entry.size)?)
    }

    /// Returns raw DDS bytes for `LOAD_%02d.dds` (`rbr_sse_non4gb:0x00465a00`).
    #[must_use]
    pub fn load_dds_bytes(&self, load_id: u32) -> Option<&[u8]> {
        let name = format!("LOAD_{load_id:02}.dds");
        self.dds_bytes_by_name(&name)
    }

    /// Returns raw DDS bytes for `car_%d_1024.dds` (`rbr_sse_non4gb:0x00465ac0`).
    #[must_use]
    pub fn car_dds_bytes(&self, car_slot: u32) -> Option<&[u8]> {
        let name = format!("car_{car_slot}_1024.dds");
        self.dds_bytes_by_name(&name)
    }

    /// Decodes `LOAD_%02d.dds` (falling back to `LOAD_10.dds` if `load_id` is absent) into RGBA8.
    pub fn decode_load_rgba(&self, load_id: u32) -> Result<Option<DecodedSplashImage>> {
        let (effective_id, bytes) = if let Some(b) = self.load_dds_bytes(load_id) {
            (load_id, b)
        } else if load_id != 10 {
            match self.load_dds_bytes(10) {
                Some(b) => (10, b),
                None => return Ok(None),
            }
        } else {
            return Ok(None);
        };
        let dds = DdsImage::parse(bytes)?;
        let rgba = dds.decode_rgba8(0)?;
        Ok(Some(DecodedSplashImage {
            width: dds.width,
            height: dds.height,
            rgba,
            load_id: effective_id,
        }))
    }
}

/// Reads a single leaf DDS entry by filename from `Textures/splash.dat` using only a small
/// header+directory read and a direct `seek` + `read_exact` (reading ~515 KB instead of 36.7 MB).
fn read_single_splash_entry_bytes(path: &Path, load_id: u32) -> Result<Option<(u32, Vec<u8>)>> {
    let mut f = File::open(path)?;
    let file_len = f.metadata()?.len() as usize;
    if file_len < 16 {
        return Err(FormatError::UnexpectedEof {
            offset: 0,
            needed: 16,
            available: file_len,
        });
    }
    let mut hdr = [0u8; 16];
    f.read_exact(&mut hdr)?;
    if !hdr[0..8].eq_ignore_ascii_case(b"CHELALIC") {
        return Err(FormatError::InvalidMagic {
            expected: "CHELALIC",
            actual: format!("{:02x?}", &hdr[0..8]),
        });
    }
    let node_count = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]) as usize;
    let data_start = u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]) as usize;
    if node_count > 500_000 || data_start < 16 || data_start > file_len {
        return Err(FormatError::InvalidData {
            context: "splash.dat",
            detail: format!("implausible header: node_count={node_count}, data_start={data_start:#x}"),
        });
    }
    let mut dir = vec![0u8; data_start - 16];
    f.read_exact(&mut dir)?;
    let mut r = Reader::new(&dir);

    let want_primary = format!("load_{load_id:02}.dds");
    let want_fallback = "load_10.dds";
    let mut primary_loc: Option<(usize, usize)> = None;
    let mut fallback_loc: Option<(usize, usize)> = None;

    for _ in 0..node_count {
        let rel_offset = r.read_u32()? as usize;
        let size = r.read_u32()? as usize;
        let _parent_meta = r.read_u32()?;
        let child_count = r.read_u32()?;
        let name_len = r.read_u32()? as usize;
        let raw_name = r.read_bytes(name_len)?;
        if child_count != 0 || size == 0 {
            continue;
        }
        let trimmed = match raw_name.iter().position(|&b| b == 0) {
            Some(n) => &raw_name[..n],
            None => raw_name,
        };
        let name_lower = decode_latin1(trimmed).to_ascii_lowercase();
        let Some(abs_off) = data_start.checked_add(rel_offset) else {
            continue;
        };
        if abs_off.checked_add(size).is_none_or(|end| end > file_len) {
            continue;
        }
        if name_lower == want_primary {
            primary_loc = Some((abs_off, size));
            break;
        }
        if load_id != 10 && name_lower == want_fallback {
            fallback_loc = Some((abs_off, size));
        }
    }

    let (effective_id, abs_off, size) = if let Some((o, s)) = primary_loc {
        (load_id, o, s)
    } else if let Some((o, s)) = fallback_loc {
        (10, o, s)
    } else {
        return Ok(None);
    };
    if size > 64 * 1024 * 1024 {
        return Err(FormatError::InvalidData {
            context: "splash.dat",
            detail: format!("entry size {size} exceeds 64 MiB safety cap"),
        });
    }
    f.seek(SeekFrom::Start(abs_off as u64))?;
    let mut bytes = vec![0u8; size];
    f.read_exact(&mut bytes)?;
    Ok(Some((effective_id, bytes)))
}

fn load_retail_splash_by_id(game_root: &Path, load_id: u32) -> Option<DecodedSplashImage> {
    // Loose override check (`Textures/Splash/LOAD_XX.dds`) before `splash.dat`.
    let loose_rel = format!("Textures/Splash/LOAD_{load_id:02}.dds");
    if let Some(loose_path) = resolve_path_ci(game_root, &loose_rel)
        && let Ok(bytes) = std::fs::read(&loose_path)
        && let Ok(dds) = DdsImage::parse(&bytes)
        && let Ok(rgba) = dds.decode_rgba8(0)
    {
        return Some(DecodedSplashImage {
            width: dds.width,
            height: dds.height,
            rgba,
            load_id,
        });
    }

    let dat_path = resolve_path_ci(game_root, "Textures/splash.dat")?;
    let (effective_id, bytes) = read_single_splash_entry_bytes(&dat_path, load_id).ok()??;
    let dds = DdsImage::parse(&bytes).ok()?;
    let rgba = dds.decode_rgba8(0).ok()?;
    Some(DecodedSplashImage {
        width: dds.width,
        height: dds.height,
        rgba,
        load_id: effective_id,
    })
}

/// Loads the retail `C3DTrackLoaderDecorator` (`RBR!0x005b35c0`) Rally Season country splash
/// (`LOAD_02.dds` when switching countries, else `LOAD_03..=08.dds`).
#[must_use]
pub fn load_retail_rally_splash_rgba(
    game_root: &Path,
    country_idx: usize,
    switched_country: bool,
) -> Option<DecodedSplashImage> {
    let load_id = retail_rally_country_splash_id(country_idx, switched_country);
    load_retail_splash_by_id(game_root, load_id)
}

/// Loads the retail loading splash RGBA8 image for `track_id` (or `rally_country_idx` fallback)
/// from loose `Textures/Splash/LOAD_%02d.dds` first, then `Textures/splash.dat` (`LOAD_%02d.dds`
/// -> `LOAD_10.dds` default).
#[must_use]
pub fn load_retail_loading_splash_rgba(
    game_root: &Path,
    track_id: Option<u32>,
    rally_country_idx: Option<usize>,
) -> Option<DecodedSplashImage> {
    let load_id = if let Some(tid) = track_id {
        retail_loading_splash_id(tid)
    } else if let Some(cidx) = rally_country_idx {
        retail_rally_country_splash_id(cidx, false)
    } else {
        10
    };
    load_retail_splash_by_id(game_root, load_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retail_splash_and_base_track_tables_match_binary() {
        assert_eq!(retail_loading_splash_id(4), 54);
        assert_eq!(retail_loading_splash_id(10), 11);
        assert_eq!(retail_loading_splash_id(14), 11);
        assert_eq!(retail_loading_splash_id(41), 23);
        assert_eq!(retail_loading_splash_id(46), 23);
        assert_eq!(retail_loading_splash_id(45), 24);
        assert_eq!(retail_loading_splash_id(69), 60);
        assert_eq!(retail_loading_splash_id(71), 35);
        assert_eq!(retail_loading_splash_id(72), 36);
        assert_eq!(retail_loading_splash_id(999), 10);

        assert_eq!(retail_rally_country_splash_id(0, true), 2);
        assert_eq!(retail_rally_country_splash_id(0, false), 3);
        assert_eq!(retail_rally_country_splash_id(5, false), 8);

        assert_eq!(retail_base_track_id(41), (41, false));
        assert_eq!(retail_base_track_id(45), (42, true));
        assert_eq!(retail_base_track_id(46), (41, true));
        assert_eq!(retail_base_track_id(65), (62, true));
        assert_eq!(retail_base_track_id(66), (63, true));

        assert_eq!(track_id_from_stage_spec("Maps/track-41_O"), Some(41));
        assert_eq!(track_id_from_stage_spec("Maps\\track-14_M"), Some(14));
        assert_eq!(track_id_from_stage_spec("Bareyo"), None);
    }

    #[test]
    fn shipped_splash_dat_decodes_all_70_dds_textures() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Textures/splash.dat").is_file() {
            return;
        }
        let splash = SplashArchive::open_from_game_root(&root).expect("open splash.dat");
        assert_eq!(splash.file_count(), 70);
        for load_id in 1..=60 {
            let bytes = splash
                .load_dds_bytes(load_id)
                .unwrap_or_else(|| panic!("missing LOAD_{load_id:02}.dds"));
            let dds = DdsImage::parse(bytes).expect("parse LOAD DDS");
            assert_eq!((dds.width, dds.height), (1024, 1024));
        }
        assert!(splash.load_dds_bytes(99).is_some());
        for car in 0..=8 {
            let bytes = splash
                .car_dds_bytes(car)
                .unwrap_or_else(|| panic!("missing car_{car}_1024.dds"));
            let dds = DdsImage::parse(bytes).expect("parse car DDS");
            assert_eq!((dds.width, dds.height), (1024, 1024));
        }
        let img = splash
            .decode_load_rgba(retail_loading_splash_id(41))
            .expect("decode Harwood splash")
            .expect("present");
        assert_eq!((img.width, img.height), (1024, 1024));
        assert_eq!(img.rgba.len(), 1024 * 1024 * 4);
    }
}
