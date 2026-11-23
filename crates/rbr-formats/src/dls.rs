//! `.dls` (`"MINAATAD"`, version `18.0`) animation/driveline/pacenote/trigger parser.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `FUN_00479020`: main `.dls` loader (checks `"MINAATAD"` = `0x414e494d, 0x44415441`, major `18`, minor `0`, 10 section offsets)
//! - `FUN_005e96f0`: particle emitter table (section 4, `12`-byte entries)

use crate::reader::Reader;
use crate::{FormatError, Result};

const DLS_MAGIC: &[u8; 8] = b"MINAATAD";

/// One entry in an animation set's pacenote/event channel (`local_140[9]`, 12 bytes on disk).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsPacenoteEntry {
    pub note_type: u32,
    pub distance: f32,
    pub flags: u32,
}

/// One sorted pacenote or stage timing trigger (`local_140[13]`, 12 bytes on disk).
///
/// Verified against real vanilla (`track-10_O.dls`) and RSF (`127-Loch Ard/track-127_N.dls`) stages:
/// - `field0`: note / marker type ID (`21` = Start, `23` = Split, `22` = Finish, `24` = Stop Control,
///   `0..=11` / `25..=26` / `102` / `112` = corners, `13` = distance call, `14..=20` / `27..=32` = hazards/line)
/// - `field1`: modifier bitflags (`0x0004` Long, `0x0010` Tightens, `0x0400` Don't Cut, `0x2000` Caution)
/// - `field2`: raw IEEE-754 `f32` bits of the driveline distance in meters (`distance_m()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DlsTriggerEntry {
    pub field0: u32,
    pub field1: u32,
    pub field2: u32,
}

impl DlsTriggerEntry {
    #[inline]
    #[must_use]
    pub const fn note_id(&self) -> u32 {
        // RSF PaceNote plugin `EXTENDED_ID` flag (`0x4000`) stores the 12-bit extended ID in
        // bits 19..=30; otherwise the standard 1.02 note ID lives in `field0 & 0xffff`.
        if (self.field1 & 0x4000) != 0 {
            (self.field1 >> 19) & 0x0fff
        } else {
            self.field0 & 0xffff
        }
    }

    #[inline]
    #[must_use]
    pub const fn flags(&self) -> u32 {
        self.field1
    }

    #[inline]
    #[must_use]
    pub fn distance_m(&self) -> f32 {
        f32::from_bits(self.field2)
    }
}

/// Decoded stage timing markers (`Start`, `Split 1`, `Split 2`, `Finish`, `Stop Control`)
/// extracted from the `"Driveline"` animation set's `triggers` table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsStageMarkers {
    pub start_m: f32,
    pub split1_m: Option<f32>,
    pub split2_m: Option<f32>,
    pub finish_m: f32,
    pub stop_control_m: Option<f32>,
}

/// One decoded co-driver pacenote sorted by driveline distance (`distance_m`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsCalloutNote {
    pub note_id: u32,
    pub flags: u32,
    pub distance_m: f32,
}

/// One named sound/event trigger inside an animation set (`local_140[14]`, 20 bytes on disk).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DlsNamedEvent {
    pub name: String,
    pub field1: u32,
    pub field2: u32,
    pub field3: u32,
    pub flags: u32,
}

/// One animation set from `.dls` section 0 (e.g. `"Driveline"` / `"DriveLine"`).
#[derive(Debug, Clone)]
pub struct DlsAnimationSet {
    pub name: String,
    pub anim_id_count: u32,
    pub pacenotes: Vec<DlsPacenoteEntry>,
    pub triggers: Vec<DlsTriggerEntry>,
    pub named_events: Vec<DlsNamedEvent>,
    pub spline_data_offset: u32,
}

/// One respawn sphere (`x, y, z, radius`) from section 6 (`local_38`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DlsSphere {
    pub center: [f32; 3],
    pub radius: f32,
}

/// One particle emitter entry from section 4 (`local_40`, `FUN_005e96f0`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DlsParticleEmitter {
    pub name: String,
    pub dummy_id: u32,
    pub flags: u32,
}

/// Complete parsed `.dls` (`MINAATAD`) file.
#[derive(Debug, Clone)]
pub struct DlsFile {
    pub major_version: u32,
    pub minor_version: u32,
    pub section_offsets: [i32; 10],
    pub strings: Vec<String>,
    pub animation_sets: Vec<DlsAnimationSet>,
    pub particle_emitters: Vec<DlsParticleEmitter>,
    pub respawn_spheres: Vec<DlsSphere>,
    pub helicopter_sphere: Option<DlsSphere>,
}

impl DlsFile {
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<8>()?;
        if &magic != DLS_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "MINAATAD",
                actual: format!("{magic:02x?}"),
            });
        }
        let major_version = r.read_u32()?;
        let minor_version = r.read_u32()?;
        if major_version != 18 {
            return Err(FormatError::UnsupportedVersion {
                format: "dls",
                version: major_version,
            });
        }

        let mut section_offsets = [0i32; 10];
        for slot in &mut section_offsets {
            *slot = r.read_i32()?;
        }

        // Section 7 (`local_34`): null-terminated string pool (`u32 byte_len` + bytes).
        let str_pool_off = checked_section_offset(data.len(), section_offsets[7], "dls.strings")?;
        let mut sr = Reader::new(data);
        sr.seek(str_pool_off)?;
        let str_pool_len = sr.read_u32()? as usize;
        let str_pool_bytes = sr.read_bytes(str_pool_len)?;
        let strings = str_pool_bytes
            .split(|&b| b == 0)
            .filter(|s| !s.is_empty())
            .map(crate::reader::decode_latin1)
            .collect::<Vec<_>>();

        let read_pool_str = |rel: u32| -> String {
            let off = rel as usize;
            if off >= str_pool_bytes.len() {
                return format!("<invalid_str@{off:#x}>");
            }
            let slice = &str_pool_bytes[off..];
            let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
            crate::reader::decode_latin1(&slice[..end])
        };

        // Section 0 (`local_50[0]`): animation / driveline sets.
        let mut animation_sets = Vec::new();
        if section_offsets[0] >= 0 {
            let sec0_off = checked_section_offset(data.len(), section_offsets[0], "dls.sets")?;
            let mut r0 = Reader::new(data);
            r0.seek(sec0_off)?;
            let set_count = r0.read_u32()? as usize;
            if set_count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.sets",
                    detail: format!("implausible animation set count: {set_count}"),
                });
            }
            let mut set_offs = Vec::with_capacity(set_count);
            for _ in 0..set_count {
                let off = r0.read_u32()? as usize;
                let _unk = r0.read_u32()?;
                set_offs.push(off);
            }

            for set_off in set_offs {
                let mut hr = Reader::new(data);
                hr.seek(set_off)?;
                let mut hdr = [0u32; 17];
                for word in &mut hdr {
                    *word = hr.read_u32()?;
                }
                let name = read_pool_str(hdr[0]);
                let anim_id_count = hdr[1];

                // `hdr[2]` count at `hdr[10]` (`local_140[9]`): pacenote/event entries (12 bytes each).
                let mut pacenotes = Vec::new();
                if hdr[2] > 0 {
                    let mut pr = Reader::new(data);
                    pr.seek(hdr[10] as usize)?;
                    for _ in 0..hdr[2] {
                        let note_type = pr.read_u32()?;
                        let distance = pr.read_f32()?;
                        let flags = pr.read_u32()?;
                        pacenotes.push(DlsPacenoteEntry {
                            note_type,
                            distance,
                            flags,
                        });
                    }
                }

                // `hdr[6]` count at `hdr[14]` (`local_140[13]`): sorted 12-byte trigger records.
                let mut triggers = Vec::new();
                if hdr[6] > 0 {
                    let mut tr = Reader::new(data);
                    tr.seek(hdr[14] as usize)?;
                    for _ in 0..hdr[6] {
                        triggers.push(DlsTriggerEntry {
                            field0: tr.read_u32()?,
                            field1: tr.read_u32()?,
                            field2: tr.read_u32()?,
                        });
                    }
                }

                // `hdr[7]` count at `hdr[15]` (`local_140[14]`): 20-byte named event records.
                let mut named_events = Vec::new();
                if hdr[7] > 0 {
                    let mut er = Reader::new(data);
                    er.seek(hdr[15] as usize)?;
                    for _ in 0..hdr[7] {
                        let name_off = er.read_u32()?;
                        let field1 = er.read_u32()?;
                        let field2 = er.read_u32()?;
                        let field3 = er.read_u32()?;
                        let flags = er.read_u32()?;
                        named_events.push(DlsNamedEvent {
                            name: read_pool_str(name_off),
                            field1,
                            field2,
                            field3,
                            flags,
                        });
                    }
                }

                animation_sets.push(DlsAnimationSet {
                    name,
                    anim_id_count,
                    pacenotes,
                    triggers,
                    named_events,
                    spline_data_offset: hdr[16],
                });
            }
        }

        // Section 4 (`local_40`): particle emitters (`FUN_005e96f0`).
        let mut particle_emitters = Vec::new();
        if section_offsets[4] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[4], "dls.emitters")?;
            let mut er = Reader::new(data);
            er.seek(off)?;
            let count = er.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.emitters",
                    detail: format!("implausible emitter count: {count}"),
                });
            }
            for _ in 0..count {
                let name_off = er.read_u32()?;
                let dummy_id = er.read_u32()?;
                let flags = er.read_u32()?;
                particle_emitters.push(DlsParticleEmitter {
                    name: read_pool_str(name_off),
                    dummy_id,
                    flags,
                });
            }
        }

        // Section 6 (`local_38`): respawn spheres (`[f32; 4]`).
        let mut respawn_spheres = Vec::new();
        if section_offsets[6] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[6], "dls.respawn")?;
            let mut rr = Reader::new(data);
            rr.seek(off)?;
            let count = rr.read_u32()? as usize;
            if count > 4096 {
                return Err(FormatError::InvalidData {
                    context: "dls.respawn",
                    detail: format!("implausible respawn sphere count: {count}"),
                });
            }
            for _ in 0..count {
                let center = rr.read_vec3()?;
                let radius = rr.read_f32()?;
                respawn_spheres.push(DlsSphere { center, radius });
            }
        }

        // Section 8 (`local_30`): optional helicopter/start sphere (`-1` if absent).
        let helicopter_sphere = if section_offsets[8] >= 0 {
            let off = checked_section_offset(data.len(), section_offsets[8], "dls.heli")?;
            let mut hr = Reader::new(data);
            hr.seek(off)?;
            let center = hr.read_vec3()?;
            let radius = hr.read_f32()?;
            Some(DlsSphere { center, radius })
        } else {
            None
        };

        Ok(Self {
            major_version,
            minor_version,
            section_offsets,
            strings,
            animation_sets,
            particle_emitters,
            respawn_spheres,
            helicopter_sphere,
        })
    }

    /// Finds the stage's driveline animation set (case-insensitive `"Driveline"` / `"DriveLine"`).
    #[must_use]
    pub fn driveline_set(&self) -> Option<&DlsAnimationSet> {
        self.animation_sets
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case("Driveline"))
    }

    /// Extracts sorted stage timing markers (`Start=21`, `Split=23`, `Finish=22`, `Stop=24`)
    /// from the `"Driveline"` animation set's trigger table.
    #[must_use]
    pub fn stage_markers(&self) -> Option<DlsStageMarkers> {
        let dl = self.driveline_set()?;
        let mut start_m = None;
        let mut finish_m = None;
        let mut stop_m = None;
        let mut splits = Vec::new();
        for t in &dl.triggers {
            let d = t.distance_m();
            if !d.is_finite() {
                continue;
            }
            match t.note_id() {
                21 => start_m = Some(d),
                22 => finish_m = Some(d),
                23 => splits.push(d),
                24 => stop_m = Some(d),
                _ => {}
            }
        }
        splits.sort_by(f32::total_cmp);
        let start = start_m.unwrap_or(0.0);
        let finish = finish_m?;
        Some(DlsStageMarkers {
            start_m: start,
            split1_m: splits.first().copied(),
            split2_m: splits.get(1).copied(),
            finish_m: finish,
            stop_control_m: stop_m,
        })
    }

    /// Extracts all co-driver callout notes (excluding stage timing IDs `21`, `23`, `24` and
    /// bare distance link placeholders `13`) sorted ascending by driveline distance in meters.
    #[must_use]
    pub fn callout_notes(&self) -> Vec<DlsCalloutNote> {
        let Some(dl) = self.driveline_set() else {
            return Vec::new();
        };
        let mut notes: Vec<DlsCalloutNote> = dl
            .triggers
            .iter()
            .filter_map(|t| {
                let d = t.distance_m();
                let id = t.note_id();
                if !d.is_finite() || matches!(id, 13 | 21 | 23 | 24) {
                    return None;
                }
                Some(DlsCalloutNote {
                    note_id: id,
                    flags: t.flags(),
                    distance_m: d,
                })
            })
            .collect();
        notes.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
        notes
    }
}

fn checked_section_offset(len: usize, raw: i32, context: &'static str) -> Result<usize> {
    if raw < 0 || (raw as usize) >= len {
        return Err(FormatError::InvalidData {
            context,
            detail: format!("section offset {raw} out of bounds (file len {len})"),
        });
    }
    Ok(raw as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_wrong_magic_or_version() {
        assert!(matches!(
            DlsFile::parse(b"BADMAGIC\x12\x00\x00\x00\x00\x00\x00\x00"),
            Err(FormatError::InvalidMagic { .. })
        ));
        assert!(matches!(
            DlsFile::parse(b"MINAATAD\x13\x00\x00\x00\x00\x00\x00\x00"),
            Err(FormatError::UnsupportedVersion { version: 19, .. })
        ));
    }
}
