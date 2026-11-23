//! `.sga` LocoMotion animation clip parser and sampler.
//!
//! Independently derived from `LocoMotion.dll`:
//! - `0x10018130` (`LoadSceneFromBuf`)
//! - `0x10014660` (`CLM_AnimationControllerPRSSampled`, chunk `(7, 0x21)`)
//! - `0x10014380` (48-byte 3×4 column-major matrix reader)
//! - `0x10017420` (XYZ float track, chunk `(8, 0x1f)`), `0x10017970` (scale track, chunk `(10, 0)`),
//!   `0x100171c0` / `0x100160f0` (Bezier `0x26` / TCB `0x2a` / Linear `0x2d` float keys)
//!
//! Verified across all 137 shipped `.sga` files under `SGA/`.

use crate::reader::Reader;
use crate::sgc::SGC_MAGIC;
use crate::{FormatError, Result};

/// One scalar keyframe inside an `.sga` float controller (`LocoMotion.dll!0x100160f0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgaFloatKey {
    pub time: f32,
    pub value: f32,
}

/// Scalar keyframe track (`LocoMotion.dll!0x100171c0` -> `0x100160f0`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SgaFloatTrack {
    pub pre_ort: u32,
    pub post_ort: u32,
    pub key_kind: u32,
    pub keys: Vec<SgaFloatKey>,
}

impl SgaFloatTrack {
    /// Evaluates the scalar track at `time` via piecewise linear interpolation.
    #[must_use]
    pub fn sample(&self, time: f32) -> f32 {
        let Some(first) = self.keys.first() else {
            return 0.0;
        };
        if self.keys.len() == 1 || time <= first.time {
            return first.value;
        }
        let last = &self.keys[self.keys.len() - 1];
        if time >= last.time {
            return last.value;
        }
        let idx = self
            .keys
            .partition_point(|k| k.time <= time)
            .saturating_sub(1);
        let a = &self.keys[idx];
        let b = &self.keys[(idx + 1).min(self.keys.len() - 1)];
        let span = b.time - a.time;
        if span <= 1e-6 {
            return a.value;
        }
        let alpha = ((time - a.time) / span).clamp(0.0, 1.0);
        a.value + (b.value - a.value) * alpha
    }
}

/// One 3D vector keyframe inside a scale track (`LocoMotion.dll!0x10016c90`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgaVec3Key {
    pub time: f32,
    pub value: [f32; 3],
}

/// 3D scale keyframe track (`LocoMotion.dll!0x10017970`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SgaScaleTrack {
    pub pre_ort: u32,
    pub post_ort: u32,
    pub key_kind: u32,
    pub keys: Vec<SgaVec3Key>,
}

/// Decoded controller payload inside a `(6, 21)` animation track chunk.
#[derive(Debug, Clone, PartialEq)]
pub enum SgaTrackData {
    /// `(7, 0x21)`: `CLM_AnimationControllerPRSSampled` — timestamps + column-major 4×4 local
    /// bone matrices (`LocoMotion.dll!0x10014660`). Accounts for 3,919 / 4,069 tracks across
    /// all 137 shipped `.sga` files.
    PrsSampled {
        times: Vec<f32>,
        /// Column-major 4×4 matrices (`cols[col][row]`) matching `SgcMesh::node_matrix_col_major`.
        matrices: Vec<[[f32; 4]; 4]>,
    },
    /// `(8, 0x1f)`: separated X/Y/Z float controllers (`LocoMotion.dll!0x10017420`).
    XyzFloat {
        x: SgaFloatTrack,
        y: SgaFloatTrack,
        z: SgaFloatTrack,
    },
    /// `(10, 0)`: 3D scale controller (`LocoMotion.dll!0x10017970`).
    Scale(SgaScaleTrack),
    /// `(11, 0x18)`: single scalar float controller (`LocoMotion.dll!0x100171c0`).
    Float(SgaFloatTrack),
    /// Ignored metadata / auxiliary inner chunk (e.g. `(22, 0)`).
    Auxiliary { chunk_type: u32, chunk_id: u32 },
}

/// One named animation track from chunk `(6, 21)`.
#[derive(Debug, Clone, PartialEq)]
pub struct SgaTrack {
    /// Full raw track name (e.g. `"CLR_Bone spine 1::PRS"`).
    pub name: String,
    /// Lowercased bone/node name with any `::PRS` / `::...` controller suffix stripped.
    pub bone_name_lower: String,
    pub data: SgaTrackData,
}

impl SgaTrack {
    /// Samples this track as a column-major 4×4 local transform matrix at `time`.
    ///
    /// Returns `None` for non-PRS scalar/auxiliary tracks.
    #[must_use]
    pub fn sample_matrix(&self, time: f32) -> Option<[[f32; 4]; 4]> {
        let SgaTrackData::PrsSampled { times, matrices } = &self.data else {
            return None;
        };
        if times.is_empty() || matrices.is_empty() {
            return None;
        }
        let n = times.len().min(matrices.len());
        if n == 1 || time <= times[0] {
            return Some(matrices[0]);
        }
        if time >= times[n - 1] {
            return Some(matrices[n - 1]);
        }
        let idx = times[..n].partition_point(|&t| t <= time).saturating_sub(1);
        let next = (idx + 1).min(n - 1);
        let span = times[next] - times[idx];
        if span <= 1e-6 {
            return Some(matrices[idx]);
        }
        let alpha = ((time - times[idx]) / span).clamp(0.0, 1.0);
        Some(lerp_mat4(&matrices[idx], &matrices[next], alpha))
    }
}

/// Complete parsed `.sga` animation clip (`LocoMotion.dll!0x10018130`).
///
/// Provenance: locomotion_dll:0x10018130, locomotion_dll:0x10014660
#[derive(Debug, Clone, PartialEq)]
pub struct SgaAnimation {
    pub start_time: f32,
    pub end_time: f32,
    pub tracks: Vec<SgaTrack>,
}

impl SgaAnimation {
    /// Parses a complete `.sga` animation file from bytes.
    ///
    /// Provenance: locomotion_dll:0x10018130, locomotion_dll:0x10014660, locomotion_dll:0x10014380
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
        let mut tracks = Vec::new();

        while !r.is_eof() {
            let hdr_size = r.read_u32()? as usize;
            if hdr_size < 8 || hdr_size > r.remaining() {
                return Err(FormatError::InvalidData {
                    context: "sga",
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

            match (chunk_type, chunk_id) {
                (20, 0) => {
                    let mut pr = Reader::new(payload);
                    if pr.remaining() >= 8 {
                        start_time = pr.read_f32()?;
                        end_time = pr.read_f32()?;
                    }
                }
                (6, 21) => {
                    tracks.push(parse_track_chunk(payload)?);
                }
                _ => {}
            }
        }

        Ok(Self {
            start_time,
            end_time,
            tracks,
        })
    }

    /// Returns clip duration in seconds (`(end_time - start_time).max(0.0)`).
    #[must_use]
    pub fn duration(&self) -> f32 {
        (self.end_time - self.start_time).max(0.0)
    }

    /// Maps an arbitrary playback clock `time` into `[start_time, end_time]`, looping if requested.
    #[must_use]
    pub fn wrap_time(&self, time: f32, looping: bool) -> f32 {
        let dur = self.duration();
        if dur <= 1e-6 {
            return self.start_time;
        }
        let rel = time - self.start_time;
        if looping {
            self.start_time + rel.rem_euclid(dur)
        } else {
            self.start_time + rel.clamp(0.0, dur)
        }
    }

    /// Looks up and samples a bone's local 4×4 matrix by case-insensitive bone name (ignoring
    /// any `::PRS` suffix in the `.sga` track name).
    #[must_use]
    pub fn sample_bone_matrix(
        &self,
        bone_name: &str,
        time: f32,
        looping: bool,
    ) -> Option<[[f32; 4]; 4]> {
        let target = bone_name.to_ascii_lowercase();
        let t = self.wrap_time(time, looping);
        let track = self.tracks.iter().find(|tr| {
            tr.bone_name_lower == target && matches!(tr.data, SgaTrackData::PrsSampled { .. })
        })?;
        track.sample_matrix(t)
    }

    /// Returns the number of `PrsSampled` matrix tracks in this clip.
    #[must_use]
    pub fn prs_track_count(&self) -> usize {
        self.tracks
            .iter()
            .filter(|tr| matches!(tr.data, SgaTrackData::PrsSampled { .. }))
            .count()
    }
}

fn parse_track_chunk(payload: &[u8]) -> Result<SgaTrack> {
    let mut r = Reader::new(payload);
    let name = r.read_cstr()?;
    let bone_name_lower = name
        .split("::")
        .next()
        .unwrap_or(name.as_str())
        .to_ascii_lowercase();

    if r.remaining() < 12 {
        return Ok(SgaTrack {
            name,
            bone_name_lower,
            data: SgaTrackData::Auxiliary {
                chunk_type: 0,
                chunk_id: 0,
            },
        });
    }

    let inner_hdr_size = r.read_u32()? as usize;
    if inner_hdr_size < 8 || inner_hdr_size > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "sga.track",
            detail: format!("invalid inner header size {inner_hdr_size} in track '{name}'"),
        });
    }
    let inner_hdr = r.read_bytes(inner_hdr_size)?;
    let mut ihr = Reader::new(inner_hdr);
    let inner_type = ihr.read_u32()?;
    let inner_id = ihr.read_u32()?;
    let inner_payload_size = r.read_u32()? as usize;
    let inner_payload = r.read_bytes(inner_payload_size)?;

    let data = match (inner_type, inner_id) {
        (7, 33) => parse_prs_sampled(inner_payload, &name)?,
        (8, 31) => parse_xyz_float_track(inner_payload)?,
        (10, 0) => parse_scale_track(inner_payload)?,
        (11, 24) => SgaTrackData::Float(parse_float_track(inner_payload)?),
        _ => SgaTrackData::Auxiliary {
            chunk_type: inner_type,
            chunk_id: inner_id,
        },
    };

    Ok(SgaTrack {
        name,
        bone_name_lower,
        data,
    })
}

/// Parses `CLM_AnimationControllerPRSSampled` (`LocoMotion.dll!0x10014660` + `0x10014380`),
/// supporting both the shipped split layout (`times[count]` + `matrices[count]`) and the legacy
/// interleaved `{time: f32, matrix: 48B}` layout present in 3 Red Bull ceremony `.sga` clips.
fn parse_prs_sampled(payload: &[u8], track_name: &str) -> Result<SgaTrackData> {
    let mut r = Reader::new(payload);
    let declared_count = r.read_u32()? as usize;
    let rem = r.remaining();
    if !rem.is_multiple_of(52) {
        return Err(FormatError::InvalidData {
            context: "sga.prs_sampled",
            detail: format!("payload tail {rem} not a multiple of 52 bytes in '{track_name}'"),
        });
    }
    let actual_count = rem / 52;

    if actual_count == declared_count {
        // Standard `LocoMotion.dll!0x10014660` split layout: `times[count]`, then `matrices[count]`.
        let mut times = Vec::with_capacity(actual_count);
        for _ in 0..actual_count {
            times.push(r.read_f32()?);
        }
        let mut matrices = Vec::with_capacity(actual_count);
        for _ in 0..actual_count {
            matrices.push(read_locomotion_mat4(&mut r)?);
        }
        Ok(SgaTrackData::PrsSampled { times, matrices })
    } else {
        // Legacy interleaved `{f32 time, 48B 3×4 matrix}[actual_count]` layout found in 3 shipped
        // Red Bull ceremony clips (`anim2_REDBULL_BurnsCAN_01`, `playerCAN_a_01`, `playerCAN_b_01`).
        let mut times = Vec::with_capacity(actual_count);
        let mut matrices = Vec::with_capacity(actual_count);
        for _ in 0..actual_count {
            times.push(r.read_f32()?);
            matrices.push(read_locomotion_mat4(&mut r)?);
        }
        Ok(SgaTrackData::PrsSampled { times, matrices })
    }
}

/// Reads a 48-byte 3×4 matrix matching `LocoMotion.dll!0x10014380` / `HedgeHog3D.dll!0x1000c6c0`
/// and returns it as a column-major 4×4 matrix (`cols[col][row]`).
pub(crate) fn read_locomotion_mat4(r: &mut Reader<'_>) -> Result<[[f32; 4]; 4]> {
    let mut rows = [[0.0f32; 4]; 3];
    for row in &mut rows {
        for cell in row.iter_mut() {
            *cell = r.read_f32()?;
        }
    }
    Ok([
        [rows[0][0], rows[1][0], rows[2][0], 0.0],
        [rows[0][1], rows[1][1], rows[2][1], 0.0],
        [rows[0][2], rows[1][2], rows[2][2], 0.0],
        [rows[0][3], rows[1][3], rows[2][3], 1.0],
    ])
}

fn parse_xyz_float_track(payload: &[u8]) -> Result<SgaTrackData> {
    let mut r = Reader::new(payload);
    let mut tracks = [
        SgaFloatTrack::default(),
        SgaFloatTrack::default(),
        SgaFloatTrack::default(),
    ];
    let mut idx = 0usize;
    while !r.is_eof() && idx < 3 {
        let hdr_size = r.read_u32()? as usize;
        if hdr_size < 8 || hdr_size > r.remaining() {
            break;
        }
        let _hdr = r.read_bytes(hdr_size)?;
        let plen = r.read_u32()? as usize;
        let pl = r.read_bytes(plen)?;
        // Sub-track starts with cstr name (`::x`, `::y`, `::z`) followed by inner float chunk.
        let mut sr = Reader::new(pl);
        let _sub_name = sr.read_cstr()?;
        if sr.remaining() >= 12 {
            let ihs = sr.read_u32()? as usize;
            if ihs >= 8 && ihs <= sr.remaining() {
                let _ih = sr.read_bytes(ihs)?;
                let iplen = sr.read_u32()? as usize;
                let ipl = sr.read_bytes(iplen)?;
                tracks[idx] = parse_float_track(ipl)?;
            }
        }
        idx += 1;
    }
    let [x, y, z] = tracks;
    Ok(SgaTrackData::XyzFloat { x, y, z })
}

/// Parses scalar Bezier (`0x26`), TCB (`0x2a`), or Linear (`0x2d`) float keys
/// (`LocoMotion.dll!0x100171c0` -> `0x100160f0`).
fn parse_float_track(payload: &[u8]) -> Result<SgaFloatTrack> {
    let mut r = Reader::new(payload);
    if r.remaining() < 12 {
        return Ok(SgaFloatTrack::default());
    }
    let pre_ort = r.read_u32()?;
    let post_ort = r.read_u32()?;
    let key_count = r.read_u32()? as usize;
    let mut keys = Vec::with_capacity(key_count.min(4096));
    let mut key_kind = 0u32;

    for _ in 0..key_count {
        if r.remaining() < 12 {
            break;
        }
        let khs = r.read_u32()? as usize;
        if khs < 8 || khs > r.remaining() {
            break;
        }
        let kh = r.read_bytes(khs)?;
        let mut khr = Reader::new(kh);
        let _kt = khr.read_u32()?;
        let kid = khr.read_u32()?;
        key_kind = kid;
        let kplen = r.read_u32()? as usize;
        let kpl = r.read_bytes(kplen)?;
        let mut kr = Reader::new(kpl);
        if kr.remaining() >= 8 {
            let time = kr.read_f32()?;
            let value = kr.read_f32()?;
            keys.push(SgaFloatKey { time, value });
        }
    }

    Ok(SgaFloatTrack {
        pre_ort,
        post_ort,
        key_kind,
        keys,
    })
}

fn parse_scale_track(payload: &[u8]) -> Result<SgaTrackData> {
    let mut r = Reader::new(payload);
    if r.remaining() < 12 {
        return Ok(SgaTrackData::Scale(SgaScaleTrack::default()));
    }
    let pre_ort = r.read_u32()?;
    let post_ort = r.read_u32()?;
    let key_count = r.read_u32()? as usize;
    let mut keys = Vec::with_capacity(key_count.min(4096));
    let mut key_kind = 0u32;

    for _ in 0..key_count {
        if r.remaining() < 12 {
            break;
        }
        let khs = r.read_u32()? as usize;
        if khs < 8 || khs > r.remaining() {
            break;
        }
        let kh = r.read_bytes(khs)?;
        let mut khr = Reader::new(kh);
        let _kt = khr.read_u32()?;
        key_kind = khr.read_u32()?;
        let kplen = r.read_u32()? as usize;
        let kpl = r.read_bytes(kplen)?;
        let mut kr = Reader::new(kpl);
        if kr.remaining() >= 16 {
            let time = kr.read_f32()?;
            let value = kr.read_vec3()?;
            keys.push(SgaVec3Key { time, value });
        }
    }

    Ok(SgaTrackData::Scale(SgaScaleTrack {
        pre_ort,
        post_ort,
        key_kind,
        keys,
    }))
}

fn lerp_mat4(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4], t: f32) -> [[f32; 4]; 4] {
    let mut out = [[0.0f32; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] = a[c][r] + (b[c][r] - a[c][r]) * t;
        }
    }
    out[0][3] = 0.0;
    out[1][3] = 0.0;
    out[2][3] = 0.0;
    out[3][3] = 1.0;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_synthetic_sga() -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(SGC_MAGIC);

        // Chunk (20, 0): time range [0.0, 2.0]
        out.extend_from_slice(&12u32.to_le_bytes());
        out.extend_from_slice(&20u32.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes());
        out.extend_from_slice(&8u32.to_le_bytes());
        out.extend_from_slice(&0.0f32.to_le_bytes());
        out.extend_from_slice(&2.0f32.to_le_bytes());

        // Inner chunk (7, 33): 2 matrices at t=0.0 and t=2.0 translating X from 0 -> 10
        let mut inner = Vec::new();
        inner.extend_from_slice(&2u32.to_le_bytes());
        inner.extend_from_slice(&0.0f32.to_le_bytes());
        inner.extend_from_slice(&2.0f32.to_le_bytes());
        for tx in [0.0f32, 10.0f32] {
            let rows = [
                1.0f32, 0.0, 0.0, tx, // row 0
                0.0, 1.0, 0.0, 0.0, // row 1
                0.0, 0.0, 1.0, 0.0, // row 2
            ];
            for f in rows {
                inner.extend_from_slice(&f.to_le_bytes());
            }
        }

        let mut track_pl = Vec::new();
        track_pl.extend_from_slice(b"pelvis::PRS\0");
        track_pl.extend_from_slice(&12u32.to_le_bytes());
        track_pl.extend_from_slice(&7u32.to_le_bytes());
        track_pl.extend_from_slice(&33u32.to_le_bytes());
        track_pl.extend_from_slice(&1u32.to_le_bytes());
        track_pl.extend_from_slice(&(inner.len() as u32).to_le_bytes());
        track_pl.extend_from_slice(&inner);

        out.extend_from_slice(&12u32.to_le_bytes());
        out.extend_from_slice(&6u32.to_le_bytes());
        out.extend_from_slice(&21u32.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes());
        out.extend_from_slice(&(track_pl.len() as u32).to_le_bytes());
        out.extend_from_slice(&track_pl);
        out
    }

    #[test]
    fn parses_and_interpolates_synthetic_sga_prs_track() {
        let bytes = build_synthetic_sga();
        let anim = SgaAnimation::parse(&bytes).expect("synthetic sga parses");
        assert!((anim.duration() - 2.0).abs() < 1e-6);
        assert_eq!(anim.prs_track_count(), 1);
        let m = anim
            .sample_bone_matrix("Pelvis", 1.0, true)
            .expect("case-insensitive bone match");
        assert!(
            (m[3][0] - 5.0).abs() < 1e-5,
            "expected midpoint translation 5.0, got {}",
            m[3][0]
        );
        // Looping wrap at t=2.5 -> t=0.5 -> X=2.5
        let m_loop = anim
            .sample_bone_matrix("pelvis", 2.5, true)
            .expect("looped sample");
        assert!((m_loop[3][0] - 2.5).abs() < 1e-5);
    }

    #[test]
    fn parses_all_shipped_sga_files_when_present() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGA");
        if !dir.exists() {
            return;
        }
        let mut count = 0usize;
        let mut prs_tracks = 0usize;
        for entry in std::fs::read_dir(&dir).expect("read SGA dir") {
            let path = entry.expect("dir entry").path();
            if path.extension().and_then(|s| s.to_str()) != Some("sga") {
                continue;
            }
            let data = std::fs::read(&path).expect("read .sga");
            let anim = SgaAnimation::parse(&data)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", path.display()));
            prs_tracks += anim.prs_track_count();
            count += 1;
        }
        assert!(count >= 130, "expected >=130 shipped .sga files, got {count}");
        assert!(
            prs_tracks >= 3900,
            "expected >=3900 PRS tracks across shipped .sga files, got {prs_tracks}"
        );
    }
}
