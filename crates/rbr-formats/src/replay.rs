//! Compact native replay recording/playback binary format (`RBRRPL01`) and stage personal-best
//! record book (`records.ini`).

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use crate::ini::IniDoc;
use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

const REPLAY_MAGIC: &[u8; 8] = b"RBRRPL01";

/// Metadata header for a saved rally replay / ghost run.
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayHeader {
    pub stage_spec: String,
    pub car_path: String,
    pub physics_pack: String,
    pub stage_time_s: f32,
    pub penalties_s: f32,
    pub sample_hz: f32,
}

/// One sampled vehicle telemetry & pose frame stored inside a replay file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplayFrame {
    pub time_s: f32,
    /// Car `.sgc` origin in physics RH Z-up world space.
    pub car_origin_phys: [f32; 3],
    /// Rigid-body quaternion `[x, y, z, w]` in physics RH Z-up world space.
    pub orientation_xyzw: [f32; 4],
    pub speed_kmh: f32,
    pub engine_rpm: f32,
    pub gear_idx: u8,
    pub surface_id: u8,
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub handbrake: f32,
    pub wheel_steer: [f32; 4],
    pub wheel_spin: [f32; 4],
    pub wheel_jounce: [f32; 4],
}

/// Complete recorded rally run suitable for playback or ghost racing.
#[derive(Debug, Clone)]
pub struct ReplayRecording {
    pub header: ReplayHeader,
    pub frames: Vec<ReplayFrame>,
}

impl ReplayRecording {
    #[must_use]
    pub fn duration_s(&self) -> f32 {
        self.frames.last().map_or(0.0, |f| f.time_s)
    }

    /// Encodes the replay to a compact little-endian binary stream (`RBRRPL01`).
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(128 + self.frames.len() * 108);
        out.extend_from_slice(REPLAY_MAGIC);
        write_len_str(&mut out, &self.header.stage_spec);
        write_len_str(&mut out, &self.header.car_path);
        write_len_str(&mut out, &self.header.physics_pack);
        out.extend_from_slice(&self.header.stage_time_s.to_le_bytes());
        out.extend_from_slice(&self.header.penalties_s.to_le_bytes());
        out.extend_from_slice(&self.header.sample_hz.to_le_bytes());
        out.extend_from_slice(&(self.frames.len() as u32).to_le_bytes());

        for f in &self.frames {
            out.extend_from_slice(&f.time_s.to_le_bytes());
            for v in f.car_origin_phys {
                out.extend_from_slice(&v.to_le_bytes());
            }
            for v in f.orientation_xyzw {
                out.extend_from_slice(&v.to_le_bytes());
            }
            out.extend_from_slice(&f.speed_kmh.to_le_bytes());
            out.extend_from_slice(&f.engine_rpm.to_le_bytes());
            out.push(f.gear_idx);
            out.push(f.surface_id);
            out.extend_from_slice(&[0u8; 2]);
            out.extend_from_slice(&f.throttle.to_le_bytes());
            out.extend_from_slice(&f.brake.to_le_bytes());
            out.extend_from_slice(&f.steer.to_le_bytes());
            out.extend_from_slice(&f.handbrake.to_le_bytes());
            for v in f.wheel_steer {
                out.extend_from_slice(&v.to_le_bytes());
            }
            for v in f.wheel_spin {
                out.extend_from_slice(&v.to_le_bytes());
            }
            for v in f.wheel_jounce {
                out.extend_from_slice(&v.to_le_bytes());
            }
        }
        out
    }

    /// Parses a binary `RBRRPL01` replay buffer.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let magic = r.read_array::<8>()?;
        if &magic != REPLAY_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "RBRRPL01",
                actual: format!("{magic:02x?}"),
            });
        }
        let stage_spec = read_len_str(&mut r)?;
        let car_path = read_len_str(&mut r)?;
        let physics_pack = read_len_str(&mut r)?;
        let stage_time_s = r.read_f32()?;
        let penalties_s = r.read_f32()?;
        let sample_hz = r.read_f32()?;
        let count = r.read_u32()? as usize;
        if count > 1_000_000 {
            return Err(FormatError::InvalidData {
                context: "replay",
                detail: format!("implausible replay frame count {count}"),
            });
        }
        let mut frames = Vec::with_capacity(count);
        for _ in 0..count {
            let time_s = r.read_f32()?;
            let car_origin_phys = r.read_vec3()?;
            let orientation_xyzw = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
            let speed_kmh = r.read_f32()?;
            let engine_rpm = r.read_f32()?;
            let gear_idx = r.read_u8()?;
            let surface_id = r.read_u8()?;
            let _pad = r.read_u16()?;
            let throttle = r.read_f32()?;
            let brake = r.read_f32()?;
            let steer = r.read_f32()?;
            let handbrake = r.read_f32()?;
            let wheel_steer = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
            let wheel_spin = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
            let wheel_jounce = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
            frames.push(ReplayFrame {
                time_s,
                car_origin_phys,
                orientation_xyzw,
                speed_kmh,
                engine_rpm,
                gear_idx,
                surface_id,
                throttle,
                brake,
                steer,
                handbrake,
                wheel_steer,
                wheel_spin,
                wheel_jounce,
            });
        }

        Ok(Self {
            header: ReplayHeader {
                stage_spec,
                car_path,
                physics_pack,
                stage_time_s,
                penalties_s,
                sample_hz,
            },
            frames,
        })
    }

    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        fs::write(path, self.encode())?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self> {
        let bytes = fs::read(path)?;
        Self::parse(&bytes)
    }

    /// Loads any supported pose-based replay/ghost format from disk (`.rbrrpl`, `.gho`, or `.ghc`).
    pub fn load_any_from_file(path: &Path) -> Result<Self> {
        let bytes = fs::read(path)?;
        Self::parse_any(&bytes, path.to_string_lossy().as_ref())
    }

    /// Auto-detects `RBRRPL01` (`.rbrrpl`), `SOHGRACT` (`.gho`), or `GHST` (`.ghc`) replay bytes.
    pub fn parse_any(data: &[u8], source_label: &str) -> Result<Self> {
        if data.starts_with(REPLAY_MAGIC) {
            return Self::parse(data);
        }
        if data.len() >= 12
            && (data.starts_with(GHO_MAGIC)
                || u32::from_le_bytes([data[8], data[9], data[10], data[11]]) == GHC_MAGIC)
        {
            let gho = GhoGhostFile::parse(data)?;
            return Ok(gho.to_replay_recording(
                &format!("stage-{}", gho.stage_id),
                &format!("car-slot-{} ({source_label})", gho.car_slot),
            ));
        }
        Err(FormatError::InvalidMagic {
            expected: "RBRRPL01 | SOHGRACT (.gho) | GHST (.ghc)",
            actual: format!("{:02x?}", &data[..data.len().min(12)]),
        })
    }

    /// Samples an interpolated [`ReplayFrame`] at playback timestamp `t_s` (smooth pose & wheels).
    #[must_use]
    pub fn sample_at(&self, t_s: f32) -> Option<ReplayFrame> {
        if self.frames.is_empty() {
            return None;
        }
        if self.frames.len() == 1 || t_s <= self.frames[0].time_s {
            return Some(self.frames[0]);
        }
        let last = *self.frames.last()?;
        if t_s >= last.time_s {
            return Some(last);
        }
        let idx = self
            .frames
            .partition_point(|f| f.time_s < t_s)
            .saturating_sub(1);
        let a = self.frames[idx];
        let b = self.frames[(idx + 1).min(self.frames.len() - 1)];
        let span = (b.time_s - a.time_s).max(1e-5);
        let t = ((t_s - a.time_s) / span).clamp(0.0, 1.0);

        let lerp = |x: f32, y: f32| x + (y - x) * t;
        let lerp3 = |x: [f32; 3], y: [f32; 3]| [lerp(x[0], y[0]), lerp(x[1], y[1]), lerp(x[2], y[2])];
        let lerp4 = |x: [f32; 4], y: [f32; 4]| {
            [
                lerp(x[0], y[0]),
                lerp(x[1], y[1]),
                lerp(x[2], y[2]),
                lerp(x[3], y[3]),
            ]
        };

        // Shortest-arc normalized linear interpolation for quaternion orientation.
        let dot = a.orientation_xyzw[0] * b.orientation_xyzw[0]
            + a.orientation_xyzw[1] * b.orientation_xyzw[1]
            + a.orientation_xyzw[2] * b.orientation_xyzw[2]
            + a.orientation_xyzw[3] * b.orientation_xyzw[3];
        let bq = if dot < 0.0 {
            [
                -b.orientation_xyzw[0],
                -b.orientation_xyzw[1],
                -b.orientation_xyzw[2],
                -b.orientation_xyzw[3],
            ]
        } else {
            b.orientation_xyzw
        };
        let q = lerp4(a.orientation_xyzw, bq);
        let qlen = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
            .sqrt()
            .max(1e-6);

        Some(ReplayFrame {
            time_s: t_s,
            car_origin_phys: lerp3(a.car_origin_phys, b.car_origin_phys),
            orientation_xyzw: [q[0] / qlen, q[1] / qlen, q[2] / qlen, q[3] / qlen],
            speed_kmh: lerp(a.speed_kmh, b.speed_kmh),
            engine_rpm: lerp(a.engine_rpm, b.engine_rpm),
            gear_idx: if t < 0.5 { a.gear_idx } else { b.gear_idx },
            surface_id: if t < 0.5 { a.surface_id } else { b.surface_id },
            throttle: lerp(a.throttle, b.throttle),
            brake: lerp(a.brake, b.brake),
            steer: lerp(a.steer, b.steer),
            handbrake: lerp(a.handbrake, b.handbrake),
            wheel_steer: lerp4(a.wheel_steer, b.wheel_steer),
            wheel_spin: lerp4(a.wheel_spin, b.wheel_spin),
            wheel_jounce: lerp4(a.wheel_jounce, b.wheel_jounce),
        })
    }
}

/// One saved personal-best stage record.
#[derive(Debug, Clone, PartialEq)]
pub struct StageRecord {
    pub stage_spec: String,
    pub best_time_s: f32,
    pub split1_s: Option<f32>,
    pub split2_s: Option<f32>,
    pub car_name: String,
    pub replay_path: Option<String>,
}

/// Persistent personal-best stage time book stored as plain INI (`out/saves/records.ini`).
#[derive(Debug, Clone, Default)]
pub struct StageRecordBook {
    pub records: BTreeMap<String, StageRecord>,
}

impl StageRecordBook {
    #[must_use]
    pub fn load(path: &Path) -> Self {
        let Ok(bytes) = fs::read(path) else {
            return Self::default();
        };
        let doc = IniDoc::parse_bytes(&bytes);
        let mut records = BTreeMap::new();
        for sec in doc.sections() {
            let Some(best_time_s) = sec.get_f32("best_time_s") else {
                continue;
            };
            let rec = StageRecord {
                stage_spec: sec.name.clone(),
                best_time_s,
                split1_s: sec.get_f32("split1_s"),
                split2_s: sec.get_f32("split2_s"),
                car_name: sec.get_unquoted("car_name").unwrap_or("").to_string(),
                replay_path: sec
                    .get_unquoted("replay_path")
                    .filter(|s| !s.is_empty())
                    .map(str::to_string),
            };
            records.insert(sec.name.clone(), rec);
        }
        Self { records }
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let mut out = String::new();
        for rec in self.records.values() {
            out.push_str(&format!("[{}]\n", rec.stage_spec));
            out.push_str(&format!("best_time_s = {:.3}\n", rec.best_time_s));
            if let Some(s1) = rec.split1_s {
                out.push_str(&format!("split1_s = {s1:.3}\n"));
            }
            if let Some(s2) = rec.split2_s {
                out.push_str(&format!("split2_s = {s2:.3}\n"));
            }
            out.push_str(&format!("car_name = \"{}\"\n", rec.car_name));
            if let Some(rp) = &rec.replay_path {
                out.push_str(&format!("replay_path = \"{rp}\"\n"));
            }
            out.push('\n');
        }
        fs::write(path, out)?;
        Ok(())
    }

    /// Updates the personal best if `new_rec` beats any existing time; returns `true` if a new PB was set.
    pub fn submit(&mut self, new_rec: StageRecord) -> bool {
        let is_pb = self
            .records
            .get(&new_rec.stage_spec)
            .is_none_or(|old| new_rec.best_time_s < old.best_time_s);
        if is_pb {
            self.records.insert(new_rec.stage_spec.clone(), new_rec);
        }
        is_pb
    }

    #[must_use]
    pub fn get(&self, stage_spec: &str) -> Option<&StageRecord> {
        self.records.get(stage_spec)
    }
}

fn write_len_str(out: &mut Vec<u8>, s: &str) {
    let bytes = s.as_bytes();
    out.extend_from_slice(&(bytes.len() as u16).to_le_bytes());
    out.extend_from_slice(bytes);
}

fn read_len_str(r: &mut Reader<'_>) -> Result<String> {
    let len = r.read_u16()? as usize;
    Ok(decode_latin1(r.read_bytes(len)?))
}

const GHO_MAGIC: &[u8; 8] = b"SOHGRACT";
const GHC_MAGIC: u32 = 0x4748_5354; // "GHST" in u32 LE at offset 8
const DMGH_MAGIC: &[u8; 4] = b"HGMD"; // 0x444d4748 "DMGH"

/// Standard IEEE 802.3 CRC-32 helper (`RBR!0x00490c00` table-driven CRC-32).
#[must_use]
pub fn rbr_crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !crc
}

/// One decoded 3D pose keyframe/delta sample from an RBR `.gho` (`GHOSTCAR` v2) or `.ghc` (`GHST`) file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GhoPoseSample {
    pub time_s: f32,
    /// Car position in RBR Physics RH Z-up world space.
    pub pos_phys: [f32; 3],
    /// Normalized unit quaternion `[x, y, z, w]` in RBR Physics RH Z-up space.
    pub rot_xyzw: [f32; 4],
}

/// Parsed authentic RBR `.gho` (`GHOSTCAR` v2 in `ghosts.rbz`) or `.ghc` (`GHST` saved ghost) file.
///
/// Binary layout independently derived from `RichardBurnsRally_SSE.exe`:
/// - `FUN_0047cb90` / `0x00492dc0`: 32-byte `.gho` header (`SOHGRACT`, `stage_id`, `car_slot`,
///   `version=2`, `payload_len`)
/// - `FUN_00492eb0` / `0x004930d0`: 56-byte `.ghc` saved ghost header (`crc`, `len`, `0x47485354`,
///   `stage_id`, `car_slot`, ..., `payload_len`)
/// - `FUN_00493650` / `0x00492730` / `0x004928c0`: chunked pose stream (`type=2`: 20-byte absolute
///   keyframes; `type=1`: 10-byte delta-pos (`1/64 m`) + quantized quat (`1/127.5`) at `1/1024 s` ticks)
#[derive(Debug, Clone)]
pub struct GhoGhostFile {
    pub stage_id: u32,
    pub car_slot: u16,
    pub version: u16,
    pub is_ghc: bool,
    pub samples: Vec<GhoPoseSample>,
}

impl GhoGhostFile {
    /// Parses either a `.gho` (`SOHGRACT`) or `.ghc` (`GHST`) ghost stream.
    ///
    /// Provenance: rbr_sse_non4gb:0x0047cb90, rbr_sse_non4gb:0x00493650, rbr_sse_non4gb:0x004930d0
    pub fn parse(data: &[u8]) -> Result<Self> {
        let (stage_id, car_slot, version, is_ghc, payload) = if data.starts_with(GHO_MAGIC) {
            if data.len() < 32 {
                return Err(FormatError::UnexpectedEof {
                    offset: 0,
                    needed: 32,
                    available: data.len(),
                });
            }
            let mut r = Reader::new(data);
            r.skip(8)?;
            let stage_id = r.read_u32()?;
            let car_slot = r.read_u16()?;
            let version = r.read_u16()?;
            let payload_len = r.read_u32()? as usize;
            let end = 32usize.saturating_add(payload_len).min(data.len());
            (stage_id, car_slot, version, false, &data[32..end])
        } else if data.len() >= 56
            && u32::from_le_bytes([data[8], data[9], data[10], data[11]]) == GHC_MAGIC
        {
            let mut r = Reader::new(data);
            let _crc = r.read_u32()?;
            let _body_len = r.read_u32()?;
            let _magic = r.read_u32()?;
            let stage_id = r.read_u32()?;
            let car_slot = r.read_u32()? as u16;
            r.seek(52)?;
            let payload_len = r.read_u32()? as usize;
            let end = 56usize.saturating_add(payload_len).min(data.len());
            (stage_id, car_slot, 2, true, &data[56..end])
        } else {
            return Err(FormatError::InvalidMagic {
                expected: "SOHGRACT (.gho) or GHST (.ghc)",
                actual: format!("{:02x?}", &data[..data.len().min(12)]),
            });
        };

        let samples = decode_gho_payload(payload)?;
        Ok(Self {
            stage_id,
            car_slot,
            version,
            is_ghc,
            samples,
        })
    }

    /// Encodes this ghost recording as an authentic RBR `.gho` (`GHOSTCAR` v2) binary file
    /// matching `RBR!0x00492730` & `0x004928c0`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00492730, rbr_sse_non4gb:0x004928c0
    #[must_use]
    pub fn encode_gho(&self) -> Vec<u8> {
        let payload = encode_gho_payload(&self.samples);
        let mut out = Vec::with_capacity(32 + payload.len());
        out.extend_from_slice(GHO_MAGIC);
        out.extend_from_slice(&self.stage_id.to_le_bytes());
        out.extend_from_slice(&self.car_slot.to_le_bytes());
        out.extend_from_slice(&2u16.to_le_bytes());
        out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        out.extend_from_slice(&u32::MAX.to_le_bytes());
        out.extend_from_slice(&u32::MAX.to_le_bytes());
        out.extend_from_slice(&u32::MAX.to_le_bytes());
        out.extend_from_slice(&payload);
        out
    }

    #[must_use]
    pub fn duration_s(&self) -> f32 {
        self.samples.last().map_or(0.0, |s| s.time_s)
    }

    /// Converts this `.gho`/`.ghc` pose stream into a [`ReplayRecording`] ready for playback or
    /// live ghost rendering in `rbr-viewer`.
    #[must_use]
    pub fn to_replay_recording(&self, stage_spec: &str, car_path: &str) -> ReplayRecording {
        let mut frames = Vec::with_capacity(self.samples.len());
        let mut wheel_spin_accum = 0.0f32;
        for i in 0..self.samples.len() {
            let cur = self.samples[i];
            let speed_mps = if i > 0 {
                let prev = self.samples[i - 1];
                let dt = (cur.time_s - prev.time_s).max(1e-3);
                let dx = cur.pos_phys[0] - prev.pos_phys[0];
                let dy = cur.pos_phys[1] - prev.pos_phys[1];
                let dz = cur.pos_phys[2] - prev.pos_phys[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                wheel_spin_accum += dist / 0.31;
                (dist / dt).min(90.0)
            } else {
                0.0
            };
            frames.push(ReplayFrame {
                time_s: cur.time_s,
                car_origin_phys: cur.pos_phys,
                orientation_xyzw: cur.rot_xyzw,
                speed_kmh: speed_mps * 3.6,
                engine_rpm: (1_200.0 + speed_mps * 110.0).clamp(1_100.0, 7_500.0),
                gear_idx: if speed_mps < 2.0 {
                    2
                } else {
                    ((speed_mps / 10.0) as u8 + 2).min(7)
                },
                surface_id: 0,
                throttle: if speed_mps > 1.0 { 0.8 } else { 0.0 },
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [wheel_spin_accum; 4],
                wheel_jounce: [0.0; 4],
            });
        }
        let duration = self.duration_s();
        let sample_hz = if frames.len() >= 2 && duration > 0.01 {
            (frames.len() - 1) as f32 / duration
        } else {
            12.5
        };
        ReplayRecording {
            header: ReplayHeader {
                stage_spec: stage_spec.to_string(),
                car_path: car_path.to_string(),
                physics_pack: format!("slot-{}", self.car_slot),
                stage_time_s: duration,
                penalties_s: 0.0,
                sample_hz,
            },
            frames,
        }
    }

    /// Converts a recorded [`ReplayRecording`] into a compact `.gho` (`GHOSTCAR` v2) ghost file.
    #[must_use]
    pub fn from_replay_recording(rec: &ReplayRecording, stage_id: u32, car_slot: u16) -> Self {
        let samples = rec
            .frames
            .iter()
            .map(|f| GhoPoseSample {
                time_s: f.time_s,
                pos_phys: f.car_origin_phys,
                rot_xyzw: normalize_quat(f.orientation_xyzw),
            })
            .collect();
        Self {
            stage_id,
            car_slot,
            version: 2,
            is_ghc: false,
            samples,
        }
    }
}

fn normalize_quat(q: [f32; 4]) -> [f32; 4] {
    let len = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if len > 1e-6 {
        [q[0] / len, q[1] / len, q[2] / len, q[3] / len]
    } else {
        [0.0, 0.0, 0.0, 1.0]
    }
}

fn decode_gho_payload(payload: &[u8]) -> Result<Vec<GhoPoseSample>> {
    const TIME_SCALE: f32 = 1.0 / 1024.0;
    const DELTA_POS_SCALE: f32 = 1.0 / 64.0;
    const QUAT_SCALE: f32 = 1.0 / 127.5;

    let mut samples = Vec::new();
    let mut pos = [0.0f32; 3];
    let mut cursor = 0usize;

    while cursor + 4 <= payload.len() {
        let hdr = u32::from_le_bytes([
            payload[cursor],
            payload[cursor + 1],
            payload[cursor + 2],
            payload[cursor + 3],
        ]);
        cursor += 4;
        let rec_type = (hdr & 0xffff) as u16;
        let count = (hdr >> 16) as u16;
        if rec_type == 0 || count == 0 {
            break;
        }
        match rec_type {
            2 => {
                for _ in 0..count {
                    if cursor + 20 > payload.len() {
                        break;
                    }
                    let px = f32::from_le_bytes(payload[cursor..cursor + 4].try_into().unwrap());
                    let py =
                        f32::from_le_bytes(payload[cursor + 4..cursor + 8].try_into().unwrap());
                    let pz =
                        f32::from_le_bytes(payload[cursor + 8..cursor + 12].try_into().unwrap());
                    let w3 =
                        u32::from_le_bytes(payload[cursor + 12..cursor + 16].try_into().unwrap());
                    let w4 =
                        u32::from_le_bytes(payload[cursor + 16..cursor + 20].try_into().unwrap());
                    cursor += 20;

                    pos = [px, py, pz];
                    let time_s = (w3 & 0x00ff_ffff) as f32 * TIME_SCALE;
                    let qx = ((w3 >> 24) as u8 as i8) as f32 * QUAT_SCALE;
                    let qy = ((w4 & 0xff) as u8 as i8) as f32 * QUAT_SCALE;
                    let qz = (((w4 >> 8) & 0xff) as u8 as i8) as f32 * QUAT_SCALE;
                    let qw = (((w4 >> 16) & 0xff) as u8 as i8) as f32 * QUAT_SCALE;
                    samples.push(GhoPoseSample {
                        time_s,
                        pos_phys: pos,
                        rot_xyzw: normalize_quat([qx, qy, qz, qw]),
                    });
                }
            }
            1 => {
                for _ in 0..count {
                    if cursor + 10 > payload.len() {
                        break;
                    }
                    let t_ticks = u32::from(payload[cursor])
                        | (u32::from(payload[cursor + 1]) << 8)
                        | (u32::from(payload[cursor + 2]) << 16);
                    let dx = (payload[cursor + 3] as i8) as f32 * DELTA_POS_SCALE;
                    let dy = (payload[cursor + 4] as i8) as f32 * DELTA_POS_SCALE;
                    let dz = (payload[cursor + 5] as i8) as f32 * DELTA_POS_SCALE;
                    let qx = (payload[cursor + 6] as i8) as f32 * QUAT_SCALE;
                    let qy = (payload[cursor + 7] as i8) as f32 * QUAT_SCALE;
                    let qz = (payload[cursor + 8] as i8) as f32 * QUAT_SCALE;
                    let qw = (payload[cursor + 9] as i8) as f32 * QUAT_SCALE;
                    cursor += 10;

                    pos[0] += dx;
                    pos[1] += dy;
                    pos[2] += dz;
                    samples.push(GhoPoseSample {
                        time_s: t_ticks as f32 * TIME_SCALE,
                        pos_phys: pos,
                        rot_xyzw: normalize_quat([qx, qy, qz, qw]),
                    });
                }
            }
            _ => break,
        }
    }

    Ok(samples)
}

fn encode_gho_payload(samples: &[GhoPoseSample]) -> Vec<u8> {
    if samples.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(samples.len() * 12 + 32);
    let mut cur_pos = [0.0f32; 3];
    let mut cur_chunk_hdr_pos: Option<usize> = None;
    let mut cur_chunk_type: u16 = 0;
    let mut cur_chunk_count: u16 = 0;

    let quant_q = |v: f32| -> u8 { (v.clamp(-1.0, 1.0) * 127.5).round().clamp(-127.0, 127.0) as i8 as u8 };

    for (idx, s) in samples.iter().enumerate() {
        let q = normalize_quat(s.rot_xyzw);
        let t_ticks = ((s.time_s.max(0.0) * 1024.0).round() as u32) & 0x00ff_ffff;
        let dx_q = ((s.pos_phys[0] - cur_pos[0]) * 64.0).round();
        let dy_q = ((s.pos_phys[1] - cur_pos[1]) * 64.0).round();
        let dz_q = ((s.pos_phys[2] - cur_pos[2]) * 64.0).round();
        let needs_keyframe = idx == 0
            || dx_q.abs() > 126.0
            || dy_q.abs() > 126.0
            || dz_q.abs() > 126.0;

        let target_type = if needs_keyframe { 2u16 } else { 1u16 };
        if cur_chunk_type != target_type || cur_chunk_count == u16::MAX {
            cur_chunk_hdr_pos = Some(out.len());
            cur_chunk_type = target_type;
            cur_chunk_count = 0;
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        cur_chunk_count += 1;
        if let Some(hpos) = cur_chunk_hdr_pos {
            let hdr = u32::from(cur_chunk_type) | (u32::from(cur_chunk_count) << 16);
            out[hpos..hpos + 4].copy_from_slice(&hdr.to_le_bytes());
        }

        if needs_keyframe {
            out.extend_from_slice(&s.pos_phys[0].to_le_bytes());
            out.extend_from_slice(&s.pos_phys[1].to_le_bytes());
            out.extend_from_slice(&s.pos_phys[2].to_le_bytes());
            let w3 = t_ticks | (u32::from(quant_q(q[0])) << 24);
            let w4 = u32::from(quant_q(q[1]))
                | (u32::from(quant_q(q[2])) << 8)
                | (u32::from(quant_q(q[3])) << 16);
            out.extend_from_slice(&w3.to_le_bytes());
            out.extend_from_slice(&w4.to_le_bytes());
            cur_pos = s.pos_phys;
        } else {
            let dxi = dx_q as i8;
            let dyi = dy_q as i8;
            let dzi = dz_q as i8;
            out.push((t_ticks & 0xff) as u8);
            out.push(((t_ticks >> 8) & 0xff) as u8);
            out.push(((t_ticks >> 16) & 0xff) as u8);
            out.push(dxi as u8);
            out.push(dyi as u8);
            out.push(dzi as u8);
            out.push(quant_q(q[0]));
            out.push(quant_q(q[1]));
            out.push(quant_q(q[2]));
            out.push(quant_q(q[3]));
            cur_pos[0] += f32::from(dxi) / 64.0;
            cur_pos[1] += f32::from(dyi) / 64.0;
            cur_pos[2] += f32::from(dzi) / 64.0;
        }
    }

    out
}

/// One 12-byte RLE control input packet inside an RBR `.rpl` replay (`RBR!0x00499ff0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RplInputPacket {
    pub repeat_count: u16,
    pub state_crc8: u8,
    /// Packed 9-byte RBR control snapshot (`steering, throttle, brake, handbrake, clutch, gear/flags`).
    pub inputs: [u8; 9],
}

/// Parsed authentic RBR `CReplayManager` `.rpl` deterministic input replay (`RBR!0x0049a2b0` /
/// `0x00499b60` / `0x0049a970`).
#[derive(Debug, Clone)]
pub struct RplReplayFile {
    pub checksum: u32,
    pub declared_size: u32,
    pub version: u32,
    pub name: String,
    pub stage_id: u32,
    pub car_slot: u32,
    pub weather_mode: u32,
    pub surface_mode: u32,
    pub metadata_words: [u32; 6],
    pub total_frames: u32,
    pub packets: Vec<RplInputPacket>,
    pub has_damage_block: bool,
    pub embedded_setup_lsp: Option<String>,
}

impl RplReplayFile {
    /// Parses an authentic RBR `.rpl` binary replay (versions `5..=9`, e.g. `Ghosts/demo1.rpl`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0049a2b0, rbr_sse_non4gb:0x00499b60, rbr_sse_non4gb:0x00499ff0
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 76 {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: 76,
                available: data.len(),
            });
        }
        let mut r = Reader::new(data);
        let checksum = r.read_u32()?;
        let declared_size = r.read_u32()?;
        let version = r.read_u32()?;
        if !(5..=9).contains(&version) {
            return Err(FormatError::UnsupportedVersion {
                format: "rpl",
                version,
            });
        }
        let raw_name = r.read_bytes(16)?;
        let name_end = raw_name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(raw_name.len());
        let name = decode_latin1(&raw_name[..name_end]);

        let stage_id = r.read_u32()?;
        let car_slot = r.read_u32()?;
        let weather_mode = r.read_u32()?;
        let surface_mode = r.read_u32()?;
        let mut metadata_words = [0u32; 6];
        for slot in &mut metadata_words {
            *slot = r.read_u32()?;
        }
        let rle_count = r.read_u32()? as usize;
        let total_frames = r.read_u32()?;
        if rle_count > 500_000 || 76usize.saturating_add(rle_count.saturating_mul(12)) > data.len()
        {
            return Err(FormatError::InvalidData {
                context: "rpl",
                detail: format!("invalid rle_count {rle_count} for {} byte file", data.len()),
            });
        }

        let mut packets = Vec::with_capacity(rle_count);
        for _ in 0..rle_count {
            let repeat_count = r.read_u16()?;
            let state_crc8 = r.read_u8()?;
            let inputs = r.read_array::<9>()?;
            packets.push(RplInputPacket {
                repeat_count,
                state_crc8,
                inputs,
            });
        }

        let tail = &data[r.pos()..];
        let has_damage_block = tail.starts_with(DMGH_MAGIC);
        let embedded_setup_lsp = extract_embedded_car_setup_lsp(tail);

        Ok(Self {
            checksum,
            declared_size,
            version,
            name,
            stage_id,
            car_slot,
            weather_mode,
            surface_mode,
            metadata_words,
            total_frames,
            packets,
            has_damage_block,
            embedded_setup_lsp,
        })
    }

    /// Encodes a version-8 RBR `.rpl` replay stream (`RBR!0x0049a970`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0049a970
    #[must_use]
    pub fn encode_v8(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(128 + self.packets.len() * 12);
        out.extend_from_slice(&0u32.to_le_bytes()); // checksum placeholder
        out.extend_from_slice(&0u32.to_le_bytes()); // total size placeholder
        out.extend_from_slice(&8u32.to_le_bytes()); // version 8
        let mut name_buf = [0u8; 16];
        let nb = self.name.as_bytes();
        let copy_len = nb.len().min(15);
        name_buf[..copy_len].copy_from_slice(&nb[..copy_len]);
        out.extend_from_slice(&name_buf);

        out.extend_from_slice(&self.stage_id.to_le_bytes());
        out.extend_from_slice(&self.car_slot.to_le_bytes());
        out.extend_from_slice(&self.weather_mode.to_le_bytes());
        out.extend_from_slice(&self.surface_mode.to_le_bytes());
        for w in self.metadata_words {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out.extend_from_slice(&(self.packets.len() as u32).to_le_bytes());
        out.extend_from_slice(&self.total_frames.to_le_bytes());

        for p in &self.packets {
            out.extend_from_slice(&p.repeat_count.to_le_bytes());
            out.push(p.state_crc8);
            out.extend_from_slice(&p.inputs);
        }
        // Minimal DMGH header + optional CarSetup text tail
        out.extend_from_slice(DMGH_MAGIC);
        out.extend_from_slice(&3u32.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        if let Some(lsp) = &self.embedded_setup_lsp {
            out.extend_from_slice(lsp.as_bytes());
            out.push(0);
        }

        let total_size = out.len() as u32;
        out[4..8].copy_from_slice(&total_size.to_le_bytes());
        let crc = rbr_crc32(&out[4..]);
        out[0..4].copy_from_slice(&crc.to_le_bytes());
        out
    }

    #[must_use]
    pub fn expanded_frame_count(&self) -> u32 {
        self.packets.iter().map(|p| u32::from(p.repeat_count)).sum()
    }
}

fn extract_embedded_car_setup_lsp(tail: &[u8]) -> Option<String> {
    let needle = b"((\"CarSetup\"";
    let start = tail.windows(needle.len()).position(|w| w == needle)?;
    let slice = &tail[start..];
    // Find balanced closing `))` or NUL terminator.
    let mut depth = 0i32;
    let mut in_str = false;
    let mut end = slice.len();
    for (i, &b) in slice.iter().enumerate() {
        if b == 0 {
            end = i;
            break;
        }
        if b == b'"' {
            in_str = !in_str;
        } else if !in_str {
            if b == b'(' {
                depth += 1;
            } else if b == b')' {
                depth -= 1;
                if depth == 0 {
                    end = i + 1;
                    break;
                }
            }
        }
    }
    Some(decode_latin1(&slice[..end]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrips_replay_encoding_and_interpolates_frames() {
        let rec = ReplayRecording {
            header: ReplayHeader {
                stage_spec: "RX_CONTENT/Tracks/Bareyo".to_string(),
                car_path: "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc".to_string(),
                physics_pack: "Fiat_124_Abarth_RGT".to_string(),
                stage_time_s: 12.5,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![
                ReplayFrame {
                    time_s: 0.0,
                    car_origin_phys: [0.0, 0.0, 0.0],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                    speed_kmh: 0.0,
                    engine_rpm: 1200.0,
                    gear_idx: 2,
                    surface_id: 10,
                    throttle: 1.0,
                    brake: 0.0,
                    steer: 0.0,
                    handbrake: 0.0,
                    wheel_steer: [0.0; 4],
                    wheel_spin: [0.0; 4],
                    wheel_jounce: [0.0; 4],
                },
                ReplayFrame {
                    time_s: 1.0,
                    car_origin_phys: [0.0, -20.0, 2.0],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                    speed_kmh: 80.0,
                    engine_rpm: 6200.0,
                    gear_idx: 3,
                    surface_id: 10,
                    throttle: 1.0,
                    brake: 0.0,
                    steer: 0.2,
                    handbrake: 0.0,
                    wheel_steer: [0.1, 0.1, 0.0, 0.0],
                    wheel_spin: [40.0; 4],
                    wheel_jounce: [0.02; 4],
                },
            ],
        };
        let bytes = rec.encode();
        let parsed = ReplayRecording::parse(&bytes).unwrap();
        assert_eq!(parsed.header, rec.header);
        assert_eq!(parsed.frames.len(), 2);

        let mid = parsed.sample_at(0.5).unwrap();
        assert!((mid.car_origin_phys[1] + 10.0).abs() < 1e-4);
        assert!((mid.speed_kmh - 40.0).abs() < 1e-4);
        assert!((mid.wheel_spin[0] - 20.0).abs() < 1e-4);
    }
}
