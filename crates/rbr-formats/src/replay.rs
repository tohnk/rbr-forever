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
