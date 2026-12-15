//! Compact native replay recording/playback binary format (`RBRRPL01`) and stage personal-best
//! record book (`records.ini`).

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};

use crate::ini::IniDoc;
use crate::reader::{Reader, decode_latin1};
use crate::{FormatError, Result};

const REPLAY_MAGIC: &[u8; 8] = b"RBRRPL01";

/// Bitmask bit in `ReplayFrame::flags`: bits `0..4` (`0x01=FL, 0x02=FR, 0x04=RL, 0x08=RR`)
/// carry exact recorded per-wheel `grounded` contact flags.
pub const REPLAY_FLAG_HAS_WHEEL_GROUNDED: u8 = 0x10;
/// Bitmask bit in `ReplayFrame::flags`: `wheel_spin` stores exact unwrapped cumulative radians
/// (no `TAU` wrap aliasing at any speed or slip ratio).
pub const REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN: u8 = 0x20;
/// Bitmask bit in `ReplayFrame::flags`: car pose was reset back to stage Start (e.g. `.rpl`
/// `0x40` respawn), so replay sampling must snap instead of interpolating and TV cameras must
/// re-anchor on Start / Lap 1.
pub const REPLAY_FLAG_RESET_TO_START: u8 = 0x40;
/// Bitmask bit in `ReplayFrame::flags`: car pose was recovered onto the active driveline arc
/// (e.g. Call for Help `0x20` or spectator recovery), so replay sampling must snap instead of
/// interpolating while TV cameras preserve the active lap/arc.
pub const REPLAY_FLAG_RESET_ON_TRACK: u8 = 0x80;

/// Projects a physics-space displacement `disp_phys` onto the car's forward axis (`rot * (0, -1, 0)`
/// in RBR RH Z-up physics space). Returns `Some(signed_longitudinal_m)` whenever the total chassis
/// displacement is non-trivial (`|disp_phys| > 1e-3 m`), including `Some(~0.0)` during pure
/// sideways slides so legacy wheel unwrapping never confuses lateral speed with wheel spin!
#[must_use]
pub fn signed_forward_displacement_phys(
    orientation_xyzw: [f32; 4],
    disp_phys: [f32; 3],
) -> Option<f32> {
    let disp_sq = disp_phys[0] * disp_phys[0]
        + disp_phys[1] * disp_phys[1]
        + disp_phys[2] * disp_phys[2];
    if !disp_sq.is_finite() || disp_sq <= 1e-6 {
        return None;
    }
    let [qx, qy, qz, qw] = orientation_xyzw;
    let norm_sq = qx * qx + qy * qy + qz * qz + qw * qw;
    if !norm_sq.is_finite() || norm_sq < 1e-8 {
        return None;
    }
    let inv = 1.0 / norm_sq.sqrt();
    let (qx, qy, qz, qw) = (qx * inv, qy * inv, qz * inv, qw * inv);
    // `rot * (0, -1, 0)` = negative of column 1 of rotation matrix.
    let fwd = [
        2.0 * (qw * qz - qx * qy),
        2.0 * (qx * qx + qz * qz) - 1.0,
        -2.0 * (qy * qz + qw * qx),
    ];
    let dot = disp_phys[0] * fwd[0] + disp_phys[1] * fwd[1] + disp_phys[2] * fwd[2];
    dot.is_finite().then_some(dot)
}

/// Unwraps the angular wheel displacement `cur_rad - prev_rad` across a replay interval `dt_s`.
///
/// - When `unwrapped_flag` is set (all recordings produced by `ReplayRecorder` / `VehicleSim`) or
///   either angle lies outside `[0, TAU]`, returns the exact direct delta.
/// - For legacy recordings storing wrapped `[0, TAU)` angles:
///   - When `wheel_braked` is true (footbrake or rear handbrake applied) and the phase-invariant
///     shortest circular arc `|shortest| < 1e-3`, returns `shortest` directly (handling both exact
///     wheel lock and tiny braked creep identically across the `0 / TAU` seam without inventing a
///     phantom revolution or introducing bracket-to-bracket render jumps).
///   - Otherwise uses signed longitudinal travel `longitudinal_disp_m / 0.315` directly when pose
///     displacement is available (handling sideways slides, neutral rollback, reverse, and exact
///     1-revolution free-rolling continuously), falling back to shortest-arc within the unambiguous
///     half-turn regime (`< 0.9 * PI`) or Neutral, and gear direction for high-speed intervals.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn unwrap_replay_wheel_delta(
    prev_rad: f32,
    cur_rad: f32,
    speed_kmh: f32,
    gear_idx: u8,
    dt_s: f32,
    unwrapped_flag: bool,
    longitudinal_disp_m: Option<f32>,
    wheel_braked: bool,
) -> f32 {
    if !prev_rad.is_finite() || !cur_rad.is_finite() {
        return 0.0;
    }
    let raw = cur_rad - prev_rad;
    if unwrapped_flag {
        return raw;
    }
    let both_wrapped = (0.0..=std::f32::consts::TAU).contains(&prev_rad)
        && (0.0..=std::f32::consts::TAU).contains(&cur_rad);
    if !both_wrapped {
        return raw;
    }
    let tau_f64 = f64::from(std::f32::consts::TAU);
    let pi_f64 = 0.5 * tau_f64;
    let raw_f64 = f64::from(cur_rad) - f64::from(prev_rad);
    let shortest = ((raw_f64 + pi_f64).rem_euclid(tau_f64) - pi_f64) as f32;
    if wheel_braked && shortest.abs() < 1e-3 {
        return shortest;
    }
    let signed_expected = if let Some(disp_m) = longitudinal_disp_m
        && disp_m.is_finite()
    {
        disp_m / 0.315
    } else {
        let speed = if speed_kmh.is_finite() {
            speed_kmh.abs()
        } else {
            0.0
        };
        let dt = if dt_s.is_finite() && dt_s > 1e-5 {
            dt_s
        } else {
            0.0
        };
        if speed < 0.5 || dt <= 0.0 {
            return shortest;
        }
        let expected_mag = (speed / 3.6 / 0.315) * dt;
        if expected_mag < std::f32::consts::PI * 0.90 {
            // Unambiguous half-turn regime: shortest arc is exact for BOTH forward and backward
            // motion (including neutral rollback, reverse, and 1st-gear hill rollback).
            return shortest;
        } else if gear_idx == 0 {
            -expected_mag
        } else if gear_idx >= 2 {
            expected_mag
        } else {
            // Neutral at high speed with no pose displacement cue: direction is ambiguous -> shortest arc.
            return shortest;
        }
    };
    let k = ((signed_expected - raw) / std::f32::consts::TAU).round();
    raw + k * std::f32::consts::TAU
}

/// Road/surface wear variant inside `Maps/*_textures.rbz` and `Maps/*.mat` (`RR-11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum StageWear {
    New,
    #[default]
    Normal,
    Worn,
}

impl StageWear {
    #[must_use]
    pub const fn as_folder(self) -> &'static str {
        match self {
            Self::New => "new",
            Self::Normal => "normal",
            Self::Worn => "worn",
        }
    }

    #[must_use]
    pub fn from_folder(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "new" => Some(Self::New),
            "normal" => Some(Self::Normal),
            "worn" => Some(Self::Worn),
            _ => None,
        }
    }

    #[must_use]
    pub const fn to_u8(self) -> u8 {
        match self {
            Self::New => 0,
            Self::Normal => 1,
            Self::Worn => 2,
        }
    }

    #[must_use]
    pub const fn from_u8(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::New),
            1 => Some(Self::Normal),
            2 => Some(Self::Worn),
            _ => None,
        }
    }
}

/// Optional trailing `RBRRPL01` metadata extension signature (`version 1`: wear & condition).
const RBRRPL_EXT_MAGIC: &[u8; 4] = b"RBRX";
const RBRRPL_EXT_VERSION: u8 = 1;
const RBRRPL_EXT_FLAG_HAS_WEAR: u8 = 0x01;
const RBRRPL_EXT_FLAG_HAS_CONDITION: u8 = 0x02;

/// Metadata header for a saved rally replay / ghost run.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ReplayHeader {
    pub stage_spec: String,
    pub car_path: String,
    pub physics_pack: String,
    pub stage_time_s: f32,
    pub penalties_s: f32,
    pub sample_hz: f32,
    /// Optional recorded stage moisture/condition (`"dry"`, `"damp"`, `"wet"`), persisted in
    /// backward-compatible trailing `RBRX` v1 extension bytes.
    pub stage_condition: Option<String>,
    /// Optional recorded stage surface wear (`New`/`Normal`/`Worn`), persisted in
    /// backward-compatible trailing `RBRX` v1 extension bytes.
    pub stage_wear: Option<StageWear>,
}

impl ReplayHeader {
    /// Returns the recorded surface wear, defaulting to [`StageWear::Normal`] for legacy files
    /// without an `RBRX` trailer.
    #[must_use]
    pub const fn effective_stage_wear(&self) -> StageWear {
        match self.stage_wear {
            Some(w) => w,
            None => StageWear::Normal,
        }
    }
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
    /// Packed backward-compatible telemetry flags stored in the first reserved byte of the
    /// 108-byte `RBRRPL01` frame (`0` in legacy files; see `REPLAY_FLAG_*` constants).
    pub flags: u8,
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub handbrake: f32,
    pub wheel_steer: [f32; 4],
    pub wheel_spin: [f32; 4],
    pub wheel_jounce: [f32; 4],
}

impl ReplayFrame {
    /// Packs per-wheel grounded flags + unwrapped wheel-spin flag into `ReplayFrame::flags`.
    #[must_use]
    pub const fn pack_flags(wheel_grounded: [bool; 4], unwrapped_wheel_spin: bool) -> u8 {
        let mut f = REPLAY_FLAG_HAS_WHEEL_GROUNDED;
        if wheel_grounded[0] {
            f |= 0x01;
        }
        if wheel_grounded[1] {
            f |= 0x02;
        }
        if wheel_grounded[2] {
            f |= 0x04;
        }
        if wheel_grounded[3] {
            f |= 0x08;
        }
        if unwrapped_wheel_spin {
            f |= REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN;
        }
        f
    }

    /// Returns exact recorded per-wheel ground contact flags when present (`REPLAY_FLAG_HAS_WHEEL_GROUNDED`),
    /// falling back to `wheel_jounce[i] > -0.175` for legacy files without the bitmask.
    #[must_use]
    pub fn wheel_grounded(&self) -> [bool; 4] {
        if (self.flags & REPLAY_FLAG_HAS_WHEEL_GROUNDED) != 0 {
            [
                (self.flags & 0x01) != 0,
                (self.flags & 0x02) != 0,
                (self.flags & 0x04) != 0,
                (self.flags & 0x08) != 0,
            ]
        } else {
            std::array::from_fn(|i| self.wheel_jounce[i] > -0.175)
        }
    }

    /// True when `wheel_spin` stores exact unwrapped cumulative radians.
    #[must_use]
    pub const fn has_unwrapped_wheel_spin(&self) -> bool {
        (self.flags & REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN) != 0
    }

    /// True when this frame captured a reset back to stage Start (e.g. `.rpl` `0x40` respawn).
    #[must_use]
    pub const fn is_reset_to_start(&self) -> bool {
        (self.flags & REPLAY_FLAG_RESET_TO_START) != 0
    }

    /// True when this frame captured an on-track recovery (e.g. Call for Help `0x20` / spectator).
    #[must_use]
    pub const fn is_reset_on_track(&self) -> bool {
        (self.flags & REPLAY_FLAG_RESET_ON_TRACK) != 0
    }

    /// True when this frame captured any discontinuous pose reset (start respawn or on-track CFH).
    #[must_use]
    pub const fn is_pose_reset(&self) -> bool {
        (self.flags & (REPLAY_FLAG_RESET_TO_START | REPLAY_FLAG_RESET_ON_TRACK)) != 0
    }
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
            out.push(f.flags);
            out.push(0u8);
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
        // Emit backward- and forward-compatible `RBRX` v1 trailer ONLY when wear or condition
        // metadata is populated, keeping `None`/`None` encodings 100% byte-identical to legacy files.
        let cond_opt = self
            .header
            .stage_condition
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty());
        if self.header.stage_wear.is_some() || cond_opt.is_some() {
            let mut flags = 0u8;
            let wear_code = if let Some(w) = self.header.stage_wear {
                flags |= RBRRPL_EXT_FLAG_HAS_WEAR;
                w.to_u8()
            } else {
                StageWear::Normal.to_u8()
            };
            if cond_opt.is_some() {
                flags |= RBRRPL_EXT_FLAG_HAS_CONDITION;
            }
            out.extend_from_slice(RBRRPL_EXT_MAGIC);
            out.push(RBRRPL_EXT_VERSION);
            out.push(flags);
            out.push(wear_code);
            if let Some(cond) = cond_opt {
                write_len_str(&mut out, cond);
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
        if !stage_time_s.is_finite() || !penalties_s.is_finite() || !sample_hz.is_finite() {
            return Err(FormatError::InvalidData {
                context: "replay",
                detail: "non-finite replay header timing fields".to_string(),
            });
        }
        let count = r.read_u32()? as usize;
        let frame_bytes = count
            .checked_mul(108)
            .ok_or_else(|| FormatError::InvalidData {
                context: "replay",
                detail: format!("overflowing replay frame count {count}"),
            })?;
        if count > 1_000_000 {
            return Err(FormatError::InvalidData {
                context: "replay",
                detail: format!("implausible replay frame count {count}"),
            });
        }
        if frame_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: frame_bytes,
                available: r.remaining(),
            });
        }
        let mut frames = Vec::with_capacity(count);
        let mut prev_time_s: Option<f32> = None;
        for _ in 0..count {
            let time_s = r.read_f32()?;
            if !time_s.is_finite() {
                return Err(FormatError::InvalidData {
                    context: "replay",
                    detail: "non-finite replay frame timestamp".to_string(),
                });
            }
            if let Some(prev) = prev_time_s
                && time_s < prev
            {
                return Err(FormatError::InvalidData {
                    context: "replay",
                    detail: format!("non-monotonic replay timestamp {time_s} < {prev}"),
                });
            }
            prev_time_s = Some(time_s);
            let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
            let raw_pos = r.read_vec3()?;
            let car_origin_phys = [fin(raw_pos[0]), fin(raw_pos[1]), fin(raw_pos[2])];
            let raw_q = [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?];
            let orientation_xyzw = if raw_q.iter().all(|v| v.is_finite()) {
                raw_q
            } else {
                [0.0, 0.0, 0.0, 1.0]
            };
            let speed_kmh = fin(r.read_f32()?);
            let engine_rpm = fin(r.read_f32()?);
            let gear_idx = r.read_u8()?;
            let surface_id = r.read_u8()?;
            let flags = r.read_u8()?;
            let _pad = r.read_u8()?;
            let throttle = fin(r.read_f32()?);
            let brake = fin(r.read_f32()?);
            let steer = fin(r.read_f32()?);
            let handbrake = fin(r.read_f32()?);
            let wheel_steer = [
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
            ];
            let wheel_spin = [
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
            ];
            let wheel_jounce = [
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
                fin(r.read_f32()?),
            ];
            frames.push(ReplayFrame {
                time_s,
                car_origin_phys,
                orientation_xyzw,
                speed_kmh,
                engine_rpm,
                gear_idx,
                surface_id,
                flags,
                throttle,
                brake,
                steer,
                handbrake,
                wheel_steer,
                wheel_spin,
                wheel_jounce,
            });
        }

        let mut stage_condition = None;
        let mut stage_wear = None;
        if r.remaining() >= 5 && &r.as_slice()[r.pos()..r.pos() + 4] == RBRRPL_EXT_MAGIC {
            let _magic = r.read_array::<4>()?;
            let version = r.read_u8()?;
            if version == RBRRPL_EXT_VERSION {
                let flags = r.read_u8()?;
                let wear_code = r.read_u8()?;
                if (flags & RBRRPL_EXT_FLAG_HAS_WEAR) != 0 {
                    let wear = StageWear::from_u8(wear_code).ok_or_else(|| {
                        FormatError::InvalidData {
                            context: "replay",
                            detail: format!("invalid RBRX stage wear code {wear_code}"),
                        }
                    })?;
                    stage_wear = Some(wear);
                }
                if (flags & RBRRPL_EXT_FLAG_HAS_CONDITION) != 0 {
                    let cond = read_len_str(&mut r)?;
                    let trimmed = cond.trim();
                    if !trimmed.is_empty() {
                        stage_condition = Some(trimmed.to_string());
                    }
                }
            }
        }

        Ok(Self {
            header: ReplayHeader {
                stage_spec,
                car_path,
                physics_pack,
                stage_time_s,
                penalties_s,
                sample_hz,
                stage_condition,
                stage_wear,
            },
            frames,
        })
    }

    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        crate::ini::write_atomic_bytes(path, &self.encode())?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self> {
        let bytes = fs::read(path)?;
        Self::parse(&bytes)
    }

    /// Loads any supported pose-based replay/ghost format from disk (`.rbrrpl`, `.gho`, `.ghc`, or `.arp`).
    pub fn load_any_from_file(path: &Path) -> Result<Self> {
        let bytes = fs::read(path)?;
        Self::parse_any(&bytes, path.to_string_lossy().as_ref())
    }

    /// Auto-detects `RBRRPL01` (`.rbrrpl`), `SOHGRACT` (`.gho`), `GHST` (`.ghc`), or `LPRA` (`.arp`) replay bytes.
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
        if data.starts_with(&crate::arp::ARP_MAGIC) {
            let arp = crate::arp::ArpFile::parse(data)?;
            if arp.body_frames().is_empty() {
                return Err(FormatError::InvalidData {
                    context: "ARP",
                    detail: "no channel 0 body frames in .arp replay".to_string(),
                });
            }
            return Ok(arp.to_replay_recording(
                "arp-demo",
                &format!("car-slot-5 ({source_label})"),
            ));
        }
        Err(FormatError::InvalidMagic {
            expected: "RBRRPL01 | SOHGRACT (.gho) | GHST (.ghc) | LPRA (.arp)",
            actual: format!("{:02x?}", &data[..data.len().min(12)]),
        })
    }

    /// Canonical per-wheel angular displacement across an adjacent recorded interval `(a, b)`,
    /// shared identically by both rendering (`sample_at`) and cumulative replay audio trajectories
    /// (`cumulative_wheel_spins`) so skipped frames never invent or drop revolutions.
    #[must_use]
    pub fn canonical_interval_wheel_delta(
        a: &ReplayFrame,
        b: &ReplayFrame,
        wheel_idx: usize,
    ) -> f32 {
        let span = (b.time_s - a.time_s).max(1e-5);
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
        let mid_q = [
            0.5 * (a.orientation_xyzw[0] + bq[0]),
            0.5 * (a.orientation_xyzw[1] + bq[1]),
            0.5 * (a.orientation_xyzw[2] + bq[2]),
            0.5 * (a.orientation_xyzw[3] + bq[3]),
        ];
        let disp_phys = [
            b.car_origin_phys[0] - a.car_origin_phys[0],
            b.car_origin_phys[1] - a.car_origin_phys[1],
            b.car_origin_phys[2] - a.car_origin_phys[2],
        ];
        let fwd_hint = signed_forward_displacement_phys(mid_q, disp_phys);
        let avg_speed = 0.5 * (a.speed_kmh + b.speed_kmh);
        let unwrapped_pair = a.has_unwrapped_wheel_spin() && b.has_unwrapped_wheel_spin();
        let wheel_braked = (a.brake > 0.05 || b.brake > 0.05)
            || (wheel_idx >= 2 && (a.handbrake > 0.05 || b.handbrake > 0.05));
        unwrap_replay_wheel_delta(
            a.wheel_spin[wheel_idx],
            b.wheel_spin[wheel_idx],
            avg_speed,
            a.gear_idx,
            span,
            unwrapped_pair,
            fwd_hint,
            wheel_braked,
        )
    }

    /// Precomputes the canonical continuous cumulative wheel-spin angle `[f32; 4]` at every
    /// recorded frame by integrating [`Self::canonical_interval_wheel_delta`] across consecutive
    /// frames. Non-finite frame samples are sanitized so an isolated bad sample never poisons
    /// subsequent finite intervals.
    #[must_use]
    pub fn cumulative_wheel_spins(&self) -> Vec<[f32; 4]> {
        if self.frames.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(self.frames.len());
        let mut cur = self.frames[0]
            .wheel_spin
            .map(|v| if v.is_finite() { v } else { 0.0 });
        out.push(cur);
        for pair in self.frames.windows(2) {
            let a = &pair[0];
            let b = &pair[1];
            for (wi, c) in cur.iter_mut().enumerate() {
                let d = Self::canonical_interval_wheel_delta(a, b, wi);
                if d.is_finite() {
                    let next_c = *c + d;
                    if next_c.is_finite() {
                        *c = next_c;
                    }
                }
            }
            out.push(cur);
        }
        out
    }

    /// Precomputes monotonic unsigned cumulative angular wheel travel (`∫ |dθ|`, in radians) at
    /// every recorded frame from [`Self::canonical_interval_wheel_delta`]. Guarantees skipped-frame
    /// playback preserves full tread travel even across direction reversals (e.g. `0.25 -> 1.25 -> 0.25`)
    /// without re-unwrapping wrapped angles or cancelling opposing intervals.
    #[must_use]
    pub fn cumulative_wheel_travel_rad(&self) -> Vec<[f32; 4]> {
        if self.frames.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(self.frames.len());
        let mut travel = [0.0f32; 4];
        out.push(travel);
        for pair in self.frames.windows(2) {
            let a = &pair[0];
            let b = &pair[1];
            for (wi, tr) in travel.iter_mut().enumerate() {
                let d = Self::canonical_interval_wheel_delta(a, b, wi);
                if d.is_finite() {
                    let next_tr = *tr + d.abs();
                    if next_tr.is_finite() {
                        *tr = next_tr;
                    }
                }
            }
            out.push(travel);
        }
        out
    }

    /// Interpolates a precomputed cumulative per-wheel trajectory (`cumulative_wheel_spins` or
    /// `cumulative_wheel_travel_rad`) at playback timestamp `t_s` using the exact same bracket and
    /// blend factor `t` as [`Self::sample_at`].
    #[must_use]
    pub fn sample_cumulative_wheel_spin(
        &self,
        cumulative_spins: &[[f32; 4]],
        t_s: f32,
    ) -> [f32; 4] {
        if self.frames.is_empty() || cumulative_spins.len() != self.frames.len() {
            return [0.0; 4];
        }
        if !t_s.is_finite() || self.frames.len() == 1 || t_s <= self.frames[0].time_s {
            return cumulative_spins[0];
        }
        let last_idx = self.frames.len() - 1;
        if t_s >= self.frames[last_idx].time_s {
            return cumulative_spins[last_idx];
        }
        let idx = self
            .frames
            .partition_point(|f| f.time_s < t_s)
            .saturating_sub(1);
        let next = (idx + 1).min(last_idx);
        let span = (self.frames[next].time_s - self.frames[idx].time_s).max(1e-5);
        let t = ((t_s - self.frames[idx].time_s) / span).clamp(0.0, 1.0);
        std::array::from_fn(|wi| {
            let a = cumulative_spins[idx][wi];
            let b = cumulative_spins[next][wi];
            a + (b - a) * t
        })
    }

    /// Samples an interpolated [`ReplayFrame`] at playback timestamp `t_s` (smooth pose & wheels,
    /// using exact retail `RBR!0x00492460` shortest-arc SLERP). Non-finite `wheel_spin` entries
    /// are sanitized so rendered wheels and ghosts never receive `NaN` or `±Inf` rotation transforms.
    ///
    /// Provenance: rbr_sse_non4gb:0x00492460
    #[must_use]
    pub fn sample_at(&self, t_s: f32) -> Option<ReplayFrame> {
        if self.frames.is_empty() {
            return None;
        }
        let sanitize_frame_non_spin = |mut f: ReplayFrame| -> ReplayFrame {
            let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
            f.car_origin_phys = [
                fin(f.car_origin_phys[0]),
                fin(f.car_origin_phys[1]),
                fin(f.car_origin_phys[2]),
            ];
            if !f.orientation_xyzw.iter().all(|v| v.is_finite()) {
                f.orientation_xyzw = [0.0, 0.0, 0.0, 1.0];
            }
            f.speed_kmh = fin(f.speed_kmh);
            f.engine_rpm = fin(f.engine_rpm);
            f.throttle = fin(f.throttle);
            f.brake = fin(f.brake);
            f.steer = fin(f.steer);
            f.handbrake = fin(f.handbrake);
            for v in &mut f.wheel_steer {
                *v = fin(*v);
            }
            for v in &mut f.wheel_jounce {
                *v = fin(*v);
            }
            f
        };
        let sanitize_frame_all = |f: ReplayFrame| -> ReplayFrame {
            let mut f = sanitize_frame_non_spin(f);
            for v in &mut f.wheel_spin {
                if !v.is_finite() {
                    *v = 0.0;
                }
            }
            f
        };
        if !t_s.is_finite() || self.frames.len() == 1 || t_s <= self.frames[0].time_s {
            return Some(sanitize_frame_all(self.frames[0]));
        }
        let last = *self.frames.last()?;
        if t_s >= last.time_s {
            return Some(sanitize_frame_all(last));
        }
        let idx = self
            .frames
            .partition_point(|f| f.time_s < t_s)
            .saturating_sub(1);
        let a = sanitize_frame_non_spin(self.frames[idx]);
        let b = sanitize_frame_non_spin(self.frames[(idx + 1).min(self.frames.len() - 1)]);
        let span = (b.time_s - a.time_s).max(1e-5);
        let t = ((t_s - a.time_s) / span).clamp(0.0, 1.0);

        // Snap across recorded pose resets (explicit `REPLAY_FLAG_RESET_*` bit on frame `b`, even
        // for short < 25 m respawns, OR heuristic fallback for unflagged legacy recordings with a
        // non-physical jump > 25 m and > 120 m/s) instead of linearly interpolating through resets.
        let dx = b.car_origin_phys[0] - a.car_origin_phys[0];
        let dy = b.car_origin_phys[1] - a.car_origin_phys[1];
        let dz = b.car_origin_phys[2] - a.car_origin_phys[2];
        let jump_m = (dx * dx + dy * dy + dz * dz).sqrt();
        let teleport_jump = jump_m.is_finite() && jump_m > 25.0 && jump_m > span * 120.0;
        if b.is_pose_reset() || teleport_jump {
            let mut snapped = sanitize_frame_all(if t < 0.5 { a } else { b });
            snapped.time_s = t_s;
            return Some(snapped);
        }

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

        // Exact retail shortest-arc spherical linear interpolation (`RBR!0x00492460`):
        // hemisphere flip on `dot < 0.0`, `acos`/`sin` SLERP for `dot <= 0.99999` (`0x72fedc`),
        // linear fallback above `0.99999` (and safe linear fallback for degenerate zero quats).
        let qa_raw = a.orientation_xyzw;
        let qb_raw = b.orientation_xyzw;
        let qa_len =
            (qa_raw[0] * qa_raw[0] + qa_raw[1] * qa_raw[1] + qa_raw[2] * qa_raw[2] + qa_raw[3] * qa_raw[3])
                .sqrt();
        let qb_len =
            (qb_raw[0] * qb_raw[0] + qb_raw[1] * qb_raw[1] + qb_raw[2] * qb_raw[2] + qb_raw[3] * qb_raw[3])
                .sqrt();
        let q = if qa_len > 1e-6 && qb_len > 1e-6 {
            let qa = [
                qa_raw[0] / qa_len,
                qa_raw[1] / qa_len,
                qa_raw[2] / qa_len,
                qa_raw[3] / qa_len,
            ];
            let qb = [
                qb_raw[0] / qb_len,
                qb_raw[1] / qb_len,
                qb_raw[2] / qb_len,
                qb_raw[3] / qb_len,
            ];
            let raw_dot = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
            let (dot, sign) = if raw_dot < 0.0 {
                (-raw_dot, -1.0f32)
            } else {
                (raw_dot, 1.0f32)
            };
            let (w0, w1) = if dot <= 0.99999 {
                let theta = dot.clamp(-1.0, 1.0).acos();
                let inv_sin = 1.0 / theta.sin().max(1e-6);
                (
                    ((1.0 - t) * theta).sin() * inv_sin,
                    (t * theta).sin() * inv_sin * sign,
                )
            } else {
                (1.0 - t, t * sign)
            };
            [
                w0 * qa[0] + w1 * qb[0],
                w0 * qa[1] + w1 * qb[1],
                w0 * qa[2] + w1 * qb[2],
                w0 * qa[3] + w1 * qb[3],
            ]
        } else {
            let dot = qa_raw[0] * qb_raw[0]
                + qa_raw[1] * qb_raw[1]
                + qa_raw[2] * qb_raw[2]
                + qa_raw[3] * qb_raw[3];
            let bq = if dot < 0.0 {
                [-qb_raw[0], -qb_raw[1], -qb_raw[2], -qb_raw[3]]
            } else {
                qb_raw
            };
            lerp4(qa_raw, bq)
        };
        let qlen = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let orientation_xyzw = if qlen.is_finite() && qlen > 1e-6 {
            [q[0] / qlen, q[1] / qlen, q[2] / qlen, q[3] / qlen]
        } else {
            [0.0, 0.0, 0.0, 1.0]
        };

        let unwrapped_pair = a.has_unwrapped_wheel_spin() && b.has_unwrapped_wheel_spin();
        let lerp_angle_wrap = |wi: usize| -> f32 {
            let a_rad = a.wheel_spin[wi];
            let b_rad = b.wheel_spin[wi];
            if !a_rad.is_finite() && !b_rad.is_finite() {
                return 0.0;
            }
            if !a_rad.is_finite() {
                return b_rad;
            }
            if !b_rad.is_finite() {
                return a_rad;
            }
            let delta = Self::canonical_interval_wheel_delta(&a, &b, wi);
            let both_wrapped = !unwrapped_pair
                && (0.0..=std::f32::consts::TAU).contains(&a_rad)
                && (0.0..=std::f32::consts::TAU).contains(&b_rad);
            let val = a_rad + delta * t;
            if !val.is_finite() {
                return if t < 0.5 { a_rad } else { b_rad };
            }
            if both_wrapped {
                val.rem_euclid(std::f32::consts::TAU)
            } else {
                val
            }
        };

        Some(ReplayFrame {
            time_s: t_s,
            car_origin_phys: lerp3(a.car_origin_phys, b.car_origin_phys),
            orientation_xyzw,
            speed_kmh: lerp(a.speed_kmh, b.speed_kmh),
            engine_rpm: lerp(a.engine_rpm, b.engine_rpm),
            gear_idx: if t < 0.5 { a.gear_idx } else { b.gear_idx },
            surface_id: if t < 0.5 { a.surface_id } else { b.surface_id },
            flags: if t < 0.5 { a.flags } else { b.flags },
            throttle: lerp(a.throttle, b.throttle),
            brake: lerp(a.brake, b.brake),
            steer: lerp(a.steer, b.steer),
            handbrake: lerp(a.handbrake, b.handbrake),
            wheel_steer: lerp4(a.wheel_steer, b.wheel_steer),
            wheel_spin: [
                lerp_angle_wrap(0),
                lerp_angle_wrap(1),
                lerp_angle_wrap(2),
                lerp_angle_wrap(3),
            ],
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
        let doc = match std::str::from_utf8(bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(&bytes))
        {
            Ok(utf8) => IniDoc::parse_str(utf8),
            Err(_) => IniDoc::parse_bytes(&bytes),
        };
        let mut records = BTreeMap::new();
        for sec in doc.sections() {
            let Some(best_time_s) = sec.get_f32("best_time_s") else {
                continue;
            };
            if !best_time_s.is_finite() || best_time_s <= 0.0 {
                continue;
            }
            let stage_spec = sec
                .get_unquoted("stage_spec_pct")
                .and_then(pct_decode_utf8)
                .or_else(|| {
                    sec.get_unquoted("stage_spec")
                        .filter(|s| !s.is_empty())
                        .map(str::to_string)
                })
                .unwrap_or_else(|| sec.name.clone());
            let car_name = sec
                .get_unquoted("car_name_pct")
                .and_then(pct_decode_utf8)
                .unwrap_or_else(|| sec.get_unquoted("car_name").unwrap_or("").to_string());
            let replay_path = sec
                .get_unquoted("replay_path_pct")
                .and_then(pct_decode_utf8)
                .or_else(|| {
                    sec.get_unquoted("replay_path")
                        .filter(|s| !s.is_empty())
                        .map(str::to_string)
                });
            let rec = StageRecord {
                stage_spec: stage_spec.clone(),
                best_time_s,
                split1_s: sec.get_f32("split1_s"),
                split2_s: sec.get_f32("split2_s"),
                car_name,
                replay_path,
            };
            records.insert(stage_spec, rec);
        }
        Self { records }
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let is_plain_header = |spec: &str| -> bool {
            !spec.is_empty()
                && spec.trim() == spec
                && !spec.to_ascii_lowercase().starts_with("__rbr_rec_")
                && !spec
                    .chars()
                    .any(|c| matches!(c, '[' | ']' | '\r' | '\n' | ';' | '"'))
        };
        // Count ASCII-case-folded plain headers so case-colliding specs (e.g. `Maps/A` vs `maps/a`)
        // also receive unique escaped headers instead of merging inside `IniDoc`.
        let mut plain_counts: std::collections::HashMap<String, usize> =
            std::collections::HashMap::new();
        for rec in self.records.values() {
            if is_plain_header(&rec.stage_spec) {
                *plain_counts
                    .entry(rec.stage_spec.to_ascii_lowercase())
                    .or_insert(0) += 1;
            }
        }
        let mut used_headers: std::collections::HashSet<String> =
            std::collections::HashSet::with_capacity(self.records.len());
        let mut esc_seq: usize = 0;

        let mut out = String::new();
        for rec in self.records.values() {
            let low = rec.stage_spec.to_ascii_lowercase();
            let use_plain = is_plain_header(&rec.stage_spec)
                && plain_counts.get(&low).copied().unwrap_or(0) == 1
                && used_headers.insert(low);
            if use_plain {
                out.push_str(&format!("[{}]\n", rec.stage_spec));
            } else {
                let hash = rbr_crc32(rec.stage_spec.as_bytes());
                let header = loop {
                    let cand = format!("__rbr_rec_{esc_seq}_{hash:08x}");
                    esc_seq += 1;
                    if used_headers.insert(cand.clone()) {
                        break cand;
                    }
                };
                out.push_str(&format!("[{header}]\n"));
                out.push_str(&format!(
                    "stage_spec_pct = {}\n",
                    pct_encode_utf8(&rec.stage_spec)
                ));
            }
            out.push_str(&format!("best_time_s = {:.3}\n", rec.best_time_s));
            if let Some(s1) = rec.split1_s {
                out.push_str(&format!("split1_s = {s1:.3}\n"));
            }
            if let Some(s2) = rec.split2_s {
                out.push_str(&format!("split2_s = {s2:.3}\n"));
            }
            if needs_ini_val_escape(&rec.car_name) {
                out.push_str(&format!("car_name_pct = {}\n", pct_encode_utf8(&rec.car_name)));
            } else {
                out.push_str(&format!("car_name = \"{}\"\n", rec.car_name));
            }
            if let Some(rp) = &rec.replay_path {
                if needs_ini_val_escape(rp) {
                    out.push_str(&format!("replay_path_pct = {}\n", pct_encode_utf8(rp)));
                } else {
                    out.push_str(&format!("replay_path = \"{rp}\"\n"));
                }
            }
            out.push('\n');
        }
        crate::ini::write_atomic_bytes(path, out.as_bytes())?;
        Ok(())
    }

    /// Updates the personal best if `new_rec` beats any existing time; returns `true` if a new PB was set.
    pub fn submit(&mut self, new_rec: StageRecord) -> bool {
        if !new_rec.best_time_s.is_finite() || new_rec.best_time_s <= 0.0 {
            return false;
        }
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

/// One completed offline stage run persisted in `<saves_dir>/race_history.tsv`
/// (clean-room native equivalent of `Plugins/NGPCarMenu/RaceStat` `F_RallyResult`).
#[derive(Debug, Clone, PartialEq)]
pub struct RaceStatEntry {
    pub timestamp_unix: u64,
    pub stage_spec: String,
    pub stage_name: String,
    pub surface: String,
    pub length_km: f32,
    pub format: String,
    pub car_folder: String,
    pub car_name: String,
    pub fia_class: String,
    pub finish_time_s: f32,
    pub split1_s: Option<f32>,
    pub split2_s: Option<f32>,
    pub penalty_s: f32,
    pub transmission: String,
    pub tyre_compound: String,
    pub damage_level: String,
    pub weather: String,
    pub time_of_day: String,
    pub profile: String,
    pub setup_name: String,
}

/// Persistent offline stage/rally run history (`<saves_dir>/race_history.tsv`) enabling
/// `NGPCarMenu` `RaceStat` recent-5 runs, recent-5 stages, per-car PBs, and per-FIA-class PBs.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RaceStatHistory {
    pub entries: Vec<RaceStatEntry>,
}

const RACE_STAT_TSV_HEADER: &str = "timestamp_unix\tstage_spec\tstage_name\tsurface\tlength_km\tformat\tcar_folder\tcar_name\tfia_class\tfinish_time_s\tsplit1_s\tsplit2_s\tpenalty_s\ttransmission\ttyre_compound\tdamage_level\tweather\ttime_of_day\tprofile\tsetup_name";

fn sanitize_tsv_cell(s: &str) -> String {
    s.chars()
        .map(|c| match c {
            '\t' | '\r' | '\n' => ' ',
            other => other,
        })
        .collect::<String>()
        .trim()
        .to_string()
}

impl RaceStatHistory {
    /// Default file path `<saves_dir>/race_history.tsv`.
    #[must_use]
    pub fn default_path(saves_dir: &Path) -> PathBuf {
        saves_dir.join("race_history.tsv")
    }

    /// Loads run history from `path`, returning an empty history if missing or unreadable.
    #[must_use]
    pub fn load(path: &Path) -> Self {
        let Ok(text) = fs::read_to_string(path) else {
            return Self::default();
        };
        let mut entries = Vec::new();
        for (idx, line) in text.lines().enumerate() {
            let trimmed = line.trim();
            if trimmed.is_empty() || (idx == 0 && trimmed.starts_with("timestamp_unix\t")) {
                continue;
            }
            let cols: Vec<&str> = line.split('\t').collect();
            if cols.len() < 13 {
                continue;
            }
            let Ok(finish_time_s) = cols[9].trim().parse::<f32>() else {
                continue;
            };
            if !finish_time_s.is_finite() || finish_time_s <= 0.0 {
                continue;
            }
            let opt_f32 = |s: &str| {
                s.trim()
                    .parse::<f32>()
                    .ok()
                    .filter(|v| v.is_finite() && *v > 0.0)
            };
            entries.push(RaceStatEntry {
                timestamp_unix: cols[0].trim().parse().unwrap_or(0),
                stage_spec: cols[1].trim().to_string(),
                stage_name: cols[2].trim().to_string(),
                surface: cols[3].trim().to_string(),
                length_km: cols[4].trim().parse().ok().filter(|v: &f32| v.is_finite()).unwrap_or(0.0),
                format: cols[5].trim().to_string(),
                car_folder: cols[6].trim().to_string(),
                car_name: cols[7].trim().to_string(),
                fia_class: cols[8].trim().to_string(),
                finish_time_s,
                split1_s: opt_f32(cols[10]),
                split2_s: opt_f32(cols[11]),
                penalty_s: cols[12].trim().parse().ok().filter(|v: &f32| v.is_finite()).unwrap_or(0.0),
                transmission: cols.get(13).copied().unwrap_or("").trim().to_string(),
                tyre_compound: cols.get(14).copied().unwrap_or("").trim().to_string(),
                damage_level: cols.get(15).copied().unwrap_or("").trim().to_string(),
                weather: cols.get(16).copied().unwrap_or("").trim().to_string(),
                time_of_day: cols.get(17).copied().unwrap_or("").trim().to_string(),
                profile: cols.get(18).copied().unwrap_or("").trim().to_string(),
                setup_name: cols.get(19).copied().unwrap_or("").trim().to_string(),
            });
        }
        Self { entries }
    }

    /// Atomically writes the full run history to `path` via a sibling `.tsv.tmp` + rename.
    pub fn save_atomic(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let mut out = String::with_capacity(256 + self.entries.len() * 140);
        out.push_str(RACE_STAT_TSV_HEADER);
        out.push('\n');
        for e in &self.entries {
            if !e.finish_time_s.is_finite() || e.finish_time_s <= 0.0 {
                continue;
            }
            let s1 = e
                .split1_s
                .filter(|v| v.is_finite() && *v > 0.0)
                .map_or_else(String::new, |v| format!("{v:.3}"));
            let s2 = e
                .split2_s
                .filter(|v| v.is_finite() && *v > 0.0)
                .map_or_else(String::new, |v| format!("{v:.3}"));
            let pen = if e.penalty_s.is_finite() {
                e.penalty_s.max(0.0)
            } else {
                0.0
            };
            let len = if e.length_km.is_finite() {
                e.length_km.max(0.0)
            } else {
                0.0
            };
            out.push_str(&format!(
                "{}\t{}\t{}\t{}\t{len:.3}\t{}\t{}\t{}\t{}\t{:.3}\t{s1}\t{s2}\t{pen:.2}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                e.timestamp_unix,
                sanitize_tsv_cell(&e.stage_spec),
                sanitize_tsv_cell(&e.stage_name),
                sanitize_tsv_cell(&e.surface),
                sanitize_tsv_cell(&e.format),
                sanitize_tsv_cell(&e.car_folder),
                sanitize_tsv_cell(&e.car_name),
                sanitize_tsv_cell(&e.fia_class),
                e.finish_time_s,
                sanitize_tsv_cell(&e.transmission),
                sanitize_tsv_cell(&e.tyre_compound),
                sanitize_tsv_cell(&e.damage_level),
                sanitize_tsv_cell(&e.weather),
                sanitize_tsv_cell(&e.time_of_day),
                sanitize_tsv_cell(&e.profile),
                sanitize_tsv_cell(&e.setup_name),
            ));
        }
        crate::ini::write_atomic_bytes(path, out.as_bytes())?;
        Ok(())
    }

    /// Appends one completed run (retaining up to 5,000 most-recent entries) and saves atomically.
    pub fn record_and_save(&mut self, path: &Path, entry: RaceStatEntry) -> Result<()> {
        self.entries.push(entry);
        if self.entries.len() > 5_000 {
            let excess = self.entries.len() - 5_000;
            self.entries.drain(0..excess);
        }
        self.save_atomic(path)
    }

    /// Returns up to `limit` most-recent runs on `stage_spec` (newest first).
    #[must_use]
    pub fn recent_for_stage(&self, stage_spec: &str, limit: usize) -> Vec<&RaceStatEntry> {
        self.entries
            .iter()
            .rev()
            .filter(|e| e.stage_spec.eq_ignore_ascii_case(stage_spec))
            .take(limit)
            .collect()
    }

    /// Returns up to `limit` most-recently driven unique stage specs (newest first,
    /// matching `NGPCarMenu` `RecentMapsMaxCount=5`).
    #[must_use]
    pub fn recent_stage_specs(&self, limit: usize) -> Vec<String> {
        let mut out: Vec<String> = Vec::with_capacity(limit);
        for e in self.entries.iter().rev() {
            if !e.stage_spec.is_empty()
                && !out.iter().any(|s| s.eq_ignore_ascii_case(&e.stage_spec))
            {
                out.push(e.stage_spec.clone());
                if out.len() >= limit {
                    break;
                }
            }
        }
        out
    }

    /// Fastest recorded finish on `stage_spec` in the same car (`car_folder`).
    #[must_use]
    pub fn best_for_stage_and_car(
        &self,
        stage_spec: &str,
        car_folder: &str,
    ) -> Option<&RaceStatEntry> {
        self.entries
            .iter()
            .filter(|e| {
                e.stage_spec.eq_ignore_ascii_case(stage_spec)
                    && e.car_folder.eq_ignore_ascii_case(car_folder)
            })
            .min_by(|a, b| a.finish_time_s.total_cmp(&b.finish_time_s))
    }

    /// Fastest recorded finish on `stage_spec` in the same FIA category (`fia_class`).
    #[must_use]
    pub fn best_for_stage_and_class(
        &self,
        stage_spec: &str,
        fia_class: &str,
    ) -> Option<&RaceStatEntry> {
        if fia_class.trim().is_empty() {
            return None;
        }
        self.entries
            .iter()
            .filter(|e| {
                e.stage_spec.eq_ignore_ascii_case(stage_spec)
                    && e.fia_class.eq_ignore_ascii_case(fia_class)
            })
            .min_by(|a, b| a.finish_time_s.total_cmp(&b.finish_time_s))
    }
}

/// Optional `<replay>.ini` metadata sidecar written alongside saved `.rbrrpl` files
/// (`NGPCarMenu.ini.sample` `GenerateReplayMetadataFile=1`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ReplayMetadataSidecar {
    pub stage_spec: String,
    pub stage_name: String,
    pub car_name: String,
    pub fia_class: String,
    pub surface: String,
    pub finish_time_s: f32,
    pub timestamp_unix: u64,
    pub profile: String,
    pub retired: bool,
}

impl ReplayMetadataSidecar {
    #[must_use]
    pub fn sidecar_path_for(replay_path: &Path) -> PathBuf {
        replay_path.with_extension("ini")
    }

    #[must_use]
    pub fn load_for(replay_path: &Path) -> Option<Self> {
        let bytes = fs::read(Self::sidecar_path_for(replay_path)).ok()?;
        let doc = IniDoc::parse_utf8_or_latin1(&bytes);
        let sec = doc.section("REPLAY")?;
        Some(Self {
            stage_spec: sec.get_unescaped("stage_spec").unwrap_or_default(),
            stage_name: sec.get_unescaped("stage_name").unwrap_or_default(),
            car_name: sec.get_unescaped("car_name").unwrap_or_default(),
            fia_class: sec.get_unescaped("fia_class").unwrap_or_default(),
            surface: sec.get_unescaped("surface").unwrap_or_default(),
            finish_time_s: sec.get_f32("finish_time_s").unwrap_or(0.0),
            timestamp_unix: sec
                .get_unquoted("timestamp_unix")
                .and_then(|s| s.trim().parse().ok())
                .unwrap_or(0),
            profile: sec.get_unescaped("profile").unwrap_or_default(),
            retired: sec.get_bool("retired").unwrap_or(false),
        })
    }

    pub fn save_for(&self, replay_path: &Path) -> Result<()> {
        let path = Self::sidecar_path_for(replay_path);
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let fmt_val = |raw: &str| -> String {
            let clean = sanitize_tsv_cell(raw);
            if needs_ini_val_escape(&clean) || clean.contains('\\') {
                crate::ini::encode_ini_quoted(&clean)
            } else {
                clean
            }
        };
        let body = format!(
            "[REPLAY]\nstage_spec={}\nstage_name={}\ncar_name={}\nfia_class={}\nsurface={}\nfinish_time_s={:.3}\ntimestamp_unix={}\nprofile={}\nretired={}\n",
            fmt_val(&self.stage_spec),
            fmt_val(&self.stage_name),
            fmt_val(&self.car_name),
            fmt_val(&self.fia_class),
            fmt_val(&self.surface),
            if self.finish_time_s.is_finite() {
                self.finish_time_s.max(0.0)
            } else {
                0.0
            },
            self.timestamp_unix,
            fmt_val(&self.profile),
            u8::from(self.retired),
        );
        crate::ini::write_atomic_bytes(&path, body.as_bytes())?;
        Ok(())
    }
}

fn needs_ini_val_escape(s: &str) -> bool {
    s.trim() != s || s.chars().any(|c| matches!(c, '\r' | '\n' | '"' | ';'))
}

fn pct_encode_utf8(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for &b in s.as_bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'/' | b'_' | b'-' | b'.' | b':') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

fn pct_decode_utf8(s: &str) -> Option<String> {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            let hi = (bytes[i + 1] as char).to_digit(16)?;
            let lo = (bytes[i + 2] as char).to_digit(16)?;
            out.push(((hi << 4) | lo) as u8);
            i += 3;
        } else {
            out.push(bytes[i]);
            i += 1;
        }
    }
    String::from_utf8(out).ok()
}

fn write_len_str(out: &mut Vec<u8>, s: &str) {
    let mut bytes = s.as_bytes();
    if bytes.len() > usize::from(u16::MAX) {
        let mut cut = usize::from(u16::MAX);
        while cut > 0 && !s.is_char_boundary(cut) {
            cut -= 1;
        }
        bytes = &bytes[..cut];
    }
    out.extend_from_slice(&(bytes.len() as u16).to_le_bytes());
    out.extend_from_slice(bytes);
}

fn read_len_str(r: &mut Reader<'_>) -> Result<String> {
    let len = r.read_u16()? as usize;
    let raw = r.read_bytes(len)?;
    match std::str::from_utf8(raw) {
        Ok(s) => Ok(s.to_string()),
        Err(_) => Ok(decode_latin1(raw)),
    }
}

const GHO_MAGIC: &[u8; 8] = b"SOHGRACT";
const GHC_MAGIC: u32 = 0x4748_5354; // "GHST" in u32 LE at offset 8
const DMGH_MAGIC: &[u8; 4] = b"HGMD"; // 0x444d4748 "DMGH"
const GMDC_MAGIC: &[u8; 4] = b"GMDC"; // 0x43444d47 "CDMG"
const SCOE_MAGIC: &[u8; 4] = b"SCOE"; // 0x454f4353 "EOCS"
const CSTP_MAGIC: &[u8; 4] = b"PTSC"; // 0x43535450 "CSTP"
/// Exact retail byte size of an RBR `HGMD` v3 replay damage snapshot (`RBR!0x00567930` / `0x00567b90`).
pub const RPL_HGMD_SIZE: usize = 1996;
const MAX_RPL_EXPANDED_FRAMES: u32 = 5_000_000;

/// Extracts a lightweight stage hint `(stage_id, stage_spec)` from the leading header bytes of
/// any supported replay/ghost format (`.rbrrpl`, `.gho`, `.ghc`, or `.rpl`) without decoding
/// frame payloads.
#[must_use]
pub fn peek_replay_stage_hint_bytes(
    data: &[u8],
    file_len: Option<u64>,
) -> Option<(Option<u32>, Option<String>)> {
    if data.starts_with(REPLAY_MAGIC) {
        let mut r = Reader::new(&data[REPLAY_MAGIC.len()..]);
        let stage_spec = read_len_str(&mut r).ok()?;
        let trimmed = stage_spec.trim();
        if !trimmed.is_empty() {
            return Some((None, Some(trimmed.to_string())));
        }
        return None;
    }
    if data.starts_with(GHO_MAGIC) && data.len() >= 12 {
        let stage_id = u32::from_le_bytes([data[8], data[9], data[10], data[11]]);
        return Some((Some(stage_id), None));
    }
    if data.len() >= 16
        && u32::from_le_bytes([data[8], data[9], data[10], data[11]]) == GHC_MAGIC
    {
        let stage_id = u32::from_le_bytes([data[12], data[13], data[14], data[15]]);
        return Some((Some(stage_id), None));
    }
    if data.len() >= 76 {
        let declared_size = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
        let version = u32::from_le_bytes([data[8], data[9], data[10], data[11]]);
        if (5..=9).contains(&version)
            && declared_size >= 76
            && file_len.is_none_or(|fl| u64::from(declared_size) <= fl)
        {
            let stage_id = u32::from_le_bytes([data[28], data[29], data[30], data[31]]);
            return Some((Some(stage_id), None));
        }
    }
    None
}

/// Reads at most 512 header bytes from a replay/ghost file on disk and returns
/// `Some((stage_id, stage_spec))` for `.rbrrpl`, `.gho`, `.ghc`, or `.rpl` files.
#[must_use]
pub fn peek_replay_stage_hint(path: &Path) -> Option<(Option<u32>, Option<String>)> {
    let mut file = File::open(path).ok()?;
    let file_len = file.metadata().ok()?.len();
    let mut buf = [0u8; 512];
    let mut read_total = 0usize;
    while read_total < buf.len() {
        let n = file.read(&mut buf[read_total..]).ok()?;
        if n == 0 {
            break;
        }
        read_total += n;
    }
    peek_replay_stage_hint_bytes(&buf[..read_total], Some(file_len))
}

/// Standard IEEE 802.3 CRC-32 helper (`RBR!0x00446f80` / `0x004470c0`, used by `trackinfo.dat`,
/// season records, and profiles).
///
/// Provenance: rbr_sse_non4gb:0x00446f80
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

/// Retail RBR `CCRC32::Compute` (`RBR!0x00490c00` + `0x00490c40`), used by `.rpl`, RLE
/// `state_crc8`, `.ghc`, and `.rbr` files.
///
/// In `CCRC32::InitTable` (`0x00490c40`), instruction `0x00490d40` executes `mov eax, edx`
/// (reflecting the loop index `edx` instead of the polynomial accumulator `ecx`), populating
/// `table[idx] = u32::from(idx).reverse_bits()` (`0x00490d65`).
///
/// Provenance: rbr_sse_non4gb:0x00490c00, rbr_sse_non4gb:0x00490c40
#[must_use]
pub fn rbr_replay_crc32(bytes: &[u8]) -> u32 {
    if bytes.is_empty() {
        return 0;
    }
    let mut crc = 0xffff_ffffu32;
    for &b in bytes {
        let idx = (crc as u8) ^ b;
        crc = (crc >> 8) ^ u32::from(idx).reverse_bits();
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

/// Retail 56-byte `.ghc` (`GHST` `0x47485354`) saved-ghost weather & session metadata header
/// written by `CGhostCar::SaveGhc` (`RBR!0x00492eb0`) and restored by `0x004930d0`.
///
/// Provenance: rbr_sse_non4gb:0x00492eb0, rbr_sse_non4gb:0x004930d0
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GhcHeaderMeta {
    /// `+0x0c`: Retail stage ID (`[0x1660804]`).
    pub stage_id: u32,
    /// `+0x10`: Retail car slot (`[0x1660808]`).
    pub car_slot: u32,
    /// `+0x14`: Weather preset enum (`0x004a9d50` -> `0x004a92d0`).
    pub weather_preset: u32,
    /// `+0x18`: Time-of-day enum (`0x004a9c90` -> `0x004a9300`).
    pub time_of_day: u32,
    /// `+0x1c`: Cloud cover enum (`0x004a9360` -> `[weather+0x44]`).
    pub cloud_cover: u32,
    /// `+0x20`: Sky mood enum (`0x004a9cf0` -> `[weather+0x40]`).
    pub sky_mood: u32,
    /// `+0x24`: Surface age enum (`vtable+0x18` -> `0x004a93e0`).
    pub surface_age: u32,
    /// `+0x28`: Surface wetness enum (`0..=2`, `vtable+0x1c` -> `0x004a93c0`).
    pub wetness_enum: u32,
    /// `+0x2c`: Precipitation intensity (`0x004a9b80(0)` -> `0x004aa470`).
    pub precip_intensity: f32,
    /// `+0x30`: Extra weather parameter (`[weather+0x3c]`).
    pub weather_extra_f32: f32,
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
    /// Decoded 56-byte `.ghc` weather/session header when `is_ghc == true` (`RBR!0x00492eb0`/`0x004930d0`).
    pub ghc_meta: Option<GhcHeaderMeta>,
    pub samples: Vec<GhoPoseSample>,
}

impl GhoGhostFile {
    /// Parses either a `.gho` (`SOHGRACT`) or `.ghc` (`GHST`) ghost stream.
    ///
    /// Provenance: rbr_sse_non4gb:0x0047cb90, rbr_sse_non4gb:0x00493650, rbr_sse_non4gb:0x004930d0
    pub fn parse(data: &[u8]) -> Result<Self> {
        let (stage_id, car_slot, version, is_ghc, ghc_meta, payload) = if data.starts_with(GHO_MAGIC) {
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
            let end = 32usize
                .checked_add(payload_len)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "gho",
                    detail: format!("overflowing .gho payload_len {payload_len}"),
                })?;
            if end > data.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: 32,
                    needed: payload_len,
                    available: data.len() - 32,
                });
            }
            (stage_id, car_slot, version, false, None, &data[32..end])
        } else if data.len() >= 56
            && u32::from_le_bytes([data[8], data[9], data[10], data[11]]) == GHC_MAGIC
        {
            let mut r = Reader::new(data);
            let crc = r.read_u32()?;
            let body_len = r.read_u32()? as usize;
            let body_end = 8usize
                .checked_add(body_len)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "ghc",
                    detail: format!("overflowing .ghc body_len {body_len}"),
                })?;
            if body_len < 48 || body_end > data.len() {
                return Err(FormatError::InvalidData {
                    context: "ghc",
                    detail: format!(
                        "invalid .ghc body_len {body_len} for {} byte file",
                        data.len()
                    ),
                });
            }
            // Native `RBR!0x00492eb0`/`0x004930d0`: retail `CCRC32::Compute` (`0x00490c00`) over
            // `&data[8..8 + body_len]` (also accept IEEE CRC-32 for synthetic legacy test fixtures).
            let computed_retail = rbr_replay_crc32(&data[8..body_end]);
            let computed_ieee = rbr_crc32(&data[8..body_end]);
            if crc != computed_retail && crc != computed_ieee {
                return Err(FormatError::InvalidData {
                    context: "ghc",
                    detail: format!(
                        "GHC checksum mismatch (header={crc:#010x}, computed={computed_retail:#010x})"
                    ),
                });
            }
            let _magic = r.read_u32()?;
            let stage_id = r.read_u32()?;
            let car_slot_u32 = r.read_u32()?;
            let car_slot = car_slot_u32 as u16;
            let meta = GhcHeaderMeta {
                stage_id,
                car_slot: car_slot_u32,
                weather_preset: r.read_u32()?,
                time_of_day: r.read_u32()?,
                cloud_cover: r.read_u32()?,
                sky_mood: r.read_u32()?,
                surface_age: r.read_u32()?,
                wetness_enum: r.read_u32()?,
                precip_intensity: r.read_f32()?,
                weather_extra_f32: r.read_f32()?,
            };
            let payload_len = r.read_u32()? as usize;
            let end = 56usize
                .checked_add(payload_len)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "ghc",
                    detail: format!("overflowing .ghc payload_len {payload_len}"),
                })?;
            if end > body_end {
                return Err(FormatError::UnexpectedEof {
                    offset: 56,
                    needed: payload_len,
                    available: body_end.saturating_sub(56),
                });
            }
            (stage_id, car_slot, 2, true, Some(meta), &data[56..end])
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
            ghc_meta,
            samples,
        })
    }

    /// Encodes this ghost recording as an authentic RBR `.ghc` (`GHST` 56-byte header + RLE pose
    /// payload + `rbr_replay_crc32(&buf[8..])`) matching `CGhostCar::SaveGhc` (`RBR!0x00492eb0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00492eb0, rbr_sse_non4gb:0x00492d60
    #[must_use]
    pub fn encode_ghc(&self, meta: &GhcHeaderMeta) -> Vec<u8> {
        let payload = encode_gho_payload(&self.samples);
        encode_ghc_with_raw_payload(meta, &payload)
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
                flags: REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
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
                stage_condition: None,
                stage_wear: None,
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
            ghc_meta: None,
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
                let needed = usize::from(count) * 20;
                if cursor
                    .checked_add(needed)
                    .is_none_or(|end| end > payload.len())
                {
                    return Err(FormatError::UnexpectedEof {
                        offset: cursor,
                        needed,
                        available: payload.len().saturating_sub(cursor),
                    });
                }
                for _ in 0..count {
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
                let needed = usize::from(count) * 10;
                if cursor
                    .checked_add(needed)
                    .is_none_or(|end| end > payload.len())
                {
                    return Err(FormatError::UnexpectedEof {
                        offset: cursor,
                        needed,
                        available: payload.len().saturating_sub(cursor),
                    });
                }
                for _ in 0..count {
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
            // Unknown record tags (e.g. retail MSVC debug-heap fill tail in `rse0.gho`/`rse13.gho`)
            // cleanly terminate the pose stream.
            _ => break,
        }
    }

    Ok(samples)
}

/// Encodes a 56-byte `GHST` `.ghc` envelope around a raw RLE pose payload (`RBR!0x00492eb0`).
///
/// Provenance: rbr_sse_non4gb:0x00492eb0
#[must_use]
pub fn encode_ghc_with_raw_payload(meta: &GhcHeaderMeta, payload: &[u8]) -> Vec<u8> {
    let body_len = 48u32.saturating_add(payload.len() as u32);
    let mut out = Vec::with_capacity(56 + payload.len());
    out.extend_from_slice(&0u32.to_le_bytes()); // +0x00 crc placeholder
    out.extend_from_slice(&body_len.to_le_bytes()); // +0x04 body_len = 48 + payload_len
    out.extend_from_slice(&GHC_MAGIC.to_le_bytes()); // +0x08 0x47485354 ("TSHG")
    out.extend_from_slice(&meta.stage_id.to_le_bytes()); // +0x0c
    out.extend_from_slice(&meta.car_slot.to_le_bytes()); // +0x10
    out.extend_from_slice(&meta.weather_preset.to_le_bytes()); // +0x14
    out.extend_from_slice(&meta.time_of_day.to_le_bytes()); // +0x18
    out.extend_from_slice(&meta.cloud_cover.to_le_bytes()); // +0x1c
    out.extend_from_slice(&meta.sky_mood.to_le_bytes()); // +0x20
    out.extend_from_slice(&meta.surface_age.to_le_bytes()); // +0x24
    out.extend_from_slice(&meta.wetness_enum.to_le_bytes()); // +0x28
    out.extend_from_slice(&meta.precip_intensity.to_le_bytes()); // +0x2c
    out.extend_from_slice(&meta.weather_extra_f32.to_le_bytes()); // +0x30
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes()); // +0x34
    out.extend_from_slice(payload); // +0x38..
    let crc = rbr_replay_crc32(&out[8..]);
    out[0..4].copy_from_slice(&crc.to_le_bytes());
    out
}

/// Retail single-slot capacity (`300 KiB = 0x4b000` bytes) of `CGhostCar`'s ping-pong double buffer
/// (`RBR!0x004925f0`, total `0x96000` bytes across 2 slots).
pub const LIVE_GHOST_SLOT_CAPACITY_BYTES: usize = 0x4b000;

#[derive(Debug, Clone)]
struct LiveGhostSlot {
    payload: Vec<u8>,
    stage_id: u16,
    car_id: u16,
    finish_time_s: f32,
}

impl Default for LiveGhostSlot {
    fn default() -> Self {
        Self {
            payload: Vec::new(),
            stage_id: u16::MAX,
            car_id: u16::MAX,
            finish_time_s: 0.0,
        }
    }
}

/// Retail `CGhostCar` ping-pong double buffer (`RBR!0x004925f0`, `0x00492b10`, `0x00492ca0`,
/// `0x00492d60`, `0x00492eb0`) enabling zero-disk-I/O Hotseat turn-to-turn and instant-restart
/// session-best ghost promotion.
///
/// Provenance: rbr_sse_non4gb:0x004925f0, rbr_sse_non4gb:0x00492b10, rbr_sse_non4gb:0x00492ca0, rbr_sse_non4gb:0x00492d60, rbr_sse_non4gb:0x00492eb0
#[derive(Debug, Clone)]
pub struct LiveGhostDoubleBuffer {
    slots: [LiveGhostSlot; 2],
    /// Slot currently being recorded into (`[+0x96060]`); playback slot is `active_write_idx ^ 1`.
    active_write_idx: usize,
    /// Latched once `commit_end_race` appends the 4-byte `0x0000_0000` terminator (`[+0x9605c]`).
    recording_stopped: bool,
}

impl Default for LiveGhostDoubleBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl LiveGhostDoubleBuffer {
    /// Creates an empty ping-pong ghost buffer (`RBR!0x004925f0`).
    #[must_use]
    pub fn new() -> Self {
        Self {
            slots: [LiveGhostSlot::default(), LiveGhostSlot::default()],
            active_write_idx: 0,
            recording_stopped: false,
        }
    }

    /// Zeroes both `0x4b000`-byte slots, resets metadata to `(0xFFFF, 0xFFFF, 0.0)`, and clears
    /// `recording_stopped` (`RBR!0x004925f0`, `CGhostCar::ResetBuffers`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004925f0
    pub fn reset(&mut self) {
        self.slots = [LiveGhostSlot::default(), LiveGhostSlot::default()];
        self.active_write_idx = 0;
        self.recording_stopped = false;
    }

    /// Prepares the active write slot for a fresh run on `(stage_id, car_id)`.
    pub fn begin_run(&mut self, stage_id: u16, car_id: u16) {
        let slot = &mut self.slots[self.active_write_idx];
        slot.payload.clear();
        slot.stage_id = stage_id;
        slot.car_id = car_id;
        slot.finish_time_s = 0.0;
        self.recording_stopped = false;
    }

    /// Appends raw encoded pose bytes into the active write slot up to
    /// `LIVE_GHOST_SLOT_CAPACITY_BYTES - 4` (reserving 4 bytes for the `0x0000_0000` sentinel).
    pub fn append_write_bytes(&mut self, bytes: &[u8]) -> bool {
        if self.recording_stopped {
            return false;
        }
        let slot = &mut self.slots[self.active_write_idx];
        let cap = LIVE_GHOST_SLOT_CAPACITY_BYTES - 4;
        if slot.payload.len().saturating_add(bytes.len()) > cap {
            return false;
        }
        slot.payload.extend_from_slice(bytes);
        true
    }

    /// Encodes `samples` via retail `.gho` RLE chunks into the active write slot.
    pub fn record_samples(&mut self, samples: &[GhoPoseSample]) -> bool {
        let raw = encode_gho_payload(samples);
        self.append_write_bytes(&raw)
    }

    /// Returns `Some((stage_id, car_id))` when the playback half (`active_write_idx ^ 1`) holds a
    /// committed ghost (`stage_id != 0xFFFF && car_id != 0xFFFF`) (`RBR!0x00492b10`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00492b10
    #[must_use]
    pub fn has_active_ghost(&self) -> Option<(u16, u16)> {
        let pb = &self.slots[self.active_write_idx ^ 1];
        if pb.stage_id != u16::MAX && pb.car_id != u16::MAX {
            Some((pb.stage_id, pb.car_id))
        } else {
            None
        }
    }

    /// Finalizes the active write slot on stage end (`RBR!0x00492ca0`,
    /// `CGhostCar::CommitEndRaceGhost`):
    /// - Appends the 4-byte `0x0000_0000` terminator once (`recording_stopped == false`).
    /// - Records `finish_time_s` in the write slot metadata.
    /// - If `!is_dnf` AND (`write.stage_id != best.stage_id` OR `best.stage_id == 0xFFFF` OR
    ///   `finish_time_s < best.finish_time_s`), swaps `active_write_idx ^= 1` so the new fastest
    ///   run becomes the playback ghost immediately, returning `true`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00492ca0
    pub fn commit_end_race(&mut self, finish_time_s: f32, is_dnf: bool) -> bool {
        if self.recording_stopped {
            return false;
        }
        let write_idx = self.active_write_idx;
        let pb_idx = write_idx ^ 1;
        if self.slots[write_idx].payload.len() + 4 <= LIVE_GHOST_SLOT_CAPACITY_BYTES {
            self.slots[write_idx]
                .payload
                .extend_from_slice(&0u32.to_le_bytes());
        }
        self.slots[write_idx].finish_time_s = finish_time_s;
        self.recording_stopped = true;

        let write_stage = self.slots[write_idx].stage_id;
        let write_car = self.slots[write_idx].car_id;
        let best_stage = self.slots[pb_idx].stage_id;
        let best_time = self.slots[pb_idx].finish_time_s;
        let valid_write = write_stage != u16::MAX && write_car != u16::MAX;
        let should_promote = !is_dnf
            && valid_write
            && (best_stage == u16::MAX || write_stage != best_stage || finish_time_s < best_time);
        if should_promote {
            self.active_write_idx ^= 1;
        }
        should_promote
    }

    /// Returns the active playback slot slice `(payload, stage_id, car_id, finish_time_s)`
    /// (`RBR!0x00492d60`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00492d60
    #[must_use]
    pub fn active_playback_slice(&self) -> Option<(&[u8], u16, u16, f32)> {
        let pb = &self.slots[self.active_write_idx ^ 1];
        if pb.stage_id != u16::MAX && pb.car_id != u16::MAX {
            Some((pb.payload.as_slice(), pb.stage_id, pb.car_id, pb.finish_time_s))
        } else {
            None
        }
    }

    /// Decodes the currently promoted playback ghost into a [`GhoGhostFile`].
    #[must_use]
    pub fn decode_active_ghost(&self) -> Option<GhoGhostFile> {
        let (payload, stage_id, car_id, _) = self.active_playback_slice()?;
        let samples = decode_gho_payload(payload).ok()?;
        Some(GhoGhostFile {
            stage_id: u32::from(stage_id),
            car_slot: car_id,
            version: 2,
            is_ghc: false,
            ghc_meta: None,
            samples,
        })
    }

    /// Serializes the active playback ghost as an authentic 56-byte `GHST` `.ghc` buffer with
    /// `rbr_replay_crc32` (`RBR!0x00492eb0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00492eb0
    #[must_use]
    pub fn encode_active_ghc(&self, meta: &GhcHeaderMeta) -> Option<Vec<u8>> {
        let (payload, _, _, _) = self.active_playback_slice()?;
        Some(encode_ghc_with_raw_payload(meta, payload))
    }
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

/// One-shot control flag bitmask in `CSigQuantizedCarControl::byte[0]` (`RBR!0x0048d130`, `0x00537a80`, `0x004e91f0`).
pub const RPL_FLAG_SHIFT_UP: u8 = 0x01;
pub const RPL_FLAG_SHIFT_DOWN: u8 = 0x02;
pub const RPL_FLAG_DIRECT_GEAR: u8 = 0x04;
pub const RPL_FLAG_CALL_FOR_HELP: u8 = 0x20;
pub const RPL_FLAG_RESPAWN: u8 = 0x40;

/// Exact decoded 9-byte RBR `CSigQuantizedCarControl` control snapshot (`RBR!0x0048c910` encoder /
/// `RBR!0x0048d130` decoder / `RBR!0x004e91f0` + `0x00537f20` + `0x00537a80` + `0x00505970` consumers).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RplControlFrame {
    /// Steering axis `[-1.0, +1.0]` in retail RBR polarity (`-1.0 = full left, +1.0 = full right`;
    /// `byte[3]` signed `i8` / `127.5`, `RBR!0x0048d139` / `0x004e926c`).
    pub steer: f32,
    /// Throttle pedal `[0.0, 1.0]` (`byte[4]` unsigned `u8` / `255.0`).
    pub throttle: f32,
    /// Foot brake pedal `[0.0, 1.0]` (`byte[5]` unsigned `u8` / `255.0`).
    pub brake: f32,
    /// Handbrake `[0.0, 1.0]` (`byte[6]` unsigned `u8` / `255.0`).
    pub handbrake: f32,
    /// Clutch pedal `[0.0, 1.0]` (`byte[7]` unsigned `u8` / `255.0`).
    pub clutch: f32,
    /// One-shot event flags (`byte[0]`: `RPL_FLAG_*`).
    pub flags: u8,
    /// Auxiliary drivetrain/control flags (`byte[1]`, bit 0 forwarded to `CSigCarControl+0x1c`).
    pub aux_flags: u8,
    /// Miscellaneous control byte (`byte[2]`).
    pub misc_byte: u8,
    /// Direct H-shifter target gear (`byte[8]`, active when `flags & RPL_FLAG_DIRECT_GEAR != 0`).
    pub direct_gear: u8,
}

impl RplControlFrame {
    /// Quantizes continuous driver controls into RBR's exact 9-byte `CSigQuantizedCarControl`
    /// packet layout (`RBR!0x0048c910`: `CCarControlQuantizer::OnCarControlFiltered`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048c910
    #[must_use]
    pub fn quantize(&self) -> [u8; 9] {
        // Exact x86 SSE sequence at 0x0048c916..0x0048c939:
        //   (steer + 1.0) * 127.5 - 128.0 -> cvttss2si (truncate toward zero) -> i8.
        let steer_i = (((self.steer.clamp(-1.0, 1.0) + 1.0) * 127.5 - 128.0) as i32)
            .clamp(-128, 127) as i8;
        let q_u8 = |v: f32| -> u8 { ((v.clamp(0.0, 1.0) * 255.0 + 0.5) as i32).clamp(0, 255) as u8 };
        [
            self.flags,
            self.aux_flags,
            self.misc_byte,
            steer_i as u8,
            q_u8(self.throttle),
            q_u8(self.brake),
            q_u8(self.handbrake),
            q_u8(self.clutch),
            self.direct_gear,
        ]
    }

    /// Decodes RBR's 9-byte `CSigQuantizedCarControl` packet back into floating-point controls
    /// (`RBR!0x0048d130`: `CCarControlQuantizer::OnQuantizedCarControl`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0048d130, rbr_sse_non4gb:0x00537f20, rbr_sse_non4gb:0x00537a80
    #[must_use]
    pub fn from_quantized(b: [u8; 9]) -> Self {
        const INV_127_5: f32 = 1.0 / 127.5; // 0x0072ba80 = 0.007843138
        const INV_255: f32 = 1.0 / 255.0; // 0x0072ba84 = 0.003921569
        Self {
            steer: (f32::from(b[3] as i8) * INV_127_5).clamp(-1.0, 1.0),
            throttle: f32::from(b[4]) * INV_255,
            brake: f32::from(b[5]) * INV_255,
            handbrake: f32::from(b[6]) * INV_255,
            clutch: f32::from(b[7]) * INV_255,
            flags: b[0],
            aux_flags: b[1],
            misc_byte: b[2],
            direct_gear: b[8],
        }
    }

    #[must_use]
    pub const fn shift_up(&self) -> bool {
        (self.flags & RPL_FLAG_SHIFT_UP) != 0
    }

    #[must_use]
    pub const fn shift_down(&self) -> bool {
        (self.flags & RPL_FLAG_SHIFT_DOWN) != 0
    }

    #[must_use]
    pub const fn direct_gear_select(&self) -> Option<u8> {
        if (self.flags & RPL_FLAG_DIRECT_GEAR) != 0 {
            Some(self.direct_gear)
        } else {
            None
        }
    }

    #[must_use]
    pub const fn call_for_help(&self) -> bool {
        (self.flags & RPL_FLAG_CALL_FOR_HELP) != 0
    }

    #[must_use]
    pub const fn respawn(&self) -> bool {
        (self.flags & RPL_FLAG_RESPAWN) != 0
    }
}

/// Computes RBR's 1-byte replay state verification CRC8 over a 12-byte car position vector
/// (`RBR!0x00499ff0` -> `FUN_00490c00(this + 0x18b8e0, 0xc)`).
///
/// Provenance: rbr_sse_non4gb:0x00490c00, rbr_sse_non4gb:0x00499ff0
#[must_use]
pub fn rbr_state_crc8(pos_xyz: [f32; 3]) -> u8 {
    let mut bytes = [0u8; 12];
    bytes[0..4].copy_from_slice(&pos_xyz[0].to_le_bytes());
    bytes[4..8].copy_from_slice(&pos_xyz[1].to_le_bytes());
    bytes[8..12].copy_from_slice(&pos_xyz[2].to_le_bytes());
    (rbr_replay_crc32(&bytes) & 0xff) as u8
}

/// One 12-byte RLE control input packet inside an RBR `.rpl` replay (`RBR!0x00499ff0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RplInputPacket {
    pub repeat_count: u16,
    pub state_crc8: u8,
    /// Packed 9-byte RBR `CSigQuantizedCarControl` snapshot (`flags, aux, misc, steer, throttle, brake, handbrake, clutch, direct_gear`).
    pub inputs: [u8; 9],
}

impl RplInputPacket {
    /// Decodes this packet's 9-byte `CSigQuantizedCarControl` payload into floating-point controls.
    #[must_use]
    pub fn decode_controls(&self) -> RplControlFrame {
        RplControlFrame::from_quantized(self.inputs)
    }

    /// Packs a control snapshot into a 12-byte RLE packet.
    #[must_use]
    pub fn from_controls(ctrl: RplControlFrame, repeat_count: u16, state_crc8: u8) -> Self {
        Self {
            repeat_count,
            state_crc8,
            inputs: ctrl.quantize(),
        }
    }
}

/// Run-length encoder for deterministic `.rpl` input streams matching `RBR!0x00499ff0`
/// (`CReplayManager::RecordInputTick`) and `RBR!0x00499490` (9-byte equality check).
#[derive(Debug, Clone, Default)]
pub struct RplInputRecorder {
    packets: Vec<RplInputPacket>,
    total_frames: u32,
}

impl RplInputRecorder {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.packets.clear();
        self.total_frames = 0;
    }

    /// Records one fixed-timestep control snapshot and car position CRC8 (`RBR!0x00499ff0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00499ff0, rbr_sse_non4gb:0x00499490
    pub fn push_frame(&mut self, ctrl: RplControlFrame, car_pos_phys: [f32; 3]) {
        let q = ctrl.quantize();
        // Match `FUN_00499ff0`: coalesce identical consecutive 9-byte packets up to `u16::MAX`
        // (one-shot flags in byte 0 never merge across adjacent ticks if cleared between ticks).
        if let Some(last) = self.packets.last_mut()
            && last.inputs == q
            && last.repeat_count < u16::MAX
            && ctrl.flags == 0
        {
            last.repeat_count += 1;
        } else {
            self.packets.push(RplInputPacket {
                repeat_count: 1,
                state_crc8: rbr_state_crc8(car_pos_phys),
                inputs: q,
            });
        }
        self.total_frames = self.total_frames.saturating_add(1);
    }

    #[must_use]
    pub fn total_frames(&self) -> u32 {
        self.total_frames
    }

    #[must_use]
    pub fn packet_count(&self) -> usize {
        self.packets.len()
    }

    /// Finalizes the recorded RLE packets into an authentic v8 [`RplReplayFile`].
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn finish(
        &self,
        name: impl Into<String>,
        stage_id: u32,
        car_slot: u32,
        weather_mode: u32,
        surface_mode: u32,
        input_hz: u32,
        embedded_setup_lsp: Option<String>,
    ) -> RplReplayFile {
        let hz = input_hz.clamp(1, 10_000);
        // Preserve legacy `30..=600` tag in `metadata_words[4]` while avoiding collisions with
        // native `RainAmount` (`f32`) or small stock values outside `30..=600`; the exact rate
        // in `1..=10_000` Hz is stored unambiguously in the `RBRX` v2 extension trailer.
        let legacy_tag = if (30..=600).contains(&hz) { hz } else { 0 };
        let metadata_words = [0, 0, 0, 0, legacy_tag, 0];
        RplReplayFile {
            checksum: 0,
            declared_size: 0,
            version: 8,
            name: name.into(),
            stage_id,
            car_slot,
            weather_mode,
            surface_mode,
            metadata_words,
            total_frames: self.total_frames,
            packets: self.packets.clone(),
            has_damage_block: true,
            damage_snapshot: Some(RplDamageSnapshot::default()),
            replay_info: [0.0; 6],
            embedded_setup_lsp,
            mr_replay_trailer: None,
            wet_water_override: None,
            input_hz_override: (!(30..=600).contains(&hz)).then_some(hz),
        }
    }
}

const RBRX_MAGIC: &[u8; 4] = b"RBRX";

/// Retail RBR `CEngineDamage` binary sub-block inside `HGMD`/`GMDC` #1 (112 bytes = 28 DWORDs,
/// `RBR!0x0050c410` writer / `0x0050cbe0` reader).
///
/// Provenance: rbr_sse_non4gb:0x0050c410, rbr_sse_non4gb:0x0050cbe0
#[derive(Debug, Clone, PartialEq)]
pub struct RplEngineDamage {
    /// 4 cylinders × 4 `f32` in wire order `[+0x14, +0x0c (head gasket), +0x10, +0x08 (cylinder_damage)]`.
    /// Pristine: `[0.0, 0.0, 1.0, 0.0]` per cylinder.
    pub cylinders: [[f32; 4]; 4],
    /// Sump oil level / block health (`+0x58`, pristine `1.0`).
    pub oil_level: f32,
    /// `COilPumpDamage` / oil pump health (`+0x5c`, pristine `1.0`).
    pub oil_pump_health: f32,
    /// `COilCoolerDamage` / oil sump damage (`+0x60`, pristine `0.0`).
    pub oil_cooler_damage: f32,
    /// Coolant / radiator reserve (`+0x50`, pristine `1.0`).
    pub coolant_level: f32,
    /// `CEngineRadiatorDamage` (`+0x54`, pristine `0.0`).
    pub radiator_damage: f32,
    /// Engine auxiliary health (`+0x4c`, pristine `1.0`).
    pub aux_health: f32,
    /// `CWaterPumpDamage` intact flag (`+0x48`, pristine `1`).
    pub water_pump_intact: u32,
    /// `CTurboHosingDamage` / intercooler damage (`+0x64`, pristine `0.0`).
    pub turbo_hosing_damage: f32,
    /// Auxiliary turbo float (`+0x68`, pristine `0.0`).
    pub turbo_aux: f32,
    /// `CTurboDamage` oil-leak / wear (`+0x70`, pristine `0.0`).
    pub turbo_oil_damage: f32,
    /// `CTurboDamage` boost damage (`+0x6c`, pristine `0.0`).
    pub turbo_boost_damage: f32,
    /// Engine alive flag (`+0x74`, pristine `1`; zeroed on catastrophic kill `RBR!0x004ef6a6`).
    pub engine_alive: u32,
}

impl Default for RplEngineDamage {
    fn default() -> Self {
        Self {
            cylinders: [[0.0, 0.0, 1.0, 0.0]; 4],
            oil_level: 1.0,
            oil_pump_health: 1.0,
            oil_cooler_damage: 0.0,
            coolant_level: 1.0,
            radiator_damage: 0.0,
            aux_health: 1.0,
            water_pump_intact: 1,
            turbo_hosing_damage: 0.0,
            turbo_aux: 0.0,
            turbo_oil_damage: 0.0,
            turbo_boost_damage: 0.0,
            engine_alive: 1,
        }
    }
}

impl RplEngineDamage {
    #[must_use]
    pub fn is_pristine(&self) -> bool {
        self.cylinders.iter().all(|c| {
            c[0].abs() < 1e-6
                && c[1].abs() < 1e-6
                && (c[2] - 1.0).abs() < 1e-6
                && c[3].abs() < 1e-6
        }) && (self.oil_level - 1.0).abs() < 1e-6
            && (self.oil_pump_health - 1.0).abs() < 1e-6
            && self.oil_cooler_damage.abs() < 1e-6
            && (self.coolant_level - 1.0).abs() < 1e-6
            && self.radiator_damage.abs() < 1e-6
            && (self.aux_health - 1.0).abs() < 1e-6
            && self.water_pump_intact != 0
            && self.turbo_hosing_damage.abs() < 1e-6
            && self.turbo_aux.abs() < 1e-6
            && self.turbo_oil_damage.abs() < 1e-6
            && self.turbo_boost_damage.abs() < 1e-6
            && self.engine_alive != 0
    }
}

/// Retail RBR drivetrain, brakes, differentials, battery, and hydraulics binary sub-block inside
/// `HGMD`/`GMDC` #3 (140 bytes = 35 DWORDs, `RBR!0x00502d20` writer / `0x00503610` reader).
///
/// Provenance: rbr_sse_non4gb:0x00502d20, rbr_sse_non4gb:0x00503610
#[derive(Debug, Clone, PartialEq)]
pub struct RplDrivetrainDamage {
    /// 10 gear health floats (`CGearboxDamage`, `+0x48..+0x6c`, pristine `1.0`).
    pub gear_health: [f32; 10],
    /// 4 corners `[LF, RF, LB, RB]` × `[brake_status (0=ok), caliper_intact (1), driveshaft_intact (1)]`.
    pub corner_brakes_shafts: [[u32; 3]; 4],
    /// 3 differentials `[Front, Center, Rear]` × `(intact_flag, health)` (pristine `(1, 1.0)`).
    pub diffs: [(u32, f32); 3],
    /// `CGearActuatorDamage` intact flag (`+0x78`, pristine `1`).
    pub gear_actuator_intact: u32,
    /// `CStarterDamage` intact flag (`+0x7c`, pristine `1`).
    pub starter_intact: u32,
    /// `CBrakeCircuitDamage` intact flag (`+0x80`, pristine `1`).
    pub brake_circuit_intact: u32,
    /// `CClutchDamage` health (`+0x84`, pristine `1.0`).
    pub clutch_health: f32,
    /// Gearbox oil / multiplier health (`+0x88`, pristine `1.0`).
    pub gearbox_oil_health: f32,
    /// `CBatteryDamage` health (`+0x8c`, pristine `1.0`).
    pub battery_health: f32,
    /// `CHydraulicsDamage` intact flag (`+0x90`, pristine `1`).
    pub hydraulics_intact: u32,
}

impl Default for RplDrivetrainDamage {
    fn default() -> Self {
        Self {
            gear_health: [1.0; 10],
            corner_brakes_shafts: [[0, 1, 1]; 4],
            diffs: [(1, 1.0); 3],
            gear_actuator_intact: 1,
            starter_intact: 1,
            brake_circuit_intact: 1,
            clutch_health: 1.0,
            gearbox_oil_health: 1.0,
            battery_health: 1.0,
            hydraulics_intact: 1,
        }
    }
}

impl RplDrivetrainDamage {
    #[must_use]
    pub fn is_pristine(&self) -> bool {
        self.gear_health.iter().all(|&g| (g - 1.0).abs() < 1e-6)
            && self
                .corner_brakes_shafts
                .iter()
                .all(|&c| c == [0, 1, 1])
            && self
                .diffs
                .iter()
                .all(|&(intact, h)| intact != 0 && (h - 1.0).abs() < 1e-6)
            && self.gear_actuator_intact != 0
            && self.starter_intact != 0
            && self.brake_circuit_intact != 0
            && (self.clutch_health - 1.0).abs() < 1e-6
            && (self.gearbox_oil_health - 1.0).abs() < 1e-6
            && (self.battery_health - 1.0).abs() < 1e-6
            && self.hydraulics_intact != 0
    }
}

/// Complete byte-exact retail 1,996-byte `HGMD` v3 replay damage snapshot (`RBR!0x00567930` writer
/// / `0x00567b90` reader wrapping `CCarDamageHandler::WriteBinary` `0x004edfe0` / `ReadBinary`
/// `0x004eee00` plus the 6 `CGameflow` snapshot DWORDs).
///
/// Provenance: rbr_sse_non4gb:0x00567930, rbr_sse_non4gb:0x00567b90, rbr_sse_non4gb:0x004edfe0, rbr_sse_non4gb:0x004eee00
#[derive(Debug, Clone, PartialEq)]
pub struct RplDamageSnapshot {
    /// Format version (`3`, strictly checked by `0x00567bd0`).
    pub version: u32,
    /// 64 body deformation zones (`[sensitivity, deform_01, aux2, aux3]`; pristine `[0.0005, 0.0, 0.0, 0.0]`).
    pub zones: [[f32; 4]; 64],
    /// Engine / cooling / lubrication / turbo damage (`GMDC` #1).
    pub engine: RplEngineDamage,
    /// Per-corner tyre damage (`[LF, RF, LB, RB]`, 8 floats each; `0x00531820`/`0x00531a70`).
    pub tyres: [[f32; 8]; 4],
    /// Per-corner wheel & suspension damage (`[LF, RF, LB, RB]`, 13 floats each; `0x0053b0a0`/`0x0053b460`).
    /// Wire order: `[top_mount, top_mount_side, steering_rod, control_arm, hub_damage, wheel_axial..]`
    pub wheels: [[f32; 13]; 4],
    /// Per-corner shock absorber fade (`[LF, RF, LB, RB]`; `0x0052d970`/`0x0052d9c0`).
    pub shocks: [f32; 4],
    /// 4 hinged panels (`[DoorLeft, DoorRight, Bonnet, Exhaust]`), each `[attached, lock, spring]`
    /// (`0x0051cd70`/`0x0051ce40`; pristine `[1, 1, 1]`).
    pub hinged_panels: [[u32; 3]; 4],
    /// 4 mounted panels (`[FrontBumper, RearBumper, RearWing, Unused]`; `0x00521650`/`0x00521690`;
    /// `0` = attached, `1` = loose/damaged, `2` = detached).
    pub mounted_panels: [u32; 4],
    /// 9 windshield segment intact flags (`CWindshieldDamage`; pristine `1`, `0` = cracked/broken).
    pub windshield: [u32; 9],
    /// Drivetrain, brakes, diffs, battery, and hydraulics (`GMDC` #3).
    pub drivetrain: RplDrivetrainDamage,
    /// 48 lamp intact flags (`0x004f1a00`/`0x004f1cd0`; pristine `1`, `0` = broken).
    pub lights: [u32; 48],
    /// `CElectricalDamage` intact flag (`+0x3c00`; pristine `1`).
    pub electrical_intact: u32,
    /// Damage scale (`0.0 / 0.2 / 0.7 / 1.0` per `RBR!0x004ebfb0`).
    pub damage_scale: f32,
    /// `CCarDamageHandler` RNG seed (`+0x3de8`, pristine `1`).
    pub damage_rng_seed: u32,
    /// Damage difficulty enum (`0` = Off, `1` = Safe, `2` = Reduced, `3` = Realistic).
    pub damage_difficulty: u32,
    /// `CGameflow+0x17838` active tyre compound index.
    pub active_tyre_compound: u32,
    /// `CGameflow+0x17834 + slot` tyre compound index.
    pub slot_tyre_compound: u32,
    /// `CGameflow+0x1783c` stage-start RNG seed (`time(NULL)`).
    pub gameflow_rng_seed: u32,
    /// `CGameflow+0x17850..+0x17858` game mode & replay flags (pristine `[1, 1, 0]`).
    pub gameflow_flags: [u32; 3],
}

impl Default for RplDamageSnapshot {
    fn default() -> Self {
        Self {
            version: 3,
            zones: [[0.0005, 0.0, 0.0, 0.0]; 64],
            engine: RplEngineDamage::default(),
            tyres: [[0.0; 8]; 4],
            wheels: [[0.0; 13]; 4],
            shocks: [0.0; 4],
            hinged_panels: [[1, 1, 1]; 4],
            mounted_panels: [0; 4],
            windshield: [1; 9],
            drivetrain: RplDrivetrainDamage::default(),
            lights: [1; 48],
            electrical_intact: 1,
            damage_scale: 1.0,
            damage_rng_seed: 1,
            damage_difficulty: 3,
            active_tyre_compound: 0,
            slot_tyre_compound: 0,
            gameflow_rng_seed: 0,
            gameflow_flags: [1, 1, 0],
        }
    }
}

impl RplDamageSnapshot {
    /// Parses a full 1,996-byte retail `HGMD` v3 replay damage snapshot (`RBR!0x00567b90` +
    /// `0x004eee00`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00567b90, rbr_sse_non4gb:0x004eee00
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < RPL_HGMD_SIZE {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: RPL_HGMD_SIZE,
                available: data.len(),
            });
        }
        let mut r = Reader::new(&data[..RPL_HGMD_SIZE]);
        let magic = r.read_bytes(4)?;
        if magic != DMGH_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "HGMD",
                actual: format!("{magic:02x?}"),
            });
        }
        let version = r.read_u32()?;
        if version != 3 {
            return Err(FormatError::UnsupportedVersion {
                format: "rpl_hgmd",
                version,
            });
        }
        let num_zones_1 = r.read_u32()?;
        let num_zones_2 = r.read_u32()?;
        if num_zones_1 != 64 || num_zones_2 != 64 {
            return Err(FormatError::InvalidData {
                context: "rpl_hgmd",
                detail: format!(
                    "expected 64/64 deformation zones, got {num_zones_1}/{num_zones_2}"
                ),
            });
        }
        let mut zones = [[0.0f32; 4]; 64];
        for zone in &mut zones {
            for v in zone {
                *v = r.read_f32()?;
            }
        }
        let gmdc1 = r.read_bytes(4)?;
        if gmdc1 != GMDC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "GMDC (#1)",
                actual: format!("{gmdc1:02x?}"),
            });
        }
        let mut cylinders = [[0.0f32; 4]; 4];
        for cyl in &mut cylinders {
            for v in cyl {
                *v = r.read_f32()?;
            }
        }
        let engine = RplEngineDamage {
            cylinders,
            oil_level: r.read_f32()?,
            oil_pump_health: r.read_f32()?,
            oil_cooler_damage: r.read_f32()?,
            coolant_level: r.read_f32()?,
            radiator_damage: r.read_f32()?,
            aux_health: r.read_f32()?,
            water_pump_intact: r.read_u32()?,
            turbo_hosing_damage: r.read_f32()?,
            turbo_aux: r.read_f32()?,
            turbo_oil_damage: r.read_f32()?,
            turbo_boost_damage: r.read_f32()?,
            engine_alive: r.read_u32()?,
        };
        let mut tyres = [[0.0f32; 8]; 4];
        for corner in &mut tyres {
            for v in corner {
                *v = r.read_f32()?;
            }
        }
        let mut wheels = [[0.0f32; 13]; 4];
        for corner in &mut wheels {
            for v in corner {
                *v = r.read_f32()?;
            }
        }
        let mut shocks = [0.0f32; 4];
        for s in &mut shocks {
            *s = r.read_f32()?;
        }
        let gmdc2 = r.read_bytes(4)?;
        if gmdc2 != GMDC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "GMDC (#2)",
                actual: format!("{gmdc2:02x?}"),
            });
        }
        let mut hinged_panels = [[0u32; 3]; 4];
        for panel in &mut hinged_panels {
            for v in panel {
                *v = r.read_u32()?;
            }
        }
        let mut mounted_panels = [0u32; 4];
        for v in &mut mounted_panels {
            *v = r.read_u32()?;
        }
        let mut windshield = [0u32; 9];
        for v in &mut windshield {
            *v = r.read_u32()?;
        }
        let gmdc3 = r.read_bytes(4)?;
        if gmdc3 != GMDC_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "GMDC (#3)",
                actual: format!("{gmdc3:02x?}"),
            });
        }
        let mut gear_health = [0.0f32; 10];
        for v in &mut gear_health {
            *v = r.read_f32()?;
        }
        let mut corner_brakes_shafts = [[0u32; 3]; 4];
        for corner in &mut corner_brakes_shafts {
            for v in corner {
                *v = r.read_u32()?;
            }
        }
        let mut diffs = [(0u32, 0.0f32); 3];
        for diff in &mut diffs {
            let intact = r.read_u32()?;
            let health = r.read_f32()?;
            *diff = (intact, health);
        }
        let drivetrain = RplDrivetrainDamage {
            gear_health,
            corner_brakes_shafts,
            diffs,
            gear_actuator_intact: r.read_u32()?,
            starter_intact: r.read_u32()?,
            brake_circuit_intact: r.read_u32()?,
            clutch_health: r.read_f32()?,
            gearbox_oil_health: r.read_f32()?,
            battery_health: r.read_f32()?,
            hydraulics_intact: r.read_u32()?,
        };
        let mut lights = [0u32; 48];
        for v in &mut lights {
            *v = r.read_u32()?;
        }
        let electrical_intact = r.read_u32()?;
        let damage_scale = r.read_f32()?;
        let damage_rng_seed = r.read_u32()?;
        let damage_difficulty = r.read_u32()?;
        let scoe = r.read_bytes(4)?;
        if scoe != SCOE_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "SCOE",
                actual: format!("{scoe:02x?}"),
            });
        }
        let active_tyre_compound = r.read_u32()?;
        let slot_tyre_compound = r.read_u32()?;
        let gameflow_rng_seed = r.read_u32()?;
        let gameflow_flags = [r.read_u32()?, r.read_u32()?, r.read_u32()?];
        let closing = r.read_bytes(4)?;
        if closing != DMGH_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "closing HGMD",
                actual: format!("{closing:02x?}"),
            });
        }
        debug_assert_eq!(r.pos(), RPL_HGMD_SIZE);
        Ok(Self {
            version,
            zones,
            engine,
            tyres,
            wheels,
            shocks,
            hinged_panels,
            mounted_panels,
            windshield,
            drivetrain,
            lights,
            electrical_intact,
            damage_scale,
            damage_rng_seed,
            damage_difficulty,
            active_tyre_compound,
            slot_tyre_compound,
            gameflow_rng_seed,
            gameflow_flags,
        })
    }

    /// Encodes this snapshot into the exact 1,996-byte retail `HGMD` v3 wire layout
    /// (`RBR!0x00567930` + `0x004edfe0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x00567930, rbr_sse_non4gb:0x004edfe0
    #[must_use]
    pub fn encode(&self) -> [u8; RPL_HGMD_SIZE] {
        struct Writer<'a> {
            out: &'a mut [u8; RPL_HGMD_SIZE],
            pos: usize,
        }
        impl Writer<'_> {
            fn bytes(&mut self, b: &[u8]) {
                self.out[self.pos..self.pos + b.len()].copy_from_slice(b);
                self.pos += b.len();
            }
            fn u32(&mut self, v: u32) {
                self.bytes(&v.to_le_bytes());
            }
            fn f32(&mut self, v: f32) {
                self.bytes(&v.to_le_bytes());
            }
        }
        let mut out = [0u8; RPL_HGMD_SIZE];
        let mut w = Writer {
            out: &mut out,
            pos: 0,
        };

        w.bytes(DMGH_MAGIC);
        w.u32(if self.version == 0 { 3 } else { self.version });
        w.u32(64);
        w.u32(64);
        for zone in &self.zones {
            for &v in zone {
                w.f32(v);
            }
        }
        w.bytes(GMDC_MAGIC);
        for cyl in &self.engine.cylinders {
            for &v in cyl {
                w.f32(v);
            }
        }
        w.f32(self.engine.oil_level);
        w.f32(self.engine.oil_pump_health);
        w.f32(self.engine.oil_cooler_damage);
        w.f32(self.engine.coolant_level);
        w.f32(self.engine.radiator_damage);
        w.f32(self.engine.aux_health);
        w.u32(self.engine.water_pump_intact);
        w.f32(self.engine.turbo_hosing_damage);
        w.f32(self.engine.turbo_aux);
        w.f32(self.engine.turbo_oil_damage);
        w.f32(self.engine.turbo_boost_damage);
        w.u32(self.engine.engine_alive);

        for corner in &self.tyres {
            for &v in corner {
                w.f32(v);
            }
        }
        for corner in &self.wheels {
            for &v in corner {
                w.f32(v);
            }
        }
        for &s in &self.shocks {
            w.f32(s);
        }
        w.bytes(GMDC_MAGIC);
        for panel in &self.hinged_panels {
            for &v in panel {
                w.u32(v);
            }
        }
        for &v in &self.mounted_panels {
            w.u32(v);
        }
        for &v in &self.windshield {
            w.u32(v);
        }
        w.bytes(GMDC_MAGIC);
        for &v in &self.drivetrain.gear_health {
            w.f32(v);
        }
        for corner in &self.drivetrain.corner_brakes_shafts {
            for &v in corner {
                w.u32(v);
            }
        }
        for &(intact, health) in &self.drivetrain.diffs {
            w.u32(intact);
            w.f32(health);
        }
        w.u32(self.drivetrain.gear_actuator_intact);
        w.u32(self.drivetrain.starter_intact);
        w.u32(self.drivetrain.brake_circuit_intact);
        w.f32(self.drivetrain.clutch_health);
        w.f32(self.drivetrain.gearbox_oil_health);
        w.f32(self.drivetrain.battery_health);
        w.u32(self.drivetrain.hydraulics_intact);
        for &v in &self.lights {
            w.u32(v);
        }
        w.u32(self.electrical_intact);
        w.f32(self.damage_scale);
        w.u32(self.damage_rng_seed);
        w.u32(self.damage_difficulty);
        w.bytes(SCOE_MAGIC);
        w.u32(self.active_tyre_compound);
        w.u32(self.slot_tyre_compound);
        w.u32(self.gameflow_rng_seed);
        for &v in &self.gameflow_flags {
            w.u32(v);
        }
        w.bytes(DMGH_MAGIC);
        debug_assert_eq!(w.pos, RPL_HGMD_SIZE);
        out
    }

    /// Returns `true` when every mechanical, suspension, body-zone, panel, glass, and lighting
    /// channel in this snapshot is undamaged (ignoring session metadata such as RNG seeds or
    /// difficulty flags).
    #[must_use]
    pub fn is_pristine(&self) -> bool {
        self.zones
            .iter()
            .all(|z| z[1].abs() < 1e-6 && z[2].abs() < 1e-6 && z[3].abs() < 1e-6)
            && self.engine.is_pristine()
            && self
                .tyres
                .iter()
                .all(|c| c.iter().all(|&v| v.abs() < 1e-6))
            && self
                .wheels
                .iter()
                .all(|c| c.iter().all(|&v| v.abs() < 1e-6))
            && self.shocks.iter().all(|&v| v.abs() < 1e-6)
            && self.hinged_panels.iter().all(|&p| p == [1, 1, 1])
            && self.mounted_panels.iter().all(|&v| v == 0)
            && self.windshield.iter().all(|&v| v != 0)
            && self.drivetrain.is_pristine()
            && self.lights.iter().all(|&v| v != 0)
            && self.electrical_intact != 0
    }

    /// Peak plastic deformation across all 64 body zones (`zones[i][1]`).
    #[must_use]
    pub fn max_zone_deform(&self) -> f32 {
        self.zones
            .iter()
            .map(|z| if z[1].is_finite() { z[1].clamp(0.0, 1.0) } else { 0.0 })
            .fold(0.0f32, f32::max)
    }

    /// Number of detached body panels across the 3 mounted (`FrontBumper`, `RearBumper`,
    /// `RearWing`) and 4 hinged (`DoorLeft`, `DoorRight`, `Bonnet`, `Exhaust`) slots.
    #[must_use]
    pub fn detached_panel_count(&self) -> usize {
        let mounted = self.mounted_panels[..3]
            .iter()
            .filter(|&&v| v >= 2)
            .count();
        let hinged = self.hinged_panels.iter().filter(|p| p[0] == 0).count();
        mounted + hinged
    }
}

/// Item type tag for `CMrReplayBody` (`RBR!0x0060d820` / `0x0061a030`).
pub const MR_REPLAY_ITEM_BODY: u32 = 1;
/// Item type tag for `CMrReplayCar` (`RBR!0x00615ab0` / `0x0061a030`).
pub const MR_REPLAY_ITEM_CAR: u32 = 2;
/// Item type tag for `CMrReplayHingedBody` (`RBR!0x0061dce0` / `0x0061a030`).
pub const MR_REPLAY_ITEM_HINGED_BODY: u32 = 4;

/// Retail `CMrReplayStreamHandler` keyframe interpolation index & fraction (`RBR!0x0060cc90`).
///
/// Provenance: rbr_sse_non4gb:0x0060cc90
#[must_use]
pub fn mr_sample_interp_fraction(tick: u32, sample_step_ticks: u32) -> (usize, usize, f32) {
    let step = sample_step_ticks.max(1);
    let idx0 = (tick / step) as usize;
    let rem = tick % step;
    if rem == 0 {
        (idx0, idx0, 0.0)
    } else {
        (idx0, idx0 + 1, rem as f32 / step as f32)
    }
}

/// Retail `NMrReplay::SBodyState` (`32` bytes, 16-byte aligned; `RBR!0x0060d2b0`, `0x0060d470`).
/// Wire order verified at `0x0060d3c4..0x0060d3f7` & `0x0060d4a2`: `+0x00 = pos_xyzw`, `+0x10 = quat_xyzw`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrBodyState {
    pub pos_xyzw: [f32; 4],
    pub quat_xyzw: [f32; 4],
}

/// Retail `NMrReplay::SDriveData` (`12` bytes; `RBR!0x00615d00`, `0x006140fb`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrDriveData {
    pub engine_rpm_or_state: f32,
    pub field_384: f32,
    pub field_37c: f32,
}

/// Retail `NMrReplay::SSuspensionData` (`32` bytes; `RBR!0x0060dea0`, `0x00614090`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrSuspensionData {
    pub wheel_deflection: [f32; 4],
    pub spin_or_steer: [f32; 4],
}

/// Retail `NMrReplay::SHingeState` (`8` bytes; `RBR!0x0061e040`, `0x0061d94d`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrHingeState {
    pub tick: u32,
    pub angle_rad: f32,
}

/// Retail `SEvent<SDiscos<T>>` discontinuity record (`RBR!0x0060da70`, `0x00614bc0`, `0x0061d720`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrReplayDisco<T> {
    pub event_tick: u32,
    pub disco_tick: u32,
    pub before: T,
    pub after: T,
    pub active_flag: u32,
}

/// Retail `CMrReplayStreamHandler<T, Cap>` wire payload (`sample_step_ticks`, `samples`, `discontinuities`).
#[derive(Debug, Clone, PartialEq)]
pub struct MrReplayStream<T> {
    pub sample_step_ticks: u32,
    pub samples: Vec<T>,
    pub discontinuities: Vec<MrReplayDisco<T>>,
}

impl<T> Default for MrReplayStream<T> {
    fn default() -> Self {
        Self {
            sample_step_ticks: 1,
            samples: Vec::new(),
            discontinuities: Vec::new(),
        }
    }
}

/// Retail `SEvent<SGearChangeData>` (`20` bytes; `RBR!0x00613310`, `0x006144d0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrGearChangeEvent {
    pub tick: u32,
    pub gear_state0: u32,
    pub prev_gear: i32,
    pub shift_time_s: f32,
    pub next_gear: i32,
}

/// Retail `SEvent<SDeformBlock>` (`12` bytes; `RBR!0x00615f00`, `0x00618e70`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MrDeformBlockEvent {
    pub tick: u32,
    /// Block ID in `0..=15` addressing a 2×2 tile in the 64-zone (`8×8`) deformation grid.
    pub block_idx: u8,
    /// Quantized deformation values (`0..=255`, dequantized via `* (1.0 / 255.0)`).
    pub zones_u8: [u8; 4],
}

impl MrDeformBlockEvent {
    /// Returns the 4 body-zone indices `[base, base+1, base+8, base+9]` mapped by `RBR!0x00618e70`.
    ///
    /// Provenance: rbr_sse_non4gb:0x00618e70
    #[must_use]
    pub const fn zone_indices(&self) -> [usize; 4] {
        let id = (self.block_idx & 0x0F) as usize;
        let base = 2 * (id & 3) + 16 * (id >> 2);
        [base, base + 1, base + 8, base + 9]
    }

    /// Dequantizes the 4 zone deformation bytes using retail constant `1.0 / 255.0` (`0x0072ba84`).
    #[must_use]
    pub fn dequantize(&self) -> [f32; 4] {
        const INV_255: f32 = 1.0 / 255.0;
        [
            f32::from(self.zones_u8[0]) * INV_255,
            f32::from(self.zones_u8[1]) * INV_255,
            f32::from(self.zones_u8[2]) * INV_255,
            f32::from(self.zones_u8[3]) * INV_255,
        ]
    }
}

/// Retail `SEvent<CSigCarDamage>` (`96` bytes, 16-byte aligned; `RBR!0x00618ba0`, `0x00618061`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MrCarDamageSignalEvent {
    pub tick: u32,
    pub payload: [u8; 80],
}

/// Retail `SEvent<SWheelDamage>` (`28` bytes; `RBR!0x00618d49`, `0x006180e0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MrWheelDamageEvent {
    pub tick: u32,
    pub wheel_idx: u8,
    pub values: [f32; 5],
}

/// Retail `SEvent<EHingeStatus>` (`8` bytes; `RBR!0x0061d8fc`, `0x0061e08a`).
/// `status`: `0` = closed, `1` = hinged/swinging, `2` = detached free body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MrHingeStatusEvent {
    pub tick: u32,
    pub status: u32,
}

/// Retail `CMrReplayBody` (`item_type == 1`, writer `0x0060cab0`, reader `0x0060dcb0`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MrReplayBody {
    pub item_id: u32,
    pub flags_or_meta: u32,
    pub inactive_flag: u32,
    pub body_stream: MrReplayStream<MrBodyState>,
}

/// Retail `CMrReplayCar` (`item_type == 2`, writer `0x00613fa0`, reader `0x00615c70`).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MrReplayCar {
    pub base: MrReplayBody,
    pub drive_stream: MrReplayStream<MrDriveData>,
    pub suspension_stream: MrReplayStream<MrSuspensionData>,
    pub gear_events: Vec<MrGearChangeEvent>,
    pub deform_blocks: Vec<MrDeformBlockEvent>,
    pub car_damage_signals: Vec<MrCarDamageSignalEvent>,
    pub wheel_damages: Vec<MrWheelDamageEvent>,
}

/// Retail `CMrReplayHingedBody` (`item_type == 4`, writer `0x0061d0d0`, reader `0x0061dff0`).
/// Wire order is strictly `hinge_stream`, `hinge_status_events`, then `base`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MrReplayHingedBody {
    pub hinge_stream: MrReplayStream<MrHingeState>,
    pub hinge_status_events: Vec<MrHingeStatusEvent>,
    pub base: MrReplayBody,
}

/// Typed `NMrReplay` item payload (`item_type` `1`, `2`, or `4`).
#[derive(Debug, Clone, PartialEq)]
pub enum MrReplayItem {
    Body { dir_id: u32, body: MrReplayBody },
    Car { dir_id: u32, car: MrReplayCar },
    HingedBody { dir_id: u32, hinged: MrReplayHingedBody },
}

impl MrReplayItem {
    #[must_use]
    pub const fn item_type(&self) -> u32 {
        match self {
            Self::Body { .. } => MR_REPLAY_ITEM_BODY,
            Self::Car { .. } => MR_REPLAY_ITEM_CAR,
            Self::HingedBody { .. } => MR_REPLAY_ITEM_HINGED_BODY,
        }
    }

    #[must_use]
    pub const fn dir_id(&self) -> u32 {
        match self {
            Self::Body { dir_id, .. }
            | Self::Car { dir_id, .. }
            | Self::HingedBody { dir_id, .. } => *dir_id,
        }
    }
}

fn mr_read_buffer<T>(
    r: &mut Reader<'_>,
    elem_size: usize,
    mut decode: impl FnMut(&mut Reader<'_>) -> Result<T>,
) -> Result<Vec<T>> {
    const MAX_MR_BLOCKS: usize = 65_536;
    const MAX_MR_ELEMS_TOTAL: usize = 4_000_000;
    let block_count = r.read_u32()? as usize;
    if block_count > MAX_MR_BLOCKS {
        return Err(FormatError::InvalidData {
            context: "nmrreplay.buffer",
            detail: format!("block_count {block_count} exceeds limit"),
        });
    }
    let mut out = Vec::new();
    for _ in 0..block_count {
        let elem_count = r.read_u32()? as usize;
        let need = elem_count
            .checked_mul(elem_size)
            .ok_or_else(|| FormatError::InvalidData {
                context: "nmrreplay.buffer",
                detail: format!("overflowing elem_count {elem_count}"),
            })?;
        if need > r.remaining() || out.len().saturating_add(elem_count) > MAX_MR_ELEMS_TOTAL {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: need,
                available: r.remaining(),
            });
        }
        out.reserve(elem_count);
        for _ in 0..elem_count {
            out.push(decode(r)?);
        }
    }
    Ok(out)
}

fn mr_write_buffer<T>(
    out: &mut Vec<u8>,
    items: &[T],
    chunk_cap: usize,
    mut encode: impl FnMut(&mut Vec<u8>, &T),
) {
    if items.is_empty() {
        out.extend_from_slice(&0u32.to_le_bytes());
        return;
    }
    let cap = chunk_cap.max(1);
    let block_count = items.len().div_ceil(cap) as u32;
    out.extend_from_slice(&block_count.to_le_bytes());
    for chunk in items.chunks(cap) {
        out.extend_from_slice(&(chunk.len() as u32).to_le_bytes());
        for item in chunk {
            encode(out, item);
        }
    }
}

fn mr_read_body_state(r: &mut Reader<'_>) -> Result<MrBodyState> {
    let mut pos_xyzw = [0.0f32; 4];
    for p in &mut pos_xyzw {
        *p = r.read_f32()?;
    }
    let mut quat_xyzw = [0.0f32; 4];
    for q in &mut quat_xyzw {
        *q = r.read_f32()?;
    }
    Ok(MrBodyState { pos_xyzw, quat_xyzw })
}

fn mr_write_body_state(out: &mut Vec<u8>, s: &MrBodyState) {
    for p in s.pos_xyzw {
        out.extend_from_slice(&p.to_le_bytes());
    }
    for q in s.quat_xyzw {
        out.extend_from_slice(&q.to_le_bytes());
    }
}

fn mr_read_drive_data(r: &mut Reader<'_>) -> Result<MrDriveData> {
    Ok(MrDriveData {
        engine_rpm_or_state: r.read_f32()?,
        field_384: r.read_f32()?,
        field_37c: r.read_f32()?,
    })
}

fn mr_write_drive_data(out: &mut Vec<u8>, d: &MrDriveData) {
    out.extend_from_slice(&d.engine_rpm_or_state.to_le_bytes());
    out.extend_from_slice(&d.field_384.to_le_bytes());
    out.extend_from_slice(&d.field_37c.to_le_bytes());
}

fn mr_read_susp_data(r: &mut Reader<'_>) -> Result<MrSuspensionData> {
    let mut wheel_deflection = [0.0f32; 4];
    for v in &mut wheel_deflection {
        *v = r.read_f32()?;
    }
    let mut spin_or_steer = [0.0f32; 4];
    for v in &mut spin_or_steer {
        *v = r.read_f32()?;
    }
    Ok(MrSuspensionData {
        wheel_deflection,
        spin_or_steer,
    })
}

fn mr_write_susp_data(out: &mut Vec<u8>, s: &MrSuspensionData) {
    for v in s.wheel_deflection {
        out.extend_from_slice(&v.to_le_bytes());
    }
    for v in s.spin_or_steer {
        out.extend_from_slice(&v.to_le_bytes());
    }
}

fn mr_read_hinge_state(r: &mut Reader<'_>) -> Result<MrHingeState> {
    Ok(MrHingeState {
        tick: r.read_u32()?,
        angle_rad: r.read_f32()?,
    })
}

fn mr_write_hinge_state(out: &mut Vec<u8>, s: &MrHingeState) {
    out.extend_from_slice(&s.tick.to_le_bytes());
    out.extend_from_slice(&s.angle_rad.to_le_bytes());
}

fn mr_read_body(r: &mut Reader<'_>) -> Result<MrReplayBody> {
    let item_id = r.read_u32()?;
    let flags_or_meta = r.read_u32()?;
    let inactive_flag = r.read_u32()?;
    let sample_step_ticks = r.read_u32()?;
    let samples = mr_read_buffer(r, 32, mr_read_body_state)?;
    let discontinuities = mr_read_buffer(r, 112, |r| {
        let event_tick = r.read_u32()?;
        r.skip(12)?;
        let disco_tick = r.read_u32()?;
        r.skip(12)?;
        let before = mr_read_body_state(r)?;
        let after = mr_read_body_state(r)?;
        let active_flag = r.read_u32()?;
        r.skip(12)?;
        Ok(MrReplayDisco {
            event_tick,
            disco_tick,
            before,
            after,
            active_flag,
        })
    })?;
    Ok(MrReplayBody {
        item_id,
        flags_or_meta,
        inactive_flag,
        body_stream: MrReplayStream {
            sample_step_ticks,
            samples,
            discontinuities,
        },
    })
}

fn mr_write_body(out: &mut Vec<u8>, body: &MrReplayBody) {
    out.extend_from_slice(&body.item_id.to_le_bytes());
    out.extend_from_slice(&body.flags_or_meta.to_le_bytes());
    out.extend_from_slice(&body.inactive_flag.to_le_bytes());
    out.extend_from_slice(&body.body_stream.sample_step_ticks.to_le_bytes());
    mr_write_buffer(out, &body.body_stream.samples, 1024, mr_write_body_state);
    mr_write_buffer(out, &body.body_stream.discontinuities, 64, |o, d| {
        o.extend_from_slice(&d.event_tick.to_le_bytes());
        o.extend_from_slice(&[0u8; 12]);
        o.extend_from_slice(&d.disco_tick.to_le_bytes());
        o.extend_from_slice(&[0u8; 12]);
        mr_write_body_state(o, &d.before);
        mr_write_body_state(o, &d.after);
        o.extend_from_slice(&d.active_flag.to_le_bytes());
        o.extend_from_slice(&[0u8; 12]);
    });
}

fn mr_read_car(r: &mut Reader<'_>) -> Result<MrReplayCar> {
    let base = mr_read_body(r)?;
    let drive_step = r.read_u32()?;
    let drive_samples = mr_read_buffer(r, 12, mr_read_drive_data)?;
    let drive_discos = mr_read_buffer(r, 36, |r| {
        Ok(MrReplayDisco {
            event_tick: r.read_u32()?,
            disco_tick: r.read_u32()?,
            before: mr_read_drive_data(r)?,
            after: mr_read_drive_data(r)?,
            active_flag: r.read_u32()?,
        })
    })?;
    let susp_step = r.read_u32()?;
    let susp_samples = mr_read_buffer(r, 32, mr_read_susp_data)?;
    let susp_discos = mr_read_buffer(r, 76, |r| {
        Ok(MrReplayDisco {
            event_tick: r.read_u32()?,
            disco_tick: r.read_u32()?,
            before: mr_read_susp_data(r)?,
            after: mr_read_susp_data(r)?,
            active_flag: r.read_u32()?,
        })
    })?;
    let gear_events = mr_read_buffer(r, 20, |r| {
        Ok(MrGearChangeEvent {
            tick: r.read_u32()?,
            gear_state0: r.read_u32()?,
            prev_gear: r.read_i32()?,
            shift_time_s: r.read_f32()?,
            next_gear: r.read_i32()?,
        })
    })?;
    let deform_blocks = mr_read_buffer(r, 12, |r| {
        let tick = r.read_u32()?;
        let block_idx = r.read_u8()?;
        let zones_u8 = r.read_array::<4>()?;
        r.skip(3)?;
        Ok(MrDeformBlockEvent {
            tick,
            block_idx,
            zones_u8,
        })
    })?;
    let car_damage_signals = mr_read_buffer(r, 96, |r| {
        let tick = r.read_u32()?;
        r.skip(12)?;
        let payload = r.read_array::<80>()?;
        Ok(MrCarDamageSignalEvent { tick, payload })
    })?;
    let wheel_damages = mr_read_buffer(r, 28, |r| {
        let tick = r.read_u32()?;
        let wheel_idx = r.read_u8()?;
        r.skip(3)?;
        let mut values = [0.0f32; 5];
        for v in &mut values {
            *v = r.read_f32()?;
        }
        Ok(MrWheelDamageEvent {
            tick,
            wheel_idx,
            values,
        })
    })?;
    Ok(MrReplayCar {
        base,
        drive_stream: MrReplayStream {
            sample_step_ticks: drive_step,
            samples: drive_samples,
            discontinuities: drive_discos,
        },
        suspension_stream: MrReplayStream {
            sample_step_ticks: susp_step,
            samples: susp_samples,
            discontinuities: susp_discos,
        },
        gear_events,
        deform_blocks,
        car_damage_signals,
        wheel_damages,
    })
}

fn mr_write_car(out: &mut Vec<u8>, car: &MrReplayCar) {
    mr_write_body(out, &car.base);
    out.extend_from_slice(&car.drive_stream.sample_step_ticks.to_le_bytes());
    mr_write_buffer(out, &car.drive_stream.samples, 1024, mr_write_drive_data);
    mr_write_buffer(out, &car.drive_stream.discontinuities, 64, |o, d| {
        o.extend_from_slice(&d.event_tick.to_le_bytes());
        o.extend_from_slice(&d.disco_tick.to_le_bytes());
        mr_write_drive_data(o, &d.before);
        mr_write_drive_data(o, &d.after);
        o.extend_from_slice(&d.active_flag.to_le_bytes());
    });
    out.extend_from_slice(&car.suspension_stream.sample_step_ticks.to_le_bytes());
    mr_write_buffer(out, &car.suspension_stream.samples, 1024, mr_write_susp_data);
    mr_write_buffer(out, &car.suspension_stream.discontinuities, 64, |o, d| {
        o.extend_from_slice(&d.event_tick.to_le_bytes());
        o.extend_from_slice(&d.disco_tick.to_le_bytes());
        mr_write_susp_data(o, &d.before);
        mr_write_susp_data(o, &d.after);
        o.extend_from_slice(&d.active_flag.to_le_bytes());
    });
    mr_write_buffer(out, &car.gear_events, 1024, |o, g| {
        o.extend_from_slice(&g.tick.to_le_bytes());
        o.extend_from_slice(&g.gear_state0.to_le_bytes());
        o.extend_from_slice(&g.prev_gear.to_le_bytes());
        o.extend_from_slice(&g.shift_time_s.to_le_bytes());
        o.extend_from_slice(&g.next_gear.to_le_bytes());
    });
    mr_write_buffer(out, &car.deform_blocks, 256, |o, d| {
        o.extend_from_slice(&d.tick.to_le_bytes());
        o.push(d.block_idx);
        o.extend_from_slice(&d.zones_u8);
        o.extend_from_slice(&[0u8; 3]);
    });
    mr_write_buffer(out, &car.car_damage_signals, 256, |o, s| {
        o.extend_from_slice(&s.tick.to_le_bytes());
        o.extend_from_slice(&[0u8; 12]);
        o.extend_from_slice(&s.payload);
    });
    mr_write_buffer(out, &car.wheel_damages, 256, |o, w| {
        o.extend_from_slice(&w.tick.to_le_bytes());
        o.push(w.wheel_idx);
        o.extend_from_slice(&[0u8; 3]);
        for v in w.values {
            o.extend_from_slice(&v.to_le_bytes());
        }
    });
}

fn mr_read_hinged_body(r: &mut Reader<'_>) -> Result<MrReplayHingedBody> {
    // Retail wire order (`RBR!0x0061dff0` / `0x0061d0d0`): hinge streams precede `CMrReplayBody` base!
    let hinge_step = r.read_u32()?;
    let hinge_samples = mr_read_buffer(r, 8, mr_read_hinge_state)?;
    let hinge_discos = mr_read_buffer(r, 28, |r| {
        Ok(MrReplayDisco {
            event_tick: r.read_u32()?,
            disco_tick: r.read_u32()?,
            before: mr_read_hinge_state(r)?,
            after: mr_read_hinge_state(r)?,
            active_flag: r.read_u32()?,
        })
    })?;
    let hinge_status_events = mr_read_buffer(r, 8, |r| {
        Ok(MrHingeStatusEvent {
            tick: r.read_u32()?,
            status: r.read_u32()?,
        })
    })?;
    let base = mr_read_body(r)?;
    Ok(MrReplayHingedBody {
        hinge_stream: MrReplayStream {
            sample_step_ticks: hinge_step,
            samples: hinge_samples,
            discontinuities: hinge_discos,
        },
        hinge_status_events,
        base,
    })
}

fn mr_write_hinged_body(out: &mut Vec<u8>, h: &MrReplayHingedBody) {
    out.extend_from_slice(&h.hinge_stream.sample_step_ticks.to_le_bytes());
    mr_write_buffer(out, &h.hinge_stream.samples, 1024, mr_write_hinge_state);
    mr_write_buffer(out, &h.hinge_stream.discontinuities, 64, |o, d| {
        o.extend_from_slice(&d.event_tick.to_le_bytes());
        o.extend_from_slice(&d.disco_tick.to_le_bytes());
        mr_write_hinge_state(o, &d.before);
        mr_write_hinge_state(o, &d.after);
        o.extend_from_slice(&d.active_flag.to_le_bytes());
    });
    mr_write_buffer(out, &h.hinge_status_events, 4, |o, e| {
        o.extend_from_slice(&e.tick.to_le_bytes());
        o.extend_from_slice(&e.status.to_le_bytes());
    });
    mr_write_body(out, &h.base);
}

/// Retail `NMrReplay::CMrReplayManager` v8 trailer written after `PTSC` by `RBR!0x00619e20` and
/// read by `RBR!0x0061a030` (absent in v7 `.rpl` files such as `demo1.rpl`).
///
/// Provenance: rbr_sse_non4gb:0x00619e20, rbr_sse_non4gb:0x0061a030, rbr_sse_non4gb:0x0060cab0, rbr_sse_non4gb:0x00613fa0, rbr_sse_non4gb:0x0061d0d0
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RplMrReplayTrailer {
    /// Format version (`0`, strictly checked by `0x0061a030`).
    pub version: u32,
    /// Number of tracked detached-body/car replay items (`0` for an empty 12-byte trailer).
    pub item_count: u32,
    /// Replay duration / timestamp in seconds.
    pub time_s: f32,
    /// Typed decoded `CMrReplayBody` / `CMrReplayCar` / `CMrReplayHingedBody` items.
    pub items: Vec<MrReplayItem>,
    /// Raw trailing per-item table + streams (preserved verbatim for unknown/stub payloads).
    pub raw_payload: Vec<u8>,
}

impl RplMrReplayTrailer {
    /// Strictly parses a retail `NMrReplay::CMrReplayManager` v8 stream (`RBR!0x0061a030`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0061a030, rbr_sse_non4gb:0x0060dcb0, rbr_sse_non4gb:0x00615c70, rbr_sse_non4gb:0x0061dff0
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data);
        let version = r.read_u32()?;
        if version != 0 {
            return Err(FormatError::UnsupportedVersion {
                format: "nmrreplay",
                version,
            });
        }
        let item_count = r.read_u32()?;
        let time_s = r.read_f32()?;
        if item_count > 4096 {
            return Err(FormatError::InvalidData {
                context: "nmrreplay",
                detail: format!("item_count {item_count} exceeds retail limit"),
            });
        }
        let dir_bytes = (item_count as usize) * 8;
        if dir_bytes > r.remaining() {
            return Err(FormatError::UnexpectedEof {
                offset: r.pos(),
                needed: dir_bytes,
                available: r.remaining(),
            });
        }
        let mut dir = Vec::with_capacity(item_count as usize);
        for _ in 0..item_count {
            let dir_id = r.read_u32()?;
            let item_type = r.read_u32()?;
            dir.push((dir_id, item_type));
        }
        let mut items = Vec::with_capacity(dir.len());
        for (dir_id, item_type) in dir {
            match item_type {
                MR_REPLAY_ITEM_BODY => items.push(MrReplayItem::Body {
                    dir_id,
                    body: mr_read_body(&mut r)?,
                }),
                MR_REPLAY_ITEM_CAR => items.push(MrReplayItem::Car {
                    dir_id,
                    car: mr_read_car(&mut r)?,
                }),
                MR_REPLAY_ITEM_HINGED_BODY => items.push(MrReplayItem::HingedBody {
                    dir_id,
                    hinged: mr_read_hinged_body(&mut r)?,
                }),
                _ => {}
            }
        }
        Ok(Self {
            version,
            item_count,
            time_s,
            items,
            raw_payload: data[12..].to_vec(),
        })
    }

    /// Encodes this trailer into retail `0x00619e20` format (12 bytes when `item_count == 0`).
    /// When `self.items` is non-empty, encodes the full typed directory + item streams; otherwise
    /// emits `self.raw_payload` verbatim.
    ///
    /// Provenance: rbr_sse_non4gb:0x00619e20
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        if self.items.is_empty() {
            let mut out = Vec::with_capacity(12 + self.raw_payload.len());
            out.extend_from_slice(&self.version.to_le_bytes());
            out.extend_from_slice(&self.item_count.to_le_bytes());
            out.extend_from_slice(&self.time_s.to_le_bytes());
            out.extend_from_slice(&self.raw_payload);
            return out;
        }
        let mut out = Vec::with_capacity(12 + self.items.len() * 64);
        out.extend_from_slice(&self.version.to_le_bytes());
        out.extend_from_slice(&(self.items.len() as u32).to_le_bytes());
        out.extend_from_slice(&self.time_s.to_le_bytes());
        for item in &self.items {
            out.extend_from_slice(&item.dir_id().to_le_bytes());
            out.extend_from_slice(&item.item_type().to_le_bytes());
        }
        for item in &self.items {
            match item {
                MrReplayItem::Body { body, .. } => mr_write_body(&mut out, body),
                MrReplayItem::Car { car, .. } => mr_write_car(&mut out, car),
                MrReplayItem::HingedBody { hinged, .. } => mr_write_hinged_body(&mut out, hinged),
            }
        }
        out
    }
}

/// Live `NMrReplay::CMrReplayManager` signal recorder matching retail `RBR!0x00615fb0`
/// (`CSigCarDamage::LatchMaxSeverity`), `0x0061e1b0` (`CMrReplayManager::OnCarDamageSignal`), and
/// `0x0061f4d0` (`CMrReplayManager::OnGearChangeSignal`), finalizing into a typed
/// [`RplMrReplayTrailer`] ready for `RplReplayFile::encode_v8`.
///
/// Provenance: rbr_sse_non4gb:0x00615fb0, rbr_sse_non4gb:0x0061e1b0, rbr_sse_non4gb:0x0061f4d0
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MrReplayLiveRecorder {
    pub recording: bool,
    pub active_car_dir_id: Option<u32>,
    pub elapsed_time_s: f32,
    pub items: Vec<MrReplayItem>,
    latched_damage: Option<(f32, [u8; 80])>,
}

impl MrReplayLiveRecorder {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Enables or disables live signal recording (`RBR!0x0061e190`, `SetRecording`).
    pub fn set_recording(&mut self, recording: bool) {
        self.recording = recording;
        if !recording {
            self.latched_damage = None;
        }
    }

    /// Registers a `CMrReplayCar` (`item_type == 2`) entity for live recording and selects it as
    /// the active car if none is active yet.
    pub fn register_car(&mut self, dir_id: u32, item_id: u32) {
        if !self.items.iter().any(|it| it.dir_id() == dir_id) {
            let car = MrReplayCar {
                base: MrReplayBody {
                    item_id,
                    ..Default::default()
                },
                ..Default::default()
            };
            self.items.push(MrReplayItem::Car { dir_id, car });
        }
        if self.active_car_dir_id.is_none() {
            self.active_car_dir_id = Some(dir_id);
        }
    }

    /// Registers a non-car `CMrReplayBody` (`item_type == 1`) entity (e.g., loose wheel/prop).
    pub fn register_body(&mut self, dir_id: u32, item_id: u32) {
        if !self.items.iter().any(|it| it.dir_id() == dir_id) {
            self.items.push(MrReplayItem::Body {
                dir_id,
                body: MrReplayBody {
                    item_id,
                    ..Default::default()
                },
            });
        }
    }

    /// Latches the highest-severity `CSigCarDamage` (`severity = f32` at payload offset `+0x10`)
    /// within the current tick (`RBR!0x0061e1b0` -> `0x00615fb0`). Strictly `>` replaces an
    /// already-latched payload.
    ///
    /// Provenance: rbr_sse_non4gb:0x00615fb0, rbr_sse_non4gb:0x0061e1b0
    pub fn on_car_damage_signal(&mut self, payload: [u8; 80]) -> bool {
        if !self.recording || self.active_car_dir_id.is_none() {
            return false;
        }
        let incoming_sev = f32::from_le_bytes([payload[16], payload[17], payload[18], payload[19]]);
        let replace = match self.latched_damage {
            None => true,
            Some((cur_sev, _)) => incoming_sev > cur_sev,
        };
        if replace {
            self.latched_damage = Some((incoming_sev, payload));
            true
        } else {
            false
        }
    }

    /// Flushes any latched per-tick `CSigCarDamage` payload onto the active `CMrReplayCar` and
    /// advances `elapsed_time_s`.
    pub fn flush_tick(&mut self, tick: u32, elapsed_time_s: f32) {
        self.elapsed_time_s = elapsed_time_s;
        if !self.recording {
            self.latched_damage = None;
            return;
        }
        let Some((_, payload)) = self.latched_damage.take() else {
            return;
        };
        let Some(active_dir) = self.active_car_dir_id else {
            return;
        };
        for item in &mut self.items {
            if let MrReplayItem::Car { dir_id, car } = item
                && *dir_id == active_dir
            {
                car.car_damage_signals
                    .push(MrCarDamageSignalEvent { tick, payload });
                break;
            }
        }
    }

    /// Appends a 20-byte `MrGearChangeEvent` onto a registered `CMrReplayCar` (`item_type == 2`)
    /// matching `entity_dir_id` (`RBR!0x0061f4d0`). Ignores unknown or non-car IDs.
    ///
    /// Provenance: rbr_sse_non4gb:0x0061f4d0
    pub fn on_gear_change_signal(
        &mut self,
        entity_dir_id: u32,
        event: MrGearChangeEvent,
    ) -> bool {
        if !self.recording {
            return false;
        }
        for item in &mut self.items {
            if let MrReplayItem::Car { dir_id, car } = item
                && *dir_id == entity_dir_id
            {
                car.gear_events.push(event);
                return true;
            }
        }
        false
    }

    /// Materializes the recorded items into an [`RplMrReplayTrailer`] ready for
    /// [`RplReplayFile::encode_v8`].
    #[must_use]
    pub fn to_trailer(&self) -> RplMrReplayTrailer {
        RplMrReplayTrailer {
            version: 0,
            item_count: self.items.len() as u32,
            time_s: self.elapsed_time_s,
            items: self.items.clone(),
            raw_payload: Vec::new(),
        }
    }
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
    /// Native weather/sky preset ID at file offset `+0x24` (`RBR!0x00499ac3 -> 0x004a92d0`).
    pub weather_mode: u32,
    pub surface_mode: u32,
    /// Native replay weather/environment words at file offsets `+0x2c..+0x40`:
    /// - `[3]` (`+0x38`): Dry/Damp/Wet enum (`0`/`1`/`2`, `RBR!0x00499bae -> 0x0049975a / 0x004a93c0`).
    /// - `[4]` (`+0x3c`): native `RainAmount` (`f32`), or clean-room `input_hz` in `30..=600`.
    /// - `[5]` (`+0x40`): native weather float (`RBR!0x004a9230`, e.g. `15.0` in `demo1.rpl`).
    pub metadata_words: [u32; 6],
    pub total_frames: u32,
    pub packets: Vec<RplInputPacket>,
    pub has_damage_block: bool,
    /// Full 1,996-byte retail `HGMD` v3 stage-start damage snapshot (`RBR!0x00567930`/`0x00567b90`),
    /// or `None` for legacy 12-byte clean-room stubs or v5/v6 streams without `HGMD`.
    pub damage_snapshot: Option<RplDamageSnapshot>,
    /// 6 replay-info floats immediately following `HGMD` (`[split1_s, split2_s, finish_s, weather3, weather4, weather5]`).
    pub replay_info: [f32; 6],
    pub embedded_setup_lsp: Option<String>,
    /// Optional `NMrReplay::CMrReplayManager` v8 trailer (`RBR!0x00619e20` / `0x0061a030`).
    pub mr_replay_trailer: Option<RplMrReplayTrailer>,
    /// Optional explicit `.col` v4 wet-only water activation override stored in a trailing
    /// `RBRX` extension block (leaving all native header fields untouched).
    pub wet_water_override: Option<bool>,
    /// Optional explicit recording tick rate (`1..=10_000` Hz) stored in an `RBRX` v2 trailer
    /// without repurposing native `RainAmount` (`metadata_words[4]`).
    pub input_hz_override: Option<u32>,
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
        let declared_len = declared_size as usize;
        if declared_len < 76 || declared_len > data.len() {
            return Err(FormatError::InvalidData {
                context: "rpl",
                detail: format!(
                    "declared_size {declared_len} out of bounds for {} byte file",
                    data.len()
                ),
            });
        }
        // Native `RBR!0x0049a2b0`/`0x0049a970`/`0x0049b140`: all retail `.rpl` versions (v5..=v9,
        // including v7 `Ghosts/demo1.rpl`) verify `CCRC32::Compute` (`0x00490c00`/`0x00490c40`)
        // over `&data[4..declared_size]`. Also accept IEEE CRC-32 for pre-Item-A clean-room v8
        // replays so existing saved files remain readable.
        let computed_retail = rbr_replay_crc32(&data[4..declared_len]);
        let crc_valid = checksum == computed_retail
            || (version == 8 && checksum == rbr_crc32(&data[4..declared_len]));
        if !crc_valid {
            return Err(FormatError::InvalidData {
                context: "rpl",
                detail: format!(
                    "RPL v{version} checksum mismatch (header={checksum:#010x}, computed={computed_retail:#010x})"
                ),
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
        let rle_end = rle_count
            .checked_mul(12)
            .and_then(|b| 76usize.checked_add(b))
            .ok_or_else(|| FormatError::InvalidData {
                context: "rpl",
                detail: format!("overflowing rle_count {rle_count}"),
            })?;
        if rle_count > 500_000 || rle_end > declared_len {
            return Err(FormatError::InvalidData {
                context: "rpl",
                detail: format!("invalid rle_count {rle_count} for {declared_len} byte replay"),
            });
        }

        let mut packets = Vec::with_capacity(rle_count);
        let mut expanded_sum: u64 = 0;
        for _ in 0..rle_count {
            let repeat_count = r.read_u16()?;
            let state_crc8 = r.read_u8()?;
            let inputs = r.read_array::<9>()?;
            expanded_sum = expanded_sum.saturating_add(u64::from(repeat_count));
            if expanded_sum > u64::from(MAX_RPL_EXPANDED_FRAMES) {
                return Err(FormatError::InvalidData {
                    context: "rpl",
                    detail: format!(
                        "expanded frame count {expanded_sum} exceeds limit ({MAX_RPL_EXPANDED_FRAMES})"
                    ),
                });
            }
            packets.push(RplInputPacket {
                repeat_count,
                state_crc8,
                inputs,
            });
        }
        if expanded_sum != u64::from(total_frames) {
            return Err(FormatError::InvalidData {
                context: "rpl",
                detail: format!(
                    "header total_frames ({total_frames}) disagrees with RLE repeat sum ({expanded_sum})"
                ),
            });
        }

        let tail = &data[r.pos()..declared_len];
        let mut pos = 0usize;
        let (has_damage_block, damage_snapshot) = if tail.len() >= 4 && &tail[0..4] == DMGH_MAGIC {
            if tail.len() >= RPL_HGMD_SIZE
                && &tail[RPL_HGMD_SIZE - 4..RPL_HGMD_SIZE] == DMGH_MAGIC
            {
                let snap = RplDamageSnapshot::parse(&tail[..RPL_HGMD_SIZE])?;
                pos = RPL_HGMD_SIZE;
                (true, Some(snap))
            } else if tail.len() >= 12 && tail[4..12] == [3, 0, 0, 0, 0, 0, 0, 0] {
                // Legacy 12-byte clean-room stub (`HGMD`, version=3, num_zones_1=0).
                pos = 12;
                (true, None)
            } else if tail.len() < RPL_HGMD_SIZE {
                return Err(FormatError::UnexpectedEof {
                    offset: r.pos(),
                    needed: RPL_HGMD_SIZE,
                    available: tail.len(),
                });
            } else {
                return Err(FormatError::InvalidData {
                    context: "rpl.hgmd",
                    detail: "HGMD damage block has invalid version or corrupted closing magic"
                        .to_string(),
                });
            }
        } else {
            (false, None)
        };

        let mut replay_info = [0.0f32; 6];
        if pos + 24 <= tail.len()
            && !tail[pos..].starts_with(CSTP_MAGIC)
            && !tail[pos..].starts_with(RBRX_MAGIC)
        {
            for slot in &mut replay_info {
                *slot = f32::from_le_bytes(tail[pos..pos + 4].try_into().unwrap());
                pos += 4;
            }
        }

        let (embedded_setup_lsp, rel_setup_end) = extract_embedded_car_setup_lsp(&tail[pos..]);
        let after_setup = &tail[pos + rel_setup_end..];
        let (wet_water_override, input_hz_override, mr_slice) =
            extract_rbrx_extensions(after_setup);
        let mr_replay_trailer =
            if mr_slice.len() >= 12 && u32::from_le_bytes(mr_slice[0..4].try_into().unwrap()) == 0 {
                match RplMrReplayTrailer::parse(mr_slice) {
                    Ok(typed) => Some(typed),
                    Err(_) => {
                        let item_count = u32::from_le_bytes(mr_slice[4..8].try_into().unwrap());
                        let time_s = f32::from_le_bytes(mr_slice[8..12].try_into().unwrap());
                        Some(RplMrReplayTrailer {
                            version: 0,
                            item_count,
                            time_s,
                            items: Vec::new(),
                            raw_payload: mr_slice[12..].to_vec(),
                        })
                    }
                }
            } else {
                None
            };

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
            damage_snapshot,
            replay_info,
            embedded_setup_lsp,
            mr_replay_trailer,
            wet_water_override,
            input_hz_override,
        })
    }

    /// Encodes a version-8 RBR `.rpl` replay stream (`RBR!0x0049a970`).
    ///
    /// Emits RBR's v8 header, RLE packets, full 1,996-byte retail `HGMD` v3 damage snapshot
    /// (`0x00567930` + `0x004edfe0`), the 6 `replay_info` floats (`0x0049a970`), optional `PTSC`
    /// (`CSTP`) length-framed `CarSetup` LSP text (`0x005472d0`), `NMrReplay::CMrReplayManager`
    /// trailer (`0x00619e20`), optional trailing `RBRX` v1/v2 extension block, and retail
    /// `rbr_replay_crc32` (`0x00490c00` / `0x00490c40`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0049a970, rbr_sse_non4gb:0x00567930, rbr_sse_non4gb:0x005472d0, rbr_sse_non4gb:0x00619e20
    #[must_use]
    pub fn encode_v8(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(
            76 + self.packets.len() * 12 + RPL_HGMD_SIZE + 24 + 32,
        );
        out.extend_from_slice(&0u32.to_le_bytes()); // checksum placeholder
        out.extend_from_slice(&0u32.to_le_bytes()); // total size placeholder
        out.extend_from_slice(&8u32.to_le_bytes()); // version 8
        let mut name_buf = [0u8; 16];
        let nb = encode_latin1(&self.name);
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
        let sum_frames = self.expanded_frame_count();
        out.extend_from_slice(&sum_frames.to_le_bytes());

        for p in &self.packets {
            out.extend_from_slice(&p.repeat_count.to_le_bytes());
            out.push(p.state_crc8);
            out.extend_from_slice(&p.inputs);
        }

        // Block A: Full 1,996-byte retail `HGMD` v3 damage snapshot (`RBR!0x00567930` / `0x004edfe0`).
        let hgmd = self
            .damage_snapshot
            .as_ref()
            .map_or_else(|| RplDamageSnapshot::default().encode(), RplDamageSnapshot::encode);
        out.extend_from_slice(&hgmd);

        // Block B: 6 replay-info floats (`[split1_s, split2_s, finish_s, weather3, weather4, weather5]`).
        for f in self.replay_info {
            out.extend_from_slice(&f.to_le_bytes());
        }

        // Block C: Optional `PTSC` (`CSTP`) length-framed CarSetup LSP (`RBR!0x005472d0`).
        if let Some(lsp) = &self.embedded_setup_lsp {
            let lsp_bytes = encode_latin1(lsp);
            let framed_len = (lsp_bytes.len() + 1) as u32;
            out.extend_from_slice(CSTP_MAGIC);
            out.extend_from_slice(&framed_len.to_le_bytes());
            out.extend_from_slice(&lsp_bytes);
            out.push(0);
        }

        // Block D: `NMrReplay::CMrReplayManager` trailer (`RBR!0x00619e20`), emitted BEFORE any
        // optional `RBRX` extension so retail `0x00499b60 -> 0x0061a030` reads `version == 0`.
        if let Some(mr) = &self.mr_replay_trailer {
            out.extend_from_slice(&mr.encode());
        } else {
            let duration_s = sum_frames as f32 / self.input_hz() as f32;
            let empty_mr = RplMrReplayTrailer {
                version: 0,
                item_count: 0,
                time_s: duration_s,
                items: Vec::new(),
                raw_payload: Vec::new(),
            };
            out.extend_from_slice(&empty_mr.encode());
        }

        if let Some(hz) = self.input_hz_override {
            let clamped_hz = hz.clamp(1, 10_000);
            let mut flags: u32 = 4;
            if let Some(active) = self.wet_water_override {
                flags |= 1 | if active { 2 } else { 0 };
            }
            out.extend_from_slice(RBRX_MAGIC);
            out.extend_from_slice(&2u32.to_le_bytes());
            out.extend_from_slice(&flags.to_le_bytes());
            out.extend_from_slice(&clamped_hz.to_le_bytes());
        } else if let Some(active) = self.wet_water_override {
            let flags: u32 = 1 | if active { 2 } else { 0 };
            out.extend_from_slice(RBRX_MAGIC);
            out.extend_from_slice(&1u32.to_le_bytes());
            out.extend_from_slice(&flags.to_le_bytes());
        }

        let total_size = out.len() as u32;
        out[4..8].copy_from_slice(&total_size.to_le_bytes());
        let crc = rbr_replay_crc32(&out[4..]);
        out[0..4].copy_from_slice(&crc.to_le_bytes());
        out
    }

    #[must_use]
    pub fn expanded_frame_count(&self) -> u32 {
        self.packets
            .iter()
            .fold(0u32, |acc, p| acc.saturating_add(u32::from(p.repeat_count)))
    }

    /// Input recording tick rate in Hz (`RBRX` v2 `input_hz_override` in `1..=10_000` when
    /// present, otherwise legacy `metadata_words[4]` if in `30..=600`, else stock RBR 1.02 `100` Hz).
    #[must_use]
    pub fn input_hz(&self) -> u32 {
        if let Some(hz) = self.input_hz_override {
            return hz.clamp(1, 10_000);
        }
        let tagged = self.metadata_words[4];
        if (30..=600).contains(&tagged) {
            tagged
        } else {
            100
        }
    }

    /// Native Dry/Damp/Wet enum at file offset `+0x38` (`metadata_words[3]`, clamped to `0..=2`
    /// per `RBR!0x00499bae -> 0x0049975a / 0x004a93c0`).
    #[must_use]
    pub const fn wetness_mode(&self) -> u32 {
        let w = self.metadata_words[3];
        if w > 2 { 2 } else { w }
    }

    /// Sets the native Dry/Damp/Wet enum at file offset `+0x38` (`metadata_words[3]`: `0` = dry,
    /// `1` = damp, `2` = wet).
    pub fn set_wetness_mode(&mut self, wetness: u32) {
        self.metadata_words[3] = wetness.min(2);
    }

    /// Stage material condition selector derived from native `+0x38` wetness (`0` = dry,
    /// `1` = damp, `2` = wet).
    #[must_use]
    pub const fn condition_name(&self) -> &'static str {
        match self.wetness_mode() {
            2 => "wet",
            1 => "damp",
            _ => "dry",
        }
    }

    /// Records an explicit `.col` v4 wet-only water activation override in a tagged `RBRX`
    /// trailer, without modifying any native header words (including `+0x40` / `metadata_words[5]`).
    pub fn set_wet_water_override(&mut self, active: bool) {
        self.wet_water_override = Some(active);
    }

    /// Returns whether `.col` v4 wet-only water volumes should be active during playback
    /// (`wet_water_override` if tagged, else native `+0x38` wetness `== 2` per `RBR!0x004fdff0`).
    #[must_use]
    pub const fn wet_water_active(&self) -> bool {
        match self.wet_water_override {
            Some(v) => v,
            None => self.wetness_mode() == 2,
        }
    }

    /// Expands all RLE packets into a flat per-tick sequence of decoded [`RplControlFrame`]s
    /// (with one-shot event flags applied on the first tick of a packet), capped to
    /// `MAX_RPL_EXPANDED_FRAMES`.
    #[must_use]
    pub fn expand_controls(&self) -> Vec<RplControlFrame> {
        let limit = (self.expanded_frame_count().min(MAX_RPL_EXPANDED_FRAMES)) as usize;
        let mut out = Vec::with_capacity(limit.min(1_000_000));
        for pkt in &self.packets {
            let mut ctrl = pkt.decode_controls();
            for rep in 0..pkt.repeat_count {
                if out.len() >= limit {
                    return out;
                }
                if rep > 0 {
                    ctrl.flags = 0;
                }
                out.push(ctrl);
            }
        }
        out
    }
}

fn encode_latin1(s: &str) -> Vec<u8> {
    s.chars()
        .map(|ch| {
            let cp = ch as u32;
            if cp <= 0xFF { cp as u8 } else { b'?' }
        })
        .collect()
}

fn starts_with_car_setup_lsp(bytes: &[u8]) -> bool {
    let mut i = 0usize;
    while i < bytes.len() {
        while i < bytes.len() && matches!(bytes[i], b' ' | b'\t' | b'\r' | b'\n') {
            i += 1;
        }
        if i < bytes.len() && bytes[i] == b';' {
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        break;
    }
    bytes[i..].starts_with(b"((\"CarSetup\"")
}

fn extract_embedded_car_setup_lsp(tail: &[u8]) -> (Option<String>, usize) {
    // Prefer native `PTSC` (`CSTP`) length-framed setup block when present (matches `demo1.rpl`
    // and `RBR!0x00547890`). Scan ALL occurrences so stray magic bytes inside an intervening
    // `HGMD`/`GMDC` damage tree cannot mask a real trailing `CSTP` setup block.
    let mut scan = 0usize;
    while scan + 8 <= tail.len() {
        let Some(rel) = tail[scan..].windows(4).position(|w| w == CSTP_MAGIC) else {
            break;
        };
        let pos = scan + rel;
        if pos + 8 <= tail.len() {
            let len = u32::from_le_bytes(tail[pos + 4..pos + 8].try_into().unwrap()) as usize;
            let start = pos + 8;
            if len > 0 && start.checked_add(len).is_some_and(|end| end <= tail.len()) {
                let slice = &tail[start..start + len];
                let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
                let body = &slice[..end];
                if starts_with_car_setup_lsp(body)
                    || (pos == 0 && slice.last() == Some(&0))
                {
                    return (Some(decode_latin1(body)), start + len);
                }
            }
        }
        scan = pos + 4;
    }
    let needle = b"((\"CarSetup\"";
    let Some(start) = tail.windows(needle.len()).position(|w| w == needle) else {
        return (None, 0);
    };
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
    let consumed = if slice.get(end) == Some(&0) {
        start + end + 1
    } else {
        start + end
    };
    (Some(decode_latin1(&slice[..end])), consumed)
}

fn extract_rbrx_extensions(after_setup: &[u8]) -> (Option<bool>, Option<u32>, &[u8]) {
    if after_setup.len() >= 16 {
        let split = after_setup.len() - 16;
        let blk = &after_setup[split..];
        if &blk[0..4] == RBRX_MAGIC {
            let ver = u32::from_le_bytes(blk[4..8].try_into().unwrap());
            let flags = u32::from_le_bytes(blk[8..12].try_into().unwrap());
            let hz = u32::from_le_bytes(blk[12..16].try_into().unwrap());
            if ver == 2 {
                let wet = ((flags & 1) != 0).then_some((flags & 2) != 0);
                let rate = ((flags & 4) != 0 && (1..=10_000).contains(&hz)).then_some(hz);
                return (wet, rate, &after_setup[..split]);
            }
        }
    }
    if after_setup.len() >= 12 {
        let split = after_setup.len() - 12;
        let blk = &after_setup[split..];
        if &blk[0..4] == RBRX_MAGIC {
            let ver = u32::from_le_bytes(blk[4..8].try_into().unwrap());
            let flags = u32::from_le_bytes(blk[8..12].try_into().unwrap());
            if ver == 1 && (flags & 1) != 0 {
                return (Some((flags & 2) != 0), None, &after_setup[..split]);
            }
        }
    }
    (None, None, after_setup)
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
                stage_condition: None,
                stage_wear: None,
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
                    flags: 0,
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
                    flags: 0,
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

    #[test]
    fn quantizes_and_decodes_rpl_control_frames_matching_rbr_binary() {
        // Zero / neutral center must quantize steer to 0 (RBR!0x0048c916 cvttss2si truncation).
        let neutral = RplControlFrame::default();
        assert_eq!(neutral.quantize(), [0, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(RplControlFrame::from_quantized(neutral.quantize()), neutral);

        // Full inputs + shift up + direct gear round-trip within 1 LSB (`1/255` / `1/127.5`).
        let full = RplControlFrame {
            steer: -0.5,
            throttle: 0.85,
            brake: 0.25,
            handbrake: 1.0,
            clutch: 0.4,
            flags: RPL_FLAG_SHIFT_UP | RPL_FLAG_DIRECT_GEAR,
            aux_flags: 1,
            misc_byte: 3,
            direct_gear: 4,
        };
        let q = full.quantize();
        let dec = RplControlFrame::from_quantized(q);
        assert!((dec.steer - full.steer).abs() < 0.012, "steer {}", dec.steer);
        assert!((dec.throttle - full.throttle).abs() < 0.005);
        assert!((dec.brake - full.brake).abs() < 0.005);
        assert!((dec.handbrake - full.handbrake).abs() < 0.005);
        assert!((dec.clutch - full.clutch).abs() < 0.005);
        assert!(dec.shift_up());
        assert!(!dec.shift_down());
        assert_eq!(dec.direct_gear_select(), Some(4));
        assert_eq!(dec.aux_flags, 1);
        assert_eq!(dec.misc_byte, 3);

        // RLE recorder + v8 binary encode -> parse -> expand round-trip
        let mut rec = RplInputRecorder::new();
        for i in 0..30 {
            let mut f = RplControlFrame {
                throttle: 1.0,
                steer: if i < 15 { 0.0 } else { 0.35 },
                ..RplControlFrame::default()
            };
            if i == 15 {
                f.flags = RPL_FLAG_SHIFT_UP;
            }
            rec.push_frame(f, [0.0, -(i as f32), 0.5]);
        }
        assert_eq!(rec.total_frames(), 30);
        // 15 identical frames + 1 shift-up pulse frame + 14 identical frames = 3 RLE packets!
        assert_eq!(rec.packet_count(), 3);

        let rpl = rec.finish(
            "DetTest",
            71,
            5,
            0,
            0,
            300,
            Some("((\"CarSetup\" (\"Common\" (\"Gear\" 1))))".to_string()),
        );
        let bytes = rpl.encode_v8();
        let parsed = RplReplayFile::parse(&bytes).expect("parse v8 rpl");
        assert_eq!(parsed.version, 8);
        assert_eq!(parsed.input_hz(), 300);
        assert_eq!(parsed.total_frames, 30);
        assert_eq!(parsed.expanded_frame_count(), 30);
        let expanded = parsed.expand_controls();
        assert_eq!(expanded.len(), 30);
        assert!(!expanded[14].shift_up());
        assert!(expanded[15].shift_up());
        assert!(!expanded[16].shift_up());
        assert!(expanded[16].steer > 0.3);
        assert!(parsed.embedded_setup_lsp.is_some());

        // `RBRX` v2 round-trips full `1..=10_000` Hz + `wet_water_override` without misinterpreting
        // stock rain metadata (`metadata_words[4]` outside `30..=600` without `RBRX` -> 100 Hz).
        for hz in [1u32, 29, 601, 10_000] {
            let mut r = rec.finish("RateExt", 71, 5, 0, 0, hz, None);
            r.set_wet_water_override(true);
            let p = RplReplayFile::parse(&r.encode_v8()).expect("parse RBRX v2");
            assert_eq!(p.input_hz(), hz);
            assert_eq!(p.wet_water_override, Some(true));
            assert_eq!(p.metadata_words[4], 0);
        }
        let mut stock_rain = parsed.clone();
        stock_rain.input_hz_override = None;
        for raw in [0u32, 1, 2, 29, 0.5f32.to_bits(), 1.0f32.to_bits(), 10_000] {
            stock_rain.metadata_words[4] = raw;
            assert_eq!(stock_rain.input_hz(), 100);
        }
    }

    #[test]
    fn sample_at_unwraps_wrapped_wheel_spin_across_tau() {
        let f0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0; 3],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 10.2,
            engine_rpm: 2000.0,
            gear_idx: 2,
            surface_id: 0,
            flags: 0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [6.2; 4],
            wheel_jounce: [0.0; 4],
        };
        let f1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            wheel_spin: [0.216_814_52; 4], // +0.30 rad wrapped modulo TAU!
            ..f0
        };
        let rec = ReplayRecording {
            header: ReplayHeader {
                stage_spec: "test".to_string(),
                car_path: "test".to_string(),
                physics_pack: "test".to_string(),
                stage_time_s: 1.0 / 30.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames: vec![f0, f1],
        };

        let mid = rec.sample_at(0.5 / 30.0).expect("midpoint sample");
        // True wrapped midpoint is `(6.2 + 0.15) mod TAU = 0.0668147` (NOT naive linear `3.208`!).
        let expected = (6.2f32 + 0.15).rem_euclid(std::f32::consts::TAU);
        let diff = (mid.wheel_spin[0] - expected + std::f32::consts::PI)
            .rem_euclid(std::f32::consts::TAU)
            - std::f32::consts::PI;
        assert!(
            diff.abs() < 1e-3,
            "wrapped wheel_spin midpoint must follow shortest arc ({expected:.4}), got {:.4}",
            mid.wheel_spin[0]
        );

        // Sol R2 #3: 160 km/h @ 30 Hz (`0.250000 -> 4.953116`, `+4.703 rad > PI`) must unwrap
        // forward to midpoint `2.601558` (NOT backward `5.743`!) AND airborne contact flags must
        // round-trip faithfully even when full-droop jounce is shallower than `-0.175 m` (e.g. Xsara `-0.04 m`).
        let f_fast0 = ReplayFrame {
            time_s: 0.0,
            speed_kmh: 160.0,
            gear_idx: 5,
            flags: ReplayFrame::pack_flags([false, false, false, false], false),
            wheel_spin: [0.25; 4],
            wheel_jounce: [-0.04; 4],
            ..f0
        };
        let f_fast1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            wheel_spin: [4.953_116; 4],
            ..f_fast0
        };
        let fast_rec = ReplayRecording {
            header: rec.header,
            frames: vec![f_fast0, f_fast1],
        };
        let fast_rt = ReplayRecording::parse(&fast_rec.encode()).expect("round-trip fast replay");
        let mid_fast = fast_rt.sample_at(0.5 / 30.0).expect("fast midpoint");
        assert!(
            (mid_fast.wheel_spin[0] - 2.601_558).abs() < 1e-3,
            "160 km/h forward wrapped midpoint must be ~2.6016 (not backward 5.743!), got {:.6}",
            mid_fast.wheel_spin[0]
        );
        assert_eq!(
            mid_fast.wheel_grounded(),
            [false, false, false, false],
            "airborne packed wheel_grounded flags must override shallow -0.04 m jounce"
        );

        // Sol R3 #2: Legacy 30 Hz neutral rollback (`1.0 -> 0.7` rad @ 10.206 km/h, gear=1)
        // must interpolate through midpoint `0.85` (NOT forward wrap `3.9916` / `203.55 km/h`!).
        let f_rb0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 0.0],
            speed_kmh: 10.206,
            gear_idx: 1,
            flags: 0,
            wheel_spin: [1.0; 4],
            ..f0
        };
        let f_rb1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            car_origin_phys: [0.0, 0.0945, 0.0], // +Y is backward since car_fwd = (0, -1, 0)
            wheel_spin: [0.7; 4],
            ..f_rb0
        };
        let rb_rec = ReplayRecording {
            header: fast_rec.header.clone(),
            frames: vec![f_rb0, f_rb1],
        };
        let mid_rb = rb_rec.sample_at(0.5 / 30.0).expect("neutral rollback midpoint");
        assert!(
            (mid_rb.wheel_spin[0] - 0.85).abs() < 1e-4,
            "neutral rollback midpoint must be 0.85 (not 3.9916!), got {:.6}",
            mid_rb.wheel_spin[0]
        );

        // Sol R4 #2a: Sideways slide @ 120 km/h chassis speed with 0.0945 m longitudinal travel
        // (`1.0 -> 1.3` rad @ 30 Hz) must use longitudinal travel (+0.300 rad, midpoint 1.15),
        // NOT total chassis speed (+6.583 rad, midpoint 4.2916)!
        let f_sl0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 0.0],
            speed_kmh: 120.0,
            gear_idx: 4,
            flags: 0,
            wheel_spin: [1.0; 4],
            ..f0
        };
        let f_sl1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            car_origin_phys: [1.107_085_3, -0.094_5, 0.0], // -Y is forward (+0.0945 m longitudinal)
            wheel_spin: [1.3; 4],
            ..f_sl0
        };
        let sl_rec = ReplayRecording {
            header: fast_rec.header.clone(),
            frames: vec![f_sl0, f_sl1],
        };
        let mid_sl = sl_rec.sample_at(0.5 / 30.0).expect("sideways slide midpoint");
        assert!(
            (mid_sl.wheel_spin[0] - 1.15).abs() < 1e-4,
            "sideways slide midpoint must be 1.15 (not 4.2916!), got {:.6}",
            mid_sl.wheel_spin[0]
        );

        // Sol R4 #2b: Rolling exactly 1 full turn @ 213.754 km/h (`0.25 -> 0.25`) must NOT freeze
        // at 0.0; both forward (+TAU) and backward (-TAU) interpolate through midpoint `3.391593`!
        let one_turn_m = std::f32::consts::TAU * 0.315;
        for (dir, gear) in [(1.0f32, 5u8), (-1.0f32, 0u8)] {
            let f_rev0 = ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [0.0, 0.0, 0.0],
                speed_kmh: 213.753_97,
                gear_idx: gear,
                flags: 0,
                wheel_spin: [0.25; 4],
                ..f0
            };
            let f_rev1 = ReplayFrame {
                time_s: 1.0 / 30.0,
                car_origin_phys: [0.0, -dir * one_turn_m, 0.0],
                wheel_spin: [0.25; 4],
                ..f_rev0
            };
            let rev_rec = ReplayRecording {
                header: fast_rec.header.clone(),
                frames: vec![f_rev0, f_rev1],
            };
            let mid_rev = rev_rec.sample_at(0.5 / 30.0).expect("one-turn midpoint");
            let exp_mid = 0.25 + std::f32::consts::PI;
            assert!(
                (mid_rev.wheel_spin[0] - exp_mid).abs() < 1e-3,
                "exact 1-turn roll dir={dir} must interpolate through {exp_mid:.4} (not freeze at 0.25!), got {:.4}",
                mid_rev.wheel_spin[0]
            );
            let d = unwrap_replay_wheel_delta(
                0.25,
                0.25,
                213.753_97,
                gear,
                1.0 / 30.0,
                false,
                Some(dir * one_turn_m),
                false,
            );
            assert!(
                (d - dir * std::f32::consts::TAU).abs() < 1e-3,
                "exact 1-turn roll dir={dir} must unwrap to ±TAU, got {d:.5}"
            );
        }

        // Sol R5 #1: Legacy 30 Hz handbrake at 120 km/h with locked rear wheels (`0.25 -> 0.25`)
        // and rolling front wheels (`0.25 -> 3.777`): rear midpoint stays `0.25` (0 km/h), front
        // rolls at `120 km/h`!
        let f_hb0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 0.0],
            speed_kmh: 120.0,
            gear_idx: 4,
            flags: 0,
            handbrake: 1.0,
            wheel_spin: [0.25, 0.25, 0.25, 0.25],
            ..f0
        };
        let front_delta = (120.0 / 3.6 / 0.315) / 30.0;
        let f_hb1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            car_origin_phys: [0.0, -(120.0 / 3.6 / 30.0), 0.0],
            wheel_spin: [0.25 + front_delta, 0.25 + front_delta, 0.25, 0.25],
            ..f_hb0
        };
        let hb_rec = ReplayRecording {
            header: fast_rec.header.clone(),
            frames: vec![f_hb0, f_hb1],
        };
        let mid_hb = hb_rec.sample_at(0.5 / 30.0).expect("handbrake midpoint");
        assert!(
            (mid_hb.wheel_spin[2] - 0.25).abs() < 1e-5 && (mid_hb.wheel_spin[3] - 0.25).abs() < 1e-5,
            "handbrake-locked rear wheels must stay at 0.25 (not spin to 3.3916!), got {:?}",
            mid_hb.wheel_spin
        );
        let hb_cum = hb_rec.cumulative_wheel_spins();
        assert!((hb_cum[1][2] - hb_cum[0][2]).abs() < 1e-5);
        assert!(((hb_cum[1][0] - hb_cum[0][0]) - front_delta).abs() < 1e-4);

        // Sol R5 #2: 3 frames @ 75 km/h keeping every wheel at `0.25`: cumulative trajectory stays
        // flat (`0.25 -> 0.25 -> 0.25`), so skipping frame 1 at 15 Hz produces 0.0 delta (NOT 106.9 km/h)!
        let f_sk0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 0.0],
            speed_kmh: 75.0,
            gear_idx: 3,
            flags: 0,
            wheel_spin: [0.25; 4],
            ..f0
        };
        let step_75_m = 75.0 / 3.6 / 30.0;
        let f_sk1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            car_origin_phys: [0.0, -step_75_m, 0.0],
            ..f_sk0
        };
        let f_sk2 = ReplayFrame {
            time_s: 2.0 / 30.0,
            car_origin_phys: [0.0, -2.0 * step_75_m, 0.0],
            ..f_sk0
        };
        let sk_rec = ReplayRecording {
            header: fast_rec.header.clone(),
            frames: vec![f_sk0, f_sk1, f_sk2],
        };
        let sk_cum = sk_rec.cumulative_wheel_spins();
        let c0 = sk_rec.sample_cumulative_wheel_spin(&sk_cum, 0.0);
        let c2 = sk_rec.sample_cumulative_wheel_spin(&sk_cum, 2.0 / 30.0);
        assert_eq!(
            c0, c2,
            "skipping frame 1 on 75 km/h stationary-phase replay must keep cumulative wheel spin flat"
        );
        let sk_travel = sk_rec.cumulative_wheel_travel_rad();
        assert_eq!(sk_travel[0], sk_travel[2]);

        // Sol R6 #1 & R7 #1: Non-finite wheel_spin at frame 0 (`[NaN, 0.25, 1.25]` and
        // `[inf, 0.25, 1.25]`) must NEVER poison audio trajectories OR pass non-finite wheel
        // angles to the renderer at `0`, `DT/2`, `DT`, or `next_up(DT)`!
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            for flags in [0u8, REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN] {
                let fn0 = ReplayFrame {
                    time_s: 0.0,
                    speed_kmh: 34.02,
                    gear_idx: 2,
                    flags,
                    wheel_spin: [bad, 0.25, 0.0, 0.0],
                    ..f0
                };
                let fn1 = ReplayFrame {
                    time_s: 1.0 / 30.0,
                    wheel_spin: [0.25, 1.25, 0.0, 0.0],
                    ..fn0
                };
                let fn2 = ReplayFrame {
                    time_s: 2.0 / 30.0,
                    wheel_spin: [1.25, 2.25, 0.0, 0.0],
                    ..fn0
                };
                let nan_rec = ReplayRecording {
                    header: fast_rec.header.clone(),
                    frames: vec![fn0, fn1, fn2],
                };
                let nan_cum = nan_rec.cumulative_wheel_spins();
                let nan_tr = nan_rec.cumulative_wheel_travel_rad();
                assert!(
                    nan_cum[2][0].is_finite() && (nan_cum[2][0] - nan_cum[1][0] - 1.0).abs() < 1e-4,
                    "bad={bad} flags={flags}: non-finite frame 0 must not poison interval 1->2 cumulative spin: {:?}",
                    nan_cum
                );
                assert!(
                    nan_tr[2][0].is_finite() && (nan_tr[2][0] - nan_tr[1][0] - 1.0).abs() < 1e-4,
                    "bad={bad} flags={flags}: non-finite frame 0 must not poison interval 1->2 wheel travel: {:?}",
                    nan_tr
                );
                let dt = 1.0f32 / 30.0;
                for ts in [0.0, dt * 0.5, dt, f32::from_bits(dt.to_bits() + 1), 2.0 * dt] {
                    let sampled = nan_rec.sample_at(ts).expect("sample");
                    assert!(
                        sampled.wheel_spin[0].is_finite(),
                        "bad={bad} flags={flags} t={ts}: sample_at must emit finite render wheel_spin, got {}",
                        sampled.wheel_spin[0]
                    );
                }
                assert!(
                    (nan_rec.sample_at(dt).unwrap().wheel_spin[0] - 0.25).abs() < 1e-5,
                    "bad={bad} flags={flags}: sample_at(DT) must land continuously on 0.25"
                );
            }
        }

        // Exact `0 -> TAU` and `TAU -> 0` braked seam lock must produce exact `0.0` (no f32 residue!).
        assert_eq!(
            unwrap_replay_wheel_delta(
                0.0,
                std::f32::consts::TAU,
                120.0,
                4,
                1.0 / 30.0,
                false,
                Some(120.0 / 3.6 / 30.0),
                true,
            ),
            0.0
        );
        assert_eq!(
            unwrap_replay_wheel_delta(
                std::f32::consts::TAU,
                0.0,
                120.0,
                4,
                1.0 / 30.0,
                false,
                Some(120.0 / 3.6 / 30.0),
                true,
            ),
            0.0
        );

        // Sol R6 #2: Braked tiny creep (`+0.0002 rad`) at 120 km/h @ 30 Hz MUST be invariant under
        // circular phase rotation across the `0 / TAU` seam AND agree continuously with rendering
        // across consecutive brackets (no flat-audio / jump-render mismatch!).
        let disp_120 = 120.0 / 3.6 / 30.0;
        let d_interior = unwrap_replay_wheel_delta(
            0.25,
            0.2502,
            120.0,
            4,
            1.0 / 30.0,
            false,
            Some(disp_120),
            true,
        );
        let d_seam = unwrap_replay_wheel_delta(
            std::f32::consts::TAU - 0.0001,
            0.0001,
            120.0,
            4,
            1.0 / 30.0,
            false,
            Some(disp_120),
            true,
        );
        assert!(
            (d_interior - 0.0002).abs() < 1e-5 && (d_seam - 0.0002).abs() < 1e-5,
            "braked +0.0002 rad creep must be phase-shift invariant across 0/TAU seam: interior={d_interior:.6} seam={d_seam:.6}"
        );
        let fc0 = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 0.0],
            speed_kmh: 120.0,
            gear_idx: 4,
            flags: 0,
            handbrake: 1.0,
            wheel_spin: [0.25, 0.25, 0.25, std::f32::consts::TAU - 0.0001],
            ..f0
        };
        let fc1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            car_origin_phys: [0.0, -disp_120, 0.0],
            wheel_spin: [0.25, 0.25, 0.2508, 0.0001],
            ..fc0
        };
        let fc2 = ReplayFrame {
            time_s: 2.0 / 30.0,
            car_origin_phys: [0.0, -2.0 * disp_120, 0.0],
            wheel_spin: [0.25, 0.25, 0.2516, 0.0003],
            ..fc0
        };
        let creep_rec = ReplayRecording {
            header: fast_rec.header.clone(),
            frames: vec![fc0, fc1, fc2],
        };
        let seam_mid = creep_rec.sample_at(0.5 / 30.0).expect("seam creep mid");
        let seam_mid_dist = (seam_mid.wheel_spin[3] + std::f32::consts::PI)
            .rem_euclid(std::f32::consts::TAU)
            - std::f32::consts::PI;
        assert!(
            seam_mid_dist.abs() < 1e-4,
            "seam creep midpoint must sit at 0 (not PI!), got {}",
            seam_mid.wheel_spin[3]
        );
        let creep_cum = creep_rec.cumulative_wheel_spins();
        assert!((creep_cum[1][2] - 0.2508).abs() < 1e-5 && (creep_cum[2][2] - 0.2516).abs() < 1e-5);

        // Sol R6 #3: Direction reversal `0.25 -> 1.25 -> 0.25` preserves total unsigned tread travel
        // (`[0.0, 1.0, 2.0]`) across a skipped intermediate frame!
        let fr0 = ReplayFrame {
            time_s: 0.0,
            flags: REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
            wheel_spin: [0.25; 4],
            ..f0
        };
        let fr1 = ReplayFrame {
            time_s: 1.0 / 30.0,
            wheel_spin: [1.25; 4],
            ..fr0
        };
        let fr2 = ReplayFrame {
            time_s: 2.0 / 30.0,
            wheel_spin: [0.25; 4],
            ..fr0
        };
        let rev_travel_rec = ReplayRecording {
            header: fast_rec.header,
            frames: vec![fr0, fr1, fr2],
        };
        let tr = rev_travel_rec.cumulative_wheel_travel_rad();
        assert!((tr[0][0] - 0.0).abs() < 1e-5);
        assert!((tr[1][0] - 1.0).abs() < 1e-5);
        assert!((tr[2][0] - 2.0).abs() < 1e-5);
    }

    #[test]
    fn rpl_v8_hgmd_damage_snapshot_and_mr_trailer_roundtrip() {
        let mut snap = RplDamageSnapshot::default();
        assert!(snap.is_pristine());
        assert_eq!(snap.max_zone_deform(), 0.0);
        assert_eq!(snap.detached_panel_count(), 0);

        snap.zones[7][1] = 0.72;
        snap.zones[31][1] = 0.45;
        snap.engine.cylinders[0][3] = 0.85;
        snap.engine.cylinders[2][1] = 0.35;
        snap.engine.oil_level = 0.62;
        snap.engine.oil_pump_health = 0.78;
        snap.engine.oil_cooler_damage = 0.41;
        snap.engine.radiator_damage = 0.55;
        snap.engine.turbo_boost_damage = 0.65;
        snap.engine.turbo_oil_damage = 0.25;
        snap.engine.engine_alive = 1;
        snap.tyres[1][3] = 0.33;
        snap.wheels[0][0] = 0.40;
        snap.wheels[0][1] = 0.22;
        snap.wheels[0][4] = -0.35;
        snap.wheels[0][5] = 0.51;
        snap.shocks = [0.15, 0.25, 0.05, 0.30];
        snap.hinged_panels[0] = [0, 0, 1]; // DoorLeft detached
        snap.hinged_panels[2] = [0, 1, 0]; // Bonnet detached
        snap.mounted_panels[0] = 2; // FrontBumper detached
        snap.mounted_panels[2] = 1; // RearWing loose
        snap.windshield[0] = 0;
        snap.windshield[1] = 0;
        snap.windshield[2] = 0;
        snap.drivetrain.gear_health[2] = 0.55;
        snap.drivetrain.clutch_health = 0.48;
        snap.drivetrain.gearbox_oil_health = 0.60;
        snap.lights[0] = 0;
        snap.lights[1] = 0;
        snap.damage_scale = 0.7;
        snap.damage_rng_seed = 0x1234_5678;
        snap.damage_difficulty = 2;
        snap.active_tyre_compound = 4;
        snap.slot_tyre_compound = 4;
        snap.gameflow_rng_seed = 0xdead_beef;
        snap.gameflow_flags = [3, 2, 1];

        assert!(!snap.is_pristine());
        assert!((snap.max_zone_deform() - 0.72).abs() < 1e-6);
        assert_eq!(snap.detached_panel_count(), 3);

        let raw_hgmd = snap.encode();
        assert_eq!(raw_hgmd.len(), RPL_HGMD_SIZE);
        let parsed_snap = RplDamageSnapshot::parse(&raw_hgmd).expect("parse HGMD snapshot");
        assert_eq!(parsed_snap, snap);

        let mut rec = RplInputRecorder::new();
        rec.push_frame(
            RplControlFrame {
                throttle: 0.9,
                steer: -0.25,
                ..RplControlFrame::default()
            },
            [1.0, 2.0, 3.0],
        );
        rec.push_frame(
            RplControlFrame {
                throttle: 0.9,
                steer: -0.25,
                ..RplControlFrame::default()
            },
            [1.0, 2.0, 3.0],
        );
        let mut rpl = rec.finish(
            "DamagedTest",
            41,
            5,
            1,
            0,
            240,
            Some("((\"CarSetup\" Car (\"Car\" MaxSteeringLock 0.8)))".to_string()),
        );
        rpl.damage_snapshot = Some(snap.clone());
        rpl.replay_info = [12.34, 29.87, 54.12, 8.0, 15.0, 0.5];
        rpl.set_wet_water_override(true);
        rpl.input_hz_override = Some(1000);

        let encoded = rpl.encode_v8();
        assert_eq!(
            u32::from_le_bytes(encoded[0..4].try_into().unwrap()),
            rbr_replay_crc32(&encoded[4..])
        );
        // Verify exact HGMD placement immediately after header+RLE and NMrReplay before RBRX.
        let rle_end = 76 + rpl.packets.len() * 12;
        assert_eq!(&encoded[rle_end..rle_end + RPL_HGMD_SIZE], &raw_hgmd);
        assert_eq!(&encoded[encoded.len() - 16..encoded.len() - 12], b"RBRX");
        let mr_off = encoded.len() - 16 - 12;
        assert_eq!(u32::from_le_bytes(encoded[mr_off..mr_off + 4].try_into().unwrap()), 0);

        let parsed = RplReplayFile::parse(&encoded).expect("parse damaged v8 rpl");
        assert!(parsed.has_damage_block);
        assert_eq!(parsed.damage_snapshot, Some(snap));
        assert_eq!(parsed.replay_info, rpl.replay_info);
        assert_eq!(parsed.embedded_setup_lsp, rpl.embedded_setup_lsp);
        assert_eq!(parsed.wet_water_override, Some(true));
        assert_eq!(parsed.input_hz_override, Some(1000));
        let mr = parsed.mr_replay_trailer.expect("NMrReplay trailer present");
        assert_eq!(mr.version, 0);
        assert_eq!(mr.item_count, 0);
        assert!((mr.time_s - 0.002).abs() < 1e-6);

        // Legacy 12-byte clean-room HGMD stub + IEEE CRC-32 remains readable.
        let mut legacy = Vec::new();
        legacy.extend_from_slice(&0u32.to_le_bytes()); // crc
        legacy.extend_from_slice(&0u32.to_le_bytes()); // size
        legacy.extend_from_slice(&8u32.to_le_bytes()); // v8
        legacy.extend_from_slice(&[b'L'; 15]);
        legacy.push(0);
        for _ in 0..10 {
            legacy.extend_from_slice(&0u32.to_le_bytes());
        }
        legacy.extend_from_slice(&1u32.to_le_bytes()); // rle_count = 1
        legacy.extend_from_slice(&1u32.to_le_bytes()); // total_frames = 1
        legacy.extend_from_slice(&1u16.to_le_bytes());
        legacy.push(0);
        legacy.extend_from_slice(&[0u8; 9]);
        legacy.extend_from_slice(DMGH_MAGIC);
        legacy.extend_from_slice(&3u32.to_le_bytes());
        legacy.extend_from_slice(&0u32.to_le_bytes());
        for _ in 0..6 {
            legacy.extend_from_slice(&0u32.to_le_bytes());
        }
        let len = legacy.len() as u32;
        legacy[4..8].copy_from_slice(&len.to_le_bytes());
        let ieee_crc = rbr_crc32(&legacy[4..]);
        legacy[0..4].copy_from_slice(&ieee_crc.to_le_bytes());
        let parsed_legacy = RplReplayFile::parse(&legacy).expect("parse legacy stub v8 rpl");
        assert!(parsed_legacy.has_damage_block);
        assert!(parsed_legacy.damage_snapshot.is_none());
        assert!(parsed_legacy.mr_replay_trailer.is_none());

        // Audit M5: truncated retail HGMD (num_zones_1 = 64), short 8-byte HGMD, wrong version, and
        // corrupted closing magic must all return Err instead of misparsing as a 12-byte legacy stub.
        let finalize = |buf: &mut Vec<u8>| {
            let l = buf.len() as u32;
            buf[4..8].copy_from_slice(&l.to_le_bytes());
            let crc = rbr_replay_crc32(&buf[4..]);
            buf[0..4].copy_from_slice(&crc.to_le_bytes());
        };
        let mut trunc_hgmd = encoded[..88 + 128].to_vec();
        finalize(&mut trunc_hgmd);
        assert!(RplReplayFile::parse(&trunc_hgmd).is_err(), "truncated 1996-byte HGMD must fail");

        let mut short_hgmd = encoded[..88 + 8].to_vec();
        finalize(&mut short_hgmd);
        assert!(RplReplayFile::parse(&short_hgmd).is_err(), "8-byte HGMD prefix must fail");

        let mut bad_close = encoded.clone();
        bad_close[88 + RPL_HGMD_SIZE - 4..88 + RPL_HGMD_SIZE].copy_from_slice(b"XXXX");
        finalize(&mut bad_close);
        assert!(RplReplayFile::parse(&bad_close).is_err(), "corrupted HGMD closing magic must fail");

        let mut bad_stub_ver = legacy.clone();
        bad_stub_ver[88 + 4..88 + 8].copy_from_slice(&99u32.to_le_bytes());
        finalize(&mut bad_stub_ver);
        assert!(RplReplayFile::parse(&bad_stub_ver).is_err(), "bad version HGMD stub must fail");

        // Audit M6: (a) leading comment/whitespace before `(("CarSetup"` in PTSC round-trips cleanly
        // with NMrReplay intact; (b) unframed `CarSetup\0` consumes its trailing NUL before NMrReplay.
        let mut rpl_ws = rpl.clone();
        rpl_ws.embedded_setup_lsp = Some("; comment\n  ((\"CarSetup\" ((\"Car\" ((\"MaxSteeringLock\" 540))))))".to_string());
        let enc_ws = rpl_ws.encode_v8();
        let parsed_ws = RplReplayFile::parse(&enc_ws).expect("parse PTSC with leading comment/whitespace");
        assert_eq!(parsed_ws.embedded_setup_lsp, rpl_ws.embedded_setup_lsp);
        assert_eq!(parsed_ws.mr_replay_trailer.as_ref().map(|m| m.version), Some(0));

        // Unframed `CarSetup\0` immediately followed by NMrReplay (version=0, item_count=7, time=12.5).
        let mut unframed = Vec::new();
        unframed.extend_from_slice(&encoded[..88 + RPL_HGMD_SIZE + 24]);
        let setup_txt = b"((\"CarSetup\" ((\"Car\" ((\"MaxSteeringLock\" 540))))))\0";
        unframed.extend_from_slice(setup_txt);
        let mr = RplMrReplayTrailer {
            version: 0,
            item_count: 7,
            time_s: 12.5,
            items: Vec::new(),
            raw_payload: vec![1, 2, 3, 4],
        };
        unframed.extend_from_slice(&mr.encode());
        finalize(&mut unframed);
        let parsed_unframed = RplReplayFile::parse(&unframed).expect("parse unframed CarSetup + NMrReplay");
        assert!(parsed_unframed.embedded_setup_lsp.as_deref().unwrap().starts_with("((\"CarSetup\""));
        let mr_out = parsed_unframed.mr_replay_trailer.expect("aligned NMrReplay after NUL-terminated unframed setup");
        assert_eq!(mr_out.item_count, 7);
        assert!((mr_out.time_s - 12.5).abs() < 1e-6);
        assert_eq!(mr_out.raw_payload, vec![1, 2, 3, 4]);

        // Audit L5: Latin-1 replay name & CarSetup text round-trip through encode_v8 -> parse without mojibake.
        let mut rpl_l1 = rpl.clone();
        rpl_l1.name = "Sébastien".to_string();
        rpl_l1.embedded_setup_lsp =
            Some("((\"CarSetup\" ((\"Note\" \"Côte d'Azur\"))))".to_string());
        let parsed_l1 = RplReplayFile::parse(&rpl_l1.encode_v8()).expect("parse Latin-1 v8 rpl");
        assert_eq!(parsed_l1.name, "Sébastien");
        assert_eq!(parsed_l1.embedded_setup_lsp, rpl_l1.embedded_setup_lsp);
    }

    #[test]
    fn rbrrpl_rbrx_stage_wear_and_condition_roundtrip_compat_and_validation() {
        let base_header = ReplayHeader {
            stage_spec: "Maps/track-10_O".to_string(),
            car_path: "Cars/xsara/xsara.sgc".to_string(),
            physics_pack: "c_xsara".to_string(),
            stage_time_s: 42.5,
            penalties_s: 0.0,
            sample_hz: 30.0,
            stage_condition: None,
            stage_wear: None,
        };
        let frame = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [1.0, 2.0, 3.0],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 50.0,
            engine_rpm: 4000.0,
            gear_idx: 3,
            surface_id: 0,
            flags: 0,
            throttle: 0.5,
            brake: 0.0,
            steer: 0.1,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        };

        // 1. Legacy None/None encodes ZERO trailing RBRX bytes and decodes with effective_stage_wear == Normal.
        let legacy_rec = ReplayRecording {
            header: base_header.clone(),
            frames: vec![frame],
        };
        let legacy_bytes = legacy_rec.encode();
        assert!(
            !legacy_bytes.windows(4).any(|w| w == b"RBRX"),
            "None/None header must not emit trailing RBRX bytes"
        );
        let legacy_parsed = ReplayRecording::parse(&legacy_bytes).expect("parse legacy rbrrpl");
        assert_eq!(legacy_parsed.header.stage_wear, None);
        assert_eq!(legacy_parsed.header.stage_condition, None);
        assert_eq!(legacy_parsed.header.effective_stage_wear(), StageWear::Normal);

        // 2. Round-trip Worn + "wet" through RBRX v1 while preserving RBRRPL01 magic & stage hint.
        let worn_rec = ReplayRecording {
            header: ReplayHeader {
                stage_condition: Some("wet".to_string()),
                stage_wear: Some(StageWear::Worn),
                ..base_header
            },
            frames: vec![frame],
        };
        let worn_bytes = worn_rec.encode();
        assert_eq!(&worn_bytes[..8], REPLAY_MAGIC);
        assert_eq!(
            peek_replay_stage_hint_bytes(&worn_bytes, Some(worn_bytes.len() as u64))
                .and_then(|(_, spec)| spec)
                .as_deref(),
            Some("Maps/track-10_O")
        );
        let worn_parsed = ReplayRecording::parse(&worn_bytes).expect("parse RBRX v1 rbrrpl");
        assert_eq!(worn_parsed.header.stage_wear, Some(StageWear::Worn));
        assert_eq!(worn_parsed.header.effective_stage_wear(), StageWear::Worn);
        assert_eq!(worn_parsed.header.stage_condition.as_deref(), Some("wet"));

        // 3. Invalid wear_code > 2 rejected when HAS_WEAR bit is set.
        let mut bad_wear = worn_bytes.clone();
        let rbrx_pos = bad_wear.windows(4).position(|w| w == b"RBRX").unwrap();
        bad_wear[rbrx_pos + 6] = 9;
        assert!(ReplayRecording::parse(&bad_wear).is_err());

        // 4. Truncated RBRX trailer rejected.
        assert!(ReplayRecording::parse(&worn_bytes[..rbrx_pos + 6]).is_err());
        assert!(ReplayRecording::parse(&worn_bytes[..worn_bytes.len() - 1]).is_err());

        // 5. Unknown future RBRX version > 1 gracefully ignored even when shorter than v1 (`Audit C L13`).
        let mut short_future = legacy_bytes.clone();
        short_future.extend_from_slice(b"RBRX");
        short_future.push(2); // 5-byte v2 trailer (no v1 flags/wear bytes)
        let parsed_short = ReplayRecording::parse(&short_future).expect("ignore short RBRX v2");
        assert_eq!(parsed_short.header.stage_wear, None);
        assert_eq!(parsed_short.header.stage_condition, None);

        let mut future_ver = legacy_bytes;
        future_ver.extend_from_slice(b"RBRX");
        future_ver.push(2); // version 2
        future_ver.push(0x01);
        future_ver.push(99);
        let parsed_future = ReplayRecording::parse(&future_ver).expect("ignore unknown RBRX v2");
        assert_eq!(parsed_future.header.stage_wear, None);
        assert_eq!(parsed_future.header.stage_condition, None);
    }

    #[test]
    fn race_stat_history_and_replay_metadata_sidecar_roundtrip() {
        let tmp = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test_race_stat_history");
        let _ = std::fs::remove_dir_all(&tmp);
        let path = RaceStatHistory::default_path(&tmp);
        let mut hist = RaceStatHistory::default();
        let make_entry = |ts: u64, spec: &str, name: &str, car_folder: &str, car_name: &str, cls: &str, time: f32| {
            RaceStatEntry {
                timestamp_unix: ts,
                stage_spec: spec.to_string(),
                stage_name: name.to_string(),
                surface: "Gravel".to_string(),
                length_km: 6.0,
                format: "SingleStage".to_string(),
                car_folder: car_folder.to_string(),
                car_name: car_name.to_string(),
                fia_class: cls.to_string(),
                finish_time_s: time,
                split1_s: Some(time * 0.33),
                split2_s: Some(time * 0.66),
                penalty_s: 0.0,
                transmission: "Sequential".to_string(),
                tyre_compound: "Gravel".to_string(),
                damage_level: "Realistic".to_string(),
                weather: "Clear".to_string(),
                time_of_day: "Day".to_string(),
                profile: "DRIVER".to_string(),
                setup_name: "Default".to_string(),
            }
        };
        hist.record_and_save(
            &path,
            make_entry(1000, "Maps/track-41_O", "Harwood Forest", "XSARA", "Citroen Xsara WRC", "WRC", 245.5),
        )
        .expect("save 1");
        hist.record_and_save(
            &path,
            make_entry(2000, "Maps/track-41_O", "Harwood Forest", "IMPREZA03", "Subaru Impreza WRC", "WRC", 241.2),
        )
        .expect("save 2");
        hist.record_and_save(
            &path,
            make_entry(3000, "Maps/track-10_O", "Rally School", "XSARA", "Citroen Xsara WRC", "WRC", 95.0),
        )
        .expect("save 3");

        let loaded = RaceStatHistory::load(&path);
        assert_eq!(loaded.entries.len(), 3);
        assert_eq!(
            loaded.recent_stage_specs(5),
            vec!["Maps/track-10_O".to_string(), "Maps/track-41_O".to_string()]
        );
        assert_eq!(
            loaded.best_for_stage_and_car("Maps/track-41_O", "XSARA").map(|e| e.finish_time_s),
            Some(245.5)
        );
        assert_eq!(
            loaded.best_for_stage_and_class("Maps/track-41_O", "WRC").map(|e| e.finish_time_s),
            Some(241.2)
        );
        assert_eq!(loaded.recent_for_stage("Maps/track-41_O", 5).len(), 2);

        let rpl_path = tmp.join("replays/nested/test_pb.rbrrpl");
        let sidecar = ReplayMetadataSidecar {
            stage_spec: "Maps/track-41_O".to_string(),
            stage_name: "Côte d'Arbroz; \"Special\"".to_string(),
            car_name: "Citroën Xsara WRC".to_string(),
            fia_class: "WRC".to_string(),
            surface: "Gravel".to_string(),
            finish_time_s: 0.0,
            timestamp_unix: 2000,
            profile: "Jörg;Test".to_string(),
            retired: true,
        };
        sidecar.save_for(&rpl_path).expect("save sidecar creates parent dir");
        let loaded_sc = ReplayMetadataSidecar::load_for(&rpl_path).expect("load sidecar");
        assert_eq!(loaded_sc, sidecar);

        // D1-14: CamerasIniDoc must also preserve UTF-8 section names via `parse_utf8_or_latin1`.
        let cam_utf8 = "[CôteCam]\nFOV=1.0\nNear=0.15\nPos=0.0 1.0 0.0\nTarget=0.0 1.0 -5.0\nUp=0.0 1.0 0.0\nshowExterior=1\n";
        let cam_doc = crate::ini::CamerasIniDoc::parse_bytes(cam_utf8.as_bytes());
        assert!(cam_doc.get("CôteCam").is_some(), "UTF-8 camera section must round-trip cleanly");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn stage1b1_l4_replay_sample_at_uses_exact_retail_0x00492460_slerp() {
        // Retail `RBR!0x00492460` uses exact shortest-arc spherical linear interpolation (`dot <= 0.99999`),
        // NOT NLERP. Between 0° and 150° around Z at t=0.25, exact SLERP yields 37.5°, while NLERP lags ~6.8°.
        let angle_b = 150.0_f32.to_radians();
        let qa = [0.0f32, 0.0, 0.0, 1.0];
        let qb = [0.0f32, 0.0, (angle_b * 0.5).sin(), (angle_b * 0.5).cos()];
        let make_frame = |time_s: f32, orientation_xyzw: [f32; 4]| ReplayFrame {
            time_s,
            car_origin_phys: [0.0; 3],
            orientation_xyzw,
            speed_kmh: 0.0,
            engine_rpm: 0.0,
            gear_idx: 0,
            surface_id: 0,
            flags: 0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        };
        let f0 = make_frame(0.0, qa);
        let f1 = make_frame(1.0, qb);
        let rec = ReplayRecording {
            header: ReplayHeader::default(),
            frames: vec![f0, f1],
        };
        let sampled = rec.sample_at(0.25).expect("sampled frame");
        let got_angle = 2.0 * sampled.orientation_xyzw[2].atan2(sampled.orientation_xyzw[3]);
        let expected_angle = 37.5_f32.to_radians();
        assert!(
            (got_angle - expected_angle).abs() < 1e-4,
            "L4: ReplayRecording::sample_at must use exact SLERP (expected {:.4} rad, got {:.4} rad)",
            expected_angle,
            got_angle
        );
    }

    #[test]
    fn bundle4_nmrreplay_v8_typed_codec_roundtrip_and_deform_tiles() {
        let body_state_a = MrBodyState {
            pos_xyzw: [10.0, 20.0, 3.5, 1.0],
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let mut raw_body = Vec::new();
        mr_write_body_state(&mut raw_body, &body_state_a);
        assert_eq!(raw_body.len(), 32);
        // Retail `0x0060d2b0`/`0x0060d470` wire order: +0x00 = pos_xyzw, +0x10 = quat_xyzw.
        assert_eq!(f32::from_le_bytes(raw_body[0..4].try_into().unwrap()), 10.0);
        assert_eq!(f32::from_le_bytes(raw_body[16..20].try_into().unwrap()), 0.0);
        assert_eq!(f32::from_le_bytes(raw_body[28..32].try_into().unwrap()), 1.0);
        let body_state_b = MrBodyState {
            pos_xyzw: [11.0, 21.0, 3.6, 1.0],
            quat_xyzw: [0.0, 0.0, 0.70710677, 0.70710677],
        };
        let car = MrReplayCar {
            base: MrReplayBody {
                item_id: 1,
                flags_or_meta: 0x05,
                inactive_flag: 0,
                body_stream: MrReplayStream {
                    sample_step_ticks: 2,
                    samples: vec![body_state_a, body_state_b],
                    discontinuities: vec![MrReplayDisco {
                        event_tick: 10,
                        disco_tick: 11,
                        before: body_state_a,
                        after: body_state_b,
                        active_flag: 1,
                    }],
                },
            },
            drive_stream: MrReplayStream {
                sample_step_ticks: 2,
                samples: vec![MrDriveData {
                    engine_rpm_or_state: 6200.0,
                    field_384: 0.85,
                    field_37c: 0.12,
                }],
                discontinuities: vec![MrReplayDisco {
                    event_tick: 4,
                    disco_tick: 4,
                    before: MrDriveData {
                        engine_rpm_or_state: 1000.0,
                        field_384: 0.0,
                        field_37c: 0.0,
                    },
                    after: MrDriveData {
                        engine_rpm_or_state: 5000.0,
                        field_384: 1.0,
                        field_37c: 0.5,
                    },
                    active_flag: 1,
                }],
            },
            suspension_stream: MrReplayStream {
                sample_step_ticks: 2,
                samples: vec![MrSuspensionData {
                    wheel_deflection: [0.1, 0.11, 0.12, 0.13],
                    spin_or_steer: [1.0, 1.1, 1.2, 1.3],
                }],
                discontinuities: Vec::new(),
            },
            gear_events: vec![MrGearChangeEvent {
                tick: 50,
                gear_state0: 1,
                prev_gear: 2,
                shift_time_s: 0.14,
                next_gear: 3,
            }],
            deform_blocks: vec![MrDeformBlockEvent {
                tick: 60,
                block_idx: 5,
                zones_u8: [0, 128, 255, 64],
            }],
            car_damage_signals: vec![MrCarDamageSignalEvent {
                tick: 60,
                payload: [0xAB; 80],
            }],
            wheel_damages: vec![MrWheelDamageEvent {
                tick: 61,
                wheel_idx: 2,
                values: [0.1, 0.2, 0.3, 0.4, 0.5],
            }],
        };
        let hinged = MrReplayHingedBody {
            hinge_stream: MrReplayStream {
                sample_step_ticks: 5,
                samples: vec![MrHingeState {
                    tick: 0,
                    angle_rad: 0.42,
                }],
                discontinuities: vec![MrReplayDisco {
                    event_tick: 15,
                    disco_tick: 15,
                    before: MrHingeState {
                        tick: 15,
                        angle_rad: 0.1,
                    },
                    after: MrHingeState {
                        tick: 15,
                        angle_rad: 0.9,
                    },
                    active_flag: 1,
                }],
            },
            hinge_status_events: vec![MrHingeStatusEvent {
                tick: 15,
                status: 1,
            }],
            base: MrReplayBody {
                item_id: 9,
                flags_or_meta: 0,
                inactive_flag: 1,
                body_stream: MrReplayStream {
                    sample_step_ticks: 5,
                    samples: vec![body_state_a],
                    discontinuities: Vec::new(),
                },
            },
        };
        let wheel_body = MrReplayBody {
            item_id: 2,
            flags_or_meta: 0,
            inactive_flag: 0,
            body_stream: MrReplayStream {
                sample_step_ticks: 2,
                samples: vec![body_state_b],
                discontinuities: Vec::new(),
            },
        };
        let trailer = RplMrReplayTrailer {
            version: 0,
            item_count: 3,
            time_s: 14.25,
            items: vec![
                MrReplayItem::Car { dir_id: 100, car },
                MrReplayItem::HingedBody {
                    dir_id: 200,
                    hinged,
                },
                MrReplayItem::Body {
                    dir_id: 300,
                    body: wheel_body,
                },
            ],
            raw_payload: Vec::new(),
        };
        let bytes = trailer.encode();
        let parsed = RplMrReplayTrailer::parse(&bytes).expect("parse typed NMrReplay");
        assert_eq!(parsed.version, 0);
        assert_eq!(parsed.item_count, 3);
        assert!((parsed.time_s - 14.25).abs() < 1e-6);
        assert_eq!(parsed.items, trailer.items);

        // Verify all 16 SDeformBlock 2x2 tiles cover 0..64 uniquely without overlap (`0x00618e70`).
        let mut seen = [false; 64];
        for blk in 0..16u8 {
            let ev = MrDeformBlockEvent {
                tick: 0,
                block_idx: blk,
                zones_u8: [0, 51, 153, 255],
            };
            let idxs = ev.zone_indices();
            for &z in &idxs {
                assert!(!seen[z], "duplicate deform zone {z}");
                seen[z] = true;
            }
            let dq = ev.dequantize();
            assert!((dq[0] - 0.0).abs() < 1e-6);
            assert!((dq[1] - 0.2).abs() < 1e-4);
            assert!((dq[3] - 1.0).abs() < 1e-6);
        }
        assert!(seen.iter().all(|&b| b));

        // Verify `0x0060cc90` interpolation helper.
        assert_eq!(mr_sample_interp_fraction(10, 5), (2, 2, 0.0));
        let (i0, i1, f) = mr_sample_interp_fraction(12, 5);
        assert_eq!((i0, i1), (2, 3));
        assert!((f - 0.4).abs() < 1e-6);
    }

    #[test]
    fn residual_live_ghost_double_buffer_ghc_encoder_and_mr_replay_live_recorder() {
        // 1. `LiveGhostDoubleBuffer` (`0x004925f0`/`2b10`/`2ca0`/`2d60`) + `encode_ghc` (`0x00492eb0`).
        let mut buf = LiveGhostDoubleBuffer::new();
        assert!(buf.has_active_ghost().is_none());
        let samples_a = vec![
            GhoPoseSample {
                time_s: 0.0,
                pos_phys: [1.0, 2.0, 3.0],
                rot_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            GhoPoseSample {
                time_s: 1.0,
                pos_phys: [1.5, 2.25, 3.0],
                rot_xyzw: [0.0, 0.0, 0.1, 0.995],
            },
        ];
        buf.begin_run(41, 5);
        assert!(buf.record_samples(&samples_a));
        // DNF must NOT promote write slot to active playback ghost.
        assert!(!buf.commit_end_race(120.0, true));
        assert!(buf.has_active_ghost().is_none());

        // First valid finish promotes write slot immediately and appends 4-byte 0x0000_0000 sentinel.
        buf.begin_run(41, 5);
        assert!(buf.record_samples(&samples_a));
        assert!(buf.commit_end_race(180.5, false));
        assert_eq!(buf.has_active_ghost(), Some((41, 5)));
        let (pb_slice, st, car, best_t) = buf.active_playback_slice().expect("active ghost");
        assert_eq!((st, car), (41, 5));
        assert!((best_t - 180.5).abs() < 1e-4);
        assert!(pb_slice.ends_with(&[0, 0, 0, 0]));

        // Slower run on same stage must NOT overwrite faster playback ghost.
        buf.begin_run(41, 5);
        assert!(buf.record_samples(&samples_a));
        assert!(!buf.commit_end_race(185.0, false));
        assert!((buf.active_playback_slice().unwrap().3 - 180.5).abs() < 1e-4);

        // Faster run on same stage promotes & swaps slots.
        buf.begin_run(41, 2);
        assert!(buf.record_samples(&samples_a));
        assert!(buf.commit_end_race(172.25, false));
        assert_eq!(buf.has_active_ghost(), Some((41, 2)));

        // Different stage promotes even if slower.
        buf.begin_run(10, 3);
        assert!(buf.record_samples(&samples_a));
        assert!(buf.commit_end_race(250.0, false));
        assert_eq!(buf.has_active_ghost(), Some((10, 3)));

        // `.ghc` binary writer round-trip (`0x00492eb0`) + 1-bit CRC rejection.
        let meta = GhcHeaderMeta {
            stage_id: 10,
            car_slot: 3,
            weather_preset: 4,
            time_of_day: 2,
            cloud_cover: 1,
            sky_mood: 3,
            surface_age: 0,
            wetness_enum: 2,
            precip_intensity: 0.75,
            weather_extra_f32: 12.5,
        };
        let mut ghc = buf.encode_active_ghc(&meta).expect("encode active ghc");
        assert_eq!(u32::from_le_bytes(ghc[8..12].try_into().unwrap()), GHC_MAGIC);
        let parsed = GhoGhostFile::parse(&ghc).expect("parse encoded ghc");
        assert!(parsed.is_ghc);
        assert_eq!(parsed.stage_id, 10);
        assert_eq!(parsed.car_slot, 3);
        assert_eq!(parsed.ghc_meta, Some(meta));
        assert_eq!(parsed.samples.len(), samples_a.len());
        // Direct `GhoGhostFile::encode_ghc` round-trip too.
        let ghc_direct = parsed.encode_ghc(&meta);
        assert_eq!(GhoGhostFile::parse(&ghc_direct).unwrap().ghc_meta, Some(meta));
        // 1-bit flip breaks `rbr_replay_crc32`.
        ghc[20] ^= 0x01;
        assert!(GhoGhostFile::parse(&ghc).is_err());

        buf.reset();
        assert!(buf.has_active_ghost().is_none());

        // 2. `MrReplayLiveRecorder` (`0x00615fb0`/`0x0061e1b0`/`0x0061f4d0`).
        let mut rec = MrReplayLiveRecorder::new();
        rec.register_car(100, 1);
        rec.register_body(200, 2);
        let mut dmg_lo = [0u8; 80];
        dmg_lo[16..20].copy_from_slice(&2.5f32.to_le_bytes());
        dmg_lo[0] = 0xAA;
        let mut dmg_hi = [0u8; 80];
        dmg_hi[16..20].copy_from_slice(&9.0f32.to_le_bytes());
        dmg_hi[0] = 0xBB;
        let mut dmg_eq = [0u8; 80];
        dmg_eq[16..20].copy_from_slice(&9.0f32.to_le_bytes());
        dmg_eq[0] = 0xCC;
        let gear_ev = MrGearChangeEvent {
            tick: 12,
            gear_state0: 1,
            prev_gear: 2,
            shift_time_s: 0.08,
            next_gear: 3,
        };
        // When `recording == false`, both handlers are no-ops.
        assert!(!rec.on_car_damage_signal(dmg_hi));
        assert!(!rec.on_gear_change_signal(100, gear_ev));

        rec.set_recording(true);
        assert!(rec.on_car_damage_signal(dmg_lo));
        assert!(rec.on_car_damage_signal(dmg_hi)); // strictly greater 9.0 > 2.5 replaces
        assert!(!rec.on_car_damage_signal(dmg_eq)); // equal 9.0 does NOT replace (`>`)
        rec.flush_tick(5, 0.25);

        // Gear change accepted for Car (100), ignored for Body (200) and unknown (999).
        assert!(rec.on_gear_change_signal(100, gear_ev));
        assert!(!rec.on_gear_change_signal(200, gear_ev));
        assert!(!rec.on_gear_change_signal(999, gear_ev));

        let trailer = rec.to_trailer();
        let reparsed = RplMrReplayTrailer::parse(&trailer.encode()).expect("roundtrip trailer");
        let MrReplayItem::Car { car, .. } = &reparsed.items[0] else {
            panic!("expected Car item");
        };
        assert_eq!(car.car_damage_signals.len(), 1);
        assert_eq!(car.car_damage_signals[0].payload[0], 0xBB);
        assert_eq!(car.gear_events, vec![gear_ev]);
    }

    #[test]
    fn a1_o6_7_sample_at_and_parse_sanitize_all_nonfinite_frame_fields() {
        let bad_frame = ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [f32::NAN, f32::INFINITY, 1.0],
            orientation_xyzw: [f32::NAN, 0.0, 0.0, 1.0],
            speed_kmh: f32::NAN,
            engine_rpm: f32::NEG_INFINITY,
            gear_idx: 2,
            surface_id: 0,
            flags: 0,
            throttle: f32::NAN,
            brake: f32::INFINITY,
            steer: f32::NAN,
            handbrake: f32::NAN,
            wheel_steer: [f32::NAN; 4],
            wheel_spin: [f32::NAN; 4],
            wheel_jounce: [f32::INFINITY; 4],
        };
        let good_frame = ReplayFrame {
            time_s: 1.0,
            car_origin_phys: [10.0, 20.0, 3.0],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 80.0,
            engine_rpm: 4000.0,
            gear_idx: 2,
            surface_id: 0,
            flags: 0,
            throttle: 0.5,
            brake: 0.0,
            steer: 0.2,
            handbrake: 0.0,
            wheel_steer: [0.1; 4],
            wheel_spin: [2.0; 4],
            wheel_jounce: [0.05; 4],
        };
        let rec = ReplayRecording {
            header: ReplayHeader::default(),
            frames: vec![bad_frame, good_frame],
        };
        for t in [0.0, 0.5, 1.0] {
            let s = rec.sample_at(t).expect("sample");
            assert!(s.car_origin_phys.iter().all(|v| v.is_finite()), "t={t}: pos");
            assert!(s.orientation_xyzw.iter().all(|v| v.is_finite()), "t={t}: quat");
            assert!(s.speed_kmh.is_finite() && s.engine_rpm.is_finite());
            assert!(s.throttle.is_finite() && s.brake.is_finite() && s.steer.is_finite() && s.handbrake.is_finite());
            assert!(s.wheel_steer.iter().all(|v| v.is_finite()));
            assert!(s.wheel_spin.iter().all(|v| v.is_finite()));
            assert!(s.wheel_jounce.iter().all(|v| v.is_finite()));
        }
        // Round-trip via `encode`/`parse` also sanitizes non-finite fields at decode time.
        let encoded = rec.encode();
        let reparsed = ReplayRecording::parse(&encoded).expect("parse encoded");
        assert!(reparsed.frames[0].car_origin_phys.iter().all(|v| v.is_finite()));
        assert_eq!(reparsed.frames[0].orientation_xyzw, [0.0, 0.0, 0.0, 1.0]);
    }
}
