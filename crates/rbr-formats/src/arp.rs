//! Clean-room parser for Richard Burns Rally `.arp` (`LPRA` v3 `CAnimatedReplayManager`)
//! multi-channel animated replay recordings.
//!
//! Layout derived independently from `RichardBurnsRally_SSE.exe` (`0x005fdfa0..0x005fe187`,
//! `0x005fb980`, `0x005fc5a0`, `0x005f95c0`, `0x005fd2c0`) and verified to exact EOF across
//! all 14 shipped `.arp` files (`3` in `sescenes/` and `11` in `ghosts.rbz::Ghosts/rse*.arp`).

use crate::reader::Reader;
use crate::replay::{REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN, ReplayFrame, ReplayHeader, ReplayRecording};
use crate::{FormatError, Result};

/// 4-byte file signature for `.arp` files (`0x4152504c`, little-endian `'ARPL'`).
pub const ARP_MAGIC: [u8; 4] = *b"LPRA";
/// Supported `.arp` format version (`0x005fe055`).
pub const ARP_VERSION: u32 = 3;
/// Entity type ID for `CAnimatedReplayCar` (`0x005fe070`).
pub const ARP_ENTITY_CAR: u32 = 0;
/// `CAnimatedReplayBody` (`channel 0`) sampling interval in seconds (`12.5 Hz`, `0x005fb76e`).
pub const ARP_BODY_DT_S: f32 = 0.08;
/// `CAnimatedReplayCar` wheel (`channel 1`) sampling interval in seconds (`25 Hz`, `0.04 s`, `0x005fd2c0`).
pub const ARP_WHEEL_DT_S: f32 = 0.04;
/// `CAnimatedReplayCar` steering (`channel 2`) sampling interval in seconds (`3.125 Hz`, `0.32 s`).
pub const ARP_STEER_DT_S: f32 = 0.32;
/// Retail `0x0072ba84` inverse byte scale (`1.0 / 255.0`) used by `0x005ff770` & `0x005ff790`.
const ARP_U8_INV_255: f32 = 1.0 / 255.0;
/// `E88_Quant1` (`0x005f9b00`) inverse byte scale (`1.0 / 127.5`).
const ARP_STEER_BYTE_SCALE: f32 = 1.0 / 127.5;
/// Size in bytes of the `CAnimatedReplayCar` header (`16 B` + `4 × 160 B` wheel descriptors).
pub const ARP_CAR_HEADER_BYTES: usize = 16 + 4 * 160;
/// Stride in bytes of a single `channel 0` (`CAnimatedReplayBody`) pose sample.
pub const ARP_BODY_FRAME_BYTES: usize = 32;
/// Fixed scale factor converting signed 16-bit quaternion components back to unit floats.
const QUAT_I16_INV_SCALE: f32 = 1.0 / 32767.0;
/// Defensive upper bound on entity/block/event counts to prevent OOM on corrupted headers.
const MAX_ARP_ENTITIES: u32 = 256;
const MAX_ARP_BLOCKS: u32 = 4096;
const MAX_ARP_EVENTS: u32 = 65_536;

/// Returns the known per-sample byte stride for a `CAnimatedReplayCar` channel ID (`0..=12`),
/// or `None` for unknown future channels.
#[must_use]
pub const fn channel_sample_stride(channel_id: u32) -> Option<usize> {
    match channel_id {
        0 => Some(32),     // CAnimatedReplayBody (pos + quat_i16 + tail)
        1 | 3 => Some(8),  // drivetrain/controls & CSigEngineNoise (2× body rate)
        2 => Some(1),      // steering/RPM low-rate channel (0.25× body rate, 1024×1 B slab)
        4..=11 => Some(6), // 4-wheel CSigTyreNoise + CSigTireParticles (0.5× body rate)
        12 => Some(14),    // extra drivetrain/surface signal (present in Ghosts/rse5.arp)
        _ => None,
    }
}

/// Decoded world-space car body pose sample from `channel 0` (`CAnimatedReplayBody`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArpBodyFrame {
    /// Sample timestamp in seconds (`frame_index as f32 * ARP_BODY_DT_S`).
    pub time_s: f32,
    /// World-space car position `(x, y, z)` in RBR right-handed Z-up coordinates.
    pub position: [f32; 3],
    /// Raw signed 16-bit quantized quaternion components `[x, y, z, w]`.
    pub raw_quat_i16: [i16; 4],
    /// Dequantized orientation quaternion `[x, y, z, w]` (`raw_quat_i16 / 32767.0`).
    pub quat_xyzw: [f32; 4],
    /// Trailing 8 bytes (`+0x18..+0x20`) of the 32-byte body frame record.
    pub tail: [u8; 8],
}

/// One fixed-capacity channel data slab inside an [`ArpEntity`].
#[derive(Debug, Clone, PartialEq)]
pub struct ArpBlock {
    /// Channel index (`0..=12` for `CAnimatedReplayCar`).
    pub channel_id: u32,
    /// Sequential slab/chunk index (or padding in single-slab channels).
    pub chunk_index: u32,
    /// Number of active samples populated inside `payload`.
    pub sample_count: u32,
    /// Fixed slab capacity in bytes.
    pub payload_len: u32,
    /// Raw channel slab bytes (`payload.len() == payload_len as usize`).
    pub payload: Vec<u8>,
}

/// Decoded `CAnimatedReplayCar` 656-byte entity header (`0x005fb980`).
#[derive(Debug, Clone, PartialEq)]
pub struct ArpCarHeader {
    /// Leading `f32` stored at `[car + 0x268]` (typically `-0.056` in shipped files).
    pub base_param_f32: f32,
    /// Raw 4 × 160-byte wheel/suspension initialization descriptors (`0x005ff460`).
    pub wheel_descriptors: [[u8; 160]; 4],
}

impl ArpCarHeader {
    /// Decodes each wheel's suspension `max_travel` (`f32` at `+0x08` inside each 160-byte wheel
    /// descriptor, `RBR!0x005ff460` / `0x005ff770`), falling back to `1.0` for non-finite values.
    #[must_use]
    pub fn wheel_max_travel(&self) -> [f32; 4] {
        std::array::from_fn(|w| {
            let desc = &self.wheel_descriptors[w];
            let v = f32::from_le_bytes([desc[8], desc[9], desc[10], desc[11]]);
            if v.is_finite() && v > 0.0 {
                v.clamp(0.01, 5.0)
            } else {
                1.0
            }
        })
    }
    /// Decodes each wheel's retail MacPherson strut rest geometry `(top_mount_z, kingpin_offset,
    /// min_strut_len)` from `+0x34`, `+0x88`, and `+0x8c` of each 160-byte wheel descriptor
    /// (`RBR!0x005ff460` -> `0x005ff830` / `0x005ffa02..0x005ffa84`). Returns `None` for any wheel
    /// whose descriptor does not carry valid positive strut geometry.
    #[must_use]
    pub fn wheel_strut_geometry(&self) -> [Option<(f32, f32, f32)>; 4] {
        std::array::from_fn(|w| {
            let desc = &self.wheel_descriptors[w];
            let top_z = f32::from_le_bytes([desc[0x34], desc[0x35], desc[0x36], desc[0x37]]);
            let kingpin_c0 = f32::from_le_bytes([desc[0x88], desc[0x89], desc[0x8a], desc[0x8b]]);
            let min_strut_c4 = f32::from_le_bytes([desc[0x8c], desc[0x8d], desc[0x8e], desc[0x8f]]);
            if top_z.is_finite()
                && kingpin_c0.is_finite()
                && min_strut_c4.is_finite()
                && top_z > 0.05
                && min_strut_c4 > 0.05
            {
                Some((top_z, kingpin_c0, min_strut_c4))
            } else {
                None
            }
        })
    }

    /// Converts raw `ch1` strut extension (`s = jounce_u8 * max_travel / 255.0`, `RBR!0x005ff770`)
    /// into relative vertical wheel jounce offset in meters from 1G static ride height (`+` moves
    /// wheel up into the wheel arch, matching `Renderer::set_vehicle_pose`) using the retail
    /// effective strut length `L_eff = sqrt((s + c4)^2 + c0^2)` (`RBR!0x005ffa02..0x005ffa84`).
    #[must_use]
    pub fn strut_travel_to_visual_jounce(&self, strut_travel_m: [f32; 4]) -> [f32; 4] {
        let geom = self.wheel_strut_geometry();
        std::array::from_fn(|w| {
            if let Some((top_z, c0, c4)) = geom[w] {
                let l_eff = (strut_travel_m[w] + c4).hypot(c0);
                (top_z - l_eff).clamp(-0.18, 0.22)
            } else {
                0.0
            }
        })
    }
}

/// Direct sampled car pose from an `.arp` recording (`RBR!0x005f8e80`, `0x005ff770`, `0x005ff790`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArpPoseSample {
    /// Sample timestamp in seconds (clamped to `[0, duration_s]` when `stay_on_last_frame = true`).
    pub time_s: f32,
    /// Car body world origin in RBR RH Z-up coordinates.
    pub position_phys: [f32; 3],
    /// Normalized unit body orientation quaternion `[x, y, z, w]` in RBR RH Z-up coordinates.
    pub quat_xyzw: [f32; 4],
    /// Raw decoded `channel 1` strut extension in meters (`jounce_u8 * max_travel / 255.0`, `0x005ff770`).
    pub wheel_strut_travel_m: [f32; 4],
    /// Relative per-wheel vertical jounce offset from 1G static ride height in meters (`+` = wheel up,
    /// derived via `RBR!0x005ffa02..0x005ffa84` `top_mount_z - hypot(s + min_strut_len, kingpin)`).
    pub wheel_jounce: [f32; 4],
    /// Per-wheel rotation angle in radians (`spin_u8 * 2π / 255.0`, `0x005ff790`).
    pub wheel_spin: [f32; 4],
    /// Per-wheel steer angle in radians (front pair from `channel 2`, rear pair `0.0`).
    pub wheel_steer: [f32; 4],
}

/// Single entity record in an `.arp` file.
#[derive(Debug, Clone, PartialEq)]
pub struct ArpEntity {
    /// Entity type ID (`0` = `CAnimatedReplayCar`).
    pub entity_type: u32,
    /// Entity parameter word (`[car + 0x04]`).
    pub param: u32,
    /// Declared total entity byte size (including its 16-byte entity header).
    pub byte_size: u32,
    /// Declared channel block count.
    pub block_count: u32,
    /// Parsed car header when `entity_type == ARP_ENTITY_CAR`.
    pub car_header: Option<ArpCarHeader>,
    /// Channel data blocks for `CAnimatedReplayCar` entities.
    pub blocks: Vec<ArpBlock>,
    /// Decoded chronological body pose samples assembled from all `channel 0` blocks.
    pub body_frames: Vec<ArpBodyFrame>,
    /// Raw skipped payload for unknown non-car entity types (`entity_type != 0`).
    pub raw_unknown_payload: Vec<u8>,
}

impl ArpEntity {
    /// Total duration covered by decoded `channel 0` body frames, in seconds.
    #[must_use]
    pub fn duration_s(&self) -> f32 {
        if self.body_frames.len() <= 1 {
            0.0
        } else {
            (self.body_frames.len() - 1) as f32 * ARP_BODY_DT_S
        }
    }

    /// Concatenated 8-byte `channel 1` (`25 Hz`, 4 wheels × `[jounce_u8, spin_u8]`) samples
    /// (`RBR!0x005fd2c0`, `0x005ff770`, `0x005ff790`).
    #[must_use]
    pub fn wheel_ch1_samples(&self) -> Vec<[u8; 8]> {
        let mut out = Vec::new();
        for blk in &self.blocks {
            if blk.channel_id == 1 {
                let max_n = (blk.sample_count as usize).min(blk.payload.len() / 8);
                out.reserve(max_n);
                for i in 0..max_n {
                    let s = &blk.payload[i * 8..i * 8 + 8];
                    out.push([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]);
                }
            }
        }
        out
    }

    /// Samples decoded `channel 1` wheel jounce (m) and spin (rad) at `time_s` matching
    /// `RBR!0x005f8e80` (clamped at final sample when `stay_on_last_frame = true`), `0x005ff770`,
    /// and `0x005ff790`.
    #[must_use]
    pub fn sample_wheels_at(&self, time_s: f32, stay_on_last_frame: bool) -> Option<([f32; 4], [f32; 4])> {
        let samples = self.wheel_ch1_samples();
        if samples.is_empty() || !time_s.is_finite() {
            return None;
        }
        let max_travel = self
            .car_header
            .as_ref()
            .map_or([1.0; 4], ArpCarHeader::wheel_max_travel);
        let dur = (samples.len().saturating_sub(1)) as f32 * ARP_WHEEL_DT_S;
        let t = if stay_on_last_frame || dur <= 0.0 {
            time_s.clamp(0.0, dur)
        } else {
            time_s.rem_euclid(dur)
        };
        let q = (t / ARP_WHEEL_DT_S).clamp(0.0, (samples.len() - 1) as f32);
        let i0 = (q.floor() as usize).min(samples.len() - 1);
        let i1 = (i0 + 1).min(samples.len() - 1);
        let frac = (q - i0 as f32).clamp(0.0, 1.0);
        let a = samples[i0];
        let b = samples[i1];
        let tau = std::f32::consts::TAU;
        let mut jounce = [0.0f32; 4];
        let mut spin = [0.0f32; 4];
        for w in 0..4 {
            let j0 = f32::from(a[w * 2]) * max_travel[w] * ARP_U8_INV_255;
            let j1 = f32::from(b[w * 2]) * max_travel[w] * ARP_U8_INV_255;
            jounce[w] = j0 + (j1 - j0) * frac;
            let s0 = f32::from(a[w * 2 + 1]) * tau * ARP_U8_INV_255;
            let s1 = f32::from(b[w * 2 + 1]) * tau * ARP_U8_INV_255;
            // Shortest angular interpolation across the 0..2π wrap seam.
            let mut ds = s1 - s0;
            if ds > std::f32::consts::PI {
                ds -= tau;
            } else if ds < -std::f32::consts::PI {
                ds += tau;
            }
            spin[w] = (s0 + ds * frac).rem_euclid(tau);
        }
        Some((jounce, spin))
    }

    /// Concatenated signed `i8` steering samples from `channel 2` (`RF-15`).
    #[must_use]
    pub fn steer_samples(&self) -> Vec<i8> {
        let mut out = Vec::new();
        for blk in &self.blocks {
            if blk.channel_id == 2 {
                let n = (blk.sample_count as usize).min(blk.payload.len());
                out.extend(blk.payload[..n].iter().map(|&b| b as i8));
            }
        }
        out
    }

    /// Samples decoded `channel 2` steering (`E88_Quant1` `0x005f9b00` × `head.base_param_f32`)
    /// at timestamp `time_s`, returning `(normalized_steer_in_neg1_pos1, scaled_steer)` (`RF-15`).
    #[must_use]
    pub fn sample_steer_at(&self, time_s: f32) -> Option<(f32, f32)> {
        let head = self.car_header.as_ref()?;
        let samples = self.steer_samples();
        if samples.is_empty() || !time_s.is_finite() {
            return None;
        }
        let q = (time_s.max(0.0) / ARP_STEER_DT_S).min((samples.len() - 1) as f32);
        let i0 = (q.floor() as usize).min(samples.len() - 1);
        let i1 = (i0 + 1).min(samples.len() - 1);
        let frac = (q - i0 as f32).clamp(0.0, 1.0);
        let v0 = f32::from(samples[i0]) * ARP_STEER_BYTE_SCALE;
        let v1 = f32::from(samples[i1]) * ARP_STEER_BYTE_SCALE;
        let norm_raw = v0 + (v1 - v0) * frac;
        let scale = if head.base_param_f32.is_finite() {
            head.base_param_f32
        } else {
            0.0
        };
        let scaled = norm_raw * scale;
        let sign = if scale < 0.0 { -1.0 } else { 1.0 };
        Some(((norm_raw * sign).clamp(-1.0, 1.0), scaled))
    }

    /// Total polyline distance traveled across decoded `channel 0` body frames, in meters.
    #[must_use]
    pub fn path_length_m(&self) -> f32 {
        let total: f64 = self
            .body_frames
            .windows(2)
            .map(|w| dist3_f32_safe(w[0].position, w[1].position))
            .sum();
        if total.is_finite() {
            total.min(f64::from(f32::MAX)) as f32
        } else {
            f32::MAX
        }
    }
}

/// Overflow-safe 3D Euclidean distance between two `f32` points computed in `f64` (never overflows
/// to `+Inf` even for adversarial coordinates near `±f32::MAX`).
#[inline]
fn dist3_f32_safe(a: [f32; 3], b: [f32; 3]) -> f64 {
    let dx = f64::from(b[0]) - f64::from(a[0]);
    let dy = f64::from(b[1]) - f64::from(a[1]);
    let dz = f64::from(b[2]) - f64::from(a[2]);
    let d = (dx * dx + dy * dy + dz * dz).sqrt();
    if d.is_finite() { d } else { 0.0 }
}

/// Trailing 8-byte event entry at the end of an `.arp` file (`0x005fe187`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArpEvent {
    pub words: [u32; 2],
}

/// Fully parsed `.arp` (`LPRA` v3) animated replay container.
#[derive(Debug, Clone, PartialEq)]
pub struct ArpFile {
    pub version: u32,
    pub entities: Vec<ArpEntity>,
    pub events: Vec<ArpEvent>,
    /// Number of unconsumed trailing bytes after the declared `event_count * 8` trailer (`0` for all valid files).
    pub trailing_bytes: usize,
}

impl ArpFile {
    /// Parses a binary `.arp` (`LPRA` v3) payload with full bounds and stride validation.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let mut r = Reader::new(bytes);
        let magic = r.read_array::<4>()?;
        if magic != ARP_MAGIC {
            return Err(FormatError::InvalidMagic {
                expected: "LPRA",
                actual: String::from_utf8_lossy(&magic).into_owned(),
            });
        }
        let version = r.read_u32()?;
        if version != ARP_VERSION {
            return Err(FormatError::UnsupportedVersion {
                format: "ARP",
                version,
            });
        }
        let entity_count = r.read_u32()?;
        let event_count = r.read_u32()?;
        if entity_count > MAX_ARP_ENTITIES {
            return Err(FormatError::InvalidData {
                context: "ARP",
                detail: format!("entity_count {entity_count} exceeds limit {MAX_ARP_ENTITIES}"),
            });
        }
        if event_count > MAX_ARP_EVENTS {
            return Err(FormatError::InvalidData {
                context: "ARP",
                detail: format!("event_count {event_count} exceeds limit {MAX_ARP_EVENTS}"),
            });
        }

        let mut entities = Vec::with_capacity(entity_count as usize);
        for entity_idx in 0..entity_count {
            let entity_start = r.pos();
            let entity_type = r.read_u32()?;
            let param = r.read_u32()?;
            let byte_size = r.read_u32()?;
            let block_count = r.read_u32()?;

            if (byte_size as usize) < 16 {
                return Err(FormatError::InvalidData {
                    context: "ARP",
                    detail: format!(
                        "entity[{entity_idx}] byte_size {byte_size} smaller than 16-byte entity header"
                    ),
                });
            }
            let entity_end = entity_start
                .checked_add(byte_size as usize)
                .ok_or(FormatError::InvalidData {
                    context: "ARP",
                    detail: format!("entity[{entity_idx}] byte_size overflow"),
                })?;
            if entity_end > bytes.len() {
                return Err(FormatError::UnexpectedEof {
                    offset: entity_start,
                    needed: byte_size as usize,
                    available: bytes.len().saturating_sub(entity_start),
                });
            }

            if entity_type == ARP_ENTITY_CAR {
                if block_count > MAX_ARP_BLOCKS {
                    return Err(FormatError::InvalidData {
                        context: "ARP",
                        detail: format!(
                            "entity[{entity_idx}] block_count {block_count} exceeds limit {MAX_ARP_BLOCKS}"
                        ),
                    });
                }
                if (byte_size as usize) < 16 + ARP_CAR_HEADER_BYTES {
                    return Err(FormatError::InvalidData {
                        context: "ARP",
                        detail: format!(
                            "car entity[{entity_idx}] byte_size {byte_size} smaller than header ({})",
                            16 + ARP_CAR_HEADER_BYTES
                        ),
                    });
                }

                let base_param_f32 = r.read_f32()?;
                r.skip(12)?;
                let mut wheel_descriptors = [[0u8; 160]; 4];
                for desc in &mut wheel_descriptors {
                    *desc = r.read_array::<160>()?;
                }
                let car_header = ArpCarHeader {
                    base_param_f32,
                    wheel_descriptors,
                };

                let mut blocks = Vec::with_capacity(block_count as usize);
                let mut body_frames = Vec::new();
                for block_idx in 0..block_count {
                    let block_start = r.pos();
                    if block_start + 16 > entity_end {
                        return Err(FormatError::UnexpectedEof {
                            offset: block_start,
                            needed: 16,
                            available: entity_end.saturating_sub(block_start),
                        });
                    }
                    let channel_id = r.read_u32()?;
                    let chunk_index = r.read_u32()?;
                    let sample_count = r.read_u32()?;
                    let payload_len = r.read_u32()?;

                    let payload_end =
                        r.pos()
                            .checked_add(payload_len as usize)
                            .ok_or(FormatError::InvalidData {
                                context: "ARP",
                                detail: format!("block[{block_idx}] payload_len overflow"),
                            })?;
                    if payload_end > entity_end {
                        return Err(FormatError::UnexpectedEof {
                            offset: r.pos(),
                            needed: payload_len as usize,
                            available: entity_end.saturating_sub(r.pos()),
                        });
                    }
                    if let Some(stride) = channel_sample_stride(channel_id) {
                        let used_bytes = (sample_count as usize)
                            .checked_mul(stride)
                            .ok_or(FormatError::InvalidData {
                                context: "ARP",
                                detail: format!(
                                    "block[{block_idx}] channel {channel_id} sample_count overflow"
                                ),
                            })?;
                        if used_bytes > payload_len as usize {
                            return Err(FormatError::InvalidData {
                                context: "ARP",
                                detail: format!(
                                    "block[{block_idx}] channel {channel_id}: {sample_count} * {stride} = {used_bytes} > payload_len {payload_len}"
                                ),
                            });
                        }
                    }

                    let payload = r.read_bytes(payload_len as usize)?.to_vec();
                    if channel_id == 0 {
                        decode_body_block(&payload, sample_count as usize, &mut body_frames)?;
                    }
                    blocks.push(ArpBlock {
                        channel_id,
                        chunk_index,
                        sample_count,
                        payload_len,
                        payload,
                    });
                }

                if r.pos() != entity_end {
                    return Err(FormatError::InvalidData {
                        context: "ARP",
                        detail: format!(
                            "entity[{entity_idx}] cursor {:#x} != declared entity_end {:#x}",
                            r.pos(),
                            entity_end
                        ),
                    });
                }

                entities.push(ArpEntity {
                    entity_type,
                    param,
                    byte_size,
                    block_count,
                    car_header: Some(car_header),
                    blocks,
                    body_frames,
                    raw_unknown_payload: Vec::new(),
                });
            } else {
                let raw_unknown_payload = r.read_bytes((byte_size as usize) - 16)?.to_vec();
                entities.push(ArpEntity {
                    entity_type,
                    param,
                    byte_size,
                    block_count,
                    car_header: None,
                    blocks: Vec::new(),
                    body_frames: Vec::new(),
                    raw_unknown_payload,
                });
            }
        }

        let mut events = Vec::with_capacity(event_count as usize);
        for _ in 0..event_count {
            let w0 = r.read_u32()?;
            let w1 = r.read_u32()?;
            events.push(ArpEvent { words: [w0, w1] });
        }

        let trailing_bytes = r.remaining();
        Ok(Self {
            version,
            entities,
            events,
            trailing_bytes,
        })
    }

    /// Returns the primary `CAnimatedReplayCar` entity (`entity_type == 0`), if any.
    #[must_use]
    pub fn primary_car(&self) -> Option<&ArpEntity> {
        self.entities.iter().find(|e| e.entity_type == ARP_ENTITY_CAR)
    }

    /// Returns the decoded `channel 0` world-space car body frames for the first car entity, if any.
    #[must_use]
    pub fn body_frames(&self) -> &[ArpBodyFrame] {
        self.primary_car()
            .map_or(&[], |e| e.body_frames.as_slice())
    }

    /// Total number of channel blocks across all entities.
    #[must_use]
    pub fn total_blocks(&self) -> usize {
        self.entities.iter().map(|e| e.blocks.len()).sum()
    }

    /// Total duration covered by the primary car entity's body frames, in seconds.
    #[must_use]
    pub fn duration_s(&self) -> f32 {
        self.entities
            .iter()
            .find(|e| e.entity_type == ARP_ENTITY_CAR)
            .map_or(0.0, ArpEntity::duration_s)
    }

    /// Total path length covered by the primary car entity's body frames, in meters.
    #[must_use]
    pub fn path_length_m(&self) -> f32 {
        self.entities
            .iter()
            .find(|e| e.entity_type == ARP_ENTITY_CAR)
            .map_or(0.0, ArpEntity::path_length_m)
    }

    /// Directly samples the primary car entity's world pose, `channel 1` wheel jounce & spin, and
    /// `channel 2` steer at `time_s` (`RBR!0x005f8e80`, `0x005fdf00`, `0x005ff770`, `0x005ff790`).
    ///
    /// When `stay_on_last_frame` is `true` (matching retail `SetStayOnLastFrame(0, 0)` used by
    /// `sescenes/{frontend,service,prize}.arp`), timestamps beyond the recording duration clamp
    /// cleanly to the final frame with `frac = 0.0`.
    #[must_use]
    pub fn sample_pose_at(&self, time_s: f32, stay_on_last_frame: bool) -> Option<ArpPoseSample> {
        let car = self.primary_car()?;
        if car.body_frames.is_empty() || !time_s.is_finite() {
            return None;
        }
        let dur = car.duration_s();
        let t = if stay_on_last_frame || dur <= 0.0 {
            time_s.clamp(0.0, dur)
        } else {
            time_s.rem_euclid(dur)
        };
        let q_idx = (t / ARP_BODY_DT_S).clamp(0.0, (car.body_frames.len() - 1) as f32);
        let i0 = (q_idx.floor() as usize).min(car.body_frames.len() - 1);
        let i1 = (i0 + 1).min(car.body_frames.len() - 1);
        let frac = (q_idx - i0 as f32).clamp(0.0, 1.0);
        let f0 = car.body_frames[i0];
        let f1 = car.body_frames[i1];
        let pos = [
            f0.position[0] + (f1.position[0] - f0.position[0]) * frac,
            f0.position[1] + (f1.position[1] - f0.position[1]) * frac,
            f0.position[2] + (f1.position[2] - f0.position[2]) * frac,
        ];
        let q0 = normalize_arp_quat(f0.quat_xyzw);
        let mut q1 = normalize_arp_quat(f1.quat_xyzw);
        let dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
        if dot < 0.0 {
            q1 = [-q1[0], -q1[1], -q1[2], -q1[3]];
        }
        let quat_xyzw = normalize_arp_quat([
            q0[0] + (q1[0] - q0[0]) * frac,
            q0[1] + (q1[1] - q0[1]) * frac,
            q0[2] + (q1[2] - q0[2]) * frac,
            q0[3] + (q1[3] - q0[3]) * frac,
        ]);
        let (wheel_strut_travel_m, wheel_spin) = car
            .sample_wheels_at(t, stay_on_last_frame)
            .unwrap_or(([0.0; 4], [0.0; 4]));
        let wheel_jounce = car
            .car_header
            .as_ref()
            .map_or([0.0; 4], |h| h.strut_travel_to_visual_jounce(wheel_strut_travel_m));
        let steer_rad = car
            .sample_steer_at(t)
            .map_or(0.0, |(norm, _)| norm * 0.42);
        Some(ArpPoseSample {
            time_s: t,
            position_phys: if pos.iter().all(|v| v.is_finite()) {
                pos
            } else {
                [0.0; 3]
            },
            quat_xyzw,
            wheel_strut_travel_m,
            wheel_jounce,
            wheel_spin,
            wheel_steer: [steer_rad, steer_rad, 0.0, 0.0],
        })
    }

    /// Converts the primary car entity's `channel 0` (`CAnimatedReplayBody`) pose stream into a
    /// [`ReplayRecording`] ready for live ghost rendering or Replay Theater playback.
    ///
    /// Verified across all 11 shipped Rally School `Ghosts/rse*.arp` recordings against their
    /// sibling `.gho` files (`|q_arp · q_gho| >= 0.9997`): `ArpBodyFrame` uses the identical RBR
    /// physics RH Z-up world coordinates and `[x, y, z, w]` quaternion convention as
    /// [`GhoGhostFile`](crate::replay::GhoGhostFile).
    #[must_use]
    pub fn to_replay_recording(&self, stage_spec: &str, car_path: &str) -> ReplayRecording {
        let raw_frames = self.body_frames();
        let primary_car = self.primary_car();
        let ch2_steer_samples = primary_car
            .map(ArpEntity::steer_samples)
            .unwrap_or_default();
        let ch2_steer_scale = primary_car
            .and_then(|c| c.car_header.as_ref())
            .map(|h| h.base_param_f32)
            .filter(|v| v.is_finite() && v.abs() > 1e-6);
        let initial_ch1_spin = primary_car
            .and_then(|c| c.sample_wheels_at(0.0, true))
            .map_or([0.0; 4], |(_, s)| s);
        let mut frames = Vec::with_capacity(raw_frames.len());
        let mut wheel_spin_accum = 0.0f32;
        let mut prev_pos: Option<[f32; 3]> = None;
        let mut prev_time = 0.0f32;
        let mut prev_q: Option<[f32; 4]> = None;
        let mut prev_yaw: Option<f32> = None;

        for raw in raw_frames {
            if !raw.position.iter().all(|v| v.is_finite()) || !raw.time_s.is_finite() {
                continue;
            }
            let mut q = normalize_arp_quat(raw.quat_xyzw);
            if let Some(pq) = prev_q {
                let dot = pq[0] * q[0] + pq[1] * q[1] + pq[2] * q[2] + pq[3] * q[3];
                if dot < 0.0 {
                    q = [-q[0], -q[1], -q[2], -q[3]];
                }
            }

            // RBR physics forward vector in RH Z-up is `rot * (0, -1, 0)`.
            let fwd = quat_body_forward(q);
            let yaw = fwd[1].atan2(fwd[0]);

            let (speed_mps, steer_rad, reverse) = if let Some(pp) = prev_pos {
                let dt = (raw.time_s - prev_time).max(1e-3);
                let dx = f64::from(raw.position[0]) - f64::from(pp[0]);
                let dy = f64::from(raw.position[1]) - f64::from(pp[1]);
                let dz = f64::from(raw.position[2]) - f64::from(pp[2]);
                let dist_f64 = dist3_f32_safe(pp, raw.position);
                let fwd_dot = dx * f64::from(fwd[0])
                    + dy * f64::from(fwd[1])
                    + dz * f64::from(fwd[2]);
                let rev = fwd_dot < -1e-3;
                // Bound per-step wheel spin increment to physical max speed (`90 m/s`) so huge
                // adversarial teleports near `±1e38` never push `wheel_spin_accum` to `±Inf`/`NaN`.
                let bounded_step = dist_f64.min(90.0 * f64::from(dt)) as f32;
                let signed_step = if rev { -bounded_step } else { bounded_step };
                wheel_spin_accum = (wheel_spin_accum + signed_step / 0.31).clamp(-1.0e7, 1.0e7);
                let spd = (dist_f64 / f64::from(dt)).min(90.0) as f32;
                let steer = if !ch2_steer_samples.is_empty()
                    && let Some(scale) = ch2_steer_scale
                {
                    let q = (raw.time_s.max(0.0) / ARP_STEER_DT_S)
                        .min((ch2_steer_samples.len() - 1) as f32);
                    let i0 = (q.floor() as usize).min(ch2_steer_samples.len() - 1);
                    let i1 = (i0 + 1).min(ch2_steer_samples.len() - 1);
                    let frac = (q - i0 as f32).clamp(0.0, 1.0);
                    let v0 = f32::from(ch2_steer_samples[i0]) * ARP_STEER_BYTE_SCALE;
                    let v1 = f32::from(ch2_steer_samples[i1]) * ARP_STEER_BYTE_SCALE;
                    let norm = (v0 + (v1 - v0) * frac) * scale.signum();
                    (norm.clamp(-1.0, 1.0)) * 0.42
                } else if let Some(py) = prev_yaw {
                    let dyaw = wrap_angle_pi(yaw - py);
                    let omega_z = dyaw / dt;
                    if spd > 0.5 && !rev {
                        let raw_steer = (2.52 * omega_z / spd.max(2.5)).atan();
                        let taper = (spd / 2.5).clamp(0.0, 1.0);
                        (raw_steer * taper).clamp(-0.42, 0.42)
                    } else {
                        0.0
                    }
                } else {
                    0.0
                };
                (spd, steer, rev)
            } else {
                (0.0, 0.0, false)
            };

            prev_pos = Some(raw.position);
            prev_time = raw.time_s;
            prev_q = Some(q);
            prev_yaw = Some(yaw);

            let gear_idx = if reverse {
                0
            } else if speed_mps < 2.0 {
                2
            } else {
                ((speed_mps / 10.0) as u8 + 2).min(7)
            };

            let wheel_jounce = primary_car
                .and_then(|c| {
                    let (strut_s, _) = c.sample_wheels_at(raw.time_s, true)?;
                    Some(
                        c.car_header
                            .as_ref()
                            .map_or([0.0; 4], |h| h.strut_travel_to_visual_jounce(strut_s)),
                    )
                })
                .unwrap_or([0.0; 4]);
            let wheel_spin = [
                initial_ch1_spin[0] + wheel_spin_accum,
                initial_ch1_spin[1] + wheel_spin_accum,
                initial_ch1_spin[2] + wheel_spin_accum,
                initial_ch1_spin[3] + wheel_spin_accum,
            ];

            frames.push(ReplayFrame {
                time_s: raw.time_s,
                car_origin_phys: raw.position,
                orientation_xyzw: q,
                speed_kmh: speed_mps * 3.6,
                engine_rpm: if speed_mps < 0.05 {
                    900.0
                } else {
                    (1_200.0 + speed_mps * 110.0).clamp(1_100.0, 7_500.0)
                },
                gear_idx,
                surface_id: 0,
                flags: REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
                throttle: if speed_mps > 1.0 { 0.8 } else { 0.0 },
                brake: 0.0,
                steer: (steer_rad / 0.42).clamp(-1.0, 1.0),
                handbrake: 0.0,
                wheel_steer: [steer_rad, steer_rad, 0.0, 0.0],
                wheel_spin,
                wheel_jounce,
            });
        }

        let duration = frames.last().map_or(0.0, |f| f.time_s);
        let sample_hz = if frames.len() >= 2 && duration > 0.01 {
            (frames.len() - 1) as f32 / duration
        } else {
            1.0 / ARP_BODY_DT_S
        };
        let physics_pack = extract_slot_pack(car_path).unwrap_or_else(|| "arp".to_string());
        ReplayRecording {
            header: ReplayHeader {
                stage_spec: stage_spec.to_string(),
                car_path: car_path.to_string(),
                physics_pack,
                stage_time_s: duration,
                penalties_s: 0.0,
                sample_hz,
                stage_condition: None,
                stage_wear: None,
            },
            frames,
        }
    }
}

fn normalize_arp_quat(q: [f32; 4]) -> [f32; 4] {
    if !q.iter().all(|v| v.is_finite()) {
        return [0.0, 0.0, 0.0, 1.0];
    }
    let len = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if len > 1e-6 {
        [q[0] / len, q[1] / len, q[2] / len, q[3] / len]
    } else {
        [0.0, 0.0, 0.0, 1.0]
    }
}

fn quat_body_forward(q: [f32; 4]) -> [f32; 3] {
    let [qx, qy, qz, qw] = q;
    let r01 = 2.0 * (qx * qy - qw * qz);
    let r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    let r21 = 2.0 * (qy * qz + qw * qx);
    [-r01, -r11, -r21]
}

fn wrap_angle_pi(mut a: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    while a > PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}

fn extract_slot_pack(car_path: &str) -> Option<String> {
    let lower = car_path.to_ascii_lowercase();
    let rest = lower.strip_prefix("car-slot-")?;
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    if digits.is_empty() {
        None
    } else {
        Some(format!("slot-{digits}"))
    }
}

fn decode_body_block(
    payload: &[u8],
    sample_count: usize,
    out: &mut Vec<ArpBodyFrame>,
) -> Result<()> {
    out.reserve(sample_count);
    for i in 0..sample_count {
        let off = i * ARP_BODY_FRAME_BYTES;
        let rec = &payload[off..off + ARP_BODY_FRAME_BYTES];
        let px = f32::from_le_bytes(rec[0..4].try_into().unwrap());
        let py = f32::from_le_bytes(rec[4..8].try_into().unwrap());
        let pz = f32::from_le_bytes(rec[8..12].try_into().unwrap());
        if !(px.is_finite() && py.is_finite() && pz.is_finite()) {
            return Err(FormatError::InvalidData {
                context: "ARP",
                detail: format!("non-finite body position at sample {i}: [{px}, {py}, {pz}]"),
            });
        }
        let qx = i16::from_le_bytes(rec[16..18].try_into().unwrap());
        let qy = i16::from_le_bytes(rec[18..20].try_into().unwrap());
        let qz = i16::from_le_bytes(rec[20..22].try_into().unwrap());
        let qw = i16::from_le_bytes(rec[22..24].try_into().unwrap());
        let mut tail = [0u8; 8];
        tail.copy_from_slice(&rec[24..32]);

        let frame_idx = out.len();
        out.push(ArpBodyFrame {
            time_s: frame_idx as f32 * ARP_BODY_DT_S,
            position: [px, py, pz],
            raw_quat_i16: [qx, qy, qz, qw],
            quat_xyzw: [
                f32::from(qx) * QUAT_I16_INV_SCALE,
                f32::from(qy) * QUAT_I16_INV_SCALE,
                f32::from(qz) * QUAT_I16_INV_SCALE,
                f32::from(qw) * QUAT_I16_INV_SCALE,
            ],
            tail,
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::vfs::{list_rbz_entries, read_rbz_entry};

    fn game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    fn synthetic_arp(samples: &[([f32; 3], [i16; 4])]) -> Vec<u8> {
        let payload_len = (samples.len() * ARP_BODY_FRAME_BYTES) as u32;
        let entity_byte_size = (16 + ARP_CAR_HEADER_BYTES + 16 + payload_len as usize) as u32;
        let mut out = Vec::new();
        // File header (16 B)
        out.extend_from_slice(&ARP_MAGIC);
        out.extend_from_slice(&ARP_VERSION.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes()); // entity_count
        out.extend_from_slice(&0u32.to_le_bytes()); // event_count
        // Entity header (16 B)
        out.extend_from_slice(&ARP_ENTITY_CAR.to_le_bytes());
        out.extend_from_slice(&3u32.to_le_bytes()); // param
        out.extend_from_slice(&entity_byte_size.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes()); // block_count
        // Car header (656 B)
        out.extend_from_slice(&(-0.056f32).to_le_bytes());
        out.extend_from_slice(&[0u8; 12 + 4 * 160]);
        // Channel 0 block header (16 B)
        out.extend_from_slice(&0u32.to_le_bytes()); // channel_id
        out.extend_from_slice(&0u32.to_le_bytes()); // chunk_index
        out.extend_from_slice(&(samples.len() as u32).to_le_bytes());
        out.extend_from_slice(&payload_len.to_le_bytes());
        // Payload
        for (pos, q) in samples {
            for c in pos {
                out.extend_from_slice(&c.to_le_bytes());
            }
            out.extend_from_slice(&0u32.to_le_bytes());
            for c in q {
                out.extend_from_slice(&c.to_le_bytes());
            }
            out.extend_from_slice(&[0u8; 8]);
        }
        out
    }

    #[test]
    fn parses_synthetic_arp_and_rejects_malformed_inputs() {
        let bytes = synthetic_arp(&[
            ([0.0, 0.0, 0.0], [0, 0, 0, 32767]),
            ([3.0, 4.0, 0.0], [0, 0, 0, 32767]),
        ]);
        let arp = ArpFile::parse(&bytes).expect("synthetic arp parses");
        assert_eq!(arp.version, 3);
        assert_eq!(arp.entities.len(), 1);
        assert_eq!(arp.trailing_bytes, 0);
        assert_eq!(arp.body_frames().len(), 2);
        assert!((arp.duration_s() - ARP_BODY_DT_S).abs() < 1e-6);
        assert!((arp.path_length_m() - 5.0).abs() < 1e-4);
        assert!((arp.body_frames()[0].quat_xyzw[3] - 1.0).abs() < 1e-5);

        // Bad magic
        let mut bad_magic = bytes.clone();
        bad_magic[0] = b'X';
        assert!(matches!(
            ArpFile::parse(&bad_magic),
            Err(FormatError::InvalidMagic { .. })
        ));

        // Unsupported version
        let mut bad_ver = bytes.clone();
        bad_ver[4..8].copy_from_slice(&2u32.to_le_bytes());
        assert!(matches!(
            ArpFile::parse(&bad_ver),
            Err(FormatError::UnsupportedVersion { version: 2, .. })
        ));

        // Truncated header / payload
        assert!(matches!(
            ArpFile::parse(&bytes[..12]),
            Err(FormatError::UnexpectedEof { .. })
        ));
        assert!(matches!(
            ArpFile::parse(&bytes[..bytes.len() - 4]),
            Err(FormatError::UnexpectedEof { .. })
        ));

        // sample_count * stride > payload_len
        let mut bad_samples = bytes.clone();
        let sample_count_off = 16 + 16 + ARP_CAR_HEADER_BYTES + 8;
        bad_samples[sample_count_off..sample_count_off + 4].copy_from_slice(&99u32.to_le_bytes());
        assert!(matches!(
            ArpFile::parse(&bad_samples),
            Err(FormatError::InvalidData { .. })
        ));

        // Non-finite body position rejected
        let bad_nan = synthetic_arp(&[([f32::NAN, 0.0, 0.0], [0, 0, 0, 32767])]);
        assert!(matches!(
            ArpFile::parse(&bad_nan),
            Err(FormatError::InvalidData { .. })
        ));
    }

    #[test]
    fn parses_all_shipped_sescenes_and_rally_school_arp_files_to_exact_eof() {
        let Some(root) = game_root() else {
            return;
        };

        // 1. All 3 loose `sescenes/*.arp` files (stationary backdrop car poses).
        let expected_sescenes = [
            ("frontend.arp", 4usize, 13usize),
            ("service.arp", 12usize, 12usize),
            ("prize.arp", 12usize, 16usize),
        ];
        for (name, exp_blocks, exp_frames) in expected_sescenes {
            let bytes = std::fs::read(root.join("sescenes").join(name)).expect("read sescene arp");
            let arp = ArpFile::parse(&bytes).expect(name);
            assert_eq!(arp.version, 3, "{name}");
            assert_eq!(arp.entities.len(), 1, "{name}");
            assert_eq!(arp.trailing_bytes, 0, "{name} exact EOF");
            assert_eq!(arp.total_blocks(), exp_blocks, "{name} blocks");
            assert_eq!(arp.body_frames().len(), exp_frames, "{name} body frames");
            assert!(
                arp.path_length_m() < 0.25,
                "{name} should be stationary, got {} m",
                arp.path_length_m()
            );
            for frame in arp.body_frames() {
                let norm = (frame.quat_xyzw[0].powi(2)
                    + frame.quat_xyzw[1].powi(2)
                    + frame.quat_xyzw[2].powi(2)
                    + frame.quat_xyzw[3].powi(2))
                .sqrt();
                assert!((norm - 1.0).abs() < 2e-3, "{name} non-unit quat norm={norm}");
            }
        }

        // 2. All 11 `ghosts.rbz::Ghosts/rse*.arp` Rally School demo runs.
        let ghosts_rbz = root.join("ghosts.rbz");
        let arp_members: Vec<String> = list_rbz_entries(&ghosts_rbz)
            .expect("list ghosts.rbz")
            .into_iter()
            .filter(|m| m.to_ascii_lowercase().ends_with(".arp"))
            .collect();
        assert_eq!(arp_members.len(), 11, "expected 11 Rally School .arp files");

        let mut saw_rse5_channel12 = false;
        for member in &arp_members {
            let bytes = read_rbz_entry(&ghosts_rbz, member).expect(member);
            let arp = ArpFile::parse(&bytes).expect(member);
            assert_eq!(arp.version, 3, "{member}");
            assert_eq!(arp.entities.len(), 1, "{member}");
            assert_eq!(arp.trailing_bytes, 0, "{member} exact EOF");
            assert!(
                arp.path_length_m() > 150.0,
                "{member} should be a moving Rally School run, got {} m",
                arp.path_length_m()
            );
            for frame in arp.body_frames() {
                let norm = (frame.quat_xyzw[0].powi(2)
                    + frame.quat_xyzw[1].powi(2)
                    + frame.quat_xyzw[2].powi(2)
                    + frame.quat_xyzw[3].powi(2))
                .sqrt();
                assert!((norm - 1.0).abs() < 2e-3, "{member} non-unit quat norm={norm}");
            }
            if member.to_ascii_lowercase().ends_with("rse5.arp") {
                assert_eq!(arp.body_frames().len(), 1181, "rse5 body frames");
                assert!(
                    arp.entities[0].blocks.iter().any(|b| b.channel_id == 12),
                    "rse5 should include channel 12 block"
                );
                saw_rse5_channel12 = true;
            }
        }
        assert!(saw_rse5_channel12, "did not encounter Ghosts/rse5.arp");
    }

    #[test]
    fn arp_to_replay_recording_and_parse_any_match_gho_convention() {
        // 1. Synthetic forward CCW turn + zero-quat guard + parse_any auto-detect.
        // Forward in RBR physics RH Z-up is `-Y`; turning CCW around +Z (left turn) yields positive wheel_steer.
        let half_10deg = 5.0_f32.to_radians();
        let half_20deg = 10.0_f32.to_radians();
        let q10 = [
            0,
            0,
            (half_10deg.sin() * 32767.0).round() as i16,
            (half_10deg.cos() * 32767.0).round() as i16,
        ];
        let q20 = [
            0,
            0,
            (half_20deg.sin() * 32767.0).round() as i16,
            (half_20deg.cos() * 32767.0).round() as i16,
        ];
        let bytes = synthetic_arp(&[
            ([0.0, 0.0, 0.0], [0, 0, 0, 32767]),
            ([0.2, -1.6, 0.0], q10),
            ([0.7, -3.1, 0.0], [-q20[0], -q20[1], -q20[2], -q20[3]]), // negated hemisphere
            ([1.2, -4.5, 0.0], [0, 0, 0, 0]),                        // degenerate zero quat guard
        ]);
        let arp = ArpFile::parse(&bytes).expect("parse synthetic arp");
        let rec = arp.to_replay_recording("Maps/track-79_M", "car-slot-5");
        assert_eq!(rec.frames.len(), 4);
        assert_eq!(rec.header.physics_pack, "slot-5");
        assert!((rec.header.sample_hz - 12.5).abs() < 1e-3);
        assert!(rec.frames[1].wheel_spin[0] > 4.0);
        assert!(
            rec.frames[1].wheel_steer[0] > 0.05,
            "left turn must produce positive front wheel steer, got {}",
            rec.frames[1].wheel_steer[0]
        );
        // Continuous quaternion hemisphere sign across frame 1 -> frame 2.
        let dot12 = rec.frames[1].orientation_xyzw[0] * rec.frames[2].orientation_xyzw[0]
            + rec.frames[1].orientation_xyzw[1] * rec.frames[2].orientation_xyzw[1]
            + rec.frames[1].orientation_xyzw[2] * rec.frames[2].orientation_xyzw[2]
            + rec.frames[1].orientation_xyzw[3] * rec.frames[2].orientation_xyzw[3];
        assert!(dot12 > 0.9, "expected continuous quaternion sign, dot={dot12}");
        // Zero quaternion safely falls back to unit identity.
        assert_eq!(rec.frames[3].orientation_xyzw, [0.0, 0.0, 0.0, 1.0]);

        let via_any = ReplayRecording::parse_any(&bytes, "test.arp").expect("parse_any .arp");
        assert_eq!(via_any.frames.len(), 4);
        assert_eq!(via_any.header.physics_pack, "slot-5");

        // Empty body frames rejected cleanly by parse_any.
        let empty = synthetic_arp(&[]);
        assert!(ReplayRecording::parse_any(&empty, "empty.arp").is_err());

        // 2. Real-corpus parity: all 11 shipped Ghosts/rse*.arp match sibling .gho convention.
        let Some(root) = game_root() else {
            return;
        };
        let ghosts_rbz = root.join("ghosts.rbz");
        if !ghosts_rbz.is_file() {
            return;
        }
        for idx in [1u32, 2, 3, 5, 6, 7, 8, 9, 11, 12, 15] {
            let arp_bytes =
                read_rbz_entry(&ghosts_rbz, &format!("Ghosts/rse{idx}.arp")).expect("read arp");
            let gho_bytes =
                read_rbz_entry(&ghosts_rbz, &format!("Ghosts/rse{idx}.gho")).expect("read gho");
            let arp = ArpFile::parse(&arp_bytes).expect("parse arp");
            let gho = crate::replay::GhoGhostFile::parse(&gho_bytes).expect("parse gho");
            let rec = arp.to_replay_recording("Maps/track-79_M", "car-slot-5");
            assert_eq!(rec.frames.len(), arp.body_frames().len());
            assert!(rec.frames.last().unwrap().wheel_spin[0] > 400.0);

            let aq = rec.frames[0].orientation_xyzw;
            let gq = gho.samples[0].rot_xyzw;
            let qdot = (aq[0] * gq[0] + aq[1] * gq[1] + aq[2] * gq[2] + aq[3] * gq[3]).abs();
            assert!(
                qdot > 0.998,
                "rse{idx}.arp quat must match rse{idx}.gho orientation convention (dot={qdot})"
            );
            if idx != 5 {
                let ap = rec.frames[0].car_origin_phys;
                let gp = gho.samples[0].pos_phys;
                let dp = ((ap[0] - gp[0]).powi(2)
                    + (ap[1] - gp[1]).powi(2)
                    + (ap[2] - gp[2]).powi(2))
                .sqrt();
                assert!(
                    dp < 0.25,
                    "rse{idx}.arp start pos must match rse{idx}.gho (dp={dp:.3} m)"
                );
            }
            // Mid-run interpolation check.
            let mid = rec.sample_at(rec.duration_s() * 0.5).expect("sample_at mid");
            assert!(mid.car_origin_phys.iter().all(|v| v.is_finite()));
            assert!(mid.speed_kmh.is_finite() && mid.speed_kmh >= 0.0);
        }
    }

    #[test]
    fn audit_b_f8_extreme_positions_stay_finite_in_path_length_and_replay_conversion() {
        let arp = ArpFile {
            version: 3,
            entities: vec![ArpEntity {
                entity_type: ARP_ENTITY_CAR,
                param: 0,
                byte_size: 0,
                block_count: 0,
                car_header: None,
                blocks: Vec::new(),
                body_frames: vec![
                    ArpBodyFrame {
                        time_s: 0.0,
                        position: [-1.0e38, 0.0, 0.0],
                        raw_quat_i16: [0, 0, 0, i16::MAX],
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        tail: [0u8; 8],
                    },
                    ArpBodyFrame {
                        time_s: 0.02,
                        position: [1.0e38, 0.0, 0.0],
                        raw_quat_i16: [0, 0, 0, i16::MAX],
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        tail: [0u8; 8],
                    },
                    ArpBodyFrame {
                        time_s: 0.04,
                        position: [-1.0e38, 0.0, 0.0],
                        raw_quat_i16: [0, 0, 0, i16::MAX],
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        tail: [0u8; 8],
                    },
                ],
                raw_unknown_payload: Vec::new(),
            }],
            events: Vec::new(),
            trailing_bytes: 0,
        };
        assert!(arp.entities[0].path_length_m().is_finite());
        let rec = arp.to_replay_recording("Maps/track-79_M", "car-slot-5");
        for f in &rec.frames {
            assert!(f.speed_kmh.is_finite());
            assert!(f.wheel_spin.iter().all(|v| v.is_finite()));
        }
    }

    #[test]
    fn sescenes_arp_wheel_jounce_and_spin_decode_matches_retail_ch1() {
        // Synthetic LPRA v3 ch1 verification (`0x005ff770` jounce & `0x005ff790` spin).
        let mut desc = [[0u8; 160]; 4];
        for (w, travel) in [0.5_f32, 1.0, 0.8, 1.2].into_iter().enumerate() {
            desc[w][8..12].copy_from_slice(&travel.to_le_bytes());
            desc[w][0x34..0x38].copy_from_slice(&0.70_f32.to_le_bytes());
            desc[w][0x88..0x8c].copy_from_slice(&(-0.09_f32).to_le_bytes());
            desc[w][0x8c..0x90].copy_from_slice(&0.435_f32.to_le_bytes());
        }
        let synth = ArpFile {
            version: ARP_VERSION,
            entities: vec![ArpEntity {
                entity_type: ARP_ENTITY_CAR,
                param: 3,
                byte_size: 0,
                block_count: 1,
                car_header: Some(ArpCarHeader {
                    base_param_f32: -0.056,
                    wheel_descriptors: desc,
                }),
                blocks: vec![ArpBlock {
                    channel_id: 1,
                    chunk_index: 0,
                    sample_count: 2,
                    payload_len: 16,
                    payload: vec![
                        0x44, 0x80, 0x42, 0x40, 0x44, 0x00, 0x47, 0xff, // t=0.00
                        0x88, 0x80, 0x84, 0x40, 0x88, 0x00, 0x8e, 0xff, // t=0.04
                    ],
                }],
                body_frames: vec![
                    ArpBodyFrame {
                        time_s: 0.0,
                        position: [1.0, 2.0, 3.0],
                        raw_quat_i16: [0, 0, 0, i16::MAX],
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        tail: [0u8; 8],
                    },
                    ArpBodyFrame {
                        time_s: 0.08,
                        position: [1.0, 2.0, 3.0],
                        raw_quat_i16: [0, 0, 0, i16::MAX],
                        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                        tail: [0u8; 8],
                    },
                ],
                raw_unknown_payload: Vec::new(),
            }],
            events: Vec::new(),
            trailing_bytes: 0,
        };
        let p0 = synth.sample_pose_at(0.0, true).expect("t=0 pose");
        assert!((p0.wheel_strut_travel_m[0] - (0x44 as f32 * 0.5 / 255.0)).abs() < 1e-5);
        assert!((p0.wheel_strut_travel_m[1] - (0x42 as f32 * 1.0 / 255.0)).abs() < 1e-5);
        assert!((p0.wheel_spin[0] - (0x80 as f32 * std::f32::consts::TAU / 255.0)).abs() < 1e-5);
        let p_end = synth.sample_pose_at(99.0, true).expect("clamped end pose");
        assert!((p_end.time_s - 0.08).abs() < 1e-5);
        assert!((p_end.wheel_strut_travel_m[0] - (0x88 as f32 * 0.5 / 255.0)).abs() < 1e-5);
        // Longer strut extension (`0x88 > 0x44`) droops the wheel downward (more negative visual jounce).
        assert!(p_end.wheel_jounce[0] < p0.wheel_jounce[0]);

        // Shipped `sescenes/{frontend,service,prize}.arp` decode non-zero ch1 strut travel
        // (`~0.267 m`), near-zero static-rest visual jounce (`|jounce| < 0.02 m` via `0x005ffa02`),
        // and clamp cleanly at `t = 99.0` without wrap or NaN.
        let se_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/sescenes");
        for name in ["frontend.arp", "service.arp", "prize.arp"] {
            let path = se_dir.join(name);
            if !path.is_file() {
                continue;
            }
            let bytes = std::fs::read(&path).expect("read sescene .arp");
            let arp = ArpFile::parse(&bytes).expect("parse sescene .arp");
            let s0 = arp.sample_pose_at(0.0, true).expect("sample t=0");
            let s99 = arp.sample_pose_at(99.0, true).expect("sample t=99");
            assert!(s0.wheel_strut_travel_m.iter().all(|&v| v.is_finite() && v > 0.2));
            assert!(
                s0.wheel_jounce.iter().all(|&v| v.is_finite() && v.abs() < 0.02),
                "{name}: parked wheel visual jounce should sit near 1G static rest, got {:?}",
                s0.wheel_jounce
            );
            assert!(s0.wheel_spin.iter().all(|&v| v.is_finite()));
            assert!(s99.position_phys.iter().all(|&v| v.is_finite()));
            assert!((s99.time_s - arp.duration_s()).abs() < 1e-4);
        }
    }
}
