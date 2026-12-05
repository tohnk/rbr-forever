//! Clean-room parser for Richard Burns Rally `.arp` (`LPRA` v3 `CAnimatedReplayManager`)
//! multi-channel animated replay recordings.
//!
//! Layout derived independently from `RichardBurnsRally_SSE.exe` (`0x005fdfa0..0x005fe187`,
//! `0x005fb980`, `0x005fc5a0`, `0x005f95c0`, `0x005fd2c0`) and verified to exact EOF across
//! all 14 shipped `.arp` files (`3` in `sescenes/` and `11` in `ghosts.rbz::Ghosts/rse*.arp`).

use crate::reader::Reader;
use crate::{FormatError, Result};

/// 4-byte file signature for `.arp` files (`0x4152504c`, little-endian `'ARPL'`).
pub const ARP_MAGIC: [u8; 4] = *b"LPRA";
/// Supported `.arp` format version (`0x005fe055`).
pub const ARP_VERSION: u32 = 3;
/// Entity type ID for `CAnimatedReplayCar` (`0x005fe070`).
pub const ARP_ENTITY_CAR: u32 = 0;
/// `CAnimatedReplayBody` (`channel 0`) sampling interval in seconds (`12.5 Hz`, `0x005fb76e`).
pub const ARP_BODY_DT_S: f32 = 0.08;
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

    /// Total polyline distance traveled across decoded `channel 0` body frames, in meters.
    #[must_use]
    pub fn path_length_m(&self) -> f32 {
        self.body_frames
            .windows(2)
            .map(|w| {
                let dx = w[1].position[0] - w[0].position[0];
                let dy = w[1].position[1] - w[0].position[1];
                let dz = w[1].position[2] - w[0].position[2];
                (dx * dx + dy * dy + dz * dz).sqrt()
            })
            .sum()
    }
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

    /// Returns the decoded `channel 0` world-space car body frames for the first car entity, if any.
    #[must_use]
    pub fn body_frames(&self) -> &[ArpBodyFrame] {
        self.entities
            .iter()
            .find(|e| e.entity_type == ARP_ENTITY_CAR)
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
}
