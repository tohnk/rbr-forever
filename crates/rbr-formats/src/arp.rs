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
/// `CAnimatedReplayCar` `channel 3` (`CSigEngineNoise`) sampling interval (`25 Hz`, `0.04 s`, `0x3d23d70a`).
pub const ARP_ENGINE_DT_S: f32 = 0.04;
/// `CAnimatedReplayCar` `channels 4..=11` (`CSigTireParticles` / `CSigTyreNoise`) interval (`6.25 Hz`, `0.16 s`, `0x3e23d70a`).
pub const ARP_TIRE_FX_DT_S: f32 = 0.16;
/// `CAnimatedReplayCar` `channel 12` (`CSigDrivetrainState`) sampling interval (`25 Hz`, `0.04 s`).
pub const ARP_DRIVETRAIN_DT_S: f32 = 0.04;
/// Retail `0x0072ba84` inverse byte scale (`1.0 / 255.0`) used by `0x005ff770`, `0x005ff790`,
/// `0x005fa0c0`, `0x005f9df0`, and `0x005fd2c0`.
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

/// Retail bytewise truncation lerp (`C _ftol`) matching `RBR!0x005fb010` (`ch4..7`, `N=6`),
/// `0x005fb070` (`ch8..11`, `N=6`), and `0x005fb0d0` (`ch12`, `N=14`).
///
/// Provenance: rbr_sse_non4gb:0x005fb010, rbr_sse_non4gb:0x005fb070, rbr_sse_non4gb:0x005fb0d0
#[must_use]
pub fn arp_lerp_bytes_trunc<const N: usize>(a: &[u8; N], b: &[u8; N], t: f32) -> [u8; N] {
    let frac = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
    std::array::from_fn(|i| {
        let va = f32::from(a[i]);
        let vb = f32::from(b[i]);
        (va + (vb - va) * frac).clamp(0.0, 255.0) as u8
    })
}

/// Decoded `channel 3` (`CSigEngineNoise`, 25 Hz, 8 B/sample in 1024-sample slabs) matching
/// `RBR!0x005fa0c0` and `0x005fd2c0` (float-endpoint interpolation).
///
/// Provenance: rbr_sse_non4gb:0x005fa0c0, rbr_sse_non4gb:0x005fa840, rbr_sse_non4gb:0x005fd2c0
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ArpEngineNoiseSample {
    /// `+0x00`: Engine angular speed (`rad/s`, `b[0] / 255 * 1100.0`).
    pub engine_rad_s: f32,
    /// `+0x04`: Throttle / engine load (`[0..1]`, `b[1] / 255`).
    pub throttle_load: f32,
    /// `+0x08`: Turbo / secondary angular speed (`rad/s`, `b[2] / 255 * 1100.0`).
    pub turbo_rad_s: f32,
    /// `+0x0c`: Turbo / boost load (`[0..1]`, `b[3] / 255`).
    pub turbo_load: f32,
    /// `+0x10`: Wastegate / blow-off / exhaust factor (`[0..1]`, `b[4] / 255`).
    pub exhaust_factor: f32,
    /// `+0x18`: `b[5] / 255 * 0.3` (`[0x0072afcc] = 0.3`).
    pub aux_03: f32,
    /// `+0x1c`: `b[6] / 255 * 0.0002` (`[0x0073748c] = 0.0002`).
    pub aux_0002: f32,
    /// `+0x20..+0x2c`: 4 discrete boolean flags unpacked from `b[7]` bits `0..=3`.
    pub flags: [bool; 4],
}

impl ArpEngineNoiseSample {
    /// Unpacks an 8-byte `channel 3` record (`RBR!0x005fa0c0`).
    #[must_use]
    pub fn unpack(raw: [u8; 8]) -> Self {
        Self {
            engine_rad_s: f32::from(raw[0]) * ARP_U8_INV_255 * 1100.0,
            throttle_load: f32::from(raw[1]) * ARP_U8_INV_255,
            turbo_rad_s: f32::from(raw[2]) * ARP_U8_INV_255 * 1100.0,
            turbo_load: f32::from(raw[3]) * ARP_U8_INV_255,
            exhaust_factor: f32::from(raw[4]) * ARP_U8_INV_255,
            aux_03: f32::from(raw[5]) * ARP_U8_INV_255 * 0.3,
            aux_0002: f32::from(raw[6]) * ARP_U8_INV_255 * 0.0002,
            flags: [
                (raw[7] & 1) != 0,
                ((raw[7] >> 1) & 1) != 0,
                ((raw[7] >> 2) & 1) != 0,
                ((raw[7] >> 3) & 1) != 0,
            ],
        }
    }

    /// Linearly interpolates two unpacked `CSigEngineNoise` endpoints (`RBR!0x005fd2c0`).
    #[must_use]
    pub fn lerp(a: Self, b: Self, t: f32) -> Self {
        let f = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
        Self {
            engine_rad_s: a.engine_rad_s + (b.engine_rad_s - a.engine_rad_s) * f,
            throttle_load: a.throttle_load + (b.throttle_load - a.throttle_load) * f,
            turbo_rad_s: a.turbo_rad_s + (b.turbo_rad_s - a.turbo_rad_s) * f,
            turbo_load: a.turbo_load + (b.turbo_load - a.turbo_load) * f,
            exhaust_factor: a.exhaust_factor + (b.exhaust_factor - a.exhaust_factor) * f,
            aux_03: a.aux_03 + (b.aux_03 - a.aux_03) * f,
            aux_0002: a.aux_0002 + (b.aux_0002 - a.aux_0002) * f,
            flags: a.flags,
        }
    }

    /// Engine speed converted from angular velocity (`rad/s`) to RPM.
    #[must_use]
    pub fn engine_rpm(&self) -> f32 {
        self.engine_rad_s * (60.0 / std::f32::consts::TAU)
    }
}

/// Decoded `channels 4..=7` (`CSigTireParticles`, 6.25 Hz, 6 B/sample in 1024-sample slabs)
/// matching `RBR!0x005fac70`, `0x005fb010`, and `0x005fdabe..0x005fdb61`.
///
/// Provenance: rbr_sse_non4gb:0x005fac70, rbr_sse_non4gb:0x005fb010, rbr_sse_non4gb:0x005fd2c0
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ArpWheelParticleSample {
    /// `[+0x80]`: Rubber wear `[0..1]` (`b[0] / 255`).
    pub rubber_wear: f32,
    /// `[+0x84]`: Surface parameter `[0..1]` (`b[1] / 255`).
    pub surface_param: f32,
    /// `[+0x88]`: Slip speed `[0..80 m/s]` (`b[2] / 255 * 80.0`).
    pub slip_speed_mps: f32,
    /// `[+0x90]`: Loose surface depth `[0..0.1 m]` (`b[3] / 255 * 0.1`).
    pub loose_surface_depth_m: f32,
    /// `[+0x94]`: Loose dirt flow `[0..2.0]` (`b[4] / 255 * 2.0`).
    pub loose_dirt_flow: f32,
    /// Raw `b[5]` byte (reserved/unused in retail unpack).
    pub reserved_u8: u8,
}

impl ArpWheelParticleSample {
    /// Unpacks a byte-lerped 6-byte `ch4..7` record (`RBR!0x005fdabe..0x005fdb61`).
    #[must_use]
    pub fn unpack(raw: [u8; 6]) -> Self {
        Self {
            rubber_wear: f32::from(raw[0]) * ARP_U8_INV_255,
            surface_param: f32::from(raw[1]) * ARP_U8_INV_255,
            slip_speed_mps: f32::from(raw[2]) * ARP_U8_INV_255 * 80.0,
            loose_surface_depth_m: f32::from(raw[3]) * ARP_U8_INV_255 * 0.1,
            loose_dirt_flow: f32::from(raw[4]) * ARP_U8_INV_255 * 2.0,
            reserved_u8: raw[5],
        }
    }
}

/// Decoded `channels 8..=11` (`CSigTyreNoise`, 6.25 Hz, 6 B/sample in 1024-sample slabs) matching
/// `RBR!0x005fae80`, `0x005fb070`, and `0x005fd794..0x005fd8a4`.
///
/// Provenance: rbr_sse_non4gb:0x005fae80, rbr_sse_non4gb:0x005fb070, rbr_sse_non4gb:0x005fd2c0
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ArpWheelNoiseSample {
    /// `[+0x00]`: Wheel index (`0..=3`).
    pub wheel_index: u32,
    /// `[+0x04]`: `b[0] / 255 * 0.2`.
    pub param_04: f32,
    /// `[+0x08]`: `b[3] / 255 * 1000.0`.
    pub param_08: f32,
    /// `[+0x10]`: `b[1] / 255 * 2.0`.
    pub param_10: f32,
    /// `[+0x14]`: Normal load `[0..10_000 N]` (`b[2] / 255 * 10_000.0`).
    pub normal_load_n: f32,
    /// `[+0x18]`: Retail constant `320.0` (`[0x0072bf14]`).
    pub const_320: f32,
    /// `[+0x1c]`: Slip velocity component A `[0..200]` (`b[5] / 255 * 200.0`).
    pub slip_vel_1c: f32,
    /// `[+0x28]`: Slip velocity component B `[0..200]` (`b[4] / 255 * 200.0`).
    pub slip_vel_28: f32,
}

impl ArpWheelNoiseSample {
    /// Unpacks a byte-lerped 6-byte `ch8..11` record (`RBR!0x005fd794..0x005fd8a4`).
    #[must_use]
    pub fn unpack(wheel_index: u32, raw: [u8; 6]) -> Self {
        Self {
            wheel_index,
            param_04: f32::from(raw[0]) * ARP_U8_INV_255 * 0.2,
            param_08: f32::from(raw[3]) * ARP_U8_INV_255 * 1000.0,
            param_10: f32::from(raw[1]) * ARP_U8_INV_255 * 2.0,
            normal_load_n: f32::from(raw[2]) * ARP_U8_INV_255 * 10_000.0,
            const_320: 320.0,
            slip_vel_1c: f32::from(raw[5]) * ARP_U8_INV_255 * 200.0,
            slip_vel_28: f32::from(raw[4]) * ARP_U8_INV_255 * 200.0,
        }
    }
}

/// Decoded `channel 12` (`CSigDrivetrainState`, 25 Hz, 14 B/sample in 256-sample slabs) matching
/// `RBR!0x005f9df0`, `0x005faa50`, and `0x005fb0d0`.
///
/// Provenance: rbr_sse_non4gb:0x005f9df0, rbr_sse_non4gb:0x005faa50, rbr_sse_non4gb:0x005fb0d0, rbr_sse_non4gb:0x005fd2c0
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ArpDrivetrainSample {
    /// `+0x00`: `b[0] / 255 * 1030.0 - 30.0`.
    pub aux_00: f32,
    /// `+0x04`: Gear index (`b[1] as u32`).
    pub gear_index: u32,
    /// `+0x08`: `b[2] / 255 * 300.0 - 80.0`.
    pub aux_08: f32,
    /// `+0x0c`: Gear / clutch flag (`b[3] as u32`).
    pub gear_flag_0c: u32,
    /// `+0x10`: Throttle `[0..1]` (`b[4] / 255`).
    pub throttle: f32,
    /// `+0x14`: Brake / clutch `[0..1]` (`b[5] / 255`).
    pub brake_or_clutch: f32,
    /// `+0x18`: `b[6] / 255 * 600.0`.
    pub aux_18: f32,
    /// `+0x1c`: Engine RPM `[0..8000]` (`b[7] / 255 * 8000.0`).
    pub engine_rpm: f32,
    /// `+0x20`: `b[8] / 255`.
    pub aux_20: f32,
    /// `+0x24`: `b[9] / 255`.
    pub aux_24: f32,
}

impl ArpDrivetrainSample {
    /// Unpacks a byte-lerped 14-byte `ch12` record (`RBR!0x005f9df0`; bytes `10..14` unused).
    #[must_use]
    pub fn unpack(raw: [u8; 14]) -> Self {
        Self {
            aux_00: f32::from(raw[0]) * ARP_U8_INV_255 * 1030.0 - 30.0,
            gear_index: u32::from(raw[1]),
            aux_08: f32::from(raw[2]) * ARP_U8_INV_255 * 300.0 - 80.0,
            gear_flag_0c: u32::from(raw[3]),
            throttle: f32::from(raw[4]) * ARP_U8_INV_255,
            brake_or_clutch: f32::from(raw[5]) * ARP_U8_INV_255,
            aux_18: f32::from(raw[6]) * ARP_U8_INV_255 * 600.0,
            engine_rpm: f32::from(raw[7]) * ARP_U8_INV_255 * 8000.0,
            aux_20: f32::from(raw[8]) * ARP_U8_INV_255,
            aux_24: f32::from(raw[9]) * ARP_U8_INV_255,
        }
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

/// Full 160-byte decoded wheel/MacPherson suspension descriptor from `.arp` car headers
/// (`RBR!0x005ff460`, `0x005ff830`).
///
/// Provenance: rbr_sse_non4gb:0x005ff460, rbr_sse_non4gb:0x005ff830
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArpWheelDescriptor {
    pub is_steerable: bool,
    /// `+0x04`: `u32` wheel mesh node ID (`RBR!0x005ff4fb`, `0x00600896`; e.g. `1316/1263/1265/1261` in `rse1.arp`).
    pub wheel_node_id: u32,
    pub max_travel: f32,
    pub tie_rod_len: f32,
    pub wishbone_len: f32,
    pub arm_pivot: [f32; 3],
    pub arm_axis: [f32; 3],
    pub strut_top: [f32; 3],
    pub rack_origin: [f32; 3],
    pub rack_dir: [f32; 3],
    pub sgn_tie: f32,
    pub sgn_arm: f32,
    pub driveshaft_inner: [f32; 3],
    pub tie_local: [f32; 3],
    pub hub_local: [f32; 3],
    pub axle_local: [f32; 3],
    pub kingpin_x: f32,
    pub min_strut_len: f32,
    /// `+0x90`: active `f32` param (e.g. `-0.05` in `rse1.arp`); `+0x94..+0x9c` unread padding.
    pub tail: [f32; 4],
}

/// Solved 3D MacPherson wheel/knuckle pose in car-local RH Z-up space (`RBR!0x005ff830`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArpWheelPose3D {
    /// Lower ball joint position `P_lbj` in car-local space.
    pub lbj_vf: [f32; 3],
    /// Wheel hub position `P_hub` in car-local space.
    pub hub_vf: [f32; 3],
    /// Outer tie-rod ball joint `P_tie` in car-local space.
    pub tie_vf: [f32; 3],
    /// Knuckle orthonormal columns `[X_kn, Y_kn, Z_kn]` (`Z_kn = K_world`).
    pub knuckle_cols: [[f32; 3]; 3],
    /// Wheel basis orientation quaternion `[x, y, z, w]` (without wheel spin).
    pub wheel_quat_vf: [f32; 4],
    /// Static/dynamic camber angle in radians (derived from wheel axle Z tilt).
    pub camber_rad: f32,
    /// Steer/toe angle in radians (derived from wheel axle XY heading).
    pub toe_rad: f32,
}

fn vec3_add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn vec3_sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn vec3_scale(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn vec3_dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn vec3_cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn vec3_len(a: [f32; 3]) -> f32 {
    vec3_dot(a, a).sqrt()
}
fn vec3_norm(a: [f32; 3]) -> Option<[f32; 3]> {
    let l = vec3_len(a);
    if l.is_finite() && l > 1e-6 {
        Some([a[0] / l, a[1] / l, a[2] / l])
    } else {
        None
    }
}

fn mat3_cols_to_quat_xyzw(cols: [[f32; 3]; 3]) -> [f32; 4] {
    // Column-major 3x3 -> unit quaternion [x, y, z, w].
    let m00 = cols[0][0];
    let m01 = cols[1][0];
    let m02 = cols[2][0];
    let m10 = cols[0][1];
    let m11 = cols[1][1];
    let m12 = cols[2][1];
    let m20 = cols[0][2];
    let m21 = cols[1][2];
    let m22 = cols[2][2];
    let tr = m00 + m11 + m22;
    let (x, y, z, w) = if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s)
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        (0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s)
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        ((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s)
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        ((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s)
    };
    let n = (x * x + y * y + z * z + w * w).sqrt().max(1e-8);
    [x / n, y / n, z / n, w / n]
}

impl ArpWheelDescriptor {
    /// Decodes a raw 160-byte `.arp` wheel descriptor (`RBR!0x005ff460`).
    #[must_use]
    pub fn from_raw(d: &[u8; 160]) -> Self {
        let f = |off: usize| f32::from_le_bytes([d[off], d[off + 1], d[off + 2], d[off + 3]]);
        let v3 = |off: usize| [f(off), f(off + 4), f(off + 8)];
        let is_steerable = u32::from_le_bytes([d[0], d[1], d[2], d[3]]) != 0;
        let wheel_node_id = u32::from_le_bytes([d[4], d[5], d[6], d[7]]);
        Self {
            is_steerable,
            wheel_node_id,
            max_travel: f(0x08),
            tie_rod_len: f(0x0c),
            wishbone_len: f(0x10),
            arm_pivot: v3(0x14),
            arm_axis: v3(0x20),
            strut_top: v3(0x2c),
            rack_origin: v3(0x38),
            rack_dir: v3(0x44),
            sgn_tie: f(0x50),
            sgn_arm: f(0x54),
            driveshaft_inner: v3(0x58),
            tie_local: v3(0x64),
            hub_local: v3(0x70),
            axle_local: v3(0x7c),
            kingpin_x: f(0x88),
            min_strut_len: f(0x8c),
            tail: [f(0x90), f(0x94), f(0x98), f(0x9c)],
        }
    }

    /// Solves full 3D MacPherson wishbone / strut / tie-rod circle-sphere kinematics matching
    /// `RBR!0x005ff830` for `strut_travel` (meters) and `steer_rack_disp` (meters).
    ///
    /// Provenance: rbr_sse_non4gb:0x005ff830, rbr_sse_non4gb:0x006007f0
    #[must_use]
    pub fn solve_macpherson_3d(
        &self,
        strut_travel: f32,
        steer_rack_disp: f32,
    ) -> Option<ArpWheelPose3D> {
        if !strut_travel.is_finite()
            || !steer_rack_disp.is_finite()
            || !self.wishbone_len.is_finite()
            || !self.tie_rod_len.is_finite()
            || !self.min_strut_len.is_finite()
            || self.wishbone_len <= 1e-4
            || self.tie_rod_len <= 1e-4
            || self.min_strut_len <= 1e-4
        {
            return None;
        }
        let u_axis = vec3_norm(self.arm_axis)?;
        let l_s = strut_travel + self.min_strut_len;
        let l_eff = l_s.hypot(self.kingpin_x);

        // Step 1: Wishbone circle-sphere intersection -> Lower Ball Joint `P_lbj`.
        let d_top = vec3_sub(self.strut_top, self.arm_pivot);
        let h = vec3_dot(d_top, u_axis);
        let c_proj = vec3_sub(d_top, vec3_scale(u_axis, h));
        let d_p = vec3_len(c_proj);
        if d_p <= 1e-6 {
            return None;
        }
        let e_x = vec3_scale(c_proj, 1.0 / d_p);
        let e_y = vec3_cross(u_axis, e_x);
        let r_s2 = l_eff * l_eff - h * h;
        let a = (self.wishbone_len * self.wishbone_len - r_s2 + d_p * d_p) / (2.0 * d_p);
        let sgn_arm = if self.sgn_arm < 0.0 { -1.0 } else { 1.0 };
        // Exact retail `RBR!0x005ffa8f..0x005ffb4e`: clamp `cos_arm` to `[-1, 1]` and rescale cleanly
        // along the wishbone circle so out-of-reach targets stay pinned to radius `wishbone_len`.
        let cos_arm = (a / self.wishbone_len).clamp(-1.0, 1.0);
        let sin_arm = sgn_arm * (1.0 - cos_arm * cos_arm).max(0.0).sqrt();
        let lbj_vf = vec3_add(
            self.arm_pivot,
            vec3_add(
                vec3_scale(e_x, self.wishbone_len * cos_arm),
                vec3_scale(e_y, self.wishbone_len * sin_arm),
            ),
        );

        // Step 2: World kingpin axis `K_world` and knuckle-local kingpin axis `K_local`
        // (`RBR!0x005ffc8c..0x005ffe48`: `K_local = (kingpin_x, 0, l_s) / l_eff`).
        let k_world = vec3_norm(vec3_sub(self.strut_top, lbj_vf))?;
        let k_local = [self.kingpin_x / l_eff, 0.0, l_s / l_eff];

        // Step 3: Project `tie_local` and knuckle `+X = (1, 0, 0)` perpendicular to `K_local`
        // (`0x005ffce1..0x005ffe50`), solve tie-rod circle around `K_world`, and reconstruct
        // true knuckle basis (`0x0060017c..0x006002b8`).
        let z_t = vec3_dot(self.tie_local, k_local);
        let t_perp = vec3_sub(self.tie_local, vec3_scale(k_local, z_t));
        let r_t = vec3_len(t_perp);
        if r_t <= 1e-6 {
            return None;
        }
        let u_tie_loc = vec3_scale(t_perp, 1.0 / r_t);
        let v_tie_loc = vec3_cross(k_local, u_tie_loc);

        let x_perp = vec3_sub([1.0, 0.0, 0.0], vec3_scale(k_local, k_local[0]));
        let x_perp_len = vec3_len(x_perp);
        if x_perp_len <= 1e-6 {
            return None;
        }
        let x_kn_loc = vec3_scale(x_perp, 1.0 / x_perp_len);
        let c_off = vec3_dot(x_kn_loc, u_tie_loc);
        let s_off = vec3_dot(x_kn_loc, v_tie_loc);

        let rack_disp = if self.is_steerable { steer_rack_disp } else { 0.0 };
        let p_rack = vec3_add(self.rack_origin, vec3_scale(self.rack_dir, rack_disp));
        let r_tie_vec = vec3_sub(p_rack, lbj_vf);

        let h_r = vec3_dot(r_tie_vec, k_world);
        let c_r = vec3_sub(r_tie_vec, vec3_scale(k_world, h_r));
        let d_r = vec3_len(c_r);
        if d_r <= 1e-6 {
            return None;
        }
        let u_r = vec3_scale(c_r, 1.0 / d_r);
        let v_r = vec3_cross(k_world, u_r);
        let r_eff2 = self.tie_rod_len * self.tie_rod_len - (h_r - z_t) * (h_r - z_t);
        let cos_a = ((r_t * r_t + d_r * d_r - r_eff2) / (2.0 * r_t * d_r)).clamp(-1.0, 1.0);
        let sgn_tie = if self.sgn_tie < 0.0 { -1.0 } else { 1.0 };
        let sin_a = sgn_tie * (1.0 - cos_a * cos_a).max(0.0).sqrt();

        // `0x0060017c..0x006002b8`: compose `(cos_a, sin_a)` with `(c_off, s_off)` around `K_world`.
        let cos_total = cos_a * c_off - sin_a * s_off;
        let sin_total = cos_a * s_off + sin_a * c_off;
        let x_dir_perp = vec3_add(vec3_scale(u_r, cos_total), vec3_scale(v_r, sin_total));
        let x_kn = vec3_norm(vec3_add(
            vec3_scale(x_dir_perp, x_perp_len),
            vec3_scale(k_world, k_local[0]),
        ))?;
        let y_kn = vec3_norm(vec3_cross(k_world, x_kn))?;
        let z_kn = vec3_norm(vec3_cross(x_kn, y_kn))?;
        let knuckle_cols = [x_kn, y_kn, z_kn];

        let apply_kn = |v: [f32; 3]| -> [f32; 3] {
            vec3_add(
                vec3_scale(x_kn, v[0]),
                vec3_add(vec3_scale(y_kn, v[1]), vec3_scale(z_kn, v[2])),
            )
        };
        let hub_vf = vec3_add(lbj_vf, apply_kn(self.hub_local));
        let tie_vf = vec3_add(lbj_vf, apply_kn(self.tie_local));

        // Step 4: Wheel local basis aligning axle X_w with knuckle Z_kn via Gram-Schmidt.
        let x_w_local = vec3_norm(self.axle_local).unwrap_or([1.0, 0.0, 0.0]);
        let x_w = vec3_norm(apply_kn(x_w_local))?;
        let y_w = vec3_norm(vec3_cross(z_kn, x_w))?;
        let z_w = vec3_norm(vec3_cross(x_w, y_w))?;
        let wheel_quat_vf = mat3_cols_to_quat_xyzw([x_w, y_w, z_w]);

        let axle_sign = if x_w[0] < 0.0 { -1.0 } else { 1.0 };
        let camber_rad = (x_w[2] * axle_sign).clamp(-1.0, 1.0).asin();
        let toe_rad = (x_w[1] * axle_sign).atan2((x_w[0] * axle_sign).abs().max(1e-6));

        Some(ArpWheelPose3D {
            lbj_vf,
            hub_vf,
            tie_vf,
            knuckle_cols,
            wheel_quat_vf,
            camber_rad,
            toe_rad,
        })
    }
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
    /// Decodes all 4 full 160-byte `.arp` wheel descriptors (`RBR!0x005ff460`).
    #[must_use]
    pub fn wheel_descriptors_decoded(&self) -> [ArpWheelDescriptor; 4] {
        std::array::from_fn(|w| ArpWheelDescriptor::from_raw(&self.wheel_descriptors[w]))
    }

    /// Evaluates full 3D MacPherson kinematics (`RBR!0x005ff830`) across all 4 wheels.
    #[must_use]
    pub fn solve_wheels_3d(
        &self,
        strut_travel_m: [f32; 4],
        steer_rack_disp: f32,
    ) -> [Option<ArpWheelPose3D>; 4] {
        let descs = self.wheel_descriptors_decoded();
        std::array::from_fn(|w| descs[w].solve_macpherson_3d(strut_travel_m[w], steer_rack_disp))
    }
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

    /// Returns the sign (`+1.0` or `-1.0`) mapping raw `ch2` (`[-1, +1]`) to left-positive
    /// steering (`+` = left turn), matching `RBR!0x005fd370 -> 0x006007f0 -> 0x005ff830` (`A1-O3-3`).
    ///
    /// Probes `solve_wheels_3d` on the front steerable wheel(s) when valid MacPherson geometry is
    /// present so cars with flipped steering linkages (`rse11.arp`/`rse12.arp`, `base_param_f32 =
    /// +0.056`, `sgn_tie = -1`) steer in the exact same direction as `solve_wheels_3d`, falling back
    /// to `-1.0` (standard RBR `ch2` polarity) for synthetic headers without wheel geometry.
    fn steer_left_sign(&self) -> f32 {
        let Some(head) = self.car_header.as_ref() else {
            return -1.0;
        };
        let scale = if head.base_param_f32.is_finite() && head.base_param_f32.abs() > 1e-6 {
            head.base_param_f32
        } else {
            return -1.0;
        };
        let descs = head.wheel_descriptors_decoded();
        for d in descs.iter().take(2) {
            if !d.is_steerable {
                continue;
            }
            if let (Some(rest), Some(pos)) = (
                d.solve_macpherson_3d(0.0, 0.0),
                d.solve_macpherson_3d(0.0, scale),
            ) {
                let d_toe = pos.toe_rad - rest.toe_rad;
                if d_toe.is_finite() && d_toe.abs() > 1e-4 {
                    return if d_toe > 0.0 { 1.0 } else { -1.0 };
                }
            }
        }
        -1.0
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
        let left_sign = self.steer_left_sign();
        Some(((norm_raw * left_sign).clamp(-1.0, 1.0), scaled))
    }

    /// Slab-indexed bracket lookup across multi-block `.arp` channels (`RBR!0x005fa840` ch3
    /// 1024-sample slabs, `0x005faa50` ch12 256-sample slabs, `0x005fac70` ch4..7 1024-sample slabs,
    /// `0x005fae80` ch8..11 1024-sample slabs).
    ///
    /// Provenance: rbr_sse_non4gb:0x005fa840, rbr_sse_non4gb:0x005faa50, rbr_sse_non4gb:0x005fac70, rbr_sse_non4gb:0x005fae80
    fn find_channel_slab_bracket<const STRIDE: usize>(
        &self,
        channel_id: u32,
        dt_s: f32,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<([u8; STRIDE], [u8; STRIDE], f32)> {
        if !time_s.is_finite() || dt_s <= 0.0 {
            return None;
        }
        let mut total_samples = 0usize;
        for blk in &self.blocks {
            if blk.channel_id == channel_id {
                total_samples += (blk.sample_count as usize).min(blk.payload.len() / STRIDE);
            }
        }
        if total_samples == 0 {
            return None;
        }
        let dur = (total_samples.saturating_sub(1)) as f32 * dt_s;
        let t = if stay_on_last_frame || dur <= 0.0 {
            time_s.clamp(0.0, dur)
        } else {
            time_s.rem_euclid(dur)
        };
        let q = (t / dt_s).clamp(0.0, (total_samples - 1) as f32);
        let i0 = (q.floor() as usize).min(total_samples - 1);
        let i1 = (i0 + 1).min(total_samples - 1);
        let frac = (q - i0 as f32).clamp(0.0, 1.0);

        let fetch = |target: usize| -> Option<[u8; STRIDE]> {
            let mut base = 0usize;
            for blk in &self.blocks {
                if blk.channel_id != channel_id {
                    continue;
                }
                let n = (blk.sample_count as usize).min(blk.payload.len() / STRIDE);
                if target < base + n {
                    let local = (target - base) * STRIDE;
                    let mut out = [0u8; STRIDE];
                    out.copy_from_slice(&blk.payload[local..local + STRIDE]);
                    return Some(out);
                }
                base += n;
            }
            None
        };
        Some((fetch(i0)?, fetch(i1)?, frac))
    }

    /// Samples decoded `channel 3` (`CSigEngineNoise`, 25 Hz, 8 B/sample, float-endpoint lerp)
    /// (`RBR!0x005fa840`, `0x005fa0c0`, `0x005fd2c0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005fa840, rbr_sse_non4gb:0x005fa0c0, rbr_sse_non4gb:0x005fd2c0
    #[must_use]
    pub fn sample_engine_noise_at(
        &self,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpEngineNoiseSample> {
        let (a, b, frac) =
            self.find_channel_slab_bracket::<8>(3, ARP_ENGINE_DT_S, time_s, stay_on_last_frame)?;
        Some(ArpEngineNoiseSample::lerp(
            ArpEngineNoiseSample::unpack(a),
            ArpEngineNoiseSample::unpack(b),
            frac,
        ))
    }

    /// Samples decoded `channels 4..=7` (`CSigTireParticles`, 6.25 Hz, 6 B/sample, truncation
    /// byte-lerp) for `wheel_idx` in `0..4` (`RBR!0x005fac70`, `0x005fb010`, `0x005fd2c0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005fac70, rbr_sse_non4gb:0x005fb010, rbr_sse_non4gb:0x005fd2c0
    #[must_use]
    pub fn sample_wheel_particles_at(
        &self,
        wheel_idx: usize,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpWheelParticleSample> {
        if wheel_idx >= 4 {
            return None;
        }
        let ch = 4 + wheel_idx as u32;
        let (a, b, frac) =
            self.find_channel_slab_bracket::<6>(ch, ARP_TIRE_FX_DT_S, time_s, stay_on_last_frame)?;
        Some(ArpWheelParticleSample::unpack(arp_lerp_bytes_trunc(
            &a, &b, frac,
        )))
    }

    /// Samples decoded `channels 8..=11` (`CSigTyreNoise`, 6.25 Hz, 6 B/sample, truncation
    /// byte-lerp) for `wheel_idx` in `0..4` (`RBR!0x005fae80`, `0x005fb070`, `0x005fd2c0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005fae80, rbr_sse_non4gb:0x005fb070, rbr_sse_non4gb:0x005fd2c0
    #[must_use]
    pub fn sample_wheel_noise_at(
        &self,
        wheel_idx: usize,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpWheelNoiseSample> {
        if wheel_idx >= 4 {
            return None;
        }
        let ch = 8 + wheel_idx as u32;
        let (a, b, frac) =
            self.find_channel_slab_bracket::<6>(ch, ARP_TIRE_FX_DT_S, time_s, stay_on_last_frame)?;
        Some(ArpWheelNoiseSample::unpack(
            wheel_idx as u32,
            arp_lerp_bytes_trunc(&a, &b, frac),
        ))
    }

    /// Samples decoded `channel 12` (`CSigDrivetrainState`, 25 Hz, 14 B/sample, truncation
    /// byte-lerp) (`RBR!0x005faa50`, `0x005fb0d0`, `0x005f9df0`, `0x005fd2c0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x005faa50, rbr_sse_non4gb:0x005fb0d0, rbr_sse_non4gb:0x005f9df0
    #[must_use]
    pub fn sample_drivetrain_at(
        &self,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpDrivetrainSample> {
        let (a, b, frac) = self.find_channel_slab_bracket::<14>(
            12,
            ARP_DRIVETRAIN_DT_S,
            time_s,
            stay_on_last_frame,
        )?;
        Some(ArpDrivetrainSample::unpack(arp_lerp_bytes_trunc(
            &a, &b, frac,
        )))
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

/// Trailing 8-byte event entry at the end of an `.arp` file (`RBR!0x005fe187`, `0x005fea00`,
/// `0x005feac0`): `words[0]` = `f32` timestamp in seconds, `words[1]` = `u32` event ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArpEvent {
    pub words: [u32; 2],
}

impl ArpEvent {
    /// Recorded event trigger timestamp in seconds (`RBR!0x005fea6e..0x005fea73`).
    #[must_use]
    pub const fn timestamp_s(self) -> f32 {
        f32::from_bits(self.words[0])
    }

    /// Recorded event ID (`RBR!0x005fe890`: `0xf000_0000..=0xf000_0009` = `start_animation0..=9`,
    /// `0xf000_000a..=0xf000_0013` = `end_animation0..=9`).
    #[must_use]
    pub const fn event_id(self) -> u32 {
        self.words[1]
    }

    /// Resolves this event ID to its retail `.dls` Section-9 animation node name (`RBR!0x005fe890`).
    #[must_use]
    pub fn dls_animation_name(self) -> Option<String> {
        arp_event_dls_node_name(self.words[1])
    }
}

/// Maps retail `.arp` replay event IDs (`RBR!0x005fe890`) to their `.dls` Section-9 named-node
/// identifiers:
/// - `0xf000_0000..=0xf000_0009` -> `"start_animation0"`..=`"start_animation9"`
/// - `0xf000_000a..=0xf000_0013` -> `"end_animation0"`..=`"end_animation9"`
///
/// Provenance: rbr_sse_non4gb:0x005fe890, rbr_sse_non4gb:0x005fea00, rbr_sse_non4gb:0x005feac0
#[must_use]
pub fn arp_event_dls_node_name(event_id: u32) -> Option<String> {
    match event_id {
        0xf000_0000..=0xf000_0009 => Some(format!("start_animation{}", event_id - 0xf000_0000)),
        0xf000_000a..=0xf000_0013 => Some(format!("end_animation{}", event_id - 0xf000_000a)),
        _ => None,
    }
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

    /// Samples `channel 3` (`CSigEngineNoise`) on the primary car entity (`RBR!0x005fa840`/`0x005fa0c0`).
    #[must_use]
    pub fn sample_engine_noise_at(
        &self,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpEngineNoiseSample> {
        self.primary_car()?
            .sample_engine_noise_at(time_s, stay_on_last_frame)
    }

    /// Samples `channels 4..=7` (`CSigTireParticles`) on the primary car entity (`RBR!0x005fac70`/`0x005fb010`).
    #[must_use]
    pub fn sample_wheel_particles_at(
        &self,
        wheel_idx: usize,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpWheelParticleSample> {
        self.primary_car()?
            .sample_wheel_particles_at(wheel_idx, time_s, stay_on_last_frame)
    }

    /// Samples `channels 8..=11` (`CSigTyreNoise`) on the primary car entity (`RBR!0x005fae80`/`0x005fb070`).
    #[must_use]
    pub fn sample_wheel_noise_at(
        &self,
        wheel_idx: usize,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpWheelNoiseSample> {
        self.primary_car()?
            .sample_wheel_noise_at(wheel_idx, time_s, stay_on_last_frame)
    }

    /// Samples `channel 12` (`CSigDrivetrainState`) on the primary car entity (`RBR!0x005faa50`/`0x005f9df0`).
    #[must_use]
    pub fn sample_drivetrain_at(
        &self,
        time_s: f32,
        stay_on_last_frame: bool,
    ) -> Option<ArpDrivetrainSample> {
        self.primary_car()?
            .sample_drivetrain_at(time_s, stay_on_last_frame)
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
        let ch2_steer_left_sign = primary_car.map_or(-1.0, ArpEntity::steer_left_sign);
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

            let (speed_mps, fallback_steer_rad, reverse) = if let Some(pp) = prev_pos {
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
                let yaw_steer = if let Some(py) = prev_yaw {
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
                (spd, yaw_steer, rev)
            } else {
                (0.0, 0.0, false)
            };
            let steer_rad = if !ch2_steer_samples.is_empty() && ch2_steer_scale.is_some() {
                let q = (raw.time_s.max(0.0) / ARP_STEER_DT_S)
                    .min((ch2_steer_samples.len() - 1) as f32);
                let i0 = (q.floor() as usize).min(ch2_steer_samples.len() - 1);
                let i1 = (i0 + 1).min(ch2_steer_samples.len() - 1);
                let frac = (q - i0 as f32).clamp(0.0, 1.0);
                let v0 = f32::from(ch2_steer_samples[i0]) * ARP_STEER_BYTE_SCALE;
                let v1 = f32::from(ch2_steer_samples[i1]) * ARP_STEER_BYTE_SCALE;
                let norm = (v0 + (v1 - v0) * frac) * ch2_steer_left_sign;
                (norm.clamp(-1.0, 1.0)) * 0.42
            } else {
                fallback_steer_rad
            };

            prev_pos = Some(raw.position);
            prev_time = raw.time_s;
            prev_q = Some(q);
            prev_yaw = Some(yaw);

            let ch3_eng = primary_car.and_then(|c| c.sample_engine_noise_at(raw.time_s, true));
            let ch12_dt = primary_car.and_then(|c| c.sample_drivetrain_at(raw.time_s, true));

            let gear_idx = if let Some(dt_s) = ch12_dt {
                (dt_s.gear_index as u8).min(7)
            } else if reverse {
                0
            } else if speed_mps < 2.0 {
                2
            } else {
                ((speed_mps / 10.0) as u8 + 2).min(7)
            };

            let engine_rpm = if let Some(eng) = ch3_eng {
                eng.engine_rpm().clamp(0.0, 11_000.0)
            } else if let Some(dt_s) = ch12_dt {
                dt_s.engine_rpm.clamp(0.0, 11_000.0)
            } else if speed_mps < 0.05 {
                900.0
            } else {
                (1_200.0 + speed_mps * 110.0).clamp(1_100.0, 7_500.0)
            };
            let throttle = if let Some(dt_s) = ch12_dt {
                dt_s.throttle.clamp(0.0, 1.0)
            } else if let Some(eng) = ch3_eng {
                eng.throttle_load.clamp(0.0, 1.0)
            } else if speed_mps > 1.0 {
                0.8
            } else {
                0.0
            };
            let brake = ch12_dt.map_or(0.0, |dt_s| dt_s.brake_or_clutch.clamp(0.0, 1.0));

            let wheel_jounce = primary_car
                .and_then(|c| {
                    let (strut_s, _) = c.sample_wheels_at(raw.time_s, true)?;
                    // Pass true rack displacement in meters (`RBR!0x005fd370..0x005fd380`:
                    // `lerped_ch2 * base_param_f32`, typically `±0.056 m`), NOT `steer_rad` (`±0.42 rad`).
                    let steer_rack_disp = c
                        .sample_steer_at(raw.time_s)
                        .map_or(0.0, |(_, scaled)| scaled);
                    Some(c.car_header.as_ref().map_or([0.0; 4], |h| {
                        // Wire exact 3D MacPherson kinematics (`RBR!0x005ff830`, `solve_wheels_3d`)
                        // to extract vertical hub jounce relative to neutral strut travel.
                        let rest_3d = h.solve_wheels_3d([0.0; 4], 0.0);
                        let live_3d = h.solve_wheels_3d(strut_s, steer_rack_disp);
                        let fallback = h.strut_travel_to_visual_jounce(strut_s);
                        std::array::from_fn(|i| match (rest_3d[i], live_3d[i]) {
                            (Some(r0), Some(r1)) => {
                                let dz = r1.hub_vf[2] - r0.hub_vf[2];
                                if dz.is_finite() {
                                    dz.clamp(-0.35, 0.35)
                                } else {
                                    fallback[i]
                                }
                            }
                            _ => fallback[i],
                        })
                    }))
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
                engine_rpm,
                gear_idx,
                surface_id: 0,
                flags: REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
                throttle,
                brake,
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

    #[test]
    fn bundle4_arp_macpherson_3d_kinematics_exact_constraints_on_shipped_rse1() {
        let rbz = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/ghosts.rbz");
        if !rbz.is_file() {
            return;
        }
        let bytes = crate::vfs::read_rbz_entry(&rbz, "Ghosts/rse1.arp").expect("read rse1.arp");
        let arp = ArpFile::parse(&bytes).expect("parse rse1.arp");
        let hdr = arp.entities[0].car_header.as_ref().expect("car header");
        let descs = hdr.wheel_descriptors_decoded();
        for (w, desc) in descs.iter().enumerate() {
            assert_eq!(desc.is_steerable, w < 2, "wheel {w} steerable flag");
            for travel in [0.05f32, 0.15, 0.25] {
                for steer in [-0.04f32, 0.0, 0.04] {
                    let pose = desc
                        .solve_macpherson_3d(travel, steer)
                        .expect("valid MacPherson solution");
                    // Orthonormality of knuckle columns.
                    let [x, y, z] = pose.knuckle_cols;
                    assert!((vec3_len(x) - 1.0).abs() < 1e-4);
                    assert!((vec3_len(y) - 1.0).abs() < 1e-4);
                    assert!((vec3_len(z) - 1.0).abs() < 1e-4);
                    assert!(vec3_dot(x, y).abs() < 1e-4);
                    assert!(vec3_dot(y, z).abs() < 1e-4);
                    assert!(vec3_dot(z, x).abs() < 1e-4);
                    // Geometric constraints: wishbone radius, effective strut len, tie-rod len.
                    let d_arm = vec3_len(vec3_sub(pose.lbj_vf, desc.arm_pivot));
                    assert!(
                        (d_arm - desc.wishbone_len).abs() < 1e-3,
                        "wheel {w}: |P_lbj - P_arm| = {d_arm} vs L_arm = {}",
                        desc.wishbone_len
                    );
                    let l_eff = (travel + desc.min_strut_len).hypot(desc.kingpin_x);
                    let d_strut = vec3_len(vec3_sub(desc.strut_top, pose.lbj_vf));
                    assert!(
                        (d_strut - l_eff).abs() < 1e-3,
                        "wheel {w}: |P_top - P_lbj| = {d_strut} vs L_eff = {l_eff}"
                    );
                    let rack_disp = if desc.is_steerable { steer } else { 0.0 };
                    let p_rack = vec3_add(desc.rack_origin, vec3_scale(desc.rack_dir, rack_disp));
                    let d_tie = vec3_len(vec3_sub(pose.tie_vf, p_rack));
                    assert!(
                        (d_tie - desc.tie_rod_len).abs() < 1e-3,
                        "wheel {w}: |P_tie - P_rack| = {d_tie} vs L_tie = {}",
                        desc.tie_rod_len
                    );
                    assert!(pose.camber_rad.is_finite() && pose.toe_rad.is_finite());
                }
            }
            // Front wheels respond to steering rack displacement; rear wheels stay invariant.
            // Verify `K_local` kingpin tilt (`0x005ffc8c`) produces realistic camber (~6.9 deg front, ~2.1 deg rear vs broken 16.1/14.2 deg).
            let p_mid = desc.solve_macpherson_3d(0.15, 0.0).unwrap();
            let max_camber_deg = if desc.is_steerable { 8.0 } else { 3.5 };
            assert!(
                p_mid.camber_rad.to_degrees().abs() < max_camber_deg,
                "wheel {w}: K_local kingpin tilt camber {:.2} deg exceeded {max_camber_deg} deg",
                p_mid.camber_rad.to_degrees()
            );
            let p_l = desc.solve_macpherson_3d(0.15, -0.04).unwrap();
            let p_r = desc.solve_macpherson_3d(0.15, 0.04).unwrap();
            if desc.is_steerable {
                assert!(
                    (p_l.toe_rad - p_r.toe_rad).abs() > 0.1,
                    "front wheel {w} must steer with rack displacement"
                );
            } else {
                assert!((p_l.toe_rad - p_r.toe_rad).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn residual_arp_channels_3_to_12_slab_brackets_trunc_lerp_and_rse5_rse1() {
        // 1. Exact retail C `_ftol` truncation byte-lerp (`0x005fb010`/`0x005fb0d0`):
        // `a=0, b=3, t=0.5 => 1.5 -> 1` (never rounded to `2`).
        let lerped = arp_lerp_bytes_trunc(&[0, 10, 200, 0, 5, 255], &[3, 13, 100, 1, 5, 0], 0.5);
        assert_eq!(lerped, [1, 11, 150, 0, 5, 127]);

        // 2. Real shipped `Ghosts/rse5.arp` (contains ALL channels `ch0..=12`, >1024 ch3 samples,
        //    >256 ch12 samples — tests multi-slab boundary continuity at 1023->1024 and 255->256!).
        let rbz = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/ghosts.rbz");
        if !rbz.is_file() {
            return;
        }
        let rse5_bytes = crate::vfs::read_rbz_entry(&rbz, "Ghosts/rse5.arp").expect("read rse5.arp");
        let rse5 = ArpFile::parse(&rse5_bytes).expect("parse rse5.arp");
        // Verify ch3 across 1023->1024 slab boundary (`t = 1023.5 * 0.04 = 40.94 s`).
        let eng_1023 = rse5.sample_engine_noise_at(1023.0 * ARP_ENGINE_DT_S, true).expect("ch3[1023]");
        let eng_mid = rse5.sample_engine_noise_at(1023.5 * ARP_ENGINE_DT_S, true).expect("ch3[1023.5]");
        let eng_1024 = rse5.sample_engine_noise_at(1024.0 * ARP_ENGINE_DT_S, true).expect("ch3[1024]");
        assert!(
            (eng_mid.engine_rad_s - 0.5 * (eng_1023.engine_rad_s + eng_1024.engine_rad_s)).abs() < 1e-3,
            "ch3 float-endpoint lerp across 1023->1024 slab boundary must match exact midpoint"
        );
        // Verify ch12 across 255->256 slab boundary (`t = 255.5 * 0.04 = 10.22 s`) and plausible RPM.
        let dt_255 = rse5.sample_drivetrain_at(255.0 * ARP_DRIVETRAIN_DT_S, true).expect("ch12[255]");
        let dt_mid = rse5.sample_drivetrain_at(255.5 * ARP_DRIVETRAIN_DT_S, true).expect("ch12[255.5]");
        let dt_256 = rse5.sample_drivetrain_at(256.0 * ARP_DRIVETRAIN_DT_S, true).expect("ch12[256]");
        assert!(dt_mid.engine_rpm.is_finite() && dt_255.engine_rpm.is_finite() && dt_256.engine_rpm.is_finite());

        // `to_replay_recording` must use real decoded RPM/throttle from ch3/ch12 rather than synthetic `1200 + speed*110`.
        let rec = rse5.to_replay_recording("Maps/track-41_M", "Cars/Impreza03");
        let mut distinct_from_synth = 0usize;
        let mut max_rpm = 0.0f32;
        let mut min_rpm = f32::MAX;
        for f in &rec.frames {
            max_rpm = max_rpm.max(f.engine_rpm);
            min_rpm = min_rpm.min(f.engine_rpm);
            let synth = (1_200.0 + (f.speed_kmh / 3.6) * 110.0).clamp(1_100.0, 7_500.0);
            if (f.engine_rpm - synth).abs() > 250.0 {
                distinct_from_synth += 1;
            }
        }
        assert!(
            max_rpm > 3_500.0 && max_rpm < 9_500.0 && min_rpm >= 0.0 && distinct_from_synth > 50,
            "rse5.arp ch3/ch12 RPM must be real rally RPM distinct from synthetic speed formula: min={min_rpm} max={max_rpm} diff={distinct_from_synth}"
        );

        // 3. Real shipped `Ghosts/rse1.arp`: verify `ch4..7` and `ch8..11` unpack exact retail bounds.
        let rse1_bytes = crate::vfs::read_rbz_entry(&rbz, "Ghosts/rse1.arp").expect("read rse1.arp");
        let rse1 = ArpFile::parse(&rse1_bytes).expect("parse rse1.arp");
        for w in 0..4 {
            let wp = rse1.sample_wheel_particles_at(w, 5.0, true).expect("ch4..7");
            assert!((0.0..=1.0).contains(&wp.rubber_wear));
            assert!((0.0..=1.0).contains(&wp.surface_param));
            assert!((0.0..=80.0).contains(&wp.slip_speed_mps));
            assert!((0.0..=0.1).contains(&wp.loose_surface_depth_m));
            assert!((0.0..=2.0).contains(&wp.loose_dirt_flow));

            let wn = rse1.sample_wheel_noise_at(w, 5.0, true).expect("ch8..11");
            assert_eq!(wn.wheel_index, w as u32);
            assert!((0.0..=0.2).contains(&wn.param_04));
            assert!((0.0..=1000.0).contains(&wn.param_08));
            assert!((0.0..=2.0).contains(&wn.param_10));
            assert!((0.0..=10_000.0).contains(&wn.normal_load_n));
            assert_eq!(wn.const_320, 320.0);
            assert!((0.0..=200.0).contains(&wn.slip_vel_1c));
            assert!((0.0..=200.0).contains(&wn.slip_vel_28));
        }

        // 4. Verify `wheel_node_id: u32` (`RBR!0x005ff4fb`), wishbone out-of-reach clamping, and
        //    `ArpEvent::dls_animation_name` (`RBR!0x005fe890`).
        let descs = rse1
            .primary_car()
            .expect("car")
            .car_header
            .as_ref()
            .expect("hdr")
            .wheel_descriptors_decoded();
        assert_eq!(
            descs.map(|d| d.wheel_node_id),
            [1316, 1263, 1265, 1261],
            "rse1.arp wheel_node_id u32 values must match retail 0x005ff4fb"
        );
        let extreme = descs[0]
            .solve_macpherson_3d(10.0, 0.0)
            .expect("out-of-reach wishbone clamps cleanly");
        let arm_r = vec3_len(vec3_sub(extreme.lbj_vf, descs[0].arm_pivot));
        assert!(
            (arm_r - descs[0].wishbone_len).abs() < 1e-4,
            "clamped wishbone radius must stay equal to wishbone_len: got {arm_r} vs {}",
            descs[0].wishbone_len
        );
        assert_eq!(
            arp_event_dls_node_name(0xf000_0001).as_deref(),
            Some("start_animation1")
        );
        assert_eq!(
            arp_event_dls_node_name(0xf000_000a).as_deref(),
            Some("end_animation0")
        );
        assert_eq!(arp_event_dls_node_name(0xf000_0014), None);

        // Phase 2 Finding #3 (`RBR!0x005fd370`): `to_replay_recording` must feed rack displacement
        // (`±0.056 m`) rather than `steer_rad` (`±0.42 rad`) into `solve_wheels_3d` — verify the
        // difference on `rse1.arp` wheel 0 at full steer (`-0.056 m` vs `+0.42 rad` shifts hub Z by >4 cm).
        let sol_rack = descs[0].solve_macpherson_3d(0.15, -0.056).expect("rack disp");
        let sol_rad_bug = descs[0].solve_macpherson_3d(0.15, 0.42).expect("buggy steer_rad");
        assert!(
            (sol_rack.hub_vf[2] - sol_rad_bug.hub_vf[2]).abs() > 0.03,
            "rack_disp vs steer_rad must produce materially distinct hub Z: rack={} rad={}",
            sol_rack.hub_vf[2],
            sol_rad_bug.hub_vf[2]
        );
        let rse1_rec = rse1.to_replay_recording("Maps/track-71_M", "Cars/Impreza03");
        let car1 = rse1.primary_car().expect("rse1 car");
        let hdr1 = car1.car_header.as_ref().expect("rse1 hdr");
        let rest_3d = hdr1.solve_wheels_3d([0.0; 4], 0.0);
        let mut checked_steered = 0usize;
        for f in &rse1_rec.frames {
            if let Some((_, rack_disp)) = car1.sample_steer_at(f.time_s)
                && rack_disp.abs() > 0.01
                && let Some((struts, _)) = car1.sample_wheels_at(f.time_s, true)
            {
                let expected = hdr1.solve_wheels_3d(struts, rack_disp);
                let exp_jounce0 =
                    (expected[0].unwrap().hub_vf[2] - rest_3d[0].unwrap().hub_vf[2]).clamp(-0.35, 0.35);
                assert!(
                    (f.wheel_jounce[0] - exp_jounce0).abs() < 1e-4,
                    "to_replay_recording wheel_jounce[0] must match solve_wheels_3d(rack_disp): got={} exp={exp_jounce0}",
                    f.wheel_jounce[0]
                );
                checked_steered += 1;
            }
        }
        assert!(checked_steered > 10, "rse1.arp must exercise steered frames");

        // `A1-O3-3` (`RBR!0x005fd370 -> 0x006007f0 -> 0x005ff830`): verify flipped-linkage
        // `Ghosts/rse11.arp` and `Ghosts/rse12.arp` (`base_param_f32 = +0.056`, `sgn_tie = -1`)
        // align `sample_steer_at().0` and `to_replay_recording` `steer`/`wheel_steer[0]` with
        // `solve_wheels_3d(rack_disp)` toe direction (positive = left).
        for member in ["Ghosts/rse11.arp", "Ghosts/rse12.arp"] {
            let Ok(bytes) = crate::vfs::read_rbz_entry(&rbz, member) else {
                continue;
            };
            let arp = ArpFile::parse(&bytes).expect("parse flipped-linkage arp");
            let car = arp.primary_car().expect("primary car");
            let hdr = car.car_header.as_ref().expect("car header");
            assert!(
                hdr.base_param_f32 > 0.0,
                "{member} expected positive base_param_f32"
            );
            let rest = hdr.solve_wheels_3d([0.0; 4], 0.0);
            let rec = arp.to_replay_recording("Maps/track-71_M", "Cars/Impreza03");
            let mut checked = 0usize;
            for f in &rec.frames {
                if let Some((norm, rack)) = car.sample_steer_at(f.time_s)
                    && norm.abs() > 0.05
                {
                    let live = hdr.solve_wheels_3d([0.0; 4], rack);
                    let d_toe = live[0].unwrap().toe_rad - rest[0].unwrap().toe_rad;
                    assert!(
                        norm * d_toe > 0.0 && f.steer * d_toe > 0.0 && f.wheel_steer[0] * d_toe > 0.0,
                        "A1-O3-3 {member} t={}: norm={norm} steer={} w0={} must match solve_wheels_3d d_toe={d_toe}",
                        f.time_s,
                        f.steer,
                        f.wheel_steer[0]
                    );
                    checked += 1;
                }
            }
            assert!(checked > 5, "{member} must exercise steered frames (checked={checked})");
        }
    }
}
