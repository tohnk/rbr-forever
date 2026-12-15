//! `.sga` LocoMotion animation clip parser and sampler.
//!
//! Independently derived from `LocoMotion.dll`:
//! - `0x10018130` (`LoadSceneFromBuf`)
//! - `0x10014660` (`CLM_AnimationControllerPRSSampled`, chunk `(7, 0x21)`)
//! - `0x10014380` (48-byte 3×4 column-major matrix reader)
//! - `0x10017420` (XYZ float track, chunk `(8, 0x1f)`), `0x10017970` (scale track, chunk `(10, 0)`),
//!   `0x100171c0` / `0x100160f0` (Bezier `0x26` / TCB `0x2a` / Linear `0x2e` float keys)
//!
//! Verified across all 137 shipped `.sga` files under `SGA/`.

use crate::reader::Reader;
use crate::sgc::SGC_MAGIC;
use crate::{FormatError, Result};

/// One scalar keyframe inside an `.sga` float controller (`LocoMotion.dll!0x100160f0`,
/// `0x10031fb0` TCB, `0x100319d0` Bezier).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SgaFloatKey {
    pub time: f32,
    pub value: f32,
    /// Kochanek-Bartels TCB tension (`0x2a` key) or Bezier incoming X handle (`0x26` key).
    pub tension_or_in: f32,
    /// Kochanek-Bartels TCB continuity (`0x2a` key) or Bezier outgoing X handle (`0x26` key).
    pub continuity_or_out: f32,
    /// Kochanek-Bartels TCB bias (`0x2a` key).
    pub bias: f32,
    /// Bezier incoming Y handle (`0x26` key) or Kochanek-Bartels `ease_to` (`0x2a` key).
    pub in_y_or_ease_to: f32,
    /// Bezier outgoing Y handle (`0x26` key) or Kochanek-Bartels `ease_from` (`0x2a` key).
    pub out_y_or_ease_from: f32,
}

/// Scalar keyframe track (`LocoMotion.dll!0x100171c0` -> `0x100160f0`, `0x10032360`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SgaFloatTrack {
    pub pre_ort: u32,
    pub post_ort: u32,
    /// Keyframe interpolation mode: `0x26` = Bezier, `0x2a` = TCB (Kochanek-Bartels), `0x2e` = Linear.
    pub key_kind: u32,
    pub keys: Vec<SgaFloatKey>,
}

/// Exact `LocoMotion.dll!0x10031300` cyclic time wrap into `[t0, t1]`.
#[inline]
fn wrap_ort_time(t0: f32, t1: f32, t: f32) -> f32 {
    let span = t1 - t0;
    if !span.is_finite() || span <= 0.0 {
        return t;
    }
    let rem = (t - t0) % span;
    if t < t0 { rem + t1 } else { rem + t0 }
}

/// Exact `LocoMotion.dll!0x10031350` out-of-range cycle counter for `ORT == 3` (oscillate).
#[inline]
fn count_ort_cycles(t0: f32, t1: f32, t: f32) -> u32 {
    let span = t1 - t0;
    if !span.is_finite() || span <= 0.0 {
        return 1;
    }
    if t < t0 {
        (((t - t0).abs() / span).floor() as u32).saturating_add(1)
    } else if t > t1 {
        (((t - t1).abs() / span).floor() as u32).saturating_add(1)
    } else {
        0
    }
}

impl SgaFloatTrack {
    /// Evaluates the scalar track at `time` using `LocoMotion.dll`'s out-of-range time remapper
    /// (`0x10031480` -> `0x10031300`/`0x10031350`: `0`=clamp, `1`/`2`=cycle, `3`=oscillate) and
    /// Kochanek-Bartels TCB (`0x10031e80`, `0x10031fb0`, `0x1003b680`), 2D cubic Bezier
    /// (`0x10031940`, `0x100319d0`), or Linear (`0x2e`) interpolation.
    ///
    /// Provenance: locomotion_dll:0x10031e80, locomotion_dll:0x10031940, locomotion_dll:0x100319d0, locomotion_dll:0x10032360, locomotion_dll:0x10031fb0, locomotion_dll:0x1003b680, locomotion_dll:0x100160f0
    #[must_use]
    pub fn sample(&self, time: f32) -> f32 {
        let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
        let Some(first) = self.keys.first() else {
            return 0.0;
        };
        let n = self.keys.len();
        if n == 1 || !time.is_finite() {
            return fin(first.value);
        }
        let last = &self.keys[n - 1];
        let t0 = first.time;
        let t1 = last.time;
        if !t0.is_finite() || !t1.is_finite() || t1 < t0 {
            return fin(first.value);
        }
        let mut t = time;
        if t <= t0 {
            match self.pre_ort {
                0 => return fin(first.value),
                1 | 2 => t = wrap_ort_time(t0, t1, t),
                3 => {
                    let cycles = count_ort_cycles(t0, t1, t);
                    let wrapped = wrap_ort_time(t0, t1, t);
                    t = if (cycles & 1) != 0 {
                        t1 - (wrapped - t0)
                    } else {
                        wrapped
                    };
                }
                _ => return fin(first.value),
            }
        } else if t >= t1 {
            match self.post_ort {
                0 => return fin(last.value),
                1 | 2 => t = wrap_ort_time(t0, t1, t),
                3 => {
                    let cycles = count_ort_cycles(t0, t1, t);
                    let wrapped = wrap_ort_time(t0, t1, t);
                    t = if (cycles & 1) != 0 {
                        t1 - (wrapped - t0)
                    } else {
                        wrapped
                    };
                }
                _ => return fin(last.value),
            }
        }
        if t <= t0 {
            return fin(first.value);
        }
        if t >= t1 {
            return fin(last.value);
        }
        let idx = self
            .keys
            .partition_point(|k| k.time <= t)
            .saturating_sub(1);
        let next = (idx + 1).min(n - 1);
        let a = &self.keys[idx];
        let b = &self.keys[next];
        let span = b.time - a.time;
        if !a.time.is_finite() || !b.time.is_finite() || !span.is_finite() || span <= 1e-6 {
            return fin(a.value);
        }
        let u_raw = (t - a.time) / span;
        if !u_raw.is_finite() {
            return fin(a.value);
        }
        let u = u_raw.clamp(0.0, 1.0);
        let a_val = fin(a.value);
        let b_val = fin(b.value);
        let val = match self.key_kind {
            // Kochanek-Bartels TCB (`LocoMotion.dll!0x10031e80`, `0x10031fb0`, `0x1003b680`)
            0x2a => {
                let w = ease_tcb_u(u, fin(a.out_y_or_ease_from), fin(b.in_y_or_ease_to));
                let d_out = fin(tcb_outgoing_tangent(&self.keys, idx));
                let d_in = fin(tcb_incoming_tangent(&self.keys, next));
                eval_cubic_hermite(a_val, b_val, d_out, d_in, w)
            }
            // 2D Cubic Bezier (`LocoMotion.dll!0x10031940`, `0x100319d0`, `0x1003add0`, `0x1003a930`):
            // `P0 = (0, a.value)`, `P1 = (a.out_x, a.value + a.out_y)`,
            // `P2 = (1 + b.in_x, b.value + b.in_y)`, `P3 = (1, b.value)` over `u in [0, 1]`.
            0x26 => eval_bezier_float_2d(
                a_val,
                a.continuity_or_out,
                fin(a.out_y_or_ease_from),
                b.tension_or_in,
                fin(b.in_y_or_ease_to),
                b_val,
                u,
            ),
            _ => a_val + (b_val - a_val) * u,
        };
        fin(val)
    }
}

/// Evaluates a cubic Hermite spline segment `H(u)` for `u in [0, 1]`.
#[must_use]
pub fn eval_cubic_hermite(p0: f32, p1: f32, m0: f32, m1: f32, u: f32) -> f32 {
    let u2 = u * u;
    let u3 = u2 * u;
    let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    let h10 = u3 - 2.0 * u2 + u;
    let h01 = -2.0 * u3 + 3.0 * u2;
    let h11 = u3 - u2;
    h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
}

/// Evaluates `LocoMotion.dll`'s 2D scalar cubic Bezier segment (`0x100319d0` / `0x1003add0` /
/// `0x1003a930`) with control points `P0 = (0, y0)`, `P1 = (out_x, y0 + out_y)`,
/// `P2 = (1 + in_x, y1 + in_y)`, `P3 = (1, y1)` at normalized segment time `u in [0, 1]`.
///
/// Provenance: locomotion_dll:0x10031940, locomotion_dll:0x100319d0, locomotion_dll:0x1003add0, locomotion_dll:0x1003a930
#[must_use]
pub fn eval_bezier_float_2d(
    y0: f32,
    out_x: f32,
    out_y: f32,
    in_x: f32,
    in_y: f32,
    y1: f32,
    u: f32,
) -> f32 {
    let y0 = if y0.is_finite() { y0 } else { 0.0 };
    let y1 = if y1.is_finite() { y1 } else { 0.0 };
    // Retail `LocoMotion.dll!0x1003a939..0x1003a982` (`A1-O3-3`, `R1-A1-1`): `comiss 0.0, u; jb`
    // takes `jb` (`CF=1`) on both `u > 0.0` (including `+Inf`) AND `u == NaN` (x86 unordered sets
    // `CF=1, PF=1, ZF=1`), exhausting `1..31` and returning `LUT[31].y == y1`. Only `u <= 0.0`
    // (including `-Inf`, `CF=0`) returns `y0`.
    if u <= 0.0 {
        return y0;
    }
    if u.is_nan() || u >= 1.0 {
        return y1;
    }
    let u = u.clamp(0.0, 1.0);
    let x1 = if out_x.is_finite() {
        out_x.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x2 = if in_x.is_finite() {
        (1.0 + in_x).clamp(0.0, 1.0)
    } else {
        1.0
    };
    let out_y = if out_y.is_finite() { out_y } else { 0.0 };
    let in_y = if in_y.is_finite() { in_y } else { 0.0 };
    let cy1 = y0 + out_y;
    let cy2 = y1 + in_y;
    let bez_x = |s: f32| -> f32 {
        let oms = 1.0 - s;
        let s2 = s * s;
        3.0 * oms * oms * s * x1 + 3.0 * oms * s2 * x2 + s2 * s
    };
    let bez_dx = |s: f32| -> f32 {
        let oms = 1.0 - s;
        3.0 * oms * oms * x1 + 6.0 * oms * s * (x2 - x1) + 3.0 * s * s * (1.0 - x2)
    };
    // Solve monotonic `bez_x(s) = u` via safeguarded Newton-Raphson + bisection.
    let mut lo = 0.0f32;
    let mut hi = 1.0f32;
    let mut s = u;
    for _ in 0..16 {
        let fx = bez_x(s) - u;
        if fx.abs() <= 1e-6 {
            break;
        }
        if fx < 0.0 {
            lo = s;
        } else {
            hi = s;
        }
        let df = bez_dx(s);
        let next = if df.abs() > 1e-6 { s - fx / df } else { 0.5 * (lo + hi) };
        s = if next > lo && next < hi {
            next
        } else {
            0.5 * (lo + hi)
        };
    }
    let oms = 1.0 - s;
    let oms2 = oms * oms;
    let s2 = s * s;
    oms2 * oms * y0 + 3.0 * oms2 * s * cy1 + 3.0 * oms * s2 * cy2 + s2 * s * y1
}

/// Evaluates a 3D cubic Bezier curve given endpoints `p0, p1` and
/// tangent offsets `out_tan, in_tan` (`Misc/LM_Driver.ini` `[Animation Tangents]`).
#[must_use]
pub fn eval_cubic_bezier_vec3(
    p0: [f32; 3],
    out_tan: [f32; 3],
    in_tan: [f32; 3],
    p1: [f32; 3],
    u: f32,
) -> [f32; 3] {
    let t = u.clamp(0.0, 1.0);
    let omt = 1.0 - t;
    let b0 = omt * omt * omt;
    let b1 = 3.0 * omt * omt * t;
    let b2 = 3.0 * omt * t * t;
    let b3 = t * t * t;
    let mut out = [0.0f32; 3];
    for c in 0..3 {
        let c1 = p0[c] + out_tan[c] * (1.0 / 3.0);
        let c2 = p1[c] + in_tan[c] * (1.0 / 3.0);
        out[c] = b0 * p0[c] + b1 * c1 + b2 * c2 + b3 * p1[c];
    }
    out
}

/// Applies `LocoMotion.dll!0x1003b680` Kochanek-Bartels `ease_from`/`ease_to` speed warp to
/// normalized segment time `u in [0, 1]`.
///
/// Provenance: locomotion_dll:0x1003b680
#[must_use]
pub fn ease_tcb_u(u: f32, ease_from: f32, ease_to: f32) -> f32 {
    if !u.is_finite() || u <= 0.0 {
        return 0.0;
    }
    if u >= 1.0 {
        return 1.0;
    }
    let mut a = ease_from.max(0.0);
    let mut b = ease_to.max(0.0);
    let sum = a + b;
    if sum <= 0.0 || !sum.is_finite() {
        return u;
    }
    if sum > 1.0 {
        a /= sum;
        b /= sum;
    }
    let k = 1.0 / (2.0 - a - b);
    if u < a {
        (k / a) * u * u
    } else if b <= 0.0 || u <= 1.0 - b {
        (2.0 * u - a) * k
    } else {
        let d = 1.0 - u;
        1.0 - (k / b) * d * d
    }
}

/// Computes Kochanek-Bartels outgoing tangent at key `i` matching `LocoMotion.dll!0x10031fb0..0x100320d4`.
///
/// Provenance: locomotion_dll:0x10031fb0
fn tcb_outgoing_tangent(keys: &[SgaFloatKey], i: usize) -> f32 {
    let n = keys.len();
    if n < 2 || i + 1 >= n {
        return 0.0;
    }
    let cur = keys[i];
    let next = keys[i + 1];
    let tension = cur.tension_or_in.clamp(-1.0, 1.0);
    if n == 2 {
        return (1.0 - tension) * (next.value - cur.value);
    }
    if i == 0 {
        let k2 = keys[2];
        let dv02 = k2.value - cur.value;
        let dt02 = (k2.time - cur.time).max(1e-6);
        let ratio = (next.time - cur.time) / (2.0 * dt02);
        return (((0.25 - ratio) + 0.5) * dv02 + ((next.value - cur.value) - dv02 * 0.5) * 1.5)
            * (1.0 - tension);
    }
    let prev = keys[i - 1];
    let c = cur.continuity_or_out.clamp(-1.0, 1.0);
    let b = cur.bias.clamp(-1.0, 1.0);
    let dt_prev = (cur.time - prev.time).max(1e-6);
    let dt_next = (next.time - cur.time).max(1e-6);
    let r_next = (2.0 * dt_next) / (dt_prev + dt_next);
    let adjust = c.abs() + (1.0 - c.abs()) * r_next;
    let g0 = 0.5 * (1.0 - tension) * (1.0 + c) * (1.0 + b);
    let g1 = 0.5 * (1.0 - tension) * (1.0 - c) * (1.0 - b);
    adjust * (g0 * (cur.value - prev.value) + g1 * (next.value - cur.value))
}

/// Computes Kochanek-Bartels incoming tangent at key `i` matching `LocoMotion.dll!0x10031fb0..0x100320d4`.
///
/// Provenance: locomotion_dll:0x10031fb0
fn tcb_incoming_tangent(keys: &[SgaFloatKey], i: usize) -> f32 {
    let n = keys.len();
    if n < 2 || i == 0 {
        return 0.0;
    }
    let prev = keys[i - 1];
    let cur = keys[i];
    let tension = cur.tension_or_in.clamp(-1.0, 1.0);
    if n == 2 {
        return (1.0 - tension) * (cur.value - prev.value);
    }
    if i == n - 1 {
        let k_m2 = keys[n - 3];
        let dv = cur.value - k_m2.value;
        let dt = (cur.time - k_m2.time).max(1e-6);
        let ratio = (cur.time - prev.time) / (2.0 * dt);
        return (((0.25 - ratio) + 0.5) * dv + ((cur.value - prev.value) - dv * 0.5) * 1.5)
            * (1.0 - tension);
    }
    let next = keys[i + 1];
    let c = cur.continuity_or_out.clamp(-1.0, 1.0);
    let b = cur.bias.clamp(-1.0, 1.0);
    let dt_prev = (cur.time - prev.time).max(1e-6);
    let dt_next = (next.time - cur.time).max(1e-6);
    let r_prev = (2.0 * dt_prev) / (dt_prev + dt_next);
    let adjust = c.abs() + (1.0 - c.abs()) * r_prev;
    let g0 = 0.5 * (1.0 - tension) * (1.0 - c) * (1.0 + b);
    let g1 = 0.5 * (1.0 - tension) * (1.0 + c) * (1.0 - b);
    adjust * (g0 * (cur.value - prev.value) + g1 * (next.value - cur.value))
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
        if n == 1 || !time.is_finite() || !times[0].is_finite() || time <= times[0] {
            return Some(matrices[0]);
        }
        if !times[n - 1].is_finite() || time >= times[n - 1] {
            return Some(matrices[n - 1]);
        }
        let idx = times[..n].partition_point(|&t| t <= time).saturating_sub(1);
        let next = (idx + 1).min(n - 1);
        let span = times[next] - times[idx];
        if !times[idx].is_finite() || !times[next].is_finite() || !span.is_finite() || span <= 1e-6 {
            return Some(matrices[idx]);
        }
        let alpha_raw = (time - times[idx]) / span;
        if !alpha_raw.is_finite() {
            return Some(matrices[idx]);
        }
        let alpha = alpha_raw.clamp(0.0, 1.0);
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
        if !self.start_time.is_finite() || !self.end_time.is_finite() {
            return 0.0;
        }
        let d = self.end_time - self.start_time;
        if d.is_finite() { d.max(0.0) } else { 0.0 }
    }

    /// Maps an arbitrary playback clock `time` into `[start_time, end_time]`, looping if requested.
    #[must_use]
    pub fn wrap_time(&self, time: f32, looping: bool) -> f32 {
        let start = if self.start_time.is_finite() {
            self.start_time
        } else {
            0.0
        };
        if !time.is_finite() {
            return start;
        }
        let dur = self.duration();
        if !dur.is_finite() || dur <= 1e-6 {
            return start;
        }
        let rel = time - start;
        if !rel.is_finite() {
            return start;
        }
        if looping {
            let wrapped = rel.rem_euclid(dur);
            if wrapped.is_finite() {
                start + wrapped
            } else {
                start
            }
        } else {
            start + rel.clamp(0.0, dur)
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

    /// Samples a bone's local 4×4 matrix at clip-relative `elapsed_s` seconds from `start_time`
    /// (`time = self.start_time + elapsed_s`), handling clips with non-zero or negative
    /// `start_time` such as `SGA/rescuechopper_takeoff.sga` (`start_time = -8.0`).
    #[must_use]
    pub fn sample_bone_matrix_elapsed(
        &self,
        bone_name: &str,
        elapsed_s: f32,
        looping: bool,
    ) -> Option<[[f32; 4]; 4]> {
        let time = if elapsed_s.is_finite() {
            self.start_time + elapsed_s
        } else {
            self.start_time
        };
        self.sample_bone_matrix(bone_name, time, looping)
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

/// Parses an `(8, 0x1f)` separated XYZ float controller (`LocoMotion.dll!0x10017420`).
///
/// On disk, `(8, 0x1f)` stores three consecutive framed child float-controller chunks (X, Y, Z),
/// with no C-string prefix (native concatenates `"::x"`, `"::y"`, `"::z"` in RAM).
///
/// Provenance: locomotion_dll:0x10017420, locomotion_dll:0x100171c0
/// Parses an XYZ position controller (`LocoMotion.dll!0x10017420`).
///
/// Provenance: locomotion_dll:0x10017420
fn parse_xyz_float_track(payload: &[u8]) -> Result<SgaTrackData> {
    let mut r = Reader::new(payload);
    let mut tracks = [
        SgaFloatTrack::default(),
        SgaFloatTrack::default(),
        SgaFloatTrack::default(),
    ];
    for slot in &mut tracks {
        if r.is_eof() {
            break;
        }
        let hdr_size = r.read_u32()? as usize;
        if hdr_size < 8 || hdr_size > r.remaining() {
            return Err(FormatError::InvalidData {
                context: "sga.xyz_float",
                detail: format!("invalid XYZ sub-chunk header size {hdr_size}"),
            });
        }
        let _hdr = r.read_bytes(hdr_size)?;
        let plen = r.read_u32()? as usize;
        let pl = r.read_bytes(plen)?;
        *slot = parse_float_track(pl)?;
    }
    let [x, y, z] = tracks;
    Ok(SgaTrackData::XyzFloat { x, y, z })
}

/// Parses a framed scalar float controller (`LocoMotion.dll!0x100171c0` -> `0x100160f0`):
/// inner chunk `(0x0d, key_kind)` containing `(pre_ort, post_ort, key_count)` followed by packed
/// Bezier (`0x26`, 24 B), TCB (`0x2a`, 28 B), or Linear (`0x2e`, 8 B) float keys.
///
/// Provenance: locomotion_dll:0x100171c0, locomotion_dll:0x100160f0
fn parse_float_track(payload: &[u8]) -> Result<SgaFloatTrack> {
    let mut r = Reader::new(payload);
    if r.remaining() < 12 {
        return Ok(SgaFloatTrack::default());
    }
    let ihs = r.read_u32()? as usize;
    if ihs < 8 || ihs > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "sga.float_track",
            detail: format!("invalid inner controller header size {ihs}"),
        });
    }
    let ih = r.read_bytes(ihs)?;
    let mut ihr = Reader::new(ih);
    let inner_type = ihr.read_u32()?;
    let key_kind = ihr.read_u32()?;
    let iplen = r.read_u32()? as usize;
    let ipl = r.read_bytes(iplen)?;
    if inner_type != 0x0d {
        return Ok(SgaFloatTrack::default());
    }

    let mut kr = Reader::new(ipl);
    if kr.remaining() < 12 {
        return Ok(SgaFloatTrack::default());
    }
    let pre_ort = kr.read_u32()?;
    let post_ort = kr.read_u32()?;
    let key_count = kr.read_u32()? as usize;
    let key_stride = match key_kind {
        0x26 => 24usize, // Bezier: time, value, in_tan[2], out_tan[2]
        0x2a => 28usize, // TCB: time, value, tension, continuity, bias, ease_to, ease_from
        0x2e => 8usize,  // Linear: time, value
        _ => {
            return Ok(SgaFloatTrack {
                pre_ort,
                post_ort,
                key_kind,
                keys: Vec::new(),
            });
        }
    };
    let needed = key_count
        .checked_mul(key_stride)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sga.float_track",
            detail: format!("overflowing float key count {key_count}"),
        })?;
    if needed > kr.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: kr.pos(),
            needed,
            available: kr.remaining(),
        });
    }

    let mut keys = Vec::with_capacity(key_count);
    for _ in 0..key_count {
        let time = kr.read_f32()?;
        let value = kr.read_f32()?;
        let (tension_or_in, continuity_or_out, bias, in_y_or_ease_to, out_y_or_ease_from) =
            match key_kind {
                0x26 => {
                    let in_x = kr.read_f32()?;
                    let in_y = kr.read_f32()?;
                    let out_x = kr.read_f32()?;
                    let out_y = kr.read_f32()?;
                    (in_x, out_x, 0.0, in_y, out_y)
                }
                0x2a => {
                    let tension = kr.read_f32()?;
                    let continuity = kr.read_f32()?;
                    let bias = kr.read_f32()?;
                    let ease_to = kr.read_f32()?;
                    let ease_from = kr.read_f32()?;
                    (tension, continuity, bias, ease_to, ease_from)
                }
                _ => (0.0, 0.0, 0.0, 0.0, 0.0),
            };
        keys.push(SgaFloatKey {
            time,
            value,
            tension_or_in,
            continuity_or_out,
            bias,
            in_y_or_ease_to,
            out_y_or_ease_from,
        });
    }

    Ok(SgaFloatTrack {
        pre_ort,
        post_ort,
        key_kind,
        keys,
    })
}

/// Parses a framed `(10, 0)` 3D scale controller (`LocoMotion.dll!0x10017970` -> `0x10016c90`):
/// inner chunk `(0x0d, key_kind)` containing `(pre_ort, post_ort, key_count)` followed by packed
/// Bezier (`0x25`, 80 B), TCB (`0x29`, 52 B), or Linear (`0x2d`, 32 B) scale keys.
///
/// Provenance: locomotion_dll:0x10017970, locomotion_dll:0x10016c90
/// Parses a scale controller (`LocoMotion.dll!0x10017970`, `0x10016c90`).
///
/// Provenance: locomotion_dll:0x10017970, locomotion_dll:0x10016c90
fn parse_scale_track(payload: &[u8]) -> Result<SgaTrackData> {
    let mut r = Reader::new(payload);
    if r.remaining() < 12 {
        return Ok(SgaTrackData::Scale(SgaScaleTrack::default()));
    }
    let ihs = r.read_u32()? as usize;
    if ihs < 8 || ihs > r.remaining() {
        return Err(FormatError::InvalidData {
            context: "sga.scale_track",
            detail: format!("invalid inner scale controller header size {ihs}"),
        });
    }
    let ih = r.read_bytes(ihs)?;
    let mut ihr = Reader::new(ih);
    let inner_type = ihr.read_u32()?;
    let key_kind = ihr.read_u32()?;
    let iplen = r.read_u32()? as usize;
    let ipl = r.read_bytes(iplen)?;
    if inner_type != 0x0d {
        return Ok(SgaTrackData::Scale(SgaScaleTrack::default()));
    }

    let mut kr = Reader::new(ipl);
    if kr.remaining() < 12 {
        return Ok(SgaTrackData::Scale(SgaScaleTrack::default()));
    }
    let pre_ort = kr.read_u32()?;
    let post_ort = kr.read_u32()?;
    let key_count = kr.read_u32()? as usize;
    let (key_stride, tail_skip) = match key_kind {
        0x25 => (80usize, 64usize), // Bezier: time + scale[3] + angle + axis[3] + 4*vec3
        0x29 => (52usize, 36usize), // TCB: time + scale[3] + angle + axis[3] + 5*f32
        0x2d => (32usize, 16usize), // Linear: time + scale[3] + angle + axis[3]
        _ => {
            return Ok(SgaTrackData::Scale(SgaScaleTrack {
                pre_ort,
                post_ort,
                key_kind,
                keys: Vec::new(),
            }));
        }
    };
    let needed = key_count
        .checked_mul(key_stride)
        .ok_or_else(|| FormatError::InvalidData {
            context: "sga.scale_track",
            detail: format!("overflowing scale key count {key_count}"),
        })?;
    if needed > kr.remaining() {
        return Err(FormatError::UnexpectedEof {
            offset: kr.pos(),
            needed,
            available: kr.remaining(),
        });
    }

    let mut keys = Vec::with_capacity(key_count);
    for _ in 0..key_count {
        let time = kr.read_f32()?;
        let value = kr.read_vec3()?;
        kr.skip(tail_skip)?;
        keys.push(SgaVec3Key { time, value });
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

    #[test]
    fn tcb_and_bezier_evaluators_differ_from_linear_and_hit_keyframe_endpoints() {
        // 3-key arch: (0, 0) -> (1, 10) -> (2, 0). Tension=0 (Catmull-Rom) overshoots smoothly
        // compared to Tension=+1 (tight flat tangents -> S-curve slower start).
        let make_tcb = |tension: f32| SgaFloatTrack {
            pre_ort: 0,
            post_ort: 0,
            key_kind: 0x2a,
            keys: vec![
                SgaFloatKey { time: 0.0, value: 0.0, tension_or_in: tension, continuity_or_out: 0.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
                SgaFloatKey { time: 1.0, value: 10.0, tension_or_in: tension, continuity_or_out: 0.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
                SgaFloatKey { time: 2.0, value: 0.0, tension_or_in: tension, continuity_or_out: 0.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
            ],
        };
        let smooth = make_tcb(0.0);
        let tight = make_tcb(1.0);
        assert!((smooth.sample(0.0) - 0.0).abs() < 1e-5);
        assert!((smooth.sample(1.0) - 10.0).abs() < 1e-5);
        assert!((smooth.sample(2.0) - 0.0).abs() < 1e-5);
        // At t=0.5, smooth TCB rises faster than linear (5.0) while tight TCB (tension=1 -> m0=m1=0)
        // stays at 5.0 (symmetric Hermite with zero tangents); at t=0.25 tight < linear < smooth!
        assert!(smooth.sample(0.25) > 2.5, "smooth TCB should lead linear at t=0.25: {}", smooth.sample(0.25));
        assert!(tight.sample(0.25) < 2.5, "tight TCB (tension=1) should ease-in below linear at t=0.25: {}", tight.sample(0.25));

        // 3D cubic Bezier with LM_Driver-style Z tangent offset curves away from chord!
        let mid = eval_cubic_bezier_vec3([0.0, 0.0, 0.0], [0.0, 0.0, 300.0], [0.0, 0.0, -300.0], [100.0, 0.0, 0.0], 0.25);
        assert!(mid[2] > 10.0, "Bezier out-tangent +Z should bow curve toward +Z: {mid:?}");
        let end = eval_cubic_bezier_vec3([0.0, 0.0, 0.0], [0.0, 0.0, 300.0], [0.0, 0.0, -300.0], [100.0, 0.0, 0.0], 1.0);
        assert!((end[0] - 100.0).abs() < 1e-4 && end[2].abs() < 1e-4);

        // Audit M4: 2D Bezier (`0x26`) with standard `±1/3` time handles and zero Y tangents on a
        // flat segment must evaluate identically to `0.0` (never phantom `+0.34`), and non-zero
        // `out_y`/`in_y` must curve accurately.
        let flat_bez = SgaFloatTrack {
            pre_ort: 0,
            post_ort: 0,
            key_kind: 0x26,
            keys: vec![
                SgaFloatKey { time: 9.72, value: 0.0, tension_or_in: -1.0 / 3.0, continuity_or_out: 1.0 / 3.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
                SgaFloatKey { time: 13.8, value: 0.0, tension_or_in: -1.0 / 3.0, continuity_or_out: 1.0 / 3.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
            ],
        };
        assert!(
            flat_bez.sample(11.76).abs() < 1e-6,
            "flat 0x26 Bezier must stay 0.0, got {}",
            flat_bez.sample(11.76)
        );
        let curved_bez = SgaFloatTrack {
            pre_ort: 0,
            post_ort: 0,
            key_kind: 0x26,
            keys: vec![
                SgaFloatKey { time: 0.0, value: 0.0, tension_or_in: -1.0 / 3.0, continuity_or_out: 1.0 / 3.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 4.0 },
                SgaFloatKey { time: 2.0, value: 0.0, tension_or_in: -1.0 / 3.0, continuity_or_out: 1.0 / 3.0, bias: 0.0, in_y_or_ease_to: 4.0, out_y_or_ease_from: 0.0 },
            ],
        };
        // For uniform `x1 = 1/3, x2 = 2/3`, `s == u = 0.5`: `B_y(0.5) = 3*(0.25)*0.5*4 + 3*0.5*(0.25)*4 = 3.0`.
        assert!((curved_bez.sample(1.0) - 3.0).abs() < 1e-5, "got {}", curved_bez.sample(1.0));

        // Verify against real shipped `anim2_REDBULL_can1b_01.sga` `Camera ROTO::Roll` when present.
        let redbull = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/SGA/anim2_REDBULL_can1b_01.sga");
        if redbull.is_file() {
            let anim = SgaAnimation::parse(&std::fs::read(&redbull).unwrap()).unwrap();
            let roll = anim
                .tracks
                .iter()
                .find(|t| t.name.eq_ignore_ascii_case("Camera ROTO::Roll"))
                .expect("Camera ROTO::Roll present in anim2_REDBULL_can1b_01.sga");
            if let SgaTrackData::Float(tr) = &roll.data {
                assert!(
                    tr.sample(11.76).abs() < 1e-5,
                    "shipped flat Camera ROTO::Roll must evaluate to 0.0, got {}",
                    tr.sample(11.76)
                );
            } else {
                panic!("expected FloatScalar track for Camera ROTO::Roll");
            }
        }

        // Audit L2: Exact `LocoMotion.dll!0x10031fb0` continuity sign + `|c|` timing blend + `0x1003b680` ease.
        let tcb_corner = [
            SgaFloatKey { time: 0.0, value: 0.0, tension_or_in: 0.0, continuity_or_out: 0.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
            SgaFloatKey { time: 1.0, value: 10.0, tension_or_in: 0.0, continuity_or_out: -1.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
            SgaFloatKey { time: 4.0, value: 10.0, tension_or_in: 0.0, continuity_or_out: 0.0, bias: 0.0, in_y_or_ease_to: 0.0, out_y_or_ease_from: 0.0 },
        ];
        assert!(tcb_outgoing_tangent(&tcb_corner, 1).abs() < 1e-5);
        assert!((tcb_incoming_tangent(&tcb_corner, 1) - 10.0).abs() < 1e-5);
        assert!((ease_tcb_u(0.5, 0.0, 0.0) - 0.5).abs() < 1e-6);
        assert!(ease_tcb_u(0.25, 0.5, 0.0) < 0.25, "ease_from must slow departure");
        assert!(ease_tcb_u(0.75, 0.0, 0.5) > 0.75, "ease_to must decelerate into target");
        // Audit R2-L3: boundary `u = 1.0` with `ease_to = 0.0` must return exact `1.0` (never NaN).
        assert_eq!(ease_tcb_u(1.0, 0.5, 0.0), 1.0);
        assert_eq!(ease_tcb_u(0.0, 0.0, 0.5), 0.0);
        assert_eq!(ease_tcb_u(f32::NAN, 0.5, 0.5), 0.0);
        assert!(ease_tcb_u(1.0 - f32::EPSILON, 0.5, 0.0).is_finite());
    }

    #[test]
    fn stage1b2_l15_sga_float_track_pre_post_ort_cycle_and_oscillate() {
        let mk = |pre_ort: u32, post_ort: u32| SgaFloatTrack {
            pre_ort,
            post_ort,
            key_kind: 0x2e, // Linear
            keys: vec![
                SgaFloatKey {
                    time: 0.0,
                    value: 0.0,
                    tension_or_in: 0.0,
                    continuity_or_out: 0.0,
                    bias: 0.0,
                    in_y_or_ease_to: 0.0,
                    out_y_or_ease_from: 0.0,
                },
                SgaFloatKey {
                    time: 10.0,
                    value: 100.0,
                    tension_or_in: 0.0,
                    continuity_or_out: 0.0,
                    bias: 0.0,
                    in_y_or_ease_to: 0.0,
                    out_y_or_ease_from: 0.0,
                },
            ],
        };
        // post_ort = 2 (cycle): t=12.5 wraps to 2.5 -> value 25.0 (not clamped 100.0).
        let cyc = mk(2, 2);
        assert!((cyc.sample(12.5) - 25.0).abs() < 1e-4, "post_ort=2 cycle at 12.5 got {}", cyc.sample(12.5));
        assert!((cyc.sample(-2.5) - 75.0).abs() < 1e-4, "pre_ort=2 cycle at -2.5 got {}", cyc.sample(-2.5));
        // post_ort = 3 (oscillate / ping-pong): t=12.0 reflects to 8.0 -> value 80.0; t=22.0 -> 20.0.
        let osc = mk(3, 3);
        assert!((osc.sample(12.0) - 80.0).abs() < 1e-4, "post_ort=3 ping-pong at 12.0 got {}", osc.sample(12.0));
        assert!((osc.sample(22.0) - 20.0).abs() < 1e-4, "post_ort=3 ping-pong at 22.0 got {}", osc.sample(22.0));
        assert!((osc.sample(-2.0) - 20.0).abs() < 1e-4, "pre_ort=3 ping-pong at -2.0 got {}", osc.sample(-2.0));
    }

    #[test]
    fn a1_o3_3_bezier_pos_inf_and_non_finite_key_sanitization() {
        // LocoMotion.dll!0x1003a939..0x1003a982 (`R1-A1-1`): +Inf and NaN (`CF=1` unordered) -> y1,
        // -Inf and u <= 0.0 -> y0.
        assert_eq!(
            eval_bezier_float_2d(1.0, 0.2, 0.0, -0.2, 0.0, 2.0, f32::INFINITY),
            2.0
        );
        assert_eq!(
            eval_bezier_float_2d(1.0, 0.2, 0.0, -0.2, 0.0, 2.0, f32::NEG_INFINITY),
            1.0
        );
        assert_eq!(
            eval_bezier_float_2d(1.0, 0.2, 0.0, -0.2, 0.0, 2.0, f32::NAN),
            2.0
        );
        // Non-finite key values / out_y / in_y must sanitize to finite floats across all paths.
        let tr = SgaFloatTrack {
            pre_ort: 0,
            post_ort: 0,
            key_kind: 0x26,
            keys: vec![
                SgaFloatKey {
                    time: 0.0,
                    value: f32::NAN,
                    tension_or_in: 0.0,
                    continuity_or_out: 0.3,
                    bias: 0.0,
                    in_y_or_ease_to: 0.0,
                    out_y_or_ease_from: f32::INFINITY,
                },
                SgaFloatKey {
                    time: 1.0,
                    value: f32::INFINITY,
                    tension_or_in: -0.3,
                    continuity_or_out: 0.0,
                    bias: 0.0,
                    in_y_or_ease_to: f32::NEG_INFINITY,
                    out_y_or_ease_from: 0.0,
                },
            ],
        };
        assert!(tr.sample(-1.0).is_finite());
        assert!(tr.sample(0.5).is_finite());
        assert!(tr.sample(2.0).is_finite());
        assert!(tr.sample(f32::NAN).is_finite());
    }
}
