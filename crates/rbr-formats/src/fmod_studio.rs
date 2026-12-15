//! FMOD Studio `RIFF`/`FEV ` (`FMT = 125`) project graph parser, `.strings.bank` `STDT`
//! radix-tree decoder, and RSF car-to-bank resolver.
//!
//! Independently derived from all 57 RSF `AudioFMOD/*.bank` + `*.strings.bank` pairs and
//! `Plugins/NGP/bin/x64/NgpFmodDaemon.exe` (`FUN_1400085a0`, `FUN_14000aa00`, `FUN_14000b310`):
//! - `.strings.bank` `STDT` chunk: radix tree mapping 16-byte GUIDs to `event:/...`, `bus:/...`,
//!   and `parameter:/...` paths (`57/57` banks decoded cleanly).
//! - `.bank` `LIST[PROJ]` chunks: `EVTS` (`EVNT`/`EVTB`), `PMLS` (`PMLO`/`PMLB`/`CTRO`),
//!   `PRMS` (`PARM`/`PRMB`), `CTRS` (`CTRL`), `CRVS` (`CURV`), `MPGS` (`MAP `), `WAIS`
//!   (`WAIT`/`WAIB`/`INST`/`PRPS`), `MUIS` (`MUIT`/`MUIB`/`PLST`/`INST`/`PRPS`), `GBSS`
//!   (`GBUS`/`BUS `/`PRPS`), `MBSS` (`MBUS`/`BUS `/`PRPS`), and `WAVS` (`WAV ` -> `(snd_idx, sample_idx)`).
//!
//! Provenance: `ngpfmod_daemon_x64:0x1400085a0`, `ngpfmod_daemon_x64:0x14000a4f0`,
//! `ngpfmod_daemon_x64:0x14000aa00`, `ngpfmod_daemon_x64:0x14000b310`.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::bnk::FmodBank;
use crate::ini::IniDoc;
use crate::{FormatError, Result};

/// 16-byte FMOD Studio object GUID.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct FmodGuid(pub [u8; 16]);

impl FmodGuid {
    #[must_use]
    pub fn is_zero(&self) -> bool {
        self.0 == [0u8; 16]
    }

    fn from_slice(s: &[u8]) -> Option<Self> {
        let arr: [u8; 16] = s.get(..16)?.try_into().ok()?;
        Some(Self(arr))
    }
}

/// FMOD Studio parameter metadata (`PRMB`, `fmodstudio.dll!0x1800aaf2b..0x1800ab387`).
#[derive(Debug, Clone)]
pub struct FmodParameterDef {
    pub guid: FmodGuid,
    pub name: String,
    /// `PRMB` `@16` parameter flags (`bit 2 = 0x4` enables asymmetric `seek_speed_descending`).
    pub flags: u32,
    /// `PRMB` `@20` parameter type (`0` = User, `1` = Distance, `2` = EventConeAngle,
    /// `7` -> `8` = SpeedAbsolute; verified `fmodstudio.dll!0x1800ab05b..0x1800ab0cb`).
    pub param_type: u32,
    pub min: f32,
    pub max: f32,
    pub default_value: f32,
    /// Ascending linear slew rate (units/s; `0.0` = instant jump per `fmodstudio.dll!0x180014e88`).
    pub seek_speed: f32,
    /// Descending linear slew rate (units/s; equals `seek_speed` unless `flags & 4 != 0`).
    pub seek_speed_descending: f32,
}

/// Single control point on an FMOD Studio automation curve (`CURV`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FmodCurvePoint {
    pub x: f32,
    pub y: f32,
    /// Shape factor in `[-1.0, 1.0]`: `0.0` linear, `< 0` concave-down (fast start), `> 0` convex (slow start).
    pub shape: f32,
    /// `0` = power/exponential curve, `1` = S-curve ease-in-out.
    pub point_type: u32,
}

/// Piecewise automation curve (`CURV`).
#[derive(Debug, Clone, PartialEq)]
pub struct FmodCurve {
    pub points: Vec<FmodCurvePoint>,
}

#[inline]
fn next_up_f32(x: f32) -> f32 {
    if x.is_nan() || x == f32::INFINITY {
        return x;
    }
    if x == 0.0 {
        return f32::from_bits(1);
    }
    let bits = x.to_bits();
    if x > 0.0 {
        f32::from_bits(bits + 1)
    } else {
        f32::from_bits(bits - 1)
    }
}

#[inline]
fn next_down_f32(x: f32) -> f32 {
    -next_up_f32(-x)
}

impl FmodCurve {
    /// True iff all knots have finite, non-decreasing `x` coordinates (eligible for `O(log K)`
    /// [`Self::eval_sorted`]).
    #[must_use]
    pub fn is_sorted_x(&self) -> bool {
        if self.points.is_empty() {
            return true;
        }
        if !self.points[0].x.is_finite() {
            return false;
        }
        self.points
            .windows(2)
            .all(|w| w[1].x.is_finite() && w[0].x <= w[1].x)
    }

    /// Evaluates a verified non-decreasing curve in `O(log K)` time with exact right-continuous
    /// vertical-step semantics. Callers must ensure [`Self::is_sorted_x`] is true.
    #[must_use]
    pub fn eval_sorted(&self, x: f32) -> f32 {
        if self.points.is_empty() {
            return 0.0;
        }
        if !x.is_finite() {
            return self.points[0].y;
        }
        if self.points.len() == 1 || x < self.points[0].x {
            return self.points[0].y;
        }
        let last = self.points[self.points.len() - 1];
        if x >= last.x {
            return last.y;
        }
        let hi = self.points.partition_point(|p| p.x <= x);
        if hi == 0 {
            return self.points[0].y;
        }
        if hi >= self.points.len() {
            return last.y;
        }
        let p0 = self.points[hi - 1];
        let p1 = self.points[hi];
        if x == p0.x {
            return p0.y;
        }
        let dx = p1.x - p0.x;
        if dx <= 0.0 {
            return p0.y;
        }
        let t = ((x - p0.x) / dx).clamp(0.0, 1.0);
        let u = apply_fmod_curve_shape(t, p0.shape, p0.point_type);
        p0.y + (p1.y - p0.y) * u
    }

    /// Evaluates segment `i` (`points[i] -> points[i + 1]`) directly using the exact same
    /// interpolation formula as [`Self::eval`].
    #[inline]
    #[must_use]
    pub fn eval_segment(&self, i: usize, x: f32) -> f32 {
        let p0 = self.points[i];
        let p1 = self.points[i + 1];
        let dx = p1.x - p0.x;
        let t = ((x - p0.x) / dx).clamp(0.0, 1.0);
        let u = apply_fmod_curve_shape(t, p0.shape, p0.point_type);
        p0.y + (p1.y - p0.y) * u
    }

    /// Evaluates the curve at parameter coordinate `x` (clamped at endpoints).
    ///
    /// Exact right-continuous semantics at vertical steps (`p0.x == p1.x`, `dx <= 0.0`):
    /// coordinates strictly below `step_x` evaluate the incoming segment all the way up to
    /// `next_down_f32(step_x)`, while `x == step_x` lands on the right-most knot value at `step_x`.
    /// Uses exact sequential segment scanning so unsorted knot tables preserve identical semantics
    /// regardless of knot count, returning exact authored knot values at exact knot coordinates
    /// so sequential `eval` and binary-search `eval_sorted` agree bit-for-bit on sorted curves.
    #[must_use]
    pub fn eval(&self, x: f32) -> f32 {
        if self.points.is_empty() {
            return 0.0;
        }
        if !x.is_finite() {
            return self.points[0].y;
        }
        if self.points.len() == 1 || x < self.points[0].x {
            return self.points[0].y;
        }
        let last = self.points[self.points.len() - 1];
        if x > last.x {
            return last.y;
        }
        for i in 0..self.points.len() - 1 {
            let p0 = self.points[i];
            let p1 = self.points[i + 1];
            let dx = p1.x - p0.x;
            if dx <= 0.0 {
                // Vertical step discontinuity at `p0.x == p1.x` (or non-increasing knot).
                if x <= p1.x {
                    // Advance past consecutive steps at the same coordinate so `x == step_x`
                    // lands on the right-most knot value.
                    if let Some(p2) = self.points.get(i + 2)
                        && p2.x <= p1.x
                        && x >= p0.x
                    {
                        continue;
                    }
                    return if x < p0.x { p0.y } else { p1.y };
                }
                continue;
            }
            if x <= p1.x {
                // If `x` sits exactly on `p1.x`, resolve any following vertical step or return
                // the exact authored knot `p1.y` (avoiding `p0.y + (p1.y - p0.y)` rounding drift).
                if x == p1.x {
                    if let Some(p2) = self.points.get(i + 2)
                        && p2.x <= p1.x
                    {
                        continue;
                    }
                    return p1.y;
                }
                if x == p0.x {
                    return p0.y;
                }
                let t = ((x - p0.x) / dx).clamp(0.0, 1.0);
                let u = apply_fmod_curve_shape(t, p0.shape, p0.point_type);
                return p0.y + (p1.y - p0.y) * u;
            }
        }
        last.y
    }

    /// Bisects the boundary between `eval(x) < target_y` and `eval(x) >= target_y` on a knot-free
    /// monotone interval `[x_lo, x_hi]`, using `eval_sorted` when `sorted` is true and seeding a
    /// verified closed-form bracket on linear (`shape == 0`) sorted segments.
    #[must_use]
    pub fn bisect_lower_x_for_y_with_hint(
        &self,
        x_lo: f32,
        x_hi: f32,
        target_y: f32,
        sorted: bool,
    ) -> (f32, f32) {
        if !x_lo.is_finite() || !x_hi.is_finite() || !target_y.is_finite() || x_lo >= x_hi {
            return (x_lo, x_hi);
        }
        let eval_at = |x: f32| if sorted { self.eval_sorted(x) } else { self.eval(x) };
        let y_lo = eval_at(x_lo);
        let y_hi = eval_at(x_hi);
        if !y_lo.is_finite() || !y_hi.is_finite() {
            return (x_lo, x_hi);
        }
        let increasing = y_hi >= y_lo;
        if increasing {
            if y_lo >= target_y {
                return (x_lo, x_lo);
            }
            if y_hi < target_y {
                return (x_hi, x_hi);
            }
        } else {
            if y_hi >= target_y {
                return (x_hi, x_hi);
            }
            if y_lo < target_y {
                return (x_lo, x_lo);
            }
        }
        let mut a = x_lo;
        let mut b = x_hi;
        // Closed-form verified seed on linear sorted segments: narrows `[a, b]` to ~8 ULPs in O(1)!
        if sorted && self.points.len() >= 2 {
            let hi = self.points.partition_point(|p| p.x <= x_lo);
            if hi > 0 && hi < self.points.len() {
                let p0 = self.points[hi - 1];
                let p1 = self.points[hi];
                let dx = p1.x - p0.x;
                let dy = p1.y - p0.y;
                if p0.x <= x_lo
                    && x_hi <= p1.x
                    && p0.shape.abs() < 1e-4
                    && dx > 0.0
                    && dy.abs() > 0.0
                {
                    let est = (p0.x + ((target_y - p0.y) / dy) * dx).clamp(x_lo, x_hi);
                    let mut ca = est;
                    let mut cb = est;
                    for _ in 0..4 {
                        ca = next_down_f32(ca).max(x_lo);
                        cb = next_up_f32(cb).min(x_hi);
                    }
                    let yca = eval_at(ca);
                    let ycb = eval_at(cb);
                    let ok = yca.is_finite()
                        && ycb.is_finite()
                        && if increasing {
                            yca < target_y && ycb >= target_y
                        } else {
                            yca >= target_y && ycb < target_y
                        };
                    if ok {
                        a = ca;
                        b = cb;
                    }
                }
            }
        }
        for _ in 0..48 {
            let mid = a + 0.5 * (b - a);
            if mid <= a || mid >= b {
                break;
            }
            let ym = eval_at(mid);
            if !ym.is_finite() {
                return (a, b);
            }
            let go_right = if increasing { ym < target_y } else { ym >= target_y };
            if go_right {
                a = mid;
            } else {
                b = mid;
            }
        }
        (a, b)
    }

    /// Bisects the boundary between `eval(x) <= target_y` and `eval(x) > target_y` on a knot-free
    /// monotone interval `[x_lo, x_hi]`, using `eval_sorted` when `sorted` is true and seeding a
    /// verified closed-form bracket on linear (`shape == 0`) sorted segments.
    #[must_use]
    pub fn bisect_upper_x_for_y_with_hint(
        &self,
        x_lo: f32,
        x_hi: f32,
        target_y: f32,
        sorted: bool,
    ) -> (f32, f32) {
        if !x_lo.is_finite() || !x_hi.is_finite() || !target_y.is_finite() || x_lo >= x_hi {
            return (x_lo, x_hi);
        }
        let eval_at = |x: f32| if sorted { self.eval_sorted(x) } else { self.eval(x) };
        let y_lo = eval_at(x_lo);
        let y_hi = eval_at(x_hi);
        if !y_lo.is_finite() || !y_hi.is_finite() {
            return (x_lo, x_hi);
        }
        let increasing = y_hi >= y_lo;
        if increasing {
            if y_hi <= target_y {
                return (x_hi, x_hi);
            }
            if y_lo > target_y {
                return (x_lo, x_lo);
            }
        } else {
            if y_lo <= target_y {
                return (x_lo, x_lo);
            }
            if y_hi > target_y {
                return (x_hi, x_hi);
            }
        }
        let mut a = x_lo;
        let mut b = x_hi;
        if sorted && self.points.len() >= 2 {
            let hi = self.points.partition_point(|p| p.x <= x_lo);
            if hi > 0 && hi < self.points.len() {
                let p0 = self.points[hi - 1];
                let p1 = self.points[hi];
                let dx = p1.x - p0.x;
                let dy = p1.y - p0.y;
                if p0.x <= x_lo
                    && x_hi <= p1.x
                    && p0.shape.abs() < 1e-4
                    && dx > 0.0
                    && dy.abs() > 0.0
                {
                    let est = (p0.x + ((target_y - p0.y) / dy) * dx).clamp(x_lo, x_hi);
                    let mut ca = est;
                    let mut cb = est;
                    for _ in 0..4 {
                        ca = next_down_f32(ca).max(x_lo);
                        cb = next_up_f32(cb).min(x_hi);
                    }
                    let yca = eval_at(ca);
                    let ycb = eval_at(cb);
                    let ok = yca.is_finite()
                        && ycb.is_finite()
                        && if increasing {
                            yca <= target_y && ycb > target_y
                        } else {
                            yca > target_y && ycb <= target_y
                        };
                    if ok {
                        a = ca;
                        b = cb;
                    }
                }
            }
        }
        for _ in 0..48 {
            let mid = a + 0.5 * (b - a);
            if mid <= a || mid >= b {
                break;
            }
            let ym = eval_at(mid);
            if !ym.is_finite() {
                return (a, b);
            }
            let go_right = if increasing { ym <= target_y } else { ym > target_y };
            if go_right {
                a = mid;
            } else {
                b = mid;
            }
        }
        (a, b)
    }

    /// Bisects the boundary between `self.eval(x) < target_y` and `self.eval(x) >= target_y`
    /// on a knot-free monotone interval `[x_lo, x_hi]` (`x_lo <= a <= b <= x_hi`).
    #[must_use]
    pub fn bisect_lower_x_for_y(&self, x_lo: f32, x_hi: f32, target_y: f32) -> (f32, f32) {
        self.bisect_lower_x_for_y_with_hint(x_lo, x_hi, target_y, self.is_sorted_x())
    }

    /// Bisects the boundary between `self.eval(x) <= target_y` and `self.eval(x) > target_y`
    /// on a knot-free monotone interval `[x_lo, x_hi]` (`x_lo <= a <= b <= x_hi`).
    #[must_use]
    pub fn bisect_upper_x_for_y(&self, x_lo: f32, x_hi: f32, target_y: f32) -> (f32, f32) {
        self.bisect_upper_x_for_y_with_hint(x_lo, x_hi, target_y, self.is_sorted_x())
    }

    /// Alias for [`Self::bisect_lower_x_for_y`].
    #[must_use]
    pub fn bisect_x_for_y(&self, x_lo: f32, x_hi: f32, target_y: f32) -> (f32, f32) {
        self.bisect_lower_x_for_y(x_lo, x_hi, target_y)
    }
}

/// Exact `fmodstudio.dll!0x1800c0b00..0x1800c0b33` & `0x1800e8fd0..0x1800e9146` curve shaping
/// function (`shape in [-1, 1]`, `A3b-O4-3`):
/// - `point_type == 0`: linear when `|shape| < 0.00578`, else `(exp(k * t) - 1) / (exp(k) - 1)`
///   with `k = 6.9521976 * shape` (`shape = ±0.25` gives `u(0.5) = 0.70455 / 0.29545`).
/// - `point_type == 1`, `shape > 0`: power S-curve with `p = 1.0 + 2.0 * shape`.
/// - `point_type == 1`, `shape < 0`: cubic blend `c(t) = 0.5 + 0.5*(2t - 1)^3`; `t + shape * (t - c)`.
#[inline]
fn apply_fmod_curve_shape(t: f32, shape: f32, point_type: u32) -> f32 {
    if shape.is_nan() {
        return shape;
    }
    let s = shape.clamp(-1.0, 1.0);
    if s == 0.0 {
        return t;
    }
    match point_type {
        0 => {
            if s.abs() < 0.005_78 {
                return t;
            }
            let k = 6.952_197_6 * s;
            let denom = k.exp() - 1.0;
            ((k * t).exp() - 1.0) / denom
        }
        1 => {
            if s > 0.0 {
                let p = 1.0 + 2.0 * s;
                if t <= 0.5 {
                    0.5 * (2.0 * t).powf(p)
                } else {
                    1.0 - 0.5 * (2.0 * (1.0 - t)).powf(p)
                }
            } else {
                let u = 2.0 * t - 1.0;
                let c = 0.5 + 0.5 * u * u * u;
                t + s * (t - c)
            }
        }
        _ => t,
    }
}

/// Piecewise-linear transfer map (`MAP `), e.g. fader `-42..+10` -> `-80..+10 dB` or `-1..+1` -> `±24` semitones.
#[derive(Debug, Clone, PartialEq)]
pub struct FmodMap {
    pub points: Vec<(f32, f32)>,
}

impl FmodMap {
    /// True iff all map points have finite, non-decreasing input coordinates (eligible for
    /// `O(log M)` [`Self::eval_sorted`]).
    #[must_use]
    pub fn is_sorted_x(&self) -> bool {
        if self.points.is_empty() {
            return true;
        }
        if !self.points[0].0.is_finite() {
            return false;
        }
        self.points
            .windows(2)
            .all(|w| w[1].0.is_finite() && w[0].0 <= w[1].0)
    }

    /// Evaluates a verified non-decreasing transfer map in `O(log M)` time.
    /// Callers must ensure [`Self::is_sorted_x`] is true.
    #[must_use]
    pub fn eval_sorted(&self, x: f32) -> f32 {
        if self.points.is_empty() {
            return if x.is_finite() { x } else { 0.0 };
        }
        if !x.is_finite() {
            return self.points[0].1;
        }
        if self.points.len() == 1 || x < self.points[0].0 {
            return self.points[0].1;
        }
        let last = self.points[self.points.len() - 1];
        if x >= last.0 {
            return last.1;
        }
        let hi = self.points.partition_point(|&(px, _)| px <= x);
        if hi == 0 {
            return self.points[0].1;
        }
        if hi >= self.points.len() {
            return last.1;
        }
        let (x0, y0) = self.points[hi - 1];
        let (x1, y1) = self.points[hi];
        if x == x0 {
            return y0;
        }
        let dx = x1 - x0;
        if dx <= 0.0 {
            return y0;
        }
        let t = ((x - x0) / dx).clamp(0.0, 1.0);
        y0 + (y1 - y0) * t
    }

    /// Evaluates segment `i` (`points[i] -> points[i + 1]`) directly using the exact same
    /// linear interpolation formula as [`Self::eval`].
    #[inline]
    #[must_use]
    pub fn eval_segment(&self, i: usize, x: f32) -> f32 {
        let (x0, y0) = self.points[i];
        let (x1, y1) = self.points[i + 1];
        let dx = x1 - x0;
        let t = ((x - x0) / dx).clamp(0.0, 1.0);
        y0 + (y1 - y0) * t
    }

    /// Evaluates the inverse piecewise-linear `MAP` table (`y -> x`), matching
    /// `fmodstudio.dll!0x1800e9d90` (`A3b-O5-2`: maps dB values into fader space for Volume
    /// `AHDSR`, `LFO`, and `Randomizer` modulators).
    #[must_use]
    pub fn eval_inverse(&self, y: f32) -> f32 {
        if self.points.is_empty() {
            return if y.is_finite() { y } else { 0.0 };
        }
        if !y.is_finite() || y < self.points[0].1 {
            return self.points[0].0;
        }
        let mut prev = 0usize;
        let mut next = 0usize;
        while next < self.points.len() && y >= self.points[next].1 {
            prev = next;
            next += 1;
        }
        if next >= self.points.len() {
            return self.points[prev].0;
        }
        let (x0, y0) = self.points[prev];
        let (x1, y1) = self.points[next];
        let dy = y1 - y0;
        if dy == 0.0 {
            x0
        } else {
            x0 + ((y - y0) / dy) * (x1 - x0)
        }
    }

    #[must_use]
    pub fn eval(&self, x: f32) -> f32 {
        if self.points.is_empty() {
            return if x.is_finite() { x } else { 0.0 };
        }
        if !x.is_finite() {
            return self.points[0].1;
        }
        if self.points.len() == 1 || x < self.points[0].0 {
            return self.points[0].1;
        }
        let last = self.points[self.points.len() - 1];
        if x > last.0 {
            return last.1;
        }
        for i in 0..self.points.len() - 1 {
            let (x0, y0) = self.points[i];
            let (x1, y1) = self.points[i + 1];
            let dx = x1 - x0;
            if dx <= 0.0 {
                if x <= x1 {
                    if let Some(&(x2, _)) = self.points.get(i + 2)
                        && x2 <= x1
                        && x >= x0
                    {
                        continue;
                    }
                    return if x < x0 { y0 } else { y1 };
                }
                continue;
            }
            if x <= x1 {
                if x == x1 {
                    if let Some(&(x2, _)) = self.points.get(i + 2)
                        && x2 <= x1
                    {
                        continue;
                    }
                    return y1;
                }
                if x == x0 {
                    return y0;
                }
                let t = ((x - x0) / dx).clamp(0.0, 1.0);
                return y0 + (y1 - y0) * t;
            }
        }
        last.1
    }
}

/// Automation curve bound to a named parameter and optional transfer `MAP `.
#[derive(Debug, Clone, PartialEq)]
pub struct FmodBoundCurve {
    /// Lowercased parameter name (e.g. `"rpms"`, `"throttle"`, `"fluctuation"`, `"distance"`, `"event cone angle"`).
    pub param_name: String,
    pub curve: FmodCurve,
    pub map: Option<FmodMap>,
}

impl FmodBoundCurve {
    #[must_use]
    pub fn eval(&self, param_val: f32) -> f32 {
        let raw = self.curve.eval(param_val);
        match &self.map {
            Some(m) => m.eval(raw),
            None => raw,
        }
    }

    /// Computes the exact `f32`-reachable maximum of `self.eval(x)` over `x in [lo, hi]` with zero
    /// allocations.
    ///
    /// Partitioning `[lo, hi]` at every curve knot separates continuous monotone segments from
    /// vertical steps so intermediate values across a vertical step are never fabricated, while
    /// ULP-adjacent one-sided limits (`next_up_f32` / `next_down_f32`) and per-segment `FmodMap`
    /// knot bisection capture arbitrarily narrow ramps and transfer-map peaks exactly.
    #[must_use]
    pub fn max_in_range(&self, lo: f32, hi: f32) -> f32 {
        if !lo.is_finite() || !hi.is_finite() {
            return 0.0;
        }
        let (x_min, x_max) = if lo <= hi { (lo, hi) } else { (hi, lo) };
        let is_sorted = self.curve.is_sorted_x();
        let map_sorted = self.map.as_ref().is_some_and(FmodMap::is_sorted_x);
        let eval_curve = |x: f32| {
            if is_sorted {
                self.curve.eval_sorted(x)
            } else {
                self.curve.eval(x)
            }
        };
        let eval_bound = |x: f32| {
            let raw = eval_curve(x);
            match &self.map {
                Some(m) if map_sorted => m.eval_sorted(raw),
                Some(m) => m.eval(raw),
                None => raw,
            }
        };
        let mut best = f32::NEG_INFINITY;
        let mut observe = |x: f32| {
            let v = eval_bound(x);
            if v.is_finite() {
                best = best.max(v);
            }
        };

        observe(x_min);
        if x_min == x_max {
            return if best.is_finite() { best } else { 0.0 };
        }

        let mut sorted_cursor = if is_sorted {
            self.curve.points.partition_point(|p| p.x <= x_min)
        } else {
            0
        };

        let mut cur_bp = x_min;
        loop {
            let next_bp = if is_sorted {
                while sorted_cursor < self.curve.points.len()
                    && self.curve.points[sorted_cursor].x <= cur_bp
                {
                    sorted_cursor += 1;
                }
                if sorted_cursor < self.curve.points.len()
                    && self.curve.points[sorted_cursor].x < x_max
                {
                    self.curve.points[sorted_cursor].x
                } else {
                    x_max
                }
            } else {
                let mut nb = x_max;
                for pt in &self.curve.points {
                    if pt.x.is_finite() && pt.x > cur_bp && pt.x < nb {
                        nb = pt.x;
                    }
                }
                nb
            };
            let x_lo = next_up_f32(cur_bp);
            let x_hi = next_down_f32(next_bp);
            if x_lo <= x_hi {
                observe(x_lo);
                observe(x_hi);
                if let Some(m) = &self.map {
                    let y_lo = eval_curve(x_lo);
                    let y_hi = eval_curve(x_hi);
                    if y_lo.is_finite() && y_hi.is_finite() {
                        let (ymin, ymax) = (y_lo.min(y_hi), y_lo.max(y_hi));
                        if ymin < ymax {
                            // Include `mx == ymin` and `mx == ymax` because a shaped curve can round
                            // to an endpoint raw value on an entire flat plateau before its knot
                            // (Sol R7 #3), hiding a map step right at `ymin` or `ymax`!
                            for &(mx, _) in &m.points {
                                if mx.is_finite() && mx >= ymin && mx <= ymax {
                                    let (al, bl) = self.curve.bisect_lower_x_for_y_with_hint(
                                        x_lo, x_hi, mx, is_sorted,
                                    );
                                    observe(next_down_f32(al).max(x_lo));
                                    observe(al);
                                    observe(bl);
                                    observe(next_up_f32(bl).min(x_hi));
                                    let (au, bu) = self.curve.bisect_upper_x_for_y_with_hint(
                                        x_lo, x_hi, mx, is_sorted,
                                    );
                                    observe(next_down_f32(au).max(x_lo));
                                    observe(au);
                                    observe(bu);
                                    observe(next_up_f32(bu).min(x_hi));
                                }
                            }
                        }
                    }
                }
            }
            observe(next_bp);
            if next_bp >= x_max {
                break;
            }
            cur_bp = next_bp;
        }
        if best.is_finite() { best } else { 0.0 }
    }
}

/// One concrete FSB5 sample reference inside a `WAIT` or `MUIT` playlist.
#[derive(Debug, Clone)]
pub struct FmodSampleRef {
    pub snd_index: usize,
    pub sample_index: usize,
    pub sample_name: String,
    pub weight: f32,
    pub volume_db: f32,
    pub pitch_semitones: f32,
}

/// One parallel audio routing path from an instrument's track (`GBUS`) to the event master bus
/// (`MBUS`), either via the dry fader or via pre-fader / post-fader send effects (`SEFF` -> `RBUS`).
#[derive(Debug, Clone)]
pub struct FmodGainPath {
    pub base_volume_db: f32,
    pub volume_db_curves: Vec<FmodBoundCurve>,
}

/// Send connection from a `GBUS`/`RBUS` pre-fader or post-fader effect slot to a target `RBUS`.
#[derive(Debug, Clone)]
pub struct FmodSendRoute {
    pub target_bus: FmodGuid,
    pub level_db: f32,
    pub volume_db_curves: Vec<FmodBoundCurve>,
}

/// Ordered operation in a bus pre-fader or post-fader chain (preserves exact authored send
/// position relative to DSP stages).
#[derive(Debug, Clone)]
pub enum FmodBusOp {
    Dsp(FmodBusEffect),
    Send(FmodSendRoute),
}

/// Executable audio bus node (`GBUS` track or `RBUS` return) preserving exact ordered pre-fader
/// DSP/sends, fader gain/automation, and ordered post-fader DSP/sends.
#[derive(Debug, Clone)]
pub struct FmodBusNode {
    pub guid: FmodGuid,
    pub pre_ops: Vec<FmodBusOp>,
    pub pre_effects: Vec<FmodBusEffect>,
    pub pre_sends: Vec<FmodSendRoute>,
    pub volume_db: f32,
    pub volume_db_curves: Vec<FmodBoundCurve>,
    pub post_ops: Vec<FmodBusOp>,
    pub post_effects: Vec<FmodBusEffect>,
    pub post_sends: Vec<FmodSendRoute>,
}

/// Flattened, evaluation-ready instrument voice inside an FMOD Studio event.
#[derive(Debug, Clone)]
pub struct FmodLayerInstrument {
    /// One or more candidate FSB5 samples (`len == 1` for `WAIT`, `len >= 1` for `MUIT` playlists).
    pub samples: Vec<FmodSampleRef>,
    /// True if originating from a `MUIT` multi-instrument playlist.
    pub is_playlist: bool,
    /// Parameter-sheet trigger gates `(param_name_lower, start, end)`.
    pub range_gates: Vec<(String, f32, f32)>,
    /// Infinite loop flag (`loop_count == -1`).
    pub looping: bool,
    /// Raw FMOD `INST` loop count (`-1` = infinite, `0` = one-shot, `> 0` = finite repeat count).
    pub loop_count: i32,
    /// Static `INST` + `MBUS` volume offset in dB (applied after parallel `gain_paths` sum).
    pub base_volume_db: f32,
    /// Sum of static `INST` + `GBUS` + `MBUS` pitch offsets in semitones.
    pub base_pitch_semitones: f32,
    /// Lowercased autopitch parameter name (e.g. `Some("rpms")`), if autopitch is enabled.
    pub autopitch_param: Option<String>,
    /// Reference parameter value where pitch ratio equals `1.0` (e.g. `7980.0` RPM).
    pub autopitch_root: f32,
    /// Instrument crossfade/fade-in/fade-out curves (`PROP pid == 4`, linear `0..1`, multiplied).
    pub fade_curves: Vec<FmodBoundCurve>,
    /// Direct instrument + master-bus volume dB curves (`PROP pid == 0`).
    pub volume_db_curves: Vec<FmodBoundCurve>,
    /// Parallel track routing paths (`GBUS` dry fader and/or `SEFF` -> `RBUS` send chains).
    /// Their linear gains sum cleanly (`<= -79.5 dB` per path = muted).
    pub gain_paths: Vec<FmodGainPath>,
    /// Target `GBUS` GUID authored on this instrument (zero GUID means direct route to `MBUS`).
    pub output_bus: FmodGuid,
    /// True when this instrument has an explicit authored `GBUS` routing graph; when true and
    /// `gain_paths` is empty (all dry/send paths muted), playback outputs silence rather than unity.
    pub has_authored_routing: bool,
    /// Pitch automation curves (`PROP pid == 1`, mapped to semitones, summed).
    pub pitch_semitone_curves: Vec<FmodBoundCurve>,
    /// Authored FMOD `INST+33` trigger probability in `[0.0, 100.0]` (`100.0` = always play).
    pub probability_pct: f32,
}

/// FMOD `FMOD_DSP_THREE_EQ_CROSSOVERSLOPE_TYPE` (`PMEF` int param 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ThreeEqSlope {
    #[default]
    Slope12Db = 0,
    Slope24Db = 1,
    Slope48Db = 2,
}

impl ThreeEqSlope {
    #[must_use]
    pub const fn from_raw(raw: i32) -> Self {
        match raw {
            1 => Self::Slope24Db,
            2 => Self::Slope48Db,
            _ => Self::Slope12Db,
        }
    }
}

/// Pre-allocation DoS cap for FMOD `ConvolutionReverb` `DATA` IR blobs (16 MiB; largest shipped
/// RSF IR across all 57 banks is 4.62 MiB).
pub const MAX_FMOD_CONVOLUTION_IR_BYTES: usize = 16 * 1024 * 1024;

/// Decoded `FMOD_DSP_TYPE_CONVOLUTIONREVERB` `DATA` impulse response (`fmod.dll!0x1800f4da0`):
/// leading `i16_le` channel count (`1..=16`) followed by interleaved `PCM16` frames at the bank's
/// native sample rate (`48_000 Hz` across all 57 RSF banks).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FmodConvolutionIr {
    pub channels: u16,
    pub pcm_i16: Vec<i16>,
}

impl FmodConvolutionIr {
    /// Parses a raw FMOD ConvolutionReverb `DATA` blob (`fmod.dll!0x1800f4da0`) with strict
    /// pre-allocation bounds (`len <= 16 MiB`, `channels in 1..=16`). Returns `None` for empty or
    /// malformed blobs.
    #[must_use]
    pub fn parse_data_blob(raw: &[u8]) -> Option<Self> {
        if raw.len() < 4 || raw.len() > MAX_FMOD_CONVOLUTION_IR_BYTES {
            return None;
        }
        let ch_raw = i16::from_le_bytes([raw[0], raw[1]]);
        if !(1..=16).contains(&ch_raw) {
            return None;
        }
        let channels = ch_raw as u16;
        let ch_usize = usize::from(channels);
        let frame_bytes = ch_usize.checked_mul(2)?;
        let pcm_bytes = raw.len() - 2;
        let num_frames = pcm_bytes / frame_bytes;
        if num_frames == 0 {
            return None;
        }
        let sample_count = num_frames.checked_mul(ch_usize)?;
        let mut pcm_i16 = Vec::with_capacity(sample_count);
        let payload = &raw[2..2 + sample_count * 2];
        for &pair in payload.as_chunks::<2>().0 {
            pcm_i16.push(i16::from_le_bytes(pair));
        }
        Some(Self { channels, pcm_i16 })
    }

    /// Number of interleaved PCM frames stored in this impulse response.
    #[inline]
    #[must_use]
    pub fn frame_count(&self) -> usize {
        self.pcm_i16
            .len()
            .checked_div(usize::from(self.channels))
            .unwrap_or(0)
    }
}

/// Decoded FMOD Core bus DSP effect parameters parsed from `LIST[BEFX]/LIST[BEFF]`
/// (`BEFB` + `PMEF` chunks across all `57/57` RSF `AudioFMOD/*.bank` files).
///
/// Provenance: ngpfmod_daemon_x64:0x1400085a0
#[derive(Debug, Clone, PartialEq)]
pub enum FmodDspEffectKind {
    /// `FMOD_DSP_TYPE_LOWPASS` (3): resonant low-pass filter.
    Lowpass { cutoff_hz: f32, resonance: f32 },
    /// `FMOD_DSP_TYPE_HIGHPASS` (5): resonant high-pass filter.
    Highpass { cutoff_hz: f32, resonance: f32 },
    /// `FMOD_DSP_TYPE_ECHO` (6): delay line echo.
    Echo {
        delay_ms: f32,
        feedback_pct: f32,
        dry_db: f32,
        wet_db: f32,
    },
    /// `FMOD_DSP_TYPE_FADER` (7): gain trim in dB.
    Fader { gain_db: f32 },
    /// `FMOD_DSP_TYPE_DISTORTION` (9): soft-clip waveshaper (`level in 0..=1`).
    Distortion { level: f32 },
    /// `FMOD_DSP_TYPE_LIMITER` (11): peak ceiling limiter (`param[3]` `Linked mode` bool, default `false`).
    Limiter {
        release_ms: f32,
        ceiling_db: f32,
        max_gain_db: f32,
        linked: bool,
    },
    /// `FMOD_DSP_TYPE_PARAMEQ` (12): single-band parametric peaking EQ.
    ParamEq {
        center_hz: f32,
        bandwidth_oct: f32,
        gain_db: f32,
    },
    /// `FMOD_DSP_TYPE_COMPRESSOR` (18): dynamic range compressor.
    Compressor {
        threshold_db: f32,
        ratio: f32,
        attack_ms: f32,
        release_ms: f32,
        gain_makeup_db: f32,
        /// `fmod.dll!0x180055c16` param index `6` (`A3b-O5-6`): stereo link flag (default `true`).
        linked: bool,
    },
    /// `FMOD_DSP_TYPE_SFXREVERB` (19): algorithmic stereo room/cockpit reverb.
    SfxReverb {
        decay_ms: f32,
        early_delay_ms: f32,
        late_delay_ms: f32,
        hf_ref_hz: f32,
        hf_decay_pct: f32,
        diffusion_pct: f32,
        density_pct: f32,
        low_shelf_freq_hz: f32,
        low_shelf_gain_db: f32,
        high_cut_hz: f32,
        early_late_mix_pct: f32,
        wet_db: f32,
        dry_db: f32,
    },
    /// `FMOD_DSP_TYPE_LOWPASS_SIMPLE` (20): 1-pole low-pass filter.
    LowpassSimple { cutoff_hz: f32 },
    /// `FMOD_DSP_TYPE_HIGHPASS_SIMPLE` (26): 1-pole high-pass filter.
    HighpassSimple { cutoff_hz: f32 },
    /// `FMOD_DSP_TYPE_THREE_EQ` (28): 3-band crossover EQ (`674` instances across RSF banks).
    ThreeEq {
        low_gain_db: f32,
        mid_gain_db: f32,
        high_gain_db: f32,
        low_crossover_hz: f32,
        high_crossover_hz: f32,
        slope: ThreeEqSlope,
    },
    /// `FMOD_DSP_TYPE_CONVOLUTIONREVERB` (32): shipped IR `DATA` blob + `Wet/Dry/Linked` +
    /// `BEFF/LIST[PRPS]` `pid == 1001` (`Wet Level`) parameter automation (`fmod.dll!0x1800f4da0`).
    ConvolutionReverb {
        ir_bytes_len: usize,
        ir: Option<Arc<FmodConvolutionIr>>,
        wet_db: f32,
        dry_db: f32,
        linked: bool,
        wet_db_curves: Vec<FmodBoundCurve>,
    },
    /// `FMOD_DSP_TYPE_CHANNELMIX` (33): channel gain trims (`param[1..=8]`, dB) and output
    /// grouping / L-R channel routing (`param[0]`, `param[33..=34]`; `84` instances across RSF banks).
    ChannelMix {
        output_grouping: i32,
        gain_db: [f32; 8],
        output_ch: [i32; 2],
    },
    /// `FMOD_DSP_TYPE_PAN` (27): 2D stereo/surround/mono panning (`param[0..=9]`, `A3b-O4-4`) and
    /// 3D spatial panner rolloff & stereo extent spread (`param[11..=17]`, `fmod.dll!0x1801b3ca0`,
    /// `0x1800ea890`, `0x1800eaf61`, `A3-O2-1`).
    Pan {
        mode: i32,
        stereo_position: f32,
        surround_direction: f32,
        surround_extent: f32,
        surround_rotation: f32,
        surround_lfe_level: f32,
        stereo_surround_mode: i32,
        stereo_separation: f32,
        stereo_axis: f32,
        enabled_speakers: i32,
        rolloff: i32,
        min_distance: f32,
        max_distance: f32,
        extent_mode: i32,
        sound_size: f32,
        min_extent: f32,
        pan_blend: f32,
        /// `pid 20` (`FMOD_DSP_PAN_SURROUND_SPEAKER_MODE`, `fmod.dll!0x1800eadcd`: `0=Default`,
        /// `2=Mono`, `3=Stereo`, `4=Quad`, `5=5.0`, `6=5.1`, `7=7.1`, `8=7.1.4`).
        surround_speaker_mode: i32,
    },
    /// Send (`30`) or other unhandled routing DSP type.
    Other { dsp_type: u32 },
}

/// One parsed bus DSP effect (`BEFB` + `PMEF` + `PRPS` parameter automations) from `LIST[BEFX]`.
#[derive(Debug, Clone, PartialEq)]
pub struct FmodBusEffect {
    pub guid: FmodGuid,
    pub dsp_type: u32,
    pub bypassed: bool,
    pub kind: FmodDspEffectKind,
    /// All authored `BEFF/LIST[PRPS]` DSP parameter automation curves `(pid >= 1000, bound_curve)`
    /// across `Lowpass`, `LowpassSimple`, `HighpassSimple`, `ThreeEq`, `ParamEq`, `SfxReverb`, and
    /// `ConvolutionReverb` (`RF-14` / `RA-5`).
    pub param_curves: Vec<(u32, FmodBoundCurve)>,
}

/// Resolved FMOD Studio event graph (e.g. `event:/engine_int`, `event:/engine_ext`, `event:/turbo`).
#[derive(Debug, Clone)]
pub struct FmodEventGraph {
    pub guid: FmodGuid,
    pub path: String,
    /// User property `"fluctuation_length"` (seconds) read by `NgpFmodDaemon.exe` (`0x14000b310`).
    pub fluctuation_length_s: f32,
    pub instruments: Vec<FmodLayerInstrument>,
    /// Active (non-bypassed) DSP bus effects along this event's `MBUS` and `IBUS` mixer chain.
    pub bus_effects: Vec<FmodBusEffect>,
    /// Per-track `GBUS` routing nodes referenced by this event's instruments.
    pub track_buses: Vec<FmodBusNode>,
    /// Reachable `RBUS` return buses referenced by track/return sends (in topological send order).
    pub return_buses: Vec<FmodBusNode>,
    /// Event master (`MBUS`) pre-fader DSP effects.
    pub master_pre_effects: Vec<FmodBusEffect>,
    /// Event master (`MBUS`) post-fader + ancestor `IBUS` DSP effects.
    pub master_post_effects: Vec<FmodBusEffect>,
    /// Event-owned parameter slew speeds `(param_name_lower, seek_speed_up, seek_speed_down)`
    /// resolved from this event's `PMLO` -> `PRMB` descriptors (`fmodstudio.dll!0x18003bd74`, `A3-O2-3`).
    pub param_seek_speeds: Vec<(String, f32, f32)>,
}

/// One parsed FMOD Studio modulator (`LIST[MODS]` -> `LIST[MODU]` -> `MODB`, `fmodstudio.dll!0x1800b2340`).
#[derive(Debug, Clone, PartialEq)]
pub enum FmodModulatorKind {
    /// `mtype == 0`: AHDSR envelope modulator (`fmodstudio.dll!0x1800a93c0`, `sz = 90`).
    Ahdsr {
        initial_value: f32,
        peak_value: f32,
        sustain_value: f32,
        final_value: f32,
        attack_time_ms: f32,
        hold_time_ms: f32,
        decay_time_ms: f32,
        release_time_ms: f32,
        attack_shape: f32,
        decay_shape: f32,
        release_shape: f32,
    },
    /// `mtype == 1`: Randomizer modulator (`fmodstudio.dll!0x1800b2799`, `sz = 50`).
    Randomizer { amount: f32 },
    /// `mtype == 3`: LFO modulator (`fmodstudio.dll!0x1800b295d`, `sz = 70`).
    Lfo {
        shape: u32,
        rate_hz: f32,
        depth: f32,
        phase_deg: f32,
        direction: f32,
    },
    /// Any other modulator type.
    Other { mtype: u32 },
}

/// Parsed `MODU` (`MODB` + optional `LIST[PRPS]` parameter curves such as `pid = 23` AHDSR / `pid = 27` LFO rate).
#[derive(Debug, Clone, PartialEq)]
pub struct FmodModulator {
    pub guid: FmodGuid,
    pub owner_guid: FmodGuid,
    pub property_id: u32,
    /// `MODB[42..46]` unit tag (`fmodstudio.dll!0x1800b25cf`: `1` = Volume dB tapered via `MAP`).
    pub unit: u32,
    pub kind: FmodModulatorKind,
    /// Automation curves targeting this modulator's own parameters (`MODU/LIST[PRPS]`, e.g. `pid = 23, 27`).
    pub param_curves: Vec<(u32, FmodBoundCurve)>,
}

/// Binding of a resolved [`FmodModulator`] onto an event's instrument layer or event-level bus/send.
#[derive(Debug, Clone, PartialEq)]
pub struct FmodEventModulatorBinding {
    /// `Some(inst_idx)` when attached to `event.instruments[inst_idx]`; `None` for event-level (`MBUS`/`EVNT`).
    pub instrument_index: Option<usize>,
    /// `Some(sample_idx)` when attached to a specific child `WAIT` entry `event.instruments[inst_idx].samples[sample_idx]`
    /// inside a `MUIT` playlist (`A1-R1-2`); `None` for instrument-wide or event-level modulators.
    pub sample_index: Option<usize>,
    /// Property ID targeted (`0` = volume dB, `1` = pitch semitones, `11` = start offset %, etc.).
    pub property_id: u32,
    /// Optional `PROP` `MAP` taper curve (`A3b-O5-2`: Volume fader taper for `unit == 1`).
    pub map: Option<FmodMap>,
    pub modulator: FmodModulator,
}

/// Non-standard `PROP` automation curve (`pid` outside `{0, 1, 4, >=1000}`, e.g. `WAIT` `pid = 8`/`11`, `EVNT` `pid = 10`).
#[derive(Debug, Clone, PartialEq)]
pub struct FmodExtraPropCurve {
    /// `Some(inst_idx)` when attached to `event.instruments[inst_idx]`; `None` for event-level (`EVNT`).
    pub instrument_index: Option<usize>,
    pub property_id: u32,
    pub curve: FmodBoundCurve,
}

/// FMOD Studio `PLST` multi-instrument playlist play mode (`fmodstudio.dll!0x1800ab762`, `A3b-O1-8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FmodPlaylistPlayMode {
    Sequential = 0,
    Random = 1,
    #[default]
    Shuffle = 2,
}

impl FmodPlaylistPlayMode {
    #[must_use]
    pub const fn from_raw(raw: u32) -> Self {
        match raw {
            0 => Self::Sequential,
            1 => Self::Random,
            _ => Self::Shuffle,
        }
    }
}

/// Child `WAIT`/`MUIT` sample-entry property curve propagated during playlist flattening (`A3b-O1-8`).
#[derive(Debug, Clone, PartialEq)]
pub struct FmodSamplePropCurve {
    pub instrument_index: usize,
    pub sample_index: usize,
    /// `0` = volume dB, `1` = pitch semitones, `4` = linear fade.
    pub property_id: u32,
    pub curve: FmodBoundCurve,
}

/// Complete parsed FMOD Studio bank (FSB5 sound headers + `RIFF/FEV` Studio project graph + strings).
#[derive(Debug, Clone)]
pub struct FmodStudioProject {
    pub bank: FmodBank,
    pub strings: HashMap<FmodGuid, String>,
    pub parameters: Vec<FmodParameterDef>,
    /// Events keyed by exact FMOD path (e.g. `"event:/engine_int"`).
    pub events: HashMap<String, FmodEventGraph>,
    /// All parsed bus DSP effects from `LIST[BEFX]` keyed by GUID.
    pub bus_effects: HashMap<FmodGuid, FmodBusEffect>,
    /// All parsed `LIST[MODS]` -> `MODU` (`MODB` + `PRPS`) modulators keyed by GUID (`A1-O1-3`).
    pub modulators: HashMap<FmodGuid, FmodModulator>,
    /// Resolved modulator bindings keyed by event path (`A1-O1-3`).
    pub event_modulators: HashMap<String, Vec<FmodEventModulatorBinding>>,
    /// Resolved extra `PROP` curves (`pid = 8, 10, 11`, etc.) keyed by event path (`A1-O1-4`).
    pub event_extra_prop_curves: HashMap<String, Vec<FmodExtraPropCurve>>,
    /// Per-instrument `PLST` play modes keyed by event path (`A3b-O1-8`).
    pub event_playlist_modes: HashMap<String, Vec<FmodPlaylistPlayMode>>,
    /// Per-instrument `INST+28` bit 0 `cut` flags keyed by event path (`A3b-O7-1`).
    pub event_instrument_cuts: HashMap<String, Vec<bool>>,
    /// Per-playlist-entry child `WAIT`/`MUIT` curves (`pid = 0/1/4`) keyed by event path (`A3b-O1-8`).
    pub event_sample_curves: HashMap<String, Vec<FmodSamplePropCurve>>,
}

impl FmodStudioProject {
    /// Parses a `.bank` and optional sibling `.strings.bank` into a complete playable Studio graph.
    pub fn parse(bank_bytes: &[u8], strings_bytes: Option<&[u8]>) -> Result<Self> {
        let bank_bytes = riff_fev_slice(bank_bytes)?;
        let bank = FmodBank::parse(bank_bytes)?;
        let strings = match strings_bytes {
            Some(sb) => parse_strings_bank_stdt(sb)?,
            None => HashMap::new(),
        };

        let proj_slice = find_list_body(bank_bytes, 12, bank_bytes.len(), b"PROJ")
            .ok_or_else(|| FormatError::InvalidData {
                context: "FEV",
                detail: "missing LIST[PROJ] chunk in .bank".to_string(),
            })?;

        let mut list_ranges: HashMap<[u8; 4], (usize, usize)> = HashMap::new();
        for ch in iter_riff_chunks(bank_bytes, proj_slice.0, proj_slice.1) {
            if ch.id == *b"LIST"
                && let Some(sub) = ch.list_type
            {
                list_ranges.insert(sub, (ch.body_start, ch.body_end));
            }
        }

        // 1. Parse PRMS (`PARM` -> `PRMB`)
        let mut param_map: HashMap<FmodGuid, FmodParameterDef> = HashMap::new();
        let mut parameters = Vec::new();
        if let Some((s, e)) = list_ranges.get(b"PRMS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"PARM") {
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"PRMB"
                            && let Some(pdef) = parse_prmb(
                                &bank_bytes[sub.body_start..sub.body_end],
                                bank.format_version,
                            )
                        {
                            param_map.insert(pdef.guid, pdef.clone());
                            parameters.push(pdef);
                        }
                    }
                }
            }
        }

        // 2. Parse MPGS (`MAP `)
        let mut maps: HashMap<FmodGuid, FmodMap> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"MPGS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"MAP "
                    && let Some((guid, map)) = parse_map_chunk(&bank_bytes[ch.body_start..ch.body_end])
                {
                    maps.insert(guid, map);
                }
            }
        }

        // 3. Parse CRVS (`CURV`)
        let mut curves: HashMap<FmodGuid, FmodCurve> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"CRVS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"CURV"
                    && let Some((guid, curv)) = parse_curv_chunk(&bank_bytes[ch.body_start..ch.body_end])
                {
                    curves.insert(guid, curv);
                }
            }
        }

        // 4. Parse CTRS (`CTRL`)
        let mut ctrls: HashMap<FmodGuid, (FmodGuid, u32)> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"CTRS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"CTRL" {
                    let b = &bank_bytes[ch.body_start..ch.body_end];
                    if b.len() >= 52
                        && let (Some(g), Some(curv_g)) =
                            (FmodGuid::from_slice(&b[0..16]), FmodGuid::from_slice(&b[32..48]))
                    {
                        let pid = u32::from_le_bytes(b[48..52].try_into().unwrap());
                        ctrls.insert(g, (curv_g, pid));
                    }
                }
            }
        }

        // 5. Parse PMLS (`PMLO` -> `PMLB` + `CTRO`) and build `ctrl_guid -> param_name_lower`
        let mut pmlos: HashMap<FmodGuid, RawPmlo> = HashMap::new();
        let mut ctrl_to_param: HashMap<FmodGuid, String> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"PMLS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"PMLO") {
                    let mut pmlb_bytes: Option<&[u8]> = None;
                    let mut ctro_bytes: Option<&[u8]> = None;
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"PMLB" {
                            pmlb_bytes = Some(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"CTRO" {
                            ctro_bytes = Some(&bank_bytes[sub.body_start..sub.body_end]);
                        }
                    }
                    if let Some(pmlb) = pmlb_bytes
                        && pmlb.len() >= 34
                        && let (Some(pg), Some(param_g)) =
                            (FmodGuid::from_slice(&pmlb[0..16]), FmodGuid::from_slice(&pmlb[16..32]))
                    {
                        let param_name = param_map
                            .get(&param_g)
                            .map(|p| p.name.to_ascii_lowercase())
                            .or_else(|| {
                                strings
                                    .get(&param_g)
                                    .and_then(|s| s.rsplit('/').next())
                                    .map(str::to_ascii_lowercase)
                            })
                            .unwrap_or_default();

                        let mut triggers = Vec::new();
                        if let Some((items, _)) = read_packed_fixed_array(pmlb, 32) {
                            for item in items {
                                if item.len() >= 24
                                    && let Some(ig) = FmodGuid::from_slice(&item[0..16])
                                {
                                    let x0 = f32::from_le_bytes(item[16..20].try_into().unwrap());
                                    let x1 = f32::from_le_bytes(item[20..24].try_into().unwrap());
                                    triggers.push((ig, x0, x1));
                                }
                            }
                        }

                        if let Some(ctro) = ctro_bytes
                            && let Some((citems, _)) = read_packed_fixed_array(ctro, 0)
                        {
                            for ci in citems {
                                if let Some(cg) = FmodGuid::from_slice(ci) {
                                    ctrl_to_param.insert(cg, param_name.clone());
                                }
                            }
                        }

                        let (seek_speed, seek_speed_descending) = param_map
                            .get(&param_g)
                            .map_or((0.0, 0.0), |p| (p.seek_speed, p.seek_speed_descending));
                        pmlos.insert(
                            pg,
                            RawPmlo {
                                param_name,
                                seek_speed,
                                seek_speed_descending,
                                triggers,
                            },
                        );
                    }
                }
            }
        }

        // 6. Parse WAVS (`WAV ` -> `(snd_index, sample_index)`)
        let mut wavs: HashMap<FmodGuid, (usize, usize)> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"WAVS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"WAV " {
                    let b = &bank_bytes[ch.body_start..ch.body_end];
                    if b.len() >= 26
                        && let Some(g) = FmodGuid::from_slice(&b[0..16])
                    {
                        let snd_idx = usize::from(u16::from_le_bytes(b[18..20].try_into().unwrap()));
                        let smp_idx = u32::from_le_bytes(b[22..26].try_into().unwrap()) as usize;
                        wavs.insert(g, (snd_idx, smp_idx));
                    }
                }
            }
        }

        // 7. Parse SEFX (`SEFF` -> `SEFB` + `PRPS`) send effects (used by 24/57 RSF banks!)
        let mut seffs: HashMap<FmodGuid, RawSeff> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"SEFX") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"SEFF") {
                    let mut guid = None;
                    let mut target_rbus = FmodGuid::default();
                    let mut level_db = 0.0f32;
                    let mut props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"SEFB" {
                            let b = &bank_bytes[sub.body_start..sub.body_end];
                            if b.len() >= 36 {
                                guid = FmodGuid::from_slice(&b[0..16]);
                                target_rbus = FmodGuid::from_slice(&b[16..32]).unwrap_or_default();
                                let v = f32::from_le_bytes(b[32..36].try_into().unwrap());
                                level_db = if v.is_finite() { v } else { 0.0 };
                            }
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let Some(g) = guid {
                        seffs.insert(
                            g,
                            RawSeff {
                                target_rbus,
                                level_db,
                                props,
                            },
                        );
                    }
                }
            }
        }

        // 7b. Parse BEFX (`BEFF` -> `BEFB` + `PMEF` + optional `PRPS`) bus DSP effects across all 57 RSF banks.
        let mut bus_effects: HashMap<FmodGuid, FmodBusEffect> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"BEFX") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"BEFF") {
                    let mut befb: Option<&[u8]> = None;
                    let mut pmef: Option<&[u8]> = None;
                    let mut props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"BEFB" {
                            befb = Some(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"PMEF" {
                            pmef = Some(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let (Some(hb), Some(pb)) = (befb, pmef)
                        && let Some(eff) = parse_beff_effect(hb, pb, &props)
                    {
                        bus_effects.insert(eff.guid, eff);
                    }
                }
            }
        }

        // 8. Parse GBSS, RBSS, MBSS & IBSS (`GBUS` / `RBUS` / `MBUS` / `IBUS`)
        let mut buses: HashMap<FmodGuid, RawBus> = HashMap::new();
        for (list_tag, item_tag, hdr_tag) in [
            (*b"GBSS", *b"GBUS", *b"GBSB"),
            (*b"RBSS", *b"RBUS", *b"RBSB"),
            (*b"MBSS", *b"MBUS", *b"MBSB"),
            (*b"IBSS", *b"IBUS", *b"IBSB"),
        ] {
            if let Some((s, e)) = list_ranges.get(&list_tag) {
                for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                    if ch.id == *b"LIST" && ch.list_type == Some(item_tag) {
                        let mut guid = None;
                        let mut parent_guid = FmodGuid::default();
                        let mut vol_db = 0.0f32;
                        let mut pitch_st = 0.0f32;
                        let mut pre_effects = Vec::new();
                        let mut post_effects = Vec::new();
                        let mut props = ParsedProps::default();
                        for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                            if sub.id == hdr_tag {
                                let hb = &bank_bytes[sub.body_start..sub.body_end];
                                guid = FmodGuid::from_slice(hb);
                                if hb.len() >= 34 {
                                    parent_guid =
                                        FmodGuid::from_slice(&hb[18..34]).unwrap_or_default();
                                }
                            } else if sub.id == *b"BUS " {
                                if let Some(parsed) =
                                    parse_bus_chunk(&bank_bytes[sub.body_start..sub.body_end])
                                {
                                    vol_db = parsed.volume_db;
                                    pitch_st = parsed.pitch_semitones;
                                    pre_effects = parsed.pre_effects;
                                    post_effects = parsed.post_effects;
                                }
                            } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                                props = parse_prps_list(
                                    bank_bytes,
                                    sub.body_start,
                                    sub.body_end,
                                    &maps,
                                    &curves,
                                    &ctrls,
                                    &ctrl_to_param,
                                );
                            }
                        }
                        if let Some(g) = guid {
                            buses.insert(
                                g,
                                RawBus {
                                    parent_guid,
                                    volume_db: vol_db,
                                    pitch_semitones: pitch_st,
                                    pre_effects,
                                    post_effects,
                                    props,
                                },
                            );
                        }
                    }
                }
            }
        }

        // 8. Parse WAIS (`WAIT` -> `WAIB` + `INST` + `PRPS`)
        let mut waits: HashMap<FmodGuid, RawWait> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"WAIS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"WAIT") {
                    let mut wait_g = None;
                    let mut wav_g = FmodGuid::default();
                    let mut inst = RawInst::default();
                    let mut props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"WAIB" {
                            let b = &bank_bytes[sub.body_start..sub.body_end];
                            if b.len() >= 32 {
                                wait_g = FmodGuid::from_slice(&b[0..16]);
                                wav_g = FmodGuid::from_slice(&b[16..32]).unwrap_or_default();
                            }
                        } else if sub.id == *b"INST" {
                            if let Some(parsed) = parse_inst_chunk(
                                &bank_bytes[sub.body_start..sub.body_end],
                                &param_map,
                                &strings,
                            ) {
                                inst = parsed;
                            }
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let Some(g) = wait_g {
                        waits.insert(g, RawWait { wav_g, inst, props });
                    }
                }
            }
        }

        // 9. Parse MUIS (`MUIT` -> `MUIB` + `PLST` + `INST` + `PRPS`)
        let mut muits: HashMap<FmodGuid, RawMuit> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"MUIS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"MUIT") {
                    let mut muit_g = None;
                    let mut entries = Vec::new();
                    let mut play_mode = FmodPlaylistPlayMode::Shuffle;
                    let mut inst = RawInst::default();
                    let mut props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"MUIB" {
                            muit_g = FmodGuid::from_slice(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"PLST" {
                            let b = &bank_bytes[sub.body_start..sub.body_end];
                            if b.len() >= 10 {
                                play_mode = FmodPlaylistPlayMode::from_raw(u32::from_le_bytes(
                                    b[0..4].try_into().unwrap(),
                                ));
                                if let Some((items, _)) = read_packed_fixed_array(b, 8) {
                                    for it in items {
                                        if it.len() >= 20
                                            && let Some(cg) = FmodGuid::from_slice(&it[0..16])
                                        {
                                            let weight =
                                                f32::from_le_bytes(it[16..20].try_into().unwrap());
                                            entries.push((cg, weight));
                                        }
                                    }
                                }
                            }
                        } else if sub.id == *b"INST" {
                            if let Some(parsed) = parse_inst_chunk(
                                &bank_bytes[sub.body_start..sub.body_end],
                                &param_map,
                                &strings,
                            ) {
                                inst = parsed;
                            }
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let Some(g) = muit_g {
                        muits.insert(
                            g,
                            RawMuit {
                                entries,
                                play_mode,
                                inst,
                                props,
                            },
                        );
                    }
                }
            }
        }

        // 9b. Parse MODS (`MODU` -> `MODB` + optional `PRPS`, `fmodstudio.dll!0x1800b2340`, `A1-O1-3`).
        let mut modulators: HashMap<FmodGuid, FmodModulator> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"MODS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"MODU") {
                    let mut mod_opt: Option<FmodModulator> = None;
                    let mut mod_props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"MODB" {
                            mod_opt = parse_modb_chunk(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            mod_props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let Some(mut m) = mod_opt {
                        m.param_curves = mod_props.extra_curves;
                        modulators.insert(m.guid, m);
                    }
                }
            }
        }

        // 10. Parse EVTS (`EVNT` -> `EVTB` + optional `PRPS`) and resolve every event into flat `FmodLayerInstrument`s!
        let mut events = HashMap::new();
        let mut event_modulators: HashMap<String, Vec<FmodEventModulatorBinding>> = HashMap::new();
        let mut event_extra_prop_curves: HashMap<String, Vec<FmodExtraPropCurve>> = HashMap::new();
        let mut event_playlist_modes: HashMap<String, Vec<FmodPlaylistPlayMode>> = HashMap::new();
        let mut event_instrument_cuts: HashMap<String, Vec<bool>> = HashMap::new();
        let mut event_sample_curves: HashMap<String, Vec<FmodSamplePropCurve>> = HashMap::new();
        if let Some((s, e)) = list_ranges.get(b"EVTS") {
            for ch in iter_riff_chunks(bank_bytes, *s, *e) {
                if ch.id == *b"LIST" && ch.list_type == Some(*b"EVNT") {
                    let mut evtb_opt: Option<&[u8]> = None;
                    let mut ev_props = ParsedProps::default();
                    for sub in iter_riff_chunks(bank_bytes, ch.body_start, ch.body_end) {
                        if sub.id == *b"EVTB" {
                            evtb_opt = Some(&bank_bytes[sub.body_start..sub.body_end]);
                        } else if sub.id == *b"LIST" && sub.list_type == Some(*b"PRPS") {
                            ev_props = parse_prps_list(
                                bank_bytes,
                                sub.body_start,
                                sub.body_end,
                                &maps,
                                &curves,
                                &ctrls,
                                &ctrl_to_param,
                            );
                        }
                    }
                    if let Some(evtb) = evtb_opt
                        && let Some((ev, ev_mods, ev_extra, ev_modes, ev_cuts, ev_scurves)) =
                            resolve_event(
                                evtb,
                                &ev_props,
                                &bank,
                                &strings,
                                &pmlos,
                                &wavs,
                                &buses,
                                &seffs,
                                &bus_effects,
                                &waits,
                                &muits,
                                &modulators,
                            )
                    {
                        if !ev_mods.is_empty() {
                            event_modulators.insert(ev.path.clone(), ev_mods);
                        }
                        if !ev_extra.is_empty() {
                            event_extra_prop_curves.insert(ev.path.clone(), ev_extra);
                        }
                        if !ev_modes.is_empty() {
                            event_playlist_modes.insert(ev.path.clone(), ev_modes);
                        }
                        if !ev_cuts.is_empty() {
                            event_instrument_cuts.insert(ev.path.clone(), ev_cuts);
                        }
                        if !ev_scurves.is_empty() {
                            event_sample_curves.insert(ev.path.clone(), ev_scurves);
                        }
                        events.insert(ev.path.clone(), ev);
                    }
                }
            }
        }

        Ok(Self {
            bank,
            strings,
            parameters,
            events,
            bus_effects,
            modulators,
            event_modulators,
            event_extra_prop_curves,
            event_playlist_modes,
            event_instrument_cuts,
            event_sample_curves,
        })
    }

    /// Returns an event graph by path (case-insensitive fallback).
    #[must_use]
    pub fn event(&self, path: &str) -> Option<&FmodEventGraph> {
        self.events.get(path).or_else(|| {
            self.events
                .iter()
                .find(|(k, _)| k.eq_ignore_ascii_case(path))
                .map(|(_, v)| v)
        })
    }
}

fn riff_fev_slice(bytes: &[u8]) -> Result<&[u8]> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"FEV " {
        return Err(FormatError::InvalidMagic {
            expected: "RIFF/FEV ",
            actual: format!("{:02x?}", &bytes[..bytes.len().min(12)]),
        });
    }
    let riff_size = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
    let riff_end = 8usize
        .checked_add(riff_size)
        .ok_or_else(|| FormatError::InvalidData {
            context: "RIFF",
            detail: format!("overflowing RIFF size {riff_size}"),
        })?;
    if riff_end < 12 || riff_end > bytes.len() {
        return Err(FormatError::InvalidData {
            context: "RIFF",
            detail: format!("RIFF extent {riff_end} out of bounds (file len {})", bytes.len()),
        });
    }
    Ok(&bytes[..riff_end])
}

/// Decodes FMOD Studio's `.strings.bank` `STDT` radix-tree string table (`57/57` RSF banks verified).
pub fn parse_strings_bank_stdt(strings_bank_bytes: &[u8]) -> Result<HashMap<FmodGuid, String>> {
    let strings_bank_bytes = riff_fev_slice(strings_bank_bytes)?;
    let Some((ps, pe)) = find_list_body(strings_bank_bytes, 12, strings_bank_bytes.len(), b"PROJ")
    else {
        return Ok(HashMap::new());
    };
    let mut stdt = None;
    for ch in iter_riff_chunks(strings_bank_bytes, ps, pe) {
        if ch.id == *b"STDT" {
            stdt = Some(&strings_bank_bytes[ch.body_start..ch.body_end]);
            break;
        }
    }
    let Some(st) = stdt else {
        return Ok(HashMap::new());
    };
    if st.len() < 12 {
        return Ok(HashMap::new());
    }
    let ver = u32::from_le_bytes(st[0..4].try_into().unwrap());
    if ver != 1 {
        return Err(FormatError::UnsupportedVersion {
            format: "FMOD STDT",
            version: ver,
        });
    }

    let Some((node_slices, pos)) = read_packed_fixed_array(st, 4) else {
        return Ok(HashMap::new());
    };
    let mut nodes = Vec::with_capacity(node_slices.len());
    for b in node_slices {
        if b.len() < 8 {
            return Ok(HashMap::new());
        }
        let str_off = u32::from(b[0]) | (u32::from(b[1]) << 8) | (u32::from(b[2]) << 16);
        let child_or_guid = u32::from(b[4]) | (u32::from(b[5]) << 8) | (u32::from(b[6]) << 16);
        let num_children = b[7];
        nodes.push((str_off, child_or_guid, num_children));
    }

    let Some((guid_slices, pos)) = read_packed_fixed_array(st, pos) else {
        return Ok(HashMap::new());
    };
    let mut guids = Vec::with_capacity(guid_slices.len());
    for gs in guid_slices {
        guids.push(FmodGuid::from_slice(gs).unwrap_or_default());
    }

    if pos + 2 > st.len() {
        return Ok(HashMap::new());
    }
    let str_base = pos + 2;
    let str_pool = &st[str_base..];

    let mut out = HashMap::with_capacity(guids.len().min(65_536));
    if !nodes.is_empty() {
        let mut visited = vec![false; nodes.len()];
        let mut prefix = String::new();
        let mut total_bytes = 0usize;
        walk_stdt_radix(
            &nodes,
            &guids,
            str_pool,
            0,
            0,
            &mut prefix,
            &mut visited,
            &mut total_bytes,
            &mut out,
        );
    }
    Ok(out)
}

const MAX_STDT_DEPTH: usize = 128;
const MAX_STDT_STRING_BYTES: usize = 16 * 1024 * 1024;

#[allow(clippy::too_many_arguments)]
fn walk_stdt_radix(
    nodes: &[(u32, u32, u8)],
    guids: &[FmodGuid],
    str_pool: &[u8],
    idx: usize,
    depth: usize,
    prefix: &mut String,
    visited: &mut [bool],
    total_bytes: &mut usize,
    out: &mut HashMap<FmodGuid, String>,
) {
    if depth >= MAX_STDT_DEPTH || *total_bytes >= MAX_STDT_STRING_BYTES {
        return;
    }
    let Some(&(str_off, child_or_guid, num_children)) = nodes.get(idx) else {
        return;
    };
    // Each STDT radix-tree node is visited at most once (prevents both cycles and exponential DAG blowup).
    if visited[idx] {
        return;
    }
    visited[idx] = true;

    let saved_len = prefix.len();
    if str_off != 0x00FF_FFFF {
        let start = str_off as usize;
        if start < str_pool.len() {
            let tail = &str_pool[start..];
            let end = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
            prefix.push_str(&String::from_utf8_lossy(&tail[..end]));
        }
    }
    if num_children == 0 {
        if let Some(&g) = guids.get(child_or_guid as usize) {
            *total_bytes = total_bytes.saturating_add(prefix.len());
            if *total_bytes <= MAX_STDT_STRING_BYTES {
                out.insert(g, prefix.clone());
            }
        }
    } else if prefix.len() <= 4096 {
        let base = child_or_guid as usize;
        for c in 0..usize::from(num_children) {
            let Some(next_idx) = base.checked_add(c) else {
                break;
            };
            walk_stdt_radix(
                nodes,
                guids,
                str_pool,
                next_idx,
                depth + 1,
                prefix,
                visited,
                total_bytes,
                out,
            );
            if *total_bytes >= MAX_STDT_STRING_BYTES {
                break;
            }
        }
    }
    prefix.truncate(saved_len);
}

/// Matched RSF `AudioFMOD/*.bank` + `*.strings.bank` pair for a car.
#[derive(Debug, Clone)]
pub struct ResolvedFmodBank {
    pub bank_name: String,
    pub bank_path: PathBuf,
    pub strings_path: Option<PathBuf>,
    pub master_volume: f32,
}

/// Parses an optional RBR car slot index from strings like `"slot-6"` or `"Car06"`.
fn parse_slot_hint(text: &str) -> Option<usize> {
    let trimmed = text.trim();
    let lower = trimmed.to_ascii_lowercase();
    if let Some(rest) = lower
        .strip_prefix("slot-")
        .or_else(|| lower.strip_prefix("slot_"))
        .or_else(|| lower.strip_prefix("car"))
        && !rest.is_empty()
        && rest.chars().all(|c| c.is_ascii_digit())
    {
        return rest.parse::<usize>().ok();
    }
    None
}

/// Resolves the authentic RSF `AudioFMOD/*.bank` for `car_name` (and optional car directory name).
///
/// Resolution priority:
/// 1. Explicit `AudioFMOD/AudioFMOD.ini` override (`enableFMOD=true`, `[CarXX]` `bankName` & `masterVolume`)
/// 2. Exact / best match against `AudioFMOD/readme.*.txt`'s `NGP car` / `NGP cars` declarations
/// 3. Normalized token matching against `AudioFMOD/*.bank` filenames (preferring standard over `_broken_exhaust`)
#[must_use]
pub fn resolve_fmod_bank_for_car(
    game_root: &Path,
    car_name: &str,
    car_folder: Option<&str>,
) -> Option<ResolvedFmodBank> {
    let inferred_slot = parse_slot_hint(car_name).or_else(|| car_folder.and_then(parse_slot_hint));
    resolve_fmod_bank_for_car_slot(game_root, inferred_slot, car_name, car_folder)
}

/// Resolves the RSF `AudioFMOD/*.bank` honoring explicit `[CarXX]` overrides and `masterVolume`
/// from `AudioFMOD/AudioFMOD.ini` (`ngpfmod_daemon_x64:0x1400085a0`, `0x14000b430`).
///
/// Provenance: ngpfmod_daemon_x64:0x1400085a0, ngpfmod_daemon_x64:0x14000b430
#[must_use]
/// Parses an `AudioFMOD.ini` boolean following `NGP.dll!0x1006dd10`:
/// returns `true` ONLY on case-insensitive `"true"` or `atoi(val) == 1` (after `GetPrivateProfileStringA`
/// quote stripping); `"false"`, `"0"`, `"no"`, `"off"`, `"2"`, `""`, etc. all return `false`.
fn parse_audiofmod_ini_bool(raw: &str) -> bool {
    let s = raw.trim();
    if s.eq_ignore_ascii_case("true") {
        return true;
    }
    if s.eq_ignore_ascii_case("false") || s.is_empty() {
        return false;
    }
    let bytes = s.as_bytes();
    let mut idx = 0usize;
    let neg = if bytes.first() == Some(&b'-') {
        idx = 1;
        true
    } else if bytes.first() == Some(&b'+') {
        idx = 1;
        false
    } else {
        false
    };
    let start = idx;
    while idx < bytes.len() && bytes[idx].is_ascii_digit() {
        idx += 1;
    }
    if idx == start {
        return false;
    }
    let parsed = s[start..idx].parse::<i64>().unwrap_or(0);
    let val = if neg { -parsed } else { parsed };
    val == 1
}

/// Resolves the best `.bank` file inside `<game_root>/AudioFMOD` for a given car slot/name.
///
/// Provenance: ngp_dll:0x1006dd10, ngp_dll:0x1006d490, ngpfmod_daemon_x64:0x1400052e0, ngpfmod_daemon_x64:0x140002bc0, ngpfmod_daemon_x64:0x140003090, ngpfmod_daemon_x64:0x14000b430
pub fn resolve_fmod_bank_for_car_slot(
    game_root: &Path,
    car_slot: Option<usize>,
    car_name: &str,
    car_folder: Option<&str>,
) -> Option<ResolvedFmodBank> {
    let fmod_dir = crate::vfs::resolve_path_ci(game_root, "AudioFMOD")?;
    if !fmod_dir.is_dir() {
        return None;
    }

    let effective_slot = car_slot
        .or_else(|| parse_slot_hint(car_name))
        .or_else(|| car_folder.and_then(parse_slot_hint));

    // Parse `AudioFMOD/AudioFMOD.ini` for `enableFMOD` (`NGP.dll!0x1006dd10`) and optional
    // `[CarXX]` `bankName`/`masterVolume` (`NgpFmodDaemon.exe!0x140002bc0`, `GetPrivateProfileStringA`
    // strips matching enclosing quotes). Absent `AudioFMOD.ini` stays enabled for offline usability.
    let mut override_bank_name: Option<String> = None;
    let mut master_volume = 1.0f32;
    if let Some(ini_path) = crate::vfs::resolve_path_ci(&fmod_dir, "AudioFMOD.ini")
        && ini_path.is_file()
        && let Ok(bytes) = fs::read(&ini_path)
    {
        let doc = IniDoc::parse_bytes(&bytes);
        if let Some(val) = doc.get_unquoted("Settings", "enableFMOD")
            && !parse_audiofmod_ini_bool(val)
        {
            return None;
        }
        if let Some(slot) = effective_slot {
            let section = format!("Car{slot:02}");
            if let Some(vol_str) = doc.get_unquoted(&section, "masterVolume")
                && let Ok(v) = vol_str.trim().parse::<f32>()
                && v.is_finite()
            {
                // `NgpFmodDaemon.exe` (`0x14000b430`): clamps `< 0.0` to `0.0`, preserving explicit `0.0` mute.
                master_volume = v.max(0.0);
            }
            if let Some(bn) = doc.get_unquoted(&section, "bankName") {
                let clean = bn.trim();
                if !clean.is_empty() {
                    override_bank_name = Some(clean.to_string());
                }
            }
        }
    }

    // Collect all `.bank` files (excluding `.strings.bank` and `master`).
    let mut bank_files: Vec<(String, PathBuf)> = Vec::new();
    for entry in fs::read_dir(&fmod_dir).ok()?.flatten() {
        let p = entry.path();
        let fname = entry.file_name().to_string_lossy().to_string();
        let low = fname.to_ascii_lowercase();
        if !low.ends_with(".bank") || low.ends_with(".strings.bank") || low.starts_with("master") {
            continue;
        }
        let stem = fname[..fname.len() - 5].to_string();
        bank_files.push((stem, p));
    }
    bank_files.sort_by(|a, b| a.0.cmp(&b.0));

    // Priority 1: explicit `[CarXX] bankName=...` override ahead of name heuristics.
    if let Some(raw_override) = override_bank_name {
        let stripped = raw_override
            .strip_suffix(".bank")
            .or_else(|| raw_override.strip_suffix(".BANK"))
            .unwrap_or(&raw_override);
        if let Some((stem, bank_path)) = bank_files
            .iter()
            .find(|(stem, _)| stem.eq_ignore_ascii_case(stripped))
        {
            let bank_name = format!("{stem}.bank");
            let strings_path =
                crate::vfs::resolve_path_ci(&fmod_dir, &format!("{stem}.strings.bank"))
                    .filter(|p| p.is_file());
            return Some(ResolvedFmodBank {
                bank_name,
                bank_path: bank_path.clone(),
                strings_path,
                master_volume,
            });
        }
        // Also support direct relative path under `AudioFMOD/`.
        let rel_override = if raw_override.to_ascii_lowercase().ends_with(".bank") {
            raw_override.clone()
        } else {
            format!("{raw_override}.bank")
        };
        if let Some(direct_path) =
            crate::vfs::resolve_path_ci(&fmod_dir, &rel_override).filter(|p| p.is_file())
        {
            let bank_name = direct_path
                .file_name()
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_else(|| format!("{stripped}.bank"));
            let stem = bank_name
                .strip_suffix(".bank")
                .or_else(|| bank_name.strip_suffix(".BANK"))
                .unwrap_or(stripped);
            let strings_parent = direct_path.parent().unwrap_or(&fmod_dir);
            let strings_path =
                crate::vfs::resolve_path_ci(strings_parent, &format!("{stem}.strings.bank"))
                    .or_else(|| {
                        crate::vfs::resolve_path_ci(&fmod_dir, &format!("{stem}.strings.bank"))
                    })
                    .filter(|p| p.is_file());
            return Some(ResolvedFmodBank {
                bank_name,
                bank_path: direct_path,
                strings_path,
                master_volume,
            });
        }
    }

    let query_tokens = extract_car_tokens(car_name, car_folder);
    if query_tokens.is_empty() {
        return None;
    }

    // Build readme-assisted candidate descriptions (`NGP car(s)` lines in `readme.<stem>.txt`).
    let mut readme_entries: Vec<(String, Vec<String>)> = Vec::new();
    for entry in fs::read_dir(&fmod_dir).ok()?.flatten() {
        let fname = entry.file_name().to_string_lossy().to_string();
        let low = fname.to_ascii_lowercase();
        if low.starts_with("readme.") && low.ends_with(".txt") {
            let key = low[7..low.len() - 4].to_string();
            if let Ok(raw) = fs::read(entry.path()) {
                let text = String::from_utf8_lossy(&raw);
                let mut car_lines = Vec::new();
                let mut in_ngp_cars = false;
                for line in text.lines() {
                    let trimmed = line.trim();
                    let llow = trimmed.to_ascii_lowercase();
                    if llow.starts_with("ngp car") {
                        in_ngp_cars = true;
                        let after = trimmed
                            .split_once(char::is_whitespace)
                            .and_then(|(_, r)| r.trim().split_once(char::is_whitespace))
                            .map(|(_, r)| r.trim())
                            .unwrap_or("");
                        if !after.is_empty() {
                            car_lines.push(after.to_string());
                        }
                    } else if in_ngp_cars {
                        if trimmed.is_empty()
                            || llow.starts_with("changelog")
                            || llow.starts_with("note")
                            || llow.starts_with("install")
                            || llow.starts_with("author")
                            || trimmed.starts_with('-')
                            || trimmed.starts_with('*')
                        {
                            in_ngp_cars = false;
                        } else if line.starts_with(' ') || line.starts_with('\t') {
                            car_lines.push(trimmed.to_string());
                        } else {
                            in_ngp_cars = false;
                        }
                    }
                }
                if !car_lines.is_empty() {
                    readme_entries.push((key, car_lines));
                }
            }
        }
    }

    let query_norm = normalize_car_key(car_name);
    let folder_norm = car_folder.map(normalize_car_key).unwrap_or_default();

    let mut best: Option<(i32, usize, PathBuf, String)> = None;
    for (stem, bank_path) in &bank_files {
        let stem_low = stem.to_ascii_lowercase();
        let stem_norm = normalize_car_key(stem);
        // Deprioritize gimmick variants like `_broken_exhaust` unless explicitly named.
        let variant_penalty = if stem_low.contains("broken_exhaust") && !query_norm.contains("broken")
        {
            -80
        } else {
            0
        };

        let mut score = 0i32;

        // 1. Check readme `NGP car(s)` entries associated with this bank stem.
        for (rm_key, lines) in &readme_entries {
            let rm_norm = normalize_car_key(rm_key);
            let rm_matches_bank = *rm_key == stem_low
                || rm_norm == stem_norm
                || rm_key.ends_with(&format!("_{stem_low}"))
                || rm_norm.ends_with(&stem_norm);
            if !rm_matches_bank {
                continue;
            }
            for line in lines {
                let lnorm = normalize_car_key(line);
                if !lnorm.is_empty()
                    && (lnorm == query_norm
                        || (!folder_norm.is_empty() && lnorm == folder_norm))
                {
                    score = score.max(1000 + variant_penalty);
                } else {
                    let ltokens = extract_car_tokens(line, None);
                    let dice = token_dice_permille(&query_tokens, &ltokens);
                    if dice >= 640 {
                        score = score.max(dice + variant_penalty);
                    }
                }
            }
        }

        // 2. Direct bank filename stem token Dice similarity.
        let stem_tokens = extract_car_tokens(stem, None);
        let stem_dice = token_dice_permille(&query_tokens, &stem_tokens);
        if stem_dice >= 680 {
            score = score.max(stem_dice - 20 + variant_penalty);
        }

        if score >= 620 {
            let candidate_name = format!("{stem}.bank");
            let tie_len = stem.len();
            let replace = match &best {
                None => true,
                Some((best_score, best_len, _, _)) => {
                    score > *best_score || (score == *best_score && tie_len < *best_len)
                }
            };
            if replace {
                best = Some((score, tie_len, bank_path.clone(), candidate_name));
            }
        }
    }

    let (_, _, bank_path, bank_name) = best?;
    let strings_path = crate::vfs::resolve_path_ci(
        &fmod_dir,
        &format!("{}.strings.bank", &bank_name[..bank_name.len() - 5]),
    )
    .filter(|p| p.is_file());

    Some(ResolvedFmodBank {
        bank_name,
        bank_path,
        strings_path,
        master_volume,
    })
}

fn normalize_car_key(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

fn extract_car_tokens(name: &str, folder: Option<&str>) -> Vec<String> {
    const STOP_WORDS: &[&str] = &[
        "car", "ngp", "kit", "gt", "hf", "type", "sport", "coupe", "4wd", "awd", "max", "pro",
        "rev1", "b", "l", "bm",
    ];
    let mut out = Vec::new();
    for src in std::iter::once(name).chain(folder) {
        for raw_tok in src
            .to_ascii_lowercase()
            .split(|c: char| !c.is_ascii_alphanumeric())
        {
            // Normalize common RSF shorthand aliases (`126p` -> `126`, `gr4` -> `grp4`, `grb` -> `grpb`).
            let tok = match raw_tok {
                "126p" => "126",
                "gr4" => "grp4",
                "grb" => "grpb",
                "gra" => "grpa",
                "gr2" => "grp2",
                "gti" | "16v" => continue,
                other => other,
            };
            if tok.len() >= 2 && !STOP_WORDS.contains(&tok) && !out.iter().any(|x| x == tok) {
                out.push(tok.to_string());
            }
        }
    }
    out
}

fn token_weight(tok: &str) -> i32 {
    if tok.chars().any(|c| c.is_ascii_digit()) {
        3
    } else if tok.len() >= 4 {
        2
    } else {
        1
    }
}

/// Symmetric Dice similarity in permille (`0..=1000`), weighted toward model/generation tokens.
fn token_dice_permille(query: &[String], cand: &[String]) -> i32 {
    let q_total: i32 = query.iter().map(|t| token_weight(t)).sum();
    let c_total: i32 = cand.iter().map(|t| token_weight(t)).sum();
    if q_total == 0 || c_total == 0 {
        return 0;
    }
    let mut matched = 0i32;
    for q in query {
        if cand.iter().any(|c| c == q) {
            matched += token_weight(q);
        }
    }
    (2000 * matched) / (q_total + c_total)
}

// ============================================================================
// Internal RIFF / FEV Chunk Helpers
// ============================================================================

struct RiffChunk {
    id: [u8; 4],
    list_type: Option<[u8; 4]>,
    body_start: usize,
    body_end: usize,
}

fn iter_riff_chunks(data: &[u8], start: usize, end: usize) -> Vec<RiffChunk> {
    let mut out = Vec::new();
    let end = end.min(data.len());
    let mut pos = start;
    while pos + 8 <= end {
        let id: [u8; 4] = data[pos..pos + 4].try_into().unwrap();
        let sz = u32::from_le_bytes(data[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let body = pos + 8;
        let body_end = body.saturating_add(sz).min(end);
        let padded = sz.saturating_add(sz & 1);
        let next = body.saturating_add(padded);
        if id == *b"LIST" && body + 4 <= body_end {
            let sub: [u8; 4] = data[body..body + 4].try_into().unwrap();
            out.push(RiffChunk {
                id,
                list_type: Some(sub),
                body_start: body + 4,
                body_end,
            });
        } else {
            out.push(RiffChunk {
                id,
                list_type: None,
                body_start: body,
                body_end,
            });
        }
        if next <= pos || next > end {
            break;
        }
        pos = next;
    }
    out
}

fn find_list_body(data: &[u8], start: usize, end: usize, list_type: &[u8; 4]) -> Option<(usize, usize)> {
    for ch in iter_riff_chunks(data, start, end) {
        if ch.id == *b"LIST" && ch.list_type.as_ref() == Some(list_type) {
            return Some((ch.body_start, ch.body_end));
        }
    }
    None
}

fn read_packed_varint(buf: &[u8], pos: usize) -> Option<(usize, usize)> {
    if pos + 2 > buf.len() {
        return None;
    }
    let v16 = u16::from_le_bytes(buf[pos..pos + 2].try_into().ok()?);
    if (v16 & 1) == 1 {
        Some((usize::from(v16 >> 1), pos + 2))
    } else if pos + 4 <= buf.len() {
        let v32 = u32::from_le_bytes(buf[pos..pos + 4].try_into().ok()?);
        Some(((v32 >> 1) as usize, pos + 4))
    } else {
        None
    }
}

fn read_packed_fixed_array(buf: &[u8], pos: usize) -> Option<(Vec<&[u8]>, usize)> {
    let (cnt, mut p) = read_packed_varint(buf, pos)?;
    if cnt == 0 {
        return Some((Vec::new(), p));
    }
    if p + 2 > buf.len() {
        return None;
    }
    let stride = usize::from(u16::from_le_bytes(buf[p..p + 2].try_into().ok()?));
    p += 2;
    if stride == 0 {
        return None;
    }
    let total = cnt.checked_mul(stride)?;
    let end = p.checked_add(total)?;
    if end > buf.len() {
        return None;
    }
    let mut items = Vec::with_capacity(cnt);
    for i in 0..cnt {
        items.push(&buf[p + i * stride..p + (i + 1) * stride]);
    }
    Some((items, end))
}

fn parse_prmb(b: &[u8], format_version: u32) -> Option<FmodParameterDef> {
    if b.len() < 26 {
        return None;
    }
    let guid = FmodGuid::from_slice(&b[0..16])?;
    // Exact `fmodstudio.dll!0x1800aaf2b..0x1800ab3ba` & `0x18003bd74` (`A3-O2-3`, `A3b-O1-9`):
    // `@16` = flags (`bit 2 = 0x4` enables asymmetric `seekSpeedDescending`; `bit 3 = 0x8` marks
    // discrete parameters whose stored `max` is decremented by `1.0` when `format_version < 0x87`),
    // `@20` = param_type.
    let flags = u32::from_le_bytes(b[16..20].try_into().ok()?);
    let param_type = u32::from_le_bytes(b[20..24].try_into().ok()?);
    let name_len = usize::from(u16::from_le_bytes(b[24..26].try_into().ok()?));
    let tail_off = 26 + name_len;
    if tail_off + 12 > b.len() {
        return None;
    }
    let name = String::from_utf8_lossy(&b[26..tail_off]).to_string();
    let min = f32::from_le_bytes(b[tail_off..tail_off + 4].try_into().ok()?);
    let mut max = f32::from_le_bytes(b[tail_off + 4..tail_off + 8].try_into().ok()?);
    if format_version < 0x87 && (flags & 0x8) != 0 {
        max -= 1.0;
    }
    let default_value = f32::from_le_bytes(b[tail_off + 8..tail_off + 12].try_into().ok()?);
    let seek_speed = if tail_off + 20 <= b.len() {
        let v = f32::from_le_bytes(b[tail_off + 16..tail_off + 20].try_into().ok()?);
        if v.is_finite() && v > 0.0 { v } else { 0.0 }
    } else {
        0.0
    };
    let seek_speed_descending = if (flags & 4) != 0 && tail_off + 24 <= b.len() {
        let v = f32::from_le_bytes(b[tail_off + 20..tail_off + 24].try_into().ok()?);
        if v.is_finite() && v > 0.0 { v } else { 0.0 }
    } else {
        seek_speed
    };
    Some(FmodParameterDef {
        guid,
        name,
        flags,
        param_type,
        min,
        max,
        default_value,
        seek_speed,
        seek_speed_descending,
    })
}

fn parse_map_chunk(b: &[u8]) -> Option<(FmodGuid, FmodMap)> {
    let guid = FmodGuid::from_slice(b)?;
    let (items, _) = read_packed_fixed_array(b, 16)?;
    let mut points = Vec::with_capacity(items.len());
    for it in items {
        if it.len() >= 8 {
            let x = f32::from_le_bytes(it[0..4].try_into().ok()?);
            let y = f32::from_le_bytes(it[4..8].try_into().ok()?);
            points.push((x, y));
        }
    }
    Some((guid, FmodMap { points }))
}

fn parse_curv_chunk(b: &[u8]) -> Option<(FmodGuid, FmodCurve)> {
    if b.len() < 34 {
        return None;
    }
    let guid = FmodGuid::from_slice(&b[0..16])?;
    let (items, _) = read_packed_fixed_array(b, 32)?;
    let mut points = Vec::with_capacity(items.len());
    for it in items {
        if it.len() >= 16 {
            let x = f32::from_le_bytes(it[0..4].try_into().ok()?);
            let y = f32::from_le_bytes(it[4..8].try_into().ok()?);
            let shape = f32::from_le_bytes(it[8..12].try_into().ok()?);
            let point_type = u32::from_le_bytes(it[12..16].try_into().ok()?);
            points.push(FmodCurvePoint {
                x,
                y,
                shape,
                point_type,
            });
        }
    }
    Some((guid, FmodCurve { points }))
}

struct ParsedBusChunk {
    volume_db: f32,
    pitch_semitones: f32,
    pre_effects: Vec<FmodGuid>,
    post_effects: Vec<FmodGuid>,
}

fn parse_bus_chunk(bus: &[u8]) -> Option<ParsedBusChunk> {
    if bus.len() < 15 {
        return None;
    }
    let (pre_raw, p1) = read_packed_fixed_array(bus, 5)?;
    let (post_raw, p2) = read_packed_fixed_array(bus, p1)?;
    if p2 + 10 > bus.len() {
        return None;
    }
    let pre_effects = pre_raw
        .into_iter()
        .filter_map(FmodGuid::from_slice)
        .collect();
    let post_effects = post_raw
        .into_iter()
        .filter_map(FmodGuid::from_slice)
        .collect();
    let vol = f32::from_le_bytes(bus[p2 + 2..p2 + 6].try_into().ok()?);
    let pitch = f32::from_le_bytes(bus[p2 + 6..p2 + 10].try_into().ok()?);
    let vol = if vol.is_finite() { vol } else { 0.0 };
    let pitch = if pitch.is_finite() { pitch } else { 0.0 };
    Some(ParsedBusChunk {
        volume_db: vol,
        pitch_semitones: pitch,
        pre_effects,
        post_effects,
    })
}

#[derive(Default, Clone)]
struct ParsedProps {
    fade_curves: Vec<FmodBoundCurve>,
    volume_db_curves: Vec<FmodBoundCurve>,
    pitch_semitone_curves: Vec<FmodBoundCurve>,
    /// Bus DSP parameter automation curves (`pid >= 1000`, e.g. `1001` = ConvolutionReverb `Wet Level`).
    dsp_param_curves: Vec<(u32, FmodBoundCurve)>,
    /// Non-standard `PROP` curves (`pid` outside `{0, 1, 4, >=1000}`, e.g. `8`, `10`, `11`, `23`, `27`).
    extra_curves: Vec<(u32, FmodBoundCurve)>,
    /// Resolved modulator GUIDs from `PROP` packed array `a2` (`(pid, mod_guid, prop_map)`).
    modulator_guids: Vec<(u32, FmodGuid, Option<FmodMap>)>,
}

fn parse_modb_chunk(b: &[u8]) -> Option<FmodModulator> {
    if b.len() < 46 {
        return None;
    }
    // `fmodstudio.dll!0x1800b23cc..0x1800b245e`: bank ver >= 0x55 prefixes `MODB` with a 2-byte
    // subheader (`0x002c`) before `guid` (`[2..18]`) and `owner_guid` (`[18..34]`).
    let guid = FmodGuid::from_slice(&b[2..18])?;
    let owner_guid = FmodGuid::from_slice(&b[18..34]).unwrap_or_default();
    let property_id = u32::from_le_bytes(b[34..38].try_into().ok()?);
    let mtype = u32::from_le_bytes(b[38..42].try_into().ok()?);
    let unit = u32::from_le_bytes(b[42..46].try_into().ok()?);
    let read_f32 = |off: usize, def: f32| -> f32 {
        if off + 4 <= b.len() {
            let v = f32::from_le_bytes(b[off..off + 4].try_into().unwrap());
            if v.is_finite() { v } else { def }
        } else {
            def
        }
    };
    let kind = match mtype {
        0 => FmodModulatorKind::Ahdsr {
            initial_value: read_f32(46, -80.0),
            peak_value: read_f32(50, 0.0),
            sustain_value: read_f32(54, 0.0),
            attack_time_ms: read_f32(58, 0.0).max(0.0),
            hold_time_ms: read_f32(62, 0.0).max(0.0),
            decay_time_ms: read_f32(66, 0.0).max(0.0),
            release_time_ms: read_f32(70, 0.0).max(0.0),
            attack_shape: read_f32(74, 0.0),
            decay_shape: read_f32(78, 0.0),
            release_shape: read_f32(82, 0.0),
            final_value: read_f32(86, -80.0),
        },
        1 => FmodModulatorKind::Randomizer {
            amount: read_f32(46, 0.0),
        },
        3 => {
            let shape = if b.len() >= 50 {
                u32::from_le_bytes(b[46..50].try_into().unwrap())
            } else {
                0
            };
            FmodModulatorKind::Lfo {
                shape,
                rate_hz: read_f32(54, 0.0).max(0.0),
                depth: read_f32(58, 0.0),
                phase_deg: read_f32(62, 0.0),
                direction: read_f32(66, 0.0),
            }
        }
        other => FmodModulatorKind::Other { mtype: other },
    };
    Some(FmodModulator {
        guid,
        owner_guid,
        property_id,
        unit,
        kind,
        param_curves: Vec::new(),
    })
}

fn parse_prps_list(
    data: &[u8],
    start: usize,
    end: usize,
    maps: &HashMap<FmodGuid, FmodMap>,
    curves: &HashMap<FmodGuid, FmodCurve>,
    ctrls: &HashMap<FmodGuid, (FmodGuid, u32)>,
    ctrl_to_param: &HashMap<FmodGuid, String>,
) -> ParsedProps {
    let mut out = ParsedProps::default();
    for ch in iter_riff_chunks(data, start, end) {
        if ch.id != *b"PROP" {
            continue;
        }
        let b = &data[ch.body_start..ch.body_end];
        if b.len() < 26 {
            continue;
        }
        let pid = u32::from_le_bytes(b[0..4].try_into().unwrap());
        let map_g = FmodGuid::from_slice(&b[8..24]).unwrap_or_default();
        let map = maps.get(&map_g).cloned();
        let Some((ctrl_items, after_ctrls)) = read_packed_fixed_array(b, 24) else {
            continue;
        };
        for ci in ctrl_items {
            let Some(cg) = FmodGuid::from_slice(ci) else {
                continue;
            };
            let Some(&(curv_g, _)) = ctrls.get(&cg) else {
                continue;
            };
            let Some(curve) = curves.get(&curv_g).cloned() else {
                continue;
            };
            let Some(param_name) = ctrl_to_param.get(&cg).cloned() else {
                continue;
            };
            let bound = FmodBoundCurve {
                param_name,
                curve,
                map: map.clone(),
            };
            match pid {
                0 => out.volume_db_curves.push(bound),
                1 => out.pitch_semitone_curves.push(bound),
                4 => out.fade_curves.push(bound),
                p if p >= 1000 => out.dsp_param_curves.push((p, bound)),
                other => out.extra_curves.push((other, bound)),
            }
        }
        if let Some((mod_items, _)) = read_packed_fixed_array(b, after_ctrls) {
            for mi in mod_items {
                if let Some(mg) = FmodGuid::from_slice(mi) {
                    out.modulator_guids.push((pid, mg, map.clone()));
                }
            }
        }
    }
    out
}

#[derive(Default, Clone)]
struct RawInst {
    volume_db: f32,
    pitch_semitones: f32,
    loop_count: i32,
    /// `INST+28` bit 0 (`cut`, `fmodstudio.dll!0x1800aa226..0x1800aa30e`, `ver < 0x82`).
    cut: bool,
    probability_pct: f32,
    autopitch_param: Option<String>,
    autopitch_root: f32,
    output_gbus: FmodGuid,
}

fn parse_inst_chunk(
    b: &[u8],
    param_map: &HashMap<FmodGuid, FmodParameterDef>,
    strings: &HashMap<FmodGuid, String>,
) -> Option<RawInst> {
    if b.len() < 99 {
        return None;
    }
    let volume_db = f32::from_le_bytes(b[16..20].try_into().ok()?);
    let pitch_semitones = f32::from_le_bytes(b[20..24].try_into().ok()?);
    let loop_count = i32::from_le_bytes(b[24..28].try_into().ok()?);
    let cut = (b[28] & 1) != 0;
    let raw_prob = f32::from_le_bytes(b[33..37].try_into().ok()?);
    // Exact `fmodstudio.dll!0x1800aa34b` & `0x1800fb708..0x1800fb76f` (`A1-O4-2`):
    // finite `<= 0.0` suppresses triggering (`0%`), `>= 100.0` or `NaN` triggers `100%`.
    let probability_pct = if raw_prob.is_nan() {
        100.0
    } else {
        raw_prob.clamp(0.0, 100.0)
    };
    let ap_guid = FmodGuid::from_slice(&b[53..69]).unwrap_or_default();
    let autopitch_root = f32::from_le_bytes(b[69..73].try_into().ok()?);
    let output_gbus = FmodGuid::from_slice(&b[83..99]).unwrap_or_default();

    let autopitch_param = if !ap_guid.is_zero() && autopitch_root.is_finite() && autopitch_root > 0.0
    {
        param_map
            .get(&ap_guid)
            .map(|p| p.name.to_ascii_lowercase())
            .or_else(|| {
                strings
                    .get(&ap_guid)
                    .and_then(|s| s.rsplit('/').next())
                    .map(str::to_ascii_lowercase)
            })
    } else {
        None
    };

    Some(RawInst {
        volume_db: if volume_db.is_finite() { volume_db } else { 0.0 },
        pitch_semitones: if pitch_semitones.is_finite() {
            pitch_semitones
        } else {
            0.0
        },
        loop_count,
        cut,
        probability_pct,
        autopitch_param,
        autopitch_root,
        output_gbus,
    })
}

struct RawPmlo {
    param_name: String,
    seek_speed: f32,
    seek_speed_descending: f32,
    triggers: Vec<(FmodGuid, f32, f32)>,
}

struct RawSeff {
    target_rbus: FmodGuid,
    level_db: f32,
    props: ParsedProps,
}

struct RawBus {
    parent_guid: FmodGuid,
    volume_db: f32,
    pitch_semitones: f32,
    pre_effects: Vec<FmodGuid>,
    post_effects: Vec<FmodGuid>,
    props: ParsedProps,
}

struct RawWait {
    wav_g: FmodGuid,
    inst: RawInst,
    props: ParsedProps,
}

struct RawMuit {
    entries: Vec<(FmodGuid, f32)>,
    play_mode: FmodPlaylistPlayMode,
    inst: RawInst,
    props: ParsedProps,
}

/// Recursively flattens a `MUIT` playlist (including nested `MUIT` sub-playlists such as
/// `Escort_Cosworth_GrpA.bank` `event:/backfire_int`, `A1-O1-1`, `A3b-O1-8`) with cycle guard,
/// exact parent draw-ratio weight normalization across nested siblings, and child curve propagation.
#[allow(clippy::too_many_arguments)]
fn flatten_muit_playlist(
    muit_guid: FmodGuid,
    muits: &HashMap<FmodGuid, RawMuit>,
    waits: &HashMap<FmodGuid, RawWait>,
    wavs: &HashMap<FmodGuid, (usize, usize)>,
    bank: &FmodBank,
    weight_scale: f32,
    vol_db_offset: f32,
    pitch_offset: f32,
    visited: &mut Vec<FmodGuid>,
    out: &mut Vec<FmodSampleRef>,
    child_mods: &mut Vec<(usize, u32, FmodGuid, Option<FmodMap>)>,
    child_curves: &mut Vec<(usize, u32, FmodBoundCurve)>,
    child_extra_curves: &mut Vec<(u32, FmodBoundCurve)>,
    fallback_gbus: &mut FmodGuid,
) {
    if visited.len() >= 16 || visited.contains(&muit_guid) {
        return;
    }
    let Some(m) = muits.get(&muit_guid) else {
        return;
    };
    visited.push(muit_guid);
    for &(child_g, raw_weight) in &m.entries {
        // Exact `fmodstudio.dll!0x1800b4240..0x1800b4380` & `0x1800f1f43..0x1800f21df` (`A1-O4-1`):
        // preserve `0.0` playlist weights verbatim (never clamp `0.0 -> 1.0`) so disabled entries
        // across shipped car banks remain at `0%` selection probability.
        let w = if raw_weight.is_finite() && raw_weight > 0.0 {
            raw_weight * weight_scale
        } else {
            0.0
        };
        if let Some(cw) = waits.get(&child_g) {
            if fallback_gbus.is_zero() && !cw.inst.output_gbus.is_zero() {
                *fallback_gbus = cw.inst.output_gbus;
            }
            if let Some(&(snd_idx, smp_idx)) = wavs.get(&cw.wav_g) {
                let sname = bank
                    .fsb5_sections
                    .get(snd_idx)
                    .and_then(|s| s.samples.get(smp_idx))
                    .map(|s| s.name.clone())
                    .unwrap_or_default();
                let entry_idx = out.len();
                out.push(FmodSampleRef {
                    snd_index: snd_idx,
                    sample_index: smp_idx,
                    sample_name: sname,
                    weight: w,
                    volume_db: vol_db_offset
                        + effective_automated_db(cw.inst.volume_db, &cw.props.volume_db_curves),
                    pitch_semitones: pitch_offset
                        + effective_automated_pitch(
                            cw.inst.pitch_semitones,
                            &cw.props.pitch_semitone_curves,
                        ),
                });
                for (pid, mg, map) in &cw.props.modulator_guids {
                    child_mods.push((entry_idx, *pid, *mg, map.clone()));
                }
                for c in &cw.props.volume_db_curves {
                    child_curves.push((entry_idx, 0, c.clone()));
                }
                for c in &cw.props.pitch_semitone_curves {
                    child_curves.push((entry_idx, 1, c.clone()));
                }
                for c in &cw.props.fade_curves {
                    child_curves.push((entry_idx, 4, c.clone()));
                }
                for (pid, c) in &cw.props.extra_curves {
                    child_extra_curves.push((*pid, c.clone()));
                }
            }
        } else if let Some(child_m) = muits.get(&child_g) {
            if fallback_gbus.is_zero() && !child_m.inst.output_gbus.is_zero() {
                *fallback_gbus = child_m.inst.output_gbus;
            }
            let entry_start = out.len();
            flatten_muit_playlist(
                child_g,
                muits,
                waits,
                wavs,
                bank,
                1.0,
                vol_db_offset
                    + effective_automated_db(child_m.inst.volume_db, &child_m.props.volume_db_curves),
                pitch_offset
                    + effective_automated_pitch(
                        child_m.inst.pitch_semitones,
                        &child_m.props.pitch_semitone_curves,
                    ),
                visited,
                out,
                child_mods,
                child_curves,
                child_extra_curves,
                fallback_gbus,
            );
            // `A3b-O1-8`: Normalize child sub-playlist weights so its total draw mass equals `w`
            // (preserving exact parent draw ratios across nested `MUIT` siblings).
            let sub_sum: f32 = out[entry_start..].iter().map(|s| s.weight).sum();
            if sub_sum > 0.0 {
                let scale = w / sub_sum;
                for s in &mut out[entry_start..] {
                    s.weight *= scale;
                }
            }
            for entry_idx in entry_start..out.len() {
                for (pid, mg, map) in &child_m.props.modulator_guids {
                    child_mods.push((entry_idx, *pid, *mg, map.clone()));
                }
                for c in &child_m.props.volume_db_curves {
                    child_curves.push((entry_idx, 0, c.clone()));
                }
                for c in &child_m.props.pitch_semitone_curves {
                    child_curves.push((entry_idx, 1, c.clone()));
                }
                for c in &child_m.props.fade_curves {
                    child_curves.push((entry_idx, 4, c.clone()));
                }
            }
            for (pid, c) in &child_m.props.extra_curves {
                child_extra_curves.push((*pid, c.clone()));
            }
        }
    }
    visited.pop();
}

/// Per `fmodstudio.dll!0x180017b40..0x180017d24`, `0x18006a14a`, and `0x180062dd9` (`A1-O1-2`):
/// when a `SEFF` send level or `BUS` fader has non-empty `PROP pid=0` automation curves, FMOD
/// initializes the additive dB accumulator at `0.0` and replaces the static `level_db`/`volume_db`
/// (including `-80.0 dB` rest knobs on `200` RSF sends) with the evaluated curves.
#[inline]
fn effective_automated_db(static_db: f32, curves: &[FmodBoundCurve]) -> f32 {
    if curves.is_empty() { static_db } else { 0.0 }
}

/// Per `fmodstudio.dll!0x180017b40..0x180017e4f` (`A3b-O7-3`): when `PROP pid=1` (Pitch) has
/// automation curves (`r13d > 0`), FMOD branches away from static `pitch_semitones` (`0.0 + acc`).
#[inline]
fn effective_automated_pitch(static_st: f32, curves: &[FmodBoundCurve]) -> f32 {
    if curves.is_empty() { static_st } else { 0.0 }
}

type ResolvedFmodEvent = (
    FmodEventGraph,
    Vec<FmodEventModulatorBinding>,
    Vec<FmodExtraPropCurve>,
    Vec<FmodPlaylistPlayMode>,
    Vec<bool>,
    Vec<FmodSamplePropCurve>,
);

#[allow(clippy::too_many_arguments)]
fn resolve_event(
    evtb: &[u8],
    ev_props: &ParsedProps,
    bank: &FmodBank,
    strings: &HashMap<FmodGuid, String>,
    pmlos: &HashMap<FmodGuid, RawPmlo>,
    wavs: &HashMap<FmodGuid, (usize, usize)>,
    buses: &HashMap<FmodGuid, RawBus>,
    seffs: &HashMap<FmodGuid, RawSeff>,
    bus_effects_map: &HashMap<FmodGuid, FmodBusEffect>,
    waits: &HashMap<FmodGuid, RawWait>,
    muits: &HashMap<FmodGuid, RawMuit>,
    modulators: &HashMap<FmodGuid, FmodModulator>,
) -> Option<ResolvedFmodEvent> {
    if evtb.len() < 95 {
        return None;
    }
    let guid = FmodGuid::from_slice(&evtb[0..16])?;
    let path = strings.get(&guid)?.clone();
    let ibus_g = FmodGuid::from_slice(&evtb[48..64]).unwrap_or_default();
    let mbus_g = FmodGuid::from_slice(&evtb[64..80]).unwrap_or_default();
    let (pmlo_items, after_pmlos) = read_packed_fixed_array(evtb, 93)?;

    // Accumulate the FMOD Studio mixer routing chain (`IBUS` -> `bus:/internal/engine_int` -> `bus:/internal` -> `bus:/`)
    // and preserve separate `MBUS` pre-fader and post-fader + `IBUS` DSP chains.
    let mut mixer_bus_volume_db = 0.0f32;
    let mut mixer_bus_volume_curves: Vec<FmodBoundCurve> = Vec::new();
    let mut mixer_bus_pitch_semitones = 0.0f32;
    let mut mixer_bus_pitch_curves: Vec<FmodBoundCurve> = Vec::new();
    let mut event_bus_effects: Vec<FmodBusEffect> = Vec::new();
    let mut master_pre_effects: Vec<FmodBusEffect> = Vec::new();
    let mut master_post_effects: Vec<FmodBusEffect> = Vec::new();
    let collect_effects = |ids: &[FmodGuid], dst: &mut Vec<FmodBusEffect>| {
        for eg in ids {
            if let Some(eff) = bus_effects_map.get(eg)
                && !eff.bypassed
                && !matches!(eff.kind, FmodDspEffectKind::Other { .. })
                && !dst.iter().any(|existing| existing.guid == eff.guid)
            {
                dst.push(eff.clone());
            }
        }
    };
    if let Some(mb) = buses.get(&mbus_g) {
        collect_effects(&mb.pre_effects, &mut master_pre_effects);
        collect_effects(&mb.post_effects, &mut master_post_effects);
        collect_effects(&mb.pre_effects, &mut event_bus_effects);
        collect_effects(&mb.post_effects, &mut event_bus_effects);
    }
    let mut cur_bus = ibus_g;
    for _ in 0..8 {
        if cur_bus.is_zero() {
            break;
        }
        let Some(b) = buses.get(&cur_bus) else {
            break;
        };
        mixer_bus_volume_db += effective_automated_db(b.volume_db, &b.props.volume_db_curves);
        mixer_bus_volume_curves.extend(b.props.volume_db_curves.iter().cloned());
        mixer_bus_pitch_semitones +=
            effective_automated_pitch(b.pitch_semitones, &b.props.pitch_semitone_curves);
        mixer_bus_pitch_curves.extend(b.props.pitch_semitone_curves.iter().cloned());
        collect_effects(&b.pre_effects, &mut master_post_effects);
        collect_effects(&b.post_effects, &mut master_post_effects);
        collect_effects(&b.pre_effects, &mut event_bus_effects);
        collect_effects(&b.post_effects, &mut event_bus_effects);
        cur_bus = b.parent_guid;
    }

    // Parse optional user property `"fluctuation_length"` right after the PMLO array.
    let mut fluctuation_length_s = 0.0f32;
    let needle = b"fluctuation_length";
    if let Some(rel) = evtb[after_pmlos..]
        .windows(needle.len())
        .position(|w| w == needle)
    {
        let foff = after_pmlos + rel + needle.len();
        if foff + 4 <= evtb.len() {
            let v = f32::from_le_bytes(evtb[foff..foff + 4].try_into().unwrap());
            if v.is_finite() && v > 0.0 {
                fluctuation_length_s = v;
            }
        }
    }

    // Collect all instruments referenced by this event's PMLOs, deduplicating by PMLO & instrument
    // GUID and merging `(param_name, start, end)` trigger ranges under a strict gate budget.
    const MAX_EVENT_TRIGGER_GATES: usize = 65_536;
    let mut inst_order: Vec<FmodGuid> = Vec::new();
    let mut inst_ranges: HashMap<FmodGuid, Vec<(String, f32, f32)>> = HashMap::new();
    let mut seen_pmlos: std::collections::HashSet<FmodGuid> = std::collections::HashSet::new();
    let mut param_seek_speeds: Vec<(String, f32, f32)> = Vec::new();
    let mut total_gates = 0usize;
    for pi in pmlo_items {
        let Some(pg) = FmodGuid::from_slice(pi) else {
            continue;
        };
        if !seen_pmlos.insert(pg) {
            continue;
        }
        let Some(pmlo) = pmlos.get(&pg) else {
            continue;
        };
        if !pmlo.param_name.is_empty()
            && (pmlo.seek_speed > 0.0 || pmlo.seek_speed_descending > 0.0)
            && !param_seek_speeds.iter().any(|(n, _, _)| n == &pmlo.param_name)
        {
            param_seek_speeds.push((
                pmlo.param_name.clone(),
                pmlo.seek_speed,
                pmlo.seek_speed_descending,
            ));
        }
        for &(ig, x0, x1) in &pmlo.triggers {
            if total_gates >= MAX_EVENT_TRIGGER_GATES {
                break;
            }
            if !inst_ranges.contains_key(&ig) {
                inst_order.push(ig);
            }
            inst_ranges
                .entry(ig)
                .or_default()
                .push((pmlo.param_name.clone(), x0, x1));
            total_gates += 1;
        }
    }

    let mbus = buses.get(&mbus_g);
    let mut instruments = Vec::new();
    let mut playlist_modes = Vec::new();
    let mut instrument_cuts = Vec::new();
    let mut ev_sample_curves = Vec::new();
    let mut ev_modulators: Vec<FmodEventModulatorBinding> = Vec::new();
    let mut ev_extra_curves: Vec<FmodExtraPropCurve> = Vec::new();

    for (pid, mg, map) in &ev_props.modulator_guids {
        if let Some(m) = modulators.get(mg) {
            ev_modulators.push(FmodEventModulatorBinding {
                instrument_index: None,
                sample_index: None,
                property_id: *pid,
                map: map.clone(),
                modulator: m.clone(),
            });
        }
    }
    for (pid, c) in &ev_props.extra_curves {
        ev_extra_curves.push(FmodExtraPropCurve {
            instrument_index: None,
            property_id: *pid,
            curve: c.clone(),
        });
    }
    if let Some(mb) = mbus {
        for (pid, mg, map) in &mb.props.modulator_guids {
            if let Some(m) = modulators.get(mg) {
                ev_modulators.push(FmodEventModulatorBinding {
                    instrument_index: None,
                    sample_index: None,
                    property_id: *pid,
                    map: map.clone(),
                    modulator: m.clone(),
                });
            }
        }
    }

    for ig in inst_order {
        let range_gates = inst_ranges.remove(&ig).unwrap_or_default();
        if let Some(w) = waits.get(&ig) {
            let Some(&(snd_idx, smp_idx)) = wavs.get(&w.wav_g) else {
                continue;
            };
            let sname = bank
                .fsb5_sections
                .get(snd_idx)
                .and_then(|s| s.samples.get(smp_idx))
                .map(|s| s.name.clone())
                .unwrap_or_default();
            let sample_ref = FmodSampleRef {
                snd_index: snd_idx,
                sample_index: smp_idx,
                sample_name: sname,
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            };
            let inst_idx = instruments.len();
            for (pid, mg, map) in &w.props.modulator_guids {
                if let Some(m) = modulators.get(mg) {
                    ev_modulators.push(FmodEventModulatorBinding {
                        instrument_index: Some(inst_idx),
                        sample_index: None,
                        property_id: *pid,
                        map: map.clone(),
                        modulator: m.clone(),
                    });
                }
            }
            for (pid, c) in &w.props.extra_curves {
                ev_extra_curves.push(FmodExtraPropCurve {
                    instrument_index: Some(inst_idx),
                    property_id: *pid,
                    curve: c.clone(),
                });
            }
            instruments.push(build_layer_instrument(
                vec![sample_ref],
                false,
                range_gates,
                &w.inst,
                &w.props,
                w.inst.output_gbus,
                buses,
                seffs,
                mbus,
                mixer_bus_volume_db,
                &mixer_bus_volume_curves,
                mixer_bus_pitch_semitones,
                &mixer_bus_pitch_curves,
            ));
            playlist_modes.push(FmodPlaylistPlayMode::Random);
            instrument_cuts.push(w.inst.cut);
        } else if let Some(m) = muits.get(&ig) {
            let mut playlist = Vec::new();
            let mut child_mods = Vec::new();
            let mut child_curves = Vec::new();
            let mut child_extra = Vec::new();
            let mut fallback_gbus = FmodGuid::default();
            let mut visited = Vec::with_capacity(4);
            flatten_muit_playlist(
                ig,
                muits,
                waits,
                wavs,
                bank,
                1.0,
                0.0,
                0.0,
                &mut visited,
                &mut playlist,
                &mut child_mods,
                &mut child_curves,
                &mut child_extra,
                &mut fallback_gbus,
            );
            if !playlist.is_empty() {
                let inst_idx = instruments.len();
                for (pid, mg, map) in &m.props.modulator_guids {
                    if let Some(mmod) = modulators.get(mg) {
                        ev_modulators.push(FmodEventModulatorBinding {
                            instrument_index: Some(inst_idx),
                            sample_index: None,
                            property_id: *pid,
                            map: map.clone(),
                            modulator: mmod.clone(),
                        });
                    }
                }
                for (entry_idx, pid, mg, map) in child_mods {
                    if let Some(mmod) = modulators.get(&mg) {
                        ev_modulators.push(FmodEventModulatorBinding {
                            instrument_index: Some(inst_idx),
                            sample_index: Some(entry_idx),
                            property_id: pid,
                            map,
                            modulator: mmod.clone(),
                        });
                    }
                }
                for (entry_idx, pid, c) in child_curves {
                    ev_sample_curves.push(FmodSamplePropCurve {
                        instrument_index: inst_idx,
                        sample_index: entry_idx,
                        property_id: pid,
                        curve: c,
                    });
                }
                for (pid, c) in &m.props.extra_curves {
                    ev_extra_curves.push(FmodExtraPropCurve {
                        instrument_index: Some(inst_idx),
                        property_id: *pid,
                        curve: c.clone(),
                    });
                }
                for (pid, c) in child_extra {
                    ev_extra_curves.push(FmodExtraPropCurve {
                        instrument_index: Some(inst_idx),
                        property_id: pid,
                        curve: c,
                    });
                }
                let eff_gbus = if m.inst.output_gbus.is_zero() {
                    fallback_gbus
                } else {
                    m.inst.output_gbus
                };
                instruments.push(build_layer_instrument(
                    playlist,
                    true,
                    range_gates,
                    &m.inst,
                    &m.props,
                    eff_gbus,
                    buses,
                    seffs,
                    mbus,
                    mixer_bus_volume_db,
                    &mixer_bus_volume_curves,
                    mixer_bus_pitch_semitones,
                    &mixer_bus_pitch_curves,
                ));
                playlist_modes.push(m.play_mode);
                instrument_cuts.push(m.inst.cut);
            }
        }
    }

    // Build executable per-track (`GBUS`) and reachable return (`RBUS`) routing graphs preserving
    // exact authored pre/post-fader DSP & send ordering, with topological return scheduling.
    let build_bus_node = |g: FmodGuid, raw: &RawBus| -> FmodBusNode {
        let mut pre_ops = Vec::new();
        let mut pre_effects = Vec::new();
        let mut pre_sends = Vec::new();
        for eg in &raw.pre_effects {
            if let Some(eff) = bus_effects_map.get(eg)
                && !eff.bypassed
                && !matches!(eff.kind, FmodDspEffectKind::Other { .. })
            {
                pre_ops.push(FmodBusOp::Dsp(eff.clone()));
                pre_effects.push(eff.clone());
            } else if let Some(seff) = seffs.get(eg) {
                let route = FmodSendRoute {
                    target_bus: seff.target_rbus,
                    level_db: effective_automated_db(seff.level_db, &seff.props.volume_db_curves),
                    volume_db_curves: seff.props.volume_db_curves.clone(),
                };
                pre_ops.push(FmodBusOp::Send(route.clone()));
                pre_sends.push(route);
            }
        }
        let mut post_ops = Vec::new();
        let mut post_effects = Vec::new();
        let mut post_sends = Vec::new();
        for eg in &raw.post_effects {
            if let Some(eff) = bus_effects_map.get(eg)
                && !eff.bypassed
                && !matches!(eff.kind, FmodDspEffectKind::Other { .. })
            {
                post_ops.push(FmodBusOp::Dsp(eff.clone()));
                post_effects.push(eff.clone());
            } else if let Some(seff) = seffs.get(eg) {
                let route = FmodSendRoute {
                    target_bus: seff.target_rbus,
                    level_db: effective_automated_db(seff.level_db, &seff.props.volume_db_curves),
                    volume_db_curves: seff.props.volume_db_curves.clone(),
                };
                post_ops.push(FmodBusOp::Send(route.clone()));
                post_sends.push(route);
            }
        }
        FmodBusNode {
            guid: g,
            pre_ops,
            pre_effects,
            pre_sends,
            volume_db: effective_automated_db(raw.volume_db, &raw.props.volume_db_curves),
            volume_db_curves: raw.props.volume_db_curves.clone(),
            post_ops,
            post_effects,
            post_sends,
        }
    };

    let mut track_buses: Vec<FmodBusNode> = Vec::new();
    let mut track_seen: std::collections::HashSet<FmodGuid> = std::collections::HashSet::new();
    for inst in &instruments {
        let g = inst.output_bus;
        if !g.is_zero()
            && track_seen.insert(g)
            && let Some(raw) = buses.get(&g)
        {
            track_buses.push(build_bus_node(g, raw));
        }
    }

    // Discover all reachable `RBUS` return buses, then sort them in dependency (topological) order
    // via Kahn's algorithm so upstream return `A` always precedes downstream target `B` (`A -> B`).
    let mut raw_returns: Vec<FmodBusNode> = Vec::new();
    let mut return_seen: std::collections::HashSet<FmodGuid> = std::collections::HashSet::new();
    let mut frontier: std::collections::VecDeque<(FmodGuid, usize)> =
        std::collections::VecDeque::new();
    for tb in &track_buses {
        for s in tb.pre_sends.iter().chain(tb.post_sends.iter()) {
            if !s.target_bus.is_zero() && return_seen.insert(s.target_bus) {
                frontier.push_back((s.target_bus, 0));
            }
        }
    }
    while let Some((rg, depth)) = frontier.pop_front() {
        if depth >= 6 || raw_returns.len() >= 32 {
            continue;
        }
        if let Some(raw) = buses.get(&rg) {
            let node = build_bus_node(rg, raw);
            for s in node.pre_sends.iter().chain(node.post_sends.iter()) {
                if !s.target_bus.is_zero() && return_seen.insert(s.target_bus) {
                    frontier.push_back((s.target_bus, depth + 1));
                }
            }
            raw_returns.push(node);
        }
    }
    let return_buses = topological_sort_returns(raw_returns);

    Some((
        FmodEventGraph {
            guid,
            path,
            fluctuation_length_s,
            instruments,
            bus_effects: event_bus_effects,
            track_buses,
            return_buses,
            master_pre_effects,
            master_post_effects,
            param_seek_speeds,
        },
        ev_modulators,
        ev_extra_curves,
        playlist_modes,
        instrument_cuts,
        ev_sample_curves,
    ))
}

/// Topologically sorts reachable `RBUS` return nodes via Kahn's algorithm so any acyclic send
/// `A -> B` schedules `A` strictly before `B`, deterministically preserving discovery order on ties
/// and gracefully breaking cycles if a malformed bank contains one.
pub fn topological_sort_returns(returns: Vec<FmodBusNode>) -> Vec<FmodBusNode> {
    let n = returns.len();
    if n <= 1 {
        return returns;
    }
    let idx_of: HashMap<FmodGuid, usize> = returns
        .iter()
        .enumerate()
        .map(|(i, b)| (b.guid, i))
        .collect();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_deg = vec![0usize; n];
    for (u, node) in returns.iter().enumerate() {
        let mut targets: Vec<usize> = Vec::new();
        for op in node.pre_ops.iter().chain(node.post_ops.iter()) {
            if let FmodBusOp::Send(s) = op
                && let Some(&v) = idx_of.get(&s.target_bus)
                && v != u
                && !targets.contains(&v)
            {
                targets.push(v);
            }
        }
        // Also inspect legacy `pre_sends`/`post_sends` for callers constructing nodes without `pre_ops`.
        for s in node.pre_sends.iter().chain(node.post_sends.iter()) {
            if let Some(&v) = idx_of.get(&s.target_bus)
                && v != u
                && !targets.contains(&v)
            {
                targets.push(v);
            }
        }
        for v in targets {
            adj[u].push(v);
            in_deg[v] += 1;
        }
    }

    let mut ready: std::collections::VecDeque<usize> = (0..n).filter(|&i| in_deg[i] == 0).collect();
    let mut order: Vec<usize> = Vec::with_capacity(n);
    let mut emitted = vec![false; n];
    while let Some(u) = ready.pop_front() {
        if emitted[u] {
            continue;
        }
        emitted[u] = true;
        order.push(u);
        for &v in &adj[u] {
            in_deg[v] = in_deg[v].saturating_sub(1);
            if in_deg[v] == 0 && !emitted[v] {
                ready.push_back(v);
            }
        }
    }
    // Append any remaining cyclic nodes in deterministic original order.
    for (i, &done) in emitted.iter().enumerate() {
        if !done {
            order.push(i);
        }
    }

    let mut slots: Vec<Option<FmodBusNode>> = returns.into_iter().map(Some).collect();
    order
        .into_iter()
        .filter_map(|i| slots[i].take())
        .collect()
}

#[derive(Debug, Clone)]
enum PmefParam<'a> {
    Float(f32),
    Int(i32),
    Bool(bool),
    Data(&'a [u8]),
}

impl PmefParam<'_> {
    fn as_f32(&self) -> Option<f32> {
        match *self {
            Self::Float(v) if v.is_finite() => Some(v),
            Self::Int(v) => Some(v as f32),
            _ => None,
        }
    }

    fn as_i32(&self) -> Option<i32> {
        match *self {
            Self::Int(v) => Some(v),
            Self::Bool(v) => Some(i32::from(v)),
            _ => None,
        }
    }

    fn as_bool(&self) -> Option<bool> {
        match *self {
            Self::Bool(v) => Some(v),
            Self::Int(v) => Some(v != 0),
            _ => None,
        }
    }
}

/// Parses one `LIST[BEFF]` (`BEFB` 21-byte header + `PMEF` typed parameter stream + optional `PRPS`).
fn parse_beff_effect(befb: &[u8], pmef: &[u8], props: &ParsedProps) -> Option<FmodBusEffect> {
    if befb.len() < 21 || pmef.len() < 4 {
        return None;
    }
    let guid = FmodGuid::from_slice(&befb[0..16])?;
    let dsp_type = u32::from_le_bytes(befb[16..20].try_into().ok()?);
    let bypassed = befb[20] != 0;

    let param_count = u32::from_le_bytes(pmef[0..4].try_into().ok()?) as usize;
    let mut params = Vec::with_capacity(param_count.min(68));
    let mut off = 4usize;
    for _ in 0..param_count {
        if off + 4 > pmef.len() {
            break;
        }
        let ptype = u32::from_le_bytes(pmef[off..off + 4].try_into().ok()?);
        off += 4;
        match ptype {
            0 => {
                if off + 4 > pmef.len() {
                    break;
                }
                let v = f32::from_le_bytes(pmef[off..off + 4].try_into().ok()?);
                off += 4;
                params.push(PmefParam::Float(v));
            }
            1 => {
                if off + 4 > pmef.len() {
                    break;
                }
                let v = i32::from_le_bytes(pmef[off..off + 4].try_into().ok()?);
                off += 4;
                params.push(PmefParam::Int(v));
            }
            2 => {
                if off + 1 > pmef.len() {
                    break;
                }
                let v = pmef[off] != 0;
                off += 1;
                params.push(PmefParam::Bool(v));
            }
            3 => {
                // Bit-15 continuation `u15` / `u30` DATA blob byte length verified across all 57 banks.
                if off + 2 > pmef.len() {
                    break;
                }
                let lo = u16::from_le_bytes(pmef[off..off + 2].try_into().ok()?);
                off += 2;
                let blen = if (lo & 0x8000) != 0 {
                    if off + 2 > pmef.len() {
                        break;
                    }
                    let hi = u16::from_le_bytes(pmef[off..off + 2].try_into().ok()?);
                    off += 2;
                    usize::from(lo & 0x7FFF) | (usize::from(hi) << 15)
                } else {
                    usize::from(lo)
                };
                if off.saturating_add(blen) > pmef.len() {
                    break;
                }
                let raw = &pmef[off..off + blen];
                off += blen;
                params.push(PmefParam::Data(raw));
            }
            _ => break,
        }
    }

    let f = |idx: usize, def: f32| params.get(idx).and_then(PmefParam::as_f32).unwrap_or(def);
    let i = |idx: usize, def: i32| params.get(idx).and_then(PmefParam::as_i32).unwrap_or(def);
    let b = |idx: usize, def: bool| params.get(idx).and_then(PmefParam::as_bool).unwrap_or(def);
    let dslice = |idx: usize| match params.get(idx) {
        Some(PmefParam::Data(raw)) => *raw,
        _ => &[][..],
    };

    let kind = match dsp_type {
        3 => FmodDspEffectKind::Lowpass {
            cutoff_hz: f(0, 5000.0).clamp(10.0, 22_000.0),
            resonance: f(1, 1.0).clamp(0.5, 10.0),
        },
        5 => FmodDspEffectKind::Highpass {
            cutoff_hz: f(0, 5000.0).clamp(10.0, 22_000.0),
            resonance: f(1, 1.0).clamp(0.5, 10.0),
        },
        6 => FmodDspEffectKind::Echo {
            delay_ms: f(0, 500.0).clamp(1.0, 5000.0),
            feedback_pct: f(1, 50.0).clamp(0.0, 100.0),
            dry_db: f(2, 0.0).clamp(-80.0, 10.0),
            wet_db: f(3, 0.0).clamp(-80.0, 10.0),
        },
        7 => FmodDspEffectKind::Fader {
            gain_db: f(0, 0.0).clamp(-80.0, 12.0),
        },
        9 => FmodDspEffectKind::Distortion {
            level: f(0, 0.5).clamp(0.0, 1.0),
        },
        11 => FmodDspEffectKind::Limiter {
            release_ms: f(0, 10.0).clamp(0.0, 1000.0),
            ceiling_db: f(1, 0.0).clamp(-12.0, 0.0),
            max_gain_db: f(2, 0.0).clamp(0.0, 12.0),
            linked: b(3, false),
        },
        12 => FmodDspEffectKind::ParamEq {
            center_hz: f(0, 8000.0).clamp(20.0, 22_000.0),
            bandwidth_oct: f(1, 1.0).clamp(0.2, 5.0),
            gain_db: f(2, 0.0).clamp(-30.0, 30.0),
        },
        18 => FmodDspEffectKind::Compressor {
            threshold_db: f(0, 0.0).clamp(-60.0, 0.0),
            ratio: f(1, 2.5).clamp(1.0, 50.0),
            attack_ms: f(2, 20.0).clamp(0.1, 500.0),
            release_ms: f(3, 200.0).clamp(10.0, 5000.0),
            gain_makeup_db: f(4, 0.0).clamp(-30.0, 30.0),
            linked: b(6, true),
        },
        19 => FmodDspEffectKind::SfxReverb {
            decay_ms: f(0, 1500.0).clamp(100.0, 20_000.0),
            early_delay_ms: f(1, 20.0).clamp(0.0, 300.0),
            late_delay_ms: f(2, 40.0).clamp(0.0, 100.0),
            hf_ref_hz: f(3, 5000.0).clamp(20.0, 20_000.0),
            hf_decay_pct: f(4, 50.0).clamp(10.0, 100.0),
            diffusion_pct: f(5, 100.0).clamp(0.0, 100.0),
            density_pct: f(6, 100.0).clamp(0.0, 100.0),
            low_shelf_freq_hz: f(7, 250.0).clamp(20.0, 1000.0),
            low_shelf_gain_db: f(8, 0.0).clamp(-36.0, 12.0),
            high_cut_hz: f(9, 20_000.0).clamp(20.0, 20_000.0),
            early_late_mix_pct: f(10, 50.0).clamp(0.0, 100.0),
            wet_db: f(11, -6.0).clamp(-80.0, 20.0),
            dry_db: f(12, 0.0).clamp(-80.0, 20.0),
        },
        20 => FmodDspEffectKind::LowpassSimple {
            cutoff_hz: f(0, 5000.0).clamp(10.0, 22_000.0),
        },
        26 => FmodDspEffectKind::HighpassSimple {
            cutoff_hz: f(0, 5000.0).clamp(10.0, 22_000.0),
        },
        28 => FmodDspEffectKind::ThreeEq {
            low_gain_db: f(0, 0.0).clamp(-80.0, 10.0),
            mid_gain_db: f(1, 0.0).clamp(-80.0, 10.0),
            high_gain_db: f(2, 0.0).clamp(-80.0, 10.0),
            low_crossover_hz: f(3, 400.0).clamp(10.0, 22_000.0),
            high_crossover_hz: f(4, 4000.0).clamp(10.0, 22_000.0),
            slope: ThreeEqSlope::from_raw(i(5, 0)),
        },
        32 => {
            let raw = dslice(0);
            let wet_db_curves: Vec<FmodBoundCurve> = props
                .dsp_param_curves
                .iter()
                .filter(|(pid, _)| *pid == 1001)
                .map(|(_, c)| c.clone())
                .collect();
            FmodDspEffectKind::ConvolutionReverb {
                ir_bytes_len: raw.len(),
                ir: FmodConvolutionIr::parse_data_blob(raw).map(Arc::new),
                wet_db: f(1, 0.0).clamp(-80.0, 10.0),
                dry_db: f(2, -80.0).clamp(-80.0, 10.0),
                linked: b(3, true),
                wet_db_curves,
            }
        }
        // Exact `fmod.dll!0x1801b3ca0` / `0x1800ea5e0` (`A3-O2-1`, `A3b-O4-4`): FMOD Pan (`BEFB 27`).
        27 => FmodDspEffectKind::Pan {
            mode: i(0, 2).clamp(0, 2),
            stereo_position: f(1, 0.0).clamp(-100.0, 100.0),
            surround_direction: f(2, 0.0).clamp(-180.0, 180.0),
            surround_extent: f(3, 360.0).clamp(0.0, 360.0),
            surround_rotation: f(4, 0.0).clamp(-180.0, 180.0),
            surround_lfe_level: f(5, 0.0).clamp(-80.0, 20.0),
            // Exact `fmod.dll!0x1800e976c` / `.rdata!0x180171c90` (`R1-A1-2`): default `1` (`Discrete`).
            stereo_surround_mode: i(6, 1).clamp(0, 1),
            stereo_separation: f(7, 60.0).clamp(-180.0, 180.0),
            stereo_axis: f(8, 0.0).clamp(-180.0, 180.0),
            enabled_speakers: i(9, 0xFFF).clamp(0, 0xFFF),
            rolloff: i(11, 0).clamp(0, 4),
            min_distance: f(12, 1.0).max(0.0),
            max_distance: f(13, 20.0).max(0.0),
            extent_mode: i(14, 0).clamp(0, 2),
            sound_size: f(15, 0.0).max(0.0),
            min_extent: f(16, 0.0).clamp(0.0, 360.0),
            pan_blend: f(17, 1.0).clamp(0.0, 1.0),
            surround_speaker_mode: i(20, 0).clamp(0, 8),
        },
        33 => FmodDspEffectKind::ChannelMix {
            // Exact `fmod.dll!0x1801064a0..0x180107335` (`A3b-O1-7`): `0..=7` (`7 = ALL7POINT1POINT4` 12 ch).
            output_grouping: i(0, 0).clamp(0, 7),
            gain_db: std::array::from_fn(|ch| f(1 + ch, 0.0).clamp(-80.0, 10.0)),
            output_ch: [i(33, 0).clamp(0, 31), i(34, 1).clamp(0, 31)],
        },
        _ => FmodDspEffectKind::Other { dsp_type },
    };

    Some(FmodBusEffect {
        guid,
        dsp_type,
        bypassed,
        kind,
        param_curves: props.dsp_param_curves.clone(),
    })
}

const MAX_BUS_GAIN_PATHS: usize = 256;

/// Recursively resolves all dry and pre/post-fader `SEFF` -> `RBUS` gain paths from `bus_guid`
/// to the event master bus (`MBUS`), collapsing identical multiband-EQ fan-out clones to unity.
fn collect_bus_gain_paths(
    bus_guid: FmodGuid,
    buses: &HashMap<FmodGuid, RawBus>,
    seffs: &HashMap<FmodGuid, RawSeff>,
    acc_db: f32,
    acc_curves: &[FmodBoundCurve],
    visited: &mut Vec<FmodGuid>,
    out: &mut Vec<FmodGainPath>,
) {
    if out.len() >= MAX_BUS_GAIN_PATHS || visited.len() >= 6 || visited.contains(&bus_guid) {
        return;
    }
    let Some(bus) = buses.get(&bus_guid) else {
        out.push(FmodGainPath {
            base_volume_db: acc_db,
            volume_db_curves: acc_curves.to_vec(),
        });
        return;
    };
    visited.push(bus_guid);

    // 1. Pre-fader send effects (`a1` in `BUS `, bypasses this bus's own fader!).
    for eff_g in &bus.pre_effects {
        if out.len() >= MAX_BUS_GAIN_PATHS {
            break;
        }
        if let Some(seff) = seffs.get(eff_g) {
            let eff_level_db = effective_automated_db(seff.level_db, &seff.props.volume_db_curves);
            if eff_level_db > -79.5 || !seff.props.volume_db_curves.is_empty() {
                let mut next_curves = acc_curves.to_vec();
                next_curves.extend(seff.props.volume_db_curves.iter().cloned());
                collect_bus_gain_paths(
                    seff.target_rbus,
                    buses,
                    seffs,
                    acc_db + eff_level_db,
                    &next_curves,
                    visited,
                    out,
                );
            }
        }
    }

    // 2. Dry fader path + post-fader send effects (`a2` in `BUS `).
    let eff_bus_db = effective_automated_db(bus.volume_db, &bus.props.volume_db_curves);
    if (eff_bus_db > -79.5 || !bus.props.volume_db_curves.is_empty())
        && out.len() < MAX_BUS_GAIN_PATHS
    {
        let dry_db = acc_db + eff_bus_db;
        let mut dry_curves = acc_curves.to_vec();
        dry_curves.extend(bus.props.volume_db_curves.iter().cloned());

        out.push(FmodGainPath {
            base_volume_db: dry_db,
            volume_db_curves: dry_curves.clone(),
        });

        for eff_g in &bus.post_effects {
            if out.len() >= MAX_BUS_GAIN_PATHS {
                break;
            }
            if let Some(seff) = seffs.get(eff_g) {
                let eff_level_db =
                    effective_automated_db(seff.level_db, &seff.props.volume_db_curves);
                if eff_level_db > -79.5 || !seff.props.volume_db_curves.is_empty() {
                    let mut post_curves = dry_curves.clone();
                    post_curves.extend(seff.props.volume_db_curves.iter().cloned());
                    collect_bus_gain_paths(
                        seff.target_rbus,
                        buses,
                        seffs,
                        dry_db + eff_level_db,
                        &post_curves,
                        visited,
                        out,
                    );
                }
            }
        }
    }

    visited.pop();
}

fn maps_equivalent(a: Option<&FmodMap>, b: Option<&FmodMap>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(ma), Some(mb)) => {
            ma.points.len() == mb.points.len()
                && ma
                    .points
                    .iter()
                    .zip(mb.points.iter())
                    .all(|((ax, ay), (bx, by))| (ax - bx).abs() < 1e-3 && (ay - by).abs() < 1e-3)
        }
        _ => false,
    }
}

/// Deduplicates truly identical parallel gain paths (such as 6-band multiband EQ splits whose bands
/// recombine to unity gain at the downstream return bus), preserving distinct curve shapes, point
/// types, and transfer maps.
fn deduplicate_gain_paths(paths: Vec<FmodGainPath>) -> Vec<FmodGainPath> {
    let mut out: Vec<FmodGainPath> = Vec::with_capacity(paths.len());
    for p in paths {
        let dup = out.iter().any(|existing| {
            (existing.base_volume_db - p.base_volume_db).abs() < 1e-3
                && existing.volume_db_curves.len() == p.volume_db_curves.len()
                && existing
                    .volume_db_curves
                    .iter()
                    .zip(p.volume_db_curves.iter())
                    .all(|(a, b)| {
                        a.param_name == b.param_name
                            && maps_equivalent(a.map.as_ref(), b.map.as_ref())
                            && a.curve.points.len() == b.curve.points.len()
                            && a.curve.points.iter().zip(b.curve.points.iter()).all(
                                |(pa, pb)| {
                                    (pa.x - pb.x).abs() < 1e-3
                                        && (pa.y - pb.y).abs() < 1e-3
                                        && (pa.shape - pb.shape).abs() < 1e-3
                                        && pa.point_type == pb.point_type
                                },
                            )
                    })
        });
        if !dup {
            out.push(p);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn build_layer_instrument(
    samples: Vec<FmodSampleRef>,
    is_playlist: bool,
    range_gates: Vec<(String, f32, f32)>,
    inst: &RawInst,
    inst_props: &ParsedProps,
    output_gbus: FmodGuid,
    buses: &HashMap<FmodGuid, RawBus>,
    seffs: &HashMap<FmodGuid, RawSeff>,
    mbus: Option<&RawBus>,
    mixer_bus_volume_db: f32,
    mixer_bus_volume_curves: &[FmodBoundCurve],
    mixer_bus_pitch_semitones: f32,
    mixer_bus_pitch_curves: &[FmodBoundCurve],
) -> FmodLayerInstrument {
    // Per `fmodstudio.dll!0x180017b40..0x180017e4f` (`A1-O1-2`, `A1-R1-1`, `A3b-O7-3`): automated
    // `PROP pid=0` (Volume) and `PROP pid=1` (Pitch) curves replace static `INST`/`GBUS`/`MBUS`/`IBUS`
    // knobs with `0.0 + sum(curves)`.
    let mut base_volume_db =
        effective_automated_db(inst.volume_db, &inst_props.volume_db_curves) + mixer_bus_volume_db;
    let mut base_pitch_semitones =
        effective_automated_pitch(inst.pitch_semitones, &inst_props.pitch_semitone_curves)
            + mixer_bus_pitch_semitones;
    let fade_curves = inst_props.fade_curves.clone();
    let mut volume_db_curves = inst_props.volume_db_curves.clone();
    volume_db_curves.extend(mixer_bus_volume_curves.iter().cloned());
    let mut pitch_semitone_curves = inst_props.pitch_semitone_curves.clone();
    pitch_semitone_curves.extend(mixer_bus_pitch_curves.iter().cloned());

    if let Some(gb) = buses.get(&output_gbus) {
        base_pitch_semitones +=
            effective_automated_pitch(gb.pitch_semitones, &gb.props.pitch_semitone_curves);
        pitch_semitone_curves.extend(gb.props.pitch_semitone_curves.iter().cloned());
    }
    if let Some(mb) = mbus {
        base_volume_db += effective_automated_db(mb.volume_db, &mb.props.volume_db_curves);
        base_pitch_semitones +=
            effective_automated_pitch(mb.pitch_semitones, &mb.props.pitch_semitone_curves);
        volume_db_curves.extend(mb.props.volume_db_curves.iter().cloned());
        pitch_semitone_curves.extend(mb.props.pitch_semitone_curves.iter().cloned());
    }

    let mut raw_paths = Vec::new();
    if output_gbus.is_zero() {
        raw_paths.push(FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: Vec::new(),
        });
    } else {
        let mut visited = Vec::with_capacity(6);
        collect_bus_gain_paths(
            output_gbus,
            buses,
            seffs,
            0.0,
            &[],
            &mut visited,
            &mut raw_paths,
        );
    }
    let gain_paths = deduplicate_gain_paths(raw_paths);

    FmodLayerInstrument {
        samples,
        is_playlist,
        range_gates,
        looping: inst.loop_count < 0,
        loop_count: inst.loop_count,
        base_volume_db,
        base_pitch_semitones,
        autopitch_param: inst.autopitch_param.clone(),
        autopitch_root: inst.autopitch_root,
        fade_curves,
        volume_db_curves,
        gain_paths,
        output_bus: output_gbus,
        has_authored_routing: !output_gbus.is_zero(),
        pitch_semitone_curves,
        probability_pct: inst.probability_pct,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curve_shape_equal_power_crossover_and_step() {
        // Exact `fmodstudio.dll!0x1800e8fd0..0x1800e9146` (`A3b-O4-3`):
        // Equal-power fade-in (-0.25) and fade-out (+0.25) meet at `0.70455` (`-3.04 dB`).
        let fade_in = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 6500.0, y: 0.0, shape: -0.25, point_type: 0 },
                FmodCurvePoint { x: 7200.0, y: 1.0, shape: 0.0, point_type: 0 },
            ],
        };
        let fade_out = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 6500.0, y: 1.0, shape: 0.25, point_type: 0 },
                FmodCurvePoint { x: 7200.0, y: 0.0, shape: 0.0, point_type: 0 },
            ],
        };
        let mid_in = fade_in.eval(6850.0);
        let mid_out = fade_out.eval(6850.0);
        assert!((mid_in - 0.704_55).abs() < 1e-4, "mid_in={mid_in}");
        assert!((mid_out - 0.704_55).abs() < 1e-4, "mid_out={mid_out}");
        assert!((mid_in * mid_in + mid_out * mid_out - 1.0).abs() < 0.02);

        // Discriminate `A3b-O4-3` exact exponential (`pt=0`), `p = 1 + 2s` (`pt=1, s>0`), and
        // cubic S-curve blend (`pt=1, s<0`) against old power-law approximations!
        assert!((apply_fmod_curve_shape(0.5, 1.0, 0) - 0.030_002).abs() < 1e-4);
        assert!((apply_fmod_curve_shape(0.1, -1.0, 0) - 0.501_528).abs() < 1e-4);
        assert!((apply_fmod_curve_shape(0.25, 1.0, 1) - 0.062_5).abs() < 1e-5);
        assert!((apply_fmod_curve_shape(0.25, -0.5, 1) - 0.343_75).abs() < 1e-5);
        assert!((apply_fmod_curve_shape(0.5, 0.004, 0) - 0.5).abs() < 1e-6);

        // Duplicate x vertical step does not divide by zero.
        let step = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1.4, y: 0.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1.4, y: -42.0, shape: 0.0, point_type: 0 },
            ],
        };
        assert!((step.eval(1.0) - 0.0).abs() < 1e-4);
        assert!((step.eval(1.4) - (-42.0)).abs() < 1e-4);
        assert!((step.eval(2.0) - (-42.0)).abs() < 1e-4);
    }

    #[test]
    fn zero_stride_fixed_array_rejected_and_gain_path_dedup_checks_full_curve_semantics() {
        // Non-empty fixed array with stride=0 must be rejected instead of materializing `cnt` items.
        // varint(cnt=100) encoded as (100 << 1) | 1 = 201 = 0x00c9, stride = 0x0000
        let zero_stride = [0xc9u8, 0x00, 0x00, 0x00];
        assert!(read_packed_fixed_array(&zero_stride, 0).is_none());

        // Equal knot (x, y) coordinates with different curve shape, point_type, or transfer map
        // must NOT be collapsed by `deduplicate_gain_paths`.
        let make_path = |shape: f32, point_type: u32, map: Option<FmodMap>| FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 1000.0, y: -20.0, shape, point_type },
                        FmodCurvePoint { x: 5000.0, y: 0.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map,
            }],
        };
        let p_linear = make_path(0.0, 0, None);
        let p_shaped = make_path(0.75, 0, None);
        let p_scurve = make_path(0.75, 1, None);
        let p_mapped = make_path(
            0.0,
            0,
            Some(FmodMap {
                points: vec![(-20.0, -40.0), (0.0, 0.0)],
            }),
        );
        let p_dup = make_path(0.0, 0, None);
        let deduped = deduplicate_gain_paths(vec![p_linear, p_shaped, p_scurve, p_mapped, p_dup]);
        assert_eq!(deduped.len(), 4, "distinct curve shapes/types/maps must be preserved while true duplicate collapses");
    }

    #[test]
    fn interior_duplicate_knot_steps_and_three_eq_slope_roundtrip() {
        let curve = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 2.0, y: 1.0, shape: 0.0, point_type: 0 },
            ],
        };
        assert!((curve.eval(0.5) - 0.0).abs() < 1e-5);
        assert!((curve.eval(1.0 - 1e-4) - 0.0).abs() < 1e-3);
        assert!((curve.eval(1.0) - 1.0).abs() < 1e-5, "interior step at x=1.0 must take upper value");
        assert!((curve.eval(1.0 + 1e-4) - 1.0).abs() < 1e-3);
        assert!((curve.eval(1.5) - 1.0).abs() < 1e-5);
        assert!(curve.eval(f32::NAN).is_finite());

        let map = FmodMap {
            points: vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0)],
        };
        assert!((map.eval(0.5) - 0.0).abs() < 1e-5);
        assert!((map.eval(1.0 - 1e-4) - 0.0).abs() < 1e-3);
        assert!((map.eval(1.0) - 1.0).abs() < 1e-5, "FmodMap interior step at x=1.0 must take upper value");
        assert!((map.eval(1.0 + 1e-4) - 1.0).abs() < 1e-3);
        assert!((map.eval(1.5) - 1.0).abs() < 1e-5);
        assert!(map.eval(f32::NAN).is_finite());

        assert_eq!(ThreeEqSlope::from_raw(0), ThreeEqSlope::Slope12Db);
        assert_eq!(ThreeEqSlope::from_raw(1), ThreeEqSlope::Slope24Db);
        assert_eq!(ThreeEqSlope::from_raw(2), ThreeEqSlope::Slope48Db);
        assert_eq!(parse_slot_hint("slot-6"), Some(6));
        assert_eq!(parse_slot_hint("Car03"), Some(3));
        assert_eq!(parse_slot_hint("Subaru Impreza"), None);

        // Sol R6 #4a: Vertical `0 -> 1` step NEVER reaches a transfer-map peak at `0.5`!
        let stepped_mapped = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![(0.0, -80.0), (0.5, 0.0), (1.0, -80.0)],
            }),
        };
        assert!(
            (stepped_mapped.max_in_range(0.0, 1500.0) - (-80.0)).abs() < 1e-4,
            "stepped 0->1 curve must NOT include unreachable map peak at 0.5, got {}",
            stepped_mapped.max_in_range(0.0, 1500.0)
        );

        // Positive control: continuous `0 -> 1` ramp DOES reach the map peak at `0.5` (`0 dB`)!
        let continuous_mapped = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![(0.0, -80.0), (0.5, 0.0), (1.0, -80.0)],
            }),
        };
        assert!(
            continuous_mapped.max_in_range(0.0, 1500.0).abs() < 1e-3,
            "continuous 0->1 ramp must find map peak 0.0 dB at raw=0.5, got {}",
            continuous_mapped.max_in_range(0.0, 1500.0)
        );

        // Sol R6 #5: Narrow ramp `(0.99995, -80) -> (1.0, 0)` before vertical step `(1.0, -80)`
        // MUST report its reachable left-limit near `0 dB` (NOT `-80 dB`!).
        let narrow_ramp = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 0.99995, y: -80.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: -80.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let nr_max = narrow_ramp.max_in_range(0.0, 1500.0);
        assert!(
            nr_max > -0.5,
            "narrow ramp left-limit before vertical step must be near 0 dB, got {nr_max}"
        );

        // Continuous ramp + narrow ramp-to-step INSIDE FmodMap at `0.5`!
        let mapped_narrow_step = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![
                    (0.0, -80.0),
                    (0.49995, -80.0),
                    (0.5, 0.0),
                    (0.5, -80.0),
                    (1.0, -80.0),
                ],
            }),
        };
        assert!(
            mapped_narrow_step.max_in_range(0.0, 1500.0) > -0.5,
            "narrow ramp-to-step inside FmodMap must be detected, got {}",
            mapped_narrow_step.max_in_range(0.0, 1500.0)
        );

        // Sol R7 #3: Shaped `0 -> 1` curve rounds to `1.0` on a plateau before its final knot,
        // while `FmodMap` ramps up right below `1.0` and steps down at `1.0`!
        let shaped_plateau_step = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: -1.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![
                    (0.0, -80.0),
                    (0.999_9, -80.0),
                    (1.0, 0.0),
                    (1.0, -80.0),
                ],
            }),
        };
        assert!(
            shaped_plateau_step.max_in_range(0.0, 1500.0) > -0.1,
            "R7 #3 shaped curve rounding to 1.0 early must detect map step at mx == ymax, got {}",
            shaped_plateau_step.max_in_range(0.0, 1500.0)
        );
        // Even an ultra-narrow 17-ULP ramp `(0.999_999, -80) -> (1.0, 0)` hits exact `-80/17 = -4.706 dB`!
        let shaped_ultra_narrow = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: shaped_plateau_step.curve.clone(),
            map: Some(FmodMap {
                points: vec![
                    (0.0, -80.0),
                    (0.999_999, -80.0),
                    (1.0, 0.0),
                    (1.0, -80.0),
                ],
            }),
        };
        assert!(
            (shaped_ultra_narrow.max_in_range(0.0, 1500.0) - (-4.705_88)).abs() < 0.05,
            "17-ULP map ramp before plateau must hit exact -4.706 dB maximum, got {}",
            shaped_ultra_narrow.max_in_range(0.0, 1500.0)
        );
        // Symmetric `mx == ymin` plateau case (convex `shape = +1.0` rounding to `0.0` near x = 0):
        let shaped_ymin_step = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 0.0, shape: 1.0, point_type: 0 },
                    FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![
                    (0.0, -80.0),
                    (0.0, 0.0),
                    (1e-6, -80.0),
                    (1.0, -80.0),
                ],
            }),
        };
        assert!(
            shaped_ymin_step.max_in_range(0.0, 1500.0) > -1.0,
            "symmetric mx == ymin plateau must detect map peak just above 0.0, got {}",
            shaped_ymin_step.max_in_range(0.0, 1500.0)
        );

        // Sol R8 #4: Unsorted 9-knot curve and map MUST match the 8-knot sequential scan (`0.0` at `x=3.0`)!
        let unsorted_pts = [
            (0.0f32, 0.0f32),
            (4.0, 0.0),
            (2.0, 1.0),
            (6.0, 1.0),
            (7.0, 1.0),
            (8.0, 1.0),
            (9.0, 1.0),
            (10.0, 1.0),
            (11.0, 1.0),
        ];
        let unsorted_curve = FmodCurve {
            points: unsorted_pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint { x, y, shape: 0.0, point_type: 0 })
                .collect(),
        };
        let unsorted_map = FmodMap {
            points: unsorted_pts.to_vec(),
        };
        assert!(!unsorted_curve.is_sorted_x());
        assert!(!unsorted_map.is_sorted_x());
        assert_eq!(unsorted_curve.eval(3.0), 0.0);
        assert_eq!(unsorted_map.eval(3.0), 0.0);

        // Sol R9 `SORTED_KNOT`: sequential `eval` and binary-search `eval_sorted` MUST agree
        // bit-for-bit with exact authored knot values (avoiding `p0.y + (p1.y - p0.y)` drift!).
        let knot_curve = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: next_down_f32(0.25), shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 2.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(FmodMap {
                points: vec![(0.0, -80.0), (0.25, -80.0), (0.25, 0.0), (1.0, 0.0)],
            }),
        };
        assert_eq!(knot_curve.curve.eval(1.0), next_down_f32(0.25));
        assert_eq!(knot_curve.curve.eval_sorted(1.0), next_down_f32(0.25));
        assert_eq!(knot_curve.eval(1.0), -80.0);
        assert_eq!(knot_curve.max_in_range(1.0, 1.0), -80.0);
    }

    #[test]
    fn fmod_convolution_ir_blob_validation_and_57_bank_corpus() {
        // 1. Reject empty, truncated, invalid channel counts, and >16 MiB before allocation.
        assert!(FmodConvolutionIr::parse_data_blob(&[]).is_none());
        assert!(FmodConvolutionIr::parse_data_blob(&[0, 0, 1, 2]).is_none()); // ch=0
        assert!(FmodConvolutionIr::parse_data_blob(&[17, 0, 1, 2]).is_none()); // ch=17
        assert!(FmodConvolutionIr::parse_data_blob(&[0xFF, 0xFF, 1, 2]).is_none()); // ch=-1
        let mut valid_blob = Vec::new();
        valid_blob.extend_from_slice(&2i16.to_le_bytes());
        for s in [1000i16, -2000, 3000, -4000] {
            valid_blob.extend_from_slice(&s.to_le_bytes());
        }
        let parsed = FmodConvolutionIr::parse_data_blob(&valid_blob).expect("valid 2ch IR");
        assert_eq!(parsed.channels, 2);
        assert_eq!(parsed.frame_count(), 2);
        assert_eq!(parsed.pcm_i16, vec![1000, -2000, 3000, -4000]);

        // 2. Corpus check across all 57 shipped RSF `AudioFMOD/*.bank` files.
        let bank_dir =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/AudioFMOD");
        if !bank_dir.exists() {
            return;
        }
        let mut banks: Vec<PathBuf> = fs::read_dir(&bank_dir)
            .expect("read AudioFMOD dir")
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| {
                let s = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
                s.ends_with(".bank") && !s.ends_with(".strings.bank")
            })
            .collect();
        banks.sort();
        assert_eq!(banks.len(), 57, "expected 57 shipped AudioFMOD banks");

        let mut banks_with_conv = 0usize;
        let mut unique_guids: std::collections::HashSet<(String, FmodGuid)> =
            std::collections::HashSet::new();
        let mut total_conv = 0usize;
        let mut non_empty_ir = 0usize;
        let mut empty_ir = 0usize;
        let mut linked_count = 0usize;
        let mut with_wet_curves = 0usize;

        for bank_path in &banks {
            let bank_name = bank_path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_string();
            let strings_path = bank_path.with_file_name(format!("{bank_name}.strings.bank"));
            if !strings_path.exists() {
                continue;
            }
            let bank_bytes = fs::read(bank_path).expect("read .bank");
            let strings_bytes = fs::read(&strings_path).expect("read .strings.bank");
            let proj = FmodStudioProject::parse(&bank_bytes, Some(&strings_bytes))
                .expect("parse FMOD studio project");

            let mut bank_has_conv = false;
            for ev in proj.events.values() {
                let all_effs = ev
                    .master_pre_effects
                    .iter()
                    .chain(&ev.master_post_effects)
                    .chain(
                        ev.track_buses
                            .iter()
                            .chain(&ev.return_buses)
                            .flat_map(|b| b.pre_effects.iter().chain(&b.post_effects)),
                    );
                for eff in all_effs {
                    if let FmodDspEffectKind::ConvolutionReverb {
                        ir_bytes_len,
                        ir,
                        linked,
                        wet_db_curves,
                        ..
                    } = &eff.kind
                        && unique_guids.insert((bank_name.clone(), eff.guid))
                    {
                        bank_has_conv = true;
                        total_conv += 1;
                        if let Some(ir_data) = ir {
                            non_empty_ir += 1;
                            assert!(*ir_bytes_len > 0);
                            assert!(ir_data.frame_count() > 0);
                            assert!(matches!(ir_data.channels, 1 | 2 | 8));
                        } else {
                            empty_ir += 1;
                            assert_eq!(*ir_bytes_len, 0);
                        }
                        if *linked {
                            linked_count += 1;
                        }
                        if !wet_db_curves.is_empty() {
                            with_wet_curves += 1;
                        }
                    }
                }
            }
            if bank_has_conv {
                banks_with_conv += 1;
            }
        }
        assert!(
            banks_with_conv >= 49,
            "expected >=49 banks with referenced ConvolutionReverb, got {banks_with_conv}"
        );
        assert!(
            total_conv >= 74,
            "expected >=74 referenced ConvolutionReverb effects across 57 banks, got {total_conv}"
        );
        assert!(
            non_empty_ir >= 73,
            "expected >=73 non-empty IRs across 57 banks, got {non_empty_ir}"
        );
        assert_eq!(linked_count, total_conv, "all shipped instances have linked=true");
        assert!(
            with_wet_curves >= 38,
            "expected >=38 instances with BEFF/LIST[PRPS] pid=1001 wet_db_curves, got {with_wet_curves}"
        );
        // Spot-check empty-IR count (2 referenced + 1 unreferenced GBUS in Peugeot_208_Rally4).
        assert!(empty_ir >= 2, "expected empty DATA IR bypass instances, got {empty_ir}");
    }

    #[test]
    fn stage1b2_m3_audiofmod_ini_bool_and_quoted_values() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_stage1b2_m3_fmod_{}",
            std::process::id()
        ));
        let fmod_dir = tmp.join("AudioFMOD");
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&fmod_dir).expect("mkdir AudioFMOD");
        fs::write(fmod_dir.join("test_car.bank"), b"RIFF0000").expect("write dummy bank");

        for disabled in ["no", "off", "2", "", "\"false\"", "\"0\""] {
            fs::write(
                fmod_dir.join("AudioFMOD.ini"),
                format!("[Settings]\nenableFMOD = {disabled}\n[Car00]\nbankName = test_car\n"),
            )
            .expect("write ini");
            assert!(
                resolve_fmod_bank_for_car_slot(&tmp, Some(0), "Car00", None).is_none(),
                "enableFMOD={disabled} must disable FMOD per NGP!0x1006dd10"
            );
        }

        fs::write(
            fmod_dir.join("AudioFMOD.ini"),
            "[Settings]\nenableFMOD = \"true\"\n[Car00]\nbankName = \"test_car\"\nmasterVolume = \"0.5\"\n",
        )
        .expect("write quoted true ini");
        let resolved = resolve_fmod_bank_for_car_slot(&tmp, Some(0), "Car00", None)
            .expect("quoted true must enable FMOD");
        assert!(
            (resolved.master_volume - 0.5).abs() < 1e-6,
            "quoted masterVolume=\"0.5\" must parse as 0.5, got {}",
            resolved.master_volume
        );

        fs::write(
            fmod_dir.join("AudioFMOD.ini"),
            "[Settings]\nenableFMOD = \"1\"\n[Car00]\nbankName = test_car\n",
        )
        .expect("write quoted 1 ini");
        assert!(
            resolve_fmod_bank_for_car_slot(&tmp, Some(0), "Car00", None).is_some(),
            "quoted 1 must enable FMOD per NGP!0x1006dd10 atoi == 1"
        );

        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_r1_a1_fmod_nested_muit_automated_seff_modulators_and_extra_prop_curves() {
        let fmod_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/AudioFMOD");
        if !fmod_dir.is_dir() {
            return;
        }
        // A1-O1-1: Escort_Cosworth_GrpA.bank nested MUIT inside event:/backfire_int resolves 7 WAIT samples.
        let escort_bank = fs::read(fmod_dir.join("Escort_Cosworth_GrpA.bank")).unwrap();
        let escort_str = fs::read(fmod_dir.join("Escort_Cosworth_GrpA.strings.bank")).unwrap();
        let escort = FmodStudioProject::parse(&escort_bank, Some(&escort_str)).unwrap();
        let bf_int = escort
            .event("event:/backfire_int")
            .expect("Escort_Cosworth_GrpA event:/backfire_int");
        assert!(
            bf_int.instruments.iter().any(|inst| inst.samples.len() == 7),
            "nested MUIT in Escort_Cosworth_GrpA event:/backfire_int must flatten all 7 WAIT samples"
        );

        // A1-O1-2: Ascona_400.bank automated -80 dB SEFFs must NOT be pruned or left at -80 dB base.
        let ascona_bank = fs::read(fmod_dir.join("Ascona_400.bank")).unwrap();
        let ascona_str = fs::read(fmod_dir.join("Ascona_400.strings.bank")).unwrap();
        let ascona = FmodStudioProject::parse(&ascona_bank, Some(&ascona_str)).unwrap();
        let mut automated_sends_zero_base = 0usize;
        for ev in ascona.events.values() {
            for bus in ev.track_buses.iter().chain(&ev.return_buses) {
                for s in bus.pre_sends.iter().chain(&bus.post_sends) {
                    if !s.volume_db_curves.is_empty() {
                        assert!(
                            s.level_db.abs() < 1e-4,
                            "automated SEFF must use 0.0 base per fmodstudio.dll!0x180017b40, got {}",
                            s.level_db
                        );
                        automated_sends_zero_base += 1;
                    }
                }
            }
        }
        assert!(
            automated_sends_zero_base >= 21,
            "expected >=21 automated sends in Ascona_400, got {automated_sends_zero_base}"
        );

        // A1-O1-3 & A1-O1-4: MODB modulators parsed across Ascona_400 + Impreza_GC8_555 (with MODU pid=23/27 curves)
        // and Citroen_C2_S1600 (EVNT pid=10 Cone Angle curve) + 208_R2 (WAIT pid=11 curve).
        assert!(
            !ascona.modulators.is_empty(),
            "Ascona_400.bank must parse MODB modulators"
        );
        assert!(
            ascona.event_modulators.values().map(Vec::len).sum::<usize>() > 0,
            "Ascona_400.bank must bind PROP a2 modulators to events"
        );
        let imp_bank = fs::read(fmod_dir.join("Impreza_GC8_555.bank")).unwrap();
        let imp_str = fs::read(fmod_dir.join("Impreza_GC8_555.strings.bank")).unwrap();
        let imp = FmodStudioProject::parse(&imp_bank, Some(&imp_str)).unwrap();
        let modu_param_curves: usize = imp.modulators.values().map(|m| m.param_curves.len()).sum();
        assert!(
            modu_param_curves >= 30,
            "expected >=30 MODU pid=23/27 curves in Impreza_GC8_555, got {modu_param_curves}"
        );

        let c2_bank = fs::read(fmod_dir.join("Citroen_C2_S1600.bank")).unwrap();
        let c2_str = fs::read(fmod_dir.join("Citroen_C2_S1600.strings.bank")).unwrap();
        let c2 = FmodStudioProject::parse(&c2_bank, Some(&c2_str)).unwrap();
        let c2_evnt_pid10 = c2
            .event_extra_prop_curves
            .get("event:/engine_ext")
            .is_some_and(|v| v.iter().any(|c| c.instrument_index.is_none() && c.property_id == 10));
        assert!(c2_evnt_pid10, "Citroen_C2_S1600 event:/engine_ext must retain EVNT pid=10 curve");

        let r2_bank = fs::read(fmod_dir.join("208_R2.bank")).unwrap();
        let r2_str = fs::read(fmod_dir.join("208_R2.strings.bank")).unwrap();
        let r2 = FmodStudioProject::parse(&r2_bank, Some(&r2_str)).unwrap();
        let r2_pid11 = r2
            .event_extra_prop_curves
            .values()
            .flatten()
            .any(|c| c.instrument_index.is_some() && c.property_id == 11);
        assert!(r2_pid11, "208_R2 must retain WAIT pid=11 start-offset curves");

        // A1-R1-1 (`fmodstudio.dll!0x180017b40`): automated `MBUS` and `MUIT` properties replace
        // static `volume_db` with `0.0 + sum(curves)` instead of double-counting static trims.
        // In `Ascona_400.bank` `event:/engine_ext`, `MBUS` has static `+7.0 dB` AND a volume curve;
        // every layer with `inst.volume_db == 0` must therefore have `base_volume_db <= 0.5` (not `+7 dB`).
        let ascona_ext = ascona.event("event:/engine_ext").expect("Ascona_400 engine_ext");
        assert!(
            ascona_ext
                .instruments
                .iter()
                .all(|inst| inst.base_volume_db < 6.0),
            "A1-R1-1: automated MBUS +7 dB static knob on Ascona_400 engine_ext must be replaced by 0.0, got {:?}",
            ascona_ext
                .instruments
                .iter()
                .map(|i| i.base_volume_db)
                .collect::<Vec<_>>()
        );
        let i20_bank = fs::read(fmod_dir.join("i20_WRC_2021.bank")).unwrap();
        let i20_str = fs::read(fmod_dir.join("i20_WRC_2021.strings.bank")).unwrap();
        let i20 = FmodStudioProject::parse(&i20_bank, Some(&i20_str)).unwrap();
        let i20_ext = i20.event("event:/engine_ext").expect("i20_WRC_2021 engine_ext");
        let i20_muit = i20_ext
            .instruments
            .iter()
            .find(|i| i.is_playlist && !i.volume_db_curves.is_empty())
            .expect("i20_WRC_2021 automated MUIT");
        // `i20_WRC_2021` `event:/engine_ext` has ancestor `IBUS` trim `-16.0 dB`, automated `MBUS`
        // (`+4 dB` static knob), and automated `MUIT` (`-3 dB` static knob): replacing both automated
        // static values with `0.0` yields `-16.0 dB` (pre-fix double-counted `+4 - 3 => -15.0 dB`).
        assert!(
            (i20_muit.base_volume_db - (-16.0)).abs() < 1e-3,
            "A1-R1-1: automated MUIT + MBUS on i20_WRC_2021 must resolve to ancestor IBUS -16.0 dB (not -15.0 dB), got {}",
            i20_muit.base_volume_db
        );

        // A1-R1-2: child `WAIT` modulators inside `MUIT` playlists must be bound with `sample_index: Some(_)`.
        let skoda_bank = fs::read(fmod_dir.join("Skoda_130_LR.bank")).unwrap();
        let skoda_str = fs::read(fmod_dir.join("Skoda_130_LR.strings.bank")).unwrap();
        let skoda = FmodStudioProject::parse(&skoda_bank, Some(&skoda_str)).unwrap();
        let skoda_tx_child_ahdsr = skoda
            .event_modulators
            .get("event:/transmission")
            .map_or(0, |v| {
                v.iter()
                    .filter(|b| {
                        b.instrument_index.is_some()
                            && b.sample_index.is_some()
                            && matches!(b.modulator.kind, FmodModulatorKind::Ahdsr { .. })
                    })
                    .count()
            });
        assert!(
            skoda_tx_child_ahdsr >= 2,
            "A1-R1-2: Skoda_130_LR event:/transmission must preserve child WAIT AHDSR modulators inside MUIT (got {skoda_tx_child_ahdsr})"
        );

        let aston_bank = fs::read(fmod_dir.join("Aston_Vantage_RGT.bank")).unwrap();
        let aston_str = fs::read(fmod_dir.join("Aston_Vantage_RGT.strings.bank")).unwrap();
        let aston = FmodStudioProject::parse(&aston_bank, Some(&aston_str)).unwrap();
        let aston_ext_child_rand = aston
            .event_modulators
            .get("event:/engine_ext")
            .map_or(0, |v| {
                v.iter()
                    .filter(|b| {
                        b.instrument_index.is_some()
                            && b.sample_index.is_some()
                            && b.property_id == 11
                            && matches!(b.modulator.kind, FmodModulatorKind::Randomizer { .. })
                    })
                    .count()
            });
        assert!(
            aston_ext_child_rand >= 2,
            "A1-R1-2: Aston_Vantage_RGT event:/engine_ext must preserve child WAIT pid=11 Randomizer modulators inside MUIT (got {aston_ext_child_rand})"
        );
    }

    #[test]
    fn outer_r2_a3_befb27_pan_and_prmb_seek_speeds() {
        let fmod_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game/AudioFMOD");
        if !fmod_dir.is_dir() {
            return;
        }
        let bank = fs::read(fmod_dir.join("Aston_Vantage_RGT.bank")).unwrap();
        let strings = fs::read(fmod_dir.join("Aston_Vantage_RGT.strings.bank")).unwrap();
        let proj = FmodStudioProject::parse(&bank, Some(&strings)).unwrap();

        let mut pan_count = 0usize;
        let mut other_27 = 0usize;
        let mut found_aston_user_pan = false;
        for eff in proj.bus_effects.values() {
            match eff.kind {
                FmodDspEffectKind::Pan {
                    rolloff,
                    min_distance,
                    max_distance,
                    extent_mode,
                    min_extent,
                    pan_blend,
                    ..
                } => {
                    pan_count += 1;
                    assert!((0..=4).contains(&rolloff), "invalid Pan rolloff {rolloff}");
                    assert!(min_distance >= 0.0 && max_distance >= min_distance);
                    assert!((0.0..=1.0).contains(&pan_blend));
                    if rolloff == 2
                        && extent_mode == 1
                        && (min_extent - 120.0).abs() < 1e-3
                        && (pan_blend - 0.675).abs() < 1e-3
                    {
                        found_aston_user_pan = true;
                    }
                }
                FmodDspEffectKind::Other { dsp_type: 27 } => other_27 += 1,
                _ => {}
            }
        }
        assert!(pan_count > 0, "A3-O2-1: bank must decode BEFB 27 Pan effects");
        assert_eq!(other_27, 0, "A3-O2-1: no dsp_type 27 may remain in Other");
        assert!(
            found_aston_user_pan,
            "TOS-4: Aston_Vantage_RGT.bank must decode BEFB 27 User-extent Pan (rolloff=2, extent_mode=1, min_extent=120, pan_blend=0.675)"
        );
        // TOS-4: `rpms` in `Aston_Vantage_RGT.bank` has `flags=0` (`flags & 4 == 0`) with stale
        // nonzero bytes at `tail+20`; gating on `flags & 4` must decode `(0.0, 0.0)` so no `"rpms"`
        // entry leaks into `ev.param_seek_speeds`.
        assert!(
            proj.events.values().any(|ev| {
                ev.instruments
                    .iter()
                    .any(|i| i.range_gates.iter().any(|(n, _, _)| n.eq_ignore_ascii_case("rpms")))
            }),
            "Aston_Vantage_RGT.bank must contain rpms parameter sheets"
        );
        let rpms_seeks: Vec<(f32, f32)> = proj
            .events
            .values()
            .flat_map(|ev| ev.param_seek_speeds.iter())
            .filter(|(n, _, _)| n.eq_ignore_ascii_case("rpms"))
            .map(|(_, up, dn)| (*up, *dn))
            .collect();
        assert!(
            rpms_seeks.is_empty(),
            "TOS-4: flags&4==0 rpms must decode (0.0, 0.0) without leaking stale tail+20 into param_seek_speeds, got {rpms_seeks:?}"
        );
        // TOS-4: `126p_Grp2.bank` `throttle` (`flags & 4 != 0`) must decode asymmetric `(3.6, 0.0)`.
        let bank_126p = fs::read(fmod_dir.join("126p_Grp2.bank")).unwrap();
        let strings_126p = fs::read(fmod_dir.join("126p_Grp2.strings.bank")).unwrap();
        let proj_126p = FmodStudioProject::parse(&bank_126p, Some(&strings_126p)).unwrap();
        assert!(
            proj_126p.events.values().any(|ev| {
                ev.param_seek_speeds.iter().any(|(n, up, dn)| {
                    n.eq_ignore_ascii_case("throttle") && (*up - 3.6).abs() < 1e-3 && dn.abs() < 1e-6
                })
            }),
            "TOS-4: 126p_Grp2.bank must decode asymmetric flags&4 throttle seek (3.6, 0.0)"
        );

        // Verify PRMB flags/seekSpeed/seekSpeedDescending decoding across all shipped banks.
        let mut found_nonzero_seek = false;
        let mut found_asymmetric = false;
        for entry in fs::read_dir(&fmod_dir).unwrap().flatten() {
            let p = entry.path();
            if !p.file_name().and_then(|s| s.to_str()).is_some_and(|n| {
                n.ends_with(".bank") && !n.ends_with(".strings.bank") && !n.starts_with("Master")
            }) {
                continue;
            }
            let bytes = fs::read(&p).unwrap();
            let sp = p.with_file_name(
                p.file_name()
                    .unwrap()
                    .to_str()
                    .unwrap()
                    .replace(".bank", ".strings.bank"),
            );
            let sbytes = fs::read(&sp).ok();
            let Ok(pr) = FmodStudioProject::parse(&bytes, sbytes.as_deref()) else {
                continue;
            };
            for ev in pr.events.values() {
                for (_, up, down) in &ev.param_seek_speeds {
                    if *up > 0.0 || *down > 0.0 {
                        found_nonzero_seek = true;
                        if (*up - *down).abs() > 1e-4 {
                            found_asymmetric = true;
                        }
                    }
                }
            }
        }
        assert!(found_nonzero_seek, "A3-O2-3: shipped banks must decode nonzero PRMB seekSpeed");
        assert!(found_asymmetric, "A3-O2-3: shipped banks must decode asymmetric flags&4 seekSpeedDescending");
    }

    #[test]
    fn a1_o4_1_2_and_a3b_o4_4_zero_weight_muit_zero_prob_inst_and_2d_pan_fields() {
        // A1-O4-2 (`parse_inst_chunk`): probability `0.0` and `-5.0` stay `0.0` (never promoted to `100.0`),
        // while `NaN` stays `100.0` and `50.0` stays `50.0`.
        let mut raw_inst = vec![0u8; 99];
        raw_inst[33..37].copy_from_slice(&0.0f32.to_le_bytes());
        let p0 = parse_inst_chunk(&raw_inst, &HashMap::new(), &HashMap::new()).unwrap();
        assert_eq!(p0.probability_pct, 0.0, "A1-O4-2: INST+33 == 0.0 must stay 0.0%");
        raw_inst[33..37].copy_from_slice(&(-5.0f32).to_le_bytes());
        let pneg = parse_inst_chunk(&raw_inst, &HashMap::new(), &HashMap::new()).unwrap();
        assert_eq!(pneg.probability_pct, 0.0, "A1-O4-2: INST+33 < 0.0 must clamp to 0.0%");
        raw_inst[33..37].copy_from_slice(&f32::NAN.to_le_bytes());
        let pnan = parse_inst_chunk(&raw_inst, &HashMap::new(), &HashMap::new()).unwrap();
        assert_eq!(pnan.probability_pct, 100.0, "A1-O4-2: INST+33 == NaN must stay 100.0%");
        raw_inst[33..37].copy_from_slice(&42.5f32.to_le_bytes());
        let pmid = parse_inst_chunk(&raw_inst, &HashMap::new(), &HashMap::new()).unwrap();
        assert!((pmid.probability_pct - 42.5).abs() < 1e-5);

        // A1-O4-1 (`flatten_muit_playlist`) + A3b-O4-4 (`Pan` 2D fields) on shipped car banks:
        let fmod_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/AudioFMOD");
        if fmod_dir.join("Aston_Vantage_RGT.bank").is_file() {
            let bank = fs::read(fmod_dir.join("Aston_Vantage_RGT.bank")).unwrap();
            let strings = fs::read(fmod_dir.join("Aston_Vantage_RGT.strings.bank")).unwrap();
            let proj = FmodStudioProject::parse(&bank, Some(&strings)).unwrap();
            let eng_int = proj
                .events
                .values()
                .find(|ev| ev.path.eq_ignore_ascii_case("event:/engine_int"))
                .expect("Aston engine_int");
            assert!(
                eng_int.instruments.iter().any(|inst| {
                    inst.samples.iter().any(|s| s.weight == 0.0)
                        && inst.samples.iter().any(|s| s.weight > 10.0)
                }),
                "A1-O4-1: Aston_Vantage_RGT.bank event:/engine_int must preserve 0.0 MUIT playlist weights"
            );
        }
        if fmod_dir.join("306_maxi_B.bank").is_file() {
            let bank = fs::read(fmod_dir.join("306_maxi_B.bank")).unwrap();
            let strings = fs::read(fmod_dir.join("306_maxi_B.strings.bank")).unwrap();
            let proj = FmodStudioProject::parse(&bank, Some(&strings)).unwrap();
            assert!(
                proj.bus_effects.values().any(|eff| matches!(
                    eff.kind,
                    FmodDspEffectKind::Pan {
                        mode: 2,
                        surround_direction,
                        stereo_surround_mode: 1,
                        pan_blend,
                        ..
                    } if (surround_direction - 91.262).abs() < 0.2 && pan_blend == 0.0
                )),
                "A3b-O4-4: 306_maxi_B.bank must decode 2D Pan surround_direction (~+91.26 deg) with pan_blend=0"
            );
            assert!(
                proj.bus_effects.values().any(|eff| matches!(
                    eff.kind,
                    FmodDspEffectKind::Pan {
                        mode: 2,
                        surround_speaker_mode: 4,
                        enabled_speakers: 0xfcb,
                        stereo_surround_mode: 1,
                        pan_blend,
                        ..
                    } if pan_blend == 0.0
                )),
                "R1-A3b-1: 306_maxi_B.bank must decode pid 20 surround_speaker_mode=4 (Quad) & enabled_speakers=0xfcb"
            );
            assert!(
                proj.bus_effects.values().any(|eff| matches!(
                    eff.kind,
                    FmodDspEffectKind::Pan {
                        mode: 0,
                        pan_blend,
                        ..
                    } if pan_blend == 0.0
                )),
                "A3b-O4-4: 306_maxi_B.bank must decode 2D Mono Pan (mode=0) with pan_blend=0"
            );
        }

        // R1-A1-2: short Pan BEFF payload (< 7 params) defaults `stereo_surround_mode = 1` (Discrete),
        // and out-of-range `enabled_speakers` is clamped to `0..=0xFFF`.
        let mut befb = Vec::with_capacity(21);
        befb.extend_from_slice(&[0x55u8; 16]); // guid
        befb.extend_from_slice(&27u32.to_le_bytes()); // dsp_type = Pan
        befb.push(0u8); // bypassed = false
        let empty_props = ParsedProps::default();

        // 6-param PMEF (`pid 6` and `pid 9` omitted -> defaults `1` and `0xFFF`).
        let mut pmef_short = Vec::new();
        pmef_short.extend_from_slice(&6u32.to_le_bytes());
        for idx in 0..6u32 {
            if idx == 0 {
                pmef_short.extend_from_slice(&1u32.to_le_bytes()); // Int
                pmef_short.extend_from_slice(&2i32.to_le_bytes());
            } else {
                pmef_short.extend_from_slice(&0u32.to_le_bytes()); // Float
                pmef_short.extend_from_slice(&0.0f32.to_le_bytes());
            }
        }
        let eff_short =
            parse_beff_effect(&befb, &pmef_short, &empty_props).expect("short Pan BEFF parses");
        match eff_short.kind {
            FmodDspEffectKind::Pan {
                stereo_surround_mode,
                enabled_speakers,
                surround_speaker_mode,
                ..
            } => {
                assert_eq!(
                    stereo_surround_mode, 1,
                    "R1-A1-2: missing pid 6 must default to 1 (Discrete)"
                );
                assert_eq!(
                    enabled_speakers, 0xFFF,
                    "R1-A1-2: missing pid 9 must default to 0xFFF"
                );
                assert_eq!(surround_speaker_mode, 0);
            }
            other => panic!("expected Pan, got {other:?}"),
        }

        // 10-param PMEF with out-of-range `pid 9` (`0x1_FFFF` -> clamped `0xFFF`).
        let mut pmef_clamp = Vec::new();
        pmef_clamp.extend_from_slice(&10u32.to_le_bytes());
        for idx in 0..10u32 {
            match idx {
                0 | 6 | 9 => {
                    let val: i32 = match idx {
                        0 => 2,
                        6 => 1,
                        _ => 0x1_FFFF,
                    };
                    pmef_clamp.extend_from_slice(&1u32.to_le_bytes()); // Int
                    pmef_clamp.extend_from_slice(&val.to_le_bytes());
                }
                _ => {
                    pmef_clamp.extend_from_slice(&0u32.to_le_bytes()); // Float
                    pmef_clamp.extend_from_slice(&0.0f32.to_le_bytes());
                }
            }
        }
        let eff_clamp =
            parse_beff_effect(&befb, &pmef_clamp, &empty_props).expect("clamped Pan BEFF parses");
        match eff_clamp.kind {
            FmodDspEffectKind::Pan {
                enabled_speakers, ..
            } => {
                assert_eq!(
                    enabled_speakers, 0xFFF,
                    "R1-A1-2: enabled_speakers > 0xFFF must clamp to 0xFFF"
                );
            }
            other => panic!("expected Pan, got {other:?}"),
        }

        // `A1-O5-2`: `bisect_{lower,upper}_x_for_y_with_hint` must return `(x_lo, x_hi)` cleanly
        // when endpoint or interior curve knots evaluate to `NaN` (never collapse to bogus bracket).
        let nan_end = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: f32::NAN, point_type: 0, shape: 0.0 },
                FmodCurvePoint { x: 1.0, y: 1.0, point_type: 0, shape: 0.0 },
            ],
        };
        assert_eq!(nan_end.bisect_lower_x_for_y(0.0, 1.0, 0.5), (0.0, 1.0));
        assert_eq!(nan_end.bisect_upper_x_for_y_with_hint(0.0, 1.0, 0.5, true), (0.0, 1.0));
        let nan_mid = FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: 0.0, point_type: 0, shape: 0.0 },
                FmodCurvePoint { x: 0.5, y: f32::NAN, point_type: 0, shape: 0.0 },
                FmodCurvePoint { x: 1.0, y: 1.0, point_type: 0, shape: 0.0 },
            ],
        };
        let (la, lb) = nan_mid.bisect_lower_x_for_y(0.0, 1.0, 0.5);
        assert!(la <= 0.0 && lb >= 1.0, "A1-O5-2: interior NaN knot must exit early safely, got ({la}, {lb})");

        // `A3b-O5-2`: `FmodMap::eval_inverse` exact match against `fmodstudio.dll!0x1800e9d90`.
        let vol_map = FmodMap {
            points: vec![
                (-42.0, -80.0),
                (-39.0, -60.0),
                (-36.0, -50.0),
                (-32.0, -40.0),
                (-27.0, -30.0),
                (-20.0, -20.0),
                (-10.0, -10.0),
                (0.0, 0.0),
                (10.0, 10.0),
            ],
        };
        assert!((vol_map.eval_inverse(-80.0) - (-42.0)).abs() < 1e-4);
        assert!((vol_map.eval_inverse(-90.0) - (-42.0)).abs() < 1e-4);
        assert!((vol_map.eval_inverse(0.0) - 0.0).abs() < 1e-4);
        assert!((vol_map.eval(-21.0) - (-21.428_572)).abs() < 1e-3);

        // `A3b-O7-3`: `effective_automated_pitch` suppresses static pitch when `PROP pid=1` has curves.
        let dummy_curve = FmodBoundCurve {
            param_name: "rpm".to_string(),
            curve: FmodCurve {
                points: vec![FmodCurvePoint {
                    x: 0.0,
                    y: 3.0,
                    point_type: 0,
                    shape: 0.0,
                }],
            },
            map: None,
        };
        assert_eq!(effective_automated_pitch(-12.0, &[]), -12.0);
        assert_eq!(effective_automated_pitch(-12.0, std::slice::from_ref(&dummy_curve)), 0.0);
        let inst = build_layer_instrument(
            Vec::new(),
            false,
            Vec::new(),
            &RawInst {
                pitch_semitones: 5.0,
                cut: true,
                ..RawInst::default()
            },
            &ParsedProps {
                pitch_semitone_curves: vec![dummy_curve.clone()],
                ..ParsedProps::default()
            },
            FmodGuid::default(),
            &HashMap::new(),
            &HashMap::new(),
            None,
            0.0,
            &[],
            2.5,
            &[dummy_curve],
        );
        assert!(
            (inst.base_pitch_semitones - 2.5).abs() < 1e-5,
            "A3b-O7-3: automated inst pitch must be suppressed (0.0) while IBUS static pitch (2.5) propagates, got {}",
            inst.base_pitch_semitones
        );
        assert_eq!(inst.pitch_semitone_curves.len(), 2, "A3b-O7-3: IBUS pitch curves must propagate");

        // `A3b-O7-1`: Shipped bank `INST+28` bit 0 `cut` flags populate `event_instrument_cuts`.
        let bank_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/AudioFMOD/Fabia_R5.bank");
        let str_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/AudioFMOD/Fabia_R5.strings.bank");
        if bank_path.is_file() && str_path.is_file() {
            let proj = FmodStudioProject::parse(
                &std::fs::read(&bank_path).unwrap(),
                Some(&std::fs::read(&str_path).unwrap()),
            )
            .unwrap();
            let any_cut = proj
                .event_instrument_cuts
                .values()
                .flat_map(|v| v.iter())
                .any(|&c| c);
            assert!(any_cut, "A3b-O7-1: Fabia_R5.bank must expose non-empty INST+28 cut=true flags");
        }
    }
}
