//! Sim-rig multi-USB HID configuration, axis calibration, H-shifter / `RBRControls` `CarInfo.ini`
//! gearbox metadata, and joy-to-key binding persistence.
//!
//! Pure data and deterministic calibration math with zero `unsafe` and zero external dependencies.
//! Persists cleanly into `controls.ini` sections `[AXIS::STEER]`, `[AXIS::THROTTLE]`,
//! `[AXIS::BRAKE]`, `[AXIS::CLUTCH]`, `[AXIS::HANDBRAKE]`, `[HSHIFTER]`, and `[JOY_TO_KEY]` while
//! remaining 100% backward-compatible with legacy `controls.ini` files.

use std::fs;
use std::path::Path;

use crate::ini::{IniDoc, IniSection, encode_ini_quoted};

/// Minimum allowed span `saturation - deadzone` so axis normalization never divides by near-zero.
pub const MIN_AXIS_SPAN: f32 = 0.10;
/// Maximum allowed inner axis deadzone (`45%`).
pub const MAX_AXIS_DEADZONE: f32 = 0.45;
/// Default clutch bite point threshold (`RBRControls.dll!0x10003497` ctor initializes
/// `ClutchThreshold` `[eax+0xcc]` to `0x3eb33333` = `0.35f`, compared in `0x1002f220`).
pub const DEFAULT_CLUTCH_BITE_THRESHOLD: f32 = 0.35;
/// Default sequential paddle debounce window in milliseconds (native HID bounce-suppression
/// default; `RBRControls.dll!0x1002ef0b` `DeadzoneByTimeMSecGearShift` defaults to `0` ms).
pub const DEFAULT_SEQ_DEBOUNCE_MS: u16 = 60;

/// Stable identity for a connected USB HID gamepad, wheelbase, pedal set, handbrake, or shifter.
#[derive(Debug, Clone, Default, PartialEq, Eq, Hash)]
pub struct HidDeviceKey {
    /// Human-readable OS/HID product string (UTF-8).
    pub name: String,
    /// Optional USB `(vendor_id, product_id)` pair when reported by the OS HID backend.
    pub vid_pid: Option<(u16, u16)>,
    /// 0-based instance index disambiguating identical USB devices plugged in simultaneously.
    pub occurrence: u8,
}

impl HidDeviceKey {
    #[must_use]
    pub fn new(name: impl Into<String>, vid_pid: Option<(u16, u16)>, occurrence: u8) -> Self {
        Self {
            name: sanitize_device_name(&name.into()),
            vid_pid,
            occurrence: occurrence.min(63),
        }
    }

    /// Formats `vid_pid` as `"vvvv:pppp"` hex or empty string when unknown.
    #[must_use]
    pub fn format_vid_pid(&self) -> String {
        match self.vid_pid {
            Some((v, p)) => format!("{v:04x}:{p:04x}"),
            None => String::new(),
        }
    }

    /// Parses `"vvvv:pppp"` hex into `Some((vid, pid))`.
    #[must_use]
    pub fn parse_vid_pid(raw: &str) -> Option<(u16, u16)> {
        let t = raw.trim();
        let (v, p) = t.split_once(':')?;
        let vid = u16::from_str_radix(v.trim(), 16).ok()?;
        let pid = u16::from_str_radix(p.trim(), 16).ok()?;
        Some((vid, pid))
    }

    /// Compact human-readable display label for menus.
    #[must_use]
    pub fn short_label(&self) -> String {
        let base = if self.name.is_empty() {
            "HID"
        } else {
            self.name.as_str()
        };
        let mut s: String = base.chars().take(18).collect();
        if self.occurrence > 0 {
            s.push_str(&format!("#{}", self.occurrence + 1));
        }
        s
    }

    /// Match score against a live connected HID device (`0` = no match, higher = better match).
    #[must_use]
    pub fn match_score(&self, live: &HidDeviceKey) -> u8 {
        if self.name.is_empty() && self.vid_pid.is_none() {
            return 0;
        }
        let name_eq = !self.name.is_empty() && self.name.eq_ignore_ascii_case(&live.name);
        let vp_eq = self.vid_pid.is_some() && self.vid_pid == live.vid_pid;
        let occ_eq = self.occurrence == live.occurrence;
        match (vp_eq, name_eq, occ_eq) {
            (true, true, true) => 6,
            (true, true, false) => 5,
            (false, true, true) => 4,
            (true, false, true) => 3,
            (false, true, false) => 2,
            (true, false, false) => 1,
            (false, false, _) => 0,
        }
    }
}

/// Standard mapped gamepad/wheel button identifiers (independent of `gilrs` crate types).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MappedButton {
    South,
    East,
    North,
    West,
    C,
    Z,
    LeftTrigger,
    LeftTrigger2,
    RightTrigger,
    RightTrigger2,
    Select,
    Start,
    Mode,
    LeftThumb,
    RightThumb,
    DPadUp,
    DPadDown,
    DPadLeft,
    DPadRight,
}

impl MappedButton {
    #[must_use]
    pub const fn as_token(self) -> &'static str {
        match self {
            Self::South => "South",
            Self::East => "East",
            Self::North => "North",
            Self::West => "West",
            Self::C => "C",
            Self::Z => "Z",
            Self::LeftTrigger => "LeftTrigger",
            Self::LeftTrigger2 => "LeftTrigger2",
            Self::RightTrigger => "RightTrigger",
            Self::RightTrigger2 => "RightTrigger2",
            Self::Select => "Select",
            Self::Start => "Start",
            Self::Mode => "Mode",
            Self::LeftThumb => "LeftThumb",
            Self::RightThumb => "RightThumb",
            Self::DPadUp => "DPadUp",
            Self::DPadDown => "DPadDown",
            Self::DPadLeft => "DPadLeft",
            Self::DPadRight => "DPadRight",
        }
    }

    #[must_use]
    pub fn from_token(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "south" => Some(Self::South),
            "east" => Some(Self::East),
            "north" => Some(Self::North),
            "west" => Some(Self::West),
            "c" => Some(Self::C),
            "z" => Some(Self::Z),
            "lefttrigger" => Some(Self::LeftTrigger),
            "lefttrigger2" => Some(Self::LeftTrigger2),
            "righttrigger" => Some(Self::RightTrigger),
            "righttrigger2" => Some(Self::RightTrigger2),
            "select" => Some(Self::Select),
            "start" => Some(Self::Start),
            "mode" => Some(Self::Mode),
            "leftthumb" => Some(Self::LeftThumb),
            "rightthumb" => Some(Self::RightThumb),
            "dpadup" => Some(Self::DPadUp),
            "dpaddown" => Some(Self::DPadDown),
            "dpadleft" => Some(Self::DPadLeft),
            "dpadright" => Some(Self::DPadRight),
            _ => None,
        }
    }
}

/// Standard mapped gamepad/wheel analog axis identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MappedAxis {
    LeftStickX,
    LeftStickY,
    LeftZ,
    RightStickX,
    RightStickY,
    RightZ,
    DPadX,
    DPadY,
    ButtonAnalog(MappedButton),
}

impl MappedAxis {
    #[must_use]
    pub fn to_token(self) -> String {
        match self {
            Self::LeftStickX => "LeftStickX".to_string(),
            Self::LeftStickY => "LeftStickY".to_string(),
            Self::LeftZ => "LeftZ".to_string(),
            Self::RightStickX => "RightStickX".to_string(),
            Self::RightStickY => "RightStickY".to_string(),
            Self::RightZ => "RightZ".to_string(),
            Self::DPadX => "DPadX".to_string(),
            Self::DPadY => "DPadY".to_string(),
            Self::ButtonAnalog(b) => format!("Button:{}", b.as_token()),
        }
    }

    #[must_use]
    pub fn from_token(raw: &str) -> Option<Self> {
        let t = raw.trim();
        if let Some(rest) = t
            .strip_prefix("Button:")
            .or_else(|| t.strip_prefix("button:"))
        {
            return MappedButton::from_token(rest).map(Self::ButtonAnalog);
        }
        match t.to_ascii_lowercase().as_str() {
            "leftstickx" => Some(Self::LeftStickX),
            "leftsticky" => Some(Self::LeftStickY),
            "leftz" => Some(Self::LeftZ),
            "rightstickx" => Some(Self::RightStickX),
            "rightsticky" => Some(Self::RightStickY),
            "rightz" => Some(Self::RightZ),
            "dpadx" => Some(Self::DPadX),
            "dpady" => Some(Self::DPadY),
            _ => None,
        }
    }

    /// Returns `true` when the raw source naturally reports `[0.0, 1.0]` rather than `[-1.0, +1.0]`.
    #[must_use]
    pub const fn is_01_source(self) -> bool {
        matches!(self, Self::ButtonAnalog(_))
    }
}

/// Identifies either a standard mapped axis or an OS-specific raw HID `Code(u32)` axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HidAxisId {
    Mapped(MappedAxis),
    RawCode(u32),
}

impl HidAxisId {
    #[must_use]
    pub fn to_token(self) -> String {
        match self {
            Self::Mapped(m) => m.to_token(),
            Self::RawCode(code) => format!("Raw:{code}"),
        }
    }

    #[must_use]
    pub fn from_token(raw: &str) -> Option<Self> {
        let t = raw.trim();
        if t.is_empty() {
            return None;
        }
        if let Some(rest) = t.strip_prefix("Raw:").or_else(|| t.strip_prefix("raw:")) {
            return rest.trim().parse::<u32>().ok().map(Self::RawCode);
        }
        MappedAxis::from_token(t).map(Self::Mapped)
    }

    #[must_use]
    pub const fn is_01_source(self) -> bool {
        match self {
            Self::Mapped(m) => m.is_01_source(),
            Self::RawCode(_) => false,
        }
    }

    #[must_use]
    pub fn short_label(self) -> String {
        match self {
            Self::Mapped(MappedAxis::ButtonAnalog(b)) => format!("B:{}", b.as_token()),
            Self::Mapped(m) => m.to_token(),
            Self::RawCode(c) => format!("AX#{:X}", c & 0xFFFF),
        }
    }
}

/// Identifies a standard mapped button, raw HID `Code(u32)` button, or axis-as-button threshold
/// (e.g., POV hat directions on macOS/Linux/WGI unmapped wheels).
#[derive(Debug, Clone, Copy)]
pub enum HidButtonId {
    Mapped(MappedButton),
    RawCode(u32),
    AxisThreshold {
        axis: HidAxisId,
        positive: bool,
        threshold: f32,
    },
}

#[inline]
fn canonical_threshold_bits(t: f32) -> u32 {
    if !t.is_finite() {
        0.5_f32.to_bits()
    } else if t == 0.0 {
        0.0_f32.to_bits()
    } else {
        t.to_bits()
    }
}

impl PartialEq for HidButtonId {
    fn eq(&self, other: &Self) -> bool {
        match (*self, *other) {
            (Self::Mapped(a), Self::Mapped(b)) => a == b,
            (Self::RawCode(a), Self::RawCode(b)) => a == b,
            (
                Self::AxisThreshold {
                    axis: a1,
                    positive: p1,
                    threshold: t1,
                },
                Self::AxisThreshold {
                    axis: a2,
                    positive: p2,
                    threshold: t2,
                },
            ) => {
                a1 == a2
                    && p1 == p2
                    && canonical_threshold_bits(t1) == canonical_threshold_bits(t2)
            }
            _ => false,
        }
    }
}

impl Eq for HidButtonId {}

impl std::hash::Hash for HidButtonId {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        std::mem::discriminant(self).hash(state);
        match *self {
            Self::Mapped(b) => b.hash(state),
            Self::RawCode(c) => c.hash(state),
            Self::AxisThreshold {
                axis,
                positive,
                threshold,
            } => {
                axis.hash(state);
                positive.hash(state);
                canonical_threshold_bits(threshold).hash(state);
            }
        }
    }
}

impl HidButtonId {
    #[must_use]
    pub fn to_token(self) -> String {
        match self {
            Self::Mapped(b) => format!("Button:{}", b.as_token()),
            Self::RawCode(c) => format!("Raw:{c}"),
            Self::AxisThreshold {
                axis,
                positive,
                threshold,
            } => {
                let sign = if positive { "+" } else { "-" };
                let th = if threshold.is_finite() {
                    threshold.clamp(0.1, 0.95)
                } else {
                    0.5
                };
                format!("Axis:{}:{sign}:{th:.2}", axis.to_token())
            }
        }
    }

    #[must_use]
    pub fn from_token(raw: &str) -> Option<Self> {
        let t = raw.trim();
        if t.is_empty() {
            return None;
        }
        if let Some(rest) = t
            .strip_prefix("Button:")
            .or_else(|| t.strip_prefix("button:"))
        {
            return MappedButton::from_token(rest).map(Self::Mapped);
        }
        if let Some(rest) = t.strip_prefix("Raw:").or_else(|| t.strip_prefix("raw:")) {
            return rest.trim().parse::<u32>().ok().map(Self::RawCode);
        }
        if let Some(rest) = t.strip_prefix("Axis:").or_else(|| t.strip_prefix("axis:")) {
            // Format: `<axis_token>:<+|->:<threshold>` (note `<axis_token>` may contain `:`, e.g. `Raw:123`).
            let (head, th_str) = rest.rsplit_once(':')?;
            let (ax_str, sign_str) = head.rsplit_once(':')?;
            let axis = HidAxisId::from_token(ax_str)?;
            let positive = match sign_str.trim() {
                "+" => true,
                "-" => false,
                _ => return None,
            };
            let threshold = th_str
                .trim()
                .parse::<f32>()
                .ok()
                .filter(|v| v.is_finite())
                .unwrap_or(0.5)
                .clamp(0.1, 0.95);
            return Some(Self::AxisThreshold {
                axis,
                positive,
                threshold,
            });
        }
        MappedButton::from_token(t).map(Self::Mapped)
    }

    /// Structural equality comparing threshold within `1e-3`.
    #[must_use]
    pub fn same_source(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Mapped(a), Self::Mapped(b)) => a == b,
            (Self::RawCode(a), Self::RawCode(b)) => a == b,
            (
                Self::AxisThreshold {
                    axis: a1,
                    positive: p1,
                    ..
                },
                Self::AxisThreshold {
                    axis: a2,
                    positive: p2,
                    ..
                },
            ) => a1 == a2 && p1 == p2,
            _ => false,
        }
    }

    #[must_use]
    pub fn short_label(self) -> String {
        match self {
            Self::Mapped(b) => b.as_token().to_string(),
            Self::RawCode(c) => format!("BTN#{:X}", c & 0xFFFF),
            Self::AxisThreshold { axis, positive, .. } => {
                let s = if positive { "+" } else { "-" };
                format!("{}{s}", axis.short_label())
            }
        }
    }
}

/// Which half of a `[-1.0, +1.0]` axis drives a unipolar pedal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CombinedHalf {
    /// Full axis range `[-1.0, +1.0]` mapped to `[0.0, 1.0]`.
    #[default]
    Full,
    /// Positive half `[0.0, +1.0]` only (for combined throttle/brake wheel pedals).
    PositiveHalf,
    /// Negative half `[0.0, -1.0]` only (for combined throttle/brake wheel pedals).
    NegativeHalf,
}

impl CombinedHalf {
    #[must_use]
    pub const fn as_ini(self) -> &'static str {
        match self {
            Self::Full => "full",
            Self::PositiveHalf => "pos",
            Self::NegativeHalf => "neg",
        }
    }

    #[must_use]
    pub fn from_ini(raw: &str) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "pos" | "positive" | "positivehalf" => Self::PositiveHalf,
            "neg" | "negative" | "negativehalf" => Self::NegativeHalf,
            _ => Self::Full,
        }
    }
}

/// Per-axis deadzone, saturation, polarity, non-linear curve, and combined-half calibration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisCalibration {
    /// Inner deadzone fraction `[0.0, 0.45]`.
    pub deadzone: f32,
    /// Outer saturation fraction `[(deadzone + 0.10).min(1.0), 1.0]`.
    pub saturation: f32,
    /// Invert axis polarity.
    pub invert: bool,
    /// Non-linear response exponent `[0.25, 4.0]` (`1.0` = linear).
    pub curve: f32,
    /// Observed resting raw value recorded during capture `[-1.0, +1.0]`.
    pub rest_baseline: f32,
    /// Full range vs positive/negative half for combined pedal axes.
    pub combined_half: CombinedHalf,
}

impl Default for AxisCalibration {
    fn default() -> Self {
        Self {
            deadzone: 0.0,
            saturation: 1.0,
            invert: false,
            curve: 1.0,
            rest_baseline: 0.0,
            combined_half: CombinedHalf::Full,
        }
    }
}

impl AxisCalibration {
    /// Clamps all fields to finite, division-safe ranges (`saturation >= deadzone + 0.10`).
    #[must_use]
    pub fn sanitized(self) -> Self {
        let dz = if self.deadzone.is_finite() {
            self.deadzone.clamp(0.0, MAX_AXIS_DEADZONE)
        } else {
            0.0
        };
        let min_sat = (dz + MIN_AXIS_SPAN).min(1.0);
        let sat = if self.saturation.is_finite() {
            self.saturation.clamp(min_sat, 1.0)
        } else {
            1.0
        };
        let curve = if self.curve.is_finite() {
            self.curve.clamp(0.25, 4.0)
        } else {
            1.0
        };
        let rest_baseline = if self.rest_baseline.is_finite() {
            self.rest_baseline.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        Self {
            deadzone: dz,
            saturation: sat,
            invert: self.invert,
            curve,
            rest_baseline,
            combined_half: self.combined_half,
        }
    }

    /// Calibrates a bipolar axis (`[-1.0, +1.0]`, e.g. steering wheel) into `[-1.0, +1.0]`.
    #[must_use]
    pub fn calibrate_bipolar(self, raw: f32) -> f32 {
        if !raw.is_finite() {
            return 0.0;
        }
        let c = self.sanitized();
        let x = if c.invert { -raw } else { raw }.clamp(-1.0, 1.0);
        let mag = x.abs();
        if mag <= c.deadzone {
            return 0.0;
        }
        let span = (c.saturation - c.deadzone).max(0.05);
        let u = ((mag - c.deadzone) / span).clamp(0.0, 1.0);
        let shaped = if (c.curve - 1.0).abs() < 1e-4 {
            u
        } else {
            u.powf(c.curve)
        };
        shaped.copysign(x)
    }

    /// Calibrates a unipolar pedal/handbrake axis into `[0.0, 1.0]`.
    ///
    /// When `is_01_source` is `true` (analog trigger buttons), `raw` is already `[0.0, 1.0]`.
    /// Otherwise `raw` is `[-1.0, +1.0]` mapped via `combined_half`:
    /// - `Full`: `(-1..+1) -> (0..1)`, then inverted via `1 - v` if `invert == true`.
    /// - `PositiveHalf` / `NegativeHalf`: negates raw first if `invert`, then extracts the half.
    #[must_use]
    pub fn calibrate_unipolar(self, raw: f32, is_01_source: bool) -> f32 {
        if !raw.is_finite() {
            return 0.0;
        }
        let c = self.sanitized();
        let v = if is_01_source {
            let base = raw.clamp(0.0, 1.0);
            if c.invert { 1.0 - base } else { base }
        } else {
            match c.combined_half {
                CombinedHalf::Full => {
                    let base = ((raw.clamp(-1.0, 1.0) + 1.0) * 0.5).clamp(0.0, 1.0);
                    if c.invert { 1.0 - base } else { base }
                }
                CombinedHalf::PositiveHalf => {
                    let x = if c.invert { -raw } else { raw };
                    x.clamp(0.0, 1.0)
                }
                CombinedHalf::NegativeHalf => {
                    let x = if c.invert { -raw } else { raw };
                    (-x).clamp(0.0, 1.0)
                }
            }
        };
        if v <= c.deadzone {
            return 0.0;
        }
        let span = (c.saturation - c.deadzone).max(0.05);
        let u = ((v - c.deadzone) / span).clamp(0.0, 1.0);
        if (c.curve - 1.0).abs() < 1e-4 {
            u
        } else {
            u.powf(c.curve)
        }
    }
}

/// Complete binding for one analog sim-rig axis (steering, throttle, brake, clutch, handbrake).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AxisBinding {
    pub device: Option<HidDeviceKey>,
    pub axis: Option<HidAxisId>,
    pub cal: AxisCalibration,
}

impl AxisBinding {
    #[must_use]
    pub const fn is_bound(&self) -> bool {
        self.axis.is_some()
    }

    pub fn clear_binding(&mut self) {
        self.device = None;
        self.axis = None;
        self.cal.rest_baseline = 0.0;
    }

    #[must_use]
    pub fn display_value(&self) -> String {
        match (&self.device, self.axis) {
            (Some(dev), Some(ax)) => format!("{}:{}", dev.short_label(), ax.short_label()),
            (None, Some(ax)) => ax.short_label(),
            _ => "AUTO".to_string(),
        }
    }

    #[must_use]
    pub fn from_ini_section(sec: &IniSection) -> Self {
        let mut out = Self::default();
        let dev_name = sec
            .get_unescaped("device")
            .unwrap_or_default()
            .trim()
            .to_string();
        let vid_pid = sec
            .get_unescaped("device_vid_pid")
            .and_then(|s| HidDeviceKey::parse_vid_pid(&s));
        let occ = sec
            .get_u32("device_index")
            .unwrap_or(0)
            .min(63) as u8;
        if !dev_name.is_empty() || vid_pid.is_some() {
            out.device = Some(HidDeviceKey::new(dev_name, vid_pid, occ));
        }
        if let Some(ax_tok) = sec.get_unescaped("axis") {
            out.axis = HidAxisId::from_token(&ax_tok);
        }
        if let Some(v) = sec.get_f32("deadzone") {
            out.cal.deadzone = v;
        }
        if let Some(v) = sec.get_f32("saturation") {
            out.cal.saturation = v;
        }
        if let Some(b) = sec.get_bool("invert") {
            out.cal.invert = b;
        }
        if let Some(v) = sec.get_f32("curve") {
            out.cal.curve = v;
        }
        if let Some(v) = sec.get_f32("rest_baseline") {
            out.cal.rest_baseline = v;
        }
        if let Some(h) = sec.get_unquoted("combined_half") {
            out.cal.combined_half = CombinedHalf::from_ini(h);
        } else if sec.get_bool("combined").unwrap_or(false) {
            out.cal.combined_half = CombinedHalf::PositiveHalf;
        }
        out.cal = out.cal.sanitized();
        out
    }

    #[must_use]
    pub fn format_ini_section(&self, section_name: &str) -> String {
        let c = self.cal.sanitized();
        let (dev_name, vid_pid, occ) = match &self.device {
            Some(d) => (d.name.as_str(), d.format_vid_pid(), d.occurrence),
            None => ("", String::new(), 0),
        };
        let ax_tok = self.axis.map(HidAxisId::to_token).unwrap_or_default();
        format!(
            "[{section_name}]\ndevice = {}\ndevice_vid_pid = {}\ndevice_index = {occ}\naxis = {}\ndeadzone = {:.3}\nsaturation = {:.3}\ninvert = {}\ncurve = {:.3}\nrest_baseline = {:.3}\ncombined_half = {}\n",
            encode_ini_quoted(dev_name),
            encode_ini_quoted(&vid_pid),
            encode_ini_quoted(&ax_tok),
            c.deadzone,
            c.saturation,
            u8::from(c.invert),
            c.curve,
            c.rest_baseline,
            c.combined_half.as_ini(),
        )
    }
}

/// Complete binding for one digital HID button / shifter gate / POV hat direction.
#[derive(Debug, Clone, PartialEq)]
pub struct ButtonBinding {
    pub device: Option<HidDeviceKey>,
    pub button: HidButtonId,
}

impl ButtonBinding {
    #[must_use]
    pub fn display_value(&self) -> String {
        match &self.device {
            Some(d) => format!("{}:{}", d.short_label(), self.button.short_label()),
            None => self.button.short_label(),
        }
    }

    #[must_use]
    pub fn same_target(&self, other: &Self) -> bool {
        self.device == other.device && self.button.same_source(&other.button)
    }

    /// Encodes as `"<device_name>|<vid:pid>|<occ>|<button_token>"` (preserving literal `|` in
    /// device names; [`Self::from_ini_value`] splits the 3 fixed trailing tokens from the right).
    #[must_use]
    pub fn to_ini_value(&self) -> String {
        let (dev_name, vp, occ) = match &self.device {
            Some(d) => (d.name.as_str(), d.format_vid_pid(), d.occurrence),
            None => ("", String::new(), 0),
        };
        encode_ini_quoted(&format!("{dev_name}|{vp}|{occ}|{}", self.button.to_token()))
    }

    #[must_use]
    pub fn from_ini_value(raw: &str) -> Option<Self> {
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("UNBOUND") {
            return None;
        }
        // Format: `<dev_name>|<vid_pid>|<occ>|<button_token>` (or legacy bare `<button_token>`).
        // Split from the right so literal `|` inside `<dev_name>` round-trips losslessly.
        let mut rparts = trimmed.rsplitn(4, '|');
        if let (Some(btn_tok), Some(occ_s), Some(vp_s), Some(dev_s)) = (
            rparts.next(),
            rparts.next(),
            rparts.next(),
            rparts.next(),
        ) {
            let dev_name = dev_s.trim();
            let vid_pid = HidDeviceKey::parse_vid_pid(vp_s);
            let occ = occ_s.trim().parse::<u8>().unwrap_or(0).min(63);
            let button = HidButtonId::from_token(btn_tok)?;
            let device = if !dev_name.is_empty() || vid_pid.is_some() {
                Some(HidDeviceKey::new(dev_name, vid_pid, occ))
            } else {
                None
            };
            Some(Self { device, button })
        } else {
            let button = HidButtonId::from_token(trimmed)?;
            Some(Self {
                device: None,
                button,
            })
        }
    }
}

/// The 5 analog sim-rig axes configurable in `[5] CONTROLS -> SIM-RIG & AXES`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SimRigAxisKind {
    Steer,
    Throttle,
    Brake,
    Clutch,
    Handbrake,
}

impl SimRigAxisKind {
    pub const ALL: [Self; 5] = [
        Self::Steer,
        Self::Throttle,
        Self::Brake,
        Self::Clutch,
        Self::Handbrake,
    ];

    #[must_use]
    pub const fn ini_section(self) -> &'static str {
        match self {
            Self::Steer => "AXIS::STEER",
            Self::Throttle => "AXIS::THROTTLE",
            Self::Brake => "AXIS::BRAKE",
            Self::Clutch => "AXIS::CLUTCH",
            Self::Handbrake => "AXIS::HANDBRAKE",
        }
    }

    #[must_use]
    pub const fn is_bipolar(self) -> bool {
        matches!(self, Self::Steer)
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Steer => "STEER",
            Self::Throttle => "THROTTLE",
            Self::Brake => "BRAKE",
            Self::Clutch => "CLUTCH",
            Self::Handbrake => "HANDBRAKE",
        }
    }
}

/// Shifter operating mode (`RBRControls.dll` `Type`: `0=Sequential`, `1=HPattern`, `2=AutoDetect`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HShifterMode {
    #[default]
    AutoDetect,
    HPattern,
    Sequential,
}

impl HShifterMode {
    #[must_use]
    pub const fn as_ini(self) -> &'static str {
        match self {
            Self::AutoDetect => "auto",
            Self::HPattern => "hpattern",
            Self::Sequential => "sequential",
        }
    }

    #[must_use]
    pub fn from_ini(raw: &str) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "hpattern" | "h_pattern" | "h" | "1" => Self::HPattern,
            "sequential" | "seq" | "0" => Self::Sequential,
            _ => Self::AutoDetect,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::AutoDetect => "AUTO (CAR)",
            Self::HPattern => "H-PATTERN",
            Self::Sequential => "SEQUENTIAL",
        }
    }

    #[must_use]
    pub const fn cycle(self, dir: i32) -> Self {
        let all = [Self::AutoDetect, Self::HPattern, Self::Sequential];
        let idx: i32 = match self {
            Self::AutoDetect => 0,
            Self::HPattern => 1,
            Self::Sequential => 2,
        };
        let next = (idx + dir).rem_euclid(all.len() as i32) as usize;
        all[next]
    }
}

/// User-configured H-shifter clutch-bite & grinding mode persisted in `[HSHIFTER]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SimRigClutchBite {
    /// Disabled — preserves 100% Stage A retail/NGP shifting behavior.
    #[default]
    Off,
    /// Auto-detects Synchro vs Dogbox per car from `Plugins/RBRControls/CarInfo.ini(.sample)`.
    AutoDetect,
    /// Forces Synchro gearbox engagement windows & 4 ms sync commit (`RBRControls.dll!0x1002f445`).
    Synchro,
    /// Forces Dogbox engagement windows & 10 ms grind grace (`RBRControls.dll!0x1002f569`).
    Dogbox,
}

impl SimRigClutchBite {
    #[must_use]
    pub const fn as_ini(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::AutoDetect => "auto",
            Self::Synchro => "synchro",
            Self::Dogbox => "dogbox",
        }
    }

    #[must_use]
    pub fn from_ini(raw: &str) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "auto" | "autodetect" => Self::AutoDetect,
            "synchro" => Self::Synchro,
            "dogbox" | "dog" | "realistic" => Self::Dogbox,
            _ => Self::Off,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF (STAGE A)",
            Self::AutoDetect => "AUTO (CAR)",
            Self::Synchro => "SYNCHRO",
            Self::Dogbox => "DOGBOX",
        }
    }

    #[must_use]
    pub const fn cycle(self, dir: i32) -> Self {
        let all = [Self::Off, Self::AutoDetect, Self::Synchro, Self::Dogbox];
        let idx: i32 = match self {
            Self::Off => 0,
            Self::AutoDetect => 1,
            Self::Synchro => 2,
            Self::Dogbox => 3,
        };
        let next = (idx + dir).rem_euclid(all.len() as i32) as usize;
        all[next]
    }
}

/// Complete H-shifter, dogleg, clutch-bite, grinding audio, and sequential debounce config.
#[derive(Debug, Clone, PartialEq)]
pub struct HShifterConfig {
    pub enabled: bool,
    pub mode: HShifterMode,
    /// When `true`, releasing all H-shifter gate switches commands Neutral (`Some(1)`).
    pub release_to_neutral: bool,
    /// When `true`, 5-speed cars tagged `dogleg = 1` in `CarInfo.ini` shift slots `2..6 -> 1..5`.
    pub dogleg_auto: bool,
    pub clutch_bite: SimRigClutchBite,
    /// Clutch pedal threshold `[0.05, 0.95]` (`clutch > threshold` engages without rev-matching).
    pub clutch_bite_threshold: f32,
    /// Gear grinding audio gain `[0.0, 1.0]`.
    pub grind_volume: f32,
    /// Sequential paddle anti-bounce window in milliseconds `[0, 500]`.
    pub seq_debounce_ms: u16,
    /// Gate switch bindings for `[R, 1, 2, 3, 4, 5, 6]`.
    pub gates: [Option<ButtonBinding>; 7],
}

impl Default for HShifterConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            mode: HShifterMode::AutoDetect,
            release_to_neutral: true,
            dogleg_auto: true,
            clutch_bite: SimRigClutchBite::Off,
            clutch_bite_threshold: DEFAULT_CLUTCH_BITE_THRESHOLD,
            grind_volume: 0.85,
            seq_debounce_ms: DEFAULT_SEQ_DEBOUNCE_MS,
            gates: [None, None, None, None, None, None, None],
        }
    }
}

impl HShifterConfig {
    pub const GATE_INI_KEYS: [&'static str; 7] = [
        "gear_r", "gear_1", "gear_2", "gear_3", "gear_4", "gear_5", "gear_6",
    ];
    pub const GATE_LABELS: [&'static str; 7] = [
        "GATE R", "GATE 1", "GATE 2", "GATE 3", "GATE 4", "GATE 5", "GATE 6",
    ];

    /// Maps gate index `0..7` (`[R, 1, 2, 3, 4, 5, 6]`) to RBR gearbox index (`0=R, 2..=7=1st..6th`).
    #[must_use]
    pub const fn gate_index_to_gear(gate_idx: usize, dogleg: bool, max_gear: usize) -> Option<usize> {
        if gate_idx == 0 {
            return Some(0);
        }
        if dogleg && max_gear <= 6 {
            // RBRControls.dll!0x1002f232 & 0x1002f2bd: physical slots 2..=max_gear map to
            // gears 1..=(max_gear-1) (RBR indices 2..=max_gear); slot 1 is unused in dogleg mode.
            if gate_idx >= 2 && gate_idx <= max_gear {
                Some(gate_idx)
            } else {
                None
            }
        } else if gate_idx <= 6 {
            let gear = gate_idx + 1;
            if gear <= max_gear { Some(gear) } else { None }
        } else {
            None
        }
    }

    /// Returns `true` if at least one explicit H-shifter gate button is bound.
    #[must_use]
    pub fn has_any_gate_bound(&self) -> bool {
        self.gates.iter().any(Option::is_some)
    }

    /// Binds `gate_idx` (`0..7`), clearing any duplicate binding on another gate.
    pub fn set_gate(&mut self, gate_idx: usize, binding: Option<ButtonBinding>) {
        if gate_idx >= self.gates.len() {
            return;
        }
        if let Some(ref b) = binding {
            for (i, slot) in self.gates.iter_mut().enumerate() {
                if i != gate_idx && slot.as_ref().is_some_and(|existing| existing.same_target(b)) {
                    *slot = None;
                }
            }
        }
        self.gates[gate_idx] = binding;
    }

    #[must_use]
    pub fn sanitized(mut self) -> Self {
        self.clutch_bite_threshold = if self.clutch_bite_threshold.is_finite() {
            self.clutch_bite_threshold.clamp(0.05, 0.95)
        } else {
            DEFAULT_CLUTCH_BITE_THRESHOLD
        };
        self.grind_volume = if self.grind_volume.is_finite() {
            self.grind_volume.clamp(0.0, 1.0)
        } else {
            0.85
        };
        self.seq_debounce_ms = self.seq_debounce_ms.min(500);
        self
    }

    #[must_use]
    pub fn from_ini_section(sec: &IniSection) -> Self {
        let mut out = Self::default();
        if let Some(b) = sec.get_bool("enabled") {
            out.enabled = b;
        }
        if let Some(m) = sec.get_unquoted("mode") {
            out.mode = HShifterMode::from_ini(m);
        }
        if let Some(b) = sec.get_bool("release_to_neutral") {
            out.release_to_neutral = b;
        }
        if let Some(b) = sec.get_bool("dogleg_auto") {
            out.dogleg_auto = b;
        }
        if let Some(m) = sec.get_unquoted("clutch_bite_mode") {
            out.clutch_bite = SimRigClutchBite::from_ini(m);
        }
        if let Some(v) = sec.get_f32("clutch_bite_threshold") {
            out.clutch_bite_threshold = v;
        }
        if let Some(v) = sec.get_f32("grind_volume") {
            out.grind_volume = v;
        }
        if let Some(v) = sec.get_u32("seq_debounce_ms") {
            out.seq_debounce_ms = v.min(500) as u16;
        }
        for (i, key) in Self::GATE_INI_KEYS.iter().enumerate() {
            if let Some(val) = sec.get_unescaped(key) {
                out.gates[i] = ButtonBinding::from_ini_value(&val);
            }
        }
        out.sanitized()
    }

    #[must_use]
    pub fn format_ini_section(&self) -> String {
        let s = self.clone().sanitized();
        let mut out = format!(
            "[HSHIFTER]\nenabled = {}\nmode = {}\nrelease_to_neutral = {}\ndogleg_auto = {}\nclutch_bite_mode = {}\nclutch_bite_threshold = {:.3}\ngrind_volume = {:.3}\nseq_debounce_ms = {}\n",
            u8::from(s.enabled),
            s.mode.as_ini(),
            u8::from(s.release_to_neutral),
            u8::from(s.dogleg_auto),
            s.clutch_bite.as_ini(),
            s.clutch_bite_threshold,
            s.grind_volume,
            s.seq_debounce_ms,
        );
        for (i, key) in Self::GATE_INI_KEYS.iter().enumerate() {
            let v = s.gates[i]
                .as_ref()
                .map_or_else(|| "\"\"".to_string(), ButtonBinding::to_ini_value);
            out.push_str(&format!("{key} = {v}\n"));
        }
        out
    }
}

/// Game & menu actions bindable from any USB HID wheel/button-box/POV hat (`RBRControls` joy-to-key).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum JoyAction {
    ShiftUp,
    ShiftDown,
    Neutral,
    CycleCamera,
    LookBack,
    Wipers,
    Headlights,
    CallForHelp,
    Pause,
    PacenoteEarlier,
    PacenoteLater,
    IgnitionStarter,
    RestartStage,
}

impl JoyAction {
    /// Ordered list of joy-to-key actions surfaced in `[5] CONTROLS -> SIM-RIG & AXES` & `[JOY_TO_KEY]`.
    pub const ALL: [Self; 13] = [
        Self::ShiftUp,
        Self::ShiftDown,
        Self::Neutral,
        Self::CycleCamera,
        Self::LookBack,
        Self::Wipers,
        Self::Headlights,
        Self::CallForHelp,
        Self::Pause,
        Self::PacenoteEarlier,
        Self::PacenoteLater,
        Self::IgnitionStarter,
        Self::RestartStage,
    ];

    #[must_use]
    pub const fn ini_key(self) -> &'static str {
        match self {
            Self::ShiftUp => "shift_up",
            Self::ShiftDown => "shift_down",
            Self::Neutral => "neutral",
            Self::CycleCamera => "cycle_camera",
            Self::LookBack => "look_back",
            Self::Wipers => "wipers",
            Self::Headlights => "headlights",
            Self::CallForHelp => "call_for_help",
            Self::Pause => "pause",
            Self::PacenoteEarlier => "pacenote_earlier",
            Self::PacenoteLater => "pacenote_later",
            Self::IgnitionStarter => "ignition_starter",
            Self::RestartStage => "restart_stage",
        }
    }

    #[must_use]
    pub fn from_ini_key(raw: &str) -> Option<Self> {
        Self::ALL
            .iter()
            .copied()
            .find(|a| a.ini_key().eq_ignore_ascii_case(raw.trim()))
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::ShiftUp => "JOY: SHIFT UP",
            Self::ShiftDown => "JOY: SHIFT DOWN",
            Self::Neutral => "JOY: NEUTRAL",
            Self::CycleCamera => "JOY: CYCLE CAMERA",
            Self::LookBack => "JOY: LOOK BACK",
            Self::Wipers => "JOY: WIPERS",
            Self::Headlights => "JOY: HEADLIGHTS",
            Self::CallForHelp => "JOY: CALL FOR HELP",
            Self::Pause => "JOY: PAUSE",
            Self::PacenoteEarlier => "JOY: NOTES EARLIER",
            Self::PacenoteLater => "JOY: NOTES LATER",
            Self::IgnitionStarter => "JOY: IGNITION",
            Self::RestartStage => "JOY: RESTART STAGE",
        }
    }

    /// Returns `true` when this action is continuous while held rather than edge-triggered.
    #[must_use]
    pub const fn is_held_action(self) -> bool {
        matches!(self, Self::LookBack | Self::IgnitionStarter)
    }

    #[must_use]
    pub const fn default_context(self) -> JoyContext {
        match self {
            // `A6-R2-3`: Pause/Replay/Menu-active actions default to `All` so UI bindings fire in
            // Pause (`RestartStage`, `Pause`) and Replay (`Pause`, `CycleCamera`, `RestartStage`,
            // `PacenoteEarlier`, `PacenoteLater`) as well as Driving.
            Self::Pause
            | Self::CycleCamera
            | Self::RestartStage
            | Self::PacenoteEarlier
            | Self::PacenoteLater => JoyContext::All,
            _ => JoyContext::Driving,
        }
    }
}

/// Button trigger cadence (`RBRControls.dll!0x10150e3c`: `0=Instant`, `1=Short` 750 ms, `2=Long` 1500 ms).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JoyTriggerType {
    #[default]
    Instant,
    /// Fires on release after holding `775..1100 ms` when sharing a button with `LongHold`
    /// (`RBRControls.dll!0x10016a5b..0x10016a95`), or immediately at `775 ms` when unshared.
    ShortHold,
    /// Fires after holding `>= 1525 ms` (`1500 ms + 25 ms` margin, `RBRControls.dll!0x10016a5b`).
    LongHold,
}

impl JoyTriggerType {
    /// Retail `RBRControls.dll` threshold table at `0x10150e3c` (`[0, 750, 1500]` ms).
    pub const SHORT_HOLD_S: f32 = 0.75;
    pub const LONG_HOLD_S: f32 = 1.50;
    /// Retail `RBRControls.dll!0x10016a5b` (`threshold_ms + 25 ms` = `0x19`) hold activation margin.
    pub const HOLD_MARGIN_S: f32 = 0.025;
    /// Retail `RBRControls.dll!0x10016a7d` (`0x15e` = `350 ms`) shared-button release window past
    /// `SHORT_HOLD_S` (`[775 ms, 1100 ms)`).
    pub const SHARED_RELEASE_WINDOW_S: f32 = 0.350;

    #[must_use]
    pub const fn as_ini(self) -> &'static str {
        match self {
            Self::Instant => "instant",
            Self::ShortHold => "short",
            Self::LongHold => "long",
        }
    }

    #[must_use]
    pub fn from_ini(raw: &str) -> Self {
        Self::parse_ini_opt(raw).unwrap_or(Self::Instant)
    }

    #[must_use]
    fn parse_ini_opt(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "instant" | "0" => Some(Self::Instant),
            "short" | "shorthold" | "1" => Some(Self::ShortHold),
            "long" | "longhold" | "2" => Some(Self::LongHold),
            _ => None,
        }
    }
}

/// Context mask (`RBRControls.dll` `GameMode`: `0=All`, `1=Driving`, `2=Menu`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JoyContext {
    All,
    #[default]
    Driving,
    Menu,
}

impl JoyContext {
    #[must_use]
    pub const fn as_ini(self) -> &'static str {
        match self {
            Self::All => "all",
            Self::Driving => "driving",
            Self::Menu => "menu",
        }
    }

    #[must_use]
    pub fn from_ini(raw: &str) -> Self {
        Self::parse_ini_opt(raw).unwrap_or(Self::Driving)
    }

    #[must_use]
    fn parse_ini_opt(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "all" | "0" => Some(Self::All),
            "driving" | "1" => Some(Self::Driving),
            "menu" | "2" => Some(Self::Menu),
            _ => None,
        }
    }

    #[must_use]
    pub const fn allows(self, in_menu: bool) -> bool {
        match self {
            Self::All => true,
            Self::Driving => !in_menu,
            Self::Menu => in_menu,
        }
    }
}

/// One joy-to-key binding mapping a HID button/hat to a [`JoyAction`].
#[derive(Debug, Clone, PartialEq)]
pub struct JoyToKeyBinding {
    pub action: JoyAction,
    pub button: ButtonBinding,
    pub trigger: JoyTriggerType,
    pub context: JoyContext,
}

impl JoyToKeyBinding {
    #[must_use]
    pub fn to_ini_value(&self) -> String {
        let (dev_name, vp, occ) = match &self.button.device {
            Some(d) => (d.name.as_str(), d.format_vid_pid(), d.occurrence),
            None => ("", String::new(), 0),
        };
        encode_ini_quoted(&format!(
            "{dev_name}|{vp}|{occ}|{}|{}|{}",
            self.button.button.to_token(),
            self.trigger.as_ini(),
            self.context.as_ini(),
        ))
    }

    #[must_use]
    pub fn from_ini_value(action: JoyAction, raw: &str) -> Option<Self> {
        let trimmed = raw.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("UNBOUND") {
            return None;
        }
        // Prefer 6-field format split from the right (`<dev>|<vp>|<occ>|<btn>|<trigger>|<ctx>`)
        // so literal `|` in `<dev>` round-trips losslessly; fall back to 4-field `ButtonBinding`.
        let mut r6 = trimmed.rsplitn(6, '|');
        if let (Some(ctx_s), Some(trig_s), Some(btn_s), Some(occ_s), Some(vp_s), Some(dev_s)) = (
            r6.next(),
            r6.next(),
            r6.next(),
            r6.next(),
            r6.next(),
            r6.next(),
        ) && let (Some(context), Some(trigger), Some(button), Ok(occ_raw)) = (
            JoyContext::parse_ini_opt(ctx_s),
            JoyTriggerType::parse_ini_opt(trig_s),
            HidButtonId::from_token(btn_s),
            occ_s.trim().parse::<u8>(),
        ) {
            let dev_name = dev_s.trim();
            let vid_pid = HidDeviceKey::parse_vid_pid(vp_s);
            let occ = occ_raw.min(63);
            let device = if !dev_name.is_empty() || vid_pid.is_some() {
                Some(HidDeviceKey::new(dev_name, vid_pid, occ))
            } else {
                None
            };
            return Some(Self {
                action,
                button: ButtonBinding { device, button },
                trigger,
                context,
            });
        }
        // Legacy 5-field (`<dev>|<vp>|<occ>|<btn>|<trigger>`) fallback:
        let mut r5 = trimmed.rsplitn(5, '|');
        if let (Some(trig_s), Some(btn_s), Some(occ_s), Some(vp_s), Some(dev_s)) = (
            r5.next(),
            r5.next(),
            r5.next(),
            r5.next(),
            r5.next(),
        ) && let (Some(trigger), Some(button), Ok(occ_raw)) = (
            JoyTriggerType::parse_ini_opt(trig_s),
            HidButtonId::from_token(btn_s),
            occ_s.trim().parse::<u8>(),
        ) {
            let dev_name = dev_s.trim();
            let vid_pid = HidDeviceKey::parse_vid_pid(vp_s);
            let occ = occ_raw.min(63);
            let device = if !dev_name.is_empty() || vid_pid.is_some() {
                Some(HidDeviceKey::new(dev_name, vid_pid, occ))
            } else {
                None
            };
            return Some(Self {
                action,
                button: ButtonBinding { device, button },
                trigger,
                context: action.default_context(),
            });
        }
        let button = ButtonBinding::from_ini_value(trimmed)?;
        Some(Self {
            action,
            button,
            trigger: JoyTriggerType::Instant,
            context: action.default_context(),
        })
    }
}

/// Complete multi-USB sim-rig configuration persisted in `controls.ini`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SimRigConfig {
    pub steer: AxisBinding,
    pub throttle: AxisBinding,
    pub brake: AxisBinding,
    pub clutch: AxisBinding,
    pub handbrake: AxisBinding,
    pub hshifter: HShifterConfig,
    pub joy_to_key: Vec<JoyToKeyBinding>,
}

impl SimRigConfig {
    #[must_use]
    pub const fn axis(&self, kind: SimRigAxisKind) -> &AxisBinding {
        match kind {
            SimRigAxisKind::Steer => &self.steer,
            SimRigAxisKind::Throttle => &self.throttle,
            SimRigAxisKind::Brake => &self.brake,
            SimRigAxisKind::Clutch => &self.clutch,
            SimRigAxisKind::Handbrake => &self.handbrake,
        }
    }

    pub const fn axis_mut(&mut self, kind: SimRigAxisKind) -> &mut AxisBinding {
        match kind {
            SimRigAxisKind::Steer => &mut self.steer,
            SimRigAxisKind::Throttle => &mut self.throttle,
            SimRigAxisKind::Brake => &mut self.brake,
            SimRigAxisKind::Clutch => &mut self.clutch,
            SimRigAxisKind::Handbrake => &mut self.handbrake,
        }
    }

    #[must_use]
    pub fn joy_binding(&self, action: JoyAction) -> Option<&JoyToKeyBinding> {
        self.joy_to_key.iter().find(|b| b.action == action)
    }

    /// Sets a full [`JoyToKeyBinding`] (preserving explicit trigger & context), replacing any
    /// prior binding for `binding.action` and clearing only same-button, same-trigger conflicts
    /// whose context overlaps `binding.context` (`All` overlaps both `Driving` and `Menu`;
    /// disjoint `Driving` vs `Menu` coexist).
    pub fn set_joy_binding_full(&mut self, binding: JoyToKeyBinding) {
        self.joy_to_key.retain(|b| {
            let contexts_overlap = b.context == JoyContext::All
                || binding.context == JoyContext::All
                || b.context == binding.context;
            b.action != binding.action
                && !(b.button.same_target(&binding.button)
                    && b.trigger == binding.trigger
                    && contexts_overlap)
        });
        self.joy_to_key.push(binding);
    }

    /// Sets or clears the primary joy-to-key binding for `action`, clearing conflicting Instant
    /// bindings on the same `(device, button)` whose context overlaps `action.default_context()`
    /// (`All` overlaps both `Driving` and `Menu`; only disjoint `Driving` vs `Menu` coexist).
    pub fn set_joy_binding(&mut self, action: JoyAction, binding: Option<ButtonBinding>) {
        if let Some(btn) = binding {
            self.set_joy_binding_full(JoyToKeyBinding {
                action,
                button: btn,
                trigger: JoyTriggerType::Instant,
                context: action.default_context(),
            });
        } else {
            self.joy_to_key.retain(|b| b.action != action);
        }
    }

    /// Parses all optional `[AXIS::*]`, `[HSHIFTER]`, and `[JOY_TO_KEY]` sections from `doc`.
    /// Missing sections cleanly yield [`SimRigConfig::default()`].
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut out = Self::default();
        for kind in SimRigAxisKind::ALL {
            if let Some(sec) = doc.section(kind.ini_section()) {
                *out.axis_mut(kind) = AxisBinding::from_ini_section(sec);
            }
        }
        if let Some(sec) = doc.section("HSHIFTER") {
            out.hshifter = HShifterConfig::from_ini_section(sec);
        }
        if let Some(sec) = doc.section("JOY_TO_KEY") {
            for action in JoyAction::ALL {
                if let Some(raw) = sec.get_unescaped(action.ini_key())
                    && let Some(b) = JoyToKeyBinding::from_ini_value(action, &raw)
                {
                    out.joy_to_key.push(b);
                }
            }
        }
        out
    }

    /// Formats all `[AXIS::*]`, `[HSHIFTER]`, and `[JOY_TO_KEY]` INI sections.
    #[must_use]
    pub fn format_ini_sections(&self) -> String {
        let mut out = String::new();
        for kind in SimRigAxisKind::ALL {
            out.push_str(&self.axis(kind).format_ini_section(kind.ini_section()));
            out.push('\n');
        }
        out.push_str(&self.hshifter.format_ini_section());
        out.push('\n');
        out.push_str("[JOY_TO_KEY]\n");
        for action in JoyAction::ALL {
            let val = self
                .joy_binding(action)
                .map_or_else(|| "\"\"".to_string(), JoyToKeyBinding::to_ini_value);
            out.push_str(&format!("{} = {val}\n", action.ini_key()));
        }
        out
    }
}

/// Gearbox engagement style parsed from `Plugins/RBRControls/CarInfo.ini(.sample)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbrControlsEngagement {
    Synchro,
    Dogbox,
}

/// Single car entry from `Plugins/RBRControls/CarInfo.ini(.sample)` (`RBRControls.dll!0x1001a048`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RbrControlsCarEntry {
    /// Optional numeric `[Car<N>]` RSF/RBR car slot ID.
    pub car_slot: Option<u32>,
    /// Optional `car_name` comment/reference string (unused by `RBRControls.dll` itself).
    pub car_name: Option<String>,
    /// `Some(true)` = H-pattern (`1`), `Some(false)` = Sequential (`0`), `None` = omitted / `-1` (`AutoDetect`).
    pub h_pattern: Option<bool>,
    pub engagement: RbrControlsEngagement,
    pub dogleg: bool,
}

/// Parsed `Plugins/RBRControls/CarInfo.ini` (fallback `CarInfo.ini.sample`) gearbox catalog.
#[derive(Debug, Clone, Default)]
pub struct RbrControlsCarInfo {
    entries: Vec<(String, RbrControlsCarEntry)>,
}

impl RbrControlsCarInfo {
    /// Parses a `CarInfo.ini` / `CarInfo.ini.sample` document.
    #[must_use]
    pub fn from_ini(doc: &IniDoc) -> Self {
        let mut entries = Vec::new();
        for sec in doc.sections() {
            let sec_lower = sec.name.trim().to_ascii_lowercase();
            let Some(slot_str) = sec_lower.strip_prefix("car") else {
                continue;
            };
            let car_slot = slot_str.trim().parse::<u32>().ok();
            let car_name = sec
                .get_unescaped("car_name")
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty());
            if car_slot.is_none() && car_name.is_none() {
                continue;
            }
            // Exact `RBRControls.dll!0x1001a0dd`, `0x1001a440..0x1001a4c4`, `0x1001abfd..0x1001ac8c`,
            // `0x10033800..0x1003391c` (`A1-O1-8`): reads `h_pattern` and `dogleg` via base-10
            // `std::stoi`/`strtol` (throwing on non-numeric strings like `"true"` or `i32` overflow
            // to return default `-1` -> `AutoDetect` or `0` -> `false`).
            let parse_rbrcontrols_stoi = |raw: &str| -> Option<i32> {
                let s = raw.trim_start_matches(|c: char| c.is_ascii_whitespace());
                let b = s.as_bytes();
                let mut i = 0;
                if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
                    i += 1;
                }
                let digit_start = i;
                while i < b.len() && b[i].is_ascii_digit() {
                    i += 1;
                }
                if i == digit_start {
                    return None;
                }
                s[..i].parse::<i32>().ok()
            };
            let h_pattern = match sec
                .get_unescaped("h_pattern")
                .as_deref()
                .and_then(parse_rbrcontrols_stoi)
            {
                Some(0) => Some(false),
                Some(1) => Some(true),
                _ => None,
            };
            // `CarInfo.ini.sample:4`: `engagement: 0=synchro, 1=dog (default if missing)`.
            let engagement = match sec
                .get_unescaped("engagement")
                .as_deref()
                .and_then(parse_rbrcontrols_stoi)
            {
                Some(0) => RbrControlsEngagement::Synchro,
                _ => RbrControlsEngagement::Dogbox,
            };
            // `RBRControls.dll!0x1001ac87`: `test esi, esi; setne al` (non-zero int -> `true`,
            // non-numeric `"true"` throws -> default `0` -> `false`).
            let dogleg = sec
                .get_unescaped("dogleg")
                .as_deref()
                .and_then(parse_rbrcontrols_stoi)
                .unwrap_or(0)
                != 0;
            let norm = car_name
                .as_deref()
                .map(normalize_car_lookup_key)
                .unwrap_or_default();
            entries.push((
                norm,
                RbrControlsCarEntry {
                    car_slot,
                    car_name,
                    h_pattern,
                    engagement,
                    dogleg,
                },
            ));
        }
        Self { entries }
    }

    /// Loads `Plugins/RBRControls/CarInfo.ini` if present, falling back to `CarInfo.ini.sample`.
    #[must_use]
    pub fn load_from_game_root(game_root: &Path) -> Self {
        for rel in [
            "Plugins/RBRControls/CarInfo.ini",
            "Plugins/RBRControls/CarInfo.ini.sample",
        ] {
            if let Some(p) = crate::vfs::resolve_path_ci(game_root, rel)
                && let Ok(bytes) = fs::read(&p)
            {
                return Self::from_ini(&IniDoc::parse_utf8_or_latin1(&bytes));
            }
        }
        Self::default()
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Looks up a car's gearbox metadata strictly by numeric `[Car<N>]` RSF/RBR slot ID
    /// (`RBRControls.dll!0x1001a048..0x1001a5cb`).
    #[must_use]
    pub fn lookup_by_slot(&self, car_slot: u32) -> Option<&RbrControlsCarEntry> {
        self.entries
            .iter()
            .find(|(_, entry)| entry.car_slot == Some(car_slot))
            .map(|(_, entry)| entry)
    }

    /// Looks up a car's gearbox metadata preferring integer `[Car<N>]` slot ID when available,
    /// falling back to normalized name / chassis-token matching.
    #[must_use]
    pub fn lookup_slot_or_name(
        &self,
        car_slot: Option<u32>,
        car_name_or_pack: &str,
    ) -> Option<&RbrControlsCarEntry> {
        if let Some(slot) = car_slot
            && let Some(entry) = self.lookup_by_slot(slot)
        {
            return Some(entry);
        }
        self.lookup(car_name_or_pack)
    }

    /// Looks up a car's gearbox metadata by exact or normalized physics pack / display name.
    #[must_use]
    pub fn lookup(&self, car_name_or_pack: &str) -> Option<&RbrControlsCarEntry> {
        let needle = normalize_car_lookup_key(car_name_or_pack);
        if needle.is_empty() {
            return None;
        }
        // 1. Exact normalized match.
        if let Some((_, entry)) = self
            .entries
            .iter()
            .find(|(k, _)| !k.is_empty() && k == &needle)
        {
            return Some(entry);
        }
        // 2. Prefix / containment fuzzy match (handles e.g. `Fiat 126p Grp2` vs `Fiat 126 Grp2`).
        if let Some((_, entry)) = self
            .entries
            .iter()
            .filter(|(k, _)| !k.is_empty() && (k.contains(&needle) || needle.contains(k.as_str())))
            .max_by_key(|(k, _)| k.len().min(needle.len()))
        {
            return Some(entry);
        }
        // 3. Token-subset match (handles e.g. `[Car53]` `"Toyota Celica 2000GT(ST185) GrpA"`
        //    vs shipped physics folder `"Toyota Celica 2000GT-FOUR RC (ST185) GrpA"`).
        let needle_tokens = tokenize_car_lookup(car_name_or_pack);
        if needle_tokens.len() < 2 {
            return None;
        }
        self.entries
            .iter()
            .filter_map(|(_, entry)| {
                let raw = entry.car_name.as_deref()?;
                let cand_tokens = tokenize_car_lookup(raw);
                if cand_tokens.len() < 2 {
                    return None;
                }
                let (smaller, larger) = if cand_tokens.len() <= needle_tokens.len() {
                    (&cand_tokens, &needle_tokens)
                } else {
                    (&needle_tokens, &cand_tokens)
                };
                if smaller.iter().all(|t| larger.iter().any(|u| u == t)) {
                    let score: usize = smaller.iter().map(String::len).sum();
                    Some((smaller.len(), score, entry))
                } else {
                    None
                }
            })
            .max_by_key(|(cnt, score, _)| (*cnt, *score))
            .map(|(_, _, entry)| entry)
    }
}

fn tokenize_car_lookup(raw: &str) -> Vec<String> {
    let mut tokens = Vec::new();
    let mut cur = String::new();
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            cur.push(ch.to_ascii_lowercase());
        } else if !cur.is_empty() {
            tokens.push(std::mem::take(&mut cur));
        }
    }
    if !cur.is_empty() {
        tokens.push(cur);
    }
    tokens
}

fn sanitize_device_name(raw: &str) -> String {
    raw.chars()
        .filter(|&c| c != '\0' && c != '\r' && c != '\n')
        .collect::<String>()
        .trim()
        .to_string()
}

fn normalize_car_lookup_key(raw: &str) -> String {
    raw.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn axis_calibration_bipolar_unipolar_combined_and_adversarial_sanitization() {
        // Bipolar steering: deadzone, saturation, invert, exponent curve.
        let steer = AxisCalibration {
            deadzone: 0.10,
            saturation: 0.90,
            invert: false,
            curve: 2.0,
            rest_baseline: 0.0,
            combined_half: CombinedHalf::Full,
        };
        assert_eq!(steer.calibrate_bipolar(0.05), 0.0);
        assert_eq!(steer.calibrate_bipolar(-0.10), 0.0);
        assert!((steer.calibrate_bipolar(0.50) - 0.25).abs() < 1e-5);
        assert!((steer.calibrate_bipolar(-0.50) + 0.25).abs() < 1e-5);
        assert!((steer.calibrate_bipolar(0.90) - 1.0).abs() < 1e-5);
        assert!((steer.calibrate_bipolar(-0.95) + 1.0).abs() < 1e-5);
        assert_eq!(steer.calibrate_bipolar(f32::NAN), 0.0);

        let inv_steer = AxisCalibration {
            invert: true,
            ..steer
        };
        assert!((inv_steer.calibrate_bipolar(0.50) + 0.25).abs() < 1e-5);

        // Unipolar inverted full pedal: resting +1.0 -> 0.0, full press -1.0 -> 1.0.
        let inv_pedal = AxisCalibration {
            deadzone: 0.05,
            saturation: 0.95,
            invert: true,
            curve: 1.0,
            rest_baseline: 1.0,
            combined_half: CombinedHalf::Full,
        };
        assert_eq!(inv_pedal.calibrate_unipolar(1.0, false), 0.0);
        assert!((inv_pedal.calibrate_unipolar(-1.0, false) - 1.0).abs() < 1e-5);
        assert!((inv_pedal.calibrate_unipolar(0.0, false) - 0.5).abs() < 1e-5);

        // Combined pedals: PositiveHalf / NegativeHalf split cleanly.
        let comb_pos = AxisCalibration {
            combined_half: CombinedHalf::PositiveHalf,
            ..AxisCalibration::default()
        };
        let comb_neg = AxisCalibration {
            combined_half: CombinedHalf::NegativeHalf,
            ..AxisCalibration::default()
        };
        assert_eq!(comb_pos.calibrate_unipolar(-0.6, false), 0.0);
        assert!((comb_pos.calibrate_unipolar(0.6, false) - 0.6).abs() < 1e-5);
        assert_eq!(comb_neg.calibrate_unipolar(0.6, false), 0.0);
        assert!((comb_neg.calibrate_unipolar(-0.6, false) - 0.6).abs() < 1e-5);

        // Degenerate / NaN calibration fields clamp cleanly with span >= 0.10.
        let bad = AxisCalibration {
            deadzone: 0.44,
            saturation: 0.45,
            invert: false,
            curve: f32::INFINITY,
            rest_baseline: f32::NAN,
            combined_half: CombinedHalf::Full,
        }
        .sanitized();
        assert!((bad.deadzone - 0.44).abs() < 1e-5);
        assert!(bad.saturation >= bad.deadzone + MIN_AXIS_SPAN - 1e-5);
        assert_eq!(bad.curve, 1.0);
        assert_eq!(bad.rest_baseline, 0.0);
    }

    #[test]
    fn sim_rig_config_ini_roundtrip_utf8_and_adversarial_clamping() {
        let mut cfg = SimRigConfig::default();
        cfg.steer.device = Some(HidDeviceKey::new("Moza R9; Base 日本語", Some((0x346e, 0x0002)), 0));
        cfg.steer.axis = Some(HidAxisId::RawCode(0x0001_0030));
        cfg.steer.cal = AxisCalibration {
            deadzone: 0.02,
            saturation: 0.96,
            invert: true,
            curve: 1.25,
            rest_baseline: 0.0,
            combined_half: CombinedHalf::Full,
        };
        cfg.brake.device = Some(HidDeviceKey::new("Heusinkveld Sprint", Some((0x30b7, 0x1001)), 1));
        cfg.brake.axis = Some(HidAxisId::Mapped(MappedAxis::LeftZ));
        cfg.brake.cal.invert = true;
        cfg.brake.cal.rest_baseline = 1.0;

        cfg.hshifter.enabled = true;
        cfg.hshifter.mode = HShifterMode::HPattern;
        cfg.hshifter.release_to_neutral = true;
        cfg.hshifter.clutch_bite = SimRigClutchBite::Synchro;
        cfg.hshifter.clutch_bite_threshold = 0.65;
        cfg.hshifter.seq_debounce_ms = 80;
        cfg.hshifter.set_gate(
            0,
            Some(ButtonBinding {
                device: Some(HidDeviceKey::new("TH8A Shifter", None, 0)),
                button: HidButtonId::RawCode(0x0009_0007),
            }),
        );
        cfg.hshifter.set_gate(
            1,
            Some(ButtonBinding {
                device: Some(HidDeviceKey::new("TH8A Shifter", None, 0)),
                button: HidButtonId::Mapped(MappedButton::South),
            }),
        );
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::PacenoteEarlier,
            button: ButtonBinding {
                device: Some(HidDeviceKey::new("Button Box", None, 0)),
                button: HidButtonId::AxisThreshold {
                    axis: HidAxisId::Mapped(MappedAxis::DPadY),
                    positive: true,
                    threshold: 0.5,
                },
            },
            trigger: JoyTriggerType::ShortHold,
            context: JoyContext::Driving,
        });

        let text = cfg.format_ini_sections();
        let parsed = SimRigConfig::from_ini(&IniDoc::parse_utf8_or_latin1(text.as_bytes()));
        assert_eq!(parsed, cfg);

        // Adversarial INI values clamp safely without panic or NaN.
        let adv = r#"
[AXIS::STEER]
deadzone = NaN
saturation = -5.0
curve = Infinity
[AXIS::BRAKE]
deadzone = 0.44
saturation = 0.45
[HSHIFTER]
clutch_bite_mode = bogus
clutch_bite_threshold = -2.0
seq_debounce_ms = 99999
"#;
        let adv_cfg = SimRigConfig::from_ini(&IniDoc::parse_utf8_or_latin1(adv.as_bytes()));
        assert_eq!(adv_cfg.steer.cal.deadzone, 0.0);
        assert!(adv_cfg.steer.cal.saturation >= MIN_AXIS_SPAN);
        assert_eq!(adv_cfg.steer.cal.curve, 1.0);
        assert!(adv_cfg.brake.cal.saturation >= adv_cfg.brake.cal.deadzone + MIN_AXIS_SPAN - 1e-5);
        assert_eq!(adv_cfg.hshifter.clutch_bite, SimRigClutchBite::Off);
        assert!((adv_cfg.hshifter.clutch_bite_threshold - 0.05).abs() < 1e-5);
        assert_eq!(adv_cfg.hshifter.seq_debounce_ms, 500);
    }

    #[test]
    fn parses_shipped_rbrcontrols_car_info_sample() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Plugins/RBRControls/CarInfo.ini.sample").is_file() {
            return;
        }
        let info = RbrControlsCarInfo::load_from_game_root(&root);
        assert!(info.len() >= 90, "expected >= 90 cars, got {}", info.len());

        let fiat = info.lookup("Fiat 126 Grp2").expect("Fiat 126 Grp2");
        assert_eq!(fiat.h_pattern, Some(true));
        assert_eq!(fiat.engagement, RbrControlsEngagement::Synchro);
        assert!(!fiat.dogleg);

        let gc8 = info
            .lookup("Subaru Impreza GC8 555 GrpA")
            .expect("Impreza GC8 555");
        assert_eq!(gc8.h_pattern, Some(true));
        assert_eq!(gc8.engagement, RbrControlsEngagement::Dogbox);
        assert!(!gc8.dogleg);

        let ascona = info.lookup("Opel Ascona 400 Grp4").expect("Opel Ascona 400");
        assert_eq!(ascona.h_pattern, Some(true));
        assert_eq!(ascona.engagement, RbrControlsEngagement::Synchro);
        assert!(ascona.dogleg);

        let fiesta = info.lookup("Ford Fiesta R5").expect("Ford Fiesta R5");
        assert_eq!(fiesta.h_pattern, Some(false));

        // A1-O2-2: token-subset match finds `[Car53]` `"Toyota Celica 2000GT(ST185) GrpA"` from
        // shipped physics folder `"Toyota Celica 2000GT-FOUR RC (ST185) GrpA"`, and slot lookup works.
        let celica = info
            .lookup("Toyota Celica 2000GT-FOUR RC (ST185) GrpA")
            .expect("A1-O2-2: Celica ST185 token match");
        assert_eq!(celica.car_slot, Some(53));
        assert_eq!(celica.h_pattern, Some(true));
        assert_eq!(info.lookup_by_slot(53), Some(celica));

        // A1-O2-2: `[Car77]` without `car_name` & omitted `h_pattern` must be retained as `None` (AutoDetect).
        let partial_doc = IniDoc::parse_str("[Car77]\nengagement = 0\ndogleg = 1\n[Car78]\nh_pattern = -1\n");
        let partial = RbrControlsCarInfo::from_ini(&partial_doc);
        let c77 = partial.lookup_by_slot(77).expect("nameless [Car77] retained");
        assert_eq!(c77.car_name, None);
        assert_eq!(c77.h_pattern, None);
        assert_eq!(c77.engagement, RbrControlsEngagement::Synchro);
        assert!(c77.dogleg);
        let c78 = partial.lookup_by_slot(78).expect("[Car78] with h_pattern=-1 retained");
        assert_eq!(c78.h_pattern, None);

        // TOS-2: `lookup_slot_or_name` prioritizes exact `car_slot` over name fallback and falls
        // back to name when `car_slot` is `None` or unmatched.
        assert_eq!(partial.lookup_slot_or_name(Some(77), "Ford Fiesta R5"), Some(c77));
        assert_eq!(info.lookup_slot_or_name(Some(53), "Ford Fiesta R5"), Some(celica));
        assert_eq!(info.lookup_slot_or_name(Some(9999), "Ford Fiesta R5"), Some(fiesta));
        assert_eq!(info.lookup_slot_or_name(None, "Ford Fiesta R5"), Some(fiesta));

        // A6-R2-3: UI-bound Pause/Replay actions default to `JoyContext::All`.
        for act in [
            JoyAction::Pause,
            JoyAction::CycleCamera,
            JoyAction::RestartStage,
            JoyAction::PacenoteEarlier,
            JoyAction::PacenoteLater,
        ] {
            assert_eq!(act.default_context(), JoyContext::All, "{act:?} default_context");
        }
        assert_eq!(JoyAction::Wipers.default_context(), JoyContext::Driving);

        // Batch (2, 2) A1 fix: `set_joy_binding` must clear overlapping `Driving` <-> `All`
        // Instant conflicts in both directions while keeping disjoint `Driving` vs `Menu` intact.
        let btn = ButtonBinding {
            device: Some(HidDeviceKey::new("WheelBox", None, 0)),
            button: HidButtonId::RawCode(9),
        };
        let mut cfg_j = SimRigConfig::default();
        cfg_j.set_joy_binding(JoyAction::Wipers, Some(btn.clone()));
        assert!(cfg_j.joy_binding(JoyAction::Wipers).is_some());
        cfg_j.set_joy_binding(JoyAction::CycleCamera, Some(btn.clone()));
        assert!(
            cfg_j.joy_binding(JoyAction::Wipers).is_none()
                && cfg_j.joy_binding(JoyAction::CycleCamera).is_some(),
            "All action CycleCamera must clear overlapping Driving action Wipers on the same button"
        );
        cfg_j.set_joy_binding(JoyAction::Wipers, Some(btn.clone()));
        assert!(
            cfg_j.joy_binding(JoyAction::CycleCamera).is_none()
                && cfg_j.joy_binding(JoyAction::Wipers).is_some(),
            "Driving action Wipers must clear overlapping All action CycleCamera on the same button"
        );
        // Disjoint Menu-only binding coexists with Driving Wipers, but is cleared by All Pause.
        cfg_j.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::Headlights,
            button: btn.clone(),
            trigger: JoyTriggerType::Instant,
            context: JoyContext::Menu,
        });
        cfg_j.set_joy_binding(JoyAction::Wipers, Some(btn.clone()));
        assert!(
            cfg_j.joy_binding(JoyAction::Headlights).is_some(),
            "Driving binding must preserve disjoint Menu-only binding on same button"
        );
        cfg_j.set_joy_binding(JoyAction::Pause, Some(btn));
        assert!(
            cfg_j.joy_binding(JoyAction::Headlights).is_none()
                && cfg_j.joy_binding(JoyAction::Wipers).is_none()
                && cfg_j.joy_binding(JoyAction::Pause).is_some(),
            "All binding Pause must clear both Driving and Menu bindings on the same button"
        );
    }

    #[test]
    fn audit_b_f4_dogleg_rejects_gate_above_max_gear_and_f5_pipe_device_name_roundtrips() {
        // F-4: 4-speed car (`max_gear = 5`: R=0, N=1, 1st=2..4th=5) in dogleg mode maps gates
        // 2..=5 to 1st..=4th and rejects gate 1 (unused dogleg slot) and gate 6 (> max_gear).
        assert_eq!(HShifterConfig::gate_index_to_gear(0, true, 5), Some(0));
        assert_eq!(HShifterConfig::gate_index_to_gear(1, true, 5), None);
        assert_eq!(HShifterConfig::gate_index_to_gear(2, true, 5), Some(2));
        assert_eq!(HShifterConfig::gate_index_to_gear(5, true, 5), Some(5));
        assert_eq!(HShifterConfig::gate_index_to_gear(6, true, 5), None);
        // 5-speed car (`max_gear = 6`) still maps gate 6 -> 5th gear (`Some(6)`).
        assert_eq!(HShifterConfig::gate_index_to_gear(6, true, 6), Some(6));

        // F-5: USB HID device name containing literal `|` round-trips losslessly across axis,
        // H-shifter gate (`ButtonBinding`), and `JoyToKeyBinding`, preserving `match_score == 4`.
        let dev = HidDeviceKey::new("Simucube|Box|Pro", None, 0);
        let mut cfg = SimRigConfig::default();
        cfg.steer.device = Some(dev.clone());
        cfg.steer.axis = Some(HidAxisId::RawCode(0x0001_0030));
        cfg.hshifter.set_gate(
            2,
            Some(ButtonBinding {
                device: Some(dev.clone()),
                button: HidButtonId::Mapped(MappedButton::South),
            }),
        );
        cfg.joy_to_key.push(JoyToKeyBinding {
            action: JoyAction::Pause,
            button: ButtonBinding {
                device: Some(dev.clone()),
                button: HidButtonId::RawCode(0x0009_000A),
            },
            trigger: JoyTriggerType::LongHold,
            context: JoyContext::All,
        });
        let text = cfg.format_ini_sections();
        let parsed = SimRigConfig::from_ini(&IniDoc::parse_utf8_or_latin1(text.as_bytes()));
        assert_eq!(parsed, cfg);
        let gate_dev = parsed.hshifter.gates[2].as_ref().unwrap().device.as_ref().unwrap();
        assert_eq!(gate_dev.match_score(&dev), 4);
        assert_eq!(parsed.steer.device.as_ref(), Some(gate_dev));
    }

    #[test]
    fn stage1b2_l11_clutch_bite_threshold_matches_rbrcontrols_ctor() {
        assert!(
            (DEFAULT_CLUTCH_BITE_THRESHOLD - 0.35).abs() < 1e-6,
            "RBRControls.dll!0x10003497 initializes ClutchThreshold to 0.35f (0x3eb33333), got {DEFAULT_CLUTCH_BITE_THRESHOLD}"
        );
    }
}
