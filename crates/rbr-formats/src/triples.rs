//! Clean-room parser, serializer, and per-car horizon persistence for `openRBRTriples` (v0.3.2).
//!
//! All keys, defaults, validation errors, and camera-section mappings are derived from
//! `Plugins/openRBRTriples.dll` (`0x10024470..0x10024fe0`, `0x100311f0..0x10031950`,
//! `0x10036ed0`, `0x10038ad0`, `0x10039130`).

use std::collections::BTreeMap;
use std::path::Path;

use crate::toml_mini::{TomlValue, parse_toml_document};
use crate::{FormatError, Result};

/// Per-car camera INI key written by `openRBRTriples` (`0x10038ad0` / `0x10039130`).
pub const TRIPLES_HORIZON_INI_KEY: &str = "openRBRTriples_horizonAdjustment";

/// Side-monitor half-refresh policy combining `side_monitors_half_hz` and
/// `side_monitors_half_hz_btb_only`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TriplesHalfHzMode {
    /// Render side monitors every frame (`side_monitors_half_hz = false`).
    Off,
    /// Alternate left/right side monitor updates on all stages.
    On,
    /// Alternate left/right side monitor updates only on BTB stages (retail default).
    #[default]
    BtbOnly,
}

impl TriplesHalfHzMode {
    #[must_use]
    pub const fn from_flags(half_hz: bool, btb_only: bool) -> Self {
        if !half_hz {
            Self::Off
        } else if btb_only {
            Self::BtbOnly
        } else {
            Self::On
        }
    }

    #[must_use]
    pub const fn to_flags(self) -> (bool, bool) {
        match self {
            Self::Off => (false, false),
            Self::On => (true, false),
            Self::BtbOnly => (true, true),
        }
    }

    /// Retail Right-arrow cycle (`openRBRTriples.dll!0x1003bc8a` -> `0x10034500(1)`):
    /// `OFF -> BTB only -> ON -> OFF`.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Off => Self::BtbOnly,
            Self::BtbOnly => Self::On,
            Self::On => Self::Off,
        }
    }

    /// Retail Left-arrow cycle (`openRBRTriples.dll!0x1003bb9c` -> `0x10034500(0)`):
    /// `OFF -> ON -> BTB only -> OFF`.
    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Off => Self::On,
            Self::On => Self::BtbOnly,
            Self::BtbOnly => Self::Off,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::On => "ON",
            Self::BtbOnly => "BTB only",
        }
    }
}

/// One monitor definition inside `[screen.center]`, `[screen.left]`, or `[screen.right]`
/// (`0x38`-byte `Screen` struct in `openRBRTriples.dll`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriplesScreenConfig {
    /// Desktop X position in pixels.
    pub x: i32,
    /// Vertical destination offset in pixels inside the composite triple framebuffer.
    pub y: i32,
    /// Screen width in pixels.
    pub w: i32,
    /// Screen height in pixels.
    pub h: i32,
    /// Source crop X origin in pixels inside the `center.w x center.h` render target.
    pub cropx: i32,
    /// Source crop Y origin in pixels inside the `center.w x center.h` render target.
    pub cropy: i32,
    /// Bezel correction yaw offset in degrees (added onto `hfov` for side screens).
    pub angle: f64,
    /// Dimensionless asymmetric inner-edge frustum shift in units of full width `2 * r`.
    pub fov: f64,
    /// Dimensionless vertical tangent horizon shift multiplied by `z_near`.
    pub horizon: f64,
}

impl Default for TriplesScreenConfig {
    fn default() -> Self {
        Self {
            x: 0,
            y: 0,
            w: 0,
            h: 0,
            cropx: 0,
            cropy: 0,
            angle: 0.0,
            fov: 0.0,
            horizon: 0.0,
        }
    }
}

/// Matches `openRBRTriples.dll!0x1001b480..0x1001b4df` (`toml++` `value_retrieval_helper<bool>`):
/// accepts `Bool` AND coerces `Int64(0) -> false`, non-zero `Int64 -> true`.
fn toml_value_as_bool_triples(v: &TomlValue) -> Option<bool> {
    match v {
        TomlValue::Bool(b) => Some(*b),
        TomlValue::Int(i) => Some(*i != 0),
        _ => None,
    }
}

/// Matches `openRBRTriples.dll!0x1001b400..0x1001b473` (`toml++` `value_retrieval_helper<double>`):
/// accepts `Float` AND `Int64` in exact 53-bit IEEE-754 `f64` range `[-(1<<53), +(1<<53)]`.
fn toml_value_as_f64_triples(v: &TomlValue) -> Option<f64> {
    const MAX_EXACT_F64_INT: i64 = 1i64 << 53;
    match v {
        TomlValue::Float(f) => Some(*f),
        TomlValue::Int(i) if (-MAX_EXACT_F64_INT..=MAX_EXACT_F64_INT).contains(i) => {
            Some(*i as f64)
        }
        _ => None,
    }
}

/// Matches `openRBRTriples.dll!0x1001b320..0x1001b3ef` (`toml++` `value_retrieval_helper<int32_t>`):
/// accepts `Int64` in `i32` range, exact-integer `Float` in `i32` range (rejecting fractional floats),
/// and `Bool(b) -> b as i32`.
fn toml_value_as_i32_triples(v: &TomlValue) -> Option<i32> {
    match v {
        TomlValue::Int(i) => i32::try_from(*i).ok(),
        TomlValue::Float(f)
            if f.is_finite()
                && f.fract() == 0.0
                && *f >= f64::from(i32::MIN)
                && *f <= f64::from(i32::MAX) =>
        {
            Some(*f as i32)
        }
        TomlValue::Bool(b) => Some(i32::from(*b)),
        _ => None,
    }
}

/// Exact x86 `vcvttsd2si` (`openRBRTriples.dll!0x10023058, 0x100230be..0x100230ce`):
/// truncates toward zero and yields `i32::MIN` (`0x8000_0000` integer indefinite) on overflow/NaN.
fn vcvttsd2si_i32(v: f64) -> i32 {
    if v.is_finite() && v >= f64::from(i32::MIN) && v < 2_147_483_648.0 {
        v as i32
    } else {
        i32::MIN
    }
}

impl TriplesScreenConfig {
    fn from_table(tbl: &BTreeMap<String, TomlValue>) -> Self {
        // Retail `openRBRTriples.dll!0x10022f80..0x10023104` (`A1-O1-3`):
        // - `x/y/w/h` use `0x1001b520` (`value_or<double>`) + `vcvttsd2si`;
        // - `cropx/cropy` use `0x1001b4f0` (`value_or<int32_t>`);
        // - `angle/fov/horizon` use `0x1001b520` (`value_or<double>`).
        let as_double_trunc_i32 = |key: &str| -> Option<i32> {
            tbl.get(key)
                .and_then(toml_value_as_f64_triples)
                .map(vcvttsd2si_i32)
        };
        let as_exact_i32 = |key: &str| -> Option<i32> {
            tbl.get(key).and_then(toml_value_as_i32_triples)
        };
        let mut s = Self::default();
        if let Some(v) = as_double_trunc_i32("x") {
            s.x = v;
        }
        if let Some(v) = as_double_trunc_i32("y") {
            s.y = v;
        }
        if let Some(v) = as_double_trunc_i32("w") {
            s.w = v;
        }
        if let Some(v) = as_double_trunc_i32("h") {
            s.h = v;
        }
        if let Some(v) = as_exact_i32("cropx") {
            s.cropx = v;
        }
        if let Some(v) = as_exact_i32("cropy") {
            s.cropy = v;
        }
        if let Some(v) = tbl.get("angle").and_then(toml_value_as_f64_triples) {
            s.angle = v;
        }
        if let Some(v) = tbl.get("fov").and_then(toml_value_as_f64_triples) {
            s.fov = v;
        }
        if let Some(v) = tbl.get("horizon").and_then(toml_value_as_f64_triples) {
            s.horizon = v;
        }
        s
    }

    fn write_toml_section(&self, out: &mut String, name: &str) {
        use std::fmt::Write;
        let _ = writeln!(out, "[screen.{name}]");
        let _ = writeln!(out, "x = {}", self.x);
        let _ = writeln!(out, "y = {}", self.y);
        let _ = writeln!(out, "w = {}", self.w);
        let _ = writeln!(out, "h = {}", self.h);
        let _ = writeln!(out, "cropx = {}", self.cropx);
        let _ = writeln!(out, "cropy = {}", self.cropy);
        let _ = writeln!(out, "angle = {:.6}", self.angle);
        let _ = writeln!(out, "fov = {:.6}", self.fov);
        let _ = writeln!(out, "horizon = {:.6}", self.horizon);
    }
}

/// Complete `Plugins/openRBRTriples.toml` configuration (`openRBRTriples.dll` v0.3.2).
#[derive(Debug, Clone, PartialEq)]
pub struct TriplesConfig {
    /// Retail default `true` (`0x10024be9`): limits MSAA to the center screen.
    pub anti_alias_center_screen_only: bool,
    /// Retail default `true` (`0x10024c28`): alternates left/right screen updates at half FPS.
    pub side_monitors_half_hz: bool,
    /// Retail default `true` (`0x10024c6d`): restricts half-Hz updates to BTB stages.
    pub side_monitors_half_hz_btb_only: bool,
    /// Required `[screen.center]` definition (screen index `0`).
    pub center: TriplesScreenConfig,
    /// Optional `[screen.left]` definition (screen index `1`).
    pub left: Option<TriplesScreenConfig>,
    /// Optional `[screen.right]` definition (screen index `2`).
    pub right: Option<TriplesScreenConfig>,
}

impl Default for TriplesConfig {
    fn default() -> Self {
        Self::default_triple(1920, 1080)
    }
}

impl TriplesConfig {
    /// Builds a symmetric 3-monitor side-by-side configuration with per-screen size `w x h`.
    #[must_use]
    pub fn default_triple(screen_w: i32, screen_h: i32) -> Self {
        let w = screen_w.max(1);
        let h = screen_h.max(1);
        Self {
            anti_alias_center_screen_only: true,
            side_monitors_half_hz: true,
            side_monitors_half_hz_btb_only: true,
            center: TriplesScreenConfig {
                x: w,
                y: 0,
                w,
                h,
                ..TriplesScreenConfig::default()
            },
            left: Some(TriplesScreenConfig {
                x: 0,
                y: 0,
                w,
                h,
                ..TriplesScreenConfig::default()
            }),
            right: Some(TriplesScreenConfig {
                x: w.saturating_mul(2),
                y: 0,
                w,
                h,
                ..TriplesScreenConfig::default()
            }),
        }
    }

    #[must_use]
    pub const fn half_hz_mode(&self) -> TriplesHalfHzMode {
        TriplesHalfHzMode::from_flags(
            self.side_monitors_half_hz,
            self.side_monitors_half_hz_btb_only,
        )
    }

    pub fn set_half_hz_mode(&mut self, mode: TriplesHalfHzMode) {
        let (half, btb) = mode.to_flags();
        self.side_monitors_half_hz = half;
        self.side_monitors_half_hz_btb_only = btb;
    }

    /// Parses `openRBRTriples.toml`, enforcing the exact validation rules of `openRBRTriples.dll`.
    pub fn parse_toml(input: &str) -> Result<Self> {
        let root = parse_toml_document("openRBRTriples.toml", input)?;
        // Retail `0x10024911..0x10024939`: empty TOML falls back to default config.
        if root.is_empty() {
            return Ok(Self::default());
        }
        let anti_alias_center_screen_only = root
            .get("anti_alias_center_screen_only")
            .and_then(toml_value_as_bool_triples)
            .unwrap_or(true);
        let side_monitors_half_hz = root
            .get("side_monitors_half_hz")
            .and_then(toml_value_as_bool_triples)
            .unwrap_or(true);
        let side_monitors_half_hz_btb_only = root
            .get("side_monitors_half_hz_btb_only")
            .and_then(toml_value_as_bool_triples)
            .unwrap_or(true);

        let screen_val = root.get("screen").ok_or_else(|| FormatError::InvalidData {
            context: "openRBRTriples.toml",
            detail: "openRBRTriples.toml is invalid. No center screen defined.".to_string(),
        })?;
        let screen_tbl = screen_val.as_table().ok_or_else(|| FormatError::InvalidData {
            context: "openRBRTriples.toml",
            detail: "Key 'screen' must be a table".to_string(),
        })?;
        let center_tbl = screen_tbl
            .get("center")
            .and_then(TomlValue::as_table)
            .ok_or_else(|| FormatError::InvalidData {
                context: "openRBRTriples.toml",
                detail: "openRBRTriples.toml is invalid. No center screen defined.".to_string(),
            })?;

        let center = TriplesScreenConfig::from_table(center_tbl);
        let left = screen_tbl
            .get("left")
            .and_then(TomlValue::as_table)
            .map(TriplesScreenConfig::from_table);
        let right = screen_tbl
            .get("right")
            .and_then(TomlValue::as_table)
            .map(TriplesScreenConfig::from_table);

        Ok(Self {
            anti_alias_center_screen_only,
            side_monitors_half_hz,
            side_monitors_half_hz_btb_only,
            center,
            left,
            right,
        })
    }

    /// Loads `Plugins/openRBRTriples.toml` from disk.
    pub fn load_from_path(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)?;
        Self::parse_toml(&text)
    }

    /// Serializes to deterministic TOML matching `openRBRTriples.dll` (`0x100311f0`).
    #[must_use]
    pub fn to_toml(&self) -> String {
        use std::fmt::Write;
        let mut out = String::with_capacity(512);
        let _ = writeln!(
            out,
            "anti_alias_center_screen_only = {}",
            self.anti_alias_center_screen_only
        );
        let _ = writeln!(out, "side_monitors_half_hz = {}", self.side_monitors_half_hz);
        let _ = writeln!(
            out,
            "side_monitors_half_hz_btb_only = {}",
            self.side_monitors_half_hz_btb_only
        );
        out.push('\n');
        self.center.write_toml_section(&mut out, "center");
        if let Some(left) = &self.left {
            out.push('\n');
            left.write_toml_section(&mut out, "left");
        }
        if let Some(right) = &self.right {
            out.push('\n');
            right.write_toml_section(&mut out, "right");
        }
        out
    }

    /// Total composite width of enabled monitors in pixels.
    #[must_use]
    pub fn composite_width(&self) -> i32 {
        let mut sum = self.center.w.max(1);
        if let Some(l) = self.left {
            sum = sum.saturating_add(l.w.max(1));
        }
        if let Some(r) = self.right {
            sum = sum.saturating_add(r.w.max(1));
        }
        sum
    }

    /// Minimum desktop X origin across enabled screens (passed to `SetWindowPos` in retail).
    #[must_use]
    pub fn desktop_origin_x(&self) -> i32 {
        let mut min_x = self.center.x;
        if let Some(l) = self.left {
            min_x = min_x.min(l.x);
        }
        if let Some(r) = self.right {
            min_x = min_x.min(r.x);
        }
        min_x
    }
}

/// Maps RBR camera ID to its `<car>_personal.ini` section name per `openRBRTriples.dll!0x10036ed0`.
#[must_use]
pub const fn triples_camera_section(cam_id: u32) -> Option<&'static str> {
    match cam_id {
        1 => Some("Cam_external"),
        3 => Some("Cam_bonnet"),
        4 => Some("Cam_bonnet2"),
        5 => Some("Cam_internal"),
        _ => None,
    }
}

/// Reads `openRBRTriples_horizonAdjustment` for `cam_id` from a car INI text buffer.
#[must_use]
pub fn read_car_horizon_adjustment(ini_text: &str, cam_id: u32) -> Option<f32> {
    let want_section = triples_camera_section(cam_id)?;
    let ini_text = ini_text.strip_prefix('\u{feff}').unwrap_or(ini_text);
    let mut in_section = false;
    for raw_line in ini_text.lines() {
        let line = raw_line.split(';').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if let Some(sec) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            in_section = sec.trim().eq_ignore_ascii_case(want_section);
            continue;
        }
        if in_section
            && let Some((k, v)) = line.split_once('=')
            && k.trim().eq_ignore_ascii_case(TRIPLES_HORIZON_INI_KEY)
            && let Ok(parsed) = v.trim().parse::<f32>()
            && parsed.is_finite()
        {
            return Some(parsed);
        }
    }
    None
}

/// Updates or inserts `openRBRTriples_horizonAdjustment` inside `cam_id`'s INI section,
/// returning the updated INI text (unchanged if `cam_id` maps to `None`, e.g. `cam_id == 2`).
#[must_use]
pub fn write_car_horizon_adjustment(ini_text: &str, cam_id: u32, adj: f32) -> String {
    let Some(want_section) = triples_camera_section(cam_id) else {
        return ini_text.to_string();
    };
    let clean_adj = if adj.is_finite() { adj } else { 0.0 };
    let formatted_line = format!("{TRIPLES_HORIZON_INI_KEY} = {clean_adj:.6}");

    let mut out_lines: Vec<String> = Vec::new();
    let mut in_section = false;
    let mut section_found = false;
    let mut key_written = false;

    for (line_idx, raw_line) in ini_text.lines().enumerate() {
        let clean_raw = if line_idx == 0 {
            raw_line.strip_prefix('\u{feff}').unwrap_or(raw_line)
        } else {
            raw_line
        };
        let trimmed = clean_raw.split(';').next().unwrap_or("").trim();
        if let Some(sec) = trimmed.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            if in_section && !key_written {
                out_lines.push(formatted_line.clone());
                key_written = true;
            }
            in_section = sec.trim().eq_ignore_ascii_case(want_section);
            if in_section {
                section_found = true;
            }
            out_lines.push(raw_line.to_string());
            continue;
        }
        if in_section
            && let Some((k, _)) = trimmed.split_once('=')
            && k.trim().eq_ignore_ascii_case(TRIPLES_HORIZON_INI_KEY)
        {
            if !key_written {
                out_lines.push(formatted_line.clone());
                key_written = true;
            }
            continue;
        }
        out_lines.push(raw_line.to_string());
    }

    if in_section && !key_written {
        out_lines.push(formatted_line.clone());
    } else if !section_found {
        if !out_lines.is_empty() && !out_lines.last().is_some_and(String::is_empty) {
            out_lines.push(String::new());
        }
        out_lines.push(format!("[{want_section}]"));
        out_lines.push(formatted_line);
    }

    let mut res = out_lines.join("\n");
    res.push('\n');
    res
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triples_toml_roundtrip_and_defaults() {
        let src = r#"
# Sample openRBRTriples.toml
anti_alias_center_screen_only = false
side_monitors_half_hz = true
side_monitors_half_hz_btb_only = false

[screen.center]
x = 1920
y = 0
w = 1920
h = 1080
cropx = 0
cropy = 0
angle = 0.0
fov = 0.0
horizon = -0.025

[screen.left]
x = 0
y = 40
w = 1920
h = 1000
cropx = 12
cropy = 24
angle = 3.5
fov = 0.04
horizon = -0.025

[screen.right]
x = 3840
y = 40
w = 1920
h = 1000
cropx = 0
cropy = 24
angle = 3.5
fov = -0.04
horizon = -0.025
"#;
        let parsed = TriplesConfig::parse_toml(src).expect("parse valid openRBRTriples.toml");
        assert!(!parsed.anti_alias_center_screen_only);
        assert_eq!(parsed.half_hz_mode(), TriplesHalfHzMode::On);
        assert_eq!(parsed.center.w, 1920);
        assert_eq!(parsed.desktop_origin_x(), 0);
        assert_eq!(parsed.composite_width(), 5760);
        let left = parsed.left.expect("left screen");
        assert_eq!(left.cropx, 12);
        assert_eq!(left.cropy, 24);
        assert!((left.angle - 3.5).abs() < 1e-9);
        assert!((left.fov - 0.04).abs() < 1e-9);

        let serialized = parsed.to_toml();
        let reparsed = TriplesConfig::parse_toml(&serialized).expect("reparse serialized");
        assert_eq!(parsed, reparsed);
    }

    #[test]
    fn triples_validation_errors_match_retail_dll() {
        let err_missing_center =
            TriplesConfig::parse_toml("[screen.left]\nw = 1920\nh = 1080\n").unwrap_err();
        assert!(
            err_missing_center
                .to_string()
                .contains("No center screen defined"),
            "unexpected error: {err_missing_center}"
        );

        let err_screen_not_table = TriplesConfig::parse_toml("screen = 42\n").unwrap_err();
        assert!(
            err_screen_not_table
                .to_string()
                .contains("Key 'screen' must be a table"),
            "unexpected error: {err_screen_not_table}"
        );

        // Minimal center-only TOML uses retail true/true/true boolean defaults.
        let minimal = TriplesConfig::parse_toml("[screen.center]\nw = 1280\nh = 720\n")
            .expect("center-only");
        assert!(minimal.anti_alias_center_screen_only);
        assert!(minimal.side_monitors_half_hz);
        assert!(minimal.side_monitors_half_hz_btb_only);
        assert!(minimal.left.is_none());
        // Empty TOML falls back to default config (`0x10024911`), float screen geometry truncates
        // (`0x10022f80`), and `half_hz` Right-arrow cycle matches `0x10034500` (`Off -> BtbOnly -> On`).
        let empty = TriplesConfig::parse_toml("# comment only\n").expect("empty TOML default");
        assert_eq!(empty, TriplesConfig::default());
        let float_geom =
            TriplesConfig::parse_toml("[screen.center]\nx = 1920.9\nw = 1920.0\nh = 1080.0\n")
                .expect("float geometry");
        assert_eq!(float_geom.center.x, 1920);
        assert_eq!(float_geom.center.w, 1920);
        assert_eq!(float_geom.center.h, 1080);
        assert_eq!(TriplesHalfHzMode::Off.next(), TriplesHalfHzMode::BtbOnly);
        assert_eq!(TriplesHalfHzMode::BtbOnly.next(), TriplesHalfHzMode::On);
        assert_eq!(TriplesHalfHzMode::On.next(), TriplesHalfHzMode::Off);
        assert_eq!(TriplesHalfHzMode::Off.prev(), TriplesHalfHzMode::On);
    }

    #[test]
    fn triples_car_horizon_ini_section_mapping_and_roundtrip() {
        assert_eq!(triples_camera_section(1), Some("Cam_external"));
        assert_eq!(triples_camera_section(2), None);
        assert_eq!(triples_camera_section(3), Some("Cam_bonnet"));
        assert_eq!(triples_camera_section(4), Some("Cam_bonnet2"));
        assert_eq!(triples_camera_section(5), Some("Cam_internal"));

        let base_ini = "[Cam_internal]\nPos = -0.3 0.9 -0.5\n[Cam_bonnet]\nFOV = 1.2\n";
        let updated = write_car_horizon_adjustment(base_ini, 5, -0.0175);
        assert!((read_car_horizon_adjustment(&updated, 5).unwrap() + 0.0175).abs() < 1e-6);
        assert_eq!(read_car_horizon_adjustment(&updated, 3), None);
        assert_eq!(read_car_horizon_adjustment(&updated, 2), None);

        // Updating an existing value replaces it in place without duplicating keys.
        let updated2 = write_car_horizon_adjustment(&updated, 5, 0.042);
        assert_eq!(
            updated2.matches(TRIPLES_HORIZON_INI_KEY).count(),
            1,
            "must not duplicate key"
        );
        assert!((read_car_horizon_adjustment(&updated2, 5).unwrap() - 0.042).abs() < 1e-6);
        // Camera 2 is ignored unchanged.
        assert_eq!(write_car_horizon_adjustment(&updated2, 2, 0.5), updated2);
    }
}
