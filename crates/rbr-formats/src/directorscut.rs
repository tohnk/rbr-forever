//! 1:1 pure-Rust file format parsers & serializers for shipped `Plugins/DirectorsCut.dll` v1.0.0:
//! - `config.dc.ini` (`configVersion = "1.0.4"`, 7 sections / 33 keys, exact factory defaults)
//! - `hotkeys.dc.toml` (`version = "1.0.9"`, all 26 configurable hotkey bindings + VK display names)
//! - `data/language/eng.toml` (TOML tooltip/help/tutorial string table with `{ACTION}` substitution)
//! - `data/cache/views` (uncompressed FlatBuffers binary codec for the 9 persistent `CamView` slots)
//! - `Cars/Cars.ini` -> `<car>.ini` `[Point_Center]` / `[Cam_internal]` / `[Cam_external]` parser
//!
//! Provenance: directorscut_dll:0x100132a0, directorscut_dll:0x1001dbb0, directorscut_dll:0x10023fc0, directorscut_dll:0x10025a10, directorscut_dll:0x100260f0, directorscut_dll:0x10035a60, directorscut_dll:0x1003aa00, directorscut_dll:0x1003cf60, directorscut_dll:0x100936d0, directorscut_dll:0x100973c0

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::ini::{IniDoc, write_atomic_bytes};
use crate::toml_mini::{TomlValue, parse_toml_document};
use crate::vfs::resolve_path_ci;
use crate::{FormatError, Result};

/// Exact `config.dc.ini` `[General] configVersion` expected by `DirectorsCut.dll` (`0x10023fc0`).
pub const DC_CONFIG_VERSION: &str = "1.0.4";
/// Exact `hotkeys.dc.toml` top-level `version` expected by `DirectorsCut.dll` (`0x1003cf60`).
pub const DC_HOTKEYS_VERSION: &str = "1.0.9";
/// Exact `data/cache/views` FlatBuffers `version` string (`0x10025a10`).
pub const DC_VIEWS_VERSION: &str = "1.0.0";
/// Number of persistent camera view slots (`View 1` .. `View 9`, `0x100260f0`).
pub const DC_SAVED_VIEW_SLOTS: usize = 9;
/// Shipped plugin version displayed in the Plugin submenu (`0x100570c0`).
pub const DC_PLUGIN_VERSION: &str = "1.0.0";

/// Freecam control scheme (`[Freecam] type`, `.data 0x101010b8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcFreecamType {
    /// Legacy mouse wheel + drag control (`0`, factory default).
    #[default]
    Legacy = 0,
    /// Keyboard ESDF + T/G/R + mouse rotation/panning (`1`).
    Esdf = 1,
    /// XInput / gamepad controller (`2`).
    Xbox = 2,
}

impl DcFreecamType {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Esdf,
            2 => Self::Xbox,
            _ => Self::Legacy,
        }
    }

    #[must_use]
    pub const fn as_i32(self) -> i32 {
        self as i32
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Legacy => "Legacy",
            Self::Esdf => "ESDF",
            Self::Xbox => "XBOX",
        }
    }
}

/// Freecam physics mode (`[Freecam] mode`, `0 = Static`, `1 = Flying`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DcFreecamMode {
    /// Immediate stop on key release (`0`, factory default).
    #[default]
    Static = 0,
    /// Smooth momentum/inertia with zero-crossing stop latch (`1`).
    Flying = 1,
}

impl DcFreecamMode {
    #[must_use]
    pub const fn from_i32(v: i32) -> Self {
        if v == 1 { Self::Flying } else { Self::Static }
    }

    #[must_use]
    pub const fn as_i32(self) -> i32 {
        self as i32
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Static => "Static",
            Self::Flying => "Flying",
        }
    }
}

/// Resolved read-only shipped asset paths + writable user-state paths for `DirectorsCut`.
///
/// Shipped assets (`eng.toml`, `*.dds`, `*.wav`) are read case-insensitively from
/// `<game_root>/Plugins/DirectorsCut/data/`. Mutable config/hotkeys/views/logs are written
/// atomically under `<saves_dir>/directorscut/` so `<game_root>` (`out/rbr_game/`) stays read-only.
#[derive(Debug, Clone)]
pub struct DcPaths {
    pub shipped_plugin_dir: Option<PathBuf>,
    pub user_dir: PathBuf,
}

impl DcPaths {
    #[must_use]
    pub fn new(game_root: Option<&Path>, saves_dir: &Path) -> Self {
        let shipped_plugin_dir = game_root
            .and_then(|root| resolve_path_ci(root, "Plugins/DirectorsCut"))
            .filter(|p| p.is_dir());
        Self {
            shipped_plugin_dir,
            user_dir: saves_dir.join("directorscut"),
        }
    }

    #[must_use]
    pub fn user_config_path(&self) -> PathBuf {
        self.user_dir.join("config.dc.ini")
    }

    #[must_use]
    pub fn user_hotkeys_path(&self) -> PathBuf {
        self.user_dir.join("hotkeys.dc.toml")
    }

    #[must_use]
    pub fn user_views_path(&self) -> PathBuf {
        self.user_dir.join("data").join("cache").join("views")
    }

    #[must_use]
    pub fn user_log_path(&self) -> PathBuf {
        self.user_dir.join("logs").join("DirectorsCut.log")
    }

    /// Resolves a read-only shipped asset under `<game_root>/Plugins/DirectorsCut/<rel>`.
    #[must_use]
    pub fn resolve_shipped_asset(&self, rel: &str) -> Option<PathBuf> {
        let base = self.shipped_plugin_dir.as_deref()?;
        resolve_path_ci(base, rel).filter(|p| p.is_file())
    }

    /// Resolves a config/hotkey/views path for reading: user writable path first, then read-only
    /// shipped plugin directory (if a user placed custom files there).
    #[must_use]
    pub fn resolve_readable_state(&self, rel: &str) -> Option<PathBuf> {
        let user_cand = self.user_dir.join(rel);
        if user_cand.is_file() {
            return Some(user_cand);
        }
        self.resolve_shipped_asset(rel)
    }
}

/// Persistent `config.dc.ini` settings matching `DirectorsCut.dll!0x100973c0` & `.data 0x101010b8..0x101013cc`.
#[derive(Debug, Clone, PartialEq)]
pub struct DcConfig {
    pub config_version: String,
    // [General]
    pub is_enabled: bool,
    pub skip_tutorial: bool,
    pub default_chase_cam_fov: f32,
    pub log_key_press_action: bool,
    // [Freecam]
    pub freecam_type: DcFreecamType,
    pub freecam_mode: DcFreecamMode,
    pub freecam_remember_last_position: bool,
    /// Runtime mouse sensitivity multiplier (`0x101010d8`, factory `0.5`, `[0.05, 4.0]`).
    /// Note (`STAGE-B-S6-16`): retail `config.dc.ini` aliases `[Freecam] mouseSensitivity` to
    /// `mouse_fov_sensitivity` (`0x101010f0`), leaving `0x101010d8` at `0.5` across restarts.
    pub mouse_sensitivity: f32,
    /// `0x101010e4`, factory `0.4`, `[0.05, 1.0]`.
    pub mouse_rotation_sensitivity_speed: f32,
    /// Runtime mouse rotation smoothing precision (`0x101010e8`, factory `5.0`, `[0.5, 20.0]`).
    /// Note (`STAGE-B-S6-16`): retail `config.dc.ini` aliases `[Freecam] mouseRotationPrecision`
    /// to `mouse_fov_precision` (`0x101010f4`), leaving `0x101010e8` at `5.0` across restarts.
    pub mouse_rotation_precision: f32,
    /// `0x101010f0`, factory `0.008`, `[0.001, 0.1]`.
    pub mouse_fov_sensitivity: f32,
    /// `0x101010f4`, factory `3.0`, `[0.1, 10.0]`.
    pub mouse_fov_precision: f32,
    pub mouse_invert_pitch_rotation: bool,
    pub mouse_invert_pitch_panning: bool,
    // [FreecamESDF]
    pub esdf_sensitivity_fb: f32,
    pub esdf_sensitivity_lr: f32,
    pub esdf_sensitivity_ud: f32,
    pub esdf_max_speed_lr: f32,
    pub esdf_max_speed_ud: f32,
    pub esdf_lr_fly_enabled: bool,
    pub esdf_ud_fly_enabled: bool,
    // [FreecamLegacy]
    pub legacy_mouse_wheel_move_speed_slow: f32,
    pub legacy_mouse_wheel_move_speed_fast: f32,
    // [FreecamXBOX]
    pub xbox_device_id: i32,
    pub xbox_menu_navigation_enabled: bool,
    pub xbox_deadzone_thumbs: f32,
    pub xbox_speed_sensitivity: f32,
    /// Serialized under `[FreecamXBOX] mouseFovSensitivity` verbatim in retail `0x100973c0`.
    pub xbox_fov_sensitivity: f32,
    pub xbox_max_rotate_speed_fly_mode: f32,
    pub xbox_rotate_acceleration_fly_mode: f32,
    pub xbox_pitch_fly_mode_enabled: bool,
    // [RoadsideCam]
    pub roadside_remember_last_position: bool,
    // [Style]
    pub menu_background_opacity: u8,
}

impl Default for DcConfig {
    fn default() -> Self {
        Self {
            config_version: DC_CONFIG_VERSION.to_string(),
            is_enabled: true,
            skip_tutorial: false,
            default_chase_cam_fov: 75.0,
            log_key_press_action: false,
            freecam_type: DcFreecamType::Legacy,
            freecam_mode: DcFreecamMode::Static,
            freecam_remember_last_position: false,
            mouse_sensitivity: 0.5,
            mouse_rotation_sensitivity_speed: 0.4,
            mouse_rotation_precision: 5.0,
            mouse_fov_sensitivity: 0.008,
            mouse_fov_precision: 3.0,
            mouse_invert_pitch_rotation: false,
            mouse_invert_pitch_panning: true,
            esdf_sensitivity_fb: 0.35,
            esdf_sensitivity_lr: 0.3,
            esdf_sensitivity_ud: 0.05,
            esdf_max_speed_lr: 18.0,
            esdf_max_speed_ud: 4.0,
            esdf_lr_fly_enabled: false,
            esdf_ud_fly_enabled: true,
            legacy_mouse_wheel_move_speed_slow: 0.005,
            legacy_mouse_wheel_move_speed_fast: 0.05,
            xbox_device_id: 0,
            xbox_menu_navigation_enabled: true,
            xbox_deadzone_thumbs: 0.15,
            xbox_speed_sensitivity: 0.25,
            xbox_fov_sensitivity: 0.2,
            xbox_max_rotate_speed_fly_mode: 3.769_911_2,
            xbox_rotate_acceleration_fly_mode: 0.34,
            xbox_pitch_fly_mode_enabled: false,
            roadside_remember_last_position: false,
            menu_background_opacity: 105,
        }
    }
}

fn parse_semver_3(raw: &str) -> Option<(u32, u32, u32)> {
    let mut parts = raw.trim().split('.');
    let major = parts.next()?.parse::<u32>().ok()?;
    let minor = parts.next()?.parse::<u32>().ok()?;
    let patch = parts.next()?.parse::<u32>().ok()?;
    if parts.next().is_some() {
        return None;
    }
    Some((major, minor, patch))
}

/// Retail `0x10096d9e..0x10096db1`: `atoi(val) != 0` (so `"1"` is true, `"true"`/`"0"` is false).
fn parse_ini_bool(raw: &str) -> bool {
    let bytes = raw.trim_start().as_bytes();
    let mut i = 0usize;
    if bytes.get(i).is_some_and(|&b| b == b'+' || b == b'-') {
        i += 1;
    }
    let mut val: i64 = 0;
    while let Some(&b) = bytes.get(i) {
        if !b.is_ascii_digit() {
            break;
        }
        val = val.saturating_mul(10).saturating_add(i64::from(b - b'0'));
        i += 1;
    }
    val != 0
}

/// C `atoi` leading-integer parser (`DirectorsCut.dll!0x10097150..0x10097222`, `A1-O1-4`):
/// returns `0` when non-numeric, or parses leading signed digits stopping at trailing non-digits.
fn parse_c_atoi_dc(raw: &str) -> i32 {
    let bytes = raw.as_bytes();
    let mut i = 0;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let mut neg = false;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        neg = bytes[i] == b'-';
        i += 1;
    }
    let mut acc: i64 = 0;
    let mut any = false;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        any = true;
        acc = acc.saturating_mul(10).saturating_add(i64::from(bytes[i] - b'0'));
        i += 1;
    }
    if !any {
        return 0;
    }
    let signed = if neg { acc.saturating_neg() } else { acc };
    signed.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

/// C `atof` leading-float parser (`DirectorsCut.dll!0x10097270..0x100973b0`, `A1-O1-4`):
/// consumes optional leading whitespace, sign, decimal mantissa, and optional exponent, stopping at
/// the first trailing non-float character, and returns `0.0` when no numeric prefix exists.
fn parse_c_atof_dc(raw: &str) -> f32 {
    let s = raw.trim_start_matches(|c: char| c.is_ascii_whitespace());
    let b = s.as_bytes();
    let mut i = 0;
    let mut neg = false;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        neg = b[i] == b'-';
        i += 1;
    }
    // UCRT `atof` (`DirectorsCut.dll!0x100970e6`, `REG-A1-3`, `REG-A1-R2-1`): recognizes
    // case-insensitive `inf`/`infinity` -> `+/-inf` and `nan` -> `NaN` so range/finite checks
    // restore `default`. Inspect raw bytes `&b[i..]` so multi-byte UTF-8 never panics.
    let rest = &b[i..];
    if rest.get(..3).is_some_and(|p| p.eq_ignore_ascii_case(b"inf")) {
        return if neg {
            f32::NEG_INFINITY
        } else {
            f32::INFINITY
        };
    }
    if rest.get(..3).is_some_and(|p| p.eq_ignore_ascii_case(b"nan")) {
        return f32::NAN;
    }
    let mut has_digits = false;
    while i < b.len() && b[i].is_ascii_digit() {
        has_digits = true;
        i += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            has_digits = true;
            i += 1;
        }
    }
    if !has_digits {
        return 0.0;
    }
    let mut end = i;
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let exp_start = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > exp_start {
            end = j;
        }
    }
    s[..end].parse::<f64>().map_or(0.0, |v| v as f32)
}

/// Retail `0x10097270..0x100973b0` (`A1-O1-4`): parses present key via C `atof` (non-numeric -> `0.0`,
/// suffixed `"0.25px"` -> `0.25`), then restores `default` only if out of `[min, max]` or non-finite.
fn parse_ini_f32_in_range(raw: &str, min: f32, max: f32, default: f32) -> f32 {
    let v = parse_c_atof_dc(raw);
    if v.is_finite() && (min..=max).contains(&v) {
        v
    } else {
        default
    }
}

/// Retail `0x10096b80..0x10096c4a` / `0x10097150..0x10097222` (`A1-O1-4`): parses present key via
/// C `atoi` (non-numeric -> `0`), then restores `default` only if out of `[min, max]`.
fn parse_ini_i32_in_range(raw: &str, min: i32, max: i32, default: i32) -> i32 {
    let v = parse_c_atoi_dc(raw);
    if (min..=max).contains(&v) {
        v
    } else {
        default
    }
}

impl DcConfig {
    /// Parses `config.dc.ini` matching `0x10023fc0` + `0x100973c0`.
    ///
    /// If `[General] configVersion` is missing, malformed, or `< 1.0.4` (`0x1002405e`),
    /// returns factory defaults and reports `migrated = true`.
    #[must_use]
    pub fn parse_ini(text: &str) -> (Self, bool) {
        let doc = IniDoc::parse_str(text);
        let ver = doc
            .get("General", "configVersion")
            .map(str::trim)
            .unwrap_or("");
        if parse_semver_3(ver).is_none_or(|v| v < (1, 0, 4)) {
            return (Self::default(), true);
        }

        let mut cfg = Self::default();
        if let Some(v) = doc.get("General", "isEnabled") {
            cfg.is_enabled = parse_ini_bool(v);
        }
        if let Some(v) = doc.get("General", "skipTutorial") {
            cfg.skip_tutorial = parse_ini_bool(v);
        }
        if let Some(v) = doc.get("General", "defaultChaseCamFov") {
            cfg.default_chase_cam_fov =
                parse_ini_f32_in_range(v, 10.0, 145.0, cfg.default_chase_cam_fov);
        }
        if let Some(v) = doc.get("General", "logKeyPressAction") {
            cfg.log_key_press_action = parse_ini_bool(v);
        }

        if let Some(v) = doc.get("Freecam", "type") {
            cfg.freecam_type = DcFreecamType::from_i32(parse_ini_i32_in_range(v, 0, 2, 0));
        }
        if let Some(v) = doc.get("Freecam", "mode") {
            cfg.freecam_mode = DcFreecamMode::from_i32(parse_ini_i32_in_range(v, 0, 1, 0));
        }
        if let Some(v) = doc.get("Freecam", "rememberLastPosition") {
            cfg.freecam_remember_last_position = parse_ini_bool(v);
        }
        // Faithful 1:1 retail quirk (`STAGE-B-S6-16`, `0x100982df` & `0x100985ac`):
        // `mouseSensitivity` binds `0x101010f0` (`mouse_fov_sensitivity`) and
        // `mouseRotationPrecision` binds `0x101010f4` (`mouse_fov_precision`), then
        // `mouseFovSensitivity` / `mouseFovPrecision` bind the same globals in order.
        if let Some(v) = doc.get("Freecam", "mouseSensitivity") {
            cfg.mouse_fov_sensitivity =
                parse_ini_f32_in_range(v, 0.001, 4.0, cfg.mouse_fov_sensitivity);
        }
        if let Some(v) = doc.get("Freecam", "mouseRotationSensitivitySpeed") {
            cfg.mouse_rotation_sensitivity_speed =
                parse_ini_f32_in_range(v, 0.05, 1.0, cfg.mouse_rotation_sensitivity_speed);
        }
        if let Some(v) = doc.get("Freecam", "mouseRotationPrecision") {
            cfg.mouse_fov_precision =
                parse_ini_f32_in_range(v, 0.5, 20.0, cfg.mouse_fov_precision);
        }
        if let Some(v) = doc.get("Freecam", "mouseFovSensitivity") {
            cfg.mouse_fov_sensitivity =
                parse_ini_f32_in_range(v, 0.001, 0.1, cfg.mouse_fov_sensitivity);
        }
        if let Some(v) = doc.get("Freecam", "mouseFovPrecision") {
            cfg.mouse_fov_precision =
                parse_ini_f32_in_range(v, 0.1, 10.0, cfg.mouse_fov_precision);
        }
        if let Some(v) = doc.get("Freecam", "mouseInvertPitchRotation") {
            cfg.mouse_invert_pitch_rotation = parse_ini_bool(v);
        }
        if let Some(v) = doc.get("Freecam", "mouseInvertPitchPanning") {
            cfg.mouse_invert_pitch_panning = parse_ini_bool(v);
        }

        if let Some(v) = doc.get("FreecamESDF", "sensitivityForwardBackward") {
            cfg.esdf_sensitivity_fb =
                parse_ini_f32_in_range(v, 0.01, 1.0, cfg.esdf_sensitivity_fb);
        }
        if let Some(v) = doc.get("FreecamESDF", "sensitivityLeftRight") {
            cfg.esdf_sensitivity_lr =
                parse_ini_f32_in_range(v, 0.01, 1.0, cfg.esdf_sensitivity_lr);
        }
        if let Some(v) = doc.get("FreecamESDF", "sensitivityUpDown") {
            cfg.esdf_sensitivity_ud =
                parse_ini_f32_in_range(v, 0.01, 1.0, cfg.esdf_sensitivity_ud);
        }
        if let Some(v) = doc.get("FreecamESDF", "maxSpeedLeftRight") {
            cfg.esdf_max_speed_lr = parse_ini_f32_in_range(v, 0.2, 300.0, cfg.esdf_max_speed_lr);
        }
        if let Some(v) = doc.get("FreecamESDF", "maxSpeedUpDown") {
            cfg.esdf_max_speed_ud = parse_ini_f32_in_range(v, 0.2, 300.0, cfg.esdf_max_speed_ud);
        }
        if let Some(v) = doc.get("FreecamESDF", "leftRightFlyModeIsEnabled") {
            cfg.esdf_lr_fly_enabled = parse_ini_bool(v);
        }
        if let Some(v) = doc.get("FreecamESDF", "upDownFlyModeIsEnabled") {
            cfg.esdf_ud_fly_enabled = parse_ini_bool(v);
        }

        if let Some(v) = doc.get("FreecamLegacy", "mouseWheelMoveSpeedSlow") {
            cfg.legacy_mouse_wheel_move_speed_slow =
                parse_ini_f32_in_range(v, 0.001, 1.0, cfg.legacy_mouse_wheel_move_speed_slow);
        }
        if let Some(v) = doc.get("FreecamLegacy", "mouseWheelMoveSpeedFast") {
            cfg.legacy_mouse_wheel_move_speed_fast =
                parse_ini_f32_in_range(v, 0.01, 1.0, cfg.legacy_mouse_wheel_move_speed_fast);
        }

        if let Some(v) = doc.get("FreecamXBOX", "deviceID") {
            cfg.xbox_device_id = parse_ini_i32_in_range(v, 0, 3, cfg.xbox_device_id);
        }
        if let Some(v) = doc.get("FreecamXBOX", "menuNavigationIsEnabled") {
            cfg.xbox_menu_navigation_enabled = parse_ini_bool(v);
        }
        if let Some(v) = doc.get("FreecamXBOX", "deadzoneThumbs") {
            cfg.xbox_deadzone_thumbs =
                parse_ini_f32_in_range(v, 0.0, 1.0, cfg.xbox_deadzone_thumbs);
        }
        if let Some(v) = doc.get("FreecamXBOX", "speedSensitivity") {
            cfg.xbox_speed_sensitivity =
                parse_ini_f32_in_range(v, 0.05, 1.0, cfg.xbox_speed_sensitivity);
        }
        if let Some(v) = doc.get("FreecamXBOX", "mouseFovSensitivity") {
            cfg.xbox_fov_sensitivity =
                parse_ini_f32_in_range(v, 0.05, 1.0, cfg.xbox_fov_sensitivity);
        }
        if let Some(v) = doc.get("FreecamXBOX", "maxRotateSpeedFlyMode") {
            cfg.xbox_max_rotate_speed_fly_mode =
                parse_ini_f32_in_range(v, 0.2, 20.0, cfg.xbox_max_rotate_speed_fly_mode);
        }
        if let Some(v) = doc.get("FreecamXBOX", "rotateAccelerationFlyMode") {
            cfg.xbox_rotate_acceleration_fly_mode =
                parse_ini_f32_in_range(v, 0.02, 4.0, cfg.xbox_rotate_acceleration_fly_mode);
        }
        if let Some(v) = doc.get("FreecamXBOX", "pitchFlyModeIsEnabled") {
            cfg.xbox_pitch_fly_mode_enabled = parse_ini_bool(v);
        }

        if let Some(v) = doc.get("RoadsideCam", "rememberLastPosition") {
            cfg.roadside_remember_last_position = parse_ini_bool(v);
        }

        if let Some(v) = doc.get("Style", "menuBackgroundOpacity") {
            cfg.menu_background_opacity =
                parse_ini_i32_in_range(v, 0, 255, i32::from(cfg.menu_background_opacity)) as u8;
        }

        (cfg, false)
    }

    /// Serializes `config.dc.ini` matching `DirectorsCut.dll!0x100973c0` / SimpleINI format.
    ///
    /// Retail writes bools as `"1"` / `"0"` (`0x100e1384` / `0x100e1380`).
    #[must_use]
    pub fn to_ini_string(&self) -> String {
        let b = |v: bool| if v { "1" } else { "0" };
        format!(
            "[General]\n\
configVersion = {ver}\n\
isEnabled = {en}\n\
skipTutorial = {skip}\n\
defaultChaseCamFov = {chase_fov:.6}\n\
logKeyPressAction = {log_kp}\n\
\n\
[Freecam]\n\
type = {fc_type}\n\
mode = {fc_mode}\n\
rememberLastPosition = {fc_rem}\n\
mouseSensitivity = {m_fov_s:.6}\n\
mouseRotationSensitivitySpeed = {m_rot_spd:.6}\n\
mouseRotationPrecision = {m_fov_p:.6}\n\
mouseFovSensitivity = {m_fov_s:.6}\n\
mouseFovPrecision = {m_fov_p:.6}\n\
mouseInvertPitchRotation = {m_inv_r}\n\
mouseInvertPitchPanning = {m_inv_p}\n\
\n\
[FreecamESDF]\n\
sensitivityForwardBackward = {e_fb:.6}\n\
sensitivityLeftRight = {e_lr:.6}\n\
sensitivityUpDown = {e_ud:.6}\n\
maxSpeedLeftRight = {e_mlr:.6}\n\
maxSpeedUpDown = {e_mud:.6}\n\
leftRightFlyModeIsEnabled = {e_lrf}\n\
upDownFlyModeIsEnabled = {e_udf}\n\
\n\
[FreecamLegacy]\n\
mouseWheelMoveSpeedSlow = {l_slow:.6}\n\
mouseWheelMoveSpeedFast = {l_fast:.6}\n\
\n\
[FreecamXBOX]\n\
deviceID = {x_dev}\n\
menuNavigationIsEnabled = {x_menu}\n\
deadzoneThumbs = {x_dz:.6}\n\
speedSensitivity = {x_spd:.6}\n\
mouseFovSensitivity = {x_fov:.6}\n\
maxRotateSpeedFlyMode = {x_mrot:.6}\n\
rotateAccelerationFlyMode = {x_arot:.6}\n\
pitchFlyModeIsEnabled = {x_pfly}\n\
\n\
[RoadsideCam]\n\
rememberLastPosition = {rs_rem}\n\
\n\
[Style]\n\
menuBackgroundOpacity = {opacity}\n",
            ver = DC_CONFIG_VERSION,
            en = b(self.is_enabled),
            skip = b(self.skip_tutorial),
            chase_fov = self.default_chase_cam_fov.clamp(10.0, 145.0),
            log_kp = b(self.log_key_press_action),
            fc_type = self.freecam_type.as_i32(),
            fc_mode = self.freecam_mode.as_i32(),
            fc_rem = b(self.freecam_remember_last_position),
            m_rot_spd = self.mouse_rotation_sensitivity_speed.clamp(0.05, 1.0),
            m_fov_s = self.mouse_fov_sensitivity.clamp(0.001, 0.1),
            m_fov_p = self.mouse_fov_precision.clamp(0.1, 10.0),
            m_inv_r = b(self.mouse_invert_pitch_rotation),
            m_inv_p = b(self.mouse_invert_pitch_panning),
            e_fb = self.esdf_sensitivity_fb.clamp(0.01, 1.0),
            e_lr = self.esdf_sensitivity_lr.clamp(0.01, 1.0),
            e_ud = self.esdf_sensitivity_ud.clamp(0.01, 1.0),
            e_mlr = self.esdf_max_speed_lr.clamp(0.2, 300.0),
            e_mud = self.esdf_max_speed_ud.clamp(0.2, 300.0),
            e_lrf = b(self.esdf_lr_fly_enabled),
            e_udf = b(self.esdf_ud_fly_enabled),
            l_slow = self.legacy_mouse_wheel_move_speed_slow.clamp(0.001, 1.0),
            l_fast = self.legacy_mouse_wheel_move_speed_fast.clamp(0.01, 1.0),
            x_dev = self.xbox_device_id.clamp(0, 3),
            x_menu = b(self.xbox_menu_navigation_enabled),
            x_dz = self.xbox_deadzone_thumbs.clamp(0.0, 1.0),
            x_spd = self.xbox_speed_sensitivity.clamp(0.05, 1.0),
            x_fov = self.xbox_fov_sensitivity.clamp(0.05, 1.0),
            x_mrot = self.xbox_max_rotate_speed_fly_mode.clamp(0.2, 20.0),
            x_arot = self.xbox_rotate_acceleration_fly_mode.clamp(0.02, 4.0),
            x_pfly = b(self.xbox_pitch_fly_mode_enabled),
            rs_rem = b(self.roadside_remember_last_position),
            opacity = self.menu_background_opacity,
        )
    }

    /// Loads `config.dc.ini` from `paths` (falling back to factory defaults if absent or outdated).
    #[must_use]
    pub fn load_or_default(paths: &DcPaths) -> Self {
        let Some(p) = paths.resolve_readable_state("config.dc.ini") else {
            return Self::default();
        };
        let Ok(text) = fs::read_to_string(&p) else {
            return Self::default();
        };
        Self::parse_ini(&text).0
    }

    /// Atomically writes `config.dc.ini` under `paths.user_config_path()`.
    pub fn save_atomic(&self, paths: &DcPaths) -> Result<PathBuf> {
        let path = paths.user_config_path();
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        write_atomic_bytes(&path, self.to_ini_string().as_bytes())?;
        Ok(path)
    }
}

/// All 26 configurable hotkey actions registered in `DirectorsCut.dll!0x10035a60` (enum IDs `0..=25`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum DcHotkeyAction {
    ToggleFreecam = 0,
    ToggleFreecamMode = 1,
    RunDbgFunction = 2,
    ChangeCamNext = 3,
    ChangeCamPrevious = 4,
    SetCamMode = 5,
    MoveToCar = 6,
    MoveToCarLookOnly = 7,
    MoveToCarMoveAhead = 8,
    CamSpecialA1 = 9,
    CamSpecialB1 = 10,
    CamSpecialA2 = 11,
    CamSpecialB2 = 12,
    ToggleShowHelp = 13,
    ToggleShowMainMenu = 14,
    ToggleShowDbgMenu = 15,
    ToggleShowCompass = 16,
    ToggleShowHotkeys = 17,
    ToggleShowCenterCross = 18,
    EsdfMoveForward = 19,
    EsdfMoveBackward = 20,
    EsdfMoveLeft = 21,
    EsdfMoveRight = 22,
    EsdfMoveUp = 23,
    EsdfMoveDown = 24,
    FreecamRoll = 25,
}

impl DcHotkeyAction {
    pub const ALL: [Self; 26] = [
        Self::ToggleFreecam,
        Self::ToggleFreecamMode,
        Self::RunDbgFunction,
        Self::ChangeCamNext,
        Self::ChangeCamPrevious,
        Self::SetCamMode,
        Self::MoveToCar,
        Self::MoveToCarLookOnly,
        Self::MoveToCarMoveAhead,
        Self::CamSpecialA1,
        Self::CamSpecialB1,
        Self::CamSpecialA2,
        Self::CamSpecialB2,
        Self::ToggleShowHelp,
        Self::ToggleShowMainMenu,
        Self::ToggleShowDbgMenu,
        Self::ToggleShowCompass,
        Self::ToggleShowHotkeys,
        Self::ToggleShowCenterCross,
        Self::EsdfMoveForward,
        Self::EsdfMoveBackward,
        Self::EsdfMoveLeft,
        Self::EsdfMoveRight,
        Self::EsdfMoveUp,
        Self::EsdfMoveDown,
        Self::FreecamRoll,
    ];

    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// Exact TOML section name in `hotkeys.dc.toml` (`0x10035a60`).
    #[must_use]
    pub const fn toml_section(self) -> &'static str {
        match self {
            Self::ToggleFreecam => "TOGGLE_FREECAM",
            Self::ToggleFreecamMode => "TOGGLE_FREECAM_MODE",
            Self::RunDbgFunction => "RUN_DBG_FUNCTION",
            Self::ChangeCamNext => "CHANGE_CAM_NEXT",
            Self::ChangeCamPrevious => "CHANGE_CAM_PREVIOUS",
            Self::SetCamMode => "SET_CAM_MODE",
            Self::MoveToCar => "MOVE_TO_CAR",
            Self::MoveToCarLookOnly => "MOVE_TO_CAR_LOOK_ONLY",
            Self::MoveToCarMoveAhead => "MOVE_TO_CAR_MOVE_AHEAD",
            Self::CamSpecialA1 => "CAM_SPECIAL_A1",
            Self::CamSpecialB1 => "CAM_SPECIAL_B1",
            Self::CamSpecialA2 => "CAM_SPECIAL_A2",
            Self::CamSpecialB2 => "CAM_SPECIAL_B2",
            Self::ToggleShowHelp => "TOGGLE_SHOW_HELP",
            Self::ToggleShowMainMenu => "TOGGLE_SHOW_MAIN_MENU",
            Self::ToggleShowDbgMenu => "TOGGLE_SHOW_DBG_MENU",
            Self::ToggleShowCompass => "TOGGLE_SHOW_COMPASS",
            Self::ToggleShowHotkeys => "TOGGLE_SHOW_HOTKEYS",
            Self::ToggleShowCenterCross => "TOGGLE_SHOW_CENTER_CROSS",
            Self::EsdfMoveForward => "ESDF_MOVE_FORWARD",
            Self::EsdfMoveBackward => "ESDF_MOVE_BACKWARD",
            Self::EsdfMoveLeft => "ESDF_MOVE_LEFT",
            Self::EsdfMoveRight => "ESDF_MOVE_RIGHT",
            Self::EsdfMoveUp => "ESDF_MOVE_UP",
            Self::EsdfMoveDown => "ESDF_MOVE_DOWN",
            Self::FreecamRoll => "FREECAM_ROLL",
        }
    }

    /// Returns `true` for continuous movement/roll keys (`19..=25`) that omit Ctrl/Shift modifiers.
    #[must_use]
    pub const fn is_continuous_key(self) -> bool {
        (self as u8) >= 19
    }

    /// Exact retail default Win32 VK + modifier binding (`0x10035a60` / `0x1003aa00`).
    #[must_use]
    pub const fn default_binding(self) -> DcKeyBinding {
        match self {
            Self::ToggleFreecam => DcKeyBinding::new(0x78, false, false), // F9
            Self::ToggleFreecamMode => DcKeyBinding::new(0x77, false, false), // F8
            Self::RunDbgFunction => DcKeyBinding::new(0x76, false, false), // F7
            Self::ChangeCamNext => DcKeyBinding::new(0x09, false, false), // TAB
            Self::ChangeCamPrevious => DcKeyBinding::new(0x09, false, true), // Shift+TAB
            Self::SetCamMode => DcKeyBinding::new(0x20, false, false),    // SPACE
            Self::MoveToCar => DcKeyBinding::new(0x4D, false, false),     // M
            Self::MoveToCarLookOnly => DcKeyBinding::new(0x4C, false, false), // L
            Self::MoveToCarMoveAhead => DcKeyBinding::new(0x4E, false, false), // N
            Self::CamSpecialA1 => DcKeyBinding::new(0x32, true, false),   // Ctrl+2
            Self::CamSpecialB1 => DcKeyBinding::new(0x32, false, true),   // Shift+2
            Self::CamSpecialA2 => DcKeyBinding::new(0x33, true, false),   // Ctrl+3
            Self::CamSpecialB2 => DcKeyBinding::new(0x33, false, true),   // Shift+3
            Self::ToggleShowHelp => DcKeyBinding::new(0x70, false, false), // F1
            Self::ToggleShowMainMenu => DcKeyBinding::new(0x48, false, false), // H
            Self::ToggleShowDbgMenu => DcKeyBinding::new(0x48, true, false), // Ctrl+H
            Self::ToggleShowCompass => DcKeyBinding::new(0x72, false, false), // F3
            Self::ToggleShowHotkeys => DcKeyBinding::new(0x71, false, false), // F2
            Self::ToggleShowCenterCross => DcKeyBinding::new(0x73, false, false), // F4
            Self::EsdfMoveForward => DcKeyBinding::new(0x45, false, false), // E
            Self::EsdfMoveBackward => DcKeyBinding::new(0x44, false, false), // D
            Self::EsdfMoveLeft => DcKeyBinding::new(0x53, false, false),  // S
            Self::EsdfMoveRight => DcKeyBinding::new(0x46, false, false), // F
            Self::EsdfMoveUp => DcKeyBinding::new(0x54, false, false),    // T
            Self::EsdfMoveDown => DcKeyBinding::new(0x47, false, false),  // G
            Self::FreecamRoll => DcKeyBinding::new(0x52, false, false),   // R
        }
    }
}

/// One Win32 VK + modifier binding from `hotkeys.dc.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DcKeyBinding {
    pub vk_code: u32,
    pub ctrl: bool,
    pub shift: bool,
    pub alt: bool,
}

impl DcKeyBinding {
    #[must_use]
    pub const fn new(vk_code: u32, ctrl: bool, shift: bool) -> Self {
        Self {
            vk_code,
            ctrl,
            shift,
            alt: false,
        }
    }

    #[must_use]
    pub const fn with_alt(vk_code: u32, ctrl: bool, shift: bool, alt: bool) -> Self {
        Self {
            vk_code,
            ctrl,
            shift,
            alt,
        }
    }

    /// Formats the binding matching `0x1003bdc0` (`"Ctrl + "` + `"Shift + "` + `"Alt + "` + VK name).
    #[must_use]
    pub fn display_string(&self) -> String {
        let mut out = String::new();
        if self.ctrl {
            out.push_str("Ctrl + ");
        }
        if self.shift {
            out.push_str("Shift + ");
        }
        if self.alt {
            out.push_str("Alt + ");
        }
        out.push_str(&vk_display_name(self.vk_code));
        out
    }
}

/// Human-readable key label for a Win32 Virtual-Key code matching `0x10001000..0x10002cc0`
/// (`std::map` at `0x101076b4`, 170 entries checked before `GetKeyNameTextA` at `0x10039ff0..0x1003a106`).
#[must_use]
pub fn vk_display_name(vk: u32) -> String {
    match vk {
        0x01 => "LBUTTON".to_string(),
        0x02 => "RBUTTON".to_string(),
        0x03 => "CANCEL".to_string(),
        0x04 => "MBUTTON".to_string(),
        0x05 => "XBUTTON1".to_string(),
        0x06 => "XBUTTON2".to_string(),
        0x08 => "BACK".to_string(),
        0x09 => "TAB".to_string(),
        0x0C => "CLEAR".to_string(),
        0x0D => "ENTER".to_string(),
        0x10 => "SHIFT".to_string(),
        0x11 => "CTRL".to_string(),
        0x12 => "ALT".to_string(),
        0x13 => "PAUSE".to_string(),
        0x14 => "CAPS".to_string(),
        0x15 => "KANA/HANGUL".to_string(),
        0x16 => "IME ON".to_string(),
        0x17 => "JUNJA".to_string(),
        0x18 => "FINAL".to_string(),
        0x19 => "HANJA/KANJI".to_string(),
        0x1A => "IME OFF".to_string(),
        0x1B => "ESC".to_string(),
        0x1C => "CONVERT".to_string(),
        0x1D => "NONCONVERT".to_string(),
        0x1E => "ACCEPT".to_string(),
        0x1F => "MODECHANGE".to_string(),
        0x20 => "SPACE".to_string(),
        0x21 => "PGUP".to_string(),
        0x22 => "PGDN".to_string(),
        0x23 => "END".to_string(),
        0x24 => "HOME".to_string(),
        0x25 => "LEFT".to_string(),
        0x26 => "UP".to_string(),
        0x27 => "RIGHT".to_string(),
        0x28 => "DOWN".to_string(),
        0x29 => "SELECT".to_string(),
        0x2A => "PRINT".to_string(),
        0x2B => "EXECUTE".to_string(),
        0x2C => "PRTSC".to_string(),
        0x2D => "INS".to_string(),
        0x2E => "DEL".to_string(),
        0x2F => "HELP".to_string(),
        0x30..=0x39 => ((vk as u8) as char).to_string(),
        0x41..=0x5A => ((vk as u8) as char).to_string(),
        0x5B => "LWIN".to_string(),
        0x5C => "RWIN".to_string(),
        0x5D => "APPS".to_string(),
        0x5F => "SLEEP".to_string(),
        0x60..=0x69 => format!("NUM{}", vk - 0x60),
        0x6A => "MULTIPLY".to_string(),
        0x6B => "ADD".to_string(),
        0x6C => "SEPARATOR".to_string(),
        0x6D => "SUBTRACT".to_string(),
        0x6E => "DECIMAL".to_string(),
        0x6F => "DIVIDE".to_string(),
        0x70..=0x87 => format!("F{}", vk - 0x6F),
        0x90 => "NUMLOCK".to_string(),
        0x91 => "SCROLL".to_string(),
        0xA0 => "LSHIFT".to_string(),
        0xA1 => "RSHIFT".to_string(),
        0xA2 => "LCTRL".to_string(),
        0xA3 => "RCTRL".to_string(),
        0xA4 => "LALT".to_string(),
        0xA5 => "RALT".to_string(),
        0xA6 => "BROWSER BACK".to_string(),
        0xA7 => "BROWSER FORWARD".to_string(),
        0xA8 => "BROWSER REFRESH".to_string(),
        0xA9 => "BROWSER STOP".to_string(),
        0xAA => "BROWSER SEARCH".to_string(),
        0xAB => "BROWSER FAVORITES".to_string(),
        0xAC => "BROWSER HOME".to_string(),
        0xAD => "VOLUME MUTE".to_string(),
        0xAE => "VOLUME DOWN".to_string(),
        0xAF => "VOLUME UP".to_string(),
        0xB0 => "MEDIA NEXT".to_string(),
        0xB1 => "MEDIA PREV".to_string(),
        0xB2 => "MEDIA STOP".to_string(),
        0xB3 => "MEDIA PLAY".to_string(),
        0xB4 => "LAUNCH MAIL".to_string(),
        0xB5 => "LAUNCH MEDIA".to_string(),
        0xB6 => "LAUNCH APP1".to_string(),
        0xB7 => "LAUNCH APP2".to_string(),
        0xBA => "OEM_1".to_string(),
        0xBB => "OEM_PLUS".to_string(),
        0xBC => "OEM_COMMA".to_string(),
        0xBD => "OEM_MINUS".to_string(),
        0xBE => "OEM_PERIOD".to_string(),
        0xBF => "OEM_2".to_string(),
        0xC0 => "OEM_3".to_string(),
        0xDB => "OEM_4".to_string(),
        0xDC => "OEM_5".to_string(),
        0xDD => "OEM_6".to_string(),
        0xDE => "OEM_7".to_string(),
        0xDF => "OEM_8".to_string(),
        0xE2 => "OEM_102".to_string(),
        0xE5 => "PROCESSKEY".to_string(),
        0xF6 => "ATTN".to_string(),
        0xF7 => "CRSEL".to_string(),
        0xF8 => "EXSEL".to_string(),
        0xF9 => "EREOF".to_string(),
        0xFA => "PLAY".to_string(),
        0xFB => "ZOOM".to_string(),
        0xFD => "PA1".to_string(),
        0xFE => "OEM_CLEAR".to_string(),
        _ => "Unknown".to_string(),
    }
}

/// Retail `hotkeys.dc.toml` comment header (`DirectorsCut.dll!0x100e54a0`).
const DC_HOTKEYS_HEADER: &str = "\
# ------------- RBR Directors Cut Hotkeys Configuration -------------\n\
# \n\
# UTF-8 Encoding\n\
# \n\
# \n\
# Important: When setting your hotkeys, proceed with caution to avoid conflicts with built - in shortcuts.\n\
# Modifying hotkeys may lead to unforeseen behavior in visualizations or other issues.\n\
# To revert to default settings, you may restore the plugin to its factory configuration via the menu.\n\
# \n\
# You must restart RBR if you want to apply the changes in this config.\n\
# \n\
# \n\
# \n\
# -------------------- How to change hotkeys ---------------------\n\
# \n\
# Use the hex-values for the keyboard hotkey from:\n\
# https://learn.microsoft.com/de-de/windows/win32/inputdev/virtual-key-codes\n\
# \n\
# \n\
# You can either take the decimal or the hex values for 'vkCode'.\n\
# Factory hotkey are shown in decimal values.\n\
# \n\
# Example: Change to the next cam with F4 using hex-values:\n\
# \n\
# [CHANGE_CAM_NEXT]\n\
# vkCode = 0x73\n\
# \n\
# \n\
# You can add modifiers by adding 'ctrl' and 'shift' flags, e.g.:\n\
# \n\
# [CHANGE_CAM_NEXT]\n\
# vkCode = 0x73\n\
# ctrl = true\n\
# shift = true\n\
# \n\
# \n\
# Freecam hotkeys do not support Ctrl or Shift modifiers.\n\
# \n\
# \n\
# -------------------------------- END ------------------------------\n\n\n";

/// Complete table of 26 `hotkeys.dc.toml` action bindings (`0x10035a60` / `0x1003cf60`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DcHotkeys {
    pub version: String,
    pub bindings: [DcKeyBinding; 26],
}

impl Default for DcHotkeys {
    fn default() -> Self {
        let mut bindings = [DcKeyBinding::new(0, false, false); 26];
        for action in DcHotkeyAction::ALL {
            bindings[action.index()] = action.default_binding();
        }
        Self {
            version: DC_HOTKEYS_VERSION.to_string(),
            bindings,
        }
    }
}

impl DcHotkeys {
    #[must_use]
    pub const fn get(&self, action: DcHotkeyAction) -> DcKeyBinding {
        self.bindings[action.index()]
    }

    pub fn set(&mut self, action: DcHotkeyAction, mut binding: DcKeyBinding) {
        if action.is_continuous_key() {
            binding.ctrl = false;
            binding.shift = false;
            binding.alt = false;
        }
        self.bindings[action.index()] = binding;
    }

    #[must_use]
    pub fn display(&self, action: DcHotkeyAction) -> String {
        self.get(action).display_string()
    }

    /// Parses `hotkeys.dc.toml` matching `0x1003cf60..0x1003d1db`:
    /// - Missing/malformed or `< 1.0.8`: resets to factory defaults (`migrated = true`).
    /// - `1.0.8 <= ver < 1.0.9`: preserves user bindings and migrates default keys for
    ///   `ToggleFreecamMode` (`0x79 -> 0x77`), `CamSpecialA1/B1` (`0x31 -> 0x32`), and
    ///   `CamSpecialA2/B2` (`0x32 -> 0x33`), returning `migrated = true`.
    /// - `ver >= 1.0.9`: preserves user bindings (`migrated = false`).
    #[must_use]
    pub fn parse_toml(text: &str) -> (Self, bool) {
        let Ok(root) = parse_toml_document("hotkeys.dc.toml", text) else {
            return (Self::default(), true);
        };
        let ver = root.get("version").and_then(TomlValue::as_str).unwrap_or("");
        let Some(semver) = parse_semver_3(ver) else {
            return (Self::default(), true);
        };
        if semver < (1, 0, 8) {
            return (Self::default(), true);
        }
        let mut out = Self::default();
        for action in DcHotkeyAction::ALL {
            if let Some(tbl) = root
                .get(action.toml_section())
                .and_then(TomlValue::as_table)
                && let Some(vk) = tbl
                    .get("vkCode")
                    .and_then(TomlValue::as_i64)
                    .filter(|&v| (0..=0xFFFF).contains(&v))
            {
                let ctrl = if action.is_continuous_key() {
                    false
                } else {
                    tbl.get("ctrl")
                        .and_then(TomlValue::as_bool)
                        .unwrap_or(false)
                };
                let shift = if action.is_continuous_key() {
                    false
                } else {
                    tbl.get("shift")
                        .and_then(TomlValue::as_bool)
                        .unwrap_or(false)
                };
                let alt = if action.is_continuous_key() {
                    false
                } else {
                    tbl.get("alt")
                        .and_then(TomlValue::as_bool)
                        .unwrap_or(false)
                };
                out.bindings[action.index()] = DcKeyBinding::with_alt(vk as u32, ctrl, shift, alt);
            }
        }
        if semver < (1, 0, 9) {
            // Exact `0x1003d11e..0x1003d1db` migration table (`1.0.8 -> 1.0.9`).
            if out.bindings[DcHotkeyAction::ToggleFreecamMode.index()].vk_code == 0x79 {
                out.bindings[DcHotkeyAction::ToggleFreecamMode.index()].vk_code = 0x77;
            }
            if out.bindings[DcHotkeyAction::CamSpecialA1.index()].vk_code == 0x31 {
                out.bindings[DcHotkeyAction::CamSpecialA1.index()].vk_code = 0x32;
            }
            if out.bindings[DcHotkeyAction::CamSpecialB1.index()].vk_code == 0x31 {
                out.bindings[DcHotkeyAction::CamSpecialB1.index()].vk_code = 0x32;
            }
            if out.bindings[DcHotkeyAction::CamSpecialA2.index()].vk_code == 0x32 {
                out.bindings[DcHotkeyAction::CamSpecialA2.index()].vk_code = 0x33;
            }
            if out.bindings[DcHotkeyAction::CamSpecialB2.index()].vk_code == 0x32 {
                out.bindings[DcHotkeyAction::CamSpecialB2.index()].vk_code = 0x33;
            }
            out.version = DC_HOTKEYS_VERSION.to_string();
            return (out, true);
        }
        (out, false)
    }

    /// Serializes `hotkeys.dc.toml` matching `0x1003ad80..0x1003ae99` (retail header + decimal `vkCode`).
    #[must_use]
    pub fn to_toml_string(&self) -> String {
        let mut out = format!("{DC_HOTKEYS_HEADER}version = \"{DC_HOTKEYS_VERSION}\"\n\n");
        for action in DcHotkeyAction::ALL {
            let b = self.get(action);
            out.push_str(&format!("[{}]\n", action.toml_section()));
            out.push_str(&format!("vkCode = {}\n", b.vk_code));
            if !action.is_continuous_key() {
                out.push_str(&format!("ctrl = {}\n", b.ctrl));
                out.push_str(&format!("shift = {}\n", b.shift));
                if b.alt {
                    out.push_str("alt = true\n");
                }
            }
            out.push('\n');
        }
        out
    }

    /// Loads `hotkeys.dc.toml` from `paths`, falling back to retail defaults if absent/outdated.
    #[must_use]
    pub fn load_or_default(paths: &DcPaths) -> Self {
        let Some(p) = paths.resolve_readable_state("hotkeys.dc.toml") else {
            return Self::default();
        };
        let Ok(text) = fs::read_to_string(&p) else {
            return Self::default();
        };
        Self::parse_toml(&text).0
    }

    /// Atomically writes `hotkeys.dc.toml` under `paths.user_hotkeys_path()`.
    pub fn save_atomic(&self, paths: &DcPaths) -> Result<PathBuf> {
        let path = paths.user_hotkeys_path();
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        write_atomic_bytes(&path, self.to_toml_string().as_bytes())?;
        Ok(path)
    }
}

/// Parsed `data/language/eng.toml` tooltip, help, and tutorial text table (`0x100936d0`).
#[derive(Debug, Clone, Default)]
pub struct DcLanguage {
    pub language: String,
    pub version: String,
    sections: BTreeMap<String, BTreeMap<String, String>>,
}

impl DcLanguage {
    /// Parses `eng.toml` using `rbr_formats::toml_mini`.
    pub fn parse_toml(text: &str) -> Result<Self> {
        let root = parse_toml_document("eng.toml", text)?;
        let language = root
            .get("language")
            .and_then(TomlValue::as_str)
            .unwrap_or("ENG")
            .to_string();
        let version = root
            .get("version")
            .and_then(TomlValue::as_str)
            .unwrap_or(DC_PLUGIN_VERSION)
            .to_string();
        let mut sections = BTreeMap::new();
        for (sec_name, val) in &root {
            if let Some(tbl) = val.as_table() {
                let mut entries = BTreeMap::new();
                for (k, v) in tbl {
                    if let Some(s) = v.as_str() {
                        entries.insert(k.clone(), s.to_string());
                    }
                }
                sections.insert(sec_name.clone(), entries);
            }
        }
        Ok(Self {
            language,
            version,
            sections,
        })
    }

    /// Loads shipped `data/language/eng.toml` from `paths` (empty fallback if unavailable).
    #[must_use]
    pub fn load_or_empty(paths: &DcPaths) -> Self {
        let Some(p) = paths.resolve_shipped_asset("data/language/eng.toml") else {
            return Self::default();
        };
        let Ok(text) = fs::read_to_string(&p) else {
            return Self::default();
        };
        Self::parse_toml(&text).unwrap_or_default()
    }

    #[must_use]
    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.sections
            .get(section)
            .and_then(|sec| sec.get(key))
            .map(String::as_str)
    }

    /// Total number of string entries across all TOML sections.
    #[must_use]
    pub fn entry_count(&self) -> usize {
        self.sections.values().map(BTreeMap::len).sum()
    }

    /// Looks up `(section, key)` and replaces every `{ACTION_NAME}` placeholder with the active
    /// hotkey display string (`0x1003bdc0`).
    #[must_use]
    pub fn format_with_hotkeys(
        &self,
        section: &str,
        key: &str,
        hotkeys: &DcHotkeys,
    ) -> Option<String> {
        let raw = self.get(section, key)?;
        Some(substitute_hotkey_placeholders(raw, hotkeys))
    }
}

/// Replaces `{TOGGLE_FREECAM}`, `{SET_CAM_MODE}`, etc. tokens with formatted bindings from `hotkeys`.
#[must_use]
pub fn substitute_hotkey_placeholders(template: &str, hotkeys: &DcHotkeys) -> String {
    let mut out = template.to_string();
    for action in DcHotkeyAction::ALL {
        let token = format!("{{{}}}", action.toml_section());
        if out.contains(&token) {
            out = out.replace(&token, &hotkeys.display(action));
        }
    }
    out
}

/// One saved camera view slot persisted in `data/cache/views` (`0x10025a10` / `0x100260f0`).
///
/// Coordinates are stored in RBR RH Z-up world space with row-major 3×3 camera basis `rot`
/// (`row 0 = Right`, `row 1 = Forward`, `row 2 = Up`), matching `DirectorsCut.dll` 1:1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcSavedView {
    pub pos: [f32; 3],
    pub rot: [f32; 9],
    pub fov: f32,
    pub near: f32,
    pub is_valid: bool,
}

impl Default for DcSavedView {
    fn default() -> Self {
        Self {
            pos: [0.0; 3],
            rot: [0.0; 9],
            fov: 0.0,
            near: 0.0,
            is_valid: false,
        }
    }
}

/// All 9 persistent camera view slots (`data/cache/views`, uncompressed FlatBuffers).
#[derive(Debug, Clone, PartialEq)]
pub struct DcSavedViews {
    pub version: String,
    pub slots: [DcSavedView; DC_SAVED_VIEW_SLOTS],
}

impl Default for DcSavedViews {
    fn default() -> Self {
        Self {
            version: DC_VIEWS_VERSION.to_string(),
            slots: [DcSavedView::default(); DC_SAVED_VIEW_SLOTS],
        }
    }
}

// --- Minimal zero-dependency FlatBuffers table reader/writer for `data/cache/views` ---

struct FbBuilder {
    buf: Vec<u8>,
}

impl FbBuilder {
    fn new() -> Self {
        Self {
            buf: Vec::with_capacity(2048),
        }
    }

    fn align(&mut self, align: usize) {
        let rem = self.buf.len() % align;
        if rem != 0 {
            self.buf.resize(self.buf.len() + (align - rem), 0);
        }
    }

    fn push_u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    fn push_u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn push_f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn write_string(&mut self, s: &str) -> usize {
        self.align(4);
        let pos = self.buf.len();
        self.push_u32(s.len() as u32);
        self.buf.extend_from_slice(s.as_bytes());
        self.push_u8(0);
        self.align(4);
        pos
    }
}

fn fb_read_u16(data: &[u8], off: usize) -> Option<u16> {
    let bytes: [u8; 2] = data.get(off..off + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(bytes))
}

fn fb_read_u32(data: &[u8], off: usize) -> Option<u32> {
    let bytes: [u8; 4] = data.get(off..off + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(bytes))
}

fn fb_read_i32(data: &[u8], off: usize) -> Option<i32> {
    let bytes: [u8; 4] = data.get(off..off + 4)?.try_into().ok()?;
    Some(i32::from_le_bytes(bytes))
}

fn fb_read_f32(data: &[u8], off: usize) -> Option<f32> {
    let v = f32::from_bits(fb_read_u32(data, off)?);
    v.is_finite().then_some(v)
}

/// Resolves field byte offset inside a FlatBuffers table (`field_vtable_off` is `4, 6, 8, ...`).
fn fb_table_field_pos(data: &[u8], table_pos: usize, field_vtable_off: usize) -> Option<usize> {
    let soff = fb_read_i32(data, table_pos)?;
    let vtable_pos = usize::try_from(i64::try_from(table_pos).ok()? - i64::from(soff)).ok()?;
    let vtable_len = usize::from(fb_read_u16(data, vtable_pos)?);
    if vtable_len < 4 || field_vtable_off + 2 > vtable_len {
        return None;
    }
    let field_off = usize::from(fb_read_u16(data, vtable_pos + field_vtable_off)?);
    if field_off == 0 {
        return None;
    }
    table_pos.checked_add(field_off)
}

fn fb_follow_uoffset(data: &[u8], field_pos: usize) -> Option<usize> {
    let rel = fb_read_u32(data, field_pos)? as usize;
    let dst = field_pos.checked_add(rel)?;
    (dst < data.len()).then_some(dst)
}

fn fb_read_string(data: &[u8], str_pos: usize) -> Option<String> {
    let len = fb_read_u32(data, str_pos)? as usize;
    let start = str_pos.checked_add(4)?;
    let end = start.checked_add(len)?;
    let slice = data.get(start..end)?;
    Some(String::from_utf8_lossy(slice).into_owned())
}

fn fb_read_vec3(data: &[u8], table_pos: usize) -> [f32; 3] {
    let mut out = [0.0f32; 3];
    for (i, slot) in out.iter_mut().enumerate() {
        if let Some(fp) = fb_table_field_pos(data, table_pos, 4 + i * 2)
            && let Some(v) = fb_read_f32(data, fp)
        {
            *slot = v;
        }
    }
    out
}

fn fb_read_mat3(data: &[u8], table_pos: usize) -> [f32; 9] {
    let mut vals = [0.0f32; 9];
    for (i, slot) in vals.iter_mut().enumerate() {
        if let Some(fp) = fb_table_field_pos(data, table_pos, 4 + i * 2)
            && let Some(v) = fb_read_f32(data, fp)
        {
            *slot = v;
        }
    }
    vals
}

impl DcSavedViews {
    /// Encodes all 9 slots into exact `DirectorsCut.dll` (`0x10025a10`) uncompressed FlatBuffers
    /// wire format (standard forward-uoffset FlatBuffers layout).
    #[must_use]
    pub fn to_flatbuffers_bytes(&self) -> Vec<u8> {
        let mut b = FbBuilder::new();
        // Reserve root uoffset at [0..4]
        b.push_u32(0);

        // Shared vtables placed before tables (so table_pos - vtable_pos > 0 is positive soffset_t).
        // 1. Root vtable: [0x04] views vector, [0x06] version string
        b.align(4);
        let vt_root = b.buf.len();
        b.push_u16(8); // vtable_len = 4 + 2*2
        b.push_u16(12); // obj_len = 4 + 4 + 4
        b.push_u16(4); // views uoffset
        b.push_u16(8); // version uoffset

        // 2. CamView vtable: [0x04] pos, [0x06] rot, [0x08] fov, [0x0a] near, [0x0c] isValid
        b.align(4);
        let vt_view = b.buf.len();
        b.push_u16(14); // vtable_len = 4 + 5*2
        b.push_u16(24); // obj_len = 4 + 4 + 4 + 4 + 4 + 1 (+3 pad)
        b.push_u16(4);
        b.push_u16(8);
        b.push_u16(12);
        b.push_u16(16);
        b.push_u16(20);

        // 3. Vec3 vtable: [0x04] x, [0x06] y, [0x08] z
        b.align(4);
        let vt_vec3 = b.buf.len();
        b.push_u16(10);
        b.push_u16(16);
        b.push_u16(4);
        b.push_u16(8);
        b.push_u16(12);

        // 4. Mat3 vtable: [0x04..=0x14] m00..m22
        b.align(4);
        let vt_mat3 = b.buf.len();
        b.push_u16(22);
        b.push_u16(40);
        for i in 0..9u16 {
            b.push_u16(4 + i * 4);
        }

        // Write Root table
        b.align(4);
        let root_pos = b.buf.len();
        b.buf[0..4].copy_from_slice(&(root_pos as u32).to_le_bytes());
        b.push_i32((root_pos - vt_root) as i32);
        let root_views_field = b.buf.len();
        b.push_u32(0); // patched -> views vector
        let root_ver_field = b.buf.len();
        b.push_u32(0); // patched -> version string

        // Write version string
        let ver_pos = b.write_string(&self.version);
        let ver_rel = (ver_pos - root_ver_field) as u32;
        b.buf[root_ver_field..root_ver_field + 4].copy_from_slice(&ver_rel.to_le_bytes());

        // Write views vector header + slot uoffset placeholders
        b.align(4);
        let vec_pos = b.buf.len();
        let vec_rel = (vec_pos - root_views_field) as u32;
        b.buf[root_views_field..root_views_field + 4].copy_from_slice(&vec_rel.to_le_bytes());
        b.push_u32(DC_SAVED_VIEW_SLOTS as u32);
        let mut slot_uoff_fields = [0usize; DC_SAVED_VIEW_SLOTS];
        for slot_field in &mut slot_uoff_fields {
            *slot_field = b.buf.len();
            b.push_u32(0);
        }

        // Write each CamView table followed by its Vec3 + Mat3 child tables
        for (i, view) in self.slots.iter().enumerate() {
            b.align(4);
            let view_pos = b.buf.len();
            let elem_rel = (view_pos - slot_uoff_fields[i]) as u32;
            b.buf[slot_uoff_fields[i]..slot_uoff_fields[i] + 4]
                .copy_from_slice(&elem_rel.to_le_bytes());

            b.push_i32((view_pos - vt_view) as i32);
            let pos_field = b.buf.len();
            b.push_u32(0);
            let rot_field = b.buf.len();
            b.push_u32(0);
            b.push_f32(if view.fov.is_finite() { view.fov } else { 0.0 });
            b.push_f32(if view.near.is_finite() {
                view.near
            } else {
                0.0
            });
            b.push_u8(u8::from(view.is_valid));
            b.align(4);

            // Child Vec3 table
            let vec3_pos = b.buf.len();
            let pos_rel = (vec3_pos - pos_field) as u32;
            b.buf[pos_field..pos_field + 4].copy_from_slice(&pos_rel.to_le_bytes());
            b.push_i32((vec3_pos - vt_vec3) as i32);
            for c in view.pos {
                b.push_f32(if c.is_finite() { c } else { 0.0 });
            }

            // Child Mat3 table
            b.align(4);
            let mat3_pos = b.buf.len();
            let rot_rel = (mat3_pos - rot_field) as u32;
            b.buf[rot_field..rot_field + 4].copy_from_slice(&rot_rel.to_le_bytes());
            b.push_i32((mat3_pos - vt_mat3) as i32);
            for c in view.rot {
                b.push_f32(if c.is_finite() { c } else { 0.0 });
            }
        }

        b.buf
    }

    /// Decodes uncompressed FlatBuffers `data/cache/views` (`0x100260f0`).
    pub fn from_flatbuffers_bytes(data: &[u8]) -> Result<Self> {
        if data.len() < 8 {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: 8,
                available: data.len(),
            });
        }
        let root_pos = fb_read_u32(data, 0).ok_or_else(|| FormatError::InvalidData {
            context: "DirectorsCut views",
            detail: "missing root uoffset".to_string(),
        })? as usize;
        if root_pos >= data.len() {
            return Err(FormatError::InvalidData {
                context: "DirectorsCut views",
                detail: format!("root offset {root_pos} out of range ({})", data.len()),
            });
        }
        let version = fb_table_field_pos(data, root_pos, 6)
            .and_then(|fp| fb_follow_uoffset(data, fp))
            .and_then(|sp| fb_read_string(data, sp))
            .unwrap_or_else(|| DC_VIEWS_VERSION.to_string());

        let mut out = Self {
            version,
            slots: [DcSavedView::default(); DC_SAVED_VIEW_SLOTS],
        };
        if let Some(vec_field) = fb_table_field_pos(data, root_pos, 4)
            && let Some(vec_pos) = fb_follow_uoffset(data, vec_field)
            && let Some(count) = fb_read_u32(data, vec_pos)
        {
            let n = (count as usize).min(DC_SAVED_VIEW_SLOTS);
            for i in 0..n {
                let Some(elem_field) = vec_pos.checked_add(4 + i * 4) else {
                    break;
                };
                let Some(view_pos) = fb_follow_uoffset(data, elem_field) else {
                    continue;
                };
                let pos = fb_table_field_pos(data, view_pos, 4)
                    .and_then(|fp| fb_follow_uoffset(data, fp))
                    .map_or([0.0; 3], |tp| fb_read_vec3(data, tp));
                let rot = fb_table_field_pos(data, view_pos, 6)
                    .and_then(|fp| fb_follow_uoffset(data, fp))
                    .map_or([0.0; 9], |tp| fb_read_mat3(data, tp));
                let fov = fb_table_field_pos(data, view_pos, 8)
                    .and_then(|fp| fb_read_f32(data, fp))
                    .unwrap_or(0.0);
                let near = fb_table_field_pos(data, view_pos, 10)
                    .and_then(|fp| fb_read_f32(data, fp))
                    .unwrap_or(0.0);
                let is_valid = fb_table_field_pos(data, view_pos, 12)
                    .and_then(|fp| data.get(fp).copied())
                    .is_some_and(|b| b != 0);
                out.slots[i] = DcSavedView {
                    pos,
                    rot,
                    fov,
                    near,
                    is_valid,
                };
            }
        }
        Ok(out)
    }

    /// Loads `data/cache/views` from `paths` (empty 9 slots if missing or corrupted).
    #[must_use]
    pub fn load_or_default(paths: &DcPaths) -> Self {
        let Some(p) = paths.resolve_readable_state("data/cache/views") else {
            return Self::default();
        };
        let Ok(bytes) = fs::read(&p) else {
            return Self::default();
        };
        Self::from_flatbuffers_bytes(&bytes).unwrap_or_default()
    }

    /// Atomically persists all 9 slots in uncompressed FlatBuffers format under `paths.user_views_path()`.
    pub fn save_atomic(&self, paths: &DcPaths) -> Result<PathBuf> {
        let path = paths.user_views_path();
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        write_atomic_bytes(&path, &self.to_flatbuffers_bytes())?;
        Ok(path)
    }
}

/// Per-car camera anchor & FOV data parsed from `<car>.ini` (`DirectorsCut.dll!0x1001dbb0`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcCarCameraData {
    /// `[Point_Center] Pos` in car-local RBR RH Z-up coordinates (`fallback = (0, -1.188537, 0.607334)`).
    pub point_center: [f32; 3],
    /// `[Cam_internal] Pos` in car-local RBR RH Z-up coordinates (`fallback = (0, 0, 0)`).
    pub cam_internal_pos: [f32; 3],
    /// `[Cam_internal] FOV` converted from radians to degrees (`fallback = 75.0`).
    pub cam_internal_fov_deg: f32,
    /// `[Cam_external] FOV` converted from radians to degrees (`fallback = 75.0`).
    pub cam_external_fov_deg: f32,
}

impl Default for DcCarCameraData {
    fn default() -> Self {
        Self {
            point_center: [0.0, -1.188_537, 0.607_334],
            cam_internal_pos: [0.0, 0.0, 0.0],
            cam_internal_fov_deg: 75.0,
            cam_external_fov_deg: 75.0,
        }
    }
}

fn parse_car_ini_vec3(raw: &str) -> Option<[f32; 3]> {
    let mut nums = raw
        .split(|c: char| c.is_ascii_whitespace() || c == ',')
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<f32>().ok().filter(|v| v.is_finite()));
    Some([nums.next()?, nums.next()?, nums.next()?])
}

impl DcCarCameraData {
    /// Parses `[Point_Center]`, `[Cam_internal]`, and `[Cam_external]` from a car `.ini` file
    /// matching `DirectorsCut.dll!0x1001dbb0`.
    #[must_use]
    pub fn parse_car_ini(text: &str) -> Self {
        let doc = IniDoc::parse_str(text);
        let mut out = Self::default();
        // Retail `0x1001e21a..0x1001e233` & `0x1001e47a..0x1001e493`: swap Y <-> Z
        // from LH Y-up car INI (`X, Y_up, Z_fwd`) into RH Z-up (`X, Z_fwd, Y_up`).
        if let Some(raw) = doc.get("Point_Center", "Pos")
            && let Some(v) = parse_car_ini_vec3(raw)
        {
            out.point_center = [v[0], v[2], v[1]];
        }
        if let Some(raw) = doc.get("Cam_internal", "Pos")
            && let Some(v) = parse_car_ini_vec3(raw)
        {
            out.cam_internal_pos = [v[0], v[2], v[1]];
        }
        // Retail `0x1001e6a7..0x1001e6bf` & `0x1001e8c7..0x1001e8df`: `atof(FOV) * 180 / PI` unclamped.
        if let Some(raw) = doc.get("Cam_internal", "FOV")
            && let Ok(rad) = raw.trim().parse::<f32>()
            && rad.is_finite()
        {
            out.cam_internal_fov_deg = rad.to_degrees();
        }
        if let Some(raw) = doc.get("Cam_external", "FOV")
            && let Ok(rad) = raw.trim().parse::<f32>()
            && rad.is_finite()
        {
            out.cam_external_fov_deg = rad.to_degrees();
        }
        out
    }

    /// Loads camera data from a car `.sgc`/`.ini` path under `game_root` (falls back to defaults).
    #[must_use]
    pub fn load_for_car_path(game_root: &Path, car_rel_or_abs: &str) -> Self {
        let mut ini_rel = car_rel_or_abs.replace('\\', "/");
        // `A1-O2-5`: check raw bytes so non-ASCII UTF-8 strings never panic at `len - 4`.
        let n = ini_rel.len();
        if n >= 4 && ini_rel.as_bytes()[n - 4..].eq_ignore_ascii_case(b".sgc") {
            ini_rel.truncate(n - 4);
            ini_rel.push_str(".ini");
        }
        let cand = Path::new(&ini_rel);
        let path = if cand.is_file() {
            Some(cand.to_path_buf())
        } else {
            resolve_path_ci(game_root, &ini_rel)
        };
        let Some(p) = path else {
            return Self::default();
        };
        let Ok(bytes) = fs::read(&p) else {
            return Self::default();
        };
        let text = String::from_utf8_lossy(&bytes);
        Self::parse_car_ini(&text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_config_roundtrip_version_migration_and_retail_mouse_aliasing() {
        let cfg = DcConfig {
            skip_tutorial: true,
            default_chase_cam_fov: 62.5,
            freecam_type: DcFreecamType::Esdf,
            freecam_mode: DcFreecamMode::Flying,
            mouse_fov_sensitivity: 0.015,
            mouse_fov_precision: 4.5,
            mouse_sensitivity: 1.75, // retail INI does not persist 0x101010d8 (STAGE-B-S6-16)
            mouse_rotation_precision: 12.0, // retail INI does not persist 0x101010e8 (STAGE-B-S6-16)
            menu_background_opacity: 180,
            ..Default::default()
        };

        let ini = cfg.to_ini_string();
        // Retail `0x100e1384`/`0x100e1380` serializes bools as `1`/`0`.
        assert!(ini.contains("skipTutorial = 1\n"));
        assert!(ini.contains("logKeyPressAction = 0\n"));
        let (parsed, migrated) = DcConfig::parse_ini(&ini);
        assert!(!migrated);
        assert!(parsed.skip_tutorial);
        assert!((parsed.default_chase_cam_fov - 62.5).abs() < 1e-4);
        assert_eq!(parsed.freecam_type, DcFreecamType::Esdf);
        assert_eq!(parsed.freecam_mode, DcFreecamMode::Flying);
        assert!((parsed.mouse_fov_sensitivity - 0.015).abs() < 1e-6);
        assert!((parsed.mouse_fov_precision - 4.5).abs() < 1e-5);
        // Retail aliasing keeps runtime rotation sensitivity/precision at factory defaults on reload.
        assert!((parsed.mouse_sensitivity - 0.5).abs() < 1e-6);
        assert!((parsed.mouse_rotation_precision - 5.0).abs() < 1e-6);
        assert_eq!(parsed.menu_background_opacity, 180);

        // Out-of-range float/int restores factory default instead of clamping (`0x100972a3`),
        // and `atoi("true") == 0` reads as `false` (`0x10096d9e`).
        let (oor, oor_mig) = DcConfig::parse_ini(
            "[General]\nconfigVersion = 1.0.5\nskipTutorial = true\ndefaultChaseCamFov = 999.0\n[Style]\nmenuBackgroundOpacity = 999\n",
        );
        assert!(!oor_mig, "semver >= 1.0.4 must not reset");
        assert!(!oor.skip_tutorial, "atoi(\"true\") == 0");
        assert!((oor.default_chase_cam_fov - 75.0).abs() < 1e-6);
        assert_eq!(oor.menu_background_opacity, 105);

        // Outdated version (< 1.0.4) resets to defaults with migrated = true (`0x10023fc0`).
        let (old_parsed, old_migrated) =
            DcConfig::parse_ini("[General]\nconfigVersion = 1.0.3\nskipTutorial = 1\n");
        assert!(old_migrated);
        assert!(!old_parsed.skip_tutorial);
    }

    #[test]
    fn dc_hotkeys_toml_roundtrip_and_version_check() {
        let mut hk = DcHotkeys::default();
        assert_eq!(hk.display(DcHotkeyAction::ToggleFreecam), "F9");
        assert_eq!(hk.display(DcHotkeyAction::ToggleFreecamMode), "F8");
        assert_eq!(hk.display(DcHotkeyAction::ChangeCamPrevious), "Shift + TAB");
        assert_eq!(hk.display(DcHotkeyAction::CamSpecialA1), "Ctrl + 2");
        assert_eq!(hk.display(DcHotkeyAction::EsdfMoveForward), "E");
        assert_eq!(vk_display_name(0x2D), "INS");
        assert_eq!(vk_display_name(0x2E), "DEL");
        assert_eq!(vk_display_name(0x2C), "PRTSC");
        assert_eq!(vk_display_name(0x60), "NUM0");
        assert_eq!(vk_display_name(0x6A), "MULTIPLY");
        assert_eq!(vk_display_name(0x7C), "F13");
        assert_eq!(vk_display_name(0xBA), "OEM_1");
        assert_eq!(vk_display_name(0x05), "XBUTTON1");
        assert_eq!(vk_display_name(0x06), "XBUTTON2");
        assert_eq!(vk_display_name(0x08), "BACK");
        assert_eq!(vk_display_name(0x14), "CAPS");
        assert_eq!(vk_display_name(0x21), "PGUP");
        assert_eq!(vk_display_name(0x22), "PGDN");
        assert_eq!(vk_display_name(0x24), "HOME");
        assert_eq!(vk_display_name(0x25), "LEFT");
        assert_eq!(vk_display_name(0x26), "UP");
        assert_eq!(vk_display_name(0xFC), "Unknown");
        assert_eq!(vk_display_name(0xFD), "PA1");
        assert_eq!(vk_display_name(0xFE), "OEM_CLEAR");
        assert_eq!(vk_display_name(0xFF), "Unknown");

        hk.set(
            DcHotkeyAction::ToggleFreecam,
            DcKeyBinding::with_alt(0x79, true, false, true),
        );
        hk.set(
            DcHotkeyAction::EsdfMoveForward,
            DcKeyBinding::with_alt(0x57, true, true, true), // continuous key strips modifiers
        );
        assert!(!hk.get(DcHotkeyAction::EsdfMoveForward).ctrl);
        assert!(!hk.get(DcHotkeyAction::EsdfMoveForward).shift);
        assert!(!hk.get(DcHotkeyAction::EsdfMoveForward).alt);

        let toml = hk.to_toml_string();
        assert!(toml.contains("# Factory hotkey are shown in decimal values."));
        assert!(toml.contains("# -------------------------------- END ------------------------------\n\n\n"));
        assert!(toml.contains("vkCode = 121\n"));
        assert!(toml.contains("alt = true\n"));
        let (parsed, migrated) = DcHotkeys::parse_toml(&toml);
        assert!(!migrated);
        assert_eq!(parsed, hk);

        // 1.0.8 preserves custom binds while migrating default ToggleFreecamMode / CamSpecial* keys.
        let (mig108, did_mig) = DcHotkeys::parse_toml(
            "version = \"1.0.8\"\n\
             [TOGGLE_FREECAM]\nvkCode = 65\n\
             [TOGGLE_FREECAM_MODE]\nvkCode = 0x79\n\
             [CAM_SPECIAL_A1]\nvkCode = 0x31\nctrl = true\n\
             [CAM_SPECIAL_B2]\nvkCode = 0x32\nshift = true\n",
        );
        assert!(did_mig);
        assert_eq!(mig108.get(DcHotkeyAction::ToggleFreecam).vk_code, 65);
        assert_eq!(mig108.get(DcHotkeyAction::ToggleFreecamMode).vk_code, 0x77);
        assert_eq!(mig108.get(DcHotkeyAction::CamSpecialA1).vk_code, 0x32);
        assert_eq!(mig108.get(DcHotkeyAction::CamSpecialB2).vk_code, 0x33);

        // < 1.0.8 resets to defaults.
        let (bad, bad_mig) = DcHotkeys::parse_toml("version = \"1.0.7\"\n[TOGGLE_FREECAM]\nvkCode = 65\n");
        assert!(bad_mig);
        assert_eq!(bad, DcHotkeys::default());
    }

    #[test]
    fn dc_saved_views_flatbuffers_roundtrip_and_corrupt_guards() {
        let mut views = DcSavedViews::default();
        views.slots[0] = DcSavedView {
            pos: [12.5, -44.25, 3.75],
            rot: [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            fov: 42.5,
            near: 0.25,
            is_valid: true,
        };
        views.slots[8] = DcSavedView {
            pos: [-1037.049, -1268.64, 333.1],
            rot: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            fov: 64.0,
            near: 1.0,
            is_valid: true,
        };

        let bytes = views.to_flatbuffers_bytes();
        let decoded = DcSavedViews::from_flatbuffers_bytes(&bytes).expect("decode FlatBuffers");
        assert_eq!(decoded, views);
        // Empty slot defaults match retail `0x10026225` (zeroed rot/fov/near).
        assert_eq!(decoded.slots[1].rot, [0.0; 9]);
        assert_eq!(decoded.slots[1].fov, 0.0);
        assert_eq!(decoded.slots[1].near, 0.0);

        // Non-"1.0.0" version string must not hard-error (`0x10026590`).
        let mut v2 = views.clone();
        v2.version = "2.0.0".to_string();
        let decoded_v2 =
            DcSavedViews::from_flatbuffers_bytes(&v2.to_flatbuffers_bytes()).expect("v2 views");
        assert_eq!(decoded_v2.version, "2.0.0");

        // Truncated buffers must fail cleanly without panicking.
        assert!(DcSavedViews::from_flatbuffers_bytes(&[]).is_err());
        assert!(DcSavedViews::from_flatbuffers_bytes(&bytes[..6]).is_err());
    }

    #[test]
    fn dc_shipped_eng_toml_loads_and_substitutes_hotkeys() {
        let eng_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Plugins/DirectorsCut/data/language/eng.toml");
        if !eng_path.is_file() {
            return;
        }
        let text = fs::read_to_string(&eng_path).expect("read shipped eng.toml");
        let lang = DcLanguage::parse_toml(&text).expect("parse shipped eng.toml");
        assert_eq!(lang.language, "ENG");
        assert_eq!(lang.version, "1.0.0");
        assert!(
            lang.entry_count() >= 100,
            "expected >=100 entries in eng.toml, got {}",
            lang.entry_count()
        );
        let hk = DcHotkeys::default();
        let formatted = lang
            .format_with_hotkeys("freecamMenu", "general", &hk)
            .expect("freecamMenu.general");
        assert!(formatted.contains("F9"), "formatted={formatted}");
        assert!(!formatted.contains("{TOGGLE_FREECAM}"));
        let tut = lang
            .format_with_hotkeys("tutorial", "pageEnableDisable", &hk)
            .expect("tutorial.pageEnableDisable");
        assert!(tut.contains("TAB") && tut.contains("F9"));
    }

    #[test]
    fn dc_car_camera_data_parses_shipped_car_ini() {
        let synthetic = "[Point_Center]\nPos = 0.000000 0.607334 -1.188537\n\
                         [Cam_internal]\nPos = 0.339627 1.014271 -1.266099\nFOV = 1.2\n\
                         [Cam_external]\nFOV = 3.5\n";
        let s = DcCarCameraData::parse_car_ini(synthetic);
        // Retail `0x1001e21a` & `0x1001e47a` swap Y <-> Z (`[f0, f2, f1]`).
        assert!((s.point_center[0] - 0.0).abs() < 1e-6);
        assert!((s.point_center[1] - (-1.188_537)).abs() < 1e-6);
        assert!((s.point_center[2] - 0.607_334).abs() < 1e-6);
        assert!((s.cam_internal_pos[0] - 0.339_627).abs() < 1e-6);
        assert!((s.cam_internal_pos[1] - (-1.266_099)).abs() < 1e-6);
        assert!((s.cam_internal_pos[2] - 1.014_271).abs() < 1e-6);
        assert!((s.cam_external_fov_deg - 3.5f32.to_degrees()).abs() < 1e-4);

        let game_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !game_root.join("Cars/impreza03/impreza03.ini").is_file() {
            return;
        }
        let data = DcCarCameraData::load_for_car_path(&game_root, "Cars/impreza03/impreza03.sgc");
        assert!(data.point_center[2] > 0.0, "Z must be positive car height after Y<->Z swap");
        assert!(data.point_center[1] < 0.0, "Y must be negative car forward after Y<->Z swap");
        assert!(data.cam_internal_fov_deg > 20.0 && data.cam_internal_fov_deg < 140.0);
        assert!(data.cam_external_fov_deg > 20.0 && data.cam_external_fov_deg < 140.0);
    }
}
