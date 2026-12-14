//! Clean-room parser, serializer, `dxvk.conf` override reader, and per-car
//! `[openRBRVR] seatPosition` (with `[Cam_internal] Pos` fallback) persistence for `openRBRVR`
//! (v2.2.4).
//!
//! All 37 keys across root, `[OpenXR]`, `[gfx.<name>]`, and `[experimental]`, parse clamps
//! (`worldScale [500, 1500]`, `predictionDampening [0, 100]`), legacy `"openxr-wmr"` alias, and
//! absent-in-TOML defaults (`lowpass*Filter = 1.0`, `desktopWindowMode = VrEye`) are verified from
//! `Plugins/openRBRVR.dll` (`0x10077a90..0x1007b900`, `0x1003a200..0x1003b380`, `0x1007bcb0`,
//! `0x100672b0..0x1006785e`, `0x100681e0..0x1006845e`).

use std::collections::BTreeMap;
use std::path::Path;

use crate::Result;
use crate::toml_mini::{TomlValue, format_toml_key_segment, parse_toml_document};

/// Horizon-lock axis bitmask (`openRBRVR.dll` `g::cfg.lockToHorizon` `+0x1c`).
pub const VR_HORIZON_LOCK_ROLL: u8 = 0x01;
pub const VR_HORIZON_LOCK_PITCH: u8 = 0x02;
pub const VR_HORIZON_LOCK_YAW: u8 = 0x04;

/// VR runtime selector (`openRBRVR.dll` `0x1007ad34`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VrRuntimeKind {
    #[default]
    SteamVr,
    OpenXr,
}

impl VrRuntimeKind {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        match s.to_ascii_lowercase().as_str() {
            "openxr" | "openxr-wmr" => Self::OpenXr,
            _ => Self::SteamVr,
        }
    }

    #[must_use]
    pub const fn as_toml_str(self) -> &'static str {
        match self {
            Self::SteamVr => "steamvr",
            Self::OpenXr => "openxr",
        }
    }
}

/// Desktop companion mirror mode (`openRBRVR.dll` `desktopWindowMode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VrDesktopWindowMode {
    Off,
    #[default]
    VrEye,
    /// Separate 2D bonnet camera pass ("Bonnet camera" in UI).
    Static,
}

impl VrDesktopWindowMode {
    #[must_use]
    pub fn parse(s: &str) -> Self {
        match s.to_ascii_lowercase().as_str() {
            "off" => Self::Off,
            "static" => Self::Static,
            _ => Self::VrEye,
        }
    }

    #[must_use]
    pub const fn as_toml_str(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::VrEye => "vreye",
            Self::Static => "static",
        }
    }
}

/// Debug HUD verbosity (`openRBRVR.dll` `debugMode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VrDebugMode {
    #[default]
    All = 0,
    FpsOnly = 1,
}

impl VrDebugMode {
    #[must_use]
    pub const fn from_u32(v: u32) -> Self {
        if v == 1 { Self::FpsOnly } else { Self::All }
    }
}

/// Eye selected for desktop companion mirror (`openRBRVR.dll` `desktopEye`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VrDesktopEye {
    #[default]
    Left = 0,
    Right = 1,
}

impl VrDesktopEye {
    #[must_use]
    pub const fn from_u32(v: u32) -> Self {
        if v == 0 { Self::Left } else { Self::Right }
    }
}

/// Per-stage or default `[gfx.<name>]` graphics profile (`openRBRVR.dll` `0x10090660..0x10090d59`).
#[derive(Debug, Clone, PartialEq)]
pub struct VrGfxProfile {
    pub super_sampling: f32,
    pub anti_aliasing: Option<i32>,
    pub stages: Vec<i32>,
    /// Per-profile override (`quadViewRendering`; also accepts `.sample`'s legacy alias `foveatedRendering`).
    pub quad_view_rendering: Option<bool>,
    /// Per-profile override (`multiViewRendering`).
    pub multi_view_rendering: Option<bool>,
}

impl Default for VrGfxProfile {
    fn default() -> Self {
        Self {
            super_sampling: 1.0,
            anti_aliasing: None,
            stages: Vec::new(),
            quad_view_rendering: None,
            multi_view_rendering: None,
        }
    }
}

/// Resolved effective graphics settings for a specific stage ID.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResolvedVrGfxProfile {
    pub super_sampling: f32,
    pub anti_aliasing: i32,
    pub quad_view_rendering: bool,
    pub multi_view_rendering: bool,
}

/// Fallback values parsed from `<cwd>/dxvk.conf` (`openRBRVR.dll` `0x1007bcb0..0x1007c5a9`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DxvkConfOverrides {
    pub force_swapchain_msaa: Option<i32>,
    pub sampler_anisotropy: Option<i32>,
}

impl DxvkConfOverrides {
    #[must_use]
    pub fn parse(input: &str) -> Self {
        let input = input.strip_prefix('\u{feff}').unwrap_or(input);
        let mut out = Self::default();
        for raw_line in input.lines() {
            let line = raw_line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let key = k.trim();
            let val = v.trim();
            if key.eq_ignore_ascii_case("d3d9.forceSwapchainMSAA")
                && let Ok(n) = val.parse::<i32>()
            {
                out.force_swapchain_msaa = Some(n.max(0));
            } else if key.eq_ignore_ascii_case("d3d9.samplerAnisotropy")
                && let Ok(n) = val.parse::<i32>()
            {
                out.sampler_anisotropy = Some(n.max(0));
            }
        }
        out
    }
}

/// Complete `Plugins/openRBRVR.toml` configuration (all 37 verified keys in v2.2.4).
#[derive(Debug, Clone, PartialEq)]
pub struct OpenRbrVrConfig {
    // Root keys (29)
    pub menu_size: f32,
    pub menu_scene: bool,
    pub overlay_size: f32,
    pub overlay_translate_x: f32,
    pub overlay_translate_y: f32,
    pub overlay_translate_z: f32,
    pub lock_to_horizon: u8,
    pub horizon_lock_multiplier: f64,
    pub lowpass_roll_filter: f32,
    pub lowpass_pitch_filter: f32,
    pub lowpass_yaw_filter: f32,
    /// Legacy dead field in v2.2.4 — parsed and serialized for schema parity.
    pub horizon_lock_flip: bool,
    pub desktop_window_mode: VrDesktopWindowMode,
    pub draw_loading_screen: bool,
    pub debug: bool,
    pub debug_mode: VrDebugMode,
    pub render_pause_menu_3d: bool,
    pub render_pre_stage_3d: bool,
    pub render_replays_3d: bool,
    pub runtime: VrRuntimeKind,
    pub desktop_window_offset_x: i32,
    pub desktop_window_offset_y: i32,
    pub desktop_window_size: i32,
    pub desktop_eye: VrDesktopEye,
    pub render_particles: bool,
    pub always_render_particles_in_replay: bool,
    pub multi_view_rendering: bool,
    pub recenter_at_session_start: bool,
    pub recenter_at_stage_start: bool,
    pub three_dof: bool,

    // [OpenXR] (7)
    /// Milli-scale (`1000 = 100.0%`), clamped on parse to `[500, 1500]`.
    pub world_scale: i32,
    pub quad_view_rendering: bool,
    pub peripheral_anti_aliasing: i32,
    pub motion_compensation: bool,
    /// Percent `[0, 100]`, clamped on parse.
    pub prediction_dampening: i64,
    pub xr_api_path_modification: bool,
    pub xr_api_layer_obsmirror: bool,

    // [gfx.<name>] profiles
    pub gfx: BTreeMap<String, VrGfxProfile>,

    // [experimental] (2)
    pub disable_multi_view: bool,
    pub adjust_display_time_ms: i64,

    // Side-channel fallback from `dxvk.conf` (`d3d9.samplerAnisotropy`, not serialized to TOML)
    pub sampler_anisotropy: Option<i32>,
}

impl Default for OpenRbrVrConfig {
    /// Absent-in-TOML parse defaults matching `openRBRVR.dll` v2.2.4 (`0x10077a90..0x1007b900`).
    fn default() -> Self {
        let mut gfx = BTreeMap::new();
        gfx.insert("default".to_string(), VrGfxProfile::default());
        Self {
            menu_size: 1.0,
            menu_scene: true,
            overlay_size: 1.0,
            overlay_translate_x: 0.0,
            overlay_translate_y: 0.0,
            overlay_translate_z: 0.0,
            lock_to_horizon: 0,
            horizon_lock_multiplier: 1.0,
            lowpass_roll_filter: 1.0,
            lowpass_pitch_filter: 1.0,
            lowpass_yaw_filter: 1.0,
            horizon_lock_flip: false,
            desktop_window_mode: VrDesktopWindowMode::VrEye,
            draw_loading_screen: true,
            debug: false,
            debug_mode: VrDebugMode::All,
            render_pause_menu_3d: true,
            render_pre_stage_3d: false,
            render_replays_3d: false,
            runtime: VrRuntimeKind::SteamVr,
            desktop_window_offset_x: 0,
            desktop_window_offset_y: 0,
            desktop_window_size: 100,
            desktop_eye: VrDesktopEye::Left,
            render_particles: true,
            always_render_particles_in_replay: false,
            multi_view_rendering: false,
            recenter_at_session_start: false,
            recenter_at_stage_start: false,
            three_dof: false,

            world_scale: 1000,
            quad_view_rendering: false,
            peripheral_anti_aliasing: 0,
            motion_compensation: false,
            prediction_dampening: 0,
            xr_api_path_modification: true,
            xr_api_layer_obsmirror: true,

            gfx,

            disable_multi_view: false,
            adjust_display_time_ms: 0,

            sampler_anisotropy: None,
        }
    }
}

/// Matches `toml++` `node::value<int>()` (`openRBRVR.dll!0x1007b040..0x1007b04c`,
/// `0x1007b84e..0x1007b8c8`, `0x1007b1e9..0x1007b217`, `0x10078cc4..0x10078cf1`):
/// - Rejects `>32-bit` `i64` overflow (`None` -> field default) instead of silently truncating;
/// - Accepts exact-integer `f64` floats in `i32::MIN..=i32::MAX` (e.g. `1200.0`, rejecting `1200.5`);
/// - Accepts `Bool` as `0`/`1`.
fn toml_value_as_i32(v: &TomlValue) -> Option<i32> {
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

/// Matches `toml++` `node::value<float>()` (`openRBRVR.dll!0x100788b1..0x1007917d`,
/// `0x100907b0..0x100908e0`): accepts finite floats within `[-f32::MAX, +f32::MAX]`
/// (rejecting `f32` overflow to default) AND integers in exact 24-bit `f32` range
/// `[-16_777_216, +16_777_216]`.
fn toml_value_as_f32(v: &TomlValue) -> Option<f32> {
    match v {
        TomlValue::Float(f) if f.is_finite() && f.abs() <= f64::from(f32::MAX) => Some(*f as f32),
        TomlValue::Int(i) if (-16_777_216..=16_777_216).contains(i) => Some(*i as f32),
        _ => None,
    }
}

/// Matches `toml++` `node::value<double>()` (`openRBRVR.dll!0x100792ab..0x100792ca`):
/// accepts finite floats AND integers in exact 53-bit `f64` range `[-(1<<53), +(1<<53)]`.
fn toml_value_as_f64(v: &TomlValue) -> Option<f64> {
    const MAX_EXACT_F64_INT: i64 = 1i64 << 53;
    match v {
        TomlValue::Float(f) if f.is_finite() => Some(*f),
        TomlValue::Int(i) if (-MAX_EXACT_F64_INT..=MAX_EXACT_F64_INT).contains(i) => {
            Some(*i as f64)
        }
        _ => None,
    }
}

impl OpenRbrVrConfig {
    /// Parses `openRBRVR.toml` matching `openRBRVR.dll` v2.2.4 schema and value clamps.
    pub fn parse_toml(input: &str) -> Result<Self> {
        let root = parse_toml_document("openRBRVR.toml", input)?;
        let mut cfg = Self::default();

        if let Some(v) = root.get("menuSize").and_then(toml_value_as_f32) {
            cfg.menu_size = v;
        }
        if let Some(v) = root.get("menuScene").and_then(TomlValue::as_bool) {
            cfg.menu_scene = v;
        }
        if let Some(v) = root.get("overlaySize").and_then(toml_value_as_f32) {
            cfg.overlay_size = v;
        }
        if let Some(v) = root.get("overlayTranslateX").and_then(toml_value_as_f32) {
            cfg.overlay_translate_x = v;
        }
        if let Some(v) = root.get("overlayTranslateY").and_then(toml_value_as_f32) {
            cfg.overlay_translate_y = v;
        }
        if let Some(v) = root.get("overlayTranslateZ").and_then(toml_value_as_f32) {
            cfg.overlay_translate_z = v;
        }
        if let Some(v) = root.get("lockToHorizon").and_then(toml_value_as_i32) {
            cfg.lock_to_horizon = v as u8;
        }
        if let Some(v) = root.get("horizonLockMultiplier").and_then(toml_value_as_f64) {
            cfg.horizon_lock_multiplier = v;
        }
        if let Some(v) = root.get("lowpassRollFilter").and_then(toml_value_as_f32) {
            cfg.lowpass_roll_filter = v;
        }
        if let Some(v) = root.get("lowpassPitchFilter").and_then(toml_value_as_f32) {
            cfg.lowpass_pitch_filter = v;
        }
        if let Some(v) = root.get("lowpassYawFilter").and_then(toml_value_as_f32) {
            cfg.lowpass_yaw_filter = v;
        }
        if let Some(v) = root.get("horizonLockFlip").and_then(TomlValue::as_bool) {
            cfg.horizon_lock_flip = v;
        }
        if let Some(v) = root.get("desktopWindowMode").and_then(TomlValue::as_str) {
            cfg.desktop_window_mode = VrDesktopWindowMode::parse(v);
        }
        if let Some(v) = root.get("drawLoadingScreen").and_then(TomlValue::as_bool) {
            cfg.draw_loading_screen = v;
        }
        if let Some(v) = root.get("debug").and_then(TomlValue::as_bool) {
            cfg.debug = v;
        }
        if let Some(v) = root.get("debugMode").and_then(toml_value_as_i32) {
            cfg.debug_mode = VrDebugMode::from_u32(v.max(0) as u32);
        }
        if let Some(v) = root.get("renderPauseMenu3d").and_then(TomlValue::as_bool) {
            cfg.render_pause_menu_3d = v;
        }
        if let Some(v) = root.get("renderPreStage3d").and_then(TomlValue::as_bool) {
            cfg.render_pre_stage_3d = v;
        }
        if let Some(v) = root.get("renderReplays3d").and_then(TomlValue::as_bool) {
            cfg.render_replays_3d = v;
        }
        if let Some(v) = root.get("runtime").and_then(TomlValue::as_str) {
            cfg.runtime = VrRuntimeKind::parse(v);
        }
        if let Some(v) = root.get("desktopWindowOffsetX").and_then(toml_value_as_i32) {
            cfg.desktop_window_offset_x = v;
        }
        if let Some(v) = root.get("desktopWindowOffsetY").and_then(toml_value_as_i32) {
            cfg.desktop_window_offset_y = v;
        }
        if let Some(v) = root.get("desktopWindowSize").and_then(toml_value_as_i32) {
            cfg.desktop_window_size = v;
        }
        if let Some(v) = root.get("desktopEye").and_then(toml_value_as_i32) {
            cfg.desktop_eye = VrDesktopEye::from_u32(v.max(0) as u32);
        }
        if let Some(v) = root.get("renderParticles").and_then(TomlValue::as_bool) {
            cfg.render_particles = v;
        }
        if let Some(v) = root
            .get("alwaysRenderParticlesInReplay")
            .and_then(TomlValue::as_bool)
        {
            cfg.always_render_particles_in_replay = v;
        }
        if let Some(v) = root.get("multiViewRendering").and_then(TomlValue::as_bool) {
            cfg.multi_view_rendering = v;
        }
        if let Some(v) = root
            .get("recenterAtSessionStart")
            .and_then(TomlValue::as_bool)
        {
            cfg.recenter_at_session_start = v;
        }
        if let Some(v) = root
            .get("recenterAtStageStart")
            .and_then(TomlValue::as_bool)
        {
            cfg.recenter_at_stage_start = v;
        }
        if let Some(v) = root.get("3dof").and_then(TomlValue::as_bool) {
            cfg.three_dof = v;
        }

        if let Some(oxr) = root.get("OpenXR").and_then(TomlValue::as_table) {
            if let Some(v) = oxr.get("worldScale").and_then(toml_value_as_i32) {
                // `openRBRVR.dll!0x1007b8ce..0x1007b8e6` (`A1-R4-1`): explicit `[500, 1500]` clamp.
                cfg.world_scale = v.clamp(500, 1500);
            }
            if let Some(v) = oxr.get("quadViewRendering").and_then(TomlValue::as_bool) {
                cfg.quad_view_rendering = v;
            }
            if let Some(v) = oxr
                .get("peripheralAntiAliasing")
                .and_then(toml_value_as_i32)
            {
                cfg.peripheral_anti_aliasing = v;
            }
            if let Some(v) = oxr.get("motionCompensation").and_then(TomlValue::as_bool) {
                cfg.motion_compensation = v;
            }
            if let Some(v) = oxr
                .get("predictionDampening")
                .and_then(toml_value_as_i32)
            {
                // `openRBRVR.dll!0x1007b71b..0x1007b733` (`A1-R4-1`): explicit `[0, 100]` clamp.
                cfg.prediction_dampening = i64::from(v.clamp(0, 100));
            }
            if let Some(v) = oxr
                .get("xrApiPathModification")
                .and_then(TomlValue::as_bool)
            {
                cfg.xr_api_path_modification = v;
            }
            if let Some(v) = oxr.get("xrApiLayerObsmirror").and_then(TomlValue::as_bool) {
                cfg.xr_api_layer_obsmirror = v;
            }
        }

        if let Some(gfx_tbl) = root.get("gfx").and_then(TomlValue::as_table) {
            for (name, val) in gfx_tbl {
                let Some(prof_tbl) = val.as_table() else {
                    continue;
                };
                let mut prof = VrGfxProfile::default();
                // Exact `openRBRVR.dll!0x10090762..0x100908e0` (`A1-O4-12`): no parse-time clamp;
                // accepts floats and exact 24-bit `f32`-range integers (`[-16_777_216, 16_777_216]`).
                if let Some(ss) = prof_tbl.get("superSampling").and_then(toml_value_as_f32) {
                    prof.super_sampling = ss;
                }
                // Exact `openRBRVR.dll!0x10090816..0x10090962` (`A1-O1-2`): key presence sets
                // `has_anti_aliasing = true` with initial `0` BEFORE validating the integer value,
                // blocking fallback to `[gfx.default].antiAliasing` on invalid/out-of-range values.
                if let Some(aa_val) = prof_tbl.get("antiAliasing") {
                    prof.anti_aliasing = Some(toml_value_as_i32(aa_val).unwrap_or(0));
                }
                // Exact `openRBRVR.dll!0x10090962..0x10090a38` (`stages`): checks `node_type == 4`
                // (TOML integer ONLY — skips floats & bools) and reads low 32 bits (`i as i32`).
                if let Some(arr) = prof_tbl.get("stages").and_then(TomlValue::as_array) {
                    prof.stages = arr
                        .iter()
                        .filter_map(TomlValue::as_i64)
                        .map(|i| i as i32)
                        .collect();
                }
                prof.quad_view_rendering = prof_tbl
                    .get("quadViewRendering")
                    .and_then(TomlValue::as_bool)
                    .or_else(|| {
                        // Legacy `.sample:44` alias accepted cleanly when `quadViewRendering` absent.
                        prof_tbl
                            .get("foveatedRendering")
                            .and_then(TomlValue::as_bool)
                    });
                prof.multi_view_rendering = prof_tbl
                    .get("multiViewRendering")
                    .and_then(TomlValue::as_bool);
                cfg.gfx.insert(name.clone(), prof);
            }
        }

        if let Some(exp) = root.get("experimental").and_then(TomlValue::as_table) {
            if let Some(v) = exp.get("disableMultiView").and_then(TomlValue::as_bool) {
                cfg.disable_multi_view = v;
            }
            if let Some(v) = exp.get("adjustDisplayTimeMs").and_then(toml_value_as_i32) {
                cfg.adjust_display_time_ms = i64::from(v);
            }
        }

        Ok(cfg)
    }

    pub fn load_from_path(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)?;
        Self::parse_toml(&text)
    }

    /// Applies `dxvk.conf` overrides (`openRBRVR.dll!0x1007bcb0`, called after `Config::from_toml`
    /// at `0x10077556`): unconditionally overrides `gfx["default"].antiAliasing` (`0x1007c22f`)
    /// and `samplerAnisotropy` (`0x1007c48e`) when present in `dxvk.conf`.
    pub fn apply_dxvk_fallbacks(&mut self, dxvk: &DxvkConfOverrides) {
        if let Some(msaa) = dxvk.force_swapchain_msaa {
            let def = self.gfx.entry("default".to_string()).or_default();
            def.anti_aliasing = Some(msaa);
        }
        if dxvk.sampler_anisotropy.is_some() {
            self.sampler_anisotropy = dxvk.sampler_anisotropy;
        }
    }

    /// Resolves the active `[gfx.*]` profile for `stage_id`, falling back to `gfx["default"]`.
    #[must_use]
    pub fn resolve_gfx_for_stage(&self, stage_id: i32) -> ResolvedVrGfxProfile {
        let matched = self
            .gfx
            .iter()
            .find(|(name, p)| name.as_str() != "default" && p.stages.contains(&stage_id))
            .map(|(_, p)| p)
            .or_else(|| self.gfx.get("default"));
        let def_aa = self
            .gfx
            .get("default")
            .and_then(|p| p.anti_aliasing)
            .unwrap_or(0);
        match matched {
            Some(p) => ResolvedVrGfxProfile {
                super_sampling: p.super_sampling,
                anti_aliasing: p.anti_aliasing.unwrap_or(def_aa),
                quad_view_rendering: p.quad_view_rendering.unwrap_or(self.quad_view_rendering),
                multi_view_rendering: p.multi_view_rendering.unwrap_or(self.multi_view_rendering),
            },
            None => ResolvedVrGfxProfile {
                super_sampling: 1.0,
                anti_aliasing: def_aa,
                quad_view_rendering: self.quad_view_rendering,
                multi_view_rendering: self.multi_view_rendering,
            },
        }
    }

    /// Serializes `OpenRbrVrConfig` to deterministic `openRBRVR.toml` text (floats rounded to
    /// 3 decimals matching `Config::to_toml` `0x1003a200`).
    #[must_use]
    pub fn to_toml(&self) -> String {
        use std::fmt::Write;
        let mut out = String::with_capacity(1536);
        let _ = writeln!(out, "3dof = {}", self.three_dof);
        let _ = writeln!(
            out,
            "alwaysRenderParticlesInReplay = {}",
            self.always_render_particles_in_replay
        );
        let _ = writeln!(out, "debug = {}", self.debug);
        let _ = writeln!(out, "debugMode = {}", self.debug_mode as u32);
        let _ = writeln!(out, "desktopEye = {}", self.desktop_eye as u32);
        let _ = writeln!(
            out,
            "desktopWindowMode = '{}'",
            self.desktop_window_mode.as_toml_str()
        );
        let _ = writeln!(out, "desktopWindowOffsetX = {}", self.desktop_window_offset_x);
        let _ = writeln!(out, "desktopWindowOffsetY = {}", self.desktop_window_offset_y);
        let _ = writeln!(out, "desktopWindowSize = {}", self.desktop_window_size);
        let _ = writeln!(out, "drawLoadingScreen = {}", self.draw_loading_screen);
        let _ = writeln!(out, "horizonLockFlip = {}", self.horizon_lock_flip);
        let _ = writeln!(
            out,
            "horizonLockMultiplier = {:.3}",
            self.horizon_lock_multiplier
        );
        let _ = writeln!(out, "lockToHorizon = {}", self.lock_to_horizon);
        let _ = writeln!(out, "lowpassPitchFilter = {:.3}", self.lowpass_pitch_filter);
        let _ = writeln!(out, "lowpassRollFilter = {:.3}", self.lowpass_roll_filter);
        let _ = writeln!(out, "lowpassYawFilter = {:.3}", self.lowpass_yaw_filter);
        let _ = writeln!(out, "menuScene = {}", self.menu_scene);
        let _ = writeln!(out, "menuSize = {:.3}", self.menu_size);
        let _ = writeln!(out, "multiViewRendering = {}", self.multi_view_rendering);
        let _ = writeln!(out, "overlaySize = {:.3}", self.overlay_size);
        let _ = writeln!(out, "overlayTranslateX = {:.3}", self.overlay_translate_x);
        let _ = writeln!(out, "overlayTranslateY = {:.3}", self.overlay_translate_y);
        let _ = writeln!(out, "overlayTranslateZ = {:.3}", self.overlay_translate_z);
        let _ = writeln!(
            out,
            "recenterAtSessionStart = {}",
            self.recenter_at_session_start
        );
        let _ = writeln!(
            out,
            "recenterAtStageStart = {}",
            self.recenter_at_stage_start
        );
        let _ = writeln!(out, "renderParticles = {}", self.render_particles);
        let _ = writeln!(out, "renderPauseMenu3d = {}", self.render_pause_menu_3d);
        let _ = writeln!(out, "renderPreStage3d = {}", self.render_pre_stage_3d);
        let _ = writeln!(out, "renderReplays3d = {}", self.render_replays_3d);
        let _ = writeln!(out, "runtime = '{}'", self.runtime.as_toml_str());

        let _ = writeln!(out, "\n[OpenXR]");
        let _ = writeln!(out, "motionCompensation = {}", self.motion_compensation);
        let _ = writeln!(
            out,
            "peripheralAntiAliasing = {}",
            self.peripheral_anti_aliasing
        );
        let _ = writeln!(out, "predictionDampening = {}", self.prediction_dampening);
        let _ = writeln!(out, "quadViewRendering = {}", self.quad_view_rendering);
        let _ = writeln!(out, "worldScale = {}", self.world_scale);
        let _ = writeln!(out, "xrApiLayerObsmirror = {}", self.xr_api_layer_obsmirror);
        let _ = writeln!(
            out,
            "xrApiPathModification = {}",
            self.xr_api_path_modification
        );

        for (name, prof) in &self.gfx {
            let seg = format_toml_key_segment(name);
            let _ = writeln!(out, "\n[gfx.{seg}]");
            let _ = writeln!(out, "superSampling = {:.3}", prof.super_sampling);
            if let Some(aa) = prof.anti_aliasing {
                let _ = writeln!(out, "antiAliasing = {aa}");
            }
            if !prof.stages.is_empty() && name != "default" {
                let list: Vec<String> = prof.stages.iter().map(i32::to_string).collect();
                let _ = writeln!(out, "stages = [{}]", list.join(", "));
            }
            if let Some(qv) = prof.quad_view_rendering {
                let _ = writeln!(out, "quadViewRendering = {qv}");
            }
            if let Some(mv) = prof.multi_view_rendering {
                let _ = writeln!(out, "multiViewRendering = {mv}");
            }
        }

        // Retail `openRBRVR.dll!0x1003b23f..0x1003b2fe` always writes `[experimental]`.
        let _ = writeln!(out, "\n[experimental]");
        let _ = writeln!(out, "disableMultiView = {}", self.disable_multi_view);
        let _ = writeln!(
            out,
            "adjustDisplayTimeMs = {}",
            self.adjust_display_time_ms
        );

        out
    }
}

fn read_ini_vec3(ini_text: &str, section_name: &str, key_name: &str) -> Option<[f32; 3]> {
    let ini_text = ini_text.strip_prefix('\u{feff}').unwrap_or(ini_text);
    let mut in_section = false;
    for raw_line in ini_text.lines() {
        let line = raw_line.split(';').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if let Some(sec) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            in_section = sec.trim().eq_ignore_ascii_case(section_name);
            continue;
        }
        if in_section
            && let Some((k, v)) = line.split_once('=')
            && k.trim().eq_ignore_ascii_case(key_name)
        {
            let nums: Vec<f32> = v
                .split_whitespace()
                .filter_map(|tok| tok.parse::<f32>().ok())
                .filter(|f| f.is_finite())
                .collect();
            if nums.len() >= 3 {
                return Some([nums[0], nums[1], nums[2]]);
            }
        }
    }
    None
}

/// Reads `[Cam_internal] Pos = x y z` from `<car>_personal.ini` or `<car>.ini`.
#[must_use]
pub fn read_car_internal_cam_pos(ini_text: &str) -> Option<[f32; 3]> {
    read_ini_vec3(ini_text, "Cam_internal", "Pos")
}

/// Reads per-car VR seat position matching `openRBRVR.dll!0x100672b0..0x1006785e`:
/// reads `[openRBRVR] seatPosition` first (`0x1006752e`/`0x1006757b`), falling back to
/// `[Cam_internal] Pos` (`0x1006774e`/`0x100677a3`) only when absent or invalid.
#[must_use]
pub fn read_car_vr_seat_pos(ini_text: &str) -> Option<[f32; 3]> {
    read_ini_vec3(ini_text, "openRBRVR", "seatPosition")
        .or_else(|| read_car_internal_cam_pos(ini_text))
}

/// Updates or inserts `[openRBRVR] seatPosition = {:.4} {:.4} {:.4}` matching
/// `openRBRVR.dll!0x100681e0..0x1006845e` without mutating 2D `[Cam_internal] Pos`.
#[must_use]
pub fn write_car_vr_seat_pos(ini_text: &str, pos: [f32; 3]) -> String {
    let san = |v: f32| if v.is_finite() { v } else { 0.0 };
    let formatted_line = format!(
        "seatPosition = {:.4} {:.4} {:.4}",
        san(pos[0]),
        san(pos[1]),
        san(pos[2])
    );

    let mut out_lines: Vec<String> = Vec::new();
    let mut in_vr = false;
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
            if in_vr && !key_written {
                out_lines.push(formatted_line.clone());
                key_written = true;
            }
            in_vr = sec.trim().eq_ignore_ascii_case("openRBRVR");
            if in_vr {
                section_found = true;
            }
            out_lines.push(raw_line.to_string());
            continue;
        }
        if in_vr
            && let Some((k, _)) = trimmed.split_once('=')
            && k.trim().eq_ignore_ascii_case("seatPosition")
        {
            if !key_written {
                out_lines.push(formatted_line.clone());
                key_written = true;
            }
            continue;
        }
        out_lines.push(raw_line.to_string());
    }

    if in_vr && !key_written {
        out_lines.push(formatted_line.clone());
    } else if !section_found {
        if !out_lines.is_empty() && !out_lines.last().is_some_and(String::is_empty) {
            out_lines.push(String::new());
        }
        out_lines.push("[openRBRVR]".to_string());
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
    fn openrbrvr_full_schema_clamps_aliases_dxvk_and_roundtrip() {
        let src = r#"
runtime = 'openxr-wmr'
menuSize = 1.25
menuScene = false
overlaySize = 0.85
overlayTranslateX = 0.05
overlayTranslateY = -0.10
overlayTranslateZ = 0.20
lockToHorizon = 3
horizonLockMultiplier = 0.75
lowpassRollFilter = 0.25
lowpassPitchFilter = 0.40
lowpassYawFilter = 0.15
horizonLockFlip = true
desktopWindowMode = 'static'
drawLoadingScreen = false
debug = true
debugMode = 1
renderPauseMenu3d = false
renderPreStage3d = true
renderReplays3d = true
desktopWindowOffsetX = 12
desktopWindowOffsetY = 8
desktopWindowSize = 75
desktopEye = 1
renderParticles = false
alwaysRenderParticlesInReplay = true
multiViewRendering = true
recenterAtSessionStart = true
recenterAtStageStart = true
3dof = true

[OpenXR]
worldScale = 2500
quadViewRendering = true
peripheralAntiAliasing = 4
motionCompensation = true
predictionDampening = 180
xrApiPathModification = false
xrApiLayerObsmirror = false

[gfx.default]
superSampling = 1.5

[gfx.btb]
superSampling = 2.0
antiAliasing = 4
stages = [1121, 1122, 1065]
foveatedRendering = true
multiViewRendering = false

[experimental]
disableMultiView = true
adjustDisplayTimeMs = -4
"#;
        let mut cfg = OpenRbrVrConfig::parse_toml(src).expect("parse full openRBRVR.toml");
        assert_eq!(cfg.runtime, VrRuntimeKind::OpenXr);
        assert_eq!(cfg.desktop_window_mode, VrDesktopWindowMode::Static);
        assert_eq!(cfg.debug_mode, VrDebugMode::FpsOnly);
        assert_eq!(cfg.desktop_eye, VrDesktopEye::Right);
        // `openRBRVR.dll!0x1007b8ce..0x1007b8e6` & `0x1007b71b..0x1007b733` (`A1-R4-1`):
        // `worldScale` explicitly clamps `[500, 1500]` and `predictionDampening` clamps `[0, 100]`
        // on BOTH upper and lower bounds.
        assert_eq!(cfg.world_scale, 1500, "worldScale upper clamp to 1500");
        assert_eq!(
            cfg.prediction_dampening, 100,
            "predictionDampening upper clamp to 100"
        );
        let low_clamp_cfg = OpenRbrVrConfig::parse_toml(
            "[OpenXR]\nworldScale = 100\npredictionDampening = -20\n",
        )
        .unwrap();
        assert_eq!(low_clamp_cfg.world_scale, 500, "worldScale lower clamp to 500");
        assert_eq!(
            low_clamp_cfg.prediction_dampening, 0,
            "predictionDampening lower clamp to 0"
        );
        // `openRBRVR.dll!0x1007b040..0x1007b04c`, `0x1007b84e..0x1007b8c8`, `0x100907b0..0x10090811`:
        // >32-bit `i64` overflow falls back to default, exact-integer floats parse cleanly while
        // fractional floats are rejected, and integer `superSampling` parses inside `[-2^24, 2^24]`.
        let tomlpp_edge_cfg = OpenRbrVrConfig::parse_toml(
            "[OpenXR]\nworldScale = 4294968000\npredictionDampening = 50.0\n\
             [gfx.default]\nsuperSampling = 2\n\
             [gfx.overflow]\nsuperSampling = 20000000\nstages = [1121, 1122.0, true, 4294968418]\n\
             [gfx.f32overflow]\nsuperSampling = 1e40\n\
             [experimental]\nadjustDisplayTimeMs = 4294967299\n",
        )
        .unwrap();
        assert_eq!(
            tomlpp_edge_cfg.world_scale, 1000,
            ">32-bit i64 worldScale overflow must fall back to default 1000 (not truncate to 704)"
        );
        assert_eq!(
            tomlpp_edge_cfg.prediction_dampening, 50,
            "exact-integer float predictionDampening = 50.0 must parse as 50"
        );
        assert!((tomlpp_edge_cfg.resolve_gfx_for_stage(0).super_sampling - 2.0).abs() < 1e-6);
        assert!(
            (tomlpp_edge_cfg.gfx.get("overflow").unwrap().super_sampling - 1.0).abs() < 1e-6,
            ">2^24 integer superSampling must fall back to default 1.0"
        );
        assert_eq!(
            tomlpp_edge_cfg.gfx.get("overflow").unwrap().stages,
            vec![1121, 1122],
            "openRBRVR!0x10090a0f: stages must accept TOML integers only (low-32 trunc) and skip floats/bools"
        );
        assert!(
            (tomlpp_edge_cfg.gfx.get("f32overflow").unwrap().super_sampling - 1.0).abs() < 1e-6,
            ">f32::MAX finite f64 superSampling must fall back to default 1.0 (not f32::INFINITY)"
        );
        assert_eq!(
            tomlpp_edge_cfg.adjust_display_time_ms, 0,
            ">32-bit i64 adjustDisplayTimeMs overflow must fall back to default 0"
        );
        let float_int_cfg = OpenRbrVrConfig::parse_toml(
            "[OpenXR]\nworldScale = 1200.0\npredictionDampening = 50.5\n",
        )
        .unwrap();
        assert_eq!(float_int_cfg.world_scale, 1200);
        assert_eq!(
            float_int_cfg.prediction_dampening, 0,
            "fractional float 50.5 must be rejected by toml++ value<int>()"
        );
        let bool_int_cfg =
            OpenRbrVrConfig::parse_toml("[OpenXR]\npredictionDampening = true\n").unwrap();
        assert_eq!(
            bool_int_cfg.prediction_dampening, 1,
            "toml++ value<int>() maps Bool true -> 1"
        );
        // `A1-O4-12` / `A1-R4-2`: the 5 genuinely unclamped `openRBRVR.dll` parse fields
        // (`lockToHorizon`, `desktopWindowSize`, `peripheralAntiAliasing`, `[gfx.*].superSampling`,
        // `[gfx.*].antiAliasing`) preserve out-of-range values verbatim.
        let unclamped_cfg = OpenRbrVrConfig::parse_toml(
            "lockToHorizon = 12\ndesktopWindowSize = 200\n\
             [OpenXR]\nperipheralAntiAliasing = 16\n\
             [gfx.default]\nsuperSampling = 5.0\nantiAliasing = 16\n",
        )
        .unwrap();
        assert_eq!(unclamped_cfg.lock_to_horizon, 12);
        assert_eq!(unclamped_cfg.desktop_window_size, 200);
        assert_eq!(unclamped_cfg.peripheral_anti_aliasing, 16);
        assert!((unclamped_cfg.resolve_gfx_for_stage(0).super_sampling - 5.0).abs() < 1e-5);
        assert_eq!(unclamped_cfg.resolve_gfx_for_stage(0).anti_aliasing, 16);
        assert!(cfg.three_dof);
        assert!(cfg.always_render_particles_in_replay);
        assert!(!cfg.xr_api_path_modification);
        assert!(!cfg.xr_api_layer_obsmirror);
        assert!(cfg.disable_multi_view);
        assert_eq!(cfg.adjust_display_time_ms, -4);

        // dxvk.conf unconditionally overrides existing gfx["default"].antiAliasing (`0x1007c22f`).
        cfg.gfx
            .entry("default".to_string())
            .or_default()
            .anti_aliasing = Some(8);
        let dxvk = DxvkConfOverrides::parse(
            "# comment\nd3d9.forceSwapchainMSAA = 2\nd3d9.samplerAnisotropy = 16\n",
        );
        cfg.apply_dxvk_fallbacks(&dxvk);
        assert_eq!(cfg.sampler_anisotropy, Some(16));
        let def_stage = cfg.resolve_gfx_for_stage(41);
        assert_eq!(def_stage.anti_aliasing, 2);
        assert!((def_stage.super_sampling - 1.5).abs() < 1e-5);
        let btb_stage = cfg.resolve_gfx_for_stage(1122);
        assert_eq!(btb_stage.anti_aliasing, 4);
        assert!(btb_stage.quad_view_rendering);
        assert!(!btb_stage.multi_view_rendering);

        // Non-bare `[gfx."my custom.stage"]` profile names quote cleanly and round-trip.
        cfg.gfx.insert(
            "my custom.stage".to_string(),
            VrGfxProfile {
                super_sampling: 1.25,
                anti_aliasing: Some(2),
                stages: vec![99],
                quad_view_rendering: None,
                multi_view_rendering: None,
            },
        );
        // Round-trip serializes `openxr-wmr` as `openxr`, emits `[experimental]` even on defaults,
        // and preserves all fields including quoted `[gfx.*]` section names.
        let serialized = cfg.to_toml();
        assert!(serialized.contains("runtime = 'openxr'"));
        assert!(serialized.contains("[gfx.\"my custom.stage\"]"));
        let mut reparsed = OpenRbrVrConfig::parse_toml(&serialized).expect("reparse");
        reparsed.sampler_anisotropy = cfg.sampler_anisotropy;
        assert_eq!(cfg, reparsed);

        let default_toml = OpenRbrVrConfig::default().to_toml();
        assert!(
            default_toml.contains("[experimental]"),
            "retail Config::to_toml always emits [experimental]"
        );
    }

    #[test]
    fn openrbrvr_parses_shipped_sample_if_present() {
        let sample = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game/Plugins/openRBRVR.toml.sample");
        if !sample.is_file() {
            return;
        }
        let cfg = OpenRbrVrConfig::load_from_path(&sample).expect("parse openRBRVR.toml.sample");
        assert_eq!(cfg.runtime, VrRuntimeKind::SteamVr);
        assert_eq!(cfg.desktop_window_mode, VrDesktopWindowMode::VrEye);
        assert!(cfg.recenter_at_session_start);
        assert!(cfg.render_replays_3d);
        // Absent-in-TOML defaults match binary v2.2.4 (`1.0` lowpass, `true` xrApi*).
        assert!((cfg.lowpass_roll_filter - 1.0).abs() < 1e-6);
        assert!((cfg.lowpass_pitch_filter - 1.0).abs() < 1e-6);
        assert!((cfg.lowpass_yaw_filter - 1.0).abs() < 1e-6);
        assert!(cfg.xr_api_path_modification);
        assert!(cfg.xr_api_layer_obsmirror);
    }

    #[test]
    fn openrbrvr_personal_ini_vr_seat_pos_primary_and_fallback() {
        // Without `[openRBRVR]`, `read_car_vr_seat_pos` falls back to `[Cam_internal] Pos`.
        let ini = "[Cam_internal]\nFOV = 1.2\nPos = -0.3000 0.9000 -0.5000\n";
        let pos = read_car_vr_seat_pos(ini).expect("fallback to Cam_internal Pos");
        assert!((pos[0] + 0.3).abs() < 1e-5);
        assert!((pos[1] - 0.9).abs() < 1e-5);
        assert!((pos[2] + 0.5).abs() < 1e-5);

        // Writing VR seat position writes `[openRBRVR] seatPosition` without clobbering 2D `[Cam_internal] Pos`.
        let updated = write_car_vr_seat_pos(ini, [-0.299, 0.901, -0.502]);
        assert!(updated.contains("[openRBRVR]\nseatPosition = -0.2990 0.9010 -0.5020"));
        assert!(updated.contains("Pos = -0.3000 0.9000 -0.5000"));
        let pos2 = read_car_vr_seat_pos(&updated).expect("read [openRBRVR] seatPosition");
        assert!((pos2[0] + 0.299).abs() < 1e-5);
        assert!((pos2[1] - 0.901).abs() < 1e-5);
        assert!((pos2[2] + 0.502).abs() < 1e-5);
        // 2D `[Cam_internal] Pos` remained intact.
        let pos_2d = read_car_internal_cam_pos(&updated).expect("2D Pos intact");
        assert!((pos_2d[0] + 0.3).abs() < 1e-5);
        // Re-writing updates in place without duplicating `seatPosition`.
        let updated2 = write_car_vr_seat_pos(&updated, [0.1, 0.2, 0.3]);
        assert_eq!(updated2.matches("seatPosition =").count(), 1);
        assert!((read_car_vr_seat_pos(&updated2).unwrap()[0] - 0.1).abs() < 1e-5);
    }
}
