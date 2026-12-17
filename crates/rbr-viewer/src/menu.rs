//! Multi-tab native GPU Launcher, Championship Rally & Service Park, Rally School,
//! Car Setup Garage (`.lsp` + `r_*.lsp`), Controls/FFB Calibration, and Replay/Ghost Browser.
//!
//! Provenance:
//! - Garage setup UI, symmetry & NGP extensions: `rbr_sse_non4gb:0x00547b00` (`CS_SYMMETRY`),
//!   `0x005488e0` (`CGeometryPageFront` sync), `0x0054e650` / `0x0054e830` (geometry readouts),
//!   `0x00550750` (`CDifferentialTorquePage`), `0x00550990` (`CSpringsPage`),
//!   `0x00550fd0` (`CDampersPage`), `0x00551610` (`CDifferentialMapPage`),
//!   `0x00554b30` (`CTyresPage`), `0x00554de0` (`CBrakesPage`), `0x00554f80` / `0x00555750`
//!   (`CGeometryPageFront`/`Rear`), `0x00555b60` (`CRollbarPage`), `0x00556120` (`CGearsPage`),
//!   `0x00556df0` / `0x00556f70` / `0x00558c60` (`CAR_TUNE` submenus), `0x00559190` / `0x0057df40`
//!   (setup slots & delete); `ngp_dll:0x100174f0`, `0x10017740`, `0x100177b0`, `0x100178e0`,
//!   `0x10022eb0`, `0x100d70b0`, `0x100d7e70`, `0x100d96f0`, `0x100daed0`, `0x100daf30`,
//!   `0x100dc120`, `0x100de110`, `0x100de400`.
//! - Controls, input remapping, telemetry & end-race transitions: `rbr_sse_non4gb:0x0057b420`
//!   (`CInputRemapperUI`), `0x00480810` (`EndRace` dispatch), `ngp_dll:0x100e1250` (telemetry UI).

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::fs;
use std::net::IpAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use rbr_audio::AudioMixerGains;
use rbr_formats::catalog::{CatalogCar, CatalogStage, GameCatalog, StageFormatKind};
use rbr_formats::credits::{CreditsDocument, CreditsLineStyle, RETAIL_CREDITS_PAGE_DURATION_S};
use rbr_formats::dls::{DlsFile, DlsStageMarkers};
use rbr_formats::gauger::{GaugerConfig, GaugerPresetEntry, discover_gauger_presets};
use rbr_formats::ini::{
    IniDoc, InputFilterConfig, ParticleQualityPreset, RbrIniSettings, RenderQualityPreset,
    RetailCarInfoSpec, load_ngp_ini_settings, load_rbr_ini_settings, parse_retail_carinfo_ini,
};
use rbr_formats::lbs::{LbsDrivelinePoint, LbsFile};
use rbr_formats::locale::{LocaleCode, LocaleStringTable};
use rbr_formats::lsp::LspDocument;
use rbr_formats::menumap::{
    MENUMAP_MARKER_FINISH, MENUMAP_MARKER_SPLIT, MENUMAP_MARKER_START, MenuMapBank,
};
use rbr_formats::openrbrvr::{
    DxvkConfOverrides, OpenRbrVrConfig, VR_HORIZON_LOCK_PITCH, VR_HORIZON_LOCK_ROLL,
    VR_HORIZON_LOCK_YAW,
};
use rbr_formats::pacenote::{PaceNoteCatalog, VoicePackInfo};
use rbr_formats::profile::{
    BinaryRbrProfile, BindAction, ControlBindings, DriverProfile, RbrCameraSettings,
    RbrGearSettings,
};
use rbr_formats::triples::TriplesConfig;
use rbr_formats::replay::{
    GhoGhostFile, RaceStatEntry, RaceStatHistory, ReplayRecording, RplReplayFile, StageRecord,
    StageRecordBook, peek_replay_stage_hint,
};
use rbr_formats::season::{
    AI_THEME_DIFFICULTY_LEVELS, AiDriverRoster, AiSimConfig, AiThemeCatalog, AiThemePack,
    DEFAULT_AI_THEME_DIFFICULTY, RepairPartTree, SeasonData, StageParTimes,
};
use rbr_formats::setup::{CarSetupDoc, CarSetupRanges, RangeSpec, format_retail_setup_value};
use rbr_formats::sim_rig::{
    ButtonBinding, CombinedHalf, HidAxisId, HidButtonId, HidDeviceKey, JoyAction, JoyToKeyBinding,
    JoyTriggerType, MAX_AXIS_DEADZONE, MIN_AXIS_SPAN, SimRigAxisKind, SimRigConfig,
};
use rbr_formats::splash::track_id_from_stage_spec;
use rbr_formats::trk::TrkFile;
use rbr_formats::vfs::{
    CarPhysicsIdentity, ContentFingerprint, RbrVfs, list_rbz_entries, read_rbz_entry,
};
use rbr_gameplay::{
    BannerKind, HotseatSession, RallyCampaign, RallySchoolCurriculum, RepairNodePhase,
    SchoolCriterionStatus, SchoolMedal, SchoolPassOutcome, SchoolPostRunReport,
    TrophyCabinetState, TrophyTier,
    SchoolTriggerSession, ServiceOvertimeRule, StageBanner, StageResult, StageRetireReason,
    TelemetryConfig, format_stage_time, synthesize_stage_par_time_s,
};
use rbr_physics::{
    CarPhysicsConfig, DrivetrainType, FfbSettings, StageCollision, StageSurface,
    StageSurfaceOutcome, StageWearState, SurfaceDatabase, VehicleDamageState,
    part_severity_bstrings_key, resolve_physics_for_car,
};
use rbr_render::{
    CockpitPartVisibility, CockpitVisibilityOverrides, HUD_SCALE_MAX, HUD_SCALE_MIN,
    HudBannerDisplay, HudBannerKind, HudCustomization, MenuCarItem, MenuDetailLine, MenuFocusPane,
    MenuHit, MenuMap3DPreview, MenuOverlayState, MenuPanelRow, MenuPanelView, MenuStageItem,
    MenuTab, MenuTone,
    PaceNoteEditorLabels, PostStageResultsOverlay, ReplayTheaterLabels, StageMinimapPreview,
    StageWear, UiLocaleLabels, menu_hit_test,
};
use winit::keyboard::KeyCode;

use crate::input::{
    SimRigLiveSnapshot, format_live_axis_bar, is_reserved_rebind_key, key_code_name,
    load_rbr_input_filter_baseline, parse_key_code, short_key_label,
};

/// Default NGP 7.5 `ffbDeadZoneThreshold` (`NGP.dll!0x100646b0`, 8% of max DI torque) enabled
/// whenever the user sets `FFB CENTER DEADZONE > 0%` without an explicit saved threshold.
pub const DEFAULT_FFB_DEADZONE_THRESHOLD: f32 = 0.08;

/// Row index of the interactive 8-language `Strings/bstrings.*` selector inside `[5] CONTROLS`.
pub const CONTROL_ROW_LANGUAGE: usize = 14;
/// Row index of the HUD layout preset cycler inside `[5] CONTROLS`.
pub const CONTROL_ROW_HUD_PRESET: usize = 15;
/// Row index of the HUD uniform scale slider (`75%..135%`) inside `[5] CONTROLS`.
pub const CONTROL_ROW_HUD_SCALE: usize = 16;
/// Per-widget HUD visibility checkbox rows inside `[5] CONTROLS`.
pub const CONTROL_ROW_HUD_TIMER: usize = 17;
pub const CONTROL_ROW_HUD_PACENOTES: usize = 18;
pub const CONTROL_ROW_HUD_DASH: usize = 19;
/// Row index cycling RSF `Plugins/RBRHUD/Overlays/` preset packs (`F4` hotkey) inside `[5] CONTROLS`.
pub const CONTROL_ROW_HUD_RBRHUD: usize = 20;
/// Row index opening the interactive Game-Folder Setup / Asset Validation screen inside `[5] CONTROLS`.
pub const CONTROL_ROW_GAME_ROOT: usize = 21;
/// First keybinding row index inside `[5] CONTROLS` (`BindAction::ALL` follows sequentially).
pub const CONTROL_KEYBIND_ROW_START: usize = 22;
/// Total interactive rows in `[5] CONTROLS` Page 0 (`GeneralAndKeys`).
pub const CONTROLS_ROW_COUNT: usize = CONTROL_KEYBIND_ROW_START + BindAction::ALL.len();

/// All 13 Joy-to-Key wheel/button-box actions exposed on `[5] CONTROLS` Page 1 (`SimRigAndAxes`),
/// matching `RBRControls.dll!0x10150d20` (`A6-O2-4`).
pub const SIMRIG_JOY_ACTIONS: [JoyAction; 13] = [
    JoyAction::ShiftUp,
    JoyAction::ShiftDown,
    JoyAction::Neutral,
    JoyAction::CycleCamera,
    JoyAction::LookBack,
    JoyAction::Wipers,
    JoyAction::Headlights,
    JoyAction::CallForHelp,
    JoyAction::Pause,
    JoyAction::PacenoteEarlier,
    JoyAction::PacenoteLater,
    JoyAction::IgnitionStarter,
    JoyAction::RestartStage,
];

/// Row offsets on `[5] CONTROLS` Page 1 (`SimRigAndAxes`).
pub const SIMRIG_ROW_STEER_CURVE: usize = 20;
pub const SIMRIG_ROW_HSHIFTER_ENABLED: usize = 21;
pub const SIMRIG_ROW_HSHIFTER_MODE: usize = 22;
pub const SIMRIG_ROW_HSHIFTER_AUTO_NEUTRAL: usize = 23;
pub const SIMRIG_ROW_HSHIFTER_DOGLEG: usize = 24;
pub const SIMRIG_ROW_CLUTCH_BITE_MODE: usize = 25;
pub const SIMRIG_ROW_CLUTCH_BITE_THRESHOLD: usize = 26;
pub const SIMRIG_ROW_GRIND_VOLUME: usize = 27;
pub const SIMRIG_ROW_SEQ_DEBOUNCE: usize = 28;
pub const SIMRIG_ROW_GATE_START: usize = 29;
pub const SIMRIG_ROW_JOY_START: usize = SIMRIG_ROW_GATE_START + 7; // 36
pub const SIMRIG_ROW_COUNT: usize = SIMRIG_ROW_JOY_START + SIMRIG_JOY_ACTIONS.len(); // 49

/// Row offsets on `[5] CONTROLS` Page 2 (`Telemetry` + `NGPCarMenu` Global Cockpit/QoL).
pub const TELEM_ROW_UDP_ENABLED: usize = 0;
pub const TELEM_ROW_UDP_HOST: usize = 1;
pub const TELEM_ROW_UDP_PORT: usize = 2;
pub const TELEM_ROW_UDP_RATE: usize = 3;
pub const TELEM_ROW_RECORD_TSV: usize = 4;
pub const TELEM_ROW_RECORD_MOTEC: usize = 5;
pub const TELEM_ROW_RECORD_RATE: usize = 6;
pub const TELEM_ROW_OUTPUT_DIR: usize = 7;
pub const TELEM_ROW_COCKPIT_FOV_OVERRIDE: usize = 8;
pub const TELEM_ROW_COCKPIT_FOV_DEG: usize = 9;
pub const TELEM_ROW_COCKPIT_WHEEL: usize = 10;
pub const TELEM_ROW_COCKPIT_WIPERS: usize = 11;
pub const TELEM_ROW_COCKPIT_WINDSCREEN: usize = 12;
pub const TELEM_ROW_PAUSE_FREEZE_CLEAN: usize = 13;
pub const TELEMETRY_ROW_COUNT: usize = 14;

/// Row offsets on `[5] CONTROLS` Page 3 (`AudioAndHud` — retail Audio 6-ch mixer, Pacenotes,
/// Screen/HUD, and Video Quality options; `RBR!0x00595690`, `0x0056ce30`, `0x005961f0`, `0x00594820`).
pub const AUDIO_HUD_ROW_ENG_VOL: usize = 0;
pub const AUDIO_HUD_ROW_CODRV_VOL: usize = 1;
pub const AUDIO_HUD_ROW_EFF_VOL: usize = 2;
pub const AUDIO_HUD_ROW_MUS_VOL: usize = 3;
pub const AUDIO_HUD_ROW_TIRE_VOL: usize = 4;
pub const AUDIO_HUD_ROW_RPLMUS_VOL: usize = 5;
pub const AUDIO_HUD_ROW_OSND_INCAR: usize = 6;
pub const AUDIO_HUD_ROW_PACENOTES: usize = 7;
pub const AUDIO_HUD_ROW_DISTANCE: usize = 8;
pub const AUDIO_HUD_ROW_DIST_CNTDWN: usize = 9;
pub const AUDIO_HUD_ROW_AID_MARKER: usize = 10;
pub const AUDIO_HUD_ROW_PN_STACK: usize = 11;
pub const AUDIO_HUD_ROW_CALLOUTD: usize = 12;
pub const AUDIO_HUD_ROW_IG_CLOCK: usize = 13;
pub const AUDIO_HUD_ROW_CHKP_TIMES: usize = 14;
pub const AUDIO_HUD_ROW_DIGIDASH_SZ: usize = 15;
pub const AUDIO_HUD_ROW_SPEED_UNITS: usize = 16;
pub const AUDIO_HUD_ROW_SHOW_FPS: usize = 17;
pub const AUDIO_HUD_ROW_RENDER_QUALITY: usize = 18;
pub const AUDIO_HUD_ROW_PARTICLE_QUALITY: usize = 19;
pub const AUDIO_HUD_ROW_CAR_SHADOW: usize = 20;
pub const AUDIO_HUD_ROW_CUBIC_ENV_MAPS: usize = 21;
pub const AUDIO_HUD_ROW_COUNT: usize = 22;

/// Row offsets on `[5] CONTROLS` Page 4 (`CameraFfbFilters` — retail Chase Camera `CAME`,
/// Force Feedback + 3-stage test, Input Filter curve sliders, Gears & Post-Process Filters;
/// `RBR!0x0056da50`, `0x00595c60`, `0x0055f140`, `0x00595220`).
pub const CAM_FFB_ROW_CAM_RADIUS: usize = 0;
pub const CAM_FFB_ROW_CAM_ANGLE: usize = 1;
pub const CAM_FFB_ROW_VW_ANGLE: usize = 2;
pub const CAM_FFB_ROW_CHASE_FOV: usize = 3;
pub const CAM_FFB_ROW_RIGID_FOLLOW: usize = 4;
pub const CAM_FFB_ROW_FRCFEEDBK: usize = 5;
pub const CAM_FFB_ROW_STRENGTH: usize = 6;
pub const CAM_FFB_ROW_DIRECTION: usize = 7;
pub const CAM_FFB_ROW_AUTOCENTER: usize = 8;
pub const CAM_FFB_ROW_FF_TEST: usize = 9;
pub const CAM_FFB_ROW_CURVE1: usize = 10;
pub const CAM_FFB_ROW_CURVE2: usize = 11;
pub const CAM_FFB_ROW_SPDFADE: usize = 12;
pub const CAM_FFB_ROW_FADESPD: usize = 13;
pub const CAM_FFB_ROW_RISERATE: usize = 14;
pub const CAM_FFB_ROW_FALLRATE: usize = 15;
pub const CAM_FFB_ROW_RESET_FILTERS: usize = 16;
pub const CAM_FFB_ROW_DEF_GEARS: usize = 17;
pub const CAM_FFB_ROW_NEUTRAL_LOCK: usize = 18;
pub const CAM_FFB_ROW_CLUTCH_HELP: usize = 19;
pub const CAM_FFB_ROW_GEAR_PROT: usize = 20;
pub const CAM_FFB_ROW_ENABLE_FILTERS: usize = 21;
pub const CAMERA_FFB_ROW_COUNT: usize = 22;

/// Snapshot of actual driven stage conditions passed from `DrivingRig` into `race_history.tsv`
/// recording so history entries reflect the completed run rather than mutable menu cursors (`D1-13`).
#[derive(Debug, Clone, Default)]
pub struct DrivenRunMetadata {
    pub auto_shift: Option<bool>,
    pub tyre_compound: Option<String>,
    pub damage_level: Option<String>,
    pub weather: Option<String>,
    pub time_of_day: Option<String>,
    pub setup_name: Option<String>,
}

/// Global `NGPCarMenu`-compatible cockpit FOV, visibility, and offline QoL settings persisted
/// under `[COCKPIT]` in `<saves_dir>/controls.ini`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CockpitConfig {
    /// When `true`, overrides `[Cam_internal] FOV` globally (`NGPCarMenu` `CockpitOverrideFOV`).
    pub override_fov: bool,
    /// Global cockpit 4:3 FOV in radians (`NGPCarMenu` default `1.3050` ≈ `74.8°`).
    pub override_fov_rad: f32,
    /// Per-part visibility overrides (`CockpitSteeringWheel`, `CockpitWipers`, `CockpitWindscreen`).
    pub visibility: CockpitVisibilityOverrides,
    /// When `true`, pausing hides the Pause Menu overlay (`NGPCarMenu` `PauseKeyFreezeFrame` clean freeze).
    pub pause_freeze_clean: bool,
    /// When `true`, writes a `<replay>.ini` metadata sidecar alongside saved `.rbrrpl` files.
    pub generate_replay_metadata: bool,
}

impl Default for CockpitConfig {
    fn default() -> Self {
        Self {
            override_fov: false,
            override_fov_rad: 1.3050,
            visibility: CockpitVisibilityOverrides::default(),
            pause_freeze_clean: false,
            generate_replay_metadata: true,
        }
    }
}

impl CockpitConfig {
    #[must_use]
    pub const fn global_cockpit_fov_override(&self) -> Option<f32> {
        if self.override_fov {
            Some(self.override_fov_rad)
        } else {
            None
        }
    }

    #[must_use]
    pub fn from_ini_section(sec: &rbr_formats::ini::IniSection) -> Self {
        let mut cfg = Self::default();
        if let Some(v) = sec.get_bool("override_fov") {
            cfg.override_fov = v;
        }
        if let Some(v) = sec.get_f32("override_fov_rad")
            && v.is_finite()
        {
            cfg.override_fov_rad = v.clamp(0.436, 1.92);
        }
        if let Some(v) = sec.get_u32("steering_wheel") {
            cfg.visibility.steering_wheel = CockpitPartVisibility::from_ini_u8(v as u8);
        }
        if let Some(v) = sec.get_u32("wipers") {
            cfg.visibility.wipers = CockpitPartVisibility::from_ini_u8(v as u8);
        }
        if let Some(v) = sec.get_u32("windscreen") {
            cfg.visibility.windscreen = CockpitPartVisibility::from_ini_u8(v as u8);
        }
        if let Some(v) = sec.get_bool("pause_freeze_clean") {
            cfg.pause_freeze_clean = v;
        }
        if let Some(v) = sec.get_bool("generate_replay_metadata") {
            cfg.generate_replay_metadata = v;
        }
        cfg
    }

    #[must_use]
    pub fn format_ini_section(&self) -> String {
        format!(
            "[COCKPIT]\noverride_fov = {}\noverride_fov_rad = {:.4}\nsteering_wheel = {}\nwipers = {}\nwindscreen = {}\npause_freeze_clean = {}\ngenerate_replay_metadata = {}\n",
            u8::from(self.override_fov),
            self.override_fov_rad.clamp(0.436, 1.92),
            self.visibility.steering_wheel.to_ini_u8(),
            self.visibility.wipers.to_ini_u8(),
            self.visibility.windscreen.to_ini_u8(),
            u8::from(self.pause_freeze_clean),
            u8::from(self.generate_replay_metadata),
        )
    }
}

/// Persisted settings for companion RSF display plugins (`openRBRTriples`, `GaugerPlugin`,
/// `openRBRVR`), stored under `[TRIPLES]`, `[GAUGER]`, and `[VR]` in `<saves_dir>/controls.ini`.
/// All three default to `Off` to preserve 100% Stage A zero-delta parity.
#[derive(Debug, Clone)]
pub struct DisplayPluginsConfig {
    pub triples_enabled: bool,
    pub triples_config: TriplesConfig,
    pub triples_horizon_adj: f32,

    pub gauger_enabled: bool,
    pub gauger_test_mode: bool,
    pub gauger_preset_name: String,
    pub gauger_config: GaugerConfig,

    pub vr_output_mode: rbr_render::VrOutputMode,
    pub vr_ipd_mm: f32,
    pub vr_fov_deg: f32,
    pub vr_config: OpenRbrVrConfig,
}

impl Default for DisplayPluginsConfig {
    fn default() -> Self {
        Self {
            triples_enabled: false,
            triples_config: TriplesConfig::default(),
            triples_horizon_adj: 0.0,
            gauger_enabled: false,
            gauger_test_mode: false,
            gauger_preset_name: "Default".to_string(),
            gauger_config: GaugerConfig::default(),
            vr_output_mode: rbr_render::VrOutputMode::Off,
            vr_ipd_mm: rbr_render::DEFAULT_VR_IPD_M * 1000.0,
            vr_fov_deg: rbr_render::DEFAULT_VR_FOV_DEG,
            vr_config: OpenRbrVrConfig::default(),
        }
    }
}

impl DisplayPluginsConfig {
    /// Seeds defaults from shipped `Plugins/openRBRTriples.toml`, `Plugins/GaugerPlugin.cfg`,
    /// `Plugins/openRBRVR.toml` (+ `dxvk.conf`) when present on disk, while keeping enabled toggles
    /// off until opted in via `controls.ini`, CLI, hotkey, or UI.
    #[must_use]
    pub fn seed_from_game_root(game_root: &Path) -> Self {
        let mut cfg = Self::default();
        let triples_path = game_root.join("Plugins").join("openRBRTriples.toml");
        if triples_path.is_file()
            && let Ok(parsed) = TriplesConfig::load_from_path(&triples_path)
        {
            cfg.triples_config = parsed;
        }
        let gauger_path = game_root.join("Plugins").join("GaugerPlugin.cfg");
        if gauger_path.is_file()
            && let Ok(parsed) = GaugerConfig::load_from_path(&gauger_path)
        {
            cfg.gauger_config = parsed;
            cfg.gauger_preset_name = "Plugins/GaugerPlugin.cfg".to_string();
        }
        let vr_path = game_root.join("Plugins").join("openRBRVR.toml");
        if vr_path.is_file()
            && let Ok(parsed) = OpenRbrVrConfig::load_from_path(&vr_path)
        {
            cfg.vr_config = parsed;
        }
        let dxvk_path = game_root.join("dxvk.conf");
        if let Ok(text) = fs::read_to_string(&dxvk_path) {
            cfg.vr_config.apply_dxvk_fallbacks(&DxvkConfOverrides::parse(&text));
        }
        cfg
    }

    /// Overlays user-saved `<saves_dir>/openRBRTriples.toml` and `<saves_dir>/openRBRVR.toml`
    /// written by `F8` Save or `[5] CONTROLS -> 6: DISPLAY` (`VR-M7`, `TG-M2`).
    pub fn apply_saved_tomls(&mut self, saves_dir: &Path) {
        let triples_path = saves_dir.join("openRBRTriples.toml");
        if triples_path.is_file()
            && let Ok(parsed) = TriplesConfig::load_from_path(&triples_path)
        {
            self.triples_config = parsed;
        }
        let vr_path = saves_dir.join("openRBRVR.toml");
        if vr_path.is_file()
            && let Ok(parsed) = OpenRbrVrConfig::load_from_path(&vr_path)
        {
            self.vr_config = parsed;
        }
    }

    pub fn apply_from_ini(&mut self, ini: &IniDoc) {
        if let Some(sec) = ini.section("TRIPLES") {
            if let Some(v) = sec.get_bool("enabled") {
                self.triples_enabled = v;
            }
            if let Some(v) = sec.get_bool("anti_alias_center_screen_only") {
                self.triples_config.anti_alias_center_screen_only = v;
            }
            if let Some(v) = sec.get_bool("side_monitors_half_hz") {
                self.triples_config.side_monitors_half_hz = v;
            }
            if let Some(v) = sec.get_bool("side_monitors_half_hz_btb_only") {
                self.triples_config.side_monitors_half_hz_btb_only = v;
            }
            if let Some(v) = sec.get_f32("left_angle")
                && v.is_finite()
                && let Some(l) = self.triples_config.left.as_mut()
            {
                l.angle = f64::from(v.clamp(-45.0, 45.0));
            }
            if let Some(v) = sec.get_f32("right_angle")
                && v.is_finite()
                && let Some(r) = self.triples_config.right.as_mut()
            {
                r.angle = f64::from(v.clamp(-45.0, 45.0));
            }
            if let Some(v) = sec.get_f32("left_fov")
                && v.is_finite()
                && let Some(l) = self.triples_config.left.as_mut()
            {
                l.fov = f64::from(v.clamp(-0.5, 0.5));
            }
            if let Some(v) = sec.get_f32("right_fov")
                && v.is_finite()
                && let Some(r) = self.triples_config.right.as_mut()
            {
                r.fov = f64::from(v.clamp(-0.5, 0.5));
            }
            if let Some(v) = sec.get_f32("horizon_adj")
                && v.is_finite()
            {
                self.triples_horizon_adj = v.clamp(-0.5, 0.5);
            }
        }
        if let Some(sec) = ini.section("GAUGER") {
            if let Some(v) = sec.get_bool("enabled") {
                self.gauger_enabled = v;
            }
            if let Some(v) = sec.get_bool("test_mode") {
                self.gauger_test_mode = v;
            }
            if let Some(name) = sec.get("preset")
                && !name.trim().is_empty()
            {
                self.gauger_preset_name = name.trim().to_string();
            }
            if let Some(v) = sec.get_bool("visible_in_races") {
                self.gauger_config.visible_in_races = v;
            }
            if let Some(v) = sec.get_bool("visible_in_replays") {
                self.gauger_config.visible_in_replays = v;
            }
            if let Some(v) = sec.get_bool("use_mph") {
                self.gauger_config.use_mile_per_hour = v;
            }
            if let Some(v) = sec.get_f32("scale")
                && v.is_finite()
            {
                self.gauger_config.gauger_scale = v.clamp(0.1, 4.0);
            }
        }
        if let Some(sec) = ini.section("VR") {
            if let Some(m) = sec.get("mode")
                && let Some(parsed) = rbr_render::VrOutputMode::from_cli_str(m.trim())
            {
                self.vr_output_mode = parsed;
            }
            if let Some(v) = sec.get_f32("ipd_mm")
                && v.is_finite()
            {
                self.vr_ipd_mm = v.clamp(0.0, 120.0);
            }
            if let Some(v) = sec.get_f32("fov_deg")
                && v.is_finite()
            {
                self.vr_fov_deg = v.clamp(45.0, 140.0);
            }
            if let Some(v) = sec.get("world_scale").and_then(|s| s.trim().parse::<i32>().ok()) {
                self.vr_config.world_scale = v.clamp(500, 1500);
            }
            if let Some(v) = sec.get("lock_to_horizon").and_then(|s| s.trim().parse::<i32>().ok()) {
                self.vr_config.lock_to_horizon = v.clamp(0, 7) as u8;
            }
            if let Some(v) = sec.get_bool("three_dof") {
                self.vr_config.three_dof = v;
            }
            if let Some(v) = sec.get_bool("render_particles") {
                self.vr_config.render_particles = v;
            }
            if let Some(v) = sec
                .get("desktop_window_size")
                .and_then(|s| s.trim().parse::<i32>().ok())
            {
                self.vr_config.desktop_window_size = v.clamp(10, 100);
            }
            if let Some(v) = sec.get_bool("debug") {
                self.vr_config.debug = v;
            }
        }
        // Enforce Triples <-> VR mutual exclusion even on hand-edited `controls.ini` (`VR-M8`).
        if self.vr_output_mode.is_active() {
            self.triples_enabled = false;
        }
    }

    #[must_use]
    pub fn format_ini_sections(&self) -> String {
        let la = self.triples_config.left.map_or(0.0, |l| l.angle);
        let ra = self.triples_config.right.map_or(0.0, |r| r.angle);
        let lf = self.triples_config.left.map_or(0.0, |l| l.fov);
        let rf = self.triples_config.right.map_or(0.0, |r| r.fov);
        let vr_mode = match self.vr_output_mode {
            rbr_render::VrOutputMode::Off => "off",
            rbr_render::VrOutputMode::SideBySide => "sbs",
            rbr_render::VrOutputMode::LeftEyeMirror => "left",
            rbr_render::VrOutputMode::RightEyeMirror => "right",
            rbr_render::VrOutputMode::BonnetMirror => "bonnet",
        };
        format!(
            "[TRIPLES]\nenabled = {}\nanti_alias_center_screen_only = {}\nside_monitors_half_hz = {}\nside_monitors_half_hz_btb_only = {}\nleft_angle = {:.2}\nright_angle = {:.2}\nleft_fov = {:.3}\nright_fov = {:.3}\nhorizon_adj = {:.4}\n\n[GAUGER]\nenabled = {}\ntest_mode = {}\npreset = {}\nvisible_in_races = {}\nvisible_in_replays = {}\nuse_mph = {}\nscale = {:.3}\n\n[VR]\nmode = {}\nipd_mm = {:.1}\nfov_deg = {:.1}\nworld_scale = {}\nlock_to_horizon = {}\nthree_dof = {}\nrender_particles = {}\ndesktop_window_size = {}\ndebug = {}\n",
            u8::from(self.triples_enabled),
            u8::from(self.triples_config.anti_alias_center_screen_only),
            u8::from(self.triples_config.side_monitors_half_hz),
            u8::from(self.triples_config.side_monitors_half_hz_btb_only),
            la,
            ra,
            lf,
            rf,
            self.triples_horizon_adj,
            u8::from(self.gauger_enabled),
            u8::from(self.gauger_test_mode),
            self.gauger_preset_name,
            u8::from(self.gauger_config.visible_in_races),
            u8::from(self.gauger_config.visible_in_replays),
            u8::from(self.gauger_config.use_mile_per_hour),
            self.gauger_config.gauger_scale,
            vr_mode,
            self.vr_ipd_mm,
            self.vr_fov_deg,
            self.vr_config.world_scale,
            self.vr_config.lock_to_horizon,
            u8::from(self.vr_config.three_dof),
            u8::from(self.vr_config.render_particles),
            self.vr_config.desktop_window_size,
            u8::from(self.vr_config.debug),
        )
    }
}

/// Sub-pages inside `[5] CONTROLS`, switched via `[Q]`/`[E]` or clicking header pills.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ControlsSubPage {
    /// Classic Filter, FFB, Co-Driver, HUD, Game Folder & 14 Keyboard Bindings (40 rows).
    #[default]
    GeneralAndKeys,
    /// Multi-USB Analog Axes, Live Calibration Bars, RBRControls H-Shifter & Joy-to-Key.
    SimRigAndAxes,
    /// Live NGP 7.5 UDP Telemetry & Offline TSV / MoTeC i2 Pro `.ld`/`.ldx` Export.
    Telemetry,
    /// Retail 6-Channel Audio Mixer (`OSND_INCAR`), Pacenotes/HUD & Video Quality Presets.
    AudioAndHud,
    /// Retail Chase Camera (`CAME`), Force Feedback (+ 3-Stage Test), Filter Curves & Gears.
    CameraFfbFilters,
    /// Companion RSF Display Plugins (`openRBRTriples`, `GaugerPlugin`, `openRBRVR`).
    DisplayPlugins,
    /// Retail `CCreditsDaemon` (`Misc/credz_E.txt`, `rbr_sse_non4gb:0x0055a8a0..0x0055ac00`).
    Credits,
}

impl ControlsSubPage {
    pub const ALL: [Self; 7] = [
        Self::GeneralAndKeys,
        Self::SimRigAndAxes,
        Self::Telemetry,
        Self::AudioAndHud,
        Self::CameraFfbFilters,
        Self::DisplayPlugins,
        Self::Credits,
    ];

    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::GeneralAndKeys => 0,
            Self::SimRigAndAxes => 1,
            Self::Telemetry => 2,
            Self::AudioAndHud => 3,
            Self::CameraFfbFilters => 4,
            Self::DisplayPlugins => 5,
            Self::Credits => 6,
        }
    }

    #[must_use]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            1 => Self::SimRigAndAxes,
            2 => Self::Telemetry,
            3 => Self::AudioAndHud,
            4 => Self::CameraFfbFilters,
            5 => Self::DisplayPlugins,
            6 => Self::Credits,
            _ => Self::GeneralAndKeys,
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        Self::from_index((self.index() + 1) % Self::ALL.len())
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        Self::from_index((self.index() + Self::ALL.len() - 1) % Self::ALL.len())
    }
}

/// Sub-pages inside `[2] RALLY`, switched via `[Q]`/`[E]` or clicking header pills while
/// strictly preserving `MenuTab::ALL.len() == 6` and `CONTROLS_ROW_COUNT == 40`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RallySubPage {
    #[default]
    CampaignAndHotseat,
    TrophyRoom,
}

impl RallySubPage {
    pub const LABELS: [&'static str; 2] = ["RALLY / SEASON", "TROPHY ROOM"];

    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::CampaignAndHotseat => 0,
            Self::TrophyRoom => 1,
        }
    }

    #[must_use]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            1 => Self::TrophyRoom,
            _ => Self::CampaignAndHotseat,
        }
    }

    #[must_use]
    pub const fn toggle(self) -> Self {
        match self {
            Self::CampaignAndHotseat => Self::TrophyRoom,
            Self::TrophyRoom => Self::CampaignAndHotseat,
        }
    }
}

/// Sub-pages inside `[4] GARAGE`, covering all 10 retail RBR + NGP 7.5 Car Setup pages,
/// switched via `[Q]`/`[E]` or clicking header pills.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GarageSubPage {
    /// `CSpringsPage` + Anti-Roll Bars + Steering Lock + Symmetry + Front BumpStop (Row 13).
    #[default]
    Springs,
    /// `CDampersPage` + NGP `DampersEnhanced` (4-way) + `BumpStopSettings` + `ProgressiveBumpStops`.
    Dampers,
    /// `CGeometryPageFront` + `CGeometryPageRear` + live `solve_static_geometry()` readouts.
    Geometry,
    /// `CDifferentialPage` (Max Torques, Handbrake Release, L.Foot Thresh, NGP Handbrake Pct).
    DiffTorque,
    /// `CDifferentialMapPage` (4 modes × 4 columns × 11 knots with NGP `0x10044e60` & monotonic speed).
    DiffMaps,
    /// `CBrakesPage` + independent 4-corner `CTyresPage` + `CGearsPage` + `CCarSetupSlots` (`001..127`).
    BrakesTyresGears,
}

impl GarageSubPage {
    pub const ALL: [Self; 6] = [
        Self::Springs,
        Self::Dampers,
        Self::Geometry,
        Self::DiffTorque,
        Self::DiffMaps,
        Self::BrakesTyresGears,
    ];

    pub const LABELS: [&'static str; 6] = [
        "SPRINGS",
        "DAMPERS",
        "GEOMETRY",
        "DIFF TORQ",
        "DIFF MAPS",
        "BRK/TYR/GR",
    ];

    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::Springs => 0,
            Self::Dampers => 1,
            Self::Geometry => 2,
            Self::DiffTorque => 3,
            Self::DiffMaps => 4,
            Self::BrakesTyresGears => 5,
        }
    }

    #[must_use]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            1 => Self::Dampers,
            2 => Self::Geometry,
            3 => Self::DiffTorque,
            4 => Self::DiffMaps,
            5 => Self::BrakesTyresGears,
            _ => Self::Springs,
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        Self::from_index((self.index() + 1) % Self::ALL.len())
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        Self::from_index((self.index() + Self::ALL.len() - 1) % Self::ALL.len())
    }

    #[must_use]
    pub const fn row_count(self) -> usize {
        match self {
            Self::Springs => 14,
            Self::Dampers => 21,
            Self::Geometry => 9,
            Self::DiffTorque => 6,
            Self::DiffMaps => 13,
            Self::BrakesTyresGears => 8,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GarageNudgeOutcome {
    Unchanged,
    UiOnly,
    PhysicsChanged,
}

/// Target binding currently awaiting live USB HID movement or rising-edge button press.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HidCaptureTarget {
    Axis(SimRigAxisKind),
    /// `0` = Reverse, `1..=6` = Gears 1..6.
    HShifterGate(usize),
    JoyToKey(JoyAction),
}

impl HidCaptureTarget {
    #[must_use]
    pub fn display_label(self) -> String {
        match self {
            Self::Axis(k) => format!("{} AXIS", k.label()),
            Self::HShifterGate(0) => "H-SHIFTER GATE R".to_string(),
            Self::HShifterGate(g) => format!("H-SHIFTER GATE {g}"),
            Self::JoyToKey(a) => a.label().to_string(),
        }
    }
}

/// Anti-false-trigger HID capture state machine: snapshots resting baselines across all connected
/// USB devices, records lazy-first-sample axes as baselines without triggering, requires
/// `|current - baseline| > 0.35` for axes, and strict rising-edge transitions for buttons.
#[derive(Debug, Clone)]
pub struct HidCaptureSession {
    pub target: HidCaptureTarget,
    pub armed_frames: u8,
    pub axis_baselines: HashMap<(HidDeviceKey, HidAxisId), f32>,
    pub button_baselines: HashSet<(HidDeviceKey, HidButtonId)>,
}

impl HidCaptureSession {
    /// Minimum normalized movement delta from resting baseline required to commit an axis capture.
    pub const AXIS_DELTA_THRESHOLD: f32 = 0.35;

    #[must_use]
    pub fn new(target: HidCaptureTarget) -> Self {
        Self {
            target,
            armed_frames: 0,
            axis_baselines: HashMap::new(),
            button_baselines: HashSet::new(),
        }
    }
}

/// Editable text field on `[5] CONTROLS` Page 2 (`Telemetry`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryTextField {
    UdpHost,
    UdpPort,
}

/// Inline keyboard text-edit buffer for UDP target host or port.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TelemetryTextEdit {
    pub field: TelemetryTextField,
    pub buffer: String,
}

/// Live UDP & disk telemetry status snapshot mirrored from `ViewerApp` into Page 2 right pane.
#[derive(Debug, Clone, Default)]
pub struct TelemetryRuntimeStatus {
    pub udp_active: bool,
    pub udp_target_label: String,
    pub udp_rate_hz: u16,
    pub udp_packets_sent: u64,
    pub udp_last_error: Option<String>,
    pub recorder_armed: bool,
    pub recorder_samples: usize,
    pub recorder_cap_reached: bool,
    pub last_exported_files: Vec<String>,
}

/// Distinguishes a Garage setup override (bound to an exact 4-file [`CarPhysicsIdentity`] and
/// [`StageSurface`]) from an authored mode setup (e.g. Rally School `Physics/school/*.lsp`).
#[derive(Debug, Clone)]
pub enum LaunchSetupOverride {
    Garage {
        identity: Box<CarPhysicsIdentity>,
        surface: StageSurface,
        setup: Box<CarSetupDoc>,
    },
    Authored(Box<CarSetupDoc>),
}

/// Result of handling a keypress inside the native multi-tab UI.
#[derive(Debug, Clone)]
pub enum MenuCommand {
    None,
    CloseResume,
    LaunchDrive {
        stage_spec: String,
        car_sgc: String,
        condition: String,
        wet_water_override: Option<bool>,
        countdown: bool,
        ghost_replay: Option<PathBuf>,
        ghost_recording: Option<Box<ReplayRecording>>,
        setup_override: Option<LaunchSetupOverride>,
        initial_damage: Option<Box<VehicleDamageState>>,
        initial_wear: Option<StageWearState>,
    },
    LaunchReplay {
        replay_path: PathBuf,
    },
    LaunchReplayRecording {
        recording: Box<ReplayRecording>,
        label: String,
    },
    LaunchRplReplay {
        rpl: Box<RplReplayFile>,
        label: String,
        as_ghost: bool,
    },
    ApplyLiveSetup {
        setup: Box<CarSetupDoc>,
    },
    ApplyLiveControls {
        filter: InputFilterConfig,
        ffb: FfbSettings,
        bindings: Box<ControlBindings>,
        voice_pack: String,
        pacenote_style: String,
        pacenote_lead_s: f32,
        hud_config: HudCustomization,
        sim_rig: Box<SimRigConfig>,
        telemetry: TelemetryConfig,
    },
    OpenGameFolderSetup,
    PickTelemetryOutputDir,
    Quit,
}

const CONDITIONS: [&str; 3] = ["dry", "damp", "wet"];

/// Source backing one browsable entry in the `[6] REPLAYS` tab.
#[derive(Debug, Clone)]
pub enum ReplayBrowserSource {
    File(PathBuf),
    RbzGhost { rbz_path: PathBuf, entry: String },
    RbzRpl { rbz_path: PathBuf, entry: String },
}

/// One browsable replay or ghost entry (`.rbrrpl`, `.gho`, `.rpl`).
#[derive(Debug, Clone)]
pub struct ReplayBrowserItem {
    pub title: String,
    pub format_badge: String,
    pub subtitle: String,
    pub stage_id: Option<u32>,
    pub stage_spec: Option<String>,
    pub duration_hint: String,
    pub source: ReplayBrowserSource,
}

/// Active mode context when driving a stage (tracks whether finishes feed Rally, School, or Hotseat!).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ActiveRunMode {
    SingleStage,
    RallyCampaign,
    RallySchool { lesson_idx: usize },
    Hotseat,
    /// Standalone retail Richard Burns Challenge (`FE[13..17]`, `RBR!0x00567640` mode `7`, `Misc/rbctimes.ini`).
    RichardBurnsChallenge { stage_id: u32 },
}

/// Outcome recorded for the most recent Rally School attempt so `PostStageResultsOverlay` displays
/// the current attempt's failure/medal rather than a stale historical medal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SchoolAttemptOutcome {
    Failed(String),
    Medal(SchoolMedal),
}

/// Stateful 6-tab native launcher, campaign, school, garage, controls & replay controller.
pub struct LauncherMenu {
    pub open: bool,
    pub active_tab: MenuTab,
    pub game_root: PathBuf,
    pub catalog: GameCatalog,
    pub records: StageRecordBook,
    pub race_history: RaceStatHistory,
    pub cockpit_config: CockpitConfig,
    pub saves_dir: PathBuf,
    pub selected_stage: usize,
    pub selected_car: usize,
    pub focus: MenuFocusPane,
    pub condition_idx: usize,
    /// Selected retail `FE[10]` Quick Rally weather bucket (`W_NICE`/`W_RANDOM`/`W_BAD`, `RBR!0x004aab40`,
    /// `A6-O7-9`, `R1-A6-4`), cleared outside Quick Rally `FE[10]..FE[12]`.
    pub quick_rally_weather_choice: Option<rbr_gameplay::QuickWeatherSelection>,
    /// Selected retail `FE[57]` Hotseat weather bucket (`W_NICE`/`W_RANDOM`/`W_BAD`,
    /// `RBR!0x00562957..0x00562a50`, `R1-A6-4`), independent of Quick Rally.
    pub hotseat_weather_choice: rbr_gameplay::QuickWeatherSelection,
    /// Active retail stage surface wear selector (`RR2-5`: 0=New, 1=Normal, 2=Worn).
    pub wear_idx: usize,
    pub countdown_enabled: bool,
    pub ghost_enabled: bool,
    /// Explicitly chosen pacecar from `FE[126]` (`RBR!0x0056fed0 -> 0x0057fa70`, `A6-O7-10`).
    pub selected_pacecar: Option<(ReplayBrowserSource, String)>,
    /// Stage spec bound to `selected_pacecar` (`R1-A6-3` stage-match invariant).
    selected_pacecar_stage_spec: Option<String>,
    pub status_message: Option<String>,
    pub hovered_tab: Option<MenuTab>,
    pub hovered_row: Option<(MenuFocusPane, usize)>,

    // Shipped Pillar #4 datasets
    pub locale_code: LocaleCode,
    /// Co-driver speech locale (`[0x01660e30]`, `RBR!0x005968a0`, `A6-O7-8`), independent of UI `bstrings` `locale_code`.
    pub speech_locale_code: LocaleCode,
    pub locale: Option<LocaleStringTable>,
    pub season: SeasonData,
    /// Stock `Misc/times.ini` fallback table (kept separate so theme switches recompute `par_times` cleanly).
    pub times_ini_fallback: StageParTimes,
    pub par_times: StageParTimes,
    pub rbc_times: StageParTimes,
    pub ai_roster: AiDriverRoster,
    pub ai_config: AiSimConfig,
    /// Discovered Stock + shipped/custom RSF AI Theme Packs (`Misc/ai/themes/*_{ai,aidrv,aitimes}.tsv`).
    pub ai_theme_catalog: AiThemeCatalog,
    pub selected_ai_theme_idx: usize,
    pub ai_difficulty_level: u8,

    // [2] Rally & Championship + Service Park + Hotseat/RBC + Trophy Room
    pub rally_sub_page: RallySubPage,
    pub trophy_cabinet: TrophyCabinetState,
    pub stock_car_specs: Vec<RetailCarInfoSpec>,
    /// Per-player persistent drive camera modes (`RBR!0x00566340`/`0x005663e0`: `{1=Chase, 3=Bumper,
    /// 4=Bonnet, 5=Cockpit}`, default `4 = Bonnet`).
    pub player_preferred_cameras: [u8; 4],
    pub selected_rally_idx: usize,
    pub season_tier: u8,
    pub active_campaign: Option<RallyCampaign>,
    pub active_hotseat: Option<HotseatSession>,
    /// Interactive Hotseat 2–4 player setup draft (`RBR!0x0058e4d0/570/670/eed0`).
    pub hotseat_draft: rbr_gameplay::HotseatSetupDraft,
    pub selected_service_item: usize,

    // [3] Rally School
    pub school: RallySchoolCurriculum,
    pub selected_lesson: usize,
    /// Active multi-page `CRSLessonInstructionUI` briefing page (`0..briefing_pages.len()`).
    pub selected_school_briefing_page: usize,

    // [4] Car Setup Garage
    pub setup_doc: CarSetupDoc,
    pub setup_ranges: CarSetupRanges,
    pub setup_car_key: String,
    pub setup_pack_name: String,
    pub setup_identity: Option<CarPhysicsIdentity>,
    pub setup_surface: String,
    pub setup_front_bumpstop_fallback: (f32, f32, f32),
    pub setup_rear_bumpstop_fallback: (f32, f32, f32),
    pub setup_bumpstop_supported: bool,
    /// Cached live `CarPhysicsConfig` for the active Garage car/surface so `build_garage_panel`
    /// renders live static geometry, gear torque/speed tables, and retail brake bias with zero VFS opens.
    pub setup_preview_cfg: Option<CarPhysicsConfig>,
    /// True for stock FWD MG ZR S1600 (`RBR!0x00556b30`: only Front diff map unlocked).
    pub setup_stock_fwd_slot2: bool,
    /// Cached `(stage_spec_opt, condition_idx, cached_stage_surface)` for the currently selected
    /// stage & condition, stored separately from `setup_surface` / `setup_identity` of the last
    /// successfully loaded setup so Garage redraws and mouse hit-testing never reopen `RbrVfs`
    /// while accurately surfacing `Unavailable` even when an unchanged-selection draft is preserved.
    selected_stage_surface_cache: Option<(Option<String>, usize, CachedStageSurface)>,
    /// `(car_folder, car_sgc_rel, stage_spec_opt, condition_idx)` for which the currently loaded
    /// `setup_doc` / `setup_identity` / `setup_surface` was authoritatively verified.
    setup_selection_context: Option<(String, String, Option<String>, usize)>,
    /// Observed logical stage base routes (`stable`, safely-collapsed) paired with stage kind
    /// (`is_btb`) previously observed with explicit surface metadata (`.mat` or BTB `track.ini`
    /// `[INFO].physics`). Kept strictly separate from historical canonical target snapshots so
    /// moving an old canonical target aside and replacing it with a symlink to an unrelated stage
    /// never poisons the unrelated stage even when queried through the replacement symlink.
    stages_expecting_explicit_surface: RefCell<HashSet<(PathBuf, bool)>>,
    /// Every observed stage base route (`stable_path`, `obs_mask`, `was_btb`). On a
    /// `DefaultFallback` fast-set miss, live OS canonicalization matches equivalent spellings that
    /// currently resolve to the same target stage of the same stage kind (`was_btb == q_is_btb`).
    stages_expecting_recorded_bases: RefCell<Vec<(PathBuf, Vec<bool>, bool)>>,
    /// Historical canonical classic stage snapshots `(canon_parent, stem_name)` kept separate from
    /// observed logical routes so case-only renames in the same physical non-symlink directory
    /// still match without ever following a new symlink placed where an old directory used to live.
    stages_expecting_classic_snapshots: RefCell<Vec<(PathBuf, std::ffi::OsString)>>,
    /// Historical canonical BTB stage directory snapshots, revalidated only for case-only renames
    /// of that non-symlink BTB directory in its original parent.
    stages_expecting_btb_snapshots: RefCell<Vec<PathBuf>>,
    pub selected_setup_row: usize,
    /// Active Garage sub-page (`[Q]`/`[E]` or header pills).
    pub garage_sub_page: GarageSubPage,
    /// Retail `CS_SYMMETRY` (`RBR!0x016608e4`, default `true` at `0x0055902e`): links L↔R on
    /// Springs, Dampers, and Geometry; never links `CTyresPage` (`0x00549420`).
    pub setup_symmetry: bool,
    /// When `!setup_symmetry`, edits Right corners (`RF`/`RR`) instead of Left (`LF`/`LR`).
    pub setup_edit_right: bool,
    /// Active `CDifferentialMapPage` diff selector (`0`=Center, `1`=Center L.Foot, `2`=Front, `3`=Rear).
    pub setup_diff_map_mode: usize,
    /// Active `CDifferentialMapPage` column (`0`=Throttle, `1`=Brake, `2`=Speed, `3`=Speed Lock).
    pub setup_diff_map_col: usize,
    /// Active Garage setup save slot (`0` = `CURRENT` legacy file, `1..=127` = `SLOT 001..127`,
    /// `NGP.dll!0x100d96f0`, `RBR!0x0057df40`, `RBR!0x00559190`).
    pub setup_slot: usize,

    // [5] Controls, Key Rebinding, FFB Calibration, Co-Driver Voice Packs, Sim-Rig & Telemetry
    pub input_filter: InputFilterConfig,
    pub ffb_settings: FfbSettings,
    pub hud_config: HudCustomization,
    pub sim_rig_config: SimRigConfig,
    pub telemetry_config: TelemetryConfig,
    pub controls_sub_page: ControlsSubPage,
    pub bindings: ControlBindings,
    pub awaiting_rebind: Option<BindAction>,
    pub awaiting_hid_capture: Option<HidCaptureSession>,
    pub awaiting_text_edit: Option<TelemetryTextEdit>,
    pub sim_rig_live: SimRigLiveSnapshot,
    pub telemetry_status: TelemetryRuntimeStatus,
    pub voice_packs: Vec<VoicePackInfo>,
    pub selected_voice_pack: usize,
    pub pacenote_styles: Vec<String>,
    pub selected_style: usize,
    pub pacenote_lead_s: f32,
    pub profiles: Vec<DriverProfile>,
    pub selected_profile: usize,
    pub selected_control_row: usize,
    pub selected_simrig_row: usize,
    pub selected_telemetry_row: usize,
    pub selected_audio_hud_row: usize,
    pub selected_camera_ffb_row: usize,
    pub selected_display_plugins_row: usize,
    /// Companion RSF display plugins (`openRBRTriples`, `GaugerPlugin`, `openRBRVR`).
    pub display_plugins: DisplayPluginsConfig,
    /// Discovered `Plugins/GaugerPlugin.cfg` and `rsf_launcher/Dashboards/GaugerStyles/*.cfg`.
    pub gauger_presets: Vec<GaugerPresetEntry>,
    /// One-shot trigger to recenter `openRBRVR` head pose & horizon lock filter (`F12`).
    pub pending_vr_recenter: bool,
    /// Retail 6-channel audio mixer gains + `OSND_INCAR` (`RBR!0x005868e0`, `0x00595690`).
    pub audio_mixer: AudioMixerGains,
    /// Retail Chase Camera `CAME` geometry & FOV settings (`RBR!0x00586860`, `0x00486530`).
    pub camera_settings: RbrCameraSettings,
    /// Retail `SGearSettings` (`DEF_GEARS`, `CS_NEUTRALLOCK`, `CLUTCH_HLP`, `GEAR_PROT`).
    pub gear_settings: RbrGearSettings,
    /// Per-stage pre-stage `TransmissionSelect` override (`RBR!0x01660814`), kept separate from
    /// persistent `gear_settings.auto_gears` (`0x01660e9c`, `PT-R1-A6-2`).
    pub session_auto_gears: Option<bool>,
    /// Retail vanilla `RichardBurnsRally.ini` `[Settings]` (quality tiers, shadows, envmaps, filters).
    pub rbr_ini_settings: RbrIniSettings,
    /// One-shot audio slider preview trigger drained by `main.rs` (`Some(true)` = co-driver `GO`,
    /// `Some(false)` = effects cursor click; `RBR!0x004ba690`).
    pub pending_audio_preview: Option<bool>,
    /// One-shot trigger starting the retail 6 s 3-stage FFB test (`RBR!0x004c5de0`).
    pub pending_ffb_test: bool,
    /// Live status string rendered on `FF_TEST` row while the 3-stage test is running.
    pub ffb_test_stage_label: Option<String>,
    /// Retail `Misc/credz_E.txt` document (`rbr_sse_non4gb:0x0055ac00`).
    pub credits_doc: Option<CreditsDocument>,
    /// Current active page index into `credits_doc` (`CCreditsDaemon::page_idx`).
    pub credits_page: usize,
    /// Seconds elapsed on current Credits page (auto-advances at `4.0 s`, `0x0055ab9b`).
    pub credits_timer_s: f32,
    /// User toggle to pause/resume automatic `4.0 s` Credits paging.
    pub credits_paused: bool,
    /// Retail `Misc/maps.rmb` (`CPC_MenuMap3D`) bank for stock 3D stage previews (`0x004c0080`).
    menumap_bank: Option<MenuMapBank>,
    /// Smooth rotation yaw angle (radians) for the 3D `CPC_MenuMap3D` preview.
    pub map3d_yaw_rad: f32,

    // [6] Replays & Ghosts Browser
    pub replay_items: Vec<ReplayBrowserItem>,
    pub selected_replay_row: usize,

    pub active_run_mode: ActiveRunMode,
    /// Staged target run mode queued by `MenuCommand::LaunchDrive` until `build_scene_and_rig`
    /// succeeds, so a failed relaunch never revokes the retained rig's mode or attempt token.
    pending_launch_mode: Option<ActiveRunMode>,
    /// Staged `(rally_idx, RallyCampaign)` candidate queued by `MenuCommand::LaunchDrive` until
    /// `build_scene_and_rig` succeeds, so a failed launch never overwrites `active_campaign` or
    /// pins a subsequent profile's retry to the previous profile's campaign.
    pending_launch_campaign: Option<(usize, RallyCampaign)>,
    /// True when the staged `RallyCampaign` launch begins a brand-new season (profile switch,
    /// tier change, or wrap to rally 0 without carried points), suppressing `LOAD_02` country-switch
    /// splash on Stage 1 (`A6-R2-1`).
    pending_launch_fresh_season: bool,
    /// Track ID of the most recently committed `RallyCampaign` stage for retail `C3DTrackLoaderDecorator`
    /// (`RBR!0x005b35c0`) country-switch `LOAD_02.dds` detection (`A6-R1-1`, `A6-R2-1`).
    last_campaign_splash_track_id: Option<u32>,
    /// Monotonic counter issuing one-shot run attempt tokens for launched Campaign / Hotseat slots.
    next_run_attempt_token: u64,
    /// Unconsumed token for the currently loaded Campaign stage slot or Hotseat driver turn.
    active_run_attempt_token: Option<u64>,
    /// Most recent `submit_finish` mode note (failure reason, Service Park, RBC, duplicate notice)
    /// surfaced inside `PostStageResultsOverlay` (where center banners are hidden).
    pub last_finish_note: Option<String>,
    /// Most recent Rally School attempt outcome (cleared on launch/restart).
    pub last_school_outcome: Option<SchoolAttemptOutcome>,
    /// Detailed retail Rally School evaluation report (`CSchoolResultsUI` `PERF_EVAL`,
    /// `CFailedSchoolExplanationUI` 7-bullet coaching, `CSchoolAwardUI`/`CRSEndTrialUI`/`CRSEndRideUI`).
    pub last_school_report: Option<SchoolPostRunReport>,
    /// Last `SchoolPassOutcome` recorded for the active attempt so `main.rs` can pair it with `SchoolTriggerSession`.
    pub last_school_pass_outcome: Option<SchoolPassOutcome>,
    /// Pending Rally School intro voiceover trigger (`lesson_idx`, `0x004b8160` -> UI speech bus).
    pub pending_school_intro_vo: Option<usize>,
    /// Pending Rally School post-run voiceover trigger `(grade_0_4, variant_0_3)` (`0x004b8200`).
    pub pending_school_post_run_vo: Option<(u8, u8)>,
    /// Pending Rally School `{0,0,0,NULL}` voiceover stop/flush on launch/demo/exit (`0x004b8200`).
    pub pending_stop_school_vo: bool,
    /// Bounded 64-entry LRU cache of 2D stage minimap & elevation previews (caches misses too)
    /// so redraws and mouse hit-testing are O(1) `Arc::clone` with zero disk I/O.
    stage_preview_cache: RefCell<StagePreviewCache>,
    /// True when a live 3D retail `.arp` backdrop (`frontend`, `service`, `prize`) is loaded.
    pub backdrop_active: bool,
    /// `[NGP] centerMenu` (`NGP.dll!0x10073190`, `ReadMe.NGP.txt` default `1`): centers menus
    /// inside an authentic 4:3 viewport box on widescreen displays.
    pub center_menu_4_3: bool,
    /// Quick Rally pre-stage `CAR DAMAGE` selector (`FE[12]`: `0=Off, 1=Safe, 2=Reduced, 3=Realistic`).
    pub quick_rally_damage: u8,
    /// Authentic retail Warthog `CFrontEndDaemon` page-stack, animations, modals & OSK state.
    pub retail_fe: crate::retail_frontend::RetailFrontendState,
}

/// Exact retail fixed Richard Burns Challenge stage weather parameters from
/// `rbr_sse_non4gb:0x007d2898` (`0x005a7850`, 7 entries × 40 bytes, `A6-O7-1`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct RbcStageWeatherSpec {
    pub track_id: u32,
    pub condition_label: &'static str,
    pub weather: u32,
    pub rain_intensity_pct: f32,
    pub wetness: u32,
    pub surface_age: u32,
    pub sky: u32,
    pub temperature_c: f32,
    pub cloud: u32,
    pub tod: u8,
}

/// Resolves the exact retail fixed RBC stage weather (`rbr_sse_non4gb:0x007d2898`) for `stage_id`.
#[must_use]
pub(crate) const fn rbc_stage_weather_spec(stage_id: u32) -> Option<RbcStageWeatherSpec> {
    match stage_id {
        71 => Some(RbcStageWeatherSpec {
            track_id: 71,
            condition_label: "dry",
            weather: 0,
            rain_intensity_pct: 0.0,
            wetness: 0,
            surface_age: 0,
            sky: 0,
            temperature_c: 20.0,
            cloud: 0,
            tod: 0,
        }),
        53 => Some(RbcStageWeatherSpec {
            track_id: 53,
            condition_label: "dry",
            weather: 2,
            rain_intensity_pct: 10.0,
            wetness: 0,
            surface_age: 0,
            sky: 3,
            temperature_c: 20.0,
            cloud: 2,
            tod: 1,
        }),
        41 => Some(RbcStageWeatherSpec {
            track_id: 41,
            condition_label: "dry",
            weather: 0,
            rain_intensity_pct: 0.0,
            wetness: 0,
            surface_age: 0,
            sky: 0,
            temperature_c: 20.0,
            cloud: 0,
            tod: 0,
        }),
        22 => Some(RbcStageWeatherSpec {
            track_id: 22,
            condition_label: "wet",
            weather: 4,
            rain_intensity_pct: 90.0,
            wetness: 2,
            surface_age: 1,
            sky: 3,
            temperature_c: 20.0,
            cloud: 3,
            tod: 1,
        }),
        62 => Some(RbcStageWeatherSpec {
            track_id: 62,
            condition_label: "dry",
            weather: 0,
            rain_intensity_pct: 0.0,
            wetness: 0,
            surface_age: 0,
            sky: 0,
            temperature_c: 20.0,
            cloud: 0,
            tod: 0,
        }),
        13 => Some(RbcStageWeatherSpec {
            track_id: 13,
            condition_label: "dry",
            weather: 6,
            rain_intensity_pct: 30.0,
            wetness: 0,
            surface_age: 0,
            sky: 3,
            temperature_c: -10.0,
            cloud: 3,
            tod: 2,
        }),
        33 => Some(RbcStageWeatherSpec {
            track_id: 33,
            condition_label: "dry",
            weather: 0,
            rain_intensity_pct: 0.0,
            wetness: 0,
            surface_age: 0,
            sky: 1,
            temperature_c: 20.0,
            cloud: 0,
            tod: 1,
        }),
        _ => None,
    }
}

/// Official 7 retail Service Park tyre compound definitions (`FE[86..88]`, matching
/// `TyreCompound::ngp75_compound(0..7)` and `menu_sprites::TYRE_COMPOUND_SPRITES`).
pub(crate) const RETAIL_TYRE_COMPOUND_LABELS: [(&str, &str); 7] = [
    ("TARMAC DRY", "DRY SLICK TARMAC"),
    ("TARMAC INTERMEDIATE", "DAMP / MIXED TARMAC"),
    ("TARMAC WET", "HEAVY RAIN TARMAC"),
    ("GRAVEL DRY", "DRY LOOSE GRAVEL"),
    ("GRAVEL INTERMEDIATE", "DAMP / RUTTED GRAVEL"),
    ("GRAVEL WET", "MUDDY / WET GRAVEL"),
    ("SNOW", "STUDDED ICE & SNOW"),
];

impl LauncherMenu {
    #[must_use]
    pub fn new(
        game_root: &Path,
        saves_dir: PathBuf,
        initial_stage: Option<&str>,
        initial_car: Option<&str>,
        initial_condition: &str,
        countdown_enabled: bool,
        open: bool,
    ) -> Self {
        let catalog = GameCatalog::scan(game_root);
        let records = StageRecordBook::load(&saves_dir.join("records.ini"));
        let race_history = RaceStatHistory::load(&RaceStatHistory::default_path(&saves_dir));
        let base_filter = load_rbr_input_filter_baseline(game_root);
        let (
            input_filter,
            ffb_settings,
            locale_code,
            mut hud_config,
            sim_rig_config,
            telemetry_config,
            saved_ai_theme,
            saved_ai_diff,
            cockpit_config,
            saved_extras,
        ) = load_saved_controls(&saves_dir.join("controls.ini"), base_filter, Some(game_root));
        let profiles = DriverProfile::discover_profiles(game_root, &saves_dir);
        let selected_profile = saved_extras
            .active_profile_name
            .as_deref()
            .and_then(|saved| {
                profiles
                    .iter()
                    .position(|p| p.name.eq_ignore_ascii_case(saved))
            })
            .unwrap_or(0);
        let active_prof = profiles.get(selected_profile).cloned().unwrap_or_default();
        let binary_prof = active_prof
            .source_path
            .as_deref()
            .filter(|p| {
                p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("rbr"))
            })
            .and_then(|p| fs::read(p).ok())
            .and_then(|raw| BinaryRbrProfile::parse(&raw).ok());
        let mut rbr_ini_settings = load_rbr_ini_settings(game_root);
        let audio_mixer = if saved_extras.has_audio_section {
            saved_extras.audio_mixer
        } else if let Some(s) = binary_prof.as_ref().and_then(|bp| bp.sound) {
            AudioMixerGains::from_rbr_sound(&s)
        } else {
            AudioMixerGains::retail_default()
        };
        let camera_settings: RbrCameraSettings = if saved_extras.has_camera_section {
            saved_extras.camera_settings
        } else {
            binary_prof
                .as_ref()
                .and_then(|bp| bp.camera)
                .unwrap_or_default()
        };
        let gear_settings: RbrGearSettings = if saved_extras.has_options_section {
            saved_extras.gear_settings
        } else if let Some(g) = binary_prof.as_ref().and_then(|bp| bp.gears) {
            g
        } else {
            active_prof.gear_settings
        };
        if saved_extras.has_options_section {
            rbr_ini_settings.render_quality = saved_extras.render_quality;
            rbr_ini_settings.particle_quality = saved_extras.particle_quality;
            rbr_ini_settings.render_car_shadow = saved_extras.render_car_shadow;
            rbr_ini_settings.use_cubic_env_maps =
                saved_extras.render_quality != RenderQualityPreset::Low
                    && saved_extras.use_cubic_env_maps;
            rbr_ini_settings.enable_filters = saved_extras.enable_filters;
        }
        if !saved_extras.has_hud_section && rbr_ini_settings.show_fps {
            hud_config.show_fps = true;
        }
        let locale = LocaleStringTable::load_from_game_root(game_root, locale_code.ext()).ok();
        let season = SeasonData::load_from_game_root(game_root).unwrap_or_default();
        let times_ini_fallback = StageParTimes::load_from_misc_rbz(game_root, "Misc/times.ini")
            .unwrap_or_default();
        let rbc_times = StageParTimes::load_from_misc_rbz(game_root, "Misc/rbctimes.ini")
            .unwrap_or_else(|_| times_ini_fallback.clone());
        let ai_theme_catalog = AiThemeCatalog::discover(game_root);
        let selected_ai_theme_idx = ai_theme_catalog.index_of(&saved_ai_theme);
        let active_pack = &ai_theme_catalog.packs[selected_ai_theme_idx];
        let ai_difficulty_level = active_pack
            .times
            .as_ref()
            .map_or(saved_ai_diff, |t| t.nearest_level(saved_ai_diff));
        let par_times = ai_theme_catalog.resolve_par_times(
            &active_pack.id,
            ai_difficulty_level,
            &times_ini_fallback,
        );
        let ai_roster = active_pack.roster.clone();
        let ai_config = active_pack.ai_config.clone();
        let voice_packs = PaceNoteCatalog::discover_voice_packs(game_root);
        let pacenote_styles = PaceNoteCatalog::discover_styles(game_root);
        let bindings = ControlBindings::load_ini(&saves_dir.join("keybindings.ini"));
        let selected_voice_pack = voice_packs
            .iter()
            .position(|v| v.id.eq_ignore_ascii_case(&active_prof.voice_pack))
            .unwrap_or(0);
        let selected_style = pacenote_styles
            .iter()
            .position(|s| s.eq_ignore_ascii_case(&active_prof.pacenote_style))
            .unwrap_or(0);
        let pacenote_lead_s = active_prof.pacenote_lead_s;

        // `A6-O3-7`: decode `Misc/carinfo.ini` via CP1252/UTF-8 decoder (preserving European
        // diacritics such as `Škoda`/`Citroën` and stripping UTF-8 BOM cleanly).
        let stock_car_specs = read_rbz_entry(&game_root.join("misc.rbz"), "Misc/carinfo.ini")
            .ok()
            .and_then(|b| {
                let text = rbr_formats::season::decode_utf8_or_cp1252(&b);
                parse_retail_carinfo_ini(&text).ok()
            })
            .unwrap_or_default();
        let trophy_cabinet = build_trophy_cabinet_from_menu_state(
            &active_prof.school_medals,
            &records,
            &par_times,
            None,
        );
        let initial_pref_cam = if matches!(active_prof.preferred_camera_mode, 1 | 3 | 4 | 5) {
            active_prof.preferred_camera_mode
        } else {
            4
        };
        let mut school = RallySchoolCurriculum::build(locale.as_ref());
        if locale_code != LocaleCode::Eng {
            school.apply_locale_with_titles(locale.as_ref(), true);
        }

        let selected_stage = initial_stage
            .and_then(|spec| {
                let low = spec.replace('\\', "/").to_ascii_lowercase();
                catalog.stages.iter().position(|s| {
                    s.spec.to_ascii_lowercase() == low
                        || s.display_name.to_ascii_lowercase().contains(&low)
                })
            })
            .or_else(|| {
                catalog
                    .stages
                    .iter()
                    .position(|s| s.display_name.to_ascii_lowercase().contains("bareyo"))
                    .or_else(|| {
                        catalog
                            .stages
                            .iter()
                            .position(|s| s.display_name.to_ascii_lowercase().contains("loch ard"))
                    })
            })
            .unwrap_or(0);

        let selected_car = initial_car
            .and_then(|c| {
                let low = c.replace('\\', "/").to_ascii_lowercase();
                catalog.cars.iter().position(|car| {
                    car.sgc_rel_path.to_ascii_lowercase() == low
                        || car.folder_name.to_ascii_lowercase() == low
                        || car.sgc_rel_path.to_ascii_lowercase().contains(&low)
                })
            })
            .or_else(|| {
                catalog
                    .cars
                    .iter()
                    .position(|c| c.folder_name.to_ascii_lowercase().contains("124_abarth"))
                    .or_else(|| {
                        catalog
                            .cars
                            .iter()
                            .position(|c| c.folder_name.eq_ignore_ascii_case("xsara"))
                    })
            })
            .unwrap_or(0);

        let condition_idx = CONDITIONS
            .iter()
            .position(|c| c.eq_ignore_ascii_case(initial_condition))
            .unwrap_or(0);

        let mut stages_expecting_explicit_surface = HashSet::new();
        let mut stages_expecting_recorded_bases = Vec::new();
        let mut stages_expecting_classic_snapshots = Vec::new();
        let mut stages_expecting_btb_snapshots = Vec::new();
        for st in &catalog.stages {
            let stage_base = resolve_stage_base(game_root, &st.spec);
            if stage_base_has_explicit_sidecar(&stage_base) {
                let lookup = stage_expectation_keys(&stage_base);
                for key in lookup.logical_keys {
                    stages_expecting_explicit_surface.insert((key, lookup.is_btb));
                }
                if !stages_expecting_recorded_bases.contains(&lookup.recorded_entry) {
                    stages_expecting_recorded_bases.push(lookup.recorded_entry);
                }
                for ck in lookup
                    .canonical_keys
                    .into_iter()
                    .chain(lookup.ambiguous_aliases)
                {
                    if lookup.is_btb {
                        if !stages_expecting_btb_snapshots.contains(&ck) {
                            stages_expecting_btb_snapshots.push(ck);
                        }
                    } else if let (Some(parent), Some(name)) = (ck.parent(), ck.file_name()) {
                        let snap = (parent.to_path_buf(), name.to_os_string());
                        if !stages_expecting_classic_snapshots.contains(&snap) {
                            stages_expecting_classic_snapshots.push(snap);
                        }
                    }
                }
            }
        }

        let mut menu = Self {
            open,
            active_tab: MenuTab::SingleStage,
            game_root: game_root.to_path_buf(),
            catalog,
            records,
            race_history,
            cockpit_config,
            saves_dir,
            selected_stage,
            selected_car,
            focus: MenuFocusPane::Stages,
            condition_idx,
            quick_rally_weather_choice: None,
            hotseat_weather_choice: rbr_gameplay::QuickWeatherSelection::Nice,
            wear_idx: 1,
            countdown_enabled,
            ghost_enabled: true,
            selected_pacecar: None,
            selected_pacecar_stage_spec: None,
            status_message: None,
            hovered_tab: None,
            hovered_row: None,
            locale_code,
            speech_locale_code: saved_extras.speech_locale.unwrap_or(locale_code),
            locale,
            season,
            times_ini_fallback,
            par_times,
            rbc_times,
            ai_roster,
            ai_config,
            ai_theme_catalog,
            selected_ai_theme_idx,
            ai_difficulty_level,
            rally_sub_page: RallySubPage::CampaignAndHotseat,
            trophy_cabinet,
            stock_car_specs,
            player_preferred_cameras: [initial_pref_cam, 4, 4, 4],
            selected_rally_idx: 0,
            season_tier: 1,
            active_campaign: None,
            active_hotseat: None,
            hotseat_draft: rbr_gameplay::HotseatSetupDraft::new(
                profiles
                    .get(selected_profile)
                    .map_or("PLAYER 1", |p| p.name.as_str()),
            ),
            selected_service_item: 0,
            school,
            selected_lesson: 0,
            selected_school_briefing_page: 0,
            setup_doc: CarSetupDoc::default(),
            setup_ranges: CarSetupRanges::default(),
            setup_car_key: String::new(),
            setup_pack_name: String::new(),
            setup_identity: None,
            setup_surface: "gravel".to_string(),
            setup_front_bumpstop_fallback: (250_000.0, 20_000.0, 20_000.0),
            setup_rear_bumpstop_fallback: (250_000.0, 20_000.0, 20_000.0),
            setup_bumpstop_supported: false,
            setup_preview_cfg: None,
            setup_stock_fwd_slot2: false,
            selected_stage_surface_cache: None,
            setup_selection_context: None,
            stages_expecting_explicit_surface: RefCell::new(stages_expecting_explicit_surface),
            stages_expecting_recorded_bases: RefCell::new(stages_expecting_recorded_bases),
            stages_expecting_classic_snapshots: RefCell::new(stages_expecting_classic_snapshots),
            stages_expecting_btb_snapshots: RefCell::new(stages_expecting_btb_snapshots),
            selected_setup_row: 0,
            garage_sub_page: GarageSubPage::Springs,
            setup_symmetry: true,
            setup_edit_right: false,
            setup_diff_map_mode: 0,
            setup_diff_map_col: 0,
            setup_slot: 0,
            input_filter,
            ffb_settings,
            hud_config,
            sim_rig_config,
            telemetry_config,
            controls_sub_page: ControlsSubPage::GeneralAndKeys,
            bindings,
            awaiting_rebind: None,
            awaiting_hid_capture: None,
            awaiting_text_edit: None,
            sim_rig_live: SimRigLiveSnapshot::default(),
            telemetry_status: TelemetryRuntimeStatus::default(),
            voice_packs,
            selected_voice_pack,
            pacenote_styles,
            selected_style,
            pacenote_lead_s,
            profiles,
            selected_profile,
            selected_control_row: 0,
            selected_simrig_row: 0,
            selected_telemetry_row: 0,
            selected_audio_hud_row: 0,
            selected_camera_ffb_row: 0,
            selected_display_plugins_row: 0,
            display_plugins: {
                let mut dp = saved_extras.display_plugins;
                let presets = discover_gauger_presets(game_root);
                if let Some(p) = presets
                    .iter()
                    .find(|e| e.name.eq_ignore_ascii_case(&dp.gauger_preset_name))
                    && let Ok(parsed) = GaugerConfig::load_from_path(&p.path)
                {
                    let keep_races = dp.gauger_config.visible_in_races;
                    let keep_replays = dp.gauger_config.visible_in_replays;
                    let keep_mph = dp.gauger_config.use_mile_per_hour;
                    let keep_scale = dp.gauger_config.gauger_scale;
                    dp.gauger_config = parsed;
                    dp.gauger_config.visible_in_races = keep_races;
                    dp.gauger_config.visible_in_replays = keep_replays;
                    dp.gauger_config.use_mile_per_hour = keep_mph;
                    if saved_extras.has_gauger_scale {
                        dp.gauger_config.gauger_scale = keep_scale;
                    }
                }
                if dp.gauger_enabled {
                    dp.gauger_config.plugin_enable = true;
                }
                dp
            },
            gauger_presets: discover_gauger_presets(game_root),
            pending_vr_recenter: false,
            audio_mixer,
            camera_settings,
            gear_settings,
            session_auto_gears: None,
            rbr_ini_settings,
            pending_audio_preview: None,
            pending_ffb_test: false,
            ffb_test_stage_label: None,
            credits_doc: CreditsDocument::load_from_game_root(game_root),
            credits_page: 0,
            credits_timer_s: 0.0,
            credits_paused: false,
            menumap_bank: MenuMapBank::load_from_game_root(game_root).ok(),
            map3d_yaw_rad: 0.45,
            replay_items: Vec::new(),
            selected_replay_row: 0,
            active_run_mode: ActiveRunMode::SingleStage,
            pending_launch_mode: None,
            pending_launch_campaign: None,
            pending_launch_fresh_season: false,
            last_campaign_splash_track_id: None,
            next_run_attempt_token: 1,
            active_run_attempt_token: None,
            last_finish_note: None,
            last_school_outcome: None,
            last_school_report: None,
            last_school_pass_outcome: None,
            pending_school_intro_vo: None,
            pending_school_post_run_vo: None,
            pending_stop_school_vo: false,
            stage_preview_cache: RefCell::new(StagePreviewCache::default()),
            backdrop_active: false,
            center_menu_4_3: load_ngp_ini_settings(game_root).center_menu,
            quick_rally_damage: 3,
            retail_fe: crate::retail_frontend::RetailFrontendState::new(
                rbr_formats::generic_bnk::RetailMenuColors::load(Some(game_root)),
            ),
        };
        menu.sync_school_from_active_profile();
        menu.reload_setup_for_selected_car();
        menu.refresh_replay_browser();
        menu
    }

    /// Constructs a placeholder [`LauncherMenu`] for first-run desktop Setup before any valid
    /// `game_root` is selected. Performs **zero** `game_root` disk reads (never probes `./Maps`).
    #[must_use]
    pub fn empty_unconfigured(saves_dir: PathBuf) -> Self {
        let records = StageRecordBook::load(&saves_dir.join("records.ini"));
        let race_history = RaceStatHistory::load(&RaceStatHistory::default_path(&saves_dir));
        let (
            input_filter,
            ffb_settings,
            locale_code,
            hud_config,
            sim_rig_config,
            telemetry_config,
            _saved_ai_theme,
            saved_ai_diff,
            cockpit_config,
            saved_extras,
        ) = load_saved_controls(
            &saves_dir.join("controls.ini"),
            InputFilterConfig::default(),
            None,
        );
        let mut rbr_ini_settings = RbrIniSettings::default();
        if saved_extras.has_options_section {
            rbr_ini_settings.render_quality = saved_extras.render_quality;
            rbr_ini_settings.particle_quality = saved_extras.particle_quality;
            rbr_ini_settings.render_car_shadow = saved_extras.render_car_shadow;
            rbr_ini_settings.use_cubic_env_maps =
                saved_extras.render_quality != RenderQualityPreset::Low
                    && saved_extras.use_cubic_env_maps;
            rbr_ini_settings.enable_filters = saved_extras.enable_filters;
        }
        let bindings = ControlBindings::load_ini(&saves_dir.join("keybindings.ini"));
        let school = RallySchoolCurriculum::build(None);
        Self {
            open: false,
            active_tab: MenuTab::SingleStage,
            game_root: PathBuf::new(),
            catalog: GameCatalog {
                stages: Vec::new(),
                cars: Vec::new(),
                tracks_ini_overrides: std::collections::HashMap::new(),
            },
            records,
            race_history,
            cockpit_config,
            saves_dir,
            selected_stage: 0,
            selected_car: 0,
            focus: MenuFocusPane::Stages,
            condition_idx: 0,
            quick_rally_weather_choice: None,
            hotseat_weather_choice: rbr_gameplay::QuickWeatherSelection::Nice,
            wear_idx: 1,
            countdown_enabled: true,
            ghost_enabled: true,
            selected_pacecar: None,
            selected_pacecar_stage_spec: None,
            status_message: None,
            hovered_tab: None,
            hovered_row: None,
            locale_code,
            speech_locale_code: saved_extras.speech_locale.unwrap_or(locale_code),
            locale: None,
            season: SeasonData::default(),
            times_ini_fallback: StageParTimes::default(),
            par_times: StageParTimes::default(),
            rbc_times: StageParTimes::default(),
            ai_roster: AiDriverRoster::default(),
            ai_config: AiSimConfig::default(),
            ai_theme_catalog: AiThemeCatalog::default(),
            selected_ai_theme_idx: 0,
            ai_difficulty_level: saved_ai_diff,
            rally_sub_page: RallySubPage::CampaignAndHotseat,
            trophy_cabinet: TrophyCabinetState::from_progress(&[0; 17], &[], &[], &[None; 6], &[None; 3]),
            stock_car_specs: Vec::new(),
            player_preferred_cameras: [4; 4],
            selected_rally_idx: 0,
            season_tier: 1,
            active_campaign: None,
            active_hotseat: None,
            hotseat_draft: rbr_gameplay::HotseatSetupDraft::new("PLAYER 1"),
            selected_service_item: 0,
            school,
            selected_lesson: 0,
            selected_school_briefing_page: 0,
            setup_doc: CarSetupDoc::default(),
            setup_ranges: CarSetupRanges::default(),
            setup_car_key: String::new(),
            setup_pack_name: String::new(),
            setup_identity: None,
            setup_surface: "gravel".to_string(),
            setup_front_bumpstop_fallback: (250_000.0, 20_000.0, 20_000.0),
            setup_rear_bumpstop_fallback: (250_000.0, 20_000.0, 20_000.0),
            setup_bumpstop_supported: false,
            setup_preview_cfg: None,
            setup_stock_fwd_slot2: false,
            selected_stage_surface_cache: None,
            setup_selection_context: None,
            stages_expecting_explicit_surface: RefCell::new(HashSet::new()),
            stages_expecting_recorded_bases: RefCell::new(Vec::new()),
            stages_expecting_classic_snapshots: RefCell::new(Vec::new()),
            stages_expecting_btb_snapshots: RefCell::new(Vec::new()),
            selected_setup_row: 0,
            garage_sub_page: GarageSubPage::Springs,
            setup_symmetry: true,
            setup_edit_right: false,
            setup_diff_map_mode: 0,
            setup_diff_map_col: 0,
            setup_slot: 0,
            input_filter,
            ffb_settings,
            hud_config,
            sim_rig_config,
            telemetry_config,
            controls_sub_page: ControlsSubPage::GeneralAndKeys,
            bindings,
            awaiting_rebind: None,
            awaiting_hid_capture: None,
            awaiting_text_edit: None,
            sim_rig_live: SimRigLiveSnapshot::default(),
            telemetry_status: TelemetryRuntimeStatus::default(),
            voice_packs: Vec::new(),
            selected_voice_pack: 0,
            pacenote_styles: Vec::new(),
            selected_style: 0,
            pacenote_lead_s: rbr_gameplay::DEFAULT_CALLOUT_LEAD_S,
            profiles: vec![DriverProfile::default()],
            selected_profile: 0,
            selected_control_row: 0,
            selected_simrig_row: 0,
            selected_telemetry_row: 0,
            selected_audio_hud_row: 0,
            selected_camera_ffb_row: 0,
            selected_display_plugins_row: 0,
            display_plugins: saved_extras.display_plugins,
            gauger_presets: Vec::new(),
            pending_vr_recenter: false,
            audio_mixer: saved_extras.audio_mixer,
            camera_settings: saved_extras.camera_settings,
            gear_settings: saved_extras.gear_settings,
            session_auto_gears: None,
            rbr_ini_settings,
            pending_audio_preview: None,
            pending_ffb_test: false,
            ffb_test_stage_label: None,
            credits_doc: None,
            credits_page: 0,
            credits_timer_s: 0.0,
            credits_paused: false,
            menumap_bank: None,
            map3d_yaw_rad: 0.45,
            replay_items: Vec::new(),
            selected_replay_row: 0,
            active_run_mode: ActiveRunMode::SingleStage,
            pending_launch_mode: None,
            pending_launch_campaign: None,
            pending_launch_fresh_season: false,
            last_campaign_splash_track_id: None,
            next_run_attempt_token: 1,
            active_run_attempt_token: None,
            last_finish_note: None,
            last_school_outcome: None,
            last_school_report: None,
            last_school_pass_outcome: None,
            pending_school_intro_vo: None,
            pending_school_post_run_vo: None,
            pending_stop_school_vo: false,
            stage_preview_cache: RefCell::new(StagePreviewCache::default()),
            backdrop_active: false,
            center_menu_4_3: false,
            quick_rally_damage: 3,
            retail_fe: crate::retail_frontend::RetailFrontendState::new(
                rbr_formats::generic_bnk::RetailMenuColors::retail_default(),
            ),
        }
    }

    /// Activates the authentic retail `CFrontEndDaemon` UI (`FE[82]` Select Profile -> `FE[0]` Main Menu).
    /// When `initial_tab` is specified (e.g. via CLI `--menu-tab`), roots at `MainMenu` and opens
    /// that tab's corresponding retail page directly.
    pub fn enable_retail_frontend(
        &mut self,
        boot_to_profile_select: bool,
        initial_tab: Option<MenuTab>,
    ) {
        self.retail_fe.enabled = true;
        if let Some(tab) = initial_tab {
            self.active_tab = tab;
            self.retail_fe
                .set_root(crate::retail_frontend::RetailPageId::MainMenu);
            let target = crate::retail_frontend::RetailFrontendState::page_for_legacy_tab(tab);
            self.retail_fe.push_page(target);
            crate::retail_frontend::sync_page_cursor(self, target);
        } else if boot_to_profile_select && !self.profiles.is_empty() {
            self.retail_fe
                .set_root(crate::retail_frontend::RetailPageId::SelectProfile);
            self.retail_fe.set_selected(
                crate::retail_frontend::RetailPageId::SelectProfile,
                self.selected_profile.min(self.profiles.len().saturating_sub(1)),
            );
            self.retail_fe.cursor_slot_anim = self.selected_profile as f32;
        } else {
            self.retail_fe
                .set_root(crate::retail_frontend::RetailPageId::MainMenu);
        }
    }

    /// Drains queued authentic UI SFX triggered by `retail_frontend` interactions.
    pub fn drain_retail_ui_sfx(&mut self) -> Vec<rbr_audio::UiSfxKind> {
        std::mem::take(&mut self.retail_fe.pending_sfx)
    }

    /// Aligns the active retail `CFrontEndDaemon` page when returning from a driven stage
    /// (e.g. landing on `ServiceParkRepair` when Service Park opens, or `RallySeasonHub` / `MultiplayerHub`).
    pub fn sync_retail_page_on_return_from_stage(&mut self) {
        if !matches!(self.active_run_mode, ActiveRunMode::RallySchool { .. }) {
            // `PT-R2-A6-2`: Clear per-stage TransmissionSelect override on stage return so it
            // cannot leak into Season, Hotseat, or Profile LoadReplay Ghost runs.
            self.session_auto_gears = None;
        }
        if let Some(camp) = self.active_campaign.as_ref()
            && self
                .retail_fe
                .selected_tyre_rally_idx
                .is_some_and(|r| r != camp.rally_index)
        {
            self.retail_fe.clear_selected_tyre_compound();
        }
        if !self.retail_fe.enabled {
            return;
        }
        use crate::retail_frontend::RetailPageId;
        if self.in_service_park() {
            self.retail_fe.set_root(RetailPageId::MainMenu);
            self.retail_fe.push_page(RetailPageId::RallySeasonHub);
            self.retail_fe.push_page(RetailPageId::ServiceParkRepair);
            crate::retail_frontend::sync_page_cursor(self, RetailPageId::ServiceParkRepair);
            return;
        }
        match self.active_run_mode {
            ActiveRunMode::RallyCampaign => {
                self.retail_fe.set_root(RetailPageId::MainMenu);
                self.retail_fe.push_page(RetailPageId::RallySeasonHub);
            }
            ActiveRunMode::Hotseat => {
                self.retail_fe.set_root(RetailPageId::MainMenu);
                self.retail_fe.push_page(RetailPageId::MultiplayerHub);
            }
            ActiveRunMode::RallySchool { lesson_idx } => {
                let adv = lesson_idx >= 6;
                self.retail_fe.set_root(RetailPageId::MainMenu);
                self.retail_fe.push_page(RetailPageId::RallySchoolHub);
                self.retail_fe
                    .push_page(RetailPageId::RallySchoolLessons { advanced: adv });
            }
            ActiveRunMode::RichardBurnsChallenge { .. } => {
                if !matches!(
                    self.retail_fe.current_page(),
                    RetailPageId::RbcStageSelect | RetailPageId::RbcSetup
                ) {
                    self.retail_fe.set_root(RetailPageId::MainMenu);
                    self.retail_fe.push_page(RetailPageId::RbcStageSelect);
                }
            }
            ActiveRunMode::SingleStage => {}
        }
        let cur = self.retail_fe.current_page();
        crate::retail_frontend::sync_page_cursor(self, cur);
    }

    /// Forwards printable text input to `COnScreenKeyboard` when active. Returns `true` if consumed.
    pub fn handle_text_char(&mut self, ch: char) -> bool {
        crate::retail_frontend::handle_retail_text_char(self, ch)
    }

    /// Starts a live `HotseatSession` from `self.hotseat_draft` + currently selected stage & weather
    /// for retail `FE[57]` Multiplayer Hub (`T4A-V-3`).
    pub(crate) fn launch_retail_hotseat_session(&mut self) -> bool {
        let Some(st) = self.current_stage().cloned() else {
            self.status_message = Some("NO STAGES AVAILABLE".to_string());
            return false;
        };
        self.record_stage_sidecar_expectation(&st.spec);
        let count = self.hotseat_draft.player_count.clamp(2, 4);
        let n_cars = self.catalog.cars.len().max(1);
        for ci in &mut self.hotseat_draft.car_indices {
            *ci %= n_cars;
        }
        let names = self.hotseat_draft.active_driver_names();
        let cars = self.hotseat_draft.car_indices[..count].to_vec();
        let hs_cond = match self.hotseat_weather_choice {
            rbr_gameplay::QuickWeatherSelection::Nice => "dry",
            rbr_gameplay::QuickWeatherSelection::Random => "damp",
            rbr_gameplay::QuickWeatherSelection::Bad => "wet",
        }
        .to_string();
        self.active_hotseat = Some(HotseatSession::new_hotseat_with_cars(
            st.spec,
            st.display_name,
            hs_cond,
            names,
            &cars,
        ));
        self.status_message = Some(format!(
            "{count}-PLAYER HOTSEAT READY - PRESS [ENTER] FOR PLAYER 1"
        ));
        true
    }

    /// Loads the saved `.lsp` setup slot for the active car & stage (`GarageHub` `LOAD SETUP`, `T4A-V-8`).
    pub(crate) fn load_current_garage_setup(&mut self) -> MenuCommand {
        self.handle_garage_key(KeyCode::KeyL, false)
    }

    /// Returns the localized retail `W_NICE` / `W_RANDOM` / `W_BAD` label (`R1-A6-4`).
    #[must_use]
    pub(crate) fn quick_weather_label(&self, sel: rbr_gameplay::QuickWeatherSelection) -> String {
        match sel {
            rbr_gameplay::QuickWeatherSelection::Nice => self.tr_ui("W_NICE", "GOOD CONDITIONS"),
            rbr_gameplay::QuickWeatherSelection::Random => {
                self.tr_ui("W_RANDOM", "RANDOM WEATHER")
            }
            rbr_gameplay::QuickWeatherSelection::Bad => self.tr_ui("W_BAD", "BAD CONDITIONS"),
        }
    }

    /// Selects a stage index, clearing any stale `selected_pacecar` when the stage changes
    /// (`R1-A6-3`, `RBR!0x0056fe60 -> 0x0057fa70`) and reloading the garage setup.
    pub(crate) fn set_selected_stage(&mut self, idx: usize) {
        if self.selected_stage != idx {
            self.selected_stage = idx;
            self.selected_pacecar = None;
            self.selected_pacecar_stage_spec = None;
        }
        self.reload_setup_for_selected_car();
    }

    /// Returns whether a replay browser item matches `stage` (`R1-A6-3`, `RBR!0x004540c0`/`0x00454120`).
    #[must_use]
    pub(crate) fn replay_item_matches_stage(
        item: &ReplayBrowserItem,
        stage: &CatalogStage,
    ) -> bool {
        if let Some(tid) = rbr_formats::splash::track_id_from_stage_spec(&stage.spec) {
            if let Some(item_tid) = item.stage_id {
                return item_tid == tid;
            }
            if let Some(spec) = item.stage_spec.as_deref() {
                if let Some(spec_tid) = rbr_formats::splash::track_id_from_stage_spec(spec) {
                    return spec_tid == tid;
                }
                return spec.eq_ignore_ascii_case(&stage.spec);
            }
            false
        } else {
            item.stage_id.is_none()
                && item
                    .stage_spec
                    .as_deref()
                    .is_some_and(|sp| sp.eq_ignore_ascii_case(&stage.spec))
        }
    }

    /// Returns indices into `self.replay_items` matching the currently selected stage (`FE[126]`, `R1-A6-3`).
    #[must_use]
    pub(crate) fn pacecar_indices_for_selected_stage(&self) -> Vec<usize> {
        let Some(stage) = self.current_stage() else {
            return Vec::new();
        };
        self.replay_items
            .iter()
            .enumerate()
            .filter_map(|(i, item)| Self::replay_item_matches_stage(item, stage).then_some(i))
            .collect()
    }

    /// Returns `selected_pacecar` only if it matches the currently selected stage (`R1-A6-3`).
    #[must_use]
    pub(crate) fn active_pacecar_for_selected_stage(
        &self,
    ) -> Option<&(ReplayBrowserSource, String)> {
        let stage = self.current_stage()?;
        let bound_spec = self.selected_pacecar_stage_spec.as_deref()?;
        bound_spec
            .eq_ignore_ascii_case(&stage.spec)
            .then_some(self.selected_pacecar.as_ref())
            .flatten()
    }

    /// Selects a specific `self.replay_items[replay_idx]` entry as the Quick Rally pacecar
    /// (`FE[126]`, `RBR!0x0056fed0 -> 0x0056fe60 -> 0x0057fa70`, `A6-O7-10`, `R1-A6-3`) if it
    /// belongs to the currently selected stage.
    pub(crate) fn select_replay_index_as_pacecar(&mut self, replay_idx: usize) -> bool {
        let Some(stage) = self.current_stage().cloned() else {
            return false;
        };
        let Some(item) = self.replay_items.get(replay_idx).cloned() else {
            return false;
        };
        if !Self::replay_item_matches_stage(&item, &stage) {
            return false;
        }
        self.selected_pacecar = Some((item.source, item.title.clone()));
        self.selected_pacecar_stage_spec = Some(stage.spec);
        self.ghost_enabled = true;
        self.status_message = Some(format!("PACECAR SELECTED: {}", item.title));
        true
    }

    /// Launches the currently selected stage & car under `mode` (`SingleStage` or `RichardBurnsChallenge`).
    pub(crate) fn launch_current_stage_with_mode(&mut self, mode: ActiveRunMode) -> MenuCommand {
        if let (Some(st), Some(car)) = (self.current_stage().cloned(), self.current_car().cloned()) {
            self.reload_setup_for_selected_car();
            self.prepare_launch_mode(mode.clone());
            let stage_spec = st.spec;
            let car_sgc = car.sgc_rel_path;
            let (condition, ghost_replay, ghost_recording) = match mode {
                ActiveRunMode::RichardBurnsChallenge { stage_id } => {
                    // Retail `0x005a7850` & `0x005a7932..0x005a7982` (`T4A-V-2`, `A6-O7-10`):
                    // fixed per-stage RBC weather from `0x007d2898` and UNCONDITIONAL
                    // `ghosts.rbz::Ghosts/rb_{stage_id}.gho` Richard Burns ghost (`FE[17]` has no toggle).
                    let cond = rbc_stage_weather_spec(stage_id)
                        .map_or_else(|| self.current_condition().to_string(), |w| w.condition_label.to_string());
                    let rbz_path = rbr_formats::vfs::resolve_path_ci(&self.game_root, "ghosts.rbz")
                        .unwrap_or_else(|| self.game_root.join("ghosts.rbz"));
                    let entry = format!("Ghosts/rb_{stage_id}.gho");
                    let rb_ghost = read_rbz_entry(&rbz_path, &entry)
                        .and_then(|b| GhoGhostFile::parse(&b))
                        .ok()
                        .map(|gho| {
                            let gho_car = format!("car-slot-{}", gho.car_slot);
                            Box::new(gho.to_replay_recording(&stage_spec, &gho_car))
                        });
                    (cond, None, rb_ghost)
                }
                _ => {
                    let (g_path, g_rec) = if self.ghost_enabled {
                        if let Some((src, _)) = self.active_pacecar_for_selected_stage().cloned() {
                            match src {
                                ReplayBrowserSource::File(p) => (Some(p), None),
                                ReplayBrowserSource::RbzGhost { rbz_path, entry } => {
                                    let rec = read_rbz_entry(&rbz_path, &entry)
                                        .and_then(|b| GhoGhostFile::parse(&b))
                                        .ok()
                                        .map(|gho| {
                                            let gho_car = format!("car-slot-{}", gho.car_slot);
                                            Box::new(gho.to_replay_recording(&stage_spec, &gho_car))
                                        });
                                    (None, rec)
                                }
                                // `R1-A6-3`: preserve `ghosts.rbz` `.rpl` pacecars (`load_rpl_file_or_rbz`
                                // resolves relative entry names like `Ghosts/demo1.rpl` inside `ghosts.rbz`).
                                ReplayBrowserSource::RbzRpl { entry, .. } => {
                                    (Some(PathBuf::from(entry)), None)
                                }
                            }
                        } else {
                            (self.pb_replay_for_selected_stage(), None)
                        }
                    } else {
                        (None, None)
                    };
                    (self.current_condition().to_string(), g_path, g_rec)
                }
            };
            let countdown = self.countdown_enabled;
            let setup_override =
                self.garage_setup_override_for(&car_sgc, &stage_spec, &condition);
            self.open = false;
            MenuCommand::LaunchDrive {
                stage_spec,
                car_sgc,
                condition,
                wet_water_override: None,
                countdown,
                ghost_replay,
                ghost_recording,
                setup_override,
                initial_damage: None,
                initial_wear: None,
            }
        } else {
            self.status_message = Some("SELECT BOTH A STAGE AND A CAR".to_string());
            MenuCommand::None
        }
    }

    /// Saves the active Garage `.lsp` setup to disk when the selected stage surface resolves cleanly.
    pub(crate) fn save_current_garage_setup(&mut self) -> bool {
        let vfs_opt = RbrVfs::open_game_root(&self.game_root).ok();
        let stage_spec = self.current_stage().map(|s| s.spec.clone());
        match self.current_selection_setup_key_strict(vfs_opt.as_ref()) {
            SelectionSurfaceKey::Resolved(key, surf) => {
                self.selected_stage_surface_cache = Some((
                    stage_spec,
                    self.condition_idx,
                    CachedStageSurface::Resolved(surf),
                ));
                if self.setup_identity.is_none() || key != self.setup_car_key {
                    self.status_message = Some(
                        "SAVE REFUSED: NO VALID SETUP LOADED FOR SELECTED CAR".to_string(),
                    );
                    false
                } else {
                    let path = self.saved_setup_path_for_surface(surf);
                    match self.setup_doc.save_to_file(&path) {
                        Ok(()) => {
                            self.status_message =
                                Some(format!("SAVED SETUP: {}", path.display()));
                            true
                        }
                        Err(e) => {
                            self.status_message = Some(format!("SAVE FAILED: {e}"));
                            false
                        }
                    }
                }
            }
            SelectionSurfaceKey::SurfaceUnavailable => {
                self.selected_stage_surface_cache = Some((
                    stage_spec,
                    self.condition_idx,
                    CachedStageSurface::Unavailable,
                ));
                self.status_message =
                    Some("SAVE REFUSED: STAGE SURFACE UNAVAILABLE".to_string());
                false
            }
            SelectionSurfaceKey::NoCar => {
                self.status_message = Some(
                    "SAVE REFUSED: NO VALID SETUP LOADED FOR SELECTED CAR".to_string(),
                );
                false
            }
        }
    }

    /// Looks up a clean localized UI label from the active `Strings/bstrings.<ext>` table,
    /// returning `english_default` verbatim when English is active or when a key is absent /
    /// contains a retail `"translate"` placeholder.
    #[must_use]
    pub fn tr_ui(&self, key: &str, english_default: &str) -> String {
        if self.locale_code == LocaleCode::Eng {
            return english_default.to_string();
        }
        self.locale
            .as_ref()
            .and_then(|l| l.get_clean(key))
            .map(|v| {
                v.trim()
                    .trim_end_matches(|c: char| c.is_whitespace() || c == ':')
                    .to_uppercase()
            })
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| english_default.to_string())
    }

    /// Formats a localized `Strings/bstrings.<ext>` `%s` template (e.g. `SSONG = "Song: %s"`,
    /// `SARTIST = "Artist: %s"`, `RBR!0x004b50e0`) while preserving original case and punctuation.
    #[must_use]
    pub fn format_bstrings_arg(&self, key: &str, default_fmt: &str, arg: &str) -> String {
        let tmpl = self
            .locale
            .as_ref()
            .and_then(|l| l.get_clean(key))
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(default_fmt);
        if tmpl.contains("%s") {
            tmpl.replacen("%s", arg, 1)
        } else {
            format!("{tmpl} {arg}")
        }
    }

    /// Localizes a canonical stage/tyre surface token (`TARMAC`/`GRAVEL`/`SNOW`) via `bstrings.*`.
    #[must_use]
    pub fn tr_surface(&self, raw_surface: &str) -> String {
        let up = raw_surface.trim().to_uppercase();
        if self.locale_code == LocaleCode::Eng {
            return up;
        }
        match up.as_str() {
            "TARMAC" => self.tr_ui("TARMAC", "TARMAC"),
            "SNOW" => self.tr_ui("SNOW", "SNOW"),
            "GRAVEL" => self.tr_ui("GRAVEL", "GRAVEL"),
            _ => up,
        }
    }

    /// Localizes a [`SchoolMedal`] for UI display while keeping `SchoolMedal::label()` canonical
    /// ASCII for `school.ini` persistence.
    #[must_use]
    pub fn tr_medal(&self, medal: SchoolMedal) -> String {
        match medal {
            SchoolMedal::Gold => self.tr_ui("GOLD", "GOLD"),
            SchoolMedal::Silver => self.tr_ui("SILVER", "SILVER"),
            SchoolMedal::Bronze => self.tr_ui("BRONZE", "BRONZE"),
            SchoolMedal::None => "-".to_string(),
        }
    }

    /// Localizes a [`BindAction`] display row label using shipped `bstrings.*` control keys.
    #[must_use]
    pub fn tr_bind_action(&self, act: BindAction) -> String {
        if self.locale_code == LocaleCode::Eng {
            return act.label().to_uppercase();
        }
        match act {
            BindAction::Throttle => self.tr_ui("THROTTLE", act.label()),
            BindAction::Brake => self.tr_ui("BRAKE", act.label()),
            BindAction::Handbrake => self.tr_ui("HANDBRAKE", act.label()),
            BindAction::SteerLeft => format!(
                "{} {}",
                self.tr_ui("STEERING", "STEER"),
                self.tr_ui("LEFT", "LEFT")
            ),
            BindAction::SteerRight => format!(
                "{} {}",
                self.tr_ui("STEERING", "STEER"),
                self.tr_ui("RIGHT", "RIGHT")
            ),
            BindAction::Clutch => self.tr_ui("CLUTCH", act.label()),
            BindAction::ShiftUp => self.tr_ui("GEARUP", act.label()),
            BindAction::ShiftDown => self.tr_ui("GEARDWN", act.label()),
            BindAction::IgnitionStarter => self.tr_ui("IGNITION", act.label()),
            BindAction::CycleCamera => self.tr_ui("CH_CAM", act.label()),
            BindAction::CallForHelp => self.tr_ui("HELPCALL", act.label()),
            _ => act.label().to_uppercase(),
        }
    }

    /// Switches the active UI locale live: reloads `Strings/bstrings.<ext>` (preferring loose
    /// `<game_root>/Strings/bstrings.<ext>` overrides), updates Rally School lesson copy in-place
    /// without touching earned medals or best times, clears the stage minimap label cache, and
    /// persists `[UI] language = <ext>` to `controls.ini`.
    pub fn set_locale(&mut self, code: LocaleCode) {
        self.locale_code = code;
        self.locale = LocaleStringTable::load_from_game_root(&self.game_root, code.ext()).ok();
        self.school
            .apply_locale_with_titles(self.locale.as_ref(), code != LocaleCode::Eng);
        self.stage_preview_cache.borrow_mut().entries.clear();
        let _ = self.persist_controls_ini();
    }

    /// Switches the co-driver speech locale (`[0x01660e30]`, `RBR!0x005968a0`, `A6-O7-8`)
    /// independently of UI `bstrings` `locale_code`, persisting `[UI] speech_language`.
    pub fn set_speech_locale(&mut self, code: LocaleCode) {
        self.speech_locale_code = code;
        let _ = self.persist_controls_ini();
    }

    /// Returns the currently selected [`AiThemePack`] (`Stock RBR 2004` or a shipped/custom RSF theme).
    #[must_use]
    pub fn active_ai_theme(&self) -> &AiThemePack {
        self.ai_theme_catalog
            .packs
            .get(self.selected_ai_theme_idx)
            .unwrap_or(&self.ai_theme_catalog.packs[0])
    }

    /// Active AI theme identifier (`"stock"`, `"WRC2019"`, `"106Cup"`, etc.).
    #[must_use]
    pub fn selected_ai_theme_id(&self) -> &str {
        self.active_ai_theme().id.as_str()
    }

    /// Re-syncs `ai_roster`, `ai_config`, and `par_times` from `(selected_ai_theme_idx, ai_difficulty_level)`.
    fn sync_active_ai_theme_assets(&mut self) {
        if self.ai_theme_catalog.packs.is_empty() {
            return;
        }
        self.selected_ai_theme_idx %= self.ai_theme_catalog.packs.len();
        let pack = &self.ai_theme_catalog.packs[self.selected_ai_theme_idx];
        if let Some(times) = &pack.times {
            self.ai_difficulty_level = times.nearest_level(self.ai_difficulty_level);
        }
        let id = pack.id.clone();
        self.ai_roster = pack.roster.clone();
        self.ai_config = pack.ai_config.clone();
        self.par_times = self.ai_theme_catalog.resolve_par_times(
            &id,
            self.ai_difficulty_level,
            &self.times_ini_fallback,
        );
    }

    /// Cycles the active AI Theme Pack (`delta = +1` forward, `-1` backward) and persists `[AI]`.
    pub fn cycle_ai_theme(&mut self, delta: isize) {
        let len = self.ai_theme_catalog.packs.len();
        if len <= 1 {
            return;
        }
        self.selected_ai_theme_idx =
            (self.selected_ai_theme_idx as isize + delta).rem_euclid(len as isize) as usize;
        self.sync_active_ai_theme_assets();
        let _ = self.persist_controls_ini();
        let pack = self.active_ai_theme();
        let pace_note = if pack.is_stock {
            "STOCK AI.INI".to_string()
        } else {
            format!("PACE LVL {}", self.ai_difficulty_level)
        };
        self.status_message = Some(format!(
            "AI THEME: {} ({pace_note})",
            pack.display_name.to_uppercase()
        ));
    }

    /// Steps the RSF `*_aitimes.tsv` difficulty slider (`0..=33`, step `3`) and persists `[AI]`.
    pub fn adjust_ai_difficulty(&mut self, delta_steps: isize) {
        let levels = if !self.active_ai_theme().available_levels.is_empty() {
            self.active_ai_theme().available_levels.clone()
        } else {
            AI_THEME_DIFFICULTY_LEVELS.to_vec()
        };
        let cur_idx = levels
            .iter()
            .position(|&l| l == self.ai_difficulty_level)
            .unwrap_or_else(|| {
                levels
                    .iter()
                    .enumerate()
                    .min_by_key(|&(_, &l)| l.abs_diff(self.ai_difficulty_level))
                    .map_or(0, |(i, _)| i)
            });
        let next_idx = (cur_idx as isize + delta_steps).clamp(0, (levels.len() - 1) as isize) as usize;
        self.ai_difficulty_level = levels[next_idx];
        self.sync_active_ai_theme_assets();
        let _ = self.persist_controls_ini();
        let pack = self.active_ai_theme();
        self.status_message = Some(if pack.is_stock {
            "AI PACE SLIDER APPLIES TO RSF AI THEMES (PRESS [T] TO SELECT THEME)".to_string()
        } else {
            format!(
                "AI THEME PACE: {} // LVL {} ({})",
                pack.display_name.to_uppercase(),
                self.ai_difficulty_level,
                ai_difficulty_label(self.ai_difficulty_level)
            )
        });
    }

    /// Persists the current `controls.ini` (including `[UI]`, `[AI]`, `[HUD]`, `[Filter]`,
    /// `[FFB]`, `[AXIS::*]`, `[HSHIFTER]`, `[JOY_TO_KEY]`, `[TELEMETRY]`) atomically in UTF-8.
    pub fn persist_controls_ini(&self) -> std::io::Result<()> {
        save_controls(
            &self.saves_dir.join("controls.ini"),
            &self.input_filter,
            &self.ffb_settings,
            self.locale_code,
            self.speech_locale_code,
            &self.hud_config,
            &self.sim_rig_config,
            &self.telemetry_config,
            self.selected_ai_theme_id(),
            self.ai_difficulty_level,
            &self.cockpit_config,
            &self.audio_mixer,
            &self.camera_settings,
            &self.gear_settings,
            &self.rbr_ini_settings,
            &self.display_plugins,
            self.active_profile().map(|p| p.name.as_str()),
        )
    }

    /// Returns `true` while any modal input capture (keyboard rebind, USB HID capture, or inline
    /// telemetry host/port text edit) is active.
    #[must_use]
    pub const fn is_capturing_input(&self) -> bool {
        self.awaiting_rebind.is_some()
            || self.awaiting_hid_capture.is_some()
            || self.awaiting_text_edit.is_some()
    }

    /// Cancels any active key rebind, HID capture, or text edit cleanly without mutating bindings
    /// (invoked on `Esc`, window focus loss, or clicking outside).
    pub fn cancel_active_capture(&mut self) -> bool {
        if self.awaiting_rebind.take().is_some() {
            self.status_message = Some("KEY REBIND CANCELLED".to_string());
            return true;
        }
        if self.awaiting_hid_capture.take().is_some() {
            self.status_message = Some("HID CAPTURE CANCELLED".to_string());
            return true;
        }
        if self.awaiting_text_edit.take().is_some() {
            self.status_message = Some("EDIT CANCELLED".to_string());
            return true;
        }
        false
    }

    /// Applies an updated telemetry export folder (from native OS folder picker or `None` reset),
    /// persists `controls.ini`, and returns [`MenuCommand::ApplyLiveControls`].
    pub fn set_telemetry_output_dir(&mut self, dir: Option<PathBuf>) -> MenuCommand {
        self.telemetry_config.output_dir = dir;
        self.telemetry_config = self.telemetry_config.sanitized();
        let _ = self.persist_controls_ini();
        let resolved = self.telemetry_config.resolved_output_dir(&self.saves_dir);
        self.status_message = Some(format!("TELEMETRY FOLDER: {}", resolved.display()));
        self.apply_controls_cmd()
    }

    /// Feeds a 60 Hz non-driving USB HID monitor snapshot into `[5] CONTROLS`, updating live
    /// calibration bars and advancing the anti-false-trigger [`HidCaptureSession`] state machine.
    pub fn update_sim_rig_monitor(&mut self, snap: SimRigLiveSnapshot) -> MenuCommand {
        let mut committed_cmd = MenuCommand::None;
        if let Some(session) = self.awaiting_hid_capture.as_mut() {
            if session.armed_frames == 0 {
                // Frame 0: seed resting baselines for all currently-visible axes & held buttons.
                for dev in &snap.devices {
                    for (&ax_id, &raw) in &dev.axes {
                        if raw.is_finite() {
                            session
                                .axis_baselines
                                .insert((dev.key.clone(), ax_id), raw);
                        }
                    }
                    for (&btn_id, &(pressed, _)) in &dev.buttons {
                        if pressed {
                            session.button_baselines.insert((dev.key.clone(), btn_id));
                        }
                    }
                }
                session.armed_frames = 1;
            } else {
                match session.target {
                    HidCaptureTarget::Axis(kind) => {
                        // Deterministic priority so `Mapped` axes (especially `ButtonAnalog`
                        // `[0..1]` triggers on unipolar pedals) strictly beat equal-delta `RawCode`
                        // duplicates regardless of `HashMap` iteration order.
                        let axis_rank = |ax: HidAxisId| -> u8 {
                            match ax {
                                HidAxisId::Mapped(m) if !kind.is_bipolar() && m.is_01_source() => 0,
                                HidAxisId::Mapped(m) if kind.is_bipolar() && !m.is_01_source() => 0,
                                HidAxisId::Mapped(_) => 1,
                                HidAxisId::RawCode(_) => 2,
                            }
                        };
                        let mut best: Option<(usize, HidDeviceKey, HidAxisId, f32, f32, f32)> = None;
                        for (dev_idx, dev) in snap.devices.iter().enumerate() {
                            for (&ax_id, &raw) in &dev.axes {
                                if !raw.is_finite() {
                                    continue;
                                }
                                let key = (dev.key.clone(), ax_id);
                                if let Some(&baseline) = session.axis_baselines.get(&key) {
                                    let delta = (raw - baseline).abs();
                                    if delta > HidCaptureSession::AXIS_DELTA_THRESHOLD {
                                        let better = match &best {
                                            None => true,
                                            Some(b) => {
                                                if delta > b.5 + 1e-4 {
                                                    true
                                                } else if (delta - b.5).abs() <= 1e-4 {
                                                    let r_cand = axis_rank(ax_id);
                                                    let r_best = axis_rank(b.2);
                                                    r_cand < r_best
                                                        || (r_cand == r_best
                                                            && (dev_idx, ax_id.to_token())
                                                                < (b.0, b.2.to_token()))
                                                } else {
                                                    false
                                                }
                                            }
                                        };
                                        if better {
                                            best = Some((
                                                dev_idx,
                                                dev.key.clone(),
                                                ax_id,
                                                raw,
                                                baseline,
                                                delta,
                                            ));
                                        }
                                    }
                                } else {
                                    // Lazy-first-sample rule: unseen USB pedal reporting its first
                                    // resting packet (e.g. -1.0 or +1.0) seeds its baseline instead
                                    // of false-triggering!
                                    session.axis_baselines.insert(key, raw);
                                }
                            }
                        }
                        if let Some((_, dev_key, ax_id, raw, baseline, _)) = best {
                            let binding = self.sim_rig_config.axis_mut(kind);
                            binding.device = Some(dev_key.clone());
                            binding.axis = Some(ax_id);
                            binding.cal.rest_baseline = baseline.clamp(-1.0, 1.0);
                            if !kind.is_bipolar() {
                                if !ax_id.is_01_source() && baseline.abs() < 0.25 {
                                    // Rest-zero bipolar/combined axis (combined pedals, stick
                                    // handbrake, or RawCode `[0..1]` pedal): bind moved half only.
                                    binding.cal.combined_half = if raw >= baseline {
                                        CombinedHalf::PositiveHalf
                                    } else {
                                        CombinedHalf::NegativeHalf
                                    };
                                    binding.cal.invert = false;
                                } else {
                                    binding.cal.combined_half = CombinedHalf::Full;
                                    if baseline.abs() > 0.65 {
                                        binding.cal.invert = raw < baseline;
                                    } else {
                                        binding.cal.invert = false;
                                    }
                                }
                            } else {
                                binding.cal.combined_half = CombinedHalf::Full;
                            }
                            binding.cal = binding.cal.sanitized();
                            let auto_inv = !kind.is_bipolar() && binding.cal.invert;
                            let half_suffix = match binding.cal.combined_half {
                                CombinedHalf::PositiveHalf => ", +HALF",
                                CombinedHalf::NegativeHalf => ", -HALF",
                                CombinedHalf::Full if auto_inv => ", AUTO-INVERT",
                                CombinedHalf::Full => "",
                            };
                            self.awaiting_hid_capture = None;
                            let _ = self.persist_controls_ini();
                            self.status_message = Some(format!(
                                "BOUND {} -> {} ({}{})",
                                kind.label(),
                                dev_key.short_label(),
                                ax_id.short_label(),
                                half_suffix
                            ));
                            committed_cmd = self.apply_controls_cmd();
                        }
                    }
                    HidCaptureTarget::HShifterGate(slot) => {
                        // Drop baselines for buttons that have been released so re-pressing works.
                        session.button_baselines.retain(|(d_key, b_id)| {
                            snap.devices.iter().any(|dev| {
                                dev.key == *d_key
                                    && dev.buttons.get(b_id).is_some_and(|&(p, _)| p)
                            })
                        });
                        let btn_rank = |b: HidButtonId| -> u8 {
                            match b {
                                HidButtonId::Mapped(_) => 0,
                                HidButtonId::RawCode(_) => 1,
                                HidButtonId::AxisThreshold { .. } => 2,
                            }
                        };
                        let mut rising: Option<(usize, HidDeviceKey, HidButtonId)> = None;
                        for (dev_idx, dev) in snap.devices.iter().enumerate() {
                            for (&btn_id, &(pressed, _)) in &dev.buttons {
                                if pressed
                                    && !session
                                        .button_baselines
                                        .contains(&(dev.key.clone(), btn_id))
                                {
                                    let better = match &rising {
                                        None => true,
                                        Some(cur) => {
                                            (btn_rank(btn_id), dev_idx, btn_id.to_token())
                                                < (btn_rank(cur.2), cur.0, cur.2.to_token())
                                        }
                                    };
                                    if better {
                                        rising = Some((dev_idx, dev.key.clone(), btn_id));
                                    }
                                }
                            }
                        }
                        if let Some((_, dev_key, btn_id)) = rising {
                            let new_bind = ButtonBinding {
                                device: Some(dev_key.clone()),
                                button: btn_id,
                            };
                            // Clear any conflicting duplicate gate on the same hardware switch.
                            for (i, g) in self.sim_rig_config.hshifter.gates.iter_mut().enumerate()
                            {
                                if i != slot
                                    && g.as_ref().is_some_and(|b| b.same_target(&new_bind))
                                {
                                    *g = None;
                                }
                            }
                            if slot < self.sim_rig_config.hshifter.gates.len() {
                                self.sim_rig_config.hshifter.gates[slot] = Some(new_bind);
                                self.sim_rig_config.hshifter.enabled = true;
                            }
                            self.awaiting_hid_capture = None;
                            let _ = self.persist_controls_ini();
                            let gate_lbl = if slot == 0 {
                                "R".to_string()
                            } else {
                                format!("{slot}")
                            };
                            self.status_message = Some(format!(
                                "BOUND H-SHIFTER GATE {gate_lbl} -> {} ({})",
                                dev_key.short_label(),
                                btn_id.short_label()
                            ));
                            committed_cmd = self.apply_controls_cmd();
                        }
                    }
                    HidCaptureTarget::JoyToKey(action) => {
                        session.button_baselines.retain(|(d_key, b_id)| {
                            snap.devices.iter().any(|dev| {
                                dev.key == *d_key
                                    && dev.buttons.get(b_id).is_some_and(|&(p, _)| p)
                            })
                        });
                        let btn_rank = |b: HidButtonId| -> u8 {
                            match b {
                                HidButtonId::Mapped(_) => 0,
                                HidButtonId::RawCode(_) => 1,
                                HidButtonId::AxisThreshold { .. } => 2,
                            }
                        };
                        let mut rising: Option<(usize, HidDeviceKey, HidButtonId)> = None;
                        for (dev_idx, dev) in snap.devices.iter().enumerate() {
                            for (&btn_id, &(pressed, _)) in &dev.buttons {
                                if pressed
                                    && !session
                                        .button_baselines
                                        .contains(&(dev.key.clone(), btn_id))
                                {
                                    let better = match &rising {
                                        None => true,
                                        Some(cur) => {
                                            (btn_rank(btn_id), dev_idx, btn_id.to_token())
                                                < (btn_rank(cur.2), cur.0, cur.2.to_token())
                                        }
                                    };
                                    if better {
                                        rising = Some((dev_idx, dev.key.clone(), btn_id));
                                    }
                                }
                            }
                        }
                        if let Some((_, dev_key, btn_id)) = rising {
                            let new_btn = ButtonBinding {
                                device: Some(dev_key.clone()),
                                button: btn_id,
                            };
                            let (existing_trigger, existing_context) = self
                                .sim_rig_config
                                .joy_to_key
                                .iter()
                                .find(|j| j.action == action)
                                .map_or((JoyTriggerType::Instant, action.default_context()), |j| {
                                    (j.trigger, j.context)
                                });
                            // Replace any prior binding for this action and clear only overlapping-context
                            // same-button/same-trigger conflicts (`A6-10`, preserving custom trigger/context).
                            self.sim_rig_config.set_joy_binding_full(JoyToKeyBinding {
                                action,
                                button: new_btn,
                                trigger: existing_trigger,
                                context: existing_context,
                            });
                            self.awaiting_hid_capture = None;
                            let _ = self.persist_controls_ini();
                            self.status_message = Some(format!(
                                "BOUND {} -> {} ({})",
                                action.label(),
                                dev_key.short_label(),
                                btn_id.short_label()
                            ));
                            committed_cmd = self.apply_controls_cmd();
                        }
                    }
                }
            }
        }
        self.sim_rig_live = snap;
        committed_cmd
    }

    /// Builds the live [`UiLocaleLabels`] chrome table consumed by `rbr_render::Renderer::set_ui_locale`.
    #[must_use]
    pub fn build_ui_locale_labels(&self) -> UiLocaleLabels {
        if self.locale_code == LocaleCode::Eng {
            return UiLocaleLabels::default();
        }
        let stage = self.tr_ui("STAGE", "STAGE");
        let cars = self.tr_ui("CARS", "CARS");
        let cond = self.tr_ui("WEATHER", "COND");
        let ghost = self.tr_ui("GHOSTCARS", "GHOST");
        let on = self.tr_ui("ON", "ON");
        let off = self.tr_ui("OFF", "OFF");
        let sp = self.tr_ui("SP", "SERVICE");
        UiLocaleLabels {
            tabs: [
                format!("[1] {}", self.tr_ui("QUICK_RALLY", "SINGLE STAGE")),
                format!("[2] {} / {sp}", self.tr_ui("RALLY_SEASON", "RALLY")),
                format!("[3] {}", self.tr_ui("RALLY_SCHOOL", "RALLY SCHOOL")),
                format!("[4] {}", self.tr_ui("CAR_TUNE", "GARAGE")),
                format!("[5] {}", self.tr_ui("INPUT", "CONTROLS")),
                format!("[6] {}", self.tr_ui("REPLAYS", "REPLAYS")),
            ],
            header_title: "RBR NATIVE // RALLY SIMULATOR".to_string(),
            stages_suffix: stage.clone(),
            cars_suffix: cars.clone(),
            stages_col_title: format!("{stage} (CLASSIC + BTB)"),
            cars_col_title: format!("{cars} (NGP 7.5)"),
            stage_prefix: stage,
            car_prefix: cars,
            cond_prefix: cond,
            ghost_prefix: ghost,
            on_label: on,
            off_label: off,
            drive_label: self.tr_ui("PC_L_PLAY", "DRIVE"),
            watch_pb_label: self.tr_ui("VIEWREPLAY", "WATCH PB"),
            countdown_label: "COUNTDOWN".to_string(),
            switch_tab_label: "TABS".to_string(),
            nav_single_stage: UiLocaleLabels::default().nav_single_stage,
            nav_panel: UiLocaleLabels::default().nav_panel,
            pause_header: self.tr_ui("PAUSED", "STAGE PAUSED"),
            pause_hint: format!(
                "[UP/DN]   [ENTER] {}   [ESC] {}",
                self.tr_ui("CONTINUE", "CONFIRM"),
                self.tr_ui("RESUME", "RESUME")
            ),
            results_splits_header: self.tr_ui("SPLT_TMS", "SECTOR SPLITS & TELEMETRY"),
            results_row_labels: [
                self.tr_ui("SPLIT_1", "SPLIT 1"),
                self.tr_ui("SPLIT_2", "SPLIT 2"),
                self.tr_ui("TIME", "RAW STAGE TIME"),
                self.tr_ui("PENALTY", "PENALTIES"),
                self.tr_ui("TOTAL_T", "TOTAL TIME"),
                self.tr_ui("GSPEED", "PEAK SPEED"),
            ],
            results_bulletins_header: self.tr_ui("RALLY_RESULTS", "RALLY RADIO BULLETINS"),
            cfh_label: self.tr_ui("HELPCALL", "CALL FOR HELP"),
            off_track_prefix: self.tr_ui("WRONGWAY", "OFF TRACK"),
            press_label: "PRESS".to_string(),
            lights_label: "LIGHTS".to_string(),
        }
    }

    /// Builds localized labels for the interactive Replay Theater bottom bar (`#33`/`#34` contract).
    #[must_use]
    pub fn build_replay_theater_labels(&self) -> ReplayTheaterLabels {
        if self.locale_code == LocaleCode::Eng {
            return ReplayTheaterLabels::default();
        }
        ReplayTheaterLabels {
            play: self.tr_ui("PC_L_PLAY", "PLAY"),
            pause: self.tr_ui("PAUSE", "PAUSE"),
            clean_hide: format!("{} [U]", self.tr_ui("HIDE_INFO", "CLEAN")),
            clean_show: "SHOW UI [U]".to_string(),
            camera_prefix: self.tr_ui("CAMERA", "CAM"),
            split1_tag: "S1".to_string(),
            split2_tag: "S2".to_string(),
        }
    }

    /// Builds localized chrome labels for [`rbr_render::PaceNoteEditorOverlay`] using shipped
    /// `Strings/bstrings.*` keys while keeping exact English defaults for `LocaleCode::Eng`.
    #[must_use]
    pub fn build_pacenote_editor_labels(&self) -> PaceNoteEditorLabels {
        if self.locale_code == LocaleCode::Eng {
            return PaceNoteEditorLabels::default();
        }
        let pn = self.tr_ui("PACENOTES", "PACENOTES");
        let edit = self.tr_ui("EDIT", "EDITOR");
        let car_lbl = self.tr_ui("CARS", "CAR");
        PaceNoteEditorLabels {
            title: format!("{pn} — {edit}"),
            notes_header: pn,
            jump_car: format!("@ {car_lbl}"),
            play: self.tr_ui("PC_L_PLAY", "PLAY"),
            add_at_car: format!("+ {}", self.tr_ui("ADD", "ADD @ CAR")),
            delete: self.tr_ui("DELETE", "DELETE"),
            save: self.tr_ui("SAVE", "SAVE OVERRIDES"),
            reset: self.tr_ui("MNU_RESET", "RESET DEFAULT"),
            confirm_reset: format!("{}?", self.tr_ui("MNU_RESET", "RESET")),
            close: format!("{} [ESC]", self.tr_ui("BACK", "CLOSE")),
            auto_link: "AUTO LINK".to_string(),
            no_link: "NO LINK".to_string(),
            snap_car: car_lbl,
        }
    }

    /// Builds the 7 Pause Menu action labels for the active locale while keeping dynamic CFH penalty.
    #[must_use]
    pub fn build_pause_menu_items(&self, cfh_penalty_s: f32) -> Vec<String> {
        vec![
            self.tr_ui("RESUME", "RESUME STAGE"),
            self.tr_ui("RESTART", "RESTART STAGE"),
            format!("{} (+{cfh_penalty_s:.0}S)", self.tr_ui("HELPCALL", "CALL FOR HELP")),
            format!("{} [O]", self.tr_ui("PACENOTES", "PACENOTE EDITOR")),
            self.tr_ui("INPUT", "CONTROLS & KEYBINDINGS"),
            self.tr_ui("EXIT2MM", "STAGE & CAR LAUNCHER"),
            self.tr_ui("RETIRE", "RETIRE / QUIT"),
        ]
    }

    /// Localizes a [`StageBanner`] emitted by `rbr-gameplay` without coupling `StageSession` to UI locale.
    #[must_use]
    pub fn localize_stage_banner(&self, b: &StageBanner) -> HudBannerDisplay {
        let kind = match b.kind {
            BannerKind::Countdown => HudBannerKind::Countdown,
            BannerKind::Go => HudBannerKind::Go,
            BannerKind::Split => HudBannerKind::Split,
            BannerKind::Finish => HudBannerKind::Finish,
            BannerKind::Warning => HudBannerKind::Warning,
        };
        if self.locale_code == LocaleCode::Eng {
            return HudBannerDisplay {
                title: b.title.clone(),
                subtitle: b.subtitle.clone(),
                kind,
            };
        }
        let title_up = b.title.trim().to_uppercase();
        let title = if title_up == "FALSE START!" || title_up.contains("FALSE START") {
            self.tr_ui("FSTART", &b.title)
        } else if title_up == "SPLIT 1" {
            self.tr_ui("SPLIT_1", &b.title)
        } else if title_up == "SPLIT 2" {
            self.tr_ui("SPLIT_2", &b.title)
        } else if title_up == "STAGE FINISH" {
            self.tr_ui("RSM_FINISH", &b.title)
        } else if title_up == "GO!" {
            self.tr_ui("RSM_START", &b.title)
        } else if title_up == "CALL FOR HELP" {
            self.tr_ui("HELPCALL", &b.title)
        } else if title_up == "WRONG WAY" {
            self.tr_ui("WRONGWAY", &b.title)
        } else {
            b.title.clone()
        };
        HudBannerDisplay {
            title,
            subtitle: b.subtitle.clone(),
            kind,
        }
    }

    /// Returns the localized `"REPLAY PAUSED"` center banner title (`"REPLAY PAUSED"` in English).
    #[must_use]
    pub fn replay_paused_banner_title(&self) -> String {
        if self.locale_code == LocaleCode::Eng {
            return "REPLAY PAUSED".to_string();
        }
        format!(
            "{} {}",
            self.tr_ui("REPLAY", "REPLAY"),
            self.tr_ui("PAUSED", "PAUSED")
        )
    }

    /// Synchronizes Garage `.lsp` setup and `r_*.lsp` ranges to the currently selected car & stage surface.
    /// Returns `(physics_pack_name, CarPhysicsIdentity, StageSurface)` for the Garage setup
    /// currently loaded in `self.setup_doc`, or `None` when no valid pack identity is loaded.
    /// Never synthesizes an identity from `self.current_car()` on a failed reload.
    #[must_use]
    pub fn selected_setup_identity(&self) -> Option<(String, CarPhysicsIdentity, StageSurface)> {
        let identity = self.setup_identity.as_ref()?.clone();
        let surf_enum = match self.setup_surface.as_str() {
            "tarmac" => StageSurface::Tarmac,
            "snow" => StageSurface::Snow,
            _ => StageSurface::Gravel,
        };
        Some((self.setup_pack_name.clone(), identity, surf_enum))
    }

    /// Resolves the destination `(CarPhysicsIdentity, StageSurface)` for `(car_sgc, stage_spec,
    /// condition)` and returns `Some(LaunchSetupOverride::Garage { ... })` only when the Garage's
    /// captured 4-file identity and surface match the destination pack and strictly resolved surface.
    #[must_use]
    pub fn garage_setup_override_for(
        &self,
        car_sgc: &str,
        stage_spec: &str,
        condition: &str,
    ) -> Option<LaunchSetupOverride> {
        let (_garage_pack, garage_id, garage_surf) = self.selected_setup_identity()?;
        let (_dest_pack, dest_src) =
            resolve_physics_for_car(&self.game_root, Some(car_sgc), None).ok()?;
        let vfs = RbrVfs::open_game_root(&self.game_root).ok()?;
        let dest_stem = match self.resolve_stage_surface_for_spec(stage_spec, condition, Some(&vfs))
        {
            StageSurfaceResolution::Authoritative(s) => s,
            StageSurfaceResolution::NoStageDefault | StageSurfaceResolution::Unavailable => {
                return None;
            }
        };
        let dest_surf = match dest_stem {
            "tarmac" => StageSurface::Tarmac,
            "snow" => StageSurface::Snow,
            _ => StageSurface::Gravel,
        };
        if dest_surf != garage_surf {
            return None;
        }
        let dest_id = dest_src.resolve_pack_identity(&vfs, dest_surf.lsp_stem())?;
        if dest_id != garage_id {
            return None;
        }
        Some(LaunchSetupOverride::Garage {
            identity: Box::new(garage_id),
            surface: dest_surf,
            setup: Box::new(self.setup_doc.clone()),
        })
    }

    fn record_stage_expectation_entries(&self, lookup: &StageExpectationLookup) {
        let mut set = self.stages_expecting_explicit_surface.borrow_mut();
        for key in &lookup.logical_keys {
            set.insert((key.clone(), lookup.is_btb));
        }
        drop(set);
        let mut recorded = self.stages_expecting_recorded_bases.borrow_mut();
        if !recorded.contains(&lookup.recorded_entry) {
            recorded.push(lookup.recorded_entry.clone());
        }
        drop(recorded);
        // Keep historical canonical snapshots separate from live logical routes: they are only
        // revalidated inside real non-symlink directories for case-only renames, and never follow
        // symlinks placed where a removed/moved directory used to live.
        if lookup.is_btb {
            let mut btb_snaps = self.stages_expecting_btb_snapshots.borrow_mut();
            for ck in lookup
                .canonical_keys
                .iter()
                .chain(lookup.ambiguous_aliases.iter())
            {
                if !btb_snaps.contains(ck) {
                    btb_snaps.push(ck.clone());
                }
            }
        } else {
            let mut classic_snaps = self.stages_expecting_classic_snapshots.borrow_mut();
            for ck in lookup
                .canonical_keys
                .iter()
                .chain(lookup.ambiguous_aliases.iter())
            {
                if let (Some(parent), Some(name)) = (ck.parent(), ck.file_name()) {
                    let snap = (parent.to_path_buf(), name.to_os_string());
                    if !classic_snaps.contains(&snap) {
                        classic_snaps.push(snap);
                    }
                }
            }
        }
    }

    fn stage_matches_recorded_expectation(
        &self,
        query_stage_base: &Path,
        query_logical_keys: &[PathBuf],
        query_canonical_keys: &[PathBuf],
        query_ambiguous_aliases: &[PathBuf],
    ) -> bool {
        let q_is_btb = rbr_formats::btb::is_btb_stage_dir(query_stage_base);
        let set = self.stages_expecting_explicit_surface.borrow();
        if query_logical_keys
            .iter()
            .any(|k| set.contains(&(k.clone(), q_is_btb)))
        {
            return true;
        }
        drop(set);
        let q_canon_parent = (!q_is_btb)
            .then(|| {
                query_canonical_keys
                    .first()
                    .and_then(|p| p.parent())
                    .map(Path::to_path_buf)
            })
            .flatten();
        let matches_query = |resolved_keys: &[PathBuf]| -> bool {
            resolved_keys.iter().any(|resolved| {
                query_canonical_keys.iter().any(|q| q == resolved)
                    || query_ambiguous_aliases.iter().any(|alias| alias == resolved)
            })
        };

        // 1. Revalidate observed logical routes of the same stage kind (`was_btb == q_is_btb`)
        //    strictly by logical route equivalence — collapsing `dir/..` on recorded routes ONLY
        //    where `obs_mask` confirmed a real directory at observation time, and aligning queries
        //    by skipping balanced currently-real `dir/..` detours in the query without ever
        //    dereferencing symlinks into an unrelated stage directory.
        let recorded = self.stages_expecting_recorded_bases.borrow();
        for (stable_path, obs_mask, was_btb) in recorded.iter() {
            if *was_btb != q_is_btb {
                continue;
            }
            let live_residual = normalize_for_live_canonical(stable_path, obs_mask);
            let matches_logical = |cand: &Path| -> bool {
                query_logical_keys
                    .iter()
                    .any(|q| query_aligns_with_recorded_route(q, cand, q_is_btb))
            };
            if matches_logical(&live_residual)
                || (stable_path != &live_residual && matches_logical(stable_path))
            {
                return true;
            }
        }
        drop(recorded);

        // 2. Revalidate historical canonical snapshots ONLY through real non-symlink directories
        //    at every path component (preserving case-only renames at any depth on case-insensitive
        //    volumes without ever following a symlink placed where a moved/deleted directory lived).
        if q_is_btb {
            let btb_snaps = self.stages_expecting_btb_snapshots.borrow();
            for snap_dir in btb_snaps.iter() {
                if query_canonical_keys.iter().any(|q| {
                    snap_dir == q
                        || (path_is_non_symlink_dir_chain(snap_dir)
                            && fs::canonicalize(snap_dir).ok().as_deref() == Some(q.as_path()))
                }) {
                    return true;
                }
            }
        } else if let Some(q_parent) = q_canon_parent.as_deref() {
            let classic_snaps = self.stages_expecting_classic_snapshots.borrow();
            for (snap_parent, snap_stem) in classic_snaps.iter() {
                let same_non_symlink_dir = snap_parent.as_path() == q_parent
                    || (path_is_non_symlink_dir_chain(snap_parent)
                        && fs::canonicalize(snap_parent).ok().as_deref() == Some(q_parent));
                if !same_non_symlink_dir {
                    continue;
                }
                let (mut exact_bases, ambiguous_aliases) =
                    canonical_classic_entry_keys(q_parent, snap_stem);
                for alias in ambiguous_aliases {
                    if !exact_bases.contains(&alias) {
                        exact_bases.push(alias);
                    }
                }
                if matches_query(&exact_bases) {
                    return true;
                }
            }
        }
        false
    }

    fn record_stage_sidecar_expectation(&self, stage_spec: &str) {
        let stage_base = resolve_stage_base(&self.game_root, stage_spec);
        if stage_base_has_explicit_sidecar(&stage_base) {
            let lookup = stage_expectation_keys(&stage_base);
            self.record_stage_expectation_entries(&lookup);
        }
    }

    fn resolve_stage_surface_for_spec(
        &self,
        stage_spec: &str,
        condition: &str,
        vfs_opt: Option<&RbrVfs>,
    ) -> StageSurfaceResolution {
        let stage_base = resolve_stage_base(&self.game_root, stage_spec);
        let lookup = stage_expectation_keys(&stage_base);
        if stage_base_has_explicit_sidecar(&stage_base) {
            self.record_stage_expectation_entries(&lookup);
        }
        let Some(vfs) = vfs_opt else {
            return StageSurfaceResolution::Unavailable;
        };
        let Ok(surfaces) = SurfaceDatabase::load_from_vfs(vfs) else {
            return StageSurfaceResolution::Unavailable;
        };
        match StageCollision::resolve_stage_surface_detailed(
            &stage_base,
            condition,
            "new",
            &surfaces,
        ) {
            Some(StageSurfaceOutcome::Explicit(st)) => {
                self.record_stage_expectation_entries(&lookup);
                StageSurfaceResolution::Authoritative(st.lsp_stem())
            }
            Some(StageSurfaceOutcome::DefaultFallback(st)) => {
                if self.stage_matches_recorded_expectation(
                    &stage_base,
                    &lookup.logical_keys,
                    &lookup.canonical_keys,
                    &lookup.ambiguous_aliases,
                ) {
                    StageSurfaceResolution::Unavailable
                } else {
                    StageSurfaceResolution::Authoritative(st.lsp_stem())
                }
            }
            None => StageSurfaceResolution::Unavailable,
        }
    }

    fn stage_hint_surface_stem(&self) -> &'static str {
        self.current_stage()
            .map(|s| {
                let h = self.catalog.stage_surface_hint(s).to_ascii_lowercase();
                if h.contains("tarmac") {
                    "tarmac"
                } else if h.contains("snow") {
                    "snow"
                } else {
                    "gravel"
                }
            })
            .unwrap_or("gravel")
    }

    #[must_use]
    pub fn current_condition(&self) -> &'static str {
        CONDITIONS[self.condition_idx % CONDITIONS.len()]
    }

    /// Returns the selected retail road surface wear variant (`RR2-5`: New / Normal / Worn).
    #[must_use]
    pub fn current_wear(&self) -> StageWear {
        match self.wear_idx % 3 {
            0 => StageWear::New,
            2 => StageWear::Worn,
            _ => StageWear::Normal,
        }
    }

    /// Sets the active road surface wear variant (`RR2-5`).
    pub fn set_wear(&mut self, wear: StageWear) {
        self.wear_idx = match wear {
            StageWear::New => 0,
            StageWear::Normal => 1,
            StageWear::Worn => 2,
        };
    }

    #[must_use]
    pub fn current_wear_label(&self) -> &'static str {
        match self.current_wear() {
            StageWear::New => "NEW",
            StageWear::Normal => "NORMAL",
            StageWear::Worn => "WORN",
        }
    }

    fn resolve_stage_surface_strict(&self, vfs_opt: Option<&RbrVfs>) -> StageSurfaceResolution {
        let Some(stage) = self.current_stage() else {
            return StageSurfaceResolution::NoStageDefault;
        };
        let cond = self.current_condition();
        self.resolve_stage_surface_for_spec(&stage.spec, cond, vfs_opt)
    }

    fn current_selection_setup_key_strict(
        &self,
        vfs_opt: Option<&RbrVfs>,
    ) -> SelectionSurfaceKey {
        let Some(car) = self.current_car() else {
            return SelectionSurfaceKey::NoCar;
        };
        let surf = match self.resolve_stage_surface_strict(vfs_opt) {
            StageSurfaceResolution::Authoritative(s) => s,
            StageSurfaceResolution::NoStageDefault => "gravel",
            StageSurfaceResolution::Unavailable => return SelectionSurfaceKey::SurfaceUnavailable,
        };
        SelectionSurfaceKey::Resolved(format!("{}::{}::{surf}", car.folder_name, car.sgc_rel_path), surf)
    }

    /// Atomically reloads the Garage setup document, ranges, bumpstop support, and 4-file backing
    /// identity for the currently selected car & stage surface. Returns `true` on success; on
    /// transient surface-resolution outages preserves an already-verified draft only when the
    /// `(car, stage, condition)` selection is unchanged and no explicit reset occurred, and never
    /// substitutes a catalog hint as an authoritative setup or save slot.
    pub fn reload_setup_for_selected_car(&mut self) -> bool {
        let stage_spec = self.current_stage().map(|s| s.spec.clone());
        let cur_car = self.current_car().cloned();
        let cur_ctx = cur_car.as_ref().map(|c| {
            (
                c.folder_name.clone(),
                c.sgc_rel_path.clone(),
                stage_spec.clone(),
                self.condition_idx,
            )
        });
        let vfs_opt = RbrVfs::open_game_root(&self.game_root).ok();
        // Always resolve the stage surface fresh during explicit reloads (reusing `vfs_opt` below)
        // so recovering a temporarily missing `physics.lsp` / `.mat` never gets stuck on a stale
        // cache; `selected_stage_surface_cache` is strictly for zero-VFS UI display.
        let surf = match self.resolve_stage_surface_strict(vfs_opt.as_ref()) {
            StageSurfaceResolution::Authoritative(s) => s,
            StageSurfaceResolution::NoStageDefault => "gravel",
            StageSurfaceResolution::Unavailable => {
                self.selected_stage_surface_cache = Some((
                    stage_spec,
                    self.condition_idx,
                    CachedStageSurface::Unavailable,
                ));
                if !self.setup_car_key.is_empty()
                    && self.setup_identity.is_some()
                    && cur_ctx.is_some()
                    && self.setup_selection_context == cur_ctx
                {
                    return true;
                }
                self.setup_car_key.clear();
                self.setup_identity = None;
                self.setup_selection_context = None;
                self.setup_bumpstop_supported = false;
                self.setup_preview_cfg = None;
                self.setup_stock_fwd_slot2 = false;
                return false;
            }
        };
        self.selected_stage_surface_cache = Some((
            stage_spec,
            self.condition_idx,
            CachedStageSurface::Resolved(surf),
        ));

        let Some(car) = cur_car else {
            self.setup_car_key.clear();
            self.setup_identity = None;
            self.setup_selection_context = None;
            self.setup_bumpstop_supported = false;
            self.setup_preview_cfg = None;
            self.setup_stock_fwd_slot2 = false;
            return false;
        };
        let key = format!("{}::{}::{surf}", car.folder_name, car.sgc_rel_path);
        if self.setup_car_key == key && self.setup_identity.is_some() {
            self.setup_selection_context = cur_ctx;
            return true;
        }

        let surf_enum = match surf {
            "tarmac" => StageSurface::Tarmac,
            "snow" => StageSurface::Snow,
            _ => StageSurface::Gravel,
        };
        if let Some(vfs) = vfs_opt.as_ref()
            && let Ok((pack_name, src)) =
                resolve_physics_for_car(&self.game_root, Some(&car.sgc_rel_path), None)
            && let Ok(cfg) = CarPhysicsConfig::load(vfs, &pack_name, &src, surf_enum)
            && let Some(identity) = cfg.identity.clone()
        {
            self.setup_car_key = key;
            self.setup_surface = surf.to_string();
            self.setup_pack_name = pack_name;
            self.setup_identity = Some(identity);
            self.setup_selection_context = cur_ctx;
            self.setup_ranges = cfg.setup_ranges.clone();
            self.setup_bumpstop_supported = cfg.supports_ngp_bumpstop_overrides();
            self.setup_front_bumpstop_fallback = (
                cfg.wheels[0].bumpstop_stiffness,
                cfg.wheels[0].bumpstop_damping,
                cfg.wheels[0].bumpstop_damping * cfg.wheels[0].bumpstop_rebound_scale,
            );
            self.setup_rear_bumpstop_fallback = (
                cfg.wheels[2].bumpstop_stiffness,
                cfg.wheels[2].bumpstop_damping,
                cfg.wheels[2].bumpstop_damping * cfg.wheels[2].bumpstop_rebound_scale,
            );
            self.setup_stock_fwd_slot2 = !cfg.setup_ranges.has_ngp_options
                && cfg.setup_ranges.drive_features_ngp == 0
                && cfg.drive.drivetrain == DrivetrainType::Fwd;
            // Materialize inherited car defaults without step-grid quantization so Garage
            // displays and saves exact cold-loaded car values until the user nudges a row.
            self.setup_doc = cfg.extract_setup();
            self.setup_preview_cfg = Some(cfg);
            return true;
        }

        // Load failed: never relabel the previous car's `setup_doc` as the newly selected car.
        self.setup_car_key.clear();
        self.setup_identity = None;
        self.setup_selection_context = None;
        self.setup_bumpstop_supported = false;
        self.setup_preview_cfg = None;
        self.setup_stock_fwd_slot2 = false;
        false
    }

    /// Scans user replays (`out/saves/replays/`, `<game_root>/Replays/`) and shipped `ghosts.rbz`
    /// (all 20 `.gho` ghosts + `Ghosts/demo1.rpl`).
    pub fn refresh_replay_browser(&mut self) {
        let mut items = Vec::new();
        for dir in [
            self.saves_dir.join("replays"),
            self.game_root.join("Replays"),
        ] {
            if let Ok(rd) = fs::read_dir(&dir) {
                let mut paths: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
                paths.sort();
                for p in paths {
                    if !p.is_file() {
                        continue;
                    }
                    let ext = p
                        .extension()
                        .and_then(|e| e.to_str())
                        .unwrap_or("")
                        .to_ascii_lowercase();
                    if matches!(ext.as_str(), "rbrrpl" | "gho" | "ghc" | "rpl") {
                        let name = p
                            .file_stem()
                            .and_then(|s| s.to_str())
                            .unwrap_or("replay")
                            .to_string();
                        let (hint_stage_id, hint_stage_spec) =
                            peek_replay_stage_hint(&p).unwrap_or((None, None));
                        items.push(ReplayBrowserItem {
                            title: name,
                            format_badge: ext.to_ascii_uppercase(),
                            subtitle: p.to_string_lossy().to_string(),
                            stage_id: hint_stage_id,
                            stage_spec: hint_stage_spec,
                            duration_hint: format!(
                                "{} KB",
                                fs::metadata(&p).map_or(0, |m| m.len() / 1024)
                            ),
                            source: ReplayBrowserSource::File(p),
                        });
                    }
                }
            }
        }

        let rbz_path = self.game_root.join("ghosts.rbz");
        if rbz_path.is_file()
            && let Ok(entries) = list_rbz_entries(&rbz_path)
        {
            for entry in entries {
                let low = entry.to_ascii_lowercase();
                if low.ends_with(".gho") {
                    let short = entry.rsplit('/').next().unwrap_or(&entry).to_string();
                    let label = if short.starts_with("rb_") {
                        format!("RB CHALLENGE ({short})")
                    } else {
                        format!("SCHOOL GHOST ({short})")
                    };
                    let mut st_id = None;
                    let mut dur = String::from("GHO v2");
                    if let Ok(bytes) = read_rbz_entry(&rbz_path, &entry)
                        && let Ok(gho) = GhoGhostFile::parse(&bytes)
                    {
                        st_id = Some(gho.stage_id);
                        dur = format_stage_time(gho.duration_s());
                    }
                    items.push(ReplayBrowserItem {
                        title: label,
                        format_badge: "GHO".to_string(),
                        subtitle: format!("ghosts.rbz::{entry}"),
                        stage_id: st_id,
                        stage_spec: None,
                        duration_hint: dur,
                        source: ReplayBrowserSource::RbzGhost {
                            rbz_path: rbz_path.clone(),
                            entry,
                        },
                    });
                } else if low.ends_with(".rpl") {
                    let short = entry.rsplit('/').next().unwrap_or(&entry).to_string();
                    let mut st_id = None;
                    let mut dur = String::from("RPL v7");
                    if let Ok(bytes) = read_rbz_entry(&rbz_path, &entry)
                        && let Ok(rpl) = RplReplayFile::parse(&bytes)
                    {
                        st_id = Some(rpl.stage_id);
                        dur = format!("{} FRM", rpl.total_frames);
                    }
                    items.push(ReplayBrowserItem {
                        title: format!("SHIPPED DEMO ({short})"),
                        format_badge: "RPL".to_string(),
                        subtitle: format!("ghosts.rbz::{entry}"),
                        stage_id: st_id,
                        stage_spec: None,
                        duration_hint: dur,
                        source: ReplayBrowserSource::RbzRpl {
                            rbz_path: rbz_path.clone(),
                            entry,
                        },
                    });
                }
            }
        }
        self.replay_items = items;
        if self.selected_replay_row >= self.replay_items.len() {
            self.selected_replay_row = 0;
        }
    }

    #[must_use]
    pub fn current_stage(&self) -> Option<&CatalogStage> {
        self.catalog.stages.get(self.selected_stage)
    }

    #[must_use]
    pub fn current_car(&self) -> Option<&CatalogCar> {
        self.catalog.cars.get(self.selected_car)
    }

    #[must_use]
    pub fn records_path(&self) -> PathBuf {
        self.saves_dir.join("records.ini")
    }

    /// Returns the collision-free persistent save slot path for the currently selected car &
    /// cached resolved stage surface without reopening `RbrVfs` (safe to call on every redraw).
    #[must_use]
    pub fn saved_setup_path(&self) -> PathBuf {
        let stage_spec = self.current_stage().map(|s| s.spec.as_str());
        let surf = if let Some((cached_spec, cached_cond, CachedStageSurface::Resolved(cached_surf))) =
            &self.selected_stage_surface_cache
            && cached_spec.as_deref() == stage_spec
            && *cached_cond == self.condition_idx
        {
            *cached_surf
        } else {
            self.stage_hint_surface_stem()
        };
        self.saved_setup_path_for_surface(surf)
    }

    /// Human-readable label for the active Garage setup save slot (`0` = `"CURRENT"`, `1..=127` =
    /// `"SLOT 001"`..`"SLOT 127"`, `NGP.dll!0x100d96f0`, `RBR!0x0057df40`, `RBR!0x00559190`).
    #[must_use]
    pub fn setup_slot_label(&self) -> String {
        if self.setup_slot == 0 {
            "CURRENT".to_string()
        } else {
            format!("SLOT {:03}", self.setup_slot.min(127))
        }
    }

    fn saved_setup_path_for_surface(&self, surface_stem: &str) -> PathBuf {
        self.saved_setup_path_for_slot(surface_stem, self.setup_slot)
    }

    /// Returns the surface-tagged `.lsp` path for an explicit Garage setup slot (`0` preserves the
    /// backward-compatible legacy filename; `1..=127` append `_001.._127`).
    #[must_use]
    pub fn saved_setup_path_for_slot(&self, surface_stem: &str, slot: usize) -> PathBuf {
        let (folder, sgc_rel) = self
            .current_car()
            .map_or(("car", ""), |c| (c.folder_name.as_str(), c.sgc_rel_path.as_str()));
        let car_slug: String = folder
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() {
                    c.to_ascii_lowercase()
                } else {
                    '_'
                }
            })
            .take(48)
            .collect();
        // Append full 128-bit fingerprint of exact `(folder_name, sgc_rel_path)` so distinct cars
        // with lossy-colliding punctuation or case differences (e.g. `audit-punto` vs `audit.punto`)
        // never share or overwrite each other's persistent save slot.
        let mut id_bytes = Vec::with_capacity(folder.len() + 1 + sgc_rel.len());
        id_bytes.extend_from_slice(folder.as_bytes());
        id_bytes.push(0);
        id_bytes.extend_from_slice(sgc_rel.as_bytes());
        let fp = ContentFingerprint::of_bytes(&id_bytes);
        let slot_clamped = slot.min(127);
        if slot_clamped == 0 {
            self.saves_dir.join("setups").join(format!(
                "{car_slug}_{:016x}{:016x}_{surface_stem}.lsp",
                fp.hash_a, fp.hash_b
            ))
        } else {
            self.saves_dir.join("setups").join(format!(
                "{car_slug}_{:016x}{:016x}_{surface_stem}_{slot_clamped:03}.lsp",
                fp.hash_a, fp.hash_b
            ))
        }
    }

    #[must_use]
    fn garage_row_count(&self) -> usize {
        if self.setup_identity.is_none() {
            14
        } else {
            self.garage_sub_page.row_count()
        }
    }

    #[must_use]
    fn active_front_corner(&self) -> usize {
        if !self.setup_symmetry && self.setup_edit_right {
            1
        } else {
            0
        }
    }

    #[must_use]
    fn active_rear_corner(&self) -> usize {
        if !self.setup_symmetry && self.setup_edit_right {
            3
        } else {
            2
        }
    }

    #[must_use]
    fn is_garage_toggle_or_selector_row(&self, row: usize) -> bool {
        match self.garage_sub_page {
            GarageSubPage::Springs => matches!(row, 11 | 12),
            GarageSubPage::Dampers => matches!(row, 18..=20),
            GarageSubPage::Geometry => matches!(row, 7 | 8),
            GarageSubPage::DiffTorque => false,
            GarageSubPage::DiffMaps => matches!(row, 0 | 1),
            GarageSubPage::BrakesTyresGears => matches!(row, 6 | 7),
        }
    }

    /// Re-applies the active `setup_doc` onto the cached preview `CarPhysicsConfig` (zero VFS opens)
    /// so live static geometry, gear speed/torque curves, and brake bias update immediately.
    fn sync_setup_preview_cfg(&mut self) {
        if let Some(cfg) = self.setup_preview_cfg.as_mut() {
            cfg.apply_setup(&self.setup_doc);
        }
    }

    #[must_use]
    pub fn replay_path_for_stage(&self, stage_spec: &str) -> PathBuf {
        let slug: String = stage_spec
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .take(64)
            .collect();
        // Append a deterministic 64-bit fingerprint of the exact stage spec so specs differing only
        // by punctuation, case (on case-insensitive filesystems), or suffix beyond 64 chars never
        // collide on the same PB replay file.
        let fp = ContentFingerprint::of_bytes(stage_spec.as_bytes());
        self.saves_dir
            .join("replays")
            .join(format!("{slug}_{:016x}.rbrrpl", fp.hash_a))
    }

    #[must_use]
    pub fn active_profile(&self) -> Option<&DriverProfile> {
        self.profiles.get(self.selected_profile)
    }

    #[must_use]
    pub fn active_profile_name(&self) -> &str {
        self.active_profile()
            .map_or("DRIVER", |p| p.name.as_str())
    }

    #[must_use]
    pub fn active_voice_pack_id(&self) -> String {
        self.voice_packs
            .get(self.selected_voice_pack)
            .map_or_else(|| "english/male/steve".to_string(), |v| v.id.clone())
    }

    #[must_use]
    pub fn active_pacenote_style(&self) -> String {
        self.pacenote_styles
            .get(self.selected_style)
            .cloned()
            .unwrap_or_else(|| "Numeric".to_string())
    }

    #[must_use]
    pub fn in_service_park(&self) -> bool {
        if self.active_hotseat.is_some() {
            return false;
        }
        let active_name = self.active_profile_name();
        self.active_campaign
            .as_ref()
            .is_some_and(|c| c.player_name == active_name && c.active_service_park.is_some())
    }

    /// Advance active Service Park live clock (`rbr_sse_non4gb:0x005c560e -> 0x005b1640`,
    /// `1.0x` real-time during part selection, `30.0x` during active repair).
    /// Returns `true` when all ordered repairs and the `1.0 s` post-complete hold finish, or when
    /// the selection timer expires (`remaining_s < 0.0` while idle), committing the Service Park.
    pub fn tick_service_park(&mut self, dt_s: f32) -> bool {
        if self.active_hotseat.is_some() || !dt_s.is_finite() || dt_s <= 0.0 {
            return false;
        }
        let active_name = self.active_profile_name().to_string();
        let Some(camp) = self.active_campaign.as_mut() else {
            return false;
        };
        if camp.player_name != active_name {
            return false;
        }
        let mut timed_out_idle = false;
        let finished = camp.active_service_park.as_mut().is_some_and(|sp| {
            let done = sp.tick(dt_s);
            if !done && !sp.repair_in_progress && sp.remaining_s < 0.0 {
                timed_out_idle = true;
                true
            } else {
                done
            }
        });
        if finished {
            let pen = camp.commit_service_park();
            let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
            if self.retail_fe.enabled {
                while matches!(
                    self.retail_fe.current_page(),
                    crate::retail_frontend::RetailPageId::ServiceParkRepair
                        | crate::retail_frontend::RetailPageId::ServiceParkTyres
                ) {
                    if !self.retail_fe.pop_page() {
                        break;
                    }
                }
                // `A6-O3-3`: always sync retail cursor after Service Park commits, even if the
                // active page was already `RallySeasonHub` (`popped == false`).
                let cur = self.retail_fe.current_page();
                crate::retail_frontend::sync_page_cursor(self, cur);
            }
            self.status_message = Some(if timed_out_idle {
                "SERVICE TIME EXPIRED — DEPARTING SERVICE PARK".to_string()
            } else if pen > 0.0 {
                format!("REPAIRS COMPLETE! OVERTIME PENALTY: +{pen:.0}S")
            } else {
                "ALL REPAIRS FINISHED WITHIN SERVICE WINDOW!".to_string()
            });
            return true;
        }
        false
    }

    pub(crate) fn campaign_visible_for_active_profile(&self) -> bool {
        let active_name = self.active_profile_name();
        self.active_campaign
            .as_ref()
            .is_some_and(|c| c.rally_finished || c.player_name == active_name)
    }

    #[must_use]
    pub fn apply_controls_cmd(&self) -> MenuCommand {
        MenuCommand::ApplyLiveControls {
            filter: self.input_filter,
            ffb: self.ffb_settings,
            bindings: Box::new(self.bindings.clone()),
            voice_pack: self.active_voice_pack_id(),
            pacenote_style: self.active_pacenote_style(),
            pacenote_lead_s: self.pacenote_lead_s,
            hud_config: self.hud_config,
            sim_rig: Box::new(self.sim_rig_config.clone()),
            telemetry: self.telemetry_config.sanitized(),
        }
    }

    /// Effective stage gear settings combining persistent `Options -> Gears` (`0x01660e9c`)
    /// with any pre-stage `TransmissionSelect` session choice (`0x01660814`, `PT-R1-A6-2`).
    #[must_use]
    pub fn effective_stage_gear_settings(&self) -> RbrGearSettings {
        let mut gs = self.gear_settings;
        let mode_supports_transmission_select = matches!(
            self.pending_or_active_run_mode(),
            ActiveRunMode::SingleStage
                | ActiveRunMode::RichardBurnsChallenge { .. }
                | ActiveRunMode::RallySchool { .. }
        );
        if mode_supports_transmission_select
            && let Some(auto) = self.session_auto_gears
        {
            gs.auto_gears = auto;
        }
        gs
    }

    pub fn save_active_profile(&mut self) {
        let voice = self.active_voice_pack_id();
        let style = self.active_pacenote_style();
        let lead = self.pacenote_lead_s;
        let pref_cam = self.restore_player_camera_mode(0);
        let gears = self.gear_settings;
        if let Some(p) = self.profiles.get_mut(self.selected_profile) {
            p.voice_pack = voice;
            p.pacenote_style = style;
            p.pacenote_lead_s = lead;
            p.preferred_camera_mode = pref_cam;
            p.gear_settings = gears;
            let pro_path = self
                .saves_dir
                .join("profiles")
                .join(p.canonical_rbr_filename(0));
            let _ = p.save_pro(&pro_path);
        }
    }

    /// Loads `repair.ini` for `car_sgc` (for timed Service Park job calculation).
    #[must_use]
    pub fn load_repair_tree_for_car(&self, car_sgc: &str) -> Option<RepairPartTree> {
        let vfs = RbrVfs::open_game_root(&self.game_root).ok()?;
        let (_pack, src) = resolve_physics_for_car(&self.game_root, Some(car_sgc), None).ok()?;
        let bytes = src.read_file(&vfs, "repair.ini").ok()?;
        RepairPartTree::parse_bytes(&bytes).ok()
    }

    /// Loads `repair.ini` for the currently selected car (for timed Service Park job calculation).
    #[must_use]
    pub fn load_repair_tree_for_selected_car(&self) -> Option<RepairPartTree> {
        let car = self.current_car()?;
        self.load_repair_tree_for_car(&car.sgc_rel_path)
    }

    fn allocate_run_attempt_token(&mut self) -> u64 {
        let tok = self.next_run_attempt_token;
        self.next_run_attempt_token = self.next_run_attempt_token.wrapping_add(1).max(1);
        self.active_run_attempt_token = Some(tok);
        tok
    }

    /// Stages the intended run mode for an upcoming `MenuCommand::LaunchDrive` without mutating
    /// the currently loaded rig's mode or attempt token until the replacement rig finishes loading.
    pub fn prepare_launch_mode(&mut self, mode: ActiveRunMode) {
        if mode != ActiveRunMode::RallyCampaign {
            self.pending_launch_campaign = None;
            self.pending_launch_fresh_season = false;
        }
        if matches!(mode, ActiveRunMode::RallyCampaign | ActiveRunMode::Hotseat) {
            self.session_auto_gears = None;
        }
        self.pending_launch_mode = Some(mode);
    }

    /// Returns the staged pending launch mode when present, or the currently active run mode.
    #[must_use]
    pub fn pending_or_active_run_mode(&self) -> &ActiveRunMode {
        self.pending_launch_mode
            .as_ref()
            .unwrap_or(&self.active_run_mode)
    }

    /// Commits a staged `MenuCommand::LaunchDrive` after the new `DrivingRig` has loaded cleanly,
    /// updating `active_run_mode`, committing any staged Championship campaign transition, and
    /// returning a fresh one-shot attempt token for Campaign/Hotseat.
    pub fn commit_launched_drive(&mut self) -> Option<u64> {
        self.clear_finish_outcome();
        let mode = self
            .pending_launch_mode
            .take()
            .unwrap_or(ActiveRunMode::SingleStage);
        self.active_run_mode = mode;
        self.pending_launch_fresh_season = false;
        if self.active_run_mode == ActiveRunMode::RallyCampaign {
            if let Some((rally_idx, camp)) = self.pending_launch_campaign.take() {
                self.retail_fe.clear_selected_tyre_compound();
                self.selected_rally_idx = rally_idx;
                self.active_campaign = Some(camp);
            }
        } else {
            self.pending_launch_campaign = None;
            self.last_campaign_splash_track_id = None;
        }
        match self.active_run_mode {
            ActiveRunMode::RallyCampaign | ActiveRunMode::Hotseat => {
                Some(self.allocate_run_attempt_token())
            }
            ActiveRunMode::SingleStage
            | ActiveRunMode::RichardBurnsChallenge { .. }
            | ActiveRunMode::RallySchool { .. } => {
                self.active_run_attempt_token = None;
                None
            }
        }
    }

    /// Records the committed stage spec after a successful async or sync `LaunchDrive` so retail
    /// `C3DTrackLoaderDecorator` (`RBR!0x005b35c0`, `A6-R2-1`) tracks cross-country transitions.
    pub fn record_committed_launch_stage(&mut self, stage_spec: Option<&str>) {
        self.last_campaign_splash_track_id =
            if self.active_run_mode == ActiveRunMode::RallyCampaign {
                stage_spec.and_then(rbr_formats::splash::track_id_from_stage_spec)
            } else {
                None
            };
    }

    /// Clears transient finish banners/outcomes recorded for the previous attempt.
    pub fn clear_finish_outcome(&mut self) {
        self.last_finish_note = None;
        self.last_school_outcome = None;
        self.last_school_report = None;
        self.last_school_pass_outcome = None;
    }

    /// Populates `last_school_report` from the live [`SchoolTriggerSession`] and queues the
    /// synchronized post-exercise instructor voiceover (`0x004b8200` `kind = 4/5/6`, `variant = 0..=3`).
    pub fn finalize_school_post_run_report(
        &mut self,
        tracker: Option<&SchoolTriggerSession>,
        lesson_idx: usize,
        elapsed_time_s: f32,
        retired: bool,
    ) {
        let Some(lesson) = self.school.lessons.get(lesson_idx) else {
            return;
        };
        let pass_outcome = self
            .last_school_pass_outcome
            .unwrap_or(SchoolPassOutcome {
                old_medal: lesson.medal,
                new_medal: SchoolMedal::None,
                ..SchoolPassOutcome::default()
            });
        let variant = (elapsed_time_s.to_bits().wrapping_add(lesson_idx as u32) & 3) as u8;
        let report = if let Some(tr) = tracker {
            tr.build_post_run_report(lesson_idx, elapsed_time_s, lesson, pass_outcome, retired, variant)
        } else {
            let synth = SchoolTriggerSession::for_lesson(lesson);
            synth.build_post_run_report(lesson_idx, elapsed_time_s, lesson, pass_outcome, retired, variant)
        };
        self.pending_school_post_run_vo = Some((report.grade_0_4, report.comment_variant_0_3));
        self.last_school_report = Some(report);
    }

    /// Discards a staged `MenuCommand::LaunchDrive` when scene/rig loading fails, preserving the
    /// retained rig's `active_run_mode`, `active_campaign`, `selected_rally_idx`, and unconsumed
    /// `active_run_attempt_token` intact.
    pub fn cancel_pending_launch(&mut self) {
        self.pending_launch_mode = None;
        self.pending_launch_campaign = None;
        self.pending_launch_fresh_season = false;
    }

    /// Returns the staged launch mode if a `LaunchDrive` is in flight, else the active run mode.
    #[must_use]
    pub fn effective_launch_mode(&self) -> &ActiveRunMode {
        self.pending_launch_mode
            .as_ref()
            .unwrap_or(&self.active_run_mode)
    }

    /// Resolves retail `C3DTrackLoaderDecorator` (`RBR!0x005b35c0`, `A6-R1-1`, `A6-R2-1`) Rally
    /// Campaign splash parameters `(country_idx, switched_country)` using the staged launch mode
    /// (NOT the stale pre-commit `active_run_mode`), `self.last_campaign_splash_track_id`, and
    /// `track_id / 10` (`10..=69` -> Finland..USA).
    #[must_use]
    pub fn resolve_launch_rally_splash(&self, next_track_id: Option<u32>) -> Option<(usize, bool)> {
        if *self.effective_launch_mode() != ActiveRunMode::RallyCampaign {
            return None;
        }
        let cur_country =
            next_track_id.and_then(rbr_formats::splash::retail_rally_country_from_track_id)?;
        let prev_track_id = (!self.pending_launch_fresh_season)
            .then_some(self.last_campaign_splash_track_id)
            .flatten();
        let switched_country = prev_track_id
            .and_then(rbr_formats::splash::retail_rally_country_from_track_id)
            .is_some_and(|prev_country| prev_country != cur_country);
        Some((cur_country, switched_country))
    }

    /// Returns a human-readable headline badge for the loading progress overlay based on the
    /// staged launch mode (falling back to the active run mode).
    #[must_use]
    pub fn loading_mode_label(&self) -> &'static str {
        match self.effective_launch_mode() {
            ActiveRunMode::SingleStage => "SINGLE STAGE",
            ActiveRunMode::RallyCampaign => "RALLY CHAMPIONSHIP",
            ActiveRunMode::RallySchool { .. } => "RALLY SCHOOL",
            ActiveRunMode::Hotseat => "HOTSEAT RALLY",
            ActiveRunMode::RichardBurnsChallenge { .. } => "RICHARD BURNS CHALLENGE",
        }
    }

    /// Returns the unconsumed attempt token for the currently loaded Campaign / Hotseat rig.
    #[cfg(test)]
    #[must_use]
    pub const fn active_run_attempt_token(&self) -> Option<u64> {
        self.active_run_attempt_token
    }

    /// Invalidates any unconsumed Campaign / Hotseat run attempt token when exiting the mode.
    pub fn clear_active_run_attempt(&mut self) {
        self.active_run_attempt_token = None;
        self.last_campaign_splash_track_id = None;
    }

    /// Returns whether a finish with `total_time_s`, `school_trigger_result`, and `attempt_token`
    /// is a valid clean non-failed attempt that beats the current personal best for `stage_spec`.
    #[must_use]
    pub fn would_record_pb(
        &self,
        stage_spec: &str,
        total_time_s: f32,
        school_trigger_result: &Option<Result<SchoolMedal, String>>,
        attempt_token: Option<u64>,
    ) -> bool {
        if !total_time_s.is_finite() || total_time_s <= 0.0 {
            return false;
        }
        let valid = match self.active_run_mode {
            ActiveRunMode::SingleStage | ActiveRunMode::RichardBurnsChallenge { .. } => true,
            ActiveRunMode::RallyCampaign | ActiveRunMode::Hotseat => {
                attempt_token.is_some() && self.active_run_attempt_token == attempt_token
            }
            // Retail `EndRace` (`RBR!0x004808d8..0x004808e6`): mode `7` (Rally School) never
            // submits Quick Race stage PBs or overwrites stage `.gho` ghosts.
            ActiveRunMode::RallySchool { .. } => false,
        };
        let _ = school_trigger_result;
        valid
            && self
                .records
                .get(stage_spec)
                .is_none_or(|old| total_time_s < old.best_time_s)
    }

    /// Submits a completed stage time and feeds PB book + active Rally Campaign / School / Hotseat.
    ///
    /// For Campaign and Hotseat modes, consumes the active one-shot `attempt_token` from
    /// `DrivingRig` so re-finishing the same stage rig (e.g. pressing `R` on the results screen)
    /// can never be credited to the next stage slot, Service Park, final points, or the next
    /// Hotseat driver before launch. Failed Rally School runs and rejected duplicate attempts do
    /// not update personal best records or `stages_completed`.
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub fn submit_finish(
        &mut self,
        stage_spec: &str,
        raw_time_s: f32,
        penalties_s: f32,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
        car_name: &str,
        replay_path: Option<String>,
        damage_after_stage: VehicleDamageState,
        school_trigger_result: Option<Result<SchoolMedal, String>>,
        attempt_token: Option<u64>,
    ) -> (bool, Option<String>) {
        self.submit_finish_for_context(
            stage_spec,
            raw_time_s,
            penalties_s,
            split1_s,
            split2_s,
            car_name,
            None,
            None,
            replay_path,
            damage_after_stage,
            school_trigger_result,
            attempt_token,
        )
    }

    /// Records an authentic retail stage retirement (`RBR!0x00579df0`, `0x0048086a..0x004808a8`):
    /// - Single Stage & Rally School: preserves retry flow without saving PBs/ghosts or school medals.
    /// - Championship (`RallyCampaign`): consumes `active_run_attempt_token` and retires the player
    ///   from the rally (or applies Superally if enabled), finalizing AI standings & points.
    /// - Hotseat / RBC: consumes `active_run_attempt_token`, records a DNF for the active driver,
    ///   and advances to the next human driver (or completes the round).
    #[cfg(test)]
    pub fn record_retirement_for_context(&mut self, reason: StageRetireReason) -> String {
        let token = self.active_run_attempt_token;
        self.record_retirement_for_context_full(
            reason,
            None,
            VehicleDamageState::default(),
            token,
        )
    }

    /// Full retirement submission with active `car_sgc`, post-crash `damage_after_stage`,
    /// and one-shot `attempt_token` (`RBR!0x0048086a..0x004808a8`).
    #[cfg(test)]
    pub fn record_retirement_for_context_full(
        &mut self,
        reason: StageRetireReason,
        car_sgc: Option<&str>,
        damage_after_stage: VehicleDamageState,
        attempt_token: Option<u64>,
    ) -> String {
        self.record_retirement_for_context_with_wear(
            reason,
            car_sgc,
            damage_after_stage,
            None,
            attempt_token,
        )
    }

    /// Full retirement submission capturing live 4×8 tyre & 4-wheel brake wear alongside
    /// mechanical damage (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    pub fn record_retirement_for_context_with_wear(
        &mut self,
        reason: StageRetireReason,
        car_sgc: Option<&str>,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: Option<StageWearState>,
        attempt_token: Option<u64>,
    ) -> String {
        let label = reason.label();
        self.last_school_outcome =
            if matches!(self.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                Some(SchoolAttemptOutcome::Failed(label.to_string()))
            } else {
                None
            };
        let note = match self.active_run_mode {
            ActiveRunMode::RallyCampaign => {
                let valid_attempt = attempt_token.is_some()
                    && self.active_run_attempt_token == attempt_token;
                if valid_attempt {
                    self.active_run_attempt_token = None;
                    let repair_tree = car_sgc
                        .and_then(|c| self.load_repair_tree_for_car(c))
                        .or_else(|| self.load_repair_tree_for_selected_car());
                    if let Some(camp) = self.active_campaign.as_mut() {
                        let msg = if let Some(wear) = wear_after_stage {
                            camp.record_player_retirement_with_wear(
                                damage_after_stage,
                                wear,
                                repair_tree.as_ref(),
                            )
                        } else {
                            camp.record_player_retirement(
                                damage_after_stage,
                                repair_tree.as_ref(),
                            )
                        };
                        let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                        self.active_tab = MenuTab::Rally;
                        format!("{label} — {msg}")
                    } else {
                        format!("{label} — PRESS [ENTER] FOR RALLY MENU")
                    }
                } else {
                    "STAGE ALREADY RECORDED — PRESS [ENTER] FOR RALLY MENU".to_string()
                }
            }
            ActiveRunMode::Hotseat => {
                let valid_attempt = attempt_token.is_some()
                    && self.active_run_attempt_token == attempt_token;
                if valid_attempt {
                    self.active_run_attempt_token = None;
                    if let Some(hs) = self.active_hotseat.as_mut() {
                        let msg = hs.record_active_driver_retirement();
                        self.active_tab = MenuTab::Rally;
                        format!("{label} — {msg}")
                    } else {
                        format!("{label} — PRESS [ENTER] FOR HOTSEAT MENU")
                    }
                } else {
                    "TURN ALREADY RECORDED — PRESS [ENTER] FOR NEXT DRIVER".to_string()
                }
            }
            ActiveRunMode::RallySchool { .. }
            | ActiveRunMode::SingleStage
            | ActiveRunMode::RichardBurnsChallenge { .. } => {
                format!("{label} — PRESS [R] TO RETRY")
            }
        };
        self.last_finish_note = Some(note.clone());
        note
    }

    /// Submits a completed stage time using the actual driven `car_sgc` (for Service Park
    /// `repair.ini`) and `launching_profile_name` (for `stages_completed` attribution).
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub fn submit_finish_for_context(
        &mut self,
        stage_spec: &str,
        raw_time_s: f32,
        penalties_s: f32,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
        car_name: &str,
        car_sgc: Option<&str>,
        launching_profile_name: Option<&str>,
        replay_path: Option<String>,
        damage_after_stage: VehicleDamageState,
        school_trigger_result: Option<Result<SchoolMedal, String>>,
        attempt_token: Option<u64>,
    ) -> (bool, Option<String>) {
        self.submit_finish_for_context_with_wear(
            stage_spec,
            raw_time_s,
            penalties_s,
            split1_s,
            split2_s,
            car_name,
            car_sgc,
            launching_profile_name,
            replay_path,
            damage_after_stage,
            None,
            school_trigger_result,
            attempt_token,
        )
    }

    /// Submits a completed stage time with live mechanical damage and 4×8 tyre / 4-wheel brake
    /// wear capture (`RBR!0x004f22b0`/`0x004f2bb0`, `NGP.dll!0x10063250`).
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub fn submit_finish_for_context_with_wear(
        &mut self,
        stage_spec: &str,
        raw_time_s: f32,
        penalties_s: f32,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
        car_name: &str,
        car_sgc: Option<&str>,
        launching_profile_name: Option<&str>,
        replay_path: Option<String>,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: Option<StageWearState>,
        school_trigger_result: Option<Result<SchoolMedal, String>>,
        attempt_token: Option<u64>,
    ) -> (bool, Option<String>) {
        self.submit_finish_for_context_with_meta(
            stage_spec,
            raw_time_s,
            penalties_s,
            split1_s,
            split2_s,
            car_name,
            car_sgc,
            launching_profile_name,
            replay_path,
            damage_after_stage,
            wear_after_stage,
            school_trigger_result,
            attempt_token,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_finish_for_context_with_meta(
        &mut self,
        stage_spec: &str,
        raw_time_s: f32,
        penalties_s: f32,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
        car_name: &str,
        car_sgc: Option<&str>,
        launching_profile_name: Option<&str>,
        replay_path: Option<String>,
        damage_after_stage: VehicleDamageState,
        wear_after_stage: Option<StageWearState>,
        school_trigger_result: Option<Result<SchoolMedal, String>>,
        attempt_token: Option<u64>,
        run_meta: Option<&DrivenRunMetadata>,
    ) -> (bool, Option<String>) {
        let total_time_s = raw_time_s + penalties_s;
        let mut banner_note = None;
        let mut counts_for_pb_and_stats = total_time_s.is_finite() && total_time_s > 0.0;
        self.last_school_outcome = None;
        self.last_school_report = None;
        self.last_school_pass_outcome = None;

        match self.active_run_mode {
            ActiveRunMode::RallyCampaign => {
                let valid_attempt = attempt_token.is_some()
                    && self.active_run_attempt_token == attempt_token;
                if valid_attempt {
                    self.active_run_attempt_token = None;
                    let repair_tree = car_sgc
                        .and_then(|c| self.load_repair_tree_for_car(c))
                        .or_else(|| self.load_repair_tree_for_selected_car());
                    if let Some(camp) = self.active_campaign.as_mut() {
                        if let Some(wear) = wear_after_stage {
                            camp.record_player_stage_finish_with_wear(
                                raw_time_s,
                                penalties_s,
                                damage_after_stage,
                                wear,
                                repair_tree.as_ref(),
                            );
                        } else {
                            camp.record_player_stage_finish(
                                raw_time_s,
                                penalties_s,
                                damage_after_stage,
                                repair_tree.as_ref(),
                            );
                        }
                        let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                        if camp.active_service_park.is_some() {
                            banner_note = Some(
                                "SERVICE PARK OPEN! PRESS [ENTER] OR [TAB] TO REPAIR CAR"
                                    .to_string(),
                            );
                            self.active_tab = MenuTab::Rally;
                            self.selected_service_item = 0;
                        } else if camp.rally_finished {
                            let player_rank = camp.player_position();
                            let rally_idx = camp.rally_index;
                            let is_final = rally_idx + 1 >= camp.total_rallies;
                            let player_pts = camp
                                .standings
                                .iter()
                                .find(|s| s.is_player)
                                .map_or(0, |s| s.championship_points);
                            let champ_rank = 1
                                + camp
                                    .standings
                                    .iter()
                                    .filter(|s| !s.is_player && s.championship_points > player_pts)
                                    .count();
                            banner_note = Some(format!(
                                "RALLY COMPLETE! P{player_rank} OVERALL - PRESS [ENTER]"
                            ));
                            self.active_tab = MenuTab::Rally;
                            // Retail `CProfile::UnlockRallyStages` (`0x00599bf0`, canonical
                            // `country_id` from `0x007d615c`, NOT alphabetical `rally_index`) +
                            // `CGameflow::CheckSeasonCarUnlocks` (`0x00566540` -> `0x0059a250`).
                            let country_id = camp.country_id;
                            if let Some(prof) = self.profiles.get_mut(self.selected_profile) {
                                let _ = prof.unlock_rally_stages(country_id);
                                let _ = prof.apply_season_car_unlocks(
                                    player_pts,
                                    player_rank,
                                    is_final,
                                    champ_rank,
                                );
                            }
                            self.save_active_profile();
                        } else {
                            banner_note = Some(format!(
                                "STAGE DONE (P{}) - PRESS [ENTER] FOR NEXT STAGE",
                                camp.player_position()
                            ));
                        }
                    }
                } else {
                    counts_for_pb_and_stats = false;
                    banner_note = Some(
                        "STAGE ALREADY RECORDED - PRESS [ENTER] FOR RALLY MENU".to_string(),
                    );
                }
            }
            ActiveRunMode::Hotseat => {
                let valid_attempt = attempt_token.is_some()
                    && self.active_run_attempt_token == attempt_token;
                if valid_attempt {
                    self.active_run_attempt_token = None;
                    if let Some(hs) = self.active_hotseat.as_mut() {
                        let msg = hs.record_active_driver_run(raw_time_s, penalties_s);
                        banner_note = Some(msg);
                        self.active_tab = MenuTab::Rally;
                    }
                } else {
                    counts_for_pb_and_stats = false;
                    banner_note = Some(
                        "TURN ALREADY RECORDED - PRESS [ENTER] FOR NEXT DRIVER".to_string(),
                    );
                }
            }
            ActiveRunMode::RallySchool { lesson_idx } => {
                // Retail `EndRace` (`RBR!0x004808d8..0x004808e6`): mode `7` (Rally School) saves
                // school progress (`school.ini`) only — never Quick Race `records` or stage `.gho`.
                counts_for_pb_and_stats = false;
                if let Some((code, silver, old_medal)) = self
                    .school
                    .lessons
                    .get(lesson_idx)
                    .map(|l| (l.code.clone(), l.silver_time_s, l.medal))
                {
                    let fail_banner = || {
                        if silver > 0.0 {
                            format!("SCHOOL {code}: TRY AGAIN (TARGET {})", format_stage_time(silver))
                        } else {
                            format!("SCHOOL {code}: TRY AGAIN")
                        }
                    };
                    match school_trigger_result {
                        Some(Err(reason)) => {
                            self.last_school_outcome =
                                Some(SchoolAttemptOutcome::Failed(reason.clone()));
                            self.last_school_pass_outcome = Some(SchoolPassOutcome {
                                old_medal,
                                new_medal: SchoolMedal::None,
                                ..SchoolPassOutcome::default()
                            });
                            banner_note = Some(format!("SCHOOL {code} FAILED: {reason}"));
                        }
                        Some(Ok(judged_medal)) => {
                            let outcome = self.school.record_lesson_pass(
                                lesson_idx,
                                total_time_s,
                                judged_medal,
                            );
                            if outcome.new_medal != SchoolMedal::None {
                                if let Some(sidecar) = self.active_profile_school_sidecar_path() {
                                    let _ = self.school.save_progress(&sidecar);
                                }
                                // Persist retail `CProfile::SetSchoolMedal` (`RBR!0x00599740`, `A6-O6-3`)
                                // and `CProfile::UnlockItem` (`RBR!0x0059a250`) into active profile `.pro`.
                                self.sync_school_to_active_profile();
                                if let Some(prof) = self.profiles.get_mut(self.selected_profile) {
                                    if let Some(sid) = outcome.unlocked_stage_id {
                                        let _ = prof.unlock_item(sid as usize);
                                    }
                                    if let Some(car_slot) = outcome.unlocked_car_slot {
                                        let _ = prof.unlock_item(car_slot);
                                    }
                                }
                                self.save_active_profile();
                                self.refresh_trophy_cabinet();
                            }
                            self.last_school_outcome =
                                Some(SchoolAttemptOutcome::Medal(outcome.new_medal));
                            self.last_school_pass_outcome = Some(outcome);
                            banner_note = Some(match outcome.new_medal {
                                SchoolMedal::None => fail_banner(),
                                m => format!("SCHOOL {code} PASSED: {} MEDAL!", m.label()),
                            });
                        }
                        None => {
                            // `A4-O4-5-REV`: share pure `RallySchoolLesson::grade_for_time` (`RBR!0x00498387`)
                            // so untimed `B1`/`B6`/`A5` award Gold and timed lessons fail above `silver_time_s`,
                            // without mutating `lesson.medal` before `record_lesson_pass` inspects `old_medal`.
                            let time_medal = self
                                .school
                                .lessons
                                .get(lesson_idx)
                                .map_or(SchoolMedal::None, |l| l.grade_for_time(total_time_s));
                            let outcome = self.school.record_lesson_pass(
                                lesson_idx,
                                total_time_s,
                                time_medal,
                            );
                            if outcome.new_medal != SchoolMedal::None {
                                if let Some(sidecar) = self.active_profile_school_sidecar_path() {
                                    let _ = self.school.save_progress(&sidecar);
                                }
                                self.sync_school_to_active_profile();
                                if let Some(prof) = self.profiles.get_mut(self.selected_profile) {
                                    if let Some(sid) = outcome.unlocked_stage_id {
                                        let _ = prof.unlock_item(sid as usize);
                                    }
                                    if let Some(car_slot) = outcome.unlocked_car_slot {
                                        let _ = prof.unlock_item(car_slot);
                                    }
                                }
                                self.save_active_profile();
                                self.refresh_trophy_cabinet();
                            }
                            self.last_school_outcome =
                                Some(SchoolAttemptOutcome::Medal(outcome.new_medal));
                            self.last_school_pass_outcome = Some(outcome);
                            banner_note = Some(match outcome.new_medal {
                                SchoolMedal::None => fail_banner(),
                                m => format!("SCHOOL {code} PASSED: {} MEDAL!", m.label()),
                            });
                        }
                    }
                }
            }
            ActiveRunMode::RichardBurnsChallenge { stage_id } => {
                if let Some(par) = self.rbc_times.get(stage_id) {
                    let diff = total_time_s - par.finish_s;
                    if diff <= 0.0 {
                        banner_note = Some(format!(
                            "RICHARD BURNS CHALLENGE WON! ({:+.2}S VS RB {})",
                            diff,
                            format_stage_time(par.finish_s)
                        ));
                    } else {
                        banner_note = Some(format!(
                            "TRY AGAIN! ({:+.2}S BEHIND RB {})",
                            diff,
                            format_stage_time(par.finish_s)
                        ));
                    }
                }
            }
            ActiveRunMode::SingleStage => {}
        }

        self.last_finish_note = banner_note.clone();

        let mut is_pb = false;
        if counts_for_pb_and_stats {
            is_pb = self.records.submit(StageRecord {
                stage_spec: stage_spec.to_string(),
                best_time_s: total_time_s,
                split1_s,
                split2_s,
                car_name: car_name.to_string(),
                replay_path,
            });
            if is_pb {
                let _ = self.records.save(&self.records_path());
            }
            // Append full `RaceStat`-compatible offline run history (`<saves_dir>/race_history.tsv`).
            let now_unix = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs());
            let matched_stage = self
                .catalog
                .stages
                .iter()
                .find(|s| s.spec.eq_ignore_ascii_case(stage_spec));
            let matched_car = car_sgc
                .and_then(|sgc| {
                    self.catalog
                        .cars
                        .iter()
                        .find(|c| c.sgc_rel_path.eq_ignore_ascii_case(sgc))
                })
                .or_else(|| self.current_car());
            let car_folder = matched_car
                .map_or_else(|| car_name.to_string(), |c| c.folder_name.clone());
            let fia_class = matched_car.map_or_else(
                || rbr_formats::catalog::infer_fia_class(car_name),
                |c| c.meta.fia_class.clone(),
            );
            let hist_entry = RaceStatEntry {
                timestamp_unix: now_unix,
                stage_spec: stage_spec.to_string(),
                stage_name: matched_stage
                    .map_or_else(|| stage_spec.to_string(), |s| s.display_name.clone()),
                surface: matched_stage.map_or_else(
                    || "Gravel".to_string(),
                    |s| self.catalog.stage_surface_hint(s).to_string(),
                ),
                length_km: matched_stage.map_or(0.0, |s| s.length_km),
                format: matched_stage.map_or_else(
                    || "Classic".to_string(),
                    |s| match s.kind {
                        StageFormatKind::ClassicLbs => "Classic".to_string(),
                        StageFormatKind::BtbRx => "BTB".to_string(),
                    },
                ),
                car_folder,
                car_name: car_name.to_string(),
                fia_class,
                finish_time_s: total_time_s,
                split1_s,
                split2_s,
                penalty_s: penalties_s,
                transmission: if run_meta.and_then(|m| m.auto_shift).unwrap_or(false) {
                    "Auto".to_string()
                } else if self.sim_rig_config.hshifter.enabled {
                    "Manual".to_string()
                } else {
                    "Seq".to_string()
                },
                tyre_compound: run_meta
                    .and_then(|m| m.tyre_compound.clone())
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| self.current_condition().to_string()),
                damage_level: run_meta
                    .and_then(|m| m.damage_level.clone())
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| "Realistic".to_string()),
                weather: run_meta
                    .and_then(|m| m.weather.clone())
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| self.current_condition().to_string()),
                time_of_day: run_meta
                    .and_then(|m| m.time_of_day.clone())
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| "Day".to_string()),
                profile: launching_profile_name
                    .unwrap_or_else(|| self.active_profile_name())
                    .to_string(),
                setup_name: run_meta
                    .and_then(|m| m.setup_name.clone())
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or_else(|| self.setup_slot_label()),
            };
            let _ = self
                .race_history
                .record_and_save(&RaceStatHistory::default_path(&self.saves_dir), hist_entry);
            let target_prof_idx = launching_profile_name
                .and_then(|name| {
                    self.profiles
                        .iter()
                        .position(|p| p.name.eq_ignore_ascii_case(name))
                })
                .unwrap_or(self.selected_profile);
            if let Some(p) = self.profiles.get_mut(target_prof_idx) {
                p.stages_completed = p.stages_completed.saturating_add(1);
                if target_prof_idx == self.selected_profile {
                    self.save_active_profile();
                } else {
                    let pro_path = self
                        .saves_dir
                        .join("profiles")
                        .join(p.canonical_rbr_filename(0));
                    let _ = p.save_pro(&pro_path);
                }
            }
        }

        self.refresh_replay_browser();
        (is_pb, banner_note)
    }

    #[must_use]
    pub fn pb_replay_for_selected_stage(&self) -> Option<PathBuf> {
        let stage = self.current_stage()?;
        let rec = self.records.get(&stage.spec)?;
        let p = PathBuf::from(rec.replay_path.as_deref()?);
        p.is_file().then_some(p)
    }

    /// Resolves a classic stage ID (`10..=89`) to a stage spec in `catalog`, falling back directly
    /// to `Maps/track-{id}_M` (`71..=89`) or `Maps/track-{id}_O` instead of silently substituting
    /// Tab 1's unrelated `current_stage()`.
    #[must_use]
    pub fn stage_spec_for_id(&self, stage_id: u32) -> String {
        resolve_stage_spec_for_id(&self.catalog, stage_id)
    }

    /// Processes a discrete keypress while the menu overlay is open.
    pub fn handle_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        self.handle_key_with_repeat(code, can_resume, false)
    }

    /// Processes a keypress with OS auto-repeat awareness (`0.07 s` retail debounce in `retail_fe`).
    pub fn handle_key_with_repeat(
        &mut self,
        code: KeyCode,
        can_resume: bool,
        is_repeat: bool,
    ) -> MenuCommand {
        if self.retail_fe.enabled {
            return crate::retail_frontend::handle_retail_key(self, code, can_resume, is_repeat);
        }
        self.handle_key_legacy_direct(code, can_resume)
    }

    /// Direct legacy 6-tab key handler (also used by `retail_frontend` for delegated domain editors).
    pub(crate) fn handle_key_legacy_direct(
        &mut self,
        code: KeyCode,
        can_resume: bool,
    ) -> MenuCommand {
        // Live interactive keybinding capture (`RBR!0x0057b420`: `CInputRemapperUI`)!
        if let Some(action) = self.awaiting_rebind {
            if code == KeyCode::Escape {
                self.awaiting_rebind = None;
                self.status_message = Some("KEY REBIND CANCELLED".to_string());
                return MenuCommand::None;
            }
            let key_name = key_code_name(code);
            if is_reserved_rebind_key(code) || parse_key_code(&key_name).is_none() {
                self.status_message = Some(format!(
                    "CANNOT BIND '{}' - PRESS ANOTHER KEY (ESC TO CANCEL)",
                    key_name.to_uppercase()
                ));
                return MenuCommand::None;
            }
            self.bindings.set(action, &key_name);
            let _ = self.bindings.save_ini(&self.saves_dir.join("keybindings.ini"));
            self.awaiting_rebind = None;
            self.status_message = Some(format!("REBOUND {} -> {}", action.label(), key_name));
            return self.apply_controls_cmd();
        }

        // Live USB HID axis / H-shifter gate / joy-to-key capture (`Esc` cancel, `Bksp/Del` unbind).
        if let Some(session) = self.awaiting_hid_capture.clone() {
            match code {
                KeyCode::Escape => {
                    self.awaiting_hid_capture = None;
                    self.status_message = Some("HID CAPTURE CANCELLED".to_string());
                    return MenuCommand::None;
                }
                KeyCode::Backspace | KeyCode::Delete => {
                    self.awaiting_hid_capture = None;
                    return self.unbind_hid_target(session.target);
                }
                _ => return MenuCommand::None,
            }
        }

        // Inline UDP host / port text editing on `[5] CONTROLS` Page 2 (`Telemetry`).
        if let Some(mut edit) = self.awaiting_text_edit.take() {
            match code {
                KeyCode::Escape => {
                    self.status_message = Some("EDIT CANCELLED".to_string());
                    return MenuCommand::None;
                }
                KeyCode::Enter | KeyCode::NumpadEnter => {
                    return self.commit_telemetry_text_edit(edit);
                }
                KeyCode::Backspace => {
                    edit.buffer.pop();
                    self.awaiting_text_edit = Some(edit);
                    return MenuCommand::None;
                }
                _ => {
                    if let Some(ch) = keycode_to_telemetry_char(code, edit.field)
                        && edit.buffer.len() < 45
                    {
                        edit.buffer.push(ch);
                    }
                    self.awaiting_text_edit = Some(edit);
                    return MenuCommand::None;
                }
            }
        }

        self.status_message = None;

        // Global tab navigation & escape/resume
        match code {
            KeyCode::Escape => {
                // Retail `CMenuForceFeedback::OnBack` (`RBR!0x00595c20`): block Back/Escape while
                // the 6-second 3-stage `FF_TEST` sequence (`0x004c5e20`) is active.
                if self.active_tab == MenuTab::Controls
                    && self.controls_sub_page == ControlsSubPage::CameraFfbFilters
                    && self.ffb_test_stage_label.is_some()
                {
                    return MenuCommand::None;
                }
                if can_resume {
                    self.open = false;
                    return MenuCommand::CloseResume;
                }
                return MenuCommand::Quit;
            }
            KeyCode::Tab if can_resume => {
                self.open = false;
                return MenuCommand::CloseResume;
            }
            KeyCode::Digit1 => {
                self.active_tab = MenuTab::SingleStage;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::Digit2 => {
                self.active_tab = MenuTab::Rally;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::Digit3 => {
                self.active_tab = MenuTab::School;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::Digit4 => {
                self.reload_setup_for_selected_car();
                self.active_tab = MenuTab::Garage;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::Digit5 => {
                self.active_tab = MenuTab::Controls;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::Digit6 => {
                self.refresh_replay_browser();
                self.active_tab = MenuTab::Replays;
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::BracketLeft => {
                self.active_tab = self.active_tab.prev();
                self.hovered_row = None;
                if self.active_tab == MenuTab::Garage {
                    self.reload_setup_for_selected_car();
                } else if self.active_tab == MenuTab::Replays {
                    self.refresh_replay_browser();
                }
                return MenuCommand::None;
            }
            KeyCode::BracketRight => {
                self.active_tab = self.active_tab.next();
                self.hovered_row = None;
                if self.active_tab == MenuTab::Garage {
                    self.reload_setup_for_selected_car();
                } else if self.active_tab == MenuTab::Replays {
                    self.refresh_replay_browser();
                }
                return MenuCommand::None;
            }
            _ => {}
        }

        match self.active_tab {
            MenuTab::SingleStage => self.handle_single_stage_key(code),
            MenuTab::Rally => self.handle_rally_key(code),
            MenuTab::School => self.handle_school_key(code),
            MenuTab::Garage => self.handle_garage_key(code, can_resume),
            MenuTab::Controls => self.handle_controls_key(code, can_resume),
            MenuTab::Replays => self.handle_replays_key(code),
        }
    }

    fn handle_single_stage_key(&mut self, code: KeyCode) -> MenuCommand {
        match code {
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                self.focus = MenuFocusPane::Stages;
                self.hovered_row = None;
                MenuCommand::None
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                self.focus = MenuFocusPane::Cars;
                self.hovered_row = None;
                MenuCommand::None
            }
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.move_single_stage_selection(-1);
                MenuCommand::None
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.move_single_stage_selection(1);
                MenuCommand::None
            }
            KeyCode::PageUp => {
                self.move_single_stage_selection(-10);
                MenuCommand::None
            }
            KeyCode::PageDown => {
                self.move_single_stage_selection(10);
                MenuCommand::None
            }
            KeyCode::KeyG => {
                self.ghost_enabled = !self.ghost_enabled;
                MenuCommand::None
            }
            KeyCode::KeyT => {
                self.countdown_enabled = !self.countdown_enabled;
                MenuCommand::None
            }
            KeyCode::KeyV => {
                self.condition_idx = (self.condition_idx + 1) % CONDITIONS.len();
                self.quick_rally_weather_choice = None;
                self.reload_setup_for_selected_car();
                MenuCommand::None
            }
            KeyCode::KeyU => {
                self.wear_idx = (self.wear_idx + 1) % 3;
                self.status_message = Some(format!("SURFACE WEAR: {}", self.current_wear_label()));
                MenuCommand::None
            }
            KeyCode::KeyP => {
                if let Some(rp) = self.pb_replay_for_selected_stage() {
                    self.open = false;
                    MenuCommand::LaunchReplay { replay_path: rp }
                } else {
                    self.status_message = Some("NO SAVED PB REPLAY FOR THIS STAGE YET".to_string());
                    MenuCommand::None
                }
            }
            KeyCode::Enter | KeyCode::Space => {
                // Legacy Tab 1 skips retail TransmissionSelect & QuickRallyWeather (`PT-R2-A6-2`, `R1-A6-4`).
                self.session_auto_gears = None;
                self.quick_rally_weather_choice = None;
                self.launch_current_stage_with_mode(ActiveRunMode::SingleStage)
            }
            _ => MenuCommand::None,
        }
    }

    fn handle_rally_key(&mut self, code: KeyCode) -> MenuCommand {
        // Sub-page switch (`[Q]`/`[E]`) between Championship/Hotseat and Trophy Room (`0x005b4e60`).
        if matches!(code, KeyCode::KeyQ | KeyCode::KeyE)
            && self.active_hotseat.is_none()
            && !self
                .active_campaign
                .as_ref()
                .is_some_and(|c| c.active_service_park.is_some())
        {
            self.rally_sub_page = self.rally_sub_page.toggle();
            if self.rally_sub_page == RallySubPage::TrophyRoom {
                self.refresh_trophy_cabinet();
            }
            return MenuCommand::None;
        }
        if self.rally_sub_page == RallySubPage::TrophyRoom {
            match code {
                KeyCode::ArrowUp | KeyCode::KeyW => self.trophy_cabinet.move_up(),
                KeyCode::ArrowDown | KeyCode::KeyS => self.trophy_cabinet.move_down(),
                KeyCode::ArrowLeft | KeyCode::KeyA => self.trophy_cabinet.move_left(),
                KeyCode::ArrowRight | KeyCode::KeyD => self.trophy_cabinet.move_right(),
                KeyCode::PageUp => self.trophy_cabinet.prev_wall(),
                KeyCode::PageDown | KeyCode::Tab => self.trophy_cabinet.next_wall(),
                KeyCode::Backspace => {
                    let _ = self.trophy_cabinet.exit_event_name();
                    self.rally_sub_page = RallySubPage::CampaignAndHotseat;
                }
                _ => {}
            }
            return MenuCommand::None;
        }

        // Active Hotseat / Richard Burns Challenge turn loop!
        if self.active_hotseat.is_some() {
            let can_edit_hotseat_draft = self.active_hotseat.as_ref().is_some_and(|hs| {
                hs.rbc_target_s.is_none()
                    && !hs.round_complete
                    && hs
                        .drivers
                        .iter()
                        .all(|d| d.last_stage_time_s.is_none() && !d.retired)
            });
            match code {
                KeyCode::KeyN | KeyCode::Backspace => {
                    self.active_hotseat = None;
                    self.active_run_mode = ActiveRunMode::SingleStage;
                    self.clear_active_run_attempt();
                    self.status_message = Some("EXITED HOTSEAT / RBC MODE".to_string());
                }
                KeyCode::ArrowLeft
                | KeyCode::KeyA
                | KeyCode::Minus
                | KeyCode::ArrowRight
                | KeyCode::KeyD
                | KeyCode::Equal
                | KeyCode::KeyP
                    if can_edit_hotseat_draft =>
                {
                    let cur = self.hotseat_draft.player_count;
                    let count = match code {
                        KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::Minus => {
                            cur.saturating_sub(1).max(2)
                        }
                        KeyCode::KeyP => {
                            if cur >= 4 {
                                2
                            } else {
                                cur + 1
                            }
                        }
                        _ => (cur + 1).min(4),
                    };
                    self.hotseat_draft.set_player_count(count);
                    if let Some(hs) = self.active_hotseat.as_ref() {
                        let stage_spec = hs.stage_spec.clone();
                        let stage_name = hs.stage_name.clone();
                        let condition = hs.condition.clone();
                        let names = self.hotseat_draft.active_driver_names();
                        let cars = self.hotseat_draft.car_indices[..count].to_vec();
                        self.active_hotseat = Some(HotseatSession::new_hotseat_with_cars(
                            stage_spec,
                            stage_name,
                            condition,
                            names,
                            &cars,
                        ));
                    }
                    self.status_message = Some(format!(
                        "{count}-PLAYER HOTSEAT SETUP - [L/R] PLAYERS  [UP/DN] DRIVER  [C] CAR (MAX 2/CAR)  [ENTER] START"
                    ));
                }
                KeyCode::ArrowUp | KeyCode::KeyW if can_edit_hotseat_draft => {
                    let _ = self.hotseat_draft.back_slot();
                    let slot = self.hotseat_draft.active_slot;
                    self.status_message = Some(format!(
                        "HOTSEAT DRIVER {} SELECTED - PRESS [C] TO CYCLE CAR",
                        slot + 1
                    ));
                }
                KeyCode::ArrowDown | KeyCode::KeyS if can_edit_hotseat_draft => {
                    if self.hotseat_draft.active_slot + 1 < self.hotseat_draft.player_count {
                        self.hotseat_draft.active_slot += 1;
                    }
                    let slot = self.hotseat_draft.active_slot;
                    self.status_message = Some(format!(
                        "HOTSEAT DRIVER {} SELECTED - PRESS [C] TO CYCLE CAR",
                        slot + 1
                    ));
                }
                KeyCode::KeyC | KeyCode::BracketRight | KeyCode::BracketLeft
                    if can_edit_hotseat_draft && !self.catalog.cars.is_empty() =>
                {
                    let n_cars = self.catalog.cars.len();
                    let slot = self
                        .hotseat_draft
                        .active_slot
                        .min(self.hotseat_draft.player_count.saturating_sub(1));
                    let cur = self.hotseat_draft.car_indices[slot] % n_cars;
                    let step = if code == KeyCode::BracketLeft {
                        n_cars - 1
                    } else {
                        1
                    };
                    let mut picked = None;
                    for off in 1..=n_cars {
                        let cand = (cur + off * step) % n_cars;
                        if self.hotseat_draft.can_assign_car(slot, cand)
                            && self.hotseat_draft.assign_car(slot, cand)
                        {
                            picked = Some(cand);
                            break;
                        }
                    }
                    if let Some(ci) = picked {
                        if let Some(hs) = self.active_hotseat.as_mut() {
                            for (i, drv) in hs.drivers.iter_mut().enumerate() {
                                if i < 4 {
                                    drv.car_index = Some(self.hotseat_draft.car_indices[i] % n_cars);
                                }
                            }
                        }
                        let car_name = self.catalog.cars[ci].display_name.to_uppercase();
                        self.status_message = Some(format!(
                            "HOTSEAT P{} CAR: {car_name} (MAX 2 DRIVERS/CAR)",
                            slot + 1
                        ));
                    } else {
                        self.status_message = Some(
                            "NO OTHER CAR AVAILABLE UNDER MAX-2-DRIVERS/CAR RULE".to_string(),
                        );
                    }
                }
                KeyCode::Enter | KeyCode::Space => {
                    let round_done = self
                        .active_hotseat
                        .as_ref()
                        .is_some_and(|hs| hs.round_complete);
                    if round_done {
                        self.active_hotseat = None;
                        self.active_run_mode = ActiveRunMode::SingleStage;
                        self.clear_active_run_attempt();
                        self.status_message = Some("HOTSEAT / RBC SESSION COMPLETE".to_string());
                        return MenuCommand::None;
                    }
                    let (stage_spec, condition, driver_car_idx) = {
                        let hs = self.active_hotseat.as_ref().unwrap();
                        (
                            hs.stage_spec.clone(),
                            hs.condition.clone(),
                            hs.drivers
                                .get(hs.active_driver_idx)
                                .and_then(|d| d.car_index),
                        )
                    };
                    let chosen_car = driver_car_idx
                        .and_then(|ci| self.catalog.cars.get(ci))
                        .or_else(|| self.current_car())
                        .cloned();
                    if let Some(car) = chosen_car {
                        let setup_override = self.garage_setup_override_for(
                            &car.sgc_rel_path,
                            &stage_spec,
                            &condition,
                        );
                        self.prepare_launch_mode(ActiveRunMode::Hotseat);
                        self.open = false;
                        return MenuCommand::LaunchDrive {
                            stage_spec,
                            car_sgc: car.sgc_rel_path,
                            condition,
                            wet_water_override: None,
                            countdown: self.countdown_enabled,
                            ghost_replay: None,
                            ghost_recording: None,
                            setup_override,
                            initial_damage: None,
                            initial_wear: None,
                        };
                    }
                    self.status_message = Some("NO CARS AVAILABLE".to_string());
                }
                _ => {}
            }
            return MenuCommand::None;
        }

        let active_profile = self.active_profile_name().to_string();

        // If a Service Park session owned by the active profile is open, operate on the repair checklist!
        if let Some(camp) = self.active_campaign.as_mut()
            && camp.player_name == active_profile
            && let Some(sp) = camp.active_service_park.as_mut()
        {
            // Retail `RBR!0x005c5920` (`A6-O3-6`): `0..N` = repairable parts (Enter toggles part),
            // `N` = Manager Advice (`SP_MANADV`), `N + 1` = Confirm (`START REPAIRS` / `CONTINUE`).
            let has_action_rows = !sp.items.is_empty() && !sp.repair_in_progress;
            let advice_row_idx = sp.items.len();
            let confirm_row_idx = sp.items.len() + 1;
            let row_count = if has_action_rows {
                sp.items.len() + 2
            } else {
                sp.items.len()
            };
            match code {
                KeyCode::ArrowUp | KeyCode::KeyW => {
                    self.selected_service_item = self.selected_service_item.saturating_sub(1);
                }
                KeyCode::ArrowDown | KeyCode::KeyS => {
                    if row_count > 0 {
                        self.selected_service_item =
                            (self.selected_service_item + 1).min(row_count - 1);
                    }
                }
                KeyCode::KeyM => {
                    if !sp.repair_in_progress {
                        let chosen = sp.apply_mechanics_advice();
                        let used_min = sp.selected_repair_time_s() / 60.0;
                        self.status_message = Some(format!(
                            "MANAGER ADVICE: {chosen} PART(S) QUEUED ({used_min:.1} MIN)"
                        ));
                    }
                }
                KeyCode::Space | KeyCode::ArrowLeft | KeyCode::ArrowRight => {
                    if !sp.repair_in_progress {
                        if has_action_rows && self.selected_service_item == advice_row_idx {
                            let chosen = sp.apply_mechanics_advice();
                            let used_min = sp.selected_repair_time_s() / 60.0;
                            self.status_message = Some(format!(
                                "MANAGER ADVICE: {chosen} PART(S) QUEUED ({used_min:.1} MIN)"
                            ));
                        } else if self.selected_service_item < sp.items.len() {
                            sp.toggle_item(self.selected_service_item);
                        }
                    }
                }
                KeyCode::Enter => {
                    if sp.repair_in_progress {
                        // Retail `CServiceParkTimerUI` fast-forward (`0x005c5920` + `0x005b11c0`)
                        // immediately completes queued work and exits Service Park.
                        sp.fast_forward();
                        let pen = camp.commit_service_park();
                        let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                        if self.retail_fe.enabled {
                            if self.retail_fe.current_page()
                                == crate::retail_frontend::RetailPageId::ServiceParkRepair
                            {
                                self.retail_fe.pop_page();
                            }
                            let cur = self.retail_fe.current_page();
                            crate::retail_frontend::sync_page_cursor(self, cur);
                        }
                        self.status_message = Some(if pen > 0.0 {
                            format!("REPAIRS COMPLETE! OVERTIME PENALTY: +{pen:.0}S")
                        } else {
                            "ALL REPAIRS FINISHED WITHIN SERVICE WINDOW!".to_string()
                        });
                    } else if has_action_rows && self.selected_service_item < advice_row_idx {
                        // Retail `RBR!0x005c5920` (`A6-O3-6`): Enter on a part row toggles that part.
                        sp.toggle_item(self.selected_service_item);
                    } else if has_action_rows && self.selected_service_item == advice_row_idx {
                        let chosen = sp.apply_mechanics_advice();
                        let used_min = sp.selected_repair_time_s() / 60.0;
                        self.status_message = Some(format!(
                            "MANAGER ADVICE: {chosen} PART(S) QUEUED ({used_min:.1} MIN)"
                        ));
                    } else if !has_action_rows || self.selected_service_item >= confirm_row_idx {
                        if sp.items.iter().any(|it| it.selected) {
                            // Retail `SP_REPAIR` (`0x005c5a7b` + `0x005afe30`): launch live 30x repair.
                            sp.start_repairs();
                            self.selected_service_item =
                                self.selected_service_item.min(sp.items.len().saturating_sub(1));
                            self.status_message = Some(
                                "REPAIRS IN PROGRESS (30X) - PRESS [ENTER] TO FAST-FORWARD"
                                    .to_string(),
                            );
                        } else {
                            // Zero-order confirm (`0x005c5a59` -> `0x005c5530`): commit immediately.
                            let pen = camp.commit_service_park();
                            let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                            if self.retail_fe.enabled {
                                if self.retail_fe.current_page()
                                    == crate::retail_frontend::RetailPageId::ServiceParkRepair
                                {
                                    self.retail_fe.pop_page();
                                }
                                let cur = self.retail_fe.current_page();
                                crate::retail_frontend::sync_page_cursor(self, cur);
                            }
                            self.status_message = Some(if pen > 0.0 {
                                format!("REPAIRS COMPLETE! OVERTIME PENALTY: +{pen:.0}S")
                            } else {
                                "ALL REPAIRS FINISHED WITHIN SERVICE WINDOW!".to_string()
                            });
                        }
                    }
                }
                _ => {}
            }
            return MenuCommand::None;
        }

        let campaign_visible = self.campaign_visible_for_active_profile();

        // Otherwise browse Championship rallies or launch current campaign / Hotseat / RBC!
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                if !campaign_visible {
                    self.selected_rally_idx = self.selected_rally_idx.saturating_sub(1);
                }
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                if !campaign_visible && !self.season.rallies.is_empty() {
                    self.selected_rally_idx =
                        (self.selected_rally_idx + 1).min(self.season.rallies.len() - 1);
                }
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                if !campaign_visible {
                    self.season_tier = if self.season_tier <= 1 { 3 } else { self.season_tier - 1 };
                }
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                if !campaign_visible {
                    self.season_tier = if self.season_tier >= 3 { 1 } else { self.season_tier + 1 };
                }
            }
            KeyCode::KeyT if !campaign_visible => {
                self.cycle_ai_theme(1);
            }
            KeyCode::KeyY if !campaign_visible => {
                self.cycle_ai_theme(-1);
            }
            KeyCode::Minus | KeyCode::Comma if !campaign_visible => {
                self.adjust_ai_difficulty(-1);
            }
            KeyCode::Equal | KeyCode::Period if !campaign_visible => {
                self.adjust_ai_difficulty(1);
            }
            KeyCode::KeyH if !campaign_visible => {
                if let Some(st) = self.current_stage().cloned() {
                    self.record_stage_sidecar_expectation(&st.spec);
                    let p1 = self.active_profile_name().to_string();
                    self.hotseat_draft.set_player_name(0, &p1);
                    if self.hotseat_draft.player_names[1] == "PLAYER 2"
                        && let Some(p2) = self.profiles.iter().find(|p| p.name != p1)
                    {
                        self.hotseat_draft.set_player_name(1, &p2.name);
                    }
                    let count = self.hotseat_draft.player_count;
                    let n_cars = self.catalog.cars.len().max(1);
                    let default_car = self.selected_car.min(n_cars - 1);
                    let alt_car = (default_car + 1) % n_cars;
                    // Default P1/P2 to currently selected car and P3/P4 to next car (respects <=2/car).
                    self.hotseat_draft.car_indices = [default_car, default_car, alt_car, alt_car];
                    self.hotseat_draft.active_slot = 0;
                    let names = self.hotseat_draft.active_driver_names();
                    let cars = self.hotseat_draft.car_indices[..count].to_vec();
                    self.hotseat_weather_choice = match self.condition_idx {
                        0 => rbr_gameplay::QuickWeatherSelection::Nice,
                        2 => rbr_gameplay::QuickWeatherSelection::Bad,
                        _ => rbr_gameplay::QuickWeatherSelection::Random,
                    };
                    self.active_hotseat = Some(HotseatSession::new_hotseat_with_cars(
                        st.spec,
                        st.display_name,
                        self.current_condition().to_string(),
                        names,
                        &cars,
                    ));
                    self.status_message = Some(format!(
                        "{count}-PLAYER HOTSEAT READY - [L/R] PLAYERS  [C] CAR  [ENTER] START"
                    ));
                }
            }
            KeyCode::KeyB if !campaign_visible => {
                if let Some(st) = self.current_stage().cloned() {
                    self.record_stage_sidecar_expectation(&st.spec);
                    let stage_id = parse_track_id_from_spec(&st.spec);
                    let rbc_target = self
                        .rbc_times
                        .get(stage_id)
                        .or_else(|| self.par_times.get(stage_id))
                        .map_or(185.0, |t| t.finish_s);
                    let p1 = self.active_profile_name().to_string();
                    self.active_hotseat = Some(HotseatSession::new_rbc(
                        st.spec,
                        st.display_name,
                        self.current_condition().to_string(),
                        p1,
                        rbc_target,
                    ));
                    self.status_message = Some(format!(
                        "RICHARD BURNS CHALLENGE: BEAT {} - PRESS [ENTER]",
                        format_stage_time(rbc_target)
                    ));
                }
            }
            KeyCode::KeyN | KeyCode::Backspace => {
                self.active_campaign = None;
                self.pending_launch_campaign = None;
                self.retail_fe.clear_selected_tyre_compound();
                self.active_run_mode = ActiveRunMode::SingleStage;
                self.clear_active_run_attempt();
                self.status_message = Some("SELECT A CHAMPIONSHIP RALLY TO BEGIN".to_string());
            }
            KeyCode::Enter | KeyCode::Space => {
                let player_name = active_profile;
                // Do not let another profile silently discard or commit someone else's unfinished
                // Championship / Service Park rally (finished rallies still support Section 4's
                // clean next-rally handoff with 0 carried points!).
                if let Some(owner) = self
                    .active_campaign
                    .as_ref()
                    .filter(|c| !c.rally_finished && c.player_name != player_name)
                    .map(|c| c.player_name.clone())
                {
                    self.status_message = Some(format!(
                        "UNFINISHED RALLY BELONGS TO {} - SWITCH PROFILE OR PRESS [N]",
                        owner.to_ascii_uppercase()
                    ));
                    return MenuCommand::None;
                }
                let Some(car) = self.current_car().cloned() else {
                    self.status_message = Some("NO CARS AVAILABLE".to_string());
                    return MenuCommand::None;
                };
                let mut staged: Option<(usize, RallyCampaign)> = None;
                let mut fresh_season_launch = false;
                let continue_existing = self
                    .active_campaign
                    .as_ref()
                    .is_some_and(|c| !c.rally_finished && c.player_name == player_name);
                if !continue_existing {
                    let (target_idx, carried_points) = if let Some(prev) =
                        self.active_campaign.as_ref()
                        && prev.rally_finished
                    {
                        // Advance to next rally in the 6-rally Championship season, carrying over
                        // accumulated points only across same-season rallies owned by the same
                        // driver profile; switching profiles or wrapping back to rally 0 begins a
                        // fresh season at 0 points.
                        let total_rallies = self.season.rallies.len().max(1);
                        let next_idx = (prev.rally_index + 1) % total_rallies;
                        let pts = (next_idx > 0
                            && prev.season_tier == self.season_tier
                            && prev.player_name == player_name
                            && prev.ai_theme_id.eq_ignore_ascii_case(self.selected_ai_theme_id()))
                            .then(|| prev.championship_points.clone());
                        (next_idx, pts)
                    } else {
                        (self.selected_rally_idx, None)
                    };
                    fresh_season_launch = carried_points.is_none();
                    if let Some(camp) = RallyCampaign::from_season_index(
                        &self.season,
                        target_idx,
                        self.season_tier,
                        &self.catalog,
                        &self.par_times,
                        self.ai_roster.clone(),
                        &player_name,
                    ) {
                        let pack = self.active_ai_theme();
                        let theme_ratio = self.ai_theme_catalog.pace_ratio_for(
                            &pack.id,
                            self.ai_difficulty_level,
                            &self.times_ini_fallback,
                        );
                        let camp = camp
                            .with_ai_theme(
                                pack.id.clone(),
                                pack.display_name.clone(),
                                self.ai_difficulty_level,
                                self.ai_config.clone(),
                            )
                            .with_synthesized_par_pace_ratio(theme_ratio);
                        let camp = match carried_points.as_ref() {
                            Some(pts) => camp.with_prior_championship_points(pts),
                            None => camp,
                        };
                        for st in &camp.itinerary {
                            self.record_stage_sidecar_expectation(&st.stage_spec);
                        }
                        staged = Some((target_idx, camp));
                    }
                }
                let launch_camp = staged
                    .as_ref()
                    .map(|(_, c)| c)
                    .or_else(|| {
                        continue_existing
                            .then_some(self.active_campaign.as_ref())
                            .flatten()
                    });
                if let Some(camp) = launch_camp
                    && let Some(st) = camp.current_stage().cloned()
                {
                    let damage = camp.persistent_damage;
                    let wear = camp.persistent_wear();
                    let car_sgc = car.sgc_rel_path;
                    let setup_override = self.garage_setup_override_for(
                        &car_sgc,
                        &st.stage_spec,
                        &st.condition,
                    );
                    self.prepare_launch_mode(ActiveRunMode::RallyCampaign);
                    self.pending_launch_campaign = staged;
                    self.pending_launch_fresh_season = fresh_season_launch;
                    self.open = false;
                    return MenuCommand::LaunchDrive {
                        stage_spec: st.stage_spec,
                        car_sgc,
                        condition: st.condition,
                        wet_water_override: None,
                        countdown: self.countdown_enabled,
                        ghost_replay: None,
                        ghost_recording: None,
                        setup_override,
                        initial_damage: Some(Box::new(damage)),
                        initial_wear: Some(wear),
                    };
                }
                self.status_message = Some("NO SEASON.DAT RALLIES AVAILABLE".to_string());
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_school_key(&mut self, code: KeyCode) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                let next = self.selected_lesson.saturating_sub(1);
                if next != self.selected_lesson {
                    self.selected_lesson = next;
                    self.selected_school_briefing_page = 0;
                    self.pending_school_intro_vo = Some(self.selected_lesson);
                }
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                if !self.school.lessons.is_empty() {
                    let next = (self.selected_lesson + 1).min(self.school.lessons.len() - 1);
                    if next != self.selected_lesson {
                        self.selected_lesson = next;
                        self.selected_school_briefing_page = 0;
                        self.pending_school_intro_vo = Some(self.selected_lesson);
                    }
                }
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                self.selected_school_briefing_page =
                    self.selected_school_briefing_page.saturating_sub(1);
            }
            KeyCode::ArrowRight => {
                if let Some(l) = self.school.lessons.get(self.selected_lesson)
                    && !l.briefing_pages.is_empty()
                {
                    self.selected_school_briefing_page =
                        (self.selected_school_briefing_page + 1).min(l.briefing_pages.len() - 1);
                }
            }
            KeyCode::KeyI => {
                self.pending_school_intro_vo = Some(self.selected_lesson);
            }
            KeyCode::KeyG => {
                self.ghost_enabled = !self.ghost_enabled;
            }
            KeyCode::KeyD => {
                let Some(lesson) = self.school.lessons.get(self.selected_lesson).cloned() else {
                    return MenuCommand::None;
                };
                if !lesson.has_demo_arp() {
                    self.status_message =
                        Some(format!("NO .ARP INSTRUCTOR DEMO FOR {}", lesson.code));
                    return MenuCommand::None;
                }
                let stage_spec = self.stage_spec_for_id(lesson.stage_id);
                if let Some(rec) = lesson.load_demo_arp_recording(&self.game_root, &stage_spec) {
                    self.status_message = None;
                    self.pending_stop_school_vo = true;
                    self.open = false;
                    return MenuCommand::LaunchReplayRecording {
                        recording: Box::new(rec),
                        label: format!("SCHOOL DEMO {} - {}", lesson.code, lesson.title),
                    };
                }
                self.status_message =
                    Some(format!("FAILED TO LOAD {} .ARP DEMO", lesson.code));
            }
            KeyCode::Enter | KeyCode::Space => {
                let Some(lesson) = self.school.lessons.get(self.selected_lesson).cloned() else {
                    return MenuCommand::None;
                };
                let Some(car) = self.current_car().cloned() else {
                    self.status_message = Some("NO CARS AVAILABLE".to_string());
                    return MenuCommand::None;
                };
                self.pending_stop_school_vo = true;
                let stage_spec = self.stage_spec_for_id(lesson.stage_id);
                // Load authentic `Physics/school/*.lsp` setup from `physics.rbz`!
                let setup_override = read_rbz_entry(
                    &self.game_root.join("physics.rbz"),
                    &lesson.school_setup_entry,
                )
                .ok()
                .and_then(|b| LspDocument::parse_bytes(&b).ok())
                .and_then(|d| CarSetupDoc::from_lsp(&d, &lesson.code).ok())
                .map(|doc| LaunchSetupOverride::Authored(Box::new(doc)));

                // Load authentic instructor `.gho` (or `.arp` demo fallback, e.g. `B6` `rse5.arp`)
                // ghost from `ghosts.rbz` when Ghost is enabled! Uses `"car-slot-{}"` so
                // `resolve_ghost_car_and_tyre` renders the recorded car slot rather than leaking
                // the player's Tab 1 car selection (`S6-SOAK-2`).
                let ghost_recording = if self.ghost_enabled {
                    lesson
                        .load_instructor_ghost_recording(&self.game_root, &stage_spec)
                        .map(Box::new)
                } else {
                    None
                };

                self.prepare_launch_mode(ActiveRunMode::RallySchool {
                    lesson_idx: self.selected_lesson,
                });
                self.open = false;
                return MenuCommand::LaunchDrive {
                    stage_spec,
                    car_sgc: car.sgc_rel_path,
                    condition: "dry".to_string(),
                    wet_water_override: None,
                    // Exact `RBR!0x00566240`, `0x00578e08..0x00578e16` (`A4-O2-3`): Rally School skips countdown.
                    countdown: false,
                    ghost_replay: None,
                    ghost_recording,
                    setup_override,
                    initial_damage: None,
                    initial_wear: None,
                };
            }
            _ => {}
        }
        MenuCommand::None
    }

    pub(crate) fn is_garage_ui_only_row(&self, row: usize) -> bool {
        matches!(
            (self.garage_sub_page, row),
            (GarageSubPage::Springs, 11 | 12)
                | (GarageSubPage::Dampers, 19 | 20)
                | (GarageSubPage::Geometry, 7 | 8)
                | (GarageSubPage::DiffMaps, 0 | 1)
                | (GarageSubPage::BrakesTyresGears, 7)
        )
    }

    fn handle_garage_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        let garage_rows = self.garage_row_count();
        self.selected_setup_row = self.selected_setup_row.min(garage_rows.saturating_sub(1));
        let rally_school_locked = matches!(self.active_run_mode, ActiveRunMode::RallySchool { .. });
        match code {
            KeyCode::KeyQ => {
                self.garage_sub_page = self.garage_sub_page.prev();
                self.selected_setup_row = 0;
                self.hovered_row = None;
            }
            KeyCode::KeyE => {
                self.garage_sub_page = self.garage_sub_page.next();
                self.selected_setup_row = 0;
                self.hovered_row = None;
            }
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_setup_row = self.selected_setup_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_setup_row =
                    (self.selected_setup_row + 1).min(garage_rows.saturating_sub(1));
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                if rally_school_locked && !self.is_garage_ui_only_row(self.selected_setup_row) {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                if self.setup_identity.is_some()
                    && self.nudge_setup_row(self.selected_setup_row, -1)
                        == GarageNudgeOutcome::PhysicsChanged
                {
                    self.retail_fe.garage_dirty = true;
                    self.sync_setup_preview_cfg();
                    return MenuCommand::ApplyLiveSetup {
                        setup: Box::new(self.setup_doc.clone()),
                    };
                }
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                if rally_school_locked && !self.is_garage_ui_only_row(self.selected_setup_row) {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                if self.setup_identity.is_some()
                    && self.nudge_setup_row(self.selected_setup_row, 1)
                        == GarageNudgeOutcome::PhysicsChanged
                {
                    self.retail_fe.garage_dirty = true;
                    self.sync_setup_preview_cfg();
                    return MenuCommand::ApplyLiveSetup {
                        setup: Box::new(self.setup_doc.clone()),
                    };
                }
            }
            KeyCode::PageUp => {
                if rally_school_locked && !self.is_garage_ui_only_row(self.selected_setup_row) {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                if self.setup_identity.is_some()
                    && self.nudge_setup_row(self.selected_setup_row, -5)
                        == GarageNudgeOutcome::PhysicsChanged
                {
                    self.retail_fe.garage_dirty = true;
                    self.sync_setup_preview_cfg();
                    return MenuCommand::ApplyLiveSetup {
                        setup: Box::new(self.setup_doc.clone()),
                    };
                }
            }
            KeyCode::PageDown => {
                if rally_school_locked && !self.is_garage_ui_only_row(self.selected_setup_row) {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                if self.setup_identity.is_some()
                    && self.nudge_setup_row(self.selected_setup_row, 5)
                        == GarageNudgeOutcome::PhysicsChanged
                {
                    self.retail_fe.garage_dirty = true;
                    self.sync_setup_preview_cfg();
                    return MenuCommand::ApplyLiveSetup {
                        setup: Box::new(self.setup_doc.clone()),
                    };
                }
            }
            KeyCode::KeyF => {
                if self.save_current_garage_setup() {
                    self.retail_fe.garage_dirty = false;
                }
            }
            KeyCode::KeyL => {
                if rally_school_locked {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                let vfs_opt = RbrVfs::open_game_root(&self.game_root).ok();
                let stage_spec = self.current_stage().map(|s| s.spec.clone());
                let (key, surf) = match self.current_selection_setup_key_strict(vfs_opt.as_ref()) {
                    SelectionSurfaceKey::Resolved(key, surf) => (key, surf),
                    SelectionSurfaceKey::SurfaceUnavailable => {
                        self.selected_stage_surface_cache = Some((
                            stage_spec,
                            self.condition_idx,
                            CachedStageSurface::Unavailable,
                        ));
                        self.status_message =
                            Some("LOAD FAILED: STAGE SURFACE UNAVAILABLE".to_string());
                        return MenuCommand::None;
                    }
                    SelectionSurfaceKey::NoCar => {
                        self.status_message =
                            Some("LOAD FAILED: NO CAR SELECTED".to_string());
                        return MenuCommand::None;
                    }
                };
                self.selected_stage_surface_cache = Some((
                    stage_spec.clone(),
                    self.condition_idx,
                    CachedStageSurface::Resolved(surf),
                ));
                let path = self.saved_setup_path_for_surface(surf);
                match CarSetupDoc::load_from_file(&path) {
                    Ok(mut loaded) => {
                        let surf_enum = match surf {
                            "tarmac" => StageSurface::Tarmac,
                            "snow" => StageSurface::Snow,
                            _ => StageSurface::Gravel,
                        };
                        if let Some(car) = self.current_car().cloned()
                            && let Some(vfs) = vfs_opt.as_ref()
                            && let Ok((pack_name, src)) = resolve_physics_for_car(
                                &self.game_root,
                                Some(&car.sgc_rel_path),
                                None,
                            )
                            && let Ok(mut cfg) =
                                CarPhysicsConfig::load(vfs, &pack_name, &src, surf_enum)
                            && let Some(identity) = cfg.identity.clone()
                        {
                            let loaded_name = loaded.name.clone();
                            let loaded_tyre_idx = loaded.tyre_compound_idx;
                            cfg.apply_setup(&loaded);
                            loaded = cfg.extract_setup();
                            loaded.name = loaded_name;
                            loaded.tyre_compound_idx = loaded_tyre_idx;

                            // Atomically publish materialized setup, selection key, surface, and
                            // exact 4-file backing identity (never falling back across surfaces).
                            self.setup_car_key = key;
                            self.setup_pack_name = pack_name;
                            self.setup_identity = Some(identity);
                            self.setup_selection_context = Some((
                                car.folder_name,
                                car.sgc_rel_path,
                                stage_spec,
                                self.condition_idx,
                            ));
                            self.setup_surface = surf.to_string();
                            self.setup_ranges = cfg.setup_ranges.clone();
                            self.setup_bumpstop_supported = cfg.supports_ngp_bumpstop_overrides();
                            self.setup_front_bumpstop_fallback = (
                                cfg.wheels[0].bumpstop_stiffness,
                                cfg.wheels[0].bumpstop_damping,
                                cfg.wheels[0].bumpstop_damping
                                    * cfg.wheels[0].bumpstop_rebound_scale,
                            );
                            self.setup_rear_bumpstop_fallback = (
                                cfg.wheels[2].bumpstop_stiffness,
                                cfg.wheels[2].bumpstop_damping,
                                cfg.wheels[2].bumpstop_damping
                                    * cfg.wheels[2].bumpstop_rebound_scale,
                            );
                            self.setup_stock_fwd_slot2 = !cfg.setup_ranges.has_ngp_options
                                && cfg.setup_ranges.drive_features_ngp == 0
                                && cfg.drive.drivetrain == DrivetrainType::Fwd;
                            self.setup_doc = loaded;
                            self.setup_preview_cfg = Some(cfg);
                            self.retail_fe.garage_dirty = false;
                            self.status_message = Some(format!("LOADED SETUP: {}", path.display()));
                            return MenuCommand::ApplyLiveSetup {
                                setup: Box::new(self.setup_doc.clone()),
                            };
                        }
                        self.status_message = Some(format!(
                            "LOAD FAILED: COULD NOT RESOLVE CAR PHYSICS FOR {}",
                            path.display()
                        ));
                    }
                    Err(_) => {
                        self.status_message =
                            Some(format!("NO SAVED SETUP AT {}", path.display()));
                    }
                }
            }
            KeyCode::KeyR => {
                if rally_school_locked {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                self.setup_car_key.clear();
                self.setup_selection_context = None;
                self.selected_stage_surface_cache = None;
                if self.reload_setup_for_selected_car() {
                    self.retail_fe.garage_dirty = false;
                    self.status_message = Some("RESET TO CAR DEFAULT D_*.LSP SETUP".to_string());
                    return MenuCommand::ApplyLiveSetup {
                        setup: Box::new(self.setup_doc.clone()),
                    };
                }
                self.status_message =
                    Some("RESET FAILED: COULD NOT LOAD CAR DEFAULT SETUP".to_string());
            }
            KeyCode::Delete | KeyCode::Backspace => {
                if rally_school_locked {
                    self.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return MenuCommand::None;
                }
                let vfs_opt = RbrVfs::open_game_root(&self.game_root).ok();
                let stage_spec = self.current_stage().map(|s| s.spec.clone());
                match self.current_selection_setup_key_strict(vfs_opt.as_ref()) {
                    SelectionSurfaceKey::Resolved(_key, surf) => {
                        self.selected_stage_surface_cache = Some((
                            stage_spec,
                            self.condition_idx,
                            CachedStageSurface::Resolved(surf),
                        ));
                        let path = self.saved_setup_path_for_surface(surf);
                        if path.is_file() {
                            match fs::remove_file(&path) {
                                Ok(()) => {
                                    self.status_message = Some(format!(
                                        "DELETED SETUP {}: {}",
                                        self.setup_slot_label(),
                                        path.display()
                                    ));
                                }
                                Err(e) => {
                                    self.status_message = Some(format!("DELETE FAILED: {e}"));
                                }
                            }
                        } else {
                            self.status_message = Some(format!(
                                "NO SAVED SETUP AT {} TO DELETE",
                                self.setup_slot_label()
                            ));
                        }
                    }
                    SelectionSurfaceKey::SurfaceUnavailable => {
                        self.selected_stage_surface_cache = Some((
                            stage_spec,
                            self.condition_idx,
                            CachedStageSurface::Unavailable,
                        ));
                        self.status_message =
                            Some("DELETE REFUSED: STAGE SURFACE UNAVAILABLE".to_string());
                    }
                    SelectionSurfaceKey::NoCar => {
                        self.status_message =
                            Some("DELETE REFUSED: NO CAR SELECTED".to_string());
                    }
                }
            }
            KeyCode::Minus | KeyCode::Comma => {
                self.setup_slot = if self.setup_slot == 0 {
                    127
                } else {
                    self.setup_slot - 1
                };
                self.status_message = Some(format!(
                    "SETUP SLOT: {} ([F] SAVE / [L] LOAD)",
                    self.setup_slot_label()
                ));
            }
            KeyCode::Equal | KeyCode::Period => {
                self.setup_slot = (self.setup_slot + 1) % 128;
                self.status_message = Some(format!(
                    "SETUP SLOT: {} ([F] SAVE / [L] LOAD)",
                    self.setup_slot_label()
                ));
            }
            KeyCode::Enter => {
                if can_resume {
                    self.open = false;
                    return MenuCommand::CloseResume;
                }
                self.status_message =
                    Some("NO ACTIVE STAGE - SELECT A STAGE ON [1] STAGE TO DRIVE".to_string());
                return MenuCommand::None;
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn nudge_corner_f32(
        &mut self,
        left: usize,
        right: usize,
        delta: i32,
        range_of: fn(&rbr_formats::setup::CornerRanges) -> RangeSpec,
        val_of: fn(&rbr_formats::setup::CornerSetup) -> f32,
        set_val: fn(&mut rbr_formats::setup::CornerSetup, &mut rbr_formats::setup::CornerSetupPresence, f32),
    ) -> GarageNudgeOutcome {
        let src = if !self.setup_symmetry && self.setup_edit_right {
            right
        } else {
            left
        };
        let spec = range_of(&self.setup_ranges.corners[src]);
        if spec.is_locked() {
            return GarageNudgeOutcome::Unchanged;
        }
        let old = val_of(&self.setup_doc.corners[src]);
        let next = spec.step_retail(old, delta);
        if (next - old).abs() <= 1e-7 {
            return GarageNudgeOutcome::Unchanged;
        }
        if self.setup_symmetry {
            let v_l = range_of(&self.setup_ranges.corners[left]).clamp_bounds(next);
            let v_r = range_of(&self.setup_ranges.corners[right]).clamp_bounds(next);
            set_val(
                &mut self.setup_doc.corners[left],
                &mut self.setup_doc.present.corners[left],
                v_l,
            );
            set_val(
                &mut self.setup_doc.corners[right],
                &mut self.setup_doc.present.corners[right],
                v_r,
            );
        } else {
            set_val(
                &mut self.setup_doc.corners[src],
                &mut self.setup_doc.present.corners[src],
                next,
            );
        }
        GarageNudgeOutcome::PhysicsChanged
    }

    fn nudge_scalar_f32(spec: RangeSpec, field: &mut f32, present: &mut bool, delta: i32) -> GarageNudgeOutcome {
        if spec.is_locked() {
            return GarageNudgeOutcome::Unchanged;
        }
        let old = *field;
        let next = spec.step_retail(old, delta);
        if (next - old).abs() <= 1e-7 {
            return GarageNudgeOutcome::Unchanged;
        }
        *field = next;
        *present = true;
        GarageNudgeOutcome::PhysicsChanged
    }

    fn nudge_axle_bumpstop(&mut self, is_front: bool, field_idx: usize, delta: i32) -> GarageNudgeOutcome {
        if !self.setup_bumpstop_supported || !self.setup_ranges.has_bumpstop_settings() {
            return GarageNudgeOutcome::Unchanged;
        }
        let (rk, rcb, rcr, fb) = if is_front {
            (
                self.setup_ranges.bumpstop_stiffness_front,
                self.setup_ranges.bumpstop_damping_bump_front,
                self.setup_ranges.bumpstop_damping_rebound_front,
                self.setup_front_bumpstop_fallback,
            )
        } else {
            (
                self.setup_ranges.bumpstop_stiffness_rear,
                self.setup_ranges.bumpstop_damping_bump_rear,
                self.setup_ranges.bumpstop_damping_rebound_rear,
                self.setup_rear_bumpstop_fallback,
            )
        };
        let target_spec = match field_idx {
            0 => rk,
            1 => rcb,
            _ => rcr,
        };
        if target_spec.is_locked() {
            return GarageNudgeOutcome::Unchanged;
        }
        let (opt_k, opt_cb, opt_cr, file_invalid) = if is_front {
            (
                &mut self.setup_doc.bumpstop_stiffness_front_ngp,
                &mut self.setup_doc.bumpstop_damping_bump_front_ngp,
                &mut self.setup_doc.bumpstop_damping_rebound_front_ngp,
                &mut self.setup_doc.present.front_bumpstop_file_invalid,
            )
        } else {
            (
                &mut self.setup_doc.bumpstop_stiffness_rear_ngp,
                &mut self.setup_doc.bumpstop_damping_bump_rear_ngp,
                &mut self.setup_doc.bumpstop_damping_rebound_rear_ngp,
                &mut self.setup_doc.present.rear_bumpstop_file_invalid,
            )
        };
        let (cur_opt, fallback_v) = match field_idx {
            0 => (*opt_k, fb.0),
            1 => (*opt_cb, fb.1),
            _ => (*opt_cr, fb.2),
        };
        let cur = cur_opt.unwrap_or(fallback_v);
        let next = target_spec.step_retail(cur, delta);
        if cur_opt.is_some() && (next - cur).abs() <= 1e-7 {
            return GarageNudgeOutcome::Unchanged;
        }
        match field_idx {
            0 => *opt_k = Some(next),
            1 => *opt_cb = Some(next),
            _ => *opt_cr = Some(next),
        }
        if opt_k.is_none() {
            *opt_k = Some(fb.0.clamp(rk.min, rk.max));
        }
        if opt_cb.is_none() {
            *opt_cb = Some(fb.1.clamp(rcb.min, rcb.max));
        }
        if opt_cr.is_none() {
            *opt_cr = Some(fb.2.clamp(rcr.min, rcr.max));
        }
        *file_invalid = false;
        GarageNudgeOutcome::PhysicsChanged
    }

    fn nudge_hs_rebound(&mut self, is_front: bool, is_break: bool, delta: i32) -> GarageNudgeOutcome {
        if !self.setup_ranges.has_dampers_enhanced() {
            return GarageNudgeOutcome::Unchanged;
        }
        let corner_idx = if is_front { 0 } else { 2 };
        let spec_damp = self.setup_ranges.corners[corner_idx].damping_bump_high_speed;
        let spec_brk = self.setup_ranges.corners[corner_idx].bump_high_speed_break;
        let target_spec = if is_break { spec_brk } else { spec_damp };
        if target_spec.is_locked() {
            return GarageNudgeOutcome::Unchanged;
        }
        let safe_clamp_pos = |val: f32, spec: RangeSpec, min_floor: f32| -> f32 {
            let s_lo = spec.min.min(spec.max);
            let s_hi = spec.min.max(spec.max);
            let step_pos = if spec.step.is_finite() && spec.step > 0.0 {
                spec.step
            } else {
                min_floor
            };
            let hi = if s_hi.is_finite() && s_hi > 0.0 {
                s_hi
            } else {
                min_floor
            };
            let lo = s_lo.max(step_pos.min(hi)).min(hi);
            let base = if val.is_finite() { val } else { lo };
            base.clamp(lo, hi)
        };
        let fallback_damp = safe_clamp_pos(
            self.setup_doc.corners[corner_idx].damping_bump_high_speed,
            spec_damp,
            1.0,
        );
        let fallback_brk = safe_clamp_pos(
            self.setup_doc.corners[corner_idx].bump_high_speed_break,
            spec_brk,
            0.01,
        );
        let (opt_damp, opt_brk) = if is_front {
            (
                &mut self.setup_doc.high_speed_damping_rebound_front_ngp,
                &mut self.setup_doc.high_speed_break_rebound_front_ngp,
            )
        } else {
            (
                &mut self.setup_doc.high_speed_damping_rebound_rear_ngp,
                &mut self.setup_doc.high_speed_break_rebound_rear_ngp,
            )
        };
        let cur_opt = if is_break { *opt_brk } else { *opt_damp };
        // When HS rebound is OFF (`None` or `<= 0.0`), step directly from `0.0` (so `+1` reaches
        // `spec.step`, e.g. `0.01 m/s`, never jumping to Bump HS `0.31 m/s`), and do NOT wipe the
        // paired damping value when stepping threshold down to `0.00 m/s` (`OFF`).
        let cur = cur_opt.filter(|v| v.is_finite() && *v > 0.0).unwrap_or(0.0);
        if cur <= 0.0 && delta < 0 {
            return GarageNudgeOutcome::Unchanged;
        }
        let next = target_spec.step_retail(cur, delta);
        if cur_opt.is_some() && (next - cur).abs() <= 1e-7 {
            return GarageNudgeOutcome::Unchanged;
        }
        if is_break {
            *opt_brk = Some(next);
            if next > 0.0 && opt_damp.is_none_or(|v| !v.is_finite() || v <= 0.0) {
                *opt_damp = Some(fallback_damp);
            }
        } else {
            *opt_damp = Some(next);
            if next > 0.0 && opt_brk.is_none_or(|v| !v.is_finite() || v <= 0.0) {
                *opt_brk = Some(fallback_brk);
            }
        }
        GarageNudgeOutcome::PhysicsChanged
    }

    fn nudge_symmetry_or_side(&mut self, is_symmetry_row: bool) -> GarageNudgeOutcome {
        if is_symmetry_row {
            self.setup_symmetry = !self.setup_symmetry;
            GarageNudgeOutcome::UiOnly
        } else if !self.setup_symmetry {
            self.setup_edit_right = !self.setup_edit_right;
            GarageNudgeOutcome::UiOnly
        } else {
            GarageNudgeOutcome::Unchanged
        }
    }

    fn nudge_setup_row(&mut self, row: usize, delta: i32) -> GarageNudgeOutcome {
        match self.garage_sub_page {
            GarageSubPage::Springs => match row {
                0 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.spring_stiffness,
                    |c| c.spring_stiffness,
                    |c, p, v| {
                        c.spring_stiffness = v;
                        p.spring_stiffness = true;
                    },
                ),
                1 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.spring_stiffness,
                    |c| c.spring_stiffness,
                    |c, p, v| {
                        c.spring_stiffness = v;
                        p.spring_stiffness = true;
                    },
                ),
                2 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.spring_length,
                    |c| c.spring_length,
                    |c, p, v| {
                        c.spring_length = v;
                        p.spring_length = true;
                    },
                ),
                3 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.spring_length,
                    |c| c.spring_length,
                    |c, p, v| {
                        c.spring_length = v;
                        p.spring_length = true;
                    },
                ),
                4 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.helper_spring_length,
                    |c| c.helper_spring_length,
                    |c, p, v| {
                        c.helper_spring_length = v;
                        c.helper_spring_min_length = (v * 0.4).clamp(0.0, v);
                        p.helper_spring_length = true;
                        p.helper_spring_min_length = true;
                    },
                ),
                5 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.helper_spring_stiffness,
                    |c| c.helper_spring_stiffness,
                    |c, p, v| {
                        c.helper_spring_stiffness = v;
                        p.helper_spring_stiffness = true;
                    },
                ),
                6 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.helper_spring_length,
                    |c| c.helper_spring_length,
                    |c, p, v| {
                        c.helper_spring_length = v;
                        c.helper_spring_min_length = (v * 0.4).clamp(0.0, v);
                        p.helper_spring_length = true;
                        p.helper_spring_min_length = true;
                    },
                ),
                7 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.helper_spring_stiffness,
                    |c| c.helper_spring_stiffness,
                    |c, p, v| {
                        c.helper_spring_stiffness = v;
                        p.helper_spring_stiffness = true;
                    },
                ),
                8 => Self::nudge_scalar_f32(
                    self.setup_ranges.max_steering_lock,
                    &mut self.setup_doc.max_steering_lock,
                    &mut self.setup_doc.present.max_steering_lock,
                    delta,
                ),
                9 => Self::nudge_scalar_f32(
                    self.setup_ranges.front_roll_bar,
                    &mut self.setup_doc.front_roll_bar_stiffness,
                    &mut self.setup_doc.present.front_roll_bar_stiffness,
                    delta,
                ),
                10 => Self::nudge_scalar_f32(
                    self.setup_ranges.rear_roll_bar,
                    &mut self.setup_doc.rear_roll_bar_stiffness,
                    &mut self.setup_doc.present.rear_roll_bar_stiffness,
                    delta,
                ),
                11 => self.nudge_symmetry_or_side(true),
                12 => self.nudge_symmetry_or_side(false),
                13 => self.nudge_axle_bumpstop(true, 0, delta),
                _ => GarageNudgeOutcome::Unchanged,
            },
            GarageSubPage::Dampers => match row {
                0 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.damping_bump,
                    |c| c.damping_bump,
                    |c, p, v| {
                        c.damping_bump = v;
                        p.damping_bump = true;
                    },
                ),
                1 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.damping_rebound,
                    |c| c.damping_rebound,
                    |c, p, v| {
                        c.damping_rebound = v;
                        p.damping_rebound = true;
                    },
                ),
                2 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.damping_bump_high_speed,
                    |c| c.damping_bump_high_speed,
                    |c, p, v| {
                        c.damping_bump_high_speed = v;
                        p.damping_bump_high_speed = true;
                    },
                ),
                3 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.bump_high_speed_break,
                    |c| c.bump_high_speed_break,
                    |c, p, v| {
                        c.bump_high_speed_break = v;
                        p.bump_high_speed_break = true;
                    },
                ),
                4 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.damping_bump,
                    |c| c.damping_bump,
                    |c, p, v| {
                        c.damping_bump = v;
                        p.damping_bump = true;
                    },
                ),
                5 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.damping_rebound,
                    |c| c.damping_rebound,
                    |c, p, v| {
                        c.damping_rebound = v;
                        p.damping_rebound = true;
                    },
                ),
                6 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.damping_bump_high_speed,
                    |c| c.damping_bump_high_speed,
                    |c, p, v| {
                        c.damping_bump_high_speed = v;
                        p.damping_bump_high_speed = true;
                    },
                ),
                7 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.bump_high_speed_break,
                    |c| c.bump_high_speed_break,
                    |c, p, v| {
                        c.bump_high_speed_break = v;
                        p.bump_high_speed_break = true;
                    },
                ),
                8 => self.nudge_hs_rebound(true, false, delta),
                9 => self.nudge_hs_rebound(true, true, delta),
                10 => self.nudge_hs_rebound(false, false, delta),
                11 => self.nudge_hs_rebound(false, true, delta),
                12 => self.nudge_axle_bumpstop(true, 0, delta),
                13 => self.nudge_axle_bumpstop(true, 1, delta),
                14 => self.nudge_axle_bumpstop(true, 2, delta),
                15 => self.nudge_axle_bumpstop(false, 0, delta),
                16 => self.nudge_axle_bumpstop(false, 1, delta),
                17 => self.nudge_axle_bumpstop(false, 2, delta),
                18 => {
                    if !self.setup_ranges.has_progressive_bumpstops() {
                        return GarageNudgeOutcome::Unchanged;
                    }
                    self.setup_doc.engine_features_ngp ^= 1;
                    self.setup_doc.present.engine_features_ngp = true;
                    GarageNudgeOutcome::PhysicsChanged
                }
                19 => self.nudge_symmetry_or_side(true),
                20 => self.nudge_symmetry_or_side(false),
                _ => GarageNudgeOutcome::Unchanged,
            },
            GarageSubPage::Geometry => match row {
                0 => {
                    let src = self.active_front_corner();
                    let slots = self.setup_ranges.corners[src].top_mount_slots;
                    if slots <= 1 {
                        return GarageNudgeOutcome::Unchanged;
                    }
                    let max_slot = slots - 1;
                    let old = self.setup_doc.corners[src].top_mount_slot.min(max_slot);
                    let next = (old as i32 + delta).clamp(0, max_slot as i32) as u32;
                    if next == old {
                        return GarageNudgeOutcome::Unchanged;
                    }
                    if self.setup_symmetry {
                        let m0 = self.setup_ranges.corners[0].top_mount_slots.saturating_sub(1);
                        let m1 = self.setup_ranges.corners[1].top_mount_slots.saturating_sub(1);
                        self.setup_doc.corners[0].top_mount_slot = next.min(m0);
                        self.setup_doc.corners[1].top_mount_slot = next.min(m1);
                        self.setup_doc.present.corners[0].top_mount_slot = true;
                        self.setup_doc.present.corners[1].top_mount_slot = true;
                    } else {
                        self.setup_doc.corners[src].top_mount_slot = next;
                        self.setup_doc.present.corners[src].top_mount_slot = true;
                    }
                    GarageNudgeOutcome::PhysicsChanged
                }
                1 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.steering_rod_length,
                    |c| c.steering_rod_length,
                    |c, p, v| {
                        c.steering_rod_length = v;
                        p.steering_rod_length = true;
                    },
                ),
                2 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.strut_platform_height,
                    |c| c.strut_platform_height,
                    |c, p, v| {
                        c.strut_platform_height = v;
                        p.strut_platform_height = true;
                    },
                ),
                3 => self.nudge_corner_f32(
                    0,
                    1,
                    delta,
                    |r| r.wheel_axis_inclination,
                    |c| c.wheel_axis_inclination,
                    |c, p, v| {
                        c.wheel_axis_inclination = v;
                        p.wheel_axis_inclination = true;
                    },
                ),
                4 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.steering_rod_length,
                    |c| c.steering_rod_length,
                    |c, p, v| {
                        c.steering_rod_length = v;
                        p.steering_rod_length = true;
                    },
                ),
                5 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.strut_platform_height,
                    |c| c.strut_platform_height,
                    |c, p, v| {
                        c.strut_platform_height = v;
                        p.strut_platform_height = true;
                    },
                ),
                6 => self.nudge_corner_f32(
                    2,
                    3,
                    delta,
                    |r| r.wheel_axis_inclination,
                    |c| c.wheel_axis_inclination,
                    |c, p, v| {
                        c.wheel_axis_inclination = v;
                        p.wheel_axis_inclination = true;
                    },
                ),
                7 => self.nudge_symmetry_or_side(true),
                8 => self.nudge_symmetry_or_side(false),
                _ => GarageNudgeOutcome::Unchanged,
            },
            GarageSubPage::DiffTorque => match row {
                0 => Self::nudge_scalar_f32(
                    self.setup_ranges.center_diff_torque,
                    &mut self.setup_doc.center_diff_max_torque,
                    &mut self.setup_doc.present.center_diff_max_torque,
                    delta,
                ),
                1 => Self::nudge_scalar_f32(
                    self.setup_ranges.front_diff_torque,
                    &mut self.setup_doc.front_diff_max_torque,
                    &mut self.setup_doc.present.front_diff_max_torque,
                    delta,
                ),
                2 => Self::nudge_scalar_f32(
                    self.setup_ranges.rear_diff_torque,
                    &mut self.setup_doc.rear_diff_max_torque,
                    &mut self.setup_doc.present.rear_diff_max_torque,
                    delta,
                ),
                3 => Self::nudge_scalar_f32(
                    self.setup_ranges.center_diff_handbrake_release,
                    &mut self.setup_doc.center_diff_handbrake_release,
                    &mut self.setup_doc.present.center_diff_handbrake_release,
                    delta,
                ),
                4 => Self::nudge_scalar_f32(
                    self.setup_ranges.left_foot_brake_threshold,
                    &mut self.setup_doc.left_foot_brake_threshold,
                    &mut self.setup_doc.present.left_foot_brake_threshold,
                    delta,
                ),
                5 => Self::nudge_scalar_f32(
                    self.setup_ranges.handbrake_pct,
                    &mut self.setup_doc.handbrake_pct_ngp,
                    &mut self.setup_doc.present.handbrake_pct_ngp,
                    delta,
                ),
                _ => GarageNudgeOutcome::Unchanged,
            },
            GarageSubPage::DiffMaps => match row {
                0 => {
                    self.setup_diff_map_mode =
                        (self.setup_diff_map_mode as i32 + delta.signum()).rem_euclid(4) as usize;
                    GarageNudgeOutcome::UiOnly
                }
                1 => {
                    self.setup_diff_map_col =
                        (self.setup_diff_map_col as i32 + delta.signum()).rem_euclid(4) as usize;
                    GarageNudgeOutcome::UiOnly
                }
                2..=12 => {
                    let knot = row - 2;
                    if self.setup_doc.step_diff_map_cell(
                        &self.setup_ranges,
                        self.setup_diff_map_mode,
                        self.setup_diff_map_col,
                        knot,
                        delta,
                        self.setup_stock_fwd_slot2,
                    ) {
                        GarageNudgeOutcome::PhysicsChanged
                    } else {
                        GarageNudgeOutcome::Unchanged
                    }
                }
                _ => GarageNudgeOutcome::Unchanged,
            },
            GarageSubPage::BrakesTyresGears => match row {
                0 => Self::nudge_scalar_f32(
                    self.setup_ranges.front_brake_pressure,
                    &mut self.setup_doc.max_brake_pressure_front,
                    &mut self.setup_doc.present.max_brake_pressure_front,
                    delta,
                ),
                1 => Self::nudge_scalar_f32(
                    self.setup_ranges.rear_brake_pressure,
                    &mut self.setup_doc.max_brake_pressure_rear,
                    &mut self.setup_doc.present.max_brake_pressure_rear,
                    delta,
                ),
                // `CTyresPage` (`RBR!0x00549420` `ret 8`): all 4 corners ALWAYS edit independently!
                2..=5 => {
                    let corner = row - 2;
                    Self::nudge_scalar_f32(
                        self.setup_ranges.corners[corner].tyre_pressure,
                        &mut self.setup_doc.corners[corner].tyre_pressure_pa,
                        &mut self.setup_doc.present.corners[corner].tyre_pressure_pa,
                        delta,
                    )
                }
                6 => {
                    let (lo, hi) = self.setup_ranges.drop_gear_options;
                    if lo >= hi || hi == u32::MAX {
                        return GarageNudgeOutcome::Unchanged;
                    }
                    let old = self.setup_doc.drop_gear_id.clamp(lo, hi);
                    let next = (old as i64 + i64::from(delta.signum()))
                        .clamp(i64::from(lo), i64::from(hi)) as u32;
                    if next == old {
                        return GarageNudgeOutcome::Unchanged;
                    }
                    self.setup_doc.drop_gear_id = next;
                    self.setup_doc.present.drop_gear_id = true;
                    GarageNudgeOutcome::PhysicsChanged
                }
                7 => {
                    self.setup_slot =
                        (self.setup_slot as i32 + delta).rem_euclid(128) as usize;
                    self.status_message = Some(format!(
                        "SETUP SLOT: {} ([F] SAVE / [L] LOAD)",
                        self.setup_slot_label()
                    ));
                    GarageNudgeOutcome::UiOnly
                }
                _ => GarageNudgeOutcome::Unchanged,
            },
        }
    }

    fn unbind_hid_target(&mut self, target: HidCaptureTarget) -> MenuCommand {
        match target {
            HidCaptureTarget::Axis(kind) => {
                let b = self.sim_rig_config.axis_mut(kind);
                b.device = None;
                b.axis = None;
                b.cal.rest_baseline = 0.0;
                b.cal.combined_half = CombinedHalf::Full;
                b.cal.invert = false;
                self.status_message = Some(format!("CLEARED {} AXIS -> AUTO", kind.label()));
            }
            HidCaptureTarget::HShifterGate(slot) => {
                if slot < self.sim_rig_config.hshifter.gates.len() {
                    self.sim_rig_config.hshifter.gates[slot] = None;
                }
                let lbl = if slot == 0 {
                    "R".to_string()
                } else {
                    format!("{slot}")
                };
                self.status_message = Some(format!("UNBOUND H-SHIFTER GATE {lbl}"));
            }
            HidCaptureTarget::JoyToKey(action) => {
                self.sim_rig_config.joy_to_key.retain(|j| j.action != action);
                self.status_message = Some(format!("UNBOUND JOY: {}", action.label()));
            }
        }
        let _ = self.persist_controls_ini();
        self.apply_controls_cmd()
    }

    fn commit_telemetry_text_edit(&mut self, edit: TelemetryTextEdit) -> MenuCommand {
        let trimmed = edit.buffer.trim();
        match edit.field {
            TelemetryTextField::UdpHost => {
                if trimmed.eq_ignore_ascii_case("localhost") || trimmed.parse::<IpAddr>().is_ok() {
                    self.telemetry_config.udp_host = if trimmed.eq_ignore_ascii_case("localhost") {
                        "localhost".to_string()
                    } else {
                        trimmed.to_string()
                    };
                    self.telemetry_config = self.telemetry_config.sanitized();
                    let _ = self.persist_controls_ini();
                    self.status_message = Some(format!(
                        "UDP TARGET HOST: {}",
                        self.telemetry_config.udp_host
                    ));
                    return self.apply_controls_cmd();
                }
                self.status_message = Some(format!(
                    "INVALID UDP HOST '{}' (USE IPV4/IPV6 OR LOCALHOST)",
                    trimmed.to_uppercase()
                ));
                MenuCommand::None
            }
            TelemetryTextField::UdpPort => {
                if let Ok(port) = trimmed.parse::<u16>()
                    && port >= 1024
                {
                    self.telemetry_config.udp_port = port;
                    self.telemetry_config = self.telemetry_config.sanitized();
                    let _ = self.persist_controls_ini();
                    self.status_message = Some(format!("UDP TARGET PORT: {port}"));
                    return self.apply_controls_cmd();
                }
                self.status_message = Some(format!(
                    "INVALID UDP PORT '{}' (RANGE 1024..65535)",
                    trimmed.to_uppercase()
                ));
                MenuCommand::None
            }
        }
    }

    fn start_hid_capture(&mut self, target: HidCaptureTarget) {
        self.awaiting_hid_capture = Some(HidCaptureSession::new(target));
        let prompt = match target {
            HidCaptureTarget::Axis(_) => format!(
                "MOVE {} NOW (ESC CANCEL / BKSP UNBIND)",
                target.display_label()
            ),
            HidCaptureTarget::HShifterGate(_) | HidCaptureTarget::JoyToKey(_) => format!(
                "PRESS {} SWITCH (ESC CANCEL / BKSP UNBIND)",
                target.display_label()
            ),
        };
        self.status_message = Some(prompt);
    }

    fn handle_controls_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        // Sub-page switching (`[Q]` / `[E]`) works identically across all 3 Controls sub-pages.
        match code {
            KeyCode::KeyQ => {
                self.controls_sub_page = self.controls_sub_page.prev();
                self.hovered_row = None;
                return MenuCommand::None;
            }
            KeyCode::KeyE => {
                self.controls_sub_page = self.controls_sub_page.next();
                self.hovered_row = None;
                return MenuCommand::None;
            }
            _ => {}
        }
        match self.controls_sub_page {
            ControlsSubPage::GeneralAndKeys => self.handle_controls_general_key(code, can_resume),
            ControlsSubPage::SimRigAndAxes => self.handle_controls_simrig_key(code, can_resume),
            ControlsSubPage::Telemetry => self.handle_controls_telemetry_key(code, can_resume),
            ControlsSubPage::AudioAndHud => self.handle_controls_audio_hud_key(code, can_resume),
            ControlsSubPage::CameraFfbFilters => {
                self.handle_controls_camera_ffb_key(code, can_resume)
            }
            ControlsSubPage::DisplayPlugins => {
                self.handle_controls_display_plugins_key(code, can_resume)
            }
            ControlsSubPage::Credits => self.handle_controls_credits_key(code),
        }
    }

    fn handle_controls_credits_key(&mut self, code: KeyCode) -> MenuCommand {
        let count = self.credits_doc.as_ref().map_or(0, CreditsDocument::page_count);
        if count == 0 {
            return MenuCommand::None;
        }
        match code {
            KeyCode::ArrowDown | KeyCode::KeyS | KeyCode::ArrowRight | KeyCode::KeyD
            | KeyCode::Enter | KeyCode::Space | KeyCode::PageDown => {
                self.credits_page = (self.credits_page + 1) % count;
                self.credits_timer_s = 0.0;
            }
            KeyCode::ArrowUp | KeyCode::KeyW | KeyCode::ArrowLeft | KeyCode::KeyA
            | KeyCode::PageUp => {
                self.credits_page = (self.credits_page + count - 1) % count;
                self.credits_timer_s = 0.0;
            }
            KeyCode::KeyP => {
                self.credits_paused = !self.credits_paused;
            }
            KeyCode::KeyR | KeyCode::Home => {
                self.credits_page = 0;
                self.credits_timer_s = 0.0;
            }
            _ => {}
        }
        MenuCommand::None
    }

    /// Advances live menu animations: smooth rotating 3D `CPC_MenuMap3D` yaw and retail
    /// `CCreditsDaemon` `4.0 s` auto-paging (`rbr_sse_non4gb:0x0055ab90`) when Credits is open.
    pub fn tick_menu_animations(&mut self, dt_s: f32) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        let dt = dt_s.min(0.25);
        self.map3d_yaw_rad = (self.map3d_yaw_rad + dt * 0.45).rem_euclid(std::f32::consts::TAU);
        if self.retail_fe.enabled {
            self.retail_fe.tick(dt);
        }
        let on_credits = (self.retail_fe.enabled
            && self.retail_fe.current_page() == crate::retail_frontend::RetailPageId::Credits)
            || (self.active_tab == MenuTab::Controls
                && self.controls_sub_page == ControlsSubPage::Credits);
        if self.open
            && on_credits
            && !self.credits_paused
            && let Some(doc) = &self.credits_doc
            && doc.page_count() > 0
        {
            self.credits_timer_s += dt;
            if self.credits_timer_s > RETAIL_CREDITS_PAGE_DURATION_S {
                self.credits_page = (self.credits_page + 1) % doc.page_count();
                self.credits_timer_s = 0.0;
            }
        }
    }

    fn handle_controls_general_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        let control_rows = CONTROLS_ROW_COUNT;
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_control_row = self.selected_control_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_control_row = (self.selected_control_row + 1).min(control_rows - 1);
            }
            KeyCode::PageUp => {
                self.selected_control_row = self.selected_control_row.saturating_sub(8);
            }
            KeyCode::PageDown => {
                self.selected_control_row = (self.selected_control_row + 8).min(control_rows - 1);
            }
            KeyCode::Backspace | KeyCode::Delete => {
                if self.selected_control_row >= CONTROL_KEYBIND_ROW_START
                    && let Some(&act) =
                        BindAction::ALL.get(self.selected_control_row - CONTROL_KEYBIND_ROW_START)
                {
                    self.bindings.set(act, "");
                    let _ = self.bindings.save_ini(&self.saves_dir.join("keybindings.ini"));
                    self.status_message = Some(format!("UNBOUND {}", act.label()));
                    return self.apply_controls_cmd();
                }
            }
            KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::ArrowRight | KeyCode::KeyD => {
                let dir = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                    1.0f32
                } else {
                    -1.0f32
                };
                match self.selected_control_row {
                    0 => {
                        // Retail `RBR!0x0055f43a` (`A6-O4-3`): UI stepper steps by `0.2` over `[2.0, 10.0]`
                        // matching Filter Page 5 (`CAM_FFB_ROW_RISERATE`).
                        self.input_filter.steer_digital.rise_rate =
                            ((self.input_filter.steer_digital.rise_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                    1 => {
                        self.input_filter.steer_digital.fall_rate =
                            ((self.input_filter.steer_digital.fall_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                    2 => {
                        self.input_filter.steer_digital.max_speed_fade =
                            (self.input_filter.steer_digital.max_speed_fade + dir * 0.05)
                                .clamp(0.0, 0.85);
                    }
                    3 => {
                        self.input_filter.steer_stick.max_speed_fade =
                            (self.input_filter.steer_stick.max_speed_fade + dir * 0.05)
                                .clamp(0.0, 0.85);
                    }
                    4 => {
                        // Retail `RBR!0x00595de7` (`A6-O7-7`): FFB `STRENGTH` capped at `0.0..=1.0`.
                        self.ffb_settings.gain =
                            (self.ffb_settings.gain + dir * 0.05).clamp(0.0, 1.0);
                    }
                    5 => {
                        self.ffb_settings.sensitivity_tarmac_pct =
                            (self.ffb_settings.sensitivity_tarmac_pct + dir * 5.0)
                                .clamp(25.0, 1000.0);
                    }
                    6 => {
                        self.ffb_settings.sensitivity_gravel_pct =
                            (self.ffb_settings.sensitivity_gravel_pct + dir * 5.0)
                                .clamp(25.0, 1000.0);
                    }
                    7 => {
                        self.ffb_settings.sensitivity_snow_pct =
                            (self.ffb_settings.sensitivity_snow_pct + dir * 5.0).clamp(25.0, 1000.0);
                    }
                    8 => {
                        self.ffb_settings.deadzone =
                            (self.ffb_settings.deadzone + dir * 0.01).clamp(0.0, 0.25);
                        if self.ffb_settings.deadzone > 0.0
                            && self.ffb_settings.deadzone_threshold <= 0.0
                        {
                            self.ffb_settings.deadzone_threshold = DEFAULT_FFB_DEADZONE_THRESHOLD;
                        } else if self.ffb_settings.deadzone <= 0.0 {
                            self.ffb_settings.deadzone_threshold = 0.0;
                        }
                    }
                    9 => {
                        self.ffb_settings.invert = !self.ffb_settings.invert;
                    }
                    10 => {
                        if !self.voice_packs.is_empty() {
                            let n = self.voice_packs.len();
                            self.selected_voice_pack = if dir > 0.0 {
                                (self.selected_voice_pack + 1) % n
                            } else {
                                (self.selected_voice_pack + n - 1) % n
                            };
                            self.save_active_profile();
                            self.status_message = Some(format!(
                                "CO-DRIVER VOICE: {}",
                                self.active_voice_pack_id().to_uppercase()
                            ));
                        }
                    }
                    11 => {
                        if !self.pacenote_styles.is_empty() {
                            let n = self.pacenote_styles.len();
                            self.selected_style = if dir > 0.0 {
                                (self.selected_style + 1) % n
                            } else {
                                (self.selected_style + n - 1) % n
                            };
                            self.save_active_profile();
                            self.status_message = Some(format!(
                                "PACENOTE STYLE: {}",
                                self.active_pacenote_style().to_uppercase()
                            ));
                        }
                    }
                    12 => {
                        self.pacenote_lead_s = (self.pacenote_lead_s + dir * 0.5).clamp(0.05, 8.0);
                        self.save_active_profile();
                    }
                    13 => {
                        if !self.profiles.is_empty() {
                            let n = self.profiles.len();
                            self.selected_profile = if dir > 0.0 {
                                (self.selected_profile + 1) % n
                            } else {
                                (self.selected_profile + n - 1) % n
                            };
                            if let Some(p) = self.profiles.get(self.selected_profile).cloned() {
                                self.selected_voice_pack = self
                                    .voice_packs
                                    .iter()
                                    .position(|v| v.id.eq_ignore_ascii_case(&p.voice_pack))
                                    .unwrap_or(0);
                                self.selected_style = self
                                    .pacenote_styles
                                    .iter()
                                    .position(|s| s.eq_ignore_ascii_case(&p.pacenote_style))
                                    .unwrap_or(0);
                                self.pacenote_lead_s = p.pacenote_lead_s;
                                self.gear_settings = p.gear_settings;
                                self.session_auto_gears = None;
                                self.player_preferred_cameras[0] =
                                    if matches!(p.preferred_camera_mode, 1 | 3 | 4 | 5) {
                                        p.preferred_camera_mode
                                    } else {
                                        4
                                    };
                                self.sync_school_from_active_profile();
                                self.refresh_trophy_cabinet();
                                let _ = self.persist_controls_ini();
                                self.status_message = Some(format!(
                                    "ACTIVE PROFILE: {}{}",
                                    p.name.to_uppercase(),
                                    if p.mulligatawny_unlocked {
                                        " [MULLIGATAWNY ALL-UNLOCKED]"
                                    } else {
                                        ""
                                    }
                                ));
                            }
                        }
                    }
                    CONTROL_ROW_LANGUAGE => {
                        let next = if dir > 0.0 {
                            self.locale_code.next()
                        } else {
                            self.locale_code.prev()
                        };
                        self.set_locale(next);
                        self.status_message = Some(format!(
                            "{}: {} ({})",
                            self.tr_ui("LANGUAGE", "UI LANGUAGE"),
                            next.native_label(),
                            next.ext().to_ascii_uppercase()
                        ));
                    }
                    CONTROL_ROW_HUD_PRESET => {
                        let next = if dir > 0.0 {
                            self.hud_config.preset().next()
                        } else {
                            self.hud_config.preset().prev()
                        };
                        self.hud_config.apply_preset(next);
                        let _ = self.persist_controls_ini();
                        self.status_message = Some(format!(
                            "HUD LAYOUT PRESET: {} ({:.0}%)",
                            next.label(),
                            self.hud_config.sanitized_scale() * 100.0
                        ));
                    }
                    CONTROL_ROW_HUD_SCALE => {
                        self.hud_config.step_scale(if dir > 0.0 { 1 } else { -1 });
                        let _ = self.persist_controls_ini();
                        self.status_message = Some(format!(
                            "HUD SCALE: {:.0}%",
                            self.hud_config.sanitized_scale() * 100.0
                        ));
                    }
                    CONTROL_ROW_HUD_TIMER => {
                        self.hud_config.show_timer = !self.hud_config.show_timer;
                        let _ = self.persist_controls_ini();
                    }
                    CONTROL_ROW_HUD_PACENOTES => {
                        self.hud_config.show_pacenotes = !self.hud_config.show_pacenotes;
                        let _ = self.persist_controls_ini();
                    }
                    CONTROL_ROW_HUD_DASH => {
                        self.hud_config.show_dash = !self.hud_config.show_dash;
                        let _ = self.persist_controls_ini();
                    }
                    CONTROL_ROW_HUD_RBRHUD => {
                        let next = if dir > 0.0 {
                            self.hud_config.rbrhud_overlay_pack.next()
                        } else {
                            self.hud_config.rbrhud_overlay_pack.prev()
                        };
                        self.hud_config.rbrhud_overlay_pack = next;
                        let _ = self.persist_controls_ini();
                        self.status_message =
                            Some(format!("RBRHUD OVERLAY PACK: {}", next.label()));
                    }
                    _ => return MenuCommand::None,
                }
                if self.selected_control_row <= 9 {
                    let _ = self.persist_controls_ini();
                }
                return self.apply_controls_cmd();
            }
            KeyCode::KeyF => {
                let r1 = self.persist_controls_ini();
                let r2 = self.bindings.save_ini(&self.saves_dir.join("keybindings.ini"));
                self.save_active_profile();
                match (r1, r2) {
                    (Ok(()), Ok(())) => {
                        self.status_message =
                            Some("SAVED CONTROLS.INI + KEYBINDINGS.INI + PROFILE".to_string());
                    }
                    (Err(e), _) | (_, Err(e)) => {
                        self.status_message = Some(format!("SAVE FAILED: {e}"));
                    }
                }
            }
            KeyCode::KeyR => {
                self.input_filter = load_rbr_input_filter_baseline(&self.game_root);
                self.ffb_settings = seed_ffb_from_ngp_ini(&self.game_root);
                self.hud_config = HudCustomization::default();
                self.bindings = ControlBindings::default();
                self.pacenote_lead_s = rbr_gameplay::DEFAULT_CALLOUT_LEAD_S;
                // Preserve active UI language across controls/FFB/HUD defaults reset.
                let _ = self.persist_controls_ini();
                let _ = self.bindings.save_ini(&self.saves_dir.join("keybindings.ini"));
                self.save_active_profile();
                self.status_message =
                    Some("RESET CONTROLS, FFB, HUD & KEYBINDINGS TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::Enter | KeyCode::Space => {
                if self.selected_control_row >= CONTROL_KEYBIND_ROW_START {
                    if let Some(&act) =
                        BindAction::ALL.get(self.selected_control_row - CONTROL_KEYBIND_ROW_START)
                    {
                        self.awaiting_rebind = Some(act);
                        self.status_message = Some(format!(
                            "{} ({})",
                            self.tr_ui(
                                "PRESSNBUT",
                                &format!("PRESS NEW KEY FOR {}", act.label())
                            ),
                            self.tr_ui("PC_NEWBUTTON_ESC", "ESC TO CANCEL")
                        ));
                        return MenuCommand::None;
                    }
                } else if self.selected_control_row == CONTROL_ROW_GAME_ROOT {
                    return MenuCommand::OpenGameFolderSetup;
                } else if self.selected_control_row == CONTROL_ROW_LANGUAGE {
                    let next = self.locale_code.next();
                    self.set_locale(next);
                    self.status_message = Some(format!(
                        "{}: {} ({})",
                        self.tr_ui("LANGUAGE", "UI LANGUAGE"),
                        next.native_label(),
                        next.ext().to_ascii_uppercase()
                    ));
                    return self.apply_controls_cmd();
                } else if self.selected_control_row == CONTROL_ROW_HUD_PRESET {
                    let next = self.hud_config.preset().next();
                    self.hud_config.apply_preset(next);
                    let _ = self.persist_controls_ini();
                    self.status_message = Some(format!(
                        "HUD LAYOUT PRESET: {} ({:.0}%)",
                        next.label(),
                        self.hud_config.sanitized_scale() * 100.0
                    ));
                    return self.apply_controls_cmd();
                } else if matches!(
                    self.selected_control_row,
                    CONTROL_ROW_HUD_TIMER..=CONTROL_ROW_HUD_RBRHUD
                ) {
                    return self.handle_controls_key(KeyCode::ArrowRight, can_resume);
                } else if self.selected_control_row == 9 {
                    self.ffb_settings.invert = !self.ffb_settings.invert;
                    let _ = self.persist_controls_ini();
                    self.status_message = Some(format!(
                        "INVERT FFB POLARITY: {}",
                        if self.ffb_settings.invert { "YES" } else { "NO" }
                    ));
                    return self.apply_controls_cmd();
                } else if matches!(self.selected_control_row, 10 | 11) {
                    // Retail `FE[124]` / `GM[56]` Pacenotes (`T4A-V-4`): Enter/Space cycles
                    // Co-Driver Voice Pack (row 10) or Pacenote Style (row 11) without closing menu!
                    return self.handle_controls_general_key(KeyCode::ArrowRight, can_resume);
                } else {
                    if can_resume {
                        self.open = false;
                    } else {
                        self.status_message =
                            Some("SETTINGS APPLIED (SELECT A STAGE ON [1] STAGE)".to_string());
                    }
                    return self.apply_controls_cmd();
                }
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_controls_simrig_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_simrig_row = self.selected_simrig_row.saturating_sub(1);
                return MenuCommand::None;
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_simrig_row = (self.selected_simrig_row + 1).min(SIMRIG_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::PageUp => {
                self.selected_simrig_row = self.selected_simrig_row.saturating_sub(8);
                return MenuCommand::None;
            }
            KeyCode::PageDown => {
                self.selected_simrig_row = (self.selected_simrig_row + 8).min(SIMRIG_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::KeyF => {
                return match self.persist_controls_ini() {
                    Ok(()) => {
                        self.status_message = Some("SAVED SIM-RIG CONFIG TO CONTROLS.INI".to_string());
                        MenuCommand::None
                    }
                    Err(e) => {
                        self.status_message = Some(format!("SAVE FAILED: {e}"));
                        MenuCommand::None
                    }
                };
            }
            KeyCode::KeyR => {
                self.sim_rig_config = SimRigConfig::default();
                let _ = self.persist_controls_ini();
                self.status_message =
                    Some("RESET SIM-RIG AXES, H-SHIFTER & JOY-TO-KEY TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::Backspace | KeyCode::Delete => {
                let row = self.selected_simrig_row;
                if row < 20 && row.is_multiple_of(4) {
                    let kind = SimRigAxisKind::ALL[row / 4];
                    return self.unbind_hid_target(HidCaptureTarget::Axis(kind));
                } else if (SIMRIG_ROW_GATE_START..SIMRIG_ROW_JOY_START).contains(&row) {
                    return self.unbind_hid_target(HidCaptureTarget::HShifterGate(
                        row - SIMRIG_ROW_GATE_START,
                    ));
                } else if (SIMRIG_ROW_JOY_START..SIMRIG_ROW_COUNT).contains(&row) {
                    let act = SIMRIG_JOY_ACTIONS[row - SIMRIG_ROW_JOY_START];
                    return self.unbind_hid_target(HidCaptureTarget::JoyToKey(act));
                }
                return MenuCommand::None;
            }
            KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::ArrowRight | KeyCode::KeyD => {
                let dir: i32 = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                    1
                } else {
                    -1
                };
                let fdir = dir as f32;
                let row = self.selected_simrig_row;
                if row < 20 {
                    let kind = SimRigAxisKind::ALL[row / 4];
                    let sub = row % 4;
                    let cal = &mut self.sim_rig_config.axis_mut(kind).cal;
                    match sub {
                        1 => {
                            cal.deadzone = (cal.deadzone + fdir * 0.02).clamp(0.0, MAX_AXIS_DEADZONE);
                            *cal = cal.sanitized();
                        }
                        2 => {
                            let min_sat = (cal.deadzone + MIN_AXIS_SPAN).min(1.0);
                            cal.saturation = (cal.saturation + fdir * 0.02).clamp(min_sat, 1.0);
                            *cal = cal.sanitized();
                        }
                        3 => {
                            cal.invert = !cal.invert;
                        }
                        _ => return MenuCommand::None,
                    }
                } else {
                    match row {
                        SIMRIG_ROW_STEER_CURVE => {
                            let cal = &mut self.sim_rig_config.steer.cal;
                            cal.curve = (cal.curve + fdir * 0.10).clamp(0.50, 3.00);
                            *cal = cal.sanitized();
                        }
                        SIMRIG_ROW_HSHIFTER_ENABLED => {
                            self.sim_rig_config.hshifter.enabled =
                                !self.sim_rig_config.hshifter.enabled;
                        }
                        SIMRIG_ROW_HSHIFTER_MODE => {
                            self.sim_rig_config.hshifter.mode =
                                self.sim_rig_config.hshifter.mode.cycle(dir);
                        }
                        SIMRIG_ROW_HSHIFTER_AUTO_NEUTRAL => {
                            self.sim_rig_config.hshifter.release_to_neutral =
                                !self.sim_rig_config.hshifter.release_to_neutral;
                        }
                        SIMRIG_ROW_HSHIFTER_DOGLEG => {
                            self.sim_rig_config.hshifter.dogleg_auto =
                                !self.sim_rig_config.hshifter.dogleg_auto;
                        }
                        SIMRIG_ROW_CLUTCH_BITE_MODE => {
                            self.sim_rig_config.hshifter.clutch_bite =
                                self.sim_rig_config.hshifter.clutch_bite.cycle(dir);
                        }
                        SIMRIG_ROW_CLUTCH_BITE_THRESHOLD => {
                            self.sim_rig_config.hshifter.clutch_bite_threshold =
                                (self.sim_rig_config.hshifter.clutch_bite_threshold + fdir * 0.05)
                                    .clamp(0.05, 0.95);
                        }
                        SIMRIG_ROW_GRIND_VOLUME => {
                            self.sim_rig_config.hshifter.grind_volume =
                                (self.sim_rig_config.hshifter.grind_volume + fdir * 0.10)
                                    .clamp(0.0, 1.0);
                        }
                        SIMRIG_ROW_SEQ_DEBOUNCE => {
                            let next = (i32::from(self.sim_rig_config.hshifter.seq_debounce_ms)
                                + dir * 10)
                                .clamp(0, 250) as u16;
                            self.sim_rig_config.hshifter.seq_debounce_ms = next;
                        }
                        r if (SIMRIG_ROW_JOY_START..SIMRIG_ROW_COUNT).contains(&r) => {
                            let act = SIMRIG_JOY_ACTIONS[r - SIMRIG_ROW_JOY_START];
                            if let Some(j) = self
                                .sim_rig_config
                                .joy_to_key
                                .iter_mut()
                                .find(|b| b.action == act)
                            {
                                let all = [
                                    JoyTriggerType::Instant,
                                    JoyTriggerType::ShortHold,
                                    JoyTriggerType::LongHold,
                                ];
                                let cur = match j.trigger {
                                    JoyTriggerType::Instant => 0,
                                    JoyTriggerType::ShortHold => 1,
                                    JoyTriggerType::LongHold => 2,
                                };
                                j.trigger = all[(cur + dir).rem_euclid(3) as usize];
                            } else {
                                return MenuCommand::None;
                            }
                        }
                        _ => return MenuCommand::None,
                    }
                }
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            KeyCode::Enter | KeyCode::Space => {
                let row = self.selected_simrig_row;
                if row < 20 {
                    let kind = SimRigAxisKind::ALL[row / 4];
                    match row % 4 {
                        0 => {
                            self.start_hid_capture(HidCaptureTarget::Axis(kind));
                            return MenuCommand::None;
                        }
                        3 => {
                            return self.handle_controls_simrig_key(KeyCode::ArrowRight, can_resume);
                        }
                        _ => {}
                    }
                } else if (SIMRIG_ROW_GATE_START..SIMRIG_ROW_JOY_START).contains(&row) {
                    self.start_hid_capture(HidCaptureTarget::HShifterGate(
                        row - SIMRIG_ROW_GATE_START,
                    ));
                    return MenuCommand::None;
                } else if (SIMRIG_ROW_JOY_START..SIMRIG_ROW_COUNT).contains(&row) {
                    let act = SIMRIG_JOY_ACTIONS[row - SIMRIG_ROW_JOY_START];
                    self.start_hid_capture(HidCaptureTarget::JoyToKey(act));
                    return MenuCommand::None;
                } else if matches!(
                    row,
                    SIMRIG_ROW_HSHIFTER_ENABLED
                        | SIMRIG_ROW_HSHIFTER_MODE
                        | SIMRIG_ROW_HSHIFTER_AUTO_NEUTRAL
                        | SIMRIG_ROW_HSHIFTER_DOGLEG
                        | SIMRIG_ROW_CLUTCH_BITE_MODE
                ) {
                    return self.handle_controls_simrig_key(KeyCode::ArrowRight, can_resume);
                }
                if can_resume {
                    self.open = false;
                }
                return self.apply_controls_cmd();
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_controls_telemetry_key(&mut self, code: KeyCode, _can_resume: bool) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_telemetry_row = self.selected_telemetry_row.saturating_sub(1);
                return MenuCommand::None;
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_telemetry_row =
                    (self.selected_telemetry_row + 1).min(TELEMETRY_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::PageUp | KeyCode::PageDown => {
                let delta: i32 = if code == KeyCode::PageUp { 100 } else { -100 };
                if self.selected_telemetry_row == TELEM_ROW_UDP_PORT {
                    let next = (i32::from(self.telemetry_config.udp_port) + delta)
                        .clamp(1024, 65535) as u16;
                    self.telemetry_config.udp_port = next;
                    let _ = self.persist_controls_ini();
                    return self.apply_controls_cmd();
                }
                return MenuCommand::None;
            }
            KeyCode::KeyF => {
                return match self.persist_controls_ini() {
                    Ok(()) => {
                        self.status_message =
                            Some("SAVED TELEMETRY CONFIG TO CONTROLS.INI".to_string());
                        MenuCommand::None
                    }
                    Err(e) => {
                        self.status_message = Some(format!("SAVE FAILED: {e}"));
                        MenuCommand::None
                    }
                };
            }
            KeyCode::KeyR => {
                self.telemetry_config = seed_telemetry_from_ngp_ini(&self.game_root);
                self.cockpit_config = CockpitConfig::default();
                let _ = self.persist_controls_ini();
                self.status_message =
                    Some("RESET TELEMETRY & COCKPIT SETTINGS TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::Backspace | KeyCode::Delete => {
                if self.selected_telemetry_row == TELEM_ROW_OUTPUT_DIR {
                    return self.set_telemetry_output_dir(None);
                }
                return MenuCommand::None;
            }
            KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::ArrowRight | KeyCode::KeyD => {
                let dir: i32 = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                    1
                } else {
                    -1
                };
                match self.selected_telemetry_row {
                    TELEM_ROW_UDP_ENABLED => {
                        self.telemetry_config.udp_enabled = !self.telemetry_config.udp_enabled;
                    }
                    TELEM_ROW_UDP_HOST => {
                        self.telemetry_config.udp_host =
                            if self.telemetry_config.udp_host == "127.0.0.1" {
                                "localhost".to_string()
                            } else {
                                "127.0.0.1".to_string()
                            };
                    }
                    TELEM_ROW_UDP_PORT => {
                        let next = (i32::from(self.telemetry_config.udp_port) + dir)
                            .clamp(1024, 65535) as u16;
                        self.telemetry_config.udp_port = next;
                    }
                    TELEM_ROW_UDP_RATE => {
                        self.telemetry_config.cycle_udp_rate(dir);
                    }
                    TELEM_ROW_RECORD_TSV => {
                        self.telemetry_config.record_tsv = !self.telemetry_config.record_tsv;
                    }
                    TELEM_ROW_RECORD_MOTEC => {
                        self.telemetry_config.record_motec_ld =
                            !self.telemetry_config.record_motec_ld;
                    }
                    TELEM_ROW_RECORD_RATE => {
                        self.telemetry_config.cycle_record_rate(dir);
                    }
                    TELEM_ROW_COCKPIT_FOV_OVERRIDE => {
                        self.cockpit_config.override_fov = !self.cockpit_config.override_fov;
                    }
                    TELEM_ROW_COCKPIT_FOV_DEG => {
                        let deg = self.cockpit_config.override_fov_rad.to_degrees();
                        let next_deg = (deg + (dir as f32) * 2.0).clamp(35.0, 105.0);
                        self.cockpit_config.override_fov_rad = next_deg.to_radians();
                        self.cockpit_config.override_fov = true;
                    }
                    TELEM_ROW_COCKPIT_WHEEL => {
                        self.cockpit_config.visibility.steering_wheel =
                            self.cockpit_config.visibility.steering_wheel.cycle(dir);
                    }
                    TELEM_ROW_COCKPIT_WIPERS => {
                        self.cockpit_config.visibility.wipers =
                            self.cockpit_config.visibility.wipers.cycle(dir);
                    }
                    TELEM_ROW_COCKPIT_WINDSCREEN => {
                        self.cockpit_config.visibility.windscreen =
                            self.cockpit_config.visibility.windscreen.cycle(dir);
                    }
                    TELEM_ROW_PAUSE_FREEZE_CLEAN => {
                        self.cockpit_config.pause_freeze_clean =
                            !self.cockpit_config.pause_freeze_clean;
                    }
                    _ => return MenuCommand::None,
                }
                self.telemetry_config = self.telemetry_config.sanitized();
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            KeyCode::Enter | KeyCode::Space => {
                match self.selected_telemetry_row {
                    TELEM_ROW_UDP_ENABLED
                    | TELEM_ROW_UDP_RATE
                    | TELEM_ROW_RECORD_TSV
                    | TELEM_ROW_RECORD_MOTEC
                    | TELEM_ROW_RECORD_RATE
                    | TELEM_ROW_COCKPIT_FOV_OVERRIDE
                    | TELEM_ROW_COCKPIT_FOV_DEG
                    | TELEM_ROW_COCKPIT_WHEEL
                    | TELEM_ROW_COCKPIT_WIPERS
                    | TELEM_ROW_COCKPIT_WINDSCREEN
                    | TELEM_ROW_PAUSE_FREEZE_CLEAN => {
                        return self.handle_controls_telemetry_key(KeyCode::ArrowRight, _can_resume);
                    }
                    TELEM_ROW_UDP_HOST => {
                        self.awaiting_text_edit = Some(TelemetryTextEdit {
                            field: TelemetryTextField::UdpHost,
                            buffer: self.telemetry_config.udp_host.clone(),
                        });
                        self.status_message = Some(
                            "TYPE UDP HOST IP OR LOCALHOST (ENTER APPLY / ESC CANCEL)".to_string(),
                        );
                        return MenuCommand::None;
                    }
                    TELEM_ROW_UDP_PORT => {
                        self.awaiting_text_edit = Some(TelemetryTextEdit {
                            field: TelemetryTextField::UdpPort,
                            buffer: self.telemetry_config.udp_port.to_string(),
                        });
                        self.status_message =
                            Some("TYPE UDP PORT 1024..65535 (ENTER APPLY / ESC CANCEL)".to_string());
                        return MenuCommand::None;
                    }
                    TELEM_ROW_OUTPUT_DIR => {
                        return MenuCommand::PickTelemetryOutputDir;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_controls_audio_hud_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_audio_hud_row = self.selected_audio_hud_row.saturating_sub(1);
                return MenuCommand::None;
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_audio_hud_row =
                    (self.selected_audio_hud_row + 1).min(AUDIO_HUD_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::PageUp => {
                self.selected_audio_hud_row = self.selected_audio_hud_row.saturating_sub(6);
                return MenuCommand::None;
            }
            KeyCode::PageDown => {
                self.selected_audio_hud_row =
                    (self.selected_audio_hud_row + 6).min(AUDIO_HUD_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::KeyR => {
                self.audio_mixer = AudioMixerGains::retail_default();
                self.rbr_ini_settings = load_rbr_ini_settings(&self.game_root);
                self.hud_config.digidash_full = true;
                self.hud_config.metric_units = true;
                self.hud_config.show_fps = self.rbr_ini_settings.show_fps;
                self.hud_config.show_checkpoint_times = true;
                self.hud_config.show_pacenote_distance = false;
                self.hud_config.show_pacenote_countdown = false;
                self.hud_config.show_3d_pacenotes = false;
                self.hud_config.pacenote_stack_count = 0;
                self.pacenote_lead_s = rbr_gameplay::DEFAULT_CALLOUT_LEAD_S;
                let _ = self.persist_controls_ini();
                self.save_active_profile();
                self.status_message = Some("RESET AUDIO, PACENOTES & VIDEO OPTIONS TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::ArrowLeft | KeyCode::ArrowRight | KeyCode::KeyA | KeyCode::KeyD | KeyCode::Enter | KeyCode::Space => {
                let dir: i32 = match code {
                    KeyCode::ArrowLeft | KeyCode::KeyA => -1,
                    _ => 1,
                };
                let step_vol = |v: &mut f32| {
                    let steps = (*v / 0.05).round() as i32 + dir;
                    *v = (steps.clamp(0, 20) as f32) * 0.05;
                };
                match self.selected_audio_hud_row {
                    AUDIO_HUD_ROW_ENG_VOL => step_vol(&mut self.audio_mixer.engine),
                    AUDIO_HUD_ROW_CODRV_VOL => {
                        step_vol(&mut self.audio_mixer.codriver);
                        self.pending_audio_preview = Some(true);
                    }
                    AUDIO_HUD_ROW_EFF_VOL => {
                        step_vol(&mut self.audio_mixer.effects);
                        self.pending_audio_preview = Some(false);
                    }
                    AUDIO_HUD_ROW_MUS_VOL => {
                        if can_resume {
                            self.status_message =
                                Some("MUSIC VOLUME IS MAIN-MENU ONLY (RETAIL PAUSE AUDIO)".to_string());
                            return MenuCommand::None;
                        }
                        step_vol(&mut self.audio_mixer.music);
                    }
                    AUDIO_HUD_ROW_TIRE_VOL => step_vol(&mut self.audio_mixer.tyres),
                    AUDIO_HUD_ROW_RPLMUS_VOL => step_vol(&mut self.audio_mixer.replay_music),
                    AUDIO_HUD_ROW_OSND_INCAR => {
                        self.audio_mixer.force_in_car_sound = !self.audio_mixer.force_in_car_sound;
                    }
                    AUDIO_HUD_ROW_PACENOTES => {
                        self.hud_config.show_pacenotes = !self.hud_config.show_pacenotes;
                    }
                    AUDIO_HUD_ROW_DISTANCE => {
                        self.hud_config.show_pacenote_distance = !self.hud_config.show_pacenote_distance;
                    }
                    AUDIO_HUD_ROW_DIST_CNTDWN => {
                        self.hud_config.show_pacenote_countdown = !self.hud_config.show_pacenote_countdown;
                    }
                    AUDIO_HUD_ROW_AID_MARKER => {
                        self.hud_config.show_3d_pacenotes = !self.hud_config.show_3d_pacenotes;
                    }
                    AUDIO_HUD_ROW_PN_STACK => {
                        let next = (i32::from(self.hud_config.pacenote_stack_count) + dir).clamp(0, 4) as u8;
                        self.hud_config.pacenote_stack_count = next;
                    }
                    AUDIO_HUD_ROW_CALLOUTD => {
                        self.pacenote_lead_s = (self.pacenote_lead_s + dir as f32 * 0.5).clamp(0.05, 8.0);
                        self.save_active_profile();
                    }
                    AUDIO_HUD_ROW_IG_CLOCK => {
                        self.hud_config.show_timer = !self.hud_config.show_timer;
                    }
                    AUDIO_HUD_ROW_CHKP_TIMES => {
                        self.hud_config.show_checkpoint_times = !self.hud_config.show_checkpoint_times;
                    }
                    AUDIO_HUD_ROW_DIGIDASH_SZ => {
                        self.hud_config.digidash_full = !self.hud_config.digidash_full;
                    }
                    AUDIO_HUD_ROW_SPEED_UNITS => {
                        self.hud_config.metric_units = !self.hud_config.metric_units;
                    }
                    AUDIO_HUD_ROW_SHOW_FPS => {
                        self.hud_config.show_fps = !self.hud_config.show_fps;
                        self.rbr_ini_settings.show_fps = self.hud_config.show_fps;
                    }
                    AUDIO_HUD_ROW_RENDER_QUALITY => {
                        self.rbr_ini_settings.render_quality = if dir < 0 {
                            self.rbr_ini_settings.render_quality.prev()
                        } else {
                            self.rbr_ini_settings.render_quality.next()
                        };
                        if self.rbr_ini_settings.render_quality == RenderQualityPreset::Low {
                            self.rbr_ini_settings.use_cubic_env_maps = false;
                        }
                    }
                    AUDIO_HUD_ROW_PARTICLE_QUALITY => {
                        self.rbr_ini_settings.particle_quality = if dir < 0 {
                            self.rbr_ini_settings.particle_quality.prev()
                        } else {
                            self.rbr_ini_settings.particle_quality.next()
                        };
                    }
                    AUDIO_HUD_ROW_CAR_SHADOW => {
                        self.rbr_ini_settings.render_car_shadow = !self.rbr_ini_settings.render_car_shadow;
                    }
                    AUDIO_HUD_ROW_CUBIC_ENV_MAPS => {
                        if self.rbr_ini_settings.render_quality == RenderQualityPreset::Low {
                            self.rbr_ini_settings.use_cubic_env_maps = false;
                            self.status_message =
                                Some("CUBIC ENV MAPS DISABLED UNDER LOW RENDER QUALITY (0x0044FA30)".to_string());
                        } else {
                            self.rbr_ini_settings.use_cubic_env_maps = !self.rbr_ini_settings.use_cubic_env_maps;
                        }
                    }
                    _ => return MenuCommand::None,
                }
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_controls_camera_ffb_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_camera_ffb_row = self.selected_camera_ffb_row.saturating_sub(1);
                return MenuCommand::None;
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_camera_ffb_row =
                    (self.selected_camera_ffb_row + 1).min(CAMERA_FFB_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::PageUp => {
                self.selected_camera_ffb_row = self.selected_camera_ffb_row.saturating_sub(6);
                return MenuCommand::None;
            }
            KeyCode::PageDown => {
                self.selected_camera_ffb_row =
                    (self.selected_camera_ffb_row + 6).min(CAMERA_FFB_ROW_COUNT - 1);
                return MenuCommand::None;
            }
            KeyCode::KeyR => {
                self.camera_settings = RbrCameraSettings::default();
                self.gear_settings = RbrGearSettings::default();
                self.session_auto_gears = None;
                self.input_filter = load_rbr_input_filter_baseline(&self.game_root);
                self.ffb_settings = seed_ffb_from_ngp_ini(&self.game_root);
                let _ = self.persist_controls_ini();
                self.status_message =
                    Some("RESET CHASE CAMERA, FFB, INPUT FILTERS & GEARS TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::ArrowLeft | KeyCode::ArrowRight | KeyCode::KeyA | KeyCode::KeyD | KeyCode::Enter | KeyCode::Space => {
                let dir: f32 = match code {
                    KeyCode::ArrowLeft | KeyCode::KeyA => -1.0,
                    _ => 1.0,
                };
                match self.selected_camera_ffb_row {
                    CAM_FFB_ROW_CAM_RADIUS => {
                        self.camera_settings.radius_m =
                            ((self.camera_settings.radius_m * 10.0).round() + dir).clamp(30.0, 70.0)
                                / 10.0;
                    }
                    CAM_FFB_ROW_CAM_ANGLE => {
                        self.camera_settings.angle_deg =
                            (self.camera_settings.angle_deg.round() + dir).clamp(10.0, 16.0);
                    }
                    CAM_FFB_ROW_VW_ANGLE => {
                        self.camera_settings.view_angle_deg =
                            ((self.camera_settings.view_angle_deg * 5.0).round() + dir)
                                .clamp(45.0, 60.0)
                                / 5.0;
                    }
                    CAM_FFB_ROW_CHASE_FOV => {
                        self.camera_settings.fov_deg =
                            (self.camera_settings.fov_deg.round() + dir).clamp(45.0, 105.0);
                    }
                    CAM_FFB_ROW_RIGID_FOLLOW => {
                        self.camera_settings.rigid_follow = !self.camera_settings.rigid_follow;
                    }
                    CAM_FFB_ROW_FRCFEEDBK => {
                        self.ffb_settings.enabled = !self.ffb_settings.enabled;
                    }
                    CAM_FFB_ROW_STRENGTH => {
                        // Retail `RBR!0x00595de7`, `0x0056e455` (`A6-O7-7`): `0.0..=1.0` step `0.05`.
                        let steps = (self.ffb_settings.gain / 0.05).round() + dir;
                        self.ffb_settings.gain = (steps.clamp(0.0, 20.0)) * 0.05;
                    }
                    CAM_FFB_ROW_DIRECTION => {
                        self.ffb_settings.invert = !self.ffb_settings.invert;
                    }
                    CAM_FFB_ROW_AUTOCENTER => {
                        self.ffb_settings.autocenter = !self.ffb_settings.autocenter;
                    }
                    CAM_FFB_ROW_FF_TEST => {
                        if matches!(code, KeyCode::Enter | KeyCode::Space) {
                            if can_resume {
                                self.status_message = Some(
                                    "FF TEST IS MAIN-MENU ONLY (EXIT STAGE TO TEST WHEEL)".to_string(),
                                );
                                return MenuCommand::None;
                            }
                            self.pending_ffb_test = true;
                            self.status_message = Some(
                                "STARTED 3-STAGE FFB TEST: LEFT (2S) -> RIGHT (2S) -> CENTER (2S)"
                                    .to_string(),
                            );
                            return self.apply_controls_cmd();
                        }
                        return MenuCommand::None;
                    }
                    CAM_FFB_ROW_CURVE1 => {
                        // Retail `0x0055dfa0` / `0x0055ce40` -> `0x004910c0`: `CURVE1` edits
                        // cubic slot `curve_c2` (`+0x10`) and normalizes `c1 = 1 - c2 - c3`.
                        let next = ((self.input_filter.steer_axis.curve_c2 * 50.0).round() + dir)
                            .clamp(0.0, 50.0)
                            / 50.0;
                        self.input_filter.steer_axis.set_curve_coeff(1, next);
                        self.input_filter.steer_axis.active = true;
                        self.input_filter.steer_axis.parabolic =
                            self.input_filter.steer_axis.curve_c2 > 0.0
                                || self.input_filter.steer_axis.curve_c3 > 0.0;
                    }
                    CAM_FFB_ROW_CURVE2 => {
                        // Retail `0x0055dfa0` / `0x0055ce80` -> `0x004910c0`: `CURVE2` edits
                        // quintic slot `curve_c3` (`+0x14`) and normalizes `c1 = 1 - c2 - c3`.
                        let next = ((self.input_filter.steer_axis.curve_c3 * 50.0).round() + dir)
                            .clamp(0.0, 50.0)
                            / 50.0;
                        self.input_filter.steer_axis.set_curve_coeff(2, next);
                        self.input_filter.steer_axis.active = true;
                        self.input_filter.steer_axis.parabolic =
                            self.input_filter.steer_axis.curve_c2 > 0.0
                                || self.input_filter.steer_axis.curve_c3 > 0.0;
                    }
                    CAM_FFB_ROW_SPDFADE => {
                        self.input_filter.steer_axis.max_speed_fade =
                            ((self.input_filter.steer_axis.max_speed_fade * 50.0).round() + dir)
                                .clamp(0.0, 50.0)
                                / 50.0;
                        self.input_filter.steer_axis.active = true;
                    }
                    CAM_FFB_ROW_FADESPD => {
                        self.input_filter.steer_axis.max_speed_fade_speed =
                            (self.input_filter.steer_axis.max_speed_fade_speed.round() + dir)
                                .clamp(0.0, 55.5556);
                        self.input_filter.steer_axis.active = true;
                    }
                    CAM_FFB_ROW_RISERATE => {
                        self.input_filter.steer_digital.rise_rate =
                            ((self.input_filter.steer_digital.rise_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                    CAM_FFB_ROW_FALLRATE => {
                        self.input_filter.steer_digital.fall_rate =
                            ((self.input_filter.steer_digital.fall_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                    CAM_FFB_ROW_RESET_FILTERS => {
                        if matches!(code, KeyCode::Enter | KeyCode::Space) {
                            self.input_filter = load_rbr_input_filter_baseline(&self.game_root);
                            self.status_message = Some("RESET INPUT FILTERS TO PC_INPUTFILTER.INI".to_string());
                        } else {
                            return MenuCommand::None;
                        }
                    }
                    CAM_FFB_ROW_DEF_GEARS => {
                        self.gear_settings.auto_gears = !self.gear_settings.auto_gears;
                        self.session_auto_gears = None;
                        self.save_active_profile();
                    }
                    CAM_FFB_ROW_NEUTRAL_LOCK => {
                        self.gear_settings.neutral_lock = !self.gear_settings.neutral_lock;
                        self.save_active_profile();
                    }
                    CAM_FFB_ROW_CLUTCH_HELP => {
                        self.gear_settings.clutch_help = !self.gear_settings.clutch_help;
                        self.save_active_profile();
                    }
                    CAM_FFB_ROW_GEAR_PROT => {
                        self.gear_settings.gear_protection = !self.gear_settings.gear_protection;
                        self.save_active_profile();
                    }
                    CAM_FFB_ROW_ENABLE_FILTERS => {
                        self.rbr_ini_settings.enable_filters = !self.rbr_ini_settings.enable_filters;
                    }
                    _ => return MenuCommand::None,
                }
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_controls_display_plugins_key(
        &mut self,
        code: KeyCode,
        can_resume: bool,
    ) -> MenuCommand {
        const ROW_COUNT: usize = 22;
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_display_plugins_row =
                    self.selected_display_plugins_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_display_plugins_row =
                    (self.selected_display_plugins_row + 1).min(ROW_COUNT - 1);
            }
            KeyCode::PageUp => {
                self.selected_display_plugins_row =
                    self.selected_display_plugins_row.saturating_sub(6);
            }
            KeyCode::PageDown => {
                self.selected_display_plugins_row =
                    (self.selected_display_plugins_row + 6).min(ROW_COUNT - 1);
            }
            KeyCode::Escape => {
                if can_resume {
                    self.open = false;
                    return self.apply_controls_cmd();
                }
            }
            KeyCode::KeyR => {
                // Remove user-saved display plugin TOMLs so `[R] RESET` truly restores defaults
                // across restarts (`VR-R2-L3`).
                let _ = fs::remove_file(self.saves_dir.join("openRBRTriples.toml"));
                let _ = fs::remove_file(self.saves_dir.join("openRBRVR.toml"));
                self.display_plugins = DisplayPluginsConfig::seed_from_game_root(&self.game_root);
                let _ = self.persist_controls_ini();
                self.status_message = Some("DISPLAY PLUGINS RESET TO DEFAULTS".to_string());
                return self.apply_controls_cmd();
            }
            KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::ArrowRight | KeyCode::KeyD => {
                let dir: i32 = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                    1
                } else {
                    -1
                };
                let dp = &mut self.display_plugins;
                match self.selected_display_plugins_row {
                    0 => {
                        dp.triples_enabled = !dp.triples_enabled;
                        if dp.triples_enabled {
                            dp.vr_output_mode = rbr_render::VrOutputMode::Off;
                        }
                    }
                    1 => {
                        let m = if dir > 0 {
                            dp.triples_config.half_hz_mode().next()
                        } else {
                            dp.triples_config.half_hz_mode().prev()
                        };
                        dp.triples_config.set_half_hz_mode(m);
                    }
                    2 => {
                        dp.triples_config.anti_alias_center_screen_only =
                            !dp.triples_config.anti_alias_center_screen_only;
                    }
                    3 => {
                        if let Some(l) = dp.triples_config.left.as_mut() {
                            l.angle = (l.angle + f64::from(dir) * 0.5).clamp(-45.0, 45.0);
                        }
                        if let Some(r) = dp.triples_config.right.as_mut() {
                            r.angle = (r.angle + f64::from(dir) * 0.5).clamp(-45.0, 45.0);
                        }
                    }
                    4 => {
                        if let Some(l) = dp.triples_config.left.as_mut() {
                            l.fov = (l.fov + f64::from(dir) * 0.01).clamp(-0.5, 0.5);
                        }
                        if let Some(r) = dp.triples_config.right.as_mut() {
                            r.fov = (r.fov - f64::from(dir) * 0.01).clamp(-0.5, 0.5);
                        }
                    }
                    5 => {
                        dp.triples_horizon_adj =
                            (dp.triples_horizon_adj + dir as f32 * 0.005).clamp(-0.5, 0.5);
                    }
                    7 => {
                        dp.gauger_enabled = !dp.gauger_enabled;
                        if dp.gauger_enabled {
                            dp.gauger_config.plugin_enable = true;
                        }
                    }
                    8 => {
                        let total = self.gauger_presets.len() + 1; // 0 = Default, 1.. = discovered
                        let cur = if dp.gauger_preset_name.eq_ignore_ascii_case("Default") {
                            0
                        } else {
                            self.gauger_presets
                                .iter()
                                .position(|p| p.name.eq_ignore_ascii_case(&dp.gauger_preset_name))
                                .map_or(0, |i| i + 1)
                        };
                        let next = (cur + total + (if dir > 0 { 1 } else { total - 1 })) % total;
                        if next == 0 {
                            dp.gauger_preset_name = "Default".to_string();
                            dp.gauger_config =
                                GaugerConfig::default_for_yres(self.rbr_ini_settings.y_res);
                        } else if let Some(entry) = self.gauger_presets.get(next - 1) {
                            dp.gauger_preset_name = entry.name.clone();
                            if let Ok(parsed) = GaugerConfig::load_from_path(&entry.path) {
                                dp.gauger_config = parsed;
                            }
                        }
                        if dp.gauger_enabled {
                            dp.gauger_config.plugin_enable = true;
                        }
                    }
                    9 => dp.gauger_config.visible_in_races = !dp.gauger_config.visible_in_races,
                    10 => {
                        dp.gauger_config.visible_in_replays = !dp.gauger_config.visible_in_replays;
                    }
                    11 => dp.gauger_test_mode = !dp.gauger_test_mode,
                    12 => dp.gauger_config.use_mile_per_hour = !dp.gauger_config.use_mile_per_hour,
                    13 => {
                        dp.gauger_config.gauger_scale =
                            (dp.gauger_config.gauger_scale + dir as f32 * 0.1).clamp(0.4, 3.0);
                    }
                    14 => {
                        dp.vr_output_mode = if dir > 0 {
                            dp.vr_output_mode.next()
                        } else {
                            dp.vr_output_mode.prev()
                        };
                        if dp.vr_output_mode.is_active() {
                            dp.triples_enabled = false;
                        }
                    }
                    15 => {
                        dp.vr_ipd_mm = (dp.vr_ipd_mm + dir as f32 * 1.0).clamp(50.0, 80.0);
                    }
                    16 => {
                        dp.vr_config.world_scale =
                            (dp.vr_config.world_scale + dir * 25).clamp(500, 1500);
                    }
                    17 => {
                        let m = dp.vr_config.lock_to_horizon;
                        dp.vr_config.lock_to_horizon = if dir > 0 {
                            (m + 1) & 0x07
                        } else {
                            m.wrapping_sub(1) & 0x07
                        };
                    }
                    18 => dp.vr_config.three_dof = !dp.vr_config.three_dof,
                    19 => dp.vr_config.render_particles = !dp.vr_config.render_particles,
                    20 => {
                        dp.vr_config.desktop_window_size =
                            (dp.vr_config.desktop_window_size + dir * 5).clamp(10, 100);
                    }
                    _ => return MenuCommand::None,
                }
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            KeyCode::Enter | KeyCode::Space => {
                match self.selected_display_plugins_row {
                    6 => {
                        let out_path = self.saves_dir.join("openRBRTriples.toml");
                        let text = self.display_plugins.triples_config.to_toml();
                        match rbr_formats::ini::write_atomic_bytes(&out_path, text.as_bytes()) {
                            Ok(()) => {
                                self.status_message =
                                    Some("SAVED openRBRTriples.toml TO SAVES DIR".to_string());
                            }
                            Err(e) => {
                                self.status_message = Some(format!("SAVE TRIPLES FAILED: {e}"));
                            }
                        }
                    }
                    21 => {
                        self.pending_vr_recenter = true;
                        let out_path = self.saves_dir.join("openRBRVR.toml");
                        let text = self.display_plugins.vr_config.to_toml();
                        let _ = rbr_formats::ini::write_atomic_bytes(&out_path, text.as_bytes());
                        self.status_message =
                            Some("VR RECENTERED & SAVED openRBRVR.toml".to_string());
                    }
                    0 | 2 | 7 | 9 | 10 | 11 | 12 | 14 | 18 | 19 => {
                        return self.handle_controls_display_plugins_key(
                            KeyCode::ArrowRight,
                            can_resume,
                        );
                    }
                    _ => return MenuCommand::None,
                }
                let _ = self.persist_controls_ini();
                return self.apply_controls_cmd();
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_replays_key(&mut self, code: KeyCode) -> MenuCommand {
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_replay_row = self.selected_replay_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                if !self.replay_items.is_empty() {
                    self.selected_replay_row =
                        (self.selected_replay_row + 1).min(self.replay_items.len() - 1);
                }
            }
            KeyCode::Enter | KeyCode::Space | KeyCode::KeyG => {
                let as_ghost = code == KeyCode::KeyG;
                let Some(item) = self.replay_items.get(self.selected_replay_row).cloned() else {
                    return MenuCommand::None;
                };
                match item.source {
                    ReplayBrowserSource::File(p) => {
                        if p.extension()
                            .and_then(|e| e.to_str())
                            .is_some_and(|e| e.eq_ignore_ascii_case("rpl"))
                        {
                            match fs::read(&p)
                                .map_err(|e| format!("{e}"))
                                .and_then(|b| RplReplayFile::parse(&b).map_err(|e| format!("{e}")))
                            {
                                Ok(rpl) => {
                                    self.open = false;
                                    return MenuCommand::LaunchRplReplay {
                                        rpl: Box::new(rpl),
                                        label: item.title,
                                        as_ghost,
                                    };
                                }
                                Err(e) => {
                                    self.status_message = Some(format!("RPL LOAD FAILED: {e}"));
                                    return MenuCommand::None;
                                }
                            }
                        }
                        if as_ghost {
                            let rec = match ReplayRecording::load_any_from_file(&p) {
                                Ok(r) => r,
                                Err(e) => {
                                    self.status_message = Some(format!("GHOST LOAD FAILED: {e}"));
                                    return MenuCommand::None;
                                }
                            };
                            let stage_spec = if let Some(id_str) =
                                rec.header.stage_spec.strip_prefix("stage-")
                                && let Ok(stage_id) = id_str.parse::<u32>()
                            {
                                if stage_id == 0 {
                                    self.status_message =
                                        Some("GHOST LOAD FAILED: INVALID STAGE ID 0".to_string());
                                    return MenuCommand::None;
                                }
                                self.stage_spec_for_id(stage_id)
                            } else if !rec.header.stage_spec.trim().is_empty() {
                                rec.header.stage_spec.clone()
                            } else if let Some(st) = self.current_stage() {
                                st.spec.clone()
                            } else {
                                self.status_message =
                                    Some("GHOST LOAD FAILED: UNKNOWN STAGE".to_string());
                                return MenuCommand::None;
                            };
                            if let Some(car) = self.current_car().cloned() {
                                let condition = self.current_condition().to_string();
                                let setup_override = self.garage_setup_override_for(
                                    &car.sgc_rel_path,
                                    &stage_spec,
                                    &condition,
                                );
                                self.session_auto_gears = None;
                                self.quick_rally_weather_choice = None;
                                self.prepare_launch_mode(ActiveRunMode::SingleStage);
                                self.open = false;
                                return MenuCommand::LaunchDrive {
                                    stage_spec,
                                    car_sgc: car.sgc_rel_path,
                                    condition,
                                    wet_water_override: None,
                                    countdown: self.countdown_enabled,
                                    ghost_replay: Some(p),
                                    ghost_recording: None,
                                    setup_override,
                                    initial_damage: None,
                                    initial_wear: None,
                                };
                            }
                            self.status_message = Some("NO CARS AVAILABLE".to_string());
                        } else {
                            self.open = false;
                            return MenuCommand::LaunchReplay { replay_path: p };
                        }
                    }
                    ReplayBrowserSource::RbzGhost { rbz_path, entry } => {
                        match read_rbz_entry(&rbz_path, &entry)
                            .and_then(|b| GhoGhostFile::parse(&b))
                        {
                            Ok(gho) => {
                                let stage_spec = self.stage_spec_for_id(gho.stage_id);
                                let car_sgc = self
                                    .current_car()
                                    .map_or("Cars/XSARA/XSARA.sgc".to_string(), |c| {
                                        c.sgc_rel_path.clone()
                                    });
                                // Pass `"car-slot-{}"` so replay & ghost playback use the `.gho`'s
                                // recorded car slot (matching standalone `.gho` loading, `S6-SOAK-2`).
                                let gho_car = format!("car-slot-{}", gho.car_slot);
                                let rec = gho.to_replay_recording(&stage_spec, &gho_car);
                                self.open = false;
                                if as_ghost {
                                    let cond = self.current_condition().to_string();
                                    let setup_override = self.garage_setup_override_for(
                                        &car_sgc,
                                        &stage_spec,
                                        &cond,
                                    );
                                    self.session_auto_gears = None;
                                    self.quick_rally_weather_choice = None;
                                    self.prepare_launch_mode(ActiveRunMode::SingleStage);
                                    return MenuCommand::LaunchDrive {
                                        stage_spec,
                                        car_sgc,
                                        condition: cond,
                                        wet_water_override: None,
                                        countdown: self.countdown_enabled,
                                        ghost_replay: None,
                                        ghost_recording: Some(Box::new(rec)),
                                        setup_override,
                                        initial_damage: None,
                                        initial_wear: None,
                                    };
                                }
                                return MenuCommand::LaunchReplayRecording {
                                    recording: Box::new(rec),
                                    label: item.title,
                                };
                            }
                            Err(e) => {
                                self.status_message = Some(format!("GHO LOAD FAILED: {e}"));
                            }
                        }
                    }
                    ReplayBrowserSource::RbzRpl { rbz_path, entry } => {
                        match read_rbz_entry(&rbz_path, &entry)
                            .and_then(|b| RplReplayFile::parse(&b))
                        {
                            Ok(rpl) => {
                                self.open = false;
                                return MenuCommand::LaunchRplReplay {
                                    rpl: Box::new(rpl),
                                    label: item.title,
                                    as_ghost,
                                };
                            }
                            Err(e) => {
                                self.status_message = Some(format!("RPL LOAD FAILED: {e}"));
                            }
                        }
                    }
                }
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn move_single_stage_selection(&mut self, delta: isize) {
        match self.focus {
            MenuFocusPane::Stages => {
                let len = self.catalog.stages.len();
                if len > 0 {
                    let next = (self.selected_stage as isize + delta).clamp(0, (len - 1) as isize);
                    self.set_selected_stage(next as usize);
                }
            }
            MenuFocusPane::Cars => {
                let len = self.catalog.cars.len();
                if len > 0 {
                    let next = (self.selected_car as isize + delta).clamp(0, (len - 1) as isize);
                    self.selected_car = next as usize;
                    self.reload_setup_for_selected_car();
                }
            }
        }
    }

    /// Converts current multi-tab menu state into a [`MenuOverlayState`] snapshot for GPU rendering.
    #[must_use]
    pub fn to_overlay_state(&self) -> MenuOverlayState {
        let recent_specs = self.race_history.recent_stage_specs(5);
        let stages = self
            .catalog
            .stages
            .iter()
            .map(|s| {
                let is_recent = recent_specs
                    .iter()
                    .any(|rs| rs.eq_ignore_ascii_case(&s.spec));
                let pb_text = match (self.records.get(&s.spec), is_recent) {
                    (Some(r), true) => {
                        Some(format!("RECENT · PB {}", format_stage_time(r.best_time_s)))
                    }
                    (Some(r), false) => Some(format!("PB {}", format_stage_time(r.best_time_s))),
                    (None, true) => Some("RECENT".to_string()),
                    (None, false) => None,
                };
                let length_text = if s.length_km > 0.05 {
                    format!("{:.1} KM", s.length_km)
                } else {
                    "-".to_string()
                };
                MenuStageItem {
                    name: s.display_name.clone(),
                    surface: self.tr_surface(self.catalog.stage_surface_hint(s)),
                    length_text,
                    is_btb: s.kind == StageFormatKind::BtbRx,
                    pb_text,
                }
            })
            .collect();

        let cars = self
            .catalog
            .cars
            .iter()
            .map(|c| MenuCarItem {
                name: c.display_name.clone(),
                tag: if c.meta.fia_class.is_empty() {
                    "NGP7".to_string()
                } else {
                    c.meta.fia_class.to_uppercase()
                },
            })
            .collect();

        let panel = match self.active_tab {
            MenuTab::SingleStage => None,
            MenuTab::Rally => Some(self.build_rally_panel()),
            MenuTab::School => Some(self.build_school_panel()),
            MenuTab::Garage => Some(self.build_garage_panel()),
            MenuTab::Controls => Some(self.build_controls_panel()),
            MenuTab::Replays => Some(self.build_replays_panel()),
        };

        let stage_minimap = self.stage_minimap_for_active_tab();
        let retail_frontend = self.retail_fe.enabled.then(|| {
            crate::retail_frontend::build_retail_frontend_view(self, stage_minimap.clone())
        });

        MenuOverlayState {
            active_tab: self.active_tab,
            stages,
            cars,
            selected_stage: self.selected_stage,
            selected_car: self.selected_car,
            focus: self.focus,
            condition_label: match self.current_wear() {
                StageWear::Normal => self.current_condition().to_uppercase(),
                _ => format!(
                    "{} / {}",
                    self.current_condition().to_uppercase(),
                    self.current_wear_label()
                ),
            },
            countdown_enabled: self.countdown_enabled,
            ghost_enabled: self.ghost_enabled,
            has_pb_replay: self.pb_replay_for_selected_stage().is_some(),
            status_message: self.status_message.clone(),
            hovered_tab: self.hovered_tab,
            hovered_row: self.hovered_row,
            panel,
            stage_minimap,
            has_3d_backdrop: self.backdrop_active,
            center_menu_4_3: self.center_menu_4_3,
            retail_frontend,
        }
    }

    fn catalog_stage_for_spec(&self, spec: &str) -> Option<&CatalogStage> {
        let norm = spec.replace('\\', "/").to_ascii_lowercase();
        let norm_leaf = norm.rsplit('/').next().unwrap_or(&norm);
        self.catalog.stages.iter().find(|s| {
            let candidate = s.spec.replace('\\', "/").to_ascii_lowercase();
            candidate == norm || candidate.rsplit('/').next() == Some(norm_leaf)
        })
    }

    fn resolve_minimap_target(&self) -> Option<(String, String, String)> {
        if self.retail_fe.enabled {
            use crate::retail_frontend::{RBC_OFFICIAL_STAGE_IDS, RetailPageId};
            return match self.retail_fe.current_page() {
                RetailPageId::QuickRallyStage { .. } => {
                    let st = self.current_stage()?;
                    let title = if st.kind == StageFormatKind::BtbRx {
                        format!("{} [BTB]", st.display_name.to_uppercase())
                    } else {
                        st.display_name.to_uppercase()
                    };
                    Some((
                        st.spec.clone(),
                        title,
                        self.tr_surface(self.catalog.stage_surface_hint(st)),
                    ))
                }
                RetailPageId::RbcStageSelect => {
                    let sid = RBC_OFFICIAL_STAGE_IDS
                        [self.retail_fe.rbc_stage_idx.min(RBC_OFFICIAL_STAGE_IDS.len() - 1)];
                    let spec = self.stage_spec_for_id(sid);
                    let cat = self.catalog_stage_for_spec(&spec);
                    let title = cat
                        .map_or_else(|| format!("STAGE #{sid}"), |s| s.display_name.to_uppercase());
                    let surf = cat.map_or_else(
                        || "GRAVEL".to_string(),
                        |s| self.catalog.stage_surface_hint(s).to_string(),
                    );
                    Some((spec, title, self.tr_surface(&surf)))
                }
                RetailPageId::RallySchoolLessons { .. } => {
                    let l = self.school.lessons.get(self.selected_lesson)?;
                    let spec = self.stage_spec_for_id(l.stage_id);
                    let title = format!("{} {}", l.code, l.title.to_uppercase());
                    Some((spec, title, self.tr_surface(&l.surface)))
                }
                RetailPageId::LoadReplay => {
                    let it = self.replay_items.get(self.selected_replay_row)?;
                    let spec = if let Some(ref s) = it.stage_spec {
                        s.clone()
                    } else {
                        self.stage_spec_for_id(it.stage_id?)
                    };
                    let cat = self.catalog_stage_for_spec(&spec);
                    let title = cat
                        .map_or_else(|| it.title.clone(), |s| s.display_name.clone())
                        .to_uppercase();
                    let surf = cat.map_or_else(
                        || "GRAVEL".to_string(),
                        |s| self.catalog.stage_surface_hint(s).to_string(),
                    );
                    Some((spec, title, self.tr_surface(&surf)))
                }
                _ => None,
            };
        }
        match self.active_tab {
            MenuTab::SingleStage => {
                let st = self.current_stage()?;
                let title = if st.kind == StageFormatKind::BtbRx {
                    format!("{} [BTB]", st.display_name.to_uppercase())
                } else {
                    st.display_name.to_uppercase()
                };
                Some((
                    st.spec.clone(),
                    title,
                    self.tr_surface(self.catalog.stage_surface_hint(st)),
                ))
            }
            MenuTab::Rally => {
                if self.in_service_park() {
                    return None;
                }
                if let Some(hs) = &self.active_hotseat {
                    let surface = self.catalog_stage_for_spec(&hs.stage_spec).map_or_else(
                        || "GRAVEL".to_string(),
                        |s| self.catalog.stage_surface_hint(s).to_string(),
                    );
                    return Some((
                        hs.stage_spec.clone(),
                        hs.stage_name.to_uppercase(),
                        self.tr_surface(&surface),
                    ));
                }
                let active_name = self.active_profile_name();
                if let Some(camp) = &self.active_campaign
                    && (camp.rally_finished || camp.player_name == active_name)
                {
                    let st = camp.current_stage().or_else(|| camp.itinerary.last())?;
                    let spec = self.stage_spec_for_id(st.stage_id);
                    let surface = self.catalog_stage_for_spec(&spec).map_or_else(
                        || "GRAVEL".to_string(),
                        |s| self.catalog.stage_surface_hint(s).to_string(),
                    );
                    let title = format!(
                        "SS{} {}",
                        st.stage_index + 1,
                        st.stage_name.to_uppercase()
                    );
                    return Some((spec, title, self.tr_surface(&surface)));
                }
                let r = self.season.rallies.get(self.selected_rally_idx)?;
                let tier_stages = r.stages_for_tier(self.season_tier);
                let ss1 = tier_stages.first()?;
                let spec = self.stage_spec_for_id(ss1.stage_id);
                let cat = self.catalog_stage_for_spec(&spec);
                let name = cat.map_or_else(
                    || format!("STAGE #{}", ss1.stage_id),
                    |s| s.display_name.clone(),
                );
                let surface = cat.map_or_else(
                    || "GRAVEL".to_string(),
                    |s| self.catalog.stage_surface_hint(s).to_string(),
                );
                Some((spec, format!("SS1 {}", name.to_uppercase()), self.tr_surface(&surface)))
            }
            MenuTab::School => {
                let l = self.school.lessons.get(self.selected_lesson)?;
                let spec = self.stage_spec_for_id(l.stage_id);
                let title = format!("{} {}", l.code, l.title.to_uppercase());
                Some((spec, title, self.tr_surface(&l.surface)))
            }
            MenuTab::Replays => {
                let it = self.replay_items.get(self.selected_replay_row)?;
                let spec = if let Some(ref s) = it.stage_spec {
                    s.clone()
                } else {
                    let sid = it.stage_id?;
                    self.stage_spec_for_id(sid)
                };
                let cat = self.catalog_stage_for_spec(&spec);
                let title = cat
                    .map_or_else(|| it.title.clone(), |s| s.display_name.clone())
                    .to_uppercase();
                let surface = cat.map_or_else(
                    || "GRAVEL".to_string(),
                    |s| self.catalog.stage_surface_hint(s).to_string(),
                );
                Some((spec, title, self.tr_surface(&surface)))
            }
            MenuTab::Garage | MenuTab::Controls => None,
        }
    }

    fn stage_minimap_for_active_tab(&self) -> Option<Arc<StageMinimapPreview>> {
        let (spec, title, surface) = self.resolve_minimap_target()?;
        let cache_key = format!(
            "{}|{}|{}",
            spec.replace('\\', "/").to_ascii_lowercase(),
            title,
            surface
        );
        self.stage_preview_cache.borrow_mut().get_or_load(
            &cache_key,
            || {
                build_stage_minimap_preview_for_stage_with_bank(
                    &self.game_root,
                    &spec,
                    &title,
                    &surface,
                    self.menumap_bank.as_ref(),
                )
            },
        )
    }

    /// Updates live mouse hover state using the active `GenericHudAtlas` for 1:1 retail bitmap
    /// font footer hit-test parity (`T4A-R1-1`).
    pub fn handle_mouse_move_with_atlas(
        &mut self,
        viewport: (u32, u32),
        mx: f32,
        my: f32,
        generic: Option<&rbr_render::GenericHudAtlas>,
    ) -> bool {
        if self.retail_fe.enabled {
            return crate::retail_frontend::handle_retail_mouse_move(self, viewport, mx, my, generic);
        }
        let overlay = self.to_overlay_state();
        let hit = menu_hit_test(viewport, (mx, my), &overlay);
        let (next_tab, next_row) = match hit {
            MenuHit::Tab(t) => (Some(t), None),
            MenuHit::StageRow(i) => (None, Some((MenuFocusPane::Stages, i))),
            MenuHit::CarRow(i) => (None, Some((MenuFocusPane::Cars, i))),
            MenuHit::PanelRow(i) => (None, Some((MenuFocusPane::Stages, i))),
            MenuHit::PanelSubTab(_) | MenuHit::None | MenuHit::FooterLaunch => (None, None),
        };
        let changed = self.hovered_tab != next_tab || self.hovered_row != next_row;
        self.hovered_tab = next_tab;
        self.hovered_row = next_row;
        changed
    }

    /// Scrolls the active list on the current launcher tab by `delta_rows` (`< 0` = up, `> 0` = down).
    /// Returns `true` when the active selection changed.
    pub fn handle_mouse_wheel(&mut self, delta_rows: isize) -> bool {
        if self.retail_fe.enabled {
            return crate::retail_frontend::handle_retail_mouse_wheel(self, delta_rows);
        }
        if delta_rows == 0 || self.is_capturing_input() {
            return false;
        }
        let clamp_step = |cur: usize, len: usize| -> usize {
            if len == 0 {
                0
            } else {
                (cur as isize + delta_rows).clamp(0, (len - 1) as isize) as usize
            }
        };
        match self.active_tab {
            MenuTab::SingleStage => {
                if let Some((pane, _)) = self.hovered_row {
                    self.focus = pane;
                }
                let prev = (self.selected_stage, self.selected_car);
                self.move_single_stage_selection(delta_rows);
                (self.selected_stage, self.selected_car) != prev
            }
            MenuTab::Rally => {
                let active_name = self.active_profile_name().to_string();
                if let Some(camp) = self.active_campaign.as_ref()
                    && camp.player_name == active_name
                    && let Some(sp) = camp.active_service_park.as_ref()
                {
                    let row_count = if !sp.items.is_empty() && !sp.repair_in_progress {
                        sp.items.len() + 2
                    } else {
                        sp.items.len()
                    };
                    let prev = self.selected_service_item;
                    self.selected_service_item = clamp_step(prev, row_count);
                    self.selected_service_item != prev
                } else if self.active_hotseat.is_none()
                    && !self.campaign_visible_for_active_profile()
                {
                    let prev = self.selected_rally_idx;
                    self.selected_rally_idx = clamp_step(prev, self.season.rallies.len());
                    self.selected_rally_idx != prev
                } else {
                    false
                }
            }
            MenuTab::School => {
                let prev = self.selected_lesson;
                self.selected_lesson = clamp_step(prev, self.school.lessons.len());
                self.selected_lesson != prev
            }
            MenuTab::Garage => {
                let prev = self.selected_setup_row;
                self.selected_setup_row = clamp_step(prev, self.garage_row_count());
                self.selected_setup_row != prev
            }
            MenuTab::Controls => match self.controls_sub_page {
                ControlsSubPage::GeneralAndKeys => {
                    let prev = self.selected_control_row;
                    self.selected_control_row = clamp_step(prev, CONTROLS_ROW_COUNT);
                    self.selected_control_row != prev
                }
                ControlsSubPage::SimRigAndAxes => {
                    let prev = self.selected_simrig_row;
                    self.selected_simrig_row = clamp_step(prev, SIMRIG_ROW_COUNT);
                    self.selected_simrig_row != prev
                }
                ControlsSubPage::Telemetry => {
                    let prev = self.selected_telemetry_row;
                    self.selected_telemetry_row = clamp_step(prev, TELEMETRY_ROW_COUNT);
                    self.selected_telemetry_row != prev
                }
                ControlsSubPage::AudioAndHud => {
                    let prev = self.selected_audio_hud_row;
                    self.selected_audio_hud_row = clamp_step(prev, AUDIO_HUD_ROW_COUNT);
                    self.selected_audio_hud_row != prev
                }
                ControlsSubPage::CameraFfbFilters => {
                    let prev = self.selected_camera_ffb_row;
                    self.selected_camera_ffb_row = clamp_step(prev, CAMERA_FFB_ROW_COUNT);
                    self.selected_camera_ffb_row != prev
                }
                ControlsSubPage::DisplayPlugins => {
                    let prev = self.selected_display_plugins_row;
                    self.selected_display_plugins_row = clamp_step(prev, 22);
                    self.selected_display_plugins_row != prev
                }
                ControlsSubPage::Credits => {
                    let count = self.credits_doc.as_ref().map_or(0, CreditsDocument::page_count);
                    if count == 0 {
                        false
                    } else {
                        let prev = self.credits_page;
                        self.credits_page = clamp_step(prev, count);
                        if self.credits_page != prev {
                            self.credits_timer_s = 0.0;
                            true
                        } else {
                            false
                        }
                    }
                }
            },
            MenuTab::Replays => {
                let prev = self.selected_replay_row;
                self.selected_replay_row = clamp_step(prev, self.replay_items.len());
                self.selected_replay_row != prev
            }
        }
    }

    /// Handles a left mouse click inside the launcher/retail menu (headless/test convenience).
    #[cfg(test)]
    pub fn handle_mouse_click(
        &mut self,
        viewport: (u32, u32),
        mx: f32,
        my: f32,
        can_resume: bool,
    ) -> (MenuCommand, bool) {
        self.handle_mouse_click_with_atlas(viewport, mx, my, can_resume, None)
    }

    /// Handles a left mouse click using the active `GenericHudAtlas` for 1:1 retail bitmap font
    /// footer hit-test parity (`T4A-R1-1`).
    pub fn handle_mouse_click_with_atlas(
        &mut self,
        viewport: (u32, u32),
        mx: f32,
        my: f32,
        can_resume: bool,
        generic: Option<&rbr_render::GenericHudAtlas>,
    ) -> (MenuCommand, bool) {
        if self.cancel_active_capture() {
            return (MenuCommand::None, true);
        }
        if self.retail_fe.enabled {
            return crate::retail_frontend::handle_retail_mouse_click(
                self, viewport, mx, my, can_resume, generic,
            );
        }
        let overlay = self.to_overlay_state();
        let hit = menu_hit_test(viewport, (mx, my), &overlay);
        if !matches!(hit, MenuHit::None) {
            self.status_message = None;
        }
        match hit {
            MenuHit::Tab(tab) => {
                self.active_tab = tab;
                self.hovered_row = None;
                if tab == MenuTab::Garage {
                    self.reload_setup_for_selected_car();
                } else if tab == MenuTab::Replays {
                    self.refresh_replay_browser();
                }
                (MenuCommand::None, true)
            }
            MenuHit::PanelSubTab(idx) => {
                if self.active_tab == MenuTab::Controls {
                    self.controls_sub_page = ControlsSubPage::from_index(idx);
                    self.hovered_row = None;
                    (MenuCommand::None, true)
                } else if self.active_tab == MenuTab::Garage {
                    self.garage_sub_page = GarageSubPage::from_index(idx);
                    self.selected_setup_row = 0;
                    self.hovered_row = None;
                    (MenuCommand::None, true)
                } else if self.active_tab == MenuTab::Rally {
                    self.rally_sub_page = RallySubPage::from_index(idx);
                    if self.rally_sub_page == RallySubPage::TrophyRoom {
                        self.refresh_trophy_cabinet();
                    }
                    self.hovered_row = None;
                    (MenuCommand::None, true)
                } else {
                    (MenuCommand::None, false)
                }
            }
            MenuHit::StageRow(idx) => {
                let already = self.selected_stage == idx && self.focus == MenuFocusPane::Stages;
                self.focus = MenuFocusPane::Stages;
                if idx < self.catalog.stages.len() {
                    self.set_selected_stage(idx);
                }
                if already {
                    (self.handle_single_stage_key(KeyCode::Enter), true)
                } else {
                    (MenuCommand::None, true)
                }
            }
            MenuHit::CarRow(idx) => {
                let already = self.selected_car == idx && self.focus == MenuFocusPane::Cars;
                self.focus = MenuFocusPane::Cars;
                if idx < self.catalog.cars.len() {
                    self.selected_car = idx;
                    self.reload_setup_for_selected_car();
                }
                if already {
                    (self.handle_single_stage_key(KeyCode::Enter), true)
                } else {
                    (MenuCommand::None, true)
                }
            }
            MenuHit::PanelRow(idx) => {
                let cmd = match self.active_tab {
                    MenuTab::Rally => {
                        if self.rally_sub_page == RallySubPage::TrophyRoom {
                            // Map flat visible row index into current wall's `(shelf_idx, col_idx)`.
                            let mut rem = idx;
                            for (si, shelf) in self.trophy_cabinet.current_wall().shelves.iter().enumerate() {
                                if rem < shelf.slots.len() {
                                    let w = self.trophy_cabinet.wall_idx;
                                    self.trophy_cabinet.set_cursor(w, si, rem);
                                    break;
                                }
                                rem -= shelf.slots.len();
                            }
                            MenuCommand::None
                        } else {
                        let active_name = self.active_profile_name().to_string();
                        if let Some(camp) = self.active_campaign.as_mut()
                            && camp.player_name == active_name
                            && let Some(sp) = camp.active_service_park.as_mut()
                        {
                            let has_action_rows = !sp.items.is_empty() && !sp.repair_in_progress;
                            let row_count = if has_action_rows {
                                sp.items.len() + 2
                            } else {
                                sp.items.len()
                            };
                            self.selected_service_item = idx.min(row_count.saturating_sub(1));
                            if has_action_rows && self.selected_service_item == sp.items.len() + 1 {
                                self.handle_rally_key(KeyCode::Enter)
                            } else {
                                if !sp.repair_in_progress {
                                    if has_action_rows && self.selected_service_item == sp.items.len() {
                                        let chosen = sp.apply_mechanics_advice();
                                        let used_min = sp.selected_repair_time_s() / 60.0;
                                        self.status_message = Some(format!(
                                            "MANAGER ADVICE: {chosen} PART(S) QUEUED ({used_min:.1} MIN)"
                                        ));
                                    } else {
                                        sp.toggle_item(self.selected_service_item);
                                    }
                                }
                                MenuCommand::None
                            }
                        } else if self.active_hotseat.is_some()
                            || self.campaign_visible_for_active_profile()
                        {
                            self.handle_rally_key(KeyCode::Enter)
                        } else {
                            let already = self.selected_rally_idx == idx;
                            self.selected_rally_idx =
                                idx.min(self.season.rallies.len().saturating_sub(1));
                            if already {
                                self.handle_rally_key(KeyCode::Enter)
                            } else {
                                MenuCommand::None
                            }
                        }
                        }
                    }
                    MenuTab::School => {
                        let already = self.selected_lesson == idx;
                        self.selected_lesson =
                            idx.min(self.school.lessons.len().saturating_sub(1));
                        if already {
                            self.handle_school_key(KeyCode::Enter)
                        } else {
                            MenuCommand::None
                        }
                    }
                    MenuTab::Garage => {
                        let max_row = self.garage_row_count().saturating_sub(1);
                        let already = self.selected_setup_row == idx;
                        self.selected_setup_row = idx.min(max_row);
                        if already || self.is_garage_toggle_or_selector_row(self.selected_setup_row)
                        {
                            self.handle_garage_key(KeyCode::ArrowRight, can_resume)
                        } else {
                            MenuCommand::None
                        }
                    }
                    MenuTab::Controls => match self.controls_sub_page {
                        ControlsSubPage::GeneralAndKeys => {
                            let max_row = CONTROLS_ROW_COUNT - 1;
                            let already = self.selected_control_row == idx;
                            self.selected_control_row = idx.min(max_row);
                            if self.selected_control_row >= CONTROL_KEYBIND_ROW_START
                                || self.selected_control_row == CONTROL_ROW_GAME_ROOT
                            {
                                self.handle_controls_key(KeyCode::Enter, can_resume)
                            } else if already
                                || matches!(
                                    self.selected_control_row,
                                    9..=CONTROL_ROW_HUD_PRESET
                                        | CONTROL_ROW_HUD_TIMER..=CONTROL_ROW_HUD_RBRHUD
                                )
                            {
                                self.handle_controls_key(KeyCode::ArrowRight, can_resume)
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::SimRigAndAxes => {
                            let already = self.selected_simrig_row == idx;
                            self.selected_simrig_row = idx.min(SIMRIG_ROW_COUNT - 1);
                            let r = self.selected_simrig_row;
                            if (r < 20 && r.is_multiple_of(4))
                                || (SIMRIG_ROW_GATE_START..SIMRIG_ROW_COUNT).contains(&r)
                            {
                                self.handle_controls_simrig_key(KeyCode::Enter, can_resume)
                            } else if already
                                || (r < 20 && r % 4 == 3)
                                || matches!(
                                    r,
                                    SIMRIG_ROW_HSHIFTER_ENABLED
                                        | SIMRIG_ROW_HSHIFTER_MODE
                                        | SIMRIG_ROW_HSHIFTER_AUTO_NEUTRAL
                                        | SIMRIG_ROW_HSHIFTER_DOGLEG
                                        | SIMRIG_ROW_CLUTCH_BITE_MODE
                                )
                            {
                                self.handle_controls_simrig_key(KeyCode::ArrowRight, can_resume)
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::Telemetry => {
                            let already = self.selected_telemetry_row == idx;
                            self.selected_telemetry_row = idx.min(TELEMETRY_ROW_COUNT - 1);
                            let r = self.selected_telemetry_row;
                            if r == TELEM_ROW_OUTPUT_DIR {
                                self.handle_controls_telemetry_key(KeyCode::Enter, can_resume)
                            } else if matches!(
                                r,
                                TELEM_ROW_UDP_ENABLED
                                    | TELEM_ROW_UDP_RATE
                                    | TELEM_ROW_RECORD_TSV
                                    | TELEM_ROW_RECORD_MOTEC
                                    | TELEM_ROW_RECORD_RATE
                                    | TELEM_ROW_COCKPIT_FOV_OVERRIDE
                                    | TELEM_ROW_COCKPIT_FOV_DEG
                                    | TELEM_ROW_COCKPIT_WHEEL
                                    | TELEM_ROW_COCKPIT_WIPERS
                                    | TELEM_ROW_COCKPIT_WINDSCREEN
                                    | TELEM_ROW_PAUSE_FREEZE_CLEAN
                            ) {
                                self.handle_controls_telemetry_key(KeyCode::ArrowRight, can_resume)
                            } else if already
                                && matches!(r, TELEM_ROW_UDP_HOST | TELEM_ROW_UDP_PORT)
                            {
                                self.handle_controls_telemetry_key(KeyCode::Enter, can_resume)
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::AudioAndHud => {
                            let already = self.selected_audio_hud_row == idx;
                            self.selected_audio_hud_row = idx.min(AUDIO_HUD_ROW_COUNT - 1);
                            if already || self.selected_audio_hud_row >= AUDIO_HUD_ROW_OSND_INCAR {
                                self.handle_controls_audio_hud_key(KeyCode::ArrowRight, can_resume)
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::CameraFfbFilters => {
                            let already = self.selected_camera_ffb_row == idx;
                            self.selected_camera_ffb_row = idx.min(CAMERA_FFB_ROW_COUNT - 1);
                            if matches!(
                                self.selected_camera_ffb_row,
                                CAM_FFB_ROW_FF_TEST | CAM_FFB_ROW_RESET_FILTERS
                            ) {
                                self.handle_controls_camera_ffb_key(KeyCode::Enter, can_resume)
                            } else if already
                                || matches!(
                                    self.selected_camera_ffb_row,
                                    CAM_FFB_ROW_RIGID_FOLLOW
                                        | CAM_FFB_ROW_FRCFEEDBK
                                        | CAM_FFB_ROW_DIRECTION
                                        | CAM_FFB_ROW_AUTOCENTER
                                        | CAM_FFB_ROW_DEF_GEARS
                                        | CAM_FFB_ROW_NEUTRAL_LOCK
                                        | CAM_FFB_ROW_CLUTCH_HELP
                                        | CAM_FFB_ROW_GEAR_PROT
                                        | CAM_FFB_ROW_ENABLE_FILTERS
                                )
                            {
                                self.handle_controls_camera_ffb_key(KeyCode::ArrowRight, can_resume)
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::DisplayPlugins => {
                            let already = self.selected_display_plugins_row == idx;
                            self.selected_display_plugins_row = idx.min(21);
                            if matches!(self.selected_display_plugins_row, 6 | 21) {
                                self.handle_controls_display_plugins_key(KeyCode::Enter, can_resume)
                            } else if already
                                || matches!(
                                    self.selected_display_plugins_row,
                                    0 | 2 | 7 | 9 | 10 | 11 | 12 | 14 | 18 | 19
                                )
                            {
                                self.handle_controls_display_plugins_key(
                                    KeyCode::ArrowRight,
                                    can_resume,
                                )
                            } else {
                                MenuCommand::None
                            }
                        }
                        ControlsSubPage::Credits => {
                            let count =
                                self.credits_doc.as_ref().map_or(0, CreditsDocument::page_count);
                            if count > 0 {
                                self.credits_page = idx.min(count - 1);
                                self.credits_timer_s = 0.0;
                            }
                            MenuCommand::None
                        }
                    },
                    MenuTab::Replays => {
                        let already = self.selected_replay_row == idx;
                        self.selected_replay_row =
                            idx.min(self.replay_items.len().saturating_sub(1));
                        if already {
                            self.handle_replays_key(KeyCode::Enter)
                        } else {
                            MenuCommand::None
                        }
                    }
                    MenuTab::SingleStage => MenuCommand::None,
                };
                (cmd, true)
            }
            MenuHit::FooterLaunch => (self.handle_key(KeyCode::Enter, can_resume), true),
            MenuHit::None => (MenuCommand::None, false),
        }
    }

    /// Builds a retail-style Post-Stage Sector Splits, Rally/Hotseat Leaderboard & AI Bulletin overlay.
    #[cfg(test)]
    #[must_use]
    pub fn build_post_stage_results(
        &self,
        res: &StageResult,
        stage_spec: &str,
        stage_name: &str,
        launching_profile_name: Option<&str>,
    ) -> PostStageResultsOverlay {
        self.build_post_stage_results_for_car(
            res,
            stage_spec,
            stage_name,
            launching_profile_name,
            None,
        )
    }

    /// Builds a Post-Stage overlay resolving `CAR PB` / `CLASS PB` against the actually driven
    /// `driven_car_sgc` (falling back to `self.current_car()` only when `None`; `D1-13`).
    #[must_use]
    pub fn build_post_stage_results_for_car(
        &self,
        res: &StageResult,
        stage_spec: &str,
        stage_name: &str,
        launching_profile_name: Option<&str>,
        driven_car_sgc: Option<&str>,
    ) -> PostStageResultsOverlay {
        let mut standings_rows = Vec::new();
        let mut bulletins = Vec::new();
        let standings_title;
        let title;
        let retired_reason = res.retired_reason;
        let dnf_label = self.tr_ui("DNF_ABREV", "DNF");

        match self.active_run_mode {
            ActiveRunMode::RallyCampaign => {
                title = if retired_reason.is_some() {
                    format!("STAGE RETIRED // {dnf_label}")
                } else {
                    self.tr_ui("HT_STAGE_RES", "STAGE COMPLETE // CHAMPIONSHIP")
                };
                standings_title = self.tr_ui("OVERALLSTAND", "OVERALL RALLY STANDINGS");
                if let Some(camp) = &self.active_campaign {
                    for (rank, st) in camp.standings.iter().take(7).enumerate() {
                        let right = if st.retired {
                            self.tr_ui("DNF_ABREV", "DNF")
                        } else {
                            format_stage_time(st.total_time_s)
                        };
                        let tone = if st.is_player {
                            MenuTone::Heading
                        } else if st.retired {
                            MenuTone::Danger
                        } else {
                            MenuTone::Normal
                        };
                        standings_rows.push((
                            format!("{:2}. {}", rank + 1, st.driver_name.to_uppercase()),
                            right,
                            tone,
                        ));
                    }
                    for b in camp.last_stage_bulletins.iter().take(3) {
                        bulletins.push(b.headline.clone());
                    }
                }
            }
            ActiveRunMode::Hotseat => {
                title = if retired_reason.is_some() {
                    format!("STAGE RETIRED // {dnf_label}")
                } else {
                    self.tr_ui("HT_STAGE_RES", "STAGE COMPLETE // HOTSEAT & RBC")
                };
                standings_title = self.tr_ui("OVERALLSTAND", "HOTSEAT / RBC LEADERBOARD");
                if let Some(hs) = &self.active_hotseat {
                    for (rank, d) in hs.sorted_standings().iter().take(6).enumerate() {
                        let right = if d.retired {
                            "DNF".to_string()
                        } else {
                            d.last_stage_time_s
                                .map_or_else(|| "WAITING".to_string(), format_stage_time)
                        };
                        let tone = if d.retired {
                            MenuTone::Danger
                        } else if d.is_richard_burns_par {
                            MenuTone::Heading
                        } else if d.last_stage_time_s.is_some() {
                            MenuTone::Good
                        } else {
                            MenuTone::Muted
                        };
                        standings_rows.push((
                            format!("{:2}. {}", rank + 1, d.name.to_uppercase()),
                            right,
                            tone,
                        ));
                    }
                }
            }
            ActiveRunMode::RallySchool { lesson_idx } => {
                title = match &self.last_school_outcome {
                    Some(SchoolAttemptOutcome::Failed(_)) => {
                        if self.locale_code == LocaleCode::Eng {
                            "RALLY SCHOOL EVALUATION // FAILED".to_string()
                        } else {
                            format!(
                                "{} // {}",
                                self.tr_ui("PERF_EVAL", "RALLY SCHOOL EVALUATION"),
                                self.tr_ui("LESFAIL", "FAILED")
                            )
                        }
                    }
                    None if retired_reason.is_some() => {
                        if self.locale_code == LocaleCode::Eng {
                            "RALLY SCHOOL EVALUATION // FAILED".to_string()
                        } else {
                            format!(
                                "{} // {}",
                                self.tr_ui("PERF_EVAL", "RALLY SCHOOL EVALUATION"),
                                self.tr_ui("LESFAIL", "FAILED")
                            )
                        }
                    }
                    _ => self.tr_ui("PERF_EVAL", "RALLY SCHOOL EVALUATION"),
                };
                standings_title = self.tr_ui("RALLY_SCHOOL", "LESSON TARGETS & MEDALS");
                if let Some(l) = self.school.lessons.get(lesson_idx) {
                    if l.gold_time_s > 0.0 || l.silver_time_s > 0.0 {
                        standings_rows.push((
                            self.tr_ui("GOLD", "GOLD MEDAL TARGET"),
                            format_stage_time(l.gold_time_s),
                            MenuTone::Heading,
                        ));
                        standings_rows.push((
                            self.tr_ui("SILVER", "SILVER MEDAL TARGET"),
                            format_stage_time(l.silver_time_s),
                            MenuTone::Accent,
                        ));
                    }
                    match &self.last_school_outcome {
                        Some(SchoolAttemptOutcome::Failed(_)) => {
                            standings_rows.push((
                                self.tr_ui("PERF_EVAL", "ATTEMPT RESULT"),
                                self.tr_ui("LESFAIL", "FAILED"),
                                MenuTone::Danger,
                            ));
                        }
                        Some(SchoolAttemptOutcome::Medal(SchoolMedal::None)) => {
                            standings_rows.push((
                                self.tr_ui("PERF_EVAL", "ATTEMPT RESULT"),
                                self.tr_ui("NONE", "NO MEDAL"),
                                MenuTone::Warning,
                            ));
                        }
                        Some(SchoolAttemptOutcome::Medal(m)) => {
                            standings_rows.push((
                                self.tr_ui("LESPASS", "YOUR AWARDED MEDAL"),
                                self.tr_medal(*m),
                                MenuTone::Good,
                            ));
                        }
                        None if retired_reason.is_some() => {
                            standings_rows.push((
                                self.tr_ui("PERF_EVAL", "ATTEMPT RESULT"),
                                self.tr_ui("LESFAIL", "FAILED"),
                                MenuTone::Danger,
                            ));
                        }
                        None => {
                            standings_rows.push((
                                self.tr_ui("LESPASS", "YOUR AWARDED MEDAL"),
                                self.tr_medal(l.medal),
                                MenuTone::Good,
                            ));
                        }
                    }
                    // Retail `PERF_EVAL` per-gate (`0x00497e70`) & per-speed-zone (`0x005a11b0`)
                    // scorecard rows + `CFailedSchoolExplanationUI` (`0x00542330`) & `CSchoolAwardUI`
                    // / `CRSEndTrialUI` / `CRSEndRideUI` coaching, comments, unlocks & diplomas!
                    if let Some(report) = self
                        .last_school_report
                        .as_ref()
                        .filter(|r| r.lesson_idx == lesson_idx)
                    {
                        for row in &report.gate_rows {
                            let lbl = self.tr_ui(row.label_key, row.default_label);
                            let st_lbl = self.tr_ui(
                                row.status.bstrings_key(),
                                row.status.default_label(),
                            );
                            let tone = match row.status {
                                SchoolCriterionStatus::Perfect => MenuTone::Heading,
                                SchoolCriterionStatus::Pass => MenuTone::Good,
                                SchoolCriterionStatus::Early | SchoolCriterionStatus::Late => {
                                    MenuTone::Warning
                                }
                                SchoolCriterionStatus::Failed => MenuTone::Danger,
                                SchoolCriterionStatus::Pending | SchoolCriterionStatus::Active => {
                                    MenuTone::Muted
                                }
                            };
                            standings_rows.push((lbl, st_lbl, tone));
                        }
                        for zrow in &report.speed_zone_rows {
                            let lbl = format!("KEEP TO {:.0} KPH", zrow.target_speed_kmh);
                            let st_lbl = self.tr_ui(
                                zrow.status.bstrings_key(),
                                zrow.status.default_label(),
                            );
                            let tone = match zrow.status {
                                SchoolCriterionStatus::Perfect => MenuTone::Heading,
                                SchoolCriterionStatus::Pass => MenuTone::Good,
                                SchoolCriterionStatus::Failed => MenuTone::Danger,
                                _ => MenuTone::Warning,
                            };
                            standings_rows.push((lbl, st_lbl, tone));
                        }
                        // Synchronized instructor comment (`SCOM_FAIL/OK/PERF1..4`) matching Ogg VO.
                        let comment = self.tr_ui(report.comment_bstrings_key, "");
                        if !comment.is_empty() {
                            bulletins.push(comment);
                        }
                        if report.grade_0_4 == 0 {
                            for fk in &report.failure_keys {
                                let txt = self.tr_ui(fk, fk);
                                if !txt.is_empty() && !bulletins.contains(&txt) {
                                    bulletins.push(txt);
                                }
                            }
                        } else {
                            let status_txt = self.tr_ui(report.status_bstrings_key, "");
                            if !status_txt.is_empty() {
                                bulletins.push(status_txt);
                            }
                            if let Some(next_idx) = report.unlocked_lesson_idx
                                && let Some(next_l) = self.school.lessons.get(next_idx)
                            {
                                bulletins.push(format!(
                                    "UNLOCKED LESSON: {} {}",
                                    next_l.code,
                                    next_l.title.to_uppercase()
                                ));
                            }
                            if let Some(sid) = report.unlocked_stage_id {
                                let st_name = self
                                    .catalog
                                    .stages
                                    .iter()
                                    .find(|s| parse_track_id_from_spec(&s.spec) == sid)
                                    .map_or_else(
                                        || format!("STAGE #{sid}"),
                                        |s| s.display_name.to_uppercase(),
                                    );
                                bulletins.push(format!("UNLOCKED STAGE: {st_name}"));
                            }
                            if report.unlocked_car_slot.is_some() {
                                bulletins.push("UNLOCKED CAR: SUBARU IMPREZA 2000".to_string());
                            }
                            if let Some((track, med)) = report.awarded_diploma {
                                let dip_lbl = self.tr_ui(
                                    track.bstrings_key(),
                                    match track {
                                        rbr_gameplay::SchoolDiplomaTrack::Basic => "BASIC DIPLOMA",
                                        rbr_gameplay::SchoolDiplomaTrack::Advanced => {
                                            "ADVANCED DIPLOMA"
                                        }
                                    },
                                );
                                bulletins.push(format!("{dip_lbl}: {}", self.tr_medal(med)));
                            }
                        }
                    }
                }
            }
            ActiveRunMode::RichardBurnsChallenge { stage_id } => {
                let par_opt = self.rbc_times.get(stage_id);
                let won = retired_reason.is_none()
                    && par_opt.is_some_and(|p| res.total_time_s <= p.finish_s);
                title = if retired_reason.is_some() {
                    format!("RICHARD BURNS CHALLENGE // {dnf_label}")
                } else if won {
                    self.tr_ui("RB_WIN", "RICHARD BURNS CHALLENGE // WIN!")
                } else {
                    self.tr_ui("RB_LOSE", "RICHARD BURNS CHALLENGE // TRY AGAIN")
                };
                standings_title = self.tr_ui("RB_CHALLENGE", "RICHARD BURNS BENCHMARK");
                let driver_label = launching_profile_name
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| self.active_profile_name());
                standings_rows.push((
                    driver_label.to_uppercase(),
                    if retired_reason.is_some() {
                        dnf_label.clone()
                    } else {
                        format_stage_time(res.total_time_s)
                    },
                    if won {
                        MenuTone::Good
                    } else {
                        MenuTone::Danger
                    },
                ));
                if let Some(par) = par_opt {
                    standings_rows.push((
                        "RICHARD BURNS FINISH".to_string(),
                        format_stage_time(par.finish_s),
                        MenuTone::Heading,
                    ));
                    if retired_reason.is_none() {
                        let diff = res.total_time_s - par.finish_s;
                        standings_rows.push((
                            "DELTA VS RICHARD BURNS".to_string(),
                            format!("{diff:+.2}S"),
                            if diff <= 0.0 {
                                MenuTone::Good
                            } else {
                                MenuTone::Warning
                            },
                        ));
                    }
                    standings_rows.push((
                        "RB SPLIT 1 / SPLIT 2".to_string(),
                        format!(
                            "{} / {}",
                            format_stage_time(par.cp1_s),
                            format_stage_time(par.cp2_s)
                        ),
                        MenuTone::Normal,
                    ));
                }
            }
            ActiveRunMode::SingleStage => {
                title = if retired_reason.is_some() {
                    format!("STAGE RETIRED // {dnf_label}")
                } else {
                    self.tr_ui("HT_STAGE_RES", "STAGE COMPLETE // TIMING SHEET")
                };
                standings_title = self.tr_ui("OVERALLSTAND", "STAGE BENCHMARKS");
                let stage_id = parse_track_id_from_spec(stage_spec);
                let driver_label = launching_profile_name
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| self.active_profile_name());
                standings_rows.push((
                    format!("1. {}", driver_label.to_uppercase()),
                    if retired_reason.is_some() {
                        dnf_label.clone()
                    } else {
                        format_stage_time(res.total_time_s)
                    },
                    if retired_reason.is_some() {
                        MenuTone::Danger
                    } else {
                        MenuTone::Heading
                    },
                ));
                if let Some(pb) = self.records.get(stage_spec) {
                    standings_rows.push((
                        self.tr_ui("PERSONALBEST", "PERSONAL BEST"),
                        format_stage_time(pb.best_time_s),
                        MenuTone::Good,
                    ));
                }
                let driven_car = driven_car_sgc
                    .and_then(|sgc| {
                        self.catalog
                            .cars
                            .iter()
                            .find(|c| c.sgc_rel_path.eq_ignore_ascii_case(sgc))
                    })
                    .or_else(|| self.current_car());
                if let Some(car) = driven_car {
                    if let Some(car_pb) = self
                        .race_history
                        .best_for_stage_and_car(stage_spec, &car.folder_name)
                    {
                        standings_rows.push((
                            format!("CAR PB ({})", car.display_name.to_uppercase()),
                            format_stage_time(car_pb.finish_time_s),
                            MenuTone::Good,
                        ));
                    }
                    if let Some(cls_pb) = self
                        .race_history
                        .best_for_stage_and_class(stage_spec, &car.meta.fia_class)
                    {
                        standings_rows.push((
                            format!("CLASS PB ({})", car.meta.fia_class.to_uppercase()),
                            format_stage_time(cls_pb.finish_time_s),
                            MenuTone::Accent,
                        ));
                    }
                }
                if let Some(rbc) = self.rbc_times.get(stage_id) {
                    standings_rows.push((
                        "RICHARD BURNS (RBC)".to_string(),
                        format_stage_time(rbc.finish_s),
                        MenuTone::Accent,
                    ));
                }
                let pack = self.active_ai_theme();
                let theme_tag = if pack.is_stock {
                    "STOCK".to_string()
                } else {
                    format!("{} L{}", pack.id.to_uppercase(), self.ai_difficulty_level)
                };
                if let Some(par) = self.par_times.get(stage_id) {
                    standings_rows.push((
                        format!("AI PAR ({theme_tag})"),
                        format_stage_time(par.finish_s),
                        MenuTone::Normal,
                    ));
                } else if let Some(st) = self
                    .catalog
                    .stages
                    .iter()
                    .find(|s| s.spec.eq_ignore_ascii_case(stage_spec))
                {
                    let ratio = self.ai_theme_catalog.pace_ratio_for(
                        &pack.id,
                        self.ai_difficulty_level,
                        &self.times_ini_fallback,
                    );
                    let est_par = synthesize_stage_par_time_s(
                        st.length_km,
                        self.catalog.stage_surface_hint(st),
                        ratio,
                    );
                    standings_rows.push((
                        format!("AI PAR EST ({theme_tag})"),
                        format_stage_time(est_par),
                        MenuTone::Normal,
                    ));
                }
            }
        }

        if let Some(note) = &self.last_finish_note {
            bulletins.insert(0, note.clone());
        }

        if bulletins.is_empty() {
            if res.false_start {
                bulletins.push("JUMP START PENALTY (+10.0S) RECORDED AT START BEAM".to_string());
            }
            if res.tyres_changed > 0 {
                bulletins.push(format!(
                    "SPARE TYRE CHANGE ON STAGE: {} WHEEL(S) REPLACED",
                    res.tyres_changed
                ));
            }
            if res.resets_count > 0 {
                bulletins.push(format!(
                    "MARSHAL RECOVERY (CALL FOR HELP) USED {} TIME(S)",
                    res.resets_count
                ));
            }
        }

        let mut mode_badges = Vec::new();
        if let Some(reason) = retired_reason {
            mode_badges.push((reason.label().to_string(), MenuTone::Danger));
        }

        PostStageResultsOverlay {
            title,
            stage_name: stage_name.to_uppercase(),
            mode_badges,
            raw_time: format_stage_time(res.raw_time_s),
            penalties: if res.penalties_s > 0.0 {
                format!("+{:.1}S", res.penalties_s)
            } else {
                "0.0S".to_string()
            },
            total_time: if retired_reason.is_some() {
                dnf_label
            } else {
                format_stage_time(res.total_time_s)
            },
            split1: res
                .split1_s
                .map_or_else(|| "--:--.--".to_string(), format_stage_time),
            split2: res
                .split2_s
                .map_or_else(|| "--:--.--".to_string(), format_stage_time),
            max_speed: if self.hud_config.metric_units {
                format!("{:.0} KM/H", res.max_speed_kmh)
            } else {
                format!("{:.0} MPH", res.max_speed_kmh * 0.621_371_2)
            },
            standings_title,
            standings_rows,
            bulletins,
            footer_hint: if self.locale_code == LocaleCode::Eng {
                "[ENTER] CONTINUE TO MENU   [R] RESTART STAGE   [ESC] PAUSE".to_string()
            } else {
                format!(
                    "[ENTER] {}   [R] {}   [ESC] {}",
                    self.tr_ui("CONTINUE", "CONTINUE"),
                    self.tr_ui("RESTART", "RESTART"),
                    self.tr_ui("PAUSED", "PAUSE")
                )
            },
            center_menu_4_3: self.center_menu_4_3,
            retail_style: self.retail_fe.enabled,
        }
    }

    /// Per-profile Rally School sidecar (`<saves_dir>/profiles/<canonical_stem>.school.ini`)
    /// isolating optional per-lesson `best_time_s` to the active profile (`R1-A6-5`), while retail
    /// `CProfile+0x424` (`school_medals[17]` in `.pro`) remains authoritative for medals.
    fn active_profile_school_sidecar_path(&self) -> Option<PathBuf> {
        let prof = self.active_profile()?;
        let pro_name = prof.canonical_rbr_filename(0);
        let stem = pro_name
            .strip_suffix(".pro")
            .or_else(|| pro_name.strip_suffix(".rbr"))
            .unwrap_or(&pro_name);
        Some(
            self.saves_dir
                .join("profiles")
                .join(format!("{stem}.school.ini")),
        )
    }

    /// Syncs `self.school.lessons[0..17]` strictly to the active profile (`RBR!0x00599790`,
    /// `CProfile+0x424`, `A6-O6-3`, `R1-A6-5`): clears all in-memory medals & `best_time_s`,
    /// loads only the active profile's `.school.ini` sidecar (if any), and overlays authoritative
    /// `.pro` `school_medals[17]` so switching profiles never leaks or erases another profile's times.
    pub(crate) fn sync_school_from_active_profile(&mut self) {
        for lesson in &mut self.school.lessons {
            lesson.medal = SchoolMedal::None;
            lesson.best_time_s = None;
        }
        if let Some(sidecar) = self.active_profile_school_sidecar_path() {
            self.school.load_progress(&sidecar);
        }
        let medals = self
            .active_profile()
            .map_or([0u8; 17], |p| p.school_medals);
        for (lesson, &grade) in self.school.lessons.iter_mut().zip(medals.iter()) {
            let decoded = SchoolMedal::from_retail_grade_0_4(grade);
            lesson.medal = decoded;
            if decoded == SchoolMedal::None {
                lesson.best_time_s = None;
            }
        }
    }

    /// Writes `self.school.lessons[0..17].medal` monotonically (`max`) into the active profile's
    /// `school_medals` (`RBR!0x00599740`, `CProfile+0x424`, `A6-O6-3`) before saving `.pro` and
    /// refreshing the Trophy Room cabinet.
    fn sync_school_to_active_profile(&mut self) {
        if let Some(prof) = self.profiles.get_mut(self.selected_profile) {
            for (slot, lesson) in prof.school_medals.iter_mut().zip(self.school.lessons.iter()) {
                let g = lesson.medal.retail_grade_0_4();
                if g > *slot {
                    *slot = g;
                }
            }
        }
    }

    /// Refreshes the 8-wall / 151-award `CTrophyRoom` cabinet from active profile medals,
    /// `StageRecordBook`, and campaign finishes while keeping the active cursor position.
    pub fn refresh_trophy_cabinet(&mut self) {
        let medals = self
            .active_profile()
            .map_or([0u8; 17], |p| p.school_medals);
        let prev_wall = self.trophy_cabinet.wall_idx;
        let prev_shelf = self.trophy_cabinet.shelf_idx;
        let prev_col = self.trophy_cabinet.col_idx;
        let mut cab = build_trophy_cabinet_from_menu_state(
            &medals,
            &self.records,
            &self.par_times,
            self.active_campaign.as_ref(),
        );
        cab.set_cursor(prev_wall, prev_shelf, prev_col);
        self.trophy_cabinet = cab;
    }

    /// Active player camera slot index (`0..4`): returns the active Hotseat driver index when
    /// running a Hotseat turn, otherwise slot `0` (`RBR!0x00566340`).
    #[must_use]
    pub fn active_player_camera_slot(&self) -> usize {
        self.active_hotseat
            .as_ref()
            .map_or(0, |hs| hs.active_driver_idx.min(3))
    }

    /// Saves a retail player camera mode (`{1=Chase, 3=Bumper, 4=Bonnet, 5=Cockpit}`, `RBR!0x005663e0`)
    /// for player slot `slot` (`0..4`). Non-persisted modes (`FreeFly`, `TopDown`, `TV`) are ignored.
    /// Slot `0` persists onto the active profile `.pro` file cleanly.
    pub fn save_player_camera_mode(&mut self, slot: usize, retail_mode_id: u8) {
        if slot < 4 && matches!(retail_mode_id, 1 | 3 | 4 | 5) {
            self.player_preferred_cameras[slot] = retail_mode_id;
            if slot == 0 {
                if let Some(p) = self.profiles.get_mut(self.selected_profile) {
                    p.preferred_camera_mode = retail_mode_id;
                }
                self.save_active_profile();
            }
        }
    }

    /// Restores the saved retail player camera mode for `slot` (`0..4`), falling back to `4`
    /// (`Bonnet`) if outside `{1, 3, 4, 5}` (`RBR!0x00566340`).
    #[must_use]
    pub fn restore_player_camera_mode(&self, slot: usize) -> u8 {
        let saved = self.player_preferred_cameras.get(slot).copied().unwrap_or(4);
        if matches!(saved, 1 | 3 | 4 | 5) {
            saved
        } else {
            4
        }
    }

    /// Resolves the stock `Misc/carinfo.ini` specification (`RBR!0x00545d00`, slots `0..=7`)
    /// matching the currently selected car, if it is one of RBR's 8 stock WRC/S1600 cars.
    #[must_use]
    pub fn stock_car_info_for_selected(&self) -> Option<&RetailCarInfoSpec> {
        let car = self.current_car()?;
        // Match strictly against retail RBR's 8 stock car folder names (`out/rbr_game/Cars/`) so
        // RSF mod cars (e.g. `Citroen_Xsara_KitCar`, `Xsara_2006`) never get misclassified as stock.
        let folder = car.folder_name.trim().to_ascii_lowercase();
        let idx = match folder.as_str() {
            "xsara" => 0,
            "accent" => 1,
            "zr" | "mg_zr" => 2,
            "lancer_evo_vii" => 3,
            "peugeot_206" => 4,
            "impreza03" => 5,
            "corolla" => 6,
            "impreza00" => 7,
            _ => return None,
        };
        self.stock_car_specs.get(idx)
    }

    /// Returns the generated Season weather `(weather_row, start_precip, target_precip, temp_c)`
    /// for the active or staged Championship Rally stage (`RBR!0x005cea80`, `STAGE-B-S4-7`).
    #[must_use]
    pub fn active_campaign_stage_weather(
        &self,
    ) -> Option<(Option<rbr_formats::ini::WeatherPresetRow>, f32, f32, f32)> {
        let camp = self
            .pending_launch_campaign
            .as_ref()
            .map(|(_, c)| c)
            .or(self.active_campaign.as_ref())?;
        let st = camp.current_stage()?;
        let (start_p, target_p) = camp
            .current_stage_precip_ramp()
            .unwrap_or((st.precip_intensity, st.precip_intensity));
        Some((st.weather_row, start_p, target_p, st.temperature_c))
    }

    fn build_rally_sub_tabs() -> Vec<String> {
        RallySubPage::LABELS.iter().map(|s| (*s).to_string()).collect()
    }

    pub(crate) fn build_trophy_room_panel(&self) -> MenuPanelView {
        let wall = self.trophy_cabinet.current_wall();
        let mut left_rows = Vec::new();
        let mut selected_flat = 0usize;
        let mut flat = 0usize;
        for (si, shelf) in wall.shelves.iter().enumerate() {
            for (ci, slot) in shelf.slots.iter().enumerate() {
                if si == self.trophy_cabinet.shelf_idx && ci == self.trophy_cabinet.col_idx {
                    selected_flat = flat;
                }
                let tone = match slot.tier {
                    TrophyTier::Gold => MenuTone::Good,
                    TrophyTier::Silver => MenuTone::Accent,
                    TrophyTier::Bronze => MenuTone::Warning,
                    TrophyTier::Souvenir => MenuTone::Heading,
                    TrophyTier::Locked => MenuTone::Muted,
                };
                left_rows.push(MenuPanelRow {
                    label: format!("S{}: {}", si + 1, slot.label.to_uppercase()),
                    value_text: slot.tier.badge().to_string(),
                    badge: Some(wall.dls_name.to_uppercase()),
                    badge_tone: tone,
                    bar_01: None,
                    checked: Some(slot.earned),
                });
                flat += 1;
            }
        }

        let sel = self.trophy_cabinet.current_slot();
        let caption_key = if sel.earned {
            sel.bstrings_key_earned
        } else {
            sel.bstrings_key_locked
        };
        let raw_caption = self.tr_ui(caption_key, &sel.label);
        let caption = format_trophy_caption_template(&raw_caption, wall.dls_name, &sel.label, sel.tier);
        let wall_earned = wall.earned_slots();
        let wall_total = wall.total_slots().max(1);
        let all_earned = self.trophy_cabinet.earned_awards();
        let all_total = self.trophy_cabinet.total_awards();

        let mut right_lines = vec![
            MenuDetailLine {
                left: format!("WALL {}/8: {}", wall.index + 1, wall.dls_name.to_uppercase()),
                right: format!("{wall_earned} / {wall_total} EARNED"),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: sel.label.to_uppercase(),
                right: sel.tier.badge().to_string(),
                tone: if sel.earned { MenuTone::Good } else { MenuTone::Muted },
            },
            MenuDetailLine {
                left: caption.to_uppercase(),
                right: String::new(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "CAREER TROPHIES".to_string(),
                right: format!("{all_earned} / {all_total}"),
                tone: MenuTone::Accent,
            },
        ];
        for w in &self.trophy_cabinet.walls {
            right_lines.push(MenuDetailLine {
                left: if w.index == wall.index {
                    format!("> {}", w.dls_name.to_uppercase())
                } else {
                    format!("  {}", w.dls_name.to_uppercase())
                },
                right: format!("{} / {}", w.earned_slots(), w.total_slots()),
                tone: if w.index == wall.index {
                    MenuTone::Heading
                } else {
                    MenuTone::Muted
                },
            });
        }

        MenuPanelView {
            header_right: format!(
                "TROPHY ROOM // {} ({wall_earned}/{wall_total})",
                wall.dls_name.to_uppercase()
            ),
            left_title: format!("{} CABINET", wall.dls_name.to_uppercase()),
            sub_tabs: Self::build_rally_sub_tabs(),
            active_sub_tab: RallySubPage::TrophyRoom.index(),
            left_rows,
            selected_row: selected_flat,
            right_title: "AWARD DETAILS & WALLS".to_string(),
            right_lines,
            right_gauge: Some((
                format!("WALL PROGRESS ({wall_earned}/{wall_total})"),
                wall_earned as f32 / wall_total as f32,
                MenuTone::Accent,
            )),
            footer_summary: format!(
                "TOTAL AWARDS: {all_earned} / {all_total}  |  WALL: {} ({}/8)  |  3D PODIUM SHOWCASE",
                wall.dls_name.to_uppercase(),
                wall.index + 1
            ),
            footer_actions:
                "[UP/DOWN] SHELF   [LEFT/RIGHT] SLOT/WALL   [PGUP/PGDN] WALL   [Q/E] RALLY TAB"
                    .to_string(),
        }
    }

    pub(crate) fn build_rally_panel(&self) -> MenuPanelView {
        if self.rally_sub_page == RallySubPage::TrophyRoom {
            return self.build_trophy_room_panel();
        }
        // Active Hotseat / Richard Burns Challenge view!
        if let Some(hs) = &self.active_hotseat {
            let left_rows: Vec<MenuPanelRow> = hs
                .drivers
                .iter()
                .enumerate()
                .map(|(idx, d)| {
                    let badge = if d.is_richard_burns_par {
                        ("RBC PAR", MenuTone::Heading)
                    } else if d.retired {
                        ("DNF", MenuTone::Danger)
                    } else if d.last_stage_time_s.is_some() {
                        ("DONE", MenuTone::Good)
                    } else if idx == hs.active_driver_idx && !hs.round_complete {
                        ("UP NEXT", MenuTone::Warning)
                    } else {
                        ("WAIT", MenuTone::Muted)
                    };
                    let car_tag = d
                        .car_index
                        .and_then(|ci| self.catalog.cars.get(ci))
                        .map(|c| format!(" [{}]", c.display_name.chars().take(14).collect::<String>().to_uppercase()))
                        .unwrap_or_default();
                    MenuPanelRow {
                        label: format!("{}{car_tag}", d.name.to_uppercase()),
                        value_text: if d.retired {
                            "DNF".to_string()
                        } else {
                            d.last_stage_time_s
                                .map_or_else(|| "--:--.--".to_string(), format_stage_time)
                        },
                        badge: Some(badge.0.to_string()),
                        badge_tone: badge.1,
                        bar_01: None,
                        checked: None,
                    }
                })
                .collect();

            let mut right_lines = vec![
                MenuDetailLine {
                    left: format!("{}: {}", self.tr_ui("STAGE", "STAGE"), hs.stage_name.to_uppercase()),
                    right: hs.condition.to_uppercase(),
                    tone: MenuTone::Heading,
                },
                MenuDetailLine {
                    left: if hs.round_complete {
                        self.tr_ui("OVERALLSTAND", "FINAL STANDINGS")
                    } else {
                        format!("CURRENT TURN: {}", hs.active_driver_name().to_uppercase())
                    },
                    right: if hs.rbc_target_s.is_some() {
                        self.tr_ui("RB_CHALLENGE", "RB CHALLENGE")
                    } else {
                        self.tr_ui("HOT_STAGE", "HOTSEAT")
                    },
                    tone: MenuTone::Accent,
                },
            ];
            for (rank, d) in hs.sorted_standings().iter().enumerate() {
                right_lines.push(MenuDetailLine {
                    left: format!("{}. {}", rank + 1, d.name.to_uppercase()),
                    right: if d.retired {
                        "DNF".to_string()
                    } else {
                        d.last_stage_time_s
                            .map_or_else(|| "WAITING".to_string(), format_stage_time)
                    },
                    tone: if d.retired {
                        MenuTone::Danger
                    } else if d.is_richard_burns_par {
                        MenuTone::Heading
                    } else if d.last_stage_time_s.is_some() {
                        MenuTone::Good
                    } else {
                        MenuTone::Muted
                    },
                });
            }

            return MenuPanelView {
                header_right: if hs.rbc_target_s.is_some() {
                    self.tr_ui("RB_CHALLENGE", "RICHARD BURNS CHALLENGE (RBCTIMES.INI)")
                } else {
                    format!("LOCAL HOTSEAT // {} DRIVERS", hs.drivers.len())
                },
                left_title: "HOTSEAT / RBC TURN ORDER".to_string(),
                sub_tabs: Vec::new(),
                active_sub_tab: 0,
                left_rows,
                selected_row: hs.active_driver_idx,
                right_title: self.tr_ui("OVERALLSTAND", "STANDINGS & TARGET TIMES"),
                right_lines,
                right_gauge: None,
                footer_summary: format!(
                    "STAGE: {}  |  DRIVER: {}  |  STATUS: {}",
                    hs.stage_name.to_uppercase(),
                    hs.active_driver_name().to_uppercase(),
                    if hs.round_complete { "COMPLETE" } else { "READY" }
                ),
                footer_actions: if hs.round_complete {
                    "[ENTER] FINISH SESSION   [N] BACK TO RALLY SELECT".to_string()
                } else {
                    format!(
                        "[ENTER] DRIVE AS {}   [N] CANCEL HOTSEAT",
                        hs.active_driver_name().to_uppercase()
                    )
                },
            };
        }

        // Active Service Park view (only for the owning profile)!
        let active_name = self.active_profile_name();
        if let Some(camp) = &self.active_campaign
            && camp.player_name == active_name
            && let Some(sp) = &camp.active_service_park
        {
            let used_s = if sp.repair_in_progress {
                sp.dynamic_estimated_time_s()
            } else {
                sp.selected_repair_time_s()
            };
            let allowed_s = sp.allowed_seconds();
            let penalty_s = sp.overtime_penalty_s();
            let fill = if sp.repair_in_progress {
                let elapsed = (allowed_s - sp.remaining_s).max(0.0);
                (elapsed / allowed_s.max(1.0)).clamp(0.0, 1.0)
            } else {
                (used_s / allowed_s.max(1.0)).clamp(0.0, 1.0)
            };
            let gauge_tone = if penalty_s > 0.0 || (sp.repair_in_progress && sp.remaining_s < 0.0) {
                MenuTone::Danger
            } else if fill > 0.75 {
                MenuTone::Warning
            } else {
                MenuTone::Good
            };
            let mut left_rows: Vec<MenuPanelRow> = if sp.items.is_empty() {
                vec![MenuPanelRow {
                    label: "CAR UNDAMAGED - NO REPAIRS NEEDED".to_string(),
                    value_text: "00:00".to_string(),
                    badge: Some(self.tr_ui("D_FINE", "FINE")),
                    badge_tone: MenuTone::Good,
                    bar_01: None,
                    checked: None,
                }]
            } else {
                sp.items
                    .iter()
                    .map(|it| {
                        let indent = "  ".repeat(it.depth.min(3));
                        let sev_badge = self.tr_ui(
                            part_severity_bstrings_key(it.severity_tier),
                            it.severity_label,
                        );
                        let badge_tone = match it.severity_tier {
                            0 => MenuTone::Good,
                            1..=2 => MenuTone::Warning,
                            _ => MenuTone::Danger,
                        };
                        let value_text = if sp.repair_in_progress {
                            let phase_tag = match it.phase {
                                RepairNodePhase::Pending => {
                                    if it.selected { "QUEUED" } else { "SKIP" }
                                }
                                RepairNodePhase::Unmounting => "UNMOUNT",
                                RepairNodePhase::Mounting => "MOUNT",
                                RepairNodePhase::Done => "DONE",
                            };
                            format!("{phase_tag} | {:.0}S", it.repair_time_s)
                        } else {
                            format!("{:.0}S | P{}", it.repair_time_s, it.priority_score)
                        };
                        MenuPanelRow {
                            label: format!("{indent}{}", it.part_name.to_uppercase()),
                            value_text,
                            badge: Some(sev_badge),
                            badge_tone,
                            bar_01: Some(it.damage_01),
                            checked: Some(it.selected),
                        }
                    })
                    .collect()
            };
            if !sp.items.is_empty() && !sp.repair_in_progress {
                left_rows.push(MenuPanelRow {
                    label: format!("[M] {}", self.tr_ui("SP_MANADV", "MANAGER ADVICE")),
                    value_text: "AUTO-PICK".to_string(),
                    badge: Some("ADVICE".to_string()),
                    badge_tone: MenuTone::Heading,
                    bar_01: None,
                    checked: None,
                });
                let confirm_label = if sp.items.iter().any(|x| x.selected) {
                    "START REPAIRS"
                } else {
                    "CONTINUE (NO REPAIRS)"
                };
                left_rows.push(MenuPanelRow {
                    label: confirm_label.to_string(),
                    value_text: String::new(),
                    badge: Some("ENTER".to_string()),
                    badge_tone: MenuTone::Good,
                    bar_01: None,
                    checked: None,
                });
            }

            let rule_tag = match sp.overtime_rule {
                ServiceOvertimeRule::NgpFloor => "NGP FLOOR",
                ServiceOvertimeRule::VanillaCeil => "VANILLA CEIL",
            };
            let mut right_lines = vec![
                MenuDetailLine {
                    left: format!("RALLY: {}", camp.title.to_uppercase()),
                    right: format!("P{} OVERALL", camp.player_position()),
                    tone: MenuTone::Heading,
                },
                MenuDetailLine {
                    left: self.tr_ui("SP_ALLOW", "ALLOWED SERVICE TIME"),
                    right: format!("{} MIN", sp.allowed_minutes),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: if sp.repair_in_progress {
                        "LIVE SERVICE CLOCK (30X)".to_string()
                    } else {
                        self.tr_ui("SP_ESTIM", "SELECTED WORKLOAD")
                    },
                    right: if sp.repair_in_progress {
                        format!(
                            "REM {:.1}M | EST {:.1}M",
                            sp.remaining_s / 60.0,
                            used_s / 60.0
                        )
                    } else {
                        format!("{:.1} MIN ({:.0}S)", used_s / 60.0, used_s)
                    },
                    tone: gauge_tone,
                },
                MenuDetailLine {
                    left: format!(
                        "{} ({rule_tag})",
                        self.tr_ui("SP_PEN", "OVERTIME PENALTY")
                    ),
                    right: if penalty_s > 0.0 {
                        format!("+{penalty_s:.0}S")
                    } else {
                        self.tr_ui("NONE", "NONE")
                    },
                    tone: if penalty_s > 0.0 {
                        MenuTone::Danger
                    } else {
                        MenuTone::Good
                    },
                },
                MenuDetailLine {
                    left: "MECHANIC REPAIR.INI MULTIPLIER".to_string(),
                    right: format!("TIER {} / {} MECH", sp.skill_tier + 1, sp.mechanic_count),
                    tone: MenuTone::Muted,
                },
            ];
            for (rank, st) in camp.standings.iter().take(6).enumerate() {
                right_lines.push(MenuDetailLine {
                    left: format!("{}. {}", rank + 1, st.driver_name.to_uppercase()),
                    right: format_stage_time(st.total_time_s),
                    tone: if st.is_player {
                        MenuTone::Heading
                    } else {
                        MenuTone::Normal
                    },
                });
            }

            let sp_title = self.tr_ui("SP", "SERVICE PARK");
            let joblist_title = self
                .locale
                .as_ref()
                .and_then(|l| l.get_clean("SERV_JOBLIST"))
                .unwrap_or("JOB LIST")
                .to_uppercase();
            return MenuPanelView {
                header_right: if sp.repair_in_progress {
                    format!("{sp_title} // REPAIRING 30X")
                } else {
                    format!("{sp_title} // {} MIN", sp.allowed_minutes)
                },
                left_title: if sp.repair_in_progress {
                    format!("{sp_title} {joblist_title} (LIVE)")
                } else {
                    format!("{sp_title} {joblist_title} (SPACE / M)")
                },
                sub_tabs: Vec::new(),
                active_sub_tab: 0,
                left_rows,
                selected_row: self.selected_service_item,
                right_title: self.tr_ui("OVERALLSTAND", "SERVICE CLOCK & STANDINGS"),
                right_lines,
                right_gauge: Some((
                    if sp.repair_in_progress {
                        format!(
                            "REMAINING: {:.1} / {} MIN (EST {:.1}M)",
                            sp.remaining_s / 60.0,
                            sp.allowed_minutes,
                            used_s / 60.0
                        )
                    } else {
                        format!(
                            "SERVICE CLOCK: {:.1} / {} MIN",
                            used_s / 60.0,
                            sp.allowed_minutes
                        )
                    },
                    fill,
                    gauge_tone,
                )),
                footer_summary: format!(
                    "SERVICE PARK AFTER SS{}  |  WORKLOAD: {:.1} MIN  |  PENALTY: +{:.0}S ({rule_tag})",
                    sp.completed_stage_index + 1,
                    used_s / 60.0,
                    penalty_s
                ),
                footer_actions: if sp.repair_in_progress {
                    "[ENTER] FAST-FORWARD & COMPLETE SERVICE".to_string()
                } else {
                    "[SPACE] TOGGLE PART  [M] MANAGER ADVICE  [ENTER] START REPAIRS".to_string()
                },
            };
        }

        // Active Rally Itinerary & Standings view (hide another profile's unfinished rally)
        if let Some(camp) = &self.active_campaign
            && (camp.rally_finished || camp.player_name == active_name)
        {
            let left_rows: Vec<MenuPanelRow> = camp
                .itinerary
                .iter()
                .map(|st| {
                    let status = if st.stage_index < camp.current_stage_idx || camp.rally_finished {
                        ("DONE", MenuTone::Good)
                    } else if st.stage_index == camp.current_stage_idx {
                        ("NEXT", MenuTone::Warning)
                    } else {
                        ("WAIT", MenuTone::Muted)
                    };
                    let svc = if st.service_after_minutes.is_some() {
                        " +SVC"
                    } else {
                        ""
                    };
                    MenuPanelRow {
                        label: format!("SS{} {}", st.stage_index + 1, st.stage_name),
                        value_text: format!(
                            "{:02}:{:02} {:.0}C {:.0}%{svc}",
                            st.hour, st.minute, st.temperature_c, st.precip_chance
                        ),
                        badge: Some(status.0.to_string()),
                        badge_tone: status.1,
                        bar_01: None,
                        checked: None,
                    }
                })
                .collect();

            let mut right_lines = vec![
                MenuDetailLine {
                    left: format!(
                        "OVERALL STANDINGS ({} DRIVERS)",
                        camp.standings.len()
                    ),
                    right: format!("DAMAGE {:.0}%", camp.persistent_damage.overall_damage_01() * 100.0),
                    tone: MenuTone::Heading,
                },
            ];
            if let Some(next_st) = camp.current_stage() {
                right_lines.push(MenuDetailLine {
                    left: format!(
                        "NEXT FORECAST: SS{} {}",
                        next_st.stage_index + 1,
                        next_st.condition.to_uppercase()
                    ),
                    right: format!(
                        "{:.0}C // RAIN {:.0}% (INT {:.0}%)",
                        next_st.temperature_c, next_st.precip_chance, next_st.precip_intensity
                    ),
                    tone: MenuTone::Accent,
                });
            }
            for (rank, st) in camp.standings.iter().take(9).enumerate() {
                let pts = if st.championship_points > 0 {
                    format!(" ({}P)", st.championship_points)
                } else {
                    String::new()
                };
                let prior_dnf = camp.has_prior_stage_dnf(rank, camp.current_stage_idx + 1);
                let right = if st.retired {
                    if prior_dnf {
                        "/ DNF".to_string()
                    } else {
                        "DNF".to_string()
                    }
                } else {
                    format!("{}{pts}", format_stage_time(st.total_time_s))
                };
                let car_suffix = if !st.is_player && !st.car_name.is_empty() {
                    let short: String = st.car_name.chars().take(18).collect();
                    format!(" [{}]", short.to_uppercase())
                } else {
                    String::new()
                };
                right_lines.push(MenuDetailLine {
                    left: format!(
                        "{}. {}{}",
                        if prior_dnf {
                            " /".to_string()
                        } else {
                            format!("{:2}", rank + 1)
                        },
                        st.driver_name.to_uppercase(),
                        car_suffix,
                    ),
                    right,
                    tone: if st.is_player {
                        MenuTone::Heading
                    } else if st.retired {
                        MenuTone::Danger
                    } else {
                        MenuTone::Normal
                    },
                });
            }
            let mfg = camp.manufacturer_points();
            if mfg.iter().any(|(_, p)| *p > 0) {
                right_lines.push(MenuDetailLine {
                    left: "MANUFACTURER STANDINGS".to_string(),
                    right: "PTS".to_string(),
                    tone: MenuTone::Heading,
                });
                for (mi, (team, pts)) in mfg.iter().take(3).enumerate() {
                    right_lines.push(MenuDetailLine {
                        left: format!("{}. {}", mi + 1, team.to_uppercase()),
                        right: format!("{pts}P"),
                        tone: MenuTone::Muted,
                    });
                }
            }
            if !camp.last_stage_bulletins.is_empty() {
                right_lines.push(MenuDetailLine {
                    left: "RALLY RADIO BULLETINS".to_string(),
                    right: format!("{} INCIDENTS", camp.last_stage_bulletins.len()),
                    tone: MenuTone::Warning,
                });
                for b in camp.last_stage_bulletins.iter().take(3) {
                    right_lines.push(MenuDetailLine {
                        left: b.headline.clone(),
                        right: String::new(),
                        tone: if b.retired {
                            MenuTone::Danger
                        } else {
                            MenuTone::Warning
                        },
                    });
                }
            }

            return MenuPanelView {
                header_right: format!(
                    "{} // SS{}/{}",
                    camp.title.to_uppercase(),
                    (camp.current_stage_idx + 1).min(camp.itinerary.len()),
                    camp.itinerary.len()
                ),
                left_title: self.tr_ui("SCHEDULE", "RALLY ITINERARY (SEASON.DAT)"),
                sub_tabs: Vec::new(),
                active_sub_tab: 0,
                left_rows,
                selected_row: camp.current_stage_idx,
                right_title: format!(
                    "{} ({})",
                    self.tr_ui("OVERALLSTAND", "RALLY & AI STANDINGS"),
                    camp.ai_theme_label.to_uppercase()
                ),
                right_lines,
                right_gauge: None,
                footer_summary: {
                    let wear = camp.persistent_wear();
                    format!(
                        "ACTIVE: {}  |  POS: P{}  |  DMG: {:.0}%  |  TYRE WEAR: {:.0}%  |  BRAKE WEAR: {:.0}%",
                        camp.title.to_uppercase(),
                        camp.player_position(),
                        camp.persistent_damage.overall_damage_01() * 100.0,
                        wear.max_tyre_wear_01() * 100.0,
                        wear.max_brake_wear_01() * 100.0,
                    )
                },
                footer_actions: if camp.rally_finished {
                    "[ENTER] NEXT CHAMPIONSHIP RALLY   [N] CHANGE RALLY".to_string()
                } else {
                    "[ENTER] DRIVE NEXT STAGE (CARRIES DAMAGE)   [N] NEW RALLY".to_string()
                },
            };
        }

        // Championship Rally selector (`season.dat`)
        let left_rows: Vec<MenuPanelRow> = self
            .season
            .rallies
            .iter()
            .map(|r| {
                let st_cnt = r.stages_for_tier(self.season_tier).len();
                MenuPanelRow {
                    label: r.name.to_uppercase(),
                    value_text: format!("{st_cnt} STG | {:.0}C", r.setup.temperature_c),
                    badge: Some(format!("RAIN {:.0}%", r.setup.rain_chance)),
                    badge_tone: if r.setup.rain_chance >= 50.0 {
                        MenuTone::Accent
                    } else {
                        MenuTone::Good
                    },
                    bar_01: None,
                    checked: None,
                }
            })
            .collect();

        let pack = self.active_ai_theme();
        let tier_label = match self.season_tier {
            1 => self.tr_ui("SROOKIE", "ROOKIE (+30%)"),
            2 => self.tr_ui("SPROFFS", "PRO (+11%)"),
            _ => self.tr_ui("SCHAMPION", "CHAMPION (1.00X)"),
        };
        let pace_left = if pack.is_stock {
            "AI PACE: STOCK AI.INI".to_string()
        } else {
            format!(
                "AI PACE: LVL {:02} ({})",
                self.ai_difficulty_level,
                ai_difficulty_label(self.ai_difficulty_level)
            )
        };
        let mut right_lines = vec![
            MenuDetailLine {
                left: format!("AI THEME: {}", pack.display_name.to_uppercase()),
                right: format!("{} RIVALS // {}", self.ai_roster.drivers.len(), pack.author.to_uppercase()),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: pace_left,
                right: format!("TIER {}: {}", self.season_tier, tier_label),
                tone: if !pack.is_stock && self.season_tier < 3 {
                    MenuTone::Warning
                } else {
                    MenuTone::Good
                },
            },
        ];
        if let Some(r) = self.season.rallies.get(self.selected_rally_idx) {
            right_lines.push(MenuDetailLine {
                left: format!("RALLY: {}", r.name.to_uppercase()),
                right: format!(
                    "TEMP {:.0}C / FOG {:.0}%",
                    r.setup.temperature_c, r.setup.fog_chance
                ),
                tone: MenuTone::Accent,
            });
            let tier_mul = rbr_gameplay::retail_ai_par_multiplier(self.season_tier, 0, false);
            for st in r.stages_for_tier(self.season_tier) {
                let par = self.par_times.get(st.stage_id).map_or_else(
                    || "-".to_string(),
                    |t| format_stage_time(t.finish_s * tier_mul),
                );
                right_lines.push(MenuDetailLine {
                    left: format!(
                        "SS{}  STAGE #{} ({:02}:{:02})",
                        st.stage_index + 1,
                        st.stage_id,
                        st.hour,
                        st.minute
                    ),
                    right: format!("PAR {par}"),
                    tone: MenuTone::Normal,
                });
            }
        }

        MenuPanelView {
            header_right: format!(
                "{} RALLIES // {}",
                self.season.rallies.len(),
                pack.display_name.to_uppercase()
            ),
            left_title: self.tr_ui("RALLY_SEASON", "CHAMPIONSHIP RALLIES (SEASON.DAT)"),
            sub_tabs: Self::build_rally_sub_tabs(),
            active_sub_tab: RallySubPage::CampaignAndHotseat.index(),
            left_rows,
            selected_row: self.selected_rally_idx,
            right_title: self.tr_ui("SCHEDULE", "RALLY SCHEDULE & AI THEME"),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "SEASON TIER {}  |  AI: {} ({})  |  SERVICE PARK: SS1/SS3 20M, SS4 40M",
                self.season_tier,
                pack.display_name.to_uppercase(),
                if pack.is_stock {
                    "STOCK".to_string()
                } else {
                    format!("LVL {}", self.ai_difficulty_level)
                }
            ),
            footer_actions:
                "[ENTER] START   [LEFT/RIGHT] TIER   [T] AI THEME   [-/=] PACE   [H] HOTSEAT   [B] RBC"
                    .to_string(),
        }
    }

    pub(crate) fn build_school_panel(&self) -> MenuPanelView {
        let left_rows: Vec<MenuPanelRow> = self
            .school
            .lessons
            .iter()
            .map(|l| {
                let badge_tone = match l.medal {
                    SchoolMedal::Gold => MenuTone::Heading,
                    SchoolMedal::Silver => MenuTone::Accent,
                    SchoolMedal::Bronze => MenuTone::Warning,
                    SchoolMedal::None => MenuTone::Muted,
                };
                MenuPanelRow {
                    label: format!("{} {}", l.code, l.title),
                    value_text: l
                        .best_time_s
                        .map_or_else(|| self.tr_surface(&l.surface), format_stage_time),
                    badge: Some(self.tr_medal(l.medal)),
                    badge_tone,
                    bar_01: None,
                    checked: None,
                }
            })
            .collect();

        let mut right_lines = Vec::new();
        if let Some(l) = self.school.lessons.get(self.selected_lesson) {
            right_lines.push(MenuDetailLine {
                left: format!("{} // {}", l.code, l.title.to_uppercase()),
                right: self.tr_surface(&l.surface),
                tone: MenuTone::Heading,
            });
            right_lines.push(MenuDetailLine {
                left: format!(
                    "{}: {}",
                    self.tr_ui("LESSON_INST", "GOAL"),
                    l.short_instruction.to_uppercase()
                ),
                right: String::new(),
                tone: MenuTone::Accent,
            });
            right_lines.push(MenuDetailLine {
                left: if l.gold_time_s > 0.0 || l.silver_time_s > 0.0 {
                    format!(
                        "G {}  S {}",
                        format_stage_time(l.gold_time_s),
                        format_stage_time(l.silver_time_s),
                    )
                } else {
                    "UNTIMED EXERCISE".to_string()
                },
                right: self.tr_medal(l.medal),
                tone: MenuTone::Good,
            });
            right_lines.push(MenuDetailLine {
                left: format!(
                    "{}: {}",
                    self.tr_ui("SSETUP", "SETUP"),
                    l.school_setup_entry.to_uppercase()
                ),
                right: if self.ghost_enabled && l.has_instructor_ghost() {
                    format!(
                        "{}: {}",
                        self.tr_ui("GHOSTCARS", "GHOST"),
                        self.tr_ui("ON", "ON")
                    )
                } else {
                    format!(
                        "{}: {}",
                        self.tr_ui("GHOSTCARS", "GHOST"),
                        self.tr_ui("OFF", "OFF")
                    )
                },
                tone: MenuTone::Muted,
            });
            right_lines.push(MenuDetailLine {
                left: if let Some(arp_entry) = &l.demo_arp_rbz_entry {
                    format!("INSTRUCTOR DEMO: {}", arp_entry.to_uppercase())
                } else {
                    "INSTRUCTOR DEMO: NONE".to_string()
                },
                right: if l.has_demo_arp() {
                    "[D] WATCH".to_string()
                } else {
                    "-".to_string()
                },
                tone: if l.has_demo_arp() {
                    MenuTone::Accent
                } else {
                    MenuTone::Muted
                },
            });
            // Word-wrap authentic localized multi-page `B1INSTR..A12INSTR` briefing (`0x005a22f0`).
            let page_count = l.briefing_pages.len().max(1);
            let page_idx = self.selected_school_briefing_page.min(page_count - 1);
            if page_count > 1 {
                right_lines.push(MenuDetailLine {
                    left: format!(
                        "{} (PAGE {}/{})",
                        self.tr_ui("LESSON_INST", "BRIEFING"),
                        page_idx + 1,
                        page_count
                    ),
                    right: "[LEFT/RIGHT] PAGE  [I] VOICE".to_string(),
                    tone: MenuTone::Heading,
                });
            }
            let active_page = l
                .briefing_pages
                .get(page_idx)
                .map_or(l.briefing.as_str(), String::as_str);
            for wrapped in wrap_uppercase(active_page, 46).into_iter().take(7) {
                right_lines.push(MenuDetailLine {
                    left: wrapped,
                    right: String::new(),
                    tone: MenuTone::Normal,
                });
            }
        }

        let passed = self
            .school
            .lessons
            .iter()
            .filter(|l| l.medal != SchoolMedal::None)
            .count();
        let basic_dip = self.school.basic_diploma();
        let adv_dip = self.school.advanced_diploma();
        let dip_badge = if adv_dip != SchoolMedal::None {
            format!("  |  ADV DIPLOMA: {}", self.tr_medal(adv_dip))
        } else if basic_dip != SchoolMedal::None {
            format!("  |  BASIC DIPLOMA: {}", self.tr_medal(basic_dip))
        } else {
            String::new()
        };
        let school_title = self.tr_ui("RALLY_SCHOOL", "RALLY SCHOOL");
        let bstr_ext = self.locale_code.ext().to_ascii_uppercase();
        MenuPanelView {
            header_right: format!("{school_title} // {passed}/{}", self.school.lessons.len()),
            left_title: if self.locale_code == LocaleCode::Eng {
                "LESSONS (BASIC B1-B6 / ADV A1-A12)".to_string()
            } else {
                format!(
                    "{} / {}",
                    self.tr_ui("BAS_DRIVING", "BASIC"),
                    self.tr_ui("ADV_TECH", "ADVANCED")
                )
            },
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows,
            selected_row: self.selected_lesson,
            right_title: if self.locale_code == LocaleCode::Eng {
                "INSTRUCTOR BRIEFING (BSTRINGS.ENG)".to_string()
            } else {
                format!("{} (BSTRINGS.{bstr_ext})", self.tr_ui("LESSON_INST", "BRIEFING"))
            },
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "{school_title}  |  {passed}/{}{dip_badge}  |  {}: {}",
                self.school.lessons.len(),
                self.tr_ui("GHOSTCARS", "INSTRUCTOR GHOST"),
                if self.ghost_enabled {
                    self.tr_ui("ON", "ON")
                } else {
                    self.tr_ui("OFF", "OFF")
                }
            ),
            footer_actions:
                "[ENTER] START  [D] .ARP DEMO  [LEFT/RIGHT] PAGE  [I] VOICE  [G] GHOST".to_string(),
        }
    }

    fn build_garage_sub_tabs() -> Vec<String> {
        GarageSubPage::LABELS
            .iter()
            .map(|s| (*s).to_string())
            .collect()
    }

    fn garage_norm_bar(v: f32, spec: RangeSpec) -> Option<f32> {
        if spec.is_locked() {
            None
        } else {
            let span = spec.max - spec.min;
            if span.abs() < 1e-6 {
                None
            } else {
                Some(((v - spec.min) / span).clamp(0.0, 1.0))
            }
        }
    }

    fn garage_range_row(
        label: String,
        raw: f32,
        spec: RangeSpec,
        unit_scale: f32,
        suffix: &str,
        tone: MenuTone,
    ) -> MenuPanelRow {
        let locked = spec.is_locked();
        MenuPanelRow {
            label,
            value_text: format_retail_setup_value(raw, spec.step, unit_scale, suffix),
            badge: locked.then(|| "FIXED".to_string()),
            badge_tone: if locked { MenuTone::Muted } else { tone },
            bar_01: Self::garage_norm_bar(raw, spec),
            checked: None,
        }
    }

    fn garage_symmetry_rows(&self) -> [MenuPanelRow; 2] {
        let sym_row = MenuPanelRow {
            label: self.tr_ui("CS_SYMMETRY", "SYMMETRICAL EDITING"),
            value_text: if self.setup_symmetry {
                "ON (L=R)".to_string()
            } else {
                "OFF (INDEP)".to_string()
            },
            badge: None,
            badge_tone: MenuTone::Accent,
            bar_01: None,
            checked: Some(self.setup_symmetry),
        };
        let side_row = MenuPanelRow {
            label: "EDIT CORNER SIDE".to_string(),
            value_text: if self.setup_symmetry {
                "BOTH (SYM)".to_string()
            } else if self.setup_edit_right {
                "< RIGHT >".to_string()
            } else {
                "< LEFT >".to_string()
            },
            badge: self.setup_symmetry.then(|| "LINKED".to_string()),
            badge_tone: if self.setup_symmetry {
                MenuTone::Muted
            } else {
                MenuTone::Accent
            },
            bar_01: None,
            checked: None,
        };
        [sym_row, side_row]
    }

    fn garage_bumpstop_row(
        &self,
        label: &str,
        opt: Option<f32>,
        fallback: f32,
        spec: RangeSpec,
        unit_scale: f32,
        suffix: &str,
    ) -> MenuPanelRow {
        let enabled = self.setup_bumpstop_supported
            && self.setup_ranges.has_bumpstop_settings()
            && !spec.is_locked();
        let val = opt.unwrap_or(fallback);
        let formatted = format_retail_setup_value(val, spec.step, unit_scale, suffix);
        let value_text = if !enabled {
            format!("{formatted} (FIXED)")
        } else if opt.is_none() {
            format!("{formatted} (DEF)")
        } else {
            formatted
        };
        MenuPanelRow {
            label: label.to_string(),
            value_text,
            badge: (!enabled).then(|| "FIXED".to_string()),
            badge_tone: if enabled {
                MenuTone::Warning
            } else {
                MenuTone::Muted
            },
            bar_01: enabled.then(|| Self::garage_norm_bar(val, spec)).flatten(),
            checked: None,
        }
    }

    fn garage_hs_rebound_row(
        &self,
        label: &str,
        opt: Option<f32>,
        pair_opt: Option<f32>,
        spec: RangeSpec,
        unit_scale: f32,
        suffix: &str,
    ) -> MenuPanelRow {
        let enabled = self.setup_ranges.has_dampers_enhanced() && !spec.is_locked();
        let val_opt = opt.filter(|v| v.is_finite() && *v > 0.0);
        let pair_active =
            val_opt.is_some() && pair_opt.is_some_and(|v| v.is_finite() && v > 0.0);
        let val = val_opt.unwrap_or(0.0);
        let value_text = if !enabled {
            "LOCKED (3-WAY)".to_string()
        } else if pair_active {
            format_retail_setup_value(val, spec.step, unit_scale, suffix)
        } else {
            format!(
                "{} (OFF)",
                format_retail_setup_value(val, spec.step, unit_scale, suffix)
            )
        };
        MenuPanelRow {
            label: label.to_string(),
            value_text,
            badge: (!enabled).then(|| "LOCKED".to_string()),
            badge_tone: if enabled && pair_active {
                MenuTone::Good
            } else {
                MenuTone::Muted
            },
            bar_01: enabled.then(|| Self::garage_norm_bar(val, spec)).flatten(),
            checked: None,
        }
    }

    fn garage_drivetrain_label(ranges: &CarSetupRanges, stock_fwd_slot2: bool) -> &'static str {
        if stock_fwd_slot2 {
            return "FWD (STOCK)";
        }
        match ranges.drivetrain_type_ngp() {
            4 => "FWD (NGP)",
            5 => "RWD (NGP)",
            6 => "AWD 50:50 (NGP)",
            7 => "AWD SPLIT (NGP)",
            1 => "AWD ACTIVE (LEGACY)",
            3 => "FWD (LEGACY)",
            _ if ranges.has_ngp_options => "AWD (NGP)",
            _ => "STOCK RBR",
        }
    }

    pub(crate) fn build_garage_panel(&self) -> MenuPanelView {
        let has_valid_setup = self.setup_identity.is_some();
        let car_name = self.current_car().map_or("CAR", |c| c.display_name.as_str());
        let stage_spec = self.current_stage().map(|st| st.spec.as_str());
        let cached_surface = self.selected_stage_surface_cache.as_ref().and_then(
            |(spec, cond, state)| match (
                spec.as_deref() == stage_spec && *cond == self.condition_idx,
                state,
            ) {
                (true, CachedStageSurface::Resolved(surf)) => Some(*surf),
                _ => None,
            },
        );
        let surface_known = self.current_stage().is_none() || cached_surface.is_some();
        let (slot_text, slot_tone) = if !surface_known {
            ("UNAVAILABLE".to_string(), MenuTone::Warning)
        } else if self.saved_setup_path().is_file() {
            ("PRESENT".to_string(), MenuTone::Good)
        } else {
            ("NONE YET".to_string(), MenuTone::Muted)
        };
        let sub_tabs = Self::build_garage_sub_tabs();
        let active_sub_tab = self.garage_sub_page.index();

        if !has_valid_setup {
            let unavailable_row = |label: &str| MenuPanelRow {
                label: label.to_string(),
                value_text: "UNAVAILABLE".to_string(),
                badge: None,
                badge_tone: MenuTone::Muted,
                bar_01: None,
                checked: None,
            };
            let left_rows = vec![
                unavailable_row("FRONT SPRING RATE"),
                unavailable_row("REAR SPRING RATE"),
                unavailable_row("FRONT SPRING LENGTH"),
                unavailable_row("REAR SPRING LENGTH"),
                unavailable_row("FRONT HELPER LENGTH"),
                unavailable_row("FRONT HELPER STIFF"),
                unavailable_row("REAR HELPER LENGTH"),
                unavailable_row("REAR HELPER STIFF"),
                unavailable_row("MAX STEERING LOCK"),
                unavailable_row("FRONT ANTI-ROLL BAR"),
                unavailable_row("REAR ANTI-ROLL BAR"),
                unavailable_row("SYMMETRICAL EDITING"),
                unavailable_row("EDIT CORNER SIDE"),
                unavailable_row("FRONT BUMPSTOP (NGP)"),
            ];
            let display_surface = if !surface_known {
                "UNAVAILABLE".to_string()
            } else {
                self.tr_surface(cached_surface.unwrap_or("gravel"))
            };
            let right_lines = vec![
                MenuDetailLine {
                    left: car_name.to_uppercase(),
                    right: "UNAVAILABLE".to_string(),
                    tone: MenuTone::Warning,
                },
                MenuDetailLine {
                    left: "BRAKE BIAS".to_string(),
                    right: "UNAVAILABLE".to_string(),
                    tone: MenuTone::Muted,
                },
                MenuDetailLine {
                    left: "ACTIVE SLOT".to_string(),
                    right: self.setup_slot_label(),
                    tone: MenuTone::Accent,
                },
                MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: slot_text,
                    tone: slot_tone,
                },
                MenuDetailLine {
                    left: "SETUP UNAVAILABLE FOR CURRENT".to_string(),
                    right: String::new(),
                    tone: MenuTone::Warning,
                },
                MenuDetailLine {
                    left: "CAR / STAGE SURFACE SELECTION.".to_string(),
                    right: String::new(),
                    tone: MenuTone::Warning,
                },
                MenuDetailLine {
                    left: "RESTORE MISSING ASSETS OR PRESS [R].".to_string(),
                    right: String::new(),
                    tone: MenuTone::Muted,
                },
            ];
            return MenuPanelView {
                header_right: "GARAGE // SETUP UNAVAILABLE".to_string(),
                left_title: "CAR SETUP PARAMETERS (.LSP)".to_string(),
                sub_tabs,
                active_sub_tab,
                selected_row: self.selected_setup_row.min(left_rows.len().saturating_sub(1)),
                left_rows,
                right_title: "LIVE SETUP TELEMETRY & .LSP I/O".to_string(),
                right_lines,
                right_gauge: None,
                footer_summary: format!(
                    "CAR: {}  |  SURFACE: {}  |  SETUP: UNAVAILABLE",
                    car_name.to_uppercase(),
                    display_surface
                ),
                footer_actions:
                    "[Q/E] PAGE  [LEFT/RIGHT] ADJUST  [-/=] SLOT  [F] SAVE  [L] LOAD  [R] RESET"
                        .to_string(),
            };
        }

        let s = &self.setup_doc;
        let r = &self.setup_ranges;
        let fc = self.active_front_corner();
        let rc = self.active_rear_corner();
        let side_tag = if self.setup_symmetry {
            ""
        } else if self.setup_edit_right {
            " (R)"
        } else {
            " (L)"
        };
        let geom = self
            .setup_preview_cfg
            .as_ref()
            .map(CarPhysicsConfig::solve_static_geometry);
        let hyd_bias_f = s.brake_bias_front() * 100.0;
        let ui_bias_f = self
            .setup_preview_cfg
            .as_ref()
            .map_or(hyd_bias_f, |cfg| cfg.retail_ui_brake_bias_front() * 100.0);
        let car_specs_line = self
            .current_car()
            .map_or_else(|| "NGP7".to_string(), |c| c.meta.one_line_specs());
        let sym_summary = if self.setup_symmetry {
            "ON (L=R)".to_string()
        } else if self.setup_edit_right {
            "OFF (EDIT RIGHT)".to_string()
        } else {
            "OFF (EDIT LEFT)".to_string()
        };

        let mut right_lines = vec![MenuDetailLine {
            left: car_name.to_uppercase(),
            right: format!("R_{}.LSP", self.setup_surface.to_ascii_uppercase()),
            tone: MenuTone::Heading,
        }];

        let (left_title, right_title, left_rows) = match self.garage_sub_page {
            GarageSubPage::Springs => {
                let [sym_row, side_row] = self.garage_symmetry_rows();
                let spr_lbl = self.tr_ui("CS_SPR_STIFF", "SPRING RATE");
                let rows = vec![
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("FRONT SPRING RATE{side_tag}")
                        } else {
                            format!("F {spr_lbl}{side_tag}")
                        },
                        s.corners[fc].spring_stiffness,
                        r.corners[fc].spring_stiffness,
                        0.001,
                        " kN/m",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("REAR SPRING RATE{side_tag}")
                        } else {
                            format!("R {spr_lbl}{side_tag}")
                        },
                        s.corners[rc].spring_stiffness,
                        r.corners[rc].spring_stiffness,
                        0.001,
                        " kN/m",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        format!("FRONT SPRING LENGTH{side_tag}"),
                        s.corners[fc].spring_length,
                        r.corners[fc].spring_length,
                        1000.0,
                        " mm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        format!("REAR SPRING LENGTH{side_tag}"),
                        s.corners[rc].spring_length,
                        r.corners[rc].spring_length,
                        1000.0,
                        " mm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        format!("FRONT HELPER LENGTH{side_tag}"),
                        s.corners[fc].helper_spring_length,
                        r.corners[fc].helper_spring_length,
                        1000.0,
                        " mm",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("FRONT HELPER STIFF{side_tag}"),
                        s.corners[fc].helper_spring_stiffness,
                        r.corners[fc].helper_spring_stiffness,
                        0.001,
                        " kN/m",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("REAR HELPER LENGTH{side_tag}"),
                        s.corners[rc].helper_spring_length,
                        r.corners[rc].helper_spring_length,
                        1000.0,
                        " mm",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("REAR HELPER STIFF{side_tag}"),
                        s.corners[rc].helper_spring_stiffness,
                        r.corners[rc].helper_spring_stiffness,
                        0.001,
                        " kN/m",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_MXSTEER_LCK", "MAX STEERING LOCK"),
                        s.max_steering_lock,
                        r.max_steering_lock,
                        360.0,
                        " deg",
                        MenuTone::Heading,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_FROLL_STIFF", "FRONT ANTI-ROLL BAR"),
                        s.front_roll_bar_stiffness,
                        r.front_roll_bar,
                        0.001,
                        " kN/m",
                        MenuTone::Warning,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_RROLL_STIFF", "REAR ANTI-ROLL BAR"),
                        s.rear_roll_bar_stiffness,
                        r.rear_roll_bar,
                        0.001,
                        " kN/m",
                        MenuTone::Warning,
                    ),
                    sym_row,
                    side_row,
                    // Row 13 preserves Front BumpStop Stiffness (NGP) slot compatibility.
                    self.garage_bumpstop_row(
                        "FRONT BUMPSTOP (NGP)",
                        s.bumpstop_stiffness_front_ngp,
                        self.setup_front_bumpstop_fallback.0,
                        r.bumpstop_stiffness_front,
                        0.001,
                        " kN/m",
                    ),
                ];

                right_lines.push(MenuDetailLine {
                    left: "SPECS".to_string(),
                    right: car_specs_line,
                    tone: MenuTone::Accent,
                });
                if let Some(g) = geom {
                    right_lines.push(MenuDetailLine {
                        left: "RIDE HEIGHT F / R".to_string(),
                        right: format!(
                            "{:.1} / {:.1} mm",
                            g.front_ride_height_mm, g.rear_ride_height_mm
                        ),
                        tone: MenuTone::Good,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "CAMBER F / R (L)".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.camber_deg[0], g.camber_deg[2]),
                        tone: MenuTone::Normal,
                    });
                }
                right_lines.push(MenuDetailLine {
                    left: "SYMMETRY".to_string(),
                    right: sym_summary,
                    tone: MenuTone::Normal,
                });
                right_lines.push(MenuDetailLine {
                    left: "BRAKE BIAS (UI)".to_string(),
                    right: format!("{ui_bias_f:.1}% F / {:.1}% R", 100.0 - ui_bias_f),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "ACTIVE SLOT".to_string(),
                    right: self.setup_slot_label(),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: slot_text.clone(),
                    tone: slot_tone,
                });
                right_lines.push(MenuDetailLine {
                    left: if surface_known {
                        "VALIDATED LIVE AGAINST R_*.LSP".to_string()
                    } else {
                        "STAGE SURFACE UNAVAILABLE ([F]/[L] PAUSED)".to_string()
                    },
                    right: String::new(),
                    tone: if surface_known {
                        MenuTone::Muted
                    } else {
                        MenuTone::Warning
                    },
                });
                (
                    "SPRINGS, HELPERS, ARB & STEERING".to_string(),
                    "SPRINGS & CHASSIS TELEMETRY".to_string(),
                    rows,
                )
            }
            GarageSubPage::Dampers => {
                let [sym_row, side_row] = self.garage_symmetry_rows();
                let bump_lbl = self.tr_ui("CS_BUMP", "DAMPER BUMP");
                let reb_lbl = self.tr_ui("CS_REBOUND", "DAMPER REBOUND");
                let prog_supported = r.has_progressive_bumpstops();
                let prog_on = prog_supported && (s.engine_features_ngp & 1) != 0;
                let rows = vec![
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("FRONT DAMPER BUMP{side_tag}")
                        } else {
                            format!("F {bump_lbl}{side_tag}")
                        },
                        s.corners[fc].damping_bump,
                        r.corners[fc].damping_bump,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("FRONT DAMPER REBOUND{side_tag}")
                        } else {
                            format!("F {reb_lbl}{side_tag}")
                        },
                        s.corners[fc].damping_rebound,
                        r.corners[fc].damping_rebound,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("FRONT FAST BUMP{side_tag}"),
                        s.corners[fc].damping_bump_high_speed,
                        r.corners[fc].damping_bump_high_speed,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("FRONT F.BUMP THRESH{side_tag}"),
                        s.corners[fc].bump_high_speed_break,
                        r.corners[fc].bump_high_speed_break,
                        1.0,
                        " m/s",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("REAR DAMPER BUMP{side_tag}")
                        } else {
                            format!("R {bump_lbl}{side_tag}")
                        },
                        s.corners[rc].damping_bump,
                        r.corners[rc].damping_bump,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        if self.locale_code == LocaleCode::Eng {
                            format!("REAR DAMPER REBOUND{side_tag}")
                        } else {
                            format!("R {reb_lbl}{side_tag}")
                        },
                        s.corners[rc].damping_rebound,
                        r.corners[rc].damping_rebound,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("REAR FAST BUMP{side_tag}"),
                        s.corners[rc].damping_bump_high_speed,
                        r.corners[rc].damping_bump_high_speed,
                        0.001,
                        " kN/m/s",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("REAR F.BUMP THRESH{side_tag}"),
                        s.corners[rc].bump_high_speed_break,
                        r.corners[rc].bump_high_speed_break,
                        1.0,
                        " m/s",
                        MenuTone::Accent,
                    ),
                    self.garage_hs_rebound_row(
                        "FRONT FAST REBOUND (NGP)",
                        s.high_speed_damping_rebound_front_ngp,
                        s.high_speed_break_rebound_front_ngp,
                        r.corners[0].damping_bump_high_speed,
                        0.001,
                        " kN/m/s",
                    ),
                    self.garage_hs_rebound_row(
                        "FRONT F.REB THRESH (NGP)",
                        s.high_speed_break_rebound_front_ngp,
                        s.high_speed_damping_rebound_front_ngp,
                        r.corners[0].bump_high_speed_break,
                        1.0,
                        " m/s",
                    ),
                    self.garage_hs_rebound_row(
                        "REAR FAST REBOUND (NGP)",
                        s.high_speed_damping_rebound_rear_ngp,
                        s.high_speed_break_rebound_rear_ngp,
                        r.corners[2].damping_bump_high_speed,
                        0.001,
                        " kN/m/s",
                    ),
                    self.garage_hs_rebound_row(
                        "REAR F.REB THRESH (NGP)",
                        s.high_speed_break_rebound_rear_ngp,
                        s.high_speed_damping_rebound_rear_ngp,
                        r.corners[2].bump_high_speed_break,
                        1.0,
                        " m/s",
                    ),
                    self.garage_bumpstop_row(
                        "FRONT BUMPSTOP STIFF",
                        s.bumpstop_stiffness_front_ngp,
                        self.setup_front_bumpstop_fallback.0,
                        r.bumpstop_stiffness_front,
                        0.001,
                        " kN/m",
                    ),
                    self.garage_bumpstop_row(
                        "FRONT BUMPSTOP BUMP",
                        s.bumpstop_damping_bump_front_ngp,
                        self.setup_front_bumpstop_fallback.1,
                        r.bumpstop_damping_bump_front,
                        0.001,
                        " kN/m/s",
                    ),
                    self.garage_bumpstop_row(
                        "FRONT BUMPSTOP REBOUND",
                        s.bumpstop_damping_rebound_front_ngp,
                        self.setup_front_bumpstop_fallback.2,
                        r.bumpstop_damping_rebound_front,
                        0.001,
                        " kN/m/s",
                    ),
                    self.garage_bumpstop_row(
                        "REAR BUMPSTOP STIFF",
                        s.bumpstop_stiffness_rear_ngp,
                        self.setup_rear_bumpstop_fallback.0,
                        r.bumpstop_stiffness_rear,
                        0.001,
                        " kN/m",
                    ),
                    self.garage_bumpstop_row(
                        "REAR BUMPSTOP BUMP",
                        s.bumpstop_damping_bump_rear_ngp,
                        self.setup_rear_bumpstop_fallback.1,
                        r.bumpstop_damping_bump_rear,
                        0.001,
                        " kN/m/s",
                    ),
                    self.garage_bumpstop_row(
                        "REAR BUMPSTOP REBOUND",
                        s.bumpstop_damping_rebound_rear_ngp,
                        self.setup_rear_bumpstop_fallback.2,
                        r.bumpstop_damping_rebound_rear,
                        0.001,
                        " kN/m/s",
                    ),
                    MenuPanelRow {
                        label: "PROGRESSIVE BUMPSTOPS".to_string(),
                        value_text: if !prog_supported {
                            "UNSUPPORTED".to_string()
                        } else if prog_on {
                            self.tr_ui("ENABLED", "ON")
                        } else {
                            self.tr_ui("DISABLED", "OFF")
                        },
                        badge: (!prog_supported).then(|| "LOCKED".to_string()),
                        badge_tone: if prog_supported {
                            MenuTone::Good
                        } else {
                            MenuTone::Muted
                        },
                        bar_01: None,
                        checked: prog_supported.then_some(prog_on),
                    },
                    sym_row,
                    side_row,
                ];

                right_lines.push(MenuDetailLine {
                    left: "DAMPER SPEC".to_string(),
                    right: if r.has_dampers_enhanced() {
                        "NGP 4-WAY ENHANCED".to_string()
                    } else {
                        "3-WAY STANDARD".to_string()
                    },
                    tone: if r.has_dampers_enhanced() {
                        MenuTone::Good
                    } else {
                        MenuTone::Normal
                    },
                });
                right_lines.push(MenuDetailLine {
                    left: "BUMPSTOP TUNING".to_string(),
                    right: if self.setup_bumpstop_supported && r.has_bumpstop_settings() {
                        "NGP PER-AXLE".to_string()
                    } else {
                        "FIXED (COMMON.LSP)".to_string()
                    },
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "PROGRESSIVE BSTOP".to_string(),
                    right: if !prog_supported {
                        "UNSUPPORTED".to_string()
                    } else if prog_on {
                        "ENABLED (NGP BIT0)".to_string()
                    } else {
                        "OFF".to_string()
                    },
                    tone: if prog_on {
                        MenuTone::Good
                    } else {
                        MenuTone::Muted
                    },
                });
                let fk = s
                    .bumpstop_stiffness_front_ngp
                    .unwrap_or(self.setup_front_bumpstop_fallback.0);
                let fcb = s
                    .bumpstop_damping_bump_front_ngp
                    .unwrap_or(self.setup_front_bumpstop_fallback.1);
                let fcr = s
                    .bumpstop_damping_rebound_front_ngp
                    .unwrap_or(self.setup_front_bumpstop_fallback.2);
                right_lines.push(MenuDetailLine {
                    left: "F BSTOP K/CB/CR".to_string(),
                    right: format!("{:.1} / {:.1} / {:.1}", fk * 1e-3, fcb * 1e-3, fcr * 1e-3),
                    tone: MenuTone::Normal,
                });
                let rk = s
                    .bumpstop_stiffness_rear_ngp
                    .unwrap_or(self.setup_rear_bumpstop_fallback.0);
                let rcb = s
                    .bumpstop_damping_bump_rear_ngp
                    .unwrap_or(self.setup_rear_bumpstop_fallback.1);
                let rcr = s
                    .bumpstop_damping_rebound_rear_ngp
                    .unwrap_or(self.setup_rear_bumpstop_fallback.2);
                right_lines.push(MenuDetailLine {
                    left: "R BSTOP K/CB/CR".to_string(),
                    right: format!("{:.1} / {:.1} / {:.1}", rk * 1e-3, rcb * 1e-3, rcr * 1e-3),
                    tone: MenuTone::Normal,
                });
                right_lines.push(MenuDetailLine {
                    left: "SYMMETRY".to_string(),
                    right: sym_summary,
                    tone: MenuTone::Normal,
                });
                right_lines.push(MenuDetailLine {
                    left: "ACTIVE SLOT".to_string(),
                    right: self.setup_slot_label(),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: slot_text.clone(),
                    tone: slot_tone,
                });
                (
                    "DAMPERS (3/4-WAY) & BUMPSTOPS".to_string(),
                    "DAMPER & BUMPSTOP TELEMETRY".to_string(),
                    rows,
                )
            }
            GarageSubPage::Geometry => {
                let [sym_row, side_row] = self.garage_symmetry_rows();
                let tm_slots = r.corners[fc].top_mount_slots;
                let tm_locked = tm_slots <= 1;
                let tm_cur = s.corners[fc].top_mount_slot.min(tm_slots.saturating_sub(1));
                let rows = vec![
                    MenuPanelRow {
                        label: format!(
                            "{}{side_tag}",
                            self.tr_ui("CS_MNTP_STP", "FRONT TOP MOUNT SLOT")
                        ),
                        value_text: if tm_locked {
                            format!("{tm_cur} (FIXED)")
                        } else {
                            format!("{tm_cur} / {}", tm_slots - 1)
                        },
                        badge: tm_locked.then(|| "FIXED".to_string()),
                        badge_tone: if tm_locked {
                            MenuTone::Muted
                        } else {
                            MenuTone::Heading
                        },
                        bar_01: (!tm_locked)
                            .then(|| tm_cur as f32 / (tm_slots.saturating_sub(1).max(1) as f32)),
                        checked: None,
                    },
                    Self::garage_range_row(
                        format!("FRONT STEERING ROD{side_tag}"),
                        s.corners[fc].steering_rod_length,
                        r.corners[fc].steering_rod_length,
                        1000.0,
                        " mm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        format!("FRONT STRUT PLATFORM{side_tag}"),
                        s.corners[fc].strut_platform_height,
                        r.corners[fc].strut_platform_height,
                        1000.0,
                        " mm",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("FRONT WHEEL AXIS INCL{side_tag}"),
                        s.corners[fc].wheel_axis_inclination,
                        r.corners[fc].wheel_axis_inclination,
                        57.295_78,
                        " deg",
                        MenuTone::Accent,
                    ),
                    // `CGeometryPageRear` (`RBR!0x00555750`): NO Rear TopMountSlot!
                    Self::garage_range_row(
                        format!("REAR STEERING ROD{side_tag}"),
                        s.corners[rc].steering_rod_length,
                        r.corners[rc].steering_rod_length,
                        1000.0,
                        " mm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        format!("REAR STRUT PLATFORM{side_tag}"),
                        s.corners[rc].strut_platform_height,
                        r.corners[rc].strut_platform_height,
                        1000.0,
                        " mm",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        format!("REAR WHEEL AXIS INCL{side_tag}"),
                        s.corners[rc].wheel_axis_inclination,
                        r.corners[rc].wheel_axis_inclination,
                        57.295_78,
                        " deg",
                        MenuTone::Accent,
                    ),
                    sym_row,
                    side_row,
                ];

                if let Some(g) = geom {
                    right_lines.push(MenuDetailLine {
                        left: "FRONT CAMBER L / R".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.camber_deg[0], g.camber_deg[1]),
                        tone: MenuTone::Accent,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "FRONT TOE L / R".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.toe_deg[0], g.toe_deg[1]),
                        tone: MenuTone::Normal,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "FRONT CASTER L / R".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.caster_deg[0], g.caster_deg[1]),
                        tone: MenuTone::Normal,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "FRONT RIDE HEIGHT".to_string(),
                        right: format!("{:.1} mm", g.front_ride_height_mm),
                        tone: MenuTone::Good,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "REAR CAMBER L / R".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.camber_deg[2], g.camber_deg[3]),
                        tone: MenuTone::Accent,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "REAR TOE L / R".to_string(),
                        right: format!("{:+.2} / {:+.2} deg", g.toe_deg[2], g.toe_deg[3]),
                        tone: MenuTone::Normal,
                    });
                    right_lines.push(MenuDetailLine {
                        left: "REAR RIDE HEIGHT".to_string(),
                        right: format!("{:.1} mm", g.rear_ride_height_mm),
                        tone: MenuTone::Good,
                    });
                }
                right_lines.push(MenuDetailLine {
                    left: "SYMMETRY".to_string(),
                    right: sym_summary,
                    tone: MenuTone::Muted,
                });
                (
                    "GEOMETRY (FRONT + REAR ALIGNMENT)".to_string(),
                    "LIVE STATIC GEOMETRY SOLVER".to_string(),
                    rows,
                )
            }
            GarageSubPage::DiffTorque => {
                let rows = vec![
                    Self::garage_range_row(
                        self.tr_ui("CS_CDIF_TOR", "MAX CENTER DIFF TORQUE"),
                        s.center_diff_max_torque,
                        r.center_diff_torque,
                        1.0,
                        " Nm",
                        MenuTone::Heading,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_FDIF_TOR", "MAX FRONT DIFF TORQUE"),
                        s.front_diff_max_torque,
                        r.front_diff_torque,
                        1.0,
                        " Nm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_RDIF_TOR", "MAX REAR DIFF TORQUE"),
                        s.rear_diff_max_torque,
                        r.rear_diff_torque,
                        1.0,
                        " Nm",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        "HANDBRAKE RELEASE".to_string(),
                        s.center_diff_handbrake_release,
                        r.center_diff_handbrake_release,
                        100.0,
                        " %",
                        MenuTone::Warning,
                    ),
                    Self::garage_range_row(
                        "LEFTFOOT BRAKE THRESH".to_string(),
                        s.left_foot_brake_threshold,
                        r.left_foot_brake_threshold,
                        100.0,
                        " %",
                        MenuTone::Good,
                    ),
                    Self::garage_range_row(
                        "HANDBRAKE PCT (NGP)".to_string(),
                        s.handbrake_pct_ngp,
                        r.handbrake_pct,
                        100.0,
                        " %",
                        MenuTone::Warning,
                    ),
                ];

                right_lines.push(MenuDetailLine {
                    left: "DRIVETRAIN".to_string(),
                    right: Self::garage_drivetrain_label(r, self.setup_stock_fwd_slot2).to_string(),
                    tone: MenuTone::Accent,
                });
                let diff_line = |label: &str, diff_idx: usize, lo: f32, hi: f32| {
                    if self.setup_stock_fwd_slot2 && diff_idx != 1 {
                        return MenuDetailLine {
                            left: label.to_string(),
                            right: "NONE".to_string(),
                            tone: MenuTone::Muted,
                        };
                    }
                    MenuDetailLine {
                        left: label.to_string(),
                        right: format!(
                            "{} ({:.0}-{:.0}%)",
                            CarSetupRanges::diff_type_label(r.diff_type_ngp(diff_idx)),
                            lo * 100.0,
                            hi * 100.0
                        ),
                        tone: MenuTone::Normal,
                    }
                };
                right_lines.push(diff_line(
                    "CENTER DIFF",
                    0,
                    r.center_diff_lock_min,
                    r.center_diff_lock_max,
                ));
                right_lines.push(diff_line(
                    "FRONT DIFF",
                    1,
                    r.front_diff_lock_min,
                    r.front_diff_lock_max,
                ));
                right_lines.push(diff_line(
                    "REAR DIFF",
                    2,
                    r.rear_diff_lock_min,
                    r.rear_diff_lock_max,
                ));
                let lfb_enabled = !self.setup_stock_fwd_slot2
                    && (!r.left_foot_brake_threshold.is_locked()
                        || r.left_foot_brake_threshold.max > 0.0);
                right_lines.push(MenuDetailLine {
                    left: "CENTER L.FOOT MAP".to_string(),
                    right: if lfb_enabled && r.diff_type_ngp(0) == 1 {
                        "ACTIVE".to_string()
                    } else {
                        "LOCKED".to_string()
                    },
                    tone: if lfb_enabled && r.diff_type_ngp(0) == 1 {
                        MenuTone::Good
                    } else {
                        MenuTone::Muted
                    },
                });
                right_lines.push(MenuDetailLine {
                    left: "ACTIVE SLOT".to_string(),
                    right: self.setup_slot_label(),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: slot_text.clone(),
                    tone: slot_tone,
                });
                right_lines.push(MenuDetailLine {
                    left: "PRESS [E] FOR 4X11 DIFF MAPS".to_string(),
                    right: String::new(),
                    tone: MenuTone::Muted,
                });
                (
                    "DIFFERENTIALS & HANDBRAKE (NGP)".to_string(),
                    "NGP DRIVETRAIN & DIFF TOPOLOGY".to_string(),
                    rows,
                )
            }
            GarageSubPage::DiffMaps => {
                let mode = self.setup_diff_map_mode.min(3);
                let col = self.setup_diff_map_col.min(3);
                let mode_names = ["CENTER", "CENTER L.FOOT", "FRONT", "REAR"];
                let col_names = [
                    "THROTTLE (%)",
                    "BRAKE (%)",
                    "SPEED (km/h)",
                    "SPEED LOCK (%)",
                ];
                let diff_badge = if self.setup_stock_fwd_slot2 && mode != 2 {
                    if mode == 1 { "LOCKED" } else { "NONE" }
                } else {
                    match mode {
                        0 => CarSetupRanges::diff_type_label(r.diff_type_ngp(0)),
                        1 => {
                            if r.left_foot_brake_threshold.max <= 0.0 && r.has_ngp_options {
                                "LOCKED"
                            } else if r.diff_type_ngp(0) == 1 {
                                "ACTIVE"
                            } else {
                                "OPEN"
                            }
                        }
                        2 => CarSetupRanges::diff_type_label(r.diff_type_ngp(1)),
                        _ => CarSetupRanges::diff_type_label(r.diff_type_ngp(2)),
                    }
                };
                let mut rows = Vec::with_capacity(13);
                rows.push(MenuPanelRow {
                    label: "DIFF MAP".to_string(),
                    value_text: format!("< {} >", mode_names[mode]),
                    badge: Some(diff_badge.to_string()),
                    badge_tone: MenuTone::Heading,
                    bar_01: None,
                    checked: None,
                });
                rows.push(MenuPanelRow {
                    label: "MAP COLUMN".to_string(),
                    value_text: format!("< {} >", col_names[col]),
                    badge: None,
                    badge_tone: MenuTone::Accent,
                    bar_01: None,
                    checked: None,
                });
                let curve = s
                    .diff_map_column(mode, col)
                    .copied()
                    .unwrap_or([0.0; 11]);
                let (unit_scale, suffix, row_tone) = if col == 2 {
                    (3.6, " km/h", MenuTone::Accent)
                } else if col == 3 {
                    (100.0, " %", MenuTone::Good)
                } else {
                    (100.0, " %", MenuTone::Heading)
                };
                for (knot, &val) in curve.iter().enumerate() {
                    let spec = r.diff_map_cell_range(mode, col, knot, self.setup_stock_fwd_slot2);
                    let pct = knot * 10;
                    let knot_label = match col {
                        0 => format!("THROTTLE {pct:3}%"),
                        1 => format!("BRAKE    {pct:3}%"),
                        2 => format!("SPEED KNOT {knot:02}"),
                        _ => format!("SPD LOCK   {knot:02}"),
                    };
                    rows.push(Self::garage_range_row(
                        knot_label,
                        val,
                        spec,
                        unit_scale,
                        suffix,
                        row_tone,
                    ));
                }

                let c_th = s.diff_map_column(mode, 0).copied().unwrap_or([0.0; 11]);
                let c_br = s.diff_map_column(mode, 1).copied().unwrap_or([0.0; 11]);
                let c_sp = s.diff_map_column(mode, 2).copied().unwrap_or([0.0; 11]);
                let c_lk = s.diff_map_column(mode, 3).copied().unwrap_or([0.0; 11]);
                right_lines.push(MenuDetailLine {
                    left: format!("MAP: {}", mode_names[mode]),
                    right: diff_badge.to_string(),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "KNOT   TH%   BR%".to_string(),
                    right: "KM/H   LK%".to_string(),
                    tone: MenuTone::Muted,
                });
                for &k in &[0usize, 2, 4, 6, 8, 10] {
                    right_lines.push(MenuDetailLine {
                        left: format!(
                            "P{:<3}  {:3.0}%  {:3.0}%",
                            k * 10,
                            c_th[k] * 100.0,
                            c_br[k] * 100.0
                        ),
                        right: format!("{:3.0}  {:3.0}%", c_sp[k] * 3.6, c_lk[k] * 100.0),
                        tone: if k == self.selected_setup_row.saturating_sub(2)
                            && self.selected_setup_row >= 2
                        {
                            MenuTone::Heading
                        } else {
                            MenuTone::Normal
                        },
                    });
                }
                right_lines.push(MenuDetailLine {
                    left: "ACTIVE SLOT".to_string(),
                    right: self.setup_slot_label(),
                    tone: MenuTone::Accent,
                });
                right_lines.push(MenuDetailLine {
                    left: "SAVED .LSP SLOT".to_string(),
                    right: slot_text.clone(),
                    tone: slot_tone,
                });
                (
                    format!("DIFF MAP // {} ({diff_badge})", mode_names[mode]),
                    "4-COLUMN DIFF MAP TABLE (0..100%)".to_string(),
                    rows,
                )
            }
            GarageSubPage::BrakesTyresGears => {
                let (dg_lo, dg_hi) = r.drop_gear_options;
                let dg_locked = dg_lo >= dg_hi || dg_hi == u32::MAX;
                let dg_label = r.drop_gear_label(s.drop_gear_id);
                let rows = vec![
                    Self::garage_range_row(
                        self.tr_ui("CS_MAXF_BRK_PSI", "MAX FRONT BRAKE"),
                        s.max_brake_pressure_front,
                        r.front_brake_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Danger,
                    ),
                    Self::garage_range_row(
                        self.tr_ui("CS_MAXR_BRK_PSI", "MAX REAR BRAKE"),
                        s.max_brake_pressure_rear,
                        r.rear_brake_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Danger,
                    ),
                    // `CTyresPage` (`RBR!0x00549420`): 4 independent tyre pressures!
                    Self::garage_range_row(
                        "TYRE PRESSURE LF".to_string(),
                        s.corners[0].tyre_pressure_pa,
                        r.corners[0].tyre_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        "TYRE PRESSURE RF".to_string(),
                        s.corners[1].tyre_pressure_pa,
                        r.corners[1].tyre_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        "TYRE PRESSURE LR".to_string(),
                        s.corners[2].tyre_pressure_pa,
                        r.corners[2].tyre_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Accent,
                    ),
                    Self::garage_range_row(
                        "TYRE PRESSURE RR".to_string(),
                        s.corners[3].tyre_pressure_pa,
                        r.corners[3].tyre_pressure,
                        0.001,
                        " kPa",
                        MenuTone::Accent,
                    ),
                    MenuPanelRow {
                        label: self.tr_ui("CS_DROP_GEAR", "DROP GEAR"),
                        value_text: if dg_locked {
                            format!("{dg_label} (ID {} FIXED)", s.drop_gear_id)
                        } else {
                            format!("< {dg_label} (ID {}) >", s.drop_gear_id)
                        },
                        badge: dg_locked.then(|| "FIXED".to_string()),
                        badge_tone: if dg_locked {
                            MenuTone::Muted
                        } else {
                            MenuTone::Heading
                        },
                        bar_01: (!dg_locked).then(|| {
                            (s.drop_gear_id.saturating_sub(dg_lo)) as f32
                                / (dg_hi.saturating_sub(dg_lo).max(1) as f32)
                        }),
                        checked: None,
                    },
                    MenuPanelRow {
                        label: "SETUP SLOT (001-127)".to_string(),
                        value_text: format!("< {} >", self.setup_slot_label()),
                        badge: Some(slot_text.clone()),
                        badge_tone: slot_tone,
                        bar_01: None,
                        checked: None,
                    },
                ];

                right_lines.push(MenuDetailLine {
                    left: "BRAKE BIAS (UI)".to_string(),
                    right: format!("{ui_bias_f:.1}% F / {:.1}% R", 100.0 - ui_bias_f),
                    tone: MenuTone::Danger,
                });
                right_lines.push(MenuDetailLine {
                    left: "HYDRAULIC BIAS".to_string(),
                    right: format!("{hyd_bias_f:.1}% F / {:.1}% R", 100.0 - hyd_bias_f),
                    tone: MenuTone::Muted,
                });
                right_lines.push(MenuDetailLine {
                    left: format!("DROP GEAR: {dg_label}"),
                    right: format!("FD {} / DG {}", s.final_drive_id, s.drop_gear_id),
                    tone: MenuTone::Heading,
                });
                if let Some(cfg) = self.setup_preview_cfg.as_ref() {
                    for g in cfg.compute_gear_torque_curves(s.drop_gear_id).into_iter().take(6) {
                        right_lines.push(MenuDetailLine {
                            left: format!("GEAR {}  (R {:.2})", g.gear_num, g.total_ratio),
                            right: format!(
                                "{:3.0} km/h  {:4.0} Nm",
                                g.top_speed_kmh, g.peak_wheel_torque_nm
                            ),
                            tone: MenuTone::Normal,
                        });
                    }
                }
                (
                    "BRAKES, TYRES (4-CORNER), GEARS & SLOTS".to_string(),
                    "BRAKE BIAS & GEAR TORQUE/SPEED".to_string(),
                    rows,
                )
            }
        };

        if let Some(spec) = self.stock_car_info_for_selected() {
            let eng_cfg = if spec.is_flat_engine() {
                format!("FLAT-{} {}CC", spec.cylinder_count(), spec.cc)
            } else {
                format!("I-{} {}CC", spec.cylinder_count(), spec.cc)
            };
            let struts = self.tr_ui(&spec.suspension_key, &spec.suspension_key);
            right_lines.push(MenuDetailLine {
                left: format!("STOCK SPEC: {eng_cfg} ({}WD)", spec.driving_wheels),
                right: format!(
                    "{}BHP@{} / {}NM@{}",
                    spec.bhp, spec.bhp_rpm, spec.torque_nm, spec.torque_rpm
                ),
                tone: MenuTone::Accent,
            });
            right_lines.push(MenuDetailLine {
                left: format!("{}KG / {}G / {}", spec.weight_kg, spec.gears, spec.tyre_brand_name()),
                right: struts.chars().take(28).collect(),
                tone: MenuTone::Muted,
            });
        }

        MenuPanelView {
            header_right: if surface_known {
                format!(
                    "GARAGE // {} // R_{}.LSP",
                    GarageSubPage::LABELS[active_sub_tab],
                    self.setup_surface.to_ascii_uppercase()
                )
            } else {
                format!(
                    "GARAGE // {} // SURFACE UNAVAILABLE",
                    GarageSubPage::LABELS[active_sub_tab]
                )
            },
            left_title,
            sub_tabs,
            active_sub_tab,
            selected_row: self
                .selected_setup_row
                .min(left_rows.len().saturating_sub(1)),
            left_rows,
            right_title,
            right_lines,
            right_gauge: None,
            footer_summary: if surface_known {
                format!(
                    "CAR: {}  |  SURFACE: {}  |  SLOT: {}  |  BIAS: {ui_bias_f:.1}% F",
                    car_name.to_uppercase(),
                    self.tr_surface(&self.setup_surface),
                    self.setup_slot_label(),
                )
            } else {
                format!(
                    "CAR: {}  |  SURFACE: {} (UNAVAILABLE)  |  SLOT: {}",
                    car_name.to_uppercase(),
                    self.tr_surface(&self.setup_surface),
                    self.setup_slot_label(),
                )
            },
            footer_actions: if self.locale_code == LocaleCode::Eng {
                "[Q/E] PAGE  [LEFT/RIGHT] ADJUST  [-/=] SLOT  [F] SAVE  [L] LOAD  [R] DEFAULT"
                    .to_string()
            } else {
                format!(
                    "[Q/E]  [LEFT/RIGHT]  [-/=] {}  [F] {}  [L] {}  [R] {}",
                    self.setup_slot_label(),
                    self.tr_ui("SAVE", "SAVE"),
                    self.tr_ui("LOAD", "LOAD"),
                    self.tr_ui("MNU_RESET", "RESET")
                )
            },
        }
    }

    fn build_controls_sub_tabs(&self) -> Vec<String> {
        vec![
            "1: GENERAL".to_string(),
            "2: SIM-RIG".to_string(),
            format!("3: {}", self.tr_ui("TELEMETRY", "TELEMETRY")),
            "4: AUDIO/HUD".to_string(),
            "5: CAM/FFB".to_string(),
            "6: DISPLAY".to_string(),
            format!("7: {}", self.tr_ui("CREDITS", "CREDITS")),
        ]
    }

    fn build_controls_panel(&self) -> MenuPanelView {
        match self.controls_sub_page {
            ControlsSubPage::GeneralAndKeys => self.build_controls_general_panel(),
            ControlsSubPage::SimRigAndAxes => self.build_controls_simrig_panel(),
            ControlsSubPage::Telemetry => self.build_controls_telemetry_panel(),
            ControlsSubPage::AudioAndHud => self.build_controls_audio_hud_panel(),
            ControlsSubPage::CameraFfbFilters => self.build_controls_camera_ffb_panel(),
            ControlsSubPage::DisplayPlugins => self.build_controls_display_plugins_panel(),
            ControlsSubPage::Credits => self.build_controls_credits_panel(),
        }
    }

    pub(crate) fn build_controls_general_panel(&self) -> MenuPanelView {
        let f = &self.input_filter;
        let ffb = &self.ffb_settings;
        let voice_label = self
            .voice_packs
            .get(self.selected_voice_pack)
            .map_or_else(|| "STEVE (EN)".to_string(), |v| v.label.to_uppercase());
        let style_label = self.active_pacenote_style().to_uppercase();
        let prof_name = self.active_profile_name().to_uppercase();
        let prof_mull = self
            .active_profile()
            .is_some_and(|p| p.mulligatawny_unlocked);

        let ffb_lbl = self.tr_ui("FRCFEEDBK", "FFB");
        let fade_lbl = self.tr_ui("F_SPDFADE", "SPEED FADE");
        let mut left_rows = vec![
            MenuPanelRow {
                label: "KB STEER RISE RATE".to_string(),
                value_text: format!("{:.2}/S", f.steer_digital.rise_rate),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((f.steer_digital.rise_rate - 2.0) / 8.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "KB STEER FALL RATE".to_string(),
                value_text: format!("{:.2}/S", f.steer_digital.fall_rate),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((f.steer_digital.fall_rate - 2.0) / 8.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "KB SPEED FADE".to_string()
                } else {
                    format!("KB {fade_lbl}")
                },
                value_text: format!("{:.0}%", f.steer_digital.max_speed_fade * 100.0),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some((f.steer_digital.max_speed_fade / 0.85).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "PAD STICK SPEED FADE".to_string()
                } else {
                    format!("PAD {fade_lbl}")
                },
                value_text: format!("{:.0}%", f.steer_stick.max_speed_fade * 100.0),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some((f.steer_stick.max_speed_fade / 0.85).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "FFB MASTER GAIN".to_string()
                } else {
                    ffb_lbl.clone()
                },
                value_text: format!("{:.0}%", ffb.gain.clamp(0.0, 1.0) * 100.0),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some(ffb.gain.clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "FFB TARMAC SENS".to_string()
                } else {
                    format!("FFB {}", self.tr_ui("TARMAC", "TARMAC"))
                },
                value_text: format!("{:.0}%", ffb.sensitivity_tarmac_pct),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((ffb.sensitivity_tarmac_pct - 25.0) / 975.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "FFB GRAVEL SENS".to_string()
                } else {
                    format!("FFB {}", self.tr_ui("GRAVEL", "GRAVEL"))
                },
                value_text: format!("{:.0}%", ffb.sensitivity_gravel_pct),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(((ffb.sensitivity_gravel_pct - 25.0) / 975.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "FFB SNOW SENS".to_string()
                } else {
                    format!("FFB {}", self.tr_ui("SNOW", "SNOW"))
                },
                value_text: format!("{:.0}%", ffb.sensitivity_snow_pct),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((ffb.sensitivity_snow_pct - 25.0) / 975.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "FFB CENTER DEADZONE".to_string(),
                value_text: format!("{:.0}%", ffb.deadzone * 100.0),
                badge: None,
                badge_tone: MenuTone::Muted,
                bar_01: Some((ffb.deadzone / 0.25).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: if self.locale_code == LocaleCode::Eng {
                    "INVERT FFB POLARITY".to_string()
                } else {
                    format!("{} FFB", self.tr_ui("INVERSE", "INVERT"))
                },
                value_text: if ffb.invert {
                    self.tr_ui("ON", "YES")
                } else {
                    self.tr_ui("OFF", "NO")
                },
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(ffb.invert),
            },
            MenuPanelRow {
                label: "CO-DRIVER VOICE PACK".to_string(),
                value_text: voice_label.clone(),
                badge: Some("RSF".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: self.tr_ui("PACENOTES", "PACENOTE CALLOUT STYLE"),
                value_text: style_label.clone(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "PACENOTE LEAD TIME".to_string(),
                value_text: format!("{:.1}S", self.pacenote_lead_s),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(((self.pacenote_lead_s - 0.05) / 7.95).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: self.tr_ui("DRIVER_PROFILE", "CAREER PROFILE"),
                value_text: prof_name.clone(),
                badge: if prof_mull {
                    Some("ALL UNLOCK".to_string())
                } else {
                    None
                },
                badge_tone: MenuTone::Heading,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: self.tr_ui("LANGUAGE", "UI LANGUAGE"),
                value_text: self.locale_code.native_label().to_string(),
                badge: Some(self.locale_code.ext().to_ascii_uppercase()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "HUD LAYOUT PRESET".to_string(),
                value_text: self.hud_config.preset().label().to_string(),
                badge: Some("HUD".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "HUD SCALE".to_string(),
                value_text: format!("{:.0}%", self.hud_config.sanitized_scale() * 100.0),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(
                    ((self.hud_config.sanitized_scale() - HUD_SCALE_MIN)
                        / (HUD_SCALE_MAX - HUD_SCALE_MIN))
                        .clamp(0.0, 1.0),
                ),
                checked: None,
            },
            MenuPanelRow {
                label: "HUD: STAGE TIMER".to_string(),
                value_text: if self.hud_config.show_timer { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(self.hud_config.show_timer),
            },
            MenuPanelRow {
                label: "HUD: PACENOTE CARD".to_string(),
                value_text: if self.hud_config.show_pacenotes { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(self.hud_config.show_pacenotes),
            },
            MenuPanelRow {
                label: "HUD: DASH CLUSTER".to_string(),
                value_text: if self.hud_config.show_dash { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(self.hud_config.show_dash),
            },
            MenuPanelRow {
                label: "HUD: RBRHUD OVERLAY [F4]".to_string(),
                value_text: self.hud_config.rbrhud_overlay_pack.label().to_string(),
                badge: Some("F4".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "GAME FOLDER".to_string(),
                value_text: self
                    .game_root
                    .file_name()
                    .and_then(|s| s.to_str())
                    .filter(|s| !s.is_empty())
                    .map_or_else(
                        || self.game_root.to_string_lossy().into_owned(),
                        str::to_string,
                    ),
                badge: Some("CHANGE".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
        ];

        for act in BindAction::ALL {
            let is_waiting = self.awaiting_rebind == Some(act);
            left_rows.push(MenuPanelRow {
                label: self.tr_bind_action(act),
                value_text: if is_waiting {
                    self.tr_ui("PRESSNBUT", "PRESS KEY...")
                } else {
                    let bound = self.bindings.get(act);
                    if bound.is_empty() {
                        "(UNBOUND)".to_string()
                    } else {
                        bound.to_string()
                    }
                },
                badge: Some(if is_waiting { "CAPTURE" } else { "REBIND" }.to_string()),
                badge_tone: if is_waiting {
                    MenuTone::Warning
                } else {
                    MenuTone::Muted
                },
                bar_01: None,
                checked: None,
            });
        }

        let stages_done = self.active_profile().map_or(0, |p| p.stages_completed);
        let voice_clips = self
            .voice_packs
            .get(self.selected_voice_pack)
            .map_or(0, |v| v.clip_count);
        let right_lines = vec![
            MenuDetailLine {
                left: "CONTROLS, CO-DRIVER & PROFILE".to_string(),
                right: "LIVE".to_string(),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: format!("PROFILE: {prof_name}"),
                right: if prof_mull {
                    "MULLIGATAWNY!".to_string()
                } else {
                    format!("{stages_done} STAGES")
                },
                tone: if prof_mull {
                    MenuTone::Heading
                } else {
                    MenuTone::Accent
                },
            },
            MenuDetailLine {
                left: format!("VOICE: {voice_label}"),
                right: format!("{voice_clips} OGG CLIPS"),
                tone: MenuTone::Good,
            },
            MenuDetailLine {
                left: format!("STYLE: {style_label}"),
                right: format!("LEAD {:.1}S", self.pacenote_lead_s),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: format!(
                    "HUD: {} ({:.0}%)",
                    self.hud_config.preset().label(),
                    self.hud_config.sanitized_scale() * 100.0
                ),
                right: self.hud_config.rbrhud_overlay_pack.label().to_string(),
                tone: MenuTone::Good,
            },
            MenuDetailLine {
                left: "ACTIVE DRIVING KEYS:".to_string(),
                right: "KEYBINDINGS.INI".to_string(),
                tone: MenuTone::Accent,
            },
            MenuDetailLine {
                left: format!(
                    "{}/{} STEER  {}/{} GAS/BRK",
                    self.bindings.get(BindAction::SteerLeft),
                    self.bindings.get(BindAction::SteerRight),
                    self.bindings.get(BindAction::Throttle),
                    self.bindings.get(BindAction::Brake),
                ),
                right: String::new(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: format!(
                    "{} HBK  {}/{} SHIFT  {} CLUTCH",
                    self.bindings.get(BindAction::Handbrake),
                    self.bindings.get(BindAction::ShiftDown),
                    self.bindings.get(BindAction::ShiftUp),
                    self.bindings.get(BindAction::Clutch),
                ),
                right: String::new(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: format!(
                    "{} IGN  {} TYRE  {} CFH  {} CAM",
                    self.bindings.get(BindAction::IgnitionStarter),
                    self.bindings.get(BindAction::SpareTyre),
                    self.bindings.get(BindAction::CallForHelp),
                    self.bindings.get(BindAction::CycleCamera),
                ),
                right: String::new(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "SELECT ANY KEY ROW & PRESS [ENTER]".to_string(),
                right: "OR CLICK".to_string(),
                tone: MenuTone::Warning,
            },
            MenuDetailLine {
                left: "PRESS [ESC] WHILE DRIVING FOR PAUSE MENU".to_string(),
                right: String::new(),
                tone: MenuTone::Muted,
            },
        ];

        MenuPanelView {
            header_right: format!(
                "{} // {} // {} PROFILES",
                self.tr_ui("INPUT", "CONTROLS"),
                self.locale_code.native_label(),
                self.profiles.len()
            ),
            left_title: self.tr_ui("FILT_SETT", "FILTER, FFB, CO-DRIVER & KEY REBIND"),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::GeneralAndKeys.index(),
            left_rows,
            selected_row: self.selected_control_row,
            right_title: self.tr_ui("DRIVER_PROFILE", "PROFILE, PACENOTE & ACTIVE KEYS"),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "PROFILE: {prof_name}  |  {}: {}  |  VOICE: {voice_label}  |  FFB: {:.0}%",
                self.tr_ui("LANGUAGE", "LANG"),
                self.locale_code.native_label(),
                ffb.gain * 100.0
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [LEFT/RIGHT] ADJUST  [ENTER/CLICK] REBIND  [BKSP] UNBIND  [F] SAVE  [R] RESET"
                    .to_string(),
        }
    }

    pub(crate) fn build_controls_simrig_panel(&self) -> MenuPanelView {
        let sr = &self.sim_rig_config;
        let hs = &sr.hshifter;
        let live = &self.sim_rig_live;
        let cap_target = self.awaiting_hid_capture.as_ref().map(|c| c.target);

        let mut left_rows = Vec::with_capacity(SIMRIG_ROW_COUNT);
        for (i, kind) in SimRigAxisKind::ALL.iter().enumerate() {
            let b = sr.axis(*kind);
            let is_capturing = cap_target == Some(HidCaptureTarget::Axis(*kind));
            let (_raw, cal_val) = live.axes_raw_cal[i];
            let bar_fill = if kind.is_bipolar() {
                (cal_val * 0.5 + 0.5).clamp(0.0, 1.0)
            } else {
                cal_val.clamp(0.0, 1.0)
            };
            let bind_value = if is_capturing {
                format!("MOVE {}...", kind.label())
            } else {
                b.display_value()
            };
            left_rows.push(MenuPanelRow {
                label: format!("{} AXIS", kind.label()),
                value_text: bind_value,
                badge: is_capturing.then(|| "CAPTURE".to_string()),
                badge_tone: if is_capturing {
                    MenuTone::Warning
                } else {
                    MenuTone::Accent
                },
                bar_01: (!is_capturing).then_some(bar_fill),
                checked: None,
            });
            left_rows.push(MenuPanelRow {
                label: format!("  {} DEADZONE", kind.label()),
                value_text: format!("{:.0}%", b.cal.deadzone * 100.0),
                badge: None,
                badge_tone: MenuTone::Muted,
                bar_01: Some((b.cal.deadzone / MAX_AXIS_DEADZONE).clamp(0.0, 1.0)),
                checked: None,
            });
            left_rows.push(MenuPanelRow {
                label: format!("  {} SATURATION", kind.label()),
                value_text: format!("{:.0}%", b.cal.saturation * 100.0),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(b.cal.saturation.clamp(0.0, 1.0)),
                checked: None,
            });
            left_rows.push(MenuPanelRow {
                label: format!("  {} INVERT", kind.label()),
                value_text: if b.cal.invert { "YES" } else { "NO" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(b.cal.invert),
            });
        }

        // Row 20: Steer Response Curve
        left_rows.push(MenuPanelRow {
            label: "STEER RESPONSE CURVE".to_string(),
            value_text: format!("{:.2}", sr.steer.cal.curve),
            badge: None,
            badge_tone: MenuTone::Accent,
            bar_01: Some(((sr.steer.cal.curve - 0.5) / 2.5).clamp(0.0, 1.0)),
            checked: None,
        });
        // Rows 21..29: RBRControls H-Shifter & Clutch-Bite
        left_rows.push(MenuPanelRow {
            label: "H-SHIFTER ENABLED".to_string(),
            value_text: if hs.enabled { "ON" } else { "OFF" }.to_string(),
            badge: None,
            badge_tone: MenuTone::Good,
            bar_01: None,
            checked: Some(hs.enabled),
        });
        left_rows.push(MenuPanelRow {
            label: "H-SHIFTER MODE".to_string(),
            value_text: hs.mode.label().to_string(),
            badge: Some("CARINFO".to_string()),
            badge_tone: MenuTone::Accent,
            bar_01: None,
            checked: None,
        });
        left_rows.push(MenuPanelRow {
            label: "H-SHIFTER AUTO NEUTRAL".to_string(),
            value_text: if hs.release_to_neutral { "ON" } else { "OFF" }.to_string(),
            badge: None,
            badge_tone: MenuTone::Normal,
            bar_01: None,
            checked: Some(hs.release_to_neutral),
        });
        left_rows.push(MenuPanelRow {
            label: "H-SHIFTER DOGLEG AUTO".to_string(),
            value_text: if hs.dogleg_auto { "ON" } else { "OFF" }.to_string(),
            badge: None,
            badge_tone: MenuTone::Normal,
            bar_01: None,
            checked: Some(hs.dogleg_auto),
        });
        left_rows.push(MenuPanelRow {
            label: "CLUTCH BITE MODE".to_string(),
            value_text: hs.clutch_bite.label().to_string(),
            badge: Some("RBRCTRL".to_string()),
            badge_tone: MenuTone::Warning,
            bar_01: None,
            checked: None,
        });
        left_rows.push(MenuPanelRow {
            label: "CLUTCH BITE THRESHOLD".to_string(),
            value_text: format!("{:.0}%", hs.clutch_bite_threshold * 100.0),
            badge: None,
            badge_tone: MenuTone::Warning,
            bar_01: Some(hs.clutch_bite_threshold.clamp(0.0, 1.0)),
            checked: None,
        });
        left_rows.push(MenuPanelRow {
            label: "GEAR GRIND AUDIO VOL".to_string(),
            value_text: format!("{:.0}%", hs.grind_volume * 100.0),
            badge: None,
            badge_tone: MenuTone::Accent,
            bar_01: Some(hs.grind_volume.clamp(0.0, 1.0)),
            checked: None,
        });
        left_rows.push(MenuPanelRow {
            label: "SEQ SHIFT DEBOUNCE".to_string(),
            value_text: format!("{} MS", hs.seq_debounce_ms),
            badge: None,
            badge_tone: MenuTone::Muted,
            bar_01: Some((f32::from(hs.seq_debounce_ms) / 250.0).clamp(0.0, 1.0)),
            checked: None,
        });

        // Rows 29..36: H-Shifter Gates R, 1..6
        for slot in 0..7usize {
            let is_capturing = cap_target == Some(HidCaptureTarget::HShifterGate(slot));
            let gate_name = if slot == 0 {
                "H-SHIFTER GATE R".to_string()
            } else {
                format!("H-SHIFTER GATE {slot}")
            };
            let val = if is_capturing {
                "PRESS SWITCH...".to_string()
            } else {
                hs.gates[slot]
                    .as_ref()
                    .map_or_else(|| "(UNBOUND)".to_string(), ButtonBinding::display_value)
            };
            left_rows.push(MenuPanelRow {
                label: gate_name,
                value_text: val,
                badge: Some(if is_capturing { "CAPTURE" } else { "BIND" }.to_string()),
                badge_tone: if is_capturing {
                    MenuTone::Warning
                } else {
                    MenuTone::Muted
                },
                bar_01: None,
                checked: None,
            });
        }

        // Rows 36..46: Joy-to-Key Wheel / Button-Box Actions
        for act in SIMRIG_JOY_ACTIONS {
            let is_capturing = cap_target == Some(HidCaptureTarget::JoyToKey(act));
            let existing = sr.joy_to_key.iter().find(|j| j.action == act);
            let val = if is_capturing {
                "PRESS BUTTON...".to_string()
            } else if let Some(b) = existing {
                format!(
                    "{} [{}]",
                    b.button.display_value(),
                    b.trigger.as_ini().to_ascii_uppercase()
                )
            } else {
                "(UNBOUND)".to_string()
            };
            left_rows.push(MenuPanelRow {
                label: act.label().to_string(),
                value_text: val,
                badge: Some(if is_capturing { "CAPTURE" } else { "BIND" }.to_string()),
                badge_tone: if is_capturing {
                    MenuTone::Warning
                } else {
                    MenuTone::Muted
                },
                bar_01: None,
                checked: None,
            });
        }
        debug_assert_eq!(left_rows.len(), SIMRIG_ROW_COUNT);

        // Right Pane: LIVE SIM-RIG MONITOR (60 Hz raw + calibrated ASCII meters + connected USB HID)
        let mut right_lines = vec![
            MenuDetailLine {
                left: "LIVE SIM-RIG MONITOR".to_string(),
                right: format!("{} USB HID", live.devices.len()),
                tone: MenuTone::Heading,
            },
        ];
        for (i, kind) in SimRigAxisKind::ALL.iter().enumerate() {
            let (raw_opt, cal) = live.axes_raw_cal[i];
            let bar = format_live_axis_bar(cal, kind.is_bipolar());
            let raw_str = raw_opt.map_or_else(|| "AUTO".to_string(), |r| format!("{r:+.2}"));
            let cal_str = if kind.is_bipolar() {
                format!("{:+.0}%", cal * 100.0)
            } else {
                format!("{:.0}%", cal * 100.0)
            };
            right_lines.push(MenuDetailLine {
                left: format!("{:<9} {bar}", kind.label()),
                right: format!("{raw_str} -> {cal_str}"),
                tone: if raw_opt.is_some() {
                    MenuTone::Good
                } else {
                    MenuTone::Normal
                },
            });
        }
        let gate_str = match live.active_hshifter_gate {
            Some(0) => "REVERSE (R)".to_string(),
            Some(1) => "NEUTRAL (N)".to_string(),
            Some(g) => format!("GEAR {}", g - 1),
            None => {
                if hs.enabled {
                    "NEUTRAL / IDLE".to_string()
                } else {
                    "DISABLED".to_string()
                }
            }
        };
        right_lines.push(MenuDetailLine {
            left: format!("H-SHIFTER: {}", hs.mode.label()),
            right: gate_str,
            tone: if hs.enabled {
                MenuTone::Accent
            } else {
                MenuTone::Muted
            },
        });
        right_lines.push(MenuDetailLine {
            left: format!("CLUTCH BITE: {}", hs.clutch_bite.label()),
            right: format!("POINT {:.0}%", hs.clutch_bite_threshold * 100.0),
            tone: MenuTone::Warning,
        });
        right_lines.push(MenuDetailLine {
            left: "CONNECTED USB HID DEVICES:".to_string(),
            right: if live.devices.is_empty() {
                "NONE".to_string()
            } else {
                format!("{} ACTIVE", live.devices.len())
            },
            tone: MenuTone::Accent,
        });
        for dev in live.devices.iter().take(4) {
            let vp = dev.key.format_vid_pid();
            let tag = if dev.ff_supported {
                if vp.is_empty() {
                    "FFB".to_string()
                } else {
                    format!("{vp} FFB")
                }
            } else if vp.is_empty() {
                "HID".to_string()
            } else {
                vp
            };
            right_lines.push(MenuDetailLine {
                left: format!("  {}", dev.key.short_label()),
                right: tag,
                tone: MenuTone::Normal,
            });
        }
        right_lines.push(MenuDetailLine {
            left: "ENTER: CAPTURE  |  BKSP: UNBIND".to_string(),
            right: "PGUP/DN: JUMP".to_string(),
            tone: MenuTone::Muted,
        });

        MenuPanelView {
            header_right: format!(
                "SIM-RIG // {} HID // H-SHIFTER {}",
                live.devices.len(),
                if hs.enabled { "ON" } else { "OFF" }
            ),
            left_title: "SIM-RIG AXES, H-SHIFTER & JOY-TO-KEY".to_string(),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::SimRigAndAxes.index(),
            left_rows,
            selected_row: self.selected_simrig_row,
            right_title: "LIVE SIM-RIG MONITOR".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "HID DEVICES: {}  |  H-SHIFTER: {} ({})  |  JOY BINDS: {}",
                live.devices.len(),
                if hs.enabled { "ON" } else { "OFF" },
                hs.clutch_bite.label(),
                sr.joy_to_key.len()
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [ENTER] CAPTURE  [LEFT/RIGHT] ADJUST  [BKSP] UNBIND  [R] RESET SIM-RIG"
                    .to_string(),
        }
    }

    pub(crate) fn build_controls_telemetry_panel(&self) -> MenuPanelView {
        let tc = &self.telemetry_config;
        let st = &self.telemetry_status;
        let editing_host = self
            .awaiting_text_edit
            .as_ref()
            .filter(|e| e.field == TelemetryTextField::UdpHost);
        let editing_port = self
            .awaiting_text_edit
            .as_ref()
            .filter(|e| e.field == TelemetryTextField::UdpPort);
        let resolved_dir = tc.resolved_output_dir(&self.saves_dir);
        let dir_label = if tc.output_dir.is_some() {
            resolved_dir
                .file_name()
                .and_then(|s| s.to_str())
                .filter(|s| !s.is_empty())
                .map_or_else(
                    || resolved_dir.to_string_lossy().into_owned(),
                    str::to_string,
                )
        } else {
            "<SAVES>/TELEMETRY".to_string()
        };

        let left_rows = vec![
            MenuPanelRow {
                label: "UDP TELEMETRY STREAM".to_string(),
                value_text: if tc.udp_enabled { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(tc.udp_enabled),
            },
            MenuPanelRow {
                label: "UDP TARGET HOST".to_string(),
                value_text: editing_host
                    .map_or_else(|| tc.udp_host.clone(), |e| format!("{}_", e.buffer)),
                badge: Some(if editing_host.is_some() { "EDIT" } else { "IP" }.to_string()),
                badge_tone: if editing_host.is_some() {
                    MenuTone::Warning
                } else {
                    MenuTone::Accent
                },
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "UDP TARGET PORT".to_string(),
                value_text: editing_port.map_or_else(
                    || tc.udp_port.to_string(),
                    |e| format!("{}_", e.buffer),
                ),
                badge: Some(if editing_port.is_some() { "EDIT" } else { "UDP" }.to_string()),
                badge_tone: if editing_port.is_some() {
                    MenuTone::Warning
                } else {
                    MenuTone::Accent
                },
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "UDP SEND RATE".to_string(),
                value_text: format!("{} HZ", tc.udp_rate_hz),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some((f32::from(tc.udp_rate_hz) / 100.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "RECORD NGP TSV (.TSV)".to_string(),
                value_text: if tc.record_tsv { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(tc.record_tsv),
            },
            MenuPanelRow {
                label: "RECORD MOTEC (.LD/.LDX)".to_string(),
                value_text: if tc.record_motec_ld { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(tc.record_motec_ld),
            },
            MenuPanelRow {
                label: "DISK RECORDING RATE".to_string(),
                value_text: format!("{} HZ", tc.record_rate_hz),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some((f32::from(tc.record_rate_hz) / 100.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "TELEMETRY OUTPUT FOLDER".to_string(),
                value_text: dir_label,
                badge: Some("CHANGE".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "COCKPIT FOV OVERRIDE".to_string(),
                value_text: if self.cockpit_config.override_fov {
                    "ON"
                } else {
                    "OFF"
                }
                .to_string(),
                badge: Some("CAM".to_string()),
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(self.cockpit_config.override_fov),
            },
            MenuPanelRow {
                label: "COCKPIT GLOBAL FOV".to_string(),
                value_text: format!("{:.1} DEG", self.cockpit_config.override_fov_rad.to_degrees()),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(
                    ((self.cockpit_config.override_fov_rad.to_degrees() - 35.0) / 70.0)
                        .clamp(0.0, 1.0),
                ),
                checked: None,
            },
            MenuPanelRow {
                label: "COCKPIT STEERING WHEEL".to_string(),
                value_text: self.cockpit_config.visibility.steering_wheel.label().to_string(),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "COCKPIT WIPERS".to_string(),
                value_text: self.cockpit_config.visibility.wipers.label().to_string(),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "COCKPIT WINDSCREEN".to_string(),
                value_text: self.cockpit_config.visibility.windscreen.label().to_string(),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "PAUSE CLEAN FREEZE".to_string(),
                value_text: if self.cockpit_config.pause_freeze_clean {
                    "ON"
                } else {
                    "OFF"
                }
                .to_string(),
                badge: Some("F11".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: Some(self.cockpit_config.pause_freeze_clean),
            },
        ];
        debug_assert_eq!(left_rows.len(), TELEMETRY_ROW_COUNT);

        let udp_status_right = if st.udp_active {
            format!("{} @ {} HZ", st.udp_target_label, st.udp_rate_hz)
        } else if tc.udp_enabled {
            format!("ARMED ({}:{})", tc.udp_host, tc.udp_port)
        } else {
            "DISABLED".to_string()
        };
        let rec_status_right = if st.recorder_samples > 0 {
            format!(
                "RECORDING ({}{})",
                st.recorder_samples,
                if st.recorder_cap_reached { " CAP" } else { "" }
            )
        } else if st.recorder_armed || tc.any_disk_recording() {
            "ARMED (STAGE RUN)".to_string()
        } else {
            "OFF".to_string()
        };
        let mut right_lines = vec![
            MenuDetailLine {
                left: "LIVE TELEMETRY STATUS".to_string(),
                right: "NGP 7.5".to_string(),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: "UDP 664B STREAM:".to_string(),
                right: udp_status_right,
                tone: if st.udp_active {
                    MenuTone::Good
                } else if tc.udp_enabled {
                    MenuTone::Accent
                } else {
                    MenuTone::Muted
                },
            },
            MenuDetailLine {
                left: "UDP PACKETS SENT:".to_string(),
                right: format!("{}", st.udp_packets_sent),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "DISK RECORDER:".to_string(),
                right: rec_status_right,
                tone: if st.recorder_samples > 0 {
                    MenuTone::Good
                } else if tc.any_disk_recording() {
                    MenuTone::Accent
                } else {
                    MenuTone::Muted
                },
            },
            MenuDetailLine {
                left: "TSV SCHEMA:".to_string(),
                right: "190 COLS [NGP_ALL]".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "MOTEC I2 PRO:".to_string(),
                right: ".LD (186 CH) + .LDX".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "OUTPUT DIR:".to_string(),
                right: resolved_dir.to_string_lossy().into_owned(),
                tone: MenuTone::Accent,
            },
        ];
        if let Some(err) = st.udp_last_error.as_deref() {
            right_lines.push(MenuDetailLine {
                left: "UDP ERROR:".to_string(),
                right: err.to_uppercase(),
                tone: MenuTone::Danger,
            });
        }
        if !st.last_exported_files.is_empty() {
            right_lines.push(MenuDetailLine {
                left: "LAST EXPORTED:".to_string(),
                right: format!("{} FILES", st.last_exported_files.len()),
                tone: MenuTone::Good,
            });
            for fname in st.last_exported_files.iter().take(3) {
                right_lines.push(MenuDetailLine {
                    left: format!("  {fname}"),
                    right: String::new(),
                    tone: MenuTone::Normal,
                });
            }
        }
        right_lines.push(MenuDetailLine {
            left: "ACTIVE IN DRIVING ONLY (NEVER REPLAY)".to_string(),
            right: "ATOMIC SAVE".to_string(),
            tone: MenuTone::Muted,
        });

        MenuPanelView {
            header_right: format!(
                "TELEMETRY // UDP {} // DISK {}",
                if tc.udp_enabled { "ON" } else { "OFF" },
                if tc.any_disk_recording() { "ON" } else { "OFF" }
            ),
            left_title: "LIVE UDP & DISK TELEMETRY EXPORT".to_string(),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::Telemetry.index(),
            left_rows,
            selected_row: self.selected_telemetry_row,
            right_title: "LIVE TELEMETRY STATUS".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "UDP: {}:{} @ {} HZ ({})  |  TSV: {}  |  MOTEC: {} @ {} HZ",
                tc.udp_host,
                tc.udp_port,
                tc.udp_rate_hz,
                if tc.udp_enabled { "ON" } else { "OFF" },
                if tc.record_tsv { "ON" } else { "OFF" },
                if tc.record_motec_ld { "ON" } else { "OFF" },
                tc.record_rate_hz
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [ENTER] EDIT/BROWSE  [PGUP/DN] PORT +-100  [BKSP] DEFAULT DIR  [R] RESET"
                    .to_string(),
        }
    }

    pub(crate) fn build_controls_audio_hud_panel(&self) -> MenuPanelView {
        let a = self.audio_mixer;
        let h = self.hud_config;
        let ini = self.rbr_ini_settings;
        let pct = |v: f32| format!("{:3.0}%", (v.clamp(0.0, 1.0) * 100.0).round());
        let onoff = |b: bool| if b { "ON" } else { "OFF" }.to_string();
        let row = |label: &str, value_text: String, badge: Option<&str>, tone: MenuTone| MenuPanelRow {
            label: label.to_string(),
            value_text,
            badge: badge.map(str::to_string),
            badge_tone: tone,
            bar_01: None,
            checked: None,
        };
        let vol_row = |label: &str, v: f32, badge: Option<&str>| MenuPanelRow {
            label: label.to_string(),
            value_text: pct(v),
            badge: badge.map(str::to_string),
            badge_tone: MenuTone::Accent,
            bar_01: Some(v.clamp(0.0, 1.0)),
            checked: None,
        };

        let left_rows = vec![
            vol_row(&self.tr_ui("ENG_VOL", "ENGINE VOLUME"), a.engine, Some("6-CH")),
            vol_row(&self.tr_ui("CODRV_VOL", "CO-DRIVER VOLUME"), a.codriver, Some("TEST")),
            vol_row(&self.tr_ui("EFF_VOL", "EFFECTS VOLUME"), a.effects, Some("TEST")),
            vol_row(&self.tr_ui("MUS_VOL", "MUSIC VOLUME"), a.music, Some("MAIN")),
            vol_row(&self.tr_ui("TIRE_VOL", "TYRE VOLUME"), a.tyres, Some("6-CH")),
            vol_row(&self.tr_ui("RPLMUS_VOL", "REPLAY MUSIC VOL"), a.replay_music, Some("RPL")),
            row(
                &self.tr_ui("OSND_INCAR", "FORCE IN-CAR SOUND"),
                onoff(a.force_in_car_sound),
                Some("LIVE"),
                if a.force_in_car_sound { MenuTone::Good } else { MenuTone::Muted },
            ),
            row(&self.tr_ui("PACENOTES", "PACENOTES"), onoff(h.show_pacenotes), Some("PACE"), MenuTone::Accent),
            row(&self.tr_ui("DISTANCE", "PN DISTANCE"), onoff(h.show_pacenote_distance), Some("PACE"), MenuTone::Normal),
            row(&self.tr_ui("DIST_CNTDWN", "PN COUNTDOWN"), onoff(h.show_pacenote_countdown), Some("PACE"), MenuTone::Normal),
            row(&self.tr_ui("AID_MARKER", "3D PN MARKERS"), onoff(h.show_3d_pacenotes), Some("PACE"), MenuTone::Normal),
            row(&self.tr_ui("PN_STACK", "PN STACK COUNT"), format!("{}", h.pacenote_stack_count), Some("0..4"), MenuTone::Accent),
            row(&self.tr_ui("CALLOUTD", "CALLOUT LEAD"), format!("{:.2} S", self.pacenote_lead_s), Some("PACE"), MenuTone::Accent),
            row(&self.tr_ui("IG_CLOCK", "STAGE CLOCK"), onoff(h.show_timer), Some("HUD"), MenuTone::Normal),
            row(&self.tr_ui("CHKP_TIMES", "CHECKPOINT TIMES"), onoff(h.show_checkpoint_times), Some("HUD"), MenuTone::Normal),
            row(
                &self.tr_ui("DIGIDASH_SZ", "DIGIDASH SIZE"),
                if h.digidash_full { "FULL" } else { "MINIMAL" }.to_string(),
                Some("DISP"),
                MenuTone::Accent,
            ),
            row(
                "SPEED UNITS",
                if h.metric_units { "KM/H (METRIC)" } else { "MPH (IMPERIAL)" }.to_string(),
                Some("DISP"),
                MenuTone::Accent,
            ),
            row("SHOW FPS COUNTER", onoff(h.show_fps), Some("INI"), MenuTone::Normal),
            row("RENDER QUALITY", ini.render_quality.label().to_string(), Some("HH3D"), MenuTone::Accent),
            row("PARTICLE QUALITY", ini.particle_quality.label().to_string(), Some("HH3D"), MenuTone::Accent),
            row("CAR SHADOW", onoff(ini.render_car_shadow), Some("HH3D"), MenuTone::Normal),
            row(
                "CUBIC ENV MAPS",
                onoff(ini.use_cubic_env_maps),
                Some(if ini.render_quality == RenderQualityPreset::Low { "LOCK" } else { "HH3D" }),
                if ini.use_cubic_env_maps { MenuTone::Good } else { MenuTone::Muted },
            ),
        ];

        let cutoffs = ini.render_quality.lod_cutoffs(false, false);
        let right_lines = vec![
            MenuDetailLine {
                left: "RETAIL MIXER CURVE:".to_string(),
                right: "6*LOG2(V) DB (<0.0001 MUTE)".to_string(),
                tone: MenuTone::Accent,
            },
            MenuDetailLine {
                left: "OSND_INCAR:".to_string(),
                right: if a.force_in_car_sound {
                    "FORCED IN-CAR (LIVE ONLY)".to_string()
                } else {
                    "FOLLOWS CAMERA".to_string()
                },
                tone: if a.force_in_car_sound { MenuTone::Good } else { MenuTone::Normal },
            },
            MenuDetailLine {
                left: "HH3D GEOM HI-LOD:".to_string(),
                right: format!("{:.0} M", cutoffs.geom_high_lod_m),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "INTERACTIVE OBJ CULL:".to_string(),
                right: format!("{:.0} M (1000 M EXT)", cutoffs.interactive_obj_m),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "OBJBLOCK PRIMARY / DETAIL:".to_string(),
                right: if cutoffs.skip_detail_objblocks {
                    format!("{:.0} M / SKIPPED", cutoffs.objblock_primary_m)
                } else {
                    format!("{:.0} M / {:.0} M", cutoffs.objblock_primary_m, cutoffs.objblock_detail_m)
                },
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "INI BOOT FLAGS:".to_string(),
                right: format!(
                    "INTRO {} / STARTUP {}",
                    onoff(ini.run_intro),
                    onoff(ini.run_startup)
                ),
                tone: MenuTone::Muted,
            },
        ];

        MenuPanelView {
            header_right: format!(
                "AUDIO {} / QUALITY {}",
                pct(a.engine),
                ini.render_quality.label()
            ),
            left_title: "RETAIL 6-CH AUDIO, PACENOTES, HUD & VIDEO".to_string(),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::AudioAndHud.index(),
            left_rows,
            selected_row: self.selected_audio_hud_row,
            right_title: "MIXER & HH3D QUALITY STATUS".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "ENG {} | CODRV {} | EFF {} | MUS {} | TIRE {} | RPL {}",
                pct(a.engine),
                pct(a.codriver),
                pct(a.effects),
                pct(a.music),
                pct(a.tyres),
                pct(a.replay_music)
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [LEFT/RIGHT] ADJUST  [ENTER] TOGGLE  [R] RESET DEFAULTS"
                    .to_string(),
        }
    }

    pub(crate) fn build_controls_camera_ffb_panel(&self) -> MenuPanelView {
        let c = self.camera_settings;
        let ffb = self.ffb_settings;
        let flt = self.input_filter;
        let g = self.gear_settings;
        let onoff = |b: bool| if b { "ON" } else { "OFF" }.to_string();
        let row = |label: &str, value_text: String, badge: Option<&str>, tone: MenuTone| MenuPanelRow {
            label: label.to_string(),
            value_text,
            badge: badge.map(str::to_string),
            badge_tone: tone,
            bar_01: None,
            checked: None,
        };

        let left_rows = vec![
            row(&self.tr_ui("CAM_RADIUS", "CHASE RADIUS"), format!("{:.1} M", c.radius_m), Some("CAME"), MenuTone::Accent),
            row(&self.tr_ui("CAM_ANGLE", "CHASE ELEV ANGLE"), format!("{:.0} DEG", c.angle_deg), Some("CAME"), MenuTone::Accent),
            row(&self.tr_ui("VW_ANGLE", "CHASE VIEW ANGLE"), format!("{:.1} DEG", c.view_angle_deg), Some("CAME"), MenuTone::Accent),
            row("CHASE FOV", format!("{:.0} DEG", c.fov_deg), Some("CAME"), MenuTone::Normal),
            row("CHASE RIGID FOLLOW", onoff(c.rigid_follow), Some("CAME"), MenuTone::Normal),
            row(
                &self.tr_ui("FRCFEEDBK", "FORCE FEEDBACK"),
                onoff(ffb.enabled),
                Some("FFB"),
                if ffb.enabled { MenuTone::Good } else { MenuTone::Warning },
            ),
            MenuPanelRow {
                label: self.tr_ui("STRENGTH", "FFB STRENGTH"),
                value_text: format!("{:3.0}%", (ffb.gain.clamp(0.0, 1.0) * 100.0).round()),
                badge: Some("FFB".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: Some(ffb.gain.clamp(0.0, 1.0)),
                checked: None,
            },
            row(
                &self.tr_ui("DIRECTION", "FFB DIRECTION"),
                if ffb.invert { "INVERSE" } else { "NORMAL" }.to_string(),
                Some("FFB"),
                MenuTone::Normal,
            ),
            row(&self.tr_ui("FF_AUTOCENTER", "FFB AUTOCENTER"), onoff(ffb.autocenter), Some("FFB"), MenuTone::Normal),
            row(
                &self.tr_ui("FF_TEST", "RUN 3-STAGE FFB TEST"),
                self.ffb_test_stage_label
                    .clone()
                    .unwrap_or_else(|| "PRESS [ENTER] (6S)".to_string()),
                Some("TEST"),
                if self.ffb_test_stage_label.is_some() { MenuTone::Good } else { MenuTone::Accent },
            ),
            row(&self.tr_ui("CURVE1", "STEER CURVE 1"), format!("{:.2}", flt.steer_axis.curve_c2), Some("FLT"), MenuTone::Normal),
            row(&self.tr_ui("CURVE2", "STEER CURVE 2"), format!("{:.2}", flt.steer_axis.curve_c3), Some("FLT"), MenuTone::Normal),
            row(&self.tr_ui("I_SPDFADE", "AXIS SPEED FADE"), format!("{:.2}", flt.steer_axis.max_speed_fade), Some("FLT"), MenuTone::Normal),
            row(
                &self.tr_ui("I_FADESPD", "AXIS FADE SPEED"),
                format!("{:.0} M/S ({:.0} KM/H)", flt.steer_axis.max_speed_fade_speed, flt.steer_axis.max_speed_fade_speed * 3.6),
                Some("FLT"),
                MenuTone::Normal,
            ),
            row(&self.tr_ui("I_RISERATE", "KB RISE RATE"), format!("{:.1} /S", flt.steer_digital.rise_rate), Some("FLT"), MenuTone::Normal),
            row(&self.tr_ui("I_FALLRATE", "KB FALL RATE"), format!("{:.1} /S", flt.steer_digital.fall_rate), Some("FLT"), MenuTone::Normal),
            row("RESET INPUT FILTERS", "PRESS [ENTER]".to_string(), Some("RST"), MenuTone::Warning),
            row(
                &self.tr_ui("DEF_GEARS", "DEFAULT TRANSMISSION"),
                if g.auto_gears { "AUTOMATIC" } else { "MANUAL" }.to_string(),
                Some("GEAR"),
                MenuTone::Accent,
            ),
            row(&self.tr_ui("CS_NEUTRALLOCK", "NEUTRAL LOCK"), onoff(g.neutral_lock), Some("GEAR"), MenuTone::Normal),
            row(&self.tr_ui("CLUTCH_HLP", "CLUTCH HELP"), onoff(g.clutch_help), Some("GEAR"), MenuTone::Normal),
            row(&self.tr_ui("GEAR_PROT", "GEAR PROTECTION"), onoff(g.gear_protection), Some("GEAR"), MenuTone::Normal),
            row(
                "IMAGE FILTERS (SHIFT+F4)",
                onoff(self.rbr_ini_settings.enable_filters),
                Some("POST"),
                if self.rbr_ini_settings.enable_filters { MenuTone::Good } else { MenuTone::Muted },
            ),
        ];

        let right_lines = vec![
            MenuDetailLine {
                left: "CHASE AIM OFFSET (0x00486530):".to_string(),
                right: format!("{:.3} M", c.aim_y_offset_m()),
                tone: MenuTone::Accent,
            },
            MenuDetailLine {
                left: "CHASE LAG DIVISOR:".to_string(),
                right: if c.rigid_follow {
                    "RIGID (0 LAG)".to_string()
                } else {
                    format!("{:.2} S (64-SLOT)", c.lag_divisor_s)
                },
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "FFB TEST SEQUENCE:".to_string(),
                right: self
                    .ffb_test_stage_label
                    .clone()
                    .unwrap_or_else(|| "LEFT 2S -> RIGHT 2S -> CENTER 2S".to_string()),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "POST-PROCESS FILTERS:".to_string(),
                right: if self.rbr_ini_settings.enable_filters {
                    "ENABLED ([SHIFT+F4] CYCLE / [SHIFT+F5] OFF)".to_string()
                } else {
                    "DISABLED (ZERO OVERHEAD)".to_string()
                },
                tone: if self.rbr_ini_settings.enable_filters { MenuTone::Good } else { MenuTone::Muted },
            },
        ];

        MenuPanelView {
            header_right: format!(
                "CAME R={:.1}M // FFB {}",
                c.radius_m,
                if ffb.enabled { "ON" } else { "OFF" }
            ),
            left_title: "RETAIL CHASE CAMERA, FFB, INPUT FILTERS & GEARS".to_string(),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::CameraFfbFilters.index(),
            left_rows,
            selected_row: self.selected_camera_ffb_row,
            right_title: "CAMERA, FFB & FILTER TELEMETRY".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "RADIUS {:.1}M | ANGLE {:.0}° | VW {:.1}° | FFB {} {:.0}% | GEARS {}",
                c.radius_m,
                c.angle_deg,
                c.view_angle_deg,
                if ffb.enabled { "ON" } else { "OFF" },
                ffb.gain * 100.0,
                if g.auto_gears { "AUTO" } else { "MANUAL" }
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [LEFT/RIGHT] ADJUST  [ENTER] TEST/RESET  [R] RESET ALL"
                    .to_string(),
        }
    }

    pub(crate) fn build_controls_display_plugins_panel(&self) -> MenuPanelView {
        let dp = &self.display_plugins;
        let la = dp.triples_config.left.map_or(0.0, |l| l.angle);
        let lf = dp.triples_config.left.map_or(0.0, |l| l.fov);
        let hlock = dp.vr_config.lock_to_horizon;
        let hlock_label = if hlock == 0 {
            "OFF".to_string()
        } else {
            let mut parts = Vec::new();
            if (hlock & VR_HORIZON_LOCK_ROLL) != 0 {
                parts.push("ROLL");
            }
            if (hlock & VR_HORIZON_LOCK_PITCH) != 0 {
                parts.push("PITCH");
            }
            if (hlock & VR_HORIZON_LOCK_YAW) != 0 {
                parts.push("YAW");
            }
            parts.join("+")
        };

        let left_rows = vec![
            MenuPanelRow {
                label: "TRIPLES: MULTI-VIEWPORT [F8]".to_string(),
                value_text: if dp.triples_enabled { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(dp.triples_enabled),
            },
            MenuPanelRow {
                label: "TRIPLES: SIDE HALF-HZ".to_string(),
                value_text: dp.triples_config.half_hz_mode().label().to_uppercase(),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "TRIPLES: CENTER-ONLY AA".to_string(),
                value_text: if dp.triples_config.anti_alias_center_screen_only {
                    "ON"
                } else {
                    "OFF"
                }
                .to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(dp.triples_config.anti_alias_center_screen_only),
            },
            MenuPanelRow {
                label: "TRIPLES: BEZEL ANGLE".to_string(),
                value_text: format!("{la:+.1}°"),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((la as f32 + 45.0) / 90.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "TRIPLES: SIDE FOV SHIFT".to_string(),
                value_text: format!("{lf:+.3}"),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((lf as f32 + 0.5) / 1.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "TRIPLES: HORIZON ADJ".to_string(),
                value_text: format!("{:+.3}", dp.triples_horizon_adj),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((dp.triples_horizon_adj + 0.5) / 1.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "TRIPLES: SAVE openRBRTriples.toml".to_string(),
                value_text: "[ENTER]".to_string(),
                badge: Some("TOML".to_string()),
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "GAUGER: TELEMETRY BAR HUD [F7]".to_string(),
                value_text: if dp.gauger_enabled { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(dp.gauger_enabled),
            },
            MenuPanelRow {
                label: "GAUGER: STYLE PRESET".to_string(),
                value_text: dp.gauger_preset_name.to_uppercase(),
                badge: Some(format!("{} CFG", self.gauger_presets.len() + 1)),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "GAUGER: VISIBLE IN RACES".to_string(),
                value_text: if dp.gauger_config.visible_in_races { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(dp.gauger_config.visible_in_races),
            },
            MenuPanelRow {
                label: "GAUGER: VISIBLE IN REPLAYS".to_string(),
                value_text: if dp.gauger_config.visible_in_replays { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(dp.gauger_config.visible_in_replays),
            },
            MenuPanelRow {
                label: "GAUGER: TEST PREVIEW MODE".to_string(),
                value_text: if dp.gauger_test_mode { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: None,
                checked: Some(dp.gauger_test_mode),
            },
            MenuPanelRow {
                label: "GAUGER: SPEED UNITS".to_string(),
                value_text: if dp.gauger_config.use_mile_per_hour { "MPH" } else { "KM/H" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "GAUGER: SCALE".to_string(),
                value_text: format!("{:.2}X", dp.gauger_config.gauger_scale),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((dp.gauger_config.gauger_scale - 0.4) / 2.6).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "VR: OUTPUT MODE [F10]".to_string(),
                value_text: dp.vr_output_mode.label().to_string(),
                badge: None,
                badge_tone: if dp.vr_output_mode.is_active() {
                    MenuTone::Good
                } else {
                    MenuTone::Muted
                },
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "VR: IPD SEPARATION".to_string(),
                value_text: format!("{:.1} MM", dp.vr_ipd_mm),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((dp.vr_ipd_mm - 50.0) / 30.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "VR: WORLD SCALE (OPENXR)".to_string(),
                value_text: format!("{:.1}%", dp.vr_config.world_scale as f32 * 0.1),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((dp.vr_config.world_scale - 500) as f32 / 1000.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "VR: LOCK TO HORIZON".to_string(),
                value_text: hlock_label.clone(),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: None,
            },
            MenuPanelRow {
                label: "VR: 3DOF ROTATION ONLY".to_string(),
                value_text: if dp.vr_config.three_dof { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(dp.vr_config.three_dof),
            },
            MenuPanelRow {
                label: "VR: WORLD DUST PARTICLES".to_string(),
                value_text: if dp.vr_config.render_particles { "ON" } else { "OFF" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Normal,
                bar_01: None,
                checked: Some(dp.vr_config.render_particles),
            },
            MenuPanelRow {
                label: "VR: DESKTOP MIRROR CROP".to_string(),
                value_text: format!("{}%", dp.vr_config.desktop_window_size),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((dp.vr_config.desktop_window_size - 10) as f32 / 90.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "VR: RECENTER [F12] & SAVE TOML".to_string(),
                value_text: "[ENTER]".to_string(),
                badge: Some("VR".to_string()),
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: None,
            },
        ];

        let right_lines = vec![
            MenuDetailLine {
                left: "OPENRBRTRIPLES (v0.3.2):".to_string(),
                right: if dp.triples_enabled {
                    "ACTIVE (3-VIEWPORT SINGLE-PASS)".to_string()
                } else {
                    "OFF (0 OVERHEAD)".to_string()
                },
                tone: if dp.triples_enabled { MenuTone::Good } else { MenuTone::Muted },
            },
            MenuDetailLine {
                left: "GAUGERPLUGIN (v0.6 BETA):".to_string(),
                right: if dp.gauger_enabled {
                    format!("ACTIVE ({})", dp.gauger_preset_name.to_uppercase())
                } else {
                    "OFF (F7 CYCLES 8 RSF STYLES)".to_string()
                },
                tone: if dp.gauger_enabled { MenuTone::Good } else { MenuTone::Muted },
            },
            MenuDetailLine {
                left: "OPENRBRVR (v2.2.4):".to_string(),
                right: dp.vr_output_mode.label().to_string(),
                tone: if dp.vr_output_mode.is_active() { MenuTone::Good } else { MenuTone::Muted },
            },
            MenuDetailLine {
                left: "VR HORIZON LOCK:".to_string(),
                right: format!("{hlock_label} ({:.0}%)", dp.vr_config.horizon_lock_multiplier * 100.0),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "HOTKEYS:".to_string(),
                right: "[F7] GAUGER  [F8] TRIPLES  [F10] VR  [F12] RECENTER".to_string(),
                tone: MenuTone::Accent,
            },
        ];

        MenuPanelView {
            header_right: format!(
                "TRIPLES {} // GAUGER {} // VR {}",
                if dp.triples_enabled { "ON" } else { "OFF" },
                if dp.gauger_enabled { "ON" } else { "OFF" },
                dp.vr_output_mode.label()
            ),
            left_title: "RSF DISPLAY PLUGINS (TRIPLES / GAUGER / VR)".to_string(),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::DisplayPlugins.index(),
            left_rows,
            selected_row: self.selected_display_plugins_row,
            right_title: "DISPLAY PLUGIN STATUS & HOTKEYS".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "TRIPLES {} | GAUGER {} | VR {} | IPD {:.1}MM | SCALE {:.1}%",
                if dp.triples_enabled { "ON" } else { "OFF" },
                if dp.gauger_enabled { "ON" } else { "OFF" },
                dp.vr_output_mode.label(),
                dp.vr_ipd_mm,
                dp.vr_config.world_scale as f32 * 0.1
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [LEFT/RIGHT] ADJUST  [ENTER] SAVE/RECENTER  [R] RESET"
                    .to_string(),
        }
    }

    fn build_controls_credits_panel(&self) -> MenuPanelView {
        let title_str = self.tr_ui("CREDITS", "CREDITS");
        let Some(doc) = &self.credits_doc else {
            return MenuPanelView {
                header_right: "MISC/CREDZ_E.TXT NOT FOUND".to_string(),
                left_title: format!("{title_str} (UNAVAILABLE)"),
                sub_tabs: self.build_controls_sub_tabs(),
                active_sub_tab: ControlsSubPage::Credits.index(),
                left_rows: vec![MenuPanelRow {
                    label: "NO CREDITS FILE FOUND".to_string(),
                    value_text: "misc.rbz".to_string(),
                    badge: Some("MISSING".to_string()),
                    badge_tone: MenuTone::Muted,
                    bar_01: None,
                    checked: None,
                }],
                selected_row: 0,
                right_title: title_str,
                right_lines: vec![MenuDetailLine {
                    left: "Place retail misc.rbz (Misc/credz_E.txt) in game root.".to_string(),
                    right: String::new(),
                    tone: MenuTone::Muted,
                }],
                right_gauge: None,
                footer_summary: "CREDITS UNAVAILABLE".to_string(),
                footer_actions: "[Q/E] SUB-PAGE".to_string(),
            };
        };

        let page_count = doc.page_count().max(1);
        let cur_page = self.credits_page % page_count;
        let locale_ref = self.locale.as_ref();

        let left_rows: Vec<MenuPanelRow> = (0..page_count)
            .map(|pi| {
                let resolved = doc.resolve_page(pi, locale_ref);
                let preview = resolved
                    .iter()
                    .find(|(st, t)| *st == CreditsLineStyle::Heading && !t.is_empty())
                    .or_else(|| resolved.iter().find(|(_, t)| !t.is_empty()))
                    .map_or_else(|| format!("PAGE {}", pi + 1), |(_, t)| t.clone());
                MenuPanelRow {
                    label: format!("PAGE {:02}", pi + 1),
                    value_text: preview.chars().take(28).collect(),
                    badge: if pi == cur_page {
                        Some(if self.credits_paused { "PAUSED" } else { "LIVE" }.to_string())
                    } else {
                        None
                    },
                    badge_tone: if self.credits_paused {
                        MenuTone::Warning
                    } else {
                        MenuTone::Accent
                    },
                    bar_01: None,
                    checked: None,
                }
            })
            .collect();

        let resolved = doc.resolve_page(cur_page, locale_ref);
        let mut right_lines: Vec<MenuDetailLine> = Vec::with_capacity(resolved.len());
        for (style, text) in resolved {
            match style {
                CreditsLineStyle::Spacer => {
                    right_lines.push(MenuDetailLine {
                        left: String::new(),
                        right: String::new(),
                        tone: MenuTone::Normal,
                    });
                }
                CreditsLineStyle::Heading => {
                    right_lines.push(MenuDetailLine {
                        left: text,
                        right: String::new(),
                        tone: MenuTone::Accent,
                    });
                }
                CreditsLineStyle::Body => {
                    if text.len() <= 56 {
                        right_lines.push(MenuDetailLine {
                            left: text,
                            right: String::new(),
                            tone: MenuTone::Normal,
                        });
                    } else {
                        let mut cur = String::new();
                        for word in text.split_whitespace() {
                            if !cur.is_empty() && cur.len() + 1 + word.len() > 56 {
                                right_lines.push(MenuDetailLine {
                                    left: std::mem::take(&mut cur),
                                    right: String::new(),
                                    tone: MenuTone::Normal,
                                });
                            }
                            if !cur.is_empty() {
                                cur.push(' ');
                            }
                            cur.push_str(word);
                        }
                        if !cur.is_empty() {
                            right_lines.push(MenuDetailLine {
                                left: cur,
                                right: String::new(),
                                tone: MenuTone::Normal,
                            });
                        }
                    }
                }
            }
        }

        let timer_frac = (self.credits_timer_s / RETAIL_CREDITS_PAGE_DURATION_S).clamp(0.0, 1.0);
        MenuPanelView {
            header_right: format!(
                "PAGE {:02} / {:02} // {}",
                cur_page + 1,
                page_count,
                if self.credits_paused { "PAUSED" } else { "AUTO 4.0S" }
            ),
            left_title: format!("{title_str} (MISC/CREDZ_E.TXT)"),
            sub_tabs: self.build_controls_sub_tabs(),
            active_sub_tab: ControlsSubPage::Credits.index(),
            left_rows,
            selected_row: cur_page,
            right_title: format!("{title_str} — PAGE {:02} / {:02}", cur_page + 1, page_count),
            right_lines,
            right_gauge: Some((
                if self.credits_paused {
                    "AUTO-ADVANCE PAUSED".to_string()
                } else {
                    format!(
                        "NEXT PAGE ({:.1}S / {:.1}S)",
                        self.credits_timer_s.min(RETAIL_CREDITS_PAGE_DURATION_S),
                        RETAIL_CREDITS_PAGE_DURATION_S
                    )
                },
                timer_frac,
                if self.credits_paused {
                    MenuTone::Muted
                } else {
                    MenuTone::Accent
                },
            )),
            footer_summary: format!(
                "RICHARD BURNS RALLY — PAGE {:02}/{:02} | LANGUAGE: {}",
                cur_page + 1,
                page_count,
                self.locale_code.native_label()
            ),
            footer_actions:
                "[Q/E] SUB-PAGE  [UP/DN/ENTER/SPACE] PAGE  [P] PAUSE/RESUME  [R] RESTART"
                    .to_string(),
        }
    }

    pub(crate) fn build_replays_panel(&self) -> MenuPanelView {
        let all_indices: Vec<usize> = (0..self.replay_items.len()).collect();
        self.build_replays_panel_from_indices(&all_indices, self.selected_replay_row, false)
    }

    /// Builds the `FE[126]` (`LoadPacecar`) panel filtered strictly to ghosts/replays matching the
    /// currently selected stage (`R1-A6-3`, `RBR!0x0056fe60 -> 0x0057fa70`).
    pub(crate) fn build_pacecar_panel(&self, selected_row: usize) -> MenuPanelView {
        let matching = self.pacecar_indices_for_selected_stage();
        self.build_replays_panel_from_indices(&matching, selected_row, true)
    }

    fn build_replays_panel_from_indices(
        &self,
        indices: &[usize],
        selected_row: usize,
        pacecar_mode: bool,
    ) -> MenuPanelView {
        let clamped_sel = selected_row.min(indices.len().saturating_sub(1));
        let left_rows: Vec<MenuPanelRow> = indices
            .iter()
            .filter_map(|&i| self.replay_items.get(i))
            .map(|it| MenuPanelRow {
                label: it.title.clone(),
                value_text: it.duration_hint.clone(),
                badge: Some(it.format_badge.clone()),
                badge_tone: match it.format_badge.as_str() {
                    "RBRRPL" => MenuTone::Good,
                    "GHO" | "GHC" => MenuTone::Accent,
                    _ => MenuTone::Warning,
                },
                bar_01: None,
                checked: None,
            })
            .collect();

        let mut right_lines = vec![MenuDetailLine {
            left: if pacecar_mode {
                "STAGE PACECARS & GHOSTS".to_string()
            } else {
                "COMPATIBLE REPLAY & GHOST FORMATS".to_string()
            },
            right: format!("{} FOUND", left_rows.len()),
            tone: MenuTone::Heading,
        }];
        if let Some(it) = indices
            .get(clamped_sel)
            .and_then(|&i| self.replay_items.get(i))
        {
            right_lines.push(MenuDetailLine {
                left: it.title.to_uppercase(),
                right: it.format_badge.clone(),
                tone: MenuTone::Accent,
            });
            right_lines.push(MenuDetailLine {
                left: "SOURCE".to_string(),
                right: it.subtitle.chars().rev().take(30).collect::<String>().chars().rev().collect(),
                tone: MenuTone::Normal,
            });
            if let Some(sid) = it.stage_id {
                right_lines.push(MenuDetailLine {
                    left: "STAGE ID".to_string(),
                    right: format!("#{sid}"),
                    tone: MenuTone::Normal,
                });
            }
            right_lines.push(MenuDetailLine {
                left: "DURATION / SIZE".to_string(),
                right: it.duration_hint.clone(),
                tone: MenuTone::Good,
            });
        }
        let replay_cam_key = {
            let raw = self.bindings.get(BindAction::CycleCamera).trim();
            if raw.is_empty() {
                "C".to_string()
            } else {
                short_key_label(raw)
            }
        };
        right_lines.push(MenuDetailLine {
            left: format!("PRESS [{replay_cam_key}] DURING PLAYBACK TO CYCLE"),
            right: String::new(),
            tone: MenuTone::Muted,
        });
        right_lines.push(MenuDetailLine {
            left: "TRACKSIDE .DLS TV BROADCAST CAMERAS!".to_string(),
            right: String::new(),
            tone: MenuTone::Heading,
        });

        MenuPanelView {
            header_right: format!(
                "{} {}",
                left_rows.len(),
                self.tr_ui("REPLAYS", "REPLAYS & GHOSTS")
            ),
            left_title: if pacecar_mode {
                self.tr_ui("LD_GHOSTCAR", "LOAD PACECAR")
            } else {
                self.tr_ui("REPLAYS", "USER REPLAYS + GHOSTS.RBZ (.GHO/.RPL)")
            },
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            left_rows,
            selected_row: clamped_sel,
            right_title: if pacecar_mode {
                self.tr_ui("LD_GHOSTCAR", "PACECAR DETAILS")
            } else {
                self.tr_ui("VIEWREPLAY", "REPLAY DETAILS & TV CAMERAS")
            },
            right_lines,
            right_gauge: None,
            footer_summary: "SUPPORTS .RBRRPL, AUTHENTIC RBR .GHO (GHOSTCAR V2), .GHC & .RPL"
                .to_string(),
            footer_actions: if self.locale_code == LocaleCode::Eng {
                "[ENTER] WATCH 3D REPLAY (WITH TV CAMS)   [G] RACE AS GHOST".to_string()
            } else {
                format!(
                    "[ENTER] {}   [G] {}",
                    self.tr_ui("VIEWREPLAY", "WATCH REPLAY"),
                    self.tr_ui("GHOSTCARS", "RACE AS GHOST")
                )
            },
        }
    }
}

fn wrap_uppercase(text: &str, max_chars: usize) -> Vec<String> {
    let mut lines = Vec::new();
    for para in text.lines() {
        let mut cur = String::new();
        let mut cur_chars = 0usize;
        for word in para.split_whitespace() {
            let up = word.to_uppercase();
            let up_chars = up.chars().count();
            if cur.is_empty() {
                cur = up;
                cur_chars = up_chars;
            } else if cur_chars + 1 + up_chars <= max_chars {
                cur.push(' ');
                cur.push_str(&up);
                cur_chars += 1 + up_chars;
            } else {
                lines.push(cur);
                cur = up;
                cur_chars = up_chars;
            }
        }
        if !cur.is_empty() {
            lines.push(cur);
        }
    }
    lines
}

fn keycode_to_telemetry_char(code: KeyCode, field: TelemetryTextField) -> Option<char> {
    let digit = match code {
        KeyCode::Digit0 | KeyCode::Numpad0 => Some('0'),
        KeyCode::Digit1 | KeyCode::Numpad1 => Some('1'),
        KeyCode::Digit2 | KeyCode::Numpad2 => Some('2'),
        KeyCode::Digit3 | KeyCode::Numpad3 => Some('3'),
        KeyCode::Digit4 | KeyCode::Numpad4 => Some('4'),
        KeyCode::Digit5 | KeyCode::Numpad5 => Some('5'),
        KeyCode::Digit6 | KeyCode::Numpad6 => Some('6'),
        KeyCode::Digit7 | KeyCode::Numpad7 => Some('7'),
        KeyCode::Digit8 | KeyCode::Numpad8 => Some('8'),
        KeyCode::Digit9 | KeyCode::Numpad9 => Some('9'),
        _ => None,
    };
    if field == TelemetryTextField::UdpPort {
        return digit;
    }
    if digit.is_some() {
        return digit;
    }
    Some(match code {
        KeyCode::Period | KeyCode::NumpadDecimal => '.',
        KeyCode::Semicolon => ':',
        KeyCode::KeyA => 'a',
        KeyCode::KeyB => 'b',
        KeyCode::KeyC => 'c',
        KeyCode::KeyD => 'd',
        KeyCode::KeyE => 'e',
        KeyCode::KeyF => 'f',
        KeyCode::KeyH => 'h',
        KeyCode::KeyL => 'l',
        KeyCode::KeyO => 'o',
        KeyCode::KeyS => 's',
        KeyCode::KeyT => 't',
        _ => return None,
    })
}

#[allow(clippy::type_complexity)]
pub(crate) fn seed_ffb_from_ngp_ini(game_root: &Path) -> FfbSettings {
    let mut ffb = FfbSettings::default();
    let ngp = load_ngp_ini_settings(game_root);
    // `NGP.dll!0x100414b4..0x100415e9`: `<= 0` means disabled/unchanged (`100%`), with no
    // 250% upper cap (DD wheels routinely use `300..1000`, floored at `1.0` at `0x100415ce`).
    if ngp.ffb_sensitivity_tarmac > 0.0 {
        ffb.sensitivity_tarmac_pct = ngp.ffb_sensitivity_tarmac.clamp(1.0, 1000.0);
    }
    if ngp.ffb_sensitivity_gravel > 0.0 {
        ffb.sensitivity_gravel_pct = ngp.ffb_sensitivity_gravel.clamp(1.0, 1000.0);
    }
    if ngp.ffb_sensitivity_snow > 0.0 {
        ffb.sensitivity_snow_pct = ngp.ffb_sensitivity_snow.clamp(1.0, 1000.0);
    }
    // `NGP.dll!0x10064844`: `ffbDeadZoneThreshold <= 0` disables deadzone clipping (never
    // fabricate `0.10` from `[NGP]`!).
    ffb.deadzone = ngp.ffb_deadzone.clamp(0.0, 0.25);
    ffb.deadzone_threshold = ngp.ffb_deadzone_threshold.clamp(0.0, 0.50);
    if let Some(inv) = ngp.constant_force_invert {
        ffb.invert = inv;
    }
    ffb
}

/// Seeds [`TelemetryConfig`] defaults from `RichardBurnsRally.ini` `[NGP]` keys (`udpTelemetry`,
/// `udpTelemetryEndpoints`, `telemetryRecording`, `telemetryTics`, `A6-O1-2`), before any
/// user-saved `controls.ini` `[Telemetry]` overrides are applied.
pub(crate) fn seed_telemetry_from_ngp_ini(game_root: &Path) -> TelemetryConfig {
    let mut cfg = TelemetryConfig::default();
    let ngp = load_ngp_ini_settings(game_root);
    cfg.udp_enabled = ngp.udp_telemetry;
    cfg.record_tsv = ngp.telemetry_recording;
    cfg.record_rate_hz = (300u32 / ngp.telemetry_tics.max(1)).clamp(1, 300) as u16;
    if let Some(endpoints) = ngp.udp_telemetry_endpoints
        && let Some((first_host, first_port)) = endpoints.first()
    {
        cfg.udp_host = first_host.clone();
        cfg.udp_port = *first_port;
        cfg.extra_udp_endpoints = endpoints[1..]
            .iter()
            .map(|(h, p)| format!("{h}:{p}"))
            .collect();
    }
    cfg.sanitized()
}

#[derive(Debug, Clone)]
struct SavedControlsExtras {
    audio_mixer: AudioMixerGains,
    camera_settings: RbrCameraSettings,
    gear_settings: RbrGearSettings,
    render_quality: RenderQualityPreset,
    particle_quality: ParticleQualityPreset,
    render_car_shadow: bool,
    use_cubic_env_maps: bool,
    enable_filters: bool,
    has_audio_section: bool,
    has_camera_section: bool,
    has_options_section: bool,
    has_hud_section: bool,
    has_gauger_scale: bool,
    display_plugins: DisplayPluginsConfig,
    active_profile_name: Option<String>,
    speech_locale: Option<LocaleCode>,
}

impl Default for SavedControlsExtras {
    fn default() -> Self {
        Self {
            audio_mixer: AudioMixerGains::retail_default(),
            camera_settings: RbrCameraSettings::default(),
            gear_settings: RbrGearSettings::default(),
            render_quality: RenderQualityPreset::High,
            particle_quality: ParticleQualityPreset::High,
            render_car_shadow: true,
            use_cubic_env_maps: true,
            enable_filters: false,
            has_audio_section: false,
            has_camera_section: false,
            has_options_section: false,
            has_hud_section: false,
            has_gauger_scale: false,
            display_plugins: DisplayPluginsConfig::default(),
            active_profile_name: None,
            speech_locale: None,
        }
    }
}

#[allow(clippy::type_complexity)]
fn load_saved_controls(
    path: &Path,
    base_filter: InputFilterConfig,
    game_root: Option<&Path>,
) -> (
    InputFilterConfig,
    FfbSettings,
    LocaleCode,
    HudCustomization,
    SimRigConfig,
    TelemetryConfig,
    String,
    u8,
    CockpitConfig,
    SavedControlsExtras,
) {
    let mut filter = base_filter;
    let mut ffb = game_root.map_or_else(FfbSettings::default, seed_ffb_from_ngp_ini);
    let mut locale = LocaleCode::Eng;
    let mut hud = HudCustomization::default();
    let mut sim_rig = SimRigConfig::default();
    let mut telemetry = game_root.map_or_else(TelemetryConfig::default, seed_telemetry_from_ngp_ini);
    let mut ai_theme = "stock".to_string();
    let mut ai_diff = DEFAULT_AI_THEME_DIFFICULTY;
    let mut cockpit = CockpitConfig::default();
    let mut extras = SavedControlsExtras::default();
    if let Some(root) = game_root {
        extras.display_plugins = DisplayPluginsConfig::seed_from_game_root(root);
    }
    if let Some(saves_dir) = path.parent() {
        extras.display_plugins.apply_saved_tomls(saves_dir);
    }
    let Ok(bytes) = fs::read(path) else {
        return (
            filter, ffb, locale, hud, sim_rig, telemetry, ai_theme, ai_diff, cockpit, extras,
        );
    };
    let doc = IniDoc::parse_utf8_or_latin1(&bytes);
    if let Some(sec) = doc.section("UI") {
        if let Some(raw_lang) = sec.get_unquoted("language")
            && let Some(parsed) = LocaleCode::from_code(raw_lang)
        {
            locale = parsed;
        }
        if let Some(raw_sp) = sec.get_unquoted("speech_language")
            && let Some(parsed) = LocaleCode::from_code(raw_sp)
        {
            extras.speech_locale = Some(parsed);
        }
    }
    if let Some(sec) = doc.section("PROFILE")
        && let Some(raw_prof) = sec.get_unquoted("active_profile")
    {
        let trimmed = raw_prof.trim();
        if !trimmed.is_empty() {
            extras.active_profile_name = Some(trimmed.to_string());
        }
    }
    if let Some(sec) = doc.section("AI") {
        if let Some(raw_theme) = sec.get_unquoted("theme") {
            let trimmed = raw_theme.trim();
            if !trimmed.is_empty() {
                ai_theme = trimmed.to_string();
            }
        }
        if let Some(raw_diff) = sec
            .get_unquoted("difficulty")
            .and_then(|s| s.trim().parse::<i32>().ok())
        {
            ai_diff = raw_diff.clamp(0, 33) as u8;
        }
    }
    if let Some(sec) = doc.section("HUD") {
        hud = HudCustomization::from_ini_section(sec);
        extras.has_hud_section = true;
    }
    if let Some(sec) = doc.section("Filter") {
        // `A6-O4-3`: preserve retail `PC_InputFilter.ini` rates (`0.3` RiseRate / `0.5` FallRate)
        // without fabricating a `0.5` lower floor; cap at retail `10.0` ceiling (`0x0055f43a`).
        if let Some(v) = sec.get_f32("kb_rise_rate")
            && v.is_finite()
        {
            filter.steer_digital.rise_rate = v.clamp(0.0, 10.0);
        }
        if let Some(v) = sec.get_f32("kb_fall_rate")
            && v.is_finite()
        {
            filter.steer_digital.fall_rate = v.clamp(0.0, 10.0);
        }
        if let Some(v) = sec.get_f32("kb_speed_fade")
            && v.is_finite()
        {
            filter.steer_digital.max_speed_fade = v.clamp(0.0, 0.85);
        }
        if let Some(v) = sec.get_f32("stick_speed_fade")
            && v.is_finite()
        {
            filter.steer_stick.max_speed_fade = v.clamp(0.0, 0.85);
        }
        if let Some(v) = sec.get_f32("axis_curve_c1")
            && v.is_finite()
        {
            filter.steer_axis.curve_c1 = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("axis_curve_c2")
            && v.is_finite()
        {
            filter.steer_axis.curve_c2 = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("axis_curve_c3")
            && v.is_finite()
        {
            filter.steer_axis.curve_c3 = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_bool("axis_active") {
            filter.steer_axis.active = v;
        }
        if let Some(v) = sec.get_bool("axis_parabolic") {
            filter.steer_axis.parabolic = v;
        }
        if let Some(v) = sec.get_f32("axis_speed_fade")
            && v.is_finite()
        {
            filter.steer_axis.max_speed_fade = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("axis_fade_speed")
            && v.is_finite()
        {
            filter.steer_axis.max_speed_fade_speed = v.clamp(0.0, 55.5556);
        }
        for (prefix, ch) in [
            ("throttle", &mut filter.throttle_axis),
            ("footbrake", &mut filter.footbrake_axis),
            ("handbrake", &mut filter.handbrake_axis),
            ("clutch", &mut filter.clutch_axis),
        ] {
            if let Some(v) = sec.get_f32(&format!("{prefix}_curve_c2"))
                && v.is_finite()
            {
                ch.set_curve_coeff(1, v.clamp(0.0, 1.0));
            }
            if let Some(v) = sec.get_f32(&format!("{prefix}_curve_c3"))
                && v.is_finite()
            {
                ch.set_curve_coeff(2, v.clamp(0.0, 1.0));
            }
            ch.parabolic = ch.curve_c2 > 0.0 || ch.curve_c3 > 0.0;
            if let Some(v) = sec.get_f32(&format!("{prefix}_rise_rate"))
                && v.is_finite()
            {
                ch.rise_rate = v.clamp(0.0, 10.0);
            }
            if let Some(v) = sec.get_f32(&format!("{prefix}_fall_rate"))
                && v.is_finite()
            {
                ch.fall_rate = v.clamp(0.0, 10.0);
            }
        }
    }
    let mut controls_ini_authored_dz = false;
    let mut controls_ini_authored_dz_threshold = false;
    if let Some(sec) = doc.section("FFB") {
        if let Some(v) = sec.get_bool("enabled") {
            ffb.enabled = v;
        }
        if let Some(v) = sec.get_bool("autocenter") {
            ffb.autocenter = v;
        }
        if let Some(v) = sec.get_f32("gain")
            && v.is_finite()
        {
            // Retail `RBR!0x00595de7`, `0x0056e455` (`A6-O7-7`): FFB `STRENGTH` max is `1.0`.
            ffb.gain = v.clamp(0.0, 1.0);
        }
        if let Some(v) = sec.get_f32("tarmac_pct")
            && v.is_finite()
        {
            ffb.sensitivity_tarmac_pct = v.clamp(1.0, 1000.0);
        }
        if let Some(v) = sec.get_f32("gravel_pct")
            && v.is_finite()
        {
            ffb.sensitivity_gravel_pct = v.clamp(1.0, 1000.0);
        }
        if let Some(v) = sec.get_f32("snow_pct")
            && v.is_finite()
        {
            ffb.sensitivity_snow_pct = v.clamp(1.0, 1000.0);
        }
        if let Some(v) = sec.get_f32("deadzone")
            && v.is_finite()
        {
            ffb.deadzone = v.clamp(0.0, 0.25);
            controls_ini_authored_dz = true;
        }
        if let Some(v) = sec.get_f32("deadzone_threshold")
            && v.is_finite()
        {
            ffb.deadzone_threshold = v.clamp(0.0, 0.50);
            controls_ini_authored_dz_threshold = true;
        }
        if let Some(v) = sec.get_f32("invert")
            && v.is_finite()
        {
            ffb.invert = v.abs() > 0.5;
        }
    }
    // Legacy migration ONLY when `controls.ini` itself authored `deadzone > 0` without
    // `deadzone_threshold` (never fabricate `0.10` for `[NGP]` INI values!).
    if controls_ini_authored_dz
        && !controls_ini_authored_dz_threshold
        && ffb.deadzone > 0.0
        && ffb.deadzone_threshold <= 0.0
    {
        ffb.deadzone_threshold = DEFAULT_FFB_DEADZONE_THRESHOLD;
    }
    sim_rig = SimRigConfig::from_ini(&doc);
    if let Some(sec) = doc.section("TELEMETRY") {
        telemetry = TelemetryConfig::from_ini_section(sec);
    }
    if let Some(sec) = doc.section("COCKPIT") {
        cockpit = CockpitConfig::from_ini_section(sec);
    }
    if let Some(sec) = doc.section("AUDIO") {
        extras.audio_mixer = AudioMixerGains::from_ini_section(sec, AudioMixerGains::retail_default());
        extras.has_audio_section = true;
    }
    if let Some(sec) = doc.section("CAMERA") {
        if let Some(v) = sec.get_f32("chase_radius_m")
            && v.is_finite()
        {
            extras.camera_settings.radius_m = v.clamp(3.0, 7.0);
        }
        if let Some(v) = sec.get_f32("chase_angle_deg")
            && v.is_finite()
        {
            extras.camera_settings.angle_deg = v.clamp(10.0, 16.0);
        }
        if let Some(v) = sec.get_f32("chase_view_angle_deg")
            && v.is_finite()
        {
            extras.camera_settings.view_angle_deg = v.clamp(9.0, 12.0);
        }
        if let Some(v) = sec.get_f32("chase_fov_deg")
            && v.is_finite()
        {
            extras.camera_settings.fov_deg = v.clamp(45.0, 105.0);
        }
        if let Some(v) = sec.get_bool("chase_rigid_follow") {
            extras.camera_settings.rigid_follow = v;
        }
        extras.has_camera_section = true;
    }
    if let Some(sec) = doc.section("OPTIONS") {
        if let Some(v) = sec.get_unquoted("render_quality") {
            extras.render_quality = RenderQualityPreset::from_ini_str(v);
        }
        if let Some(v) = sec.get_unquoted("particle_quality") {
            extras.particle_quality = ParticleQualityPreset::from_ini_str(v);
        }
        if let Some(v) = sec.get_bool("render_car_shadow") {
            extras.render_car_shadow = v;
        }
        if let Some(v) = sec.get_bool("use_cubic_env_maps") {
            extras.use_cubic_env_maps = v;
        }
        if let Some(v) = sec.get_bool("enable_filters") {
            extras.enable_filters = v;
        }
        if let Some(v) = sec.get_bool("auto_gears") {
            extras.gear_settings.auto_gears = v;
        }
        if let Some(v) = sec.get_bool("neutral_lock") {
            extras.gear_settings.neutral_lock = v;
        }
        if let Some(v) = sec.get_bool("clutch_help") {
            extras.gear_settings.clutch_help = v;
        }
        if let Some(v) = sec.get_bool("gear_protection") {
            extras.gear_settings.gear_protection = v;
        }
        extras.has_options_section = true;
    }
    extras.has_gauger_scale = doc
        .section("GAUGER")
        .and_then(|s| s.get_f32("scale"))
        .is_some_and(f32::is_finite);
    extras.display_plugins.apply_from_ini(&doc);
    (
        filter, ffb, locale, hud, sim_rig, telemetry, ai_theme, ai_diff, cockpit, extras,
    )
}

const fn ai_difficulty_label(level: u8) -> &'static str {
    match level {
        0..=6 => "RELAXED",
        9..=15 => "CLUBMAN",
        18..=21 => "PRO",
        24..=27 => "FAST",
        _ => "ALIEN",
    }
}

#[allow(clippy::too_many_arguments)]
fn save_controls(
    path: &Path,
    f: &InputFilterConfig,
    ffb: &FfbSettings,
    locale: LocaleCode,
    speech_locale: LocaleCode,
    hud: &HudCustomization,
    sim_rig: &SimRigConfig,
    telemetry: &TelemetryConfig,
    ai_theme_id: &str,
    ai_difficulty_level: u8,
    cockpit: &CockpitConfig,
    audio_mixer: &AudioMixerGains,
    camera_settings: &RbrCameraSettings,
    gear_settings: &RbrGearSettings,
    rbr_ini_settings: &RbrIniSettings,
    display_plugins: &DisplayPluginsConfig,
    active_profile_name: Option<&str>,
) -> std::io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let safe_theme = if ai_theme_id.trim().is_empty() {
        "stock"
    } else {
        ai_theme_id.trim()
    };
    let profile_section = active_profile_name
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map_or_else(String::new, |name| format!("[PROFILE]\nactive_profile = {name}\n\n"));
    let pedal_filters_ini = format!(
        "throttle_curve_c2 = {:.3}\nthrottle_curve_c3 = {:.3}\nthrottle_rise_rate = {:.3}\nthrottle_fall_rate = {:.3}\n\
         footbrake_curve_c2 = {:.3}\nfootbrake_curve_c3 = {:.3}\nfootbrake_rise_rate = {:.3}\nfootbrake_fall_rate = {:.3}\n\
         handbrake_curve_c2 = {:.3}\nhandbrake_curve_c3 = {:.3}\nhandbrake_rise_rate = {:.3}\nhandbrake_fall_rate = {:.3}\n\
         clutch_curve_c2 = {:.3}\nclutch_curve_c3 = {:.3}\nclutch_rise_rate = {:.3}\nclutch_fall_rate = {:.3}",
        f.throttle_axis.curve_c2,
        f.throttle_axis.curve_c3,
        f.throttle_axis.rise_rate,
        f.throttle_axis.fall_rate,
        f.footbrake_axis.curve_c2,
        f.footbrake_axis.curve_c3,
        f.footbrake_axis.rise_rate,
        f.footbrake_axis.fall_rate,
        f.handbrake_axis.curve_c2,
        f.handbrake_axis.curve_c3,
        f.handbrake_axis.rise_rate,
        f.handbrake_axis.fall_rate,
        f.clutch_axis.curve_c2,
        f.clutch_axis.curve_c3,
        f.clutch_axis.rise_rate,
        f.clutch_axis.fall_rate,
    );
    let text = format!(
        "[UI]\nlanguage = {}\nspeech_language = {}\n\n{}[AI]\ntheme = {}\ndifficulty = {}\n\n{}\n[Filter]\nkb_rise_rate = {:.3}\nkb_fall_rate = {:.3}\nkb_speed_fade = {:.3}\nstick_speed_fade = {:.3}\naxis_curve_c1 = {:.3}\naxis_curve_c2 = {:.3}\naxis_curve_c3 = {:.3}\naxis_active = {}\naxis_parabolic = {}\naxis_speed_fade = {:.3}\naxis_fade_speed = {:.3}\n{}\n\n[FFB]\nenabled = {}\nautocenter = {}\ngain = {:.3}\ntarmac_pct = {:.1}\ngravel_pct = {:.1}\nsnow_pct = {:.1}\ndeadzone = {:.3}\ndeadzone_threshold = {:.3}\ninvert = {}\n\n{}\n[CAMERA]\nchase_radius_m = {:.2}\nchase_angle_deg = {:.2}\nchase_view_angle_deg = {:.2}\nchase_fov_deg = {:.2}\nchase_rigid_follow = {}\n\n[OPTIONS]\nrender_quality = {}\nparticle_quality = {}\nrender_car_shadow = {}\nuse_cubic_env_maps = {}\nenable_filters = {}\nauto_gears = {}\nneutral_lock = {}\nclutch_help = {}\ngear_protection = {}\n\n{}\n{}\n{}\n{}",
        locale.ext(),
        speech_locale.ext(),
        profile_section,
        safe_theme,
        ai_difficulty_level.min(33),
        hud.format_ini_section(),
        f.steer_digital.rise_rate,
        f.steer_digital.fall_rate,
        f.steer_digital.max_speed_fade,
        f.steer_stick.max_speed_fade,
        f.steer_axis.curve_c1,
        f.steer_axis.curve_c2,
        f.steer_axis.curve_c3,
        u8::from(f.steer_axis.active),
        u8::from(f.steer_axis.parabolic),
        f.steer_axis.max_speed_fade,
        f.steer_axis.max_speed_fade_speed,
        pedal_filters_ini,
        u8::from(ffb.enabled),
        u8::from(ffb.autocenter),
        ffb.gain,
        ffb.sensitivity_tarmac_pct,
        ffb.sensitivity_gravel_pct,
        ffb.sensitivity_snow_pct,
        ffb.deadzone,
        ffb.deadzone_threshold,
        u8::from(ffb.invert),
        audio_mixer.format_ini_section(),
        camera_settings.radius_m,
        camera_settings.angle_deg,
        camera_settings.view_angle_deg,
        camera_settings.fov_deg,
        u8::from(camera_settings.rigid_follow),
        rbr_ini_settings.render_quality.ini_value(),
        rbr_ini_settings.particle_quality.ini_value(),
        u8::from(rbr_ini_settings.render_car_shadow),
        u8::from(rbr_ini_settings.use_cubic_env_maps),
        u8::from(rbr_ini_settings.enable_filters),
        u8::from(gear_settings.auto_gears),
        u8::from(gear_settings.neutral_lock),
        u8::from(gear_settings.clutch_help),
        u8::from(gear_settings.gear_protection),
        sim_rig.format_ini_sections(),
        telemetry.format_ini_section(),
        cockpit.format_ini_section(),
        display_plugins.format_ini_sections(),
    );
    rbr_formats::ini::write_atomic_bytes(path, text.as_bytes())
}

fn parse_track_id_from_spec(spec: &str) -> u32 {
    let low = spec.to_ascii_lowercase();
    if let Some(pos) = low.find("track-") {
        let rest = &low[pos + 6..];
        let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
        if let Ok(id) = digits.parse::<u32>() {
            return id;
        }
    }
    spec.parse::<u32>().unwrap_or(0)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CachedStageSurface {
    Resolved(&'static str),
    Unavailable,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StageSurfaceResolution {
    Authoritative(&'static str),
    NoStageDefault,
    Unavailable,
}

enum SelectionSurfaceKey {
    Resolved(String, &'static str),
    SurfaceUnavailable,
    NoCar,
}

fn normalize_stable_path(path: &Path) -> PathBuf {
    use std::path::Component;
    let mut out = PathBuf::new();
    for comp in path.components() {
        if !matches!(comp, Component::CurDir) {
            out.push(comp.as_os_str());
        }
    }
    out
}

fn rebased_shorter_relative_to_cwd(path: &Path, cwd: &Path) -> Option<PathBuf> {
    if !path.is_absolute() {
        return None;
    }
    let path_comps: Vec<std::path::Component<'_>> = path.components().collect();
    let cwd_comps: Vec<std::path::Component<'_>> = cwd.components().collect();
    let mut shared = 0usize;
    let mut p_prefix = PathBuf::new();
    let mut c_prefix = PathBuf::new();
    for (&pc, &cc) in path_comps.iter().zip(cwd_comps.iter()) {
        p_prefix.push(pc.as_os_str());
        c_prefix.push(cc.as_os_str());
        let same = if pc == cc {
            true
        } else if let (std::path::Component::Normal(pn), std::path::Component::Normal(cn)) =
            (pc, cc)
            && os_filename_case_equiv(&pn.to_string_lossy(), &cn.to_string_lossy())
        {
            #[cfg(unix)]
            {
                use std::os::unix::fs::MetadataExt;
                match (
                    fs::symlink_metadata(&p_prefix),
                    fs::symlink_metadata(&c_prefix),
                ) {
                    (Ok(mp), Ok(mc)) => {
                        mp.is_dir() && mc.is_dir() && mp.dev() == mc.dev() && mp.ino() == mc.ino()
                    }
                    _ => false,
                }
            }
            #[cfg(not(unix))]
            {
                false
            }
        } else {
            false
        };
        if !same {
            break;
        }
        shared += 1;
    }
    if shared == 0 {
        return None;
    }
    let mut rel = PathBuf::new();
    for _ in shared..cwd_comps.len() {
        rel.push("..");
    }
    for comp in &path_comps[shared..] {
        rel.push(comp.as_os_str());
    }
    if !rel.as_os_str().is_empty() && rel.as_os_str().len() < path.as_os_str().len() {
        Some(rel)
    } else {
        None
    }
}

fn symlink_metadata_lexical(path: &Path) -> std::io::Result<fs::Metadata> {
    match fs::symlink_metadata(path) {
        Ok(m) => Ok(m),
        Err(err) => {
            if let Ok(cwd) = std::env::current_dir()
                && let Some(rel) = rebased_shorter_relative_to_cwd(path, &cwd)
            {
                fs::symlink_metadata(rel)
            } else {
                Err(err)
            }
        }
    }
}

fn normalize_path_with_parent_mask(
    path: &Path,
    allowed_mask: Option<&[bool]>,
) -> (PathBuf, Vec<bool>) {
    use std::path::Component;
    let mut out = PathBuf::new();
    let mut collapsed_mask = Vec::new();
    let mut parent_idx = 0usize;
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                let allowed = allowed_mask
                    .is_none_or(|mask| mask.get(parent_idx).copied().unwrap_or(false));
                parent_idx += 1;
                // Collapse `..` ONLY when allowed by the observation mask AND the preceding
                // component is a confirmed physical non-symlink directory (`lstat` -> `is_dir()`).
                if allowed
                    && matches!(out.components().next_back(), Some(Component::Normal(_)))
                    && symlink_metadata_lexical(&out).is_ok_and(|m| m.is_dir())
                {
                    out.pop();
                    collapsed_mask.push(true);
                } else {
                    out.push(comp.as_os_str());
                    collapsed_mask.push(false);
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    (out, collapsed_mask)
}

fn normalize_for_live_canonical(path: &Path, obs_mask: &[bool]) -> PathBuf {
    use std::path::Component;
    let mut out = PathBuf::new();
    let mut parent_idx = 0usize;
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                let was_real = obs_mask.get(parent_idx).copied().unwrap_or(false);
                parent_idx += 1;
                // Collapse `..` when it was a real non-symlink dir at observation time AND is
                // either still a real dir OR has since been deleted (not replaced by a symlink).
                let is_still_real_or_deleted = match symlink_metadata_lexical(&out) {
                    Ok(meta) => meta.is_dir(),
                    Err(_) => true,
                };
                if was_real
                    && matches!(out.components().next_back(), Some(Component::Normal(_)))
                    && is_still_real_or_deleted
                {
                    out.pop();
                } else {
                    out.push(comp.as_os_str());
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
}

#[cfg(target_os = "macos")]
fn prefold_apfs_unicode_outliers(s: &str) -> String {
    // Exhaustively verified across all 1,114,112 Unicode scalar values: the only 11 code points
    // where APFS casefold/NFD equivalence extends beyond CoreFoundation's
    // `CFStringNormalize(NFD) -> CFStringFold(kCFCompareCaseInsensitive) -> CFStringNormalize(NFD)`
    // are the 9 historical Cyrillic small variants (`U+1C80..=U+1C88`) and 2 Vithkuqi NFD
    // decompositions (`U+105C9`, `U+105E4`).
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '\u{1C80}' => out.push('\u{0432}'),
            '\u{1C81}' => out.push('\u{0434}'),
            '\u{1C82}' => out.push('\u{043E}'),
            '\u{1C83}' => out.push('\u{0441}'),
            '\u{1C84}' | '\u{1C85}' => out.push('\u{0442}'),
            '\u{1C86}' => out.push('\u{044A}'),
            '\u{1C87}' => out.push('\u{0463}'),
            '\u{1C88}' => out.push('\u{A64B}'),
            '\u{105C9}' => out.push_str("\u{105D2}\u{0307}"),
            '\u{105E4}' => out.push_str("\u{105DA}\u{0307}"),
            other => out.push(other),
        }
    }
    out
}

#[cfg(target_os = "macos")]
fn cfstring_canonical_case_eq(a: &str, b: &str) -> bool {
    use std::ffi::c_void;
    const K_CF_STRING_ENCODING_UTF8: u32 = 0x0800_0100;
    const K_CF_STRING_NORMALIZATION_FORM_D: isize = 0;
    const K_CF_COMPARE_CASE_INSENSITIVE: usize = 1;

    #[link(name = "CoreFoundation", kind = "framework")]
    unsafe extern "C" {
        fn CFStringCreateWithBytes(
            alloc: *const c_void,
            bytes: *const u8,
            num_bytes: isize,
            encoding: u32,
            is_external_representation: u8,
        ) -> *const c_void;
        fn CFStringCreateMutableCopy(
            alloc: *const c_void,
            max_length: isize,
            the_string: *const c_void,
        ) -> *mut c_void;
        fn CFStringNormalize(the_string: *mut c_void, the_form: isize);
        fn CFStringFold(the_string: *mut c_void, the_flags: usize, the_locale: *const c_void);
        fn CFStringCompare(
            the_string1: *const c_void,
            the_string2: *const c_void,
            compare_options: usize,
        ) -> isize;
        fn CFRelease(cf: *const c_void);
    }

    // SAFETY: `s` is a valid UTF-8 slice with non-negative `isize` length; returned CF handles are
    // null-checked and every owned CF handle is unconditionally released on error or by the caller.
    let prepare_folded_nfd = |s: &str| -> *mut c_void {
        let Ok(len) = isize::try_from(s.len()) else {
            return std::ptr::null_mut();
        };
        unsafe {
            let raw = CFStringCreateWithBytes(
                std::ptr::null(),
                s.as_ptr(),
                len,
                K_CF_STRING_ENCODING_UTF8,
                0,
            );
            if raw.is_null() {
                return std::ptr::null_mut();
            }
            let mut_str = CFStringCreateMutableCopy(std::ptr::null(), 0, raw);
            CFRelease(raw);
            if mut_str.is_null() {
                return std::ptr::null_mut();
            }
            CFStringNormalize(mut_str, K_CF_STRING_NORMALIZATION_FORM_D);
            CFStringFold(mut_str, K_CF_COMPARE_CASE_INSENSITIVE, std::ptr::null());
            CFStringNormalize(mut_str, K_CF_STRING_NORMALIZATION_FORM_D);
            mut_str
        }
    };

    let pa = prefold_apfs_unicode_outliers(a);
    let pb = prefold_apfs_unicode_outliers(b);
    let cf_a = prepare_folded_nfd(&pa);
    if cf_a.is_null() {
        return false;
    }
    let cf_b = prepare_folded_nfd(&pb);
    if cf_b.is_null() {
        unsafe { CFRelease(cf_a.cast()) };
        return false;
    }
    let cmp = unsafe {
        let r = CFStringCompare(cf_a.cast(), cf_b.cast(), 0);
        CFRelease(cf_b.cast());
        CFRelease(cf_a.cast());
        r
    };
    cmp == 0
}

fn os_filename_case_equiv(a: &str, b: &str) -> bool {
    if a == b {
        return true;
    }
    let low_a = a.to_lowercase();
    let low_b = b.to_lowercase();
    if low_a == low_b {
        return true;
    }
    #[cfg(target_os = "macos")]
    {
        // Full APFS-equivalent NFD + Unicode case folding (0 misses across all 1,114,112 scalar
        // values; keeps `I` vs dotless `ı`, `e` vs `é`, and ignorable chars distinct).
        cfstring_canonical_case_eq(&low_a, &low_b)
    }
    #[cfg(not(target_os = "macos"))]
    {
        false
    }
}

/// Resolves all canonical on-disk classic stage stems `(exact_bases, ambiguous_hardlinked_aliases)`.
/// Collects both `.col` and `.mat` stems so differently-cased `.col`/`.mat` pairs never drop the
/// `.col` key when `.mat` is later removed, and only falls back to `ambiguous_hardlinked_aliases`
/// when neither `.col` nor `.mat` resolves unambiguously.
fn canonical_classic_entry_keys(
    canon_parent: &Path,
    stem_name: &std::ffi::OsStr,
) -> (Vec<PathBuf>, Vec<PathBuf>) {
    let base = canon_parent.join(stem_name);
    let mut exact_bases: Vec<PathBuf> = Vec::new();
    #[cfg_attr(not(unix), allow(unused_mut))]
    let mut fallback_ambiguous: Vec<PathBuf> = Vec::new();
    let push_unique = |vec: &mut Vec<PathBuf>, p: PathBuf| {
        if !vec.contains(&p) {
            vec.push(p);
        }
    };

    for ext in ["col", "mat"] {
        let candidate = base.with_extension(ext);
        let Ok(lmeta) = fs::symlink_metadata(&candidate) else {
            continue;
        };
        if !lmeta.file_type().is_symlink() {
            if let Ok(canon_file) = fs::canonicalize(&candidate) {
                push_unique(&mut exact_bases, canon_file.with_extension(""));
            }
            continue;
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::MetadataExt;
            let target_id = (lmeta.dev(), lmeta.ino());
            let wanted_name = candidate.file_name();
            if let Ok(entries) = fs::read_dir(canon_parent) {
                let mut same_inode_names = Vec::new();
                let mut exact_hit = None;
                for entry in entries.flatten() {
                    if let Ok(em) = entry.metadata()
                        && (em.dev(), em.ino()) == target_id
                    {
                        let fname = entry.file_name();
                        if wanted_name == Some(fname.as_os_str()) {
                            exact_hit = Some(canon_parent.join(&fname).with_extension(""));
                            break;
                        }
                        same_inode_names.push(fname);
                    }
                }
                if let Some(hit) = exact_hit {
                    push_unique(&mut exact_bases, hit);
                    continue;
                }
                if same_inode_names.len() == 1 {
                    push_unique(
                        &mut exact_bases,
                        canon_parent.join(&same_inode_names[0]).with_extension(""),
                    );
                    continue;
                }
                if let Some(wanted_str) = wanted_name.map(|n| n.to_string_lossy()) {
                    let mut equiv_matches = same_inode_names.iter().filter(|n| {
                        os_filename_case_equiv(&n.to_string_lossy(), &wanted_str)
                    });
                    if let Some(first) = equiv_matches.next()
                        && equiv_matches.next().is_none()
                    {
                        push_unique(
                            &mut exact_bases,
                            canon_parent.join(first).with_extension(""),
                        );
                        continue;
                    }
                }
                for fname in same_inode_names {
                    push_unique(
                        &mut fallback_ambiguous,
                        canon_parent.join(fname).with_extension(""),
                    );
                }
            }
        }
    }

    if !exact_bases.is_empty() {
        return (exact_bases, Vec::new());
    }
    (vec![base], fallback_ambiguous)
}

fn path_is_non_symlink_dir_chain(path: &Path) -> bool {
    let mut cur = PathBuf::new();
    for comp in path.components() {
        cur.push(comp);
        if !symlink_metadata_lexical(&cur).is_ok_and(|m| m.is_dir()) {
            return false;
        }
    }
    !cur.as_os_str().is_empty()
}

fn logical_component_same_entry(
    a_prefix: &Path,
    ac: std::path::Component<'_>,
    b_prefix: &Path,
    bc: std::path::Component<'_>,
    is_btb: bool,
    is_final: bool,
) -> bool {
    if ac == bc {
        return true;
    }
    let (std::path::Component::Normal(an), std::path::Component::Normal(bn)) = (ac, bc) else {
        return false;
    };
    if !os_filename_case_equiv(&an.to_string_lossy(), &bn.to_string_lossy()) {
        return false;
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let same_lstat = |p1: &Path, p2: &Path| -> bool {
            match (symlink_metadata_lexical(p1), symlink_metadata_lexical(p2)) {
                (Ok(m1), Ok(m2)) => m1.dev() == m2.dev() && m1.ino() == m2.ino(),
                _ => false,
            }
        };
        if !is_final || is_btb {
            same_lstat(a_prefix, b_prefix)
        } else {
            ["col", "mat"].iter().any(|ext| {
                same_lstat(&a_prefix.with_extension(ext), &b_prefix.with_extension(ext))
            })
        }
    }
    #[cfg(not(unix))]
    {
        let _ = (a_prefix, b_prefix, is_btb, is_final);
        false
    }
}

fn logical_routes_same_entries(a: &Path, b: &Path, is_btb: bool) -> bool {
    if a == b {
        return true;
    }
    let a_comps: Vec<std::path::Component<'_>> = a.components().collect();
    let b_comps: Vec<std::path::Component<'_>> = b.components().collect();
    if a_comps.len() != b_comps.len() {
        return false;
    }
    let mut a_prefix = PathBuf::new();
    let mut b_prefix = PathBuf::new();
    let last_idx = a_comps.len().saturating_sub(1);
    for (idx, (ac, bc)) in a_comps.into_iter().zip(b_comps).enumerate() {
        a_prefix.push(ac.as_os_str());
        b_prefix.push(bc.as_os_str());
        if !logical_component_same_entry(
            &a_prefix,
            ac,
            &b_prefix,
            bc,
            is_btb,
            idx == last_idx,
        ) {
            return false;
        }
    }
    true
}

fn query_aligns_with_recorded_route(q_path: &Path, cand_path: &Path, is_btb: bool) -> bool {
    if logical_routes_same_entries(q_path, cand_path, is_btb) {
        return true;
    }
    use std::path::Component;
    let q_comps: Vec<Component<'_>> = q_path.components().collect();
    let cand_comps: Vec<Component<'_>> = cand_path.components().collect();
    if q_comps.len() <= cand_comps.len() {
        return false;
    }
    let q_len = q_comps.len();
    let cand_len = cand_comps.len();
    let mut q_prefixes: Vec<PathBuf> = Vec::with_capacity(q_len);
    let mut cur = PathBuf::new();
    for comp in &q_comps {
        cur.push(comp.as_os_str());
        q_prefixes.push(cur.clone());
    }
    let mut cand_prefixes: Vec<PathBuf> = Vec::with_capacity(cand_len);
    cur.clear();
    for comp in &cand_comps {
        cur.push(comp.as_os_str());
        cand_prefixes.push(cur.clone());
    }

    // Record every collapsible balanced real-directory detour `[start_idx..=parent_idx]` in
    // `q_comps` (`Dir/..` or nested `Outer/Inner/../..`) where every popped component is a
    // confirmed physical non-symlink directory (`lstat` -> `is_dir()`).
    let mut skip_targets: Vec<Vec<usize>> = vec![Vec::new(); q_len];
    let mut stack: Vec<(usize, PathBuf, bool)> = Vec::new();
    let mut norm_cur = PathBuf::new();
    for (idx, comp) in q_comps.iter().enumerate() {
        match comp {
            Component::CurDir => {
                skip_targets[idx].push(idx + 1);
            }
            Component::ParentDir => {
                if let Some((start_idx, prev_path, true)) = stack.last().cloned() {
                    stack.pop();
                    norm_cur = prev_path;
                    skip_targets[start_idx].push(idx + 1);
                } else {
                    norm_cur.push(comp.as_os_str());
                    stack.push((idx, norm_cur.clone(), false));
                }
            }
            Component::Normal(_) => {
                let prev = norm_cur.clone();
                norm_cur.push(comp.as_os_str());
                let is_real_dir = symlink_metadata_lexical(&norm_cur).is_ok_and(|m| m.is_dir());
                stack.push((idx, prev, is_real_dir));
            }
            other => {
                norm_cur.push(other.as_os_str());
                stack.clear();
            }
        }
    }

    let mut dp = vec![vec![false; cand_len + 1]; q_len + 1];
    dp[q_len][cand_len] = true;
    for qi in (0..=q_len).rev() {
        for ci in (0..=cand_len).rev() {
            if qi == q_len && ci == cand_len {
                continue;
            }
            let mut ok = false;
            if qi < q_len {
                for &next_qi in &skip_targets[qi] {
                    if dp[next_qi][ci] {
                        ok = true;
                        break;
                    }
                }
            }
            if !ok && qi < q_len && ci < cand_len && dp[qi + 1][ci + 1] {
                ok = logical_component_same_entry(
                    &q_prefixes[qi],
                    q_comps[qi],
                    &cand_prefixes[ci],
                    cand_comps[ci],
                    is_btb,
                    ci + 1 == cand_len,
                );
            }
            dp[qi][ci] = ok;
        }
    }
    dp[0][0]
}

fn anchor_stage_base(stage_base: &Path) -> PathBuf {
    if stage_base.is_relative() {
        std::env::current_dir()
            .map(|cwd| cwd.join(stage_base))
            .unwrap_or_else(|_| stage_base.to_path_buf())
    } else {
        stage_base.to_path_buf()
    }
}

fn stage_canonical_keys_with_aliases(
    stage_base: &Path,
    anchored: &Path,
    is_btb: bool,
) -> (Vec<PathBuf>, Vec<PathBuf>) {
    if is_btb {
        return (
            vec![
                fs::canonicalize(stage_base)
                    .unwrap_or_else(|_| normalize_path_with_parent_mask(anchored, None).0),
            ],
            Vec::new(),
        );
    }
    if let (Some(parent), Some(name)) = (stage_base.parent(), stage_base.file_name())
        && let Ok(canon_parent) = fs::canonicalize(parent)
    {
        return canonical_classic_entry_keys(&canon_parent, name);
    }
    (
        vec![normalize_path_with_parent_mask(anchored, None).0],
        Vec::new(),
    )
}

struct StageExpectationLookup {
    logical_keys: Vec<PathBuf>,
    recorded_entry: (PathBuf, Vec<bool>, bool),
    canonical_keys: Vec<PathBuf>,
    ambiguous_aliases: Vec<PathBuf>,
    is_btb: bool,
}

fn stage_expectation_keys(stage_base: &Path) -> StageExpectationLookup {
    // Keep filesystem probes on the caller's I/O path (or cwd-stripped fallback in
    // `symlink_metadata_lexical`) so valid relative paths near `PATH_MAX` never fail with
    // `ENAMETOOLONG` after lexical anchoring.
    let is_btb = rbr_formats::btb::is_btb_stage_dir(stage_base);
    let anchored = anchor_stage_base(stage_base);
    let stable = normalize_stable_path(&anchored);
    let (collapsed, obs_mask) = normalize_path_with_parent_mask(&anchored, None);
    let (canonical_keys, ambiguous_aliases) =
        stage_canonical_keys_with_aliases(stage_base, &anchored, is_btb);
    let mut logical_keys = Vec::with_capacity(2);
    logical_keys.push(stable.clone());
    if collapsed != stable {
        logical_keys.push(collapsed);
    }
    StageExpectationLookup {
        logical_keys,
        recorded_entry: (stable, obs_mask, is_btb),
        canonical_keys,
        ambiguous_aliases,
        is_btb,
    }
}

fn stage_base_has_explicit_sidecar(stage_base: &Path) -> bool {
    if rbr_formats::btb::is_btb_stage_dir(stage_base) {
        let track_ini = stage_base.join("track.ini");
        if !fs::metadata(&track_ini).is_ok_and(|m| m.is_file()) {
            return false;
        }
        let Ok(bytes) = fs::read(&track_ini) else {
            return false;
        };
        let doc = IniDoc::parse_utf8_or_latin1(&bytes);
        return doc
            .section("INFO")
            .and_then(|sec| sec.get_unquoted("physics"))
            .map(str::trim)
            .is_some_and(|s| !s.is_empty());
    }
    // Classic `.mat` exists solely for surface metadata, so any present entry (including a
    // dangling symlink) marks the stage as expecting explicit surface metadata; actual reads in
    // `rbr-physics` still enforce regular-file guards so non-regular entries never block.
    fs::symlink_metadata(stage_base.with_extension("mat")).is_ok()
}

/// Resolves a classic stage ID (`10..=89`) to a stage spec in `catalog`, falling back to
/// `Maps/track-{id}_M` (`71..=89`) or `Maps/track-{id}_O` when uncataloged.
#[must_use]
pub(crate) fn resolve_stage_spec_for_id(catalog: &GameCatalog, stage_id: u32) -> String {
    let id_str = stage_id.to_string();
    let prefix = format!("track-{stage_id}_");
    let exact = format!("track-{stage_id}");
    if let Some(st) = catalog.stages.iter().find(|s| {
        let norm = s.spec.replace('\\', "/");
        let leaf = norm.rsplit('/').next().unwrap_or(&norm).to_ascii_lowercase();
        let stem = leaf.split('.').next().unwrap_or(&leaf);
        stem.starts_with(&prefix) || stem == exact || stem == id_str
    }) {
        return st.spec.clone();
    }
    if (71..=89).contains(&stage_id) {
        format!("Maps/track-{stage_id}_M")
    } else {
        format!("Maps/track-{stage_id}_O")
    }
}

pub(crate) fn resolve_stage_base(game_root: &Path, stage_stem: &str) -> PathBuf {
    if let Some(btb) = rbr_formats::btb::resolve_btb_stage_dir(game_root, stage_stem) {
        return btb;
    }
    let norm_stem = stage_stem.trim().replace('\\', "/");
    fn strip_known_ext(s: &str) -> &str {
        for ext in [".lbs", ".col", ".colx", ".dls", ".trk", ".mat"] {
            if let Some(prefix) = s.len().checked_sub(ext.len())
                && prefix > 0
                && s.is_char_boundary(prefix)
                && s[prefix..].eq_ignore_ascii_case(ext)
            {
                return &s[..prefix];
            }
        }
        s
    }
    let clean = strip_known_ext(&norm_stem);
    let p = PathBuf::from(clean);
    if p.is_absolute() {
        for ext in ["col", "lbs", "mat"] {
            if let Some(found) = rbr_formats::vfs::resolve_with_ext_ci(&p, ext) {
                return found.with_extension("");
            }
        }
        return p;
    }
    for prefix in ["", "Maps/"] {
        if !prefix.is_empty() && clean.to_ascii_lowercase().starts_with("maps/") {
            continue;
        }
        let rel = if prefix.is_empty() {
            clean.to_string()
        } else {
            format!("{prefix}{clean}")
        };
        for ext in ["col", "lbs", "mat"] {
            if let Some(found) = rbr_formats::vfs::resolve_path_ci(game_root, &format!("{rel}.{ext}"))
            {
                return found.with_extension("");
            }
        }
    }
    let direct = game_root.join(clean);
    if direct.with_extension("col").is_file()
        || fs::symlink_metadata(direct.with_extension("mat")).is_ok()
        || clean.to_ascii_lowercase().starts_with("maps/")
    {
        return direct;
    }
    game_root.join("Maps").join(clean)
}

const STAGE_PREVIEW_CACHE_CAP: usize = 64;
const MAX_MINIMAP_POINTS: usize = 144;
const MINIMAP_ELEVATION_SAMPLES: usize = 64;

#[derive(Default)]
struct StagePreviewCache {
    /// Most-recently-used entries at the front; caches `None` misses too.
    entries: Vec<(String, Option<Arc<StageMinimapPreview>>)>,
}

impl StagePreviewCache {
    fn get_or_load<F>(&mut self, key: &str, loader: F) -> Option<Arc<StageMinimapPreview>>
    where
        F: FnOnce() -> Option<StageMinimapPreview>,
    {
        if let Some(pos) = self.entries.iter().position(|(k, _)| k == key) {
            if pos != 0 {
                let item = self.entries.remove(pos);
                self.entries.insert(0, item);
            }
            return self.entries[0].1.clone();
        }
        let built = loader().map(Arc::new);
        self.entries.insert(0, (key.to_string(), built.clone()));
        if self.entries.len() > STAGE_PREVIEW_CACHE_CAP {
            self.entries.truncate(STAGE_PREVIEW_CACHE_CAP);
        }
        built
    }
}

fn build_menumap3d_preview(bank: &MenuMapBank, stage_spec: &str) -> Option<MenuMap3DPreview> {
    let tid = track_id_from_stage_spec(stage_spec)?;
    let (entry, is_reversed) = bank.lookup_stage(tid)?;
    if entry.vertices.len() < 4 {
        return None;
    }
    // `CPC_MenuMap3D::Load` (`rbr_sse_non4gb:0x00596ee0`) swaps `(x, y, z) -> (x, z_elev, y)`.
    let swap_yz = |p: [f32; 3]| [p[0], p[2], p[1]];
    let ribbon_verts: Vec<[f32; 3]> = entry.vertices.iter().map(|v| swap_yz(v.pos)).collect();
    let ribbon_v: Vec<f32> = entry.vertices.iter().map(|v| v.uv[1]).collect();
    let start_raw = entry
        .markers
        .iter()
        .find(|m| m.marker_type == MENUMAP_MARKER_START)
        .map(|m| swap_yz(m.pos));
    let finish_raw = entry
        .markers
        .iter()
        .find(|m| m.marker_type == MENUMAP_MARKER_FINISH)
        .map(|m| swap_yz(m.pos));
    // `rbr_sse_non4gb:0x005834c0`: swap Start and Finish markers on reversed stock stages.
    let (start_pos, finish_pos) = if is_reversed {
        (finish_raw, start_raw)
    } else {
        (start_raw, finish_raw)
    };
    let split_positions: Vec<[f32; 3]> = entry
        .markers
        .iter()
        .filter(|m| m.marker_type == MENUMAP_MARKER_SPLIT)
        .map(|m| swap_yz(m.pos))
        .collect();
    Some(MenuMap3DPreview {
        ribbon_verts,
        ribbon_v,
        start_pos,
        finish_pos,
        split_positions,
        is_reversed,
    })
}

/// Streams a stage's driveline & timing markers from disk (`<= 46 KB` for classic `.lbs`,
/// `driveline.ini` + `pacenotes.ini` only for BTB) and builds a GPU-ready [`StageMinimapPreview`],
/// attaching the retail rotating 3D `CPC_MenuMap3D` ribbon from `Misc/maps.rmb` for stock stages.
#[cfg(test)]
pub(crate) fn build_stage_minimap_preview_for_stage(
    game_root: &Path,
    stage_spec: &str,
    title: &str,
    surface: &str,
) -> Option<StageMinimapPreview> {
    let bank = MenuMapBank::load_from_game_root(game_root).ok();
    build_stage_minimap_preview_for_stage_with_bank(
        game_root,
        stage_spec,
        title,
        surface,
        bank.as_ref(),
    )
}

fn build_stage_minimap_preview_for_stage_with_bank(
    game_root: &Path,
    stage_spec: &str,
    title: &str,
    surface: &str,
    menumap_bank: Option<&MenuMapBank>,
) -> Option<StageMinimapPreview> {
    let stage_base = resolve_stage_base(game_root, stage_spec);
    let is_btb = rbr_formats::btb::is_btb_stage_dir(&stage_base);
    let (points, markers) = if is_btb {
        rbr_formats::btb::load_btb_driveline_and_markers(&stage_base)
    } else {
        let mut pts = LbsFile::read_driveline_from_file(&stage_base.with_extension("lbs"))
            .unwrap_or_default();
        if pts.is_empty()
            && let Ok(trk_pts) =
                TrkFile::read_driveline_from_file(&stage_base.with_extension("trk"))
        {
            pts = trk_pts
                .into_iter()
                .map(|p| LbsDrivelinePoint {
                    position: p.position,
                    tangent: p.tangent,
                    distance: p.distance,
                })
                .collect();
        }
        let dls_path = stage_base.with_extension("dls");
        let fallback_fin = pts
            .last()
            .map(|p| p.distance)
            .filter(|&d| d.is_finite() && d > 0.0);
        let markers = fs::metadata(&dls_path)
            .ok()
            .filter(|m| m.is_file() && m.len() <= 4 * 1024 * 1024)
            .and_then(|_| fs::read(&dls_path).ok())
            .and_then(|bytes| DlsFile::parse(&bytes).ok())
            .and_then(|dls| dls.stage_markers_with_fallback(fallback_fin));
        (pts, markers)
    };
    let mut preview = build_stage_minimap_preview_from_points(&points, markers, title, surface)?;
    if !is_btb
        && let Some(bank) = menumap_bank
    {
        preview.map_3d = build_menumap3d_preview(bank, stage_spec);
    }
    Some(preview)
}

/// Builds a normalized, RDP-downsampled [`StageMinimapPreview`] from raw physics RH Z-up
/// driveline points and optional stage start/split/finish markers.
pub(crate) fn build_stage_minimap_preview_from_points(
    raw_points: &[LbsDrivelinePoint],
    markers: Option<DlsStageMarkers>,
    title: &str,
    surface: &str,
) -> Option<StageMinimapPreview> {
    // 1. Keep only finite 3D positions.
    let mut clean: Vec<([f32; 3], f32)> = raw_points
        .iter()
        .filter(|p| p.position.iter().all(|v| v.is_finite()))
        .map(|p| (p.position, p.distance))
        .collect();
    if clean.len() < 2 {
        return None;
    }

    // 2. Ensure finite, monotonically non-decreasing cumulative 3D distance.
    let stored_valid = clean.iter().all(|(_, d)| d.is_finite())
        && clean.windows(2).all(|w| w[1].1 >= w[0].1)
        && (clean.last().unwrap().1 - clean[0].1) > 1.0;
    if !stored_valid {
        let mut acc = 0.0f32;
        clean[0].1 = 0.0;
        for i in 1..clean.len() {
            let a = clean[i - 1].0;
            let b = clean[i].0;
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let dz = b[2] - a[2];
            acc += (dx * dx + dy * dy + dz * dz).sqrt();
            clean[i].1 = acc;
        }
    }

    let first_d = clean[0].1;
    let last_d = clean.last().unwrap().1;
    let (eff_start, eff_finish) = if let Some(m) = markers
        && m.start_m.is_finite()
        && m.finish_m.is_finite()
        && m.finish_m > m.start_m + 1.0
    {
        let s = m.start_m.clamp(first_d, last_d);
        let f = m.finish_m.clamp(first_d, last_d);
        if f > s + 1.0 {
            (s, f)
        } else {
            (first_d, last_d)
        }
    } else {
        (first_d, last_d)
    };

    // 3. Crop polyline to [eff_start, eff_finish] with exact endpoint interpolation.
    let mut cropped: Vec<([f32; 3], f32)> = Vec::with_capacity(clean.len() + 2);
    cropped.push((sample_driveline_pos_at_dist(&clean, eff_start), eff_start));
    for &(pos, dist) in &clean {
        if dist > eff_start + 1e-3 && dist < eff_finish - 1e-3 {
            cropped.push((pos, dist));
        }
    }
    cropped.push((sample_driveline_pos_at_dist(&clean, eff_finish), eff_finish));
    if cropped.len() < 2 {
        return None;
    }

    // 4. Raw elevation stats + 64 uniform-distance altitude samples.
    let mut min_elev_m = f32::INFINITY;
    let mut max_elev_m = f32::NEG_INFINITY;
    let mut total_climb_m = 0.0f32;
    let mut total_descent_m = 0.0f32;
    for (i, &(pos, _)) in cropped.iter().enumerate() {
        let z = pos[2];
        min_elev_m = min_elev_m.min(z);
        max_elev_m = max_elev_m.max(z);
        if i > 0 {
            let dz = z - cropped[i - 1].0[2];
            if dz > 0.0 {
                total_climb_m += dz;
            } else {
                total_descent_m += -dz;
            }
        }
    }
    let stage_span_m = (eff_finish - eff_start).max(0.0);
    let mut elevation_m = Vec::with_capacity(MINIMAP_ELEVATION_SAMPLES);
    for i in 0..MINIMAP_ELEVATION_SAMPLES {
        let t = i as f32 / (MINIMAP_ELEVATION_SAMPLES - 1) as f32;
        let d = eff_start + t * stage_span_m;
        elevation_m.push(sample_driveline_pos_at_dist(&cropped, d)[2]);
    }

    // 5. Resolve & pin Split 1 / Split 2 vertices directly into `cropped`.
    let split1_dist = markers
        .and_then(|m| m.split1_m)
        .filter(|d| d.is_finite() && *d > eff_start + 1.0 && *d < eff_finish - 1.0);
    let split2_dist = markers.and_then(|m| m.split2_m).filter(|d| {
        let lower = split1_dist.unwrap_or(eff_start) + 1.0;
        d.is_finite() && *d > lower && *d < eff_finish - 1.0
    });
    let split1_frac = split1_dist.map(|d| (d - eff_start) / stage_span_m.max(1e-3));
    let split2_frac = split2_dist.map(|d| (d - eff_start) / stage_span_m.max(1e-3));

    let split1_raw_idx = split1_dist.map(|d| insert_or_snap_driveline_point(&mut cropped, d));
    let split2_raw_idx = split2_dist.map(|d| insert_or_snap_driveline_point(&mut cropped, d));

    // 6. Top-down chirality-exact projection `(u = +x, v = -y)` -> isotropic centered `[-0.5, 0.5]^2`.
    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    for &(pos, _) in &cropped {
        let u = pos[0];
        let v = -pos[1];
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    let dx = (max_u - min_u).max(0.0);
    let dy = (max_v - min_v).max(0.0);
    let span = dx.max(dy).max(1e-3);
    let cu = 0.5 * (min_u + max_u);
    let cv = 0.5 * (min_v + max_v);
    let norm_pts: Vec<[f32; 2]> = cropped
        .iter()
        .map(|&(pos, _)| [(pos[0] - cu) / span, (-pos[1] - cv) / span])
        .collect();
    let extent_norm = [(dx / span).clamp(0.02, 1.0), (dy / span).clamp(0.02, 1.0)];

    // 7. Sector-preserving Ramer-Douglas-Peucker simplification (`<= 144` vertices).
    let mut anchors = vec![0usize];
    if let Some(i1) = split1_raw_idx
        && i1 > 0
        && i1 + 1 < norm_pts.len()
    {
        anchors.push(i1);
    }
    if let Some(i2) = split2_raw_idx
        && i2 > *anchors.last().unwrap()
        && i2 + 1 < norm_pts.len()
    {
        anchors.push(i2);
    }
    anchors.push(norm_pts.len() - 1);

    let mut eps = 0.002f32;
    let mut kept_raw_indices: Vec<usize> = Vec::new();
    let mut split1_vertex = None;
    let mut split2_vertex = None;
    for _ in 0..24 {
        kept_raw_indices.clear();
        split1_vertex = None;
        split2_vertex = None;
        for seg in anchors.windows(2) {
            let sub = rdp_keep_indices(&norm_pts, seg[0], seg[1], eps);
            let skip = usize::from(!kept_raw_indices.is_empty());
            kept_raw_indices.extend_from_slice(&sub[skip..]);
            let end_raw = seg[1];
            if split1_raw_idx == Some(end_raw) {
                split1_vertex = Some(kept_raw_indices.len() - 1);
            }
            if split2_raw_idx == Some(end_raw) {
                split2_vertex = Some(kept_raw_indices.len() - 1);
            }
        }
        if kept_raw_indices.len() <= MAX_MINIMAP_POINTS {
            break;
        }
        eps *= 1.35;
    }

    let points_2d: Vec<[f32; 2]> = kept_raw_indices.iter().map(|&i| norm_pts[i]).collect();
    if points_2d.len() < 2 {
        return None;
    }

    // 8. Per-segment corner severity from true-meter minimum turning radius across raw samples.
    let mut segment_severity = Vec::with_capacity(points_2d.len() - 1);
    for pair in kept_raw_indices.windows(2) {
        let r_min = min_turning_radius_m(&cropped, pair[0], pair[1]);
        let sev = if r_min < 35.0 {
            2
        } else if r_min <= 95.0 {
            1
        } else {
            0
        };
        segment_severity.push(sev);
    }

    Some(StageMinimapPreview {
        title: title.to_string(),
        surface: surface.to_string(),
        points_2d,
        extent_norm,
        segment_severity,
        split1_vertex,
        split2_vertex,
        split1_frac,
        split2_frac,
        elevation_m,
        length_km: (stage_span_m / 1000.0).max(0.0),
        min_elev_m,
        max_elev_m,
        total_climb_m,
        total_descent_m,
        map_3d: None,
    })
}

fn sample_driveline_pos_at_dist(pts: &[([f32; 3], f32)], target_d: f32) -> [f32; 3] {
    if pts.is_empty() {
        return [0.0; 3];
    }
    if target_d <= pts[0].1 {
        return pts[0].0;
    }
    let last = pts.len() - 1;
    if target_d >= pts[last].1 {
        return pts[last].0;
    }
    let idx = pts.partition_point(|&(_, d)| d < target_d).clamp(1, last);
    let (p0, d0) = pts[idx - 1];
    let (p1, d1) = pts[idx];
    let span = d1 - d0;
    let t = if span > 1e-5 {
        ((target_d - d0) / span).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [
        p0[0] + (p1[0] - p0[0]) * t,
        p0[1] + (p1[1] - p0[1]) * t,
        p0[2] + (p1[2] - p0[2]) * t,
    ]
}

fn insert_or_snap_driveline_point(pts: &mut Vec<([f32; 3], f32)>, target_d: f32) -> usize {
    let idx = pts.partition_point(|&(_, d)| d < target_d);
    if idx < pts.len() && (pts[idx].1 - target_d).abs() < 0.1 {
        return idx;
    }
    if idx > 0 && (pts[idx - 1].1 - target_d).abs() < 0.1 {
        return idx - 1;
    }
    let pos = sample_driveline_pos_at_dist(pts, target_d);
    let insert_at = idx.clamp(1, pts.len().saturating_sub(1));
    pts.insert(insert_at, (pos, target_d));
    insert_at
}

fn rdp_keep_indices(pts: &[[f32; 2]], start: usize, end: usize, eps: f32) -> Vec<usize> {
    if end <= start + 1 {
        return if start == end {
            vec![start]
        } else {
            vec![start, end]
        };
    }
    let mut keep = vec![false; end - start + 1];
    keep[0] = true;
    keep[end - start] = true;
    let eps_sq = eps * eps;
    let mut stack = vec![(start, end)];
    while let Some((lo, hi)) = stack.pop() {
        if hi <= lo + 1 {
            continue;
        }
        let a = pts[lo];
        let b = pts[hi];
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let ab_len_sq = abx * abx + aby * aby;
        let mut max_d_sq = -1.0f32;
        let mut max_idx = lo;
        for (i, p) in pts.iter().enumerate().take(hi).skip(lo + 1) {
            let d_sq = if ab_len_sq > 1e-12 {
                let apx = p[0] - a[0];
                let apy = p[1] - a[1];
                let cross = apx * aby - apy * abx;
                (cross * cross) / ab_len_sq
            } else {
                let dx = p[0] - a[0];
                let dy = p[1] - a[1];
                dx * dx + dy * dy
            };
            if d_sq > max_d_sq {
                max_d_sq = d_sq;
                max_idx = i;
            }
        }
        if max_d_sq > eps_sq && max_idx > lo && max_idx < hi {
            keep[max_idx - start] = true;
            stack.push((lo, max_idx));
            stack.push((max_idx, hi));
        }
    }
    keep.into_iter()
        .enumerate()
        .filter_map(|(off, k)| k.then_some(start + off))
        .collect()
}

fn min_turning_radius_m(pts: &[([f32; 3], f32)], raw_lo: usize, raw_hi: usize) -> f32 {
    const WINDOW_M: f32 = 14.0;
    if pts.len() < 3 {
        return f32::INFINITY;
    }
    let last = pts.len() - 1;
    let mut min_r = f32::INFINITY;
    for k in raw_lo..=raw_hi.min(last) {
        if k == 0 || k == last {
            continue;
        }
        let dk = pts[k].1;
        let mut a = k - 1;
        while a > 0 && dk - pts[a].1 < WINDOW_M {
            a -= 1;
        }
        let mut b = k + 1;
        while b < last && pts[b].1 - dk < WINDOW_M {
            b += 1;
        }
        let pa = pts[a].0;
        let pk = pts[k].0;
        let pb = pts[b].0;
        let ux = pk[0] - pa[0];
        let uy = pk[1] - pa[1];
        let vx = pb[0] - pk[0];
        let vy = pb[1] - pk[1];
        let wx = pb[0] - pa[0];
        let wy = pb[1] - pa[1];
        let lu = (ux * ux + uy * uy).sqrt();
        let lv = (vx * vx + vy * vy).sqrt();
        let lw = (wx * wx + wy * wy).sqrt();
        if lu > 1.0 && lv > 1.0 && lw > 0.25 {
            let area2 = (ux * vy - uy * vx).abs();
            if area2 > 1e-4 {
                let r = (lu * lv * lw) / (2.0 * area2);
                if r.is_finite() {
                    min_r = min_r.min(r);
                }
            } else if ux * vx + uy * vy < -0.5 * lu * lv {
                // Nearly collinear 180-degree reversal -> hairpin
                min_r = min_r.min(5.0);
            }
        }
    }
    min_r
}

/// Resolves the canonical retail Trophy Wall rally index (`0..6`, `RBR!0x007d2c80`:
/// `0=Australia, 1=USA, 2=Britain, 3=France, 4=Arctic/Finland, 5=Japan`) from a campaign's
/// stage IDs or rally title, avoiding alphabetical `BTreeMap` `season.rallies` index mismatch.
fn trophy_rally_wall_index(camp: &RallyCampaign) -> Option<usize> {
    for stage in &camp.itinerary {
        let tid = parse_track_id_from_spec(&stage.stage_spec);
        if tid > 0 {
            for (wall_r_idx, ids) in rbr_gameplay::TROPHY_RALLY_STAGE_IDS.iter().enumerate() {
                if ids.contains(&tid) {
                    return Some(wall_r_idx);
                }
            }
        }
    }
    let low = camp.title.to_ascii_lowercase();
    if low.contains("australia") || low.contains("canberra") {
        Some(0)
    } else if low.contains("usa") || low.contains("ramada") || low.contains("america") {
        Some(1)
    } else if low.contains("brit") || low.contains("pirelli") || low.contains("england") || low.contains("wales") {
        Some(2)
    } else if low.contains("france") || low.contains("montblanc") || low.contains("mont blanc") || low.contains("cote") {
        Some(3)
    } else if low.contains("arctic") || low.contains("finland") || low.contains("snow") {
        Some(4)
    } else if low.contains("japan") || low.contains("hokkaido") {
        Some(5)
    } else {
        None
    }
}

/// Formats retail `bstrings.eng` Trophy Room `printf` caption templates (`"%s"` placeholders,
/// `RBR!0x005b4500..0x005b49e0`) cleanly so raw `%s` tokens never appear in the UI.
fn format_trophy_caption_template(
    template: &str,
    wall_name: &str,
    slot_label: &str,
    tier: TrophyTier,
) -> String {
    if !template.contains("%s") {
        return template.to_string();
    }
    let cup_word = if slot_label.contains("Super Cup") {
        "Super Cup"
    } else if slot_label.contains("Mug") {
        "Mug"
    } else if slot_label.contains("Cup") {
        "Cup"
    } else {
        tier.badge()
    };
    let first_arg = if wall_name.eq_ignore_ascii_case("Season") {
        if slot_label.starts_with("Champion") {
            "Champion"
        } else if slot_label.starts_with("Professional") {
            "Professional"
        } else {
            "Novice"
        }
    } else if wall_name.eq_ignore_ascii_case("School") {
        slot_label
    } else {
        wall_name
    };
    let mut out = template.replacen("%s", first_arg, 1);
    if out.contains("%s") {
        out = out.replacen("%s", cup_word, 1);
    }
    while out.contains("%s") {
        out = out.replacen("%s", slot_label, 1);
    }
    out
}

fn build_trophy_cabinet_from_menu_state(
    school_medals: &[u8; 17],
    records: &StageRecordBook,
    par_times: &StageParTimes,
    campaign: Option<&RallyCampaign>,
) -> TrophyCabinetState {
    let mut completed_ids: Vec<u32> = Vec::new();
    let mut record_ids: Vec<u32> = Vec::new();
    for (spec, rec) in &records.records {
        let tid = parse_track_id_from_spec(spec);
        if tid > 0 {
            completed_ids.push(tid);
            // Gate Stage Record medals on beating the stage's retail par time (`times.ini`)
            // when available, instead of awarding records for any slow completion.
            let beat_par = par_times
                .entries
                .get(&tid)
                .map_or(rec.best_time_s > 0.0, |pt| rec.best_time_s <= pt.finish_s);
            if beat_par {
                record_ids.push(tid);
            }
        }
    }
    let mut rally_best_pos = [None; 6];
    let mut season_best_pos = [None; 3];
    if let Some(camp) = campaign
        && camp.rally_finished
    {
        let pos = camp.player_position().min(15) as u8;
        if let Some(wall_r_idx) = trophy_rally_wall_index(camp) {
            rally_best_pos[wall_r_idx] = Some(pos);
        }
        // Only award Championship Season trophies after completing the final rally of the season,
        // mapping `RallyCampaign.season_tier` (`1=Novice, 2=Pro, 3=Champion`) to retail Trophy
        // Room shelf order `[0=Champion, 1=Pro, 2=Novice]` (`RBR!0x007d2b80`).
        let completed_full_season = camp.total_rallies > 0 && camp.rally_index + 1 >= camp.total_rallies;
        if completed_full_season {
            let tier_idx = 2usize.saturating_sub(usize::from(camp.season_tier.saturating_sub(1)).min(2));
            // Rank player by cumulative championship points across the season.
            let player_pts = camp
                .standings
                .iter()
                .find(|s| s.is_player)
                .map_or(0, |s| s.championship_points);
            let champ_rank = (1 + camp
                .standings
                .iter()
                .filter(|s| !s.is_player && s.championship_points > player_pts)
                .count())
                .min(15) as u8;
            season_best_pos[tier_idx] = Some(champ_rank);
        }
    }
    TrophyCabinetState::from_progress(
        school_medals,
        &completed_ids,
        &record_ids,
        &rally_best_pos,
        &season_best_pos,
    )
}

#[cfg(test)]
mod stage_minimap_tests {
    use std::path::PathBuf;
    use std::sync::Arc;
    use std::time::Instant;

    use rbr_formats::btb::load_btb_driveline_and_markers;
    use rbr_formats::lbs::{LbsDrivelinePoint, LbsFile};
    use rbr_formats::replay::{
        GhoGhostFile, ReplayFrame, ReplayHeader, ReplayRecording, RplReplayFile,
        peek_replay_stage_hint, peek_replay_stage_hint_bytes,
    };
    use rbr_formats::trk::TrkFile;
    use rbr_gameplay::{RallyCampaign, ServiceParkSession};
    use rbr_physics::VehicleDamageState;
    use rbr_render::MenuTab;
    use winit::keyboard::KeyCode;

    use super::{
        GarageSubPage, LauncherMenu, MenuCommand, build_stage_minimap_preview_for_stage,
        build_stage_minimap_preview_from_points,
    };

    fn game_root_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
    }

    #[test]
    fn p6_stage_minimap_stream_loader_all_shipped_stages_and_edge_cases() {
        let root = game_root_dir();
        if !root.join("Maps/track-10_O.lbs").is_file() {
            return;
        }

        // 1. Streaming `.lbs` and `.trk` readers match full parse point-for-point on classic stages.
        for rel in [
            "Maps/track-10_O",
            "Maps/track-61_O",
            "Maps/127-Loch Ard/track-127_N",
            "Maps/151-Bergheim/track-151_O",
        ] {
            let lbs_path = root.join(format!("{rel}.lbs"));
            let streamed = LbsFile::read_driveline_from_file(&lbs_path)
                .expect("stream lbs driveline");
            let full = LbsFile::parse(&std::fs::read(&lbs_path).expect("read lbs"))
                .expect("parse full lbs")
                .driveline;
            assert_eq!(
                streamed, full,
                "streaming .lbs driveline must match full parse for {rel}"
            );

            let trk_path = root.join(format!("{rel}.trk"));
            if trk_path.is_file() {
                let trk_streamed = TrkFile::read_driveline_from_file(&trk_path)
                    .expect("stream trk driveline");
                let trk_full = TrkFile::parse(&std::fs::read(&trk_path).expect("read trk"))
                    .expect("parse full trk")
                    .driveline;
                assert_eq!(
                    trk_streamed, trk_full,
                    "streaming .trk driveline must match full parse for {rel}"
                );
            }
        }

        // 2. BTB fast driveline+markers loader matches Bareyo & Bareyo II (opposite climb/descent!).
        let bareyo = build_stage_minimap_preview_for_stage(
            &root,
            "RX_CONTENT/Tracks/Bareyo",
            "BAREYO [BTB]",
            "TARMAC",
        )
        .expect("Bareyo preview");
        let bareyo_rev = build_stage_minimap_preview_for_stage(
            &root,
            "RX_CONTENT/Tracks/Bareyo II",
            "BAREYO II [BTB]",
            "TARMAC",
        )
        .expect("Bareyo II preview");
        let (btb_pts, btb_markers) =
            load_btb_driveline_and_markers(&root.join("RX_CONTENT/Tracks/Bareyo"));
        assert!(btb_pts.len() > 1000 && btb_markers.is_some());
        assert!(bareyo.points_2d.len() <= 144 && bareyo.elevation_m.len() == 64);
        assert!(bareyo.split1_vertex.is_some() && bareyo.split2_vertex.is_some());
        assert!(
            bareyo.total_descent_m > bareyo.total_climb_m + 50.0
                && bareyo_rev.total_climb_m > bareyo_rev.total_descent_m + 50.0
                && (bareyo.total_climb_m - bareyo_rev.total_descent_m).abs() < 12.0
                && (bareyo.total_descent_m - bareyo_rev.total_climb_m).abs() < 12.0,
            "Bareyo ({:.1}/{:.1}) and Bareyo II ({:.1}/{:.1}) climb/descent must mirror within start/finish gate offset",
            bareyo.total_climb_m,
            bareyo.total_descent_m,
            bareyo_rev.total_climb_m,
            bareyo_rev.total_descent_m
        );

        // 3. Shipped edge-case stages: flat (track-69_O), extreme AR (track-4_O), looping (track-88_M, 151-Bergheim).
        for spec in [
            "Maps/track-69_O",
            "Maps/track-4_O",
            "Maps/track-88_M",
            "Maps/151-Bergheim/track-151_O",
        ] {
            let p = build_stage_minimap_preview_for_stage(&root, spec, spec, "GRAVEL")
                .unwrap_or_else(|| panic!("preview failed for {spec}"));
            assert!(p.points_2d.len() >= 2 && p.points_2d.len() <= 144);
            assert_eq!(p.segment_severity.len(), p.points_2d.len() - 1);
            assert_eq!(p.elevation_m.len(), 64);
            assert!(p.points_2d.iter().all(|pt| pt[0].is_finite() && pt[1].is_finite()));
            assert!(p.extent_norm[0].is_finite() && p.extent_norm[1].is_finite());
            assert!(p.extent_norm[0] > 0.0 && p.extent_norm[1] > 0.0);
        }

        // 4. Synthetic NaN/Inf sanitization & < 2 finite points -> None.
        let bad_pts = vec![
            LbsDrivelinePoint {
                position: [f32::NAN, 0.0, 0.0],
                tangent: [1.0, 0.0, 0.0],
                distance: 0.0,
            },
            LbsDrivelinePoint {
                position: [10.0, 0.0, 5.0],
                tangent: [1.0, 0.0, 0.0],
                distance: 10.0,
            },
        ];
        assert!(build_stage_minimap_preview_from_points(&bad_pts, None, "BAD", "GRAVEL").is_none());

        let mixed_pts = vec![
            LbsDrivelinePoint {
                position: [0.0, 0.0, 100.0],
                tangent: [1.0, 0.0, 0.0],
                distance: f32::NAN,
            },
            LbsDrivelinePoint {
                position: [f32::INFINITY, 0.0, 100.0],
                tangent: [1.0, 0.0, 0.0],
                distance: 5.0,
            },
            LbsDrivelinePoint {
                position: [50.0, 20.0, 112.0],
                tangent: [1.0, 0.0, 0.0],
                distance: -1.0,
            },
        ];
        let cleaned = build_stage_minimap_preview_from_points(&mixed_pts, None, "MIX", "GRAVEL")
            .expect("cleaned finite preview");
        assert_eq!(cleaned.points_2d.len(), 2);
        assert!(cleaned.length_km > 0.05 && cleaned.total_climb_m > 11.5);

        // 5. Replay header stage hint peeking across .rbrrpl, .gho, .ghc, and .rpl.
        let tmp_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_stage_minimap_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).expect("create test dir under out/");
        let rec = ReplayRecording {
            header: ReplayHeader {
                stage_spec: "Maps/track-10_O".to_string(),
                car_path: "Cars/xsara/xsara.sgc".to_string(),
                physics_pack: "xsara".to_string(),
                stage_time_s: 120.0,
                penalties_s: 0.0,
                sample_hz: 60.0,
                stage_condition: None,
                stage_wear: None,
            },
            frames: vec![ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [0.0; 3],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 0.0,
                engine_rpm: 900.0,
                gear_idx: 1,
                surface_id: 0,
                flags: 0,
                throttle: 0.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            }],
        };
        let rbrrpl_path = tmp_dir.join("pb.rbrrpl");
        std::fs::write(&rbrrpl_path, rec.encode()).expect("write rbrrpl");
        assert_eq!(
            peek_replay_stage_hint(&rbrrpl_path),
            Some((None, Some("Maps/track-10_O".to_string())))
        );

        let gho = GhoGhostFile::from_replay_recording(&rec, 41, 0);
        assert_eq!(
            peek_replay_stage_hint_bytes(&gho.encode_gho(), None),
            Some((Some(41), None))
        );
        let mut ghc_bytes = vec![0u8; 56];
        ghc_bytes[8..12].copy_from_slice(&0x4748_5354u32.to_le_bytes());
        ghc_bytes[12..16].copy_from_slice(&41u32.to_le_bytes());
        assert_eq!(
            peek_replay_stage_hint_bytes(&ghc_bytes, Some(56)),
            Some((Some(41), None))
        );
        let mut rpl_bytes = vec![0u8; 80];
        rpl_bytes[4..8].copy_from_slice(&80u32.to_le_bytes());
        rpl_bytes[8..12].copy_from_slice(&8u32.to_le_bytes());
        rpl_bytes[28..32].copy_from_slice(&61u32.to_le_bytes());
        assert_eq!(
            peek_replay_stage_hint_bytes(&rpl_bytes, Some(80)),
            Some((Some(61), None))
        );
        // Verify real shipped demo1.rpl if present inside ghosts.rbz
        let rbz = root.join("ghosts.rbz");
        if rbz.is_file()
            && let Ok(bytes) = rbr_formats::vfs::read_rbz_entry(&rbz, "Ghosts/demo1.rpl")
            && let Ok(parsed) = RplReplayFile::parse(&bytes)
        {
            assert_eq!(
                peek_replay_stage_hint_bytes(&bytes, Some(bytes.len() as u64)),
                Some((Some(parsed.stage_id), None))
            );
        }

        // 6. LRU cache hit latency: 100 repeated to_overlay_state() calls must be < 20 ms & reuse Arc!
        let menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        let first = menu.to_overlay_state().stage_minimap.expect("initial minimap");
        let t0 = Instant::now();
        for _ in 0..100 {
            let next = menu.to_overlay_state().stage_minimap.expect("cached minimap");
            assert!(Arc::ptr_eq(&first, &next), "cache hit must reuse Arc without rebuilding");
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let _ = std::fs::remove_dir_all(&tmp_dir);
        assert!(
            elapsed_ms < 20.0,
            "100 cached to_overlay_state() calls took {elapsed_ms:.2} ms (limit 20 ms)"
        );
    }

    #[test]
    fn p6_launcher_minimap_switches_cleanly_across_all_six_tabs() {
        let root = game_root_dir();
        if !root.join("Maps/track-10_O.lbs").is_file() {
            return;
        }
        let tmp_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_stage_minimap_tabs_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).expect("create test dir under out/");
        let mut menu =
            LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);

        // Tab 1: SingleStage (classic & BTB)
        let ss1 = menu.to_overlay_state().stage_minimap.expect("SingleStage initial minimap");
        let ss1_again = menu.to_overlay_state().stage_minimap.expect("SingleStage cached minimap");
        assert!(Arc::ptr_eq(&ss1, &ss1_again));

        if let Some(btb_idx) = menu
            .catalog
            .stages
            .iter()
            .position(|s| s.spec.to_ascii_lowercase().contains("bareyo"))
        {
            menu.selected_stage = btb_idx;
            let btb_m = menu.to_overlay_state().stage_minimap.expect("BTB SingleStage minimap");
            assert!(btb_m.title.contains("[BTB]") && btb_m.points_2d.len() >= 10);
        }

        // Tab 2: Rally (selector, Hotseat, active campaign, Service Park -> None)
        menu.active_tab = MenuTab::Rally;
        let rally_sel = menu.to_overlay_state().stage_minimap.expect("Rally selector SS1 minimap");
        assert!(rally_sel.title.starts_with("SS1 "));

        let _ = menu.handle_key(KeyCode::KeyH, false);
        assert!(menu.active_hotseat.is_some());
        let hs_m = menu.to_overlay_state().stage_minimap.expect("Hotseat minimap");
        assert!(hs_m.points_2d.len() >= 2);
        let _ = menu.handle_key(KeyCode::KeyN, false);
        assert!(menu.active_hotseat.is_none());

        if let Some(mut camp) = RallyCampaign::from_season_index(
            &menu.season,
            0,
            1,
            &menu.catalog,
            &menu.par_times,
            menu.ai_roster.clone(),
            menu.active_profile_name(),
        ) {
            menu.active_campaign = Some(camp.clone());
            let camp_m = menu.to_overlay_state().stage_minimap.expect("Active campaign minimap");
            assert!(camp_m.title.starts_with("SS1 "));

            // Entering Service Park must suppress stage_minimap so gauge + standings never clip.
            camp.active_service_park = Some(ServiceParkSession::from_damage(
                camp.title.clone(),
                0,
                None,
                &VehicleDamageState::default(),
                30,
                0,
                1,
            ));
            menu.active_campaign = Some(camp);
            assert!(menu.in_service_park());
            assert!(
                menu.to_overlay_state().stage_minimap.is_none(),
                "Service Park must hide stage_minimap"
            );
            menu.active_campaign = None;
        }

        // Tab 3: School
        menu.active_tab = MenuTab::School;
        let school_m = menu.to_overlay_state().stage_minimap.expect("School lesson minimap");
        assert!(school_m.points_2d.len() >= 2);

        // Tab 4: Garage -> None (reserved for 3D car turntable)
        menu.active_tab = MenuTab::Garage;
        assert!(menu.to_overlay_state().stage_minimap.is_none());

        // Tab 5: Controls -> None
        menu.active_tab = MenuTab::Controls;
        assert!(menu.to_overlay_state().stage_minimap.is_none());

        // Tab 6: Replays (ghosts.rbz .gho / .rpl)
        menu.active_tab = MenuTab::Replays;
        if let Some(idx) = menu.replay_items.iter().position(|it| it.stage_id.is_some()) {
            menu.selected_replay_row = idx;
            let rep_m = menu.to_overlay_state().stage_minimap.expect("Replay stage minimap");
            assert!(rep_m.points_2d.len() >= 2);
        }
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn audit_b_v4_v5_deterministic_mapped_hid_capture_and_rest_zero_combined_half() {
        use super::*;
        use crate::input::{LiveHidDevice, SimRigLiveSnapshot};
        use rbr_formats::sim_rig::{JoyContext, MappedAxis, MappedButton};

        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_audit_b_v4_v5_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let mut menu = LauncherMenu::new(
            &PathBuf::from("/nonexistent"),
            tmp_dir.clone(),
            None,
            None,
            "Dry",
            false,
            true,
        );
        let dev_key = HidDeviceKey::new("DualSense Pad", Some((0x054c, 0x0ce6)), 0);

        // V-4a: Equal-delta trigger capture with BOTH `Mapped(ButtonAnalog(RightTrigger2))` and
        // `RawCode` in the HashMap must deterministically prefer `Mapped(ButtonAnalog(_))` (`is_01_source() == true`).
        for _ in 0..8 {
            menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::Axis(
                SimRigAxisKind::Throttle,
            )));
            let mut rest_axes = HashMap::new();
            rest_axes.insert(HidAxisId::RawCode(0x0003_0005), 0.0);
            rest_axes.insert(
                HidAxisId::Mapped(MappedAxis::ButtonAnalog(MappedButton::RightTrigger2)),
                0.0,
            );
            let rest_snap = SimRigLiveSnapshot {
                devices: vec![LiveHidDevice {
                    key: dev_key.clone(),
                    axes: rest_axes,
                    buttons: HashMap::new(),
                    ff_supported: false,
                }],
                ..SimRigLiveSnapshot::default()
            };
            let _ = menu.update_sim_rig_monitor(rest_snap);

            let mut pull_axes = HashMap::new();
            pull_axes.insert(HidAxisId::RawCode(0x0003_0005), 0.90);
            pull_axes.insert(
                HidAxisId::Mapped(MappedAxis::ButtonAnalog(MappedButton::RightTrigger2)),
                0.90,
            );
            let pull_snap = SimRigLiveSnapshot {
                devices: vec![LiveHidDevice {
                    key: dev_key.clone(),
                    axes: pull_axes,
                    buttons: HashMap::new(),
                    ff_supported: false,
                }],
                ..SimRigLiveSnapshot::default()
            };
            let _ = menu.update_sim_rig_monitor(pull_snap);
            assert_eq!(
                menu.sim_rig_config.throttle.axis,
                Some(HidAxisId::Mapped(MappedAxis::ButtonAnalog(
                    MappedButton::RightTrigger2
                ))),
                "V-4: Mapped ButtonAnalog trigger must beat equal-delta RawCode deterministically"
            );
            assert_eq!(menu.sim_rig_config.throttle.cal.combined_half, CombinedHalf::Full);
        }

        // V-4b: Button capture with simultaneous `Mapped(South)` + `RawCode` must deterministically pick `Mapped(South)`.
        menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::JoyToKey(
            JoyAction::Wipers,
        )));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: HashMap::new(),
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let mut press_btns = HashMap::new();
        press_btns.insert(HidButtonId::RawCode(0x0001_0130), (true, 1.0));
        press_btns.insert(HidButtonId::Mapped(MappedButton::South), (true, 1.0));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: HashMap::new(),
                buttons: press_btns,
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let bound_wiper = menu
            .sim_rig_config
            .joy_to_key
            .iter()
            .find(|j| j.action == JoyAction::Wipers)
            .expect("Wipers bound");
        assert_eq!(
            bound_wiper.button.button,
            HidButtonId::Mapped(MappedButton::South),
            "V-4: Mapped button must beat simultaneous RawCode deterministically"
        );

        // V-5: Rest-zero bipolar axis (`LeftStickY` pushed negative for combined Brake) MUST set
        // `CombinedHalf::NegativeHalf` so rest=0.0 outputs 0.0 and raw=-1.0 outputs 1.0!
        menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::Axis(
            SimRigAxisKind::Brake,
        )));
        let mut s0 = HashMap::new();
        s0.insert(HidAxisId::Mapped(MappedAxis::LeftStickY), 0.0);
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: s0,
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let mut s1 = HashMap::new();
        s1.insert(HidAxisId::Mapped(MappedAxis::LeftStickY), -0.85);
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: s1,
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        assert_eq!(
            menu.sim_rig_config.brake.cal.combined_half,
            CombinedHalf::NegativeHalf
        );
        assert_eq!(menu.sim_rig_config.brake.cal.calibrate_unipolar(0.0, false), 0.0);
        assert!(menu.sim_rig_config.brake.cal.calibrate_unipolar(-1.0, false) > 0.95);

        // Re-capturing Brake onto a standard full-range `-1..+1` pedal resets `combined_half = Full`.
        menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::Axis(
            SimRigAxisKind::Brake,
        )));
        let mut f0 = HashMap::new();
        f0.insert(HidAxisId::Mapped(MappedAxis::LeftZ), -1.0);
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: f0,
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let mut f1 = HashMap::new();
        f1.insert(HidAxisId::Mapped(MappedAxis::LeftZ), 0.5);
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key,
                axes: f1,
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        assert_eq!(menu.sim_rig_config.brake.cal.combined_half, CombinedHalf::Full);
        assert!(!menu.sim_rig_config.brake.cal.invert);

        // Audit B V-10: Joy-to-Key Pause capture preserves `JoyContext::All`, labels never double-prefix
        // `"JOY: JOY:"`, and grind audio volume clamps to `1.0`.
        assert!(!HidCaptureTarget::JoyToKey(JoyAction::Pause)
            .display_label()
            .contains("JOY: JOY:"));
        menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::JoyToKey(
            JoyAction::Pause,
        )));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: HidDeviceKey::new("DualSense Pad", Some((0x054c, 0x0ce6)), 0),
                axes: HashMap::new(),
                buttons: HashMap::new(),
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let mut pause_btns = HashMap::new();
        pause_btns.insert(HidButtonId::Mapped(MappedButton::Start), (true, 1.0));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: HidDeviceKey::new("DualSense Pad", Some((0x054c, 0x0ce6)), 0),
                axes: HashMap::new(),
                buttons: pause_btns,
                ff_supported: false,
            }],
            ..SimRigLiveSnapshot::default()
        });
        let bound_pause = menu
            .sim_rig_config
            .joy_to_key
            .iter()
            .find(|j| j.action == JoyAction::Pause)
            .expect("Pause bound");
        assert_eq!(bound_pause.context, JoyContext::All);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn rsf_ai_theme_selector_persists_controls_ini_updates_par_and_guards_championship_points() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Misc/ai/themes/WRC2019_aitimes.tsv").is_file() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join("rbr_viewer_ai_theme_ui_test");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        let mut menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        assert!(
            menu.ai_theme_catalog.packs.len() >= 8,
            "expected stock + 7 shipped RSF AI themes"
        );
        assert_eq!(menu.selected_ai_theme_id(), "stock");
        menu.active_tab = MenuTab::Rally;

        // Cycle `[T]` until `WRC2019`, then raise pace slider via `[=]` and verify PAR drops.
        for _ in 0..menu.ai_theme_catalog.packs.len() {
            if menu.selected_ai_theme_id().eq_ignore_ascii_case("WRC2019") {
                break;
            }
            let _ = menu.handle_key(KeyCode::KeyT, false);
        }
        assert_eq!(menu.selected_ai_theme_id(), "WRC2019");
        let par_before = menu.par_times.get(10).expect("stage 10 par").finish_s;
        for _ in 0..5 {
            let _ = menu.handle_key(KeyCode::Equal, false);
        }
        assert_eq!(menu.ai_difficulty_level, 33);
        let par_after = menu.par_times.get(10).expect("stage 10 par lvl 33").finish_s;
        assert!(
            par_after < par_before,
            "raising WRC2019 pace level must shorten stage 10 PAR ({par_after:.2} < {par_before:.2})"
        );
        // Verify Rally panel footer shows accurate retail schedule (SS1/SS3 20M, SS4 40M).
        let panel = menu.build_rally_panel();
        assert!(panel.footer_summary.contains("SS1/SS3 20M, SS4 40M"));
        assert!(panel.right_lines[0].left.contains("WRC 2019"));

        // Reload LauncherMenu from the same saves dir: `[AI]` persists across restarts!
        let reloaded = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        assert_eq!(reloaded.selected_ai_theme_id(), "WRC2019");
        assert_eq!(reloaded.ai_difficulty_level, 33);

        // Single Stage post-stage results include themed AI PAR for both classic and BTB stages.
        let dummy_res = super::StageResult {
            raw_time_s: 210.0,
            penalties_s: 0.0,
            total_time_s: 210.0,
            split1_s: Some(70.0),
            split2_s: Some(140.0),
            false_start: false,
            resets_count: 0,
            tyres_changed: 0,
            retired_reason: None,
            max_speed_kmh: 145.0,
            impact_count: 0,
        };
        let classic_post =
            reloaded.build_post_stage_results(&dummy_res, "Maps/track-10_M", "Harwood", None);
        assert!(
            classic_post
                .standings_rows
                .iter()
                .any(|(label, _, _)| label.contains("WRC2019 L33")),
            "classic post-stage results must show themed AI PAR: {:?}",
            classic_post.standings_rows
        );
        if let Some(btb_stage) = reloaded
            .catalog
            .stages
            .iter()
            .find(|s| s.kind == super::StageFormatKind::BtbRx)
        {
            let btb_post = reloaded.build_post_stage_results(
                &dummy_res,
                &btb_stage.spec,
                &btb_stage.display_name,
                None,
            );
            assert!(
                btb_post
                    .standings_rows
                    .iter()
                    .any(|(label, _, _)| label.contains("AI PAR EST (WRC2019 L33)")),
                "BTB post-stage results must synthesize themed AI PAR: {:?}",
                btb_post.standings_rows
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn garage_multi_slot_setup_browser_saves_and_reloads_distinct_slots() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_garage_slots_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let mut menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        menu.active_tab = MenuTab::Garage;
        assert!(
            menu.setup_identity.is_some(),
            "expected valid default car setup in Garage"
        );
        let default_front_spring = menu.setup_doc.corners[0].spring_stiffness;
        assert_eq!(menu.setup_slot, 0);
        assert_eq!(menu.setup_slot_label(), "CURRENT");

        // Switch to SLOT 001 (`=` key), nudge front spring up, and save (`F`).
        menu.handle_key(KeyCode::Equal, false);
        assert_eq!(menu.setup_slot, 1);
        assert_eq!(menu.setup_slot_label(), "SLOT 001");
        menu.selected_setup_row = 0;
        menu.handle_key(KeyCode::PageDown, false);
        let slot1_spring = menu.setup_doc.corners[0].spring_stiffness;
        assert!(
            (slot1_spring - default_front_spring).abs() > 1.0,
            "nudge must change front spring rate"
        );
        menu.handle_key(KeyCode::KeyF, false);
        assert!(menu.saved_setup_path().is_file(), "SLOT 001 file must exist");

        // Switch to SLOT 002 (`=` key), reset to default (`R`), nudge down, and save (`F`).
        menu.handle_key(KeyCode::Equal, false);
        assert_eq!(menu.setup_slot, 2);
        assert_eq!(menu.setup_slot_label(), "SLOT 002");
        menu.handle_key(KeyCode::KeyR, false);
        assert!((menu.setup_doc.corners[0].spring_stiffness - default_front_spring).abs() < 1e-2);
        menu.handle_key(KeyCode::PageUp, false);
        let slot2_spring = menu.setup_doc.corners[0].spring_stiffness;
        assert!(
            (slot2_spring - slot1_spring).abs() > 1.0,
            "SLOT 002 spring ({slot2_spring}) must differ from SLOT 001 ({slot1_spring})"
        );
        menu.handle_key(KeyCode::KeyF, false);
        assert!(menu.saved_setup_path().is_file(), "SLOT 002 file must exist");

        // Legacy CURRENT slot 0 was NOT overwritten by SLOT 001/002 saves.
        assert!(
            !menu.saved_setup_path_for_slot(&menu.setup_surface, 0).is_file(),
            "CURRENT slot 0 must stay distinct from numbered slots"
        );

        // Reload SLOT 001 (`-` then `L`) -> restores slot1_spring.
        menu.handle_key(KeyCode::Minus, false);
        assert_eq!(menu.setup_slot, 1);
        menu.handle_key(KeyCode::KeyL, false);
        assert!(
            (menu.setup_doc.corners[0].spring_stiffness - slot1_spring).abs() < 1.0,
            "reloading SLOT 001 must restore {slot1_spring}, got {}",
            menu.setup_doc.corners[0].spring_stiffness
        );

        // Reload SLOT 002 (`=` then `L`) -> restores slot2_spring.
        menu.handle_key(KeyCode::Equal, false);
        assert_eq!(menu.setup_slot, 2);
        menu.handle_key(KeyCode::KeyL, false);
        assert!(
            (menu.setup_doc.corners[0].spring_stiffness - slot2_spring).abs() < 1.0,
            "reloading SLOT 002 must restore {slot2_spring}, got {}",
            menu.setup_doc.corners[0].spring_stiffness
        );

        // `[R]` restores car default.
        menu.handle_key(KeyCode::KeyR, false);
        assert!(
            (menu.setup_doc.corners[0].spring_stiffness - default_front_spring).abs() < 1.0
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn garage_multi_page_subtabs_symmetry_geometry_and_independent_tyres() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_garage_multipage_sym_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let mut menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        menu.active_tab = MenuTab::Garage;
        // Pick Citroen Xsara WRC 2006 (rich ranges across springs, helpers, geometry, tyres).
        if let Some(xsara_idx) = menu
            .catalog
            .cars
            .iter()
            .position(|c| c.folder_name.eq_ignore_ascii_case("xsara"))
        {
            menu.selected_car = xsara_idx;
            assert!(menu.reload_setup_for_selected_car());
        }
        assert_eq!(menu.garage_sub_page, GarageSubPage::Springs);
        assert!(menu.setup_symmetry, "retail CS_SYMMETRY must default ON");

        // `[E]` cycles all 6 sub-pages and wraps back to Springs; `[Q]` steps backward.
        let expected_order = [
            GarageSubPage::Dampers,
            GarageSubPage::Geometry,
            GarageSubPage::DiffTorque,
            GarageSubPage::DiffMaps,
            GarageSubPage::BrakesTyresGears,
            GarageSubPage::Springs,
        ];
        for expected in expected_order {
            let cmd = menu.handle_key(KeyCode::KeyE, false);
            assert!(matches!(cmd, MenuCommand::None));
            assert_eq!(menu.garage_sub_page, expected);
            assert_eq!(menu.selected_setup_row, 0);
        }
        menu.handle_key(KeyCode::KeyQ, false);
        assert_eq!(menu.garage_sub_page, GarageSubPage::BrakesTyresGears);
        menu.handle_key(KeyCode::KeyE, false);
        assert_eq!(menu.garage_sub_page, GarageSubPage::Springs);

        // Panel sub-tabs expose all 6 pills and `build_garage_panel` stays zero-VFS-open.
        let panel = menu.to_overlay_state().panel.expect("garage panel");
        assert_eq!(panel.sub_tabs.len(), 6);
        assert_eq!(panel.active_sub_tab, 0);

        // With `setup_symmetry == true`, nudging Front Spring Rate moves BOTH LF and RF identically.
        let lf0 = menu.setup_doc.corners[0].spring_stiffness;
        let rf0 = menu.setup_doc.corners[1].spring_stiffness;
        menu.selected_setup_row = 0;
        let cmd = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert_ne!(menu.setup_doc.corners[0].spring_stiffness, lf0);
        assert_eq!(
            menu.setup_doc.corners[0].spring_stiffness,
            menu.setup_doc.corners[1].spring_stiffness
        );
        assert_ne!(menu.setup_doc.corners[1].spring_stiffness, rf0);

        // Helper Spring Length edit (Row 4) keeps `helper_spring_min_length == 0.4 * len`.
        if !menu.setup_ranges.corners[0].helper_spring_length.is_locked() {
            menu.selected_setup_row = 4;
            let _ = menu.handle_key(KeyCode::ArrowRight, false);
            let hl = menu.setup_doc.corners[0].helper_spring_length;
            assert!(
                (menu.setup_doc.corners[0].helper_spring_min_length - hl * 0.4).abs() < 1e-5,
                "helper_spring_min_length must track 0.4 * helper_spring_length"
            );
        }

        // Toggle `CS_SYMMETRY` OFF (Row 11 -> UI-only) and select RIGHT (Row 12 -> UI-only).
        menu.selected_setup_row = 11;
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));
        assert!(!menu.setup_symmetry);
        menu.selected_setup_row = 12;
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));
        assert!(menu.setup_edit_right);

        // Asymmetric edit on Front Spring Rate changes ONLY RF, leaving LF untouched!
        let lf_before = menu.setup_doc.corners[0].spring_stiffness;
        let rf_before = menu.setup_doc.corners[1].spring_stiffness;
        menu.selected_setup_row = 0;
        let cmd = menu.handle_key(KeyCode::ArrowLeft, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert_eq!(menu.setup_doc.corners[0].spring_stiffness, lf_before);
        assert_ne!(menu.setup_doc.corners[1].spring_stiffness, rf_before);

        // Geometry page: 9 rows (NO Rear TopMountSlot), asymmetric RF WheelAxisIncl updates live Camber R only!
        menu.garage_sub_page = GarageSubPage::Geometry;
        let g_panel_before = menu.to_overlay_state().panel.expect("geom panel");
        assert_eq!(g_panel_before.left_rows.len(), 9);
        assert!(
            !g_panel_before
                .left_rows
                .iter()
                .any(|row| row.label.contains("REAR TOP MOUNT")),
            "CGeometryPageRear must never expose a Rear TopMountSlot row"
        );
        let geom_before = menu
            .setup_preview_cfg
            .as_ref()
            .expect("preview cfg")
            .solve_static_geometry();
        let lf_incl_before = menu.setup_doc.corners[0].wheel_axis_inclination;
        menu.selected_setup_row = 3; // Front Wheel Axis Incl (RF only because sym=OFF, right=true)
        // `WheelAxisInclStep = 0.000175 rad` (~0.01 deg); 2× PageDown = 10 steps (~0.10 deg).
        let cmd = menu.handle_key(KeyCode::PageDown, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        let cmd2 = menu.handle_key(KeyCode::PageDown, false);
        assert!(matches!(cmd2, MenuCommand::ApplyLiveSetup { .. }));
        assert_eq!(
            menu.setup_doc.corners[0].wheel_axis_inclination, lf_incl_before,
            "LF WheelAxisInclination parameter must stay unchanged during asymmetric RF edit"
        );
        let geom_after = menu
            .setup_preview_cfg
            .as_ref()
            .expect("preview cfg")
            .solve_static_geometry();
        let lf_delta = (geom_after.camber_deg[0] - geom_before.camber_deg[0]).abs();
        let rf_delta = (geom_after.camber_deg[1] - geom_before.camber_deg[1]).abs();
        assert!(
            lf_delta < 0.01 && rf_delta > 0.05 && rf_delta > lf_delta * 20.0,
            "RF camber must react live to asymmetric RF WheelAxisInclination edit while LF only sees minor coupled roll (lf_delta={lf_delta}, rf_delta={rf_delta})"
        );

        // Turn `CS_SYMMETRY` back ON, switch to `BRK/TYR/GR`: Tyre Pressures MUST stay independent!
        menu.setup_symmetry = true;
        menu.garage_sub_page = GarageSubPage::BrakesTyresGears;
        let p_before = [
            menu.setup_doc.corners[0].tyre_pressure_pa,
            menu.setup_doc.corners[1].tyre_pressure_pa,
            menu.setup_doc.corners[2].tyre_pressure_pa,
            menu.setup_doc.corners[3].tyre_pressure_pa,
        ];
        menu.selected_setup_row = 2; // TYRE PRESSURE LF
        let cmd = menu.handle_key(KeyCode::PageDown, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert_ne!(menu.setup_doc.corners[0].tyre_pressure_pa, p_before[0]);
        assert_eq!(
            menu.setup_doc.corners[1].tyre_pressure_pa, p_before[1],
            "CTyresPage (RBR!0x00549420) must never link RF when editing LF even with CS_SYMMETRY=ON"
        );
        assert_eq!(menu.setup_doc.corners[2].tyre_pressure_pa, p_before[2]);
        assert_eq!(menu.setup_doc.corners[3].tyre_pressure_pa, p_before[3]);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn garage_ngp_4way_dampers_bumpstops_and_progressive_gating() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_garage_ngp_dampers_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let mut menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        menu.active_tab = MenuTab::Garage;

        // 1. Citroen C3 WRC 2017 (`Features_NGP = 0x31147`): 4-way DampersEnhanced + BumpStopSettings + ProgressiveBumpStops.
        let Some(c3_idx) = menu.catalog.cars.iter().position(|c| {
            let low = c.folder_name.to_ascii_lowercase();
            low.contains("c3_wrc") || low.contains("c3 wrc")
        }) else {
            let _ = std::fs::remove_dir_all(&tmp_dir);
            return;
        };
        menu.selected_car = c3_idx;
        assert!(menu.reload_setup_for_selected_car());
        assert!(menu.setup_ranges.has_dampers_enhanced());
        assert!(menu.setup_ranges.has_bumpstop_settings());
        assert!(menu.setup_ranges.has_progressive_bumpstops());

        menu.garage_sub_page = GarageSubPage::Dampers;
        // Row 8: Front Fast Rebound (NGP 4-way) unlocks and seeds sibling threshold.
        menu.selected_setup_row = 8;
        let cmd = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert!(menu.setup_doc.high_speed_damping_rebound_front_ngp.is_some());
        assert!(menu.setup_doc.high_speed_break_rebound_front_ngp.is_some());

        // Audit E (`E1-H3`): Stepping Front F.Reb Threshold (row 9) down to `0.00 m/s` disables
        // HS rebound (`OFF`, never displaying Bump `(DEF)`), preserves paired damping, and
        // stepping Right once from `0.00` advances cleanly to `spec.step` (`0.01 m/s`).
        let saved_damp = menu.setup_doc.high_speed_damping_rebound_front_ngp;
        menu.selected_setup_row = 9;
        for _ in 0..80 {
            let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        }
        assert_eq!(menu.setup_doc.high_speed_break_rebound_front_ngp, Some(0.0));
        assert_eq!(menu.setup_doc.high_speed_damping_rebound_front_ngp, saved_damp);
        let panel_off = menu.build_garage_panel();
        assert!(
            panel_off.left_rows[9].value_text.contains("(OFF)")
                && !panel_off.left_rows[9].value_text.contains("(DEF)"),
            "0.00 m/s HS rebound threshold must render as (OFF), got {}",
            panel_off.left_rows[9].value_text
        );
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        let brk_after_one_step = menu
            .setup_doc
            .high_speed_break_rebound_front_ngp
            .expect("re-enabled threshold");
        assert!(
            (brk_after_one_step - menu.setup_ranges.corners[0].bump_high_speed_break.step).abs()
                < 1e-5,
            "stepping Right once from OFF must land on spec.step, got {brk_after_one_step}"
        );

        // Audit E (`E1-M3`): While in Rally School, physics-mutating Garage keys (`ArrowRight`,
        // `KeyL`, `KeyR`) must NOT mutate `setup_doc` or `setup_preview_cfg`.
        let doc_before_school = menu.setup_doc.clone();
        menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: 0 };
        menu.selected_setup_row = 8;
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, true),
            MenuCommand::None
        ));
        assert!(matches!(
            menu.handle_key(KeyCode::KeyR, true),
            MenuCommand::None
        ));
        assert_eq!(
            menu.setup_doc.high_speed_damping_rebound_front_ngp,
            doc_before_school.high_speed_damping_rebound_front_ngp
        );
        menu.active_run_mode = super::ActiveRunMode::SingleStage;

        // Row 15: Rear BumpStop Stiffness unlocks and seeds Rear Bump/Rebound siblings.
        menu.selected_setup_row = 15;
        let cmd = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert!(menu.setup_doc.bumpstop_stiffness_rear_ngp.is_some());
        assert!(menu.setup_doc.bumpstop_damping_bump_rear_ngp.is_some());
        assert!(menu.setup_doc.bumpstop_damping_rebound_rear_ngp.is_some());

        // Row 18: Progressive BumpStops toggles `Engine.Features_NGP & 1` without touching ALS.
        let prog_before = (menu.setup_doc.engine_features_ngp & 1) != 0;
        menu.selected_setup_row = 18;
        let cmd = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert_ne!((menu.setup_doc.engine_features_ngp & 1) != 0, prog_before);
        let preview = menu.setup_preview_cfg.as_ref().expect("preview cfg");
        assert!(
            preview
                .wheels
                .iter()
                .all(|w| w.progressive_bumpstop == !prog_before),
            "toggling ProgressiveBumpStops must update all 4 wheels' progressive_bumpstop"
        );
        assert!(
            preview.engine.als_enabled,
            "toggling ProgressiveBumpStops must never disable turbo ALS"
        );

        // 2. Citroen Xsara WRC 2006 (`Features_NGP & 0x30000 == 0`): 4-way & Progressive LOCKED.
        if let Some(xsara_idx) = menu
            .catalog
            .cars
            .iter()
            .position(|c| c.folder_name.eq_ignore_ascii_case("xsara"))
        {
            menu.selected_car = xsara_idx;
            assert!(menu.reload_setup_for_selected_car());
            assert!(!menu.setup_ranges.has_dampers_enhanced());
            assert!(!menu.setup_ranges.has_progressive_bumpstops());
            let feat_before = menu.setup_doc.engine_features_ngp;
            menu.garage_sub_page = GarageSubPage::Dampers;
            menu.selected_setup_row = 8;
            assert!(matches!(
                menu.handle_key(KeyCode::ArrowRight, false),
                MenuCommand::None
            ));
            menu.selected_setup_row = 18;
            assert!(matches!(
                menu.handle_key(KeyCode::ArrowRight, false),
                MenuCommand::None
            ));
            assert_eq!(menu.setup_doc.engine_features_ngp, feat_before);
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn garage_diff_maps_active_viscous_monotonic_gears_and_slot_127() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_garage_diff_gears_127_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let mut menu = LauncherMenu::new(&root, tmp_dir.clone(), None, None, "dry", true, true);
        menu.active_tab = MenuTab::Garage;

        // 1. Active diff maps + monotonic Speed guard (`RBR!0x005547d0`) + Drop Gear live curve on Xsara WRC.
        if let Some(xsara_idx) = menu
            .catalog
            .cars
            .iter()
            .position(|c| c.folder_name.eq_ignore_ascii_case("xsara"))
        {
            menu.selected_car = xsara_idx;
            assert!(menu.reload_setup_for_selected_car());
        }
        menu.garage_sub_page = GarageSubPage::DiffMaps;
        menu.setup_diff_map_mode = 0; // Center
        menu.setup_diff_map_col = 0; // Throttle
        let th0_before = menu.setup_doc.center_diff_throttle[0];
        menu.selected_setup_row = 2; // Knot 0 (0%)
        let cmd = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
        assert_ne!(menu.setup_doc.center_diff_throttle[0], th0_before);

        // Switch to Speed column (`col = 2`) via Row 1 (UI-only) and verify strict monotonic guard!
        menu.selected_setup_row = 1;
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));
        assert_eq!(menu.setup_diff_map_col, 2);
        // Push knot 0 repeatedly upward: must never reach or exceed knot 1!
        menu.selected_setup_row = 2;
        for _ in 0..40 {
            let _ = menu.handle_key(KeyCode::PageDown, false);
        }
        assert!(
            menu.setup_doc.center_diff_speed_vel[0] < menu.setup_doc.center_diff_speed_vel[1],
            "RBR!0x005547d0 monotonic speed guard must keep speed[0] ({}) < speed[1] ({})",
            menu.setup_doc.center_diff_speed_vel[0],
            menu.setup_doc.center_diff_speed_vel[1]
        );

        // Viscous diff map (`diff_type == 5`): Throttle P0 editable, Brake P0 & Throttle P10 LOCKED!
        let mut viscous_ranges = menu.setup_ranges.clone();
        viscous_ranges.has_ngp_options = true;
        viscous_ranges.drive_features_ngp = 0x0000_5556; // AWD 50:50 + Viscous Center/Front/Rear
        viscous_ranges.center_diff_lock_min = 0.0;
        viscous_ranges.center_diff_lock_max = 0.8;
        menu.setup_ranges = viscous_ranges;
        menu.setup_diff_map_mode = 0;
        menu.setup_diff_map_col = 0; // Throttle
        menu.selected_setup_row = 2; // P0 editable
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::ApplyLiveSetup { .. }
        ));
        menu.selected_setup_row = 3; // P10 locked on Viscous
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));
        menu.setup_diff_map_col = 1; // Brake P0 locked on Viscous (`NGP!0x10044e60`)
        menu.selected_setup_row = 2;
        assert!(matches!(
            menu.handle_key(KeyCode::ArrowRight, false),
            MenuCommand::None
        ));

        // Restore car defaults via `[R]`, test `CGearsPage` Drop Gear + 127-slot save/load wrap!
        menu.handle_key(KeyCode::KeyR, false);
        menu.garage_sub_page = GarageSubPage::BrakesTyresGears;
        let (dg_lo, dg_hi) = menu.setup_ranges.drop_gear_options;
        if dg_lo < dg_hi && dg_hi < u32::MAX {
            let panel_before = menu.to_overlay_state().panel.expect("gears panel");
            let g1_before = panel_before
                .right_lines
                .iter()
                .find(|l| l.left.starts_with("GEAR 1"))
                .expect("GEAR 1 curve readout")
                .right
                .clone();
            menu.selected_setup_row = 6; // Drop Gear
            let dg_before = menu.setup_doc.drop_gear_id;
            let key = if dg_before < dg_hi {
                KeyCode::ArrowRight
            } else {
                KeyCode::ArrowLeft
            };
            let cmd = menu.handle_key(key, false);
            assert!(matches!(cmd, MenuCommand::ApplyLiveSetup { .. }));
            assert_ne!(menu.setup_doc.drop_gear_id, dg_before);
            let panel_after = menu.to_overlay_state().panel.expect("gears panel after");
            let g1_after = panel_after
                .right_lines
                .iter()
                .find(|l| l.left.starts_with("GEAR 1"))
                .expect("GEAR 1 curve readout after")
                .right
                .clone();
            assert_ne!(
                g1_before, g1_after,
                "changing Drop Gear must immediately update live CGearsPage speed/torque table"
            );
        }

        // 127-slot wrap (`NGP.dll!0x100d96f0`, `RBR!0x0057df40`): `0 -> Minus -> 127 -> Save -> Equal -> 0`.
        menu.setup_slot = 0;
        menu.handle_key(KeyCode::Minus, false);
        assert_eq!(menu.setup_slot, 127);
        assert_eq!(menu.setup_slot_label(), "SLOT 127");
        menu.handle_key(KeyCode::KeyF, false);
        let p127 = menu.saved_setup_path();
        assert!(p127.is_file(), "SLOT 127 file must save cleanly");
        assert!(
            p127.file_name()
                .unwrap()
                .to_string_lossy()
                .ends_with("_127.lsp")
        );
        menu.handle_key(KeyCode::Equal, false);
        assert_eq!(menu.setup_slot, 0);
        assert_eq!(menu.setup_slot_label(), "CURRENT");

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn load_saved_controls_seeds_ffb_from_ngp_ini_and_lets_controls_ini_override() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_ngp_ffb_seed_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let game = tmp.join("game");
        let saves = tmp.join("saves");
        std::fs::create_dir_all(&game).unwrap();
        std::fs::create_dir_all(&saves).unwrap();
        std::fs::write(
            game.join("RichardBurnsRally.ini"),
            "[Settings]\nConstantForceMultiplier = 60\n[NGP]\nForceFeedbackSensitivityTarmac = 140\nForceFeedbackSensitivityGravel = 80\nForceFeedbackSensitivitySnow = 110\nffbDeadZone = 0.06\nffbDeadZoneThreshold = 0.12\n",
        )
        .unwrap();

        // Without controls.ini, FFB inherits RichardBurnsRally.ini [NGP] + [Settings].
        let (_, ffb_seeded, ..) = super::load_saved_controls(
            &saves.join("controls.ini"),
            rbr_formats::ini::InputFilterConfig::default(),
            Some(&game),
        );
        assert!((ffb_seeded.sensitivity_tarmac_pct - 140.0).abs() < 1e-4);
        assert!((ffb_seeded.sensitivity_gravel_pct - 80.0).abs() < 1e-4);
        assert!((ffb_seeded.sensitivity_snow_pct - 110.0).abs() < 1e-4);
        assert!((ffb_seeded.deadzone - 0.06).abs() < 1e-5);
        assert!((ffb_seeded.deadzone_threshold - 0.12).abs() < 1e-5);
        assert!(ffb_seeded.invert);

        // User controls.ini [FFB] overrides the [NGP] baseline cleanly.
        std::fs::write(
            saves.join("controls.ini"),
            "[FFB]\ntarmac_pct = 95\ninvert = 0\n",
        )
        .unwrap();
        let (_, ffb_over, ..) = super::load_saved_controls(
            &saves.join("controls.ini"),
            rbr_formats::ini::InputFilterConfig::default(),
            Some(&game),
        );
        assert!((ffb_over.sensitivity_tarmac_pct - 95.0).abs() < 1e-4);
        assert!((ffb_over.sensitivity_gravel_pct - 80.0).abs() < 1e-4);
        assert!(!ffb_over.invert);

        // Audit E (`E4-H2`, `E4-M2`):
        // - `<= 0` in `[NGP]` means disabled/unchanged (`100%`, never clamped to `25%`),
        // - DD wheel values `> 250%` (e.g. `350%`) are preserved up to `1000%`,
        // - `[NGP] ffbDeadZone > 0` with omitted/zero `ffbDeadZoneThreshold` stays `0.0`
        //   (never fabricates `0.10`), while legacy `controls.ini` authoring `deadzone` without
        //   `deadzone_threshold` still migrates to `0.10`.
        std::fs::write(
            game.join("RichardBurnsRally.ini"),
            "[NGP]\nForceFeedbackSensitivityTarmac = 0\nForceFeedbackSensitivityGravel = 350\nForceFeedbackSensitivitySnow = -5\nffbDeadZone = 0.04\n",
        )
        .unwrap();
        let _ = std::fs::remove_file(saves.join("controls.ini"));
        let (_, ffb_ngp_edge, ..) = super::load_saved_controls(
            &saves.join("controls.ini"),
            rbr_formats::ini::InputFilterConfig::default(),
            Some(&game),
        );
        assert!((ffb_ngp_edge.sensitivity_tarmac_pct - 100.0).abs() < 1e-4);
        assert!((ffb_ngp_edge.sensitivity_gravel_pct - 350.0).abs() < 1e-4);
        assert!((ffb_ngp_edge.sensitivity_snow_pct - 100.0).abs() < 1e-4);
        assert!((ffb_ngp_edge.deadzone - 0.04).abs() < 1e-5);
        assert!(
            ffb_ngp_edge.deadzone_threshold.abs() < 1e-6,
            "E4-M2: [NGP] ffbDeadZone without threshold must NOT fabricate 0.10 (got {})",
            ffb_ngp_edge.deadzone_threshold
        );

        std::fs::write(saves.join("controls.ini"), "[FFB]\ndeadzone = 0.05\n").unwrap();
        let (_, ffb_legacy_ctrl, ..) = super::load_saved_controls(
            &saves.join("controls.ini"),
            rbr_formats::ini::InputFilterConfig::default(),
            Some(&game),
        );
        assert!((ffb_legacy_ctrl.deadzone - 0.05).abs() < 1e-5);
        assert!(
            (ffb_legacy_ctrl.deadzone_threshold - super::DEFAULT_FFB_DEADZONE_THRESHOLD).abs()
                < 1e-5,
            "legacy controls.ini deadzone without threshold must keep 0.10 migration"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn stage1b4_mm_l1_garage_delete_removes_saved_setup_slot() {
        let root = std::path::Path::new("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_1b4_mml1_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        let mut menu = super::LauncherMenu::new(
            root,
            tmp_saves.clone(),
            Some("Maps/track-41_M"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            true,
            true,
        );
        menu.active_tab = super::MenuTab::Garage;
        assert!(menu.reload_setup_for_selected_car());
        // Select slot 1 (`SLOT 001`), save setup via `KeyF`, verify file exists.
        let _ = menu.handle_key(winit::keyboard::KeyCode::Equal, false);
        assert_eq!(menu.setup_slot_label(), "SLOT 001");
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
        let slot1_path = menu.saved_setup_path_for_slot(&menu.setup_surface, 1);
        assert!(slot1_path.is_file(), "setup slot 1 file must exist after KeyF save");

        // Retail `RBR!0x0057df40` (`CCarSettingsLoadBoxUI` `'DELETE'`): Delete removes saved slot file.
        let _ = menu.handle_key(winit::keyboard::KeyCode::Delete, false);
        assert!(
            !slot1_path.exists(),
            "MM-L1: pressing Delete on Garage tab must remove saved setup file {}",
            slot1_path.display()
        );
        assert!(
            menu.status_message
                .as_deref()
                .is_some_and(|m| m.contains("DELETED")),
            "MM-L1: status_message must confirm deletion (got {:?})",
            menu.status_message
        );
        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn bundle2_service_park_menu_manadv_badges_and_live_repair_flow() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_menu_b2_sp_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_M"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            true,
            true,
        );
        menu.active_tab = super::MenuTab::Rally;
        let rally = menu.season.rallies[0].clone();
        let mut camp = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            0,
            &menu.catalog,
            &menu.par_times,
            menu.ai_roster.clone(),
            menu.active_profile_name(),
        );
        let dmg = VehicleDamageState {
            radiator_damage: 0.30, // Severe (tier 4)
            turbo_damage: 0.50,    // Medium (tier 3)
            ..VehicleDamageState::default()
        };
        camp.active_service_park = Some(ServiceParkSession::from_damage(
            camp.title.clone(),
            0,
            None,
            &dmg,
            20,
            2,
            3,
        ));
        menu.active_campaign = Some(camp);

        // Panel displays discrete retail severity badges + SP_MANADV (N) + Confirm button (N+1).
        let panel = menu
            .to_overlay_state()
            .panel
            .expect("Service Park panel view");
        assert!(panel.left_rows.len() >= 4);
        assert!(panel.left_rows[0].badge.is_some(), "part row must display discrete severity badge");
        assert!(
            panel.left_rows[panel.left_rows.len() - 2].label.contains("[M]"),
            "second-to-last row must expose SP_MANADV Manager Advice action"
        );
        assert!(
            panel.left_rows.last().unwrap().label.contains("REPAIRS"),
            "last row must expose Service Park confirm action"
        );

        // Pressing KeyM runs Manager Advice.
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyM, false);
        assert!(
            menu.status_message
                .as_deref()
                .is_some_and(|m| m.contains("MANAGER ADVICE"))
        );

        // `A6-O3-6`: Pressing Enter on row 0 toggles part 0 (does NOT start repairs); pressing Enter
        // on confirm row (`N + 1`) starts live 30x repair; second Enter fast-forwards & commits!
        menu.selected_service_item = 0;
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(
            !menu
                .active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.repair_in_progress),
            "A6-O3-6: Enter on part row 0 must toggle part 0, not launch 30x repairs"
        );
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        menu.selected_service_item = panel.left_rows.len() - 1;
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(
            menu.active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.repair_in_progress),
            "Enter on confirm row (N+1) with selected items must start live 30x repair"
        );
        let _ = menu.tick_service_park(0.5);
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(
            !menu.in_service_park(),
            "second Enter during live repair must fast-forward & commit Service Park"
        );

        // `0x005c560e`: Selection clock must tick at 1.0x BEFORE repairs start and auto-commit on < 0.0 s.
        let mut camp2 = RallyCampaign::from_season_rally(
            &rally,
            0,
            6,
            0,
            &menu.catalog,
            &menu.par_times,
            menu.ai_roster.clone(),
            menu.active_profile_name(),
        );
        camp2.active_service_park = Some(ServiceParkSession::from_damage(
            camp2.title.clone(),
            0,
            None,
            &dmg,
            20,
            2,
            3,
        ));
        menu.active_campaign = Some(camp2);
        let before = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .active_service_park
            .as_ref()
            .unwrap()
            .remaining_s;
        assert!(!menu.tick_service_park(5.0));
        let after = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .active_service_park
            .as_ref()
            .unwrap()
            .remaining_s;
        assert!(
            (before - after - 5.0).abs() < 1e-3,
            "0x005c560e: idle Service Park must count down 1.0x during selection (before={before}, after={after})"
        );
        assert!(
            menu.tick_service_park(after + 1.0),
            "0x005c561c: Service Park must commit when selection clock drops below 0.0 s"
        );
        assert!(!menu.in_service_park());
        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn bundle2_rally_school_post_run_scorecard_multipage_briefing_and_vo_triggers() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_menu_b2_school_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-81_M"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            true,
            true,
        );
        menu.active_tab = super::MenuTab::School;
        // Multi-page briefing (`B1INSTR` + `B1INSTR2`, `A2INSTR..A2INSTR4`, `A5INSTR2`):
        let b1 = &menu.school.lessons[0];
        assert_eq!(b1.briefing_pages.len(), 2, "B1 must load multi-page B1INSTR2");
        let a2 = &menu.school.lessons[7];
        assert_eq!(a2.briefing_pages.len(), 4, "A2 must load all 4 pages A2INSTR..A2INSTR4");
        let a5 = &menu.school.lessons[10];
        assert_eq!(a5.briefing_pages.len(), 2, "A5 must load multi-page A5INSTR2");
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
        assert_eq!(menu.selected_school_briefing_page, 1);
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyI, false);
        assert_eq!(menu.pending_school_intro_vo, Some(0));

        // Post-exercise scorecard & synchronized voiceover trigger on B3 fail + A1 pass!
        let b3_idx = 2usize;
        menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: b3_idx };
        let b3_dls = std::fs::read(root.join("Maps/track-83_M.dls"))
            .ok()
            .and_then(|b| rbr_formats::dls::DlsFile::parse(&b).ok());
        let mut tracker = rbr_gameplay::SchoolTriggerSession::for_lesson_with_dls(
            &menu.school.lessons[b3_idx],
            b3_dls.as_ref(),
        );
        tracker.record_obstacle_hit();
        let _ = menu.submit_finish(
            "Maps/track-83_M",
            12.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            VehicleDamageState::default(),
            Some(Err("HIT OBSTACLE / CONE LINE".to_string())),
            None,
        );
        menu.finalize_school_post_run_report(Some(&tracker), b3_idx, 12.0, false);
        assert!(menu.pending_school_post_run_vo.is_some_and(|(g, _)| g == 0));

        let res = rbr_gameplay::StageResult {
            raw_time_s: 12.0,
            penalties_s: 0.0,
            total_time_s: 12.0,
            split1_s: None,
            split2_s: None,
            max_speed_kmh: 95.0,
            false_start: false,
            resets_count: 0,
            impact_count: 1,
            tyres_changed: 0,
            retired_reason: None,
        };
        let overlay = menu.build_post_stage_results(&res, "Maps/track-83_M", "GRAVEL BRAKING", None);
        assert!(
            overlay.standings_rows.len() >= 6,
            "PERF_EVAL overlay must include per-gate and speed-zone rows: {:?}",
            overlay.standings_rows
        );
        assert!(
            overlay.bulletins.len() >= 2,
            "CFailedSchoolExplanationUI overlay must include SCOM_FAIL + coaching bullets: {:?}",
            overlay.bulletins
        );
        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn stage1d_b4_trophy_room_subtab_carinfo_and_imperial_results() {
        let tmp_saves = std::env::temp_dir().join("rbr_b4_menu_test");
        let _ = std::fs::remove_dir_all(&tmp_saves);
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let mut menu = if root.join("misc.rbz").is_file() {
            LauncherMenu::new(&root, tmp_saves.clone(), None, None, "dry", false, true)
        } else {
            LauncherMenu::empty_unconfigured(tmp_saves.clone())
        };
        // Layout invariants strictly preserved: 6 top tabs, 36 controls rows.
        assert_eq!(MenuTab::ALL.len(), 6);
        assert_eq!(super::CONTROLS_ROW_COUNT, 36);

        // Rally -> Trophy Room sub-tab switch (`[Q]/[E]`) & 151-award cabinet.
        menu.active_tab = MenuTab::Rally;
        let _ = menu.handle_key(KeyCode::KeyE, false);
        assert_eq!(menu.rally_sub_page, super::RallySubPage::TrophyRoom);
        assert_eq!(menu.trophy_cabinet.total_awards(), 151);
        let ov = menu.to_overlay_state();
        let panel = ov.panel.expect("rally trophy room panel");
        assert_eq!(panel.sub_tabs.len(), 2);
        assert_eq!(panel.active_sub_tab, 1);

        // Player camera persistence (`0x00566340` / `0x005663e0`).
        assert_eq!(menu.restore_player_camera_mode(0), 4);
        menu.save_player_camera_mode(0, 5);
        assert_eq!(menu.restore_player_camera_mode(0), 5);
        menu.save_player_camera_mode(0, 9); // TopDown not persisted
        assert_eq!(menu.restore_player_camera_mode(0), 5);

        // Imperial Post-Stage Results max speed (`MPH`).
        menu.hud_config.metric_units = false;
        let res = rbr_gameplay::StageResult {
            raw_time_s: 100.0,
            penalties_s: 0.0,
            total_time_s: 100.0,
            split1_s: None,
            split2_s: None,
            max_speed_kmh: 160.9344,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            retired_reason: None,
        };
        let post = menu.build_post_stage_results(&res, "Maps/track-10_M", "HARWOOD", None);
        assert_eq!(post.max_speed, "100 MPH");

        // Shipped `Misc/carinfo.ini` loaded cleanly (8 stock cars).
        if root.join("misc.rbz").is_file() {
            assert_eq!(menu.stock_car_specs.len(), 8);
            // Phase 2 H2: shipped `[Car02]` folder is `Cars/ZR/` (`"zr"`), NOT `"mg_zr"`.
            if let Some(zr_idx) = menu
                .catalog
                .cars
                .iter()
                .position(|c| c.folder_name.eq_ignore_ascii_case("zr"))
            {
                menu.selected_car = zr_idx;
                let info = menu
                    .stock_car_info_for_selected()
                    .expect("Cars/ZR must match [Car02] MG ZR S1600 carinfo spec");
                assert!(
                    info.cc > 0 && info.bhp > 0,
                    "Cars/ZR carinfo must load positive cc & bhp: {info:?}"
                );
            }
        }

        // Phase 2 M7: Interactive Hotseat 2..=4 player count & per-driver car cycling with max 2/car cap.
        menu.rally_sub_page = super::RallySubPage::CampaignAndHotseat;
        if !menu.catalog.stages.is_empty() && menu.catalog.cars.len() >= 3 {
            let _ = menu.handle_key(KeyCode::KeyH, false);
            assert!(menu.active_hotseat.is_some());
            assert_eq!(menu.active_hotseat.as_ref().unwrap().drivers.len(), 2);
            let _ = menu.handle_key(KeyCode::ArrowRight, false);
            assert_eq!(menu.active_hotseat.as_ref().unwrap().drivers.len(), 3);
            let _ = menu.handle_key(KeyCode::ArrowRight, false);
            assert_eq!(menu.active_hotseat.as_ref().unwrap().drivers.len(), 4);
            let _ = menu.handle_key(KeyCode::ArrowDown, false);
            assert_eq!(menu.hotseat_draft.active_slot, 1);
            let before_car = menu.hotseat_draft.car_indices[1];
            let _ = menu.handle_key(KeyCode::KeyC, false);
            assert_ne!(
                menu.hotseat_draft.car_indices[1], before_car,
                "KeyC must cycle Hotseat player car"
            );
            let _ = menu.handle_key(KeyCode::KeyN, false);
            assert!(menu.active_hotseat.is_none());
        }
        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn outer_r1_a6_seed_telemetry_from_ngp_ini_parses_endpoints_and_tics() {
        // A6-O1-2: `seed_telemetry_from_ngp_ini` must honor `[NGP]` `udpTelemetry`,
        // `udpTelemetryEndpoints`, `telemetryRecording`, and `telemetryTics` (`300 / tics` Hz).
        // Use `telemetryTics = 3` (`100 Hz`, distinct from default `50 Hz`) so the rate assertion
        // genuinely discriminates `telemetryTics` parsing!
        let tmp = std::env::temp_dir().join(format!(
            "rbr_a6_o1_2_ngp_telem_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        std::fs::write(
            tmp.join("RichardBurnsRally.ini"),
            "\
[NGP]
udpTelemetry = 1
udpTelemetryEndpoints = 192.168.1.50:7000, 127.0.0.1:6777
telemetryRecording = 1
telemetryTics = 3
",
        )
        .unwrap();

        let seeded = super::seed_telemetry_from_ngp_ini(&tmp);
        assert!(seeded.udp_enabled, "udpTelemetry=1 must enable UDP telemetry");
        assert_eq!(seeded.udp_host, "192.168.1.50");
        assert_eq!(seeded.udp_port, 7000);
        assert_eq!(seeded.extra_udp_endpoints, vec!["127.0.0.1:6777".to_string()]);
        assert!(seeded.record_tsv, "telemetryRecording=1 must enable TSV recording");
        assert_eq!(seeded.record_rate_hz, 100, "telemetryTics=3 => 300/3 = 100 Hz");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn parked_a6_10_hid_capture_preserves_disjoint_context_joy_bindings() {
        use std::collections::HashMap;
        use rbr_formats::sim_rig::{
            ButtonBinding, HidButtonId, HidDeviceKey, JoyAction, JoyContext, JoyToKeyBinding,
            JoyTriggerType,
        };
        use crate::input::{LiveHidDevice, SimRigLiveSnapshot};
        use super::{HidCaptureSession, HidCaptureTarget};

        let tmp = std::env::temp_dir().join(format!(
            "rbr_a6_10_joy_capture_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let mut menu = LauncherMenu::new(&tmp, tmp.clone(), None, None, "dry", true, true);
        let dev_key = HidDeviceKey::new("Test Wheel", None, 0);
        let btn = HidButtonId::RawCode(12);
        let shared_btn = ButtonBinding {
            device: Some(dev_key.clone()),
            button: btn,
        };

        // Pre-seed two same-button/same-trigger bindings:
        // - `Pause` with `JoyContext::Menu` (disjoint from `Driving`) -> MUST be preserved!
        // - `Wipers` with `JoyContext::Driving` (overlapping with `Driving`) -> MUST be replaced!
        menu.sim_rig_config.joy_to_key = vec![
            JoyToKeyBinding {
                action: JoyAction::Pause,
                button: shared_btn.clone(),
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Menu,
            },
            JoyToKeyBinding {
                action: JoyAction::Wipers,
                button: shared_btn,
                trigger: JoyTriggerType::Instant,
                context: JoyContext::Driving,
            },
        ];

        // Arm capture for `Headlights` (default context = `Driving`, trigger = `Instant`).
        menu.awaiting_hid_capture = Some(HidCaptureSession::new(HidCaptureTarget::JoyToKey(
            JoyAction::Headlights,
        )));

        // Frame 0: button released -> seeds baseline.
        let mut released_btns = HashMap::new();
        released_btns.insert(btn, (false, 0.0));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key.clone(),
                axes: HashMap::new(),
                buttons: released_btns,
                ff_supported: false,
            }],
            axes_raw_cal: [(None, 0.0); 5],
            active_hshifter_gate: None,
        });

        // Frame 1: rising edge on `btn` commits `Headlights` via `set_joy_binding`.
        let mut pressed_btns = HashMap::new();
        pressed_btns.insert(btn, (true, 1.0));
        let _ = menu.update_sim_rig_monitor(SimRigLiveSnapshot {
            devices: vec![LiveHidDevice {
                key: dev_key,
                axes: HashMap::new(),
                buttons: pressed_btns,
                ff_supported: false,
            }],
            axes_raw_cal: [(None, 0.0); 5],
            active_hshifter_gate: None,
        });

        assert!(menu.awaiting_hid_capture.is_none());
        assert!(
            menu.sim_rig_config
                .joy_to_key
                .iter()
                .any(|j| j.action == JoyAction::Headlights),
            "A6-10: captured Headlights binding must be added"
        );
        assert!(
            menu.sim_rig_config
                .joy_to_key
                .iter()
                .any(|j| j.action == JoyAction::Pause && j.context == JoyContext::Menu),
            "A6-10: disjoint Menu-context binding on same button must be preserved"
        );
        assert!(
            !menu
                .sim_rig_config
                .joy_to_key
                .iter()
                .any(|j| j.action == JoyAction::Wipers),
            "A6-10: overlapping Driving-context conflict on same button must be cleared"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_r4_a6_o4_3_4_11_12_controls_profile_calloutd_and_nan_guards() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_o4_a6_menu_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("profiles")).unwrap();

        // Seed two `.pro` profiles so profile switching & `[PROFILE] active_profile` persistence are exercised.
        let p_alpha = super::DriverProfile {
            name: "Alpha".to_string(),
            pacenote_lead_s: 2.0,
            preferred_camera_mode: 4,
            ..super::DriverProfile::default()
        };
        p_alpha.save_pro(&tmp.join("profiles/Alpha.pro")).unwrap();
        let p_bravo = super::DriverProfile {
            name: "Bravo".to_string(),
            pacenote_lead_s: 3.5,
            preferred_camera_mode: 5,
            ..super::DriverProfile::default()
        };
        p_bravo.save_pro(&tmp.join("profiles/Bravo.pro")).unwrap();

        // 1. `A6-O4-3` & `A6-O4-11`: `load_saved_controls` preserves retail `0.3` RiseRate / `0.5` FallRate
        //    (no 0.5 floor, 10.0 ceiling) AND rejects NaN/Inf in `[CAMERA]`, `[TRIPLES]`, `[GAUGER]`, `[VR]`.
        let ctrl_path = tmp.join("controls.ini");
        std::fs::write(
            &ctrl_path,
            "[Filter]\nkb_rise_rate = 0.300\nkb_fall_rate = 12.500\n\n\
             [CAMERA]\nchase_radius_m = NaN\nchase_angle_deg = inf\nchase_view_angle_deg = -inf\nchase_fov_deg = NaN\n\n\
             [TRIPLES]\nleft_angle = NaN\nright_angle = inf\nleft_fov = NaN\nright_fov = -inf\nhorizon_adj = NaN\n\n\
             [GAUGER]\nscale = NaN\n\n\
             [VR]\nipd_mm = NaN\nfov_deg = inf\n",
        )
        .unwrap();
        let (flt, _, _, _, _, _, _, _, _, extras) =
            super::load_saved_controls(&ctrl_path, super::InputFilterConfig::default(), None);
        assert!(
            (flt.steer_digital.rise_rate - 0.3).abs() < 1e-5,
            "A6-O4-3: kb_rise_rate=0.3 must survive without 0.5 clamp, got {}",
            flt.steer_digital.rise_rate
        );
        assert!(
            (flt.steer_digital.fall_rate - 10.0).abs() < 1e-5,
            "A6-O4-3: kb_fall_rate must clamp to retail 10.0 ceiling, got {}",
            flt.steer_digital.fall_rate
        );
        let def_cam = crate::menu::RbrCameraSettings::default();
        let def_dp = crate::menu::DisplayPluginsConfig::default();
        assert_eq!(extras.camera_settings.radius_m, def_cam.radius_m);
        assert_eq!(extras.camera_settings.angle_deg, def_cam.angle_deg);
        assert_eq!(extras.camera_settings.view_angle_deg, def_cam.view_angle_deg);
        assert_eq!(extras.camera_settings.fov_deg, def_cam.fov_deg);
        assert_eq!(
            extras.display_plugins.triples_horizon_adj,
            def_dp.triples_horizon_adj
        );
        // `A6-O4-11-TEST` / `A6-R4-BLK-3`: verify `[TRIPLES]` NaN/Inf guards preserve `0.0` defaults
        // on `left`/`right` angle & fov (not clamped to `+/-45.0` or `+/-0.5` from `inf`/`-inf`).
        let left_t = extras
            .display_plugins
            .triples_config
            .left
            .as_ref()
            .expect("default triples left monitor");
        let right_t = extras
            .display_plugins
            .triples_config
            .right
            .as_ref()
            .expect("default triples right monitor");
        assert_eq!(left_t.angle, 0.0);
        assert_eq!(left_t.fov, 0.0);
        assert_eq!(right_t.angle, 0.0);
        assert_eq!(right_t.fov, 0.0);
        assert_eq!(
            extras.display_plugins.gauger_config.gauger_scale,
            def_dp.gauger_config.gauger_scale
        );
        assert!(!extras.has_gauger_scale, "A6-O4-11: NaN gauger scale must not set has_gauger_scale");
        assert_eq!(extras.display_plugins.vr_ipd_mm, def_dp.vr_ipd_mm);
        assert_eq!(extras.display_plugins.vr_fov_deg, def_dp.vr_fov_deg);

        // 2. `A6-O4-3` / `A6-O4-SIBLING-TESTS` Page 1 steppers & `bar_01`: BOTH rise_rate (Row 0)
        //    and fall_rate (Row 1) step by 0.2 over [2.0, 10.0] matching Page 5 (`0x0055f43a`).
        let mut menu = LauncherMenu::new(&tmp, tmp.clone(), None, None, "dry", true, true);
        menu.active_tab = MenuTab::Controls;
        menu.controls_sub_page = super::ControlsSubPage::GeneralAndKeys;
        menu.input_filter.steer_digital.rise_rate = 2.0;
        menu.input_filter.steer_digital.fall_rate = 2.0;
        menu.selected_control_row = 0;
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(
            (menu.input_filter.steer_digital.rise_rate - 2.2).abs() < 1e-5,
            "A6-O4-3: Page 1 rise_rate must step by 0.2 (2.0 -> 2.2), got {}",
            menu.input_filter.steer_digital.rise_rate
        );
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        assert!(
            (menu.input_filter.steer_digital.rise_rate - 2.0).abs() < 1e-5,
            "A6-O4-3: Page 1 rise_rate floor must be 2.0, got {}",
            menu.input_filter.steer_digital.rise_rate
        );
        menu.selected_control_row = 1;
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(
            (menu.input_filter.steer_digital.fall_rate - 2.2).abs() < 1e-5,
            "A6-O4-SIBLING-TESTS: Page 1 fall_rate must step by 0.2 (2.0 -> 2.2), got {}",
            menu.input_filter.steer_digital.fall_rate
        );
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        assert!(
            (menu.input_filter.steer_digital.fall_rate - 2.0).abs() < 1e-5,
            "A6-O4-SIBLING-TESTS: Page 1 fall_rate floor must be 2.0, got {}",
            menu.input_filter.steer_digital.fall_rate
        );
        // Verify exact `bar_01` scaling on Rows 0 (`(rise - 2)/8`), 1 (`(fall - 2)/8`), and 12 (`(lead - 0.05)/7.95`).
        menu.input_filter.steer_digital.rise_rate = 6.0;
        menu.input_filter.steer_digital.fall_rate = 4.0;
        menu.pacenote_lead_s = 0.05;
        let panel = menu.build_controls_general_panel();
        assert!((panel.left_rows[0].bar_01.unwrap() - 0.5).abs() < 1e-5);
        assert!((panel.left_rows[1].bar_01.unwrap() - 0.25).abs() < 1e-5);
        assert!(
            panel.left_rows[12].bar_01.unwrap().abs() < 1e-5,
            "A6-O4-SIBLING-TESTS: Row 12 bar_01 at 0.05s must be 0.0, got {:?}",
            panel.left_rows[12].bar_01
        );
        // `A6-R4-BLK-2`: interior point `0.5s` discriminates `(lead - 0.05)/7.95` (~0.05660) vs old `(lead - 0.5)/7.5` (0.0).
        menu.pacenote_lead_s = 0.5;
        let panel_mid = menu.build_controls_general_panel();
        let expected_bar_mid = (0.5_f32 - 0.05) / 7.95;
        assert!(
            (panel_mid.left_rows[12].bar_01.unwrap() - expected_bar_mid).abs() < 1e-4,
            "A6-R4-BLK-2: Row 12 bar_01 at 0.5s must be {expected_bar_mid} (not old 0.0), got {:?}",
            panel_mid.left_rows[12].bar_01
        );

        // 3. `A6-O4-4` / `A6-O4-SIBLING-TESTS`: Row 12, Controls `KeyR`, & Audio/HUD `CALLOUTD`
        //    clamp down to `0.05` and persist to active profile!
        menu.pacenote_lead_s = 0.2;
        menu.selected_control_row = 12;
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        assert!(
            (menu.pacenote_lead_s - 0.05).abs() < 1e-5,
            "A6-O4-4: Controls Row 12 must clamp pacenote_lead_s down to 0.05, got {}",
            menu.pacenote_lead_s
        );
        // Controls GeneralAndKeys `KeyR` must persist DEFAULT_CALLOUT_LEAD_S to active profile (`menu.rs:6319`)!
        let active_name = menu.active_profile().unwrap().name.clone();
        menu.save_active_profile();
        let _ = menu.handle_key(KeyCode::KeyR, false);
        let reloaded_ctrl_reset = super::DriverProfile::discover_profiles(&tmp, &tmp);
        let ctrl_reset_lead = reloaded_ctrl_reset
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(&active_name))
            .unwrap()
            .pacenote_lead_s;
        assert!(
            (ctrl_reset_lead - rbr_gameplay::DEFAULT_CALLOUT_LEAD_S).abs() < 1e-4,
            "A6-O4-SIBLING-TESTS: Controls Page 1 KeyR must persist DEFAULT_CALLOUT_LEAD_S to active profile (got {ctrl_reset_lead})"
        );
        menu.pacenote_lead_s = 0.05;
        menu.controls_sub_page = super::ControlsSubPage::AudioAndHud;
        menu.selected_audio_hud_row = super::AUDIO_HUD_ROW_CALLOUTD;
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert!((menu.pacenote_lead_s - 0.55).abs() < 1e-5);
        // Reload profiles from disk and verify Audio/HUD CALLOUTD persisted `0.55`!
        let reloaded_profs = super::DriverProfile::discover_profiles(&tmp, &tmp);
        let saved_lead = reloaded_profs
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(&active_name))
            .unwrap()
            .pacenote_lead_s;
        assert!(
            (saved_lead - 0.55).abs() < 1e-4,
            "A6-O4-4: Audio/HUD CALLOUTD must persist pacenote_lead_s to active profile (got {saved_lead})"
        );
        // Reset Defaults on Audio/HUD must also persist DEFAULT_CALLOUT_LEAD_S to active profile!
        let _ = menu.handle_key(KeyCode::KeyR, false);
        let reloaded_after_reset = super::DriverProfile::discover_profiles(&tmp, &tmp);
        let reset_lead = reloaded_after_reset
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(&active_name))
            .unwrap()
            .pacenote_lead_s;
        assert!(
            (reset_lead - rbr_gameplay::DEFAULT_CALLOUT_LEAD_S).abs() < 1e-4,
            "A6-O4-4: Audio/HUD Reset Defaults must persist DEFAULT_CALLOUT_LEAD_S to active profile"
        );

        // 4. `A6-O4-12`: Switching profile on Row 13 persists `[PROFILE] active_profile` to
        //    `controls.ini` and restores that profile on restart!
        menu.controls_sub_page = super::ControlsSubPage::GeneralAndKeys;
        menu.selected_control_row = 13;
        let before_name = menu.active_profile().unwrap().name.clone();
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        let after_name = menu.active_profile().unwrap().name.clone();
        assert_ne!(before_name, after_name, "precondition: switched to second profile");
        let fresh_menu = LauncherMenu::new(&tmp, tmp.clone(), None, None, "dry", true, true);
        assert_eq!(
            fresh_menu.active_profile().unwrap().name,
            after_name,
            "A6-O4-12: active career profile must survive restart via controls.ini [PROFILE]"
        );

        // 5. `A4-O4-5-REV`: `submit_finish_for_context_with_meta(..., None, ...)` in `RallySchool`
        //    mode must award Gold on untimed `B1` (`0.0` thresholds) and Fail (`None`) on timed `B2`
        //    when `total_time_s` falls in `(silver_time_s, bronze_time_s]` (never awarding Bronze).
        let mut school_menu = LauncherMenu::new(&tmp, tmp.clone(), None, None, "dry", true, true);
        school_menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: 0 }; // B1 (untimed)
        let _ = school_menu.submit_finish_for_context_with_meta(
            "Maps/track-41_O",
            35.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
            None,
            None,
        );
        let b1_out = school_menu
            .last_school_pass_outcome
            .as_ref()
            .expect("B1 pass outcome");
        assert_eq!(
            b1_out.new_medal,
            rbr_gameplay::SchoolMedal::Gold,
            "A4-O4-5-REV: untimed B1 with school_trigger_result=None must award Gold"
        );
        assert_eq!(
            b1_out.unlocked_lesson_idx,
            Some(1),
            "A4-O4-5-REV: passing untimed B1 for the first time must unlock lesson 1 (B2)"
        );
        school_menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: 1 }; // B2 (timed: gold 70, silver 90, bronze 105)
        let b2_silver = school_menu.school.lessons[1].silver_time_s;
        let b2_bronze = school_menu.school.lessons[1].bronze_time_s;
        let b2_mid = 0.5 * (b2_silver + b2_bronze);
        assert!(b2_mid > b2_silver && b2_mid < b2_bronze);
        let _ = school_menu.submit_finish_for_context_with_meta(
            "Maps/track-41_O",
            b2_mid,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
            None,
            None,
        );
        assert_eq!(
            school_menu
                .last_school_pass_outcome
                .as_ref()
                .expect("B2 outcome")
                .new_medal,
            rbr_gameplay::SchoolMedal::None,
            "A4-O4-5-REV: timed B2 in (t1, t2] with school_trigger_result=None must Fail (None), not award Bronze"
        );
        let b2_note = school_menu
            .last_finish_note
            .as_deref()
            .expect("B2 fail banner");
        assert!(
            b2_note.contains(&super::format_stage_time(b2_silver))
                && !b2_note.contains(&super::format_stage_time(b2_bronze)),
            "Rally School failure banner must cite passing silver_time_s target (not bronze_time_s): {b2_note}"
        );
        school_menu.active_tab = MenuTab::School;
        school_menu.selected_lesson = 0; // B1 untimed
        let b1_panel = school_menu.build_school_panel();
        assert!(
            b1_panel
                .right_lines
                .iter()
                .any(|l| l.left.contains("UNTIMED EXERCISE")),
            "Untimed B1 school detail card must display UNTIMED EXERCISE: {:?}",
            b1_panel.right_lines
        );
        school_menu.selected_lesson = 1; // B2 timed
        let b2_panel = school_menu.build_school_panel();
        let b2_targets_line = b2_panel
            .right_lines
            .iter()
            .find(|l| l.left.starts_with("G "))
            .expect("B2 timed target detail line");
        assert!(
            b2_targets_line.left.contains(&super::format_stage_time(b2_silver))
                && !b2_targets_line.left.contains("B "),
            "Timed B2 school detail card must show G/S targets without misleading B time: {:?}",
            b2_targets_line.left
        );
        let b2_res = rbr_gameplay::StageResult {
            raw_time_s: b2_mid,
            penalties_s: 0.0,
            total_time_s: b2_mid,
            split1_s: None,
            split2_s: None,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            max_speed_kmh: 95.0,
            retired_reason: None,
        };
        let b2_results =
            school_menu.build_post_stage_results(&b2_res, "Maps/track-41_O", "School B2", None);
        assert!(
            b2_results
                .standings_rows
                .iter()
                .all(|(k, _, _)| !k.to_ascii_uppercase().contains("BRONZE")),
            "Rally School results must omit misleading BRONZE MEDAL TARGET time row: {:?}",
            b2_results.standings_rows
        );
        // `A6-R4b-1` & `A6-R4b-2`: untimed lesson (`B1`, `gold = 0, silver = 0`) failed with
        // `SchoolMedal::None` omits `(TARGET ...)` from `fail_banner` AND omits GOLD/SILVER time
        // target rows from `build_post_stage_results`.
        school_menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: 0 };
        let _ = school_menu.submit_finish_for_context_with_meta(
            "Maps/track-41_O",
            35.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            Some(Ok(rbr_gameplay::SchoolMedal::None)),
            None,
            None,
        );
        assert_eq!(
            school_menu.last_finish_note.as_deref(),
            Some("SCHOOL B1: TRY AGAIN"),
            "A6-R4b-1: untimed B1 fail_banner must omit (TARGET 00:00.00)"
        );
        let b1_results =
            school_menu.build_post_stage_results(&b2_res, "Maps/track-41_O", "School B1", None);
        assert!(
            b1_results.standings_rows.iter().all(|(k, _, _)| {
                let u = k.to_ascii_uppercase();
                !u.contains("GOLD") && !u.contains("SILVER") && !u.contains("BRONZE")
            }),
            "A6-R4b-2: untimed B1 post-stage results must omit GOLD/SILVER/BRONZE target time rows: {:?}",
            b1_results.standings_rows
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
