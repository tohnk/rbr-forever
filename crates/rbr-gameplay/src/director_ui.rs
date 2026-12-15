//! 1:1 pure-Rust reimplementation of `DirectorsCut.dll` v1.0.0 UI Menus (`MenuSystem` /
//! `DCOverlayMenus`), 3-group `HotkeyManager` (KeyUp trigger + 500 ms / 50 ms repeat + focus-loss
//! release), 10-page `DCTutorial`, `DCPages` Help & Shortcuts, and `DcOverlaySnapshot` for
//! `rbr-render`.
//!
//! Provenance: directorscut_dll:0x10004140, directorscut_dll:0x10035a60, directorscut_dll:0x1004ee50, directorscut_dll:0x1004f090, directorscut_dll:0x1004f140, directorscut_dll:0x1004f340, directorscut_dll:0x1004f430, directorscut_dll:0x1004f5b0, directorscut_dll:0x10054e70, directorscut_dll:0x100554d0, directorscut_dll:0x10055f30, directorscut_dll:0x100570c0, directorscut_dll:0x10078c70, directorscut_dll:0x100793b0, directorscut_dll:0x1007bc30, directorscut_dll:0x10083410, directorscut_dll:0x10087060, directorscut_dll:0x10087960, directorscut_dll:0x1008e010

use std::collections::BTreeMap;

use rbr_formats::directorscut::{
    DC_PLUGIN_VERSION, DC_SAVED_VIEW_SLOTS, DcFreecamType, DcHotkeyAction, DcPaths,
    substitute_hotkey_placeholders,
};

use crate::director::{
    Dc360Mode, DcAmbientSound, DcAutoFovMode, DcCameraId, DcCarSample, DcChaseMode, DcCore,
    DcDebugTelemetry, DcFrameContext, DcFreecamInput, DcRoadsideMode, DcRunMode, DcShakeMode,
    DcSmoothLevel,
};
use crate::driveline::DrivelineTrack;

/// Retail hold-to-repeat initial delay (`500 ms` = `0x1f4` at `0x10035a60`).
pub const DC_REPEAT_INITIAL_DELAY_S: f32 = 0.50;
/// Retail hold-to-repeat cadence (`50 ms` = `0x32` at `0x10035a60`).
pub const DC_REPEAT_INTERVAL_S: f32 = 0.05;

/// Fixed Win32 Virtual-Key constants used by `DirectorsCut.dll` (`0x10035a60`).
pub mod dc_vk {
    pub const BACK: u32 = 0x08;
    pub const TAB: u32 = 0x09;
    pub const RETURN: u32 = 0x0D;
    pub const SHIFT: u32 = 0x10;
    pub const CTRL: u32 = 0x11;
    pub const ALT: u32 = 0x12;
    pub const SPACE: u32 = 0x20;
    pub const LEFT: u32 = 0x25;
    pub const UP: u32 = 0x26;
    pub const RIGHT: u32 = 0x27;
    pub const DOWN: u32 = 0x28;
    pub const F1: u32 = 0x70;
    pub const F2: u32 = 0x71;
    pub const F3: u32 = 0x72;
    pub const F7: u32 = 0x76;
    pub const F8: u32 = 0x77;
    pub const F9: u32 = 0x78;
    pub const F10: u32 = 0x79;
    pub const F11: u32 = 0x7A;
    pub const F12: u32 = 0x7B;
}

/// Active input group (`0 = Normal/Replay`, `1 = Tutorial`, `2 = FrontEnd Plugins->DC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcInputGroup {
    Normal = 0,
    Tutorial = 1,
    FrontEndMemorial = 2,
}

/// All 23 submenus (`MenuTypes[0..22]`, `0x10055f30`) plus the 9 camera root menus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcMenuId {
    CameraRoot(DcCameraId),
    TransitionAdvanced, // 0
    GeneralSettings,    // 1
    ShakeSettings,      // 2
    FramingSettings,    // 3
    Effects,            // 4
    PidTuning,          // 5
    FreecamAdvanced,    // 6
    FreecamAdjustments, // 7
    PluginMenu,         // 8
    FovSettings,        // 9
    RecorderAdvanced,   // 10
    FreecamLegacy,      // 11
    FreecamXbox,        // 12
    FreecamEsdf,        // 13
    MouseSettings,      // 14
    LoadSaveViews,      // 15
    Sounds,             // 16
    RoadsideAdvanced,   // 17
    Smoothing,          // 18
    CarOffsets,         // 19
    HeadPosition,       // 20
    DroneEffect,        // 21
    ChaseSmoothing,     // 22
}

impl DcMenuId {
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::CameraRoot(c) => c.name(),
            Self::TransitionAdvanced => "Transition Advanced",
            Self::GeneralSettings => "General Settings",
            Self::ShakeSettings => "Shake Settings",
            Self::FramingSettings => "Framing Settings",
            Self::Effects => "Effects",
            Self::PidTuning => "PID Tuning",
            Self::FreecamAdvanced => "Freecam Advanced",
            Self::FreecamAdjustments => "Freecam Adjustments",
            Self::PluginMenu => "General Settings",
            Self::FovSettings => "FOV Settings",
            Self::RecorderAdvanced => "Recorder Advanced",
            Self::FreecamLegacy => "Freecam Legacy",
            Self::FreecamXbox => "Freecam XBOX",
            Self::FreecamEsdf => "Freecam ESDF",
            Self::MouseSettings => "Mouse Settings",
            Self::LoadSaveViews => "Load/Save Views",
            Self::Sounds => "Sounds",
            Self::RoadsideAdvanced => "Roadside Advanced",
            Self::Smoothing => "Smoothing",
            Self::CarOffsets => "Car Offsets",
            Self::HeadPosition => "Head Position",
            Self::DroneEffect => "Drone Effect",
            Self::ChaseSmoothing => "Chase Smoothing",
        }
    }
}

/// Action identifier bound to each row of a `DirectorsCut` menu (`0x100570c0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DcMenuItemKind {
    CameraSelect,
    FovDeg,
    NearM,
    ShowCompass,
    CarModelInternals,
    ToggleHelp,
    OpenSubmenu(DcMenuId),
    Back,
    ReadOnlyVersion,
    // Plugin submenu
    SaveSettings,
    RestoreDefaults,
    DefaultChaseFov,
    LogKeyPress,
    ShowTutorial,
    // Freecam
    FreecamType,
    FreecamMode,
    FreecamRememberLastPos,
    MouseSens,
    MouseRotSpeedSens,
    MouseRotPrec,
    MouseFovSens,
    MouseFovPrec,
    MouseInvertPitchRot,
    MouseInvertPitchPan,
    EsdfSensFb,
    EsdfSensLr,
    EsdfSensUd,
    EsdfMaxLr,
    EsdfMaxUd,
    EsdfLrFly,
    EsdfUdFly,
    LegacyWheelSlow,
    LegacyWheelFast,
    XboxDeviceId,
    XboxMenuNav,
    XboxDeadzone,
    XboxSpeedSens,
    XboxFovSens,
    XboxMaxRotFly,
    XboxRotAccFly,
    XboxPitchFly,
    // Save/Load views
    SelectViewSlot,
    LoadView,
    SaveView,
    MoveToCar,
    MoveAheadCar,
    MoveAheadDist,
    // Roadside / AutoStage
    RoadsideMode,
    RoadsideRememberLastPos,
    AutoStageInterval,
    AutoStageSideOffset,
    AutoStageReposition,
    CarOffsetX,
    CarOffsetY,
    CarOffsetZ,
    // 360 View
    Cam360Radius,
    Cam360Height,
    Cam360Duration,
    Cam360PivotMode,
    Cam360SetPivot,
    // Chase
    ChaseMode,
    ChaseDelay,
    ChaseHeight,
    ChaseSideslip,
    // Transition
    TransDuration,
    TransSetStart,
    TransSetEnd,
    TransShowStart,
    TransShowEnd,
    TransActivePos,
    TransActiveRot,
    TransActiveFov,
    TransLookAtCar,
    TransExtrapolate,
    // Onboard
    OnboardSetView,
    DimishSideslip,
    DimishPitch,
    DimishRoll,
    // Head
    HeadMoveLr,
    HeadMoveBf,
    HeadMoveDu,
    HeadLookAhead,
    // Recorder + Drone
    RecStartStop,
    RecReRecordRotFov,
    RecLookAtCar,
    RecUseRecordedFov,
    RecStartDistReadOnly,
    RecEndDistReadOnly,
    SmoothRot,
    SmoothPos,
    SmoothFov,
    DroneEnable,
    DroneRollSens,
    DroneRollPrec,
    DroneMaxRollDeg,
    DronePitchDeg,
    // AutoFOV
    AutoFovMode,
    AutoFovRange,
    AutoFovMin,
    AutoFovMax,
    // Framing
    FramePitchDeg,
    FrameRollDeg,
    FrameYawDeg,
    FramePosX,
    FramePosY,
    FramePosZ,
    // Shake
    ShakeEnable,
    ShakeMagnDeg,
    ShakeFreqHz,
    ShakeMode,
    ShakeCarDistThres,
    // Sounds
    CarSoundInternals,
    AmbientPlayStop,
    AmbientSelect,
    // PID Tuning (12 items: RotX/RotZ/PosX/PosY x Kp/Kd/Amax)
    PidParam(u8),
}

#[derive(Debug, Clone)]
pub struct DcMenuRowSpec {
    pub kind: DcMenuItemKind,
    pub label: String,
    pub value: String,
    pub tooltip: String,
    pub enabled: bool,
}

#[derive(Debug, Clone, Default)]
struct HeldKeyState {
    pressed: bool,
    held_s: f32,
    next_repeat_s: f32,
}

/// Retail KeyUp-firing + 500ms/50ms hold-repeat + focus-loss release manager (`0x1004ee50..0x1004fac0`).
#[derive(Debug, Clone, Default)]
pub struct DcHotkeyManager {
    held: BTreeMap<u32, HeldKeyState>,
    pub ctrl_held: bool,
    pub shift_held: bool,
    pub alt_held: bool,
    pub logged_actions: Vec<String>,
}

impl DcHotkeyManager {
    pub fn on_key_down(&mut self, vk: u32) {
        match vk {
            dc_vk::CTRL => self.ctrl_held = true,
            dc_vk::SHIFT => self.shift_held = true,
            dc_vk::ALT => self.alt_held = true,
            _ => {}
        }
        let entry = self.held.entry(vk).or_default();
        if !entry.pressed {
            entry.pressed = true;
            entry.held_s = 0.0;
            entry.next_repeat_s = DC_REPEAT_INITIAL_DELAY_S;
        }
    }

    /// Processes KeyUp and returns whether the key was previously held (`0x1004f340`).
    pub fn on_key_up(&mut self, vk: u32) -> bool {
        match vk {
            dc_vk::CTRL => self.ctrl_held = false,
            dc_vk::SHIFT => self.shift_held = false,
            dc_vk::ALT => self.alt_held = false,
            _ => {}
        }
        if let Some(st) = self.held.get_mut(&vk)
            && st.pressed
        {
            st.pressed = false;
            st.held_s = 0.0;
            return true;
        }
        false
    }

    #[must_use]
    pub fn is_key_down(&self, vk: u32) -> bool {
        self.held.get(&vk).is_some_and(|s| s.pressed)
    }

    /// Releases all held keys on window focus loss (`WM_ACTIVATE WA_INACTIVE` `0x1004f467`).
    pub fn release_all_keys(&mut self) {
        for st in self.held.values_mut() {
            st.pressed = false;
            st.held_s = 0.0;
        }
        self.ctrl_held = false;
        self.shift_held = false;
        self.alt_held = false;
    }

    /// Advances hold timers and returns any `LEFT`/`RIGHT` repeat pulses (`500 ms` initial, `50 ms` cadence).
    pub fn tick_repeats(&mut self, dt_s: f32) -> Vec<i32> {
        let mut pulses = Vec::new();
        let dt = if dt_s.is_finite() { dt_s.max(0.0) } else { 0.0 };
        for (vk, dir) in [(dc_vk::LEFT, -1), (dc_vk::RIGHT, 1)] {
            if let Some(st) = self.held.get_mut(&vk)
                && st.pressed
            {
                st.held_s += dt;
                while st.held_s >= st.next_repeat_s {
                    pulses.push(dir);
                    st.next_repeat_s += DC_REPEAT_INTERVAL_S;
                }
            }
        }
        pulses
    }

    pub fn record_log_if_enabled(&mut self, enabled: bool, vk: u32) {
        if enabled {
            self.logged_actions
                .push(format!("Action on Key {vk} press triggered!"));
            if self.logged_actions.len() > 64 {
                self.logged_actions.remove(0);
            }
        }
    }
}

/// Interactive 10-page `DCTutorial` controller (`0x10087060`, `0x10087960`, `0x1008e010`).
#[derive(Debug, Clone)]
pub struct DcTutorialState {
    pub active: bool,
    pub page_idx: usize,
    pub example_selected: usize,
    pub example_value: f32,
    pub example_toggle: bool,
    pub example_action_message_shown: bool,
}

impl Default for DcTutorialState {
    fn default() -> Self {
        Self {
            active: false,
            page_idx: 0,
            example_selected: 0,
            example_value: 50.0,
            example_toggle: true,
            example_action_message_shown: false,
        }
    }
}

pub const DC_TUTORIAL_PAGE_COUNT: usize = 10;

impl DcTutorialState {
    pub fn start(&mut self) {
        self.active = true;
        self.page_idx = 0;
        self.example_selected = 0;
        self.example_action_message_shown = false;
    }

    /// Advances tutorial page (`SPACE`, `0x1008e010`); returns `true` when tutorial finishes.
    pub fn advance(&mut self) -> bool {
        if !self.active {
            return false;
        }
        if self.page_idx + 1 >= DC_TUTORIAL_PAGE_COUNT {
            self.active = false;
            self.page_idx = 0;
            true
        } else {
            self.page_idx += 1;
            false
        }
    }

    pub fn nav_up(&mut self) {
        self.example_selected = self.example_selected.saturating_sub(1);
    }

    pub fn nav_down(&mut self) {
        self.example_selected = (self.example_selected + 1).min(2);
    }

    pub fn adjust_example(&mut self, dir: i32) {
        match self.example_selected {
            0 => self.example_value = (self.example_value + dir as f32 * 5.0).clamp(0.0, 100.0),
            1 => self.example_toggle = !self.example_toggle,
            _ => {}
        }
    }

    pub fn activate_example(&mut self) {
        match self.example_selected {
            1 => self.example_toggle = !self.example_toggle,
            2 => self.example_action_message_shown = !self.example_action_message_shown,
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// Render-Ready Overlay Snapshot (`rbr-render::hud_directorscut`)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
pub struct DcRenderMenuRow {
    pub label: String,
    pub value: String,
    pub enabled: bool,
    pub selected: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcRenderMenuPanel {
    pub title: String,
    pub rows: Vec<DcRenderMenuRow>,
    pub tooltip: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcRenderHelpPanel {
    pub title: String,
    pub lines: Vec<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DcRenderTutorialPanel {
    pub page_idx: usize,
    pub page_count: usize,
    pub title: String,
    pub body: String,
    pub show_pacenote_illustration: bool,
    pub show_compass_example: bool,
    pub show_fov_near_example: bool,
    pub example_menu: Option<DcRenderMenuPanel>,
    pub example_action_note: Option<String>,
}

/// Complete per-frame UI snapshot consumed by `rbr-render` (zero game-logic dependencies in renderer).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DcOverlaySnapshot {
    pub active: bool,
    pub menu_background_opacity: u8,
    pub mode_badge: Option<DcRunMode>,
    pub main_menu: Option<DcRenderMenuPanel>,
    pub shortcuts_footer: Vec<(String, String)>,
    pub fov_near_hud: Option<(f32, f32)>,
    pub compass: Option<(f32, f32)>, // (angle_deg, distance_m)
    pub toast: Option<String>,
    pub debug_data: Option<DcDebugTelemetry>,
    pub help_or_hotkeys: Option<DcRenderHelpPanel>,
    pub tutorial: Option<DcRenderTutorialPanel>,
    pub frontend_plugin_backdrop: bool,
    pub memorial_scene_zero_overlay: bool,
}

/// Top-level unified controller combining [`DcCore`], [`DcHotkeyManager`], menu stack, and [`DcTutorialState`].
#[derive(Debug, Clone)]
pub struct DcController {
    pub core: DcCore,
    pub hotkeys_mgr: DcHotkeyManager,
    pub tutorial: DcTutorialState,
    menu_stack: Vec<(DcMenuId, usize)>,
}

impl DcController {
    #[must_use]
    pub fn new(paths: DcPaths) -> Self {
        let core = DcCore::new(paths);
        let root = DcMenuId::CameraRoot(core.active_cam);
        Self {
            core,
            hotkeys_mgr: DcHotkeyManager::default(),
            tutorial: DcTutorialState::default(),
            menu_stack: vec![(root, 0)],
        }
    }

    fn sync_root_menu(&mut self) {
        let root = DcMenuId::CameraRoot(self.core.active_cam);
        if self.menu_stack.is_empty()
            || matches!(self.menu_stack[0].0, DcMenuId::CameraRoot(c) if c != self.core.active_cam)
        {
            self.menu_stack.clear();
            self.menu_stack.push((root, 0));
        }
    }

    #[must_use]
    pub fn active_menu_id(&self) -> DcMenuId {
        self.menu_stack
            .last()
            .map_or(DcMenuId::CameraRoot(self.core.active_cam), |&(id, _)| id)
    }

    #[must_use]
    pub fn active_menu_selected(&self) -> usize {
        self.menu_stack.last().map_or(0, |&(_, sel)| sel)
    }

    #[must_use]
    pub fn current_input_group(&self, in_frontend_dc_page: bool) -> DcInputGroup {
        if self.tutorial.active {
            DcInputGroup::Tutorial
        } else if in_frontend_dc_page {
            DcInputGroup::FrontEndMemorial
        } else {
            DcInputGroup::Normal
        }
    }

    /// Releases all held keys on focus loss (`WM_ACTIVATE WA_INACTIVE`).
    pub fn on_focus_lost(&mut self) {
        self.hotkeys_mgr.release_all_keys();
    }

    /// Processes a Win32 VK KeyDown event; returns `true` if `DirectorsCut` consumed it.
    pub fn on_key_down(&mut self, vk: u32, in_frontend_dc_page: bool, is_replay: bool) -> bool {
        // Retail `DirectorsCut.dll!0x10019570..0x10019590` (`A4-O1-6`): when plugin `isEnabled == 0`,
        // DC installs no keyboard/mouse hooks and consumes zero input.
        if !self.core.config.is_enabled {
            return false;
        }
        self.hotkeys_mgr.on_key_down(vk);
        self.should_intercept_vk(vk, in_frontend_dc_page, is_replay)
    }

    /// Processes a Win32 VK KeyUp event (retail `0x1004f340` fires actions on KeyUp); returns `true`
    /// if `DirectorsCut` consumed the key.
    pub fn on_key_up(
        &mut self,
        vk: u32,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        stage_id: u32,
        is_replay: bool,
        in_frontend_dc_page: bool,
    ) -> bool {
        if !self.core.config.is_enabled {
            self.hotkeys_mgr.release_all_keys();
            return false;
        }
        let was_down = self.hotkeys_mgr.on_key_up(vk);
        if !was_down {
            return false;
        }
        let ctrl = self.hotkeys_mgr.ctrl_held;
        let shift = self.hotkeys_mgr.shift_held;
        let alt = self.hotkeys_mgr.alt_held;

        let group = self.current_input_group(in_frontend_dc_page);
        match group {
            DcInputGroup::Tutorial => {
                let consumed = if !ctrl && !shift && !alt {
                    match vk {
                        dc_vk::SPACE => {
                            if self.tutorial.advance() {
                                self.core.config.skip_tutorial = true;
                                self.core.save_config();
                                // Exact `0x1008e045`: completing page 10 activates DC camera (`delta = 0`).
                                if is_replay && !self.core.active {
                                    self.core.change_camera_delta(0, car, driveline, is_replay);
                                    self.sync_root_menu();
                                }
                            }
                            true
                        }
                        dc_vk::UP => {
                            self.tutorial.nav_up();
                            true
                        }
                        dc_vk::DOWN => {
                            self.tutorial.nav_down();
                            true
                        }
                        dc_vk::LEFT => {
                            self.tutorial.adjust_example(-1);
                            true
                        }
                        dc_vk::RIGHT => {
                            self.tutorial.adjust_example(1);
                            true
                        }
                        dc_vk::RETURN => {
                            self.tutorial.activate_example();
                            true
                        }
                        dc_vk::BACK => {
                            self.tutorial.active = false;
                            true
                        }
                        _ => false,
                    }
                } else {
                    false
                };
                if consumed {
                    self.hotkeys_mgr
                        .record_log_if_enabled(self.core.config.log_key_press_action, vk);
                }
                return consumed;
            }
            DcInputGroup::FrontEndMemorial => {
                let consumed = if !ctrl && !shift && !alt {
                    match vk {
                        dc_vk::F9 => {
                            self.core.toggle_memorial();
                            true
                        }
                        dc_vk::TAB if self.core.memorial_active => {
                            self.core.cycle_memorial_scene();
                            true
                        }
                        dc_vk::F7 if self.core.memorial_active => true,
                        _ => false,
                    }
                } else {
                    false
                };
                if consumed {
                    self.hotkeys_mgr
                        .record_log_if_enabled(self.core.config.log_key_press_action, vk);
                }
                return consumed;
            }
            DcInputGroup::Normal => {}
        }

        // 1. Check Group 0 fixed menu navigation keys when DC Menu is open (`0x1004f267` logs all triggers)
        if self.core.active && self.core.show_main_menu && !ctrl && !shift && !alt {
            let nav_handled = match vk {
                dc_vk::UP => {
                    self.menu_move_selection(-1);
                    true
                }
                dc_vk::DOWN => {
                    self.menu_move_selection(1);
                    true
                }
                dc_vk::LEFT => {
                    self.menu_adjust_selected(-1, car, driveline, is_replay);
                    true
                }
                dc_vk::RIGHT => {
                    self.menu_adjust_selected(1, car, driveline, is_replay);
                    true
                }
                dc_vk::RETURN => {
                    self.menu_activate_selected(car, driveline, is_replay);
                    true
                }
                dc_vk::BACK => {
                    self.menu_go_back();
                    true
                }
                _ => false,
            };
            if nav_handled {
                self.hotkeys_mgr
                    .record_log_if_enabled(self.core.config.log_key_press_action, vk);
                return true;
            }
        }

        // 2. Check all 19 triggered actions in `hotkeys.dc.toml` (`0x10035a60`, exact shift/ctrl/alt match `0x1004f140`)
        let mut matched = None;
        for action in DcHotkeyAction::ALL {
            if action.is_continuous_key() {
                continue;
            }
            let b = self.core.hotkeys.get(action);
            if b.vk_code == vk && b.ctrl == ctrl && b.shift == shift && b.alt == alt {
                matched = Some(action);
                break;
            }
        }
        let Some(action) = matched else {
            return false;
        };

        let handled = match action {
            DcHotkeyAction::ToggleFreecam => {
                self.core.toggle_freecam(stage_id, car, driveline, is_replay);
                self.sync_root_menu();
                true
            }
            DcHotkeyAction::ToggleFreecamMode => self.core.toggle_freecam_mode(),
            DcHotkeyAction::RunDbgFunction => self.core.active,
            DcHotkeyAction::ChangeCamNext => {
                if is_replay {
                    if !self.core.config.skip_tutorial && !self.tutorial.active {
                        self.tutorial.start();
                    } else {
                        self.core.change_camera_delta(1, car, driveline, is_replay);
                        self.sync_root_menu();
                    }
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ChangeCamPrevious => {
                if is_replay {
                    if !self.core.config.skip_tutorial && !self.tutorial.active {
                        self.tutorial.start();
                    } else {
                        self.core.change_camera_delta(-1, car, driveline, is_replay);
                        self.sync_root_menu();
                    }
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::SetCamMode => {
                if self.core.active {
                    let next = !self.core.is_action_mode;
                    self.core.set_cam_mode(next, car);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::MoveToCar => {
                if self.core.active && self.core.run_mode() == DcRunMode::Setup {
                    self.core.move_to_car(0, car, driveline);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::MoveToCarLookOnly => {
                if self.core.active && self.core.run_mode() == DcRunMode::Setup {
                    self.core.move_to_car(1, car, driveline);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::MoveToCarMoveAhead => {
                if self.core.active && self.core.run_mode() == DcRunMode::Setup {
                    self.core.move_to_car(2, car, driveline);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::CamSpecialA1 => {
                if self.core.active {
                    self.core.cam_special_a(0, car, driveline);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::CamSpecialB1 => {
                if self.core.active {
                    self.core.cam_special_b(0);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::CamSpecialA2 => {
                if self.core.active {
                    self.core.cam_special_a(1, car, driveline);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::CamSpecialB2 => {
                if self.core.active {
                    self.core.cam_special_b(1);
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowHelp => {
                // Retail `0x10043650`: aborts when `g_GameMode == 1` (Driving); Replay-only
                // (works even when DC is inactive), mutually exclusive with Hotkeys.
                if is_replay {
                    self.core.show_help = !self.core.show_help;
                    if self.core.show_help {
                        self.core.show_hotkeys = false;
                    }
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowMainMenu => {
                if is_replay && !self.core.config.skip_tutorial && !self.tutorial.active {
                    self.tutorial.start();
                    true
                } else if self.core.active {
                    self.core.show_main_menu = !self.core.show_main_menu;
                    self.sync_root_menu();
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowDbgMenu => {
                if is_replay && !self.core.config.skip_tutorial && !self.tutorial.active {
                    self.tutorial.start();
                    true
                } else if self.core.active {
                    self.core.show_debug_data = !self.core.show_debug_data;
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowCompass => {
                // Retail `0x100434b8`: aborts when `g_GameMode == 1` (Driving); Replay-only.
                if is_replay && self.core.active && self.core.run_mode() == DcRunMode::Setup {
                    self.core.show_compass = !self.core.show_compass;
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowHotkeys => {
                // Retail `0x100435d0`: aborts when `g_GameMode == 1` (Driving); Replay-only.
                if is_replay {
                    self.core.show_hotkeys = !self.core.show_hotkeys;
                    if self.core.show_hotkeys {
                        self.core.show_help = false;
                    }
                    true
                } else {
                    false
                }
            }
            DcHotkeyAction::ToggleShowCenterCross => {
                // Dead stub in shipped v1.0.0 (`0x10043460`), consume only when DC active.
                self.core.active
            }
            _ => false,
        };
        if handled {
            self.hotkeys_mgr
                .record_log_if_enabled(self.core.config.log_key_press_action, vk);
        }
        handled
    }

    /// Read-only query reporting whether `DirectorsCut` currently claims `vk` with the
    /// active modifier state (used by `rbr-viewer` to avoid preempting DC hotkeys like `F7`/`F8`).
    #[must_use]
    pub fn wants_vk_now(&self, vk: u32, in_frontend_dc_page: bool, is_replay: bool) -> bool {
        self.should_intercept_vk(vk, in_frontend_dc_page, is_replay)
    }

    fn should_intercept_vk(&self, vk: u32, in_frontend_dc_page: bool, is_replay: bool) -> bool {
        if !self.core.config.is_enabled {
            return false;
        }
        let no_mods = !self.hotkeys_mgr.ctrl_held
            && !self.hotkeys_mgr.shift_held
            && !self.hotkeys_mgr.alt_held;
        if self.tutorial.active {
            return no_mods
                && matches!(
                    vk,
                    dc_vk::SPACE
                        | dc_vk::UP
                        | dc_vk::DOWN
                        | dc_vk::LEFT
                        | dc_vk::RIGHT
                        | dc_vk::RETURN
                        | dc_vk::BACK
                );
        }
        if in_frontend_dc_page {
            return no_mods
                && (vk == dc_vk::F9
                    || (self.core.memorial_active && (vk == dc_vk::TAB || vk == dc_vk::F7)));
        }
        if self.core.active
            && self.core.show_main_menu
            && no_mods
            && matches!(
                vk,
                dc_vk::UP | dc_vk::DOWN | dc_vk::LEFT | dc_vk::RIGHT | dc_vk::RETURN | dc_vk::BACK
            )
        {
            return true;
        }
        if self.core.active {
            for action in DcHotkeyAction::ALL {
                // Retail `0x100434b8` (`ToggleShowCompass`), `0x100435d5` (`ToggleShowHotkeys`),
                // `0x10043658` (`ToggleShowHelp`), and `0x1001b359` (`ChangeCamNext`/`Previous`)
                // abort in Driving (`!is_replay`).
                if !is_replay
                    && matches!(
                        action,
                        DcHotkeyAction::ToggleShowHelp
                            | DcHotkeyAction::ToggleShowHotkeys
                            | DcHotkeyAction::ToggleShowCompass
                            | DcHotkeyAction::ChangeCamNext
                            | DcHotkeyAction::ChangeCamPrevious
                    )
                {
                    continue;
                }
                let b = self.core.hotkeys.get(action);
                if b.vk_code == vk
                    && (action.is_continuous_key()
                        || (b.ctrl == self.hotkeys_mgr.ctrl_held
                            && b.shift == self.hotkeys_mgr.shift_held
                            && b.alt == self.hotkeys_mgr.alt_held))
                {
                    return true;
                }
            }
        } else if is_replay {
            // Replay inactive DC entry triggers: TAB / Shift+TAB / F9 / F1 / F2 (+ H / Ctrl+H before tutorial completed)
            for action in [
                DcHotkeyAction::ToggleFreecam,
                DcHotkeyAction::ChangeCamNext,
                DcHotkeyAction::ChangeCamPrevious,
                DcHotkeyAction::ToggleShowHelp,
                DcHotkeyAction::ToggleShowHotkeys,
            ] {
                let b = self.core.hotkeys.get(action);
                if b.vk_code == vk
                    && b.ctrl == self.hotkeys_mgr.ctrl_held
                    && b.shift == self.hotkeys_mgr.shift_held
                    && b.alt == self.hotkeys_mgr.alt_held
                {
                    return true;
                }
            }
            if !self.core.config.skip_tutorial {
                for action in [
                    DcHotkeyAction::ToggleShowMainMenu,
                    DcHotkeyAction::ToggleShowDbgMenu,
                ] {
                    let b = self.core.hotkeys.get(action);
                    if b.vk_code == vk
                        && b.ctrl == self.hotkeys_mgr.ctrl_held
                        && b.shift == self.hotkeys_mgr.shift_held
                        && b.alt == self.hotkeys_mgr.alt_held
                    {
                        return true;
                    }
                }
            }
        } else {
            // Practice / driving: F9 toggles Freecam (`0x1001ab10`)
            let b = self.core.hotkeys.get(DcHotkeyAction::ToggleFreecam);
            if b.vk_code == vk
                && b.ctrl == self.hotkeys_mgr.ctrl_held
                && b.shift == self.hotkeys_mgr.shift_held
                && b.alt == self.hotkeys_mgr.alt_held
            {
                return true;
            }
        }
        false
    }

    /// Ticks hold-repeat (`500 ms` / `50 ms`) and advances [`DcCore`].
    pub fn tick(
        &mut self,
        ctx: &DcFrameContext,
        mut freecam_input: DcFreecamInput,
        driveline: Option<&DrivelineTrack>,
    ) {
        if !self.core.config.is_enabled {
            self.hotkeys_mgr.release_all_keys();
            self.tutorial.active = false;
            self.core.memorial_active = false;
            self.core.deactivate();
            // `REG-A4-3` (`0x10024cd8..0x10024d37`): clear any residual toast (including the one
            // `deactivate()` pushes) so disabled plugin never freezes a permanent toast overlay.
            self.core.toast = None;
            return;
        }
        // Process hold-to-repeat pulses for Left/Right menu value sliders (`0x1004f5b0`)
        let repeats = self.hotkeys_mgr.tick_repeats(ctx.dt_s);
        for dir in repeats {
            let vk = if dir < 0 { dc_vk::LEFT } else { dc_vk::RIGHT };
            if self.tutorial.active {
                self.tutorial.adjust_example(dir);
                self.hotkeys_mgr
                    .record_log_if_enabled(self.core.config.log_key_press_action, vk);
            } else if self.core.active && self.core.show_main_menu {
                self.menu_adjust_selected(dir, &ctx.car, driveline, ctx.is_replay);
                self.hotkeys_mgr
                    .record_log_if_enabled(self.core.config.log_key_press_action, vk);
            }
        }

        // Populate continuous ESDF & Roll keys directly from `DcHotkeyManager` + `hotkeys.dc.toml`
        let hk = &self.core.hotkeys;
        freecam_input.move_fwd |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveForward).vk_code);
        freecam_input.move_back |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveBackward).vk_code);
        freecam_input.move_left |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveLeft).vk_code);
        freecam_input.move_right |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveRight).vk_code);
        freecam_input.move_up |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveUp).vk_code);
        freecam_input.move_down |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::EsdfMoveDown).vk_code);
        freecam_input.roll_key |= self
            .hotkeys_mgr
            .is_key_down(hk.get(DcHotkeyAction::FreecamRoll).vk_code);
        freecam_input.ctrl_held |= self.hotkeys_mgr.ctrl_held;
        freecam_input.shift_held |= self.hotkeys_mgr.shift_held;

        self.core.tick(ctx, &freecam_input);
        // Retail `0x1008e187`: keep car compass projection live during Tutorial Page 8 even when DC is inactive.
        if self.tutorial.active && !self.core.active && ctx.is_driving_or_replay {
            let car_center = ctx.car.point_center_world(&self.core.car_data);
            self.core
                .pose
                .update_car_projection(car_center, ctx.car.car_mat(), ctx.aspect);
        }
    }

    // --- Menu Navigation & Live Mutation (`0x100570c0`) ---

    fn lang_tip(&self, section: &str, key: &str, fallback: &str) -> String {
        self.core
            .language
            .format_with_hotkeys(section, key, &self.core.hotkeys)
            .unwrap_or_else(|| substitute_hotkey_placeholders(fallback, &self.core.hotkeys))
    }

    /// Builds live row specs for `menu_id` matching `DCOverlayMenus::CreateMainMenu` (`0x100570c0`).
    #[must_use]
    pub fn build_menu_rows(&self, menu_id: DcMenuId) -> Vec<DcMenuRowSpec> {
        let c = &self.core;
        let s = c.settings();
        let row = |kind: DcMenuItemKind, label: &str, value: String, tip: String, enabled: bool| {
            DcMenuRowSpec {
                kind,
                label: label.to_string(),
                value,
                tooltip: tip,
                enabled,
            }
        };
        let cam_row = || {
            let tip_sec = match c.active_cam {
                DcCameraId::Freecam => "freecamMenu",
                DcCameraId::Roadside => "roadsideCamMenu",
                DcCameraId::AutoStage => "autoStageCamMenu",
                DcCameraId::Cam360 => "cam360Menu",
                DcCameraId::Chase => "chaseCamMenu",
                DcCameraId::Onboard => "onboardCamMenu",
                DcCameraId::Helmet => "headCamMenu",
                DcCameraId::Transition => "transitionCamMenu",
                DcCameraId::Recorder => "recorderMenu",
            };
            row(
                DcMenuItemKind::CameraSelect,
                "Camera",
                c.active_cam.name().to_string(),
                self.lang_tip(tip_sec, "general", "Select Directors Cut camera."),
                true,
            )
        };
        let fov_row = || {
            row(
                DcMenuItemKind::FovDeg,
                "FOV [deg]",
                format!("{:.2}", c.pose.fov_deg),
                self.lang_tip("fovMenu", "fovValue", "Adjust horizontal FOV."),
                true,
            )
        };
        let near_row = || {
            row(
                DcMenuItemKind::NearM,
                "Cam Near [m]",
                format!("{:.2}", c.pose.base_near),
                self.lang_tip("nearMenu", "nearValue", "Adjust near clipping plane."),
                true,
            )
        };
        let compass_row = || {
            row(
                DcMenuItemKind::ShowCompass,
                "Show Compass",
                if c.show_compass { "On" } else { "Off" }.to_string(),
                self.lang_tip("general", "showCarCompass", "Displays car compass in Setup mode."),
                true,
            )
        };
        let help_row = || {
            row(
                DcMenuItemKind::ToggleHelp,
                if c.show_help { "Hide Help" } else { "Show Help" },
                String::new(),
                self.lang_tip("general", "showHelp", "Show or hide camera help."),
                true,
            )
        };
        let back_row = || {
            row(
                DcMenuItemKind::Back,
                "Back",
                String::new(),
                self.lang_tip("pluginMenu", "back", "Returns to the previous menu."),
                true,
            )
        };

        match menu_id {
            DcMenuId::CameraRoot(DcCameraId::Freecam) => {
                let type_key = match c.config.freecam_type {
                    DcFreecamType::Legacy => "typeLegacy",
                    DcFreecamType::Esdf => "typeESDF",
                    DcFreecamType::Xbox => "typeXBOX",
                };
                vec![
                    cam_row(),
                    row(
                        DcMenuItemKind::FreecamType,
                        "Type",
                        c.config.freecam_type.label().to_string(),
                        self.lang_tip("freecamMenu", type_key, "Select freecam control type."),
                        true,
                    ),
                    row(
                        DcMenuItemKind::FreecamMode,
                        "Mode",
                        c.config.freecam_mode.label().to_string(),
                        self.lang_tip("freecamMenu", "mode", "Static or Flying mode."),
                        true,
                    ),
                    fov_row(),
                    near_row(),
                    row(
                        DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamAdvanced),
                        "Advanced Settings",
                        ">".to_string(),
                        self.lang_tip("freecamMenu", "showAdvancedSettings", "Advanced freecam settings."),
                        true,
                    ),
                    help_row(),
                    row(
                        DcMenuItemKind::OpenSubmenu(DcMenuId::PluginMenu),
                        "Plugin",
                        ">".to_string(),
                        self.lang_tip("subMenus", "showPluginSubMenu", "Plugin configuration menu."),
                        true,
                    ),
                ]
            }
            DcMenuId::CameraRoot(DcCameraId::Roadside) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::RoadsideMode,
                    "Mode",
                    s.roadside_mode.label().to_string(),
                    self.lang_tip("roadsideCamMenu", "mode", "Roadside camera tracking mode."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FovSettings),
                    "FOV Settings",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showFovSubMenu", "FOV settings."),
                    true,
                ),
                near_row(),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::RoadsideAdvanced),
                    "Advanced Settings",
                    ">".to_string(),
                    self.lang_tip("roadsideCamMenu", "advancedSettings", "Roadside advanced settings."),
                    true,
                ),
                help_row(),
            ],
            DcMenuId::CameraRoot(DcCameraId::AutoStage) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FovSettings),
                    "FOV Settings",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showFovSubMenu", "FOV settings."),
                    true,
                ),
                near_row(),
                row(
                    DcMenuItemKind::AutoStageInterval,
                    "Cam Interval [m]",
                    format!("{:.1}", c.auto_stage.camera_interval_m),
                    self.lang_tip("autoStageCamMenu", "cameraInterval", "Distance between cameras."),
                    true,
                ),
                row(
                    DcMenuItemKind::AutoStageSideOffset,
                    "Side Offset [m]",
                    format!("{:.1}", c.auto_stage.side_offset_m),
                    self.lang_tip("autoStageCamMenu", "sideOffset", "Lateral road offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::CarOffsets),
                    "Car Offsets",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showCarOffsets", "Focal point car offsets."),
                    true,
                ),
                row(
                    DcMenuItemKind::AutoStageReposition,
                    "Reposition Cameras",
                    String::new(),
                    self.lang_tip("autoStageCamMenu", "repositionCameras", "Regenerate stage cameras."),
                    true,
                ),
                help_row(),
            ],
            DcMenuId::CameraRoot(DcCameraId::Cam360) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::Cam360Radius,
                    "Radius [m]",
                    format!("{:.1}", s.cam360_radius_m),
                    self.lang_tip("cam360Menu", "radius", "Orbit radius."),
                    true,
                ),
                row(
                    DcMenuItemKind::Cam360Height,
                    "Height [m]",
                    format!("{:.1}", s.cam360_height_m),
                    self.lang_tip("cam360Menu", "height", "Orbit height."),
                    true,
                ),
                row(
                    DcMenuItemKind::Cam360Duration,
                    "Duration [s]",
                    format!("{:.1}", s.cam360_duration_s),
                    self.lang_tip("cam360Menu", "duration", "Full orbit duration."),
                    true,
                ),
                compass_row(),
                row(
                    DcMenuItemKind::Cam360PivotMode,
                    "Pivot Point",
                    s.cam360_mode.label().to_string(),
                    self.lang_tip("cam360Menu", "mode", "Car or Static pivot."),
                    true,
                ),
                row(
                    DcMenuItemKind::Cam360SetPivot,
                    "Set Pivot Point",
                    String::new(),
                    self.lang_tip("cam360Menu", "setPivotPoint", "Capture static pivot."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Effects),
                    "Effects",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showEffectsSubMenu", "Effects submenu."),
                    true,
                ),
            ],
            DcMenuId::CameraRoot(DcCameraId::Chase) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::ChaseMode,
                    "Mode",
                    s.chase_mode.label().to_string(),
                    self.lang_tip("chaseCamMenu", "mode", "Behind or Ahead."),
                    true,
                ),
                row(
                    DcMenuItemKind::ChaseDelay,
                    "Delay [s]",
                    format!("{:.2}", s.chase_delay_s),
                    self.lang_tip("chaseCamMenu", "delay", "Chase time delay."),
                    true,
                ),
                row(
                    DcMenuItemKind::ChaseHeight,
                    "Height [m]",
                    format!("{:.2}", s.framing_pos.z),
                    self.lang_tip("chaseCamMenu", "height", "Chase mount height."),
                    true,
                ),
                compass_row(),
                row(
                    DcMenuItemKind::ChaseSideslip,
                    "Side Slip [%]",
                    format!("{:.2}", s.chase_sideslip_factor),
                    self.lang_tip("chaseCamMenu", "sideslipFactor", "Sideslip lag sensitivity."),
                    true,
                ),
                fov_row(),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Effects),
                    "Effects",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showEffectsSubMenu", "Effects submenu."),
                    true,
                ),
            ],
            DcMenuId::CameraRoot(DcCameraId::Transition) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::TransDuration,
                    "Duration [s]",
                    format!("{:.2}", s.trans_duration_s),
                    self.lang_tip("transitionCamMenu", "duration", "Transition duration."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransSetStart,
                    "Set Start View",
                    String::new(),
                    self.lang_tip("transitionCamMenu", "setStartView", "Capture start pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransSetEnd,
                    "Set End View",
                    String::new(),
                    self.lang_tip("transitionCamMenu", "setEndView", "Capture end pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransShowStart,
                    "Show Start View",
                    String::new(),
                    self.lang_tip("transitionCamMenu", "showStartView", "Jump to start pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransShowEnd,
                    "Show End View",
                    String::new(),
                    self.lang_tip("transitionCamMenu", "showEndView", "Jump to end pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::TransitionAdvanced),
                    "Advanced Settings",
                    ">".to_string(),
                    self.lang_tip("transitionCamMenu", "showAdvancedSettingsMenu", "Transition options."),
                    true,
                ),
            ],
            DcMenuId::CameraRoot(DcCameraId::Onboard) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::OnboardSetView,
                    "Set Onboard View",
                    String::new(),
                    self.lang_tip("onboardCamMenu", "setOnboardView", "Lock onboard camera mount."),
                    true,
                ),
                row(
                    DcMenuItemKind::CarSoundInternals,
                    "Car Sound",
                    if s.set_internals_sound { "Internal" } else { "External" }.to_string(),
                    self.lang_tip("onboardCamMenu", "setInternalsSound", "Internal or external sound."),
                    true,
                ),
                row(
                    DcMenuItemKind::CarModelInternals,
                    "Car Model",
                    if s.show_internals { "Internal" } else { "External" }.to_string(),
                    self.lang_tip("general", "showInternals", "Show internal car cockpit."),
                    true,
                ),
                row(
                    DcMenuItemKind::DimishSideslip,
                    "Dimish Sideslip [%]",
                    format!("{:.2}", s.dimish_sideslip),
                    self.lang_tip("onboardCamMenu", "dimishSideslipFactor", "Gimbal yaw stabilization."),
                    true,
                ),
                row(
                    DcMenuItemKind::DimishPitch,
                    "Dimish Pitch [%]",
                    format!("{:.2}", s.dimish_pitch),
                    self.lang_tip("onboardCamMenu", "dimishPitch", "Gimbal pitch stabilization."),
                    true,
                ),
                row(
                    DcMenuItemKind::DimishRoll,
                    "Dimish Roll [%]",
                    format!("{:.2}", s.dimish_roll),
                    self.lang_tip("onboardCamMenu", "dimishRoll", "Gimbal roll stabilization."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Effects),
                    "Effects",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showEffectsSubMenu", "Effects submenu."),
                    true,
                ),
            ],
            DcMenuId::CameraRoot(DcCameraId::Helmet) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::HeadPosition),
                    "Head Position",
                    ">".to_string(),
                    self.lang_tip("headCamMenu", "headPositionMenu", "Adjust head position."),
                    true,
                ),
                fov_row(),
                near_row(),
                row(
                    DcMenuItemKind::HeadLookAhead,
                    "Look Ahead [s]",
                    format!("{:.2}", s.look_ahead_time_s),
                    self.lang_tip("headCamMenu", "lookAheadTime", "Turn anticipation time."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::ShakeSettings),
                    "Shaking",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showShakeSubMenu", "Camera shake settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FramingSettings),
                    "Framing",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showFramingSubMenu", "Camera framing offsets."),
                    true,
                ),
            ],
            DcMenuId::CameraRoot(DcCameraId::Recorder) => vec![
                cam_row(),
                row(
                    DcMenuItemKind::RecStartStop,
                    if c.recorder.is_recording {
                        "Stop Recorder"
                    } else {
                        "Start Recorder"
                    },
                    String::new(),
                    self.lang_tip("recorderMenu", "startStopRecorder", "Start or stop recording."),
                    true,
                ),
                row(
                    DcMenuItemKind::RecReRecordRotFov,
                    "Re-Record Rotation/Fov",
                    if s.rec_rotation_only { "On" } else { "Off" }.to_string(),
                    self.lang_tip("recorderMenu", "recordRotationOnly", "Re-record rotation and FOV."),
                    c.recorder.has_recording(), // `0x10083410`: disabled when no recording!
                ),
                row(
                    DcMenuItemKind::RecLookAtCar,
                    "Look at car",
                    if s.rec_look_at_car { "On" } else { "Off" }.to_string(),
                    self.lang_tip("recorderMenu", "isLookingAtCar", "Auto-track car."),
                    true,
                ),
                row(
                    DcMenuItemKind::RecUseRecordedFov,
                    "Use Recorded Fov",
                    if s.rec_use_recorded_fov { "On" } else { "Off" }.to_string(),
                    self.lang_tip("recorderMenu", "enableRecorderFov", "Play back recorded FOV."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::RecorderAdvanced),
                    "Advanced Settings",
                    ">".to_string(),
                    self.lang_tip("recorderMenu", "showAdvancedSettingsMenu", "Recorder advanced settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::RecStartDistReadOnly,
                    "Start Distance [m]",
                    format!("{:.1}", c.recorder.start_dist_m),
                    "Recorded path start distance.".to_string(),
                    false,
                ),
                row(
                    DcMenuItemKind::RecEndDistReadOnly,
                    "End Distance [m]",
                    format!("{:.1}", c.recorder.end_dist_m),
                    "Recorded path end distance.".to_string(),
                    false,
                ),
            ],
            DcMenuId::PluginMenu | DcMenuId::GeneralSettings => vec![
                row(
                    DcMenuItemKind::SaveSettings,
                    "Save Settings",
                    String::new(),
                    self.lang_tip("pluginMenu", "saveSettings", "Save plugin settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::RestoreDefaults,
                    "Restore Factory Settings",
                    String::new(),
                    self.lang_tip("pluginMenu", "restoreDefaults", "Restore default settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::DefaultChaseFov,
                    "Default Chase Cam FOV",
                    format!("{:.1}", c.config.default_chase_cam_fov),
                    self.lang_tip("pluginMenu", "defaultChaseCamFov", "Default stock chase FOV."),
                    true,
                ),
                row(
                    DcMenuItemKind::LogKeyPress,
                    "Log Key Press",
                    if c.config.log_key_press_action { "On" } else { "Off" }.to_string(),
                    self.lang_tip("pluginMenu", "logKeyPress", "Log triggered keys."),
                    true,
                ),
                row(
                    DcMenuItemKind::ShowTutorial,
                    "Show Tutorial",
                    String::new(),
                    self.lang_tip("pluginMenu", "showTutorial", "Launch step-by-step tutorial."),
                    true,
                ),
                back_row(),
                row(
                    DcMenuItemKind::ReadOnlyVersion,
                    "Plugin Version",
                    DC_PLUGIN_VERSION.to_string(),
                    "RBR Directors Cut v1.0.0".to_string(),
                    false,
                ),
            ],
            DcMenuId::FovSettings => vec![
                fov_row(),
                row(
                    DcMenuItemKind::AutoFovMode,
                    "AutoFOV Mode",
                    s.auto_fov_mode.label().to_string(),
                    self.lang_tip("fovMenu", "autoFovMode", "AutoFOV mode."),
                    true,
                ),
                row(
                    DcMenuItemKind::AutoFovRange,
                    "AutoFOV Range [m]",
                    format!("{:.3}", s.auto_fov_range),
                    self.lang_tip("fovMenu", "autoFovRange", "AutoFOV framing width."),
                    true,
                ),
                row(
                    DcMenuItemKind::AutoFovMin,
                    "AutoFOV Min [deg]",
                    format!("{:.1}", s.auto_fov_min),
                    self.lang_tip("fovMenu", "autoFovMin", "AutoFOV minimum FOV."),
                    true,
                ),
                row(
                    DcMenuItemKind::AutoFovMax,
                    "AutoFOV Max [deg]",
                    format!("{:.1}", s.auto_fov_max),
                    self.lang_tip("fovMenu", "autoFovMax", "AutoFOV maximum FOV."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FramingSettings => vec![
                row(
                    DcMenuItemKind::FramePitchDeg,
                    "Pitch [deg]",
                    format!("{:.1}", s.framing_pitch_rad.to_degrees()),
                    self.lang_tip("framingMenu", "pitch", "Framing pitch."),
                    true,
                ),
                row(
                    DcMenuItemKind::FrameRollDeg,
                    "Roll [deg]",
                    format!("{:.1}", s.framing_roll_rad.to_degrees()),
                    self.lang_tip("framingMenu", "roll", "Framing roll."),
                    true,
                ),
                row(
                    DcMenuItemKind::FrameYawDeg,
                    "Yaw [deg]",
                    format!("{:.1}", s.framing_yaw_rad.to_degrees()),
                    self.lang_tip("framingMenu", "yaw", "Framing yaw."),
                    true,
                ),
                row(
                    DcMenuItemKind::FramePosX,
                    "Position Left / Right [m]",
                    format!("{:.1}", s.framing_pos.x),
                    self.lang_tip("framingMenu", "positionX", "Framing X offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::FramePosY,
                    "Position Front / Back [m]",
                    format!("{:.1}", s.framing_pos.y),
                    self.lang_tip("framingMenu", "positionY", "Framing Y offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::FramePosZ,
                    "Position Up / Down [m]",
                    format!("{:.1}", s.framing_pos.z),
                    self.lang_tip("framingMenu", "positionZ", "Framing Z offset."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::ShakeSettings => vec![
                row(
                    DcMenuItemKind::ShakeEnable,
                    "Shake",
                    if s.shake_enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("shakeMenu", "isEnabled", "Toggle camera shake."),
                    true,
                ),
                row(
                    DcMenuItemKind::ShakeMagnDeg,
                    "Shake Magn [deg]",
                    format!("{:.2}", s.shake_magnitude_rad.to_degrees()),
                    self.lang_tip("shakeMenu", "magnitude", "Shake intensity."),
                    true,
                ),
                row(
                    DcMenuItemKind::ShakeFreqHz,
                    "Shake Freq [Hz]",
                    format!("{:.2}", s.shake_freq_hz),
                    self.lang_tip("shakeMenu", "frequency", "Shake frequency."),
                    true,
                ),
                row(
                    DcMenuItemKind::ShakeMode,
                    "Shake Mode",
                    s.shake_mode.label().to_string(),
                    self.lang_tip("shakeMenu", "mode", "Shake waveform."),
                    true,
                ),
                row(
                    DcMenuItemKind::ShakeCarDistThres,
                    "Threshold Car Distance [m]",
                    format!("{:.2}", s.shake_car_dist_thres),
                    self.lang_tip("shakeMenu", "carDistanceThres", "Proximity trigger distance."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::Sounds => vec![
                row(
                    DcMenuItemKind::CarSoundInternals,
                    "Car Sound",
                    if s.set_internals_sound { "Internal" } else { "External" }.to_string(),
                    self.lang_tip("sounds", "setInternalsSound", "Internal or external sound."),
                    true,
                ),
                row(
                    DcMenuItemKind::AmbientPlayStop,
                    if c.ambient_sound_playing { "Stop" } else { "Play" },
                    String::new(),
                    self.lang_tip("sounds", "playSound", "Play or stop ambient sound."),
                    true,
                ),
                row(
                    DcMenuItemKind::AmbientSelect,
                    "Select Sound",
                    c.ambient_sound.label().to_string(),
                    self.lang_tip("sounds", "selectSound", "Select ambient sound."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::Effects => vec![
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FramingSettings),
                    "Framing",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showFramingSubMenu", "Framing menu."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Sounds),
                    "Sound",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showSoundsSubMenu", "Sounds menu."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::ShakeSettings),
                    "Shaking",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showShakeSubMenu", "Shake menu."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::LoadSaveViews => vec![
                row(
                    DcMenuItemKind::SelectViewSlot,
                    "Select View",
                    format!("View {}", c.selected_view_slot + 1),
                    self.lang_tip("camViewSaveLoadMenu", "selectView", "Select view slot 1-9."),
                    true,
                ),
                row(
                    DcMenuItemKind::LoadView,
                    "Load View",
                    String::new(),
                    self.lang_tip("camViewSaveLoadMenu", "loadView", "Load selected slot."),
                    true,
                ),
                row(
                    DcMenuItemKind::SaveView,
                    "Save View",
                    String::new(),
                    self.lang_tip("camViewSaveLoadMenu", "saveView", "Save selected slot."),
                    true,
                ),
                row(
                    DcMenuItemKind::MoveToCar,
                    "Go to Car",
                    String::new(),
                    self.lang_tip("camViewSaveLoadMenu", "moveCamToCar", "Move camera to car."),
                    true,
                ),
                row(
                    DcMenuItemKind::MoveAheadCar,
                    "Go ahead of the Car",
                    String::new(),
                    self.lang_tip("camViewSaveLoadMenu", "moveCamToCarAhead", "Move ahead of car."),
                    true,
                ),
                row(
                    DcMenuItemKind::MoveAheadDist,
                    "Distance ahead of Car [m]",
                    format!("{:.1}", c.move_ahead_distance_m),
                    self.lang_tip("camViewSaveLoadMenu", "moveCamToCarAheadDistance", "Ahead distance."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::CarOffsets => vec![
                row(
                    DcMenuItemKind::CarOffsetX,
                    "Lateral offset [m]",
                    format!("{:.2}", s.offset_car.x),
                    self.lang_tip("roadsideCamMenu", "offsetCarX", "Lateral focal offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::CarOffsetY,
                    "Longitudinal offset [m]",
                    format!("{:.2}", s.offset_car.y),
                    self.lang_tip("roadsideCamMenu", "offsetCarY", "Longitudinal focal offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::CarOffsetZ,
                    "Vertical offset [m]",
                    format!("{:.2}", s.offset_car.z),
                    self.lang_tip("roadsideCamMenu", "offsetCarZ", "Vertical focal offset."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::RoadsideAdvanced => vec![
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::CarOffsets),
                    "Car Offsets",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showCarOffsets", "Focal offsets."),
                    true,
                ),
                row(
                    DcMenuItemKind::RoadsideRememberLastPos,
                    "Remember last position",
                    if c.config.roadside_remember_last_position {
                        "On"
                    } else {
                        "Off"
                    }
                    .to_string(),
                    self.lang_tip("roadsideCamMenu", "rememberLastPosition", "Remember roadside pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::LoadSaveViews),
                    "Load/Save View",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showCamViewSaveLoadMenu", "Save/Load view slots."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Effects),
                    "Effects",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showEffectsSubMenu", "Effects."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FreecamAdvanced => vec![
                row(
                    DcMenuItemKind::FreecamRememberLastPos,
                    "Remember last position",
                    if c.config.freecam_remember_last_position {
                        "On"
                    } else {
                        "Off"
                    }
                    .to_string(),
                    self.lang_tip("freecamMenu", "rememberLastPosition", "Remember freecam pose."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::LoadSaveViews),
                    "Load/Save View",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showCamViewSaveLoadMenu", "Save/Load view slots."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::MouseSettings),
                    "Mouse Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showMouseSettings", "Mouse settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamEsdf),
                    "ESDF Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showESDFModeMenu", "ESDF settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamLegacy),
                    "Legacy Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showLegacyModeMenu", "Legacy mouse settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamXbox),
                    "XBOX Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showXBoxModeMenu", "XBOX settings."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FreecamAdjustments => vec![
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::MouseSettings),
                    "Mouse Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showMouseSettings", "Mouse settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamLegacy),
                    "Legacy Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showLegacyModeMenu", "Legacy mouse settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamEsdf),
                    "ESDF Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showESDFModeMenu", "ESDF settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamXbox),
                    "XBOX Settings",
                    ">".to_string(),
                    self.lang_tip("freecamMenu", "showXBoxModeMenu", "XBOX settings."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::MouseSettings => vec![
                row(
                    DcMenuItemKind::MouseSens,
                    "Sensitivity [%]",
                    format!("{:.2}", c.config.mouse_sensitivity),
                    self.lang_tip("freecamMenu", "mouseSensitivity", "Mouse sensitivity."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseRotSpeedSens,
                    "Speed Sensitivity [%]",
                    format!("{:.2}", c.config.mouse_rotation_sensitivity_speed),
                    self.lang_tip("freecamMenu", "mouseRotationSensitivitySpeed", "Speed exponent."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseRotPrec,
                    "Rotation Precision",
                    format!("{:.1}", c.config.mouse_rotation_precision),
                    self.lang_tip("freecamMenu", "mouseRotationPrecision", "Rotation smoothing."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseFovSens,
                    "Fov Sensitivity",
                    format!("{:.3}", c.config.mouse_fov_sensitivity),
                    self.lang_tip("freecamMenu", "fovSensitivityMouse", "Wheel FOV sensitivity."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseFovPrec,
                    "Fov Precision",
                    format!("{:.2}", c.config.mouse_fov_precision),
                    self.lang_tip("freecamMenu", "fovPrecisionMouse", "Wheel FOV smoothing."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseInvertPitchRot,
                    "Invert Pitch Rotation",
                    if c.config.mouse_invert_pitch_rotation { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "mouseInvertPitchRotation", "Invert mouse pitch."),
                    true,
                ),
                row(
                    DcMenuItemKind::MouseInvertPitchPan,
                    "Invert Pitch Panning",
                    if c.config.mouse_invert_pitch_panning { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "mouseInvertPitchPanning", "Invert pan pitch."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FreecamEsdf => vec![
                row(
                    DcMenuItemKind::EsdfSensFb,
                    "Sensitivity Front/Back",
                    format!("{:.3}", c.config.esdf_sensitivity_fb),
                    self.lang_tip("freecamMenu", "ESDFSensitivityForwardBackward", "F/B accel."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfSensLr,
                    "Sensitivity Left/Right",
                    format!("{:.3}", c.config.esdf_sensitivity_lr),
                    self.lang_tip("freecamMenu", "ESDFSensitivityLeftRight", "L/R accel."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfSensUd,
                    "Sensitivity Up/Down",
                    format!("{:.3}", c.config.esdf_sensitivity_ud),
                    self.lang_tip("freecamMenu", "ESDFSensitivityUpDown", "U/D accel."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfMaxLr,
                    "Left/Right Max Speed [m/s]",
                    format!("{:.2}", c.config.esdf_max_speed_lr),
                    self.lang_tip("freecamMenu", "ESDFMaxSpeedLeftRight", "Max L/R speed."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfMaxUd,
                    "Up/Down Max Speed [m/s]",
                    format!("{:.2}", c.config.esdf_max_speed_ud),
                    self.lang_tip("freecamMenu", "ESDFMaxSpeedUpDown", "Max U/D speed."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfLrFly,
                    "Left/Right Flying",
                    if c.config.esdf_lr_fly_enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "ESDFLeftRightFlyModeIsEnabled", "L/R flying."),
                    true,
                ),
                row(
                    DcMenuItemKind::EsdfUdFly,
                    "Up/Down Flying",
                    if c.config.esdf_ud_fly_enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "ESDFUpDownFlyModeIsEnabled", "U/D flying."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FreecamLegacy => vec![
                row(
                    DcMenuItemKind::LegacyWheelSlow,
                    "Move Slow",
                    format!("{:.3}", c.config.legacy_mouse_wheel_move_speed_slow),
                    self.lang_tip("freecamMenu", "legacyMouseMoveSpeedSlow", "Slow wheel speed."),
                    true,
                ),
                row(
                    DcMenuItemKind::LegacyWheelFast,
                    "Move Fast",
                    format!("{:.3}", c.config.legacy_mouse_wheel_move_speed_fast),
                    self.lang_tip("freecamMenu", "legacyMouseMoveSpeedFast", "Fast wheel speed."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::FreecamXbox => vec![
                row(
                    DcMenuItemKind::XboxDeviceId,
                    "Controller",
                    format!("Device {}", c.config.xbox_device_id + 1),
                    self.lang_tip("freecamMenu", "xboxDeviceID", "XBOX device slot."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxMenuNav,
                    "Enable Menu Navigation",
                    if c.config.xbox_menu_navigation_enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "xboxMenuNavigationIsEnabled", "XBOX menu nav."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxDeadzone,
                    "Deadzome Thumb Sticks",
                    format!("{:.2}", c.config.xbox_deadzone_thumbs),
                    self.lang_tip("freecamMenu", "xboxDeadzoneThumbs", "Thumbstick deadzone."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxSpeedSens,
                    "Speed Sensitivity",
                    format!("{:.2}", c.config.xbox_speed_sensitivity),
                    self.lang_tip("freecamMenu", "xboxSpeedSensitivity", "Trigger speed sensitivity."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxFovSens,
                    "Fov Sensitivity",
                    format!("{:.2}", c.config.xbox_fov_sensitivity),
                    self.lang_tip("freecamMenu", "xboxFovSensitivity", "XBOX FOV sensitivity."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxMaxRotFly,
                    "Max. Rotation Speed [deg/s]",
                    format!("{:.2}", c.config.xbox_max_rotate_speed_fly_mode),
                    self.lang_tip("freecamMenu", "xboxMaxRotateSpeedFlyMode", "Max fly rot speed."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxRotAccFly,
                    "Rotation Acc. [deg/s^2]",
                    format!("{:.2}", c.config.xbox_rotate_acceleration_fly_mode),
                    self.lang_tip("freecamMenu", "xboxRotateAccelerationFlyMode", "Fly rot accel."),
                    true,
                ),
                row(
                    DcMenuItemKind::XboxPitchFly,
                    "Pitch Flying",
                    if c.config.xbox_pitch_fly_mode_enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("freecamMenu", "xboxPitchFlyingIsEnabled", "Enable pitch fly."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::TransitionAdvanced => vec![
                row(
                    DcMenuItemKind::TransActivePos,
                    "Interpolate Movement",
                    if s.trans_active_pos { "On" } else { "Off" }.to_string(),
                    self.lang_tip("transitionCamMenu", "isActivePos", "Interpolate position."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransActiveRot,
                    "Interpolate Rotation",
                    if s.trans_active_rot { "On" } else { "Off" }.to_string(),
                    self.lang_tip("transitionCamMenu", "isActiveRot", "Interpolate rotation."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransActiveFov,
                    "Interpolate FOV",
                    if s.trans_active_fov { "On" } else { "Off" }.to_string(),
                    self.lang_tip("transitionCamMenu", "isActiveFov", "Interpolate FOV."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransLookAtCar,
                    "Look at Car",
                    if s.trans_look_at_car { "On" } else { "Off" }.to_string(),
                    self.lang_tip("transitionCamMenu", "isLookingAtCar", "Track car."),
                    true,
                ),
                row(
                    DcMenuItemKind::TransExtrapolate,
                    "Extrapolate",
                    if s.trans_extrapolating { "On" } else { "Off" }.to_string(),
                    self.lang_tip("transitionCamMenu", "isExtrapolating", "Continue past end."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::HeadPosition => vec![
                row(
                    DcMenuItemKind::HeadMoveLr,
                    "Move left/right [m]",
                    format!("{:.2}", s.head_offset_lr),
                    self.lang_tip("headCamMenu", "moveLeftRight", "Lateral head offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::HeadMoveBf,
                    "Move backward/forward [m]",
                    format!("{:.2}", s.head_offset_bf),
                    self.lang_tip("headCamMenu", "moveBackwardForward", "Longitudinal head offset."),
                    true,
                ),
                row(
                    DcMenuItemKind::HeadMoveDu,
                    "Move down/up [m]",
                    format!("{:.2}", s.head_offset_du),
                    self.lang_tip("headCamMenu", "moveDownUp", "Vertical head offset."),
                    true,
                ),
                compass_row(),
                back_row(),
            ],
            DcMenuId::RecorderAdvanced => vec![
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Smoothing),
                    "Smoothing",
                    ">".to_string(),
                    self.lang_tip("recorderMenu", "smoothingSubMenu", "Recorder smoothing."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::DroneEffect),
                    "FPV Drone",
                    ">".to_string(),
                    self.lang_tip("recorderMenu", "droneSubMenu", "FPV Drone playback settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::Effects),
                    "Effects",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showEffectsSubMenu", "Effects."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FovSettings),
                    "FOV Settings",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showFovSubMenu", "FOV settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::FreecamAdjustments),
                    "Freecam Settings",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showGenericFreecamSettings", "Freecam settings."),
                    true,
                ),
                row(
                    DcMenuItemKind::OpenSubmenu(DcMenuId::LoadSaveViews),
                    "Load/Save View",
                    ">".to_string(),
                    self.lang_tip("subMenus", "showCamViewSaveLoadMenu", "Views."),
                    true,
                ),
                help_row(),
                back_row(),
            ],
            DcMenuId::Smoothing | DcMenuId::ChaseSmoothing => vec![
                row(
                    DcMenuItemKind::SmoothRot,
                    "Smoothing Rotation",
                    s.smooth_rot.label().to_string(),
                    self.lang_tip("recorderMenu", "smoothingRotation", "Smooth recorded rotation."),
                    true,
                ),
                row(
                    DcMenuItemKind::SmoothPos,
                    "Smoothing Position",
                    s.smooth_pos.label().to_string(),
                    self.lang_tip("recorderMenu", "smoothingPosition", "Smooth recorded position."),
                    true,
                ),
                row(
                    DcMenuItemKind::SmoothFov,
                    "Smoothing Fov",
                    s.smooth_fov.label().to_string(),
                    self.lang_tip("recorderMenu", "smoothingFov", "Smooth recorded FOV."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::DroneEffect => vec![
                row(
                    DcMenuItemKind::DroneEnable,
                    "Enable FPV Drone",
                    if c.drone.enabled { "On" } else { "Off" }.to_string(),
                    self.lang_tip("recorderMenu", "droneEnableRecorder", "Enable FPV Drone effect."),
                    true,
                ),
                row(
                    DcMenuItemKind::DroneRollSens,
                    "Roll Sensitivity",
                    format!("{:.2}", c.drone.roll_sensitivity),
                    self.lang_tip("recorderMenu", "droneRollSensitivity", "Turn-to-roll ratio."),
                    true,
                ),
                row(
                    DcMenuItemKind::DroneRollPrec,
                    "Roll Precision",
                    format!("{:.1}", c.drone.roll_precision),
                    self.lang_tip("recorderMenu", "droneRollPrecision", "Roll responsiveness."),
                    true,
                ),
                row(
                    DcMenuItemKind::DroneMaxRollDeg,
                    "Max Roll Angle [deg]",
                    format!("{:.1}", c.drone.max_roll_angle_rad.to_degrees()),
                    self.lang_tip("recorderMenu", "droneMaxRollAngle", "Maximum roll angle."),
                    true,
                ),
                row(
                    DcMenuItemKind::DronePitchDeg,
                    "Pitch [deg]",
                    format!("{:.2}", c.drone.pitch_angle_rad.to_degrees()),
                    self.lang_tip("recorderMenu", "dronePitchAngle", "Drone pitch tilt."),
                    true,
                ),
                back_row(),
            ],
            DcMenuId::PidTuning => {
                let mut rows = Vec::with_capacity(13);
                let labels = [
                    ("PID RotX Kp", s.pid_rot_x.kp),
                    ("PID RotX Kd", s.pid_rot_x.kd),
                    ("PID RotX Amax", s.pid_rot_x.a_max),
                    ("PID RotZ Kp", s.pid_rot_z.kp),
                    ("PID RotZ Kd", s.pid_rot_z.kd),
                    ("PID RotZ Amax", s.pid_rot_z.a_max),
                    ("PID PosX Kp", s.pid_pos_x.kp),
                    ("PID PosX Kd", s.pid_pos_x.kd),
                    ("PID PosX Amax", s.pid_pos_x.a_max),
                    ("PID PosY Kp", s.pid_pos_y.kp),
                    ("PID PosY Kd", s.pid_pos_y.kd),
                    ("PID PosY Amax", s.pid_pos_y.a_max),
                ];
                let tip = self.lang_tip("subMenus", "showPIDSubMenu", "PID tuning.");
                for (i, (lbl, val)) in labels.into_iter().enumerate() {
                    rows.push(row(
                        DcMenuItemKind::PidParam(i as u8),
                        lbl,
                        format!("{val:.1}"),
                        tip.clone(),
                        true,
                    ));
                }
                rows.push(back_row());
                rows
            }
        }
    }

    pub fn menu_move_selection(&mut self, delta: i32) {
        self.sync_root_menu();
        let rows = self.build_menu_rows(self.active_menu_id());
        if rows.is_empty() {
            return;
        }
        if let Some((_, sel)) = self.menu_stack.last_mut() {
            let n = rows.len() as i32;
            let mut next = (*sel as i32 + delta).rem_euclid(n) as usize;
            // Skip non-interactive read-only/disabled rows if any enabled row exists
            for _ in 0..rows.len() {
                if rows[next].enabled {
                    break;
                }
                next = ((next as i32) + delta.signum()).rem_euclid(n) as usize;
            }
            *sel = next;
        }
    }

    pub fn menu_go_back(&mut self) {
        if self.menu_stack.len() > 1 {
            self.menu_stack.pop();
        } else {
            self.core.show_main_menu = false;
        }
    }

    pub fn menu_activate_selected(
        &mut self,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        is_replay: bool,
    ) {
        self.sync_root_menu();
        let rows = self.build_menu_rows(self.active_menu_id());
        let sel = self.active_menu_selected();
        let Some(item) = rows.get(sel) else {
            return;
        };
        if !item.enabled {
            return;
        }
        match item.kind {
            DcMenuItemKind::OpenSubmenu(sub) => {
                self.menu_stack.push((sub, 0));
            }
            DcMenuItemKind::Back => self.menu_go_back(),
            DcMenuItemKind::ToggleHelp => {
                if is_replay {
                    self.core.show_help = !self.core.show_help;
                    if self.core.show_help {
                        self.core.show_hotkeys = false;
                    }
                }
            }
            DcMenuItemKind::SaveSettings => self.core.save_config(),
            DcMenuItemKind::RestoreDefaults => self.core.restore_factory_defaults(),
            DcMenuItemKind::ShowTutorial => {
                self.core.show_main_menu = false;
                self.tutorial.start();
            }
            DcMenuItemKind::LoadView => {
                self.core.load_view_slot();
            }
            DcMenuItemKind::SaveView => self.core.save_view_slot(),
            DcMenuItemKind::MoveToCar => self.core.move_to_car(0, car, driveline),
            DcMenuItemKind::MoveAheadCar => self.core.move_to_car(2, car, driveline),
            DcMenuItemKind::AutoStageReposition => self.core.cam_special_a(0, car, driveline),
            DcMenuItemKind::Cam360SetPivot => self.core.cam_special_a(0, car, driveline),
            DcMenuItemKind::TransSetStart => self.core.cam_special_a(0, car, driveline),
            DcMenuItemKind::TransSetEnd => self.core.cam_special_a(1, car, driveline),
            DcMenuItemKind::TransShowStart => self.core.cam_special_b(0),
            DcMenuItemKind::TransShowEnd => self.core.cam_special_b(1),
            DcMenuItemKind::OnboardSetView => self.core.cam_special_a(0, car, driveline),
            DcMenuItemKind::RecStartStop => self.core.toggle_recorder(car),
            DcMenuItemKind::AmbientPlayStop => {
                self.core.ambient_sound_playing = !self.core.ambient_sound_playing;
            }
            // Toggles/enums also respond to Enter cleanly
            _ => self.menu_adjust_selected(1, car, driveline, is_replay),
        }
    }

    pub fn menu_adjust_selected(
        &mut self,
        dir: i32,
        car: &DcCarSample,
        driveline: Option<&DrivelineTrack>,
        is_replay: bool,
    ) {
        self.sync_root_menu();
        let rows = self.build_menu_rows(self.active_menu_id());
        let sel = self.active_menu_selected();
        let Some(item) = rows.get(sel) else {
            return;
        };
        if !item.enabled {
            return;
        }
        let d = dir as f32;
        match item.kind {
            DcMenuItemKind::CameraSelect => {
                self.core.change_camera_delta(dir, car, driveline, is_replay);
                self.sync_root_menu();
            }
            DcMenuItemKind::FovDeg => {
                self.core.pose.fov_deg = (self.core.pose.fov_deg + d * 1.0).clamp(1.0, 180.0);
                self.core.trigger_fov_near_hud();
            }
            DcMenuItemKind::NearM => {
                self.core.pose.base_near = (self.core.pose.base_near + d * 0.1).clamp(0.01, 5.0);
                self.core.trigger_fov_near_hud();
            }
            DcMenuItemKind::ShowCompass => self.core.show_compass = !self.core.show_compass,
            DcMenuItemKind::CarModelInternals => {
                let s = self.core.settings_mut();
                s.show_internals = !s.show_internals;
            }
            DcMenuItemKind::DefaultChaseFov => {
                self.core.config.default_chase_cam_fov =
                    (self.core.config.default_chase_cam_fov + d * 0.5).clamp(10.0, 145.0);
            }
            DcMenuItemKind::LogKeyPress => {
                self.core.config.log_key_press_action = !self.core.config.log_key_press_action;
            }
            DcMenuItemKind::FreecamType => {
                let next = (self.core.config.freecam_type.as_i32() + dir).rem_euclid(3);
                self.core.config.freecam_type = DcFreecamType::from_i32(next);
            }
            DcMenuItemKind::FreecamMode => {
                let _ = self.core.toggle_freecam_mode();
            }
            DcMenuItemKind::FreecamRememberLastPos => {
                self.core.config.freecam_remember_last_position =
                    !self.core.config.freecam_remember_last_position;
            }
            DcMenuItemKind::MouseSens => {
                self.core.config.mouse_sensitivity =
                    (self.core.config.mouse_sensitivity + d * 0.05).clamp(0.05, 4.0);
            }
            DcMenuItemKind::MouseRotSpeedSens => {
                self.core.config.mouse_rotation_sensitivity_speed =
                    (self.core.config.mouse_rotation_sensitivity_speed + d * 0.05).clamp(0.05, 1.0);
            }
            DcMenuItemKind::MouseRotPrec => {
                self.core.config.mouse_rotation_precision =
                    (self.core.config.mouse_rotation_precision + d * 0.5).clamp(0.5, 20.0);
            }
            DcMenuItemKind::MouseFovSens => {
                self.core.config.mouse_fov_sensitivity =
                    (self.core.config.mouse_fov_sensitivity + d * 0.001).clamp(0.001, 0.1);
            }
            DcMenuItemKind::MouseFovPrec => {
                self.core.config.mouse_fov_precision =
                    (self.core.config.mouse_fov_precision + d * 0.1).clamp(0.1, 10.0);
            }
            DcMenuItemKind::MouseInvertPitchRot => {
                self.core.config.mouse_invert_pitch_rotation =
                    !self.core.config.mouse_invert_pitch_rotation;
            }
            DcMenuItemKind::MouseInvertPitchPan => {
                self.core.config.mouse_invert_pitch_panning =
                    !self.core.config.mouse_invert_pitch_panning;
            }
            DcMenuItemKind::EsdfSensFb => {
                self.core.config.esdf_sensitivity_fb =
                    (self.core.config.esdf_sensitivity_fb + d * 0.01).clamp(0.01, 1.0);
            }
            DcMenuItemKind::EsdfSensLr => {
                self.core.config.esdf_sensitivity_lr =
                    (self.core.config.esdf_sensitivity_lr + d * 0.01).clamp(0.01, 1.0);
            }
            DcMenuItemKind::EsdfSensUd => {
                self.core.config.esdf_sensitivity_ud =
                    (self.core.config.esdf_sensitivity_ud + d * 0.01).clamp(0.01, 1.0);
            }
            DcMenuItemKind::EsdfMaxLr => {
                self.core.config.esdf_max_speed_lr =
                    (self.core.config.esdf_max_speed_lr + d * 1.0).clamp(0.2, 300.0);
            }
            DcMenuItemKind::EsdfMaxUd => {
                self.core.config.esdf_max_speed_ud =
                    (self.core.config.esdf_max_speed_ud + d * 1.0).clamp(0.2, 300.0);
            }
            DcMenuItemKind::EsdfLrFly => {
                self.core.config.esdf_lr_fly_enabled = !self.core.config.esdf_lr_fly_enabled;
            }
            DcMenuItemKind::EsdfUdFly => {
                self.core.config.esdf_ud_fly_enabled = !self.core.config.esdf_ud_fly_enabled;
            }
            DcMenuItemKind::LegacyWheelSlow => {
                self.core.config.legacy_mouse_wheel_move_speed_slow =
                    (self.core.config.legacy_mouse_wheel_move_speed_slow + d * 0.001)
                        .clamp(0.001, 1.0);
            }
            DcMenuItemKind::LegacyWheelFast => {
                self.core.config.legacy_mouse_wheel_move_speed_fast =
                    (self.core.config.legacy_mouse_wheel_move_speed_fast + d * 0.01)
                        .clamp(0.01, 1.0);
            }
            DcMenuItemKind::XboxDeviceId => {
                self.core.config.xbox_device_id =
                    (self.core.config.xbox_device_id + dir).rem_euclid(4);
            }
            DcMenuItemKind::XboxMenuNav => {
                self.core.config.xbox_menu_navigation_enabled =
                    !self.core.config.xbox_menu_navigation_enabled;
            }
            DcMenuItemKind::XboxDeadzone => {
                self.core.config.xbox_deadzone_thumbs =
                    (self.core.config.xbox_deadzone_thumbs + d * 0.01).clamp(0.0, 1.0);
            }
            DcMenuItemKind::XboxSpeedSens => {
                self.core.config.xbox_speed_sensitivity =
                    (self.core.config.xbox_speed_sensitivity + d * 0.05).clamp(0.05, 1.0);
            }
            DcMenuItemKind::XboxFovSens => {
                self.core.config.xbox_fov_sensitivity =
                    (self.core.config.xbox_fov_sensitivity + d * 0.05).clamp(0.05, 1.0);
            }
            DcMenuItemKind::XboxMaxRotFly => {
                self.core.config.xbox_max_rotate_speed_fly_mode =
                    (self.core.config.xbox_max_rotate_speed_fly_mode + d * 0.05).clamp(0.2, 20.0);
            }
            DcMenuItemKind::XboxRotAccFly => {
                self.core.config.xbox_rotate_acceleration_fly_mode =
                    (self.core.config.xbox_rotate_acceleration_fly_mode + d * 0.02).clamp(0.02, 4.0);
            }
            DcMenuItemKind::XboxPitchFly => {
                self.core.config.xbox_pitch_fly_mode_enabled =
                    !self.core.config.xbox_pitch_fly_mode_enabled;
            }
            DcMenuItemKind::SelectViewSlot => {
                self.core.selected_view_slot = (self.core.selected_view_slot as i32 + dir)
                    .rem_euclid(DC_SAVED_VIEW_SLOTS as i32)
                    as usize;
            }
            DcMenuItemKind::MoveAheadDist => {
                self.core.move_ahead_distance_m =
                    (self.core.move_ahead_distance_m + d * 10.0).clamp(0.0, 500.0);
            }
            DcMenuItemKind::RoadsideMode => {
                let s = self.core.settings_mut();
                s.roadside_mode = DcRoadsideMode::from_i32(s.roadside_mode as i32 + dir);
            }
            DcMenuItemKind::RoadsideRememberLastPos => {
                self.core.config.roadside_remember_last_position =
                    !self.core.config.roadside_remember_last_position;
            }
            DcMenuItemKind::AutoStageInterval => {
                self.core.auto_stage.camera_interval_m =
                    (self.core.auto_stage.camera_interval_m + d * 10.0).clamp(10.0, 2000.0);
            }
            DcMenuItemKind::AutoStageSideOffset => {
                self.core.auto_stage.side_offset_m =
                    (self.core.auto_stage.side_offset_m + d * 0.5).clamp(0.0, 5.0);
            }
            DcMenuItemKind::CarOffsetX => {
                let s = self.core.settings_mut();
                s.offset_car.x = (s.offset_car.x + d * 0.05).clamp(-5.0, 5.0);
            }
            DcMenuItemKind::CarOffsetY => {
                let s = self.core.settings_mut();
                s.offset_car.y = (s.offset_car.y + d * 0.05).clamp(-5.0, 5.0);
            }
            DcMenuItemKind::CarOffsetZ => {
                let s = self.core.settings_mut();
                s.offset_car.z = (s.offset_car.z + d * 0.05).clamp(-5.0, 5.0);
            }
            DcMenuItemKind::Cam360Radius => {
                let s = self.core.settings_mut();
                s.cam360_radius_m = (s.cam360_radius_m + d * 0.5).clamp(0.0, 100.0);
            }
            DcMenuItemKind::Cam360Height => {
                let s = self.core.settings_mut();
                s.cam360_height_m = (s.cam360_height_m + d * 0.2).clamp(-10.0, 50.0);
            }
            DcMenuItemKind::Cam360Duration => {
                let s = self.core.settings_mut();
                s.cam360_duration_s = (s.cam360_duration_s + d * 1.0).clamp(1.0, 180.0);
            }
            DcMenuItemKind::Cam360PivotMode => {
                let s = self.core.settings_mut();
                s.cam360_mode = match s.cam360_mode {
                    Dc360Mode::Car => Dc360Mode::Static,
                    Dc360Mode::Static => Dc360Mode::Car,
                };
            }
            DcMenuItemKind::ChaseMode => {
                let s = self.core.settings_mut();
                s.chase_mode = match s.chase_mode {
                    DcChaseMode::Behind => DcChaseMode::Ahead,
                    DcChaseMode::Ahead => DcChaseMode::Behind,
                };
            }
            DcMenuItemKind::ChaseDelay => {
                let s = self.core.settings_mut();
                s.chase_delay_s = (s.chase_delay_s + d * 0.01).clamp(0.2, 5.0);
            }
            DcMenuItemKind::ChaseHeight => {
                // Retail `0x1005ef76`: Chase "Height [m]" binds `g_Settings.framing_pos.z` (`0x1010117c`),
                // step `0.05` (`0x100e51e8`), clamp `[-1.0, 10.0]` (`0xbf800000`, `0x41200000`).
                let s = self.core.settings_mut();
                s.framing_pos.z = (s.framing_pos.z + d * 0.05).clamp(-1.0, 10.0);
            }
            DcMenuItemKind::ChaseSideslip => {
                let s = self.core.settings_mut();
                s.chase_sideslip_factor = (s.chase_sideslip_factor + d * 0.05).clamp(0.0, 1.0);
            }
            DcMenuItemKind::TransDuration => {
                let s = self.core.settings_mut();
                s.trans_duration_s = (s.trans_duration_s + d * 0.5).clamp(0.5, 50.0);
            }
            DcMenuItemKind::TransActivePos => {
                let s = self.core.settings_mut();
                s.trans_active_pos = !s.trans_active_pos;
            }
            DcMenuItemKind::TransActiveRot => {
                let s = self.core.settings_mut();
                s.trans_active_rot = !s.trans_active_rot;
            }
            DcMenuItemKind::TransActiveFov => {
                let s = self.core.settings_mut();
                s.trans_active_fov = !s.trans_active_fov;
            }
            DcMenuItemKind::TransLookAtCar => {
                let s = self.core.settings_mut();
                s.trans_look_at_car = !s.trans_look_at_car;
            }
            DcMenuItemKind::TransExtrapolate => {
                let s = self.core.settings_mut();
                s.trans_extrapolating = !s.trans_extrapolating;
            }
            DcMenuItemKind::DimishSideslip => {
                let s = self.core.settings_mut();
                s.dimish_sideslip = (s.dimish_sideslip + d * 0.05).clamp(0.0, 1.0);
            }
            DcMenuItemKind::DimishPitch => {
                let s = self.core.settings_mut();
                s.dimish_pitch = (s.dimish_pitch + d * 0.05).clamp(0.0, 1.0);
            }
            DcMenuItemKind::DimishRoll => {
                let s = self.core.settings_mut();
                s.dimish_roll = (s.dimish_roll + d * 0.05).clamp(0.0, 1.0);
            }
            DcMenuItemKind::HeadMoveLr => {
                let s = self.core.settings_mut();
                s.head_offset_lr = (s.head_offset_lr + d * 0.01).clamp(-2.5, 2.5);
            }
            DcMenuItemKind::HeadMoveBf => {
                let s = self.core.settings_mut();
                s.head_offset_bf = (s.head_offset_bf + d * 0.01).clamp(-2.5, 2.5);
            }
            DcMenuItemKind::HeadMoveDu => {
                let s = self.core.settings_mut();
                s.head_offset_du = (s.head_offset_du + d * 0.01).clamp(-2.5, 2.5);
            }
            DcMenuItemKind::HeadLookAhead => {
                let s = self.core.settings_mut();
                s.look_ahead_time_s = (s.look_ahead_time_s + d * 0.1).clamp(0.2, 10.0);
            }
            DcMenuItemKind::RecReRecordRotFov => {
                let s = self.core.settings_mut();
                s.rec_rotation_only = !s.rec_rotation_only;
            }
            DcMenuItemKind::RecLookAtCar => {
                let s = self.core.settings_mut();
                s.rec_look_at_car = !s.rec_look_at_car;
            }
            DcMenuItemKind::RecUseRecordedFov => {
                let s = self.core.settings_mut();
                s.rec_use_recorded_fov = !s.rec_use_recorded_fov;
            }
            DcMenuItemKind::SmoothRot => {
                {
                    let s = self.core.settings_mut();
                    s.smooth_rot = DcSmoothLevel::from_i32(s.smooth_rot as i32 + dir);
                }
                let s_clone = self.core.settings().clone();
                self.core.recorder.apply_smoothing(&s_clone);
            }
            DcMenuItemKind::SmoothPos => {
                {
                    let s = self.core.settings_mut();
                    s.smooth_pos = DcSmoothLevel::from_i32(s.smooth_pos as i32 + dir);
                }
                let s_clone = self.core.settings().clone();
                self.core.recorder.apply_smoothing(&s_clone);
            }
            DcMenuItemKind::SmoothFov => {
                {
                    let s = self.core.settings_mut();
                    s.smooth_fov = DcSmoothLevel::from_i32(s.smooth_fov as i32 + dir);
                }
                let s_clone = self.core.settings().clone();
                self.core.recorder.apply_smoothing(&s_clone);
            }
            DcMenuItemKind::DroneEnable => {
                self.core.drone.enabled = !self.core.drone.enabled;
            }
            DcMenuItemKind::DroneRollSens => {
                self.core.drone.roll_sensitivity =
                    (self.core.drone.roll_sensitivity + d * 0.1).clamp(0.0, 5.0);
            }
            DcMenuItemKind::DroneRollPrec => {
                self.core.drone.roll_precision =
                    (self.core.drone.roll_precision + d * 0.5).clamp(0.5, 25.0);
            }
            DcMenuItemKind::DroneMaxRollDeg => {
                let deg = (self.core.drone.max_roll_angle_rad.to_degrees() + d * 0.5).clamp(-90.0, 90.0);
                self.core.drone.max_roll_angle_rad = deg.to_radians();
            }
            DcMenuItemKind::DronePitchDeg => {
                let deg = (self.core.drone.pitch_angle_rad.to_degrees() + d * 0.25).clamp(-90.0, 90.0);
                self.core.drone.pitch_angle_rad = deg.to_radians();
            }
            DcMenuItemKind::AutoFovMode => {
                let s = self.core.settings_mut();
                // Menu cycles Manual (0) <-> Constant (1) matching `0x100570c0`
                s.auto_fov_mode = match s.auto_fov_mode {
                    DcAutoFovMode::Manual => DcAutoFovMode::Constant,
                    _ => DcAutoFovMode::Manual,
                };
            }
            DcMenuItemKind::AutoFovRange => {
                let s = self.core.settings_mut();
                s.auto_fov_range = (s.auto_fov_range + d * 0.5).clamp(0.5, 25.0);
            }
            DcMenuItemKind::AutoFovMin => {
                let s = self.core.settings_mut();
                s.auto_fov_min = (s.auto_fov_min + d * 0.5).clamp(0.5, 90.0);
            }
            DcMenuItemKind::AutoFovMax => {
                let s = self.core.settings_mut();
                s.auto_fov_max = (s.auto_fov_max + d * 0.5).clamp(0.5, 180.0);
            }
            DcMenuItemKind::FramePitchDeg => {
                let s = self.core.settings_mut();
                s.framing_pitch_rad =
                    (s.framing_pitch_rad.to_degrees() + d * 0.5).clamp(-180.0, 180.0).to_radians();
            }
            DcMenuItemKind::FrameRollDeg => {
                let s = self.core.settings_mut();
                s.framing_roll_rad =
                    (s.framing_roll_rad.to_degrees() + d * 0.5).clamp(-180.0, 180.0).to_radians();
            }
            DcMenuItemKind::FrameYawDeg => {
                let s = self.core.settings_mut();
                s.framing_yaw_rad =
                    (s.framing_yaw_rad.to_degrees() + d * 1.0).clamp(-180.0, 180.0).to_radians();
            }
            DcMenuItemKind::FramePosX => {
                let s = self.core.settings_mut();
                s.framing_pos.x = (s.framing_pos.x + d * 0.1).clamp(-100.0, 100.0);
            }
            DcMenuItemKind::FramePosY => {
                let s = self.core.settings_mut();
                s.framing_pos.y = (s.framing_pos.y + d * 0.1).clamp(-100.0, 100.0);
            }
            DcMenuItemKind::FramePosZ => {
                let s = self.core.settings_mut();
                s.framing_pos.z = (s.framing_pos.z + d * 0.1).clamp(-100.0, 100.0);
            }
            DcMenuItemKind::ShakeEnable => {
                let s = self.core.settings_mut();
                s.shake_enabled = !s.shake_enabled;
            }
            DcMenuItemKind::ShakeMagnDeg => {
                let s = self.core.settings_mut();
                s.shake_magnitude_rad =
                    (s.shake_magnitude_rad.to_degrees() + d * 0.05).clamp(0.0, 10.0).to_radians();
            }
            DcMenuItemKind::ShakeFreqHz => {
                let s = self.core.settings_mut();
                s.shake_freq_hz = (s.shake_freq_hz + d * 0.2).clamp(0.0, 20.0);
            }
            DcMenuItemKind::ShakeMode => {
                let s = self.core.settings_mut();
                s.shake_mode = DcShakeMode::from_i32(s.shake_mode as i32 + dir);
            }
            DcMenuItemKind::ShakeCarDistThres => {
                let s = self.core.settings_mut();
                s.shake_car_dist_thres = (s.shake_car_dist_thres + d * 0.2).clamp(0.0, 20.0);
            }
            DcMenuItemKind::CarSoundInternals => {
                let s = self.core.settings_mut();
                s.set_internals_sound = !s.set_internals_sound;
            }
            DcMenuItemKind::AmbientSelect => {
                self.core.ambient_sound =
                    DcAmbientSound::from_i32(self.core.ambient_sound as i32 + dir);
            }
            DcMenuItemKind::PidParam(idx) => {
                let s = self.core.settings_mut();
                let target = match idx {
                    0 => &mut s.pid_rot_x.kp,
                    1 => &mut s.pid_rot_x.kd,
                    2 => &mut s.pid_rot_x.a_max,
                    3 => &mut s.pid_rot_z.kp,
                    4 => &mut s.pid_rot_z.kd,
                    5 => &mut s.pid_rot_z.a_max,
                    6 => &mut s.pid_pos_x.kp,
                    7 => &mut s.pid_pos_x.kd,
                    8 => &mut s.pid_pos_x.a_max,
                    9 => &mut s.pid_pos_y.kp,
                    10 => &mut s.pid_pos_y.kd,
                    _ => &mut s.pid_pos_y.a_max,
                };
                *target = (*target + d * 1.0).clamp(0.0, 500.0);
            }
            _ => {}
        }
    }

    /// Builds the complete render-ready [`DcOverlaySnapshot`] (`0x10024670`, `0x10054e70..0x1008e1f0`).
    #[must_use]
    pub fn build_overlay_snapshot(
        &self,
        in_frontend_dc_page: bool,
        clean_video: bool,
    ) -> DcOverlaySnapshot {
        if clean_video {
            return DcOverlaySnapshot::default();
        }
        let c = &self.core;
        // Exact `DirectorsCut.dll!0x10024673..0x1002467a` (`DrawOverlay`, `REG-A4-3`): when
        // `!is_enabled`, suppress all in-stage overlays (including any residual toast/tutorial/help)
        // while keeping the FrontEnd Plugins->Directors Cut backdrop (`0x10028520`) intact.
        if !c.config.is_enabled {
            return DcOverlaySnapshot {
                active: in_frontend_dc_page,
                menu_background_opacity: c.config.menu_background_opacity,
                frontend_plugin_backdrop: in_frontend_dc_page,
                ..DcOverlaySnapshot::default()
            };
        }
        let hk = &c.hotkeys;

        let shortcuts_footer = if c.active && c.show_main_menu {
            vec![
                (hk.display(DcHotkeyAction::ChangeCamNext), "Switch to next Cam".to_string()),
                (hk.display(DcHotkeyAction::SetCamMode), "Toggle Cam Mode".to_string()),
                (hk.display(DcHotkeyAction::ToggleShowMainMenu), "Show / Hide Menu".to_string()),
                (hk.display(DcHotkeyAction::ToggleShowHelp), "Show / Hide Help".to_string()),
                (hk.display(DcHotkeyAction::ToggleShowHotkeys), "Show / Hide Hotkeys".to_string()),
            ]
        } else {
            Vec::new()
        };

        let main_menu = if c.active && c.show_main_menu && !self.tutorial.active {
            let menu_id = self.active_menu_id();
            let raw_rows = self.build_menu_rows(menu_id);
            let sel = self.active_menu_selected().min(raw_rows.len().saturating_sub(1));
            let tooltip = raw_rows.get(sel).map(|r| r.tooltip.clone()).unwrap_or_default();
            let rows = raw_rows
                .into_iter()
                .enumerate()
                .map(|(i, r)| DcRenderMenuRow {
                    label: r.label,
                    value: r.value,
                    enabled: r.enabled,
                    selected: i == sel,
                })
                .collect();
            Some(DcRenderMenuPanel {
                title: menu_id.title().to_string(),
                rows,
                tooltip,
            })
        } else {
            None
        };

        let help_or_hotkeys = if self.tutorial.active {
            None
        } else if c.show_help {
            Some(self.build_help_panel())
        } else if c.show_hotkeys {
            Some(self.build_hotkeys_panel())
        } else {
            None
        };

        let tutorial = self.tutorial.active.then(|| self.build_tutorial_panel());
        let tut_fov_near = tutorial.as_ref().is_some_and(|t| t.show_fov_near_example);
        let tut_compass = tutorial.as_ref().is_some_and(|t| t.show_compass_example);

        DcOverlaySnapshot {
            active: c.active || tutorial.is_some() || help_or_hotkeys.is_some() || c.toast.is_some() || in_frontend_dc_page,
            menu_background_opacity: c.config.menu_background_opacity,
            mode_badge: c.mode_badge_visible().then(|| c.run_mode()),
            main_menu,
            shortcuts_footer,
            fov_near_hud: ((c.active && c.fov_near_hud_timer_s > 0.0) || tut_fov_near)
                .then_some((c.pose.fov_deg, c.pose.effective_near)),
            compass: ((c.active && c.show_compass && c.run_mode() == DcRunMode::Setup) || tut_compass)
                .then_some((c.pose.compass_angle_deg, c.pose.car_distance_m)),
            toast: c.toast.as_ref().filter(|t| t.is_active()).map(|t| t.message.clone()),
            debug_data: (c.active && c.show_debug_data).then(|| c.debug_telemetry()),
            help_or_hotkeys,
            tutorial,
            frontend_plugin_backdrop: in_frontend_dc_page && !c.memorial_active,
            memorial_scene_zero_overlay: in_frontend_dc_page
                && c.memorial_active
                && c.memorial_scene_idx == 0,
        }
    }

    fn build_help_panel(&self) -> DcRenderHelpPanel {
        if !self.core.active {
            return DcRenderHelpPanel {
                title: "StudioInterface Help".to_string(),
                lines: vec![
                    format!(
                        "Press {} in Replay mode to activate Directors Cut.",
                        self.core.hotkeys.display(DcHotkeyAction::ChangeCamNext)
                    ),
                    format!(
                        "Press {} anytime in Replay or Practice to toggle Freecam.",
                        self.core.hotkeys.display(DcHotkeyAction::ToggleFreecam)
                    ),
                    "Press RBR Change Camera to deactivate Directors Cut.".to_string(),
                ],
            };
        }
        let (title, sec, key) = match self.core.active_cam {
            DcCameraId::Freecam => (
                format!("Freecam ({}) Help", self.core.config.freecam_type.label()),
                "freecamMenu",
                "help",
            ),
            DcCameraId::Roadside => ("Roadside Cam Help".to_string(), "roadsideCamMenu", "help1"),
            DcCameraId::AutoStage => ("Auto Stage Cam Help".to_string(), "autoStageCamMenu", "help"),
            DcCameraId::Cam360 => ("360 View Help".to_string(), "cam360Menu", "help"),
            DcCameraId::Chase => ("Chase Cam Help".to_string(), "chaseCamMenu", "help"),
            DcCameraId::Transition => ("Transition Cam Help".to_string(), "transitionCamMenu", "help"),
            DcCameraId::Onboard => ("Onboard Cam Help".to_string(), "onboardCamMenu", "help"),
            DcCameraId::Helmet => ("Head Cam Help".to_string(), "headCamMenu", "help"),
            DcCameraId::Recorder => ("Recorder Cam Help".to_string(), "recorderMenu", "help"),
        };
        let body = self.lang_tip(sec, key, "Use the menu and hotkeys to adjust this camera.");
        let mut lines: Vec<String> = body.lines().map(str::to_string).collect();
        if self.core.active_cam == DcCameraId::Roadside
            && let Some(note) = self
                .core
                .language
                .format_with_hotkeys("roadsideCamMenu", "help2", &self.core.hotkeys)
        {
            lines.push(String::new());
            lines.push("Important Note:".to_string());
            lines.extend(note.lines().map(str::to_string));
        }
        DcRenderHelpPanel { title, lines }
    }

    fn build_hotkeys_panel(&self) -> DcRenderHelpPanel {
        let hk = &self.core.hotkeys;
        let lines = DcHotkeyAction::ALL
            .iter()
            .map(|&a| format!("{:<26} : {}", a.toml_section(), hk.display(a)))
            .collect();
        DcRenderHelpPanel {
            title: "Directors Cut Shortcuts".to_string(),
            lines,
        }
    }

    fn build_tutorial_panel(&self) -> DcRenderTutorialPanel {
        let idx = self.tutorial.page_idx.min(DC_TUTORIAL_PAGE_COUNT - 1);
        let t = |key: &str, fb: &str| self.lang_tip("tutorial", key, fb);
        let (title, body) = match idx {
            0 => (
                "Welcome Screen",
                format!(
                    "{}\n\n{}",
                    t("pageWelcome1", "Welcome to RBR Directors Cut."),
                    t("pageWelcome2", "Press SPACE to continue.")
                ),
            ),
            1 => (
                "Important Notes on using RBR Directors Cut",
                "No Modifications Allowed\n\
                 Direct modification, decompilation, or reverse engineering of the software is strictly prohibited.\n\n\
                 RallySimFans plugin compatibility note\n\
                 This plugin should only be used with RallySimFans, where its compatibility has been tested and guaranteed.\n\n\
                 No Unauthorized Distribution or Commercial Use\n\
                 Redistribution, sale, or commercial exploitation of the software without prior written consent is not allowed.\n\n\
                 Modding Etiquette\n\
                 Do not use graphic mods that alter the original appearance of third-party stages or vehicles if the original creators do not want these modifications.\n\n\
                 Proper Attribution\n\
                 If your videos could imply that you or someone associated with you created third - party content, it's crucial to clearly attribute the original creators to avoid any confusion regarding authorship."
                    .to_string(),
            ),
            2 => (
                "Controlling the Replay (Pacenote Plugin)",
                format!(
                    "{}\n\n{}\n\n{}",
                    t("pagePagenotePlugin1", "Use Pacenote Plugin or Replay controls."),
                    t("pagePagenotePlugin2", "Pause/scrub freely during replay."),
                    t("pagePagenotePlugin3", "Pause the replay while completing this tutorial.")
                ),
            ),
            3 => (
                "Activate Directors Cut",
                t("pageEnableDisable", "Press {CHANGE_CAM_NEXT} in replay to activate Directors Cut."),
            ),
            4 => (
                "Directors Cut Main Menu",
                t("pageMainMenu1", "Use arrow keys to navigate menus and {TOGGLE_SHOW_MAIN_MENU} to toggle."),
            ),
            5 => (
                "Directors Cut Camera Modes",
                t("pageCameraModes", "Toggle Setup and Action modes with {SET_CAM_MODE}."),
            ),
            6 => (
                "Fov and Near Adjustments",
                format!(
                    "{}\n\n{}",
                    t("pageHudFovNear1", "Adjust FOV with Ctrl + Mouse Wheel."),
                    t("pageHudFovNear2", "Adjust Near plane with Ctrl + Shift + Mouse Wheel.")
                ),
            ),
            7 => (
                "Car Compass HUD",
                t("pageCarCompass", "Toggle Car Compass in Setup mode with {TOGGLE_SHOW_COMPASS}."),
            ),
            8 => (
                "Directors Cut Help Menu",
                t("pageHelp", "Press {TOGGLE_SHOW_HELP} anytime for camera help."),
            ),
            _ => (
                "Special thanks",
                format!(
                    "Congratulation! You've made it!\n\n{}\n\nMade by\nMister Arek\n\nSpecial Thanks\nmika-n\nWorkerBee\n\nThis software uses portions of RBR-PLUGIN-SDK application and other help\nand consultation from mika-n/www.RallySimFans.hu\nCopyright (c) 2024 Mister Arek - RBR Masterclass",
                    t("pageFinal", "Enjoy crafting your cinematic masterpieces!")
                ),
            ),
        };

        let example_menu = (idx == 4).then(|| DcRenderMenuPanel {
            title: "Tutorial Example".to_string(),
            rows: vec![
                DcRenderMenuRow {
                    label: "Example Value".to_string(),
                    value: format!("{:.0}", self.tutorial.example_value),
                    enabled: true,
                    selected: self.tutorial.example_selected == 0,
                },
                DcRenderMenuRow {
                    label: "Example Toggle".to_string(),
                    value: if self.tutorial.example_toggle { "On" } else { "Off" }.to_string(),
                    enabled: true,
                    selected: self.tutorial.example_selected == 1,
                },
                DcRenderMenuRow {
                    label: "Example Action".to_string(),
                    value: String::new(),
                    enabled: true,
                    selected: self.tutorial.example_selected == 2,
                },
            ],
            tooltip: "Use UP/DOWN to navigate, LEFT/RIGHT to adjust, ENTER to trigger.".to_string(),
        });

        let example_action_note = (idx == 4 && self.tutorial.example_action_message_shown)
            .then(|| "Very nice!\nTo hide this message,\npress the action item again.".to_string());

        DcRenderTutorialPanel {
            page_idx: idx,
            page_count: DC_TUTORIAL_PAGE_COUNT,
            title: title.to_string(),
            body,
            show_pacenote_illustration: idx == 2,
            show_compass_example: idx == 7,
            show_fov_near_example: idx == 6,
            example_menu,
            example_action_note,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};

    fn test_car() -> DcCarSample {
        DcCarSample {
            origin_phys: Vec3::ZERO,
            orientation_phys: Quat::IDENTITY,
            stage_dist_m: 0.0,
        }
    }

    #[test]
    fn hotkey_manager_keyup_fire_500ms_50ms_repeat_and_focus_loss() {
        let tmp = std::env::temp_dir().join(format!(
            "rbr_dc_ui_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        let mut ctl = DcController::new(DcPaths::new(None, &tmp));
        let car = test_car();
        // Press TAB with `skip_tutorial == false`: KeyDown does NOT fire (`0x1004f090`/`0x1004f340`),
        // KeyUp opens 10-page Tutorial (`0x1008df50`).
        assert!(ctl.on_key_down(dc_vk::TAB, false, true));
        assert!(!ctl.tutorial.active && !ctl.core.active);
        assert!(ctl.on_key_up(dc_vk::TAB, &car, None, 41, true, false));
        assert!(ctl.tutorial.active && !ctl.core.active);

        // Once tutorial is skipped/completed, TAB KeyDown still does not fire and KeyUp fires CHANGE_CAM_NEXT.
        ctl.tutorial.active = false;
        ctl.core.config.skip_tutorial = true;
        assert!(ctl.on_key_down(dc_vk::TAB, false, true));
        assert!(!ctl.core.active);
        assert!(ctl.on_key_up(dc_vk::TAB, &car, None, 41, true, false));
        assert!(ctl.core.active);

        // Open main menu with H
        ctl.on_key_down(0x48, false, true);
        ctl.on_key_up(0x48, &car, None, 41, true, false);
        assert!(ctl.core.show_main_menu);

        // Hold RIGHT on FOV row -> 0 repeats at 400ms, 1 repeat at 500ms, +2 repeats at 600ms
        ctl.hotkeys_mgr.on_key_down(dc_vk::RIGHT);
        assert!(ctl.hotkeys_mgr.tick_repeats(0.40).is_empty());
        assert_eq!(ctl.hotkeys_mgr.tick_repeats(0.11).len(), 1);
        assert_eq!(ctl.hotkeys_mgr.tick_repeats(0.10).len(), 2);

        // Focus loss releases held keys cleanly
        ctl.on_focus_lost();
        assert!(!ctl.hotkeys_mgr.is_key_down(dc_vk::RIGHT));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn recorder_rerecord_disabled_without_recording_and_tutorial_10_pages() {
        let mut ctl = DcController::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_ui_test")));
        let car = test_car();
        ctl.core.activate_camera(DcCameraId::Recorder, &car, None, true);
        let rows = ctl.build_menu_rows(DcMenuId::CameraRoot(DcCameraId::Recorder));
        let re_rec = rows
            .iter()
            .find(|r| r.kind == DcMenuItemKind::RecReRecordRotFov)
            .expect("re-record row");
        assert!(!re_rec.enabled, "Re-Record must be disabled when no recording exists (0x10083410)");

        // Tutorial walks all 10 pages cleanly
        ctl.tutorial.start();
        for p in 0..9 {
            let snap = ctl.build_overlay_snapshot(false, false);
            let tut = snap.tutorial.expect("tutorial visible");
            assert_eq!(tut.page_idx, p);
            if p == 4 {
                assert!(tut.example_menu.is_some());
            }
            assert!(!ctl.tutorial.advance());
        }
        assert!(ctl.tutorial.advance());
        assert!(!ctl.tutorial.active);
    }

    #[test]
    fn t4c_checkpoint_l2_alt_matching_driving_gates_menus_and_tutorial_parity() {
        let mut ctl = DcController::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_ui_t4c")));
        let car = test_car();
        ctl.core.config.skip_tutorial = true;
        ctl.core.config.log_key_press_action = true;

        // T4C-L2-3: Alt+* user-rebound hotkey must match `b.alt == alt`
        ctl.core.hotkeys.set(
            DcHotkeyAction::ToggleFreecam,
            rbr_formats::directorscut::DcKeyBinding::with_alt(dc_vk::F9, false, false, true),
        );
        ctl.on_key_down(dc_vk::F9, false, false);
        assert!(!ctl.on_key_up(dc_vk::F9, &car, None, 41, false, false), "bare F9 must not fire Alt+F9");
        ctl.hotkeys_mgr.on_key_down(dc_vk::ALT);
        assert!(ctl.on_key_down(dc_vk::F9, false, false));
        assert!(ctl.on_key_up(dc_vk::F9, &car, None, 41, false, false), "Alt+F9 must fire");
        ctl.hotkeys_mgr.on_key_up(dc_vk::ALT);
        assert!(ctl.core.active);

        // T4C-L2-3 & REG1-L2-2: Driving F9 Freecam must NOT allow F1/F2/F3 or TAB/Shift+TAB switching
        ctl.on_key_down(dc_vk::F1, false, false);
        assert!(!ctl.on_key_up(dc_vk::F1, &car, None, 41, false, false));
        assert!(!ctl.core.show_help);
        ctl.on_key_down(dc_vk::F2, false, false);
        assert!(!ctl.on_key_up(dc_vk::F2, &car, None, 41, false, false));
        assert!(!ctl.core.show_hotkeys);
        assert!(!ctl.wants_vk_now(dc_vk::F3, false, false));
        assert!(!ctl.wants_vk_now(dc_vk::TAB, false, false));
        assert!(!ctl.on_key_down(dc_vk::F3, false, false));
        assert!(!ctl.on_key_up(dc_vk::F3, &car, None, 41, false, false));
        assert!(!ctl.core.show_compass, "F3 must not toggle Car Compass in Driving");
        assert!(!ctl.on_key_down(dc_vk::TAB, false, false));
        // Rebinding ToggleShowCompass to F7 (with RunDbgFunction unbound) must NOT claim F7 in Driving Freecam
        ctl.core.hotkeys.set(
            DcHotkeyAction::RunDbgFunction,
            rbr_formats::directorscut::DcKeyBinding::new(0, false, false),
        );
        ctl.core.hotkeys.set(
            DcHotkeyAction::ToggleShowCompass,
            rbr_formats::directorscut::DcKeyBinding::new(dc_vk::F7, false, false),
        );
        assert!(!ctl.wants_vk_now(dc_vk::F7, false, false));
        ctl.core.hotkeys.set(
            DcHotkeyAction::RunDbgFunction,
            DcHotkeyAction::RunDbgFunction.default_binding(),
        );
        ctl.core.hotkeys.set(
            DcHotkeyAction::ToggleShowCompass,
            DcHotkeyAction::ToggleShowCompass.default_binding(),
        );
        // Group 2 (`in_frontend_dc_page = true`) F7 must only be consumed when memorial_active
        assert!(!ctl.core.memorial_active);
        assert!(!ctl.wants_vk_now(dc_vk::F7, true, false));
        ctl.hotkeys_mgr.on_key_down(dc_vk::F7);
        assert!(
            !ctl.on_key_up(dc_vk::F7, &car, None, 41, false, true),
            "Group 2 F7 must not fire when memorial_active == false"
        );
        ctl.core.memorial_active = true;
        assert!(ctl.wants_vk_now(dc_vk::F7, true, false));
        assert!(ctl.on_key_down(dc_vk::F7, true, false));
        assert!(
            ctl.on_key_up(dc_vk::F7, &car, None, 41, false, true),
            "Group 2 F7 must fire when memorial_active == true"
        );
        ctl.core.memorial_active = false;
        ctl.core.show_main_menu = true;
        ctl.hotkeys_mgr.logged_actions.clear();
        ctl.on_key_down(dc_vk::RIGHT, false, false);
        assert!(ctl.on_key_up(dc_vk::RIGHT, &car, None, 41, false, false));
        assert_eq!(ctl.core.active_cam, DcCameraId::Freecam, "CameraSelect in Driving must stay on Freecam");
        assert_eq!(
            ctl.hotkeys_mgr.logged_actions.last().map(String::as_str),
            Some("Action on Key 39 press triggered!"),
            "Group 0 menu nav must log"
        );

        // T4C-L2-5: FreecamAdvanced vs FreecamAdjustments split (no EsdfMoveSpeed row)
        let fc_adv = ctl.build_menu_rows(DcMenuId::FreecamAdvanced);
        assert_eq!(fc_adv.len(), 7);
        assert!(fc_adv.iter().all(|r| r.label != "ESDF Speed"));
        let fc_adj = ctl.build_menu_rows(DcMenuId::FreecamAdjustments);
        assert_eq!(fc_adj.len(), 5);
        assert_eq!(fc_adj[0].label, "Mouse Settings");
        assert_eq!(fc_adj[1].label, "Legacy Settings");
        assert_eq!(fc_adj[2].label, "ESDF Settings");
        assert_eq!(fc_adj[3].label, "XBOX Settings");
        assert_eq!(fc_adj[4].label, "Back");

        // T4C-L2-6: Spot-check exact submenu labels & precisions + Chase Height -> framing_pos.z
        let esdf = ctl.build_menu_rows(DcMenuId::FreecamEsdf);
        assert_eq!(esdf[0].label, "Sensitivity Front/Back");
        assert_eq!(esdf[3].label, "Left/Right Max Speed [m/s]");
        let mouse = ctl.build_menu_rows(DcMenuId::MouseSettings);
        assert_eq!(mouse[0].label, "Sensitivity [%]");
        assert_eq!(mouse[1].label, "Speed Sensitivity [%]");
        let smooth = ctl.build_menu_rows(DcMenuId::Smoothing);
        assert_eq!(smooth[0].label, "Smoothing Rotation");
        let offsets = ctl.build_menu_rows(DcMenuId::CarOffsets);
        assert_eq!(offsets[0].label, "Lateral offset [m]");
        let framing = ctl.build_menu_rows(DcMenuId::FramingSettings);
        assert_eq!(framing[3].label, "Position Left / Right [m]");
        let head = ctl.build_menu_rows(DcMenuId::HeadPosition);
        assert_eq!(head[0].label, "Move left/right [m]");
        // Chase "Height [m]" (`0x1005ef76` / `"%.2f"` `0x10072540`) binds `framing_pos.z`
        // with 2-decimal display & [-1, 10] clamp.
        ctl.core.activate_camera(DcCameraId::Chase, &car, None, true);
        ctl.sync_root_menu();
        let chase_rows = ctl.build_menu_rows(DcMenuId::CameraRoot(DcCameraId::Chase));
        let (h_idx, h_row) = chase_rows
            .iter()
            .enumerate()
            .find(|(_, r)| r.kind == DcMenuItemKind::ChaseHeight)
            .expect("chase height row");
        assert_eq!(h_row.label, "Height [m]");
        assert_eq!(h_row.value, "-0.15"); // -0.15 formatted to 2 decimals ("%.2f")
        ctl.menu_stack[0].1 = h_idx;
        ctl.menu_adjust_selected(1, &car, None, true);
        assert!((ctl.core.settings().framing_pos.z - (-0.10)).abs() < 1e-5);

        // T4C-L2-7: Tutorial Page 2/3/6/7/8/9/10 titles, bodies, and live Page 7/8 HUD
        ctl.core.deactivate();
        ctl.core.pose.fov_deg = 47.3;
        ctl.core.pose.effective_near = 0.25;
        ctl.core.pose.compass_angle_deg = 19.5;
        ctl.core.pose.car_distance_m = 63.0;
        ctl.tutorial.start();
        ctl.tutorial.page_idx = 1;
        let snap2 = ctl.build_overlay_snapshot(false, false);
        let t2 = snap2.tutorial.unwrap();
        assert_eq!(t2.title, "Important Notes on using RBR Directors Cut");
        assert!(t2.body.contains("No Modifications Allowed") && t2.body.contains("Proper Attribution"));
        ctl.tutorial.page_idx = 6;
        let snap7 = ctl.build_overlay_snapshot(false, false);
        assert_eq!(snap7.fov_near_hud, Some((47.3, 0.25)));
        ctl.tutorial.page_idx = 7;
        let snap8 = ctl.build_overlay_snapshot(false, false);
        assert_eq!(snap8.compass, Some((19.5, 63.0)));
        ctl.tutorial.page_idx = 9;
        let snap10 = ctl.build_overlay_snapshot(false, false);
        let t10 = snap10.tutorial.unwrap();
        assert_eq!(t10.title, "Special thanks");
        assert!(t10.body.contains("Congratulation! You've made it!") && t10.body.contains("Mister Arek") && t10.body.contains("WorkerBee"));
    }

    #[test]
    fn full_game_outer_r1_a4_6_disabled_plugin_consumes_zero_input_and_ticks() {
        let mut ctl = DcController::new(DcPaths::new(None, std::path::Path::new("out/tmp/dc_ui_a4_o1_6")));
        ctl.core.config.skip_tutorial = false;
        let car = DcCarSample {
            origin_phys: Vec3::ZERO,
            orientation_phys: glam::Quat::IDENTITY,
            stage_dist_m: 0.0,
        };
        // Pre-activate every overlay/runtime state and hold a hotkey before disabling (`REG-A4-3`/`REG-A4-4`).
        ctl.core.activate_camera(DcCameraId::Freecam, &car, None, true);
        assert!(ctl.on_key_down(dc_vk::F9, false, true));
        assert!(ctl.hotkeys_mgr.is_key_down(dc_vk::F9));
        ctl.tutorial.active = true;
        ctl.core.memorial_active = true;
        ctl.core.push_toast("Pre-existing toast", 5.0);

        // Disable plugin: before tick, `build_overlay_snapshot` must already suppress in-stage overlays
        // (`REG-A4-3`), while preserving the FrontEnd plugin backdrop (`0x10028520`).
        ctl.core.config.is_enabled = false;
        assert!(!ctl.build_overlay_snapshot(false, false).active);
        let fe_snap = ctl.build_overlay_snapshot(true, false);
        assert!(fe_snap.active && fe_snap.frontend_plugin_backdrop && fe_snap.toast.is_none());

        assert!(!ctl.wants_vk_now(dc_vk::F9, false, true));
        assert!(!ctl.wants_vk_now(dc_vk::TAB, false, true));
        assert!(!ctl.on_key_down(dc_vk::F9, false, true));
        assert!(!ctl.on_key_up(dc_vk::F9, &car, None, 41, true, false));
        assert!(!ctl.on_key_down(dc_vk::F9, true, false));
        assert!(!ctl.on_key_up(dc_vk::F9, &car, None, 0, false, true));

        // REG-A4-R2-1: Hold a fresh DC hotkey AFTER `on_key_up` (which already called `release_all_keys`)
        // so the assertion after `ctl.tick(...)` discriminates `DcController::tick`'s own release!
        ctl.hotkeys_mgr.on_key_down(dc_vk::LEFT);
        assert!(
            ctl.hotkeys_mgr.is_key_down(dc_vk::LEFT),
            "REG-A4-R2-1: precondition — LEFT must be held immediately before ctl.tick"
        );

        // Actually run `ctl.tick(...)` (`REG-A4-4`): must deactivate core, tutorial, memorial,
        // release held keys, and clear toast!
        let ctx = DcFrameContext {
            dt_s: 1.0 / 60.0,
            replay_time_s: 1.0,
            replay_speed: 1.0,
            replay_paused: false,
            is_replay: true,
            is_driving_or_replay: true,
            is_btb_stage: false,
            stage_id: 41,
            car_slot: 0,
            aspect: 16.0 / 9.0,
            window_focused: true,
            car,
            car_chase_offset: None,
            car_helmet_ahead: None,
            car_autofov_ahead: None,
        };
        ctl.tick(&ctx, DcFreecamInput::default(), None);
        assert!(!ctl.core.active, "REG-A4-4: tick with !is_enabled must deactivate core");
        assert!(!ctl.tutorial.active, "REG-A4-4: tick with !is_enabled must close tutorial");
        assert!(!ctl.core.memorial_active, "REG-A4-4: tick with !is_enabled must clear memorial_active");
        assert!(
            !ctl.hotkeys_mgr.is_key_down(dc_vk::LEFT),
            "REG-A4-R2-1: tick with !is_enabled must release held DC hotkeys"
        );
        assert!(ctl.core.toast.is_none(), "REG-A4-3: tick with !is_enabled must clear residual toast");
        assert!(!ctl.build_overlay_snapshot(false, false).active);
    }
}
