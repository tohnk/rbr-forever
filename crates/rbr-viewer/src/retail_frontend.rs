//! Authentic retail Warthog `CFrontEndDaemon` page-stack state machine, `.dls` camera cuts,
//! modal popups (`CMessageBoxDaemon`), `COnScreenKeyboard`, `0.07 s` repeat debounce, and
//! `RetailFrontendView` builder for `rbr-viewer`.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` and `Plugins/NGP.dll`:
//! - `0x005601e0` / `0x00560850` / `0x005647a0`: `CFrontEndDaemon` 133-page graph & 9-item `FE[0]`
//! - `0x00581850..0x00582050`: `CMenuDaemon` parent-linked page stack & action VM
//! - `0x0058dc60`: 77-case `CMessageBoxDaemon` modal dispatcher (`0x0a` Confirm Exit, `0x39` Unsaved Setup)
//! - `0x0057ce90..0x0057d7bf`: `COnScreenKeyboard` 45-key grid & direct 7-bit ASCII input
//! - `0x004502aa` (`0x0072c07c`): `0.07 s` (70 ms) menu key auto-repeat debounce
//! - `0x0074c038` / `0x00540930`: `0.06 s` cursor slide & `0.28 s` backdrop clip wipe
//! - `0x0053f7d0`: `CScreenshotUI` 25 classic stage screenshots (`0x520..=0x538`)
//! - `0x004a86e0`: 8-slot `CView` retail menu palette (`Misc\Colors.ini` + fallbacks)
//!
//! Provenance: rbr_sse_non4gb:0x005601e0, rbr_sse_non4gb:0x00560850, rbr_sse_non4gb:0x005647a0, rbr_sse_non4gb:0x00581850, rbr_sse_non4gb:0x00582050, rbr_sse_non4gb:0x0058dc60, rbr_sse_non4gb:0x0057ce90, rbr_sse_non4gb:0x004502a0, rbr_sse_non4gb:0x0053f7d0, rbr_sse_non4gb:0x004a86e0

use std::collections::HashMap;

use rbr_audio::UiSfxKind;
use rbr_formats::catalog::{CatalogStage, StageFormatKind};
use rbr_formats::credits::CreditsLineStyle;
use rbr_formats::generic_bnk::{RetailMenuColors, menu_sprites};
use rbr_formats::locale::LocaleCode;
use rbr_formats::profile::DriverProfile;
use rbr_formats::splash::track_id_from_stage_spec;
use rbr_gameplay::format_stage_time;
use rbr_render::{
    MenuDetailLine, MenuPanelView, MenuTab, MenuTone, OSK_KEY_COUNT, OSK_KEY_SPECS,
    RETAIL_CURSOR_SLIDE_S, RETAIL_KEY_REPEAT_DEBOUNCE_S, RETAIL_PANEL_WIPE_S, RetailFrontendView,
    RetailMenuHit, RetailMenuItem, RetailMenuItemKind, RetailModalDialog, RetailOnScreenKeyboard,
    RetailPageLayoutKind, RetailRightPanel, osk_navigate, retail_menu_hit_test,
};
use winit::keyboard::KeyCode;

use crate::menu::{
    ActiveRunMode, ControlsSubPage, GarageSubPage, LauncherMenu, MenuCommand,
    RETAIL_TYRE_COMPOUND_LABELS, RallySubPage,
};

/// Official 7 Richard Burns Challenge stages in `Misc/rbctimes.ini` (`FE[15]`).
pub const RBC_OFFICIAL_STAGE_IDS: [u32; 7] = [13, 22, 33, 41, 53, 62, 71];

/// Quick Rally country buckets (`FE[3]`, `RBR!0x00562140`): exact 6 retail countries.
/// RSF/BTB stages are accessed authentically via `Options -> Plugins -> RBR_RX` (`category_idx = 6`).
const QUICK_RALLY_CATEGORIES: [(&str, &str, Option<usize>); 6] = [
    ("C_GREATB", "GREAT BRITAIN", Some(menu_sprites::RALLY_EMBLEMS[0])),
    ("C_JAPAN", "JAPAN", Some(menu_sprites::RALLY_EMBLEMS[1])),
    ("C_FINLAND", "FINLAND", Some(menu_sprites::RALLY_EMBLEMS[2])),
    ("C_USA", "USA", Some(menu_sprites::RALLY_EMBLEMS[3])),
    ("C_FRANCE", "FRANCE", Some(menu_sprites::RALLY_EMBLEMS[4])),
    ("C_AUS", "AUSTRALIA", Some(menu_sprites::RALLY_EMBLEMS[5])),
];

/// Car class filter buckets for keyboard `ArrowLeft`/`ArrowRight` browsing across 108+ RSF cars.
const CAR_CLASS_FILTERS: [&str; 6] = ["ALL", "WRC", "RALLY2", "RALLY3/4", "GRP A/B", "OTHER"];

/// Destination after the standalone pre-stage retail `Transmission` screen (`FE[11]` `0x00562670`,
/// `FE[16]` `0x005a7610`, Rally School `0x005a2a00`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TransmissionTarget {
    QuickRally,
    Rbc,
    School { advanced: bool },
}

/// Retail `FE[116]` (`0x0055d220` + NGP `EHANDBRAKE`/`CLUTCH`) input filter channel selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FilterChannel {
    Steer,
    Throttle,
    Footbrake,
    Handbrake,
    Clutch,
}

/// Authentic `CFrontEndDaemon` page identifiers (`rbr_sse_non4gb:0x00560850`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RetailPageId {
    /// `FE[82]` Select Profile (boot entry `0x005601e0`).
    SelectProfile,
    /// `FE[0]` Main Menu (exact 9 retail items `0x005647a0`).
    MainMenu,
    /// `FE[18]` Rally School Hub (`Basic Driving`, `Advanced Technique`; `0x005a3de0`).
    RallySchoolHub,
    /// `FE[19]` (`advanced=false`: B1..B6) / `FE[20]` (`advanced=true`: A1..A12).
    RallySchoolLessons { advanced: bool },
    /// `FE[3]` Quick Rally Country Select (exact 6 retail countries `0x00562140`).
    QuickRallyCountry,
    /// `FE[4..9]` Quick Rally Stage Select (and `RBR_RX` BTB stage list for `category_idx = 6`).
    QuickRallyStage { category_idx: usize },
    /// `FE[10]` Quick Rally Weather (`W_NICE`, `W_RANDOM`, `W_BAD`; `0x005628e0`).
    QuickRallyWeather,
    /// `FE[2]` Quick Rally Car Select.
    QuickRallyCar,
    /// Standalone retail `Transmission` screen (`FE[11]` `0x00562670` / `FE[16]` `0x005a7610` / School `0x005a2a00`).
    TransmissionSelect { target: TransmissionTarget },
    /// `FE[12]` Quick Rally Pre-Stage Setup (exact 5 retail items `0x00563f60`).
    QuickRallySetup,
    /// `FE[26]` / `FE[36]` Rally Season Hub / Service Park Hub.
    RallySeasonHub,
    /// `FE[80]` Service Park Repair (`Driveline/repair_car`).
    ServiceParkRepair,
    /// `FE[86..88]` Service Park Tyre / Weather Forecast (`Driveline/weather_report`).
    ServiceParkTyres,
    /// `FE[57]`/`FE[58]` Multiplayer / Hotseat Hub.
    MultiplayerHub,
    /// `FE[13]` Richard Burns Challenge Welcome.
    RbcWelcome,
    /// `FE[15]` Richard Burns Challenge Stage Select (7 official `Misc/rbctimes.ini` stages).
    RbcStageSelect,
    /// `FE[14]` Richard Burns Challenge Car Select.
    RbcCarSelect,
    /// `FE[17]` Richard Burns Challenge Pre-Stage Setup (exact 3 retail items `0x005a7ec0`).
    RbcSetup,
    /// `FE[81]` Driver Profile Hub (`LD_PROFILE`, `SV_PROFILE`, `LD_REPLAY`, `CONTINUE`; `0x005631f0`).
    DriverProfileHub,
    /// `FE[83]` Driver Profile Browser (`driverprofile2`).
    ProfileBrowser,
    /// `FE[85]` Load Replay Theater Browser.
    LoadReplay,
    /// `FE[126]` Quick Rally Load Pacecar Ghost Picker (`RBR!0x0056fed0`, `A6-O7-10`).
    LoadPacecar,
    /// `FE[110]` Options Main (exact 7 retail items `0x005936f0`: Screen, Audio, Controls, Pacenotes, Gears, Defaults, Plugins).
    OptionsMain,
    /// `FE[111]` Screen Options (`DIGIDASH`, `DIGIDASH_SZ`, `CHKP_TIMES`, NGP `LANGUAGE`; `0x00594820` + `NGP!0x10022d80`).
    OptionsScreen,
    /// `FE[1]` UI `bstrings` Language Selection (`RBR!0x00593250`, `NGP!0x10022d80`, `A6-O7-8`).
    OptionsLanguage,
    /// `FE[124]` Co-Driver Speech Language Selection (`[0x01660e30]`, `RBR!0x005968a0`, `A6-O7-8`).
    OptionsPacenoteLanguage,
    /// `FE[112]` Audio 6-Channel Mixer & `OSND_INCAR` (`0x00595690`).
    OptionsAudio,
    /// `FE[114]` Controls Hub (`FILT_SETT`, `CONT_CONFIG`, `FRCFEEDBK`; `0x00593a50`).
    OptionsControlsHub,
    /// `FE[116]` Input Filter Channel Hub (`I_STEER`, `I_THROTTLE`, `I_FOOTBRAKE`, `EHANDBRAKE`, `CLUTCH`; `0x0055d220`).
    OptionsFilterHub,
    /// `FE[117..119]` Per-Channel Input Filter Editor (`0x0055f140` Steer / `0x0055f7d0` Pedals).
    OptionsFilterEditor { channel: FilterChannel },
    /// `FE[115]` Controller Setup (`BindAction::ALL` key bindings only).
    OptionsKeyBindings,
    /// `FE[120]` Force Feedback Options (`FRCFEEDBK`, `STRENGTH`, `DIRECTION`, `FF_AUTOCENTER`, `FF_TEST`; `0x00595c60`).
    OptionsForceFeedback,
    /// `FE[124]` Pacenote Options (exact 9 retail items `0x005961f0`).
    OptionsPacenotes,
    /// `FE[127]` Gears Options (exact 4 retail items `0x00595220`: Def Gears, Neutral Lock, Gear Protection, Clutch Help).
    OptionsGears,
    /// `FE[132]` Options → Plugins List (`RBR_RX`, `NGP`, `PaceNote`, `RBRHUD / Display`, `RBRControls`, `Directors Cut`).
    PluginsList,
    /// `FE[131]` Active Plugin Host Page (`plugin_idx`: 0=RBR_RX, 1=NGP, 2=PaceNote, 3=DisplayPlugins, 4=RBRControls, 5=DirectorsCut).
    PluginHost { plugin_idx: usize },
    /// `FE[89]` Garage / Car Setup Hub (exact 9 retail items `0x00558c60`).
    GarageHub,
    /// Differential sub-hub under `FE[89]` (`Torque`, `Maps`).
    GarageDifferentialHub,
    /// Suspension sub-hub under `FE[89]` (exact 5 retail items `0x00556f70`: Dampers, Springs, Geometry F/R, Rollbars).
    GarageSuspensionHub,
    /// `FE[90..107]` Active Garage Live Setup Tweaker (`GarageSubPage`).
    GarageEditor,
    /// `FE[22]` `CCreditsDaemon` (`Misc/credz_E.txt` 28-page auto-advancing Credits).
    Credits,
}

/// Active modal confirmation action (`CMessageBoxDaemon` `0x0058dc60`).
#[allow(clippy::enum_variant_names)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RetailModalAction {
    ConfirmExit,
    ConfirmResetDefaults,
    ConfirmAbandonSeason,
    ConfirmUnsavedGarage,
}

#[derive(Debug, Clone)]
pub struct RetailModalState {
    pub action: RetailModalAction,
    pub title: String,
    pub body_lines: Vec<String>,
    pub buttons: Vec<String>,
    pub selected_btn: usize,
    pub hovered_btn: Option<usize>,
    pub icon_sprite: Option<usize>,
}

/// Target field edited by the retail `COnScreenKeyboard` (`0x0057ce90`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetailOskTarget {
    NewProfile,
    HotseatPlayerName(usize),
}

#[derive(Debug, Clone)]
pub struct RetailOskState {
    pub target: RetailOskTarget,
    pub title: String,
    pub input_text: String,
    pub max_len: usize,
    pub selected_key: usize,
    pub hovered_key: Option<usize>,
    pub lowercase: bool,
}

/// Complete `CFrontEndDaemon` state owned by [`LauncherMenu`].
#[derive(Debug, Clone)]
pub struct RetailFrontendState {
    pub enabled: bool,
    pub page_stack: Vec<RetailPageId>,
    pub page_selected: HashMap<RetailPageId, usize>,
    pub page_scroll: HashMap<RetailPageId, usize>,
    pub cursor_slot_anim: f32,
    pub backdrop_wipe_01: f32,
    pub key_repeat_cooldown_s: f32,
    pub hovered_item: Option<usize>,
    pub hovered_sub_tab: Option<usize>,
    pub modal: Option<RetailModalState>,
    pub osk: Option<RetailOskState>,
    pub palette: RetailMenuColors,
    pub car_class_filter: usize,
    pub rbc_stage_idx: usize,
    pub garage_dirty: bool,
    /// Optional explicit Service Park tyre compound override (`0..=6`, `FE[86..88]`).
    pub selected_tyre_compound: Option<usize>,
    /// Campaign `current_rally_idx` for which `selected_tyre_compound` was fitted (`R1-A6-7`),
    /// ensuring tyres fitted in one rally's Service Park never leak into subsequent rallies.
    pub selected_tyre_rally_idx: Option<usize>,
    pub pending_sfx: Vec<UiSfxKind>,
}

impl RetailFrontendState {
    #[must_use]
    pub fn new(palette: RetailMenuColors) -> Self {
        Self {
            enabled: false,
            page_stack: vec![RetailPageId::MainMenu],
            page_selected: HashMap::new(),
            page_scroll: HashMap::new(),
            cursor_slot_anim: 0.0,
            backdrop_wipe_01: 1.0,
            key_repeat_cooldown_s: 0.0,
            hovered_item: None,
            hovered_sub_tab: None,
            modal: None,
            osk: None,
            palette,
            car_class_filter: 0,
            rbc_stage_idx: 0,
            garage_dirty: false,
            selected_tyre_compound: None,
            selected_tyre_rally_idx: None,
            pending_sfx: Vec::new(),
        }
    }

    /// Clears any Service Park tyre compound override (`R1-A6-7`).
    pub fn clear_selected_tyre_compound(&mut self) {
        self.selected_tyre_compound = None;
        self.selected_tyre_rally_idx = None;
    }

    /// Returns the fitted Service Park tyre override only when it belongs to `current_rally_idx`.
    #[must_use]
    pub fn active_tyre_compound_for_rally(&self, current_rally_idx: Option<usize>) -> Option<usize> {
        let compound = self.selected_tyre_compound?;
        match (self.selected_tyre_rally_idx, current_rally_idx) {
            (Some(fitted_rally), Some(cur_rally)) if fitted_rally != cur_rally => None,
            _ => Some(compound),
        }
    }

    #[must_use]
    pub fn current_page(&self) -> RetailPageId {
        self.page_stack
            .last()
            .copied()
            .unwrap_or(RetailPageId::MainMenu)
    }

    pub fn set_root(&mut self, page: RetailPageId) {
        self.page_stack.clear();
        self.page_stack.push(page);
        self.backdrop_wipe_01 = 0.05;
        self.hovered_item = None;
        self.hovered_sub_tab = None;
        let sel = self.selected_for(page);
        self.cursor_slot_anim = sel as f32;
    }

    pub fn push_page(&mut self, page: RetailPageId) {
        if self.current_page() != page {
            self.page_stack.push(page);
        }
        self.backdrop_wipe_01 = 0.05;
        self.hovered_item = None;
        self.hovered_sub_tab = None;
        let sel = self.selected_for(page);
        self.cursor_slot_anim = sel as f32;
    }

    pub fn pop_page(&mut self) -> bool {
        if self.page_stack.len() > 1 {
            self.page_stack.pop();
            self.backdrop_wipe_01 = 0.05;
            self.hovered_item = None;
            self.hovered_sub_tab = None;
            let sel = self.selected_for(self.current_page());
            self.cursor_slot_anim = sel as f32;
            true
        } else {
            false
        }
    }

    #[must_use]
    pub fn selected_for(&self, page: RetailPageId) -> usize {
        self.page_selected.get(&page).copied().unwrap_or(0)
    }

    pub fn set_selected(&mut self, page: RetailPageId, idx: usize) {
        self.page_selected.insert(page, idx);
    }

    /// Advances retail animations (`0.06 s` crimson cursor slide, `0.28 s` backdrop wipe,
    /// `0.07 s` key-repeat debounce timer).
    pub fn tick(&mut self, dt_s: f32) {
        let dt = if dt_s.is_finite() && dt_s > 0.0 {
            dt_s.min(0.25)
        } else {
            0.0
        };
        if self.key_repeat_cooldown_s > 0.0 {
            self.key_repeat_cooldown_s = (self.key_repeat_cooldown_s - dt).max(0.0);
        }
        if self.backdrop_wipe_01 < 1.0 {
            self.backdrop_wipe_01 = (self.backdrop_wipe_01 + dt / RETAIL_PANEL_WIPE_S).min(1.0);
        }
        let target = self.selected_for(self.current_page()) as f32;
        let diff = target - self.cursor_slot_anim;
        if diff.abs() < 0.01 {
            self.cursor_slot_anim = target;
        } else {
            let max_step = (diff.abs().max(1.0)) * (dt / RETAIL_CURSOR_SLIDE_S);
            if diff.abs() <= max_step {
                self.cursor_slot_anim = target;
            } else {
                self.cursor_slot_anim += diff.signum() * max_step;
            }
        }
    }

    /// Returns `(dls_event_set, dls_event_name)` matching Warthog's retail `track-4_M.dls` (14 events)
    /// and `track-69_M.dls` (5 events) camera cuts (`rbr_sse_non4gb:0x005601e0`, `0x00560290`).
    #[must_use]
    pub fn desired_dls_camera(&self, in_service_park: bool) -> (&'static str, &'static str) {
        let page = self.current_page();
        if in_service_park {
            let ev = match page {
                RetailPageId::ServiceParkRepair => "repair_car",
                RetailPageId::ServiceParkTyres => "weather_report",
                RetailPageId::GarageHub
                | RetailPageId::GarageDifferentialHub
                | RetailPageId::GarageSuspensionHub
                | RetailPageId::GarageEditor => "tune_car",
                _ => "service_main",
            };
            return ("Driveline", ev);
        }
        let ev = match page {
            RetailPageId::SelectProfile => "main_menu",
            RetailPageId::MainMenu => "new_main",
            RetailPageId::Credits => "new_main2",
            RetailPageId::RallySchoolHub
            | RetailPageId::RallySchoolLessons { .. }
            | RetailPageId::TransmissionSelect {
                target: TransmissionTarget::School { .. },
            } => "RALLYSCHOOL",
            RetailPageId::QuickRallyCountry => "qr_select_rally",
            RetailPageId::QuickRallyStage { .. }
            | RetailPageId::QuickRallyWeather
            | RetailPageId::RbcStageSelect => "qr_select_stage",
            RetailPageId::QuickRallyCar
            | RetailPageId::QuickRallySetup
            | RetailPageId::RbcCarSelect
            | RetailPageId::TransmissionSelect {
                target: TransmissionTarget::QuickRally,
            } => "qr_carselect",
            RetailPageId::RallySeasonHub
            | RetailPageId::ServiceParkRepair
            | RetailPageId::ServiceParkTyres => "season_main",
            RetailPageId::MultiplayerHub => "multiplayer",
            RetailPageId::RbcWelcome
            | RetailPageId::RbcSetup
            | RetailPageId::TransmissionSelect {
                target: TransmissionTarget::Rbc,
            } => "richardburnschallenge",
            RetailPageId::DriverProfileHub => "driver_profile1",
            RetailPageId::ProfileBrowser
            | RetailPageId::LoadReplay
            | RetailPageId::LoadPacecar => "driverprofile2",
            RetailPageId::GarageHub
            | RetailPageId::GarageDifferentialHub
            | RetailPageId::GarageSuspensionHub
            | RetailPageId::GarageEditor => "car_tune",
            RetailPageId::OptionsMain
            | RetailPageId::OptionsScreen
            | RetailPageId::OptionsLanguage
            | RetailPageId::OptionsPacenoteLanguage
            | RetailPageId::OptionsAudio
            | RetailPageId::OptionsControlsHub
            | RetailPageId::OptionsFilterHub
            | RetailPageId::OptionsFilterEditor { .. }
            | RetailPageId::OptionsKeyBindings
            | RetailPageId::OptionsForceFeedback
            | RetailPageId::OptionsPacenotes
            | RetailPageId::OptionsGears
            | RetailPageId::PluginsList
            | RetailPageId::PluginHost { .. } => "options",
        };
        ("MainMenu", ev)
    }

    #[must_use]
    pub fn page_for_legacy_tab(tab: MenuTab) -> RetailPageId {
        match tab {
            MenuTab::SingleStage => RetailPageId::QuickRallyStage { category_idx: 7 },
            MenuTab::Rally => RetailPageId::RallySeasonHub,
            MenuTab::School => RetailPageId::RallySchoolHub,
            MenuTab::Garage => RetailPageId::GarageHub,
            MenuTab::Controls => RetailPageId::OptionsMain,
            MenuTab::Replays => RetailPageId::LoadReplay,
        }
    }
}

fn page_short_title(menu: &LauncherMenu, page: RetailPageId) -> String {
    match page {
        RetailPageId::SelectProfile => menu.tr_ui("SEL_PROF", "SELECT PROFILE"),
        RetailPageId::MainMenu => menu.tr_ui("MAINMENU", "MAIN MENU"),
        RetailPageId::RallySchoolHub => menu.tr_ui("RALLY_SCHOOL", "RALLY SCHOOL"),
        RetailPageId::RallySchoolLessons { advanced: false } => {
            menu.tr_ui("BAS_DRIVING", "BASIC DRIVING")
        }
        RetailPageId::RallySchoolLessons { advanced: true } => {
            menu.tr_ui("ADV_TECH", "ADVANCED TECHNIQUE")
        }
        RetailPageId::QuickRallyCountry => menu.tr_ui("QUICK_RALLY", "QUICK RALLY"),
        RetailPageId::QuickRallyStage { .. } => menu.tr_ui("STAGE", "STAGE"),
        RetailPageId::QuickRallyWeather => menu.tr_ui("WEATHER", "WEATHER"),
        RetailPageId::QuickRallyCar | RetailPageId::RbcCarSelect => menu.tr_ui("CARS", "CARS"),
        RetailPageId::TransmissionSelect { .. } => menu.tr_ui("TRANSMISSION", "TRANSMISSION"),
        RetailPageId::QuickRallySetup | RetailPageId::RbcSetup => menu.tr_ui("SSETUP", "SETUP"),
        RetailPageId::RallySeasonHub => menu.tr_ui("RALLY_SEASON", "RALLY SEASON"),
        RetailPageId::ServiceParkRepair => menu.tr_ui("REPAIRCAR", "REPAIR CAR"),
        RetailPageId::ServiceParkTyres => menu.tr_ui("SELECTTYRES", "SELECT TYRES"),
        RetailPageId::MultiplayerHub => menu.tr_ui("MULTIPLAYER", "MULTIPLAYER"),
        RetailPageId::RbcWelcome => menu.tr_ui("RB_CHALLENGE", "RICHARD BURNS CHALLENGE"),
        RetailPageId::RbcStageSelect => menu.tr_ui("STAGE", "STAGE"),
        RetailPageId::DriverProfileHub => menu.tr_ui("DRIVER_PROFILE", "DRIVER PROFILE"),
        RetailPageId::ProfileBrowser => menu.tr_ui("PROFILES", "PROFILES"),
        RetailPageId::LoadReplay => menu.tr_ui("LD_REPLAY", "LOAD REPLAY"),
        RetailPageId::LoadPacecar => menu.tr_ui("LD_GHOSTCAR", "LOAD PACECAR"),
        RetailPageId::OptionsMain => menu.tr_ui("OPTIONS", "OPTIONS"),
        RetailPageId::OptionsScreen => menu.tr_ui("SCREEN", "SCREEN"),
        RetailPageId::OptionsLanguage | RetailPageId::OptionsPacenoteLanguage => {
            menu.tr_ui("LANGUAGE", "LANGUAGE")
        }
        RetailPageId::OptionsAudio => menu.tr_ui("AUDIO", "AUDIO"),
        RetailPageId::OptionsControlsHub => menu.tr_ui("INPUT", "CONTROLS"),
        RetailPageId::OptionsFilterHub => menu.tr_ui("FILT_SETT", "FILTER SETTINGS"),
        RetailPageId::OptionsFilterEditor { channel } => match channel {
            FilterChannel::Steer => menu.tr_ui("I_STEER", "STEERING"),
            FilterChannel::Throttle => menu.tr_ui("I_THROTTLE", "THROTTLE"),
            FilterChannel::Footbrake => menu.tr_ui("I_FOOTBRAKE", "FOOTBRAKE"),
            FilterChannel::Handbrake => menu.tr_ui("EHANDBRAKE", "HANDBRAKE"),
            FilterChannel::Clutch => menu.tr_ui("CLUTCH", "CLUTCH"),
        },
        RetailPageId::OptionsKeyBindings => menu.tr_ui("CONT_CONFIG", "CONTROLLER SETUP"),
        RetailPageId::OptionsForceFeedback => menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK"),
        RetailPageId::OptionsPacenotes => menu.tr_ui("PACENOTES", "PACENOTES"),
        RetailPageId::OptionsGears => menu.tr_ui("GEARS", "GEARS"),
        RetailPageId::PluginsList => "PLUGINS".to_string(),
        RetailPageId::PluginHost { plugin_idx } => match plugin_idx {
            0 => "RBR_RX".to_string(),
            1 => "NGP 7.5".to_string(),
            2 => "PACENOTE PLUGIN".to_string(),
            3 => "DISPLAY PLUGINS".to_string(),
            5 => "DIRECTORS CUT".to_string(),
            _ => "RBRCONTROLS".to_string(),
        },
        RetailPageId::GarageHub | RetailPageId::GarageEditor => {
            menu.tr_ui("CAR_TUNE", "TUNE CAR")
        }
        RetailPageId::GarageDifferentialHub => menu.tr_ui("DIFFERENTIAL", "DIFFERENTIAL"),
        RetailPageId::GarageSuspensionHub => menu.tr_ui("SUSPENSION", "SUSPENSION"),
        RetailPageId::Credits => menu.tr_ui("CREDITS", "CREDITS"),
    }
}

fn stage_track_id(stage: &CatalogStage) -> Option<u32> {
    track_id_from_stage_spec(&stage.spec)
}

/// Classifies a catalog stage into Quick Rally category index `0..=6` (`0..=5` = 6 classic countries,
/// `6` = RSF / BTB add-on stages).
fn quick_rally_category_for_stage(stage: &CatalogStage) -> usize {
    if stage.kind == StageFormatKind::BtbRx {
        return 6;
    }
    if let Some(tid) = stage_track_id(stage) {
        match tid {
            10..=19 => return 0, // England (Great Britain)
            20..=29 => return 1, // Japan
            30..=39 => return 2, // Finland
            40..=49 => return 3, // USA
            50..=59 => return 4, // France
            60..=69 => return 5, // Australia
            _ => return 6,       // RSF / Rally School / extra
        }
    }
    6
}

/// Returns filtered stage indices into `menu.catalog.stages` for Quick Rally category `0..=7`.
pub fn filtered_stage_indices(menu: &LauncherMenu, category_idx: usize) -> Vec<usize> {
    if category_idx >= 7 {
        return (0..menu.catalog.stages.len()).collect();
    }
    let out: Vec<usize> = menu
        .catalog
        .stages
        .iter()
        .enumerate()
        .filter(|(_, st)| quick_rally_category_for_stage(st) == category_idx)
        .map(|(i, _)| i)
        .collect();
    if out.is_empty() {
        (0..menu.catalog.stages.len()).collect()
    } else {
        out
    }
}

/// Returns filtered car indices into `menu.catalog.cars` for `CAR_CLASS_FILTERS[filter_idx]`.
pub fn filtered_car_indices(menu: &LauncherMenu, filter_idx: usize) -> Vec<usize> {
    if filter_idx == 0 {
        return (0..menu.catalog.cars.len()).collect();
    }
    let matches_class = |cls: &str| -> bool {
        let up = cls.to_ascii_uppercase();
        match filter_idx {
            1 => up.contains("WRC") || up.contains("RALLY1"),
            2 => up.contains("RALLY2") || up.contains("R5") || up.contains("S2000"),
            3 => up.contains("RALLY3") || up.contains("RALLY4") || up.contains("R2") || up.contains("R3") || up.contains("S1600"),
            4 => up.contains("GRP A") || up.contains("GROUP A") || up.contains("GRP B") || up.contains("GROUP B") || up.contains("A8") || up.contains("H"),
            _ => {
                !up.contains("WRC")
                    && !up.contains("RALLY1")
                    && !up.contains("RALLY2")
                    && !up.contains("R5")
                    && !up.contains("S2000")
                    && !up.contains("RALLY3")
                    && !up.contains("RALLY4")
                    && !up.contains("R2")
                    && !up.contains("R3")
                    && !up.contains("S1600")
                    && !up.contains("GRP A")
                    && !up.contains("GROUP A")
                    && !up.contains("GRP B")
                    && !up.contains("GROUP B")
                    && !up.contains("A8")
            }
        }
    };
    let out: Vec<usize> = menu
        .catalog
        .cars
        .iter()
        .enumerate()
        .filter(|(_, c)| matches_class(&c.meta.fia_class))
        .map(|(i, _)| i)
        .collect();
    if out.is_empty() {
        (0..menu.catalog.cars.len()).collect()
    } else {
        out
    }
}

/// Returns `true` for rows on delegated Retail FrontEnd pages whose primary mouse activation
/// MUST dispatch `Enter` (launch, confirm, capture, edit, save, reset) rather than `ArrowRight`
/// (`A6-O2-1`), even when displaying right-column value hints or live axis meters.
fn is_enter_confirm_row(menu: &LauncherMenu, page: RetailPageId, idx: usize) -> bool {
    match page {
        RetailPageId::LoadReplay | RetailPageId::LoadPacecar => true,
        RetailPageId::RallySeasonHub => {
            if let Some(sp) = menu
                .active_campaign
                .as_ref()
                .filter(|_| menu.in_service_park())
                .and_then(|c| c.active_service_park.as_ref())
            {
                sp.items.is_empty() || sp.repair_in_progress || idx >= sp.items.len()
            } else {
                true
            }
        }
        RetailPageId::MultiplayerHub => menu.active_hotseat.is_some() || idx == 0,
        RetailPageId::ServiceParkRepair => {
            if let Some(sp) = menu
                .active_campaign
                .as_ref()
                .filter(|_| menu.in_service_park())
                .and_then(|c| c.active_service_park.as_ref())
            {
                sp.items.is_empty() || sp.repair_in_progress || idx >= sp.items.len()
            } else {
                true
            }
        }
        RetailPageId::OptionsKeyBindings => true,
        RetailPageId::OptionsScreen => idx == 3,
        RetailPageId::OptionsPacenotes => idx == 8,
        RetailPageId::OptionsForceFeedback => idx == 4,
        RetailPageId::PluginHost { plugin_idx: 4 } => {
            (idx < 20 && idx.is_multiple_of(4)) || idx >= crate::menu::SIMRIG_ROW_GATE_START
        }
        RetailPageId::PluginHost { plugin_idx: 1 } => matches!(
            idx,
            crate::menu::TELEM_ROW_UDP_HOST
                | crate::menu::TELEM_ROW_UDP_PORT
                | crate::menu::TELEM_ROW_OUTPUT_DIR
        ),
        RetailPageId::PluginHost { plugin_idx: 3 } => matches!(idx, 6 | 21),
        _ => false,
    }
}

/// Converts a legacy [`MenuPanelView`] (Garage, Rally, Controls, Replays, Trophy Room) into
/// retail `RetailMenuItem`s + `RetailRightPanel::InfoCard` cleanly with zero domain duplication.
fn panel_to_retail_items_and_right(
    panel: &MenuPanelView,
    icon_sprite: Option<usize>,
    feature_sprite: Option<usize>,
) -> (Vec<RetailMenuItem>, RetailRightPanel) {
    let items: Vec<RetailMenuItem> = panel
        .left_rows
        .iter()
        .map(|r| {
            let kind = if let Some(fill) = r.bar_01 {
                RetailMenuItemKind::Slider { fill_01: fill }
            } else if let Some(chk) = r.checked {
                RetailMenuItemKind::Toggle { on: chk }
            } else if !r.value_text.is_empty() {
                RetailMenuItemKind::ListCycle
            } else {
                RetailMenuItemKind::Button
            };
            RetailMenuItem {
                label: r.label.clone(),
                value_text: r.value_text.clone(),
                kind,
                icon_sprite: None,
                checked: r.checked,
                badge: None,
                help_text: None,
            }
        })
        .collect();
    let right = RetailRightPanel::InfoCard {
        title: panel.right_title.clone(),
        icon_sprite,
        rows: panel.right_lines.clone(),
        description: (!panel.footer_summary.is_empty()).then(|| panel.footer_summary.clone()),
        gauge: panel.right_gauge.clone(),
        feature_sprite,
    };
    (items, right)
}

fn default_footer_prompts(menu: &LauncherMenu, show_back: bool) -> Vec<(Option<usize>, String)> {
    let mut out = vec![
        (Some(menu_sprites::KEYCAP_ARROWS), menu.tr_ui("NAVIGATE", "NAVIGATE")),
        (Some(menu_sprites::KEYCAP_SELECT), menu.tr_ui("SELECT", "SELECT")),
    ];
    if show_back {
        out.push((Some(menu_sprites::KEYCAP_BACK), menu.tr_ui("BACK", "BACK")));
    }
    out
}

fn compute_scroll(selected: usize, len: usize, max_vis: usize, prev_scroll: usize) -> usize {
    if len <= max_vis || max_vis == 0 {
        return 0;
    }
    let mut s = prev_scroll.min(len.saturating_sub(max_vis));
    if selected < s {
        s = selected;
    } else if selected >= s + max_vis {
        s = selected + 1 - max_vis;
    }
    s
}

/// Builds the live declarative [`RetailFrontendView`] for the current `CFrontEndDaemon` page.
#[must_use]
pub fn build_retail_frontend_view(
    menu: &LauncherMenu,
    stage_minimap: Option<std::sync::Arc<rbr_render::StageMinimapPreview>>,
) -> RetailFrontendView {
    let fe = &menu.retail_fe;
    let page = fe.current_page();
    // Retail `CFrontEndDaemon` draws clean Warthog headers without modern breadcrumb trails
    // or Main Menu status subheadings.
    let breadcrumb = String::new();
    let active_prof = menu.active_profile_name().to_uppercase();

    let layout_kind;
    let backdrop_preset: u8;
    let mut heading = page_short_title(menu, page);
    let subheading: Option<String> = None;
    let mut page_icon: Option<usize> = None;
    let mut items: Vec<RetailMenuItem> = Vec::new();
    let mut selected_idx = fe.selected_for(page);
    let mut max_visible_rows: usize = 13;
    let mut sub_tabs: Vec<String> = Vec::new();
    let mut active_sub_tab: usize = 0;
    let mut right_panel: Option<RetailRightPanel> = None;
    let mut footer_prompts = default_footer_prompts(menu, fe.page_stack.len() > 1);

    match page {
        RetailPageId::SelectProfile => {
            layout_kind = RetailPageLayoutKind::ProfileSelect;
            backdrop_preset = 0;
            page_icon = Some(menu_sprites::ICON_PROFILE);
            heading = menu.tr_ui("SEL_PROF", "SELECT PROFILE");
            // `T4A-R1-2`: Cap ProfileSelect at 12 visible rows (`list_y=148, pitch=21 -> bottom=398.5`)
            // so `ScrollDown` (`401..409`) never overlaps slot 12!
            max_visible_rows = 12;
            for p in &menu.profiles {
                let mut it = RetailMenuItem::button(p.name.to_uppercase());
                it.icon_sprite = Some(menu_sprites::ICON_PROFILE);
                items.push(it);
            }
            let mut create_it = RetailMenuItem::button(menu.tr_ui("CREATE_PROFILE", "CREATE NEW PROFILE"));
            create_it.icon_sprite = Some(menu_sprites::ICON_SAVE);
            items.push(create_it);
            let prof_rows = menu
                .profiles
                .get(selected_idx.min(menu.profiles.len().saturating_sub(1)))
                .map(|p| {
                    vec![
                        MenuDetailLine {
                            left: menu.tr_ui("PROFILE", "PROFILE"),
                            right: p.name.to_uppercase(),
                            tone: MenuTone::Heading,
                        },
                        MenuDetailLine {
                            left: menu.tr_ui("VOICE", "VOICE PACK"),
                            right: p.voice_pack.to_uppercase(),
                            tone: MenuTone::Normal,
                        },
                        MenuDetailLine {
                            left: menu.tr_ui("PACENOTES", "PACENOTES"),
                            right: p.pacenote_style.to_uppercase(),
                            tone: MenuTone::Normal,
                        },
                        MenuDetailLine {
                            left: "STAGES / CARS".to_string(),
                            right: format!("{} / {}", menu.catalog.stages.len(), menu.catalog.cars.len()),
                            tone: MenuTone::Accent,
                        },
                    ]
                })
                .unwrap_or_default();
            right_panel = Some(RetailRightPanel::InfoCard {
                title: menu.tr_ui("DRIVER_PROFILE", "DRIVER PROFILE"),
                icon_sprite: Some(menu_sprites::ICON_PROFILE),
                rows: prof_rows,
                description: Some("SELECT A DRIVER PROFILE OR CREATE A NEW ONE TO ENTER RBR.".to_string()),
                gauge: None,
                feature_sprite: Some(menu_sprites::RBR_LOGO_TOP),
            });
            footer_prompts = default_footer_prompts(menu, false);
        }
        RetailPageId::MainMenu => {
            layout_kind = RetailPageLayoutKind::MainMenu;
            backdrop_preset = 0;
            heading = menu.tr_ui("MAINMENU", "MAIN MENU");
            // Exact 9 retail `FE[0]` Main Menu items in exact order (`rbr_sse_non4gb:0x005647a0`).
            let labels = [
                menu.tr_ui("RALLY_SCHOOL", "RALLY SCHOOL"),
                menu.tr_ui("QUICK_RALLY", "QUICK RALLY"),
                menu.tr_ui("RALLY_SEASON", "RALLY SEASON"),
                menu.tr_ui("MULTIPLAYER", "MULTIPLAYER"),
                menu.tr_ui("RB_CHALLENGE", "RICHARD BURNS CHALLENGE"),
                menu.tr_ui("DRIVER_PROFILE", "DRIVER PROFILE"),
                menu.tr_ui("OPTIONS", "OPTIONS"),
                menu.tr_ui("CREDITS", "CREDITS"),
                menu.tr_ui("EXIT", "EXIT"),
            ];
            items = labels.into_iter().map(RetailMenuItem::button).collect();
            max_visible_rows = 9;
            footer_prompts = default_footer_prompts(menu, false);
        }
        RetailPageId::RallySchoolHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_SCHOOL);
            heading = menu.tr_ui("EXCERSIZES", "RALLY SCHOOL");
            // Exact 2 retail `FE[18]` items (`0x005a3de0`): `BAS_DRIVING`, `ADV_TECH`.
            // Transmission selection follows on the standalone retail `0x005a2a00` screen.
            let mut b_item = RetailMenuItem::button(menu.tr_ui("BAS_DRIVING", "BASIC DRIVING"));
            b_item.icon_sprite = Some(menu_sprites::ICON_SCHOOL);
            let mut a_item = RetailMenuItem::button(menu.tr_ui("ADV_TECH", "ADVANCED TECHNIQUE"));
            a_item.icon_sprite = Some(menu_sprites::ICON_SCHOOL_GOLD);
            items = vec![b_item, a_item];
        }
        RetailPageId::RallySchoolLessons { advanced } => {
            layout_kind = RetailPageLayoutKind::StageSelect;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_SCHOOL);
            let range = if advanced {
                6..menu.school.lessons.len()
            } else {
                0..6.min(menu.school.lessons.len())
            };
            for lesson in &menu.school.lessons[range.clone()] {
                let medal = lesson.medal;
                let mut it = RetailMenuItem::button(format!("{}  {}", lesson.code, lesson.title));
                it.icon_sprite = Some(match medal {
                    rbr_gameplay::SchoolMedal::Gold => menu_sprites::ICON_SCHOOL_GOLD,
                    rbr_gameplay::SchoolMedal::Silver | rbr_gameplay::SchoolMedal::Bronze => {
                        menu_sprites::ICON_SCHOOL_PASS
                    }
                    rbr_gameplay::SchoolMedal::None => menu_sprites::ICON_UNCHECKED,
                });
                it.badge = match medal {
                    rbr_gameplay::SchoolMedal::Gold => Some(("GOLD".to_string(), MenuTone::Accent)),
                    rbr_gameplay::SchoolMedal::Silver => Some(("SILVER".to_string(), MenuTone::Good)),
                    rbr_gameplay::SchoolMedal::Bronze => Some(("BRONZE".to_string(), MenuTone::Warning)),
                    rbr_gameplay::SchoolMedal::None => None,
                };
                items.push(it);
            }
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
            let school_panel = menu.build_school_panel();
            right_panel = Some(RetailRightPanel::StagePreview {
                title: school_panel.right_title,
                icon_sprite: Some(menu_sprites::ICON_SCHOOL),
                screenshot_sprite: menu_sprites::stage_screenshot_sprite_for_track_id(71),
                map_preview: stage_minimap,
                stats: school_panel.right_lines,
                description: Some("ENTER: START LESSON  |  D: DEMO REPLAY  |  LEFT/RIGHT: BRIEFING".to_string()),
            });
        }
        RetailPageId::QuickRallyCountry => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_RALLY_INFO);
            heading = menu.tr_ui("COUNTRY", "SELECT COUNTRY");
            // Exact 6 retail countries (`FE[3]`, `0x00562140`: `C_GREATB`..`C_AUS`).
            for (ci, (key, fallback, _)) in QUICK_RALLY_CATEGORIES.iter().enumerate() {
                let mut it = RetailMenuItem::button(menu.tr_ui(key, fallback));
                it.icon_sprite = Some(menu_sprites::SEASON_COUNTRY_FLAGS[ci]);
                items.push(it);
            }
        }
        RetailPageId::QuickRallyStage { category_idx } => {
            layout_kind = RetailPageLayoutKind::StageSelect;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_MAP3D);
            heading = if category_idx == 6 {
                "RBR_RX".to_string()
            } else {
                menu.tr_ui("STAGE", "SELECT STAGE")
            };
            let indices = filtered_stage_indices(menu, category_idx);
            for &st_idx in &indices {
                let st = &menu.catalog.stages[st_idx];
                let mut it = RetailMenuItem::button(st.display_name.clone());
                if let Some(rec) = menu.records.get(&st.spec) {
                    it.value_text = format_stage_time(rec.best_time_s);
                }
                items.push(it);
            }
            selected_idx = indices
                .iter()
                .position(|&i| i == menu.selected_stage)
                .unwrap_or(0)
                .min(items.len().saturating_sub(1));
            if let Some(st) = menu.current_stage() {
                let shot = stage_track_id(st)
                    .and_then(menu_sprites::stage_screenshot_sprite_for_track_id);
                let pb_str = menu
                    .records
                    .get(&st.spec)
                    .map_or_else(|| "--:--.--".to_string(), |r| format_stage_time(r.best_time_s));
                let len_str = if st.length_km > 0.05 {
                    format!("{:.2} KM", st.length_km)
                } else {
                    "-".to_string()
                };
                right_panel = Some(RetailRightPanel::StagePreview {
                    title: st.display_name.to_uppercase(),
                    icon_sprite: Some(menu_sprites::ICON_MAP3D),
                    screenshot_sprite: shot,
                    map_preview: stage_minimap,
                    stats: vec![
                        MenuDetailLine {
                            left: "SURFACE".to_string(),
                            right: menu.tr_surface(menu.catalog.stage_surface_hint(st)),
                            tone: MenuTone::Accent,
                        },
                        MenuDetailLine {
                            left: "LENGTH".to_string(),
                            right: len_str,
                            tone: MenuTone::Normal,
                        },
                        MenuDetailLine {
                            left: "PERSONAL BEST".to_string(),
                            right: pb_str,
                            tone: MenuTone::Good,
                        },
                        MenuDetailLine {
                            left: "FORMAT".to_string(),
                            right: if st.kind == StageFormatKind::BtbRx {
                                "RSF / BTB".to_string()
                            } else {
                                "CLASSIC RBR".to_string()
                            },
                            tone: MenuTone::Muted,
                        },
                    ],
                    description: None,
                });
            }
        }
        RetailPageId::QuickRallyWeather => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_WEATHER);
            heading = menu.tr_ui("WEATHER", "WEATHER");
            // Exact 3 retail `FE[10]` items (`0x005628e0`): `W_NICE`, `W_RANDOM`, `W_BAD`.
            let mut dry = RetailMenuItem::button(menu.tr_ui("W_NICE", "GOOD CONDITIONS"));
            dry.icon_sprite = Some(menu_sprites::WEATHER_ICONS[0]);
            let mut rand_w = RetailMenuItem::button(menu.tr_ui("W_RANDOM", "RANDOM WEATHER"));
            rand_w.icon_sprite = Some(menu_sprites::WEATHER_ICONS[2]);
            let mut wet = RetailMenuItem::button(menu.tr_ui("W_BAD", "BAD CONDITIONS"));
            wet.icon_sprite = Some(menu_sprites::WEATHER_ICONS[4]);
            items = vec![dry, rand_w, wet];
        }
        RetailPageId::QuickRallyCar | RetailPageId::RbcCarSelect => {
            layout_kind = RetailPageLayoutKind::CarSelect;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_CAR_INFO);
            heading = menu.tr_ui("CARS", "SELECT CAR");
            let car_filter = fe.car_class_filter.min(CAR_CLASS_FILTERS.len() - 1);
            let car_indices = filtered_car_indices(menu, car_filter);
            for &ci in &car_indices {
                let c = &menu.catalog.cars[ci];
                items.push(RetailMenuItem::button(c.display_name.clone()));
            }
            selected_idx = car_indices
                .iter()
                .position(|&i| i == menu.selected_car)
                .unwrap_or(0)
                .min(items.len().saturating_sub(1));
            if let Some(c) = menu.current_car() {
                let badge = (menu.selected_car < menu_sprites::CAR_SLOT_BADGES.len())
                    .then(|| menu_sprites::CAR_SLOT_BADGES[menu.selected_car]);
                let mut stats = vec![
                    MenuDetailLine {
                        left: "CLASS".to_string(),
                        right: if c.meta.fia_class.is_empty() {
                            "NGP 7.5".to_string()
                        } else {
                            c.meta.fia_class.to_uppercase()
                        },
                        tone: MenuTone::Accent,
                    },
                    MenuDetailLine {
                        left: "PHYSICS".to_string(),
                        right: c.folder_name.to_uppercase(),
                        tone: MenuTone::Normal,
                    },
                ];
                if let Some(hp) = c.meta.max_power_hp {
                    stats.push(MenuDetailLine {
                        left: "POWER".to_string(),
                        right: format!("{hp} HP"),
                        tone: MenuTone::Good,
                    });
                }
                if let Some(nm) = c.meta.max_torque_nm {
                    stats.push(MenuDetailLine {
                        left: "TORQUE".to_string(),
                        right: format!("{nm} NM"),
                        tone: MenuTone::Normal,
                    });
                }
                if let Some(kg) = c.meta.mass_kg {
                    stats.push(MenuDetailLine {
                        left: "WEIGHT".to_string(),
                        right: format!("{kg} KG"),
                        tone: MenuTone::Normal,
                    });
                }
                if let Some(dt) = &c.meta.drivetrain {
                    let gear_str = c
                        .meta
                        .gears
                        .map_or_else(String::new, |g| format!(" ({g}-SPD)"));
                    stats.push(MenuDetailLine {
                        left: "DRIVETRAIN".to_string(),
                        right: format!("{}{gear_str}", dt.to_uppercase()),
                        tone: MenuTone::Normal,
                    });
                }
                if let Some(yr) = &c.meta.spec_year {
                    stats.push(MenuDetailLine {
                        left: "YEAR".to_string(),
                        right: yr.clone(),
                        tone: MenuTone::Muted,
                    });
                }
                right_panel = Some(RetailRightPanel::CarStats {
                    title: c.display_name.to_uppercase(),
                    icon_sprite: Some(menu_sprites::ICON_CAR_INFO),
                    badge_sprite: badge,
                    team_logo: None,
                    surface_label: menu
                        .current_stage()
                        .map(|st| format!("SURFACE: {}", menu.tr_surface(menu.catalog.stage_surface_hint(st)))),
                    stats,
                });
            }
        }
        RetailPageId::TransmissionSelect { .. } => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_GEARBOX);
            heading = menu.tr_ui("TRANSMISSION", "TRANSMISSION");
            // Exact 2 retail pre-stage Transmission items (`0x00562670`, `0x005a2a00`, `0x005a7610`).
            items = vec![
                RetailMenuItem::button(menu.tr_ui("MANUAL", "MANUAL")),
                RetailMenuItem::button(menu.tr_ui("AUTOMATIC", "AUTOMATIC")),
            ];
            selected_idx = selected_idx.min(1);
        }
        RetailPageId::QuickRallySetup => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_CAR_SETUP);
            heading = menu.tr_ui("SSETUP", "STAGE SETUP");
            // Exact 5 retail `FE[12]` items (`0x00563f60`):
            // `DRIVESTAGE`, `CAR_TUNE`, `CARDAM`, `LD_GHOSTCAR`, `GHOSTCARS` (`DISABLED`/`ENABLED`).
            let mut drive_it = RetailMenuItem::button(menu.tr_ui("DRIVESTAGE", "DRIVE STAGE"));
            drive_it.icon_sprite = Some(menu_sprites::ICON_RESULTS);
            let mut tune_it = RetailMenuItem::button(menu.tr_ui("CAR_TUNE", "TUNE CAR"));
            tune_it.icon_sprite = Some(menu_sprites::ICON_CAR_SETUP);
            let mut dmg_it = RetailMenuItem::button(menu.tr_ui("CARDAM", "CAR DAMAGE"));
            dmg_it.kind = RetailMenuItemKind::ListCycle;
            dmg_it.value_text = match menu.quick_rally_damage {
                0 => menu.tr_ui("OFF", "OFF"),
                1 => menu.tr_ui("SAFE", "SAFE"),
                2 => menu.tr_ui("REDUCED", "REDUCED"),
                _ => menu.tr_ui("REALISTIC", "REALISTIC"),
            };
            let mut ld_ghost = RetailMenuItem::button(menu.tr_ui("LD_GHOSTCAR", "LOAD PACECAR"));
            ld_ghost.icon_sprite = Some(menu_sprites::ICON_SAVE);
            if let Some((_, title)) = menu.active_pacecar_for_selected_stage() {
                ld_ghost.value_text = title.clone();
            }
            let mut ghost_it = RetailMenuItem::button(menu.tr_ui("GHOSTCARS", "PACECARS"));
            ghost_it.kind = RetailMenuItemKind::ListCycle;
            ghost_it.value_text = if menu.ghost_enabled {
                menu.tr_ui("ENABLED", "ENABLED")
            } else {
                menu.tr_ui("DISABLED", "DISABLED")
            };
            items = vec![drive_it, tune_it, dmg_it, ld_ghost, ghost_it];
        }
        RetailPageId::RbcSetup => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_CAR_SETUP);
            heading = menu.tr_ui("SSETUP", "STAGE SETUP");
            // Exact 3 retail `FE[17]` items (`0x005a7ec0`): `DRIVESTAGE`, `CAR_TUNE`, `CARDAM`.
            let mut drive_it = RetailMenuItem::button(menu.tr_ui("DRIVESTAGE", "DRIVE STAGE"));
            drive_it.icon_sprite = Some(menu_sprites::ICON_RESULTS);
            let mut tune_it = RetailMenuItem::button(menu.tr_ui("CAR_TUNE", "TUNE CAR"));
            tune_it.icon_sprite = Some(menu_sprites::ICON_CAR_SETUP);
            let mut dmg_it = RetailMenuItem::button(menu.tr_ui("CARDAM", "CAR DAMAGE"));
            dmg_it.kind = RetailMenuItemKind::ListCycle;
            dmg_it.value_text = match menu.quick_rally_damage {
                0 => menu.tr_ui("OFF", "OFF"),
                1 => menu.tr_ui("SAFE", "SAFE"),
                2 => menu.tr_ui("REDUCED", "REDUCED"),
                _ => menu.tr_ui("REALISTIC", "REALISTIC"),
            };
            items = vec![drive_it, tune_it, dmg_it];
        }
        RetailPageId::RallySeasonHub | RetailPageId::ServiceParkRepair => {
            layout_kind = RetailPageLayoutKind::ResultsPage;
            backdrop_preset = 17;
            // Retail `FE[80]` (`ServiceParkRepair`) has `arg2 = 0` (hide Back prompt) and
            // `arg4 = -1` (no parent page) while a Service Park session is active (`A6-O3-10`).
            if page == RetailPageId::ServiceParkRepair && menu.in_service_park() {
                footer_prompts = default_footer_prompts(menu, false);
            }
            page_icon = Some(if menu.in_service_park() {
                menu_sprites::ICON_CAR_SETUP
            } else {
                menu_sprites::ICON_TROPHY
            });
            let panel = menu.build_rally_panel();
            // `A6-O3-2`: when a Championship campaign is active for this profile, derive the
            // rally emblem from `camp.rally_index` rather than stale `menu.selected_rally_idx`.
            let emblem_idx = if menu.campaign_visible_for_active_profile() {
                menu.active_campaign
                    .as_ref()
                    .map_or(menu.selected_rally_idx, |c| c.rally_index)
            } else {
                menu.selected_rally_idx
            };
            let feat = if emblem_idx < 6 {
                Some(menu_sprites::RALLY_EMBLEMS[emblem_idx])
            } else {
                None
            };
            let (it, rp) = panel_to_retail_items_and_right(&panel, page_icon, feat);
            items = it;
            selected_idx = panel.selected_row.min(items.len().saturating_sub(1));
            // `A6-O3-1`: do NOT leak legacy `"TROPHY ROOM"` `SubTab(1)` onto retail `RallySeasonHub`
            // (retail PC 1.02 unhooked `CTrophyRoom`, `RBR!0x005b5170` has 0 callers).
            sub_tabs = Vec::new();
            active_sub_tab = 0;
            right_panel = Some(rp);
        }
        RetailPageId::ServiceParkTyres => {
            // Retail `FE[86..88]` Service Park Tyre Selection (`T4A-V-3`): 7 compounds (`0..=6`)
            // with compound preview sprite `0x53b..=0x541` and next-stage weather forecast.
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_TYRES);
            heading = menu.tr_ui("SELECTTYRES", "SELECT TYRES");
            let cur_rally = menu.active_campaign.as_ref().map(|c| c.rally_index);
            let fitted = fe
                .active_tyre_compound_for_rally(cur_rally)
                .unwrap_or(menu.setup_doc.tyre_compound_idx as usize)
                .min(6);
            for (ci, (name, _desc)) in RETAIL_TYRE_COMPOUND_LABELS.iter().enumerate() {
                let mut it = RetailMenuItem::button(*name);
                it.icon_sprite = Some(menu_sprites::ICON_TYRES);
                if ci == fitted {
                    it.badge = Some(("FITTED".to_string(), MenuTone::Good));
                }
                items.push(it);
            }
            selected_idx = fe.selected_for(page).min(items.len().saturating_sub(1));
            let (sel_name, sel_desc) = RETAIL_TYRE_COMPOUND_LABELS[selected_idx];
            let forecast_cond = menu
                .active_campaign_stage_weather()
                .map_or_else(
                    || menu.current_condition().to_uppercase(),
                    |(row_opt, start_p, _target_p, temp_c)| {
                        let cond = row_opt.map_or("DRY", |r| match r.surface_cond {
                            2 => "WET",
                            1 => "DAMP",
                            _ => "DRY",
                        });
                        format!("{cond} ({start_p:.0}% RAIN, {temp_c:.0}C)")
                    },
                );
            let st_surf = menu
                .current_stage()
                .map_or_else(|| "GRAVEL".to_string(), |s| menu.tr_surface(menu.catalog.stage_surface_hint(s)));
            right_panel = Some(RetailRightPanel::InfoCard {
                title: sel_name.to_string(),
                icon_sprite: Some(menu_sprites::ICON_TYRES),
                rows: vec![
                    MenuDetailLine {
                        left: "COMPOUND".to_string(),
                        right: sel_desc.to_string(),
                        tone: MenuTone::Accent,
                    },
                    MenuDetailLine {
                        left: "CURRENTLY FITTED".to_string(),
                        right: RETAIL_TYRE_COMPOUND_LABELS[fitted].0.to_string(),
                        tone: MenuTone::Good,
                    },
                    MenuDetailLine {
                        left: "STAGE SURFACE".to_string(),
                        right: st_surf,
                        tone: MenuTone::Normal,
                    },
                    MenuDetailLine {
                        left: "WEATHER FORECAST".to_string(),
                        right: forecast_cond,
                        tone: MenuTone::Warning,
                    },
                ],
                description: Some("PRESS ENTER TO FIT SELECTED TYRE COMPOUND AND RETURN TO SERVICE PARK.".to_string()),
                gauge: None,
                feature_sprite: Some(menu_sprites::TYRE_COMPOUND_SPRITES[selected_idx]),
            });
        }
        RetailPageId::MultiplayerHub => {
            // Retail `FE[57]` Multiplayer / Hotseat Hub (`T4A-V-3`): when a Hotseat session is
            // active, show turn order & standings; otherwise show dedicated Hotseat Setup (never Season!).
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_PLAYER);
            heading = menu.tr_ui("MULTIPLAYER", "MULTIPLAYER (HOTSEAT)");
            if menu.active_hotseat.is_some() {
                layout_kind = RetailPageLayoutKind::ResultsPage;
                let panel = menu.build_rally_panel();
                let (mut it, rp) = panel_to_retail_items_and_right(&panel, page_icon, Some(menu_sprites::ICON_PLAYER));
                let active_row = panel.selected_row.min(it.len().saturating_sub(1));
                // `R1-A6-8`: Only the active Hotseat turn row is selectable/actionable; other
                // drivers' rows are read-only standings so mouse clicks stay consistent with Enter.
                for (i, item) in it.iter_mut().enumerate() {
                    item.kind = if i == active_row {
                        RetailMenuItemKind::Button
                    } else {
                        RetailMenuItemKind::Disabled
                    };
                }
                items = it;
                selected_idx = active_row;
                right_panel = Some(rp);
            } else {
                layout_kind = RetailPageLayoutKind::StandardList;
                let count = menu.hotseat_draft.player_count.clamp(2, 4);
                let mut start_it = RetailMenuItem::button("START HOTSEAT SESSION");
                start_it.icon_sprite = Some(menu_sprites::ICON_RESULTS);
                items.push(start_it);

                let mut players_it = RetailMenuItem::button("PLAYERS");
                players_it.kind = RetailMenuItemKind::ListCycle;
                players_it.value_text = format!("{count} PLAYERS");
                players_it.icon_sprite = Some(menu_sprites::ICON_PLAYER);
                items.push(players_it);

                let n_cars = menu.catalog.cars.len().max(1);
                for slot in 0..count {
                    let pname = menu
                        .hotseat_draft
                        .player_names
                        .get(slot)
                        .cloned()
                        .unwrap_or_else(|| format!("PLAYER {}", slot + 1));
                    let ci = menu.hotseat_draft.car_indices[slot] % n_cars;
                    let cname = menu
                        .catalog
                        .cars
                        .get(ci)
                        .map_or("CAR", |c| c.display_name.as_str());
                    let mut p_it = RetailMenuItem::button(format!("P{}: {}", slot + 1, pname.to_uppercase()));
                    p_it.kind = RetailMenuItemKind::ListCycle;
                    p_it.value_text = cname.to_uppercase();
                    p_it.icon_sprite = Some(menu_sprites::ICON_PROFILE);
                    items.push(p_it);
                }

                let mut st_it = RetailMenuItem::button(menu.tr_ui("STAGE", "STAGE"));
                st_it.kind = RetailMenuItemKind::ListCycle;
                st_it.value_text = menu
                    .current_stage()
                    .map_or_else(|| "-".to_string(), |s| s.display_name.to_uppercase());
                st_it.icon_sprite = Some(menu_sprites::ICON_MAP3D);
                items.push(st_it);

                let mut wx_it = RetailMenuItem::button(menu.tr_ui("WEATHER", "WEATHER"));
                wx_it.kind = RetailMenuItemKind::ListCycle;
                wx_it.value_text = menu.quick_weather_label(menu.hotseat_weather_choice);
                wx_it.icon_sprite = Some(menu_sprites::ICON_WEATHER);
                items.push(wx_it);

                selected_idx = fe.selected_for(page).min(items.len().saturating_sub(1));
                let mut rows = vec![
                    MenuDetailLine {
                        left: "MODE".to_string(),
                        right: format!("{count}-PLAYER HOTSEAT"),
                        tone: MenuTone::Heading,
                    },
                    MenuDetailLine {
                        left: "STAGE".to_string(),
                        right: menu
                            .current_stage()
                            .map_or_else(|| "-".to_string(), |s| s.display_name.to_uppercase()),
                        tone: MenuTone::Accent,
                    },
                    MenuDetailLine {
                        left: "WEATHER".to_string(),
                        right: menu.quick_weather_label(menu.hotseat_weather_choice),
                        tone: MenuTone::Normal,
                    },
                ];
                for slot in 0..count {
                    let pname = menu
                        .hotseat_draft
                        .player_names
                        .get(slot)
                        .map_or("PLAYER", String::as_str);
                    let ci = menu.hotseat_draft.car_indices[slot] % n_cars;
                    let cname = menu
                        .catalog
                        .cars
                        .get(ci)
                        .map_or("CAR", |c| c.display_name.as_str());
                    rows.push(MenuDetailLine {
                        left: format!("P{}: {}", slot + 1, pname.to_uppercase()),
                        right: cname.to_uppercase(),
                        tone: MenuTone::Good,
                    });
                }
                right_panel = Some(RetailRightPanel::InfoCard {
                    title: "HOTSEAT SETUP (FE[57])".to_string(),
                    icon_sprite: Some(menu_sprites::ICON_PLAYER),
                    rows,
                    description: Some(
                        "ENTER ON P1..P4: EDIT NAME (OSK)  |  LEFT/RIGHT: CYCLE CAR / STAGE / PLAYERS"
                            .to_string(),
                    ),
                    gauge: None,
                    feature_sprite: Some(menu_sprites::ICON_PLAYER),
                });
            }
        }
        RetailPageId::RbcWelcome => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_PLAYER);
            heading = menu.tr_ui("RB_CHALLENGE", "RICHARD BURNS CHALLENGE");
            items = vec![
                RetailMenuItem::button(menu.tr_ui("CONTINUE", "CONTINUE TO STAGES")),
                RetailMenuItem::button(menu.tr_ui("BACK", "BACK TO MAIN MENU")),
            ];
            let mut rows = Vec::new();
            for sid in RBC_OFFICIAL_STAGE_IDS {
                if let Some(par) = menu.rbc_times.get(sid) {
                    let sname = menu
                        .catalog
                        .stages
                        .iter()
                        .find(|s| stage_track_id(s) == Some(sid))
                        .map_or_else(|| format!("STAGE {sid}"), |s| s.display_name.to_uppercase());
                    rows.push(MenuDetailLine {
                        left: sname,
                        right: format_stage_time(par.finish_s),
                        tone: MenuTone::Accent,
                    });
                }
            }
            right_panel = Some(RetailRightPanel::InfoCard {
                title: menu.tr_ui("WELCOME", "OFFICIAL RB PAR TIMES"),
                icon_sprite: Some(menu_sprites::ICON_RESULTS),
                rows,
                description: Some("BEAT RICHARD BURNS'S OFFICIAL BENCHMARK TIMES ACROSS 7 STAGES.".to_string()),
                gauge: None,
                feature_sprite: Some(menu_sprites::ICON_TROPHY),
            });
        }
        RetailPageId::RbcStageSelect => {
            layout_kind = RetailPageLayoutKind::StageSelect;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_MAP3D);
            heading = menu.tr_ui("RB_CHALLENGE", "RBC STAGE SELECT");
            for &sid in &RBC_OFFICIAL_STAGE_IDS {
                let sname = menu
                    .catalog
                    .stages
                    .iter()
                    .find(|s| stage_track_id(s) == Some(sid))
                    .map_or_else(|| format!("STAGE {sid}"), |s| s.display_name.clone());
                let mut it = RetailMenuItem::button(sname);
                if let Some(par) = menu.rbc_times.get(sid) {
                    it.value_text = format_stage_time(par.finish_s);
                }
                items.push(it);
            }
            selected_idx = fe.rbc_stage_idx.min(items.len().saturating_sub(1));
            let sid = RBC_OFFICIAL_STAGE_IDS[selected_idx];
            let shot = menu_sprites::stage_screenshot_sprite_for_track_id(sid);
            let mut stats = Vec::new();
            if let Some(par) = menu.rbc_times.get(sid) {
                stats.push(MenuDetailLine {
                    left: "RB SPLIT 1".to_string(),
                    right: format_stage_time(par.cp1_s),
                    tone: MenuTone::Normal,
                });
                stats.push(MenuDetailLine {
                    left: "RB SPLIT 2".to_string(),
                    right: format_stage_time(par.cp2_s),
                    tone: MenuTone::Normal,
                });
                stats.push(MenuDetailLine {
                    left: "RB FINISH".to_string(),
                    right: format_stage_time(par.finish_s),
                    tone: MenuTone::Good,
                });
            }
            let st_title = menu
                .catalog
                .stages
                .iter()
                .find(|s| stage_track_id(s) == Some(sid))
                .map_or_else(|| format!("STAGE {sid}"), |s| s.display_name.to_uppercase());
            right_panel = Some(RetailRightPanel::StagePreview {
                title: st_title,
                icon_sprite: Some(menu_sprites::ICON_MAP3D),
                screenshot_sprite: shot,
                map_preview: stage_minimap,
                stats,
                description: Some("SELECT A CHALLENGE STAGE THEN CHOOSE YOUR CAR.".to_string()),
            });
        }
        RetailPageId::DriverProfileHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_PROFILE);
            heading = menu.tr_ui("DRIVER_PROFILE", "DRIVER PROFILE");
            // Exact 4 retail `FE[81]` items (`0x005631f0`): `LD_PROFILE`, `SV_PROFILE`, `LD_REPLAY`, `CONTINUE`.
            items = vec![
                RetailMenuItem::button(menu.tr_ui("LD_PROFILE", "LOAD / CREATE PROFILE")),
                RetailMenuItem::button(menu.tr_ui("SV_PROFILE", "SAVE PROFILE")),
                RetailMenuItem::button(menu.tr_ui("LD_REPLAY", "LOAD REPLAY")),
                RetailMenuItem::button(menu.tr_ui("CONTINUE", "CONTINUE")),
            ];
        }
        RetailPageId::ProfileBrowser => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_PROFILE);
            heading = menu.tr_ui("PROFILES", "PROFILES");
            for p in &menu.profiles {
                items.push(RetailMenuItem::button(p.name.to_uppercase()));
            }
            let mut new_it = RetailMenuItem::button(menu.tr_ui("CREATE_PROFILE", "CREATE NEW PROFILE"));
            new_it.icon_sprite = Some(menu_sprites::ICON_SAVE);
            items.push(new_it);
            right_panel = Some(RetailRightPanel::InfoCard {
                title: menu.tr_ui("PROFILES", "DRIVER PROFILES"),
                icon_sprite: Some(menu_sprites::ICON_PROFILE),
                rows: vec![MenuDetailLine {
                    left: "ACTIVE".to_string(),
                    right: active_prof.clone(),
                    tone: MenuTone::Good,
                }],
                description: Some("PRESS ENTER TO LOAD PROFILE OR OPEN ON-SCREEN KEYBOARD TO CREATE ONE.".to_string()),
                gauge: None,
                feature_sprite: None,
            });
        }
        RetailPageId::LoadReplay => {
            layout_kind = RetailPageLayoutKind::StageSelect;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_SAVE);
            heading = menu.tr_ui("LD_REPLAY", "LOAD REPLAY");
            let panel = menu.build_replays_panel();
            let (it, _) = panel_to_retail_items_and_right(&panel, page_icon, None);
            items = it;
            selected_idx = panel.selected_row.min(items.len().saturating_sub(1));
            let shot = menu
                .replay_items
                .get(menu.selected_replay_row)
                .and_then(|r| r.stage_id)
                .and_then(menu_sprites::stage_screenshot_sprite_for_track_id);
            right_panel = Some(RetailRightPanel::StagePreview {
                title: panel.right_title,
                icon_sprite: Some(menu_sprites::ICON_SAVE),
                screenshot_sprite: shot,
                map_preview: stage_minimap,
                stats: panel.right_lines,
                description: Some("ENTER: WATCH REPLAY  |  G: DRIVE AGAINST GHOST".to_string()),
            });
        }
        RetailPageId::LoadPacecar => {
            layout_kind = RetailPageLayoutKind::StageSelect;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_SAVE);
            heading = menu.tr_ui("LD_GHOSTCAR", "LOAD PACECAR");
            let matching = menu.pacecar_indices_for_selected_stage();
            let sel = fe.selected_for(page).min(matching.len().saturating_sub(1));
            let panel = menu.build_pacecar_panel(sel);
            let (it, _) = panel_to_retail_items_and_right(&panel, page_icon, None);
            items = it;
            selected_idx = panel.selected_row.min(items.len().saturating_sub(1));
            let shot = matching
                .get(selected_idx)
                .and_then(|&ri| menu.replay_items.get(ri))
                .and_then(|r| r.stage_id)
                .and_then(menu_sprites::stage_screenshot_sprite_for_track_id);
            right_panel = Some(RetailRightPanel::StagePreview {
                title: panel.right_title,
                icon_sprite: Some(menu_sprites::ICON_SAVE),
                screenshot_sprite: shot,
                map_preview: stage_minimap,
                stats: panel.right_lines,
                description: Some(
                    "ENTER: SELECT PACECAR FOR QUICK RALLY  |  ESC: BACK".to_string(),
                ),
            });
        }
        RetailPageId::OptionsMain => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("OPT_MAIN", "OPTIONS");
            // Exact 7 retail `FE[110]` items in exact push order (`0x005936f0`):
            // `SCREEN`, `AUDIO`, `INPUT`, `PACENOTES`, `GEARS`, `DEF_SETT`, `Plugins`.
            items = vec![
                RetailMenuItem::button(menu.tr_ui("SCREEN", "SCREEN")),
                RetailMenuItem::button(menu.tr_ui("AUDIO", "AUDIO")),
                RetailMenuItem::button(menu.tr_ui("INPUT", "CONTROLS")),
                RetailMenuItem::button(menu.tr_ui("PACENOTES", "PACENOTES")),
                RetailMenuItem::button(menu.tr_ui("GEARS", "GEARS")),
                RetailMenuItem::button(menu.tr_ui("DEF_SETT", "DEFAULT SETTINGS")),
                RetailMenuItem::button("PLUGINS"),
            ];
        }
        RetailPageId::OptionsScreen => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("SCREEN", "SCREEN");
            let h = &menu.hud_config;
            let on_txt = menu.tr_ui("ON", "ON");
            let off_txt = menu.tr_ui("OFF", "OFF");
            // Exact 4 retail + NGP `FE[111]` items (`0x00594820` + `NGP!0x10022d80`):
            // `DIGIDASH`, `DIGIDASH_SZ`, `CHKP_TIMES`, `LANGUAGE`.
            let mut digidash_it = RetailMenuItem::button(menu.tr_ui("DIGIDASH", "DIGIDASH"));
            digidash_it.kind = RetailMenuItemKind::Toggle { on: h.show_dash };
            digidash_it.value_text = if h.show_dash { on_txt.clone() } else { off_txt.clone() };
            let mut digi_sz_it = RetailMenuItem::button(menu.tr_ui("DIGIDASH_SZ", "DIGIDASH SIZE"));
            digi_sz_it.kind = RetailMenuItemKind::ListCycle;
            digi_sz_it.value_text = if h.digidash_full {
                menu.tr_ui("FULL", "FULL")
            } else {
                menu.tr_ui("MINIMAL", "MINIMAL")
            };
            let mut chkp_it = RetailMenuItem::button(menu.tr_ui("CHKP_TIMES", "CHECKPOINT TIMES"));
            chkp_it.kind = RetailMenuItemKind::Toggle {
                on: h.show_checkpoint_times,
            };
            chkp_it.value_text = if h.show_checkpoint_times { on_txt } else { off_txt };
            let mut lang_it = RetailMenuItem::button(menu.tr_ui("LANGUAGE", "LANGUAGE"));
            // `R1-A6-1` (`NGP!0x10022d80` -> `FE[1]`): Screen Language edits UI `bstrings` `locale_code`,
            // distinct from `FE[124]` Pacenotes speech `speech_locale_code`.
            lang_it.value_text = menu.locale_code.native_label().to_string();
            lang_it.icon_sprite = Some(menu_sprites::LANGUAGE_FLAGS[0]);
            items = vec![digidash_it, digi_sz_it, chkp_it, lang_it];
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsLanguage | RetailPageId::OptionsPacenoteLanguage => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("LANGUAGE", "LANGUAGE");
            for (i, lc) in LocaleCode::ALL.iter().enumerate() {
                let mut it = RetailMenuItem::button(lc.native_label().to_string());
                it.icon_sprite = Some(menu_sprites::LANGUAGE_FLAGS[i % menu_sprites::LANGUAGE_FLAGS.len()]);
                items.push(it);
            }
            let active_lang = if page == RetailPageId::OptionsPacenoteLanguage {
                menu.speech_locale_code
            } else {
                menu.locale_code
            };
            let flag_spr = menu_sprites::LANGUAGE_FLAGS[selected_idx % menu_sprites::LANGUAGE_FLAGS.len()];
            right_panel = Some(RetailRightPanel::InfoCard {
                title: menu.tr_ui("LANGUAGE", "LANGUAGE"),
                icon_sprite: Some(menu_sprites::ICON_OPTIONS),
                rows: vec![MenuDetailLine {
                    left: "ACTIVE".to_string(),
                    right: active_lang.native_label().to_string(),
                    tone: MenuTone::Good,
                }],
                description: None,
                gauge: None,
                feature_sprite: Some(flag_spr),
            });
        }
        RetailPageId::OptionsAudio => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_MUSIC);
            heading = menu.tr_ui("AUDIO", "AUDIO");
            let panel = menu.build_controls_audio_hud_panel();
            let (all_it, _) = panel_to_retail_items_and_right(&panel, page_icon, Some(menu_sprites::EAX_LOGO));
            // Retail `FE[112]` Audio (`0x00595690`): exact 6-channel mixer + `OSND_INCAR` (rows `0..=6`).
            items = all_it.into_iter().take(7).collect();
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsControlsHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("INPUT", "CONTROLS");
            // Exact 3 retail `FE[114]` items in exact push order (`0x00593a50`):
            // `FILT_SETT`, `CONT_CONFIG`, `FRCFEEDBK`.
            // Sim-Rig axes & shifter live authentically under `Options -> Plugins -> RBRControls`.
            items = vec![
                RetailMenuItem::button(menu.tr_ui("FILT_SETT", "FILTER SETTINGS")),
                RetailMenuItem::button(menu.tr_ui("CONT_CONFIG", "CONTROLLER SETUP")),
                RetailMenuItem::button(menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK")),
            ];
        }
        RetailPageId::OptionsFilterHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("FILT_SETT", "FILTER SETTINGS");
            // Retail `FE[116]` (`0x0055d220`) + NGP `EHANDBRAKE` / `CLUTCH`.
            items = vec![
                RetailMenuItem::button(menu.tr_ui("I_STEER", "STEERING")),
                RetailMenuItem::button(menu.tr_ui("I_THROTTLE", "THROTTLE")),
                RetailMenuItem::button(menu.tr_ui("I_FOOTBRAKE", "FOOTBRAKE")),
                RetailMenuItem::button(menu.tr_ui("EHANDBRAKE", "HANDBRAKE")),
                RetailMenuItem::button(menu.tr_ui("CLUTCH", "CLUTCH")),
            ];
        }
        RetailPageId::OptionsFilterEditor { channel } => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = page_short_title(menu, page);
            let flt = &menu.input_filter;
            let slider_row = |label: String, val: String, fill: f32| RetailMenuItem {
                label,
                value_text: val,
                kind: RetailMenuItemKind::Slider {
                    fill_01: fill.clamp(0.0, 1.0),
                },
                icon_sprite: None,
                checked: None,
                badge: None,
                help_text: None,
            };
            items = match channel {
                FilterChannel::Steer => {
                    // Exact 6 retail Steering Filter rows (`RBR!0x0055f140`):
                    // `CURVE1`, `CURVE2`, `I_SPDFADE`, `I_FADESPD`, `I_RISERATE`, `I_FALLRATE`.
                    vec![
                        slider_row(
                            menu.tr_ui("CURVE1", "CURVE 1"),
                            format!("{:.2}", flt.steer_axis.curve_c2),
                            flt.steer_axis.curve_c2,
                        ),
                        slider_row(
                            menu.tr_ui("CURVE2", "CURVE 2"),
                            format!("{:.2}", flt.steer_axis.curve_c3),
                            flt.steer_axis.curve_c3,
                        ),
                        slider_row(
                            menu.tr_ui("I_SPDFADE", "SPEED FADE"),
                            format!("{:.2}", flt.steer_axis.max_speed_fade),
                            flt.steer_axis.max_speed_fade,
                        ),
                        slider_row(
                            menu.tr_ui("I_FADESPD", "FADE SPEED"),
                            format!("{:.0} KM/H", flt.steer_axis.max_speed_fade_speed * 3.6),
                            flt.steer_axis.max_speed_fade_speed / 55.5556,
                        ),
                        slider_row(
                            menu.tr_ui("I_RISERATE", "RISE RATE"),
                            format!("{:.1} /S", flt.steer_digital.rise_rate),
                            ((flt.steer_digital.rise_rate - 2.0) / 8.0).clamp(0.0, 1.0),
                        ),
                        slider_row(
                            menu.tr_ui("I_FALLRATE", "FALL RATE"),
                            format!("{:.1} /S", flt.steer_digital.fall_rate),
                            ((flt.steer_digital.fall_rate - 2.0) / 8.0).clamp(0.0, 1.0),
                        ),
                    ]
                }
                FilterChannel::Throttle
                | FilterChannel::Footbrake
                | FilterChannel::Handbrake
                | FilterChannel::Clutch => {
                    // Exact 4 retail Pedal Filter rows (`RBR!0x0055f7d0`):
                    // `CURVE1`, `CURVE2`, `I_RISERATE`, `I_FALLRATE`.
                    let ch = match channel {
                        FilterChannel::Throttle => &flt.throttle_axis,
                        FilterChannel::Footbrake => &flt.footbrake_axis,
                        FilterChannel::Handbrake => &flt.handbrake_axis,
                        FilterChannel::Clutch => &flt.clutch_axis,
                        FilterChannel::Steer => unreachable!(),
                    };
                    vec![
                        slider_row(
                            menu.tr_ui("CURVE1", "CURVE 1"),
                            format!("{:.2}", ch.curve_c2),
                            ch.curve_c2,
                        ),
                        slider_row(
                            menu.tr_ui("CURVE2", "CURVE 2"),
                            format!("{:.2}", ch.curve_c3),
                            ch.curve_c3,
                        ),
                        slider_row(
                            menu.tr_ui("I_RISERATE", "RISE RATE"),
                            format!("{:.1} /S", ch.rise_rate),
                            ((ch.rise_rate - 2.0) / 8.0).clamp(0.0, 1.0),
                        ),
                        slider_row(
                            menu.tr_ui("I_FALLRATE", "FALL RATE"),
                            format!("{:.1} /S", ch.fall_rate),
                            ((ch.fall_rate - 2.0) / 8.0).clamp(0.0, 1.0),
                        ),
                    ]
                }
            };
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsKeyBindings => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("CONT_CONFIG", "CONTROLLER SETUP");
            // Strictly the `BindAction::ALL` controller/key binding rows (zero leaked FFB/HUD/voice rows!).
            for act in rbr_formats::profile::BindAction::ALL {
                let is_waiting = menu.awaiting_rebind == Some(act);
                let mut it = RetailMenuItem::button(menu.tr_bind_action(act));
                it.value_text = if is_waiting {
                    menu.tr_ui("PRESSNBUT", "PRESS KEY...")
                } else {
                    let bound = menu.bindings.get(act);
                    if bound.is_empty() {
                        "(UNBOUND)".to_string()
                    } else {
                        bound.to_string()
                    }
                };
                items.push(it);
            }
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsForceFeedback => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK");
            let ffb = &menu.ffb_settings;
            let on_txt = menu.tr_ui("ON", "ON");
            let off_txt = menu.tr_ui("OFF", "OFF");
            // Exact 5 retail `FE[120]` FFB items (`0x00595c60`):
            // `FRCFEEDBK`, `STRENGTH`, `DIRECTION`, `FF_AUTOCENTER`, `FF_TEST`.
            let mut en_it = RetailMenuItem::button(menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK"));
            en_it.kind = RetailMenuItemKind::Toggle { on: ffb.enabled };
            en_it.value_text = if ffb.enabled { on_txt.clone() } else { off_txt.clone() };
            let str_it = RetailMenuItem {
                label: menu.tr_ui("STRENGTH", "STRENGTH"),
                value_text: format!("{:3.0}%", (ffb.gain.clamp(0.0, 1.0) * 100.0).round()),
                kind: RetailMenuItemKind::Slider {
                    fill_01: ffb.gain.clamp(0.0, 1.0),
                },
                icon_sprite: None,
                checked: None,
                badge: None,
                help_text: None,
            };
            let mut dir_it = RetailMenuItem::button(menu.tr_ui("DIRECTION", "DIRECTION"));
            dir_it.kind = RetailMenuItemKind::ListCycle;
            dir_it.value_text = if ffb.invert {
                menu.tr_ui("INVERSE", "INVERSE")
            } else {
                menu.tr_ui("NORMAL", "NORMAL")
            };
            let mut ac_it = RetailMenuItem::button(menu.tr_ui("FF_AUTOCENTER", "AUTOCENTER"));
            ac_it.kind = RetailMenuItemKind::Toggle { on: ffb.autocenter };
            ac_it.value_text = if ffb.autocenter { on_txt } else { off_txt };
            let mut test_it = RetailMenuItem::button(menu.tr_ui("FF_TEST", "TEST"));
            test_it.value_text = menu
                .ffb_test_stage_label
                .clone()
                .unwrap_or_default();
            items = vec![en_it, str_it, dir_it, ac_it, test_it];
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsPacenotes => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_MUSIC);
            heading = menu.tr_ui("PACENOTES", "PACENOTES");
            let h = &menu.hud_config;
            let on_txt = menu.tr_ui("ON", "ON");
            let off_txt = menu.tr_ui("OFF", "OFF");
            let toggle = |label: String, on: bool| {
                let mut it = RetailMenuItem::button(label);
                it.kind = RetailMenuItemKind::Toggle { on };
                it.value_text = if on { on_txt.clone() } else { off_txt.clone() };
                it
            };
            let mut stack_it = RetailMenuItem::button(menu.tr_ui("PN_STACK", "PACENOTE STACK"));
            stack_it.kind = RetailMenuItemKind::ListCycle;
            stack_it.value_text = format!("{}", h.pacenote_stack_count);
            let mut lead_it = RetailMenuItem::button(menu.tr_ui("CALLOUTD", "CALLOUT DISTANCE"));
            lead_it.kind = RetailMenuItemKind::Slider {
                fill_01: ((menu.pacenote_lead_s - 0.05) / 7.95).clamp(0.0, 1.0),
            };
            lead_it.value_text = format!("{:.2} S", menu.pacenote_lead_s);
            let mut lang_it = RetailMenuItem::button(menu.tr_ui("LANGUAGE", "LANGUAGE"));
            lang_it.value_text = menu.speech_locale_code.native_label().to_string();
            lang_it.icon_sprite = Some(menu_sprites::LANGUAGE_FLAGS[0]);
            // Exact 9 retail `FE[124]` items in exact push order (`0x005961f0`):
            // `PACENOTES`, `DISTANCE`, `DIST_CNTDWN`, `IG_CLOCK`, `CHKP_TIMES`,
            // `AID_MARKER`, `PN_STACK`, `CALLOUTD`, `LANGUAGE`.
            items = vec![
                toggle(menu.tr_ui("PACENOTES", "PACENOTES"), h.show_pacenotes),
                toggle(menu.tr_ui("DISTANCE", "DISTANCE"), h.show_pacenote_distance),
                toggle(menu.tr_ui("DIST_CNTDWN", "DISTANCE COUNTDOWN"), h.show_pacenote_countdown),
                toggle(menu.tr_ui("IG_CLOCK", "IN-GAME CLOCK"), h.show_timer),
                toggle(menu.tr_ui("CHKP_TIMES", "CHECKPOINT TIMES"), h.show_checkpoint_times),
                toggle(menu.tr_ui("AID_MARKER", "3D PACENOTE MARKERS"), h.show_3d_pacenotes),
                stack_it,
                lead_it,
                lang_it,
            ];
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::OptionsGears => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_GEARBOX);
            heading = menu.tr_ui("GEARS", "GEARS");
            let g = &menu.gear_settings;
            let on_txt = menu.tr_ui("ON", "ON");
            let off_txt = menu.tr_ui("OFF", "OFF");
            let mut def_it = RetailMenuItem::button(menu.tr_ui("DEF_GEARS", "DEFAULT GEARS"));
            def_it.kind = RetailMenuItemKind::ListCycle;
            def_it.value_text = if g.auto_gears {
                menu.tr_ui("AUTOMATIC", "AUTOMATIC")
            } else {
                menu.tr_ui("MANUAL", "MANUAL")
            };
            let toggle = |label: String, on: bool| {
                let mut it = RetailMenuItem::button(label);
                it.kind = RetailMenuItemKind::Toggle { on };
                it.value_text = if on { on_txt.clone() } else { off_txt.clone() };
                it
            };
            // Exact 4 retail `FE[127]` items in exact push order (`0x00595220`):
            // `DEF_GEARS`, `CS_NEUTRALLOCK`, `GEAR_PROT`, `CLUTCH_HLP`.
            items = vec![
                def_it,
                toggle(menu.tr_ui("CS_NEUTRALLOCK", "NEUTRAL LOCK"), g.neutral_lock),
                toggle(menu.tr_ui("GEAR_PROT", "GEAR PROTECTION"), g.gear_protection),
                toggle(menu.tr_ui("CLUTCH_HLP", "CLUTCH HELP"), g.clutch_help),
            ];
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::PluginsList => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = "PLUGINS".to_string();
            items = vec![
                RetailMenuItem::button("RBR_RX"),
                RetailMenuItem::button("NGP 7.5"),
                RetailMenuItem::button("PACENOTE PLUGIN"),
                RetailMenuItem::button("RBRHUD / TRIPLES / GAUGER / VR"),
                RetailMenuItem::button("RBRCONTROLS"),
                RetailMenuItem::button("DIRECTORS CUT"),
            ];
        }
        RetailPageId::PluginHost { plugin_idx: 2 } => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_MUSIC);
            heading = "PACENOTE PLUGIN".to_string();
            let voice_label = menu
                .voice_packs
                .get(menu.selected_voice_pack)
                .map_or_else(|| "STEVE (EN)".to_string(), |v| v.label.to_uppercase());
            let style_label = menu.active_pacenote_style().to_uppercase();
            let mut voice_it = RetailMenuItem::button("CO-DRIVER VOICE PACK");
            voice_it.kind = RetailMenuItemKind::ListCycle;
            voice_it.value_text = voice_label;
            let mut style_it = RetailMenuItem::button("PACENOTE CALLOUT STYLE");
            style_it.kind = RetailMenuItemKind::ListCycle;
            style_it.value_text = style_label;
            let lead_it = RetailMenuItem {
                label: menu.tr_ui("CALLOUTD", "CALLOUT DISTANCE"),
                value_text: format!("{:.2} S", menu.pacenote_lead_s),
                kind: RetailMenuItemKind::Slider {
                    fill_01: ((menu.pacenote_lead_s - 0.05) / 7.95).clamp(0.0, 1.0),
                },
                icon_sprite: None,
                checked: None,
                badge: None,
                help_text: None,
            };
            items = vec![voice_it, style_it, lead_it];
            selected_idx = selected_idx.min(items.len().saturating_sub(1));
        }
        RetailPageId::PluginHost { plugin_idx: 5 } => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            heading = "DIRECTORS CUT".to_string();
            items = vec![RetailMenuItem::button("BACK")];
            selected_idx = 0;
            right_panel = Some(RetailRightPanel::InfoCard {
                title: "DIRECTORS CUT v1.0.0".to_string(),
                icon_sprite: Some(menu_sprites::ICON_OPTIONS),
                rows: vec![
                    MenuDetailLine {
                        left: "REPLAY CAMERAS".to_string(),
                        right: "TAB / SHIFT+TAB".to_string(),
                        tone: MenuTone::Accent,
                    },
                    MenuDetailLine {
                        left: "FREECAM / MEMORIAL".to_string(),
                        right: "F9".to_string(),
                        tone: MenuTone::Good,
                    },
                    MenuDetailLine {
                        left: "HELP / SHORTCUTS".to_string(),
                        right: "F1 / F2".to_string(),
                        tone: MenuTone::Normal,
                    },
                ],
                description: Some(
                    "PRESS F9 TO TOGGLE RIP RICHARD FRONTEND MEMORIAL (TAB CYCLES 5 SCENES)."
                        .to_string(),
                ),
                gauge: None,
                feature_sprite: None,
            });
        }
        RetailPageId::PluginHost { plugin_idx } => {
            layout_kind = RetailPageLayoutKind::OptionsPage;
            backdrop_preset = 17;
            page_icon = Some(menu_sprites::ICON_OPTIONS);
            let panel = match plugin_idx {
                1 => menu.build_controls_telemetry_panel(),
                3 => menu.build_controls_display_plugins_panel(),
                _ => menu.build_controls_simrig_panel(),
            };
            let (it, rp) = panel_to_retail_items_and_right(&panel, page_icon, None);
            items = it;
            selected_idx = panel.selected_row.min(items.len().saturating_sub(1));
            right_panel = Some(rp);
        }
        RetailPageId::GarageHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_CAR_SETUP);
            heading = menu.tr_ui("CAR_TUNE", "TUNE CAR");
            // Exact 9 retail `FE[89]` items in exact push order (`0x00558c60`):
            // `DIFFERENTIAL`, `SUSPENSION`, `TYRES`, `BRAKES`, `GEARS`,
            // `LOAD_SETTINGS`, `SAVE_SETTINGS`, `DEF_SETT`, `CS_SYMMETRY`.
            let mut diff_it = RetailMenuItem::button(menu.tr_ui("DIFFERENTIAL", "DIFFERENTIAL"));
            diff_it.icon_sprite = Some(menu_sprites::ICON_DIFF);
            let mut susp_it = RetailMenuItem::button(menu.tr_ui("SUSPENSION", "SUSPENSION"));
            susp_it.icon_sprite = Some(menu_sprites::ICON_SUSPENSION);
            let mut tyre_it = RetailMenuItem::button(menu.tr_ui("TYRES", "TYRES"));
            tyre_it.icon_sprite = Some(menu_sprites::ICON_CAR_SETUP);
            let mut brk_it = RetailMenuItem::button(menu.tr_ui("BRAKES", "BRAKES"));
            brk_it.icon_sprite = Some(menu_sprites::ICON_BRAKES);
            let mut gear_it = RetailMenuItem::button(menu.tr_ui("GEARS", "GEARS"));
            gear_it.icon_sprite = Some(menu_sprites::ICON_GEARBOX);
            let mut load_it = RetailMenuItem::button(menu.tr_ui("LOAD_SETTINGS", "LOAD SETTINGS"));
            load_it.icon_sprite = Some(menu_sprites::ICON_SAVE);
            let mut save_it = RetailMenuItem::button(menu.tr_ui("SAVE_SETTINGS", "SAVE SETTINGS"));
            save_it.icon_sprite = Some(menu_sprites::ICON_SAVE);
            let def_it = RetailMenuItem::button(menu.tr_ui("DEF_SETT", "DEFAULT SETTINGS"));
            let mut sym_it = RetailMenuItem::button(menu.tr_ui("CS_SYMMETRY", "SYMMETRICAL EDITING"));
            sym_it.kind = RetailMenuItemKind::Toggle { on: menu.setup_symmetry };
            sym_it.value_text = if menu.setup_symmetry {
                menu.tr_ui("ON", "ON")
            } else {
                menu.tr_ui("OFF", "OFF")
            };
            items = vec![
                diff_it, susp_it, tyre_it, brk_it, gear_it, load_it, save_it, def_it, sym_it,
            ];
        }
        RetailPageId::GarageDifferentialHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_DIFF);
            heading = menu.tr_ui("DIFFERENTIAL", "DIFFERENTIAL");
            items = vec![
                RetailMenuItem::button(menu.tr_ui("DIFFERENTIAL", "DIFFERENTIAL TORQUE")),
                RetailMenuItem::button("DIFFERENTIAL MAPS"),
            ];
        }
        RetailPageId::GarageSuspensionHub => {
            layout_kind = RetailPageLayoutKind::StandardList;
            backdrop_preset = 2;
            page_icon = Some(menu_sprites::ICON_SUSPENSION);
            heading = menu.tr_ui("SUSPENSION", "SUSPENSION");
            // Exact 5 retail Suspension sub-hub items (`0x00556f70`):
            // `CS_DAMPERS`, `CS_SPRINGS`, `CS_GEOMETRY_F`, `CS_GEOMETRY_R`, `CS_ROLLBAR`.
            items = vec![
                RetailMenuItem::button(menu.tr_ui("CS_DAMPERS", "DAMPERS")),
                RetailMenuItem::button(menu.tr_ui("CS_SPRINGS", "SPRINGS")),
                RetailMenuItem::button(menu.tr_ui("CS_GEOMETRY_F", "GEOMETRY FRONT")),
                RetailMenuItem::button(menu.tr_ui("CS_GEOMETRY_R", "GEOMETRY REAR")),
                RetailMenuItem::button(menu.tr_ui("CS_ROLLBAR", "ANTI-ROLL BARS")),
            ];
        }
        RetailPageId::GarageEditor => {
            layout_kind = RetailPageLayoutKind::GaragePage;
            backdrop_preset = 17;
            page_icon = Some(match menu.garage_sub_page {
                GarageSubPage::Springs | GarageSubPage::Dampers | GarageSubPage::Geometry => {
                    menu_sprites::ICON_SUSPENSION
                }
                GarageSubPage::DiffTorque | GarageSubPage::DiffMaps => menu_sprites::ICON_DIFF,
                GarageSubPage::BrakesTyresGears => menu_sprites::ICON_BRAKES,
            });
            let panel = menu.build_garage_panel();
            let (it, rp) = panel_to_retail_items_and_right(&panel, page_icon, None);
            items = it;
            selected_idx = panel.selected_row.min(items.len().saturating_sub(1));
            sub_tabs = panel.sub_tabs;
            active_sub_tab = panel.active_sub_tab;
            max_visible_rows = 16;
            right_panel = Some(rp);
        }
        RetailPageId::Credits => {
            layout_kind = RetailPageLayoutKind::CreditsPage;
            backdrop_preset = 10;
            page_icon = Some(menu_sprites::ICON_RALLY_INFO);
            heading = menu.tr_ui("CREDITS", "CREDITS");
            let (total_pages, lines) = if let Some(doc) = &menu.credits_doc {
                let tot = doc.page_count().max(1);
                let p = doc.pages.get(menu.credits_page % tot);
                let ls = p.map_or_else(Vec::new, |pg| {
                    pg.lines
                        .iter()
                        .map(|ln| {
                            let tag = match ln.style {
                                CreditsLineStyle::Heading => 2,
                                CreditsLineStyle::Body => 0,
                                CreditsLineStyle::Spacer => 4,
                            };
                            (ln.text.clone(), tag)
                        })
                        .collect()
                });
                (tot, ls)
            } else {
                (1, vec![("RICHARD BURNS RALLY".to_string(), 1)])
            };
            right_panel = Some(RetailRightPanel::Credits {
                page_idx: menu.credits_page,
                total_pages,
                paused: menu.credits_paused,
                lines,
            });
            footer_prompts = vec![
                (Some(menu_sprites::KEYCAP_ARROWS), "PREV / NEXT PAGE".to_string()),
                (Some(menu_sprites::KEYCAP_SELECT), "PAUSE / RESUME".to_string()),
                (Some(menu_sprites::KEYCAP_BACK), menu.tr_ui("BACK", "BACK")),
            ];
        }
    }

    // `A6-O2-1`: Keep action/confirm/capture rows typed as `Button` (preserving live axis meter
    // `Slider` visuals on `PluginHost { plugin_idx: 4 }` (`RBRControls`) rows `0,4,8,12,16` while routing their clicks to `Enter`).
    for (idx, it) in items.iter_mut().enumerate() {
        let is_simrig_live_meter =
            matches!(page, RetailPageId::PluginHost { plugin_idx: 4 }) && idx < 20 && idx.is_multiple_of(4);
        if !is_simrig_live_meter
            && it.kind != RetailMenuItemKind::Disabled
            && is_enter_confirm_row(menu, page, idx)
        {
            it.kind = RetailMenuItemKind::Button;
        }
    }

    let prev_scroll = fe.page_scroll.get(&page).copied().unwrap_or(0);
    let scroll_offset = compute_scroll(selected_idx, items.len(), max_visible_rows, prev_scroll);

    let modal = fe.modal.as_ref().map(|m| RetailModalDialog {
        title: m.title.clone(),
        body_lines: m.body_lines.clone(),
        buttons: m.buttons.clone(),
        selected_btn: m.selected_btn,
        hovered_btn: m.hovered_btn,
        icon_sprite: m.icon_sprite,
    });
    let osk = fe.osk.as_ref().map(|o| RetailOnScreenKeyboard {
        title: o.title.clone(),
        input_text: o.input_text.clone(),
        max_len: o.max_len,
        selected_key: o.selected_key,
        hovered_key: o.hovered_key,
        lowercase: o.lowercase,
    });

    RetailFrontendView {
        layout_kind,
        backdrop_preset,
        backdrop_wipe_01: fe.backdrop_wipe_01,
        heading,
        subheading,
        breadcrumb,
        page_icon,
        items,
        selected_idx,
        hovered_idx: fe.hovered_item,
        cursor_slot_anim: fe.cursor_slot_anim,
        scroll_offset,
        max_visible_rows,
        sub_tabs,
        active_sub_tab,
        hovered_sub_tab: fe.hovered_sub_tab,
        right_panel,
        modal,
        osk,
        footer_prompts,
        status_message: menu.status_message.clone(),
        palette: fe.palette,
        has_3d_backdrop: menu.backdrop_active,
        center_menu_4_3: menu.center_menu_4_3,
    }
}

/// Switches the active profile to `idx` and refreshes profile-dependent menu state.
pub fn select_profile_by_index(menu: &mut LauncherMenu, idx: usize) {
    if idx >= menu.profiles.len() {
        return;
    }
    menu.selected_profile = idx;
    if let Some(p) = menu.profiles.get(idx).cloned() {
        menu.selected_voice_pack = menu
            .voice_packs
            .iter()
            .position(|v| v.id.eq_ignore_ascii_case(&p.voice_pack))
            .unwrap_or(0);
        menu.selected_style = menu
            .pacenote_styles
            .iter()
            .position(|s| s.eq_ignore_ascii_case(&p.pacenote_style))
            .unwrap_or(0);
        menu.pacenote_lead_s = p.pacenote_lead_s;
        menu.gear_settings = p.gear_settings;
        menu.session_auto_gears = None;
        menu.player_preferred_cameras[0] =
            if matches!(p.preferred_camera_mode, 1 | 3 | 4 | 5) {
                p.preferred_camera_mode
            } else {
                4
            };
        menu.sync_school_from_active_profile();
        menu.refresh_trophy_cabinet();
        let _ = menu.persist_controls_ini();
        menu.status_message = Some(format!("ACTIVE PROFILE: {}", p.name.to_uppercase()));
    }
}

/// Creates a brand-new driver profile from `COnScreenKeyboard` input and selects it (`A6-O5-5`).
fn create_and_select_profile(menu: &mut LauncherMenu, raw_name: &str) {
    let trimmed = raw_name.trim();
    if trimmed.is_empty() {
        menu.status_message = Some("PROFILE NAME CANNOT BE EMPTY".to_string());
        return;
    }
    let mut prof = DriverProfile::new(trimmed);
    if let Some(existing) = menu
        .profiles
        .iter()
        .position(|p| p.name.eq_ignore_ascii_case(&prof.name))
    {
        select_profile_by_index(menu, existing);
        return;
    }
    prof.voice_pack = menu.active_voice_pack_id();
    prof.pacenote_style = menu.active_pacenote_style();
    prof.pacenote_lead_s = menu.pacenote_lead_s;
    prof.preferred_camera_mode = menu.player_preferred_cameras[0];
    prof.gear_settings = menu.gear_settings;
    let pro_path = menu
        .saves_dir
        .join("profiles")
        .join(prof.canonical_rbr_filename(0));
    let _ = prof.save_pro(&pro_path);
    prof.source_path = Some(pro_path);
    menu.profiles.push(prof);
    let idx = menu.profiles.len() - 1;
    select_profile_by_index(menu, idx);
}

/// Synchronizes `menu.active_tab`, `menu.retail_fe.page_selected`, `cursor_slot_anim`, and
/// `page_scroll` with the authoritative domain cursor for `page` (`T4A-V-5`, `T4A-V-6`, `A6-O2-2`).
pub fn sync_page_cursor(menu: &mut LauncherMenu, page: RetailPageId) {
    sync_legacy_tab_for_page(menu, page);
    let sel = current_selected_index_for_page(menu, page);
    menu.retail_fe.set_selected(page, sel);
    menu.retail_fe.cursor_slot_anim = sel as f32;
    persist_scroll_for_page(menu, page);
}

/// Persists the computed `scroll_offset` into `menu.retail_fe.page_scroll` so scrollable lists
/// stay anchored cleanly on `ArrowUp`/`ArrowDown` instead of jumping (`T4A-V-5`).
pub fn persist_scroll_for_page(menu: &mut LauncherMenu, page: RetailPageId) {
    let view = build_retail_frontend_view(menu, None);
    let next_scroll = compute_scroll(
        view.selected_idx,
        view.items.len(),
        view.max_visible_rows,
        menu.retail_fe.page_scroll.get(&page).copied().unwrap_or(0),
    );
    menu.retail_fe.page_scroll.insert(page, next_scroll);
}

fn is_blocked_legacy_tab_key(code: KeyCode) -> bool {
    matches!(
        code,
        KeyCode::Digit1
            | KeyCode::Digit2
            | KeyCode::Digit3
            | KeyCode::Digit4
            | KeyCode::Digit5
            | KeyCode::Digit6
            | KeyCode::BracketLeft
            | KeyCode::BracketRight
            | KeyCode::Tab
    )
}

/// Handles printable character input while `COnScreenKeyboard` is active (`RBR!0x004508d0`,
/// rejecting `'$'` `0x24`). Returns `true` if consumed.
pub fn handle_retail_text_char(menu: &mut LauncherMenu, ch: char) -> bool {
    if !menu.retail_fe.enabled {
        return false;
    }
    let Some(osk) = menu.retail_fe.osk.as_mut() else {
        return false;
    };
    if ch == '$' || ch.is_control() {
        return false;
    }
    if ch.is_ascii() && osk.input_text.chars().count() < osk.max_len {
        let out_ch = if osk.lowercase {
            ch.to_ascii_lowercase()
        } else {
            ch.to_ascii_uppercase()
        };
        osk.input_text.push(out_ch);
        let lookup_code = ch.to_ascii_uppercase() as u8;
        if let Some(pos) = OSK_KEY_SPECS.iter().position(|k| k.code == lookup_code) {
            osk.selected_key = pos;
        }
        menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        return true;
    }
    false
}

/// Processes a key event when `menu.retail_fe.enabled` is active.
/// Set `is_repeat = true` for OS autorepeat ticks to enforce retail's `0.07 s` debounce (`0x0072c07c`).
pub fn handle_retail_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    can_resume: bool,
    is_repeat: bool,
) -> MenuCommand {
    // Let active input rebind / HID capture / telemetry text edits run unimpeded first.
    if menu.is_capturing_input() {
        return menu.handle_key_legacy_direct(code, can_resume);
    }

    // Normalize `NumpadEnter` to `Enter` across all retail modals, OSK, and menus (`T4A-V-10`).
    let code = if code == KeyCode::NumpadEnter {
        KeyCode::Enter
    } else {
        code
    };

    // Retail `CPCKeyboard` 70 ms auto-repeat debounce (`0x004502aa`, `0x0072c07c`).
    if is_repeat
        && matches!(
            code,
            KeyCode::ArrowUp
                | KeyCode::ArrowDown
                | KeyCode::ArrowLeft
                | KeyCode::ArrowRight
                | KeyCode::PageUp
                | KeyCode::PageDown
        )
    {
        if menu.retail_fe.key_repeat_cooldown_s > 0.0 {
            return MenuCommand::None;
        }
        menu.retail_fe.key_repeat_cooldown_s = RETAIL_KEY_REPEAT_DEBOUNCE_S;
    }

    // 1. Active `COnScreenKeyboard` captures all navigation keys (`0x0057d5c0`).
    if menu.retail_fe.osk.is_some() {
        let prev = menu.retail_fe.current_page();
        let cmd = handle_osk_key(menu, code);
        let cur = menu.retail_fe.current_page();
        if cur != prev {
            sync_page_cursor(menu, cur);
        }
        return cmd;
    }

    // 2. Active `CMessageBoxDaemon` modal captures all navigation keys (`0x0058a170`).
    if menu.retail_fe.modal.is_some() {
        let prev = menu.retail_fe.current_page();
        let cmd = handle_modal_key(menu, code);
        let cur = menu.retail_fe.current_page();
        if cur != prev {
            sync_page_cursor(menu, cur);
        }
        return cmd;
    }

    menu.status_message = None;
    let prev_page = menu.retail_fe.current_page();

    // Sync `menu.active_tab` / subpages for delegated pages so existing domain handlers stay exact.
    sync_legacy_tab_for_page(menu, prev_page);

    let cmd = match prev_page {
        RetailPageId::SelectProfile => handle_select_profile_key(menu, code),
        RetailPageId::MainMenu => handle_main_menu_key(menu, code, can_resume),
        RetailPageId::RallySchoolHub => handle_school_hub_key(menu, code),
        RetailPageId::RallySchoolLessons { advanced } => {
            handle_school_lessons_key(menu, code, advanced)
        }
        RetailPageId::QuickRallyCountry => handle_qr_country_key(menu, code),
        RetailPageId::QuickRallyStage { category_idx } => {
            handle_qr_stage_key(menu, code, category_idx)
        }
        RetailPageId::QuickRallyWeather => handle_qr_weather_key(menu, code),
        RetailPageId::QuickRallyCar => handle_car_select_key(menu, code, false),
        RetailPageId::TransmissionSelect { target } => {
            handle_transmission_select_key(menu, code, target)
        }
        RetailPageId::QuickRallySetup => handle_stage_setup_key(menu, code, false),
        RetailPageId::RbcWelcome => handle_rbc_welcome_key(menu, code),
        RetailPageId::RbcStageSelect => handle_rbc_stage_key(menu, code),
        RetailPageId::RbcCarSelect => handle_car_select_key(menu, code, true),
        RetailPageId::RbcSetup => handle_stage_setup_key(menu, code, true),
        RetailPageId::ServiceParkTyres => handle_service_park_tyres_key(menu, code),
        RetailPageId::MultiplayerHub if menu.active_hotseat.is_none() => {
            handle_multiplayer_setup_key(menu, code)
        }
        RetailPageId::DriverProfileHub => handle_driver_profile_hub_key(menu, code),
        RetailPageId::ProfileBrowser => handle_profile_browser_key(menu, code),
        RetailPageId::LoadPacecar => handle_load_pacecar_key(menu, code),
        RetailPageId::OptionsMain => handle_options_main_key(menu, code),
        RetailPageId::OptionsScreen => handle_options_screen_key(menu, code),
        RetailPageId::OptionsLanguage => handle_options_language_key(menu, code, false),
        RetailPageId::OptionsPacenoteLanguage => handle_options_language_key(menu, code, true),
        RetailPageId::OptionsAudio => handle_options_audio_key(menu, code, can_resume),
        RetailPageId::OptionsControlsHub => handle_options_controls_hub_key(menu, code),
        RetailPageId::OptionsFilterHub => handle_options_filter_hub_key(menu, code),
        RetailPageId::OptionsFilterEditor { channel } => {
            handle_options_filter_editor_key(menu, code, channel)
        }
        RetailPageId::OptionsKeyBindings => handle_options_keybindings_key(menu, code, can_resume),
        RetailPageId::OptionsForceFeedback => {
            handle_options_force_feedback_key(menu, code, can_resume)
        }
        RetailPageId::OptionsPacenotes => handle_options_pacenotes_key(menu, code),
        RetailPageId::OptionsGears => handle_options_gears_key(menu, code),
        RetailPageId::PluginsList => handle_plugins_list_key(menu, code),
        RetailPageId::PluginHost { plugin_idx: 2 } => handle_pacenote_plugin_key(menu, code),
        RetailPageId::GarageHub => handle_garage_hub_key(menu, code),
        RetailPageId::GarageDifferentialHub => handle_garage_diff_hub_key(menu, code),
        RetailPageId::GarageSuspensionHub => handle_garage_susp_hub_key(menu, code),
        RetailPageId::Credits => handle_credits_page_key(menu, code),
        // Delegated rich domain editors rendered in retail 640×480 style!
        RetailPageId::RallySeasonHub
        | RetailPageId::ServiceParkRepair
        | RetailPageId::MultiplayerHub
        | RetailPageId::LoadReplay
        | RetailPageId::PluginHost { .. }
        | RetailPageId::GarageEditor => {
            handle_delegated_domain_key(menu, prev_page, code, can_resume)
        }
    };

    // Keep cursor & scroll persisted across page pushes/pops and within-page moves (`T4A-V-5`, `T4A-V-6`).
    let cur_page = menu.retail_fe.current_page();
    if cur_page != prev_page {
        sync_page_cursor(menu, cur_page);
    } else {
        persist_scroll_for_page(menu, cur_page);
    }
    cmd
}

fn sync_legacy_tab_for_page(menu: &mut LauncherMenu, page: RetailPageId) {
    match page {
        RetailPageId::QuickRallyCountry
        | RetailPageId::QuickRallyStage { .. }
        | RetailPageId::QuickRallyWeather
        | RetailPageId::QuickRallyCar
        | RetailPageId::TransmissionSelect {
            target: TransmissionTarget::QuickRally | TransmissionTarget::Rbc,
        }
        | RetailPageId::QuickRallySetup
        | RetailPageId::RbcWelcome
        | RetailPageId::RbcStageSelect
        | RetailPageId::RbcCarSelect
        | RetailPageId::RbcSetup => {
            menu.active_tab = MenuTab::SingleStage;
        }
        RetailPageId::RallySeasonHub
        | RetailPageId::ServiceParkRepair
        | RetailPageId::ServiceParkTyres
        | RetailPageId::MultiplayerHub => {
            menu.active_tab = MenuTab::Rally;
            menu.rally_sub_page = RallySubPage::CampaignAndHotseat;
        }
        RetailPageId::RallySchoolHub
        | RetailPageId::RallySchoolLessons { .. }
        | RetailPageId::TransmissionSelect {
            target: TransmissionTarget::School { .. },
        } => {
            menu.active_tab = MenuTab::School;
        }
        RetailPageId::GarageHub
        | RetailPageId::GarageDifferentialHub
        | RetailPageId::GarageSuspensionHub
        | RetailPageId::GarageEditor => {
            menu.active_tab = MenuTab::Garage;
        }
        RetailPageId::LoadReplay | RetailPageId::LoadPacecar => {
            menu.active_tab = MenuTab::Replays;
        }
        RetailPageId::OptionsScreen | RetailPageId::OptionsAudio => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::AudioAndHud;
        }
        RetailPageId::OptionsKeyBindings
        | RetailPageId::OptionsPacenotes
        | RetailPageId::OptionsGears
        | RetailPageId::PluginHost { plugin_idx: 2 } => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::GeneralAndKeys;
        }
        RetailPageId::PluginHost { plugin_idx: 4 } => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::SimRigAndAxes;
        }
        RetailPageId::OptionsFilterHub
        | RetailPageId::OptionsFilterEditor { .. }
        | RetailPageId::OptionsForceFeedback => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::CameraFfbFilters;
        }
        RetailPageId::PluginHost { plugin_idx: 1 } => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::Telemetry;
        }
        RetailPageId::PluginHost { plugin_idx: 3 } => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::DisplayPlugins;
        }
        RetailPageId::Credits => {
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::Credits;
        }
        // `A6-O2-2`: Never leave `active_tab` stuck on `Controls` or `Rally` when returning to
        // root / hub / profile / plugin-list pages (which broke JoyToKey nav, Attract Demo, and
        // leaked Podium `prize.arp` onto `MainMenu`).
        RetailPageId::MainMenu
        | RetailPageId::SelectProfile
        | RetailPageId::DriverProfileHub
        | RetailPageId::ProfileBrowser
        | RetailPageId::PluginsList
        | RetailPageId::PluginHost { plugin_idx: 5 }
        | RetailPageId::OptionsMain
        | RetailPageId::OptionsControlsHub
        | RetailPageId::OptionsLanguage
        | RetailPageId::OptionsPacenoteLanguage => {
            menu.active_tab = MenuTab::SingleStage;
        }
        _ => {}
    }
}

fn wrap_step(cur: usize, len: usize, delta: isize) -> usize {
    if len == 0 {
        return 0;
    }
    let l = len as isize;
    ((cur as isize + delta).rem_euclid(l)) as usize
}

fn handle_osk_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let Some(mut osk) = menu.retail_fe.osk.take() else {
        return MenuCommand::None;
    };
    let mut keep = true;
    let mut commit_text: Option<(RetailOskTarget, String)> = None;
    match code {
        KeyCode::Escape => {
            keep = false;
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        KeyCode::Backspace => {
            osk.input_text.pop();
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowLeft => {
            osk.selected_key = osk_navigate(osk.selected_key, -1, 0);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowRight => {
            osk.selected_key = osk_navigate(osk.selected_key, 1, 0);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::ArrowUp => {
            osk.selected_key = osk_navigate(osk.selected_key, 0, -1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown => {
            osk.selected_key = osk_navigate(osk.selected_key, 0, 1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::NumpadEnter => {
            let spec = OSK_KEY_SPECS[osk.selected_key.min(OSK_KEY_COUNT - 1)];
            match spec.code {
                0x0a => {
                    // Retail `ENTER` (`key 21`, `0x57d016`): commits when text is non-empty!
                    if !osk.input_text.trim().is_empty() {
                        commit_text = Some((osk.target, osk.input_text.clone()));
                        keep = false;
                        menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                    } else {
                        menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
                    }
                }
                0x00 => {
                    // Retail `CANCEL` (`key 42`)
                    keep = false;
                    menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
                }
                0x08 => {
                    // Retail `BACKSPACE` (`key 10`)
                    osk.input_text.pop();
                    menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
                }
                0x0d => {
                    // Retail `SHIFT` (`key 44`): toggles uppercase / lowercase!
                    osk.lowercase = !osk.lowercase;
                    menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
                }
                0x20 => {
                    // Retail `SPACE` (`key 43`)
                    if osk.input_text.chars().count() < osk.max_len {
                        osk.input_text.push(' ');
                    }
                    menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                }
                ch_byte => {
                    if osk.input_text.chars().count() < osk.max_len {
                        let c = ch_byte as char;
                        osk.input_text.push(if osk.lowercase {
                            c.to_ascii_lowercase()
                        } else {
                            c
                        });
                    }
                    menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                }
            }
        }
        _ => {}
    }
    if keep {
        menu.retail_fe.osk = Some(osk);
    }
    if let Some((target, txt)) = commit_text {
        match target {
            RetailOskTarget::NewProfile => {
                create_and_select_profile(menu, &txt);
                if menu.retail_fe.current_page() == RetailPageId::SelectProfile {
                    menu.retail_fe.set_root(RetailPageId::MainMenu);
                }
            }
            RetailOskTarget::HotseatPlayerName(slot) => {
                if !txt.trim().is_empty() {
                    menu.hotseat_draft.set_player_name(slot, &txt);
                }
            }
        }
    }
    MenuCommand::None
}

fn handle_modal_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let Some(mut modal) = menu.retail_fe.modal.take() else {
        return MenuCommand::None;
    };
    let n = modal.buttons.len().max(1);
    match code {
        KeyCode::ArrowUp | KeyCode::ArrowLeft | KeyCode::KeyW | KeyCode::KeyA => {
            modal.selected_btn = wrap_step(modal.selected_btn, n, -1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            menu.retail_fe.modal = Some(modal);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::ArrowRight | KeyCode::KeyS | KeyCode::KeyD => {
            modal.selected_btn = wrap_step(modal.selected_btn, n, 1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            menu.retail_fe.modal = Some(modal);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::NumpadEnter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            execute_modal_button(menu, modal.action, modal.selected_btn)
        }
        _ => {
            menu.retail_fe.modal = Some(modal);
            MenuCommand::None
        }
    }
}

fn execute_modal_button(
    menu: &mut LauncherMenu,
    action: RetailModalAction,
    btn_idx: usize,
) -> MenuCommand {
    match action {
        RetailModalAction::ConfirmExit => {
            if btn_idx == 0 {
                MenuCommand::Quit
            } else {
                MenuCommand::None
            }
        }
        RetailModalAction::ConfirmResetDefaults => {
            if btn_idx == 0 {
                // Retail `RBR!0x005938e7 -> 0x00586150` (`A6-O4-5`, `R1-A6-3`): reset all option
                // subsystems including `rbr_ini_settings` (reloaded from baseline `RichardBurnsRally.ini`),
                // input filters, `[NGP]` FFB baseline, HUD (with `show_fps` synced to `rbr_ini_settings`),
                // pacenote lead, and camera.
                menu.gear_settings = Default::default();
                menu.session_auto_gears = None;
                menu.audio_mixer = rbr_audio::AudioMixerGains::retail_default();
                menu.rbr_ini_settings =
                    rbr_formats::ini::load_rbr_ini_settings(&menu.game_root);
                menu.ffb_settings = crate::menu::seed_ffb_from_ngp_ini(&menu.game_root);
                menu.input_filter =
                    crate::input::load_rbr_input_filter_baseline(&menu.game_root);
                menu.hud_config = Default::default();
                menu.hud_config.show_fps = menu.rbr_ini_settings.show_fps;
                menu.pacenote_lead_s = rbr_gameplay::DEFAULT_CALLOUT_LEAD_S;
                menu.camera_settings = Default::default();
                let _ = menu.persist_controls_ini();
                menu.save_active_profile();
                menu.status_message = Some("DEFAULT SETTINGS RESTORED".to_string());
                menu.apply_controls_cmd()
            } else {
                MenuCommand::None
            }
        }
        RetailModalAction::ConfirmAbandonSeason => {
            if btn_idx == 0 {
                menu.active_campaign = None;
                menu.retail_fe.clear_selected_tyre_compound();
                menu.retail_fe.set_root(RetailPageId::MainMenu);
                menu.status_message = Some("SEASON ABANDONED".to_string());
            }
            MenuCommand::None
        }
        RetailModalAction::ConfirmUnsavedGarage => match btn_idx {
            0 => {
                // Save & exit Garage
                let _ = menu.save_current_garage_setup();
                menu.retail_fe.garage_dirty = false;
                menu.retail_fe.pop_page();
                MenuCommand::None
            }
            1 => {
                // Discard & exit Garage (`A6-O5-4`: clear `setup_car_key` so `reload_setup_for_selected_car`
                // reloads stock defaults instead of fast-returning on matching key).
                menu.retail_fe.garage_dirty = false;
                menu.setup_car_key.clear();
                menu.reload_setup_for_selected_car();
                menu.retail_fe.pop_page();
                MenuCommand::None
            }
            _ => MenuCommand::None,
        },
    }
}

fn handle_select_profile_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let len = menu.profiles.len() + 1;
    let page = RetailPageId::SelectProfile;
    let cur = menu.retail_fe.selected_for(page).min(len.saturating_sub(1));
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            if cur < menu.profiles.len() {
                select_profile_by_index(menu, cur);
                menu.retail_fe.set_root(RetailPageId::MainMenu);
            } else {
                menu.retail_fe.osk = Some(RetailOskState {
                    target: RetailOskTarget::NewProfile,
                    title: menu.tr_ui("CREATE_PROFILE", "CREATE NEW PROFILE"),
                    input_text: String::new(),
                    max_len: 16,
                    selected_key: 0,
                    hovered_key: None,
                    lowercase: false,
                });
            }
        }
        KeyCode::Escape => {
            menu.retail_fe.set_root(RetailPageId::MainMenu);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_main_menu_key(menu: &mut LauncherMenu, code: KeyCode, can_resume: bool) -> MenuCommand {
    let page = RetailPageId::MainMenu;
    let cur = menu.retail_fe.selected_for(page).min(8);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 9, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 9, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape => {
            if can_resume {
                menu.open = false;
                menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
                MenuCommand::CloseResume
            } else {
                open_exit_confirm_modal(menu);
                MenuCommand::None
            }
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            // `R1-A6-4` (`RBR!0x005abed8..0x005abf23`): clear any stale Quick Rally weather choice
            // whenever starting a fresh flow from `MainMenu`.
            menu.quick_rally_weather_choice = None;
            match cur {
                0 => {
                    menu.active_tab = MenuTab::School;
                    menu.retail_fe.push_page(RetailPageId::RallySchoolHub);
                }
                1 => {
                    if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                        menu.active_run_mode = ActiveRunMode::SingleStage;
                    }
                    menu.active_tab = MenuTab::SingleStage;
                    menu.retail_fe.push_page(RetailPageId::QuickRallyCountry);
                }
                2 => {
                    if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                        menu.active_run_mode = ActiveRunMode::SingleStage;
                    }
                    menu.active_tab = MenuTab::Rally;
                    menu.rally_sub_page = RallySubPage::CampaignAndHotseat;
                    menu.retail_fe.push_page(RetailPageId::RallySeasonHub);
                }
                3 => {
                    if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                        menu.active_run_mode = ActiveRunMode::SingleStage;
                    }
                    menu.active_tab = MenuTab::Rally;
                    menu.rally_sub_page = RallySubPage::CampaignAndHotseat;
                    menu.retail_fe.push_page(RetailPageId::MultiplayerHub);
                }
                4 => {
                    if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                        menu.active_run_mode = ActiveRunMode::SingleStage;
                    }
                    menu.active_tab = MenuTab::SingleStage;
                    menu.retail_fe.push_page(RetailPageId::RbcWelcome);
                }
                5 => {
                    menu.retail_fe.push_page(RetailPageId::DriverProfileHub);
                }
                6 => {
                    menu.active_tab = MenuTab::Controls;
                    menu.retail_fe.push_page(RetailPageId::OptionsMain);
                }
                7 => {
                    menu.active_tab = MenuTab::Controls;
                    menu.controls_sub_page = ControlsSubPage::Credits;
                    menu.credits_page = 0;
                    menu.credits_timer_s = 0.0;
                    menu.credits_paused = false;
                    menu.retail_fe.push_page(RetailPageId::Credits);
                }
                _ => open_exit_confirm_modal(menu),
            }
            MenuCommand::None
        }
        _ => MenuCommand::None,
    }
}

fn open_exit_confirm_modal(menu: &mut LauncherMenu) {
    menu.retail_fe.modal = Some(RetailModalState {
        action: RetailModalAction::ConfirmExit,
        title: menu.tr_ui("EXIT", "EXIT"),
        body_lines: vec![
            menu.tr_ui("EXIT_CONFIRM", "ARE YOU SURE YOU WANT TO QUIT TO DESKTOP?"),
        ],
        buttons: vec![menu.tr_ui("YES", "YES"), menu.tr_ui("NO", "NO")],
        selected_btn: 1,
        hovered_btn: None,
        icon_sprite: Some(menu_sprites::ICON_WARNING),
    });
}

fn handle_school_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::RallySchoolHub;
    let cur = menu.retail_fe.selected_for(page).min(1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW | KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, 1 - cur);
            menu.retail_fe.pending_sfx.push(if matches!(code, KeyCode::ArrowUp | KeyCode::KeyW) {
                UiSfxKind::CursorUp
            } else {
                UiSfxKind::CursorDown
            });
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            let advanced = cur == 1;
            let trans_page = RetailPageId::TransmissionSelect {
                target: TransmissionTarget::School { advanced },
            };
            menu.retail_fe
                .set_selected(trans_page, usize::from(menu.gear_settings.auto_gears));
            menu.retail_fe.push_page(trans_page);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            // `A6-O5-1`: Leaving Rally School back to MainMenu clears stale RallySchool run mode
            // so Attract Demo audio ducking and non-School Garage editing are never locked out.
            if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                menu.active_run_mode = ActiveRunMode::SingleStage;
            }
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_school_lessons_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    advanced: bool,
) -> MenuCommand {
    let page = RetailPageId::RallySchoolLessons { advanced };
    let base = if advanced { 6 } else { 0 };
    let len = if advanced {
        menu.school.lessons.len().saturating_sub(6)
    } else {
        6.min(menu.school.lessons.len())
    };
    let cur = menu.retail_fe.selected_for(page).min(len.saturating_sub(1));
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, len, -1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_lesson = (base + next).min(menu.school.lessons.len().saturating_sub(1));
            menu.selected_school_briefing_page = 0;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, len, 1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_lesson = (base + next).min(menu.school.lessons.len().saturating_sub(1));
            menu.selected_school_briefing_page = 0;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            if menu.retail_fe.current_page() == RetailPageId::MainMenu
                && matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. })
            {
                menu.active_run_mode = ActiveRunMode::SingleStage;
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ => {
            if is_blocked_legacy_tab_key(code) {
                return MenuCommand::None;
            }
            menu.selected_lesson = (base + cur).min(menu.school.lessons.len().saturating_sub(1));
            menu.handle_key_legacy_direct(code, false)
        }
    }
}

fn handle_qr_country_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::QuickRallyCountry;
    let len = QUICK_RALLY_CATEGORIES.len();
    let cur = menu.retail_fe.selected_for(page).min(len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            let indices = filtered_stage_indices(menu, cur);
            if let Some(&first) = indices.first()
                && !indices.contains(&menu.selected_stage)
            {
                menu.set_selected_stage(first);
            }
            let pos = indices
                .iter()
                .position(|&i| i == menu.selected_stage)
                .unwrap_or(0);
            let next_page = RetailPageId::QuickRallyStage { category_idx: cur };
            menu.retail_fe.set_selected(next_page, pos);
            menu.retail_fe.push_page(next_page);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_qr_stage_key(menu: &mut LauncherMenu, code: KeyCode, category_idx: usize) -> MenuCommand {
    let indices = filtered_stage_indices(menu, category_idx);
    let len = indices.len();
    let cur = indices
        .iter()
        .position(|&i| i == menu.selected_stage)
        .unwrap_or(0);
    let page = RetailPageId::QuickRallyStage { category_idx };
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, len, -1);
            if let Some(&st_idx) = indices.get(next) {
                menu.set_selected_stage(st_idx);
                menu.retail_fe.set_selected(page, next);
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, len, 1);
            if let Some(&st_idx) = indices.get(next) {
                menu.set_selected_stage(st_idx);
                menu.retail_fe.set_selected(page, next);
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::PageUp => {
            let next = cur.saturating_sub(10);
            if let Some(&st_idx) = indices.get(next) {
                menu.set_selected_stage(st_idx);
                menu.retail_fe.set_selected(page, next);
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::PageDown => {
            let next = (cur + 10).min(len.saturating_sub(1));
            if let Some(&st_idx) = indices.get(next) {
                menu.set_selected_stage(st_idx);
                menu.retail_fe.set_selected(page, next);
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.retail_fe.push_page(RetailPageId::QuickRallyWeather);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_qr_weather_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::QuickRallyWeather;
    let cur = menu.retail_fe.selected_for(page).min(2);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 3, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 3, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.quick_rally_weather_choice = Some(match cur {
                0 => rbr_gameplay::QuickWeatherSelection::Nice,
                2 => rbr_gameplay::QuickWeatherSelection::Bad,
                _ => rbr_gameplay::QuickWeatherSelection::Random,
            });
            menu.condition_idx = match cur {
                0 => 0, // `W_NICE`: Good Conditions
                2 => 2, // `W_BAD`: Bad Conditions
                _ => {
                    // `W_RANDOM`: Random Weather across Good / Overcast / Bad (fallback for BTB stages).
                    let nanos = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map_or(0u64, |d| d.subsec_nanos() as u64);
                    ((nanos as usize).wrapping_add(menu.selected_stage).wrapping_add(menu.selected_car)) % 3
                }
            };
            menu.reload_setup_for_selected_car();
            menu.retail_fe.push_page(RetailPageId::QuickRallyCar);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_car_select_key(menu: &mut LauncherMenu, code: KeyCode, is_rbc: bool) -> MenuCommand {
    let page = if is_rbc {
        RetailPageId::RbcCarSelect
    } else {
        RetailPageId::QuickRallyCar
    };
    let indices = filtered_car_indices(menu, menu.retail_fe.car_class_filter);
    let len = indices.len();
    let cur = indices
        .iter()
        .position(|&i| i == menu.selected_car)
        .unwrap_or(0);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, len, -1);
            if let Some(&ci) = indices.get(next) {
                menu.selected_car = ci;
                menu.retail_fe.set_selected(page, next);
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, len, 1);
            if let Some(&ci) = indices.get(next) {
                menu.selected_car = ci;
                menu.retail_fe.set_selected(page, next);
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::PageUp => {
            let next = cur.saturating_sub(10);
            if let Some(&ci) = indices.get(next) {
                menu.selected_car = ci;
                menu.retail_fe.set_selected(page, next);
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::PageDown => {
            let next = (cur + 10).min(len.saturating_sub(1));
            if let Some(&ci) = indices.get(next) {
                menu.selected_car = ci;
                menu.retail_fe.set_selected(page, next);
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::ArrowLeft | KeyCode::KeyQ => {
            menu.retail_fe.car_class_filter =
                wrap_step(menu.retail_fe.car_class_filter, CAR_CLASS_FILTERS.len(), -1);
            sync_car_after_class_change(menu, page);
        }
        KeyCode::ArrowRight | KeyCode::KeyE => {
            menu.retail_fe.car_class_filter =
                wrap_step(menu.retail_fe.car_class_filter, CAR_CLASS_FILTERS.len(), 1);
            sync_car_after_class_change(menu, page);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            let trans_page = RetailPageId::TransmissionSelect {
                target: if is_rbc {
                    TransmissionTarget::Rbc
                } else {
                    TransmissionTarget::QuickRally
                },
            };
            menu.retail_fe
                .set_selected(trans_page, usize::from(menu.gear_settings.auto_gears));
            menu.retail_fe.push_page(trans_page);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn sync_car_after_class_change(menu: &mut LauncherMenu, page: RetailPageId) {
    let indices = filtered_car_indices(menu, menu.retail_fe.car_class_filter);
    if let Some(&first) = indices.first()
        && !indices.contains(&menu.selected_car)
    {
        menu.selected_car = first;
        menu.reload_setup_for_selected_car();
    }
    let pos = indices
        .iter()
        .position(|&i| i == menu.selected_car)
        .unwrap_or(0);
    menu.retail_fe.set_selected(page, pos);
    menu.retail_fe.cursor_slot_anim = pos as f32;
    menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
}

fn handle_transmission_select_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    target: TransmissionTarget,
) -> MenuCommand {
    let page = RetailPageId::TransmissionSelect { target };
    let cur = menu.retail_fe.selected_for(page).min(1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW | KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, 1 - cur);
            menu.retail_fe.pending_sfx.push(if matches!(code, KeyCode::ArrowUp | KeyCode::KeyW) {
                UiSfxKind::CursorUp
            } else {
                UiSfxKind::CursorDown
            });
        }
        KeyCode::Enter | KeyCode::Space => {
            // Retail `FE[11]`/`FE[16]`/School (`RBR!0x005625f0`, `0x005a75c0`, `0x005a29b0`):
            // writes per-stage session transmission (`0x01660814`) WITHOUT overwriting persistent
            // `Options -> Gears -> DEF_GEARS` (`0x01660e9c`) in `controls.ini` / profile (`PT-R1-A6-2`).
            menu.session_auto_gears = Some(cur == 1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match target {
                TransmissionTarget::QuickRally => {
                    menu.retail_fe.push_page(RetailPageId::QuickRallySetup);
                }
                TransmissionTarget::Rbc => {
                    menu.retail_fe.push_page(RetailPageId::RbcSetup);
                }
                TransmissionTarget::School { advanced } => {
                    menu.selected_lesson = if advanced {
                        6.min(menu.school.lessons.len().saturating_sub(1))
                    } else {
                        0
                    };
                    menu.retail_fe
                        .push_page(RetailPageId::RallySchoolLessons { advanced });
                }
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_stage_setup_key(menu: &mut LauncherMenu, code: KeyCode, is_rbc: bool) -> MenuCommand {
    let page = if is_rbc {
        RetailPageId::RbcSetup
    } else {
        RetailPageId::QuickRallySetup
    };
    // Exact retail item counts: `FE[17]` RBC = 3 (`Drive`, `Tune Car`, `Car Damage`);
    // `FE[12]` Quick Rally = 5 (`Drive`, `Tune Car`, `Car Damage`, `Load Pacecar`, `Pacecars`).
    let len = if is_rbc { 3usize } else { 5usize };
    let cur = menu.retail_fe.selected_for(page).min(len - 1);
    let adjust_setting = |menu: &mut LauncherMenu, row: usize, dir: isize| {
        match row {
            2 => {
                menu.quick_rally_damage =
                    wrap_step(menu.quick_rally_damage as usize, 4, dir) as u8;
            }
            4 if !is_rbc => menu.ghost_enabled = !menu.ghost_enabled,
            _ => {}
        }
        menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
    };
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::ArrowLeft | KeyCode::ArrowRight if cur == 2 || (!is_rbc && cur == 4) => {
            adjust_setting(menu, cur, if code == KeyCode::ArrowRight { 1 } else { -1 });
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => {
                    if is_rbc {
                        let sid = RBC_OFFICIAL_STAGE_IDS
                            [menu.retail_fe.rbc_stage_idx.min(RBC_OFFICIAL_STAGE_IDS.len() - 1)];
                        if let Some(pos) = menu
                            .catalog
                            .stages
                            .iter()
                            .position(|s| stage_track_id(s) == Some(sid))
                        {
                            menu.selected_stage = pos;
                        }
                        menu.launch_current_stage_with_mode(
                            ActiveRunMode::RichardBurnsChallenge { stage_id: sid },
                        )
                    } else {
                        menu.launch_current_stage_with_mode(ActiveRunMode::SingleStage)
                    }
                }
                1 => {
                    // `A6-O5-1`: Entering non-School Quick Rally / RBC Garage clears any stale
                    // `RallySchool` run mode so setup editing is never falsely locked out.
                    if matches!(menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                        menu.active_run_mode = ActiveRunMode::SingleStage;
                    }
                    menu.reload_setup_for_selected_car();
                    menu.retail_fe.garage_dirty = false;
                    menu.retail_fe.push_page(RetailPageId::GarageHub);
                    MenuCommand::None
                }
                2 => {
                    adjust_setting(menu, 2, 1);
                    MenuCommand::None
                }
                3 if !is_rbc => {
                    menu.refresh_replay_browser();
                    menu.retail_fe.set_selected(RetailPageId::LoadPacecar, 0);
                    menu.retail_fe.push_page(RetailPageId::LoadPacecar);
                    MenuCommand::None
                }
                4 if !is_rbc => {
                    adjust_setting(menu, 4, 1);
                    MenuCommand::None
                }
                _ => MenuCommand::None,
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ => MenuCommand::None,
    }
}

fn handle_rbc_welcome_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::RbcWelcome;
    let cur = menu.retail_fe.selected_for(page).min(1);
    match code {
        KeyCode::ArrowUp | KeyCode::ArrowDown | KeyCode::KeyW | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, 1 - cur);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            if cur == 0 {
                menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                let sid = RBC_OFFICIAL_STAGE_IDS[menu.retail_fe.rbc_stage_idx];
                if let Some(pos) = menu.catalog.stages.iter().position(|s| stage_track_id(s) == Some(sid))
                {
                    menu.selected_stage = pos;
                }
                menu.retail_fe.push_page(RetailPageId::RbcStageSelect);
            } else {
                menu.retail_fe.pop_page();
                menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_rbc_stage_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let len = RBC_OFFICIAL_STAGE_IDS.len();
    let cur = menu.retail_fe.rbc_stage_idx.min(len - 1);
    let page = RetailPageId::RbcStageSelect;
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, len, -1);
            menu.retail_fe.rbc_stage_idx = next;
            menu.retail_fe.set_selected(page, next);
            if let Some(pos) = menu
                .catalog
                .stages
                .iter()
                .position(|s| stage_track_id(s) == Some(RBC_OFFICIAL_STAGE_IDS[next]))
            {
                menu.selected_stage = pos;
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, len, 1);
            menu.retail_fe.rbc_stage_idx = next;
            menu.retail_fe.set_selected(page, next);
            if let Some(pos) = menu
                .catalog
                .stages
                .iter()
                .position(|s| stage_track_id(s) == Some(RBC_OFFICIAL_STAGE_IDS[next]))
            {
                menu.selected_stage = pos;
                menu.reload_setup_for_selected_car();
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.retail_fe.push_page(RetailPageId::RbcCarSelect);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_driver_profile_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::DriverProfileHub;
    let cur = menu.retail_fe.selected_for(page).min(3);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 4, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 4, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => menu.retail_fe.push_page(RetailPageId::ProfileBrowser),
                1 => {
                    menu.save_active_profile();
                    let _ = menu.persist_controls_ini();
                    menu.status_message = Some(format!(
                        "SAVED PROFILE: {}",
                        menu.active_profile_name().to_uppercase()
                    ));
                }
                2 => {
                    menu.refresh_replay_browser();
                    menu.retail_fe.push_page(RetailPageId::LoadReplay);
                }
                _ => {
                    // Retail `FE[81]` 4th item `CONTINUE` returns to Main Menu (`0x005631f0`).
                    menu.retail_fe.pop_page();
                }
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_profile_browser_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::ProfileBrowser;
    let len = menu.profiles.len() + 1;
    let cur = menu.retail_fe.selected_for(page).min(len.saturating_sub(1));
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            if cur < menu.profiles.len() {
                select_profile_by_index(menu, cur);
                menu.retail_fe.pop_page();
            } else {
                menu.retail_fe.osk = Some(RetailOskState {
                    target: RetailOskTarget::NewProfile,
                    title: "CREATE NEW PROFILE".to_string(),
                    input_text: String::new(),
                    max_len: 16,
                    selected_key: 0,
                    hovered_key: None,
                    lowercase: false,
                });
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_main_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsMain;
    // Exact 7 retail `FE[110]` items (`0x005936f0`):
    // 0=Screen, 1=Audio, 2=Controls, 3=Pacenotes, 4=Gears, 5=Default Settings, 6=Plugins.
    let cur = menu.retail_fe.selected_for(page).min(6);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 7, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 7, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => menu.retail_fe.push_page(RetailPageId::OptionsScreen),
                1 => menu.retail_fe.push_page(RetailPageId::OptionsAudio),
                2 => menu.retail_fe.push_page(RetailPageId::OptionsControlsHub),
                3 => menu.retail_fe.push_page(RetailPageId::OptionsPacenotes),
                4 => menu.retail_fe.push_page(RetailPageId::OptionsGears),
                5 => {
                    menu.retail_fe.modal = Some(RetailModalState {
                        action: RetailModalAction::ConfirmResetDefaults,
                        title: menu.tr_ui("DEF_SETT", "DEFAULT SETTINGS"),
                        body_lines: vec!["RESTORE DEFAULT AUDIO, GEAR, AND FFB SETTINGS?".to_string()],
                        buttons: vec![menu.tr_ui("YES", "YES"), menu.tr_ui("NO", "NO")],
                        selected_btn: 1,
                        hovered_btn: None,
                        icon_sprite: Some(menu_sprites::ICON_WARNING),
                    });
                }
                _ => menu.retail_fe.push_page(RetailPageId::PluginsList),
            }
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ => MenuCommand::None,
    }
}

fn handle_service_park_tyres_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::ServiceParkTyres;
    let len = RETAIL_TYRE_COMPOUND_LABELS.len();
    let cur = menu.retail_fe.selected_for(page).min(len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.setup_doc.tyre_compound_idx = cur as u8;
            menu.retail_fe.selected_tyre_compound = Some(cur);
            menu.retail_fe.selected_tyre_rally_idx =
                menu.active_campaign.as_ref().map(|c| c.rally_index);
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.status_message = Some(format!(
                "FITTED TYRES: {}",
                RETAIL_TYRE_COMPOUND_LABELS[cur].0
            ));
            menu.retail_fe.pop_page();
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_multiplayer_setup_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::MultiplayerHub;
    let count = menu.hotseat_draft.player_count.clamp(2, 4);
    // Rows: 0=Start, 1=Players, 2..2+count=P1..PN, 2+count=Stage, 3+count=Weather
    let stage_row = 2 + count;
    let weather_row = 3 + count;
    let total_len = 4 + count;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    let cycle_player_car = |menu: &mut LauncherMenu, slot: usize, dir: isize| {
        let n_cars = menu.catalog.cars.len();
        if n_cars == 0 {
            return;
        }
        let step = if dir >= 0 { 1 } else { n_cars - 1 };
        let cur_ci = menu.hotseat_draft.car_indices[slot] % n_cars;
        for off in 1..=n_cars {
            let cand = (cur_ci + off * step) % n_cars;
            if menu.hotseat_draft.can_assign_car(slot, cand)
                && menu.hotseat_draft.assign_car(slot, cand)
            {
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
                break;
            }
        }
    };
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::ArrowLeft | KeyCode::ArrowRight | KeyCode::KeyA | KeyCode::KeyD => {
            let dir = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                1isize
            } else {
                -1isize
            };
            if cur == 1 {
                let next_cnt = if dir > 0 {
                    if count >= 4 { 2 } else { count + 1 }
                } else if count <= 2 {
                    4
                } else {
                    count - 1
                };
                menu.hotseat_draft.set_player_count(next_cnt);
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            } else if cur >= 2 && cur < stage_row {
                cycle_player_car(menu, cur - 2, dir);
            } else if cur == stage_row && !menu.catalog.stages.is_empty() {
                let next = wrap_step(menu.selected_stage, menu.catalog.stages.len(), dir);
                menu.set_selected_stage(next);
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            } else if cur == weather_row {
                let cur_idx = match menu.hotseat_weather_choice {
                    rbr_gameplay::QuickWeatherSelection::Nice => 0,
                    rbr_gameplay::QuickWeatherSelection::Random => 1,
                    rbr_gameplay::QuickWeatherSelection::Bad => 2,
                };
                let next_idx = wrap_step(cur_idx, 3, dir);
                menu.hotseat_weather_choice = match next_idx {
                    0 => rbr_gameplay::QuickWeatherSelection::Nice,
                    2 => rbr_gameplay::QuickWeatherSelection::Bad,
                    _ => rbr_gameplay::QuickWeatherSelection::Random,
                };
                menu.condition_idx = next_idx;
                menu.reload_setup_for_selected_car();
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            }
        }
        KeyCode::Enter | KeyCode::Space => {
            if cur == 0 {
                if menu.launch_retail_hotseat_session() {
                    menu.retail_fe.set_selected(page, 0);
                    menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                }
            } else if cur == 1 {
                let next_cnt = if count >= 4 { 2 } else { count + 1 };
                menu.hotseat_draft.set_player_count(next_cnt);
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            } else if cur >= 2 && cur < stage_row {
                let slot = cur - 2;
                let current_name = menu
                    .hotseat_draft
                    .player_names
                    .get(slot)
                    .cloned()
                    .unwrap_or_else(|| format!("PLAYER {}", slot + 1));
                menu.retail_fe.osk = Some(RetailOskState {
                    target: RetailOskTarget::HotseatPlayerName(slot),
                    title: format!("HOTSEAT PLAYER {} NAME", slot + 1),
                    input_text: current_name,
                    max_len: rbr_gameplay::HOTSEAT_NAME_MAX_CHARS,
                    selected_key: 0,
                    hovered_key: None,
                    lowercase: false,
                });
                menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            } else if cur == stage_row && !menu.catalog.stages.is_empty() {
                let next = wrap_step(menu.selected_stage, menu.catalog.stages.len(), 1);
                menu.set_selected_stage(next);
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            } else if cur == weather_row {
                let cur_idx = match menu.hotseat_weather_choice {
                    rbr_gameplay::QuickWeatherSelection::Nice => 0,
                    rbr_gameplay::QuickWeatherSelection::Random => 1,
                    rbr_gameplay::QuickWeatherSelection::Bad => 2,
                };
                let next_idx = wrap_step(cur_idx, 3, 1);
                menu.hotseat_weather_choice = match next_idx {
                    0 => rbr_gameplay::QuickWeatherSelection::Nice,
                    2 => rbr_gameplay::QuickWeatherSelection::Bad,
                    _ => rbr_gameplay::QuickWeatherSelection::Random,
                };
                menu.condition_idx = next_idx;
                menu.reload_setup_for_selected_car();
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_screen_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsScreen;
    // Exact 4 retail + NGP `FE[111]` rows: `0=DIGIDASH`, `1=DIGIDASH_SZ`, `2=CHKP_TIMES`, `3=LANGUAGE`.
    let total_len = 4usize;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::Space if cur == 3 => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            if let Some(pos) = LocaleCode::ALL.iter().position(|&c| c == menu.locale_code) {
                menu.retail_fe.set_selected(RetailPageId::OptionsLanguage, pos);
            }
            menu.retail_fe.push_page(RetailPageId::OptionsLanguage);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) && cur < 3 => {
            match cur {
                0 => menu.hud_config.show_dash = !menu.hud_config.show_dash,
                1 => menu.hud_config.digidash_full = !menu.hud_config.digidash_full,
                2 => menu.hud_config.show_checkpoint_times = !menu.hud_config.show_checkpoint_times,
                _ => {}
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

#[inline]
fn is_retail_options_value_edit_key(code: KeyCode) -> bool {
    matches!(
        code,
        KeyCode::ArrowLeft
            | KeyCode::ArrowRight
            | KeyCode::KeyA
            | KeyCode::KeyD
            | KeyCode::Enter
            | KeyCode::Space
    )
}

fn handle_options_audio_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    can_resume: bool,
) -> MenuCommand {
    let page = RetailPageId::OptionsAudio;
    let total_len = 7usize;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, total_len, -1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_audio_hud_row = next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, total_len, 1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_audio_hud_row = next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::PageUp => {
            let next = cur.saturating_sub(4);
            menu.retail_fe.set_selected(page, next);
            menu.selected_audio_hud_row = next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::PageDown => {
            let next = (cur + 4).min(total_len - 1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_audio_hud_row = next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ => {
            if !is_retail_options_value_edit_key(code) {
                return MenuCommand::None;
            }
            menu.active_tab = MenuTab::Controls;
            menu.controls_sub_page = ControlsSubPage::AudioAndHud;
            menu.selected_audio_hud_row = cur;
            menu.handle_key_legacy_direct(code, can_resume)
        }
    }
}

fn handle_options_pacenotes_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsPacenotes;
    // Exact 9 retail `FE[124]` rows (`0x005961f0`):
    // 0=PACENOTES, 1=DISTANCE, 2=DIST_CNTDWN, 3=IG_CLOCK, 4=CHKP_TIMES,
    // 5=AID_MARKER, 6=PN_STACK, 7=CALLOUTD, 8=LANGUAGE.
    let total_len = 9usize;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::PageUp => {
            menu.retail_fe.set_selected(page, cur.saturating_sub(4));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::PageDown => {
            menu.retail_fe.set_selected(page, (cur + 4).min(total_len - 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::Space if cur == 8 => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            if let Some(pos) = LocaleCode::ALL
                .iter()
                .position(|&c| c == menu.speech_locale_code)
            {
                menu.retail_fe
                    .set_selected(RetailPageId::OptionsPacenoteLanguage, pos);
            }
            menu.retail_fe.push_page(RetailPageId::OptionsPacenoteLanguage);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) && cur < 8 => {
            let dir: i32 = if matches!(code, KeyCode::ArrowLeft | KeyCode::KeyA) {
                -1
            } else {
                1
            };
            match cur {
                0 => menu.hud_config.show_pacenotes = !menu.hud_config.show_pacenotes,
                1 => menu.hud_config.show_pacenote_distance = !menu.hud_config.show_pacenote_distance,
                2 => {
                    menu.hud_config.show_pacenote_countdown =
                        !menu.hud_config.show_pacenote_countdown;
                }
                3 => menu.hud_config.show_timer = !menu.hud_config.show_timer,
                4 => {
                    menu.hud_config.show_checkpoint_times = !menu.hud_config.show_checkpoint_times;
                }
                5 => menu.hud_config.show_3d_pacenotes = !menu.hud_config.show_3d_pacenotes,
                6 => {
                    let next = (i32::from(menu.hud_config.pacenote_stack_count) + dir).clamp(0, 4);
                    menu.hud_config.pacenote_stack_count = next as u8;
                }
                7 => {
                    menu.pacenote_lead_s = (menu.pacenote_lead_s + dir as f32 * 0.5).clamp(0.05, 8.0);
                    menu.save_active_profile();
                }
                _ => {}
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

fn handle_options_gears_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsGears;
    // Exact 4 retail `FE[127]` rows (`0x00595220`):
    // 0=DEF_GEARS, 1=CS_NEUTRALLOCK, 2=GEAR_PROT, 3=CLUTCH_HLP.
    let total_len = 4usize;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::PageUp => {
            menu.retail_fe.set_selected(page, 0);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::PageDown => {
            menu.retail_fe.set_selected(page, total_len - 1);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) => {
            match cur {
                0 => {
                    menu.gear_settings.auto_gears = !menu.gear_settings.auto_gears;
                    menu.session_auto_gears = None;
                }
                1 => menu.gear_settings.neutral_lock = !menu.gear_settings.neutral_lock,
                2 => menu.gear_settings.gear_protection = !menu.gear_settings.gear_protection,
                3 => menu.gear_settings.clutch_help = !menu.gear_settings.clutch_help,
                _ => {}
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.save_active_profile();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

fn handle_load_pacecar_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::LoadPacecar;
    let matching = menu.pacecar_indices_for_selected_stage();
    let len = matching.len();
    let cur = menu.retail_fe.selected_for(page).min(len.saturating_sub(1));
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW if len > 0 => {
            let next = wrap_step(cur, len, -1);
            menu.retail_fe.set_selected(page, next);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS if len > 0 => {
            let next = wrap_step(cur, len, 1);
            menu.retail_fe.set_selected(page, next);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::PageUp if len > 0 => {
            let next = cur.saturating_sub(8);
            menu.retail_fe.set_selected(page, next);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::PageDown if len > 0 => {
            let next = (cur + 8).min(len - 1);
            menu.retail_fe.set_selected(page, next);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            if let Some(&ri) = matching.get(cur)
                && menu.select_replay_index_as_pacecar(ri)
            {
                menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                menu.retail_fe.pop_page();
            } else {
                menu.status_message = Some("NO PACECARS AVAILABLE FOR THIS STAGE".to_string());
                menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_language_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    is_pacenote_speech: bool,
) -> MenuCommand {
    let page = if is_pacenote_speech {
        RetailPageId::OptionsPacenoteLanguage
    } else {
        RetailPageId::OptionsLanguage
    };
    let len = LocaleCode::ALL.len();
    let cur = menu.retail_fe.selected_for(page).min(len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            let lc = LocaleCode::ALL[cur];
            // `A6-O7-8`: Retail `FE[1]` / `NGP!0x10022d80` mutates UI `bstrings` (`0x00496b90`) only;
            // `FE[124]` Pacenotes `LANGUAGE` (`0x005968a0`) mutates co-driver speech `[0x01660e30]` only.
            if is_pacenote_speech {
                menu.set_speech_locale(lc);
            } else {
                menu.set_locale(lc);
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.retail_fe.pop_page();
            return menu.apply_controls_cmd();
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_controls_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsControlsHub;
    // Exact 3 retail `FE[114]` items (`0x00593a50`):
    // 0=`FILT_SETT`, 1=`CONT_CONFIG`, 2=`FRCFEEDBK`.
    let cur = menu.retail_fe.selected_for(page).min(2);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 3, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 3, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => menu.retail_fe.push_page(RetailPageId::OptionsFilterHub),
                1 => menu.retail_fe.push_page(RetailPageId::OptionsKeyBindings),
                _ => menu.retail_fe.push_page(RetailPageId::OptionsForceFeedback),
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_filter_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::OptionsFilterHub;
    let cur = menu.retail_fe.selected_for(page).min(4);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 5, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 5, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            let channel = match cur {
                0 => FilterChannel::Steer,
                1 => FilterChannel::Throttle,
                2 => FilterChannel::Footbrake,
                3 => FilterChannel::Handbrake,
                _ => FilterChannel::Clutch,
            };
            menu.retail_fe
                .push_page(RetailPageId::OptionsFilterEditor { channel });
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_options_filter_editor_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    channel: FilterChannel,
) -> MenuCommand {
    let page = RetailPageId::OptionsFilterEditor { channel };
    let total_len = if channel == FilterChannel::Steer { 6 } else { 4 };
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) => {
            let dir: f32 = if matches!(code, KeyCode::ArrowLeft | KeyCode::KeyA) {
                -1.0
            } else {
                1.0
            };
            match channel {
                FilterChannel::Steer => match cur {
                    0 => {
                        let next = ((menu.input_filter.steer_axis.curve_c2 * 50.0).round() + dir)
                            .clamp(0.0, 50.0)
                            / 50.0;
                        menu.input_filter.steer_axis.set_curve_coeff(1, next);
                        menu.input_filter.steer_axis.active = true;
                        menu.input_filter.steer_axis.parabolic = menu.input_filter.steer_axis.curve_c2
                            > 0.0
                            || menu.input_filter.steer_axis.curve_c3 > 0.0;
                    }
                    1 => {
                        let next = ((menu.input_filter.steer_axis.curve_c3 * 50.0).round() + dir)
                            .clamp(0.0, 50.0)
                            / 50.0;
                        menu.input_filter.steer_axis.set_curve_coeff(2, next);
                        menu.input_filter.steer_axis.active = true;
                        menu.input_filter.steer_axis.parabolic = menu.input_filter.steer_axis.curve_c2
                            > 0.0
                            || menu.input_filter.steer_axis.curve_c3 > 0.0;
                    }
                    2 => {
                        menu.input_filter.steer_axis.max_speed_fade =
                            ((menu.input_filter.steer_axis.max_speed_fade * 50.0).round() + dir)
                                .clamp(0.0, 50.0)
                                / 50.0;
                        menu.input_filter.steer_axis.active = true;
                    }
                    3 => {
                        menu.input_filter.steer_axis.max_speed_fade_speed =
                            (menu.input_filter.steer_axis.max_speed_fade_speed.round() + dir)
                                .clamp(0.0, 55.5556);
                        menu.input_filter.steer_axis.active = true;
                    }
                    4 => {
                        menu.input_filter.steer_digital.rise_rate =
                            ((menu.input_filter.steer_digital.rise_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                    _ => {
                        menu.input_filter.steer_digital.fall_rate =
                            ((menu.input_filter.steer_digital.fall_rate * 5.0).round() + dir)
                                .clamp(10.0, 50.0)
                                / 5.0;
                    }
                },
                FilterChannel::Throttle
                | FilterChannel::Footbrake
                | FilterChannel::Handbrake
                | FilterChannel::Clutch => {
                    let ch = match channel {
                        FilterChannel::Throttle => &mut menu.input_filter.throttle_axis,
                        FilterChannel::Footbrake => &mut menu.input_filter.footbrake_axis,
                        FilterChannel::Handbrake => &mut menu.input_filter.handbrake_axis,
                        FilterChannel::Clutch => &mut menu.input_filter.clutch_axis,
                        FilterChannel::Steer => unreachable!(),
                    };
                    match cur {
                        0 => {
                            let next = ((ch.curve_c2 * 50.0).round() + dir).clamp(0.0, 50.0) / 50.0;
                            ch.set_curve_coeff(1, next);
                            ch.active = true;
                            ch.parabolic = ch.curve_c2 > 0.0 || ch.curve_c3 > 0.0;
                        }
                        1 => {
                            let next = ((ch.curve_c3 * 50.0).round() + dir).clamp(0.0, 50.0) / 50.0;
                            ch.set_curve_coeff(2, next);
                            ch.active = true;
                            ch.parabolic = ch.curve_c2 > 0.0 || ch.curve_c3 > 0.0;
                        }
                        2 => {
                            ch.rise_rate =
                                ((ch.rise_rate * 5.0).round() + dir).clamp(10.0, 50.0) / 5.0;
                        }
                        _ => {
                            ch.fall_rate =
                                ((ch.fall_rate * 5.0).round() + dir).clamp(10.0, 50.0) / 5.0;
                        }
                    }
                }
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

fn handle_options_keybindings_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    _can_resume: bool,
) -> MenuCommand {
    let page = RetailPageId::OptionsKeyBindings;
    let total_len = rbr_formats::profile::BindAction::ALL.len();
    let cur = menu.retail_fe.selected_for(page).min(total_len.saturating_sub(1));
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            let next = wrap_step(cur, total_len, -1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            let next = wrap_step(cur, total_len, 1);
            menu.retail_fe.set_selected(page, next);
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::PageUp => {
            let next = cur.saturating_sub(6);
            menu.retail_fe.set_selected(page, next);
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::PageDown => {
            let next = (cur + 6).min(total_len.saturating_sub(1));
            menu.retail_fe.set_selected(page, next);
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + next;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Enter | KeyCode::Space => {
            let act = rbr_formats::profile::BindAction::ALL[cur];
            menu.awaiting_rebind = Some(act);
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + cur;
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.status_message = Some(format!(
                "PRESS KEY FOR {} (ESC TO CANCEL)",
                menu.tr_bind_action(act)
            ));
            MenuCommand::None
        }
        KeyCode::Delete | KeyCode::Backspace if code == KeyCode::Delete => {
            let act = rbr_formats::profile::BindAction::ALL[cur];
            menu.bindings.set(act, "");
            let _ = menu.bindings.save_ini(&menu.saves_dir.join("keybindings.ini"));
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            menu.apply_controls_cmd()
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ => MenuCommand::None,
    }
}

fn handle_options_force_feedback_key(
    menu: &mut LauncherMenu,
    code: KeyCode,
    can_resume: bool,
) -> MenuCommand {
    let page = RetailPageId::OptionsForceFeedback;
    // Exact 5 retail `FE[120]` rows (`0x00595c60`):
    // 0=FRCFEEDBK, 1=STRENGTH, 2=DIRECTION, 3=FF_AUTOCENTER, 4=FF_TEST.
    let total_len = 5usize;
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) => {
            let dir: f32 = if matches!(code, KeyCode::ArrowLeft | KeyCode::KeyA) {
                -1.0
            } else {
                1.0
            };
            match cur {
                0 => menu.ffb_settings.enabled = !menu.ffb_settings.enabled,
                1 => {
                    let steps = (menu.ffb_settings.gain / 0.05).round() + dir;
                    menu.ffb_settings.gain = steps.clamp(0.0, 20.0) * 0.05;
                }
                2 => menu.ffb_settings.invert = !menu.ffb_settings.invert,
                3 => menu.ffb_settings.autocenter = !menu.ffb_settings.autocenter,
                4 => {
                    if matches!(code, KeyCode::Enter | KeyCode::Space) {
                        if can_resume {
                            menu.status_message = Some(
                                "FF TEST IS MAIN-MENU ONLY (EXIT STAGE TO TEST WHEEL)".to_string(),
                            );
                            return MenuCommand::None;
                        }
                        menu.pending_ffb_test = true;
                        menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
                        return menu.apply_controls_cmd();
                    }
                    return MenuCommand::None;
                }
                _ => return MenuCommand::None,
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

fn handle_pacenote_plugin_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::PluginHost { plugin_idx: 2 };
    let total_len = 3usize; // 0=Voice Pack, 1=Callout Style, 2=Callout Lead
    let cur = menu.retail_fe.selected_for(page).min(total_len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            MenuCommand::None
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, total_len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            MenuCommand::None
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_retail_options_value_edit_key(code) => {
            let dir: isize = if matches!(code, KeyCode::ArrowLeft | KeyCode::KeyA) {
                -1
            } else {
                1
            };
            match cur {
                0 if !menu.voice_packs.is_empty() => {
                    menu.selected_voice_pack =
                        wrap_step(menu.selected_voice_pack, menu.voice_packs.len(), dir);
                    menu.save_active_profile();
                }
                1 if !menu.pacenote_styles.is_empty() => {
                    menu.selected_style =
                        wrap_step(menu.selected_style, menu.pacenote_styles.len(), dir);
                    menu.save_active_profile();
                }
                2 => {
                    menu.pacenote_lead_s =
                        (menu.pacenote_lead_s + dir as f32 * 0.5).clamp(0.05, 8.0);
                    menu.save_active_profile();
                }
                _ => {}
            }
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            let _ = menu.persist_controls_ini();
            menu.apply_controls_cmd()
        }
        _ => MenuCommand::None,
    }
}

fn handle_plugins_list_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::PluginsList;
    let cur = menu.retail_fe.selected_for(page).min(5);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 6, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 6, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            if cur == 0 {
                // `RBR_RX` -> snap `selected_stage` into RSF/BTB category 6 (`PT-R1-A6-1`) so
                // preview and Enter launch always target the highlighted BTB stage, not a stale classic stage!
                let stages = filtered_stage_indices(menu, 6);
                if let Some(&first) = stages.first()
                    && !stages.contains(&menu.selected_stage)
                {
                    menu.set_selected_stage(first);
                }
                menu.retail_fe
                    .push_page(RetailPageId::QuickRallyStage { category_idx: 6 });
            } else {
                menu.retail_fe
                    .push_page(RetailPageId::PluginHost { plugin_idx: cur });
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_garage_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::GarageHub;
    // Exact 9 retail `FE[89]` items (`0x00558c60`):
    // 0=Differential, 1=Suspension, 2=Tyres, 3=Brakes, 4=Gears,
    // 5=Load Settings, 6=Save Settings, 7=Default Settings, 8=Symmetrical Editing.
    let len = 9usize;
    let cur = menu.retail_fe.selected_for(page).min(len - 1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, len, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::ArrowLeft | KeyCode::ArrowRight if cur == 8 => {
            menu.setup_symmetry = !menu.setup_symmetry;
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => menu.retail_fe.push_page(RetailPageId::GarageDifferentialHub),
                1 => menu.retail_fe.push_page(RetailPageId::GarageSuspensionHub),
                2 => {
                    menu.garage_sub_page = GarageSubPage::BrakesTyresGears;
                    menu.selected_setup_row = 2; // TYRE PRESSURE LF (`menu.rs:11323`, `PT-R1-A6-4`)
                    menu.retail_fe.push_page(RetailPageId::GarageEditor);
                }
                3 => {
                    menu.garage_sub_page = GarageSubPage::BrakesTyresGears;
                    menu.selected_setup_row = 0; // Brake balance / pressure
                    menu.retail_fe.push_page(RetailPageId::GarageEditor);
                }
                4 => {
                    menu.garage_sub_page = GarageSubPage::BrakesTyresGears;
                    menu.selected_setup_row = 6; // DROP GEAR (`menu.rs:11356`, `PT-R1-A6-4`)
                    menu.retail_fe.push_page(RetailPageId::GarageEditor);
                }
                5 => {
                    return menu.load_current_garage_setup();
                }
                6 => {
                    if menu.save_current_garage_setup() {
                        menu.retail_fe.garage_dirty = false;
                    }
                }
                7 => {
                    // `A6-O5-4`: clear `setup_car_key` so `DEFAULT SETTINGS` actually reloads stock `.lsp`!
                    menu.setup_car_key.clear();
                    menu.reload_setup_for_selected_car();
                    menu.retail_fe.garage_dirty = false;
                    menu.status_message = Some("CAR SETUP RESET TO DEFAULT".to_string());
                }
                _ => {
                    menu.setup_symmetry = !menu.setup_symmetry;
                }
            }
        }
        KeyCode::Escape | KeyCode::Backspace => {
            if menu.retail_fe.garage_dirty {
                menu.retail_fe.modal = Some(RetailModalState {
                    action: RetailModalAction::ConfirmUnsavedGarage,
                    title: menu.tr_ui("CAR_TUNE", "UNSAVED SETUP"),
                    body_lines: vec!["CAR SETUP HAS UNSAVED CHANGES.".to_string()],
                    buttons: vec![
                        "SAVE & EXIT".to_string(),
                        "DISCARD".to_string(),
                        menu.tr_ui("CANCEL", "CANCEL"),
                    ],
                    selected_btn: 0,
                    hovered_btn: None,
                    icon_sprite: Some(menu_sprites::ICON_WARNING),
                });
            } else {
                menu.retail_fe.pop_page();
                menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            }
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_garage_diff_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::GarageDifferentialHub;
    let cur = menu.retail_fe.selected_for(page).min(1);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW | KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, 1 - cur);
            menu.retail_fe.pending_sfx.push(if matches!(code, KeyCode::ArrowUp | KeyCode::KeyW) {
                UiSfxKind::CursorUp
            } else {
                UiSfxKind::CursorDown
            });
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            menu.garage_sub_page = if cur == 0 {
                GarageSubPage::DiffTorque
            } else {
                GarageSubPage::DiffMaps
            };
            menu.selected_setup_row = 0;
            menu.retail_fe.push_page(RetailPageId::GarageEditor);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_garage_susp_hub_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    let page = RetailPageId::GarageSuspensionHub;
    // Exact 5 retail Suspension items (`0x00556f70`): Dampers, Springs, Geometry F, Geometry R, Rollbars.
    let cur = menu.retail_fe.selected_for(page).min(4);
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 5, -1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
        }
        KeyCode::ArrowDown | KeyCode::KeyS => {
            menu.retail_fe.set_selected(page, wrap_step(cur, 5, 1));
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
        }
        KeyCode::Enter | KeyCode::Space => {
            menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
            match cur {
                0 => {
                    menu.garage_sub_page = GarageSubPage::Dampers;
                    menu.selected_setup_row = 0;
                }
                1 => {
                    menu.garage_sub_page = GarageSubPage::Springs;
                    menu.selected_setup_row = 0;
                }
                2 => {
                    menu.garage_sub_page = GarageSubPage::Geometry;
                    menu.selected_setup_row = 0;
                }
                3 => {
                    menu.garage_sub_page = GarageSubPage::Geometry;
                    menu.selected_setup_row = 4; // REAR STEERING ROD (`menu.rs:10963`, `PT-R1-A6-4`)
                }
                _ => {
                    menu.garage_sub_page = GarageSubPage::Springs;
                    menu.selected_setup_row = 9; // Anti-roll bars
                }
            }
            menu.retail_fe.push_page(RetailPageId::GarageEditor);
        }
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        _ => {}
    }
    MenuCommand::None
}

fn handle_credits_page_key(menu: &mut LauncherMenu, code: KeyCode) -> MenuCommand {
    match code {
        KeyCode::Escape | KeyCode::Backspace => {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
            MenuCommand::None
        }
        _ if is_blocked_legacy_tab_key(code) => MenuCommand::None,
        _ => menu.handle_key_legacy_direct(code, false),
    }
}

fn handle_delegated_domain_key(
    menu: &mut LauncherMenu,
    page: RetailPageId,
    code: KeyCode,
    can_resume: bool,
) -> MenuCommand {
    if matches!(code, KeyCode::Escape | KeyCode::Backspace) {
        // Retail `FE[80]` (`ServiceParkRepair`, `A6-O3-10`): `arg4 = -1` (no parent page);
        // ignore Escape/Back while a Service Park session is active so the player must
        // explicitly confirm or let the Service Park timer finish.
        if page == RetailPageId::ServiceParkRepair && menu.in_service_park() {
            return MenuCommand::None;
        }
        menu.retail_fe.pop_page();
        menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        return MenuCommand::None;
    }
    if page == (RetailPageId::PluginHost { plugin_idx: 5 }) {
        if matches!(code, KeyCode::Enter | KeyCode::Space) {
            menu.retail_fe.pop_page();
            menu.retail_fe.pending_sfx.push(UiSfxKind::Back);
        }
        return MenuCommand::None;
    }
    // Block legacy 6-tab hotkeys (`Digit1..6`, `BracketLeft/Right`, `Tab`) from leaking on retail pages (`T4A-V-10`),
    // and block legacy `Q`/`E` Rally/Trophy sub-page flip on both `RallySeasonHub` and `TrophyRoom` (`R1-A6-9`, `A6-O2-2`).
    if is_blocked_legacy_tab_key(code)
        || (page == RetailPageId::RallySeasonHub && matches!(code, KeyCode::KeyQ | KeyCode::KeyE))
    {
        return MenuCommand::None;
    }
    if page == RetailPageId::RallySeasonHub
        && code == KeyCode::KeyN
        && menu.active_campaign.is_some()
    {
        menu.retail_fe.modal = Some(RetailModalState {
            action: RetailModalAction::ConfirmAbandonSeason,
            title: menu.tr_ui("RALLY_SEASON", "ABANDON SEASON"),
            body_lines: vec!["ABANDON ACTIVE CHAMPIONSHIP SEASON?".to_string()],
            buttons: vec![menu.tr_ui("YES", "YES"), menu.tr_ui("NO", "NO")],
            selected_btn: 1,
            hovered_btn: None,
            icon_sprite: Some(menu_sprites::ICON_WARNING),
        });
        menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
        return MenuCommand::None;
    }
    if page == RetailPageId::ServiceParkRepair && code == KeyCode::KeyT {
        let cur_rally = menu.active_campaign.as_ref().map(|c| c.rally_index);
        let init_tyre = menu
            .retail_fe
            .active_tyre_compound_for_rally(cur_rally)
            .unwrap_or(menu.setup_doc.tyre_compound_idx as usize)
            .min(6);
        menu.retail_fe
            .set_selected(RetailPageId::ServiceParkTyres, init_tyre);
        menu.retail_fe.push_page(RetailPageId::ServiceParkTyres);
        menu.retail_fe.pending_sfx.push(UiSfxKind::Confirm);
        return MenuCommand::None;
    }
    let cmd = menu.handle_key_legacy_direct(code, can_resume);
    // Keep retail cursor synced with the authoritative delegated domain cursor (`T4A-V-6`).
    let sel = current_selected_index_for_page(menu, page);
    menu.retail_fe.set_selected(page, sel);
    cmd
}

/// Mouse hover handling for the active retail `CFrontEndDaemon` screen.
pub fn handle_retail_mouse_move(
    menu: &mut LauncherMenu,
    viewport: (u32, u32),
    mx: f32,
    my: f32,
    generic: Option<&rbr_render::GenericHudAtlas>,
) -> bool {
    let view = build_retail_frontend_view(menu, None);
    let hit = retail_menu_hit_test(viewport, (mx, my), &view, generic);
    let mut changed = false;
    let mut next_item = None;
    let mut next_sub = None;
    let mut next_modal = None;
    let mut next_osk = None;
    match hit {
        RetailMenuHit::Item(i) | RetailMenuHit::Slider(i, _) => next_item = Some(i),
        RetailMenuHit::SubTab(i) => next_sub = Some(i),
        RetailMenuHit::ModalButton(i) => next_modal = Some(i),
        RetailMenuHit::OskKey(i) => next_osk = Some(i),
        _ => {}
    }
    if menu.retail_fe.hovered_item != next_item {
        menu.retail_fe.hovered_item = next_item;
        changed = true;
    }
    if menu.retail_fe.hovered_sub_tab != next_sub {
        menu.retail_fe.hovered_sub_tab = next_sub;
        changed = true;
    }
    if let Some(m) = menu.retail_fe.modal.as_mut()
        && m.hovered_btn != next_modal
    {
        m.hovered_btn = next_modal;
        changed = true;
    }
    if let Some(o) = menu.retail_fe.osk.as_mut()
        && o.hovered_key != next_osk
    {
        o.hovered_key = next_osk;
        changed = true;
    }
    changed
}

/// Mouse click handling for the active retail `CFrontEndDaemon` screen (1:1 hit-tested against
/// `draw_retail_frontend`, preserving both hover-select and click-activate convenience).
pub fn handle_retail_mouse_click(
    menu: &mut LauncherMenu,
    viewport: (u32, u32),
    mx: f32,
    my: f32,
    can_resume: bool,
    generic: Option<&rbr_render::GenericHudAtlas>,
) -> (MenuCommand, bool) {
    let view = build_retail_frontend_view(menu, None);
    let hit = retail_menu_hit_test(viewport, (mx, my), &view, generic);
    dispatch_retail_menu_hit(menu, &view, hit, can_resume)
}

fn dispatch_retail_menu_hit(
    menu: &mut LauncherMenu,
    view: &RetailFrontendView,
    hit: RetailMenuHit,
    can_resume: bool,
) -> (MenuCommand, bool) {
    match hit {
        RetailMenuHit::None => (MenuCommand::None, false),
        RetailMenuHit::OskKey(ki) => {
            let prev = menu.retail_fe.current_page();
            if let Some(o) = menu.retail_fe.osk.as_mut() {
                o.selected_key = ki;
            }
            let cmd = handle_osk_key(menu, KeyCode::Enter);
            let cur = menu.retail_fe.current_page();
            if cur != prev {
                sync_page_cursor(menu, cur);
            }
            (cmd, true)
        }
        RetailMenuHit::ModalButton(bi) => {
            let prev = menu.retail_fe.current_page();
            if let Some(m) = menu.retail_fe.modal.as_mut() {
                m.selected_btn = bi;
            }
            let cmd = handle_modal_key(menu, KeyCode::Enter);
            let cur = menu.retail_fe.current_page();
            if cur != prev {
                sync_page_cursor(menu, cur);
            }
            (cmd, true)
        }
        RetailMenuHit::BackPrompt => (
            handle_retail_key(menu, KeyCode::Escape, can_resume, false),
            true,
        ),
        RetailMenuHit::ScrollUp => {
            // Directly step selection/scroll up without firing `PageUp` (which mutates Garage setup
            // values by -5 or switches TrophyRoom walls; `T4A-V-7`).
            let page = menu.retail_fe.current_page();
            let cur = current_selected_index_for_page(menu, page);
            let next = cur.saturating_sub(3);
            select_item_for_click(menu, page, next);
            persist_scroll_for_page(menu, page);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorUp);
            (MenuCommand::None, true)
        }
        RetailMenuHit::ScrollDown => {
            let page = menu.retail_fe.current_page();
            let cur = current_selected_index_for_page(menu, page);
            let next = (cur + 3).min(view.items.len().saturating_sub(1));
            select_item_for_click(menu, page, next);
            persist_scroll_for_page(menu, page);
            menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
            (MenuCommand::None, true)
        }
        RetailMenuHit::SubTab(ti) => {
            let page = menu.retail_fe.current_page();
            match page {
                RetailPageId::QuickRallyCar | RetailPageId::RbcCarSelect => {
                    menu.retail_fe.car_class_filter = ti.min(CAR_CLASS_FILTERS.len() - 1);
                    sync_car_after_class_change(menu, page);
                }
                RetailPageId::GarageEditor => {
                    menu.garage_sub_page = GarageSubPage::from_index(ti);
                    menu.selected_setup_row = 0;
                    menu.retail_fe.set_selected(page, 0);
                }
                _ => {}
            }
            sync_page_cursor(menu, menu.retail_fe.current_page());
            (MenuCommand::None, true)
        }
        RetailMenuHit::Slider(idx, frac) => {
            let page = menu.retail_fe.current_page();
            select_item_for_click(menu, page, idx);
            let act_key = if is_enter_confirm_row(menu, page, idx) {
                KeyCode::Enter
            } else if frac >= 0.5 {
                KeyCode::ArrowRight
            } else {
                KeyCode::ArrowLeft
            };
            (handle_retail_key(menu, act_key, can_resume, false), true)
        }
        RetailMenuHit::Item(idx) => {
            if view
                .items
                .get(idx)
                .is_some_and(|it| it.kind == RetailMenuItemKind::Disabled)
            {
                return (MenuCommand::None, false);
            }
            let page = menu.retail_fe.current_page();
            let already_sel = current_selected_index_for_page(menu, page) == idx;
            select_item_for_click(menu, page, idx);
            persist_scroll_for_page(menu, page);
            // Single-click activates buttons on navigation hubs immediately; on stage/car/replay/options
            // lists, first click selects & previews, second click activates (stepping true Sliders/Toggles/
            // ListCycles via `ArrowRight` and action/confirm/capture rows via `Enter`, `T4A-V-7`, `A6-O2-1`).
            let instant_activate = matches!(
                page,
                RetailPageId::MainMenu
                    | RetailPageId::SelectProfile
                    | RetailPageId::RallySchoolHub
                    | RetailPageId::QuickRallyCountry
                    | RetailPageId::QuickRallyWeather
                    | RetailPageId::TransmissionSelect { .. }
                    | RetailPageId::QuickRallySetup
                    | RetailPageId::RbcWelcome
                    | RetailPageId::RbcSetup
                    | RetailPageId::ServiceParkTyres
                    | RetailPageId::DriverProfileHub
                    | RetailPageId::OptionsMain
                    | RetailPageId::OptionsLanguage
                    | RetailPageId::OptionsPacenoteLanguage
                    | RetailPageId::OptionsControlsHub
                    | RetailPageId::OptionsFilterHub
                    | RetailPageId::PluginsList
                    | RetailPageId::GarageHub
                    | RetailPageId::GarageDifferentialHub
                    | RetailPageId::GarageSuspensionHub
            );
            if instant_activate || already_sel {
                let item_kind = view.items.get(idx).map(|it| it.kind);
                let act_key = if !instant_activate
                    && !is_enter_confirm_row(menu, page, idx)
                    && matches!(
                        item_kind,
                        Some(
                            RetailMenuItemKind::Slider { .. }
                                | RetailMenuItemKind::Toggle { .. }
                                | RetailMenuItemKind::ListCycle
                        )
                    )
                {
                    KeyCode::ArrowRight
                } else {
                    KeyCode::Enter
                };
                (handle_retail_key(menu, act_key, can_resume, false), true)
            } else {
                menu.retail_fe.pending_sfx.push(UiSfxKind::CursorDown);
                (MenuCommand::None, true)
            }
        }
    }
}

fn current_selected_index_for_page(menu: &LauncherMenu, page: RetailPageId) -> usize {
    match page {
        RetailPageId::QuickRallyStage { category_idx } => filtered_stage_indices(menu, category_idx)
            .iter()
            .position(|&i| i == menu.selected_stage)
            .unwrap_or(0),
        RetailPageId::QuickRallyCar | RetailPageId::RbcCarSelect => {
            filtered_car_indices(menu, menu.retail_fe.car_class_filter)
                .iter()
                .position(|&i| i == menu.selected_car)
                .unwrap_or(0)
        }
        RetailPageId::RbcStageSelect => menu.retail_fe.rbc_stage_idx,
        RetailPageId::RallySeasonHub => {
            if menu.in_service_park() {
                menu.selected_service_item
            } else if menu.campaign_visible_for_active_profile() {
                // `A6-O3-2`: active campaign itinerary highlights `camp.current_stage_idx`.
                menu.active_campaign
                    .as_ref()
                    .map_or(0, |c| c.current_stage_idx)
            } else {
                menu.selected_rally_idx
            }
        }
        RetailPageId::ServiceParkRepair => menu.selected_service_item,
        RetailPageId::MultiplayerHub => menu
            .active_hotseat
            .as_ref()
            .map_or_else(|| menu.retail_fe.selected_for(page), |hs| hs.active_driver_idx),
        RetailPageId::GarageEditor => menu.selected_setup_row,
        RetailPageId::LoadReplay => menu.selected_replay_row,
        RetailPageId::LoadPacecar => menu.retail_fe.selected_for(page),
        RetailPageId::OptionsAudio
        | RetailPageId::OptionsScreen
        | RetailPageId::OptionsKeyBindings
        | RetailPageId::OptionsFilterHub
        | RetailPageId::OptionsFilterEditor { .. }
        | RetailPageId::OptionsForceFeedback
        | RetailPageId::OptionsPacenotes
        | RetailPageId::OptionsGears
        | RetailPageId::PluginHost { plugin_idx: 2 } => menu.retail_fe.selected_for(page),
        RetailPageId::PluginHost { plugin_idx: 4 } => menu.selected_simrig_row,
        RetailPageId::PluginHost { plugin_idx: 1 } => menu.selected_telemetry_row,
        RetailPageId::PluginHost { plugin_idx: 3 } => menu.selected_display_plugins_row,
        _ => menu.retail_fe.selected_for(page),
    }
}

fn select_item_for_click(menu: &mut LauncherMenu, page: RetailPageId, idx: usize) {
    menu.retail_fe.set_selected(page, idx);
    match page {
        RetailPageId::QuickRallyStage { category_idx } => {
            let indices = filtered_stage_indices(menu, category_idx);
            if let Some(&st_idx) = indices.get(idx) {
                menu.set_selected_stage(st_idx);
            }
        }
        RetailPageId::QuickRallyCar | RetailPageId::RbcCarSelect => {
            let indices = filtered_car_indices(menu, menu.retail_fe.car_class_filter);
            if let Some(&ci) = indices.get(idx) {
                menu.selected_car = ci;
                menu.reload_setup_for_selected_car();
            }
        }
        RetailPageId::RbcStageSelect => {
            menu.retail_fe.rbc_stage_idx = idx.min(RBC_OFFICIAL_STAGE_IDS.len() - 1);
            let sid = RBC_OFFICIAL_STAGE_IDS[menu.retail_fe.rbc_stage_idx];
            if let Some(pos) = menu.catalog.stages.iter().position(|s| stage_track_id(s) == Some(sid)) {
                menu.selected_stage = pos;
                menu.reload_setup_for_selected_car();
            }
        }
        RetailPageId::RallySchoolLessons { advanced } => {
            let base = if advanced { 6 } else { 0 };
            menu.selected_lesson = (base + idx).min(menu.school.lessons.len().saturating_sub(1));
        }
        RetailPageId::GarageEditor => menu.selected_setup_row = idx,
        RetailPageId::LoadReplay => menu.selected_replay_row = idx,
        RetailPageId::LoadPacecar => menu.retail_fe.set_selected(page, idx),
        RetailPageId::OptionsAudio => menu.selected_audio_hud_row = idx,
        RetailPageId::OptionsKeyBindings => {
            menu.selected_control_row = crate::menu::CONTROL_KEYBIND_ROW_START + idx;
        }
        RetailPageId::PluginHost { plugin_idx: 4 } => {
            menu.selected_simrig_row = idx;
        }
        RetailPageId::PluginHost { plugin_idx: 1 } => menu.selected_telemetry_row = idx,
        RetailPageId::PluginHost { plugin_idx: 3 } => menu.selected_display_plugins_row = idx,
        RetailPageId::RallySeasonHub => {
            if menu.in_service_park() {
                menu.selected_service_item = idx;
            } else if menu.campaign_visible_for_active_profile() {
                // `A6-O3-2`: clicking a stage row in an active Championship campaign must never
                // clobber `menu.selected_rally_idx`; keep cursor pinned to `camp.current_stage_idx`.
                let cur_stage = menu
                    .active_campaign
                    .as_ref()
                    .map_or(0, |c| c.current_stage_idx);
                menu.retail_fe.set_selected(page, cur_stage);
            } else if !menu.season.rallies.is_empty() {
                menu.selected_rally_idx = idx.min(menu.season.rallies.len() - 1);
            }
        }
        RetailPageId::ServiceParkRepair => {
            menu.selected_service_item = idx;
        }
        _ => {}
    }
}

/// Mouse wheel scroll handler for retail `CFrontEndDaemon` menus.
/// Returns `true` only when the active selection, scroll offset, or credits page actually changed (`T4A-V-9`).
pub fn handle_retail_mouse_wheel(menu: &mut LauncherMenu, delta_rows: isize) -> bool {
    if delta_rows == 0
        || menu.is_capturing_input()
        || menu.retail_fe.modal.is_some()
        || menu.retail_fe.osk.is_some()
    {
        return false;
    }
    let page = menu.retail_fe.current_page();
    let before = (
        current_selected_index_for_page(menu, page),
        menu.retail_fe.page_scroll.get(&page).copied().unwrap_or(0),
        menu.credits_page,
    );
    let sfx_before = menu.retail_fe.pending_sfx.len();
    let steps = delta_rows.unsigned_abs().min(6);
    let key = if delta_rows > 0 {
        KeyCode::ArrowDown
    } else {
        KeyCode::ArrowUp
    };
    for _ in 0..steps {
        let _ = handle_retail_key(menu, key, false, false);
    }
    let after = (
        current_selected_index_for_page(menu, page),
        menu.retail_fe.page_scroll.get(&page).copied().unwrap_or(0),
        menu.credits_page,
    );
    if after == before {
        menu.retail_fe.pending_sfx.truncate(sfx_before);
        false
    } else {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn make_retail_menu(tag: &str) -> (LauncherMenu, PathBuf) {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let tmp = std::env::temp_dir().join(format!(
            "rbr_tier4a_{tag}_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let mut menu = LauncherMenu::new(&root, tmp.clone(), None, None, "dry", true, true);
        menu.enable_retail_frontend(true, None);
        (menu, tmp)
    }

    #[test]
    fn tier4a_select_profile_to_main_menu_9_items_and_007s_repeat_debounce() {
        let (mut menu, tmp) = make_retail_menu("main_menu");
        if !menu.profiles.is_empty() {
            assert_eq!(menu.retail_fe.current_page(), RetailPageId::SelectProfile);
            let _ = menu.handle_key(KeyCode::Enter, false);
        }
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);
        let view = build_retail_frontend_view(&menu, None);
        assert_eq!(view.layout_kind, RetailPageLayoutKind::MainMenu);
        assert_eq!(view.items.len(), 9, "FE[0] Main Menu must have exact 9 retail items");
        let labels: Vec<&str> = view.items.iter().map(|i| i.label.as_str()).collect();
        assert_eq!(
            labels,
            vec![
                "RALLY SCHOOL",
                "QUICK RALLY",
                "RALLY SEASON",
                "MULTIPLAYER",
                "RICHARD BURNS CHALLENGE",
                "DRIVER PROFILE",
                "OPTIONS",
                "CREDITS",
                "EXIT",
            ]
        );

        // `0.07 s` auto-repeat debounce (`0x0072c07c`): first repeat fires & sets cooldown,
        // immediate second repeat is ignored, and repeat after `0.08 s` tick fires again.
        let _ = menu.handle_key_with_repeat(KeyCode::ArrowDown, false, true);
        assert_eq!(menu.retail_fe.selected_for(RetailPageId::MainMenu), 1);
        let _ = menu.handle_key_with_repeat(KeyCode::ArrowDown, false, true);
        assert_eq!(
            menu.retail_fe.selected_for(RetailPageId::MainMenu),
            1,
            "second repeat within 0.07s cooldown must be suppressed"
        );
        menu.tick_menu_animations(0.08);
        assert!(
            (menu.retail_fe.cursor_slot_anim - 1.0).abs() < 0.01,
            "0.06s cursor slide must converge within 0.08s"
        );
        let _ = menu.handle_key_with_repeat(KeyCode::ArrowDown, false, true);
        assert_eq!(menu.retail_fe.selected_for(RetailPageId::MainMenu), 2);
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn tier4a_quick_rally_flow_rbc_par_grading_and_stage_screenshots() {
        let (mut menu, tmp) = make_retail_menu("qr_rbc");
        if menu.catalog.stages.is_empty() || menu.catalog.cars.is_empty() {
            let _ = std::fs::remove_dir_all(&tmp);
            return;
        }
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        // Navigate: Main Menu -> [1] Quick Rally -> Country -> Stage -> Weather -> Car -> Transmission -> Setup -> Launch
        let _ = menu.handle_key(KeyCode::ArrowDown, false);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallyCountry);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(
            menu.retail_fe.current_page(),
            RetailPageId::QuickRallyStage { category_idx: 0 }
        ));
        let st_view = build_retail_frontend_view(&menu, None);
        if let Some(RetailRightPanel::StagePreview { screenshot_sprite, .. }) = st_view.right_panel {
            assert!(
                screenshot_sprite.is_some(),
                "classic Great Britain stage must resolve a 0x520..=0x538 screenshot sprite"
            );
        } else {
            panic!("QuickRallyStage must build StagePreview right panel");
        }
        // Stage -> Weather -> Car -> class filter -> Transmission (`FE[11]`) -> Setup (`FE[12]`) -> Drive
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallyWeather);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallyCar);
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert_eq!(menu.retail_fe.car_class_filter, 1);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(
            menu.retail_fe.current_page(),
            RetailPageId::TransmissionSelect { target: TransmissionTarget::QuickRally }
        );
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallySetup);
        let launch_cmd = menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(launch_cmd, MenuCommand::LaunchDrive { .. }));
        assert_eq!(*menu.effective_launch_mode(), ActiveRunMode::SingleStage);

        // Standalone Richard Burns Challenge flow (`FE[13] -> FE[15] -> FE[14] -> FE[16] -> FE[17]`):
        menu.open = true;
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.set_selected(RetailPageId::MainMenu, 4);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::RbcWelcome);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::RbcStageSelect);
        let rbc_view = build_retail_frontend_view(&menu, None);
        assert_eq!(rbc_view.items.len(), 7, "RBC must list all 7 official rbctimes.ini stages");
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::RbcCarSelect);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(
            menu.retail_fe.current_page(),
            RetailPageId::TransmissionSelect { target: TransmissionTarget::Rbc }
        );
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::RbcSetup);
        let rbc_cmd = menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(rbc_cmd, MenuCommand::LaunchDrive { .. }));
        let _ = menu.commit_launched_drive();
        assert_eq!(
            menu.active_run_mode,
            ActiveRunMode::RichardBurnsChallenge { stage_id: 13 }
        );

        // Verify RBC win vs try-again grading and `retail_style == true` Post-Stage Results!
        if let Some(par) = menu.rbc_times.get(13) {
            let win_time = (par.finish_s - 2.5).max(10.0);
            let _ = menu.submit_finish_for_context_with_meta(
                "Maps/track-13_M",
                win_time,
                0.0,
                Some(par.cp1_s - 0.5),
                Some(par.cp2_s - 1.0),
                "Test Car",
                None,
                None,
                None,
                rbr_physics::VehicleDamageState::default(),
                None,
                None,
                None,
                None,
            );
            assert!(
                menu.last_finish_note.as_deref().unwrap_or("").contains("WON"),
                "beating RB par must record WIN note"
            );
            let res = rbr_gameplay::StageResult {
                raw_time_s: win_time,
                penalties_s: 0.0,
                total_time_s: win_time,
                split1_s: Some(par.cp1_s - 0.5),
                split2_s: Some(par.cp2_s - 1.0),
                false_start: false,
                resets_count: 0,
                impact_count: 0,
                tyres_changed: 0,
                max_speed_kmh: 160.0,
                retired_reason: None,
            };
            let overlay = menu.build_post_stage_results_for_car(
                &res,
                "Maps/track-13_M",
                "HARWOOD FOREST",
                None,
                None,
            );
            assert!(overlay.retail_style, "retail mode must render retail Post-Stage Results");
            assert!(overlay.title.contains("WIN"));
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn tier4a_options_plugins_modals_unsaved_garage_and_osk_dollar_rejection() {
        let (mut menu, tmp) = make_retail_menu("modals_osk");
        menu.retail_fe.set_root(RetailPageId::MainMenu);

        // 1. Confirm Exit modal (`Esc` on Main Menu when `!can_resume`, default btn = NO; ArrowLeft -> YES -> Quit)
        let cmd_esc = menu.handle_key(KeyCode::Escape, false);
        assert!(matches!(cmd_esc, MenuCommand::None));
        assert_eq!(
            menu.retail_fe.modal.as_ref().map(|m| &m.action),
            Some(&RetailModalAction::ConfirmExit)
        );
        let _ = menu.handle_key(KeyCode::ArrowLeft, false);
        let cmd_quit = menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(cmd_quit, MenuCommand::Quit));

        // 2. Options (`FE[110]` exact 7 retail items: Default Settings at 5, Plugins at 6),
        //    Audio (`7` rows), Gears (`4` rows), Plugins (`FE[132] -> FE[131]`).
        menu.retail_fe.push_page(RetailPageId::OptionsMain);
        assert_eq!(
            build_retail_frontend_view(&menu, None).items.len(),
            7,
            "FE[110] Options Main must have exact 7 retail items (no Change Game Folder)"
        );
        menu.retail_fe.set_selected(RetailPageId::OptionsMain, 1); // Audio
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::OptionsAudio);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 7);
        let _ = menu.handle_key(KeyCode::Escape, false);

        menu.retail_fe.set_selected(RetailPageId::OptionsMain, 4); // Gears
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::OptionsGears);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 4);
        let _ = menu.handle_key(KeyCode::Escape, false);

        menu.retail_fe.set_selected(RetailPageId::OptionsMain, 5); // Default Settings
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(
            menu.retail_fe.modal.as_ref().map(|m| &m.action),
            Some(&RetailModalAction::ConfirmResetDefaults)
        );
        menu.retail_fe.modal = None;

        menu.retail_fe.set_selected(RetailPageId::OptionsMain, 6); // Plugins
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::PluginsList);
        let _ = menu.handle_key(KeyCode::ArrowDown, false); // NGP 7.5
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(
            menu.retail_fe.current_page(),
            RetailPageId::PluginHost { plugin_idx: 1 }
        );
        let _ = menu.handle_key(KeyCode::Escape, false);
        let _ = menu.handle_key(KeyCode::Escape, false);

        // 3. Unsaved Garage modal (`0x39`)
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::GarageHub);
        menu.retail_fe.garage_dirty = true;
        let _ = menu.handle_key(KeyCode::Escape, false);
        assert_eq!(
            menu.retail_fe.modal.as_ref().map(|m| &m.action),
            Some(&RetailModalAction::ConfirmUnsavedGarage)
        );
        // Select button 1 ("DISCARD") and confirm -> pops GarageHub back to MainMenu!
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert!(menu.retail_fe.modal.is_none());
        assert!(!menu.retail_fe.garage_dirty);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);

        // 4. `COnScreenKeyboard`: rejects `'$'` (`0x24`), accepts ASCII, creates `MULLIGATAWNY` profile!
        menu.retail_fe.push_page(RetailPageId::ProfileBrowser);
        let create_row = menu.profiles.len();
        menu.retail_fe.set_selected(RetailPageId::ProfileBrowser, create_row);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert!(menu.retail_fe.osk.is_some());
        assert!(
            !menu.handle_text_char('$'),
            "retail COnScreenKeyboard must reject '$' (0x24)"
        );
        for ch in "mulligatawny".chars() {
            assert!(menu.handle_text_char(ch));
        }
        assert_eq!(
            menu.retail_fe.osk.as_ref().unwrap().input_text,
            "MULLIGATAWNY"
        );
        // Move to authentic `ENTER` key (`21`, `ch=0x0a`, `col=10, row=1, w=4, h=2`) and press NumpadEnter!
        menu.retail_fe.osk.as_mut().unwrap().selected_key = 21;
        let _ = menu.handle_key(KeyCode::NumpadEnter, false);
        assert!(menu.retail_fe.osk.is_none());
        assert!(menu.active_profile_name().eq_ignore_ascii_case("MULLIGATAWNY"));
        assert!(
            menu.active_profile().is_some_and(|p| p.mulligatawny_unlocked),
            "creating MULLIGATAWNY profile via OSK must unlock all stock content"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn tier4a_checkpoint_audit_multiplayer_tyres_scroll_pacenotes_garage_and_legacy_blocks() {
        let (mut menu, tmp) = make_retail_menu("chk_audit");
        if menu.catalog.stages.is_empty() || menu.catalog.cars.is_empty() {
            let _ = std::fs::remove_dir_all(&tmp);
            return;
        }
        menu.retail_fe.set_root(RetailPageId::MainMenu);

        // 1. `T4A-V-3`: MultiplayerHub shows dedicated Hotseat setup when no Hotseat is active
        //    (NOT Championship rallies!), opens OSK for player name, and launches Hotseat!
        menu.retail_fe.push_page(RetailPageId::MultiplayerHub);
        let mp_view = build_retail_frontend_view(&menu, None);
        assert_eq!(mp_view.items[0].label, "START HOTSEAT SESSION");
        assert!(mp_view.items[1].label.contains("PLAYERS"));
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert!(menu.active_hotseat.is_some(), "START HOTSEAT must create active HotseatSession");
        assert!(menu.active_campaign.is_none(), "MultiplayerHub must never start solo Championship");
        menu.active_hotseat = None;

        // 2. `T4A-V-3`: ServiceParkTyres lists all 7 retail compounds and updates `tyre_compound_idx`.
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::ServiceParkTyres);
        let tyre_view = build_retail_frontend_view(&menu, None);
        assert_eq!(tyre_view.items.len(), 7);
        assert_eq!(tyre_view.items[6].label, "SNOW");
        menu.retail_fe.set_selected(RetailPageId::ServiceParkTyres, 6);
        let _ = menu.handle_key(KeyCode::Enter, false);
        assert_eq!(menu.setup_doc.tyre_compound_idx, 6, "selecting SNOW must fit compound 6");
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);

        // 3. `T4A-V-4`: OptionsPacenotes (`FE[124]` exact 9 retail rows) toggles Pacenotes on Enter
        //    without closing menu, and RSF PaceNote Plugin (`PluginHost { plugin_idx: 2 }`) cycles Voice Pack!
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::OptionsPacenotes);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 9);
        menu.open = true;
        let _ = menu.handle_key(KeyCode::Enter, true);
        assert!(menu.open, "Enter on OptionsPacenotes row 0 must toggle instead of closing menu");
        menu.retail_fe.set_root(RetailPageId::PluginHost { plugin_idx: 2 });
        let _ = menu.handle_key(KeyCode::Enter, true);
        assert!(menu.open, "Enter on PaceNote Plugin Voice Pack must cycle instead of closing menu");

        // 4. `T4A-V-5`: Scrollable QuickRallyCar persists `page_scroll` on down/up without jumping.
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::QuickRallyCar);
        let car_count = filtered_car_indices(&menu, 0).len();
        if car_count > 16 {
            for _ in 0..15 {
                let _ = menu.handle_key(KeyCode::ArrowDown, false);
            }
            let scroll_at_15 = menu.retail_fe.page_scroll.get(&RetailPageId::QuickRallyCar).copied().unwrap_or(0);
            assert!(scroll_at_15 > 0, "page_scroll must persist non-zero offset after scrolling past max_vis");
            let _ = menu.handle_key(KeyCode::ArrowUp, false);
            let scroll_at_14 = menu.retail_fe.page_scroll.get(&RetailPageId::QuickRallyCar).copied().unwrap_or(0);
            assert_eq!(scroll_at_14, scroll_at_15, "ArrowUp within visible window must not jump scroll to 0");
        }

        // 5. `T4A-V-8` & `T4A-V-10`: GarageHub exposes exact 9 retail `FE[89]` items
        //    (`DIFFERENTIAL`, `SUSPENSION`, `TYRES`, `BRAKES`, `GEARS`, `LOAD`, `SAVE`, `DEFAULT`, `SYMMETRY`),
        //    with `GarageSuspensionHub` (5 items) & `GarageDifferentialHub` (2 items);
        //    legacy `Digit1..6`/`Tab` are blocked on delegated pages; UI-only row does not set `garage_dirty`.
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::GarageHub);
        let ghub = build_retail_frontend_view(&menu, None);
        assert_eq!(ghub.items.len(), 9);
        assert_eq!(ghub.items[0].label, menu.tr_ui("DIFFERENTIAL", "DIFFERENTIAL"));
        assert_eq!(ghub.items[1].label, menu.tr_ui("SUSPENSION", "SUSPENSION"));
        assert_eq!(ghub.items[2].label, menu.tr_ui("TYRES", "TYRES"));
        assert_eq!(ghub.items[3].label, menu.tr_ui("BRAKES", "BRAKES"));
        assert_eq!(ghub.items[4].label, menu.tr_ui("GEARS", "GEARS"));
        menu.retail_fe.push_page(RetailPageId::GarageSuspensionHub);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 5);
        menu.retail_fe.pop_page();
        menu.retail_fe.push_page(RetailPageId::GarageDifferentialHub);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 2);
        menu.retail_fe.pop_page();
        menu.retail_fe.garage_dirty = false;
        menu.garage_sub_page = GarageSubPage::Springs;
        menu.selected_setup_row = 11; // Symmetry UI-only row
        menu.retail_fe.push_page(RetailPageId::GarageEditor);
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(!menu.retail_fe.garage_dirty, "toggling UI-only Symmetry row must not mark garage_dirty");
        let _ = menu.handle_key(KeyCode::Digit1, true);
        assert_eq!(menu.active_tab, MenuTab::Garage, "Digit1 must not leak legacy tab switch on GarageEditor");
        let _ = menu.handle_key(KeyCode::Tab, true);
        assert!(menu.open, "Tab must not leak legacy close-resume inside GarageEditor");

        // 6. `T4A-V-2` + `A6-O7-1` + `A6-O7-10`: Standalone RBC launch uses fixed 0x007d2898 RBC weather
        //    (`track 22` -> `cond=2 "wet"`, `track 13` -> `cond=0 "dry", weather=6 LightSnow, tod=2`)
        //    and loads `rb_{stage_id}.gho` unconditionally even when Quick Rally `ghost_enabled = false`!
        menu.condition_idx = 0; // dry in Quick Rally
        menu.ghost_enabled = false;
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        if let Some(pos) = menu.catalog.stages.iter().position(|s| stage_track_id(s) == Some(22)) {
            menu.selected_stage = pos;
            let cmd = menu.launch_current_stage_with_mode(ActiveRunMode::RichardBurnsChallenge { stage_id: 22 });
            match cmd {
                MenuCommand::LaunchDrive { condition, ghost_replay, ghost_recording, .. } => {
                    assert_eq!(condition, "wet", "RBC track 22 must use fixed 0x007d2898 wet weather, not QuickRally dry");
                    assert!(ghost_replay.is_none(), "RBC must load rb_22.gho ghost_recording, not PB ghost_replay");
                    if menu.game_root.join("ghosts.rbz").is_file() {
                        assert!(ghost_recording.is_some(), "A6-O7-10: RBC track 22 must load rb_22.gho even with ghost_enabled=false");
                    }
                }
                other => panic!("expected LaunchDrive for RBC track 22, got {other:?}"),
            }
        }
        menu.retail_fe.rbc_stage_idx = 0; // track 13 (Harwood: cond=0 dry, lightsnow, -10C, tod=2)
        if let Some(pos) = menu.catalog.stages.iter().position(|s| stage_track_id(s) == Some(13)) {
            menu.selected_stage = pos;
            let cmd = menu.launch_current_stage_with_mode(ActiveRunMode::RichardBurnsChallenge { stage_id: 13 });
            match cmd {
                MenuCommand::LaunchDrive { condition, ghost_replay, ghost_recording, .. } => {
                    assert_eq!(condition, "dry", "A6-O7-1: RBC track 13 has surface_cond=0 (dry) in 0x007d2898");
                    assert!(ghost_replay.is_none(), "RBC must load rb_13.gho ghost_recording, not PB ghost_replay");
                    if menu.game_root.join("ghosts.rbz").is_file() {
                        assert!(ghost_recording.is_some(), "A6-O7-10: RBC track 13 must load rb_13.gho even with ghost_enabled=false");
                    }
                }
                other => panic!("expected LaunchDrive for RBC, got {other:?}"),
            }
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn tier4a_all_retail_dls_camera_cuts_and_centered_mouse_hit_test() {
        let (mut menu, tmp) = make_retail_menu("dls_mouse");
        let mut seen_main_events = std::collections::HashSet::new();
        let all_frontend_pages = [
            RetailPageId::SelectProfile,
            RetailPageId::MainMenu,
            RetailPageId::Credits,
            RetailPageId::RallySchoolHub,
            RetailPageId::QuickRallyCountry,
            RetailPageId::QuickRallyStage { category_idx: 0 },
            RetailPageId::QuickRallyCar,
            RetailPageId::RallySeasonHub,
            RetailPageId::MultiplayerHub,
            RetailPageId::RbcWelcome,
            RetailPageId::DriverProfileHub,
            RetailPageId::ProfileBrowser,
            RetailPageId::GarageHub,
            RetailPageId::OptionsMain,
        ];
        for p in all_frontend_pages {
            menu.retail_fe.set_root(p);
            let (set, ev) = menu.retail_fe.desired_dls_camera(false);
            assert_eq!(set, "MainMenu");
            seen_main_events.insert(ev);
        }
        assert_eq!(
            seen_main_events.len(),
            14,
            "all 14 retail track-4_M.dls camera cuts must be uniquely mapped: {seen_main_events:?}"
        );

        let mut seen_sp_events = std::collections::HashSet::new();
        for p in [
            RetailPageId::RallySeasonHub,
            RetailPageId::ServiceParkRepair,
            RetailPageId::ServiceParkTyres,
            RetailPageId::GarageHub,
        ] {
            menu.retail_fe.set_root(p);
            let (set, ev) = menu.retail_fe.desired_dls_camera(true);
            assert_eq!(set, "Driveline");
            seen_sp_events.insert(ev);
        }
        assert_eq!(seen_sp_events.len(), 4, "all 4 Service Park DLS cuts must be mapped");

        // Mouse hit-test with `center_menu_4_3 = true` at 1920x1080 (offset_x = 240, view_w = 1440):
        menu.center_menu_4_3 = true;
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        // Click in left pillarbox (x=60) -> miss!
        let (_, hit_pillar) = menu.handle_mouse_click((1920, 1080), 60.0, 500.0, false);
        assert!(!hit_pillar, "click in 4:3 pillarbox wing must return miss");
        // Click inside item 1 ("QUICK RALLY") at virtual (180, 189 + 25.55 + 8) -> pushes QuickRallyCountry!
        let vp = rbr_render::RetailMenuViewport::compute(1920.0, 1080.0, true);
        let pitch = 230.0 / 9.0;
        let (_, hit_qr) = menu.handle_mouse_click(
            (1920, 1080),
            vp.vx(180.0),
            vp.vy(189.0 + pitch + 8.0),
            false,
        );
        assert!(hit_qr, "click on Quick Rally button must hit");
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallyCountry);

        // `T4A-R1-2` + `R1-A6-7` + `R1-A6-8` + `R1-A6-9` R1 regression invariants:
        // (a) SelectProfile caps `max_visible_rows = 12` so `ScrollDown` never steals slot 12!
        menu.retail_fe.set_root(RetailPageId::SelectProfile);
        let prof_view = build_retail_frontend_view(&menu, None);
        assert_eq!(prof_view.max_visible_rows, 12);

        // (b) `R1-A6-7`: ServiceParkTyres scopes fitted tyre to `current_rally_idx`, clears on
        //     `ConfirmAbandonSeason`, and never leaks onto a later rally!
        menu.retail_fe.selected_tyre_compound = Some(5);
        menu.retail_fe.selected_tyre_rally_idx = Some(0);
        assert_eq!(menu.retail_fe.active_tyre_compound_for_rally(Some(0)), Some(5));
        assert_eq!(menu.retail_fe.active_tyre_compound_for_rally(Some(1)), None);
        menu.retail_fe.modal = Some(RetailModalState {
            action: RetailModalAction::ConfirmAbandonSeason,
            title: "ABANDON".to_string(),
            body_lines: vec![],
            buttons: vec!["YES".to_string(), "NO".to_string()],
            selected_btn: 0,
            hovered_btn: None,
            icon_sprite: None,
        });
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.retail_fe.selected_tyre_compound, None);

        // (c) `R1-A6-8`: Hotseat OSK uses `HOTSEAT_NAME_MAX_CHARS = 13`, and active Hotseat
        //     marks non-active driver rows as ReadOnly so clicking them cannot desync state.
        menu.retail_fe.set_root(RetailPageId::MultiplayerHub);
        menu.retail_fe.set_selected(RetailPageId::MultiplayerHub, 2);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(
            menu.retail_fe.osk.as_ref().map(|o| o.max_len),
            Some(rbr_gameplay::HOTSEAT_NAME_MAX_CHARS)
        );
        menu.retail_fe.osk = None;
        assert!(menu.launch_retail_hotseat_session());
        let hs_view = build_retail_frontend_view(&menu, None);
        assert_eq!(hs_view.items[0].kind, RetailMenuItemKind::Button);
        assert_eq!(hs_view.items[1].kind, RetailMenuItemKind::Disabled);
        assert!(
            matches!(
                dispatch_retail_menu_hit(&mut menu, &hs_view, RetailMenuHit::Item(1), false),
                (MenuCommand::None, false)
            ),
            "R1-A6-1: clicking Disabled Hotseat row must be ignored"
        );

        // (d) `R1-A6-9` + `A6-O2-2`: `KeyQ`/`KeyE` blocked on `RallySeasonHub`,
        //     and returning to hub/root pages resets `active_tab` off `Controls`/`Rally`!
        menu.active_hotseat = None;
        menu.retail_fe.set_root(RetailPageId::RallySeasonHub);
        menu.rally_sub_page = crate::menu::RallySubPage::CampaignAndHotseat;
        let _ = handle_retail_key(&mut menu, KeyCode::KeyE, false, false);
        assert_eq!(menu.rally_sub_page, crate::menu::RallySubPage::CampaignAndHotseat);

        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::OptionsMain);
        menu.retail_fe.push_page(RetailPageId::PluginsList);
        menu.retail_fe.push_page(RetailPageId::PluginHost { plugin_idx: 4 });
        sync_page_cursor(&mut menu, RetailPageId::PluginHost { plugin_idx: 4 });
        assert_eq!(menu.active_tab, MenuTab::Controls);
        let _ = handle_retail_key(&mut menu, KeyCode::Escape, false, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::PluginsList);
        assert_eq!(
            menu.active_tab,
            MenuTab::SingleStage,
            "A6-O2-2: backing out of RBRControls PluginHost to PluginsList must reset active_tab off Controls"
        );

        // (e) `A6-O2-1`: Delegated confirm/capture/action rows route mouse clicks to `Enter`
        //     instead of `ArrowLeft`/`ArrowRight` across LoadReplay, RallySeasonHub,
        //     OptionsKeyBindings, OptionsForceFeedback, RBRControls (`plugin_idx: 4`), Telemetry, and DisplayPlugins!
        assert!(is_enter_confirm_row(&menu, RetailPageId::LoadReplay, 0));
        assert!(is_enter_confirm_row(&menu, RetailPageId::RallySeasonHub, 0));
        assert!(is_enter_confirm_row(&menu, RetailPageId::OptionsKeyBindings, 0));
        assert!(is_enter_confirm_row(&menu, RetailPageId::OptionsForceFeedback, 4));
        assert!(!is_enter_confirm_row(&menu, RetailPageId::OptionsForceFeedback, 0));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 4 }, 0));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 4 }, 4));
        assert!(!is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 4 }, 1));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 4 }, crate::menu::SIMRIG_ROW_GATE_START));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 4 }, crate::menu::SIMRIG_ROW_JOY_START));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 1 }, crate::menu::TELEM_ROW_UDP_HOST));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 1 }, crate::menu::TELEM_ROW_OUTPUT_DIR));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 3 }, 6));
        assert!(is_enter_confirm_row(&menu, RetailPageId::PluginHost { plugin_idx: 3 }, 21));

        // Verify clicking a SimRig live axis slider row (idx=0) starts HID axis capture (Enter)
        // rather than sending a no-op ArrowLeft/ArrowRight!
        menu.retail_fe.set_root(RetailPageId::PluginHost { plugin_idx: 4 });
        sync_page_cursor(&mut menu, RetailPageId::PluginHost { plugin_idx: 4 });
        let simrig_view = build_retail_frontend_view(&menu, None);
        assert!(matches!(simrig_view.items[0].kind, RetailMenuItemKind::Slider { .. }));
        assert_eq!(simrig_view.items[crate::menu::SIMRIG_ROW_GATE_START].kind, RetailMenuItemKind::Button);
        let (_, handled) = dispatch_retail_menu_hit(
            &mut menu,
            &simrig_view,
            RetailMenuHit::Slider(0, 0.8),
            false,
        );
        assert!(handled && menu.is_capturing_input(), "A6-O2-1: clicking SimRig axis bar row 0 must start HID axis capture");
        menu.cancel_active_capture();

        // Verify clicking a KeyBindings keybind row (now 0-indexed, exact retail `CONT_CONFIG`) starts key capture (Enter)!
        menu.retail_fe.set_root(RetailPageId::OptionsKeyBindings);
        sync_page_cursor(&mut menu, RetailPageId::OptionsKeyBindings);
        let kb_view = build_retail_frontend_view(&menu, None);
        assert_eq!(kb_view.items[0].kind, RetailMenuItemKind::Button);
        menu.retail_fe.set_selected(RetailPageId::OptionsKeyBindings, 0);
        let _ = dispatch_retail_menu_hit(&mut menu, &kb_view, RetailMenuHit::Item(0), false);
        assert!(menu.awaiting_rebind.is_some(), "A6-O2-1: clicking selected keybind row 0 must start awaiting_rebind");
        menu.cancel_active_capture();

        // Verify double-clicking Telemetry UDP HOST opens text edit!
        menu.retail_fe.set_root(RetailPageId::PluginHost { plugin_idx: 1 });
        sync_page_cursor(&mut menu, RetailPageId::PluginHost { plugin_idx: 1 });
        let t_view = build_retail_frontend_view(&menu, None);
        assert_eq!(t_view.items[crate::menu::TELEM_ROW_UDP_HOST].kind, RetailMenuItemKind::Button);
        menu.selected_telemetry_row = crate::menu::TELEM_ROW_UDP_HOST;
        let _ = dispatch_retail_menu_hit(&mut menu, &t_view, RetailMenuHit::Item(crate::menu::TELEM_ROW_UDP_HOST), false);
        assert!(menu.awaiting_text_edit.is_some(), "A6-O2-1: clicking selected UDP HOST row must open text editor");
        menu.cancel_active_capture();

        // (f) `R1-A6-1` + `R1-A6-2`: Service Park `confirm_idx` stays at `N + 1` on repeated ArrowDown,
        //     Escape -> RallySeasonHub clamps `selected_service_item <= N`, active Hotseat Disabled
        //     rows ignore clicks, and mouse ModalButton page transitions call `sync_page_cursor`!
        let dmg_sp = rbr_physics::VehicleDamageState {
            radiator_damage: 0.5,
            ..rbr_physics::VehicleDamageState::default()
        };
        let mut camp_sp = rbr_gameplay::RallyCampaign::from_season_rally(
            &menu.season.rallies[0],
            0,
            menu.season.rallies.len(),
            0,
            &menu.catalog,
            &menu.par_times,
            rbr_formats::season::AiDriverRoster::default(),
            menu.active_profile_name(),
        );
        camp_sp.active_service_park = Some(rbr_gameplay::ServiceParkSession::from_damage(
            menu.season.rallies[0].name.clone(),
            0,
            None,
            &dmg_sp,
            45,
            1,
            0,
        ));
        let n_items = camp_sp.active_service_park.as_ref().unwrap().items.len();
        assert!(n_items >= 1);
        menu.active_campaign = Some(camp_sp);
        menu.active_hotseat = None;
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::RallySeasonHub);
        menu.retail_fe.push_page(RetailPageId::ServiceParkRepair);
        sync_page_cursor(&mut menu, RetailPageId::ServiceParkRepair);
        menu.selected_service_item = n_items;
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowDown, false, false);
        assert_eq!(menu.selected_service_item, n_items + 1);
        // Second ArrowDown while ALREADY on confirm_idx must NOT jump upward to n_items!
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowDown, false, false);
        assert_eq!(
            menu.selected_service_item,
            n_items + 1,
            "R1-A6-1: repeated ArrowDown at Service Park confirm_idx must stay at N+1"
        );
        // `A6-O3-10`: Retail `FE[80]` (`ServiceParkRepair`) has `arg2=0` (no Back prompt) and
        // `arg4=-1` (no parent): Escape must NOT pop `ServiceParkRepair` while `in_service_park()`.
        let sp_view_esc = build_retail_frontend_view(&menu, None);
        assert!(
            !sp_view_esc
                .footer_prompts
                .iter()
                .any(|(_, lbl)| lbl.to_ascii_uppercase().contains("BACK")),
            "A6-O3-10: ServiceParkRepair (FE[80]) must hide Back footer prompt while active"
        );
        let _ = handle_retail_key(&mut menu, KeyCode::Escape, false, false);
        assert_eq!(
            menu.retail_fe.current_page(),
            RetailPageId::ServiceParkRepair,
            "A6-O3-10: Escape must stay on ServiceParkRepair (FE[80] arg4=-1) while in_service_park()"
        );
        // `A6-O3-6`: Pressing Enter on a damaged part row (`< N`) toggles that part rather than
        // immediately launching 30x repairs (`RBR!0x005c5920`).
        menu.selected_service_item = 0;
        let sel0_before = menu
            .active_campaign
            .as_ref()
            .and_then(|c| c.active_service_park.as_ref())
            .is_some_and(|sp| sp.items[0].selected);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(
            menu.active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.items[0].selected),
            !sel0_before,
            "A6-O3-6: Enter on Service Park part row 0 must toggle item 0"
        );
        assert!(
            !menu
                .active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.repair_in_progress),
            "A6-O3-6: Enter on Service Park part row 0 must NOT start 30x repairs"
        );
        // Re-select item 0 via Enter, then click confirm_idx (`N+1`) -> starts 30x repairs!
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert!(
            menu.active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.items[0].selected),
            "damaged item 0 re-selected by Enter"
        );
        let sp_view = build_retail_frontend_view(&menu, None);
        assert_eq!(sp_view.items.len(), n_items + 2);
        menu.selected_service_item = n_items + 1;
        let _ = dispatch_retail_menu_hit(&mut menu, &sp_view, RetailMenuHit::Item(n_items + 1), false);
        assert!(
            menu.active_campaign
                .as_ref()
                .and_then(|c| c.active_service_park.as_ref())
                .is_some_and(|sp| sp.repair_in_progress),
            "R1-A6-1 / A6-O3-6: clicking confirm_idx (N+1) on ServiceParkRepair must start 30x repairs"
        );
        // Fast-forward timed repair completion via `tick_service_park` -> must pop back and sync!
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::ServiceParkRepair);
        menu.active_tab = MenuTab::Rally;
        assert!(
            (0..8).any(|_| menu.tick_service_park(1000.0)),
            "R1-A6-2: ticking Service Park past repair + 1s hold must finish"
        );
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);
        assert_eq!(
            menu.active_tab,
            MenuTab::SingleStage,
            "R1-A6-2: tick_service_park pop must invoke sync_page_cursor"
        );

        // `A6-O3-1` & `A6-O3-2`: Retail `RallySeasonHub` hides legacy `SubTab(1)` ("TROPHY ROOM"),
        // derives rally emblem from `camp.rally_index` & selection from `camp.current_stage_idx`,
        // and never clobbers `menu.selected_rally_idx` on stage-row clicks.
        if let Some(c) = menu.active_campaign.as_mut() {
            c.rally_index = 2;
            c.current_stage_idx = 1;
        }
        menu.selected_rally_idx = 0;
        menu.retail_fe.set_root(RetailPageId::RallySeasonHub);
        sync_page_cursor(&mut menu, RetailPageId::RallySeasonHub);
        let hub_view = build_retail_frontend_view(&menu, None);
        assert!(
            hub_view.sub_tabs.is_empty(),
            "A6-O3-1: retail RallySeasonHub must NOT expose legacy TROPHY ROOM sub-tab"
        );
        assert_eq!(
            hub_view.right_panel.as_ref().and_then(|rp| match rp {
                RetailRightPanel::InfoCard { feature_sprite, .. } => *feature_sprite,
                _ => None,
            }),
            Some(menu_sprites::RALLY_EMBLEMS[2]),
            "A6-O3-2: RallySeasonHub emblem must reflect active camp.rally_index (2), not selected_rally_idx (0)"
        );
        assert_eq!(
            current_selected_index_for_page(&menu, RetailPageId::RallySeasonHub),
            1,
            "A6-O3-2: RallySeasonHub cursor must track camp.current_stage_idx (1)"
        );
        select_item_for_click(&mut menu, RetailPageId::RallySeasonHub, 3);
        assert_eq!(
            menu.selected_rally_idx, 0,
            "A6-O3-2: clicking stage row in active campaign must not clobber selected_rally_idx"
        );

        // `A6-O3-3`: `tick_service_park` completing while NOT on `ServiceParkRepair` (so `popped==false`)
        // must STILL invoke `sync_page_cursor` so `RallySeasonHub` snaps from stale service cursor to `current_stage_idx`!
        let dmg_sp2 = rbr_physics::VehicleDamageState {
            radiator_damage: 0.30,
            ..rbr_physics::VehicleDamageState::default()
        };
        if let Some(c) = menu.active_campaign.as_mut() {
            let mut sp2 = rbr_gameplay::ServiceParkSession::from_damage(
                c.title.clone(),
                1,
                None,
                &dmg_sp2,
                20,
                2,
                3,
            );
            sp2.remaining_s = 0.05;
            c.active_service_park = Some(sp2);
        }
        menu.selected_service_item = 0;
        menu.retail_fe.set_root(RetailPageId::RallySeasonHub);
        menu.retail_fe.set_selected(RetailPageId::RallySeasonHub, 0);
        assert!(menu.tick_service_park(1.0));
        assert_eq!(
            menu.retail_fe.selected_for(RetailPageId::RallySeasonHub),
            1,
            "A6-O3-3: tick_service_park completion with popped==false must still sync_page_cursor to current_stage_idx"
        );
        // Mouse ModalButton(0) confirming AbandonSeason from RallySeasonHub must reset active_tab!
        menu.retail_fe.set_root(RetailPageId::RallySeasonHub);
        menu.active_tab = MenuTab::Rally;
        let _ = handle_retail_key(&mut menu, KeyCode::KeyN, false, false);
        assert!(menu.retail_fe.modal.is_some());
        let modal_view = build_retail_frontend_view(&menu, None);
        let (_, m_handled) =
            dispatch_retail_menu_hit(&mut menu, &modal_view, RetailMenuHit::ModalButton(0), false);
        assert!(m_handled);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);
        assert_eq!(
            menu.active_tab,
            MenuTab::SingleStage,
            "R1-A6-2: mouse ModalButton page transition must invoke sync_page_cursor"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn full_game_outer_r5_a6_1_4_5_school_exit_garage_reset_discard_and_mulligatawny() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        if !root.join("Audio/Sound.ini").exists() {
            return;
        }
        let tmp = std::env::temp_dir().join(format!(
            "rbr_o5_a6_fe_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let mut menu = LauncherMenu::new(&root, tmp.clone(), None, None, "dry", true, true);

        // 1. `A6-O5-1`: Backing out of RallySchoolHub clears stale `RallySchool` run mode, AND
        //    entering QuickRallySetup -> Car Setup clears any stale `RallySchool` mode so Garage edits work!
        menu.active_run_mode = ActiveRunMode::RallySchool { lesson_idx: 2 };
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::RallySchoolHub);
        let _ = handle_retail_key(&mut menu, KeyCode::Escape, false, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::MainMenu);
        assert_eq!(
            menu.active_run_mode,
            ActiveRunMode::SingleStage,
            "A6-O5-1: Escape from RallySchoolHub must clear stale ActiveRunMode::RallySchool"
        );
        menu.active_run_mode = ActiveRunMode::RallySchool { lesson_idx: 1 };
        menu.retail_fe.set_root(RetailPageId::QuickRallySetup);
        menu.retail_fe.set_selected(RetailPageId::QuickRallySetup, 1);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::GarageHub);
        assert_eq!(
            menu.active_run_mode,
            ActiveRunMode::SingleStage,
            "A6-O5-1: Quick Rally Car Setup entry must clear stale RallySchool mode"
        );

        // 2. `A6-O5-4`: Both `GarageHub -> DEFAULT SETTINGS` (row 7 in retail `FE[89]`) and `ConfirmUnsavedGarage -> DISCARD`
        //    actually reload stock `.lsp` parameters (not fast-returning NO-OP on matching `setup_car_key`)!
        menu.setup_car_key.clear();
        assert!(menu.reload_setup_for_selected_car());
        let orig_brake_front = menu.setup_doc.max_brake_pressure_front;
        menu.setup_doc.max_brake_pressure_front = orig_brake_front + 123456.0;
        menu.retail_fe.garage_dirty = true;
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.push_page(RetailPageId::GarageHub);
        menu.retail_fe.set_selected(RetailPageId::GarageHub, 7);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert!(
            (menu.setup_doc.max_brake_pressure_front - orig_brake_front).abs() < 1e-3,
            "A6-O5-4: GarageHub DEFAULT SETUP must reload stock max_brake_pressure_front ({orig_brake_front}, got {})",
            menu.setup_doc.max_brake_pressure_front
        );
        menu.setup_doc.max_brake_pressure_front = orig_brake_front + 654321.0;
        menu.retail_fe.garage_dirty = true;
        let _ = handle_retail_key(&mut menu, KeyCode::Escape, false, false);
        assert!(menu.retail_fe.modal.is_some());
        if let Some(m) = menu.retail_fe.modal.as_mut() {
            m.selected_btn = 1; // DISCARD
        }
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert!(
            (menu.setup_doc.max_brake_pressure_front - orig_brake_front).abs() < 1e-3,
            "A6-O5-4: ConfirmUnsavedGarage DISCARD must reload stock max_brake_pressure_front ({orig_brake_front}, got {})",
            menu.setup_doc.max_brake_pressure_front
        );

        // 3. `A6-O5-5`: Creating `"MULLIGATAWNY"` via `create_and_select_profile` populates full
        //    `unlocked_mask` (100/100) and `school_medals` (17/17 Gold) immediately in memory & on disk,
        //    and creating a normal profile populates retail starter unlocks (`A1-O5-5`)!
        create_and_select_profile(&mut menu, "MULLIGATAWNY");
        let mull = menu
            .profiles
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case("MULLIGATAWNY"))
            .expect("created MULLIGATAWNY profile");
        assert!(mull.mulligatawny_unlocked);
        assert!(
            mull.unlocked_mask.iter().all(|&b| b == 1) && mull.school_medals.iter().all(|&m| m == 4),
            "A6-O5-5: OSK-created MULLIGATAWNY must immediately unlock all 100 slots and 17 gold school medals"
        );
        create_and_select_profile(&mut menu, "ROOKIE");
        let rookie = menu
            .profiles
            .iter()
            .find(|p| p.name == "ROOKIE")
            .expect("created ROOKIE profile");
        assert!(
            !rookie.mulligatawny_unlocked && rookie.unlocked_mask[3] == 1 && rookie.unlocked_mask[73] == 1,
            "A6-O5-5: OSK-created normal profile must receive retail starter unlocks via DriverProfile::new"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn playtest_retail_frontend_1to1_menus_no_leaks_and_profile_gear_sync() {
        let (mut menu, tmp) = make_retail_menu("playtest_1to1_ui");

        // 1. MainMenu (`FE[0]`): no breadcrumb, no non-retail status subheading, no hub InfoCard.
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        let mm = build_retail_frontend_view(&menu, None);
        assert!(mm.breadcrumb.is_empty());
        assert!(mm.subheading.is_none());
        assert!(mm.right_panel.is_none());

        // 2. OptionsMain (`FE[110]` `0x005936f0`): exact 7 items, Default Settings (5) before Plugins (6).
        menu.retail_fe.set_root(RetailPageId::OptionsMain);
        let opt_main = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_main.items.len(), 7);
        assert_eq!(opt_main.items[5].label, menu.tr_ui("DEF_SETT", "DEFAULT SETTINGS"));
        assert_eq!(opt_main.items[6].label, "PLUGINS");
        assert!(opt_main.right_panel.is_none());

        // 3. OptionsScreen (`FE[111]` `0x00594820` + NGP `0x10022d80`): exact 4 items (`DIGIDASH`, `DIGIDASH_SZ`, `CHKP_TIMES`, `LANGUAGE`).
        menu.retail_fe.set_root(RetailPageId::OptionsScreen);
        let opt_scr = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_scr.items.len(), 4);
        assert_eq!(opt_scr.items[0].label, menu.tr_ui("DIGIDASH", "DIGIDASH"));
        assert_eq!(opt_scr.items[1].label, menu.tr_ui("DIGIDASH_SZ", "DIGIDASH SIZE"));
        assert_eq!(opt_scr.items[2].label, menu.tr_ui("CHKP_TIMES", "CHECKPOINT TIMES"));
        assert_eq!(opt_scr.items[3].label, menu.tr_ui("LANGUAGE", "LANGUAGE"));
        // Verify row 0 toggles `hud_config.show_dash`.
        let dash_before = menu.hud_config.show_dash;
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        assert_eq!(menu.hud_config.show_dash, !dash_before);

        // 4. OptionsControlsHub (`FE[114]` `0x00593a50`): exact 3 items (`FILT_SETT`, `CONT_CONFIG`, `FRCFEEDBK`).
        menu.retail_fe.set_root(RetailPageId::OptionsControlsHub);
        let opt_ctrl = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_ctrl.items.len(), 3);
        assert_eq!(opt_ctrl.items[0].label, menu.tr_ui("FILT_SETT", "FILTER SETTINGS"));
        assert_eq!(opt_ctrl.items[1].label, menu.tr_ui("CONT_CONFIG", "CONTROLLER SETUP"));
        assert_eq!(opt_ctrl.items[2].label, menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK"));
        assert!(opt_ctrl.right_panel.is_none());

        // 5. OptionsFilterHub (`FE[116]` `0x0055d220` + NGP) & FilterEditor (`0x0055f140` Steer = 6, `0x0055f7d0` Pedals = 4).
        menu.retail_fe.set_root(RetailPageId::OptionsFilterHub);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 5);
        menu.retail_fe.set_root(RetailPageId::OptionsFilterEditor { channel: FilterChannel::Steer });
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 6);
        for ch in [
            FilterChannel::Throttle,
            FilterChannel::Footbrake,
            FilterChannel::Handbrake,
            FilterChannel::Clutch,
        ] {
            menu.retail_fe.set_root(RetailPageId::OptionsFilterEditor { channel: ch });
            assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 4);
            let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        }

        // 6. OptionsKeyBindings (`CONT_CONFIG`): exact `BindAction::ALL.len()` rows (zero FFB/HUD/Voice/Folder leak!).
        menu.retail_fe.set_root(RetailPageId::OptionsKeyBindings);
        let opt_kb = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_kb.items.len(), rbr_formats::profile::BindAction::ALL.len());
        assert!(
            !opt_kb.items.iter().any(|i| i.label.contains("FFB") || i.label.contains("VOICE") || i.label.contains("HUD") || i.label.contains("FOLDER")),
            "OptionsKeyBindings must not leak non-keybind rows"
        );

        // 7. OptionsForceFeedback (`FE[120]` `0x00595c60`): exact 5 rows (zero Camera/Gears/Filters leak!).
        menu.retail_fe.set_root(RetailPageId::OptionsForceFeedback);
        let opt_ffb = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_ffb.items.len(), 5);
        assert_eq!(opt_ffb.items[0].label, menu.tr_ui("FRCFEEDBK", "FORCE FEEDBACK"));
        assert_eq!(opt_ffb.items[1].label, menu.tr_ui("STRENGTH", "STRENGTH"));
        assert_eq!(opt_ffb.items[2].label, menu.tr_ui("DIRECTION", "DIRECTION"));
        assert_eq!(opt_ffb.items[3].label, menu.tr_ui("FF_AUTOCENTER", "AUTOCENTER"));
        assert_eq!(opt_ffb.items[4].label, menu.tr_ui("FF_TEST", "TEST"));
        assert!(
            !opt_ffb.items.iter().any(|i| i.label.contains("TRANSMISSION") || i.label.contains("GEAR") || i.label.contains("CAMERA") || i.label.contains("FOV")),
            "OptionsForceFeedback must never leak Gears or Camera rows"
        );

        // 8. OptionsPacenotes (`FE[124]` `0x005961f0`): exact 9 retail items including IG_CLOCK, CHKP_TIMES, LANGUAGE.
        menu.retail_fe.set_root(RetailPageId::OptionsPacenotes);
        let opt_pn = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_pn.items.len(), 9);
        assert_eq!(opt_pn.items[3].label, menu.tr_ui("IG_CLOCK", "IN-GAME CLOCK"));
        assert_eq!(opt_pn.items[4].label, menu.tr_ui("CHKP_TIMES", "CHECKPOINT TIMES"));
        assert_eq!(opt_pn.items[8].label, menu.tr_ui("LANGUAGE", "LANGUAGE"));

        // 9. OptionsGears (`FE[127]` `0x00595220`): exact 4 items with Gear Protection (2) BEFORE Clutch Help (3).
        menu.retail_fe.set_root(RetailPageId::OptionsGears);
        let opt_gears = build_retail_frontend_view(&menu, None);
        assert_eq!(opt_gears.items.len(), 4);
        assert_eq!(opt_gears.items[0].label, menu.tr_ui("DEF_GEARS", "DEFAULT GEARS"));
        assert_eq!(opt_gears.items[1].label, menu.tr_ui("CS_NEUTRALLOCK", "NEUTRAL LOCK"));
        assert_eq!(opt_gears.items[2].label, menu.tr_ui("GEAR_PROT", "GEAR PROTECTION"));
        assert_eq!(opt_gears.items[3].label, menu.tr_ui("CLUTCH_HLP", "CLUTCH HELP"));

        // 10. QuickRallyCountry (`FE[3]` 6 countries), QuickRallyWeather (`FE[10]` 3 items),
        //     QuickRallySetup (`FE[12]` 5 items), RbcSetup (`FE[17]` 3 items), RallySchoolHub (`FE[18]` 2 items),
        //     DriverProfileHub (`FE[81]` 4 items ending with CONTINUE).
        menu.retail_fe.set_root(RetailPageId::QuickRallyCountry);
        let qrc = build_retail_frontend_view(&menu, None);
        assert_eq!(qrc.items.len(), 6);
        assert_eq!(qrc.items[0].label, menu.tr_ui("C_GREATB", "GREAT BRITAIN"));

        menu.retail_fe.set_root(RetailPageId::QuickRallyWeather);
        let qrw = build_retail_frontend_view(&menu, None);
        assert_eq!(qrw.items.len(), 3);
        assert_eq!(qrw.items[0].label, menu.tr_ui("W_NICE", "GOOD CONDITIONS"));
        assert_eq!(qrw.items[1].label, menu.tr_ui("W_RANDOM", "RANDOM WEATHER"));
        assert_eq!(qrw.items[2].label, menu.tr_ui("W_BAD", "BAD CONDITIONS"));

        menu.retail_fe.set_root(RetailPageId::QuickRallySetup);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 5);
        menu.retail_fe.set_root(RetailPageId::RbcSetup);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 3);
        menu.retail_fe.set_root(RetailPageId::RallySchoolHub);
        assert_eq!(build_retail_frontend_view(&menu, None).items.len(), 2);
        menu.retail_fe.set_root(RetailPageId::DriverProfileHub);
        let dph = build_retail_frontend_view(&menu, None);
        assert_eq!(dph.items.len(), 4);
        assert_eq!(dph.items[3].label, menu.tr_ui("CONTINUE", "CONTINUE"));

        // 11. Bug 3E: switching profiles reloads `menu.gear_settings` from the target profile!
        create_and_select_profile(&mut menu, "AUTO_DRV");
        menu.gear_settings.auto_gears = true;
        menu.gear_settings.neutral_lock = true;
        menu.gear_settings.gear_protection = false;
        menu.save_active_profile();
        let auto_idx = menu.selected_profile;

        create_and_select_profile(&mut menu, "MAN_DRV");
        menu.gear_settings.auto_gears = false;
        menu.gear_settings.neutral_lock = false;
        menu.gear_settings.gear_protection = true;
        menu.save_active_profile();
        let man_idx = menu.selected_profile;

        select_profile_by_index(&mut menu, auto_idx);
        assert!(
            menu.gear_settings.auto_gears && menu.gear_settings.neutral_lock && !menu.gear_settings.gear_protection,
            "select_profile_by_index must restore AUTO_DRV gear_settings"
        );
        select_profile_by_index(&mut menu, man_idx);
        assert!(
            !menu.gear_settings.auto_gears && !menu.gear_settings.neutral_lock && menu.gear_settings.gear_protection,
            "select_profile_by_index must restore MAN_DRV gear_settings"
        );

        // 12. `PT-R1-A6-2` & `PT-R2-A6-2`: `TransmissionSelect` sets per-stage `session_auto_gears`
        //     WITHOUT overwriting persistent `menu.gear_settings.auto_gears`, never leaks into
        //     RallyCampaign / Hotseat, and clears on `Options -> Gears`, profile switch, and reset!
        menu.gear_settings.auto_gears = false;
        menu.session_auto_gears = None;
        menu.retail_fe.set_root(RetailPageId::TransmissionSelect {
            target: TransmissionTarget::QuickRally,
        });
        menu.retail_fe.set_selected(
            RetailPageId::TransmissionSelect {
                target: TransmissionTarget::QuickRally,
            },
            1, // AUTOMATIC
        );
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.session_auto_gears, Some(true));
        assert!(
            !menu.gear_settings.auto_gears,
            "PT-R1-A6-2: pre-stage TransmissionSelect must not overwrite persistent gear_settings.auto_gears"
        );
        assert!(menu.effective_stage_gear_settings().auto_gears);
        // Season/Hotseat isolation (`PT-R2-A6-2`): must NOT inherit stale Quick Rally TransmissionSelect!
        menu.prepare_launch_mode(ActiveRunMode::RallyCampaign);
        assert_eq!(menu.session_auto_gears, None);
        assert!(!menu.effective_stage_gear_settings().auto_gears);
        menu.session_auto_gears = Some(true);
        menu.prepare_launch_mode(ActiveRunMode::Hotseat);
        assert_eq!(menu.session_auto_gears, None);
        assert!(!menu.effective_stage_gear_settings().auto_gears);
        menu.prepare_launch_mode(ActiveRunMode::SingleStage);
        // Options -> Gears clears session_auto_gears:
        menu.session_auto_gears = Some(true);
        menu.retail_fe.set_root(RetailPageId::OptionsGears);
        menu.retail_fe.set_selected(RetailPageId::OptionsGears, 0);
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        assert_eq!(menu.session_auto_gears, None, "Options -> Gears must clear session_auto_gears");
        // Profile switch clears session_auto_gears:
        menu.session_auto_gears = Some(true);
        select_profile_by_index(&mut menu, man_idx);
        assert_eq!(menu.session_auto_gears, None, "profile switch must clear session_auto_gears");
        // ConfirmResetDefaults clears session_auto_gears:
        menu.session_auto_gears = Some(true);
        menu.retail_fe.modal = Some(RetailModalState {
            action: RetailModalAction::ConfirmResetDefaults,
            title: "RESET".to_string(),
            body_lines: vec![],
            buttons: vec!["YES".to_string(), "NO".to_string()],
            selected_btn: 0,
            hovered_btn: None,
            icon_sprite: None,
        });
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.session_auto_gears, None, "ConfirmResetDefaults must clear session_auto_gears");
        // `sync_retail_page_on_return_from_stage` clears `session_auto_gears` for SingleStage but keeps RallySchool:
        menu.active_run_mode = ActiveRunMode::SingleStage;
        menu.session_auto_gears = Some(true);
        menu.sync_retail_page_on_return_from_stage();
        assert_eq!(
            menu.session_auto_gears, None,
            "PT-R3-A6-2: sync_retail_page_on_return_from_stage must clear session_auto_gears for SingleStage"
        );
        menu.active_run_mode = ActiveRunMode::RallySchool { lesson_idx: 0 };
        menu.session_auto_gears = Some(true);
        menu.sync_retail_page_on_return_from_stage();
        assert_eq!(
            menu.session_auto_gears,
            Some(true),
            "RallySchool return must preserve session_auto_gears across lessons"
        );
        // `LoadReplay` `[G]` ghost launch on a `.gho` entry clears stale `session_auto_gears` (unconditional):
        menu.active_run_mode = ActiveRunMode::SingleStage;
        menu.refresh_replay_browser();
        let gho_idx = menu
            .replay_items
            .iter()
            .position(|it| matches!(it.source, crate::menu::ReplayBrowserSource::RbzGhost { .. }))
            .expect("PT-R4-A6-2: ghosts.rbz must expose an RbzGhost entry for LoadReplay [G] test");
        menu.session_auto_gears = Some(true);
        menu.selected_replay_row = gho_idx;
        menu.retail_fe.set_root(RetailPageId::LoadReplay);
        let cmd = handle_retail_key(&mut menu, KeyCode::KeyG, false, false);
        assert!(
            matches!(cmd, MenuCommand::LaunchDrive { .. }),
            "PT-R3-A6-2: LoadReplay [G] on RbzGhost must emit LaunchDrive"
        );
        assert_eq!(
            menu.session_auto_gears, None,
            "PT-R3-A6-2: LoadReplay [G] ghost launch must clear stale session_auto_gears"
        );

        // 13. `PT-R1-A6-1`: `Plugins -> RBR_RX` snaps stale classic `selected_stage` into BTB category 6!
        let btb_stages = filtered_stage_indices(&menu, 6);
        if !btb_stages.is_empty() {
            menu.selected_stage = 0; // classic stage
            menu.retail_fe.set_root(RetailPageId::PluginsList);
            menu.retail_fe.set_selected(RetailPageId::PluginsList, 0);
            let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
            assert_eq!(
                menu.retail_fe.current_page(),
                RetailPageId::QuickRallyStage { category_idx: 6 }
            );
            assert!(
                btb_stages.contains(&menu.selected_stage),
                "PT-R1-A6-1: Plugins -> RBR_RX must snap selected_stage into category 6 (got {})",
                menu.selected_stage
            );
        }

        // 14. `PT-R1-A6-4`: `GarageHub` (`TYRES` -> row 2, `GEARS` -> row 6) & `GarageSuspensionHub` (`CS_GEOMETRY_R` -> row 4).
        menu.retail_fe.set_root(RetailPageId::GarageHub);
        menu.retail_fe.set_selected(RetailPageId::GarageHub, 2);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.selected_setup_row, 2, "PT-R1-A6-4: GarageHub TYRES must select row 2 (TYRE PRESSURE LF)");
        menu.retail_fe.set_root(RetailPageId::GarageHub);
        menu.retail_fe.set_selected(RetailPageId::GarageHub, 4);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.selected_setup_row, 6, "PT-R1-A6-4: GarageHub GEARS must select row 6 (DROP GEAR)");
        menu.retail_fe.set_root(RetailPageId::GarageSuspensionHub);
        menu.retail_fe.set_selected(RetailPageId::GarageSuspensionHub, 3);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.selected_setup_row, 4, "PT-R1-A6-4: GarageSuspensionHub CS_GEOMETRY_R must select row 4 (REAR STEERING ROD)");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn outer_round7_a6_frontend_pacecar_language_ffb_filter_weather_parity() {
        let (mut menu, tmp) = make_retail_menu("outer_r7_a6_fe");

        // 1. `A6-O7-7`: `OptionsForceFeedback` (`FE[120]`) caps `STRENGTH` at 100% (`1.0`, 20 steps of 0.05)
        //    and normalizes slider `fill_01 = gain.clamp(0.0, 1.0)`.
        menu.ffb_settings.gain = 0.95;
        menu.retail_fe.set_root(RetailPageId::OptionsForceFeedback);
        menu.retail_fe.set_selected(RetailPageId::OptionsForceFeedback, 1);
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        assert!(
            (menu.ffb_settings.gain - 1.0).abs() < 1e-4,
            "A6-O7-7: OptionsForceFeedback STRENGTH must cap at 1.0, got {}",
            menu.ffb_settings.gain
        );
        let ffb_view = build_retail_frontend_view(&menu, None);
        assert_eq!(ffb_view.items[1].value_text.trim(), "100%");
        assert!(
            matches!(ffb_view.items[1].kind, RetailMenuItemKind::Slider { fill_01 } if (fill_01 - 1.0).abs() < 1e-4),
            "A6-O7-7: 100% STRENGTH slider fill_01 must equal 1.0, got {:?}",
            ffb_view.items[1].kind
        );

        // 2. `A6-O7-8`: `OptionsScreen` `LANGUAGE` (`FE[1]`) mutates UI `locale_code` ONLY;
        //    `OptionsPacenotes` `LANGUAGE` (`FE[124]`) pushes `OptionsPacenoteLanguage` and mutates
        //    `speech_locale_code` ONLY, persisting `[UI] speech_language` independently.
        menu.set_locale(LocaleCode::Eng);
        menu.set_speech_locale(LocaleCode::Eng);
        menu.retail_fe.set_root(RetailPageId::OptionsScreen);
        menu.retail_fe.set_selected(RetailPageId::OptionsScreen, 3);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::OptionsLanguage);
        let ger_idx = LocaleCode::ALL.iter().position(|&c| c == LocaleCode::Ger).unwrap();
        menu.retail_fe.set_selected(RetailPageId::OptionsLanguage, ger_idx);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.locale_code, LocaleCode::Ger);
        assert_eq!(
            menu.speech_locale_code,
            LocaleCode::Eng,
            "A6-O7-8: changing UI language on FE[111] must NOT mutate co-driver speech_locale_code"
        );

        menu.retail_fe.set_root(RetailPageId::OptionsPacenotes);
        menu.retail_fe.set_selected(RetailPageId::OptionsPacenotes, 8);
        let pn_view = build_retail_frontend_view(&menu, None);
        assert_eq!(
            pn_view.items[8].value_text,
            LocaleCode::Eng.native_label(),
            "A6-O7-8: FE[124] row 8 must display speech_locale_code, not UI locale_code"
        );
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.retail_fe.current_page(), RetailPageId::OptionsPacenoteLanguage);
        let fre_idx = LocaleCode::ALL.iter().position(|&c| c == LocaleCode::Fre).unwrap();
        menu.retail_fe.set_selected(RetailPageId::OptionsPacenoteLanguage, fre_idx);
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(menu.speech_locale_code, LocaleCode::Fre);
        assert_eq!(
            menu.locale_code,
            LocaleCode::Ger,
            "A6-O7-8: changing Pacenotes speech language must NOT mutate UI locale_code"
        );
        // `R1-A6-1`: `OptionsScreen` (`FE[111]`) row 3 MUST display UI `locale_code`, NOT `speech_locale_code`!
        menu.retail_fe.set_root(RetailPageId::OptionsScreen);
        let screen_view = build_retail_frontend_view(&menu, None);
        assert_eq!(
            screen_view.items[3].value_text,
            LocaleCode::Ger.native_label(),
            "R1-A6-1: FE[111] OptionsScreen Language row must display UI locale_code (Ger), not speech_locale_code (Fre)"
        );
        let reloaded = LauncherMenu::new(&menu.game_root, tmp.clone(), None, None, "dry", false, true);
        assert_eq!(reloaded.locale_code, LocaleCode::Ger);
        assert_eq!(
            reloaded.speech_locale_code,
            LocaleCode::Fre,
            "A6-O7-8: controls.ini must persist speech_language independently of UI language"
        );

        // 3. `A6-O7-9`: `QuickRallyWeather` (`FE[10]`) stores `QuickWeatherSelection` for `0x004aab40`.
        menu.retail_fe.set_root(RetailPageId::QuickRallyWeather);
        menu.retail_fe.set_selected(RetailPageId::QuickRallyWeather, 2); // W_BAD
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(
            menu.quick_rally_weather_choice,
            Some(rbr_gameplay::QuickWeatherSelection::Bad)
        );
        menu.retail_fe.set_root(RetailPageId::QuickRallyWeather);
        menu.retail_fe.set_selected(RetailPageId::QuickRallyWeather, 1); // W_RANDOM
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(
            menu.quick_rally_weather_choice,
            Some(rbr_gameplay::QuickWeatherSelection::Random)
        );

        // 4. `A6-O7-10` + `R1-A6-3`: `FE[12]` `LOAD PACECAR` opens `LoadPacecar` (`FE[126]`), filters
        //    strictly to pacecars matching the selected stage, supports `RbzRpl` (`Ghosts/demo1.rpl`),
        //    clears stale pacecar on stage switch, and preserves `session_auto_gears` & `quick_rally_damage`.
        menu.refresh_replay_browser();
        if let Some(rpl_item_idx) = menu
            .replay_items
            .iter()
            .position(|it| matches!(it.source, crate::menu::ReplayBrowserSource::RbzRpl { .. }))
            && let Some(rpl_tid) = menu.replay_items[rpl_item_idx].stage_id
            && let Some(rpl_stage_idx) = menu
                .catalog
                .stages
                .iter()
                .position(|s| stage_track_id(s) == Some(rpl_tid))
        {
            menu.set_selected_stage(rpl_stage_idx);
            menu.selected_pacecar = None;
            menu.session_auto_gears = Some(true);
            menu.quick_rally_damage = 1; // Safe
            menu.retail_fe.set_root(RetailPageId::QuickRallySetup);
            menu.retail_fe.set_selected(RetailPageId::QuickRallySetup, 3); // LOAD PACECAR
            let cmd_open = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
            assert!(matches!(cmd_open, MenuCommand::None));
            assert_eq!(menu.retail_fe.current_page(), RetailPageId::LoadPacecar);
            let matching = menu.pacecar_indices_for_selected_stage();
            let pc_view = build_retail_frontend_view(&menu, None);
            assert_eq!(
                pc_view.items.len(),
                matching.len(),
                "R1-A6-3: FE[126] must filter items strictly to selected stage #{rpl_tid}"
            );
            assert!(
                pc_view.items.len() < menu.replay_items.len(),
                "R1-A6-3: FE[126] filtered count ({}) must exclude other stages ({})",
                pc_view.items.len(),
                menu.replay_items.len()
            );
            let rpl_pos_in_filtered = matching
                .iter()
                .position(|&ri| ri == rpl_item_idx)
                .expect("demo1.rpl must appear in LoadPacecar for its own stage");
            menu.retail_fe
                .set_selected(RetailPageId::LoadPacecar, rpl_pos_in_filtered);
            let cmd_pick = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
            assert!(
                matches!(cmd_pick, MenuCommand::None),
                "A6-O7-10: FE[126] Enter must select pacecar and return to FE[12], not launch replay"
            );
            assert_eq!(menu.retail_fe.current_page(), RetailPageId::QuickRallySetup);
            assert!(menu.active_pacecar_for_selected_stage().is_some());
            let setup_view = build_retail_frontend_view(&menu, None);
            assert!(
                !setup_view.items[3].value_text.is_empty(),
                "A6-O7-10: FE[12] LOAD PACECAR row must show chosen pacecar label"
            );
            assert_eq!(menu.session_auto_gears, Some(true));
            assert_eq!(menu.quick_rally_damage, 1);
            // Launching Quick Rally with `RbzRpl` pacecar MUST pass its `ghosts.rbz` entry path, not discard it!
            let cmd_drive = menu.launch_current_stage_with_mode(ActiveRunMode::SingleStage);
            match cmd_drive {
                MenuCommand::LaunchDrive { ghost_replay, .. } => {
                    assert!(
                        ghost_replay
                            .as_ref()
                            .is_some_and(|p| p.to_string_lossy().to_ascii_lowercase().ends_with(".rpl")),
                        "R1-A6-3: RbzRpl pacecar must launch as ghost_replay .rpl, got {ghost_replay:?}"
                    );
                }
                other => panic!("expected LaunchDrive, got {other:?}"),
            }
            // Changing stage MUST clear `selected_pacecar` (`R1-A6-3`).
            let alt_stage = (rpl_stage_idx + 1) % menu.catalog.stages.len();
            menu.set_selected_stage(alt_stage);
            assert!(
                menu.selected_pacecar.is_none() && menu.active_pacecar_for_selected_stage().is_none(),
                "R1-A6-3: switching stage must clear stale selected_pacecar"
            );
        }

        // 4b. `R1-A6-4`: Hotseat `FE[57]` displays `W_NICE`/`W_RANDOM`/`W_BAD`, edits `hotseat_weather_choice`
        //     independently of `quick_rally_weather_choice`, and `MainMenu` / Legacy Tab 1 clear stale QR choice.
        menu.set_locale(LocaleCode::Eng);
        menu.quick_rally_weather_choice = Some(rbr_gameplay::QuickWeatherSelection::Bad);
        menu.hotseat_weather_choice = rbr_gameplay::QuickWeatherSelection::Nice;
        menu.retail_fe.set_root(RetailPageId::MultiplayerHub);
        let hs_view0 = build_retail_frontend_view(&menu, None);
        let wx_row = hs_view0.items.len() - 1;
        assert_eq!(
            hs_view0.items[wx_row].value_text,
            menu.quick_weather_label(rbr_gameplay::QuickWeatherSelection::Nice),
            "R1-A6-4: FE[57] Hotseat Weather must display retail W_NICE label"
        );
        menu.retail_fe.set_selected(RetailPageId::MultiplayerHub, wx_row);
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowRight, false, false);
        assert_eq!(
            menu.hotseat_weather_choice,
            rbr_gameplay::QuickWeatherSelection::Random
        );
        assert_eq!(
            menu.quick_rally_weather_choice,
            Some(rbr_gameplay::QuickWeatherSelection::Bad),
            "R1-A6-4: cycling Hotseat weather must not mutate quick_rally_weather_choice"
        );
        let hs_view1 = build_retail_frontend_view(&menu, None);
        assert_eq!(
            hs_view1.items[wx_row].value_text,
            menu.quick_weather_label(rbr_gameplay::QuickWeatherSelection::Random),
            "R1-A6-4: FE[57] Hotseat Weather must display retail W_RANDOM label"
        );
        // Entering from MainMenu clears stale Quick Rally weather choice (`RBR!0x005abed8..0x005abf23`).
        menu.retail_fe.set_root(RetailPageId::MainMenu);
        menu.retail_fe.set_selected(RetailPageId::MainMenu, 5); // Driver Profile
        let _ = handle_retail_key(&mut menu, KeyCode::Enter, false, false);
        assert_eq!(
            menu.quick_rally_weather_choice, None,
            "R1-A6-4: leaving MainMenu into another mode must clear stale quick_rally_weather_choice"
        );

        // 5. `A6-O7-13`: `OptionsFilterEditor` (`FE[116]`) enforces retail `2.0..=10.0` floor on
        //    Steer & Pedal `I_RISERATE`/`I_FALLRATE` and normalizes `fill_01 = (val - 2.0) / 8.0`.
        menu.input_filter.steer_digital.rise_rate = 2.0;
        menu.input_filter.throttle_axis.fall_rate = 2.0;
        menu.retail_fe
            .set_root(RetailPageId::OptionsFilterEditor { channel: FilterChannel::Steer });
        menu.retail_fe.set_selected(
            RetailPageId::OptionsFilterEditor { channel: FilterChannel::Steer },
            4,
        );
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowLeft, false, false);
        assert!(
            (menu.input_filter.steer_digital.rise_rate - 2.0).abs() < 1e-4,
            "A6-O7-13: Steer I_RISERATE must floor at 2.0, got {}",
            menu.input_filter.steer_digital.rise_rate
        );
        let steer_view = build_retail_frontend_view(&menu, None);
        assert!(
            matches!(steer_view.items[4].kind, RetailMenuItemKind::Slider { fill_01 } if fill_01.abs() < 1e-4),
            "A6-O7-13: Steer I_RISERATE=2.0 fill_01 must be 0.0, got {:?}",
            steer_view.items[4].kind
        );
        menu.retail_fe
            .set_root(RetailPageId::OptionsFilterEditor { channel: FilterChannel::Throttle });
        menu.retail_fe.set_selected(
            RetailPageId::OptionsFilterEditor { channel: FilterChannel::Throttle },
            3,
        );
        let _ = handle_retail_key(&mut menu, KeyCode::ArrowLeft, false, false);
        assert!(
            (menu.input_filter.throttle_axis.fall_rate - 2.0).abs() < 1e-4,
            "A6-O7-13: Pedal I_FALLRATE must floor at 2.0, got {}",
            menu.input_filter.throttle_axis.fall_rate
        );
        let pedal_view = build_retail_frontend_view(&menu, None);
        assert!(
            matches!(pedal_view.items[3].kind, RetailMenuItemKind::Slider { fill_01 } if fill_01.abs() < 1e-4),
            "A6-O7-13: Pedal I_FALLRATE=2.0 fill_01 must be 0.0, got {:?}",
            pedal_view.items[3].kind
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
