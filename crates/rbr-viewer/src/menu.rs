//! Multi-tab native GPU Launcher, Championship Rally & Service Park, Rally School,
//! Car Setup Garage (`.lsp` + `r_*.lsp`), Controls/FFB Calibration, and Replay/Ghost Browser.

use std::fs;
use std::path::{Path, PathBuf};

use rbr_formats::catalog::{CatalogCar, CatalogStage, GameCatalog, StageFormatKind};
use rbr_formats::ini::{IniDoc, InputFilterConfig};
use rbr_formats::locale::LocaleStringTable;
use rbr_formats::lsp::LspDocument;
use rbr_formats::replay::{GhoGhostFile, ReplayRecording, RplReplayFile, StageRecord, StageRecordBook};
use rbr_formats::season::{AiDriverRoster, RepairPartTree, SeasonData, StageParTimes};
use rbr_formats::setup::{CarSetupDoc, CarSetupRanges};
use rbr_formats::vfs::{RbrVfs, list_rbz_entries, read_rbz_entry};
use rbr_gameplay::{
    RallyCampaign, RallySchoolCurriculum, SchoolMedal, format_stage_time,
};
use rbr_physics::{
    FfbSettings, StageSurface, VehicleDamageState, resolve_physics_for_car,
};
use rbr_render::{
    MenuCarItem, MenuDetailLine, MenuFocusPane, MenuOverlayState, MenuPanelRow, MenuPanelView,
    MenuStageItem, MenuTab, MenuTone,
};
use winit::keyboard::KeyCode;

/// Result of handling a keypress inside the native multi-tab UI.
#[derive(Debug, Clone)]
pub enum MenuCommand {
    None,
    CloseResume,
    LaunchDrive {
        stage_spec: String,
        car_sgc: String,
        condition: String,
        countdown: bool,
        ghost_replay: Option<PathBuf>,
        ghost_recording: Option<Box<ReplayRecording>>,
        setup_override: Option<Box<CarSetupDoc>>,
        initial_damage: Option<Box<VehicleDamageState>>,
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
    },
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
    pub duration_hint: String,
    pub source: ReplayBrowserSource,
}

/// Active mode context when driving a stage (tracks whether finishes feed Rally or School!).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ActiveRunMode {
    SingleStage,
    RallyCampaign,
    RallySchool { lesson_idx: usize },
}

/// Stateful 6-tab native launcher, campaign, school, garage, controls & replay controller.
pub struct LauncherMenu {
    pub open: bool,
    pub active_tab: MenuTab,
    pub game_root: PathBuf,
    pub catalog: GameCatalog,
    pub records: StageRecordBook,
    pub saves_dir: PathBuf,
    pub selected_stage: usize,
    pub selected_car: usize,
    pub focus: MenuFocusPane,
    pub condition_idx: usize,
    pub countdown_enabled: bool,
    pub ghost_enabled: bool,
    pub status_message: Option<String>,

    // Shipped Pillar #4 datasets
    pub locale: Option<LocaleStringTable>,
    pub season: SeasonData,
    pub par_times: StageParTimes,
    pub ai_roster: AiDriverRoster,

    // [2] Rally & Championship + Service Park
    pub selected_rally_idx: usize,
    pub season_tier: u8,
    pub active_campaign: Option<RallyCampaign>,
    pub selected_service_item: usize,

    // [3] Rally School
    pub school: RallySchoolCurriculum,
    pub selected_lesson: usize,

    // [4] Car Setup Garage
    pub setup_doc: CarSetupDoc,
    pub setup_ranges: CarSetupRanges,
    pub setup_car_key: String,
    pub setup_surface: String,
    pub selected_setup_row: usize,

    // [5] Controls & FFB Calibration
    pub input_filter: InputFilterConfig,
    pub ffb_settings: FfbSettings,
    pub selected_control_row: usize,

    // [6] Replays & Ghosts Browser
    pub replay_items: Vec<ReplayBrowserItem>,
    pub selected_replay_row: usize,

    pub active_run_mode: ActiveRunMode,
}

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
        let locale = LocaleStringTable::load_from_game_root(game_root, "eng").ok();
        let season = SeasonData::load_from_game_root(game_root).unwrap_or_default();
        let par_times = StageParTimes::load_from_misc_rbz(game_root, "Misc/times.ini")
            .unwrap_or_default();
        let ai_roster = AiDriverRoster::load_from_misc_rbz(game_root).unwrap_or_default();

        let mut school = RallySchoolCurriculum::build(locale.as_ref());
        school.load_progress(&saves_dir.join("school.ini"));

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

        let (input_filter, ffb_settings) = load_saved_controls(&saves_dir.join("controls.ini"));

        let mut menu = Self {
            open,
            active_tab: MenuTab::SingleStage,
            game_root: game_root.to_path_buf(),
            catalog,
            records,
            saves_dir,
            selected_stage,
            selected_car,
            focus: MenuFocusPane::Stages,
            condition_idx,
            countdown_enabled,
            ghost_enabled: true,
            status_message: None,
            locale,
            season,
            par_times,
            ai_roster,
            selected_rally_idx: 0,
            season_tier: 1,
            active_campaign: None,
            selected_service_item: 0,
            school,
            selected_lesson: 0,
            setup_doc: CarSetupDoc::default(),
            setup_ranges: CarSetupRanges::default(),
            setup_car_key: String::new(),
            setup_surface: "gravel".to_string(),
            selected_setup_row: 0,
            input_filter,
            ffb_settings,
            selected_control_row: 0,
            replay_items: Vec::new(),
            selected_replay_row: 0,
            active_run_mode: ActiveRunMode::SingleStage,
        };
        menu.reload_setup_for_selected_car();
        menu.refresh_replay_browser();
        menu
    }

    /// Synchronizes Garage `.lsp` setup and `r_*.lsp` ranges to the currently selected car & stage surface.
    pub fn reload_setup_for_selected_car(&mut self) {
        let Some(car) = self.current_car().cloned() else {
            return;
        };
        let surf = self
            .current_stage()
            .map(|s| {
                let h = s.surface_hint.to_ascii_lowercase();
                if h.contains("tarmac") {
                    "tarmac"
                } else if h.contains("snow") {
                    "snow"
                } else {
                    "gravel"
                }
            })
            .unwrap_or("gravel");
        let key = format!("{}::{surf}", car.folder_name);
        if self.setup_car_key == key {
            return;
        }
        self.setup_car_key = key;
        self.setup_surface = surf.to_string();

        if let Ok(vfs) = RbrVfs::open_game_root(&self.game_root)
            && let Ok((_pack_name, src)) =
                resolve_physics_for_car(&self.game_root, Some(&car.sgc_rel_path), None)
        {
            if let Ok(r) = CarSetupRanges::load_for_car(&src, &vfs, surf)
                .or_else(|_| CarSetupRanges::load_for_car(&src, &vfs, "gravel"))
            {
                self.setup_ranges = r;
            }
            if let Ok(d) = CarSetupDoc::load_default_for_car(&src, &vfs, surf)
                .or_else(|_| CarSetupDoc::load_default_for_car(&src, &vfs, "gravel"))
            {
                self.setup_doc = d;
            }
            // If user previously saved a custom `.lsp` for this car+surface, prefer loading it?
            // Keep default loaded so `[L]` loads saved setup explicitly without surprising defaults.
            self.setup_doc.clamp_to_ranges(&self.setup_ranges);
        }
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
                        items.push(ReplayBrowserItem {
                            title: name,
                            format_badge: ext.to_ascii_uppercase(),
                            subtitle: p.to_string_lossy().to_string(),
                            stage_id: None,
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

    #[must_use]
    pub fn saved_setup_path(&self) -> PathBuf {
        let car_slug = self
            .current_car()
            .map_or("car", |c| c.folder_name.as_str())
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect::<String>();
        self.saves_dir
            .join("setups")
            .join(format!("{car_slug}_{}.lsp", self.setup_surface))
    }

    #[must_use]
    pub fn replay_path_for_stage(&self, stage_spec: &str) -> PathBuf {
        let slug: String = stage_spec
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect();
        self.saves_dir.join("replays").join(format!("{slug}.rbrrpl"))
    }

    /// Loads `repair.ini` for the currently selected car (for timed Service Park job calculation).
    #[must_use]
    pub fn load_repair_tree_for_selected_car(&self) -> Option<RepairPartTree> {
        let car = self.current_car()?;
        let vfs = RbrVfs::open_game_root(&self.game_root).ok()?;
        let (_pack, src) =
            resolve_physics_for_car(&self.game_root, Some(&car.sgc_rel_path), None).ok()?;
        let bytes = src.read_file(&vfs, "repair.ini").ok()?;
        RepairPartTree::parse_bytes(&bytes).ok()
    }

    /// Submits a completed stage time and feeds PB book + active Rally Campaign / Rally School!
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
    ) -> (bool, Option<String>) {
        let total_time_s = raw_time_s + penalties_s;
        let is_pb = self.records.submit(StageRecord {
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

        let mut banner_note = None;
        match self.active_run_mode {
            ActiveRunMode::RallyCampaign => {
                let repair_tree = self.load_repair_tree_for_selected_car();
                if let Some(camp) = self.active_campaign.as_mut() {
                    camp.record_player_stage_finish(
                        raw_time_s,
                        penalties_s,
                        damage_after_stage,
                        repair_tree.as_ref(),
                    );
                    let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                    if camp.active_service_park.is_some() {
                        banner_note = Some(
                            "SERVICE PARK OPEN! PRESS [TAB] TO REPAIR CAR".to_string(),
                        );
                        self.active_tab = MenuTab::Rally;
                        self.selected_service_item = 0;
                    } else if camp.rally_finished {
                        banner_note = Some(format!(
                            "RALLY COMPLETE! P{} OVERALL - PRESS [TAB]",
                            camp.player_position()
                        ));
                        self.active_tab = MenuTab::Rally;
                    } else {
                        banner_note = Some(format!(
                            "STAGE DONE (P{}) - PRESS [TAB] FOR NEXT STAGE",
                            camp.player_position()
                        ));
                    }
                }
            }
            ActiveRunMode::RallySchool { lesson_idx } => {
                if let Some(lesson) = self.school.lessons.get_mut(lesson_idx) {
                    let medal = lesson.record_attempt(total_time_s);
                    let code = lesson.code.clone();
                    let bronze = lesson.bronze_time_s;
                    let _ = self.school.save_progress(&self.saves_dir.join("school.ini"));
                    banner_note = Some(match medal {
                        SchoolMedal::None => format!(
                            "SCHOOL {code}: TRY AGAIN (TARGET {})",
                            format_stage_time(bronze)
                        ),
                        m => format!("SCHOOL {code} PASSED: {} MEDAL!", m.label()),
                    });
                }
            }
            ActiveRunMode::SingleStage => {}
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

    /// Resolves a classic stage ID (`10..=88`) to a stage spec in `catalog`.
    #[must_use]
    pub fn stage_spec_for_id(&self, stage_id: u32) -> String {
        let needle = format!("track-{stage_id}_");
        self.catalog
            .stages
            .iter()
            .find(|s| {
                s.spec.to_ascii_lowercase().contains(&needle)
                    || s.spec == stage_id.to_string()
            })
            .or_else(|| self.current_stage())
            .map_or_else(|| format!("Maps/track-{stage_id}_O"), |s| s.spec.clone())
    }

    /// Processes a discrete keypress while the multi-tab overlay is open.
    pub fn handle_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        self.status_message = None;

        // Global tab navigation & escape/resume
        match code {
            KeyCode::Escape => return MenuCommand::Quit,
            KeyCode::Tab if can_resume => {
                self.open = false;
                return MenuCommand::CloseResume;
            }
            KeyCode::Digit1 => {
                self.active_tab = MenuTab::SingleStage;
                return MenuCommand::None;
            }
            KeyCode::Digit2 => {
                self.active_tab = MenuTab::Rally;
                return MenuCommand::None;
            }
            KeyCode::Digit3 => {
                self.active_tab = MenuTab::School;
                return MenuCommand::None;
            }
            KeyCode::Digit4 => {
                self.reload_setup_for_selected_car();
                self.active_tab = MenuTab::Garage;
                return MenuCommand::None;
            }
            KeyCode::Digit5 => {
                self.active_tab = MenuTab::Controls;
                return MenuCommand::None;
            }
            KeyCode::Digit6 => {
                self.refresh_replay_browser();
                self.active_tab = MenuTab::Replays;
                return MenuCommand::None;
            }
            KeyCode::BracketLeft => {
                self.active_tab = self.active_tab.prev();
                if self.active_tab == MenuTab::Garage {
                    self.reload_setup_for_selected_car();
                } else if self.active_tab == MenuTab::Replays {
                    self.refresh_replay_browser();
                }
                return MenuCommand::None;
            }
            KeyCode::BracketRight => {
                self.active_tab = self.active_tab.next();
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
            MenuTab::Garage => self.handle_garage_key(code),
            MenuTab::Controls => self.handle_controls_key(code),
            MenuTab::Replays => self.handle_replays_key(code),
        }
    }

    fn handle_single_stage_key(&mut self, code: KeyCode) -> MenuCommand {
        match code {
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                self.focus = MenuFocusPane::Stages;
                MenuCommand::None
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                self.focus = MenuFocusPane::Cars;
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
                if let (Some(st), Some(car)) =
                    (self.current_stage().cloned(), self.current_car().cloned())
                {
                    self.reload_setup_for_selected_car();
                    self.active_run_mode = ActiveRunMode::SingleStage;
                    let stage_spec = st.spec;
                    let car_sgc = car.sgc_rel_path;
                    let ghost_replay = if self.ghost_enabled {
                        self.pb_replay_for_selected_stage()
                    } else {
                        None
                    };
                    let condition = CONDITIONS[self.condition_idx].to_string();
                    let countdown = self.countdown_enabled;
                    let setup_override = Some(Box::new(self.setup_doc.clone()));
                    self.open = false;
                    MenuCommand::LaunchDrive {
                        stage_spec,
                        car_sgc,
                        condition,
                        countdown,
                        ghost_replay,
                        ghost_recording: None,
                        setup_override,
                        initial_damage: None,
                    }
                } else {
                    self.status_message = Some("SELECT BOTH A STAGE AND A CAR".to_string());
                    MenuCommand::None
                }
            }
            _ => MenuCommand::None,
        }
    }

    fn handle_rally_key(&mut self, code: KeyCode) -> MenuCommand {
        // If a Service Park session is active, operate on the repair checklist!
        if let Some(camp) = self.active_campaign.as_mut()
            && let Some(sp) = camp.active_service_park.as_mut()
        {
            match code {
                KeyCode::ArrowUp | KeyCode::KeyW => {
                    self.selected_service_item = self.selected_service_item.saturating_sub(1);
                }
                KeyCode::ArrowDown | KeyCode::KeyS => {
                    if !sp.items.is_empty() {
                        self.selected_service_item =
                            (self.selected_service_item + 1).min(sp.items.len() - 1);
                    }
                }
                KeyCode::Space | KeyCode::ArrowLeft | KeyCode::ArrowRight => {
                    sp.toggle_item(self.selected_service_item);
                }
                KeyCode::Enter => {
                    let pen = camp.commit_service_park();
                    let _ = camp.save_summary(&self.saves_dir.join("campaign.ini"));
                    self.status_message = Some(if pen > 0.0 {
                        format!("REPAIRS COMPLETE! OVERTIME PENALTY: +{pen:.0}S")
                    } else {
                        "ALL REPAIRS FINISHED WITHIN SERVICE WINDOW!".to_string()
                    });
                }
                _ => {}
            }
            return MenuCommand::None;
        }

        // Otherwise browse Championship rallies or launch current campaign stage!
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                if self.active_campaign.is_none() {
                    self.selected_rally_idx = self.selected_rally_idx.saturating_sub(1);
                }
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                if self.active_campaign.is_none() && !self.season.rallies.is_empty() {
                    self.selected_rally_idx =
                        (self.selected_rally_idx + 1).min(self.season.rallies.len() - 1);
                }
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                if self.active_campaign.is_none() {
                    self.season_tier = if self.season_tier <= 1 { 3 } else { self.season_tier - 1 };
                }
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                if self.active_campaign.is_none() {
                    self.season_tier = if self.season_tier >= 3 { 1 } else { self.season_tier + 1 };
                }
            }
            KeyCode::KeyN | KeyCode::Backspace => {
                self.active_campaign = None;
                self.status_message = Some("SELECT A CHAMPIONSHIP RALLY TO BEGIN".to_string());
            }
            KeyCode::Enter | KeyCode::Space => {
                if self.active_campaign.as_ref().is_some_and(|c| c.rally_finished) {
                    // Advance to next rally in the 6-rally Championship season!
                    let next_idx = (self.selected_rally_idx + 1) % self.season.rallies.len().max(1);
                    self.selected_rally_idx = next_idx;
                    self.active_campaign = None;
                }
                if self.active_campaign.is_none() {
                    self.active_campaign = RallyCampaign::from_season_index(
                        &self.season,
                        self.selected_rally_idx,
                        self.season_tier,
                        &self.catalog,
                        &self.par_times,
                        self.ai_roster.clone(),
                        "Player",
                    );
                }
                if let (Some(camp), Some(car)) = (self.active_campaign.as_ref(), self.current_car())
                    && let Some(st) = camp.current_stage().cloned()
                {
                    let damage = camp.persistent_damage;
                    let car_sgc = car.sgc_rel_path.clone();
                    self.active_run_mode = ActiveRunMode::RallyCampaign;
                    self.open = false;
                    return MenuCommand::LaunchDrive {
                        stage_spec: st.stage_spec,
                        car_sgc,
                        condition: st.condition,
                        countdown: self.countdown_enabled,
                        ghost_replay: None,
                        ghost_recording: None,
                        setup_override: Some(Box::new(self.setup_doc.clone())),
                        initial_damage: Some(Box::new(damage)),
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
                self.selected_lesson = self.selected_lesson.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                if !self.school.lessons.is_empty() {
                    self.selected_lesson =
                        (self.selected_lesson + 1).min(self.school.lessons.len() - 1);
                }
            }
            KeyCode::KeyG => {
                self.ghost_enabled = !self.ghost_enabled;
            }
            KeyCode::Enter | KeyCode::Space => {
                let Some(lesson) = self.school.lessons.get(self.selected_lesson).cloned() else {
                    return MenuCommand::None;
                };
                let Some(car) = self.current_car().cloned() else {
                    return MenuCommand::None;
                };
                let stage_spec = self.stage_spec_for_id(lesson.stage_id);
                // Load authentic `Physics/school/*.lsp` setup from `physics.rbz`!
                let setup_override = read_rbz_entry(
                    &self.game_root.join("physics.rbz"),
                    &lesson.school_setup_entry,
                )
                .ok()
                .and_then(|b| LspDocument::parse_bytes(&b).ok())
                .and_then(|d| CarSetupDoc::from_lsp(&d, &lesson.code).ok())
                .map(Box::new);

                // Load authentic instructor `.gho` ghost from `ghosts.rbz` when Ghost is enabled!
                let ghost_recording = if self.ghost_enabled {
                    lesson.ghost_rbz_entry.as_deref().and_then(|entry| {
                        let bytes =
                            read_rbz_entry(&self.game_root.join("ghosts.rbz"), entry).ok()?;
                        let gho = GhoGhostFile::parse(&bytes).ok()?;
                        Some(Box::new(
                            gho.to_replay_recording(&stage_spec, &car.sgc_rel_path),
                        ))
                    })
                } else {
                    None
                };

                self.active_run_mode = ActiveRunMode::RallySchool {
                    lesson_idx: self.selected_lesson,
                };
                self.open = false;
                return MenuCommand::LaunchDrive {
                    stage_spec,
                    car_sgc: car.sgc_rel_path,
                    condition: "dry".to_string(),
                    countdown: self.countdown_enabled,
                    ghost_replay: None,
                    ghost_recording,
                    setup_override,
                    initial_damage: None,
                };
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn handle_garage_key(&mut self, code: KeyCode) -> MenuCommand {
        const GARAGE_ROWS: usize = 16;
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_setup_row = self.selected_setup_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_setup_row = (self.selected_setup_row + 1).min(GARAGE_ROWS - 1);
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                self.nudge_setup_row(self.selected_setup_row, -1);
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                self.nudge_setup_row(self.selected_setup_row, 1);
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            KeyCode::PageUp => {
                self.nudge_setup_row(self.selected_setup_row, -5);
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            KeyCode::PageDown => {
                self.nudge_setup_row(self.selected_setup_row, 5);
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            KeyCode::KeyF => {
                // Save authentic RBR `.lsp` setup to disk!
                let path = self.saved_setup_path();
                match self.setup_doc.save_to_file(&path) {
                    Ok(()) => {
                        self.status_message = Some(format!("SAVED SETUP: {}", path.display()));
                    }
                    Err(e) => {
                        self.status_message = Some(format!("SAVE FAILED: {e}"));
                    }
                }
            }
            KeyCode::KeyL => {
                let path = self.saved_setup_path();
                match CarSetupDoc::load_from_file(&path) {
                    Ok(mut loaded) => {
                        loaded.clamp_to_ranges(&self.setup_ranges);
                        self.setup_doc = loaded;
                        self.status_message = Some(format!("LOADED SETUP: {}", path.display()));
                        return MenuCommand::ApplyLiveSetup {
                            setup: Box::new(self.setup_doc.clone()),
                        };
                    }
                    Err(_) => {
                        self.status_message =
                            Some(format!("NO SAVED SETUP AT {}", path.display()));
                    }
                }
            }
            KeyCode::KeyR => {
                self.setup_car_key.clear();
                self.reload_setup_for_selected_car();
                self.status_message = Some("RESET TO CAR DEFAULT D_*.LSP SETUP".to_string());
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            KeyCode::Enter => {
                self.open = false;
                return MenuCommand::ApplyLiveSetup {
                    setup: Box::new(self.setup_doc.clone()),
                };
            }
            _ => {}
        }
        MenuCommand::None
    }

    fn nudge_setup_row(&mut self, row: usize, delta: i32) {
        let r = &self.setup_ranges;
        let s = &mut self.setup_doc;
        match row {
            0 => {
                let v = r.corners[0]
                    .spring_stiffness
                    .nudge(s.corners[0].spring_stiffness, delta);
                s.corners[0].spring_stiffness = v;
                s.corners[1].spring_stiffness = v;
            }
            1 => {
                let v = r.corners[2]
                    .spring_stiffness
                    .nudge(s.corners[2].spring_stiffness, delta);
                s.corners[2].spring_stiffness = v;
                s.corners[3].spring_stiffness = v;
            }
            2 => {
                let v = r.corners[0]
                    .damping_bump
                    .nudge(s.corners[0].damping_bump, delta);
                s.corners[0].damping_bump = v;
                s.corners[1].damping_bump = v;
            }
            3 => {
                let v = r.corners[0]
                    .damping_rebound
                    .nudge(s.corners[0].damping_rebound, delta);
                s.corners[0].damping_rebound = v;
                s.corners[1].damping_rebound = v;
            }
            4 => {
                let v = r.corners[2]
                    .damping_bump
                    .nudge(s.corners[2].damping_bump, delta);
                s.corners[2].damping_bump = v;
                s.corners[3].damping_bump = v;
            }
            5 => {
                let v = r.corners[2]
                    .damping_rebound
                    .nudge(s.corners[2].damping_rebound, delta);
                s.corners[2].damping_rebound = v;
                s.corners[3].damping_rebound = v;
            }
            6 => {
                s.front_roll_bar_stiffness = r
                    .front_roll_bar
                    .nudge(s.front_roll_bar_stiffness, delta);
            }
            7 => {
                s.rear_roll_bar_stiffness =
                    r.rear_roll_bar.nudge(s.rear_roll_bar_stiffness, delta);
            }
            8 => {
                let v = r.corners[0]
                    .wheel_axis_inclination
                    .nudge(s.corners[0].wheel_axis_inclination, delta * 3);
                s.corners[0].wheel_axis_inclination = v;
                s.corners[1].wheel_axis_inclination = v;
            }
            9 => {
                s.max_brake_pressure_front = r
                    .front_brake_pressure
                    .nudge(s.max_brake_pressure_front, delta * 5);
            }
            10 => {
                s.max_brake_pressure_rear = r
                    .rear_brake_pressure
                    .nudge(s.max_brake_pressure_rear, delta * 5);
            }
            11 => {
                s.handbrake_pct_ngp = r.handbrake_pct.nudge(s.handbrake_pct_ngp, delta * 2);
            }
            12 => {
                s.center_diff_max_torque = r
                    .center_diff_torque
                    .nudge(s.center_diff_max_torque, delta * 5);
            }
            13 => {
                let cur = s.bumpstop_stiffness_front_ngp.unwrap_or(250_000.0);
                s.bumpstop_stiffness_front_ngp = Some(r.bumpstop_stiffness_front.nudge(cur, delta));
            }
            14 => {
                let v = r.corners[0]
                    .tyre_pressure
                    .nudge(s.corners[0].tyre_pressure_pa, delta * 5);
                for c in &mut s.corners {
                    c.tyre_pressure_pa = v;
                }
            }
            15 => {
                s.engine_features_ngp ^= 1;
            }
            _ => {}
        }
    }

    fn handle_controls_key(&mut self, code: KeyCode) -> MenuCommand {
        const CONTROL_ROWS: usize = 10;
        match code {
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.selected_control_row = self.selected_control_row.saturating_sub(1);
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.selected_control_row = (self.selected_control_row + 1).min(CONTROL_ROWS - 1);
            }
            KeyCode::ArrowLeft | KeyCode::KeyA | KeyCode::ArrowRight | KeyCode::KeyD => {
                let dir = if matches!(code, KeyCode::ArrowRight | KeyCode::KeyD) {
                    1.0f32
                } else {
                    -1.0f32
                };
                match self.selected_control_row {
                    0 => {
                        self.input_filter.steer_digital.rise_rate =
                            (self.input_filter.steer_digital.rise_rate + dir * 0.25).clamp(0.5, 10.0);
                    }
                    1 => {
                        self.input_filter.steer_digital.fall_rate =
                            (self.input_filter.steer_digital.fall_rate + dir * 0.25).clamp(0.5, 12.0);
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
                        self.ffb_settings.gain =
                            (self.ffb_settings.gain + dir * 0.05).clamp(0.0, 1.5);
                    }
                    5 => {
                        self.ffb_settings.sensitivity_tarmac_pct =
                            (self.ffb_settings.sensitivity_tarmac_pct + dir * 5.0)
                                .clamp(25.0, 250.0);
                    }
                    6 => {
                        self.ffb_settings.sensitivity_gravel_pct =
                            (self.ffb_settings.sensitivity_gravel_pct + dir * 5.0)
                                .clamp(25.0, 250.0);
                    }
                    7 => {
                        self.ffb_settings.sensitivity_snow_pct =
                            (self.ffb_settings.sensitivity_snow_pct + dir * 5.0).clamp(25.0, 250.0);
                    }
                    8 => {
                        self.ffb_settings.deadzone =
                            (self.ffb_settings.deadzone + dir * 0.01).clamp(0.0, 0.25);
                    }
                    9 => {
                        self.ffb_settings.invert = !self.ffb_settings.invert;
                    }
                    _ => {}
                }
                return MenuCommand::ApplyLiveControls {
                    filter: self.input_filter,
                    ffb: self.ffb_settings,
                };
            }
            KeyCode::KeyF => {
                let path = self.saves_dir.join("controls.ini");
                match save_controls(&path, &self.input_filter, &self.ffb_settings) {
                    Ok(()) => {
                        self.status_message = Some(format!("SAVED CONTROLS: {}", path.display()));
                    }
                    Err(e) => {
                        self.status_message = Some(format!("SAVE FAILED: {e}"));
                    }
                }
            }
            KeyCode::KeyR => {
                self.input_filter = InputFilterConfig::default();
                self.ffb_settings = FfbSettings::default();
                self.status_message = Some("RESET CONTROLS & FFB TO DEFAULTS".to_string());
                return MenuCommand::ApplyLiveControls {
                    filter: self.input_filter,
                    ffb: self.ffb_settings,
                };
            }
            KeyCode::Enter => {
                self.open = false;
                return MenuCommand::ApplyLiveControls {
                    filter: self.input_filter,
                    ffb: self.ffb_settings,
                };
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
                            if let (Some(st), Some(car)) =
                                (self.current_stage().cloned(), self.current_car().cloned())
                            {
                                self.open = false;
                                return MenuCommand::LaunchDrive {
                                    stage_spec: st.spec,
                                    car_sgc: car.sgc_rel_path,
                                    condition: CONDITIONS[self.condition_idx].to_string(),
                                    countdown: self.countdown_enabled,
                                    ghost_replay: Some(p),
                                    ghost_recording: None,
                                    setup_override: Some(Box::new(self.setup_doc.clone())),
                                    initial_damage: None,
                                };
                            }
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
                                let rec = gho.to_replay_recording(&stage_spec, &car_sgc);
                                self.open = false;
                                if as_ghost {
                                    return MenuCommand::LaunchDrive {
                                        stage_spec,
                                        car_sgc,
                                        condition: "dry".to_string(),
                                        countdown: self.countdown_enabled,
                                        ghost_replay: None,
                                        ghost_recording: Some(Box::new(rec)),
                                        setup_override: Some(Box::new(self.setup_doc.clone())),
                                        initial_damage: None,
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
                    self.selected_stage = next as usize;
                    self.reload_setup_for_selected_car();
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
        let stages = self
            .catalog
            .stages
            .iter()
            .map(|s| {
                let pb_text = self
                    .records
                    .get(&s.spec)
                    .map(|r| format!("PB {}", format_stage_time(r.best_time_s)));
                let length_text = if s.length_km > 0.05 {
                    format!("{:.1} KM", s.length_km)
                } else {
                    "-".to_string()
                };
                MenuStageItem {
                    name: s.display_name.clone(),
                    surface: s.surface_hint.clone(),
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
                tag: "NGP7".to_string(),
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

        MenuOverlayState {
            active_tab: self.active_tab,
            stages,
            cars,
            selected_stage: self.selected_stage,
            selected_car: self.selected_car,
            focus: self.focus,
            condition_label: CONDITIONS[self.condition_idx].to_ascii_uppercase(),
            countdown_enabled: self.countdown_enabled,
            ghost_enabled: self.ghost_enabled,
            has_pb_replay: self.pb_replay_for_selected_stage().is_some(),
            status_message: self.status_message.clone(),
            panel,
        }
    }

    fn build_rally_panel(&self) -> MenuPanelView {
        // Active Service Park view!
        if let Some(camp) = &self.active_campaign
            && let Some(sp) = &camp.active_service_park
        {
            let used_s = sp.selected_repair_time_s();
            let allowed_s = sp.allowed_seconds();
            let penalty_s = sp.overtime_penalty_s();
            let fill = (used_s / allowed_s.max(1.0)).clamp(0.0, 1.0);
            let gauge_tone = if penalty_s > 0.0 {
                MenuTone::Danger
            } else if fill > 0.75 {
                MenuTone::Warning
            } else {
                MenuTone::Good
            };
            let left_rows: Vec<MenuPanelRow> = if sp.items.is_empty() {
                vec![MenuPanelRow {
                    label: "CAR UNDAMAGED - NO REPAIRS NEEDED".to_string(),
                    value_text: "00:00".to_string(),
                    badge: Some("OK".to_string()),
                    badge_tone: MenuTone::Good,
                    bar_01: None,
                    checked: None,
                }]
            } else {
                sp.items
                    .iter()
                    .map(|it| MenuPanelRow {
                        label: it.part_name.to_ascii_uppercase(),
                        value_text: format!("{:.0}% | {:.0}S", it.damage_01 * 100.0, it.repair_time_s),
                        badge: None,
                        badge_tone: if it.damage_01 > 0.6 {
                            MenuTone::Danger
                        } else {
                            MenuTone::Warning
                        },
                        bar_01: Some(it.damage_01),
                        checked: Some(it.selected),
                    })
                    .collect()
            };

            let mut right_lines = vec![
                MenuDetailLine {
                    left: format!("RALLY: {}", camp.title.to_ascii_uppercase()),
                    right: format!("P{} OVERALL", camp.player_position()),
                    tone: MenuTone::Heading,
                },
                MenuDetailLine {
                    left: "ALLOWED SERVICE TIME".to_string(),
                    right: format!("{} MIN", sp.allowed_minutes),
                    tone: MenuTone::Normal,
                },
                MenuDetailLine {
                    left: "SELECTED WORKLOAD".to_string(),
                    right: format!("{:.1} MIN ({:.0}S)", used_s / 60.0, used_s),
                    tone: gauge_tone,
                },
                MenuDetailLine {
                    left: "OVERTIME PENALTY (10S/MIN)".to_string(),
                    right: if penalty_s > 0.0 {
                        format!("+{penalty_s:.0}S")
                    } else {
                        "NONE".to_string()
                    },
                    tone: if penalty_s > 0.0 {
                        MenuTone::Danger
                    } else {
                        MenuTone::Good
                    },
                },
                MenuDetailLine {
                    left: "MECHANIC REPAIR.INI MULTIPLIER".to_string(),
                    right: format!("TIER {} / DMG {}", sp.skill_tier + 1, sp.damage_level + 1),
                    tone: MenuTone::Muted,
                },
            ];
            for (rank, st) in camp.standings.iter().take(6).enumerate() {
                right_lines.push(MenuDetailLine {
                    left: format!("{}. {}", rank + 1, st.driver_name.to_ascii_uppercase()),
                    right: format_stage_time(st.total_time_s),
                    tone: if st.is_player {
                        MenuTone::Heading
                    } else {
                        MenuTone::Normal
                    },
                });
            }

            let joblist_title = self
                .locale
                .as_ref()
                .and_then(|l| l.get("SERV_JOBLIST"))
                .unwrap_or("JOB LIST")
                .to_ascii_uppercase();
            return MenuPanelView {
                header_right: format!("SERVICE PARK // {} MIN WINDOW", sp.allowed_minutes),
                left_title: format!("SERVICE PARK {joblist_title} (SPACE TO TOGGLE)"),
                left_rows,
                selected_row: self.selected_service_item,
                right_title: "SERVICE CLOCK & STANDINGS".to_string(),
                right_lines,
                right_gauge: Some((
                    format!(
                        "SERVICE CLOCK: {:.1} / {} MIN",
                        used_s / 60.0,
                        sp.allowed_minutes
                    ),
                    fill,
                    gauge_tone,
                )),
                footer_summary: format!(
                    "SERVICE PARK AFTER SS{}  |  SELECTED: {:.1} MIN  |  PENALTY: +{:.0}S",
                    sp.completed_stage_index + 1,
                    used_s / 60.0,
                    penalty_s
                ),
                footer_actions: "[SPACE] TOGGLE PART REPAIR   [ENTER] COMPLETE SERVICE & ADVANCE"
                    .to_string(),
            };
        }

        // Active Rally Itinerary & Standings view
        if let Some(camp) = &self.active_campaign {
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
                        value_text: format!("{:02}:{:02}{svc}", st.hour, st.minute),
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
            for (rank, st) in camp.standings.iter().take(12).enumerate() {
                let pts = if st.championship_points > 0 {
                    format!(" ({}P)", st.championship_points)
                } else {
                    String::new()
                };
                right_lines.push(MenuDetailLine {
                    left: format!(
                        "{:2}. {}",
                        rank + 1,
                        st.driver_name.to_ascii_uppercase()
                    ),
                    right: format!("{}{pts}", format_stage_time(st.total_time_s)),
                    tone: if st.is_player {
                        MenuTone::Heading
                    } else {
                        MenuTone::Normal
                    },
                });
            }

            return MenuPanelView {
                header_right: format!(
                    "{} // SS{}/{}",
                    camp.title.to_ascii_uppercase(),
                    (camp.current_stage_idx + 1).min(camp.itinerary.len()),
                    camp.itinerary.len()
                ),
                left_title: "RALLY ITINERARY (SEASON.DAT)".to_string(),
                left_rows,
                selected_row: camp.current_stage_idx,
                right_title: "RALLY & AI STANDINGS (AIDRV.INI)".to_string(),
                right_lines,
                right_gauge: None,
                footer_summary: format!(
                    "ACTIVE: {}  |  POS: P{}  |  CAR DAMAGE: {:.0}%",
                    camp.title.to_ascii_uppercase(),
                    camp.player_position(),
                    camp.persistent_damage.overall_damage_01() * 100.0
                ),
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
                    label: r.name.to_ascii_uppercase(),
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

        let mut right_lines = vec![MenuDetailLine {
            left: format!("SEASON TIER {} SCHEDULE", self.season_tier),
            right: format!("{} AI RIVALS", self.ai_roster.drivers.len()),
            tone: MenuTone::Heading,
        }];
        if let Some(r) = self.season.rallies.get(self.selected_rally_idx) {
            right_lines.push(MenuDetailLine {
                left: format!("RALLY: {}", r.name.to_ascii_uppercase()),
                right: format!(
                    "TEMP {:.0}C / FOG {:.0}%",
                    r.setup.temperature_c, r.setup.fog_chance
                ),
                tone: MenuTone::Accent,
            });
            for st in r.stages_for_tier(self.season_tier) {
                let par = self
                    .par_times
                    .get(st.stage_id)
                    .map_or_else(|| "-".to_string(), |t| format_stage_time(t.finish_s));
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
            header_right: format!("{} RALLIES IN SEASON.DAT", self.season.rallies.len()),
            left_title: "CHAMPIONSHIP RALLIES (SEASON.DAT)".to_string(),
            left_rows,
            selected_row: self.selected_rally_idx,
            right_title: "RALLY SCHEDULE & WEATHER".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "CHAMPIONSHIP SEASON TIER {}  |  TIMED SERVICE PARK EVERY 2 STAGES",
                self.season_tier
            ),
            footer_actions: "[ENTER] START RALLY   [LEFT/RIGHT] SEASON TIER (1-3)".to_string(),
        }
    }

    fn build_school_panel(&self) -> MenuPanelView {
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
                        .map_or_else(|| l.surface.to_ascii_uppercase(), format_stage_time),
                    badge: Some(l.medal.label().to_string()),
                    badge_tone,
                    bar_01: None,
                    checked: None,
                }
            })
            .collect();

        let mut right_lines = Vec::new();
        if let Some(l) = self.school.lessons.get(self.selected_lesson) {
            right_lines.push(MenuDetailLine {
                left: format!("{} // {}", l.code, l.title.to_ascii_uppercase()),
                right: l.surface.to_ascii_uppercase(),
                tone: MenuTone::Heading,
            });
            right_lines.push(MenuDetailLine {
                left: format!("GOAL: {}", l.short_instruction.to_ascii_uppercase()),
                right: String::new(),
                tone: MenuTone::Accent,
            });
            right_lines.push(MenuDetailLine {
                left: format!(
                    "G {}  S {}  B {}",
                    format_stage_time(l.gold_time_s),
                    format_stage_time(l.silver_time_s),
                    format_stage_time(l.bronze_time_s)
                ),
                right: l.medal.label().to_string(),
                tone: MenuTone::Good,
            });
            right_lines.push(MenuDetailLine {
                left: format!("SETUP: {}", l.school_setup_entry.to_ascii_uppercase()),
                right: if self.ghost_enabled && l.ghost_rbz_entry.is_some() {
                    "GHOST: ON".to_string()
                } else {
                    "GHOST: OFF".to_string()
                },
                tone: MenuTone::Muted,
            });
            // Word-wrap authentic bstrings.eng briefing text!
            for wrapped in wrap_uppercase(&l.briefing, 46).into_iter().take(9) {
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
        MenuPanelView {
            header_right: format!("RALLY SCHOOL // {passed}/{} PASSED", self.school.lessons.len()),
            left_title: "LESSONS (BASIC B1-B6 / ADV A1-A12)".to_string(),
            left_rows,
            selected_row: self.selected_lesson,
            right_title: "INSTRUCTOR BRIEFING (BSTRINGS.ENG)".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "RALLY SCHOOL  |  COMPLETED: {passed}/{}  |  INSTRUCTOR GHOST: {}",
                self.school.lessons.len(),
                if self.ghost_enabled { "ON" } else { "OFF" }
            ),
            footer_actions: "[ENTER] START LESSON   [G] TOGGLE INSTRUCTOR .GHO GHOST".to_string(),
        }
    }

    fn build_garage_panel(&self) -> MenuPanelView {
        let s = &self.setup_doc;
        let r = &self.setup_ranges;
        let norm = |v: f32, lo: f32, hi: f32| -> f32 {
            if (hi - lo).abs() < 1e-6 {
                0.5
            } else {
                ((v - lo) / (hi - lo)).clamp(0.0, 1.0)
            }
        };

        let left_rows = vec![
            MenuPanelRow {
                label: "FRONT SPRING RATE".to_string(),
                value_text: format!("{:.0} N/M", s.corners[0].spring_stiffness),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(norm(
                    s.corners[0].spring_stiffness,
                    r.corners[0].spring_stiffness.min,
                    r.corners[0].spring_stiffness.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "REAR SPRING RATE".to_string(),
                value_text: format!("{:.0} N/M", s.corners[2].spring_stiffness),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(norm(
                    s.corners[2].spring_stiffness,
                    r.corners[2].spring_stiffness.min,
                    r.corners[2].spring_stiffness.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT DAMPER BUMP".to_string(),
                value_text: format!("{:.0}", s.corners[0].damping_bump),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some(norm(
                    s.corners[0].damping_bump,
                    r.corners[0].damping_bump.min,
                    r.corners[0].damping_bump.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT DAMPER REBOUND".to_string(),
                value_text: format!("{:.0}", s.corners[0].damping_rebound),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some(norm(
                    s.corners[0].damping_rebound,
                    r.corners[0].damping_rebound.min,
                    r.corners[0].damping_rebound.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "REAR DAMPER BUMP".to_string(),
                value_text: format!("{:.0}", s.corners[2].damping_bump),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some(norm(
                    s.corners[2].damping_bump,
                    r.corners[2].damping_bump.min,
                    r.corners[2].damping_bump.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "REAR DAMPER REBOUND".to_string(),
                value_text: format!("{:.0}", s.corners[2].damping_rebound),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some(norm(
                    s.corners[2].damping_rebound,
                    r.corners[2].damping_rebound.min,
                    r.corners[2].damping_rebound.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT ANTI-ROLL BAR".to_string(),
                value_text: format!("{:.0} N/M", s.front_roll_bar_stiffness),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(norm(
                    s.front_roll_bar_stiffness,
                    r.front_roll_bar.min,
                    r.front_roll_bar.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "REAR ANTI-ROLL BAR".to_string(),
                value_text: format!("{:.0} N/M", s.rear_roll_bar_stiffness),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(norm(
                    s.rear_roll_bar_stiffness,
                    r.rear_roll_bar.min,
                    r.rear_roll_bar.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT CAMBER INCL".to_string(),
                value_text: format!("{:+.2} DEG", s.corners[0].wheel_axis_inclination.to_degrees()),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(norm(
                    s.corners[0].wheel_axis_inclination,
                    r.corners[0].wheel_axis_inclination.min,
                    r.corners[0].wheel_axis_inclination.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT BRAKE PRESSURE".to_string(),
                value_text: format!("{:.2} MPA", s.max_brake_pressure_front * 1e-6),
                badge: None,
                badge_tone: MenuTone::Danger,
                bar_01: Some(norm(
                    s.max_brake_pressure_front,
                    r.front_brake_pressure.min,
                    r.front_brake_pressure.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "REAR BRAKE PRESSURE".to_string(),
                value_text: format!("{:.2} MPA", s.max_brake_pressure_rear * 1e-6),
                badge: None,
                badge_tone: MenuTone::Danger,
                bar_01: Some(norm(
                    s.max_brake_pressure_rear,
                    r.rear_brake_pressure.min,
                    r.rear_brake_pressure.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "HANDBRAKE PCT (NGP)".to_string(),
                value_text: format!("{:.0}%", s.handbrake_pct_ngp * 100.0),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(norm(
                    s.handbrake_pct_ngp,
                    r.handbrake_pct.min,
                    r.handbrake_pct.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "CENTER DIFF TORQUE".to_string(),
                value_text: format!("{:.0} NM", s.center_diff_max_torque),
                badge: None,
                badge_tone: MenuTone::Heading,
                bar_01: Some(norm(
                    s.center_diff_max_torque,
                    r.center_diff_torque.min,
                    r.center_diff_torque.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "FRONT BUMPSTOP (NGP)".to_string(),
                value_text: format!("{:.0} N/M", s.bumpstop_stiffness_front_ngp.unwrap_or(250_000.0)),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(norm(
                    s.bumpstop_stiffness_front_ngp.unwrap_or(250_000.0),
                    r.bumpstop_stiffness_front.min,
                    r.bumpstop_stiffness_front.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "TYRE PRESSURE (ALL)".to_string(),
                value_text: format!("{:.0} KPA", s.corners[0].tyre_pressure_pa * 1e-3),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(norm(
                    s.corners[0].tyre_pressure_pa,
                    r.corners[0].tyre_pressure.min,
                    r.corners[0].tyre_pressure.max,
                )),
                checked: None,
            },
            MenuPanelRow {
                label: "ANTI-LAG SYSTEM (ALS)".to_string(),
                value_text: if (s.engine_features_ngp & 1) != 0 {
                    "ENABLED".to_string()
                } else {
                    "OFF".to_string()
                },
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some((s.engine_features_ngp & 1) != 0),
            },
        ];

        let car_name = self.current_car().map_or("CAR", |c| c.display_name.as_str());
        let bias_f = s.brake_bias_front() * 100.0;
        let saved_exists = self.saved_setup_path().is_file();
        let right_lines = vec![
            MenuDetailLine {
                left: car_name.to_ascii_uppercase(),
                right: format!("R_{}.LSP", self.setup_surface.to_ascii_uppercase()),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: "BRAKE BIAS".to_string(),
                right: format!("{bias_f:.1}% F / {:.1}% R", 100.0 - bias_f),
                tone: MenuTone::Accent,
            },
            MenuDetailLine {
                left: "FRONT / REAR DIFF MAX".to_string(),
                right: format!(
                    "{:.0} / {:.0} NM",
                    s.front_diff_max_torque, s.rear_diff_max_torque
                ),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "MAX STEERING LOCK".to_string(),
                right: format!("{:.2} TURNS", s.max_steering_lock),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "FINAL / DROP GEAR IDS".to_string(),
                right: format!("FD {} / DROP {}", s.final_drive_id, s.drop_gear_id),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "SAVED .LSP SLOT".to_string(),
                right: if saved_exists {
                    "PRESENT".to_string()
                } else {
                    "NONE YET".to_string()
                },
                tone: if saved_exists {
                    MenuTone::Good
                } else {
                    MenuTone::Muted
                },
            },
            MenuDetailLine {
                left: "ALL EDITS ARE VALIDATED AGAINST".to_string(),
                right: String::new(),
                tone: MenuTone::Muted,
            },
            MenuDetailLine {
                left: "CAR R_*.LSP MIN/MAX/STEP RANGES".to_string(),
                right: String::new(),
                tone: MenuTone::Muted,
            },
            MenuDetailLine {
                left: "AND APPLIED LIVE TO NGP PHYSICS!".to_string(),
                right: String::new(),
                tone: MenuTone::Good,
            },
        ];

        MenuPanelView {
            header_right: format!("GARAGE // R_{}.LSP BOUNDS", self.setup_surface.to_ascii_uppercase()),
            left_title: "CAR SETUP PARAMETERS (.LSP)".to_string(),
            left_rows,
            selected_row: self.selected_setup_row,
            right_title: "LIVE SETUP TELEMETRY & .LSP I/O".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "CAR: {}  |  SURFACE: {}  |  BRAKE BIAS: {bias_f:.1}% F",
                car_name.to_ascii_uppercase(),
                self.setup_surface.to_ascii_uppercase()
            ),
            footer_actions:
                "[LEFT/RIGHT] ADJUST  [PGUP/DN] COARSE  [F] SAVE .LSP  [L] LOAD .LSP  [R] RESET"
                    .to_string(),
        }
    }

    fn build_controls_panel(&self) -> MenuPanelView {
        let f = &self.input_filter;
        let ffb = &self.ffb_settings;
        let left_rows = vec![
            MenuPanelRow {
                label: "KB STEER RISE RATE".to_string(),
                value_text: format!("{:.2}/S", f.steer_digital.rise_rate),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some((f.steer_digital.rise_rate / 10.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "KB STEER FALL RATE".to_string(),
                value_text: format!("{:.2}/S", f.steer_digital.fall_rate),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some((f.steer_digital.fall_rate / 12.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "KB SPEED FADE".to_string(),
                value_text: format!("{:.0}%", f.steer_digital.max_speed_fade * 100.0),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some((f.steer_digital.max_speed_fade / 0.85).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "PAD STICK SPEED FADE".to_string(),
                value_text: format!("{:.0}%", f.steer_stick.max_speed_fade * 100.0),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some((f.steer_stick.max_speed_fade / 0.85).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "FFB MASTER GAIN".to_string(),
                value_text: format!("{:.0}%", ffb.gain * 100.0),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: Some((ffb.gain / 1.5).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "FFB TARMAC SENS".to_string(),
                value_text: format!("{:.0}%", ffb.sensitivity_tarmac_pct),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((ffb.sensitivity_tarmac_pct - 25.0) / 225.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "FFB GRAVEL SENS".to_string(),
                value_text: format!("{:.0}%", ffb.sensitivity_gravel_pct),
                badge: None,
                badge_tone: MenuTone::Warning,
                bar_01: Some(((ffb.sensitivity_gravel_pct - 25.0) / 225.0).clamp(0.0, 1.0)),
                checked: None,
            },
            MenuPanelRow {
                label: "FFB SNOW SENS".to_string(),
                value_text: format!("{:.0}%", ffb.sensitivity_snow_pct),
                badge: None,
                badge_tone: MenuTone::Accent,
                bar_01: Some(((ffb.sensitivity_snow_pct - 25.0) / 225.0).clamp(0.0, 1.0)),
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
                label: "INVERT FFB POLARITY".to_string(),
                value_text: if ffb.invert { "YES" } else { "NO" }.to_string(),
                badge: None,
                badge_tone: MenuTone::Good,
                bar_01: None,
                checked: Some(ffb.invert),
            },
        ];

        let right_lines = vec![
            MenuDetailLine {
                left: "PC_INPUTFILTER.INI & NGP 7.5 FFB".to_string(),
                right: "LIVE".to_string(),
                tone: MenuTone::Heading,
            },
            MenuDetailLine {
                left: "DRIVING KEYBOARD BINDINGS:".to_string(),
                right: String::new(),
                tone: MenuTone::Accent,
            },
            MenuDetailLine {
                left: "W/S OR UP/DN".to_string(),
                right: "THROTTLE / BRAKE".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "A/D OR LEFT/RIGHT".to_string(),
                right: "STEER (FILTERED)".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "SPACE / Q / E".to_string(),
                right: "HANDBRAKE / SHIFT".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "C / L / K / O".to_string(),
                right: "CAM / LIGHTS / WIPER / WTHR".to_string(),
                tone: MenuTone::Normal,
            },
            MenuDetailLine {
                left: "H / R / M / TAB".to_string(),
                right: "CFH / RESTART / MUTE / MENU".to_string(),
                tone: MenuTone::Normal,
            },
        ];

        MenuPanelView {
            header_right: "CONTROLS & FFB CALIBRATION".to_string(),
            left_title: "STEERING FILTER & NGP FFB".to_string(),
            left_rows,
            selected_row: self.selected_control_row,
            right_title: "KEYBINDINGS & CALIBRATION".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: format!(
                "FFB GAIN: {:.0}%  |  KB RISE/FALL: {:.1}/{:.1}  |  SPEED FADE: {:.0}%",
                ffb.gain * 100.0,
                f.steer_digital.rise_rate,
                f.steer_digital.fall_rate,
                f.steer_digital.max_speed_fade * 100.0
            ),
            footer_actions: "[LEFT/RIGHT] ADJUST LIVE   [F] SAVE CONTROLS.INI   [R] RESET DEFAULTS"
                .to_string(),
        }
    }

    fn build_replays_panel(&self) -> MenuPanelView {
        let left_rows: Vec<MenuPanelRow> = self
            .replay_items
            .iter()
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
            left: "COMPATIBLE REPLAY & GHOST FORMATS".to_string(),
            right: format!("{} FOUND", self.replay_items.len()),
            tone: MenuTone::Heading,
        }];
        if let Some(it) = self.replay_items.get(self.selected_replay_row) {
            right_lines.push(MenuDetailLine {
                left: it.title.to_ascii_uppercase(),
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
        right_lines.push(MenuDetailLine {
            left: "PRESS [C] DURING PLAYBACK TO CYCLE".to_string(),
            right: String::new(),
            tone: MenuTone::Muted,
        });
        right_lines.push(MenuDetailLine {
            left: "TRACKSIDE .DLS TV BROADCAST CAMERAS!".to_string(),
            right: String::new(),
            tone: MenuTone::Heading,
        });

        MenuPanelView {
            header_right: format!("{} REPLAYS & GHOSTS", self.replay_items.len()),
            left_title: "USER REPLAYS + GHOSTS.RBZ (.GHO/.RPL)".to_string(),
            left_rows,
            selected_row: self.selected_replay_row,
            right_title: "REPLAY DETAILS & TV CAMERAS".to_string(),
            right_lines,
            right_gauge: None,
            footer_summary: "SUPPORTS .RBRRPL, AUTHENTIC RBR .GHO (GHOSTCAR V2), .GHC & .RPL"
                .to_string(),
            footer_actions: "[ENTER] WATCH 3D REPLAY (WITH TV CAMS)   [G] RACE AS GHOST".to_string(),
        }
    }
}

fn wrap_uppercase(text: &str, max_chars: usize) -> Vec<String> {
    let mut lines = Vec::new();
    for para in text.lines() {
        let mut cur = String::new();
        for word in para.split_whitespace() {
            let up = word.to_ascii_uppercase();
            if cur.is_empty() {
                cur = up;
            } else if cur.len() + 1 + up.len() <= max_chars {
                cur.push(' ');
                cur.push_str(&up);
            } else {
                lines.push(cur);
                cur = up;
            }
        }
        if !cur.is_empty() {
            lines.push(cur);
        }
    }
    lines
}

fn load_saved_controls(path: &Path) -> (InputFilterConfig, FfbSettings) {
    let mut filter = InputFilterConfig::default();
    let mut ffb = FfbSettings::default();
    let Ok(bytes) = fs::read(path) else {
        return (filter, ffb);
    };
    let doc = IniDoc::parse_bytes(&bytes);
    if let Some(sec) = doc.section("Filter") {
        if let Some(v) = sec.get_f32("kb_rise_rate") {
            filter.steer_digital.rise_rate = v;
        }
        if let Some(v) = sec.get_f32("kb_fall_rate") {
            filter.steer_digital.fall_rate = v;
        }
        if let Some(v) = sec.get_f32("kb_speed_fade") {
            filter.steer_digital.max_speed_fade = v;
        }
        if let Some(v) = sec.get_f32("stick_speed_fade") {
            filter.steer_stick.max_speed_fade = v;
        }
    }
    if let Some(sec) = doc.section("FFB") {
        if let Some(v) = sec.get_f32("gain") {
            ffb.gain = v;
        }
        if let Some(v) = sec.get_f32("tarmac_pct") {
            ffb.sensitivity_tarmac_pct = v;
        }
        if let Some(v) = sec.get_f32("gravel_pct") {
            ffb.sensitivity_gravel_pct = v;
        }
        if let Some(v) = sec.get_f32("snow_pct") {
            ffb.sensitivity_snow_pct = v;
        }
        if let Some(v) = sec.get_f32("deadzone") {
            ffb.deadzone = v;
        }
        if let Some(v) = sec.get_f32("invert") {
            ffb.invert = v.abs() > 0.5;
        }
    }
    (filter, ffb)
}

fn save_controls(path: &Path, f: &InputFilterConfig, ffb: &FfbSettings) -> std::io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let text = format!(
        "[Filter]\nkb_rise_rate = {:.3}\nkb_fall_rate = {:.3}\nkb_speed_fade = {:.3}\nstick_speed_fade = {:.3}\n\n[FFB]\ngain = {:.3}\ntarmac_pct = {:.1}\ngravel_pct = {:.1}\nsnow_pct = {:.1}\ndeadzone = {:.3}\ninvert = {}\n",
        f.steer_digital.rise_rate,
        f.steer_digital.fall_rate,
        f.steer_digital.max_speed_fade,
        f.steer_stick.max_speed_fade,
        ffb.gain,
        ffb.sensitivity_tarmac_pct,
        ffb.sensitivity_gravel_pct,
        ffb.sensitivity_snow_pct,
        ffb.deadzone,
        u8::from(ffb.invert),
    );
    fs::write(path, text)
}

#[allow(dead_code)]
fn _surface_hint_to_stage_surface(h: &str) -> StageSurface {
    let low = h.to_ascii_lowercase();
    if low.contains("tarmac") {
        StageSurface::Tarmac
    } else if low.contains("snow") {
        StageSurface::Snow
    } else {
        StageSurface::Gravel
    }
}
