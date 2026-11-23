//! Interactive Stage & Car Launcher menu controller backed by [`GameCatalog`] and [`StageRecordBook`].

use std::path::{Path, PathBuf};

use rbr_formats::catalog::{CatalogCar, CatalogStage, GameCatalog, StageFormatKind};
use rbr_formats::replay::{StageRecord, StageRecordBook};
use rbr_gameplay::format_stage_time;
use rbr_render::{MenuCarItem, MenuFocusPane, MenuOverlayState, MenuStageItem};
use winit::keyboard::KeyCode;

/// Result of handling a keypress inside the Launcher Menu.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MenuCommand {
    None,
    CloseResume,
    LaunchDrive {
        stage_spec: String,
        car_sgc: String,
        condition: String,
        countdown: bool,
        ghost_replay: Option<PathBuf>,
    },
    LaunchReplay {
        replay_path: PathBuf,
    },
    Quit,
}

const CONDITIONS: [&str; 3] = ["dry", "damp", "wet"];

/// Stateful interactive launcher model for browsing classic + BTB stages, cars, and PB records.
pub struct LauncherMenu {
    pub open: bool,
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

        let selected_stage = initial_stage
            .and_then(|spec| {
                let low = spec.replace('\\', "/").to_ascii_lowercase();
                catalog.stages.iter().position(|s| {
                    s.spec.to_ascii_lowercase() == low
                        || s.display_name.to_ascii_lowercase().contains(&low)
                })
            })
            .or_else(|| {
                // Default nicely to Bareyo [BTB] or Loch Ard when no CLI stage was passed.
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

        Self {
            open,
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
    pub fn replay_path_for_stage(&self, stage_spec: &str) -> PathBuf {
        let slug: String = stage_spec
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect();
        self.saves_dir.join("replays").join(format!("{slug}.rbrrpl"))
    }

    /// Submits a completed stage time and persists `records.ini`; returns `true` on new PB.
    pub fn submit_finish(
        &mut self,
        stage_spec: &str,
        total_time_s: f32,
        split1_s: Option<f32>,
        split2_s: Option<f32>,
        car_name: &str,
        replay_path: Option<String>,
    ) -> bool {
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
        is_pb
    }

    #[must_use]
    pub fn pb_replay_for_selected_stage(&self) -> Option<PathBuf> {
        let stage = self.current_stage()?;
        let rec = self.records.get(&stage.spec)?;
        let p = PathBuf::from(rec.replay_path.as_deref()?);
        p.is_file().then_some(p)
    }

    /// Processes a discrete keypress while the launcher overlay is open.
    pub fn handle_key(&mut self, code: KeyCode, can_resume: bool) -> MenuCommand {
        self.status_message = None;
        match code {
            KeyCode::Escape => MenuCommand::Quit,
            KeyCode::Tab if can_resume => {
                self.open = false;
                MenuCommand::CloseResume
            }
            KeyCode::ArrowLeft | KeyCode::KeyA => {
                self.focus = MenuFocusPane::Stages;
                MenuCommand::None
            }
            KeyCode::ArrowRight | KeyCode::KeyD => {
                self.focus = MenuFocusPane::Cars;
                MenuCommand::None
            }
            KeyCode::ArrowUp | KeyCode::KeyW => {
                self.move_selection(-1);
                MenuCommand::None
            }
            KeyCode::ArrowDown | KeyCode::KeyS => {
                self.move_selection(1);
                MenuCommand::None
            }
            KeyCode::PageUp => {
                self.move_selection(-10);
                MenuCommand::None
            }
            KeyCode::PageDown => {
                self.move_selection(10);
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
                if let (Some(st), Some(car)) = (self.current_stage(), self.current_car()) {
                    let stage_spec = st.spec.clone();
                    let car_sgc = car.sgc_rel_path.clone();
                    let ghost_replay = if self.ghost_enabled {
                        self.pb_replay_for_selected_stage()
                    } else {
                        None
                    };
                    let condition = CONDITIONS[self.condition_idx].to_string();
                    let countdown = self.countdown_enabled;
                    self.open = false;
                    MenuCommand::LaunchDrive {
                        stage_spec,
                        car_sgc,
                        condition,
                        countdown,
                        ghost_replay,
                    }
                } else {
                    self.status_message = Some("SELECT BOTH A STAGE AND A CAR".to_string());
                    MenuCommand::None
                }
            }
            _ => MenuCommand::None,
        }
    }

    fn move_selection(&mut self, delta: isize) {
        match self.focus {
            MenuFocusPane::Stages => {
                let len = self.catalog.stages.len();
                if len > 0 {
                    let next = (self.selected_stage as isize + delta).clamp(0, (len - 1) as isize);
                    self.selected_stage = next as usize;
                }
            }
            MenuFocusPane::Cars => {
                let len = self.catalog.cars.len();
                if len > 0 {
                    let next = (self.selected_car as isize + delta).clamp(0, (len - 1) as isize);
                    self.selected_car = next as usize;
                }
            }
        }
    }

    /// Converts current launcher state into a [`MenuOverlayState`] snapshot for GPU rendering.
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

        MenuOverlayState {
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
        }
    }
}
